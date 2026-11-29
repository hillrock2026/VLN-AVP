"""End-to-end LEARN-04 increment: ingest -> analyse -> learn -> reuse."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping, Optional

from .analysis import analyze_output, cluster_analyses
from .discovery import discover_pattern, filter_analyses
from .generation import generate_candidate
from .ingest import ingest_evidence
from .library import LearnedSkillLibrary
from .retrieval import (
    compose_planning_graph,
    evidence_from_analysis,
    load_measured_evidence,
    retrieve,
)
from .schema import (
    SCHEMA_COMPOSITION,
    sha256_payload,
    utc_now,
    write_json_atomic,
)
from .validation import validate_candidate

DEFAULT_OUTPUT = "artifacts/learning/learn04"
DEFAULT_TRAIN_SCENE = "bay03"
DEFAULT_VALIDATION_SCENE = "bay11"
MEASURED_SCENES = {
    "north_strip": {
        "geometry": "docs/evidence/cap-15-02-02/validation-01/north_strip.json",
        "kind": "measured_static_geometry",
    },
    "north_strip_live_staging": {
        "geometry": "docs/evidence/cap-15-02-02/validation-01/north_strip.json",
        "staging_record": "docs/evidence/cap-15-02-04-01/run-01/result.json",
        "staging_key": "live_start_pose",
        "kind": "measured_geometry_plus_read_only_live_ego_pose",
    },
    "east11": {
        "geometry": "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11",
        "kind": "measured_static_geometry",
    },
}


def _pick_retrieval_analysis(analyses: list[Mapping[str, Any]]) -> Optional[Mapping[str, Any]]:
    valid = [
        item
        for item in analyses
        if item["validity"]["ok"]
        and (item.get("environment") or {}).get("vehicle")
        and (item.get("environment") or {}).get("start_pose")
    ]
    if not valid:
        return None
    return sorted(valid, key=lambda item: item["analysis_id"])[0]


def _write_report(output: Path, payload: Mapping[str, Any]) -> Path:
    report_json = write_json_atomic(output / "report.json", dict(payload))
    summary = payload["summary"]
    lines = [
        "# LEARN-04 trajectory-to-skill run report",
        "",
        f"Generated: `{payload['created_at_utc']}`",
        "",
        "## Reproduce",
        "",
        "```bash",
        "PYTHONPATH=src python -m vln.learning.trajectory_skills demo --output artifacts/learning/learn04",
        "PYTHONPATH=src python -m pytest tests/vln/test_learn04_trajectory_skill_learning.py -q",
        "```",
        "",
        "## What was actually run",
        "",
        "- Real archived CARLA parking episodes were ingested read-only from `docs/evidence`.",
        "- Trajectories were segmented geometrically; archived phase labels were not used to classify motion.",
        "- A behavior pattern was discovered on one scene family and validated on a disjoint scene family.",
        "- Scene identity was used only to isolate discovery/validation groups; it does not appear in the candidate or affect retrieval.",
        "- No new CARLA session, Kernel session, model call or vehicle motion was created.",
        "",
        "## Ingestion",
        "",
        f"- Episodes scanned: **{summary['ingestion']['episode_count']}**",
        f"- Episodes with entry trajectories: **{summary['ingestion']['with_entry_trajectory']}**",
        f"- Unique entry trajectories: **{summary['ingestion']['unique_entry_fingerprints']}**",
        f"- Replay-equivalent duplicates collapsed: **{summary['ingestion']['duplicate_entry_episodes']}**",
        f"- Observation images referenced (not copied): **{summary['ingestion']['observation_images_referenced']}**",
        f"- Raw model-output files referenced: **{summary['ingestion']['raw_model_output_refs']}**",
        "",
        "## Discovery",
        "",
        f"- Train scene filter: `{summary['discovery']['train_scene']}`",
        f"- Independent train clusters: **{summary['discovery']['independent_clusters']}**",
        f"- Supported clusters: **{summary['discovery']['supported_clusters']}**",
        f"- Scene groups: {', '.join(summary['discovery']['scene_groups']) or '(none)'}",
        f"- Pattern: `{summary['discovery']['pattern_id']}`",
        f"- Archived failure/incomplete episodes preserved: **{summary['discovery']['archive_failure_count']}** "
        "(no entry trajectory or a non-PASS entry outcome).",
        f"- Archived label/geometry conflicts: **{summary['analysis']['label_conflict_episodes']}** episodes "
        "(the nominal `FINAL_STRAIGHT` segment contains a sustained turn, so geometry was used instead of the label).",
        "",
        "Discovered metrics (median / min / max):",
        "",
        "| Metric | Median | Min | Max |",
        "|---|---:|---:|---:|",
    ]
    for name in (
        "arc1_turn_deg",
        "arc2_turn_deg",
        "arc1_length_m",
        "arc2_length_m",
        "coarse_turn_deg",
        "terminal_reverse_max_m",
        "terminal_forward_max_m",
        "entry_depth_fraction",
    ):
        envelope = summary["discovery"]["envelopes"].get(name)
        if envelope:
            lines.append(
                f"| {name} | {envelope['median']} | {envelope['min']} | {envelope['max']} |"
            )
    lines.extend(
        [
            "",
            "## Generated candidate",
            "",
            f"- Skill: `{summary['candidate']['skill_id']}@{summary['candidate']['version']}`",
            f"- Candidate hash: `{summary['candidate']['sha256']}`",
            f"- Declarative expressions: **{summary['candidate']['parameter_count']}**",
            f"- Scene-constant scan: **{'PASS' if summary['candidate']['safety_scan_ok'] else 'FAIL'}**",
            f"- Safety gates unchanged: **{'PASS' if summary['candidate']['safety_gates_unchanged'] else 'FAIL'}**",
            "- The candidate is a COMPUTE skill. It carries no motion callable and no Kernel capability.",
            "",
            "## Held-out validation",
            "",
            f"- Validation scene filter: `{summary['validation']['validation_scene']}`",
            f"- Independent held-out clusters: **{summary['validation']['clusters']}**",
            f"- Incomplete held-out episodes preserved: **{summary['validation']['incomplete_episodes']}**",
            f"- Result: **{'ACCEPTED (development)' if summary['validation']['ok'] else 'NOT ACCEPTED'}**",
            f"- Production-ready: **{summary['validation']['production_ready']}**",
            "",
        ]
    )
    for row in payload["validation"]["clusters"]:
        lines.append(f"### Held-out cluster `{row['cluster_id']}`")
        lines.append("")
        lines.append(f"- Episodes: {', '.join(f'`{item}`' for item in row['episode_ids'])}")
        lines.append(f"- Scene group: `{row['scene_group']}`")
        lines.append(f"- Checks: **{'PASS' if row['ok'] else 'FAIL'}**")
        lines.append("")
        lines.append("| Check | Status | Detail |")
        lines.append("|---|---|---|")
        for check in row["checks"]:
            lines.append(
                f"| {check['code']} | {check['status']} | {check['detail']} |"
            )
        lines.append("")
    lines.extend(
        [
            "## Reuse",
            "",
            "| Scene | Kind | Retrieval | Missing capabilities | Motion |",
            "|---|---|---|---|---|",
        ]
    )
    for name, row in summary["retrieval"].items():
        lines.append(
            f"| {name} | {row['kind']} | {row['status']} | "
            f"{', '.join(row['missing_capabilities']) or '-'} | not authorized |"
        )
    lines.extend(
        [
            "",
            "Planning graphs:",
            "",
        ]
    )
    for name, row in summary.get("compositions", {}).items():
        lines.append(
            f"- `{name}`: **{row['status']}** (validator ok={row['graph_valid']}, "
            f"profile node={row['profile_node_ready']})."
        )
    lines.extend(
        [
            f"- Held-out archived scene: **{summary['composition']['status']}** "
            f"(validator ok={summary['composition']['graph_valid']}, "
            f"profile node={summary['composition']['profile_node_ready']}).",
            "- Graphs are planning-only. Existing entry motion does not yet consume "
            "`entry_maneuver_profile`; the missing production capability is recorded.",
            "",
            "## Evidence boundaries",
            "",
            f"- Real CARLA trajectories used: **yes** ({summary['ingestion']['with_entry_trajectory']} archived episodes, "
            f"{summary['ingestion']['unique_entry_fingerprints']} unique).",
            "- New CARLA motion executed: **no**.",
            "- Cross-scene validation: **yes**, held-out archived scene family.",
            "- Cross-geometry retrieval: **yes, planning-only** (north strip 3.80 x 9.62 m with a read-only live ego pose; east11 2.68 x 6.006 m blocked by an unresolved entry direction).",
            "- Different geometry with real motion: **not available** in the archive.",
            "- Production execution of the learned skill: **blocked**.",
            "",
            "## Limitations",
            "",
        ]
    )
    for item in payload.get("limitations", []):
        lines.append(f"- {item}")
    lines.extend(["", "## Next experiments", ""])
    for item in payload.get("next_experiments", []):
        lines.append(f"- `{item['gap']}`: {item['proposal']}")
    lines.append("")
    report_md = output / "REPORT.md"
    report_md.write_text("\n".join(lines), encoding="utf-8")
    return report_json


def run_pipeline(
    *,
    evidence_root: str | Path = "docs/evidence",
    output_dir: str | Path = DEFAULT_OUTPUT,
    repo_root: str | Path | None = None,
    train_scene: str = DEFAULT_TRAIN_SCENE,
    validation_scene: str = DEFAULT_VALIDATION_SCENE,
) -> dict:
    evidence_root = Path(evidence_root).resolve()
    output_dir = Path(output_dir).resolve()
    repo_root = (
        Path(repo_root).resolve()
        if repo_root is not None
        else Path(__file__).resolve().parents[4]
    )
    output_dir.mkdir(parents=True, exist_ok=True)

    index = ingest_evidence(evidence_root, output_dir, repo_root=repo_root)
    analysis_index = analyze_output(output_dir)
    analyses = list(analysis_index["analyses"])

    train = filter_analyses(analyses, scene=train_scene, valid_only=False)
    train_valid = [item for item in train if item["validity"]["ok"]]
    train_clusters = cluster_analyses(train_valid)
    pattern = discover_pattern(
        analyses,
        pattern_name="entry.arc_straight_cusp",
        scene_filter=train_scene,
    )
    if not pattern.get("discovery_ok"):
        raise RuntimeError(
            "insufficient independent trajectories for discovery: "
            f"support={pattern.get('support')}"
        )
    archive_failures = [
        {
            "episode_id": row.get("episode_id"),
            "source_dir": row.get("source_dir"),
            "entry_status": row.get("entry_status"),
            "entry_decision": row.get("entry_decision"),
            "has_entry_trajectory": bool(row.get("entry_trajectory_fingerprint")),
            "limitations": list(row.get("limitations") or []),
        }
        for row in index.get("episodes", [])
        if not row.get("entry_trajectory_fingerprint")
        or row.get("entry_status") not in (None, "PASS")
    ]
    pattern["archive_failures"] = archive_failures
    candidate = generate_candidate(pattern, train)
    write_json_atomic(output_dir / "pattern.json", pattern)
    write_json_atomic(output_dir / "candidate.json", candidate)

    held_out = filter_analyses(analyses, scene=validation_scene, valid_only=False)
    validation = validate_candidate(
        candidate,
        held_out,
        discovery_fingerprints=[
            cluster["representative"]["entry_fingerprint"]
            for cluster in train_clusters
        ],
        discovery_scene_groups=[
            cluster["representative"]["scene_group"] for cluster in train_clusters
        ],
    )
    write_json_atomic(output_dir / "validation.json", validation)

    library_path = output_dir / "skill_library.json"
    library = LearnedSkillLibrary.open_or_create(library_path)
    key = f"{candidate['skill_id']}@{candidate['version']}"
    entry = library.add_candidate(candidate)
    state = entry["state"]
    if state == "DISCOVERED":
        library.transition(key, "GENERATED", reason="candidate generated from discovered pattern")
        state = "GENERATED"
    if state == "GENERATED":
        library.transition(key, "VALIDATING", reason="held-out replay validation started")
        state = "VALIDATING"
    if state == "VALIDATING" and validation["ok"]:
        library.transition(
            key,
            "ACCEPTED",
            reason="held-out replay validation passed",
            validation_report=validation,
        )
    elif state == "VALIDATING":
        library.transition(
            key,
            "GENERATED",
            reason="held-out replay validation failed",
        )
    elif state in {"ACCEPTED", "PRODUCTION_READY"} and not validation["ok"]:
        library.transition(
            key,
            "DEPRECATED",
            reason="held-out validation no longer passes for the current data",
        )
    library.save()

    retrieval_rows: dict[str, Any] = {}
    retrieval_payloads: dict[str, dict] = {}
    retrieval_analysis = _pick_retrieval_analysis(held_out)
    if retrieval_analysis is not None:
        result = retrieve(library, evidence_from_analysis(retrieval_analysis))
        retrieval_rows["held_out_episode"] = {
            "kind": "archived_episode",
            "scene_ref": result["scene_ref"],
            "status": result["status"],
            "missing_capabilities": result["missing_capabilities"],
        }
        retrieval_payloads["held_out_episode"] = result
        write_json_atomic(output_dir / "retrieval_held_out.json", result)
        composition = compose_planning_graph(
            result,
            library,
            scene_id=retrieval_analysis.get("scene_id"),
        )
    else:
        composition = {
            "schema": SCHEMA_COMPOSITION,
            "created_at_utc": utc_now(),
            "status": "NOT_COMPOSED",
            "reason": "no held-out episode with staging and vehicle evidence",
            "graph_valid": False,
            "motion_authorized": False,
        }
    write_json_atomic(output_dir / "composition_held_out.json", composition)

    compositions: dict[str, Any] = {}
    for name, spec in MEASURED_SCENES.items():
        path = repo_root / spec["geometry"]
        if not path.exists():
            continue
        staging = repo_root / spec["staging_record"] if spec.get("staging_record") else None
        if staging is not None and not staging.is_file():
            continue
        evidence = load_measured_evidence(
            path,
            staging_record=staging,
            staging_key=spec.get("staging_key", "live_start_pose"),
        )
        result = retrieve(library, evidence)
        family_missing = [
            capability
            for capability in result["missing_capabilities"]
            if capability != "staging_pose_available"
        ]
        retrieval_rows[name] = {
            "kind": spec.get("kind", "measured_static_geometry"),
            "scene_ref": result["scene_ref"],
            "status": result["status"],
            "missing_capabilities": result["missing_capabilities"],
            "geometry_width_m": (evidence.get("bay_geometry") or {}).get("width_m"),
            "geometry_depth_m": (evidence.get("bay_geometry") or {}).get("depth_m"),
            "staging_source": (evidence.get("staging_provenance") or {}).get("source_ref"),
            "family_applicable_without_staging": not family_missing
            and not result.get("reasons", []),
        }
        retrieval_payloads[name] = result
        write_json_atomic(output_dir / f"retrieval_{name}.json", result)
        if result["status"] == "READY":
            planned = compose_planning_graph(result, library, scene_id=name)
            compositions[name] = {
                "scene": name,
                "status": planned.get("status"),
                "graph_valid": planned.get("graph_valid"),
                "execution_ready": planned.get("execution_ready"),
                "profile_node_ready": planned.get("profile_node_ready"),
                "downstream": planned.get("downstream"),
            }
            write_json_atomic(output_dir / f"composition_{name}.json", planned)

    supported_metrics = pattern.get("supported_metrics", [])
    summary = {
        "ingestion": {
            **{
                key: index.get(key)
                for key in (
                    "episode_count",
                    "with_entry_trajectory",
                    "unique_entry_fingerprints",
                    "duplicate_entry_episodes",
                )
            },
            "observation_images_referenced": sum(
                int(row.get("observation_image_count") or 0)
                for row in index.get("episodes", [])
            ),
            "raw_model_output_refs": sum(
                int(row.get("raw_model_output_ref_count") or 0)
                for row in index.get("episodes", [])
            ),
        },
        "analysis": {
            "analyzed": analysis_index.get("analyzed"),
            "valid": analysis_index.get("valid"),
            "maneuver_detected": analysis_index.get("maneuver_detected"),
            "label_conflict_episodes": analysis_index.get("label_conflict_episodes"),
        },
        "discovery": {
            "train_scene": train_scene,
            "pattern_id": pattern.get("pattern_id"),
            "discovery_ok": pattern.get("discovery_ok"),
            "independent_clusters": pattern.get("support", {}).get("independent_clusters"),
            "supported_clusters": pattern.get("support", {}).get("supported_clusters"),
            "support_fraction": pattern.get("support", {}).get("support_fraction"),
            "scene_groups": pattern.get("support", {}).get("scene_groups"),
            "envelopes": pattern.get("envelopes"),
            "signatures": pattern.get("signatures"),
            "archive_failure_count": len(archive_failures),
            "archive_failures": archive_failures,
        },
        "candidate": {
            "skill_id": candidate["skill_id"],
            "version": candidate["version"],
            "sha256": candidate["candidate_sha256"],
            "parameter_count": len(candidate["parameter_schema"]),
            "safety_scan_ok": candidate["safety_scan"]["ok"],
            "safety_gates_unchanged": all(
                payload.get("relaxed") is False
                for payload in candidate["safety_gates"].values()
                if isinstance(payload, Mapping)
            ),
        },
        "validation": {
            "validation_scene": validation_scene,
            "ok": validation["ok"],
            "status_recommendation": validation["status_recommendation"],
            "production_ready": validation["production_ready"],
            "clusters": validation["held_out"]["independent_clusters"],
            "incomplete_episodes": len(validation["held_out"]["incomplete_episodes"]),
            "production_blockers": validation["production_blockers"],
        },
        "library": library.summary(),
        "retrieval": retrieval_rows,
        "composition": {
            "scene": (retrieval_analysis or {}).get("scene_id"),
            "status": composition.get("status"),
            "graph_valid": composition.get("graph_valid"),
            "execution_ready": composition.get("execution_ready"),
            "profile_node_ready": composition.get("profile_node_ready"),
            "downstream": composition.get("downstream"),
        },
        "compositions": compositions,
        "reproducibility": {
            "evidence_root": str(evidence_root),
            "repo_root": str(repo_root),
            "train_scene": train_scene,
            "validation_scene": validation_scene,
            "candidate_sha256": candidate["candidate_sha256"],
            "validation_sha256": validation["validation_sha256"],
            "pipeline_sha256": sha256_payload(
                {
                    "candidate": candidate["candidate_sha256"],
                    "validation": validation["validation_sha256"],
                    "retrieval": {
                        name: result.get("retrieval_sha256")
                        for name, result in retrieval_payloads.items()
                    },
                    "composition": composition.get("composition_sha256"),
                }
            ),
        },
    }
    report = {
        "schema": "vln.learning.learn04_report.v1",
        "created_at_utc": utc_now(),
        "summary": summary,
        "validation": validation,
        "composition": composition,
        "retrieval": retrieval_payloads,
        "next_experiments": [
            {
                "gap": "entry_motion_profile_adapter",
                "proposal": "Add a reviewed production consumer for entry_maneuver_profile; this is a code change, not motion.",
            },
            {
                "gap": "different_target_geometry_real_motion",
                "proposal": "Authorize one real run on measured north-strip geometry to test cross-geometry execution.",
            },
            {
                "gap": "staging_pose_for_measured_scenes",
                "proposal": "Capture a measured staging pose for north strip/east11 so the profile can fully resolve.",
            },
            {
                "gap": "east11_entry_direction",
                "proposal": "Resolve a legal measured entry face for east11 before retrieval can proceed.",
            },
        ],
        "limitations": [
            "Offline replay comparison only; no new CARLA motion, model call or Kernel session.",
            "Approach/alignment/refinement trajectories are referenced and summarized, not normalized in this increment.",
            "The held-out scene family uses the same 2.50 x 10.40 m production bay rectangle; different bay dimensions are only available as static measured geometry without real motion.",
            "The north-strip geometry is MEASURED_UNVERIFIED_BOUNDARY and not production_eligible; its live ego pose is read-only evidence, not an approved alignment pose.",
            "Replay-equivalent archives are clustered; support counts refer to independent trajectories, not run count.",
            "The learned profile is planning-only. The existing entry-motion contract does not consume it, so production motion stays blocked.",
            "PRODUCTION_READY is unreachable without a separate authorization record with real motion evidence.",
        ],
        "artifacts": {
            "index": "index.json",
            "analysis": "analysis.json",
            "pattern": "pattern.json",
            "candidate": "candidate.json",
            "validation": "validation.json",
            "library": "skill_library.json",
            "retrieval_held_out": "retrieval_held_out.json",
            "composition_held_out": "composition_held_out.json",
            "retrieval_north_strip": "retrieval_north_strip.json",
            "retrieval_north_strip_live_staging": "retrieval_north_strip_live_staging.json",
            "composition_north_strip_live_staging": "composition_north_strip_live_staging.json",
            "retrieval_east11": "retrieval_east11.json",
        },
        "supported_metric_count": len(supported_metrics),
    }
    _write_report(output_dir, report)
    return report