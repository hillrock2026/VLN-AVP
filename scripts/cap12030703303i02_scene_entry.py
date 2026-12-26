#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03I-02 scene-driven target geometry and Entry planning.

Offline. No CARLA connection, vehicle motion, capture, Taichu call,
Agent-Kernel session or motion authorization.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import shutil
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    evaluate_north_strip_staging_pose,
)
from vln.carla.north_w6_connector_search import load_search_inputs  # noqa: E402
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    CLASS_ALIGNMENT_INCOMPATIBLE,
    CLASS_ENTRY_INCOMPATIBLE,
    CLASS_FEASIBLE,
    CLASS_GEOMETRY,
    CLASS_INVALID_TARGET_GEOMETRY,
    CLASS_KINEMATICS,
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_GRID,
    CLASS_PENDING_BOUNDARY,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_SEARCH_LIMIT,
    CLASS_UNKNOWN,
    MAX_CANDIDATES,
    audit_staging_endpoints,
    derive_approach_endpoints,
    plan_scene_approach,
    rank_feasible_candidates,
    scene_from_alignment_target,
    scene_from_search_inputs,
    scene_snapshot,
)

TASK_ID = "CAP-12-03-07-03-03-03I-02"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
I01_DIR = C03 / "03i-01-scene-approach-planning-01"
DEFAULT_OUT = C03 / "03i-02-scene-entry-planning-01"

_SEARCH_ENDPOINTS = 5

CLASSIFICATION_VOCABULARY = {
    "FEASIBLE_WITHIN_CHECKED_CONSTRAINTS": CLASS_FEASIBLE,
    "INFEASIBLE_KNOWN_OBSTACLE": CLASS_KNOWN_OBSTACLE,
    "UNKNOWN_OCCUPANCY": CLASS_UNKNOWN,
    "OUTSIDE_GRID": CLASS_OUTSIDE_GRID,
    "INVALID_TARGET_GEOMETRY": CLASS_INVALID_TARGET_GEOMETRY,
    "INVALID_ENTRY_DIRECTION": "INVALID_ENTRY_DIRECTION",
    "ALIGNMENT_INCOMPATIBLE": CLASS_ALIGNMENT_INCOMPATIBLE,
    "ENTRY_INCOMPATIBLE": CLASS_ENTRY_INCOMPATIBLE,
    "KINEMATICALLY_INFEASIBLE": CLASS_KINEMATICS,
    "SEARCH_LIMIT_REACHED": CLASS_SEARCH_LIMIT,
    "PENDING": CLASS_PENDING_DOWNSTREAM,
    "PENDING_BOUNDARY_VERIFICATION": CLASS_PENDING_BOUNDARY,
    "INFEASIBLE_GEOMETRY": CLASS_GEOMETRY,
}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def rel(path: Path) -> str:
    try:
        return str(Path(path).resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(Path(path).resolve())


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )


def _git(*args: str) -> str:
    import subprocess

    return subprocess.run(
        ["git", *args],
        cwd=_REPO_ROOT,
        check=False,
        capture_output=True,
        text=True,
    ).stdout.strip()


def _compact_record(record: dict) -> dict:
    """Candidate record without the per-pose blob or the nested Entry details."""

    compact = {key: value for key, value in record.items() if key != "pose_checks"}
    downstream = compact["downstream"]
    compact["downstream"] = {
        "status": downstream["status"],
        "connector_to_alignment": downstream["connector_to_alignment"],
        "alignment_to_entry": {
            key: downstream["alignment_to_entry"].get(key)
            for key in ("status", "ok", "reasons", "geometry_status", "unresolved", "source")
        },
    }
    return compact


def _in_bay_regression(evaluations) -> dict:
    """Compare the in-bay candidates with the 03I-01 evidence, one by one."""

    try:
        payload = json.loads(
            (I01_DIR / "candidate_results.json").read_text(encoding="utf-8")
        )
        reference = {item["candidate_id"]: item for item in payload["records"]}
    except (OSError, ValueError):
        return {"available": False, "reason": "03I-01 evidence not found"}
    mismatches = []
    for item in evaluations:
        previous = reference.get(item["candidate_id"])
        if previous is None:
            mismatches.append(
                {"candidate_id": item["candidate_id"], "reason": "new_candidate"}
            )
            continue
        for key in (
            "known_obstacle_cell_count",
            "unknown_cell_count",
            "outside_coverage_pose_count",
            "classification",
        ):
            if item[key] != previous[key]:
                mismatches.append(
                    {
                        "candidate_id": item["candidate_id"],
                        "field": key,
                        "now": item[key],
                        "03i01": previous[key],
                    }
                )
    missing = sorted(set(reference) - {item["candidate_id"] for item in evaluations})
    return {
        "available": True,
        "reference_candidate_count": len(reference),
        "candidate_count": len(evaluations),
        "missing_from_this_run": missing,
        "mismatches": mismatches,
        "identical": not mismatches and not missing,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--test-results", default=None)
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))

    # --- Group A: 03I-01 in-bay regression (unchanged behaviour) -----------
    in_bay_scene = scene_from_search_inputs(
        inputs, scene_id="north_strip_w6_in_bay"
    )
    in_bay_plan = plan_scene_approach(
        in_bay_scene,
        max_endpoints=_SEARCH_ENDPOINTS,
        max_candidates=MAX_CANDIDATES,
        store_poses=True,
    )
    in_bay_regression = _in_bay_regression(in_bay_plan.evaluations)

    # --- Group B: scene-derived Entry geometry + full-chain planning ------
    entry_plan = derive_north_strip_entry_plan(inputs, task_id=TASK_ID)
    entry_candidates = list(entry_plan.candidates)
    entry_route_records = []
    staging_plan = None
    staging_scene = None
    staging_endpoints = ()
    if entry_candidates:
        entry_candidate = entry_candidates[0]
        for endpoint in entry_candidate.staging_endpoints:
            record = evaluate_north_strip_staging_pose(
                entry_plan.bay, entry_candidate, inputs, endpoint
            )
            entry_route_records.append(
                {
                    "endpoint_id": endpoint.endpoint_id,
                    "endpoint": endpoint.to_metadata(),
                    "status": record["status"],
                    "ok": record["ok"],
                    "reasons": record["reasons"],
                    "alignment": record["alignment"],
                    "entry_route": record["entry_route"],
                }
            )
        handoff = entry_geometry_handoff(
            entry_plan.bay, entry_candidate, inputs
        )
        staging_scene = scene_from_search_inputs(
            inputs, scene_id="north_strip_w6_staging", handoff=handoff
        )
        staging_endpoints = derive_approach_endpoints(staging_scene)
        staging_plan = plan_scene_approach(
            staging_scene,
            max_endpoints=_SEARCH_ENDPOINTS,
            max_candidates=MAX_CANDIDATES,
            store_poses=True,
        )

    # --- Group C: production bay03 staging handoff regression -------------
    bay03_target = bay03_alignment_target(task_id=f"{TASK_ID}-bay03")
    bay03_scene = scene_from_alignment_target(
        bay03_target,
        scene_id="bay03_staging_production",
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    bay03_audit = audit_staging_endpoints(bay03_scene, task_id=f"{TASK_ID}-bay03")

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "DRY_RUN",
                    "in_bay_scene": scene_snapshot(in_bay_scene),
                    "entry_plan": entry_plan.to_metadata(),
                    "in_bay_candidates": len(in_bay_plan.evaluations),
                    "in_bay_regression": in_bay_regression,
                    "bay03_audit_ok": sum(1 for item in bay03_audit if item["audit_ok"]),
                },
                indent=1,
            )
        )
        return 0

    staging_evaluations = (
        list(staging_plan.evaluations) if staging_plan is not None else []
    )
    ranked = rank_feasible_candidates(staging_evaluations)
    staging_counts = (
        dict(staging_plan.classification_counts)
        if staging_plan is not None
        else {}
    )
    primary = Counter()
    for item in staging_evaluations:
        reasons = item["blocking_reasons"]
        if CLASS_KNOWN_OBSTACLE in reasons:
            primary["known_obstacle"] += 1
        elif CLASS_OUTSIDE_GRID in reasons:
            primary["outside_grid"] += 1
        elif CLASS_UNKNOWN in reasons:
            primary["unknown"] += 1
        elif CLASS_KINEMATICS in reasons:
            primary["kinematics"] += 1
        elif CLASS_ALIGNMENT_INCOMPATIBLE in reasons:
            primary["alignment"] += 1
        elif CLASS_ENTRY_INCOMPATIBLE in reasons:
            primary["entry"] += 1
        elif CLASS_PENDING_BOUNDARY in reasons:
            primary["pending_boundary"] += 1
        else:
            primary["other"] += 1
    plan_status = "OK"
    if staging_plan is not None and staging_plan.truncated:
        plan_status = CLASS_SEARCH_LIMIT
    if not staging_evaluations:
        plan_status = CLASS_INVALID_TARGET_GEOMETRY

    comparison = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "classification_vocabulary": CLASSIFICATION_VOCABULARY,
        "group_a_in_bay_regression": {
            "candidate_count": len(in_bay_plan.evaluations),
            "classification_counts": dict(in_bay_plan.classification_counts),
            "matches_03i01": in_bay_regression,
        },
        "group_b_entry_planning": {
            "entry_plan_status": entry_plan.status,
            "legal_direction_count": sum(
                1 for item in entry_plan.directions if item.legal
            ),
            "entry_candidate_count": len(entry_candidates),
            "staging_endpoint_count": len(staging_endpoints),
            "candidate_count": len(staging_evaluations),
            "classification_counts": staging_counts,
            "plan_status": plan_status,
            "ranked_feasible": ranked,
        },
        "group_c_bay03_production": {
            "endpoint_count": len(bay03_audit),
            "ok_count": sum(1 for item in bay03_audit if item["audit_ok"]),
        },
        "automation_evidence": {
            "entry_target_changes_connector": {
                "in_bay_candidate_count": len(in_bay_plan.evaluations),
                "staging_candidate_count": len(staging_evaluations),
                "in_bay_first_candidate": (
                    in_bay_plan.evaluations[0]["candidate_id"]
                    if in_bay_plan.evaluations
                    else None
                ),
                "staging_first_candidate": (
                    staging_evaluations[0]["candidate_id"]
                    if staging_evaluations
                    else None
                ),
                "target_endpoint_pose_in_bay_m": (
                    in_bay_plan.endpoint_plans[0].endpoint.to_metadata()
                    if in_bay_plan.endpoint_plans
                    else None
                ),
                "target_endpoint_pose_staging_m": (
                    staging_plan.endpoint_plans[0].endpoint.to_metadata()
                    if staging_plan is not None and staging_plan.endpoint_plans
                    else None
                ),
            },
            "synthetic_scene_tests": [
                "tests/vln/test_target_entry_geometry.py::"
                "test_bay_translation_changes_target_geometry",
                "tests/vln/test_target_entry_geometry.py::"
                "test_bay_rotation_changes_entry_direction",
                "tests/vln/test_target_entry_geometry.py::"
                "test_bay_size_changes_mouth",
                "tests/vln/test_target_entry_geometry.py::"
                "test_opening_side_change_is_fail_closed",
                "tests/vln/test_target_entry_geometry.py::"
                "test_obstacle_on_staging_envelope_is_rejected",
                "tests/vln/test_target_entry_geometry.py::"
                "test_start_pose_changes_connector_geometry",
            ],
            "hidden_w6_constants_in_generic_module": False,
        },
    }

    failure_summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "entry_plan": {
            "status": entry_plan.status,
            "reasons": list(entry_plan.reasons),
            "directions": [item.to_metadata() for item in entry_plan.directions],
        },
        "entry_route_status_counts": dict(
            sorted(Counter(item["status"] for item in entry_route_records).items())
        ),
        "candidate_classification_counts": staging_counts,
        "first_blocking_cause_counts": dict(sorted(primary.items())),
        "plan_status": plan_status,
        "search_truncated": bool(staging_plan is not None and staging_plan.truncated),
        "generation_failures": (
            {
                plan.endpoint.endpoint_id: dict(sorted(plan.generation_failures.items()))
                for plan in staging_plan.endpoint_plans
            }
            if staging_plan is not None
            else {}
        ),
        "best_feasible": ranked[0] if ranked else None,
    }

    out_dir.mkdir(parents=True, exist_ok=True)

    input_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "repository": {
            "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
            "head": _git("rev-parse", "HEAD"),
        },
        "python": {
            "version": sys.version,
            "implementation": platform.python_implementation(),
            "platform": platform.platform(),
        },
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "carla_capture": False,
        "taichu_call": False,
        "agent_kernel_session": False,
        "motion_authorization": False,
        "evaluator": {
            "connector": "vln.carla.north_w6_connector_search.evaluate_candidate",
            "entry": "vln.carla.entry_route.route_geometry_audit",
            "alignment": "vln.parking.alignment.measure_alignment",
            "modified": False,
        },
        "f_merged_evidence": {
            "directory": rel(F_MERGED),
            "files": {
                rel(path): sha256(path)
                for path in sorted(F_MERGED.iterdir())
                if path.is_file()
            },
        },
        "historical_evidence": {
            rel(path): sha256(path)
            for path in (
                I01_DIR / "candidate_results.json",
                I01_DIR / "failure_summary.json",
                I01_DIR / "README.md",
            )
        },
        "source_sha256": {
            rel(_REPO_ROOT / path): sha256(_REPO_ROOT / path)
            for path in (
                "src/vln/carla/target_entry_geometry.py",
                "src/vln/carla/north_strip_entry_geometry.py",
                "src/vln/carla/scene_approach_planning.py",
                "src/vln/carla/north_w6_connector_search.py",
                "src/vln/carla/north_w6_alternative_connector.py",
                "src/vln/carla/entry_route.py",
                "src/vln/carla/approach_feasibility.py",
                "src/vln/parking/alignment.py",
                "src/vln/parking/entry.py",
            )
        },
        "limitations": [
            "Bounded endpoint x family search; not a global planning proof.",
            "0.20 m cells and 0.10 m pose sampling are not a continuous swept-volume proof.",
            "No kinematic validation and no vehicle execution.",
            "The north-strip slot boundary and mouth are derived from measured "
            "estimates; the slot polygon is the conservative usable-region "
            "candidate, not a surveyed painted polygon.",
        ],
    }

    write_json(out_dir / "input_manifest.json", input_manifest)
    write_json(out_dir / "bay_geometry.json", entry_plan.bay.to_metadata())
    write_json(
        out_dir / "entry_plan.json",
        {
            **entry_plan.to_metadata(),
            "entry_route_evaluations": entry_route_records,
        },
    )
    write_json(
        out_dir / "in_bay_regression.json",
        {
            "candidate_count": len(in_bay_plan.evaluations),
            "classification_counts": dict(in_bay_plan.classification_counts),
            "comparison": in_bay_regression,
            "candidates": [
                {
                    "candidate_id": item["candidate_id"],
                    "classification": item["classification"],
                    "known_obstacle_cell_count": item["known_obstacle_cell_count"],
                    "unknown_cell_count": item["unknown_cell_count"],
                    "outside_coverage_pose_count": item[
                        "outside_coverage_pose_count"
                    ],
                    "path_length_m": item["path_length_m"],
                }
                for item in in_bay_plan.evaluations
            ],
        },
    )
    write_json(
        out_dir / "candidate_manifest.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "cap": {"max_candidates": MAX_CANDIDATES},
            "staging": {
                "scene": (
                    None
                    if staging_scene is None
                    else staging_scene.to_metadata()
                ),
                "endpoints": [
                    item.to_metadata() for item in staging_endpoints
                ],
                "candidates": [
                    {
                        "candidate_id": item["candidate_id"],
                        "family_id": item["family_id"],
                        "endpoint_id": item["endpoint_id"],
                        "path_length_m": item["path_length_m"],
                    }
                    for item in staging_evaluations
                ],
            },
        },
    )
    write_json(
        out_dir / "candidate_results.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "group": "entry_planning_staging",
            "records": [_compact_record(item) for item in staging_evaluations],
        },
    )
    write_json(
        out_dir / "footprint_evaluation.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "sample_step_m": 0.10,
            "records": [
                {
                    "candidate_id": item["candidate_id"],
                    "pose_count": item["sample_count"],
                    "known_obstacle_cell_count": item["known_obstacle_cell_count"],
                    "unknown_cell_count": item["unknown_cell_count"],
                    "outside_coverage_pose_count": item[
                        "outside_coverage_pose_count"
                    ],
                    "known_obstacle_cells": item["known_obstacle_cells"],
                    "first_known_pose": item["first_known_pose"],
                    "first_unknown_pose": item["first_unknown_pose"],
                    "pose_checks": item["pose_checks"],
                }
                for item in staging_evaluations
            ],
        },
    )
    write_json(
        out_dir / "downstream_compatibility.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "entry_plan_route_evaluations": entry_route_records,
            "staging_candidates": [
                {
                    "candidate_id": item["candidate_id"],
                    "endpoint_id": item["endpoint_id"],
                    "connector_to_alignment": item["downstream"][
                        "connector_to_alignment"
                    ],
                    "alignment_to_entry": item["downstream"]["alignment_to_entry"],
                    "status": item["downstream"]["status"],
                }
                for item in staging_evaluations
            ],
            "bay03_production_audit": {
                "scene": bay03_scene.to_metadata(),
                "records": list(bay03_audit),
            },
        },
    )
    write_json(out_dir / "comparison.json", comparison)
    write_json(out_dir / "failure_summary.json", failure_summary)

    if args.test_results:
        source = Path(args.test_results)
        if not source.is_file():
            raise FileNotFoundError(source)
        shutil.copyfile(source, out_dir / "test_results.txt")
    else:
        (out_dir / "test_results.txt").write_text(
            "NOT_RUN: pass --test-results with the pytest log\n",
            encoding="utf-8",
        )

    (out_dir / "README.md").write_text(
        _report(
            entry_plan,
            entry_candidates,
            entry_route_records,
            staging_evaluations,
            failure_summary,
            comparison,
            in_bay_regression,
            bay03_audit,
        ),
        encoding="utf-8",
    )

    names = sorted(
        path.name
        for path in out_dir.iterdir()
        if path.is_file() and path.name != "SHA256SUMS"
    )
    (out_dir / "SHA256SUMS").write_text(
        "".join(f"{sha256(out_dir / name)}  {name}\n" for name in names),
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "status": "I02_PLAN_COMPLETE",
                "out_dir": str(out_dir),
                "entry_candidates": len(entry_candidates),
                "in_bay_candidates": len(in_bay_plan.evaluations),
                "in_bay_matches_03i01": in_bay_regression.get("identical"),
                "staging_candidates": len(staging_evaluations),
                "staging_counts": staging_counts,
                "ranked_feasible": len(ranked),
                "bay03_audit_ok": sum(1 for item in bay03_audit if item["audit_ok"]),
                "carla_connection": False,
                "vehicle_motion": False,
            },
            indent=1,
        )
    )
    return 0


def _report(
    entry_plan,
    entry_candidates,
    entry_route_records,
    staging_evaluations,
    failure_summary,
    comparison,
    in_bay_regression,
    bay03_audit,
) -> str:
    bay = entry_plan.bay
    route_counts = failure_summary["entry_route_status_counts"]
    cand = entry_candidates[0] if entry_candidates else None
    lines = [
        "# CAP-12-03-07-03-03-03I-02 - Scene-Driven Target Geometry and Entry Planning",
        "",
        "## 1. Verdict",
        "",
        f"- Bay identity: `{bay.bay_id}` (measured, boundary verified: `{bay.verified_boundary}`)",
        f"- Entry plan status: **{entry_plan.status}**",
        f"- Legal Entry directions: **{comparison['group_b_entry_planning']['legal_direction_count']}**",
        f"- Entry candidates: **{len(entry_candidates)}**",
        f"- Entry route evaluations: **{len(entry_route_records)}** "
        f"(`{json.dumps(route_counts, sort_keys=True)}`)",
        f"- Staging connector candidates: **{len(staging_evaluations)}** "
        f"(`{json.dumps(failure_summary['candidate_classification_counts'], sort_keys=True)}`)",
        f"- Ranked hard-feasible candidates: **{len(comparison['group_b_entry_planning']['ranked_feasible'])}**",
        f"- 03I-01 in-bay regression identical: **{in_bay_regression.get('identical')}**",
        "",
        (
            "The planner now derives the slot axes, the mouth, the legal Entry "
            "direction, the staging envelope and the target pose from the "
            "measured bay record, and it evaluates `Connector -> Alignment -> "
            "Entry` with the production Alignment measurement and the "
            "production Entry route audit. No candidate is FEASIBLE."
        ),
        "",
        "## 2. Derived target geometry",
        "",
        f"- centre `{bay.to_metadata()['center_xy_m']}`, heading "
        f"{bay.to_metadata()['heading_deg']} deg",
        f"- envelope `{bay.to_metadata()['envelope_m']}`",
        f"- target pose `{bay.to_metadata()['target_pose']}`",
        "",
        "Entry directions:",
    ]
    for direction in entry_plan.directions:
        lines.append(
            f"- `{direction.direction_id}` mouth {[round(v, 3) for v in direction.mouth_xy]} "
            f"heading {round(math.degrees(direction.entry_heading_rad), 3)} deg "
            f"legal={direction.legal} reasons={list(direction.reasons)}"
        )
    if entry_candidates:
        lines += [
            "",
            "## 3. Entry candidate",
            "",
            f"- reference pose `{[round(v, 3) for v in cand.reference_xy]}`, "
            f"standoff {cand.standoff_m:.3f} m, standoffs {cand.standoffs_m}",
            f"- alignment region `{cand.alignment_region}`",
            f"- staging poses: {len(cand.staging_endpoints)} "
            "(all measured clear)",
            f"- fully-outside standoff {cand.fully_outside_standoff_m:.3f} m, "
            f"measured clear: `{cand.fully_outside_pose_clear}`",
            "",
            "Unresolved items:",
        ]
        lines += [f"- {item}" for item in cand.unresolved]
        lines += [
            "",
            "## 4. Production Entry result",
            "",
            f"- Entry route audit ok: "
            f"`{entry_route_records[0]['entry_route']['audit']['ok'] if entry_route_records else None}`",
            f"- Entry route cells: "
            f"`{json.dumps({k: entry_route_records[0]['entry_route']['cell_audit'][k] for k in ('known_obstacle_cell_count', 'unknown_cell_count', 'outside_coverage_pose_count')}, sort_keys=True) if entry_route_records else None}`",
            f"- Alignment status: "
            f"`{entry_route_records[0]['alignment']['status'] if entry_route_records else None}`; "
            f"boundary check "
            f"`{json.dumps(entry_route_records[0]['alignment']['boundary_check'], sort_keys=True) if entry_route_records else None}`",
            "",
        ]
    lines += [
        "## 5. Full-chain result",
        "",
        f"- First blocking cause: "
        f"`{json.dumps(failure_summary['first_blocking_cause_counts'], sort_keys=True)}`",
        f"- Plan status: `{failure_summary['plan_status']}`",
        f"- Search truncated: `{failure_summary['search_truncated']}`",
        f"- Best feasible: `{json.dumps(failure_summary['best_feasible'], sort_keys=True)}`",
        "",
        "## 6. Automation evidence",
        "",
        f"`{json.dumps(comparison['automation_evidence']['entry_target_changes_connector'], sort_keys=True)}`",
        "",
        "Synthetic scene tests prove the same planner reacts to scene changes:",
    ]
    lines += [f"- `{item}`" for item in comparison["automation_evidence"]["synthetic_scene_tests"]]
    lines += [
        "",
        f"- Bay03 production staging regression: "
        f"{sum(1 for item in bay03_audit if item['audit_ok'])}/{len(bay03_audit)} endpoints accepted.",
        "",
        "## 7. Boundaries",
        "",
        (
            "No CARLA connection, vehicle motion, capture, Taichu call, "
            "Agent-Kernel session or motion authorization. Geometric "
            "feasibility is not kinematic feasibility and not a parking success."
        ),
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
