#!/usr/bin/env python3
"""CAP-12-03-07-03-03I-03-01 bounded Hybrid A* connector search (offline).

Read-only w.r.t. historical evidence. No CARLA connection, vehicle motion,
capture, Taichu call, Agent-Kernel session or motion authorization.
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

from vln.carla.kinodynamic_connector_search import (  # noqa: E402
    MODE_EXPLORATORY,
    MODE_FAIL_CLOSED,
    STATUS_EXACT_CLOSURE_BLOCKED,
    STATUS_GOAL_REGION_BLOCKED,
    STATUS_NO_PATH,
    STATUS_PATH_FOUND,
    STATUS_SEARCH_LIMIT,
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
)
from vln.carla.north_w6_connector_search import Pose2D, load_search_inputs  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    ConnectorCandidate,
    _search_evaluator,
    derive_approach_endpoints,
    evaluate_connector,
    plan_scene_approach,
    scene_from_search_inputs,
    select_search_endpoints,
)

TASK_ID = "CAP-12-03-07-03-03-03I-03-01"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
I02_DIR = C03 / "03i-02-scene-entry-planning-01"
DEFAULT_OUT = C03 / "03i-03-kinodynamic-connector-search-01"

_MODES = (MODE_FAIL_CLOSED, MODE_EXPLORATORY)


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


def _topology_signature(primitives) -> str:
    return "-".join(primitive.kind[0] for primitive in primitives)


def _analytic_regression(evaluations) -> dict:
    try:
        payload = json.loads(
            (I02_DIR / "candidate_results.json").read_text(encoding="utf-8")
        )
        reference = {item["candidate_id"]: item for item in payload["records"]}
    except (OSError, ValueError):
        return {"available": False, "reason": "03I-02 evidence not found"}
    mismatches = []
    for item in evaluations:
        previous = reference.get(item["candidate_id"])
        if previous is None:
            mismatches.append(
                {"candidate_id": item["candidate_id"], "reason": "new_candidate"}
            )
            continue
        for key in (
            "classification",
            "known_obstacle_cell_count",
            "unknown_cell_count",
            "outside_coverage_pose_count",
        ):
            if item[key] != previous[key]:
                mismatches.append(
                    {
                        "candidate_id": item["candidate_id"],
                        "field": key,
                        "now": item[key],
                        "03i02": previous[key],
                    }
                )
    missing = sorted(
        set(reference) - {item["candidate_id"] for item in evaluations}
    )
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
    parser.add_argument("--max-expansions", type=int, default=800)
    parser.add_argument("--max-endpoints", type=int, default=5)
    parser.add_argument("--probe-expansions", type=int, default=2400)
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))
    entry_plan = derive_north_strip_entry_plan(inputs, task_id=TASK_ID)
    if not entry_plan.candidates:
        print("no Entry candidate; nothing to search", file=sys.stderr)
        return 2
    entry_candidate = entry_plan.candidates[0]
    handoff = entry_geometry_handoff(entry_plan.bay, entry_candidate, inputs)
    scene = scene_from_search_inputs(
        inputs, scene_id="north_strip_w6_staging", handoff=handoff
    )
    endpoints = select_search_endpoints(
        scene,
        derive_approach_endpoints(scene),
        max_endpoints=args.max_endpoints,
    )
    config = ConnectorSearchConfig(max_expansions=args.max_expansions)

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "DRY_RUN",
                    "endpoints": [item.endpoint_id for item in endpoints],
                    "config": config.to_metadata(),
                },
                indent=1,
            )
        )
        return 0

    search_records = []
    found_candidates = []
    for endpoint in endpoints:
        for mode in _MODES:
            mode_config = ConnectorSearchConfig(
                max_expansions=config.max_expansions, mode=mode
            )
            result = plan_kinodynamic_connector(
                scene,
                endpoint,
                mode_config,
                evaluate=_search_evaluator(scene, endpoint),
            )
            metadata = result.to_metadata(include_primitives=True)
            metadata["endpoint_id"] = endpoint.endpoint_id
            metadata["endpoint_pose"] = endpoint.to_metadata()
            metadata["topology_signature"] = (
                _topology_signature(result.primitives)
                if result.status == STATUS_PATH_FOUND
                else None
            )
            record = None
            if result.status == STATUS_PATH_FOUND and result.primitives:
                candidate = ConnectorCandidate(
                    candidate_id=(
                        f"K_{endpoint.endpoint_id}_HYBRID_ASTAR_{mode}"
                    ),
                    family_id="HYBRID_ASTAR",
                    start_pose=result.primitives[0].start,
                    endpoint_id=endpoint.endpoint_id,
                    target=Pose2D(
                        endpoint.x, endpoint.y, endpoint.yaw_rad
                    ),
                    primitives=tuple(result.primitives),
                    parameters={
                        "kind": "HYBRID_ASTAR",
                        "mode": mode,
                        "search_status": result.status,
                        "search_expansions": result.expansions,
                    },
                )
                record = evaluate_connector(scene, candidate, endpoint)
                metadata["final_classification"] = record["classification"]
                metadata["final_known_obstacle_cell_count"] = record[
                    "known_obstacle_cell_count"
                ]
                metadata["final_unknown_cell_count"] = record[
                    "unknown_cell_count"
                ]
                metadata["final_outside_coverage_pose_count"] = record[
                    "outside_coverage_pose_count"
                ]
                metadata["min_obstacle_clearance_m"] = record[
                    "min_obstacle_clearance_m"
                ]
                metadata["min_boundary_clearance_m"] = record[
                    "min_boundary_clearance_m"
                ]
                metadata["max_required_steer_deg"] = record[
                    "max_required_steer_deg"
                ]
                metadata["steering_limit_deg"] = record["steering_limit_deg"]
                metadata["forward_only_status"] = record["forward_only"]["status"]
                found_candidates.append(
                    {
                        "candidate_id": candidate.candidate_id,
                        "endpoint_id": endpoint.endpoint_id,
                        "mode": mode,
                        "classification": record["classification"],
                        "blocking_reasons": record["blocking_reasons"],
                        "path_length_m": record["path_length_m"],
                        "primitive_count": len(candidate.primitives),
                        "topology_signature": metadata["topology_signature"],
                        "record": record,
                    }
                )
            search_records.append(metadata)

    # --- budget sensitivity probe (first endpoint, larger budget) ---------
    budget_probe = []
    for mode in _MODES:
        probe_config = ConnectorSearchConfig(
            max_expansions=args.probe_expansions, mode=mode
        )
        probe = plan_kinodynamic_connector(
            scene,
            endpoints[0],
            probe_config,
            evaluate=_search_evaluator(scene, endpoints[0]),
        )
        budget_probe.append(
            {
                "endpoint_id": endpoints[0].endpoint_id,
                **probe.to_metadata(include_primitives=False),
            }
        )

    # --- analytic regression (topology search off) ------------------------
    analytic_plan = plan_scene_approach(
        scene,
        max_endpoints=args.max_endpoints,
        max_candidates=80,
        store_poses=False,
        topology_search=False,
    )
    regression = _analytic_regression(analytic_plan.evaluations)

    # --- integration demo (topology search on) ---------------------------
    demo_plan = plan_scene_approach(
        scene,
        max_endpoints=1,
        max_candidates=5,
        store_poses=False,
        topology_search=True,
        topology_config=ConnectorSearchConfig(
            max_expansions=min(400, args.max_expansions),
            max_closure_nodes=4,
        ),
    )
    hybrid_candidates = [
        item
        for item in demo_plan.evaluations
        if item["family_id"] == "HYBRID_ASTAR"
    ]

    status_counts = Counter(item["status"] for item in search_records)
    mode_status = {
        mode: dict(
            sorted(
                Counter(
                    item["status"]
                    for item in search_records
                    if item["mode"] == mode
                ).items()
            )
        )
        for mode in _MODES
    }
    blocked_totals = {
        mode: {
            "known": sum(
                item["blocked_known"]
                for item in search_records
                if item["mode"] == mode
            ),
            "unknown": sum(
                item["blocked_unknown"]
                for item in search_records
                if item["mode"] == mode
            ),
            "outside": sum(
                item["blocked_outside"]
                for item in search_records
                if item["mode"] == mode
            ),
        }
        for mode in _MODES
    }
    signatures = Counter(
        item["topology_signature"]
        for item in search_records
        if item.get("topology_signature")
    )
    closure_success = sum(item["closure_successes"] for item in search_records)
    closure_attempts = sum(item["closure_attempts"] for item in search_records)
    best = min(
        (
            item
            for item in found_candidates
            if item["classification"]
            in ("FEASIBLE", "PENDING_BOUNDARY_VERIFICATION", "PENDING_DOWNSTREAM")
        ),
        key=lambda item: item["path_length_m"],
        default=None,
    )

    summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "search_config": config.to_metadata(),
        "endpoint_count": len(endpoints),
        "search_run_count": len(search_records),
        "status_counts": dict(sorted(status_counts.items())),
        "status_counts_by_mode": mode_status,
        "blocked_totals_by_mode": blocked_totals,
        "candidates_found": len(found_candidates),
        "distinct_topology_signatures": len(signatures),
        "topology_signatures": dict(sorted(signatures.items())),
        "closure_attempts": closure_attempts,
        "closure_successes": closure_success,
        "analytic_regression": regression,
        "integration_demo": {
            "topology_search": demo_plan.topology_search,
            "topology_result_count": len(demo_plan.topology_results),
            "hybrid_candidate_count": len(hybrid_candidates),
            "analytic_candidate_count": len(demo_plan.evaluations)
            - len(hybrid_candidates),
        },
        "budget_probe": budget_probe,
        "best_feasible_candidate": best,
        "interpretation": (
            "Bounded resolution search. A SEARCH_LIMIT_REACHED or "
            "NO_PATH_IN_SEARCHED_LATTICE result is not a mathematical "
            "infeasibility proof; it describes what this lattice and budget "
            "covered."
        ),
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
                I02_DIR / "candidate_results.json",
                I02_DIR / "entry_plan.json",
                I02_DIR / "README.md",
            )
        },
        "source_sha256": {
            rel(_REPO_ROOT / path): sha256(_REPO_ROOT / path)
            for path in (
                "src/vln/carla/kinodynamic_connector_search.py",
                "src/vln/carla/scene_approach_planning.py",
                "src/vln/carla/north_w6_connector_search.py",
                "src/vln/carla/north_w6_alternative_connector.py",
                "src/vln/carla/entry_route.py",
            )
        },
        "changed_production_file": {
            "path": "src/vln/carla/north_w6_connector_search.py",
            "change": (
                "added 'HYBRID_ASTAR' to the PathCandidate family label enum; "
                "evaluate_candidate logic, thresholds and checks are unchanged"
            ),
        },
        "search_scene": {
            "entry_plan_status": entry_plan.status,
            "entry_candidate_id": entry_candidate.candidate_id,
            "entry_reference_xy_m": [
                round(value, 6) for value in entry_candidate.reference_xy
            ],
            "start_pose": {
                "x": inputs.w6.start.x,
                "y": inputs.w6.start.y,
                "yaw_deg": round(math.degrees(inputs.w6.start.yaw_rad), 6),
            },
            "footprint": inputs.w6.footprint.to_metadata(),
            "wheelbase_m": inputs.w6.wheelbase_m,
            "max_steer_deg": round(math.degrees(inputs.w6.max_steer_rad), 6),
            "min_legal_radius_m": round(inputs.w6.min_legal_radius_m, 6),
        },
        "limitations": [
            "Bounded resolution search; same-key pruning is an approximation.",
            "Full-footprint sampling at 0.10 m is not a continuous proof.",
            "No kinematic controller validation and no vehicle execution.",
            "UNKNOWN is never promoted to CLEAR; exploratory results stay UNKNOWN.",
        ],
    }

    write_json(out_dir / "input_manifest.json", input_manifest)
    write_json(
        out_dir / "search_results.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "records": search_records,
        },
    )
    write_json(
        out_dir / "search_candidates.json",
        {
            "schema_version": "1",
            "task_id": TASK_ID,
            "generated_utc": generated,
            "candidates": found_candidates,
        },
    )
    write_json(
        out_dir / "analytic_regression.json",
        {
            "candidate_count": len(analytic_plan.evaluations),
            "classification_counts": dict(analytic_plan.classification_counts),
            "comparison": regression,
        },
    )
    write_json(
        out_dir / "integration_demo.json",
        {
            "topology_search": demo_plan.topology_search,
            "topology_results": [dict(item) for item in demo_plan.topology_results],
            "hybrid_candidates": [
                {
                    "candidate_id": item["candidate_id"],
                    "classification": item["classification"],
                    "family_id": item["family_id"],
                    "path_length_m": item["path_length_m"],
                    "blocking_reasons": item["blocking_reasons"],
                }
                for item in hybrid_candidates
            ],
        },
    )
    write_json(out_dir / "summary.json", summary)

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
        _report(summary, entry_candidate, endpoints, search_records, found_candidates),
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
                "status": "I03_SEARCH_COMPLETE",
                "out_dir": str(out_dir),
                "search_runs": len(search_records),
                "status_counts": dict(sorted(status_counts.items())),
                "candidates_found": len(found_candidates),
                "analytic_regression_identical": regression.get("identical"),
                "carla_connection": False,
                "vehicle_motion": False,
            },
            indent=1,
        )
    )
    return 0


def _report(summary, entry_candidate, endpoints, search_records, found_candidates) -> str:
    lines = [
        "# CAP-12-03-07-03-03-03I-03-01 - Bounded Hybrid A* Connector Search",
        "",
        "## 1. Verdict",
        "",
        f"- Entry candidate: `{entry_candidate.candidate_id}` "
        f"(reference {[round(v, 3) for v in entry_candidate.reference_xy]})",
        f"- Endpoints searched: **{len(endpoints)}**",
        f"- Search runs (endpoint x mode): **{summary['search_run_count']}**",
        f"- Search status counts: `{json.dumps(summary['status_counts'], sort_keys=True)}`",
        f"- Candidates found: **{summary['candidates_found']}**",
        f"- Distinct topology signatures: **{summary['distinct_topology_signatures']}**",
        f"- Closure attempts / successes: "
        f"{summary['closure_attempts']} / {summary['closure_successes']}",
        f"- 03I-02 analytic regression identical: "
        f"**{summary['analytic_regression'].get('identical')}**",
        "",
        (
            "The bounded search is scene-driven: it expands the measured grid "
            "with the production analytic primitives and accepts a connector "
            "only after an exact closure and the unchanged evaluator. The W6 "
            "result is reported as-is; a search limit or exhausted lattice is "
            "not an infeasibility proof."
        ),
        "",
        "## 2. Search configuration",
        "",
        f"`{json.dumps(summary['search_config'], sort_keys=True)}`",
        "",
        "Blocked evaluations (per mode):",
        f"`{json.dumps(summary['blocked_totals_by_mode'], sort_keys=True)}`",
        "",
        "Budget sensitivity probe (first endpoint):",
        f"`{json.dumps({item['mode']: {k: item[k] for k in ('status', 'expansions', 'nearest_distance_m', 'nearest_heading_error_deg', 'blocked_known', 'blocked_unknown', 'blocked_outside')} for item in summary['budget_probe']}, sort_keys=True)}`",
        "",
        "## 3. Per-run results",
        "",
        "| endpoint | mode | status | expansions | nearest (m) | blocked K/U/O | closure a/s | path (m) | final class |",
        "|---|---|---|---:|---:|---|---:|---:|---|",
    ]
    for item in search_records:
        lines.append(
            "| {endpoint} | {mode} | {status} | {exp} | {near} | {k}/{u}/{o} | {ca}/{cs} | {path} | {cls} |".format(
                endpoint=item["endpoint_id"],
                mode=item["mode"],
                status=item["status"],
                exp=item["expansions"],
                near=item.get("nearest_distance_m"),
                k=item["blocked_known"],
                u=item["blocked_unknown"],
                o=item["blocked_outside"],
                ca=item["closure_attempts"],
                cs=item["closure_successes"],
                path=item.get("path_length_m"),
                cls=item.get("final_classification", "-"),
            )
        )
    lines += [
        "",
        "## 4. Found candidates",
        "",
    ]
    if found_candidates:
        for item in found_candidates:
            lines.append(
                f"- `{item['candidate_id']}` ({item['mode']}): "
                f"{item['classification']}, {item['path_length_m']:.2f} m, "
                f"{item['primitive_count']} primitives, "
                f"signature `{item['topology_signature']}`"
            )
    else:
        lines.append("- None.")
    lines += [
        "",
        "## 5. Integration",
        "",
        f"`{json.dumps(summary['integration_demo'], sort_keys=True)}`",
        "",
        "## 6. Automation evidence",
        "",
        "The synthetic test suite in `tests/vln/test_kinodynamic_connector_search.py` "
        "shows that moving an obstacle gate flips the crossing side, changing the "
        "start/goal/obstacle changes the path, UNKNOWN is allowed only in "
        "exploratory mode and never becomes CLEAR, and the exact closure and "
        "evaluator gates reject blocked suffixes.",
        "",
        "## 7. Boundaries",
        "",
        "Offline only: no CARLA connection, vehicle motion, capture, Taichu call, "
        "Agent-Kernel session or motion authorization. Search success is not "
        "kinematic executability and not a parking success.",
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
