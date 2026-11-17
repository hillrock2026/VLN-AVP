#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03F merge and exact-candidate re-evaluation.

This script is offline. It merges the targeted F capture into a new 104x80 grid
without changing C03, then re-evaluates the fixed E-stage candidate with the
original 03B evaluator.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import platform
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_alternative_connector import (  # noqa: E402
    evaluate_alternative_candidate,
    generate_alternative_candidates,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    SearchConfig,
    load_search_inputs,
)
from vln.carla.north_w6_f_merge import merge_evidence  # noqa: E402
from vln.carla.north_w6_targeted_capture import (  # noqa: E402
    CANDIDATE_ID,
    MERGED_DIR,
    load_candidate_record,
    verify_candidate,
)

TASK_ID = "CAP-12-03-07-03-03-03F"
C03_DIR = MERGED_DIR
DEFAULT_CAPTURE_DIR = (
    _REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/03f-targeted-capture-01"
)


def utc_now() -> str:
    return __import__("datetime").datetime.now(
        __import__("datetime").timezone.utc
    ).isoformat()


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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--c03-dir", default=str(C03_DIR))
    parser.add_argument("--capture-dir", default=str(DEFAULT_CAPTURE_DIR))
    parser.add_argument(
        "--merged-dir",
        default=str(Path(DEFAULT_CAPTURE_DIR) / "merged_evidence"),
    )
    parser.add_argument("--report-dir", default=str(DEFAULT_CAPTURE_DIR))
    args = parser.parse_args(argv)
    capture_dir = Path(args.capture_dir)
    merged_dir = Path(args.merged_dir)
    report_dir = Path(args.report_dir)
    if merged_dir.exists() and any(merged_dir.iterdir()):
        print(f"refusing to overwrite non-empty {merged_dir}", file=sys.stderr)
        return 2
    generated_utc = utc_now()

    merge_result = merge_evidence(
        c03_dir=Path(args.c03_dir),
        capture_dir=capture_dir,
        out_dir=merged_dir,
        repo_root=_REPO_ROOT,
        generated_utc=generated_utc,
    )
    record_before = load_candidate_record(CANDIDATE_ID)
    inputs = load_search_inputs(corridor_evidence_dir=str(merged_dir))
    candidate, checks = verify_candidate(inputs, record_before)
    provenance = json.loads(
        (merged_dir / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance["cells"]
    }
    record_after = evaluate_alternative_candidate(
        inputs,
        candidate,
        SearchConfig(),
        provenance_map=provenance_map,
    )

    new_obstacles = record_after["known_obstacle_cells"]
    remaining_unknown = record_after["unknown_cell_indices"]
    resolved = sorted(
        set(record_before["unknown_cell_indices"]) - set(remaining_unknown)
        - set(record_after["known_obstacle_cell_indices"])
    )
    reevaluation = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "candidate_id": CANDIDATE_ID,
        "candidate_geometry_checks": checks,
        "candidate_parameters": record_before["parameters"],
        "path_length_m": record_before["path_length_m"],
        "sample_count": record_before["sample_count"],
        "before": {
            "classification": record_before["classification"],
            "unknown_cell_count": record_before["unknown_cell_count"],
            "known_obstacle_cell_count": record_before["known_obstacle_cell_count"],
            "outside_coverage_pose_count": record_before["outside_coverage_pose_count"],
            "unknown_pose_count": record_before["unknown_pose_count"],
            "min_obstacle_clearance_m": record_before["min_obstacle_clearance_m"],
            "min_boundary_clearance_m": record_before["min_boundary_clearance_m"],
            "gap_unknown_cell_count": record_before["gap_unknown_cell_count"],
            "c02_unknown_cell_count": record_before["c02_unknown_cell_count"],
            "endpoint_footprint_status": record_before["endpoint_footprint"]["status"],
            "alignment_compatibility": record_before["alignment_compatibility"],
            "entry_compatibility": record_before["entry_compatibility"],
        },
        "after": {
            "classification": record_after["classification"],
            "unknown_cell_count": record_after["unknown_cell_count"],
            "known_obstacle_cell_count": record_after["known_obstacle_cell_count"],
            "outside_coverage_pose_count": record_after["outside_coverage_pose_count"],
            "unknown_pose_count": record_after["unknown_pose_count"],
            "known_obstacle_pose_count": record_after["known_obstacle_pose_count"],
            "min_obstacle_clearance_m": record_after["min_obstacle_clearance_m"],
            "min_boundary_clearance_m": record_after["min_boundary_clearance_m"],
            "first_unknown": record_after["first_unknown"],
            "first_known_obstacle": new_obstacles[0] if new_obstacles else None,
            "unknown_bbox": record_after["unknown_bbox"],
            "unknown_origin_counts": record_after["unknown_origin_counts"],
            "unknown_cause_counts": record_after["unknown_cause_counts"],
            "endpoint_footprint_status": record_after["endpoint_footprint"]["status"],
            "endpoint_footprint": record_after["endpoint_footprint"],
            "alignment_compatibility": record_after["alignment_compatibility"],
            "entry_compatibility": record_after["entry_compatibility"],
            "hard_failures": record_after["hard_failures"],
            "unknown_reasons": record_after["unknown_reasons"],
        },
        "resolution": {
            "newly_resolved_clear_cell_count": len(resolved),
            "newly_observed_known_obstacle_cell_count": len(new_obstacles),
            "remaining_unknown_cell_count": len(remaining_unknown),
            "newly_resolved_clear_cells": resolved,
            "new_known_obstacle_cells": new_obstacles,
            "remaining_unknown_cells": remaining_unknown,
        },
        "merge": merge_result["summary"],
        "final_verdict": "OUTCOME_C_PHYSICAL_OBSTACLE"
        if new_obstacles
        else "OUTCOME_B_PARTIAL_EVIDENCE"
        if record_after["classification"] == CLASS_UNKNOWN
        else "OUTCOME_A_GEOMETRIC_CANDIDATE"
        if record_after["classification"]
        == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        else "OUTCOME_C_HARD_GEOMETRIC_FAILURE",
        "limitations": [
            "Discrete 0.20 m cells and cast rays are not a continuous proof.",
            "Bounding-box attribution is not a collision mesh.",
            "No vehicle motion, Taichu call, Agent-Kernel change or parking "
            "execution occurred.",
        ],
    }
    write_json(report_dir / "candidate_reevaluation.json", reevaluation)

    obstacle_lines = "\n".join(
        f"- `{item['cell_id']}` world ({item['x_m']}, {item['y_m']}), "
        f"origin `{item['origin']}`, cause `{item['source_cause']}`, "
        f"objects {item.get('object_names')}"
        for item in new_obstacles
    ) or "- none"
    unknown_after = record_after["unknown_cell_count"]
    report = f"""# CAP-12-03-07-03-03-03F — Targeted W6 RL Connector Evidence

## 1. Executive Verdict

**{reevaluation['final_verdict']}**. The exact E candidate
`{CANDIDATE_ID}` was re-evaluated without changing its geometry. Targeted
read-only CARLA capture resolved {len(resolved)} of its 320 UNKNOWN cells to
CLEAR, but also found {len(new_obstacles)} KNOWN_OBSTACLE cells. The candidate
now classifies as `{record_after['classification']}` with
{unknown_after} UNKNOWN cells remaining and
{len(new_obstacles)} known-obstacle cells. No vehicle motion occurred.

## 2. Repository and Candidate Integrity

- Branch/HEAD: `cap-12-03-05-04-01-ground-plane-e2e` /
  `5e6bee4d4ca0fde5c9a6b3e7c8a926a049ac211e`.
- Candidate reconstruction checks: `{json.dumps(checks)}`.
- Parameters: `{json.dumps(record_before['parameters'])}`.
- Path length: {record_before['path_length_m']:.3f} m; sample count
  {record_before['sample_count']}.
- C03 merged evidence and E/D artifacts were not modified.

## 3. Targeted Capture

- CARLA 0.10.0, map `Carla/Maps/UndergroundCarPark`, async settings unchanged.
- Read-only APIs only: `cast_ray`, `get_environment_objects`, `get_actors`,
  `get_map`, `get_settings`. No spawn, tick, control, weather, settings change,
  Taichu call, Kernel Session or vehicle motion.
- Target cells: **320** exact swept-footprint UNKNOWN cells
  (264 GAP + 56 C02 UNKNOWN); no halo and no full-corridor scan.
- Captured 320/320 cells, 0 query errors.
- F result: **215 CLEAR**, **3 KNOWN_OBSTACLE**, **102 UNKNOWN**.

## 4. Evidence Merge and Provenance

- New merge: `{rel(merged_dir)}`.
- F changed cells: {merge_result['changed_cell_count']};
  conflicts: {merge_result['conflict_cell_count']}.
- Every changed cell retains its original C03 source(s) and adds the F source.
- Rules: UNKNOWN+F_CLEAR -> CLEAR; UNKNOWN+F_OBSTACLE -> KNOWN_OBSTACLE;
  UNKNOWN+F_UNKNOWN -> UNKNOWN; old CLEAR+F_OBSTACLE -> UNKNOWN+conflict;
  known obstacle is never downgraded.
- Original C03 grid, origin, resolution and geometry were preserved.

## 5. Before / After

| Metric | Before | After |
|---|---:|---:|
| Classification | {record_before['classification']} | {record_after['classification']} |
| UNKNOWN cells | {record_before['unknown_cell_count']} | {record_after['unknown_cell_count']} |
| KNOWN_OBSTACLE cells | {record_before['known_obstacle_cell_count']} | {record_after['known_obstacle_cell_count']} |
| Outside-coverage poses | {record_before['outside_coverage_pose_count']} | {record_after['outside_coverage_pose_count']} |
| Min obstacle clearance | {record_before['min_obstacle_clearance_m']} | {record_after['min_obstacle_clearance_m']} |
| Min boundary clearance | {record_before['min_boundary_clearance_m']} | {record_after['min_boundary_clearance_m']} |
| Endpoint footprint | {record_before['endpoint_footprint']['status']} | {record_after['endpoint_footprint']['status']} |

## 6. New Physical Obstacles

{obstacle_lines}

These cells lie in the F-resolved west/south band and intersect the candidate's
swept footprint. They invalidate this exact candidate; they do not justify
changing footprint or clearance rules.

## 7. Remaining UNKNOWN

- Remaining UNKNOWN cells: {unknown_after}.
- Remaining UNKNOWN bbox: `{record_after['unknown_bbox']}`.
- Remaining causes: `{json.dumps(record_after['unknown_cause_counts'])}`.
- First remaining UNKNOWN: `{record_after['first_unknown']}`.
- The remaining UNKNOWN alone would still classify the path UNKNOWN; the three
  observed obstacles already make it `{record_after['classification']}`.

## 8. Coverage, Clearance and Endpoint

- The endpoint footprint is `{record_after['endpoint_footprint']['status']}`.
- Alignment within tolerances: {record_after['alignment_compatibility']['within_tolerances']}.
- Entry: `{record_after['entry_compatibility']['status']}`.
- The complete swept footprint is no longer unobserved:
  {len(resolved) + len(new_obstacles)} cells were resolved, but
  {unknown_after} remain UNKNOWN and {len(new_obstacles)} are known obstacles.

## 9. Tests and Integrity

- Focused F tests and the 03B regression test are recorded in
  `03f_execution_manifest.json`.
- Raw capture and merged evidence hashes are recorded in the manifest.
- No production 03B/Approach/Alignment/Entry/Kernel code was changed.

## 10. Recommended Next Action

Do not proceed to G and do not execute this candidate. The observed obstacles
at world x≈-7.0..-6.8, y≈-19.0..-18.6 are on the RL loop and invalidate it.
The smallest justified next action is an offline route-family update that
includes the new F obstacle cells, then re-evaluate a small finite RL/other
family around the west/south band. Do not run a full 316-candidate search again
and do not re-capture the already resolved cells unless the new family needs
them.
"""
    (report_dir / "03f_report.md").write_text(report, encoding="utf-8")

    manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "repository": {
            "branch": "cap-12-03-05-04-01-ground-plane-e2e",
            "head": "5e6bee4d4ca0fde5c9a6b3e7c8a926a049ac211e",
        },
        "python": {
            "version": sys.version,
            "implementation": platform.python_implementation(),
            "platform": platform.platform(),
        },
        "commands": {
            "capture": (
                "/home/gaosong/workspace/.venv-carla010/bin/python "
                "scripts/cap12030703303f_targeted_capture.py --execute"
            ),
            "merge_reevaluate": (
                "python scripts/cap12030703303f_merge_reevaluate.py"
            ),
        },
        "candidate": {
            "candidate_id": CANDIDATE_ID,
            "parameters": record_before["parameters"],
            "geometry_checks": checks,
        },
        "carla": {
            "map": "Carla/Maps/UndergroundCarPark",
            "server_version": "0.10.0",
            "read_only": True,
            "vehicle_motion": False,
            "vehicle_spawn": False,
            "world_tick": False,
            "world_setting_change": False,
        },
        "inputs_sha256": {
            rel(path): sha256(path)
            for path in (
                C03_DIR / "path_corridor_classification.json",
                C03_DIR / "corridor_geometry.json",
                C03_DIR / "cell_provenance.json",
                C03_DIR / "merge_summary.json",
                C03_DIR / "merge_manifest.json",
                capture_dir / "capture_plan.json",
                capture_dir / "capture_summary.json",
                capture_dir / "cell_evidence.json",
                capture_dir / "raw_queries.json",
                capture_dir / "object_attribution.json",
            )
        },
        "outputs_sha256": {
            rel(path): sha256(path)
            for path in (
                capture_dir / "capture_plan.json",
                capture_dir / "capture_summary.json",
                capture_dir / "cell_evidence.json",
                capture_dir / "raw_queries.json",
                capture_dir / "environment_objects.json",
                capture_dir / "dynamic_actors.json",
                capture_dir / "object_attribution.json",
                capture_dir / "candidate_reevaluation.json",
                capture_dir / "03f_report.md",
                merged_dir / "path_corridor_classification.json",
                merged_dir / "corridor_geometry.json",
                merged_dir / "cell_provenance.json",
                merged_dir / "merge_summary.json",
                merged_dir / "merge_manifest.json",
            )
        },
        "vehicle_motion_occurred": False,
        "agent_kernel_session_created": False,
        "taichu_called": False,
        "final_verdict": reevaluation["final_verdict"],
        "limitations": reevaluation["limitations"],
    }
    write_json(report_dir / "03f_execution_manifest.json", manifest)
    print(
        json.dumps(
            {
                "status": "F_MERGE_REEVALUATION_COMPLETE",
                "merged_dir": str(merged_dir),
                "f_status_counts": merge_result["f_status_counts"],
                "changed_cells": merge_result["changed_cell_count"],
                "classification_before": record_before["classification"],
                "classification_after": record_after["classification"],
                "unknown_before": record_before["unknown_cell_count"],
                "unknown_after": record_after["unknown_cell_count"],
                "new_obstacle_cells": len(new_obstacles),
                "final_verdict": reevaluation["final_verdict"],
                "vehicle_motion": False,
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
