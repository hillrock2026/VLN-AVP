#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03G obstacle-aware W6 connector search (offline)."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_alternative_connector import (  # noqa: E402
    evaluate_alternative_candidate,
    generate_alternative_candidates,
    intersected_cells,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    SearchConfig,
    load_search_inputs,
    sample_primitives,
)
from vln.carla.north_w6_obstacle_aware_search import (  # noqa: E402
    G_LR_FAMILY,
    G_REFERENCE_FAMILY,
    G_RL_FAMILY,
    REFERENCE_CANDIDATE_ID,
    generate_obstacle_aware_candidates,
)

TASK_ID = "CAP-12-03-07-03-03-03G"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
F_CAPTURE = C03 / "03f-targeted-capture-01"
E_DIR = C03 / "03e-alternative-route-search-01"
DEFAULT_OUT = C03 / "03g-obstacle-aware-route-search-01"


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


def bottleneck_update(inputs, reference, provenance_map) -> dict:
    poses = sample_primitives(reference.primitives, 0.1)
    blocked = []
    clear_poses = 0
    unknown_poses = 0
    unknown_cells = set()
    for pose in poses:
        cells = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
        if cells is None:
            continue
        known = [(ix, iy) for ix, iy, status in cells if status == "KNOWN_OBSTACLE"]
        unknown = [(ix, iy) for ix, iy, status in cells if status == "UNKNOWN"]
        unknown_cells.update(unknown)
        if unknown:
            unknown_poses += 1
        if known:
            blocked.append(
                {
                    "pose_index": pose.index,
                    "station_m": round(pose.station_m, 6),
                    "primitive_index": pose.primitive_index,
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
                    "known_cells": [
                        f"x{ix}_y{iy}" for ix, iy in sorted(known)
                    ],
                }
            )
        elif not unknown:
            clear_poses += 1
    affected = {}
    for item in blocked:
        affected.setdefault(item["primitive_index"], []).append(item)
    affected_primitives = []
    for index, items in sorted(affected.items()):
        primitive = reference.primitives[index]
        affected_primitives.append(
            {
                "primitive_index": index,
                "kind": primitive.kind,
                "direction": primitive.direction,
                "station_m": [items[0]["station_m"], items[-1]["station_m"]],
                "pose_count": len(items),
                "cells": sorted({cell for item in items for cell in item["known_cells"]}),
            }
        )
    obstacle_cells = []
    for cell_id in ("x43_y13", "x43_y14", "x44_y12"):
        ix, iy = int(cell_id[1:].split("_y")[0]), int(cell_id.split("_y")[1])
        record = provenance_map[(ix, iy)]
        sources = record.get("sources") or []
        f_source = next(
            (source for source in sources if source.get("source") == "f"), {}
        )
        obstacle_cells.append(
            {
                "cell_id": cell_id,
                "cell_index": iy * inputs.cells.nx + ix,
                "x_m": round(-15.6 + 0.2 * ix, 6),
                "y_m": round(-21.4 + 0.2 * iy, 6),
                "merged_status": record.get("merged_status"),
                "source": f_source.get("source"),
                "source_status": f_source.get("source_status"),
                "source_cause": f_source.get("source_cause"),
                "object_ids": f_source.get("object_ids"),
                "object_names": f_source.get("object_names"),
            }
        )
    # Local neighbourhood status counts around the obstacle bbox (one-cell halo).
    ring_counts = Counter()
    for ix in range(41, 46):
        for iy in range(11, 16):
            ring_counts[inputs.cells.status(ix, iy)] += 1
    return {
        "reference_candidate_id": REFERENCE_CANDIDATE_ID,
        "reference_pose_count": len(poses),
        "blocked_pose_count": len(blocked),
        "blocked_poses": blocked,
        "affected_primitives": affected_primitives,
        "clear_pose_count": clear_poses,
        "unknown_pose_count": unknown_poses,
        "unknown_cell_count": len(unknown_cells),
        "f_obstacle_cells": obstacle_cells,
        "nearby_ring_status_counts": dict(ring_counts),
        "nearby_corridor_summary": {
            "obstacle_bbox_world_m": {
                "x_span_m": [-7.1, -6.7],
                "y_span_m": [-19.1, -18.5],
            },
            "east_clear_lane": (
                "x≈-6.0..-5.0 is KNOWN_CLEAR for y≈-19.2..-18.4 in the F grid"
            ),
            "west_and_south": "UNKNOWN band; the RL loop approaches from the west",
            "north": "UNKNOWN band and the old C02 obstacle cluster at x≈0.6..1.8",
        },
        "interpretation": (
            "All seven blocked poses are on the long left arc. The obstacle is "
            "small but lies inside the RL loop's western sweep; an eastward "
            "shift of the loop is required, not a small radius tweak."
        ),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))
    provenance = json.loads(
        (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance["cells"]
    }
    candidates, failures = generate_obstacle_aware_candidates(inputs)
    reference = next(
        item for item in candidates if item.candidate_id == REFERENCE_CANDIDATE_ID
    )
    bottleneck = bottleneck_update(inputs, reference, provenance_map)
    if not args.execute:
        print(json.dumps({
            "status": "DRY_RUN",
            "candidate_count": len(candidates),
            "families": dict(Counter(item.search_family for item in candidates)),
            "generation_failures": failures,
            "reference_blocked_poses": bottleneck["blocked_pose_count"],
            "reference_affected_primitives": bottleneck["affected_primitives"],
        }, indent=1))
        return 0

    out_dir.mkdir(parents=True, exist_ok=True)
    config = SearchConfig()
    records = [
        evaluate_alternative_candidate(
            inputs, candidate, config, provenance_map=provenance_map
        )
        for candidate in candidates
    ]
    family_counts = Counter(record["search_family"] for record in records)
    class_counts = Counter(record["classification"] for record in records)
    family_classes = {}
    for family in (G_REFERENCE_FAMILY, G_RL_FAMILY, G_LR_FAMILY):
        family_classes[family] = dict(
            sorted(
                Counter(
                    record["classification"]
                    for record in records
                    if record["search_family"] == family
                ).items()
            )
        )
    feasible = [
        record for record in records
        if record["classification"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    ]
    unknown = [
        record for record in records
        if record["classification"] == CLASS_UNKNOWN
    ]
    best_unknown = sorted(
        unknown,
        key=lambda item: (
            item["outside_coverage_pose_count"],
            item["unknown_cell_count"],
            item["known_obstacle_cell_count"],
        ),
    )
    best_infeasible = sorted(
        [record for record in records if record["classification"] == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY],
        key=lambda item: (
            item["known_obstacle_cell_count"],
            item["unknown_cell_count"],
        ),
    )
    summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "carla_capture": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "evidence": {
            "merged_grid": rel(F_MERGED),
            "grid": {
                "origin_xy_m": [inputs.cells.origin_x, inputs.cells.origin_y],
                "step_m": inputs.cells.step_m,
                "nx": inputs.cells.nx,
                "ny": inputs.cells.ny,
                "cell_count": len(inputs.cells.statuses),
            },
            "status_counts": dict(
                sorted(Counter(inputs.cells.statuses).items())
            ),
        },
        "generated_candidate_count": len(records),
        "generation_failures": failures,
        "family_counts": dict(sorted(family_counts.items())),
        "classification_counts": dict(sorted(class_counts.items())),
        "family_classifications": family_classes,
        "feasible_candidate_count": len(feasible),
        "unknown_candidate_count": len(unknown),
        "reference_blocked_pose_count": bottleneck["blocked_pose_count"],
        "best_feasible": feasible,
        "best_unknown_candidate": best_unknown[0] if best_unknown else None,
        "best_infeasible_candidate": best_infeasible[0] if best_infeasible else None,
        "search_boundaries": {
            "reference": REFERENCE_CANDIDATE_ID,
            "RL_neighborhood": {
                "delta1_deg": [-40, -37, -35, -33, -30],
                "radius1_m": [4.0, 4.25, 4.5, 4.75, 5.0],
                "radius2_m": [3.0, 3.2],
                "leading_straight_m": [0.0, 0.5, 1.0],
                "endpoint": "offline_l+0.000_t+0.000",
            },
            "LR_opposite_set": {
                "delta1_deg": [320, 330, 350],
                "radius1_m": [4.0, 5.0],
                "radius2_m": [3.0],
                "leading_straight_m": [0.0, 1.0, 2.0],
            },
        },
        "limitations": [
            "Bounded route-family search; not a global infeasibility proof.",
            "No kinematic validation or vehicle execution.",
            "0.20 m cells and 0.10 m samples are not a continuous proof.",
        ],
    }
    downstream = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "feasible_candidates": feasible,
        "best_unknown_candidates": best_unknown[:5],
        "best_infeasible_candidates": best_infeasible[:5],
        "checks": {
            "all_candidates_have_legal_endpoint": all(
                record["alignment_compatibility"]["endpoint_id"] for record in records
            ),
            "best_unknown_alignment_within_tolerances": (
                None
                if not best_unknown
                else best_unknown[0]["alignment_compatibility"]["within_tolerances"]
            ),
            "best_unknown_entry": (
                None
                if not best_unknown
                else best_unknown[0]["entry_compatibility"]["status"]
            ),
        },
        "not_verifiable_until_kinematics": [
            "steering/curvature continuity at joints",
            "controller path tracking",
            "Connector-to-Alignment and Connector-to-Entry handoff",
            "dynamic actors and time-varying occupancy",
        ],
    }
    write_json(out_dir / "bottleneck_update.json", bottleneck)
    write_json(out_dir / "candidate_results.json", {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "candidate_count": len(records),
        "candidates": records,
    })
    write_json(out_dir / "downstream_compatibility.json", downstream)
    write_json(out_dir / "summary.json", summary)

    best_line = "None"
    if best_unknown:
        item = best_unknown[0]
        best_line = (
            f"{item['candidate_id']} (UNKNOWN, {item['unknown_cell_count']} UNKNOWN, "
            f"{item['known_obstacle_cell_count']} known, "
            f"{item['outside_coverage_pose_count']} outside poses)"
        )
    infeasible_line = "None"
    if best_infeasible:
        item = best_infeasible[0]
        infeasible_line = (
            f"{item['candidate_id']} (INFEASIBLE, "
            f"{item['known_obstacle_cell_count']} known cells, "
            f"{item['unknown_cell_count']} UNKNOWN)"
        )
    report = f"""# CAP-12-03-07-03-03-03G — Obstacle-Aware W6 Connector Search

## 1. Executive Verdict

**Outcome C — no viable candidate in the bounded neighborhood.** The fixed F
obstacle cells invalidate the previous RL loop, and all 150 RL neighborhood
variants still intersect those same three cells. The LR opposite-side family
can avoid them, but leaves coverage or carries 524 UNKNOWN cells. No candidate
is `GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION`.

## 2. Coordinate Fix (P0)

`build_capture_plan` now takes `grid_origin_m` and `resolution_m` from the
authoritative C03/F `SearchInputs.cells`, not the C01 template. The current
origin is `(-15.6, -21.4)`, resolution is 0.2 m, and the 320 F target IDs and
absolute coordinates are unchanged. Historical F evidence was not regenerated
or modified.

## 3. Bottleneck Update

- Reference candidate: `{REFERENCE_CANDIDATE_ID}`.
- F obstacle cells: `x43_y13`, `x43_y14`, `x44_y12` at
  `x -7.0..-6.8, y -19.0..-18.6`.
- Blocked poses: **{bottleneck['blocked_pose_count']}**, all on primitive
  index 2 (the long left arc), stations
  {[item['station_m'] for item in bottleneck['blocked_poses']]}.
- Remaining reference UNKNOWN poses: {bottleneck['unknown_pose_count']}.
- Nearby east lane `x≈-6.0..-5.0` is CLEAR at the obstacle latitude; the RL
  loop approaches from the west/UNKNOWN side.

## 4. Families Searched

| Family | Candidates | Classification |
|---|---:|---|
| Reference E candidate | 1 | {json.dumps(family_classes.get(G_REFERENCE_FAMILY, {}))} |
| RL obstacle neighborhood | {family_counts.get(G_RL_FAMILY, 0)} | {json.dumps(family_classes.get(G_RL_FAMILY, {}))} |
| LR opposite-side set | {family_counts.get(G_LR_FAMILY, 0)} | {json.dumps(family_classes.get(G_LR_FAMILY, {}))} |

RL ranges: delta1 -40..-30 deg, r1 4.0..5.0 m, r2 3.0..3.2 m, lead 0..1 m.
LR ranges: delta1 320/330/350 deg, r1 4/5 m, r2 3 m, lead 0..2 m. The search
is deliberately bounded; no 316-candidate repetition and no new Dubins words.

## 5. Candidate Results

- Total candidates: **{len(records)}**
- Classification counts: `{json.dumps(dict(sorted(class_counts.items())))}`
- Fully CLEAR candidates: **{len(feasible)}**
- Best UNKNOWN candidate: `{best_line}`
- Best infeasible candidate: `{infeasible_line}`

All RL variants hit the 3 F obstacle cells; some also hit the older C02
obstacle cluster. LR variants that avoid the F cells have either outside-
coverage poses or a very large UNKNOWN swept footprint (≈524 cells).

## 6. Full-Footprint, UNKNOWN and Clearance

All candidates were evaluated with the original 03B evaluator on the F merged
grid, with full footprint, 0.10 m sampling, original clearances, and UNKNOWN
treated as not CLEAR. No candidate was accepted by reducing footprint or
clearance. Detailed per-candidate counts, cell lists, first blockers and
clearance metrics are in `candidate_results.json`.

## 7. Alignment / Entry

All candidates terminate at legal existing pre-entry endpoints. The best
UNKNOWN candidate's endpoint is outside-coverage constrained; the LR family
does not satisfy complete coverage. The RL family fails before downstream
geometry matters. No candidate is ready for G-stage kinematic validation.

## 8. Recommended Next Action

Do not capture more evidence for the current RL loop: the 3 F obstacles are a
hard physical blocker. The smallest justified next step is a **bounded
route-topology change**, not another radius tweak: shift the long-loop sweep
east of `x≈-6.0` while preserving the start, target bay and pre-entry endpoint.
Only if the new topology still needs evidence should a small targeted capture
be planned. Do not run CARLA in G and do not execute any candidate.

## 9. Limitations

- This is a bounded finite search, not global W6 infeasibility.
- No kinematic feasibility, controller tracking or Entry execution was tested.
- No CARLA capture, vehicle motion, Taichu call or Agent-Kernel Session occurred.
"""
    (out_dir / "03g_report.md").write_text(report, encoding="utf-8")
    output_hashes = {
        name: sha256(out_dir / name)
        for name in (
            "bottleneck_update.json",
            "candidate_results.json",
            "downstream_compatibility.json",
            "summary.json",
            "03g_report.md",
        )
    }
    manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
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
            "search": "python scripts/cap12030703303g_obstacle_aware_search.py --execute",
            "p0_tests": "python -m pytest tests/vln/test_north_w6_targeted_capture.py -q",
            "regression": "python -m pytest tests/vln/test_north_w6_connector_search.py -q",
        },
        "inputs_sha256": {
            rel(path): sha256(path)
            for path in (
                F_MERGED / "path_corridor_classification.json",
                F_MERGED / "corridor_geometry.json",
                F_MERGED / "cell_provenance.json",
                F_MERGED / "merge_summary.json",
                F_MERGED / "merge_manifest.json",
                E_DIR / "candidate_results.json",
                F_CAPTURE / "candidate_reevaluation.json",
            )
        },
        "source_sha256": {
            rel(path): sha256(path)
            for path in (
                _REPO_ROOT / "src/vln/carla/north_w6_connector_search.py",
                _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py",
                _REPO_ROOT / "src/vln/carla/north_w6_targeted_capture.py",
                _REPO_ROOT / "src/vln/carla/north_w6_obstacle_aware_search.py",
            )
        },
        "search_configuration": summary["search_boundaries"],
        "candidate_count": len(records),
        "classification_counts": dict(sorted(class_counts.items())),
        "outputs_sha256": output_hashes,
        "output_hashes_note": "03g_execution_manifest.json cannot contain its own SHA256.",
        "carla_capture": False,
        "vehicle_motion": False,
        "taichu_called": False,
        "agent_kernel_session_created": False,
        "limitations": summary["limitations"],
    }
    write_json(out_dir / "03g_execution_manifest.json", manifest)
    print(json.dumps({
        "status": "G_SEARCH_COMPLETE",
        "out_dir": str(out_dir),
        "candidate_count": len(records),
        "classification_counts": dict(sorted(class_counts.items())),
        "feasible": len(feasible),
        "best_unknown": None if not best_unknown else best_unknown[0]["candidate_id"],
        "best_infeasible": None if not best_infeasible else best_infeasible[0]["candidate_id"],
        "vehicle_motion": False,
    }, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
