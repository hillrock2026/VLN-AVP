#!/usr/bin/env python
"""AB-02-02-02A: enumerate parking areas and pre-evaluate joint feasibility.

Read-only. No CARLA client, no session, no motion. It combines the measured
bay polygons, the parking graph and the existing corridor grids, then runs the
existing joint/partial planners from measured starts.

Usage::

    python scripts/ab02_02_02a_area_discovery.py \
        --output-dir docs/evidence/ab-02-02-02a/discovery
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.joint_parking import (  # noqa: E402
    VehicleStartPose,
    build_joint_scene_inputs,
    obstacles_from_object_attribution,
    plan_joint_parking,
)
from vln.carla.north_strip_approach_feasibility import ApproachStart  # noqa: E402
from vln.carla.north_strip_entry_geometry import (  # noqa: E402
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    load_north_strip_bay_geometry,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CellGrid,
    load_cell_grid,
    load_search_inputs,
)
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_ID,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    CLASS_FEASIBLE,
    plan_scene_approach,
    scene_from_alignment_target,
    scene_from_search_inputs,
)
from vln.carla.target_staging import (  # noqa: E402
    StagingEndpointError,
    plan_staging_endpoint,
)
from vln.carla.underground_carpark_parking import BAY11_TURN_XY  # noqa: E402
from vln.parking.alignment import (  # noqa: E402
    AlignmentTarget,
    AlignmentTolerances,
)
from vln.skills.production_stages import (  # noqa: E402
    resolve_measured_alignment_target,
)

MERGED_GRID = (
    REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c"
    / "03i-03-02-capture-01/merged_evidence/path_corridor_classification.json"
)
CAPTURE_GRID = (
    REPO_ROOT / "docs/evidence/ab-02/corridor-capture-02/capture_result.json"
)
ATTRIBUTION = (
    REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c"
    / "03i-03-02-capture-01/raw_capture/object_attribution.json"
)
STARTS = {
    "w6": (-5.1, -9.9, -75.0),
    "w7": (-4.2, -11.7, -90.0),
    "w8": (-3.9, -14.0, -90.0),
}
ROW_BANDS = (
    ("bay03_row", -19.89, -22.39),
    ("bay11_row", -14.89, -17.39),
    ("north_strip_row", -11.20, -15.00),
    ("row_y_0989", -9.89, -12.39),
    ("row_y_0739", -7.39, -9.89),
)


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _start(name: str) -> VehicleStartPose:
    x, y, yaw_deg = STARTS[name]
    return VehicleStartPose(
        x=x,
        y=y,
        z=6.7,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=0.0,
        source=f"recorded scenario start {name}",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _coverage(grid: CellGrid, polygon: tuple[tuple[float, float], ...]) -> dict:
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    counts = {"KNOWN_CLEAR_AT_TESTED_QUERY": 0, "KNOWN_OBSTACLE": 0, "UNKNOWN": 0}
    outside = 0
    for iy in range(grid.ny):
        y = grid.origin_y + iy * grid.step_m
        if not (min(ys) - 1e-9 <= y <= max(ys) + 1e-9):
            continue
        for ix in range(grid.nx):
            x = grid.origin_x + ix * grid.step_m
            if not (min(xs) - 1e-9 <= x <= max(xs) + 1e-9):
                continue
            status = grid.status(ix, iy)
            if status in counts:
                counts[status] += 1
            else:
                outside += 1
    total = sum(counts.values())
    return {
        "cell_count": total,
        "status_counts": counts,
        "clear_fraction": (
            round(counts["KNOWN_CLEAR_AT_TESTED_QUERY"] / total, 4) if total else None
        ),
        "unknown_fraction": round(counts["UNKNOWN"] / total, 4) if total else None,
        "coverage_bounds": list(grid.coverage_bounds),
    }


def _derived_bay11_target(staging) -> AlignmentTarget:
    north_edge = max(point[1] for point in BAY11_POLYGON)
    standoff = max(0.02, float(staging.y) - north_edge)
    return AlignmentTarget(
        task_id="ab02-02-02a-bay11",
        target_id=BAY11_ID,
        bay_id=BAY11_ID,
        slot_node_id="bay11_slot",
        approach_node_id="bay11_turn",
        entry_node_id="bay11_turn",
        entry_xy=(float(staging.x), north_edge),
        reference_xy=(float(staging.x), float(staging.y)),
        reference_heading_rad=float(staging.yaw_rad),
        standoff_m=standoff,
        bay_polygon=tuple(BAY11_POLYGON),
        bay_center=tuple(BAY11_CENTER),
        footprint=PARKING_FOOTPRINT,
        region_x_min=float(staging.x) - 0.75,
        region_x_max=float(staging.x) + 0.75,
        region_y_min=float(staging.y) - 1.2,
        region_y_max=float(staging.y) + 1.2,
        tolerances=AlignmentTolerances(),
        source="derived from measured bay11 polygon + staging search; not production",
        geometry_status="derived_unverified",
    )


def _bay11_entry_unknown(endpoint) -> dict:
    return {
        "status": "ENTRY_ROUTE_UNKNOWN",
        "ok": None,
        "reasons": [
            "bay11 Entry route is not production-measured; "
            "the production Endpoint audit is bay03-only"
        ],
        "geometry_status": "derived_unverified",
        "unresolved": ["sparse bay11 Entry evidence"],
    }


def _plan_summary(plan) -> dict:
    feasible = [item for item in plan.evaluations if item["classification"] == CLASS_FEASIBLE]
    return {
        "candidate_count": len(plan.evaluations),
        "classification_counts": dict(plan.classification_counts),
        "feasible_ids": [item["candidate_id"] for item in feasible],
        "first_rejections": [
            {
                "candidate_id": item["candidate_id"],
                "classification": item["classification"],
                "blocking_reasons": list(item["blocking_reasons"]),
                "known_obstacle_pose_count": item.get("known_obstacle_pose_count"),
                "unknown_pose_count": item.get("unknown_pose_count"),
                "outside_coverage_pose_count": item.get(
                    "outside_coverage_pose_count"
                ),
            }
            for item in plan.evaluations[:6]
        ],
        "downstream_status_counts": {},
    }


def _pre_evaluate_bay03(grid, obstacles) -> dict:
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id="ab02-02-02a"
    )
    results = {}
    for name in ("w6", "w7", "w8"):
        plan = plan_joint_parking(
            target,
            _start(name),
            grid,
            known_obstacles=obstacles,
            evidence_dir=str(CAPTURE_GRID.parent),
            scene_id=f"ab02-02-02a-bay03-{name}",
            max_endpoints=5,
            max_candidates=40,
        )
        results[name] = {
            "status": plan.status,
            "candidate_count": len(plan.candidates),
            "feasible_count": sum(1 for item in plan.candidates if item.feasible),
            "selected_candidate": (
                None if plan.selected is None else plan.selected.candidate_id
            ),
            "reasons": list(plan.reasons[:6]),
        }
    return results


def _pre_evaluate_bay11(grid, obstacles) -> dict:
    route_points = [
        (-5.1, -9.9),
        (-4.2, -11.7),
        (-3.9, -14.0),
    ]
    staging_record: dict[str, Any]
    try:
        staging = plan_staging_endpoint(
            slot_node_id="bay11_slot",
            route_points=route_points,
            start_pose=(-4.2, -11.7, math.radians(-90.0)),
            obstacle_points=(),
        )
    except StagingEndpointError as error:
        # The production terminal planner refuses every bay11 staging pose
        # from W7 because the short terminal start connector cannot join the
        # aisle route. Keep the best geometry-valid pose from that search as a
        # *derived* staging pose for a connector/alignment pre-evaluation; it
        # is never an authorized staging endpoint.
        evaluations = error.evidence.get("evaluations") or ()
        viable = [
            item
            for item in evaluations
            if item.get("geometry", {}).get("bay11_polygon_clearance_m") is not None
            and not any(
                reason.startswith("area_radius")
                for reason in item.get("rejection_reasons", ())
            )
        ]
        if not viable:
            return {
                "staging": {"status": "INFEASIBLE", "evidence": error.evidence},
                "partial_plan": None,
                "reason": "bay11 staging endpoint is not feasible",
            }
        chosen = max(
            viable,
            key=lambda item: item["geometry"]["bay11_polygon_clearance_m"],
        )
        staging = type(
            "DerivedBay11Staging",
            (),
            {
                "x": chosen["x"],
                "y": chosen["y"],
                "yaw_rad": chosen["yaw_rad"],
                "candidate_id": chosen["candidate_id"],
                "standoff_m": chosen["standoff_m"],
                "lateral_m": chosen["lateral_offset_m"],
                "source": "derived from refused bay11 staging search",
            },
        )()
        staging_record = {
            "status": "REFUSED_SEARCH_DERIVED_POSE",
            "candidate_id": staging.candidate_id,
            "x": staging.x,
            "y": staging.y,
            "yaw_rad": staging.yaw_rad,
            "standoff_m": staging.standoff_m,
            "lateral_m": staging.lateral_m,
            "source": staging.source,
            "note": (
                "the production terminal planner refused this pose from the "
                "measured start; the pose is used only to pre-evaluate the "
                "connector/alignment chain, never to authorize motion"
            ),
            "refusal_reason": chosen.get("rejection_reasons"),
        }
    staging_record = {
        "status": "SELECTED",
        "candidate_id": staging.candidate_id,
        "x": staging.x,
        "y": staging.y,
        "yaw_rad": staging.yaw_rad,
        "standoff_m": staging.standoff_m,
        "lateral_m": staging.lateral_m,
        "source": staging.source,
    }
    target = _derived_bay11_target(staging)
    partial = {}
    for name in ("w6", "w7"):
        start = _start(name)
        inputs = build_joint_scene_inputs(
            target,
            start,
            grid,
            known_obstacles=obstacles,
            evidence_dir=str(MERGED_GRID.parent),
            scene_id=f"ab02-02-02a-bay11-{name}",
        )
        scene = scene_from_alignment_target(
            target,
            scene_id=f"ab02-02-02a-bay11-{name}",
            inputs=inputs,
            wheelbase_m=WHEELBASE,
            max_steer_rad=MAX_STEER_EFF,
        )
        scene = dataclasses.replace(
            scene,
            handoff=dataclasses.replace(
                scene.handoff,
                alignment_target=None,
                entry_evaluator=_bay11_entry_unknown,
            ),
        )
        plan = plan_scene_approach(
            scene, max_endpoints=5, max_candidates=40, store_poses=False
        )
        partial[name] = _plan_summary(plan)
    return {
        "staging": staging_record,
        "partial_plan": partial,
        "reason": (
            "connector/alignment stage evaluated; Entry is UNKNOWN because "
            "bay11 has no production Entry route"
        ),
    }


def _pre_evaluate_north_strip() -> dict:
    search_inputs = load_search_inputs()
    bay = load_north_strip_bay_geometry(search_inputs, task_id="ab02-02-02a")
    entry_plan = derive_north_strip_entry_plan(
        search_inputs, task_id="ab02-02-02a"
    )
    handoff = entry_geometry_handoff(
        bay, entry_plan.candidates[0], search_inputs
    )
    results = {}
    for name in ("w6", "w7"):
        x, y, yaw_deg = STARTS[name]
        inputs = dataclasses.replace(
            search_inputs,
            w6=dataclasses.replace(
                search_inputs.w6,
                start=ApproachStart(
                    start_id=f"ab02_{name}",
                    x=x,
                    y=y,
                    yaw_rad=math.radians(yaw_deg),
                    source=f"recorded scenario start {name}",
                ),
            ),
        )
        scene = scene_from_search_inputs(
            inputs, scene_id=f"ab02-02-02a-north-{name}", handoff=handoff
        )
        plan = plan_scene_approach(
            scene, max_endpoints=2, max_candidates=20, store_poses=False
        )
        results[name] = _plan_summary(plan)
    return {
        "staging": {
            "status": "SELECTED",
            "source": "north strip measured Entry candidate (estimated boundary)",
            "geometry_status": handoff.geometry_status,
            "entry_xy": list(handoff.entry_xy),
            "reference_xy": list(handoff.reference_xy or ()),
        },
        "partial_plan": results,
        "reason": (
            "north strip Entry geometry is estimated, not production; "
            "the partial planner reports the exact classifications"
        ),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02-02-02a/discovery",
    )
    args = parser.parse_args(argv)
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    merged = load_cell_grid(MERGED_GRID)
    capture = load_cell_grid(CAPTURE_GRID)
    attribution = json.loads(ATTRIBUTION.read_text(encoding="utf-8"))
    obstacles = obstacles_from_object_attribution(
        attribution, source_path=str(ATTRIBUTION)
    )

    rows = []
    for row_id, north, south in ROW_BANDS:
        polygon = ((-4.0, north), (-14.4, north), (-14.4, south), (-4.0, south))
        rows.append(
            {
                "row_id": row_id,
                "polygon": [list(point) for point in polygon],
                "merged_coverage": _coverage(merged, polygon),
                "capture_coverage": _coverage(capture, polygon),
                "geometry_source": (
                    "production measured AlignmentTarget"
                    if row_id == "bay03_row"
                    else (
                        "measured bay11 polygon + derived staging/Entry"
                        if row_id == "bay11_row"
                        else (
                            "CAP-12-03-07 measured candidate, estimated boundary"
                            if row_id == "north_strip_row"
                            else "none (no measured target/Entry geometry)"
                        )
                    )
                ),
            }
        )

    inventory = {
        "schema": "vln.skill.ab02.area_discovery.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "known_bays": [
            {
                "bay_id": BAY03_ID,
                "polygon": [list(point) for point in BAY03_POLYGON],
                "center": list(BAY03_CENTER),
                "slot_node_id": PARKING_SLOT_NODE_ID,
                "production_target": True,
            },
            {
                "bay_id": BAY11_ID,
                "polygon": [list(point) for point in BAY11_POLYGON],
                "center": list(BAY11_CENTER),
                "slot_node_id": "bay11_slot",
                "production_target": False,
            },
        ],
        "parking_graph_start": "w6 -> w7 -> w8 -> w9 -> goal",
        "rows": rows,
        "grid_sources": {
            "merged": str(MERGED_GRID.relative_to(REPO_ROOT)),
            "capture": str(CAPTURE_GRID.relative_to(REPO_ROOT)),
        },
        "obstacle_count": len(obstacles),
    }
    _write(output / "inventory.json", inventory)

    bay03 = _pre_evaluate_bay03(capture, obstacles)
    _write(output / "bay03_joint_precheck.json", bay03)
    bay11 = _pre_evaluate_bay11(merged, obstacles)
    _write(output / "bay11_partial_precheck.json", bay11)
    north = _pre_evaluate_north_strip()
    _write(output / "north_strip_partial_precheck.json", north)

    summary = {
        "schema": "vln.skill.ab02.area_discovery.summary.v1",
        "inventory": {
            "rows": [
                {
                    "row_id": row["row_id"],
                    "geometry_source": row["geometry_source"],
                    "merged_clear_fraction": row["merged_coverage"]["clear_fraction"],
                    "merged_unknown_fraction": row["merged_coverage"]["unknown_fraction"],
                    "capture_clear_fraction": row["capture_coverage"]["clear_fraction"],
                }
                for row in rows
            ]
        },
        "bay03": bay03,
        "bay11": bay11,
        "north_strip": north,
        "priority_candidates": [
            {
                "area": "bay03_row",
                "reason": "only production measured AlignmentTarget; baseline",
                "status": "no feasible joint candidate on current corridor evidence",
            },
            {
                "area": "bay11_row",
                "reason": (
                    "measured bay11 polygon and a fully clear measured row; the "
                    "production staging search refuses every pose from W7, and "
                    "the derived-pose connector pre-evaluation still hits "
                    "known/outside cells; bay11 Entry is not production"
                ),
                "status": "refused: staging not production-authorizable",
            },
            {
                "area": "north_strip_row",
                "reason": (
                    "CAP-12-03-07 measured candidate; Entry boundary is "
                    "estimated and the connector pre-evaluation is "
                    "OUTSIDE_GRID/known-obstacle"
                ),
                "status": "partial: connector/alignment evaluated, Entry pending",
            },
            {
                "area": "row_y_0739",
                "reason": (
                    "merged corridor grid is fully clear (0 UNKNOWN) but there "
                    "is no measured target polygon or Entry geometry"
                ),
                "status": "candidate for a new measured target; not plannable yet",
            },
        ],
    }
    _write(output / "summary.json", summary)
    print(json.dumps(summary, indent=2)[:12000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())