"""CAP-15-02-03 offline validation: measured scene -> existing Joint Planner.

Read-only. It consumes the real CAP-14-01 live scene model and the real
north-strip measured record + merged occupancy grid, builds the scene-derived
planning input, runs the unchanged joint planner and records:

* which measured scene objects were consumed;
* how many candidates were generated and why the rest were rejected;
* whether the result is geometric-only or production executable.

The clear-occupancy north-strip variant is a synthetic all-clear copy of the
real grid extent (CAP-15-02-01 precedent); it is labelled as such. No CARLA
connection, no vehicle motion, no Kernel session.
"""

from __future__ import annotations

import argparse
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

from vln.carla.directional_usability import assess_directional_usable_region
from vln.carla.joint_parking import VehicleStartPose
from vln.carla.live_bay_geometry import (
    LiveBayGeometryResult,
    build_live_bay_geometry,
    derive_live_bay_geometry,
)
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_strip_w6_reassessment import Obstacle, W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs, load_search_inputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_derived_planning import (
    build_scene_derived_planning_input,
    plan_scene_derived_parking,
    vehicle_start_from_scene_inputs,
)
from vln.carla.scene_geometry import SceneGeometryModel
from vln.carla.scene_target_geometry import derive_slot_from_bay_geometry
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[1]
NORTH_CORRIDOR = (
    ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/"
    "03f-targeted-capture-01/merged_evidence"
)
NORTH_INVENTORY = ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
NORTH_REASSESSMENT = ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"
LIVE_MODEL = ROOT / "docs/evidence/cap-14-01/live-01/graph/live_scene_geometry_model.json"
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
CENTER_Y = -13.025


def _start(x: float, y: float, yaw_deg: float, source: str) -> VehicleStartPose:
    return VehicleStartPose(
        x=x,
        y=y,
        z=0.0,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=0.0,
        source=f"CAP-15-02-03 validation: {source}",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _grid_copy(cells: CellGrid, status: str = CLEAR) -> CellGrid:
    return CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=(status,) * (cells.nx * cells.ny),
    )


def _grid(
    *,
    x_min: float = -25.0,
    x_max: float = 25.0,
    y_min: float = -30.0,
    y_max: float = 0.0,
    step_m: float = 0.4,
    status: str = CLEAR,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(x_min, y_min, step_m, nx, ny, (status,) * (nx * ny))


def _live_geometry(bay: BayGeometry, inputs: SearchInputs) -> LiveBayGeometryResult:
    face_plan = derive_measured_entry_faces(bay)
    directions = face_plan.to_directions()
    regions = tuple(
        assess_directional_usable_region(bay, direction, inputs=inputs)
        for direction in directions
    )
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id=f"{bay.bay_id}:slot",
        entry_directions=directions,
        directional_regions={region.direction_id: region for region in regions},
    )
    return LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=None,
        boundaries=(),
        wheel_stops=(),
        entry_faces=directions,
        directional_regions=regions,
        provenance={"source": "CAP-15-02-01/02 measured records"},
        unresolved=tuple(bay.unresolved),
        production_eligible=False,
    )


def _plan_summary(result) -> dict:
    joint = result.joint_plan
    candidates = []
    if joint is not None:
        for item in joint.candidates:
            candidates.append(
                {
                    "candidate_id": item.candidate_id,
                    "family_id": item.connector.get("family_id"),
                    "classification": item.classification,
                    "rejection_reasons": list(item.rejection_reasons),
                    "feasible": item.feasible,
                    "path_length_m": item.connector.get("path_length_m"),
                    "staging_pose": dict(item.staging_pose),
                    "terminal": dict(item.connector.get("terminal") or {}),
                    "stage_evidence": dict(item.stage_evidence),
                }
            )
    return {
        "status": result.status,
        "stage_status": dict(result.stage_status),
        "reasons": list(result.reasons),
        "planning_input": result.planning_input.to_metadata(),
        "joint_plan": (
            None
            if joint is None
            else {
                "status": joint.status,
                "selected_candidate_id": (
                    None if joint.selected is None else joint.selected.candidate_id
                ),
                "candidate_count": len(joint.candidates),
                "reasons": list(joint.reasons),
                "candidates": candidates,
            }
        ),
    }


def _north_inputs() -> SearchInputs:
    return load_search_inputs(NORTH_CORRIDOR, NORTH_INVENTORY, NORTH_REASSESSMENT)


def _fixture_bay(
    *,
    mouth_x: float = -2.0,
    heading_deg: float = 180.0,
    depth_m: float = 6.0,
    width_m: float = 3.8,
) -> BayGeometry:
    heading = math.radians(heading_deg)
    forward = (math.cos(heading), math.sin(heading))
    lateral = (-math.sin(heading), math.cos(heading))
    half_width = 0.5 * width_m
    mouth = (mouth_x, CENTER_Y)
    back = (mouth[0] + forward[0] * depth_m, mouth[1] + forward[1] * depth_m)
    mouth_a = (mouth[0] + lateral[0] * half_width, mouth[1] + lateral[1] * half_width)
    mouth_b = (mouth[0] - lateral[0] * half_width, mouth[1] - lateral[1] * half_width)
    back_a = (back[0] + lateral[0] * half_width, back[1] + lateral[1] * half_width)
    back_b = (back[0] - lateral[0] * half_width, back[1] - lateral[1] * half_width)
    corners = (mouth_a, back_a, back_b, mouth_b)
    center = (0.5 * (mouth[0] + back[0]), 0.5 * (mouth[1] + back[1]))
    stop_center = (back[0] - forward[0] * 0.6, back[1] - forward[1] * 0.6)
    stop = WheelStopSpec(
        center=stop_center,
        start=(stop_center[0] + lateral[0] * 0.9, stop_center[1] + lateral[1] * 0.9),
        end=(stop_center[0] - lateral[0] * 0.9, stop_center[1] - lateral[1] * 0.9),
    )
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    return BayGeometry(
        bay_id="fixture_bay",
        slot_node_id="fixture_slot",
        center_xy=center,
        heading_rad=heading,
        envelope=(min(xs), max(xs), min(ys), max(ys)),
        boundary_segments=(
            BoundarySpec("fixture_mouth", mouth_a, mouth_b, BOUNDARY_PAINTED, "fixture:mouth"),
            BoundarySpec("fixture_back", back_a, back_b, BOUNDARY_COLLISION, "fixture:back"),
            BoundarySpec("fixture_side_a", mouth_a, back_a, BOUNDARY_PAINTED, "fixture:side_a"),
            BoundarySpec("fixture_side_b", mouth_b, back_b, BOUNDARY_PAINTED, "fixture:side_b"),
        ),
        wheel_stops=(stop,),
        usable_region=(min(xs) + 0.1, max(xs) - 0.1, min(ys) + 0.1, max(ys) - 0.1),
        slot_polygon=corners,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("controlled fixture on measured north-strip dimensions",),
        unresolved=(),
        verified_boundary=True,
        target_pose=(center[0], center[1], heading),
    )


def _fixture_inputs(bay: BayGeometry, cells: CellGrid) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.slot_polygon[0][1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-15-02-03 validation fixture",
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _fixture_plan(bay: BayGeometry, start: VehicleStartPose, cells: CellGrid, *, known=(), scene_id: str):
    geometry = _live_geometry(bay, _fixture_inputs(bay, cells))
    planning_input = build_scene_derived_planning_input(
        geometry,
        start,
        cells,
        known_obstacles=known,
        evidence_dir=str(ROOT),
        scene_id=scene_id,
    )
    return plan_scene_derived_parking(planning_input, max_candidates=16)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        default=str(ROOT / "docs/evidence/cap-15-02-03/validation-01"),
    )
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)

    records: dict[str, Any] = {}
    summary: dict[str, Any] = {
        "schema": "vln.carla.cap15_02_03.validation.v1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "read_only": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "kernel_session": False,
        "planner": "vln.carla.joint_parking.plan_joint_scene (unchanged chain)",
    }

    # 1) Real measured north strip + real merged occupancy grid.
    inputs = _north_inputs()
    bay = load_north_strip_bay_geometry(inputs, task_id="cap15-02-03")
    geometry = _live_geometry(bay, inputs)
    real_input = build_scene_derived_planning_input(
        geometry,
        vehicle_start_from_scene_inputs(inputs),
        inputs.cells,
        known_obstacles=inputs.w6.known_obstacles,
        unknown_obstacles=inputs.w6.unknown_obstacles,
        evidence_dir=str(ROOT),
        scene_id="north-strip-real",
    )
    real_plan = plan_scene_derived_parking(real_input, max_candidates=16)
    records["north_strip_real_grid"] = {
        "data_class": "REAL_MEASURED_GEOMETRY_PLUS_REAL_OCCUPANCY_GRID",
        "result": _plan_summary(real_plan),
    }
    summary["north_strip_real_grid"] = {
        "status": real_plan.status,
        "stage_status": dict(real_plan.stage_status),
        "production_ready_input": real_input.production_ready,
        "production_blockers": list(real_input.production_blockers),
    }

    # 2) Real measured north strip + documented all-clear occupancy copy.
    clear_cells = _grid_copy(inputs.cells)
    clear_input = build_scene_derived_planning_input(
        geometry,
        vehicle_start_from_scene_inputs(inputs),
        clear_cells,
        evidence_dir=str(ROOT),
        scene_id="north-strip-clear-occupancy",
    )
    clear_plan = plan_scene_derived_parking(clear_input, max_candidates=16)
    records["north_strip_clear_occupancy"] = {
        "data_class": (
            "REAL_MEASURED_GEOMETRY_PLUS_SYNTHETIC_ALL_CLEAR_OCCUPANCY_"
            "DERIVED_FROM_REAL_EXTENT"
        ),
        "note": "synthetic all-clear grid; not a real occupancy claim",
        "result": _plan_summary(clear_plan),
    }
    summary["north_strip_clear_occupancy"] = {
        "status": clear_plan.status,
        "stage_status": dict(clear_plan.stage_status),
        "production_ready_input": clear_input.production_ready,
        "production_blockers": list(clear_input.production_blockers),
    }

    # 3) Real live scene snapshots without a measured Entry direction.
    if LIVE_MODEL.is_file():
        model = SceneGeometryModel.from_metadata(
            json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
        )
        live_cells = _grid()
        for candidate_id in (
            "cand:L5.785:102:-1650:h0:l601x268",
            "cand:L5.785:-698:-1650:h0:l601x268",
        ):
            try:
                candidate = next(
                    item
                    for item in model.candidates
                    if item.candidate_id == candidate_id
                )
                live_bay, _evidence, _unresolved = build_live_bay_geometry(
                    model,
                    candidate,
                    bay_id=f"live:{candidate_id}",
                    slot_node_id=f"live:{candidate_id}:slot",
                )
                if live_bay is None:
                    raise ValueError("live BayGeometry is unavailable")
                live = derive_live_bay_geometry(
                    model,
                    candidate,
                    bay_id=f"live:{candidate_id}",
                    slot_node_id=f"live:{candidate_id}:slot",
                    inputs=_fixture_inputs(live_bay, live_cells),
                )
            except Exception as error:  # noqa: BLE001 - recorded, not hidden
                records[f"live_{candidate_id}"] = {
                    "data_class": "REAL_LIVE_SCENE_GEOMETRY_SNAPSHOT",
                    "error": f"{type(error).__name__}: {error}",
                }
                continue
            planning_input = build_scene_derived_planning_input(
                live,
                _start(2.0, -16.0, 90.0, "live-model"),
                live_cells,
                scene_id=f"live:{candidate_id}",
            )
            plan = plan_scene_derived_parking(planning_input)
            records[f"live_{candidate_id}"] = {
                "data_class": "REAL_LIVE_SCENE_GEOMETRY_SNAPSHOT",
                "result": _plan_summary(plan),
            }
            summary[f"live_{candidate_id}"] = {
                "status": plan.status,
                "planning_input_status": planning_input.status,
                "blockers": list(planning_input.production_blockers),
            }

    # 4) Controlled sensitivity on measured dimensions.
    fixture_cells = _grid()

    depth6 = _fixture_plan(
        _fixture_bay(depth_m=6.0),
        _start(9.0, CENTER_Y, 180.0, "depth-6"),
        fixture_cells,
        scene_id="depth-6",
    )
    depth8 = _fixture_plan(
        _fixture_bay(depth_m=8.0),
        _start(9.0, CENTER_Y, 180.0, "depth-8"),
        fixture_cells,
        scene_id="depth-8",
    )
    depth4 = _fixture_plan(
        _fixture_bay(depth_m=4.0),
        _start(9.0, CENTER_Y, 180.0, "depth-4"),
        fixture_cells,
        scene_id="depth-4",
    )

    def _route_length(plan):
        for candidate in (plan.joint_plan.candidates if plan.joint_plan else ()):
            details = candidate.entry.get("details") or {}
            route = details.get("entry_route") or {}
            if route.get("route_length_m") is not None:
                return route["route_length_m"]
        return None

    summary["entry_length_sensitivity"] = {
        "data_class": "CONTROLLED_FIXTURE_ON_MEASURED_DIMENSIONS",
        "depth_6_m": {
            "status": depth6.status,
            "entry_route_length_m": _route_length(depth6),
        },
        "depth_8_m": {
            "status": depth8.status,
            "entry_route_length_m": _route_length(depth8),
        },
        "depth_4_m": {
            "status": depth4.status,
            "planning_input_status": depth4.planning_input.status,
            "blockers": list(depth4.planning_input.production_blockers),
        },
    }
    for name, plan in (("depth_6", depth6), ("depth_8", depth8), ("depth_4", depth4)):
        records[f"fixture_{name}"] = {
            "data_class": "CONTROLLED_FIXTURE_ON_MEASURED_DIMENSIONS",
            "result": _plan_summary(plan),
        }

    base_obstacle = _fixture_plan(
        _fixture_bay(),
        _start(9.0, CENTER_Y, 180.0, "no-obstacle"),
        fixture_cells,
        scene_id="no-obstacle",
    )
    injected = Obstacle(
        object_id="cap15-injected",
        name="injected corridor obstacle",
        status="KNOWN_OBSTACLE",
        x_span_m=(4.0, 5.0),
        y_span_m=(-13.525, -12.525),
        z_span_m=(5.8, 6.5),
        source_path="vln.carla.scene_derived_planning validation",
        source_pointer="/injected",
        ray_confirmed=True,
        note="plan-view obstacle injected on the measured path for sensitivity",
    )
    with_obstacle = _fixture_plan(
        _fixture_bay(),
        _start(9.0, CENTER_Y, 180.0, "injected-obstacle"),
        fixture_cells,
        known=(injected,),
        scene_id="injected-obstacle",
    )
    summary["obstacle_sensitivity"] = {
        "data_class": "CONTROLLED_FIXTURE_ON_MEASURED_DIMENSIONS",
        "base": {
            "status": base_obstacle.status,
            "connector_geometry_feasible": base_obstacle.stage_status[
                "connector_geometry_feasible_count"
            ],
        },
        "with_injected_obstacle": {
            "status": with_obstacle.status,
            "connector_geometry_feasible": with_obstacle.stage_status[
                "connector_geometry_feasible_count"
            ],
        },
    }
    records["fixture_no_obstacle"] = {
        "data_class": "CONTROLLED_FIXTURE_ON_MEASURED_DIMENSIONS",
        "result": _plan_summary(base_obstacle),
    }
    records["fixture_injected_obstacle"] = {
        "data_class": "CONTROLLED_FIXTURE_ON_MEASURED_DIMENSIONS",
        "result": _plan_summary(with_obstacle),
    }

    summary["scene_constraints_consumed"] = list(
        clear_input.constraints.get("hard_connector_constraints", ())
    )
    summary["semantic_note"] = (
        "geometric candidate generation is not production certification; "
        "DirectionalUsableRegion.production_ready is False, so no measured-scene "
        "input can be reported production executable in this phase"
    )
    summary["evidence_files"] = [
        "north_strip_real_grid.json",
        "north_strip_clear_occupancy.json",
        "live_model_records.json",
        "fixture_sensitivity.json",
    ]

    (output / "summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    (output / "north_strip_real_grid.json").write_text(
        json.dumps(records["north_strip_real_grid"], indent=1, ensure_ascii=False),
        encoding="utf-8",
    )
    (output / "north_strip_clear_occupancy.json").write_text(
        json.dumps(records["north_strip_clear_occupancy"], indent=1, ensure_ascii=False),
        encoding="utf-8",
    )
    live_records = {
        key: value for key, value in records.items() if key.startswith("live_")
    }
    (output / "live_model_records.json").write_text(
        json.dumps(live_records, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    fixture_records = {
        key: value for key, value in records.items() if key.startswith("fixture_")
    }
    (output / "fixture_sensitivity.json").write_text(
        json.dumps(fixture_records, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps(summary, indent=1, ensure_ascii=False))
    return 0



if __name__ == "__main__":
    raise SystemExit(main())