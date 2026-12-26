"""CAP-SIM-LOOP-18-WP1 offline search harness.

Builds production ``SearchInputs`` for the recorded dyn-edd75145 scene
(start (-9.3, -18.5, -90 deg) -> staging (-2.582828, -21.6, 0 deg)) from the
recorded CAP-SIM-LOOP-17 cluster-01 occupancy capture, then runs the REAL
production functions from ``vln.carla.north_w6_connector_search``. Nothing in
this file replaces a production solver; it only assembles recorded inputs.

All world-frame quantities are taken from recorded artifacts:

* start pose / staging pose / endpoint identity:
  docs/evidence/cap-sim-loop-17/wp2-joint-plans/dyn-edd75145/joint_plan.json
* occupancy grid:
  docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01/occupancy_capture.json
* west wall x = -14.8 (east face of the c01 solid obstacle column):
  CAP-SIM-LOOP-17 EXECUTION-REPORT C7 derivation note
* bay closed end (wheel-stop conservative surrogate): bay centre (1.02, -21.5)
  heading east, recorded bay size 5.406 x 2.38 -> east end x = 3.723

Boundary derivation differences vs the CAP-SIM-LOOP-17 C7 run are declared in
``harness_provenance``; the search/evaluat* functions themselves are untouched
production code.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))

from vln.carla.approach_feasibility import ApproachEndpoint  # noqa: E402
from vln.carla.north_strip_approach_feasibility import ApproachStart  # noqa: E402
from vln.carla.north_strip_w6_reassessment import (  # noqa: E402
    Boundary,
    W6Inputs,
)
from vln.carla.target_slot_geometry import ObservedEnvelope  # noqa: E402
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CellGrid,
    SearchInputs,
)
from vln.parking.alignment import AlignmentTolerances  # noqa: E402
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.route_control import (  # noqa: E402
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)

CLUSTER_01 = (
    REPO
    / "docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01"
)
JOINT_PLAN_PATH = (
    REPO / "docs/evidence/cap-sim-loop-17/wp2-joint-plans/dyn-edd75145/joint_plan.json"
)

START = (-9.3, -18.5, math.radians(-90.0))
STAGING = (-2.582828, -21.6, 0.0)
ENDPOINT_ID = "dyn-edd75145_mouth_s+0.000_l-0.100"

#: Bay closed end (recorded bay centre 1.02 heading east, 5.406 m long).
BAY_EAST_END_X = 3.723
BAY_SOUTH_Y = -22.69
BAY_NORTH_Y = -20.31
#: East face of the c01 solid obstacle column west of the corridor.
WEST_WALL_X = -14.8

HARNESS_PROVENANCE = {
    "occupancy": str(CLUSTER_01 / "occupancy_capture.json"),
    "plan": str(JOINT_PLAN_PATH),
    "west_wall": (
        "x=-14.8 east face of the c01 solid obstacle column "
        "(CAP-SIM-LOOP-17 C7 note); spans the full occupancy coverage y-range"
    ),
    "wheel_stop": (
        "conservative surrogate strip at the recorded bay closed end "
        "x=[3.723, 3.923] y=[-22.69, -20.31]; the connector path never enters "
        "the bay so this can only tighten clearance"
    ),
    "south_line": "occupancy coverage south edge (non-collision bookkeeping)",
    "east_visual_boundary": "occupancy coverage east edge x=3.605",
    "known_obstacles": (
        "empty: the recorded plan has min_known_clearance_m=null "
        "(obstacles only participate as occupancy cells)"
    ),
    "footprint": "PARKING_FOOTPRINT 5.006 x 1.88 m",
    "tolerances": "AlignmentTolerances() production defaults",
    "vehicle_model": {
        "wheelbase_m": WHEELBASE,
        "max_steer_deg": math.degrees(MAX_STEER_EFF),
        "steer_command_limit": STEER_COMMAND_LIMIT,
        "commandable_steer_deg": math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT,
    },
}


def load_recorded_cells() -> CellGrid:
    payload = json.loads(
        (CLUSTER_01 / "occupancy_capture.json").read_text(encoding="utf-8")
    )
    grid = payload["grid"]
    return CellGrid(
        origin_x=float(grid["origin_xy_m"][0]),
        origin_y=float(grid["origin_xy_m"][1]),
        step_m=float(grid["step_m"]),
        nx=int(grid["nx"]),
        ny=int(grid["ny"]),
        statuses=tuple(str(item) for item in grid["statuses"]),
    )


def build_inputs(
    cells: CellGrid | None = None,
    *,
    staging: tuple[float, float, float] = STAGING,
    endpoint_id: str = ENDPOINT_ID,
) -> SearchInputs:
    cells = cells or load_recorded_cells()
    x0, x1, y0, y1 = cells.coverage_bounds
    west_wall = Boundary(
        boundary_id="c01_west_column_east_face",
        source="CAP-SIM-LOOP-17 C7: solid obstacle column east face x=-14.8",
        start=(WEST_WALL_X, y0),
        end=(WEST_WALL_X, y1),
        required_clearance_m=AlignmentTolerances().obstacle_clearance_m,
        is_collision_boundary=True,
    )
    south_line = Boundary(
        boundary_id="occupancy_coverage_south_edge",
        source="coverage bounds, non-collision bookkeeping",
        start=(x0, y0),
        end=(x1, y0),
        required_clearance_m=0.0,
        is_collision_boundary=False,
    )
    east_visual = Boundary(
        boundary_id="occupancy_coverage_east_edge",
        source="coverage bounds, non-collision bookkeeping",
        start=(x1, y0),
        end=(x1, y1),
        required_clearance_m=0.0,
        is_collision_boundary=False,
    )
    start = ApproachStart(
        start_id="cap18_wp1_recorded_start",
        x=START[0],
        y=START[1],
        yaw_rad=START[2],
        source="recorded joint_plan.json start_pose",
    )
    endpoint = ApproachEndpoint(
        endpoint_id=endpoint_id,
        x=staging[0],
        y=staging[1],
        yaw_rad=staging[2],
        standoff_m=0.602828,
        lateral_m=-0.1,
        source="recorded joint_plan.json staging_pose",
    )
    w6 = W6Inputs(
        evidence_dir=CLUSTER_01,
        start=start,
        endpoints=(endpoint,),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(staging[0], staging[1]),
        target_heading_rad=staging[2],
        edge_y_m=-21.5,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=west_wall,
        south_line=south_line,
        east_visual_boundary=east_visual,
        wheel_stop_polygon=(
            (BAY_EAST_END_X, BAY_SOUTH_Y),
            (BAY_EAST_END_X + 0.2, BAY_SOUTH_Y),
            (BAY_EAST_END_X + 0.2, BAY_NORTH_Y),
            (BAY_EAST_END_X, BAY_NORTH_Y),
        ),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-SIM-LOOP-18-WP1 recorded-scene harness",
    )
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry={},
        source_hashes={},
        center_region=None,
        usable_region=None,
    )


def recorded_plan() -> dict:
    return json.loads(JOINT_PLAN_PATH.read_text(encoding="utf-8"))
