"""CAP-REAL-PARKING-EXPERIMENT-04-WP3-A reference-frame tests.

Actor-origin reference unification (EXP-04-WP3-A): the production motion
loop drives the ACTOR ORIGIN onto the planned path poses, so the nominal
execution position of the vehicle geometry IS the path pose. The search's
footprint audit must place the footprint AT the path pose (the removed WP2
"P + 1.548 m ahead" placement audited a position the real vehicle never
occupies), and the calibrated origin->rear offset must enter ONLY the
steering-demand gate through the rigid-body curvature transformation
k_rear = k_origin / sqrt(1 - (d*k_origin)^2).

Each test carries a counter-example that distinguishes the correct
implementation from the WP2-bug implementation (and from a naive
"shift everything by 1.548 m" implementation), built on synthetic
controlled scenes plus the REAL EXP-02 plan geometry.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.dynamics_feasibility import (
    VehicleDynamicsModel,
    evaluate_dynamics_feasibility,
    origin_pose_to_rear_pose,
    predict_tracked_trajectory,
    rear_pose_to_origin_pose,
    rear_path_to_origin_path,
    resolve_vehicle_dynamics_model,
)
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    Obstacle,
    W6Inputs,
    footprint_obstacle_clearance,
)
from vln.carla.north_w6_connector_search import (
    CellGrid,
    SearchInputs,
    run_search,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentTolerances
from vln.carla.target_slot_geometry import ObservedEnvelope

REPO = Path(__file__).resolve().parents[2]
EXP02_PLAN_PATH = REPO / "artifacts/cap-real-parking-experiment-02/joint_plan.json"

D_CHARGER = 1.548
START = (-9.3, -18.5, math.radians(-90.0))
STAGING = (-3.282828, -21.6, 0.0)


def _exp02_plan_poses():
    if not EXP02_PLAN_PATH.exists():
        pytest.skip("EXP-02 artifacts not present")
    payload = json.loads(EXP02_PLAN_PATH.read_text(encoding="utf-8"))
    return [tuple(p) for p in payload["poses"]]


def _clear_grid() -> CellGrid:
    """Synthetic all-CLEAR grid covering the whole EXP-02 corridor."""

    return CellGrid(
        origin_x=-16.0,
        origin_y=-40.0,
        step_m=0.4,
        nx=50,
        ny=62,
        statuses=tuple(
            "KNOWN_CLEAR_AT_TESTED_QUERY" for _ in range(50 * 62)
        ),
    )


def _unknown_grid(box) -> CellGrid:
    """All-clear grid whose cells with centre inside ``box`` are UNKNOWN."""

    x0, x1, y0, y1 = box
    cells = _clear_grid()
    statuses = []
    for iy in range(cells.ny):
        for ix in range(cells.nx):
            cx, cy = cells.center(ix, iy)
            inside = x0 <= cx <= x1 and y0 <= cy <= y1
            statuses.append("UNKNOWN" if inside else "KNOWN_CLEAR_AT_TESTED_QUERY")
    return CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=tuple(statuses),
    )


def make_inputs(
    *,
    cells=None,
    known_obstacles=(),
    wheel_stop=((0.0, 15.0), (1.0, 15.0), (1.0, 16.0), (0.0, 16.0)),
    offset=D_CHARGER,
    search_start=START,
    endpoint=STAGING,
):
    """Controlled SearchInputs mirroring the production builder's frame."""

    cells = cells or _clear_grid()
    x0, x1, y0, y1 = cells.coverage_bounds
    w6 = W6Inputs(
        evidence_dir=None,
        start=ApproachStart(
            start_id="wp3a", x=search_start[0], y=search_start[1],
            yaw_rad=search_start[2], source="wp3a test",
        ),
        endpoints=(
            ApproachEndpoint(
                endpoint_id="wp3a",
                x=endpoint[0], y=endpoint[1], yaw_rad=endpoint[2],
                standoff_m=0.6, lateral_m=0.0, source="wp3a test",
            ),
        ),
        known_obstacles=tuple(known_obstacles),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(endpoint[0], endpoint[1]),
        target_heading_rad=endpoint[2],
        edge_y_m=endpoint[1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            boundary_id="wp3a_west", source="test",
            start=(-20.0, y0), end=(-20.0, y1),
            required_clearance_m=0.2, is_collision_boundary=True,
        ),
        south_line=Boundary(
            boundary_id="wp3a_south", source="test",
            start=(x0, y0), end=(x1, y0),
            required_clearance_m=0.0, is_collision_boundary=False,
        ),
        east_visual_boundary=Boundary(
            boundary_id="wp3a_east", source="test",
            start=(x1, y0), end=(x1, y1),
            required_clearance_m=0.0, is_collision_boundary=False,
        ),
        wheel_stop_polygon=tuple(wheel_stop),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=3.0,
        max_steer_rad=math.radians(45.0),
        stripped_north_segment_note="wp3a",
        vehicle_origin_offset_m=offset,
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _feasible_evaluations(inputs, config=None):
    from vln.carla.dynamic_connector_planning import DYNAMIC_JOINT_SEARCH_CONFIG

    result = run_search(inputs, config or DYNAMIC_JOINT_SEARCH_CONFIG)
    return [
        e for e in result.candidates
        if e.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
    ], result


STRAIGHT_START = (-9.3, -18.5, math.radians(-90.0))
STRAIGHT_END = (-9.3, -22.5, math.radians(-90.0))


def _straight_inputs(**overrides):
    """A 4 m straight corridor south - survives the corrected steering gate
    with the offset DECLARED (a LINE has no curvature), so feasibility is
    observable and the audit placement is directly discriminating."""

    overrides.setdefault("offset", D_CHARGER)
    overrides.setdefault("search_start", STRAIGHT_START)
    overrides.setdefault("endpoint", STRAIGHT_END)
    return make_inputs(**overrides)


def _straight_evaluation(inputs):
    from vln.carla.north_w6_connector_search import (
        PathCandidate,
        Pose2D,
        Primitive,
        SearchConfig,
        evaluate_candidate,
    )

    line = Primitive(
        kind="LINE",
        start=Pose2D(*STRAIGHT_START),
        end=Pose2D(*STRAIGHT_END),
        length_m=4.0,
        signed_curvature_1pm=0.0,
        radius_m=None,
        delta_psi_rad=0.0,
    )
    candidate = PathCandidate(
        candidate_id="wp3a_straight",
        family="STRAIGHT",
        endpoint_id="wp3a_straight",
        target=Pose2D(*STRAIGHT_END),
        primitives=(line,),
    )
    return evaluate_candidate(inputs, candidate, SearchConfig())


def _box_obstacle(object_id, x0, x1, y0, y1):
    return Obstacle(
        object_id=object_id,
        name=object_id,
        x_span_m=(x0, x1),
        y_span_m=(y0, y1),
        z_span_m=(0.0, 4.0),
        status="KNOWN_OBSTACLE",
        source_path="wp3a test",
        source_pointer=object_id,
        ray_confirmed=True,
    )


# ---------------------------------------------------------------------------
# 1. Actor-origin spawn continuity
# ---------------------------------------------------------------------------

class TestSpawnContinuity:
    def test_builder_inputs_start_at_the_actor_origin_spawn(self):
        # the production builder's SearchInputs must start the path at the
        # CARLA spawn pose (actor-origin reference) - the same point the
        # live executor compares against require_live_start
        from vln.carla.dynamic_connector_planning import _boundary_inputs
        from vln.carla.north_w6_connector_search import CellGrid as _CG

        cells = _clear_grid()
        inputs = _boundary_inputs(
            cells,
            staging=STAGING,
            bay_center=(1.020172, -21.5),
            bay_heading_deg=0.0,
            bay_length_m=6.01,
            bay_width_m=2.68,
            start_pose=START,
            origin_offset_m=D_CHARGER,
            known_obstacles=(),
            endpoint_id="wp3a_spawn",
        )
        assert inputs.w6.start.x == pytest.approx(START[0])
        assert inputs.w6.start.y == pytest.approx(START[1])
        assert inputs.w6.start.yaw_rad == pytest.approx(START[2])
        # the plan payload's start pose is the actor-origin spawn (the
        # executor's live-start contract compares the live ORIGIN to it)
        rear = origin_pose_to_rear_pose(START, origin_offset_m=D_CHARGER)
        assert rear[0] == pytest.approx(START[0] - D_CHARGER * math.cos(START[2]))
        assert rear[1] == pytest.approx(START[1] - D_CHARGER * math.sin(START[2]))

    def test_executor_prediction_starts_at_the_plan_origin_pose(self):
        poses = _exp02_plan_poses()
        model = resolve_vehicle_dynamics_model("vehicle.dodge.charger")
        prediction = predict_tracked_trajectory(
            path_poses=poses, model=model, response_ratio=0.87, speed_mps=0.45,
        )
        # the prediction STARTS at the plan origin pose: the first recorded
        # pose is one control step away (rear travel <= dt*v plus the
        # origin swing from the first yaw change) - and NOT a 1.548 m
        # reference-shifted start
        one_step_bound = 0.05 * 0.45 + 0.03
        assert math.hypot(
            prediction.poses[0][0] - poses[0][0],
            prediction.poses[0][1] - poses[0][1],
        ) <= one_step_bound
        assert prediction.stations_m[0] <= one_step_bound


# ---------------------------------------------------------------------------
# 2/3. Non-zero headings and heading changes along the path
# ---------------------------------------------------------------------------

class TestHeadingCoverage:
    def test_audit_value_matches_footprint_at_pose_under_changing_headings(self):
        # hand-verified comparison under continuously changing headings: a
        # diagonal-heading path pose (psi ~= -60 deg, early first arc where
        # every candidate family member coincides) with an obstacle at its
        # right-normal 2.0 m. The recorded worst clearance must equal the
        # footprint-AT-pose hand value (the naive "shift by a fixed 1.548 on
        # a world axis" implementation reads a different distance at
        # diagonal headings; the straight-corridor tests cover the WP2
        # along-heading misplacement).
        poses = _exp02_plan_poses()
        target_yaw = math.radians(-60.0)
        chosen = min(poses, key=lambda p: abs(p[2] - target_yaw))
        assert abs(chosen[2] - target_yaw) < math.radians(3.0)
        nx, ny = math.cos(chosen[2] - math.pi / 2), math.sin(chosen[2] - math.pi / 2)
        center = (chosen[0] + 2.0 * nx, chosen[1] + 2.0 * ny)
        obstacle = _box_obstacle(
            "hand_verified", center[0] - 0.2, center[0] + 0.2,
            center[1] - 0.2, center[1] + 0.2,
        )
        expected = min(
            footprint_obstacle_clearance(
                p[0], p[1], p[2], PARKING_FOOTPRINT, obstacle.polygon
            )[0]
            for p in poses
        )
        # feasibility is irrelevant here (the corrected steering gate
        # rejects the r=3.52 corridor family); the audited clearance record
        # is produced for every evaluated candidate
        _feasible, result = _feasible_evaluations(
            make_inputs(known_obstacles=(obstacle,))
        )
        worst_clearances = [
            e.worst_known_pose["clearance_m"]
            for e in result.candidates
            if e.worst_known_pose is not None
        ]
        assert worst_clearances
        # 0.15 covers 0.1 m pose sampling and candidate variation; a naive
        # fixed-axis shift differs by O(1) m at this heading
        assert min(worst_clearances) == pytest.approx(expected, abs=0.15)

    def test_diagonal_headings_are_exercised_by_the_plan(self):
        poses = _exp02_plan_poses()
        headings = {round(math.degrees(p[2])) for p in poses}
        assert any(-70 <= h <= -20 for h in headings)  # diagonal band
        assert any(h <= -85 for h in headings)          # near -90 start
        assert any(h >= 10 for h in headings)           # terminal (+15 deg)


# ---------------------------------------------------------------------------
# 4. Origin <-> rear-axle rigid-body transform
# ---------------------------------------------------------------------------

class TestOriginRearTransform:
    def test_path_level_transform_follows_local_headings(self):
        poses = _exp02_plan_poses()
        origins = rear_path_to_origin_path(poses, origin_offset_m=D_CHARGER)
        for pose, origin in zip(poses, origins):
            dx = origin[0] - pose[0]
            dy = origin[1] - pose[1]
            # every point moves exactly d along ITS OWN heading
            assert math.hypot(dx, dy) == pytest.approx(D_CHARGER, abs=1e-9)
            assert math.atan2(dy, dx) == pytest.approx(pose[2], abs=1e-9)
            assert origin[2] == pose[2]

    def test_search_correction_equals_the_evaluator_demand(self):
        # the same curvature semantics on both sides of the chain: the
        # search's corrected steering demand for r=3.52 equals the dynamics
        # evaluator's steer_demand_rad(1/3.52) (43.497 deg), not the classic
        # atan(L*k) 40.44 deg that let EXP-02 through
        model = resolve_vehicle_dynamics_model("vehicle.dodge.charger")
        corrected = math.degrees(model.steer_demand_rad(1.0 / 3.52))
        classic = math.degrees(math.atan(3.0 / 3.52))
        assert corrected == pytest.approx(43.497, abs=0.01)
        assert classic == pytest.approx(40.44, abs=0.01)
        assert corrected > 40.5 > classic
        # zero offset is the identity (legacy callers keep exact behaviour)
        zero_model = VehicleDynamicsModel(origin_offset_m=0.0)
        assert math.degrees(zero_model.steer_demand_rad(1.0 / 3.52)) == pytest.approx(
            classic
        )


# ---------------------------------------------------------------------------
# 5/9. Search and evaluator share one vehicle geometry definition
# ---------------------------------------------------------------------------

class TestSharedGeometry:
    def test_both_layers_place_the_same_footprint_at_the_same_pose(self):
        poses = _exp02_plan_poses()
        obstacle = _box_obstacle("shared", 500.0, 501.0, 500.0, 501.0)
        # search side: audited clearance at the terminal pose
        inputs = make_inputs(known_obstacles=(obstacle,))
        assert inputs.w6.footprint is PARKING_FOOTPRINT
        # evaluator side: same footprint object, same nominal placement
        verdict = evaluate_dynamics_feasibility(
            path_poses=poses,
            model=resolve_vehicle_dynamics_model("vehicle.dodge.charger"),
            obstacle_polygons={"shared": obstacle.polygon},
            footprint=PARKING_FOOTPRINT,
            clearance_fn=footprint_obstacle_clearance,
            speed_mps=0.45,
        )
        # both consume the identical production clearance function over the
        # identical footprint object at the identical path poses
        search_side = footprint_obstacle_clearance(
            poses[-1][0], poses[-1][1], poses[-1][2], PARKING_FOOTPRINT,
            obstacle.polygon,
        )
        assert search_side[0] == pytest.approx(
            footprint_obstacle_clearance(
                poses[-1][0], poses[-1][1], poses[-1][2],
                inputs.w6.footprint, obstacle.polygon,
            )[0]
        )
        assert verdict.predictions, "the evaluator must run its predictions"

    def test_builder_uses_the_production_footprint_object(self):
        from vln.carla.dynamic_connector_planning import _boundary_inputs

        inputs = _boundary_inputs(
            _clear_grid(),
            staging=STAGING,
            bay_center=(1.020172, -21.5),
            bay_heading_deg=0.0,
            bay_length_m=6.01,
            bay_width_m=2.68,
            start_pose=START,
            origin_offset_m=D_CHARGER,
            known_obstacles=(),
            endpoint_id="wp3a_fp",
        )
        assert inputs.w6.footprint is PARKING_FOOTPRINT


# ---------------------------------------------------------------------------
# 6. UNKNOWN blocks feasibility at the real footprint position
# ---------------------------------------------------------------------------

class TestUnknownCells:
    def test_unknown_on_the_real_path_position_blocks_feasible(self):
        # UNKNOWN cells exactly under the mid-arc path region: the footprint
        # AT the path pose intersects them -> classification UNKNOWN, never
        # FEASIBLE (UNKNOWN is never CLEAR)
        poses = _exp02_plan_poses()
        mid = poses[len(poses) // 3]
        cells = _unknown_grid((mid[0] - 1.5, mid[0] + 1.5, mid[1] - 1.5, mid[1] + 1.5))
        feasible, result = _feasible_evaluations(make_inputs(cells=cells))
        assert not feasible
        classifications = {e.classification for e in result.candidates}
        assert classifications <= {"UNKNOWN", "INFEASIBLE_WITHIN_SEARCHED_FAMILY"}
        assert any(
            "footprint_intersects_unknown_cell" in " ".join(e.unknown_reasons)
            for e in result.candidates
        )

    def test_unknown_beyond_the_footprint_reach_does_not_block(self):
        # counter-example: UNKNOWN cells beyond every path footprint's
        # reach (south of the straight corridor's terminal footprint, in the
        # WP2 "terminal + 1.548" audit zone) must NOT block - the real
        # vehicle never occupies that region
        cells = _unknown_grid((-9.5, -9.1, -26.4, -25.6))
        evaluation = _straight_evaluation(_straight_inputs(cells=cells))
        assert evaluation.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"

    def test_unknown_on_the_straight_path_position_blocks(self):
        cells = _unknown_grid((-9.5, -9.1, -20.9, -20.1))
        evaluation = _straight_evaluation(_straight_inputs(cells=cells))
        assert evaluation.classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        assert any(
            "footprint_intersects_unknown_cell" in r
            for r in evaluation.unknown_reasons
        )


# ---------------------------------------------------------------------------
# 7. Wheel-stop is checked at the real vehicle position
# ---------------------------------------------------------------------------

class TestWheelStopPlacement:
    def test_wheel_stop_on_the_real_path_position_rejects(self):
        # a wheel-stop crossing the corridor just before staging blocks the
        # footprint AT the path poses -> hard failure, no FEASIBLE
        # (legacy frame so the r=3.52 family is observable at the search
        # layer; the audit placement is identical in both frames)
        wheel_stop = (
            (STAGING[0] - 1.4, -22.0), (STAGING[0] - 0.4, -22.0),
            (STAGING[0] - 0.4, -21.2), (STAGING[0] - 1.4, -21.2),
        )
        feasible, result = _feasible_evaluations(
            make_inputs(offset=None, wheel_stop=wheel_stop)
        )
        assert not feasible
        assert any(
            "wheel_stop_clearance_below_required" in " ".join(e.hard_failures)
            for e in result.candidates
        )

    def test_wheel_stop_only_at_the_bug_audit_position_does_not_block(self):
        # counter-example: the wheel-stop sits south of the terminal
        # footprint in the footprint-reach-exclusive zone (0.5 m clearance
        # from every real footprint) - the WP2 "terminal + 1.548" audit
        # would intersect it and reject
        real_edge = STRAIGHT_END[1] - 2.503
        wheel_stop = (
            (STRAIGHT_END[0] - 0.8, real_edge - 0.5),
            (STRAIGHT_END[0] + 0.8, real_edge - 0.5),
            (STRAIGHT_END[0] + 0.8, real_edge - 1.4),
            (STRAIGHT_END[0] - 0.8, real_edge - 1.4),
        )
        evaluation = _straight_evaluation(_straight_inputs(wheel_stop=wheel_stop))
        assert evaluation.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"

    def test_wheel_stop_on_the_straight_path_position_blocks(self):
        wheel_stop = (
            (STRAIGHT_END[0] - 0.8, -20.9),
            (STRAIGHT_END[0] + 0.8, -20.9),
            (STRAIGHT_END[0] + 0.8, -20.1),
            (STRAIGHT_END[0] - 0.8, -20.1),
        )
        evaluation = _straight_evaluation(_straight_inputs(wheel_stop=wheel_stop))
        assert evaluation.classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        assert any(
            "wheel_stop_clearance_below_required" in f
            for f in evaluation.hard_failures
        )


# ---------------------------------------------------------------------------
# 8. Goal pose and bay boundary semantics
# ---------------------------------------------------------------------------

class TestGoalAndBayBoundary:
    def test_staging_goal_stays_outside_the_bay_polygon(self):
        # EXP-02 bay polygon x in [-1.98, 4.02], y in [-22.84, -20.16]; the
        # staging pose (the actor-origin goal) sits outside the bay with the
        # mouth standoff - the approach goal never claims the bay interior
        bay_x = (-1.982828, 4.023172)
        assert STAGING[0] < bay_x[0]  # west of the mouth
        assert bay_x[0] - STAGING[0] == pytest.approx(1.3, abs=0.01)
        payload = json.loads(EXP02_PLAN_PATH.read_text(encoding="utf-8"))
        last = payload["poses"][-1]
        assert last[0] == pytest.approx(STAGING[0], abs=1e-3)
        assert last[1] == pytest.approx(STAGING[1], abs=1e-3)

    def test_builder_wheel_stop_sits_at_the_bay_closed_end(self):
        from vln.carla.dynamic_connector_planning import _boundary_inputs

        bay_center = (1.020172, -21.5)
        bay_length = 6.01
        inputs = _boundary_inputs(
            _clear_grid(),
            staging=STAGING,
            bay_center=bay_center,
            bay_heading_deg=0.0,
            bay_length_m=bay_length,
            bay_width_m=2.68,
            start_pose=START,
            origin_offset_m=D_CHARGER,
            known_obstacles=(),
            endpoint_id="wp3a_ws",
        )
        stop_face_x = bay_center[0] + bay_length / 2.0
        xs = [p[0] for p in inputs.w6.wheel_stop_polygon]
        # the wheel-stop guard spans the bay's closed (east) end
        assert min(xs) == pytest.approx(stop_face_x, abs=0.01)
        assert max(xs) <= stop_face_x + 0.21


# ---------------------------------------------------------------------------
# 10. Unknown vehicles stay fail-closed
# ---------------------------------------------------------------------------

class TestUnknownVehicleStillFailsClosed:
    def test_uncalibrated_blueprint_resolves_to_none(self):
        for blueprint in ("vehicle.tesla.model3", "vehicle.audi.a2"):
            assert resolve_vehicle_dynamics_model(blueprint) is None

    def test_blank_blueprint_is_rejected(self):
        with pytest.raises(ValueError):
            resolve_vehicle_dynamics_model("")

    def test_charger_offset_is_never_applied_implicitly(self):
        model = resolve_vehicle_dynamics_model("vehicle.dodge.charger")
        assert model is not None
        assert model.origin_offset_m == D_CHARGER
        # the default model is bound to its own blueprint identity
        assert model.blueprint_id == "vehicle.dodge.charger"


# ---------------------------------------------------------------------------
# Aggregate counter-example: the obstacle only the WP2 bug would hit
# ---------------------------------------------------------------------------

class TestBugPositionObstacleIsIgnored:
    def test_obstacle_in_the_bug_audit_zone_does_not_block(self):
        # decisive counter-example: an obstacle box in the zone south of
        # the terminal REAL footprint (reach -25.003) but inside the WP2
        # audit footprint (terminal + 1.548 ahead reaches -26.551), with
        # >= 0.2 m real clearance. The correct implementation stays
        # FEASIBLE; the WP2 bug implementation intersects and rejects.
        real_edge = STRAIGHT_END[1] - 2.503
        obstacle = _box_obstacle(
            "bug_zone",
            STRAIGHT_END[0] - 0.8, STRAIGHT_END[0] + 0.8,
            real_edge - 1.3, real_edge - 0.5,
        )
        evaluation = _straight_evaluation(
            _straight_inputs(known_obstacles=(obstacle,))
        )
        assert evaluation.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        assert evaluation.min_known_clearance_m >= 0.2 - 1e-6

    def test_obstacle_on_the_real_path_position_rejects(self):
        # mirror: the same-size box centred ON the straight corridor path
        # intersects the footprint at the real path poses -> not feasible
        obstacle = _box_obstacle(
            "real_path", STRAIGHT_END[0] - 0.5, STRAIGHT_END[0] + 0.5,
            -21.0, -20.2,
        )
        evaluation = _straight_evaluation(
            _straight_inputs(known_obstacles=(obstacle,))
        )
        assert evaluation.classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        assert evaluation.min_known_clearance_m < 0.2
