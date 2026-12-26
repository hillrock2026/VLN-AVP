"""CAP-SIM-LOOP-18-WP1: actuator-feasibility regression over production code.

Every test drives the REAL production functions — ``solve_lal``,
``solve_lal_lal``, ``evaluate_candidate``, ``run_search``,
``Primitive.required_steer_deg``, ``bridge_discovery_target``,
``load_joint_connector_plan`` — against the recorded CAP-SIM-LOOP-17
dyn-edd75145 scene (start (-9.3, -18.5, -90 deg) -> staging
(-2.582828, -21.6, 0 deg), cluster-01 occupancy grid) or minimal synthetic
grids. No safety threshold is widened anywhere in this module; the asserted
commandable steering limit is exactly ``MAX_STEER_EFF * STEER_COMMAND_LIMIT``
(40.5 deg), derived from the production controller constants.

Scene-input derivation for the recorded fixtures (declared, conservative):
west wall = x -14.8 (east face of the c01 solid obstacle column, per the
CAP-SIM-LOOP-17 C7 note); wheel stop = a strip at the recorded bay closed end
x in [3.723, 3.923]; the connector never enters the bay, so this surrogate can
only tighten clearance.
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import replace
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.dynamic_target_bridge import (
    BridgeRejected,
    bridge_discovery_target,
    joint_plan_identity_matches,
)
from vln.carla.joint_execution import (
    ApproachTerminalError,
    load_joint_connector_plan,
)
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    W6Inputs,
    load_evidence,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    COMMANDABLE_STEER_LIMIT_DEG,
    CellGrid,
    PathCandidate,
    Pose2D,
    SearchConfig,
    SearchInputs,
    arc_primitive,
    evaluate_candidate,
    line_primitive,
    run_search,
    solve_lal,
    solve_lal_lal,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

_REPO = Path(__file__).resolve().parents[2]
_CLUSTER01 = (
    _REPO
    / "docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01"
)
_RECORDED_PLAN = (
    _REPO
    / "docs/evidence/cap-sim-loop-17/wp2-joint-plans/dyn-edd75145/joint_plan.json"
)
_LIVE01_RECORD = json.loads(
    (
        _REPO
        / "docs/evidence/cap-sim-loop-15-live-01/discovery/clusters/"
        "cluster-01/targets.json"
    ).read_text(encoding="utf-8")
)["records"][0]

START = Pose2D(-9.3, -18.5, math.radians(-90.0))
STAGING = Pose2D(-2.582828, -21.6, 0.0)
ENDPOINT_ID = "dyn-edd75145_mouth_s+0.000_l-0.100"

#: The largest radius whose required steering is still commandable:
#: R = WHEELBASE / tan(MAX_STEER_EFF * STEER_COMMAND_LIMIT).
R_COMMANDABLE = WHEELBASE / math.tan(MAX_STEER_EFF * STEER_COMMAND_LIMIT)

LR_CONFIG = SearchConfig(
    lal_radii_m=(3.10,),
    lal_turn_modes=("short",),
    lal_lal_radii_m=(3.60, 4.50),
    lal_lal_leading_straight_m=(0.0,),
    lal_lal_angle_sets_deg=(("LALAL_LR", 105.0, -15.0),),
)


def _recorded_cells() -> CellGrid:
    payload = json.loads(
        (_CLUSTER01 / "occupancy_capture.json").read_text(encoding="utf-8")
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


@pytest.fixture(scope="module")
def recorded_inputs():
    cells = _recorded_cells()
    x0, x1, y0, y1 = cells.coverage_bounds
    w6 = W6Inputs(
        evidence_dir=_CLUSTER01,
        start=ApproachStart(
            start_id="cap18_wp1_start",
            x=START.x,
            y=START.y,
            yaw_rad=START.yaw_rad,
            source="recorded joint_plan.json start_pose",
        ),
        endpoints=(
            ApproachEndpoint(
                endpoint_id=ENDPOINT_ID,
                x=STAGING.x,
                y=STAGING.y,
                yaw_rad=STAGING.yaw_rad,
                standoff_m=0.602828,
                lateral_m=-0.1,
                source="recorded joint_plan.json staging_pose",
            ),
        ),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(STAGING.x, STAGING.y),
        target_heading_rad=STAGING.yaw_rad,
        edge_y_m=-21.5,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            boundary_id="c01_west_column_east_face",
            source="CAP-SIM-LOOP-17 C7 note",
            start=(-14.8, y0),
            end=(-14.8, y1),
            required_clearance_m=AlignmentTolerances().obstacle_clearance_m,
            is_collision_boundary=True,
        ),
        south_line=Boundary(
            boundary_id="coverage_south_edge",
            source="coverage bounds",
            start=(x0, y0),
            end=(x1, y0),
            required_clearance_m=0.0,
            is_collision_boundary=False,
        ),
        east_visual_boundary=Boundary(
            boundary_id="coverage_east_edge",
            source="coverage bounds",
            start=(x1, y0),
            end=(x1, y1),
            required_clearance_m=0.0,
            is_collision_boundary=False,
        ),
        wheel_stop_polygon=(
            (3.723, -22.69),
            (3.923, -22.69),
            (3.923, -20.31),
            (3.723, -20.31),
        ),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="cap18-wp1 recorded-scene test fixture",
    )
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry={},
        source_hashes={},
    )


def _synthetic_inputs(real_inputs, *, target=None, cells=None, known=()):
    """All-clear synthetic grid covering the START-relative test paths.

    Bay boundaries are moved far away so the only variables under test are
    the steering/endpoint/occupancy gates.
    """

    target = target or Pose2D(START.x + 5.52, START.y - 3.52, 0.0)
    cells = cells or CellGrid(
        origin_x=-12.0,
        origin_y=-25.0,
        step_m=0.2,
        nx=61,
        ny=76,
        statuses=(
            "KNOWN_CLEAR_AT_TESTED_QUERY",
        )
        * (61 * 76),
    )
    far_boundary = Boundary(
        boundary_id="far_wall",
        source="test",
        start=(-50.0, -50.0),
        end=(-50.0, -49.0),
        required_clearance_m=0.2,
        is_collision_boundary=True,
    )
    start = ApproachStart(
        start_id="synthetic_start",
        x=START.x,
        y=START.y,
        yaw_rad=START.yaw_rad,
        source="test",
    )
    w6 = replace(
        real_inputs.w6,
        start=start,
        target_center_xy=(target.x, target.y),
        target_heading_rad=target.yaw_rad,
        endpoints=(
            ApproachEndpoint(
                endpoint_id="synthetic_endpoint",
                x=target.x,
                y=target.y,
                yaw_rad=target.yaw_rad,
                standoff_m=0.0,
                lateral_m=0.0,
                source="test",
            ),
        ),
        known_obstacles=tuple(known),
        unknown_obstacles=(),
        wheel_stop_polygon=(
            (-50.0, -50.0),
            (-49.0, -50.0),
            (-49.0, -49.0),
            (-50.0, -49.0),
        ),
        west_wall=far_boundary,
        south_line=far_boundary,
        east_visual_boundary=far_boundary,
    )
    return SearchInputs(
        w6=w6, cells=cells, corridor_geometry={}, source_hashes={}
    )


@pytest.fixture(scope="module")
def default_inputs():
    from vln.carla.north_w6_connector_search import load_search_inputs

    return load_search_inputs()


def _lal_candidate(radius: float, target: Pose2D):
    candidate, reason = solve_lal(START, target, radius, turn_mode="short")
    assert candidate is not None, reason
    return PathCandidate(
        candidate_id=f"LAL_R{radius:.2f}_{ENDPOINT_ID}",
        family="LAL",
        endpoint_id=ENDPOINT_ID,
        target=target,
        primitives=candidate.primitives,
    )


# ---------------------------------------------------------------------------
# 1. The recorded R3.10 / 44.06 deg baseline must be rejected.


def test_original_r310_baseline_rejected_under_commandable_limit(
    recorded_inputs,
):
    candidate = _lal_candidate(3.10, STAGING)
    evaluation = evaluate_candidate(recorded_inputs, candidate, SearchConfig())
    assert evaluation.max_required_steer_deg == pytest.approx(
        44.0608, abs=1e-3
    )
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert any(
        failure.startswith("steering_limit_exceeded:44.061deg>40.500deg")
        for failure in evaluation.hard_failures
    )
    # The pre-fix 45 deg model gate would have passed it; only the command
    # clamp makes the difference.
    assert evaluation.max_required_steer_deg <= 45.0


def test_commandable_limit_is_derived_from_production_constants(recorded_inputs):
    assert COMMANDABLE_STEER_LIMIT_DEG == pytest.approx(
        math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT
    )
    assert COMMANDABLE_STEER_LIMIT_DEG == pytest.approx(40.5)
    # The evaluator gate is min(scene model limit, commandable limit): a
    # scene-provided 30 deg model limit still rules — the commandable limit
    # can only tighten, never widen, a scene's steering bound.
    radius = 5.0  # needs atan(3.0/5.0) = 30.96 deg <= 40.5 but > 30
    target = Pose2D(START.x + radius + 2.0, START.y - radius, 0.0)
    candidate = _lal_candidate(radius, target)
    synthetic = replace(
        _synthetic_inputs(recorded_inputs, target=target),
        w6=replace(
            _synthetic_inputs(recorded_inputs, target=target).w6,
            max_steer_rad=math.radians(30.0),
        ),
    )
    evaluation = evaluate_candidate(synthetic, candidate, SearchConfig())
    assert any(
        failure.startswith("steering_limit_exceeded:30.964deg>30.000deg")
        for failure in evaluation.hard_failures
    )


# ---------------------------------------------------------------------------
# 2./3. The exact 40.5 deg boundary and the 3.5125 m rounding tolerance.


def test_exact_commandable_boundary_radius_passes(default_inputs):
    radius = R_COMMANDABLE
    # Target whose perpendicular depth equals the radius: single-arc LAL.
    target = Pose2D(START.x + radius + 2.0, START.y - radius, 0.0)
    candidate = _lal_candidate(radius, target)
    inputs = _synthetic_inputs(default_inputs, target=target)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.max_required_steer_deg <= (
        COMMANDABLE_STEER_LIMIT_DEG + 1e-9
    )
    assert not any(
        failure.startswith("steering_limit_exceeded")
        for failure in evaluation.hard_failures
    )


def test_radius_3_5125_is_marginally_above_the_boundary(default_inputs):
    # 3.5125 m is the commonly-rounded "commandable minimum"; the exact
    # boundary is 3.512455... m, so 3.5125 m needs 40.5004 deg and MUST be
    # rejected. This pins the floating-point boundary behaviour.
    radius = 3.5125
    steer = math.degrees(math.atan(WHEELBASE / radius))
    assert steer > COMMANDABLE_STEER_LIMIT_DEG
    assert steer < COMMANDABLE_STEER_LIMIT_DEG + 0.001
    target = Pose2D(START.x + radius + 2.0, START.y - radius, 0.0)
    candidate = _lal_candidate(radius, target)
    inputs = _synthetic_inputs(default_inputs, target=target)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert any(
        failure.startswith("steering_limit_exceeded")
        for failure in evaluation.hard_failures
    )


# ---------------------------------------------------------------------------
# 4./5. Actuator-legal radii are accepted by the steering gate.


@pytest.mark.parametrize("radius", [3.52, 4.0])
def test_legal_radii_pass_the_steering_gate(default_inputs, radius):
    target = Pose2D(START.x + radius + 2.0, START.y - radius, 0.0)
    candidate = _lal_candidate(radius, target)
    inputs = _synthetic_inputs(default_inputs, target=target)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert not any(
        failure.startswith("steering_limit_exceeded")
        for failure in evaluation.hard_failures
    )
    assert evaluation.steering_margin_deg == pytest.approx(
        COMMANDABLE_STEER_LIMIT_DEG - evaluation.max_required_steer_deg,
        abs=1e-9,
    )


# ---------------------------------------------------------------------------
# 6. Negative straight lengths are rejected at generation.


def test_negative_leading_straight_rejected():
    # The recorded corridor depth is 3.1 m, so any radius above 3.1 m needs a
    # negative leading straight for the short +90 deg family.
    candidate, reason = solve_lal(START, STAGING, 3.52, turn_mode="short")
    assert candidate is None
    assert reason == "negative_leading_straight"


def test_negative_middle_straight_rejected():
    # LL 45/45 with equal legal radii sinks deeper than the 3.1 m corridor.
    candidate, reason = solve_lal_lal(
        START,
        STAGING,
        leading_straight_m=0.0,
        radius1_m=3.60,
        delta1_rad=math.radians(45.0),
        radius2_m=3.60,
        delta2_rad=math.radians(45.0),
        family="LALAL_LL",
    )
    assert candidate is None
    assert reason == "negative_middle_straight"


# ---------------------------------------------------------------------------
# 7./8. Endpoint residuals are hard failures.


def test_endpoint_position_residual_rejected(default_inputs):
    start = Pose2D(0.0, 0.0, 0.0)
    line = line_primitive(start, 4.0)
    candidate = PathCandidate(
        candidate_id="residual_pos",
        family="LAL",
        endpoint_id="synthetic_endpoint",
        target=Pose2D(4.1, 0.0, 0.0),
        primitives=(line,),
    )
    inputs = _synthetic_inputs(default_inputs)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert "candidate_endpoint_residual_position" in evaluation.hard_failures
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY


def test_endpoint_heading_residual_rejected(default_inputs):
    start = Pose2D(0.0, 0.0, 0.0)
    line = line_primitive(start, 4.0)
    candidate = PathCandidate(
        candidate_id="residual_yaw",
        family="LAL",
        endpoint_id="synthetic_endpoint",
        target=Pose2D(4.0, 0.0, math.radians(5.0)),
        primitives=(line,),
    )
    inputs = _synthetic_inputs(default_inputs)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert "candidate_endpoint_residual_heading" in evaluation.hard_failures


# ---------------------------------------------------------------------------
# 9. The production default search still cannot express the +90 deg
#    connector for this scene (search-space limitation, by design).


def test_default_search_cannot_express_plus_90(recorded_inputs):
    result = run_search(recorded_inputs, SearchConfig())
    assert result.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    rejections = result.generation_rejections
    assert rejections
    assert all(
        key.endswith("arc_angles_do_not_match_target_heading")
        for key in rejections
        if key.startswith("lalal")
    )


# ---------------------------------------------------------------------------
# 10. The LR over-swing family validates the full endpoint pose.


def test_lr_family_candidate_validates_full_endpoint_pose(recorded_inputs):
    result = run_search(recorded_inputs, LR_CONFIG)
    assert result.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    best = result.best
    assert best is not None
    assert best.candidate.family == "LALAL_LR"
    assert best.max_required_steer_deg <= COMMANDABLE_STEER_LIMIT_DEG
    assert best.hard_failures == ()
    assert best.unknown_reasons == ()
    # Full endpoint pose: the trajectory ends exactly at the recorded
    # staging pose (position and heading), and the first primitive starts at
    # the recorded start pose.
    last = best.candidate.primitives[-1].end
    assert math.hypot(last.x - STAGING.x, last.y - STAGING.y) <= 1e-6
    assert abs(math.remainder(last.yaw_rad - STAGING.yaw_rad, 2 * math.pi)) <= (
        1e-6
    )
    first = best.candidate.primitives[0].start
    assert math.hypot(first.x - START.x, first.y - START.y) <= 1e-6
    # Sampled trajectory is continuous and stays at 0 unknown poses.
    assert best.unknown_pose_count == 0
    assert best.footprint_outside_cell_coverage_poses == 0


# ---------------------------------------------------------------------------
# 11./12. Identity gates over the recorded plan.


def test_candidate_identity_mismatch_rejected():
    plan = load_joint_connector_plan(_RECORDED_PLAN)
    # The plan was built for dyn-edd75145; a different bridged bay (e.g. the
    # WP3 fresh-capture identity dyn-92ba1fb8) must not accept it.
    assert joint_plan_identity_matches(
        plan.candidate_id, SimpleNamespace(bay_id="dyn-edd75145")
    )
    assert not joint_plan_identity_matches(
        plan.candidate_id, SimpleNamespace(bay_id="dyn-92ba1fb8")
    )
    assert not joint_plan_identity_matches(
        None, SimpleNamespace(bay_id="dyn-edd75145")
    )


def test_endpoint_pose_identity_mismatch_rejected(tmp_path):
    payload = json.loads(_RECORDED_PLAN.read_text(encoding="utf-8"))
    # Move the declared staging pose away from the trajectory's final pose.
    payload["staging_pose"]["x"] += 0.5
    broken = tmp_path / "broken_plan.json"
    broken.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(ApproachTerminalError, match="staging pose"):
        load_joint_connector_plan(broken)


# ---------------------------------------------------------------------------
# 13.-16. Occupancy evidence fails closed at the production bridge.


def _bridgeable_record():
    record = copy.deepcopy(_LIVE01_RECORD)
    for field in (
        "target_status",
        "semantic_status",
        "geometric_status",
        "evidence_status",
    ):
        record[field] = "VALID"
    record["occupancy_status"] = "CLEAR_AT_TESTED_QUERY"
    record["occupancy"]["status"] = "CLEAR_AT_TESTED_QUERY"
    return record


def _bridge(record, now_utc=None):
    from vln.carla.parking_entities import EgoPose2D

    center = record["geometry"]["center_xy_m"]
    captured = datetime.fromisoformat(
        record["evidence"]["occupancy_captured_at_utc"]
    )
    return bridge_discovery_target(
        record,
        ego=EgoPose2D(x=center[0] - 6.0, y=center[1] + 6.0, yaw_deg=-90.0),
        side_constraint="RIGHT",
        now_utc=now_utc or captured + timedelta(seconds=60.0),
    )


def test_occupancy_missing_fails_closed():
    record = _bridgeable_record()
    del record["occupancy"]
    with pytest.raises(BridgeRejected, match="OCCUPANCY_UNKNOWN"):
        _bridge(record)


def test_occupancy_stale_fails_closed():
    record = _bridgeable_record()
    captured = datetime.fromisoformat(
        record["evidence"]["occupancy_captured_at_utc"]
    )
    with pytest.raises(BridgeRejected, match="OCCUPANCY_STALE"):
        _bridge(record, now_utc=captured + timedelta(seconds=901.0))


def test_occupancy_unknown_is_not_clear():
    record = _bridgeable_record()
    record["occupancy"]["status"] = "UNKNOWN"
    record["occupancy_status"] = "UNKNOWN"
    with pytest.raises(BridgeRejected, match="OCCUPANCY_UNKNOWN"):
        _bridge(record)


def test_coverage_insufficient_is_unknown_not_feasible(default_inputs):
    # A grid that covers only a corner far from the path: the evaluator must
    # classify UNKNOWN, never FEASIBLE.
    small = CellGrid(
        origin_x=-12.0,
        origin_y=-25.0,
        step_m=0.2,
        nx=10,
        ny=10,
        statuses=(
            "KNOWN_CLEAR_AT_TESTED_QUERY",
        )
        * 100,
    )
    inputs = _synthetic_inputs(default_inputs, cells=small)
    candidate = _lal_candidate(3.52, Pose2D(START.x + 5.52, START.y - 3.52, 0.0))
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_UNKNOWN
    assert "footprint_outside_cell_coverage" in evaluation.unknown_reasons


def test_unknown_cells_are_not_clear(default_inputs):
    cells = CellGrid(
        origin_x=-12.0,
        origin_y=-25.0,
        step_m=0.2,
        nx=61,
        ny=76,
        statuses=("UNKNOWN",) * (61 * 76),
    )
    inputs = _synthetic_inputs(default_inputs, cells=cells)
    candidate = _lal_candidate(3.52, Pose2D(START.x + 5.52, START.y - 3.52, 0.0))
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_UNKNOWN
    assert any(
        reason.startswith("footprint_intersects_unknown_cell")
        for reason in evaluation.unknown_reasons
    )


# ---------------------------------------------------------------------------
# 17. min_known_clearance_m=null is preserved as null, and a real obstacle
#     below the required clearance is a hard failure.


def test_null_known_clearance_stays_null(recorded_inputs):
    result = run_search(recorded_inputs, LR_CONFIG)
    best = result.best
    assert best is not None
    assert best.min_known_clearance_m is None
    metadata = best.to_metadata()
    assert metadata["min_known_clearance_m"] is None
    # A null clearance is an absence of known obstacles, not a "passed"
    # clearance: the classification must rest on the cell audit, which the
    # feasible verdict above already required to be fully KNOWN_CLEAR.
    assert best.known_cell_pose_count == 0


def test_obstacle_below_required_clearance_is_hard_failure(default_inputs):
    from vln.carla.north_strip_w6_reassessment import Obstacle

    obstacle = Obstacle(
        object_id="test_obstacle",
        name="test_obstacle",
        x_span_m=(-6.5, -5.5),
        y_span_m=(-22.5, -21.5),
        z_span_m=(5.8, 7.0),
        status="KNOWN_OBSTACLE",
        source_path="test",
        source_pointer="test",
        ray_confirmed=True,
    )
    inputs = _synthetic_inputs(default_inputs, known=(obstacle,))
    candidate = _lal_candidate(3.52, Pose2D(START.x + 5.52, START.y - 3.52, 0.0))
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert any(
        failure.startswith("obstacle_clearance_below_required")
        for failure in evaluation.hard_failures
    )
    assert evaluation.min_known_clearance_m is not None
    assert evaluation.min_known_clearance_m < 0.2
