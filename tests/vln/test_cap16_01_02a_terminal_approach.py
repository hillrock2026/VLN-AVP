"""CAP-16-01-02A: closed-loop terminal fine approach (offline).

The fixtures are the real CAP-16-01-01 run-04 joint connector and its real
control trace. The controller is exercised against a kinematic bicycle model
with a first-order steering lag, not against CARLA; the real CARLA acceptance
is a separate authorized run.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla import PARKING_FOOTPRINT
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    terminal_pose_errors,
)
from vln.carla.joint_execution import (
    fixed_route_handler_kwargs,
    fixed_route_permit_fields,
    fixed_route_stop_from_plan,
    load_joint_connector_plan,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    WHEELBASE,
    cumulative_lengths,
    project_to_path,
)
from vln.carla.terminal_approach import (
    TERMINAL_FINE_MAX_RANGE_M,
    TERMINAL_FINE_POSITION_TOLERANCE_M,
    FeedbackFreshness,
    TerminalFineCode,
    TerminalFineError,
    TerminalFineMonitor,
    classify_terminal_safety,
    plan_terminal_fine_approach,
    terminal_fine_command,
    terminal_fine_verdict,
    terminal_kernel_failure_code,
    validate_coarse_staging_handoff,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = REPO_ROOT / "docs/evidence/cap-16-01-01/carla/run-04-live-pipeline"
JOINT_PLAN = EVIDENCE / "approach/joint_execution_plan.json"
APPROACH_RESULT = EVIDENCE / "approach/result.json"

pytestmark = pytest.mark.skipif(
    not JOINT_PLAN.is_file() or not APPROACH_RESULT.is_file(),
    reason="real CAP-16-01-01 run-04 evidence is absent",
)


@pytest.fixture(scope="module")
def joint_plan():
    return load_joint_connector_plan(JOINT_PLAN)


@pytest.fixture(scope="module")
def target(joint_plan):
    x, y, yaw = joint_plan.staging_pose
    return ApproachExecutionTarget(
        endpoint_id=f"joint_{joint_plan.candidate_id}",
        x=x,
        y=y,
        yaw_rad=yaw,
        source="joint_connector_plan",
    )


@pytest.fixture(scope="module")
def trace():
    payload = json.loads(APPROACH_RESULT.read_text(encoding="utf-8"))
    return payload["rounds"][0]["execution"]["records"]


def _state(trace, progress: float) -> dict:
    return min(trace, key=lambda item: abs(item["progress_m"] - progress))


def _simulate(
    joint_plan,
    target,
    start,
    *,
    dt: float = 0.05,
    steer_lag_s: float = 0.20,
    accel_mps2: float = 1.5,
    brake_mps2: float = 3.0,
    speed_cap_mps: float = 0.30,
) -> dict:
    """Kinematic bicycle + first-order steering lag closed-loop run."""

    terminal = plan_terminal_fine_approach(
        route_points=joint_plan.path_xy,
        target=target,
        start_pose=start,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
    )
    points = terminal.route_points
    cumulative = terminal.cumulative
    x, y, yaw = float(start[0]), float(start[1]), float(start[2])
    speed = 0.0
    steer = 0.0
    t = 0.0
    progress_s = 0.0
    monitor = TerminalFineMonitor(
        position_tolerance_m=terminal.position_tolerance_m,
        heading_tolerance_deg=terminal.heading_tolerance_deg,
        start_t=t,
    )
    code = None
    for step in range(3000):
        errors = terminal_pose_errors(x, y, yaw, target)
        code, _ = monitor.update(
            t=t, step=step, errors=errors, speed_mps=speed
        )
        if code is not None:
            break
        progress_s, _, _, _ = project_to_path(
            points, cumulative, x, y, progress_s
        )
        command, _ = terminal_fine_command(
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            points=points,
            cumulative=cumulative,
            s=progress_s,
            target_yaw_rad=target.yaw_rad,
            distance_to_target_m=errors["position_error_m"],
            speed_cap_mps=speed_cap_mps,
            position_tolerance_m=terminal.position_tolerance_m,
            heading_tolerance_deg=terminal.heading_tolerance_deg,
        )
        steer += (command.steer - steer) * min(1.0, dt / steer_lag_s)
        if command.brake > 0.0:
            speed = max(0.0, speed - brake_mps2 * command.brake * dt)
        else:
            speed = min(
                speed_cap_mps,
                speed + accel_mps2 * command.throttle * dt,
            )
        yaw += (
            speed
            / WHEELBASE
            * math.tan(steer * MAX_STEER_EFF)
            * dt
        )
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        t += dt
    # brake to a stop, then re-read the pose (the navigator does the same)
    for _ in range(120):
        if speed <= 0.0:
            break
        speed = max(0.0, speed - brake_mps2 * dt)
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        t += dt
    errors = terminal_pose_errors(x, y, yaw, target)
    verdict = terminal_fine_verdict(
        errors,
        position_tolerance_m=terminal.position_tolerance_m,
        heading_tolerance_deg=terminal.heading_tolerance_deg,
        speed_mps=speed,
        stopped=speed <= 0.05,
    )
    return {
        "terminal": terminal,
        "code": code,
        "errors": errors,
        "verdict": verdict,
        "speed": speed,
    }


# --------------------------------------------------------------------------- #
# Coarse hand-off and terminal planning
# --------------------------------------------------------------------------- #


def test_coarse_handoff_accepts_the_real_overshoot(joint_plan, trace):
    state = _state(trace, 3.1)
    handoff = validate_coarse_staging_handoff(
        joint_plan,
        x=state["x"],
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=0.0,
    )
    assert handoff["ok"] is True, handoff["reasons"]
    assert 0.60 <= handoff["remaining_to_endpoint_m"] <= 2.60
    assert handoff["cross_track_m"] <= 0.30


def test_coarse_handoff_refuses_a_pose_past_the_endpoint(joint_plan, trace):
    state = trace[-1]  # run-04's real terminal overshoot
    handoff = validate_coarse_staging_handoff(
        joint_plan,
        x=state["x"],
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=0.0,
    )
    assert handoff["ok"] is False
    # Run-04 ended 0.11 m west and 0.10 m past the endpoint; it is past the
    # recoverable terminal envelope even though its longitudinal component is
    # just inside the position gate.
    target_x, target_y, _ = joint_plan.staging_pose
    synthetic = validate_coarse_staging_handoff(
        joint_plan,
        x=target_x,
        y=target_y - 0.20,
        yaw_rad=-math.pi / 2,
        speed_mps=0.0,
    )
    assert synthetic["ok"] is False
    assert any(
        reason.startswith("coarse_past_endpoint")
        for reason in synthetic["reasons"]
    )


def test_coarse_handoff_refuses_motion_and_off_route(joint_plan, trace):
    state = _state(trace, 3.1)
    moving = validate_coarse_staging_handoff(
        joint_plan,
        x=state["x"],
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=0.4,
    )
    assert moving["ok"] is False
    assert any(item.startswith("coarse_not_stopped") for item in moving["reasons"])
    off_route = validate_coarse_staging_handoff(
        joint_plan,
        x=state["x"] - 0.6,
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=0.0,
    )
    assert off_route["ok"] is False


def test_coarse_prefix_stops_at_a_distinct_staging_pose(joint_plan, target):
    nodes, points, stop_pose = fixed_route_stop_from_plan(
        joint_plan,
        start_node_id="w7",
        goal_node_id="park_entry",
        stop_offset_m=2.4,
    )
    assert nodes == ["w7", "park_entry"]
    assert points[-1] == pytest.approx(list(stop_pose[:2]))
    assert math.hypot(
        stop_pose[0] - target.x, stop_pose[1] - target.y
    ) == pytest.approx(2.4, abs=0.05)
    # The coarse target stays a distinct object from the original endpoint.
    assert (stop_pose[0], stop_pose[1]) != (target.x, target.y)


def test_terminal_plan_is_bounded_audited_and_keeps_the_original_target(
    joint_plan, target, trace
):
    for progress in (2.9, 3.1, 3.3):
        state = _state(trace, progress)
        terminal = plan_terminal_fine_approach(
            route_points=joint_plan.path_xy,
            target=target,
            start_pose=(
                state["x"],
                state["y"],
                math.radians(state["yaw"]),
            ),
            footprint=PARKING_FOOTPRINT,
            obstacle_points=((100.0, 100.0),),
        )
        assert terminal.target is target
        assert terminal.target.to_metadata() == target.to_metadata()
        assert terminal.route_length_m <= TERMINAL_FINE_MAX_RANGE_M + 1e-9
        assert terminal.route_points[-1] == pytest.approx(
            (target.x, target.y)
        )
        assert terminal.audit["feasible"] is True
        final_tangent = math.atan2(
            terminal.route_points[-1][1] - terminal.route_points[-2][1],
            terminal.route_points[-1][0] - terminal.route_points[-2][0],
        )
        assert abs(
            math.degrees(math.atan2(
                math.sin(final_tangent - target.yaw_rad),
                math.cos(final_tangent - target.yaw_rad),
            ))
        ) <= 1e-6


def test_terminal_plan_refuses_a_pose_with_no_room(joint_plan, target, trace):
    state = _state(trace, 5.2)  # ~0.2 m before the endpoint, lateral error
    with pytest.raises(TerminalFineError) as error:
        plan_terminal_fine_approach(
            route_points=joint_plan.path_xy,
            target=target,
            start_pose=(
                state["x"],
                state["y"],
                math.radians(state["yaw"]),
            ),
            footprint=PARKING_FOOTPRINT,
            obstacle_points=((100.0, 100.0),),
        )
    assert error.value.terminal_code == TerminalFineCode.START_INFEASIBLE


def test_terminal_plan_without_obstacle_evidence_is_kinematic_only(
    joint_plan, target, trace
):
    state = _state(trace, 3.1)
    terminal = plan_terminal_fine_approach(
        route_points=joint_plan.path_xy,
        target=target,
        start_pose=(state["x"], state["y"], math.radians(state["yaw"])),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
    )
    assert terminal.audit["feasible"] is True
    assert terminal.audit["clearance"]["min_clearance_m"] is None


# --------------------------------------------------------------------------- #
# Closed-loop convergence and bounded failures
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "progress,lateral_m,heading_deg",
    [
        (3.1, 0.0, 0.0),
        (2.9, 0.0, 0.0),
        (3.3, 0.0, 0.0),
        (3.1, -0.04, 0.0),
        (3.1, 0.04, 0.0),
        (3.1, 0.0, 0.6),
        (3.1, 0.0, -0.6),
    ],
)
def test_terminal_controller_converges_from_real_states(
    joint_plan, target, trace, progress, lateral_m, heading_deg
):
    state = _state(trace, progress)
    yaw = math.radians(state["yaw"])
    start = (
        state["x"] - math.sin(yaw) * lateral_m,
        state["y"] + math.cos(yaw) * lateral_m,
        yaw + math.radians(heading_deg),
    )
    run = _simulate(joint_plan, target, start)
    assert run["code"] == TerminalFineCode.REACHED
    assert run["verdict"]["ok"] is True, run["verdict"]
    assert run["errors"]["position_error_m"] <= TERMINAL_FINE_POSITION_TOLERANCE_M
    assert abs(run["errors"]["heading_error_deg"]) <= 1.5


def test_terminal_controller_brakes_inside_the_gate_not_at_it(
    joint_plan, target, trace
):
    state = _state(trace, 3.1)
    run = _simulate(
        joint_plan,
        target,
        (state["x"], state["y"], math.radians(state["yaw"])),
    )
    # A stop exactly on the 0.10 m gate would be fragile; the controller stops
    # with real margin.
    assert run["errors"]["position_error_m"] <= 0.09


def test_overshoot_is_reported_without_forward_control(target):
    errors = {
        "position_error_m": 0.12,
        "heading_error_deg": 0.1,
        "longitudinal_m": 0.12,
    }
    monitor = TerminalFineMonitor(start_t=0.0)
    code, _ = monitor.update(t=1.0, step=20, errors=errors, speed_mps=0.1)
    assert code == TerminalFineCode.OVERSHOOT
    assert monitor.stop_reason == "terminal_overshoot"


def test_position_inside_gate_but_heading_outside_is_not_success(target):
    errors = {
        "position_error_m": 0.05,
        "heading_error_deg": 3.0,
        "longitudinal_m": -0.02,
    }
    monitor = TerminalFineMonitor(start_t=0.0)
    code, _ = monitor.update(t=1.0, step=20, errors=errors, speed_mps=0.0)
    assert code == TerminalFineCode.NOT_REACHED
    assert monitor.stop_reason == "terminal_heading_not_reached"


def test_heading_ok_but_distance_not_is_not_success():
    errors = {
        "position_error_m": 0.5,
        "heading_error_deg": 0.2,
        "longitudinal_m": -0.5,
    }
    monitor = TerminalFineMonitor(
        start_t=0.0, stall_seconds=1.0, no_progress_seconds=10.0
    )
    code = None
    for step in range(60):
        code, _ = monitor.update(
            t=step * 0.1, step=step, errors=errors, speed_mps=0.0
        )
        if code is not None:
            break
    assert code == TerminalFineCode.STALLED
    assert monitor.stop_reason == "terminal_stalled"


def test_timeout_and_non_convergence_are_bounded():
    errors = {
        "position_error_m": 1.0,
        "heading_error_deg": 0.0,
        "longitudinal_m": -1.0,
    }
    timeout = TerminalFineMonitor(start_t=0.0, max_sim_seconds=1.0)
    assert timeout.update(
        t=1.1, step=10, errors=errors, speed_mps=0.2
    )[0] == TerminalFineCode.TIMEOUT
    converging = TerminalFineMonitor(
        start_t=0.0, no_progress_seconds=1.0, stall_seconds=100.0
    )
    code = None
    for step in range(30):
        code, _ = converging.update(
            t=step * 0.1, step=step, errors=errors, speed_mps=0.2
        )
        if code is not None:
            break
    assert code == TerminalFineCode.NOT_CONVERGING


def test_feedback_freshness_detects_a_repeated_snapshot():
    freshness = FeedbackFreshness(max_stale_frames=3)
    assert freshness.check(t=0.0, snapshot_frame=10) is None
    assert freshness.check(t=0.05, snapshot_frame=10) is None
    assert freshness.check(t=0.10, snapshot_frame=10) is None
    assert (
        freshness.check(t=0.15, snapshot_frame=10)
        == TerminalFineCode.FEEDBACK_STALE
    )
    refreshed = FeedbackFreshness()
    assert refreshed.check(t=0.0, snapshot_frame=10) is None
    assert refreshed.check(t=0.05, snapshot_frame=11) is None
    assert refreshed.check(t=0.10, snapshot_frame=None) == (
        TerminalFineCode.FEEDBACK_STALE
    )


def test_terminal_safety_classification_fails_closed():
    assert (
        classify_terminal_safety(
            blocked=True,
            obstacle_hit=True,
            ground_bad=False,
            ground_unknown=False,
            collision_delta=0,
        )
        == TerminalFineCode.OBSTACLE
    )
    assert (
        classify_terminal_safety(
            blocked=True,
            obstacle_hit=False,
            ground_bad=True,
            ground_unknown=True,
            collision_delta=0,
        )
        == TerminalFineCode.ENVIRONMENT_UNKNOWN
    )
    assert (
        classify_terminal_safety(
            blocked=True,
            obstacle_hit=True,
            ground_bad=False,
            ground_unknown=False,
            collision_delta=1,
        )
        == TerminalFineCode.COLLISION
    )
    assert (
        classify_terminal_safety(
            blocked=False,
            obstacle_hit=False,
            ground_bad=False,
            ground_unknown=False,
            collision_delta=0,
        )
        is None
    )


def test_kernel_failure_mapping():
    assert terminal_kernel_failure_code("kernel_validation_failed") == (
        TerminalFineCode.KERNEL_REJECTED
    )
    assert terminal_kernel_failure_code("kernel_transport_failed") == (
        TerminalFineCode.KERNEL_FAILED
    )
    assert terminal_kernel_failure_code("obstacle") is None


def test_final_verdict_requires_all_production_conditions():
    ok_errors = {
        "position_error_m": 0.05,
        "heading_error_deg": 0.5,
    }
    assert terminal_fine_verdict(
        ok_errors,
        position_tolerance_m=0.10,
        heading_tolerance_deg=1.5,
        speed_mps=0.0,
        stopped=True,
    )["ok"] is True
    assert terminal_fine_verdict(
        {**ok_errors, "position_error_m": 0.11},
        position_tolerance_m=0.10,
        heading_tolerance_deg=1.5,
        speed_mps=0.0,
        stopped=True,
    )["ok"] is False
    assert terminal_fine_verdict(
        {**ok_errors, "heading_error_deg": 1.6},
        position_tolerance_m=0.10,
        heading_tolerance_deg=1.5,
        speed_mps=0.0,
        stopped=True,
    )["ok"] is False
    assert terminal_fine_verdict(
        ok_errors,
        position_tolerance_m=0.10,
        heading_tolerance_deg=1.5,
        speed_mps=0.2,
        stopped=False,
    )["ok"] is False


def test_command_brakes_and_straightens_inside_the_gate(joint_plan, target, trace):
    state = _state(trace, 3.1)
    terminal = plan_terminal_fine_approach(
        route_points=joint_plan.path_xy,
        target=target,
        start_pose=(state["x"], state["y"], math.radians(state["yaw"])),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
    )
    command, info = terminal_fine_command(
        x=target.x,
        y=target.y,
        yaw_rad=target.yaw_rad,
        speed_mps=0.10,
        points=terminal.route_points,
        cumulative=terminal.cumulative,
        s=terminal.cumulative[-1],
        target_yaw_rad=target.yaw_rad,
        distance_to_target_m=0.05,
        speed_cap_mps=terminal.speed_cap_mps,
        position_tolerance_m=terminal.position_tolerance_m,
        heading_tolerance_deg=terminal.heading_tolerance_deg,
    )
    assert command.brake == 1.0
    assert command.throttle == 0.0
    assert command.steer == 0.0
    assert info["full_brake"] is True


# --------------------------------------------------------------------------- #
# Production permit round-trip
# --------------------------------------------------------------------------- #


def test_two_stage_permit_roundtrip_preserves_the_terminal_contract():
    nodes = ["w7", "park_entry"]
    points = [[-4.0, -15.0], [-4.0, -16.0], [-4.0, -17.11]]
    fields = fixed_route_permit_fields(
        fixed_route=(nodes, points),
        fixed_target_pose=(-4.0, -17.11, -math.pi / 2),
        skip_terminal_suffix=True,
        terminal_fine=True,
    )
    assert fields["terminal_fine"] is True
    assert fields["skip_terminal_suffix"] is True
    restored = fixed_route_handler_kwargs(fields)
    assert restored["terminal_fine"] is True
    assert restored["skip_terminal_suffix"] is True
    assert restored["fixed_route"] == (nodes, points)
    assert restored["fixed_target_pose"] == pytest.approx(
        [-4.0, -17.11, -math.pi / 2]
    )


def test_terminal_permit_does_not_default_to_fine_control():
    fields = fixed_route_permit_fields(
        fixed_route=(["w7", "park_entry"], [[0.0, 0.0], [0.0, -1.0]]),
        fixed_target_pose=(0.0, -1.0, 0.0),
        skip_terminal_suffix=True,
    )
    assert fields["terminal_fine"] is False
    assert fixed_route_handler_kwargs(fields)["terminal_fine"] is False