"""CAP-16-02-02-01: joint-connector Approach must own the endpoint gate.

CAP-16-02-01 run-03 executed the single open-loop coarse joint connector and
stopped 0.18 m past ``park_entry`` (longitudinal 0.143 m, lateral 0.11 m) at
~0.4 m/s, so the production 0.10 m / 1.5 deg gate refused to continue. The
already validated two-stage terminal fine stage (CAP-16-01-02A) was not
enabled on that run.

These tests pin the routing rule and replay the real run-03 coarse hand-off
through the production terminal controller against a kinematic bicycle model.
No CARLA, Kernel or model call is involved.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.approach_endpoint_execution import ApproachExecutionTarget
from vln.carla.joint_execution import load_joint_connector_plan
from vln.carla.parking_control import (
    PARKING_GOAL_SPEED_MPS,
    parking_track_command,
)
from vln.carla.route_control import cumulative_lengths, point_at_s
from vln.carla.terminal_approach import (
    TERMINAL_FINE_MAX_RANGE_M,
    TERMINAL_FINE_POSITION_TOLERANCE_M,
    joint_terminal_stage_required,
    validate_coarse_staging_handoff,
)

# The terminal controller harness is the same kinematic-bicycle simulation the
# CAP-16-01-02A tests use; pytest's prepend import mode exposes the sibling
# module by name.
from test_cap16_01_02a_terminal_approach import _simulate, _state

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN3 = REPO_ROOT / "docs/evidence/cap-16-02-01/carla/run-03-live-pipeline"
JOINT_PLAN = RUN3 / "approach/joint_execution_plan.json"
APPROACH_RESULT = RUN3 / "approach/result.json"

pytestmark = pytest.mark.skipif(
    not JOINT_PLAN.is_file() or not APPROACH_RESULT.is_file(),
    reason="real CAP-16-02-01 run-03 evidence is absent",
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


# 1. A joint connector executed against the production gate requires the
#    two-stage terminal stage; a looser gate may still choose single-stage.
def test_joint_terminal_stage_required_policy() -> None:
    assert joint_terminal_stage_required(joint_connector_present=True) is True
    assert joint_terminal_stage_required(joint_connector_present=False) is False
    assert (
        joint_terminal_stage_required(
            joint_connector_present=True, position_tolerance_m=0.25
        )
        is False
    )
    assert (
        joint_terminal_stage_required(
            joint_connector_present=True,
            position_tolerance_m=TERMINAL_FINE_POSITION_TOLERANCE_M,
        )
        is True
    )
    with pytest.raises(ValueError):
        joint_terminal_stage_required(
            joint_connector_present=True, position_tolerance_m=0.0
        )


# 2. Root cause: the coarse terminal law keeps the 0.4 m/s goal speed inside
#    the last metre, so it never targets a stop at the endpoint. The real
#    run-03 trace is still moving at the gate and ends past the endpoint.
def test_single_stage_coarse_law_does_not_decelerate_to_the_gate(
    joint_plan, trace
) -> None:
    points = joint_plan.path_xy
    cumulative = cumulative_lengths(points)
    total = float(cumulative[-1])
    state = min(trace, key=lambda item: abs(item["distance_to_target_m"] - 0.114))
    s = float(state["progress_m"])
    track_s = min(s, max(0.0, total - 0.5))
    px, py = point_at_s(points, cumulative, track_s)
    tx_point = point_at_s(points, cumulative, min(total, track_s + 0.10))
    tx, ty = tx_point[0] - px, tx_point[1] - py
    norm = math.hypot(tx, ty) or 1.0
    tx, ty = tx / norm, ty / norm
    signed = tx * (state["y"] - py) - ty * (state["x"] - px)
    _command, info = parking_track_command(
        x=state["x"],
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=state["speed"],
        points=points,
        cumulative=cumulative,
        s=track_s,
        distance_to_slot_m=state["distance_to_target_m"],
        signed_lateral_m=signed,
        speed_cap_mps=0.50,
        cross_gain=1.0,
        heading_gain=1.5,
    )
    # Inside the 1 m slowdown window the coarse law still targets the 0.4 m/s
    # goal speed, not zero, which is why the single stage overshoots.
    assert info.v_target == pytest.approx(PARKING_GOAL_SPEED_MPS, abs=1e-6)
    assert PARKING_GOAL_SPEED_MPS > 0.0
    assert state["speed"] > 0.30
    assert state["distance_to_target_m"] > TERMINAL_FINE_POSITION_TOLERANCE_M


# 3. The measured run-03 coarse hand-off (2.4 m before the endpoint) is inside
#    the terminal stage envelope, so the fix is applicable to this real run.
def test_run03_coarse_handoff_is_accepted_by_the_terminal_stage(
    joint_plan, trace
) -> None:
    state = _state(trace, 3.0)
    handoff = validate_coarse_staging_handoff(
        joint_plan,
        x=state["x"],
        y=state["y"],
        yaw_rad=math.radians(state["yaw"]),
        speed_mps=0.0,
    )
    assert handoff["ok"] is True, handoff["reasons"]
    assert handoff["remaining_to_endpoint_m"] <= TERMINAL_FINE_MAX_RANGE_M
    assert handoff["cross_track_m"] <= 0.30


# 4. From the real run-03 hand-off the validated terminal controller stops
#    inside the unchanged gate, where the single stage finished 0.18 m out.
def test_run03_handoff_converges_inside_the_gate(joint_plan, target, trace) -> None:
    state = _state(trace, 3.0)
    run = _simulate(
        joint_plan,
        target,
        (state["x"], state["y"], math.radians(state["yaw"])),
    )
    assert run["verdict"]["ok"] is True, run["verdict"]
    assert (
        run["errors"]["position_error_m"]
        <= TERMINAL_FINE_POSITION_TOLERANCE_M
    )
    assert abs(run["errors"]["heading_error_deg"]) <= 1.5
