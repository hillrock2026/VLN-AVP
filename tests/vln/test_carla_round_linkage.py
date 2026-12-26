"""Offline tests for the execution gate, round linkage and cleanup helper.

The decision-chain tests use a fake model and are labelled as stubs. They show
that an invalid identity/evidence/parse/request result yields no intent and
cannot pass the gate; they are not real model evidence. The round-linkage and
cleanup tests exercise the same helpers the real script calls, with fake
CARLA objects; they are not real CARLA evidence.
"""

from __future__ import annotations

import pytest

from vln.carla import (
    INTENT_REJECTED,
    MODEL_OUTPUT_INVALID,
    MODEL_REQUEST_FAILED,
    SUCCESS,
    CameraFrame,
    CarlaVisualObservation,
    RouteArbitrationStatus,
    TaskStatus,
    build_round_linkage,
    cleanup_session,
    generate_and_decide,
    may_drive,
    resolve_task_status,
    settings_snapshot,
    states_match,
)
from vln.nav import VehiclePose


# ----------------------------------------------------------------------
# Decision-chain gates (fake model)
# ----------------------------------------------------------------------


VALID_BLOCK = """Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: The B1 sign is visible on the right pillar.
"""


class FakeModel:
    """Offline stub: returns ``output`` or raises it. Never a real request."""

    def __init__(self, output: object) -> None:
        self.output = output
        self.calls: list[tuple[object, str]] = []

    def generate(self, observation: object, instruction: str) -> str:
        self.calls.append((observation, instruction))
        if isinstance(self.output, Exception):
            raise self.output
        return self.output  # type: ignore[return-value]


def _observation(tmp_path) -> CarlaVisualObservation:
    frame = CameraFrame(
        frame_id=7,
        timestamp=1.5,
        width=1,
        height=1,
        rgb=b"\x00\x00\x00",
        sim_frame=8,
    )
    pose = VehiclePose(x=1.0, y=2.0, heading=0.0)
    return CarlaVisualObservation(
        frame=frame,
        image_path=str(tmp_path / "frame.png"),
        image_sha256="a" * 64,
        image_size_bytes=10,
        pose=pose,
        instruction="go",
        prompt="go now",
    )


def _decide(tmp_path, output: object):
    return generate_and_decide(
        FakeModel(output),
        _observation(tmp_path),
        expected_identity="B1",
        intent_id="offline-stub-round",
    )


def test_valid_fake_output_reaches_a_valid_intent(tmp_path) -> None:
    outcome = _decide(tmp_path, VALID_BLOCK)
    assert outcome.status == SUCCESS
    assert outcome.intent is not None
    assert outcome.intent.action == "parking.move"
    assert may_drive(
        decision_status=outcome.status,
        arbitration_status=RouteArbitrationStatus.SELECTED,
    )


@pytest.mark.parametrize(
    "output, expected_status",
    [
        (
            VALID_BLOCK.replace("Identified as: B1", "Identified as: B2"),
            INTENT_REJECTED,
        ),
        (
            VALID_BLOCK.replace(
                "Evidence: The B1 sign is visible on the right pillar.",
                "Evidence: 无法确定",
            ),
            INTENT_REJECTED,
        ),
        (VALID_BLOCK + "\n" + VALID_BLOCK, MODEL_OUTPUT_INVALID),
        (RuntimeError("transport down"), MODEL_REQUEST_FAILED),
    ],
)
def test_invalid_model_results_never_produce_an_intent(
    tmp_path, output: object, expected_status: str
) -> None:
    outcome = _decide(tmp_path, output)
    assert outcome.status == expected_status
    assert outcome.intent is None
    assert not may_drive(
        decision_status=outcome.status,
        arbitration_status=RouteArbitrationStatus.SELECTED,
    )


def test_gate_requires_both_a_valid_decision_and_a_selected_route() -> None:
    assert not may_drive(
        decision_status=SUCCESS,
        arbitration_status=RouteArbitrationStatus.NO_COMPATIBLE_ROUTE,
    )
    assert not may_drive(
        decision_status=SUCCESS,
        arbitration_status=RouteArbitrationStatus.AMBIGUOUS,
    )
    assert not may_drive(
        decision_status=MODEL_OUTPUT_INVALID,
        arbitration_status=RouteArbitrationStatus.SELECTED,
    )


# ----------------------------------------------------------------------
# Round linkage
# ----------------------------------------------------------------------


def test_states_match_within_tolerance_and_reject_missing_fields() -> None:
    previous = {"x": 1.0, "y": 2.0, "z": 3.0}
    assert states_match(previous, {"x": 1.05, "y": 2.0, "z": 3.05})
    assert not states_match(previous, {"x": 1.2, "y": 2.0, "z": 3.0})
    assert not states_match(previous, None)
    assert not states_match(None, previous)
    assert not states_match(previous, {"x": 1.0, "y": 2.0})


def test_round_two_links_the_post_execution_state_and_a_new_image() -> None:
    post_state = {"x": 1.0, "y": 2.0, "z": 5.8, "speed": 0.0}
    current_state = {"x": 1.03, "y": 2.0, "z": 5.8, "speed": 0.0}
    linkage = build_round_linkage(
        round_index=2,
        previous_post_state=post_state,
        previous_frame_sha256="a" * 64,
        current_state=current_state,
        current_frame_sha256="b" * 64,
        expected_node_id="w4",
    )
    assert linkage["previous_round"] == 1
    assert linkage["frame_changed"] is True
    assert linkage["pre_state_matches_previous_post_state"] is True
    assert linkage["expected_node_id"] == "w4"


def test_round_one_has_no_previous_state_and_identical_frames_are_flagged() -> None:
    state = {"x": 0.0, "y": 0.0, "z": 5.8}
    first = build_round_linkage(
        round_index=1,
        previous_post_state=None,
        previous_frame_sha256=None,
        current_state=state,
        current_frame_sha256="a" * 64,
        expected_node_id=None,
    )
    assert first["previous_round"] is None
    assert first["frame_changed"] is False
    assert first["pre_state_matches_previous_post_state"] is None

    repeat = build_round_linkage(
        round_index=2,
        previous_post_state=state,
        previous_frame_sha256="a" * 64,
        current_state=state,
        current_frame_sha256="a" * 64,
        expected_node_id="w4",
    )
    assert repeat["frame_changed"] is False


def test_round_two_state_that_does_not_match_the_previous_post_state_is_flagged() -> None:
    linkage = build_round_linkage(
        round_index=2,
        previous_post_state={"x": 1.0, "y": 2.0, "z": 5.8},
        previous_frame_sha256="a" * 64,
        current_state={"x": 9.0, "y": 2.0, "z": 5.8},
        current_frame_sha256="b" * 64,
        expected_node_id="w4",
    )
    assert linkage["pre_state_matches_previous_post_state"] is False


def test_round_three_links_to_round_two_and_requires_a_new_image() -> None:
    post_state = {"x": -4.125, "y": -13.6, "z": 5.786, "speed": 0.0}
    current_state = {"x": -4.125, "y": -13.6, "z": 5.786, "speed": 0.0}
    linkage = build_round_linkage(
        round_index=3,
        previous_post_state=post_state,
        previous_frame_sha256="b" * 64,
        current_state=current_state,
        current_frame_sha256="c" * 64,
        expected_node_id="w8",
    )
    assert linkage["previous_round"] == 2
    assert linkage["frame_changed"] is True
    assert linkage["pre_state_matches_previous_post_state"] is True
    assert linkage["expected_node_id"] == "w8"


# ----------------------------------------------------------------------
# Final task status
# ----------------------------------------------------------------------


def test_goal_reached_has_priority_over_every_other_terminal_flag() -> None:
    assert (
        resolve_task_status(
            goal_reached=True,
            decision_rejected=True,
            safety_stopped=True,
            timed_out=True,
            max_rounds=True,
            execution_error=True,
        )
        == TaskStatus.GOAL_REACHED
    )


def test_non_goal_terminal_statuses_have_a_fixed_priority() -> None:
    assert (
        resolve_task_status(
            goal_reached=False,
            execution_error=True,
            decision_rejected=True,
            safety_stopped=True,
            timed_out=True,
            max_rounds=True,
        )
        == TaskStatus.EXECUTION_ERROR
    )
    assert (
        resolve_task_status(
            goal_reached=False,
            decision_rejected=True,
            safety_stopped=True,
            timed_out=True,
            max_rounds=True,
        )
        == TaskStatus.DECISION_REJECTED
    )
    assert (
        resolve_task_status(
            goal_reached=False,
            safety_stopped=True,
            timed_out=True,
            max_rounds=True,
        )
        == TaskStatus.SAFETY_STOPPED
    )
    assert (
        resolve_task_status(goal_reached=False, timed_out=True, max_rounds=True)
        == TaskStatus.TIMEOUT
    )
    assert (
        resolve_task_status(goal_reached=False, max_rounds=True)
        == TaskStatus.MAX_ROUNDS
    )
    assert resolve_task_status(goal_reached=False) == TaskStatus.RUNNING


def test_not_reaching_the_goal_is_never_reported_as_goal_reached() -> None:
    assert (
        resolve_task_status(goal_reached=False, max_rounds=True)
        != TaskStatus.GOAL_REACHED
    )
    assert (
        resolve_task_status(goal_reached=False, decision_rejected=True)
        != TaskStatus.GOAL_REACHED
    )


# ----------------------------------------------------------------------
# Cleanup on success and on a destroy exception
# ----------------------------------------------------------------------


class FakeSettings:
    def __init__(self, **values) -> None:
        self.synchronous_mode = values.get("synchronous_mode", False)
        self.no_rendering_mode = values.get("no_rendering_mode", False)
        self.fixed_delta_seconds = values.get("fixed_delta_seconds", None)
        self.substepping = values.get("substepping", False)
        self.max_substeps = values.get("max_substeps", 10)
        self.max_substep_delta_time = values.get("max_substep_delta_time", 0.01)


class FakeActor:
    _next_id = 1000

    def __init__(self, role: str, *, fail_destroy: bool = False) -> None:
        self.id = FakeActor._next_id
        FakeActor._next_id += 1
        self.role = role
        self.attributes = {"role_name": role}
        self.is_alive = True
        self.fail_destroy = fail_destroy

    def destroy(self) -> None:
        if self.fail_destroy:
            raise RuntimeError("destroy failed")
        self.is_alive = False


class FakeWorld:
    def __init__(self, actors: list[FakeActor], settings: FakeSettings) -> None:
        self.actors = actors
        self.settings = settings
        self.ticks = 0

    def get_actors(self):
        return [actor for actor in self.actors if actor.is_alive]

    def get_settings(self):
        return self.settings

    def apply_settings(self, settings) -> None:
        self.settings = settings

    def tick(self) -> None:
        self.ticks += 1


def _snapshot(world: FakeWorld) -> dict:
    return settings_snapshot(world.get_settings())


def test_cleanup_helper_destroys_only_run_actors_and_restores_settings() -> None:
    settings = FakeSettings(
        synchronous_mode=False, fixed_delta_seconds=None, max_substeps=10
    )
    ego = FakeActor("vln_ego_01d")
    camera = FakeActor("vln_cam_01d")
    foreign = FakeActor("parked_car")
    world = FakeWorld([ego, camera, foreign], settings)
    snapshot = _snapshot(world)

    applied = FakeSettings(
        synchronous_mode=True, fixed_delta_seconds=0.05, max_substeps=10
    )
    world.apply_settings(applied)

    result = cleanup_session(world, [ego, camera], snapshot)
    assert result["destroy_errors"] == []
    assert result["leftover_vln_actors"] == 0
    assert result["settings_restored"] is True
    assert world.settings.synchronous_mode is False
    assert foreign.is_alive is True


def test_cleanup_helper_continues_after_one_destroy_exception_and_restores_settings() -> None:
    settings = FakeSettings(fixed_delta_seconds=0.1, synchronous_mode=True)
    stuck = FakeActor("vln_ego_01d", fail_destroy=True)
    leftover = FakeActor("vln_cam_01d")
    world = FakeWorld([stuck, leftover], settings)
    snapshot = _snapshot(world)

    changed = FakeSettings(fixed_delta_seconds=0.05, synchronous_mode=False)
    world.apply_settings(changed)

    result = cleanup_session(world, [stuck], snapshot)
    # The first destroy fails, then the leftover sweep retries it and fails
    # again; both failures are recorded, and cleanup still continues.
    assert len(result["destroy_errors"]) == 2
    assert all(
        isinstance(error, dict)
        and error.get("operation") == "destroy"
        and "destroy failed" in error.get("message", "")
        for error in result["destroy_errors"]
    )
    assert result["leftover_vln_actors"] == 1
    # The second vln_ actor was still swept even though the first destroy failed.
    assert leftover.is_alive is False
    assert result["settings_restored"] is True
    assert world.settings.fixed_delta_seconds == 0.1
