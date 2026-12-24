"""CAP-16.03.06-01: experiment telemetry fail-closed guard tests.

All tests are offline. No CARLA server, Kernel session, permit, HMAC token,
socket or vehicle motion is created. The production Entry/Alignment loops are
driven with the existing A-02 fake CARLA surface, and only the explicitly
synthesized future-contract authorization object from the A-03B tests is used.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_telemetry
from vln.carla.parking_verdict import PARKING_FOOTPRINT

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A03B = _load_module(
    "cap16_0306_a03b_fixtures",
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap16_02_03_02a03b_steering_experiment_integration.py",
)
A02 = A03B.A02
A03A = A03B.A03A


# ---------------------------------------------------------------------------
# Health contract unit tests
# ---------------------------------------------------------------------------


def _experiment_tags(**overrides) -> dict:
    tags = {
        "mode": "steering_experiment",
        "experiment_id": "test-exp",
        "step_id": "s0",
        "step_index": 0,
        "schedule_digest": "a" * 64,
        "experiment_spec_digest": "b" * 64,
        "vehicle_configuration_hash": "hash-a",
        "session_id": "sess-1",
        "intent_id": "intent-1",
        "request_id": "req-1",
        "binding_digest": "c" * 64,
        "authority": "future",
        "tag_status": "COMPLETE",
    }
    tags.update(overrides)
    return tags


def _valid_record(*, experiment=None) -> dict:
    ego, snapshot = A02._response_fixture()
    payload = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        # Response frame 123 follows pre-tick frame 122 by exactly one tick.
        pre_state=A02._pre_state(frame=122, sim_time=6.10),
        command_submission_monotonic_ns=123456789,
        experiment=experiment if experiment is not None else _experiment_tags(),
        association_context={"context_revision": 4},
    )
    record = dict(payload)
    record["command"] = {
        "throttle": 0.4,
        "brake": 0.0,
        "steer": 0.4,
        "steer_source": "experiment_schedule",
        "experiment_step_id": "s0",
    }
    return record


def _evaluate(record, **kwargs):
    return steering_telemetry.evaluate_step_telemetry_health(
        record,
        experiment_required=kwargs.pop("experiment_required", True),
        expected_experiment_id=kwargs.pop("expected_experiment_id", "test-exp"),
        expected_request_id=kwargs.pop("expected_request_id", "req-1"),
        expected_session_id=kwargs.pop("expected_session_id", "sess-1"),
        expected_vehicle_configuration_hash=kwargs.pop(
            "expected_vehicle_configuration_hash", "hash-a"
        ),
        expected_step_id=kwargs.pop("expected_step_id", "s0"),
        **kwargs,
    )


def test_complete_associated_record_is_healthy():
    record = _valid_record()
    health = _evaluate(record)
    assert health.healthy is True
    assert health.status == steering_telemetry.HEALTHY
    assert health.reasons == ()
    assert health.frame == 123
    assert health.sim_time_s == pytest.approx(6.15)
    assert health.checks["association_valid"] is True
    assert health.checks["frame_step_ok"] is True


def test_health_is_healthy_across_two_consecutive_steps():
    first = _valid_record()
    first_health = _evaluate(first)
    assert first_health.healthy is True

    second = dict(first)
    second["response_state"] = dict(first["response_state"])
    second["response_state"]["frame"] = 124
    second["response_state"]["sim_time_s"] = 6.20
    second["command_context"] = dict(first["command_context"])
    second["command_context"]["pre_frame"] = 123
    second["command_context"]["pre_sim_time_s"] = 6.15
    second["command_interval"] = dict(first["command_interval"])
    second["command_interval"]["interval_start_frame"] = 123
    second["command_interval"]["interval_start_sim_time_s"] = 6.15
    second["command_interval"]["interval_end_frame"] = 124
    second["command_interval"]["interval_end_sim_time_s"] = 6.20
    second["command"] = dict(first["command"])
    second["command"]["experiment_step_id"] = "s1"
    second["experiment"] = _experiment_tags(step_id="s1", step_index=1)

    health = _evaluate(
        second,
        previous_frame=123,
        previous_sim_time_s=6.15,
        expected_step_id="s1",
    )
    assert health.healthy is True


@pytest.mark.parametrize(
    "mutate, expected_status, reason",
    [
        (
            lambda record: record["response_state"].update(
                {"status": steering_telemetry.STATUS_UNAVAILABLE}
            ),
            steering_telemetry.HEALTH_UNKNOWN,
            "telemetry_status_unavailable",
        ),
        (
            lambda record: record.pop("response_state"),
            steering_telemetry.HEALTH_RESPONSE_MISSING,
            "response_state_missing",
        ),
        (
            lambda record: record["response_state"].update({"frame": None}),
            steering_telemetry.HEALTH_FRAME_MISSING,
            "response_frame_missing",
        ),
        (
            lambda record: record["response_state"].update({"frame": 125}),
            steering_telemetry.HEALTH_FRAME_GAP,
            "response_frame_gap_from_context",
        ),
        (
            lambda record: record["response_state"].update({"frame": 122}),
            steering_telemetry.HEALTH_FRAME_NON_MONOTONIC,
            "response_frame_not_after_context",
        ),
        (
            lambda record: record["response_state"].update({"frame": 121}),
            steering_telemetry.HEALTH_FRAME_NON_MONOTONIC,
            "response_frame_not_after_context",
        ),
        (
            lambda record: record["response_state"].update({"sim_time_s": None}),
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_missing_or_non_finite",
        ),
        (
            lambda record: record["response_state"].update(
                {"sim_time_s": float("nan")}
            ),
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_missing_or_non_finite",
        ),
        (
            lambda record: record["response_state"].update(
                {"sim_time_s": float("inf")}
            ),
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_missing_or_non_finite",
        ),
        (
            lambda record: record["response_state"].update({"sim_time_s": 6.0}),
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_not_after_context",
        ),
        (
            lambda record: record["response_state"]["transform"].update(
                {"yaw_deg": None}
            ),
            steering_telemetry.HEALTH_INVALID,
            "ego_transform_missing_or_invalid",
        ),
        (
            lambda record: record["response_state"].update({"transform": None}),
            steering_telemetry.HEALTH_INVALID,
            "ego_transform_missing_or_invalid",
        ),
        (
            lambda record: record["response_state"]["velocity_world_mps"].update(
                {"x": None}
            ),
            steering_telemetry.HEALTH_INVALID,
            "ego_velocity_missing_or_invalid",
        ),
        (
            lambda record: record["response_state"].update(
                {"velocity_world_mps": None}
            ),
            steering_telemetry.HEALTH_INVALID,
            "ego_velocity_missing_or_invalid",
        ),
        (
            lambda record: record["experiment"].update({"request_id": "other"}),
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "experiment_request_id_mismatch",
        ),
        (
            lambda record: record.pop("experiment"),
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "experiment_tags_missing",
        ),
        (
            lambda record: record["command"].update(
                {"experiment_step_id": "s1"}
            ),
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "command_experiment_step_id_mismatch",
        ),
        (
            lambda record: record["command"].update(
                {"steer_source": "production_law"}
            ),
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "command_steer_source_not_experiment_schedule",
        ),
    ],
)
def test_unhealthy_record_never_passes(mutate, expected_status, reason):
    record = _valid_record()
    mutate(record)
    health = _evaluate(record)
    assert health.healthy is False
    assert health.status == expected_status
    assert reason in health.reasons


def test_duplicate_and_backwards_frames_against_previous_are_not_healthy():
    record = _valid_record()
    duplicate = _evaluate(record, previous_frame=123, previous_sim_time_s=6.15)
    assert duplicate.healthy is False
    assert duplicate.status == steering_telemetry.HEALTH_FRAME_NON_MONOTONIC
    assert "response_frame_not_increasing" in duplicate.reasons

    backwards = _evaluate(record, previous_frame=124, previous_sim_time_s=6.15)
    assert backwards.healthy is False
    assert "response_frame_not_increasing" in backwards.reasons

    gap = _evaluate(record, previous_frame=120, previous_sim_time_s=6.15)
    assert gap.healthy is False
    assert gap.status == steering_telemetry.HEALTH_FRAME_GAP
    assert "response_frame_gap_from_previous" in gap.reasons


def test_non_monotonic_previous_sim_time_is_not_healthy():
    record = _valid_record()
    health = _evaluate(record, previous_sim_time_s=6.15)
    assert health.healthy is False
    assert health.status == steering_telemetry.HEALTH_SIM_TIME_INVALID
    assert "sim_time_not_increasing" in health.reasons


def test_optional_missing_fields_do_not_fail_the_contract():
    record = _valid_record()
    for key in (
        "acceleration_world_mps2",
        "angular_velocity_world_deg_s",
        "angular_velocity_world_rad_s",
    ):
        record["response_state"].pop(key, None)
    record.pop("control_state_readback", None)
    record.pop("wheel_steer_raw", None)
    record["response_state"]["transform"].pop("pitch_deg", None)
    record["response_state"]["transform"].pop("roll_deg", None)
    record["command_context"].pop("route_s_m", None)
    record["command_context"].pop("cross_track_m", None)

    health = _evaluate(record)
    assert health.healthy is True
    assert health.status == steering_telemetry.HEALTHY


def test_association_is_not_evaluated_for_non_experiment_records():
    record = _valid_record()
    record.pop("experiment")
    health = _evaluate(record, experiment_required=False)
    assert health.healthy is True
    assert health.checks["association_valid"] is None


@pytest.mark.parametrize(
    "record",
    [
        None,
        {},
        "not-a-record",
        {"response_state": "not-a-mapping"},
        {"response_state": None},
    ],
)
def test_malformed_input_fails_closed_without_raising(record):
    health = _evaluate(record)
    assert health.healthy is False
    assert health.status in (
        steering_telemetry.HEALTH_UNKNOWN,
        steering_telemetry.HEALTH_RESPONSE_MISSING,
    )


def test_missing_optional_telemetry_is_unknown_not_healthy():
    record = _valid_record()
    record["response_state"]["status"] = "UNKNOWN"
    health = _evaluate(record)
    assert health.healthy is False
    assert health.status == steering_telemetry.HEALTH_UNKNOWN


# ---------------------------------------------------------------------------
# Angular velocity unit semantics
# ---------------------------------------------------------------------------


def test_raw_angular_velocity_is_deg_s_with_explicit_rad_s_derivation():
    ego, snapshot = A02._response_fixture()
    response = steering_telemetry.capture_response_state(
        A02._World(snapshot), ego
    )
    assert response["angular_velocity_world_deg_s"] == {
        "x": 0.1,
        "y": 0.2,
        "z": 0.3,
    }
    assert response["angular_velocity_unit"] == (
        steering_telemetry.ANGULAR_VELOCITY_RAW_UNIT
    )
    assert "deg/s" in response["angular_velocity_unit"]
    assert response["angular_velocity_world_rad_s"]["x"] == pytest.approx(
        math.radians(0.1), abs=1e-6
    )
    assert response["angular_velocity_rad_s_unit"] == (
        steering_telemetry.ANGULAR_VELOCITY_RAD_S_UNIT
    )
    assert "derived" in response["angular_velocity_rad_s_source"]


def test_resolver_converts_new_raw_deg_s_explicitly():
    ego, snapshot = A02._response_fixture()
    response = steering_telemetry.capture_response_state(
        A02._World(snapshot), ego
    )
    resolved = steering_telemetry.resolve_angular_velocity_rad_s(response)
    assert resolved["status"] == "OK"
    assert resolved["legacy_interpretation"] is False
    assert resolved["value"]["z"] == pytest.approx(math.radians(0.3), abs=1e-6)


def test_resolver_treats_legacy_rad_s_field_as_mislabeled_deg_s():
    legacy = {
        "angular_velocity_unit": steering_telemetry.LEGACY_ANGULAR_VELOCITY_UNIT,
        "angular_velocity_world_rad_s": {"x": 180.0, "y": 0.0, "z": -90.0},
    }
    resolved = steering_telemetry.resolve_angular_velocity_rad_s(legacy)
    assert resolved["status"] == "OK"
    assert resolved["legacy_interpretation"] is True
    assert "mislabeled" in resolved["source"]
    assert resolved["value"]["x"] == pytest.approx(math.pi)
    assert resolved["value"]["z"] == pytest.approx(-math.pi / 2.0)
    # The legacy raw value is never returned unchanged as rad/s.
    assert resolved["value"]["x"] != 180.0


def test_resolver_does_not_guess_an_unknown_unit():
    resolved = steering_telemetry.resolve_angular_velocity_rad_s(
        {
            "angular_velocity_unit": "UNKNOWN",
            "angular_velocity_world_rad_s": {"x": 1.0, "y": 2.0, "z": 3.0},
        }
    )
    assert resolved["status"] == steering_telemetry.STATUS_UNAVAILABLE
    assert resolved["value"] is None
    assert resolved["error"] == "angular_velocity_unit_unknown"


def test_resolver_fails_closed_without_raw_values():
    resolved = steering_telemetry.resolve_angular_velocity_rad_s(
        {"angular_velocity_unit": steering_telemetry.ANGULAR_VELOCITY_RAW_UNIT}
    )
    assert resolved["status"] == steering_telemetry.STATUS_UNAVAILABLE
    assert resolved["value"] is None


def test_yaw_wrap_handles_the_pm_180_boundary():
    assert A03A.analysis.wrap_deg(-179.0 - 179.0) == pytest.approx(2.0)
    assert A03A.analysis.wrap_deg(179.0 - (-179.0)) == pytest.approx(-2.0)


def test_yaw_rate_from_wrapped_yaw_and_invalid_delta_time():
    first = A03A._record(0, pre_yaw_deg=179.0, post_yaw_deg=-179.0)
    report = A03A.analysis.analyze_transactions(
        [A03A._transaction([first])]
    )
    sample = report["sample_records"][0]
    assert A03A._value(sample, "delta_yaw_deg") == pytest.approx(2.0)
    assert A03A._value(sample, "yaw_rate_rad_s") == pytest.approx(
        math.radians(2.0) / 0.05, rel=1e-6
    )

    invalid = A03A._record(0, dt=0.0)
    report = A03A.analysis.analyze_transactions(
        [A03A._transaction([invalid])]
    )
    sample = report["sample_records"][0]
    assert A03A._value(sample, "yaw_rate_rad_s") is None
    assert sample["values"]["yaw_rate_rad_s"]["status"] == "UNKNOWN"


def test_raw_deg_s_is_not_used_as_rad_s_in_analysis():
    # Analysis derives yaw rate from delta yaw / dt only; a raw angular
    # velocity value is never copied into the rad/s analysis field.
    record = A03A._record(0, pre_yaw_deg=0.0, post_yaw_deg=0.0)
    record["response_state"]["angular_velocity_world_deg_s"] = {
        "x": 0.0,
        "y": 0.0,
        "z": 90.0,
    }
    record["response_state"]["angular_velocity_unit"] = (
        steering_telemetry.ANGULAR_VELOCITY_RAW_UNIT
    )
    report = A03A.analysis.analyze_transactions(
        [A03A._transaction([record])]
    )
    sample = report["sample_records"][0]
    assert A03A._value(sample, "yaw_rate_rad_s") == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# Association fields
# ---------------------------------------------------------------------------


def test_association_records_live_actor_id_not_blueprint_id():
    record = _valid_record()
    association = record["association"]
    assert association["vehicle_actor_id"] == 7
    assert association["vehicle_actor_id_status"] == "AVAILABLE"
    assert association["vehicle_blueprint_id"] == "vehicle.dodge.charger"
    assert association["vehicle_blueprint_id"] != association["vehicle_actor_id"]
    assert association["vehicle_actor_id_source"].startswith("ego.id")
    assert association["vehicle_type_id"] == "vehicle.dodge.charger"
    assert association["vehicle_type_id_source"].startswith("ego.type_id")


def test_association_links_experiment_request_step_and_frames():
    record = _valid_record()
    association = record["association"]
    assert association["experiment_id"] == "test-exp"
    assert association["schedule_digest"] == "a" * 64
    assert association["request_id"] == "req-1"
    assert association["step_id"] == "s0"
    assert association["step_index"] == 0
    assert association["session_id"] == "sess-1"
    assert association["vehicle_configuration_hash"] == "hash-a"
    assert association["context_revision"] == 4
    assert association["context_revision_source"].startswith("driver trusted")
    assert association["frame_start"] == 122
    assert association["frame_end"] == 123
    assert association["sim_time_start"] == pytest.approx(6.10)
    assert association["sim_time_end"] == pytest.approx(6.15)
    assert association["command_submission_monotonic_ns"] == 123456789
    assert association["association_contract"]["transaction_context"]


def test_missing_actor_id_stays_missing_not_fabricated():
    ego, snapshot = A02._response_fixture()
    ego.id = None
    payload = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        pre_state=A02._pre_state(frame=122),
        experiment=_experiment_tags(),
    )
    assert payload["response_state"]["ego_actor_id"] is None
    assert payload["response_state"]["ego_actor_id_status"] == "MISSING"
    assert payload["association"]["vehicle_actor_id"] is None
    assert payload["association"]["vehicle_actor_id_status"] == "MISSING"


def test_context_revision_is_not_fabricated_when_unavailable():
    ego, snapshot = A02._response_fixture()
    payload = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        pre_state=A02._pre_state(frame=122),
        experiment=_experiment_tags(),
    )
    association = payload["association"]
    assert association["context_revision"] is None
    assert association["context_revision_source"] == "unavailable_to_driver_loop"


def test_control_state_readback_keeps_no_independent_frame():
    ego, snapshot = A02._response_fixture()
    payload = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        pre_state=A02._pre_state(frame=122),
        experiment=_experiment_tags(),
    )
    readback = payload["control_state_readback"]
    assert readback["frame"] is None
    assert readback["frame_status"] == "NOT_PROVIDED"
    assert "no independent frame" in readback["frame_source"]
    assert "no independent frame" in (
        payload["association"]["association_contract"][
            "control_state_readback_frame"
        ]
    )


def test_configuration_actor_id_is_outside_the_configuration_hash():
    baseline = A02._Ego()
    other = A02._Ego(ego_id=99)
    session = SimpleNamespace(world=A02._World(A02._Snapshot(1, 0.0)))
    first = steering_telemetry.capture_vehicle_configuration(
        session=session,
        ego=baseline,
        carla_module=A02._fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
    )
    second = steering_telemetry.capture_vehicle_configuration(
        session=session,
        ego=other,
        carla_module=A02._fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
    )
    assert first["vehicle_actor_id"] == 7
    assert second["vehicle_actor_id"] == 99
    assert first["vehicle_blueprint_id"] == second["vehicle_blueprint_id"]
    assert first["configuration_hash"] == second["configuration_hash"]


# ---------------------------------------------------------------------------
# Driver integration: offline fake CARLA, no Kernel host
# ---------------------------------------------------------------------------


class _BrakingTickEgo(A02._TickEgo):
    """Stops moving when the production safety-stop brake is applied."""

    def apply_control(self, control):
        super().apply_control(control)
        if float(getattr(control, "brake", 0.0)) >= 0.99:
            self.dx = 0.0
            self.dy = 0.0


def _entry_ego(braking: bool = False):
    ego_cls = _BrakingTickEgo if braking else A02._TickEgo
    return ego_cls(None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0)


def _alignment_ego(braking: bool = False):
    ego_cls = _BrakingTickEgo if braking else A02._TickEgo
    return ego_cls(None, x=-3.0, y=-17.0, yaw_deg=-90.0, dx=0.0, dy=-0.05)


def _run_entry(entry04, experiment, *, ego=None, association_context=None):
    from vln.parking.entry import EntryBudget

    route = A03B._test_entry_route()
    ego = ego or _entry_ego()
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    result = entry04._drive_entry_segment(
        session,
        ego,
        route,
        route.segments[0],
        start_s=0.0,
        budget=EntryBudget(),
        baseline_collisions=0,
        collision_events=[],
        experiment=experiment,
        association_context=association_context,
    )
    return result, ego


def _run_alignment(align03, experiment, *, ego=None):
    target = SimpleNamespace(
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            boundary_clearance_m=0.05,
            obstacle_clearance_m=0.20,
        ),
        footprint=PARKING_FOOTPRINT,
        bay_id="bay03",
    )
    plan = SimpleNamespace(
        phase="FORWARD_RETURN",
        round_index=1,
        max_sim_seconds=2.0,
        max_distance_m=2.0,
    )
    ego = ego or _alignment_ego()
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    align03.measure_alignment = lambda *args, **kwargs: A02._fake_measurement()
    align03.alignment_phase_command = lambda *args, **kwargs: A02._fake_command(
        False
    )
    result = align03._drive_alignment_phase(
        session,
        ego,
        target,
        plan,
        baseline_collisions=0,
        collision_events=[],
        experiment=experiment,
        association_context={"context_revision": 3},
    )
    return result, ego


@contextmanager
def _corrupt_telemetry(module, kind: str):
    original = module.steering_telemetry.safe_step_telemetry

    def wrapper(**kwargs):
        payload = original(**kwargs)
        if kind == "status_unknown":
            payload["response_state"]["status"] = (
                steering_telemetry.STATUS_UNAVAILABLE
            )
        elif kind == "response_missing":
            payload.pop("response_state", None)
        elif kind == "frame_gap":
            payload["response_state"]["frame"] += 1
        elif kind == "frame_non_monotonic":
            payload["response_state"]["frame"] = payload[
                "command_context"
            ]["pre_frame"]
        elif kind == "sim_time_invalid":
            payload["response_state"]["sim_time_s"] = float("nan")
        elif kind == "association_invalid":
            payload["experiment"]["request_id"] = "other-request"
        else:  # pragma: no cover - test programming error
            raise AssertionError(f"unknown corruption {kind!r}")
        return payload

    module.steering_telemetry.safe_step_telemetry = wrapper
    try:
        yield
    finally:
        module.steering_telemetry.safe_step_telemetry = original


def _command_records(result):
    return [record for record in result["records"] if "command" in record]


def _schedule_controls(ego):
    return [
        control
        for control in ego.controls
        if control.brake == 0.0 and control.throttle > 0.0
    ]


def _assert_aborted_before_next_command(result, ego, expected_status, reason, kind):
    assert result["stop_reason"] == "experiment_telemetry_unhealthy"
    assert result["safety_stop"] is True
    assert result["experiment_status"] == "ABORTED_TELEMETRY_UNHEALTHY"
    records = _command_records(result)
    assert len(records) == 1
    health = records[0]["telemetry_health"]
    assert health["healthy"] is False
    assert health["status"] == expected_status
    assert reason in health["reasons"]

    # Only the first schedule command was applied; the next schedule step
    # never reached the vehicle.
    controls = _schedule_controls(ego)
    assert len(controls) == 1
    assert controls[0].steer == 0.4
    assert all(control.steer != -0.4 for control in ego.controls)

    # The existing production safety stop applied the brake; no new controller
    # or Kernel bypass is involved.
    assert any(
        control.brake == 1.0 and control.throttle == 0.0
        for control in ego.controls
    )
    stop = result["experiment_stop"]
    assert stop["schedule_aborted"] is True
    assert stop["safety_stop_requested"] is True
    assert "no Kernel bypass" in stop["safety_stop_mechanism"]
    if kind == "response_missing":
        # The fake ego keeps moving because the fixture has no brake physics.
        assert stop["stop_status"] == "STOP_UNCONFIRMED"
        assert stop["stop_confirmed"] is False


@pytest.mark.parametrize(
    "kind, expected_status, reason",
    [
        (
            "status_unknown",
            steering_telemetry.HEALTH_UNKNOWN,
            "telemetry_status_unavailable",
        ),
        (
            "response_missing",
            steering_telemetry.HEALTH_RESPONSE_MISSING,
            "response_state_missing",
        ),
        ("frame_gap", steering_telemetry.HEALTH_FRAME_GAP, "response_frame_gap_from_context"),
        (
            "frame_non_monotonic",
            steering_telemetry.HEALTH_FRAME_NON_MONOTONIC,
            "response_frame_not_after_context",
        ),
        (
            "sim_time_invalid",
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_missing_or_non_finite",
        ),
        (
            "association_invalid",
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "experiment_request_id_mismatch",
        ),
    ],
)
def test_entry_driver_blocks_the_next_command(kind, expected_status, reason):
    with A02._load_script(
        f"cap16_0306_entry_{kind}", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: (
            A03B._FixedEntryCommand()
        )
        rt, _binding, _auth = A03B._future_runtime()
        with _corrupt_telemetry(entry04, kind):
            result, ego = _run_entry(
                entry04,
                rt,
                association_context={"context_revision": 2},
            )

    _assert_aborted_before_next_command(
        result, ego, expected_status, reason, kind
    )


@pytest.mark.parametrize(
    "kind, expected_status, reason",
    [
        (
            "status_unknown",
            steering_telemetry.HEALTH_UNKNOWN,
            "telemetry_status_unavailable",
        ),
        (
            "response_missing",
            steering_telemetry.HEALTH_RESPONSE_MISSING,
            "response_state_missing",
        ),
        ("frame_gap", steering_telemetry.HEALTH_FRAME_GAP, "response_frame_gap_from_context"),
        (
            "frame_non_monotonic",
            steering_telemetry.HEALTH_FRAME_NON_MONOTONIC,
            "response_frame_not_after_context",
        ),
        (
            "sim_time_invalid",
            steering_telemetry.HEALTH_SIM_TIME_INVALID,
            "sim_time_missing_or_non_finite",
        ),
        (
            "association_invalid",
            steering_telemetry.HEALTH_ASSOCIATION_INVALID,
            "experiment_request_id_mismatch",
        ),
    ],
)
def test_alignment_driver_blocks_the_next_command(kind, expected_status, reason):
    with A02._load_script(
        f"cap16_0306_align_{kind}",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding, _auth = A03B._future_runtime()
        with _corrupt_telemetry(align03, kind):
            result, ego = _run_alignment(align03, rt)

    _assert_aborted_before_next_command(
        result, ego, expected_status, reason, kind
    )


def test_entry_guard_continues_on_healthy_telemetry():
    with A02._load_script(
        "cap16_0306_entry_healthy", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: (
            A03B._FixedEntryCommand()
        )
        rt, _binding, _auth = A03B._future_runtime()
        result, ego = _run_entry(entry04, rt)

    assert result["stop_reason"] == "experiment_complete"
    records = _command_records(result)
    assert len(records) > 1
    for record in records:
        assert record["telemetry_health"]["healthy"] is True
        assert record["telemetry_health"]["status"] == steering_telemetry.HEALTHY
        assert record["association"]["vehicle_actor_id"] == 7
    assert {control.steer for control in _schedule_controls(ego)} == {0.4, -0.4}
    assert all(
        control.throttle == 0.4 and control.brake == 0.0
        for control in _schedule_controls(ego)
    )


def test_alignment_guard_continues_on_healthy_telemetry():
    with A02._load_script(
        "cap16_0306_align_healthy",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding, _auth = A03B._future_runtime()
        result, ego = _run_alignment(align03, rt)

    assert result["stop_reason"] == "experiment_complete"
    records = _command_records(result)
    assert len(records) > 1
    for record in records:
        assert record["telemetry_health"]["healthy"] is True
        assert record["telemetry_health"]["status"] == steering_telemetry.HEALTHY
        assert record["association"]["vehicle_actor_id"] == 7
    assert {control.steer for control in _schedule_controls(ego)} == {0.4, -0.4}


def test_stop_confirmed_only_from_independent_reads_after_braking():
    with A02._load_script(
        "cap16_0306_entry_braking", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: (
            A03B._FixedEntryCommand()
        )
        rt, _binding, _auth = A03B._future_runtime()
        with _corrupt_telemetry(entry04, "status_unknown"):
            result, ego = _run_entry(entry04, rt, ego=_entry_ego(braking=True))

    stop = result["experiment_stop"]
    assert stop["schedule_aborted"] is True
    assert stop["stop_confirmed"] is True
    assert stop["stop_status"] == "STOP_CONFIRMED"
    assert "independent handler _state reads" in stop["stop_confirmation_source"]


def test_non_experiment_entry_loop_does_not_invoke_the_guard():
    with A02._load_script(
        "cap16_0306_entry_normal", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: (
            A03B._FixedEntryCommand()
        )
        result, ego = _run_entry(entry04, None)

    records = _command_records(result)
    assert records
    for record in records:
        assert "experiment" not in record
        assert "association" not in record
        assert "telemetry_health" not in record
    assert all(control.steer == 0.1 for control in _schedule_controls(ego))


def test_non_experiment_alignment_loop_does_not_invoke_the_guard():
    with A02._load_script(
        "cap16_0306_align_normal",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        result, ego = _run_alignment(align03, None)

    records = _command_records(result)
    assert records
    for record in records:
        assert "experiment" not in record
        assert "association" not in record
        assert "telemetry_health" not in record
    assert all(control.steer == 0.1 for control in _schedule_controls(ego))


def test_entry_terminal_still_refuses_experiment_mode():
    with A02._load_script(
        "cap16_0306_entry_terminal", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        result = entry04._run_terminal_phase_via_kernel(
            session=None,
            ego=None,
            route=None,
            plan=None,
            config=None,
            budget=None,
            host_client=None,
            bridge=None,
            round_index=1,
            baseline_collisions=0,
            collision_events=[],
            experiment=object(),
        )

    assert result["ok"] is False
    assert result["kernel"]["called"] is False
    assert result["kernel"]["reason"] == "experiment_terminal_phase_unsupported"