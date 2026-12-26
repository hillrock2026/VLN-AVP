"""CAP-16-02-03-02A-03B: offline production-integration tests.

All tests are offline. No CARLA server, Kernel session, permit, HMAC token,
socket or vehicle motion is created. The production handler loops are exercised
with the same fake CARLA surface used by the A-02 tests; a schedule is consumed
only through an explicitly synthesized "future contract" authorization object
that the current production chain cannot produce.

The current ``parking.move`` contract is BLOCKED for experiment authorization;
these tests prove that the Local binding alone never becomes authorized.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

from vln.carla import steering_experiment as experiment
from vln.carla import steering_experiment_runtime as runtime
from vln.carla import steering_response_analysis as analysis
from vln.carla import steering_telemetry

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"


# ---------------------------------------------------------------------------
# Reuse the A-02 / A-03A test fixtures (loading them executes no test)
# ---------------------------------------------------------------------------


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_test_module(
    "cap16a02_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)
A03A = _load_test_module(
    "cap16a03a_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a03a_steering_response.py",
)


# ---------------------------------------------------------------------------
# Experiment helpers
# ---------------------------------------------------------------------------


def _stop_conditions() -> dict[str, bool]:
    return {
        "collision": True,
        "boundary_clearance": True,
        "obstacle_clearance": True,
        "safety_stop": True,
        "operator_abort": True,
        "time_limit": True,
        "distance_limit": True,
    }


def _two_step_spec(
    *, first_steer: float = 0.4, second_steer: float = -0.4
) -> experiment.SteeringExperimentSpec:
    steps = (
        experiment.ExperimentStep("s0", first_steer, 0.15, 0.5, 0.1),
        experiment.ExperimentStep("s1", second_steer, 0.15, 0.5, 0.1),
    )
    spec = experiment.SteeringExperimentSpec(
        spec_id="test-exp",
        description="offline integration schedule",
        steps=steps,
        dt_s=0.05,
        stop_conditions=_stop_conditions(),
        provenance={"source": "test"},
    )
    spec.validate()
    return spec


_TEST_CONFIG = {"map_name": "Carla/Maps/Test", "note": "offline-config"}
_TEST_TARGET = {"x": -4.0, "y": -20.0, "heading": 0.0}


def _binding(
    spec,
    *,
    session_id="sess-1",
    intent_id="intent-1",
    request_id="req-1",
    target=None,
    config=None,
    authority=runtime.CURRENT_AUTHORITY,
):
    config = config or _TEST_CONFIG
    return runtime.build_binding(
        spec,
        experiment_id=spec.spec_id,
        vehicle_configuration=config,
        vehicle_configuration_hash=runtime.configuration_digest(config),
        session_id=session_id,
        intent_id=intent_id,
        request_id=request_id,
        target=target or _TEST_TARGET,
        authority=authority,
    )


def _verify(
    spec,
    binding,
    *,
    session_id="sess-1",
    intent_id="intent-1",
    request_id="req-1",
    target=None,
    config=None,
    authority=runtime.REQUIRED_AUTHORITY,
    digest=True,
    signature=True,
):
    return runtime.verify_experiment_authorization(
        binding,
        spec,
        vehicle_configuration=config or _TEST_CONFIG,
        session_id=session_id,
        intent_id=intent_id,
        request_id=request_id,
        target=target or _TEST_TARGET,
        authorization_authority=authority,
        authorized_binding_digest=(
            binding.compute_digest() if digest else None
        ),
        authorization_signature_verified=signature,
    )


def _future_runtime(spec=None, **kwargs):
    spec = spec or _two_step_spec()
    binding = _binding(spec)
    authorization = _verify(spec, binding, **kwargs)
    assert authorization["authorized"] is True
    return runtime.build_runtime(spec, binding, authorization), binding, authorization


# ---------------------------------------------------------------------------
# Digests / binding
# ---------------------------------------------------------------------------


def test_spec_and_schedule_digests_are_deterministic_and_sensitive():
    spec = _two_step_spec()
    assert runtime.spec_digest(spec) == runtime.spec_digest(_two_step_spec())
    assert runtime.schedule_digest(spec) == runtime.schedule_digest(_two_step_spec())
    changed = _two_step_spec(first_steer=0.41)
    assert runtime.spec_digest(changed) != runtime.spec_digest(spec)
    assert runtime.schedule_digest(changed) != runtime.schedule_digest(spec)


def test_configuration_digest_matches_a02_recorder_hash():
    ego = A02._Ego()
    session = A02.SimpleNamespace(world=A02._World(A02._Snapshot(1, 0.0)))
    payload = steering_telemetry.capture_vehicle_configuration(
        session=session,
        ego=ego,
        carla_module=A02._fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
    )
    assert (
        runtime.configuration_digest(payload["configuration"])
        == payload["configuration_hash"]
    )


def test_binding_round_trips_and_rejects_tampering():
    spec = _two_step_spec()
    binding = _binding(spec)
    payload = binding.to_metadata()
    restored = runtime.ExperimentBinding.from_metadata(payload)
    assert restored.compute_digest() == binding.compute_digest()
    tampered = dict(payload)
    tampered["schedule_digest"] = "0" * 64
    with pytest.raises(runtime.ExperimentRuntimeError):
        runtime.ExperimentBinding.from_metadata(tampered)


# ---------------------------------------------------------------------------
# Authorization gate: BLOCKED on the current contract
# ---------------------------------------------------------------------------


def test_current_contract_blocks_even_a_consistent_local_binding():
    spec = _two_step_spec()
    binding = _binding(spec)
    result = _verify(
        spec,
        binding,
        authority=runtime.CURRENT_AUTHORITY,
        digest=False,
        signature=False,
    )
    assert result["authorized"] is False
    assert result["blocked_by"] == "KERNEL_EXPERIMENT_AUTHORIZATION_UNAVAILABLE"
    assert result["contract_status"] == runtime.CONTRACT_BLOCKED_KERNEL
    assert "KERNEL_EXPERIMENT_AUTHORIZATION_UNAVAILABLE" in result["reasons"]
    with pytest.raises(runtime.ExperimentRuntimeError):
        runtime.build_runtime(spec, binding, result)


def test_future_authority_requires_digest_and_signature():
    spec = _two_step_spec()
    binding = _binding(spec)
    no_digest = _verify(spec, binding, digest=False, signature=True)
    assert no_digest["authorized"] is False
    assert "AUTHORIZED_BINDING_DIGEST_MISSING_OR_MISMATCH" in no_digest["reasons"]

    no_signature = _verify(spec, binding, digest=True, signature=False)
    assert no_signature["authorized"] is False
    assert "AUTHORIZATION_SIGNATURE_UNVERIFIED" in no_signature["reasons"]

    authorized = _verify(spec, binding, digest=True, signature=True)
    assert authorized["authorized"] is True
    assert authorized["contract_status"] == runtime.CONTRACT_READY


@pytest.mark.parametrize(
    "kwargs, reason",
    [
        ({"session_id": "other"}, "SESSION_ID_MISMATCH"),
        ({"intent_id": "other"}, "INTENT_ID_MISMATCH"),
        ({"request_id": "other"}, "REQUEST_ID_MISMATCH"),
        ({"target": {"x": 0.0, "y": 0.0, "heading": 0.0}}, "TARGET_MISMATCH"),
    ],
)
def test_binding_identity_mismatch_fails_closed(kwargs, reason):
    spec = _two_step_spec()
    binding = _binding(spec)
    result = _verify(spec, binding, **kwargs)
    assert result["authorized"] is False
    assert reason in result["reasons"]


def test_spec_or_configuration_change_after_binding_fails_closed():
    spec = _two_step_spec()
    binding = _binding(spec)
    changed_spec = _two_step_spec(first_steer=0.44)
    result = _verify(changed_spec, binding)
    assert result["authorized"] is False
    assert "SPEC_DIGEST_MISMATCH" in result["reasons"]
    assert "SCHEDULE_DIGEST_MISMATCH" in result["reasons"]

    other_config = {"map_name": "Carla/Maps/Other"}
    result = _verify(spec, binding, config=other_config)
    assert result["authorized"] is False
    assert "CONFIGURATION_DIGEST_MISMATCH" in result["reasons"]
    assert "VEHICLE_CONFIGURATION_HASH_MISMATCH" in result["reasons"]


def test_missing_experiment_id_fails_closed():
    spec = _two_step_spec()
    binding = runtime.build_binding(
        spec,
        experiment_id=None,
        vehicle_configuration=_TEST_CONFIG,
        vehicle_configuration_hash=runtime.configuration_digest(_TEST_CONFIG),
        session_id="sess-1",
        intent_id="intent-1",
        request_id="req-1",
        target=_TEST_TARGET,
    )
    # build_binding falls back to spec_id; forcibly blank it to model a missing id.
    from dataclasses import replace

    blank = replace(binding, experiment_id="", binding_digest="")
    blank = replace(blank, binding_digest=blank.compute_digest())
    result = _verify(spec, blank)
    assert result["authorized"] is False
    assert "EXPERIMENT_ID_MISSING" in result["reasons"]


def test_spec_rejects_empty_and_duplicate_steps():
    from dataclasses import replace

    step = experiment.ExperimentStep("s0", 0.2, 0.15, 0.5, 0.1)
    with pytest.raises(experiment.ExperimentError):
        experiment.SteeringExperimentSpec(
            spec_id="x",
            description="x",
            steps=(),
            dt_s=0.05,
            stop_conditions=_stop_conditions(),
            provenance={},
        ).validate()
    with pytest.raises(experiment.ExperimentError):
        experiment.SteeringExperimentSpec(
            spec_id="x",
            description="x",
            steps=(step, replace(step, steer=-0.2)),
            dt_s=0.05,
            stop_conditions=_stop_conditions(),
            provenance={},
        ).validate()


def test_invalid_spec_fails_closed_without_raising():
    from dataclasses import replace

    spec = _two_step_spec()
    binding = _binding(spec)
    bad = replace(spec, steps=(spec.steps[0], spec.steps[0]))
    result = runtime.verify_experiment_authorization(
        binding,
        bad,
        vehicle_configuration=_TEST_CONFIG,
        session_id="sess-1",
        intent_id="intent-1",
        request_id="req-1",
        target=_TEST_TARGET,
        authorization_authority=runtime.REQUIRED_AUTHORITY,
        authorized_binding_digest=binding.compute_digest(),
        authorization_signature_verified=True,
    )
    assert result["authorized"] is False
    assert result["blocked_by"] == "INVALID_SPEC_OR_BINDING"


def test_production_permit_never_yields_an_experiment_runtime():
    permit = A02.SimpleNamespace(
        context={"kind": "segment", "steering_experiment": {"experiment_id": "x"}}
    )
    assert runtime.production_experiment_from_permit(permit) is None


def test_contract_assessment_reports_ready_with_evidence():
    assessment = runtime.assess_authorization_contract()
    assert assessment["status"] == runtime.CONTRACT_READY
    assert assessment["can_bind_experiment_to_authorization"] is True
    files = {item["file"] for item in assessment["evidence"]}
    assert "runtime_host/agent_intent_version.hpp" in files
    assert "src/vln/carla/authorization.py" in files
    assert "src/vln/carla/kernel_bridge.py" in files
    assert assessment["implemented_contract"]


# ---------------------------------------------------------------------------
# Runtime cursor
# ---------------------------------------------------------------------------


def test_runtime_advances_steps_and_enforces_limits():
    spec = _two_step_spec()
    rt, _binding_obj, _auth = _future_runtime(spec)
    d0 = rt.observe(0.0, 0.0)
    assert (d0.step_id, d0.steer_override, d0.done) == ("s0", 0.4, False)
    d1 = rt.observe(0.1, 0.11)
    assert (d1.step_id, d1.steer_override, d1.done) == ("s1", -0.4, False)
    done = rt.observe(0.25, 0.25)
    assert done.done is True
    assert done.done_reason == "experiment_complete"


def test_runtime_abort_and_fail_closed_preflight():
    spec = _two_step_spec()
    rt, _binding_obj, _auth = _future_runtime(spec)
    rt.request_abort()
    decision = rt.observe(0.0, 0.0)
    assert decision.done is True
    assert decision.done_reason == "experiment_operator_abort"

    blocked = runtime.verify_experiment_authorization(
        _binding(spec),
        spec,
        vehicle_configuration=_TEST_CONFIG,
        session_id="sess-1",
        intent_id="intent-1",
        request_id="req-1",
        target=_TEST_TARGET,
        authorization_authority=runtime.CURRENT_AUTHORITY,
    )
    with pytest.raises(runtime.ExperimentRuntimeError):
        runtime.build_runtime(spec, _binding(spec), blocked)


def test_self_asserted_authorization_is_not_executable():
    spec = _two_step_spec()
    binding = _binding(spec)
    forged = {
        "authorized": True,
        "verdict": "AUTHORIZED",
        "contract_status": runtime.CONTRACT_BLOCKED_KERNEL,
        "authority": runtime.CURRENT_AUTHORITY,
        "binding_digest": binding.compute_digest(),
    }
    rt = runtime.SteeringExperimentRuntime(
        spec=spec,
        binding=binding,
        authorization=forged,
        schedule=experiment.schedule_from_spec(spec),
    )
    assert rt.executable is False
    with pytest.raises(runtime.ExperimentRuntimeError):
        rt.preflight()


def test_runtime_telemetry_tags_are_complete():
    rt, binding, _auth = _future_runtime()
    decision = rt.observe(0.0, 0.0)
    tags = rt.telemetry_tags(decision)
    assert tags["tag_status"] == "COMPLETE"
    assert tags["experiment_id"] == "test-exp"
    assert tags["step_id"] == "s0"
    assert tags["schedule_digest"] == binding.schedule_digest
    assert tags["experiment_spec_digest"] == binding.spec_digest
    assert tags["session_id"] == "sess-1"
    config_tags = rt.configuration_tags()
    assert config_tags["tag_status"] == "COMPLETE"
    assert config_tags["configuration_digest"] == binding.configuration_digest


# ---------------------------------------------------------------------------
# Production handler integration (offline fake CARLA)
# ---------------------------------------------------------------------------


class _FixedEntryCommand:
    def __init__(self, steer=0.1, throttle=0.4, brake=0.0):
        from vln.carla.route_control import ControlCommand

        self.command = ControlCommand(throttle=throttle, brake=brake, steer=steer)

    def to_metadata(self) -> dict:
        return {
            "throttle": self.command.throttle,
            "brake": self.command.brake,
            "steer": self.command.steer,
        }


def _test_entry_route():
    """A two-segment route so segment 0 is never the final/bay-boundary leg."""
    from vln.carla.entry_route import build_segments
    from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
    from vln.carla.route_control import cumulative_lengths
    from vln.parking.entry import EntryRoute, EntryTolerances, entry_route_hash

    points = ((-4.0, -20.0), (-8.0, -20.0))
    cumulative = tuple(cumulative_lengths(points))
    target = (-8.0, -20.0)
    heading = math.pi
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=2.0,
        target_heading_rad=heading,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=target,
        target_heading_rad=heading,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-02-03-02a03b",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(points[0][0], points[0][1], segments[0].target_heading_rad),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=target,
        target_heading_rad=heading,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id="test-route",
        source="cap16-02-03-02a03b test route",
    )


def _run_entry(entry04, experiment_runtime=None, *, collision_events=None):
    from vln.parking.entry import EntryBudget

    route = _test_entry_route()
    ego = A02._TickEgo(None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    events = [] if collision_events is None else list(collision_events)
    result = entry04._drive_entry_segment(
        session,
        ego,
        route,
        route.segments[0],
        start_s=0.0,
        budget=EntryBudget(),
        baseline_collisions=0,
        collision_events=events,
        experiment=experiment_runtime,
    )
    return result, ego


def test_entry_handler_consumes_schedule_and_overrides_only_steer():
    with A02._load_script(
        "cap16_03b_entry", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_entry(entry04, rt)

    assert result["status"] == "completed"
    assert result["stop_reason"] == "experiment_complete"
    command_records = [
        record for record in result["records"] if "command" in record
    ]
    assert command_records
    steers = {record["command"]["steer"] for record in command_records}
    assert steers == {0.4, -0.4}
    for record in command_records:
        assert record["command"]["steer_source"] == "experiment_schedule"
        assert record["command"]["steer_law"] == 0.1
        assert record["command"]["throttle"] == 0.4
        assert record["command"]["brake"] == 0.0
        assert record["experiment"]["experiment_id"] == "test-exp"
        expected_step = "s0" if record["command"]["steer"] == 0.4 else "s1"
        assert record["experiment"]["step_id"] == expected_step
        assert record["control_state_readback"]["steer"] == record["command"]["steer"]
    # Every applied command control kept the production throttle/brake.
    command_controls = [
        control
        for control in ego.controls
        if control.brake == 0.0 and control.throttle > 0.0
    ]
    assert command_controls
    for control in command_controls:
        assert control.throttle == 0.4
        assert control.brake == 0.0
        assert control.steer in {0.4, -0.4}


def test_entry_handler_normal_mode_unchanged():
    with A02._load_script(
        "cap16_03b_entry_normal", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        result, ego = _run_entry(entry04, None)

    command_records = [
        record for record in result["records"] if "command" in record
    ]
    assert command_records
    for record in command_records:
        assert "experiment" not in record
        assert "steer_law" not in record["command"]
        assert record["command"]["steer"] == 0.1
    command_controls = [
        control
        for control in ego.controls
        if control.brake == 0.0 and control.throttle > 0.0
    ]
    assert command_controls
    assert all(control.steer == 0.1 for control in command_controls)


def test_entry_handler_fails_closed_when_experiment_not_authorized():
    spec = _two_step_spec()
    binding = _binding(spec)
    blocked = runtime.verify_experiment_authorization(
        binding,
        spec,
        vehicle_configuration=_TEST_CONFIG,
        session_id="sess-1",
        intent_id="intent-1",
        request_id="req-1",
        target=_TEST_TARGET,
        authorization_authority=runtime.CURRENT_AUTHORITY,
    )
    # Build a non-executable runtime object directly (no production path does).
    rt = runtime.SteeringExperimentRuntime(
        spec=spec,
        binding=binding,
        authorization=blocked,
        schedule=experiment.schedule_from_spec(spec),
    )
    with A02._load_script(
        "cap16_03b_entry_blocked", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        result, ego = _run_entry(entry04, rt)

    assert result["status"] == "failed"
    assert result["stop_reason"] == "experiment_authorization_blocked"
    assert result["records"] == []
    assert len(ego.controls) == 1
    assert ego.controls[0].brake == 1.0
    assert ego.controls[0].throttle == 0.0


def test_entry_safety_gate_precedes_schedule():
    with A02._load_script(
        "cap16_03b_entry_safety", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        entry04.nav01b.safety_check = lambda *args, **kwargs: (True, 0.1, 0.0)
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_entry(entry04, rt)

    assert result["stop_reason"] == "safety_obstacle"
    assert result["safety_stop"] is True
    assert result["records"] == []
    assert not [c for c in ego.controls if c.brake == 0.0 and c.throttle > 0.0]
    assert any(c.brake == 1.0 for c in ego.controls)


def test_entry_operator_abort_precedes_schedule():
    with A02._load_script(
        "cap16_03b_entry_abort", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        rt, _binding_obj, _auth = _future_runtime()
        rt.request_abort()
        result, ego = _run_entry(entry04, rt)

    assert result["stop_reason"] == "experiment_operator_abort"
    assert result["records"] == []
    assert not [c for c in ego.controls if c.brake == 0.0 and c.throttle > 0.0]
    assert any(c.brake == 1.0 for c in ego.controls)


def test_entry_collision_precedes_schedule():
    with A02._load_script(
        "cap16_03b_entry_collision", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_entry(
            entry04, rt, collision_events=[{"other_actor": 7}]
        )

    assert result["stop_reason"] == "collision"
    assert result["safety_stop"] is True
    assert result["records"] == []
    assert not [c for c in ego.controls if c.brake == 0.0 and c.throttle > 0.0]
    assert any(c.brake == 1.0 for c in ego.controls)


def test_entry_telemetry_failure_aborts_schedule_before_next_command():
    with A02._load_script(
        "cap16_03b_entry_telemetry_fail", SCRIPTS / "carla_cap07b04_entry.py"
    ) as entry04:
        entry04.entry_segment_command = lambda *args, **kwargs: _FixedEntryCommand()
        original = entry04.steering_telemetry.build_step_telemetry

        def exploding(**kwargs):
            raise RuntimeError("telemetry boom")

        entry04.steering_telemetry.build_step_telemetry = exploding
        try:
            rt, _binding_obj, _auth = _future_runtime()
            result, ego = _run_entry(entry04, rt)
        finally:
            entry04.steering_telemetry.build_step_telemetry = original

    assert result["status"] == "completed"
    assert result["stop_reason"] == "experiment_telemetry_unhealthy"
    assert result["safety_stop"] is True
    assert result["experiment_status"] == "ABORTED_TELEMETRY_UNHEALTHY"
    command_records = [r for r in result["records"] if "command" in r]
    assert len(command_records) == 1
    record = command_records[0]
    assert record["response_state"]["status"] == (
        steering_telemetry.STATUS_UNAVAILABLE
    )
    assert "telemetry boom" in " ".join(record["response_state"]["errors"])
    assert record["telemetry_health"]["healthy"] is False
    assert record["telemetry_health"]["status"] == steering_telemetry.HEALTH_UNKNOWN
    # The second schedule command (steer -0.4) is never applied.
    schedule_controls = [
        control
        for control in ego.controls
        if control.brake == 0.0 and control.throttle > 0.0
    ]
    assert len(schedule_controls) == 1
    assert schedule_controls[0].steer == 0.4
    assert all(control.steer != -0.4 for control in ego.controls)
    # The existing production safety stop applies the brake.
    assert any(
        control.brake == 1.0 and control.throttle == 0.0
        for control in ego.controls
    )
    assert result["experiment_stop"]["schedule_aborted"] is True
    assert result["experiment_stop"]["stop_status"] == "STOP_UNCONFIRMED"


def _run_alignment(
    align03, experiment_runtime=None, *, measurement=None, collision_events=None
):
    from vln.carla.parking_verdict import PARKING_FOOTPRINT

    target = A02.SimpleNamespace(
        tolerances=A02.SimpleNamespace(
            stop_speed_mps=0.05,
            boundary_clearance_m=0.05,
            obstacle_clearance_m=0.20,
        ),
        footprint=PARKING_FOOTPRINT,
        bay_id="bay03",
    )
    plan = A02.SimpleNamespace(
        phase="FORWARD_RETURN",
        round_index=1,
        max_sim_seconds=2.0,
        max_distance_m=2.0,
    )
    ego = A02._TickEgo(None, x=-3.0, y=-17.0, yaw_deg=-90.0, dx=0.0, dy=-0.05)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    align03.measure_alignment = lambda *args, **kwargs: (
        measurement or A02._fake_measurement()
    )
    align03.alignment_phase_command = lambda *args, **kwargs: A02._fake_command(False)
    events = [] if collision_events is None else list(collision_events)
    return (
        align03._drive_alignment_phase(
            session,
            ego,
            target,
            plan,
            baseline_collisions=0,
            collision_events=events,
            experiment=experiment_runtime,
        ),
        ego,
    )


def test_alignment_handler_consumes_schedule_and_overrides_only_steer():
    with A02._load_script(
        "cap16_03b_align",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_alignment(align03, rt)

    assert result["records"]
    steers = {record["command"]["steer"] for record in result["records"]}
    assert steers == {0.4, -0.4}
    for record in result["records"]:
        assert record["transaction"]["round_index"] == 1
        assert record["command"]["steer_source"] == "experiment_schedule"
        assert record["command"]["steer_law"] == 0.1
        assert record["command"]["throttle"] == 0.4
        assert record["command"]["brake"] == 0.0
        assert record["experiment"]["tag_status"] == "COMPLETE"
    for control in ego.controls:
        if control.brake == 0.0 and control.throttle > 0.0:
            assert control.throttle == 0.4
            assert control.brake == 0.0
            assert control.steer in {0.4, -0.4}
            assert control.reverse is False


def test_alignment_handler_normal_mode_unchanged():
    with A02._load_script(
        "cap16_03b_align_normal",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        result, ego = _run_alignment(align03, None)

    assert result["records"]
    for record in result["records"]:
        assert "experiment" not in record
        assert "steer_law" not in record["command"]
        assert record["command"]["steer"] == 0.1
    command_controls = [
        control
        for control in ego.controls
        if control.brake == 0.0 and control.throttle > 0.0
    ]
    assert command_controls
    assert all(control.steer == 0.1 for control in command_controls)


def test_alignment_safety_gate_precedes_schedule():
    with A02._load_script(
        "cap16_03b_align_safety",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_alignment(
            align03,
            rt,
            measurement=A02.SimpleNamespace(
                inside_allowed_region=False,
                reference_inside_bay=False,
                boundary_clearance_m=1.0,
                obstacle_clearance_m=1.0,
                lateral_error_m=0.0,
                heading_error_deg=0.0,
                longitudinal_error_m=0.0,
            ),
        )

    assert result["stop_reason"] == "outside_alignment_region"
    assert result["safety_stop"] is True
    assert result["records"] == []
    assert not [c for c in ego.controls if c.brake == 0.0 and c.throttle > 0.0]
    assert any(c.brake == 1.0 for c in ego.controls)


def test_alignment_collision_and_abort_precede_schedule():
    with A02._load_script(
        "cap16_03b_align_collision",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding_obj, _auth = _future_runtime()
        result, ego = _run_alignment(
            align03, rt, collision_events=[{"other_actor": 7}]
        )
    assert result["stop_reason"] == "collision"
    assert result["records"] == []
    assert any(c.brake == 1.0 for c in ego.controls)

    with A02._load_script(
        "cap16_03b_align_abort",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        rt, _binding_obj, _auth = _future_runtime()
        rt.request_abort()
        result, ego = _run_alignment(align03, rt)
    assert result["stop_reason"] == "experiment_operator_abort"
    assert result["records"] == []
    assert not [c for c in ego.controls if c.brake == 0.0 and c.throttle > 0.0]
    assert any(c.brake == 1.0 for c in ego.controls)


# ---------------------------------------------------------------------------
# Telemetry tags
# ---------------------------------------------------------------------------


def test_step_telemetry_includes_experiment_block_only_when_provided():
    ego, snapshot = A02._response_fixture()
    base = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        pre_state=A02._pre_state(),
    )
    assert "experiment" not in base

    tagged = steering_telemetry.build_step_telemetry(
        carla_module=A02._fake_carla_module(),
        world=A02._World(snapshot),
        ego=ego,
        pre_state=A02._pre_state(),
        experiment={
            "experiment_id": "test-exp",
            "step_id": "s0",
            "schedule_digest": "abc",
            "tag_status": "COMPLETE",
        },
    )
    assert tagged["experiment"]["experiment_id"] == "test-exp"
    # The strict command/response pairing blocks are unchanged.
    assert tagged["command_context"]["pre_frame"] == 100
    assert tagged["response_state"]["frame"] == 123


def test_configuration_records_experiment_tags():
    ego, _snapshot = A02._response_fixture()
    session = A02.SimpleNamespace(world=A02._World(A02._Snapshot(1, 0.0)))
    result = {"status": "completed", "records": []}
    steering_telemetry.record_configuration(
        result,
        session=session,
        ego=ego,
        carla_module=A02._fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
        experiment={"experiment_id": "test-exp", "tag_status": "COMPLETE"},
    )
    assert result["steering_telemetry"]["experiment"]["experiment_id"] == "test-exp"


def test_unavailable_telemetry_stays_untagged():
    class _Broken:
        def __getattr__(self, name):
            raise RuntimeError("broken")

    payload = steering_telemetry.build_step_telemetry(
        carla_module=_Broken(),
        world=_Broken(),
        ego=_Broken(),
        pre_state={},
        experiment={"experiment_id": "test-exp"},
    )
    assert payload["response_state"]["status"] == steering_telemetry.STATUS_UNAVAILABLE


# ---------------------------------------------------------------------------
# Analyzer recognition
# ---------------------------------------------------------------------------


def _tagged_transaction(experiment_tags=None, *_, **__):
    record = A03A._record(0)
    if experiment_tags is not None:
        record["experiment"] = experiment_tags
    return A03A._transaction([record])


def test_analyzer_groups_experiment_id_and_step():
    tags = {
        "mode": "steering_experiment",
        "experiment_id": "test-exp",
        "step_id": "s0",
        "schedule_digest": "a" * 64,
        "experiment_spec_digest": "b" * 64,
        "vehicle_configuration_hash": "hash-a",
        "session_id": "sess-1",
        "intent_id": "intent-1",
        "request_id": "req-1",
        "binding_digest": "c" * 64,
        "authority": runtime.CURRENT_AUTHORITY,
        "tag_status": "COMPLETE",
    }
    report = analysis.analyze_transactions([_tagged_transaction(tags)])
    assert report["evidence"]["experiment_tagging"]["status"] == "PRESENT"
    assert report["evidence"]["experiment_tagging"]["experiment_ids"] == ["test-exp"]
    assert "test-exp:s0" in report["evidence"]["experiment_tagging"]["experiment_steps"]
    sample = report["sample_records"][0]
    assert sample["experiment"]["present"] is True
    assert sample["experiment"]["step_id"] == "s0"
    assert "EXPERIMENT_TAG_INCOMPLETE" not in sample["flags"]
    assert "test-exp" in report["analysis"]["by_experiment_id"]
    assert "test-exp:s0" in report["analysis"]["by_experiment_step"]
    # Strict pairing is unchanged.
    assert report["samples"]["paired_total"] == 1


def test_analyzer_flags_incomplete_and_mismatched_tags():
    tags = {
        "experiment_id": "test-exp",
        "step_id": None,
        "tag_status": "INCOMPLETE",
        "vehicle_configuration_hash": "different-hash",
    }
    report = analysis.analyze_transactions([_tagged_transaction(tags)])
    sample = report["sample_records"][0]
    assert "EXPERIMENT_TAG_INCOMPLETE" in sample["flags"]
    assert "EXPERIMENT_CONFIG_HASH_MISMATCH" in sample["flags"]
    assert sample["experiment"]["missing_tags"]
    assert report["evidence"]["experiment_tagging"]["incomplete_tag_records"] == 1
    assert (
        report["evidence"]["experiment_tagging"]["config_hash_mismatch_records"] == 1
    )


def test_analyzer_keeps_legacy_records_untagged():
    legacy = {
        "step": 0,
        "t": 1.0,
        "x": 0.0,
        "y": 0.0,
        "yaw_deg": 0.0,
        "speed": 0.15,
        "command": {"steer": 0.2},
    }
    report = analysis.analyze_transactions(
        [A03A._transaction([legacy], with_telemetry=False)]
    )
    assert report["evidence"]["experiment_tagging"]["status"] == "ABSENT"
    assert report["sample_records"] == []


# ---------------------------------------------------------------------------
# Strict specification loading / CLI
# ---------------------------------------------------------------------------


def _write_json(path, payload):
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


@pytest.mark.parametrize("mutation", ["spec_field", "step_field"])
def test_load_spec_rejects_unknown_fields(tmp_path, mutation):
    payload = experiment.build_default_spec().to_metadata()
    if mutation == "spec_field":
        payload["unexpected"] = True
    else:
        payload["steps"][0]["unexpected"] = True
    path = _write_json(tmp_path / "spec.json", payload)
    with pytest.raises(experiment.ExperimentError):
        experiment.load_spec(path)


def test_load_spec_rejects_tampered_hard_limits_and_totals(tmp_path):
    payload = experiment.build_default_spec().to_metadata()
    payload["hard_limits"]["max_speed_cap_mps"] = 0.5
    path = _write_json(tmp_path / "limits.json", payload)
    with pytest.raises(experiment.ExperimentError):
        experiment.load_spec(path)

    payload = experiment.build_default_spec().to_metadata()
    payload["totals"]["max_total_distance_m"] = 1.0
    path = _write_json(tmp_path / "totals.json", payload)
    with pytest.raises(experiment.ExperimentError):
        experiment.load_spec(path)


def test_load_spec_rejects_auto_execute_true(tmp_path):
    payload = experiment.build_default_spec().to_metadata()
    payload["execution"]["auto_execute"] = True
    path = _write_json(tmp_path / "exec.json", payload)
    with pytest.raises(experiment.ExperimentError):
        experiment.load_spec(path)


def test_cli_analyze_invalid_config_returns_two(tmp_path):
    cli_path = SCRIPTS / "cap16_02_03_02a03a_steering_response.py"
    cli = _load_test_module("cap16_03b_cli", cli_path)
    input_path = tmp_path / "kernel_bridge_transactions.jsonl"
    input_path.write_text("", encoding="utf-8")
    output = tmp_path / "report.json"
    code = cli.main(
        [
            "analyze",
            "--input",
            str(input_path),
            "--output",
            str(output),
            "--near-zero-speed-mps",
            "0.01",
        ]
    )
    assert code == 2
