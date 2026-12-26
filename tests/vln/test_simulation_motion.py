"""Offline tests for the explicit simulation-development motion boundary.

No CARLA server, Kernel Host, production Session/Permit/HMAC or real vehicle
motion is created here. The tests cover capability gating, provenance
isolation, single-use local execution, fail-closed stops and terminal-state
separation.
"""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.intent import AgentIntent, Target
from vln.ipc.envelope import HostKind, Request
from vln.runtime_mode import (
    RunMode,
    motion_capability,
    production_dispatch_decision,
)
from vln.simulation_motion import (
    SIMULATION_MOTION_CAPABILITY,
    SimulationMotionDelegate,
    SimulationMotionGateway,
    SimulationMotionNotAuthorized,
    SimulationSessionLink,
    build_simulation_motion_request,
    build_stage_motion_request,
    simulation_provenance,
)
from vln.carla.operator_abort import OperatorAbortChannel, read_operator_abort
from vln.carla.steering_calibration import evidence_from_transactions
from vln.skills.contract import SkillStatus
from vln.skills.graph import SkillGraph, SkillNode
from vln.skills.production_stages import (
    attach_simulation_stage_executors,
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner
from vln.skills.validator import ValidationResult

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"


def _intent(intent_id: str = "sim-intent-1") -> AgentIntent:
    return AgentIntent(
        intent_id=intent_id,
        target=Target(x=1.0, y=0.0, heading=0.0),
    )


def _ok_result(*, x=1.0, stop_reason="staging_reached", status="completed"):
    return {
        "status": status,
        "stop_reason": stop_reason,
        "stopped": True,
        "pre_state": {"x": 0.0, "y": 0.0, "speed": 0.0},
        "post_state": {"x": x, "y": 0.0, "speed": 0.0},
        "phase_success": status == "completed",
        "moved_m": abs(x),
        "records": [],
        "collision_count": 0,
        "safety_stop": status != "completed",
    }


def _gateway(monkeypatch, **kwargs):
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY", raising=False)
    monkeypatch.delenv("VLN_KERNEL_AUTHORIZATION_KEY_ID", raising=False)
    gateway = SimulationMotionGateway(
        RunMode.SIMULATION_DEVELOPMENT,
        simulation_motion_enabled=True,
        run_id="sim-test",
        session_id="sim-session",
    )
    gateway.create_session("sim-session")
    return gateway


def _dispatch_motion(gateway, *, request_id="sim-req-1", intent=None, context=None, handler=None):
    intent = intent or _intent()
    if handler is not None:
        gateway.bridge.set_handler(handler)
    gateway.bridge.register_permit(
        request_id=request_id,
        intent_id=intent.intent_id,
        target=intent.target.to_object(),
        payload=intent.to_payload(),
        context=context or {},
    )
    request = build_simulation_motion_request(
        intent,
        request_id=request_id,
        session_id=gateway.session_snapshot()["session_id"],
        expected_context_revision=gateway.current_revision(),
        domain={"phase": "test"},
        provenance=gateway.provenance,
    )
    return gateway.host_client.send(request)


# --------------------------------------------------------------------------- #
# Capability gating
# --------------------------------------------------------------------------- #


def test_simulation_motion_initializes_without_deployment_keys(monkeypatch):
    gateway = _gateway(monkeypatch)
    assert gateway.policy.simulation_development is True
    assert gateway.provenance["production_evidence_allowed"] is False
    assert gateway.provenance["production_execution_authorization"] is False
    snapshot = gateway.session_snapshot()
    assert snapshot["session_state"] == "READY"
    assert snapshot["context_revision"] == 0


def test_simulation_motion_is_disabled_by_default_and_in_development():
    default = motion_capability(RunMode.SIMULATION_DEVELOPMENT)
    assert default["allowed"] is False
    assert default["reason"] == "simulation_development_motion_disabled_by_default"
    with pytest.raises(SimulationMotionNotAuthorized):
        SimulationMotionGateway(
            RunMode.SIMULATION_DEVELOPMENT,
            simulation_motion_enabled=False,
        )
    dev = motion_capability(
        RunMode.DEVELOPMENT_PLANNING, simulation_motion_enabled=True
    )
    assert dev["allowed"] is False
    with pytest.raises(SimulationMotionNotAuthorized):
        SimulationMotionGateway(
            RunMode.DEVELOPMENT_PLANNING,
            simulation_motion_enabled=True,
        )


def test_production_mode_cannot_use_simulation_gateway():
    with pytest.raises(SimulationMotionNotAuthorized):
        SimulationMotionGateway(
            RunMode.PRODUCTION_EXECUTION,
            simulation_motion_enabled=True,
        )


def test_gateway_refuses_production_capabilities(monkeypatch):
    gateway = _gateway(monkeypatch)
    intent = _intent()
    parking = Request(
        request_id="prod-cap",
        capability_id="parking.move",
        payload=intent.to_payload(),
        domain={
            "runtime_mode": "simulation_development",
            "simulation_development": True,
            "simulation_motion": True,
            "production_evidence_allowed": False,
        },
    )
    response = gateway.host_client.send(parking)
    assert response.accepted is False
    assert response.error["code"] == "production-capability-forbidden-in-simulation"
    planner = Request(
        request_id="planner-cap",
        capability_id="planner.plan",
        payload="{}",
    )
    response = gateway.host_client.send(planner)
    assert response.accepted is False
    assert response.error["code"] == "planner-capability-unavailable-in-simulation"


# --------------------------------------------------------------------------- #
# Runtime mode and dispatch strictness
# --------------------------------------------------------------------------- #


def test_missing_runtime_mode_fails_closed():
    assert (
        production_dispatch_decision({})
        == "motion_dispatch_forbidden:runtime_mode_missing"
    )
    assert (
        production_dispatch_decision({"run": {"note": "no mode"}})
        == "motion_dispatch_forbidden:runtime_mode_missing"
    )
    assert (
        production_dispatch_decision(
            {"runtime_mode": "development_planning", "simulation_motion": True}
        )
        == "motion_dispatch_forbidden_in_development_planning"
    )


def test_simulation_and_forged_context_cannot_enter_production_dispatch():
    forged = {
        "runtime_mode": "production_execution",
        "simulation_development": True,
    }
    assert (
        production_dispatch_decision(forged)
        == "motion_dispatch_forbidden:simulation_provenance:simulation_development"
    )
    assert (
        production_dispatch_decision({"runtime_mode": "simulation_development"})
        == "motion_dispatch_forbidden_in_simulation_development"
    )
    assert (
        production_dispatch_decision(
            {
                "runtime_mode": "production_execution",
                "run_mode": "simulation_development",
            }
        )
        == "motion_dispatch_forbidden:runtime_mode_conflict"
    )


def test_production_dispatch_decision_refuses_forged_simulation_policy():
    class _FakePolicy:
        mode = "simulation_development"

    assert (
        production_dispatch_decision({"runtime_policy": _FakePolicy()})
        == "motion_dispatch_forbidden_in_simulation_development"
    )


# --------------------------------------------------------------------------- #
# Local execution, provenance and single-use permit
# --------------------------------------------------------------------------- #


def test_gateway_executes_handler_with_explicit_simulation_provenance(monkeypatch):
    gateway = _gateway(monkeypatch)
    calls = []

    def handler(permit):
        calls.append(permit)
        assert permit.simulation_motion is True
        return _ok_result()

    intent = _intent()
    response = _dispatch_motion(gateway, intent=intent, handler=handler)
    assert response.host_kind == HostKind.SIMULATION
    assert response.accepted is True
    assert response.execution_status == "completed"
    assert response.context_revision == 1
    output = json.loads(response.output)
    assert output["status"] == "carla_completed"
    assert output["action"] == SIMULATION_MOTION_CAPABILITY
    assert output["simulation_provenance"]["runtime_mode"] == "simulation_development"
    assert output["simulation_provenance"]["production_evidence_allowed"] is False
    transaction = gateway.bridge.get_transaction("sim-req-1")
    assert transaction["simulation_development"] is True
    assert transaction["production_evidence_allowed"] is False
    assert transaction["runtime_mode"] == "simulation_development"
    assert transaction["capability_id"] == SIMULATION_MOTION_CAPABILITY
    assert transaction["authorized"] is True
    assert len(calls) == 1


def test_simulation_request_requires_provenance_and_single_use_permit(monkeypatch):
    gateway = _gateway(monkeypatch)
    gateway.bridge.set_handler(lambda permit: _ok_result())
    intent = _intent()
    # A request built without simulation provenance is refused.
    request = Request(
        request_id="no-provenance",
        capability_id=SIMULATION_MOTION_CAPABILITY,
        payload=intent.to_payload(),
        session_id="sim-session",
        domain={"phase": "test"},
    )
    response = gateway.host_client.send(request)
    assert response.accepted is False
    assert response.error["code"] == "simulation-provenance-missing"
    # A valid request consumes its local single-use permit and cannot replay.
    response = _dispatch_motion(gateway, request_id="once", intent=intent)
    assert response.accepted is True
    replay = Request(
        request_id="once",
        capability_id=SIMULATION_MOTION_CAPABILITY,
        payload=intent.to_payload(),
        session_id="sim-session",
        expected_context_revision=None,
        domain={
            "runtime_mode": "simulation_development",
            "simulation_development": True,
            "simulation_motion": True,
            "production_evidence_allowed": False,
        },
    )
    response = gateway.host_client.send(replay)
    assert response.accepted is False
    assert response.error["code"] == "no-simulation-permit"


def test_stage_request_builder_switches_only_for_simulation_client(monkeypatch):
    gateway = _gateway(monkeypatch)
    intent = _intent()
    sim_request = build_stage_motion_request(
        intent,
        host_client=gateway.host_client,
        request_id="r-sim",
        session_id="sim-session",
        domain={"phase": "test"},
    )
    assert sim_request.capability_id == SIMULATION_MOTION_CAPABILITY
    assert sim_request.domain["runtime_mode"] == "simulation_development"

    class _ProductionClient:
        is_simulation_motion_client = False

    production_request = build_stage_motion_request(
        intent,
        host_client=_ProductionClient(),
        request_id="r-prod",
        domain={"phase": "test"},
    )
    assert production_request.capability_id == "parking.move"
    assert "runtime_mode" not in production_request.domain


# --------------------------------------------------------------------------- #
# Fail-closed stops, collision/boundary feedback and operator abort
# --------------------------------------------------------------------------- #


def test_gateway_rejects_broken_feedback_and_non_stopped_completed_result(monkeypatch):
    gateway = _gateway(monkeypatch)
    # Missing feedback fields -> rejected, never completed.
    response = _dispatch_motion(
        gateway,
        request_id="missing-feedback",
        handler=lambda permit: {
            "status": "completed",
            "stop_reason": "staging_reached",
            "stopped": True,
        },
    )
    assert response.accepted is False
    assert response.error["code"] == "simulation-result-invalid"

    # "completed" without a confirmed stop -> rejected.
    def not_stopped(permit):
        result = _ok_result()
        result["stopped"] = False
        return result

    response = _dispatch_motion(
        gateway,
        request_id="not-stopped",
        handler=not_stopped,
    )
    assert response.accepted is False
    assert response.error["code"] == "simulation-result-invalid"

    # Handler exception -> rejected, never coerced to completion.
    def explode(permit):
        raise RuntimeError("controller_failure")

    response = _dispatch_motion(
        gateway,
        request_id="handler-error",
        handler=explode,
    )
    assert response.accepted is False
    assert response.error["code"] == "simulation-handler-error"


@pytest.mark.parametrize(
    "stop_reason",
    ["collision", "bay_boundary_prediction", "safety_obstacle", "feedback_invalid"],
)
def test_collision_boundary_and_safety_stops_are_not_completed(monkeypatch, stop_reason):
    gateway = _gateway(monkeypatch)
    response = _dispatch_motion(
        gateway,
        request_id=f"stop-{stop_reason}",
        handler=lambda permit: _ok_result(
            x=0.3, stop_reason=stop_reason, status="stopped"
        ),
    )
    assert response.accepted is True
    assert response.execution_status == "stopped"
    output = json.loads(response.output)
    assert output["status"] == "carla_stopped"
    transaction = gateway.bridge.get_transaction(f"stop-{stop_reason}")
    assert transaction["status"] == "stopped"
    assert transaction["vehicle"]["stopped"] is True
    assert transaction["vehicle"]["stop_reason"] == stop_reason


def test_operator_abort_stops_simulation_motion(monkeypatch):
    gateway = _gateway(monkeypatch)
    channel = OperatorAbortChannel()
    channel.request("operator_input:abort", source="operator_stdin")
    reads = []

    def handler(permit):
        abort = read_operator_abort(channel)
        reads.append(abort)
        if abort["available"] and abort["abort_requested"]:
            return _ok_result(
                x=0.0,
                stop_reason="operator_abort",
                status="stopped",
            )
        return _ok_result()

    response = _dispatch_motion(
        gateway,
        request_id="abort-req",
        context={"operator_abort": channel},
        handler=handler,
    )
    assert reads and reads[0]["abort_requested"] is True
    assert response.execution_status == "stopped"
    transaction = gateway.bridge.get_transaction("abort-req")
    assert transaction["status"] == "stopped"
    assert transaction["vehicle"]["stop_reason"] == "operator_abort"


def test_gateway_close_stops_further_motion(monkeypatch):
    gateway = _gateway(monkeypatch)
    gateway.bridge.set_handler(lambda permit: _ok_result())
    intent = _intent()
    gateway.bridge.register_permit(
        request_id="after-close",
        intent_id=intent.intent_id,
        target=intent.target.to_object(),
        payload=intent.to_payload(),
        context={},
    )
    request = build_simulation_motion_request(
        intent,
        request_id="after-close",
        session_id="sim-session",
        expected_context_revision=gateway.current_revision(),
        domain={"phase": "test"},
        provenance=gateway.provenance,
    )
    gateway.bridge.close()
    response = gateway.host_client.send(request)
    assert response.accepted is False
    assert response.error["code"] == "simulation-gateway-closed"


# --------------------------------------------------------------------------- #
# Delegates / graph runtime boundary and calibration isolation
# --------------------------------------------------------------------------- #


def test_motion_contract_requires_explicit_simulation_delegate(monkeypatch):
    gateway = _gateway(monkeypatch)
    registry = build_production_registry()
    with pytest.raises(TypeError):
        attach_simulation_stage_executors(
            registry, {"vln.motion.approach": lambda inputs: {"outcome": "OK"}}
        )
    stage = lambda inputs: {"outcome": "OK"}
    delegate = SimulationMotionDelegate(stage, stage_name="approach")
    attached = attach_simulation_stage_executors(
        registry, {"vln.motion.approach": delegate}
    )
    assert attached == ("vln.motion.approach",)
    assert registry.get("vln.motion.approach").status == SkillStatus.DELEGATED

    production_registry = build_production_registry()
    with pytest.raises(TypeError):
        attach_stage_executors(
            production_registry, {"vln.motion.approach": delegate}
        )


def test_simulation_delegate_preserves_failure_outcome():
    delegate = SimulationMotionDelegate(
        lambda inputs: {
            "outcome": "SAFE_STOP",
            "failure_reason": "entry_failed",
        },
        stage_name="entry",
    )
    result = delegate({})
    assert result["outcome"] == "SAFE_STOP"
    assert result["simulation_motion"]["runtime_mode"] == "simulation_development"


def test_simulation_provenance_cannot_enter_production_calibration_population(
    monkeypatch,
):
    gateway = _gateway(monkeypatch)
    response = _dispatch_motion(
        gateway,
        request_id="cal-sim",
        handler=lambda permit: _ok_result(),
    )
    assert response.accepted is True
    transaction = gateway.bridge.get_transaction("cal-sim")
    # Even a forged experiment tag on a simulation transaction is rejected.
    forged = dict(transaction)
    forged.update(
        {
            "experiment_id": "forged-exp",
            "authorization_verified": True,
            "schedule_digest": "sched",
            "binding_digest": "bind",
            "authorization_key_id": "key",
        }
    )
    evidence, meta = evidence_from_transactions(
        [forged],
        vehicle_id="vehicle",
        map_name="UndergroundCarPark",
        source_episode_id="episode",
        source_telemetry_ref="ref",
        session_id="sim-session",
        calibration_experiment_ids=["forged-exp"],
        calibration_only=True,
    )
    assert evidence is None
    assert meta["runtime_mode"] == "simulation_development"
    assert meta["production_evidence_allowed"] is False
    audit = meta.get("transaction_verification_audit") or {}
    assert "cal-sim" in (audit.get("rejected_request_ids") or [])
    rejected = audit.get("rejected") or []
    assert any(
        any("non_production_evidence" in reason for reason in item.get("reasons", []))
        for item in rejected
    )


def test_simulation_completion_decision_is_distinct_from_production():
    saved = {}
    names = ("carla", "carla_cap07b04_entry", "carla_cap07b05_refine")
    for name in names:
        saved[name] = sys.modules.get(name)
        sys.modules[name] = types.ModuleType(name)
    sys.modules["carla"].VehicleControl = object
    try:
        spec = importlib.util.spec_from_file_location(
            "cap07b06_final_verify_sim_under_test",
            SCRIPTS / "carla_cap07b06_final_verify.py",
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
    finally:
        sys.modules.pop("cap07b06_final_verify_sim_under_test", None)
        for name, original in saved.items():
            if original is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = original
    result = SimpleNamespace(
        result_sha256="a" * 64,
        verification_frame=12,
        checks={"terminal_pose": True},
        failed_checks=(),
    )
    inputs = SimpleNamespace(
        task_id="cap07b-06",
        bay_id="bay03",
        slot_node_id="park_slot",
    )
    decision = module._SimulationCompletionDecision(
        result=result,
        inputs=inputs,
        actor_id=7,
        verification_passed=True,
    )
    metadata = decision.to_metadata()
    assert metadata["decision"] == "SIMULATION_PARKING_COMPLETED"
    assert metadata["parking_completed"] is False
    assert metadata["simulation_parking_completed"] is True
    assert metadata["production_completion_emitted"] is False
    assert metadata["runtime_mode"] == "simulation_development"
