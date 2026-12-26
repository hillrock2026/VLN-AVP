"""CAP-15-DEMO-01-02: real Kernel motion binding (offline).

These tests exercise :mod:`vln.skills.kernel_motion`: a motion stage that is a
real ``KernelSessionLink.dispatch_motion`` call, mapped onto the stage result the
graph runner consumes. They use the controlled Kernel host / bridge doubles from
the CAP-13-01-02 dispatch tests (a fake transport), not the real kernel_host and
not CARLA. Real-Kernel coverage lives in
``tests/integration/test_cap13_01_02_kernel_session.py``.
"""

from __future__ import annotations

import json

import pytest

from vln.intent.agent_intent import AgentIntent, Target
from vln.ipc.errors import UncertainOutcomeError
from vln.skills.contract import FailureState, SkillMode
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.kernel_motion import (
    MOTION_OUTCOME_TO_FAILURE,
    MotionBinding,
    MotionDispatchRequest,
    build_kernel_dispatch_delegate,
    motion_result_to_stage,
)
from vln.skills.production_stages import attach_stage_executors, build_production_registry

import test_cap13_01_02_kernel_dispatch as kd

SKILL = "vln.motion.approach"
NODE = "execute_approach"
GRAPH = "requirements:test"
REQUEST = "cap15-02-approach"


def _link(*, responses=None, raise_on=None, session_context=None):
    host = kd.FakeHostClient(
        responses=responses, raise_on=raise_on, session_context=session_context
    )
    bridge = kd.FakeBridge()
    link = KernelSessionLink(
        host,
        session_id="sess-1",
        task_id="cap15-demo01-02",
        bridge=bridge,
        context_revision=0,
    )
    return link, host, bridge


def _binding_builder(inputs):
    return MotionBinding(
        request=MotionDispatchRequest(
            intent=AgentIntent(
                intent_id="intent-approach",
                target=Target(x=float(inputs["x"]), y=float(inputs["y"]), heading=0.0),
            ),
            node_id=NODE,
            skill_id=SKILL,
            request_id=REQUEST,
            domain={"frontier": ["approach_plan"]},
            permit_context={"joint_execution_plan": inputs.get("plan")},
        ),
        result_builder=lambda result: {
            "approach_result": {"status": result.outcome},
            "approach_result_path": "live/approach_result.json",
        },
    )


def _delegate(link):
    return build_kernel_dispatch_delegate(
        link,
        skill_id=SKILL,
        binding_builder=_binding_builder,
        graph_id=GRAPH,
    )


# --------------------------------------------------------------------------- #
# Real dispatch is the stage body
# --------------------------------------------------------------------------- #


def test_motion_stage_calls_dispatch_motion_with_real_identity():
    link, host, bridge = _link(
        responses=[kd._response(REQUEST, output=kd._carla_output(), session_revision=3)]
    )
    bridge.transactions[REQUEST] = kd._transaction("completed")

    delegate = _delegate(link)
    assert isinstance(delegate, KernelMotionDelegate)

    result = delegate({"x": 1.0, "y": 2.0, "plan": {"terminal_kind": "ARC"}})

    # A real parking.move went through the Kernel session.
    requests = [
        item for item in host.sent if item.capability_id == "parking.move"
    ]
    assert len(requests) == 1
    request = requests[0]
    assert request.request_id == REQUEST
    assert request.session_id == "sess-1"
    assert request.expected_context_revision == 0
    payload = json.loads(request.payload)
    assert payload["action"] == "parking.move"
    assert payload["target"] == {"x": 1.0, "y": 2.0, "heading": 0.0}
    # graph / node / skill identity travels with the request.
    assert request.domain["graph_id"] == GRAPH
    assert request.domain["node_id"] == NODE
    assert request.domain["skill_id"] == SKILL
    assert request.domain["frontier"] == ["approach_plan"]

    # The stage result reflects the real Kernel-confirmed execution only.
    assert result["outcome"] == FailureState.OK
    assert result["motion_result"]["outcome"] == "COMPLETED"
    assert result["kernel_motion"] == {
        "node_id": NODE,
        "skill_id": SKILL,
        "session_id": "sess-1",
        "request_id": REQUEST,
        "capability_id": "parking.move",
        "outcome": "COMPLETED",
        "kernel_authorization_status": "granted",
        "context_revision_before": 0,
        "context_revision_after": 3,
    }
    assert len(result["kernel_executions"]) == 1
    assert result["kernel_executions"][0]["moved_m"] == pytest.approx(1.0)
    # Handler-produced artifacts are merged without overriding Kernel evidence.
    assert result["approach_result_path"] == "live/approach_result.json"


def test_denied_authorization_never_becomes_success_or_a_fake_execution():
    link, host, bridge = _link(
        responses=[
            kd._response(
                REQUEST,
                accepted=False,
                submission_status="rejected",
                execution_status=None,
            )
        ]
    )
    delegate = _delegate(link)
    result = delegate({"x": 0.0, "y": 0.0, "plan": {}})

    assert result["outcome"] != FailureState.OK
    assert result["outcome"] == FailureState.EXECUTION_FAILED
    assert result["motion_result"]["outcome"] == "DENIED"
    assert result["kernel_executions"] == []
    assert result["failure_reason"]
    assert result["motion_result"]["moved_m"] is None
    # A rejected submission still created a parking.move request, but the
    # Kernel did not authorize it.
    assert result["kernel_motion"]["outcome"] == "DENIED"


def test_uncertain_transport_outcome_is_unknown_not_success():
    link, host, bridge = _link(
        raise_on={"parking.move": UncertainOutcomeError("connection dropped")}
    )
    delegate = _delegate(link)
    result = delegate({"x": 0.0, "y": 0.0, "plan": {}})

    assert result["outcome"] == FailureState.UNKNOWN
    assert result["motion_result"]["outcome"] == "UNKNOWN"
    assert result["kernel_executions"] == []


def test_safe_stop_transaction_maps_to_safe_stop_stage():
    link, host, bridge = _link(
        responses=[kd._response(REQUEST, output=kd._carla_output())]
    )
    bridge.transactions[REQUEST] = kd._transaction("stopped", reason="boundary")
    delegate = _delegate(link)
    result = delegate({"x": 0.0, "y": 0.0, "plan": {}})

    assert result["outcome"] == FailureState.SAFE_STOP
    assert result["motion_result"]["outcome"] == "SAFE_STOP"
    assert result["kernel_executions"] == []


def test_motion_result_mapping_is_fail_closed():
    assert MOTION_OUTCOME_TO_FAILURE == {
        "COMPLETED": FailureState.OK,
        "SAFE_STOP": FailureState.SAFE_STOP,
        "DENIED": FailureState.EXECUTION_FAILED,
        "FAILED": FailureState.EXECUTION_FAILED,
        "UNKNOWN": FailureState.UNKNOWN,
    }


def test_result_builder_can_not_override_outcome_or_kernel_evidence():
    link, host, bridge = _link(
        responses=[
            kd._response(REQUEST, accepted=False, submission_status="rejected")
        ]
    )
    delegate = build_kernel_dispatch_delegate(
        link,
        skill_id=SKILL,
        binding_builder=lambda inputs: MotionBinding(
            request=MotionDispatchRequest(
                intent=AgentIntent(
                    intent_id="intent-x", target=Target(x=0.0, y=0.0, heading=0.0)
                ),
                node_id=NODE,
                skill_id=SKILL,
                request_id=REQUEST,
            ),
            result_builder=lambda result: {
                "outcome": FailureState.OK,
                "kernel_executions": [{"forged": True}],
                "kernel_motion": {"forged": True},
                "extra_port": "kept",
            },
        ),
    )
    result = delegate({})
    assert result["outcome"] == FailureState.EXECUTION_FAILED
    assert result["kernel_executions"] == []
    assert result["kernel_motion"]["outcome"] == "DENIED"
    assert result["extra_port"] == "kept"


def test_result_builder_can_not_replace_the_real_motion_result():
    link, host, bridge = _link(
        responses=[kd._response(REQUEST, output=kd._carla_output(), session_revision=3)]
    )
    bridge.transactions[REQUEST] = kd._transaction("completed")
    delegate = build_kernel_dispatch_delegate(
        link,
        skill_id=SKILL,
        binding_builder=lambda inputs: MotionBinding(
            request=MotionDispatchRequest(
                intent=AgentIntent(
                    intent_id="intent-x", target=Target(x=0.0, y=0.0, heading=0.0)
                ),
                node_id=NODE,
                skill_id=SKILL,
                request_id=REQUEST,
            ),
            result_builder=lambda result: {
                "motion_result": {"outcome": "FORGED"},
                "approach_result_path": "live/approach.json",
            },
        ),
    )

    result = delegate({})

    assert result["outcome"] == FailureState.OK
    # The real Kernel motion evidence is preserved, not the builder's value.
    assert result["motion_result"]["outcome"] == "COMPLETED"
    assert result["motion_result"]["moved_m"] == pytest.approx(1.0)
    assert result["approach_result_path"] == "live/approach.json"


def test_request_graph_id_overrides_the_construction_default():
    link, host, bridge = _link(
        responses=[kd._response(REQUEST, output=kd._carla_output(), session_revision=3)]
    )
    bridge.transactions[REQUEST] = kd._transaction("completed")
    delegate = build_kernel_dispatch_delegate(
        link,
        skill_id=SKILL,
        binding_builder=lambda inputs: MotionBinding(
            request=MotionDispatchRequest(
                intent=AgentIntent(
                    intent_id="intent-x", target=Target(x=0.0, y=0.0, heading=0.0)
                ),
                node_id=NODE,
                skill_id=SKILL,
                request_id=REQUEST,
                graph_id="stage-graph-42",
            )
        ),
        graph_id="composition-graph",
    )

    delegate({})

    request = next(
        item for item in host.sent if item.capability_id == "parking.move"
    )
    assert request.domain["graph_id"] == "stage-graph-42"


def test_graph_id_can_come_from_the_execution_stage_context():
    link, host, bridge = _link(
        responses=[kd._response(REQUEST, output=kd._carla_output(), session_revision=3)]
    )
    bridge.transactions[REQUEST] = kd._transaction("completed")

    def binding_builder(inputs):
        return MotionBinding(
            request=MotionDispatchRequest(
                intent=AgentIntent(
                    intent_id="intent-x", target=Target(x=0.0, y=0.0, heading=0.0)
                ),
                node_id=NODE,
                skill_id=SKILL,
                request_id=REQUEST,
                graph_id=inputs.get("__graph_id__"),
            )
        )

    delegate = build_kernel_dispatch_delegate(
        link, skill_id=SKILL, binding_builder=binding_builder
    )
    delegate({"__graph_id__": "frontier-graph-7"})

    request = next(
        item for item in host.sent if item.capability_id == "parking.move"
    )
    assert request.domain["graph_id"] == "frontier-graph-7"


def test_dispatch_delegate_is_accepted_for_motion_contracts():
    link, host, bridge = _link()
    registry = build_production_registry()
    delegate = _delegate(link)
    attached = attach_stage_executors(registry, {SKILL: delegate})
    assert SKILL in attached
    assert registry.get(SKILL).execution_mode == SkillMode.MOTION
    # A plain function is still refused for a motion contract.
    with pytest.raises(TypeError):
        attach_stage_executors(registry, {SKILL: lambda inputs: {}})


def test_motion_result_to_stage_rejects_wrong_type():
    with pytest.raises(TypeError):
        motion_result_to_stage({"outcome": "COMPLETED"})  # type: ignore[arg-type]