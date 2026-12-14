"""CAP-15-DEMO-01-03: live driver -> run_live_pipeline (offline integration).

The live driver's CARLA half is replaced by recording adapters here. Everything
downstream is the real production requirement path: composition, parameter
instantiation, ``execute_incremental_graph``, ``GraphSessionRunner`` and the
attached ``KernelMotionDelegate`` executors against a controlled Kernel host.
"""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from vln.carla.scene_derived_planning import (
    STATUS_BLOCKED,
    STATUS_PRODUCTION_EXECUTABLE,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.live_driver import (
    LiveDriverAdapters,
    LiveDriverScene,
    run_live_driver,
)
from vln.skills.live_pipeline import ListEventSink, LivePipelineStatus
from vln.skills.production_requirement_execution import plan_trust
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner

import test_cap15_03_04_02_02_production_requirement_execution as req

INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"
TASK_ID = "cap15-demo01-03-live-driver"


@pytest.fixture(scope="module")
def plan():
    return req._plan()


def _scenario(plan, *, host_state: str = "READY"):
    host = req._Host(state=host_state)
    link = KernelSessionLink(
        host,
        session_id=req.SESSION_ID,
        task_id=TASK_ID,
        context_revision=req.REVISION,
    )
    registry = build_production_registry()
    delegates = {}
    received: list[dict] = []
    for skill_id in req.MOTION_SKILLS:

        def _stage(inputs, _skill=skill_id):
            received.append(dict(inputs))
            result = dict(req._declared_outputs(_skill))
            result["kernel_executions"] = [
                {
                    "request_id": f"req-{_skill}",
                    "session_id": req.SESSION_ID,
                    "capability_id": "parking.move",
                    "execution_status": "completed",
                }
            ]
            return result

        delegates[skill_id] = KernelMotionDelegate(link, _stage, stage_name=skill_id)
    attach_stage_executors(registry, delegates)
    return SimpleNamespace(
        host=host,
        link=link,
        registry=registry,
        runner=GraphSessionRunner(registry, link=link),
        received=received,
    )


def _scene(plan, *, status=None, reasons=()) -> LiveDriverScene:
    if status is not None:
        plan = replace(plan, status=str(status), reasons=tuple(reasons))
    return LiveDriverScene(
        plan=plan,
        session_context={"session_id": req.SESSION_ID},
        scenario={"scenario_id": "live-scene"},
        facts=req._facts(),
        observation_revision=req.REVISION,
        scene_id=plan.planning_input.scene_id,
        observation={"source": "carla:live_capture"},
        grounding={
            "source": "automatic_target_grounding",
            "selected_bay_id": plan.planning_input.bay_id,
        },
        joint_candidate={"candidate_id": "live-candidate"},
    )


class _Adapters:
    def __init__(self, plan, *, binding_outcome="OK", approach_outcome="OK"):
        self.plan = plan
        self.binding_outcome = binding_outcome
        self.approach_outcome = approach_outcome
        self.calls: list[tuple] = []

    def understand_task(self, instruction):
        self.calls.append(("understand", instruction))
        return {
            "outcome": "OK",
            "binding_instruction": "左侧靠近出口的车位",
        }

    def bind_target(self, understanding):
        self.calls.append(("bind", dict(understanding)))
        return {
            "outcome": self.binding_outcome,
            "binding": {"bay_id": self.plan.planning_input.bay_id},
            "binding_path": "live/binding.json",
        }

    def plan_approach(self, binding, joint_candidate):
        self.calls.append(("approach", dict(binding), joint_candidate))
        return {
            "outcome": self.approach_outcome,
            "endpoint_plan_path": "live/endpoint_plan.json",
            "joint_execution_plan_path": "live/joint_execution_plan.json",
            "joint_execution_plan": {"terminal_kind": "ARC"},
        }


def _run(plan, *, scene=None, host_state="READY", gate_completed=True, binding_outcome="OK",
         approach_outcome="OK"):
    scenario = _scenario(plan, host_state=host_state)
    adapters_impl = _Adapters(
        plan,
        binding_outcome=binding_outcome,
        approach_outcome=approach_outcome,
    )
    identity, digest = plan_trust(plan)
    sink = ListEventSink()
    calls = {"final": 0, "gate": 0}

    def after_approach(_round):
        return req._verification_evidence(identity, digest)

    def final_verify(outputs):
        calls["final"] += 1
        return {
            "outcome": "OK",
            "final_verification": {
                "status": "VERIFIED",
                "after_entry": dict(outputs.get("enter_bay") or {}),
            },
        }

    def completion_gate(final_verification):
        calls["gate"] += 1
        return {
            "parking_completed": bool(gate_completed),
            "status": "COMPLETED" if gate_completed else "NOT_COMPLETED",
        }

    adapters = LiveDriverAdapters(
        understand_task=adapters_impl.understand_task,
        bind_target=adapters_impl.bind_target,
        plan_approach=adapters_impl.plan_approach,
        after_approach=after_approach,
        final_verify=final_verify,
        completion_gate=completion_gate,
        scene=scene if scene is not None else _scene(plan),
        task_id=TASK_ID,
        events=sink,
    )
    result = run_live_driver(
        INSTRUCTION,
        adapters=adapters,
        registry=scenario.registry,
        link=scenario.link,
        runner=scenario.runner,
    )
    return result, scenario, adapters_impl, sink, calls


def _events(result, name):
    return [event for event in result.pipeline.events if event.name == name]


# --------------------------------------------------------------------------- #
# Live half is the injected production front end
# --------------------------------------------------------------------------- #


def test_live_driver_binds_target_and_hands_plan_approach_upstream(plan):
    result, scenario, adapters_impl, _sink, calls = _run(plan)

    assert adapters_impl.calls[0] == ("understand", INSTRUCTION)
    assert adapters_impl.calls[1][0] == "bind"
    assert adapters_impl.calls[2][0] == "approach"
    assert adapters_impl.calls[2][2] == {"candidate_id": "live-candidate"}

    evidence = result.evidence
    assert evidence["binding"]["outcome"] == "OK"
    assert evidence["approach_plan"]["endpoint_plan_path"] == (
        "live/endpoint_plan.json"
    )
    assert evidence["upstream"]["plan_approach"]["joint_execution_plan"] == {
        "terminal_kind": "ARC"
    }
    assert evidence["upstream"]["bind_target"]["binding_path"] == (
        "live/binding.json"
    )

    assert result.pipeline.status == LivePipelineStatus.PARKING_COMPLETED
    assert result.pipeline.parking_completed is True
    assert calls == {"final": 1, "gate": 1}
    names = [event.name for event in result.pipeline.events]
    for required in (
        "TASK_RECEIVED",
        "SCENE_OBSERVED",
        "TARGET_GROUNDED",
        "PLAN_GENERATED",
        "KERNEL_SESSION_CREATED",
        "REQUIREMENTS_EXTRACTED",
        "SKILL_SELECTED",
        "GRAPH_COMPOSED",
        "PARAMETERS_INSTANTIATED",
        "SKILL_DISPATCHED",
        "EXECUTION_FEEDBACK",
        "MOTION_AUTHORIZED",
        "FINAL_VERIFICATION",
        "PARKING_COMPLETED",
    ):
        assert required in names, f"missing {required}; got {names}"
    assert names.index("PARAMETERS_INSTANTIATED") < names.index("SKILL_DISPATCHED")
    assert names.index("KERNEL_SESSION_CREATED") < names.index("SKILL_DISPATCHED")
    assert names.index("FINAL_VERIFICATION") < names.index("PARKING_COMPLETED")
    assert names[-1] == "PARKING_COMPLETED"


def test_motion_still_goes_through_the_kernel_transport(plan):
    result, scenario, _adapters, _sink, _calls = _run(plan)

    assert result.pipeline.parking_completed is True
    assert scenario.host.sent, "the requirement graph must reach the Kernel host"
    # The recorded motion evidence is kernel-shaped, never a fabricated result.
    authorized = _events(result, "MOTION_AUTHORIZED")
    assert authorized
    for event in authorized:
        assert event.data["kernel"]
        for execution in event.data["kernel"]:
            assert execution["capability_id"] == "parking.move"
            assert execution["execution_status"] == "completed"


def test_stage_context_carries_the_execution_graph_id(plan):
    result, scenario, _adapters, _sink, _calls = _run(plan)

    stage_ids = {
        stage.graph_id
        for round_result in result.pipeline.requirement.rounds
        for stage in round_result.stages
    }
    assert stage_ids, "the requirement execution must report its stages"
    assert scenario.received, "the motion stages must have executed"
    for inputs in scenario.received:
        assert inputs["__graph_id__"] in stage_ids
        assert inputs["__graph_id__"]


def test_non_executable_plan_never_calls_binding_or_dispatch(plan):
    blocked = _scene(
        plan,
        status=STATUS_BLOCKED,
        reasons=("live occupancy is UNKNOWN for the entry route",),
    )
    result, scenario, adapters_impl, _sink, calls = _run(plan, scene=blocked)

    assert result.pipeline.status == LivePipelineStatus.PLAN_NOT_EXECUTABLE
    assert [call[0] for call in adapters_impl.calls] == ["understand"]
    assert _events(result, "SKILL_DISPATCHED") == []
    assert scenario.host.sent == []
    assert calls == {"final": 0, "gate": 0}
    assert result.pipeline.parking_completed is False


def test_binding_refusal_fails_closed_before_dispatch(plan):
    result, scenario, _adapters, _sink, calls = _run(
        plan, binding_outcome="SAFE_STOP"
    )

    assert result.pipeline.status == LivePipelineStatus.PLAN_NOT_EXECUTABLE
    assert any(
        "TARGET_BINDING_SAFE_STOP" in reason
        for reason in result.pipeline.reasons
    )
    assert _events(result, "SKILL_DISPATCHED") == []
    assert scenario.host.sent == []
    assert calls == {"final": 0, "gate": 0}


def test_approach_planning_refusal_fails_closed_before_dispatch(plan):
    result, scenario, _adapters, _sink, calls = _run(
        plan, approach_outcome="INFEASIBLE"
    )

    assert result.pipeline.status == LivePipelineStatus.PLAN_NOT_EXECUTABLE
    assert any(
        "APPROACH_PLANNING_INFEASIBLE" in reason
        for reason in result.pipeline.reasons
    )
    assert _events(result, "SKILL_DISPATCHED") == []
    assert scenario.host.sent == []
    assert calls == {"final": 0, "gate": 0}


def test_unready_kernel_session_blocks_after_binding(plan):
    result, scenario, _adapters, _sink, calls = _run(plan, host_state="BLOCKED")

    assert result.pipeline.status == LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE
    assert _events(result, "SKILL_DISPATCHED") == []
    assert calls == {"final": 0, "gate": 0}


def test_gate_refusal_is_not_parking_completion(plan):
    result, _scenario_value, _adapters, _sink, calls = _run(
        plan, gate_completed=False
    )

    assert result.pipeline.status == LivePipelineStatus.COMPLETED_NOT_PARKED
    assert result.pipeline.parking_completed is False
    assert _events(result, "PARKING_COMPLETED") == []
    assert calls == {"final": 1, "gate": 1}