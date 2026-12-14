"""CAP-15-DEMO-01-01: live autonomous pipeline orchestration.

These are *offline orchestration tests*, not real CARLA end-to-end runs. They
drive :func:`vln.skills.live_pipeline.run_live_pipeline` against the real
production requirement-graph path (``execute_production_requirement_graph`` ->
``execute_incremental_graph`` -> ``dispatch_instantiated_graph`` ->
``GraphSessionRunner`` -> ``KernelMotionDelegate``) with a controlled,
recording Agent-Kernel host. The front half (task understanding + live scene
planning) is injected, exactly as the live wiring injects it.

The plan fixture is the deterministic real production planner output built by
the CAP-15-03-04-02-02 adaptation test module.
"""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

import vln.skills.live_pipeline as live_pipeline
from vln.carla.scene_derived_planning import (
    STATUS_BLOCKED,
    STATUS_PRODUCTION_EXECUTABLE,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.live_pipeline import (
    ListEventSink,
    LivePipelineStatus,
    LiveScenePlan,
    run_live_pipeline,
)
from vln.skills.production_requirement_execution import plan_trust
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner

# The real plan + controlled Kernel host harness (sibling test module).
import test_cap15_03_04_02_02_production_requirement_execution as req

INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"
TASK_ID = "cap15-demo01-live-pipeline"


@pytest.fixture(scope="module")
def plan():
    return req._plan()


def _scenario(plan, *, host_state: str = "READY"):
    """Controlled Kernel session with recording production-stage executors.

    The motion executors deliberately report ``kernel_executions`` (the shape
    the real production motion stages return) so the recorded Kernel evidence
    is exercised by the orchestrator.
    """

    host = req._Host(state=host_state)
    link = KernelSessionLink(
        host,
        session_id=req.SESSION_ID,
        task_id=TASK_ID,
        context_revision=req.REVISION,
    )
    calls: list = []
    registry = build_production_registry()
    delegates = {}
    for skill_id in req.MOTION_SKILLS:

        def _stage(inputs, _skill=skill_id):
            calls.append({"skill_id": _skill, "inputs": dict(inputs)})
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
    identity, digest = plan_trust(plan)
    return SimpleNamespace(
        host=host,
        link=link,
        calls=calls,
        registry=registry,
        runner=GraphSessionRunner(registry, link=link),
        identity=identity,
        digest=digest,
    )


def _upstream() -> dict:
    return {
        "plan_approach": {
            "endpoint_plan_path": "live/endpoint_plan.json",
            "joint_execution_plan_path": "live/joint_execution_plan.json",
            "joint_execution_plan": {"terminal_kind": "ARC"},
        },
        "bind_target": {"binding_path": "live/binding.json"},
    }


def _live_scene(
    plan,
    *,
    plan_status=None,
    reasons=(),
    observation=None,
    grounding=None,
    observation_revision=None,
) -> LiveScenePlan:
    if plan_status is not None:
        plan = replace(plan, status=str(plan_status), reasons=tuple(reasons))
    return LiveScenePlan(
        instruction=INSTRUCTION,
        scenario={"scenario_id": plan.planning_input.scene_id},
        plan=plan,
        session_context={"session_id": req.SESSION_ID},
        facts=req._facts(),
        observation_revision=(
            req.REVISION if observation_revision is None else observation_revision
        ),
        scene_id=plan.planning_input.scene_id,
        upstream=_upstream(),
        observation=observation or {"source": "carla:live_capture"},
        grounding=grounding or {"source": "automatic_target_grounding"},
    )


class _Providers:
    def __init__(self, scene: LiveScenePlan, *, outcome: str = "OK") -> None:
        self.scene = scene
        self.outcome = outcome
        self.understand_calls: list[str] = []
        self.plan_calls: list[tuple] = []

    def understand_task(self, instruction):
        self.understand_calls.append(instruction)
        return {
            "outcome": self.outcome,
            "binding_instruction": "左侧靠近出口的车位",
            "failure_reason": None if self.outcome == "OK" else "model refused",
        }

    def plan_scene(self, instruction, understanding):
        self.plan_calls.append((instruction, dict(understanding)))
        return self.scene


def _final_verify_ok(outputs):
    return {
        "outcome": "OK",
        "final_verification": {
            "status": "VERIFIED",
            "after_entry": dict(outputs.get("enter_bay") or {}),
        },
    }


def _run(
    plan,
    *,
    scene=None,
    understand_outcome="OK",
    gate_completed=True,
    final_ok=True,
    require_refinement=True,
    max_rounds=None,
    host_state="READY",
):
    scenario = _scenario(plan, host_state=host_state)
    scene = scene if scene is not None else _live_scene(plan)
    providers = _Providers(scene, outcome=understand_outcome)
    sink = ListEventSink()
    calls = {"final": 0, "gate": 0}

    def final_verify(outputs):
        calls["final"] += 1
        if not final_ok:
            return {"outcome": "FAILED", "failure_reason": "pose outside bay"}
        return _final_verify_ok(outputs)

    def completion_gate(final_verification):
        calls["gate"] += 1
        return {
            "parking_completed": bool(gate_completed),
            "status": "COMPLETED" if gate_completed else "NOT_COMPLETED",
        }

    result = run_live_pipeline(
        INSTRUCTION,
        understand_task=providers.understand_task,
        plan_scene=providers.plan_scene,
        registry=scenario.registry,
        link=scenario.link,
        runner=scenario.runner,
        after_approach=lambda _round: req._verification_evidence(
            scenario.identity, scenario.digest
        ),
        final_verify=final_verify,
        completion_gate=completion_gate,
        events=sink,
        task_id=TASK_ID,
        require_refinement=require_refinement,
        max_rounds=max_rounds,
    )
    return result, scenario, sink, providers, calls


def _events(result, name):
    return [event for event in result.events if event.name == name]


def _one(result, name):
    found = _events(result, name)
    assert found, f"missing {name}; got {[e.name for e in result.events]}"
    return found[0]


# --------------------------------------------------------------------------- #
# 1. Natural-language task enters the production pipeline
# --------------------------------------------------------------------------- #


def test_task_enters_pipeline_and_reaches_the_real_context(monkeypatch, plan):
    captured: dict = {}
    real_builder = live_pipeline.build_requirement_context

    def spy(**kwargs):
        context = real_builder(**kwargs)
        captured.update(context)
        return context

    monkeypatch.setattr(live_pipeline, "build_requirement_context", spy)
    result, scenario, _sink, providers, _calls = _run(plan)

    assert providers.understand_calls == [INSTRUCTION]
    assert providers.plan_calls and providers.plan_calls[0][0] == INSTRUCTION
    assert _one(result, "TASK_RECEIVED").data["instruction"] == INSTRUCTION
    # The instruction reaches the real requirement context as runtime evidence.
    assert captured["task"]["instruction"].value == INSTRUCTION
    assert captured["run"]["session_context"].observation_revision == req.REVISION
    assert captured["upstream"]["plan_approach"]["joint_execution_plan"].value == {
        "terminal_kind": "ARC"
    }
    # The real requirement graph completed and the gate confirmed parking.
    assert result.requirement.status == req.ProductionRequirementStatus.COMPLETED
    assert result.status == LivePipelineStatus.PARKING_COMPLETED


# --------------------------------------------------------------------------- #
# 2. Scene observation and grounding handoff
# --------------------------------------------------------------------------- #


def test_scene_observation_and_grounding_handoff(plan):
    scene = _live_scene(
        plan,
        observation={"source": "carla:live_capture", "frame": 4242, "actor": "ego"},
        grounding={
            "source": "automatic_target_grounding",
            "target_bay_id": "bay03",
            "grounding_status": "GROUNDED",
        },
    )
    result, scenario, _sink, _providers, _calls = _run(plan, scene=scene)

    observed = _one(result, "SCENE_OBSERVED")
    assert observed.data["frame"] == 4242
    assert observed.data["scene_id"] == plan.planning_input.scene_id
    assert observed.data["observation_revision"] == req.REVISION

    grounded = _one(result, "TARGET_GROUNDED")
    assert grounded.data["target_bay_id"] == "bay03"
    assert grounded.data["target_identity"]["scene_id"] == scenario.identity["scene_id"]
    assert (
        grounded.data["target_identity"]["bay_id"]
        == scenario.identity["bay_id"]
    )

    generated = _one(result, "PLAN_GENERATED")
    assert generated.status == STATUS_PRODUCTION_EXECUTABLE
    assert generated.data["plan_digest"] == scenario.digest


# --------------------------------------------------------------------------- #
# 3. Dynamic requirements + SkillGraph generation
# --------------------------------------------------------------------------- #


def test_requirements_and_graph_are_generated_from_the_plan(plan):
    result, scenario, _sink, _providers, _calls = _run(plan)

    extraction = _one(result, "REQUIREMENTS_EXTRACTED")
    capabilities = {item["capability"] for item in extraction.data["requirements"]}
    assert {"APPROACH", "ALIGNMENT", "ENTRY"} <= capabilities
    assert extraction.data["target_identity"] == {
        key: scenario.identity[key]
        for key in extraction.data["target_identity"]
    }

    graph_event = _one(result, "GRAPH_COMPOSED")
    graph = result.requirement.composition.graph
    assert graph_event.data["graph_id"] == graph.graph_id
    assert graph_event.data["graph_fingerprint"] == graph.fingerprint()
    assert graph_event.data["node_count"] == len(graph.node_ids)
    assert graph_event.data["edges"], "the generated graph must carry dependencies"
    # Every generated node names a real registered skill contract.
    for node in graph_event.data["nodes"]:
        assert scenario.registry.get(node["skill_id"]).skill_id == node["skill_id"]
        assert node["skill_version"]
    assert _events(result, "SKILL_SELECTED")


def test_graph_structure_is_dynamic_not_hardcoded(plan):
    with_refinement, _s1, _k1, _p1, _c1 = _run(plan, require_refinement=True)
    without_refinement, _s2, _k2, _p2, _c2 = _run(plan, require_refinement=False)

    def node_skills(result):
        return {
            node["skill_id"]
            for node in _one(result, "GRAPH_COMPOSED").data["nodes"]
        }

    assert req.REFINEMENT in node_skills(with_refinement)
    assert req.REFINEMENT not in node_skills(without_refinement)
    assert (
        _one(with_refinement, "GRAPH_COMPOSED").data["graph_fingerprint"]
        != _one(without_refinement, "GRAPH_COMPOSED").data["graph_fingerprint"]
    )


# --------------------------------------------------------------------------- #
# 4. Parameter provenance and identity propagation
# --------------------------------------------------------------------------- #


def test_parameter_provenance_and_identity(plan):
    result, scenario, _sink, _providers, _calls = _run(plan)

    instantiated = _events(result, "PARAMETERS_INSTANTIATED")
    assert instantiated
    for event in instantiated:
        assert event.data["target_identity"] == scenario.identity
        assert event.data["plan_digest"] == scenario.digest
        assert event.data["parameter_sources"], "instantiation must name sources"
        for ports in event.data["parameter_sources"].values():
            for source_kind in ports.values():
                assert str(source_kind).strip()


# --------------------------------------------------------------------------- #
# 5. Production dispatch receives the generated graph
# --------------------------------------------------------------------------- #


def test_production_dispatch_receives_the_generated_graph(plan):
    result, scenario, _sink, _providers, _calls = _run(plan)

    graph = result.requirement.composition.graph
    dispatched = _events(result, "SKILL_DISPATCHED")
    assert dispatched
    for event in dispatched:
        # Each frontier is dispatched as a sub-composition of the generated
        # requirement graph, so its parent identity is the generated graph.
        assert event.data["parent_graph_id"] == graph.graph_id
        assert set(event.data["frontier"]) <= set(graph.node_ids)
    # A real transport submission happened for the dispatched frontiers.
    assert scenario.host.sent, "the Kernel host must have received requests"
    dispatched_nodes = {
        node for event in dispatched for node in event.data["frontier"]
    }
    assert dispatched_nodes == set(graph.node_ids)


# --------------------------------------------------------------------------- #
# 6. Dependency-driven execution
# --------------------------------------------------------------------------- #


def test_execution_is_dependency_driven(plan):
    result, _scenario, _sink, _providers, _calls = _run(plan)

    graph = result.requirement.composition.graph
    frontiers = [
        list(stage.frontier)
        for round_result in result.requirement.rounds
        for stage in round_result.stages
    ]
    order: dict[str, int] = {}
    for index, frontier in enumerate(frontiers):
        for node_id in frontier:
            order.setdefault(node_id, index)
    assert set(order) == set(graph.node_ids)
    # No node is dispatched before every one of its dependencies.
    for node in graph.nodes:
        for dependency in node.depends_on:
            assert order[dependency] < order[node.node_id]


# --------------------------------------------------------------------------- #
# 7. Pre-dispatch rejection when a required gate fails
# --------------------------------------------------------------------------- #


def test_inactive_kernel_session_blocks_before_dispatch(plan):
    result, scenario, _sink, _providers, calls = _run(plan, host_state="BLOCKED")

    assert result.status == LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE
    assert _one(result, "KERNEL_SESSION_CREATED").status in {"UNAVAILABLE", "BLOCKED"}
    assert not _events(result, "SKILL_DISPATCHED")
    assert not _events(result, "MOTION_AUTHORIZED")
    assert not _events(result, "PARKING_COMPLETED")
    assert result.parking_completed is False
    assert calls == {"final": 0, "gate": 0}
    # Only the session probe reached the transport; no motion was dispatched.
    assert all(
        getattr(request, "capability_id", None) != "parking.move"
        for request in scenario.host.sent
    )


def test_task_understanding_failure_stops_before_planning(plan):
    result, scenario, _sink, providers, calls = _run(
        plan, understand_outcome="REFUSED"
    )
    assert providers.understand_calls == [INSTRUCTION]
    assert providers.plan_calls == []
    assert result.status == LivePipelineStatus.TASK_UNDERSTANDING_FAILED
    assert scenario.host.sent == []
    assert calls == {"final": 0, "gate": 0}


# --------------------------------------------------------------------------- #
# 8. No Kernel motion authorization when planning is unsafe
# --------------------------------------------------------------------------- #


def test_non_executable_plan_creates_no_motion_authorization(plan):
    blocked = _live_scene(
        plan,
        plan_status=STATUS_BLOCKED,
        reasons=("measured obstacle intersects the bay03 Entry swept region",),
    )
    result, scenario, _sink, _providers, calls = _run(plan, scene=blocked)

    assert result.status == LivePipelineStatus.PLAN_NOT_EXECUTABLE
    assert _one(result, "PLAN_GENERATED").status == STATUS_BLOCKED
    assert not _events(result, "SKILL_DISPATCHED")
    assert not _events(result, "MOTION_AUTHORIZED")
    assert not _events(result, "PARKING_COMPLETED")
    assert scenario.host.sent == []
    assert calls["gate"] == 0
    assert result.parking_completed is False
    assert "measured obstacle" in " ".join(result.reasons)


# --------------------------------------------------------------------------- #
# 9. Real feedback propagation
# --------------------------------------------------------------------------- #


def test_execution_feedback_and_motion_authorization_are_propagated(plan):
    result, _scenario, _sink, _providers, _calls = _run(plan)

    feedback = _events(result, "EXECUTION_FEEDBACK")
    assert feedback
    states = {event.data["state"] for event in feedback}
    assert "COMPLETED" in states
    assert any(
        event.data["skill_id"] in req.MOTION_SKILLS for event in feedback
    )

    authorized = _events(result, "MOTION_AUTHORIZED")
    assert authorized, "Kernel-dispatched motion must surface authorization evidence"
    for event in authorized:
        assert event.data["skill_id"] in req.MOTION_SKILLS
        assert event.data["kernel"], "motion authorization needs Kernel evidence"
    # Kernel session creation is observable and precedes dispatch.
    names = [event.name for event in result.events]
    assert names.index("KERNEL_SESSION_CREATED") < names.index("SKILL_DISPATCHED")


# --------------------------------------------------------------------------- #
# 10. Completion only through ParkingCompletionGate
# --------------------------------------------------------------------------- #


def test_parking_completed_only_when_gate_confirms(plan):
    result, _scenario, _sink, _providers, calls = _run(plan, gate_completed=True)

    assert result.requirement.status == req.ProductionRequirementStatus.COMPLETED
    assert calls == {"final": 1, "gate": 1}
    assert result.parking_completed is True
    assert result.status == LivePipelineStatus.PARKING_COMPLETED
    assert _one(result, "PARKING_COMPLETED").data["parking_completed"] is True
    # The requirement graph itself never claims completion.
    assert result.requirement.parking_completed is False


def test_gate_refusal_is_not_reported_as_completion(plan):
    result, _scenario, _sink, _providers, calls = _run(plan, gate_completed=False)

    assert result.requirement.status == req.ProductionRequirementStatus.COMPLETED
    assert calls == {"final": 1, "gate": 1}
    assert result.parking_completed is False
    assert result.status == LivePipelineStatus.COMPLETED_NOT_PARKED
    assert not _events(result, "PARKING_COMPLETED")
    assert result.requirement.parking_completed is False


def test_final_verification_failure_blocks_the_gate(plan):
    result, _scenario, _sink, _providers, calls = _run(plan, final_ok=False)

    assert result.requirement.status == req.ProductionRequirementStatus.COMPLETED
    assert result.status == LivePipelineStatus.FINAL_VERIFICATION_FAILED
    assert calls == {"final": 1, "gate": 0}
    assert result.parking_completed is False
    assert not _events(result, "PARKING_COMPLETED")


# --------------------------------------------------------------------------- #
# CAP-15-DEMO-01-02 small fixes
# --------------------------------------------------------------------------- #


def test_parameters_event_precedes_dispatch_event(plan):
    result, _scenario, _sink, _providers, _calls = _run(plan)

    names = [event.name for event in result.events]
    assert "PARAMETERS_INSTANTIATED" in names
    assert "SKILL_DISPATCHED" in names
    assert names.index("PARAMETERS_INSTANTIATED") < names.index("SKILL_DISPATCHED")


def test_missing_session_state_blocks_before_dispatch(monkeypatch, plan):
    # A Kernel session record without a session_state must be refused by the
    # early pipeline check, not left for a downstream stage to reject.
    monkeypatch.setattr(
        "vln.skills.kernel_dispatch.KernelSessionLink.session_get",
        lambda self, request_id=None: {"context_revision": req.REVISION},
    )
    result, _scenario, _sink, _providers, calls = _run(plan)

    assert result.status == LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE
    assert "KERNEL_SESSION_STATE_MISSING" in result.reasons
    assert not _events(result, "SKILL_DISPATCHED")
    assert not _events(result, "MOTION_AUTHORIZED")
    assert result.parking_completed is False
    assert calls == {"final": 0, "gate": 0}