"""CAP-15-03-04-02-02: production requirement graph execution.

Controlled Agent-Kernel session and recording production-stage executors; the
plan comes from the deterministic real production planner (see the adaptation
test module). Every motion stage runs through
``execute_production_requirement_graph`` -> ``execute_incremental_graph`` ->
``dispatch_instantiated_graph`` -> ``GraphSessionRunner``.
"""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from vln.ipc.envelope import Response
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.parameter_instantiation import (
    ParameterEvidence,
    ParameterSourceKind,
)
from vln.skills.requirement_extraction import PlannerRequirementEvidence
from vln.skills.production_requirement_execution import (
    ProductionRequirementStatus,
    ProductionStageStop,
    build_requirement_context,
    execute_production_requirement_graph,
    plan_trust,
    upstream_evidence,
)
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner

# Real planner output built by the adaptation test module.
import test_cap15_03_04_02_02_production_entry_adaptation as adapt
from vln.carla.production_entry_adaptation import build_production_scene_plan

SESSION_ID = "cap15-03-04-02-02-exec"
REVISION = 7
APPROACH = "vln.motion.approach"
ALIGNMENT = "vln.motion.alignment"
ENTRY = "vln.motion.entry"
REFINEMENT = "vln.motion.refinement"
MOTION_SKILLS = (APPROACH, ALIGNMENT, ENTRY, REFINEMENT)
IDENTITY = {
    "scene_id": adapt.SCENE_ID,
    "bay_id": "bay03",
    "slot_node_id": "park_slot",
    "target_id": "bay03",
    "planner_candidate_id": "",  # filled from the real plan below
}


class _Host:
    def __init__(self, *, state: str = "READY") -> None:
        self.state = state
        self.sent: list = []

    def send(self, request):
        self.sent.append(request)
        payload = {
            "session_id": SESSION_ID,
            "context_revision": REVISION,
            "context": {"history": []},
        }
        return Response(
            request_id=request.request_id,
            host_kind="kernel",
            accepted=self.state == "READY",
            submission_status="completed",
            observation_status="success",
            execution_status="completed",
            output=json.dumps(payload),
            error=None,
            session_id=SESSION_ID,
            session_state=self.state,
            context_revision=REVISION,
        )


def _plan():
    return build_production_scene_plan(
        adapt._adapter_result(adapt._real_joint_plan()),
        adapt._profile(),
        adapt._target(),
        adapt._start(),
        adapt._grid(),
        scene_id=adapt.SCENE_ID,
        task_id=adapt.TASK_ID,
    )


@pytest.fixture(scope="module")
def plan():
    return _plan()


@pytest.fixture(scope="module")
def trust(plan):
    identity, digest = plan_trust(plan)
    return identity, digest


def _declared_outputs(skill_id: str) -> dict:
    if skill_id == APPROACH:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK"},
            "approach_result": {"status": "OK", "task_status": "APPROACH_COMPLETED"},
            "approach_result_path": "live/approach_result.json",
        }
    if skill_id == ALIGNMENT:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK"},
            "alignment_result": {"status": "OK"},
            "alignment_result_path": "live/alignment_result.json",
            "alignment_authorization_path": "live/alignment_authorization.json",
        }
    if skill_id == ENTRY:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK"},
            "entry_result": {"status": "OK"},
            "entry_result_path": "live/entry_result.json",
            "after_entry_bundle": {"status": "OK", "bundle": "entry"},
        }
    if skill_id == REFINEMENT:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK"},
            "refinement_result": {"status": "OK"},
        }
    raise AssertionError(skill_id)


def _registry(link, *, calls: list, outcomes: dict | None = None):
    registry = build_production_registry()
    delegates = {}
    for skill_id in MOTION_SKILLS:

        def _stage(inputs, _skill=skill_id):
            calls.append({"skill_id": _skill, "inputs": dict(inputs)})
            result = _declared_outputs(_skill)
            if outcomes and _skill in outcomes:
                result = {**result, **outcomes[_skill]}
            return result

        delegates[skill_id] = KernelMotionDelegate(
            link, _stage, stage_name=skill_id
        )
    attach_stage_executors(registry, delegates)
    return registry


def _context(
    identity: dict,
    digest: str,
    *,
    session_id: str = SESSION_ID,
    revision: int = REVISION,
    identity_override: dict | None = None,
    digest_override: str | None = None,
) -> dict:
    evidence_identity = identity if identity_override is None else identity_override
    evidence_digest = digest if digest_override is None else digest_override

    def ev(value, kind, *, type_name=None, with_identity=True):
        return ParameterEvidence(
            value=value,
            source_kind=kind,
            source="test:production",
            evidence_ref="test:production",
            target_identity=dict(evidence_identity) if with_identity else {},
            plan_digest=evidence_digest if with_identity else "",
            observation_revision=None if with_identity else revision,
            type_name=type_name,
        )

    return {
        "runtime_mode": "production_execution",
        "run": {
            "session_context": ParameterEvidence(
                value={"session_id": session_id},
                source_kind=ParameterSourceKind.SESSION_OBSERVATION,
                source="test:session",
                evidence_ref="test:session",
                observation_revision=revision,
            )
        },
        "task": {
            "instruction": ParameterEvidence(
                value="park in the bound bay",
                source_kind=ParameterSourceKind.RUNTIME_QUERY,
                source="test:session",
                evidence_ref="test:session",
                observation_revision=revision,
            )
        },
        "scene": {
            "scenario": ParameterEvidence(
                value={"scenario_id": adapt.SCENE_ID},
                source_kind=ParameterSourceKind.RUNTIME_QUERY,
                source="test:session",
                evidence_ref="test:session",
                observation_revision=revision,
                type_name="object",
            )
        },
        "upstream": {
            "plan_approach": {
                "endpoint_plan_path": ev(
                    "live/endpoint_plan.json", ParameterSourceKind.PLANNER_OUTPUT
                ),
                "joint_execution_plan_path": ev(
                    "live/joint_execution_plan.json",
                    ParameterSourceKind.PLANNER_OUTPUT,
                ),
                "joint_execution_plan": ev(
                    {"terminal_kind": "ARC"},
                    ParameterSourceKind.PLANNER_OUTPUT,
                    type_name="object",
                ),
            },
            "bind_target": {
                "binding_path": ev(
                    "live/binding.json", ParameterSourceKind.EXECUTION_OUTPUT
                )
            },
        },
    }


def _verification_evidence(identity, digest) -> dict:
    return {
        "upstream": upstream_evidence(
            "verify_target_occupancy",
            {
                "verification_path": "live/verification.json",
                "entry_authorization_path": "live/entry_authorization.json",
            },
            identity=identity,
            digest=digest,
        )
    }


def _facts() -> dict[str, str]:
    return {
        "carla_session": "SATISFIED",
        "vehicle_stopped": "SATISFIED",
        "occupancy_grid_available": "SATISFIED",
    }


def _scenario(plan, *, outcomes=None, host_state="READY", calls=None):
    host = _Host(state=host_state)
    link = KernelSessionLink(
        host,
        session_id=SESSION_ID,
        task_id="cap15-03-04-02-02",
        context_revision=REVISION,
    )
    calls = [] if calls is None else calls
    registry = _registry(link, calls=calls, outcomes=outcomes)
    runner = GraphSessionRunner(registry, link=link)
    identity, digest = plan_trust(plan)
    return SimpleNamespace(
        host=host,
        link=link,
        calls=calls,
        registry=registry,
        runner=runner,
        identity=identity,
        digest=digest,
    )


def _run(scenario, plan, **overrides):
    hook_calls = []
    hook = overrides.pop("after_approach", None)
    if hook is None:

        def hook(_result):
            hook_calls.append(1)
            return _verification_evidence(scenario.identity, scenario.digest)

    result = execute_production_requirement_graph(
        plan,
        scenario.registry,
        scenario.runner,
        link=scenario.link,
        context=overrides.pop(
            "context", _context(scenario.identity, scenario.digest)
        ),
        facts=overrides.pop("facts", _facts()),
        planner_evidence=overrides.pop(
            "planner_evidence",
            PlannerRequirementEvidence(require_refinement=True),
        ),
        prior_state=overrides.pop("prior_state", None),
        after_approach=hook,
    )
    return result, hook_calls


# --------------------------------------------------------------------------- #
# 1. Full chain
# --------------------------------------------------------------------------- #


def test_real_plan_completes_the_requirement_graph_in_one_session(plan) -> None:
    scenario = _scenario(plan)

    result, hook_calls = _run(scenario, plan)

    assert result.status == ProductionRequirementStatus.COMPLETED
    assert result.completed_nodes == (
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    )
    assert result.pending_nodes == ()
    assert result.parking_completed is False
    assert [call["skill_id"] for call in scenario.calls] == list(MOTION_SKILLS)
    assert len(hook_calls) == 1
    assert {stage.session_id for item in result.rounds for stage in item.stages} == {
        SESSION_ID
    }
    assert {request.session_id for request in scenario.host.sent} == {SESSION_ID}
    assert scenario.runner.link is scenario.link
    expected_checks = {
        "composition_and_instantiation",
        "fresh_graph_validation",
        "target_identity_and_digest",
        "session_and_revision",
        "contracts_and_inputs",
        "carla_session_binding",
    }
    for item in result.rounds:
        for stage in item.stages:
            assert stage.decision.accepted is True
            assert expected_checks <= {
                check.name for check in stage.decision.checks
            }


def test_motion_skills_remain_kernel_delegated(plan) -> None:
    scenario = _scenario(plan)

    for skill_id in MOTION_SKILLS:
        contract = scenario.registry.get(skill_id)
        assert isinstance(contract.implementation, KernelMotionDelegate)
        assert contract.implementation.link is scenario.link


def test_first_round_does_not_use_prior_state_or_node_outputs(plan) -> None:
    scenario = _scenario(plan)

    result, _ = _run(scenario, plan)

    first = result.rounds[0]
    assert first.completed_nodes == ("execute_approach",)
    assert [stage.frontier for stage in first.stages] == [("execute_approach",)]
    sources = {
        source
        for values in first.stages[0].parameter_sources.values()
        for source in values.values()
    }
    # The first frontier binds only context evidence; no upstream node output
    # (NODE_OUTPUT/DEFERRED_CONTEXT) was produced or consumed.
    assert ParameterSourceKind.NODE_OUTPUT not in sources
    assert ParameterSourceKind.DEFERRED_CONTEXT not in sources


def test_downstream_frontiers_consume_real_upstream_outputs(plan) -> None:
    scenario = _scenario(plan)

    result, _ = _run(scenario, plan)

    alignment = result.rounds[1].stages[0]
    assert alignment.frontier == ("align_vehicle",)
    assert (
        alignment.parameters["align_vehicle"]["approach_result_path"]
        == "live/approach_result.json"
    )
    assert (
        alignment.parameter_sources["align_vehicle"]["approach_result_path"]
        == ParameterSourceKind.EXECUTION_OUTPUT
    )
    entry = result.rounds[2].stages[0]
    assert (
        entry.parameters["enter_bay"]["alignment_result_path"]
        == "live/alignment_result.json"
    )
    refinement = result.rounds[3].stages[0]
    assert refinement.parameters["refine_pose"]["after_entry_bundle"] == {
        "status": "OK",
        "bundle": "entry",
    }


def test_alignment_receives_the_real_verification_evidence(plan) -> None:
    scenario = _scenario(plan)

    _run(scenario, plan)

    alignment_inputs = scenario.calls[1]["inputs"]
    assert alignment_inputs["verification_path"] == "live/verification.json"
    assert (
        alignment_inputs["entry_authorization_path"]
        == "live/entry_authorization.json"
    )


# --------------------------------------------------------------------------- #
# 2. Fail-closed
# --------------------------------------------------------------------------- #


def test_verification_failure_stops_before_alignment(plan) -> None:
    scenario = _scenario(plan)

    def hook(_result):
        raise ProductionStageStop(
            ProductionRequirementStatus.SAFE_STOP,
            ("target verification failed",),
            details={"summary": {"stage": "TARGET_UNCONFIRMED"}},
        )

    result, _ = _run(scenario, plan, after_approach=hook)

    assert result.status == ProductionRequirementStatus.SAFE_STOP
    assert [call["skill_id"] for call in scenario.calls] == [APPROACH]
    assert result.verification["summary"] == {"stage": "TARGET_UNCONFIRMED"}


def test_upstream_motion_failure_does_not_run_downstream(plan) -> None:
    scenario = _scenario(
        plan,
        outcomes={APPROACH: {"outcome": "SAFE_STOP", "failure_reason": "blocked"}},
    )

    result, hook_calls = _run(scenario, plan)

    assert result.status in {
        ProductionRequirementStatus.SAFE_STOP,
        ProductionRequirementStatus.BLOCKED,
    }
    assert [call["skill_id"] for call in scenario.calls] == [APPROACH]
    assert hook_calls == []
    assert "align_vehicle" in result.pending_nodes


def test_identity_mismatch_in_evidence_is_refused(plan) -> None:
    scenario = _scenario(plan)
    wrong = dict(scenario.identity)
    wrong["bay_id"] = "bay11"

    result, hook_calls = _run(
        scenario,
        plan,
        context=_context(
            scenario.identity, scenario.digest, identity_override=wrong
        ),
    )

    assert result.status == ProductionRequirementStatus.BLOCKED
    assert scenario.calls == []
    assert hook_calls == []


def test_digest_mismatch_in_evidence_is_refused(plan) -> None:
    scenario = _scenario(plan)

    result, _ = _run(
        scenario,
        plan,
        context=_context(
            scenario.identity, scenario.digest, digest_override="0" * 64
        ),
    )

    assert result.status == ProductionRequirementStatus.BLOCKED
    assert scenario.calls == []


def test_session_not_ready_is_refused(plan) -> None:
    scenario = _scenario(plan, host_state="CLOSED")

    result, _ = _run(scenario, plan)

    assert result.status == ProductionRequirementStatus.BLOCKED
    assert scenario.calls == []


def test_unattached_registry_is_refused_before_execution(plan) -> None:
    host = _Host()
    link = KernelSessionLink(
        host, session_id=SESSION_ID, context_revision=REVISION
    )
    registry = build_production_registry()  # no motion delegates attached
    runner = GraphSessionRunner(registry, link=link)
    identity, digest = plan_trust(plan)

    result = execute_production_requirement_graph(
        plan,
        registry,
        runner,
        link=link,
        context=_context(identity, digest),
        facts=_facts(),
    )

    assert result.status in {
        ProductionRequirementStatus.EXTRACTION_NOT_READY,
        ProductionRequirementStatus.COMPOSITION_NOT_VALIDATED,
    }
    assert host.sent == []


def test_extraction_not_ready_is_reported(plan) -> None:
    from vln.carla.north_w6_connector_search import STATUS_UNKNOWN

    unknown_plan = build_production_scene_plan(
        adapt._adapter_result(adapt._real_joint_plan()),
        adapt._profile(),
        adapt._target(),
        adapt._start(),
        adapt._grid(STATUS_UNKNOWN),
        scene_id=adapt.SCENE_ID,
        task_id=adapt.TASK_ID,
    )
    scenario = _scenario(plan)

    result, _ = _run(scenario, unknown_plan)

    assert result.status == ProductionRequirementStatus.EXTRACTION_NOT_READY
    assert scenario.calls == []


def test_graph_completion_is_not_a_parking_completion(plan) -> None:
    scenario = _scenario(plan)

    result, _ = _run(scenario, plan)

    assert result.status == ProductionRequirementStatus.COMPLETED
    assert result.parking_completed is False
    assert result.to_metadata()["parking_completed"] is False
    assert result.to_metadata()["kernel_authorization_granted"] is False


def test_requirement_context_builder_wraps_real_evidence(trust) -> None:
    identity, digest = trust
    context = build_requirement_context(
        session_context={"session_id": SESSION_ID, "ego": object()},
        instruction="park",
        scenario={"scenario_id": adapt.SCENE_ID},
        identity=identity,
        digest=digest,
        observation_revision=REVISION,
        upstream={
            "plan_approach": {
                "endpoint_plan_path": "live/endpoint.json",
                "joint_execution_plan_path": None,
            },
            "bind_target": {"binding_path": "live/binding.json"},
        },
        reobserve_request={"scene_id": adapt.SCENE_ID},
    )
    assert context["run"]["session_context"].source_kind == (
        ParameterSourceKind.SESSION_OBSERVATION
    )
    plan_bucket = context["upstream"]["plan_approach"]
    assert "joint_execution_plan_path" not in plan_bucket
    assert plan_bucket["endpoint_plan_path"].target_identity == identity
    assert plan_bucket["endpoint_plan_path"].plan_digest == digest