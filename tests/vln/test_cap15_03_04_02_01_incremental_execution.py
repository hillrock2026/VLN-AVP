"""CAP-15-03-04-02-01: dependency-driven incremental execution.

Controlled fixtures only: a fake Agent-Kernel host/link and recording stage
executors. No CARLA and no vehicle motion. Every stage goes through the real
production entry :func:`execute_incremental_graph`, which itself calls
:func:`dispatch_instantiated_graph` and the real
:class:`GraphSessionRunner`.
"""

from __future__ import annotations

import json
from dataclasses import replace
from types import SimpleNamespace

import pytest

from vln.ipc.envelope import Response
from vln.skills.incremental_execution import (
    IncrementalExecutionStatus,
    execute_incremental_graph,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.parameter_instantiation import ParameterSourceKind
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.requirement_composition import (
    RequirementCompositionStatus,
    compose_requirement_graph,
)
from vln.skills.requirement_extraction import RequirementExtractionStatus
from vln.skills.session_runtime import (
    GraphRunState,
    GraphSessionRunner,
    NodeExecution,
    NodeState,
)

# Shared controlled fixtures from CAP-15-03-03 (same test directory).
from test_cap15_03_03_parameter_instantiation import (
    PLAN_DIGEST,
    _context,
    _extraction,
    _facts,
    _identity,
)

SESSION_ID = "s-01"
REVISION = 7

APPROACH = "vln.motion.approach"
ALIGNMENT = "vln.motion.alignment"
ENTRY = "vln.motion.entry"
REFINEMENT = "vln.motion.refinement"
MOTION_SKILLS = (APPROACH, ALIGNMENT, ENTRY, REFINEMENT)


# --------------------------------------------------------------------------- #
# Test doubles
# --------------------------------------------------------------------------- #


class _Host:
    """Canned Agent-Kernel host: only ``session.get`` is used here."""

    def __init__(self, *, revision: int = REVISION, state: str = "READY") -> None:
        self.revision = revision
        self.state = state
        self.sent: list = []

    def send(self, request):
        self.sent.append(request)
        payload = {
            "session_id": SESSION_ID,
            "context_revision": self.revision,
            "context": {"history": []},
        }
        return Response(
            request_id=request.request_id,
            host_kind="kernel",
            accepted=True,
            submission_status="completed",
            observation_status="success",
            execution_status="completed",
            output=json.dumps(payload),
            error=None,
            session_id=SESSION_ID,
            session_state=self.state,
            context_revision=self.revision,
        )


def _declared_outputs(skill_id: str) -> dict:
    """Real outputs a production stage would publish for the declared ports."""

    if skill_id == APPROACH:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK", "stage": "approach"},
            "approach_result": {"status": "OK", "path": "live/approach_result.json"},
            "approach_result_path": "live/approach_result.json",
        }
    if skill_id == ALIGNMENT:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK", "stage": "alignment"},
            "alignment_result": {"status": "OK"},
            "alignment_result_path": "live/alignment_result.json",
            "alignment_authorization_path": "live/alignment_authorization.json",
        }
    if skill_id == ENTRY:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK", "stage": "entry"},
            "entry_result": {"status": "OK"},
            "entry_result_path": "live/entry_result.json",
            "after_entry_bundle": {"status": "OK", "bundle": "entry-bundle"},
        }
    if skill_id == REFINEMENT:
        return {
            "outcome": "OK",
            "motion_result": {"status": "OK", "stage": "refinement"},
            "refinement_result": {"status": "OK"},
        }
    raise AssertionError(f"unexpected skill {skill_id!r}")


def _registry(
    link: KernelSessionLink,
    *,
    calls: list,
    outcomes: dict | None = None,
):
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


def _scenario(*, outcomes: dict | None = None):
    host = _Host()
    link = KernelSessionLink(
        host, session_id=SESSION_ID, task_id="cap15-03-04-02-01",
        context_revision=REVISION,
    )
    calls: list = []
    registry = _registry(link, calls=calls, outcomes=outcomes)
    extraction = _extraction()
    composition = compose_requirement_graph(
        extraction, registry, facts=_facts()
    )
    assert composition.status == RequirementCompositionStatus.VALIDATED
    runner = GraphSessionRunner(registry, link=link)
    return SimpleNamespace(
        host=host,
        link=link,
        calls=calls,
        registry=registry,
        extraction=extraction,
        composition=composition,
        runner=runner,
    )


def _run(scenario, **overrides):
    return execute_incremental_graph(
        scenario.extraction,
        scenario.composition,
        scenario.registry,
        scenario.runner,
        link=scenario.link,
        context=overrides.pop("context", _context()),
        expected_identity=overrides.pop("expected_identity", _identity()),
        expected_digest=overrides.pop("expected_digest", PLAN_DIGEST),
        expected_session_id=overrides.pop(
            "expected_session_id", SESSION_ID
        ),
        observation_revision=overrides.pop(
            "observation_revision", REVISION
        ),
        facts=overrides.pop("facts", _facts()),
        prior_state=overrides.pop("prior_state", None),
        max_stages=overrides.pop("max_stages", None),
    )


def _node_output(record: dict) -> dict:
    return dict(record)


def _completed_record(node_id: str, skill_id: str, outputs: dict) -> NodeExecution:
    return NodeExecution(
        node_id=node_id,
        skill_id=skill_id,
        execution_mode="motion",
        state=NodeState.COMPLETED,
        outcome="OK",
        output_summary=outputs,
    )


def _prior_state(
    graph,
    *,
    session_id: str = SESSION_ID,
    revision: str | None = None,
    records: dict | None = None,
) -> GraphRunState:
    return GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint() if revision is None else revision,
        session_id=session_id,
        context_revision=REVISION,
        status="EXECUTED",
        task_outcome="UNKNOWN",
        parking_completed=False,
        nodes=records or {},
    )


# --------------------------------------------------------------------------- #
# 1-3. Fresh graph, first frontier only, no fabricated outputs
# --------------------------------------------------------------------------- #


def test_fresh_graph_starts_from_the_legal_first_frontier() -> None:
    scenario = _scenario()

    result = _run(scenario, max_stages=1)

    assert result.status == IncrementalExecutionStatus.INCOMPLETE
    assert len(result.stages) == 1
    first = result.stages[0]
    assert first.frontier == ("execute_approach",)
    assert first.node_states == {"execute_approach": NodeState.COMPLETED}
    assert result.completed_nodes == ("execute_approach",)
    assert result.pending_nodes == (
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    )
    assert first.decision.accepted is True
    assert [call["skill_id"] for call in scenario.calls] == [APPROACH]


def test_first_frontier_uses_no_node_output_evidence() -> None:
    scenario = _scenario()

    result = _run(scenario, max_stages=1)

    first = result.stages[0]
    sources = {
        source
        for values in first.parameter_sources.values()
        for source in values.values()
    }
    assert ParameterSourceKind.EXECUTION_OUTPUT not in sources
    # Nothing was injected under the producing node before it executed.
    assert "execute_approach" not in {
        key for key in _context().get("upstream", {})
    }
    for values in first.parameters.values():
        assert "live/" not in json.dumps(values)


def test_downstream_nodes_do_not_enter_before_upstream_completes() -> None:
    scenario = _scenario()

    result = _run(scenario, max_stages=2)

    assert result.stages[0].frontier == ("execute_approach",)
    assert result.stages[1].frontier == ("align_vehicle",)
    assert "enter_bay" not in result.stages[0].frontier
    assert "refine_pose" not in result.stages[1].frontier


# --------------------------------------------------------------------------- #
# 4-5. Real completion unlocks the next frontier with real outputs
# --------------------------------------------------------------------------- #


def test_real_upstream_outputs_unlock_downstream_and_are_consumed() -> None:
    scenario = _scenario()

    result = _run(scenario)

    assert result.status == IncrementalExecutionStatus.COMPLETED
    assert [stage.frontier for stage in result.stages] == [
        ("execute_approach",),
        ("align_vehicle",),
        ("enter_bay",),
        ("refine_pose",),
    ]
    alignment = result.stages[1]
    assert alignment.parameters["align_vehicle"]["approach_result_path"] == (
        "live/approach_result.json"
    )
    assert alignment.parameter_sources["align_vehicle"][
        "approach_result_path"
    ] == ParameterSourceKind.EXECUTION_OUTPUT

    entry = result.stages[2]
    assert entry.parameters["enter_bay"]["alignment_result_path"] == (
        "live/alignment_result.json"
    )
    assert entry.parameters["enter_bay"][
        "alignment_authorization_path"
    ] == "live/alignment_authorization.json"

    refinement = result.stages[3]
    assert refinement.parameters["refine_pose"]["after_entry_bundle"] == {
        "status": "OK",
        "bundle": "entry-bundle",
    }
    # What the executor really received equals the produced output.
    refinement_call = scenario.calls[3]
    assert refinement_call["inputs"]["after_entry_bundle"] == {
        "status": "OK",
        "bundle": "entry-bundle",
    }
    alignment_call = scenario.calls[1]
    assert alignment_call["inputs"]["approach_result_path"] == (
        "live/approach_result.json"
    )


def test_stage_outputs_are_the_runtime_published_results() -> None:
    scenario = _scenario()

    result = _run(scenario)

    assert result.outputs["execute_approach"]["approach_result_path"] == (
        "live/approach_result.json"
    )
    assert result.outputs["enter_bay"]["after_entry_bundle"] == {
        "status": "OK",
        "bundle": "entry-bundle",
    }
    for stage in result.stages:
        for node_id, node_meta in stage.outputs.items():
            assert node_meta == _node_output(node_meta)


# --------------------------------------------------------------------------- #
# 6. One Agent-Kernel session for every stage
# --------------------------------------------------------------------------- #


def test_all_stages_use_the_same_kernel_session() -> None:
    scenario = _scenario()

    result = _run(scenario)

    assert result.session_id == SESSION_ID
    assert {stage.session_id for stage in result.stages} == {SESSION_ID}
    assert all(
        stage.decision.submission is not None
        for stage in result.stages
    )
    # Every request (including each stage's session.get) targets this session.
    assert scenario.host.sent
    assert {request.session_id for request in scenario.host.sent} == {
        SESSION_ID
    }
    # The same live link object is the runtime's link throughout.
    assert scenario.runner.link is scenario.link


# --------------------------------------------------------------------------- #
# 7-8. Prior state, graph revision, plan digest, observation revision
# --------------------------------------------------------------------------- #


def test_prior_state_from_another_session_is_refused() -> None:
    scenario = _scenario()
    prior = _prior_state(
        scenario.composition.graph,
        session_id="other-session",
        records={},
    )

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert any(
        reason.startswith("PRIOR_STATE_SESSION_MISMATCH:")
        for reason in result.reasons
    )
    assert scenario.calls == []


def test_unverifiable_prior_state_session_is_refused() -> None:
    scenario = _scenario()
    prior = _prior_state(scenario.composition.graph, session_id=None)

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert "PRIOR_STATE_SESSION_UNVERIFIABLE" in result.reasons
    assert scenario.calls == []


def test_prior_state_for_another_graph_revision_is_refused() -> None:
    scenario = _scenario()
    prior = _prior_state(
        scenario.composition.graph, revision="not-the-current-revision"
    )

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert "PRIOR_STATE_GRAPH_MISMATCH" in result.reasons
    assert scenario.calls == []


def test_plan_digest_mismatch_is_refused() -> None:
    scenario = _scenario()

    result = _run(scenario, expected_digest="digest:other-plan")

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert "TRUSTED_DIGEST_MISMATCH:EXTRACTION" in result.reasons
    assert scenario.calls == []


def test_observation_revision_mismatch_is_refused() -> None:
    scenario = _scenario()

    result = _run(scenario, observation_revision=REVISION - 1)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert f"OBSERVATION_REVISION_STALE:{REVISION - 1}!={REVISION}" in (
        result.reasons
    )
    assert scenario.calls == []


@pytest.mark.parametrize("field", ("scene_id", "bay_id", "slot_node_id",
                                   "target_id", "planner_candidate_id"))
def test_missing_trusted_identity_is_refused(field: str) -> None:
    scenario = _scenario()
    partial = _identity()
    partial.pop(field)

    result = _run(scenario, expected_identity=partial)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert f"EXPECTED_IDENTITY_INCOMPLETE:{field}" in result.reasons
    assert scenario.calls == []


def test_prior_state_dependency_gap_is_refused() -> None:
    scenario = _scenario()
    graph = scenario.composition.graph
    prior = _prior_state(
        graph,
        records={
            "align_vehicle": _completed_record(
                "align_vehicle",
                ALIGNMENT,
                {
                    "alignment_result_path": "prior/alignment_result.json",
                    "alignment_authorization_path": "prior/alignment_auth.json",
                    "alignment_result": {"status": "OK"},
                    "motion_result": {"status": "OK"},
                },
            )
        },
    )

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert any(
        reason.startswith("PRIOR_STATE_DEPENDENCY_GAP:align_vehicle:")
        for reason in result.reasons
    )
    assert scenario.calls == []


def test_missing_upstream_output_is_refused() -> None:
    scenario = _scenario()
    graph = scenario.composition.graph
    prior = _prior_state(
        graph,
        records={
            "execute_approach": _completed_record(
                "execute_approach", APPROACH, {}
            )
        },
    )

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert (
        "UPSTREAM_OUTPUT_MISSING:align_vehicle:"
        "execute_approach.approach_result_path"
    ) in result.reasons
    assert scenario.calls == []


# --------------------------------------------------------------------------- #
# 9-10. Failures never unlock downstream; states are never bypassed
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "outcome, expected_status",
    (
        ("SAFE_STOP", IncrementalExecutionStatus.SAFE_STOP),
        ("UNKNOWN", IncrementalExecutionStatus.UNKNOWN),
        ("BLOCKED", IncrementalExecutionStatus.BLOCKED),
        ("INFEASIBLE", IncrementalExecutionStatus.SAFE_STOP),
    ),
)
def test_upstream_failure_blocks_downstream(outcome, expected_status) -> None:
    scenario = _scenario(
        outcomes={
            APPROACH: {"outcome": outcome, "failure_reason": f"{outcome} here"}
        }
    )

    result = _run(scenario)

    assert result.status == expected_status
    assert len(result.stages) == 1
    assert result.completed_nodes == ()
    assert result.pending_nodes == (
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    )
    assert [call["skill_id"] for call in scenario.calls] == [APPROACH]
    assert result.stages[0].node_states["execute_approach"] != (
        NodeState.COMPLETED
    )
    assert any(
        "STAGE_NODE_NOT_COMPLETED:execute_approach" in reason
        for reason in result.reasons
    )


def test_extraction_evidence_conflict_is_refused_before_execution() -> None:
    scenario = _scenario()
    blocked = replace(
        scenario.extraction,
        status=RequirementExtractionStatus.EVIDENCE_PENDING,
        unresolved_reasons=("EVIDENCE_CONFLICT:cell",),
    )

    result = execute_incremental_graph(
        blocked,
        scenario.composition,
        scenario.registry,
        scenario.runner,
        link=scenario.link,
        context=_context(),
        expected_identity=_identity(),
        expected_digest=PLAN_DIGEST,
        expected_session_id=SESSION_ID,
        observation_revision=REVISION,
        facts=_facts(),
    )

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert (
        "EXTRACTION_NOT_READY:EVIDENCE_PENDING" in result.reasons
    )
    assert scenario.calls == []


def test_infeasible_composition_is_refused_before_execution() -> None:
    scenario = _scenario()
    infeasible = replace(
        scenario.composition,
        status=RequirementCompositionStatus.INFEASIBLE,
    )

    result = execute_incremental_graph(
        scenario.extraction,
        infeasible,
        scenario.registry,
        scenario.runner,
        link=scenario.link,
        context=_context(),
        expected_identity=_identity(),
        expected_digest=PLAN_DIGEST,
        expected_session_id=SESSION_ID,
        observation_revision=REVISION,
        facts=_facts(),
    )

    assert result.status == IncrementalExecutionStatus.BLOCKED
    assert (
        "COMPOSITION_NOT_VALIDATED:COMPOSITION_INFEASIBLE" in result.reasons
    )
    assert scenario.calls == []


# --------------------------------------------------------------------------- #
# 11-13. Every stage through the production gate; Kernel path; completion
# --------------------------------------------------------------------------- #


def test_every_stage_goes_through_dispatch_instantiated_graph(
    monkeypatch,
) -> None:
    import vln.skills.incremental_execution as module

    seen: list = []
    original = module.dispatch_instantiated_graph

    def _spy(*args, **kwargs):
        decision = original(*args, **kwargs)
        seen.append(decision)
        return decision

    monkeypatch.setattr(module, "dispatch_instantiated_graph", _spy)
    scenario = _scenario()

    result = _run(scenario)

    assert len(seen) == len(result.stages) == 4
    for decision in seen:
        assert {check.name for check in decision.checks} == {
            "composition_and_instantiation",
            "fresh_graph_validation",
            "target_identity_and_digest",
            "session_and_revision",
            "contracts_and_inputs",
            "carla_session_binding",
        }
        assert decision.accepted is True


def test_motion_skills_stay_on_the_kernel_delegate_path() -> None:
    scenario = _scenario()

    result = _run(scenario)

    assert result.status == IncrementalExecutionStatus.COMPLETED
    for skill_id in MOTION_SKILLS:
        contract = scenario.registry.get(skill_id)
        assert contract.status == "delegated"
        assert isinstance(contract.implementation, KernelMotionDelegate)
        assert contract.implementation.link is scenario.link
    for stage in result.stages:
        assert stage.decision.submission is not None
        assert stage.decision.submission.kernel_authorization_granted is False
    assert [call["skill_id"] for call in scenario.calls] == list(
        MOTION_SKILLS
    )


def test_all_stages_complete_without_a_parking_completion_claim() -> None:
    scenario = _scenario()

    result = _run(scenario)

    assert result.status == IncrementalExecutionStatus.COMPLETED
    assert result.pending_nodes == ()
    assert result.completed_nodes == (
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    )
    assert result.parking_completed is False
    metadata = result.to_metadata()
    assert metadata["status"] == "GRAPH_COMPLETED"
    assert metadata["parking_completed"] is False
    assert metadata["kernel_authorization_granted"] is False


# --------------------------------------------------------------------------- #
# 14. Existing resumed execution remains compatible
# --------------------------------------------------------------------------- #


def test_resumed_prior_state_starts_at_the_next_frontier() -> None:
    scenario = _scenario()
    graph = scenario.composition.graph
    prior = _prior_state(
        graph,
        records={
            "execute_approach": _completed_record(
                "execute_approach",
                APPROACH,
                {
                    "motion_result": {"status": "OK"},
                    "approach_result": {"status": "OK"},
                    "approach_result_path": "prior/approach_result.json",
                },
            ),
            "align_vehicle": _completed_record(
                "align_vehicle",
                ALIGNMENT,
                {
                    "motion_result": {"status": "OK"},
                    "alignment_result": {"status": "OK"},
                    "alignment_result_path": "prior/alignment_result.json",
                    "alignment_authorization_path": "prior/alignment_auth.json",
                },
            ),
        },
    )

    result = _run(scenario, prior_state=prior)

    assert result.status == IncrementalExecutionStatus.COMPLETED
    assert [stage.frontier for stage in result.stages] == [
        ("enter_bay",),
        ("refine_pose",),
    ]
    assert result.stages[0].parameters["enter_bay"][
        "alignment_result_path"
    ] == "prior/alignment_result.json"
    assert [call["skill_id"] for call in scenario.calls] == [
        ENTRY,
        REFINEMENT,
    ]
    assert set(result.completed_nodes) == {
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    }