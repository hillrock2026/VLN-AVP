"""CAP-15-03-04-01: pre-dispatch integration of an instantiated graph.

These are controlled-fixture tests of the production entry
:func:`vln.skills.production_dispatch.dispatch_instantiated_graph`. They use a
fake Agent-Kernel host/link (never CARLA) and a recording runtime; the motion
contracts carry real :class:`KernelMotionDelegate` executors, so the dispatch
hand-off is the existing runtime path and no vehicle is moved.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from types import SimpleNamespace

import pytest

from vln.ipc.envelope import Response
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.parameter_instantiation import (
    IDENTITY_FIELDS,
    InstantiationStatus,
    ParameterEvidence,
    instantiate_requirement_graph,
)
from vln.skills.production_dispatch import dispatch_instantiated_graph
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import (
    GraphRunState,
    NodeExecution,
    NodeState,
)

# Shared controlled fixtures from CAP-15-03-03 (same test directory).
from test_cap15_03_03_parameter_instantiation import (
    PLAN_DIGEST,
    _composition,
    _context,
    _facts,
    _identity,
    _node_outputs,
)

_MOTION_SKILLS = (
    "vln.motion.approach",
    "vln.motion.alignment",
    "vln.motion.entry",
    "vln.motion.refinement",
)

_SESSION_ID = "s-01"
_REVISION = 7


# --------------------------------------------------------------------------- #
# Test doubles
# --------------------------------------------------------------------------- #


class _HostClient:
    """Canned Agent-Kernel host: everything except session.get is unused here."""

    def __init__(
        self,
        *,
        session_id: str = _SESSION_ID,
        revision: int = _REVISION,
        state: str = "READY",
        accepted: bool = True,
    ) -> None:
        self.session_id = session_id
        self.revision = revision
        self.state = state
        self.accepted = accepted
        self.sent: list = []

    def send(self, request):
        self.sent.append(request)
        payload = {
            "session_id": self.session_id,
            "context_revision": self.revision,
            "context": {"history": []},
        }
        return Response(
            request_id=request.request_id,
            host_kind="kernel",
            accepted=self.accepted,
            submission_status="completed" if self.accepted else "failed",
            observation_status="success" if self.accepted else "failed",
            execution_status="completed" if self.accepted else "failed",
            output=json.dumps(payload),
            error=None if self.accepted else {"code": "session-closed"},
            session_id=self.session_id,
            session_state=self.state,
            context_revision=self.revision,
        )


class _RecordingRuntime:
    """Duck-typed GraphSessionRunner: records the hand-off, runs nothing."""

    def __init__(self, link: KernelSessionLink) -> None:
        self.link = link
        self.executors: dict = {}
        self.calls: list = []

    def run(self, graph, validation, context, *, prior_state=None):
        self.calls.append(
            {
                "graph": graph,
                "validation": validation,
                "context": context,
                "prior_state": prior_state,
            }
        )
        return SimpleNamespace(
            status="EXECUTED",
            task_outcome="UNKNOWN",
            parking_completed=False,
        )


class _RuntimeWithoutLink(_RecordingRuntime):
    def __init__(self) -> None:
        self.executors = {}
        self.calls = []


def _registry_with_link(link: KernelSessionLink):
    registry = build_production_registry()
    delegates = {
        skill_id: KernelMotionDelegate(
            link, lambda inputs: {"outcome": "OK"}, stage_name=skill_id
        )
        for skill_id in _MOTION_SKILLS
    }
    attach_stage_executors(registry, delegates)
    return registry


def _unwrap(value):
    if isinstance(value, ParameterEvidence):
        return _unwrap(value.value)
    if isinstance(value, dict):
        return {key: _unwrap(item) for key, item in value.items()}
    return value


def _runner_context() -> dict:
    """The dispatch context: the same production values without evidence wrappers."""

    return _unwrap(_context())


def _prior_state(
    graph,
    *,
    session_id: str = _SESSION_ID,
    revision: int = _REVISION,
    completed=("execute_approach", "align_vehicle", "enter_bay"),
) -> GraphRunState:
    nodes = {}
    for node in graph.nodes:
        done = node.node_id in completed
        nodes[node.node_id] = NodeExecution(
            node_id=node.node_id,
            skill_id=node.skill_id,
            execution_mode="motion",
            state=NodeState.COMPLETED if done else NodeState.PENDING,
            outcome="OK" if done else None,
        )
    return GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id=session_id,
        context_revision=revision,
        status="EXECUTED",
        task_outcome="UNKNOWN",
        parking_completed=False,
        nodes=nodes,
    )


@dataclass
class _Scenario:
    registry: object
    composition: object
    instantiation: object
    link: KernelSessionLink
    host: _HostClient
    runtime: _RecordingRuntime
    runner_context: dict
    prior_state: GraphRunState


def _build_scenario(
    *,
    host_revision: int = _REVISION,
    host_state: str = "READY",
    host_accepted: bool = True,
    link_session: str = _SESSION_ID,
    link_revision: int = _REVISION,
    with_prior: bool = True,
) -> _Scenario:
    host = _HostClient(
        session_id=link_session,
        revision=host_revision,
        state=host_state,
        accepted=host_accepted,
    )
    link = KernelSessionLink(
        host,
        session_id=link_session,
        task_id="cap15-03-04-01",
        context_revision=link_revision,
    )
    registry = _registry_with_link(link)
    composition = _composition(registry=registry)
    assert composition.status == "GRAPH_VALIDATED"
    instantiation = instantiate_requirement_graph(
        composition,
        registry,
        context=_context(),
        node_outputs=_node_outputs(),
    )
    assert instantiation.status == InstantiationStatus.READY_FOR_EXECUTION
    return _Scenario(
        registry=registry,
        composition=composition,
        instantiation=instantiation,
        link=link,
        host=host,
        runtime=_RecordingRuntime(link),
        runner_context=_runner_context(),
        prior_state=(
            _prior_state(composition.graph) if with_prior else None
        ),
    )


def _dispatch(scenario: _Scenario, **overrides):
    return dispatch_instantiated_graph(
        scenario.composition,
        overrides.pop("instantiation", scenario.instantiation),
        overrides.pop("registry", scenario.registry),
        overrides.pop("runtime", scenario.runtime),
        link=overrides.pop("link", scenario.link),
        context=overrides.pop("context", scenario.runner_context),
        expected_identity=overrides.pop("expected_identity", _identity()),
        expected_digest=overrides.pop("expected_digest", PLAN_DIGEST),
        expected_session_id=overrides.pop(
            "expected_session_id", scenario.link.session_id
        ),
        observation_revision=overrides.pop(
            "observation_revision", scenario.link.context_revision
        ),
        facts=overrides.pop("facts", _facts()),
        prior_state=overrides.pop("prior_state", scenario.prior_state),
        session_record=overrides.pop("session_record", None),
    )


def _forge_parameter(instantiation, node_id: str, port: str, **changes):
    nodes = []
    for node in instantiation.nodes:
        if node.node_id == node_id:
            parameters = tuple(
                replace(item, **changes) if item.port == port else item
                for item in node.parameters
            )
            node = replace(node, parameters=parameters)
        nodes.append(node)
    return replace(instantiation, nodes=tuple(nodes))


# --------------------------------------------------------------------------- #
# 1. Legal READY graph on an active session passes the production entry
# --------------------------------------------------------------------------- #


def test_ready_graph_with_active_session_is_dispatched() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario)

    assert decision.accepted is True
    assert decision.reasons == ()
    assert all(check.ok for check in decision.checks)
    assert {check.name for check in decision.checks} == {
        "composition_and_instantiation",
        "fresh_graph_validation",
        "target_identity_and_digest",
        "session_and_revision",
        "contracts_and_inputs",
        "carla_session_binding",
    }
    assert decision.submission is not None and decision.submission.accepted
    assert decision.graph_fingerprint == scenario.composition.graph.fingerprint()
    # The graph reached the existing runtime exactly once, with the fresh
    # validation result for the same content.
    assert len(scenario.runtime.calls) == 1
    call = scenario.runtime.calls[0]
    assert call["graph"] is scenario.composition.graph
    assert call["validation"] is decision.validation
    assert call["prior_state"] is scenario.prior_state
    metadata = decision.to_metadata()
    assert metadata["kernel_authorization_granted"] is False
    assert metadata["parking_completed"] is False


# --------------------------------------------------------------------------- #
# 2. Non-READY instantiation is refused before any parameter consumption
# --------------------------------------------------------------------------- #


def test_non_ready_instantiation_is_refused() -> None:
    scenario = _build_scenario()
    forged = replace(
        scenario.instantiation,
        status=InstantiationStatus.PROVENANCE_INCOMPLETE,
        provenance_validated=False,
        ready_for_execution=False,
    )

    decision = _dispatch(scenario, instantiation=forged)

    assert decision.accepted is False
    assert decision.submission is None
    assert scenario.runtime.calls == []
    assert "INSTANTIATION_NOT_READY:PROVENANCE_INCOMPLETE" in decision.reasons
    assert "INSTANTIATION_STATE_FALSE:ready_for_execution" in decision.reasons
    assert [check.name for check in decision.checks] == [
        "composition_and_instantiation"
    ]


def test_non_validated_composition_is_refused() -> None:
    scenario = _build_scenario()
    forged = replace(
        scenario.composition,
        status="PLANNER_EVIDENCE_INCOMPLETE",
        validation=None,
    )

    decision = dispatch_instantiated_graph(
        forged,
        scenario.instantiation,
        scenario.registry,
        scenario.runtime,
        link=scenario.link,
        context=scenario.runner_context,
        expected_identity=_identity(),
        expected_digest=PLAN_DIGEST,
        expected_session_id=scenario.link.session_id,
        observation_revision=scenario.link.context_revision,
        facts=_facts(),
        prior_state=scenario.prior_state,
    )

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("COMPOSITION_NOT_VALIDATED:")
        for reason in decision.reasons
    )


# --------------------------------------------------------------------------- #
# 3. Composition status is not reused as fresh validation
# --------------------------------------------------------------------------- #


def test_fresh_validation_error_blocks_dispatch() -> None:
    scenario = _build_scenario()
    assert scenario.composition.validation is not None
    assert scenario.composition.validation.ok

    broken = _registry_with_link(scenario.link)
    approach = broken.get("vln.motion.approach")
    broken.register(
        replace(
            approach,
            input_schema=tuple(
                item for item in approach.input_schema if item.name != "scenario"
            ),
        ),
        replace=True,
    )

    decision = _dispatch(scenario, registry=broken)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert decision.validation is not None and decision.validation.ok is False
    assert any(
        reason.startswith("FRESH_VALIDATION_FAILED:INPUT_UNKNOWN_PORT")
        for reason in decision.reasons
    )
    assert any(
        issue.code == "INPUT_UNKNOWN_PORT" for issue in decision.validation.issues
    )


# --------------------------------------------------------------------------- #
# 4. Five-field identity: missing or mismatched
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("field", IDENTITY_FIELDS)
def test_missing_trusted_identity_field_is_refused(field: str) -> None:
    scenario = _build_scenario()
    partial = _identity()
    partial.pop(field)

    decision = _dispatch(scenario, expected_identity=partial)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert f"EXPECTED_IDENTITY_INCOMPLETE:{field}" in decision.reasons


@pytest.mark.parametrize("field", IDENTITY_FIELDS)
def test_mismatched_trusted_identity_is_refused(field: str) -> None:
    scenario = _build_scenario()
    wrong = _identity()
    wrong[field] = "other-value"

    decision = _dispatch(scenario, expected_identity=wrong)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert f"TRUSTED_IDENTITY_MISMATCH:{field}" in decision.reasons


@pytest.mark.parametrize("field", IDENTITY_FIELDS)
def test_identity_bearing_parameter_missing_field_is_refused(field: str) -> None:
    scenario = _build_scenario()
    partial = _identity()
    partial.pop(field)
    forged = _forge_parameter(
        scenario.instantiation,
        "execute_approach",
        "endpoint_plan_path",
        target_identity=partial,
    )

    decision = _dispatch(scenario, instantiation=forged)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        f"IDENTITY_INCOMPLETE:{field}" in reason for reason in decision.reasons
    )


def test_identity_bearing_parameter_mismatch_is_refused() -> None:
    scenario = _build_scenario()
    wrong = _identity()
    wrong["bay_id"] = "other_bay"
    forged = _forge_parameter(
        scenario.instantiation,
        "execute_approach",
        "endpoint_plan_path",
        target_identity=wrong,
    )

    decision = _dispatch(scenario, instantiation=forged)

    assert decision.accepted is False
    assert any("IDENTITY_MISMATCH:bay_id" in reason for reason in decision.reasons)


# --------------------------------------------------------------------------- #
# 5. Plan digest: missing or mismatched
# --------------------------------------------------------------------------- #


def test_missing_trusted_digest_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario, expected_digest="")

    assert decision.accepted is False
    assert "EXPECTED_DIGEST_MISSING" in decision.reasons


def test_mismatched_trusted_digest_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario, expected_digest="digest:other-plan")

    assert decision.accepted is False
    assert "TRUSTED_DIGEST_MISMATCH" in decision.reasons
    assert any(
        "PARAMETER_DIGEST_MISMATCH" in reason for reason in decision.reasons
    )


def test_identity_bearing_parameter_missing_digest_is_refused() -> None:
    scenario = _build_scenario()
    forged = _forge_parameter(
        scenario.instantiation,
        "execute_approach",
        "endpoint_plan_path",
        plan_digest="",
    )

    decision = _dispatch(scenario, instantiation=forged)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        "PARAMETER_DIGEST_NOT_DECLARED" in reason for reason in decision.reasons
    )


# --------------------------------------------------------------------------- #
# 6. Session identity
# --------------------------------------------------------------------------- #


def test_expected_session_identity_mismatch_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario, expected_session_id="s-other")

    assert decision.accepted is False
    assert any(
        reason.startswith("SESSION_IDENTITY_MISMATCH:")
        for reason in decision.reasons
    )


def test_instantiation_session_evidence_mismatch_is_refused() -> None:
    scenario = _build_scenario(link_session="s-02", host_revision=_REVISION)

    # The instantiation's session evidence still says s-01.
    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert any(
        reason.startswith("SESSION_EVIDENCE_IDENTITY_MISMATCH:")
        for reason in decision.reasons
    )


# --------------------------------------------------------------------------- #
# 7. Observation revision: stale, missing, or session not active
# --------------------------------------------------------------------------- #


def test_stale_observation_revision_is_refused() -> None:
    scenario = _build_scenario(host_revision=6, link_revision=6)

    decision = _dispatch(scenario, observation_revision=7)

    assert decision.accepted is False
    assert "OBSERVATION_REVISION_STALE:7!=6" in decision.reasons


def test_missing_observation_revision_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario, observation_revision=None)

    assert decision.accepted is False
    assert "OBSERVATION_REVISION_NOT_DECLARED" in decision.reasons


def test_missing_parameter_revision_is_refused() -> None:
    scenario = _build_scenario()
    forged = _forge_parameter(
        scenario.instantiation,
        "execute_approach",
        "session_context",
        observation_revision=None,
    )

    decision = _dispatch(scenario, instantiation=forged)

    assert decision.accepted is False
    assert any(
        reason.startswith("SESSION_EVIDENCE_REVISION_MISSING:")
        for reason in decision.reasons
    )


def test_inactive_session_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(
        scenario,
        session_record={
            "accepted": False,
            "session_id": _SESSION_ID,
            "session_state": "READY",
            "context_revision": _REVISION,
        },
    )

    assert decision.accepted is False
    assert "SESSION_NOT_ACTIVE" in decision.reasons


def test_unreachable_session_is_refused() -> None:
    scenario = _build_scenario(host_accepted=False)

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert "SESSION_UNAVAILABLE:KernelDispatchError" in decision.reasons


def test_session_state_not_ready_is_refused() -> None:
    scenario = _build_scenario(host_state="CLOSED")

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert "SESSION_STATE_NOT_READY:CLOSED" in decision.reasons


def test_session_without_a_revision_is_refused() -> None:
    scenario = _build_scenario()
    scenario.link.context_revision = None
    scenario.host.revision = None

    decision = _dispatch(scenario, observation_revision=None)

    assert decision.accepted is False
    assert "SESSION_REVISION_UNAVAILABLE" in decision.reasons


# --------------------------------------------------------------------------- #
# 8. Skill id / version / contract
# --------------------------------------------------------------------------- #


def test_unregistered_skill_is_refused() -> None:
    from vln.skills.registry import SkillRegistry

    scenario = _build_scenario()

    decision = _dispatch(scenario, registry=SkillRegistry())

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("FRESH_VALIDATION_FAILED:UNKNOWN_SKILL")
        for reason in decision.reasons
    )


def test_skill_version_mismatch_is_refused() -> None:
    scenario = _build_scenario()
    bumped = _registry_with_link(scenario.link)
    contract = bumped.get("vln.motion.approach")
    bumped.register(replace(contract, version="9.9.9"), replace=True)

    decision = _dispatch(scenario, registry=bumped)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any("VERSION_MISMATCH" in reason for reason in decision.reasons)


def test_motion_skill_without_kernel_delegate_is_refused() -> None:
    scenario = _build_scenario()
    scenario.runtime.executors = {
        "vln.motion.refinement": lambda inputs: {"outcome": "OK"}
    }

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("MOTION_SKILL_NOT_KERNEL_DELEGATED:")
        for reason in decision.reasons
    )


def test_motion_delegate_bound_to_another_session_is_refused() -> None:
    scenario = _build_scenario()
    other_host = _HostClient()
    other_link = KernelSessionLink(
        other_host, session_id=_SESSION_ID, context_revision=_REVISION
    )
    scenario.runtime.executors = {
        "vln.motion.approach": KernelMotionDelegate(
            other_link, lambda inputs: {"outcome": "OK"}, stage_name="approach"
        )
    }

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("MOTION_DELEGATE_SESSION_MISMATCH:")
        for reason in decision.reasons
    )


# --------------------------------------------------------------------------- #
# 9. Deferred upstream outputs must already be produced
# --------------------------------------------------------------------------- #


def test_unproduced_upstream_output_blocks_dispatch() -> None:
    scenario = _build_scenario(with_prior=False)

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("UPSTREAM_OUTPUT_NOT_PRODUCED:")
        for reason in decision.reasons
    )


def test_upstream_node_not_completed_blocks_dispatch() -> None:
    scenario = _build_scenario()
    scenario.prior_state = _prior_state(
        scenario.composition.graph,
        completed=("execute_approach",),
    )

    decision = _dispatch(scenario)

    assert decision.accepted is False
    assert any(
        "UPSTREAM_OUTPUT_NOT_PRODUCED:enter_bay:align_vehicle.alignment_result_path"
        in reason
        for reason in decision.reasons
    )


def test_missing_deferred_context_instantiation_is_refused() -> None:
    scenario = _build_scenario()
    partial_context = _context(
        omit=("upstream.verify_target_occupancy.verification_path",)
    )
    insufficient = instantiate_requirement_graph(
        scenario.composition,
        scenario.registry,
        context=partial_context,
        node_outputs=_node_outputs(),
    )
    assert insufficient.status != InstantiationStatus.READY_FOR_EXECUTION

    decision = _dispatch(scenario, instantiation=insufficient)

    assert decision.accepted is False
    assert scenario.runtime.calls == []
    assert any(
        reason.startswith("INSTANTIATION_NOT_READY:")
        for reason in decision.reasons
    )


# --------------------------------------------------------------------------- #
# 10. Legal motion still goes through the existing Kernel path
# --------------------------------------------------------------------------- #


def test_motion_skills_remain_kernel_delegated_after_dispatch() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario)

    assert decision.accepted is True
    for skill_id in _MOTION_SKILLS:
        contract = scenario.registry.get(skill_id)
        assert contract.status == "delegated"
        assert isinstance(contract.implementation, KernelMotionDelegate)
        # The delegate uses the exact live session link, not a historical one.
        assert contract.implementation.link is scenario.link
    # The dispatch hands the graph to the runtime; it never dispatches motion
    # itself and never claims Kernel authorization.
    assert decision.submission is not None
    assert decision.submission.kernel_authorization_granted is False


# --------------------------------------------------------------------------- #
# CARLA session binding (F)
# --------------------------------------------------------------------------- #


def test_runtime_without_session_link_is_refused() -> None:
    scenario = _build_scenario()
    runtime = _RuntimeWithoutLink()

    decision = _dispatch(scenario, runtime=runtime)

    assert decision.accepted is False
    assert runtime.calls == []
    assert "RUNTIME_SESSION_UNBOUND" in decision.reasons


def test_dispatch_context_session_mismatch_is_refused() -> None:
    scenario = _build_scenario()
    context = _runner_context()
    context["run"]["session_context"] = {"session_id": "s-x"}

    decision = _dispatch(scenario, context=context)

    assert decision.accepted is False
    assert any(
        reason.startswith("RUN_SESSION_ID_MISMATCH:")
        for reason in decision.reasons
    )


def test_evidence_wrapped_dispatch_context_is_refused() -> None:
    scenario = _build_scenario()

    decision = _dispatch(scenario, context=_context())

    assert decision.accepted is False
    assert any(
        reason.startswith("CONTEXT_VALUE_NOT_EXECUTABLE:")
        for reason in decision.reasons
    )