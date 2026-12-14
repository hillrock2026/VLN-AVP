"""CAP-15-DEMO-01-02: bind a motion Skill to the real Agent-Kernel dispatch.

The skill framework already had :class:`~vln.skills.kernel_dispatch.KernelMotionDelegate`
as the *only* callable a motion contract may carry, but that delegate merely
wrapped a production stage that dispatched by itself. The graph path therefore
never used :meth:`~vln.skills.kernel_dispatch.KernelSessionLink.dispatch_motion`
— the single-use permit + ``parking.move`` request + Kernel feedback path.

This module closes that gap without adding a controller, runtime, session
manager or authorization mechanism:

* :func:`build_kernel_dispatch_delegate` returns a real
  :class:`KernelMotionDelegate` whose wrapped stage *is* a
  ``link.dispatch_motion(...)`` call. It is still a ``KernelMotionDelegate`` so
  the contract guard in :func:`vln.skills.production_stages.attach_stage_executors`
  continues to apply.
* :func:`motion_result_to_stage` maps the real
  :class:`~vln.skills.kernel_dispatch.KernelMotionResult` (authorization,
  submission, bridge transaction, vehicle state) onto the stage result the
  :class:`~vln.skills.session_runtime.GraphSessionRunner` consumes. Only a
  Kernel-confirmed ``COMPLETED`` becomes ``OK``; a denial, failure, safe-stop or
  unknown outcome is never coerced to success and never carries fabricated
  ``kernel_executions``.

The motion target and the handler-produced artifacts are supplied by the live
binder through a :class:`MotionBinding`, so this module imports neither CARLA
nor a planner.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional

from vln.intent.agent_intent import AgentIntent

from .contract import FailureState
from .kernel_dispatch import (
    KernelMotionDelegate,
    KernelMotionResult,
    KernelSessionLink,
    MotionOutcome,
)

__all__ = [
    "MOTION_OUTCOME_TO_FAILURE",
    "MotionBinding",
    "MotionDispatchRequest",
    "build_kernel_dispatch_delegate",
    "motion_result_to_stage",
]

#: The only conversion from a Kernel motion outcome to a skill stage outcome.
#: A denial, failure, safe-stop or unknown outcome can never become ``OK``.
MOTION_OUTCOME_TO_FAILURE = {
    MotionOutcome.COMPLETED: FailureState.OK,
    MotionOutcome.SAFE_STOP: FailureState.SAFE_STOP,
    MotionOutcome.DENIED: FailureState.EXECUTION_FAILED,
    MotionOutcome.FAILED: FailureState.EXECUTION_FAILED,
    MotionOutcome.UNKNOWN: FailureState.UNKNOWN,
}


@dataclass(frozen=True)
class MotionDispatchRequest:
    """One ``parking.move`` dispatch with the identities the Kernel records.

    ``node_id``/``skill_id`` are carried into the request id, the ``domain`` and
    the bridge ``permit_context`` so the Kernel-visible request names the graph
    node and skill that produced it. ``permit_context`` is opaque to the bridge
    and is handed to the execution handler that performs the real motion.

    ``graph_id`` may be supplied by the live binder from the execution-time
    stage context (``inputs["__graph_id__"]``) so the Kernel-visible domain is
    correlated with the graph revision that actually executed the node.
    """

    intent: AgentIntent
    node_id: str
    skill_id: str
    request_id: Optional[str] = None
    domain: Optional[Mapping[str, Any]] = None
    permit_context: Any = None
    expected_revision: Optional[int] = None
    graph_id: Optional[str] = None

    def __post_init__(self) -> None:
        if not isinstance(self.intent, AgentIntent):
            raise TypeError("intent must be a validated AgentIntent")
        for name in ("node_id", "skill_id"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank string")
        if self.request_id is not None and (
            type(self.request_id) is not str or not self.request_id.strip()
        ):
            raise ValueError("request_id must be a non-blank string when given")
        if self.graph_id is not None and (
            type(self.graph_id) is not str or not self.graph_id.strip()
        ):
            raise ValueError("graph_id must be a non-blank string when given")


@dataclass(frozen=True)
class MotionBinding:
    """A dispatch request plus an optional artifact builder for the stage.

    ``result_builder`` turns the Kernel-verified motion result (and any
    handler-produced artifacts the live binder captured) into the extra,
    skill-specific output ports the motion contract declares (for example
    ``approach_result_path``). It may not change ``outcome``, ``motion_result``
    or invent Kernel evidence: :func:`motion_result_to_stage` computes those
    first and only merges this mapping afterwards.
    """

    request: MotionDispatchRequest
    result_builder: Optional[Callable[[KernelMotionResult], Mapping[str, Any]]] = None


def motion_result_to_stage(
    result: KernelMotionResult,
    *,
    result_builder: Optional[Callable[[KernelMotionResult], Mapping[str, Any]]] = None,
) -> dict:
    """Map one real Kernel motion result onto a stage result mapping."""

    if not isinstance(result, KernelMotionResult):
        raise TypeError("result must be a KernelMotionResult")
    outcome = MOTION_OUTCOME_TO_FAILURE.get(result.outcome)
    if outcome is None:  # pragma: no cover - MotionOutcome is closed
        outcome = FailureState.UNKNOWN
    evidence = result.to_dict()
    completed = result.outcome == MotionOutcome.COMPLETED
    failure_reason = None
    if not completed:
        failure_reason = result.failure_reason or f"kernel_motion_{result.outcome}"
    stage: dict[str, Any] = {
        "outcome": outcome,
        "motion_result": evidence,
        "kernel_executions": [evidence] if completed else [],
        "failure_reason": failure_reason,
        "kernel_motion": {
            "node_id": result.node_id,
            "skill_id": result.skill_id,
            "session_id": result.session_id,
            "request_id": result.request_id,
            "capability_id": result.capability_id,
            "outcome": result.outcome,
            "kernel_authorization_status": result.kernel_authorization_status,
            "context_revision_before": result.context_revision_before,
            "context_revision_after": result.context_revision_after,
        },
        "artifact_refs": [],
    }
    if result_builder is not None:
        extra = result_builder(result)
        if not isinstance(extra, Mapping):
            raise TypeError("result_builder must return a mapping")
        for key, value in extra.items():
            if key in (
                "outcome",
                "motion_result",
                "kernel_executions",
                "kernel_motion",
            ):
                # The Kernel evidence, the motion result and the outcome are
                # authoritative here; a live result_builder may not replace
                # them.
                continue
            stage[key] = value
    return stage


def build_kernel_dispatch_delegate(
    link: KernelSessionLink,
    *,
    skill_id: str,
    binding_builder: Callable[[Mapping[str, Any]], MotionBinding],
    graph_id: Optional[str] = None,
) -> KernelMotionDelegate:
    """Return a real motion delegate whose stage calls ``dispatch_motion``.

    ``binding_builder`` runs at execution time on the instantiated node inputs
    and returns a :class:`MotionBinding`. The resulting delegate is a
    :class:`KernelMotionDelegate`, so the contract guard still only accepts it
    for motion skills.
    """

    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")
    if type(skill_id) is not str or not skill_id.strip():
        raise ValueError("skill_id must be a non-blank string")
    if not callable(binding_builder):
        raise TypeError("binding_builder must be callable")

    def _stage(inputs: Mapping[str, Any]) -> Mapping[str, Any]:
        binding = binding_builder(dict(inputs))
        if not isinstance(binding, MotionBinding):
            raise TypeError("binding_builder must return a MotionBinding")
        request = binding.request
        domain: dict[str, Any] = dict(request.domain or {})
        domain.setdefault("node_id", request.node_id)
        domain.setdefault("skill_id", request.skill_id or skill_id)
        effective_graph_id = request.graph_id or graph_id
        if effective_graph_id is not None:
            domain.setdefault("graph_id", effective_graph_id)
        result = link.dispatch_motion(
            node_id=request.node_id,
            skill_id=request.skill_id or skill_id,
            intent=request.intent,
            request_id=request.request_id,
            domain=domain,
            permit_context=request.permit_context,
            expected_revision=request.expected_revision,
        )
        return motion_result_to_stage(
            result, result_builder=binding.result_builder
        )

    return KernelMotionDelegate(link, _stage, stage_name=skill_id)