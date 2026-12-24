"""CAP-15-DEMO-01-01: live autonomous pipeline orchestration.

This module is the *sequencer* between the already-existing production pieces.
It deliberately owns no capability of its own: it does not plan, ground,
observe, dispatch, control a vehicle, create a session or decide completion. It
only wires, in order:

    natural-language instruction
      -> task understanding        (injected ``understand_task``)
      -> scene observation/grounding/plan  (injected ``plan_scene``)
      -> requirement extraction + composition
      -> incremental, dependency-frontier execution
      -> existing production dispatch -> ``GraphSessionRunner`` -> Kernel
      -> final verification -> ``ParkingCompletionGate``

The requirement-graph half reuses the real production entry
:func:`vln.skills.production_requirement_execution.execute_production_requirement_graph`,
which itself goes through ``execute_incremental_graph`` ->
``dispatch_instantiated_graph`` -> :class:`vln.skills.session_runtime.GraphSessionRunner`
-> :class:`vln.skills.kernel_dispatch.KernelMotionDelegate` -> the existing
Agent-Kernel session. No second runtime, controller, session manager,
authorization mechanism or graph engine is introduced here.

Hard guarantees:

* Every gate is preserved: a plan that is not production-executable, a failed
  task understanding, an unavailable Kernel session or a failed pre-dispatch
  check stops the chain *before* any motion authorization.
* ``parking_completed`` is written only from the injected completion-gate
  output (the production ``vln.verification.completion_gate``). Requirement
  graph completion, a READY graph or an individual skill PASS is never
  reported as parking completion.
* Every emitted event is derived from a real artifact returned by one of those
  production stages; nothing is synthesised for a stage that did not run.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Protocol

from vln.carla.scene_derived_planning import (
    STATUS_PRODUCTION_EXECUTABLE,
    SceneDerivedParkingPlan,
)

from .contract import SkillMode
from .kernel_dispatch import KernelSessionLink
from .production_requirement_execution import (
    ProductionRequirementResult,
    ProductionRequirementStatus,
    build_requirement_context,
    execute_production_requirement_graph,
    plan_trust,
)
from .registry import SkillRegistry
from .requirement_extraction import PlannerRequirementEvidence

__all__ = [
    "EVENT_NAMES",
    "EventSink",
    "JsonlEventSink",
    "ListEventSink",
    "LivePipelineEvent",
    "LivePipelineResult",
    "LivePipelineStatus",
    "LiveScenePlan",
    "run_live_pipeline",
]


# --------------------------------------------------------------------------- #
# Runtime event vocabulary
# --------------------------------------------------------------------------- #

EVENT_TASK_RECEIVED = "TASK_RECEIVED"
EVENT_SCENE_OBSERVED = "SCENE_OBSERVED"
EVENT_TARGET_GROUNDED = "TARGET_GROUNDED"
EVENT_PLAN_GENERATED = "PLAN_GENERATED"
EVENT_REQUIREMENTS_EXTRACTED = "REQUIREMENTS_EXTRACTED"
EVENT_SKILL_SELECTED = "SKILL_SELECTED"
EVENT_GRAPH_COMPOSED = "GRAPH_COMPOSED"
EVENT_PARAMETERS_INSTANTIATED = "PARAMETERS_INSTANTIATED"
EVENT_KERNEL_SESSION_CREATED = "KERNEL_SESSION_CREATED"
EVENT_MOTION_AUTHORIZED = "MOTION_AUTHORIZED"
EVENT_SKILL_DISPATCHED = "SKILL_DISPATCHED"
EVENT_EXECUTION_FEEDBACK = "EXECUTION_FEEDBACK"
EVENT_RECOVERY_TRIGGERED = "RECOVERY_TRIGGERED"
EVENT_FINAL_VERIFICATION = "FINAL_VERIFICATION"
EVENT_PARKING_COMPLETED = "PARKING_COMPLETED"
#: Task-level continuation decision emitted by the continuous task loop
#: (:mod:`vln.skills.continuous_task_execution`): one event per classified
#: stage failure and per executed recovery branch.
EVENT_TASK_CONTINUATION = "TASK_CONTINUATION"

EVENT_NAMES = frozenset(
    {
        EVENT_TASK_RECEIVED,
        EVENT_SCENE_OBSERVED,
        EVENT_TARGET_GROUNDED,
        EVENT_PLAN_GENERATED,
        EVENT_REQUIREMENTS_EXTRACTED,
        EVENT_SKILL_SELECTED,
        EVENT_GRAPH_COMPOSED,
        EVENT_PARAMETERS_INSTANTIATED,
        EVENT_KERNEL_SESSION_CREATED,
        EVENT_MOTION_AUTHORIZED,
        EVENT_SKILL_DISPATCHED,
        EVENT_EXECUTION_FEEDBACK,
        EVENT_RECOVERY_TRIGGERED,
        EVENT_FINAL_VERIFICATION,
        EVENT_PARKING_COMPLETED,
        EVENT_TASK_CONTINUATION,
    }
)

#: Source attributed to orchestrator-level events. Stage events carry the
#: production function/artifact that produced their payload.
_SOURCE = "vln.skills.live_pipeline:run_live_pipeline"


class LivePipelineStatus:
    #: The completion gate reported ``parking_completed=True``.
    PARKING_COMPLETED = "PARKING_COMPLETED"
    #: The requirement graph completed but the completion gate did not confirm.
    COMPLETED_NOT_PARKED = "REQUIREMENT_COMPLETED_NOT_PARKED"
    #: Task understanding did not return OK; nothing was planned.
    TASK_UNDERSTANDING_FAILED = "TASK_UNDERSTANDING_FAILED"
    #: The scene-derived plan is not production-executable; nothing dispatched.
    PLAN_NOT_EXECUTABLE = "PLAN_NOT_EXECUTABLE"
    #: The plan identity/digest could not be trusted for execution.
    PLAN_UNTRUSTED = "PLAN_UNTRUSTED"
    #: No usable Kernel session; nothing dispatched.
    KERNEL_SESSION_UNAVAILABLE = "KERNEL_SESSION_UNAVAILABLE"
    #: Final verification did not return OK; completion not evaluated.
    FINAL_VERIFICATION_FAILED = "FINAL_VERIFICATION_FAILED"
    BLOCKED = "BLOCKED"
    SAFE_STOP = "SAFE_STOP"
    FAILED = "FAILED"
    UNKNOWN = "UNKNOWN"
    INCOMPLETE = "INCOMPLETE"


_REQUIREMENT_STATUS_TO_PIPELINE = {
    ProductionRequirementStatus.BLOCKED: LivePipelineStatus.BLOCKED,
    ProductionRequirementStatus.SAFE_STOP: LivePipelineStatus.SAFE_STOP,
    ProductionRequirementStatus.FAILED: LivePipelineStatus.FAILED,
    ProductionRequirementStatus.UNKNOWN: LivePipelineStatus.UNKNOWN,
    ProductionRequirementStatus.INCOMPLETE: LivePipelineStatus.INCOMPLETE,
    ProductionRequirementStatus.EXTRACTION_NOT_READY: LivePipelineStatus.BLOCKED,
    ProductionRequirementStatus.COMPOSITION_NOT_VALIDATED: LivePipelineStatus.BLOCKED,
    ProductionRequirementStatus.TRUST_MISMATCH: LivePipelineStatus.PLAN_UNTRUSTED,
}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _jsonable(value: Any) -> Any:
    """Best-effort JSON-safe view of a production artifact."""

    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    to_dict = getattr(value, "to_dict", None)
    if callable(to_dict):
        return _jsonable(to_dict())
    to_metadata = getattr(value, "to_metadata", None)
    if callable(to_metadata):
        return _jsonable(to_metadata())
    return str(value)


# --------------------------------------------------------------------------- #
# Events and sinks
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class LivePipelineEvent:
    """One structured runtime event derived from a real production artifact."""

    name: str
    source: str
    status: str
    at_utc: str
    data: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.name not in EVENT_NAMES:
            raise ValueError(f"unknown live pipeline event {self.name!r}")
        _nonblank(self.source, "event source")
        _nonblank(self.status, "event status")
        _nonblank(self.at_utc, "event at_utc")

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.live_pipeline_event.v1",
            "name": self.name,
            "source": self.source,
            "status": self.status,
            "at_utc": self.at_utc,
            "data": _jsonable(self.data),
        }


class EventSink(Protocol):
    def emit(self, event: LivePipelineEvent) -> None: ...


class ListEventSink:
    """Collect events in memory (tests, in-process callers)."""

    def __init__(self) -> None:
        self.events: list[LivePipelineEvent] = []

    def emit(self, event: LivePipelineEvent) -> None:
        self.events.append(event)


class JsonlEventSink:
    """Append one JSON object per line to ``path`` (structured event stream)."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._handle = self.path.open("a", encoding="utf-8")

    def emit(self, event: LivePipelineEvent) -> None:
        self._handle.write(json.dumps(event.to_dict(), sort_keys=True) + "\n")
        self._handle.flush()

    def close(self) -> None:
        self._handle.close()

    def __enter__(self) -> "JsonlEventSink":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


# --------------------------------------------------------------------------- #
# Injected scene handoff and result
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class LiveScenePlan:
    """Everything the requirement graph needs, produced by the live scene half.

    The live half (Taichu task understanding, CARLA observation, target
    grounding, scene-derived planning and production Entry adaptation) is the
    only environment-specific code; it is injected as ``plan_scene`` so this
    module never imports CARLA, the planner or the model.
    """

    instruction: str
    scenario: Any
    plan: SceneDerivedParkingPlan
    session_context: Mapping[str, Any]
    facts: Mapping[str, str]
    observation_revision: int
    scene_id: str
    upstream: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    planner_evidence: Optional[PlannerRequirementEvidence] = None
    reobserve_request: Optional[Mapping[str, Any]] = None
    observation: Mapping[str, Any] = field(default_factory=dict)
    grounding: Mapping[str, Any] = field(default_factory=dict)
    wp2_r2_planning: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        _nonblank(self.instruction, "instruction")
        if not isinstance(self.plan, SceneDerivedParkingPlan):
            raise TypeError("plan must be a SceneDerivedParkingPlan")
        if not isinstance(self.session_context, Mapping):
            raise TypeError("session_context must be a mapping")
        if not isinstance(self.facts, Mapping):
            raise TypeError("facts must be a mapping")
        if not isinstance(self.observation_revision, int):
            raise ValueError("observation_revision must be an int")
        _nonblank(self.scene_id, "scene_id")
        if self.upstream is not None and not isinstance(self.upstream, Mapping):
            raise TypeError("upstream must be a mapping")
        if self.grounding is not None and not isinstance(self.grounding, Mapping):
            raise TypeError("grounding must be a mapping")
        if self.observation is not None and not isinstance(self.observation, Mapping):
            raise TypeError("observation must be a mapping")
        if not isinstance(self.wp2_r2_planning, Mapping):
            raise TypeError("wp2_r2_planning must be a mapping")


@dataclass(frozen=True)
class LivePipelineResult:
    """The orchestrated result. It never asserts completion on its own."""

    status: str
    instruction: str
    task_id: str
    identity: Mapping[str, str] = field(default_factory=dict)
    digest: str = ""
    scene: Optional[LiveScenePlan] = None
    requirement: Optional[ProductionRequirementResult] = None
    final_verification: Mapping[str, Any] = field(default_factory=dict)
    completion_gate: Mapping[str, Any] = field(default_factory=dict)
    parking_completed: bool = False
    reasons: tuple[str, ...] = ()
    events: tuple[LivePipelineEvent, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.live_pipeline_result.v1",
            "status": self.status,
            "instruction": self.instruction,
            "task_id": self.task_id,
            "target_identity": dict(self.identity),
            "plan_digest": self.digest,
            "scene": (
                None
                if self.scene is None
                else {
                    "scene_id": self.scene.scene_id,
                    "observation_revision": self.scene.observation_revision,
                    "plan_status": self.scene.plan.status,
                    "stage_status": dict(self.scene.plan.stage_status),
                    "wp2_r2_planning": dict(self.scene.wp2_r2_planning),
                }
            ),
            "wp2_r2_planning": (
                {} if self.scene is None else dict(self.scene.wp2_r2_planning)
            ),
            "requirement": (
                None if self.requirement is None else self.requirement.to_metadata()
            ),
            "final_verification": _jsonable(self.final_verification),
            "completion_gate": _jsonable(self.completion_gate),
            "parking_completed": self.parking_completed,
            "reasons": list(self.reasons),
            "events": [event.name for event in self.events],
        }


# --------------------------------------------------------------------------- #
# Event helpers
# --------------------------------------------------------------------------- #


def _emit(
    sink: Optional[EventSink],
    collected: list[LivePipelineEvent],
    name: str,
    *,
    source: str,
    status: str,
    data: Optional[Mapping[str, Any]] = None,
) -> LivePipelineEvent:
    event = LivePipelineEvent(
        name=name,
        source=source,
        status=status,
        at_utc=_utc_now(),
        data=dict(data or {}),
    )
    collected.append(event)
    if sink is not None:
        sink.emit(event)
    return event


def _graph_contract(graph: Any, registry: SkillRegistry) -> dict:
    """Nodes and dependency edges of the generated graph (real contract ids)."""

    nodes: list[dict] = []
    edges: list[dict] = []
    seen_edges: set[tuple] = set()
    for node in graph.nodes:
        try:
            contract = registry.get(node.skill_id)
            mode = contract.execution_mode
            kernel_capability = contract.kernel_capability
            version = contract.version
        except KeyError:
            mode = node.metadata.get("execution_mode")
            kernel_capability = None
            version = node.skill_version
        nodes.append(
            {
                "node_id": node.node_id,
                "skill_id": node.skill_id,
                "skill_version": version,
                "execution_mode": mode,
                "kernel_capability": kernel_capability,
                "depends_on": list(node.depends_on),
            }
        )
        for dependency in node.depends_on:
            key = (dependency, node.node_id, "depends_on")
            if key not in seen_edges:
                seen_edges.add(key)
                edges.append(
                    {
                        "from": dependency,
                        "to": node.node_id,
                        "binding_kind": "depends_on",
                    }
                )
        for binding in node.inputs:
            if binding.kind != "node":
                continue
            producer = str(binding.ref).split(".", 1)[0]
            key = (producer, node.node_id, "node")
            if key in seen_edges:
                continue
            seen_edges.add(key)
            edges.append(
                {
                    "from": producer,
                    "to": node.node_id,
                    "port": binding.port,
                    "binding_kind": "node",
                }
            )
    nodes.sort(key=lambda item: item["node_id"])
    edges.sort(key=lambda item: (item["from"], item["to"]))
    return {
        "graph_id": graph.graph_id,
        "graph_fingerprint": graph.fingerprint(),
        "node_count": len(nodes),
        "nodes": nodes,
        "edges": edges,
    }


# --------------------------------------------------------------------------- #
# Production entry
# --------------------------------------------------------------------------- #


def run_live_pipeline(
    instruction: str,
    *,
    understand_task: Callable[[str], Mapping[str, Any]],
    plan_scene: Callable[[str, Mapping[str, Any]], LiveScenePlan],
    registry: SkillRegistry,
    link: KernelSessionLink,
    runner: Any,
    after_approach: Callable[[Any], Mapping[str, Any]],
    final_verify: Callable[[Mapping[str, Mapping[str, Any]]], Mapping[str, Any]],
    completion_gate: Callable[[Any], Mapping[str, Any]],
    events: Optional[EventSink] = None,
    task_id: str,
    require_refinement: bool = True,
    max_rounds: Optional[int] = None,
    prior_state: Any = None,
) -> LivePipelineResult:
    """Run the live autonomous pipeline through the production execution path.

    ``understand_task`` and ``plan_scene`` are the live, injected front half.
    ``registry``/``link``/``runner`` are the already-existing production skill
    registry, Kernel session link and ``GraphSessionRunner``. ``after_approach``,
    ``final_verify`` and ``completion_gate`` are the production stage executors
    (target verification after Approach, final verification and the parking
    completion gate). ``runner`` must execute the requirement graph against the
    same ``link``.

    ``prior_state`` is an optional :class:`~vln.skills.session_runtime.GraphRunState`
    from an earlier execution of the *same* graph. The production requirement
    executor adopts its COMPLETED nodes only, so a retried pass re-dispatches
    exactly the nodes that never completed; it never re-executes a completed
    stage and never resurrects a failed one's outputs. A prior state from a
    different graph (different plan digest) is ignored by that same production
    gate.
    """

    _nonblank(instruction, "instruction")
    _nonblank(task_id, "task_id")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")
    for name, callable_value in (
        ("understand_task", understand_task),
        ("plan_scene", plan_scene),
        ("after_approach", after_approach),
        ("final_verify", final_verify),
        ("completion_gate", completion_gate),
    ):
        if not callable(callable_value):
            raise TypeError(f"{name} must be callable")

    collected: list[LivePipelineEvent] = []

    def _result(status: str, *, reasons=(), scene=None, identity=None, digest="") -> LivePipelineResult:
        return LivePipelineResult(
            status=status,
            instruction=instruction,
            task_id=task_id,
            identity=dict(identity or {}),
            digest=str(digest or ""),
            scene=scene,
            requirement=requirement,
            final_verification=dict(final_verification),
            completion_gate=dict(completion_gate_value),
            parking_completed=parking_completed,
            reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
            events=tuple(collected),
        )

    requirement: Optional[ProductionRequirementResult] = None
    final_verification: dict[str, Any] = {}
    completion_gate_value: dict[str, Any] = {}
    parking_completed = False
    identity: dict[str, str] = {}
    digest = ""

    # 1. Natural-language task.
    _emit(
        events,
        collected,
        EVENT_TASK_RECEIVED,
        source=_SOURCE,
        status="RECEIVED",
        data={"instruction": instruction, "task_id": task_id},
    )
    try:
        understanding = understand_task(instruction)
    except Exception as error:  # noqa: BLE001 - reported, never hidden
        return _result(
            LivePipelineStatus.TASK_UNDERSTANDING_FAILED,
            reasons=(f"TASK_UNDERSTANDING_ERROR:{type(error).__name__}:{error}",),
        )
    if not isinstance(understanding, Mapping) or str(
        understanding.get("outcome") or ""
    ) != "OK":
        return _result(
            LivePipelineStatus.TASK_UNDERSTANDING_FAILED,
            reasons=(
                "TASK_UNDERSTANDING_"
                + str(
                    understanding.get("outcome")
                    if isinstance(understanding, Mapping)
                    else type(understanding).__name__
                ),
                str(
                    understanding.get("failure_reason")
                    if isinstance(understanding, Mapping)
                    else ""
                ),
            ),
        )

    # 2. Live observation + grounding + scene-derived plan.
    try:
        scene = plan_scene(instruction, dict(understanding))
    except Exception as error:  # noqa: BLE001
        return _result(
            LivePipelineStatus.PLAN_NOT_EXECUTABLE,
            reasons=(f"SCENE_PLANNING_ERROR:{type(error).__name__}:{error}",),
        )
    if not isinstance(scene, LiveScenePlan):
        raise TypeError("plan_scene must return a LiveScenePlan")

    _emit(
        events,
        collected,
        EVENT_SCENE_OBSERVED,
        source=str(scene.observation.get("source") or "injected:scene_observation"),
        status="OBSERVED",
        data={
            "scene_id": scene.scene_id,
            "observation_revision": scene.observation_revision,
            **dict(scene.observation),
            "wp2_r2_planning": dict(scene.wp2_r2_planning),
        },
    )

    try:
        identity, digest = plan_trust(scene.plan)
    except Exception as error:  # noqa: BLE001 - untrusted plan fails closed
        _emit(
            events,
            collected,
            EVENT_PLAN_GENERATED,
            source="vln.skills.production_requirement_execution:plan_trust",
            status="UNTRUSTED",
            data={"plan_status": scene.plan.status, "error": str(error)},
        )
        return _result(
            LivePipelineStatus.PLAN_UNTRUSTED,
            scene=scene,
            reasons=(f"PLAN_TRUST_ERROR:{type(error).__name__}:{error}",),
        )

    _emit(
        events,
        collected,
        EVENT_TARGET_GROUNDED,
        source=str(scene.grounding.get("source") or "injected:target_grounding"),
        status="GROUNDED",
        data={
            "target_identity": dict(identity),
            "scene_id": scene.scene_id,
            **dict(scene.grounding),
        },
    )
    _emit(
        events,
        collected,
        EVENT_PLAN_GENERATED,
        source="vln.carla.scene_derived_planning:plan_scene_derived_parking",
        status=str(scene.plan.status),
        data={
            "plan_status": scene.plan.status,
            "stage_status": dict(scene.plan.stage_status),
            "reasons": list(scene.plan.reasons),
            "plan_digest": digest,
            "target_identity": dict(identity),
        },
    )

    if scene.plan.status != STATUS_PRODUCTION_EXECUTABLE:
        # No safe executable candidate: report the real plan verdict and do
        # not create any motion authorization.
        return _result(
            LivePipelineStatus.PLAN_NOT_EXECUTABLE,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=tuple(scene.plan.reasons) or (f"PLAN_STATUS:{scene.plan.status}",),
        )

    # 3. Kernel session must be real and usable before dispatch.
    if not str(getattr(link, "session_id", "") or "").strip():
        return _result(
            LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=("KERNEL_SESSION_MISSING",),
        )
    try:
        session_record = link.session_get()
    except Exception as error:  # noqa: BLE001 - fail closed, no dispatch
        _emit(
            events,
            collected,
            EVENT_KERNEL_SESSION_CREATED,
            source="vln.skills.kernel_dispatch:KernelSessionLink.session_get",
            status="UNAVAILABLE",
            data={"session_id": link.session_id, "error": str(error)},
        )
        return _result(
            LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(f"KERNEL_SESSION_UNAVAILABLE:{type(error).__name__}:{error}",),
        )
    session_state = session_record.get("session_state")
    _emit(
        events,
        collected,
        EVENT_KERNEL_SESSION_CREATED,
        source="vln.skills.kernel_dispatch:KernelSessionLink.session_get",
        status=str(session_state or "UNREPORTED"),
        data={
            "session_id": link.session_id,
            "context_revision": session_record.get("context_revision"),
            "session_state": session_state,
        },
    )
    if session_state is None or str(session_state) != "READY":
        # The production dispatch only accepts a READY session; a missing or
        # non-ready state is refused here, before any motion authorization.
        reason = (
            "KERNEL_SESSION_STATE_MISSING"
            if session_state is None
            else f"KERNEL_SESSION_STATE:{session_state}"
        )
        return _result(
            LivePipelineStatus.KERNEL_SESSION_UNAVAILABLE,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(reason,),
        )

    # 4. Build the evidence-wrapped context and run the requirement graph.
    context = build_requirement_context(
        session_context=scene.session_context,
        instruction=instruction,
        scenario=scene.scenario,
        identity=identity,
        digest=digest,
        observation_revision=scene.observation_revision,
        upstream=scene.upstream,
        reobserve_request=scene.reobserve_request,
    )
    planner_evidence = scene.planner_evidence or PlannerRequirementEvidence(
        require_refinement=require_refinement
    )
    try:
        requirement = execute_production_requirement_graph(
            scene.plan,
            registry,
            runner,
            link=link,
            context=context,
            facts=scene.facts,
            planner_evidence=planner_evidence,
            after_approach=after_approach,
            max_rounds=max_rounds,
            prior_state=prior_state,
        )
    except Exception as error:  # noqa: BLE001 - report, never fabricate success
        return _result(
            LivePipelineStatus.FAILED,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(f"REQUIREMENT_EXECUTION_ERROR:{type(error).__name__}:{error}",),
        )

    # 5. Emit the dynamic requirement / graph / parameter / dispatch evidence.
    extraction = requirement.extraction
    if extraction is not None:
        _emit(
            events,
            collected,
            EVENT_REQUIREMENTS_EXTRACTED,
            source="vln.skills.requirement_extraction:extract_skill_requirements",
            status=str(extraction.status),
            data=extraction.to_metadata(),
        )
    composition = requirement.composition
    if composition is not None:
        for selection in composition.selections:
            _emit(
                events,
                collected,
                EVENT_SKILL_SELECTED,
                source=(
                    "vln.skills.requirement_composition:"
                    "select_skill_for_requirement"
                ),
                status=str(selection.status),
                data=selection.to_metadata(),
            )
        if composition.graph is not None:
            graph_payload = _graph_contract(composition.graph, registry)
            graph_payload["validation_ok"] = (
                None if composition.validation is None else composition.validation.ok
            )
            graph_payload["target_identity"] = dict(identity)
            graph_payload["plan_digest"] = digest
            _emit(
                events,
                collected,
                EVENT_GRAPH_COMPOSED,
                source=(
                    "vln.skills.requirement_composition:"
                    "compose_requirement_graph"
                ),
                status=str(composition.status),
                data=graph_payload,
            )

    for round_result in requirement.rounds:
        for stage in round_result.stages:
            # Parameters for this frontier are instantiated before the frontier
            # is dispatched; keep the event order consistent with that.
            if stage.parameters or stage.parameter_sources:
                _emit(
                    events,
                    collected,
                    EVENT_PARAMETERS_INSTANTIATED,
                    source=(
                        "vln.skills.parameter_instantiation:"
                        "instantiate_requirement_graph"
                    ),
                    status="INSTANTIATED",
                    data={
                        "frontier": list(stage.frontier),
                        "parameters": {
                            node_id: dict(values)
                            for node_id, values in stage.parameters.items()
                        },
                        "parameter_sources": {
                            node_id: dict(values)
                            for node_id, values in stage.parameter_sources.items()
                        },
                        "target_identity": dict(identity),
                        "plan_digest": digest,
                    },
                )
            _emit(
                events,
                collected,
                EVENT_SKILL_DISPATCHED,
                source=(
                    "vln.skills.production_dispatch:"
                    "dispatch_instantiated_graph"
                ),
                status="ACCEPTED" if stage.decision.accepted else "REJECTED",
                data={
                    "frontier": list(stage.frontier),
                    "graph_id": stage.graph_id,
                    "graph_fingerprint": stage.graph_fingerprint,
                    "parent_graph_id": stage.parent_graph_id,
                    "parent_graph_fingerprint": stage.parent_graph_fingerprint,
                    "session_id": stage.session_id,
                    "context_revision": stage.context_revision,
                    "reasons": list(stage.decision.reasons),
                    "target_identity": dict(identity),
                },
            )

    final_state = requirement.final_state
    if final_state is not None:
        for node_id in sorted(final_state.nodes):
            node = final_state.nodes[node_id]
            _emit(
                events,
                collected,
                EVENT_EXECUTION_FEEDBACK,
                source="vln.skills.session_runtime:GraphSessionRunner",
                status=str(node.state),
                data={
                    "node_id": node.node_id,
                    "skill_id": node.skill_id,
                    "state": node.state,
                    "outcome": node.outcome,
                    "failure_reason": node.failure_reason,
                    "attempts": node.attempts,
                    "artifact_refs": list(node.artifact_refs),
                    "recovery_action": node.recovery_action,
                },
            )
            if node.execution_mode == SkillMode.MOTION and node.kernel:
                _emit(
                    events,
                    collected,
                    EVENT_MOTION_AUTHORIZED,
                    source="vln.skills.kernel_dispatch:KernelMotionDelegate",
                    status=str(node.outcome or node.state),
                    data={
                        "node_id": node.node_id,
                        "skill_id": node.skill_id,
                        "kernel": _jsonable(node.kernel),
                    },
                )
            if node.recovery_action and node.recovery_action != "none":
                _emit(
                    events,
                    collected,
                    EVENT_RECOVERY_TRIGGERED,
                    source="vln.skills.session_runtime:GraphSessionRunner",
                    status=str(node.recovery_action),
                    data={
                        "node_id": node.node_id,
                        "recovery_action": node.recovery_action,
                    },
                )
        for recovery_event in final_state.recovery_events:
            _emit(
                events,
                collected,
                EVENT_RECOVERY_TRIGGERED,
                source="vln.skills.session_runtime:GraphSessionRunner",
                status="RECOVERY_EVENT",
                data=dict(recovery_event),
            )

    if requirement.status != ProductionRequirementStatus.COMPLETED:
        return _result(
            _REQUIREMENT_STATUS_TO_PIPELINE.get(
                requirement.status, LivePipelineStatus.UNKNOWN
            ),
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=requirement.reasons
            or (f"REQUIREMENT_STATUS:{requirement.status}",),
        )

    # 6. Final verification and the completion gate are the only completion
    # authorities. Nothing above this point may set parking_completed.
    try:
        final_out = final_verify(requirement.outputs)
    except Exception as error:  # noqa: BLE001
        return _result(
            LivePipelineStatus.FINAL_VERIFICATION_FAILED,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(f"FINAL_VERIFICATION_ERROR:{type(error).__name__}:{error}",),
        )
    if not isinstance(final_out, Mapping):
        raise TypeError("final_verify must return a mapping")
    final_verification = dict(final_out)
    final_ok = str(final_out.get("outcome") or "") == "OK"
    _emit(
        events,
        collected,
        EVENT_FINAL_VERIFICATION,
        source="vln.verification.final",
        status=str(final_out.get("outcome") or "UNKNOWN"),
        data={
            "outcome": final_out.get("outcome"),
            "final_verification": _jsonable(final_out.get("final_verification")),
            "verification": _jsonable(final_out.get("verification")),
        },
    )
    if not final_ok:
        return _result(
            LivePipelineStatus.FINAL_VERIFICATION_FAILED,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(
                str(
                    final_out.get("failure_reason")
                    or "final verification did not return OK"
                ),
            ),
        )

    try:
        gate_out = completion_gate(final_out.get("final_verification"))
    except Exception as error:  # noqa: BLE001
        return _result(
            LivePipelineStatus.FINAL_VERIFICATION_FAILED,
            scene=scene,
            identity=identity,
            digest=digest,
            reasons=(f"COMPLETION_GATE_ERROR:{type(error).__name__}:{error}",),
        )
    if not isinstance(gate_out, Mapping):
        raise TypeError("completion_gate must return a mapping")
    completion_gate_value = dict(gate_out)
    parking_completed = gate_out.get("parking_completed") is True
    if parking_completed:
        _emit(
            events,
            collected,
            EVENT_PARKING_COMPLETED,
            source="vln.verification.completion_gate",
            status="COMPLETED",
            data={
                "parking_completed": True,
                "gate": _jsonable(gate_out),
                "target_identity": dict(identity),
                "plan_digest": digest,
            },
        )
        return _result(
            LivePipelineStatus.PARKING_COMPLETED,
            scene=scene,
            identity=identity,
            digest=digest,
        )
    return _result(
        LivePipelineStatus.COMPLETED_NOT_PARKED,
        scene=scene,
        identity=identity,
        digest=digest,
        reasons=("COMPLETION_GATE_NOT_COMPLETED",),
    )