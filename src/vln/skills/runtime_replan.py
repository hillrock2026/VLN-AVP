"""Runtime REPLAN -> re-derived scene bundle -> validated graph update.

This is the production bridge between the live runtime-observation checkpoint
(:mod:`vln.skills.live_observation`) and evidence-based progress inheritance
(:mod:`vln.skills.graph_update`). It performs exactly the planning half of a
runtime update:

1. derive a new :class:`~vln.skills.scene_pipeline.SceneTargetBundle` from the
   fresh runtime evidence;
2. require the *same* target identity as the currently running plan, derived
   from both production bundles and cross-checked against the task;
3. compose and validate the new graph with the same registry the session uses;
4. derive both :class:`~vln.skills.graph_update.UpdateSignature` objects from
   the production bundles (never from caller-supplied signatures);
5. call :func:`~vln.skills.graph_update.update_graph_state`.

It creates no session, authorizes no motion and replays no old Kernel execution.
Any doubt (identity, evidence, composition, validation, update) is a rejection,
and the session runner turns a rejection into SAFE_STOP.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

from .composer import (
    CompositionResult,
    ParkingTaskSpec,
    TaskConstraints,
    VehicleSnapshot,
)
from .graph import SkillGraph
from .graph_update import (
    GRAPH_UPDATE_REJECTED,
    GRAPH_UPDATE_UPDATED,
    GraphUpdateResult,
    TargetIdentity,
    UpdateSignature,
    signature_from_bundle,
    update_graph_state,
)
from .registry import SkillRegistry
from .scene_pipeline import (
    RuntimeObservationEvidence,
    SceneTargetBundle,
    compose_scene_graph,
    derive_scene_target_bundle,
)
from .session_runtime import (
    GraphRunState,
    GraphUpdateApplication,
)
from .validator import SkillGraphValidator, ValidationResult

__all__ = [
    "RUNTIME_REPLAN_REQUEST",
    "RuntimeReplanOutcome",
    "replan_after_runtime_observation",
    "runtime_replan_request",
]

RUNTIME_REPLAN_REQUEST = "runtime_observation_replan"

#: Occupancy states that carry enough evidence for a replan. UNKNOWN/OUTSIDE
#: mean the observation cannot support a new plan and must be re-observed.
_UNMEASURED_OCCUPANCY = frozenset({"UNKNOWN", "OUTSIDE"})


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class RuntimeReplanOutcome:
    accepted: bool
    status: str
    reasons: tuple[str, ...]
    bundle: Optional[SceneTargetBundle] = None
    composition: Optional[CompositionResult] = None
    validation: Optional[ValidationResult] = None
    update: Optional[GraphUpdateResult] = None
    context: Optional[Mapping[str, Any]] = None
    metadata: Mapping[str, Any] = field(default_factory=dict)

    @property
    def application(self) -> GraphUpdateApplication:
        if not self.accepted:
            return GraphUpdateApplication(
                accepted=False,
                reasons=self.reasons,
                metadata=self.metadata,
            )
        assert self.composition is not None
        assert self.validation is not None
        assert self.update is not None
        assert self.update.carried_state is not None
        return GraphUpdateApplication(
            accepted=True,
            graph=self.composition.graph,
            validation=self.validation,
            state=self.update.carried_state,
            context=self.context,
            metadata=self.metadata,
        )

    def to_metadata(self) -> dict:
        return dict(self.metadata)


def runtime_replan_request(
    *,
    scene_id: str,
    evidence: RuntimeObservationEvidence,
    baseline_bundle: SceneTargetBundle,
    checkpoint: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Build the request object a node returns to ask for a graph update."""

    if not isinstance(evidence, RuntimeObservationEvidence):
        raise TypeError("evidence must be a RuntimeObservationEvidence")
    if not isinstance(baseline_bundle, SceneTargetBundle):
        raise TypeError("baseline_bundle must be a SceneTargetBundle")
    if type(scene_id) is not str or not scene_id.strip():
        raise ValueError("scene_id must be non-blank")
    return {
        "kind": RUNTIME_REPLAN_REQUEST,
        "scene_id": scene_id,
        "evidence": evidence,
        "baseline_bundle": baseline_bundle,
        "checkpoint": checkpoint,
    }


def _identity_from_bundle(bundle: SceneTargetBundle) -> Optional[TargetIdentity]:
    slot = bundle.slot
    if slot is None:
        return None
    target = slot.alignment_target
    bay_id = None if target is None else getattr(target, "bay_id", None)
    slot_node_id = None if target is None else getattr(target, "slot_node_id", None)
    if not bay_id or not slot_node_id:
        evidence = dict(getattr(slot, "evidence", {}) or {})
        bay_id = bay_id or evidence.get("bay_id")
        slot_node_id = slot_node_id or evidence.get("slot_node_id")
    if not bay_id or not slot_node_id:
        return None
    try:
        return TargetIdentity(str(bay_id), str(slot_node_id))
    except ValueError:
        return None


def _bundle_conflict(bundle: SceneTargetBundle) -> Optional[str]:
    facts = dict(bundle.facts.facts or {})
    if facts.get("target_identity_conflict") == "UNSATISFIED":
        return "target_identity_conflict"
    observation = bundle.runtime_observation
    if isinstance(observation, Mapping) and observation.get("conflict"):
        return str(observation["conflict"])
    return None


def _refreshed_context(
    context: Mapping[str, Any], bundle: SceneTargetBundle
) -> dict:
    updated = dict(context or {})
    scene = dict(updated.get("scene") or {})
    scene.update(bundle.session_context()["scene"])
    updated["scene"] = scene
    return updated


def _metadata(
    *,
    status: str,
    accepted: bool,
    reasons: tuple[str, ...],
    scene_id: Optional[str] = None,
    checkpoint: Optional[Any] = None,
    old_signature: Optional[UpdateSignature] = None,
    new_signature: Optional[UpdateSignature] = None,
    update: Optional[GraphUpdateResult] = None,
    composition: Optional[CompositionResult] = None,
    validation: Optional[ValidationResult] = None,
) -> dict:
    payload = {
        "schema": "vln.skills.runtime_replan.v1",
        "at": _utc_now(),
        "status": status,
        "accepted": accepted,
        "reasons": list(reasons),
        "scene_id": scene_id,
        "checkpoint": checkpoint,
        "old_signature": (
            None if old_signature is None else old_signature.to_metadata()
        ),
        "new_signature": (
            None if new_signature is None else new_signature.to_metadata()
        ),
        "old_graph_fingerprint": None if update is None else update.old_graph_fingerprint,
        "new_graph_fingerprint": None if update is None else update.new_graph_fingerprint,
        "inherited_node_ids": (
            [] if update is None else list(update.inherited_node_ids)
        ),
        "reset_node_ids": [] if update is None else list(update.reset_node_ids),
        "decisions": (
            [] if update is None else [item.to_metadata() for item in update.decisions]
        ),
        "session_id": None if update is None else update.session_id,
        "context_revision": None if update is None else update.context_revision,
        "composition_status": None if composition is None else composition.status,
        "selected_skills": (
            {} if composition is None else dict(composition.selected_skills)
        ),
        "validation": None if validation is None else validation.to_dict(),
    }
    if update is not None and update.reasons:
        payload["update_reasons"] = list(update.reasons)
    return payload


def _rejected(
    reason: str,
    *,
    scene_id: Optional[str] = None,
    checkpoint: Optional[Any] = None,
    old_signature: Optional[UpdateSignature] = None,
    new_signature: Optional[UpdateSignature] = None,
    bundle: Optional[SceneTargetBundle] = None,
    composition: Optional[CompositionResult] = None,
    validation: Optional[ValidationResult] = None,
    update: Optional[GraphUpdateResult] = None,
) -> RuntimeReplanOutcome:
    reasons = (reason,)
    return RuntimeReplanOutcome(
        accepted=False,
        status=GRAPH_UPDATE_REJECTED,
        reasons=reasons,
        bundle=bundle,
        composition=composition,
        validation=validation,
        update=update,
        metadata=_metadata(
            status=GRAPH_UPDATE_REJECTED,
            accepted=False,
            reasons=reasons,
            scene_id=scene_id,
            checkpoint=checkpoint,
            old_signature=old_signature,
            new_signature=new_signature,
            update=update,
            composition=composition,
            validation=validation,
        ),
    )


def replan_after_runtime_observation(
    *,
    old_graph: SkillGraph,
    old_state: GraphRunState,
    registry: SkillRegistry,
    context: Mapping[str, Any],
    request: Mapping[str, Any],
    task: ParkingTaskSpec,
    constraints: Optional[TaskConstraints] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    expected_identity: Optional[TargetIdentity] = None,
    session_id: Optional[str] = None,
    context_revision: Optional[int] = None,
) -> RuntimeReplanOutcome:
    """Derive, validate and apply one runtime graph update; fail closed."""

    if not isinstance(old_graph, SkillGraph):
        raise TypeError("old_graph must be a SkillGraph")
    if not isinstance(old_state, GraphRunState):
        raise TypeError("old_state must be a GraphRunState")
    if not isinstance(request, Mapping):
        return _rejected("invalid_graph_update_request")
    if request.get("kind") != RUNTIME_REPLAN_REQUEST:
        return _rejected(
            f"unsupported_graph_update_request:{request.get('kind')!r}"
        )
    scene_id = request.get("scene_id")
    evidence = request.get("evidence")
    baseline_bundle = request.get("baseline_bundle")
    checkpoint = request.get("checkpoint")
    if type(scene_id) is not str or not scene_id.strip():
        return _rejected("graph_update_scene_id_missing")
    if not isinstance(evidence, RuntimeObservationEvidence):
        return _rejected(
            "graph_update_runtime_evidence_invalid", scene_id=scene_id,
            checkpoint=checkpoint,
        )
    if not isinstance(baseline_bundle, SceneTargetBundle):
        return _rejected(
            "graph_update_baseline_bundle_invalid", scene_id=scene_id,
            checkpoint=checkpoint,
        )
    if baseline_bundle.scene_id != scene_id:
        return _rejected(
            "graph_update_baseline_scene_mismatch",
            scene_id=scene_id,
            checkpoint=checkpoint,
        )
    if old_graph.scene_id != scene_id:
        return _rejected(
            "old_graph_scene_mismatch", scene_id=scene_id, checkpoint=checkpoint
        )
    if old_graph.task_id != task.task_id:
        return _rejected(
            "old_graph_task_mismatch", scene_id=scene_id, checkpoint=checkpoint
        )

    try:
        # Session capability facts (e.g. a live CARLA session) do not change at
        # runtime; only the observed scene does. Carry them over so the new
        # graph is composed with the same capabilities as the running one.
        #
        # The identity is *not* pre-marked as verified: the update itself
        # enforces identity equality, and keeping the binding node makes the
        # new graph re-verify the target in the same live session instead of
        # dropping the step that the entry stage's binding evidence depends on.
        runtime_bundle = derive_scene_target_bundle(
            scene_id,
            evidence,
            target_identity_verified=False,
            extra_facts=dict(baseline_bundle.facts.facts),
        )
    except Exception as error:  # noqa: BLE001 - derivation failure is a rejection
        return _rejected(
            f"runtime_bundle_derivation_failed:{type(error).__name__}: {error}",
            scene_id=scene_id,
            checkpoint=checkpoint,
        )

    conflict = _bundle_conflict(runtime_bundle)
    if conflict is not None:
        return _rejected(
            f"runtime_evidence_conflict:{conflict}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    if runtime_bundle.slot is None:
        return _rejected(
            "runtime_target_unavailable",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    if runtime_bundle.facts.geometry_complete is False:
        return _rejected(
            "runtime_target_geometry_incomplete",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    occupancy = str(runtime_bundle.slot.occupancy_status or "")
    if occupancy in _UNMEASURED_OCCUPANCY:
        return _rejected(
            f"runtime_target_occupancy_unmeasured:{occupancy}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )

    old_identity = _identity_from_bundle(baseline_bundle)
    new_identity = _identity_from_bundle(runtime_bundle)
    if old_identity is None:
        return _rejected(
            "baseline_target_identity_unavailable",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    if new_identity is None:
        return _rejected(
            "runtime_target_identity_unavailable",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    if new_identity != old_identity:
        return _rejected(
            "target_identity_changed:"
            f"{old_identity.bay_id}:{old_identity.slot_node_id}"
            f"->{new_identity.bay_id}:{new_identity.slot_node_id}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )
    if expected_identity is not None and new_identity != expected_identity:
        return _rejected(
            "target_identity_conflict:"
            f"{new_identity.bay_id}:{new_identity.slot_node_id}"
            f"!={expected_identity.bay_id}:{expected_identity.slot_node_id}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )

    try:
        old_signature = signature_from_bundle(
            baseline_bundle,
            identity=old_identity,
            task_id=task.task_id,
            instruction=task.instruction,
        )
        new_signature = signature_from_bundle(
            runtime_bundle,
            identity=new_identity,
            task_id=task.task_id,
            instruction=task.instruction,
        )
    except (TypeError, ValueError) as error:
        return _rejected(
            f"signature_derivation_failed:{type(error).__name__}: {error}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            bundle=runtime_bundle,
        )

    scene_graph = compose_scene_graph(
        runtime_bundle,
        registry,
        task=task,
        constraints=constraints,
        vehicle=vehicle,
    )
    composition = scene_graph.composition
    graph = composition.graph
    if graph is None:
        return _rejected(
            "composition_produced_no_graph",
            scene_id=scene_id,
            checkpoint=checkpoint,
            old_signature=old_signature,
            new_signature=new_signature,
            bundle=runtime_bundle,
            composition=composition,
        )
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(graph)
    if not validation.ok:
        codes = ", ".join(validation.error_codes()) or "unknown"
        return _rejected(
            f"new_graph_validation_failed:{codes}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            old_signature=old_signature,
            new_signature=new_signature,
            bundle=runtime_bundle,
            composition=composition,
            validation=validation,
        )

    update = update_graph_state(
        old_graph,
        old_state,
        graph,
        validation,
        old_signature=old_signature,
        new_signature=new_signature,
        registry=registry,
        session_id=session_id,
        context_revision=context_revision,
    )
    if not update.accepted or update.carried_state is None:
        reason = "; ".join(update.reasons) or "graph_update_rejected"
        return _rejected(
            f"graph_update_rejected:{reason}",
            scene_id=scene_id,
            checkpoint=checkpoint,
            old_signature=old_signature,
            new_signature=new_signature,
            bundle=runtime_bundle,
            composition=composition,
            validation=validation,
            update=update,
        )

    metadata = _metadata(
        status=GRAPH_UPDATE_UPDATED,
        accepted=True,
        reasons=(),
        scene_id=scene_id,
        checkpoint=checkpoint,
        old_signature=old_signature,
        new_signature=new_signature,
        update=update,
        composition=composition,
        validation=validation,
    )
    carried = update.carried_state
    carried.recovery_events += (
        {
            "event": "runtime_replan",
            "at": _utc_now(),
            "old_graph_fingerprint": update.old_graph_fingerprint,
            "new_graph_fingerprint": update.new_graph_fingerprint,
            "signature_old": old_signature.to_metadata(),
            "signature_new": new_signature.to_metadata(),
            "inherited_node_ids": list(update.inherited_node_ids),
            "reset_node_ids": list(update.reset_node_ids),
        },
    )
    return RuntimeReplanOutcome(
        accepted=True,
        status=GRAPH_UPDATE_UPDATED,
        reasons=(),
        bundle=runtime_bundle,
        composition=composition,
        validation=validation,
        update=update,
        context=_refreshed_context(context, runtime_bundle),
        metadata=metadata,
    )