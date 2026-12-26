"""Graph update with evidence-based execution-progress inheritance.

A runtime graph update never copies a ``GraphRunState`` and never matches nodes
by name. Every completed node of the old graph is re-admitted to the new graph
only after checking:

* identical skill id/version and execution mode;
* identical typed inputs, dependencies, failure branches and policy;
* identical scene components the node actually consumes (target identity,
  target geometry, occupancy, task);
* the node is READY in the new validation and every upstream node is inherited;
* the old execution evidence is complete and still valid (completed motion
  nodes need a completed Kernel record; other nodes need their declared
  output/artifact evidence);
* for motion, planning dependencies: a changed scene/plan or any reset upstream
  node invalidates the motion and it must be re-executed (no replay of an old
  authorization).

A rejected update is fail-closed: the old graph is not a valid execution plan.
The update creates no Session and touches no Kernel authorization.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from .contract import FailureState, SkillMode
from .graph import BindingKind, SkillGraph, SkillNode
from .registry import SkillRegistry
from .scene_pipeline import SceneTargetBundle
from .session_runtime import (
    GraphRunState,
    GraphSessionStatus,
    NodeExecution,
    NodeState,
)
from .validator import NodeReadiness, ValidationResult

__all__ = [
    "ACTION_INHERIT",
    "ACTION_RESET",
    "GRAPH_UPDATE_REJECTED",
    "GRAPH_UPDATE_UPDATED",
    "GraphUpdateResult",
    "NodeUpdateDecision",
    "TargetIdentity",
    "UpdateSignature",
    "signature_from_bundle",
    "update_graph_state",
]

ACTION_INHERIT = "INHERIT"
ACTION_RESET = "RESET"
GRAPH_UPDATE_UPDATED = "UPDATED"
GRAPH_UPDATE_REJECTED = "REJECTED"

_SESSION_STATES = (NodeState.WAITING_KERNEL, NodeState.RUNNING, NodeState.UNKNOWN)
_SCENE_REF_COMPONENTS = {
    "scene.approach_scene": frozenset(
        {"identity", "geometry", "occupancy", "connector"}
    ),
    "scene.bay_geometry": frozenset({"identity", "geometry"}),
    "scene.search_inputs": frozenset({"identity", "geometry", "occupancy"}),
    "scene.target_inventory": frozenset({"identity"}),
    "scene.selected_target": frozenset({"identity"}),
    "scene.candidates": frozenset({"identity"}),
    "scene.runtime_observation": frozenset({"occupancy"}),
    "scene.capture_request": frozenset({"occupancy"}),
    "scene.reobserve_request": frozenset({"occupancy"}),
}
_EPS = 1e-9


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class TargetIdentity:
    bay_id: str
    slot_node_id: str

    def __post_init__(self) -> None:
        for name in ("bay_id", "slot_node_id"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")

    def to_metadata(self) -> dict:
        return {"bay_id": self.bay_id, "slot_node_id": self.slot_node_id}


@dataclass(frozen=True)
class UpdateSignature:
    """The planning inputs an updated graph must agree on before inheriting."""

    identity: TargetIdentity
    geometry_digest: str
    occupancy_digest: str
    task_digest: str
    connector_required: bool
    target_occupancy: str
    source: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.identity, TargetIdentity):
            raise TypeError("identity must be a TargetIdentity")
        for name in (
            "geometry_digest",
            "occupancy_digest",
            "task_digest",
            "target_occupancy",
        ):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")

    def component(self, name: str) -> str:
        if name == "identity":
            return f"{self.identity.bay_id}:{self.identity.slot_node_id}"
        if name == "geometry":
            return self.geometry_digest
        if name == "occupancy":
            return self.occupancy_digest
        if name == "task":
            return self.task_digest
        if name == "connector":
            return "required" if self.connector_required else "not_required"
        raise ValueError(f"unknown signature component {name!r}")

    def to_metadata(self) -> dict:
        return {
            "identity": self.identity.to_metadata(),
            "geometry_digest": self.geometry_digest,
            "occupancy_digest": self.occupancy_digest,
            "task_digest": self.task_digest,
            "connector_required": self.connector_required,
            "target_occupancy": self.target_occupancy,
            "source": self.source,
        }


def _digest(payload: Any) -> str:
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()


def signature_from_bundle(
    bundle: SceneTargetBundle,
    *,
    identity: TargetIdentity,
    task_id: str,
    instruction: str = "",
) -> UpdateSignature:
    """Build the update signature from a derived scene target bundle."""

    if not isinstance(bundle, SceneTargetBundle):
        raise TypeError("bundle must be a SceneTargetBundle")
    slot = bundle.slot
    slot_geometry = None
    if slot is not None:
        target = slot.alignment_target
        slot_geometry = {
            "slot_id": slot.slot_id,
            "polygon": slot.slot_polygon,
            "center_xy": slot.center_xy,
            "heading_rad": slot.heading_rad,
            "width_m": slot.width_m,
            "depth_m": slot.depth_m,
            "entry_status": slot.entry_status,
            "alignment_target": (
                None
                if target is None
                else {
                    "entry_xy": target.entry_xy,
                    "reference_xy": target.reference_xy,
                    "heading_rad": target.reference_heading_rad,
                    "standoff_m": target.standoff_m,
                    "bay_polygon": target.bay_polygon,
                    "geometry_status": target.geometry_status,
                }
            ),
        }
    approach = (
        None if bundle.approach_scene is None else bundle.approach_scene.to_metadata()
    )
    geometry_digest = _digest(
        {"slot": slot_geometry, "approach_scene": approach}
    )
    inputs = bundle.inventory.inputs
    if inputs is not None:
        occupancy_digest = _digest(
            {
                "grid": {
                    "origin": [inputs.cells.origin_x, inputs.cells.origin_y],
                    "step": inputs.cells.step_m,
                    "nx": inputs.cells.nx,
                    "ny": inputs.cells.ny,
                },
                "statuses": list(inputs.cells.statuses),
            }
        )
    elif bundle.runtime_observation is not None:
        occupancy_digest = str(
            bundle.runtime_observation.get("status_digest")
            or _digest(bundle.runtime_observation.get("status_counts") or {})
        )
    else:
        occupancy_digest = "unmeasured"
    return UpdateSignature(
        identity=identity,
        geometry_digest=geometry_digest,
        occupancy_digest=occupancy_digest,
        task_digest=_digest({"task_id": task_id, "instruction": instruction}),
        connector_required=bundle.facts.connector_required(),
        target_occupancy=(
            "NONE" if slot is None else str(slot.occupancy_status)
        ),
        source=bundle.evidence_source,
    )


def _node_sensitivity(node: SkillNode, contract: Any) -> frozenset[str]:
    components: set[str] = set()
    for binding in node.inputs:
        if binding.kind != BindingKind.CONTEXT:
            continue
        reference = str(binding.ref)
        if reference.startswith("task."):
            components.add("task")
        elif reference.startswith("scene."):
            components.add("identity")
            components |= set(
                _SCENE_REF_COMPONENTS.get(
                    reference, frozenset({"geometry", "occupancy"})
                )
            )
    if contract.execution_mode == SkillMode.MOTION:
        components |= {"identity", "geometry", "occupancy", "connector"}
    if not components:
        # Verification/gate nodes bind node outputs; their evidence is tied to
        # the bound target identity and to every inherited upstream node.
        components.add("identity")
    return frozenset(components)


def _kernel_records(record: NodeExecution) -> tuple[Mapping[str, Any], ...]:
    kernel = record.kernel
    if isinstance(kernel, Mapping):
        return (kernel,)
    if isinstance(kernel, (list, tuple)):
        return tuple(item for item in kernel if isinstance(item, Mapping))
    return ()


def _evidence_reasons(record: NodeExecution, contract: Any) -> list[str]:
    reasons: list[str] = []
    if record.state != NodeState.COMPLETED:
        reasons.append(f"prior_state:{record.state}")
        return reasons
    if record.outcome != FailureState.OK:
        reasons.append(f"prior_outcome:{record.outcome}")
    if record.attempts < 1:
        reasons.append("prior_attempts_missing")
    if contract.execution_mode == SkillMode.MOTION:
        records = _kernel_records(record)
        if not records:
            reasons.append("motion_evidence_missing")
        elif not all(item.get("status") == "completed" for item in records):
            reasons.append("motion_evidence_not_completed")
        elif not any(
            item.get("verified_via_session_history") or item.get("request_id")
            for item in records
        ):
            reasons.append("motion_evidence_identity_missing")
    elif (
        contract.output_schema
        and not record.output_summary
        and not record.artifact_refs
    ):
        reasons.append("execution_evidence_incomplete")
    return reasons


def _semantic_reasons(
    old_node: Optional[SkillNode],
    new_node: SkillNode,
    registry: SkillRegistry,
) -> list[str]:
    if old_node is None:
        return ["node_not_in_old_graph"]
    reasons: list[str] = []
    if old_node.skill_id != new_node.skill_id:
        reasons.append("skill_changed")
    if old_node.skill_version != new_node.skill_version:
        reasons.append("skill_version_changed")
    try:
        old_contract = registry.get(old_node.skill_id)
        new_contract = registry.get(new_node.skill_id)
    except KeyError:
        return reasons + ["contract_missing"]
    if old_contract.execution_mode != new_contract.execution_mode:
        reasons.append("execution_mode_changed")
    if old_node.inputs != new_node.inputs:
        reasons.append("inputs_changed")
    if old_node.depends_on != new_node.depends_on:
        reasons.append("dependencies_changed")
    if old_node.branches != new_node.branches:
        reasons.append("failure_branches_changed")
    if old_node.default_failure_policy != new_node.default_failure_policy:
        reasons.append("failure_policy_changed")
    return reasons


@dataclass(frozen=True)
class NodeUpdateDecision:
    node_id: str
    action: str
    skill_id: str
    reasons: tuple[str, ...]
    prior_state: Optional[str]
    new_state: str

    def to_metadata(self) -> dict:
        return {
            "node_id": self.node_id,
            "action": self.action,
            "skill_id": self.skill_id,
            "reasons": list(self.reasons),
            "prior_state": self.prior_state,
            "new_state": self.new_state,
        }


@dataclass(frozen=True)
class GraphUpdateResult:
    accepted: bool
    status: str
    old_graph_fingerprint: str
    new_graph_fingerprint: str
    session_id: Optional[str]
    context_revision: Optional[int]
    decisions: tuple[NodeUpdateDecision, ...]
    inherited_node_ids: tuple[str, ...]
    reset_node_ids: tuple[str, ...]
    reasons: tuple[str, ...]
    carried_state: Optional[GraphRunState] = None
    old_signature: Optional[UpdateSignature] = None
    new_signature: Optional[UpdateSignature] = None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skills.graph_update.v1",
            "accepted": self.accepted,
            "status": self.status,
            "old_graph_fingerprint": self.old_graph_fingerprint,
            "new_graph_fingerprint": self.new_graph_fingerprint,
            "session_id": self.session_id,
            "context_revision": self.context_revision,
            "inherited_node_ids": list(self.inherited_node_ids),
            "reset_node_ids": list(self.reset_node_ids),
            "reasons": list(self.reasons),
            "old_signature": (
                None if self.old_signature is None else self.old_signature.to_metadata()
            ),
            "new_signature": (
                None if self.new_signature is None else self.new_signature.to_metadata()
            ),
            "decisions": [item.to_metadata() for item in self.decisions],
        }


def _rejected(
    *,
    old_graph_fingerprint: str,
    new_graph_fingerprint: str,
    session_id: Optional[str],
    context_revision: Optional[int],
    reason: str,
    old_signature: Optional[UpdateSignature] = None,
    new_signature: Optional[UpdateSignature] = None,
) -> GraphUpdateResult:
    return GraphUpdateResult(
        accepted=False,
        status=GRAPH_UPDATE_REJECTED,
        old_graph_fingerprint=old_graph_fingerprint,
        new_graph_fingerprint=new_graph_fingerprint,
        session_id=session_id,
        context_revision=context_revision,
        decisions=(),
        inherited_node_ids=(),
        reset_node_ids=(),
        reasons=(reason,),
        carried_state=None,
        old_signature=old_signature,
        new_signature=new_signature,
    )


def update_graph_state(
    old_graph: SkillGraph,
    old_state: GraphRunState,
    new_graph: SkillGraph,
    new_validation: ValidationResult,
    *,
    old_signature: UpdateSignature,
    new_signature: UpdateSignature,
    registry: SkillRegistry,
    session_id: Optional[str] = None,
    context_revision: Optional[int] = None,
) -> GraphUpdateResult:
    """Return a new run state that inherits only valid completed nodes.

    Fail-closed on any validation failure or session change; the caller must not
    continue the old graph when the result is rejected.
    """

    if not isinstance(old_graph, SkillGraph) or not isinstance(new_graph, SkillGraph):
        raise TypeError("old_graph and new_graph must be SkillGraphs")
    if not isinstance(old_state, GraphRunState):
        raise TypeError("old_state must be a GraphRunState")
    if not isinstance(new_validation, ValidationResult):
        raise TypeError("new_validation must be a ValidationResult")
    if new_validation.graph_id != new_graph.graph_id:
        return _rejected(
            old_graph_fingerprint=old_graph.fingerprint(),
            new_graph_fingerprint=new_graph.fingerprint(),
            session_id=session_id,
            context_revision=context_revision,
            reason="validation_belongs_to_another_graph",
            old_signature=old_signature,
            new_signature=new_signature,
        )
    if not new_validation.ok:
        return _rejected(
            old_graph_fingerprint=old_graph.fingerprint(),
            new_graph_fingerprint=new_graph.fingerprint(),
            session_id=session_id,
            context_revision=context_revision,
            reason="new_graph_validation_failed",
            old_signature=old_signature,
            new_signature=new_signature,
        )
    if (
        old_state.graph_id != old_graph.graph_id
        or old_state.graph_revision != old_graph.fingerprint()
    ):
        return _rejected(
            old_graph_fingerprint=old_graph.fingerprint(),
            new_graph_fingerprint=new_graph.fingerprint(),
            session_id=session_id,
            context_revision=context_revision,
            reason="old_state_does_not_match_old_graph",
            old_signature=old_signature,
            new_signature=new_signature,
        )
    effective_session = (
        old_state.session_id if session_id is None else session_id
    )
    if (
        effective_session is not None
        and old_state.session_id is not None
        and effective_session != old_state.session_id
    ):
        return _rejected(
            old_graph_fingerprint=old_graph.fingerprint(),
            new_graph_fingerprint=new_graph.fingerprint(),
            session_id=effective_session,
            context_revision=context_revision,
            reason="session_changed",
            old_signature=old_signature,
            new_signature=new_signature,
        )
    effective_revision = (
        old_state.context_revision if context_revision is None else context_revision
    )

    decisions: dict[str, NodeUpdateDecision] = {}
    new_records: dict[str, NodeExecution] = {}
    order = new_graph.topological_order()
    for node_id in order:
        new_node = new_graph.node(node_id)
        contract = registry.get(new_node.skill_id)
        old_node = next(
            (item for item in old_graph.nodes if item.node_id == node_id), None
        )
        record = old_state.nodes.get(node_id)
        reasons: list[str] = []
        if old_node is None or record is None or record.state != NodeState.COMPLETED:
            reasons.extend(_semantic_reasons(old_node, new_node, registry))
            if record is None:
                reasons.append("no_prior_execution")
            elif record.state != NodeState.COMPLETED:
                reasons.append(f"prior_state:{record.state}")
        else:
            reasons.extend(_semantic_reasons(old_node, new_node, registry))
            if not reasons:
                reasons.extend(_evidence_reasons(record, contract))
                status = new_validation.node_statuses.get(node_id)
                if status != NodeReadiness.READY:
                    reasons.append(f"new_node_status:{status or 'missing'}")
                for component in sorted(_node_sensitivity(new_node, contract)):
                    if old_signature.component(component) != new_signature.component(
                        component
                    ):
                        if component == "connector":
                            if old_signature.connector_required != (
                                new_signature.connector_required
                            ):
                                reasons.append("connector_requirement_changed")
                        elif (
                            component == "occupancy"
                            and contract.execution_mode == SkillMode.MOTION
                            and record.state == NodeState.COMPLETED
                        ):
                            # A completed motion is evidence of what the vehicle
                            # already did. New post-execution occupancy evidence
                            # must replan the remaining nodes, not replay a
                            # motion that has already ended. Identity/geometry
                            # changes and upstream resets still invalidate it.
                            continue
                        else:
                            reasons.append(f"scene_changed:{component}")
                reset_dependencies = [
                    dependency
                    for dependency in new_node.depends_on
                    if decisions[dependency].action != ACTION_INHERIT
                ]
                if reset_dependencies:
                    reasons.append(
                        "upstream_reset:" + ",".join(sorted(reset_dependencies))
                    )
        if reasons:
            decisions[node_id] = NodeUpdateDecision(
                node_id=node_id,
                action=ACTION_RESET,
                skill_id=new_node.skill_id,
                reasons=tuple(dict.fromkeys(reasons)),
                prior_state=None if record is None else record.state,
                new_state=NodeState.PENDING,
            )
            new_records[node_id] = NodeExecution(
                node_id=node_id,
                skill_id=new_node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.PENDING,
            )
        else:
            assert record is not None and old_node is not None
            decisions[node_id] = NodeUpdateDecision(
                node_id=node_id,
                action=ACTION_INHERIT,
                skill_id=new_node.skill_id,
                reasons=("validated_evidence_and_planning_inputs",),
                prior_state=record.state,
                new_state=NodeState.COMPLETED,
            )
            new_records[node_id] = replace(
                record,
                node_id=node_id,
                skill_id=new_node.skill_id,
                execution_mode=contract.execution_mode,
            )

    inherited = tuple(
        node_id for node_id in order if decisions[node_id].action == ACTION_INHERIT
    )
    reset = tuple(
        node_id for node_id in order if decisions[node_id].action == ACTION_RESET
    )
    now = _utc_now()
    if reset:
        status = GraphSessionStatus.UPDATED
        task_outcome = "UNKNOWN"
        parking_completed = False
        finished_at = None
    else:
        status = old_state.status
        task_outcome = old_state.task_outcome
        parking_completed = old_state.parking_completed
        finished_at = old_state.finished_at
    event = {
        "event": "graph_update",
        "at": now,
        "old_graph_fingerprint": old_graph.fingerprint(),
        "new_graph_fingerprint": new_graph.fingerprint(),
        "inherited_node_ids": list(inherited),
        "reset_node_ids": list(reset),
    }
    carried = GraphRunState(
        graph_id=new_graph.graph_id,
        graph_revision=new_graph.fingerprint(),
        session_id=effective_session,
        context_revision=effective_revision,
        status=status,
        task_outcome=task_outcome,
        parking_completed=parking_completed,
        nodes=new_records,
        recovery_events=tuple(old_state.recovery_events) + (event,),
        error=None,
        started_at=old_state.started_at or now,
        finished_at=finished_at,
    )
    return GraphUpdateResult(
        accepted=True,
        status=GRAPH_UPDATE_UPDATED,
        old_graph_fingerprint=old_graph.fingerprint(),
        new_graph_fingerprint=new_graph.fingerprint(),
        session_id=effective_session,
        context_revision=effective_revision,
        decisions=tuple(decisions[node_id] for node_id in order),
        inherited_node_ids=inherited,
        reset_node_ids=reset,
        reasons=(),
        carried_state=carried,
        old_signature=old_signature,
        new_signature=new_signature,
    )