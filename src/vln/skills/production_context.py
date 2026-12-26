"""AB-03-03-02: real production objects -> GraphSessionRunner context.

The composer binds each skill input from the session context by the context
path its contract declares (for example ``run.session_context`` or
``scene.scenario``). This module assembles that context from objects that
already exist in the live session and checks every node against its own
contract before the graph runner sees it.

It owns no runtime, no registry and no session. A missing or mistyped context
value is reported as a binding failure; it is never replaced by an empty
object, a default ``VehicleSnapshot`` or synthesised geometry.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional

from .composer import VehicleSnapshot
from .contract import literal_type_ok
from .graph import BindingKind, SkillGraph
from .registry import SkillRegistry

__all__ = [
    "ContextBindingStatus",
    "NodeContextBinding",
    "ProductionGraphContext",
    "build_production_graph_context",
]

_SCALAR_PORT_TYPES = frozenset({"string", "integer", "number", "boolean"})


class ContextBindingStatus:
    READY = "READY"
    MISSING_CONTEXT = "MISSING_CONTEXT"
    INVALID_CONTEXT = "INVALID_CONTEXT"
    NOT_BOUND = "NOT_BOUND"

    ALL = frozenset({READY, MISSING_CONTEXT, INVALID_CONTEXT, NOT_BOUND})


@dataclass(frozen=True)
class NodeContextBinding:
    """How one node's declared inputs resolved against the real context."""

    node_id: str
    skill_id: str
    status: str
    required_ports: tuple[str, ...] = ()
    bound_ports: tuple[str, ...] = ()
    context_bindings: tuple[Mapping[str, Any], ...] = ()
    deferred_node_outputs: tuple[Mapping[str, Any], ...] = ()
    literal_bindings: tuple[Mapping[str, Any], ...] = ()
    missing: tuple[str, ...] = ()
    invalid: tuple[str, ...] = ()
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.status not in ContextBindingStatus.ALL:
            raise ValueError(f"unknown context binding status {self.status!r}")

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "status": self.status,
            "required_ports": list(self.required_ports),
            "bound_ports": list(self.bound_ports),
            "context_bindings": [dict(item) for item in self.context_bindings],
            "deferred_node_outputs": [
                dict(item) for item in self.deferred_node_outputs
            ],
            "literal_bindings": [dict(item) for item in self.literal_bindings],
            "missing": list(self.missing),
            "invalid": list(self.invalid),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class ProductionGraphContext:
    """The runner context plus a per-node binding audit."""

    graph_id: str
    graph_fingerprint: str
    context: Mapping[str, Any]
    node_bindings: tuple[NodeContextBinding, ...]
    ready: bool
    missing: tuple[str, ...] = ()
    invalid: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def node(self, node_id: str) -> NodeContextBinding:
        for binding in self.node_bindings:
            if binding.node_id == node_id:
                return binding
        raise KeyError(node_id)

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skills.production_graph_context.v1",
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "ready": self.ready,
            "missing": list(self.missing),
            "invalid": list(self.invalid),
            "provenance": dict(self.provenance),
            "context_paths": _context_paths(self.context),
            "node_bindings": [item.to_dict() for item in self.node_bindings],
            "semantic_note": (
                "context assembly and contract binding only; no execution, "
                "no Agent-Kernel authorization and no parking completion"
            ),
        }


def _resolve_context(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if isinstance(current, Mapping) and part in current:
            current = current[part]
        else:
            raise KeyError(path)
    return current


def _context_paths(value: Any, prefix: str = "") -> list[str]:
    paths: list[str] = []
    if isinstance(value, Mapping):
        for key, item in value.items():
            path = f"{prefix}.{key}" if prefix else str(key)
            if isinstance(item, Mapping) and item:
                paths.extend(_context_paths(item, path))
            else:
                paths.append(path)
    return sorted(paths)


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()


def build_production_graph_context(
    graph: SkillGraph,
    registry: SkillRegistry,
    *,
    task_id: str,
    session_context: Optional[Mapping[str, Any]],
    vehicle: Optional[VehicleSnapshot],
    instruction: str = "",
    scene_context: Optional[Mapping[str, Any]] = None,
    extra_context: Optional[Mapping[str, Any]] = None,
    vehicle_source: str = "SESSION_EGO_SNAPSHOT",
    context_source_labels: Optional[Mapping[str, str]] = None,
    expected_task_id: Optional[str] = None,
    expected_scene_id: Optional[str] = None,
    synthetic: bool = False,
) -> ProductionGraphContext:
    """Assemble and verify the runner context for one composed graph.

    ``session_context`` is the mapping the live stage executors consume
    (session, ego, host/bridge, scenario, state, ...). ``scene_context`` holds
    the planner-derived ``scene.*`` entries (approach scene, target, bay
    geometry, search inputs). Both are required to be real objects; an empty or
    missing mapping leaves the graph not ready instead of silently empty.
    """

    if not isinstance(graph, SkillGraph):
        raise TypeError("graph must be a SkillGraph")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank string")

    reasons: list[str] = []
    missing_global: list[str] = []
    invalid_global: list[str] = []

    if expected_task_id is not None and expected_task_id != task_id:
        invalid_global.append(
            f"TASK_ASSOCIATION_MISMATCH:{task_id}!={expected_task_id}"
        )
    if not isinstance(session_context, Mapping) or not session_context:
        missing_global.append("run.session_context")
    if not isinstance(scene_context, Mapping):
        missing_global.append("scene")
    if scene_context:
        declared_scene_id = scene_context.get("scene_id")
        if (
            expected_scene_id is not None
            and declared_scene_id is not None
            and declared_scene_id != expected_scene_id
        ):
            invalid_global.append(
                "SCENE_ASSOCIATION_MISMATCH:"
                f"{declared_scene_id}!={expected_scene_id}"
            )
    if vehicle is None:
        missing_global.append("vehicle")
    elif not isinstance(vehicle, VehicleSnapshot):
        invalid_global.append("vehicle:INVALID_TYPE")

    # A planner-driven graph carries the selected joint candidate id. The
    # runner must receive that exact candidate (identity is not re-derived from
    # the bay id or the scenario), and the graph must actually consume it.
    joint_candidate_id = graph.metadata.get("joint_candidate_id")
    if joint_candidate_id is not None:
        bound = any(
            binding.kind == BindingKind.CONTEXT
            and binding.ref == "scene.joint_candidate"
            for node in graph.nodes
            for binding in node.inputs
        )
        if not bound:
            invalid_global.append("JOINT_CANDIDATE_NOT_BOUND")
        candidate = (
            scene_context.get("joint_candidate")
            if isinstance(scene_context, Mapping)
            else None
        )
        if not isinstance(candidate, Mapping):
            missing_global.append("scene.joint_candidate")
        else:
            candidate_id = candidate.get("candidate_id")
            if candidate_id != joint_candidate_id:
                invalid_global.append(
                    "JOINT_CANDIDATE_MISMATCH:"
                    f"{candidate_id}!={joint_candidate_id}"
                )
            if candidate.get("feasible") is not True:
                invalid_global.append("JOINT_CANDIDATE_NOT_FEASIBLE")

    context: dict[str, Any] = {
        "run": {
            "session_context": (
                dict(session_context)
                if isinstance(session_context, Mapping)
                else None
            )
        },
        "task": {"task_id": task_id, "instruction": instruction},
        "scene": dict(scene_context or {}),
        "vehicle": (
            None
            if not isinstance(vehicle, VehicleSnapshot)
            else {
                "stopped": vehicle.stopped,
                "speed_mps": float(vehicle.speed_mps),
                "collision_count": int(vehicle.collision_count),
            }
        ),
    }
    if extra_context:
        for key, value in extra_context.items():
            if (
                key in context
                and isinstance(context[key], Mapping)
                and isinstance(value, Mapping)
            ):
                context[key] = {**dict(context[key]), **dict(value)}
            else:
                context[key] = value

    labels = {
        "run.session_context": "RUNTIME_QUERY",
        "task": "PLANNER_DERIVED",
        "scene": "SCENE_GEOMETRY",
        "vehicle": "RUNTIME_QUERY",
    }
    labels.update(dict(context_source_labels or {}))
    if synthetic:
        labels["task"] = "SYNTHETIC_TEST_FIXTURE"

    node_bindings: list[NodeContextBinding] = []
    for node in graph.nodes:
        contract = registry.try_get(node.skill_id)
        if contract is None:
            node_bindings.append(
                NodeContextBinding(
                    node_id=node.node_id,
                    skill_id=node.skill_id,
                    status=ContextBindingStatus.NOT_BOUND,
                    reasons=(f"SKILL_NOT_REGISTERED:{node.skill_id}",),
                )
            )
            continue

        required_ports = tuple(port.name for port in contract.required_inputs)
        bound_ports = tuple(binding.port for binding in node.inputs)
        context_bindings: list[dict] = []
        deferred: list[dict] = []
        literals: list[dict] = []
        missing: list[str] = []
        invalid: list[str] = []

        for port in contract.required_inputs:
            if port.name not in bound_ports:
                missing.append(f"{port.name}:UNBOUND")

        for binding in node.inputs:
            port = contract.input_port(binding.port)
            if port is None:
                invalid.append(f"{binding.port}:UNKNOWN_PORT")
                continue
            if binding.kind == BindingKind.LITERAL:
                if not literal_type_ok(binding.ref, port.type):
                    invalid.append(
                        f"{binding.port}:LITERAL_TYPE:{type(binding.ref).__name__}"
                    )
                literals.append(
                    {"port": binding.port, "type": port.type, "value": binding.ref}
                )
            elif binding.kind == BindingKind.NODE:
                source_id = binding.source_node_id or ""
                source_output = binding.source_output or ""
                if source_id not in graph.node_ids:
                    invalid.append(
                        f"{binding.port}:SOURCE_NODE_MISSING:{source_id}"
                    )
                    continue
                source_contract = registry.try_get(
                    graph.node(source_id).skill_id
                )
                if (
                    source_contract is None
                    or source_contract.output_port(source_output) is None
                ):
                    invalid.append(
                        f"{binding.port}:SOURCE_OUTPUT_MISSING:"
                        f"{source_id}.{source_output}"
                    )
                    continue
                deferred.append(
                    {
                        "port": binding.port,
                        "source": f"{source_id}.{source_output}",
                        "resolved_by": "graph_runtime_node_output",
                    }
                )
            else:  # context
                path = str(binding.ref)
                try:
                    value = _resolve_context(context, path)
                except KeyError:
                    missing.append(f"{binding.port}:{path}")
                    continue
                if value is None:
                    if port.required:
                        missing.append(f"{binding.port}:{path}:NONE")
                    continue
                if port.type in _SCALAR_PORT_TYPES and not literal_type_ok(
                    value, port.type
                ):
                    invalid.append(
                        f"{binding.port}:{path}:TYPE:"
                        f"{type(value).__name__}!={port.type}"
                    )
                    continue
                context_bindings.append(
                    {
                        "port": binding.port,
                        "path": path,
                        "port_type": port.type,
                        "source_label": labels.get(
                            path.split(".", 1)[0], "UNKNOWN_SOURCE"
                        ),
                        "value_digest": _digest(value)
                        if port.type in _SCALAR_PORT_TYPES
                        else None,
                    }
                )

        if invalid:
            status = ContextBindingStatus.INVALID_CONTEXT
        elif missing:
            status = ContextBindingStatus.MISSING_CONTEXT
        else:
            status = ContextBindingStatus.READY
        node_bindings.append(
            NodeContextBinding(
                node_id=node.node_id,
                skill_id=node.skill_id,
                status=status,
                required_ports=required_ports,
                bound_ports=bound_ports,
                context_bindings=tuple(context_bindings),
                deferred_node_outputs=tuple(deferred),
                literal_bindings=tuple(literals),
                missing=tuple(missing),
                invalid=tuple(invalid),
                reasons=(),
            )
        )

    missing_all = tuple(missing_global) + tuple(
        f"{item.node_id}:{value}"
        for item in node_bindings
        for value in item.missing
    )
    invalid_all = tuple(invalid_global) + tuple(
        f"{item.node_id}:{value}"
        for item in node_bindings
        for value in item.invalid
    )
    ready = not missing_all and not invalid_all

    provenance = {
        "builder": "vln.skills.production_context.build_production_graph_context",
        "vehicle_source": vehicle_source,
        "synthetic_inputs": bool(synthetic),
        "context_source_labels": labels,
        "graph_fingerprint": graph.fingerprint(),
        "session_context_digest": _digest(
            sorted(session_context) if isinstance(session_context, Mapping) else []
        ),
        "scene_context_digest": _digest(
            sorted((scene_context or {}).keys())
        ),
    }
    return ProductionGraphContext(
        graph_id=graph.graph_id,
        graph_fingerprint=graph.fingerprint(),
        context=context,
        node_bindings=tuple(node_bindings),
        ready=ready,
        missing=missing_all,
        invalid=invalid_all,
        provenance=provenance,
    )