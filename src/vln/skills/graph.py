"""Machine-readable skill graph.

The graph is a DAG of skill nodes with typed input bindings, conditional
failure branches and explicit terminal nodes. It is data only: building or
serialising a graph performs no planning and no motion.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from .contract import BranchAction, FailureState, SkillMode, summarize

__all__ = [
    "BindingKind",
    "ConditionalBranch",
    "GraphCycleError",
    "GraphStructureError",
    "InputBinding",
    "SkillGraph",
    "SkillNode",
    "FailurePolicy",
]


class GraphStructureError(ValueError):
    """The graph is not a well-formed DAG."""


class GraphCycleError(GraphStructureError):
    """The dependency edges contain a cycle."""


class BindingKind:
    CONTEXT = "context"
    NODE = "node"
    LITERAL = "literal"

    ALL = frozenset({CONTEXT, NODE, LITERAL})


class FailurePolicy:
    FAIL_GRAPH = "fail_graph"
    SAFE_STOP = "safe_stop"
    RETRY_BOUNDED = "retry_bounded"
    BRANCH = "branch"

    ALL = frozenset({FAIL_GRAPH, SAFE_STOP, RETRY_BOUNDED, BRANCH})


@dataclass(frozen=True)
class InputBinding:
    """One input port of a node, bound to context, another node or a literal."""

    port: str
    kind: str
    ref: Any

    def __post_init__(self) -> None:
        if type(self.port) is not str or not self.port.strip():
            raise GraphStructureError("binding port must be non-blank")
        if self.kind not in BindingKind.ALL:
            raise GraphStructureError(f"unknown binding kind {self.kind!r}")
        if self.kind == BindingKind.NODE:
            if (
                not isinstance(self.ref, str)
                or self.ref.count(".") != 1
                or not all(part.strip() for part in self.ref.split("."))
            ):
                raise GraphStructureError(
                    f"node binding for {self.port!r} must be 'node_id.output_port'"
                )
        if self.kind == BindingKind.CONTEXT:
            if type(self.ref) is not str or not self.ref.strip():
                raise GraphStructureError("context binding path must be non-blank")

    @classmethod
    def from_context(cls, port: str, path: str) -> "InputBinding":
        return cls(port=port, kind=BindingKind.CONTEXT, ref=path)

    @classmethod
    def from_node(cls, port: str, node_id: str, output: str) -> "InputBinding":
        return cls(port=port, kind=BindingKind.NODE, ref=f"{node_id}.{output}")

    @classmethod
    def literal(cls, port: str, value: Any) -> "InputBinding":
        return cls(port=port, kind=BindingKind.LITERAL, ref=value)

    @property
    def source_node_id(self) -> Optional[str]:
        if self.kind != BindingKind.NODE:
            return None
        return str(self.ref).split(".", 1)[0]

    @property
    def source_output(self) -> Optional[str]:
        if self.kind != BindingKind.NODE:
            return None
        return str(self.ref).split(".", 1)[1]

    def to_dict(self) -> dict:
        ref = self.ref if self.kind == BindingKind.LITERAL else summarize(self.ref, max_depth=3)
        return {"port": self.port, "kind": self.kind, "ref": ref}

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "InputBinding":
        return cls(port=payload["port"], kind=payload["kind"], ref=payload["ref"])


@dataclass(frozen=True)
class ConditionalBranch:
    """A declared response to one failure state of a node."""

    on_failure: str
    action: str
    target_node_id: Optional[str] = None
    max_attempts: int = 0
    note: str = ""

    def __post_init__(self) -> None:
        if self.on_failure not in FailureState.FAILURES:
            raise GraphStructureError(
                f"branch on_failure must be a failure state: {self.on_failure!r}"
            )
        if self.action not in BranchAction.ALL:
            raise GraphStructureError(f"unknown branch action {self.action!r}")
        if self.action in (
            BranchAction.REOBSERVE,
            BranchAction.ALT_PLAN,
            BranchAction.RETRY,
        ):
            if type(self.target_node_id) is not str or not self.target_node_id.strip():
                raise GraphStructureError(
                    f"{self.action} branch must name a target node"
                )
        else:
            if self.target_node_id is not None:
                raise GraphStructureError(
                    f"{self.action} branch must not name a target node"
                )
        if self.action == BranchAction.RETRY:
            if type(self.max_attempts) is not int or not 1 <= self.max_attempts <= 3:
                raise GraphStructureError(
                    "a retry branch must declare max_attempts in [1, 3]"
                )
        elif self.max_attempts != 0:
            raise GraphStructureError("only retry branches may declare max_attempts")

    def to_dict(self) -> dict:
        return {
            "on_failure": self.on_failure,
            "action": self.action,
            "target_node_id": self.target_node_id,
            "max_attempts": self.max_attempts,
            "note": self.note,
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "ConditionalBranch":
        return cls(
            on_failure=payload["on_failure"],
            action=payload["action"],
            target_node_id=payload.get("target_node_id"),
            max_attempts=int(payload.get("max_attempts", 0)),
            note=str(payload.get("note", "")),
        )


@dataclass(frozen=True)
class SkillNode:
    """One node in the graph: a skill, its bindings and its failure handling."""

    node_id: str
    skill_id: str
    skill_version: str
    inputs: tuple[InputBinding, ...] = ()
    depends_on: tuple[str, ...] = ()
    branches: tuple[ConditionalBranch, ...] = ()
    default_failure_policy: str = FailurePolicy.FAIL_GRAPH
    rationale: str = ""
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.node_id) is not str or not self.node_id.strip():
            raise GraphStructureError("node_id must be non-blank")
        if type(self.skill_id) is not str or not self.skill_id.strip():
            raise GraphStructureError("skill_id must be non-blank")
        if self.default_failure_policy not in FailurePolicy.ALL:
            raise GraphStructureError(
                f"unknown failure policy {self.default_failure_policy!r}"
            )
        ports = [binding.port for binding in self.inputs]
        if len(set(ports)) != len(ports):
            raise GraphStructureError(f"node {self.node_id} binds a port twice")
        if self.node_id in self.depends_on:
            raise GraphStructureError(f"node {self.node_id} depends on itself")
        if len(set(self.depends_on)) != len(self.depends_on):
            raise GraphStructureError(f"node {self.node_id} repeats a dependency")
        failure_actions: dict[str, str] = {}
        for branch in self.branches:
            if branch.on_failure in failure_actions:
                raise GraphStructureError(
                    f"node {self.node_id} branches {branch.on_failure!r} twice"
                )
            failure_actions[branch.on_failure] = branch.action

    def binding(self, port: str) -> Optional[InputBinding]:
        for binding in self.inputs:
            if binding.port == port:
                return binding
        return None

    def branch_for(self, failure_state: str) -> Optional[ConditionalBranch]:
        for branch in self.branches:
            if branch.on_failure == failure_state:
                return branch
        return None

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "skill_version": self.skill_version,
            "inputs": [binding.to_dict() for binding in self.inputs],
            "depends_on": list(self.depends_on),
            "branches": [branch.to_dict() for branch in self.branches],
            "default_failure_policy": self.default_failure_policy,
            "rationale": self.rationale,
            "metadata": summarize(self.metadata, max_depth=3),
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "SkillNode":
        return cls(
            node_id=payload["node_id"],
            skill_id=payload["skill_id"],
            skill_version=payload["skill_version"],
            inputs=tuple(InputBinding.from_dict(item) for item in payload.get("inputs", ())),
            depends_on=tuple(payload.get("depends_on", ())),
            branches=tuple(
                ConditionalBranch.from_dict(item) for item in payload.get("branches", ())
            ),
            default_failure_policy=payload.get("default_failure_policy", FailurePolicy.FAIL_GRAPH),
            rationale=str(payload.get("rationale", "")),
            metadata=dict(payload.get("metadata", {})),
        )


@dataclass(frozen=True)
class SkillGraph:
    """A composition result: one task, one scene, one executable DAG."""

    graph_id: str
    task_id: str
    scene_id: str
    nodes: tuple[SkillNode, ...]
    terminal_node_ids: tuple[str, ...]
    entry_node_ids: tuple[str, ...] = ()
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.graph_id) is not str or not self.graph_id.strip():
            raise GraphStructureError("graph_id must be non-blank")
        if type(self.task_id) is not str or not self.task_id.strip():
            raise GraphStructureError("task_id must be non-blank")
        if type(self.scene_id) is not str or not self.scene_id.strip():
            raise GraphStructureError("scene_id must be non-blank")
        if not self.nodes:
            raise GraphStructureError("a graph needs at least one node")
        ids = [node.node_id for node in self.nodes]
        if len(set(ids)) != len(ids):
            raise GraphStructureError("node ids must be unique")
        known = set(ids)
        for node in self.nodes:
            missing = [item for item in node.depends_on if item not in known]
            if missing:
                raise GraphStructureError(
                    f"node {node.node_id} depends on unknown nodes {missing}"
                )
        for node_id in (*self.terminal_node_ids, *self.entry_node_ids):
            if node_id not in known:
                raise GraphStructureError(f"unknown node id {node_id!r}")
        if not self.terminal_node_ids:
            raise GraphStructureError("a graph needs at least one terminal node")
        # Fail early on cycles; the validator reports the same condition with
        # node-level context.
        self.topological_order()

    def node(self, node_id: str) -> SkillNode:
        for node in self.nodes:
            if node.node_id == node_id:
                return node
        raise KeyError(node_id)

    @property
    def node_ids(self) -> tuple[str, ...]:
        return tuple(node.node_id for node in self.nodes)

    def topological_order(self) -> tuple[str, ...]:
        """Deterministic Kahn order; raises on missing edges and cycles."""

        indegree = {node.node_id: len(node.depends_on) for node in self.nodes}
        dependents: dict[str, list[str]] = {node.node_id: [] for node in self.nodes}
        for node in self.nodes:
            for dependency in node.depends_on:
                if dependency not in dependents:
                    raise GraphStructureError(
                        f"node {node.node_id} depends on unknown node {dependency!r}"
                    )
                dependents[dependency].append(node.node_id)
        ready = sorted([node_id for node_id, degree in indegree.items() if degree == 0])
        order: list[str] = []
        while ready:
            current = ready.pop(0)
            order.append(current)
            for dependent in sorted(dependents[current]):
                indegree[dependent] -= 1
                if indegree[dependent] == 0:
                    ready.append(dependent)
                    ready.sort()
        if len(order) != len(self.nodes):
            unresolved = sorted(set(self.node_ids) - set(order))
            raise GraphCycleError(
                f"dependency cycle among nodes {unresolved}"
            )
        return tuple(order)

    def transitive_dependencies(self, node_id: str) -> frozenset[str]:
        node = self.node(node_id)
        seen: set[str] = set()
        stack = list(node.depends_on)
        while stack:
            current = stack.pop()
            if current in seen:
                continue
            seen.add(current)
            stack.extend(self.node(current).depends_on)
        return frozenset(seen)

    def dependents_of(self, node_id: str) -> frozenset[str]:
        return frozenset(
            node.node_id
            for node in self.nodes
            if node_id in self.transitive_dependencies(node.node_id)
        )

    def nodes_with_mode(self, mode: str) -> tuple[SkillNode, ...]:
        # The skill's mode lives in its contract; callers that need mode-aware
        # checks pass the registry to the validator. This helper only filters
        # by a mode recorded in node metadata.
        return tuple(
            node for node in self.nodes if node.metadata.get("execution_mode") == mode
        )

    def structure_fingerprint(self) -> str:
        """Hash of the graph topology only (scene/task ids are excluded).

        Two scenes with the same constraints but different ids must produce the
        same fingerprint; that is the check that composition is scene-driven
        and not keyed on a scene name.
        """

        payload = [
            {
                "node_id": node.node_id,
                "skill_id": node.skill_id,
                "skill_version": node.skill_version,
                "inputs": [
                    {"port": b.port, "kind": b.kind, "ref": b.ref}
                    for b in node.inputs
                ],
                "depends_on": list(node.depends_on),
                "branches": [branch.to_dict() for branch in node.branches],
                "default_failure_policy": node.default_failure_policy,
            }
            for node in sorted(self.nodes, key=lambda item: item.node_id)
        ]
        encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(encoded).hexdigest()

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.graph.v1",
            "graph_id": self.graph_id,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "nodes": [node.to_dict() for node in self.nodes],
            "terminal_node_ids": list(self.terminal_node_ids),
            "entry_node_ids": list(self.entry_node_ids),
            "metadata": summarize(self.metadata, max_depth=3),
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "SkillGraph":
        return cls(
            graph_id=payload["graph_id"],
            task_id=payload["task_id"],
            scene_id=payload["scene_id"],
            nodes=tuple(SkillNode.from_dict(item) for item in payload["nodes"]),
            terminal_node_ids=tuple(payload["terminal_node_ids"]),
            entry_node_ids=tuple(payload.get("entry_node_ids", ())),
            metadata=dict(payload.get("metadata", {})),
        )

    def canonical_json(self) -> str:
        return json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":"))

    def fingerprint(self) -> str:
        return hashlib.sha256(self.canonical_json().encode("utf-8")).hexdigest()
