"""Stable linkage between a composed skill graph and the episode record.

This does not introduce a second experience store. It produces one JSON record
whose keys mirror the existing ``ParkingExperience``/``SceneContext``/
``ExecutionRecord``/``VerificationRecord`` fields, and it carries the graph and
node evidence by reference (graph id + sha256 + node summaries) so a later
task can persist it through the existing episode writer.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

from .composer import CompositionResult
from .execution import GraphExecutionResult
from .validator import ValidationResult

__all__ = ["SKILL_GRAPH_EPISODE_SCHEMA", "SkillGraphEpisode"]

SKILL_GRAPH_EPISODE_SCHEMA = "vln.skill.episode.v1"
SKILL_GRAPH_SKILL_ID = "vln.skill.graph"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class SkillGraphEpisode:
    schema: str
    episode_id: str
    task_id: str
    scene_id: str
    session_id: Optional[str]
    created_at: str
    graph_id: str
    graph_sha256: str
    graph: Optional[Mapping[str, Any]]
    composition_status: str
    selected_skills: Mapping[str, str]
    rationale: tuple[str, ...]
    evidence_gaps: tuple[str, ...]
    unmet_preconditions: tuple[str, ...]
    unresolved_constraints: tuple[str, ...]
    rejected_advice: tuple[str, ...]
    facts: Mapping[str, str]
    context_types: Mapping[str, str]
    validation: Mapping[str, Any]
    execution: Optional[Mapping[str, Any]]
    kernel_authorization_refs: tuple[str, ...]
    task_outcome: str
    parking_completed: bool

    @classmethod
    def from_artifacts(
        cls,
        composition: CompositionResult,
        validation: ValidationResult,
        execution: Optional[GraphExecutionResult] = None,
        *,
        session_id: Optional[str] = None,
        created_at: Optional[str] = None,
    ) -> "SkillGraphEpisode":
        if composition.graph is None:
            graph_id = ""
            graph_sha = ""
        else:
            graph_id = composition.graph.graph_id
            graph_sha = composition.graph.fingerprint()
        execution_payload = None if execution is None else execution.to_dict()
        execution_sha = ""
        if execution_payload is not None:
            execution_sha = hashlib.sha256(
                json.dumps(execution_payload, sort_keys=True, separators=(",", ":")).encode(
                    "utf-8"
                )
            ).hexdigest()
        episode_id = "sgp-" + hashlib.sha256(
            (
                f"{graph_sha}|{validation.graph_id}|{execution_sha}|"
                f"{validation.ok}|{validation.execution_ready}"
            ).encode("utf-8")
        ).hexdigest()[:24]
        return cls(
            schema=SKILL_GRAPH_EPISODE_SCHEMA,
            episode_id=episode_id,
            task_id="" if composition.graph is None else composition.graph.task_id,
            scene_id="" if composition.graph is None else composition.graph.scene_id,
            session_id=session_id,
            created_at=created_at or _utc_now(),
            graph_id=graph_id,
            graph_sha256=graph_sha,
            graph=None if composition.graph is None else composition.graph.to_dict(),
            composition_status=composition.status,
            selected_skills=dict(composition.selected_skills),
            rationale=tuple(composition.rationale),
            evidence_gaps=tuple(composition.evidence_gaps),
            unmet_preconditions=tuple(composition.unmet_preconditions),
            unresolved_constraints=tuple(composition.unresolved_constraints),
            rejected_advice=tuple(composition.rejected_advice),
            facts=dict(composition.facts),
            context_types=dict(composition.context_types),
            validation=validation.to_dict(),
            execution=execution_payload,
            kernel_authorization_refs=(
                () if execution is None else tuple(execution.kernel_authorization_refs)
            ),
            task_outcome=(
                "UNKNOWN" if execution is None else execution.task_outcome
            ),
            parking_completed=(
                False if execution is None else bool(execution.parking_completed)
            ),
        )

    def to_dict(self) -> dict:
        return {
            "schema": self.schema,
            "episode_id": self.episode_id,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "session_id": self.session_id,
            "created_at": self.created_at,
            "graph_id": self.graph_id,
            "graph_sha256": self.graph_sha256,
            "graph": None if self.graph is None else dict(self.graph),
            "composition_status": self.composition_status,
            "selected_skills": dict(self.selected_skills),
            "rationale": list(self.rationale),
            "evidence_gaps": list(self.evidence_gaps),
            "unmet_preconditions": list(self.unmet_preconditions),
            "unresolved_constraints": list(self.unresolved_constraints),
            "rejected_advice": list(self.rejected_advice),
            "facts": dict(self.facts),
            "context_types": dict(self.context_types),
            "validation": dict(self.validation),
            "execution": self.execution,
            "kernel_authorization_refs": list(self.kernel_authorization_refs),
            "task_outcome": self.task_outcome,
            "parking_completed": self.parking_completed,
        }

    def to_episode_metadata(self) -> dict:
        """Keys aligned with the existing ``ParkingExperience`` sub-records."""

        executor = None if self.execution is None else self.execution.get("status")
        nodes = [] if self.execution is None else list(self.execution.get("nodes", ()))
        verifier_node = next(
            (node for node in nodes if node.get("node_id") == "verify_final"), None
        )
        gate_node = next(
            (node for node in nodes if node.get("node_id") == "completion_gate"), None
        )
        return {
            "schema": self.schema,
            "episode_id": self.episode_id,
            "source_session_id": self.session_id,
            "source_skill_id": SKILL_GRAPH_SKILL_ID,
            "task_id": self.task_id,
            "scene": {
                "environment_features": {
                    "scene_id": self.scene_id,
                    "composition_status": self.composition_status,
                    "evidence_gaps": list(self.evidence_gaps),
                }
            },
            "execution": {
                "skill_name": SKILL_GRAPH_SKILL_ID,
                "skill_outcome": executor or "NOT_EXECUTED",
                "workflow_outcome": self.validation.get("execution_ready"),
                "task_outcome": self.task_outcome,
                "observation_summary": {
                    "graph_id": self.graph_id,
                    "graph_sha256": self.graph_sha256,
                    "selected_skills": dict(self.selected_skills),
                    "node_count": len(nodes),
                },
                "strategy_summary": {
                    "rationale": list(self.rationale),
                    "rejected_advice": list(self.rejected_advice),
                },
                "execution_result": {
                    "status": executor,
                    "task_outcome": self.task_outcome,
                    "parking_completed": self.parking_completed,
                    "kernel_authorization_refs": list(
                        self.kernel_authorization_refs
                    ),
                },
            },
            "verification": {
                "verification_status": (
                    "verified"
                    if gate_node is not None
                    and gate_node.get("outcome") == "OK"
                    and gate_node.get("output_summary", {}).get("parking_completed")
                    is True
                    else "not_verified"
                ),
                "verifier_result": verifier_node,
                "completion_gate_result": gate_node,
                # No motion was executed by this framework run, so no collision
                # evidence exists. None is honest; 0 would be an invented result.
                "collision_count": None,
                "verification_evidence_refs": [
                    ref
                    for ref in (self.graph_id, self.graph_sha256)
                    if ref
                ],
            },
            "graph_ref": {
                "graph_id": self.graph_id,
                "graph_sha256": self.graph_sha256,
            },
        }

    def write(self, path: str | Path) -> Path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(self.to_dict(), indent=2, sort_keys=True, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
        return target
