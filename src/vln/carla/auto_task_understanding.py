"""AB-03-02-03: autonomous parking Task Understanding and Grounding.

The module turns one natural-language parking instruction plus an existing
:class:`~vln.carla.scene_constraints.SceneConstraintSet` and optional
:class:`~vln.carla.runtime_scene_state.RuntimeSceneState` into a machine-usable
parking task definition.

Division of responsibility (deliberate and strict):

* Taichu (through the existing local model service) interprets the user
  instruction and emits the existing ``TaskUnderstanding`` line block. Its
  answer is untrusted text.
* Deterministic code validates that text, cross-checks it against the existing
  deterministic ``ParkingGoal`` / ``ParkingInstruction`` parsers, applies the
  scene/runtime filters and decides readiness.
* Candidate identity is never re-derived: every candidate result references the
  original ``constraint_candidate_key`` / ``original_candidate_id``.

Evidence semantics are preserved end to end:

* occupancy stays ``CLEAR_AT_TESTED_QUERY / OCCUPIED / UNKNOWN / OUTSIDE``;
* ``CLEAR_AT_TESTED_QUERY`` is never promoted to ``VACANT``;
* ``UNKNOWN`` and conflicts are not resolved by the model;
* no target is bound and no execution is authorized here (AB-03-02-04 owns
  target binding).

The module is stdlib-only; the CARLA connector and the model backend are
injected by the caller.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.runtime_scene_state import (
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_OUTSIDE,
    STATE_UNKNOWN,
    RuntimeSceneState,
    slot_status_to_runtime_status,
)
from vln.carla.scene_constraints import (
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    CANDIDATE_UNKNOWN,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.task_decision_guard import (
    evaluate_constraint_provenance,
    sanitize_task_understanding,
    user_floor_constraint,
)
from vln.nav.parking_request import (
    LANDMARK_NEAR_EXIT,
    OCCUPANCY_UNSPECIFIED,
    SIDE_AHEAD,
    SIDE_LEFT,
    SIDE_RIGHT,
    SIDE_UNSPECIFIED,
    ParkingInstruction,
    ParkingInstructionError,
    parse_entry_direction,
    parse_parking_instruction,
)
from vln.parking.goal_understanding import (
    ACTION_PARK,
    TARGET_SELECTION_ANY_AVAILABLE,
    TARGET_SELECTION_CONSTRAINTS,
    TARGET_SELECTION_EXPLICIT_BAY,
    TARGET_SELECTION_NEAREST_AVAILABLE,
    ParkingGoal,
    parse_deterministic_goal,
)
from vln.parking.session_decision import (
    AUTONOMOUS_VALET_PARKING,
    TaskUnderstanding,
    TaskUnderstandingAction,
    TaskUnderstandingParseError,
    parse_task_understanding,
)

__all__ = [
    "TASK_SCHEMA_VERSION",
    "UNDERSTANDING_COMPLETE",
    "UNDERSTANDING_MODEL_CALL_FAILED",
    "UNDERSTANDING_MODEL_OUTPUT_INVALID",
    "UNDERSTANDING_INTERPRETATION_CONFLICT",
    "GROUNDING_CANDIDATE_SET_READY",
    "GROUNDING_PENDING_RUNTIME_STATE",
    "GROUNDING_PENDING_OCCUPANCY_EVIDENCE",
    "GROUNDING_PENDING_SIDE_EVIDENCE",
    "GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE",
    "GROUNDING_NO_GEOMETRIC_CANDIDATE",
    "GROUNDING_MODEL_SAFE_STOP",
    "GROUNDING_MODEL_OUTPUT_INVALID",
    "GROUNDING_MODEL_CALL_FAILED",
    "GROUNDING_INTERPRETATION_CONFLICT",
    "READY_FOR_TARGET_GROUNDING",
    "BLOCKED_TARGET_GROUNDING",
    "PLANNING_BLOCKED_TASK_UNDERSTANDING",
    "PLANNING_BLOCKED_RUNTIME_STATE",
    "PLANNING_BLOCKED_NO_CANDIDATE",
    "PLANNING_BLOCKED_OCCUPANCY_EVIDENCE",
    "PLANNING_BLOCKED_TARGET_BINDING_REQUIRED",
    "ELIGIBLE_FOR_VERIFICATION",
    "EXCLUDED_CANDIDATE_STATUS",
    "EXCLUDED_OCCUPIED",
    "EXCLUDED_FLOOR_MISMATCH",
    "EXCLUDED_SIDE_MISMATCH",
    "EXCLUDED_VEHICLE_TOO_LARGE",
    "EXCLUDED_ENTRY_SIDE_MISMATCH",
    "PENDING_RUNTIME_EVIDENCE",
    "PENDING_OCCUPANCY_EVIDENCE",
    "PENDING_SIDE_EVIDENCE",
    "PENDING_ENTRY_SIDE_EVIDENCE",
    "PENDING_CANDIDATE_GEOMETRY",
    "PENDING_CONFLICT_RESOLUTION",
    "NOT_EVALUATED",
    "ParkingTaskFilters",
    "CandidateTaskGrounding",
    "AutonomousParkingTask",
    "build_task_understanding_prompt",
    "taichu_text_generator",
    "taichu_vision_callable",
    "taichu_vision_generator",
    "understand_parking_task",
    "autonomous_parking_task_from_metadata",
    "load_autonomous_parking_task",
]

TASK_SCHEMA_VERSION = "1"

UNDERSTANDING_COMPLETE = "COMPLETE"
UNDERSTANDING_MODEL_CALL_FAILED = "MODEL_CALL_FAILED"
UNDERSTANDING_MODEL_OUTPUT_INVALID = "MODEL_OUTPUT_INVALID"
UNDERSTANDING_INTERPRETATION_CONFLICT = "INTERPRETATION_CONFLICT"

GROUNDING_CANDIDATE_SET_READY = "CANDIDATE_SET_READY"
GROUNDING_PENDING_RUNTIME_STATE = "PENDING_RUNTIME_STATE"
GROUNDING_PENDING_OCCUPANCY_EVIDENCE = "PENDING_OCCUPANCY_EVIDENCE"
GROUNDING_PENDING_SIDE_EVIDENCE = "PENDING_SIDE_EVIDENCE"
GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE = "TASK_INCOMPATIBLE_WITH_SCENE"
GROUNDING_NO_GEOMETRIC_CANDIDATE = "NO_GEOMETRIC_CANDIDATE"
GROUNDING_MODEL_SAFE_STOP = "MODEL_SAFE_STOP"
GROUNDING_MODEL_OUTPUT_INVALID = "MODEL_OUTPUT_INVALID"
GROUNDING_MODEL_CALL_FAILED = "MODEL_CALL_FAILED"
GROUNDING_INTERPRETATION_CONFLICT = "INTERPRETATION_CONFLICT"

READY_FOR_TARGET_GROUNDING = "READY_FOR_TARGET_GROUNDING"
BLOCKED_TARGET_GROUNDING = "BLOCKED_TARGET_GROUNDING"

PLANNING_BLOCKED_TASK_UNDERSTANDING = "BLOCKED_TASK_UNDERSTANDING"
PLANNING_BLOCKED_RUNTIME_STATE = "BLOCKED_RUNTIME_STATE"
PLANNING_BLOCKED_NO_CANDIDATE = "BLOCKED_NO_CANDIDATE"
PLANNING_BLOCKED_OCCUPANCY_EVIDENCE = "BLOCKED_OCCUPANCY_EVIDENCE"
PLANNING_BLOCKED_TARGET_BINDING_REQUIRED = "BLOCKED_TARGET_BINDING_REQUIRED"

ELIGIBLE_FOR_VERIFICATION = "CANDIDATE_FOR_VERIFICATION"
EXCLUDED_CANDIDATE_STATUS = "EXCLUDED_CANDIDATE_STATUS"
EXCLUDED_OCCUPIED = "EXCLUDED_OCCUPIED"
EXCLUDED_FLOOR_MISMATCH = "EXCLUDED_FLOOR_MISMATCH"
EXCLUDED_SIDE_MISMATCH = "EXCLUDED_SIDE_MISMATCH"
EXCLUDED_VEHICLE_TOO_LARGE = "EXCLUDED_VEHICLE_TOO_LARGE"
EXCLUDED_ENTRY_SIDE_MISMATCH = "EXCLUDED_ENTRY_SIDE_MISMATCH"
PENDING_RUNTIME_EVIDENCE = "PENDING_RUNTIME_EVIDENCE"
PENDING_OCCUPANCY_EVIDENCE = "PENDING_OCCUPANCY_EVIDENCE"
PENDING_SIDE_EVIDENCE = "PENDING_SIDE_EVIDENCE"
PENDING_ENTRY_SIDE_EVIDENCE = "PENDING_ENTRY_SIDE_EVIDENCE"
PENDING_CANDIDATE_GEOMETRY = "PENDING_CANDIDATE_GEOMETRY"
PENDING_CONFLICT_RESOLUTION = "PENDING_CONFLICT_RESOLUTION"
NOT_EVALUATED = "NOT_EVALUATED"

MODEL_OBSERVATION_MAX_CANDIDATES = 40
_WS_RE = re.compile(r"\s+")


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: object) -> str:
    payload = json.dumps(value, sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _dedupe(items: Sequence[str]) -> tuple[str, ...]:
    seen: set[str] = set()
    ordered: list[str] = []
    for item in items:
        text = str(item).strip()
        if text and text not in seen:
            seen.add(text)
            ordered.append(text)
    return tuple(ordered)


# --------------------------------------------------------------------------- #
# Data contracts
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ParkingTaskFilters:
    """Machine-usable task conditions after validation against the scene."""

    target_selection: str
    target_bay_id: Optional[str]
    floor_requirement: Optional[str]
    floor_requirement_status: str
    side_requirement: str
    side_requirement_source: str
    occupancy_requirement: str
    landmark_requirement: str
    preferred_entry_side: str
    vehicle_length_m: Optional[float]
    vehicle_width_m: Optional[float]
    ego_heading_deg: Optional[float]

    def __post_init__(self) -> None:
        _nonblank(self.target_selection, "target_selection")
        if self.floor_requirement_status not in (
            "CONFIRMED",
            "UNKNOWN",
            "INVALID",
        ):
            raise ValueError(
                f"unknown floor requirement status "
                f"{self.floor_requirement_status!r}"
            )
        if self.floor_requirement is not None:
            _nonblank(self.floor_requirement, "floor_requirement")
        if self.preferred_entry_side not in (
            "LEFT",
            "RIGHT",
            "FRONT",
            "BACK",
            "UNKNOWN",
            "",
        ):
            raise ValueError(
                f"unsupported entry side {self.preferred_entry_side!r}"
            )
        for name in ("vehicle_length_m", "vehicle_width_m"):
            value = getattr(self, name)
            if value is not None and _finite(value, name) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.ego_heading_deg is not None:
            _finite(self.ego_heading_deg, "ego_heading_deg")

    def to_metadata(self) -> dict:
        return {
            "target_selection": self.target_selection,
            "target_bay_id": self.target_bay_id,
            "floor_requirement": self.floor_requirement,
            "floor_requirement_status": self.floor_requirement_status,
            "side_requirement": self.side_requirement,
            "side_requirement_source": self.side_requirement_source,
            "occupancy_requirement": self.occupancy_requirement,
            "landmark_requirement": self.landmark_requirement,
            "preferred_entry_side": self.preferred_entry_side,
            "vehicle_dimensions_m": {
                "length": self.vehicle_length_m,
                "width": self.vehicle_width_m,
            },
            "ego_heading_deg": self.ego_heading_deg,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "ParkingTaskFilters":
        dimensions = value.get("vehicle_dimensions_m") or {}
        return cls(
            target_selection=str(value["target_selection"]),
            target_bay_id=value.get("target_bay_id"),
            floor_requirement=value.get("floor_requirement"),
            floor_requirement_status=str(
                value.get("floor_requirement_status", "UNKNOWN")
            ),
            side_requirement=str(value.get("side_requirement", SIDE_UNSPECIFIED)),
            side_requirement_source=str(
                value.get("side_requirement_source", "unavailable")
            ),
            occupancy_requirement=str(
                value.get("occupancy_requirement", OCCUPANCY_UNSPECIFIED)
            ),
            landmark_requirement=str(value.get("landmark_requirement", "")),
            preferred_entry_side=str(
                value.get("preferred_entry_side", "UNKNOWN")
            ),
            vehicle_length_m=(
                None
                if dimensions.get("length") is None
                else float(dimensions["length"])
            ),
            vehicle_width_m=(
                None
                if dimensions.get("width") is None
                else float(dimensions["width"])
            ),
            ego_heading_deg=(
                None
                if value.get("ego_heading_deg") is None
                else float(value["ego_heading_deg"])
            ),
        )


@dataclass(frozen=True)
class CandidateTaskGrounding:
    """One candidate's task-level eligibility; geometry is referenced, not copied."""

    constraint_candidate_key: str
    original_candidate_id: str
    level_id: str
    candidate_status: str
    eligibility: str
    occupancy_status: str
    tested_query_status: str
    coverage_status: str
    conflict: bool
    floor_match: Optional[bool]
    side_match: Optional[bool]
    vehicle_size_match: Optional[bool]
    entry_side_match: Optional[bool]
    runtime_association_status: Optional[str]
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        _nonblank(self.original_candidate_id, "original_candidate_id")
        _nonblank(self.level_id, "level_id")
        allowed = {
            ELIGIBLE_FOR_VERIFICATION,
            EXCLUDED_CANDIDATE_STATUS,
            EXCLUDED_OCCUPIED,
            EXCLUDED_FLOOR_MISMATCH,
            EXCLUDED_SIDE_MISMATCH,
            EXCLUDED_VEHICLE_TOO_LARGE,
            EXCLUDED_ENTRY_SIDE_MISMATCH,
            PENDING_RUNTIME_EVIDENCE,
            PENDING_OCCUPANCY_EVIDENCE,
            PENDING_SIDE_EVIDENCE,
            PENDING_ENTRY_SIDE_EVIDENCE,
            PENDING_CANDIDATE_GEOMETRY,
            PENDING_CONFLICT_RESOLUTION,
            NOT_EVALUATED,
        }
        if self.eligibility not in allowed:
            raise ValueError(f"unknown eligibility {self.eligibility!r}")
        if self.occupancy_status not in (
            STATE_CLEAR_AT_TESTED_QUERY,
            STATE_OCCUPIED,
            STATE_UNKNOWN,
            STATE_OUTSIDE,
        ):
            raise ValueError(
                f"unsupported occupancy status {self.occupancy_status!r}"
            )
        for name in (
            "floor_match",
            "side_match",
            "vehicle_size_match",
            "entry_side_match",
        ):
            value = getattr(self, name)
            if value is not None and type(value) is not bool:
                raise ValueError(f"{name} must be bool or None")
        if type(self.conflict) is not bool:
            raise ValueError("conflict must be a bool")

    def to_metadata(self) -> dict:
        return {
            "constraint_candidate_key": self.constraint_candidate_key,
            "original_candidate_id": self.original_candidate_id,
            "level_id": self.level_id,
            "candidate_status": self.candidate_status,
            "candidate_geometry_copied": False,
            "eligibility": self.eligibility,
            "occupancy_status": self.occupancy_status,
            "tested_query_status": self.tested_query_status,
            "coverage_status": self.coverage_status,
            "conflict": self.conflict,
            "floor_match": self.floor_match,
            "side_match": self.side_match,
            "vehicle_size_match": self.vehicle_size_match,
            "entry_side_match": self.entry_side_match,
            "runtime_association_status": self.runtime_association_status,
            "reasons": list(self.reasons),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "CandidateTaskGrounding":
        return cls(
            constraint_candidate_key=str(value["constraint_candidate_key"]),
            original_candidate_id=str(value["original_candidate_id"]),
            level_id=str(value["level_id"]),
            candidate_status=str(value["candidate_status"]),
            eligibility=str(value["eligibility"]),
            occupancy_status=str(value.get("occupancy_status", STATE_UNKNOWN)),
            tested_query_status=str(value.get("tested_query_status", STATE_UNKNOWN)),
            coverage_status=str(value.get("coverage_status", "UNKNOWN")),
            conflict=bool(value.get("conflict", False)),
            floor_match=value.get("floor_match"),
            side_match=value.get("side_match"),
            vehicle_size_match=value.get("vehicle_size_match"),
            entry_side_match=value.get("entry_side_match"),
            runtime_association_status=value.get("runtime_association_status"),
            reasons=tuple(str(item) for item in value.get("reasons", ())),
        )


@dataclass(frozen=True)
class AutonomousParkingTask:
    """Structured task definition; not a binding, plan or execution permit."""

    schema_version: str
    task_id: str
    task_type: str
    instruction: str
    understanding_status: str
    model_understanding: Optional[TaskUnderstanding]
    parking_goal: Optional[ParkingGoal]
    parking_instruction: Optional[ParkingInstruction]
    filters: ParkingTaskFilters
    candidate_grounding: tuple[CandidateTaskGrounding, ...]
    scene_reference: dict
    runtime_reference: dict
    confirmed_conditions: tuple[str, ...]
    unconfirmed_conditions: tuple[str, ...]
    unknown_conditions: tuple[str, ...]
    conflicts: tuple[str, ...]
    missing_evidence: tuple[str, ...]
    grounding_status: str
    grounding_readiness: str
    planning_readiness: str
    reasons: tuple[str, ...]
    taichu_called: bool
    model_duration_ms: Optional[float]
    raw_model_output: str
    prompt_metadata: dict
    source_paths: dict
    created_at_utc: str
    limitations: tuple[str, ...]
    constraint_provenance: Optional[dict] = None

    def __post_init__(self) -> None:
        if self.schema_version != TASK_SCHEMA_VERSION:
            raise ValueError("unexpected task schema version")
        _nonblank(self.task_id, "task_id")
        _nonblank(self.task_type, "task_type")
        _nonblank(self.instruction, "instruction")
        if self.understanding_status not in (
            UNDERSTANDING_COMPLETE,
            UNDERSTANDING_MODEL_CALL_FAILED,
            UNDERSTANDING_MODEL_OUTPUT_INVALID,
            UNDERSTANDING_INTERPRETATION_CONFLICT,
        ):
            raise ValueError(
                f"unknown understanding status {self.understanding_status!r}"
            )
        if self.grounding_status not in (
            GROUNDING_CANDIDATE_SET_READY,
            GROUNDING_PENDING_RUNTIME_STATE,
            GROUNDING_PENDING_OCCUPANCY_EVIDENCE,
            GROUNDING_PENDING_SIDE_EVIDENCE,
            GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE,
            GROUNDING_NO_GEOMETRIC_CANDIDATE,
            GROUNDING_MODEL_SAFE_STOP,
            GROUNDING_MODEL_OUTPUT_INVALID,
            GROUNDING_MODEL_CALL_FAILED,
            GROUNDING_INTERPRETATION_CONFLICT,
        ):
            raise ValueError(f"unknown grounding status {self.grounding_status!r}")
        if self.grounding_readiness not in (
            READY_FOR_TARGET_GROUNDING,
            BLOCKED_TARGET_GROUNDING,
        ):
            raise ValueError(
                f"unknown grounding readiness {self.grounding_readiness!r}"
            )
        if self.planning_readiness not in (
            PLANNING_BLOCKED_TASK_UNDERSTANDING,
            PLANNING_BLOCKED_RUNTIME_STATE,
            PLANNING_BLOCKED_NO_CANDIDATE,
            PLANNING_BLOCKED_OCCUPANCY_EVIDENCE,
            PLANNING_BLOCKED_TARGET_BINDING_REQUIRED,
        ):
            raise ValueError(
                f"unknown planning readiness {self.planning_readiness!r}"
            )
        if self.planning_readiness != PLANNING_BLOCKED_TARGET_BINDING_REQUIRED and (
            self.grounding_status == GROUNDING_CANDIDATE_SET_READY
        ):
            raise ValueError(
                "a ready candidate set still needs AB-03-02-04 target binding"
            )
        if type(self.taichu_called) is not bool:
            raise ValueError("taichu_called must be a bool")
        if self.model_duration_ms is not None:
            _finite(self.model_duration_ms, "model_duration_ms")
            if self.model_duration_ms < 0:
                raise ValueError("model_duration_ms must be non-negative")
        if self.constraint_provenance is not None and not isinstance(
            self.constraint_provenance, Mapping
        ):
            raise ValueError("constraint_provenance must be an object or None")

    @property
    def eligible_candidate_keys(self) -> tuple[str, ...]:
        return tuple(
            item.constraint_candidate_key
            for item in self.candidate_grounding
            if item.eligibility == ELIGIBLE_FOR_VERIFICATION
        )

    def candidate_by_key(self, key: str) -> CandidateTaskGrounding:
        for item in self.candidate_grounding:
            if item.constraint_candidate_key == key:
                return item
        raise KeyError(key)

    def to_metadata(self) -> dict:
        counts: dict[str, int] = {}
        for item in self.candidate_grounding:
            counts[item.eligibility] = counts.get(item.eligibility, 0) + 1
        return {
            "schema_version": self.schema_version,
            "task_id": self.task_id,
            "task_type": self.task_type,
            "instruction": self.instruction,
            "understanding_status": self.understanding_status,
            "model_understanding": (
                None
                if self.model_understanding is None
                else self.model_understanding.to_metadata()
            ),
            "parking_goal": (
                None if self.parking_goal is None else self.parking_goal.to_metadata()
            ),
            "parking_instruction": (
                None
                if self.parking_instruction is None
                else self.parking_instruction.to_metadata()
            ),
            "filters": self.filters.to_metadata(),
            "candidate_grounding": [
                item.to_metadata() for item in self.candidate_grounding
            ],
            "candidate_eligibility_counts": counts,
            "eligible_candidate_keys": list(self.eligible_candidate_keys),
            "scene_reference": dict(self.scene_reference),
            "runtime_reference": dict(self.runtime_reference),
            "confirmed_conditions": list(self.confirmed_conditions),
            "unconfirmed_conditions": list(self.unconfirmed_conditions),
            "unknown_conditions": list(self.unknown_conditions),
            "conflicts": list(self.conflicts),
            "missing_evidence": list(self.missing_evidence),
            "grounding_status": self.grounding_status,
            "grounding_readiness": self.grounding_readiness,
            "planning_readiness": self.planning_readiness,
            "reasons": list(self.reasons),
            "taichu_called": self.taichu_called,
            "model_duration_ms": self.model_duration_ms,
            "raw_model_output": self.raw_model_output,
            "prompt_metadata": dict(self.prompt_metadata),
            "source_paths": dict(self.source_paths),
            "created_at_utc": self.created_at_utc,
            "limitations": list(self.limitations),
            "constraint_provenance": (
                None
                if self.constraint_provenance is None
                else dict(self.constraint_provenance)
            ),
            "semantic_note": (
                "task definition only; target identity is not bound, occupancy "
                "is not proved for the whole bay, and no plan/execution exists"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "AutonomousParkingTask":
        schema = str(value.get("schema_version"))
        if schema != TASK_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported parking task schema {schema!r}; expected "
                f"{TASK_SCHEMA_VERSION!r}"
            )
        goal_value = value.get("parking_goal")
        goal = (
            None
            if not isinstance(goal_value, Mapping)
            else ParkingGoal(
                raw_instruction=str(goal_value["raw_instruction"]),
                action=str(goal_value.get("action", ACTION_PARK)),
                target_selection=str(goal_value["target_selection"]),
                target_bay_id=goal_value.get("target_bay_id"),
                occupancy=str(goal_value.get("occupancy", OCCUPANCY_UNSPECIFIED)),
                side=str(goal_value.get("side", SIDE_UNSPECIFIED)),
                landmark=str(goal_value.get("landmark", "")),
            )
        )
        instruction_value = value.get("parking_instruction")
        parking_instruction = (
            None
            if not isinstance(instruction_value, Mapping)
            else ParkingInstruction(
                raw=str(instruction_value["raw"]),
                target_kind=str(instruction_value["target_kind"]),
                occupancy=str(instruction_value["occupancy"]),
                side=str(instruction_value["side"]),
                landmark=str(instruction_value["landmark"]),
                landmark_verified=bool(
                    instruction_value.get("landmark_verified", False)
                ),
                notes=tuple(
                    str(item) for item in instruction_value.get("notes", ())
                ),
            )
        )
        understanding_value = value.get("model_understanding")
        model_understanding = (
            None
            if not isinstance(understanding_value, Mapping)
            else TaskUnderstanding(
                task_type=str(understanding_value["task_type"]),
                constraints=str(understanding_value["constraints"]),
                decision=str(understanding_value["decision"]),
                evidence=str(understanding_value["evidence"]),
                raw_text=str(understanding_value["raw_text"]),
                target_selection=str(
                    understanding_value.get("target_selection", "")
                ),
                target_bay_id=str(understanding_value.get("target_bay_id", "")),
                floor_requirement=str(
                    understanding_value.get("floor_requirement", "")
                ),
                preferred_entry_side=str(
                    understanding_value.get("preferred_entry_side", "")
                ),
                area_intent=str(understanding_value.get("area_intent", "")),
                required_evidence=tuple(
                    str(item)
                    for item in understanding_value.get("required_evidence", ())
                ),
                confirmed=tuple(
                    str(item) for item in understanding_value.get("confirmed", ())
                ),
                unconfirmed=tuple(
                    str(item)
                    for item in understanding_value.get("unconfirmed", ())
                ),
            )
        )
        return cls(
            schema_version=schema,
            task_id=str(value["task_id"]),
            task_type=str(value["task_type"]),
            instruction=str(value["instruction"]),
            understanding_status=str(value["understanding_status"]),
            model_understanding=model_understanding,
            parking_goal=goal,
            parking_instruction=parking_instruction,
            filters=ParkingTaskFilters.from_metadata(value["filters"]),
            candidate_grounding=tuple(
                CandidateTaskGrounding.from_metadata(item)
                for item in value.get("candidate_grounding", ())
            ),
            scene_reference=dict(value.get("scene_reference", {})),
            runtime_reference=dict(value.get("runtime_reference", {})),
            confirmed_conditions=tuple(
                str(item) for item in value.get("confirmed_conditions", ())
            ),
            unconfirmed_conditions=tuple(
                str(item) for item in value.get("unconfirmed_conditions", ())
            ),
            unknown_conditions=tuple(
                str(item) for item in value.get("unknown_conditions", ())
            ),
            conflicts=tuple(str(item) for item in value.get("conflicts", ())),
            missing_evidence=tuple(
                str(item) for item in value.get("missing_evidence", ())
            ),
            grounding_status=str(value["grounding_status"]),
            grounding_readiness=str(value["grounding_readiness"]),
            planning_readiness=str(value["planning_readiness"]),
            reasons=tuple(str(item) for item in value.get("reasons", ())),
            taichu_called=bool(value.get("taichu_called", False)),
            model_duration_ms=(
                None
                if value.get("model_duration_ms") is None
                else float(value["model_duration_ms"])
            ),
            raw_model_output=str(value.get("raw_model_output", "")),
            prompt_metadata=dict(value.get("prompt_metadata", {})),
            source_paths=dict(value.get("source_paths", {})),
            created_at_utc=str(value.get("created_at_utc", "")),
            limitations=tuple(
                str(item) for item in value.get("limitations", ())
            ),
            constraint_provenance=(
                None
                if not isinstance(value.get("constraint_provenance"), Mapping)
                else dict(value["constraint_provenance"])
            ),
        )


def autonomous_parking_task_from_metadata(
    value: Mapping[str, Any],
) -> AutonomousParkingTask:
    return AutonomousParkingTask.from_metadata(value)


def load_autonomous_parking_task(path: str | Path) -> AutonomousParkingTask:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read parking task {source}: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise ValueError("parking task root must be an object")
    return AutonomousParkingTask.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Prompt construction
# --------------------------------------------------------------------------- #


def _candidate_prompt_payload(
    constraints: SceneConstraintSet,
    runtime: Optional[RuntimeSceneState],
    max_candidates: int,
) -> list[dict]:
    runtime_by_key = (
        {}
        if runtime is None
        else {
            item.constraint_candidate_key: item
            for item in runtime.candidate_associations
        }
    )
    ordered = sorted(
        constraints.candidates,
        key=lambda item: (
            0 if item.is_effective_constraint_candidate else 1,
            item.level_id,
            item.constraint_candidate_key,
        ),
    )[:max_candidates]
    payload = []
    for item in ordered:
        association = runtime_by_key.get(item.constraint_candidate_key)
        final_occupancy, _final_trusted_clear = _effective_runtime_occupancy(
            association
        )
        payload.append(
            {
                "key": item.constraint_candidate_key,
                "id": item.original_candidate_id,
                "level": item.level_id,
                "status": item.candidate_status,
                "center_xyz_m": [round(value, 3) for value in item.center_world_m],
                "heading_deg": round(item.heading_deg, 3),
                "size_m": [round(item.length_m, 3), round(item.width_m, 3)],
                "open_side": item.open_side,
                "approach_side": (
                    None if item.approach is None else item.approach.side
                ),
                "supported_sides": item.supported_side_count,
                "occupancy_status": final_occupancy,
                "parking_envelope_status": (
                    None
                    if association is None
                    else association.parking_envelope_status
                ),
                "tested_query_status": (
                    "UNKNOWN" if association is None else association.tested_query_status
                ),
                "candidate_pose_status": (
                    "UNKNOWN"
                    if association is None
                    else association.occupancy_status
                ),
                "coverage_status": (
                    None if association is None else association.coverage_status
                ),
                "floor_association": (
                    None if association is None else association.candidate_floor_association
                ),
                "issues": (
                    [] if association is None else list(association.association_issues)
                ),
            }
        )
    return payload


def _scene_context_payload(
    constraints: SceneConstraintSet,
    runtime: Optional[RuntimeSceneState],
    *,
    max_candidates: int,
    vehicle_dimensions_m: Optional[tuple[float, float]],
) -> dict:
    runtime_payload: dict = {"state": "UNAVAILABLE"}
    if runtime is not None:
        runtime_payload = {
            "state": (
                "AVAILABLE_VALID"
                if runtime.is_valid_runtime_state
                else "AVAILABLE_PARTIAL_OR_INVALID"
            ),
            "runtime_scene_id": runtime.runtime_scene_id,
            "association_status": runtime.association_status,
            "is_valid_runtime_state": runtime.is_valid_runtime_state,
            "ego": {
                "available": runtime.ego.available,
                "actor_id": runtime.ego.actor_id,
                "frame": runtime.ego.frame,
                "location_xyz_m": (
                    None
                    if runtime.ego.location_xyz_m is None
                    else [round(value, 3) for value in runtime.ego.location_xyz_m]
                ),
                "yaw_deg": (
                    None if runtime.ego.yaw_deg is None else round(runtime.ego.yaw_deg, 3)
                ),
            },
            "identity_status": runtime.identity_association.status,
            "temporal_status": runtime.temporal_association.status,
            "runtime_floor_status": runtime.runtime_floor_evidence.status,
        }
    return {
        "scene": {
            "scene_id": constraints.scene_id,
            "snapshot_id": constraints.snapshot_id,
            "model_id": constraints.model_id,
            "map_name": constraints.world_identity.get("map_name"),
            "coordinate_frame": constraints.coordinate_frame,
            "dominant_level_id": constraints.dominant_level_id,
            "ego_level_association": constraints.ego_level_association,
            "floor_levels": [
                {
                    "level_id": level.level_id,
                    "z_m": round(level.z_m, 3),
                    "status": level.level_status,
                    "support_objects": level.support_object_count,
                }
                for level in constraints.floor_levels
            ],
            "candidate_status_counts": dict(constraints.candidate_status_counts),
            "candidate_count": constraints.candidate_count,
        },
        "runtime": runtime_payload,
        "vehicle": {
            "dimensions_m": (
                None
                if vehicle_dimensions_m is None
                else [
                    round(vehicle_dimensions_m[0], 3),
                    round(vehicle_dimensions_m[1], 3),
                ]
            )
        },
        "candidates_sample": _candidate_prompt_payload(
            constraints, runtime, max_candidates
        ),
        "candidate_sample_limit": max_candidates,
    }


def build_task_understanding_prompt(
    instruction: str,
    constraints: SceneConstraintSet,
    runtime_state: Optional[RuntimeSceneState] = None,
    *,
    vehicle_dimensions_m: Optional[tuple[float, float]] = None,
    max_candidates: int = MODEL_OBSERVATION_MAX_CANDIDATES,
    observation_images: Optional[Sequence[Mapping[str, Any]]] = None,
) -> tuple[str, dict]:
    """Return the full Taichu prompt and its provenance metadata."""

    _nonblank(instruction, "instruction")
    if not isinstance(constraints, SceneConstraintSet):
        raise TypeError("constraints must be a SceneConstraintSet")
    if runtime_state is not None and not isinstance(
        runtime_state, RuntimeSceneState
    ):
        raise TypeError("runtime_state must be a RuntimeSceneState or None")
    if type(max_candidates) is not int or max_candidates <= 0:
        raise ValueError("max_candidates must be a positive int")
    if vehicle_dimensions_m is not None:
        if len(vehicle_dimensions_m) != 2:
            raise ValueError("vehicle_dimensions_m must be (length, width)")
        _finite(vehicle_dimensions_m[0], "vehicle length")
        _finite(vehicle_dimensions_m[1], "vehicle width")

    image_entries: list[dict] = []
    if observation_images is not None:
        if not isinstance(observation_images, (list, tuple)):
            raise TypeError("observation_images must be a sequence of mappings")
        for index, item in enumerate(observation_images):
            if not isinstance(item, Mapping):
                raise TypeError(
                    f"observation_images[{index}] must be a mapping"
                )
            image_entries.append(dict(item))
    context = _scene_context_payload(
        constraints,
        runtime_state,
        max_candidates=max_candidates,
        vehicle_dimensions_m=vehicle_dimensions_m,
    )
    if image_entries:
        context["observation_images"] = image_entries
    context_json = json.dumps(context, ensure_ascii=False, separators=(",", ":"))
    prompt = (
        "你是自主泊车任务理解与场景任务接地模块。请只依据用户指令和下面的场景/"
        "运行时上下文，提取机器可用的泊车任务条件。不得生成运动、不得绑定具体目标。\n"
        "\n规则：\n"
        "1. 用户未明确楼层时，FloorRequirement 必须是 UNKNOWN；不得自行选择楼层。\n"
        "2. 用户未要求“最近”时，不得选择 nearest_available。\n"
        "3. 用户只说找一个空闲/可用车位时，TargetSelection 用 any_available。\n"
        "4. 用户给出左/右/前等方位条件时，TargetSelection 用 constraints。\n"
        "5. 用户明确给出车位编号时，TargetSelection 用 explicit_bay，并在 "
        "TargetBayId 中原样复述该编号；否则 TargetBayId 必须是 NONE。\n"
        "6. 不得猜测、发明或改写任何候选 key、车位编号或楼层 ID。\n"
        "7. occupancy_status 的 CLEAR_AT_TESTED_QUERY 不等于 VACANT；"
        "UNKNOWN、OCCUPIED、OUTSIDE、冲突必须保留，不得改写为可用。"
        "occupancy_status 表示最终泊车包络（工程上按目标停车位姿查询）；"
        "parking_envelope_status 是其原始查询结果，candidate_pose_status 是"
        "候选发现位姿的查询结果，后两者不得当作最终泊车可用性。\n"
        "8. 没有 Ego 或运行时状态无效时，仍要完成语义理解，但不得声称任务可执行；"
        "Decision 使用 REQUEST_OBSERVATION 或 SAFE_STOP。\n"
        "9. 只有任务类型和已确认条件足够时才输出 START_TASK；"
        "任务理解成功不等于目标绑定或规划可执行。\n"
        "10. PreferredEntrySide 表示车辆从车位的哪一侧进入；只有用户明确说“从车位"
        "后方/左侧/右侧/前方进入”时才填写 LEFT/RIGHT/FRONT/BACK。"
        "“左侧车位”“右侧车位”“靠近出口”描述的是目标相对位置，PreferredEntrySide "
        "必须是 UNKNOWN。\n"
        "\n请严格按以下字段逐行输出，每行只写一个值，不要输出其他内容：\n"
        f"Task: {AUTONOMOUS_VALET_PARKING}\n"
        "TargetSelection: explicit_bay|any_available|nearest_available|constraints\n"
        "TargetBayId: 用户明确给出的编号|NONE\n"
        "FloorRequirement: 上下文中存在的 floor_levels.level_id|UNKNOWN\n"
        "PreferredEntrySide: LEFT|RIGHT|FRONT|BACK|UNKNOWN\n"
        "AreaIntent: 一句话复述停车区域/楼层目标\n"
        "Constraints: 一句话复述用户的车辆/方位/占用条件\n"
        "RequiredEvidence: 用；分隔还需哪些真实证据\n"
        "Confirmed: 用；分隔当前已确认条件\n"
        "Unconfirmed: 用；分隔尚未确认条件\n"
        f"Decision: {TaskUnderstandingAction.START_TASK} 或 "
        f"{TaskUnderstandingAction.REQUEST_OBSERVATION} 或 "
        f"{TaskUnderstandingAction.SAFE_STOP}\n"
        "Evidence: 一句话说明判断依据\n"
        "\n用户指令："
        f"{instruction}\n"
        "\n场景与运行时上下文（JSON）：\n"
        f"{context_json}\n"
    )
    metadata = {
        "prompt_chars": len(prompt),
        "prompt_sha256": hashlib.sha256(prompt.encode("utf-8")).hexdigest(),
        "context_sha256": hashlib.sha256(
            context_json.encode("utf-8")
        ).hexdigest(),
        "candidate_count_total": constraints.candidate_count,
        "candidate_sample_count": len(context["candidates_sample"]),
        "candidate_sample_limit": max_candidates,
        "runtime_state_included": runtime_state is not None,
        "vehicle_dimensions_included": vehicle_dimensions_m is not None,
    }
    if image_entries:
        metadata["observation_images"] = image_entries
        metadata["observation_image_count"] = len(image_entries)
    return prompt, metadata


def taichu_text_generator(backend: Any) -> Callable[[str], str]:
    """Adapt the existing ``ZDTaichuServerBackend`` to a text generator.

    The prompt carries the task and the scene context; the observation text is
    empty so exactly one text message is sent to the already-running service.
    """

    if not hasattr(backend, "generate"):
        raise TypeError("backend must expose generate(observation, instruction)")
    try:
        from vln.vlm.zdtaichu_client import PreparedObservation
    except Exception as exc:  # pragma: no cover - import environment failure
        raise RuntimeError(f"cannot import PreparedObservation: {exc}") from exc
    observation = PreparedObservation(text="")

    def generate(prompt: str) -> str:
        if type(prompt) is not str or not prompt.strip():
            raise ValueError("prompt must be a non-blank str")
        return backend.generate(observation, prompt)

    return generate


def taichu_vision_callable(backend: Any) -> Callable[[str, Sequence[str]], tuple[str, dict]]:
    """Adapt a multimodal backend to ``(prompt, image_paths) -> (text, meta)``.

    The real images are sent through the existing server-client data-URI
    image path; a backend without multimodal support is refused instead of
    silently degrading to a text-only call.
    """

    method = getattr(backend, "generate_images_with_metadata", None)
    if callable(method):

        def call(
            prompt: str, image_paths: Sequence[str]
        ) -> tuple[str, dict]:
            if type(prompt) is not str or not prompt.strip():
                raise ValueError("prompt must be a non-blank str")
            if not isinstance(image_paths, (list, tuple)) or not image_paths:
                raise ValueError(
                    "image_paths must be a non-empty sequence of paths"
                )
            result = method(list(image_paths), prompt)
            if not isinstance(result, tuple) or len(result) != 2:
                raise RuntimeError(
                    "multimodal backend must return (text, metadata)"
                )
            return result[0], result[1]

        return call
    single = getattr(backend, "generate_image_with_metadata", None)
    if callable(single):

        def call_single(
            prompt: str, image_paths: Sequence[str]
        ) -> tuple[str, dict]:
            if type(prompt) is not str or not prompt.strip():
                raise ValueError("prompt must be a non-blank str")
            if not isinstance(image_paths, (list, tuple)) or len(image_paths) != 1:
                raise TypeError(
                    "backend supports only one image at a time; supply a "
                    "multi-image backend for multiple paths"
                )
            result = single(str(image_paths[0]), prompt)
            if not isinstance(result, tuple) or len(result) != 2:
                raise RuntimeError(
                    "image backend must return (text, metadata)"
                )
            return result[0], result[1]

        return call_single
    raise TypeError(
        "backend must expose generate_images_with_metadata or "
        "generate_image_with_metadata for vision input"
    )


def taichu_vision_generator(
    backend: Any,
    image_paths: Sequence[str | Path],
    *,
    metadata_out: Optional[dict] = None,
) -> Callable[[str], str]:
    """Return a prompt-only generator that sends real images to Taichu."""

    paths = tuple(os.fspath(path) for path in image_paths)
    if not paths:
        raise ValueError("image_paths must be non-empty")
    call = taichu_vision_callable(backend)

    def generate(prompt: str) -> str:
        text, metadata = call(prompt, paths)
        if metadata_out is not None:
            metadata_out.clear()
            metadata_out.update(metadata or {})
            metadata_out["image_paths"] = list(paths)
        return text

    return generate


# --------------------------------------------------------------------------- #
# Deterministic validation and grounding
# --------------------------------------------------------------------------- #


def _normalize_bay_id(value: str) -> str:
    text = _WS_RE.sub("", value).lower()
    if text.startswith("bay"):
        return text
    if text.startswith("b") and text[1:].isdigit():
        return f"bay{text[1:]}"
    if text.isdigit() and len(text) == 2:
        return f"bay{text}"
    return text


def _target_selection_from_model(understanding: TaskUnderstanding) -> str:
    value = understanding.target_selection.strip()
    if value:
        return value
    return "unspecified"


def _build_goal(
    instruction: str,
    understanding: TaskUnderstanding,
    parking_instruction: Optional[ParkingInstruction],
    deterministic_goal: Optional[ParkingGoal],
) -> tuple[Optional[ParkingGoal], Optional[str]]:
    if deterministic_goal is not None:
        return deterministic_goal, None
    selection = _target_selection_from_model(understanding)
    if selection == TARGET_SELECTION_EXPLICIT_BAY:
        return None, "explicit_bay_without_deterministic_target_identity"
    if selection not in (
        TARGET_SELECTION_ANY_AVAILABLE,
        TARGET_SELECTION_NEAREST_AVAILABLE,
        TARGET_SELECTION_CONSTRAINTS,
    ):
        return None, f"unsupported_target_selection:{selection}"
    return (
        ParkingGoal(
            raw_instruction=instruction,
            action=ACTION_PARK,
            target_selection=selection,
            target_bay_id=None,
            occupancy=(
                OCCUPANCY_UNSPECIFIED
                if parking_instruction is None
                else parking_instruction.occupancy
            ),
            side=(
                SIDE_UNSPECIFIED
                if parking_instruction is None
                else parking_instruction.side
            ),
            landmark=(
                ""
                if parking_instruction is None
                else parking_instruction.landmark
            ),
        ),
        None,
    )


def _floor_requirement(
    raw: str, constraints: SceneConstraintSet
) -> tuple[Optional[str], str, Optional[str]]:
    value, status, error, _expressions = user_floor_constraint(
        raw, constraints.floor_levels
    )
    return value, status, error


def _ego_relative_side(candidate: CandidateConstraint, runtime: RuntimeSceneState) -> Optional[str]:
    ego = runtime.ego
    if not ego.available or ego.location_xyz_m is None or ego.yaw_deg is None:
        return None
    dx = candidate.center_world_m[0] - ego.location_xyz_m[0]
    dy = candidate.center_world_m[1] - ego.location_xyz_m[1]
    yaw = math.radians(ego.yaw_deg)
    local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
    local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
    if local_x >= 0.0 and abs(local_y) <= abs(local_x):
        return SIDE_AHEAD
    if local_x < 0.0 and abs(local_y) <= abs(local_x):
        return "BEHIND"
    return SIDE_RIGHT if local_y >= 0.0 else SIDE_LEFT


def _entry_side_match(
    candidate: CandidateConstraint, preferred: str
) -> Optional[bool]:
    if preferred in ("", "UNKNOWN"):
        return None
    wanted = preferred.lower()
    evidence = []
    if candidate.open_side:
        evidence.append(candidate.open_side.lower())
    if candidate.approach is not None and candidate.approach.side:
        evidence.append(candidate.approach.side.lower())
    evidence = list(dict.fromkeys(evidence))
    if not evidence:
        return None
    return wanted in evidence


def _candidate_runtime_reference(runtime, candidate):
    if runtime is None:
        return None
    for item in runtime.candidate_associations:
        if item.constraint_candidate_key == candidate.constraint_candidate_key:
            return item
    return None


def _effective_runtime_occupancy(association) -> tuple[str, bool]:
    """Final-parking occupancy and whether a clear result is trusted.

    When the association carries a vehicle-envelope assessment, that is the
    final-parking status; the candidate-pose status stays in
    ``tested_query_status`` as discovery/entry evidence. Without an envelope
    the candidate-pose status is used unchanged.
    """

    if association is None:
        return STATE_UNKNOWN, False
    if association.parking_envelope_status is not None:
        status = slot_status_to_runtime_status(
            association.parking_envelope_status
        )
        if (
            status == STATE_CLEAR_AT_TESTED_QUERY
            and not association.parking_envelope_trusted_clear
        ):
            status = STATE_UNKNOWN
        return status, association.parking_envelope_trusted_clear
    return association.occupancy_status, association.trusted_clear


def _ground_candidate(
    candidate: CandidateConstraint,
    runtime: Optional[RuntimeSceneState],
    filters: ParkingTaskFilters,
) -> CandidateTaskGrounding:
    association = _candidate_runtime_reference(runtime, candidate)
    occupancy_status, clear_is_trusted = _effective_runtime_occupancy(association)
    tested_status = STATE_UNKNOWN if association is None else association.tested_query_status
    coverage_status = "UNKNOWN" if association is None else association.coverage_status
    conflict = bool(
        association is not None
        and "CONFLICT_CELL_INTERSECTED" in association.association_issues
    )
    runtime_association_status = None if association is None else association.association_status

    floor_match: Optional[bool] = None
    if filters.floor_requirement is not None:
        floor_match = candidate.level_id == filters.floor_requirement

    side_match: Optional[bool] = None
    if filters.side_requirement in (SIDE_LEFT, SIDE_RIGHT, SIDE_AHEAD):
        if runtime is not None:
            observed = _ego_relative_side(candidate, runtime)
            if observed is not None:
                side_match = observed == filters.side_requirement

    vehicle_size_match: Optional[bool] = None
    if (
        filters.vehicle_length_m is not None
        and filters.vehicle_width_m is not None
    ):
        vehicle_size_match = (
            candidate.length_m + 1e-9 >= filters.vehicle_length_m
            and candidate.width_m + 1e-9 >= filters.vehicle_width_m
        )

    entry_side_match = _entry_side_match(candidate, filters.preferred_entry_side)

    reasons: list[str] = []
    eligibility = ELIGIBLE_FOR_VERIFICATION
    if candidate.candidate_status in (CANDIDATE_REJECTED, CANDIDATE_UNKNOWN):
        eligibility = EXCLUDED_CANDIDATE_STATUS
        reasons.append(f"candidate_status:{candidate.candidate_status}")
    elif floor_match is False:
        eligibility = EXCLUDED_FLOOR_MISMATCH
        reasons.append(f"floor:{candidate.level_id}!={filters.floor_requirement}")
    elif vehicle_size_match is False:
        eligibility = EXCLUDED_VEHICLE_TOO_LARGE
        reasons.append(
            "candidate_dimensions_smaller_than_vehicle:"
            f"{candidate.length_m:.3f}x{candidate.width_m:.3f}"
        )
    elif candidate.candidate_status == CANDIDATE_PARTIAL:
        eligibility = PENDING_CANDIDATE_GEOMETRY
        reasons.append("candidate_status:PARTIAL")
    elif association is None:
        eligibility = PENDING_RUNTIME_EVIDENCE
        reasons.append("candidate_not_associated_in_runtime_state")
    elif occupancy_status == STATE_OCCUPIED:
        eligibility = EXCLUDED_OCCUPIED
        reasons.append("occupancy:OCCUPIED")
    elif conflict:
        eligibility = PENDING_CONFLICT_RESOLUTION
        reasons.append("occupancy_conflict_cell")
    elif side_match is False:
        eligibility = EXCLUDED_SIDE_MISMATCH
        reasons.append(f"ego_relative_side_not:{filters.side_requirement}")
    elif filters.side_requirement in (SIDE_LEFT, SIDE_RIGHT, SIDE_AHEAD) and side_match is None:
        eligibility = PENDING_SIDE_EVIDENCE
        reasons.append("ego_relative_side_evidence_unavailable")
    elif entry_side_match is False:
        eligibility = EXCLUDED_ENTRY_SIDE_MISMATCH
        reasons.append(f"entry_side_not:{filters.preferred_entry_side}")
    elif filters.preferred_entry_side not in ("", "UNKNOWN") and entry_side_match is None:
        eligibility = PENDING_ENTRY_SIDE_EVIDENCE
        reasons.append("candidate_entry_side_evidence_unavailable")
    elif occupancy_status == STATE_OUTSIDE:
        eligibility = PENDING_OCCUPANCY_EVIDENCE
        reasons.append("occupancy:OUTSIDE")
    elif occupancy_status == STATE_UNKNOWN:
        eligibility = PENDING_OCCUPANCY_EVIDENCE
        reasons.append("occupancy:UNKNOWN")
    elif (
        occupancy_status == STATE_CLEAR_AT_TESTED_QUERY
        and association is not None
        and not clear_is_trusted
    ):
        eligibility = PENDING_OCCUPANCY_EVIDENCE
        reasons.append(
            "tested_query_clear_is_not_whole_bay_vacancy"
            if association.parking_envelope_status is None
            else "parking_envelope_clear_without_full_association"
        )
    else:
        reasons.append("geometry_and_evidence_pass; target binding still required")

    return CandidateTaskGrounding(
        constraint_candidate_key=candidate.constraint_candidate_key,
        original_candidate_id=candidate.original_candidate_id,
        level_id=candidate.level_id,
        candidate_status=candidate.candidate_status,
        eligibility=eligibility,
        occupancy_status=occupancy_status,
        tested_query_status=tested_status,
        coverage_status=coverage_status,
        conflict=conflict,
        floor_match=floor_match,
        side_match=side_match,
        vehicle_size_match=vehicle_size_match,
        entry_side_match=entry_side_match,
        runtime_association_status=runtime_association_status,
        reasons=tuple(reasons),
    )


def _model_interpretation_conflicts(
    understanding: TaskUnderstanding,
    deterministic_goal: Optional[ParkingGoal],
    goal_error: Optional[str],
    *,
    entry_direction: str = "",
) -> list[str]:
    conflicts: list[str] = []
    model_selection = _target_selection_from_model(understanding)
    if model_selection == "unspecified":
        conflicts.append("model_target_selection_missing")
    if deterministic_goal is not None:
        if model_selection != deterministic_goal.target_selection:
            if model_selection != TARGET_SELECTION_EXPLICIT_BAY:
                conflicts.append(
                    "target_selection_conflict:"
                    f"deterministic={deterministic_goal.target_selection},"
                    f"model={model_selection}"
                )
            # A model-invented explicit bay is a suggestion, not a hard filter:
            # the deterministic goal and the later production identity mapping
            # remain authoritative. It is recorded in constraint provenance.
        if (
            deterministic_goal.target_selection == TARGET_SELECTION_EXPLICIT_BAY
            and understanding.target_bay_id
        ):
            expected = _normalize_bay_id(deterministic_goal.target_bay_id or "")
            observed = _normalize_bay_id(understanding.target_bay_id)
            if observed != expected:
                conflicts.append(
                    "target_bay_id_conflict:"
                    f"deterministic={deterministic_goal.target_bay_id},"
                    f"model={understanding.target_bay_id}"
                )
    else:
        if goal_error:
            conflicts.append(goal_error)
        if understanding.target_bay_id:
            conflicts.append(
                f"model_named_target_without_deterministic_identity:"
                f"{understanding.target_bay_id}"
            )

    preferred = understanding.preferred_entry_side
    if entry_direction:
        # The user explicitly stated an entry direction: the model may confirm
        # it or disagree, but it can never substitute a different one.
        if preferred not in ("", "UNKNOWN") and preferred != entry_direction:
            conflicts.append(
                "model_entry_side_conflicts_with_instruction:"
                f"model={preferred},instruction={entry_direction}"
            )
        return conflicts

    # No explicit entry-direction phrase exists. A model that copies the
    # target-relative side ("左侧车位" -> LEFT) is making the known phrasing
    # error; that value is ignored by the filters and is not an entry
    # constraint. Any other invented entry direction keeps the historical
    # fail-closed behaviour.
    deterministic_side = (
        SIDE_UNSPECIFIED if deterministic_goal is None else deterministic_goal.side
    )
    if preferred in (SIDE_LEFT, SIDE_RIGHT):
        if deterministic_side != preferred:
            conflicts.append(
                "model_entry_side_conflicts_with_instruction:"
                f"model={preferred},deterministic={deterministic_side}"
            )
    elif preferred in ("FRONT", "BACK"):
        if deterministic_side not in (SIDE_UNSPECIFIED, SIDE_AHEAD):
            conflicts.append(
                "model_entry_side_conflicts_with_instruction:"
                f"model={preferred},deterministic={deterministic_side}"
            )
        elif deterministic_side == SIDE_UNSPECIFIED and preferred == "BACK":
            conflicts.append("model_back_entry_without_instruction_evidence")
    return conflicts


def _runtime_reference(runtime: Optional[RuntimeSceneState]) -> dict:
    if runtime is None:
        return {
            "state": "UNAVAILABLE",
            "runtime_scene_id": None,
            "ego_available": False,
            "is_valid_runtime_state": False,
            "association_status": None,
        }
    return {
        "state": (
            "AVAILABLE_VALID"
            if runtime.is_valid_runtime_state
            else "AVAILABLE_PARTIAL_OR_INVALID"
        ),
        "runtime_scene_id": runtime.runtime_scene_id,
        "ego_available": runtime.ego.available,
        "is_valid_runtime_state": runtime.is_valid_runtime_state,
        "association_status": runtime.association_status,
        "runtime_floor_evidence_status": runtime.runtime_floor_evidence.status,
        "candidate_association_count": len(runtime.candidate_associations),
    }


def _empty_task(
    *,
    instruction: str,
    constraints: SceneConstraintSet,
    runtime: Optional[RuntimeSceneState],
    filters: ParkingTaskFilters,
    understanding_status: str,
    grounding_status: str,
    understanding: Optional[TaskUnderstanding],
    goal: Optional[ParkingGoal],
    parking_instruction: Optional[ParkingInstruction],
    raw_output: str,
    prompt_metadata: dict,
    source_paths: dict,
    taichu_called: bool,
    model_duration_ms: Optional[float],
    reasons: Sequence[str],
    conflicts: Sequence[str] = (),
    task_id: Optional[str] = None,
    constraint_provenance: Optional[Mapping[str, Any]] = None,
) -> AutonomousParkingTask:
    task_id = task_id or f"ab03-task-{_digest([instruction, constraints.scene_id])[:16]}"
    return AutonomousParkingTask(
        schema_version=TASK_SCHEMA_VERSION,
        task_id=task_id,
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction=instruction,
        understanding_status=understanding_status,
        model_understanding=understanding,
        parking_goal=goal,
        parking_instruction=parking_instruction,
        filters=filters,
        candidate_grounding=(),
        scene_reference={
            "scene_id": constraints.scene_id,
            "snapshot_id": constraints.snapshot_id,
            "model_id": constraints.model_id,
            "map_name": constraints.world_identity.get("map_name"),
            "candidate_count": constraints.candidate_count,
            "effective_candidate_count": constraints.effective_candidate_count,
        },
        runtime_reference=_runtime_reference(runtime),
        confirmed_conditions=(),
        unconfirmed_conditions=(),
        unknown_conditions=(),
        conflicts=tuple(conflicts),
        missing_evidence=(),
        grounding_status=grounding_status,
        grounding_readiness=BLOCKED_TARGET_GROUNDING,
        planning_readiness=PLANNING_BLOCKED_TASK_UNDERSTANDING,
        reasons=tuple(reasons),
        taichu_called=taichu_called,
        model_duration_ms=model_duration_ms,
        raw_model_output=raw_output,
        prompt_metadata=dict(prompt_metadata),
        source_paths=dict(source_paths),
        created_at_utc=_utc_now(),
        limitations=(
            "task definition only; no target is bound and no execution is authorized",
            "CLEAR_AT_TESTED_QUERY is not VACANT and does not prove whole-bay vacancy",
            "UNKNOWN, OCCUPIED and CONFLICT evidence is never overwritten by the model",
        ),
        constraint_provenance=(
            None
            if constraint_provenance is None
            else dict(constraint_provenance)
        ),
    )


def _default_filters(
    understanding: Optional[TaskUnderstanding],
    goal: Optional[ParkingGoal],
    parking_instruction: Optional[ParkingInstruction],
    constraints: SceneConstraintSet,
    runtime: Optional[RuntimeSceneState],
    vehicle_dimensions_m: Optional[tuple[float, float]],
    *,
    entry_direction: str = "",
    user_floor_expression: str = "",
) -> tuple[ParkingTaskFilters, Optional[str]]:
    selection = (
        "unspecified"
        if goal is None and understanding is None
        else (
            _target_selection_from_model(understanding)
            if goal is None
            else goal.target_selection
        )
    )
    # The floor filter comes only from the user's instruction. A model floor is
    # retained as MODEL_INFERRED provenance and never reaches this filter.
    floor, floor_status, floor_error = _floor_requirement(
        user_floor_expression, constraints
    )
    side = (
        SIDE_UNSPECIFIED
        if goal is None
        else goal.side
    )
    return (
        ParkingTaskFilters(
            target_selection=selection,
            target_bay_id=None if goal is None else goal.target_bay_id,
            floor_requirement=floor,
            floor_requirement_status=floor_status,
            side_requirement=side,
            side_requirement_source=(
                "unavailable"
                if parking_instruction is None
                else "deterministic_instruction"
            ),
            occupancy_requirement=(
                OCCUPANCY_UNSPECIFIED
                if goal is None
                else goal.occupancy
            ),
            landmark_requirement="" if goal is None else goal.landmark,
            # ``side_requirement`` is the target's position relative to the ego;
            # the entry constraint comes only from an explicit instruction
            # phrase and is never copied from a model's side paraphrase.
            preferred_entry_side=entry_direction,
            vehicle_length_m=(
                None if vehicle_dimensions_m is None else vehicle_dimensions_m[0]
            ),
            vehicle_width_m=(
                None if vehicle_dimensions_m is None else vehicle_dimensions_m[1]
            ),
            ego_heading_deg=(
                None
                if runtime is None or not runtime.ego.available
                else runtime.ego.yaw_deg
            ),
        ),
        floor_error,
    )


def understand_parking_task(
    instruction: str,
    constraints: SceneConstraintSet,
    runtime_state: Optional[RuntimeSceneState] = None,
    *,
    generate: Callable[[str], str],
    image_paths: Optional[Sequence[str | Path]] = None,
    generate_images: Optional[
        Callable[[str, Sequence[str]], tuple[str, dict]]
    ] = None,
    image_provenance: Optional[Sequence[Mapping[str, Any]]] = None,
    vehicle_dimensions_m: Optional[tuple[float, float]] = None,
    max_prompt_candidates: int = MODEL_OBSERVATION_MAX_CANDIDATES,
    task_id: Optional[str] = None,
    source_paths: Optional[Mapping[str, Optional[str]]] = None,
    target_candidate_key: Optional[str] = None,
) -> AutonomousParkingTask:
    """Run one real/injected Taichu call and return the grounded task definition.

    ``generate`` receives the full prompt and must return the model's raw text.
    When ``image_paths`` is supplied, ``generate_images(prompt, image_paths)``
    must return ``(raw_text, model_metadata)`` and the real images are sent to
    the multimodal model; there is no text-only fallback for image input.
    Every model failure or malformed answer becomes a typed, fail-closed result;
    none is replaced by fabricated task fields.
    """

    _nonblank(instruction, "instruction")
    if not isinstance(constraints, SceneConstraintSet):
        raise TypeError("constraints must be a SceneConstraintSet")
    if runtime_state is not None and not isinstance(
        runtime_state, RuntimeSceneState
    ):
        raise TypeError("runtime_state must be a RuntimeSceneState or None")
    if not callable(generate):
        raise TypeError("generate must be callable")

    provenance_rows: Optional[list[Mapping[str, Any]]] = None
    if image_provenance is not None:
        if not isinstance(image_provenance, (list, tuple)):
            raise TypeError("image_provenance must be a sequence of mappings")
        if image_paths is None or len(image_provenance) != len(image_paths):
            raise ValueError(
                "image_provenance must match image_paths one-to-one"
            )
        provenance_rows = []
        for index, item in enumerate(image_provenance):
            if not isinstance(item, Mapping):
                raise TypeError(
                    f"image_provenance[{index}] must be a mapping"
                )
            provenance_rows.append(dict(item))

    image_entries: list[dict] = []
    resolved_image_paths: list[str] = []
    if image_paths is not None:
        if not isinstance(image_paths, (list, tuple)) or not image_paths:
            raise ValueError("image_paths must be a non-empty sequence")
        if not callable(generate_images):
            raise TypeError(
                "image_paths requires a multimodal generate_images callable; "
                "refusing a text-only fallback"
            )
        for index, path in enumerate(image_paths):
            resolved = os.fspath(path)
            source = Path(resolved)
            entry: dict[str, Any] = {
                "path": resolved,
                "exists": source.is_file(),
            }
            if source.is_file():
                data = source.read_bytes()
                entry["bytes"] = len(data)
                entry["sha256"] = hashlib.sha256(data).hexdigest()
            if provenance_rows is not None:
                for key, value in provenance_rows[index].items():
                    if key in ("path", "exists", "bytes", "sha256"):
                        continue
                    entry[key] = value
            image_entries.append(entry)
            resolved_image_paths.append(resolved)

    prompt, prompt_metadata = build_task_understanding_prompt(
        instruction,
        constraints,
        runtime_state,
        vehicle_dimensions_m=vehicle_dimensions_m,
        max_candidates=max_prompt_candidates,
        observation_images=image_entries or None,
    )
    if image_entries:
        prompt_metadata = dict(prompt_metadata)
        prompt_metadata["vision_input_requested"] = True
        prompt_metadata["vision_input_mode"] = "IMAGE_PARTS_DATA_URI"
        prompt_metadata["vision_model_metadata"] = None
    paths = dict(source_paths or {})
    started = time.monotonic()
    try:
        if resolved_image_paths:
            raw_output, vision_metadata = generate_images(
                prompt, tuple(resolved_image_paths)
            )
            prompt_metadata["vision_model_metadata"] = vision_metadata
        else:
            raw_output = generate(prompt)
    except Exception as exc:  # noqa: BLE001 - model boundary
        if image_entries:
            prompt_metadata["vision_call_error"] = (
                f"{type(exc).__name__}: {exc}"[:512]
            )
        duration = round((time.monotonic() - started) * 1000.0, 3)
        filters, _ = _default_filters(
            None,
            None,
            None,
            constraints,
            runtime_state,
            vehicle_dimensions_m,
            user_floor_expression=instruction,
        )
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=UNDERSTANDING_MODEL_CALL_FAILED,
            grounding_status=GROUNDING_MODEL_CALL_FAILED,
            understanding=None,
            goal=None,
            parking_instruction=None,
            raw_output="",
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=(f"model_call_failed:{type(exc).__name__}:{exc}"[:512],),
            task_id=task_id,
        )
    duration = round((time.monotonic() - started) * 1000.0, 3)
    if type(raw_output) is not str or not raw_output.strip():
        filters, _ = _default_filters(
            None,
            None,
            None,
            constraints,
            runtime_state,
            vehicle_dimensions_m,
            user_floor_expression=instruction,
        )
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=UNDERSTANDING_MODEL_OUTPUT_INVALID,
            grounding_status=GROUNDING_MODEL_OUTPUT_INVALID,
            understanding=None,
            goal=None,
            parking_instruction=None,
            raw_output="" if raw_output is None else str(raw_output),
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=("model_returned_blank_output",),
            task_id=task_id,
        )

    try:
        understanding = parse_task_understanding(raw_output)
    except TaskUnderstandingParseError as error:
        filters, _ = _default_filters(
            None,
            None,
            None,
            constraints,
            runtime_state,
            vehicle_dimensions_m,
            user_floor_expression=instruction,
        )
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=UNDERSTANDING_MODEL_OUTPUT_INVALID,
            grounding_status=GROUNDING_MODEL_OUTPUT_INVALID,
            understanding=None,
            goal=None,
            parking_instruction=None,
            raw_output=raw_output,
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=(f"model_output_parse_error:{error}"[:512],),
            task_id=task_id,
        )

    understanding_for_filters, model_suggestion_notes = sanitize_task_understanding(
        instruction, understanding
    )
    deterministic_parse = parse_deterministic_goal(instruction)
    deterministic_goal = deterministic_parse.goal
    if not understanding.target_selection.strip():
        filters, _ = _default_filters(
            understanding,
            None,
            None,
            constraints,
            runtime_state,
            vehicle_dimensions_m,
            user_floor_expression=instruction,
        )
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=UNDERSTANDING_MODEL_OUTPUT_INVALID,
            grounding_status=GROUNDING_MODEL_OUTPUT_INVALID,
            understanding=understanding,
            goal=None,
            parking_instruction=None,
            raw_output=raw_output,
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=("model_output_missing_required_field:TargetSelection",),
            task_id=task_id,
        )
    try:
        parking_instruction = parse_parking_instruction(instruction)
    except ParkingInstructionError:
        parking_instruction = None
    try:
        entry_direction = parse_entry_direction(instruction)
        entry_direction_error = None
    except ParkingInstructionError as error:
        entry_direction = ""
        entry_direction_error = str(error)
    goal, goal_error = _build_goal(
        instruction, understanding_for_filters, parking_instruction, deterministic_goal
    )
    filters, floor_error = _default_filters(
        understanding_for_filters,
        goal,
        parking_instruction,
        constraints,
        runtime_state,
        vehicle_dimensions_m,
        entry_direction=entry_direction,
        user_floor_expression=instruction,
    )

    target_candidate_side = None
    target_candidate_evidence: list[str] = []
    if target_candidate_key:
        target_candidate = next(
            (
                candidate
                for candidate in constraints.candidates
                if candidate.constraint_candidate_key == target_candidate_key
            ),
            None,
        )
        if target_candidate is not None and runtime_state is not None:
            target_candidate_side = _ego_relative_side(
                target_candidate, runtime_state
            )
            target_candidate_evidence.append(
                "candidate_center_m=(%.3f,%.3f)"
                % (
                    target_candidate.center_world_m[0],
                    target_candidate.center_world_m[1],
                )
            )
            ego = runtime_state.ego
            if (
                ego.available
                and ego.location_xyz_m is not None
                and ego.yaw_deg is not None
            ):
                target_candidate_evidence.append(
                    "ego_pose_m=(%.3f,%.3f,%.3f)"
                    % (
                        ego.location_xyz_m[0],
                        ego.location_xyz_m[1],
                        ego.yaw_deg,
                    )
                )
            else:
                target_candidate_evidence.append("ego_pose_unavailable")
            target_candidate_evidence.append("_ego_relative_side")
        elif target_candidate is None:
            target_candidate_evidence.append(
                "target_candidate_not_in_constraint_set"
            )

    provenance = evaluate_constraint_provenance(
        instruction,
        goal=goal,
        understanding=understanding,
        filters=filters,
        runtime=runtime_state,
        floor_levels=constraints.floor_levels,
        scene_dominant_level_id=constraints.dominant_level_id,
        scene_id=constraints.scene_id,
        target_candidate_side=target_candidate_side,
        target_candidate_key=target_candidate_key,
        target_candidate_evidence=tuple(target_candidate_evidence),
    )

    hard_conflicts = list(provenance.conflicts)
    hard_conflicts.extend(
        _model_interpretation_conflicts(
            understanding_for_filters,
            deterministic_goal,
            goal_error,
            entry_direction=entry_direction,
        )
    )
    if entry_direction_error is not None:
        hard_conflicts.append(
            f"entry_direction_conflict:{entry_direction_error}"
        )
    model_notes = list(model_suggestion_notes)
    model_notes.extend(provenance.model_suggestions)
    audit_notes = tuple(dict.fromkeys([*hard_conflicts, *model_notes]))

    floor_conflict_prefixes = (
        "floor_requirement_not_in_scene:",
        "contradictory_user_floor:",
        "ambiguous_user_floor:",
        "unsupported_user_floor:",
    )
    non_floor_hard_conflicts = [
        item
        for item in hard_conflicts
        if not item.startswith(floor_conflict_prefixes)
    ]
    understanding_status = (
        UNDERSTANDING_INTERPRETATION_CONFLICT
        if non_floor_hard_conflicts
        else UNDERSTANDING_COMPLETE
    )

    if floor_error is not None:
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=understanding_status,
            grounding_status=GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE,
            understanding=understanding_for_filters,
            goal=goal,
            parking_instruction=parking_instruction,
            raw_output=raw_output,
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=tuple(dict.fromkeys([floor_error, *audit_notes])),
            conflicts=tuple(dict.fromkeys([floor_error, *audit_notes])),
            task_id=task_id,
            constraint_provenance=provenance.to_metadata(),
        )
    if understanding_status == UNDERSTANDING_INTERPRETATION_CONFLICT:
        return _empty_task(
            instruction=instruction,
            constraints=constraints,
            runtime=runtime_state,
            filters=filters,
            understanding_status=understanding_status,
            grounding_status=GROUNDING_INTERPRETATION_CONFLICT,
            understanding=understanding_for_filters,
            goal=goal,
            parking_instruction=parking_instruction,
            raw_output=raw_output,
            prompt_metadata=prompt_metadata,
            source_paths=paths,
            taichu_called=True,
            model_duration_ms=duration,
            reasons=audit_notes,
            conflicts=audit_notes,
            task_id=task_id,
            constraint_provenance=provenance.to_metadata(),
        )

    candidate_grounding = tuple(
        _ground_candidate(candidate, runtime_state, filters)
        for candidate in constraints.candidates
    )
    eligible = [
        item
        for item in candidate_grounding
        if item.eligibility == ELIGIBLE_FOR_VERIFICATION
    ]
    pending = [
        item
        for item in candidate_grounding
        if item.eligibility.startswith("PENDING_")
    ]

    if runtime_state is None:
        grounding_status = GROUNDING_PENDING_RUNTIME_STATE
        grounding_readiness = BLOCKED_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_RUNTIME_STATE
        reasons = ("no runtime scene state attached",)
    elif not runtime_state.is_valid_runtime_state:
        grounding_status = GROUNDING_PENDING_RUNTIME_STATE
        grounding_readiness = BLOCKED_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_RUNTIME_STATE
        reasons = (
            f"runtime state is not valid: {runtime_state.association_status}",
        )
    elif eligible:
        grounding_status = GROUNDING_CANDIDATE_SET_READY
        grounding_readiness = READY_FOR_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_TARGET_BINDING_REQUIRED
        reasons = (
            f"{len(eligible)} candidate(s) pass task filters and await "
            "AB-03-02-04 target binding",
        )
    elif pending:
        side_pending = any(
            item.eligibility
            in (PENDING_SIDE_EVIDENCE, PENDING_ENTRY_SIDE_EVIDENCE)
            for item in pending
        )
        if side_pending:
            grounding_status = GROUNDING_PENDING_SIDE_EVIDENCE
        else:
            grounding_status = GROUNDING_PENDING_OCCUPANCY_EVIDENCE
        grounding_readiness = READY_FOR_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_OCCUPANCY_EVIDENCE
        reasons = (
            f"{len(pending)} candidate(s) remain pending evidence",
        )
    else:
        grounding_status = GROUNDING_NO_GEOMETRIC_CANDIDATE
        grounding_readiness = BLOCKED_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_NO_CANDIDATE
        reasons = ("no candidate satisfies the task filters",)

    if understanding.decision == TaskUnderstandingAction.SAFE_STOP:
        grounding_status = GROUNDING_MODEL_SAFE_STOP
        grounding_readiness = BLOCKED_TARGET_GROUNDING
        planning_readiness = PLANNING_BLOCKED_TASK_UNDERSTANDING
        reasons = ("model_requested_safe_stop",) + tuple(reasons)

    confirmed = _dedupe(
        [
            f"task_type:{AUTONOMOUS_VALET_PARKING}",
            f"target_selection:{filters.target_selection}",
            (
                f"floor_requirement:{filters.floor_requirement}"
                if filters.floor_requirement is not None
                else "floor_requirement:unspecified"
            ),
            f"instruction_parsed:{parking_instruction is not None}",
            f"scene_candidates:{constraints.candidate_count}",
        ]
    )
    unconfirmed = _dedupe(
        [
            "target_identity_is_not_bound",
            "whole_bay_vacancy_is_not_established",
            "planning_is_not_authorized",
            "model_claims_require_deterministic_verification",
        ]
    )
    model_entry = str(understanding.preferred_entry_side or "").strip().upper()
    if not entry_direction and model_entry not in ("", "UNKNOWN"):
        unconfirmed = _dedupe(
            [
                *unconfirmed,
                f"model_entry_side_not_instruction_evidence:{model_entry}",
            ]
        )
    unknown = [
        "runtime_state:UNAVAILABLE" if runtime_state is None else (
            "runtime_state:VALID"
            if runtime_state.is_valid_runtime_state
            else "runtime_state:PARTIAL_OR_INVALID"
        ),
    ]
    if runtime_state is not None and not runtime_state.ego.available:
        unknown.append("ego_pose:UNAVAILABLE")
    if runtime_state is not None and (
        runtime_state.runtime_floor_evidence.status != "AVAILABLE"
    ):
        unknown.append("runtime_floor_evidence:UNKNOWN")
    if runtime_state is not None and (
        runtime_state.runtime_floor_evidence.level_id is None
    ):
        unknown.append("runtime_floor_level:UNKNOWN")
    if filters.vehicle_length_m is None:
        unknown.append("vehicle_dimensions:UNKNOWN")
    if (
        filters.side_requirement in (SIDE_LEFT, SIDE_RIGHT, SIDE_AHEAD)
        and (runtime_state is None or not runtime_state.ego.available)
    ):
        unknown.append("ego_relative_side:UNKNOWN")

    missing: list[str] = []
    if runtime_state is None or not runtime_state.ego.available:
        missing.append("live_ego_pose")
    if runtime_state is None or not runtime_state.is_valid_runtime_state:
        missing.append("valid_runtime_scene_state")
    if any(
        item.eligibility
        in (PENDING_OCCUPANCY_EVIDENCE, PENDING_RUNTIME_EVIDENCE)
        for item in candidate_grounding
    ):
        missing.append("whole_bay_occupancy_verification")
    if eligible:
        missing.append("whole_bay_vacancy_evidence")
    if any(
        item.eligibility
        in (PENDING_SIDE_EVIDENCE, PENDING_ENTRY_SIDE_EVIDENCE)
        for item in candidate_grounding
    ):
        missing.append("side_or_entry_evidence")
    if filters.landmark_requirement == LANDMARK_NEAR_EXIT:
        missing.append("verified_exit_anchor")
    if filters.vehicle_length_m is None:
        missing.append("vehicle_dimensions")
    missing.append("target_identity_binding")

    conflicts = [
        *audit_notes,
        *[
            f"candidate_conflict:{item.constraint_candidate_key}"
            for item in candidate_grounding
            if item.conflict
        ],
    ]

    return AutonomousParkingTask(
        schema_version=TASK_SCHEMA_VERSION,
        task_id=(
            task_id
            or f"ab03-task-{_digest([instruction, constraints.scene_id])[:16]}"
        ),
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction=instruction,
        understanding_status=understanding_status,
        model_understanding=understanding_for_filters,
        parking_goal=goal,
        parking_instruction=parking_instruction,
        filters=filters,
        candidate_grounding=candidate_grounding,
        scene_reference={
            "scene_id": constraints.scene_id,
            "snapshot_id": constraints.snapshot_id,
            "model_id": constraints.model_id,
            "map_name": constraints.world_identity.get("map_name"),
            "candidate_count": constraints.candidate_count,
            "effective_candidate_count": constraints.effective_candidate_count,
        },
        runtime_reference=_runtime_reference(runtime_state),
        confirmed_conditions=confirmed,
        unconfirmed_conditions=unconfirmed,
        unknown_conditions=tuple(unknown),
        conflicts=tuple(dict.fromkeys(conflicts)),
        missing_evidence=tuple(dict.fromkeys(missing)),
        grounding_status=grounding_status,
        grounding_readiness=grounding_readiness,
        planning_readiness=planning_readiness,
        reasons=tuple(reasons),
        taichu_called=True,
        model_duration_ms=duration,
        raw_model_output=raw_output,
        prompt_metadata=prompt_metadata,
        source_paths=paths,
        created_at_utc=_utc_now(),
        limitations=(
            "task definition only; no target is bound and no execution is authorized",
            "CLEAR_AT_TESTED_QUERY is not VACANT and does not prove whole-bay vacancy",
            "UNKNOWN, OCCUPIED and CONFLICT evidence is never overwritten by the model",
            "a valid task understanding is distinct from binding, planning and parking",
            "model-inferred constraints are suggestions; only USER_EXPLICIT or "
            "SCENE_OBSERVED constraints can affect candidate filtering",
        ),
        constraint_provenance=provenance.to_metadata(),
    )
