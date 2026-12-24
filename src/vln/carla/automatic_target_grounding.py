"""AB-03-02-04: automatic target grounding from a structured parking task.

The module evaluates every geometry candidate against four independent
questions and keeps the answers separate:

1. semantic intent match -- does the candidate satisfy the user's task filters?
2. constraint qualification -- is the geometry usable for this vehicle/floor?
3. production identity -- is there an explicit, registered bay mapping?
4. occupancy evidence -- runtime ray-cast status and, when available, the
   existing visual :func:`assess_target_occupancy` result.

Only then is planning readiness computed. Target-grounding success is not
planning readiness; planning readiness is not parking completion.

Hard rules:

* a geometry candidate key is never a production bay id;
* identity comes only from an explicit ``ProductionIdentityMapping`` whose
  ``bay_id``/``slot_node_id`` exist in the registered ``BAY_ENTITIES``;
* proximity, ordering and candidate indexes never create identity;
* ``CLEAR_AT_TESTED_QUERY`` is never promoted to ``VACANT``;
* ``UNKNOWN``, ``OCCUPIED`` and ``CONFLICT`` are preserved;
* no ego / invalid runtime may still produce candidate grounding, but planning
  readiness stays ``NOT_READY``;
* the module does not bind a target on the model's behalf, does not create an
  AgentIntent and does not touch the Kernel.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    EXCLUDED_CANDIDATE_STATUS,
    EXCLUDED_FLOOR_MISMATCH,
    EXCLUDED_VEHICLE_TOO_LARGE,
    GROUNDING_CANDIDATE_SET_READY,
    GROUNDING_INTERPRETATION_CONFLICT,
    GROUNDING_MODEL_CALL_FAILED,
    GROUNDING_MODEL_OUTPUT_INVALID,
    GROUNDING_MODEL_SAFE_STOP,
    GROUNDING_NO_GEOMETRIC_CANDIDATE,
    GROUNDING_PENDING_OCCUPANCY_EVIDENCE,
    GROUNDING_PENDING_RUNTIME_STATE,
    GROUNDING_PENDING_SIDE_EVIDENCE,
    GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE,
    UNDERSTANDING_COMPLETE,
    AutonomousParkingTask,
    CandidateTaskGrounding,
)
from vln.carla.entry_clearance import (
    ENTRY_CLEARANCE_CLEAR,
    ENTRY_CLEARANCE_STATUSES,
)
from vln.carla.parking_entities import bay_entity, polygon_intersection_area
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
from vln.nav.binding_recovery import (
    RECOVERY_OCCUPIED,
    RECOVERY_VACANT,
    TargetIdentityObservation,
    TargetOccupancyAssessment,
    TargetOccupancyEvidence,
    assess_target_occupancy,
)
from vln.nav.parking_request import SIDE_AHEAD, SIDE_LEFT, SIDE_RIGHT
from vln.parking.goal_understanding import (
    TARGET_SELECTION_EXPLICIT_BAY,
    TARGET_SELECTION_NEAREST_AVAILABLE,
)

__all__ = [
    "TARGET_GROUNDING_SCHEMA_VERSION",
    "IDENTITY_CONFIRMED_PRODUCTION",
    "IDENTITY_NOT_MAPPED",
    "IDENTITY_CONFLICT",
    "IDENTITY_UNREGISTERED",
    "IDENTITY_MAPPING_INVALID",
    "OCCUPANCY_VACANT",
    "OCCUPANCY_OCCUPIED",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_CONFLICT",
    "OCCUPANCY_CLEAR_AT_TESTED_QUERY",
    "OCCUPANCY_OUTSIDE",
    "CONSTRAINT_QUALIFIED",
    "CONSTRAINT_NOT_QUALIFIED",
    "CONSTRAINT_UNKNOWN",
    "GROUNDING_GROUNDED",
    "GROUNDING_AMBIGUOUS",
    "GROUNDING_NOT_GROUNDED",
    "GROUNDING_NO_CANDIDATES",
    "PLANNING_READY",
    "PLANNING_NOT_READY",
    "ProductionIdentityMapping",
    "GroundedTargetCandidate",
    "AutomaticTargetGrounding",
    "ground_targets",
    "automatic_target_grounding_from_metadata",
    "load_automatic_target_grounding",
]

TARGET_GROUNDING_SCHEMA_VERSION = "1"

IDENTITY_CONFIRMED_PRODUCTION = "CONFIRMED"
IDENTITY_NOT_MAPPED = "NOT_MAPPED"
IDENTITY_CONFLICT = "CONFLICT"
IDENTITY_UNREGISTERED = "UNREGISTERED"
IDENTITY_MAPPING_INVALID = "INVALID"
_IDENTITY_STATUSES = frozenset(
    {
        IDENTITY_CONFIRMED_PRODUCTION,
        IDENTITY_NOT_MAPPED,
        IDENTITY_CONFLICT,
        IDENTITY_UNREGISTERED,
        IDENTITY_MAPPING_INVALID,
    }
)

OCCUPANCY_VACANT = "VACANT"
OCCUPANCY_OCCUPIED = "OCCUPIED"
OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_CONFLICT = "CONFLICT"
OCCUPANCY_CLEAR_AT_TESTED_QUERY = STATE_CLEAR_AT_TESTED_QUERY
OCCUPANCY_OUTSIDE = "OUTSIDE"
_OCCUPANCY_STATUSES = frozenset(
    {
        OCCUPANCY_VACANT,
        OCCUPANCY_OCCUPIED,
        OCCUPANCY_UNKNOWN,
        OCCUPANCY_CONFLICT,
        OCCUPANCY_CLEAR_AT_TESTED_QUERY,
        OCCUPANCY_OUTSIDE,
    }
)

CONSTRAINT_QUALIFIED = "QUALIFIED"
CONSTRAINT_NOT_QUALIFIED = "NOT_QUALIFIED"
CONSTRAINT_UNKNOWN = "UNKNOWN"

GROUNDING_GROUNDED = "GROUNDED"
GROUNDING_AMBIGUOUS = "AMBIGUOUS"
GROUNDING_NOT_GROUNDED = "NOT_GROUNDED"
GROUNDING_NO_CANDIDATES = "NO_CANDIDATES"

PLANNING_READY = "READY_FOR_PLANNER_ADAPTER"
PLANNING_NOT_READY = "NOT_READY"

_TASK_GROUNDABLE_STATUSES = frozenset(
    {
        GROUNDING_CANDIDATE_SET_READY,
        GROUNDING_PENDING_RUNTIME_STATE,
        GROUNDING_PENDING_OCCUPANCY_EVIDENCE,
        GROUNDING_PENDING_SIDE_EVIDENCE,
    }
)
_TASK_BLOCKING_STATUSES = frozenset(
    {
        GROUNDING_MODEL_CALL_FAILED,
        GROUNDING_MODEL_OUTPUT_INVALID,
        GROUNDING_MODEL_SAFE_STOP,
        GROUNDING_INTERPRETATION_CONFLICT,
        GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE,
        GROUNDING_NO_GEOMETRIC_CANDIDATE,
    }
)


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _digest(value: object) -> str:
    payload = json.dumps(value, sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


@dataclass(frozen=True)
class ProductionIdentityMapping:
    """An explicit, traceable mapping from one geometry candidate to a bay.

    The mapping is trusted *input*, not an inference. ``bay_id`` and
    ``slot_node_id`` must belong to the existing registered ``BAY_ENTITIES``;
    the source and evidence reference are retained for audit.
    """

    constraint_candidate_key: str
    bay_id: str
    slot_node_id: str
    source: str
    evidence_ref: str

    def __post_init__(self) -> None:
        for name in (
            "constraint_candidate_key",
            "bay_id",
            "slot_node_id",
            "source",
            "evidence_ref",
        ):
            _nonblank(getattr(self, name), name)

    def to_metadata(self) -> dict:
        return {
            "constraint_candidate_key": self.constraint_candidate_key,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "source": self.source,
            "evidence_ref": self.evidence_ref,
            "identity_inferred_from_geometry": False,
        }


@dataclass(frozen=True)
class GroundedTargetCandidate:
    """One candidate's independent grounding dimensions."""

    constraint_candidate_key: str
    original_candidate_id: str
    level_id: str
    candidate_status: str
    production_bay_id: Optional[str]
    slot_node_id: Optional[str]
    production_identity_status: str
    identity_evidence: dict
    semantic_intent_match: Optional[bool]
    semantic_reasons: tuple[str, ...]
    constraint_qualification: str
    constraint_reasons: tuple[str, ...]
    occupancy_status: str
    occupancy_evidence: dict
    target_qualified: bool
    planning_readiness: str
    blocking_reasons: tuple[str, ...]
    distance_m: Optional[float]
    selection_rank: Optional[int]
    task_eligibility: Optional[str]
    source_references: dict
    #: CAP-15-05-04 swept-region Entry Clearance for this candidate. ``None``
    #: means no candidate trajectory was supplied; every non-CLEAR status
    #: blocks planning readiness and the full assessment stays in
    #: ``occupancy_evidence["runtime"]["entry_clearance"]``.
    entry_clearance_status: Optional[str] = None

    def __post_init__(self) -> None:
        _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        _nonblank(self.original_candidate_id, "original_candidate_id")
        _nonblank(self.level_id, "level_id")
        if self.production_identity_status not in _IDENTITY_STATUSES:
            raise ValueError(
                f"unknown production identity status "
                f"{self.production_identity_status!r}"
            )
        if self.semantic_intent_match is not None and type(
            self.semantic_intent_match
        ) is not bool:
            raise ValueError("semantic_intent_match must be bool or None")
        if self.constraint_qualification not in (
            CONSTRAINT_QUALIFIED,
            CONSTRAINT_NOT_QUALIFIED,
            CONSTRAINT_UNKNOWN,
        ):
            raise ValueError(
                f"unknown constraint qualification "
                f"{self.constraint_qualification!r}"
            )
        if self.occupancy_status not in _OCCUPANCY_STATUSES:
            raise ValueError(
                f"unsupported occupancy status {self.occupancy_status!r}"
            )
        if type(self.target_qualified) is not bool:
            raise ValueError("target_qualified must be a bool")
        if self.planning_readiness not in (PLANNING_READY, PLANNING_NOT_READY):
            raise ValueError(
                f"unknown planning readiness {self.planning_readiness!r}"
            )
        if (
            self.entry_clearance_status is not None
            and self.entry_clearance_status not in ENTRY_CLEARANCE_STATUSES
        ):
            raise ValueError(
                "unknown entry clearance status "
                f"{self.entry_clearance_status!r}"
            )
        if self.distance_m is not None and _finite(self.distance_m, "distance_m") < 0:
            raise ValueError("distance_m must be non-negative")
        if self.selection_rank is not None:
            if type(self.selection_rank) is not int or self.selection_rank < 1:
                raise ValueError("selection_rank must be a positive int or None")
        if self.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION:
            _nonblank(self.production_bay_id, "production_bay_id")
            _nonblank(self.slot_node_id, "slot_node_id")
        elif self.production_bay_id is not None or self.slot_node_id is not None:
            raise ValueError(
                "unconfirmed identity must not expose production bay/slot ids"
            )

    def to_metadata(self) -> dict:
        return {
            "constraint_candidate_key": self.constraint_candidate_key,
            "original_candidate_id": self.original_candidate_id,
            "level_id": self.level_id,
            "candidate_status": self.candidate_status,
            "candidate_geometry_copied": False,
            "production_bay_id": self.production_bay_id,
            "slot_node_id": self.slot_node_id,
            "production_identity_status": self.production_identity_status,
            "identity_evidence": dict(self.identity_evidence),
            "semantic_intent_match": self.semantic_intent_match,
            "semantic_reasons": list(self.semantic_reasons),
            "constraint_qualification": self.constraint_qualification,
            "constraint_reasons": list(self.constraint_reasons),
            "occupancy_status": self.occupancy_status,
            "occupancy_evidence": dict(self.occupancy_evidence),
            "target_qualified": self.target_qualified,
            "planning_readiness": self.planning_readiness,
            "blocking_reasons": list(self.blocking_reasons),
            "distance_m": (
                None if self.distance_m is None else round(self.distance_m, 6)
            ),
            "selection_rank": self.selection_rank,
            "task_eligibility": self.task_eligibility,
            "source_references": dict(self.source_references),
            "entry_clearance_status": self.entry_clearance_status,
        }

    @classmethod
    def from_metadata(
        cls, value: Mapping[str, Any]
    ) -> "GroundedTargetCandidate":
        return cls(
            constraint_candidate_key=str(value["constraint_candidate_key"]),
            original_candidate_id=str(value["original_candidate_id"]),
            level_id=str(value["level_id"]),
            candidate_status=str(value["candidate_status"]),
            production_bay_id=value.get("production_bay_id"),
            slot_node_id=value.get("slot_node_id"),
            production_identity_status=str(value["production_identity_status"]),
            identity_evidence=dict(value.get("identity_evidence", {})),
            semantic_intent_match=value.get("semantic_intent_match"),
            semantic_reasons=tuple(
                str(item) for item in value.get("semantic_reasons", ())
            ),
            constraint_qualification=str(value["constraint_qualification"]),
            constraint_reasons=tuple(
                str(item) for item in value.get("constraint_reasons", ())
            ),
            occupancy_status=str(value["occupancy_status"]),
            occupancy_evidence=dict(value.get("occupancy_evidence", {})),
            target_qualified=bool(value["target_qualified"]),
            planning_readiness=str(value["planning_readiness"]),
            blocking_reasons=tuple(
                str(item) for item in value.get("blocking_reasons", ())
            ),
            distance_m=(
                None
                if value.get("distance_m") is None
                else float(value["distance_m"])
            ),
            selection_rank=value.get("selection_rank"),
            task_eligibility=value.get("task_eligibility"),
            source_references=dict(value.get("source_references", {})),
            entry_clearance_status=value.get("entry_clearance_status"),
        )


@dataclass(frozen=True)
class AutomaticTargetGrounding:
    """The complete automatic target-grounding result."""

    schema_version: str
    task_id: str
    scene_id: str
    runtime_scene_id: Optional[str]
    candidates: tuple[GroundedTargetCandidate, ...]
    grounding_status: str
    selected_candidate_key: Optional[str]
    selected_bay_id: Optional[str]
    selected_slot_node_id: Optional[str]
    planner_target: Optional[dict]
    planning_readiness: str
    blocking_reasons: tuple[str, ...]
    identity_summary: dict
    occupancy_counts: dict
    provenance: dict
    limitations: tuple[str, ...]
    created_at_utc: str

    def __post_init__(self) -> None:
        if self.schema_version != TARGET_GROUNDING_SCHEMA_VERSION:
            raise ValueError("unexpected target grounding schema version")
        _nonblank(self.task_id, "task_id")
        _nonblank(self.scene_id, "scene_id")
        if self.grounding_status not in (
            GROUNDING_GROUNDED,
            GROUNDING_AMBIGUOUS,
            GROUNDING_NOT_GROUNDED,
            GROUNDING_NO_CANDIDATES,
        ):
            raise ValueError(
                f"unknown grounding status {self.grounding_status!r}"
            )
        if self.planning_readiness not in (PLANNING_READY, PLANNING_NOT_READY):
            raise ValueError(
                f"unknown planning readiness {self.planning_readiness!r}"
            )
        grounded = self.grounding_status == GROUNDING_GROUNDED
        if grounded != (self.selected_candidate_key is not None):
            raise ValueError(
                "only GROUNDED results carry a selected candidate key"
            )
        if grounded != (self.planner_target is not None):
            raise ValueError("only GROUNDED results carry a planner target")
        if self.planning_readiness == PLANNING_READY and not grounded:
            raise ValueError("planning cannot be READY without a grounded target")
        if grounded and (
            self.selected_bay_id is None or self.selected_slot_node_id is None
        ):
            raise ValueError("a grounded target needs bay and slot identity")

    @property
    def selected_candidate(self) -> Optional[GroundedTargetCandidate]:
        if self.selected_candidate_key is None:
            return None
        return self.candidate(self.selected_candidate_key)

    def candidate(self, key: str) -> GroundedTargetCandidate:
        for item in self.candidates:
            if item.constraint_candidate_key == key:
                return item
        raise KeyError(key)

    def candidate_by_key(self, key: str) -> GroundedTargetCandidate:
        return self.candidate(key)

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "runtime_scene_id": self.runtime_scene_id,
            "grounding_status": self.grounding_status,
            "grounding_success_is_planning_readiness": False,
            "selected_candidate_key": self.selected_candidate_key,
            "selected_bay_id": self.selected_bay_id,
            "selected_slot_node_id": self.selected_slot_node_id,
            "planner_target": (
                None if self.planner_target is None else dict(self.planner_target)
            ),
            "planning_readiness": self.planning_readiness,
            "blocking_reasons": list(self.blocking_reasons),
            "candidate_count": len(self.candidates),
            "qualified_candidate_count": sum(
                1 for item in self.candidates if item.target_qualified
            ),
            "candidates": [item.to_metadata() for item in self.candidates],
            "identity_summary": dict(self.identity_summary),
            "occupancy_counts": dict(self.occupancy_counts),
            "provenance": dict(self.provenance),
            "created_at_utc": self.created_at_utc,
            "limitations": list(self.limitations),
            "semantic_note": (
                "target grounding only; no AgentIntent, motion authorization "
                "or parking completion is produced"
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
    def from_metadata(cls, value: Mapping[str, Any]) -> "AutomaticTargetGrounding":
        schema = str(value.get("schema_version"))
        if schema != TARGET_GROUNDING_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported target grounding schema {schema!r}; expected "
                f"{TARGET_GROUNDING_SCHEMA_VERSION!r}"
            )
        return cls(
            schema_version=schema,
            task_id=str(value["task_id"]),
            scene_id=str(value["scene_id"]),
            runtime_scene_id=value.get("runtime_scene_id"),
            candidates=tuple(
                GroundedTargetCandidate.from_metadata(item)
                for item in value.get("candidates", ())
            ),
            grounding_status=str(value["grounding_status"]),
            selected_candidate_key=value.get("selected_candidate_key"),
            selected_bay_id=value.get("selected_bay_id"),
            selected_slot_node_id=value.get("selected_slot_node_id"),
            planner_target=(
                None
                if value.get("planner_target") is None
                else dict(value["planner_target"])
            ),
            planning_readiness=str(value["planning_readiness"]),
            blocking_reasons=tuple(
                str(item) for item in value.get("blocking_reasons", ())
            ),
            identity_summary=dict(value.get("identity_summary", {})),
            occupancy_counts=dict(value.get("occupancy_counts", {})),
            provenance=dict(value.get("provenance", {})),
            limitations=tuple(
                str(item) for item in value.get("limitations", ())
            ),
            created_at_utc=str(value.get("created_at_utc", "")),
        )


def automatic_target_grounding_from_metadata(
    value: Mapping[str, Any],
) -> AutomaticTargetGrounding:
    return AutomaticTargetGrounding.from_metadata(value)


def load_automatic_target_grounding(
    path: str | Path,
) -> AutomaticTargetGrounding:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read target grounding {source}: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise ValueError("target grounding root must be an object")
    return AutomaticTargetGrounding.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Identity mapping
# --------------------------------------------------------------------------- #


def _identity_index(
    constraints: SceneConstraintSet,
    mappings: Sequence[ProductionIdentityMapping],
) -> tuple[dict[str, dict], dict]:
    candidate_keys = {item.constraint_candidate_key for item in constraints.candidates}
    by_key: dict[str, list[ProductionIdentityMapping]] = {}
    orphan: list[str] = []
    for mapping in mappings:
        if mapping.constraint_candidate_key not in candidate_keys:
            orphan.append(mapping.constraint_candidate_key)
            continue
        by_key.setdefault(mapping.constraint_candidate_key, []).append(mapping)

    result: dict[str, dict] = {}
    valid_bay_keys: dict[str, set[str]] = {}
    for key, items in by_key.items():
        distinct = {(item.bay_id, item.slot_node_id) for item in items}
        if len(distinct) > 1:
            result[key] = {
                "status": IDENTITY_CONFLICT,
                "claimed": [
                    {
                        "bay_id": item.bay_id,
                        "slot_node_id": item.slot_node_id,
                        "source": item.source,
                        "evidence_ref": item.evidence_ref,
                    }
                    for item in items
                ],
                "reasons": ["multiple production identities claimed for one candidate"],
            }
            continue
        mapping = items[0]
        try:
            entity = bay_entity(mapping.bay_id)
        except KeyError:
            result[key] = {
                "status": IDENTITY_UNREGISTERED,
                "claimed": [mapping.to_metadata()],
                "reasons": [f"bay_id_not_in_registry:{mapping.bay_id}"],
            }
            continue
        if entity.slot_node_id != mapping.slot_node_id:
            result[key] = {
                "status": IDENTITY_MAPPING_INVALID,
                "claimed": [mapping.to_metadata()],
                "reasons": [
                    "slot_node_id_does_not_match_registered_bay:"
                    f"{mapping.slot_node_id}!={entity.slot_node_id}"
                ],
            }
            continue
        result[key] = {
            "status": IDENTITY_CONFIRMED_PRODUCTION,
            "bay_id": entity.bay_id,
            "slot_node_id": entity.slot_node_id,
            "source": mapping.source,
            "evidence_ref": mapping.evidence_ref,
            "claimed": [mapping.to_metadata()],
            "reasons": ["explicit registered mapping"],
        }
        valid_bay_keys.setdefault(entity.bay_id, set()).add(key)

    duplicate_bays: dict[str, list[str]] = {}
    for bay_id, keys in valid_bay_keys.items():
        if len(keys) > 1:
            duplicate_bays[bay_id] = sorted(keys)
            for key in keys:
                entry = result[key]
                result[key] = {
                    "status": IDENTITY_CONFLICT,
                    "claimed": entry["claimed"],
                    "reasons": [
                        f"registered identity {bay_id} is claimed by multiple "
                        "candidates"
                    ],
                }

    summary = {
        "mapping_count": len(mappings),
        "candidate_mapping_count": len(by_key),
        "confirmed_count": sum(
            1
            for item in result.values()
            if item["status"] == IDENTITY_CONFIRMED_PRODUCTION
        ),
        "conflicted_candidate_keys": [
            key
            for key, item in result.items()
            if item["status"] == IDENTITY_CONFLICT
        ],
        "duplicate_bay_ids": duplicate_bays,
        "orphan_candidate_keys": orphan,
        "identity_inferred_from_geometry": False,
    }
    return result, summary


def _identity_for_candidate(
    key: str, index: Mapping[str, Mapping[str, Any]]
) -> tuple[str, Optional[str], Optional[str], dict]:
    entry = index.get(key)
    if entry is None:
        return IDENTITY_NOT_MAPPED, None, None, {
            "status": IDENTITY_NOT_MAPPED,
            "reason": "no explicit production identity mapping",
        }
    status = str(entry["status"])
    if status == IDENTITY_CONFIRMED_PRODUCTION:
        return status, str(entry["bay_id"]), str(entry["slot_node_id"]), {
            "status": status,
            "bay_id": entry["bay_id"],
            "slot_node_id": entry["slot_node_id"],
            "source": entry["source"],
            "evidence_ref": entry["evidence_ref"],
            "registry": "vln.carla.parking_entities.BAY_ENTITIES",
            "reasons": list(entry["reasons"]),
        }
    return status, None, None, {
        "status": status,
        "claimed": entry.get("claimed", ()),
        "reasons": list(entry.get("reasons", ())),
    }


# --------------------------------------------------------------------------- #
# Occupancy
# --------------------------------------------------------------------------- #


def _runtime_association(
    runtime: Optional[RuntimeSceneState], candidate_key: str
):
    if runtime is None:
        return None
    for item in runtime.candidate_associations:
        if item.constraint_candidate_key == candidate_key:
            return item
    return None


def _visual_status(assessment: TargetOccupancyAssessment) -> str:
    if (
        assessment.decision_code == "OCCUPANCY_CONFLICT"
        or assessment.cross_stage_conflict
        or assessment.cross_view_conflict
    ):
        return OCCUPANCY_CONFLICT
    if assessment.occupancy == RECOVERY_OCCUPIED:
        return OCCUPANCY_OCCUPIED
    if assessment.occupancy == RECOVERY_VACANT and assessment.sufficient:
        return OCCUPANCY_VACANT
    return OCCUPANCY_UNKNOWN


def _merge_occupancy(
    runtime_status: str,
    runtime_conflict: bool,
    visual_status: Optional[str],
    dynamic_status: Optional[str] = None,
) -> str:
    if runtime_conflict or visual_status == OCCUPANCY_CONFLICT:
        return OCCUPANCY_CONFLICT
    if dynamic_status == OCCUPANCY_OCCUPIED:
        if (
            visual_status == OCCUPANCY_VACANT
            or runtime_status == STATE_CLEAR_AT_TESTED_QUERY
        ):
            return OCCUPANCY_CONFLICT
        return OCCUPANCY_OCCUPIED
    if dynamic_status == OCCUPANCY_UNKNOWN:
        if (
            visual_status == OCCUPANCY_OCCUPIED
            or runtime_status == STATE_OCCUPIED
        ):
            return OCCUPANCY_OCCUPIED
        return OCCUPANCY_UNKNOWN
    if visual_status == OCCUPANCY_VACANT and runtime_status == STATE_OCCUPIED:
        return OCCUPANCY_CONFLICT
    if visual_status == OCCUPANCY_OCCUPIED or runtime_status == STATE_OCCUPIED:
        return OCCUPANCY_OCCUPIED
    if visual_status == OCCUPANCY_VACANT:
        return OCCUPANCY_VACANT
    if runtime_status == STATE_CLEAR_AT_TESTED_QUERY:
        return OCCUPANCY_CLEAR_AT_TESTED_QUERY
    if runtime_status == STATE_OUTSIDE:
        return OCCUPANCY_OUTSIDE
    return OCCUPANCY_UNKNOWN


def _dynamic_evidence_summary(constraint: Any) -> Optional[dict]:
    if constraint is None:
        return None
    return {
        "provided": True,
        "schema": "vln.carla.dynamic_obstacle_constraint.v1",
        "source": (
            "scene_input.dynamic_actor_identity+"
            "dynamic_actor_to_cell_attribution"
        ),
        "trusted": bool(getattr(constraint, "trusted", False)),
        "evidence_status": getattr(constraint, "evidence_status", None),
        "evidence_digest": getattr(constraint, "evidence_digest", None),
        "probe_valid": getattr(constraint, "probe_valid", None),
        "frame_provenance_status": getattr(
            constraint, "frame_provenance_status", None
        ),
        "evidence_frame_before": getattr(
            constraint, "evidence_frame_before", None
        ),
        "evidence_frame_after": getattr(
            constraint, "evidence_frame_after", None
        ),
        "capture_frame_before": getattr(
            constraint, "capture_frame_before", None
        ),
        "capture_frame_after": getattr(constraint, "capture_frame_after", None),
        "captured_at_utc": getattr(constraint, "captured_at_utc", None),
        "checked_actor_ids": [
            actor.actor_id for actor in getattr(constraint, "actors", ())
        ],
        "unresolved_actor_ids": list(
            getattr(constraint, "unresolved_actor_ids", ())
        ),
        "evidence_reasons": list(getattr(constraint, "evidence_reasons", ())),
    }


def _aabb_overlaps_polygon(aabb: Mapping[str, Any], polygon) -> bool:
    x_span = aabb.get("x_span_m")
    y_span = aabb.get("y_span_m")
    if not (
        isinstance(x_span, (list, tuple))
        and len(x_span) >= 2
        and isinstance(y_span, (list, tuple))
        and len(y_span) >= 2
    ):
        return False
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    return bool(
        float(x_span[0]) < max(xs)
        and float(x_span[1]) > min(xs)
        and float(y_span[0]) < max(ys)
        and float(y_span[1]) > min(ys)
    )


def _dynamic_target_view(
    constraint: Any,
    *,
    identity_status: str,
    bay_id: Optional[str],
    slot_node_id: Optional[str],
    candidate_polygon: Sequence[Sequence[float]],
) -> tuple[Optional[str], dict]:
    """Assess actor-footprint overlap with the registered target bay polygon."""

    if constraint is None:
        return None, {
            "status": "NOT_PROVIDED",
            "reason": "no dynamic obstacle evidence supplied",
            "checked_actor_ids": [],
            "matched_actor_ids": [],
            "unresolved_actor_ids": [],
            "aabb_only_overlap_actor_ids": [],
            "actor_checks": [],
            "min_clearance_m": None,
            "evidence_ids": [],
            "reasons": [],
            "non_claim": (
                "dynamic actor footprint geometry only; AABB overlap is "
                "never an occupancy proof"
            ),
        }
    summary = _dynamic_evidence_summary(constraint) or {}
    if identity_status != IDENTITY_CONFIRMED_PRODUCTION:
        return None, {
            "status": "NOT_EVALUATED",
            "reason": "production identity is not confirmed",
            "checked_actor_ids": [],
            "matched_actor_ids": [],
            "unresolved_actor_ids": summary.get("unresolved_actor_ids", []),
            "aabb_only_overlap_actor_ids": [],
            "actor_checks": [],
            "min_clearance_m": None,
            "evidence_ids": [],
            "reasons": [],
            "evidence_digest": summary.get("evidence_digest"),
            "frame_provenance_status": summary.get(
                "frame_provenance_status"
            ),
            "evidence_status": summary.get("evidence_status"),
            "target_bay_polygon_source": None,
            "non_claim": (
                "dynamic actor footprint geometry only; AABB overlap is "
                "never an occupancy proof"
            ),
        }

    base_view = {
        "source": summary.get("source"),
        "evidence_status": summary.get("evidence_status"),
        "evidence_digest": summary.get("evidence_digest"),
        "probe_valid": summary.get("probe_valid"),
        "frame_provenance_status": summary.get("frame_provenance_status"),
        "evidence_frame_before": summary.get("evidence_frame_before"),
        "evidence_frame_after": summary.get("evidence_frame_after"),
        "capture_frame_before": summary.get("capture_frame_before"),
        "capture_frame_after": summary.get("capture_frame_after"),
        "captured_at_utc": summary.get("captured_at_utc"),
        "checked_actor_ids": list(summary.get("checked_actor_ids", ())),
        "unresolved_actor_ids": list(
            summary.get("unresolved_actor_ids", ())
        ),
        "non_claim": (
            "dynamic actor footprint geometry only; AABB overlap is never "
            "an occupancy proof"
        ),
    }
    if not summary.get("trusted") or summary.get("unresolved_actor_ids"):
        reasons = list(summary.get("evidence_reasons") or ())
        if summary.get("unresolved_actor_ids"):
            reasons.append("dynamic_actor_geometry_unresolved")
        if summary.get("trusted") is not True:
            reasons.append("dynamic_target_evidence_untrusted")
        return OCCUPANCY_UNKNOWN, {
            **base_view,
            "status": OCCUPANCY_UNKNOWN,
            "reason": "dynamic evidence not verified",
            "matched_actor_ids": [],
            "aabb_only_overlap_actor_ids": [],
            "actor_checks": [],
            "min_clearance_m": None,
            "evidence_ids": [],
            "reasons": list(dict.fromkeys(reasons)),
            "target_bay_polygon_source": None,
        }

    polygon: Optional[tuple[tuple[float, float], ...]] = None
    polygon_source = None
    if bay_id is not None and slot_node_id is not None:
        try:
            entity = bay_entity(bay_id)
        except KeyError:
            entity = None
        if entity is not None and entity.slot_node_id == slot_node_id:
            polygon = tuple(
                (float(point[0]), float(point[1]))
                for point in entity.polygon
            )
            polygon_source = f"vln.carla.parking_entities.bay_entity:{bay_id}"
    if polygon is None and len(candidate_polygon) >= 3:
        polygon = tuple(
            (float(point[0]), float(point[1]))
            for point in candidate_polygon
        )
        polygon_source = "candidate_polygon"
    if polygon is None:
        return OCCUPANCY_UNKNOWN, {
            **base_view,
            "status": OCCUPANCY_UNKNOWN,
            "reason": "target bay polygon unavailable",
            "matched_actor_ids": [],
            "aabb_only_overlap_actor_ids": [],
            "actor_checks": [],
            "min_clearance_m": None,
            "evidence_ids": [],
            "reasons": ["dynamic_target_bay_geometry_unavailable"],
            "target_bay_polygon_source": None,
        }

    from vln.carla.dynamic_obstacle_constraint import polygon_polygon_clearance

    checks: list[dict] = []
    matched: list[str] = []
    aabb_only: list[str] = []
    min_clearance: Optional[float] = None
    for actor in getattr(constraint, "actors", ()):
        footprint = tuple(
            (float(point[0]), float(point[1]))
            for point in actor.footprint_xy_m
        )
        clearance = float(polygon_polygon_clearance(footprint, polygon))
        overlap_area = float(polygon_intersection_area(footprint, polygon))
        footprint_overlap = clearance <= 1e-9 or overlap_area > 1e-9
        aabb_overlap = _aabb_overlaps_polygon(
            actor.world_aabb_m, polygon
        )
        if footprint_overlap:
            matched.append(actor.actor_id)
        elif aabb_overlap:
            aabb_only.append(actor.actor_id)
        if min_clearance is None or clearance < min_clearance:
            min_clearance = clearance
        checks.append(
            {
                "actor_id": actor.actor_id,
                "geometry_ref": actor.geometry_ref,
                "role_name": actor.role_name,
                "type_id": actor.type_id,
                "frame": actor.frame,
                "footprint_overlap": bool(footprint_overlap),
                "clearance_m": round(clearance, 6),
                "intersection_area_m2": round(overlap_area, 6),
                "aabb_overlap": bool(aabb_overlap),
                "aabb_only_overlap": bool(aabb_overlap and not footprint_overlap),
            }
        )
    digest = summary.get("evidence_digest")
    evidence_ids = sorted(
        {
            *(f"actor:{actor_id}" for actor_id in base_view["checked_actor_ids"]),
            *(
                [f"probe_evidence:{digest}"]
                if isinstance(digest, str) and digest
                else []
            ),
        }
    )
    if matched:
        reasons = [
            f"dynamic_actor_footprint_overlaps_target_bay:actor:{actor_id}"
            for actor_id in matched
        ]
        return OCCUPANCY_OCCUPIED, {
            **base_view,
            "status": OCCUPANCY_OCCUPIED,
            "reason": "non-ego actor footprint overlaps the target bay",
            "matched_actor_ids": matched,
            "aabb_only_overlap_actor_ids": aabb_only,
            "actor_checks": checks,
            "min_clearance_m": (
                None if min_clearance is None else round(min_clearance, 6)
            ),
            "evidence_ids": evidence_ids,
            "reasons": reasons,
            "target_bay_polygon_source": polygon_source,
            "target_bay_polygon": [
                [round(x, 6), round(y, 6)] for x, y in polygon
            ],
        }
    return None, {
        **base_view,
        "status": "CLEAR",
        "reason": "no non-ego actor footprint overlaps the target bay",
        "matched_actor_ids": [],
        "aabb_only_overlap_actor_ids": aabb_only,
        "actor_checks": checks,
        "min_clearance_m": (
            None if min_clearance is None else round(min_clearance, 6)
        ),
        "evidence_ids": evidence_ids,
        "reasons": [],
        "target_bay_polygon_source": polygon_source,
        "target_bay_polygon": [
            [round(x, 6), round(y, 6)] for x, y in polygon
        ],
    }


def _occupancy_for_candidate(
    candidate: CandidateConstraint,
    runtime: Optional[RuntimeSceneState],
    *,
    identity_status: str,
    bay_id: Optional[str],
    slot_node_id: Optional[str],
    occupancy_evidence: Sequence[TargetOccupancyEvidence],
    identity_observations: Sequence[TargetIdentityObservation],
    current_frame: Optional[int],
    min_views: int,
    dynamic_obstacle_constraint: Any = None,
) -> tuple[str, dict]:
    association = _runtime_association(runtime, candidate.constraint_candidate_key)
    envelope_status = (
        None if association is None else association.parking_envelope_status
    )
    if envelope_status is not None:
        runtime_status = slot_status_to_runtime_status(envelope_status)
        if (
            runtime_status == STATE_CLEAR_AT_TESTED_QUERY
            and not association.parking_envelope_trusted_clear
        ):
            runtime_status = STATE_UNKNOWN
    else:
        runtime_status = (
            STATE_UNKNOWN if association is None else association.occupancy_status
        )
    runtime_conflict = bool(
        association is not None
        and "CONFLICT_CELL_INTERSECTED" in association.association_issues
    )
    runtime_view = {
        "status": runtime_status,
        "status_basis": (
            "CANDIDATE_POSE"
            if envelope_status is None
            else "PARKING_ENVELOPE"
        ),
        "association_status": (
            None if association is None else association.association_status
        ),
        "tested_query_status": (
            None if association is None else association.tested_query_status
        ),
        "candidate_pose_status": (
            None if association is None else association.occupancy_status
        ),
        "coverage_status": (
            None if association is None else association.coverage_status
        ),
        "trusted_clear": (
            None if association is None else association.trusted_clear
        ),
        "parking_envelope": (
            None
            if envelope_status is None
            else {
                "status": envelope_status,
                "pose": list(association.parking_envelope_pose or ()),
                "source": association.parking_envelope_source,
                "intersected_cell_count": (
                    association.parking_envelope_intersected_cell_count
                ),
                "known_cell_ids": list(
                    association.parking_envelope_known_cell_ids
                ),
                "unknown_cell_ids": list(
                    association.parking_envelope_unknown_cell_ids
                ),
                "outside_coverage": (
                    association.parking_envelope_outside_coverage
                ),
                "trusted_clear": association.parking_envelope_trusted_clear,
            }
        ),
        "candidate_region": (
            None
            if association is None
            else {
                "status": association.occupancy_status,
                "known_cell_ids": list(association.known_cell_ids),
                "known_cells_outside_envelope": list(
                    association.outside_envelope_known_cell_ids
                ),
            }
        ),
        "entry_clearance_status": (
            None if association is None else association.entry_clearance_status
        ),
        "entry_clearance": (
            None
            if association is None or association.entry_clearance is None
            else association.entry_clearance.to_summary()
        ),
        "issues": (
            [] if association is None else list(association.association_issues)
        ),
        "runtime_scene_id": (
            None if runtime is None else runtime.runtime_scene_id
        ),
    }

    visual_status: Optional[str] = None
    visual_view = None
    if identity_status != IDENTITY_CONFIRMED_PRODUCTION:
        visual_view = {
            "status": "IGNORED",
            "reason": "production identity is not confirmed",
        }
    elif not occupancy_evidence:
        visual_view = {"status": "UNAVAILABLE", "reason": "no visual evidence"}
    else:
        target_evidence = [
            item
            for item in occupancy_evidence
            if item.parking_bay_id == bay_id
            and item.slot_node_id == slot_node_id
        ]
        if not target_evidence:
            visual_view = {
                "status": "UNAVAILABLE",
                "reason": "no visual evidence for this production target",
            }
        else:
            assessment = assess_target_occupancy(
                target_evidence,
                target_bay_id=bay_id,
                target_slot_node_id=slot_node_id,
                identity_observations=identity_observations,
                current_frame=current_frame,
                min_views=min_views,
            )
            visual_status = _visual_status(assessment)
            visual_view = {
                "status": visual_status,
                "assessment": assessment.to_summary(),
            }

    dynamic_status, dynamic_view = _dynamic_target_view(
        dynamic_obstacle_constraint,
        identity_status=identity_status,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        candidate_polygon=candidate.polygon_xy_m,
    )
    status = _merge_occupancy(
        runtime_status, runtime_conflict, visual_status, dynamic_status
    )
    return status, {
        "runtime": runtime_view,
        "visual": visual_view,
        "dynamic": dynamic_view,
        "merge_rule": (
            "CONFLICT > dynamic OCCUPIED > OCCUPIED > visual VACANT > "
            "CLEAR_AT_TESTED_QUERY > OUTSIDE > UNKNOWN; dynamic UNKNOWN "
            "blocks VACANT; CLEAR is never promoted to VACANT"
        ),
    }


# --------------------------------------------------------------------------- #
# Candidate evaluation
# --------------------------------------------------------------------------- #


def _task_candidate(
    task: AutonomousParkingTask, key: str
) -> Optional[CandidateTaskGrounding]:
    try:
        return task.candidate_by_key(key)
    except KeyError:
        return None


def _semantic_intent(
    task: AutonomousParkingTask,
    task_candidate: Optional[CandidateTaskGrounding],
    *,
    identity_status: str,
    bay_id: Optional[str],
) -> tuple[Optional[bool], tuple[str, ...]]:
    reasons: list[str] = []
    values: list[bool] = []
    unknowns: list[str] = []
    if task_candidate is None:
        return None, ("candidate absent from the structured task grounding",)
    filters = task.filters
    active_checks = (
        ("floor", filters.floor_requirement is not None, task_candidate.floor_match),
        (
            "side",
            filters.side_requirement in (SIDE_LEFT, SIDE_RIGHT, SIDE_AHEAD),
            task_candidate.side_match,
        ),
        (
            "entry_side",
            filters.preferred_entry_side not in ("", "UNKNOWN"),
            task_candidate.entry_side_match,
        ),
    )
    for name, active, value in active_checks:
        if not active:
            continue
        if value is False:
            values.append(False)
            reasons.append(f"{name}_mismatch")
        elif value is None:
            unknowns.append(name)
    if task.filters.target_selection == TARGET_SELECTION_EXPLICIT_BAY:
        expected = task.filters.target_bay_id
        if identity_status != IDENTITY_CONFIRMED_PRODUCTION:
            unknowns.append("production_identity")
            reasons.append("explicit_target_identity_unconfirmed")
        elif bay_id != expected:
            values.append(False)
            reasons.append(f"identity_not_requested_target:{bay_id}!={expected}")
        else:
            reasons.append("identity_matches_requested_target")
    if False in values:
        return False, tuple(reasons)
    if unknowns:
        return None, tuple(reasons + [f"unknown:{item}" for item in unknowns])
    return True, tuple(reasons)


def _constraint_qualification(
    candidate: CandidateConstraint,
    task_candidate: Optional[CandidateTaskGrounding],
) -> tuple[str, tuple[str, ...]]:
    if task_candidate is None:
        return CONSTRAINT_UNKNOWN, ("candidate absent from the structured task",)
    reasons: list[str] = []
    if task_candidate.candidate_status in (CANDIDATE_REJECTED, CANDIDATE_UNKNOWN):
        return CONSTRAINT_NOT_QUALIFIED, (
            f"candidate_status:{task_candidate.candidate_status}",
        )
    if task_candidate.vehicle_size_match is False:
        return CONSTRAINT_NOT_QUALIFIED, ("vehicle_does_not_fit_candidate",)
    if task_candidate.eligibility in (
        EXCLUDED_CANDIDATE_STATUS,
        EXCLUDED_VEHICLE_TOO_LARGE,
        EXCLUDED_FLOOR_MISMATCH,
    ):
        return CONSTRAINT_NOT_QUALIFIED, (f"task_eligibility:{task_candidate.eligibility}",)
    if task_candidate.candidate_status == CANDIDATE_PARTIAL:
        return CONSTRAINT_UNKNOWN, ("candidate_geometry_status:PARTIAL",)
    if task_candidate.eligibility == ELIGIBLE_FOR_VERIFICATION:
        reasons.append("task_candidate_eligible")
    return CONSTRAINT_QUALIFIED, tuple(reasons)


def _distance_to_candidate(
    candidate: CandidateConstraint, runtime: Optional[RuntimeSceneState]
) -> Optional[float]:
    if runtime is None or not runtime.ego.available:
        return None
    if runtime.ego.location_xyz_m is None:
        return None
    x, y, _z = candidate.center_world_m
    return math.hypot(
        x - runtime.ego.location_xyz_m[0],
        y - runtime.ego.location_xyz_m[1],
    )


def _task_usable(task: AutonomousParkingTask) -> tuple[bool, tuple[str, ...]]:
    reasons: list[str] = []
    if task.understanding_status != UNDERSTANDING_COMPLETE:
        reasons.append(f"task_understanding:{task.understanding_status}")
    if task.grounding_status in _TASK_BLOCKING_STATUSES:
        reasons.append(f"task_grounding_blocked:{task.grounding_status}")
    elif task.grounding_status not in _TASK_GROUNDABLE_STATUSES:
        reasons.append(f"task_grounding_not_groundable:{task.grounding_status}")
    return not reasons, tuple(reasons)


def _planning_blocks(
    *,
    selected: GroundedTargetCandidate,
    runtime: Optional[RuntimeSceneState],
) -> tuple[str, ...]:
    blocks: list[str] = []
    if runtime is None:
        blocks.extend(("RUNTIME_STATE_UNAVAILABLE", "EGO_UNAVAILABLE"))
    else:
        if not runtime.ego.available:
            blocks.append("EGO_UNAVAILABLE")
        if not runtime.is_valid_runtime_state:
            blocks.append("RUNTIME_STATE_INVALID")
    if selected.occupancy_status != OCCUPANCY_VACANT:
        blocks.append(f"OCCUPANCY_NOT_VACANT:{selected.occupancy_status}")
    if (
        selected.entry_clearance_status is not None
        and selected.entry_clearance_status != ENTRY_CLEARANCE_CLEAR
    ):
        blocks.append(
            f"ENTRY_CLEARANCE_NOT_CLEAR:{selected.entry_clearance_status}"
        )
    if selected.production_identity_status != IDENTITY_CONFIRMED_PRODUCTION:
        blocks.append("PRODUCTION_IDENTITY_NOT_CONFIRMED")
    if not selected.target_qualified:
        blocks.append("TARGET_NOT_QUALIFIED")
    return tuple(dict.fromkeys(blocks))


def ground_targets(
    task: AutonomousParkingTask,
    constraints: SceneConstraintSet,
    runtime_state: Optional[RuntimeSceneState] = None,
    *,
    identity_mappings: Sequence[ProductionIdentityMapping] = (),
    occupancy_evidence: Sequence[TargetOccupancyEvidence] = (),
    identity_observations: Sequence[TargetIdentityObservation] = (),
    current_frame: Optional[int] = None,
    min_views: int = 2,
    dynamic_obstacle_constraint: Any = None,
    task_path: Optional[str] = None,
    constraints_path: Optional[str] = None,
    runtime_path: Optional[str] = None,
) -> AutomaticTargetGrounding:
    """Evaluate every candidate and ground at most one production target."""

    if not isinstance(task, AutonomousParkingTask):
        raise TypeError("task must be an AutonomousParkingTask")
    if not isinstance(constraints, SceneConstraintSet):
        raise TypeError("constraints must be a SceneConstraintSet")
    if runtime_state is not None and not isinstance(
        runtime_state, RuntimeSceneState
    ):
        raise TypeError("runtime_state must be a RuntimeSceneState or None")
    if dynamic_obstacle_constraint is not None:
        from vln.carla.dynamic_obstacle_constraint import (
            DynamicObstacleConstraint,
        )

        if not isinstance(dynamic_obstacle_constraint, DynamicObstacleConstraint):
            raise TypeError(
                "dynamic_obstacle_constraint must be a "
                "DynamicObstacleConstraint or None"
            )
    if type(min_views) is not int or min_views < 2:
        raise ValueError("min_views must be an int >= 2")
    if current_frame is not None and (
        type(current_frame) is not int or current_frame < 0
    ):
        raise ValueError("current_frame must be a non-negative int")
    if task.scene_reference.get("scene_id") not in (None, constraints.scene_id):
        raise ValueError(
            "task scene reference does not match the supplied SceneConstraintSet"
        )

    usable, task_reasons = _task_usable(task)
    identity_index, identity_summary = _identity_index(
        constraints, identity_mappings
    )
    if not constraints.candidates:
        return AutomaticTargetGrounding(
            schema_version=TARGET_GROUNDING_SCHEMA_VERSION,
            task_id=task.task_id,
            scene_id=constraints.scene_id,
            runtime_scene_id=(
                None if runtime_state is None else runtime_state.runtime_scene_id
            ),
            candidates=(),
            grounding_status=GROUNDING_NO_CANDIDATES,
            selected_candidate_key=None,
            selected_bay_id=None,
            selected_slot_node_id=None,
            planner_target=None,
            planning_readiness=PLANNING_NOT_READY,
            blocking_reasons=("NO_SCENE_CANDIDATES",),
            identity_summary=identity_summary,
            occupancy_counts={},
            provenance=_provenance(
                task,
                runtime_state,
                identity_mappings,
                occupancy_evidence,
                task_path,
                constraints_path,
                runtime_path,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            ),
            limitations=_limitations(),
            created_at_utc=_utc_now(),
        )

    records: list[GroundedTargetCandidate] = []
    for candidate in constraints.candidates:
        task_candidate = _task_candidate(
            task, candidate.constraint_candidate_key
        )
        identity_status, bay_id, slot_node_id, identity_evidence = (
            _identity_for_candidate(candidate.constraint_candidate_key, identity_index)
        )
        semantic, semantic_reasons = _semantic_intent(
            task,
            task_candidate,
            identity_status=identity_status,
            bay_id=bay_id,
        )
        qualification, constraint_reasons = _constraint_qualification(
            candidate, task_candidate
        )
        occupancy_status, occupancy_view = _occupancy_for_candidate(
            candidate,
            runtime_state,
            identity_status=identity_status,
            bay_id=bay_id,
            slot_node_id=slot_node_id,
            occupancy_evidence=occupancy_evidence,
            identity_observations=identity_observations,
            current_frame=current_frame,
            min_views=min_views,
            dynamic_obstacle_constraint=dynamic_obstacle_constraint,
        )
        association = _runtime_association(
            runtime_state, candidate.constraint_candidate_key
        )
        entry_clearance_status = (
            None
            if association is None or association.entry_clearance is None
            else association.entry_clearance.status
        )
        blocks: list[str] = []
        if not usable:
            blocks.extend(task_reasons)
        if identity_status != IDENTITY_CONFIRMED_PRODUCTION:
            blocks.append(f"PRODUCTION_IDENTITY_{identity_status}")
        if semantic is not True:
            blocks.append(
                "SEMANTIC_INTENT_UNKNOWN"
                if semantic is None
                else "SEMANTIC_INTENT_MISMATCH"
            )
        if qualification != CONSTRAINT_QUALIFIED:
            blocks.append(f"CONSTRAINT_{qualification}")
        if occupancy_status != OCCUPANCY_VACANT:
            blocks.append(f"OCCUPANCY_{occupancy_status}")
        dynamic_view = occupancy_view.get("dynamic") or {}
        if dynamic_view.get("status") == OCCUPANCY_OCCUPIED:
            matched = ",".join(
                str(item)
                for item in dynamic_view.get("matched_actor_ids") or ()
            )
            blocks.append(
                "DYNAMIC_ACTOR_OCCUPIES_TARGET"
                + (f":{matched}" if matched else "")
            )
        elif dynamic_view.get("status") == OCCUPANCY_UNKNOWN:
            blocks.append("DYNAMIC_TARGET_OCCUPANCY_UNKNOWN")
        target_qualified = not blocks
        records.append(
            GroundedTargetCandidate(
                constraint_candidate_key=candidate.constraint_candidate_key,
                original_candidate_id=candidate.original_candidate_id,
                level_id=candidate.level_id,
                candidate_status=candidate.candidate_status,
                production_bay_id=bay_id,
                slot_node_id=slot_node_id,
                production_identity_status=identity_status,
                identity_evidence=identity_evidence,
                semantic_intent_match=semantic,
                semantic_reasons=semantic_reasons,
                constraint_qualification=qualification,
                constraint_reasons=constraint_reasons,
                occupancy_status=occupancy_status,
                occupancy_evidence=occupancy_view,
                target_qualified=target_qualified,
                planning_readiness=PLANNING_NOT_READY,
                blocking_reasons=tuple(dict.fromkeys(blocks)),
                distance_m=_distance_to_candidate(candidate, runtime_state),
                selection_rank=None,
                task_eligibility=(
                    None if task_candidate is None else task_candidate.eligibility
                ),
                source_references={
                    "task_id": task.task_id,
                    "constraint_candidate_key": candidate.constraint_candidate_key,
                    "original_candidate_id": candidate.original_candidate_id,
                    "runtime_scene_id": (
                        None
                        if runtime_state is None
                        else runtime_state.runtime_scene_id
                    ),
                },
                entry_clearance_status=entry_clearance_status,
            )
        )

    qualified = [item for item in records if item.target_qualified]
    selected: Optional[GroundedTargetCandidate] = None
    grounding_status = GROUNDING_NOT_GROUNDED
    blocking: list[str] = []
    if not usable:
        grounding_status = GROUNDING_NOT_GROUNDED
        blocking.extend(task_reasons)
        blocking.append("TASK_NOT_GROUNDABLE")
    elif not qualified:
        blocking.extend(_dominant_blocks(records))
    elif len(qualified) == 1:
        grounding_status = GROUNDING_GROUNDED
        selected = qualified[0]
    elif task.filters.target_selection == TARGET_SELECTION_NEAREST_AVAILABLE:
        with_distance = [
            item for item in qualified if item.distance_m is not None
        ]
        if len(with_distance) != len(qualified):
            grounding_status = GROUNDING_AMBIGUOUS
            blocking.append("NEAREST_SELECTION_DISTANCE_UNAVAILABLE")
        else:
            ordered = sorted(qualified, key=lambda item: item.distance_m)
            nearest = ordered[0].distance_m
            ties = [
                item
                for item in ordered
                if abs(item.distance_m - nearest) <= 1e-6
            ]
            if len(ties) == 1:
                grounding_status = GROUNDING_GROUNDED
                selected = ties[0]
            else:
                grounding_status = GROUNDING_AMBIGUOUS
                blocking.append("NEAREST_SELECTION_TIE")
    else:
        grounding_status = GROUNDING_AMBIGUOUS
        blocking.append(
            f"MULTIPLE_QUALIFIED_CANDIDATES:{len(qualified)}"
        )

    if (
        task.filters.target_selection == TARGET_SELECTION_EXPLICIT_BAY
        and task.filters.target_bay_id
    ):
        requested_matches = [
            item
            for item in records
            if item.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION
            and item.production_bay_id == task.filters.target_bay_id
        ]
        if not requested_matches:
            blocking.append(
                "REQUESTED_TARGET_IDENTITY_NOT_FOUND:"
                f"{task.filters.target_bay_id}"
            )

    ranks: dict[str, int] = {}
    if (
        task.filters.target_selection == TARGET_SELECTION_NEAREST_AVAILABLE
        and qualified
        and all(item.distance_m is not None for item in qualified)
    ):
        ordered = sorted(qualified, key=lambda item: (item.distance_m, item.constraint_candidate_key))
        for index, item in enumerate(ordered, start=1):
            ranks[item.constraint_candidate_key] = index

    final_records = []
    for item in records:
        rank = ranks.get(item.constraint_candidate_key)
        if selected is not None and item.constraint_candidate_key == (
            selected.constraint_candidate_key
        ):
            blocks = _planning_blocks(selected=item, runtime=runtime_state)
            readiness = PLANNING_NOT_READY if blocks else PLANNING_READY
        else:
            blocks = item.blocking_reasons
            if item.target_qualified:
                blocks = tuple(
                    dict.fromkeys(
                        blocks
                        + (
                            "NOT_SELECTED_AMBIGUOUS"
                            if grounding_status == GROUNDING_AMBIGUOUS
                            else "NOT_SELECTED",
                        )
                    )
                )
            readiness = PLANNING_NOT_READY
        final_records.append(
            replace(
                item,
                planning_readiness=readiness,
                blocking_reasons=tuple(dict.fromkeys(blocks)),
                selection_rank=rank,
            )
        )

    selected_final = None
    if selected is not None:
        selected_final = next(
            item
            for item in final_records
            if item.constraint_candidate_key == selected.constraint_candidate_key
        )
        blocking = list(selected_final.blocking_reasons)

    overall_planning = (
        PLANNING_READY
        if selected_final is not None
        and selected_final.planning_readiness == PLANNING_READY
        else PLANNING_NOT_READY
    )
    if not blocking and overall_planning == PLANNING_NOT_READY:
        blocking.append("TARGET_NOT_GROUNDED")

    occupancy_counts = {status: 0 for status in _OCCUPANCY_STATUSES}
    for item in final_records:
        occupancy_counts[item.occupancy_status] += 1
    occupancy_counts = {
        status: count for status, count in occupancy_counts.items() if count
    }

    planner_target = None
    if selected_final is not None:
        planner_target = {
            "bay_id": selected_final.production_bay_id,
            "slot_node_id": selected_final.slot_node_id,
            "source_constraint_candidate_key": (
                selected_final.constraint_candidate_key
            ),
            "source_original_candidate_id": (
                selected_final.original_candidate_id
            ),
            "task_id": task.task_id,
            "identity_source": selected_final.identity_evidence.get("source"),
            "identity_evidence_ref": selected_final.identity_evidence.get(
                "evidence_ref"
            ),
            "occupancy_status": selected_final.occupancy_status,
            "planning_readiness": selected_final.planning_readiness,
            "grounding_schema": TARGET_GROUNDING_SCHEMA_VERSION,
            "note": "target constraint for AB-03-02-05; not an execution permit",
        }

    return AutomaticTargetGrounding(
        schema_version=TARGET_GROUNDING_SCHEMA_VERSION,
        task_id=task.task_id,
        scene_id=constraints.scene_id,
        runtime_scene_id=(
            None if runtime_state is None else runtime_state.runtime_scene_id
        ),
        candidates=tuple(final_records),
        grounding_status=grounding_status,
        selected_candidate_key=(
            None if selected_final is None else selected_final.constraint_candidate_key
        ),
        selected_bay_id=(
            None if selected_final is None else selected_final.production_bay_id
        ),
        selected_slot_node_id=(
            None if selected_final is None else selected_final.slot_node_id
        ),
        planner_target=planner_target,
        planning_readiness=overall_planning,
        blocking_reasons=tuple(dict.fromkeys(blocking)),
        identity_summary=identity_summary,
        occupancy_counts=occupancy_counts,
        provenance=_provenance(
            task,
            runtime_state,
            identity_mappings,
            occupancy_evidence,
            task_path,
            constraints_path,
            runtime_path,
            dynamic_obstacle_constraint=dynamic_obstacle_constraint,
        ),
        limitations=_limitations(),
        created_at_utc=_utc_now(),
    )


def _dominant_blocks(
    records: Sequence[GroundedTargetCandidate],
) -> tuple[str, ...]:
    reasons: list[str] = []
    statuses = {item.production_identity_status for item in records}
    if IDENTITY_CONFLICT in statuses:
        reasons.append("PRODUCTION_IDENTITY_CONFLICT")
    elif statuses == {IDENTITY_NOT_MAPPED}:
        reasons.append("PRODUCTION_IDENTITY_NOT_MAPPED")
    if any(item.occupancy_status == OCCUPANCY_CONFLICT for item in records):
        reasons.append("OCCUPANCY_CONFLICT")
    elif any(item.occupancy_status == OCCUPANCY_OCCUPIED for item in records):
        reasons.append("OCCUPANCY_OCCUPIED_FOR_SOME_OR_ALL")
    if all(item.occupancy_status != OCCUPANCY_VACANT for item in records):
        reasons.append("NO_TARGET_WITH_VACANT_EVIDENCE")
    if not reasons:
        reasons.append("NO_QUALIFIED_TARGET")
    return tuple(dict.fromkeys(reasons))


def _provenance(
    task: AutonomousParkingTask,
    runtime: Optional[RuntimeSceneState],
    mappings: Sequence[ProductionIdentityMapping],
    evidence: Sequence[TargetOccupancyEvidence],
    task_path: Optional[str],
    constraints_path: Optional[str],
    runtime_path: Optional[str],
    *,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    return {
        "grounder": "vln.carla.automatic_target_grounding.ground_targets",
        "grounder_version": TARGET_GROUNDING_SCHEMA_VERSION,
        "task_id": task.task_id,
        "task_status": task.grounding_status,
        "runtime_status": (
            "UNAVAILABLE" if runtime is None else runtime.association_status
        ),
        "runtime_valid": (
            False if runtime is None else runtime.is_valid_runtime_state
        ),
        "ego_available": False if runtime is None else runtime.ego.available,
        "identity_mapping_count": len(mappings),
        "identity_mapping_digest": _digest(
            [item.to_metadata() for item in mappings]
        ),
        "visual_evidence_count": len(evidence),
        "dynamic_obstacle_evidence": _dynamic_evidence_summary(
            dynamic_obstacle_constraint
        ),
        "read_only": True,
        "identity_inferred_from_geometry": False,
        "occupancy_inferred_by_model": False,
        "planner_invoked": False,
        "kernel_invoked": False,
        "vehicle_motion": False,
        "source_paths": {
            "task": task_path,
            "constraints": constraints_path,
            "runtime_state": runtime_path,
        },
    }


def _limitations() -> tuple[str, ...]:
    return (
        "target grounding only; no AgentIntent, execution authorization or "
        "parking completion is produced",
        "a geometry candidate key is never a production bay identity",
        "identity requires an explicit registered mapping; geometry proximity "
        "is never used",
        "CLEAR_AT_TESTED_QUERY is not VACANT",
        "UNKNOWN, OCCUPIED and CONFLICT evidence is preserved",
        "without a live ego or valid runtime the candidate set may be grounded "
        "but planning readiness stays NOT_READY",
    )


def _utc_now() -> str:
    from datetime import datetime, timezone

    return datetime.now(timezone.utc).isoformat()