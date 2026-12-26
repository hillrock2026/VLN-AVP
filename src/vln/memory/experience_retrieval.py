"""Retrieve and rank verified parking experiences for a current scene.

The persistent index is only used to discover candidate experience
identities. Every candidate is then recovered and read through
``AgentKernelMemoryClient.retrieve_experience`` (MemoryService
RestoreEntry + Retrieve) before it can be matched or injected.

Matching is deterministic and explainable. Unknown is never treated
as a match: a missing field produces no positive evidence and is
reported in ``unknown_fields``. Only ``exact`` and ``strong`` matches
are eligible for decision-context injection.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

from vln.observability.trace import span

from .agent_kernel_memory import (
    AgentKernelMemoryClient,
    ExperienceMemoryIds,
    MemoryHostError,
    MemoryHostUnavailable,
    MemoryObjectNotFound,
)
from .parking_experience import (
    ExperienceStatus,
    ParkingExperience,
    SceneContext,
    ValidityStatus,
    VerificationStatus,
    scene_context_from_result,
)

__all__ = [
    "MATCH_EXACT",
    "MATCH_STRONG",
    "MATCH_PARTIAL",
    "MATCH_INCOMPATIBLE",
    "MATCH_LEVEL_RANK",
    "DEFAULT_RETRIEVAL_LIMIT",
    "DEFAULT_INJECTION_LIMIT",
    "ParkingSceneQuery",
    "SceneMatch",
    "ParkingExperienceMatch",
    "ExperienceRetrieval",
    "match_parking_scene",
    "rank_experience_matches",
    "retrieve_parking_experiences",
]

MATCH_EXACT = "exact"
MATCH_STRONG = "strong"
MATCH_PARTIAL = "partial"
MATCH_INCOMPATIBLE = "incompatible"
MATCH_LEVEL_RANK = {
    MATCH_EXACT: 0,
    MATCH_STRONG: 1,
    MATCH_PARTIAL: 2,
    MATCH_INCOMPATIBLE: 3,
}
DEFAULT_RETRIEVAL_LIMIT = 3
DEFAULT_INJECTION_LIMIT = 3
_MAX_RETRIEVAL_LIMIT = 10
_MAX_SUMMARY_CHARS = 320

# field weights; map/target dominate, other fields only refine the level.
_WEIGHTS = {
    "map_name": 40.0,
    "target_type": 30.0,
    "parking_type": 10.0,
    "obstacle_condition.parked_obstacle_present": 5.0,
    "obstacle_condition.static_obstacle_present": 5.0,
    "obstacle_condition.recovery_used": 5.0,
    "obstacle_condition.collision_event_count": 5.0,
    "obstacle_condition.collision_evidence_gap": 5.0,
    "environment_features.bay_id": 3.0,
    "environment_features.slot_node_id": 3.0,
    "environment_features.approach_node_id": 3.0,
}

_CRITICAL_FIELDS = frozenset(
    {
        "map_name",
        "target_type",
        "parking_type",
        "obstacle_condition.parked_obstacle_present",
        "obstacle_condition.static_obstacle_present",
        "obstacle_condition.recovery_used",
        "obstacle_condition.collision_event_count",
        "obstacle_condition.collision_evidence_gap",
    }
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _nonblank(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ""


def _optional_str(value: object) -> Optional[str]:
    return value if _nonblank(value) else None


def _optional_mapping(value: object, name: str) -> dict[str, Any]:
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise ValueError(f"{name} must be an object")
    return dict(value)


def _short(value: object, limit: int = _MAX_SUMMARY_CHARS) -> str:
    text = "" if value is None else str(value)
    text = text.replace("\n", " ").replace("\r", " ").strip()
    if len(text) <= limit:
        return text
    return text[: max(0, limit - 1)] + "…"


@dataclass(frozen=True)
class ParkingSceneQuery:
    """Reliable current-scene attributes used for matching.

    ``None`` means unknown. It never means "no obstacle", "no parking
    type", or a wildcard.
    """

    map_name: Optional[str]
    target_type: Optional[str]
    parking_type: Optional[str]
    obstacle_condition: Mapping[str, Any]
    environment_features: Mapping[str, Any]

    def __post_init__(self) -> None:
        for name in ("map_name", "target_type", "parking_type"):
            value = getattr(self, name)
            if value is not None and not _nonblank(value):
                raise ValueError(f"{name} must be None or a non-blank string")
        object.__setattr__(
            self,
            "obstacle_condition",
            _optional_mapping(self.obstacle_condition, "obstacle_condition"),
        )
        object.__setattr__(
            self,
            "environment_features",
            _optional_mapping(
                self.environment_features, "environment_features"
            ),
        )

    @classmethod
    def from_scene_context(cls, scene: SceneContext) -> "ParkingSceneQuery":
        if not isinstance(scene, SceneContext):
            raise TypeError("scene must be a SceneContext")
        return cls(
            map_name=scene.map_name,
            target_type=scene.target_type,
            parking_type=scene.parking_type,
            obstacle_condition=dict(scene.obstacle_condition),
            environment_features=dict(scene.environment_features),
        )

    @classmethod
    def from_parking_result(
        cls,
        result: Mapping[str, Any],
        *,
        final: Optional[Mapping[str, Any]] = None,
    ) -> "ParkingSceneQuery":
        """Build the query from the same real scene facts used by the
        experience builder; no second scene schema is introduced."""

        return cls.from_scene_context(scene_context_from_result(result, final))

    def to_dict(self) -> dict[str, Any]:
        return {
            "map_name": self.map_name,
            "target_type": self.target_type,
            "parking_type": self.parking_type,
            "obstacle_condition": dict(self.obstacle_condition),
            "environment_features": dict(self.environment_features),
        }


@dataclass(frozen=True)
class SceneMatch:
    level: str
    score: float
    matched_fields: tuple[str, ...]
    unknown_fields: tuple[str, ...]
    conflicting_fields: tuple[str, ...]
    reason: str

    @property
    def decision_eligible(self) -> bool:
        return self.level in (MATCH_EXACT, MATCH_STRONG)

    def to_dict(self) -> dict[str, Any]:
        return {
            "match_level": self.level,
            "match_score": self.score,
            "matched_fields": list(self.matched_fields),
            "unknown_fields": list(self.unknown_fields),
            "conflicting_fields": list(self.conflicting_fields),
            "reason": self.reason,
        }


@dataclass(frozen=True)
class ParkingExperienceMatch:
    experience: ParkingExperience
    match: SceneMatch

    @property
    def decision_eligible(self) -> bool:
        return self.match.decision_eligible

    def to_dict(self) -> dict[str, Any]:
        return {
            "experience_id": self.experience.experience_id,
            "source_session_id": self.experience.source_session_id,
            "experience_status": self.experience.experience_status,
            "verification_status": (
                self.experience.verification.verification_status
            ),
            "validity_status": self.experience.validity_status,
            "map_name": self.experience.scene.map_name,
            "target_type": self.experience.scene.target_type,
            "parking_type": self.experience.scene.parking_type,
            "obstacle_condition": dict(
                self.experience.scene.obstacle_condition
            ),
            **self.match.to_dict(),
            "strategy_summary": self.experience.execution.strategy_summary,
            "execution_result": dict(
                self.experience.execution.execution_result
            ),
            "verification": self.verification_source(),
            "source_evidence_refs": [
                dict(ref) for ref in self.experience.source_evidence_refs
            ],
        }

    def execution_summary(self) -> str:
        execution = self.experience.execution
        result = execution.execution_result
        kinematics = result.get("kinematics")
        kinematics = kinematics if isinstance(kinematics, Mapping) else {}
        recovery = result.get("recovery")
        recovery = recovery if isinstance(recovery, Mapping) else {}
        distance = kinematics.get("distance_to_center_m")
        heading = kinematics.get("heading_error_deg")
        speed = kinematics.get("speed_mps")
        return _short(
            "task="
            f"{execution.task_outcome}; workflow={execution.workflow_outcome}; "
            f"distance_to_center={distance}; heading_error_deg={heading}; "
            f"speed_mps={speed}; collisions="
            f"{self.experience.verification.collision_count}; recovery="
            f"{recovery.get('outcome')}"
        )

    def verification_source(self) -> dict[str, Any]:
        verification = self.experience.verification
        verifier = verification.verifier_result
        verifier = verifier if isinstance(verifier, Mapping) else {}
        gate = verification.completion_gate_result
        gate = gate if isinstance(gate, Mapping) else {}
        return {
            "status": verification.verification_status,
            "verifier_hash": _optional_str(verifier.get("result_sha256")),
            "gate_decision_id": _optional_str(gate.get("decision_id")),
        }

    def to_context_summary(self) -> dict[str, Any]:
        return {
            "experience_id": self.experience.experience_id,
            "source_session_id": self.experience.source_session_id,
            "match_level": self.match.level,
            "matched_fields": list(self.match.matched_fields),
            "unknown_fields": list(self.match.unknown_fields),
            "conflicting_fields": list(self.match.conflicting_fields),
            "strategy_summary": _short(
                self.experience.execution.strategy_summary
            ),
            "execution_result": self.execution_summary(),
            "verification": self.verification_source(),
            "applicability": "historical_reference_only",
        }


def _known_str(section: Mapping[str, Any], key: str) -> Optional[str]:
    return _optional_str(section.get(key))


def _known_bool(section: Mapping[str, Any], key: str) -> Optional[bool]:
    value = section.get(key)
    return value if type(value) is bool else None


def _known_int(section: Mapping[str, Any], key: str) -> Optional[int]:
    value = section.get(key)
    return value if type(value) is int and value >= 0 else None


def _compare_field(
    field: str,
    query_value: object,
    scene_value: object,
    *,
    critical: bool,
    matched: list[str],
    unknown: list[str],
    conflicts: list[str],
) -> Optional[bool]:
    """Return True on a match, False on a conflict, None if unknown."""

    if query_value is None or scene_value is None:
        unknown.append(field)
        return None
    if query_value == scene_value:
        matched.append(field)
        return True
    conflicts.append(field)
    if critical:
        return False
    return None


def match_parking_scene(
    query: ParkingSceneQuery, scene: SceneContext | ParkingSceneQuery
) -> SceneMatch:
    """Deterministic, explainable match of a current scene to a stored one."""

    if not isinstance(query, ParkingSceneQuery):
        raise TypeError("query must be a ParkingSceneQuery")
    if isinstance(scene, SceneContext):
        stored = ParkingSceneQuery.from_scene_context(scene)
    elif isinstance(scene, ParkingSceneQuery):
        stored = scene
    else:
        raise TypeError("scene must be a SceneContext or ParkingSceneQuery")

    matched: list[str] = []
    unknown: list[str] = []
    conflicts: list[str] = []
    conflict_critical = False
    matched_points = 0.0

    def compare(
        field: str, qvalue: object, svalue: object, *, critical: bool
    ) -> None:
        nonlocal conflict_critical, matched_points
        result = _compare_field(
            field,
            qvalue,
            svalue,
            critical=critical,
            matched=matched,
            unknown=unknown,
            conflicts=conflicts,
        )
        if result is True:
            matched_points += _WEIGHTS.get(field, 0.0)
        elif result is False:
            conflict_critical = True

    compare("map_name", query.map_name, stored.map_name, critical=True)
    compare("target_type", query.target_type, stored.target_type, critical=True)
    compare("parking_type", query.parking_type, stored.parking_type, critical=True)

    q_obstacle = query.obstacle_condition
    s_obstacle = stored.obstacle_condition

    def obstacle_present(section: Mapping[str, Any]) -> Optional[bool]:
        actor = _known_int(section, "parked_obstacle_actor_id")
        role = _known_str(section, "parked_obstacle_role")
        if actor is None and role is None:
            return None
        return True

    def static_present(section: Mapping[str, Any]) -> Optional[bool]:
        count = _known_int(section, "static_obstacle_point_count")
        return None if count is None else count > 0

    def collision_present(section: Mapping[str, Any]) -> Optional[bool]:
        count = _known_int(section, "collision_event_count")
        return None if count is None else count > 0

    compare(
        "obstacle_condition.parked_obstacle_present",
        obstacle_present(q_obstacle),
        obstacle_present(s_obstacle),
        critical=True,
    )
    compare(
        "obstacle_condition.static_obstacle_present",
        static_present(q_obstacle),
        static_present(s_obstacle),
        critical=True,
    )
    compare(
        "obstacle_condition.recovery_used",
        _known_bool(q_obstacle, "recovery_used"),
        _known_bool(s_obstacle, "recovery_used"),
        critical=True,
    )
    compare(
        "obstacle_condition.collision_event_count",
        collision_present(q_obstacle),
        collision_present(s_obstacle),
        critical=True,
    )
    compare(
        "obstacle_condition.collision_evidence_gap",
        _known_bool(q_obstacle, "collision_evidence_gap"),
        _known_bool(s_obstacle, "collision_evidence_gap"),
        critical=True,
    )

    q_env = query.environment_features
    s_env = stored.environment_features
    for field in ("bay_id", "slot_node_id", "approach_node_id"):
        compare(
            f"environment_features.{field}",
            _known_str(q_env, field),
            _known_str(s_env, field),
            critical=False,
        )

    map_known = query.map_name is not None and stored.map_name is not None
    target_known = (
        query.target_type is not None and stored.target_type is not None
    )
    map_match = "map_name" in matched
    target_match = "target_type" in matched
    critical_unknown = any(field in _CRITICAL_FIELDS for field in unknown)
    obstacle_fields = {
        "obstacle_condition.parked_obstacle_present",
        "obstacle_condition.static_obstacle_present",
        "obstacle_condition.recovery_used",
        "obstacle_condition.collision_event_count",
        "obstacle_condition.collision_evidence_gap",
    }
    all_obstacle_unknown = all(field in unknown for field in obstacle_fields)
    additional_matches = [
        field
        for field in matched
        if field not in ("map_name", "target_type")
    ]
    noncritical_conflicts = [
        field for field in conflicts if field not in _CRITICAL_FIELDS
    ]

    if conflict_critical:
        level = MATCH_INCOMPATIBLE
    elif map_known and target_known and map_match and target_match:
        if all_obstacle_unknown:
            # Unknown obstacle conditions are not evidence of an empty scene.
            # Do not promote such a match into the decision Context.
            level = MATCH_PARTIAL
        elif additional_matches and not critical_unknown and not noncritical_conflicts:
            level = MATCH_EXACT
        else:
            level = MATCH_STRONG
    elif map_match or target_match:
        level = MATCH_PARTIAL
    else:
        level = MATCH_PARTIAL

    if level == MATCH_INCOMPATIBLE:
        score = 0.0
        reason = (
            "known critical scene attribute conflict: "
            + ", ".join(conflicts)
        )
    else:
        score = min(100.0, round(matched_points, 3))
        pieces = []
        if matched:
            pieces.append("matched=" + ",".join(matched))
        if unknown:
            pieces.append("unknown=" + ",".join(unknown))
        if conflicts:
            pieces.append("noncritical_conflict=" + ",".join(conflicts))
        if not matched:
            pieces.append("no reliable scene field matched")
        reason = "; ".join(pieces) if pieces else "no comparable scene field"
        if level == MATCH_EXACT:
            reason += "; all available critical scene fields match"
        elif level == MATCH_STRONG:
            reason += "; map and target match but some fields are unknown"
        else:
            reason += "; only a partial scene match is available"

    return SceneMatch(
        level=level,
        score=score,
        matched_fields=tuple(matched),
        unknown_fields=tuple(unknown),
        conflicting_fields=tuple(conflicts),
        reason=reason,
    )


@dataclass(frozen=True)
class ExperienceRetrieval:
    status: str
    scene_query: ParkingSceneQuery
    matches: tuple[ParkingExperienceMatch, ...]
    retrieved_at: str
    diagnostics: Mapping[str, Any]

    @property
    def decision_matches(self) -> tuple[ParkingExperienceMatch, ...]:
        limit = int(self.diagnostics.get("limit", DEFAULT_INJECTION_LIMIT))
        eligible = [
            match for match in self.matches if match.decision_eligible
        ]
        return tuple(eligible[:limit])

    def to_metadata(self) -> dict[str, Any]:
        return {
            "status": self.status,
            "source": "agent_kernel_memory",
            "scene_query": self.scene_query.to_dict(),
            "retrieved_at": self.retrieved_at,
            "matches": [match.to_dict() for match in self.matches],
            "decision_experience_ids": [
                match.experience.experience_id
                for match in self.decision_matches
            ],
            "diagnostics": dict(self.diagnostics),
        }


def _sort_key(match: ParkingExperienceMatch):
    return (
        MATCH_LEVEL_RANK.get(match.match.level, 99),
        -match.match.score,
        match.experience.experience_id,
    )


def rank_experience_matches(
    matches: list[ParkingExperienceMatch] | tuple[ParkingExperienceMatch, ...],
) -> tuple[ParkingExperienceMatch, ...]:
    """Stable, explainable ranking: level, score, then experience id.

    The experience's stored confidence is deliberately not part of this key.
    """

    return tuple(sorted(matches, key=_sort_key))


def retrieve_parking_experiences(
    scene: ParkingSceneQuery,
    *,
    client: Optional[AgentKernelMemoryClient] = None,
    limit: int = DEFAULT_RETRIEVAL_LIMIT,
) -> ExperienceRetrieval:
    """Retrieve, validate, match and rank historical parking experiences.

    Failures degrade to an empty result with a status and diagnostics;
    they never raise for an unavailable memory host/database.
    """

    if not isinstance(scene, ParkingSceneQuery):
        raise TypeError("scene must be a ParkingSceneQuery")
    if type(limit) is not int or not 1 <= limit <= _MAX_RETRIEVAL_LIMIT:
        raise ValueError(
            f"limit must be an int in [1, {_MAX_RETRIEVAL_LIMIT}]"
        )
    memory = client if client is not None else AgentKernelMemoryClient()
    diagnostics: dict[str, Any] = {
        "limit": limit,
        "database": str(memory.db_path),
        "examined_count": 0,
        "valid_count": 0,
        "excluded": [],
        "index_ignored": [],
        "index_skipped_count": 0,
        "index_pid": None,
        "retrieval_pids": [],
        "source": "agent_kernel_memory",
    }
    base = {
        "scene_query": scene,
        "retrieved_at": _utc_now(),
    }

    if not memory.available:
        diagnostics["reason"] = "memory host is unavailable"
        return ExperienceRetrieval(
            status="memory_unavailable",
            matches=(),
            diagnostics=diagnostics,
            **base,
        )
    if not memory.db_path.is_file():
        diagnostics["reason"] = "memory database does not exist"
        return ExperienceRetrieval(
            status="no_experience",
            matches=(),
            diagnostics=diagnostics,
            **base,
        )

    try:
        with span(
            "memory.index",
            metadata={"database": str(memory.db_path), "limit": limit},
        ) as index_span:
            index = memory.list_stored_experiences()
            index_span.set(
                descriptors=len(index.descriptors),
                skipped_count=index.skipped_count,
                ignored=len(index.ignored),
            )
    except (MemoryHostUnavailable, MemoryHostError) as exc:
        diagnostics["reason"] = f"memory index unavailable: {exc}"
        return ExperienceRetrieval(
            status="memory_unavailable",
            matches=(),
            diagnostics=diagnostics,
            **base,
        )

    diagnostics["index_ignored"] = [dict(item) for item in index.ignored]
    diagnostics["index_skipped_count"] = index.skipped_count
    diagnostics["index_pid"] = index.raw.get("pid")
    if not index.descriptors:
        diagnostics["reason"] = "no stored parking experiences"
        return ExperienceRetrieval(
            status="no_experience",
            matches=(),
            diagnostics=diagnostics,
            **base,
        )

    matches: list[ParkingExperienceMatch] = []
    excluded: list[dict[str, Any]] = []
    diagnostics["examined_count"] = len(index.descriptors)
    candidate_timings: list[float] = []
    with span(
        "memory.retrieve_and_filter",
        metadata={
            "database": str(memory.db_path),
            "candidate_count": len(index.descriptors),
        },
    ) as retrieve_span:
        for descriptor in index.descriptors:
            candidate_started = time.perf_counter()
            try:
                stored = memory.retrieve_experience(
                    ExperienceMemoryIds(
                        domain_id=descriptor.domain_id,
                        entry_id=descriptor.entry_id,
                        object_id=descriptor.object_id,
                    ),
                    expected_experience_id=descriptor.experience_id,
                )
            except MemoryObjectNotFound:
                excluded.append(
                    {
                        "experience_id": descriptor.experience_id,
                        "reason": "object_missing",
                    }
                )
                candidate_timings.append(
                    round(
                        (time.perf_counter() - candidate_started)
                        * 1000.0,
                        3,
                    )
                )
                continue
            except (MemoryHostError, MemoryHostUnavailable) as exc:
                excluded.append(
                    {
                        "experience_id": descriptor.experience_id,
                        "reason": f"retrieval_or_content_invalid: {exc}",
                    }
                )
                candidate_timings.append(
                    round(
                        (time.perf_counter() - candidate_started)
                        * 1000.0,
                        3,
                    )
                )
                continue
            candidate_timings.append(
                round(
                    (time.perf_counter() - candidate_started) * 1000.0,
                    3,
                )
            )

            experience = stored.experience
            diagnostics["retrieval_pids"].append(stored.pid)
            if experience.experience_status != ExperienceStatus.VERIFIED:
                excluded.append(
                    {
                        "experience_id": experience.experience_id,
                        "reason": f"experience_status={experience.experience_status}",
                    }
                )
                continue
            if (
                experience.verification.verification_status
                != VerificationStatus.VERIFIED
            ):
                excluded.append(
                    {
                        "experience_id": experience.experience_id,
                        "reason": "verification_status="
                        f"{experience.verification.verification_status}",
                    }
                )
                continue
            if experience.validity_status != ValidityStatus.VALID:
                excluded.append(
                    {
                        "experience_id": experience.experience_id,
                        "reason": f"validity_status={experience.validity_status}",
                    }
                )
                continue

            diagnostics["valid_count"] += 1
            match = match_parking_scene(scene, experience.scene)
            matches.append(
                ParkingExperienceMatch(experience=experience, match=match)
            )

        with span(
            "memory.rank",
            metadata={"match_count": len(matches)},
        ) as rank_span:
            matches = list(rank_experience_matches(matches))
            rank_span.set(
                eligible=sum(
                    1 for match in matches if match.decision_eligible
                )
            )
        retrieve_span.set(
            valid_count=diagnostics["valid_count"],
            excluded_count=len(excluded),
            per_candidate_ms=candidate_timings,
            match_count=len(matches),
        )
    diagnostics["excluded"] = excluded
    eligible = [match for match in matches if match.decision_eligible]
    status = "matched" if eligible else "no_match"
    if not eligible:
        diagnostics["reason"] = (
            "stored experiences exist but none is an exact or strong scene match"
        )
    return ExperienceRetrieval(
        status=status,
        matches=tuple(matches),
        diagnostics=diagnostics,
        **base,
    )
