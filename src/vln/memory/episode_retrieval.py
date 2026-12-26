"""CAP-SIM-LOOP-14-WP2-01: scene-based unified-episode retrieval.

Retrieval over the *real* R1 unified episodes (SUCCESS / FAILURE /
INCOMPLETE) for the current parking scene. This module adds the episode
view next to the existing :mod:`vln.memory.experience_retrieval` (which
matches legacy ``ParkingExperience`` objects); it deliberately reuses the
same honesty rules instead of inventing a second framework:

* every similarity dimension is evaluated independently and reports
  ``evaluated`` / ``unevaluated`` / ``unknown`` — a missing feature is
  never treated as a zero and UNKNOWN never masquerades as a match;
* if no dimension is evaluable the result is ``INSUFFICIENT_EVIDENCE``,
  not a similarity of zero;
* incompatible target constraints (different bay / slot / side) exclude
  the episode outright (``NOT_APPLICABLE``);
* historical outcome never certifies current feasibility — that judgment
  belongs to the current-scene hard-feasibility machinery, not here.

The similarity itself is simple and explainable: bay-polygon vertex
distance, obstacle point-set proximity, ego-to-target pose deltas and
task-constraint compatibility. No vector database, no learned model.

The data source is the R1 artifact directory (real rebuilt episodes);
an Agent-Kernel memory host source can be attached later through the
same loader interface without changing the matching logic.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from .unified_episode import (
    EpisodeOutcome,
    UnifiedEpisode,
    load_unified_episode,
)

__all__ = [
    "EPISODE_MATCH_COMPUTABLE",
    "EPISODE_MATCH_INSUFFICIENT",
    "EPISODE_MATCH_PARTIAL",
    "EPISODE_RELEVANT_FAILURE",
    "EPISODE_RELEVANT_INCOMPLETE",
    "EPISODE_RELEVANT_SUCCESS",
    "EPISODE_NOT_APPLICABLE",
    "EPISODE_INSUFFICIENT_EVIDENCE",
    "EpisodeMatch",
    "EpisodeRetrieval",
    "EpisodeSceneQuery",
    "load_episode_library",
    "match_episode_scene",
    "retrieve_episodes",
]

EPISODE_RELEVANT_SUCCESS = "RELEVANT_SUCCESS"
EPISODE_RELEVANT_FAILURE = "RELEVANT_FAILURE"
EPISODE_RELEVANT_INCOMPLETE = "RELEVANT_INCOMPLETE"
EPISODE_NOT_APPLICABLE = "NOT_APPLICABLE"
EPISODE_INSUFFICIENT_EVIDENCE = "INSUFFICIENT_EVIDENCE"

#: Match levels for the geometric/semantic comparison.
EPISODE_MATCH_COMPUTABLE = "COMPARABLE"
EPISODE_MATCH_PARTIAL = "PARTIAL"
EPISODE_MATCH_INSUFFICIENT = "INSUFFICIENT"

#: Saturation scales for the pose similarity dimension. These are
#: retrieval heuristics only — they never gate feasibility.
_EGO_DISTANCE_SCALE_M = 3.0
_EGO_HEADING_SCALE_DEG = 60.0
_POLYGON_SCALE_M = 2.0
_OBSTACLE_SCALE_M = 2.0


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _nonblank(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ""


def _points(value: Any) -> Optional[list[tuple[float, float]]]:
    if not isinstance(value, (list, tuple)) or not value:
        return None
    result: list[tuple[float, float]] = []
    for item in value:
        if (
            isinstance(item, (list, tuple))
            and len(item) >= 2
            and all(isinstance(coordinate, (int, float)) for coordinate in item[:2])
        ):
            result.append((float(item[0]), float(item[1])))
    return result or None


def _number(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _mapping(value: Any) -> dict[str, Any]:
    return dict(value) if isinstance(value, Mapping) else {}


def _saturating_score(value: float, scale: float) -> float:
    """1.0 at zero difference, 0.0 at ``scale`` and beyond."""

    if scale <= 0:
        return 0.0
    return max(0.0, 1.0 - abs(value) / scale)


def _polygon_vertex_distance(
    a: Sequence[tuple[float, float]], b: Sequence[tuple[float, float]]
) -> Optional[float]:
    """Mean of per-vertex nearest-neighbour distances (order-insensitive)."""

    if not a or not b:
        return None

    def mean_nn(source, target) -> float:
        total = 0.0
        for px, py in source:
            total += min(math.hypot(px - qx, py - qy) for qx, qy in target)
        return total / len(source)

    return 0.5 * (mean_nn(a, b) + mean_nn(b, a))


def _point_set_proximity(
    a: Sequence[tuple[float, float]], b: Sequence[tuple[float, float]]
) -> Optional[float]:
    """Symmetric mean nearest-neighbour distance between point sets."""

    return _polygon_vertex_distance(a, b)


@dataclass(frozen=True)
class EpisodeSceneQuery:
    """The current scene, in the same field currency the episodes carry.

    Everything is optional; ``None``/missing means unknown and simply
    leaves the corresponding similarity dimension unevaluated. Built
    either from the real current-scene record (same shape as
    ``UnifiedEpisode.scene_features`` + task constraints) or, for offline
    replay, from another episode.
    """

    bay_id: Optional[str] = None
    slot_node_id: Optional[str] = None
    bay_polygon: Optional[tuple[tuple[float, float], ...]] = None
    obstacle_points: Optional[tuple[tuple[float, float], ...]] = None
    obstacle_coordinate_frame: Optional[str] = None
    ego_pose: Optional[tuple[float, float, float]] = None
    ego_measurements: Mapping[str, Any] = field(default_factory=dict)
    task_constraints: Mapping[str, Any] = field(default_factory=dict)
    current_stage: Optional[str] = None
    vehicle_state: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for name in ("bay_id", "slot_node_id", "current_stage"):
            value = getattr(self, name)
            if value is not None and not _nonblank(value):
                raise ValueError(f"{name} must be None or non-blank")
        for name in ("bay_polygon", "obstacle_points"):
            value = _points(getattr(self, name))
            object.__setattr__(
                self,
                name,
                None if value is None else tuple(value),
            )
        pose = self.ego_pose
        if pose is not None:
            if (
                not isinstance(pose, (list, tuple))
                or len(pose) < 3
                or any(_number(item) is None for item in pose[:3])
            ):
                raise ValueError("ego_pose must be (x, y, yaw)")
            object.__setattr__(self, "ego_pose", tuple(float(v) for v in pose[:3]))
        for name in (
            "ego_measurements",
            "task_constraints",
            "vehicle_state",
        ):
            object.__setattr__(self, name, _mapping(getattr(self, name)))

    # -- builders ---------------------------------------------------------
    @classmethod
    def from_episode(cls, episode: UnifiedEpisode) -> "EpisodeSceneQuery":
        """Query shaped like a recorded episode (offline replay use)."""

        geometry = _mapping(episode.scene_features.get("geometry"))
        bay = _mapping(geometry.get("target_bay"))
        obstacles = _mapping(geometry.get("obstacles"))
        ego = _mapping(geometry.get("ego_relative_pose"))
        measurements = _mapping(ego.get("measurements"))
        pose = None
        if (
            _number(measurements.get("x")) is not None
            and _number(measurements.get("y")) is not None
        ):
            yaw = _number(measurements.get("yaw_deg"))
            pose = (
                float(measurements["x"]),
                float(measurements["y"]),
                math.radians(float(yaw)) if yaw is not None else 0.0,
            )
        return cls(
            bay_id=episode.selected_target.get("bay_id"),
            slot_node_id=episode.selected_target.get("slot_node_id"),
            bay_polygon=bay.get("polygon"),
            obstacle_points=obstacles.get("points"),
            obstacle_coordinate_frame=(
                obstacles.get("coordinate_frame")
                if obstacles.get("coordinate_frame") != "UNKNOWN"
                else None
            ),
            ego_pose=pose,
            ego_measurements=measurements,
            task_constraints=dict(episode.task_constraints),
            current_stage=episode.failed_stage,
            vehicle_state=dict(episode.initial_vehicle_state.get("observed") or {}),
        )

    @classmethod
    def from_scene_features(
        cls,
        scene_features: Mapping[str, Any],
        *,
        task_constraints: Optional[Mapping[str, Any]] = None,
        current_stage: Optional[str] = None,
        vehicle_state: Optional[Mapping[str, Any]] = None,
    ) -> "EpisodeSceneQuery":
        """Query from a current-scene record in the episode field currency."""

        geometry = _mapping(scene_features.get("geometry"))
        bay = _mapping(geometry.get("target_bay"))
        obstacles = _mapping(geometry.get("obstacles"))
        ego = _mapping(geometry.get("ego_relative_pose"))
        measurements = _mapping(ego.get("measurements"))
        pose = None
        if (
            _number(measurements.get("x")) is not None
            and _number(measurements.get("y")) is not None
        ):
            yaw_deg = _number(measurements.get("yaw_deg"))
            pose = (
                float(measurements["x"]),
                float(measurements["y"]),
                math.radians(float(yaw_deg)) if yaw_deg is not None else 0.0,
            )
        return cls(
            bay_id=bay.get("bay_id"),
            slot_node_id=_mapping(scene_features.get("selected_target")).get(
                "slot_node_id"
            )
            or bay.get("bay_id"),
            bay_polygon=bay.get("polygon"),
            obstacle_points=obstacles.get("points"),
            obstacle_coordinate_frame=(
                obstacles.get("coordinate_frame")
                if obstacles.get("coordinate_frame") not in (None, "UNKNOWN")
                else None
            ),
            ego_pose=pose,
            ego_measurements=measurements,
            task_constraints=dict(task_constraints or {}),
            current_stage=current_stage,
            vehicle_state=dict(vehicle_state or {}),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "bay_polygon": (
                None if self.bay_polygon is None else [list(p) for p in self.bay_polygon]
            ),
            "obstacle_point_count": (
                None if self.obstacle_points is None else len(self.obstacle_points)
            ),
            "obstacle_coordinate_frame": self.obstacle_coordinate_frame,
            "ego_pose": (
                None if self.ego_pose is None else list(self.ego_pose)
            ),
            "task_constraints": dict(self.task_constraints),
            "current_stage": self.current_stage,
        }


@dataclass(frozen=True)
class EpisodeMatch:
    """One episode's scene comparison against the query."""

    episode_id: str
    outcome: str
    relevance: str
    match_level: str
    similarity: Optional[float]
    dimensions: tuple[Mapping[str, Any], ...]
    matched_fields: tuple[str, ...]
    conflicting_fields: tuple[str, ...]
    unevaluated_fields: tuple[str, ...]
    reason: str
    episode: UnifiedEpisode

    def to_dict(self) -> dict[str, Any]:
        return {
            "episode_id": self.episode_id,
            "outcome": self.outcome,
            "relevance": self.relevance,
            "match_level": self.match_level,
            "scene_similarity": self.similarity,
            "similarity_dimensions": [dict(item) for item in self.dimensions],
            "matched_fields": list(self.matched_fields),
            "conflicting_fields": list(self.conflicting_fields),
            "unevaluated_fields": list(self.unevaluated_fields),
            "failed_stage": self.episode.failed_stage,
            "failure_reason": self.episode.failure_reason,
            "root_cause": self.episode.root_cause,
            "root_cause_confidence": self.episode.root_cause_confidence,
            "evidence_refs": [
                dict(ref) for ref in self.episode.evidence_refs
            ],
            "reason": self.reason,
        }


def _constraint_conflicts(
    query: EpisodeSceneQuery, episode: UnifiedEpisode
) -> list[str]:
    """Hard constraint incompatibilities (bay / slot / target side)."""

    conflicts: list[str] = []
    target = episode.selected_target
    if (
        query.bay_id is not None
        and _nonblank(target.get("bay_id"))
        and query.bay_id != target.get("bay_id")
    ):
        conflicts.append(f"bay_id:{query.bay_id}!={target.get('bay_id')}")
    if (
        query.slot_node_id is not None
        and _nonblank(target.get("slot_node_id"))
        and query.slot_node_id != target.get("slot_node_id")
    ):
        conflicts.append(
            f"slot_node_id:{query.slot_node_id}!={target.get('slot_node_id')}"
        )
    for key in ("target_bay", "target_slot_node"):
        want = query.task_constraints.get(key)
        have = episode.task_constraints.get(key)
        if _nonblank(want) and _nonblank(have) and want != have:
            conflicts.append(f"task_constraints.{key}:{want}!={have}")
    return conflicts


def match_episode_scene(
    query: EpisodeSceneQuery, episode: UnifiedEpisode
) -> EpisodeMatch:
    """Explainable scene comparison between the query and one episode."""

    geometry = _mapping(episode.scene_features.get("geometry"))
    bay = _mapping(geometry.get("target_bay"))
    obstacles = _mapping(geometry.get("obstacles"))
    ego = _mapping(geometry.get("ego_relative_pose"))
    measurements = _mapping(ego.get("measurements"))

    dimensions: list[dict[str, Any]] = []
    matched: list[str] = []
    conflicting: list[str] = []
    unevaluated: list[str] = []
    scores: list[float] = []

    def dimension(name: str, score: Optional[float], detail: str) -> None:
        entry = {"dimension": name, "detail": detail}
        if score is None:
            entry.update(status="unevaluated")
            unevaluated.append(name)
        else:
            entry.update(status="evaluated", score=round(score, 4))
            scores.append(score)
            if score >= 0.999:
                matched.append(name)
            elif score <= 1e-6:
                conflicting.append(name)
        dimensions.append(entry)

    # Target identity: exact string comparison; unknown stays unknown.
    q_bay, e_bay = query.bay_id, episode.selected_target.get("bay_id")
    if q_bay is None or not _nonblank(e_bay):
        dimension("target_identity", None, "bay id unknown on one side")
    else:
        dimension(
            "target_identity",
            1.0 if q_bay == e_bay else 0.0,
            f"query bay={q_bay} episode bay={e_bay}",
        )

    # Bay polygon geometry.
    e_polygon = _points(bay.get("polygon"))
    if query.bay_polygon is None or e_polygon is None:
        dimension(
            "bay_polygon",
            None,
            "bay polygon unavailable on one side",
        )
    else:
        distance = _polygon_vertex_distance(query.bay_polygon, e_polygon)
        dimension(
            "bay_polygon",
            _saturating_score(distance, _POLYGON_SCALE_M),
            f"mean vertex distance {distance:.4f} m "
            f"(scale {_POLYGON_SCALE_M} m)",
        )

    # Obstacle spatial distribution (point count + proximity).
    e_points = _points(obstacles.get("points"))
    if query.obstacle_points is None or e_points is None:
        dimension(
            "obstacle_distribution",
            None,
            "obstacle coordinates unavailable on one side (counts alone "
            "are not a spatial match)",
        )
    else:
        proximity = _point_set_proximity(query.obstacle_points, e_points)
        count_ratio = min(
            len(query.obstacle_points), len(e_points)
        ) / max(len(query.obstacle_points), len(e_points))
        score = 0.5 * _saturating_score(proximity, _OBSTACLE_SCALE_M) + 0.5 * count_ratio
        dimension(
            "obstacle_distribution",
            score,
            f"point-set proximity {proximity:.4f} m, counts "
            f"{len(query.obstacle_points)} vs {len(e_points)}",
        )

    # Ego pose relative to the target.
    e_pose = None
    if (
        _number(measurements.get("x")) is not None
        and _number(measurements.get("y")) is not None
    ):
        yaw_deg = _number(measurements.get("yaw_deg"))
        e_pose = (
            float(measurements["x"]),
            float(measurements["y"]),
            math.radians(float(yaw_deg)) if yaw_deg is not None else 0.0,
        )
    if query.ego_pose is None or e_pose is None:
        dimension("ego_relative_pose", None, "ego pose unavailable on one side")
    else:
        distance = math.hypot(
            query.ego_pose[0] - e_pose[0], query.ego_pose[1] - e_pose[1]
        )
        heading_delta_deg = abs(
            math.degrees(query.ego_pose[2] - e_pose[2])
        )
        heading_delta_deg = min(heading_delta_deg, 360.0 - heading_delta_deg)
        score = 0.5 * _saturating_score(distance, _EGO_DISTANCE_SCALE_M) + 0.5 * _saturating_score(
            heading_delta_deg, _EGO_HEADING_SCALE_DEG
        )
        dimension(
            "ego_relative_pose",
            score,
            f"distance {distance:.4f} m, heading delta "
            f"{heading_delta_deg:.2f} deg",
        )

    conflicts = _constraint_conflicts(query, episode)
    if conflicts:
        relevance = EPISODE_NOT_APPLICABLE
        match_level = EPISODE_MATCH_INSUFFICIENT
        similarity = None
        reason = "incompatible target constraints: " + ", ".join(conflicts)
    elif not scores:
        relevance = EPISODE_INSUFFICIENT_EVIDENCE
        match_level = EPISODE_MATCH_INSUFFICIENT
        similarity = None
        reason = (
            "no similarity dimension is evaluable; missing features are "
            "not treated as zero"
        )
    else:
        similarity = round(sum(scores) / len(scores), 4)
        if len(scores) == len(dimensions):
            match_level = EPISODE_MATCH_COMPUTABLE
        else:
            match_level = EPISODE_MATCH_PARTIAL
        relevance = {
            EpisodeOutcome.SUCCESS: EPISODE_RELEVANT_SUCCESS,
            EpisodeOutcome.FAILURE: EPISODE_RELEVANT_FAILURE,
            EpisodeOutcome.INCOMPLETE: EPISODE_RELEVANT_INCOMPLETE,
        }[episode.outcome]
        reason = (
            f"{len(scores)}/{len(dimensions)} dimensions evaluated, "
            f"mean similarity {similarity}"
        )

    return EpisodeMatch(
        episode_id=episode.episode_id,
        outcome=episode.outcome,
        relevance=relevance,
        match_level=match_level,
        similarity=similarity,
        dimensions=tuple(dimensions),
        matched_fields=tuple(matched),
        conflicting_fields=tuple(conflicting),
        unevaluated_fields=tuple(unevaluated),
        reason=reason,
        episode=episode,
    )


def load_episode_library(
    sources: Iterable[str | Path],
) -> tuple[tuple[UnifiedEpisode, ...], tuple[Mapping[str, Any], ...]]:
    """Load real episode artifacts (files or directories of them).

    Directories are scanned for ``*_episode.json`` / ``unified_episode.json``
    files — the R1 artifact layout. Unreadable entries are reported, never
    silently dropped or fabricated.
    """

    episodes: list[UnifiedEpisode] = []
    skipped: list[Mapping[str, Any]] = []
    seen: set[str] = set()
    for source in sources:
        path = Path(source)
        if path.is_dir():
            candidates = sorted(
                p
                for p in path.iterdir()
                if p.is_file()
                and (
                    p.name.endswith("_episode.json")
                    or p.name == "unified_episode.json"
                )
            )
        else:
            candidates = [path]
        for candidate in candidates:
            if not candidate.is_file():
                skipped.append(
                    {"source": str(candidate), "reason": "not a file"}
                )
                continue
            try:
                episode = load_unified_episode(candidate)
            except Exception as error:  # noqa: BLE001 - reported, skipped
                skipped.append(
                    {
                        "source": str(candidate),
                        "reason": f"{type(error).__name__}: {error}",
                    }
                )
                continue
            if episode.episode_id in seen:
                skipped.append(
                    {
                        "source": str(candidate),
                        "reason": "duplicate episode_id already loaded",
                    }
                )
                continue
            seen.add(episode.episode_id)
            episodes.append(episode)
    return tuple(episodes), tuple(skipped)


@dataclass(frozen=True)
class EpisodeRetrieval:
    """Ranked retrieval result over the episode library."""

    status: str
    query: EpisodeSceneQuery
    matches: tuple[EpisodeMatch, ...]
    library_size: int
    skipped: tuple[Mapping[str, Any], ...]
    retrieved_at: str

    @property
    def relevant(self) -> tuple[EpisodeMatch, ...]:
        return tuple(
            match
            for match in self.matches
            if match.relevance
            in (
                EPISODE_RELEVANT_SUCCESS,
                EPISODE_RELEVANT_FAILURE,
                EPISODE_RELEVANT_INCOMPLETE,
            )
        )

    def to_metadata(self) -> dict[str, Any]:
        return {
            "status": self.status,
            "source": "r1_unified_episode_artifacts",
            "library_size": self.library_size,
            "retrieved_at": self.retrieved_at,
            "query": self.query.to_dict(),
            "matches": [match.to_dict() for match in self.matches],
            "relevant_episode_ids": [m.episode_id for m in self.relevant],
            "skipped": [dict(item) for item in self.skipped],
        }


def retrieve_episodes(
    query: EpisodeSceneQuery,
    library: Iterable[UnifiedEpisode],
    *,
    limit: Optional[int] = None,
) -> EpisodeRetrieval:
    """Match and rank the library against the current scene query."""

    if not isinstance(query, EpisodeSceneQuery):
        raise TypeError("query must be an EpisodeSceneQuery")
    episodes = tuple(library)
    matches = [match_episode_scene(query, episode) for episode in episodes]

    def sort_key(match: EpisodeMatch):
        relevance_rank = {
            EPISODE_RELEVANT_SUCCESS: 0,
            EPISODE_RELEVANT_FAILURE: 0,
            EPISODE_RELEVANT_INCOMPLETE: 0,
            EPISODE_INSUFFICIENT_EVIDENCE: 1,
            EPISODE_NOT_APPLICABLE: 2,
        }[match.relevance]
        level_rank = {
            EPISODE_MATCH_COMPUTABLE: 0,
            EPISODE_MATCH_PARTIAL: 1,
            EPISODE_MATCH_INSUFFICIENT: 2,
        }[match.match_level]
        return (
            relevance_rank,
            level_rank,
            -(1.0 if match.similarity is None else match.similarity),
            match.episode_id,
        )

    matches.sort(key=sort_key)
    if limit is not None:
        matches = matches[:limit]
    if not episodes:
        status = "empty_library"
    elif any(
        match.relevance
        in (
            EPISODE_RELEVANT_SUCCESS,
            EPISODE_RELEVANT_FAILURE,
            EPISODE_RELEVANT_INCOMPLETE,
        )
        for match in matches
    ):
        status = "relevant_episodes_found"
    else:
        status = "no_relevant_episode"
    return EpisodeRetrieval(
        status=status,
        query=query,
        matches=tuple(matches),
        library_size=len(episodes),
        skipped=(),
        retrieved_at=_utc_now(),
    )


def build_episode_experience_context(
    retrieval: EpisodeRetrieval,
    *,
    max_entries: int = 3,
) -> dict[str, Any]:
    """Structured experience context for the model-side prompt assembly.

    This reuses the historical-experience-context idea of
    :mod:`vln.memory.experience_context` for unified episodes: a compact,
    traceable summary per relevant episode. It assembles data only — it
    never calls the model and never claims the model has seen it.
    """

    entries = []
    for match in retrieval.relevant[:max_entries]:
        episode = match.episode
        entries.append(
            {
                "episode_id": episode.episode_id,
                "outcome": episode.outcome,
                "scene_similarity": match.similarity,
                "match_level": match.match_level,
                "failed_stage": episode.failed_stage,
                "failure_reason": episode.failure_reason,
                "root_cause": episode.root_cause,
                "root_cause_confidence": episode.root_cause_confidence,
                "scene_geometry_available": bool(
                    _mapping(
                        _mapping(episode.scene_features.get("geometry")).get(
                            "obstacles"
                        )
                    ).get("available")
                ),
                "semantic_note": (
                    "historical reference only; current-scene hard "
                    "feasibility must be recomputed and always wins"
                ),
            }
        )
    return {
        "schema": "vln.parking.episode_experience_context.v1",
        "assembled_at": _utc_now(),
        "query": retrieval.query.to_dict(),
        "entries": entries,
        "model_called": False,
        "note": (
            "context assembled for prompt injection; no online model "
            "validation was performed in WP2"
        ),
    }
