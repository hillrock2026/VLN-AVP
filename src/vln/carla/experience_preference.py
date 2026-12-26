"""CAP-SIM-LOOP-14-WP2-03: experience preference inside the planner.

A bounded, auditable soft preference that lets retrieved episodes
influence candidate ordering *after* hard feasibility filtering — never
before it, never across safety margins, never for infeasible candidates.

Order of authority inside the planner is fixed:

1. current-scene hard feasibility (unchanged, not touched here);
2. safety-first lexicographic ordering of the feasible candidates
   (unchanged; :func:`vln.carla.joint_staging_feasibility.
   _lexicographic_rank` keeps producing the baseline order);
3. *within a safety-equivalence band only*, this module may reorder
   candidates by experience preference.

A band groups consecutive candidates whose primary safety margins differ
by no more than the configured tolerances (default: 5 cm worst preview
clearance, 2° worst steer margin). A candidate can therefore never be
preferred over a measurably safer one, and an infeasible candidate can
never be resurrected — the input list comes after the robust filter.

Preference sources (from WP2-02 applicability evaluations):

* ``APPLICABLE`` SUCCESS episodes: candidates near the historically
  successful approach-start region receive a bounded positive
  preference (pose distance + heading alignment, saturating);
* ``PARTIAL`` FAILURE episodes with a *known* root cause on the SCENE
  or PLANNING layer: candidates near the failed pose region receive a
  bounded penalty;
* AUTHORIZATION / EXECUTION / TASK_UNDERSTANDING layers and UNKNOWN
  root causes: no ranking effect — they become recommended checks in
  the applicability record, not planner inputs.

The module produces an audit trail: every reorder records the band, the
moved candidate, the episodes that drove it and the score decomposition.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.memory.episode_retrieval import (
    EPISODE_MATCH_COMPUTABLE,
    EPISODE_MATCH_PARTIAL,
    EPISODE_RELEVANT_SUCCESS,
)
from vln.memory.experience_applicability import (
    APPLICABILITY_APPLICABLE,
    APPLICABILITY_PARTIAL,
    FAILURE_LAYER_PLANNING,
    FAILURE_LAYER_SCENE,
    ApplicabilityEvaluation,
)
from vln.memory.unified_episode import ROOT_CAUSE_UNKNOWN

__all__ = [
    "ExperiencePreference",
    "apply_experience_preference",
    "build_experience_preference",
]

#: Default safety-equivalence band tolerances. Candidates whose primary
#: safety margins differ by less than these are considered equivalent;
#: experience may reorder only within such groups.
DEFAULT_CLEARANCE_BAND_M = 0.05
DEFAULT_STEER_BAND_DEG = 2.0

#: Preference saturation scales (retrieval heuristics, not feasibility).
_POSE_DISTANCE_SCALE_M = 5.0
_POSE_HEADING_SCALE_DEG = 90.0
_SUCCESS_WEIGHT = 1.0
_FAILURE_PENALTY = 0.5

_PRIMARY_CLEARANCE_KEYS = (
    "worst_endpoint_preview_clearance_m",
    "restaging_min_obstacle_clearance_m",
)
_PRIMARY_STEER_KEYS = (
    "worst_steer_margin_deg",
    "worst_endpoint_support_steer_margin_deg",
)


def _number(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _saturating(value: float, scale: float) -> float:
    if scale <= 0:
        return 0.0
    return max(0.0, 1.0 - abs(value) / scale)


def _heading_delta_deg(a: float, b: float) -> float:
    delta = math.degrees(a - b) % 360.0
    if delta > 180.0:
        delta -= 360.0
    return abs(delta)


@dataclass(frozen=True)
class _PoseReference:
    episode_id: str
    pose: tuple[float, float, float]
    weight: float  # positive = preference, negative = penalty
    source: str


@dataclass(frozen=True)
class ExperiencePreference:
    """Pose-referenced soft preference with its full provenance."""

    references: tuple[_PoseReference, ...] = ()
    clearance_band_m: float = DEFAULT_CLEARANCE_BAND_M
    steer_band_deg: float = DEFAULT_STEER_BAND_DEG
    notes: tuple[Mapping[str, Any], ...] = ()

    @property
    def active(self) -> bool:
        return bool(self.references)

    def score_pose(self, pose: Sequence[float]) -> tuple[float, list[dict]]:
        """Bounded preference score for one (x, y, yaw) pose."""

        if not self.references or len(pose) < 3:
            return 0.0, []
        total = 0.0
        decomposition: list[dict] = []
        for reference in self.references:
            distance = math.hypot(pose[0] - reference.pose[0], pose[1] - reference.pose[1])
            heading = _heading_delta_deg(float(pose[2]), reference.pose[2])
            similarity = 0.5 * _saturating(distance, _POSE_DISTANCE_SCALE_M) + 0.5 * _saturating(
                heading, _POSE_HEADING_SCALE_DEG
            )
            contribution = reference.weight * similarity
            total += contribution
            decomposition.append(
                {
                    "episode_id": reference.episode_id,
                    "distance_m": round(distance, 4),
                    "heading_delta_deg": round(heading, 2),
                    "similarity": round(similarity, 4),
                    "weight": reference.weight,
                    "contribution": round(contribution, 4),
                    "source": reference.source,
                }
            )
        return max(-1.0, min(1.0, total)), decomposition

    def to_metadata(self) -> dict[str, Any]:
        return {
            "schema": "vln.carla.experience_preference.v1",
            "active": self.active,
            "clearance_band_m": self.clearance_band_m,
            "steer_band_deg": self.steer_band_deg,
            "references": [
                {
                    "episode_id": item.episode_id,
                    "pose": list(item.pose),
                    "weight": item.weight,
                    "source": item.source,
                }
                for item in self.references
            ],
            "notes": [dict(item) for item in self.notes],
        }


def build_experience_preference(
    evaluations: Iterable[ApplicabilityEvaluation],
    *,
    clearance_band_m: float = DEFAULT_CLEARANCE_BAND_M,
    steer_band_deg: float = DEFAULT_STEER_BAND_DEG,
) -> ExperiencePreference:
    """Build the planner preference from applicability evaluations."""

    references: list[_PoseReference] = []
    notes: list[Mapping[str, Any]] = []
    for evaluation in evaluations:
        if evaluation.applicability == APPLICABILITY_APPLICABLE:
            geometry = evaluation.detail.get("success_ego_pose")
            if geometry is None:
                # Pull the ego pose from the evaluation's reusable facts.
                for fact in evaluation.reusable_facts:
                    if "measurements" in fact:
                        measurements = fact["measurements"]
                        x = _number(measurements.get("x"))
                        y = _number(measurements.get("y"))
                        yaw_deg = _number(measurements.get("yaw_deg"))
                        if x is not None and y is not None:
                            geometry = (x, y, math.radians(yaw_deg or 0.0))
                            break
            if geometry is not None:
                references.append(
                    _PoseReference(
                        episode_id=evaluation.episode_id,
                        pose=(geometry[0], geometry[1], geometry[2]),
                        weight=_SUCCESS_WEIGHT,
                        source=(
                            f"{evaluation.episode_id}:APPLICABLE SUCCESS "
                            "ego start pose"
                        ),
                    )
                )
            else:
                notes.append(
                    {
                        "episode_id": evaluation.episode_id,
                        "note": "applicable success without a usable ego pose",
                    }
                )
        elif evaluation.applicability == APPLICABILITY_PARTIAL:
            if (
                evaluation.failure_layer in (FAILURE_LAYER_SCENE, FAILURE_LAYER_PLANNING)
                and evaluation.detail.get("root_cause") not in (None, ROOT_CAUSE_UNKNOWN)
                and evaluation.detail.get("failed_pose") is not None
            ):
                pose = evaluation.detail["failed_pose"]
                references.append(
                    _PoseReference(
                        episode_id=evaluation.episode_id,
                        pose=(float(pose[0]), float(pose[1]), float(pose[2])),
                        weight=-_FAILURE_PENALTY,
                        source=(
                            f"{evaluation.episode_id}:known-cause "
                            f"{evaluation.failure_layer} failure pose"
                        ),
                    )
                )
            else:
                notes.append(
                    {
                        "episode_id": evaluation.episode_id,
                        "note": (
                            "no ranking effect: layer "
                            f"{evaluation.failure_layer} / root cause "
                            f"{evaluation.detail.get('root_cause')}"
                        ),
                    }
                )
    return ExperiencePreference(
        references=tuple(references),
        clearance_band_m=float(clearance_band_m),
        steer_band_deg=float(steer_band_deg),
        notes=tuple(notes),
    )


def _band_value(
    metrics: Mapping[str, Any], keys: Sequence[str], *, higher_is_safer: bool
) -> Optional[float]:
    for key in keys:
        value = _number(metrics.get(key))
        if value is not None:
            return value
    return None


def apply_experience_preference(
    ordered_candidates: Sequence[Any],
    preference: ExperiencePreference,
    *,
    pose_getter: Optional[Any] = None,
) -> tuple[tuple[Any, ...], Mapping[str, Any]]:
    """Reorder hard-feasible candidates inside safety-equivalence bands.

    ``ordered_candidates`` must already be the planner's hard-filtered,
    safety-ordered sequence (baseline order). The return value keeps the
    baseline order everywhere except inside bands of near-equal safety,
    where the bounded experience preference may reorder. An audit trail
    describes every movement.
    """

    if not preference.active or len(ordered_candidates) < 2:
        return tuple(ordered_candidates), {
            "applied": False,
            "reason": "inactive preference or single candidate",
            "moves": [],
        }

    def _pose(candidate: Any) -> Optional[tuple[float, float, float]]:
        if pose_getter is not None:
            value = pose_getter(candidate)
        else:
            value = getattr(candidate, "pose", None)
        if value is None:
            return None
        try:
            x, y, yaw = float(value[0]), float(value[1]), float(value[2])
        except (TypeError, ValueError, IndexError):
            return None
        return (x, y, yaw)

    def _metrics(candidate: Any) -> Mapping[str, Any]:
        return getattr(candidate, "metrics", None) or (
            candidate.get("metrics") if isinstance(candidate, Mapping) else {}
        )

    # Score everything first (stable: same score keeps baseline order).
    scored: list[dict[str, Any]] = []
    for index, candidate in enumerate(ordered_candidates):
        pose = _pose(candidate)
        if pose is None:
            score, decomposition = 0.0, []
        else:
            score, decomposition = preference.score_pose(pose)
        scored.append(
            {
                "index": index,
                "candidate": candidate,
                "score": score,
                "decomposition": decomposition,
                "clearance": _band_value(
                    _metrics(candidate), _PRIMARY_CLEARANCE_KEYS,
                    higher_is_safer=True,
                ),
                "steer": _band_value(
                    _metrics(candidate), _PRIMARY_STEER_KEYS,
                    higher_is_safer=True,
                ),
            }
        )

    # Band partition: walking the baseline (safety-first) order, a new
    # band starts when either primary margin degrades beyond the band
    # tolerance relative to the current band's leading value.
    bands: list[list[dict[str, Any]]] = []
    for item in scored:
        if not bands:
            bands.append([item])
            continue
        head = bands[-1][0]
        same = True
        if (
            item["clearance"] is not None
            and head["clearance"] is not None
            and (head["clearance"] - item["clearance"]) > preference.clearance_band_m
        ):
            same = False
        if (
            same
            and item["steer"] is not None
            and head["steer"] is not None
            and (head["steer"] - item["steer"]) > preference.steer_band_deg
        ):
            same = False
        if same:
            bands[-1].append(item)
        else:
            bands.append([item])

    result: list[Any] = []
    moves: list[dict[str, Any]] = []
    for band in bands:
        ordered = sorted(band, key=lambda item: (-item["score"], item["index"]))
        if [item["index"] for item in ordered] != [
            item["index"] for item in band
        ]:
            moves.append(
                {
                    "band_baseline_order": [item["index"] for item in band],
                    "band_preferred_order": [item["index"] for item in ordered],
                    "band_clearance_range": [
                        item["clearance"] for item in band
                    ],
                    "band_scores": [
                        {
                            "index": item["index"],
                            "score": round(item["score"], 4),
                            "decomposition": item["decomposition"],
                        }
                        for item in ordered
                    ],
                }
            )
        result.extend(item["candidate"] for item in ordered)

    return tuple(result), {
        "applied": True,
        "reason": (
            "experience preference applied within safety-equivalence bands "
            f"(clearance<={preference.clearance_band_m} m, "
            f"steer<={preference.steer_band_deg} deg)"
        ),
        "band_count": len(bands),
        "moves": moves,
        "preference": preference.to_metadata(),
    }
