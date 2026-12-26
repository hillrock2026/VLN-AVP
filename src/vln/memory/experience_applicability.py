"""CAP-SIM-LOOP-14-WP2-02: failure-aware experience applicability.

Turns a retrieved episode into an honest, traceable applicability
judgment for the *current* planning decision. The core rule set:

* a historical SUCCESS provides at most a candidate-ordering preference;
  it never certifies current feasibility (that belongs to the
  current-scene hard-feasibility machinery);
* a historical FAILURE is analysed by the layer it failed on —
  authorization-layer failures (Kernel context/permit denials) say
  nothing about scene or trajectory feasibility; scene/planning-layer
  failures become targeted re-check suggestions, never blanket vetoes;
* an UNKNOWN root cause is preserved as UNKNOWN and never becomes a
  reason to reject a current candidate;
* an INCOMPLETE episode (task understanding / grounding / no session)
  never affects geometric feasibility judgments;
* incompatible target constraints make the episode NOT_APPLICABLE.

Failure layering reuses the production classifier
:func:`vln.skills.task_continuation.classify_stage_failure` — the same
reason-text classification the live orchestrator uses — so offline
applicability and online failure handling cannot drift apart.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

from .episode_retrieval import (
    EPISODE_INSUFFICIENT_EVIDENCE,
    EPISODE_MATCH_COMPUTABLE,
    EPISODE_MATCH_PARTIAL,
    EPISODE_NOT_APPLICABLE,
    EPISODE_RELEVANT_FAILURE,
    EPISODE_RELEVANT_INCOMPLETE,
    EPISODE_RELEVANT_SUCCESS,
    EpisodeMatch,
    EpisodeSceneQuery,
)
from .unified_episode import (
    ROOT_CAUSE_UNKNOWN,
    EpisodeOutcome,
    UnifiedEpisode,
)
from vln.skills.task_continuation import classify_stage_failure

__all__ = [
    "APPLICABILITY_APPLICABLE",
    "APPLICABILITY_NOT_APPLICABLE",
    "APPLICABILITY_PARTIAL",
    "APPLICABILITY_UNKNOWN",
    "ApplicabilityEvaluation",
    "FAILURE_LAYER_AUTHORIZATION",
    "FAILURE_LAYER_EXECUTION",
    "FAILURE_LAYER_PLANNING",
    "FAILURE_LAYER_SCENE",
    "FAILURE_LAYER_TASK_UNDERSTANDING",
    "FAILURE_LAYER_UNKNOWN",
    "classify_failure_layer",
    "evaluate_experience_applicability",
]

APPLICABILITY_APPLICABLE = "APPLICABLE"
APPLICABILITY_PARTIAL = "PARTIAL"
APPLICABILITY_NOT_APPLICABLE = "NOT_APPLICABLE"
APPLICABILITY_UNKNOWN = "UNKNOWN"

FAILURE_LAYER_AUTHORIZATION = "AUTHORIZATION"
FAILURE_LAYER_EXECUTION = "EXECUTION"
FAILURE_LAYER_PLANNING = "PLANNING"
FAILURE_LAYER_SCENE = "SCENE"
FAILURE_LAYER_TASK_UNDERSTANDING = "TASK_UNDERSTANDING"
FAILURE_LAYER_UNKNOWN = "UNKNOWN"

#: Production failure-class -> applicability layer.
_CLASS_TO_LAYER = {
    "AUTHORIZATION": FAILURE_LAYER_AUTHORIZATION,
    "HARD_SAFETY": FAILURE_LAYER_AUTHORIZATION,  # fail-closed: treat as authorization-grade
    "EVIDENCE": FAILURE_LAYER_EXECUTION,
    "PLANNING": FAILURE_LAYER_PLANNING,
    "LOCAL_MOTION": FAILURE_LAYER_EXECUTION,
    "UNKNOWN": FAILURE_LAYER_UNKNOWN,
}

_TASK_UNDERSTANDING_STAGES = frozenset(
    {"GOAL_UNDERSTANDING", "TARGET_BINDING", "TARGET_VERIFICATION"}
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def classify_failure_layer(
    episode: UnifiedEpisode,
) -> str:
    """Which execution layer a failed episode actually failed on.

    Uses the production reason-text classifier on the real failure
    reason, then maps the resulting class onto an applicability layer.
    Task-understanding / grounding stages are recognised from the real
    ``failed_stage``; a NO_SESSION incomplete run is task-understanding
    layer by construction.
    """

    if episode.outcome != EpisodeOutcome.FAILURE:
        return FAILURE_LAYER_UNKNOWN
    if episode.failed_stage in _TASK_UNDERSTANDING_STAGES:
        return FAILURE_LAYER_TASK_UNDERSTANDING
    if episode.session_status == "NO_SESSION":
        return FAILURE_LAYER_TASK_UNDERSTANDING
    reason = episode.failure_reason or ""
    production_class = classify_stage_failure(
        episode.failed_stage or "", reason=reason
    ).value
    layer = _CLASS_TO_LAYER.get(production_class, FAILURE_LAYER_UNKNOWN)
    # Scene-layer signature: obstacle / occupancy conditions in the reason.
    lowered = reason.lower()
    if layer == FAILURE_LAYER_PLANNING and any(
        token in lowered
        for token in ("obstacle", "occupancy", "blocked", "collision")
    ):
        return FAILURE_LAYER_SCENE
    return layer


@dataclass(frozen=True)
class ApplicabilityEvaluation:
    """The applicability verdict plus its traceable content."""

    episode_id: str
    outcome: str
    applicability: str
    failure_layer: str
    reusable_facts: tuple[Mapping[str, Any], ...]
    risk_warnings: tuple[Mapping[str, Any], ...]
    recommended_checks: tuple[Mapping[str, Any], ...]
    forbidden_inferences: tuple[Mapping[str, Any], ...]
    evaluated_at: str
    detail: Mapping[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return {
            "episode_id": self.episode_id,
            "outcome": self.outcome,
            "applicability": self.applicability,
            "failure_layer": self.failure_layer,
            "reusable_facts": [dict(item) for item in self.reusable_facts],
            "risk_warnings": [dict(item) for item in self.risk_warnings],
            "recommended_checks": [dict(item) for item in self.recommended_checks],
            "forbidden_inferences": [
                dict(item) for item in self.forbidden_inferences
            ],
            "evaluated_at": self.evaluated_at,
            "detail": dict(self.detail),
        }


def _fact(
    fact: str, source: str, **payload: Any
) -> Mapping[str, Any]:
    return {"fact": fact, "source": source, **payload}


def _success_content(
    episode: UnifiedEpisode, match: EpisodeMatch
) -> ApplicabilityEvaluation:
    geometry = episode.scene_features.get("geometry", {})
    bay = geometry.get("target_bay", {})
    obstacles = geometry.get("obstacles", {})
    ego = geometry.get("ego_relative_pose", {})
    reusable = [
        _fact(
            "successful parking in a geometrically comparable bay",
            f"{episode.episode_id}:scene_features.geometry.target_bay",
            bay_id=bay.get("bay_id"),
            polygon=bay.get("polygon"),
        ),
        _fact(
            "obstacle distribution under which parking succeeded",
            f"{episode.episode_id}:scene_features.geometry.obstacles",
            point_count=obstacles.get("point_count"),
            coordinate_frame=obstacles.get("coordinate_frame"),
        ),
    ]
    if ego.get("available"):
        reusable.append(
            _fact(
                "ego start pose from which the chain succeeded",
                f"{episode.episode_id}:scene_features.geometry."
                "ego_relative_pose.measurements",
                measurements=ego.get("measurements"),
            )
        )
    reusable.append(
        _fact(
            "stage chain that completed",
            f"{episode.episode_id}:stage_results",
            stages=[item.get("stage") for item in episode.stage_results],
        )
    )
    return ApplicabilityEvaluation(
        episode_id=episode.episode_id,
        outcome=episode.outcome,
        applicability=APPLICABILITY_APPLICABLE,
        failure_layer=FAILURE_LAYER_UNKNOWN,
        reusable_facts=tuple(reusable),
        risk_warnings=(),
        recommended_checks=(
            _fact(
                "recompute current-scene hard feasibility before any use",
                f"{episode.episode_id}:outcome=SUCCESS (historical)",
            ),
        ),
        forbidden_inferences=(
            _fact(
                "historical success does not certify current feasibility",
                "WP2-02 rule: hard constraints win over experience",
            ),
            _fact(
                "historical success must not bypass current sensor evidence",
                "WP2-02 rule: current evidence wins",
            ),
        ),
        evaluated_at=_utc_now(),
        detail={
            "scene_similarity": match.similarity,
            "match_level": match.match_level,
            "verification_status": episode.verification_status,
        },
    )


_LAYER_CHECKS = {
    FAILURE_LAYER_AUTHORIZATION: (
        "re-validate the live session context revision before any "
        "re-dispatch; a stale revision must be re-acquired through the "
        "normal Kernel path, never reused"
    ),
    FAILURE_LAYER_EXECUTION: (
        "re-measure the current vehicle pose and re-qualify the motion "
        "stage on current telemetry before re-attempting"
    ),
    FAILURE_LAYER_PLANNING: (
        "recompute candidate feasibility on current occupancy/geometry; "
        "verify whether the same geometric constraint still applies"
    ),
    FAILURE_LAYER_SCENE: (
        "re-observe the obstacle/occupancy condition and re-check "
        "clearances against the current measurement"
    ),
    FAILURE_LAYER_TASK_UNDERSTANDING: (
        "verify task-understanding inputs and scene grounding; this does "
        "not concern geometric feasibility"
    ),
    FAILURE_LAYER_UNKNOWN: (
        "no layer attribution possible; treat as generic reference only"
    ),
}

_LAYER_FORBIDDEN = {
    FAILURE_LAYER_AUTHORIZATION: (
        "an authorization-context failure must not be read as current "
        "bay, trajectory or scene infeasibility",
    ),
    FAILURE_LAYER_EXECUTION: (
        "an execution-layer failure must not be read as planning "
        "infeasibility without recomputation",
    ),
    FAILURE_LAYER_PLANNING: (
        "a historical planning failure must not veto current candidates "
        "without confirming the same constraint applies now",
    ),
    FAILURE_LAYER_SCENE: (
        "a historical scene condition must not replace the current "
        "occupancy measurement",
    ),
    FAILURE_LAYER_TASK_UNDERSTANDING: (
        "an incomplete task-understanding run must not affect current "
        "geometric feasibility judgments",
    ),
    FAILURE_LAYER_UNKNOWN: (
        "an UNKNOWN failure layer must not be used to reject or prefer "
        "any current candidate",
    ),
}


def _failure_content(
    episode: UnifiedEpisode, match: EpisodeMatch
) -> ApplicabilityEvaluation:
    layer = classify_failure_layer(episode)
    warnings = [
        _fact(
            f"historical failure at {episode.failed_stage} "
            f"({layer.lower()} layer)",
            f"{episode.episode_id}:failed_stage+failure_reason",
            failure_reason=episode.failure_reason,
            root_cause=episode.root_cause,
            root_cause_confidence=episode.root_cause_confidence,
        )
    ]
    checks = [
        _fact(
            _LAYER_CHECKS[layer],
            f"{episode.episode_id}:failure_layer={layer}",
        )
    ]
    if episode.root_cause == ROOT_CAUSE_UNKNOWN:
        checks.append(
            _fact(
                "root cause is UNKNOWN: it must not veto current "
                "candidates; only the layer-level check above applies",
                f"{episode.episode_id}:root_cause=UNKNOWN",
            )
        )
    forbidden = tuple(
        _fact(text, f"{episode.episode_id}:failure_layer={layer}")
        for text in _LAYER_FORBIDDEN[layer]
    )
    return ApplicabilityEvaluation(
        episode_id=episode.episode_id,
        outcome=episode.outcome,
        applicability=APPLICABILITY_PARTIAL,
        failure_layer=layer,
        reusable_facts=(),
        risk_warnings=tuple(warnings),
        recommended_checks=tuple(checks),
        forbidden_inferences=forbidden,
        evaluated_at=_utc_now(),
        detail={
            "scene_similarity": match.similarity,
            "match_level": match.match_level,
            "production_failure_class": classify_stage_failure(
                episode.failed_stage or "", reason=episode.failure_reason or ""
            ).value,
        },
    )


def _incomplete_content(
    episode: UnifiedEpisode, match: EpisodeMatch
) -> ApplicabilityEvaluation:
    layer = (
        FAILURE_LAYER_TASK_UNDERSTANDING
        if episode.failed_stage in _TASK_UNDERSTANDING_STAGES
        or episode.session_status == "NO_SESSION"
        else FAILURE_LAYER_UNKNOWN
    )
    return ApplicabilityEvaluation(
        episode_id=episode.episode_id,
        outcome=episode.outcome,
        applicability=APPLICABILITY_PARTIAL,
        failure_layer=layer,
        reusable_facts=(),
        risk_warnings=(
            _fact(
                f"run ended INCOMPLETE at {episode.failed_stage} "
                f"(session_status={episode.session_status}); not a "
                "vehicle-motion failure",
                f"{episode.episode_id}:outcome+session_status",
                failure_reason=episode.failure_reason,
            ),
        ),
        recommended_checks=(
            _fact(
                "verify task-understanding/grounding inputs when a "
                "similar instruction is seen; no geometric implication",
                f"{episode.episode_id}:failure_layer={layer}",
            ),
        ),
        forbidden_inferences=(
            _fact(
                "an INCOMPLETE task-understanding run must not affect "
                "current bay/trajectory geometric feasibility",
                f"{episode.episode_id}:outcome=INCOMPLETE",
            ),
        ),
        evaluated_at=_utc_now(),
        detail={
            "scene_similarity": match.similarity,
            "match_level": match.match_level,
            "session_status": episode.session_status,
        },
    )


def evaluate_experience_applicability(
    match: EpisodeMatch,
    query: Optional[EpisodeSceneQuery] = None,
) -> ApplicabilityEvaluation:
    """Evaluate one retrieved episode's applicability to the current task."""

    episode = match.episode
    if match.relevance == EPISODE_NOT_APPLICABLE:
        return ApplicabilityEvaluation(
            episode_id=episode.episode_id,
            outcome=episode.outcome,
            applicability=APPLICABILITY_NOT_APPLICABLE,
            failure_layer=FAILURE_LAYER_UNKNOWN,
            reusable_facts=(),
            risk_warnings=(),
            recommended_checks=(),
            forbidden_inferences=(
                _fact(
                    "incompatible target constraints: the episode must "
                    "not influence this task in any direction",
                    f"{episode.episode_id}:constraint conflict "
                    f"[{match.reason}]",
                ),
            ),
            evaluated_at=_utc_now(),
            detail={"rejection": match.reason},
        )
    if match.relevance == EPISODE_INSUFFICIENT_EVIDENCE or match.match_level not in (
        EPISODE_MATCH_COMPUTABLE,
        EPISODE_MATCH_PARTIAL,
    ):
        return ApplicabilityEvaluation(
            episode_id=episode.episode_id,
            outcome=episode.outcome,
            applicability=APPLICABILITY_UNKNOWN,
            failure_layer=FAILURE_LAYER_UNKNOWN,
            reusable_facts=(),
            risk_warnings=(),
            recommended_checks=(
                _fact(
                    "insufficient scene evidence to compare; collect "
                    "current-scene geometry before consulting history",
                    f"{episode.episode_id}:match={match.match_level}",
                ),
            ),
            forbidden_inferences=(
                _fact(
                    "an unmatched episode must not be used to fill "
                    "missing current evidence",
                    "WP2-02 rule: experience cannot substitute evidence",
                ),
            ),
            evaluated_at=_utc_now(),
            detail={"match_level": match.match_level},
        )
    if episode.outcome == EpisodeOutcome.SUCCESS:
        return _success_content(episode, match)
    if episode.outcome == EpisodeOutcome.FAILURE:
        return _failure_content(episode, match)
    return _incomplete_content(episode, match)
