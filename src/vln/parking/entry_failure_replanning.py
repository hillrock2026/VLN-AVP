"""CAP-SIM-LOOP-14-WP2-04: ENTRY-failure-aware offline replanning.

Rebuilds a real failed parking run, classifies the failure with the
production rules, retrieves relevant episodes and — only where the
existing safety semantics allow it — produces an offline replanning
proposal. The chain implemented here:

    real failure record
        -> production classification (reuse task_continuation)
        -> current-state admission (live inputs only)
        -> episode retrieval + applicability
        -> offline planning proposal (baseline vs memory-augmented)
        -> explicit execution authorization verdict

Hard rules:

* the failure classification reuses the production
  :func:`vln.skills.task_continuation.extract_safety_facts` /
  :func:`vln.skills.task_continuation.classify_stage_failure`. A Kernel
  rejection (``request_ok=false`` / ``kernel_execution_failed`` /
  context-revision-mismatch) stays in the production HARD_STOP family —
  it is never downgraded to a recoverable error just to demonstrate
  recovery;
* the recovery context's "current" vehicle state, session state and
  context revision come from live inputs only. An offline replay has no
  live inputs, so executable planning is refused with the exact missing
  evidence listed — a historical episode's initial pose is never
  presented as the current pose;
* nothing here creates a session, permit, HMAC or motion command. An
  offline proposal is labelled ``execution_authorized=false`` and
  ``parking_completed=false`` regardless of how good it looks;
* every artifact in the result is traceable to the original episode /
  run file it came from.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.memory.episode_retrieval import (
    EpisodeMatch,
    EpisodeRetrieval,
    EpisodeSceneQuery,
    retrieve_episodes,
)
from vln.memory.experience_applicability import (
    ApplicabilityEvaluation,
    classify_failure_layer,
    evaluate_experience_applicability,
)
from vln.memory.unified_episode import (
    UnifiedEpisode,
    build_unified_episode,
)
from vln.skills.task_continuation import (
    classify_stage_failure,
    extract_safety_facts,
)

__all__ = [
    "ENTRYFailureClass",
    "EntryFailureRecord",
    "EntryRecoveryPlan",
    "EntrySubstageFailureRecord",
    "RecoveryContext",
    "build_entry_phase_timeline",
    "build_recovery_context",
    "classify_entry_failure",
    "plan_entry_recovery",
    "reconstruct_entry_failure",
    "reconstruct_entry_substage_failure",
]

ENTRY_FAILURE_RECOVERABLE = "RECOVERABLE_STAGE_FAILURE"
ENTRY_FAILURE_PLANNING = "PLANNING_FAILURE"
ENTRY_FAILURE_EVIDENCE = "EVIDENCE_INSUFFICIENT"
ENTRY_FAILURE_HARD_STOP = "HARD_STOP"

#: Production failure class -> WP2 recovery taxonomy. The mapping is
#: deliberately conservative and mirrors the live orchestrator: hard
#: safety and authorization stay hard-stop; unknown stays hard-stop
#: (fail-closed), exactly like production.
_CLASS_TO_RECOVERY = {
    "HARD_SAFETY": ENTRY_FAILURE_HARD_STOP,
    "AUTHORIZATION": ENTRY_FAILURE_HARD_STOP,
    "UNKNOWN": ENTRY_FAILURE_HARD_STOP,
    "EVIDENCE": ENTRY_FAILURE_EVIDENCE,
    "PLANNING": ENTRY_FAILURE_PLANNING,
    "LOCAL_MOTION": ENTRY_FAILURE_RECOVERABLE,
}

_PLANNING_RESULT_READY = "READY"
_PLANNING_RESULT_DEFERRED = "DEFERRED"
_PLANNING_RESULT_REJECTED = "REJECTED"


class ENTRYFailureClass:
    RECOVERABLE = ENTRY_FAILURE_RECOVERABLE
    PLANNING = ENTRY_FAILURE_PLANNING
    EVIDENCE = ENTRY_FAILURE_EVIDENCE
    HARD_STOP = ENTRY_FAILURE_HARD_STOP
    ALL = frozenset(
        {RECOVERABLE, PLANNING, EVIDENCE, HARD_STOP}
    )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _mapping(value: Any) -> dict[str, Any]:
    return dict(value) if isinstance(value, Mapping) else {}


@dataclass(frozen=True)
class EntryFailureRecord:
    """The real failure, rebuilt from the run's own records."""

    episode_id: str
    failed_stage: Optional[str]
    failure_reason: Optional[str]
    production_failure_class: str
    safety_facts: Mapping[str, Any]
    kernel_rejection: Optional[Mapping[str, Any]]
    evidence_sources: tuple[Mapping[str, Any], ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "episode_id": self.episode_id,
            "failed_stage": self.failed_stage,
            "failure_reason": self.failure_reason,
            "production_failure_class": self.production_failure_class,
            "safety_facts": dict(self.safety_facts),
            "kernel_rejection": (
                None
                if self.kernel_rejection is None
                else dict(self.kernel_rejection)
            ),
            "evidence_sources": [
                dict(item) for item in self.evidence_sources
            ],
        }


def _kernel_rejection(result: Mapping[str, Any]) -> Optional[dict[str, Any]]:
    """The real Kernel rejection record, if the run's rounds carry one."""

    for section_name in ("entry_result", "entry", "approach"):
        section = result.get(section_name)
        if not isinstance(section, Mapping):
            continue
        rounds = section.get("rounds")
        if not isinstance(rounds, list):
            continue
        for index, record in enumerate(rounds):
            if not isinstance(record, Mapping):
                continue
            kernel = record.get("kernel")
            if not isinstance(kernel, Mapping):
                continue
            if kernel.get("request_ok") is False or (
                isinstance(kernel.get("error"), str)
                and kernel.get("error").strip()
            ):
                return {
                    "round": index,
                    "section": section_name,
                    "request_id": kernel.get("request_id"),
                    "intent_id": kernel.get("intent_id"),
                    "capability_id": kernel.get("capability_id"),
                    "request_ok": kernel.get("request_ok"),
                    "execution_status": kernel.get("execution_status"),
                    "error": kernel.get("error"),
                    "context_revision": kernel.get("context_revision"),
                }
    return None


def reconstruct_entry_failure(
    episode: UnifiedEpisode,
    result: Optional[Mapping[str, Any]] = None,
    *,
    result_path: Optional[str] = None,
) -> EntryFailureRecord:
    """Rebuild the real failure from the episode and its result record."""

    if result is None and result_path is not None:
        result = json.loads(Path(result_path).read_text(encoding="utf-8"))
    result = _mapping(result)
    stage = episode.failed_stage or ""
    reason = episode.failure_reason or ""
    kernel = _kernel_rejection(result)
    payloads: tuple[Mapping[str, Any], ...] = (result,)
    if kernel is not None:
        payloads = payloads + (kernel,)
    facts = extract_safety_facts(*payloads)
    production_class = classify_stage_failure(
        stage,
        reason=reason,
        verifier_safety=bool(facts.get("verifier_safety")),
        kernel_denied=bool(facts.get("kernel_denied")),
        collision=bool(facts.get("collision")),
        motion_unknown=bool(facts.get("kernel_unknown")),
    ).value
    sources: list[Mapping[str, Any]] = [
        {"source": "episode", "ref": f"{episode.episode_id}:failed_stage+failure_reason"}
    ]
    if result_path is not None:
        sources.append({"source": "run_result", "ref": result_path})
    if kernel is not None:
        sources.append(
            {
                "source": "kernel_round",
                "ref": f"result.{kernel['section']}.rounds[{kernel['round']}].kernel",
            }
        )
    return EntryFailureRecord(
        episode_id=episode.episode_id,
        failed_stage=episode.failed_stage,
        failure_reason=episode.failure_reason,
        production_failure_class=production_class,
        safety_facts={
            key: facts[key]
            for key in (
                "collision",
                "kernel_denied",
                "kernel_failed",
                "kernel_request_failed",
                "kernel_unknown",
                "verifier_safety",
                "operator_abort",
            )
        },
        kernel_rejection=kernel,
        evidence_sources=tuple(sources),
    )


def classify_entry_failure(record: EntryFailureRecord) -> str:
    """Map the production classification onto the recovery taxonomy.

    Follows the existing rules exactly: a real Kernel rejection
    (``request_ok=false`` with a context-revision error) is production
    AUTHORIZATION/HARD_SAFETY and therefore HARD_STOP here. It is never
    downgraded to demonstrate recovery.
    """

    return _CLASS_TO_RECOVERY.get(
        record.production_failure_class, ENTRY_FAILURE_HARD_STOP
    )


# --------------------------------------------------------------------------- #
# WP2-R2-FIX-01 (P1-A): Entry sub-stage failure identity
# --------------------------------------------------------------------------- #

_SUBSTAGE_VERIFIED = "ENTRY_SUBSTAGE_VERIFIED"
_SUBSTAGE_DEGRADED = "ENTRY_SUBSTAGE_DEGRADED"


@dataclass(frozen=True)
class EntrySubstageFailureRecord:
    """The Entry sub-stage's own planning failure, rebuilt from
    ``entry/result.json``.

    This is the preferred historical replay object (P1-A): the failure
    event, the classification, the replay pose and the scene inputs all
    come from the Entry sub-stage's own artifact, so the replay cannot
    accidentally splice the run-level SAFE_STOP, the pre-relocalization
    state and post-relocalization evidence into one fabricated object.
    Anything that cannot be proven to correspond to the sub-stage is
    recorded as an evidence gap and lowers the verification level.
    """

    stage: str
    status: Optional[str]
    failure_reason: Optional[str]
    production_failure_class: str
    safety_facts: Mapping[str, Any]
    kernel_rejection: Optional[Mapping[str, Any]]
    replay_pose: Optional[tuple[float, float, float]]
    pose_frame: Optional[int]
    phase_window: Mapping[str, Any]
    motion_facts: Mapping[str, Any]
    scene_evidence_provenance: Mapping[str, Any]
    evidence_gaps: tuple[str, ...]
    evidence_limitations: tuple[str, ...]
    verification_level: str
    provenance: Mapping[str, Any]

    @property
    def replay_pose_available(self) -> bool:
        return self.replay_pose is not None

    def as_failure_record(self) -> EntryFailureRecord:
        """The sub-stage record as the plan's failure record."""

        return EntryFailureRecord(
            episode_id=str(self.provenance.get("episode_id") or "unknown"),
            failed_stage=self.stage,
            failure_reason=self.failure_reason,
            production_failure_class=self.production_failure_class,
            safety_facts=dict(self.safety_facts),
            kernel_rejection=(
                None
                if self.kernel_rejection is None
                else dict(self.kernel_rejection)
            ),
            evidence_sources=(
                {
                    "source": "entry_substage_result",
                    "ref": str(
                        self.provenance.get("entry_result_path") or "entry/result.json"
                    ),
                },
            ),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "stage": self.stage,
            "status": self.status,
            "failure_reason": self.failure_reason,
            "production_failure_class": self.production_failure_class,
            "recovery_class": _CLASS_TO_RECOVERY.get(
                self.production_failure_class, ENTRY_FAILURE_HARD_STOP
            ),
            "safety_facts": dict(self.safety_facts),
            "kernel_rejection": (
                None
                if self.kernel_rejection is None
                else dict(self.kernel_rejection)
            ),
            "replay_pose": (
                None
                if self.replay_pose is None
                else [round(v, 6) for v in self.replay_pose]
            ),
            "pose_frame": self.pose_frame,
            "phase_window": dict(self.phase_window),
            "motion_facts": dict(self.motion_facts),
            "scene_evidence_provenance": dict(self.scene_evidence_provenance),
            "evidence_gaps": list(self.evidence_gaps),
            "evidence_limitations": list(self.evidence_limitations),
            "verification_level": self.verification_level,
            "provenance": dict(self.provenance),
        }


def _substage_pose(
    entry_result: Mapping[str, Any],
) -> tuple[Optional[tuple[float, float, float]], Optional[int], Optional[str]]:
    pose = entry_result.get("initial_state")
    field = "initial_state"
    if not isinstance(pose, Mapping):
        pose = entry_result.get("restored_pose")
        field = "restored_pose"
    if not isinstance(pose, Mapping):
        return None, None, None
    x = _number_or_none(pose.get("x"))
    y = _number_or_none(pose.get("y"))
    yaw = _number_or_none(pose.get("yaw_rad"))
    if yaw is None:
        yaw_deg = _number_or_none(pose.get("yaw_deg"))
        yaw = math.radians(yaw_deg) if yaw_deg is not None else None
    frame = pose.get("frame")
    frame = int(frame) if isinstance(frame, (int, float)) else None
    if x is None or y is None or yaw is None:
        return None, frame, field
    return (x, y, yaw), frame, field


def reconstruct_entry_substage_failure(
    entry_result: Mapping[str, Any],
    *,
    entry_result_path: Optional[str] = None,
    root_result: Optional[Mapping[str, Any]] = None,
    episode: Optional[UnifiedEpisode] = None,
) -> EntrySubstageFailureRecord:
    """Rebuild the Entry sub-stage failure from its own ``entry/result.json``.

    The classification is computed from the sub-stage's own status and
    error text with the production rules — it is never taken from the
    run-level SAFE_STOP record. The replay pose comes from the same
    artifact, cross-checked against the route the sub-stage itself
    built. Scene evidence correspondence is proven at artifact level;
    anything unprovable is recorded as a gap and lowers the
    verification level instead of being spliced from other phases.
    """

    entry_result = _mapping(entry_result)
    root_result = _mapping(root_result)
    status = entry_result.get("status")
    reason = entry_result.get("error")
    reason = reason if isinstance(reason, str) else None
    kernel = _kernel_rejection({"entry": entry_result})
    payloads: tuple[Mapping[str, Any], ...] = (entry_result,)
    if kernel is not None:
        payloads = payloads + (kernel,)
    facts = extract_safety_facts(*payloads)
    production_class = classify_stage_failure(
        "ENTRY",
        reason=reason or "",
        verifier_safety=bool(facts.get("verifier_safety")),
        kernel_denied=bool(facts.get("kernel_denied")),
        collision=bool(facts.get("collision")),
        motion_unknown=bool(facts.get("kernel_unknown")),
    ).value

    pose, frame, pose_field = _substage_pose(entry_result)
    route = entry_result.get("route")
    route = route if isinstance(route, Mapping) else {}
    route_start = route.get("start_pose")
    crosscheck: Optional[dict[str, Any]] = None
    if pose is not None and isinstance(route_start, Mapping):
        rx = _number_or_none(route_start.get("x"))
        ry = _number_or_none(route_start.get("y"))
        ryaw = _number_or_none(route_start.get("yaw_rad"))
        if ryaw is None:
            ryaw_deg = _number_or_none(route_start.get("yaw_deg"))
            ryaw = math.radians(ryaw_deg) if ryaw_deg is not None else None
        if None not in (rx, ry, ryaw):
            crosscheck = {
                "route_start_pose": [rx, ry, ryaw],
                "matches_replay_pose": (
                    abs(rx - pose[0]) <= 1e-3
                    and abs(ry - pose[1]) <= 1e-3
                    and abs(ryaw - pose[2]) <= 1e-6
                ),
            }

    obstacles = entry_result.get("obstacles")
    obstacles = obstacles if isinstance(obstacles, (list, tuple)) else []
    bay_polygon = route.get("bay_polygon")
    gaps: list[str] = []
    limitations: list[str] = []
    if pose is None:
        gaps.append("replay_pose_missing_from_entry_result")
    if crosscheck is not None and not crosscheck["matches_replay_pose"]:
        gaps.append("route_start_pose_disagrees_with_replay_pose")
    if not obstacles:
        gaps.append("obstacle_points_missing_from_entry_result")
    else:
        limitations.append(
            "obstacle_points carry no per-point capture frame/timestamp "
            "in entry/result.json (artifact-level correspondence only: "
            "they are the Entry sub-stage's own recorded audit input)"
        )
    if not bay_polygon:
        gaps.append("bay_polygon_missing_from_entry_result_route")
    steering = entry_result.get("steering_evidence")
    if isinstance(steering, Mapping) and steering.get("captured_at"):
        limitations.append(
            "steering_evidence captured_at "
            f"{steering['captured_at']} is not proven to lie inside the "
            "Entry sub-stage window; this replay's selector audit path "
            "(fixed/alternate selection, recover_from_rejection=False) "
            "consumes no steering evidence"
        )
    verification = (
        _SUBSTAGE_DEGRADED if gaps else _SUBSTAGE_VERIFIED
    )

    started = entry_result.get("started_utc")
    finished = entry_result.get("finished_utc")
    session_id = entry_result.get("session_id") or root_result.get("session_id")
    kernel_executions = entry_result.get("kernel_executions")
    return EntrySubstageFailureRecord(
        stage="ENTRY",
        status=status if isinstance(status, str) else None,
        failure_reason=reason,
        production_failure_class=production_class,
        safety_facts={
            key: facts[key]
            for key in (
                "collision",
                "kernel_denied",
                "kernel_failed",
                "kernel_request_failed",
                "kernel_unknown",
                "verifier_safety",
                "operator_abort",
            )
        },
        kernel_rejection=kernel,
        replay_pose=pose,
        pose_frame=frame,
        phase_window={
            "started_utc": started,
            "finished_utc": finished,
        },
        motion_facts={
            "kernel_executions": (
                int(kernel_executions)
                if isinstance(kernel_executions, (int, float))
                else None
            ),
            "entry_completed": bool(entry_result.get("entry_completed")),
            "substage_motion_executed": bool(
                isinstance(kernel_executions, (int, float))
                and kernel_executions > 0
            ),
        },
        scene_evidence_provenance={
            "artifact": "entry/result.json (the Entry sub-stage's own result)",
            "entry_status": status,
            "entry_task_id": entry_result.get("task_id"),
            "obstacle_point_count": len(obstacles),
            "obstacles_source": "entry_result.obstacles",
            "bay_polygon_source": "entry_result.route.bay_polygon",
            "tolerances_source": "entry_result.route.tolerances",
            "coordinate_frame": (
                route.get("coordinate_contract", {}).get("frame")
                if isinstance(route.get("coordinate_contract"), Mapping)
                else None
            ),
            "pose_source_field": pose_field,
            "route_start_pose_crosscheck": crosscheck,
        },
        evidence_gaps=tuple(gaps),
        evidence_limitations=tuple(limitations),
        verification_level=verification,
        provenance={
            "episode_id": None if episode is None else episode.episode_id,
            "run_result_path": (
                None if not root_result else "(root result supplied in memory)"
            ),
            "entry_result_path": entry_result_path,
            "session_id": session_id,
            "root_task_id": root_result.get("task_id"),
            "run_status": root_result.get("status"),
            "note": (
                "failure event, classification, replay pose and scene "
                "inputs all originate from the Entry sub-stage's own "
                "artifact; run-level records are kept for distinction "
                "only and are never spliced into this replay object"
            ),
        },
    )


def build_entry_phase_timeline(
    root_result: Mapping[str, Any],
    substage: EntrySubstageFailureRecord,
) -> dict[str, Any]:
    """The four-way phase distinction the replay report must keep.

    Distinguishes, from the run's own records: (1) the Entry sub-stage
    planning failure, (2) the whole run's SAFE_STOP outcome, (3) the
    pre-relocalization state and (4) the relocalization motion plus the
    post-relocalization state. A run that executed a real relocalization
    motion is never describable as a no-motion planning failure.
    """

    root_result = _mapping(root_result)
    restaging = root_result.get("entry_restaging")
    restaging = restaging if isinstance(restaging, Mapping) else {}
    recovery = restaging.get("recovery")
    recovery = recovery if isinstance(recovery, Mapping) else {}
    initial = restaging.get("initial")
    initial = initial if isinstance(initial, Mapping) else {}
    endpoint = recovery.get("endpoint")
    endpoint = endpoint if isinstance(endpoint, Mapping) else {}
    post_feasibility = recovery.get("entry_feasibility_after_reposition")
    post_feasibility = (
        post_feasibility if isinstance(post_feasibility, Mapping) else {}
    )
    relocated_target = restaging.get("relocated_alignment_target")
    relocated_target = (
        relocated_target if isinstance(relocated_target, Mapping) else {}
    )
    motion_executed = bool(recovery.get("executed"))
    total_moved = _number_or_none(recovery.get("total_moved_m"))
    pre_state = (
        None
        if substage.replay_pose is None
        else {
            "pose": [round(v, 6) for v in substage.replay_pose],
            "frame": substage.pose_frame,
            "source": (
                "entry/result.json "
                f"{substage.scene_evidence_provenance.get('pose_source_field')}"
            ),
        }
    )
    endpoint_pose = endpoint.get("pose")
    endpoint_pose = endpoint_pose if isinstance(endpoint_pose, Mapping) else None
    return {
        "entry_substage_planning_failure": {
            "source": "entry/result.json",
            "status": substage.status,
            "failure_reason": substage.failure_reason,
            "production_failure_class": substage.production_failure_class,
            "recovery_class": _CLASS_TO_RECOVERY.get(
                substage.production_failure_class, ENTRY_FAILURE_HARD_STOP
            ),
            "substage_motion_executed": substage.motion_facts.get(
                "substage_motion_executed"
            ),
            "kernel_executions": substage.motion_facts.get("kernel_executions"),
            "pose_at_failure": pre_state,
            "verification_level": substage.verification_level,
        },
        "whole_run_outcome": {
            "source": "run root result.json",
            "status": root_result.get("status"),
            "error": root_result.get("error"),
            "entry_exit_code": root_result.get("entry_exit_code"),
            "distinct_from_substage_failure": True,
        },
        "pre_relocalization_state": pre_state,
        "relocalization_motion": {
            "executed": motion_executed,
            "total_moved_m": total_moved,
            "selected_staging_pose": (
                recovery.get("selected_staging") or {}
                if isinstance(recovery.get("selected_staging"), Mapping)
                else None
            ),
            "endpoint_pose": endpoint_pose,
            "relocated_alignment_target_reference_xy": relocated_target.get(
                "reference_xy"
            ),
            "source": (
                "root entry_restaging.recovery — a run-level recovery "
                "executed AFTER the Entry sub-stage planning failure"
            ),
        },
        "post_relocalization_state": {
            "pose": endpoint_pose,
            "entry_feasibility_ok": post_feasibility.get("ok"),
            "reasons": list(post_feasibility.get("reasons") or []),
        },
        "motion_summary": (
            (
                "the run-level restaging recovery executed a real "
                f"relocalization motion of {total_moved} m after the Entry "
                "sub-stage planning failure; this replay object is the "
                "pre-relocalization Entry sub-stage planning failure only, "
                "and the run is NOT a no-motion planning failure"
            )
            if motion_executed
            else (
                "no run-level relocalization motion was recorded; the "
                "Entry sub-stage planning failure stands alone"
            )
        ),
    }


@dataclass(frozen=True)
class RecoveryContext:
    """Post-failure state, live inputs only.

    Offline replay supplies no live inputs, so the live fields stay
    unavailable and executable planning is refused — the historical
    episode's poses are never presented as current state.
    """

    original_episode_id: str
    failed_stage: Optional[str]
    failure_reason: Optional[str]
    current_vehicle_state: Mapping[str, Any]
    current_scene_evidence: Mapping[str, Any]
    current_target: Mapping[str, Any]
    current_session_state: Mapping[str, Any]
    current_context_revision: Optional[int]
    hard_stop_state: Mapping[str, Any]
    scene_scope: str
    live_inputs_used: bool
    missing_live_evidence: tuple[str, ...]
    state_scope: str = "live_inputs"

    def to_dict(self) -> dict[str, Any]:
        return {
            "original_episode_id": self.original_episode_id,
            "failed_stage": self.failed_stage,
            "failure_reason": self.failure_reason,
            "current_vehicle_state": dict(self.current_vehicle_state),
            "current_scene_evidence": dict(self.current_scene_evidence),
            "current_target": dict(self.current_target),
            "current_session_state": dict(self.current_session_state),
            "current_context_revision": self.current_context_revision,
            "hard_stop_state": dict(self.hard_stop_state),
            "scene_scope": self.scene_scope,
            "live_inputs_used": self.live_inputs_used,
            "missing_live_evidence": list(self.missing_live_evidence),
            "state_scope": self.state_scope,
        }


def build_recovery_context(
    episode: UnifiedEpisode,
    *,
    live_vehicle_state: Optional[Mapping[str, Any]] = None,
    live_scene_evidence: Optional[Mapping[str, Any]] = None,
    live_target: Optional[Mapping[str, Any]] = None,
    live_session_state: Optional[Mapping[str, Any]] = None,
    live_context_revision: Optional[int] = None,
    state_scope: str = "live_inputs",
) -> RecoveryContext:
    if state_scope not in _STATE_SCOPES:
        raise ValueError(
            f"state_scope must be one of {_STATE_SCOPES}, got {state_scope!r}"
        )
    missing: list[str] = []
    if not isinstance(live_vehicle_state, Mapping) or not live_vehicle_state:
        missing.append("current_vehicle_state")
    if not isinstance(live_scene_evidence, Mapping) or not live_scene_evidence:
        missing.append("current_scene_evidence")
    if not isinstance(live_session_state, Mapping) or not live_session_state:
        missing.append("current_session_state")
    if live_context_revision is None:
        missing.append("current_context_revision")
    geometry = _mapping(episode.scene_features.get("geometry"))
    scene_scope = (
        "historical (episode-recorded geometry; NOT a live measurement)"
    )
    if state_scope == "historical_replay":
        scene_scope = (
            "historical_replay (episode-recorded geometry and explicitly "
            "labelled replay state; NOT live measurements)"
        )
    return RecoveryContext(
        original_episode_id=episode.episode_id,
        failed_stage=episode.failed_stage,
        failure_reason=episode.failure_reason,
        current_vehicle_state=_mapping(live_vehicle_state),
        current_scene_evidence=_mapping(live_scene_evidence),
        current_target=_mapping(live_target),
        current_session_state=_mapping(live_session_state),
        current_context_revision=live_context_revision,
        hard_stop_state={
            "hard_stop_active": False,
            "note": (
                "set by the classifier verdict in the recovery plan; "
                "offline replanning never clears a production hard stop"
            ),
        },
        scene_scope=scene_scope,
        live_inputs_used=not missing,
        missing_live_evidence=tuple(missing),
        state_scope=state_scope,
    )


@dataclass(frozen=True)
class EntryRecoveryPlan:
    """The full, traceable offline recovery-planning outcome."""

    failure_record: EntryFailureRecord
    failure_class: str
    failure_layer: str
    recovery_context: RecoveryContext
    retrieval: Mapping[str, Any]
    applicability: tuple[Mapping[str, Any], ...]
    planning_result: str
    execution_authorized: bool
    parking_completed: bool
    proposal: Mapping[str, Any]
    decision_reason: str
    traceability: Mapping[str, Any]
    substage_failure: Optional[Mapping[str, Any]] = None
    phase_timeline: Mapping[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": "vln.parking.entry_failure_recovery.v1",
            "failure_record": self.failure_record.to_dict(),
            "failure_class": self.failure_class,
            "failure_layer": self.failure_layer,
            "recovery_context": self.recovery_context.to_dict(),
            "retrieval": dict(self.retrieval),
            "applicability": [dict(item) for item in self.applicability],
            "planning_result": self.planning_result,
            "execution_authorized": self.execution_authorized,
            "parking_completed": self.parking_completed,
            "proposal": dict(self.proposal),
            "decision_reason": self.decision_reason,
            "traceability": dict(self.traceability),
            "substage_failure": (
                None
                if self.substage_failure is None
                else dict(self.substage_failure)
            ),
            "phase_timeline": dict(self.phase_timeline),
        }


def plan_entry_recovery(
    episode: UnifiedEpisode,
    *,
    library: Iterable[UnifiedEpisode],
    result: Optional[Mapping[str, Any]] = None,
    result_path: Optional[str] = None,
    live_vehicle_state: Optional[Mapping[str, Any]] = None,
    live_scene_evidence: Optional[Mapping[str, Any]] = None,
    live_target: Optional[Mapping[str, Any]] = None,
    live_session_state: Optional[Mapping[str, Any]] = None,
    live_context_revision: Optional[int] = None,
    scene_inputs: Optional[Mapping[str, Any]] = None,
    experience_preference: Optional[Any] = None,
    experience_episode_ids: Sequence[str] = (),
    max_selector_invocations: int = 12,
    stop_after_feasible: int = 4,
    entry_failure: Optional[EntrySubstageFailureRecord] = None,
    state_scope: str = "live_inputs",
) -> EntryRecoveryPlan:
    """Diagnose one real failed episode and produce the offline plan.

    ``entry_failure`` (P1-A) makes the Entry sub-stage's own failure the
    replay object: its classification replaces the run-level one, and
    the phase timeline keeps the sub-stage failure, the whole-run
    SAFE_STOP, the pre-relocalization state and the post-relocalization
    state distinct. ``state_scope`` (historical/live isolation) is an
    explicit caller decision — it is never derived from a ``source``
    string prefix inside the state payloads.
    """

    if state_scope not in _STATE_SCOPES:
        raise ValueError(
            f"state_scope must be one of {_STATE_SCOPES}, got {state_scope!r}"
        )
    if entry_failure is not None:
        record = entry_failure.as_failure_record()
        phase_timeline: Mapping[str, Any] = {}
        if result is not None or result_path is not None:
            root = result
            if root is None and result_path is not None:
                root = json.loads(
                    Path(result_path).read_text(encoding="utf-8")
                )
            phase_timeline = build_entry_phase_timeline(
                root or {}, entry_failure
            )
    else:
        record = reconstruct_entry_failure(
            episode, result=result, result_path=result_path
        )
        phase_timeline = {}
    failure_class = classify_entry_failure(record)
    failure_layer = classify_failure_layer(episode)
    context = build_recovery_context(
        episode,
        live_vehicle_state=live_vehicle_state,
        live_scene_evidence=live_scene_evidence,
        live_target=live_target,
        live_session_state=live_session_state,
        live_context_revision=live_context_revision,
        state_scope=state_scope,
    )

    # Retrieval runs on the episode's own recorded scene (clearly labelled
    # historical scope). It informs the offline proposal only.
    query = EpisodeSceneQuery.from_episode(episode)
    retrieval = retrieve_episodes(query, library)
    applicability = tuple(
        evaluate_experience_applicability(match, query).to_dict()
        for match in retrieval.matches
    )

    if failure_class == ENTRY_FAILURE_HARD_STOP:
        planning_result = _PLANNING_RESULT_REJECTED
        reason = (
            "production classification "
            f"{record.production_failure_class} keeps this failure in the "
            "HARD_STOP family (real Kernel rejection / hard safety / "
            "unclassified). Existing safety semantics forbid executable "
            "recovery; only read-only diagnosis and this offline record "
            "are produced. The old session context, permits and HMACs "
            "are not reusable."
        )
        proposal: dict[str, Any] = {
            "kind": "offline_diagnostic_only",
            "recommended_checks": [
                item
                for evaluation in applicability
                for item in evaluation.get("recommended_checks", [])
            ],
            "authorization_preconditions": [
                "a fresh Agent-Kernel session context must be acquired "
                "through the normal session path before any future motion",
                "the previously rejected request's authorization context "
                "must never be reused or replayed",
            ],
        }
    elif not context.live_inputs_used:
        planning_result = _PLANNING_RESULT_DEFERRED
        reason = (
            "failure class "
            f"{failure_class} is recoverable in principle, but current "
            "state evidence is insufficient: missing "
            + ", ".join(context.missing_live_evidence)
            + ". Executable replanning is refused; the historical "
            "episode's poses are not a substitute for a live measurement."
        )
        proposal = {
            "kind": "deferred_missing_live_state",
            "required_live_evidence": list(context.missing_live_evidence),
        }
    elif scene_inputs is None:
        planning_result = _PLANNING_RESULT_DEFERRED
        reason = (
            "failure class "
            f"{failure_class} with live state, but the scene inputs "
            "needed for a production replanning proposal (bay polygon, "
            "footprint, obstacle points, start pose) were not supplied; "
            "a text-only proposal is not acceptable."
        )
        proposal = {
            "kind": "deferred_missing_scene_inputs",
            "required_inputs": [
                "start_pose",
                "bay_polygon",
                "footprint",
                "obstacle_points",
            ],
        }
    elif failure_class == ENTRY_FAILURE_EVIDENCE:
        # EVIDENCE-class failures never produce a READY proposal: the
        # production branch for evidence starvation is re-observation,
        # and a planning proposal generated from evidence-starved state
        # would carry executable semantics it cannot support.
        planning_result = _PLANNING_RESULT_DEFERRED
        reason = (
            "failure class EVIDENCE_INSUFFICIENT: the production branch "
            "for an evidence-class failure is re-observation and fresh "
            "evidence acquisition (REOBSERVE), not replanning. No "
            "planning proposal — least of all a READY one — is generated "
            "from evidence-starved state; reobserve first, then replan "
            "on fresh evidence."
        )
        proposal = {
            "kind": "deferred_evidence_refresh_required",
            "production_branch": "REOBSERVE",
            "required_before_replanning": [
                "fresh scene evidence acquisition (re-observation)",
                "fresh live vehicle state",
            ],
        }
    else:
        planning = build_entry_planning_proposal(
            task_id=episode.task_id,
            scene_inputs=scene_inputs,
            experience_preference=experience_preference,
            retrieved_episode_ids=experience_episode_ids,
            max_selector_invocations=int(max_selector_invocations),
            stop_after_feasible=int(stop_after_feasible),
            scene_scope=state_scope,
        )
        if planning.status == PROPOSAL_FEASIBLE:
            planning_result = _PLANNING_RESULT_READY
            reason = (
                "failure class "
                f"{failure_class} with complete state: a production "
                "Entry planning proposal was generated and validated by "
                "the real production selector over a diverse candidate "
                f"family (recovery scope: {planning.recovery_scope}). "
                "It is a planning artifact only — execution still "
                "requires a fresh live measurement and the normal "
                "Kernel authorization path."
            )
        else:
            planning_result = _PLANNING_RESULT_REJECTED
            reason = (
                "failure class "
                f"{failure_class} with complete state, but the diverse "
                "replanning candidate family produced no feasible "
                "candidate under the unchanged production constraints; "
                "the per-candidate rejection reasons are preserved."
            )
        proposal = planning.to_dict()

    traceability: dict[str, Any] = {
        "original_episode_id": episode.episode_id,
        "retrieved_episode_ids": [
            match.episode_id for match in retrieval.matches
        ],
        "result_path": result_path,
        "offline_only": True,
        "failure_event_source": (
            "entry_substage_result" if entry_failure is not None else "run_result"
        ),
        "state_scope": state_scope,
    }
    if entry_failure is not None:
        traceability["entry_substage_result_path"] = (
            entry_failure.provenance.get("entry_result_path")
        )

    return EntryRecoveryPlan(
        failure_record=record,
        failure_class=failure_class,
        failure_layer=failure_layer,
        recovery_context=context,
        retrieval=retrieval.to_metadata(),
        applicability=applicability,
        planning_result=planning_result,
        execution_authorized=False,
        parking_completed=False,
        proposal=proposal,
        decision_reason=reason,
        traceability=traceability,
        substage_failure=(
            None if entry_failure is None else entry_failure.to_dict()
        ),
        phase_timeline=phase_timeline,
    )


# --------------------------------------------------------------------------- #
# WP2-R2: production entry planning proposal
# --------------------------------------------------------------------------- #

#: The real production staging-search family the failed run exhausted,
#: read from the ``vln.parking.entry_restaging`` constants (fine lateral /
#: longitudinal grid, extended heading band bounded by the Entry
#: start-compatibility limit) plus the published selector-invocation bound.
#: The replay family below deliberately extends beyond it on every axis so
#: a rerun cannot degenerate into resubmitting the exhausted family.


def _original_staging_family() -> dict[str, Any]:
    from vln.parking.entry_restaging import (
        ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG,
        ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
    )

    return {
        "lateral_offsets_m": list(ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M),
        "longitudinal_offsets_m": list(
            ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M
        ),
        "heading_offsets_deg": sorted(
            set(
                ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG
            ).union(ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG)
        ),
        "max_selector_invocations": int(
            ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
        ),
        "source": (
            "vln.parking.entry_restaging production constants "
            "(ENTRY_RESTAGING_FINE_* + EXTENDED_HEADING + "
            "ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS)"
        ),
    }


DIVERSITY_REPLAY_FAMILY = {
    "lateral_offsets_m": (0.0, -3.5, 3.5, -2.5, 2.5, -1.5, 1.5),
    "longitudinal_offsets_m": (0.0, 6.0, -1.5, 4.0),
    "heading_offsets_deg": (0.0, -10.0, 10.0),
}

#: The audited subset must cover these classes regardless of how early
#: feasible candidates appear: the original pose itself, lateral offsets
#: outside the exhausted original lateral range, longitudinal offsets
#: outside the original longitudinal range, and heading variations
#: outside the original heading band.
REQUIRED_COVERAGE_CLASSES = (
    "original_pose",
    "lateral_offset_outside_original",
    "longitudinal_offset_outside_original",
    "heading_outside_original",
)

#: Only candidates actually submitted to the production selector count as
#: covered; generated-but-not-submitted candidates are listed with the
#: reason and never claimed as audited.
_COVERAGE_RULE = (
    "coverage counts only candidates actually submitted to the "
    "production selector; generated-but-not-submitted candidates are "
    "listed with their reason and never counted as covered"
)

PROPOSAL_FEASIBLE = "FEASIBLE_CANDIDATE_FOUND"
PROPOSAL_NO_FEASIBLE = "NO_FEASIBLE_CANDIDATE"
PROPOSAL_EVIDENCE_INSUFFICIENT = "EVIDENCE_INSUFFICIENT"

#: The bounded selector configuration every proposal candidate is audited
#: with. This is a PRE-SCREEN, not the production execution verdict: no
#: closed-loop steering evidence, no selector recovery families, no
#: alignment replan. Production execution readiness is decided only by
#: the live Entry/Restaging pipeline with its own evidence, gates and
#: Kernel authorization.
PRE_SCREEN_CONFIGURATION = {
    "selector_registry": "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS",
    "recover_from_rejection": False,
    "include_alignment_replan": False,
    "planning_only": False,
    "closed_loop_evidence": None,
    "evidence_level": (
        "PRE_SCREEN: bounded fixed/alternate production route audit at "
        "each candidate pose WITHOUT closed-loop evidence, without the "
        "selector's evidence-conditioned recovery families and without "
        "alignment replan; a pass here is NOT production execution "
        "readiness — that verdict belongs to the live Entry/Restaging "
        "pipeline"
    ),
}


def _number_or_none(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def scene_inputs_from_entry_result(
    entry_result: Mapping[str, Any],
) -> dict[str, Any]:
    """Replay scene inputs recovered from a run's own entry records.

    Only fields the run actually recorded are returned; nothing is
    defaulted, guessed or fabricated. The pose is the *historical*
    measured pose at the entry stage — the caller must label replay
    scope, it is never live state.
    """

    if not isinstance(entry_result, Mapping):
        return {}
    route = entry_result.get("route")
    route = route if isinstance(route, Mapping) else {}
    pose = entry_result.get("initial_state")
    if not isinstance(pose, Mapping):
        pose = entry_result.get("restored_pose")
    pose = pose if isinstance(pose, Mapping) else {}
    obstacles = entry_result.get("obstacles")
    obstacles = obstacles if isinstance(obstacles, (list, tuple)) else []
    bay_polygon = route.get("bay_polygon")
    bay_polygon = (
        bay_polygon if isinstance(bay_polygon, (list, tuple)) else None
    )
    footprint_meta = route.get("footprint")
    footprint_meta = (
        footprint_meta if isinstance(footprint_meta, Mapping) else None
    )
    tolerances_meta = route.get("tolerances")
    tolerances_meta = (
        tolerances_meta if isinstance(tolerances_meta, Mapping) else {}
    )
    inputs: dict[str, Any] = {
        "bay_id": route.get("bay_id"),
        "slot_node_id": route.get("slot_node_id"),
        "start_pose": None,
        "bay_polygon": bay_polygon,
        "footprint": dict(footprint_meta) if footprint_meta else None,
        "obstacle_points": [
            [float(p[0]), float(p[1])]
            for p in obstacles
            if isinstance(p, (list, tuple)) and len(p) >= 2
        ],
        "tolerances": dict(tolerances_meta),
        "coordinate_frame": (
            route.get("coordinate_contract", {}).get("frame")
            if isinstance(route.get("coordinate_contract"), Mapping)
            else None
        ),
        "pose_source": (
            "entry_result.initial_state|restored_pose (historical "
            "measurement)"
        ),
    }
    x = _number_or_none(pose.get("x"))
    y = _number_or_none(pose.get("y"))
    yaw = _number_or_none(pose.get("yaw_rad"))
    if yaw is None:
        yaw_deg = _number_or_none(pose.get("yaw_deg"))
        yaw = math.radians(yaw_deg) if yaw_deg is not None else None
    if x is not None and y is not None and yaw is not None:
        inputs["start_pose"] = (x, y, yaw)
    inputs["provenance"] = {
        "artifact": "entry/result.json (the Entry sub-stage's own result)",
        "entry_status": entry_result.get("status"),
        "entry_task_id": entry_result.get("task_id"),
        "phase_window": {
            "started_utc": entry_result.get("started_utc"),
            "finished_utc": entry_result.get("finished_utc"),
        },
        "pose_source_field": (
            "initial_state" if "initial_state" in entry_result else "restored_pose"
        ),
        "pose_frame": (
            pose.get("frame")
            if isinstance(pose.get("frame"), (int, float))
            else None
        ),
        "route_start_pose_crosscheck": _route_start_pose_crosscheck(
            pose, route
        ),
        "obstacle_points": {
            "count": len(inputs["obstacle_points"]),
            "source": (
                "entry_result.obstacles (the Entry sub-stage's own "
                "recorded audit input; no per-point capture frame)"
            ),
        },
        "bay_polygon": {"source": "entry_result.route.bay_polygon"},
        "tolerances": {"source": "entry_result.route.tolerances"},
    }
    return inputs


def _route_start_pose_crosscheck(
    pose: Mapping[str, Any],
    route: Mapping[str, Any],
) -> Optional[dict[str, Any]]:
    route_start = route.get("start_pose")
    if not isinstance(route_start, Mapping):
        return None
    rx = _number_or_none(route_start.get("x"))
    ry = _number_or_none(route_start.get("y"))
    ryaw = _number_or_none(route_start.get("yaw_rad"))
    if ryaw is None:
        ryaw_deg = _number_or_none(route_start.get("yaw_deg"))
        ryaw = math.radians(ryaw_deg) if ryaw_deg is not None else None
    px = _number_or_none(pose.get("x"))
    py = _number_or_none(pose.get("y"))
    pyaw = _number_or_none(pose.get("yaw_rad"))
    if pyaw is None:
        pyaw_deg = _number_or_none(pose.get("yaw_deg"))
        pyaw = math.radians(pyaw_deg) if pyaw_deg is not None else None
    if None in (rx, ry, ryaw, px, py, pyaw):
        return None
    return {
        "route_start_pose": [rx, ry, ryaw],
        "matches_scene_pose": (
            abs(rx - px) <= 1e-3
            and abs(ry - py) <= 1e-3
            and abs(ryaw - pyaw) <= 1e-6
        ),
    }


def _pose_grid(
    reference: Sequence[float],
    lateral_offsets: Sequence[float],
    longitudinal_offsets: Sequence[float],
    heading_offsets_deg: Sequence[float],
) -> list[tuple[float, float, float, dict[str, Any]]]:
    """Offset-grid candidate poses in the reference heading frame."""

    x, y, yaw = float(reference[0]), float(reference[1]), float(reference[2])
    forward = (math.cos(yaw), math.sin(yaw))
    left = (-math.sin(yaw), math.cos(yaw))
    poses = []
    for lateral in lateral_offsets:
        for longitudinal in longitudinal_offsets:
            for heading_deg in heading_offsets_deg:
                pose = (
                    x + forward[0] * longitudinal + left[0] * lateral,
                    y + forward[1] * longitudinal + left[1] * lateral,
                    yaw + math.radians(heading_deg),
                )
                poses.append(
                    (
                        pose[0],
                        pose[1],
                        pose[2],
                        {
                            "lateral_m": float(lateral),
                            "longitudinal_m": float(longitudinal),
                            "heading_deg": float(heading_deg),
                        },
                    )
                )
    return poses


def _candidate_coverage(
    offsets: Mapping[str, float],
    original_family: Mapping[str, Any],
) -> dict[str, Any]:
    """Classify one offset tuple against the exhausted original family."""

    lateral = float(offsets["lateral_m"])
    longitudinal = float(offsets["longitudinal_m"])
    heading = float(offsets["heading_deg"])
    original_lateral = [float(v) for v in original_family["lateral_offsets_m"]]
    original_longitudinal = [
        float(v) for v in original_family["longitudinal_offsets_m"]
    ]
    original_heading = [float(v) for v in original_family["heading_offsets_deg"]]
    lateral_outside = abs(lateral) > max(abs(v) for v in original_lateral) + 1e-9
    longitudinal_outside = (
        longitudinal > max(original_longitudinal) + 1e-9
        or longitudinal < min(original_longitudinal) - 1e-9
    )
    heading_outside = not any(
        abs(heading - value) <= 1e-9 for value in original_heading
    )
    axes_varied = (
        int(abs(lateral) > 1e-9)
        + int(abs(longitudinal) > 1e-9)
        + int(abs(heading) > 1e-9)
    )
    return {
        "original_pose": axes_varied == 0,
        "axes_varied": axes_varied,
        "lateral_offset_outside_original": lateral_outside,
        "longitudinal_offset_outside_original": longitudinal_outside,
        "heading_outside_original": heading_outside,
        "outside_axes_count": (
            int(lateral_outside) + int(longitudinal_outside) + int(heading_outside)
        ),
        # Core candidates (the original pose plus single-axis deviations)
        # are always submitted first regardless of how early feasible
        # candidates appear, so the audited set can never lose axis
        # coverage to the feasibility stop rule.
        "core": axes_varied <= 1,
    }


def _coverage_ordered_grid(
    reference: Sequence[float],
    lateral_offsets: Sequence[float],
    longitudinal_offsets: Sequence[float],
    heading_offsets_deg: Sequence[float],
    original_family: Mapping[str, Any],
) -> list[dict[str, Any]]:
    """Full offset grid, ordered so truncation stays representative.

    Order: the original pose first, then single-axis deviations (outside-
    original offsets first), then multi-axis combinations. With the
    default replay family this puts exactly the twelve core candidates
    (original + 6 lateral + 3 longitudinal + 2 heading deviations) ahead
    of every combined pose, so a 12-invocation cap audits one clean
    deviation per axis instead of twelve near-duplicates of the original.
    """

    poses = _pose_grid(
        reference, lateral_offsets, longitudinal_offsets, heading_offsets_deg
    )
    records: list[dict[str, Any]] = []
    for px, py, pyaw, offsets in poses:
        coverage = _candidate_coverage(offsets, original_family)
        records.append(
            {
                "pose": (px, py, pyaw),
                "offsets": dict(offsets),
                "coverage": coverage,
            }
        )
    records.sort(
        key=lambda item: (
            item["coverage"]["axes_varied"],
            -item["coverage"]["outside_axes_count"],
            abs(item["offsets"]["lateral_m"]),
            abs(item["offsets"]["longitudinal_m"]),
            abs(item["offsets"]["heading_deg"]),
            item["offsets"]["lateral_m"],
            item["offsets"]["longitudinal_m"],
            item["offsets"]["heading_deg"],
        )
    )
    for index, item in enumerate(records):
        offsets = item["offsets"]
        item["candidate_id"] = (
            f"REPLAY_l{offsets['lateral_m']:+.1f}_"
            f"d{offsets['longitudinal_m']:+.1f}_"
            f"h{offsets['heading_deg']:+.0f}"
        )
        item["index"] = index
    return records


#: Explicit, validated state-scope tokens. Historical/live isolation is
#: made by this explicit caller-side parameter — never by re-deriving the
#: scope from a ``source`` string prefix inside the state payload itself.
_STATE_SCOPES = ("live_inputs", "historical_replay")


@dataclass(frozen=True)
class EntryPlanningProposal:
    """A genuine production Entry planning proposal.

    Built by running the *real* production Entry-route selector on a
    diverse candidate family; feasible candidates carry the actual
    audited route. ``execution_authorized`` is False by construction —
    a planning proposal is never an execution authorization.

    P1-B lifecycle discipline: every generated candidate is listed with
    its coordinates and its coverage class, and only candidates actually
    submitted to the production selector count towards coverage. The
    five lifecycle stages — generated, submitted to the selector, audit
    returned, hard constraints passed, finally selected — are counted
    separately and never conflated. ``recovery_scope`` keeps the claim
    honest: when only the original pose passes the audit, the proposal
    demonstrates route re-selection at the same pose, not a new pose
    recovery opportunity.
    """

    status: str
    task_id: str
    scene_scope: str
    scene_inputs: Mapping[str, Any]
    diversity: Mapping[str, Any]
    candidates: tuple[Mapping[str, Any], ...]
    generated_candidates: tuple[Mapping[str, Any], ...]
    coverage_report: Mapping[str, Any]
    candidate_lifecycle: Mapping[str, Any]
    recovery_scope: str
    selected: Optional[Mapping[str, Any]]
    selector_invocations: tuple[Mapping[str, Any], ...]
    experience: Mapping[str, Any]
    execution_authorized: bool
    created_at: str
    pre_screen_configuration: Mapping[str, Any] = field(
        default_factory=lambda: dict(PRE_SCREEN_CONFIGURATION)
    )

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": "vln.parking.entry_planning_proposal.v1",
            "status": self.status,
            "task_id": self.task_id,
            "scene_scope": self.scene_scope,
            "scene_inputs": dict(self.scene_inputs),
            "pre_screen_configuration": dict(self.pre_screen_configuration),
            "diversity": dict(self.diversity),
            "candidates": [dict(item) for item in self.candidates],
            "generated_candidates": [
                dict(item) for item in self.generated_candidates
            ],
            "coverage_report": dict(self.coverage_report),
            "candidate_lifecycle": dict(self.candidate_lifecycle),
            "recovery_scope": self.recovery_scope,
            "selected": None if self.selected is None else dict(self.selected),
            "selector_invocations": [
                dict(item) for item in self.selector_invocations
            ],
            "experience": dict(self.experience),
            "execution_authorized": self.execution_authorized,
            "created_at": self.created_at,
        }


def build_entry_planning_proposal(
    *,
    task_id: str,
    scene_inputs: Mapping[str, Any],
    experience_preference: Optional[Any] = None,
    retrieved_episode_ids: Sequence[str] = (),
    scene_scope: str = "historical_replay",
    lateral_offsets: Sequence[float] = DIVERSITY_REPLAY_FAMILY[
        "lateral_offsets_m"
    ],
    longitudinal_offsets: Sequence[float] = DIVERSITY_REPLAY_FAMILY[
        "longitudinal_offsets_m"
    ],
    heading_offsets_deg: Sequence[float] = DIVERSITY_REPLAY_FAMILY[
        "heading_offsets_deg"
    ],
    max_selector_invocations: int = 12,
    stop_after_feasible: int = 4,
    deadline_utc: Optional[datetime] = None,
) -> EntryPlanningProposal:
    """Generate and validate a diverse Entry candidate family offline.

    Every *submitted* candidate pose goes through a bounded PRE-SCREEN
    of the real production ``ENTRY_ROUTE_SELECTORS`` selector (fixed /
    alternate route selection with the audit the Alignment feasibility
    path uses): ``recover_from_rejection=False``,
    ``include_alignment_replan=False`` and no closed-loop steering
    evidence. No threshold is relaxed; infeasible candidates keep their
    real rejection reasons. A pre-screen pass is evidence about the
    candidate pose, NOT a production ``execution_ready`` verdict —
    production execution readiness is decided only by the live
    Entry/Restaging pipeline with live evidence and Kernel
    authorization.

    Submission discipline (P1-B): the coverage core — the original pose
    plus every single-axis deviation — is always submitted first and is
    exempt from the ``stop_after_feasible`` early stop, so the audited
    set provably covers the original pose, lateral offsets beyond the
    exhausted original lateral range, longitudinal offsets beyond the
    original longitudinal range and heading variations beyond the
    original band. Only extension (multi-axis) candidates are subject
    to the feasibility stop, the invocation cap and the ``deadline_utc``
    time budget. Generated-but-not-submitted candidates are listed with
    the reason and never counted as covered.

    Feasible candidates are ordered safety-first, and the supplied
    experience preference may reorder them only inside safety bands.
    """

    if scene_scope not in _STATE_SCOPES:
        raise ValueError(
            f"scene_scope must be one of {_STATE_SCOPES}, got {scene_scope!r}"
        )

    from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
    from vln.carla.experience_preference import (
        apply_experience_preference,
    )
    from vln.parking.entry import EntryBudget, EntryTolerances

    original_family = _original_staging_family()
    start_pose = scene_inputs.get("start_pose")
    bay_polygon = scene_inputs.get("bay_polygon")
    diversity: dict[str, Any] = {
        "lateral_offsets_m": list(lateral_offsets),
        "longitudinal_offsets_m": list(longitudinal_offsets),
        "heading_offsets_deg": list(heading_offsets_deg),
        "relation_to_original_family": (
            "extends beyond the exhausted production staging family on "
            "every axis (see coverage_report.original_staging_family for "
            "the real production bounds)"
        ),
        "original_staging_family": dict(original_family),
    }
    if (
        not isinstance(start_pose, (list, tuple))
        or len(start_pose) < 3
        or not isinstance(bay_polygon, (list, tuple))
        or not bay_polygon
    ):
        return EntryPlanningProposal(
            status=PROPOSAL_EVIDENCE_INSUFFICIENT,
            task_id=task_id,
            scene_scope=scene_scope,
            scene_inputs=dict(scene_inputs),
            diversity=diversity,
            candidates=(),
            generated_candidates=(),
            pre_screen_configuration=dict(PRE_SCREEN_CONFIGURATION),
            coverage_report={
                "required_classes": {},
                "all_required_classes_covered_by_submitted": False,
                "rule": _COVERAGE_RULE,
                "note": "no candidate was generated: scene inputs incomplete",
            },
            candidate_lifecycle={
                "generated": 0,
                "submitted_to_selector": 0,
                "selector_audit_returned": 0,
                "hard_constraint_passed": 0,
                "selected_candidate_id": None,
                "not_submitted": [],
                "selector_elapsed_s": 0.0,
                "pre_screen_only": True,
            },
            recovery_scope="NONE",
            selected=None,
            selector_invocations=(),
            experience={},
            execution_authorized=False,
            created_at=_utc_now(),
        )

    selector = ENTRY_ROUTE_SELECTORS.get(
        (str(scene_inputs.get("bay_id")), str(scene_inputs.get("slot_node_id")))
    )
    if selector is None:
        raise ValueError(
            "no production Entry route selector for "
            f"({scene_inputs.get('bay_id')!r}, "
            f"{scene_inputs.get('slot_node_id')!r})"
        )

    tolerances = EntryTolerances()
    recorded = scene_inputs.get("tolerances") or {}
    if isinstance(recorded, Mapping):
        overrides = {
            key: float(recorded[key])
            for key in (
                "position_m",
                "heading_deg",
                "boundary_clearance_m",
                "obstacle_clearance_m",
                "stop_speed_mps",
                "route_deviation_m",
            )
            if _number_or_none(recorded.get(key)) is not None
        }
        if overrides:
            tolerances = EntryTolerances(**overrides)
    budget = EntryBudget()
    obstacle_points = tuple(
        (float(p[0]), float(p[1]))
        for p in scene_inputs.get("obstacle_points") or ()
    )

    generated = _coverage_ordered_grid(
        start_pose,
        lateral_offsets,
        longitudinal_offsets,
        heading_offsets_deg,
        original_family,
    )
    generated_records: list[dict[str, Any]] = []
    candidates: list[dict[str, Any]] = []
    invocations: list[dict[str, Any]] = []
    feasible_seen = 0
    invocation_count = 0
    stop_threshold = max(1, int(stop_after_feasible))
    cap = int(max_selector_invocations)
    for item in generated:
        px, py, pyaw = item["pose"]
        offsets = item["offsets"]
        coverage = item["coverage"]
        candidate_id = item["candidate_id"]
        generated_entry: dict[str, Any] = {
            "candidate_id": candidate_id,
            "index": item["index"],
            "pose": [round(px, 4), round(py, 4), round(pyaw, 6)],
            "offsets": dict(offsets),
            "coverage": dict(coverage),
            "submitted_to_selector": False,
        }
        generated_records.append(generated_entry)
        if invocation_count >= cap:
            generated_entry["not_submitted_reason"] = (
                "selector_invocation_cap_reached"
            )
            continue
        if not coverage["core"] and feasible_seen >= stop_threshold:
            generated_entry["not_submitted_reason"] = (
                "extension_stopped_after_feasible"
            )
            continue
        if (
            deadline_utc is not None
            and datetime.now(timezone.utc) >= deadline_utc
        ):
            generated_entry["not_submitted_reason"] = "time_budget_exhausted"
            continue
        invocation_count += 1
        generated_entry["submitted_to_selector"] = True
        record: dict[str, Any] = {
            "candidate_id": candidate_id,
            "index": item["index"],
            "pose": generated_entry["pose"],
            "offsets": dict(offsets),
            "coverage": dict(coverage),
            "execution_ready": False,
            "selector_audit_returned": False,
            "hard_constraint_pass": False,
            "evidence_level": "PRE_SCREEN",
        }
        invocation = {
            "invocation_index": invocation_count,
            "candidate_id": candidate_id,
            "task_id": task_id,
            "start_pose": record["pose"],
            "obstacle_point_count": len(obstacle_points),
            "audit_evidence_level": "PRE_SCREEN",
        }
        invocation_started = time.monotonic()
        try:
            # recover_from_rejection stays False in replay: the selector's
            # internal evidence-conditioned recovery families are the
            # >2-minutes-per-pose path and are bounded by production
            # budgets live; the fixed/alternate production selection and
            # its full audit (the same check the Alignment feasibility
            # path uses) runs unchanged for every candidate.
            route, audit = selector(
                task_id=task_id,
                actual_pose=(px, py, pyaw),
                obstacle_points=obstacle_points,
                tolerances=tolerances,
                budget=budget,
                recover_from_rejection=False,
                include_alignment_replan=False,
                planning_only=False,
            )
        except Exception as error:  # noqa: BLE001 - recorded, never hidden
            invocation.update(
                {"decision": "SELECTOR_ERROR", "error": f"{type(error).__name__}: {error}",
                 "elapsed_s": round(time.monotonic() - invocation_started, 3)}
            )
            invocations.append(invocation)
            record["qualification"] = {"error": f"{type(error).__name__}: {error}"}
            record["rejection_reasons"] = [f"selector_error:{type(error).__name__}"]
            candidates.append(record)
            continue
        audit = audit if isinstance(audit, Mapping) else {}
        selection = audit.get("candidate_selection")
        selection = selection if isinstance(selection, Mapping) else {}
        reachability = audit.get("reachability")
        reachability = reachability if isinstance(reachability, Mapping) else {}
        turn = audit.get("turn")
        turn = turn if isinstance(turn, Mapping) else {}
        execution_ready = bool(audit.get("execution_ready"))
        if deadline_utc is not None:
            # R2-4: the deadline is checked before AND after every
            # selector invocation; a post-call overrun is recorded on
            # the invocation and the next candidate is not submitted.
            invocation["deadline_exceeded_after"] = (
                datetime.now(timezone.utc) >= deadline_utc
            )
        record["selector_audit_returned"] = True
        record["execution_ready"] = execution_ready
        record["hard_constraint_pass"] = execution_ready
        if execution_ready:
            feasible_seen += 1
        record["qualification"] = {
            "selection_status": selection.get("status"),
            "selected_candidate_id": selection.get("selected_candidate_id"),
            "overall_reachability": reachability.get("overall_reachability"),
            "required_steer_deg": turn.get("max_required_steer_deg"),
            "min_obstacle_clearance_m": audit.get("min_obstacle_clearance_m"),
            "route_length_m": getattr(route, "length_m", None),
            "route_hash": getattr(route, "route_hash", None),
        }
        record["rejection_reasons"] = [
            str(item)
            for item in list(selection.get("reasons") or ())[:6]
        ] or (
            [] if execution_ready else ["execution_ready_false"]
        )
        invocation.update(
            {
                "decision": selection.get("status") or "UNKNOWN",
                "execution_ready": execution_ready,
                "overall_reachability": reachability.get("overall_reachability"),
                "required_steer_deg": turn.get("max_required_steer_deg"),
                "min_obstacle_clearance_m": audit.get("min_obstacle_clearance_m"),
                "elapsed_s": round(time.monotonic() - invocation_started, 3),
            }
        )
        invocations.append(invocation)
        candidates.append(record)

    feasible = [item for item in candidates if item["execution_ready"]]

    # Safety-first baseline order: obstacle clearance, then steer margin
    # (45 deg = MAX_STEER_EFF), then route length.
    def _safety_key(item: Mapping[str, Any]) -> tuple:
        qualification = item["qualification"]
        clearance = _number_or_none(
            qualification.get("min_obstacle_clearance_m")
        )
        steer = _number_or_none(qualification.get("required_steer_deg"))
        length = _number_or_none(qualification.get("route_length_m"))
        return (
            -(1e9 if clearance is None else clearance),
            -(1e9 if steer is None else 45.0 - steer),
            1e9 if length is None else length,
            item["candidate_id"],
        )

    feasible.sort(key=_safety_key)
    ranking_explanation: Mapping[str, Any] = {
        "baseline_order": [item["candidate_id"] for item in feasible],
        "policy": "hard feasibility (production selector) then "
        "safety-first ordering; experience reorders only inside "
        "safety-equivalence bands",
        "preference_applied": False,
    }
    selected = feasible[0] if feasible else None
    if feasible and experience_preference is not None and len(feasible) > 1:
        wrapped = [
            type(
                "_C",
                (),
                {
                    "candidate_id": item["candidate_id"],
                    "pose": tuple(item["pose"]),
                    "metrics": {
                        "worst_endpoint_preview_clearance_m": item[
                            "qualification"
                        ].get("min_obstacle_clearance_m"),
                        "worst_steer_margin_deg": (
                            None
                            if _number_or_none(
                                item["qualification"].get("required_steer_deg")
                            )
                            is None
                            else 45.0
                            - float(
                                item["qualification"]["required_steer_deg"]
                            )
                        ),
                    },
                },
            )()
            for item in feasible
        ]
        ordered, audit = apply_experience_preference(
            wrapped, experience_preference
        )
        original_by_id = {item["candidate_id"]: item for item in feasible}
        feasible = [original_by_id[c.candidate_id] for c in ordered]
        selected = feasible[0] if feasible else None
        ranking_explanation = {
            **ranking_explanation,
            "preference_applied": bool(audit.get("applied")),
            "augmented_order": [item["candidate_id"] for item in feasible],
            "preference_audit": dict(audit),
        }

    experience: dict[str, Any] = {
        "retrieved_episode_ids": list(retrieved_episode_ids),
        "ranking_explanation": dict(ranking_explanation),
        "note": (
            "FAILURE/INCOMPLETE experiences contribute checks and "
            "warnings only; only APPLICABLE SUCCESS episodes can create "
            "a positive pose preference"
        )
        if experience_preference is not None
        else "no experience preference supplied (baseline)",
    }

    # P1-B: explicit lifecycle and coverage accounting over what was
    # actually submitted, and an honest recovery claim. When only the
    # original pose passes the audit, the proposal demonstrates route
    # family replacement / route re-selection at the same pose — never
    # a new pose recovery opportunity.
    required_classes: dict[str, Any] = {}
    for class_name in REQUIRED_COVERAGE_CLASSES:
        members = [
            item
            for item in candidates
            if item["coverage"].get(class_name)
        ]
        required_classes[class_name] = {
            "submitted_candidate_ids": [item["candidate_id"] for item in members],
            "submitted_poses": [item["pose"] for item in members],
            "submitted_offsets": [item["offsets"] for item in members],
            "covered": bool(members),
        }
    coverage_report = {
        "original_staging_family": dict(original_family),
        "required_classes": required_classes,
        "all_required_classes_covered_by_submitted": all(
            info["covered"] for info in required_classes.values()
        ),
        "rule": _COVERAGE_RULE,
    }
    candidate_lifecycle = {
        "generated": len(generated_records),
        "submitted_to_selector": len(candidates),
        "selector_audit_returned": sum(
            1 for item in candidates if item["selector_audit_returned"]
        ),
        "hard_constraint_passed": sum(
            1 for item in candidates if item["hard_constraint_pass"]
        ),
        "selected_candidate_id": (
            None if selected is None else selected["candidate_id"]
        ),
        "selector_elapsed_s": round(
            sum(
                float(item.get("elapsed_s") or 0.0)
                for item in invocations
            ),
            3,
        ),
        "pre_screen_only": True,
        "not_submitted": [
            {
                "candidate_id": item["candidate_id"],
                "pose": item["pose"],
                "offsets": item["offsets"],
                "reason": item.get("not_submitted_reason"),
            }
            for item in generated_records
            if not item["submitted_to_selector"]
        ],
    }
    original_pose_feasible = any(
        item["coverage"]["original_pose"] for item in feasible
    )
    offset_pose_feasible = any(
        not item["coverage"]["original_pose"] for item in feasible
    )
    if not feasible:
        recovery_scope = "NONE"
    elif offset_pose_feasible:
        recovery_scope = "NEW_POSE_RECOVERY"
    else:
        recovery_scope = "ROUTE_RESELECTION_ONLY"

    return EntryPlanningProposal(
        status=PROPOSAL_FEASIBLE if feasible else PROPOSAL_NO_FEASIBLE,
        task_id=task_id,
        scene_scope=scene_scope,
        scene_inputs=dict(scene_inputs),
        pre_screen_configuration=dict(PRE_SCREEN_CONFIGURATION),
        diversity=diversity,
        candidates=tuple(candidates),
        generated_candidates=tuple(generated_records),
        coverage_report=coverage_report,
        candidate_lifecycle=candidate_lifecycle,
        recovery_scope=recovery_scope,
        selected=selected,
        selector_invocations=tuple(invocations),
        experience=experience,
        execution_authorized=False,
        created_at=_utc_now(),
    )
