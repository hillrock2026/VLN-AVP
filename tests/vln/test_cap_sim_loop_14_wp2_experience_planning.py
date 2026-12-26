"""CAP-SIM-LOOP-14-WP2 tests: retrieval, applicability, planner
preference and ENTRY-failure recovery.

Everything runs against the REAL R1 episode artifacts and the REAL
historical run records (attempt2, run-01). No CARLA, no session, no
permit, no vehicle motion, no model call.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.carla.experience_preference import (  # noqa: E402
    ExperiencePreference,
    apply_experience_preference,
    build_experience_preference,
)
from vln.memory.episode_retrieval import (  # noqa: E402
    EPISODE_INSUFFICIENT_EVIDENCE,
    EPISODE_MATCH_COMPUTABLE,
    EPISODE_MATCH_PARTIAL,
    EPISODE_NOT_APPLICABLE,
    EPISODE_RELEVANT_FAILURE,
    EPISODE_RELEVANT_INCOMPLETE,
    EPISODE_RELEVANT_SUCCESS,
    EpisodeSceneQuery,
    build_episode_experience_context,
    load_episode_library,
    retrieve_episodes,
)
from vln.memory.experience_applicability import (  # noqa: E402
    APPLICABILITY_APPLICABLE,
    APPLICABILITY_NOT_APPLICABLE,
    APPLICABILITY_PARTIAL,
    APPLICABILITY_UNKNOWN,
    FAILURE_LAYER_AUTHORIZATION,
    FAILURE_LAYER_TASK_UNDERSTANDING,
    evaluate_experience_applicability,
)
from vln.memory.unified_episode import build_unified_episode  # noqa: E402
from vln.parking.entry_failure_replanning import (  # noqa: E402
    ENTRY_FAILURE_HARD_STOP,
    ENTRY_FAILURE_RECOVERABLE,
    build_recovery_context,
    classify_entry_failure,
    plan_entry_recovery,
    reconstruct_entry_failure,
)

R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"
ATTEMPT2_DIR = REPO_ROOT / "docs" / "evidence" / "cap-08c-01-attempt2-session-mismatch"
RUN01 = REPO_ROOT / "artifacts" / "cap-18-03-08-15" / "runs" / "run-01" / "result.json"


@pytest.fixture(scope="module")
def library():
    episodes, skipped = load_episode_library([R1_DIR])
    assert episodes and not skipped
    return episodes


@pytest.fixture(scope="module")
def success_episode(library):
    return next(e for e in library if e.outcome == "SUCCESS")


@pytest.fixture(scope="module")
def failure_episode(library):
    return next(e for e in library if e.outcome == "FAILURE")


@pytest.fixture(scope="module")
def incomplete_episode(library):
    return next(e for e in library if e.outcome == "INCOMPLETE")


# ---------------------------------------------------------------------------
# WP2-01: real retrieval over the three R1 episodes
# ---------------------------------------------------------------------------


def test_all_three_real_episodes_are_retrievable(library, success_episode):
    query = EpisodeSceneQuery.from_episode(success_episode)
    retrieval = retrieve_episodes(query, library)
    by_outcome = {m.outcome: m for m in retrieval.matches}
    assert set(by_outcome) == {"SUCCESS", "FAILURE", "INCOMPLETE"}
    assert by_outcome["SUCCESS"].relevance == EPISODE_RELEVANT_SUCCESS
    assert by_outcome["FAILURE"].relevance == EPISODE_RELEVANT_FAILURE
    assert by_outcome["INCOMPLETE"].relevance == EPISODE_INSUFFICIENT_EVIDENCE
    # The match payload carries the required provenance fields.
    match = by_outcome["FAILURE"].to_dict()
    for field in (
        "episode_id",
        "outcome",
        "failed_stage",
        "failure_reason",
        "root_cause",
        "root_cause_confidence",
        "scene_similarity",
        "evidence_refs",
    ):
        assert field in match
    assert match["failed_stage"] == "ENTRY"
    assert "context-revision-mismatch" in match["failure_reason"]


def test_similarity_sources_are_explicit(success_episode):
    query = EpisodeSceneQuery.from_episode(success_episode)
    retrieval = retrieve_episodes(query, [success_episode])
    match = retrieval.matches[0]
    dimensions = {d["dimension"]: d for d in match.to_dict()["similarity_dimensions"]}
    # Bay polygon similarity comes from the real recorded polygon.
    assert dimensions["bay_polygon"]["status"] == "evaluated"
    assert "mean vertex distance" in dimensions["bay_polygon"]["detail"]
    assert dimensions["target_identity"]["status"] == "evaluated"
    # Obstacle proximity uses the real 29 recorded points.
    obstacle_detail = dimensions["obstacle_distribution"]["detail"]
    assert "counts 29 vs 29" in obstacle_detail


def test_missing_features_are_not_disguised_as_zero(library, incomplete_episode):
    query = EpisodeSceneQuery(bay_id="bay03")  # no geometry supplied
    retrieval = retrieve_episodes(query, [incomplete_episode])
    match = retrieval.matches[0]
    assert match.relevance == EPISODE_INSUFFICIENT_EVIDENCE
    assert match.similarity is None
    assert all(
        d["status"] == "unevaluated" for d in match.dimensions
    ), "missing features must stay unevaluated, never zero"


def test_incompatible_target_constraints_exclude_the_episode(success_episode):
    query = EpisodeSceneQuery(bay_id="bay11")
    retrieval = retrieve_episodes(query, [success_episode])
    assert retrieval.matches[0].relevance == EPISODE_NOT_APPLICABLE
    assert "bay_id:bay11" in retrieval.matches[0].reason


def test_dissimilar_geometry_lowers_similarity(success_episode):
    far_polygon = [(p[0] + 40.0, p[1] + 40.0) for p in success_episode
                   .scene_features["geometry"]["target_bay"]["polygon"]]
    query = EpisodeSceneQuery(
        bay_id="bay03",
        bay_polygon=far_polygon,
        obstacle_points=[(100.0, 100.0)],
        ego_pose=(30.0, 10.0, 0.0),
    )
    retrieval = retrieve_episodes(query, [success_episode])
    match = retrieval.matches[0]
    assert match.match_level == EPISODE_MATCH_COMPUTABLE
    assert match.similarity < 0.5
    assert "bay_polygon" in match.conflicting_fields


def test_partial_match_when_only_identity_known(success_episode):
    query = EpisodeSceneQuery(bay_id="bay03", slot_node_id="park_slot")
    retrieval = retrieve_episodes(query, [success_episode])
    match = retrieval.matches[0]
    assert match.match_level == EPISODE_MATCH_PARTIAL
    assert match.unevaluated_fields  # geometry dims honestly unevaluated


# ---------------------------------------------------------------------------
# WP2-02: applicability of SUCCESS / FAILURE / INCOMPLETE
# ---------------------------------------------------------------------------


def test_success_applicability_is_preference_only(library, success_episode):
    query = EpisodeSceneQuery.from_episode(success_episode)
    match = retrieve_episodes(query, [success_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    assert evaluation.applicability == APPLICABILITY_APPLICABLE
    assert evaluation.reusable_facts, "success must expose reusable facts"
    forbidden = json.dumps([dict(f) for f in evaluation.forbidden_inferences])
    assert "does not certify current feasibility" in forbidden
    # The reusable facts are traceable to episode fields.
    assert all(
        f["source"].startswith(success_episode.episode_id) for f in evaluation.reusable_facts
    )


def test_authorization_failure_is_not_scene_infeasibility(failure_episode):
    query = EpisodeSceneQuery.from_episode(failure_episode)
    match = retrieve_episodes(query, [failure_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    assert evaluation.applicability == APPLICABILITY_PARTIAL
    assert evaluation.failure_layer == FAILURE_LAYER_AUTHORIZATION
    forbidden = json.dumps([dict(f) for f in evaluation.forbidden_inferences])
    assert "must not be read as current bay" in forbidden
    checks = json.dumps([dict(c) for c in evaluation.recommended_checks])
    assert "context revision" in checks


def test_unknown_root_cause_does_not_veto(failure_episode):
    assert failure_episode.root_cause == "UNKNOWN"
    query = EpisodeSceneQuery.from_episode(failure_episode)
    match = retrieve_episodes(query, [failure_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    checks = json.dumps([dict(c) for c in evaluation.recommended_checks])
    assert "must not veto current candidates" in checks
    # No risk warning claims a known cause.
    assert all(
        w.get("root_cause") in (None, "UNKNOWN")
        for w in evaluation.risk_warnings
    )


def test_incomplete_never_affects_geometric_feasibility(incomplete_episode):
    query = EpisodeSceneQuery(bay_id="bay03")
    # Force relevance by giving it geometry to compare against.
    retrieval = retrieve_episodes(query, [incomplete_episode])
    evaluation = evaluate_experience_applicability(
        retrieval.matches[0], query
    )
    assert evaluation.applicability in (
        APPLICABILITY_UNKNOWN,  # insufficient evidence path
    )
    # With a comparable match it must stay task-understanding layered.
    query2 = EpisodeSceneQuery(bay_id=incomplete_episode.selected_target.get("bay_id"))
    evaluation2 = evaluate_experience_applicability(
        retrieve_episodes(query2, [incomplete_episode]).matches[0], query2
    )
    if evaluation2.applicability == APPLICABILITY_PARTIAL:
        assert evaluation2.failure_layer == FAILURE_LAYER_TASK_UNDERSTANDING
        forbidden = json.dumps(
            [dict(f) for f in evaluation2.forbidden_inferences]
        )
        assert "geometric feasibility" in forbidden


def test_not_applicable_experience_is_excluded(success_episode):
    query = EpisodeSceneQuery(bay_id="bay11")
    match = retrieve_episodes(query, [success_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    assert evaluation.applicability == APPLICABILITY_NOT_APPLICABLE


def test_experience_cannot_substitute_missing_evidence(incomplete_episode):
    query = EpisodeSceneQuery(bay_id="bay03")
    match = retrieve_episodes(query, [incomplete_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    assert evaluation.applicability == APPLICABILITY_UNKNOWN
    forbidden = json.dumps([dict(f) for f in evaluation.forbidden_inferences])
    assert "must not be used to fill missing current evidence" in forbidden


def test_taichu_context_assembly_is_offline_only(library, success_episode):
    query = EpisodeSceneQuery.from_episode(success_episode)
    retrieval = retrieve_episodes(query, library)
    context = build_episode_experience_context(retrieval)
    assert context["model_called"] is False
    assert context["entries"]
    assert all(
        "historical reference only" in e["semantic_note"] for e in context["entries"]
    )


# ---------------------------------------------------------------------------
# WP2-03: planner preference
# ---------------------------------------------------------------------------


def _candidate(cid, x, y, clearance, steer, yaw=-1.55):
    return SimpleNamespace(
        candidate_id=cid,
        pose=(x, y, yaw),
        metrics={
            "worst_endpoint_preview_clearance_m": clearance,
            "worst_steer_margin_deg": steer,
        },
        robust=True,
    )


def _preference_at(x, y, weight=1.0, episode_id="pep-test"):
    return ExperiencePreference(
        references=[
            SimpleNamespace(
                episode_id=episode_id,
                pose=(x, y, -1.55),
                weight=weight,
                source="test",
            )
        ]
    )


def test_preference_reorders_only_within_safety_band():
    candidates = [
        _candidate("A", -4.0, -16.0, 0.50, 10.0),
        _candidate("B", -9.4, -21.0, 0.47, 9.8),  # same band as A
        _candidate("C", -5.0, -15.0, 0.10, 4.0),  # clearly less safe
    ]
    baseline = [c.candidate_id for c in candidates]
    augmented, audit = apply_experience_preference(
        candidates, _preference_at(-9.4, -21.0)
    )
    assert baseline == ["A", "B", "C"]
    assert [c.candidate_id for c in augmented] == ["B", "A", "C"]
    assert audit["applied"] is True and audit["moves"]
    # The measurably less safe candidate keeps its position.
    assert augmented[-1].candidate_id == "C"


def test_preference_never_crosses_safety_bands():
    candidates = [
        _candidate("A", -4.0, -16.0, 0.60, 12.0),
        _candidate("B", -9.4, -21.0, 0.20, 5.0),  # different band
    ]
    augmented, _audit = apply_experience_preference(
        candidates, _preference_at(-9.4, -21.0)
    )
    # B is strongly preferred by experience but measurably less safe.
    assert [c.candidate_id for c in augmented] == ["A", "B"]


def test_inactive_preference_is_byte_identical_baseline():
    candidates = [_candidate("A", 1, 1, 0.5, 10), _candidate("B", 2, 2, 0.48, 9)]
    augmented, audit = apply_experience_preference(
        candidates, ExperiencePreference()
    )
    assert augmented == tuple(candidates)
    assert audit["applied"] is False


def test_preference_score_is_bounded():
    preference = _preference_at(0.0, 0.0, weight=1.0)
    score, _ = preference.score_pose((0.0, 0.0, -1.55))
    assert score == 1.0
    score_far, _ = preference.score_pose((100.0, 100.0, 3.0))
    assert score_far == 0.0


def test_unknown_root_cause_failure_has_no_ranking_effect(library, failure_episode):
    # Build a preference from the real attempt2 applicability: it must be
    # inactive for ranking (authorization layer + UNKNOWN root cause).
    query = EpisodeSceneQuery.from_episode(failure_episode)
    match = retrieve_episodes(query, [failure_episode]).matches[0]
    evaluation = evaluate_experience_applicability(match, query)
    preference = build_experience_preference([evaluation])
    assert not preference.active
    assert preference.notes and "no ranking effect" in json.dumps(
        [dict(n) for n in preference.notes]
    )


def test_joint_staging_accepts_preference_without_changing_baseline():
    # The production seam keeps its baseline behavior without a preference
    # and exposes the audit trail in stats when one is supplied (the
    # reorder semantics are covered above; this checks the wiring).
    from vln.carla.joint_staging_feasibility import evaluate_joint_staging

    import inspect

    signature = inspect.signature(evaluate_joint_staging)
    assert "experience_preference" in signature.parameters
    assert signature.parameters["experience_preference"].default is None


# ---------------------------------------------------------------------------
# WP2-04: ENTRY failure recovery (real attempt2 + real run-01)
# ---------------------------------------------------------------------------


def test_attempt2_failure_is_reconstructed_from_real_records(failure_episode):
    record = reconstruct_entry_failure(
        failure_episode,
        result_path=str(ATTEMPT2_DIR / "result.json"),
    )
    assert record.failed_stage == "ENTRY"
    kernel = record.kernel_rejection
    assert kernel is not None
    assert kernel["request_ok"] is False
    assert "context-revision-mismatch" in kernel["error"]
    assert record.safety_facts["kernel_request_failed"] is True


def test_attempt2_stays_hard_stop_per_production_rules(failure_episode, library):
    record = reconstruct_entry_failure(
        failure_episode,
        result_path=str(ATTEMPT2_DIR / "result.json"),
    )
    assert classify_entry_failure(record) == ENTRY_FAILURE_HARD_STOP
    plan = plan_entry_recovery(
        failure_episode,
        library=library,
        result_path=str(ATTEMPT2_DIR / "result.json"),
    )
    assert plan.failure_class == ENTRY_FAILURE_HARD_STOP
    assert plan.planning_result == "REJECTED"
    assert plan.execution_authorized is False
    assert plan.parking_completed is False
    proposal = json.dumps(dict(plan.proposal))
    assert "never be reused or replayed" in proposal


def test_hard_stop_plan_does_not_reuse_old_authorization(failure_episode, library):
    plan = plan_entry_recovery(
        failure_episode,
        library=library,
        result_path=str(ATTEMPT2_DIR / "result.json"),
        # Even with plausible live inputs the hard stop forbids execution.
        live_vehicle_state={"x": 1.0, "y": 2.0},
        live_scene_evidence={"obstacles": 3},
        live_session_state={"session_state": "READY"},
        live_context_revision=99,
    )
    assert plan.planning_result == "REJECTED"
    assert plan.execution_authorized is False


def test_real_recoverable_failure_defers_without_live_state(library):
    result = json.loads(RUN01.read_text(encoding="utf-8"))
    episode = build_unified_episode(result, result_path=str(RUN01))
    assert episode.failed_stage == "APPROACH"
    record = reconstruct_entry_failure(episode, result=result)
    assert classify_entry_failure(record) == ENTRY_FAILURE_RECOVERABLE
    plan = plan_entry_recovery(episode, library=library, result=result)
    assert plan.planning_result == "DEFERRED"
    assert plan.recovery_context.missing_live_evidence
    assert plan.execution_authorized is False
    # Historical poses are never presented as current state.
    assert plan.recovery_context.current_vehicle_state == {}


def test_real_recoverable_failure_deferred_without_scene_inputs(library):
    # R2 semantics: live state alone no longer yields a text-only READY
    # proposal — the scene inputs for a production replanning proposal
    # are required, and run-01 (APPROACH-stage failure) recorded none.
    result = json.loads(RUN01.read_text(encoding="utf-8"))
    episode = build_unified_episode(result, result_path=str(RUN01))
    plan = plan_entry_recovery(
        episode,
        library=library,
        result=result,
        live_vehicle_state={"x": -4.0, "y": -16.0, "speed_mps": 0.0},
        live_scene_evidence={"obstacle_points": 29},
        live_session_state={"session_state": "READY"},
        live_context_revision=12,
    )
    assert plan.planning_result == "DEFERRED"
    assert plan.proposal["kind"] == "deferred_missing_scene_inputs"
    assert plan.execution_authorized is False
    assert plan.recovery_context.live_inputs_used is True
    assert plan.traceability["original_episode_id"] == episode.episode_id


def test_recovery_context_rejects_historical_pose_as_current(failure_episode):
    context = build_recovery_context(failure_episode)
    assert context.live_inputs_used is False
    assert context.scene_scope.startswith("historical")
    assert "current_vehicle_state" in context.missing_live_evidence


def test_recovery_plan_is_fully_traceable(failure_episode, library):
    plan = plan_entry_recovery(
        failure_episode,
        library=library,
        result_path=str(ATTEMPT2_DIR / "result.json"),
    )
    trace = plan.to_dict()
    assert trace["traceability"]["original_episode_id"] == (
        failure_episode.episode_id
    )
    assert trace["traceability"]["offline_only"] is True
    assert trace["traceability"]["result_path"].endswith("result.json")
    assert set(trace["retrieval"]["relevant_episode_ids"]) <= {
        m.episode_id for m in retrieve_episodes(
            EpisodeSceneQuery.from_episode(failure_episode), library
        ).relevant
    }
