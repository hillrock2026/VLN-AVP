"""CAP-SIM-LOOP-14-WP2-R2 tests: production entry replanning closure.

These tests exercise the REAL production Entry selector on the REAL
run-18 replay inputs (each selector call is the genuine audit the live
Entry stage uses, ~25-45 s per candidate — the grids below are kept
minimal on purpose). Fast paths (HARD_STOP, missing state, sub-stage
identity, lifecycle bookkeeping with a stub selector) never invoke the
real selector.

R2-FIX-01: the run-18 replay object is the Entry sub-stage planning
failure (entry/result.json), not the run-level SAFE_STOP; candidate
coverage counts only candidates actually submitted to the selector.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.carla.experience_preference import (  # noqa: E402
    build_experience_preference,
)
from vln.memory.episode_retrieval import (  # noqa: E402
    EpisodeSceneQuery,
    load_episode_library,
    retrieve_episodes,
)
from vln.memory.experience_applicability import (  # noqa: E402
    evaluate_experience_applicability,
)
from vln.memory.unified_episode import build_unified_episode  # noqa: E402
from vln.parking.entry_failure_replanning import (  # noqa: E402
    build_entry_phase_timeline,
    build_entry_planning_proposal,
    plan_entry_recovery,
    reconstruct_entry_failure,
    reconstruct_entry_substage_failure,
    scene_inputs_from_entry_result,
)

R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"
RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
ATTEMPT2_DIR = REPO_ROOT / "docs" / "evidence" / "cap-08c-01-attempt2-session-mismatch"
EPISODE_ID = "pep-f1c3e4ae97f75a5f0d676425"

LIVE = {
    "live_vehicle_state": {"x": -3.16, "y": -16.2, "speed_mps": 0.0},
    "live_scene_evidence": {"obstacle_points": 29},
    "live_session_state": {"session_state": "READY"},
    "live_context_revision": 12,
}


@pytest.fixture(scope="module")
def library():
    episodes, skipped = load_episode_library([R1_DIR])
    assert episodes and not skipped
    return episodes


@pytest.fixture(scope="module")
def run18(library):
    root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
    episode = build_unified_episode(
        root, result_path=str(RUN18 / "result.json"), run_root=RUN18
    )
    assert episode.episode_id == EPISODE_ID
    entry_result = json.loads(
        (RUN18 / "entry" / "result.json").read_text(encoding="utf-8")
    )
    scene_inputs = scene_inputs_from_entry_result(entry_result)
    assert scene_inputs.get("start_pose") is not None
    return episode, root, scene_inputs


@pytest.fixture(scope="module")
def replay_preference(library):
    success = next(e for e in library if e.outcome == "SUCCESS")
    query = EpisodeSceneQuery.from_episode(success)
    retrieval = retrieve_episodes(query, library)
    evaluations = [
        evaluate_experience_applicability(match, query)
        for match in retrieval.matches
    ]
    preference = build_experience_preference(evaluations)
    ids = [match.episode_id for match in retrieval.relevant]
    return preference, ids


# ---------------------------------------------------------------------------
# Fast guarantees (no selector invocation)
# ---------------------------------------------------------------------------


def test_hard_stop_recovery_stays_rejected_without_proposal(library):
    failure = next(e for e in library if e.outcome == "FAILURE")
    plan = plan_entry_recovery(
        failure,
        library=library,
        result_path=str(ATTEMPT2_DIR / "result.json"),
        scene_inputs={"start_pose": (0.0, 0.0, 0.0), "bay_polygon": [[0, 0]]},
        **LIVE,
    )
    assert plan.failure_class == "HARD_STOP"
    assert plan.planning_result == "REJECTED"
    assert plan.execution_authorized is False
    # A hard stop never builds a planning proposal.
    assert plan.proposal["kind"] == "offline_diagnostic_only"


def test_missing_live_state_returns_deferred(run18, library):
    episode, root, scene_inputs = run18
    plan = plan_entry_recovery(
        episode, library=library, result=root, scene_inputs=scene_inputs
    )
    assert plan.planning_result == "DEFERRED"
    assert plan.recovery_context.missing_live_evidence


def test_missing_scene_inputs_returns_deferred(run18, library):
    episode, root, _scene_inputs = run18
    plan = plan_entry_recovery(episode, library=library, result=root, **LIVE)
    assert plan.planning_result == "DEFERRED"
    assert plan.proposal["kind"] == "deferred_missing_scene_inputs"


def _run18_entry_result() -> dict:
    return json.loads(
        (RUN18 / "entry" / "result.json").read_text(encoding="utf-8")
    )


def _run18_substage(episode, root):
    return reconstruct_entry_substage_failure(
        _run18_entry_result(),
        entry_result_path=str(RUN18 / "entry" / "result.json"),
        root_result=root,
        episode=episode,
    )


# ---------------------------------------------------------------------------
# P1-A: Entry sub-stage failure identity (fast, no selector)
# ---------------------------------------------------------------------------


def test_substage_failure_record_uses_entry_result_records(run18):
    episode, root, _scene_inputs = run18
    substage = _run18_substage(episode, root)
    record = substage.to_dict()
    # The failure event and its classification come from entry/result.json.
    assert record["status"] == "ENTRY_REJECTED"
    assert "required_steer_exceeds_limit" in (record["failure_reason"] or "")
    assert record["production_failure_class"] == "PLANNING"
    assert record["recovery_class"] == "PLANNING_FAILURE"
    # The replay pose comes from the same sub-stage artifact.
    assert record["replay_pose"] == pytest.approx(
        [-3.1602, -16.2159, -1.540703], abs=1e-6
    )
    assert record["pose_frame"] == 1756724
    assert (
        record["scene_evidence_provenance"]["route_start_pose_crosscheck"][
            "matches_replay_pose"
        ]
        is True
    )
    # The sub-stage executed no vehicle motion of its own.
    assert record["motion_facts"]["kernel_executions"] == 0
    assert record["motion_facts"]["substage_motion_executed"] is False
    # Provenance keeps episode / run / artifact linkage.
    assert record["provenance"]["episode_id"] == EPISODE_ID
    assert record["provenance"]["entry_result_path"].endswith(
        "entry/result.json"
    )
    assert record["provenance"]["run_status"] == "SAFE_STOP"
    assert record["verification_level"] == "ENTRY_SUBSTAGE_VERIFIED"
    assert record["evidence_gaps"] == []
    # The run-level classification differs and is NOT silently reused.
    root_record = reconstruct_entry_failure(episode, result=root)
    assert root_record.production_failure_class == "EVIDENCE"


def test_phase_timeline_distinguishes_four_states(run18):
    episode, root, _scene_inputs = run18
    timeline = build_entry_phase_timeline(root, _run18_substage(episode, root))
    # (1) Entry sub-stage planning failure ...
    substage = timeline["entry_substage_planning_failure"]
    assert substage["status"] == "ENTRY_REJECTED"
    assert substage["recovery_class"] == "PLANNING_FAILURE"
    assert substage["substage_motion_executed"] is False
    # ... (2) is distinct from the whole-run SAFE_STOP ...
    outcome = timeline["whole_run_outcome"]
    assert outcome["status"] == "SAFE_STOP"
    assert outcome["distinct_from_substage_failure"] is True
    # ... (3) the pre-relocalization state is the sub-stage pose ...
    assert timeline["pre_relocalization_state"]["frame"] == 1756724
    # ... and (4) the run executed a REAL relocalization motion after it.
    motion = timeline["relocalization_motion"]
    assert motion["executed"] is True
    assert motion["total_moved_m"] == pytest.approx(6.9223, abs=1e-3)
    assert motion["endpoint_pose"] is not None
    post = timeline["post_relocalization_state"]
    assert post["entry_feasibility_ok"] is False
    assert post["reasons"]
    # A run with real relocalization motion is never a no-motion failure.
    assert "NOT a no-motion planning failure" in timeline["motion_summary"]


def test_state_scope_is_explicit_not_prefix_derived(run18):
    episode, root, scene_inputs = run18
    # No "source" key anywhere in the state payload: the scope must come
    # from the explicit parameter, not from a string prefix.
    plan = plan_entry_recovery(
        episode,
        library=[],
        result=root,
        state_scope="historical_replay",
        live_vehicle_state={"x": -3.16, "y": -16.2, "speed_mps": 0.0},
        live_scene_evidence={"obstacle_points": 29},
        live_session_state={"session_state": "REPLAY_ONLY"},
        live_context_revision=-1,
    )
    assert plan.recovery_context.state_scope == "historical_replay"
    assert "NOT live measurements" in plan.recovery_context.scene_scope
    with pytest.raises(ValueError):
        plan_entry_recovery(
            episode, library=[], result=root, state_scope="historical"
        )
    with pytest.raises(ValueError):
        build_entry_planning_proposal(
            task_id="r2-fix-scope", scene_inputs=scene_inputs, scene_scope="live"
        )


def test_root_level_evidence_failure_never_yields_ready_proposal(
    run18, replay_preference
):
    # The run-level classification of run-18 is EVIDENCE (closed_loop_
    # evidence_expired in the SAFE_STOP reason). With complete state it
    # still defers — an evidence-class failure never produces a READY
    # (executable-semantics) proposal.
    episode, root, scene_inputs = run18
    preference, episode_ids = replay_preference
    plan = plan_entry_recovery(
        episode,
        library=[],
        result=root,
        scene_inputs=scene_inputs,
        experience_preference=preference,
        experience_episode_ids=episode_ids,
        **LIVE,
    )
    assert plan.failure_class == "EVIDENCE_INSUFFICIENT"
    assert plan.planning_result == "DEFERRED"
    assert plan.proposal["kind"] == "deferred_evidence_refresh_required"
    assert plan.proposal["production_branch"] == "REOBSERVE"
    assert plan.execution_authorized is False
    assert plan.parking_completed is False


# ---------------------------------------------------------------------------
# P1-B: candidate lifecycle and coverage (stub selector — the tested core
# is the ordering/bookkeeping, not the production selector itself)
# ---------------------------------------------------------------------------


def _stub_selector(reference, feasible_rule, calls):
    def selector(**kwargs):
        pose = kwargs["actual_pose"]
        feasible = feasible_rule(tuple(pose), tuple(reference))
        calls.append(tuple(pose))
        route = SimpleNamespace(length_m=8.0, route_hash="stub-route-hash")
        audit = {
            "candidate_selection": {
                "status": "SELECTED" if feasible else "REJECTED",
                "reasons": [] if feasible else ["stub_infeasible"],
                "selected_candidate_id": "stub" if feasible else None,
            },
            "reachability": {
                "overall_reachability": (
                    "FEASIBLE_CLOSED_LOOP" if feasible else "INFEASIBLE"
                )
            },
            "turn": {"max_required_steer_deg": 30.0 if feasible else 60.0},
            "execution_ready": feasible,
            "min_obstacle_clearance_m": 0.5 if feasible else None,
        }
        return route, audit

    return selector


def _install_stub(monkeypatch, selector):
    from vln.carla import entry_scene

    monkeypatch.setitem(
        entry_scene.ENTRY_ROUTE_SELECTORS, ("bay03", "park_slot"), selector
    )


def test_lifecycle_core_coverage_survives_early_feasibility(
    run18, monkeypatch
):
    _episode, _root, scene_inputs = run18
    reference = tuple(scene_inputs["start_pose"])
    calls: list[tuple[float, float, float]] = []
    # Only the original pose is feasible, and it is feasible immediately —
    # the core must still be submitted in full (stop_after_feasible=1
    # may only stop extension candidates).
    _install_stub(
        monkeypatch,
        _stub_selector(
            reference,
            lambda pose, ref: all(
                abs(a - b) < 1e-6 for a, b in zip(pose, ref)
            ),
            calls,
        ),
    )
    proposal = build_entry_planning_proposal(
        task_id="r2-fix-stub-original-only",
        scene_inputs=scene_inputs,
        max_selector_invocations=12,
        stop_after_feasible=1,
    )
    lifecycle = proposal.candidate_lifecycle
    assert lifecycle["generated"] == 84
    assert lifecycle["submitted_to_selector"] == 12
    assert len(calls) == 12
    # The original pose is submitted first.
    assert calls[0] == pytest.approx(reference, abs=1e-6)
    coverage = proposal.coverage_report
    for class_name in (
        "original_pose",
        "lateral_offset_outside_original",
        "longitudinal_offset_outside_original",
        "heading_outside_original",
    ):
        info = coverage["required_classes"][class_name]
        assert info["covered"] is True, class_name
        assert info["submitted_candidate_ids"]
        assert info["submitted_poses"]
    assert coverage["all_required_classes_covered_by_submitted"] is True
    # Audited lateral offsets reach beyond the exhausted original ±1 m.
    lateral = sorted(
        {
            item["offsets"]["lateral_m"]
            for item in proposal.candidates
            if item["coverage"]["lateral_offset_outside_original"]
        }
    )
    assert lateral == pytest.approx([-3.5, -2.5, -1.5, 1.5, 2.5, 3.5])
    # Generated-but-not-submitted candidates are listed, never counted.
    not_submitted = lifecycle["not_submitted"]
    assert len(not_submitted) == 72
    assert {item["reason"] for item in not_submitted} == {
        "selector_invocation_cap_reached"
    }
    submitted_ids = {item["candidate_id"] for item in proposal.candidates}
    for info in coverage["required_classes"].values():
        assert set(info["submitted_candidate_ids"]) <= submitted_ids
    # Lifecycle stages are counted separately.
    assert lifecycle["selector_audit_returned"] == 12
    assert lifecycle["hard_constraint_passed"] == 1
    assert lifecycle["selected_candidate_id"] == "REPLAY_l+0.0_d+0.0_h+0"
    # Only the original pose passed: honest claim is route re-selection.
    assert proposal.recovery_scope == "ROUTE_RESELECTION_ONLY"
    assert proposal.selected["qualification"]["route_hash"] == "stub-route-hash"
    assert proposal.execution_authorized is False


def test_lifecycle_new_pose_recovery_when_offset_pose_feasible(
    run18, monkeypatch
):
    _episode, _root, scene_inputs = run18
    reference = tuple(scene_inputs["start_pose"])
    calls: list[tuple[float, float, float]] = []
    # Every pose except the original is feasible.
    _install_stub(
        monkeypatch,
        _stub_selector(
            reference,
            lambda pose, ref: any(
                abs(a - b) >= 1e-6 for a, b in zip(pose, ref)
            ),
            calls,
        ),
    )
    proposal = build_entry_planning_proposal(
        task_id="r2-fix-stub-offset-feasible",
        scene_inputs=scene_inputs,
        max_selector_invocations=12,
        stop_after_feasible=4,
    )
    assert proposal.status == "FEASIBLE_CANDIDATE_FOUND"
    assert proposal.recovery_scope == "NEW_POSE_RECOVERY"
    assert proposal.selected["candidate_id"] != "REPLAY_l+0.0_d+0.0_h+0"
    assert proposal.candidate_lifecycle["hard_constraint_passed"] == 11


# ---------------------------------------------------------------------------
# Real production proposals (real selector; each call ~25-45 s)
# ---------------------------------------------------------------------------


def test_genuine_feasible_candidate_produces_complete_proposal(run18):
    _episode, _root, scene_inputs = run18
    proposal = build_entry_planning_proposal(
        task_id="r2-test-feasible",
        scene_inputs=scene_inputs,
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0, -2.0),
        stop_after_feasible=4,
    )
    assert proposal.status == "FEASIBLE_CANDIDATE_FOUND"
    assert proposal.selected is not None
    selected = proposal.selected
    qualification = selected["qualification"]
    # The selected candidate carries a real audited route and margins.
    assert qualification["route_hash"]
    assert qualification["required_steer_deg"] is not None
    assert qualification["min_obstacle_clearance_m"] is not None
    # Rejected candidates keep their real production reasons.
    rejected = [c for c in proposal.candidates if not c["execution_ready"]]
    assert all(c["rejection_reasons"] for c in rejected)
    # Replay is explicitly non-executable.
    assert proposal.execution_authorized is False
    assert proposal.scene_scope == "historical_replay"
    # P1-B lifecycle and honest recovery claim are always present.
    lifecycle = proposal.candidate_lifecycle
    assert lifecycle["generated"] >= lifecycle["submitted_to_selector"]
    assert lifecycle["selector_audit_returned"] == lifecycle["submitted_to_selector"]
    assert proposal.recovery_scope in (
        "ROUTE_RESELECTION_ONLY",
        "NEW_POSE_RECOVERY",
        "NONE",
    )
    # No fabricated vehicle feedback: candidates carry audit outputs only.
    assert all("vehicle_feedback" not in c for c in proposal.candidates)


def test_no_feasible_candidate_is_rejected(run18):
    _episode, _root, scene_inputs = run18
    far = dict(scene_inputs)
    far["start_pose"] = (20.0, -16.2, -1.5407)
    proposal = build_entry_planning_proposal(
        task_id="r2-test-infeasible",
        scene_inputs=far,
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
    )
    assert proposal.status == "NO_FEASIBLE_CANDIDATE"
    assert proposal.selected is None
    assert all(not c["execution_ready"] for c in proposal.candidates)
    assert all(c["rejection_reasons"] for c in proposal.candidates)


def test_default_preference_preserves_production_order(run18):
    _episode, _root, scene_inputs = run18
    baseline = build_entry_planning_proposal(
        task_id="r2-test-baseline",
        scene_inputs=scene_inputs,
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
    )
    assert baseline.experience["ranking_explanation"]["preference_applied"] is False
    order = [
        c["candidate_id"] for c in baseline.candidates if c["execution_ready"]
    ]
    assert order == baseline.experience["ranking_explanation"]["baseline_order"]


def test_experience_preference_changes_real_production_ranking(
    run18, replay_preference
):
    _episode, _root, scene_inputs = run18
    preference, episode_ids = replay_preference
    # h0 and h-2 are two REAL production-feasible candidates inside one
    # safety band (clearance 0.748 vs 0.709, steer 31.1 vs 30.4).
    proposal = build_entry_planning_proposal(
        task_id="r2-test-ranked",
        scene_inputs=scene_inputs,
        experience_preference=preference,
        retrieved_episode_ids=episode_ids,
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0, -2.0),
        stop_after_feasible=4,
    )
    explanation = proposal.experience["ranking_explanation"]
    feasible_ids = [
        c["candidate_id"] for c in proposal.candidates if c["execution_ready"]
    ]
    assert len(feasible_ids) == 2
    assert explanation["baseline_order"] == [
        "REPLAY_l+0.0_d+0.0_h+0",
        "REPLAY_l+0.0_d+0.0_h-2",
    ]
    # The success-episode pose preference is strictly closer to h-2's
    # heading, so the augmented order flips inside the safety band.
    assert explanation["augmented_order"] == [
        "REPLAY_l+0.0_d+0.0_h-2",
        "REPLAY_l+0.0_d+0.0_h+0",
    ]
    assert proposal.selected["candidate_id"] == "REPLAY_l+0.0_d+0.0_h-2"
    assert explanation["preference_audit"]["applied"] is True
    # FAILURE/INCOMPLETE experiences never became positive instructions.
    sources = [
        ref["source"]
        for ref in explanation["preference_audit"]["preference"]["references"]
    ]
    assert all("APPLICABLE SUCCESS" in s for s in sources)
    assert proposal.execution_authorized is False


def test_substage_planning_failure_plan_backed_by_real_proposal(
    run18, replay_preference
):
    # P1-A: with the Entry sub-stage failure record as the replay
    # object, the failure class is PLANNING (from entry/result.json)
    # and the plan's proposal path is exercised legitimately, with the
    # state explicitly scoped as a historical replay.
    episode, root, scene_inputs = run18
    preference, episode_ids = replay_preference
    substage = _run18_substage(episode, root)
    plan = plan_entry_recovery(
        episode,
        library=[],
        result=root,
        entry_failure=substage,
        state_scope="historical_replay",
        live_vehicle_state={
            "pose": list(scene_inputs["start_pose"]),
            "speed_mps": 0.0,
        },
        live_scene_evidence={
            "obstacle_points": len(scene_inputs["obstacle_points"])
        },
        live_session_state={"session_state": "REPLAY_ONLY"},
        live_context_revision=-1,
        scene_inputs=scene_inputs,
        experience_preference=preference,
        experience_episode_ids=episode_ids,
        max_selector_invocations=2,
        stop_after_feasible=1,
    )
    assert plan.failure_class == "PLANNING_FAILURE"
    assert plan.planning_result in ("READY", "REJECTED")
    proposal = plan.proposal
    assert proposal["schema"] == "vln.parking.entry_planning_proposal.v1"
    assert proposal["execution_authorized"] is False
    assert proposal["scene_scope"] == "historical_replay"
    if plan.planning_result == "READY":
        assert proposal["selected"] is not None
        assert proposal["selector_invocations"]
        # The selected candidate and its route_hash come from real
        # selector returns recorded in the invocations.
        invocation_routes = {
            item["candidate_id"] for item in proposal["selector_invocations"]
        }
        assert proposal["selected"]["candidate_id"] in invocation_routes
        assert proposal["selected"]["qualification"]["route_hash"]
    assert plan.traceability["original_episode_id"] == EPISODE_ID
    assert plan.traceability["offline_only"] is True
    assert plan.traceability["failure_event_source"] == "entry_substage_result"
    assert plan.traceability["state_scope"] == "historical_replay"
    # Sub-stage identity and phase timeline ride with the plan.
    assert plan.substage_failure["production_failure_class"] == "PLANNING"
    assert plan.phase_timeline["relocalization_motion"]["executed"] is True
    assert plan.execution_authorized is False
    assert plan.parking_completed is False
