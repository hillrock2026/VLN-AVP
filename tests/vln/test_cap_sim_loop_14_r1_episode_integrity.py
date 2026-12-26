"""CAP-SIM-LOOP-14-R1 tests: unified episode integrity.

P0 evidence provenance (cross-task pollution), P1 extraction completeness
(scene geometry, kernel execution forms, skill graph, spawn vs observed)
and P2 outcome/compatibility guarantees, all driven against the real
historical CARLA artifacts plus synthetic directory layouts built from
them. No CARLA, session, permit or vehicle motion is created.
"""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.memory import (  # noqa: E402
    EpisodeOutcome,
    ROOT_CAUSE_UNKNOWN,
    UnifiedEpisode,
    build_unified_episode,
    ingest_run_result,
    load_unified_episode,
    save_unified_episode,
)
from vln.memory.unified_episode import (  # noqa: E402
    ASSOCIATION_CONFLICT,
    ASSOCIATION_UNVERIFIABLE,
    ASSOCIATION_VERIFIED,
    SESSION_NO_SESSION,
    SESSION_RECORDED,
    SESSION_UNKNOWN,
    _declared_identities,
    _match_signals,
    _probe_file_signals,
)

EVIDENCE = REPO_ROOT / "docs" / "evidence"
SUCCESS_RUN = EVIDENCE / "cap-08c-01"
FAILURE_RUN = EVIDENCE / "cap-08c-01-attempt2-session-mismatch"
INCOMPLETE_RUN = EVIDENCE / "vln-avp-cap-08c-02"


def _result(run: Path) -> dict:
    return json.loads((run / "result.json").read_text(encoding="utf-8"))


def _stage_run(tmp_path: Path, result: dict, files: dict[str, dict | str]) -> Path:
    """Write a synthetic run directory: result.json plus extra files."""

    run = tmp_path / "run"
    run.mkdir(parents=True)
    for rel, payload in files.items():
        target = run / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        if isinstance(payload, str):
            target.write_text(payload, encoding="utf-8")
        else:
            target.write_text(
                json.dumps(payload, ensure_ascii=False), encoding="utf-8"
            )
    (run / "result.json").write_text(
        json.dumps(result, ensure_ascii=False), encoding="utf-8"
    )
    return run


# ---------------------------------------------------------------------------
# P0 — Evidence provenance
# ---------------------------------------------------------------------------


def test_p0_real_cap08c02_has_no_cross_task_completion_evidence():
    episode = ingest_run_result(INCOMPLETE_RUN)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE
    assert _result(INCOMPLETE_RUN).get("final") is None
    assert episode.session_status == SESSION_NO_SESSION
    assert episode.verification_status != "verified"

    trail = {item["kind"]: item for item in episode.evidence_association}
    # The cap07b-06 completion artifacts are explicitly rejected.
    assert trail["final_verification_result"]["status"] == ASSOCIATION_CONFLICT
    assert trail["completion_gate_decision"]["status"] == ASSOCIATION_CONFLICT
    assert "cap07b-06" in trail["final_verification_result"]["rejection"]
    # The cap07b-03 motion telemetry is rejected too.
    assert trail["entry/kernel_bridge_transactions"]["status"] == (
        ASSOCIATION_CONFLICT
    )
    # No accepted evidence file of any kind slipped through.
    assert [
        ref for ref in episode.evidence_refs if ref["kind"] == "evidence_file"
    ] == []
    assert episode.trajectory_refs == ()
    # The episode payload contains no FINAL_PARKING_VERIFIED claim.
    assert "FINAL_PARKING_VERIFIED" not in episode.canonical_json()
    # The original historical files are untouched.
    assert (INCOMPLETE_RUN / "final" / "final_verification_result.json").is_file()
    assert (INCOMPLETE_RUN / "final" / "completion_gate_decision.json").is_file()
    # The run's own result record is still the primary evidence.
    primary = [
        ref for ref in episode.evidence_refs if ref["kind"] == "parking_result"
    ]
    assert primary and primary[0]["association"] == ASSOCIATION_VERIFIED


def test_p0_same_directory_success_artifact_does_not_leak(tmp_path):
    """Other task's SUCCESS artifacts + final=null stays INCOMPLETE."""

    result = _result(INCOMPLETE_RUN)
    assert result.get("final") is None
    foreign = {
        "final/final_verification_result.json": {
            "task_id": "some-other-task",
            "decision": "FINAL_PARKING_VERIFIED",
            "verification_passed": True,
        },
        "final/completion_gate_decision.json": {
            "task_id": "some-other-task",
            "decision": "PARKING_COMPLETED",
            "parking_completed": True,
        },
    }
    run = _stage_run(tmp_path, result, foreign)
    episode = ingest_run_result(run)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE
    assert episode.verification_status != "verified"
    assert episode.evidence_association
    assert all(
        item["status"] != ASSOCIATION_VERIFIED
        for item in episode.evidence_association
    )


def test_p0_other_session_verified_file_is_rejected(tmp_path):
    """A FINAL_PARKING_VERIFIED of a foreign session never associates."""

    result = _result(INCOMPLETE_RUN)
    result["session"] = {"get": {"session_id": result["session_id"], "accepted": True}}
    foreign = {
        "final/final_verification_result.json": {
            "session_id": "someone-elses-session",
            "task_id": "some-other-task",
            "decision": "FINAL_PARKING_VERIFIED",
        }
    }
    run = _stage_run(tmp_path, result, foreign)
    episode = ingest_run_result(run)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE
    trail = {item["kind"]: item for item in episode.evidence_association}
    assert trail["final_verification_result"]["status"] == ASSOCIATION_CONFLICT


def test_p0_same_cap_different_session_is_conflict(tmp_path):
    """Matching task_id but a different session id is still a conflict."""

    result = _result(INCOMPLETE_RUN)
    foreign = {
        "final/completion_gate_decision.json": {
            "task_id": result["task_id"],  # same CAP task id
            "session_id": "cap08c-02-other-session",  # different run
            "decision": "PARKING_COMPLETED",
        }
    }
    run = _stage_run(tmp_path, result, foreign)
    episode = ingest_run_result(run)
    trail = {item["kind"]: item for item in episode.evidence_association}
    assert trail["completion_gate_decision"]["status"] == ASSOCIATION_CONFLICT


def test_p0_other_attempt_completion_never_attaches(tmp_path):
    """A declared chained id is not enough without an in-run final record.

    attempt2's result declares cap07b-04 ids via its own entry section, so
    identity matching alone would accept an attempt-1 completion file. The
    in-run-declaration guard must still refuse it because this run's
    ``final`` is null.
    """

    result = _result(FAILURE_RUN)
    assert result.get("final") is None
    assert "cap07b-04" in {
        value for values in _declared_identities(result).values() for value in values
    }
    foreign = {
        "final/final_verification_result.json": {
            "task_id": "cap07b-04",  # declared by this run's entry section
            "decision": "FINAL_PARKING_VERIFIED",
        }
    }
    run = _stage_run(tmp_path, result, foreign)
    episode = ingest_run_result(run)
    assert episode.outcome == EpisodeOutcome.FAILURE  # unchanged
    trail = {item["kind"]: item for item in episode.evidence_association}
    item = trail["final_verification_result"]
    assert item["status"] == ASSOCIATION_CONFLICT
    assert "no in-process final verification" in item["rejection"]


def test_p0_missing_attribution_metadata_is_unverifiable(tmp_path):
    result = _result(INCOMPLETE_RUN)
    run = _stage_run(
        tmp_path,
        result,
        {"final/collision_evidence.json": {"events": []}},
    )
    episode = ingest_run_result(run)
    trail = {item["kind"]: item for item in episode.evidence_association}
    assert trail["collision_evidence"]["status"] == ASSOCIATION_UNVERIFIABLE
    assert [
        ref for ref in episode.evidence_refs if ref["kind"] == "evidence_file"
    ] == []


def test_p0_valid_hash_with_wrong_identity_is_still_rejected(tmp_path):
    """SHA256 proves content integrity, never task ownership."""

    payload = {"task_id": "another-task", "decision": "FINAL_PARKING_VERIFIED"}
    result = _result(INCOMPLETE_RUN)
    run = _stage_run(
        tmp_path, result, {"final/final_verification_result.json": payload}
    )
    episode = ingest_run_result(run)
    target = run / "final" / "final_verification_result.json"
    # The file is intact and hashable — and still rejected.
    assert target.is_file()
    trail = {item["kind"]: item for item in episode.evidence_association}
    assert trail["final_verification_result"]["status"] == ASSOCIATION_CONFLICT


def test_p0_legitimate_current_task_evidence_associates():
    """cap-08c-01's own chained cap07b-06 completion files stay attached."""

    episode = ingest_run_result(SUCCESS_RUN)
    assert episode.outcome == EpisodeOutcome.SUCCESS
    accepted = {
        ref.get("file_kind"): ref for ref in episode.evidence_refs
    }
    assert accepted["final_verification_result"]["association"] == (
        ASSOCIATION_VERIFIED
    )
    assert accepted["completion_gate_decision"]["association"] == (
        ASSOCIATION_VERIFIED
    )
    # The strict verification chain is unchanged.
    assert episode.parking_experience_id is not None
    assert episode.verification_status == "verified"


def test_p0_declared_identity_unit_rules():
    result = _result(INCOMPLETE_RUN)
    declared = _declared_identities(result)
    declared_values = {v for values in declared.values() for v in values}
    assert result["task_id"] in declared_values
    matched, mismatched = _match_signals(
        {"task_id": {"cap07b-06"}}, declared
    )
    assert matched == [] and mismatched == ["task_id=cap07b-06"]
    matched, _ = _match_signals({"session_id": {result["session_id"]}}, declared)
    assert matched == [f"session_id={result['session_id']}"]


# ---------------------------------------------------------------------------
# P1 — Experience extraction
# ---------------------------------------------------------------------------


def test_p1_obstacle_points_survive_with_real_coordinates():
    episode = ingest_run_result(SUCCESS_RUN)
    obstacles = episode.scene_features["geometry"]["obstacles"]
    assert obstacles["available"] is True
    assert obstacles["point_count"] == 29
    assert obstacles["points"] and len(obstacles["points"]) == 29
    assert obstacles["points"][0] == [-14.6, -24.0]
    assert obstacles["coordinate_frame"] == "CARLA world (x, y) metres"
    raw = _result(SUCCESS_RUN)["entry_result"]["obstacles"]
    assert obstacles["points"] == [list(point) for point in raw]


def test_p1_missing_geometry_marks_unknown_and_unavailable():
    episode = ingest_run_result(INCOMPLETE_RUN)
    geometry = episode.scene_features["geometry"]
    assert geometry["obstacles"]["available"] is False
    assert geometry["obstacles"]["points"] is None
    assert geometry["obstacles"]["coordinate_frame"] == "UNKNOWN"
    assert geometry["target_bay"]["available"] is False
    assert geometry["ego_relative_pose"]["available"] is False


def test_p1_target_bay_geometry_and_ego_relative_pose():
    episode = ingest_run_result(SUCCESS_RUN)
    bay = episode.scene_features["geometry"]["target_bay"]
    assert bay["available"] is True
    assert bay["bay_id"] == "bay03"
    assert len(bay["polygon"]) == 4
    assert bay["polygon"][0] == [-4.0, -19.89]
    ego = episode.scene_features["geometry"]["ego_relative_pose"]
    assert ego["available"] is True
    measurements = ego["measurements"]
    for field in (
        "distance_to_target_m",
        "heading_error_deg",
        "lateral_error_m",
        "longitudinal_error_m",
    ):
        assert measurements.get(field) is not None, field
    assert measurements["x"] == -3.9963  # measured, not configured


def test_p1_kernel_executions_integer_form():
    episode = ingest_run_result(SUCCESS_RUN)
    kernel = episode.kernel_execution
    assert kernel["form"] == "integer"
    assert kernel["execution_count"] == 4
    # An integer count is never expanded into fabricated records.
    assert kernel["execution_records"] is None
    assert kernel["feedback_availability"] == "COUNT_ONLY"
    feedback = [
        ref
        for ref in episode.motion_feedback_refs
        if ref["kind"] == "entry_kernel_executions"
    ]
    assert feedback and feedback[0]["execution_count"] == 4
    assert feedback[0]["feedback_availability"] == "COUNT_ONLY"


def test_p1_kernel_executions_structured_list_form(tmp_path):
    result = _result(INCOMPLETE_RUN)
    result["entry"] = {
        "decision": "ENTRY_COMPLETED",
        "kernel_executions": [
            {
                "request_id": f"{result['session_id']}-req-1",
                "execution_status": "completed",
            },
            {
                "request_id": f"{result['session_id']}-req-2",
                "execution_status": "completed",
            },
        ],
    }
    episode = build_unified_episode(result)
    kernel = episode.kernel_execution
    assert kernel["form"] == "structured_list"
    assert kernel["execution_count"] == 2
    assert kernel["execution_records"] and len(kernel["execution_records"]) == 2
    assert kernel["feedback_availability"] == "AVAILABLE"


def test_p1_kernel_feedback_missing_is_not_fabricated():
    episode = ingest_run_result(INCOMPLETE_RUN)
    assert episode.kernel_execution["form"] == "unavailable"
    assert episode.kernel_execution["execution_count"] is None
    assert episode.kernel_execution["feedback_availability"] == "UNAVAILABLE"
    assert [
        ref
        for ref in episode.motion_feedback_refs
        if ref["kind"] == "entry_kernel_executions"
    ] == []


def test_p1_skill_graph_from_declared_reference(tmp_path):
    result = _result(INCOMPLETE_RUN)
    result["skill_graph"] = "graph/live_pipeline_run_state.json"
    episode = build_unified_episode(result)
    assert episode.skill_graph_ref == "graph/live_pipeline_run_state.json"
    assert episode.skill_graph_status == "VERIFIED"


def test_p1_skill_graph_directory_file_needs_identity_match(tmp_path):
    result = _result(INCOMPLETE_RUN)
    run = _stage_run(
        tmp_path,
        result,
        {
            "graph/live_pipeline_run_state.json": {
                "task_id": "not-this-task",
                "graph_id": "g1",
            }
        },
    )
    episode = ingest_run_result(run)
    assert episode.skill_graph_ref is None
    assert episode.skill_graph_status == "UNAVAILABLE"
    trail = {item["kind"]: item for item in episode.evidence_association}
    assert "CONFLICT" in trail["skill_graph"]["rejection"]


def test_p1_skill_graph_unavailable_on_real_runs():
    for run in (SUCCESS_RUN, FAILURE_RUN, INCOMPLETE_RUN):
        episode = ingest_run_result(run)
        assert episode.skill_graph_ref is None
        assert episode.skill_graph_status == "UNAVAILABLE"


def test_p1_spawn_and_observed_initial_state_are_separated():
    incomplete = ingest_run_result(INCOMPLETE_RUN)
    spawn = incomplete.initial_vehicle_state["configured_spawn"]
    observed = incomplete.initial_vehicle_state["observed"]
    # Only the configured spawn exists for the crashed run.
    assert spawn["available"] is True
    assert spawn["spawn"] == {"x": -5.1, "y": -9.9, "z": 6.7, "yaw_deg": -75.0}
    assert spawn["start_yaw_deg"] == -75.0
    assert observed["available"] is False

    success = ingest_run_result(SUCCESS_RUN)
    spawn2 = success.initial_vehicle_state["configured_spawn"]
    observed2 = success.initial_vehicle_state["observed"]
    # The mission family has no spawn config; the measured pose is real.
    assert spawn2["available"] is False
    assert observed2["available"] is True
    pose = observed2["pose"]
    assert pose["x"] == -3.9963 and pose["yaw_deg"] == -89.5378
    assert pose["speed"] == 0.0  # measured field, not a configured value


def test_p1_session_status_classification():
    assert ingest_run_result(SUCCESS_RUN).session_status == SESSION_RECORDED
    assert (
        ingest_run_result(INCOMPLETE_RUN).session_status == SESSION_NO_SESSION
    )
    # attempt2's result records neither live session records nor an
    # explicit no-session closure: UNKNOWN, never guessed.
    assert ingest_run_result(FAILURE_RUN).session_status == SESSION_UNKNOWN


# ---------------------------------------------------------------------------
# P2 — Outcome / compatibility
# ---------------------------------------------------------------------------


def test_p2_outcomes_and_strict_success_unchanged():
    success = ingest_run_result(SUCCESS_RUN)
    assert success.outcome == EpisodeOutcome.SUCCESS
    assert success.verification_status == "verified"
    failure = ingest_run_result(FAILURE_RUN)
    assert failure.outcome == EpisodeOutcome.FAILURE
    assert failure.failed_stage == "ENTRY"
    assert "kernel_execution_failed" in failure.failure_reason
    assert failure.root_cause == ROOT_CAUSE_UNKNOWN
    assert failure.root_cause_confidence == 0.0
    incomplete = ingest_run_result(INCOMPLETE_RUN)
    assert incomplete.outcome == EpisodeOutcome.INCOMPLETE
    assert incomplete.failed_stage == "GOAL_UNDERSTANDING"


def test_p2_v1_episode_payload_still_loads():
    v1 = {
        "schema_version": 1,
        "episode_id": "pep-000000000000000000000000",
        "task_id": "t",
        "source_session_id": "s",
        "created_at": "2026-12-24T00:00:00+00:00",
        "source": "historical_ingest",
        "result_status": "FAIL",
        "verification_status": "missing",
        "parking_experience_id": None,
        "scene_features": {},
        "task_constraints": {},
        "initial_vehicle_state": {"available": True, "pose": {"x": 1.0}},
        "selected_target": {},
        "candidate_summary": {},
        "skill_graph_ref": None,
        "trajectory_refs": [],
        "stage_results": [],
        "motion_feedback_refs": [],
        "outcome": "INCOMPLETE",
        "failed_stage": None,
        "failure_reason": None,
        "root_cause": "UNKNOWN",
        "root_cause_confidence": 0.0,
        "root_cause_source": "none",
        "evidence_refs": [],
    }
    episode = UnifiedEpisode.from_v1_payload(v1)
    assert episode.session_status == SESSION_UNKNOWN
    assert episode.skill_graph_status == "UNAVAILABLE"
    assert episode.kernel_execution["form"] == "unavailable"
    # The v1 observed pose moves under "observed", never dropped.
    assert episode.initial_vehicle_state["observed"]["pose"] == {"x": 1.0}
    roundtrip = UnifiedEpisode.from_dict(episode.to_dict())
    assert roundtrip == episode


def test_p2_schema_rejects_unverified_association_in_refs():
    failure = ingest_run_result(FAILURE_RUN)
    payload = failure.to_dict()
    payload["evidence_refs"] = [
        {
            "kind": "evidence_file",
            "file_kind": "final_verification_result",
            "ref": "somewhere/final_verification_result.json",
            "association": ASSOCIATION_CONFLICT,
        }
    ]
    with pytest.raises(Exception):
        UnifiedEpisode.from_dict(payload)


def test_p2_hash_and_reference_consistency(tmp_path):
    episode = ingest_run_result(SUCCESS_RUN)
    saved = save_unified_episode(episode, tmp_path)
    loaded = load_unified_episode(saved)
    assert loaded == episode
    digest = hashlib.sha256(saved.read_bytes()).hexdigest()
    assert (
        hashlib.sha256(saved.read_bytes()).hexdigest() == digest
    )  # stable read-back
    for ref in loaded.evidence_refs:
        if ref.get("sha256") and str(ref["ref"]).startswith("/"):
            path = Path(ref["ref"])
            assert path.is_file()
            assert ref["sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()


def test_p2_attempt_failure_not_swapped_with_attempt_success():
    """attempt2 must not import attempt1's stage verdicts."""

    failure = ingest_run_result(FAILURE_RUN)
    entry = [s for s in failure.stage_results if s["stage"] == "ENTRY"][0]
    assert entry["status"] in ("FAILED", "PARTIAL")
    success = ingest_run_result(SUCCESS_RUN)
    entry_success = [s for s in success.stage_results if s["stage"] == "ENTRY"][0]
    assert entry_success["status"] in ("PASS", "SUCCEEDED")
    assert failure.episode_id != success.episode_id
