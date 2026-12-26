"""CAP-LEARN-02-03 cross-episode canonical trajectory normalization tests.

These tests are offline: they build production-shaped episode archives (or read
the real CAP-LEARN-02-02 archives when present) and exercise the additive
canonical layer in ``vln.learning.trajectory_skills.ingest``. No CARLA, Kernel
session or model is touched.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.learning.trajectory_skills.ingest import (
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_APPROACH,
    BEHAVIOR_ENTRY,
    BEHAVIOR_REOBSERVATION,
    discover_episode_roots,
    ingest_canonical,
    ingest_evidence,
    load_episode_record,
)
from vln.learning.trajectory_skills.schema import (
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_TRAJECTORY_EPISODE,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_EVIDENCE = REPO_ROOT / "artifacts" / "cap-learn-02-02" / "acquisition"


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")


def _write_jsonl(path: Path, rows) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


def _records(n, x0, y0, yaw, *, dt=0.1, dx=0.05, dy=0.4, speed=0.5):
    rows = []
    for i in range(n):
        rows.append(
            {
                "step": i,
                "t": round(1000.0 + i * dt, 4),
                "x": round(x0 + i * dx, 4),
                "y": round(y0 + i * dy, 4),
                "z": 5.8,
                "yaw": yaw,
                "speed": speed,
                "throttle": 0.4,
                "brake": 0.0,
                "steer": 0.1,
            }
        )
    return rows


def _tx(request_id, intent_id, records, *, phase=None, segment_index=None,
        stop_reason=None, segment_success=None, moved_m=None, status="completed",
        reason="executed", index=0):
    vehicle = {
        "request_id": request_id,
        "phase": phase,
        "segment_index": segment_index,
        "records": records,
        "stop_reason": stop_reason,
        "segment_success": segment_success,
        "moved_m": moved_m,
        "pre_state": {"x": records[0]["x"], "y": records[0]["y"], "speed": 0.0} if records else {},
        "post_state": {"x": records[-1]["x"], "y": records[-1]["y"], "speed": 0.0} if records else {},
        "status": "completed",
    }
    return {
        "request_id": request_id,
        "intent_id": intent_id,
        "status": status,
        "reason": reason,
        "vehicle": vehicle,
        "index": index,
    }


def _episode(root: Path, *, scene_id="scene-a:w7", graph_id="sg-test", run_status="SAFE_STOP",
             parking_completed=False, nodes=None, scenario_config=None):
    _write_json(
        root / "result.json",
        {
            "status": run_status,
            "parking_completed": parking_completed,
            "instruction": "park ahead",
            "scenario_id": scene_id.split(":")[0],
            "scenario_config": scenario_config or {"scenario_id": scene_id.split(":")[0],
                                                    "target_bay": "bay03", "start_node": "w7"},
        },
    )
    _write_json(
        root / "episode.json",
        {
            "graph_id": graph_id,
            "scene_id": scene_id,
            "task_id": "t1",
            "task_outcome": run_status,
            "graph_run_state": {"nodes": nodes or {}},
        },
    )


def _run1_like(root: Path, *, request_base="carla-02", scene_id="scene-a:w7",
               graph_id="sg-a", run_status="SAFE_STOP"):
    """Approach tx duplicated in the entry ledger, then two entry transactions."""

    _episode(root, scene_id=scene_id, graph_id=graph_id, run_status=run_status)
    approach_recs = _records(40, -4.2, -11.7, -90.0)
    entry1 = _records(20, -4.0, -17.1, -90.0, dx=-0.05, dy=-0.2)
    entry2 = [dict(entry1[-1], step=0)]
    _write_json(root / "approach" / "result.json", {"status": "PASS", "stop": {"reason": "goal_reached"}})
    _write_jsonl(
        root / "approach" / "kernel_bridge_transactions.jsonl",
        [_tx(f"{request_base}-r01", "intent-approach", approach_recs,
             stop_reason="success", segment_success=True, moved_m=5.45)],
    )
    _write_json(root / "alignment" / "result.json",
                {"status": "PASS", "decision": "ALIGNMENT_COMPLETED", "kernel_executions": 0,
                 "zero_motion_reason": "already aligned"})
    _write_json(root / "entry" / "result.json",
                {"status": "PARTIAL", "decision": "ENTRY_PENDING", "entry_completed": False})
    _write_jsonl(
        root / "entry" / "kernel_bridge_transactions.jsonl",
        [
            # duplicate of the approach transaction (same request id, same records)
            _tx(f"{request_base}-r01", "intent-approach", approach_recs,
                stop_reason="success", segment_success=True, moved_m=5.45, index=1),
            _tx("cap07b-04-s01", "intent-entry-s1", entry1, phase="ARC_ENTRY", segment_index=1,
                stop_reason="segment_end", moved_m=3.9, index=2),
            _tx("cap07b-04-s02", "intent-entry-s2", entry2, phase="FINAL_STRAIGHT", segment_index=2,
                stop_reason="bay_boundary_prediction", moved_m=0.0, index=3),
        ],
    )
    return root


# ---------------------------------------------------------------------------
# A. Episode compatibility
# ---------------------------------------------------------------------------


def test_v1_ingest_still_works_and_canonical_is_additive(tmp_path):
    root = _run1_like(tmp_path / "ep")
    # v1 keeps working unchanged
    v1 = ingest_evidence(tmp_path / "ep" / "..", tmp_path / "v1out")
    assert v1["episode_count"] == 1
    assert v1["with_entry_trajectory"] == 1
    v1_record_path = tmp_path / "v1out" / "episodes"
    records = list(v1_record_path.glob("*.json"))
    assert len(records) == 1
    v1_record = load_episode_record(records[0])
    assert v1_record["schema"] == SCHEMA_TRAJECTORY_EPISODE
    # canonical is a separate, additive output
    idx = ingest_canonical(tmp_path, tmp_path / "canon")
    assert idx["episode_count"] == 1
    canon = json.loads(next((tmp_path / "canon" / "episodes").glob("*.json")).read_text())
    assert canon["schema"] == SCHEMA_CANONICAL_EPISODE


# ---------------------------------------------------------------------------
# B. Multi-record reconciliation
# ---------------------------------------------------------------------------


def test_duplicate_transaction_reconciled_not_double_counted(tmp_path):
    root = _run1_like(tmp_path / "w7" / "exp1")
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    row = idx["episodes"][0]
    # 40 approach records appear in both ledgers -> counted once as unique
    assert row["raw_record_count"] == 40 + (40 + 20 + 1)
    assert row["unique_source_record_count"] == 40 + 20 + 1
    assert row["duplicate_record_count"] == 40
    assert row["motion_transaction_count"] == 3
    canon = json.loads((tmp_path / "out" / "episodes" / f"{row['episode_id']}.json").read_text())
    approach = [b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_APPROACH][0]
    assert approach["request_id"] == "carla-02-r01"
    assert approach["provenance"]["duplicate_record_count"] == 40
    assert approach["provenance"]["duplicate_refs"][0]["stage"] == "entry"


def test_distinct_transactions_not_merged(tmp_path):
    _run1_like(tmp_path / "ep")
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    entry_reqs = [b["request_id"] for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_ENTRY]
    assert entry_reqs == ["cap07b-04-s01", "cap07b-04-s02"]


def test_cross_episode_identical_geometry_keeps_independent_source(tmp_path):
    # Same geometry + same phase => same content fingerprint, but distinct episodes.
    _run1_like(tmp_path / "camp" / "t1" / "exp1", request_base="carla-02", graph_id="sg-a")
    _run1_like(tmp_path / "camp" / "t2" / "exp2", request_base="carla-99", graph_id="sg-b")
    idx = ingest_canonical(tmp_path / "camp", tmp_path / "out")
    assert idx["episode_count"] == 2
    assert idx["duplicate_behavior_segments"] >= 1  # shared encoded trajectory
    # ...but both episodes keep their own source provenance
    roots = set()
    for row in idx["episodes"]:
        canon = json.loads((tmp_path / "out" / "episodes" / f"{row['episode_id']}.json").read_text())
        roots.add(canon["source"]["episode_root"])
        approach = [b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_APPROACH][0]
        assert approach["source_record_refs"]
        assert approach["request_id"] in ("carla-02-r01", "carla-99-r01")
    assert len(roots) == 2


# ---------------------------------------------------------------------------
# C. Behavior segmentation
# ---------------------------------------------------------------------------


def test_behavior_types_and_phase_cross_check(tmp_path):
    root = tmp_path / "ep"
    _run1_like(root)
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    types = [b["behavior_type"] for b in canon["behaviors"]]
    assert BEHAVIOR_APPROACH in types and BEHAVIOR_ENTRY in types and BEHAVIOR_ALIGNMENT in types
    # phase that contradicts the stage is flagged, not blindly followed
    entry_s1 = next(b for b in canon["behaviors"] if b.get("request_id") == "cap07b-04-s01")
    assert entry_s1["provenance"]["phase_consistent"] is True
    approach = next(b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_APPROACH)
    assert approach["provenance"]["phase_consistent"] is True  # missing phase is not a contradiction


def test_zero_motion_alignment_is_satisfied_not_fabricated(tmp_path):
    _run1_like(tmp_path / "ep")
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    alignment = [b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_ALIGNMENT][0]
    assert alignment["executed"] is False
    assert alignment["motion_sample_count"] == 0
    assert alignment["trajectory_ref"] is None
    assert alignment["execution_outcome"] == "SUCCEEDED_SATISFIED_ZERO_MOTION"


def test_reobservation_is_observation_not_motion(tmp_path):
    root = tmp_path / "ep"
    _episode(root, run_status="SAFE_STOP")
    _write_json(root / "target_binding" / "recovery_summary.json",
                {"status": "SAFE_STOP", "attempts": [{"attempt": 1}, {"attempt": 2}]})
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    assert len(canon["behaviors"]) == 1
    seg = canon["behaviors"][0]
    assert seg["behavior_type"] == BEHAVIOR_REOBSERVATION
    assert seg["motion_sample_count"] == 0
    assert seg["executed"] is False
    assert seg["execution_outcome"] == "SAFE_STOP"


def test_unclassified_zero_motion_is_not_assumed_success(tmp_path):
    root = tmp_path / "ep"
    _episode(root)
    # a motion-stage transaction with zero motion and no refusal reason
    _write_json(root / "entry" / "result.json", {"status": "PARTIAL"})
    _write_jsonl(root / "entry" / "kernel_bridge_transactions.jsonl",
                 [_tx("cap07b-04-s01", "intent", _records(1, 0, 0, 0), phase="ARC_ENTRY",
                      stop_reason=None, moved_m=0.0)])
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    seg = canon["behaviors"][0]
    assert seg["execution_outcome"] == "NOT_EXECUTED"  # never SUCCEEDED


# ---------------------------------------------------------------------------
# D. Temporal consistency
# ---------------------------------------------------------------------------


def test_temporal_fields_and_no_cross_transaction_stitching(tmp_path):
    root = tmp_path / "ep"
    _run1_like(root)
    # entry state snapshots carry CARLA frames; approach has none (honest None)
    _write_json(root / "entry" / "entry_state_initial.json", {"state": {"frame": 1000}})
    _write_json(root / "entry" / "entry_state_final.json", {"state": {"frame": 2000}})
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    entry_segs = [b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_ENTRY]
    assert entry_segs[0]["start_frame"] == 1000
    assert entry_segs[-1]["end_frame"] == 2000
    # each segment keeps its own sim-time span; encodings are not concatenated
    assert entry_segs[0]["start_sim_time"] < entry_segs[0]["end_sim_time"]
    approach = next(b for b in canon["behaviors"] if b["behavior_type"] == BEHAVIOR_APPROACH)
    assert approach["start_frame"] is None and approach["end_frame"] is None


def test_missing_sim_time_stays_missing(tmp_path):
    root = tmp_path / "ep"
    _episode(root)
    recs = _records(3, 0, 0, 0)
    for row in recs:
        row.pop("t")
    _write_jsonl(root / "entry" / "kernel_bridge_transactions.jsonl",
                 [_tx("cap07b-04-s01", "intent", recs, phase="ARC_ENTRY", moved_m=1.0)])
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    seg = canon["behaviors"][0]
    assert seg["start_sim_time"] is None and seg["end_sim_time"] is None


# ---------------------------------------------------------------------------
# E. Outcome preservation
# ---------------------------------------------------------------------------


def test_outcomes_preserved_per_level(tmp_path):
    _run1_like(tmp_path / "ep", run_status="SAFE_STOP")
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    by_outcome = {b["execution_outcome"] for b in canon["behaviors"]}
    assert "SUCCEEDED" in by_outcome        # APPROACH
    assert "PARTIAL" in by_outcome          # ENTRY seg 1
    assert "SAFE_STOP" in by_outcome        # ENTRY seg 2 refusal
    # episode vs skill outcome are kept separate, no global SUCCESS overwrite
    assert canon["outcomes"]["episode"]["run_status"] == "SAFE_STOP"
    assert canon["outcomes"]["episode"]["parking_completed"] is False


def test_failed_transaction_outcome(tmp_path):
    root = tmp_path / "ep"
    _episode(root)
    _write_jsonl(root / "entry" / "kernel_bridge_transactions.jsonl",
                 [_tx("cap07b-04-s01", "intent", _records(5, 0, 0, 0), phase="ARC_ENTRY",
                      moved_m=0.5, segment_success=False, status="executed")])
    idx = ingest_canonical(tmp_path, tmp_path / "out")
    canon = json.loads((tmp_path / "out" / "episodes" / f"{idx['episodes'][0]['episode_id']}.json").read_text())
    assert canon["behaviors"][0]["execution_outcome"] == "FAILED"


# ---------------------------------------------------------------------------
# F. Real episode regression (CAP-LEARN-02-02 archives)
# ---------------------------------------------------------------------------

real = pytest.mark.skipif(not REAL_EVIDENCE.is_dir(), reason="real CAP-LEARN-02-02 archives not present")


@real
def test_real_episodes_regression(tmp_path):
    idx = ingest_canonical(REAL_EVIDENCE, tmp_path / "out")
    assert idx["episode_count"] == 2

    episodes = [json.loads(p.read_text()) for p in (tmp_path / "out" / "episodes").glob("*.json")]
    run1 = next(e for e in episodes if "intent_consistent" in (e["identity"]["scene_id"] or ""))
    run2 = next(e for e in episodes if "yaw100" in (e["identity"]["scene_id"] or ""))

    # Run 1: approach trajectory preserved, samples reconciled, 712 is not 712 runs
    approach = [b for b in run1["behaviors"] if b["behavior_type"] == BEHAVIOR_APPROACH]
    assert len(approach) == 1 and approach[0]["motion_sample_count"] == 379 and approach[0]["executed"] is True
    assert run1["reconciliation"]["motion_transaction_count"] == 3
    assert run1["reconciliation"]["duplicate_record_count"] == 379
    assert run1["reconciliation"]["unique_source_record_count"] == 712
    total_samples = sum(b["motion_sample_count"] for b in run1["behaviors"])
    assert total_samples == 712  # samples, not trajectories
    entry = [b for b in run1["behaviors"] if b["behavior_type"] == BEHAVIOR_ENTRY]
    assert any(b["execution_outcome"] == "PARTIAL" for b in entry)
    assert any(b["execution_outcome"] == "SAFE_STOP" for b in entry)
    assert run1["outcomes"]["episode"]["run_status"] == "SAFE_STOP"
    assert run1["outcomes"]["episode"]["parking_completed"] is False

    # Run 2: refused with zero motion; nothing fabricated
    assert sum(b["motion_sample_count"] for b in run2["behaviors"]) == 0
    assert all(b["executed"] is False for b in run2["behaviors"])
    assert run2["outcomes"]["episode"]["run_status"] == "SAFE_STOP"

    # Bidirectional traceability: every segment points at real source files
    for episode in (run1, run2):
        for seg in episode["behaviors"]:
            if seg["motion_sample_count"]:
                ref = tmp_path / "out" / seg["trajectory_ref"]
                assert ref.is_file()
            for source in seg["source_record_refs"]:
                assert (REPO_ROOT / source).exists() or Path(source).is_absolute()


# ---------------------------------------------------------------------------
# G. Multi-episode compatibility
# ---------------------------------------------------------------------------


def test_multi_episode_normalization(tmp_path):
    _run1_like(tmp_path / "camp" / "s1" / "exp1", graph_id="sg-1")
    root2 = tmp_path / "camp" / "s2" / "exp2"
    _episode(root2, scene_id="scene-b:w4", graph_id="sg-2", run_status="SAFE_STOP")
    _write_json(root2 / "target_binding" / "recovery_summary.json",
                {"status": "SAFE_STOP", "attempts": [{"attempt": 1}]})
    idx = ingest_canonical(tmp_path / "camp", tmp_path / "out")
    assert idx["episode_count"] == 2
    ids = {row["episode_id"] for row in idx["episodes"]}
    assert len(ids) == 2
    # both scenes represented; the motion episode keeps its segments
    scenes = {row["scene_id"] for row in idx["episodes"]}
    assert len(scenes) == 2
    assert idx["motion_transaction_count"] == 3