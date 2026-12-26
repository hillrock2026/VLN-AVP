"""CAP-LEARN-02-04-01 behavior feature extraction and discovery tests.

All fixtures are synthetic canonical datasets written to ``tmp_path``; the real
CAP-LEARN-02-02 canonical directory is only *read* for the regression test.
No CARLA process, Taichu call, Kernel session or vehicle motion is involved.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.learning.trajectory_skills.behavior_discovery import (
    CANDIDATE_BLOCKED,
    CANDIDATE_DISCOVERED,
    CANDIDATE_PENDING,
    DEFAULT_MERGE_DISTANCE,
    discover_from_dataset,
    run_behavior_discovery,
)
from vln.learning.trajectory_skills.cli import main
from vln.learning.trajectory_skills.features import (
    MOTION_CLASS_MOTION,
    MOTION_CLASS_NON_MOTION,
    MOTION_CLASS_OBSERVATION,
    extract_dataset_features,
)
from vln.learning.trajectory_skills.ingest import (
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_APPROACH,
    BEHAVIOR_ENTRY,
    BEHAVIOR_REOBSERVATION,
)
from vln.learning.trajectory_skills.schema import (
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_CANONICAL_INDEX,
    canonical_json,
    sha256_payload,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_CANONICAL = REPO_ROOT / "artifacts" / "cap-learn-02-02" / "canonical"
TRAJECTORY_SCHEMA = "vln.learning.behavior_trajectory.v1"


# ----------------------------------------------------------------------
# Canonical fixture writer
# ----------------------------------------------------------------------


def _samples(
    count: int = 12,
    *,
    x0: float = 0.0,
    y0: float = 0.0,
    yaw: float = 0.0,
    dx: float = 0.3,
    dy: float = 0.0,
    dyaw: float = 0.0,
    speed: float = 0.3,
    steer: float | None = None,
    throttle: float | None = None,
    brake: float | None = None,
    boundary: float | None = None,
    obstacle: float | None = None,
    motion_sign: int = 1,
    start_t: float = 100.0,
) -> list[dict]:
    rows = []
    for index in range(count):
        row = {
            "x": round(x0 + index * dx, 4),
            "y": round(y0 + index * dy, 4),
            "z": 5.8,
            "yaw_deg": round(yaw + index * dyaw, 4),
            "t": round(start_t + index * 0.1, 4),
            "speed_mps": speed,
            "motion_sign": motion_sign,
        }
        if steer is not None or throttle is not None or brake is not None:
            row["command"] = {
                "throttle": throttle,
                "brake": brake,
                "steer": steer,
                "reverse": None,
                "done": None,
                "done_reason": None,
            }
        if boundary is not None:
            row["boundary_clearance_m"] = boundary
            row["obstacle_clearance_m"] = obstacle if obstacle is not None else 1.5
        rows.append(row)
    return rows


def _behavior(
    behavior_type: str,
    *,
    samples: list[dict] | None = None,
    outcome: str = "SUCCEEDED",
    executed: bool = True,
    moved_m: float | None = None,
    phase: str | None = None,
    request_id: str | None = None,
    transaction_index: int | None = None,
    segment_index: int = 0,
    start_pose: dict | None = None,
    end_pose: dict | None = None,
    control_inputs: dict | None = None,
    provenance: dict | None = None,
    fingerprint: str | None = None,
    kernel_feedback: dict | None = None,
    outcome_reason: str | None = None,
    intent_id: str | None = None,
) -> dict:
    rows = samples or []
    if moved_m is None and len(rows) >= 2:
        moved_m = (
            (rows[-1]["x"] - rows[0]["x"]) ** 2 + (rows[-1]["y"] - rows[0]["y"]) ** 2
        ) ** 0.5
    if start_pose is None and rows:
        start_pose = {"x": rows[0]["x"], "y": rows[0]["y"], "z": 5.8, "yaw_deg": rows[0]["yaw_deg"]}
    if end_pose is None and rows:
        end_pose = {"x": rows[-1]["x"], "y": rows[-1]["y"], "z": 5.8, "yaw_deg": rows[-1]["yaw_deg"]}
    return {
        "behavior_type": behavior_type,
        "declared_stage": behavior_type.lower(),
        "phase": phase,
        "execution_outcome": outcome,
        "outcome_reason": outcome_reason,
        "executed": executed,
        "moved_m": moved_m,
        "motion_sample_count": len(rows),
        "start_pose": start_pose,
        "end_pose": end_pose,
        "start_sim_time": rows[0]["t"] if rows else None,
        "end_sim_time": rows[-1]["t"] if rows else None,
        "control_inputs": control_inputs,
        "kernel_feedback": kernel_feedback or {"status": "completed"},
        "provenance": provenance
        or {
            "claimed_stage": behavior_type.lower(),
            "node_state": "COMPLETED",
            "node_outcome": "OK",
        },
        "request_id": request_id,
        "intent_id": intent_id,
        "transaction_index": transaction_index,
        "segment_index": segment_index,
        "segment_label": None,
        "skill_node_id": f"node_{behavior_type.lower()}",
        "skill_id": f"vln.motion.{behavior_type.lower()}",
        "source_record_refs": [f"ledger/{behavior_type.lower()}_{segment_index}.jsonl"],
        "observation_refs": [],
        "deduplication_identity": sha256_payload(
            {"behavior_type": behavior_type, "segment_index": segment_index, "fingerprint": fingerprint}
        )[:24],
        "trajectory_fingerprint": fingerprint,
        "trajectory_ref": None,
        "start_frame": None,
        "end_frame": None,
        "_samples": rows,
    }


def _episode(
    episode_id: str,
    behaviors: list[dict],
    *,
    scene_id: str = "scene-a:w7",
    graph_id: str = "sg-test",
    target_id: str = "bay03",
    run_status: str = "SAFE_STOP",
    parking_completed: bool = False,
    limitations: list[str] | None = None,
) -> dict:
    return {
        "episode_id": episode_id,
        "identity": {
            "graph_id": graph_id,
            "scene_id": scene_id,
            "task_id": "task-test",
            "target_id": target_id,
            "target_bay": target_id,
            "start_node": "w7",
            "slot_node_id": "park_slot",
            "scenario_id": scene_id.split(":")[0],
            "instruction": "park",
        },
        "outcomes": {
            "episode": {
                "run_status": run_status,
                "task_outcome": run_status,
                "parking_completed": parking_completed,
                "runner_terminal_state": run_status,
                "completion_gate_decision": None,
            }
        },
        "limitations": limitations or [],
        "behaviors": behaviors,
    }


def _write_dataset(root: Path, episodes: list[dict]) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    index_rows = []
    written_trajectories: set[Path] = set()
    for episode in episodes:
        record = copy.deepcopy(episode)
        behaviors = []
        for behavior in record["behaviors"]:
            samples = behavior.pop("_samples", [])
            fingerprint = behavior.get("trajectory_fingerprint")
            if samples:
                fingerprint = fingerprint or sha256_payload(samples)[:24]
                behavior["trajectory_fingerprint"] = fingerprint
                rel = Path("trajectories") / "behaviors" / behavior["behavior_type"] / f"{fingerprint}.json"
                target = root / rel
                if target not in written_trajectories:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_text(
                        json.dumps(
                            {
                                "schema": TRAJECTORY_SCHEMA,
                                "behavior_type": behavior["behavior_type"],
                                "fingerprint": fingerprint,
                                "sample_count": len(samples),
                                "samples": samples,
                            }
                        ),
                        encoding="utf-8",
                    )
                    written_trajectories.add(target)
                behavior["trajectory_ref"] = rel.as_posix()
            behaviors.append(behavior)
        record["behaviors"] = behaviors
        record["schema"] = SCHEMA_CANONICAL_EPISODE
        record["source"] = {"episode": f"{record['episode_id']}/episode.json"}
        record.setdefault("reconciliation", {})
        episode_path = root / "episodes" / f"{record['episode_id']}.json"
        episode_path.parent.mkdir(parents=True, exist_ok=True)
        episode_path.write_text(json.dumps(record, ensure_ascii=False), encoding="utf-8")
        index_rows.append(
            {
                "episode_id": record["episode_id"],
                "episode_ref": f"episodes/{record['episode_id']}.json",
                "scene_id": record["identity"]["scene_id"],
                "graph_id": record["identity"]["graph_id"],
                "target_identity": record["identity"]["target_id"],
                "behavior_segment_counts": {},
            }
        )
    index = {
        "schema": SCHEMA_CANONICAL_INDEX,
        "episode_count": len(index_rows),
        "episodes": index_rows,
    }
    (root / "index.json").write_text(json.dumps(index), encoding="utf-8")
    return root


def _discover(root: Path, **kwargs) -> dict:
    dataset = extract_dataset_features(root)
    return discover_from_dataset(dataset, **kwargs)


def _feature_by(root: Path, episode_id: str, segment: int) -> dict:
    dataset = extract_dataset_features(root)
    for feature in dataset["features"]:
        if feature["identity"]["episode_id"] == episode_id and feature["identity"]["segment_index"] == segment:
            return feature
    raise AssertionError(f"feature not found {episode_id} segment {segment}")


def _clusters_with(discovery: dict, feature_id: str) -> list[dict]:
    return [
        cluster
        for cluster in discovery["clusters"]
        if any(member["feature_id"] == feature_id for member in cluster["members"])
    ]


def _candidate_for(discovery: dict, cluster_id: str) -> dict:
    return next(item for item in discovery["candidates"] if item["cluster_id"] == cluster_id)


def _approval_approach(segment: int = 0, *, dx: float = 0.3, outcome: str = "SUCCEEDED",
                       steer: float = 0.2, boundary: float | None = None,
                       request_id: str | None = "req-a", moved: float | None = None) -> dict:
    return _behavior(
        BEHAVIOR_APPROACH,
        samples=_samples(12, dx=dx, steer=steer, boundary=boundary),
        outcome=outcome,
        moved_m=moved,
        phase="ROUTE_FOLLOW",
        request_id=request_id,
        transaction_index=0 if request_id else None,
        segment_index=segment,
    )


# ----------------------------------------------------------------------
# Requirement 1: behaviour types never cross-cluster
# ----------------------------------------------------------------------


def test_different_behavior_types_never_merge(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode(
                "ep-cross",
                [
                    _approval_approach(0, dx=0.4, steer=0.0),
                    _behavior(
                        BEHAVIOR_ENTRY,
                        samples=_samples(12, dx=0.4, steer=0.0),
                        outcome="SUCCEEDED",
                        phase="ARC_ENTRY",
                        request_id="req-entry",
                        transaction_index=0,
                        segment_index=1,
                    ),
                ],
            )
        ],
    )
    discovery = _discover(root)
    assert len(discovery["clusters"]) == 2
    for cluster in discovery["clusters"]:
        assert {member["behavior_type"] for member in cluster["members"]} == {cluster["behavior_type"]}
    assert {cluster["behavior_type"] for cluster in discovery["clusters"]} == {
        BEHAVIOR_APPROACH,
        BEHAVIOR_ENTRY,
    }


# ----------------------------------------------------------------------
# Requirement 2: similar same-type behaviours are discovered
# ----------------------------------------------------------------------


def test_similar_same_type_behaviors_form_cross_episode_cluster(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-one", [_approval_approach(dx=0.3, steer=0.2)], scene_id="scene-a:w7"),
            _episode("ep-two", [_approval_approach(dx=0.31, steer=0.21)], scene_id="scene-b:w7"),
        ],
    )
    discovery = _discover(root)
    assert len(discovery["clusters"]) == 1
    cluster = discovery["clusters"][0]
    assert cluster["episode_count"] == 2
    assert cluster["transaction_count"] == 2
    assert cluster["evidence"]["sufficiency"] == "CROSS_EPISODE"
    assert cluster["dispersion"] is not None
    assert cluster["intra_cluster_similarity"] is not None
    candidate = _candidate_for(discovery, cluster["cluster_id"])
    assert candidate["status"] == CANDIDATE_DISCOVERED
    assert candidate["candidate_kind"] == "MOTION_SKILL"
    assert candidate["promotion_eligible_for_skill_contract"] is True
    assert candidate["handoff"]["registration_performed"] is False
    assert candidate["handoff"]["production_ready"] is False


# ----------------------------------------------------------------------
# Requirement 3: similar geometry alone never merges different result/control/constraints
# ----------------------------------------------------------------------


def test_outcome_difference_blocks_merge(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-ok", [_approval_approach(0, dx=0.3, outcome="SUCCEEDED")]),
            _episode("ep-stop", [_approval_approach(0, dx=0.3, outcome="SAFE_STOP")]),
        ],
    )
    discovery = _discover(root)
    ok_feature = _feature_by(root, "ep-ok", 0)
    stop_feature = _feature_by(root, "ep-stop", 0)
    ok_cluster = _clusters_with(discovery, ok_feature["feature_id"])[0]
    stop_cluster = _clusters_with(discovery, stop_feature["feature_id"])[0]
    assert ok_cluster["cluster_id"] != stop_cluster["cluster_id"]
    assert stop_cluster["outcome_families"] == ["SAFE_STOP"]


def test_control_difference_blocks_merge(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-left", [_approval_approach(0, dx=0.3, steer=0.4)]),
            _episode("ep-right", [_approval_approach(0, dx=0.3, steer=-0.6)]),
        ],
    )
    discovery = _discover(root)
    left = _feature_by(root, "ep-left", 0)
    right = _feature_by(root, "ep-right", 0)
    left_cluster = _clusters_with(discovery, left["feature_id"])[0]
    right_cluster = _clusters_with(discovery, right["feature_id"])[0]
    assert left_cluster["cluster_id"] != right_cluster["cluster_id"]
    from vln.learning.trajectory_skills.behavior_discovery import compatibility_blockers

    assert "control_input_mismatch" in compatibility_blockers(left, right)


def test_safety_envelope_difference_blocks_merge(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-wide", [_approval_approach(0, dx=0.3, boundary=1.2)]),
            _episode("ep-tight", [_approval_approach(0, dx=0.3, boundary=0.1)]),
        ],
    )
    discovery = _discover(root)
    wide = _feature_by(root, "ep-wide", 0)
    tight = _feature_by(root, "ep-tight", 0)
    wide_cluster = _clusters_with(discovery, wide["feature_id"])[0]
    tight_cluster = _clusters_with(discovery, tight["feature_id"])[0]
    assert wide_cluster["cluster_id"] != tight_cluster["cluster_id"]


# ----------------------------------------------------------------------
# Requirement 4/12: missing controls and fields stay missing
# ----------------------------------------------------------------------


def test_missing_control_is_unavailable_not_zero(tmp_path: Path) -> None:
    behavior = _behavior(
        BEHAVIOR_APPROACH,
        samples=_samples(8, dx=0.25),
        outcome="SUCCEEDED",
        phase="ROUTE_FOLLOW",
        request_id="req-no-control",
        transaction_index=0,
        control_inputs=None,
    )
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-nocontrol", [behavior])])
    feature = _feature_by(root, "ep-nocontrol", 0)
    per_sample = feature["control"]["per_sample"]
    assert per_sample["available"] is False
    assert per_sample["throttle"] is None
    assert per_sample["brake"] is None
    assert per_sample["steer"] is None
    assert feature["control"]["segment"]["available"] is False
    assert feature["control"]["segment"]["fields"]["throttle"] is None
    assert "per_sample_control" in feature["quality"]["missing_fields"]


def test_missing_fields_fail_safe_without_fabrication(tmp_path: Path) -> None:
    behavior = _behavior(
        BEHAVIOR_ENTRY,
        samples=[],
        outcome="SAFE_STOP",
        executed=False,
        moved_m=None,
        segment_index=0,
    )
    behavior["start_pose"] = None
    behavior["end_pose"] = None
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-sparse", [behavior])])
    feature = _feature_by(root, "ep-sparse", 0)
    geometry = feature["geometry"]
    assert geometry["path_length_m"] is None
    assert geometry["displacement_m"] is None
    assert geometry["duration_s"] is None
    assert geometry["recorded_moved_m"] is None
    assert feature["execution"]["moved_m"] is None
    assert "path_length_m" in feature["quality"]["missing_fields"]
    discovery = _discover(root)
    candidate = _candidate_for(discovery, discovery["clusters"][0]["cluster_id"])
    assert candidate["status"] == CANDIDATE_PENDING
    assert candidate["candidate_parameter_ranges"] == {}


# ----------------------------------------------------------------------
# Requirement 5/6: zero-motion ALIGNMENT and failure outcomes
# ----------------------------------------------------------------------


def test_zero_motion_alignment_is_non_motion(tmp_path: Path) -> None:
    alignment = _behavior(
        BEHAVIOR_ALIGNMENT,
        samples=[],
        outcome="SUCCEEDED_SATISFIED_ZERO_MOTION",
        executed=False,
        moved_m=0.0,
        segment_index=0,
    )
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-align", [alignment])])
    feature = _feature_by(root, "ep-align", 0)
    assert feature["motion_class"] == MOTION_CLASS_NON_MOTION
    discovery = _discover(root)
    cluster = discovery["clusters"][0]
    candidate = _candidate_for(discovery, cluster["cluster_id"])
    assert candidate["candidate_kind"] == "NON_MOTION_BEHAVIOR"
    assert candidate["promotion_eligible_for_skill_contract"] is False
    assert "non_motion_behavior_not_a_motion_skill" in candidate["limitations"]


def test_partial_and_safe_stop_are_never_promoted_to_success(tmp_path: Path) -> None:
    partial = _behavior(
        BEHAVIOR_ENTRY,
        samples=_samples(10, dx=0.2, steer=-0.3),
        outcome="PARTIAL",
        phase="ARC_ENTRY",
        request_id="req-partial",
        transaction_index=0,
        segment_index=0,
    )
    stop_a = _behavior(
        BEHAVIOR_ENTRY,
        samples=_samples(1, dx=0.2, steer=-0.3),
        outcome="SAFE_STOP",
        phase="FINAL_STRAIGHT",
        request_id="req-stop-a",
        transaction_index=0,
        segment_index=0,
    )
    stop_b = _behavior(
        BEHAVIOR_ENTRY,
        samples=_samples(1, y0=0.01, dx=0.21, steer=-0.3),
        outcome="SAFE_STOP",
        phase="FINAL_STRAIGHT",
        request_id="req-stop-b",
        transaction_index=0,
        segment_index=0,
    )
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-partial", [partial]),
            _episode("ep-stop-a", [stop_a]),
            _episode("ep-stop-b", [stop_b]),
        ],
    )
    discovery = _discover(root)
    for cluster in discovery["clusters"]:
        candidate = _candidate_for(discovery, cluster["cluster_id"])
        assert candidate["status"] != CANDIDATE_DISCOVERED
        assert candidate["promotion_eligible_for_skill_contract"] is False
        assert candidate["execution_outcomes"]["outcome_families"]
        assert "SUCCESS" not in candidate["execution_outcomes"]["outcome_families"]
    stop_features = {_feature_by(root, "ep-stop-a", 0)["feature_id"], _feature_by(root, "ep-stop-b", 0)["feature_id"]}
    stop_cluster = next(
        cluster
        for cluster in discovery["clusters"]
        if stop_features <= {member["feature_id"] for member in cluster["members"]}
    )
    stop_candidate = _candidate_for(discovery, stop_cluster["cluster_id"])
    assert stop_candidate["status"] == CANDIDATE_BLOCKED
    assert "cross_episode_failure_boundary_only" in stop_candidate["status_reasons"]


# ----------------------------------------------------------------------
# Requirement 7/8: transaction vs episode accounting and provenance dedup
# ----------------------------------------------------------------------


def test_single_episode_multi_transaction_is_distinguished(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode(
                "ep-multi",
                [
                    _approval_approach(0, dx=0.3, request_id="req-1"),
                    _approval_approach(1, dx=0.32, request_id="req-2"),
                ],
            )
        ],
    )
    discovery = _discover(root)
    assert len(discovery["clusters"]) == 1
    cluster = discovery["clusters"][0]
    assert cluster["episode_count"] == 1
    assert cluster["transaction_count"] == 2
    assert cluster["evidence"]["sufficiency"] == "SINGLE_EPISODE_MULTI_TRANSACTION"
    candidate = _candidate_for(discovery, cluster["cluster_id"])
    assert candidate["status"] == CANDIDATE_PENDING
    assert candidate["supporting_episodes"] == ["ep-multi"]
    assert len(candidate["supporting_transactions"]) == 2


def test_same_fingerprint_keeps_independent_episode_provenance(tmp_path: Path) -> None:
    shared_fingerprint = "f" * 24
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-origin", [_approval_approach(0, request_id="req-origin")]),
            _episode(
                "ep-replay",
                [
                    _approval_approach(0, request_id="req-replay")
                    | {"trajectory_fingerprint": shared_fingerprint},
                ],
            ),
        ],
    )
    # Force both behaviours onto the same trajectory content by rewriting the
    # replay record to point at the origin trajectory.
    origin_feature = _feature_by(root, "ep-origin", 0)
    origin_ref = origin_feature["provenance"]["trajectory_ref"]
    origin_fp = origin_feature["provenance"]["trajectory_fingerprint"]
    replay_episode = json.loads((root / "episodes" / "ep-replay.json").read_text())
    replay_episode["behaviors"][0]["trajectory_ref"] = origin_ref
    replay_episode["behaviors"][0]["trajectory_fingerprint"] = origin_fp
    (root / "episodes" / "ep-replay.json").write_text(json.dumps(replay_episode), encoding="utf-8")
    (root / "trajectories" / "behaviors" / BEHAVIOR_APPROACH / f"{shared_fingerprint}.json").unlink(
        missing_ok=True
    )

    discovery = _discover(root)
    assert len(discovery["clusters"]) == 1
    cluster = discovery["clusters"][0]
    assert cluster["member_count"] == 2
    assert cluster["episode_count"] == 2
    assert cluster["unique_trajectory_fingerprints"] == 1
    assert cluster["evidence"]["sufficiency"] == "CROSS_EPISODE_SAME_CONTENT"
    assert {member["episode_id"] for member in cluster["members"]} == {"ep-origin", "ep-replay"}
    assert len({member["trajectory_ref"] for member in cluster["members"]}) == 1
    candidate = _candidate_for(discovery, cluster["cluster_id"])
    assert candidate["status"] == CANDIDATE_PENDING
    assert "cross_episode_evidence_reuses_same_trajectory_content" in candidate["status_reasons"]


# ----------------------------------------------------------------------
# Requirements 9/10/11: singleton, UNGROUPED and determinism
# ----------------------------------------------------------------------


def test_single_trajectory_group_stays_pending(tmp_path: Path) -> None:
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-alone", [_approval_approach()])])
    discovery = _discover(root)
    cluster = discovery["clusters"][0]
    assert cluster["member_count"] == 1
    assert cluster["evidence"]["sufficiency"] == "SINGLE_OBSERVATION"
    candidate = _candidate_for(discovery, cluster["cluster_id"])
    assert candidate["status"] == CANDIDATE_PENDING
    assert candidate["evidence"]["level"] == "SINGLE_OBSERVATION"


def test_unknown_behavior_goes_to_ungrouped(tmp_path: Path) -> None:
    unknown = _behavior("UNKNOWN", samples=_samples(3), outcome="UNKNOWN", segment_index=0)
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-unknown", [unknown, _approval_approach(1)])])
    discovery = _discover(root)
    assert len(discovery["ungrouped"]) == 1
    ungrouped = discovery["ungrouped"][0]
    assert ungrouped["feature_id"] == _feature_by(root, "ep-unknown", 0)["feature_id"]
    assert "missing_or_unknown_behavior_type" in ungrouped["reasons"]
    for cluster in discovery["clusters"]:
        assert all(member["feature_id"] != ungrouped["feature_id"] for member in cluster["members"])


def _strip_volatile(payload: dict) -> dict:
    result = copy.deepcopy(payload)
    result.pop("created_at_utc", None)
    return result


def test_discovery_is_deterministic(tmp_path: Path) -> None:
    root = _write_dataset(
        tmp_path / "canonical",
        [
            _episode("ep-one", [_approval_approach(dx=0.3), _approval_approach(1, dx=0.31, request_id="req-b")]),
            _episode(
                "ep-two",
                [
                    _approval_approach(dx=0.32, request_id="req-c"),
                    _behavior(
                        BEHAVIOR_ALIGNMENT,
                        samples=[],
                        outcome="SUCCEEDED_SATISFIED_ZERO_MOTION",
                        executed=False,
                        moved_m=0.0,
                        segment_index=0,
                    ),
                ],
                scene_id="scene-b:w7",
            ),
        ],
    )
    out_a = tmp_path / "out-a"
    out_b = tmp_path / "out-b"
    first = run_behavior_discovery(root, out_a)
    second = run_behavior_discovery(root, out_b)
    assert first["summary"] == second["summary"]
    for name in ("features", "discovery", "candidates"):
        payload_a = json.loads((out_a / f"{name}.json").read_text())
        payload_b = json.loads((out_b / f"{name}.json").read_text())
        assert canonical_json(_strip_volatile(payload_a)) == canonical_json(_strip_volatile(payload_b))


# ----------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------


def test_cli_discover_skills_writes_artifacts(tmp_path: Path) -> None:
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-cli", [_approval_approach()])])
    output = tmp_path / "out"
    assert main(["discover-skills", "--input", str(root), "--output", str(output)]) == 0
    for name in ("features.json", "discovery.json", "candidates.json"):
        assert (output / name).is_file()
    discovery = json.loads((output / "discovery.json").read_text())
    assert discovery["schema"] == "vln.learning.multi_behavior_discovery.v1"
    assert discovery["summary"]["episode_count"] == 1
    assert discovery["parameters"]["max_merge_distance"] == DEFAULT_MERGE_DISTANCE


def test_cli_rejects_missing_and_empty_input(tmp_path: Path) -> None:
    with pytest.raises(SystemExit) as missing:
        main(["discover-skills", "--input", str(tmp_path / "nope"), "--output", str(tmp_path / "out")])
    assert "discover-skills failed" in str(missing.value)

    empty = tmp_path / "empty"
    empty.mkdir()
    (empty / "index.json").write_text(
        json.dumps({"schema": SCHEMA_CANONICAL_INDEX, "episodes": []}), encoding="utf-8"
    )
    with pytest.raises(SystemExit) as empty_error:
        main(["discover-skills", "--input", str(empty), "--output", str(tmp_path / "out-empty")])
    assert "no episodes" in str(empty_error.value)


def test_cli_does_not_silently_skip_corrupt_episode(tmp_path: Path) -> None:
    root = _write_dataset(tmp_path / "canonical", [_episode("ep-good", [_approval_approach()])])
    (root / "episodes" / "ep-good.json").write_text("{not json", encoding="utf-8")
    with pytest.raises(SystemExit) as error:
        main(["discover-skills", "--input", str(root), "--output", str(tmp_path / "out")])
    assert "unreadable canonical episode" in str(error.value)


# ----------------------------------------------------------------------
# Real CAP-LEARN-02-02 regression
# ----------------------------------------------------------------------


@pytest.mark.skipif(not (REAL_CANONICAL / "index.json").is_file(), reason="canonical artifacts absent")
def test_real_two_episodes_discovery_regression() -> None:
    index = json.loads((REAL_CANONICAL / "index.json").read_text())
    dataset = extract_dataset_features(REAL_CANONICAL)
    discovery = discover_from_dataset(dataset)

    assert dataset["episode_count"] == index["episode_count"] == 2
    assert dataset["behavior_feature_count"] == index["behavior_segment_count"]
    assert len(discovery["clusters"]) + len(discovery["ungrouped"]) == dataset["behavior_feature_count"]

    features = dataset["features"]
    by_episode: dict[str, list[dict]] = {}
    for feature in features:
        by_episode.setdefault(feature["identity"]["episode_id"], []).append(feature)

    run1_id = next(
        row["episode_id"] for row in index["episodes"] if row["motion_transaction_count"] > 0
    )
    run2_id = next(
        row["episode_id"] for row in index["episodes"] if row["motion_transaction_count"] == 0
    )
    run1_behaviors = {feature["identity"]["behavior_type"] for feature in by_episode[run1_id]}
    assert BEHAVIOR_APPROACH in run1_behaviors
    assert BEHAVIOR_ENTRY in run1_behaviors
    assert BEHAVIOR_ALIGNMENT in run1_behaviors
    approach = next(
        feature for feature in by_episode[run1_id] if feature["identity"]["behavior_type"] == BEHAVIOR_APPROACH
    )
    assert approach["motion_class"] == MOTION_CLASS_MOTION
    assert approach["geometry"]["path_length_m"] == pytest.approx(approach["geometry"]["recorded_moved_m"], abs=0.05)
    assert approach["control"]["per_sample"]["throttle"] is None
    assert approach["control"]["per_sample"]["steer"] is not None
    assert approach["control"]["segment"]["fields"]["throttle"] is not None

    alignment = next(
        feature for feature in by_episode[run1_id] if feature["identity"]["behavior_type"] == BEHAVIOR_ALIGNMENT
    )
    assert alignment["motion_class"] == MOTION_CLASS_NON_MOTION
    assert alignment["geometry"]["path_length_m"] is None
    assert alignment["execution"]["moved_m"] == 0.0

    assert all(feature["motion_class"] != MOTION_CLASS_MOTION for feature in by_episode[run2_id])
    assert all(feature["motion_class"] == MOTION_CLASS_OBSERVATION for feature in by_episode[run2_id])

    families = {feature["execution"]["outcome_family"] for feature in features}
    assert {"SUCCESS", "PARTIAL", "SAFE_STOP"} <= families

    for feature in features:
        provenance = feature["provenance"]
        assert feature["identity"]["episode_ref"]
        assert (REAL_CANONICAL / feature["identity"]["episode_ref"]).is_file()
        if provenance["trajectory_ref"] is not None:
            assert (REAL_CANONICAL / provenance["trajectory_ref"]).is_file()
            assert provenance["trajectory_content_sha256"]
            assert provenance["source_record_refs"]
        else:
            assert provenance["trajectory_fingerprint"] is None

    run2_features = {feature["feature_id"] for feature in by_episode[run2_id]}
    for candidate in discovery["candidates"]:
        assert candidate["handoff"]["registration_performed"] is False
        assert candidate["handoff"]["production_ready"] is False
        member_ids = {member["feature_id"] for member in candidate["member_feature_refs"]}
        if member_ids <= run2_features:
            assert candidate["candidate_kind"] != "MOTION_SKILL"
            assert candidate["promotion_eligible_for_skill_contract"] is False
        assert candidate["status"] != CANDIDATE_DISCOVERED
        assert candidate["supporting_episodes"]

    entry_clusters = [cluster for cluster in discovery["clusters"] if cluster["behavior_type"] == BEHAVIOR_ENTRY]
    assert {cluster["motion_class"] for cluster in entry_clusters} == {
        MOTION_CLASS_MOTION,
        MOTION_CLASS_NON_MOTION,
    }
    assert any(
        cluster["behavior_type"] == BEHAVIOR_REOBSERVATION and cluster["motion_class"] == MOTION_CLASS_OBSERVATION
        for cluster in discovery["clusters"]
    )
    assert "no_candidate_reaches_discovered_status" in discovery["limitations"]