"""CAP-LEARN-02-04-02-01 discovery -> Skill Contract candidate tests.

Fixtures build a canonical dataset, run the real CAP-LEARN-02-04-01 discovery
and then generate contract candidates. The real 02-04-01 artifacts are only
read for the regression test. No CARLA, Kernel session or vehicle motion is
involved.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.learning.trajectory_skills.behavior_discovery import run_behavior_discovery
from vln.learning.trajectory_skills.candidate_generation import (
    CandidateGenerationError,
    generate_contract_candidates,
)
from vln.learning.trajectory_skills.cli import main
from vln.learning.trajectory_skills.ingest import (
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_APPROACH,
    BEHAVIOR_ENTRY,
    BEHAVIOR_REOBSERVATION,
)
from vln.learning.trajectory_skills.schema import (
    SCHEMA_CANONICAL_EPISODE,
    SCHEMA_CANONICAL_INDEX,
    sha256_payload,
)
from vln.skills.contract import PortSpec, SkillContract, SkillMode, SkillStatus

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_DISCOVERY = REPO_ROOT / "artifacts" / "cap-learn-02-04"
TRAJECTORY_SCHEMA = "vln.learning.behavior_trajectory.v1"


# ----------------------------------------------------------------------
# Canonical fixture writer (same shape as CAP-LEARN-02-04-01 tests)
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
) -> list[dict]:
    rows = []
    for index in range(count):
        row = {
            "x": round(x0 + index * dx, 4),
            "y": round(y0 + index * dy, 4),
            "z": 5.8,
            "yaw_deg": round(yaw + index * dyaw, 4),
            "t": round(100.0 + index * 0.1, 4),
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
    control_inputs: dict | None = None,
    provenance: dict | None = None,
    kernel_feedback: dict | None = None,
    outcome_reason: str | None = None,
    observation_refs: list[str] | None = None,
) -> dict:
    rows = samples or []
    if moved_m is None and len(rows) >= 2:
        moved_m = (
            (rows[-1]["x"] - rows[0]["x"]) ** 2 + (rows[-1]["y"] - rows[0]["y"]) ** 2
        ) ** 0.5
    return {
        "behavior_type": behavior_type,
        "declared_stage": behavior_type.lower(),
        "phase": phase,
        "execution_outcome": outcome,
        "outcome_reason": outcome_reason,
        "executed": executed,
        "moved_m": moved_m,
        "motion_sample_count": len(rows),
        "start_pose": (
            {"x": rows[0]["x"], "y": rows[0]["y"], "z": 5.8, "yaw_deg": rows[0]["yaw_deg"]}
            if rows
            else None
        ),
        "end_pose": (
            {"x": rows[-1]["x"], "y": rows[-1]["y"], "z": 5.8, "yaw_deg": rows[-1]["yaw_deg"]}
            if rows
            else None
        ),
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
        "intent_id": None,
        "transaction_index": transaction_index if transaction_index is not None else (0 if request_id else None),
        "segment_index": segment_index,
        "segment_label": None,
        "skill_node_id": f"node_{behavior_type.lower()}",
        "skill_id": f"vln.motion.{behavior_type.lower()}",
        "source_record_refs": [f"ledger/{behavior_type.lower()}_{segment_index}.jsonl"],
        "observation_refs": list(observation_refs or []),
        "deduplication_identity": sha256_payload(
            {"behavior_type": behavior_type, "segment_index": segment_index}
        )[:24],
        "trajectory_fingerprint": None,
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
    target_id: str = "bay03",
    run_status: str = "SAFE_STOP",
) -> dict:
    return {
        "episode_id": episode_id,
        "identity": {
            "graph_id": "sg-test",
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
                "parking_completed": False,
                "runner_terminal_state": run_status,
                "completion_gate_decision": None,
            }
        },
        "limitations": [],
        "behaviors": behaviors,
    }


def _write_dataset(root: Path, episodes: list[dict]) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    index_rows = []
    written: set[Path] = set()
    for episode in episodes:
        record = copy.deepcopy(episode)
        behaviors = []
        for behavior in record["behaviors"]:
            samples = behavior.pop("_samples", [])
            if samples:
                fingerprint = behavior.get("trajectory_fingerprint") or sha256_payload(samples)[:24]
                behavior["trajectory_fingerprint"] = fingerprint
                rel = Path("trajectories") / "behaviors" / behavior["behavior_type"] / f"{fingerprint}.json"
                target = root / rel
                if target not in written:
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
                    written.add(target)
                behavior["trajectory_ref"] = rel.as_posix()
            behaviors.append(behavior)
        record["behaviors"] = behaviors
        record["schema"] = SCHEMA_CANONICAL_EPISODE
        record["source"] = {"episode": f"{record['episode_id']}/episode.json"}
        record.setdefault("reconciliation", {})
        path = root / "episodes" / f"{record['episode_id']}.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(record, ensure_ascii=False), encoding="utf-8")
        index_rows.append(
            {
                "episode_id": record["episode_id"],
                "episode_ref": f"episodes/{record['episode_id']}.json",
                "scene_id": record["identity"]["scene_id"],
                "graph_id": record["identity"]["graph_id"],
                "target_identity": record["identity"]["target_id"],
            }
        )
    (root / "index.json").write_text(
        json.dumps(
            {
                "schema": SCHEMA_CANONICAL_INDEX,
                "episode_count": len(index_rows),
                "episodes": index_rows,
            }
        ),
        encoding="utf-8",
    )
    return root


def _prepare(tmp_path: Path, episodes: list[dict]) -> Path:
    canonical = _write_dataset(tmp_path / "canonical", episodes)
    discovery_root = tmp_path / "discovery"
    run_behavior_discovery(canonical, discovery_root)
    return discovery_root


def _generate(tmp_path: Path, discovery_root: Path) -> tuple[dict, dict]:
    output = tmp_path / "contracts"
    summary = generate_contract_candidates(discovery_root, output)
    payload = json.loads((output / "contract_candidates.json").read_text())
    return summary, payload


def _approach(
    segment: int = 0,
    *,
    dx: float = 0.3,
    outcome: str = "SUCCEEDED",
    steer: float | None = 0.2,
    boundary: float | None = None,
    request_id: str = "req-a",
    control_inputs: dict | None = None,
    throttle: float | None = 0.3,
) -> dict:
    return _behavior(
        BEHAVIOR_APPROACH,
        samples=_samples(12, dx=dx, steer=steer, throttle=throttle, boundary=boundary),
        outcome=outcome,
        phase="ROUTE_FOLLOW",
        request_id=request_id,
        segment_index=segment,
        control_inputs=control_inputs,
    )


def _entry_partial() -> dict:
    return _behavior(
        BEHAVIOR_ENTRY,
        samples=_samples(10, dx=0.2, dy=-0.1, dyaw=-2.0, steer=-0.3, throttle=0.4, brake=0.0, boundary=0.0),
        outcome="PARTIAL",
        phase="ARC_ENTRY",
        request_id="req-entry-partial",
        segment_index=0,
    )


def _entry_safe_stop() -> dict:
    return _behavior(
        BEHAVIOR_ENTRY,
        samples=_samples(1, x0=-2.0, y0=-1.0, yaw=-90.0),
        outcome="SAFE_STOP",
        executed=False,
        moved_m=0.0,
        phase="FINAL_STRAIGHT",
        request_id="req-entry-stop",
        outcome_reason="bay_boundary_prediction",
        provenance={
            "claimed_stage": "entry",
            "node_state": "SAFE_STOP",
            "node_outcome": "SAFE_STOP",
            "node_failure_reason": "bay_boundary_prediction",
        },
    )


def _alignment() -> dict:
    return _behavior(
        BEHAVIOR_ALIGNMENT,
        samples=[],
        outcome="SUCCEEDED_SATISFIED_ZERO_MOTION",
        executed=False,
        moved_m=0.0,
        segment_index=0,
    )


def _reobservation(outcome: str = "SUCCEEDED") -> dict:
    return _behavior(
        BEHAVIOR_REOBSERVATION,
        samples=[],
        outcome=outcome,
        executed=False,
        moved_m=0.0,
        outcome_reason="RECOVERED" if outcome == "SUCCEEDED" else "SAFE_STOP",
        kernel_feedback={"status": "RECOVERED" if outcome == "SUCCEEDED" else "SAFE_STOP"},
        provenance={
            "claimed_stage": "target_binding",
            "node_state": "COMPLETED" if outcome == "SUCCEEDED" else "SAFE_STOP",
            "node_outcome": "OK" if outcome == "SUCCEEDED" else "SAFE_STOP",
            "node_failure_reason": None if outcome == "SUCCEEDED" else "target binding refused",
        },
        observation_refs=["target_binding/recovery.json"],
    )


def _record(payload: dict, behavior: str, motion_class: str | None = None) -> dict:
    matches = [
        item
        for item in payload["candidates"]
        if item["behavior_type"] == behavior
        and (motion_class is None or item["motion_class"] == motion_class)
    ]
    assert len(matches) == 1, matches
    return matches[0]


def _strip_timestamps(value):
    if isinstance(value, dict):
        return {
            key: _strip_timestamps(item)
            for key, item in value.items()
            if key != "created_at_utc"
        }
    if isinstance(value, list):
        return [_strip_timestamps(item) for item in value]
    return value


# ----------------------------------------------------------------------
# 1/2/3: binding, missing references, dataset identity
# ----------------------------------------------------------------------


def test_candidate_binds_features_episodes_and_contract(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-one", [_approach(dx=0.3, request_id="req-one")], scene_id="scene-a:w7"),
            _episode("ep-two", [_approach(dx=0.31, request_id="req-two")], scene_id="scene-b:w7"),
        ],
    )
    summary, payload = _generate(tmp_path, discovery)
    assert summary["summary"]["generated_count"] == 1
    record = payload["candidates"][0]
    assert record["binding"]["ok"] is True
    assert record["evidence"]["episode_refs"]
    assert len(record["evidence"]["episodes"]) == 2
    assert len(record["evidence"]["transaction_refs"]) == 2
    assert record["evidence"]["feature_refs"]
    assert record["contract_manifest"]["skill_id"] == record["proposed_skill_id"]
    assert record["structural_compatibility"]["checks"]["constructs_skill_contract"] is True


def test_missing_feature_marks_candidate_blocked(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_approach()])])
    candidates_path = discovery / "candidates.json"
    candidates = json.loads(candidates_path.read_text())
    candidates["candidates"][0]["member_feature_refs"][0]["feature_id"] = "bf-missing"
    candidates_path.write_text(json.dumps(candidates), encoding="utf-8")
    summary, payload = _generate(tmp_path, discovery)
    record = payload["candidates"][0]
    assert record["status"] == "BLOCKED"
    assert record["contract_spec"] is None
    assert any(error["code"] == "member_feature_missing" for error in record["binding"]["errors"])
    assert summary["summary"]["blocked_count"] == 1


def test_missing_trajectory_marks_candidate_blocked(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_approach()])])
    features = json.loads((discovery / "features.json").read_text())
    trajectory_ref = features["features"][0]["provenance"]["trajectory_ref"]
    (Path(features["input_root"]) / trajectory_ref).unlink()
    summary, payload = _generate(tmp_path, discovery)
    record = payload["candidates"][0]
    assert record["status"] == "BLOCKED"
    assert any(error["code"] == "trajectory_missing" for error in record["binding"]["errors"])
    assert summary["summary"]["blocked_count"] == 1


def test_dataset_sha_mismatch_fails(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_approach()])])
    candidates_path = discovery / "candidates.json"
    candidates = json.loads(candidates_path.read_text())
    candidates["dataset_sha256"] = "0" * 64
    candidates_path.write_text(json.dumps(candidates), encoding="utf-8")
    with pytest.raises(CandidateGenerationError) as error:
        generate_contract_candidates(discovery, tmp_path / "out")
    assert "dataset_sha256" in str(error.value)


# ----------------------------------------------------------------------
# 4/5/6/7/8: behaviour semantics
# ----------------------------------------------------------------------


def test_approach_missing_control_stays_unavailable(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [_episode("ep-one", [_approach(steer=None, throttle=None, control_inputs=None)])],
    )
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_APPROACH)
    control = record["motion_contract"]["control"]
    assert control["per_sample"]["available"] is False
    assert control["per_sample"]["fields"]["throttle"]["availability"] == "UNAVAILABLE"
    assert control["per_sample"]["fields"]["brake"]["availability"] == "UNAVAILABLE"
    assert control["per_sample"]["fields"]["steer"]["availability"] == "UNAVAILABLE"
    assert control["per_sample"]["fields"]["throttle"]["observed_min"] is None
    assert control["segment_summary"]["available"] is False
    assert "per_sample_control_unavailable" in record["limitations"]


def test_entry_partial_is_not_promoted_to_success(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_entry_partial()])])
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_ENTRY, "MOTION")
    post = record["postconditions"]
    assert post["observed_outcome_counts"] == {"PARTIAL": 1}
    assert post["complete_behavior_success"] is False
    assert post["entry_completion"] == "NOT_COMPLETED"
    assert post["parking_completed"] == "NOT_OBSERVED"
    assert "PARTIAL" in record["description"]["purpose"]
    assert record["description"]["observed_semantics"]["motion_completion_claimed"] is False
    assert "observed_motion_behavior_completed" not in post["observed_postcondition_codes"]


def test_entry_safe_stop_has_no_success_motion_contract(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_entry_safe_stop()])])
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_ENTRY, "NON_MOTION")
    assert record["motion_contract"]["produces_vehicle_motion"] is False
    assert record["contract_spec"]["execution_mode"] == "observe"
    assert record["contract_spec"]["kernel_capability"] is None
    assert record["contract_spec"]["status"] == "declared"
    assert record["postconditions"]["complete_behavior_success"] is False
    assert record["postconditions"]["entry_completion"] == "NOT_COMPLETED"
    assert "bay_boundary_prediction" in record["postconditions"]["stop_reasons"]


def test_alignment_zero_motion_has_no_motion_contract(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_alignment()])])
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_ALIGNMENT)
    assert record["motion_class"] == "NON_MOTION"
    assert record["motion_contract"]["produces_vehicle_motion"] is False
    assert record["contract_spec"]["execution_mode"] == "observe"
    assert record["parameters"] == []
    assert record["postconditions"]["observed_outcome_counts"] == {
        "SUCCEEDED_SATISFIED_ZERO_MOTION": 1
    }


def test_reobservation_is_observe_only(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-success", [_reobservation("SUCCEEDED")], scene_id="scene-a:w7"),
            _episode("ep-stop", [_reobservation("SAFE_STOP")], scene_id="scene-b:w7"),
        ],
    )
    _, payload = _generate(tmp_path, discovery)
    records = [item for item in payload["candidates"] if item["behavior_type"] == BEHAVIOR_REOBSERVATION]
    assert len(records) == 2
    for record in records:
        assert record["contract_spec"]["execution_mode"] == "observe"
        assert record["motion_contract"]["produces_vehicle_motion"] is False
        assert record["contract_spec"]["kernel_capability"] is None
    success = next(item for item in records if item["postconditions"]["recovery_observed"])
    assert success["postconditions"]["observed_recovery_states"] == ["RECOVERED"]
    stop = next(item for item in records if not item["postconditions"]["recovery_observed"])
    assert stop["postconditions"]["observed_outcome_counts"] == {"SAFE_STOP": 1}
    assert stop["postconditions"]["stop_reasons"]


# ----------------------------------------------------------------------
# 9/10: safety and parameter evidence
# ----------------------------------------------------------------------


def test_zero_boundary_clearance_is_not_a_safety_threshold(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_entry_partial()])])
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_ENTRY, "MOTION")
    safety = record["safety_constraints"]
    assert safety["observed_clearance"]["boundary_clearance_m"]["observed_min"] == 0.0
    assert safety["observed_clearance"]["boundary_clearance_m"]["usable_as_safety_threshold"] is False
    assert safety["validated_safe_thresholds"] == "NOT_ESTABLISHED"
    assert safety["safe_operating_envelope"] == "UNKNOWN"
    assert safety["inferred_safety_thresholds"] == []
    assert "not a safe distance" in safety["boundary_clearance_interpretation"]
    boundary_parameter = next(
        item for item in record["parameters"] if item["name"] == "min_boundary_clearance_m"
    )
    assert boundary_parameter["validated_range"] is None
    assert boundary_parameter["safe_operating_range"] is None


def test_single_observation_parameter_is_not_generalized(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_approach()])])
    _, payload = _generate(tmp_path, discovery)
    record = _record(payload, BEHAVIOR_APPROACH)
    assert record["parameters"]
    for parameter in record["parameters"]:
        assert parameter["parameterizable"] is False
        assert parameter["evidence_sufficient_for_range"] is False
        assert parameter["evidence_status"] == "SINGLE_OBSERVATION"
        assert parameter["validated_range"] is None
        assert parameter["safe_operating_range"] is None
        assert record["parameter_ranges"]["observed"][parameter["name"]]["range_from_singleton"] is True
    assert record["parameter_ranges"]["validated"] == "NOT_ESTABLISHED"
    assert record["parameter_ranges"]["safe_operating"] == "NOT_ESTABLISHED"


# ----------------------------------------------------------------------
# 11/12: provenance independence with shared content
# ----------------------------------------------------------------------


def test_shared_fingerprint_keeps_independent_provenance(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-origin", [_approach(request_id="req-origin")], scene_id="scene-a:w7"),
            _episode("ep-replay", [_approach(request_id="req-replay")], scene_id="scene-b:w7"),
        ],
    )
    _, payload = _generate(tmp_path, discovery)
    assert len(payload["candidates"]) == 1
    record = payload["candidates"][0]
    assert record["status"] == "PENDING_EVIDENCE"
    assert record["source_status"] == "PENDING_EVIDENCE"
    evidence = record["evidence"]
    assert len(evidence["episodes"]) == 2
    assert len(evidence["transaction_refs"]) == 2
    assert {item["episode_id"] for item in evidence["episodes"]} == {"ep-origin", "ep-replay"}
    assert evidence["shared_trajectory_content_across_episodes"] is True
    assert len({item["trajectory_fingerprint"] for item in evidence["trajectory_refs"]}) == 1


# ----------------------------------------------------------------------
# 13/14/15: lifecycle and authorization flags
# ----------------------------------------------------------------------


def test_candidate_status_is_preserved_and_flags_stay_false(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-one", [_approach(dx=0.3, request_id="req-one")], scene_id="scene-a:w7"),
            _episode("ep-two", [_approach(dx=0.35, request_id="req-two")], scene_id="scene-b:w7"),
        ],
    )
    _, payload = _generate(tmp_path, discovery)
    record = payload["candidates"][0]
    assert record["source_status"] == "DISCOVERED"
    assert record["status"] == "DISCOVERED"
    assert record["production_eligible"] is False
    assert record["kernel_authorization_granted"] is False
    assert record["handoff"]["registration_performed"] is False
    assert record["contract_spec"]["status"] == "unavailable"
    assert record["contract_spec"]["kernel_capability"] == "parking.move"
    assert record["contract_manifest"]["status"] == "unavailable"


# ----------------------------------------------------------------------
# 16/17: contract / AST compatibility and determinism
# ----------------------------------------------------------------------


def test_contract_and_expression_compatibility(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-one", [_approach(dx=0.3, request_id="req-one")], scene_id="scene-a:w7"),
            _episode("ep-two", [_approach(dx=0.45, request_id="req-two")], scene_id="scene-b:w7"),
        ],
    )
    _, payload = _generate(tmp_path, discovery)
    record = payload["candidates"][0]
    assert record["structural_compatibility"]["checks"]["all_structural_checks_pass"] is True
    assert record["structural_compatibility"]["all_expressions_whitelisted"] is True
    expressions = record["observed_envelope_expressions"]
    assert expressions
    for check in expressions:
        assert check["whitelisted_names_only"] is True
        assert check["expression_kind"] == "observed_envelope_only"
        assert check["safety_gate"] is False
        assert check["ok"] is True
    contract = SkillContract(
        skill_id=record["contract_spec"]["skill_id"],
        name=record["contract_spec"]["name"],
        version=record["contract_spec"]["version"],
        description=record["contract_spec"]["description"],
        input_schema=(PortSpec("scene_observation", "object"),),
        output_schema=(PortSpec("motion_result", "object"),),
        execution_mode=SkillMode.MOTION,
        status=SkillStatus.UNAVAILABLE,
        kernel_capability="parking.move",
        metadata={},
    )
    assert contract.requires_kernel_authorization is True
    assert record["contract_manifest"]["skill_id"] == record["proposed_skill_id"]


def test_output_is_deterministic(tmp_path: Path) -> None:
    discovery = _prepare(
        tmp_path,
        [
            _episode("ep-one", [_approach(dx=0.3, request_id="req-one")], scene_id="scene-a:w7"),
            _episode("ep-two", [_approach(dx=0.35, request_id="req-two")], scene_id="scene-b:w7"),
        ],
    )
    out_a = tmp_path / "out-a"
    out_b = tmp_path / "out-b"
    generate_contract_candidates(discovery, out_a)
    generate_contract_candidates(discovery, out_b)
    for name in ("contract_candidates.json", "candidate_generation_report.json"):
        first = json.loads((out_a / name).read_text())
        second = json.loads((out_b / name).read_text())
        assert _strip_timestamps(first) == _strip_timestamps(second)


# ----------------------------------------------------------------------
# 18: CLI
# ----------------------------------------------------------------------


def test_cli_generates_and_rejects_bad_input(tmp_path: Path) -> None:
    discovery = _prepare(tmp_path, [_episode("ep-one", [_approach()])])
    output = tmp_path / "cli-out"
    assert main(["generate-skill-candidates", "--input", str(discovery), "--output", str(output)]) == 0
    for name in ("contract_candidates.json", "candidate_generation_report.json", "REPORT.md"):
        assert (output / name).is_file()

    with pytest.raises(SystemExit) as missing:
        main(
            [
                "generate-skill-candidates",
                "--input",
                str(tmp_path / "does-not-exist"),
                "--output",
                str(tmp_path / "bad"),
            ]
        )
    assert "generate-skill-candidates failed" in str(missing.value)

    candidates_path = discovery / "candidates.json"
    candidates = json.loads(candidates_path.read_text())
    original_sha = candidates["dataset_sha256"]
    candidates["dataset_sha256"] = "0" * 64
    candidates_path.write_text(json.dumps(candidates), encoding="utf-8")
    with pytest.raises(SystemExit) as mismatch:
        main(
            [
                "generate-skill-candidates",
                "--input",
                str(discovery),
                "--output",
                str(tmp_path / "bad-sha"),
            ]
        )
    assert "dataset_sha256" in str(mismatch.value)
    candidates["dataset_sha256"] = original_sha
    candidates_path.write_text(json.dumps(candidates), encoding="utf-8")


# ----------------------------------------------------------------------
# Real CAP-LEARN-02-04-01 regression
# ----------------------------------------------------------------------


@pytest.mark.skipif(
    not (REAL_DISCOVERY / "candidates.json").is_file(),
    reason="CAP-LEARN-02-04-01 artifacts absent",
)
def test_real_six_candidates_regression(tmp_path: Path) -> None:
    output = tmp_path / "real-contracts"
    summary = generate_contract_candidates(REAL_DISCOVERY, output)
    assert summary["summary"]["candidate_count"] == 6
    assert summary["summary"]["generated_count"] == 6
    assert summary["summary"]["blocked_count"] == 0
    payload = json.loads((output / "contract_candidates.json").read_text())
    records = payload["candidates"]
    assert len(records) == 6
    assert all(record["status"] == "PENDING_EVIDENCE" for record in records)
    assert all(record["source_status"] == "PENDING_EVIDENCE" for record in records)
    assert all(record["production_eligible"] is False for record in records)
    assert all(record["kernel_authorization_granted"] is False for record in records)
    assert all(record["structural_compatibility"]["checks"]["all_structural_checks_pass"] for record in records)

    approach = _record(payload, BEHAVIOR_APPROACH)
    assert approach["motion_contract"]["produces_vehicle_motion"] is True
    assert approach["contract_spec"]["execution_mode"] == "motion"
    assert approach["contract_spec"]["status"] == "unavailable"
    assert approach["motion_contract"]["control"]["per_sample"]["fields"]["throttle"]["availability"] == "UNAVAILABLE"
    assert approach["motion_contract"]["control"]["per_sample"]["fields"]["steer"]["availability"] == "AVAILABLE"
    assert approach["postconditions"]["complete_behavior_success"] is True

    entry_motion = _record(payload, BEHAVIOR_ENTRY, "MOTION")
    assert entry_motion["postconditions"]["observed_outcome_counts"] == {"PARTIAL": 1}
    assert entry_motion["postconditions"]["complete_behavior_success"] is False
    assert entry_motion["postconditions"]["entry_completion"] == "NOT_COMPLETED"
    assert entry_motion["description"]["observed_semantics"]["partial_observed"] is True

    entry_stop = _record(payload, BEHAVIOR_ENTRY, "NON_MOTION")
    assert entry_stop["motion_contract"]["produces_vehicle_motion"] is False
    assert entry_stop["contract_spec"]["execution_mode"] == "observe"
    assert "bay_boundary_prediction" in entry_stop["postconditions"]["stop_reasons"]

    alignment = _record(payload, BEHAVIOR_ALIGNMENT)
    assert alignment["motion_contract"]["produces_vehicle_motion"] is False
    assert alignment["contract_spec"]["execution_mode"] == "observe"
    assert alignment["postconditions"]["observed_outcome_counts"] == {
        "SUCCEEDED_SATISFIED_ZERO_MOTION": 1
    }

    reobservations = [item for item in records if item["behavior_type"] == BEHAVIOR_REOBSERVATION]
    assert len(reobservations) == 2
    assert all(item["contract_spec"]["execution_mode"] == "observe" for item in reobservations)
    assert all(item["motion_contract"]["produces_vehicle_motion"] is False for item in reobservations)
    assert any(item["postconditions"]["recovery_observed"] for item in reobservations)
    assert any(
        item["postconditions"]["observed_outcome_counts"] == {"SAFE_STOP": 1}
        for item in reobservations
    )

    entry_safety = entry_motion["safety_constraints"]
    assert entry_safety["observed_clearance"]["boundary_clearance_m"]["observed_min"] == 0.0
    assert entry_safety["validated_safe_thresholds"] == "NOT_ESTABLISHED"
    assert entry_safety["observed_clearance"]["boundary_clearance_m"]["usable_as_safety_threshold"] is False

    for record in records:
        evidence = record["evidence"]
        assert len(evidence["episodes"]) == 1
        assert evidence["feature_refs"]
        assert all(item["episode_ref"] for item in evidence["episodes"])
        if record["motion_contract"]["produces_vehicle_motion"]:
            assert evidence["transaction_refs"]
            assert any(item["trajectory_ref"] for item in evidence["trajectory_refs"])