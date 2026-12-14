"""CAP-LEARN-02-02-01 acquisition capability tests.

These tests exercise the existing production experiment path with a fake
invoker. No CARLA session is created here; the fake writes the same artifact
shapes the production entry writes, including stage results, Kernel
transaction logs and collision evidence. The last test points the existing
trajectory-learning ingest at the experiment archive.
"""

from __future__ import annotations

import copy
import json
import stat
import sys
from pathlib import Path

import pytest

from vln.experiment import (
    CampaignRunner,
    ExperimentCampaign,
    ExperimentConfig,
    ExperimentConfigError,
    ExperimentPaths,
    ExperimentRunner,
    InvocationOutcome,
    ProductionRunRequest,
)
from vln.experiment.config import REPO_ROOT
from vln.learning.trajectory_skills.ingest import ingest_evidence, load_episode_record

SCENARIO_W7_BAY03 = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"
SCENARIO_W4_BAY11 = REPO_ROOT / "configs" / "ab03_07_w4_bay11_scenario.json"


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def _kernel_host(tmp_path: Path) -> Path:
    path = tmp_path / "kernel_host"
    path.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def _scenario_copy(tmp_path: Path, source: Path, name: str) -> Path:
    path = tmp_path / name
    path.write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    return path


def _experiment_config(
    tmp_path: Path,
    *,
    experiment_id: str,
    scenario: Path,
    target_bay: str,
) -> ExperimentConfig:
    payload = {
        "schema": "vln.experiment.config.v1",
        "experiment_id": experiment_id,
        "scenario_config": str(scenario),
        "target_bay": target_bay,
        "output_root": str(tmp_path / "experiments"),
        "python_executable": sys.executable,
        "kernel_host": str(_kernel_host(tmp_path)),
        "timeout_s": 30.0,
    }
    return ExperimentConfig.from_dict(payload, repo_root=tmp_path)


def _campaign_payload(tmp_path: Path) -> dict:
    return {
        "schema": "vln.experiment.campaign.v1",
        "campaign_id": "learn-acq-test",
        "output_root": str(tmp_path / "campaign"),
        "defaults": {
            "python_executable": sys.executable,
            "kernel_host": str(_kernel_host(tmp_path)),
            "timeout_s": 30.0,
        },
        "tasks": [
            {
                "task_id": "w7-bay03",
                "scenario_config": str(
                    _scenario_copy(tmp_path, SCENARIO_W7_BAY03, "w7_bay03.json")
                ),
            },
            {
                "task_id": "w4-bay11",
                "scenario_config": str(
                    _scenario_copy(tmp_path, SCENARIO_W4_BAY11, "w4_bay11.json")
                ),
            },
        ],
    }


def _task_artifact() -> dict:
    return {
        "task_id": "task-1",
        "instruction": "请将车辆停入左侧靠近出口的空闲车位",
        "understanding_status": "COMPLETE",
        "parking_goal": {"action": "park", "side": "LEFT", "occupancy": "vacant"},
        "filters": {"target_selection": "left_near_exit", "target_bay_id": None},
        "reasons": [],
        "taichu_called": True,
        "model_duration_ms": 1234.5,
        "raw_model_output": "{}",
        "limitations": [],
    }


def _success_result() -> dict:
    return {
        "schema": "vln.cap130102.graph_parking.v1",
        "status": "PASS",
        "parking_completed": True,
        "scenario_config": {
            "scenario_id": "fixture",
            "target_bay": "bay03",
            "target_slot_node": "park_slot",
            "start_node": "w7",
        },
        "live_task": {
            "task_id": "task-1",
            "understanding_status": "COMPLETE",
            "grounding_status": "GROUNDED",
            "planning_readiness": "READY_FOR_PLANNER_ADAPTER",
            "target_selection": "left_near_exit",
            "target_bay_id": "bay03",
            "eligible_candidate_count": 1,
        },
        "live_grounding": {
            "grounding_status": "GROUNDED",
            "planning_readiness": "READY_FOR_PLANNER_ADAPTER",
            "selected_candidate_key": "bay03:park_slot",
            "selected_bay_id": "bay03",
            "selected_slot_node_id": "park_slot",
            "occupancy_counts": {"VACANT": 2},
            "blocking_reasons": [],
        },
        "live_planner": {
            "status": "PLANNED",
            "gate_status": "READY_FOR_PLANNER",
            "planner_status": "PLANNED",
            "planner_call_count": 1,
            "selected_plan_candidate_id": "candidate-1",
            "blocking_reasons": [],
        },
        "composition": {
            "status": "READY",
            "graph": {
                "graph_id": "graph-1",
                "task_id": "task-1",
                "scene_id": "scene-1",
                "nodes": [
                    {"node_id": "bind_target", "skill_id": "vln.navigation.bind_target"},
                    {"node_id": "execute_approach", "skill_id": "vln.navigation.approach"},
                    {"node_id": "verify_final", "skill_id": "vln.verification.final"},
                ],
            },
            "selected_skills": {"bind_target": "vln.navigation.bind_target"},
            "unresolved_constraints": [],
            "evidence_gaps": [],
        },
        "validation": {
            "graph_id": "graph-1",
            "graph_fingerprint": "sha-graph",
            "ok": True,
            "execution_ready": True,
            "issues": [],
        },
        "session": {
            "create": {
                "accepted": True,
                "capability_id": "session.create",
                "context_revision": 0,
                "output": {"session_id": "fixture", "session_state": "READY"},
            },
            "closure": {"close_succeeded": True, "close_reason": "SUCCESS"},
        },
        "kernel_authorizations": [
            {"request_id": "req-1", "node_id": "execute_approach", "moved_m": 4.5},
            {"request_id": "req-2", "node_id": "enter_bay", "moved_m": 6.0},
        ],
        "run_state": {
            "status": "EXECUTED",
            "task_outcome": "PARKING_COMPLETED",
            "session_id": "fixture",
            "error": None,
            "recovery_events": [],
            "nodes": {
                "execute_approach": {
                    "node_id": "execute_approach",
                    "skill_id": "vln.navigation.approach",
                    "execution_mode": "motion",
                    "outcome": "OK",
                    "failure_reason": None,
                    "attempts": 1,
                    "started_at": "2026-11-22T10:00:10+00:00",
                    "finished_at": "2026-11-22T10:00:40+00:00",
                    "artifact_refs": ["approach/result.json"],
                },
                "enter_bay": {
                    "node_id": "enter_bay",
                    "skill_id": "vln.navigation.entry",
                    "execution_mode": "motion",
                    "outcome": "OK",
                    "failure_reason": None,
                    "attempts": 1,
                    "started_at": "2026-11-22T10:00:40+00:00",
                    "finished_at": "2026-11-22T10:01:20+00:00",
                    "artifact_refs": ["entry/result.json"],
                },
            },
        },
        "final": {
            "decision": "PARKING_COMPLETED",
            "verifier": {
                "decision": "FINAL_PARKING_VERIFIED",
                "verification_passed": True,
                "failed_checks": [],
                "checks": {
                    "position_tolerance": True,
                    "heading_error": True,
                    "boundary_clearance": True,
                },
                "measurement": {
                    "distance_to_center_m": 0.0593,
                    "longitudinal_error_m": -0.0185,
                    "lateral_error_m": 0.0563,
                    "heading_error_deg": 2.1512,
                    "boundary_clearance_m": 0.16,
                    "bbox_center_boundary_clearance_m": 0.16,
                    "obstacle_clearance_m": 0.964,
                    "speed_mps": 0.0,
                },
                "collision": {
                    "sensor_available": True,
                    "evidence_gap": False,
                    "task_event_count": 0,
                    "verification_event_count": 0,
                },
                "limitations": ["CARLA simulation only"],
            },
            "gate": {
                "decision": "PARKING_COMPLETED",
                "parking_completed": True,
                "failed_checks": [],
                "reasons": [],
                "gate_version": "1",
            },
        },
    }


def _entry_result(target_bay: str, slot: str, *, collision_mode: str) -> dict:
    collision_events = [{"frame": 42, "actor_id": 7}] if collision_mode == "collision" else []
    if collision_mode == "missing":
        collision_events = None
    payload = {
        "schema": "vln.cap07b04.result.v1",
        "skill": "vln.parking.entry",
        "task_id": "task-1",
        "status": "PASS",
        "decision": "ENTRY_COMPLETED",
        "entry_completed": True,
        "kernel_executions": 2,
        "binding": {"bay_id": target_bay, "slot_node_id": slot},
        "initial_state": {"x": 2.0, "y": -21.2, "z": 5.9, "yaw_deg": 90.0},
        "final_state": {"x": -9.0, "y": -21.14, "z": 5.9, "yaw_deg": 0.4},
        "vehicle": {
            "type_id": "vehicle.dodge.charger",
            "footprint_config": {
                "half_length_m": 2.503,
                "half_width_m": 0.94,
                "length_m": 5.006,
                "width_m": 1.88,
            },
        },
        "route": {
            "source": "measured",
            "geometry_status": "RESOLVED",
            "start_pose": {"x": 2.0, "y": -21.2, "yaw_deg": 90.0},
            "target_pose": {"x": -9.2, "y": -21.14, "yaw_deg": 0.0},
            "bay_polygon": [
                [-4.0, -22.39],
                [-14.4, -22.39],
                [-14.4, -19.89],
                [-4.0, -19.89],
            ],
            "segments": [],
            "tolerances": {"heading_deg": 1.5},
        },
        "final_measurement": {
            "x": -9.0,
            "y": -21.14,
            "yaw_deg": 0.4,
            "distance_to_target_m": 0.2,
            "heading_error_deg": 0.4,
            "boundary_clearance_m": 0.16,
            "obstacle_clearance_m": 0.9,
            "footprint_inside_bay": True,
        },
        "final_verification": {"decision": "ENTRY_VERIFIED"},
    }
    if collision_events is not None:
        payload["collision_events"] = collision_events
    return payload


def _write_transactions(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = [
        {
            "vehicle": {
                "phase": "ARC_ENTRY",
                "segment_index": 0,
                "records": [
                    {"t": 0.0 + index * 0.1, "x": 2.0 - 0.4 * index,
                     "y": -21.2, "yaw_deg": 90.0 - 5 * index, "speed": 0.3,
                     "command": {"steer": 0.2, "reverse": False}}
                    for index in range(5)
                ],
            }
        },
        {
            "vehicle": {
                "phase": "TERMINAL_ALIGN",
                "segment_index": 1,
                "records": [
                    {"t": 0.5 + index * 0.1, "x": 0.4 - 0.2 * index,
                     "y": -21.18, "yaw_deg": 70.0 - 3 * index, "speed": 0.15,
                     "command": {"steer": -0.1, "reverse": index >= 2}}
                    for index in range(5)
                ],
            }
        },
    ]
    path.write_text(
        "\n".join(json.dumps(row, ensure_ascii=False) for row in rows) + "\n",
        encoding="utf-8",
    )


class FakeAcquisitionInvoker:
    """Write production-shaped artifacts; no CARLA and no Kernel call."""

    def __init__(self, mode: str = "success_clear") -> None:
        self.mode = mode

    def invoke(self, request: ProductionRunRequest) -> InvocationOutcome:
        production = request.paths.production
        session_id = request.command.session_id
        if self.mode == "blocked":
            result = _success_result()
            result.update(
                {
                    "status": "LIVE_GROUNDING_NOT_READY",
                    "parking_completed": False,
                    "live_grounding": {
                        "grounding_status": "NOT_GROUNDED",
                        "planning_readiness": "NOT_READY",
                        "blocking_reasons": ["target occupancy unresolved"],
                    },
                    "live_planner": None,
                    "composition": None,
                    "validation": None,
                    "session": {},
                    "kernel_authorizations": [],
                    "run_state": None,
                    "final": None,
                    "error": "target occupancy unresolved",
                }
            )
            _write_json(production / "result.json", result)
            _write_json(production / "live_parking_task.json", _task_artifact())
            return InvocationOutcome(exit_code=0)

        result = copy.deepcopy(_success_result())
        target_bay = str(request.config.target_bay)
        slot = str(request.config.scenario.target_slot_node)
        result["scenario_config"]["target_bay"] = target_bay
        result["scenario_config"]["target_slot_node"] = slot
        result["scenario_config"]["scenario_id"] = request.config.scenario.scenario_id
        result.setdefault("session", {}).setdefault("create", {})["output"] = {
            "session_id": session_id,
            "session_state": "READY",
        }
        result["run_state"]["session_id"] = session_id

        if self.mode == "collision":
            result.update(
                {
                    "status": "FAIL",
                    "parking_completed": False,
                    "run_state": {
                        **result["run_state"],
                        "status": "SAFE_STOP",
                        "task_outcome": "SAFE_STOP",
                        "error": "collision during entry",
                    },
                    "final": {
                        **result["final"],
                        "decision": "SAFE_STOP",
                        "verifier": {
                            **result["final"]["verifier"],
                            "decision": "COLLISION",
                            "verification_passed": False,
                            "collision": {
                                "sensor_available": True,
                                "evidence_gap": False,
                                "task_event_count": 1,
                                "verification_event_count": 0,
                            },
                        },
                        "gate": {
                            **result["final"]["gate"],
                            "decision": "NOT_COMPLETED",
                            "parking_completed": False,
                        },
                    },
                }
            )
        elif self.mode == "missing_collision":
            result["final"]["verifier"].pop("collision", None)

        _write_json(production / "result.json", result)
        _write_json(production / "live_parking_task.json", _task_artifact())
        _write_json(
            production / "live_scene_snapshot.json",
            {
                "snapshot_id": "snap-1",
                "world_identity": {
                    "map_name": "Carla/Maps/UndergroundCarPark",
                    "server_version": "0.10.0",
                    "client_version": "0.10.0",
                    "carla_endpoint": "127.0.0.1:2000",
                },
            },
        )
        _write_json(
            production / "goal_understanding" / "result.json", _task_artifact()
        )
        _write_json(
            production / "target_binding" / "round_01.json",
            {"model_text": "A: 占用\nB: 空闲\nSelected: B"},
        )
        _write_json(
            production / "target_verification" / "result.json",
            {"attempts": [{"requests": [{"model_called": True, "usage": {}}]}]},
        )
        _write_json(
            production / "graph" / "graph_run_state.json", result["run_state"]
        )
        _write_json(
            production / "graph" / "motion_ledger.json",
            {"authorizations": result["kernel_authorizations"]},
        )
        _write_json(
            production / "entry" / "result.json",
            _entry_result(
                target_bay,
                slot,
                collision_mode=(
                    "collision"
                    if self.mode == "collision"
                    else "missing"
                    if self.mode == "missing_collision"
                    else "clear"
                ),
            ),
        )
        _write_transactions(production / "entry" / "kernel_bridge_transactions.jsonl")
        (production / "approach").mkdir(parents=True, exist_ok=True)
        (production / "approach" / "round_01_frame_1.png").write_bytes(b"png")
        if self.mode != "missing_collision":
            events = [{"frame": 42}] if self.mode == "collision" else []
            _write_json(
                production / "final" / "collision_evidence.json",
                {
                    "entry_monitor": {},
                    "final_monitor": {},
                    "task_events": events,
                    "verification_events": [],
                    "resolved": {
                        "sensor_available": True,
                        "evidence_gap": False,
                    },
                },
            )
        _write_json(
            production / "final" / "final_verification_result.json",
            result["final"]["verifier"],
        )
        _write_json(
            production / "final" / "completion_gate_decision.json",
            result["final"]["gate"],
        )
        return InvocationOutcome(exit_code=0)


def _run_one(tmp_path: Path, mode: str, *, experiment_id: str = "acq-01"):
    scenario = _scenario_copy(tmp_path, SCENARIO_W7_BAY03, "scenario.json")
    config = _experiment_config(
        tmp_path, experiment_id=experiment_id, scenario=scenario, target_bay="bay03"
    )
    runner = ExperimentRunner(
        config, repo_root=REPO_ROOT, invoker=FakeAcquisitionInvoker(mode)
    )
    return runner.run_one(experiment_id)


# ----------------------------------------------------------------------
# Campaign configuration
# ----------------------------------------------------------------------


def test_campaign_resolves_independent_configurable_tasks(tmp_path):
    campaign = ExperimentCampaign.from_dict(
        _campaign_payload(tmp_path), repo_root=tmp_path
    )
    assert campaign.campaign_id == "learn-acq-test"
    assert [task.task_id for task in campaign.tasks] == ["w7-bay03", "w4-bay11"]
    first, second = (task.config for task in campaign.tasks)
    assert first.scenario.target_bay == "bay03"
    assert first.scenario.start_node == "w7"
    assert second.scenario.target_bay == "bay11"
    assert second.scenario.start_node == "w4"
    assert first.scenario.config_hash != second.scenario.config_hash
    assert first.output_root != second.output_root
    assert first.output_root.name == "w7-bay03"
    assert campaign.learning_ingest_root == campaign.output_root
    # Motion parameters are still owned by the production entry; a campaign
    # task cannot inject a bay-specific profile.
    assert first.instruction == first.scenario.instruction


def test_campaign_rejects_duplicate_and_ambiguous_tasks(tmp_path):
    payload = _campaign_payload(tmp_path)
    payload["tasks"][1]["task_id"] = payload["tasks"][0]["task_id"]
    with pytest.raises(ExperimentConfigError, match="duplicate campaign task_id"):
        ExperimentCampaign.from_dict(payload, repo_root=tmp_path)

    payload = _campaign_payload(tmp_path)
    payload["tasks"][0]["silent_motion_profile"] = "bay03"
    with pytest.raises(ExperimentConfigError, match="unknown fields in tasks"):
        ExperimentCampaign.from_dict(payload, repo_root=tmp_path)

    payload = _campaign_payload(tmp_path)
    payload["defaults"]["output_root"] = str(tmp_path / "shared")
    with pytest.raises(ExperimentConfigError, match="must not set output_root"):
        ExperimentCampaign.from_dict(payload, repo_root=tmp_path)


# ----------------------------------------------------------------------
# Independent episodes and provenance
# ----------------------------------------------------------------------


def test_campaign_archives_independent_episodes_and_physical_runs(tmp_path):
    campaign = ExperimentCampaign.from_dict(
        _campaign_payload(tmp_path), repo_root=tmp_path
    )
    runs = CampaignRunner(
        campaign, repo_root=REPO_ROOT, invoker=FakeAcquisitionInvoker()
    ).run_all()
    assert len(runs) == 2
    assert {run.task_id for run in runs} == {"w7-bay03", "w4-bay11"}
    assert len({run.experiment_id for run in runs}) == 2
    assert len({run.episode_id for run in runs}) == 2
    assert len(
        {
            run.episode["identity"]["physical_run_id"]
            for run in runs
        }
    ) == 2
    for run in runs:
        assert run.paths.episode.is_file()
        assert run.episode["identity"]["task_id"] == run.task_id
        assert run.episode["identity"]["requested_session_id"] == run.experiment_id
        assert run.episode["physical_run"]["session_id"] == run.experiment_id
        assert run.episode["physical_run"]["production_dir"] == "production"
    summary = json.loads((campaign.output_root / "campaign_summary.json").read_text())
    assert summary["task_count"] == 2
    assert summary["run_count"] == 2
    assert summary["learning_ingest_root"] == str(campaign.output_root)
    assert {row["task_id"] for row in summary["tasks"]} == {"w7-bay03", "w4-bay11"}


def test_episode_preserves_stage_motion_kernel_and_model_evidence(tmp_path):
    run = _run_one(tmp_path, "success_clear")
    episode = run.episode
    evidence = episode["evidence"]
    assert episode["flags"]["collision_count"] == 0
    assert episode["flags"]["collision_evidence_status"] == "COMPLETE_NO_COLLISION"
    entry = evidence["stages"]["entry"]
    assert entry["result_available"] is True
    assert entry["result"] == "production/entry/result.json"
    assert entry["transactions"] == "production/entry/kernel_bridge_transactions.jsonl"
    assert entry["transaction_count"] == 2
    assert entry["sample_count"] == 10
    assert evidence["kernel"]["authorization_count"] == 2
    assert evidence["kernel"]["authorized_request_ids"] == ["req-1", "req-2"]
    assert evidence["kernel"]["session_id"] == "acq-01"
    assert evidence["collision"]["status"] == "COMPLETE_NO_COLLISION"
    assert evidence["collision"]["count"] == 0
    assert set(evidence["collision"]["sources"]) == {
        "entry/result.json",
        "final/collision_evidence.json",
        "result.json#final.verifier.collision",
    }
    assert evidence["observations"]["approach"]["image_count"] == 1
    assert evidence["model_io"]["refs"]
    assert evidence["task"]["live_task"] == "production/live_parking_task.json"
    assert evidence["final"]["collision_evidence"] == "production/final/collision_evidence.json"
    assert evidence["final"]["completion_gate_decision"] == (
        "production/final/completion_gate_decision.json"
    )
    assert evidence["learning"]["discoverable_by_trajectory_ingest"] is True
    assert evidence["learning"]["entry_trajectory_available"] is True
    for ref in (
        entry["result"],
        entry["transactions"],
        evidence["kernel"]["motion_ledger"],
        evidence["task"]["live_task"],
    ):
        assert ref is not None
        assert (run.paths.root / ref).is_file()


def test_missing_collision_evidence_is_not_zero(tmp_path):
    run = _run_one(tmp_path, "missing_collision")
    episode = run.episode
    collision = episode["evidence"]["collision"]
    assert collision["status"] == "MISSING"
    assert collision["count"] is None
    assert episode["flags"]["collision_count"] is None
    assert episode["flags"]["collision_evidence_status"] == "MISSING"
    assert collision["count"] != 0


def test_recorded_collision_is_preserved_without_completion(tmp_path):
    run = _run_one(tmp_path, "collision")
    episode = run.episode
    collision = episode["evidence"]["collision"]
    assert collision["status"] == "COMPLETE_COLLISION"
    assert collision["count"] == 1
    assert episode["terminal_state"] == "SAFE_STOP"
    assert episode["parking_completed"] is False
    assert episode["flags"]["collision_count"] == 1
    assert episode["evidence"]["learning"]["discoverable_by_trajectory_ingest"] is True


def test_blocked_episode_keeps_missing_evidence_explicit(tmp_path):
    run = _run_one(tmp_path, "blocked")
    episode = run.episode
    assert episode["terminal_state"] == "BLOCKED"
    assert episode["parking_completed"] is False
    assert episode["evidence"]["stages"]["entry"]["result_available"] is False
    assert episode["evidence"]["stages"]["entry"]["transaction_count"] is None
    assert episode["evidence"]["collision"]["status"] == "MISSING"
    assert episode["evidence"]["learning"]["discoverable_by_trajectory_ingest"] is False
    assert run.paths.episode.is_file()


# ----------------------------------------------------------------------
# Compatibility with the existing trajectory-learning ingest
# ----------------------------------------------------------------------


def test_experiment_archive_is_discoverable_by_trajectory_ingest(tmp_path):
    run = _run_one(tmp_path, "success_clear")
    output = tmp_path / "learning"
    index = ingest_evidence(run.paths.root, output, repo_root=REPO_ROOT)
    assert index["episode_count"] == 1
    assert index["with_entry_trajectory"] == 1
    assert index["unique_entry_fingerprints"] == 1
    row = index["episodes"][0]
    assert row["entry_status"] == "PASS"
    assert row["entry_decision"] == "ENTRY_COMPLETED"
    assert row["entry_sample_count"] == 10
    record = load_episode_record(output / row["episode_ref"])
    assert record["environment"]["target"]["identity"] == "bay03"
    assert record["environment"]["target"]["geometry"]["width_m"] == pytest.approx(2.5)
    assert record["environment"]["target"]["geometry"]["depth_m"] == pytest.approx(10.4)
    assert record["environment"]["vehicle"]["length_m"] == pytest.approx(5.006)
    assert record["outcome"]["entry_completed"] is True
    assert record["outcome"]["collision_event_count"] == 0
    assert record["execution"]["entry_sample_count"] == 10
    assert record["training_assets"]["observation_image_count"] >= 1


def test_ingest_keeps_missing_collision_evidence_none(tmp_path):
    run = _run_one(tmp_path, "missing_collision")
    output = tmp_path / "learning"
    index = ingest_evidence(run.paths.root, output, repo_root=REPO_ROOT)
    assert index["episode_count"] == 1
    record = load_episode_record(output / index["episodes"][0]["episode_ref"])
    assert record["outcome"]["collision_event_count"] is None
    assert record["outcome"]["collision_event_count"] != 0