"""AB-03-06 automated experiment loop: configuration, archive, reports and summary."""

from __future__ import annotations

import copy
import hashlib
import json
import os
import stat
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from vln.experiment import (
    ExperimentConfig,
    ExperimentConfigError,
    ExperimentIdConflict,
    ExperimentPaths,
    ExperimentRunner,
    InvocationOutcome,
    ProductionRunRequest,
    SubprocessInvoker,
    build_production_command,
    compare_episodes,
    load_json,
    scan_token_usage,
    summarize_episodes,
    write_experiment_summary,
)
from vln.experiment.config import REPO_ROOT

SCENARIO_SOURCE = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def _kernel_host(tmp_path: Path) -> Path:
    path = tmp_path / "kernel_host"
    path.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def _scenario_config(tmp_path: Path) -> Path:
    payload = json.loads(SCENARIO_SOURCE.read_text(encoding="utf-8"))
    path = tmp_path / "scenario.json"
    _write_json(path, payload)
    return path


def _config(tmp_path: Path, *, experiment_id: str = "exp-test", repeat: int = 1) -> ExperimentConfig:
    payload = {
        "schema": "vln.experiment.config.v1",
        "experiment_id": experiment_id,
        "scenario_config": str(_scenario_config(tmp_path)),
        "output_root": str(tmp_path / "experiments"),
        "python_executable": sys.executable,
        "kernel_host": str(_kernel_host(tmp_path)),
        "timeout_s": 30.0,
        "repeat": repeat,
        "memory_enabled": False,
    }
    return ExperimentConfig.from_dict(payload, repo_root=tmp_path)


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


def _success_result(session_id: str = "exp-test") -> dict:
    return {
        "schema": "vln.cap130102.graph_parking.v1",
        "status": "PASS",
        "parking_completed": True,
        "started_utc": "2026-11-22T10:00:00+00:00",
        "finished_utc": "2026-11-22T10:02:00+00:00",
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
                "output": {"session_id": session_id, "session_state": "READY"},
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
            "session_id": session_id,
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


class FakeInvoker:
    def __init__(
        self,
        result: dict | None,
        *,
        outcome: InvocationOutcome | None = None,
        error: Exception | None = None,
        write_scene: bool = True,
        write_task: bool = True,
    ) -> None:
        self.result = result
        self.outcome = outcome or InvocationOutcome(exit_code=0)
        self.error = error
        self.write_scene = write_scene
        self.write_task = write_task

    def invoke(self, request: ProductionRunRequest) -> InvocationOutcome:
        if self.error is not None:
            raise self.error
        if self.result is not None:
            result = copy.deepcopy(self.result)
            result.setdefault("session", {}).setdefault("create", {})["output"] = {
                "session_id": request.command.session_id,
                "session_state": "READY",
            }
            _write_json(request.paths.production / "result.json", result)
            if self.write_scene:
                _write_json(
                    request.paths.production / "live_scene_snapshot.json",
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
            if self.write_task:
                _write_json(
                    request.paths.production / "live_parking_task.json",
                    _task_artifact(),
                )
            _write_json(
                request.paths.production / "target_binding" / "round_01.json",
                {"model_text": "A: 占用\nB: 空闲\nSelected: B"},
            )
            _write_json(
                request.paths.production / "target_binding" / "active_observation" / "acquisitions.json",
                {
                    "acquisitions": [
                        {"status": "ACQUIRED", "capture": {"model_text": "B: 空闲"}},
                        {"status": "REJECTED", "capture": {"model_text": "A: 占用"}},
                    ]
                },
            )
            _write_json(
                request.paths.production / "target_verification" / "result.json",
                {
                    "attempts": [
                        {
                            "requests": [
                                {
                                    "model_called": True,
                                    "usage": {
                                        "prompt_tokens": 100,
                                        "completion_tokens": 20,
                                        "total_tokens": 120,
                                    },
                                    "server_response": {
                                        "usage": {
                                            "prompt_tokens": 100,
                                            "completion_tokens": 20,
                                            "total_tokens": 120,
                                        }
                                    },
                                },
                                {"model_called": False},
                            ]
                        }
                    ]
                },
            )
            _write_json(
                request.paths.production / "graph" / "graph_run_state.json",
                result.get("run_state") or {},
            )
        return self.outcome


def _run(tmp_path: Path, result: dict | None, *, experiment_id: str = "exp-test", **kwargs):
    config = _config(tmp_path, experiment_id=experiment_id)
    invoker = FakeInvoker(result, **kwargs)
    runner = ExperimentRunner(config, invoker=invoker)
    run = runner.run_one(experiment_id)
    return config, run


def _assert_manifest(paths: ExperimentPaths) -> dict:
    manifest = load_json(paths.manifest, default=None)
    assert isinstance(manifest, dict)
    assert manifest["file_count"] == len(manifest["files"])
    for entry in manifest["files"]:
        file_path = paths.root / entry["path"]
        assert file_path.is_file(), entry["path"]
        assert hashlib.sha256(file_path.read_bytes()).hexdigest() == entry["sha256"]
    return manifest


# ----------------------------------------------------------------------
# Configuration
# ----------------------------------------------------------------------


def test_config_rejects_missing_required_fields(tmp_path):
    payload = {
        "schema": "vln.experiment.config.v1",
        "scenario_config": str(_scenario_config(tmp_path)),
        "python_executable": sys.executable,
    }
    with pytest.raises(ExperimentConfigError, match="missing required"):
        ExperimentConfig.from_dict(payload, repo_root=tmp_path)


def test_config_rejects_unknown_fields(tmp_path):
    with pytest.raises(ExperimentConfigError, match="unknown experiment config fields"):
        ExperimentConfig.from_dict(
            {**_config_payload(tmp_path), "silent_default": True}, repo_root=tmp_path
        )


def test_config_rejects_target_override_and_memory(tmp_path):
    with pytest.raises(ExperimentConfigError, match="does not match the scenario target"):
        ExperimentConfig.from_dict(
            {**_config_payload(tmp_path), "target_bay": "bay11"}, repo_root=tmp_path
        )
    with pytest.raises(ExperimentConfigError, match="memory_enabled=true is not supported"):
        ExperimentConfig.from_dict(
            {**_config_payload(tmp_path), "memory_enabled": True}, repo_root=tmp_path
        )


def test_config_keeps_venv_python_path_and_validates_preflight(tmp_path):
    link = tmp_path / "venv-python"
    link.symlink_to(sys.executable)
    payload = {**_config_payload(tmp_path), "python_executable": str(link)}
    config = ExperimentConfig.from_dict(payload, repo_root=tmp_path)
    assert config.python_executable == link.absolute()
    assert config.preflight_problems() == ()


def test_experiment_ids_are_unique_and_repeatable(tmp_path):
    config = _config(tmp_path, experiment_id="base", repeat=3)
    assert config.experiment_ids() == ("base-r01", "base-r02", "base-r03")
    generated = ExperimentConfig.from_dict(
        {**_config_payload(tmp_path), "experiment_id": None, "repeat": 2}, repo_root=tmp_path
    ).experiment_ids()
    assert len(generated) == 2 and generated[0] != generated[1]


def _config_payload(tmp_path: Path) -> dict:
    return {
        "schema": "vln.experiment.config.v1",
        "experiment_id": "exp-test",
        "scenario_config": str(_scenario_config(tmp_path)),
        "output_root": str(tmp_path / "experiments"),
        "python_executable": sys.executable,
        "kernel_host": str(_kernel_host(tmp_path)),
        "timeout_s": 30.0,
    }


# ----------------------------------------------------------------------
# Success and failure episodes
# ----------------------------------------------------------------------


def test_success_run_saves_complete_episode_report_and_manifest(tmp_path):
    config, run = _run(tmp_path, _success_result("exp-test"))
    episode = run.episode
    assert episode["terminal_state"] == "COMPLETED"
    assert episode["parking_completed"] is True
    assert episode["stages"]["grounding"]["status"] == "READY"
    assert episode["stages"]["planning"]["status"] == "PLANNED"
    assert episode["stages"]["skill_graph"]["status"] == "GENERATED"
    assert episode["stages"]["kernel"]["status"] == "SESSION_CREATED"
    assert episode["stages"]["execution"]["status"] == "EXECUTED"
    assert episode["stages"]["final_verification"]["status"] == "VERIFIED"
    assert episode["stages"]["completion"]["status"] == "PARKING_COMPLETED"
    assert episode["flags"]["motion_executed"] is True
    assert episode["motion"]["executed_motion_count"] == 2
    assert episode["motion"]["movement_distance_m"] == 10.5
    assert episode["motion"]["collision_count"] == 0
    assert episode["model"]["task_understanding"]["model_duration_ms"] == 1234.5
    assert episode["model"]["token_usage"]["prompt_tokens"] == 100
    assert episode["model"]["token_usage"]["completion_tokens"] == 20
    assert episode["model"]["call_counts"]["observed_total"] == 6
    assert episode["execution"]["skill_execution_duration_ms"] == 70000.0
    assert run.paths.episode.is_file()
    assert run.paths.report_json.is_file()
    assert run.paths.report_md.is_file()
    assert run.paths.status.is_file()
    assert run.paths.command.is_file()

    report = load_json(run.paths.report_json)
    for key in (
        "experiment_id",
        "episode_id",
        "grounding_status",
        "planner_status",
        "kernel_status",
        "execution_status",
        "final_verification_status",
        "completion_status",
        "terminal_state",
        "motion",
        "token_usage",
    ):
        assert key in report
    assert report["durations"]["taichu_task_understanding_s"] == 1.234
    assert report["durations"]["taichu_total_s"] == "unavailable"
    assert report["durations"]["planner_s"] == "unavailable"

    manifest = _assert_manifest(run.paths)
    names = {entry["path"] for entry in manifest["files"]}
    assert "experiment_episode.json" in names
    assert "experiment_report.json" in names
    assert "production/result.json" in names
    assert "production/live_scene_snapshot.json" in names


def test_grounding_not_ready_is_archived_as_blocked(tmp_path):
    result = _success_result()
    result.update(
        {
            "status": "LIVE_GROUNDING_NOT_READY",
            "parking_completed": False,
            "live_grounding": {
                "grounding_status": "NOT_GROUNDED",
                "planning_readiness": "NOT_READY",
                "blocking_reasons": ["insufficient independent evidence"],
            },
            "live_planner": None,
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "insufficient independent evidence",
        }
    )
    config, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "BLOCKED"
    assert episode["termination_stage"] == "grounding"
    assert episode["stages"]["grounding"]["status"] == "NOT_READY"
    assert episode["stages"]["planning"]["status"] == "NOT_REACHED"
    assert episode["flags"]["session_created"] is False
    assert episode["flags"]["motion_executed"] is False
    assert episode["parking_completed"] is False
    summary = summarize_episodes([episode], root=run.paths.root)
    assert summary["counts"]["blocked_grounding"] == 1
    assert summary["rates"]["task_completion_rate"] == 0.0


def test_occupancy_conflict_is_distinguished_from_not_ready(tmp_path):
    result = _success_result()
    result.update(
        {
            "status": "LIVE_GROUNDING_NOT_READY",
            "parking_completed": False,
            "live_grounding": {
                "grounding_status": "AMBIGUOUS",
                "planning_readiness": "NOT_READY",
                "blocking_reasons": ["OCCUPANCY_CONFLICT: model and runtime disagree"],
            },
            "live_planner": None,
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "OCCUPANCY_CONFLICT",
        }
    )
    _, run = _run(tmp_path, result)
    assert run.episode["terminal_state"] == "BLOCKED"
    assert run.episode["stages"]["grounding"]["status"] == "CONFLICT"
    summary = summarize_episodes([run.episode], root=run.paths.root)
    assert summary["counts"]["blocked_occupancy_conflict"] == 1


def test_external_model_failure_is_distinguished(tmp_path):
    result = _success_result()
    result.update(
        {
            "status": "LIVE_GROUNDING_NOT_READY",
            "parking_completed": False,
            "live_task": {
                **result["live_task"],
                "understanding_status": "MODEL_CALL_FAILED",
            },
            "live_grounding": {
                "grounding_status": "MODEL_CALL_FAILED",
                "planning_readiness": "NOT_READY",
                "blocking_reasons": ["model_call_failed: ConnectionError"],
            },
            "live_planner": None,
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "model_call_failed: ConnectionError: connection refused",
        }
    )
    _, run = _run(tmp_path, result)
    assert run.episode["terminal_state"] == "EXTERNAL_UNAVAILABLE"
    assert run.episode["stages"]["task"]["status"] == "TASK_FAILED"


def test_preflight_failure_is_archived_without_launching(tmp_path):
    class MustNotRun:
        called = False

        def invoke(self, request):
            self.called = True
            raise AssertionError("invoker must not run after preflight failure")

    config = replace(_config(tmp_path), python_executable=tmp_path / "missing-python")
    invoker = MustNotRun()
    run = ExperimentRunner(config, invoker=invoker).run_one("preflight-fail")
    assert invoker.called is False
    assert run.episode["terminal_state"] == "FAILED"
    assert run.episode["termination_stage"] == "preflight"
    assert "python_executable" in (run.episode["termination_reason"] or "")
    assert run.paths.episode.is_file()


def test_planner_infeasible_is_preserved(tmp_path):
    result = _success_result()
    result.update(
        {
            "status": "LIVE_PLANNER_NOT_FEASIBLE",
            "parking_completed": False,
            "live_planner": {
                "status": "PLANNING_FAILED",
                "gate_status": "READY_FOR_PLANNER",
                "planner_status": "INFEASIBLE",
                "planner_call_count": 1,
                "blocking_reasons": ["INFEASIBLE_GEOMETRY: no endpoint"],
            },
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "INFEASIBLE_GEOMETRY: no endpoint",
        }
    )
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "BLOCKED"
    assert episode["termination_stage"] == "planning"
    assert episode["stages"]["planning"]["status"] == "INFEASIBLE"
    assert episode["planning"]["infeasible_reasons"] == ["INFEASIBLE_GEOMETRY: no endpoint"]
    assert episode["parking_completed"] is False


def test_graph_validation_failure_is_archived(tmp_path):
    result = _success_result()
    result["validation"] = {
        "graph_id": "graph-1",
        "graph_fingerprint": "sha-graph",
        "ok": False,
        "execution_ready": False,
        "issues": [{"code": "MISSING_INPUT", "severity": "error"}],
    }
    result.update(
        {
            "status": "GRAPH_INVALID",
            "parking_completed": False,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "MISSING_INPUT",
        }
    )
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "FAILED"
    assert episode["termination_stage"] == "skill_graph"
    assert episode["stages"]["skill_graph"]["status"] == "VALIDATION_FAILED"
    assert episode["flags"]["session_created"] is False


def test_kernel_authorization_failure_is_archived(tmp_path):
    result = _success_result()
    result.update(
        {
            "status": "FAIL",
            "parking_completed": False,
            "session": {
                "create": {
                    "accepted": False,
                    "capability_id": "session.create",
                    "error": "denied",
                }
            },
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "session.create failed: authorization denied",
        }
    )
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "FAILED"
    assert episode["termination_stage"] == "kernel"
    assert episode["stages"]["kernel"]["status"] == "AUTHORIZATION_FAILED"
    assert episode["parking_completed"] is False


def test_final_verification_failure_is_not_completion(tmp_path):
    result = _success_result()
    result["parking_completed"] = False
    result["final"]["verifier"].update(
        {
            "decision": "FINAL_PARKING_VERIFICATION_FAILED",
            "verification_passed": False,
            "failed_checks": ["position_tolerance"],
        }
    )
    result["final"]["gate"].update(
        {
            "decision": "NOT_COMPLETED",
            "parking_completed": False,
            "failed_checks": ["position_tolerance"],
            "reasons": ["position outside tolerance"],
        }
    )
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "FAILED"
    assert episode["termination_stage"] == "final_verification"
    assert episode["stages"]["final_verification"]["status"] == "VERIFICATION_FAILED"
    assert episode["stages"]["completion"]["status"] == "NOT_COMPLETED"
    assert episode["parking_completed"] is False


def test_parking_flag_without_completion_gate_is_not_success(tmp_path):
    result = _success_result()
    result["final"] = None
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "NOT_COMPLETED"
    assert episode["stages"]["completion"]["status"] == "NOT_COMPLETED"
    assert episode["flags"]["completion_gate_passed"] is False
    assert episode["parking_completed"] is False
    assert "ParkingCompletionGate" in (episode["termination_reason"] or "")


def test_safe_stop_is_not_completion(tmp_path):
    result = _success_result()
    result["parking_completed"] = False
    result["run_state"].update(
        {"status": "SAFE_STOP", "task_outcome": "SAFE_STOP", "error": "obstacle in corridor"}
    )
    result["final"] = None
    _, run = _run(tmp_path, result)
    episode = run.episode
    assert episode["terminal_state"] == "SAFE_STOP"
    assert episode["termination_stage"] == "execution"
    assert episode["stages"]["execution"]["status"] == "SAFE_STOP"
    assert episode["flags"]["safe_stop"] is True
    assert episode["parking_completed"] is False
    summary = summarize_episodes([episode], root=run.paths.root)
    assert summary["counts"]["safe_stop"] == 1
    assert summary["counts"]["completed"] == 0
    assert summary["rates"]["task_completion_rate"] == 0.0


def test_timeout_keeps_partial_episode(tmp_path):
    partial = _success_result()
    partial.update(
        {
            "status": "NOT_RUN",
            "parking_completed": False,
            "live_grounding": None,
            "live_planner": None,
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
        }
    )
    config, run = _run(
        tmp_path,
        partial,
        outcome=InvocationOutcome(exit_code=None, timed_out=True),
        write_scene=False,
    )
    episode = run.episode
    assert episode["terminal_state"] == "TIMEOUT"
    assert episode["last_completed_stage"] == "task"
    assert episode["motion"]["session_created"] is False
    assert episode["meta"]["result_available"] is True
    _assert_manifest(run.paths)


def test_invoker_exception_still_archives_process_error(tmp_path):
    _, run = _run(tmp_path, None, error=RuntimeError("boom"))
    episode = run.episode
    assert episode["terminal_state"] == "PROCESS_ERROR"
    assert episode["meta"]["result_available"] is False
    assert episode["parking_completed"] is False
    assert "RuntimeError: boom" in (episode["termination_reason"] or "")
    assert run.paths.episode.is_file()
    _assert_manifest(run.paths)


def test_cancelled_run_is_archived(tmp_path):
    _, run = _run(
        tmp_path,
        _success_result(),
        outcome=InvocationOutcome(exit_code=None, cancelled=True),
    )
    assert run.episode["terminal_state"] == "CANCELLED"
    assert run.episode["parking_completed"] is False


def test_existing_experiment_directory_is_not_overwritten(tmp_path):
    config, first = _run(tmp_path, _success_result())
    before = first.paths.episode.read_bytes()
    with pytest.raises(ExperimentIdConflict):
        ExperimentRunner(config, invoker=FakeInvoker(_success_result())).run_one("exp-test")
    assert first.paths.episode.read_bytes() == before


# ----------------------------------------------------------------------
# Summary and process invocation
# ----------------------------------------------------------------------


def test_summary_counts_all_terminals_and_computes_real_rates(tmp_path):
    config = _config(tmp_path)
    runner = ExperimentRunner(config, invoker=FakeInvoker(_success_result()))
    runner.run_one("run-success")

    blocked = _success_result()
    blocked.update(
        {
            "status": "LIVE_GROUNDING_NOT_READY",
            "parking_completed": False,
            "live_grounding": {
                "grounding_status": "NOT_GROUNDED",
                "planning_readiness": "NOT_READY",
                "blocking_reasons": ["unknown"],
            },
            "live_planner": None,
            "composition": None,
            "validation": None,
            "session": {},
            "kernel_authorizations": [],
            "run_state": None,
            "final": None,
            "error": "unknown",
        }
    )
    runner.invoker = FakeInvoker(blocked)
    runner.run_one("run-blocked")

    safe = _success_result()
    safe["parking_completed"] = False
    safe["run_state"].update(
        {"status": "SAFE_STOP", "task_outcome": "SAFE_STOP", "error": "obstacle"}
    )
    safe["final"] = None
    runner.invoker = FakeInvoker(safe)
    runner.run_one("run-safe-stop")

    summary_path = write_experiment_summary(config.output_root)
    summary = load_json(summary_path)
    assert summary["experiment_count"] == 3
    assert summary["counts"]["completed"] == 1
    assert summary["counts"]["blocked_grounding"] == 1
    assert summary["counts"]["safe_stop"] == 1
    assert summary["rates"]["task_completion_rate"] == pytest.approx(1 / 3)
    assert summary["rates"]["safe_stop_rate"] == pytest.approx(1 / 3)
    assert summary["rates"]["safety_block_rate"] == pytest.approx(2 / 3)
    assert summary["denominators"]["planning_reached"] == 2
    assert summary["rates"]["planning_success_rate"] == 1.0
    assert summary["durations_s"]["total"]["samples"] == 3
    assert summary["durations_s"]["total"]["sufficient_for_percentiles"] is True
    assert len(summary["episodes"]) == 3
    assert (config.output_root / "experiment_summary.md").is_file()


def test_single_experiment_marks_percentiles_insufficient(tmp_path):
    _, run = _run(tmp_path, _success_result())
    summary = summarize_episodes([run.episode], root=run.paths.root)
    assert summary["durations_s"]["total"]["samples"] == 1
    assert summary["durations_s"]["total"]["sufficient_for_percentiles"] is False
    assert "insufficient" in summary["durations_s"]["total"]["note"]


def test_scan_token_usage_deduplicates_nested_payloads(tmp_path):
    production = tmp_path / "production"
    _write_json(
        production / "sample.json",
        {
            "first": {
                "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15},
                "server_response": {
                    "usage": {
                        "prompt_tokens": 10,
                        "completion_tokens": 5,
                        "total_tokens": 15,
                    }
                },
            },
            "second": {
                "usage": {"prompt_tokens": 7, "completion_tokens": 3, "total_tokens": 10}
            },
        },
    )
    usage = scan_token_usage(production)
    assert usage["status"] == "AVAILABLE"
    assert usage["prompt_tokens"] == 17
    assert usage["completion_tokens"] == 8
    assert usage["total_tokens"] == 25


def test_compare_episodes_identifies_changed_dimensions(tmp_path):
    _, first = _run(tmp_path, _success_result(), experiment_id="cmp-a")
    second_episode = copy.deepcopy(first.episode)
    second_episode["experiment_id"] = "cmp-b"
    second_episode["scenario"]["target_bay"] = "bay11"
    second_episode["meta"]["model"]["max_new_tokens"] = 8192
    second_episode["skill_graph"]["detail"]["graph_id"] = "graph-2"
    comparison = compare_episodes(first.episode, second_episode)
    assert comparison["baseline"] == "cmp-a"
    assert comparison["candidate"] == "cmp-b"
    assert "target" in comparison["differences"]
    assert "model" in comparison["differences"]
    assert "skill_graph" in comparison["differences"]
    assert "scenario_config_hash" in comparison["dimensions"]["baseline"]["scenario"]


def test_invalid_result_json_is_archived_as_process_error(tmp_path):
    class InvalidJsonInvoker:
        def invoke(self, request):
            request.paths.production.mkdir(parents=True, exist_ok=True)
            (request.paths.production / "result.json").write_text("{not json", encoding="utf-8")
            return InvocationOutcome(exit_code=0)

    config = _config(tmp_path)
    run = ExperimentRunner(config, invoker=InvalidJsonInvoker()).run_one("bad-json")
    assert run.episode["terminal_state"] == "PROCESS_ERROR"
    assert run.episode["meta"]["result_available"] is False
    assert "not valid JSON" in (run.episode["termination_reason"] or "")
    assert run.paths.episode.is_file()


def test_production_command_targets_existing_entry_and_session(tmp_path):
    config = _config(tmp_path)
    paths = ExperimentPaths("cmd-test", tmp_path / "experiments" / "cmd-test")
    command = build_production_command(config, paths, "cmd-test")
    argv = list(command.argv)
    assert argv[0] == str(config.python_executable)
    assert argv[1].endswith("scripts/cap130102_graph_parking.py")
    assert "--live-planning" in argv
    assert "--scenario-config" in argv
    assert argv[argv.index("--session-id") + 1] == "cmd-test"
    assert argv[argv.index("--output-dir") + 1] == str(paths.production)
    assert command.cwd == REPO_ROOT


def test_subprocess_invoker_captures_logs_status_and_exit(tmp_path):
    config = _config(tmp_path)
    paths = ExperimentPaths("proc-test", tmp_path / "experiments" / "proc-test").reserve()
    script = (
        "import pathlib,sys,json\n"
        "p=pathlib.Path(sys.argv[1]); p.mkdir(parents=True, exist_ok=True)\n"
        "(p/'result.json').write_text(json.dumps({'status':'PASS','parking_completed':False}))\n"
        "print('production ran')\n"
        "sys.exit(3)\n"
    )
    from vln.experiment import ProductionCommand

    command = ProductionCommand(
        argv=(sys.executable, "-c", script, str(paths.production)),
        cwd=REPO_ROOT,
        session_id="proc-test",
    )
    request = ProductionRunRequest(
        config=config,
        paths=paths,
        command=command,
        timeout_s=30.0,
        env=os.environ.copy(),
    )
    outcome = SubprocessInvoker().invoke(request)
    assert outcome.exit_code == 3
    assert outcome.timed_out is False
    assert "production ran" in paths.stdout.read_text(encoding="utf-8")
    status = load_json(paths.status)
    assert status["state"] == "RUNNING"
    assert status["pid"] > 0
    assert (paths.production / "result.json").is_file()