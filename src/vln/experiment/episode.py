"""Build and persist the AB-03-06 experiment episode.

The episode is written for every run: completion, refusal, SAFE_STOP, timeout,
cancellation and process failure. It references the production artifacts in
place instead of copying large images or scene snapshots. The evidence section
records what each stage actually wrote, including missing collision evidence,
which is never converted into "zero collisions".
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Mapping, Optional

from .archive import (
    EXPERIMENT_EPISODE_SCHEMA,
    ExperimentPaths,
    artifact_ref,
    load_json,
    write_json_atomic,
)
from .classify import Classification
from .config import ExperimentConfig
from .stages import StageName, StageStatus

__all__ = ["build_episode", "write_episode"]

_STAGE_DIRECTORIES = ("approach", "alignment", "entry", "refinement")
_OBSERVATION_DIRECTORIES = (
    "approach",
    "alignment",
    "entry",
    "refinement",
    "target_binding",
    "target_verification",
    "goal_understanding",
)
_IMAGE_SUFFIXES = {".png", ".jpg", ".jpeg"}

COLLISION_EVIDENCE_CLEAR = "COMPLETE_NO_COLLISION"
COLLISION_EVIDENCE_COLLISION = "COMPLETE_COLLISION"
COLLISION_EVIDENCE_MISSING = "MISSING"
COLLISION_EVIDENCE_UNVERIFIABLE = "UNVERIFIABLE"


def _file_ref(root: Path, path: Path) -> Optional[str]:
    return artifact_ref(root, path) if path.is_file() else None


def _dir_ref(root: Path, path: Path) -> Optional[str]:
    return artifact_ref(root, path) if path.is_dir() else None


def _mapping(value: Any) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _transaction_stats(path: Path) -> dict:
    if not path.is_file():
        return {"available": False, "transactions": None, "samples": None}
    transactions = 0
    samples = 0
    try:
        with path.open("r", encoding="utf-8") as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    payload = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if not isinstance(payload, Mapping):
                    continue
                vehicle = payload.get("vehicle")
                if not isinstance(vehicle, Mapping):
                    continue
                transactions += 1
                records = vehicle.get("records")
                if isinstance(records, list):
                    samples += len(records)
    except OSError:
        return {"available": False, "transactions": None, "samples": None}
    return {"available": True, "transactions": transactions, "samples": samples}


def _image_count(directory: Path) -> Optional[int]:
    if not directory.is_dir():
        return None
    try:
        return sum(
            1
            for path in directory.rglob("*")
            if path.is_file() and path.suffix.lower() in _IMAGE_SUFFIXES
        )
    except OSError:
        return None


def _stage_evidence(root: Path, production: Path, name: str) -> dict:
    directory = production / name
    result_path = directory / "result.json"
    transactions_path = directory / "kernel_bridge_transactions.jsonl"
    result = load_json(result_path, default=None)
    result = result if isinstance(result, Mapping) else {}
    stats = _transaction_stats(transactions_path)
    return {
        "result": _file_ref(root, result_path),
        "result_available": result_path.is_file(),
        "transactions": _file_ref(root, transactions_path),
        "transactions_available": stats["available"],
        "transaction_count": stats["transactions"],
        "sample_count": stats["samples"],
        "status": result.get("status"),
        "decision": result.get("decision"),
        "kernel_executions": result.get("kernel_executions"),
        "collision_event_count": (
            len(result["collision_events"])
            if isinstance(result.get("collision_events"), list)
            else None
        ),
    }


def _collision_evidence(production: Path, motion: Mapping[str, Any]) -> dict:
    """Classify archived collision evidence without inventing a verdict.

    A missing record stays ``MISSING`` and an incomplete or contradictory
    record stays ``UNVERIFIABLE``. Only a well-formed record can yield a
    collision count, and the episode never reports an absent record as zero.
    """

    counts: list[int] = []
    sources: list[str] = []
    sensor_available: Optional[bool] = None
    evidence_gap: Optional[bool] = None

    final_payload = load_json(
        production / "final" / "collision_evidence.json", default=None
    )
    if isinstance(final_payload, Mapping):
        resolved = final_payload.get("resolved")
        if isinstance(resolved, Mapping):
            if isinstance(resolved.get("sensor_available"), bool):
                sensor_available = resolved["sensor_available"]
            if isinstance(resolved.get("evidence_gap"), bool):
                evidence_gap = resolved["evidence_gap"]
        task_events = final_payload.get("task_events")
        verification_events = final_payload.get("verification_events")
        if isinstance(task_events, list) and isinstance(verification_events, list):
            counts.append(len(task_events) + len(verification_events))
            sources.append("final/collision_evidence.json")
        elif "task_events" in final_payload or "verification_events" in final_payload:
            evidence_gap = True

    entry_payload = load_json(production / "entry" / "result.json", default=None)
    if isinstance(entry_payload, Mapping) and isinstance(
        entry_payload.get("collision_events"), list
    ):
        counts.append(len(entry_payload["collision_events"]))
        sources.append("entry/result.json")

    result_payload = load_json(production / "result.json", default=None)
    if isinstance(result_payload, Mapping):
        verifier_collision = _mapping(
            _mapping(_mapping(result_payload.get("final")).get("verifier")).get(
                "collision"
            )
        )
        if verifier_collision:
            if isinstance(verifier_collision.get("sensor_available"), bool):
                sensor_available = verifier_collision["sensor_available"]
            if isinstance(verifier_collision.get("evidence_gap"), bool):
                evidence_gap = verifier_collision["evidence_gap"]
            task_count = verifier_collision.get("task_event_count")
            verification_count = verifier_collision.get("verification_event_count")
            if (
                isinstance(task_count, int)
                and not isinstance(task_count, bool)
                and isinstance(verification_count, int)
                and not isinstance(verification_count, bool)
            ):
                counts.append(task_count + verification_count)
                sources.append("result.json#final.verifier.collision")

    motion_count = motion.get("collision_count")
    if isinstance(motion_count, bool) or not isinstance(motion_count, int):
        motion_count = None

    if sensor_available is False or evidence_gap is True:
        status = COLLISION_EVIDENCE_UNVERIFIABLE
        count = None
    elif not counts:
        status = COLLISION_EVIDENCE_MISSING
        count = None
    elif len(set(counts)) > 1:
        status = COLLISION_EVIDENCE_UNVERIFIABLE
        count = None
    elif motion_count is not None and motion_count != counts[0]:
        status = COLLISION_EVIDENCE_UNVERIFIABLE
        count = None
    else:
        count = counts[0]
        status = (
            COLLISION_EVIDENCE_CLEAR
            if count == 0
            else COLLISION_EVIDENCE_COLLISION
        )
    return {
        "status": status,
        "count": count,
        "sources": sources,
        "sensor_available": sensor_available,
        "evidence_gap": evidence_gap,
        "verifier_collision_count": motion_count,
    }


def _evidence(
    *,
    root: Path,
    production: Path,
    classification: Classification,
) -> dict:
    stage_rows = {
        name: _stage_evidence(root, production, name)
        for name in _STAGE_DIRECTORIES
    }
    observations = {}
    for name in _OBSERVATION_DIRECTORIES:
        directory = production / name
        if not directory.is_dir():
            continue
        observations[name] = {
            "directory": _dir_ref(root, directory),
            "image_count": _image_count(directory),
        }
    entry_result = production / "entry" / "result.json"
    entry_transactions = production / "entry" / "kernel_bridge_transactions.jsonl"

    model_io_candidates = (
        production / "live_parking_task.json",
        production / "goal_understanding" / "result.json",
        production / "target_binding" / "binding_round.json",
        production / "target_binding" / "binding_attempts.json",
        production / "target_binding" / "all_evidence.json",
        production / "target_verification" / "verification.json",
        production / "target_verification" / "result.json",
        production / "graph" / "live_grounding.json",
        production / "graph" / "live_grounding_after_reobserve.json",
    )
    graph_candidates = (
        production / "graph" / "graph.json",
        production / "graph" / "execution_plan.json",
        production / "graph" / "composition.json",
        production / "graph" / "validation.json",
        production / "graph" / "validation_declared_only.json",
        production / "graph" / "graph_run_state.json",
        production / "graph" / "motion_ledger.json",
        production / "graph" / "live_occupancy.json",
        production / "graph" / "live_scene_constraints.json",
        production / "graph" / "live_scene_geometry_model.json",
        production / "graph" / "live_runtime_state.json",
        production / "graph" / "scene_targets.json",
    )
    final_candidates = (
        production / "final" / "final_verification_result.json",
        production / "final" / "completion_gate_decision.json",
        production / "final" / "completion_gate_request.json",
        production / "final" / "carla_final_state.json",
        production / "final" / "collision_evidence.json",
        production / "final" / "obstacle_evidence.json",
        production / "final" / "session_final.json",
        production / "final" / "kernel_correlations.json",
        production / "final" / "artifact_chain.json",
    )

    return {
        "policy": "referenced_in_place_not_copied",
        "production_dir": _dir_ref(root, production),
        "scene": {
            "snapshot": _file_ref(root, production / "live_scene_snapshot.json"),
            "world_identity": dict(
                _mapping(
                    _mapping(
                        load_json(
                            production / "live_scene_snapshot.json", default=None
                        )
                    ).get("world_identity")
                )
            ),
        },
        "task": {
            "live_task": _file_ref(root, production / "live_parking_task.json"),
            "goal_understanding": _file_ref(
                root, production / "goal_understanding" / "result.json"
            ),
        },
        "graph": {
            path.stem: _file_ref(root, path) for path in graph_candidates
        },
        "stages": stage_rows,
        "kernel": {
            "session_id": classification.execution.get("session_id"),
            "session_create": dict(classification.stages[StageName.KERNEL].detail),
            "context_revision": classification.stages[StageName.KERNEL].detail.get(
                "context_revision"
            ),
            "authorization_count": classification.motion.get("authorization_count"),
            "authorized_request_ids": list(
                classification.motion.get("authorized_request_ids") or []
            ),
            "session_close": dict(
                _mapping(classification.execution.get("session_close"))
            ),
            "production_result": _file_ref(root, production / "result.json"),
            "motion_ledger": _file_ref(root, production / "graph" / "motion_ledger.json"),
            "kernel_correlations": _file_ref(
                root, production / "final" / "kernel_correlations.json"
            ),
            "entry_authorization": _file_ref(
                root, production / "entry" / "entry_authorization.json"
            ),
            "entry_rounds": _file_ref(root, production / "entry" / "entry_rounds.json"),
        },
        "collision": _collision_evidence(production, classification.motion),
        "observations": observations,
        "model_io": {
            "refs": [
                _file_ref(root, path) for path in model_io_candidates if path.is_file()
            ],
            "target_binding_dir": _dir_ref(root, production / "target_binding"),
            "planner_bridge_log": _file_ref(
                root, production / "planner_bridge_stderr.log"
            ),
        },
        "final": {path.stem: _file_ref(root, path) for path in final_candidates},
        "learning": {
            "ingest_scan_root": ".",
            "episode_root_for_ingest": _dir_ref(root, production),
            "entry_result_available": entry_result.is_file(),
            "entry_transactions_available": entry_transactions.is_file(),
            "discoverable_by_trajectory_ingest": entry_result.is_file(),
            "entry_trajectory_available": entry_transactions.is_file(),
        },
    }


def build_episode(
    *,
    config: ExperimentConfig,
    experiment_id: str,
    task_id: str | None = None,
    paths: ExperimentPaths,
    classification: Classification,
    reproducibility: Mapping[str, Any],
    started_utc: str,
    finished_utc: str,
    duration_s: float,
    result_available: bool,
) -> dict:
    stages = classification.stages
    completion = stages[StageName.COMPLETION]
    parking_completed = completion.status == StageStatus.PARKING_COMPLETED
    termination = classification.termination
    production_result = paths.production / "result.json"
    production_episode = paths.production / "episode.json"
    git_state = dict(reproducibility.get("code") or {})
    carla = dict(reproducibility.get("carla") or {})
    resolved_task_id = task_id or config.scenario.scenario_id
    evidence = _evidence(
        root=paths.root, production=paths.production, classification=classification
    )
    physical_session_id = classification.execution.get("session_id")
    identity = {
        "experiment_id": experiment_id,
        "episode_id": f"{experiment_id}-ep01",
        "task_id": resolved_task_id,
        "scenario_id": config.scenario.scenario_id,
        "target_bay": config.scenario.target_bay,
        "target_slot_node": config.scenario.target_slot_node,
        "config_sha256": config.config_sha256,
        "requested_session_id": experiment_id,
        "physical_run_id": physical_session_id,
        "production_dir": _dir_ref(paths.root, paths.production),
    }
    return {
        "schema": EXPERIMENT_EPISODE_SCHEMA,
        "experiment_id": experiment_id,
        "episode_id": f"{experiment_id}-ep01",
        "task_id": resolved_task_id,
        "created_at_utc": finished_utc,
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "duration_s": round(duration_s, 3),
        "terminal_state": classification.terminal_state,
        "termination": dict(termination),
        "last_completed_stage": classification.last_completed_stage,
        "termination_stage": termination.get("stage"),
        "termination_reason": termination.get("reason"),
        "termination_code": termination.get("code"),
        "parking_completed": parking_completed,
        "identity": identity,
        "physical_run": {
            "requested_session_id": experiment_id,
            "session_id": physical_session_id,
            "production_dir": _dir_ref(paths.root, paths.production),
            "started_utc": started_utc,
            "finished_utc": finished_utc,
            "duration_s": round(duration_s, 3),
            "exit_code": termination.get("exit_code"),
            "timed_out": termination.get("timed_out"),
            "cancelled": termination.get("cancelled"),
            "timeout_s": termination.get("timeout_s"),
        },
        "meta": {
            "experiment_id": experiment_id,
            "episode_id": f"{experiment_id}-ep01",
            "task_id": resolved_task_id,
            "schema": EXPERIMENT_EPISODE_SCHEMA,
            "scenario_id": config.scenario.scenario_id,
            "map": config.map,
            "instruction": config.instruction,
            "target_bay": config.scenario.target_bay,
            "target_slot_node": config.scenario.target_slot_node,
            "config_sha256": config.config_sha256,
            "config_snapshot": artifact_ref(paths.root, paths.config_snapshot),
            "reproducibility": artifact_ref(paths.root, paths.reproducibility),
            "git_branch": git_state.get("branch"),
            "git_commit": git_state.get("commit"),
            "git_dirty": git_state.get("dirty"),
            "model": dict(reproducibility.get("model") or {}),
            "carla": carla,
            "memory": dict(reproducibility.get("memory") or {}),
            "random_seed": reproducibility.get("random_seed"),
            "tags": list(config.tags),
            "notes": config.notes,
            "result_available": result_available,
        },
        "scenario": {
            "scenario_id": config.scenario.scenario_id,
            "scenario_config": str(config.scenario_config),
            "scenario_config_hash": config.scenario.config_hash,
            "start_node": config.scenario.start_node,
            "start_previous_node": config.scenario.start_previous_node,
            "spawn": dict(config.scenario.spawn),
            "target_bay": config.scenario.target_bay,
            "target_slot_node": config.scenario.target_slot_node,
            "parked_obstacle_bay": config.scenario.parked_obstacle_bay,
        },
        "flags": {
            "scene_ready": stages[StageName.SCENE].status == StageStatus.SCENE_READY,
            "task_understood": stages[StageName.TASK].status == StageStatus.TASK_UNDERSTOOD,
            "grounding_ready": stages[StageName.GROUNDING].status == StageStatus.READY,
            "planning_feasible": stages[StageName.PLANNING].status == StageStatus.PLANNED,
            "graph_validated": stages[StageName.SKILL_GRAPH].status == StageStatus.GENERATED,
            "session_created": (
                stages[StageName.KERNEL].status == StageStatus.SESSION_CREATED
                or stages[StageName.KERNEL].detail.get("session_created") is True
            ),
            "motion_authorized": classification.motion.get("authorization_count", 0) > 0,
            "motion_executed": bool(classification.motion.get("motion_executed")),
            "final_verified": stages[StageName.FINAL_VERIFICATION].status
            == StageStatus.VERIFIED,
            "completion_gate_passed": parking_completed,
            "parking_completed": parking_completed,
            "safe_stop": stages[StageName.EXECUTION].status == StageStatus.SAFE_STOP,
            "collision_count": evidence["collision"]["count"],
            "collision_evidence_status": evidence["collision"]["status"],
        },
        "stages": {name: record.to_dict() for name, record in stages.items()},
        "motion": dict(classification.motion),
        "model": dict(classification.model),
        "planning": dict(classification.planning),
        "skill_graph": dict(classification.skill_graph),
        "execution": dict(classification.execution),
        "final_verification": dict(classification.final_verification),
        "completion": dict(classification.completion),
        "reproducibility": dict(reproducibility),
        "evidence": evidence,
        "artifacts": {
            "root": ".",
            "production_dir": artifact_ref(paths.root, paths.production),
            "production_result": (
                artifact_ref(paths.root, production_result)
                if production_result.is_file()
                else None
            ),
            "production_episode": (
                artifact_ref(paths.root, production_episode)
                if production_episode.is_file()
                else None
            ),
            "production_command": artifact_ref(paths.root, paths.command),
            "stdout_log": artifact_ref(paths.root, paths.stdout),
            "stderr_log": artifact_ref(paths.root, paths.stderr),
            "config_snapshot": artifact_ref(paths.root, paths.config_snapshot),
            "reproducibility": artifact_ref(paths.root, paths.reproducibility),
            "artifact_manifest": artifact_ref(paths.root, paths.manifest),
            "report_json": artifact_ref(paths.root, paths.report_json),
            "report_markdown": artifact_ref(paths.root, paths.report_md),
        },
        "limitations": list(classification.limitations),
    }


def write_episode(paths: ExperimentPaths, episode: Mapping[str, Any]) -> Path:
    return write_json_atomic(paths.episode, dict(episode))