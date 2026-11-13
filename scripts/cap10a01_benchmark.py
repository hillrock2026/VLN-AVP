#!/usr/bin/env python3
"""CAP-10A-01 multi-scenario real CARLA parking benchmark.

Runs the existing nine-stage live parking driver once per scenario from the
data-driven manifest. Each run gets a fresh CARLA world reset and a new
Agent-Kernel Session. The runner never supplies model answers, routes or
trajectories; all vehicle motion still passes through the existing Kernel
authorization and execution bridge.

Run with the CARLA Python interpreter (this process needs the carla module):
  /home/gaosong/workspace/.venv-carla010/bin/python scripts/cap10a01_benchmark.py ...
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla.parking_scenarios import (  # noqa: E402
    ParkingScenario,
    load_scenario_manifest,
    scenario_config_hash,
)
from vln.carla.route_arbitration import (  # noqa: E402
    ApproachContinuationMode,
)
from vln.observability.model_calls import (  # noqa: E402
    model_http_rows,
    model_http_stats,
    read_trace_jsonl,
)

DEFAULT_MANIFEST = REPO_ROOT / "configs" / "cap10a01_scenarios.json"
DEFAULT_OUTPUT = REPO_ROOT / "docs" / "evidence" / "vln-avp-cap-10a-01"
DEFAULT_KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap09a02-kernel-host-build/kernel_host"
)
PIPELINE_STAGES = (
    "GOAL_UNDERSTANDING",
    "TARGET_BINDING",
    "APPROACH",
    "TARGET_VERIFICATION",
    "ALIGNMENT",
    "ENTRY",
    "POSE_REFINEMENT",
    "FINAL_VERIFICATION",
    "COMPLETION",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _world_snapshot(world) -> dict:
    return {
        "map": world.get_map().name,
        "actor_count": len(world.get_actors()),
        "vln_actors": [
            {
                "id": actor.id,
                "type_id": actor.type_id,
                "role_name": actor.attributes.get("role_name"),
            }
            for actor in world.get_actors()
            if str(actor.attributes.get("role_name", "")).startswith("vln_")
        ],
        "synchronous_mode": world.get_settings().synchronous_mode,
        "fixed_delta_seconds": world.get_settings().fixed_delta_seconds,
    }


def _reset_world(client, run_dir: Path, scenario_id: str) -> dict:
    before = _world_snapshot(client.get_world())
    client.load_world("UndergroundCarPark")
    time.sleep(2.0)
    after = _world_snapshot(client.get_world())
    record = {
        "scenario_id": scenario_id,
        "command": "carla.Client.load_world('UndergroundCarPark')",
        "before": before,
        "after": after,
        "clean_after_reset": not after["vln_actors"],
        "utc": _utc_now(),
    }
    _write_json(run_dir / "world_reset.json", record)
    if not after["map"].endswith("UndergroundCarPark"):
        raise RuntimeError(f"CARLA world did not load UndergroundCarPark: {after['map']}")
    if after["vln_actors"]:
        raise RuntimeError(f"CARLA world still has vln actors after reset: {after['vln_actors']}")
    return record


def _session_id(
    scenario_id: str, run_index: int, run_tag: str | None = None
) -> str:
    clean = re.sub(r"[^A-Za-z0-9_-]+", "-", scenario_id).strip("-")
    suffix = "" if not run_tag else f"-{run_tag}"
    return f"cap10a01-{clean}-r{run_index}{suffix}"


def _first_stage_failure(result: dict) -> tuple[str | None, str | None]:
    stage_results = (result.get("parking_state") or {}).get("stage_results") or {}
    completed = list((result.get("parking_state") or {}).get("completed_stages") or ())
    first_failure = None
    last_success = completed[-1] if completed else None
    for stage in PIPELINE_STAGES:
        value = stage_results.get(stage)
        if isinstance(value, dict) and value.get("ok") is False:
            first_failure = stage
            break
    if first_failure is None and result.get("entry_exit_code") not in (None, 0):
        first_failure = "ENTRY"
    return last_success, first_failure


def _model_call_rows(result: dict) -> list[dict]:
    rows: list[dict] = []
    goal = (result.get("goal_understanding") or {}).get("attempts") or []
    for attempt in goal:
        request = attempt.get("request") or {}
        rows.append(
            {
                "stage": "GOAL_UNDERSTANDING",
                "request_id": request.get("request_id"),
                "context_revision": request.get("context_revision"),
                "image_path": (attempt.get("observation") or {}).get("raw_image"),
                "prompt": request.get("final_prompt"),
                "prompt_sha256": request.get("final_prompt_sha256"),
                "raw_output": attempt.get("raw_output"),
                "parsed": attempt.get("parsed"),
                "server_response_id": attempt.get("server_response_id"),
            }
        )
    binding = (result.get("target_binding") or {}).get("attempts")
    if binding is None:
        binding_path = (result.get("target_binding") or {}).get("binding_path")
        if binding_path:
            try:
                payload = json.loads(Path(binding_path).read_text(encoding="utf-8"))
                binding = payload.get("attempts") or []
            except (OSError, ValueError):
                binding = []
    for attempt in binding or []:
        rows.append(
            {
                "stage": "TARGET_BINDING",
                "attempt": attempt.get("attempt"),
                "view": attempt.get("view"),
                "raw_output": attempt.get("model_text"),
                "binding": attempt.get("binding"),
            }
        )
    approach = ((result.get("approach") or {}).get("result") or {}).get("rounds") or []
    for round_record in approach:
        request = round_record.get("request") or {}
        decision = round_record.get("decision") or {}
        recovery = round_record.get("visual_recovery") or {}
        attempts = recovery.get("attempts") or []
        for attempt in attempts:
            attempt_request = attempt.get("request") or {}
            attempt_decision = attempt.get("decision") or {}
            rows.append(
                {
                    "stage": "APPROACH_RECOVERY",
                    "round": round_record.get("round"),
                    "attempt": attempt.get("attempt"),
                    "phase": attempt.get("phase"),
                    "request_id": attempt_request.get("planner_request_id"),
                    "context_revision": attempt_request.get(
                        "planner_context_revision"
                    ),
                    "image_path": attempt_request.get("image_path"),
                    "prompt": attempt_request.get("final_prompt"),
                    "prompt_sha256": attempt_request.get("final_prompt_sha256"),
                    "raw_output": attempt_decision.get("raw_model_output"),
                    "intent": attempt_decision.get("intent"),
                    "planner_error": attempt.get("planner_error"),
                    "server_response_id": attempt_request.get(
                        "server_response_id"
                    ),
                }
            )
        if attempts:
            # The round-level ``request`` already points at the last recovery
            # attempt; emitting it again would double count that HTTP call.
            continue
        rows.append(
            {
                "stage": "APPROACH",
                "round": round_record.get("round"),
                "request_id": request.get("planner_request_id"),
                "context_revision": request.get("planner_context_revision"),
                "image_path": request.get("image_path"),
                "prompt": request.get("final_prompt"),
                "prompt_sha256": request.get("final_prompt_sha256"),
                "raw_output": decision.get("raw_model_output"),
                "intent": decision.get("intent"),
                "arbitration": round_record.get("arbitration"),
                "execution": round_record.get("execution"),
                "server_response_id": request.get("server_response_id"),
            }
        )
    verification = (result.get("verification") or {}).get("attempts") or []
    for attempt in verification:
        for request, action, observation in zip(
            attempt.get("requests") or (),
            attempt.get("actions") or (),
            attempt.get("observations") or (),
        ):
            rows.append(
                {
                    "stage": "TARGET_VERIFICATION",
                    "observation_id": request.get("observation_id"),
                    "request_id": request.get("request_id"),
                    "context_revision": request.get("context_revision"),
                    "image_path": (observation or {}).get("image_path"),
                    "prompt": request.get("final_prompt"),
                    "prompt_sha256": request.get("final_prompt_sha256"),
                    "raw_output": (observation or {}).get("model_text"),
                    "action": action,
                    "server_response_id": (observation or {}).get("server_response_id"),
                }
            )
    return rows


def _model_call_evidence(
    result: dict, run_dir: Path
) -> tuple[list[dict], dict | None, str]:
    """Use the real trace when present; label any evidence-only fallback."""

    evidence_rows = _model_call_rows(result)
    trace_path = run_dir / "trace.jsonl"
    if not trace_path.is_file():
        return evidence_rows, None, "evidence_fallback_no_trace"
    http_rows = model_http_rows(read_trace_jsonl(trace_path), evidence_rows)
    return http_rows, model_http_stats(http_rows), "trace.model.http"


def _metrics(result: dict, scenario: ParkingScenario, run_dir: Path, exit_code: int) -> dict:
    verifier = ((result.get("final") or {}).get("verifier") or {})
    gate = ((result.get("final") or {}).get("gate") or {})
    measurement = verifier.get("measurement") or {}
    collision = verifier.get("collision") or {}
    parking_state = result.get("parking_state") or {}
    recovery = parking_state.get("recovery_state") or {}
    connections = result.get("connections") or []
    spawn = next(
        (item for item in connections if str(item.get("label", "")).startswith("SPAWN_")),
        None,
    )
    approach_rounds = ((result.get("approach") or {}).get("result") or {}).get("rounds") or []
    verification_attempts = (result.get("verification") or {}).get("attempts") or []
    goal_attempts = (result.get("goal_understanding") or {}).get("attempts") or []
    binding_attempts = (result.get("target_binding") or {}).get("attempts") or []
    if not binding_attempts:
        binding_path = (result.get("target_binding") or {}).get("binding_path")
        if binding_path and Path(binding_path).is_file():
            try:
                binding_attempts = json.loads(
                    Path(binding_path).read_text(encoding="utf-8")
                ).get("attempts") or []
            except (OSError, ValueError):
                binding_attempts = []
    model_rows, model_stats, model_calls_source = _model_call_evidence(
        result, run_dir
    )
    model_calls = (
        len(model_rows)
        if model_stats is None
        else int(model_stats.get("requests") or 0)
    )
    bridge_log = run_dir / "planner_bridge_stderr.log"
    planner_calls = 0
    planner_latency_ms = 0.0
    if bridge_log.is_file():
        text = bridge_log.read_text(encoding="utf-8", errors="replace")
        planner_calls = len(re.findall(r"planner model call completed", text))
        planner_latency_ms = sum(
            float(value) for value in re.findall(r"latency_ms=([0-9]+(?:\.[0-9]+)?)", text)
        )
    run_log = run_dir / "run.log"
    moved = []
    if run_log.is_file():
        text = run_log.read_text(encoding="utf-8", errors="replace")
        moved = [float(value) for value in re.findall(r"moved_m=([0-9]+(?:\.[0-9]+)?)", text)]
    start = result.get("started_utc")
    finish = result.get("finished_utc")
    wall = None
    try:
        wall = round(
            (datetime.fromisoformat(finish) - datetime.fromisoformat(start)).total_seconds(),
            3,
        )
    except (TypeError, ValueError):
        pass
    last_success, first_failure = _first_stage_failure(result)
    entry_result = result.get("entry_result") or {}
    cleanup = entry_result.get("cleanup") or result.get("cleanup") or {}
    memory = result.get("memory") or {}
    binding_metadata = (
        (result.get("target_binding") or {}).get("binding_metadata") or {}
    )
    return {
        "scenario_id": scenario.scenario_id,
        "scenario_config_hash": scenario.config_hash,
        "session_id": result.get("session_id"),
        "session_close": (
            ((result.get("session") or {}).get("close") or {}).get("session_state")
        ),
        "context_revision_final": (
            ((result.get("session") or {}).get("get") or {}).get("context_revision")
        ),
        "exit_code": exit_code,
        "result_status": result.get("status"),
        "experiment_status": result.get("experiment_status"),
        "parking_completed": result.get("parking_completed"),
        "map": (result.get("final") or {}).get("carla_state", {}).get("map"),
        "target_bay": binding_metadata.get("bay_id"),
        "target_slot_node": binding_metadata.get("slot_node_id"),
        "start_node": scenario.start_node,
        "configured_spawn": dict(scenario.spawn),
        "spawn_connection": spawn,
        "memory": {
            "enabled": memory.get("enabled"),
            "retrieval_status": memory.get("retrieval_status"),
            "first_prompt_contains_experience": memory.get("first_prompt_contains_experience"),
        },
        "goal_decision": (((goal_attempts[0].get("evaluated") if goal_attempts else {}) or {}).get("decision")),
        "binding_attempts": len(binding_attempts),
        "binding_first_status": ((binding_attempts[0].get("binding") or {}).get("status") if binding_attempts else None),
        "approach_rounds": len(approach_rounds),
        "verification_requests": sum(len(item.get("requests") or ()) for item in verification_attempts),
        "model_calls": model_calls,
        "model_calls_source": model_calls_source,
        "model_http_requests": (
            None if model_stats is None else model_stats["requests"]
        ),
        "model_http_successes": (
            None if model_stats is None else model_stats["successes"]
        ),
        "model_http_failures": (
            None if model_stats is None else model_stats["failures"]
        ),
        "model_responses_received": (
            None if model_stats is None else model_stats["responses_received"]
        ),
        "model_calls_by_stage": (
            None if model_stats is None else model_stats["by_stage"]
        ),
        "model_prompt_tokens": (
            None if model_stats is None else model_stats["prompt_tokens"]
        ),
        "model_completion_tokens": (
            None if model_stats is None else model_stats["completion_tokens"]
        ),
        "model_http_p50_ms": (
            None
            if model_stats is None
            else model_stats["duration_ms"]["p50"]
        ),
        "planner_bridge_calls": planner_calls,
        "planner_latency_ms": round(planner_latency_ms, 3),
        "wall_s": wall,
        "motion_segments": len(moved),
        "total_distance_m": round(sum(moved), 3),
        "recovery_used": recovery.get("used"),
        "recovery_attempts": recovery.get("attempts"),
        "collision_task_events": collision.get("task_event_count"),
        "collision_verification_events": collision.get("verification_event_count"),
        "verifier_decision": verifier.get("decision"),
        "verifier_checks_passed": sum(1 for value in (verifier.get("checks") or {}).values() if value is True),
        "verifier_checks_total": len(verifier.get("checks") or {}),
        "gate_decision": gate.get("decision"),
        "center_distance_m": measurement.get("distance_to_center_m"),
        "heading_error_deg": measurement.get("heading_error_deg"),
        "lateral_error_m": measurement.get("lateral_error_m"),
        "longitudinal_error_m": measurement.get("longitudinal_error_m"),
        "boundary_clearance_m": measurement.get("boundary_clearance_m"),
        "obstacle_clearance_m": measurement.get("obstacle_clearance_m"),
        "final_speed_mps": measurement.get("speed_mps"),
        "last_success_stage": last_success,
        "first_failure_stage": first_failure,
        "entry_exit_code": result.get("entry_exit_code"),
        "entry_status": entry_result.get("status"),
        "entry_decision": entry_result.get("decision"),
        "entry_error": entry_result.get("error"),
        "cleanup": cleanup,
        "model_parameters": (result.get("planner_bridge") or {}).get("ready"),
        "host_sha256": (result.get("host") or {}).get("sha256"),
    }


def _classify(metrics: dict, result: dict | None, process_error: str | None) -> tuple[str, list[str]]:
    reasons: list[str] = []
    if process_error:
        return "INFRASTRUCTURE_ERROR", [process_error]
    if result is None:
        return "INFRASTRUCTURE_ERROR", ["no result.json was produced"]
    if result.get("experiment_status") == "INVALID_EXPERIMENT_SETUP":
        return "INVALID_RUN", [result.get("error") or "invalid experiment setup"]
    error_text = str(result.get("error") or "")
    if "spawn failed" in error_text:
        return "INVALID_RUN", [f"scenario spawn failed: {error_text}"]
    verifier_ok = (
        metrics["verifier_decision"] == "FINAL_PARKING_VERIFIED"
        and metrics["verifier_checks_passed"] == metrics["verifier_checks_total"]
        and metrics["verifier_checks_total"] == 30
    )
    gate_ok = metrics["gate_decision"] == "PARKING_COMPLETED"
    collision_count = (metrics["collision_task_events"] or 0) + (
        metrics["collision_verification_events"] or 0
    )
    cleanup = metrics.get("cleanup") or {}
    cleanup_ok = cleanup.get("leftover_vln_actors") in (0, None)
    if (
        result.get("parking_completed") is True
        and verifier_ok
        and gate_ok
        and collision_count == 0
        and cleanup_ok
    ):
        return "SUCCESS", []
    if result.get("parking_completed") is True:
        if not verifier_ok:
            reasons.append("verifier did not pass 30/30")
        if not gate_ok:
            reasons.append("completion gate did not issue PARKING_COMPLETED")
        if collision_count:
            reasons.append(f"collision events={collision_count}")
        if not cleanup_ok:
            reasons.append(f"leftover_vln_actors={cleanup.get('leftover_vln_actors')}")
        return "PARTIAL", reasons
    status = result.get("status")
    if status == "SAFE_STOP":
        return "SAFETY_STOP", [result.get("error") or "safe stop"]
    if status == "INVALID_EXPERIMENT_SETUP":
        return "INVALID_RUN", [result.get("error") or "invalid experiment setup"]
    entry_error = (result.get("entry_result") or {}).get("error")
    reasons.append(
        entry_error
        or result.get("error")
        or f"result status={status}"
    )
    return "FAILED", reasons


def _write_run_evidence(run_dir: Path, result: dict) -> None:
    final = result.get("final") or {}
    _write_json(run_dir / "session.json", {key: (result.get("session") or {}).get(key) for key in ("get", "close", "get_after_close")})
    _write_json(run_dir / "initial_state.json", {
        "scenario_config": result.get("scenario_config"),
        "start_node": result.get("start_node"),
        "spawn_connection": next((item for item in (result.get("connections") or []) if str(item.get("label", "")).startswith("SPAWN_")), None),
        "target": (result.get("target_binding") or {}).get("binding_metadata"),
        "parked_obstacle": result.get("parked_obstacle"),
    })
    _write_json(run_dir / "final_state.json", final.get("carla_state"))
    _write_json(run_dir / "verifier.json", final.get("verifier"))
    _write_json(run_dir / "completion_gate.json", final.get("gate"))
    rows, _stats, _source = _model_call_evidence(result, run_dir)
    with open(run_dir / "model_calls.jsonl", "w", encoding="utf-8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False) + "\n")
    trace = []
    for stage in ("approach", "alignment", "entry", "refinement"):
        path = run_dir / stage / "kernel_bridge_transactions.jsonl"
        if not path.is_file():
            continue
        for line in path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            record = json.loads(line)
            record["stage"] = stage
            trace.append(record)
    with open(run_dir / "execution_trace.jsonl", "w", encoding="utf-8") as handle:
        for record in trace:
            handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def _run_one(
    *,
    client,
    scenario: ParkingScenario,
    output_root: Path,
    kernel_host: Path,
    python: str,
    timeout_s: float,
    run_index: int,
    continuation: str,
    run_tag: str | None = None,
) -> dict:
    run_id = f"{scenario.scenario_id}-r{run_index:02d}"
    if run_tag:
        run_id = f"{run_id}-{run_tag}"
    run_dir = output_root / scenario.scenario_id / f"run_{run_index:02d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    scenario_path = run_dir / "scenario_config.json"
    _write_json(scenario_path, scenario.to_dict())
    reset = _reset_world(client, run_dir, scenario.scenario_id)
    session_id = _session_id(scenario.scenario_id, run_index, run_tag)
    command = [
        python,
        str(REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"),
        "--kernel-host", str(kernel_host),
        "--output-dir", str(run_dir),
        "--session-id", session_id,
        "--scenario-config", str(scenario_path),
        "--experiment-group", "baseline",
        "--python", python,
        "--approach-continuation", continuation,
    ]
    env = os.environ.copy()
    env["PYTHONPATH"] = str(REPO_ROOT / "src") + os.pathsep + str(REPO_ROOT / "scripts")
    log_path = run_dir / "run.log"
    process_error = None
    started = time.monotonic()
    try:
        with open(log_path, "w", encoding="utf-8") as log:
            completed = subprocess.run(
                command,
                cwd=str(REPO_ROOT),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=timeout_s,
            )
        exit_code = completed.returncode
    except subprocess.TimeoutExpired:
        exit_code = None
        process_error = f"live parking run timed out after {timeout_s} s"
    except Exception as error:  # infrastructure, not a capability result
        exit_code = None
        process_error = f"{type(error).__name__}: {error}"
    elapsed = round(time.monotonic() - started, 3)
    after = _world_snapshot(client.get_world())
    result = None
    result_path = run_dir / "result.json"
    if result_path.is_file():
        try:
            result = json.loads(result_path.read_text(encoding="utf-8"))
        except ValueError as error:
            process_error = f"result.json is not valid JSON: {error}"
    metrics = (
        _metrics(result, scenario, run_dir, exit_code)
        if result is not None
        else {
            "scenario_id": scenario.scenario_id,
            "scenario_config_hash": scenario.config_hash,
            "session_id": session_id,
            "exit_code": exit_code,
            "result_status": None,
            "target_bay": scenario.target_bay,
            "target_slot_node": scenario.target_slot_node,
            "start_node": scenario.start_node,
            "configured_spawn": dict(scenario.spawn),
            "elapsed_s": elapsed,
        }
    )
    status, reasons = _classify(metrics, result, process_error)
    summary = {
        "schema": "vln.cap10a01.run.v1",
        "run_id": run_id,
        "scenario_id": scenario.scenario_id,
        "session_id": session_id,
        "status": status,
        "reasons": reasons,
        "process_error": process_error,
        "exit_code": exit_code,
        "elapsed_s": elapsed,
        "scenario": scenario.to_dict(),
        "scenario_config_hash": scenario.config_hash,
        "approach_continuation": continuation,
        "run_index": run_index,
        "run_tag": run_tag,
        "world_reset": reset,
        "world_after_run": after,
        "metrics": metrics,
        "result_path": str(result_path) if result_path.is_file() else None,
        "command": command,
    }
    _write_json(run_dir / "run_summary.json", summary)
    if result is not None:
        _write_run_evidence(run_dir, result)
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    parser.add_argument("--output-root", default=str(DEFAULT_OUTPUT))
    parser.add_argument("--kernel-host", default=str(DEFAULT_KERNEL_HOST))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=1200.0)
    parser.add_argument(
        "--continuation",
        choices=ApproachContinuationMode.ALL,
        default=ApproachContinuationMode.BASELINE,
        help=(
            "Approach A/B arm passed unchanged to the live driver; every run "
            "still records the real model.http trace"
        ),
    )
    parser.add_argument(
        "--run-index",
        type=int,
        default=1,
        help="1-based repetition index; keeps each Kernel session id unique",
    )
    parser.add_argument(
        "--run-tag",
        default=None,
        help="optional arm tag appended to the session id (e.g. baseline/optimized)",
    )
    parser.add_argument(
        "--only",
        default=None,
        help="comma-separated scenario ids; default is all manifest scenarios",
    )
    args = parser.parse_args(argv)
    manifest_path = Path(args.manifest)
    output_root = Path(args.output_root)
    kernel_host = Path(args.kernel_host)
    if not kernel_host.is_file() or not os.access(kernel_host, os.X_OK):
        raise SystemExit(f"--kernel-host is not executable: {kernel_host}")
    if not Path(args.python).is_file():
        raise SystemExit(f"--python is not a file: {args.python}")
    if args.run_index < 1:
        raise SystemExit("--run-index must be at least 1")
    all_scenarios = load_scenario_manifest(manifest_path)
    scenarios = all_scenarios
    if args.only:
        selected = {item.strip() for item in args.only.split(",") if item.strip()}
        unknown = selected - {scenario.scenario_id for scenario in scenarios}
        if unknown:
            raise SystemExit(f"unknown scenario ids: {sorted(unknown)}")
        scenarios = tuple(scenario for scenario in scenarios if scenario.scenario_id in selected)
    output_root.mkdir(parents=True, exist_ok=True)
    _write_json(
        output_root / "scenario_manifest.json",
        {
            "manifest_path": str(manifest_path),
            "scenarios": [scenario.to_dict() for scenario in all_scenarios],
            "selected_scenario_ids": [
                scenario.scenario_id for scenario in scenarios
            ],
        },
    )
    client = carla.Client(args.host, args.port)
    client.set_timeout(120.0)
    summary = {
        "schema": "vln.cap10a01.result.v1",
        "started_utc": _utc_now(),
        "manifest_path": str(manifest_path),
        "output_root": str(output_root),
        "kernel_host": str(kernel_host),
        "host": args.host,
        "port": args.port,
        "model_python": args.python,
        "approach_continuation": args.continuation,
        "runs": [],
        "notes": [
            "baseline runs: Agent-Kernel Memory is disabled",
            "one fresh Session per run; one CARLA world reset per run",
            "no retry is performed by this runner",
        ],
    }
    for scenario in scenarios:
        run = _run_one(
            client=client,
            scenario=scenario,
            output_root=output_root,
            kernel_host=kernel_host,
            python=args.python,
            timeout_s=float(args.timeout),
            run_index=int(args.run_index),
            continuation=args.continuation,
            run_tag=args.run_tag,
        )
        summary["runs"].append(run)
        print(json.dumps({key: run[key] for key in ("run_id", "status", "reasons")}, ensure_ascii=False), flush=True)
    summary["finished_utc"] = _utc_now()
    counts: dict[str, int] = {}
    for run in summary["runs"]:
        counts[run["status"]] = counts.get(run["status"], 0) + 1
    valid = sum(
        counts.get(status, 0)
        for status in ("SUCCESS", "FAILED", "PARTIAL", "SAFETY_STOP")
    )
    summary["stats"] = {
        "scenario_count": len(scenarios),
        "valid_runs": valid,
        "success_runs": counts.get("SUCCESS", 0),
        "failed_runs": counts.get("FAILED", 0),
        "partial_runs": counts.get("PARTIAL", 0),
        "safety_stop_runs": counts.get("SAFETY_STOP", 0),
        "invalid_runs": counts.get("INVALID_RUN", 0),
        "infrastructure_errors": counts.get("INFRASTRUCTURE_ERROR", 0),
        "success_rate": {
            "numerator": counts.get("SUCCESS", 0),
            "denominator": valid,
            "value": (counts.get("SUCCESS", 0) / valid) if valid else None,
        },
        "status_counts": counts,
        "model_http_requests": sum(
            int((run.get("metrics") or {}).get("model_http_requests") or 0)
            for run in summary["runs"]
        ),
        "model_http_failures": sum(
            int((run.get("metrics") or {}).get("model_http_failures") or 0)
            for run in summary["runs"]
        ),
    }
    stage_counts: dict[str, int] = {}
    for run in summary["runs"]:
        stage = (run.get("metrics") or {}).get("first_failure_stage")
        if stage:
            stage_counts[stage] = stage_counts.get(stage, 0) + 1
    summary["stage_failure_counts"] = stage_counts
    _write_json(output_root / "summary.json", summary)
    print(json.dumps(summary["stats"], ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
