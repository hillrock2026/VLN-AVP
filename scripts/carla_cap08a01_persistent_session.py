#!/usr/bin/env python3
"""M1-VLN-CARLA-CAP-08A-01: persistent Kernel Session + Context, real CARLA.

The runner reuses the accepted CAP-07B-03 Alignment artifact and the CAP-07B-04
Entry chain, but sends every parking.move request with one persistent Kernel
Session id. The new Host keeps one real ak::Session and one ak::Context across
requests; each request creates a new Workflow/Task and runs only that Workflow.
The first two Entry executions are the required two-round closed loop; the full
Entry run may execute more rounds.

It never claims PARKING_COMPLETED: the CAP-08A-01 acceptance is the persistent
Session + Context multi-round execution, not the complete parking task.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_cap07b04_entry as entry04  # noqa: E402
from vln.ipc.envelope import Request  # noqa: E402

TASK_ID = "cap08a-01"
HOST_BINARY = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08a01-build/kernel_host"
)
BUILD_DIR = HOST_BINARY.parent
OUTPUT = REPO_ROOT / "docs" / "evidence" / "cap-08a-01"
ALIGNMENT_RESULT = REPO_ROOT / "docs/evidence/vln-carla-cap-07b-03/result.json"
ALIGNMENT_AUTH = REPO_ROOT / "docs/evidence/vln-carla-cap-07b-03/alignment_authorization.json"
BINDING_JSON = REPO_ROOT / "docs/evidence/cap07a/A/binding.json"
GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _host_evidence() -> dict:
    cache = {}
    cache_path = BUILD_DIR / "CMakeCache.txt"
    if cache_path.exists():
        for line in cache_path.read_text(encoding="utf-8", errors="ignore").splitlines():
            if line.startswith(
                (
                    "CMAKE_HOME_DIRECTORY:",
                    "AGENT_KERNEL_SOURCE_DIR:",
                    "CMAKE_BUILD_TYPE:",
                    "CMAKE_CXX_COMPILER:",
                )
            ):
                key, _, value = line.partition("=")
                cache[key.split(":", 1)[0]] = value
    return {
        "path": str(HOST_BINARY),
        "sha256": _sha256(HOST_BINARY),
        "size": HOST_BINARY.stat().st_size,
        "mtime": datetime.fromtimestamp(
            HOST_BINARY.stat().st_mtime, tz=timezone.utc
        ).isoformat(),
        "build_dir": str(BUILD_DIR),
        "cmake_cache": cache,
    }


def _preflight(host: str, port: int) -> dict:
    client = carla.Client(host, port)
    client.set_timeout(20.0)
    world = client.get_world()
    settings = world.get_settings()
    snapshot = world.get_snapshot()
    actors = list(world.get_actors())
    vln = [
        actor
        for actor in actors
        if str(actor.attributes.get("role_name", "")).startswith("vln_")
    ]
    vehicles = list(world.get_actors().filter("vehicle.*"))
    return {
        "server_version": client.get_server_version(),
        "map": world.get_map().name,
        "frame": int(snapshot.frame),
        "synchronous_mode": settings.synchronous_mode,
        "fixed_delta_seconds": settings.fixed_delta_seconds,
        "actor_count": len(actors),
        "vehicle_count": len(vehicles),
        "vln_actor_count": len(vln),
        "vln_actors": [
            {
                "id": int(actor.id),
                "type_id": actor.type_id,
                "role_name": actor.attributes.get("role_name"),
            }
            for actor in vln
        ],
        "vehicles": [
            {
                "id": int(actor.id),
                "type_id": actor.type_id,
                "role_name": actor.attributes.get("role_name"),
            }
            for actor in vehicles
        ],
    }


def _control(client, request_id: str, capability: str, payload: dict) -> dict:
    response = client.send(
        Request(
            request_id=request_id,
            capability_id=capability,
            payload=json.dumps(payload, separators=(",", ":")),
        )
    )
    output = None
    if response.output:
        try:
            output = json.loads(response.output)
        except ValueError:
            output = {"raw": response.output}
    return {
        "request_id": request_id,
        "capability_id": capability,
        "ok": response.ok,
        "accepted": response.accepted,
        "submission_status": response.submission_status,
        "observation_status": response.observation_status,
        "execution_status": response.execution_status,
        "error": response.error,
        "session_id": response.session_id,
        "session_state": response.session_state,
        "context_revision": response.context_revision,
        "turn": response.turn,
        "output": output,
    }


def _session_state(control: dict) -> dict:
    output = control.get("output") or {}
    context = output.get("context") or {}
    return {
        "ok": control.get("ok"),
        "session_id": control.get("session_id"),
        "session_state": control.get("session_state"),
        "context_revision": control.get("context_revision"),
        "turn": control.get("turn"),
        "workflow_count": output.get("workflow_count"),
        "task_count": output.get("task_count"),
        "context_status": context.get("status"),
        "context_vehicle": context.get("vehicle"),
        "context_pre_state": context.get("pre_state"),
        "context_post_state": context.get("post_state"),
        "context_turn": context.get("turn"),
        "workflows": output.get("workflows"),
        "error": control.get("error"),
    }


def _rounds(round_records: list[dict]) -> list[dict]:
    rows = []
    for record in round_records:
        kernel = record.get("kernel") or {}
        rows.append(
            {
                "round": record.get("round"),
                "phase": record.get("phase") or kernel.get("terminal_phase"),
                "segment_index": kernel.get("segment_index"),
                "request_id": kernel.get("request_id"),
                "intent_id": kernel.get("intent_id"),
                "capability_id": kernel.get("capability_id"),
                "execution_status": kernel.get("execution_status"),
                "request_ok": kernel.get("request_ok"),
                "session_id": kernel.get("session_id"),
                "session_state": kernel.get("session_state"),
                "task_id": kernel.get("task_id"),
                "workflow_id": kernel.get("workflow_id"),
                "context_revision": kernel.get("context_revision"),
                "turn": kernel.get("turn"),
                "context_updated": kernel.get("context_updated"),
                "context_before": kernel.get("context_before"),
                "context_after": kernel.get("context_after"),
                "pre_state": (record.get("pre_state") or {}),
                "post_state": (record.get("post_state") or {}),
                "execution": record.get("execution"),
                "improvement": record.get("improvement"),
            }
        )
    return rows


def _verify_rounds(
    rows: list[dict], session_id: str
) -> tuple[bool, dict]:
    checks = {}
    kernels = [row for row in rows if row.get("request_ok") and row.get("session_id")]
    checks["at_least_two_rounds"] = len(kernels) >= 2
    checks["same_session"] = bool(kernels) and all(
        row.get("session_id") == session_id for row in kernels
    )
    checks["distinct_tasks"] = len(
        {row.get("task_id") for row in kernels}
    ) == len(kernels) and all(row.get("task_id") for row in kernels)
    checks["distinct_workflows"] = len(
        {row.get("workflow_id") for row in kernels}
    ) == len(kernels) and all(row.get("workflow_id") for row in kernels)
    revisions = [row.get("context_revision") for row in kernels]
    checks["context_revision_increasing"] = bool(revisions) and all(
        revisions[index] is not None
        and revisions[index] > revisions[index - 1]
        for index in range(1, len(revisions))
    )
    checks["context_updated"] = bool(kernels) and all(
        row.get("context_updated") is True for row in kernels
    )
    checks["real_carla_execution"] = bool(kernels) and all(
        (row.get("context_after") or {}).get("real_carla_execution") is True
        for row in kernels
    )
    continuity = False
    first_before_second = None
    if len(kernels) >= 2:
        first_after = kernels[0].get("context_after") or {}
        second_before = kernels[1].get("context_before") or {}
        continuity = (
            first_after.get("turn") == second_before.get("turn")
            and first_after.get("vehicle") == second_before.get("vehicle")
        )
        first_before_second = {
            "first_context_after_turn": first_after.get("turn"),
            "second_context_before_turn": second_before.get("turn"),
            "first_context_after_vehicle": first_after.get("vehicle"),
            "second_context_before_vehicle": second_before.get("vehicle"),
        }
    checks["second_round_context_continuity"] = continuity
    return (all(checks.values()), {
        "checks": checks,
        "kernel_count": len(kernels),
        "rounds": kernels,
        "continuity": first_before_second,
    })


def _callback_factory(output: Path, state: dict):
    session_id = state["session_id"]

    def _after(**kwargs):
        client = kwargs.get("host_client")
        round_records = kwargs.get("round_records") or []
        entry_result = kwargs.get("final_verification")
        rows = _rounds(round_records)
        _write_json(output / "rounds.json", {"rounds": rows})
        started = _utc_now()
        try:
            got = _control(
                client,
                f"{TASK_ID}-get",
                "session.get",
                {"session_id": session_id},
            )
            state["session_get"] = _session_state(got)
            closed = _control(
                client,
                f"{TASK_ID}-close",
                "session.close",
                {"session_id": session_id},
            )
            state["session_close"] = {
                "ok": closed.get("ok"),
                "session_id": closed.get("session_id"),
                "session_state": closed.get("session_state"),
                "context_revision": closed.get("context_revision"),
                "turn": closed.get("turn"),
                "error": closed.get("error"),
            }
            after_close = _control(
                client,
                f"{TASK_ID}-get-after-close",
                "session.get",
                {"session_id": session_id},
            )
            state["session_get_after_close"] = {
                "ok": after_close.get("ok"),
                "accepted": after_close.get("accepted"),
                "error": after_close.get("error"),
                "session_id": after_close.get("session_id"),
            }
            rounds_ok, rounds_audit = _verify_rounds(rows, session_id)
            state["rounds_ok"] = rounds_ok
            state["rounds_audit"] = rounds_audit
            control_ok = bool(
                state.get("session_get", {}).get("ok")
                and state["session_get"].get("session_state") == "READY"
                and (state["session_get"].get("context_revision") or 0) >= 2
                and (state["session_get"].get("turn") or 0) >= 2
                and (state["session_get"].get("workflow_count") or 0) >= 2
                and (state["session_get"].get("task_count") or 0) >= 2
                and state.get("session_close", {}).get("ok")
                and state["session_close"].get("session_state") == "DESTROYED"
                and state.get("session_get_after_close", {}).get("ok") is False
                and (state.get("session_get_after_close", {}).get("error") or {}).get("code")
                == "session-closed"
            )
            state["control_ok"] = control_ok
            _write_json(
                output / "session_control.json",
                {
                    "started_utc": started,
                    "finished_utc": _utc_now(),
                    "session_id": session_id,
                    "entry_verification": (
                        None
                        if entry_result is None
                        else getattr(entry_result, "decision", None)
                    ),
                    "session_get": state.get("session_get"),
                    "session_close": state.get("session_close"),
                    "session_get_after_close": state.get("session_get_after_close"),
                    "rounds": rows,
                    "rounds_audit": rounds_audit,
                    "control_ok": control_ok,
                },
            )
        except Exception as error:
            state["control_error"] = f"{type(error).__name__}: {error}"
            _write_json(
                output / "session_control.json",
                {
                    "started_utc": started,
                    "finished_utc": _utc_now(),
                    "session_id": session_id,
                    "error": state["control_error"],
                    "rounds": rows,
                },
            )
        state["after_entry_done"] = True

    return _after


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", default=str(OUTPUT))
    parser.add_argument("--kernel-host", default=str(HOST_BINARY))
    args = parser.parse_args(argv)
    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    entry_dir = output / "entry"
    entry_dir.mkdir(parents=True, exist_ok=True)
    started = _utc_now()
    state: dict = {"session_id": f"{TASK_ID}-s1-{int(time.time())}"}
    result: dict = {
        "schema": "vln.cap08a01.result.v1",
        "task_id": TASK_ID,
        "started_utc": started,
        "session_id": state["session_id"],
        "host": _host_evidence(),
        "git": entry04._git_state(),
        "parking_completed": False,
        "entry_completed": False,
        "two_rounds_proven": False,
        "context_continuity": False,
        "session_control_ok": False,
        "status": "FAIL",
        "error": None,
    }

    preflight = _preflight(args.host, args.port)
    _write_json(output / "read_only_preflight.json", preflight)
    result["read_only_preflight"] = preflight
    if preflight["vln_actor_count"] or preflight["vehicle_count"]:
        result.update(
            {
                "status": "BLOCKED",
                "error": "world already contains vln/vehicle actors; refusing to run",
                "finished_utc": _utc_now(),
            }
        )
        _write_json(output / "result.json", result)
        return 2

    entry04.SESSION_ID = state["session_id"]
    entry04.CONTEXT_REVISION = 0
    state["entry_exit_code"] = None
    state["callback"] = _callback_factory(output, state)
    entry_args = [
        "--host",
        args.host,
        "--port",
        str(args.port),
        "--kernel-host",
        args.kernel_host,
        "--output-dir",
        str(entry_dir),
        "--alignment-result",
        str(ALIGNMENT_RESULT),
        "--alignment-authorization",
        str(ALIGNMENT_AUTH),
        "--binding-json",
        str(BINDING_JSON),
        "--geometry-probe",
        str(GEOMETRY_PROBE),
    ]
    try:
        entry_code = entry04.main(entry_args, after_entry=state["callback"])
        state["entry_exit_code"] = entry_code
    except Exception as error:
        result["error"] = f"entry runner exception: {type(error).__name__}: {error}"
        entry_code = 4

    try:
        entry_result = _read_json(entry_dir / "result.json")
    except Exception:
        entry_result = {}
    rounds = []
    try:
        round_payload = _read_json(entry_dir / "entry_rounds.json")
        rounds = _rounds(round_payload.get("rounds") or [])
    except Exception:
        pass
    if not rounds:
        rounds = state.get("rounds_audit", {}).get("rounds", [])
    rounds_ok, rounds_audit = _verify_rounds(rounds, state["session_id"])
    state["rounds_ok"] = state.get("rounds_ok", rounds_ok)
    state["rounds_audit"] = state.get("rounds_audit", rounds_audit)

    agent_kernel = entry_result.get("agent_kernel") or {}
    real_carla = {
        "host_exe": agent_kernel.get("host_exe"),
        "capability_provider": agent_kernel.get("capability_provider"),
        "bridge_endpoint": agent_kernel.get("bridge_endpoint"),
        "kernel_executions": entry_result.get("kernel_executions"),
        "collision_events": entry_result.get("collision_events"),
        "final_speed": (entry_result.get("final_state") or {}).get("speed"),
        "final_state": entry_result.get("final_state"),
    }
    real_carla_ok = bool(
        real_carla["capability_provider"] == "vln.parking.carla"
        and real_carla["bridge_endpoint"]
        and (real_carla["kernel_executions"] or 0) >= 2
        and not real_carla["collision_events"]
        and real_carla["final_speed"] is not None
        and real_carla["final_speed"] < 0.05
    )
    control_ok = bool(state.get("control_ok"))
    entry_completed = bool(
        entry_result.get("status") == "PASS"
        and entry_result.get("decision") == "ENTRY_COMPLETED"
        and entry_result.get("entry_completed") is True
    )
    core_pass = bool(
        state.get("rounds_ok")
        and control_ok
        and real_carla_ok
        and state.get("entry_exit_code") == 0
    )
    result.update(
        {
            "entry_exit_code": state.get("entry_exit_code"),
            "entry_status": entry_result.get("status"),
            "entry_decision": entry_result.get("decision"),
            "entry_completed": entry_completed,
            "kernel_executions": entry_result.get("kernel_executions"),
            "collision_events": entry_result.get("collision_events"),
            "final_state": entry_result.get("final_state"),
            "real_carla": real_carla,
            "real_carla_ok": real_carla_ok,
            "rounds": rounds,
            "rounds_audit": state.get("rounds_audit"),
            "two_rounds_proven": bool(state.get("rounds_ok")),
            "context_continuity": bool(
                (state.get("rounds_audit") or {})
                .get("checks", {})
                .get("second_round_context_continuity")
            ),
            "session_get": state.get("session_get"),
            "session_close": state.get("session_close"),
            "session_get_after_close": state.get("session_get_after_close"),
            "session_control_ok": control_ok,
            "control_error": state.get("control_error"),
            "status": "PASS" if core_pass else "PARTIAL",
            "error": None if core_pass else "CAP-08A-01 core conditions not all proven",
            "finished_utc": _utc_now(),
        }
    )
    _write_json(output / "result.json", result)
    _write_json(
        output / "run.log",
        {
            "started_utc": started,
            "finished_utc": _utc_now(),
            "status": result["status"],
            "session_id": state["session_id"],
            "entry_exit_code": state.get("entry_exit_code"),
            "entry_status": entry_result.get("status"),
            "entry_completed": entry_completed,
            "rounds": len(rounds),
            "two_rounds_proven": result["two_rounds_proven"],
            "context_continuity": result["context_continuity"],
            "session_control_ok": control_ok,
            "real_carla_ok": real_carla_ok,
            "error": result["error"],
        },
    )
    print(
        json.dumps(
            {
                "status": result["status"],
                "session_id": state["session_id"],
                "entry_status": entry_result.get("status"),
                "entry_completed": entry_completed,
                "rounds": len(rounds),
                "two_rounds_proven": result["two_rounds_proven"],
                "context_continuity": result["context_continuity"],
                "session_control_ok": control_ok,
                "real_carla_ok": real_carla_ok,
                "error": result["error"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0 if core_pass else 3


if __name__ == "__main__":
    sys.exit(main())
