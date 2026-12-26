#!/usr/bin/env python3
"""CAP-12-DEMO-01: one real canonical-W7 parking run with demo recording.

This is an independent demo wrapper around the existing production entry
``scripts/carla_cap08c02_live_parking.py``. It does not create a runtime, change
vehicle control, change Taichu observations, change any safety threshold or
modify the Agent-Kernel.

The wrapper:
* runs a read-only preflight before any Session exists;
* calls the production ``live.main`` with the canonical W7 scenario command and
  the same baseline flags as the recorded CAP-12-03-05-04-02 REAL-01 PASS;
* attaches the independent ``vln_demo_cam`` RGB sensor through the existing
  ``DemoRecorder`` (separate from the Taichu observation camera);
* records exactly one Session, never retries, and never writes into prior
  evidence directories.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_cap08c02_live_parking as live  # noqa: E402
from carla_cap08c02_demo import (  # noqa: E402
    _copy_if_exists,
    _read_json,
    _write_json,
)
from carla_demo_recorder import ENCODER_PYTHON, DemoRecorder  # noqa: E402

TASK_ID = "CAP-12-DEMO-01"
EXPECTED_SCENARIO_ID = "cap12_w7_yaw90"
EXPECTED_TARGET_BAY = "bay03"
EXPECTED_OBSTACLE_BAY = "bay11"
EXPECTED_SPAWN = {"x": -4.2, "y": -11.7, "z": 6.7, "yaw_deg": -90.0}
MODEL_ENDPOINT = "http://127.0.0.1:8100"
MODEL_ID = "ZDTaichu5.0-9B"
CANONICAL_PROVENANCE = {
    "src/vln/vlm/image_provenance.py": (
        "8bf28cb396b576ddffd8af73dd7b553456a09ff718f864dfca13ff08b8a45adc"
    ),
    "src/vln/vlm/server_client.py": (
        "78d1b2731b394a4f1ace2c2d90b6a80faecccda7f1caf271b651168676f65331"
    ),
    "src/vln/vlm/image_input.py": (
        "9839d35bd1987a41827dff11b98efabb2ab5a3fed8f0518797d9420459c692be"
    ),
    "scripts/taichu_planner_bridge.py": (
        "35b0dbd0fc733ca893c13346cccfa6be0da779c55955dd8447f9d5742ee77fe0"
    ),
}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _http_json(url: str, timeout: float = 5.0):
    with urllib.request.urlopen(url, timeout=timeout) as response:
        return json.loads(response.read().decode("utf-8"))


def _free_bytes(path: Path) -> int:
    return shutil.disk_usage(str(path)).free


def _preflight(args, *, output_existed_before: bool) -> dict:
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    carla_map = world.get_map()
    actors = list(world.get_actors())
    vehicles = [actor for actor in actors if actor.type_id.startswith("vehicle.")]
    vln_actors = [
        actor
        for actor in actors
        if "vln" in actor.type_id
        or str(actor.attributes.get("role_name") or "").startswith("vln")
    ]
    settings = world.get_settings()

    model_health = _http_json(f"{MODEL_ENDPOINT}/health")
    model_list = _http_json(f"{MODEL_ENDPOINT}/v1/models")

    scenario_path = Path(args.scenario_config)
    scenario_payload = json.loads(scenario_path.read_text(encoding="utf-8"))
    scenario_sha = _sha256_file(scenario_path)

    kernel_host = Path(args.kernel_host)
    encoder_python = Path(ENCODER_PYTHON)
    encoder_import = subprocess.run(
        [
            str(encoder_python),
            "-c",
            "import av,numpy,PIL;print(av.__version__)",
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )

    provenance = {}
    for relative, expected in CANONICAL_PROVENANCE.items():
        path = REPO_ROOT / relative
        actual = _sha256_file(path) if path.is_file() else None
        provenance[relative] = {
            "expected": expected,
            "actual": actual,
            "matches_canonical_pass": actual == expected,
        }

    checks = {
        "output_dir_absent": not output_existed_before,
        "carla_reachable": True,
        "carla_map": carla_map.name,
        "carla_map_ok": carla_map.name.endswith("UndergroundCarPark"),
        "carla_server_version": client.get_server_version(),
        "carla_server_version_ok": client.get_server_version() == "0.10.0",
        "carla_actors_total": len(actors),
        "carla_vehicles": len(vehicles),
        "carla_vln_actors": len(vln_actors),
        "carla_scene_clean": len(vehicles) == 0 and len(vln_actors) == 0,
        "carla_synchronous_mode": bool(settings.synchronous_mode),
        "model_health_ok": model_health.get("status") == "ok",
        "model_id": model_health.get("model"),
        "model_id_ok": model_health.get("model") == MODEL_ID,
        "model_device": model_health.get("device"),
        "model_served_ids": [
            item.get("id") for item in model_list.get("data") or []
        ],
        "kernel_host_exists": kernel_host.is_file(),
        "kernel_host_executable": os.access(str(kernel_host), os.X_OK),
        "encoder_python_exists": encoder_python.is_file(),
        "encoder_imports_ok": encoder_import.returncode == 0,
        "encoder_av_version": (encoder_import.stdout or "").strip() or None,
        "encoder_font_exists": Path(
            "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
        ).is_file(),
        "scenario_path": str(scenario_path),
        "scenario_sha256": scenario_sha,
        "scenario_id": scenario_payload.get("scenario_id"),
        "scenario_id_ok": scenario_payload.get("scenario_id")
        == EXPECTED_SCENARIO_ID,
        "scenario_spawn": scenario_payload.get("spawn"),
        "scenario_spawn_ok": scenario_payload.get("spawn") == EXPECTED_SPAWN,
        "scenario_target_bay": scenario_payload.get("target_bay"),
        "scenario_target_ok": scenario_payload.get("target_bay")
        == EXPECTED_TARGET_BAY,
        "scenario_obstacle_bay": scenario_payload.get("parked_obstacle_bay"),
        "scenario_obstacle_ok": scenario_payload.get("parked_obstacle_bay")
        == EXPECTED_OBSTACLE_BAY,
        "scenario_instruction": scenario_payload.get("instruction"),
        "memory_enabled": bool(args.memory_enabled),
        "memory_off": not args.memory_enabled,
        "endpoint_override": args.endpoint_override,
        "endpoint_override_off": args.endpoint_override is None,
        "approach_continuation": args.approach_continuation,
        "approach_continuation_baseline": args.approach_continuation
        == "baseline",
        "provenance": provenance,
        "provenance_matches_canonical_pass": all(
            item["matches_canonical_pass"] for item in provenance.values()
        ),
        "free_bytes_repo_fs": _free_bytes(REPO_ROOT),
        "free_bytes_ok": _free_bytes(REPO_ROOT) > 2 * 1024**3,
        "git_branch": subprocess.run(
            ["git", "branch", "--show-current"],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
        ).stdout.strip(),
        "git_head": subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
        ).stdout.strip(),
    }
    critical = (
        "output_dir_absent",
        "carla_reachable",
        "carla_map_ok",
        "carla_server_version_ok",
        "carla_scene_clean",
        "model_health_ok",
        "model_id_ok",
        "kernel_host_executable",
        "encoder_python_exists",
        "encoder_imports_ok",
        "encoder_font_exists",
        "scenario_id_ok",
        "scenario_spawn_ok",
        "scenario_target_ok",
        "scenario_obstacle_ok",
        "memory_off",
        "endpoint_override_off",
        "approach_continuation_baseline",
        "provenance_matches_canonical_pass",
        "free_bytes_ok",
    )
    checks["critical_checks"] = list(critical)
    checks["failed_critical_checks"] = [
        key for key in critical if not checks.get(key)
    ]
    checks["passed"] = not checks["failed_critical_checks"]
    return checks


def _kernel_records(run_dir: Path) -> dict:
    approach = _read_json(run_dir / "approach" / "result.json", {}) or {}
    correlations = (
        _read_json(run_dir / "final" / "kernel_correlations.json", {}) or {}
    )
    bridge_log = run_dir / "planner_bridge_stderr.log"
    authorized: dict[str, dict] = {}
    finished: dict[str, str] = {}
    if bridge_log.is_file():
        for line in bridge_log.read_text(encoding="utf-8", errors="replace").splitlines():
            if "execution authorized request_id=" in line:
                request_id = line.split("request_id=", 1)[1].split()[0]
                intent_part = (
                    line.split("intent_id=", 1)[1].split()[0]
                    if "intent_id=" in line
                    else None
                )
                authorized[request_id] = {"intent_id": intent_part}
            elif "execution finished request_id=" in line:
                request_id = line.split("request_id=", 1)[1].split()[0]
                status = (
                    line.split("status=", 1)[1].split()[0]
                    if "status=" in line
                    else None
                )
                finished[request_id] = status

    records = []
    for round_record in approach.get("rounds") or []:
        kernel = round_record.get("kernel") or {}
        if not kernel.get("request_id"):
            continue
        records.append(
            {
                "stage": "APPROACH",
                "round": round_record.get("round"),
                "request_id": kernel.get("request_id"),
                "intent_id": kernel.get("intent_id"),
                "capability_id": kernel.get("capability_id"),
                "execution_status": finished.get(kernel.get("request_id")),
                "round_status": round_record.get("status"),
                "source": "approach/result.json rounds[].kernel + bridge log",
            }
        )
    for stage, key in (
        ("ENTRY", "entry_rounds"),
        ("POSE_REFINEMENT", "refinement_rounds"),
    ):
        for item in correlations.get(key) or []:
            records.append(
                {
                    "stage": stage,
                    "round": None,
                    "request_id": item.get("request_id"),
                    "intent_id": item.get("intent_id"),
                    "capability_id": item.get("capability_id"),
                    "execution_status": item.get("execution_status")
                    or finished.get(item.get("request_id")),
                    "round_status": (
                        "phase_success"
                        if item.get("phase_success")
                        else None
                    ),
                    "source": "final/kernel_correlations.json",
                }
            )
    authorized_not_in_records = sorted(set(authorized) - {r["request_id"] for r in records})
    return {
        "records": records,
        "motion_count": len(records),
        "completed_count": sum(
            1 for item in records if item.get("execution_status") == "completed"
        ),
        "bridge_authorized_request_ids": sorted(authorized),
        "bridge_finished": finished,
        "authorized_not_in_skill_records": authorized_not_in_records,
        "alignment_kernel_executions": (
            _read_json(run_dir / "alignment" / "result.json", {}) or {}
        ).get("kernel_executions"),
        "final_verification_read_only": True,
    }


def _collision_summary(run_dir: Path) -> dict:
    evidence = _read_json(run_dir / "final" / "collision_evidence.json", {}) or {}
    resolved = evidence.get("resolved") or {}
    return {
        "task_event_count": resolved.get("task_event_count"),
        "verification_event_count": resolved.get("verification_event_count"),
        "evidence_gap": resolved.get("evidence_gap"),
        "sensor_available": resolved.get("sensor_available"),
        "gap_note": resolved.get("gap_note"),
    }


def _demo_summary(run_result: dict, run_dir: Path) -> dict:
    final = run_result.get("final") or {}
    verifier = final.get("verifier") or {}
    gate = final.get("gate") or {}
    measurement = verifier.get("measurement") or {}
    motors = _kernel_records(run_dir)
    collisions = _collision_summary(run_dir)
    return {
        "kernel_authorized_motions": motors["motion_count"],
        "kernel_completed_motions": motors["completed_count"],
        "collision_events": (
            (collisions.get("task_event_count") or 0)
            + (collisions.get("verification_event_count") or 0)
        ),
        "memory": "OFF",
        "endpoint_override": "OFF",
        "target_bay": (run_result.get("parking_state") or {})
        .get("target", {})
        .get("bay_id"),
        "obstacle_bay": EXPECTED_OBSTACLE_BAY,
        "verifier_decision": verifier.get("decision"),
        "gate_decision": gate.get("decision"),
        "position": {
            "x": measurement.get("x"),
            "y": measurement.get("y"),
            "yaw_deg": measurement.get("yaw_deg"),
        },
        "distance_to_center_m": measurement.get("distance_to_center_m"),
        "heading_error_deg": measurement.get("heading_error_deg"),
        "boundary_clearance_m": measurement.get("boundary_clearance_m"),
        "obstacle_clearance_m": measurement.get("obstacle_clearance_m"),
        "speed_mps": measurement.get("speed_mps"),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "cap-12-demo-01" / "run-01"),
    )
    parser.add_argument(
        "--scenario-config",
        default=str(REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"),
    )
    parser.add_argument("--session-id", default="cap12-demo-01-run-01")
    parser.add_argument(
        "--kernel-host",
        default=str(
            Path(
                "/home/gaosong/workspace/Agentic_Program/"
                "m1-cap08b02-build/kernel_host"
            )
        ),
    )
    parser.add_argument(
        "--python",
        default="/home/gaosong/workspace/.venv-carla010/bin/python",
    )
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--model-timeout", type=float, default=240.0)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument("--memory-enabled", action="store_true", default=False)
    parser.add_argument(
        "--preflight-only",
        action="store_true",
        default=False,
        help="run the read-only preflight and exit without creating a Session",
    )
    parser.add_argument("--endpoint-override", default=None)
    parser.add_argument(
        "--approach-continuation", default="baseline", choices=("baseline",)
    )
    args = parser.parse_args(argv)

    output = Path(args.output_dir)
    output_existed_before = output.exists()
    if output_existed_before:
        print(
            f"refusing to run: output directory already exists: {output}",
            file=sys.stderr,
        )
        return 2
    raw_dir = output / "raw"
    video_dir = output / "video"
    logs_dir = output / "logs"
    metadata_dir = output / "metadata"
    for path in (raw_dir, video_dir, logs_dir, metadata_dir):
        path.mkdir(parents=True, exist_ok=True)

    started = _utc_now()
    preflight = _preflight(
        args, output_existed_before=output_existed_before
    )
    preflight["observed_at_utc"] = started
    preflight["authorization"] = (
        "CAP-12-DEMO-01: one explicit, scoped real CARLA demonstration run; "
        "one Agent-Kernel Session; no retry and no extra vehicle motion."
    )
    _write_json(metadata_dir / "preflight.json", preflight)
    if not preflight["passed"]:
        print(
            "PREFLIGHT FAILED: "
            + ", ".join(preflight["failed_critical_checks"]),
            file=sys.stderr,
        )
        return 2
    if args.preflight_only:
        print(json.dumps(preflight, indent=2, ensure_ascii=False))
        return 0

    scenario_payload = json.loads(
        Path(args.scenario_config).read_text(encoding="utf-8")
    )
    recorder = DemoRecorder(
        raw_dir,
        session_id=args.session_id,
        task_text=scenario_payload["instruction"],
        target_bay=EXPECTED_TARGET_BAY,
        obstacle_bay=EXPECTED_OBSTACLE_BAY,
        flags_text=(
            "MEMORY OFF | ENDPOINT OVERRIDE OFF | "
            "KERNEL-AUTHORIZED MOTION ONLY"
        ),
    )

    live_argv = [
        "--host", args.host,
        "--port", str(args.port),
        "--kernel-host", args.kernel_host,
        "--python", args.python,
        "--output-dir", str(raw_dir / "run"),
        "--session-id", args.session_id,
        "--scenario-config", str(Path(args.scenario_config).resolve()),
        "--experiment-group", "baseline",
        "--approach-continuation", "baseline",
        "--max-new-tokens", str(args.max_new_tokens),
        "--model-timeout", str(args.model_timeout),
        "--kernel-exec-timeout-ms", str(args.kernel_exec_timeout_ms),
    ]
    if args.memory_enabled or args.endpoint_override:
        raise SystemExit("memory and endpoint override are not authorized")

    exit_code = None
    runner_error = None
    try:
        exit_code = live.main(live_argv, demo=recorder)
    except Exception as error:  # noqa: BLE001 - recorded, never retried
        runner_error = f"{type(error).__name__}: {error}"

    run_dir = raw_dir / "run"
    run_result = _read_json(run_dir / "result.json", {}) or {}
    motors = _kernel_records(run_dir)
    summary = _demo_summary(run_result, run_dir)
    outro = dict(run_result)
    outro["demo_summary"] = summary
    try:
        recording = recorder.finish(outro)
    except Exception as error:  # noqa: BLE001
        recording = {"error": f"recorder finish: {type(error).__name__}: {error}"}

    raw_video = raw_dir / "parking_demo.mp4"
    final_video = video_dir / "vln_avp_parking_demo.mp4"
    if raw_video.is_file():
        shutil.copy2(raw_video, final_video)

    _write_json(
        metadata_dir / "scenario.json",
        {
            "schema": "vln.cap12demo01.scenario.v1",
            "path": str(Path(args.scenario_config).resolve()),
            "sha256": _sha256_file(Path(args.scenario_config)),
            "config": scenario_payload,
            "expected": {
                "scenario_id": EXPECTED_SCENARIO_ID,
                "spawn": EXPECTED_SPAWN,
                "target_bay": EXPECTED_TARGET_BAY,
                "obstacle_bay": EXPECTED_OBSTACLE_BAY,
            },
            "memory_enabled": False,
            "endpoint_override": None,
        },
    )
    _write_json(
        metadata_dir / "recording.json",
        {
            **recording,
            "final_video_path": str(final_video),
            "final_video_sha256": (
                _sha256_file(final_video) if final_video.is_file() else None
            ),
            "final_video_size_bytes": (
                final_video.stat().st_size if final_video.is_file() else None
            ),
            "raw_video_path": str(raw_video),
            "taichu_observation_camera_unchanged": True,
        },
    )
    _write_json(
        logs_dir / "phase_events.json",
        {
            "stage_timeline": (_read_json(raw_dir / "stage_timeline.json", {}) or {}).get("stages"),
            "video_stage_map": _read_json(
                raw_dir / "parking_demo.stages.json", []
            ),
            "note": (
                "stage timestamps are written by DemoRecorder.on_stage from the "
                "production Session state callbacks; they are not reconstructed"
            ),
        },
    )
    _write_json(logs_dir / "motion_authorizations.json", motors)
    verifier = (run_result.get("final") or {}).get("verifier") or {}
    gate = (run_result.get("final") or {}).get("gate") or {}
    _write_json(
        logs_dir / "final_verification.json",
        {
            "verifier_decision": verifier.get("decision"),
            "verification_passed": verifier.get("verification_passed"),
            "measurement": verifier.get("measurement"),
            "gate_decision": gate.get("decision"),
            "gate_parking_completed": gate.get("parking_completed"),
            "gate_checks_passed": (
                None
                if not gate.get("checks")
                else sum(1 for value in gate["checks"].values() if value)
            ),
            "gate_checks_total": (
                None if not gate.get("checks") else len(gate["checks"])
            ),
            "gate_failed_checks": gate.get("failed_checks"),
            "session_closure": run_result.get("session_closure"),
            "parking_state": run_result.get("parking_state"),
            "collision_evidence": _read_json(
                run_dir / "final" / "collision_evidence.json", {}
            ),
        },
    )
    for source, target in (
        (run_dir / "result.json", logs_dir / "run_result.json"),
        (
            run_dir / "final" / "final_verification_result.json",
            logs_dir / "final_verification_result.json",
        ),
        (
            run_dir / "final" / "completion_gate_decision.json",
            logs_dir / "completion_gate_decision.json",
        ),
        (run_dir / "planner_bridge_stderr.log", logs_dir / "planner_bridge_stderr.log"),
    ):
        _copy_if_exists(source, target)

    parking_ok = bool(run_result.get("parking_completed"))
    encoder = (recording or {}).get("encoder") or {}
    video_ok = bool(
        final_video.is_file()
        and recording.get("video_sha256")
        and encoder.get("playback_ok") is True
    )
    run_summary = {
        "schema": "vln.cap12demo01.run_summary.v1",
        "task_id": TASK_ID,
        "session_id": args.session_id,
        "started_utc": started,
        "finished_utc": _utc_now(),
        "exit_code": exit_code,
        "runner_error": runner_error,
        "parking_execution": "PASS" if parking_ok else "FAILED",
        "video_recording": "PASS" if video_ok else "FAILED",
        "status": run_result.get("status"),
        "parking_completed": parking_ok,
        "completion_level": run_result.get("completion_level"),
        "demo_summary": summary,
        "motion_authorizations": {
            "total": motors["motion_count"],
            "completed": motors["completed_count"],
            "by_stage": {
                stage: sum(
                    1 for item in motors["records"] if item["stage"] == stage
                )
                for stage in ("APPROACH", "ENTRY", "POSE_REFINEMENT")
            },
            "alignment_kernel_executions": motors[
                "alignment_kernel_executions"
            ],
        },
        "final_verification": {
            "verifier_decision": verifier.get("decision"),
            "verifier_checks_passed": (
                None
                if not verifier.get("checks")
                else sum(1 for value in verifier["checks"].values() if value)
            ),
            "verifier_checks_total": (
                None if not verifier.get("checks") else len(verifier["checks"])
            ),
            "gate_decision": gate.get("decision"),
            "gate_checks_passed": (
                None
                if not gate.get("checks")
                else sum(1 for value in gate["checks"].values() if value)
            ),
            "gate_checks_total": (
                None if not gate.get("checks") else len(gate["checks"])
            ),
        },
        "video": {
            "path": str(final_video),
            "sha256": (
                _sha256_file(final_video) if final_video.is_file() else None
            ),
            "size_bytes": (
                final_video.stat().st_size if final_video.is_file() else None
            ),
            "width": recording.get("width"),
            "height": recording.get("height"),
            "fps": recording.get("fps"),
            "codec": encoder.get("probe_codec"),
            "duration_s": encoder.get("duration_s"),
            "frames_received": recording.get("frames_received"),
            "frames_dropped": recording.get("frames_dropped"),
            "playback_ok": encoder.get("playback_ok"),
        },
        "preflight_passed": preflight["passed"],
        "no_retry": True,
        "one_session": True,
        "safety_thresholds_changed": False,
    }
    _write_json(metadata_dir / "run_summary.json", run_summary)

    print(
        json.dumps(
            {
                "parking_execution": run_summary["parking_execution"],
                "video_recording": run_summary["video_recording"],
                "video": str(final_video),
                "video_sha256": run_summary["video"]["sha256"],
                "motions": run_summary["motion_authorizations"],
                "verifier": verifier.get("decision"),
                "gate": gate.get("decision"),
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0 if (exit_code == 0 and parking_ok and video_ok) else 3


if __name__ == "__main__":
    raise SystemExit(main())
