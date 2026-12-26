#!/usr/bin/env python3
"""M1-VLN-AVP-CAP-08C-02-DEMO: real parking run + independent demo video.

The CAP-08C-02 Session-centric driver is executed unchanged except for demo
observation hooks. A separate follow camera records the run; it is not the
Taichu observation camera and never touches vehicle control.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla_cap08c02_live_parking as live  # noqa: E402
from carla_demo_recorder import DemoRecorder  # noqa: E402


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def _read_json(path: Path, default=None):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return default


def _copy_if_exists(source: Path, target: Path) -> None:
    if source.is_file():
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)


def _taichu_calls(run: Path) -> dict:
    goal = _read_json(run / "goal_understanding" / "result.json", {}) or {}
    binding = _read_json(run / "target_binding" / "binding_round.json", {}) or {}
    approach = _read_json(run / "approach" / "result.json", {}) or {}
    verification = _read_json(
        run / "target_verification" / "result.json", {}
    ) or {}
    calls = {
        "goal_understanding": [
            {
                "raw_output": attempt.get("raw_output"),
                "server_response_id": attempt.get("server_response_id"),
                "request": attempt.get("request"),
            }
            for attempt in goal.get("attempts") or []
        ],
        "target_binding": {
            "raw_output": binding.get("model_text"),
            "prompt": binding.get("prompt"),
            "overlay": binding.get("overlay_png"),
            "raw_image": (binding.get("camera") or {}).get("raw_png"),
            "server_response_id": None,
            "note": "binding uses the existing generate_image path; raw text/prompt/image are recorded",
        },
        "approach": [
            {
                "request_id": (round_record.get("request") or {}).get(
                    "request_id"
                ),
                "server_response_id": (
                    round_record.get("request") or {}
                ).get("server_response_id"),
                "raw_model_output": (
                    round_record.get("decision") or {}
                ).get("raw_model_output"),
                "decision": round_record.get("decision"),
            }
            for round_record in approach.get("rounds") or []
        ],
        "target_verification": [
            {
                "observation_id": request.get("observation_id"),
                "server_response_id": (
                    request.get("server_response") or {}
                ).get("server_response_id"),
                "raw_output": (request.get("verification") or {}).get(
                    "model_text"
                ),
                "context_revision": request.get("context_revision"),
                "prompt_sha256": request.get("final_prompt_sha256"),
            }
            for attempt in verification.get("attempts") or []
            for request in attempt.get("requests") or []
        ],
    }
    return calls


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        default=str(REPO_ROOT / "docs/evidence/vln-avp-cap-08c-02-demo"),
    )
    parser.add_argument("--kernel-host", default=str(live.KERNEL_HOST))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--model-timeout", type=float, default=240.0)
    parser.add_argument("--enable-thinking", action="store_true", default=True)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument("--session-id", default=None)
    args = parser.parse_args(argv)

    output = Path(args.output_dir)
    run_dir = output / "run"
    for path in (
        output,
        run_dir,
        output / "session_evidence",
        output / "carla_state",
        output / "camera_frames",
        output / "screenshots",
        output / "logs",
    ):
        path.mkdir(parents=True, exist_ok=True)
    session_id = args.session_id or (
        "cap08c-02-demo-s1-" + datetime.now(timezone.utc).strftime("%H%M%S")
    )
    started = _utc_now()
    recorder = DemoRecorder(
        output,
        session_id=session_id,
        task_text=live.INSTRUCTION,
    )
    demo: dict = {
        "schema": "vln.cap08c02.demo.v1",
        "task": "M1-VLN-AVP-CAP-08C-02-DEMO",
        "session_id": session_id,
        "task_text": live.INSTRUCTION,
        "started_utc": started,
        "video_path": str(output / "parking_demo.mp4"),
    }

    live_argv = [
        "--output-dir", str(run_dir),
        "--kernel-host", args.kernel_host,
        "--python", args.python,
        "--max-new-tokens", str(args.max_new_tokens),
        "--model-timeout", str(args.model_timeout),
        "--enable-thinking",
        "--kernel-exec-timeout-ms", str(args.kernel_exec_timeout_ms),
        "--session-id", session_id,
    ]
    exit_code = None
    try:
        exit_code = live.main(live_argv, demo=recorder)
    except Exception as error:
        demo["runner_exception"] = f"{type(error).__name__}: {error}"
    finally:
        run_result = _read_json(run_dir / "result.json", {}) or {}
        try:
            recording = recorder.finish(run_result)
        except Exception as error:
            recording = {
                "error": f"recorder finish: {type(error).__name__}: {error}",
                "video_sha256": None,
            }
        demo["recording"] = recording

        encoder = recording.get("encoder") or {}
        parking_ok = bool(run_result.get("parking_completed"))
        video_ok = bool(
            recording.get("video_sha256")
            and encoder.get("playback_ok") is True
        )
        playback_ok = bool(encoder.get("playback_ok") is True)
        demo["parking_execution"] = (
            "PASS" if parking_ok else "FAILED"
        )
        demo["video_recording"] = "PASS" if video_ok else "FAILED"
        demo["video_playback"] = "PASS" if playback_ok else "FAILED"
        demo["demo_delivery"] = (
            "PASS"
            if parking_ok and video_ok and playback_ok
            else "FAILED"
        )
        demo["exit_code"] = exit_code
        demo["run_result_path"] = str(run_dir / "result.json")
        demo["finished_utc"] = _utc_now()

        # Session / Context evidence.
        _write_json(
            output / "session_evidence" / "session_context.json",
            {
                "session_id": session_id,
                "run_result": run_result,
            },
        )
        _write_json(
            output / "session_evidence" / "taichu_calls.json",
            _taichu_calls(run_dir),
        )
        _write_json(
            output / "session_evidence" / "stage_revisions.json",
            {
                "stage_revisions": run_result.get("stage_revisions"),
                "parking_state": run_result.get("parking_state"),
            },
        )

        # CARLA state / verification evidence.
        _write_json(
            output / "carla_state" / "final_state.json",
            {
                "final": run_result.get("final"),
                "entry_result": run_result.get("entry_result"),
                "refinement": run_result.get("refinement"),
            },
        )
        _write_json(
            output / "carla_state" / "collision_cleanup.json",
            {
                "entry_collision_events": (
                    run_result.get("entry_result") or {}
                ).get("collision_events"),
                "entry_cleanup": (
                    run_result.get("entry_result") or {}
                ).get("cleanup"),
            },
        )
        for name, source in (
            ("run_result.json", run_dir / "result.json"),
            ("goal_understanding.json", run_dir / "goal_understanding" / "result.json"),
            ("target_binding.json", run_dir / "target_binding" / "binding.json"),
            ("approach_result.json", run_dir / "approach" / "result.json"),
            ("verification_result.json", run_dir / "target_verification" / "result.json"),
            ("alignment_result.json", run_dir / "alignment" / "result.json"),
            ("entry_result.json", run_dir / "entry" / "result.json"),
            ("refinement_result.json", run_dir / "refinement" / "result.json"),
            ("final_verification.json", run_dir / "final" / "final_verification_result.json"),
            ("completion_gate_decision.json", run_dir / "final" / "completion_gate_decision.json"),
        ):
            _copy_if_exists(source, output / "session_evidence" / name)
        _copy_if_exists(
            run_dir / "planner_bridge_stderr.log",
            output / "logs" / "planner_bridge_stderr.log",
        )
        _copy_if_exists(
            run_dir / "entry" / "kernel_host_stderr.log",
            output / "logs" / "kernel_host_stderr.log",
        )

        _write_json(output / "demo_result.json", demo)

        gates = (run_result.get("final") or {}).get("gate") or {}
        verifier = (run_result.get("final") or {}).get("verifier") or {}
        measurement = verifier.get("measurement") or {}
        readme = f"""# VLN-AVP Autonomous Valet Parking Demo

Real CARLA run recorded with an independent demo camera.

- Session: `{session_id}`
- Task: {live.INSTRUCTION}
- Parking execution: **{demo['parking_execution']}**
- Video recording: **{demo['video_recording']}**
- Video playback: **{demo['video_playback']}**
- Demo delivery: **{demo['demo_delivery']}**

## Final result

- FinalParkingVerifier: `{verifier.get('decision')}`
- ParkingCompletionGate: `{gates.get('decision')}`
- Final pose: x={measurement.get('x')}, y={measurement.get('y')},
  yaw={measurement.get('yaw_deg')} deg, speed={measurement.get('speed_mps')} m/s
- Distance to bay centre: {measurement.get('distance_to_center_m')} m
- Heading error: {measurement.get('heading_error_deg')} deg
- Boundary clearance: {measurement.get('boundary_clearance_m')} m

## Video

- File: `parking_demo.mp4`
- Resolution: 854x480, H.264/libx264, yuv420p, 20 fps
- SHA-256: `{recording.get('video_sha256')}`
- Frames received: {recording.get('frames_received')}
- Frames written: {recording.get('frames_written')}
- Frames dropped: {recording.get('frames_dropped')}
- Encoded output frames: {encoder.get('output_frames')}
- Static idle frames skipped by the encoder: {encoder.get('static_skipped_frames')}

The demo camera is `vln_demo_cam`, a separate 854x480 RGB sensor attached to
the ego behind/above the vehicle. It is not the Taichu observation camera and
does not control the vehicle. The run is one continuous Session; the video is
not assembled from different runs. Static model-wait frames may be skipped by
the presentation encoder; vehicle motion direction, order and results are not
changed.

Evidence: `run/` contains the raw CAP-08C-02 result and stage evidence;
`session_evidence/`, `carla_state/`, `stage_timeline.json`,
`recording_metadata.json`, `camera_frames/`, `screenshots/` and `logs/`
contain the recording and verification data.
"""
        (output / "README.md").write_text(readme, encoding="utf-8")

        print(
            json.dumps(
                {
                    "parking_execution": demo["parking_execution"],
                    "video_recording": demo["video_recording"],
                    "video_playback": demo["video_playback"],
                    "demo_delivery": demo["demo_delivery"],
                    "session_id": session_id,
                    "video_sha256": recording.get("video_sha256"),
                    "frames_received": recording.get("frames_received"),
                    "frames_dropped": recording.get("frames_dropped"),
                    "gate": gates.get("decision"),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
    return 0 if demo.get("demo_delivery") == "PASS" else 3


if __name__ == "__main__":
    sys.exit(main())
