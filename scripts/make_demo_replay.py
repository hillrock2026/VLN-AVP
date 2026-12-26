#!/usr/bin/env python3
"""STATIC decision-replay video for DEMO-01.

The CARLA car-park build crashes its RenderThread when a camera is active while
the vehicle moves, so this replay uses only real recorded stills from the actual
run: the four 1280x720 Taichu observation frames and the final static parking
photo.  Each inference hold uses the actual server generation time and is
labelled; decisions/status come only from result.json.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from PIL import Image, ImageDraw
import make_demo_video as mdv


def _partial_title():
    img = Image.new("RGB", (mdv.OUT_W, mdv.OUT_H), (8, 10, 14))
    draw = ImageDraw.Draw(img)
    draw.text((80, 70), "VLN-AVP", font=mdv._font(60, bold=True), fill=(255, 235, 140))
    draw.text((80, 145), "B1 car park navigation + parking attempt", font=mdv._font(36, bold=True), fill=(235, 235, 235))
    mdv._draw_lines(
        draw,
        [
            "PARTIAL_DEMO | CARLA 0.10.0 Medium | UndergroundCarPark B1 | ZDTaichu5.0-9B + Agent-Kernel",
            "",
            "What is real: three Taichu decisions, route arbitration, safety precheck, Kernel segments,",
            "CARLA pose changes, and the static post-run parking-bay photo. The left/right stills are",
            "the exact 1280x720 observation images supplied to Taichu.",
            "",
            "Actual result: the car reached the B1 goal area; the parking edge stopped 5.674 m from",
            "bay 03 (Kernel stopped, execution_error). The bay remained empty in the final photo.",
            "Continuous moving-camera video is unavailable: CARLA's car-park RenderThread crashed",
            "with Epic and Medium at 1280x720/960x540/640x360 while the vehicle moved.",
            "No verified entrance/ramp route exists in the current graph; no reverse parking.",
            "This is a static decision replay, not a continuous driving video, and not FULL_DEMO_PASS.",
        ],
        80,
        205,
        mdv._font(23),
        fill=(220, 220, 220),
        spacing=7,
    )
    return img


def _meta(rd, index, count):
    return {
        "round": index,
        "count": count,
        "target": (rd.get("observation") or {}).get("target"),
        "decision": (rd.get("decision") or {}).get("decision") or {},
        "arbitration": rd.get("arbitration") or {},
        "execution": rd.get("execution") or {},
        "goal_evaluation": rd.get("goal_evaluation") or {},
        "response_id": (rd.get("request") or {}).get("server_response_id"),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--composed-dir", required=True)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--title-hold", type=float, default=3.0)
    parser.add_argument("--decision-hold", type=float, default=2.5)
    parser.add_argument("--final-hold", type=float, default=5.0)
    args = parser.parse_args()

    run = json.load(open(Path(args.run_dir) / "result.json", encoding="utf-8"))
    rounds = run.get("rounds", [])
    final_goal = run.get("final_goal_evaluation") or {}
    final_photo = (run.get("final_photo") or {}).get("path")
    composed = Path(args.composed_dir)
    composed.mkdir(parents=True, exist_ok=True)
    manifest = []
    index = 0

    def emit(img, phase, round_index, source):
        nonlocal index
        path = composed / f"frame_{index:06d}.png"
        img.save(path)
        manifest.append(
            {
                "index": index,
                "phase": phase,
                "round": round_index,
                "source": source,
            }
        )
        index += 1

    title = _partial_title()
    for _ in range(max(1, int(args.title_hold * args.fps))):
        emit(title, "title", None, "title")

    final_meta = None
    for round_index, rd in enumerate(rounds, start=1):
        obs = rd.get("observation") or {}
        obs_path = obs.get("image_path")
        obs_frame = (obs.get("frame") or {}).get("frame_id")
        obs_ts = (obs.get("state") or {}).get("sim_timestamp") or 0.0
        meta = _meta(rd, round_index, len(rounds))
        final_meta = meta
        hold = max(1, int(round(mdv._gen_seconds(rd) * args.fps)))
        for _ in range(hold):
            emit(
                mdv._compose(
                    obs_path, obs_path, meta,
                    f"Round {round_index} Taichu inference ({mdv._gen_seconds(rd):.1f}s actual)",
                    obs_frame, obs_ts,
                ),
                "inference", round_index, obs_path,
            )
        for _ in range(max(1, int(args.decision_hold * args.fps))):
            emit(
                mdv._compose(
                    obs_path, obs_path, meta,
                    f"Round {round_index} verified decision (still frame; moving-camera video unavailable)",
                    obs_frame, obs_ts,
                ),
                "decision", round_index, obs_path,
            )

    if final_photo:
        final_img = mdv._compose(
            final_photo, final_photo, final_meta or {},
            f"FINAL STOP / goal_reached={final_goal.get('ok')} / distance={final_goal.get('distance_m')} m",
            (run.get("final_photo") or {}).get("frame"), 0.0,
        )
        for _ in range(max(1, int(args.final_hold * args.fps))):
            emit(final_img, "final_hold", len(rounds), final_photo)

    with open(composed / "manifest.json", "w", encoding="utf-8") as handle:
        json.dump({"frames": len(manifest), "fps": args.fps, "items": manifest}, handle, indent=1)
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = mdv.FFMPEG_LIBS + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    cmd = [
        mdv.FFMPEG, "-y", "-framerate", str(args.fps),
        "-i", str(composed / "frame_%06d.png"),
        "-c:v", "libopenh264", "-b:v", "4M", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(args.out),
    ]
    print("encoding:", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True, env=env)
    duration = None
    try:
        probe = subprocess.run(
            [mdv.FFPROBE, "-v", "error", "-show_entries", "format=duration",
             "-of", "default=noprint_wrappers=1:nokey=1", str(args.out)],
            capture_output=True, text=True, env=env,
        )
        duration = float(probe.stdout.strip())
    except Exception:
        pass
    metadata = {
        "video": str(args.out),
        "duration_s": duration,
        "fps": args.fps,
        "composed_frames": len(manifest),
        "mode": "static_decision_replay",
        "map": run.get("meta", {}).get("map"),
        "task": run.get("meta", {}).get("task"),
        "run_id": run.get("meta", {}).get("run_id"),
        "start_node": run.get("meta", {}).get("start_node"),
        "goal_node": run.get("meta", {}).get("goal_node"),
        "task_status": run.get("task_status"),
        "final_goal": final_goal,
        "final_photo": run.get("final_photo"),
        "rounds": [
            {
                "round": rd.get("round"),
                "target": (rd.get("observation") or {}).get("target"),
                "frame": (rd.get("observation") or {}).get("frame", {}).get("frame_id"),
                "image": (rd.get("observation") or {}).get("image_path"),
                "response_id": (rd.get("request") or {}).get("server_response_id"),
                "generation_s": mdv._gen_seconds(rd),
                "decision": (rd.get("decision") or {}).get("decision"),
                "selected_edge": (rd.get("arbitration") or {}).get("selected_edge"),
                "route": (rd.get("arbitration") or {}).get("selected_route_node_ids"),
                "precheck": (rd.get("execution") or {}).get("initial_safety"),
                "kernel": (((rd.get("execution") or {}).get("kernel") or {}).get("response") or {}).get("execution_status"),
                "moved_m": (rd.get("execution") or {}).get("moved_m"),
                "goal": rd.get("goal_evaluation"),
            }
            for rd in rounds
        ],
        "notes": [
            "PARTIAL_DEMO: the CARLA car-park RenderThread crashes when a camera is active during vehicle motion; continuous moving-camera video is not available.",
            "Every still is a real CARLA frame from the actual run; the left/right panels are the exact Taichu observation inputs.",
            "Inference holds use the actual server generation time and are labelled.",
            "The final still is the static post-run camera; the car stopped 5.674 m from bay 03 and the bay is empty.",
            "The current map graph has no verified entrance/ramp route; the forward nose-in parking attempt did not complete.",
        ],
    }
    with open(Path(args.out).with_suffix(".json"), "w", encoding="utf-8") as handle:
        json.dump(metadata, handle, indent=1, ensure_ascii=False)
    print(json.dumps({"video": str(args.out), "duration_s": duration, "frames": len(manifest)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
