#!/usr/bin/env python3
"""Fast PARTIAL_DEMO still-concat video for DEMO-01.

Writes only the unique real stills (title, three Taichu inference frames, three
verified-decision frames, final static parking photo) and uses ffmpeg concat
durations for the actual inference holds. This avoids writing hundreds of
identical frames and is equivalent to the static decision replay.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_demo_video as mdv
import make_demo_replay as replay


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--stills-dir", required=True)
    parser.add_argument("--title-hold", type=float, default=3.0)
    parser.add_argument("--decision-hold", type=float, default=2.5)
    parser.add_argument("--final-hold", type=float, default=5.0)
    args = parser.parse_args()

    run = json.load(open(Path(args.run_dir) / "result.json", encoding="utf-8"))
    rounds = run.get("rounds", [])
    final_goal = run.get("final_goal_evaluation") or {}
    final_photo_meta = run.get("final_photo") or {}
    final_photo = final_photo_meta.get("path")
    stills = Path(args.stills_dir)
    stills.mkdir(parents=True, exist_ok=True)
    entries = []

    def save(name, img, duration):
        path = stills / name
        img.save(path)
        entries.append((path, duration))

    save("title.png", replay._partial_title(), args.title_hold)
    final_meta = None
    for round_index, rd in enumerate(rounds, start=1):
        obs = rd.get("observation") or {}
        obs_path = obs.get("image_path")
        obs_frame = (obs.get("frame") or {}).get("frame_id")
        obs_ts = (obs.get("state") or {}).get("sim_timestamp") or 0.0
        meta = replay._meta(rd, round_index, len(rounds))
        final_meta = meta
        gen = mdv._gen_seconds(rd)
        save(
            f"round_{round_index:02d}_inference.png",
            mdv._compose(
                obs_path, obs_path, meta,
                f"Round {round_index} Taichu inference ({gen:.1f}s actual)",
                obs_frame, obs_ts,
                left_label=f"STATIC OBSERVATION / round {round_index}",
                right_label=f"TAUCHU INPUT / round {round_index}",
                quality="Medium",
            ),
            gen,
        )
        save(
            f"round_{round_index:02d}_decision.png",
            mdv._compose(
                obs_path, obs_path, meta,
                f"Round {round_index} verified decision (still frame; moving-camera video unavailable)",
                obs_frame, obs_ts,
                left_label=f"STATIC OBSERVATION / round {round_index}",
                right_label=f"TAUCHU INPUT / round {round_index}",
                quality="Medium",
            ),
            args.decision_hold,
        )
    if final_photo:
        save(
            "final_stop.png",
            mdv._compose(
                final_photo, final_photo, final_meta or {},
                f"FINAL STOP / goal_reached={final_goal.get('ok')} / distance={final_goal.get('distance_m')} m",
                final_photo_meta.get("frame"), 0.0,
                left_label="STATIC POST-RUN CAMERA",
                right_label="FINAL PARKING BAY",
                quality="Medium",
            ),
            args.final_hold,
        )

    concat_path = stills / "concat.txt"
    with open(concat_path, "w", encoding="utf-8") as handle:
        for path, duration in entries:
            handle.write(f"file '{path.resolve()}'\n")
            handle.write(f"duration {duration:.3f}\n")
        if entries:
            handle.write(f"file '{entries[-1][0].resolve()}'\n")
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = mdv.FFMPEG_LIBS + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    cmd = [
        mdv.FFMPEG, "-y", "-f", "concat", "-safe", "0", "-i", str(concat_path),
        "-vsync", "vfr", "-pix_fmt", "yuv420p",
        "-c:v", "mpeg4", "-q:v", "3",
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
        "mode": "static_decision_replay_still_concat",
        "stills": [str(path) for path, _ in entries],
        "map": run.get("meta", {}).get("map"),
        "task": run.get("meta", {}).get("task"),
        "run_id": run.get("meta", {}).get("run_id"),
        "start_node": run.get("meta", {}).get("start_node"),
        "goal_node": run.get("meta", {}).get("goal_node"),
        "task_status": run.get("task_status"),
        "final_goal": final_goal,
        "final_photo": final_photo_meta,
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
            "PARTIAL_DEMO: continuous moving-camera video unavailable (CARLA car-park RenderThread crashes during motion with Epic/Medium).",
            "All stills are real CARLA frames from the actual run; the observation panels are the exact Taichu inputs.",
            "Inference holds use the actual server generation time.",
            "The car stopped 5.674 m from bay 03; the bay remained empty; parking did not complete.",
            "No verified entrance/ramp route and no reverse parking in the current graph.",
        ],
    }
    with open(Path(args.out).with_suffix(".json"), "w", encoding="utf-8") as handle:
        json.dump(metadata, handle, indent=1, ensure_ascii=False)
    print(json.dumps({"video": str(args.out), "duration_s": duration, "stills": len(entries)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
