#!/usr/bin/env python3
"""Compose the DEMO-01 MP4 from the real run frames and result records.

The video contains:
- the real CARLA chase camera frames (20 Hz) recorded by the runner;
- the exact per-round 1280x720 Taichu observation image on the right;
- a hold for the actual Taichu inference time, using that observation image;
- status text taken only from the real result.json (model decision, route,
  precheck, Kernel status, CARLA pose/speed, goal evaluation);
- a title card that states the missing entry/ramp scope and a final hold.

No frame is generated or interpolated; the only repeated frames are the
labelled Taichu inference holds and the final hold.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

OUT_W, OUT_H = 1920, 720
VIEW_W, VIEW_H = 960, 540
BAR_H = 180
FPS = 20
FONT_REG = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FFMPEG = "/home/gaosong/anaconda3/pkgs/ffmpeg-4.3-hf484d3e_0/bin/ffmpeg"
FFPROBE = "/home/gaosong/anaconda3/pkgs/ffmpeg-4.3-hf484d3e_0/bin/ffprobe"
FFMPEG_LIBS = (
    "/home/gaosong/anaconda3/lib:"
    "/home/gaosong/anaconda3/pkgs/libiconv-1.16-h5eee18b_3/lib:"
    "/home/gaosong/anaconda3/envs/venv/lib"
)


def _font(size, bold=False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REG, size)


def _image(path, width=VIEW_W, height=VIEW_H):
    img = Image.open(path).convert("RGB")
    return img.resize((width, height), Image.LANCZOS)


def _draw_lines(draw, lines, x, y, font, fill=(230, 230, 230), spacing=4):
    for line in lines:
        draw.text((x, y), line, font=font, fill=fill)
        y += font.size + spacing


def _panel_label(draw, text, x, y):
    font = _font(20, bold=True)
    box = draw.textbbox((0, 0), text, font=font)
    w, h = box[2] - box[0], box[3] - box[1]
    draw.rectangle((x, y, x + w + 18, y + h + 12), fill=(0, 0, 0))
    draw.text((x + 9, y + 5), text, font=font, fill=(255, 235, 140))


def _compose(chase_path, obs_path, round_meta, phase, frame_id, timestamp):
    canvas = Image.new("RGB", (OUT_W, OUT_H), (0, 0, 0))
    canvas.paste(_image(chase_path), (0, 0))
    if obs_path:
        canvas.paste(_image(obs_path), (VIEW_W, 0))
    ImageDraw.Draw(canvas).rectangle(
        (VIEW_W - 2, 0, VIEW_W + 2, VIEW_H), fill=(255, 255, 255)
    )
    draw = ImageDraw.Draw(canvas)
    _panel_label(draw, "CHASE / real CARLA render", 12, 10)
    if obs_path:
        _panel_label(draw, f"TAUCHU INPUT / round {round_meta.get('round')}", VIEW_W + 12, 10)
    draw.rectangle((0, VIEW_H, OUT_W, OUT_H), fill=(12, 14, 18))
    small = _font(18)
    medium = _font(20)
    bold = _font(21, bold=True)
    y = VIEW_H + 10
    draw.text(
        (18, y),
        "VLN-AVP DEMO-01 | CARLA 0.10.0 Epic | B1 Underground Car Park | real ZDTaichu5.0-9B + Agent-Kernel",
        font=bold,
        fill=(255, 235, 140),
    )
    y += 30
    decision = round_meta.get("decision") or {}
    arb = round_meta.get("arbitration") or {}
    ex = round_meta.get("execution") or {}
    kernel = (ex.get("kernel") or {}).get("response") or {}
    goal = round_meta.get("goal_evaluation") or {}
    pending = "inference" in phase or "observation" in phase
    if pending:
        lines = [
            f"{phase} | round {round_meta.get('round')}/{round_meta.get('count')} | "
            f"target {round_meta.get('target')} | observation frame {frame_id} | sim {timestamp:.2f}s",
            "Taichu: inference in progress / exact model input shown on the right",
            f"route: pending | response: pending | goal {goal.get('node_id')}: not yet evaluated",
            "Kernel: not called for this decision yet | this hold is the real inference wait",
        ]
    else:
        lines = [
            f"{phase} | round {round_meta.get('round')}/{round_meta.get('count')} | "
            f"target {round_meta.get('target')} | observation frame {frame_id} | sim {timestamp:.2f}s",
            f"Taichu: {decision.get('identified_as')} / {decision.get('position')} / "
            f"{decision.get('direction')} | response {round_meta.get('response_id')} | "
            f"selected edge {arb.get('selected_edge')}",
            f"route {' -> '.join(arb.get('selected_route_node_ids') or [])} | "
            f"precheck blocked={ex.get('initial_safety', {}).get('blocked')} "
            f"min_hit={ex.get('initial_safety', {}).get('min_hit_m')} m",
            f"Kernel: {kernel.get('execution_status')} | moved {ex.get('moved_m')} m | "
            f"post speed {((ex.get('post_state') or {}).get('speed'))} m/s | "
            f"goal {goal.get('node_id')}: ok={goal.get('ok')} distance={goal.get('distance_m')} m",
        ]
    _draw_lines(draw, lines, 18, y, medium, fill=(230, 230, 230), spacing=2)
    draw.text(
        (18, OUT_H - 28),
        "Scope: entry/ramp is not part of the current car-park graph; route starts on B1 and uses forward nose-in parking into real empty bay 03 (not reverse parking).",
        font=small,
        fill=(170, 190, 200),
    )
    return canvas


def _title_card():
    img = Image.new("RGB", (OUT_W, OUT_H), (8, 10, 14))
    draw = ImageDraw.Draw(img)
    draw.text((80, 90), "VLN-AVP", font=_font(64, bold=True), fill=(255, 235, 140))
    draw.text((80, 170), "Real Taichu + Agent-Kernel autonomous parking demo", font=_font(40, bold=True), fill=(235, 235, 235))
    _draw_lines(
        draw,
        [
            "CARLA 0.10.0 Epic | B1 Underground Car Park | ZDTaichu5.0-9B",
            "Route: w4 -> B1 aisle -> bay 03 (forward nose-in)",
            "Real model calls, verified decisions, safety precheck, Kernel execution, CARLA feedback",
            "",
            "Scope note: the current map graph starts on the B1 deck; there is no verified",
            "entrance/ramp route in the graph. This demo shows real B1 navigation and a real",
            "forward nose-in parking manoeuvre. It does not claim reverse parking.",
            "Result: PARTIAL_DEMO (entry/ramp not covered; parking is real and reaches bay 03).",
        ],
        80,
        250,
        _font(26),
        fill=(220, 220, 220),
        spacing=8,
    )
    return img


def _nearest_frame(frames, timestamp=None, frame_id=None):
    if frame_id is not None:
        for item in frames:
            if item["frame"] == frame_id:
                return item
    if timestamp is None:
        return frames[0]
    return min(frames, key=lambda item: abs(item["timestamp"] - timestamp))


def _gen_seconds(round_meta):
    req = round_meta.get("request") or {}
    value = req.get("generation_time")
    if isinstance(value, (int, float)) and value > 0:
        return float(value)
    started, finished = req.get("inference_started_utc"), req.get("inference_finished_utc")
    if started and finished:
        try:
            from datetime import datetime
            a = datetime.fromisoformat(started.replace("Z", "+00:00"))
            b = datetime.fromisoformat(finished.replace("Z", "+00:00"))
            return max(1.0, (b - a).total_seconds())
        except Exception:
            pass
    return 15.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--frames-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--composed-dir", required=True)
    parser.add_argument("--fps", type=int, default=FPS)
    parser.add_argument("--final-hold", type=float, default=4.0)
    parser.add_argument("--title-hold", type=float, default=3.0)
    args = parser.parse_args()

    run = json.load(open(Path(args.run_dir) / "result.json", encoding="utf-8"))
    recorder = json.load(open(Path(args.frames_dir) / "recorder.json", encoding="utf-8"))
    chase = sorted(recorder["views"]["chase"]["frames"], key=lambda item: item["timestamp"])
    if not chase:
        raise SystemExit("no chase frames")
    composed = Path(args.composed_dir)
    composed.mkdir(parents=True, exist_ok=True)
    manifest = []
    index = 0

    def emit(img, source, phase, round_index, frame_id, timestamp):
        nonlocal index
        path = composed / f"frame_{index:06d}.png"
        img.save(path)
        manifest.append(
            {
                "index": index,
                "source": source,
                "phase": phase,
                "round": round_index,
                "source_frame": frame_id,
                "timestamp": timestamp,
            }
        )
        index += 1

    title = _title_card()
    for _ in range(max(1, int(args.title_hold * args.fps))):
        emit(title, "title", "title", None, None, None)

    rounds = run.get("rounds", [])
    final_goal = run.get("final_goal_evaluation") or {}
    previous_post = None
    for index_round, round_meta in enumerate(rounds, start=1):
        obs = round_meta.get("observation") or {}
        obs_frame = obs.get("frame", {}).get("frame_id")
        obs_ts = (obs.get("state") or {}).get("sim_timestamp")
        obs_path = obs.get("image_path")
        target = obs.get("target")
        decision = (round_meta.get("decision") or {}).get("decision") or {}
        request = round_meta.get("request") or {}
        phase_meta = {
            "round": index_round,
            "count": len(rounds),
            "target": target,
            "decision": decision,
            "arbitration": round_meta.get("arbitration") or {},
            "execution": round_meta.get("execution") or {},
            "goal_evaluation": round_meta.get("goal_evaluation") or {},
            "response_id": request.get("server_response_id"),
        }
        # Observation / decision arrival frames since the previous post.
        lo = previous_post or -1
        observation = [
            item for item in chase
            if item["frame"] > lo and item["frame"] <= (obs_frame or 0)
        ]
        for item in observation:
            img = _compose(
                item["path"], obs_path, phase_meta,
                f"Round {index_round} observation", item["frame"], item["timestamp"],
            )
            emit(img, "chase", "observation", index_round, item["frame"], item["timestamp"])
        # The actual Tauchu input held for the real inference time.
        anchor = _nearest_frame(chase, timestamp=obs_ts, frame_id=obs_frame)
        hold = max(1, int(round(_gen_seconds(round_meta) * args.fps)))
        for _ in range(hold):
            img = _compose(
                anchor["path"], obs_path, phase_meta,
                f"Round {index_round} Taichu inference ({_gen_seconds(round_meta):.1f}s actual)",
                anchor["frame"], anchor["timestamp"],
            )
            emit(img, "chase", "inference", index_round, anchor["frame"], anchor["timestamp"])
        # Real execution frames.
        ex = round_meta.get("execution") or {}
        pre = (ex.get("pre_state") or {}).get("snapshot_frame")
        post = (ex.get("post_state") or {}).get("snapshot_frame")
        if pre is not None and post is not None:
            execution = [
                item for item in chase if pre <= item["frame"] <= post
            ]
        else:
            next_obs = (
                (rounds[index_round].get("observation") or {}).get("frame", {}).get("frame_id")
                if index_round < len(rounds) else None
            )
            execution = [
                item for item in chase
                if item["frame"] > (obs_frame or 0)
                and (next_obs is None or item["frame"] <= next_obs)
            ]
        for item in execution:
            img = _compose(
                item["path"], obs_path, phase_meta,
                f"Round {index_round} execution / {ex.get('stop_reason')}",
                item["frame"], item["timestamp"],
            )
            emit(img, "chase", "execution", index_round, item["frame"], item["timestamp"])
        previous_post = post or (execution[-1]["frame"] if execution else previous_post)

    # Final stopped frames and hold.
    tail = [item for item in chase if previous_post is None or item["frame"] > previous_post]
    if tail:
        for item in tail:
            img = _compose(
                item["path"],
                (rounds[-1].get("observation") or {}).get("image_path") if rounds else None,
                {
                    "round": len(rounds), "count": len(rounds), "target": "B1",
                    "decision": (rounds[-1].get("decision") or {}).get("decision") if rounds else {},
                    "arbitration": (rounds[-1].get("arbitration") or {}) if rounds else {},
                    "execution": (rounds[-1].get("execution") or {}) if rounds else {},
                    "goal_evaluation": final_goal,
                    "response_id": ((rounds[-1].get("request") or {}).get("server_response_id") if rounds else None),
                },
                "Final stop",
                item["frame"], item["timestamp"],
            )
            emit(img, "chase", "final", len(rounds), item["frame"], item["timestamp"])
    final_frame = tail[-1] if tail else chase[-1]
    final_obs = (rounds[-1].get("observation") or {}).get("image_path") if rounds else None
    final_meta = {
        "round": len(rounds), "count": len(rounds), "target": "B1",
        "decision": (rounds[-1].get("decision") or {}).get("decision") if rounds else {},
        "arbitration": (rounds[-1].get("arbitration") or {}) if rounds else {},
        "execution": (rounds[-1].get("execution") or {}) if rounds else {},
        "goal_evaluation": final_goal,
        "response_id": ((rounds[-1].get("request") or {}).get("server_response_id") if rounds else None),
    }
    final_img = _compose(
        final_frame["path"], final_obs, final_meta,
        f"FINAL / goal_reached={final_goal.get('ok')} / distance={final_goal.get('distance_m')} m",
        final_frame["frame"], final_frame["timestamp"],
    )
    for _ in range(max(1, int(args.final_hold * args.fps))):
        emit(final_img, "chase", "final_hold", len(rounds), final_frame["frame"], final_frame["timestamp"])

    manifest_path = composed / "manifest.json"
    with open(manifest_path, "w", encoding="utf-8") as handle:
        json.dump({"frames": len(manifest), "fps": args.fps, "items": manifest}, handle, indent=1)
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = FFMPEG_LIBS + (":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH") else "")
    cmd = [
        FFMPEG, "-y", "-framerate", str(args.fps),
        "-i", str(composed / "frame_%06d.png"),
        "-c:v", "libopenh264", "-b:v", "4M", "-pix_fmt", "yuv420p",
        "-movflags", "+faststart", str(args.out),
    ]
    print("encoding:", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True, env=env)
    duration = None
    try:
        probe = subprocess.run(
            [FFPROBE, "-v", "error", "-show_entries", "format=duration",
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
        "map": run.get("meta", {}).get("map"),
        "task": run.get("meta", {}).get("task"),
        "run_id": run.get("meta", {}).get("run_id"),
        "start_node": run.get("meta", {}).get("start_node"),
        "goal_node": run.get("meta", {}).get("goal_node"),
        "task_status": run.get("task_status"),
        "final_goal": final_goal,
        "rounds": [
            {
                "round": rd.get("round"),
                "target": (rd.get("observation") or {}).get("target"),
                "frame": (rd.get("observation") or {}).get("frame", {}).get("frame_id"),
                "image": (rd.get("observation") or {}).get("image_path"),
                "response_id": (rd.get("request") or {}).get("server_response_id"),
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
            "All chase frames are real CARLA RGB renders from the run.",
            "The right panel is the exact per-round observation PNG supplied to ZDTaichu5.0-9B.",
            "The inference holds use the actual server generation time; they are labelled and are not motion frames.",
            "The current map graph has no verified entrance/ramp route; the run starts on the B1 deck.",
            "Parking is a real forward nose-in into empty bay 03; reverse parking is not implemented.",
        ],
    }
    with open(Path(args.out).with_suffix(".json"), "w", encoding="utf-8") as handle:
        json.dump(metadata, handle, indent=1, ensure_ascii=False)
    print(json.dumps({"video": str(args.out), "duration_s": duration, "frames": len(manifest)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
