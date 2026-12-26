#!/usr/bin/env python3
"""Compose the DEMO-01 MP4 from the real run frames and result records.

Left panel: the real CARLA onboard execution frames (one camera per segment,
created only after Taichu/arbitration; no camera during model calls).
Right panel: the exact 1280x720 observation PNG sent to ZDTaichu5.0-9B.
The hold for each round uses the actual server generation time and is labelled
as an inference wait; no frame is generated or interpolated.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
from datetime import datetime
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

OUT_W, OUT_H = 1920, 720
VIEW_W, VIEW_H = 960, 540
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
    return img.resize((width, height), Image.Resampling.LANCZOS)


def _draw_lines(draw, lines, x, y, font, fill=(230, 230, 230), spacing=2):
    for line in lines:
        draw.text((x, y), line, font=font, fill=fill)
        y += font.size + spacing


def _panel_label(draw, text, x, y):
    font = _font(19, bold=True)
    box = draw.textbbox((0, 0), text, font=font)
    w, h = box[2] - box[0], box[3] - box[1]
    draw.rectangle((x, y, x + w + 16, y + h + 12), fill=(0, 0, 0))
    draw.text((x + 8, y + 5), text, font=font, fill=(255, 235, 140))


def _compose(left_path, right_path, meta, phase, frame_id, timestamp, *, left_label=None, right_label=None, quality="Epic"):
    canvas = Image.new("RGB", (OUT_W, OUT_H), (0, 0, 0))
    canvas.paste(_image(left_path), (0, 0))
    if right_path:
        canvas.paste(_image(right_path), (VIEW_W, 0))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle((VIEW_W - 2, 0, VIEW_W + 2, VIEW_H), fill=(255, 255, 255))
    draw.rectangle((0, VIEW_H, OUT_W, OUT_H), fill=(12, 14, 18))
    _panel_label(draw, left_label or "ONBOARD / real CARLA render", 12, 10)
    if right_path:
        _panel_label(draw, right_label or f"TAUCHU INPUT / round {meta.get('round')}", VIEW_W + 12, 10)
    small = _font(18)
    medium = _font(20)
    bold = _font(21, bold=True)
    draw.text(
        (18, VIEW_H + 10),
        f"VLN-AVP DEMO-01 | CARLA 0.10.0 {quality} | B1 Underground Car Park | real ZDTaichu5.0-9B + Agent-Kernel",
        font=bold,
        fill=(255, 235, 140),
    )
    decision = meta.get("decision") or {}
    arb = meta.get("arbitration") or {}
    ex = meta.get("execution") or {}
    kernel = (ex.get("kernel") or {}).get("response") or {}
    goal = meta.get("goal_evaluation") or {}
    pending = "inference" in phase
    if pending:
        lines = [
            f"{phase} | round {meta.get('round')}/{meta.get('count')} | target {meta.get('target')} | "
            f"observation frame {frame_id} | sim {timestamp:.2f}s",
            "Taichu: inference in progress / exact model input shown on the right",
            f"route: pending | response: pending | goal {goal.get('node_id')}: not yet evaluated",
            "Kernel: not called for this decision yet | this hold is the real inference wait",
        ]
    else:
        lines = [
            f"{phase} | round {meta.get('round')}/{meta.get('count')} | target {meta.get('target')} | "
            f"observation frame {frame_id} | sim {timestamp:.2f}s",
            f"Taichu: {decision.get('identified_as')} / {decision.get('position')} / "
            f"{decision.get('direction')} | response {meta.get('response_id')} | "
            f"selected edge {arb.get('selected_edge')}",
            f"route {' -> '.join(arb.get('selected_route_node_ids') or [])} | "
            f"precheck blocked={ex.get('initial_safety', {}).get('blocked')} "
            f"min_hit={ex.get('initial_safety', {}).get('min_hit_m')} m",
            f"Kernel: {kernel.get('execution_status')} | moved {ex.get('moved_m')} m | "
            f"post speed {(ex.get('post_state') or {}).get('speed')} m/s | "
            f"goal {goal.get('node_id')}: ok={goal.get('ok')} distance={goal.get('distance_m')} m",
        ]
    _draw_lines(draw, lines, 18, VIEW_H + 42, medium, fill=(230, 230, 230), spacing=2)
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
    draw.text((80, 80), "VLN-AVP", font=_font(64, bold=True), fill=(255, 235, 140))
    draw.text((80, 160), "Real Taichu + Agent-Kernel autonomous parking demo", font=_font(38, bold=True), fill=(235, 235, 235))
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
        240,
        _font(25),
        fill=(220, 220, 220),
        spacing=8,
    )
    return img


def _gen_seconds(round_meta):
    req = round_meta.get("request") or {}
    value = req.get("generation_time")
    if isinstance(value, (int, float)) and value > 0:
        return float(value)
    started, finished = req.get("inference_started_utc"), req.get("inference_finished_utc")
    if started and finished:
        try:
            a = datetime.fromisoformat(started.replace("Z", "+00:00"))
            b = datetime.fromisoformat(finished.replace("Z", "+00:00"))
            return max(1.0, (b - a).total_seconds())
        except Exception:
            pass
    return 15.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--composed-dir", required=True)
    parser.add_argument("--fps", type=int, default=FPS)
    parser.add_argument("--final-hold", type=float, default=4.0)
    parser.add_argument("--title-hold", type=float, default=3.0)
    args = parser.parse_args()

    run = json.load(open(Path(args.run_dir) / "result.json", encoding="utf-8"))
    rounds = run.get("rounds", [])
    final_goal = run.get("final_goal_evaluation") or {}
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

    previous_frame = None
    final_meta = None
    final_obs = None
    for round_index, rd in enumerate(rounds, start=1):
        obs = rd.get("observation") or {}
        obs_path = obs.get("image_path")
        obs_frame = (obs.get("frame") or {}).get("frame_id")
        obs_ts = (obs.get("state") or {}).get("sim_timestamp") or 0.0
        target = obs.get("target")
        req = rd.get("request") or {}
        meta = {
            "round": round_index,
            "count": len(rounds),
            "target": target,
            "decision": (rd.get("decision") or {}).get("decision") or {},
            "arbitration": rd.get("arbitration") or {},
            "execution": rd.get("execution") or {},
            "goal_evaluation": rd.get("goal_evaluation") or {},
            "response_id": req.get("server_response_id"),
        }
        final_meta = meta
        final_obs = obs_path
        video = rd.get("video") or {}
        frames = sorted(
            ((video.get("views") or {}).get("onboard") or {}).get("frames", []),
            key=lambda item: item["timestamp"],
        )
        left = previous_frame["path"] if previous_frame else obs_path
        left_frame = previous_frame["frame"] if previous_frame else obs_frame
        left_ts = previous_frame["timestamp"] if previous_frame else obs_ts
        hold = max(1, int(round(_gen_seconds(rd) * args.fps)))
        for _ in range(hold):
            img = _compose(
                left, obs_path, meta,
                f"Round {round_index} Taichu inference ({_gen_seconds(rd):.1f}s actual)",
                left_frame, left_ts,
            )
            emit(img, "onboard", "inference", round_index, left_frame, left_ts)
        for item in frames:
            img = _compose(
                item["path"], obs_path, meta,
                f"Round {round_index} execution / {((rd.get('execution') or {}).get('stop_reason'))}",
                obs_frame, obs_ts,
            )
            emit(img, "onboard", "execution", round_index, obs_frame, obs_ts)
        if frames:
            previous_frame = frames[-1]

    if previous_frame is None:
        raise SystemExit("no video frames")
    final_img = _compose(
        previous_frame["path"], final_obs, final_meta or {},
        f"FINAL / goal_reached={final_goal.get('ok')} / distance={final_goal.get('distance_m')} m",
        previous_frame["frame"], previous_frame["timestamp"],
    )
    for _ in range(max(1, int(args.final_hold * args.fps))):
        emit(final_img, "onboard", "final_hold", len(rounds), previous_frame["frame"], previous_frame["timestamp"])

    with open(composed / "manifest.json", "w", encoding="utf-8") as handle:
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
                "generation_s": _gen_seconds(rd),
                "decision": (rd.get("decision") or {}).get("decision"),
                "selected_edge": (rd.get("arbitration") or {}).get("selected_edge"),
                "route": (rd.get("arbitration") or {}).get("selected_route_node_ids"),
                "precheck": (rd.get("execution") or {}).get("initial_safety"),
                "kernel": (((rd.get("execution") or {}).get("kernel") or {}).get("response") or {}).get("execution_status"),
                "moved_m": (rd.get("execution") or {}).get("moved_m"),
                "goal": rd.get("goal_evaluation"),
                "video_frames": len(((rd.get("video") or {}).get("views") or {}).get("onboard", {}).get("frames", [])),
            }
            for rd in rounds
        ],
        "notes": [
            "Left panel: real CARLA onboard execution frames; one camera per segment, created after Taichu/arbitration, destroyed before the next model call.",
            "Right panel: the exact per-round PNG supplied to ZDTaichu5.0-9B.",
            "Inference holds use the actual server generation time and are labelled; they are not motion frames.",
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
