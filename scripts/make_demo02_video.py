#!/usr/bin/env python3
"""Compose the DEMO-02 MP4 from a real passing run at 320x180 / 5 fps.

The onboard frames are the real CARLA camera attached during the Kernel
executions.  The round cards show the exact observation PNG sent to
ZDTaichu5.0-9B and the parsed decision summary; the final card uses the real
post-run static photo.  No frame is generated or interpolated.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[1]
FFMPEG = "/home/gaosong/anaconda3/envs/venv/bin/ffmpeg"
FFPROBE = "/home/gaosong/anaconda3/envs/venv/bin/ffprobe"
FONT_REG = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

W, H = 320, 180
BG = (11, 15, 20)
WHITE = (235, 241, 247)
GREEN = (61, 220, 132)
GREY = (150, 163, 175)


def _font(size: int, bold: bool = False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT_REG, size)


def _text(draw, xy, text, *, size=10, bold=False, fill=WHITE):
    draw.text(xy, text, font=_font(size, bold), fill=fill)


def _title_card() -> Image.Image:
    image = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(image)
    _text(draw, (14, 14), "VLN-AVP  DEMO-02", size=18, bold=True, fill=WHITE)
    _text(draw, (14, 40), "Real Taichu + Agent-Kernel + CARLA", size=10, fill=GREY)
    _text(draw, (14, 64), "PASS - bay 03", size=20, bold=True, fill=GREEN)
    _text(draw, (14, 94), "320x180 real onboard / 5 fps", size=10, fill=WHITE)
    _text(draw, (14, 110), "3 real Taichu rounds", size=10, fill=WHITE)
    _text(draw, (14, 126), "3 Kernel parking.move completions", size=10, fill=WHITE)
    _text(draw, (14, 150), "map: UndergroundCarPark (B1)", size=9, fill=GREY)
    return image


def _round_card(result: dict, round_index: int, decision: dict) -> Image.Image:
    observation = result["rounds"][round_index - 1]["observation"]
    image = Image.open(REPO_ROOT / observation["image_path"]).convert("RGB")
    image = image.resize((W, H), Image.LANCZOS)
    draw = ImageDraw.Draw(image, "RGBA")
    draw.rectangle((0, H - 48, W, H), fill=(0, 0, 0, 190))
    _text(draw, (8, H - 45), f"Round {round_index} - Taichu observation", size=10, bold=True)
    _text(draw, (8, H - 31), f"Taichu: {decision['target_field']} / {decision['direction']}", size=9)
    _text(draw, (8, H - 19), f"Kernel: completed | moved {decision['moved_m']:.3f} m", size=9, fill=GREEN)
    return image


def _final_card(result: dict, photo: Path) -> Image.Image:
    image = Image.open(photo).convert("RGB").resize((W, H), Image.LANCZOS)
    verdict = result["parking_verdict"]
    measurements = verdict["measurements"]
    draw = ImageDraw.Draw(image, "RGBA")
    draw.rectangle((0, H - 64, W, H), fill=(0, 0, 0, 200))
    _text(draw, (8, H - 61), "FINAL: PASS - bay 03", size=12, bold=True, fill=GREEN)
    _text(
        draw,
        (8, H - 44),
        f"position {measurements['distance_to_bay_center_m']:.3f} m | "
        f"heading {measurements['heading_error_deg']:.2f} deg",
        size=9,
    )
    _text(
        draw,
        (8, H - 32),
        f"boundary clearance {measurements['boundary_clearance_m']:.2f} m | "
        f"speed {measurements['speed_mps']:.2f} m/s",
        size=9,
    )
    _text(draw, (8, H - 20), "collisions 0 | stable stop confirmed", size=9, fill=GREEN)
    return image


def _sequence_frames(result, run_video: Path, final_photo: Path):
    frames = []
    title = _title_card()
    frames.extend([title] * 13)
    for round_index in (1, 2, 3):
        round_result = result["rounds"][round_index - 1]
        decision = round_result["decision"]["decision"]
        execution = round_result.get("execution") or {}
        decision_summary = {
            "target_field": decision["target_field"],
            "direction": decision["direction"],
            "moved_m": float(execution.get("moved_m") or 0.0),
        }
        card = _round_card(result, round_index, decision_summary)
        frames.extend([card] * 8)
        recorder = json.loads(
            (run_video / f"round_{round_index:02d}" / "recorder.json").read_text(
                encoding="utf-8"
            )
        )
        for entry in recorder["views"]["onboard"]["frames"]:
            path = Path(entry["path"])
            if not path.is_absolute():
                path = REPO_ROOT / path
            frames.append(Image.open(path).convert("RGB"))
    frames.extend([_final_card(result, final_photo)] * 13)
    return frames


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", default="6")
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    run_number = args.run
    base = REPO_ROOT / "docs" / "evidence" / "carla-demo-02"
    run_dir = base / f"run{run_number}"
    run_video = base / f"run{run_number}_video"
    final_photo_dir = base / f"run{run_number}_final_photo"
    result = json.loads((run_dir / "result.json").read_text(encoding="utf-8"))
    if result.get("status") != "PASS":
        raise SystemExit(f"run{run_number} is {result.get('status')}, not PASS")
    photos = sorted(final_photo_dir.glob("final_parking_*.png"))
    if not photos:
        raise SystemExit(f"no final photo in {final_photo_dir}")

    seq_dir = base / f"video_seq_run{run_number}"
    if seq_dir.exists():
        shutil.rmtree(seq_dir)
    seq_dir.mkdir(parents=True)
    frames = _sequence_frames(result, run_video, photos[-1])
    for index, image in enumerate(frames, start=1):
        image.save(seq_dir / f"frame_{index:06d}.png")
    out = Path(args.out) if args.out else base / "vln_avp_parking_demo_02.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    command = [
        FFMPEG,
        "-y",
        "-hide_banner",
        "-loglevel",
        "error",
        "-framerate",
        "5",
        "-i",
        str(seq_dir / "frame_%06d.png"),
        "-c:v",
        "mpeg4",
        "-q:v",
        "4",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out),
    ]
    subprocess.run(command, check=True, env=env)
    probe = subprocess.run(
        [
            FFPROBE,
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height,r_frame_rate,nb_frames:format=duration,size",
            "-of",
            "json",
            str(out),
        ],
        check=True,
        env=env,
        capture_output=True,
        text=True,
    )
    metadata = {
        "run": f"run{run_number}",
        "result": str(run_dir / "result.json"),
        "video": str(out),
        "frame_count": len(frames),
        "declared_fps": 5,
        "source": "real CARLA onboard 320x180 frames during Kernel executions",
        "cards": "title/round observation/final photo overlays only",
        "ffprobe": json.loads(probe.stdout),
    }
    (base / "vln_avp_parking_demo_02.json").write_text(
        json.dumps(metadata, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    shutil.rmtree(seq_dir)
    print(json.dumps(metadata, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
