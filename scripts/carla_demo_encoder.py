#!/usr/bin/env python3
"""Independent demo-video encoder for the VLN-AVP parking demonstration.

Runs in an analysis environment that has PyAV, NumPy and Pillow. It reads raw
BGRA frames from stdin (produced by the CARLA-side recorder), draws a light
HUD, and writes an H.264/yuv420p MP4. It never controls CARLA or the vehicle.

The encoder also:
* prepends a real-task intro card and appends a success/failure outro card;
* polls a stage-control JSON file written by the CARLA-side recorder;
* drops only near-identical static frames to keep the model-wait periods
  watchable (motion frames are kept);
* writes screenshot samples, frame samples and encoder metadata.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
INTRO_SECONDS = 4.0
OUTRO_SECONDS = 5.0


def _font(size: int) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_PATH, size=size)


def _read_exact(stream, count: int) -> bytes | None:
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            if not chunks:
                return None
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def _stage_display(stage: str) -> str:
    mapping = {
        "GOAL_UNDERSTANDING": "GOAL UNDERSTANDING",
        "TARGET_BINDING": "TARGET BINDING",
        "APPROACH": "APPROACH NAVIGATION",
        "TARGET_VERIFICATION": "TARGET VERIFICATION",
        "ALIGNMENT": "ALIGNMENT",
        "ENTRY": "ENTRY",
        "POSE_REFINEMENT": "POSE REFINEMENT",
        "FINAL_VERIFICATION": "FINAL VERIFICATION",
        "COMPLETED": "PARKING COMPLETED",
        "INITIALIZING": "INITIALIZING",
    }
    return mapping.get(stage, stage.replace("_", " "))


def _draw_box(draw, xy, text, font, fill=(0, 0, 0, 150), color=(255, 255, 255, 255)):
    left, top, right, bottom = draw.textbbox((0, 0), text, font=font)
    width = right - left
    height = bottom - top
    x, y = xy
    draw.rectangle(
        (x - 6, y - 4, x + width + 6, y + height + 6),
        fill=fill,
    )
    draw.text((x, y), text, font=font, fill=color)


def _intro_frames(
    width: int,
    height: int,
    *,
    session_id: str,
    task_text: str,
    target_bay: str = "",
    obstacle_bay: str = "",
    flags_text: str = "",
):
    image = Image.new("RGB", (width, height), (9, 16, 30))
    draw = ImageDraw.Draw(image, "RGBA")
    draw.rectangle((0, 0, width, 6), fill=(40, 180, 255, 255))
    draw.text((48, 90), "VLN-AVP", font=_font(52), fill=(255, 255, 255))
    draw.text(
        (50, 160),
        "Vision-Language Autonomous Valet Parking",
        font=_font(24),
        fill=(180, 215, 255),
    )
    draw.text((50, 230), "Task", font=_font(20), fill=(120, 180, 220))
    draw.text((50, 262), task_text, font=_font(22), fill=(255, 255, 255))
    if target_bay or obstacle_bay:
        draw.text(
            (50, 300),
            f"TARGET: {target_bay or 'n/a'}    "
            f"OBSTACLE: {obstacle_bay or 'none'}",
            font=_font(20),
            fill=(255, 225, 150),
        )
    draw.text(
        (50, 330),
        f"Agent-Kernel Session: {session_id[:44]}",
        font=_font(17),
        fill=(150, 220, 180),
    )
    draw.text(
        (50, 362),
        "REAL CARLA RUN - NO REPLAY",
        font=_font(16),
        fill=(255, 210, 120),
    )
    if flags_text:
        draw.text((50, 392), flags_text, font=_font(15), fill=(170, 220, 255))
    draw.text(
        (50, 424),
        "Taichu 5.0-9B | Agent-Kernel Session | VLN-AVP Skills",
        font=_font(15),
        fill=(160, 170, 190),
    )
    frames = int(INTRO_SECONDS * 20)
    array = np.asarray(image)
    return [array.copy() for _ in range(frames)]


def _outro_frames(width: int, height: int, result: dict):
    image = Image.new("RGB", (width, height), (9, 16, 30))
    draw = ImageDraw.Draw(image, "RGBA")
    draw.rectangle((0, 0, width, 6), fill=(40, 180, 255, 255))
    completed = bool(result.get("parking_completed"))
    if completed:
        verifier = (result.get("final") or {}).get("verifier") or {}
        gate = (result.get("final") or {}).get("gate") or {}
        verifier_checks = verifier.get("checks") or {}
        gate_checks = gate.get("checks") or {}
        verifier_passed = sum(1 for value in verifier_checks.values() if value)
        gate_passed = sum(1 for value in gate_checks.values() if value)
        draw.text(
            (48, 70),
            "FINAL PARKING VERIFICATION",
            font=_font(26),
            fill=(200, 220, 255),
        )
        draw.text(
            (48, 118),
            f"Verifier checks: {verifier_passed}/{len(verifier_checks)}"
            f"   Gate checks: {gate_passed}/{len(gate_checks)}",
            font=_font(20),
            fill=(80, 230, 140),
        )
        draw.text(
            (48, 160),
            "PARKING COMPLETED",
            font=_font(40),
            fill=(80, 240, 140),
        )
        state = verifier.get("measurement") or {}
        summary = result.get("demo_summary") or {}
        lines = [
            f"Session: {str(result.get('session_id'))[:44]}",
            f"Position: x={state.get('x')}  y={state.get('y')}",
            f"Heading error: {state.get('heading_error_deg')} deg",
            f"Distance to bay centre: {state.get('distance_to_center_m')} m",
            f"Boundary clearance: {state.get('boundary_clearance_m')} m",
            f"Final speed: {state.get('speed_mps')} m/s",
            f"Gate: {gate.get('decision')}",
            f"Gate decision id: {str(gate.get('decision_id'))[:24]}...",
        ]
        if summary:
            lines.extend(
                [
                    "Kernel-authorized motions: "
                    f"{summary.get('kernel_authorized_motions')}",
                    "Collision events: "
                    f"{summary.get('collision_events')}",
                    f"Memory: {summary.get('memory')}   "
                    f"Endpoint override: {summary.get('endpoint_override')}",
                ]
            )
        y = 226
        for line in lines:
            draw.text((50, y), line, font=_font(16), fill=(220, 225, 235))
            y += 22
    else:
        draw.text(
            (48, 100),
            "RUN NOT COMPLETED",
            font=_font(40),
            fill=(255, 110, 110),
        )
        stage = (result.get("parking_state") or {}).get("current_stage")
        draw.text(
            (50, 170),
            f"Stopped at: {stage}",
            font=_font(22),
            fill=(255, 220, 160),
        )
        reason = str(result.get("error") or "")[:180]
        draw.text(
            (50, 215),
            reason,
            font=_font(16),
            fill=(220, 220, 220),
        )
        draw.text(
            (50, 270),
            "No success card is shown because the gate did not pass.",
            font=_font(18),
            fill=(220, 220, 220),
        )
    frames = int(OUTRO_SECONDS * 20)
    array = np.asarray(image)
    return [array.copy() for _ in range(frames)]


def _hud_frame(
    array: np.ndarray,
    stage: str,
    session_id: str,
    *,
    target_bay: str = "",
    obstacle_bay: str = "",
) -> Image.Image:
    image = Image.fromarray(array, mode="RGB")
    draw = ImageDraw.Draw(image, "RGBA")
    _draw_box(
        draw,
        (18, 16),
        "VLN-AVP | AUTONOMOUS VALET PARKING",
        _font(17),
    )
    _draw_box(
        draw,
        (image.width - 300, 16),
        "AGENT-KERNEL SESSION ACTIVE",
        _font(14),
        fill=(20, 80, 50, 160),
        color=(160, 255, 190, 255),
    )
    if target_bay or obstacle_bay:
        _draw_box(
            draw,
            (18, 50),
            f"TARGET {target_bay or 'n/a'} | OBSTACLE {obstacle_bay or 'none'}",
            _font(14),
            fill=(0, 0, 0, 130),
            color=(255, 225, 150, 255),
        )
    _draw_box(
        draw,
        (18, image.height - 52),
        f"CURRENT STAGE - {_stage_display(stage)}",
        _font(18),
        fill=(10, 30, 55, 170),
        color=(170, 220, 255, 255),
    )
    _draw_box(
        draw,
        (image.width - 300, image.height - 48),
        f"SESSION {session_id[:28]}",
        _font(13),
        fill=(0, 0, 0, 130),
        color=(190, 200, 215, 255),
    )
    return image


def _poll_control(path: Path, last: str) -> tuple[str, dict]:
    try:
        raw = path.read_text(encoding="utf-8")
        payload = json.loads(raw)
        stage = str(payload.get("stage") or last)
        return stage, payload
    except Exception:
        return last, {}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True)
    parser.add_argument("--width", type=int, default=854)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--session-id", required=True)
    parser.add_argument("--task-text", required=True)
    parser.add_argument("--control-file", required=True)
    parser.add_argument("--outro-file", required=True)
    parser.add_argument("--frames-dir", required=True)
    parser.add_argument("--screenshots-dir", required=True)
    parser.add_argument("--static-threshold", type=float, default=0.01)
    parser.add_argument("--static-keep-every", type=int, default=10)
    parser.add_argument("--target-bay", default="")
    parser.add_argument("--obstacle-bay", default="")
    parser.add_argument("--flags-text", default="")
    args = parser.parse_args(argv)

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    frames_dir = Path(args.frames_dir)
    screenshots_dir = Path(args.screenshots_dir)
    frames_dir.mkdir(parents=True, exist_ok=True)
    screenshots_dir.mkdir(parents=True, exist_ok=True)
    control_path = Path(args.control_file)
    outro_path = Path(args.outro_file)

    width, height, fps = args.width, args.height, args.fps
    frame_bytes = width * height * 4
    encoder_meta = {
        "width": width,
        "height": height,
        "fps": fps,
        "codec": "h264",
        "encoder": "libx264",
        "pix_fmt": "yuv420p",
        "intro_frames": 0,
        "main_input_frames": 0,
        "main_encoded_frames": 0,
        "static_skipped_frames": 0,
        "outro_frames": 0,
        "output_frames": 0,
        "playback_ok": False,
        "error": None,
    }
    stage_video: list[dict] = []
    screenshots: list[dict] = []
    main_frame_index = 0
    output_frame_index = 0
    current_stage = "INITIALIZING"
    last_encoded_frame = None
    static_run = 0
    last_control_mtime = None

    container = av.open(str(output), mode="w")
    stream = container.add_stream("libx264", rate=fps)
    stream.width = width
    stream.height = height
    stream.pix_fmt = "yuv420p"
    stream.options = {"crf": "23", "preset": "veryfast"}

    def encode(array: np.ndarray) -> None:
        nonlocal output_frame_index
        frame = av.VideoFrame.from_ndarray(array, format="rgb24")
        frame.pts = output_frame_index
        for packet in stream.encode(frame):
            container.mux(packet)
        output_frame_index += 1

    try:
        for frame in _intro_frames(
            width,
            height,
            session_id=args.session_id,
            task_text=args.task_text,
            target_bay=args.target_bay,
            obstacle_bay=args.obstacle_bay,
            flags_text=args.flags_text,
        ):
            encode(frame)
        encoder_meta["intro_frames"] = output_frame_index

        stdin = sys.stdin.buffer
        while True:
            raw = _read_exact(stdin, frame_bytes)
            if raw is None:
                break
            main_frame_index += 1
            try:
                bgra = np.frombuffer(raw, dtype=np.uint8).reshape(
                    height, width, 4
                )
                rgb = bgra[:, :, :3][:, :, ::-1].copy()
            except Exception as error:
                encoder_meta["error"] = f"frame decode: {error}"
                break

            try:
                mtime = control_path.stat().st_mtime_ns
            except OSError:
                mtime = None
            if mtime != last_control_mtime:
                last_control_mtime = mtime
                new_stage, _payload = _poll_control(control_path, current_stage)
                if new_stage != current_stage:
                    current_stage = new_stage
                    static_run = 0
                    image = _hud_frame(
                        rgb,
                        current_stage,
                        args.session_id,
                        target_bay=args.target_bay,
                        obstacle_bay=args.obstacle_bay,
                    )
                    image.save(
                        screenshots_dir
                        / f"{len(screenshots):02d}_{current_stage}.png"
                    )
                    screenshots.append(
                        {
                            "stage": current_stage,
                            "output_frame": output_frame_index,
                            "video_s": round(output_frame_index / fps, 3),
                        }
                    )
                    stage_video.append(
                        {
                            "stage": current_stage,
                            "display": _stage_display(current_stage),
                            "first_output_frame": output_frame_index,
                            "video_s": round(output_frame_index / fps, 3),
                        }
                    )
                    encode(np.asarray(image))
                    last_encoded_frame = rgb.copy()
                    static_run = 0
                    continue

            if last_encoded_frame is not None:
                diff = float(
                    np.mean(
                        np.abs(
                            rgb.astype(np.int16)
                            - last_encoded_frame.astype(np.int16)
                        )
                    )
                )
                if diff < args.static_threshold:
                    static_run += 1
                    if static_run % max(1, args.static_keep_every) != 0:
                        encoder_meta["static_skipped_frames"] += 1
                        continue
                else:
                    static_run = 0
            image = _hud_frame(
                rgb,
                current_stage,
                args.session_id,
                target_bay=args.target_bay,
                obstacle_bay=args.obstacle_bay,
            )
            encode(np.asarray(image))
            encoder_meta["main_encoded_frames"] += 1
            last_encoded_frame = rgb.copy()
            if output_frame_index % 20 == 0:
                image.save(frames_dir / f"frame_{output_frame_index:06d}.png")

        encoder_meta["main_input_frames"] = main_frame_index
        result = {}
        if outro_path.is_file():
            try:
                result = json.loads(outro_path.read_text(encoding="utf-8"))
            except Exception:
                result = {}
        for frame in _outro_frames(width, height, result):
            encode(frame)
        encoder_meta["outro_frames"] = int(OUTRO_SECONDS * fps)
        encoder_meta["output_frames"] = output_frame_index
        encoder_meta["duration_s"] = round(output_frame_index / fps, 3)
        for packet in stream.encode():
            container.mux(packet)
    except Exception as error:
        encoder_meta["error"] = f"{type(error).__name__}: {error}"
    finally:
        try:
            container.close()
        except Exception as error:
            encoder_meta["error"] = (
                encoder_meta.get("error") or f"close: {error}"
            )

    try:
        probe = av.open(str(output))
        video = probe.streams.video[0]
        decoded = 0
        first = None
        last = None
        for frame in probe.decode(video):
            array = frame.to_ndarray(format="rgb24")
            if first is None:
                first = array
            last = array
            decoded += 1
            if decoded >= 5:
                break
        encoder_meta["playback_ok"] = bool(decoded > 0)
        encoder_meta["probe_codec"] = video.codec_context.name
        encoder_meta["probe_width"] = video.width
        encoder_meta["probe_height"] = video.height
        encoder_meta["probe_fps"] = (
            None if video.average_rate is None else float(video.average_rate)
        )
        encoder_meta["probe_pix_fmt"] = video.pix_fmt
        probe.close()
    except Exception as error:
        encoder_meta["playback_error"] = f"{type(error).__name__}: {error}"

    _write_json(output.with_suffix(".encoder.json"), encoder_meta)
    _write_json(output.with_suffix(".stages.json"), stage_video)
    _write_json(output.with_suffix(".screenshots.json"), screenshots)
    return 0 if encoder_meta["playback_ok"] else 2


if __name__ == "__main__":
    sys.exit(main())
