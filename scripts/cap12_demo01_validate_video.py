#!/usr/bin/env python3
"""Validate the CAP-12-DEMO-01 MP4 with PyAV and extract sample frames.

Runs in the analysis environment (PyAV + NumPy + Pillow). It never touches
CARLA, the vehicle or the run result; it only reads the encoded video.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import av
import numpy as np


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--samples", type=int, default=8)
    parser.add_argument("--expect-width", type=int, default=854)
    parser.add_argument("--expect-height", type=int, default=480)
    parser.add_argument("--expect-fps", type=float, default=20.0)
    args = parser.parse_args()

    video_path = Path(args.video)
    out_dir = Path(args.out_dir)
    frames_dir = out_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)

    record = {
        "video": str(video_path),
        "exists": video_path.is_file(),
        "size_bytes": video_path.stat().st_size if video_path.is_file() else 0,
        "decoded_frames": 0,
        "near_black_frames": 0,
        "luma_mean_min": None,
        "luma_mean_max": None,
        "samples": [],
        "stream": {},
        "error": None,
    }
    if not record["exists"] or record["size_bytes"] <= 0:
        record["error"] = "video file missing or empty"
        _write_json(out_dir / "video_validation.json", record)
        return 2

    try:
        container = av.open(str(video_path))
        stream = container.streams.video[0]
        record["stream"] = {
            "codec": stream.codec_context.name,
            "width": stream.width,
            "height": stream.height,
            "pix_fmt": stream.pix_fmt,
            "average_rate": (
                None if stream.average_rate is None else float(stream.average_rate)
            ),
            "declared_duration_s": (
                None
                if stream.duration is None or stream.time_base is None
                else float(stream.duration * stream.time_base)
            ),
        }
        stream_info = record["stream"]
        decoded = 0
        luma_values = []
        rate = stream_info["average_rate"] or args.expect_fps
        duration_guess = stream_info["declared_duration_s"] or 0.0
        estimate = max(1, int(duration_guess * rate))
        sample_interval = max(1, estimate // max(1, args.samples))
        for index, frame in enumerate(container.decode(stream)):
            array = frame.to_ndarray(format="rgb24")
            luma = float(
                (0.2126 * array[:, :, 0] + 0.7152 * array[:, :, 1]
                 + 0.0722 * array[:, :, 2]).mean()
            )
            luma_values.append(luma)
            if luma < 5.0:
                record["near_black_frames"] += 1
            if (
                index % sample_interval == 0
                and len(record["samples"]) < args.samples
            ):
                sample_path = frames_dir / f"sample_{index:06d}.png"
                frame.to_image().save(sample_path)
                record["samples"].append(
                    {
                        "decoded_index": index,
                        "pts": frame.pts,
                        "file": str(sample_path),
                        "luma_mean": round(luma, 3),
                    }
                )
            decoded += 1
        record["decoded_frames"] = decoded
        if luma_values:
            record["luma_mean_min"] = round(min(luma_values), 3)
            record["luma_mean_max"] = round(max(luma_values), 3)
        container.close()
    except Exception as error:  # noqa: BLE001
        record["error"] = f"{type(error).__name__}: {error}"

    stream_info = record["stream"]
    duration = stream_info.get("declared_duration_s")
    decoded_duration = (
        None
        if not stream_info or not stream_info.get("average_rate")
        else record["decoded_frames"] / stream_info["average_rate"]
    )
    record["decoded_duration_s"] = (
        None if decoded_duration is None else round(decoded_duration, 3)
    )
    checks = {
        "file_exists": record["exists"],
        "non_empty": record["size_bytes"] > 0,
        "video_stream_present": bool(stream_info),
        "decodes": record["decoded_frames"] > 0 and record["error"] is None,
        "width_ok": stream_info.get("width") == args.expect_width,
        "height_ok": stream_info.get("height") == args.expect_height,
        "fps_ok": (
            stream_info.get("average_rate") is not None
            and abs(stream_info["average_rate"] - args.expect_fps) < 0.5
        ),
        "duration_positive": (
            (duration is None or duration > 0.0)
            and (decoded_duration or 0.0) > 0.0
        ),
        "not_black": (
            record["decoded_frames"] > 0
            and record["near_black_frames"] < 0.5 * record["decoded_frames"]
        ),
        "sample_frames_extracted": len(record["samples"]) > 0,
    }
    record["checks"] = checks
    record["ok"] = all(checks.values())
    _write_json(out_dir / "video_validation.json", record)
    print(json.dumps(record, indent=1, ensure_ascii=False))
    return 0 if record["ok"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
