#!/usr/bin/env python3
"""Validate the CAP-12-DEMO-02 Chinese demo MP4 with PyAV.

Read-only: decodes the encoded video, checks stream properties, detects
near-black frames and long frozen runs, extracts frames at fixed timestamps
for visual inspection of Chinese glyph rendering, and records SHA-256.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import av
import numpy as np


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--video", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--expect-width", type=int, default=1920)
    parser.add_argument("--expect-height", type=int, default=1080)
    parser.add_argument("--expect-fps", type=float, default=25.0)
    parser.add_argument("--expect-duration", type=float, default=440.0)
    parser.add_argument("--duration-tolerance", type=float, default=2.0)
    parser.add_argument(
        "--sample-times",
        default=(
            "5,20,35,50,70,85,100,118,125,140,155,175,200,215,235,250,"
            "257,270,280,300,305,320,327,335,350,365,380,395,410,420,430"
        ),
    )
    args = parser.parse_args()

    video_path = Path(args.video)
    out_dir = Path(args.out_dir)
    frames_dir = out_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    sample_times = sorted({float(item) for item in args.sample_times.split(",")})

    record: dict = {
        "video": str(video_path),
        "exists": video_path.is_file(),
        "size_bytes": video_path.stat().st_size if video_path.is_file() else 0,
        "sha256": _sha256(video_path) if video_path.is_file() else None,
        "decoded_frames": 0,
        "near_black_frames": 0,
        "frozen_runs": [],
        "longest_frozen_frames": 0,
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
        rate = stream_info["average_rate"] or args.expect_fps
        targets = list(sample_times)
        target_index = 0
        decoded = 0
        luma_values: list[float] = []
        previous: np.ndarray | None = None
        frozen_run = 0
        current_run_start = 0
        for index, frame in enumerate(container.decode(stream)):
            array = frame.to_ndarray(format="rgb24")
            luma = float(
                (
                    0.2126 * array[:, :, 0]
                    + 0.7152 * array[:, :, 1]
                    + 0.0722 * array[:, :, 2]
                ).mean()
            )
            luma_values.append(luma)
            if luma < 5.0:
                record["near_black_frames"] += 1
            if previous is not None:
                diff = float(
                    np.abs(
                        array[::9, ::9].astype(np.int16)
                        - previous[::9, ::9].astype(np.int16)
                    ).mean()
                )
                if diff < 0.35:
                    if frozen_run == 0:
                        current_run_start = index
                    frozen_run += 1
                else:
                    if frozen_run >= 50:
                        record["frozen_runs"].append(
                            {
                                "start_frame": current_run_start,
                                "frames": frozen_run,
                                "start_s": round(current_run_start / rate, 3),
                            }
                        )
                    frozen_run = 0
                record["longest_frozen_frames"] = max(
                    record["longest_frozen_frames"], frozen_run
                )
            previous = array
            frame_time = index / rate
            while (
                target_index < len(targets)
                and frame_time + 1e-9 >= targets[target_index]
            ):
                stamp = targets[target_index]
                sample_path = frames_dir / f"frame_{stamp:07.2f}s.png"
                frame.to_image().save(sample_path)
                record["samples"].append(
                    {
                        "requested_s": stamp,
                        "decoded_index": index,
                        "decoded_s": round(frame_time, 3),
                        "file": str(sample_path),
                        "luma_mean": round(luma, 3),
                    }
                )
                target_index += 1
            decoded += 1
        if frozen_run >= 50:
            record["frozen_runs"].append(
                {
                    "start_frame": current_run_start,
                    "frames": frozen_run,
                    "start_s": round(current_run_start / rate, 3),
                }
            )
        record["decoded_frames"] = decoded
        if luma_values:
            record["luma_mean_min"] = round(min(luma_values), 3)
            record["luma_mean_max"] = round(max(luma_values), 3)
        container.close()
    except Exception as error:  # noqa: BLE001
        record["error"] = f"{type(error).__name__}: {error}"

    stream_info = record["stream"]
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
        "codec_h264": stream_info.get("codec") == "h264",
        "width_ok": stream_info.get("width") == args.expect_width,
        "height_ok": stream_info.get("height") == args.expect_height,
        "pix_fmt_yuv420p": stream_info.get("pix_fmt") == "yuv420p",
        "fps_ok": (
            stream_info.get("average_rate") is not None
            and abs(stream_info["average_rate"] - args.expect_fps) < 0.5
        ),
        "duration_ok": (
            decoded_duration is not None
            and abs(decoded_duration - args.expect_duration)
            <= args.duration_tolerance
        ),
        "not_black": (
            record["decoded_frames"] > 0
            and record["near_black_frames"] < 0.01 * record["decoded_frames"]
        ),
        # Static Chinese presentation scenes hold identical frames by design;
        # only a near-global freeze would indicate an encoding failure.
        "no_global_freeze": (
            record["decoded_frames"] > 0
            and record["longest_frozen_frames"] < 0.2 * record["decoded_frames"]
        ),
        "all_samples_extracted": len(record["samples"]) == len(sample_times),
    }
    record["checks"] = checks
    record["ok"] = all(checks.values())
    _write_json(out_dir / "video_validation.json", record)
    print(json.dumps(record["checks"], indent=1))
    print(
        f"frames={record['decoded_frames']} duration={record['decoded_duration_s']}s "
        f"size={record['size_bytes']} sha256={record['sha256']}"
    )
    return 0 if record["ok"] else 3


if __name__ == "__main__":
    raise SystemExit(main())
