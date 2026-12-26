#!/usr/bin/env python
"""AB-02-02-02A: multi-view CARLA capture of the priority parking areas.

The ego is spawned at a recorded scenario start and held stationary; cameras
are placed at fixed world poses. No obstacle is added, moved or removed, and no
vehicle motion command is issued. Each view is encoded to MP4 with a fixed
ffmpeg binary and accompanied by camera/ego/frame metadata.

Usage::

    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/ab02_02_02a_capture_videos.py \
        --output-dir docs/evidence/ab-02-02-02a/videos
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import carla  # noqa: E402

import carla_parking_nav as nav01b  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402

from vln.carla.joint_parking import live_ego_start  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_CENTER,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_POLYGON,
)
from vln.carla.session import leftover_actors  # noqa: E402

FFMPEG = Path("/home/gaosong/anaconda3/envs/venv/bin/ffmpeg")
NORTH_STRIP_POLYGON = (
    (-12.822189941406252, -15.0),
    (-3.2, -15.0),
    (-3.2, -11.2),
    (-12.822189941406252, -11.2),
)

AREAS = (
    {
        "area_id": "bay03_row",
        "target": "bay03/park_slot",
        "polygon": BAY03_POLYGON,
        "center": BAY03_CENTER,
        "entry_xy": (-4.0, -17.74),
        "start": (-4.2, -11.7, -90.0),
        "geometry_source": "production measured bay03 AlignmentTarget",
    },
    {
        "area_id": "bay11_row",
        "target": "bay11/bay11_slot",
        "polygon": BAY11_POLYGON,
        "center": BAY11_CENTER,
        "entry_xy": (-4.0, -14.89),
        "start": (-4.2, -11.7, -90.0),
        "geometry_source": "measured bay11 polygon; derived staging/Entry",
    },
    {
        "area_id": "north_strip_row",
        "target": "bay_w7_north_strip/bay_w7_north_strip_slot",
        "polygon": NORTH_STRIP_POLYGON,
        "center": (-8.97, -13.025),
        "entry_xy": (-3.0, -13.025),
        "start": (-5.1, -9.9, -75.0),
        "geometry_source": "CAP-12-03-07 measured candidate; estimated boundary",
    },
)


def _write(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str) + "\n",
        encoding="utf-8",
    )


def _tf(x: float, y: float, z: float, yaw: float, pitch: float = 0.0) -> carla.Transform:
    return carla.Transform(
        carla.Location(x=x, y=y, z=z),
        carla.Rotation(yaw=yaw, pitch=pitch),
    )


def _views(area: dict) -> dict[str, carla.Transform]:
    cx, cy = area["center"]
    ex, ey = area["entry_xy"]
    sx, sy, syaw = area["start"]
    south_y = min(point[1] for point in area["polygon"])
    north_y = max(point[1] for point in area["polygon"])
    return {
        # Below the overhead beams, looking across the whole row.
        "high_panorama": _tf(cx, north_y + 3.5, 7.55, yaw=-90.0, pitch=-28.0),
        # The real stationary ego pose (driver/roof view).
        "vehicle_view": _tf(sx, sy, 7.35, yaw=syaw, pitch=0.0),
        # Looking at the bay entrance / target.
        "target_entry": _tf(ex + 3.0, ey + 0.6, 7.20, yaw=180.0, pitch=-5.0),
        # Two opposing oblique views of the surrounding obstacles/columns.
        "obstacle_left": _tf(ex + 3.0, ey + 2.4, 7.20, yaw=135.0, pitch=-5.0),
        "obstacle_right": _tf(ex + 3.0, ey - 1.2, 7.20, yaw=-135.0, pitch=-5.0),
    }


def _capture_view(
    session,
    area_id: str,
    view_name: str,
    transform: carla.Transform,
    *,
    output: Path,
    frames: int,
    fps: int,
    width: int,
    height: int,
) -> dict:
    view_dir = output / area_id / view_name
    frame_dir = view_dir / "frames"
    frame_dir.mkdir(parents=True, exist_ok=True)
    for old in frame_dir.glob("frame_*.png"):
        old.unlink()

    world = session.world
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(width))
    bp.set_attribute("image_size_y", str(height))
    bp.set_attribute("fov", "95")
    camera = world.spawn_actor(bp, transform)
    lock = threading.Lock()
    saved: list[int] = []

    def on_image(image) -> None:
        index = len(saved) + 1
        image.save_to_disk(str(frame_dir / f"frame_{index:04d}.png"))
        with lock:
            saved.append(int(image.frame))

    camera.listen(on_image)
    for _ in range(frames):
        world.tick()
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        with lock:
            if len(saved) >= frames:
                break
        time.sleep(0.05)
    camera.stop()
    camera.destroy()
    with lock:
        frame_values = list(saved)

    mp4 = view_dir / f"{view_name}.mp4"
    subprocess.run(
        [
            str(FFMPEG),
            "-y",
            "-loglevel",
            "error",
            "-framerate",
            str(fps),
            "-start_number",
            "1",
            "-i",
            str(frame_dir / "frame_%04d.png"),
            "-c:v",
            "mpeg4",
            "-q:v",
            "4",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(mp4),
        ],
        check=True,
    )
    return {
        "area_id": area_id,
        "view": view_name,
        "video": str(mp4.relative_to(output)),
        "frames_dir": str(frame_dir.relative_to(output)),
        "frame_count": len(frame_values),
        "fps": fps,
        "resolution": [width, height],
        "camera_transform": {
            "x": round(transform.location.x, 6),
            "y": round(transform.location.y, 6),
            "z": round(transform.location.z, 6),
            "yaw_deg": round(transform.rotation.yaw, 6),
            "pitch_deg": round(transform.rotation.pitch, 6),
            "roll_deg": round(transform.rotation.roll, 6),
        },
        "frame_start": min(frame_values) if frame_values else None,
        "frame_end": max(frame_values) if frame_values else None,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=REPO_ROOT / "docs/evidence/ab-02-02-02a/videos",
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--frames", type=int, default=40)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    args = parser.parse_args(argv)

    if not FFMPEG.is_file():
        raise SystemExit(f"ffmpeg is missing: {FFMPEG}")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    manifest: dict[str, Any] = {
        "schema": "vln.skill.ab02.area_video_capture.v1",
        "captured_at_utc": datetime.now(timezone.utc).isoformat(),
        "ffmpeg": str(FFMPEG),
        "no_obstacle_change": True,
        "vehicle_motion": False,
        "areas": [],
    }

    for area in AREAS:
        area_id = area["area_id"]
        area_dir = output / area_id
        area_dir.mkdir(parents=True, exist_ok=True)
        plan = {
            "area": {
                **area,
                "polygon": [list(point) for point in area["polygon"]],
                "center": list(area["center"]),
                "entry_xy": list(area["entry_xy"]),
            },
            "views": {
                name: {
                    "x": tf.location.x,
                    "y": tf.location.y,
                    "z": tf.location.z,
                    "yaw_deg": tf.rotation.yaw,
                    "pitch_deg": tf.rotation.pitch,
                }
                for name, tf in _views(area).items()
            },
        }
        _write(area_dir / "capture_plan.json", plan)

        session = None
        area_manifest: dict[str, Any] = {
            "area_id": area_id,
            "target": area["target"],
            "geometry_source": area["geometry_source"],
            "polygon": [list(point) for point in area["polygon"]],
            "entry_xy": list(area["entry_xy"]),
            "ego": None,
            "videos": [],
            "cleanup": None,
        }
        try:
            session = nav01b.Session(
                args.host, args.port, str(area_dir / "session"), map_name="UndergroundCarPark"
            )
            leftovers = leftover_actors(session.world)
            if leftovers:
                raise RuntimeError(
                    "world already contains vln_ actors; refusing to capture an "
                    "unknown scene"
                )
            sx, sy, syaw = area["start"]
            ego = session.spawn_vehicle(nav01e.EGO_ROLE, sx, sy, 6.7, syaw)
            session.tick(40)
            ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            session.tick(10)
            start = live_ego_start(
                ego,
                captured_at_utc=datetime.now(timezone.utc).isoformat(),
                source="live stationary ego during video capture",
            )
            area_manifest["ego"] = start.to_metadata()
            views = _views(area)
            # The vehicle view is the only view with the real ego present.
            record = _capture_view(
                session,
                area_id,
                "vehicle_view",
                views["vehicle_view"],
                output=output,
                frames=args.frames,
                fps=args.fps,
                width=args.width,
                height=args.height,
            )
            record["ego_transform"] = start.to_metadata()
            record["target"] = area["target"]
            area_manifest["videos"].append(record)
            _write(area_dir / "metadata.json", area_manifest)
            # Remove the stationary ego so the area/obstacle views show the
            # original scene layout without the capture vehicle.
            try:
                ego.destroy()
            except RuntimeError:
                pass
            if ego in session.actors:
                session.actors.remove(ego)
            session.tick(2)
            for name, transform in views.items():
                if name == "vehicle_view":
                    continue
                record = _capture_view(
                    session,
                    area_id,
                    name,
                    transform,
                    output=output,
                    frames=args.frames,
                    fps=args.fps,
                    width=args.width,
                    height=args.height,
                )
                record["ego_transform"] = start.to_metadata()
                record["ego_present_in_view"] = False
                record["target"] = area["target"]
                area_manifest["videos"].append(record)
                _write(area_dir / "metadata.json", area_manifest)
        except Exception as error:
            area_manifest["error"] = f"{type(error).__name__}: {error}"
        finally:
            if session is not None:
                try:
                    session.close()
                    time.sleep(0.3)
                    area_manifest["cleanup"] = {
                        "leftover_vln_actors": len(leftover_actors(session.world))
                    }
                except Exception as error:
                    area_manifest["cleanup"] = {
                        "error": f"{type(error).__name__}: {error}"
                    }
            _write(area_dir / "metadata.json", area_manifest)
            manifest["areas"].append(area_manifest)

    _write(output / "manifest.json", manifest)
    print(
        json.dumps(
            {
                "output": str(output),
                "areas": [
                    {
                        "area_id": item["area_id"],
                        "videos": len(item["videos"]),
                        "cleanup": item.get("cleanup"),
                        "error": item.get("error"),
                    }
                    for item in manifest["areas"]
                ],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())