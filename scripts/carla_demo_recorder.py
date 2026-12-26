"""CARLA-side demo camera + non-blocking recorder.

The demo camera is a separate RGB sensor attached to the ego. It never changes
the Taichu observation camera, vehicle control, synchronization settings or
fixed_delta_seconds. Frames are queued with a bounded buffer and sent to an
independent encoder process; the simulation is never blocked by video encoding.
"""

from __future__ import annotations

import hashlib
import json
import os
import queue
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

import carla

ENCODER_PYTHON = "/home/gaosong/anaconda3/envs/llama-factory/bin/python"
ENCODER_SCRIPT = str(
    Path(__file__).resolve().parent / "carla_demo_encoder.py"
)
WIDTH = 854
HEIGHT = 480
FPS = 20
QUEUE_MAX = 120
_SENTINEL = object()


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


class DemoRecorder:
    def __init__(
        self,
        output_dir: Path,
        *,
        session_id: str,
        task_text: str,
        camera_offset=(-6.0, 0.0, 2.0),
        camera_pitch=-15.0,
        camera_yaw=0.0,
        fov=90.0,
        target_bay: str = "",
        obstacle_bay: str = "",
        flags_text: str = "",
    ) -> None:
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.frames_dir = self.output_dir / "camera_frames"
        self.screenshots_dir = self.output_dir / "screenshots"
        self.log_dir = self.output_dir / "logs"
        for path in (self.frames_dir, self.screenshots_dir, self.log_dir):
            path.mkdir(parents=True, exist_ok=True)
        self.video_path = self.output_dir / "parking_demo.mp4"
        self.control_path = self.output_dir / "control.json"
        self.outro_path = self.output_dir / "outro.json"
        self.session_id = session_id
        self.task_text = task_text
        self.camera_offset = camera_offset
        self.camera_pitch = camera_pitch
        self.camera_yaw = camera_yaw
        self.fov = fov
        self.target_bay = target_bay
        self.obstacle_bay = obstacle_bay
        self.flags_text = flags_text

        self.session = None
        self.ego = None
        self.camera = None
        self.queue: queue.Queue = queue.Queue(maxsize=QUEUE_MAX)
        self.writer: threading.Thread | None = None
        self.encoder: subprocess.Popen | None = None
        self.encoder_stdout = None
        self.encoder_stderr = None
        self.start_monotonic = None
        self.start_utc = None
        self.start_frame = None
        self.end_frame = None
        self.frames_received = 0
        self.frames_written = 0
        self.frames_dropped = 0
        self.frame_errors = 0
        self.write_errors = 0
        self.last_frame_id = None
        self.current_stage = "INITIALIZING"
        self.stage_timeline: list[dict] = []
        self.encoder_meta = {}
        self.encoder_stages = []
        self.encoder_screenshots = []
        self.error = None
        self._lock = threading.Lock()

    # -- lifecycle ------------------------------------------------------
    def on_ego(self, session, ego, parked, output) -> None:
        self.session = session
        self.ego = ego
        self.start_monotonic = time.monotonic()
        self.start_utc = _utc_now()
        self.start_frame = int(session.world.get_snapshot().frame)

        self.encoder_stdout = open(
            self.log_dir / "encoder_stdout.log", "w", encoding="utf-8"
        )
        self.encoder_stderr = open(
            self.log_dir / "encoder_stderr.log", "w", encoding="utf-8"
        )
        self.encoder = subprocess.Popen(
            [
                ENCODER_PYTHON,
                ENCODER_SCRIPT,
                "--output", str(self.video_path),
                "--width", str(WIDTH),
                "--height", str(HEIGHT),
                "--fps", str(FPS),
                "--session-id", self.session_id,
                "--task-text", self.task_text,
                "--control-file", str(self.control_path),
                "--outro-file", str(self.outro_path),
                "--frames-dir", str(self.frames_dir),
                "--screenshots-dir", str(self.screenshots_dir),
                "--target-bay", self.target_bay,
                "--obstacle-bay", self.obstacle_bay,
                "--flags-text", self.flags_text,
            ],
            stdin=subprocess.PIPE,
            stdout=self.encoder_stdout,
            stderr=self.encoder_stderr,
            bufsize=0,
        )
        self.writer = threading.Thread(
            target=self._writer_loop, name="vln-demo-writer", daemon=True
        )
        self.writer.start()

        blueprint = session.world.get_blueprint_library().find(
            "sensor.camera.rgb"
        )
        blueprint.set_attribute("image_size_x", str(WIDTH))
        blueprint.set_attribute("image_size_y", str(HEIGHT))
        blueprint.set_attribute("fov", str(self.fov))
        blueprint.set_attribute("sensor_tick", "0.0")
        blueprint.set_attribute("role_name", "vln_demo_cam")
        transform = carla.Transform(
            carla.Location(
                x=self.camera_offset[0],
                y=self.camera_offset[1],
                z=self.camera_offset[2],
            ),
            carla.Rotation(pitch=self.camera_pitch, yaw=self.camera_yaw),
        )
        self.camera = session.world.spawn_actor(
            blueprint, transform, attach_to=ego
        )
        session.actors.append(self.camera)
        self.camera.listen(self._on_image)
        self._write_control("INITIALIZING", "recording")

    def on_stage(self, stage: str, status: str, state: dict, response) -> None:
        now = time.monotonic()
        elapsed = (
            None if self.start_monotonic is None else now - self.start_monotonic
        )
        if self.stage_timeline:
            last = self.stage_timeline[-1]
            if last.get("end_elapsed_s") is None:
                last["end_elapsed_s"] = (
                    None if elapsed is None else round(elapsed, 3)
                )
                last["end_utc"] = _utc_now()
        self.stage_timeline.append(
            {
                "stage": stage,
                "status": status,
                "start_elapsed_s": (
                    None if elapsed is None else round(elapsed, 3)
                ),
                "start_utc": _utc_now(),
                "end_elapsed_s": None,
                "end_utc": None,
                "context_revision": (
                    None
                    if response is None
                    else response.get("context_revision")
                ),
                "completed_stages": list(
                    (state or {}).get("completed_stages") or ()
                ),
                "current_state_stage": (state or {}).get("current_stage"),
            }
        )
        self.current_stage = stage
        self._write_control(stage, status)

    def finish(self, result: dict) -> dict:
        self.end_frame = (
            None
            if self.session is None
            else int(self.session.world.get_snapshot().frame)
        )
        end_monotonic = time.monotonic()
        if self.stage_timeline and self.stage_timeline[-1].get(
            "end_elapsed_s"
        ) is None:
            elapsed = (
                None
                if self.start_monotonic is None
                else end_monotonic - self.start_monotonic
            )
            self.stage_timeline[-1]["end_elapsed_s"] = (
                None if elapsed is None else round(elapsed, 3)
            )
            self.stage_timeline[-1]["end_utc"] = _utc_now()

        try:
            if self.camera is not None:
                if self.camera.is_alive:
                    self.camera.stop()
                    self.camera.destroy()
                if self.session is not None and self.camera in self.session.actors:
                    self.session.actors.remove(self.camera)
        except Exception as error:
            self.error = f"camera cleanup: {type(error).__name__}: {error}"
        self.camera = None

        _write_json(self.outro_path, result)
        self.queue.put(_SENTINEL)
        if self.writer is not None:
            self.writer.join(timeout=120.0)
        if self.encoder is not None:
            try:
                if self.encoder.stdin is not None:
                    self.encoder.stdin.close()
            except Exception:
                pass
            try:
                self.encoder.wait(timeout=180.0)
            except subprocess.TimeoutExpired:
                self.encoder.kill()
                self.encoder.wait(timeout=10.0)
                self.error = "encoder timeout"
        for handle in (self.encoder_stdout, self.encoder_stderr):
            try:
                if handle is not None:
                    handle.close()
            except Exception:
                pass

        encoder_meta_path = self.video_path.with_suffix(".encoder.json")
        stages_path = self.video_path.with_suffix(".stages.json")
        screenshots_path = self.video_path.with_suffix(".screenshots.json")
        if encoder_meta_path.is_file():
            try:
                self.encoder_meta = json.loads(
                    encoder_meta_path.read_text(encoding="utf-8")
                )
            except Exception as error:
                self.error = f"encoder metadata: {error}"
        if stages_path.is_file():
            try:
                self.encoder_stages = json.loads(
                    stages_path.read_text(encoding="utf-8")
                )
            except Exception:
                self.encoder_stages = []
        if screenshots_path.is_file():
            try:
                self.encoder_screenshots = json.loads(
                    screenshots_path.read_text(encoding="utf-8")
                )
            except Exception:
                self.encoder_screenshots = []

        for entry in self.stage_timeline:
            match = next(
                (
                    item
                    for item in self.encoder_stages
                    if item.get("stage") == entry.get("stage")
                ),
                None,
            )
            if match is not None:
                entry["video_start_s"] = match.get("video_s")
                entry["video_frame"] = match.get("first_output_frame")

        real_duration = (
            None
            if self.start_monotonic is None
            else round(end_monotonic - self.start_monotonic, 3)
        )
        video_sha = (
            _sha256_file(self.video_path)
            if self.video_path.is_file()
            else None
        )
        metadata = {
            "session_id": self.session_id,
            "task_text": self.task_text,
            "width": WIDTH,
            "height": HEIGHT,
            "fps": FPS,
            "codec": "h264",
            "encoder": "libx264",
            "pix_fmt": "yuv420p",
            "bitrate_target": "2M (CRF 23)",
            "video": str(self.video_path),
            "video_sha256": video_sha,
            "video_size_bytes": (
                self.video_path.stat().st_size
                if self.video_path.is_file()
                else None
            ),
            "start_utc": self.start_utc,
            "end_utc": _utc_now(),
            "start_carla_frame": self.start_frame,
            "end_carla_frame": self.end_frame,
            "real_duration_s": real_duration,
            "frames_received": self.frames_received,
            "frames_written": self.frames_written,
            "frames_dropped": self.frames_dropped,
            "frame_errors": self.frame_errors,
            "write_errors": self.write_errors,
            "queue_max": QUEUE_MAX,
            "camera": {
                "role_name": "vln_demo_cam",
                "offset": list(self.camera_offset),
                "pitch": self.camera_pitch,
                "yaw": self.camera_yaw,
                "fov": self.fov,
                "independent_of_taichu_camera": True,
            },
            "overlay": {
                "target_bay": self.target_bay,
                "obstacle_bay": self.obstacle_bay,
                "flags_text": self.flags_text,
            },
            "encoder": self.encoder_meta,
            "error": self.error,
        }
        _write_json(self.output_dir / "recording_metadata.json", metadata)
        _write_json(
            self.output_dir / "stage_timeline.json",
            {"stages": self.stage_timeline},
        )
        return metadata

    # -- camera -> queue -> encoder -------------------------------------
    def _on_image(self, image) -> None:
        try:
            raw = bytes(image.raw_data)
            if len(raw) != WIDTH * HEIGHT * 4:
                self.frame_errors += 1
                return
            self.frames_received += 1
            self.last_frame_id = int(image.frame)
            try:
                self.queue.put_nowait(raw)
            except queue.Full:
                self.frames_dropped += 1
        except Exception:
            self.frame_errors += 1

    def _writer_loop(self) -> None:
        while True:
            item = self.queue.get()
            if item is _SENTINEL:
                break
            if self.encoder is None or self.encoder.stdin is None:
                self.write_errors += 1
                continue
            try:
                self.encoder.stdin.write(item)
                self.encoder.stdin.flush()
                self.frames_written += 1
            except Exception:
                self.write_errors += 1
                self.encoder = None
        try:
            if self.encoder is not None and self.encoder.stdin is not None:
                self.encoder.stdin.close()
        except Exception:
            pass

    def _write_control(self, stage: str, status: str) -> None:
        temp = self.control_path.with_suffix(".tmp")
        _write_json(
            temp,
            {
                "stage": stage,
                "display": stage.replace("_", " "),
                "status": status,
                "utc": _utc_now(),
            },
        )
        os.replace(temp, self.control_path)
