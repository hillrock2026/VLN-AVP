"""CAP-15-AUTO-SKILL-DEMO-01A: new-scene observation identity and provenance.

This module owns no CARLA import, no sensor, no planner and no model call. It
only defines the auditable contract the bootstrap script uses to bind one real
observation (camera frames + one ``SceneSnapshot``) to one scene identity and to
the raw Taichu responses produced from it:

* ``scene_id`` is ``<live map name>:<snapshot id>`` -- the same convention the
  accepted CAP-15-DEMO-01-03 live driver uses;
* ``observation_revision`` is a content-derived, non-negative integer, not a
  Kernel context revision (this task creates no Kernel session);
* every image and every model call is bound by SHA-256 to that identity;
* model output is archived verbatim and never repaired, parsed or corrected.

The bootstrap deliberately has no notion of a parking target: no bay id, slot
polygon or target pose is accepted here, so the observation cannot depend on a
predefined W7 configuration.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

__all__ = [
    "IDENTITY_SCHEMA",
    "MODEL_CALL_SCHEMA",
    "NOVELTY_SCHEMA",
    "SCENE_BOOTSTRAP_SCHEMA_VERSION",
    "STATIONARY_SPEED_EPS_MPS",
    "MAX_FRAME_DELTA",
    "SceneBootstrapError",
    "ObservationView",
    "ObservationIdentity",
    "utc_now",
    "file_sha256",
    "content_revision",
    "build_observation_view",
    "build_scene_identity",
    "validate_scene_identity",
    "build_model_call_record",
    "validate_model_calls",
    "load_w7_reference",
    "assert_no_predefined_target",
    "assess_scene_novelty",
    "build_artifact_manifest",
    "render_scene_report",
]

SCENE_BOOTSTRAP_SCHEMA_VERSION = "1"
IDENTITY_SCHEMA = "vln.scene_bootstrap.identity.v1"
MODEL_CALL_SCHEMA = "vln.scene_bootstrap.model_call.v1"
NOVELTY_SCHEMA = "vln.scene_bootstrap.novelty.v1"

#: A real ego is only "stationary" under this speed after the settle ticks.
STATIONARY_SPEED_EPS_MPS = 0.05
#: Camera frames may precede the snapshot by this many simulator frames.
MAX_FRAME_DELTA = 30
#: Keys that would make an observation depend on a predefined parking target.
TARGET_KEYS = (
    "target_bay",
    "target_bay_id",
    "target_slot",
    "target_slot_node",
    "target_slot_node_id",
    "parking_slot",
    "slot_xy",
    "target_xy",
    "target_pose",
    "parking_slot_xy",
)


class SceneBootstrapError(ValueError):
    """A scene-bootstrap record is internally inconsistent."""


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise SceneBootstrapError(f"{name} must be a non-blank string")
    return value


def _non_negative_int(value: object, name: str) -> int:
    if type(value) is not int or value < 0:
        raise SceneBootstrapError(f"{name} must be a non-negative int")
    return value


def file_sha256(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def content_revision(*parts: object) -> int:
    """Return a deterministic, non-negative revision for content parts.

    The value identifies *this* observation content (map, snapshot, frames),
    not a Kernel context revision. Two identical observations produce the same
    integer; changing any part changes it.
    """

    digest = hashlib.sha256()
    for part in parts:
        digest.update(str(part).encode("utf-8"))
        digest.update(b"\x1f")
    return int(digest.hexdigest()[:8], 16)


@dataclass(frozen=True)
class ObservationView:
    """One real camera frame attached to the live ego."""

    view_id: str
    file: str
    sha256: str
    rgb_sha256: str
    width: int
    height: int
    frame_id: int
    sim_frame: int
    timestamp_s: float
    relative_transform: Mapping[str, Any] = field(default_factory=dict)
    absolute_transform: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        _nonblank(self.view_id, "view_id")
        _nonblank(self.file, "file")
        if len(self.sha256) != 64 or len(self.rgb_sha256) != 64:
            raise SceneBootstrapError("sha256 fields must be 64 hex characters")
        if type(self.width) is not int or self.width <= 0:
            raise SceneBootstrapError("width must be a positive int")
        if type(self.height) is not int or self.height <= 0:
            raise SceneBootstrapError("height must be a positive int")
        if type(self.frame_id) is not int or type(self.sim_frame) is not int:
            raise SceneBootstrapError("frame ids must be ints")
        if self.sim_frame < self.frame_id:
            raise SceneBootstrapError("image frame is newer than the world frame")

    def to_metadata(self) -> dict:
        return {
            "view_id": self.view_id,
            "file": self.file,
            "sha256": self.sha256,
            "rgb_sha256": self.rgb_sha256,
            "width": self.width,
            "height": self.height,
            "frame_id": self.frame_id,
            "sim_frame": self.sim_frame,
            "timestamp_s": round(float(self.timestamp_s), 6),
            "relative_transform": dict(self.relative_transform),
            "absolute_transform": dict(self.absolute_transform),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ObservationView":
        return cls(
            view_id=str(value["view_id"]),
            file=str(value["file"]),
            sha256=str(value["sha256"]),
            rgb_sha256=str(value["rgb_sha256"]),
            width=int(value["width"]),
            height=int(value["height"]),
            frame_id=int(value["frame_id"]),
            sim_frame=int(value["sim_frame"]),
            timestamp_s=float(value["timestamp_s"]),
            relative_transform=dict(value.get("relative_transform") or {}),
            absolute_transform=dict(value.get("absolute_transform") or {}),
        )


@dataclass(frozen=True)
class ObservationIdentity:
    """One observation bundle: live map + snapshot + camera frames."""

    scene_id: str
    map_name: str
    snapshot_id: str
    snapshot_frame: Optional[int]
    observation_revision: int
    captured_at_utc: str
    ego_actor_id: int
    ego_role_name: str
    views: tuple[ObservationView, ...]

    def __post_init__(self) -> None:
        _nonblank(self.scene_id, "scene_id")
        _nonblank(self.map_name, "map_name")
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _non_negative_int(self.observation_revision, "observation_revision")
        if type(self.ego_actor_id) is not int:
            raise SceneBootstrapError("ego_actor_id must be an int")
        if not self.views:
            raise SceneBootstrapError("an observation needs at least one view")
        view_ids = [view.view_id for view in self.views]
        if len(set(view_ids)) != len(view_ids):
            raise SceneBootstrapError("view ids must be unique")
        if self.scene_id != f"{self.map_name}:{self.snapshot_id}":
            raise SceneBootstrapError(
                "scene_id must be '<map_name>:<snapshot_id>'"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": IDENTITY_SCHEMA,
            "schema_version": SCENE_BOOTSTRAP_SCHEMA_VERSION,
            "scene_id": self.scene_id,
            "map_name": self.map_name,
            "snapshot_id": self.snapshot_id,
            "snapshot_frame": self.snapshot_frame,
            "observation_revision": self.observation_revision,
            "observation_revision_kind": "content_derived_capture_generation",
            "captured_at_utc": self.captured_at_utc,
            "ego_actor_id": self.ego_actor_id,
            "ego_role_name": self.ego_role_name,
            "views": [view.to_metadata() for view in self.views],
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ObservationIdentity":
        return cls(
            scene_id=str(value["scene_id"]),
            map_name=str(value["map_name"]),
            snapshot_id=str(value["snapshot_id"]),
            snapshot_frame=(
                None
                if value.get("snapshot_frame") is None
                else int(value["snapshot_frame"])
            ),
            observation_revision=int(value["observation_revision"]),
            captured_at_utc=str(value["captured_at_utc"]),
            ego_actor_id=int(value["ego_actor_id"]),
            ego_role_name=str(value.get("ego_role_name", "")),
            views=tuple(
                ObservationView.from_metadata(item)
                for item in value.get("views", ())
            ),
        )


def build_observation_view(
    *,
    view_id: str,
    file: str,
    path: str | Path,
    rgb_sha256: str,
    width: int,
    height: int,
    frame_id: int,
    sim_frame: int,
    timestamp_s: float,
    relative_transform: Mapping[str, Any],
    absolute_transform: Mapping[str, Any],
) -> ObservationView:
    return ObservationView(
        view_id=view_id,
        file=file,
        sha256=file_sha256(path),
        rgb_sha256=rgb_sha256,
        width=width,
        height=height,
        frame_id=frame_id,
        sim_frame=sim_frame,
        timestamp_s=timestamp_s,
        relative_transform=relative_transform,
        absolute_transform=absolute_transform,
    )


def build_scene_identity(
    *,
    map_name: str,
    snapshot_metadata: Mapping[str, Any],
    ego_actor_id: int,
    ego_role_name: str,
    views: Sequence[ObservationView],
    captured_at_utc: Optional[str] = None,
) -> ObservationIdentity:
    snapshot_id = _nonblank(snapshot_metadata.get("snapshot_id"), "snapshot_id")
    ego_state = snapshot_metadata.get("ego_state") or {}
    snapshot_ego_id = ego_state.get("actor_id")
    if snapshot_ego_id is not None and int(snapshot_ego_id) != int(ego_actor_id):
        raise SceneBootstrapError(
            "snapshot ego actor id does not match the live ego"
        )
    snapshot_frame = ego_state.get("frame")
    revision = content_revision(
        SCENE_BOOTSTRAP_SCHEMA_VERSION,
        map_name,
        snapshot_id,
        snapshot_frame,
        sorted((view.view_id, view.sha256) for view in views),
    )
    return ObservationIdentity(
        scene_id=f"{map_name}:{snapshot_id}",
        map_name=map_name,
        snapshot_id=snapshot_id,
        snapshot_frame=(
            None if snapshot_frame is None else int(snapshot_frame)
        ),
        observation_revision=revision,
        captured_at_utc=captured_at_utc or utc_now(),
        ego_actor_id=int(ego_actor_id),
        ego_role_name=ego_role_name,
        views=tuple(views),
    )


def validate_scene_identity(
    identity: ObservationIdentity,
    snapshot_metadata: Mapping[str, Any],
    artifact_dir: str | Path,
    *,
    stationary_eps_mps: float = STATIONARY_SPEED_EPS_MPS,
    max_frame_delta: int = MAX_FRAME_DELTA,
) -> tuple[str, ...]:
    """Return every mismatch found; an empty tuple means the bundle is sound."""

    problems: list[str] = []
    root = Path(artifact_dir)

    if identity.scene_id != f"{identity.map_name}:{identity.snapshot_id}":
        problems.append("scene_id is not '<map_name>:<snapshot_id>'")
    if snapshot_metadata.get("snapshot_id") != identity.snapshot_id:
        problems.append("snapshot_id differs from the archived snapshot")

    world_identity = snapshot_metadata.get("world_identity") or {}
    archived_map = world_identity.get("map_name")
    if archived_map is not None and str(archived_map) != identity.map_name:
        problems.append(
            f"map mismatch: identity={identity.map_name!r} snapshot={archived_map!r}"
        )

    ego_state = snapshot_metadata.get("ego_state") or {}
    if not ego_state.get("available"):
        problems.append("snapshot ego is unavailable")
    if ego_state.get("actor_id") is not None and int(ego_state["actor_id"]) != int(
        identity.ego_actor_id
    ):
        problems.append("snapshot ego actor id differs from the identity")
    speed = ego_state.get("speed_mps")
    if speed is None:
        problems.append("ego speed is unavailable; stationarity is unproven")
    elif float(speed) > stationary_eps_mps:
        problems.append(
            f"ego is not stationary: speed={float(speed):.3f} m/s"
        )
    if identity.snapshot_frame is not None and ego_state.get("frame") is not None:
        if int(ego_state["frame"]) != int(identity.snapshot_frame):
            problems.append("identity snapshot_frame differs from the snapshot")

    for view in identity.views:
        path = root / view.file
        if not path.is_file():
            problems.append(f"image missing: {view.file}")
            continue
        actual = file_sha256(path)
        if actual != view.sha256:
            problems.append(
                f"image sha256 mismatch for {view.file}: {actual} != {view.sha256}"
            )
        if identity.snapshot_frame is not None:
            delta = int(identity.snapshot_frame) - int(view.sim_frame)
            if delta < 0 or delta > max_frame_delta:
                problems.append(
                    f"view {view.view_id} is {delta} frames from the snapshot "
                    f"(allowed 0..{max_frame_delta})"
                )

    recomputed = content_revision(
        SCENE_BOOTSTRAP_SCHEMA_VERSION,
        identity.map_name,
        identity.snapshot_id,
        identity.snapshot_frame,
        sorted((view.view_id, view.sha256) for view in identity.views),
    )
    if recomputed != identity.observation_revision:
        problems.append(
            f"observation_revision mismatch: {identity.observation_revision} "
            f"!= recomputed {recomputed}"
        )
    return tuple(problems)


def build_model_call_record(
    *,
    task_id: str,
    prompt_id: str,
    instruction: str,
    view: ObservationView,
    identity: ObservationIdentity,
    raw_response: str,
    response_metadata: Mapping[str, Any],
    request_config: Mapping[str, Any],
    started_utc: str,
    finished_utc: str,
    duration_s: float,
) -> dict:
    """Assemble the archive record for one real Taichu response.

    ``raw_response`` is stored unchanged. Nothing here repairs, trims or
    reinterprets it.
    """

    _nonblank(task_id, "task_id")
    _nonblank(prompt_id, "prompt_id")
    _nonblank(instruction, "instruction")
    if not isinstance(raw_response, str):
        raise SceneBootstrapError("raw_response must be a str")
    image = response_metadata.get("image") or {}
    return {
        "schema": MODEL_CALL_SCHEMA,
        "schema_version": SCENE_BOOTSTRAP_SCHEMA_VERSION,
        "task_id": task_id,
        "prompt_id": prompt_id,
        "instruction": instruction,
        "instruction_sha256": hashlib.sha256(
            instruction.encode("utf-8")
        ).hexdigest(),
        "scene_id": identity.scene_id,
        "observation_revision": identity.observation_revision,
        "image": {
            "view_id": view.view_id,
            "file": view.file,
            "sha256": view.sha256,
            "width": view.width,
            "height": view.height,
            "frame_id": view.frame_id,
            "sim_frame": view.sim_frame,
            "wire_sha256": image.get("sha256"),
            "wire_media_type": image.get("media_type"),
            "wire_size_bytes": image.get("size_bytes"),
        },
        "request": dict(request_config),
        "started_utc": started_utc,
        "finished_utc": finished_utc,
        "duration_s": round(float(duration_s), 3),
        "response": {
            "raw_text": raw_response,
            "raw_text_sha256": hashlib.sha256(
                raw_response.encode("utf-8")
            ).hexdigest(),
            "character_count": len(raw_response),
            "finish_reason": response_metadata.get("finish_reason"),
            "usage": response_metadata.get("usage"),
            "server_response_id": response_metadata.get("server_response_id"),
            "response_model": response_metadata.get("response_model"),
            "reasoning_content": response_metadata.get("reasoning_content"),
            "response_body_sha256": response_metadata.get("response_body_sha256"),
            "request_body_sha256": response_metadata.get("request_body_sha256"),
        },
        "provenance_note": (
            "raw model output is archived verbatim; uncertain or incorrect "
            "predictions are preserved and are not corrected"
        ),
    }


def validate_model_calls(
    calls: Iterable[Mapping[str, Any]],
    identity: ObservationIdentity,
    views: Mapping[str, ObservationView],
    artifact_dir: str | Path,
) -> tuple[str, ...]:
    """Check every model call is bound to this identity and to real image bytes."""

    problems: list[str] = []
    root = Path(artifact_dir)
    seen_tasks: set[str] = set()
    call_list = list(calls)
    if not call_list:
        problems.append("no model calls were archived")

    for call in call_list:
        task_id = str(call.get("task_id", ""))
        if not task_id:
            problems.append("model call without a task_id")
            continue
        if task_id in seen_tasks:
            problems.append(f"duplicate model task_id: {task_id}")
        seen_tasks.add(task_id)

        if call.get("scene_id") != identity.scene_id:
            problems.append(f"{task_id}: scene_id does not match the identity")
        if call.get("observation_revision") != identity.observation_revision:
            problems.append(
                f"{task_id}: observation_revision does not match the identity"
            )

        if not str(call.get("instruction", "")).strip():
            problems.append(f"{task_id}: instruction is blank")

        image = call.get("image") or {}
        view_id = str(image.get("view_id", ""))
        view = views.get(view_id)
        if view is None:
            problems.append(f"{task_id}: unknown image view {view_id!r}")
        else:
            if image.get("sha256") != view.sha256:
                problems.append(f"{task_id}: image sha256 differs from the view")
            wire_sha = image.get("wire_sha256")
            if wire_sha is not None and wire_sha != view.sha256:
                problems.append(
                    f"{task_id}: server-received image sha256 differs from the view"
                )
            path = root / view.file
            if not path.is_file():
                problems.append(f"{task_id}: source image file is missing")
            elif file_sha256(path) != view.sha256:
                problems.append(f"{task_id}: source image file changed on disk")

        response = call.get("response") or {}
        raw_text = response.get("raw_text")
        if not isinstance(raw_text, str):
            problems.append(f"{task_id}: raw response is not archived as text")
        else:
            expected = hashlib.sha256(raw_text.encode("utf-8")).hexdigest()
            if response.get("raw_text_sha256") != expected:
                problems.append(f"{task_id}: raw response sha256 mismatch")
            if not raw_text.strip():
                problems.append(f"{task_id}: model returned an empty response")
    return tuple(problems)


def load_w7_reference(path: str | Path) -> Optional[dict]:
    """Read the existing W7 scenario spawn as a *novelty baseline only*.

    Only the spawn and start node are returned; the configured W7 target is
    intentionally dropped so a new scene cannot inherit it.
    """

    source = Path(path)
    if not source.is_file():
        return None
    payload = json.loads(source.read_text(encoding="utf-8"))
    spawn = payload.get("spawn")
    if not isinstance(spawn, Mapping):
        return None
    return {
        "config_path": str(source),
        "start_node": payload.get("start_node"),
        "spawn": {
            "x": float(spawn["x"]),
            "y": float(spawn["y"]),
            "z": float(spawn["z"]),
            "yaw_deg": float(spawn.get("yaw_deg", 0.0)),
        },
        "note": "spawn baseline only; the configured W7 target is not carried",
    }


def assert_no_predefined_target(mapping: Mapping[str, Any]) -> tuple[str, ...]:
    """Return any parking-target keys present in ``mapping`` (should be none)."""

    return tuple(key for key in TARGET_KEYS if key in mapping)


def assess_scene_novelty(
    identity: ObservationIdentity,
    snapshot_metadata: Mapping[str, Any],
    *,
    w7_reference: Optional[Mapping[str, Any]] = None,
    w7_map_name: Optional[str] = None,
    scene_config: Optional[Mapping[str, Any]] = None,
    min_ego_separation_m: float = 10.0,
) -> dict:
    """Describe how this scene differs from the known W7 configuration.

    The function uses only the observation and an optional W7 spawn baseline.
    It never decides a parking target.
    """

    ego_state = snapshot_metadata.get("ego_state") or {}
    location = ego_state.get("world_location_m") or [None, None, None]
    ego_x, ego_y = location[0], location[1]

    target_keys = assert_no_predefined_target(scene_config or {})
    same_map = (
        None if w7_map_name is None else identity.map_name == w7_map_name
    )

    baseline = None
    separation = None
    if w7_reference is not None and ego_x is not None and ego_y is not None:
        spawn = w7_reference["spawn"]
        dx = float(ego_x) - spawn["x"]
        dy = float(ego_y) - spawn["y"]
        separation = round((dx * dx + dy * dy) ** 0.5, 3)
        baseline = {
            "source": w7_reference.get("config_path"),
            "start_node": w7_reference.get("start_node"),
            "spawn_xy_m": [spawn["x"], spawn["y"]],
            "ego_to_w7_spawn_distance_m": separation,
            "note": "distance is a novelty fact, not a target reference",
        }

    if same_map is False:
        verdict = "DIFFERENT_MAP"
    elif separation is not None and separation >= min_ego_separation_m:
        verdict = "DIFFERENT_PARKING_AREA_SAME_MAP"
    elif separation is not None:
        verdict = "SAME_AREA_AS_W7"
    else:
        verdict = "NOVELTY_UNDETERMINED"

    dynamic = snapshot_metadata.get("dynamic_obstacles") or []
    static = snapshot_metadata.get("static_obstacles") or []
    occupancy = (snapshot_metadata.get("occupancy_evidence") or {}).get("status")
    status = snapshot_metadata.get("collection_status") or {}

    return {
        "schema": NOVELTY_SCHEMA,
        "schema_version": SCENE_BOOTSTRAP_SCHEMA_VERSION,
        "scene_id": identity.scene_id,
        "map_name": identity.map_name,
        "snapshot_id": identity.snapshot_id,
        "observation_revision": identity.observation_revision,
        "verdict": verdict,
        "same_map_asset_as_w7": same_map,
        "w7_baseline": baseline,
        "min_ego_separation_m": min_ego_separation_m,
        "predefined_target_keys_present": list(target_keys),
        "depends_on_predefined_w7_target": bool(target_keys),
        "reuses_w7_target_profile": False,
        "observation_facts": {
            "ego_xy_m": [ego_x, ego_y],
            "dynamic_obstacle_count": len(dynamic),
            "static_obstacle_count": len(static),
            "occupancy_evidence_status": occupancy,
            "collection_overall_status": status.get("overall"),
            "road_topology_available": (
                snapshot_metadata.get("road_topology") or {}
            ).get("map_available"),
        },
        "novelty_rule": (
            "DIFFERENT_MAP when the live map name differs from the W7 map; "
            "otherwise DIFFERENT_PARKING_AREA_SAME_MAP when the ego start is at "
            "least min_ego_separation_m from the existing W7 spawn baseline"
        ),
    }


def build_artifact_manifest(root: str | Path) -> dict:
    """SHA-256 and size for every regular file under ``root`` (excludes itself)."""

    base = Path(root)
    entries: dict[str, dict] = {}
    for path in sorted(base.rglob("*")):
        if not path.is_file():
            continue
        rel = path.relative_to(base).as_posix()
        if rel in ("manifest.json", "manifest.md"):
            continue
        entries[rel] = {
            "sha256": file_sha256(path),
            "size_bytes": path.stat().st_size,
        }
    return {
        "schema": "vln.scene_bootstrap.artifact_manifest.v1",
        "root": str(base),
        "file_count": len(entries),
        "files": entries,
    }


def render_scene_report(
    *,
    identity_metadata: Mapping[str, Any],
    snapshot_metadata: Mapping[str, Any],
    novelty: Mapping[str, Any],
    model_calls: Sequence[Mapping[str, Any]],
    provenance: Mapping[str, Any],
    validation_problems: Sequence[str],
    observation_problems: Sequence[str],
) -> str:
    """Render the deterministic scene report (Taichu text stays in its own files)."""

    ego = snapshot_metadata.get("ego_state") or {}
    location = ego.get("world_location_m") or [None, None, None]
    rotation = ego.get("world_rotation_deg") or [None, None, None]
    status = snapshot_metadata.get("collection_status") or {}
    facts = novelty.get("observation_facts") or {}
    lines = [
        "# CAP-15-AUTO-SKILL-DEMO-01A — Unseen Scene Bootstrap",
        "",
        "## Result",
        "",
        f"- scene_id: `{identity_metadata.get('scene_id')}`",
        f"- map: `{identity_metadata.get('map_name')}`",
        f"- snapshot_id: `{identity_metadata.get('snapshot_id')}`",
        f"- observation_revision: `{identity_metadata.get('observation_revision')}`"
        " (content-derived capture generation; no Kernel session)",
        f"- captured_at_utc: `{identity_metadata.get('captured_at_utc')}`",
        f"- observation integrity: "
        f"`{'PASS' if not observation_problems else 'FAIL'}`",
        f"- provenance integrity: "
        f"`{'PASS' if not validation_problems else 'FAIL'}`",
        f"- Taichu calls archived: `{len(model_calls)}`",
        "",
        "## Live scene",
        "",
        f"- ego actor: `{ego.get('actor_id')}` role `{ego.get('role_name')}` "
        f"type `{ego.get('type_id')}`",
        f"- ego world location (m): `{location}`",
        f"- ego world rotation (deg, pitch/yaw/roll): `{rotation}`",
        f"- ego speed (m/s): `{ego.get('speed_mps')}`",
        f"- snapshot collection: `{status.get('overall')}`",
        f"- dynamic obstacles: `{facts.get('dynamic_obstacle_count')}`",
        f"- static/environment obstacles in region: `{facts.get('static_obstacle_count')}`",
        f"- occupancy evidence: `{facts.get('occupancy_evidence_status')}` "
        "(UNKNOWN is never treated as FREE)",
        "",
        "## Parking area geometry (observed)",
        "",
    ]
    geometry = snapshot_metadata.get("geometry_evidence") or {}
    lines += [
        f"- environment objects selected around the ego: "
        f"`{geometry.get('environment_objects_selected')}` "
        f"of `{geometry.get('environment_objects_total')}`",
        f"- observation region: `{geometry.get('region')}`",
        f"- level bounding boxes: `{geometry.get('level_bounding_box_count')}`",
        "- the bootstrap asserts no bay polygon, bay id or target pose; any "
        "parking-space description comes from the raw Taichu text below and "
        "may be wrong.",
        "",
        "## Observation limitations",
        "",
        f"- collection errors: `{status.get('errors')}`",
        f"- collection warnings: `{status.get('warnings')}`",
        "- static objects are conservative bounding boxes, not collision meshes;",
        "- occupancy is not decided in this stage: UNKNOWN is not FREE;",
        "- Taichu raw text below is preserved even where a prediction is "
        "uncertain or wrong; it is not silently corrected.",
        "",
        "## Camera observations",
        "",
    ]
    for view in identity_metadata.get("views", ()):
        lines.append(
            f"- `{view['view_id']}`: {view['width']}x{view['height']}, "
            f"image frame {view['frame_id']}, world frame {view['sim_frame']}, "
            f"sha256 `{view['sha256']}`, file `{view['file']}`"
        )
    lines += [
        "",
        "## Taichu raw inference archive",
        "",
        "Raw assistant text is stored verbatim in `taichu/<task>.json` and "
        "`taichu/<task>.txt`; no prediction was corrected before archiving.",
        "",
    ]
    for call in model_calls:
        lines.append(
            f"- `{call['task_id']}` on `{call['image']['view_id']}`: "
            f"{call['response']['character_count']} chars, "
            f"finish `{call['response'].get('finish_reason')}`, "
            f"raw `taichu/{call['task_id']}.txt`"
        )
    if not model_calls:
        lines.append("- (no Taichu call archived)")
    lines += [
        "",
        "## Novelty assessment",
        "",
        f"- verdict: `{novelty.get('verdict')}`",
        f"- same map asset as W7: `{novelty.get('same_map_asset_as_w7')}`",
        f"- W7 spawn baseline: `{novelty.get('w7_baseline')}`",
        f"- predefined target keys present: "
        f"`{novelty.get('predefined_target_keys_present')}`",
        f"- depends on predefined W7 target: "
        f"`{novelty.get('depends_on_predefined_w7_target')}`",
        "",
        "The bootstrap accepts no target bay, slot polygon or target pose. The "
        "scene is observed at a live map spawn point; the parking area identity "
        "comes from the observation, not from a W7 profile.",
        "",
        "## Boundaries honoured",
        "",
        "- no Agent-Kernel session and no vehicle motion command;",
        "- no target coordinate, bay id or fixed SkillGraph introduced;",
        "- no production safety gate modified or bypassed;",
        "- Agent-Kernel work tree untouched.",
        "",
        "## Provenance",
        "",
        f"- CARLA endpoint: `{provenance.get('carla_endpoint')}`",
        f"- server/client version: `{provenance.get('server_version')}` / "
        f"`{provenance.get('client_version')}`",
        f"- input spawn point index: `{provenance.get('spawn_point_index')}`",
        f"- input spawn transform: `{provenance.get('spawn_transform')}`",
        f"- Taichu endpoint: `{provenance.get('model_endpoint')}`",
        f"- Taichu model: `{provenance.get('model_name')}`",
        f"- cleanup: leftover `vln_` actors "
        f"`{provenance.get('cleanup', {}).get('leftover_vln_actors')}`, "
        f"settings restored `{provenance.get('cleanup', {}).get('settings_restored')}`",
        "",
    ]
    if observation_problems or validation_problems:
        lines += ["## Integrity problems", ""]
        for problem in (*observation_problems, *validation_problems):
            lines.append(f"- {problem}")
        lines.append("")
    return "\n".join(lines) + "\n"