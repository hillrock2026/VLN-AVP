"""CAP-18.03-01: coverage-aware stationary viewpoint planning.

The planner uses the real camera model exposed by the CARLA sensor blueprint:
horizontal FOV, image width/height and the measured extrinsics.  A projected
FOV cell is only *predicted* coverage.  Actual coverage additionally requires a
captured RGB/depth frame and a real line-of-sight physical query; a projection
or a raycast miss never becomes occupancy evidence by itself.

Nothing here moves the Ego or creates a Kernel session/permit.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional, Sequence

__all__ = [
    "DEPTH_BUFFER_INVALID",
    "DEPTH_NOT_AVAILABLE",
    "DEPTH_OUT_OF_IMAGE",
    "DEPTH_RANGE_M",
    "DEPTH_SATURATED_FAR",
    "DEPTH_VALID",
    "DEPTH_ZERO",
    "VIEWPOINT_SCHEMA",
    "CameraModel",
    "CameraMount",
    "CameraViewpoint",
    "DepthSample",
    "TargetPoint",
    "ViewCoverage",
    "compose_camera_transform",
    "camera_model_from_blueprint",
    "decode_depth_meters",
    "decode_depth_normalized",
    "decode_depth_sample",
    "evaluate_actual_view",
    "greedy_select_viewpoints",
    "predict_view_coverage",
    "project_world_point",
]

VIEWPOINT_SCHEMA = "vln.carla.viewpoint_planning.v1"

#: CARLA ``Docs/ref_sensors.md`` and the official smoke test define:
#: ``normalized = (R + G*256 + B*65536) / (256**3 - 1)`` and
#: ``depth_m = 1000 * normalized``.  The far clip is 1000 m.
DEPTH_RANGE_M = 1000.0

DEPTH_VALID = "VALID"
DEPTH_ZERO = "ZERO"
DEPTH_SATURATED_FAR = "SATURATED_FAR"
DEPTH_OUT_OF_IMAGE = "OUT_OF_IMAGE"
DEPTH_BUFFER_INVALID = "BUFFER_INVALID"
DEPTH_NOT_AVAILABLE = "NOT_AVAILABLE"

_DEPTH_CODE_DENOMINATOR = float(256 ** 3 - 1)


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap_deg(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def _jsonable(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    to_metadata = getattr(value, "to_metadata", None)
    if callable(to_metadata):
        return _jsonable(to_metadata())
    return str(value)


@dataclass(frozen=True)
class CameraModel:
    """A real camera blueprint, not an assumed parameter set."""

    width: int
    height: int
    hfov_deg: float
    sensor_type: str = "sensor.camera.rgb"
    depth_available: bool = True
    depth_range_m: float = DEPTH_RANGE_M
    blueprint_attributes: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.width) is not int or self.width <= 0:
            raise ValueError("width must be a positive int")
        if type(self.height) is not int or self.height <= 0:
            raise ValueError("height must be a positive int")
        hfov = _finite(self.hfov_deg, "hfov_deg")
        if not 0.0 < hfov < 180.0:
            raise ValueError("hfov_deg must be within (0, 180)")
        depth_range = _finite(self.depth_range_m, "depth_range_m")
        if depth_range <= 0.0:
            raise ValueError("depth_range_m must be positive")

    @property
    def fx(self) -> float:
        return (0.5 * self.width) / math.tan(math.radians(self.hfov_deg) * 0.5)

    @property
    def fy(self) -> float:
        return self.fx

    @property
    def cx(self) -> float:
        return 0.5 * self.width

    @property
    def cy(self) -> float:
        return 0.5 * self.height

    @property
    def vfov_deg(self) -> float:
        return math.degrees(2.0 * math.atan2(0.5 * self.height, self.fy))

    def to_metadata(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "hfov_deg": round(self.hfov_deg, 6),
            "vfov_deg": round(self.vfov_deg, 6),
            "fx_px": round(self.fx, 6),
            "fy_px": round(self.fy, 6),
            "cx_px": round(self.cx, 6),
            "cy_px": round(self.cy, 6),
            "sensor_type": self.sensor_type,
            "depth_available": bool(self.depth_available),
            "depth_range_m": round(self.depth_range_m, 6),
            "depth_encoding_source": (
                "CARLA Docs/ref_sensors.md + PythonAPI smoke test: "
                "depth_m = 1000 * (R + G*256 + B*65536)/(256**3-1)"
            ),
            "blueprint_attributes": _jsonable(self.blueprint_attributes),
            "intrinsics_source": "CARLA blueprint image_size_x/y + horizontal fov",
        }


def camera_model_from_blueprint(
    blueprint: Any,
    *,
    sensor_type: str = "sensor.camera.rgb",
    depth_available: bool = True,
) -> CameraModel:
    """Read the actual blueprint attributes; do not guess them."""

    keys = (
        "image_size_x",
        "image_size_y",
        "fov",
        "sensor_tick",
    )
    attributes: dict[str, str] = {}
    for key in keys:
        try:
            if not blueprint.has_attribute(key):
                continue
            attribute = blueprint.get_attribute(key)
            if key in ("image_size_x", "image_size_y"):
                attributes[key] = str(attribute.as_int())
            elif key == "fov":
                attributes[key] = str(attribute.as_float())
            else:
                attributes[key] = str(attribute)
        except Exception:
            continue
    width = int(attributes.get("image_size_x", "0") or 0)
    height = int(attributes.get("image_size_y", "0") or 0)
    hfov = float(attributes.get("fov", "0") or 0.0)
    return CameraModel(
        width=width,
        height=height,
        hfov_deg=hfov,
        sensor_type=sensor_type,
        depth_available=depth_available,
        blueprint_attributes=attributes,
    )


@dataclass(frozen=True)
class CameraMount:
    """Camera extrinsics relative to the Ego (metres/degrees)."""

    mount_id: str
    x: float
    y: float
    z: float
    pitch_deg: float
    yaw_deg: float
    roll_deg: float = 0.0
    description: str = ""

    def to_metadata(self) -> dict:
        return {
            "mount_id": self.mount_id,
            "relative_to_ego": {
                "x_m": round(self.x, 6),
                "y_m": round(self.y, 6),
                "z_m": round(self.z, 6),
                "pitch_deg": round(self.pitch_deg, 6),
                "yaw_deg": round(self.yaw_deg, 6),
                "roll_deg": round(self.roll_deg, 6),
            },
            "description": self.description,
        }


@dataclass(frozen=True)
class CameraViewpoint:
    viewpoint_id: str
    ego_id: int
    scene_id: str
    mount: CameraMount
    orientation_deg: tuple[float, float, float]
    camera_model: CameraModel
    target_cell_ids: tuple[str, ...] = ()
    predicted_covered_cell_ids: tuple[str, ...] = ()
    predicted_occluded_cell_ids: tuple[str, ...] = ()
    observation_direction: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "viewpoint_id": self.viewpoint_id,
            "ego_id": self.ego_id,
            "scene_id": self.scene_id,
            "mount": self.mount.to_metadata(),
            "orientation_deg": [round(value, 6) for value in self.orientation_deg],
            "camera_model": self.camera_model.to_metadata(),
            "observation_direction": _jsonable(self.observation_direction),
            "target_cell_ids": list(self.target_cell_ids),
            "predicted_covered_cell_ids": list(self.predicted_covered_cell_ids),
            "predicted_occluded_cell_ids": list(
                self.predicted_occluded_cell_ids
            ),
        }


@dataclass(frozen=True)
class DepthSample:
    """One decoded CARLA depth pixel with an explicit validity status."""

    u: int
    v: int
    status: str
    code_24bit: Optional[int] = None
    normalized: Optional[float] = None
    depth_m: Optional[float] = None
    reason: str = ""

    @property
    def valid(self) -> bool:
        return self.status == DEPTH_VALID

    def to_metadata(self) -> dict:
        return {
            "u": self.u,
            "v": self.v,
            "status": self.status,
            "code_24bit": self.code_24bit,
            "normalized": (
                None if self.normalized is None else round(self.normalized, 9)
            ),
            "depth_m": (
                None if self.depth_m is None else round(self.depth_m, 6)
            ),
            "reason": self.reason,
        }


@dataclass(frozen=True)
class TargetPoint:
    cell_id: str
    x: float
    y: float
    z: float
    source: str = "occupancy_cell"

    def to_metadata(self) -> dict:
        return {
            "cell_id": self.cell_id,
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "z_m": round(self.z, 6),
            "source": self.source,
        }


@dataclass(frozen=True)
class ViewCoverage:
    viewpoint_id: str
    scene_id: str
    frame: Optional[int]
    timestamp_utc: Optional[str]
    sensor_type: str
    observed_cell_ids: tuple[str, ...]
    occluded_cell_ids: tuple[str, ...]
    out_of_fov_cell_ids: tuple[str, ...]
    depth_invalid_cell_ids: tuple[str, ...]
    predicted_cell_ids: tuple[str, ...]
    records: tuple[Mapping[str, Any], ...]
    unknown_cell_ids: tuple[str, ...] = ()
    basis: Mapping[str, Any] = field(default_factory=dict)

    @property
    def actual_observed_count(self) -> int:
        return len(self.observed_cell_ids)

    def to_metadata(self) -> dict:
        return {
            "viewpoint_id": self.viewpoint_id,
            "scene_id": self.scene_id,
            "frame": self.frame,
            "timestamp_utc": self.timestamp_utc,
            "sensor_type": self.sensor_type,
            "observed_cell_ids": list(self.observed_cell_ids),
            "occluded_cell_ids": list(self.occluded_cell_ids),
            "out_of_fov_cell_ids": list(self.out_of_fov_cell_ids),
            "depth_invalid_cell_ids": list(self.depth_invalid_cell_ids),
            "predicted_cell_ids": list(self.predicted_cell_ids),
            "unknown_cell_ids": list(self.unknown_cell_ids),
            "actual_observed_count": self.actual_observed_count,
            "records": [_jsonable(item) for item in self.records],
            "basis": _jsonable(self.basis),
        }


def compose_camera_transform(
    ego_pose: Mapping[str, float], mount: CameraMount
) -> dict[str, float]:
    """World camera transform from Ego pose + measured mount extrinsics."""

    yaw = math.radians(float(ego_pose.get("yaw_deg", 0.0)))
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    # Mount offsets are in the Ego body frame (x forward, y right).
    world_x = float(ego_pose["x"]) + mount.x * cos_y - mount.y * sin_y
    world_y = float(ego_pose["y"]) + mount.x * sin_y + mount.y * cos_y
    return {
        "x": world_x,
        "y": world_y,
        "z": float(ego_pose["z"]) + mount.z,
        "yaw_deg": _wrap_deg(float(ego_pose.get("yaw_deg", 0.0)) + mount.yaw_deg),
        "pitch_deg": float(ego_pose.get("pitch_deg", 0.0)) + mount.pitch_deg,
        "roll_deg": float(ego_pose.get("roll_deg", 0.0)) + mount.roll_deg,
    }


def _camera_axes(
    transform: Mapping[str, float],
) -> tuple[tuple[float, float, float], ...]:
    yaw = math.radians(float(transform.get("yaw_deg", 0.0)))
    pitch = math.radians(float(transform.get("pitch_deg", 0.0)))
    roll = math.radians(float(transform.get("roll_deg", 0.0)))
    forward = (math.cos(yaw), math.sin(yaw), 0.0)
    right = (-math.sin(yaw), math.cos(yaw), 0.0)
    up = (0.0, 0.0, 1.0)
    # Pitch: rotate forward/up around right.
    forward_p = (
        forward[0] * math.cos(pitch) + up[0] * math.sin(pitch),
        forward[1] * math.cos(pitch) + up[1] * math.sin(pitch),
        forward[2] * math.cos(pitch) + up[2] * math.sin(pitch),
    )
    up_p = (
        -forward[0] * math.sin(pitch) + up[0] * math.cos(pitch),
        -forward[1] * math.sin(pitch) + up[1] * math.cos(pitch),
        -forward[2] * math.sin(pitch) + up[2] * math.cos(pitch),
    )
    # Roll: rotate right/up around forward.
    right_r = (
        right[0] * math.cos(roll) + up_p[0] * math.sin(roll),
        right[1] * math.cos(roll) + up_p[1] * math.sin(roll),
        right[2] * math.cos(roll) + up_p[2] * math.sin(roll),
    )
    up_r = (
        -right[0] * math.sin(roll) + up_p[0] * math.cos(roll),
        -right[1] * math.sin(roll) + up_p[1] * math.cos(roll),
        -right[2] * math.sin(roll) + up_p[2] * math.cos(roll),
    )
    return forward_p, right_r, up_r


def project_world_point(
    camera_model: CameraModel,
    camera_transform: Mapping[str, float],
    point: Sequence[float],
) -> Optional[dict]:
    """Pinhole projection using the real camera transform and FOV."""

    cx = float(camera_transform["x"])
    cy = float(camera_transform["y"])
    cz = float(camera_transform["z"])
    vx = float(point[0]) - cx
    vy = float(point[1]) - cy
    vz = float(point[2]) - cz
    forward, right, up = _camera_axes(camera_transform)
    x_cam = vx * forward[0] + vy * forward[1] + vz * forward[2]
    y_cam = vx * right[0] + vy * right[1] + vz * right[2]
    z_cam = vx * up[0] + vy * up[1] + vz * up[2]
    if x_cam <= 1e-6:
        return None
    u = camera_model.cx + camera_model.fx * (y_cam / x_cam)
    v = camera_model.cy - camera_model.fy * (z_cam / x_cam)
    inside = (
        0.0 <= u < camera_model.width and 0.0 <= v < camera_model.height
    )
    return {
        "u_px": u,
        "v_px": v,
        "x_cam_m": x_cam,
        "y_cam_m": y_cam,
        "z_cam_m": z_cam,
        "range_m": math.sqrt(x_cam * x_cam + y_cam * y_cam + z_cam * z_cam),
        "inside_image": inside,
        "horizontal_angle_deg": math.degrees(math.atan2(y_cam, x_cam)),
        "vertical_angle_deg": math.degrees(math.atan2(z_cam, x_cam)),
    }


def predict_view_coverage(
    camera_model: CameraModel,
    camera_transform: Mapping[str, float],
    targets: Sequence[TargetPoint],
    *,
    los_callback: Optional[
        Callable[[Mapping[str, Any], TargetPoint], Mapping[str, Any]]
    ] = None,
) -> tuple[tuple[str, ...], tuple[str, ...], tuple[Mapping[str, Any], ...]]:
    """Predicted FOV coverage; occlusion only if a real query is supplied."""

    covered: list[str] = []
    occluded: list[str] = []
    records: list[Mapping[str, Any]] = []
    for target in targets:
        projection = project_world_point(
            camera_model,
            camera_transform,
            (target.x, target.y, target.z),
        )
        record: dict[str, Any] = {
            "cell_id": target.cell_id,
            "projection": projection,
        }
        if projection is None or not projection["inside_image"]:
            records.append(record)
            continue
        if los_callback is not None:
            los = dict(los_callback(camera_transform, target) or {})
            record["line_of_sight"] = los
            if los.get("occluded"):
                occluded.append(target.cell_id)
                records.append(record)
                continue
        covered.append(target.cell_id)
        records.append(record)
    return tuple(covered), tuple(occluded), tuple(records)


def greedy_select_viewpoints(
    *,
    scene_id: str,
    ego_id: int,
    ego_pose: Mapping[str, float],
    camera_model: CameraModel,
    targets: Sequence[TargetPoint],
    mounts: Sequence[CameraMount],
    yaw_offsets_deg: Sequence[float] = (0.0, 45.0, -45.0, 90.0, -90.0, 180.0),
    pitch_offsets_deg: Sequence[float] = (0.0, -20.0),
    max_views: int = 6,
    los_callback: Optional[
        Callable[[Mapping[str, Any], TargetPoint], Mapping[str, Any]]
    ] = None,
) -> tuple[CameraViewpoint, ...]:
    """Deterministic greedy set cover over candidate orientations."""

    if type(max_views) is not int or max_views < 1:
        raise ValueError("max_views must be a positive int")
    candidate_specs: list[tuple[CameraMount, tuple[float, float, float]]] = []
    for mount in mounts:
        for pitch_offset in pitch_offsets_deg:
            for yaw_offset in yaw_offsets_deg:
                oriented = CameraMount(
                    mount_id=(
                        f"{mount.mount_id}_p{_wrap_deg(mount.pitch_deg + pitch_offset):+.0f}"
                        f"_y{_wrap_deg(mount.yaw_deg + yaw_offset):+.0f}"
                    ),
                    x=mount.x,
                    y=mount.y,
                    z=mount.z,
                    pitch_deg=_wrap_deg(mount.pitch_deg + pitch_offset),
                    yaw_deg=_wrap_deg(mount.yaw_deg + yaw_offset),
                    roll_deg=mount.roll_deg,
                    description=mount.description,
                )
                transform = compose_camera_transform(ego_pose, oriented)
                candidate_specs.append(
                    (
                        oriented,
                        (
                            transform["pitch_deg"],
                            transform["yaw_deg"],
                            transform["roll_deg"],
                        ),
                    )
                )

    remaining = {target.cell_id for target in targets}
    selected: list[CameraViewpoint] = []
    while remaining and len(selected) < max_views:
        best = None
        best_covered: tuple[str, ...] = ()
        best_occluded: tuple[str, ...] = ()
        for mount, orientation in candidate_specs:
            transform = compose_camera_transform(ego_pose, mount)
            covered, occluded, _ = predict_view_coverage(
                camera_model,
                transform,
                [target for target in targets if target.cell_id in remaining],
                los_callback=los_callback,
            )
            new = tuple(cell for cell in covered if cell in remaining)
            if not new:
                continue
            key = (
                len(new),
                -abs(_wrap_deg(mount.yaw_deg)),
                -mount.z,
                mount.mount_id,
            )
            if best is None or key > best[0]:
                best = (key, mount, orientation, new, occluded)
        if best is None:
            break
        _, mount, orientation, new, occluded = best
        selected.append(
            CameraViewpoint(
                viewpoint_id=f"viewpoint_{len(selected):02d}_{mount.mount_id}",
                ego_id=ego_id,
                scene_id=scene_id,
                mount=mount,
                orientation_deg=tuple(float(v) for v in orientation),
                camera_model=camera_model,
                target_cell_ids=tuple(sorted(remaining)),
                predicted_covered_cell_ids=tuple(sorted(new)),
                predicted_occluded_cell_ids=tuple(sorted(occluded)),
                observation_direction={
                    "yaw_deg": _wrap_deg(mount.yaw_deg),
                    "pitch_deg": mount.pitch_deg,
                    "mount": mount.mount_id,
                },
            )
        )
        remaining -= set(new)
    return tuple(selected)


def decode_depth_sample(
    raw_bgra: Optional[bytes],
    width: int,
    height: int,
    u: int,
    v: int,
    *,
    depth_range_m: float = DEPTH_RANGE_M,
) -> DepthSample:
    """Decode one CARLA depth pixel using the official channel order.

    CARLA writes BGRA bytes where the depth code is
    ``R + G*256 + B*65536`` (``R -> G -> B`` from least to most significant).
    Alpha is ignored.  The decoder never turns an invalid pixel into a valid
    one: zero, the 1000 m far clip, truncated buffers and out-of-image
    coordinates each keep their own status.
    """

    if type(width) is not int or width <= 0 or type(height) is not int or height <= 0:
        raise ValueError("width/height must be positive ints")
    depth_range = _finite(depth_range_m, "depth_range_m")
    if depth_range <= 0.0:
        raise ValueError("depth_range_m must be positive")
    if raw_bgra is None:
        return DepthSample(u, v, DEPTH_NOT_AVAILABLE, reason="no depth buffer")
    if not (0 <= u < width and 0 <= v < height):
        return DepthSample(u, v, DEPTH_OUT_OF_IMAGE, reason="pixel outside image")
    expected = width * height * 4
    if len(raw_bgra) != expected:
        return DepthSample(
            u,
            v,
            DEPTH_BUFFER_INVALID,
            reason=f"buffer length {len(raw_bgra)} != {expected}",
        )
    offset = 4 * (v * width + u)
    blue = int(raw_bgra[offset + 0])
    green = int(raw_bgra[offset + 1])
    red = int(raw_bgra[offset + 2])
    # alpha at offset + 3 is intentionally ignored.
    code = red + green * 256 + blue * 65536
    if code == 0:
        return DepthSample(
            u,
            v,
            DEPTH_ZERO,
            code_24bit=0,
            normalized=0.0,
            reason="zero depth code",
        )
    if code >= int(_DEPTH_CODE_DENOMINATOR):
        return DepthSample(
            u,
            v,
            DEPTH_SATURATED_FAR,
            code_24bit=code,
            normalized=1.0,
            depth_m=depth_range,
            reason="far-clip saturation",
        )
    normalized = float(code) / _DEPTH_CODE_DENOMINATOR
    depth_m = normalized * depth_range
    if not math.isfinite(normalized) or not math.isfinite(depth_m):
        return DepthSample(
            u,
            v,
            DEPTH_BUFFER_INVALID,
            code_24bit=code,
            reason="non-finite decoded depth",
        )
    return DepthSample(
        u,
        v,
        DEPTH_VALID,
        code_24bit=code,
        normalized=normalized,
        depth_m=depth_m,
    )


def decode_depth_normalized(
    raw_bgra: bytes, width: int, height: int, u: int, v: int
) -> Optional[float]:
    """Official normalized depth, or ``None`` for any non-valid pixel."""

    sample = decode_depth_sample(raw_bgra, width, height, u, v)
    return sample.normalized if sample.valid else None


def decode_depth_meters(
    raw_bgra: bytes,
    width: int,
    height: int,
    u: int,
    v: int,
    *,
    depth_range_m: float = DEPTH_RANGE_M,
) -> Optional[float]:
    """Official metric depth (0..1000 m), or ``None`` for non-valid pixels."""

    sample = decode_depth_sample(
        raw_bgra,
        width,
        height,
        u,
        v,
        depth_range_m=depth_range_m,
    )
    return sample.depth_m if sample.valid else None


def evaluate_actual_view(
    *,
    viewpoint_id: str,
    scene_id: str,
    camera_model: CameraModel,
    camera_transform: Mapping[str, float],
    frame: Optional[int],
    timestamp_utc: Optional[str],
    sensor_type: str,
    depth_raw_bgra: Optional[bytes],
    targets: Sequence[TargetPoint],
    los_callback: Optional[
        Callable[[Mapping[str, Any], TargetPoint], Mapping[str, Any]]
    ] = None,
) -> ViewCoverage:
    """Actual coverage = real frame + FOV projection + depth validity + LOS."""

    observed: list[str] = []
    occluded: list[str] = []
    out_of_fov: list[str] = []
    depth_invalid: list[str] = []
    unknown_los: list[str] = []
    predicted: list[str] = []
    records: list[dict[str, Any]] = []
    for target in targets:
        projection = project_world_point(
            camera_model,
            camera_transform,
            (target.x, target.y, target.z),
        )
        record: dict[str, Any] = {
            "cell_id": target.cell_id,
            "projection": projection,
            "depth_normalized": None,
            "depth_status": None,
        }
        if projection is None or not projection["inside_image"]:
            out_of_fov.append(target.cell_id)
            records.append(record)
            continue
        predicted.append(target.cell_id)
        u = min(
            camera_model.width - 1,
            max(0, int(math.floor(projection["u_px"]))),
        )
        v = min(
            camera_model.height - 1,
            max(0, int(math.floor(projection["v_px"]))),
        )
        sample = decode_depth_sample(
            depth_raw_bgra,
            camera_model.width,
            camera_model.height,
            u,
            v,
            depth_range_m=camera_model.depth_range_m,
        )
        record["depth_pixel"] = [u, v]
        record["depth_normalized"] = sample.normalized
        record["depth_m"] = sample.depth_m
        record["depth_status"] = sample.status
        record["depth_code_24bit"] = sample.code_24bit
        if not sample.valid:
            record["depth_reason"] = sample.reason
            depth_invalid.append(target.cell_id)
            records.append(record)
            continue
        if los_callback is None:
            record["line_of_sight"] = {
                "status": "LOS_UNAVAILABLE",
                "reason": "no real line-of-sight query",
            }
            unknown_los.append(target.cell_id)
            records.append(record)
            continue
        los = dict(los_callback(camera_transform, target) or {})
        record["line_of_sight"] = los
        if los.get("occluded") is None or los.get("available") is False:
            unknown_los.append(target.cell_id)
            records.append(record)
            continue
        if los.get("occluded"):
            occluded.append(target.cell_id)
            records.append(record)
            continue
        observed.append(target.cell_id)
        records.append(record)
    return ViewCoverage(
        viewpoint_id=viewpoint_id,
        scene_id=scene_id,
        frame=frame,
        timestamp_utc=timestamp_utc,
        sensor_type=sensor_type,
        observed_cell_ids=tuple(observed),
        occluded_cell_ids=tuple(occluded),
        out_of_fov_cell_ids=tuple(out_of_fov),
        depth_invalid_cell_ids=tuple(depth_invalid),
        predicted_cell_ids=tuple(predicted),
        records=tuple(records),
        unknown_cell_ids=tuple(unknown_los),
        basis={
            "coverage_rule": (
                "inside real image + valid official CARLA depth pixel + "
                "real line-of-sight query; FOV projection alone is not "
                "coverage"
            ),
            "depth_encoding": (
                "depth_m = (R + G*256 + B*65536)/(256**3-1) * "
                f"{camera_model.depth_range_m:g}"
            ),
            "depth_channel_order": (
                "BGRA buffer; R->G->B least to most significant; alpha ignored"
            ),
            "depth_range_m": camera_model.depth_range_m,
            "depth_validity": (
                "VALID only for 0 < code < 2**24-1 and an exact image-sized "
                "buffer; ZERO / SATURATED_FAR / OUT_OF_IMAGE / "
                "BUFFER_INVALID / NOT_AVAILABLE never count as observed"
            ),
            "depth_used_for_metric_clearance": False,
            "line_of_sight_source": "CARLA world.cast_ray",
            "los_unknown_rule": (
                "missing or unavailable LOS evidence is UNKNOWN and never "
                "counts as observed"
            ),
        },
    )