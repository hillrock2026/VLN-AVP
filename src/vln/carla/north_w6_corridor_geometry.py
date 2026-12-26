"""Static geometry evidence for the actual w6 Connector corridor.

CAP-12-03-07-03-03-02 left the w6 connector at UNKNOWN for one concrete reason:
roughly 56% of the inherited path poses had a footprint outside the
CAP-12-03-07-02 observed envelope, and the north aisle between the w6 start and
the y=-11.0 edge had never been ray-scanned.

This module derives the real corridor from the inherited w6 paths (start, full
footprint, every 0.10 m pose) and defines the classification rules that turn
raw ``world.cast_ray`` output into:

* ``KNOWN_OBSTACLE``            - a ray hit at vehicle-body height on a
                                  volumetric environment object;
* ``KNOWN_CLEAR_AT_TESTED_QUERY`` - the tested segment at the tested height was
                                  not hit and no obstacle envelope covers it;
* ``UNKNOWN``                   - untested space, an unconfirmed obstacle
                                  envelope, or an unattributable hit.

The module never converts discrete samples into a continuous free-space proof
and never imports CARLA, the Agent-Kernel or a production planner stage.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_strip_w6_reassessment import (
    W6Inputs,
    footprint_obstacle_clearance,
    sample_path,
)

__all__ = [
    "CLASS_KNOWN_OBSTACLE",
    "CLASS_CLEAR_AT_TESTED_QUERY",
    "CLASS_UNKNOWN",
    "CAUSES",
    "DEFAULT_INVENTORY_EVIDENCE_DIR",
    "DEFAULT_REASSESSMENT_EVIDENCE_DIR",
    "CorridorGeometry",
    "CorridorPath",
    "CorridorPose",
    "Grid",
    "ObstacleBox",
    "HitRecord",
    "ColumnClass",
    "CellEvidence",
    "PoseEvidence",
    "Region",
    "load_obstacle_boxes",
    "load_ground_and_body_band",
    "build_corridor_geometry",
    "grid_for_region",
    "footprint_contains_point",
    "tag_required_corridor",
    "classify_vertical_column",
    "envelope_objects_at",
    "finalize_cell_status",
    "classify_pose",
    "summarize_path_evidence",
    "coverage_vs_old_envelope",
    "region_status_counts",
    "unknown_ranges",
    "column_metadata",
    "cell_metadata",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_INVENTORY_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
)
DEFAULT_REASSESSMENT_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-02" / "run-01"
)

CLASS_KNOWN_OBSTACLE = "KNOWN_OBSTACLE"
CLASS_CLEAR_AT_TESTED_QUERY = "KNOWN_CLEAR_AT_TESTED_QUERY"
CLASS_UNKNOWN = "UNKNOWN"
CLASSIFICATIONS = frozenset(
    {CLASS_KNOWN_OBSTACLE, CLASS_CLEAR_AT_TESTED_QUERY, CLASS_UNKNOWN}
)

CAUSE_BODY_HEIGHT_RAY_HIT = "BODY_HEIGHT_RAY_HIT"
CAUSE_BODY_HIT_UNATTRIBUTED = "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC"
CAUSE_ORIGIN_INSIDE_GEOMETRY = "QUERY_ORIGIN_INSIDE_GEOMETRY"
CAUSE_QUERY_ERROR = "QUERY_ERROR"
CAUSE_NO_HITS = "NO_HITS_ON_TESTED_SEGMENT"
CAUSE_ENVELOPE_UNCONFIRMED = "OBSTACLE_ENVELOPE_MESH_UNCONFIRMED"
CAUSE_NOT_TESTED = "NOT_TESTED"
CAUSE_POSE_OBSTACLE_CLEARANCE = "KNOWN_OBSTACLE_BELOW_REQUIRED_CLEARANCE"
CAUSE_POSE_UNKNOWN_OBSTACLE = "UNKNOWN_OBSTACLE_BELOW_REQUIRED_CLEARANCE"
CAUSE_ENVELOPE_CROSSED_NO_HIT = "ENVELOPE_CROSSED_WITHOUT_HIT"
CAUSES = frozenset(
    {
        CAUSE_BODY_HEIGHT_RAY_HIT,
        CAUSE_BODY_HIT_UNATTRIBUTED,
        CAUSE_ORIGIN_INSIDE_GEOMETRY,
        CAUSE_QUERY_ERROR,
        CAUSE_NO_HITS,
        CAUSE_ENVELOPE_UNCONFIRMED,
        CAUSE_NOT_TESTED,
        CAUSE_POSE_OBSTACLE_CLEARANCE,
        CAUSE_POSE_UNKNOWN_OBSTACLE,
        CAUSE_ENVELOPE_CROSSED_NO_HIT,
    }
)

FLAT_OBJECT_MAX_Z_EXTENT_M = 0.05
GROUND_TOLERANCE_M = 0.005
#: Flat floor decals may sit a few centimetres above the measured floor.  The
#: limit is ground-relative; the previous absolute 5.85 m was the floor 5.82 m
#: of one map plus this 3 cm, which silently encoded that map's z in a generic
#: module (CAP-18.03-02-05).
GROUND_DECAL_MAX_ABOVE_GROUND_M = 0.03
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


@dataclass(frozen=True)
class Region:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def __post_init__(self) -> None:
        if self.x_max < self.x_min or self.y_max < self.y_min:
            raise ValueError("region bounds are inverted")

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (
            self.x_min - margin - _EPS <= x <= self.x_max + margin + _EPS
            and self.y_min - margin - _EPS <= y <= self.y_max + margin + _EPS
        )

    def expanded(self, margin: float) -> "Region":
        return Region(
            self.x_min - margin,
            self.x_max + margin,
            self.y_min - margin,
            self.y_max + margin,
        )

    def to_metadata(self) -> dict:
        return {
            "x_span_m": [round(self.x_min, 6), round(self.x_max, 6)],
            "y_span_m": [round(self.y_min, 6), round(self.y_max, 6)],
        }


@dataclass(frozen=True)
class Grid:
    x0: float
    y0: float
    step_m: float
    nx: int
    ny: int

    def __post_init__(self) -> None:
        _finite(self.step_m, "step_m")
        if self.step_m <= 0.0:
            raise ValueError("step_m must be positive")
        if self.nx <= 0 or self.ny <= 0:
            raise ValueError("grid must have positive dimensions")

    @property
    def count(self) -> int:
        return self.nx * self.ny

    def center(self, ix: int, iy: int) -> tuple[float, float]:
        return (
            round(self.x0 + ix * self.step_m, 6),
            round(self.y0 + iy * self.step_m, 6),
        )

    def index(self, ix: int, iy: int) -> int:
        return iy * self.nx + ix

    def cell_indices_within(
        self, x_min: float, x_max: float, y_min: float, y_max: float
    ) -> Iterable[tuple[int, int]]:
        ix0 = max(0, int(math.floor((x_min - self.x0) / self.step_m)))
        ix1 = min(self.nx - 1, int(math.ceil((x_max - self.x0) / self.step_m)))
        iy0 = max(0, int(math.floor((y_min - self.y0) / self.step_m)))
        iy1 = min(self.ny - 1, int(math.ceil((y_max - self.y0) / self.step_m)))
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                yield ix, iy

    def to_metadata(self) -> dict:
        return {
            "origin_xy_m": [round(self.x0, 6), round(self.y0, 6)],
            "step_m": round(self.step_m, 6),
            "nx": self.nx,
            "ny": self.ny,
            "cell_count": self.count,
            "cell_area_m2": round(self.step_m * self.step_m, 6),
            "x_span_m": [
                round(self.x0, 6),
                round(self.x0 + (self.nx - 1) * self.step_m, 6),
            ],
            "y_span_m": [
                round(self.y0, 6),
                round(self.y0 + (self.ny - 1) * self.step_m, 6),
            ],
            "coverage_note": (
                "cell centres are queried; a cell is not a continuous area proof"
            ),
        }


def grid_for_region(region: Region, step_m: float) -> Grid:
    _finite(step_m, "step_m")
    if step_m <= 0.0:
        raise ValueError("step_m must be positive")
    x0 = math.ceil(region.x_min / step_m - 1e-9) * step_m
    x1 = math.floor(region.x_max / step_m + 1e-9) * step_m
    y0 = math.ceil(region.y_min / step_m - 1e-9) * step_m
    y1 = math.floor(region.y_max / step_m + 1e-9) * step_m
    nx = int(round((x1 - x0) / step_m)) + 1
    ny = int(round((y1 - y0) / step_m)) + 1
    if nx <= 0 or ny <= 0:
        raise ValueError("region is smaller than one grid cell")
    return Grid(
        x0=round(x0, 6),
        y0=round(y0, 6),
        step_m=step_m,
        nx=nx,
        ny=ny,
    )


@dataclass(frozen=True)
class CorridorPose:
    path_id: str
    pose_index: int
    x: float
    y: float
    yaw_rad: float
    station_m: float

    @property
    def yaw_deg(self) -> float:
        return math.degrees(self.yaw_rad)

    def to_metadata(self) -> dict:
        return {
            "path_id": self.path_id,
            "pose_index": self.pose_index,
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "yaw_deg": round(self.yaw_deg, 6),
            "station_m": round(self.station_m, 6),
        }


@dataclass(frozen=True)
class CorridorPath:
    path_id: str
    endpoint_x: float
    endpoint_y: float
    endpoint_yaw_rad: float
    points: tuple[tuple[float, float], ...]
    length_m: float
    poses: tuple[CorridorPose, ...]

    def to_metadata(self) -> dict:
        return {
            "path_id": self.path_id,
            "endpoint_xy_m": [round(self.endpoint_x, 6), round(self.endpoint_y, 6)],
            "endpoint_yaw_deg": round(math.degrees(self.endpoint_yaw_rad), 6),
            "polyline_m": [[round(x, 6), round(y, 6)] for x, y in self.points],
            "length_m": round(self.length_m, 6),
            "pose_count": len(self.poses),
        }


@dataclass(frozen=True)
class CorridorGeometry:
    paths: tuple[CorridorPath, ...]
    poses: tuple[CorridorPose, ...]
    required_region: Region
    scan_region: Region
    grid: Grid
    old_envelope: Region
    clearance_m: float
    search_buffer_m: float
    sample_step_m: float
    footprint: Any
    west_scan_limit_m: float

    def to_metadata(self) -> dict:
        return {
            "path_count": len(self.paths),
            "pose_count": len(self.poses),
            "sample_step_m": round(self.sample_step_m, 6),
            "clearance_m": round(self.clearance_m, 6),
            "search_buffer_m": round(self.search_buffer_m, 6),
            "west_scan_limit_m": round(self.west_scan_limit_m, 6),
            "required_footprint_region": self.required_region.to_metadata(),
            "scan_region": self.scan_region.to_metadata(),
            "grid": self.grid.to_metadata(),
            "observed_envelope": self.old_envelope.to_metadata(),
            "footprint": self.footprint.to_metadata(),
        }

    def path_by_id(self, path_id: str) -> CorridorPath:
        for path in self.paths:
            if path.path_id == path_id:
                return path
        raise KeyError(path_id)


@dataclass(frozen=True)
class ObstacleBox:
    object_id: str
    name: str
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    z_span_m: tuple[float, float]
    status: str

    @property
    def polygon(self) -> tuple[tuple[float, float], ...]:
        x0, x1 = self.x_span_m
        y0, y1 = self.y_span_m
        return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))

    def contains_xy(self, x: float, y: float) -> bool:
        x0, x1 = self.x_span_m
        y0, y1 = self.y_span_m
        return x0 - _EPS <= x <= x1 + _EPS and y0 - _EPS <= y <= y1 + _EPS

    def overlaps_body_z(self, lower: float, upper: float) -> bool:
        z0, z1 = self.z_span_m
        return z1 > lower + _EPS and z0 <= upper + _EPS

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "x_span_m": [round(value, 6) for value in self.x_span_m],
            "y_span_m": [round(value, 6) for value in self.y_span_m],
            "z_span_m": [round(value, 6) for value in self.z_span_m],
            "status": self.status,
        }


def load_obstacle_boxes(
    reassessment_dir: str | Path = DEFAULT_REASSESSMENT_EVIDENCE_DIR,
) -> tuple[tuple[ObstacleBox, ...], tuple[ObstacleBox, ...]]:
    """Load the inherited 27 known obstacles and one UNKNOWN envelope."""

    path = Path(reassessment_dir) / "obstacle_input.json"
    payload = json.loads(path.read_text(encoding="utf-8"))
    known: list[ObstacleBox] = []
    unknown: list[ObstacleBox] = []
    for key, bucket in (
        ("known_obstacles", known),
        ("unknown_obstacles", unknown),
    ):
        for item in payload.get(key, []):
            bucket.append(
                ObstacleBox(
                    object_id=str(item["object_id"]),
                    name=str(item["name"]),
                    x_span_m=tuple(float(value) for value in item["x_span_m"]),
                    y_span_m=tuple(float(value) for value in item["y_span_m"]),
                    z_span_m=tuple(float(value) for value in item["z_span_m"]),
                    status=str(item["status"]),
                )
            )
    if not known:
        raise ValueError("no known obstacles loaded")
    return tuple(known), tuple(unknown)


def load_ground_and_body_band(
    inventory_dir: str | Path = DEFAULT_INVENTORY_EVIDENCE_DIR,
) -> dict:
    config = json.loads(
        (Path(inventory_dir) / "measurement_config.json").read_text(encoding="utf-8")
    )
    band = config["vehicle_height_basis"]
    ground = float(config["ground_surface_top_z_m"])
    return {
        "ground_surface_top_z_m": ground,
        "body_bottom_z_m": float(band["body_bottom_z_m"]),
        "body_top_z_m": float(band["body_top_z_m"]),
        "effective_body_lower_z_m": max(
            float(band["body_bottom_z_m"]), ground + GROUND_TOLERANCE_M
        ),
        "source": str(Path(inventory_dir) / "measurement_config.json"),
    }


def footprint_contains_point(
    px: float,
    py: float,
    x: float,
    y: float,
    yaw_rad: float,
    half_length_m: float,
    half_width_m: float,
) -> bool:
    dx = px - x
    dy = py - y
    forward_x = math.cos(yaw_rad)
    forward_y = math.sin(yaw_rad)
    along = dx * forward_x + dy * forward_y
    lateral = -dx * forward_y + dy * forward_x
    return (
        abs(along) <= half_length_m + _EPS
        and abs(lateral) <= half_width_m + _EPS
    )


def build_corridor_geometry(
    inputs: W6Inputs,
    *,
    sample_step_m: float = 0.10,
    clearance_m: float = 0.20,
    search_buffer_m: float = 1.50,
    grid_step_m: float = 0.20,
    west_scan_limit_m: float = -15.60,
) -> CorridorGeometry:
    """Derive the actual w6 corridor from the inherited two-segment paths."""

    from vln.carla.north_strip_approach_feasibility import _connector_path

    footprint = inputs.footprint
    paths: list[CorridorPath] = []
    plain_poses: list[CorridorPose] = []
    xs: list[float] = []
    ys: list[float] = []
    for endpoint in inputs.endpoints:
        path, reason = _connector_path(inputs.start, endpoint)
        if path is None:
            raise ValueError(
                f"connector path unavailable for {endpoint.endpoint_id}: {reason}"
            )
        poses = sample_path(path, sample_step_m)
        station = 0.0
        path_poses: list[CorridorPose] = []
        previous: Optional[tuple[float, float]] = None
        for index, (x, y, yaw) in enumerate(poses):
            if previous is not None:
                station += math.hypot(x - previous[0], y - previous[1])
            previous = (x, y)
            pose = CorridorPose(
                path_id=endpoint.endpoint_id,
                pose_index=index,
                x=x,
                y=y,
                yaw_rad=yaw,
                station_m=station,
            )
            path_poses.append(pose)
            plain_poses.append(pose)
            for px, py in footprint.corners(x, y, yaw):
                xs.append(px)
                ys.append(py)
        length = sum(
            math.hypot(
                path[index][0] - path[index - 1][0],
                path[index][1] - path[index - 1][1],
            )
            for index in range(1, len(path))
        )
        paths.append(
            CorridorPath(
                path_id=endpoint.endpoint_id,
                endpoint_x=endpoint.x,
                endpoint_y=endpoint.y,
                endpoint_yaw_rad=endpoint.yaw_rad,
                points=tuple((float(x), float(y)) for x, y in path),
                length_m=length,
                poses=tuple(path_poses),
            )
        )

    required = Region(min(xs), max(xs), min(ys), max(ys))
    margin = clearance_m + search_buffer_m
    expanded = required.expanded(margin)
    scan = Region(
        min(expanded.x_min, west_scan_limit_m),
        expanded.x_max,
        expanded.y_min,
        expanded.y_max,
    )
    envelope = inputs.envelope
    return CorridorGeometry(
        paths=tuple(paths),
        poses=tuple(plain_poses),
        required_region=required,
        scan_region=scan,
        grid=grid_for_region(scan, grid_step_m),
        old_envelope=Region(
            float(envelope.min_x),
            float(envelope.max_x),
            float(envelope.min_y),
            float(envelope.max_y),
        ),
        clearance_m=clearance_m,
        search_buffer_m=search_buffer_m,
        sample_step_m=sample_step_m,
        footprint=footprint,
        west_scan_limit_m=west_scan_limit_m,
    )


def tag_required_corridor(
    geometry: CorridorGeometry,
) -> tuple[dict[int, bool], int]:
    """Tag each grid cell centre that lies inside any sampled footprint."""

    grid = geometry.grid
    footprint = geometry.footprint
    half_length = footprint.half_length
    half_width = footprint.half_width
    pose_bounds = [
        (
            pose.x - half_length - _EPS,
            pose.x + half_length + _EPS,
            pose.y - half_length - _EPS,
            pose.y + half_length + _EPS,
            pose,
        )
        for pose in geometry.poses
    ]
    tags: dict[int, bool] = {}
    count = 0
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            px, py = grid.center(ix, iy)
            inside = False
            for x0, x1, y0, y1, pose in pose_bounds:
                if not (x0 <= px <= x1 and y0 <= py <= y1):
                    continue
                if footprint_contains_point(
                    px,
                    py,
                    pose.x,
                    pose.y,
                    pose.yaw_rad,
                    half_length,
                    half_width,
                ):
                    inside = True
                    break
            tags[grid.index(ix, iy)] = inside
            if inside:
                count += 1
    return tags, count


@dataclass(frozen=True)
class HitRecord:
    location: tuple[float, float, float]
    label: Optional[int]
    label_repr: str
    at_query_origin: bool
    candidate_object_ids: tuple[str, ...]
    attribution: str

    @property
    def z(self) -> float:
        return self.location[2]

    @property
    def x(self) -> float:
        return self.location[0]

    @property
    def y(self) -> float:
        return self.location[1]


@dataclass(frozen=True)
class ColumnClass:
    status: str
    cause: Optional[str]
    ground_hits: int
    body_hits: int
    above_hits: int
    unattributed_body_hits: int
    body_object_ids: tuple[str, ...]
    source: str = "VERTICAL_COLUMN"
    notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.status not in CLASSIFICATIONS:
            raise ValueError(f"unknown column status {self.status!r}")
        if self.cause is not None and self.cause not in CAUSES:
            raise ValueError(f"unknown column cause {self.cause!r}")

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "cause": self.cause,
            "ground_hit_count": self.ground_hits,
            "body_hit_count": self.body_hits,
            "above_roof_hit_count": self.above_hits,
            "unattributed_body_hit_count": self.unattributed_body_hits,
            "body_object_ids": list(self.body_object_ids),
            "source": self.source,
            "notes": list(self.notes),
        }


def _hit_is_ground_like(
    hit: HitRecord,
    *,
    body_lower_m: float,
    ground_top_m: float,
    objects_by_id: Mapping[str, "ScenarioObjectGeometry"],
) -> bool:
    if hit.z <= body_lower_m + _EPS:
        return True
    if hit.z > ground_top_m + GROUND_DECAL_MAX_ABOVE_GROUND_M:
        return False
    attributed = [
        objects_by_id[object_id]
        for object_id in hit.candidate_object_ids
        if object_id in objects_by_id
    ]
    if not attributed:
        return False
    return all(item.is_flat for item in attributed)


def _hit_is_solid_body_hit(
    hit: HitRecord,
    *,
    body_lower_m: float,
    body_top_m: float,
    objects_by_id: Mapping[str, "ScenarioObjectGeometry"],
) -> tuple[bool, bool]:
    """Return (is_body_height, is_attributed_to_a_solid_object)."""

    if not (body_lower_m + _EPS < hit.z <= body_top_m + _EPS):
        return False, False
    if not hit.candidate_object_ids:
        return True, False
    attributed = [
        objects_by_id[object_id]
        for object_id in hit.candidate_object_ids
        if object_id in objects_by_id
    ]
    if not attributed:
        return True, False
    return True, any(item.is_solid for item in attributed)


def classify_vertical_column(
    hits: Sequence[HitRecord],
    *,
    ground_top_m: float,
    body_top_m: float,
    objects_by_id: Mapping[str, "ScenarioObjectGeometry"],
    body_lower_m: Optional[float] = None,
    origin_inside_geometry: bool = False,
    error: Optional[str] = None,
) -> ColumnClass:
    """Classify one vertical ray by height band; never implies a solid slab."""

    lower = (
        ground_top_m + GROUND_TOLERANCE_M
        if body_lower_m is None
        else body_lower_m
    )
    if error is not None:
        return ColumnClass(
            status=CLASS_UNKNOWN,
            cause=CAUSE_QUERY_ERROR,
            ground_hits=0,
            body_hits=0,
            above_hits=0,
            unattributed_body_hits=0,
            body_object_ids=(),
            notes=(error,),
        )
    if origin_inside_geometry:
        return ColumnClass(
            status=CLASS_UNKNOWN,
            cause=CAUSE_ORIGIN_INSIDE_GEOMETRY,
            ground_hits=0,
            body_hits=0,
            above_hits=0,
            unattributed_body_hits=0,
            body_object_ids=(),
        )

    ground = 0
    above = 0
    body = 0
    unattributed = 0
    body_ids: list[str] = []
    for hit in hits:
        if hit.at_query_origin:
            continue
        if _hit_is_ground_like(
            hit,
            body_lower_m=lower,
            ground_top_m=ground_top_m,
            objects_by_id=objects_by_id,
        ):
            ground += 1
            continue
        if hit.z > body_top_m + _EPS:
            above += 1
            continue
        is_body, attributed_solid = _hit_is_solid_body_hit(
            hit,
            body_lower_m=lower,
            body_top_m=body_top_m,
            objects_by_id=objects_by_id,
        )
        if is_body:
            body += 1
            if not attributed_solid:
                unattributed += 1
            for object_id in hit.candidate_object_ids:
                item = objects_by_id.get(object_id)
                if item is not None and item.is_solid:
                    body_ids.append(object_id)
    unique_ids = tuple(dict.fromkeys(body_ids))
    if body:
        if unattributed:
            return ColumnClass(
                status=CLASS_UNKNOWN,
                cause=CAUSE_BODY_HIT_UNATTRIBUTED,
                ground_hits=ground,
                body_hits=body,
                above_hits=above,
                unattributed_body_hits=unattributed,
                body_object_ids=unique_ids,
            )
        return ColumnClass(
            status=CLASS_KNOWN_OBSTACLE,
            cause=CAUSE_BODY_HEIGHT_RAY_HIT,
            ground_hits=ground,
            body_hits=body,
            above_hits=above,
            unattributed_body_hits=0,
            body_object_ids=unique_ids,
        )
    if ground == 0 and above == 0:
        return ColumnClass(
            status=CLASS_UNKNOWN,
            cause=CAUSE_NO_HITS,
            ground_hits=0,
            body_hits=0,
            above_hits=0,
            unattributed_body_hits=0,
            body_object_ids=(),
        )
    return ColumnClass(
        status=CLASS_CLEAR_AT_TESTED_QUERY,
        cause=None,
        ground_hits=ground,
        body_hits=0,
        above_hits=above,
        unattributed_body_hits=0,
        body_object_ids=(),
    )


@dataclass(frozen=True)
class ScenarioObjectGeometry:
    """Minimal per-object geometry needed by the classification rules."""

    object_id: str
    name: str
    z_span_m: tuple[float, float]
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    source: str = "environment_object"

    @property
    def z_extent_m(self) -> float:
        return max(0.0, self.z_span_m[1] - self.z_span_m[0])

    @property
    def is_flat(self) -> bool:
        return self.z_extent_m <= FLAT_OBJECT_MAX_Z_EXTENT_M

    @property
    def is_solid(self) -> bool:
        return not self.is_flat

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "x_span_m": [round(value, 6) for value in self.x_span_m],
            "y_span_m": [round(value, 6) for value in self.y_span_m],
            "z_span_m": [round(value, 6) for value in self.z_span_m],
            "z_extent_m": round(self.z_extent_m, 6),
            "is_flat": self.is_flat,
            "is_solid": self.is_solid,
            "source": self.source,
        }


def envelope_objects_at(
    x: float,
    y: float,
    *,
    lower_z_m: float,
    upper_z_m: float,
    obstacles: Sequence[ObstacleBox],
) -> tuple[str, ...]:
    return tuple(
        obstacle.object_id
        for obstacle in obstacles
        if obstacle.contains_xy(x, y)
        and obstacle.overlaps_body_z(lower_z_m, upper_z_m)
    )


@dataclass(frozen=True)
class CellEvidence:
    cell_index: int
    ix: int
    iy: int
    x: float
    y: float
    status: str
    cause: Optional[str]
    in_required_corridor: bool
    in_old_envelope: bool
    body_object_ids: tuple[str, ...]
    envelope_object_ids: tuple[str, ...]
    above_roof_min_z_m: Optional[float]

    def to_metadata(self) -> dict:
        return {
            "cell_index": self.cell_index,
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "status": self.status,
            "cause": self.cause,
            "in_required_corridor": self.in_required_corridor,
            "in_old_observed_envelope": self.in_old_envelope,
            "body_object_ids": list(self.body_object_ids),
            "envelope_object_ids": list(self.envelope_object_ids),
            "above_roof_min_z_m": (
                None
                if self.above_roof_min_z_m is None
                else round(self.above_roof_min_z_m, 6)
            ),
        }


def finalize_cell_status(
    column: ColumnClass,
    *,
    x: float,
    y: float,
    lower_z_m: float,
    upper_z_m: float,
    known_obstacles: Sequence[ObstacleBox],
    unknown_obstacles: Sequence[ObstacleBox],
) -> tuple[str, Optional[str], tuple[str, ...]]:
    """Apply the obstacle-envelope rule on top of the ray classification."""

    if column.status == CLASS_KNOWN_OBSTACLE:
        return column.status, column.cause, ()
    envelopes = envelope_objects_at(
        x,
        y,
        lower_z_m=lower_z_m,
        upper_z_m=upper_z_m,
        obstacles=tuple(known_obstacles) + tuple(unknown_obstacles),
    )
    if envelopes:
        return CLASS_UNKNOWN, CAUSE_ENVELOPE_UNCONFIRMED, envelopes
    return column.status, column.cause, ()


@dataclass(frozen=True)
class PoseEvidence:
    path_id: str
    pose_index: int
    x: float
    y: float
    yaw_deg: float
    status: str
    cause: Optional[str]
    cells_inside_footprint: int
    cells_known_obstacle: int
    cells_unknown: int
    cells_clear: int
    min_known_clearance_m: Optional[float]
    min_known_obstacle_id: Optional[str]
    min_unknown_clearance_m: Optional[float]
    min_unknown_obstacle_id: Optional[str]
    inside_old_envelope: bool
    crosses_east_visual_boundary: bool
    extended_north_of_edge: bool

    def to_metadata(self) -> dict:
        return {
            "path_id": self.path_id,
            "pose_index": self.pose_index,
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "yaw_deg": round(self.yaw_deg, 6),
            "status": self.status,
            "cause": self.cause,
            "cells_inside_footprint": self.cells_inside_footprint,
            "cells_known_obstacle": self.cells_known_obstacle,
            "cells_unknown": self.cells_unknown,
            "cells_clear": self.cells_clear,
            "min_known_clearance_m": (
                None
                if self.min_known_clearance_m is None
                else round(self.min_known_clearance_m, 6)
            ),
            "min_known_obstacle_id": self.min_known_obstacle_id,
            "min_unknown_clearance_m": (
                None
                if self.min_unknown_clearance_m is None
                else round(self.min_unknown_clearance_m, 6)
            ),
            "min_unknown_obstacle_id": self.min_unknown_obstacle_id,
            "inside_old_observed_envelope": self.inside_old_envelope,
            "crosses_east_visual_boundary_x_minus_3": (
                self.crosses_east_visual_boundary
            ),
            "extended_north_of_edge_y_minus_11": self.extended_north_of_edge,
        }


def classify_pose(
    pose: CorridorPose,
    *,
    cells: Mapping[int, CellEvidence],
    geometry: CorridorGeometry,
    known_obstacles: Sequence[ObstacleBox],
    unknown_obstacles: Sequence[ObstacleBox],
    east_boundary_x_m: float = -3.0,
    edge_y_m: float = -11.0,
) -> PoseEvidence:
    footprint = geometry.footprint
    grid = geometry.grid
    half_length = footprint.half_length
    half_width = footprint.half_width

    inside = [
        cells[grid.index(ix, iy)]
        for ix, iy in grid.cell_indices_within(
            pose.x - half_length,
            pose.x + half_length,
            pose.y - half_length,
            pose.y + half_length,
        )
        if footprint_contains_point(
            cells[grid.index(ix, iy)].x,
            cells[grid.index(ix, iy)].y,
            pose.x,
            pose.y,
            pose.yaw_rad,
            half_length,
            half_width,
        )
    ]
    known_cells = sum(1 for cell in inside if cell.status == CLASS_KNOWN_OBSTACLE)
    unknown_cells = sum(1 for cell in inside if cell.status == CLASS_UNKNOWN)
    clear_cells = sum(
        1 for cell in inside if cell.status == CLASS_CLEAR_AT_TESTED_QUERY
    )

    min_known = None
    min_known_id = None
    for obstacle in known_obstacles:
        distance, _ = footprint_obstacle_clearance(
            pose.x, pose.y, pose.yaw_rad, footprint, obstacle.polygon
        )
        if min_known is None or distance < min_known:
            min_known = distance
            min_known_id = obstacle.object_id
    min_unknown = None
    min_unknown_id = None
    for obstacle in unknown_obstacles:
        distance, _ = footprint_obstacle_clearance(
            pose.x, pose.y, pose.yaw_rad, footprint, obstacle.polygon
        )
        if min_unknown is None or distance < min_unknown:
            min_unknown = distance
            min_unknown_id = obstacle.object_id

    corners = footprint.corners(pose.x, pose.y, pose.yaw_rad)
    inside_old = all(
        geometry.old_envelope.contains(px, py) for px, py in corners
    )
    crosses_east = any(px > east_boundary_x_m + _EPS for px, _ in corners)
    north_of_edge = any(py > edge_y_m + _EPS for _, py in corners)

    cause = None
    if min_known is not None and min_known + _EPS < geometry.clearance_m:
        status = CLASS_KNOWN_OBSTACLE
        cause = CAUSE_POSE_OBSTACLE_CLEARANCE
    elif known_cells:
        status = CLASS_KNOWN_OBSTACLE
        cause = CAUSE_BODY_HEIGHT_RAY_HIT
    elif min_unknown is not None and min_unknown + _EPS < geometry.clearance_m:
        status = CLASS_UNKNOWN
        cause = CAUSE_POSE_UNKNOWN_OBSTACLE
    elif unknown_cells:
        status = CLASS_UNKNOWN
        cause = CAUSE_ENVELOPE_UNCONFIRMED
    elif clear_cells and clear_cells == len(inside):
        status = CLASS_CLEAR_AT_TESTED_QUERY
    elif not inside:
        status = CLASS_UNKNOWN
        cause = CAUSE_NOT_TESTED
    else:
        status = CLASS_UNKNOWN
        cause = CAUSE_ENVELOPE_UNCONFIRMED

    return PoseEvidence(
        path_id=pose.path_id,
        pose_index=pose.pose_index,
        x=pose.x,
        y=pose.y,
        yaw_deg=pose.yaw_deg,
        status=status,
        cause=cause,
        cells_inside_footprint=len(inside),
        cells_known_obstacle=known_cells,
        cells_unknown=unknown_cells,
        cells_clear=clear_cells,
        min_known_clearance_m=min_known,
        min_known_obstacle_id=min_known_id,
        min_unknown_clearance_m=min_unknown,
        min_unknown_obstacle_id=min_unknown_id,
        inside_old_envelope=inside_old,
        crosses_east_visual_boundary=crosses_east,
        extended_north_of_edge=north_of_edge,
    )


def summarize_path_evidence(
    pose_evidence: Sequence[PoseEvidence],
    paths: Sequence[CorridorPath],
) -> dict:
    by_path: dict[str, list[PoseEvidence]] = {path.path_id: [] for path in paths}
    for item in pose_evidence:
        by_path[item.path_id].append(item)
    path_records = []
    for path in paths:
        items = by_path[path.path_id]
        count = len(items)
        statuses = {
            status: sum(1 for item in items if item.status == status)
            for status in (
                CLASS_KNOWN_OBSTACLE,
                CLASS_UNKNOWN,
                CLASS_CLEAR_AT_TESTED_QUERY,
            )
        }
        known = [item for item in items if item.status == CLASS_KNOWN_OBSTACLE]
        unknown = [item for item in items if item.status == CLASS_UNKNOWN]
        clear = [
            item for item in items if item.status == CLASS_CLEAR_AT_TESTED_QUERY
        ]
        min_known_item = min(
            (
                item
                for item in items
                if item.min_known_clearance_m is not None
            ),
            key=lambda item: item.min_known_clearance_m,
            default=None,
        )
        path_records.append(
            {
                "path_id": path.path_id,
                "pose_count": count,
                "status_counts": statuses,
                "known_obstacle_pose_count": len(known),
                "unknown_pose_count": len(unknown),
                "measured_clear_pose_count": len(clear),
                "unknown_pose_fraction": (
                    0.0 if not count else round(len(unknown) / count, 6)
                ),
                "min_known_obstacle_clearance_m": (
                    None
                    if min_known_item is None
                    else round(min_known_item.min_known_clearance_m, 6)
                ),
                "min_known_obstacle_id": (
                    None
                    if min_known_item is None
                    else min_known_item.min_known_obstacle_id
                ),
                "poses_outside_old_envelope": sum(
                    1 for item in items if not item.inside_old_envelope
                ),
                "poses_crossing_east_boundary": sum(
                    1 for item in items if item.crosses_east_visual_boundary
                ),
                "poses_extending_north_of_edge": sum(
                    1 for item in items if item.extended_north_of_edge
                ),
                "first_known_pose": None if not known else known[0].to_metadata(),
                "first_unknown_pose": None if not unknown else unknown[0].to_metadata(),
            }
        )
    return {
        "paths": path_records,
        "totals": {
            "pose_count": len(pose_evidence),
            "known_obstacle_poses": sum(
                1 for item in pose_evidence if item.status == CLASS_KNOWN_OBSTACLE
            ),
            "unknown_poses": sum(
                1 for item in pose_evidence if item.status == CLASS_UNKNOWN
            ),
            "measured_clear_poses": sum(
                1
                for item in pose_evidence
                if item.status == CLASS_CLEAR_AT_TESTED_QUERY
            ),
            "poses_outside_old_envelope": sum(
                1 for item in pose_evidence if not item.inside_old_envelope
            ),
            "poses_crossing_east_boundary": sum(
                1 for item in pose_evidence if item.crosses_east_visual_boundary
            ),
            "poses_extending_north_of_edge": sum(
                1 for item in pose_evidence if item.extended_north_of_edge
            ),
        },
    }


def coverage_vs_old_envelope(
    geometry: CorridorGeometry,
    cells: Mapping[int, CellEvidence],
) -> dict:
    """Report how much of the actual corridor was outside the old envelope."""

    grid = geometry.grid
    old = geometry.old_envelope
    footprint = geometry.footprint
    inside_old_cells = 0
    outside_old_cells = 0
    outside_old_required_cells = 0
    outside_old_required_status = {
        CLASS_KNOWN_OBSTACLE: 0,
        CLASS_UNKNOWN: 0,
        CLASS_CLEAR_AT_TESTED_QUERY: 0,
    }
    inside_old_required_status = {
        CLASS_KNOWN_OBSTACLE: 0,
        CLASS_UNKNOWN: 0,
        CLASS_CLEAR_AT_TESTED_QUERY: 0,
    }
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            cell = cells[grid.index(ix, iy)]
            if old.contains(cell.x, cell.y):
                inside_old_cells += 1
                if cell.in_required_corridor:
                    inside_old_required_status[cell.status] += 1
            else:
                outside_old_cells += 1
                if cell.in_required_corridor:
                    outside_old_required_cells += 1
                    outside_old_required_status[cell.status] += 1

    pose_records = []
    for pose in geometry.poses:
        corners = footprint.corners(pose.x, pose.y, pose.yaw_rad)
        total = len(corners)
        in_old = sum(1 for px, py in corners if old.contains(px, py))
        in_scan = sum(
            1
            for px, py in corners
            if not old.contains(px, py) and geometry.scan_region.contains(px, py)
        )
        unmeasured = total - in_old - in_scan
        if in_old == total:
            category = "FOOTPRINT_FULLY_INSIDE_OLD_ENVELOPE"
        elif in_old == 0:
            category = "FOOTPRINT_FULLY_OUTSIDE_OLD_ENVELOPE"
        else:
            category = "FOOTPRINT_PARTIALLY_OUTSIDE_OLD_ENVELOPE"
        pose_records.append(
            {
                "path_id": pose.path_id,
                "pose_index": pose.pose_index,
                "x_m": round(pose.x, 6),
                "y_m": round(pose.y, 6),
                "category": category,
                "corner_count": total,
                "corners_inside_old_envelope": in_old,
                "corners_outside_old_but_inside_scan_region": in_scan,
                "corners_outside_scan_region": unmeasured,
            }
        )

    categories = {
        name: sum(1 for item in pose_records if item["category"] == name)
        for name in (
            "FOOTPRINT_FULLY_INSIDE_OLD_ENVELOPE",
            "FOOTPRINT_PARTIALLY_OUTSIDE_OLD_ENVELOPE",
            "FOOTPRINT_FULLY_OUTSIDE_OLD_ENVELOPE",
        )
    }
    previously_outside = [
        item for item in pose_records if item["category"] != "FOOTPRINT_FULLY_INSIDE_OLD_ENVELOPE"
    ]
    fully_measured_new = sum(
        1
        for item in previously_outside
        if item["corners_outside_scan_region"] == 0
    )
    cell_area = grid.step_m * grid.step_m
    return {
        "old_envelope": old.to_metadata(),
        "scan_region": geometry.scan_region.to_metadata(),
        "required_footprint_region": geometry.required_region.to_metadata(),
        "pose_categories": categories,
        "pose_count": len(pose_records),
        "poses_fully_inside_old_envelope": categories[
            "FOOTPRINT_FULLY_INSIDE_OLD_ENVELOPE"
        ],
        "poses_with_any_part_outside_old_envelope": len(previously_outside),
        "poses_outside_old_envelope_now_fully_inside_scan_region": fully_measured_new,
        "poses_with_corners_still_outside_scan_region": sum(
            1 for item in previously_outside if item["corners_outside_scan_region"] > 0
        ),
        "grid_cells_inside_old_envelope": inside_old_cells,
        "grid_cells_outside_old_envelope": outside_old_cells,
        "grid_cells_outside_old_envelope_inside_required_corridor": (
            outside_old_required_cells
        ),
        "outside_old_envelope_required_cell_status_counts": {
            key: value for key, value in outside_old_required_status.items()
        },
        "inside_old_envelope_required_cell_status_counts": {
            key: value for key, value in inside_old_required_status.items()
        },
        "grid_cell_area_m2": round(cell_area, 6),
        "previously_outside_old_envelope_corridor_area_m2": round(
            outside_old_required_cells * cell_area, 6
        ),
        "pose_records": pose_records,
        "coverage_rule": (
            "corner-based; a pose counts as covered only when every footprint "
            "corner lies inside the scan region, and the cell classification "
            "is reported separately"
        ),
    }


def region_status_counts(
    geometry: CorridorGeometry,
    cells: Mapping[int, CellEvidence],
    *,
    region: Optional[Region] = None,
    required_only: bool = True,
) -> dict:
    grid = geometry.grid
    counts = {
        "cell_count": 0,
        CLASS_KNOWN_OBSTACLE: 0,
        CLASS_UNKNOWN: 0,
        CLASS_CLEAR_AT_TESTED_QUERY: 0,
    }
    causes: dict[str, int] = {}
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            cell = cells[grid.index(ix, iy)]
            if region is not None and not region.contains(cell.x, cell.y):
                continue
            if required_only and not cell.in_required_corridor:
                continue
            counts["cell_count"] += 1
            counts[cell.status] += 1
            if cell.status == CLASS_UNKNOWN:
                key = cell.cause or "UNKNOWN"
                causes[key] = causes.get(key, 0) + 1
    counts["unknown_causes"] = causes
    counts["cell_area_m2"] = round(
        counts["cell_count"] * grid.step_m * grid.step_m, 6
    )
    return counts


def unknown_ranges(
    geometry: CorridorGeometry,
    cells: Mapping[int, CellEvidence],
    *,
    required_only: bool = True,
) -> list[dict]:
    """Bounding boxes and counts of UNKNOWN cells grouped by cause."""

    groups: dict[Optional[str], list[CellEvidence]] = {}
    for cell in cells.values():
        if cell.status != CLASS_UNKNOWN:
            continue
        if required_only and not cell.in_required_corridor:
            continue
        groups.setdefault(cell.cause, []).append(cell)
    records = []
    for cause, items in sorted(groups.items(), key=lambda item: str(item[0])):
        xs = [item.x for item in items]
        ys = [item.y for item in items]
        records.append(
            {
                "cause": cause,
                "cell_count": len(items),
                "x_span_m": [round(min(xs), 6), round(max(xs), 6)],
                "y_span_m": [round(min(ys), 6), round(max(ys), 6)],
                "object_ids": sorted(
                    {
                        object_id
                        for item in items
                        for object_id in item.envelope_object_ids
                    }
                ),
                "scope": "required_corridor" if required_only else "scan_region",
            }
        )
    return records


def column_metadata(
    query_id: str,
    x: float,
    y: float,
    origin_z_m: float,
    endpoint_z_m: float,
    hits: Sequence[HitRecord],
    column: ColumnClass,
    error: Optional[str],
) -> dict:
    return {
        "query_id": query_id,
        "purpose": "vertical_column",
        "x_m": round(x, 6),
        "y_m": round(y, 6),
        "origin_m": [round(x, 6), round(y, 6), round(origin_z_m, 6)],
        "endpoint_m": [round(x, 6), round(y, 6), round(endpoint_z_m, 6)],
        "raw_hit_count": len(hits),
        "hits": [
            {
                "location_m": [round(v, 6) for v in hit.location],
                "label": hit.label,
                "label_repr": hit.label_repr,
                "at_query_origin": hit.at_query_origin,
                "candidate_object_ids": list(hit.candidate_object_ids),
                "attribution": hit.attribution,
            }
            for hit in hits
        ],
        "classification": column.to_metadata(),
        "error": error,
    }


def cell_metadata(cell: CellEvidence) -> dict:
    return cell.to_metadata()
