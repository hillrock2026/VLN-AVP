"""Runtime capture plan for an arbitrary target region.

The C01/C03 capture plan is a fixed north-strip manifest. This module builds
the same :class:`~vln.carla.north_w6_required_region_capture.CapturePlan`
structure for the **current target polygon** so the production read-only
ray-cast capture can run at a live task checkpoint:

* cells are generated over the target polygon plus a margin;
* ground/body heights and the vertical probe range are caller-measured values
  (the live runner derives them from the ego bounding box); nothing is
  defaulted;
* the capture itself and every classification rule stay in
  ``capture_required_region`` (no second perception path).

Nothing here imports CARLA or moves a vehicle.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Sequence, Tuple

from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.north_w6_required_region_capture import (
    CaptureCell,
    CapturePlan,
    CaptureResult,
    capture_required_region,
)
from vln.carla.parking_geometry import Footprint

__all__ = [
    "RUNTIME_CELL_ROLE",
    "TargetRegionSpec",
    "build_target_region_spec",
    "capture_target_region",
    "target_region_plan",
]

RUNTIME_CELL_ROLE = "RUNTIME_TARGET_REGION"

_VERTICAL_ABOVE_BODY_M = 2.30
_VERTICAL_BELOW_GROUND_M = 0.50
_BODY_LOWER_EPS_M = 0.005
_DEFAULT_RESOLUTION_M = 0.20
_DEFAULT_MARGIN_M = 1.00
_DEFAULT_SAMPLE_STEP_M = 0.10
_MAX_CELLS = 20000


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _polygon(value: object) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (tuple, list)) or len(value) < 4:
        raise ValueError("target polygon needs at least four points")
    points = []
    for index, point in enumerate(value):
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            raise ValueError(f"polygon[{index}] must be an (x, y) pair")
        points.append(
            (_finite(point[0], f"polygon[{index}].x"), _finite(point[1], f"polygon[{index}].y"))
        )
    return tuple(points)


@dataclass(frozen=True)
class TargetRegionSpec:
    """Measured inputs for one runtime target-region capture."""

    scene_id: str
    target_polygon: tuple[tuple[float, float], ...]
    ground_top_m: float
    body_bottom_m: float
    body_top_m: float
    footprint: Footprint
    resolution_m: float = _DEFAULT_RESOLUTION_M
    margin_m: float = _DEFAULT_MARGIN_M
    sample_step_m: float = _DEFAULT_SAMPLE_STEP_M
    obstacle_boxes: Tuple[Any, ...] = ()

    def __post_init__(self) -> None:
        if type(self.scene_id) is not str or not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")
        object.__setattr__(self, "target_polygon", _polygon(self.target_polygon))
        ground = _finite(self.ground_top_m, "ground_top_m")
        bottom = _finite(self.body_bottom_m, "body_bottom_m")
        top = _finite(self.body_top_m, "body_top_m")
        if not bottom < top:
            raise ValueError("body_bottom_m must be below body_top_m")
        object.__setattr__(self, "ground_top_m", ground)
        object.__setattr__(self, "body_bottom_m", bottom)
        object.__setattr__(self, "body_top_m", top)
        if _finite(self.resolution_m, "resolution_m") <= 0.0:
            raise ValueError("resolution_m must be positive")
        if _finite(self.margin_m, "margin_m") < 0.0:
            raise ValueError("margin_m must be non-negative")
        if _finite(self.sample_step_m, "sample_step_m") <= 0.0:
            raise ValueError("sample_step_m must be positive")
        if not isinstance(self.footprint, Footprint):
            raise ValueError("footprint must be a Footprint")

    @property
    def effective_body_lower_m(self) -> float:
        return max(self.body_bottom_m, self.ground_top_m + _BODY_LOWER_EPS_M)

    @property
    def vertical_origin_z_m(self) -> float:
        return self.body_top_m + _VERTICAL_ABOVE_BODY_M

    @property
    def vertical_endpoint_z_m(self) -> float:
        return self.ground_top_m - _VERTICAL_BELOW_GROUND_M

    @property
    def object_select_z_range_m(self) -> tuple[float, float]:
        """Environment-object selection band around the measured body."""

        return (self.ground_top_m - 0.60, self.body_top_m + 2.50)

    @property
    def targeted_probe_z_m(self) -> float:
        return 0.5 * (self.effective_body_lower_m + self.body_top_m)

    @property
    def ground_probe_z_m(self) -> tuple[float, float]:
        """Measured downward probe range (ground +1.10 m to ground -0.30 m)."""

        return (self.ground_top_m + 1.10, self.ground_top_m - 0.30)

    @property
    def ground_hit_band_m(self) -> tuple[float, float]:
        """Measured ground acceptance band (derived from the measured floor)."""

        return (self.ground_top_m - 0.50, self.ground_top_m + 0.05)

    @property
    def horizontal_heights_m(self) -> tuple[float, ...]:
        low = self.effective_body_lower_m + 0.01
        high = self.body_top_m
        if high <= low:
            return (low,)
        return tuple(
            round(low + (high - low) * fraction, 6)
            for fraction in (0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0)
        )

    def bounds_m(self) -> tuple[float, float, float, float]:
        xs = [point[0] for point in self.target_polygon]
        ys = [point[1] for point in self.target_polygon]
        return (
            min(xs) - self.margin_m,
            max(xs) + self.margin_m,
            min(ys) - self.margin_m,
            max(ys) + self.margin_m,
        )

    def grid_shape(self) -> tuple[tuple[float, float], int, int]:
        x_min, x_max, y_min, y_max = self.bounds_m()
        # Floating-point span division can land just below an integer (for
        # example 14.4 / 0.4 == 35.99999999999999) and silently drop a
        # requested boundary column. Tolerance keeps grid centres that lie on
        # the requested bound without changing the cell lattice.
        nx = int(
            math.floor((x_max - x_min) / self.resolution_m + 1e-9)
        ) + 1
        ny = int(
            math.floor((y_max - y_min) / self.resolution_m + 1e-9)
        ) + 1
        if nx * ny > _MAX_CELLS:
            raise ValueError(
                f"target region is too large for one capture: {nx * ny} cells"
            )
        return (x_min, y_min), nx, ny

    def capture_cells(self) -> tuple[CaptureCell, ...]:
        (x_min, y_min), nx, ny = self.grid_shape()
        cells = []
        for iy in range(ny):
            for ix in range(nx):
                cells.append(
                    CaptureCell(
                        ix=ix,
                        iy=iy,
                        x=x_min + ix * self.resolution_m,
                        y=y_min + iy * self.resolution_m,
                        role=RUNTIME_CELL_ROLE,
                        status_before="UNKNOWN",
                        region_id=self.scene_id,
                    )
                )
        return tuple(cells)

    def grid_template(self) -> CellGrid:
        (x_min, y_min), nx, ny = self.grid_shape()
        return CellGrid(
            origin_x=x_min,
            origin_y=y_min,
            step_m=self.resolution_m,
            nx=nx,
            ny=ny,
            statuses=("UNKNOWN",) * (nx * ny),
        )

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "target_polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.target_polygon
            ],
            "bounds_m": [round(v, 6) for v in self.bounds_m()],
            "resolution_m": self.resolution_m,
            "margin_m": self.margin_m,
            "ground_top_m": round(self.ground_top_m, 6),
            "body_band_m": [
                round(self.body_bottom_m, 6),
                round(self.body_top_m, 6),
            ],
            "effective_body_lower_m": round(self.effective_body_lower_m, 6),
            "vertical_probe_m": [
                round(self.vertical_origin_z_m, 6),
                round(self.vertical_endpoint_z_m, 6),
            ],
            "horizontal_heights_m": [
                round(v, 6) for v in self.horizontal_heights_m
            ],
            "footprint": self.footprint.to_metadata(),
        }


def build_target_region_spec(
    target_polygon: Sequence[Sequence[float]],
    *,
    scene_id: str,
    ground_top_m: float,
    body_bottom_m: float,
    body_top_m: float,
    footprint: Footprint,
    resolution_m: float = _DEFAULT_RESOLUTION_M,
    margin_m: float = _DEFAULT_MARGIN_M,
    sample_step_m: float = _DEFAULT_SAMPLE_STEP_M,
    obstacle_boxes: Sequence[Any] = (),
) -> TargetRegionSpec:
    return TargetRegionSpec(
        scene_id=scene_id,
        target_polygon=tuple(
            (float(point[0]), float(point[1])) for point in target_polygon
        ),
        ground_top_m=ground_top_m,
        body_bottom_m=body_bottom_m,
        body_top_m=body_top_m,
        footprint=footprint,
        resolution_m=resolution_m,
        margin_m=margin_m,
        sample_step_m=sample_step_m,
        obstacle_boxes=tuple(obstacle_boxes),
    )


def target_region_plan(spec: TargetRegionSpec) -> CapturePlan:
    """Build the production ``CapturePlan`` for the target region."""

    if not isinstance(spec, TargetRegionSpec):
        raise TypeError("spec must be a TargetRegionSpec")
    payload = json.dumps(spec.to_metadata(), sort_keys=True).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    (x_min, y_min), _, _ = spec.grid_shape()
    return CapturePlan(
        manifest_path=Path(f"<runtime-target-region:{spec.scene_id}>"),
        manifest={
            "kind": "runtime_target_region",
            "scene_id": spec.scene_id,
            "target_polygon": [list(point) for point in spec.target_polygon],
        },
        manifest_sha256=digest,
        geometry_digest=digest,
        cells=spec.capture_cells(),
        clear_halo_cells=(),
        grid_origin_m=(x_min, y_min),
        resolution_m=spec.resolution_m,
        footprint=spec.footprint,
        sample_step_m=spec.sample_step_m,
        ground_top_m=spec.ground_top_m,
        body_bottom_m=spec.body_bottom_m,
        body_top_m=spec.body_top_m,
        effective_body_lower_m=spec.effective_body_lower_m,
        vertical_origin_z_m=spec.vertical_origin_z_m,
        vertical_endpoint_z_m=spec.vertical_endpoint_z_m,
        horizontal_heights_m=spec.horizontal_heights_m,
        obstacle_boxes=tuple(spec.obstacle_boxes),
        source_paths={},
        source_hashes={"target_region_spec": digest},
        manifest_input_hashes={},
    )


def capture_target_region(
    spec: TargetRegionSpec,
    world: Any,
    carla_module: Any,
    *,
    run_id: str,
    timestamp_utc: str,
    max_cells: Optional[int] = None,
    dynamic_identity_evidence: Any = None,
    ego_actor_id: Optional[int] = None,
) -> CaptureResult:
    """Run the production read-only capture over the target region."""

    low, high = spec.ground_hit_band_m
    probe_origin, probe_endpoint = spec.ground_probe_z_m
    return capture_required_region(
        target_region_plan(spec),
        world,
        carla_module,
        run_id=run_id,
        timestamp_utc=timestamp_utc,
        max_cells=max_cells,
        ground_hit_min_z_m=low,
        ground_hit_max_z_m=high,
        ground_probe_origin_z_m=probe_origin,
        ground_probe_endpoint_z_m=probe_endpoint,
        object_select_z_range_m=spec.object_select_z_range_m,
        targeted_probe_z_m=spec.targeted_probe_z_m,
        dynamic_identity_evidence=dynamic_identity_evidence,
        ego_actor_id=ego_actor_id,
    )