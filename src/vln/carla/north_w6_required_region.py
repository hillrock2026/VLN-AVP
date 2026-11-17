"""Offline required-region inventory for the w6 Connector candidates.

CAP-12-03-07-03-03-03B produced 75 analytic, forward-only candidates from the
measured w6 start to the bay-centre tolerance poses. All of them were UNKNOWN
because their footprints leave the 0.20 m cell evidence measured by
CAP-12-03-07-03-03-03A.

This module turns those candidates into a capture plan. For every candidate it
samples the existing analytic primitives with the existing sampling rule,
places the full ``Footprint`` polygon at every pose, and records every 0.20 m
cell square that intersects the polygon. The union over all candidates is the
required region. Cells whose status is not
``KNOWN_CLEAR_AT_TESTED_QUERY`` are missing, including cells outside the
measured grid: untested space is never treated as clear.

The module also derives the 4-neighbour halo, separates halo cells that are
already clear from halo cells that still need a measured query, and keeps the
candidate-to-cell association. It is offline only: no CARLA import, no vehicle
motion, no model call, no Agent-Kernel or production planner change.
"""

from __future__ import annotations

import hashlib
import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping, Optional, Sequence

from vln.carla.north_w6_connector_search import (
    CellGrid,
    PathCandidate,
    Pose2D,
    Primitive,
    STATUS_CLEAR,
    STATUS_KNOWN,
    _convex_rectangles_intersect,
    load_cell_grid,
    sample_primitives,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_verdict import PARKING_FOOTPRINT

__all__ = [
    "TASK_ID",
    "SCHEMA_VERSION",
    "MANIFEST_SCHEMA_VERSION",
    "DEFAULT_CORRIDOR_EVIDENCE_DIR",
    "DEFAULT_SEARCH_EVIDENCE_DIR",
    "STATUS_OUTSIDE_MEASURED_GRID",
    "Cell",
    "EvidenceError",
    "EvidenceFormatError",
    "EvidenceHashMismatch",
    "CandidateCellAssociation",
    "RequiredRegionInventory",
    "MissingRegion",
    "HaloInventory",
    "InventoryInputs",
    "cell_id",
    "cell_status",
    "cell_coordinates",
    "candidate_cell_associations",
    "required_cells_from_candidates",
    "missing_cells",
    "connected_missing_regions",
    "build_halo_cells",
    "summarize_required_region",
    "geometry_digest",
    "load_candidates",
    "load_inventory_inputs",
    "verify_evidence_hashes",
    "sha256_file",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CORRIDOR_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-03a" / "run-01"
)
DEFAULT_SEARCH_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-03b" / "run-01"
)

TASK_ID = "CAP-12-03-07-03-03-03C-01"
SCHEMA_VERSION = "1"
MANIFEST_SCHEMA_VERSION = "cap-12-03-07-03-03-03c-01/1"

STATUS_OUTSIDE_MEASURED_GRID = "UNKNOWN_OUTSIDE_MEASURED_GRID"

Cell = tuple[int, int]

_EPS = 1e-9
_GRID_EPS = 1e-9
_PRIMITIVE_JOINT_TOLERANCE_M = 2e-6
_ARC_LENGTH_TOLERANCE_M = 1e-6


class EvidenceError(RuntimeError):
    """Base class for explicit evidence failures."""


class EvidenceFormatError(EvidenceError):
    """The evidence exists but is not in the expected format."""


class EvidenceHashMismatch(EvidenceError):
    """An input evidence file does not match an expected SHA256."""


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _relative_key(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def cell_id(ix: int, iy: int) -> str:
    return f"x{ix}_y{iy}"


def cell_status(cells: CellGrid, ix: int, iy: int) -> str:
    if 0 <= ix < cells.nx and 0 <= iy < cells.ny:
        return cells.status(ix, iy)
    return STATUS_OUTSIDE_MEASURED_GRID


def cell_coordinates(cells: CellGrid, ix: int, iy: int) -> tuple[float, float]:
    return (
        round(cells.origin_x + cells.step_m * ix, 6),
        round(cells.origin_y + cells.step_m * iy, 6),
    )


def _cell_square(cells: CellGrid, ix: int, iy: int) -> tuple[tuple[float, float], ...]:
    center_x, center_y = cells.center(ix, iy)
    half = 0.5 * cells.step_m
    return (
        (center_x - half, center_y - half),
        (center_x + half, center_y - half),
        (center_x + half, center_y + half),
        (center_x - half, center_y + half),
    )


def _intersected_cells(
    footprint: Footprint,
    cells: CellGrid,
    x: float,
    y: float,
    yaw_rad: float,
) -> frozenset[Cell]:
    """Return every cell square intersecting the full footprint polygon."""

    corners = footprint.corners(x, y, yaw_rad)
    half = 0.5 * cells.step_m
    x_min = min(point[0] for point in corners)
    x_max = max(point[0] for point in corners)
    y_min = min(point[1] for point in corners)
    y_max = max(point[1] for point in corners)

    ix0 = math.ceil(
        (x_min - half - cells.origin_x) / cells.step_m - _GRID_EPS
    )
    ix1 = math.floor(
        (x_max + half - cells.origin_x) / cells.step_m + _GRID_EPS
    )
    iy0 = math.ceil(
        (y_min - half - cells.origin_y) / cells.step_m - _GRID_EPS
    )
    iy1 = math.floor(
        (y_max + half - cells.origin_y) / cells.step_m + _GRID_EPS
    )
    if ix0 > ix1 or iy0 > iy1:
        return frozenset()

    axes = (
        (1.0, 0.0),
        (0.0, 1.0),
        (math.cos(yaw_rad), math.sin(yaw_rad)),
        (-math.sin(yaw_rad), math.cos(yaw_rad)),
    )
    found: set[Cell] = set()
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            if _convex_rectangles_intersect(
                _cell_square(cells, ix, iy), corners, axes
            ):
                found.add((ix, iy))
    return frozenset(found)


def _footprint_outside_grid(
    footprint: Footprint, cells: CellGrid, x: float, y: float, yaw_rad: float
) -> bool:
    x0, x1, y0, y1 = cells.coverage_bounds
    return any(
        px < x0 - _EPS or px > x1 + _EPS or py < y0 - _EPS or py > y1 + _EPS
        for px, py in footprint.corners(x, y, yaw_rad)
    )


@dataclass(frozen=True)
class CandidateCellAssociation:
    candidate_id: str
    endpoint_id: str
    family: str
    target: Pose2D
    path_length_m: float
    cells: frozenset[Cell]
    sampled_pose_count: int
    footprint_outside_grid_pose_count: int

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "family": self.family,
            "endpoint_id": self.endpoint_id,
            "target": self.target.to_metadata(),
            "path_length_m": round(self.path_length_m, 6),
            "sampled_pose_count": self.sampled_pose_count,
            "required_cell_count": len(self.cells),
            "footprint_outside_grid_pose_count": (
                self.footprint_outside_grid_pose_count
            ),
        }


@dataclass(frozen=True)
class RequiredRegionInventory:
    cells: frozenset[Cell]
    associations: Mapping[str, CandidateCellAssociation]
    cell_candidates: Mapping[Cell, tuple[str, ...]]
    sample_step_m: float

    @property
    def candidate_ids(self) -> tuple[str, ...]:
        return tuple(self.associations)

    def candidates_for_cell(self, cell: Cell) -> tuple[str, ...]:
        return self.cell_candidates.get(cell, ())

    def outside_grid_pose_count(self) -> int:
        return sum(
            item.footprint_outside_grid_pose_count
            for item in self.associations.values()
        )


def candidate_cell_associations(
    candidates: Sequence[PathCandidate],
    footprint: Footprint,
    cells: CellGrid,
    *,
    sample_step_m: float = 0.10,
) -> dict[str, CandidateCellAssociation]:
    if not math.isfinite(sample_step_m) or sample_step_m <= 0.0:
        raise ValueError("sample_step_m must be a positive finite number")
    associations: dict[str, CandidateCellAssociation] = {}
    for candidate in candidates:
        if candidate.candidate_id in associations:
            raise ValueError(f"duplicate candidate id {candidate.candidate_id!r}")
        poses = sample_primitives(candidate.primitives, sample_step_m)
        found: set[Cell] = set()
        outside = 0
        for pose in poses:
            found.update(
                _intersected_cells(
                    footprint, cells, pose.x, pose.y, pose.yaw_rad
                )
            )
            if _footprint_outside_grid(
                footprint, cells, pose.x, pose.y, pose.yaw_rad
            ):
                outside += 1
        associations[candidate.candidate_id] = CandidateCellAssociation(
            candidate_id=candidate.candidate_id,
            endpoint_id=candidate.endpoint_id,
            family=candidate.family,
            target=candidate.target,
            path_length_m=candidate.path_length_m,
            cells=frozenset(found),
            sampled_pose_count=len(poses),
            footprint_outside_grid_pose_count=outside,
        )
    return associations


def required_cells_from_candidates(
    candidates: Sequence[PathCandidate],
    footprint: Footprint,
    cells: CellGrid,
    *,
    sample_step_m: float = 0.10,
) -> RequiredRegionInventory:
    associations = candidate_cell_associations(
        candidates, footprint, cells, sample_step_m=sample_step_m
    )
    union: set[Cell] = set()
    reverse: dict[Cell, list[str]] = defaultdict(list)
    for candidate_id, association in associations.items():
        union.update(association.cells)
        for cell in association.cells:
            reverse[cell].append(candidate_id)
    cell_candidates = {
        cell: tuple(sorted(ids))
        for cell, ids in sorted(
            reverse.items(), key=lambda item: (item[0][1], item[0][0])
        )
    }
    return RequiredRegionInventory(
        cells=frozenset(union),
        associations=associations,
        cell_candidates=cell_candidates,
        sample_step_m=sample_step_m,
    )


def missing_cells(
    required_cells: Iterable[Cell], cells: CellGrid
) -> frozenset[Cell]:
    """Cells without a measured-clear status, including outside the grid."""

    return frozenset(
        cell
        for cell in required_cells
        if cell_status(cells, cell[0], cell[1]) != STATUS_CLEAR
    )


@dataclass(frozen=True)
class MissingRegion:
    region_id: str
    cells: tuple[Cell, ...]
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    ix_span: tuple[int, int]
    iy_span: tuple[int, int]
    area_m2: float

    def to_metadata(self) -> dict:
        return {
            "region_id": self.region_id,
            "cell_count": len(self.cells),
            "x_span_m": [round(value, 6) for value in self.x_span_m],
            "y_span_m": [round(value, 6) for value in self.y_span_m],
            "ix_span": list(self.ix_span),
            "iy_span": list(self.iy_span),
            "area_m2": round(self.area_m2, 6),
            "cell_ids": [cell_id(ix, iy) for ix, iy in self.cells],
        }


def connected_missing_regions(
    missing: Iterable[Cell], cells: CellGrid
) -> tuple[MissingRegion, ...]:
    """4-connected components, ordered row-major by their first cell."""

    remaining = set(missing)
    components: list[list[Cell]] = []
    while remaining:
        seed = min(remaining, key=lambda item: (item[1], item[0]))
        remaining.remove(seed)
        stack = [seed]
        component: list[Cell] = []
        while stack:
            current = stack.pop()
            component.append(current)
            ix, iy = current
            for neighbour in (
                (ix + 1, iy),
                (ix - 1, iy),
                (ix, iy + 1),
                (ix, iy - 1),
            ):
                if neighbour in remaining:
                    remaining.remove(neighbour)
                    stack.append(neighbour)
        component.sort(key=lambda item: (item[1], item[0]))
        components.append(component)
    components.sort(key=lambda item: (item[0][1], item[0][0]))

    records: list[MissingRegion] = []
    area_per_cell = cells.step_m * cells.step_m
    for index, component in enumerate(components):
        xs = [cell_coordinates(cells, ix, iy)[0] for ix, iy in component]
        ys = [cell_coordinates(cells, ix, iy)[1] for ix, iy in component]
        records.append(
            MissingRegion(
                region_id=f"missing_region_{index:03d}",
                cells=tuple(component),
                x_span_m=(min(xs), max(xs)),
                y_span_m=(min(ys), max(ys)),
                ix_span=(
                    min(cell[0] for cell in component),
                    max(cell[0] for cell in component),
                ),
                iy_span=(
                    min(cell[1] for cell in component),
                    max(cell[1] for cell in component),
                ),
                area_m2=len(component) * area_per_cell,
            )
        )
    return tuple(records)


@dataclass(frozen=True)
class HaloInventory:
    halo_cells: frozenset[Cell]
    known_clear_cells: frozenset[Cell]
    known_obstacle_cells: frozenset[Cell]
    not_measured_cells: frozenset[Cell]
    required_halo_cells: frozenset[Cell]
    new_capture_cells: frozenset[Cell]
    capture_cells: frozenset[Cell]

    def to_metadata(self) -> dict:
        return {
            "halo_cell_count": len(self.halo_cells),
            "known_clear_halo_cell_count": len(self.known_clear_cells),
            "known_obstacle_halo_cell_count": len(self.known_obstacle_cells),
            "not_measured_halo_cell_count": len(self.not_measured_cells),
            "halo_cells_inside_required_region": len(self.required_halo_cells),
            "new_capture_halo_cell_count": len(self.new_capture_cells),
            "total_capture_cell_count": len(self.capture_cells),
        }


def build_halo_cells(
    missing: Iterable[Cell],
    cells: CellGrid,
    *,
    required_cells: Iterable[Cell] = (),
) -> HaloInventory:
    """4-neighbour halo around missing cells.

    Halo cells that are already ``KNOWN_CLEAR_AT_TESTED_QUERY`` are reported
    separately and are never added to the new capture count. Missing cells are
    not repeated in the halo.
    """

    missing_set = frozenset(missing)
    required_set = frozenset(required_cells)
    halo: set[Cell] = set()
    for ix, iy in missing_set:
        for neighbour in (
            (ix + 1, iy),
            (ix - 1, iy),
            (ix, iy + 1),
            (ix, iy - 1),
        ):
            if neighbour not in missing_set:
                halo.add(neighbour)

    known_clear: set[Cell] = set()
    known_obstacle: set[Cell] = set()
    not_measured: set[Cell] = set()
    for ix, iy in halo:
        status = cell_status(cells, ix, iy)
        if status == STATUS_CLEAR:
            known_clear.add((ix, iy))
        elif status == STATUS_KNOWN:
            known_obstacle.add((ix, iy))
        else:
            not_measured.add((ix, iy))

    new_capture = frozenset(not_measured)
    return HaloInventory(
        halo_cells=frozenset(halo),
        known_clear_cells=frozenset(known_clear),
        known_obstacle_cells=frozenset(known_obstacle),
        not_measured_cells=frozenset(not_measured),
        required_halo_cells=frozenset(halo & required_set),
        new_capture_cells=new_capture,
        capture_cells=frozenset(missing_set | new_capture),
    )


def _status_counts(cells: Iterable[Cell], grid: CellGrid) -> dict[str, int]:
    counts: dict[str, int] = {}
    for ix, iy in cells:
        status = cell_status(grid, ix, iy)
        counts[status] = counts.get(status, 0) + 1
    return dict(sorted(counts.items()))


def summarize_required_region(
    inventory: RequiredRegionInventory,
    missing: Iterable[Cell],
    halo: HaloInventory,
    cells: CellGrid,
    *,
    exact_center_candidate_id: Optional[str] = None,
    exact_center_missing_cells: Iterable[Cell] = (),
    missing_regions: Optional[Sequence[MissingRegion]] = None,
) -> dict:
    missing_set = frozenset(missing)
    clear_cells = frozenset(
        cell
        for cell in inventory.cells
        if cell_status(cells, cell[0], cell[1]) == STATUS_CLEAR
    )
    if missing_set & clear_cells:
        raise ValueError("a cell cannot be both missing and known clear")
    if missing_set | clear_cells != inventory.cells:
        raise ValueError("missing and clear cells must partition the required region")

    if missing_regions is None:
        missing_regions = connected_missing_regions(missing_set, cells)

    area_per_cell = cells.step_m * cells.step_m
    exact_missing = frozenset(exact_center_missing_cells)
    if exact_missing and not exact_missing <= missing_set:
        raise ValueError("exact-centre missing cells must be a subset of missing cells")
    exact_candidate = None
    if exact_center_candidate_id is not None:
        exact_candidate = inventory.associations.get(exact_center_candidate_id)

    sampled_poses = sum(
        item.sampled_pose_count for item in inventory.associations.values()
    )
    outside_poses = inventory.outside_grid_pose_count()

    return {
        "candidate_count": len(inventory.associations),
        "candidate_ids": list(inventory.associations),
        "total_sampled_pose_count": sampled_poses,
        "total_footprint_outside_grid_pose_count": outside_poses,
        "candidates_with_outside_grid_footprint_poses": sum(
            1
            for item in inventory.associations.values()
            if item.footprint_outside_grid_pose_count
        ),
        "required_cell_count": len(inventory.cells),
        "required_area_m2": round(len(inventory.cells) * area_per_cell, 6),
        "known_clear_cell_count": len(clear_cells),
        "known_clear_area_m2": round(len(clear_cells) * area_per_cell, 6),
        "missing_cell_count": len(missing_set),
        "missing_area_m2": round(len(missing_set) * area_per_cell, 6),
        "missing_status_counts": _status_counts(missing_set, cells),
        "missing_cell_definition": (
            "required cells whose measured status is not exactly "
            "KNOWN_CLEAR_AT_TESTED_QUERY, including cells outside the measured grid"
        ),
        "missing_fraction": (
            0.0
            if not inventory.cells
            else round(len(missing_set) / len(inventory.cells), 9)
        ),
        "connected_missing_region_count": len(missing_regions),
        "missing_regions": [region.to_metadata() for region in missing_regions],
        "exact_center_candidate_id": exact_center_candidate_id,
        "exact_center_missing_cell_definition": (
            "missing cells required by the candidate named exact_center_unknown "
            "in the input evidence"
        ),
        "exact_center_candidate_required_cell_count": (
            None if exact_candidate is None else len(exact_candidate.cells)
        ),
        "exact_center_missing_cell_count": (
            None if exact_candidate is None else len(exact_missing)
        ),
        "halo": halo.to_metadata(),
        "halo_definition": (
            "4-neighbour cells around missing cells, excluding missing cells; "
            "known-clear halo cells are not counted as new capture cells"
        ),
        "halo_cell_count": len(halo.halo_cells),
        "halo_known_clear_cell_count": len(halo.known_clear_cells),
        "halo_not_previously_measured_cell_count": len(halo.not_measured_cells),
        "new_capture_cell_count": len(halo.new_capture_cells),
        "total_capture_cell_count": len(halo.capture_cells),
        "total_capture_area_m2": round(
            len(halo.capture_cells) * area_per_cell, 6
        ),
        "grid": cells.to_metadata(),
        "sampling": {
            "sample_step_m": inventory.sample_step_m,
            "method": "existing sample_primitives analytic pose sampling",
            "pose_rule": (
                "each primitive is split into ceil(length/step) equal intervals; "
                "candidate joint poses are kept"
            ),
        },
    }


def geometry_digest(
    required_cells: Iterable[Cell],
    missing: Iterable[Cell],
    capture_cells: Iterable[Cell],
    cells: CellGrid,
) -> str:
    payload = {
        "grid": {
            "origin_xy_m": [round(cells.origin_x, 6), round(cells.origin_y, 6)],
            "step_m": round(cells.step_m, 6),
            "nx": cells.nx,
            "ny": cells.ny,
        },
        "required_cells": sorted(
            [list(cell) for cell in required_cells], key=lambda item: (item[1], item[0])
        ),
        "missing_cells": sorted(
            [list(cell) for cell in missing], key=lambda item: (item[1], item[0])
        ),
        "capture_cells": sorted(
            [list(cell) for cell in capture_cells],
            key=lambda item: (item[1], item[0]),
        ),
    }
    encoded = json.dumps(
        payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True
    )
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class InventoryInputs:
    candidates: tuple[PathCandidate, ...]
    cells: CellGrid
    footprint: Footprint
    sample_step_m: float
    exact_center_candidate_id: Optional[str]
    source_paths: Mapping[str, Path]
    source_hashes: Mapping[str, str]

    def to_metadata(self) -> dict:
        return {
            "candidate_count": len(self.candidates),
            "footprint": self.footprint.to_metadata(),
            "sampling": {
                "sample_step_m": self.sample_step_m,
                "method": "existing sample_primitives analytic pose sampling",
            },
            "exact_center_candidate_id": self.exact_center_candidate_id,
            "grid": self.cells.to_metadata(),
            "input_evidence": [
                {
                    "path": key,
                    "sha256": self.source_hashes[key],
                    "bytes": self.source_paths[key].stat().st_size,
                }
                for key in sorted(self.source_hashes)
            ],
        }


def verify_evidence_hashes(
    actual: Mapping[str, str], expected: Optional[Mapping[str, str]]
) -> None:
    if expected is None:
        return
    actual_keys = set(actual)
    expected_keys = set(expected)
    if actual_keys != expected_keys:
        missing = sorted(actual_keys - expected_keys)
        extra = sorted(expected_keys - actual_keys)
        raise EvidenceHashMismatch(
            "input evidence set does not match the expected manifest: "
            f"missing_expected={missing} unexpected_expected={extra}"
        )
    for key in sorted(actual):
        if str(actual[key]).lower() != str(expected[key]).lower():
            raise EvidenceHashMismatch(
                f"input evidence hash mismatch for {key}: "
                f"expected={expected[key]} actual={actual[key]}"
            )


def load_candidates(path: str | Path) -> tuple[PathCandidate, ...]:
    evidence_path = Path(path)
    payload = json.loads(evidence_path.read_text(encoding="utf-8"))
    raw = payload.get("candidates")
    if not isinstance(raw, list) or not raw:
        raise EvidenceFormatError(f"{evidence_path} has no candidates")
    declared = payload.get("candidate_count")
    if declared is not None and int(declared) != len(raw):
        raise EvidenceFormatError(
            f"{evidence_path} declares {declared} candidates but contains {len(raw)}"
        )

    candidates: list[PathCandidate] = []
    seen: set[str] = set()
    for item in raw:
        candidate_id = str(item.get("candidate_id"))
        if candidate_id in seen:
            raise EvidenceFormatError(f"duplicate candidate id {candidate_id!r}")
        seen.add(candidate_id)
        raw_primitives = item.get("primitives")
        if not isinstance(raw_primitives, list) or not raw_primitives:
            raise EvidenceFormatError(
                f"candidate {candidate_id!r} has no primitives"
            )
        primitives: list[Primitive] = []
        for primitive in raw_primitives:
            start = primitive.get("start", {})
            end = primitive.get("end", {})
            start_pose = Pose2D(
                float(start["x_m"]),
                float(start["y_m"]),
                math.radians(float(start["yaw_deg"])),
            )
            end_pose = Pose2D(
                float(end["x_m"]),
                float(end["y_m"]),
                math.radians(float(end["yaw_deg"])),
            )
            kind = str(primitive.get("kind"))
            if kind == "LINE":
                if primitive.get("radius_m") is not None:
                    raise EvidenceFormatError("a LINE primitive has a radius")
                if abs(float(primitive.get("delta_psi_deg", 0.0))) > _EPS:
                    raise EvidenceFormatError("a LINE primitive changes heading")
                primitives.append(
                    Primitive(
                        kind="LINE",
                        start=start_pose,
                        end=end_pose,
                        length_m=float(primitive["length_m"]),
                        signed_curvature_1pm=0.0,
                        radius_m=None,
                        delta_psi_rad=0.0,
                    )
                )
                continue
            if kind != "ARC":
                raise EvidenceFormatError(f"unknown primitive kind {kind!r}")
            radius = float(primitive["radius_m"])
            delta = math.radians(float(primitive["delta_psi_deg"]))
            analytic_length = abs(delta) * radius
            recorded_length = float(primitive["length_m"])
            if abs(analytic_length - recorded_length) > _ARC_LENGTH_TOLERANCE_M:
                raise EvidenceFormatError(
                    f"candidate {candidate_id!r} arc length {recorded_length} "
                    f"does not match radius*angle {analytic_length}"
                )
            primitives.append(
                Primitive(
                    kind="ARC",
                    start=start_pose,
                    end=end_pose,
                    length_m=analytic_length,
                    signed_curvature_1pm=math.copysign(1.0 / radius, delta),
                    radius_m=radius,
                    delta_psi_rad=delta,
                )
            )
        for previous, current in zip(primitives, primitives[1:]):
            if math.dist(
                (previous.end.x, previous.end.y),
                (current.start.x, current.start.y),
            ) > _PRIMITIVE_JOINT_TOLERANCE_M:
                raise EvidenceFormatError(
                    f"candidate {candidate_id!r} has a position discontinuity"
                )
            if abs(
                math.remainder(
                    previous.end.yaw_rad - current.start.yaw_rad, 2.0 * math.pi
                )
            ) > _PRIMITIVE_JOINT_TOLERANCE_M:
                raise EvidenceFormatError(
                    f"candidate {candidate_id!r} has a heading discontinuity"
                )

        target = item.get("target", {})
        candidates.append(
            PathCandidate(
                candidate_id=candidate_id,
                family=str(item.get("family")),
                endpoint_id=str(item.get("endpoint_id")),
                target=Pose2D(
                    float(target["x_m"]),
                    float(target["y_m"]),
                    math.radians(float(target["yaw_deg"])),
                ),
                primitives=tuple(primitives),
            )
        )
    return tuple(candidates)


def _expected_hashes_from_manifest(path: Path) -> dict[str, str]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    evidence = payload.get("input_evidence")
    if not isinstance(evidence, list):
        raise EvidenceFormatError(
            f"{path} does not contain an input_evidence list"
        )
    hashes: dict[str, str] = {}
    for item in evidence:
        hashes[str(item["path"])] = str(item["sha256"])
    return hashes


def load_inventory_inputs(
    corridor_evidence_dir: str | Path = DEFAULT_CORRIDOR_EVIDENCE_DIR,
    search_evidence_dir: str | Path = DEFAULT_SEARCH_EVIDENCE_DIR,
    *,
    expected_hashes: Optional[Mapping[str, str]] = None,
    expected_manifest: Optional[str | Path] = None,
) -> InventoryInputs:
    if expected_hashes is not None and expected_manifest is not None:
        raise ValueError("pass expected_hashes or expected_manifest, not both")
    if expected_manifest is not None:
        expected_hashes = _expected_hashes_from_manifest(Path(expected_manifest))

    corridor_dir = Path(corridor_evidence_dir)
    search_dir = Path(search_evidence_dir)
    paths = {
        "corridor_cells": corridor_dir / "path_corridor_classification.json",
        "candidates": search_dir / "candidates.json",
        "input_index": search_dir / "input_index.json",
        "search_config": search_dir / "search_config.json",
        "best_path": search_dir / "best_path.json",
        "summary": search_dir / "summary.json",
    }
    for name, path in paths.items():
        if not path.is_file():
            raise FileNotFoundError(f"missing input evidence {name}: {path}")

    source_paths = {
        _relative_key(path): path for path in paths.values()
    }
    source_hashes = {
        key: sha256_file(path) for key, path in source_paths.items()
    }
    verify_evidence_hashes(source_hashes, expected_hashes)

    cells = load_cell_grid(paths["corridor_cells"])
    candidates = load_candidates(paths["candidates"])

    input_index = json.loads(paths["input_index"].read_text(encoding="utf-8"))
    footprint_metadata = input_index.get("inputs", {}).get(
        "reassessment", {}
    ).get("footprint")
    if not isinstance(footprint_metadata, dict):
        raise EvidenceFormatError("input_index has no reassessment footprint")
    footprint = PARKING_FOOTPRINT
    if footprint.to_metadata() != footprint_metadata:
        raise EvidenceFormatError(
            "code footprint does not match the candidate-search evidence: "
            f"code={footprint.to_metadata()} evidence={footprint_metadata}"
        )

    config = json.loads(paths["search_config"].read_text(encoding="utf-8"))
    search_config = config.get("search_config")
    if not isinstance(search_config, dict) or "sample_step_m" not in search_config:
        raise EvidenceFormatError("search_config has no sample_step_m")
    try:
        sample_step_m = float(search_config["sample_step_m"])
    except (TypeError, ValueError) as error:
        raise EvidenceFormatError(
            f"search_config sample_step_m is not a number: {search_config['sample_step_m']!r}"
        ) from error
    if not math.isfinite(sample_step_m) or sample_step_m <= 0.0:
        raise EvidenceFormatError("search_config has an invalid sample step")

    summary = json.loads(paths["summary"].read_text(encoding="utf-8"))
    declared = summary.get("generated_candidate_count")
    if declared is not None and int(declared) != len(candidates):
        raise EvidenceFormatError(
            "summary candidate count does not match candidates.json: "
            f"{declared} != {len(candidates)}"
        )

    best_path = json.loads(paths["best_path"].read_text(encoding="utf-8"))
    exact_center = best_path.get("exact_center_unknown")
    exact_center_candidate_id = (
        None
        if not isinstance(exact_center, dict)
        else exact_center.get("candidate_id")
    )
    if (
        exact_center_candidate_id is not None
        and exact_center_candidate_id
        not in {candidate.candidate_id for candidate in candidates}
    ):
        raise EvidenceFormatError(
            "exact-centre candidate is missing from candidates.json: "
            f"{exact_center_candidate_id}"
        )

    return InventoryInputs(
        candidates=candidates,
        cells=cells,
        footprint=footprint,
        sample_step_m=sample_step_m,
        exact_center_candidate_id=exact_center_candidate_id,
        source_paths=source_paths,
        source_hashes=source_hashes,
    )
