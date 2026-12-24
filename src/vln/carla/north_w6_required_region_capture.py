"""Read-only CARLA geometry capture for the C01 w6 required-region cells.

CAP-12-03-07-03-03-03C-01 produced the capture manifest: 1,360 cells made of
1,229 missing cells and 131 newly-required halo cells. This module validates
that manifest and collects the missing static-geometry evidence with the same
read-only primitives and classification semantics used by
CAP-12-03-07-03-03-03A:

* ``world.get_environment_objects`` / ``world.get_actors``;
* ``world.cast_ray`` through ``cast_ray_query``;
* ``classify_vertical_column`` and ``finalize_cell_status`` for the vertical
  column and measured-obstacle-envelope rule;
* the 03A body-height band, ground rule and horizontal-height sampling.

The module never imports ``carla``. Runtime capture takes the CARLA module and
world as arguments, which keeps every rule testable with a mock world. Nothing
here spawns, moves, ticks, writes world settings, calls the model, or touches a
production planner / Agent-Kernel path.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_corridor_inventory import (
    ATTRIBUTION_AMBIGUOUS,
    ATTRIBUTION_NONE,
    ATTRIBUTION_UNIQUE,
    ATTRIBUTION_UNIQUE_DOMINANT,
    RayQuery,
    SceneObject,
    Vec3,
    cast_ray_query,
    collect_dynamic_actors,
    collect_environment_objects,
    scene_object_to_metadata,
)
from vln.carla.north_w6_corridor_geometry import (
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    CAUSE_BODY_HEIGHT_RAY_HIT,
    CAUSE_ENVELOPE_CROSSED_NO_HIT,
    HitRecord,
    ObstacleBox,
    Region,
    ScenarioObjectGeometry,
    classify_vertical_column,
    finalize_cell_status,
    load_obstacle_boxes,
)
from vln.carla.dynamic_hit_attribution import (
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_NO_OVERLAP,
    ATTRIBUTION_NON_EGO_CONFIRMED,
    ATTRIBUTION_UNATTRIBUTED,
    STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT,
    STATE_INVALID_PROBE,
    STATE_MIXED_IDENTITY,
    STATE_NO_ACTOR_OVERLAP,
    STATE_SEMANTIC_EGO,
    STATE_SEMANTIC_NON_EGO,
    STATE_SEMANTIC_STATIC_BODY,
    STATE_UNATTRIBUTED_HIT,
    DynamicIdentityEvidence,
    ActorBox,
    identity_evidence_state,
)
from vln.carla.north_w6_required_region import (
    MANIFEST_SCHEMA_VERSION as C01_MANIFEST_SCHEMA_VERSION,
    EvidenceFormatError,
    EvidenceHashMismatch,
    cell_id,
    sha256_file,
)
from vln.carla.parking_geometry import Footprint

__all__ = [
    "TASK_ID",
    "CAPTURE_SCHEMA_VERSION",
    "DEFAULT_C01_DIR",
    "DEFAULT_CORRIDOR_03A_DIR",
    "DEFAULT_REASSESSMENT_DIR",
    "DEFAULT_CAPTURE_OUT_DIR",
    "GROUND_VALID",
    "GROUND_INVALID",
    "HORIZONTAL_NOT_REQUIRED",
    "GROUND_PROBE_ORIGIN_Z_M",
    "GROUND_PROBE_ENDPOINT_Z_M",
    "GROUND_HIT_MIN_Z_M",
    "GROUND_HIT_MAX_Z_M",
    "GROUND_HEIGHT_TOLERANCE_M",
    "TARGETED_PROBE_Z_M",
    "CaptureCell",
    "CapturePlan",
    "GroundEvidence",
    "CaptureResult",
    "validate_capture_payloads",
    "verify_manifest_input_evidence",
    "load_capture_plan",
    "build_query_plan",
    "classify_ground_query",
    "classify_horizontal_query",
    "combine_cell_status",
    "capture_required_region",
    "summarize_capture",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_C01_DIR = (
    _REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-12-03-07-03-03-03c"
    / "required_region_inventory"
)
DEFAULT_CORRIDOR_03A_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-03a" / "run-01"
)
DEFAULT_REASSESSMENT_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-02" / "run-01"
)
DEFAULT_CAPTURE_OUT_DIR = (
    _REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-12-03-07-03-03-03c"
    / "required_region_capture_r1"
)

TASK_ID = "CAP-12-03-07-03-03-03C-02"
CAPTURE_SCHEMA_VERSION = "cap-12-03-07-03-03-03c-02/1"

GROUND_VALID = "VALID"
GROUND_INVALID = "INVALID"
HORIZONTAL_NOT_REQUIRED = "NOT_REQUIRED_NO_NEARBY_BODY_OBJECT"

GROUND_PROBE_ORIGIN_Z_M = 6.90
GROUND_PROBE_ENDPOINT_Z_M = 5.50
GROUND_HIT_MIN_Z_M = 5.50
GROUND_HIT_MAX_Z_M = 6.00
GROUND_HEIGHT_TOLERANCE_M = 0.05

CAPTURE_REGION_MARGIN_M = 1.00
OBJECT_SELECT_Z_RANGE_M = (5.20, 9.80)
TARGETED_PROBE_MARGIN_M = 0.80
TARGETED_PROBE_Z_M = 6.50
TARGETED_BBOX_TOLERANCE_M = 0.06

HORIZONTAL_MIN_HALF_SPAN_M = 0.50
HORIZONTAL_DEFAULT_HALF_SPAN_M = 1.20
HORIZONTAL_MAX_HALF_SPAN_M = 2.50
HORIZONTAL_SELECT_MARGIN_M = 0.60

_EPS = 1e-9
_ATTRIBUTED = (ATTRIBUTION_UNIQUE, ATTRIBUTION_UNIQUE_DOMINANT)


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise EvidenceFormatError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise EvidenceFormatError(f"{name} must be finite")
    return number


def _parse_xy(payload: Mapping[str, Any], name: str) -> tuple[float, float]:
    values = payload.get(name)
    if not isinstance(values, (list, tuple)) or len(values) != 2:
        raise EvidenceFormatError(f"{name} must contain two numbers")
    return (_finite(values[0], name), _finite(values[1], name))


def _resolve_evidence_path(path: str | Path, repo_root: Path) -> Path:
    candidate = Path(path)
    return candidate if candidate.is_absolute() else repo_root / candidate


def _relative_key(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(path.resolve())


@dataclass(frozen=True)
class CaptureCell:
    ix: int
    iy: int
    x: float
    y: float
    role: str
    status_before: str
    candidate_ids: tuple[str, ...] = ()
    source_missing_cell_ids: tuple[str, ...] = ()
    region_id: Optional[str] = None
    missing_cause: Optional[str] = None

    @property
    def cell_id(self) -> str:
        return cell_id(self.ix, self.iy)

    def boundary(self, resolution_m: float) -> tuple[tuple[float, float], ...]:
        half = 0.5 * resolution_m
        return (
            (self.x - half, self.y - half),
            (self.x + half, self.y - half),
            (self.x + half, self.y + half),
            (self.x - half, self.y + half),
        )

    def to_metadata(self) -> dict:
        return {
            "cell_id": self.cell_id,
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "role": self.role,
            "status_before": self.status_before,
            "candidate_ids": list(self.candidate_ids),
            "source_missing_cell_ids": list(self.source_missing_cell_ids),
            "region_id": self.region_id,
            "missing_cause": self.missing_cause,
        }


@dataclass(frozen=True)
class ValidatedCaptureManifest:
    cells: tuple[CaptureCell, ...]
    clear_halo_cells: tuple[CaptureCell, ...]
    grid_origin_m: tuple[float, float]
    resolution_m: float
    geometry_digest: str
    counts: Mapping[str, int]


@dataclass(frozen=True)
class CapturePlan:
    manifest_path: Path
    manifest: Mapping[str, Any]
    manifest_sha256: str
    geometry_digest: str
    cells: tuple[CaptureCell, ...]
    clear_halo_cells: tuple[CaptureCell, ...]
    grid_origin_m: tuple[float, float]
    resolution_m: float
    footprint: Footprint
    sample_step_m: float
    ground_top_m: float
    body_bottom_m: float
    body_top_m: float
    effective_body_lower_m: float
    vertical_origin_z_m: float
    vertical_endpoint_z_m: float
    horizontal_heights_m: tuple[float, ...]
    obstacle_boxes: tuple[ObstacleBox, ...]
    source_paths: Mapping[str, Path]
    source_hashes: Mapping[str, str]
    manifest_input_hashes: Mapping[str, str]

    @property
    def cell_by_id(self) -> dict[str, CaptureCell]:
        return {cell.cell_id: cell for cell in self.cells}

    @property
    def missing_cells(self) -> tuple[CaptureCell, ...]:
        return tuple(cell for cell in self.cells if cell.role == "MISSING")

    @property
    def new_halo_cells(self) -> tuple[CaptureCell, ...]:
        return tuple(cell for cell in self.cells if cell.role == "HALO")

    def capture_bounds_m(self) -> tuple[float, float, float, float]:
        half = 0.5 * self.resolution_m
        return (
            min(cell.x for cell in self.cells) - half,
            max(cell.x for cell in self.cells) + half,
            min(cell.y for cell in self.cells) - half,
            max(cell.y for cell in self.cells) + half,
        )

    def to_metadata(self) -> dict:
        return {
            "manifest_path": str(self.manifest_path),
            "manifest_sha256": self.manifest_sha256,
            "geometry_digest": self.geometry_digest,
            "cell_count": len(self.cells),
            "missing_cell_count": len(self.missing_cells),
            "new_halo_cell_count": len(self.new_halo_cells),
            "clear_halo_control_cell_count": len(self.clear_halo_cells),
            "grid_origin_xy_m": [round(value, 6) for value in self.grid_origin_m],
            "resolution_m": round(self.resolution_m, 6),
            "capture_bounds_m": [round(value, 6) for value in self.capture_bounds_m()],
            "footprint": self.footprint.to_metadata(),
            "sampling": {"sample_step_m": self.sample_step_m},
            "height_basis": {
                "ground_surface_top_m": round(self.ground_top_m, 6),
                "body_bottom_m": round(self.body_bottom_m, 6),
                "body_top_m": round(self.body_top_m, 6),
                "effective_body_lower_m": round(
                    self.effective_body_lower_m, 6
                ),
            },
            "vertical_query": {
                "origin_z_m": round(self.vertical_origin_z_m, 6),
                "endpoint_z_m": round(self.vertical_endpoint_z_m, 6),
            },
            "horizontal_heights_m": list(self.horizontal_heights_m),
            "obstacle_box_count": len(self.obstacle_boxes),
            "source_hashes": dict(self.source_hashes),
            "manifest_input_hashes": dict(self.manifest_input_hashes),
        }


def _int_field(payload: Mapping[str, Any], key: str, name: str) -> int:
    value = payload.get(key)
    if type(value) is not int:
        raise EvidenceFormatError(f"{name}.{key} must be an integer")
    return value


def _ids(payload: Mapping[str, Any], key: str, name: str) -> list[str]:
    value = payload.get(key)
    if not isinstance(value, list) or not value:
        raise EvidenceFormatError(f"{name}.{key} must be a non-empty list")
    if any(not isinstance(item, str) or not item for item in value):
        raise EvidenceFormatError(f"{name}.{key} contains an invalid cell id")
    if len(set(value)) != len(value):
        raise EvidenceFormatError(f"{name}.{key} contains duplicate cell ids")
    return value


def _validate_cell_coordinates(
    ix: int,
    iy: int,
    x: float,
    y: float,
    origin: tuple[float, float],
    resolution: float,
    name: str,
) -> None:
    expected_x = origin[0] + resolution * ix
    expected_y = origin[1] + resolution * iy
    if abs(x - expected_x) > 1e-6 or abs(y - expected_y) > 1e-6:
        raise EvidenceFormatError(
            f"{name} coordinate does not match grid: "
            f"({x}, {y}) != ({expected_x}, {expected_y})"
        )


def _cell_from_record(
    record: Mapping[str, Any],
    *,
    origin: tuple[float, float],
    resolution: float,
    role: str,
    name: str,
) -> CaptureCell:
    ix = _int_field(record, "ix", name)
    iy = _int_field(record, "iy", name)
    expected_id = cell_id(ix, iy)
    if record.get("cell_id") != expected_id:
        raise EvidenceFormatError(
            f"{name} cell_id {record.get('cell_id')!r} != {expected_id!r}"
        )
    x = _finite(record.get("x_m"), f"{name}.x_m")
    y = _finite(record.get("y_m"), f"{name}.y_m")
    _validate_cell_coordinates(ix, iy, x, y, origin, resolution, name)
    status = str(record.get("status"))
    if status == CLASS_CLEAR_AT_TESTED_QUERY:
        raise EvidenceFormatError(f"{name} must not already be KNOWN_CLEAR")
    candidate_ids = record.get("candidate_ids")
    if not isinstance(candidate_ids, list) or any(
        not isinstance(item, str) or not item for item in candidate_ids
    ):
        raise EvidenceFormatError(f"{name}.candidate_ids is invalid")
    source_ids = record.get("source_missing_cell_ids") or []
    if not isinstance(source_ids, list) or any(
        not isinstance(item, str) or not item for item in source_ids
    ):
        raise EvidenceFormatError(f"{name}.source_missing_cell_ids is invalid")
    return CaptureCell(
        ix=ix,
        iy=iy,
        x=x,
        y=y,
        role=role,
        status_before=status,
        candidate_ids=tuple(candidate_ids),
        source_missing_cell_ids=tuple(source_ids),
        region_id=record.get("region_id"),
        missing_cause=record.get("missing_cause"),
    )


def validate_capture_payloads(
    manifest: Mapping[str, Any],
    halo_payload: Mapping[str, Any],
    missing_payload: Mapping[str, Any],
    summary_payload: Mapping[str, Any],
) -> ValidatedCaptureManifest:
    """Validate C01 manifest, halo and missing payloads without CARLA."""

    if manifest.get("schema_version") != "1":
        raise EvidenceFormatError("C01 manifest schema_version must be '1'")
    if manifest.get("manifest_schema_version") != C01_MANIFEST_SCHEMA_VERSION:
        raise EvidenceFormatError(
            "unexpected C01 manifest schema: "
            f"{manifest.get('manifest_schema_version')!r}"
        )

    grid = manifest.get("grid")
    if not isinstance(grid, dict):
        raise EvidenceFormatError("manifest.grid is missing")
    origin = _parse_xy(grid, "origin_xy_m")
    resolution = _finite(grid.get("resolution_m"), "grid.resolution_m")
    if resolution <= 0.0:
        raise EvidenceFormatError("grid.resolution_m must be positive")

    raw_capture = manifest.get("capture_cells")
    if not isinstance(raw_capture, list) or not raw_capture:
        raise EvidenceFormatError("manifest.capture_cells is missing")
    cells: list[CaptureCell] = []
    seen: set[tuple[int, int]] = set()
    for index, record in enumerate(raw_capture):
        if not isinstance(record, dict):
            raise EvidenceFormatError(f"capture_cells[{index}] is not an object")
        role = record.get("role")
        if role not in ("MISSING", "HALO"):
            raise EvidenceFormatError(
                f"capture_cells[{index}] has invalid role {role!r}"
            )
        cell = _cell_from_record(
            record,
            origin=origin,
            resolution=resolution,
            role=role,
            name=f"capture_cells[{index}]",
        )
        if (cell.ix, cell.iy) in seen:
            raise EvidenceFormatError(
                f"duplicate capture cell index ({cell.ix}, {cell.iy})"
            )
        seen.add((cell.ix, cell.iy))
        cells.append(cell)

    extended = grid.get("extended_index_bounds")
    if not isinstance(extended, dict):
        raise EvidenceFormatError("manifest.grid.extended_index_bounds is missing")
    for key, index in (("ix", 0), ("iy", 1)):
        span = extended.get(key)
        if not isinstance(span, list) or len(span) != 2:
            raise EvidenceFormatError(
                f"grid.extended_index_bounds.{key} is invalid"
            )
        low, high = int(span[0]), int(span[1])
        for cell in cells:
            value = cell.ix if index == 0 else cell.iy
            if value < low or value > high:
                raise EvidenceFormatError(
                    f"capture cell {cell.cell_id} is outside the declared "
                    f"{key} bounds"
                )

    capture_ids = _ids(manifest, "capture_cell_ids", "manifest")
    if set(capture_ids) != {cell.cell_id for cell in cells} or len(
        capture_ids
    ) != len(cells):
        raise EvidenceFormatError(
            "capture_cell_ids does not match capture_cells"
        )
    if manifest.get("capture_cell_count") != len(cells):
        raise EvidenceFormatError("capture_cell_count does not match capture_cells")

    required_ids = set(_ids(manifest, "required_cell_ids", "manifest"))
    missing_ids = set(_ids(manifest, "missing_cell_ids", "manifest"))
    if not missing_ids <= required_ids:
        raise EvidenceFormatError("missing cells are not a subset of required cells")

    missing_role_ids = {cell.cell_id for cell in cells if cell.role == "MISSING"}
    halo_role_ids = {cell.cell_id for cell in cells if cell.role == "HALO"}
    if missing_ids != missing_role_ids:
        raise EvidenceFormatError(
            "missing_cell_ids does not match capture cells with role MISSING"
        )
    if halo_role_ids & missing_ids:
        raise EvidenceFormatError("a cell is both MISSING and HALO")
    if missing_role_ids | halo_role_ids != set(capture_ids):
        raise EvidenceFormatError("capture roles do not cover capture_cell_ids")

    raw_missing = missing_payload.get("cells")
    if not isinstance(raw_missing, list) or not raw_missing:
        raise EvidenceFormatError("missing_cells.json has no cells")
    if missing_payload.get("cell_count") != len(raw_missing):
        raise EvidenceFormatError("missing_cells.json cell_count is inconsistent")
    missing_records = {}
    for index, record in enumerate(raw_missing):
        if not isinstance(record, dict):
            raise EvidenceFormatError(f"missing cells[{index}] is not an object")
        cell = _cell_from_record(
            record,
            origin=origin,
            resolution=resolution,
            role="MISSING",
            name=f"missing_cells[{index}]",
        )
        if cell.cell_id in missing_records:
            raise EvidenceFormatError("duplicate missing cell id")
        missing_records[cell.cell_id] = cell
    if set(missing_records) != missing_ids:
        raise EvidenceFormatError(
            "missing_cells.json cell ids do not match manifest.missing_cell_ids"
        )

    raw_halo = halo_payload.get("cells")
    if not isinstance(raw_halo, list) or not raw_halo:
        raise EvidenceFormatError("halo_cells.json has no cells")
    if halo_payload.get("cell_count") != len(raw_halo):
        raise EvidenceFormatError("halo_cells.json cell_count is inconsistent")
    clear_halo: dict[str, CaptureCell] = {}
    not_measured_halo: set[str] = set()
    halo_ids: set[str] = set()
    for index, record in enumerate(raw_halo):
        if not isinstance(record, dict):
            raise EvidenceFormatError(f"halo cells[{index}] is not an object")
        halo_id = str(record.get("cell_id"))
        if halo_id in halo_ids:
            raise EvidenceFormatError("duplicate halo cell id")
        halo_ids.add(halo_id)
        ix = _int_field(record, "ix", f"halo_cells[{index}]")
        iy = _int_field(record, "iy", f"halo_cells[{index}]")
        if cell_id(ix, iy) != halo_id:
            raise EvidenceFormatError("halo cell_id does not match ix/iy")
        _validate_cell_coordinates(
            ix,
            iy,
            _finite(record.get("x_m"), "halo.x_m"),
            _finite(record.get("y_m"), "halo.y_m"),
            origin,
            resolution,
            f"halo_cells[{index}]",
        )
        category = record.get("halo_category")
        sources = record.get("source_missing_cell_ids")
        if not isinstance(sources, list) or not sources:
            raise EvidenceFormatError(
                f"halo cell {halo_id} has no source_missing_cell_ids"
            )
        for source in sources:
            if source not in missing_ids:
                raise EvidenceFormatError(
                    f"halo cell {halo_id} references non-missing cell {source}"
                )
            source_rec = missing_records.get(source)
            if source_rec is None:
                raise EvidenceFormatError(
                    f"halo cell {halo_id} references unknown cell {source}"
                )
            if abs(source_rec.ix - ix) + abs(source_rec.iy - iy) != 1:
                raise EvidenceFormatError(
                    f"halo cell {halo_id} source {source} is not a 4-neighbour"
                )
        if category == "KNOWN_CLEAR":
            if record.get("status") != CLASS_CLEAR_AT_TESTED_QUERY:
                raise EvidenceFormatError(
                    f"KNOWN_CLEAR halo cell {halo_id} does not carry CLEAR status"
                )
            clear_halo[halo_id] = CaptureCell(
                ix=ix,
                iy=iy,
                x=float(record["x_m"]),
                y=float(record["y_m"]),
                role="HALO_CONTROL",
                status_before=CLASS_CLEAR_AT_TESTED_QUERY,
                candidate_ids=tuple(record.get("candidate_ids") or ()),
                source_missing_cell_ids=tuple(sources),
            )
        elif category == "NOT_PREVIOUSLY_MEASURED":
            if record.get("status") == CLASS_CLEAR_AT_TESTED_QUERY:
                raise EvidenceFormatError(
                    f"NOT_PREVIOUSLY_MEASURED halo cell {halo_id} is CLEAR"
                )
            not_measured_halo.add(halo_id)
        else:
            raise EvidenceFormatError(
                f"halo cell {halo_id} has invalid halo_category {category!r}"
            )

    if not_measured_halo != halo_role_ids:
        raise EvidenceFormatError(
            "new capture halo cells do not match NOT_PREVIOUSLY_MEASURED cells"
        )
    if set(clear_halo) & set(capture_ids):
        raise EvidenceFormatError(
            "already-CLEAR halo control cells must not be scheduled for capture"
        )
    if halo_ids & missing_ids:
        raise EvidenceFormatError("missing cells must not appear in the halo")
    halo_summary = halo_payload.get("halo")
    if isinstance(halo_summary, dict):
        halo_computed = {
            "halo_cell_count": len(halo_ids),
            "known_clear_halo_cell_count": len(clear_halo),
            "not_measured_halo_cell_count": len(not_measured_halo),
            "new_capture_halo_cell_count": len(not_measured_halo),
            "total_capture_cell_count": len(missing_ids) + len(not_measured_halo),
        }
        for key, value in halo_computed.items():
            if halo_summary.get(key) != value:
                raise EvidenceFormatError(
                    f"halo_cells.json halo.{key}={halo_summary.get(key)!r} != {value}"
                )

    counts = manifest.get("counts")
    if not isinstance(counts, dict):
        raise EvidenceFormatError("manifest.counts is missing")
    computed = {
        "required_cell_count": len(required_ids),
        "missing_cell_count": len(missing_ids),
        "halo_known_clear_cell_count": len(clear_halo),
        "halo_not_previously_measured_cell_count": len(not_measured_halo),
        "new_capture_halo_cell_count": len(not_measured_halo),
        "total_capture_cell_count": len(capture_ids),
    }
    for key, value in computed.items():
        if counts.get(key) != value:
            raise EvidenceFormatError(
                f"manifest.counts.{key}={counts.get(key)!r} != {value}"
            )
    if counts.get("known_clear_cell_count", 0) + len(missing_ids) != len(required_ids):
        raise EvidenceFormatError(
            "known_clear_cell_count + missing_cell_count != required_cell_count"
        )

    digest = manifest.get("geometry_digest")
    if not isinstance(digest, str) or len(digest) != 64:
        raise EvidenceFormatError("manifest.geometry_digest is invalid")
    if summary_payload.get("geometry_digest") != digest:
        raise EvidenceFormatError(
            "manifest and summary geometry digests do not match"
        )

    return ValidatedCaptureManifest(
        cells=tuple(cells),
        clear_halo_cells=tuple(clear_halo.values()),
        grid_origin_m=origin,
        resolution_m=resolution,
        geometry_digest=digest,
        counts=computed,
    )


def verify_manifest_input_evidence(
    manifest: Mapping[str, Any], *, repo_root: Path = _REPO_ROOT
) -> dict[str, str]:
    evidence = manifest.get("input_evidence")
    if not isinstance(evidence, list) or not evidence:
        raise EvidenceFormatError("manifest.input_evidence is missing")
    result: dict[str, str] = {}
    for index, item in enumerate(evidence):
        if not isinstance(item, dict):
            raise EvidenceFormatError(f"input_evidence[{index}] is not an object")
        path_value = item.get("path")
        expected = item.get("sha256")
        if not isinstance(path_value, str) or not path_value:
            raise EvidenceFormatError(f"input_evidence[{index}] has no path")
        if not isinstance(expected, str) or len(expected) != 64:
            raise EvidenceFormatError(
                f"input_evidence[{index}] has no valid SHA256"
            )
        path = _resolve_evidence_path(path_value, repo_root)
        if not path.is_file():
            raise FileNotFoundError(f"missing C01 input evidence: {path}")
        actual = sha256_file(path)
        if actual.lower() != expected.lower():
            raise EvidenceHashMismatch(
                f"C01 input evidence hash mismatch for {path_value}: "
                f"expected={expected} actual={actual}"
            )
        if path_value in result:
            raise EvidenceFormatError(
                f"duplicate input_evidence path {path_value!r}"
            )
        result[path_value] = actual
    return result


def _load_json(path: Path) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"missing input evidence: {path}")
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise EvidenceFormatError(f"{path} does not contain a JSON object")
    return payload


def _load_body_and_query_config(corridor_dir: Path) -> dict:
    config = _load_json(corridor_dir / "measurement_config.json")
    band = config.get("vehicle_height_basis")
    if not isinstance(band, dict):
        raise EvidenceFormatError("03A measurement_config has no height basis")
    ground = _finite(band.get("ground_surface_top_z_m"), "ground_surface_top_z_m")
    body_bottom = _finite(band.get("body_bottom_z_m"), "body_bottom_z_m")
    body_top = _finite(band.get("body_top_z_m"), "body_top_z_m")
    effective_lower = _finite(
        band.get("effective_body_lower_z_m"), "effective_body_lower_z_m"
    )
    if not (4.0 < body_bottom <= body_top < 10.0):
        raise EvidenceFormatError("03A body band is invalid")
    if not (body_bottom <= effective_lower <= body_top):
        raise EvidenceFormatError("03A effective body lower is outside the band")
    query_plans = config.get("query_plans")
    if not isinstance(query_plans, dict):
        raise EvidenceFormatError("03A measurement_config has no query plans")
    vertical = query_plans.get("vertical_columns")
    if not isinstance(vertical, dict):
        raise EvidenceFormatError("03A query plans have no vertical columns")
    vertical_origin = _finite(vertical.get("origin_z_m"), "vertical.origin_z_m")
    vertical_endpoint = _finite(
        vertical.get("endpoint_z_m"), "vertical.endpoint_z_m"
    )
    horizontal = query_plans.get("horizontal_cross_sections")
    if not isinstance(horizontal, dict):
        raise EvidenceFormatError("03A query plans have no cross sections")
    heights = horizontal.get("heights_m")
    if not isinstance(heights, list) or not heights:
        raise EvidenceFormatError("03A cross-section heights are missing")
    body_heights = []
    for item in heights:
        if not isinstance(item, dict):
            raise EvidenceFormatError("invalid 03A cross-section height entry")
        z = _finite(item.get("z_m"), "cross_section.z_m")
        if effective_lower - _EPS <= z <= body_top + 1e-6:
            body_heights.append(z)
    body_heights = sorted(set(body_heights))
    if not body_heights:
        raise EvidenceFormatError("no 03A cross-section height lies in the body band")
    return {
        "ground_top_m": ground,
        "body_bottom_m": body_bottom,
        "body_top_m": body_top,
        "effective_body_lower_m": effective_lower,
        "vertical_origin_z_m": vertical_origin,
        "vertical_endpoint_z_m": vertical_endpoint,
        "horizontal_heights_m": tuple(body_heights),
    }


def load_capture_plan(
    manifest_path: str | Path = DEFAULT_C01_DIR / "capture_manifest.json",
    *,
    c01_dir: str | Path = DEFAULT_C01_DIR,
    corridor_03a_dir: str | Path = DEFAULT_CORRIDOR_03A_DIR,
    reassessment_dir: str | Path = DEFAULT_REASSESSMENT_DIR,
    expected_manifest_sha256: Optional[str] = None,
    expected_geometry_digest: Optional[str] = None,
) -> CapturePlan:
    manifest_file = Path(manifest_path)
    c01 = Path(c01_dir)
    corridor = Path(corridor_03a_dir)
    reassessment = Path(reassessment_dir)
    manifest = _load_json(manifest_file)
    manifest_sha = sha256_file(manifest_file)
    if expected_manifest_sha256 is not None and manifest_sha.lower() != (
        expected_manifest_sha256.lower()
    ):
        raise EvidenceHashMismatch(
            "C01 manifest hash mismatch: "
            f"expected={expected_manifest_sha256} actual={manifest_sha}"
        )

    summary_path = c01 / "required_region_summary.json"
    halo_path = c01 / "halo_cells.json"
    missing_path = c01 / "missing_cells.json"
    summary = _load_json(summary_path)
    halo = _load_json(halo_path)
    missing = _load_json(missing_path)
    validated = validate_capture_payloads(manifest, halo, missing, summary)
    if expected_geometry_digest is not None and (
        validated.geometry_digest.lower() != expected_geometry_digest.lower()
    ):
        raise EvidenceHashMismatch(
            "C01 geometry digest mismatch: "
            f"expected={expected_geometry_digest} actual={validated.geometry_digest}"
        )

    manifest_input_hashes = verify_manifest_input_evidence(manifest)
    query_config = _load_body_and_query_config(corridor)
    corridor_summary = _load_json(corridor / "summary.json")
    floor = corridor_summary.get("floor_probe")
    floor_max = (
        None if not isinstance(floor, dict) else floor.get("max_floor_z_m")
    )
    ground_top = (
        query_config["ground_top_m"]
        if floor_max is None
        else float(floor_max)
    )

    footprint_payload = manifest.get("footprint")
    if not isinstance(footprint_payload, dict):
        raise EvidenceFormatError("manifest.footprint is missing")
    footprint = Footprint(
        half_length=_finite(
            footprint_payload.get("half_length_m"), "footprint.half_length_m"
        ),
        half_width=_finite(
            footprint_payload.get("half_width_m"), "footprint.half_width_m"
        ),
        front_margin=_finite(
            footprint_payload.get("front_margin_m", 0.0),
            "footprint.front_margin_m",
        ),
    )
    sampling = manifest.get("sampling")
    if not isinstance(sampling, dict):
        raise EvidenceFormatError("manifest.sampling is missing")
    sample_step = _finite(sampling.get("sample_step_m"), "sampling.sample_step_m")

    known, unknown = load_obstacle_boxes(reassessment)
    obstacles = tuple(known) + tuple(unknown)

    source_paths = {
        "c01_manifest": manifest_file,
        "c01_summary": summary_path,
        "c01_halo": halo_path,
        "c01_missing": missing_path,
        "corridor_03a_measurement_config": corridor / "measurement_config.json",
        "corridor_03a_summary": corridor / "summary.json",
        "corridor_03a_cells": corridor / "path_corridor_classification.json",
        "reassessment_obstacles": reassessment / "obstacle_input.json",
    }
    for name, path in source_paths.items():
        if not path.is_file():
            raise FileNotFoundError(f"missing input evidence {name}: {path}")
    source_hashes = {
        _relative_key(path): sha256_file(path) for path in source_paths.values()
    }

    return CapturePlan(
        manifest_path=manifest_file,
        manifest=manifest,
        manifest_sha256=manifest_sha,
        geometry_digest=validated.geometry_digest,
        cells=validated.cells,
        clear_halo_cells=validated.clear_halo_cells,
        grid_origin_m=validated.grid_origin_m,
        resolution_m=validated.resolution_m,
        footprint=footprint,
        sample_step_m=sample_step,
        ground_top_m=ground_top,
        body_bottom_m=query_config["body_bottom_m"],
        body_top_m=query_config["body_top_m"],
        effective_body_lower_m=query_config["effective_body_lower_m"],
        vertical_origin_z_m=query_config["vertical_origin_z_m"],
        vertical_endpoint_z_m=query_config["vertical_endpoint_z_m"],
        horizontal_heights_m=query_config["horizontal_heights_m"],
        obstacle_boxes=obstacles,
        source_paths=source_paths,
        source_hashes=source_hashes,
        manifest_input_hashes=manifest_input_hashes,
    )


def build_query_plan(
    plan: CapturePlan,
    *,
    duplicate_stride: int = 10,
    max_cells: Optional[int] = None,
) -> dict:
    """Offline query-plan estimate; touches no CARLA API."""

    if duplicate_stride <= 0:
        raise ValueError("duplicate_stride must be positive")
    if max_cells is not None and max_cells <= 0:
        raise ValueError("max_cells must be positive when provided")
    processed = len(plan.cells) if max_cells is None else min(max_cells, len(plan.cells))
    duplicate_cells = 0 if processed == 0 else 1 + (processed - 1) // duplicate_stride
    heights = len(plan.horizontal_heights_m)

    capture_region = plan.capture_bounds_m()
    eligible_obstacles = [
        box
        for box in plan.obstacle_boxes
        if box.z_span_m[1] > plan.effective_body_lower_m
        and box.z_span_m[0] <= plan.body_top_m
        and box.x_span_m[1] >= capture_region[0] - CAPTURE_REGION_MARGIN_M
        and box.x_span_m[0] <= capture_region[1] + CAPTURE_REGION_MARGIN_M
        and box.y_span_m[1] >= capture_region[2] - CAPTURE_REGION_MARGIN_M
        and box.y_span_m[0] <= capture_region[3] + CAPTURE_REGION_MARGIN_M
    ]
    baseline = processed * 2 + duplicate_cells * 2 + len(eligible_obstacles) * 2
    return {
        "carla_connected": False,
        "execution_authorized": False,
        "manifest_cell_count": len(plan.cells),
        "processed_cell_count": processed,
        "untreated_cell_count": len(plan.cells) - processed,
        "missing_cell_count": len(plan.missing_cells),
        "new_halo_cell_count": len(plan.new_halo_cells),
        "clear_halo_control_cell_count": len(plan.clear_halo_cells),
        "clear_halo_control_cell_ids": [
            cell.cell_id for cell in plan.clear_halo_cells
        ],
        "capture_bounds_m": [round(value, 6) for value in capture_region],
        "duplicate_probe_cell_count": duplicate_cells,
        "heights_in_body_band_m": list(plan.horizontal_heights_m),
        "fixed_query_counts": {
            "vertical_columns": processed,
            "ground_probes": processed,
            "duplicate_vertical_columns": duplicate_cells,
            "duplicate_ground_probes": duplicate_cells,
            "targeted_evidence_obstacle_queries": len(eligible_obstacles) * 2,
        },
        "adaptive_query_policy": {
            "horizontal_cross_sections": (
                "2 orthogonal lines x body-band heights, only for cells with a "
                "body-height environment-object bbox within "
                f"{HORIZONTAL_SELECT_MARGIN_M:.2f} m"
            ),
            "horizontal_upper_bound_if_every_cell_is_affected": (
                processed * 2 * heights
            ),
            "targeted_object_probes": (
                "2 directions per volumetric body-height environment object in "
                "the capture region, deduplicated per object"
            ),
        },
        "minimum_query_count": baseline,
        "note": (
            "horizontal and environment-object targeted counts depend on the "
            "live CARLA world and cannot be known offline; the fixed counts are "
            "exact for the chosen limits"
        ),
    }


@dataclass(frozen=True)
class GroundEvidence:
    status: str
    cause: Optional[str]
    query_id: str
    ground_z_m: Optional[float]
    hit_count: int
    attributed_hit_count: int
    error: Optional[str]
    attribution: Optional[str] = None
    candidate_object_ids: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "cause": self.cause,
            "query_id": self.query_id,
            "ground_z_m": (
                None if self.ground_z_m is None else round(self.ground_z_m, 6)
            ),
            "hit_count": self.hit_count,
            "attributed_hit_count": self.attributed_hit_count,
            "error": self.error,
            "attribution": self.attribution,
            "candidate_object_ids": list(self.candidate_object_ids),
        }


GROUND_ATTRIBUTION_UNIQUE = "GROUND_SURFACE_UNIQUE"
GROUND_ATTRIBUTION_COPLANAR = "GROUND_SURFACE_COPLANAR_MESHES"


def _ground_surface_candidates(
    hit: RayHit,
    object_z_spans: Mapping[str, tuple[float, float]],
    *,
    expected_ground_z_m: float,
    body_lower_z_m: Optional[float],
    tolerance_m: float,
) -> Optional[tuple[str, ...]]:
    """Return the flat ground meshes under a hit, or None if it is not ground.

    Several co-planar floor/paint meshes can contain the same ray hit; the
    generic unique-attribution rule cannot pick one. That is a limitation of
    the box attribution, not of the measurement: if *every* candidate mesh is a
    flat surface whose top lies at the measured floor and strictly below the
    vehicle body band, the hit is still a legal ground measurement.
    """

    if not hit.candidate_object_ids:
        return None
    floor_low = expected_ground_z_m - 0.10
    floor_high = expected_ground_z_m + tolerance_m
    ids: list[str] = []
    for object_id in hit.candidate_object_ids:
        span = object_z_spans.get(object_id)
        if span is None:
            return None
        top = float(span[1])
        bottom = float(span[0])
        if top < floor_low or top > floor_high:
            return None
        if bottom < expected_ground_z_m - 0.50:
            return None
        if body_lower_z_m is not None and top >= body_lower_z_m - _EPS:
            return None
        ids.append(object_id)
    return tuple(sorted(set(ids)))


def classify_ground_query(
    query: RayQuery,
    *,
    expected_ground_z_m: float,
    tolerance_m: float = GROUND_HEIGHT_TOLERANCE_M,
    hit_min_z_m: float = GROUND_HIT_MIN_Z_M,
    hit_max_z_m: float = GROUND_HIT_MAX_Z_M,
    object_z_spans: Optional[Mapping[str, tuple[float, float]]] = None,
    body_lower_z_m: Optional[float] = None,
) -> GroundEvidence:
    if query.error is not None:
        return GroundEvidence(
            GROUND_INVALID, "QUERY_ERROR", query.query_id, None, 0, 0, query.error
        )
    if query.origin_inside_geometry:
        return GroundEvidence(
            GROUND_INVALID,
            "QUERY_ORIGIN_INSIDE_GEOMETRY",
            query.query_id,
            None,
            len(query.hits),
            0,
            None,
        )
    hits = tuple(hit for hit in query.hits if not hit.at_query_origin)
    in_band = tuple(
        hit for hit in hits if hit_min_z_m <= hit.location.z <= hit_max_z_m
    )
    if not in_band:
        cause = "GROUND_MISS" if not hits else "HIT_OUTSIDE_GROUND_BAND"
        return GroundEvidence(
            GROUND_INVALID, cause, query.query_id, None, len(hits), 0, None
        )
    attributed = tuple(
        hit
        for hit in in_band
        if hit.candidate_object_ids
        and hit.attribution in (ATTRIBUTION_UNIQUE, ATTRIBUTION_UNIQUE_DOMINANT)
    )
    if not attributed:
        if object_z_spans is not None:
            coplanar: list[str] = []
            for hit in in_band:
                candidates = _ground_surface_candidates(
                    hit,
                    object_z_spans,
                    expected_ground_z_m=expected_ground_z_m,
                    body_lower_z_m=body_lower_z_m,
                    tolerance_m=tolerance_m,
                )
                if candidates is None:
                    coplanar = []
                    break
                coplanar.extend(candidates)
            if coplanar:
                ground_z = min(hit.location.z for hit in in_band)
                if abs(ground_z - expected_ground_z_m) > tolerance_m:
                    return GroundEvidence(
                        GROUND_INVALID,
                        "GROUND_HEIGHT_ANOMALY",
                        query.query_id,
                        ground_z,
                        len(hits),
                        len(in_band),
                        None,
                        attribution=GROUND_ATTRIBUTION_COPLANAR,
                        candidate_object_ids=tuple(sorted(set(coplanar))),
                    )
                return GroundEvidence(
                    GROUND_VALID,
                    None,
                    query.query_id,
                    ground_z,
                    len(hits),
                    len(in_band),
                    None,
                    attribution=GROUND_ATTRIBUTION_COPLANAR,
                    candidate_object_ids=tuple(sorted(set(coplanar))),
                )
        return GroundEvidence(
            GROUND_INVALID,
            "UNATTRIBUTED_GROUND_HIT",
            query.query_id,
            None,
            len(hits),
            0,
            None,
        )
    ground_z = min(hit.location.z for hit in attributed)
    if abs(ground_z - expected_ground_z_m) > tolerance_m:
        return GroundEvidence(
            GROUND_INVALID,
            "GROUND_HEIGHT_ANOMALY",
            query.query_id,
            ground_z,
            len(hits),
            len(attributed),
            None,
        )
    return GroundEvidence(
        GROUND_VALID,
        None,
        query.query_id,
        ground_z,
        len(hits),
        len(attributed),
        None,
        attribution=GROUND_ATTRIBUTION_UNIQUE,
    )


def _segment_intersects_aabb(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
) -> bool:
    dx = bx - ax
    dy = by - ay
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, ax - x0),
        (dx, x1 - ax),
        (-dy, ay - y0),
        (dy, y1 - ay),
    ):
        if abs(p) <= 1e-12:
            if q < 0.0:
                return False
            continue
        ratio = q / p
        if p < 0.0:
            t0 = max(t0, ratio)
        else:
            t1 = min(t1, ratio)
        if t0 > t1:
            return False
    return True


def _envelope_crossings(
    origin: tuple[float, float],
    endpoint: tuple[float, float],
    z_m: float,
    obstacles: Sequence[ObstacleBox],
) -> list[str]:
    hits = []
    for obstacle in obstacles:
        z0, z1 = obstacle.z_span_m
        if not (z0 <= z_m <= z1):
            continue
        if _segment_intersects_aabb(
            origin[0],
            origin[1],
            endpoint[0],
            endpoint[1],
            obstacle.x_span_m[0],
            obstacle.x_span_m[1],
            obstacle.y_span_m[0],
            obstacle.y_span_m[1],
        ):
            hits.append(obstacle.object_id)
    return hits


def classify_horizontal_query(
    query: RayQuery,
    *,
    z_m: float,
    body_lower_m: float,
    body_top_m: float,
    obstacles: Sequence[ObstacleBox],
    objects_by_id: Mapping[str, ScenarioObjectGeometry],
) -> dict:
    """Same body-height rules as CAP-12-03-07-03-03-03A."""

    if query.error is not None:
        return {
            "status": CLASS_UNKNOWN,
            "cause": "QUERY_ERROR",
            "hit_count": 0,
            "object_ids": [],
            "envelope_object_ids": [],
            "unresolved": True,
        }
    if query.origin_inside_geometry:
        return {
            "status": CLASS_UNKNOWN,
            "cause": "QUERY_ORIGIN_INSIDE_GEOMETRY",
            "hit_count": 0,
            "object_ids": [],
            "envelope_object_ids": [],
            "unresolved": True,
        }
    hits = tuple(hit for hit in query.hits if not hit.at_query_origin)
    if z_m > body_top_m:
        return {
            "status": "ABOVE_VEHICLE_STRUCTURE_HIT" if hits else CLASS_CLEAR_AT_TESTED_QUERY,
            "cause": None if hits else "NO_HITS_ON_TESTED_SEGMENT",
            "hit_count": len(hits),
            "object_ids": sorted(
                {
                    object_id
                    for hit in hits
                    for object_id in hit.candidate_object_ids
                }
            ),
            "envelope_object_ids": [],
            "unresolved": False,
        }
    attributed_solid = False
    unattributed = False
    object_ids: set[str] = set()
    for hit in hits:
        solid = False
        for object_id in hit.candidate_object_ids:
            item = objects_by_id.get(object_id)
            if item is not None and item.is_solid:
                solid = True
                object_ids.add(object_id)
        if solid:
            attributed_solid = True
        else:
            unattributed = True
    if attributed_solid and not unattributed:
        return {
            "status": CLASS_KNOWN_OBSTACLE,
            "cause": CAUSE_BODY_HEIGHT_RAY_HIT,
            "hit_count": len(hits),
            "object_ids": sorted(object_ids),
            "envelope_object_ids": [],
            "unresolved": False,
        }
    if hits:
        return {
            "status": CLASS_UNKNOWN,
            "cause": "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
            "hit_count": len(hits),
            "object_ids": sorted(object_ids),
            "envelope_object_ids": [],
            "unresolved": True,
        }
    crossings = _envelope_crossings(
        (query.origin.x, query.origin.y),
        (query.endpoint.x, query.endpoint.y),
        z_m,
        obstacles,
    )
    if crossings:
        return {
            "status": CLASS_UNKNOWN,
            "cause": CAUSE_ENVELOPE_CROSSED_NO_HIT,
            "hit_count": 0,
            "object_ids": [],
            "envelope_object_ids": crossings,
            "unresolved": True,
        }
    return {
        "status": CLASS_CLEAR_AT_TESTED_QUERY,
        "cause": "NO_HITS_ON_TESTED_SEGMENT",
        "hit_count": 0,
        "object_ids": [],
        "envelope_object_ids": [],
        "unresolved": False,
    }


def combine_cell_status(
    *,
    base_status: str,
    base_cause: Optional[str],
    ground_status: str,
    ground_cause: Optional[str],
    horizontal_status: str,
    horizontal_cause: Optional[str],
    targeted_obstacle: bool,
    duplicate_conflict: bool,
    dynamic_actor_overlap_ids: Sequence[str],
    dynamic_hit_attribution: Optional[str] = None,
) -> tuple[str, Optional[str]]:
    if duplicate_conflict:
        return CLASS_UNKNOWN, "DUPLICATE_PROBE_CONFLICT"
    if (
        base_status == CLASS_KNOWN_OBSTACLE
        or horizontal_status == CLASS_KNOWN_OBSTACLE
        or targeted_obstacle
    ):
        if base_status == CLASS_KNOWN_OBSTACLE:
            return CLASS_KNOWN_OBSTACLE, base_cause or CAUSE_BODY_HEIGHT_RAY_HIT
        if horizontal_status == CLASS_KNOWN_OBSTACLE:
            return CLASS_KNOWN_OBSTACLE, horizontal_cause or CAUSE_BODY_HEIGHT_RAY_HIT
        return CLASS_KNOWN_OBSTACLE, "TARGETED_BODY_HEIGHT_HIT_IN_CELL"
    if dynamic_hit_attribution is not None:
        if dynamic_hit_attribution != ATTRIBUTION_EGO_CONFIRMED:
            return (
                CLASS_UNKNOWN,
                f"DYNAMIC_HIT_{dynamic_hit_attribution}",
            )
    elif dynamic_actor_overlap_ids:
        return CLASS_UNKNOWN, "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE"
    if base_status != CLASS_CLEAR_AT_TESTED_QUERY:
        return CLASS_UNKNOWN, base_cause or "VERTICAL_COLUMN_NOT_CLEAR"
    if ground_status != GROUND_VALID:
        return CLASS_UNKNOWN, f"GROUND_EVIDENCE_INVALID:{ground_cause}"
    if horizontal_status == CLASS_UNKNOWN:
        return CLASS_UNKNOWN, f"HORIZONTAL_EVIDENCE_UNKNOWN:{horizontal_cause}"
    return CLASS_CLEAR_AT_TESTED_QUERY, None


def _hit_records(query: RayQuery) -> tuple[HitRecord, ...]:
    return tuple(
        HitRecord(
            location=(hit.location.x, hit.location.y, hit.location.z),
            label=hit.label,
            label_repr=hit.label_repr,
            at_query_origin=hit.at_query_origin,
            candidate_object_ids=hit.candidate_object_ids,
            attribution=hit.attribution,
        )
        for hit in query.hits
    )


def _scene_object_geometry(scene_object: SceneObject) -> ScenarioObjectGeometry:
    box = scene_object.world_box
    return ScenarioObjectGeometry(
        object_id=scene_object.object_id,
        name=scene_object.name,
        z_span_m=tuple(round(value, 9) for value in box.z_span),
        x_span_m=tuple(round(value, 9) for value in box.x_span),
        y_span_m=tuple(round(value, 9) for value in box.y_span),
        source=scene_object.source_api,
    )


def _select_objects(
    objects: Sequence[SceneObject], region: Region, z_range: tuple[float, float]
) -> tuple[SceneObject, ...]:
    selected = []
    for obj in objects:
        box = obj.world_box
        if (
            box.x_span[1] < region.x_min
            or box.x_span[0] > region.x_max
            or box.y_span[1] < region.y_min
            or box.y_span[0] > region.y_max
            or box.z_span[1] < z_range[0]
            or box.z_span[0] > z_range[1]
        ):
            continue
        selected.append(obj)
    return tuple(selected)


def _bbox_intersects_square(
    box: SceneObject, cell: CaptureCell, resolution_m: float, margin_m: float
) -> bool:
    half = 0.5 * resolution_m + margin_m
    return (
        box.world_box.x_span[1] >= cell.x - half
        and box.world_box.x_span[0] <= cell.x + half
        and box.world_box.y_span[1] >= cell.y - half
        and box.world_box.y_span[0] <= cell.y + half
    )


def _object_body_overlap(box: SceneObject, lower: float, top: float) -> bool:
    return box.world_box.z_span[1] > lower and box.world_box.z_span[0] <= top


def _hit_in_cell_square(
    hit: RayHit, cell: CaptureCell, resolution_m: float
) -> bool:
    half = 0.5 * resolution_m
    return (
        cell.x - half - _EPS
        <= hit.location.x
        <= cell.x + half + _EPS
        and cell.y - half - _EPS
        <= hit.location.y
        <= cell.y + half + _EPS
    )


def _hit_attributed_solid(
    hit: RayHit, objects_by_id: Mapping[str, ScenarioObjectGeometry]
) -> bool:
    return any(
        objects_by_id.get(object_id) is not None
        and objects_by_id[object_id].is_solid
        for object_id in hit.candidate_object_ids
    )


def _obstacles_overlapping_square(
    obstacles: Sequence[ObstacleBox],
    cell: CaptureCell,
    resolution_m: float,
    lower_z_m: float,
    upper_z_m: float,
) -> list[str]:
    half = 0.5 * resolution_m
    found = []
    for obstacle in obstacles:
        if obstacle.z_span_m[1] <= lower_z_m or obstacle.z_span_m[0] > upper_z_m:
            continue
        if (
            obstacle.x_span_m[1] >= cell.x - half
            and obstacle.x_span_m[0] <= cell.x + half
            and obstacle.y_span_m[1] >= cell.y - half
            and obstacle.y_span_m[0] <= cell.y + half
        ):
            found.append(obstacle.object_id)
    return found


def _dedupe_probe_placements(
    candidates: Sequence[tuple[float, float]],
) -> list[tuple[float, float]]:
    """Drop repeated (through, z) pairs while preserving their first order."""

    seen: set[tuple[float, float]] = set()
    unique: list[tuple[float, float]] = []
    for candidate in candidates:
        key = (round(candidate[0], 9), round(candidate[1], 9))
        if key in seen:
            continue
        seen.add(key)
        unique.append(candidate)
    return unique


def _safe_probe_placement(
    box: Any,
    objects: Sequence[SceneObject],
    target_id: str,
    axis: str,
    z_m: float,
    margin_m: float = TARGETED_PROBE_MARGIN_M,
) -> tuple[float, float]:
    """Pick an axis-aligned targeted-probe (through, z) that is uniquely attributable.

    ``attribute_point`` maps a hit to every environment AABB that contains it,
    and the targeted ray is axis-aligned: every hit shares one fixed
    (through, z) pair (``through`` is the horizontal axis *not* spanned by the
    probe). If a *different* selected object's AABB also contains that pair, a
    legitimate hit lands inside two boxes and is reported ``AMBIGUOUS``.

    Only objects the ray can actually reach matter: a neighbour blocks the
    placement only when its AABB overlaps the probe *segment* (so its span on
    ``axis`` meets ``[span - margin, span + margin]``) in addition to sharing
    the ``(through, z)`` pair. Distant objects that merely project onto the
    same pair along the ray are ignored.

    We return the original centre placement unchanged whenever no reachable
    neighbour shares the pair (the common, non-overlapping case, so behaviour
    there is byte-identical), and otherwise search nearby placements -- raise
    ``z`` over a shorter neighbour (including just above each reachable
    neighbour's measured top), slide ``through`` past a narrower one, or do
    both at once (each blocker-top height crossed with the through offsets,
    since a height-only ray can still graze the target's own centre line) --
    for a pair whose ray physics actually identify the target.

    A candidate is accepted only when one (preferred) or both probe directions
    give a real line of sight to the target with every hit uniquely
    attributable. A neighbour that shares the pair but lies *behind* the
    target along the ray cannot make the first hit ambiguous, so it no longer
    vetoes a placement; an occluded direction cannot veto a direction that
    cleanly reaches the target either. When only single-direction placements
    exist, the highest one (over the blockers) wins, breaking ties by distance
    from both the centre line and the footprint edge. If no such pair exists
    the original centre placement is returned unchanged, and the caller still
    records the probe as unresolved. This helper only chooses the measurement
    ray; it never widens an acceptance rule or turns an unresolved probe into a
    resolved one without a real ray through the target.
    """

    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    z_span = z1 - z0
    z_inset = min(0.03, 0.25 * z_span) if z_span > 0 else 0.0
    z_lo, z_hi = z0 + z_inset, z1 - z_inset
    if z_lo > z_hi:
        z_lo = z_hi = 0.5 * (z0 + z1)
    z_center = min(max(z_m, z_lo), z_hi)

    if axis == "x":
        through_dim = "y"
        t0, t1 = y0, y1
        thin0, thin1 = x0, x1
    else:
        through_dim = "x"
        t0, t1 = x0, x1
        thin0, thin1 = y0, y1
    t_center = 0.5 * (t0 + t1)
    t_span = t1 - t0
    segment_lo = thin0 - margin_m - TARGETED_BBOX_TOLERANCE_M
    segment_hi = thin1 + margin_m + TARGETED_BBOX_TOLERANCE_M
    tol = TARGETED_BBOX_TOLERANCE_M

    def _shared(through_value: float, z_value: float) -> bool:
        for other in objects:
            if other.object_id == target_id:
                continue
            other_box = other.world_box
            span = (
                other_box.y_span
                if through_dim == "y"
                else other_box.x_span
            )
            other_z = other_box.z_span
            other_thin = (
                other_box.x_span if axis == "x" else other_box.y_span
            )
            if not (
                span[0] - tol <= through_value <= span[1] + tol
                and other_z[0] - tol <= z_value <= other_z[1] + tol
            ):
                continue
            # The ray only reaches objects whose span on the probe axis meets
            # the swept segment.
            if other_thin[1] < segment_lo or other_thin[0] > segment_hi:
                continue
            return True
        return False

    if not _shared(t_center, z_center):
        return t_center, z_center

    def _contains(
        other_box: Any, point: tuple[float, float, float], tolerance: float
    ) -> bool:
        return (
            other_box.x_span[0] - tolerance
            <= point[0]
            <= other_box.x_span[1] + tolerance
            and other_box.y_span[0] - tolerance
            <= point[1]
            <= other_box.y_span[1] + tolerance
            and other_box.z_span[0] - tolerance
            <= point[2]
            <= other_box.z_span[1] + tolerance
        )

    def _entry(
        other_box: Any,
        origin: tuple[float, float, float],
        direction: tuple[float, float, float],
        length_m: float,
    ) -> Optional[float]:
        low = (other_box.x_span[0], other_box.y_span[0], other_box.z_span[0])
        high = (other_box.x_span[1], other_box.y_span[1], other_box.z_span[1])
        t_min, t_max = -math.inf, math.inf
        for index in range(3):
            if abs(direction[index]) < 1e-12:
                if origin[index] < low[index] or origin[index] > high[index]:
                    return None
                continue
            first = (low[index] - origin[index]) / direction[index]
            second = (high[index] - origin[index]) / direction[index]
            if first > second:
                first, second = second, first
            t_min = max(t_min, first)
            t_max = min(t_max, second)
        if t_max < max(t_min, 0.0) or t_min > length_m:
            return None
        return max(t_min, 0.0)

    def _direction_clean(through_value: float, z_value: float, sign: float) -> bool:
        """True when this direction really reaches the target uniquely.

        Mirrors the production ray semantics without CARLA: an origin inside a
        box, an unattributed/ambiguous hit, or no hit inside the target all
        reject the direction. Only measured box spans are used, so the check
        is deterministic and works on the lightweight test stubs.
        """

        if axis == "x":
            if sign > 0:
                origin = (thin0 - margin_m, through_value, z_value)
                endpoint = (thin1 + margin_m, through_value, z_value)
            else:
                origin = (thin1 + margin_m, through_value, z_value)
                endpoint = (thin0 - margin_m, through_value, z_value)
        else:
            if sign > 0:
                origin = (through_value, thin0 - margin_m, z_value)
                endpoint = (through_value, thin1 + margin_m, z_value)
            else:
                origin = (through_value, thin1 + margin_m, z_value)
                endpoint = (through_value, thin0 - margin_m, z_value)
        # Only objects whose box shares the fixed (through, z) pair can be hit
        # or contain the origin; this keeps the per-candidate check bounded.
        ray_objects = []
        for other in objects:
            other_box = other.world_box
            span = (
                other_box.y_span if through_dim == "y" else other_box.x_span
            )
            if not (
                span[0] - tol <= through_value <= span[1] + tol
                and other_box.z_span[0] - tol
                <= z_value
                <= other_box.z_span[1] + tol
            ):
                continue
            if _contains(other_box, origin, 0.0):
                return False
            ray_objects.append(other)
        if not ray_objects:
            return False
        length_m = math.dist(origin, endpoint)
        if length_m <= 1e-9:
            return False
        direction = tuple(
            (endpoint[index] - origin[index]) / length_m for index in range(3)
        )
        reached_target = False
        for other in ray_objects:
            entry = _entry(other.world_box, origin, direction, length_m)
            if entry is None or entry <= 1e-6:
                continue
            point = tuple(
                origin[index] + direction[index] * entry for index in range(3)
            )
            containing = [
                item
                for item in ray_objects
                if _contains(item.world_box, point, 0.01)
            ]
            if not containing:
                return False
            if len(containing) > 1:
                volumes = sorted(
                    (item.world_box.x_span[1] - item.world_box.x_span[0])
                    * (item.world_box.y_span[1] - item.world_box.y_span[0])
                    * (item.world_box.z_span[1] - item.world_box.z_span[0])
                    for item in containing
                )
                smallest, second = volumes[0], volumes[1]
                if smallest <= 1e-12 or not smallest < 0.25 * second:
                    return False
            if _contains(box, point, tol):
                reached_target = True
        return reached_target

    candidates: list[tuple[float, float]] = [(t_center, z_center)]
    # Prefer climbing over a shorter neighbour before sliding sideways, so a
    # tall object keeps its through-coordinate and only its height changes.
    for fraction in (0.10, 0.20, 0.30, 0.40, 0.45, 0.50):
        candidates.append((t_center, min(z0 + fraction * z_span, z_hi)))
    through_offsets: list[float] = []
    for fraction in (
        0.05, 0.08, 0.10, 0.12, 0.16, 0.20, 0.24, 0.28, 0.32, 0.36, 0.40, 0.44, 0.48,
    ):
        through_offsets.append(t0 + fraction * t_span)
        through_offsets.append(t1 - fraction * t_span)
    for through_value in through_offsets:
        candidates.append((through_value, z_center))
    # A short neighbour caps the plain fractions at half the target height.
    # Enumerate just above each reachable neighbour's measured top so a tall
    # target can be probed over an adjacent barrier instead of falling back to
    # the occluded centre ray.
    blocker_tops: set[float] = set()
    for other in objects:
        if other.object_id == target_id:
            continue
        other_box = other.world_box
        span = other_box.y_span if through_dim == "y" else other_box.x_span
        if not (span[0] - tol <= t_center <= span[1] + tol):
            continue
        other_thin = other_box.x_span if axis == "x" else other_box.y_span
        if other_thin[1] < segment_lo or other_thin[0] > segment_hi:
            continue
        top = other_box.z_span[1] + tol + 1e-3
        if z_lo <= top <= z_hi:
            blocker_tops.add(round(top, 6))
    ordered_tops = sorted(blocker_tops)
    candidates.extend((t_center, top) for top in ordered_tops)
    # A blocker top alone only moves the ray vertically, leaving it on the
    # target's through centre line where it can still graze a surface
    # protrusion the environment AABB does not describe. Pair every measured
    # blocker-top height with the through offsets too, so "over the blocker AND
    # off the centre line" is an evaluated placement rather than an
    # unenumerated gap. The two dimensions used to be combined only with the
    # centre of the other, so this combination never reached the real probe.
    candidates.extend(
        (through_value, top)
        for top in ordered_tops
        for through_value in through_offsets
    )
    candidates = _dedupe_probe_placements(candidates)

    def _quarter_score(through_value: float) -> float:
        # Distance to the nearer quarter point of the through span, i.e. the
        # smaller of the distance to the centre line and to the closest
        # footprint edge; it peaks at the quarter points. A contested centre
        # line should resolve away from both the centroid (thin protrusions
        # graze it) and the footprint edge (adjacent geometry clips it).
        return min(
            abs(through_value - t_center),
            through_value - t0,
            t1 - through_value,
        )

    both_clean: Optional[tuple[float, float]] = None
    one_direction: list[tuple[float, float]] = []
    for through_value, z_value in candidates[1:]:
        if not (t0 <= through_value <= t1 and z0 <= z_value <= z1):
            continue
        forward = _direction_clean(through_value, z_value, 1.0)
        backward = _direction_clean(through_value, z_value, -1.0)
        if forward and backward:
            if both_clean is None:
                both_clean = (through_value, z_value)
            continue
        if forward or backward:
            one_direction.append((through_value, z_value))
    if both_clean is not None:
        return both_clean
    if one_direction:
        # Prefer the highest placement (fully over the blockers), then the one
        # furthest from both the centre line and the footprint edge.
        return max(
            one_direction,
            key=lambda item: (round(item[1], 6), _quarter_score(item[0])),
        )
    return t_center, z_center


def _hit_on_target_face(box: Any, location: Sequence[float]) -> bool:
    """True when a hit lies on (within tolerance of) one of the box faces."""

    distances = (
        abs(location[0] - box.x_span[0]),
        abs(location[0] - box.x_span[1]),
        abs(location[1] - box.y_span[0]),
        abs(location[1] - box.y_span[1]),
        abs(location[2] - box.z_span[0]),
        abs(location[2] - box.z_span[1]),
    )
    return min(distances) <= TARGETED_BBOX_TOLERANCE_M


def _targeted_unresolved(
    object_id: str,
    confirmed: bool,
    probe_records: Sequence[Mapping[str, Any]],
    *,
    box: Any = None,
) -> bool:
    """Fail-closed target identity from the real targeted probe records.

    A target is resolved only when a real ray hit its own box. An ambiguous
    hit that does not involve the target (``object_id`` absent from the
    candidate ids) is evidence about another structure and must not poison
    this target: that other structure is confirmed or rejected by its own
    probe. When the caller supplies the measured box, ambiguous hits involving
    the target are only decisive on the target's own faces; a hit deep inside
    the envelope is another structure inside a coarse AABB, not the target's
    surface. Unattributed hits inside the target's box and any probe error
    still leave the target UNKNOWN.
    """

    if not confirmed:
        return True
    if any(record.get("error") for record in probe_records):
        return True
    for record in probe_records:
        for hit in record.get("hits", ()):
            if hit.get("attribution") not in (
                ATTRIBUTION_AMBIGUOUS,
                ATTRIBUTION_NONE,
            ):
                continue
            if not hit.get("inside_target_bbox"):
                continue
            if hit.get("attribution") == ATTRIBUTION_NONE:
                return True
            if object_id not in (hit.get("candidate_object_ids") or ()):
                continue
            if box is not None:
                location = hit.get("location_m") or ()
                if len(location) != 3:
                    return True
                if not _hit_on_target_face(box, location):
                    continue
            return True
    return False


def _targeted_probe(
    world: Any,
    carla_module: Any,
    objects: Sequence[SceneObject],
    scene_object: SceneObject,
    *,
    direction_sign: float,
    margin_m: float,
    z_m: float,
    floor_z_m: float,
    timestamp_utc: str,
    run_id: str,
) -> tuple[RayQuery, dict]:
    box = scene_object.world_box
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    span_x = x1 - x0
    span_y = y1 - y0
    axis = "x" if span_x < span_y else "y"
    through_value, z_test = _safe_probe_placement(
        box, objects, scene_object.object_id, axis, z_m, margin_m
    )
    if axis == "x":
        origin = Vec3(x0 - margin_m, through_value, z_test)
        endpoint = Vec3(x1 + margin_m, through_value, z_test)
    else:
        origin = Vec3(through_value, y0 - margin_m, z_test)
        endpoint = Vec3(through_value, y1 + margin_m, z_test)
    if direction_sign < 0:
        origin, endpoint = endpoint, origin
    query = cast_ray_query(
        world,
        carla_module,
        query_id=(
            f"{run_id}_target_{scene_object.object_id}_{axis}_"
            f"{'minus_to_plus' if direction_sign > 0 else 'plus_to_minus'}"
        ),
        purpose="targeted_object",
        origin=origin,
        endpoint=endpoint,
        z_m=z_test,
        floor_z_m=floor_z_m,
        timestamp_utc=timestamp_utc,
        objects=objects,
    )
    confirmed = False
    hit_records = []
    for hit in query.hits:
        if hit.at_query_origin:
            continue
        inside_box = box.contains(hit.location, tolerance=TARGETED_BBOX_TOLERANCE_M)
        if inside_box:
            confirmed = True
        hit_records.append(
            {
                "location_m": hit.location.as_list(),
                "candidate_object_ids": list(hit.candidate_object_ids),
                "attribution": hit.attribution,
                "inside_target_bbox": inside_box,
            }
        )
    return query, {
        "object_id": scene_object.object_id,
        "name": scene_object.name,
        "query_id": query.query_id,
        "axis": axis,
        "through_axis": "y" if axis == "x" else "x",
        "through_m": round(through_value, 6),
        "z_m": round(z_test, 6),
        "ray_confirmed": confirmed,
        "hits": hit_records,
        "raw_hit_count": len(query.hits),
        "origin_inside_geometry": query.origin_inside_geometry,
        "error": query.error,
    }


@dataclass(frozen=True)
class CaptureResult:
    run_id: str
    timestamp_utc: str
    cells: tuple[Mapping[str, Any], ...]
    queries: tuple[Mapping[str, Any], ...]
    environment_objects: tuple[Mapping[str, Any], ...]
    dynamic_actors: tuple[Mapping[str, Any], ...]
    object_attribution: tuple[Mapping[str, Any], ...]
    untreated_cell_ids: tuple[str, ...]
    runtime: Mapping[str, Any]


def _query_record(
    query: RayQuery, *, run_id: str, cell: Optional[CaptureCell] = None,
    related_object_ids: Sequence[str] = (),
) -> dict:
    record = {
        **query.to_metadata(),
        "run_id": run_id,
        "cell_id": None if cell is None else cell.cell_id,
        "related_object_ids": list(related_object_ids),
    }
    return record


def capture_required_region(
    plan: CapturePlan,
    world: Any,
    carla_module: Any,
    *,
    run_id: str,
    timestamp_utc: str,
    duplicate_stride: int = 10,
    horizontal_margin_m: float = HORIZONTAL_SELECT_MARGIN_M,
    horizontal_max_half_span_m: float = HORIZONTAL_MAX_HALF_SPAN_M,
    targeted_margin_m: float = TARGETED_PROBE_MARGIN_M,
    max_cells: Optional[int] = None,
    progress: Optional[Any] = None,
    ground_hit_min_z_m: float = GROUND_HIT_MIN_Z_M,
    ground_hit_max_z_m: float = GROUND_HIT_MAX_Z_M,
    ground_probe_origin_z_m: float = GROUND_PROBE_ORIGIN_Z_M,
    ground_probe_endpoint_z_m: float = GROUND_PROBE_ENDPOINT_Z_M,
    object_select_z_range_m: tuple[float, float] = OBJECT_SELECT_Z_RANGE_M,
    targeted_probe_z_m: float = TARGETED_PROBE_Z_M,
    dynamic_identity_evidence: Optional[DynamicIdentityEvidence] = None,
    ego_actor_id: Optional[int] = None,
) -> CaptureResult:
    """Collect static geometry evidence with read-only CARLA calls only."""

    if duplicate_stride <= 0:
        raise ValueError("duplicate_stride must be positive")
    if horizontal_margin_m < 0.0:
        raise ValueError("horizontal_margin_m must be non-negative")
    if horizontal_max_half_span_m <= 0.0:
        raise ValueError("horizontal_max_half_span_m must be positive")
    if targeted_margin_m < 0.0:
        raise ValueError("targeted_margin_m must be non-negative")
    if ground_hit_min_z_m >= ground_hit_max_z_m:
        raise ValueError("ground hit band must have positive extent")
    if ground_probe_origin_z_m <= ground_probe_endpoint_z_m:
        raise ValueError("ground probe must point downward")
    if object_select_z_range_m[0] >= object_select_z_range_m[1]:
        raise ValueError("object select z range must have positive extent")
    if ego_actor_id is not None and type(ego_actor_id) is not int:
        raise ValueError("ego_actor_id must be an int or None")

    environment_objects = collect_environment_objects(world, carla_module)
    dynamic_actors = collect_dynamic_actors(world)
    bounds = plan.capture_bounds_m()
    region = Region(
        bounds[0] - CAPTURE_REGION_MARGIN_M,
        bounds[1] + CAPTURE_REGION_MARGIN_M,
        bounds[2] - CAPTURE_REGION_MARGIN_M,
        bounds[3] + CAPTURE_REGION_MARGIN_M,
    )
    scene_region = _select_objects(
        environment_objects, region, object_select_z_range_m
    )
    objects_by_id = {
        obj.object_id: _scene_object_geometry(obj) for obj in scene_region
    }

    # Targeted probes are per unique object, not per cell.
    targeted_objects = [
        obj
        for obj in scene_region
        if not obj.world_box.non_volumetric
        and _object_body_overlap(
            obj, plan.effective_body_lower_m, plan.body_top_m
        )
    ]
    targeted_evidence: dict[str, dict] = {}
    queries: list[dict] = []
    for scene_object in targeted_objects:
        probe_records = []
        probe_query_ids = []
        for sign in (1.0, -1.0):
            query, record = _targeted_probe(
                world,
                carla_module,
                scene_region,
                scene_object,
                direction_sign=sign,
                margin_m=targeted_margin_m,
                z_m=targeted_probe_z_m,
                floor_z_m=plan.ground_top_m,
                timestamp_utc=timestamp_utc,
                run_id=run_id,
            )
            queries.append(
                _query_record(
                    query,
                    run_id=run_id,
                    related_object_ids=(scene_object.object_id,),
                )
            )
            probe_records.append(record)
            probe_query_ids.append(query.query_id)
        hits = [
            hit
            for record in probe_records
            for hit in record["hits"]
        ]
        confirmed = any(record["ray_confirmed"] for record in probe_records)
        unresolved = _targeted_unresolved(
            scene_object.object_id,
            confirmed,
            probe_records,
            box=scene_object.world_box,
        )
        targeted_evidence[scene_object.object_id] = {
            "object_id": scene_object.object_id,
            "name": scene_object.name,
            "query_ids": probe_query_ids,
            "ray_confirmed": confirmed,
            "unresolved": unresolved,
            "hits": hits,
        }

    dynamic_boxes = tuple(
        (actor, actor.world_box) for actor in dynamic_actors
    )
    live_actor_boxes: dict[str, ActorBox] = {
        actor.object_id: ActorBox(
            actor_id=actor.object_id,
            type_id=actor.name,
            x_span=tuple(actor.world_box.x_span),
            y_span=tuple(actor.world_box.y_span),
            z_span=tuple(actor.world_box.z_span),
        )
        for actor in dynamic_actors
    }
    dynamic_actor_types: dict[str, str] = {
        actor.object_id: actor.name for actor in dynamic_actors
    }
    identity_evidence_digest: Optional[str] = None
    identity_frame_provenance: Optional[dict] = None
    if dynamic_identity_evidence is not None:
        identity_evidence_digest = dynamic_identity_evidence.evidence_digest()
        if dynamic_identity_evidence.frame_provenance is not None:
            identity_frame_provenance = (
                dynamic_identity_evidence.frame_provenance.to_metadata()
            )
    processed_cells = (
        len(plan.cells) if max_cells is None else min(max_cells, len(plan.cells))
    )
    cell_records: list[dict] = []
    untreated: list[str] = []
    for cell_index, cell in enumerate(plan.cells):
        if cell_index >= processed_cells:
            untreated.append(cell.cell_id)
            cell_records.append(
                {
                    **cell.to_metadata(),
                    "processed": False,
                    "run_id": run_id,
                    "evidence_timestamp_utc": timestamp_utc,
                    "raw_query_ids": [],
                    "final_status": CLASS_UNKNOWN,
                    "final_cause": "NOT_PROCESSED",
                    "boundary_xy_m": [
                        [round(x, 6), round(y, 6)]
                        for x, y in cell.boundary(plan.resolution_m)
                    ],
                }
            )
            continue

        cell_query_ids: list[str] = []
        vertical = cast_ray_query(
            world,
            carla_module,
            query_id=f"{run_id}_vcol_{cell.cell_id}",
            purpose="vertical_column",
            origin=Vec3(cell.x, cell.y, plan.vertical_origin_z_m),
            endpoint=Vec3(cell.x, cell.y, plan.vertical_endpoint_z_m),
            z_m=plan.vertical_origin_z_m,
            floor_z_m=plan.ground_top_m,
            timestamp_utc=timestamp_utc,
            objects=scene_region,
        )
        queries.append(_query_record(vertical, run_id=run_id, cell=cell))
        cell_query_ids.append(vertical.query_id)
        hits = _hit_records(vertical)
        column = classify_vertical_column(
            hits,
            ground_top_m=plan.ground_top_m,
            body_top_m=plan.body_top_m,
            objects_by_id=objects_by_id,
            body_lower_m=plan.effective_body_lower_m,
            origin_inside_geometry=vertical.origin_inside_geometry,
            error=vertical.error,
        )
        base_status, base_cause, envelope_ids = finalize_cell_status(
            column,
            x=cell.x,
            y=cell.y,
            lower_z_m=plan.effective_body_lower_m,
            upper_z_m=plan.body_top_m,
            known_obstacles=plan.obstacle_boxes,
            unknown_obstacles=(),
        )

        ground = cast_ray_query(
            world,
            carla_module,
            query_id=f"{run_id}_ground_{cell.cell_id}",
            purpose="ground_probe",
            origin=Vec3(cell.x, cell.y, ground_probe_origin_z_m),
            endpoint=Vec3(cell.x, cell.y, ground_probe_endpoint_z_m),
            z_m=ground_probe_origin_z_m,
            floor_z_m=plan.ground_top_m,
            timestamp_utc=timestamp_utc,
            objects=scene_region,
        )
        queries.append(_query_record(ground, run_id=run_id, cell=cell))
        cell_query_ids.append(ground.query_id)
        ground_evidence = classify_ground_query(
            ground,
            expected_ground_z_m=plan.ground_top_m,
            hit_min_z_m=ground_hit_min_z_m,
            hit_max_z_m=ground_hit_max_z_m,
            object_z_spans={
                object_id: item.z_span_m
                for object_id, item in objects_by_id.items()
            },
            body_lower_z_m=plan.effective_body_lower_m,
        )

        nearby_objects = [
            obj
            for obj in scene_region
            if not obj.world_box.non_volumetric
            and _object_body_overlap(
                obj, plan.effective_body_lower_m, plan.body_top_m
            )
            and _bbox_intersects_square(
                obj, cell, plan.resolution_m, horizontal_margin_m
            )
        ]
        cell_envelope_ids = _obstacles_overlapping_square(
            plan.obstacle_boxes,
            cell,
            plan.resolution_m,
            plan.effective_body_lower_m,
            plan.body_top_m,
        )
        horizontal_status = HORIZONTAL_NOT_REQUIRED
        horizontal_cause = None
        horizontal_records = []
        horizontal_query_ids = []
        horizontal_object_ids: set[str] = set()
        horizontal_height_status: dict[str, dict[str, int]] = {}
        unresolved_horizontal = False
        cell_obstacle_hits = 0
        cell_unattributed_hits = 0
        horizontal_query_error = False
        if nearby_objects:
            half = 0.5 * plan.resolution_m
            x_low = cell.x - HORIZONTAL_DEFAULT_HALF_SPAN_M
            x_high = cell.x + HORIZONTAL_DEFAULT_HALF_SPAN_M
            y_low = cell.y - HORIZONTAL_DEFAULT_HALF_SPAN_M
            y_high = cell.y + HORIZONTAL_DEFAULT_HALF_SPAN_M
            for obj in nearby_objects:
                x_low = min(x_low, obj.world_box.x_span[0] - 0.20)
                x_high = max(x_high, obj.world_box.x_span[1] + 0.20)
                y_low = min(y_low, obj.world_box.y_span[0] - 0.20)
                y_high = max(y_high, obj.world_box.y_span[1] + 0.20)
            x_low = max(x_low, cell.x - horizontal_max_half_span_m)
            x_high = min(x_high, cell.x + horizontal_max_half_span_m)
            y_low = max(y_low, cell.y - horizontal_max_half_span_m)
            y_high = min(y_high, cell.y + horizontal_max_half_span_m)
            x_low = min(x_low, cell.x - half)
            x_high = max(x_high, cell.x + half)
            y_low = min(y_low, cell.y - half)
            y_high = max(y_high, cell.y + half)
            for z in plan.horizontal_heights_m:
                for axis, origin, endpoint in (
                    (
                        "x",
                        Vec3(x_low, cell.y, z),
                        Vec3(x_high, cell.y, z),
                    ),
                    (
                        "y",
                        Vec3(cell.x, y_low, z),
                        Vec3(cell.x, y_high, z),
                    ),
                ):
                    query_id = f"{run_id}_h{axis}_{z:.2f}_{cell.cell_id}"
                    query = cast_ray_query(
                        world,
                        carla_module,
                        query_id=query_id,
                        purpose="horizontal_cross_section",
                        origin=origin,
                        endpoint=endpoint,
                        z_m=z,
                        floor_z_m=plan.ground_top_m,
                        timestamp_utc=timestamp_utc,
                        objects=scene_region,
                    )
                    queries.append(
                        _query_record(query, run_id=run_id, cell=cell)
                    )
                    horizontal_query_ids.append(query.query_id)
                    original_query_id = query.query_id
                    reverse_retry_query_id = None
                    # The cross-section span may be extended toward a nearby
                    # measured object.  If that puts the ray origin inside an
                    # unrelated static structure, the ray is still the same
                    # physical measurement in reverse: retry from the far end
                    # instead of failing the whole cell on an origin artifact.
                    if query.origin_inside_geometry and query.error is None:
                        reverse_query_id = f"{query_id}_rev"
                        reverse_query = cast_ray_query(
                            world,
                            carla_module,
                            query_id=reverse_query_id,
                            purpose=(
                                "horizontal_cross_section_reverse_origin_retry"
                            ),
                            origin=endpoint,
                            endpoint=origin,
                            z_m=z,
                            floor_z_m=plan.ground_top_m,
                            timestamp_utc=timestamp_utc,
                            objects=scene_region,
                        )
                        queries.append(
                            _query_record(
                                reverse_query, run_id=run_id, cell=cell
                            )
                        )
                        horizontal_query_ids.append(
                            reverse_query.query_id
                        )
                        reverse_retry_query_id = reverse_query.query_id
                        if not reverse_query.origin_inside_geometry:
                            query = reverse_query
                    classification = classify_horizontal_query(
                        query,
                        z_m=z,
                        body_lower_m=plan.effective_body_lower_m,
                        body_top_m=plan.body_top_m,
                        obstacles=plan.obstacle_boxes,
                        objects_by_id=objects_by_id,
                    )
                    query_cell_obstacle_hits = 0
                    query_cell_unattributed_hits = 0
                    for hit in query.hits:
                        if hit.at_query_origin:
                            continue
                        if not (
                            plan.effective_body_lower_m
                            < hit.location.z
                            <= plan.body_top_m
                        ):
                            continue
                        if not _hit_in_cell_square(
                            hit, cell, plan.resolution_m
                        ):
                            continue
                        if _hit_attributed_solid(hit, objects_by_id):
                            query_cell_obstacle_hits += 1
                        else:
                            query_cell_unattributed_hits += 1
                    cell_obstacle_hits += query_cell_obstacle_hits
                    cell_unattributed_hits += query_cell_unattributed_hits
                    if query.error is not None or query.origin_inside_geometry:
                        horizontal_query_error = True
                    horizontal_records.append(
                        {
                            "query_id": query.query_id,
                            "original_query_id": original_query_id,
                            "reverse_origin_retry_query_id": (
                                reverse_retry_query_id
                            ),
                            "axis": axis,
                            "height_m": round(z, 6),
                            "classification": classification,
                            "cell_obstacle_hit_count": query_cell_obstacle_hits,
                            "cell_unattributed_hit_count": (
                                query_cell_unattributed_hits
                            ),
                            "error": query.error,
                            "origin_inside_geometry": (
                                query.origin_inside_geometry
                            ),
                        }
                    )
                    horizontal_object_ids.update(classification["object_ids"])
                    height_key = f"{z:.2f}"
                    height_counts = horizontal_height_status.setdefault(
                        height_key, {}
                    )
                    height_counts[classification["status"]] = (
                        height_counts.get(classification["status"], 0) + 1
                    )
            if cell_obstacle_hits:
                horizontal_status = CLASS_KNOWN_OBSTACLE
                horizontal_cause = CAUSE_BODY_HEIGHT_RAY_HIT
            elif horizontal_query_error or cell_unattributed_hits:
                horizontal_status = CLASS_UNKNOWN
                horizontal_cause = (
                    "HORIZONTAL_QUERY_ERROR_OR_ORIGIN_INSIDE_GEOMETRY"
                    if horizontal_query_error
                    else "HORIZONTAL_BODY_HIT_UNATTRIBUTED_IN_CELL"
                )
                unresolved_horizontal = True
            else:
                horizontal_status = CLASS_CLEAR_AT_TESTED_QUERY
                horizontal_cause = None
        if cell_envelope_ids and horizontal_status != CLASS_KNOWN_OBSTACLE:
            horizontal_status = CLASS_UNKNOWN
            horizontal_cause = "CELL_SQUARE_OBSTACLE_ENVELOPE_OVERLAP"
            unresolved_horizontal = True

        targeted_obstacle_hits = 0
        targeted_query_ids: list[str] = []
        targeted_confirmed_ids: set[str] = set()
        targeted_unresolved_ids: set[str] = set()
        for obj in nearby_objects:
            evidence = targeted_evidence.get(obj.object_id)
            if evidence is None:
                continue
            targeted_query_ids.extend(evidence["query_ids"])
            if evidence["ray_confirmed"]:
                targeted_confirmed_ids.add(obj.object_id)
            if evidence["unresolved"]:
                targeted_unresolved_ids.add(obj.object_id)
            for hit in evidence["hits"]:
                location = hit["location_m"]
                if not (
                    plan.effective_body_lower_m
                    < location[2]
                    <= plan.body_top_m
                ):
                    continue
                if not (
                    cell.x - plan.resolution_m * 0.5 - _EPS
                    <= location[0]
                    <= cell.x + plan.resolution_m * 0.5 + _EPS
                    and cell.y - plan.resolution_m * 0.5 - _EPS
                    <= location[1]
                    <= cell.y + plan.resolution_m * 0.5 + _EPS
                ):
                    continue
                if any(
                    objects_by_id.get(object_id) is not None
                    and objects_by_id[object_id].is_solid
                    for object_id in hit["candidate_object_ids"]
                ):
                    targeted_obstacle_hits += 1

        dynamic_overlap_ids = [
            actor.object_id
            for actor, box in dynamic_boxes
            if box.z_span[1] > plan.effective_body_lower_m
            and box.z_span[0] <= plan.body_top_m
            and box.x_span[1] >= cell.x - plan.resolution_m * 0.5
            and box.x_span[0] <= cell.x + plan.resolution_m * 0.5
            and box.y_span[1] >= cell.y - plan.resolution_m * 0.5
            and box.y_span[0] <= cell.y + plan.resolution_m * 0.5
        ]
        dynamic_ego_overlap = bool(
            ego_actor_id is not None
            and str(ego_actor_id) in {str(value) for value in dynamic_overlap_ids}
        )
        dynamic_non_ego_overlap_ids = (
            []
            if ego_actor_id is None
            else [
                value
                for value in dynamic_overlap_ids
                if str(value) != str(ego_actor_id)
            ]
        )

        dynamic_attribution = None
        if dynamic_overlap_ids and dynamic_identity_evidence is not None:
            dynamic_attribution = dynamic_identity_evidence.classify_cell(
                x=cell.x,
                y=cell.y,
                resolution_m=plan.resolution_m,
                overlap_actor_ids=dynamic_overlap_ids,
                live_actor_boxes=live_actor_boxes,
                body_lower_m=plan.effective_body_lower_m,
                body_top_m=plan.body_top_m,
            )

        duplicate_performed = cell_index % duplicate_stride == 0
        duplicate_conflict = False
        duplicate_record = None
        if duplicate_performed:
            dup_vertical = cast_ray_query(
                world,
                carla_module,
                query_id=f"{run_id}_dup_vcol_{cell.cell_id}",
                purpose="duplicate_vertical_column",
                origin=Vec3(cell.x, cell.y, plan.vertical_origin_z_m),
                endpoint=Vec3(cell.x, cell.y, plan.vertical_endpoint_z_m),
                z_m=plan.vertical_origin_z_m,
                floor_z_m=plan.ground_top_m,
                timestamp_utc=timestamp_utc,
                objects=scene_region,
            )
            queries.append(
                _query_record(dup_vertical, run_id=run_id, cell=cell)
            )
            cell_query_ids.append(dup_vertical.query_id)
            dup_column = classify_vertical_column(
                _hit_records(dup_vertical),
                ground_top_m=plan.ground_top_m,
                body_top_m=plan.body_top_m,
                objects_by_id=objects_by_id,
                body_lower_m=plan.effective_body_lower_m,
                origin_inside_geometry=dup_vertical.origin_inside_geometry,
                error=dup_vertical.error,
            )
            dup_status, dup_cause, _ = finalize_cell_status(
                dup_column,
                x=cell.x,
                y=cell.y,
                lower_z_m=plan.effective_body_lower_m,
                upper_z_m=plan.body_top_m,
                known_obstacles=plan.obstacle_boxes,
                unknown_obstacles=(),
            )
            dup_ground = cast_ray_query(
                world,
                carla_module,
                query_id=f"{run_id}_dup_ground_{cell.cell_id}",
                purpose="duplicate_ground_probe",
                origin=Vec3(cell.x, cell.y, ground_probe_origin_z_m),
                endpoint=Vec3(cell.x, cell.y, ground_probe_endpoint_z_m),
                z_m=ground_probe_origin_z_m,
                floor_z_m=plan.ground_top_m,
                timestamp_utc=timestamp_utc,
                objects=scene_region,
            )
            queries.append(
                _query_record(dup_ground, run_id=run_id, cell=cell)
            )
            cell_query_ids.append(dup_ground.query_id)
            dup_ground_evidence = classify_ground_query(
                dup_ground,
                expected_ground_z_m=plan.ground_top_m,
                hit_min_z_m=ground_hit_min_z_m,
                hit_max_z_m=ground_hit_max_z_m,
                object_z_spans={
                    object_id: item.z_span_m
                    for object_id, item in objects_by_id.items()
                },
                body_lower_z_m=plan.effective_body_lower_m,
            )
            duplicate_conflict = (
                dup_status != base_status
                or dup_ground_evidence.status != ground_evidence.status
            )
            duplicate_record = {
                "performed": True,
                "query_ids": [dup_vertical.query_id, dup_ground.query_id],
                "vertical_status": dup_status,
                "vertical_cause": dup_cause,
                "ground_status": dup_ground_evidence.status,
                "ground_cause": dup_ground_evidence.cause,
                "status_matches_primary": dup_status == base_status,
                "ground_matches_primary": (
                    dup_ground_evidence.status == ground_evidence.status
                ),
                "conflict": duplicate_conflict,
            }

        bbox_overlap_confirmed_ids = sorted(
            {
                obj.object_id
                for obj in nearby_objects
                if _bbox_intersects_square(
                    obj, cell, plan.resolution_m, 0.0
                )
                and (
                    obj.object_id in horizontal_object_ids
                    or obj.object_id in targeted_confirmed_ids
                )
            }
        )
        if bbox_overlap_confirmed_ids and horizontal_status != CLASS_KNOWN_OBSTACLE:
            horizontal_status = CLASS_UNKNOWN
            horizontal_cause = "CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE"
            unresolved_horizontal = True

        targeted_unresolved = bool(targeted_unresolved_ids)
        if targeted_unresolved and horizontal_status != CLASS_KNOWN_OBSTACLE:
            if horizontal_status == CLASS_CLEAR_AT_TESTED_QUERY:
                horizontal_status = CLASS_UNKNOWN
                horizontal_cause = "TARGETED_OBJECT_MESH_UNRESOLVED"
        # The ego is not an obstacle to itself. When the only body-band dynamic
        # actor overlapping this cell is the ego (no non-ego overlap), the
        # dynamic-overlap unknown (e.g. a mesh-free collision-box corner) must
        # not survive: fall through to the *environment* evidence instead. Any
        # real environment body hit / unknown still wins above and below, and a
        # genuine non-ego overlap keeps the conservative dynamic-unknown branch.
        provenance_invalid = bool(
            dynamic_identity_evidence is not None
            and (
                not dynamic_identity_evidence.valid
                or (
                    dynamic_identity_evidence.frame_provenance is not None
                    and not dynamic_identity_evidence.frame_provenance.valid
                )
            )
        )
        ego_self_only = bool(
            dynamic_ego_overlap
            and not dynamic_non_ego_overlap_ids
            and not provenance_invalid
            and not (
                dynamic_attribution is not None
                and dynamic_attribution.classification in (
                    ATTRIBUTION_INVALID,
                    ATTRIBUTION_UNATTRIBUTED,
                    ATTRIBUTION_MIXED,
                    ATTRIBUTION_NON_EGO_CONFIRMED,
                )
            )
        )
        if ego_self_only:
            combine_overlap_ids: Sequence[str] = ()
            combine_dynamic_attribution = ATTRIBUTION_EGO_CONFIRMED
        else:
            combine_overlap_ids = dynamic_overlap_ids
            combine_dynamic_attribution = (
                None
                if dynamic_attribution is None
                else dynamic_attribution.classification
            )
        final_status, final_cause = combine_cell_status(
            base_status=base_status,
            base_cause=base_cause,
            ground_status=ground_evidence.status,
            ground_cause=ground_evidence.cause,
            horizontal_status=horizontal_status,
            horizontal_cause=horizontal_cause,
            targeted_obstacle=targeted_obstacle_hits > 0,
            duplicate_conflict=duplicate_conflict,
            dynamic_actor_overlap_ids=combine_overlap_ids,
            dynamic_hit_attribution=combine_dynamic_attribution,
        )
        unresolved_attribution = (
            column.unattributed_body_hits > 0
            or unresolved_horizontal
            or targeted_unresolved
            or (
                not ego_self_only
                and dynamic_attribution is not None
                and dynamic_attribution.classification
                not in (ATTRIBUTION_EGO_CONFIRMED, ATTRIBUTION_NO_OVERLAP)
            )
        )
        aabb_overlap_confirmed = bool(dynamic_overlap_ids)
        probe_present = dynamic_identity_evidence is not None
        attribution_classification = (
            None
            if dynamic_attribution is None
            else dynamic_attribution.classification
        )
        evidence_state = identity_evidence_state(
            attribution_classification,
            overlap_confirmed=aabb_overlap_confirmed,
            probe_present=probe_present,
        )
        boundary_xy = [
            [round(x, 6), round(y, 6)]
            for x, y in cell.boundary(plan.resolution_m)
        ]
        dynamic_cell_attribution = {
            "schema": "vln.carla.dynamic_actor_cell_attribution.v1",
            "cell_id": cell.cell_id,
            "ix": int(cell.ix),
            "iy": int(cell.iy),
            "center_xy_m": [round(cell.x, 6), round(cell.y, 6)],
            "boundary_xy_m": boundary_xy,
            "intersecting_actor_ids": list(dynamic_overlap_ids),
            "actor_types": {
                str(actor_id): dynamic_actor_types.get(str(actor_id), "UNKNOWN")
                for actor_id in dynamic_overlap_ids
            },
            "actor_geometry_refs": {
                str(actor_id): f"actor:{actor_id}"
                for actor_id in dynamic_overlap_ids
            },
            "aabb_overlap": {
                "status": (
                    "ACTOR_AABB_OVERLAP_CONFIRMED"
                    if aabb_overlap_confirmed
                    else "NO_ACTOR_AABB_OVERLAP"
                ),
                "overlap_actor_ids": list(dynamic_overlap_ids),
                "ego_overlap": bool(dynamic_ego_overlap),
                "non_ego_overlap_ids": list(dynamic_non_ego_overlap_ids),
                "note": (
                    "axis-aligned world box overlap with the cell square is "
                    "not a measured surface hit"
                ),
            },
            "semantic_hit_attribution": (
                {
                    "status": "EVIDENCE_PRESENT",
                    "classification": attribution_classification,
                    **dynamic_attribution.to_metadata(),
                }
                if dynamic_attribution is not None
                else {
                    "status": "NO_USABLE_IDENTITY_EVIDENCE",
                    "classification": None,
                }
            ),
            "identity_evidence_state": evidence_state,
            "probe_validity": {
                "evidence_present": probe_present,
                "global_valid": (
                    None
                    if dynamic_identity_evidence is None
                    else bool(dynamic_identity_evidence.valid)
                ),
                "probe_frame_before": (
                    None
                    if dynamic_identity_evidence is None
                    else int(dynamic_identity_evidence.frame_before)
                ),
                "probe_frame_after": (
                    None
                    if dynamic_identity_evidence is None
                    else int(dynamic_identity_evidence.frame_after)
                ),
                "frame_provenance": identity_frame_provenance,
            },
            "hit_evidence_ref": {
                "evidence_digest": identity_evidence_digest,
                "hit_indices": (
                    []
                    if dynamic_attribution is None
                    else list(dynamic_attribution.hit_indices)
                ),
            },
            "status_before_dynamic_attribution": base_status,
            "cause_before_dynamic_attribution": base_cause,
            "final_occupancy_status": final_status,
            "final_cause": final_cause,
            "original_unknown_cause": (
                base_cause
                if base_status == CLASS_UNKNOWN
                else (final_cause if final_status == CLASS_UNKNOWN else None)
            ),
            "unknown_preserved": True,
        }
        cell_records.append(
            {
                **cell.to_metadata(),
                "processed": True,
                "run_id": run_id,
                "evidence_timestamp_utc": timestamp_utc,
                "body_band_m": [
                    round(plan.effective_body_lower_m, 6),
                    round(plan.body_top_m, 6),
                ],
                "ground_surface_top_m": round(plan.ground_top_m, 6),
                "boundary_xy_m": [
                    [round(x, 6), round(y, 6)]
                    for x, y in cell.boundary(plan.resolution_m)
                ],
                "vertical_query": {
                    "query_id": vertical.query_id,
                    "status": column.status,
                    "cause": column.cause,
                    "body_object_ids": list(column.body_object_ids),
                    "envelope_object_ids": list(envelope_ids),
                    "raw_hit_count": len(vertical.hits),
                    "unattributed_body_hits": column.unattributed_body_hits,
                    "origin_inside_geometry": vertical.origin_inside_geometry,
                    "error": vertical.error,
                },
                "ground_query": ground_evidence.to_metadata(),
                "horizontal_evidence": {
                    "status": horizontal_status,
                    "cause": horizontal_cause,
                    "query_ids": horizontal_query_ids,
                    "query_count": len(horizontal_query_ids),
                    "heights_m": list(plan.horizontal_heights_m),
                    "axes": ["x", "y"] if horizontal_query_ids else [],
                    "height_status_counts": horizontal_height_status,
                    "object_ids": sorted(horizontal_object_ids),
                    "cell_square_envelope_object_ids": cell_envelope_ids,
                    "cell_bbox_overlap_confirmed_object_ids": (
                        bbox_overlap_confirmed_ids
                    ),
                    "nearby_object_ids": [obj.object_id for obj in nearby_objects],
                    "unresolved": unresolved_horizontal,
                    "records": horizontal_records,
                },
                "targeted_evidence": {
                    "query_ids": sorted(set(targeted_query_ids)),
                    "cell_body_height_hit_count": targeted_obstacle_hits,
                    "confirmed_object_ids": sorted(targeted_confirmed_ids),
                    "unresolved_object_ids": sorted(targeted_unresolved_ids),
                },
                "dynamic_actor_overlap_ids": dynamic_overlap_ids,
                "dynamic_ego_overlap": dynamic_ego_overlap,
                "dynamic_non_ego_overlap_ids": dynamic_non_ego_overlap_ids,
                "dynamic_hit_attribution": (
                    None
                    if dynamic_attribution is None
                    else dynamic_attribution.to_metadata()
                ),
                "dynamic_cell_attribution": dynamic_cell_attribution,
                "duplicate_probe": duplicate_record,
                "unresolved_attribution": unresolved_attribution,
                "raw_query_ids": cell_query_ids + sorted(set(targeted_query_ids)),
                "final_status": final_status,
                "final_cause": final_cause,
                "limitations": (
                    [
                        "0.20 m cell and discrete rays are not a continuous proof",
                        "world.cast_ray carries no actor id; static hit candidates "
                        "remain a bounding-box inference",
                        "dynamic actor identity comes from "
                        "sensor.lidar.ray_cast_semantic object_idx",
                        "dynamic occupancy at another time is not measured",
                    ]
                    if dynamic_identity_evidence is not None
                    else [
                        "0.20 m cell and discrete rays are not a continuous proof",
                        "bbox attribution is an inference, not a CARLA actor id",
                        "dynamic occupancy at another time is not measured",
                    ]
                ),
            }
        )
        if progress is not None and (cell_index + 1) % 50 == 0:
            progress(cell_index + 1, processed_cells)

    environment_records = []
    for obj in environment_objects:
        selected = obj in scene_region
        environment_records.append(
            {
                **scene_object_to_metadata(obj),
                "in_capture_region": selected,
                "z_extent_m": round(
                    obj.world_box.z_span[1] - obj.world_box.z_span[0], 6
                ),
                "is_flat": (
                    obj.world_box.z_span[1] - obj.world_box.z_span[0]
                )
                <= 0.05,
                "body_z_overlap": _object_body_overlap(
                    obj, plan.effective_body_lower_m, plan.body_top_m
                ),
                "targeted_probe": targeted_evidence.get(obj.object_id),
            }
        )

    attribution_records = []
    for obj in scene_region:
        evidence = targeted_evidence.get(obj.object_id)
        probe_required = (
            not obj.world_box.non_volumetric
            and _object_body_overlap(
                obj, plan.effective_body_lower_m, plan.body_top_m
            )
        )
        attribution_records.append(
            {
                "object_id": obj.object_id,
                "name": obj.name,
                "world_bounding_box": obj.world_box.to_metadata(),
                "body_z_overlap": _object_body_overlap(
                    obj, plan.effective_body_lower_m, plan.body_top_m
                ),
                "probe_required": probe_required,
                "targeted_probe": evidence,
                "ray_confirmed": (
                    False if evidence is None else evidence["ray_confirmed"]
                ),
                "unresolved": (
                    True
                    if probe_required and evidence is None
                    else (False if evidence is None else evidence["unresolved"])
                ),
            }
        )

    return CaptureResult(
        run_id=run_id,
        timestamp_utc=timestamp_utc,
        cells=tuple(cell_records),
        queries=tuple(queries),
        environment_objects=tuple(environment_records),
        dynamic_actors=tuple(scene_object_to_metadata(obj) for obj in dynamic_actors),
        object_attribution=tuple(attribution_records),
        untreated_cell_ids=tuple(untreated),
        runtime={
            "capture_region_m": [
                round(region.x_min, 6),
                round(region.x_max, 6),
                round(region.y_min, 6),
                round(region.y_max, 6),
            ],
            "environment_objects_total": len(environment_objects),
            "environment_objects_selected": len(scene_region),
            "dynamic_actors_total": len(dynamic_actors),
            "targeted_object_count": len(targeted_objects),
            "horizontal_margin_m": horizontal_margin_m,
            "horizontal_max_half_span_m": horizontal_max_half_span_m,
            "targeted_margin_m": targeted_margin_m,
            "duplicate_stride": duplicate_stride,
            "dynamic_identity_evidence": (
                None
                if dynamic_identity_evidence is None
                else dynamic_identity_evidence.to_metadata()
            ),
            "dynamic_identity_evidence_digest": identity_evidence_digest,
            "dynamic_identity_frame_provenance": identity_frame_provenance,
        },
    )


def summarize_capture(result: CaptureResult, plan: CapturePlan) -> dict:
    processed = [cell for cell in result.cells if cell.get("processed")]
    final_counts = {CLASS_CLEAR_AT_TESTED_QUERY: 0, CLASS_KNOWN_OBSTACLE: 0, CLASS_UNKNOWN: 0}
    cause_counts: dict[str, int] = {}
    for cell in result.cells:
        final_counts[cell["final_status"]] = (
            final_counts.get(cell["final_status"], 0) + 1
        )
        cause = cell.get("final_cause")
        cause_counts[str(cause)] = cause_counts.get(str(cause), 0) + 1
    purpose_counts: dict[str, int] = {}
    for query in result.queries:
        purpose = query["purpose"]
        purpose_counts[purpose] = purpose_counts.get(purpose, 0) + 1
    duplicate_cells = sum(
        1
        for cell in processed
        if isinstance(cell.get("duplicate_probe"), dict)
        and cell["duplicate_probe"].get("performed")
    )
    duplicate_conflicts = sum(
        1
        for cell in processed
        if isinstance(cell.get("duplicate_probe"), dict)
        and cell["duplicate_probe"].get("conflict")
    )
    unresolved = sum(1 for cell in processed if cell.get("unresolved_attribution"))
    dynamic_overlap = sum(
        1 for cell in processed if cell.get("dynamic_actor_overlap_ids")
    )
    dynamic_attribution_counts: dict[str, int] = {}
    identity_evidence_state_counts: dict[str, int] = {}
    for cell in processed:
        attribution = cell.get("dynamic_hit_attribution")
        record = cell.get("dynamic_cell_attribution")
        if isinstance(attribution, dict):
            key = str(attribution.get("classification"))
            dynamic_attribution_counts[key] = (
                dynamic_attribution_counts.get(key, 0) + 1
            )
        if isinstance(record, dict):
            state = str(record.get("identity_evidence_state"))
            identity_evidence_state_counts[state] = (
                identity_evidence_state_counts.get(state, 0) + 1
            )
    semantic_hit_attributed_cells = sum(
        identity_evidence_state_counts.get(state, 0)
        for state in (
            STATE_SEMANTIC_EGO,
            STATE_SEMANTIC_NON_EGO,
            STATE_SEMANTIC_STATIC_BODY,
            STATE_MIXED_IDENTITY,
        )
    )
    aabb_overlap_confirmed_cells = sum(
        1
        for cell in processed
        if isinstance(cell.get("dynamic_cell_attribution"), dict)
        and cell["dynamic_cell_attribution"].get("aabb_overlap", {}).get(
            "status"
        )
        == "ACTOR_AABB_OVERLAP_CONFIRMED"
    )
    ground_invalid = sum(
        1
        for cell in processed
        if cell.get("ground_query", {}).get("status") != GROUND_VALID
    )
    query_errors = sum(1 for query in result.queries if query.get("error"))
    role_counts: dict[str, int] = {}
    for cell in plan.cells:
        role_counts[cell.role] = role_counts.get(cell.role, 0) + 1
    confirmed_objects = sum(
        1 for item in result.object_attribution if item["ray_confirmed"]
    )
    unresolved_objects = sum(
        1 for item in result.object_attribution if item["unresolved"]
    )
    horizontal_height_status: dict[str, dict[str, int]] = {}
    for cell in processed:
        evidence = cell.get("horizontal_evidence", {})
        for height, counts in evidence.get("height_status_counts", {}).items():
            bucket = horizontal_height_status.setdefault(height, {})
            for status, count in counts.items():
                bucket[status] = bucket.get(status, 0) + count
    return {
        "manifest_capture_cell_count": len(plan.cells),
        "capture_role_counts": dict(sorted(role_counts.items())),
        "processed_cell_count": len(processed),
        "untreated_cell_count": len(result.untreated_cell_ids),
        "untreated_cell_ids": list(result.untreated_cell_ids),
        "new_capture_cell_count": sum(
            1 for cell in plan.cells if cell.status_before != CLASS_CLEAR_AT_TESTED_QUERY
        ),
        "clear_halo_control_cell_count_not_recaptured": len(plan.clear_halo_cells),
        "clear_halo_control_cell_ids_not_recaptured": [
            cell.cell_id for cell in plan.clear_halo_cells
        ],
        "duplicate_probe_cell_count": duplicate_cells,
        "vertical_ray_query_count": purpose_counts.get("vertical_column", 0),
        "ground_query_count": purpose_counts.get("ground_probe", 0),
        "horizontal_ray_query_count": purpose_counts.get(
            "horizontal_cross_section", 0
        ),
        "horizontal_height_status_counts": {
            height: dict(sorted(counts.items()))
            for height, counts in sorted(horizontal_height_status.items())
        },
        "targeted_object_probe_query_count": purpose_counts.get(
            "targeted_object", 0
        ),
        "duplicate_query_count": (
            purpose_counts.get("duplicate_vertical_column", 0)
            + purpose_counts.get("duplicate_ground_probe", 0)
        ),
        "query_count_by_purpose": dict(sorted(purpose_counts.items())),
        "query_error_count": query_errors,
        "clear_cell_count": final_counts.get(CLASS_CLEAR_AT_TESTED_QUERY, 0),
        "obstacle_cell_count": final_counts.get(CLASS_KNOWN_OBSTACLE, 0),
        "unknown_cell_count": final_counts.get(CLASS_UNKNOWN, 0),
        "final_status_counts": final_counts,
        "final_cause_counts": dict(sorted(cause_counts.items())),
        "unresolved_attribution_cell_count": unresolved,
        "duplicate_probe_conflict_cell_count": duplicate_conflicts,
        "dynamic_actor_overlap_cell_count": dynamic_overlap,
        "dynamic_aabb_overlap_confirmed_cell_count": (
            aabb_overlap_confirmed_cells
        ),
        "dynamic_semantic_hit_attributed_cell_count": (
            semantic_hit_attributed_cells
        ),
        "identity_evidence_state_counts": dict(
            sorted(identity_evidence_state_counts.items())
        ),
        "dynamic_hit_attribution_counts": dict(
            sorted(dynamic_attribution_counts.items())
        ),
        "unknown_preserved": True,
        "ground_evidence_invalid_cell_count": ground_invalid,
        "environment_object_count": len(result.environment_objects),
        "dynamic_actor_count": len(result.dynamic_actors),
        "targeted_object_count": len(result.object_attribution),
        "ray_confirmed_object_count": confirmed_objects,
        "unresolved_object_count": unresolved_objects,
        "runtime": dict(result.runtime),
    }
