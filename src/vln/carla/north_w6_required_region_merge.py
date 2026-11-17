"""Minimal offline merge of the w6 corridor and required-region evidence.

CAP-12-03-07-03-03-03A measured a 78x60 corridor grid at origin (-15.6, -17.4).
CAP-12-03-07-03-03-03C-02 measured 1,360 required-region cells on the same
0.20 m lattice. CAP-12-03-07-03-03-03B expects a complete rectangle with
non-negative indices (its measured grid was 104x80 at origin (-15.6, -21.4)).

This module copies both measured data sets onto that target grid. It does not
re-measure, reclassify, or promote any cell. A gap cell has no source and stays
``UNKNOWN``; an existing ``KNOWN_OBSTACLE`` is never replaced by ``CLEAR``; and
disagreeing sources become ``UNKNOWN`` with an explicit conflict reason instead
of last-write-wins.
"""

from __future__ import annotations

import hashlib
import json
import shutil
import tempfile
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_w6_corridor_geometry import (
    CLASS_CLEAR_AT_TESTED_QUERY as STATUS_CLEAR,
    CLASS_KNOWN_OBSTACLE as STATUS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN as STATUS_UNKNOWN,
    Grid,
)
from vln.carla.north_w6_required_region import (
    EvidenceFormatError,
    EvidenceHashMismatch,
    cell_id,
    sha256_file,
)
from vln.carla.north_w6_required_region_capture import (
    DEFAULT_C01_DIR as DEFAULT_INVENTORY_DIR,
    DEFAULT_CAPTURE_OUT_DIR as DEFAULT_CAPTURE_DIR,
    DEFAULT_CORRIDOR_03A_DIR as DEFAULT_CORRIDOR_DIR,
    DEFAULT_REASSESSMENT_DIR,
    load_capture_plan,
)

__all__ = [
    "DEFAULT_CAPTURE_DIR",
    "DEFAULT_CORRIDOR_DIR",
    "DEFAULT_INVENTORY_DIR",
    "DEFAULT_MERGE_OUT_DIR",
    "DEFAULT_REASSESSMENT_DIR",
    "EXPECTED_C01_MANIFEST_SHA256",
    "MERGE_RULE_ID",
    "MERGE_SCHEMA_VERSION",
    "MergeInput",
    "MergeResult",
    "MERGED_GRID",
    "MergedCell",
    "SourceCellRecord",
    "TASK_ID",
    "assemble_merged_grid",
    "build_merged_payloads",
    "load_capture_evidence",
    "load_corridor_evidence",
    "map_source_cell",
    "merge_required_region_evidence",
    "merge_statuses",
    "merged_grid_metadata",
    "verify_capture_output_hashes",
    "write_merged_evidence",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_MERGE_OUT_DIR = (
    _REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-12-03-07-03-03-03c"
    / "required_region_merged_r1"
)

TASK_ID = "CAP-12-03-07-03-03-03C-03"
MERGE_SCHEMA_VERSION = "cap-12-03-07-03-03-03c-03/1"
MERGE_RULE_ID = "cap-12-03-07-03-03-03c-03/conservative-status-merge/1"

EXPECTED_C01_MANIFEST_SHA256 = (
    "3172cc0d3622e24579b88884e18961f705120c22a29cf9fab6db5a7dc1c7542d"
)
C02_TASK_ID = "CAP-12-03-07-03-03-03C-02"

SOURCE_ROLE_03A = "original_corridor_measurement"
SOURCE_ROLE_C02 = "required_region_capture"
SOURCE_ROLES = {
    "03a": SOURCE_ROLE_03A,
    "c02": SOURCE_ROLE_C02,
}

MERGED_GRID = Grid(x0=-15.6, y0=-21.4, step_m=0.2, nx=104, ny=80)
SOURCE_GRID_ORIGIN = (-15.6, -17.4)
SOURCE_STEP_M = 0.2
SOURCE_INDEX_OFFSET_Y = 20

STATUSES = frozenset({STATUS_CLEAR, STATUS_KNOWN_OBSTACLE, STATUS_UNKNOWN})
CONFLICT_CLEAR_VS_OBSTACLE = "CLEAR_KNOWN_OBSTACLE_CONFLICT"
CONFLICT_CLEAR_VS_UNKNOWN = "CLEAR_UNKNOWN_CONFLICT"
OUTPUT_FILENAMES = (
    "path_corridor_classification.json",
    "corridor_geometry.json",
    "cell_provenance.json",
    "merge_summary.json",
    "merge_manifest.json",
)

_COORD_TOLERANCE = 1e-6


@dataclass(frozen=True)
class SourceCellRecord:
    source_key: str
    source_cell_id: str
    source_ix: int
    source_iy: int
    source_x_m: float
    source_y_m: float
    status: str
    cause: Optional[str]
    run_id: Optional[str]
    timestamp_utc: Optional[str]
    query_ids: Optional[tuple[str, ...]]
    source_file: str
    details: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class MergedCell:
    ix: int
    iy: int
    x_m: float
    y_m: float
    status: str
    sources: tuple[SourceCellRecord, ...]
    conflict_reason: Optional[str]

    @property
    def occupied_by_source(self) -> bool:
        return bool(self.sources)


@dataclass(frozen=True)
class MergeInput:
    role: str
    name: str
    path: str
    sha256: str

    def to_metadata(self) -> dict:
        return {
            "role": self.role,
            "name": self.name,
            "path": self.path,
            "sha256": self.sha256,
        }


@dataclass(frozen=True)
class MergeResult:
    corridor_dir: Path
    inventory_dir: Path
    capture_dir: Path
    cells: tuple[MergedCell, ...]
    grid: Grid
    counts: Mapping[str, int]
    source_status_counts: Mapping[str, Mapping[str, int]]
    inputs: tuple[MergeInput, ...]
    corridor_payload: Mapping[str, Any]
    corridor_geometry: Mapping[str, Any]
    capture_summary: Mapping[str, Any]
    capture_manifest_used: Mapping[str, Any]
    capture_cell_count: int
    c01_manifest_sha256: str
    capture_summary_sha256: str
    overlap_cell_count: int
    conflict_cell_count: int
    gap_cell_count: int
    historical_control_count: int
    historical_controls_used_as_c02_source: int
    content_digest: str

    @property
    def input_hashes(self) -> dict[str, str]:
        return {item.path: item.sha256 for item in self.inputs}


def _relative_key(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(path.resolve())


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _load_json(path: Path, name: str) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"missing {name}: {path}")
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise EvidenceFormatError(f"{name} does not contain a JSON object")
    return payload


def _int_field(record: Mapping[str, Any], key: str, name: str) -> int:
    value = record.get(key)
    if type(value) is not int:
        raise EvidenceFormatError(f"{name}.{key} must be an integer")
    return value


def _number_field(record: Mapping[str, Any], key: str, name: str) -> float:
    value = record.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise EvidenceFormatError(f"{name}.{key} must be a number")
    return float(value)


def _validate_status(status: object, name: str) -> str:
    value = str(status)
    if value not in STATUSES:
        raise EvidenceFormatError(f"{name} has unsupported status {value!r}")
    return value


def _validate_grid_coordinate(
    ix: int,
    iy: int,
    x: float,
    y: float,
    *,
    origin: tuple[float, float],
    step_m: float,
    name: str,
) -> None:
    expected_x = origin[0] + step_m * ix
    expected_y = origin[1] + step_m * iy
    if abs(x - expected_x) > _COORD_TOLERANCE or abs(y - expected_y) > _COORD_TOLERANCE:
        raise EvidenceFormatError(
            f"{name} coordinate does not match its grid: "
            f"({x}, {y}) != ({expected_x}, {expected_y})"
        )


def map_source_cell(
    ix: int,
    iy: int,
    x_m: float,
    y_m: float,
    *,
    source_key: str,
) -> tuple[int, int]:
    """Map a source-lattice cell to the 104x80 target grid.

    Both measured sources use origin (-15.6, -17.4). The target origin is four
    rows lower, so ``new_iy = old_iy + 20``. The world coordinate is checked
    against the target centre instead of trusting the index arithmetic.
    """

    if source_key not in SOURCE_ROLES:
        raise EvidenceFormatError(f"unknown source key {source_key!r}")
    new_ix = ix
    new_iy = iy + SOURCE_INDEX_OFFSET_Y
    if not 0 <= new_ix < MERGED_GRID.nx or not 0 <= new_iy < MERGED_GRID.ny:
        raise EvidenceFormatError(
            f"{source_key} cell ({ix}, {iy}) maps outside the merged grid: "
            f"({new_ix}, {new_iy})"
        )
    expected_x, expected_y = MERGED_GRID.center(new_ix, new_iy)
    if (
        abs(x_m - expected_x) > _COORD_TOLERANCE
        or abs(y_m - expected_y) > _COORD_TOLERANCE
    ):
        raise EvidenceFormatError(
            f"{source_key} cell ({ix}, {iy}) has world coordinate "
            f"({x_m}, {y_m}) but the merged grid expects "
            f"({expected_x}, {expected_y})"
        )
    return new_ix, new_iy


def merge_statuses(statuses: Sequence[str]) -> tuple[str, Optional[str]]:
    """Conservative merge of measured statuses.

    A confirmed obstacle is never erased. A clear cell is never combined with
    a disagreeing source into a clear result. UNKNOWN never becomes CLEAR.
    """

    validated = [_validate_status(status, "source") for status in statuses]
    unique = set(validated)
    if not unique:
        return STATUS_UNKNOWN, None
    if STATUS_KNOWN_OBSTACLE in unique:
        if STATUS_CLEAR in unique:
            return STATUS_UNKNOWN, CONFLICT_CLEAR_VS_OBSTACLE
        return STATUS_KNOWN_OBSTACLE, None
    if STATUS_CLEAR in unique:
        if unique == {STATUS_CLEAR}:
            return STATUS_CLEAR, None
        return STATUS_UNKNOWN, CONFLICT_CLEAR_VS_UNKNOWN
    return STATUS_UNKNOWN, None


def load_corridor_evidence(
    corridor_dir: str | Path = DEFAULT_CORRIDOR_DIR,
) -> tuple[dict, dict, list[SourceCellRecord], Grid]:
    corridor = Path(corridor_dir)
    cells_path = corridor / "path_corridor_classification.json"
    geometry_path = corridor / "corridor_geometry.json"
    config_path = corridor / "measurement_config.json"
    payload = _load_json(cells_path, "03A path_corridor_classification.json")
    geometry = _load_json(geometry_path, "03A corridor_geometry.json")
    _load_json(config_path, "03A measurement_config.json")

    if payload.get("schema_version") != "1":
        raise EvidenceFormatError("03A cell evidence schema_version must be '1'")
    grid_payload = geometry.get("grid")
    if not isinstance(grid_payload, dict):
        raise EvidenceFormatError("03A corridor_geometry.json has no grid")
    origin = grid_payload.get("origin_xy_m")
    if not isinstance(origin, list) or len(origin) != 2:
        raise EvidenceFormatError("03A grid.origin_xy_m is invalid")
    step_m = _number_field(grid_payload, "step_m", "03A grid")
    nx = _int_field(grid_payload, "nx", "03A grid")
    ny = _int_field(grid_payload, "ny", "03A grid")
    grid = Grid(x0=float(origin[0]), y0=float(origin[1]), step_m=step_m, nx=nx, ny=ny)
    declared_count = grid_payload.get("cell_count")
    if declared_count != grid.count:
        raise EvidenceFormatError("03A grid.cell_count does not match nx * ny")

    raw_cells = payload.get("cells")
    if not isinstance(raw_cells, list) or not raw_cells:
        raise EvidenceFormatError("03A cell evidence has no cells")
    if len(raw_cells) != grid.count:
        raise EvidenceFormatError("03A cell count does not match the declared grid")

    generated_utc = payload.get("generated_utc")
    source_file = _relative_key(cells_path)
    records: list[SourceCellRecord] = []
    seen: set[tuple[int, int]] = set()
    for index, cell in enumerate(raw_cells):
        name = f"03A cells[{index}]"
        if not isinstance(cell, dict):
            raise EvidenceFormatError(f"{name} is not an object")
        ix = _int_field(cell, "ix", name)
        iy = _int_field(cell, "iy", name)
        x = _number_field(cell, "x_m", name)
        y = _number_field(cell, "y_m", name)
        if not (0 <= ix < grid.nx and 0 <= iy < grid.ny):
            raise EvidenceFormatError(f"{name} index ({ix}, {iy}) is out of range")
        if (ix, iy) in seen:
            raise EvidenceFormatError(f"duplicate 03A cell index ({ix}, {iy})")
        seen.add((ix, iy))
        if cell.get("cell_index") != grid.index(ix, iy):
            raise EvidenceFormatError(f"{name} cell_index does not match its index")
        _validate_grid_coordinate(
            ix,
            iy,
            x,
            y,
            origin=(grid.x0, grid.y0),
            step_m=grid.step_m,
            name=name,
        )
        status = _validate_status(cell.get("status"), f"{name}.status")
        body_ids = cell.get("body_object_ids") or []
        envelope_ids = cell.get("envelope_object_ids") or []
        if not isinstance(body_ids, list) or not isinstance(envelope_ids, list):
            raise EvidenceFormatError(f"{name} object-id fields must be lists")
        records.append(
            SourceCellRecord(
                source_key="03a",
                source_cell_id=cell_id(ix, iy),
                source_ix=ix,
                source_iy=iy,
                source_x_m=x,
                source_y_m=y,
                status=status,
                cause=cell.get("cause"),
                run_id=None,
                timestamp_utc=generated_utc,
                query_ids=None,
                source_file=source_file,
                details={
                    "original_cell_index": cell.get("cell_index"),
                    "in_required_corridor": cell.get("in_required_corridor"),
                    "in_old_observed_envelope": cell.get("in_old_observed_envelope"),
                    "body_object_ids": list(body_ids),
                    "envelope_object_ids": list(envelope_ids),
                    "above_roof_min_z_m": cell.get("above_roof_min_z_m"),
                },
            )
        )
    if seen != {(ix, iy) for iy in range(grid.ny) for ix in range(grid.nx)}:
        raise EvidenceFormatError("03A cells do not cover a complete rectangle")
    return payload, geometry, records, grid


def verify_capture_output_hashes(
    summary: Mapping[str, Any], capture_dir: str | Path
) -> dict[str, str]:
    """Check the C02 summary's declared output hashes against real files."""

    capture = Path(capture_dir)
    declared = summary.get("output_file_sha256")
    listed = summary.get("output_files")
    if not isinstance(declared, dict) or not declared:
        raise EvidenceFormatError("C02 summary has no output_file_sha256")
    if not isinstance(listed, list) or not listed:
        raise EvidenceFormatError("C02 summary has no output_files")
    expected_names = {
        name
        for name in listed
        if isinstance(name, str) and name != "capture_summary.json"
    }
    if set(declared) != expected_names:
        raise EvidenceFormatError(
            "C02 output_file_sha256 does not cover exactly the declared "
            "output files except capture_summary.json"
        )
    verified: dict[str, str] = {}
    for name in sorted(declared):
        path = capture / name
        if not path.is_file():
            raise FileNotFoundError(f"missing C02 output file: {path}")
        actual = sha256_file(path)
        expected = str(declared[name]).lower()
        if actual.lower() != expected:
            raise EvidenceHashMismatch(
                f"C02 output hash mismatch for {name}: "
                f"expected={expected} actual={actual}"
            )
        verified[name] = actual
    return verified


def load_capture_evidence(
    capture_dir: str | Path = DEFAULT_CAPTURE_DIR,
    *,
    inventory_dir: str | Path = DEFAULT_INVENTORY_DIR,
    corridor_dir: str | Path = DEFAULT_CORRIDOR_DIR,
    reassessment_dir: str | Path = DEFAULT_REASSESSMENT_DIR,
) -> tuple[dict, dict, list[SourceCellRecord], int, str]:
    capture = Path(capture_dir)
    summary_path = capture / "capture_summary.json"
    evidence_path = capture / "cell_evidence.json"
    used_manifest_path = capture / "capture_manifest_used.json"
    summary = _load_json(summary_path, "C02 capture_summary.json")
    evidence = _load_json(evidence_path, "C02 cell_evidence.json")
    used_manifest = _load_json(
        used_manifest_path, "C02 capture_manifest_used.json"
    )

    plan = load_capture_plan(
        manifest_path=Path(inventory_dir) / "capture_manifest.json",
        c01_dir=inventory_dir,
        corridor_03a_dir=corridor_dir,
        reassessment_dir=reassessment_dir,
        expected_manifest_sha256=EXPECTED_C01_MANIFEST_SHA256,
    )
    if plan.manifest_sha256.lower() != EXPECTED_C01_MANIFEST_SHA256:
        raise EvidenceHashMismatch("C01 manifest hash mismatch")

    if summary.get("task_id") != C02_TASK_ID:
        raise EvidenceFormatError("C02 summary task_id is unexpected")
    if summary.get("source_manifest_sha256") != EXPECTED_C01_MANIFEST_SHA256:
        raise EvidenceHashMismatch("C02 summary does not reference the C01 manifest")
    if used_manifest.get("source_manifest_sha256") != EXPECTED_C01_MANIFEST_SHA256:
        raise EvidenceHashMismatch(
            "C02 capture_manifest_used does not reference the C01 manifest"
        )
    if summary.get("source_geometry_digest") != plan.geometry_digest:
        raise EvidenceHashMismatch("C02 summary geometry digest mismatch")
    if used_manifest.get("source_geometry_digest") != plan.geometry_digest:
        raise EvidenceHashMismatch("C02 used-manifest geometry digest mismatch")
    verify_capture_output_hashes(summary, capture)

    raw_cells = evidence.get("cells")
    if not isinstance(raw_cells, list) or not raw_cells:
        raise EvidenceFormatError("C02 cell evidence has no cells")
    if evidence.get("cell_count") != len(raw_cells):
        raise EvidenceFormatError("C02 cell_count does not match cells")
    if evidence.get("run_id") != summary.get("run_id"):
        raise EvidenceFormatError("C02 cell evidence run_id differs from summary")

    plan_cells = {capture_cell.cell_id: capture_cell for capture_cell in plan.cells}
    capture_ids = {cell.get("cell_id") for cell in raw_cells}
    if len(capture_ids) != len(raw_cells):
        raise EvidenceFormatError("C02 cell evidence contains duplicate ids")
    if capture_ids != set(plan_cells):
        raise EvidenceFormatError(
            "C02 captured cell ids do not match the validated capture plan"
        )
    control_ids = {control.cell_id for control in plan.clear_halo_cells}
    controls_used_as_source = len(control_ids & capture_ids)
    if controls_used_as_source:
        raise EvidenceFormatError(
            "historical CLEAR halo controls must not appear as C02 measurements"
        )
    declared_controls = summary.get("clear_halo_control_cell_ids_not_recaptured")
    if not isinstance(declared_controls, list) or set(declared_controls) != control_ids:
        raise EvidenceFormatError(
            "C02 summary historical-control ids do not match the C01 plan"
        )
    if summary.get("clear_halo_control_cell_count_not_recaptured") != len(
        control_ids
    ):
        raise EvidenceFormatError("C02 historical-control count is inconsistent")

    source_file = _relative_key(evidence_path)
    records: list[SourceCellRecord] = []
    status_counts: dict[str, int] = {}
    seen: set[tuple[int, int]] = set()
    for index, cell in enumerate(raw_cells):
        name = f"C02 cells[{index}]"
        if not isinstance(cell, dict):
            raise EvidenceFormatError(f"{name} is not an object")
        cell_identifier = cell.get("cell_id")
        if not isinstance(cell_identifier, str) or cell_identifier not in plan_cells:
            raise EvidenceFormatError(f"{name} has an unexpected cell_id")
        planned = plan_cells[cell_identifier]
        ix = _int_field(cell, "ix", name)
        iy = _int_field(cell, "iy", name)
        x = _number_field(cell, "x_m", name)
        y = _number_field(cell, "y_m", name)
        if ix != planned.ix or iy != planned.iy:
            raise EvidenceFormatError(f"{name} index differs from the C01 plan")
        if (ix, iy) in seen:
            raise EvidenceFormatError(f"duplicate C02 cell index ({ix}, {iy})")
        seen.add((ix, iy))
        _validate_grid_coordinate(
            ix,
            iy,
            x,
            y,
            origin=SOURCE_GRID_ORIGIN,
            step_m=SOURCE_STEP_M,
            name=name,
        )
        if cell.get("role") != planned.role:
            raise EvidenceFormatError(f"{name} role differs from the C01 plan")
        if cell.get("run_id") != summary.get("run_id"):
            raise EvidenceFormatError(f"{name} run_id differs from the summary")
        status = _validate_status(cell.get("final_status"), f"{name}.final_status")
        query_ids = cell.get("raw_query_ids")
        if not isinstance(query_ids, list) or any(
            not isinstance(query_id, str) or not query_id for query_id in query_ids
        ):
            raise EvidenceFormatError(f"{name}.raw_query_ids is invalid")
        timestamp = cell.get("evidence_timestamp_utc")
        if timestamp is not None and not isinstance(timestamp, str):
            raise EvidenceFormatError(f"{name}.evidence_timestamp_utc is invalid")
        records.append(
            SourceCellRecord(
                source_key="c02",
                source_cell_id=cell_identifier,
                source_ix=ix,
                source_iy=iy,
                source_x_m=x,
                source_y_m=y,
                status=status,
                cause=cell.get("final_cause"),
                run_id=cell.get("run_id"),
                timestamp_utc=timestamp,
                query_ids=tuple(sorted(query_ids)),
                source_file=source_file,
                details={
                    "role": cell.get("role"),
                    "region_id": cell.get("region_id"),
                    "missing_cause": cell.get("missing_cause"),
                    "status_before": cell.get("status_before"),
                    "unresolved_attribution": cell.get("unresolved_attribution"),
                    "dynamic_actor_overlap_ids": list(
                        cell.get("dynamic_actor_overlap_ids") or []
                    ),
                },
            )
        )
        status_counts[status] = status_counts.get(status, 0) + 1
    declared_counts = summary.get("final_status_counts")
    if not isinstance(declared_counts, dict):
        raise EvidenceFormatError("C02 summary has no final_status_counts")
    if status_counts != {str(key): int(value) for key, value in declared_counts.items()}:
        raise EvidenceFormatError(
            "C02 cell statuses do not match the summary final_status_counts"
        )
    summary_sha = sha256_file(summary_path)
    return summary, used_manifest, records, len(control_ids), summary_sha


def assemble_merged_grid(
    source_cells: Iterable[SourceCellRecord],
) -> tuple[tuple[MergedCell, ...], dict[str, int]]:
    buckets: dict[tuple[int, int], list[SourceCellRecord]] = {}
    for record in source_cells:
        new_ix, new_iy = map_source_cell(
            record.source_ix,
            record.source_iy,
            record.source_x_m,
            record.source_y_m,
            source_key=record.source_key,
        )
        bucket = buckets.setdefault((new_ix, new_iy), [])
        if any(existing.source_key == record.source_key for existing in bucket):
            raise EvidenceFormatError(
                f"duplicate {record.source_key} source for merged cell "
                f"({new_ix}, {new_iy})"
            )
        bucket.append(record)

    cells: list[MergedCell] = []
    counts = {STATUS_CLEAR: 0, STATUS_KNOWN_OBSTACLE: 0, STATUS_UNKNOWN: 0}
    gap_count = 0
    overlap_count = 0
    conflict_count = 0
    for iy in range(MERGED_GRID.ny):
        for ix in range(MERGED_GRID.nx):
            sources = tuple(
                sorted(
                    buckets.get((ix, iy), ()),
                    key=lambda record: (
                        record.source_key,
                        record.source_cell_id,
                    ),
                )
            )
            status, conflict = merge_statuses([record.status for record in sources])
            x, y = MERGED_GRID.center(ix, iy)
            cells.append(
                MergedCell(
                    ix=ix,
                    iy=iy,
                    x_m=x,
                    y_m=y,
                    status=status,
                    sources=sources,
                    conflict_reason=conflict,
                )
            )
            counts[status] += 1
            if not sources:
                gap_count += 1
            if len({record.source_key for record in sources}) > 1:
                overlap_count += 1
            if conflict is not None:
                conflict_count += 1
    return tuple(cells), {
        "clear": counts[STATUS_CLEAR],
        "known_obstacle": counts[STATUS_KNOWN_OBSTACLE],
        "unknown": counts[STATUS_UNKNOWN],
        "gap_cells": gap_count,
        "overlap_cells": overlap_count,
        "conflict_cells": conflict_count,
    }


def _content_digest(
    cells: Sequence[MergedCell], inputs: Sequence[MergeInput]
) -> str:
    payload = {
        "grid": {
            "origin_xy_m": [MERGED_GRID.x0, MERGED_GRID.y0],
            "step_m": MERGED_GRID.step_m,
            "nx": MERGED_GRID.nx,
            "ny": MERGED_GRID.ny,
        },
        "cells": [
            {
                "ix": cell.ix,
                "iy": cell.iy,
                "status": cell.status,
                "conflict_reason": cell.conflict_reason,
                "sources": [
                    [
                        source.source_key,
                        source.source_cell_id,
                        source.status,
                        source.cause,
                    ]
                    for source in cell.sources
                ],
            }
            for cell in cells
        ],
        "inputs": sorted(
            (item.role, item.name, item.path, item.sha256) for item in inputs
        ),
    }
    encoded = json.dumps(
        payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def _input_entries(
    corridor_dir: Path,
    inventory_dir: Path,
    capture_dir: Path,
    reassessment_dir: Path,
) -> tuple[MergeInput, ...]:
    entries = (
        ("c01", "c01_manifest", inventory_dir / "capture_manifest.json"),
        (
            "c01",
            "c01_required_region_summary",
            inventory_dir / "required_region_summary.json",
        ),
        ("c01", "c01_halo_cells", inventory_dir / "halo_cells.json"),
        ("c01", "c01_missing_cells", inventory_dir / "missing_cells.json"),
        (
            "03a",
            "03a_path_corridor_classification",
            corridor_dir / "path_corridor_classification.json",
        ),
        ("03a", "03a_corridor_geometry", corridor_dir / "corridor_geometry.json"),
        ("03a", "03a_measurement_config", corridor_dir / "measurement_config.json"),
        ("03a", "03a_summary", corridor_dir / "summary.json"),
        ("c02", "c02_capture_summary", capture_dir / "capture_summary.json"),
        ("c02", "c02_cell_evidence", capture_dir / "cell_evidence.json"),
        (
            "c02",
            "c02_capture_manifest_used",
            capture_dir / "capture_manifest_used.json",
        ),
        ("c02", "c02_capture_config", capture_dir / "capture_config.json"),
        ("c02", "c02_raw_queries", capture_dir / "raw_queries.json"),
        ("c02", "c02_object_attribution", capture_dir / "object_attribution.json"),
        ("c02", "c02_environment_objects", capture_dir / "environment_objects.json"),
        ("c02", "c02_dynamic_actors", capture_dir / "dynamic_actors.json"),
        ("reassessment", "obstacle_input", reassessment_dir / "obstacle_input.json"),
    )
    result: list[MergeInput] = []
    for role, name, path in entries:
        if not path.is_file():
            raise FileNotFoundError(f"missing required input {name}: {path}")
        result.append(
            MergeInput(
                role=role,
                name=name,
                path=_relative_key(path),
                sha256=sha256_file(path),
            )
        )
    return tuple(result)


def merge_required_region_evidence(
    *,
    corridor_dir: str | Path = DEFAULT_CORRIDOR_DIR,
    inventory_dir: str | Path = DEFAULT_INVENTORY_DIR,
    capture_dir: str | Path = DEFAULT_CAPTURE_DIR,
    reassessment_dir: str | Path = DEFAULT_REASSESSMENT_DIR,
) -> MergeResult:
    corridor = Path(corridor_dir)
    inventory = Path(inventory_dir)
    capture = Path(capture_dir)
    reassessment = Path(reassessment_dir)

    corridor_payload, corridor_geometry, records_03a, source_grid = (
        load_corridor_evidence(corridor)
    )
    if (
        abs(source_grid.x0 - SOURCE_GRID_ORIGIN[0]) > _COORD_TOLERANCE
        or abs(source_grid.y0 - SOURCE_GRID_ORIGIN[1]) > _COORD_TOLERANCE
        or abs(source_grid.step_m - SOURCE_STEP_M) > _COORD_TOLERANCE
    ):
        raise EvidenceFormatError("03A grid does not match the known source lattice")
    (
        capture_summary,
        capture_manifest_used,
        records_c02,
        control_count,
        capture_summary_sha256,
    ) = load_capture_evidence(
        capture,
        inventory_dir=inventory,
        corridor_dir=corridor,
        reassessment_dir=reassessment,
    )
    for record in records_c02:
        _validate_grid_coordinate(
            record.source_ix,
            record.source_iy,
            record.source_x_m,
            record.source_y_m,
            origin=SOURCE_GRID_ORIGIN,
            step_m=SOURCE_STEP_M,
            name=f"C02 {record.source_cell_id}",
        )

    cells, stats = assemble_merged_grid((*records_03a, *records_c02))
    if len(cells) != MERGED_GRID.count:
        raise EvidenceFormatError("merged cell count does not match the grid")
    seen = {(cell.ix, cell.iy) for cell in cells}
    if len(seen) != MERGED_GRID.count:
        raise EvidenceFormatError("merged grid contains duplicate indices")

    inputs = _input_entries(corridor, inventory, capture, reassessment)
    c01_manifest_sha = next(
        item.sha256 for item in inputs if item.name == "c01_manifest"
    )
    if c01_manifest_sha.lower() != EXPECTED_C01_MANIFEST_SHA256:
        raise EvidenceHashMismatch(
            "C01 manifest hash mismatch: "
            f"expected={EXPECTED_C01_MANIFEST_SHA256} actual={c01_manifest_sha}"
        )

    counts = {
        STATUS_CLEAR: stats["clear"],
        STATUS_KNOWN_OBSTACLE: stats["known_obstacle"],
        STATUS_UNKNOWN: stats["unknown"],
    }
    source_status_counts = {
        "03a": {
            status: sum(1 for record in records_03a if record.status == status)
            for status in sorted(STATUSES)
        },
        "c02": {
            status: sum(1 for record in records_c02 if record.status == status)
            for status in sorted(STATUSES)
        },
    }
    return MergeResult(
        corridor_dir=corridor,
        inventory_dir=inventory,
        capture_dir=capture,
        cells=cells,
        grid=MERGED_GRID,
        counts=counts,
        source_status_counts=source_status_counts,
        inputs=inputs,
        corridor_payload=corridor_payload,
        corridor_geometry=corridor_geometry,
        capture_summary=capture_summary,
        capture_manifest_used=capture_manifest_used,
        capture_cell_count=len(records_c02),
        c01_manifest_sha256=c01_manifest_sha,
        capture_summary_sha256=capture_summary_sha256,
        overlap_cell_count=stats["overlap_cells"],
        conflict_cell_count=stats["conflict_cells"],
        gap_cell_count=stats["gap_cells"],
        historical_control_count=control_count,
        historical_controls_used_as_c02_source=0,
        content_digest=_content_digest(cells, inputs),
    )


def merged_grid_metadata() -> dict:
    metadata = MERGED_GRID.to_metadata()
    metadata.update(
        {
            "index_bounds": {"ix": [0, MERGED_GRID.nx - 1], "iy": [0, MERGED_GRID.ny - 1]},
            "x_span_m": [
                round(MERGED_GRID.x0, 6),
                round(MERGED_GRID.x0 + (MERGED_GRID.nx - 1) * MERGED_GRID.step_m, 6),
            ],
            "y_span_m": [
                round(MERGED_GRID.y0, 6),
                round(MERGED_GRID.y0 + (MERGED_GRID.ny - 1) * MERGED_GRID.step_m, 6),
            ],
            "coverage_xy_m": [
                round(MERGED_GRID.x0 - 0.5 * MERGED_GRID.step_m, 6),
                round(
                    MERGED_GRID.x0
                    + (MERGED_GRID.nx - 1) * MERGED_GRID.step_m
                    + 0.5 * MERGED_GRID.step_m,
                    6,
                ),
                round(MERGED_GRID.y0 - 0.5 * MERGED_GRID.step_m, 6),
                round(
                    MERGED_GRID.y0
                    + (MERGED_GRID.ny - 1) * MERGED_GRID.step_m
                    + 0.5 * MERGED_GRID.step_m,
                    6,
                ),
            ],
            "coverage_note": (
                "Complete 104x80 rectangle required by the 03B loader; only "
                "cells with a non-empty source list carry measured evidence. "
                "This is not a new 03A measurement extent."
            ),
        }
    )
    return metadata


def _source_grid_metadata(geometry_payload: Mapping[str, Any], result: MergeResult) -> dict:
    source_grid = geometry_payload.get("grid")
    return {
        "03a": {
            "task_id": result.corridor_payload.get("task_id"),
            "file": "docs/evidence/cap-12-03-07-03-03-03a/run-01/"
            "path_corridor_classification.json",
            "sha256": next(
                item.sha256
                for item in result.inputs
                if item.name == "03a_path_corridor_classification"
            ),
            "grid": source_grid,
            "required_footprint_region": geometry_payload.get(
                "required_footprint_region"
            ),
            "scan_region": geometry_payload.get("scan_region"),
            "old_observed_envelope": geometry_payload.get("old_observed_envelope"),
            "required_corridor_cell_count": geometry_payload.get(
                "required_corridor_cell_count"
            ),
            "mapping": {
                "new_ix": "old_ix",
                "new_iy": "old_iy + 20",
                "world_coordinate_check": "target cell centre equals source cell centre",
            },
        },
        "c02": {
            "task_id": result.capture_summary.get("task_id"),
            "run_id": result.capture_summary.get("run_id"),
            "file": "docs/evidence/cap-12-03-07-03-03-03c/"
            "required_region_capture_r1/cell_evidence.json",
            "sha256": next(
                item.sha256
                for item in result.inputs
                if item.name == "c02_cell_evidence"
            ),
            "cell_count": result.capture_cell_count,
            "capture_region_m": result.capture_summary.get("runtime", {}).get(
                "capture_region_m"
            ),
            "grid": {
                "origin_xy_m": [SOURCE_GRID_ORIGIN[0], SOURCE_GRID_ORIGIN[1]],
                "step_m": SOURCE_STEP_M,
                "index_note": "C02 retained the source lattice, including negative iy",
            },
            "mapping": {
                "new_ix": "old_ix",
                "new_iy": "old_iy + 20",
                "world_coordinate_check": "target cell centre equals source cell centre",
            },
        },
    }


def _merge_provenance(result: MergeResult) -> dict:
    return {
        "merge_rule_id": MERGE_RULE_ID,
        "merge_schema_version": MERGE_SCHEMA_VERSION,
        "sources": {
            "03a": {
                "role": SOURCE_ROLE_03A,
                "cell_count": sum(
                    1 for cell in result.cells for source in cell.sources
                    if source.source_key == "03a"
                ),
            },
            "c02": {
                "role": SOURCE_ROLE_C02,
                "cell_count": result.capture_cell_count,
            },
        },
        "historical_clear_halo_controls": {
            "count": result.historical_control_count,
            "used_as_c02_source": result.historical_controls_used_as_c02_source,
            "identity": (
                "Inherited historical CLEAR controls retained by C01; they are "
                "not new C02 measurements and were not merged as C02 sources."
            ),
        },
        "mapping": {
            "source_origin_xy_m": [SOURCE_GRID_ORIGIN[0], SOURCE_GRID_ORIGIN[1]],
            "target_origin_xy_m": [MERGED_GRID.x0, MERGED_GRID.y0],
            "step_m": MERGED_GRID.step_m,
            "index_offset_iy": SOURCE_INDEX_OFFSET_Y,
        },
        "overlap_cell_count": result.overlap_cell_count,
        "conflict_cell_count": result.conflict_cell_count,
        "gap_cell_count": result.gap_cell_count,
        "content_digest": result.content_digest,
    }


def _compact_source(source: SourceCellRecord) -> dict:
    return {
        "source": source.source_key,
        "source_role": SOURCE_ROLES[source.source_key],
        "source_cell_id": source.source_cell_id,
        "source_status": source.status,
        "source_index": {"ix": source.source_ix, "iy": source.source_iy},
        "source_file": source.source_file,
    }


def _cell_payload(cell: MergedCell) -> dict:
    payload = {
        "cell_index": MERGED_GRID.index(cell.ix, cell.iy),
        "cell_id": cell_id(cell.ix, cell.iy),
        "ix": cell.ix,
        "iy": cell.iy,
        "x_m": round(cell.x_m, 6),
        "y_m": round(cell.y_m, 6),
        "status": cell.status,
        "cause": cell.conflict_reason,
        "conflict": cell.conflict_reason is not None,
        "source_count": len(cell.sources),
        "source_roles": sorted({SOURCE_ROLES[source.source_key] for source in cell.sources}),
        "sources": [_compact_source(source) for source in cell.sources],
    }
    original_03a = next(
        (source for source in cell.sources if source.source_key == "03a"), None
    )
    if original_03a is not None:
        payload["original_03a"] = {
            "cell_index": original_03a.details.get("original_cell_index"),
            "iy": original_03a.source_iy,
            "cause": original_03a.cause,
            "in_required_corridor": original_03a.details.get(
                "in_required_corridor"
            ),
            "in_old_observed_envelope": original_03a.details.get(
                "in_old_observed_envelope"
            ),
            "body_object_ids": list(
                original_03a.details.get("body_object_ids") or []
            ),
            "envelope_object_ids": list(
                original_03a.details.get("envelope_object_ids") or []
            ),
            "above_roof_min_z_m": original_03a.details.get("above_roof_min_z_m"),
        }
    return payload


def _classification_payload(result: MergeResult, generated_utc: str) -> dict:
    counts = result.counts
    return {
        "schema_version": "1",
        "merge_schema_version": MERGE_SCHEMA_VERSION,
        "merge_rule_id": MERGE_RULE_ID,
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "carla": result.corridor_payload.get("carla"),
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "input_evidence_dirs": {
            "03a": str(result.corridor_dir),
            "c01": str(result.inventory_dir),
            "c02": str(result.capture_dir),
        },
        "measurement_method": (
            "offline merge of existing CAP-12-03-07-03-03-03A and "
            "CAP-12-03-07-03-03-03C-02 measurements; no new CARLA query"
        ),
        "coordinate_frame": result.corridor_payload.get("coordinate_frame"),
        "file": "path_corridor_classification.json",
        "purpose": (
            "03B-compatible 104x80 cell status grid built from measured 03A "
            "and C02 cells; gap cells are UNKNOWN with no source"
        ),
        "rules": {
            "merge_rule_id": MERGE_RULE_ID,
            "source_03a_rules": result.corridor_payload.get("rules"),
            "clear_vs_obstacle": "UNKNOWN with conflict",
            "clear_vs_unknown": "UNKNOWN with conflict",
            "obstacle_vs_unknown": "KNOWN_OBSTACLE",
            "unknown_never_promoted_to_clear": True,
            "gap_cells": "UNKNOWN with an empty source list",
        },
        "grid": merged_grid_metadata(),
        "source_grids": _source_grid_metadata(result.corridor_geometry, result),
        "cell_status_counts": {
            "merged_grid": {
                "KNOWN_CLEAR_AT_TESTED_QUERY": counts[STATUS_CLEAR],
                "KNOWN_OBSTACLE": counts[STATUS_KNOWN_OBSTACLE],
                "UNKNOWN": counts[STATUS_UNKNOWN],
            },
            "source_03a_original": result.corridor_payload.get("cell_status_counts"),
            "source_c02_original": result.capture_summary.get(
                "final_status_counts"
            ),
        },
        "unknown_ranges_03a": result.corridor_payload.get("unknown_ranges"),
        "cells": [_cell_payload(cell) for cell in result.cells],
        "cell_provenance_file": "cell_provenance.json",
        "merge_provenance": _merge_provenance(result),
    }


def _geometry_payload(result: MergeResult, generated_utc: str) -> dict:
    payload = json.loads(json.dumps(result.corridor_geometry))
    payload.update(
        {
            "merge_schema_version": MERGE_SCHEMA_VERSION,
            "merge_rule_id": MERGE_RULE_ID,
            "task_id": TASK_ID,
            "generated_utc": generated_utc,
            "file": "corridor_geometry.json",
            "purpose": (
                "03B-compatible merged corridor grid that preserves the 03A "
                "geometry metadata and records the C02 capture coverage"
            ),
            "grid": merged_grid_metadata(),
            "grid_role_note": (
                "The top-level grid describes the merged 104x80 index rectangle, "
                "not a new measurement extent. Source measurement grids remain "
                "under source_geometry."
            ),
            "source_geometry": _source_grid_metadata(payload, result),
            "merged_coverage_region": {
                "x_span_m": merged_grid_metadata()["x_span_m"],
                "y_span_m": merged_grid_metadata()["y_span_m"],
                "coverage_xy_m": merged_grid_metadata()["coverage_xy_m"],
            },
            "merge_provenance": _merge_provenance(result),
        }
    )
    return payload


def _source_provenance(source: SourceCellRecord, conflict: Optional[str]) -> dict:
    payload = {
        "source": source.source_key,
        "source_role": SOURCE_ROLES[source.source_key],
        "source_cell_id": source.source_cell_id,
        "source_ix": source.source_ix,
        "source_iy": source.source_iy,
        "source_status": source.status,
        "source_cause": source.cause,
        "source_run_id": source.run_id,
        "source_timestamp_utc": source.timestamp_utc,
        "source_query_ids": (
            None if source.query_ids is None else list(source.query_ids)
        ),
        "source_file": source.source_file,
        "conflict_reason": None,
    }
    payload.update(dict(source.details))
    return payload


def _provenance_payload(result: MergeResult, generated_utc: str) -> dict:
    cells = []
    for cell in result.cells:
        sources = []
        for source in cell.sources:
            source_payload = _source_provenance(source, cell.conflict_reason)
            if len(cell.sources) > 1:
                source_payload["conflict_reason"] = cell.conflict_reason
            else:
                source_payload["conflict_reason"] = None
            sources.append(source_payload)
        cells.append(
            {
                "merged_cell_id": cell_id(cell.ix, cell.iy),
                "merged_ix": cell.ix,
                "merged_iy": cell.iy,
                "world_x_m": round(cell.x_m, 6),
                "world_y_m": round(cell.y_m, 6),
                "merged_status": cell.status,
                "conflict_reason": cell.conflict_reason,
                "gap_cell": not cell.sources,
                "sources": sources,
            }
        )
    completed_sources = sum(1 for cell in result.cells if cell.sources)
    return {
        "schema_version": "1",
        "merge_schema_version": MERGE_SCHEMA_VERSION,
        "merge_rule_id": MERGE_RULE_ID,
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "file": "cell_provenance.json",
        "coordinate_frame": result.corridor_payload.get("coordinate_frame"),
        "grid": merged_grid_metadata(),
        "source_files": [item.to_metadata() for item in result.inputs],
        "summary": {
            "merged_cell_count": len(result.cells),
            "cells_with_source": completed_sources,
            "gap_cell_count": result.gap_cell_count,
            "overlap_cell_count": result.overlap_cell_count,
            "conflict_cell_count": result.conflict_cell_count,
            "content_digest": result.content_digest,
        },
        "cells": cells,
    }


def _summary_payload(result: MergeResult, generated_utc: str) -> dict:
    return {
        "schema_version": "1",
        "merge_schema_version": MERGE_SCHEMA_VERSION,
        "merge_rule_id": MERGE_RULE_ID,
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "file": "merge_summary.json",
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "grid": merged_grid_metadata(),
        "mapping_rules": _merge_provenance(result)["mapping"],
        "source_cell_counts": {
            "03a": sum(
                1 for cell in result.cells for source in cell.sources
                if source.source_key == "03a"
            ),
            "c02": result.capture_cell_count,
        },
        "source_status_counts": {
            key: dict(value) for key, value in result.source_status_counts.items()
        },
        "merged_status_counts": {
            "KNOWN_CLEAR_AT_TESTED_QUERY": result.counts[STATUS_CLEAR],
            "KNOWN_OBSTACLE": result.counts[STATUS_KNOWN_OBSTACLE],
            "UNKNOWN": result.counts[STATUS_UNKNOWN],
        },
        "merged_cell_count": len(result.cells),
        "gap_cell_count": result.gap_cell_count,
        "overlap_cell_count": result.overlap_cell_count,
        "conflict_cell_count": result.conflict_cell_count,
        "provenance": {
            "file": "cell_provenance.json",
            "cell_count": len(result.cells),
            "cells_with_source": len(result.cells) - result.gap_cell_count,
            "complete": all(
                source.source_cell_id
                and source.source_file
                and SOURCE_ROLES[source.source_key] in SOURCE_ROLES.values()
                and source.status in STATUSES
                for cell in result.cells
                for source in cell.sources
            ),
        },
        "historical_clear_halo_controls": {
            "count": result.historical_control_count,
            "used_as_c02_source": result.historical_controls_used_as_c02_source,
        },
        "input_hashes": {item.path: item.sha256 for item in result.inputs},
        "c01_manifest_sha256": result.c01_manifest_sha256,
        "c02_capture_summary_sha256": result.capture_summary_sha256,
        "content_digest": result.content_digest,
        "answers": {
            "merge_executed": True,
            "connector_search_executed": False,
            "connector_feasibility_decided": False,
            "carla_connected": False,
            "taichu_called": False,
            "agent_kernel_changed": False,
            "source_evidence_modified": False,
        },
        "limitations": [
            "A merged status is only the conservative combination of the two "
            "source measurements; it is not a new measurement.",
            "Gap cells have no source and remain UNKNOWN.",
            "0.20 m cells and discrete rays are not a continuous swept-volume proof.",
            "A successful 03B loader read is not a connector feasibility result.",
        ],
    }


def build_merged_payloads(
    result: MergeResult, *, generated_utc: Optional[str] = None
) -> dict[str, dict]:
    timestamp = generated_utc or _utc_now()
    return {
        "path_corridor_classification.json": _classification_payload(
            result, timestamp
        ),
        "corridor_geometry.json": _geometry_payload(result, timestamp),
        "cell_provenance.json": _provenance_payload(result, timestamp),
        "merge_summary.json": _summary_payload(result, timestamp),
    }


def _write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=False) + "\n",
        encoding="utf-8",
    )


def write_merged_evidence(
    result: MergeResult,
    out_dir: str | Path = DEFAULT_MERGE_OUT_DIR,
    *,
    generated_utc: Optional[str] = None,
) -> dict:
    """Write the merged evidence atomically and return its manifest.

    A non-empty output directory is never overwritten. Files are first written
    and hashed in a sibling temporary directory, then the whole directory is
    moved into place.
    """

    output = Path(out_dir)
    if output.exists():
        if not output.is_dir():
            raise FileExistsError(f"output path is not a directory: {output}")
        if any(output.iterdir()):
            raise FileExistsError(
                f"refusing to overwrite non-empty output directory: {output}"
            )
    output.parent.mkdir(parents=True, exist_ok=True)
    timestamp = generated_utc or _utc_now()
    payloads = build_merged_payloads(result, generated_utc=timestamp)
    temporary = Path(
        tempfile.mkdtemp(prefix=f".{output.name}.tmp-", dir=str(output.parent))
    )
    try:
        for name in (
            "path_corridor_classification.json",
            "corridor_geometry.json",
            "cell_provenance.json",
            "merge_summary.json",
        ):
            _write_json(temporary / name, payloads[name])
        output_hashes = {
            name: sha256_file(temporary / name)
            for name in (
                "path_corridor_classification.json",
                "corridor_geometry.json",
                "cell_provenance.json",
                "merge_summary.json",
            )
        }
        manifest = {
            "schema_version": "1",
            "merge_schema_version": MERGE_SCHEMA_VERSION,
            "merge_rule_id": MERGE_RULE_ID,
            "task_id": TASK_ID,
            "generated_utc": timestamp,
            "file": "merge_manifest.json",
            "read_only": True,
            "offline": True,
            "carla_connection": False,
            "vehicle_motion": False,
            "taichu_call": False,
            "agent_kernel_change": False,
            "production_planner_change": False,
            "inputs": [item.to_metadata() for item in result.inputs],
            "c01_manifest_expected_sha256": EXPECTED_C01_MANIFEST_SHA256,
            "c01_manifest_actual_sha256": result.c01_manifest_sha256,
            "c02_capture_summary_sha256": result.capture_summary_sha256,
            "grid": merged_grid_metadata(),
            "mapping_rules": _merge_provenance(result)["mapping"],
            "status_semantics": {
                "clear": STATUS_CLEAR,
                "known_obstacle": STATUS_KNOWN_OBSTACLE,
                "unknown": STATUS_UNKNOWN,
            },
            "outputs": [
                {"file": name, "sha256": output_hashes[name]}
                for name in (
                    "path_corridor_classification.json",
                    "corridor_geometry.json",
                    "cell_provenance.json",
                    "merge_summary.json",
                )
            ],
            "content_digest": result.content_digest,
            "source_evidence_modified": False,
            "connector_search_executed": False,
        }
        _write_json(temporary / "merge_manifest.json", manifest)
        temporary.chmod(0o775)
        if output.exists():
            output.rmdir()
        temporary.rename(output)
    except BaseException:
        shutil.rmtree(temporary, ignore_errors=True)
        raise
    return manifest
