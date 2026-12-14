"""Runtime occupancy snapshots from the production CARLA observation path.

The planning grid used by the connector evaluators is produced by the CARLA
ray-cast capture (:mod:`vln.carla.north_w6_required_region_capture`) and the
conservative merge (:mod:`vln.carla.north_w6_f_merge`). This module turns that
runtime evidence into a :class:`~vln.carla.north_w6_connector_search.CellGrid`
plus explicit provenance, and keeps the two fail-closed rules:

* a cell that was **not observed** is ``UNKNOWN``, never ``CLEAR``;
* conflicting evidence is never resolved by last-write-wins
  (:func:`merge_cell_status` is reused unchanged).

The planning grid is only the status projection. The capture also produces a
final cause, the query ids that reached the cell, the run/time it was observed
at, and conflict/unresolved flags; :class:`CellEvidence` keeps that per-cell
record so a coverage report can explain an ``UNKNOWN`` instead of guessing.

Nothing here imports CARLA, calls a model or moves a vehicle.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional, Sequence

from types import SimpleNamespace

from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchInputs,
)
from vln.carla.north_w6_f_merge import merge_cell_status

__all__ = [
    "CellEvidence",
    "ObservationView",
    "RuntimeOccupancySnapshot",
    "capture_status_to_cell_status",
    "merge_cell_grids",
    "occupancy_for_footprint",
    "snapshot_from_capture_cells",
    "snapshot_from_capture_result",
    "snapshot_from_cell_grid",
]

SLOT_OCCUPANCY_CLEAR = "CLEAR"
SLOT_OCCUPANCY_OCCUPIED = "OCCUPIED"
SLOT_OCCUPANCY_UNKNOWN = "UNKNOWN"
SLOT_OCCUPANCY_OUTSIDE = "OUTSIDE"

SCHEMA = "vln.carla.runtime_occupancy.v1"
CELL_EVIDENCE_SCHEMA = "vln.carla.runtime_occupancy.cell_evidence.v1"

_CAPTURE_CLEAR_STATUSES = frozenset(
    {
        "KNOWN_CLEAR_AT_TESTED_QUERY",
        "KNOWN_CLEAR_AT_TESTED_HEIGHT",
    }
)
_CAPTURE_KNOWN_STATUSES = frozenset({"KNOWN_OBSTACLE"})
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _bounds(
    value: object, name: str
) -> tuple[float, float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 4:
        raise ValueError(f"{name} must be (x_min, x_max, y_min, y_max)")
    values = tuple(_finite(item, name) for item in value)
    if values[0] >= values[1] or values[2] >= values[3]:
        raise ValueError(f"{name} must have positive extent")
    return values  # type: ignore[return-value]


def capture_status_to_cell_status(status: object) -> str:
    """Map the production capture vocabulary onto the planning grid vocabulary.

    Only an explicit tested-query clear becomes ``CLEAR``. Above-vehicle hits,
    unattributed hits, query errors and anything unknown stay ``UNKNOWN``.
    """

    text = "" if status is None else str(status)
    if text in _CAPTURE_CLEAR_STATUSES:
        return STATUS_CLEAR
    if text in _CAPTURE_KNOWN_STATUSES:
        return STATUS_KNOWN
    return STATUS_UNKNOWN


@dataclass(frozen=True)
class CellEvidence:
    """One measured record for one grid cell.

    A cell may carry several records (a duplicate probe, a re-probe, an ego
    exclusion). The planning status is the conservative merge of those records;
    this type keeps the individual causes and query references so an ``UNKNOWN``
    stays explainable and conflicting evidence stays visible.
    """

    ix: int
    iy: int
    status: str
    capture_status: str
    cause: Optional[str]
    processed: bool
    in_template: bool
    run_id: str
    evidence_timestamp_utc: str
    observation_id: str
    query_ids: tuple[str, ...] = ()
    targeted_query_ids: tuple[str, ...] = ()
    duplicate_performed: bool = False
    unresolved_attribution: bool = False
    role: Optional[str] = None
    region_id: Optional[str] = None
    status_before: Optional[str] = None
    source: str = "capture"
    conflict: bool = False
    prior_status: Optional[str] = None
    prior_cause: Optional[str] = None
    # CAP-15-ENTRY-CLEARANCE-EVIDENCE-FIX-01: the capture's own dynamic actor
    # overlap ids and semantic-lidar attribution are retained per record so an
    # ego-body overlap can be attributed to the measured ego actor instead of
    # being treated as an anonymous third party. They are never used to widen
    # the geometric match.
    dynamic_actor_overlap_ids: tuple[str, ...] = ()
    dynamic_hit_attribution: Optional[str] = None
    dynamic_ego_overlap: bool = False
    dynamic_non_ego_overlap_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        for name in ("ix", "iy"):
            value = getattr(self, name)
            if type(value) is not int:
                raise ValueError(f"{name} must be an int")
        if self.status not in (
            STATUS_CLEAR,
            STATUS_KNOWN,
            STATUS_UNKNOWN,
            SLOT_OCCUPANCY_OUTSIDE,
        ):
            raise ValueError(f"unknown evidence status {self.status!r}")
        for name in (
            "capture_status",
            "run_id",
            "evidence_timestamp_utc",
            "observation_id",
            "source",
        ):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")
        if type(self.query_ids) is not tuple or type(self.targeted_query_ids) is not tuple:
            raise ValueError("query id fields must be tuples")
        for query_id in (*self.query_ids, *self.targeted_query_ids):
            if type(query_id) is not str or not query_id.strip():
                raise ValueError("query ids must be non-blank strings")
        for name in ("dynamic_actor_overlap_ids", "dynamic_non_ego_overlap_ids"):
            value = getattr(self, name)
            if type(value) is not tuple:
                raise ValueError(f"{name} must be a tuple")
            for actor_id in value:
                if type(actor_id) is not str or not actor_id.strip():
                    raise ValueError(f"{name} must contain non-blank strings")
        if type(self.dynamic_ego_overlap) is not bool:
            raise ValueError("dynamic_ego_overlap must be a bool")
        if self.dynamic_hit_attribution is not None and (
            type(self.dynamic_hit_attribution) is not str
            or not self.dynamic_hit_attribution.strip()
        ):
            raise ValueError("dynamic_hit_attribution must be non-blank or None")

    def to_metadata(self, *, include_query_ids: bool = True) -> dict:
        record = {
            "schema": CELL_EVIDENCE_SCHEMA,
            "ix": self.ix,
            "iy": self.iy,
            "status": self.status,
            "capture_status": self.capture_status,
            "cause": self.cause,
            "processed": self.processed,
            "in_template": self.in_template,
            "run_id": self.run_id,
            "evidence_timestamp_utc": self.evidence_timestamp_utc,
            "observation_id": self.observation_id,
            "query_count": len(self.query_ids),
            "targeted_query_count": len(self.targeted_query_ids),
            "duplicate_performed": self.duplicate_performed,
            "unresolved_attribution": self.unresolved_attribution,
            "role": self.role,
            "region_id": self.region_id,
            "status_before": self.status_before,
            "source": self.source,
            "conflict": self.conflict,
            "prior_status": self.prior_status,
            "prior_cause": self.prior_cause,
            "dynamic_actor_overlap_ids": list(self.dynamic_actor_overlap_ids),
            "dynamic_hit_attribution": self.dynamic_hit_attribution,
            "dynamic_ego_overlap": self.dynamic_ego_overlap,
            "dynamic_non_ego_overlap_ids": list(
                self.dynamic_non_ego_overlap_ids
            ),
        }
        if include_query_ids:
            record["query_ids"] = list(self.query_ids)
            record["targeted_query_ids"] = list(self.targeted_query_ids)
        return record


@dataclass(frozen=True)
class ObservationView:
    """One observation with its viewpoint, coverage and timestamp."""

    observation_id: str
    source: str
    timestamp_utc: str
    coverage_bounds_m: tuple[float, float, float, float]
    cell_count: int
    viewpoint_xy_m: Optional[tuple[float, float]] = None
    viewpoint_yaw_deg: Optional[float] = None

    def __post_init__(self) -> None:
        for name in ("observation_id", "source", "timestamp_utc"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")
        object.__setattr__(
            self,
            "coverage_bounds_m",
            _bounds(self.coverage_bounds_m, "coverage_bounds_m"),
        )
        if type(self.cell_count) is not int or self.cell_count < 0:
            raise ValueError("cell_count must be a non-negative int")
        if self.viewpoint_xy_m is not None:
            if len(self.viewpoint_xy_m) != 2:
                raise ValueError("viewpoint_xy_m must be an (x, y) pair")
            object.__setattr__(
                self,
                "viewpoint_xy_m",
                (
                    _finite(self.viewpoint_xy_m[0], "viewpoint.x"),
                    _finite(self.viewpoint_xy_m[1], "viewpoint.y"),
                ),
            )
        if self.viewpoint_yaw_deg is not None:
            object.__setattr__(
                self,
                "viewpoint_yaw_deg",
                _finite(self.viewpoint_yaw_deg, "viewpoint_yaw_deg"),
            )

    def to_metadata(self) -> dict:
        return {
            "observation_id": self.observation_id,
            "source": self.source,
            "timestamp_utc": self.timestamp_utc,
            "coverage_bounds_m": [round(v, 6) for v in self.coverage_bounds_m],
            "cell_count": self.cell_count,
            "viewpoint_xy_m": (
                None
                if self.viewpoint_xy_m is None
                else [round(v, 6) for v in self.viewpoint_xy_m]
            ),
            "viewpoint_yaw_deg": (
                None
                if self.viewpoint_yaw_deg is None
                else round(self.viewpoint_yaw_deg, 6)
            ),
        }


@dataclass(frozen=True)
class RuntimeOccupancySnapshot:
    """Measured runtime occupancy with observation provenance."""

    scene_id: str
    cells: CellGrid
    views: tuple[ObservationView, ...]
    captured_at_utc: str
    source_run_id: str
    merge_notes: tuple[str, ...] = ()
    cell_evidence: tuple[CellEvidence, ...] = ()

    def __post_init__(self) -> None:
        for name in ("scene_id", "captured_at_utc", "source_run_id"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be non-blank")
        if not isinstance(self.cells, CellGrid):
            raise TypeError("cells must be a CellGrid")
        if not self.views:
            raise ValueError("a runtime snapshot needs at least one observation view")
        for evidence in self.cell_evidence:
            if not isinstance(evidence, CellEvidence):
                raise TypeError("cell_evidence must contain CellEvidence records")

    def evidence_for(self, ix: int, iy: int) -> tuple[CellEvidence, ...]:
        """Every measured record for one cell, in capture order."""

        return tuple(
            evidence
            for evidence in self.cell_evidence
            if evidence.ix == ix and evidence.iy == iy and evidence.in_template
        )

    def evidence_at(self, x: float, y: float) -> tuple[CellEvidence, ...]:
        """Every measured record at one world point; outside the grid is empty."""

        ix = int(round((x - self.cells.origin_x) / self.cells.step_m))
        iy = int(round((y - self.cells.origin_y) / self.cells.step_m))
        if not (0 <= ix < self.cells.nx and 0 <= iy < self.cells.ny):
            return ()
        return self.evidence_for(ix, iy)

    def cell_cause_counts(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for evidence in self.cell_evidence:
            key = str(evidence.cause)
            counts[key] = counts.get(key, 0) + 1
        return dict(sorted(counts.items()))

    def evidence_metadata(self, *, include_query_ids: bool = True) -> dict:
        observed = {
            (evidence.ix, evidence.iy)
            for evidence in self.cell_evidence
            if evidence.in_template
        }
        return {
            "schema": CELL_EVIDENCE_SCHEMA,
            "record_count": len(self.cell_evidence),
            "observed_cell_count": len(observed),
            "unobserved_cell_count": self.cells.nx * self.cells.ny - len(observed),
            "conflict_record_count": sum(
                1 for evidence in self.cell_evidence if evidence.conflict
            ),
            "cause_counts": self.cell_cause_counts(),
            "records": [
                evidence.to_metadata(include_query_ids=include_query_ids)
                for evidence in self.cell_evidence
            ],
        }

    def counts(self) -> dict[str, int]:
        counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
        for status in self.cells.statuses:
            counts[status] += 1
        return counts

    @property
    def coverage_bounds(self) -> tuple[float, float, float, float]:
        return self.cells.coverage_bounds

    def search_inputs(
        self,
        base: SearchInputs,
        *,
        target_center_xy: Optional[tuple[float, float]] = None,
        target_heading_rad: Optional[float] = None,
        center_region: Any = None,
        usable_region: Any = None,
    ) -> SearchInputs:
        """Reuse the scene start/obstacles with the runtime grid."""

        w6 = base.w6
        if target_center_xy is not None or target_heading_rad is not None:
            w6 = replace(
                w6,
                target_center_xy=(
                    w6.target_center_xy
                    if target_center_xy is None
                    else (
                        _finite(target_center_xy[0], "target_center_xy.x"),
                        _finite(target_center_xy[1], "target_center_xy.y"),
                    )
                ),
                target_heading_rad=(
                    w6.target_heading_rad
                    if target_heading_rad is None
                    else _finite(target_heading_rad, "target_heading_rad")
                ),
            )
        return SearchInputs(
            w6=w6,
            cells=self.cells,
            corridor_geometry=base.corridor_geometry,
            source_hashes=base.source_hashes,
            center_region=(
                base.center_region if center_region is None else center_region
            ),
            usable_region=(
                base.usable_region if usable_region is None else usable_region
            ),
        )

    def to_metadata(self) -> dict:
        return {
            "schema": SCHEMA,
            "scene_id": self.scene_id,
            "source_run_id": self.source_run_id,
            "captured_at_utc": self.captured_at_utc,
            "grid": self.cells.to_metadata(),
            "status_counts": self.counts(),
            "status_digest": hashlib.sha256(
                "".join(self.cells.statuses).encode("utf-8")
            ).hexdigest(),
            "views": [view.to_metadata() for view in self.views],
            "merge_notes": list(self.merge_notes),
            "cell_evidence_count": len(self.cell_evidence),
            "cell_evidence_conflict_count": sum(
                1 for evidence in self.cell_evidence if evidence.conflict
            ),
            "cell_cause_counts": self.cell_cause_counts(),
            "cell_evidence": [
                evidence.to_metadata() for evidence in self.cell_evidence
            ],
        }


def occupancy_for_footprint(
    snapshot: RuntimeOccupancySnapshot,
    footprint: Any,
    x: float,
    y: float,
    yaw_rad: float,
) -> tuple[str, dict]:
    """Full-footprint occupancy from the runtime grid.

    Reuses the production ``intersected_cells`` helper through the two fields it
    reads (``cells`` and ``w6.footprint``); a footprint that leaves the captured
    coverage is ``OUTSIDE`` and is never treated as clear.
    """

    proxy = SimpleNamespace(
        cells=snapshot.cells,
        w6=SimpleNamespace(footprint=footprint),
    )
    cells = intersected_cells(proxy, x, y, yaw_rad)
    if cells is None:
        return SLOT_OCCUPANCY_OUTSIDE, {
            "outside_coverage": True,
            "known_cells": [],
            "unknown_cells": [],
            "tested_cell_count": 0,
            "clear_cell_count": 0,
            "obstacle_cell_count": 0,
            "unknown_cell_count": 0,
        }
    known = [f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_KNOWN]
    unknown = [
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_UNKNOWN
    ]
    if not cells:
        status = SLOT_OCCUPANCY_UNKNOWN
    elif known:
        status = SLOT_OCCUPANCY_OCCUPIED
    elif unknown:
        status = SLOT_OCCUPANCY_UNKNOWN
    else:
        status = SLOT_OCCUPANCY_CLEAR
    return status, {
        "outside_coverage": False,
        "no_tested_cells": not cells,
        "known_cells": known[:12],
        "unknown_cells": unknown[:12],
        "tested_cell_count": len(cells),
        "clear_cell_count": len(cells) - len(known) - len(unknown),
        "obstacle_cell_count": len(known),
        "unknown_cell_count": len(unknown),
    }


def _grid_from_template(grid: CellGrid) -> list[str]:
    return [STATUS_UNKNOWN] * (grid.nx * grid.ny)


def _cell_indices(record: Mapping[str, Any], grid: CellGrid) -> tuple[int, int]:
    if "ix" in record and "iy" in record:
        return int(record["ix"]), int(record["iy"])
    x = _finite(record.get("x_m"), "cell.x_m")
    y = _finite(record.get("y_m"), "cell.y_m")
    return (
        int(round((x - grid.origin_x) / grid.step_m)),
        int(round((y - grid.origin_y) / grid.step_m)),
    )


def _record_targeted_query_ids(record: Mapping[str, Any]) -> tuple[str, ...]:
    targeted = record.get("targeted_evidence")
    if not isinstance(targeted, Mapping):
        return ()
    values = targeted.get("query_ids") or ()
    return tuple(str(value) for value in values)


def _evidence_from_record(
    record: Mapping[str, Any],
    *,
    template: CellGrid,
    observation_id: str,
    fallback_run_id: str,
    fallback_timestamp_utc: str,
    status: str,
    in_template: bool,
    conflict: bool = False,
    source: str = "capture",
    prior_status: Optional[str] = None,
    prior_cause: Optional[str] = None,
) -> CellEvidence:
    ix, iy = _cell_indices(record, template)
    duplicate = record.get("duplicate_probe")
    processed = record.get("processed") is not False
    raw_query_ids = record.get("raw_query_ids") or ()
    raw_overlap_ids = record.get("dynamic_actor_overlap_ids") or ()
    overlap_ids = tuple(str(value) for value in raw_overlap_ids)
    dynamic_attribution = record.get("dynamic_hit_attribution")
    attribution_classification = None
    attribution_ego_overlap = False
    attribution_non_ego_ids: tuple[str, ...] = ()
    if isinstance(dynamic_attribution, Mapping):
        classification = dynamic_attribution.get("classification")
        if classification is not None:
            attribution_classification = str(classification)
        attribution_ego_overlap = bool(
            dynamic_attribution.get("ego_overlap", False)
        )
        attribution_non_ego_ids = tuple(
            str(value)
            for value in dynamic_attribution.get("non_ego_overlap_ids") or ()
        )
    if "dynamic_ego_overlap" in record:
        attribution_ego_overlap = bool(record.get("dynamic_ego_overlap"))
    explicit_non_ego = record.get("dynamic_non_ego_overlap_ids")
    if explicit_non_ego is not None:
        attribution_non_ego_ids = tuple(str(value) for value in explicit_non_ego)
    return CellEvidence(
        ix=ix,
        iy=iy,
        status=status,
        capture_status=str(
            record.get("final_status", record.get("status")) or "UNKNOWN"
        ),
        cause=(
            None
            if record.get("final_cause") is None
            else str(record.get("final_cause"))
        ),
        processed=processed,
        in_template=in_template,
        run_id=str(record.get("run_id") or fallback_run_id),
        evidence_timestamp_utc=str(
            record.get("evidence_timestamp_utc") or fallback_timestamp_utc
        ),
        observation_id=observation_id,
        query_ids=tuple(str(value) for value in raw_query_ids),
        targeted_query_ids=_record_targeted_query_ids(record),
        duplicate_performed=bool(
            isinstance(duplicate, Mapping) and duplicate.get("performed")
        ),
        unresolved_attribution=bool(record.get("unresolved_attribution")),
        role=None if record.get("role") is None else str(record.get("role")),
        region_id=(
            None if record.get("region_id") is None else str(record.get("region_id"))
        ),
        status_before=(
            None
            if record.get("status_before") is None
            else str(record.get("status_before"))
        ),
        source=source,
        conflict=conflict,
        prior_status=prior_status,
        prior_cause=prior_cause,
        dynamic_actor_overlap_ids=overlap_ids,
        dynamic_hit_attribution=attribution_classification,
        dynamic_ego_overlap=attribution_ego_overlap,
        dynamic_non_ego_overlap_ids=attribution_non_ego_ids,
    )


def snapshot_from_capture_cells(
    cells: Sequence[Mapping[str, Any]],
    *,
    scene_id: str,
    template: CellGrid,
    view: ObservationView,
    source_run_id: str,
    captured_at_utc: str,
) -> RuntimeOccupancySnapshot:
    """Build a snapshot from production capture cell records.

    ``template`` defines the grid geometry; every cell that is not present in
    ``cells`` stays ``UNKNOWN``. Records with ``processed=False``, conflicting
    duplicates or unmapped statuses also stay ``UNKNOWN`` and are recorded in
    ``merge_notes``. Every record is kept as a :class:`CellEvidence` entry, so
    the final cause and query ids of a cell survive the status projection.
    """

    if not cells:
        raise ValueError("capture evidence has no cells")
    statuses = _grid_from_template(template)
    seen: dict[tuple[int, int], str] = {}
    conflicted: set[tuple[int, int]] = set()
    notes: list[str] = []
    evidence: list[CellEvidence] = []
    for record in cells:
        ix, iy = _cell_indices(record, template)
        in_template = 0 <= ix < template.nx and 0 <= iy < template.ny
        if not in_template:
            notes.append(f"cell_outside_template:x{ix}_y{iy}")
            evidence.append(
                _evidence_from_record(
                    record,
                    template=template,
                    observation_id=view.observation_id,
                    fallback_run_id=source_run_id,
                    fallback_timestamp_utc=captured_at_utc,
                    status=SLOT_OCCUPANCY_OUTSIDE,
                    in_template=False,
                )
            )
            continue
        if record.get("processed") is False:
            status = STATUS_UNKNOWN
            notes.append(f"cell_not_processed:x{ix}_y{iy}")
        else:
            status = capture_status_to_cell_status(
                record.get("final_status", record.get("status"))
            )
            if status == STATUS_UNKNOWN and record.get("final_status") not in (
                None,
                "UNKNOWN",
            ):
                notes.append(
                    f"unmapped_capture_status:{record.get('final_status')}"
                )
        evidence.append(
            _evidence_from_record(
                record,
                template=template,
                observation_id=view.observation_id,
                fallback_run_id=source_run_id,
                fallback_timestamp_utc=captured_at_utc,
                status=status,
                in_template=True,
            )
        )
        key = (ix, iy)
        if key in conflicted:
            # A conflict is sticky: later duplicates never restore a status.
            continue
        if key in seen and seen[key] != status:
            statuses[iy * template.nx + ix] = STATUS_UNKNOWN
            conflicted.add(key)
            notes.append(f"conflicting_duplicate:x{ix}_y{iy}")
            continue
        seen[key] = status
        statuses[iy * template.nx + ix] = status
    if conflicted:
        evidence = [
            replace(item, conflict=True)
            if item.in_template and (item.ix, item.iy) in conflicted
            else item
            for item in evidence
        ]
    grid = CellGrid(
        origin_x=template.origin_x,
        origin_y=template.origin_y,
        step_m=template.step_m,
        nx=template.nx,
        ny=template.ny,
        statuses=tuple(statuses),
    )
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid,
        views=(view,),
        captured_at_utc=captured_at_utc,
        source_run_id=source_run_id,
        merge_notes=tuple(dict.fromkeys(notes)),
        cell_evidence=tuple(evidence),
    )


def snapshot_from_capture_result(
    result: Any,
    *,
    scene_id: str,
    template: CellGrid,
    source: str = "vln.carla.north_w6_required_region_capture",
) -> RuntimeOccupancySnapshot:
    """Adapter for the production ``CaptureResult`` record.

    Only the fields the capture actually produces are read: ``run_id``,
    ``timestamp_utc``, ``cells`` and ``runtime["capture_region_m"]``.
    """

    for attribute in ("run_id", "timestamp_utc", "cells", "runtime"):
        if not hasattr(result, attribute):
            raise ValueError(
                f"capture result is missing {attribute!r}"
            )
    runtime = result.runtime
    coverage = runtime.get("capture_region_m")
    if coverage is None:
        raise ValueError("capture result has no capture_region_m")
    view = ObservationView(
        observation_id=str(result.run_id),
        source=source,
        timestamp_utc=str(result.timestamp_utc),
        coverage_bounds_m=tuple(float(value) for value in coverage),  # type: ignore[arg-type]
        cell_count=len(result.cells),
    )
    return snapshot_from_capture_cells(
        result.cells,
        scene_id=scene_id,
        template=template,
        view=view,
        source_run_id=str(result.run_id),
        captured_at_utc=str(result.timestamp_utc),
    )


def snapshot_from_cell_grid(
    grid: CellGrid,
    *,
    scene_id: str,
    view: ObservationView,
    source_run_id: str,
    captured_at_utc: str,
    merge_notes: Sequence[str] = (),
) -> RuntimeOccupancySnapshot:
    if not isinstance(grid, CellGrid):
        raise TypeError("grid must be a CellGrid")
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid,
        views=(view,),
        captured_at_utc=captured_at_utc,
        source_run_id=source_run_id,
        merge_notes=tuple(merge_notes),
    )


def merge_cell_grids(
    baseline: CellGrid, observed: CellGrid
) -> tuple[CellGrid, tuple[str, ...]]:
    """Conservative merge with the production ``merge_cell_status`` rule."""

    if (
        baseline.nx != observed.nx
        or baseline.ny != observed.ny
        or abs(baseline.origin_x - observed.origin_x) > _EPS
        or abs(baseline.origin_y - observed.origin_y) > _EPS
        or abs(baseline.step_m - observed.step_m) > _EPS
    ):
        raise ValueError("baseline and observed grids have different geometry")
    statuses: list[str] = []
    notes: list[str] = []
    for index in range(baseline.nx * baseline.ny):
        old = baseline.statuses[index]
        new = observed.statuses[index]
        status, note = merge_cell_status(old, new)
        statuses.append(status)
        if note is not None:
            notes.append(f"cell_index={index}:{note}")
    return (
        CellGrid(
            origin_x=baseline.origin_x,
            origin_y=baseline.origin_y,
            step_m=baseline.step_m,
            nx=baseline.nx,
            ny=baseline.ny,
            statuses=tuple(statuses),
        ),
        tuple(dict.fromkeys(notes)),
    )