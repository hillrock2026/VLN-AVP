"""CAP-18.03-01: canonical evidence update.

New real observations are merged into a canonical bundle while preserving:

* the original occupancy status (never promoted by geometry or projection);
* historical provenance and frames;
* per-cell reconciliation state;
* sensor-observed / occluded visibility;
* conflicts and UNKNOWN reasons.

The bundle is the production evidence source for Connector Assessment and the
Complete Route Feasibility input.  It is not a second planner.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from .geometry_reconciliation import (
    GeometryReconciliationReport,
    STATE_BBOX_ONLY_AMBIGUOUS,
    STATE_EVIDENCE_CONFLICT,
    STATE_MEASURED_CLEAR,
    STATE_RAY_CONFIRMED_OBSTACLE,
    STATE_UNKNOWN_PRESERVED,
)

__all__ = [
    "CANONICAL_EVIDENCE_SCHEMA",
    "CanonicalCellEvidence",
    "CanonicalEvidenceBundle",
    "update_canonical_evidence",
]

CANONICAL_EVIDENCE_SCHEMA = "vln.carla.canonical_evidence.v1"

_KNOWN = "KNOWN_OBSTACLE"
_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
_UNKNOWN = "UNKNOWN"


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
class CanonicalCellEvidence:
    cell_id: str
    ix: int
    iy: int
    x_m: float
    y_m: float
    occupancy_status: str
    reconciled_state: Optional[str]
    object_ids: tuple[str, ...]
    conflicts: tuple[str, ...]
    sensor_observed_by: tuple[str, ...] = ()
    sensor_occluded_by: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "cell_id": self.cell_id,
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "occupancy_status": self.occupancy_status,
            "reconciled_state": self.reconciled_state,
            "object_ids": list(self.object_ids),
            "conflicts": list(self.conflicts),
            "sensor_observed_by": list(self.sensor_observed_by),
            "sensor_occluded_by": list(self.sensor_occluded_by),
            "provenance": _jsonable(self.provenance),
        }


@dataclass(frozen=True)
class CanonicalEvidenceBundle:
    scene_id: str
    source_run_id: str
    frame_before: Optional[int]
    frame_after: Optional[int]
    captured_at_utc: Optional[str]
    grid_metadata: Mapping[str, Any]
    cells: tuple[CanonicalCellEvidence, ...]
    views: tuple[Mapping[str, Any], ...]
    reconciliation_summary: Mapping[str, Any]
    status_counts: Mapping[str, int]
    sensor_observed_cell_count: int
    conflicts: tuple[str, ...]
    limitations: tuple[str, ...]
    freshness: str = "UNKNOWN"
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def cell_map(self) -> dict[str, CanonicalCellEvidence]:
        return {cell.cell_id: cell for cell in self.cells}

    def to_metadata(self, *, include_cells: bool = True) -> dict:
        payload = {
            "schema": CANONICAL_EVIDENCE_SCHEMA,
            "scene_id": self.scene_id,
            "source_run_id": self.source_run_id,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "captured_at_utc": self.captured_at_utc,
            "grid": _jsonable(self.grid_metadata),
            "cell_count": len(self.cells),
            "status_counts": dict(self.status_counts),
            "sensor_observed_cell_count": self.sensor_observed_cell_count,
            "freshness": self.freshness,
            "views": [_jsonable(item) for item in self.views],
            "reconciliation_summary": _jsonable(self.reconciliation_summary),
            "conflicts": list(self.conflicts),
            "limitations": list(self.limitations),
            "provenance": _jsonable(self.provenance),
        }
        if include_cells:
            payload["cells"] = [cell.to_metadata() for cell in self.cells]
        return payload

    def save(self, path: str | Path, *, include_cells: bool = True) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(
                self.to_metadata(include_cells=include_cells),
                indent=1,
                ensure_ascii=False,
                default=str,
            )
            + "\n",
            encoding="utf-8",
        )
        return destination


def _cell_xy(
    ix: int, iy: int, grid_metadata: Mapping[str, Any]
) -> tuple[float, float]:
    step = float(grid_metadata.get("step_m") or 0.4)
    origin = grid_metadata.get("coverage_xy_m") or (0.0, 0.0, 0.0, 0.0)
    return (
        float(origin[0]) + 0.5 * step + ix * step,
        float(origin[2]) + 0.5 * step + iy * step,
    )


def update_canonical_evidence(
    occupancy_payload: Mapping[str, Any],
    reconciliation: GeometryReconciliationReport,
    views: Sequence[Mapping[str, Any]],
    *,
    scene_id: str,
    source_run_id: str,
    required_freshness: bool = True,
    max_age_s: Optional[float] = None,
    now_utc: Optional[datetime] = None,
) -> CanonicalEvidenceBundle:
    """Merge reconciliation + real view coverage into the canonical grid.

    Occupancy statuses are copied unchanged.  A sensor view may add
    ``sensor_observed_by`` but never changes UNKNOWN to CLEAR.  A stale
    capture keeps its history but its view coverage is not merged as current
    evidence.
    """

    if not str(scene_id).strip():
        raise ValueError("scene_id must be non-blank")
    if reconciliation.scene_id != scene_id:
        raise ValueError("reconciliation scene_id does not match")
    captured_at = occupancy_payload.get("captured_at_utc")
    if required_freshness and not captured_at:
        raise ValueError("occupancy evidence has no capture timestamp")
    freshness = "UNKNOWN"
    if captured_at:
        try:
            parsed = datetime.fromisoformat(str(captured_at))
            if parsed.tzinfo is None:
                parsed = parsed.replace(tzinfo=timezone.utc)
            reference = now_utc or datetime.now(timezone.utc)
            age = (reference - parsed.astimezone(timezone.utc)).total_seconds()
            freshness = (
                "FRESH"
                if max_age_s is None or age <= float(max_age_s)
                else "STALE"
            )
        except ValueError:
            freshness = "UNKNOWN"
    if freshness == "STALE":
        views = ()

    cells_payload = []
    for record in occupancy_payload.get("clear_cells", ()):
        cells_payload.append((int(record["ix"]), int(record["iy"]), _CLEAR))
    for record in occupancy_payload.get("occupied_cells", ()):
        cells_payload.append((int(record["ix"]), int(record["iy"]), _KNOWN))
    for record in occupancy_payload.get("unknown_cells", ()):
        cells_payload.append((int(record["ix"]), int(record["iy"]), _UNKNOWN))
    if not cells_payload:
        # A capture payload may expose per-cell evidence instead of the three
        # canonical lists; keep its status verbatim.
        for record in occupancy_payload.get("cell_evidence", ()):
            cells_payload.append(
                (
                    int(record["ix"]),
                    int(record["iy"]),
                    str(record.get("status") or _UNKNOWN),
                )
            )
    # The three lists are disjoint in the producer; sort for determinism.
    cells_payload.sort(key=lambda item: (item[1], item[0]))

    observed_by: dict[str, list[str]] = {}
    occluded_by: dict[str, list[str]] = {}
    for view in views:
        viewpoint_id = str(
            view.get("viewpoint_id") or view.get("view_id") or "unknown_view"
        )
        for cell_id in view.get("observed_cell_ids", ()):
            observed_by.setdefault(str(cell_id), []).append(viewpoint_id)
        for cell_id in view.get("occluded_cell_ids", ()):
            occluded_by.setdefault(str(cell_id), []).append(viewpoint_id)

    reconciled = reconciliation.cell_map()
    grid_metadata = {
        "origin_xy_m": occupancy_payload.get("origin_xy_m"),
        "step_m": occupancy_payload.get("step_m"),
        "nx": occupancy_payload.get("nx"),
        "ny": occupancy_payload.get("ny"),
        "coverage_xy_m": occupancy_payload.get("coverage_xy_m"),
    }
    cells: list[CanonicalCellEvidence] = []
    status_counts: dict[str, int] = {}
    conflicts: list[str] = []
    observed_count = 0
    for ix, iy, status in cells_payload:
        cell_id = f"x{ix}_y{iy}"
        x, y = _cell_xy(ix, iy, grid_metadata)
        item = reconciled.get(cell_id)
        cell_conflicts = () if item is None else item.conflicts
        if cell_conflicts:
            conflicts.append(f"{cell_id}:{'|'.join(cell_conflicts)}")
        observed = tuple(sorted(set(observed_by.get(cell_id, ()))))
        if observed:
            observed_count += 1
        cells.append(
            CanonicalCellEvidence(
                cell_id=cell_id,
                ix=ix,
                iy=iy,
                x_m=x,
                y_m=y,
                occupancy_status=status,
                reconciled_state=None if item is None else item.state,
                object_ids=() if item is None else item.object_ids,
                conflicts=cell_conflicts,
                sensor_observed_by=observed,
                sensor_occluded_by=tuple(
                    sorted(set(occluded_by.get(cell_id, ())))
                ),
                provenance={
                    "scene_id": scene_id,
                    "frame_before": occupancy_payload.get("frame_before"),
                    "frame_after": occupancy_payload.get("frame_after"),
                    "captured_at_utc": occupancy_payload.get("captured_at_utc"),
                    "source_run_id": source_run_id,
                },
            )
        )
        status_counts[status] = status_counts.get(status, 0) + 1

    return CanonicalEvidenceBundle(
        scene_id=scene_id,
        source_run_id=source_run_id,
        frame_before=(
            None
            if occupancy_payload.get("frame_before") is None
            else int(occupancy_payload["frame_before"])
        ),
        frame_after=(
            None
            if occupancy_payload.get("frame_after") is None
            else int(occupancy_payload["frame_after"])
        ),
        captured_at_utc=(
            None
            if occupancy_payload.get("captured_at_utc") is None
            else str(occupancy_payload["captured_at_utc"])
        ),
        grid_metadata=grid_metadata,
        cells=tuple(cells),
        views=tuple(dict(view) for view in views),
        reconciliation_summary={
            "state_counts": dict(reconciliation.state_counts),
            "conflict_count": reconciliation.conflict_count,
            "source_counts": dict(reconciliation.source_counts),
        },
        status_counts=dict(sorted(status_counts.items())),
        sensor_observed_cell_count=observed_count,
        conflicts=tuple(
            (
                *conflicts,
                *(
                    ()
                    if freshness != "STALE"
                    else ("STALE_OCCUPANCY_EVIDENCE",)
                ),
            )
        ),
        limitations=(
            *reconciliation.limitations,
            "sensor projection/depth visibility never changes occupancy status",
            "UNKNOWN stays UNKNOWN in the canonical bundle",
            "stale occupancy evidence is preserved but not merged as current views",
        ),
        freshness=freshness,
        provenance={
            "occupancy_source": occupancy_payload.get("source"),
            "occupancy_source_run_id": occupancy_payload.get("source_run_id"),
            "reconciliation_schema": "vln.carla.geometry_reconciliation.v1",
            "view_count": len(views),
            "evidence_sha256": hashlib.sha256(
                json.dumps(
                    {
                        "scene_id": scene_id,
                        "status_counts": status_counts,
                        "observed": observed_count,
                    },
                    sort_keys=True,
                ).encode("utf-8")
            ).hexdigest(),
        },
    )