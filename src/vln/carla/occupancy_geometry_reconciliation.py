"""CAP-18.03-02-05: reconcile scene semantics with physical occupancy.

The production occupancy capture is a set of discrete ``world.cast_ray``
queries plus a bounding-box attribution; the scene model separately carries a
*semantic* classification (``SURFACE_MARKING_CANDIDATE``, ``LOW_FIXTURE``,
``WALL`` ...) and a ``blocks_vehicle_body`` flag. The two descriptions can
disagree, for example when a raised ground-attached fixture is semantically
called a surface marking while its real collision surface enters the vehicle
body band.

This module is the narrow integration point between them. It never re-runs a
perception path and never promotes a cell:

* OCCUPIED is downgraded to CLEAR only when an independent per-cell vertical
  ray probe shows **no** body-band hit and every contributing object is
  ground-attached with its measured physical top strictly below the vehicle
  body plane minus a numerically justified precision;
* a semantic label alone never clears anything;
* UNKNOWN, CLEAR and OUTSIDE_COVERAGE semantics are preserved untouched;
* when one object in a cell is non-blocking but another is blocking the cell
  stays OCCUPIED (per-object contributions are never collapsed);
* stale scene identity, inconsistent frames or contradictory evidence keep the
  cell OCCUPIED and are recorded as conflicts.

The only numerical tolerance is :data:`VERTICAL_PRECISION_M`. It is 1 mm,
measured from the real capture: the anomaly's collision surface is reported as
a pair of hits 1.000 mm apart (5.905481 m / 5.906481 m) and the floor as a pair
1.25 mm apart. It is far below the 5.481 mm overlap under investigation, so it
cannot be used to erase that overlap.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.scene_adaptive_planning import CELL_CLEAR, CELL_OCCUPIED, CELL_UNKNOWN
from vln.carla.north_w6_corridor_geometry import CLASS_CLEAR_AT_TESTED_QUERY
from vln.carla.scene_geometry import (
    CLASS_GROUND_PATCH,
    CLASS_GROUND_SURFACE,
    CLASS_LOW_FIXTURE,
    CLASS_SURFACE_MARKING,
    SceneGeometryModel,
)

__all__ = [
    "OCCUPANCY_RECONCILIATION_SCHEMA",
    "VERTICAL_PRECISION_M",
    "GROUND_ATTACHMENT_TOLERANCE_M",
    "NON_BLOCKING_SEMANTIC_CLASSES",
    "CONFLICT_SEMANTIC_BODY",
    "CONFLICT_SEMANTIC_PHYSICS",
    "CONFLICT_RAISED_FIXTURE",
    "CONFLICT_STALE_GEOMETRY",
    "CONFLICT_SCENE_IDENTITY",
    "CONFLICT_FRAME_MISMATCH",
    "CONFLICT_MULTI_OBJECT",
    "CONFLICT_UNATTRIBUTED",
    "CONFLICT_STALE_EVIDENCE",
    "DECISION_DOWNGRADED",
    "BodyVerticalModel",
    "ObjectContribution",
    "CellReconciliation",
    "OccupancyReconciliationReport",
    "reconcile_scene_occupancy",
]

OCCUPANCY_RECONCILIATION_SCHEMA = "vln.carla.occupancy_geometry_reconciliation.v1"

#: Measured cast-ray/mesh precision (see module docstring).  1 mm.
VERTICAL_PRECISION_M = 0.001
#: Floor meshes and their collision surfaces differ by <= 1.25 mm in the real
#: capture; 2 cm is a conservative ground-attachment band, still far below the
#: 10.5 cm height of a raised fixture.
GROUND_ATTACHMENT_TOLERANCE_M = 0.02

#: Semantic classes that *may* describe non-blocking ground geometry.  Their
#: presence is necessary but never sufficient: physical evidence decides.
NON_BLOCKING_SEMANTIC_CLASSES = frozenset(
    {
        CLASS_SURFACE_MARKING,
        CLASS_GROUND_SURFACE,
        CLASS_GROUND_PATCH,
        CLASS_LOW_FIXTURE,
    }
)

DECISION_PRESERVED_CLEAR = "PRESERVED_CLEAR"
DECISION_PRESERVED_UNKNOWN = "PRESERVED_UNKNOWN"
DECISION_PRESERVED_BODY_HIT = "PRESERVED_OCCUPIED_BODY_HEIGHT_HIT"
DECISION_PRESERVED_BLOCKING = "PRESERVED_OCCUPIED_BLOCKING_OBJECT"
DECISION_PRESERVED_NO_EVIDENCE = "PRESERVED_OCCUPIED_NO_CELL_EVIDENCE"
DECISION_PRESERVED_INSUFFICIENT = "PRESERVED_OCCUPIED_INSUFFICIENT_EVIDENCE"
DECISION_PRESERVED_CONFLICT = "PRESERVED_OCCUPIED_EVIDENCE_CONFLICT"
DECISION_DOWNGRADED = "DOWNGRADED_CLEAR_NON_BLOCKING_EVIDENCE"

CONFLICT_SEMANTIC_BODY = "SEMANTIC_NONBLOCKING_LABEL_CONTRADICTS_BODY_BAND"
CONFLICT_SEMANTIC_PHYSICS = "SEMANTIC_BLOCKING_LABEL_CONTRADICTS_PHYSICS"
CONFLICT_RAISED_FIXTURE = "RAISED_LOW_FIXTURE_ENTERS_BODY_BAND"
CONFLICT_STALE_GEOMETRY = "STALE_OBJECT_GEOMETRY"
CONFLICT_SCENE_IDENTITY = "SCENE_IDENTITY_MISMATCH"
CONFLICT_FRAME_MISMATCH = "OCCUPANCY_FRAME_MISMATCH"
CONFLICT_MULTI_OBJECT = "MULTIPLE_OBJECTS_CONTRIBUTE_TO_CELL"
CONFLICT_UNATTRIBUTED = "UNATTRIBUTED_BODY_HIT"
CONFLICT_STALE_EVIDENCE = "STALE_CELL_EVIDENCE_FRAME"


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if number != number or number in (float("inf"), float("-inf")):
        raise ValueError(f"{name} must be finite")
    return number


def _status_digest(statuses: Sequence[str]) -> str:
    return hashlib.sha256(";".join(statuses).encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class BodyVerticalModel:
    """Ground-relative vehicle body band used by the production capture."""

    ground_top_m: float
    body_bottom_m: float
    body_top_m: float

    def __post_init__(self) -> None:
        ground = _finite(self.ground_top_m, "ground_top_m")
        bottom = _finite(self.body_bottom_m, "body_bottom_m")
        top = _finite(self.body_top_m, "body_top_m")
        if not bottom < top:
            raise ValueError("body_bottom_m must be below body_top_m")
        if not ground < top:
            raise ValueError("ground_top_m must be below body_top_m")

    @property
    def clearance_m(self) -> float:
        return max(0.0, self.body_bottom_m - self.ground_top_m)

    def body_lower_at(self, local_ground_m: Optional[float]) -> float:
        """Ground-relative body plane, never below the configured plane.

        A measured local floor that is *below* the configured floor must not
        lower the collision band; a floor that is higher raises it.  This is
        conservative in both directions.
        """

        if local_ground_m is None:
            return self.body_bottom_m
        return max(self.body_bottom_m, local_ground_m + self.clearance_m)

    def to_metadata(self) -> dict:
        return {
            "ground_top_m": round(self.ground_top_m, 6),
            "body_bottom_m": round(self.body_bottom_m, 6),
            "body_top_m": round(self.body_top_m, 6),
            "clearance_m": round(self.clearance_m, 6),
            "ground_relative_rule": (
                "body_lower = max(configured_body_bottom, local_ground + "
                "configured_clearance)"
            ),
        }


@dataclass(frozen=True)
class ObjectContribution:
    """One scene object that can contribute body-band occupancy to a cell."""

    object_id: str
    name: str
    geometry_class: Optional[str]
    semantic_blocks_vehicle_body: Optional[bool]
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    z_span_m: tuple[float, float]
    physical_top_m: float
    local_ground_m: Optional[float]
    body_lower_m: float
    top_above_ground_m: Optional[float]
    top_minus_body_lower_m: float
    ground_attached: bool
    body_band_hit: bool
    ray_confirmed: bool
    non_blocking: bool
    conflicts: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "geometry_class": self.geometry_class,
            "semantic_blocks_vehicle_body": self.semantic_blocks_vehicle_body,
            "x_span_m": [round(v, 6) for v in self.x_span_m],
            "y_span_m": [round(v, 6) for v in self.y_span_m],
            "z_span_m": [round(v, 6) for v in self.z_span_m],
            "physical_top_m": round(self.physical_top_m, 6),
            "local_ground_m": (
                None if self.local_ground_m is None else round(self.local_ground_m, 6)
            ),
            "body_lower_m": round(self.body_lower_m, 6),
            "top_above_ground_m": (
                None
                if self.top_above_ground_m is None
                else round(self.top_above_ground_m, 6)
            ),
            "top_minus_body_lower_m": round(self.top_minus_body_lower_m, 6),
            "ground_attached": self.ground_attached,
            "body_band_hit": self.body_band_hit,
            "ray_confirmed": self.ray_confirmed,
            "non_blocking": self.non_blocking,
            "conflicts": list(self.conflicts),
        }


@dataclass(frozen=True)
class CellReconciliation:
    cell_id: str
    ix: int
    iy: int
    x_m: float
    y_m: float
    status_before: str
    status_after: str
    decision: str
    cause: Optional[str]
    vertical_status: Optional[str]
    local_ground_m: Optional[float]
    contributions: tuple[ObjectContribution, ...]
    conflicts: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @property
    def changed(self) -> bool:
        return self.status_after != self.status_before

    def to_metadata(self) -> dict:
        return {
            "cell_id": self.cell_id,
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "status_before": self.status_before,
            "status_after": self.status_after,
            "changed": self.changed,
            "decision": self.decision,
            "cause": self.cause,
            "vertical_status": self.vertical_status,
            "local_ground_m": (
                None if self.local_ground_m is None else round(self.local_ground_m, 6)
            ),
            "objects": [item.to_metadata() for item in self.contributions],
            "conflicts": list(self.conflicts),
            "provenance": dict(self.provenance),
        }


@dataclass(frozen=True)
class OccupancyReconciliationReport:
    scene_id: str
    model_snapshot_id: str
    body: BodyVerticalModel
    status_digest_before: str
    status_digest_after: str
    status_counts_before: Mapping[str, int]
    status_counts_after: Mapping[str, int]
    changed_cells: tuple[CellReconciliation, ...]
    audited_cells: tuple[CellReconciliation, ...]
    conflicts: tuple[str, ...]
    limitations: tuple[str, ...]
    corrected_statuses: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self, *, include_audited: bool = False) -> dict:
        payload = {
            "schema": OCCUPANCY_RECONCILIATION_SCHEMA,
            "scene_id": self.scene_id,
            "model_snapshot_id": self.model_snapshot_id,
            "body_model": self.body.to_metadata(),
            "vertical_precision_m": VERTICAL_PRECISION_M,
            "ground_attachment_tolerance_m": GROUND_ATTACHMENT_TOLERANCE_M,
            "status_digest_before": self.status_digest_before,
            "status_digest_after": self.status_digest_after,
            "status_counts_before": dict(self.status_counts_before),
            "status_counts_after": dict(self.status_counts_after),
            "changed_cell_count": len(self.changed_cells),
            "changed_cells": [item.to_metadata() for item in self.changed_cells],
            "conflicts": list(self.conflicts),
            "limitations": list(self.limitations),
            "provenance": dict(self.provenance),
        }
        if include_audited:
            payload["audited_cells"] = [
                item.to_metadata() for item in self.audited_cells
            ]
        return payload


def _counts(statuses: Sequence[str]) -> dict[str, int]:
    counts = {CELL_CLEAR: 0, CELL_OCCUPIED: 0, CELL_UNKNOWN: 0}
    for item in statuses:
        counts[item] = counts.get(item, 0) + 1
    return dict(sorted(counts.items()))


def _object_span(item: Any) -> tuple[Any, str, float, float, float, float, float, float]:
    """Cache the axis-aligned world spans once per object.

    ``OrientedBox.x_span``/``y_span`` derive eight rotated vertices on every
    access; a cell-by-object audit over thousands of objects must not pay that
    cost repeatedly.
    """

    box = item.world_box
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    return (
        item,
        str(item.source_object_id),
        float(x0),
        float(x1),
        float(y0),
        float(y1),
        float(z0),
        float(z1),
    )


def _cell_candidates(
    spans: Sequence[tuple[Any, str, float, float, float, float, float, float]],
    *,
    cell_x: float,
    cell_y: float,
    half_cell_m: float,
    body: BodyVerticalModel,
) -> tuple[Any, ...]:
    found = []
    for item, _oid, x0, x1, y0, y1, z0, _z1 in spans:
        if z0 > body.body_top_m:
            continue
        if (
            x1 >= cell_x - half_cell_m
            and x0 <= cell_x + half_cell_m
            and y1 >= cell_y - half_cell_m
            and y0 <= cell_y + half_cell_m
        ):
            found.append(item)
    return tuple(found)


def _cell_record_map(
    cell_evidence: Sequence[Mapping[str, Any]],
) -> dict[tuple[int, int], Mapping[str, Any]]:
    records: dict[tuple[int, int], Mapping[str, Any]] = {}
    for item in cell_evidence:
        try:
            key = (int(item["ix"]), int(item["iy"]))
        except (KeyError, TypeError, ValueError):
            continue
        records.setdefault(key, item)
    return records


def _ground_z(record: Optional[Mapping[str, Any]]) -> Optional[float]:
    if record is None:
        return None
    ground = record.get("ground_query")
    if isinstance(ground, Mapping):
        value = ground.get("ground_z_m")
        if value is not None:
            try:
                return float(value)
            except (TypeError, ValueError):
                return None
    value = record.get("ground_surface_top_m")
    if value is not None:
        try:
            return float(value)
        except (TypeError, ValueError):
            return None
    return None


def _vertical(record: Optional[Mapping[str, Any]]) -> Mapping[str, Any]:
    if record is None:
        return {}
    vertical = record.get("vertical_query")
    if isinstance(vertical, Mapping):
        return vertical
    # Runtime ``CellEvidence`` records persist the final status/cause but not
    # the per-query detail.  A BODY_HEIGHT_RAY_HIT cause is positive physical
    # evidence; a measured clear status is an independent clear column.
    cause = str(record.get("cause") or "")
    if "BODY_HEIGHT_RAY_HIT" in cause:
        return {"status": "KNOWN_OBSTACLE", "body_object_ids": []}
    if str(record.get("status") or "") == CLASS_CLEAR_AT_TESTED_QUERY:
        return {"status": CLASS_CLEAR_AT_TESTED_QUERY, "body_object_ids": []}
    return {"status": "UNKNOWN", "body_object_ids": []}


def _ground_valid(record: Optional[Mapping[str, Any]]) -> bool:
    if record is None:
        return False
    ground = record.get("ground_query")
    if not isinstance(ground, Mapping):
        return False
    return str(ground.get("status") or "") == "GROUND_VALID"


def _probe_hits(
    record: Optional[Mapping[str, Any]], object_id: str
) -> tuple[float, ...]:
    if record is None:
        return ()
    probes = record.get("probe_hits_by_object")
    if not isinstance(probes, Mapping):
        return ()
    values = probes.get(object_id)
    if not values:
        return ()
    floats = []
    for value in values:
        try:
            floats.append(float(value))
        except (TypeError, ValueError):
            continue
    return tuple(floats)


def _contribution(
    item: Any,
    *,
    body: BodyVerticalModel,
    level_id: str,
    local_ground_m: Optional[float],
    object_hit_ids: Sequence[str],
    probe_hits: Sequence[float],
    model_snapshot_id: str,
) -> ObjectContribution:
    box = item.world_box
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    classification = item.classification_for_level(level_id)
    if classification is None and item.level_classifications:
        classification = item.level_classifications[0]
    geometry_class = (
        None if classification is None else classification.geometry_class
    )
    semantic_blocks = (
        None if classification is None else classification.blocks_vehicle_body
    )
    object_id = str(item.source_object_id)
    body_lower = body.body_lower_at(local_ground_m)
    # A real vertical probe measures the physical surface; the bbox is only a
    # world-space envelope and must not over-approximate a measured top.
    top = z1 if not probe_hits else max(probe_hits)
    ground_attached = (
        local_ground_m is not None
        and z0 <= local_ground_m + GROUND_ATTACHMENT_TOLERANCE_M
    )
    if object_id in object_hit_ids:
        body_band_hit = True
    elif probe_hits:
        body_band_hit = any(
            body_lower - VERTICAL_PRECISION_M
            <= value
            <= body.body_top_m + VERTICAL_PRECISION_M
            for value in probe_hits
        )
    else:
        body_band_hit = False
    conflicts: list[str] = []
    if (
        semantic_blocks is False
        and geometry_class in NON_BLOCKING_SEMANTIC_CLASSES
        and top > body_lower + VERTICAL_PRECISION_M
    ):
        conflicts.append(CONFLICT_SEMANTIC_BODY)
    if (
        geometry_class == CLASS_LOW_FIXTURE
        and ground_attached
        and top > body_lower + VERTICAL_PRECISION_M
    ):
        conflicts.append(CONFLICT_RAISED_FIXTURE)
    if semantic_blocks is True and top <= body_lower - VERTICAL_PRECISION_M:
        conflicts.append(CONFLICT_SEMANTIC_PHYSICS)
    if item.source_snapshot_id != model_snapshot_id:
        conflicts.append(CONFLICT_STALE_GEOMETRY)
    non_blocking = bool(
        ground_attached
        and semantic_blocks is not True
        and not body_band_hit
        and top <= body_lower - VERTICAL_PRECISION_M
        and conflicts == []
    )
    return ObjectContribution(
        object_id=object_id,
        name=str(item.name),
        geometry_class=geometry_class,
        semantic_blocks_vehicle_body=semantic_blocks,
        x_span_m=(float(x0), float(x1)),
        y_span_m=(float(y0), float(y1)),
        z_span_m=(float(z0), float(z1)),
        physical_top_m=float(top),
        local_ground_m=local_ground_m,
        body_lower_m=body_lower,
        top_above_ground_m=(
            None if local_ground_m is None else float(top - local_ground_m)
        ),
        top_minus_body_lower_m=float(top - body_lower),
        ground_attached=bool(ground_attached),
        body_band_hit=bool(body_band_hit),
        ray_confirmed=bool(probe_hits),
        non_blocking=non_blocking,
        conflicts=tuple(dict.fromkeys(conflicts)),
    )


def reconcile_scene_occupancy(
    occupancy: Any,
    model: SceneGeometryModel,
    *,
    body: BodyVerticalModel,
    cell_evidence: Sequence[Mapping[str, Any]] = (),
    expected_scene_id: Optional[str] = None,
    expected_frame: Optional[int] = None,
    evidence_frame: Optional[int] = None,
    level_id: Optional[str] = None,
) -> OccupancyReconciliationReport:
    """Reconcile an ``OccupancyEvidence`` grid with the measured scene model.

    ``occupancy`` is the canonical production evidence object (duck-typed:
    ``origin_xy``, ``step_m``, ``nx``, ``ny``, ``statuses``, ``scene_id``,
    ``frame_after``).  ``cell_evidence`` are real capture cell records; without
    them no cell can be downgraded, because a semantic label is never enough.
    """

    statuses = tuple(str(item) for item in occupancy.statuses)
    digest_before = _status_digest(statuses)
    counts_before = _counts(statuses)
    scene_id = str(occupancy.scene_id)
    frame = int(occupancy.frame_after)
    selected_level = level_id or str(model.dominant_level_id or "")
    identity_conflict: list[str] = []
    if expected_scene_id is not None and expected_scene_id != scene_id:
        identity_conflict.append(CONFLICT_SCENE_IDENTITY)
    if expected_frame is not None and int(expected_frame) != frame:
        identity_conflict.append(CONFLICT_FRAME_MISMATCH)

    records = _cell_record_map(cell_evidence)
    object_by_id = {
        str(item.source_object_id): item
        for item in model.objects
        if item.world_box is not None
    }
    object_spans = tuple(_object_span(item) for item in object_by_id.values())
    half = 0.5 * float(occupancy.step_m)
    new_statuses = list(statuses)
    audited: list[CellReconciliation] = []
    changed: list[CellReconciliation] = []
    report_conflicts: set[str] = set(identity_conflict)
    stale_evidence = (
        evidence_frame is not None and int(evidence_frame) != int(frame)
    )
    if stale_evidence:
        report_conflicts.add(CONFLICT_STALE_EVIDENCE)

    for index, status_before in enumerate(statuses):
        if status_before == CELL_CLEAR:
            continue
        iy, ix = divmod(index, int(occupancy.nx))
        x_m = float(occupancy.origin_xy[0]) + ix * float(occupancy.step_m)
        y_m = float(occupancy.origin_xy[1]) + iy * float(occupancy.step_m)
        record = records.get((ix, iy))
        vertical = _vertical(record)
        vertical_status = (
            None if not vertical else str(vertical.get("status") or "UNKNOWN")
        )
        cause = None
        if record is not None:
            cause = record.get("final_cause") or record.get("cause")
        local_ground = _ground_z(record)
        object_hit_ids = tuple(
            str(value)
            for value in (
                vertical.get("body_object_ids")
                or record.get("targeted_evidence", {}).get("confirmed_object_ids", ())
                if record is not None
                else ()
            )
        )
        cell_candidates = _cell_candidates(
            object_spans,
            cell_x=x_m,
            cell_y=y_m,
            half_cell_m=half,
            body=body,
        )
        probe_map = record.get("probe_hits_by_object") if record is not None else None
        probe_keys = (
            tuple(str(key) for key in probe_map)
            if isinstance(probe_map, Mapping)
            else ()
        )
        attribution_source = (
            "CAPTURE_BODY_OBJECT_IDS"
            if object_hit_ids
            else (
                "RAY_PROBE_BBOX_ATTRIBUTION" if probe_keys else "NONE"
            )
        )

        if status_before == CELL_UNKNOWN:
            decision = DECISION_PRESERVED_UNKNOWN
            contributions: tuple[ObjectContribution, ...] = ()
            conflicts: tuple[str, ...] = ()
        elif identity_conflict:
            decision = DECISION_PRESERVED_CONFLICT
            contributions = ()
            conflicts = tuple(identity_conflict)
        elif record is None:
            decision = DECISION_PRESERVED_NO_EVIDENCE
            contributions = ()
            conflicts = ("NO_CELL_EVIDENCE",)
        elif vertical_status == "KNOWN_OBSTACLE":
            decision = DECISION_PRESERVED_BODY_HIT
            hit_ids = object_hit_ids or probe_keys
            contributions = tuple(
                _contribution(
                    object_by_id[object_id],
                    body=body,
                    level_id=selected_level,
                    local_ground_m=local_ground,
                    # Only capture-attributed ids are positive body hits; a
                    # probe fallback uses the measured hit height instead.
                    object_hit_ids=object_hit_ids,
                    probe_hits=_probe_hits(record, object_id),
                    model_snapshot_id=model.snapshot_id,
                )
                for object_id in hit_ids
                if object_id in object_by_id
            )
            conflicts = tuple(
                sorted(
                    {
                        value
                        for item in contributions
                        for value in item.conflicts
                    }
                )
            )
            if not contributions:
                conflicts = tuple(dict.fromkeys((*conflicts, CONFLICT_UNATTRIBUTED)))
        else:
            candidates = cell_candidates
            contributions = tuple(
                _contribution(
                    item,
                    body=body,
                    level_id=selected_level,
                    local_ground_m=local_ground,
                    object_hit_ids=object_hit_ids,
                    probe_hits=_probe_hits(record, str(item.source_object_id)),
                    model_snapshot_id=model.snapshot_id,
                )
                for item in candidates
            )
            if not contributions:
                decision = DECISION_PRESERVED_INSUFFICIENT
                conflicts = ("NO_OBJECT_GEOMETRY_FOR_CELL",)
            elif any(not item.non_blocking for item in contributions):
                decision = DECISION_PRESERVED_BLOCKING
                conflicts = tuple(
                    sorted(
                        {
                            value
                            for item in contributions
                            for value in item.conflicts
                        }
                    )
                )
            elif (
                vertical_status != CLASS_CLEAR_AT_TESTED_QUERY
                or not _ground_valid(record)
                or stale_evidence
            ):
                # A semantic label plus a bbox below the band is not enough:
                # the cell needs its own clear body-height measurement, a valid
                # ground measurement and evidence from the occupancy frame
                # before anything is downgraded.
                decision = DECISION_PRESERVED_INSUFFICIENT
                conflicts = (
                    (CONFLICT_STALE_EVIDENCE,)
                    if stale_evidence
                    else ("NO_INDEPENDENT_CLEAR_MEASUREMENT",)
                )
            else:
                # Every object is ground-attached, physically below the body
                # plane and the cell column measured clear at body height.
                decision = DECISION_DOWNGRADED
                conflicts = ()
                new_statuses[index] = CELL_CLEAR

        if len(contributions) > 1:
            conflicts = tuple(dict.fromkeys((*conflicts, CONFLICT_MULTI_OBJECT)))
        for value in conflicts:
            report_conflicts.add(value)
        cell = CellReconciliation(
            cell_id=f"x{ix}_y{iy}",
            ix=ix,
            iy=iy,
            x_m=x_m,
            y_m=y_m,
            status_before=status_before,
            status_after=new_statuses[index],
            decision=decision,
            cause=None if cause is None else str(cause),
            vertical_status=vertical_status,
            local_ground_m=local_ground,
            contributions=contributions,
            conflicts=conflicts,
            provenance={
                "scene_id": scene_id,
                "frame": frame,
                "capture_run_id": (
                    None if record is None else record.get("run_id")
                ),
                "cell_evidence_present": record is not None,
                "attribution_source": attribution_source,
            },
        )
        audited.append(cell)
        if cell.changed:
            changed.append(cell)

    digest_after = _status_digest(new_statuses)
    return OccupancyReconciliationReport(
        scene_id=scene_id,
        model_snapshot_id=str(model.snapshot_id),
        body=body,
        status_digest_before=digest_before,
        status_digest_after=digest_after,
        status_counts_before=counts_before,
        status_counts_after=_counts(new_statuses),
        changed_cells=tuple(changed),
        audited_cells=tuple(audited),
        conflicts=tuple(sorted(report_conflicts)),
        limitations=(
            "OCCUPIED -> CLEAR requires a per-cell body-height ray probe and "
            "ground-attached geometry below the body plane minus 1 mm",
            "the per-cell evidence must come from the occupancy frame; a "
            "cross-frame probe cannot downgrade a cell",
            "UNKNOWN, CLEAR and OUTSIDE_COVERAGE are never changed by this module",
            "a semantic surface-marking label is necessary but never sufficient",
            "the scene model carries bounding-box envelopes, not collision meshes",
        ),
        corrected_statuses=tuple(new_statuses),
        provenance={
            "cell_evidence_count": len(records),
            "object_count": len(object_by_id),
            "expected_scene_id": expected_scene_id,
            "expected_frame": expected_frame,
            "evidence_frame": evidence_frame,
            "evidence_frame_matches": not stale_evidence,
            "vertical_precision_m": VERTICAL_PRECISION_M,
        },
    )