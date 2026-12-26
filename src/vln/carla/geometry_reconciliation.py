"""CAP-18.03-01: geometry-aware evidence reconciliation.

CARLA 0.10.0 exposes:

* ``world.get_environment_objects`` -> world-space bounding-box envelopes;
* ``world.get_level_bbs`` -> level bounding-box envelopes;
* ``actor.bounding_box`` -> actor-local box + actor transform;
* ``world.cast_ray`` -> physical ray hits (no actor id);
* ``BoundingBox.get_world_vertices`` -> the eight bbox corners.

It does **not** expose a collision mesh, collision shape or mesh asset path.
This module therefore never treats a bbox as a collision mesh, never treats a
raycast miss as CLEAR, and never merges evidence with mismatched identity.

The reconciled cell states are:

``RAY_CONFIRMED_OBSTACLE``  occupancy body-height ray hit (positive evidence)
``BBOX_ONLY_AMBIGUOUS``     only a bbox envelope overlaps; not an obstacle proof
``MEASURED_CLEAR``          the occupancy pipeline measured the cell clear
``UNKNOWN_PRESERVED``       no positive evidence; UNKNOWN stays UNKNOWN
``EVIDENCE_CONFLICT``       identity/frame/source conflict; fail closed
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "RECONCILIATION_SCHEMA",
    "SOURCE_ACTOR_BBOX",
    "SOURCE_ENVIRONMENT_BBOX",
    "SOURCE_LEVEL_BBOX",
    "SOURCE_OCCUPANCY_CELL",
    "SOURCE_RAYCAST_HIT",
    "SOURCE_RAYCAST_MISS",
    "SOURCE_SENSOR_DEPTH",
    "STATE_BBOX_ONLY_AMBIGUOUS",
    "STATE_EVIDENCE_CONFLICT",
    "STATE_MEASURED_CLEAR",
    "STATE_RAY_CONFIRMED_OBSTACLE",
    "STATE_UNKNOWN_PRESERVED",
    "CellReconciliation",
    "GeometryObjectEvidence",
    "GeometryReconciliationReport",
    "reconcile_geometry_evidence",
]

RECONCILIATION_SCHEMA = "vln.carla.geometry_reconciliation.v1"

SOURCE_ENVIRONMENT_BBOX = "ENVIRONMENT_OBJECT_BBOX"
SOURCE_LEVEL_BBOX = "LEVEL_BOUNDING_BOX"
SOURCE_ACTOR_BBOX = "ACTOR_BOUNDING_BOX"
SOURCE_RAYCAST_HIT = "RAYCAST_HIT"
SOURCE_RAYCAST_MISS = "RAYCAST_MISS"
SOURCE_OCCUPANCY_CELL = "OCCUPANCY_CELL"
SOURCE_SENSOR_DEPTH = "SENSOR_DEPTH"

STATE_RAY_CONFIRMED_OBSTACLE = "RAY_CONFIRMED_OBSTACLE"
STATE_BBOX_ONLY_AMBIGUOUS = "BBOX_ONLY_AMBIGUOUS"
STATE_MEASURED_CLEAR = "MEASURED_CLEAR"
STATE_UNKNOWN_PRESERVED = "UNKNOWN_PRESERVED"
STATE_EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"

_KNOWN = "KNOWN_OBSTACLE"
_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
_UNKNOWN = "UNKNOWN"
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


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
class GeometryObjectEvidence:
    """One real object envelope with provenance and explicit limitations."""

    object_id: str
    name: str
    source: str
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    z_span_m: tuple[float, float]
    center_xy_m: tuple[float, float]
    rotation_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ray_confirmed: Optional[bool] = None
    bbox_model: str = "AXIS_ALIGNED_WORLD_ENVELOPE"
    collision_geometry: str = "NOT_EXPOSED_BY_CARLA_0.10"
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for span in (self.x_span_m, self.y_span_m, self.z_span_m):
            if len(span) != 2 or span[0] > span[1]:
                raise ValueError("object spans must be ordered pairs")
            _finite(span[0], "span")
            _finite(span[1], "span")

    @property
    def polygon(self) -> tuple[tuple[float, float], ...]:
        x0, x1 = self.x_span_m
        y0, y1 = self.y_span_m
        return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))

    def contains_xy(self, x: float, y: float, *, margin_m: float = 0.0) -> bool:
        return (
            self.x_span_m[0] - margin_m <= x <= self.x_span_m[1] + margin_m
            and self.y_span_m[0] - margin_m <= y <= self.y_span_m[1] + margin_m
        )

    def body_z_overlap(
        self, body_bottom_m: float, body_top_m: float
    ) -> bool:
        return (
            self.z_span_m[1] >= body_bottom_m
            and self.z_span_m[0] <= body_top_m
        )

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "source": self.source,
            "x_span_m": list(self.x_span_m),
            "y_span_m": list(self.y_span_m),
            "z_span_m": list(self.z_span_m),
            "center_xy_m": list(self.center_xy_m),
            "rotation_deg": list(self.rotation_deg),
            "ray_confirmed": self.ray_confirmed,
            "bbox_model": self.bbox_model,
            "collision_geometry": self.collision_geometry,
            "provenance": _jsonable(self.provenance),
        }


@dataclass(frozen=True)
class CellReconciliation:
    cell_id: str
    ix: int
    iy: int
    x_m: float
    y_m: float
    occupancy_status: str
    occupancy_cause: Optional[str]
    state: str
    object_ids: tuple[str, ...]
    matched_object_sources: tuple[str, ...]
    ray_confirmed: bool
    conflicts: tuple[str, ...]
    confidence: float
    identity_ambiguities: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "CellReconciliation":
        return cls(
            cell_id=str(payload["cell_id"]),
            ix=int(payload["ix"]),
            iy=int(payload["iy"]),
            x_m=float(payload["x_m"]),
            y_m=float(payload["y_m"]),
            occupancy_status=str(payload.get("occupancy_status") or "UNKNOWN"),
            occupancy_cause=payload.get("occupancy_cause"),
            state=str(payload["state"]),
            object_ids=tuple(str(v) for v in payload.get("object_ids", ())),
            matched_object_sources=tuple(
                str(v) for v in payload.get("matched_object_sources", ())
            ),
            ray_confirmed=bool(payload.get("ray_confirmed")),
            conflicts=tuple(str(v) for v in payload.get("conflicts", ())),
            confidence=float(payload.get("confidence") or 0.0),
            identity_ambiguities=tuple(
                str(v) for v in payload.get("identity_ambiguities", ())
            ),
            provenance=dict(payload.get("provenance") or {}),
        )

    @property
    def physical(self) -> bool:
        return self.state == STATE_RAY_CONFIRMED_OBSTACLE

    @property
    def ambiguous(self) -> bool:
        return self.state == STATE_BBOX_ONLY_AMBIGUOUS

    def to_metadata(self) -> dict:
        return {
            "cell_id": self.cell_id,
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "occupancy_status": self.occupancy_status,
            "occupancy_cause": self.occupancy_cause,
            "state": self.state,
            "object_ids": list(self.object_ids),
            "matched_object_sources": list(self.matched_object_sources),
            "ray_confirmed": self.ray_confirmed,
            "conflicts": list(self.conflicts),
            "identity_ambiguities": list(self.identity_ambiguities),
            "confidence": round(self.confidence, 6),
            "provenance": _jsonable(self.provenance),
        }


@dataclass(frozen=True)
class GeometryReconciliationReport:
    scene_id: str
    frame_before: Optional[int]
    frame_after: Optional[int]
    captured_at_utc: Optional[str]
    cells: tuple[CellReconciliation, ...]
    objects: tuple[GeometryObjectEvidence, ...]
    state_counts: Mapping[str, int]
    conflict_count: int
    source_counts: Mapping[str, int]
    limitations: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_metadata(
        cls, payload: Mapping[str, Any]
    ) -> "GeometryReconciliationReport":
        return cls(
            scene_id=str(payload["scene_id"]),
            frame_before=payload.get("frame_before"),
            frame_after=payload.get("frame_after"),
            captured_at_utc=payload.get("captured_at_utc"),
            cells=tuple(
                CellReconciliation.from_metadata(item)
                for item in payload.get("cells", ())
            ),
            objects=(),
            state_counts=dict(payload.get("state_counts") or {}),
            conflict_count=int(payload.get("conflict_count") or 0),
            source_counts=dict(payload.get("source_counts") or {}),
            limitations=tuple(str(v) for v in payload.get("limitations", ())),
            provenance=dict(payload.get("provenance") or {}),
        )

    def cell_map(self) -> dict[str, CellReconciliation]:
        return {cell.cell_id: cell for cell in self.cells}

    def to_metadata(self) -> dict:
        return {
            "schema": RECONCILIATION_SCHEMA,
            "scene_id": self.scene_id,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "captured_at_utc": self.captured_at_utc,
            "cell_count": len(self.cells),
            "object_count": len(self.objects),
            "state_counts": dict(self.state_counts),
            "conflict_count": self.conflict_count,
            "source_counts": dict(self.source_counts),
            "limitations": list(self.limitations),
            "provenance": _jsonable(self.provenance),
            "objects": [item.to_metadata() for item in self.objects],
            "cells": [item.to_metadata() for item in self.cells],
        }


def _objects_from_static_payload(
    payload: Mapping[str, Any],
) -> tuple[GeometryObjectEvidence, ...]:
    objects: list[GeometryObjectEvidence] = []
    for item in payload.get("environment_objects", ()):
        box = item.get("world_bounding_box") or {}
        x_span = box.get("x_span_m")
        y_span = box.get("y_span_m")
        z_span = box.get("z_span_m")
        center = box.get("center_m")
        if not (x_span and y_span and z_span and center):
            continue
        objects.append(
            GeometryObjectEvidence(
                object_id=str(item.get("object_id")),
                name=str(item.get("name") or ""),
                source=SOURCE_ENVIRONMENT_BBOX,
                x_span_m=(float(x_span[0]), float(x_span[1])),
                y_span_m=(float(y_span[0]), float(y_span[1])),
                z_span_m=(float(z_span[0]), float(z_span[1])),
                center_xy_m=(float(center[0]), float(center[1])),
                rotation_deg=tuple(
                    float(v) for v in (box.get("rotation_deg") or (0.0, 0.0, 0.0))
                ),
                ray_confirmed=False,
                provenance={
                    "source_api": item.get("source_api"),
                    "frame": payload.get("frame"),
                    "captured_at_utc": payload.get("captured_at_utc"),
                },
            )
        )
    for item in payload.get("live_actors", ()):
        box = item.get("bounding_box_local") or {}
        transform = item.get("transform") or {}
        loc = (transform.get("location_m") or (0.0, 0.0, 0.0))
        extent = (box.get("extent_m") or (0.0, 0.0, 0.0))
        offset = (box.get("location_m") or (0.0, 0.0, 0.0))
        center_x = float(loc[0]) + float(offset[0])
        center_y = float(loc[1]) + float(offset[1])
        center_z = float(loc[2]) + float(offset[2])
        objects.append(
            GeometryObjectEvidence(
                object_id=str(item.get("actor_id")),
                name=str(item.get("type_id") or ""),
                source=SOURCE_ACTOR_BBOX,
                x_span_m=(
                    center_x - float(extent[0]),
                    center_x + float(extent[0]),
                ),
                y_span_m=(
                    center_y - float(extent[1]),
                    center_y + float(extent[1]),
                ),
                z_span_m=(
                    center_z - float(extent[2]),
                    center_z + float(extent[2]),
                ),
                center_xy_m=(center_x, center_y),
                rotation_deg=tuple(
                    float(v)
                    for v in (
                        (transform.get("rotation_deg") or (0.0, 0.0, 0.0))
                    )
                ),
                ray_confirmed=None,
                bbox_model="ACTOR_LOCAL_BOX_WORLD_TRANSFORM",
                provenance={
                    "source_api": item.get("source_api"),
                    "frame": payload.get("frame"),
                    "captured_at_utc": payload.get("captured_at_utc"),
                },
            )
        )
    return tuple(objects)


def _objects_from_level_bbs(
    level_bbs: Sequence[Mapping[str, Any]],
) -> tuple[GeometryObjectEvidence, ...]:
    objects: list[GeometryObjectEvidence] = []
    for index, item in enumerate(level_bbs):
        box = item.get("world_bounding_box") or {}
        x_span = box.get("x_span_m")
        y_span = box.get("y_span_m")
        z_span = box.get("z_span_m")
        center = box.get("center_m")
        if not (x_span and y_span and z_span and center):
            continue
        objects.append(
            GeometryObjectEvidence(
                object_id=str(item.get("object_id") or f"level_bb:{index}"),
                name=str(item.get("name") or "level bounding box"),
                source=SOURCE_LEVEL_BBOX,
                x_span_m=(float(x_span[0]), float(x_span[1])),
                y_span_m=(float(y_span[0]), float(y_span[1])),
                z_span_m=(float(z_span[0]), float(z_span[1])),
                center_xy_m=(float(center[0]), float(center[1])),
                ray_confirmed=False,
                provenance={
                    "source_api": "world.get_level_bbs",
                    "frame": item.get("frame"),
                },
            )
        )
    return tuple(objects)


def _object_ids_from_query_ids(query_ids: Sequence[Any]) -> tuple[str, ...]:
    found: list[str] = []
    for item in query_ids:
        text = str(item)
        marker = "_target_"
        if marker not in text:
            continue
        tail = text.split(marker, 1)[1]
        object_id = tail.split("_", 1)[0]
        if object_id and object_id not in found:
            found.append(object_id)
    return tuple(found)


def reconcile_geometry_evidence(
    occupancy_capture: Mapping[str, Any],
    static_geometry: Mapping[str, Any],
    *,
    scene_id: str,
    level_bbs: Sequence[Mapping[str, Any]] = (),
    raycast_probes: Sequence[Mapping[str, Any]] = (),
    body_bottom_m: float = 5.90,
    body_top_m: float = 7.40,
    body_margin_m: float = 0.0,
) -> GeometryReconciliationReport:
    """Associate occupancy cells with real CARLA object envelopes/rays."""

    if not str(scene_id).strip():
        raise ValueError("scene_id must be non-blank")
    objects = list(_objects_from_static_payload(static_geometry))
    objects.extend(_objects_from_level_bbs(level_bbs))
    by_id: dict[str, GeometryObjectEvidence] = {}
    for item in objects:
        by_id.setdefault(item.object_id, item)

    ray_hits_by_cell: dict[str, list[Mapping[str, Any]]] = {}
    for probe in raycast_probes:
        cell_id = probe.get("cell_id")
        if cell_id and probe.get("hit"):
            ray_hits_by_cell.setdefault(str(cell_id), []).append(probe)

    cells: list[CellReconciliation] = []
    state_counts: dict[str, int] = {}
    source_counts: dict[str, int] = {}
    conflicts = 0
    for record in occupancy_capture.get("cell_evidence", ()):
        ix, iy = int(record["ix"]), int(record["iy"])
        cell_id = f"x{ix}_y{iy}"
        spec = occupancy_capture.get("spec") or {}
        step = float(
            occupancy_capture.get("step_m")
            or spec.get("resolution_m")
            or 0.4
        )
        origin = occupancy_capture.get("coverage_xy_m") or (0.0, 0.0, 0.0, 0.0)
        # cell_evidence does not carry x/y; the capture coverage starts at
        # origin + half a cell.
        x = float(origin[0]) + 0.5 * step + ix * step
        y = float(origin[2]) + 0.5 * step + iy * step
        status = str(record.get("status") or _UNKNOWN)
        cause = record.get("cause")
        query_ids = tuple(record.get("query_ids") or ())
        query_object_ids = _object_ids_from_query_ids(query_ids)
        matches = [
            item
            for item in objects
            if item.contains_xy(x, y, margin_m=body_margin_m)
            and item.body_z_overlap(body_bottom_m, body_top_m)
        ]
        matched_ids = tuple(
            dict.fromkeys(
                (*query_object_ids, *(item.object_id for item in matches))
            )
        )
        matched_sources = tuple(
            dict.fromkeys(item.source for item in matches)
        )
        for source in matched_sources:
            source_counts[source] = source_counts.get(source, 0) + 1
        source_counts[SOURCE_OCCUPANCY_CELL] = (
            source_counts.get(SOURCE_OCCUPANCY_CELL, 0) + 1
        )
        if cell_id in ray_hits_by_cell:
            source_counts[SOURCE_RAYCAST_HIT] = (
                source_counts.get(SOURCE_RAYCAST_HIT, 0) + 1
            )

        cell_conflicts: list[str] = []
        identity_ambiguities: list[str] = []
        if len(set(matched_ids)) > 1:
            # Several envelopes/queries may describe adjacent structure or a
            # parked vehicle.  The physical ray hit remains positive evidence,
            # but the object identity is not merged.
            identity_ambiguities.append("MULTIPLE_OBJECT_IDENTITIES_OVERLAP_CELL")
        if record.get("conflict"):
            cell_conflicts.append("OCCUPANCY_EVIDENCE_CONFLICT")
        if record.get("identity_probe") and record.get("identity_mismatch"):
            cell_conflicts.append("OBJECT_IDENTITY_MISMATCH")

        ray_confirmed = bool(
            status == _KNOWN
            and (
                "BODY_HEIGHT_RAY_HIT" in str(cause or "")
                or "BODY_HEIGHT_HIT" in str(cause or "")
                or cell_id in ray_hits_by_cell
            )
        )
        cause_text = str(cause or "")
        bbox_only = (
            "CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE" in cause_text
        )
        if cell_conflicts:
            state = STATE_EVIDENCE_CONFLICT
            confidence = 0.0
            conflicts += 1
        elif status == _KNOWN and ray_confirmed:
            state = STATE_RAY_CONFIRMED_OBSTACLE
            confidence = 0.9
        elif status == _KNOWN and bbox_only:
            # A bbox envelope is not a collision mesh.  A KNOWN cell that
            # rests only on bbox overlap is not promoted to a physical proof.
            state = STATE_BBOX_ONLY_AMBIGUOUS
            confidence = 0.35
        elif status == _CLEAR:
            state = STATE_MEASURED_CLEAR
            confidence = 0.8
        elif bbox_only:
            state = STATE_BBOX_ONLY_AMBIGUOUS
            confidence = 0.2
        else:
            state = STATE_UNKNOWN_PRESERVED
            confidence = 0.0
        state_counts[state] = state_counts.get(state, 0) + 1
        cells.append(
            CellReconciliation(
                cell_id=cell_id,
                ix=ix,
                iy=iy,
                x_m=x,
                y_m=y,
                occupancy_status=status,
                occupancy_cause=None if cause is None else str(cause),
                state=state,
                object_ids=matched_ids,
                matched_object_sources=matched_sources,
                ray_confirmed=ray_confirmed,
                conflicts=tuple(cell_conflicts),
                confidence=confidence,
                identity_ambiguities=tuple(identity_ambiguities),
                provenance={
                    "scene_id": scene_id,
                    "frame_before": occupancy_capture.get("frame_before"),
                    "frame_after": occupancy_capture.get("frame_after"),
                    "captured_at_utc": occupancy_capture.get("captured_at_utc"),
                    "observation_id": record.get("observation_id"),
                    "query_ids": list(query_ids),
                    "spec_scene_id": spec.get("scene_id"),
                },
            )
        )

    return GeometryReconciliationReport(
        scene_id=scene_id,
        frame_before=(
            None
            if occupancy_capture.get("frame_before") is None
            else int(occupancy_capture["frame_before"])
        ),
        frame_after=(
            None
            if occupancy_capture.get("frame_after") is None
            else int(occupancy_capture["frame_after"])
        ),
        captured_at_utc=(
            None
            if occupancy_capture.get("captured_at_utc") is None
            else str(occupancy_capture["captured_at_utc"])
        ),
        cells=tuple(cells),
        objects=tuple(by_id.values()),
        state_counts=dict(sorted(state_counts.items())),
        conflict_count=conflicts,
        source_counts=dict(sorted(source_counts.items())),
        limitations=(
            "CARLA 0.10 exposes bounding-box envelopes, not collision meshes",
            "a bbox envelope is not treated as a collision proof",
            "a raycast miss is not treated as CLEAR",
            "UNKNOWN occupancy stays UNKNOWN",
            "environment objects and level BBs expose no object mesh or collision flag",
        ),
        provenance={
            "occupancy_capture": {
                "scene_id": scene_id,
                "frame_before": occupancy_capture.get("frame_before"),
                "frame_after": occupancy_capture.get("frame_after"),
                "captured_at_utc": occupancy_capture.get("captured_at_utc"),
            },
            "static_geometry": {
                "frame": static_geometry.get("frame"),
                "captured_at_utc": static_geometry.get("captured_at_utc"),
                "environment_object_count": len(
                    static_geometry.get("environment_objects", ())
                ),
                "live_actor_count": len(static_geometry.get("live_actors", ())),
            },
            "level_bb_count": len(level_bbs),
            "raycast_probe_count": len(raycast_probes),
        },
    )