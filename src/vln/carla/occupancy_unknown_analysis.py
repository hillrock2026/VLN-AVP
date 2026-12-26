"""Diagnostic analysis of UNKNOWN occupancy cells.

UNKNOWN is preserved. This module only explains why the existing production
capture left a cell UNKNOWN and whether it lies on a planned swept path. It
never promotes a cell to CLEAR/VACANT.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "UNKNOWN_CAUSE_CATEGORIES",
    "UnknownCellEvidence",
    "UnknownOccupancyAnalysis",
    "analyze_unknown_cells",
    "assess_occupancy_freshness",
]

UNKNOWN_CAUSE_CATEGORIES = {
    "TARGETED_OBJECT_MESH_UNRESOLVED": "OBJECT_MESH_UNRESOLVED",
    "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC": "BODY_HIT_UNATTRIBUTED",
    "CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE": "OBB_OVERLAP_AMBIGUOUS",
    "HORIZONTAL_QUERY_ERROR_OR_ORIGIN_INSIDE_GEOMETRY": "QUERY_OR_ORIGIN_ERROR",
    "GROUND_EVIDENCE_INVALID": "GROUND_EVIDENCE_INVALID",
}


def _category(cause: Optional[str]) -> str:
    if not cause or cause == "UNRECORDED":
        return "UNRECORDED"
    for token, category in UNKNOWN_CAUSE_CATEGORIES.items():
        if token in cause:
            return category
    return "OTHER"


def _point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    inside = False
    count = len(polygon)
    for index in range(count):
        x1, y1 = float(polygon[index][0]), float(polygon[index][1])
        x2, y2 = float(polygon[(index + 1) % count][0]), float(
            polygon[(index + 1) % count][1]
        )
        if (y1 > y) != (y2 > y):
            intersection = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < intersection:
                inside = not inside
    return inside


def _point_segment_distance(
    x: float, y: float, a: Sequence[float], b: Sequence[float]
) -> float:
    dx = float(b[0]) - float(a[0])
    dy = float(b[1]) - float(a[1])
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(x - float(a[0]), y - float(a[1]))
    t = ((x - float(a[0])) * dx + (y - float(a[1])) * dy) / length_sq
    t = min(1.0, max(0.0, t))
    px = float(a[0]) + t * dx
    py = float(a[1]) + t * dy
    return math.hypot(x - px, y - py)


def _distance_to_polyline(
    x: float, y: float, polyline: Sequence[Sequence[float]]
) -> Optional[float]:
    if len(polyline) < 2:
        return None
    return min(
        _point_segment_distance(x, y, polyline[i], polyline[i + 1])
        for i in range(len(polyline) - 1)
    )


@dataclass(frozen=True)
class UnknownCellEvidence:
    ix: int
    iy: int
    x_m: float
    y_m: float
    scope: str
    cause: str
    cause_category: str
    on_swept_path: Optional[bool] = None
    distance_to_swept_path_m: Optional[float] = None
    evidence_timestamp_utc: Optional[str] = None
    query_ids: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "ix": self.ix,
            "iy": self.iy,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "scope": self.scope,
            "cause": self.cause,
            "cause_category": self.cause_category,
            "on_swept_path": self.on_swept_path,
            "distance_to_swept_path_m": (
                None
                if self.distance_to_swept_path_m is None
                else round(self.distance_to_swept_path_m, 4)
            ),
            "evidence_timestamp_utc": self.evidence_timestamp_utc,
            "query_ids": list(self.query_ids),
        }


@dataclass(frozen=True)
class UnknownOccupancyAnalysis:
    unknown_total: int
    scope_counts: Mapping[str, int]
    cause_counts: Mapping[str, int]
    target_unknown: int
    adjacent_unknown: int
    swept_path_unknown: Optional[int]
    cells: tuple[UnknownCellEvidence, ...]
    observations: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.unknown_occupancy_analysis.v1",
            "unknown_total": self.unknown_total,
            "scope_counts": dict(self.scope_counts),
            "cause_counts": dict(self.cause_counts),
            "target_unknown": self.target_unknown,
            "adjacent_unknown": self.adjacent_unknown,
            "swept_path_unknown": self.swept_path_unknown,
            "cells": [cell.to_metadata() for cell in self.cells],
            "observations": dict(self.observations),
            "promotion": "NONE: UNKNOWN cells remain UNKNOWN",
        }


def analyze_unknown_cells(
    occupancy_payload: Mapping[str, Any],
    capture_payload: Mapping[str, Any],
    *,
    target_polygon: Sequence[Sequence[float]],
    target_envelope: Sequence[float],
    adjacent_margin_m: float = 2.0,
    swept_path: Optional[Sequence[Sequence[float]]] = None,
    swept_half_width_m: float = 1.2,
) -> UnknownOccupancyAnalysis:
    """Explain every final-grid UNKNOWN cell from its retained query evidence."""

    if len(target_envelope) != 4:
        raise ValueError("target_envelope must be (x_min, x_max, y_min, y_max)")
    if len(target_polygon) < 3:
        raise ValueError("target_polygon needs at least three points")
    if adjacent_margin_m < 0.0 or swept_half_width_m <= 0.0:
        raise ValueError("margins must be positive")
    origin = tuple(float(v) for v in occupancy_payload["origin_xy_m"])
    step = float(occupancy_payload["step_m"])
    if len(origin) != 2 or step <= 0.0:
        raise ValueError("occupancy payload has an invalid grid transform")
    evidence_by_cell = {
        (int(item["ix"]), int(item["iy"])): item
        for item in capture_payload.get("cell_evidence") or ()
    }
    x_min, x_max, y_min, y_max = (float(v) for v in target_envelope)
    cells: list[UnknownCellEvidence] = []
    scope_counts = {"TARGET": 0, "ADJACENT": 0, "OUTSIDE": 0}
    cause_counts: dict[str, int] = {}
    swept_count = 0 if swept_path is not None else None
    for item in occupancy_payload.get("unknown_cells") or ():
        ix = int(item["ix"])
        iy = int(item["iy"])
        x = origin[0] + ix * step
        y = origin[1] + iy * step
        if _point_in_polygon(x, y, target_polygon):
            scope = "TARGET"
        elif (
            x_min - adjacent_margin_m <= x <= x_max + adjacent_margin_m
            and y_min - adjacent_margin_m <= y <= y_max + adjacent_margin_m
        ):
            scope = "ADJACENT"
        else:
            scope = "OUTSIDE"
        scope_counts[scope] += 1
        retained = evidence_by_cell.get((ix, iy), {})
        cause = str(
            retained.get("cause")
            or item.get("cause")
            or "UNRECORDED"
        )
        category = _category(cause)
        cause_counts[category] = cause_counts.get(category, 0) + 1
        path_distance = (
            None if swept_path is None else _distance_to_polyline(x, y, swept_path)
        )
        on_path = (
            None
            if path_distance is None
            else bool(path_distance <= swept_half_width_m)
        )
        if on_path:
            swept_count += 1
        cells.append(
            UnknownCellEvidence(
                ix=ix,
                iy=iy,
                x_m=x,
                y_m=y,
                scope=scope,
                cause=cause,
                cause_category=category,
                on_swept_path=on_path,
                distance_to_swept_path_m=path_distance,
                evidence_timestamp_utc=retained.get("evidence_timestamp_utc"),
                query_ids=tuple(str(v) for v in retained.get("query_ids") or ()),
            )
        )
    return UnknownOccupancyAnalysis(
        unknown_total=len(cells),
        scope_counts=scope_counts,
        cause_counts=cause_counts,
        target_unknown=scope_counts["TARGET"],
        adjacent_unknown=scope_counts["ADJACENT"],
        swept_path_unknown=swept_count,
        cells=tuple(cells),
        observations={
            "occupancy_source_run_id": occupancy_payload.get("source_run_id"),
            "occupancy_frames": [
                occupancy_payload.get("frame_before"),
                occupancy_payload.get("frame_after"),
            ],
            "capture_frame_window": [
                capture_payload.get("frame_before"),
                capture_payload.get("frame_after"),
            ],
            "adjacent_margin_m": adjacent_margin_m,
            "swept_half_width_m": swept_half_width_m,
            "cause_semantics": dict(UNKNOWN_CAUSE_CATEGORIES),
        },
    )

def assess_occupancy_freshness(
    captured_at_utc: str,
    *,
    now_utc: Optional[datetime] = None,
    max_age_s: float = 120.0,
) -> dict:
    """Reject historical occupancy as route-clearance evidence."""

    if type(captured_at_utc) is not str or not captured_at_utc.strip():
        raise ValueError("captured_at_utc must be a non-blank string")
    if max_age_s <= 0.0:
        raise ValueError("max_age_s must be positive")
    captured = datetime.fromisoformat(captured_at_utc.replace("Z", "+00:00"))
    now = now_utc or datetime.now(timezone.utc)
    if captured.tzinfo is None:
        captured = captured.replace(tzinfo=timezone.utc)
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    age = (now - captured).total_seconds()
    return {
        "fresh": bool(-1.0 <= age <= float(max_age_s)),
        "age_s": round(age, 3),
        "max_age_s": float(max_age_s),
        "captured_at_utc": captured_at_utc,
        "reason": None
        if -1.0 <= age <= float(max_age_s)
        else (
            "OCCUPANCY_EVIDENCE_FUTURE"
            if age < -1.0
            else "OCCUPANCY_EVIDENCE_STALE"
        ),
    }
