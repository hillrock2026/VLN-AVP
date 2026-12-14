"""CAP-17.02-03-02C: production evidence fusion and target boundary verification.

The module ingests real 02A EvidenceGapReports and real 02B ObservationResults
plus their persisted evidence files, and produces one structured FusionResult:

* target boundary edges are matched to measured boundary support and to new
  associated camera observations (projection + occlusion evidence);
* occupancy cells from multiple frames are fused with explicit semantic
  statuses and confidence; UNKNOWN is never treated as CLEAR;
* conflicts (occupancy status disagreement, boundary support disagreement,
  inherited 02A EVIDENCE_CONFLICT gaps) are retained;
* every result is traceable to evidence ids, frames, SHA-256 and provenance.

It does **not** create a SkillGraph result, graph readiness, request completion,
Agent-Kernel authorization or vehicle motion. It does not verify a boundary from
an unmeasured/estimated source.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.skills.evidence_gap import EvidenceGapReport, GapType
from vln.skills.reobservation import (
    AssociationStatus,
    ObservationResult,
)

from .parking_entities import CameraPose, project_point

__all__ = [
    "FUSION_SCHEMA",
    "BoundaryEdgeStatus",
    "BoundaryStatus",
    "EvidenceFusionError",
    "FusionConflict",
    "FusionFrame",
    "FusionResult",
    "FusionStatus",
    "OccupancyCellObservation",
    "OccupancyCellStatus",
    "OccupancyFrame",
    "OccupancyFusion",
    "TargetBoundaryFusion",
    "boundary_frames_from_observation",
    "boundary_frames_from_source_bundle",
    "fuse_evidence",
    "load_boundary_geometry",
    "occupancy_frame_from_capture",
    "validate_fusion_result",
]

FUSION_SCHEMA = "vln.carla.evidence_fusion.v1"
FUSION_VALIDATION_SCHEMA = "vln.carla.evidence_fusion_validation.v1"

BOUNDARY_SUPPORT_FULL_DISTANCE_M = 0.25
BOUNDARY_SUPPORT_PARTIAL_DISTANCE_M = 0.50
BOUNDARY_SUPPORT_FULL_OVERLAP = 0.90
BOUNDARY_SUPPORT_PARTIAL_OVERLAP = 0.30
CRITICAL_OCCLUSION_LIMIT = 0.10
IMAGE_EDGE_MARGIN_PX = 2.0

_MEASURED_BOUNDARY_KINDS = frozenset(
    {"painted", "collision", "structural", "wall", "column", "painted_line"}
)
_EGO_CAPTURE_STATUSES = frozenset(
    {"EGO_FOOTPRINT_EXCLUDED", "EGO_SELF"}
)


class EvidenceFusionError(ValueError):
    """An input record is malformed or cannot be fused."""


class FusionStatus:
    COMPLETE = "COMPLETE"
    PARTIAL = "PARTIAL"
    CONFLICT = "CONFLICT"
    INSUFFICIENT_EVIDENCE = "INSUFFICIENT_EVIDENCE"
    FAILED = "FAILED"

    ALL = frozenset({COMPLETE, PARTIAL, CONFLICT, INSUFFICIENT_EVIDENCE, FAILED})


class BoundaryStatus:
    VERIFIED = "VERIFIED"
    PARTIAL = "PARTIAL"
    UNVERIFIED = "UNVERIFIED"
    CONFLICT = "CONFLICT"
    NOT_REQUESTED = "NOT_REQUESTED"

    ALL = frozenset({VERIFIED, PARTIAL, UNVERIFIED, CONFLICT, NOT_REQUESTED})


class BoundaryEdgeStatus:
    VERIFIED = "VERIFIED"
    PARTIAL = "PARTIAL"
    UNVERIFIED = "UNVERIFIED"
    CONFLICT = "CONFLICT"

    ALL = frozenset({VERIFIED, PARTIAL, UNVERIFIED, CONFLICT})


class OccupancyCellStatus:
    CLEAR = "CLEAR"
    OCCUPIED = "OCCUPIED"
    UNKNOWN = "UNKNOWN"
    CONFLICT = "CONFLICT"
    OUTSIDE = "OUTSIDE"
    EGO_SELF = "EGO_SELF"
    STALE = "STALE"

    ALL = frozenset(
        {CLEAR, OCCUPIED, UNKNOWN, CONFLICT, OUTSIDE, EGO_SELF, STALE}
    )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()


def _sha256_file(path: str | Path) -> Optional[str]:
    try:
        digest = hashlib.sha256()
        with open(path, "rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        return digest.hexdigest()
    except OSError:
        return None


def _finite(value: Any, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise EvidenceFusionError(f"{name} must be a finite number")
    return float(value)


def _point(value: Any, name: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise EvidenceFusionError(f"{name} must be an (x, y) pair")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _camera_pose(value: Mapping[str, Any]) -> Optional[CameraPose]:
    try:
        return CameraPose(
            float(value["x"]),
            float(value["y"]),
            float(value["z"]),
            float(value.get("yaw_deg", 0.0)),
            float(value.get("pitch_deg", 0.0)),
            float(value.get("roll_deg", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _camera_pose_from_world_transform(
    value: Mapping[str, Any],
) -> Optional[CameraPose]:
    try:
        location = value["location_m"]
        rotation = value["rotation_deg"]
        return CameraPose(
            float(location["x"]),
            float(location["y"]),
            float(location["z"]),
            float(rotation["yaw"]),
            float(rotation["pitch"]),
            float(rotation["roll"]),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _seg_distance_to_line(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    length = math.hypot(dx, dy)
    if length <= 1e-9:
        return math.hypot(px - ax, py - ay)
    return abs((px - ax) * dy - (py - ay) * dx) / length


def _project_parameter(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return 0.0
    return ((px - ax) * dx + (py - ay) * dy) / length_sq


@dataclass(frozen=True)
class FusionFrame:
    """One real camera frame used as boundary-visibility evidence."""

    frame_id: int
    sim_frame: int
    timestamp_s: float
    sha256: str
    source: str
    label: str
    associated: bool
    camera_pose: Optional[CameraPose]
    fov_deg: float
    width: int
    height: int
    target_in_frame: Optional[bool]
    in_frame_ratio: Optional[float]
    critical_occluded_ratio: Optional[float]
    occluder_unknown: Optional[bool]
    occlusion_verified: bool
    evidence_path: Optional[str]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "frame_id": self.frame_id,
            "sim_frame": self.sim_frame,
            "timestamp_s": round(self.timestamp_s, 6),
            "sha256": self.sha256,
            "source": self.source,
            "label": self.label,
            "associated": self.associated,
            "camera_pose": (
                None
                if self.camera_pose is None
                else {
                    "x": round(self.camera_pose.x, 6),
                    "y": round(self.camera_pose.y, 6),
                    "z": round(self.camera_pose.z, 6),
                    "yaw_deg": round(self.camera_pose.yaw_deg, 6),
                    "pitch_deg": round(self.camera_pose.pitch_deg, 6),
                    "roll_deg": round(self.camera_pose.roll_deg, 6),
                }
            ),
            "fov_deg": round(self.fov_deg, 6),
            "width": self.width,
            "height": self.height,
            "target_in_frame": self.target_in_frame,
            "in_frame_ratio": self.in_frame_ratio,
            "critical_occluded_ratio": self.critical_occluded_ratio,
            "occluder_unknown": self.occluder_unknown,
            "occlusion_verified": self.occlusion_verified,
            "evidence_path": self.evidence_path,
            "provenance": dict(self.provenance),
        }


@dataclass(frozen=True)
class BoundarySupport:
    edge_index: int
    start: tuple[float, float]
    end: tuple[float, float]
    kind: str
    source: str
    measured: bool
    perpendicular_m: float
    overlap_ratio: float
    support_level: str
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "edge_index": self.edge_index,
            "start_m": [round(self.start[0], 6), round(self.start[1], 6)],
            "end_m": [round(self.end[0], 6), round(self.end[1], 6)],
            "kind": self.kind,
            "source": self.source,
            "measured": self.measured,
            "perpendicular_m": round(self.perpendicular_m, 6),
            "overlap_ratio": round(self.overlap_ratio, 6),
            "support_level": self.support_level,
            "provenance": dict(self.provenance),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "BoundarySupport":
        return cls(
            edge_index=int(payload["edge_index"]),
            start=_point(payload["start_m"], "start_m"),
            end=_point(payload["end_m"], "end_m"),
            kind=str(payload.get("kind", "")),
            source=str(payload.get("source", "")),
            measured=bool(payload.get("measured", False)),
            perpendicular_m=float(payload.get("perpendicular_m", 0.0)),
            overlap_ratio=float(payload.get("overlap_ratio", 0.0)),
            support_level=str(payload.get("support_level", "NONE")),
            provenance=dict(payload.get("provenance") or {}),
        )


@dataclass(frozen=True)
class BoundaryEdgeFusion:
    edge_index: int
    start: tuple[float, float]
    end: tuple[float, float]
    status: str
    supports: tuple[BoundarySupport, ...]
    source_visible_frame_ids: tuple[int, ...]
    new_verified_frame_ids: tuple[int, ...]
    visible: bool
    occlusion_verified: bool
    reasons: tuple[str, ...]
    evidence_ids: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "edge_index": self.edge_index,
            "start_m": [round(self.start[0], 6), round(self.start[1], 6)],
            "end_m": [round(self.end[0], 6), round(self.end[1], 6)],
            "status": self.status,
            "supports": [item.to_metadata() for item in self.supports],
            "source_visible_frame_ids": list(self.source_visible_frame_ids),
            "new_verified_frame_ids": list(self.new_verified_frame_ids),
            "visible": self.visible,
            "occlusion_verified": self.occlusion_verified,
            "reasons": list(self.reasons),
            "evidence_ids": list(self.evidence_ids),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "BoundaryEdgeFusion":
        return cls(
            edge_index=int(payload["edge_index"]),
            start=_point(payload["start_m"], "start_m"),
            end=_point(payload["end_m"], "end_m"),
            status=str(payload["status"]),
            supports=tuple(
                BoundarySupport.from_metadata(item)
                for item in payload.get("supports", ())
                if isinstance(item, Mapping)
            ),
            source_visible_frame_ids=tuple(
                int(item)
                for item in payload.get("source_visible_frame_ids", ())
            ),
            new_verified_frame_ids=tuple(
                int(item)
                for item in payload.get("new_verified_frame_ids", ())
            ),
            visible=bool(payload.get("visible", False)),
            occlusion_verified=bool(
                payload.get("occlusion_verified", False)
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
            evidence_ids=tuple(
                str(item) for item in payload.get("evidence_ids", ())
            ),
        )


@dataclass(frozen=True)
class TargetBoundaryFusion:
    target_id: str
    polygon: tuple[tuple[float, float], ...]
    requested: bool
    status: str
    source_verified_boundary: bool
    source_geometry_status: str
    source_unresolved: tuple[str, ...]
    edges: tuple[BoundaryEdgeFusion, ...]
    verified_edge_indices: tuple[int, ...]
    partial_edge_indices: tuple[int, ...]
    unverified_edge_indices: tuple[int, ...]
    conflict_edge_indices: tuple[int, ...]
    evidence_ids: tuple[str, ...]
    reasons: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "target_id": self.target_id,
            "polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.polygon
            ],
            "requested": self.requested,
            "status": self.status,
            "source_verified_boundary": self.source_verified_boundary,
            "source_geometry_status": self.source_geometry_status,
            "source_unresolved": list(self.source_unresolved),
            "edges": [edge.to_metadata() for edge in self.edges],
            "verified_edge_indices": list(self.verified_edge_indices),
            "partial_edge_indices": list(self.partial_edge_indices),
            "unverified_edge_indices": list(self.unverified_edge_indices),
            "conflict_edge_indices": list(self.conflict_edge_indices),
            "evidence_ids": list(self.evidence_ids),
            "reasons": list(self.reasons),
            "provenance": dict(self.provenance),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "TargetBoundaryFusion":
        return cls(
            target_id=str(payload.get("target_id", "")),
            polygon=tuple(
                _point(item, "polygon")
                for item in payload.get("polygon", ())
            ),
            requested=bool(payload.get("requested", True)),
            status=str(payload.get("status", BoundaryStatus.UNVERIFIED)),
            source_verified_boundary=bool(
                payload.get("source_verified_boundary", False)
            ),
            source_geometry_status=str(
                payload.get("source_geometry_status", "")
            ),
            source_unresolved=tuple(
                str(item) for item in payload.get("source_unresolved", ())
            ),
            edges=tuple(
                BoundaryEdgeFusion.from_metadata(item)
                for item in payload.get("edges", ())
                if isinstance(item, Mapping)
            ),
            verified_edge_indices=tuple(
                int(item) for item in payload.get("verified_edge_indices", ())
            ),
            partial_edge_indices=tuple(
                int(item) for item in payload.get("partial_edge_indices", ())
            ),
            unverified_edge_indices=tuple(
                int(item) for item in payload.get("unverified_edge_indices", ())
            ),
            conflict_edge_indices=tuple(
                int(item) for item in payload.get("conflict_edge_indices", ())
            ),
            evidence_ids=tuple(
                str(item) for item in payload.get("evidence_ids", ())
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
            provenance=dict(payload.get("provenance") or {}),
        )


@dataclass(frozen=True)
class OccupancyCellObservation:
    label: str
    observation_id: str
    frame_id: int
    status: str
    capture_status: str
    cause: Optional[str]
    conflict: bool
    evidence_id: str

    def to_metadata(self) -> dict:
        return {
            "label": self.label,
            "observation_id": self.observation_id,
            "frame_id": self.frame_id,
            "status": self.status,
            "capture_status": self.capture_status,
            "cause": self.cause,
            "conflict": self.conflict,
            "evidence_id": self.evidence_id,
        }


@dataclass(frozen=True)
class OccupancyFrame:
    label: str
    observation_id: str
    request_id: str
    associated: bool
    scene_id: str
    scene_revision: str
    frame_before: int
    frame_after: int
    captured_at_utc: str
    source_run_id: str
    origin_xy: tuple[float, float]
    step_m: float
    nx: int
    ny: int
    cells: Mapping[tuple[int, int], OccupancyCellObservation]
    evidence_sha256: str
    evidence_path: Optional[str]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def status_counts(self) -> dict:
        counts: dict[str, int] = {}
        for item in self.cells.values():
            counts[item.status] = counts.get(item.status, 0) + 1
        return dict(sorted(counts.items()))

    def to_metadata(self, *, include_cells: bool = False) -> dict:
        payload = {
            "label": self.label,
            "observation_id": self.observation_id,
            "request_id": self.request_id,
            "associated": self.associated,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "captured_at_utc": self.captured_at_utc,
            "source_run_id": self.source_run_id,
            "origin_xy_m": [round(v, 6) for v in self.origin_xy],
            "step_m": round(self.step_m, 6),
            "nx": self.nx,
            "ny": self.ny,
            "cell_count": len(self.cells),
            "status_counts": self.status_counts(),
            "evidence_sha256": self.evidence_sha256,
            "evidence_path": self.evidence_path,
            "provenance": dict(self.provenance),
        }
        if include_cells:
            payload["cells"] = [
                item.to_metadata()
                for _, item in sorted(self.cells.items())
            ]
        return payload


@dataclass(frozen=True)
class OccupancyCellFusion:
    ix: int
    iy: int
    x: float
    y: float
    status: str
    confidence: float
    inside_request_region: bool
    supporting_labels: tuple[str, ...]
    contradicting_labels: tuple[str, ...]
    unknown_labels: tuple[str, ...]
    resolved_unknown: bool
    conflict: bool
    frame_ids: tuple[int, ...]
    evidence_ids: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "ix": self.ix,
            "iy": self.iy,
            "x": round(self.x, 6),
            "y": round(self.y, 6),
            "status": self.status,
            "confidence": round(self.confidence, 6),
            "inside_request_region": self.inside_request_region,
            "supporting_labels": list(self.supporting_labels),
            "contradicting_labels": list(self.contradicting_labels),
            "unknown_labels": list(self.unknown_labels),
            "resolved_unknown": self.resolved_unknown,
            "conflict": self.conflict,
            "frame_ids": list(self.frame_ids),
            "evidence_ids": list(self.evidence_ids),
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "OccupancyCellFusion":
        return cls(
            ix=int(payload["ix"]),
            iy=int(payload["iy"]),
            x=float(payload["x"]),
            y=float(payload["y"]),
            status=str(payload["status"]),
            confidence=float(payload.get("confidence", 0.0)),
            inside_request_region=bool(
                payload.get("inside_request_region", True)
            ),
            supporting_labels=tuple(
                str(item) for item in payload.get("supporting_labels", ())
            ),
            contradicting_labels=tuple(
                str(item) for item in payload.get("contradicting_labels", ())
            ),
            unknown_labels=tuple(
                str(item) for item in payload.get("unknown_labels", ())
            ),
            resolved_unknown=bool(payload.get("resolved_unknown", False)),
            conflict=bool(payload.get("conflict", False)),
            frame_ids=tuple(int(item) for item in payload.get("frame_ids", ())),
            evidence_ids=tuple(
                str(item) for item in payload.get("evidence_ids", ())
            ),
        )


@dataclass(frozen=True)
class OccupancyFusion:
    requested: bool
    status: str
    request_bbox_xy: Optional[tuple[float, float, float, float]]
    observations: tuple[Mapping[str, Any], ...]
    total_cells: int
    inside_request_cells: int
    status_counts: Mapping[str, int]
    inside_status_counts: Mapping[str, int]
    unknown_preserved: int
    resolved_unknown_cells: int
    conflict_cells: int
    new_observation_present: bool
    cells: tuple[OccupancyCellFusion, ...]
    reasons: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self, *, include_cells: bool = True) -> dict:
        payload = {
            "requested": self.requested,
            "status": self.status,
            "request_bbox_xy": (
                None
                if self.request_bbox_xy is None
                else [round(v, 6) for v in self.request_bbox_xy]
            ),
            "observations": [dict(item) for item in self.observations],
            "total_cells": self.total_cells,
            "inside_request_cells": self.inside_request_cells,
            "status_counts": dict(sorted(self.status_counts.items())),
            "inside_status_counts": dict(
                sorted(self.inside_status_counts.items())
            ),
            "unknown_preserved": self.unknown_preserved,
            "resolved_unknown_cells": self.resolved_unknown_cells,
            "conflict_cells": self.conflict_cells,
            "new_observation_present": self.new_observation_present,
            "reasons": list(self.reasons),
            "provenance": dict(self.provenance),
        }
        if include_cells:
            payload["cells"] = [cell.to_metadata() for cell in self.cells]
        return payload

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "OccupancyFusion":
        bbox = payload.get("request_bbox_xy")
        return cls(
            requested=bool(payload.get("requested", True)),
            status=str(payload.get("status", FusionStatus.INSUFFICIENT_EVIDENCE)),
            request_bbox_xy=(
                None
                if bbox is None
                else tuple(float(value) for value in bbox)
            ),
            observations=tuple(
                dict(item)
                for item in payload.get("observations", ())
                if isinstance(item, Mapping)
            ),
            total_cells=int(payload.get("total_cells", 0)),
            inside_request_cells=int(payload.get("inside_request_cells", 0)),
            status_counts={
                str(key): int(value)
                for key, value in (payload.get("status_counts") or {}).items()
            },
            inside_status_counts={
                str(key): int(value)
                for key, value in (
                    payload.get("inside_status_counts") or {}
                ).items()
            },
            unknown_preserved=int(payload.get("unknown_preserved", 0)),
            resolved_unknown_cells=int(
                payload.get("resolved_unknown_cells", 0)
            ),
            conflict_cells=int(payload.get("conflict_cells", 0)),
            new_observation_present=bool(
                payload.get("new_observation_present", False)
            ),
            cells=tuple(
                OccupancyCellFusion.from_metadata(item)
                for item in payload.get("cells", ())
                if isinstance(item, Mapping)
            ),
            reasons=tuple(str(item) for item in payload.get("reasons", ())),
            provenance=dict(payload.get("provenance") or {}),
        )


@dataclass(frozen=True)
class FusionConflict:
    conflict_id: str
    kind: str
    status: str
    region: Mapping[str, Any]
    sources: tuple[str, ...]
    details: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "conflict_id": self.conflict_id,
            "kind": self.kind,
            "status": self.status,
            "region": dict(self.region),
            "sources": list(self.sources),
            "details": dict(self.details),
        }


@dataclass(frozen=True)
class FusionResult:
    schema: str
    fusion_id: str
    status: str
    target_id: str
    candidate_id: str
    scene_id: str
    scene_revisions: tuple[str, ...]
    input_observation_ids: tuple[str, ...]
    input_request_ids: tuple[str, ...]
    input_gap_ids: tuple[str, ...]
    source_report_fingerprint: str
    boundary: Optional[TargetBoundaryFusion]
    occupancy: Optional[OccupancyFusion]
    conflicts: tuple[FusionConflict, ...]
    unresolved: tuple[str, ...]
    input_errors: tuple[str, ...]
    summary: Mapping[str, Any]
    provenance: Mapping[str, Any] = field(default_factory=dict)
    created_at_utc: str = field(default_factory=_utc_now)

    def __post_init__(self) -> None:
        if self.status not in FusionStatus.ALL:
            raise ValueError(f"unknown fusion status {self.status!r}")

    def to_metadata(self, *, include_cells: bool = True) -> dict:
        return {
            "schema": self.schema,
            "fusion_id": self.fusion_id,
            "status": self.status,
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "scene_id": self.scene_id,
            "scene_revisions": list(self.scene_revisions),
            "input_observation_ids": list(self.input_observation_ids),
            "input_request_ids": list(self.input_request_ids),
            "input_gap_ids": list(self.input_gap_ids),
            "source_report_fingerprint": self.source_report_fingerprint,
            "boundary": (
                None if self.boundary is None else self.boundary.to_metadata()
            ),
            "occupancy": (
                None
                if self.occupancy is None
                else self.occupancy.to_metadata(include_cells=include_cells)
            ),
            "conflicts": [item.to_metadata() for item in self.conflicts],
            "unresolved": list(self.unresolved),
            "input_errors": list(self.input_errors),
            "summary": dict(self.summary),
            "provenance": dict(self.provenance),
            "created_at_utc": self.created_at_utc,
            "semantic_note": (
                "evidence fusion only; no Graph READY decision, no request "
                "completion, no Agent-Kernel authorization, no motion"
            ),
        }

    def save(self, path: str | Path, *, include_cells: bool = True) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(
                self.to_metadata(include_cells=include_cells),
                indent=1,
                ensure_ascii=False,
            )
            + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "FusionResult":
        # FusionResult is persisted for audit and re-read; the nested boundary/
        # occupancy records are validated by the reader that needs them.
        required = (
            "fusion_id",
            "status",
            "target_id",
            "candidate_id",
            "scene_id",
            "summary",
        )
        for key in required:
            if key not in payload:
                raise EvidenceFusionError(f"persisted fusion is missing {key!r}")
        return cls(
            schema=str(payload.get("schema", FUSION_SCHEMA)),
            fusion_id=str(payload["fusion_id"]),
            status=str(payload["status"]),
            target_id=str(payload["target_id"]),
            candidate_id=str(payload["candidate_id"]),
            scene_id=str(payload["scene_id"]),
            scene_revisions=tuple(
                str(item) for item in payload.get("scene_revisions", ())
            ),
            input_observation_ids=tuple(
                str(item)
                for item in payload.get("input_observation_ids", ())
            ),
            input_request_ids=tuple(
                str(item) for item in payload.get("input_request_ids", ())
            ),
            input_gap_ids=tuple(
                str(item) for item in payload.get("input_gap_ids", ())
            ),
            source_report_fingerprint=str(
                payload.get("source_report_fingerprint", "")
            ),
            boundary=(
                None
                if not isinstance(payload.get("boundary"), Mapping)
                else TargetBoundaryFusion.from_metadata(payload["boundary"])
            ),
            occupancy=(
                None
                if not isinstance(payload.get("occupancy"), Mapping)
                else OccupancyFusion.from_metadata(payload["occupancy"])
            ),
            conflicts=tuple(
                FusionConflict(
                    conflict_id=str(item.get("conflict_id", "")),
                    kind=str(item.get("kind", "")),
                    status=str(item.get("status", "UNRESOLVED")),
                    region=dict(item.get("region") or {}),
                    sources=tuple(
                        str(source) for source in item.get("sources", ())
                    ),
                    details=dict(item.get("details") or {}),
                )
                for item in payload.get("conflicts", ())
                if isinstance(item, Mapping)
            ),
            unresolved=tuple(
                str(item) for item in payload.get("unresolved", ())
            ),
            input_errors=tuple(
                str(item) for item in payload.get("input_errors", ())
            ),
            summary=dict(payload.get("summary") or {}),
            provenance=dict(payload.get("provenance") or {}),
            created_at_utc=str(payload.get("created_at_utc", "")),
        )


# --------------------------------------------------------------------------- #
# Loading real evidence records
# --------------------------------------------------------------------------- #


def load_boundary_geometry(path: str | Path) -> dict:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    bay = payload.get("bay") if isinstance(payload.get("bay"), Mapping) else payload
    if not isinstance(bay, Mapping):
        raise EvidenceFusionError("boundary geometry has no bay record")
    return {
        "bay": dict(bay),
        "path": str(path),
        "sha256": _sha256_file(path),
    }


def boundary_frames_from_source_bundle(
    path: str | Path,
    *,
    label: str = "02A_SOURCE",
    repo_root: Optional[Path] = None,
) -> tuple[FusionFrame, ...]:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    frames = []
    for image in payload.get("images", ()):
        if not isinstance(image, Mapping):
            continue
        camera_transform = image.get("camera_transform") or {}
        world = camera_transform.get("world") or {}
        pose = _camera_pose_from_world_transform(world)
        fov = camera_transform.get("fov_deg")
        if fov is None:
            continue
        evidence_path = str(image.get("path") or "")
        file_sha = image.get("file_sha256")
        if repo_root is not None and evidence_path and not Path(evidence_path).is_absolute():
            candidate = Path(repo_root) / evidence_path
            if candidate.is_file():
                evidence_path = str(candidate)
        actual_sha = _sha256_file(evidence_path) if evidence_path else None
        frames.append(
            FusionFrame(
                frame_id=int(image.get("frame_id", 0)),
                sim_frame=int(image.get("sim_frame", 0)),
                timestamp_s=float(image.get("timestamp_s", 0.0)),
                sha256=str(image.get("sha256") or ""),
                source="source_bundle",
                label=label,
                associated=True,
                camera_pose=pose,
                fov_deg=float(fov),
                width=int(image.get("width", 0)),
                height=int(image.get("height", 0)),
                target_in_frame=None,
                in_frame_ratio=None,
                critical_occluded_ratio=None,
                occluder_unknown=None,
                occlusion_verified=False,
                evidence_path=evidence_path or None,
                provenance={
                    "image_id": image.get("image_id"),
                    "role": image.get("role"),
                    "file_sha256_declared": file_sha,
                    "file_sha256_actual": actual_sha,
                    "file_sha256_matches": (
                        None
                        if file_sha is None or actual_sha is None
                        else str(file_sha) == actual_sha
                    ),
                },
            )
        )
    return tuple(frames)


def boundary_frames_from_observation(
    observation: ObservationResult,
    *,
    repo_root: Optional[Path] = None,
    label: str = "02B_NEW",
) -> tuple[FusionFrame, ...]:
    plan = dict(observation.observation_plan or {})
    selected = [
        dict(item) for item in plan.get("selected_views", ()) if isinstance(item, Mapping)
    ]
    frames_by_view = {
        str(item.get("view")): dict(item)
        for item in observation.captured_frames
        if isinstance(item, Mapping)
    }
    sensors = [
        dict(item)
        for item in observation.sensor_provenance
        if isinstance(item, Mapping) and item.get("modality") == "rgb"
    ]
    frames = []
    for index, view in enumerate(selected):
        name = str(view.get("name") or "view")
        captured = frames_by_view.get(name)
        if captured is None and index < len(observation.captured_frames):
            captured = dict(observation.captured_frames[index])
        sensor = next(
            (
                item
                for item in sensors
                if name in str(item.get("role_name", ""))
            ),
            sensors[index] if index < len(sensors) else None,
        )
        pose = _camera_pose(view.get("world_camera_pose") or {})
        if pose is None and sensor is not None:
            pose = _camera_pose_from_world_transform(
                sensor.get("world_transform") or {}
            )
        if captured is None or pose is None:
            continue
        evidence_path = str(captured.get("path") or "")
        if repo_root is not None and evidence_path and not Path(evidence_path).is_absolute():
            candidate = Path(repo_root) / evidence_path
            if candidate.is_file():
                evidence_path = str(candidate)
        declared = captured.get("file_sha256") or captured.get("sha256")
        actual = _sha256_file(evidence_path) if evidence_path else None
        critical = view.get("critical_occluded_ratio")
        occluder_unknown = view.get("occluder_unknown")
        target_in_frame = view.get("target_in_frame")
        occlusion_verified = bool(
            observation.association_status == AssociationStatus.ASSOCIATED
            and target_in_frame is True
            and occluder_unknown is False
            and type(critical) in (int, float)
            and float(critical) < CRITICAL_OCCLUSION_LIMIT
            and bool(view.get("eligible", False))
        )
        frames.append(
            FusionFrame(
                frame_id=int(captured.get("frame_id", 0)),
                sim_frame=int(captured.get("sim_frame", 0)),
                timestamp_s=float(captured.get("timestamp_s", 0.0)),
                sha256=str(captured.get("sha256") or ""),
                source="observation",
                label=label,
                associated=(
                    observation.association_status
                    == AssociationStatus.ASSOCIATED
                ),
                camera_pose=pose,
                fov_deg=float(
                    (sensor or {}).get("fov_deg")
                    or view.get("fov")
                    or 0.0
                ),
                width=int((sensor or {}).get("width") or 0),
                height=int((sensor or {}).get("height") or 0),
                target_in_frame=(
                    None if target_in_frame is None else bool(target_in_frame)
                ),
                in_frame_ratio=(
                    None
                    if view.get("in_frame_ratio") is None
                    else float(view["in_frame_ratio"])
                ),
                critical_occluded_ratio=(
                    None if critical is None else float(critical)
                ),
                occluder_unknown=(
                    None
                    if occluder_unknown is None
                    else bool(occluder_unknown)
                ),
                occlusion_verified=occlusion_verified,
                evidence_path=evidence_path or None,
                provenance={
                    "observation_id": observation.observation_id,
                    "request_id": observation.request_id,
                    "view": name,
                    "camera_pose": view.get("world_camera_pose"),
                    "file_sha256_declared": declared,
                    "file_sha256_actual": actual,
                    "file_sha256_matches": (
                        None
                        if declared is None or actual is None
                        else str(declared) == actual
                    ),
                },
            )
        )
    return tuple(frames)


def _semantic_from_record(record: Mapping[str, Any]) -> tuple[str, bool]:
    capture_status = str(record.get("capture_status") or "")
    status = str(record.get("status") or "")
    if bool(record.get("conflict")):
        return OccupancyCellStatus.CONFLICT, True
    if capture_status in _EGO_CAPTURE_STATUSES or status == "EGO_SELF":
        return OccupancyCellStatus.EGO_SELF, True
    if status == "KNOWN_OBSTACLE":
        return OccupancyCellStatus.OCCUPIED, False
    if status == "UNKNOWN":
        return OccupancyCellStatus.UNKNOWN, False
    if status == "OUTSIDE":
        return OccupancyCellStatus.OUTSIDE, False
    if status == "KNOWN_CLEAR_AT_TESTED_QUERY":
        return OccupancyCellStatus.CLEAR, False
    return OccupancyCellStatus.UNKNOWN, False


def _merge_records(
    records: Sequence[Mapping[str, Any]],
    *,
    frame_id: int,
    label: str,
    observation_id: str,
    fallback: Optional[str] = None,
) -> OccupancyCellObservation:
    statuses: list[str] = []
    causes: list[str] = []
    conflicts = False
    ego_self = False
    capture_statuses: list[str] = []
    for record in records:
        semantic, ego = _semantic_from_record(record)
        if semantic == OccupancyCellStatus.CONFLICT:
            conflicts = True
            continue
        if semantic == OccupancyCellStatus.EGO_SELF:
            ego_self = True
            continue
        statuses.append(semantic)
        capture_statuses.append(str(record.get("capture_status") or ""))
        if record.get("cause"):
            causes.append(str(record["cause"]))
    if conflicts:
        status = OccupancyCellStatus.CONFLICT
    elif any(item == OccupancyCellStatus.OCCUPIED for item in statuses):
        status = OccupancyCellStatus.OCCUPIED
    elif any(item == OccupancyCellStatus.UNKNOWN for item in statuses):
        status = OccupancyCellStatus.UNKNOWN
    elif any(item == OccupancyCellStatus.CLEAR for item in statuses):
        status = OccupancyCellStatus.CLEAR
    elif ego_self:
        status = OccupancyCellStatus.EGO_SELF
    elif fallback == "KNOWN_OBSTACLE":
        status = OccupancyCellStatus.OCCUPIED
    elif fallback == "UNKNOWN":
        status = OccupancyCellStatus.UNKNOWN
    elif fallback == "OUTSIDE":
        status = OccupancyCellStatus.OUTSIDE
    elif fallback == "KNOWN_CLEAR_AT_TESTED_QUERY":
        status = OccupancyCellStatus.CLEAR
    else:
        status = OccupancyCellStatus.UNKNOWN
    return OccupancyCellObservation(
        label=label,
        observation_id=observation_id,
        frame_id=frame_id,
        status=status,
        capture_status=",".join(dict.fromkeys(capture_statuses)),
        cause=";".join(dict.fromkeys(causes)) or None,
        conflict=conflicts,
        evidence_id=f"{observation_id}:frame{frame_id}",
    )


def occupancy_frame_from_capture(
    occupancy_path: str | Path,
    capture_path: str | Path,
    *,
    label: str,
    observation_id: str,
    request_id: str,
    associated: bool,
    scene_id: str,
    scene_revision: str,
    repo_root: Optional[Path] = None,
) -> OccupancyFrame:
    occupancy_file = Path(occupancy_path)
    capture_file = Path(capture_path)
    occupancy = json.loads(occupancy_file.read_text(encoding="utf-8"))
    capture = json.loads(capture_file.read_text(encoding="utf-8"))
    origin = occupancy.get("origin_xy_m")
    if not isinstance(origin, (list, tuple)) or len(origin) != 2:
        raise EvidenceFusionError("occupancy origin_xy_m is missing")
    step = _finite(occupancy.get("step_m"), "step_m")
    nx = int(occupancy.get("nx"))
    ny = int(occupancy.get("ny"))
    fallback: dict[tuple[int, int], str] = {}
    for status, key in (
        ("KNOWN_OBSTACLE", "occupied_cells"),
        ("KNOWN_CLEAR_AT_TESTED_QUERY", "clear_cells"),
        ("UNKNOWN", "unknown_cells"),
    ):
        for item in occupancy.get(key, ()) or ():
            if isinstance(item, Mapping):
                fallback[(int(item["ix"]), int(item["iy"]))] = status
    grouped: dict[tuple[int, int], list[Mapping[str, Any]]] = {}
    for record in capture.get("cell_evidence", ()) or ():
        if not isinstance(record, Mapping):
            continue
        grouped.setdefault((int(record["ix"]), int(record["iy"])), []).append(record)
    frame_id = int(
        capture.get("frame_after") or occupancy.get("frame_after") or 0
    )
    cells: dict[tuple[int, int], OccupancyCellObservation] = {}
    for key, records in grouped.items():
        cells[key] = _merge_records(
            records,
            frame_id=frame_id,
            label=label,
            observation_id=observation_id,
            fallback=fallback.get(key),
        )
    for key, status in fallback.items():
        if key not in cells:
            cells[key] = OccupancyCellObservation(
                label=label,
                observation_id=observation_id,
                frame_id=frame_id,
                status=_semantic_from_record({"status": status})[0],
                capture_status="GRID_FALLBACK",
                cause=None,
                conflict=False,
                evidence_id=f"{observation_id}:frame{frame_id}",
            )
    return OccupancyFrame(
        label=label,
        observation_id=observation_id,
        request_id=request_id,
        associated=associated,
        scene_id=scene_id,
        scene_revision=scene_revision,
        frame_before=int(
            capture.get("frame_before") or occupancy.get("frame_before") or 0
        ),
        frame_after=frame_id,
        captured_at_utc=str(
            capture.get("captured_at_utc")
            or occupancy.get("captured_at_utc")
            or ""
        ),
        source_run_id=str(
            occupancy.get("source_run_id") or capture.get("run_id") or ""
        ),
        origin_xy=(float(origin[0]), float(origin[1])),
        step_m=step,
        nx=nx,
        ny=ny,
        cells=cells,
        evidence_sha256=str(_sha256_file(occupancy_file) or ""),
        evidence_path=str(occupancy_file),
        provenance={
            "occupancy_path": str(occupancy_file),
            "capture_path": str(capture_file),
            "capture_sha256": _sha256_file(capture_file),
            "status_counts": occupancy.get("status_counts"),
            "status_digest_sha256": occupancy.get("status_digest_sha256"),
            "coordinate_frame": occupancy.get("coordinate_frame"),
            "cell_evidence_count": len(capture.get("cell_evidence", ()) or ()),
        },
    )


# --------------------------------------------------------------------------- #
# Boundary fusion
# --------------------------------------------------------------------------- #


def _edge_geometry(
    polygon: Sequence[tuple[float, float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    return tuple(
        (polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    )


def _segment_support_for_edge(
    edge_index: int,
    a: tuple[float, float],
    b: tuple[float, float],
    segment: Mapping[str, Any],
    *,
    segment_index: int,
) -> Optional[BoundarySupport]:
    try:
        sa = _point(segment["start_m"], "start_m")
        sb = _point(segment["end_m"], "end_m")
    except (KeyError, EvidenceFusionError):
        return None
    d1 = _seg_distance_to_line(sa[0], sa[1], a[0], a[1], b[0], b[1])
    d2 = _seg_distance_to_line(sb[0], sb[1], a[0], a[1], b[0], b[1])
    distance = max(d1, d2)
    t1 = _project_parameter(sa[0], sa[1], a[0], a[1], b[0], b[1])
    t2 = _project_parameter(sb[0], sb[1], a[0], a[1], b[0], b[1])
    overlap = max(0.0, min(1.0, max(t1, t2)) - max(0.0, min(t1, t2)))
    if (
        distance <= BOUNDARY_SUPPORT_FULL_DISTANCE_M
        and overlap >= BOUNDARY_SUPPORT_FULL_OVERLAP
    ):
        level = "FULL"
    elif (
        distance <= BOUNDARY_SUPPORT_PARTIAL_DISTANCE_M
        and overlap >= BOUNDARY_SUPPORT_PARTIAL_OVERLAP
    ):
        level = "PARTIAL"
    else:
        return None
    kind = str(segment.get("kind") or "")
    source = str(segment.get("source") or "")
    measured = (
        kind.strip().lower() in _MEASURED_BOUNDARY_KINDS
        or "PAINTED_LINE" in source
        or source.startswith("live:")
    )
    return BoundarySupport(
        edge_index=edge_index,
        start=sa,
        end=sb,
        kind=kind,
        source=source,
        measured=measured,
        perpendicular_m=distance,
        overlap_ratio=overlap,
        support_level=level,
        provenance={
            "segment_index": segment_index,
            "segment_edge_id": segment.get("edge_id"),
        },
    )


def _frame_edge_visible(
    edge: tuple[tuple[float, float], tuple[float, float]],
    frame: FusionFrame,
    floor_z_m: Optional[float],
) -> bool:
    if (
        frame.camera_pose is None
        or floor_z_m is None
        or frame.width < 1
        or frame.height < 1
        or frame.fov_deg <= 0.0
    ):
        return False
    for point in edge:
        projected = project_point(
            frame.camera_pose,
            (point[0], point[1], float(floor_z_m)),
            fov_deg=frame.fov_deg,
            width=frame.width,
            height=frame.height,
        )
        if projected is None:
            return False
        u, v, _ = projected
        if not (
            IMAGE_EDGE_MARGIN_PX <= u < frame.width - IMAGE_EDGE_MARGIN_PX
            and IMAGE_EDGE_MARGIN_PX <= v < frame.height - IMAGE_EDGE_MARGIN_PX
        ):
            return False
    return True


def fuse_target_boundary(
    *,
    target_id: str,
    polygon: Sequence[Sequence[float]],
    boundary_geometry: Optional[Mapping[str, Any]],
    frames: Sequence[FusionFrame],
    floor_z_m: Optional[float],
    requested: bool,
    source_geometry_status: str = "",
) -> tuple[TargetBoundaryFusion, list[FusionConflict]]:
    points = tuple(_point(item, "polygon") for item in polygon)
    if len(points) < 3:
        raise EvidenceFusionError("target polygon needs at least three points")
    edges_geom = _edge_geometry(points)
    bay = (
        dict(boundary_geometry.get("bay") or {})
        if boundary_geometry is not None
        else {}
    )
    segments = tuple(
        item for item in bay.get("boundary_segments", ()) or () if isinstance(item, Mapping)
    )
    source_verified = bool(bay.get("verified_boundary", False))
    unresolved = tuple(str(item) for item in bay.get("unresolved", ()) or ())
    edges: list[BoundaryEdgeFusion] = []
    conflicts: list[FusionConflict] = []
    for index, (a, b) in enumerate(edges_geom):
        supports = tuple(
            support
            for support in (
                _segment_support_for_edge(index, a, b, segment, segment_index=seg_idx)
                for seg_idx, segment in enumerate(segments)
            )
            if support is not None
        )
        full_supports = tuple(
            item for item in supports if item.support_level == "FULL"
        )
        edge_conflict = len(full_supports) > 1 and len(
            {(item.kind, item.source) for item in full_supports}
        ) > 1
        source_visible_frames = tuple(
            frame.frame_id
            for frame in frames
            if frame.label.startswith("02A") and _frame_edge_visible((a, b), frame, floor_z_m)
        )
        new_verified_frames = tuple(
            frame.frame_id
            for frame in frames
            if frame.source == "observation"
            and frame.associated
            and frame.occlusion_verified
            and _frame_edge_visible((a, b), frame, floor_z_m)
        )
        measured_supports = tuple(item for item in supports if item.measured)
        reasons: list[str] = []
        if edge_conflict:
            status = BoundaryEdgeStatus.CONFLICT
            reasons.append("CONFLICTING_MEASURED_SUPPORTS")
            conflicts.append(
                FusionConflict(
                    conflict_id="fc-edge-" + _digest(
                        {"edge": index, "supports": [item.to_metadata() for item in full_supports]}
                    )[:16],
                    kind="BOUNDARY_SUPPORT_CONFLICT",
                    status="UNRESOLVED",
                    region={"edge_index": index, "start_m": list(a), "end_m": list(b)},
                    sources=tuple(item.source for item in full_supports),
                    details={"supports": [item.to_metadata() for item in full_supports]},
                )
            )
        elif not measured_supports:
            status = BoundaryEdgeStatus.UNVERIFIED
            reasons.append("NO_MEASURED_BOUNDARY_SUPPORT")
        elif any(item.support_level == "PARTIAL" for item in measured_supports) and not full_supports:
            status = BoundaryEdgeStatus.PARTIAL
            reasons.append("PARTIAL_MEASURED_BOUNDARY_SUPPORT")
        elif not full_supports:
            status = BoundaryEdgeStatus.PARTIAL
            reasons.append("PARTIAL_MEASURED_BOUNDARY_SUPPORT")
        elif new_verified_frames:
            status = BoundaryEdgeStatus.VERIFIED
            reasons.append("MEASURED_SUPPORT_AND_NEW_OBSERVATION_VISIBLE")
        else:
            status = BoundaryEdgeStatus.PARTIAL
            reasons.append("NO_ASSOCIATED_NEW_OBSERVATION_VISIBLE")
        if source_visible_frames:
            reasons.append("SOURCE_FRAME_VISIBLE")
        if not new_verified_frames and measured_supports:
            reasons.append("OCCLUSION_OR_NEW_VIEW_NOT_VERIFIED")
        edges.append(
            BoundaryEdgeFusion(
                edge_index=index,
                start=a,
                end=b,
                status=status,
                supports=supports,
                source_visible_frame_ids=source_visible_frames,
                new_verified_frame_ids=new_verified_frames,
                visible=bool(source_visible_frames or new_verified_frames),
                occlusion_verified=bool(new_verified_frames),
                reasons=tuple(dict.fromkeys(reasons)),
                evidence_ids=tuple(
                    dict.fromkeys(
                        (
                            *(
                                str(item.provenance.get("segment_edge_id"))
                                for item in supports
                                if item.provenance.get("segment_edge_id")
                            ),
                            *(
                                str(frame.sha256)
                                for frame in frames
                                if frame.frame_id in new_verified_frames
                                or frame.frame_id in source_visible_frames
                            ),
                        )
                    )
                ),
            )
        )
    verified = tuple(
        edge.edge_index for edge in edges if edge.status == BoundaryEdgeStatus.VERIFIED
    )
    partial = tuple(
        edge.edge_index for edge in edges if edge.status == BoundaryEdgeStatus.PARTIAL
    )
    unverified = tuple(
        edge.edge_index for edge in edges if edge.status == BoundaryEdgeStatus.UNVERIFIED
    )
    conflict_edges = tuple(
        edge.edge_index for edge in edges if edge.status == BoundaryEdgeStatus.CONFLICT
    )
    overall_reasons: list[str] = []
    if not requested:
        status = BoundaryStatus.NOT_REQUESTED
    elif conflict_edges:
        status = BoundaryStatus.CONFLICT
        overall_reasons.append("BOUNDARY_EDGE_CONFLICT")
    elif verified and len(verified) == len(edges):
        if source_verified:
            status = BoundaryStatus.VERIFIED
            overall_reasons.append("ALL_EDGES_MEASURED_AND_OBSERVED")
        else:
            status = BoundaryStatus.PARTIAL
            overall_reasons.append("SOURCE_BOUNDARY_FLAG_FALSE")
    elif verified or partial:
        status = BoundaryStatus.PARTIAL
        overall_reasons.append("NOT_ALL_EDGES_VERIFIED")
    else:
        status = BoundaryStatus.UNVERIFIED
        overall_reasons.append("NO_MEASURED_BOUNDARY_SUPPORT")
    if unresolved:
        overall_reasons.append("SOURCE_GEOMETRY_UNRESOLVED")
    evidence_ids: list[str] = []
    for edge in edges:
        evidence_ids.extend(edge.evidence_ids)
    return (
        TargetBoundaryFusion(
            target_id=target_id,
            polygon=points,
            requested=requested,
            status=status,
            source_verified_boundary=source_verified,
            source_geometry_status=source_geometry_status,
            source_unresolved=unresolved,
            edges=tuple(edges),
            verified_edge_indices=verified,
            partial_edge_indices=partial,
            unverified_edge_indices=unverified,
            conflict_edge_indices=conflict_edges,
            evidence_ids=tuple(dict.fromkeys(evidence_ids)),
            reasons=tuple(dict.fromkeys(overall_reasons)),
            provenance={
                "boundary_geometry_path": (
                    None if boundary_geometry is None else boundary_geometry.get("path")
                ),
                "boundary_geometry_sha256": (
                    None if boundary_geometry is None else boundary_geometry.get("sha256")
                ),
                "segment_count": len(segments),
                "frame_count": len(frames),
                "new_associated_frame_count": sum(
                    1
                    for frame in frames
                    if frame.source == "observation" and frame.associated
                ),
            },
        ),
        conflicts,
    )


# --------------------------------------------------------------------------- #
# Occupancy fusion
# --------------------------------------------------------------------------- #


def _cell_xy(
    ix: int, iy: int, observations: Sequence[OccupancyFrame]
) -> tuple[float, float]:
    for observation in observations:
        return (
            round(observation.origin_xy[0] + ix * observation.step_m, 6),
            round(observation.origin_xy[1] + iy * observation.step_m, 6),
        )
    return (0.0, 0.0)


def _inside_bbox(
    x: float, y: float, bbox: Optional[tuple[float, float, float, float]]
) -> bool:
    if bbox is None:
        return True
    return bbox[0] <= x <= bbox[1] and bbox[2] <= y <= bbox[3]


def fuse_occupancy(
    *,
    frames: Sequence[OccupancyFrame],
    requested: bool,
    request_bbox: Optional[tuple[float, float, float, float]] = None,
) -> tuple[OccupancyFusion, list[FusionConflict]]:
    if not frames:
        return (
            OccupancyFusion(
                requested=requested,
                status=(
                    FusionStatus.INSUFFICIENT_EVIDENCE
                    if requested
                    else FusionStatus.COMPLETE
                ),
                request_bbox_xy=request_bbox,
                observations=(),
                total_cells=0,
                inside_request_cells=0,
                status_counts={},
                inside_status_counts={},
                unknown_preserved=0,
                resolved_unknown_cells=0,
                conflict_cells=0,
                new_observation_present=False,
                cells=(),
                reasons=(
                    ("NO_OCCUPANCY_EVIDENCE",)
                    if requested
                    else ()
                ),
                provenance={},
            ),
            [],
        )
    keys = sorted({key for frame in frames for key in frame.cells})
    cells: list[OccupancyCellFusion] = []
    conflicts: list[FusionConflict] = []
    total_counts: dict[str, int] = {}
    inside_counts: dict[str, int] = {}
    unknown_preserved = 0
    resolved_unknown = 0
    conflict_cells = 0
    new_present = any(
        frame.label.startswith("02B") and frame.associated for frame in frames
    )
    new_frames = [
        frame for frame in frames if frame.label.startswith("02B") and frame.associated
    ]
    source_frames = [frame for frame in frames if not frame.label.startswith("02B")]
    for key in keys:
        ix, iy = key
        x, y = _cell_xy(ix, iy, frames)
        observations = [
            frame.cells[key]
            for frame in frames
            if key in frame.cells
        ]
        statuses = {item.label: item.status for item in observations}
        clear_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.CLEAR]
        occupied_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.OCCUPIED]
        unknown_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.UNKNOWN]
        outside_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.OUTSIDE]
        ego_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.EGO_SELF]
        conflict_labels = [label for label, status in statuses.items() if status == OccupancyCellStatus.CONFLICT]
        new_statuses = [
            statuses[frame.label]
            for frame in new_frames
            if frame.label in statuses
        ]
        source_statuses = [
            statuses[frame.label]
            for frame in source_frames
            if frame.label in statuses
        ]
        conflict = bool(clear_labels and occupied_labels) or bool(conflict_labels)
        if conflict:
            semantic = OccupancyCellStatus.CONFLICT
            confidence = 0.0
            conflict_cells += 1
            conflicts.append(
                FusionConflict(
                    conflict_id="fc-cell-" + _digest({"ix": ix, "iy": iy, "statuses": statuses})[:16],
                    kind="OCCUPANCY_CELL_STATUS_CONFLICT",
                    status="UNRESOLVED",
                    region={"ix": ix, "iy": iy, "x": x, "y": y},
                    sources=tuple(sorted(statuses)),
                    details={"statuses": statuses},
                )
            )
        elif any(status == OccupancyCellStatus.OCCUPIED for status in statuses.values()):
            semantic = OccupancyCellStatus.OCCUPIED
            confidence = 1.0 if any(
                status == OccupancyCellStatus.OCCUPIED for status in new_statuses
            ) else 0.8
        elif all(status == OccupancyCellStatus.EGO_SELF for status in statuses.values()):
            semantic = OccupancyCellStatus.EGO_SELF
            confidence = 1.0
        elif all(status == OccupancyCellStatus.OUTSIDE for status in statuses.values()):
            semantic = OccupancyCellStatus.OUTSIDE
            confidence = 0.0
        elif new_statuses:
            if any(status == OccupancyCellStatus.UNKNOWN for status in new_statuses):
                semantic = OccupancyCellStatus.UNKNOWN
                confidence = 0.3
            elif any(status == OccupancyCellStatus.CLEAR for status in new_statuses):
                semantic = OccupancyCellStatus.CLEAR
                if any(
                    status == OccupancyCellStatus.UNKNOWN
                    for status in source_statuses
                ):
                    confidence = 0.6
                    resolved_unknown += 1
                else:
                    confidence = 1.0
            elif all(
                status == OccupancyCellStatus.OUTSIDE for status in new_statuses
            ):
                semantic = OccupancyCellStatus.OUTSIDE
                confidence = 0.0
            else:
                semantic = OccupancyCellStatus.UNKNOWN
                confidence = 0.2
        elif source_statuses:
            if all(
                status == OccupancyCellStatus.CLEAR for status in source_statuses
            ):
                semantic = OccupancyCellStatus.CLEAR
                confidence = 0.5
            else:
                semantic = OccupancyCellStatus.UNKNOWN
                confidence = 0.2
        else:
            semantic = OccupancyCellStatus.UNKNOWN
            confidence = 0.0
        if semantic == OccupancyCellStatus.UNKNOWN:
            unknown_preserved += 1
        inside = _inside_bbox(x, y, request_bbox)
        total_counts[semantic] = total_counts.get(semantic, 0) + 1
        if inside:
            inside_counts[semantic] = inside_counts.get(semantic, 0) + 1
        cells.append(
            OccupancyCellFusion(
                ix=ix,
                iy=iy,
                x=x,
                y=y,
                status=semantic,
                confidence=confidence,
                inside_request_region=inside,
                supporting_labels=tuple(
                    sorted(
                        label
                        for label, status in statuses.items()
                        if status in (OccupancyCellStatus.CLEAR, OccupancyCellStatus.OCCUPIED)
                    )
                ),
                contradicting_labels=tuple(sorted(occupied_labels if semantic == OccupancyCellStatus.CLEAR else clear_labels)),
                unknown_labels=tuple(sorted(unknown_labels + outside_labels + conflict_labels)),
                resolved_unknown=bool(
                    semantic in (OccupancyCellStatus.CLEAR, OccupancyCellStatus.OCCUPIED)
                    and any(
                        frame.cells.get(key)
                        and frame.cells[key].status == OccupancyCellStatus.UNKNOWN
                        for frame in source_frames
                    )
                ),
                conflict=conflict,
                frame_ids=tuple(
                    sorted({item.frame_id for item in observations})
                ),
                evidence_ids=tuple(
                    sorted({item.evidence_id for item in observations})
                ),
            )
        )
    inside_total = sum(inside_counts.values())
    inside_unresolved = sum(
        count
        for status, count in inside_counts.items()
        if status
        not in (
            OccupancyCellStatus.CLEAR,
            OccupancyCellStatus.OCCUPIED,
            OccupancyCellStatus.EGO_SELF,
        )
    )
    if not requested:
        status = FusionStatus.COMPLETE
        reasons: tuple[str, ...] = ()
    elif conflict_cells:
        status = FusionStatus.CONFLICT
        reasons = ("OCCUPANCY_CELL_CONFLICT",)
    elif not new_present:
        status = FusionStatus.INSUFFICIENT_EVIDENCE
        reasons = ("NO_NEW_ASSOCIATED_OCCUPANCY_OBSERVATION",)
    elif inside_unresolved:
        status = FusionStatus.PARTIAL
        reasons = ("REQUEST_REGION_NOT_FULLY_RESOLVED",)
    else:
        status = FusionStatus.COMPLETE
        reasons = ()
    return (
        OccupancyFusion(
            requested=requested,
            status=status,
            request_bbox_xy=request_bbox,
            observations=tuple(
                frame.to_metadata(include_cells=False) for frame in frames
            ),
            total_cells=len(cells),
            inside_request_cells=inside_total,
            status_counts=dict(sorted(total_counts.items())),
            inside_status_counts=dict(sorted(inside_counts.items())),
            unknown_preserved=unknown_preserved,
            resolved_unknown_cells=resolved_unknown,
            conflict_cells=conflict_cells,
            new_observation_present=new_present,
            cells=tuple(cells),
            reasons=reasons,
            provenance={
                "frame_labels": [frame.label for frame in frames],
                "frame_ids": [frame.frame_after for frame in frames],
                "evidence_sha256": [frame.evidence_sha256 for frame in frames],
                "request_bbox_xy": (
                    None
                    if request_bbox is None
                    else [float(value) for value in request_bbox]
                ),
            },
        ),
        conflicts,
    )


# --------------------------------------------------------------------------- #
# Top-level fusion
# --------------------------------------------------------------------------- #


def _report_gap_ids(report: EvidenceGapReport) -> tuple[str, ...]:
    return tuple(
        sorted(
            {
                *[gap.gap_id for gap in report.gaps],
                *[gap.gap_id for gap in report.unresolvable_gaps],
            }
        )
    )


def _report_source_conflicts(
    report: EvidenceGapReport,
) -> tuple[FusionConflict, ...]:
    conflicts = []
    for gap in report.unresolvable_gaps:
        if gap.gap_type != GapType.EVIDENCE_CONFLICT:
            continue
        conflicts.append(
            FusionConflict(
                conflict_id="fc-source-" + _digest(gap.to_dict())[:16],
                kind="SOURCE_EVIDENCE_CONFLICT",
                status="UNRESOLVED",
                region={
                    "gap_id": gap.gap_id,
                    "regions": [dict(item) for item in gap.affected_regions],
                },
                sources=gap.source_evidence_ids or gap.source_issue_codes,
                details={
                    "reason_codes": list(gap.reason_codes),
                    "description": gap.description,
                },
            )
        )
    return tuple(conflicts)


def fuse_evidence(
    *,
    report: EvidenceGapReport,
    observations: Sequence[ObservationResult],
    boundary_geometry: Optional[Mapping[str, Any]] = None,
    boundary_frames: Sequence[FusionFrame] = (),
    occupancy_frames: Sequence[OccupancyFrame] = (),
    boundary_requested: bool = True,
    occupancy_requested: bool = False,
    target_polygon: Optional[Sequence[Sequence[float]]] = None,
    floor_z_m: Optional[float] = None,
    request_bbox: Optional[Sequence[float]] = None,
    target_id: Optional[str] = None,
    source_geometry_status: str = "",
    input_paths: Optional[Mapping[str, Any]] = None,
) -> FusionResult:
    if not isinstance(report, EvidenceGapReport):
        raise TypeError("report must be an EvidenceGapReport")
    observations = tuple(observations)
    input_errors: list[str] = []
    if report.analysis_status != "COMPLETE":
        input_errors.append(f"REPORT_ANALYSIS_STATUS:{report.analysis_status}")
    if not observations:
        input_errors.append("NO_OBSERVATION_RESULTS")
    observation_ids = tuple(item.observation_id for item in observations)
    request_ids = tuple(
        dict.fromkeys(item.request_id for item in observations if item.request_id)
    )
    gap_ids = tuple(
        dict.fromkeys(
            gap_id for item in observations for gap_id in item.gap_ids
        )
    )
    report_gaps = set(_report_gap_ids(report))
    if gap_ids and not set(gap_ids) & report_gaps:
        input_errors.append("OBSERVATION_GAP_NOT_IN_REPORT")
    for observation in observations:
        if observation.association_status != AssociationStatus.ASSOCIATED:
            input_errors.append(
                f"OBSERVATION_NOT_ASSOCIATED:{observation.observation_id}:"
                f"{observation.association_status}"
            )
        if report.candidate_id and observation.candidate_id != report.candidate_id:
            input_errors.append(
                "CANDIDATE_MISMATCH:"
                f"{observation.candidate_id}!={report.candidate_id}"
            )
        if report.scene_id and observation.scene_id != report.scene_id:
            input_errors.append(
                "SCENE_ID_MISMATCH:"
                f"{observation.scene_id}!={report.scene_id}"
            )
    for frame in boundary_frames:
        if frame.provenance.get("file_sha256_matches") is False:
            input_errors.append(
                f"BOUNDARY_FRAME_SHA256_MISMATCH:{frame.frame_id}"
            )
    for frame in occupancy_frames:
        if not frame.evidence_sha256:
            input_errors.append(
                f"OCCUPANCY_EVIDENCE_SHA256_MISSING:{frame.label}"
            )
    derived_target_id = target_id or next(
        (
            str(item.target_entity.get("target_id"))
            for item in report.reobservation_requests
            if item.target_entity.get("target_id")
        ),
        "",
    )
    if not derived_target_id and boundary_geometry is not None:
        derived_target_id = str(
            (boundary_geometry.get("bay") or {}).get("bay_id", "")
        )
    scene_revisions = tuple(
        dict.fromkeys(
            [
                report.scene_revision,
                *[
                    item.scene_revision
                    for item in observations
                    if item.scene_revision
                ],
            ]
        )
    )
    polygon = (
        tuple(_point(item, "target_polygon") for item in target_polygon)
        if target_polygon
        else None
    )
    if polygon is None and boundary_geometry is not None:
        raw = (boundary_geometry.get("bay") or {}).get("slot_polygon") or ()
        polygon = tuple(_point(item, "slot_polygon") for item in raw)
    if polygon is None:
        polygon = ()
    bbox = None
    if request_bbox is not None:
        if len(request_bbox) != 4:
            raise EvidenceFusionError("request_bbox must be 4 values")
        bbox = tuple(float(value) for value in request_bbox)
    if input_errors:
        return FusionResult(
            schema=FUSION_SCHEMA,
            fusion_id="fusion-" + _digest(
                {
                    "report": report.graph_fingerprint,
                    "observations": observation_ids,
                    "errors": input_errors,
                }
            )[:16],
            status=FusionStatus.FAILED,
            target_id=derived_target_id,
            candidate_id=report.candidate_id or "",
            scene_id=report.scene_id,
            scene_revisions=scene_revisions,
            input_observation_ids=observation_ids,
            input_request_ids=request_ids,
            input_gap_ids=gap_ids,
            source_report_fingerprint=report.graph_fingerprint,
            boundary=None,
            occupancy=None,
            conflicts=_report_source_conflicts(report),
            unresolved=tuple(input_errors),
            input_errors=tuple(input_errors),
            summary={
                "boundary_status": None,
                "occupancy_status": None,
                "conflict_count": len(_report_source_conflicts(report)),
                "input_error_count": len(input_errors),
            },
            provenance={
                "inputs": dict(input_paths or {}),
                "semantic_note": (
                    "fusion failed closed; no evidence status was produced"
                ),
            },
        )
    boundary, boundary_conflicts = fuse_target_boundary(
        target_id=derived_target_id,
        polygon=polygon,
        boundary_geometry=boundary_geometry,
        frames=boundary_frames,
        floor_z_m=floor_z_m,
        requested=boundary_requested,
        source_geometry_status=source_geometry_status,
    )
    if occupancy_requested or occupancy_frames:
        occupancy, occupancy_conflicts = fuse_occupancy(
            frames=occupancy_frames,
            requested=occupancy_requested,
            request_bbox=bbox,
        )
    else:
        occupancy, occupancy_conflicts = None, []
    conflicts = tuple(
        [
            *_report_source_conflicts(report),
            *boundary_conflicts,
            *occupancy_conflicts,
        ]
    )
    unresolved: list[str] = []
    if boundary.status not in (
        BoundaryStatus.VERIFIED,
        BoundaryStatus.NOT_REQUESTED,
    ):
        unresolved.append(f"BOUNDARY:{boundary.status}")
    if occupancy is not None and occupancy.status not in (
        FusionStatus.COMPLETE,
    ):
        unresolved.append(f"OCCUPANCY:{occupancy.status}")
    for conflict in conflicts:
        if conflict.status == "UNRESOLVED":
            unresolved.append(f"CONFLICT:{conflict.conflict_id}")
    if conflicts:
        status = FusionStatus.CONFLICT
    elif boundary.status == BoundaryStatus.PARTIAL or (
        occupancy is not None
        and occupancy.status
        in (
            FusionStatus.PARTIAL,
            FusionStatus.INSUFFICIENT_EVIDENCE,
        )
    ):
        status = FusionStatus.PARTIAL
    elif boundary.status == BoundaryStatus.UNVERIFIED:
        status = FusionStatus.INSUFFICIENT_EVIDENCE
    elif occupancy is not None and occupancy.status == FusionStatus.INSUFFICIENT_EVIDENCE:
        status = FusionStatus.INSUFFICIENT_EVIDENCE
    else:
        status = FusionStatus.COMPLETE
    summary = {
        "boundary_status": boundary.status,
        "boundary_verified_edges": len(boundary.verified_edge_indices),
        "boundary_partial_edges": len(boundary.partial_edge_indices),
        "boundary_unverified_edges": len(boundary.unverified_edge_indices),
        "boundary_conflict_edges": len(boundary.conflict_edge_indices),
        "occupancy_status": None if occupancy is None else occupancy.status,
        "occupancy_inside_cells": (
            None if occupancy is None else occupancy.inside_request_cells
        ),
        "occupancy_inside_status_counts": (
            None if occupancy is None else dict(occupancy.inside_status_counts)
        ),
        "occupancy_unknown_preserved": (
            None if occupancy is None else occupancy.unknown_preserved
        ),
        "conflict_count": len(conflicts),
        "unresolved_count": len(unresolved),
        "observation_count": len(observations),
        "new_observation_count": sum(
            1
            for item in boundary_frames
            if item.source == "observation" and item.associated
        ),
        "new_occupancy_observation_count": sum(
            1
            for item in occupancy_frames
            if item.label.startswith("02B") and item.associated
        ),
    }
    fusion_id = "fusion-" + _digest(
        {
            "report": report.graph_fingerprint,
            "observations": observation_ids,
            "boundary_geometry": (
                None
                if boundary_geometry is None
                else boundary_geometry.get("sha256")
            ),
            "occupancy_evidence": [
                frame.evidence_sha256 for frame in occupancy_frames
            ],
            "boundary_frames": [
                frame.sha256 for frame in boundary_frames
            ],
        }
    )[:16]
    return FusionResult(
        schema=FUSION_SCHEMA,
        fusion_id=fusion_id,
        status=status,
        target_id=derived_target_id,
        candidate_id=report.candidate_id or "",
        scene_id=report.scene_id,
        scene_revisions=scene_revisions,
        input_observation_ids=observation_ids,
        input_request_ids=request_ids,
        input_gap_ids=gap_ids,
        source_report_fingerprint=report.graph_fingerprint,
        boundary=boundary,
        occupancy=occupancy,
        conflicts=conflicts,
        unresolved=tuple(dict.fromkeys(unresolved)),
        input_errors=(),
        summary=summary,
        provenance={
            "inputs": dict(input_paths or {}),
            "report_scene_id": report.scene_id,
            "report_scene_revision": report.scene_revision,
            "report_candidate_id": report.candidate_id,
            "boundary_geometry_sha256": (
                None
                if boundary_geometry is None
                else boundary_geometry.get("sha256")
            ),
            "occupancy_evidence_sha256": [
                frame.evidence_sha256 for frame in occupancy_frames
            ],
            "boundary_frame_sha256": [
                frame.sha256 for frame in boundary_frames
            ],
            "semantic_note": (
                "evidence fusion only; no Graph READY, no request completion, "
                "no Agent-Kernel authorization, no motion"
            ),
        },
    )


def validate_fusion_result(result: FusionResult) -> dict:
    checks: dict[str, bool] = {}
    checks["status_known"] = result.status in FusionStatus.ALL
    checks["no_graph_readiness_claim"] = (
        "graph_readiness" not in result.to_metadata()
        and "execution_ready" not in result.to_metadata()
    )
    checks["no_request_completion_claim"] = all(
        item.get("status") != "COMPLETED"
        for item in (
            result.boundary.to_metadata() if result.boundary is not None else {}
        ).get("edges", [])
    )
    checks["unknown_not_promoted_without_new_clear"] = all(
        cell.status != OccupancyCellStatus.CLEAR
        or cell.supporting_labels
        for cell in (result.occupancy.cells if result.occupancy else ())
    )
    checks["evidence_ids_present"] = (
        bool(result.input_observation_ids)
        and (
            result.boundary is None
            or bool(result.boundary.evidence_ids)
        )
    )
    checks["summary_consistent"] = (
        result.summary.get("conflict_count") == len(result.conflicts)
        and result.summary.get("unresolved_count") == len(result.unresolved)
    )
    return {
        "schema": FUSION_VALIDATION_SCHEMA,
        "ok": all(checks.values()),
        "checks": checks,
        "generated_at_utc": _utc_now(),
    }