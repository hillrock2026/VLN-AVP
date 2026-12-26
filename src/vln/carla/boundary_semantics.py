"""Four-state parking-boundary semantics over the existing BoundarySpec model.

The descriptor geometry stays authoritative for *where* an edge is. This module
adds *what kind of boundary* that edge is, from real evidence:

* PHYSICAL_BOUNDARY - measured physical structure / verified ray support;
* MARKED_BOUNDARY   - painted or visual parking marking, not a collision wall;
* OPEN_BOUNDARY     - an entry/opening with positive geometric evidence;
* UNKNOWN_BOUNDARY  - missing, stale, conflicting or insufficient evidence.

UNKNOWN is never converted to OPEN. A marked edge is never emitted as a
collision BoundarySpec. The records are the bridge consumed by
``joint_parking._boundaries_from_bay_polygon`` and runtime descriptors.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_OPEN,
    BOUNDARY_PAINTED,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    BoundarySpec,
)

__all__ = [
    "PHYSICAL_BOUNDARY",
    "MARKED_BOUNDARY",
    "OPEN_BOUNDARY",
    "UNKNOWN_BOUNDARY",
    "BOUNDARY_SEMANTIC_TYPES",
    "BoundarySemanticRecord",
    "classify_boundary_semantics",
    "semantics_to_boundary_specs",
]

PHYSICAL_BOUNDARY = "PHYSICAL_BOUNDARY"
MARKED_BOUNDARY = "MARKED_BOUNDARY"
OPEN_BOUNDARY = "OPEN_BOUNDARY"
UNKNOWN_BOUNDARY = "UNKNOWN_BOUNDARY"

BOUNDARY_SEMANTIC_TYPES = frozenset(
    {PHYSICAL_BOUNDARY, MARKED_BOUNDARY, OPEN_BOUNDARY, UNKNOWN_BOUNDARY}
)

_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _midpoint(segment: Sequence[Sequence[float]]) -> tuple[float, float]:
    return (
        (float(segment[0][0]) + float(segment[1][0])) * 0.5,
        (float(segment[0][1]) + float(segment[1][1])) * 0.5,
    )


def _segment_distance(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> float:
    first_mid = _midpoint(first)
    second_mid = _midpoint(second)
    endpoints = (
        (float(second[0][0]), float(second[0][1])),
        (float(second[1][0]), float(second[1][1])),
    )
    return min(
        math.hypot(first_mid[0] - x, first_mid[1] - y) for x, y in endpoints
    ) + min(
        math.hypot(second_mid[0] - float(x), second_mid[1] - float(y))
        for x, y in first
    )


@dataclass(frozen=True)
class BoundarySemanticRecord:
    boundary_id: str
    boundary_type: str
    target_identity: Mapping[str, str]
    scene_id: str
    start_m: tuple[float, float]
    end_m: tuple[float, float]
    source_kind: str
    evidence_source: str
    frame: Optional[int]
    timestamp_utc: str
    observation_id: str
    freshness: str
    confidence: float
    verification_status: str
    unknown_reason: Optional[str] = None
    evidence_refs: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        for name in (
            "boundary_id",
            "target_identity",
            "scene_id",
            "source_kind",
            "evidence_source",
            "timestamp_utc",
            "observation_id",
            "freshness",
            "verification_status",
        ):
            value = getattr(self, name)
            if name == "target_identity":
                if not isinstance(value, Mapping) or not value:
                    raise ValueError("target_identity must be a non-empty mapping")
            elif type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank string")
        if self.boundary_type not in BOUNDARY_SEMANTIC_TYPES:
            raise ValueError(f"unknown boundary type {self.boundary_type!r}")
        for name in ("start_m", "end_m"):
            point = getattr(self, name)
            if len(point) != 2:
                raise ValueError(f"{name} must be an (x, y) pair")
            _finite(point[0], f"{name}.x")
            _finite(point[1], f"{name}.y")
        if self.frame is not None and (
            type(self.frame) is not int or self.frame < 0
        ):
            raise ValueError("frame must be a non-negative int or None")
        if not 0.0 <= float(self.confidence) <= 1.0:
            raise ValueError("confidence must be within [0, 1]")
        if self.boundary_type == UNKNOWN_BOUNDARY and not self.unknown_reason:
            raise ValueError("an UNKNOWN boundary needs an unknown_reason")
        if self.boundary_type != UNKNOWN_BOUNDARY and self.unknown_reason:
            raise ValueError("a resolved boundary must not carry an unknown_reason")

    @property
    def boundary_spec_kind(self) -> str:
        if self.boundary_type == PHYSICAL_BOUNDARY:
            return BOUNDARY_COLLISION
        if self.boundary_type == MARKED_BOUNDARY:
            return BOUNDARY_PAINTED
        if self.boundary_type == OPEN_BOUNDARY:
            return BOUNDARY_OPEN
        return BOUNDARY_UNKNOWN

    def to_metadata(self) -> dict:
        return {
            "boundary_id": self.boundary_id,
            "boundary_type": self.boundary_type,
            "boundary_spec_kind": self.boundary_spec_kind,
            "target_identity": dict(self.target_identity),
            "scene_id": self.scene_id,
            "segment": {
                "start_m": [round(v, 6) for v in self.start_m],
                "end_m": [round(v, 6) for v in self.end_m],
            },
            "source_kind": self.source_kind,
            "evidence_source": self.evidence_source,
            "frame": self.frame,
            "timestamp_utc": self.timestamp_utc,
            "observation_id": self.observation_id,
            "freshness": self.freshness,
            "confidence": round(float(self.confidence), 6),
            "verification_status": self.verification_status,
            "unknown_reason": self.unknown_reason,
            "evidence_refs": list(self.evidence_refs),
        }


def _observation_fresh(
    observation: Optional[Mapping[str, Any]],
    *,
    now_utc: Optional[datetime],
    max_age_s: Optional[float],
) -> tuple[bool, str]:
    if observation is None:
        return True, "STATIC_MEASURED"
    captured = observation.get("captured_at_utc")
    if captured is not None:
        try:
            stamp = datetime.fromisoformat(str(captured).replace("Z", "+00:00"))
            if stamp.tzinfo is None:
                stamp = stamp.replace(tzinfo=timezone.utc)
            now = now_utc or datetime.now(timezone.utc)
            if now.tzinfo is None:
                now = now.replace(tzinfo=timezone.utc)
            age = (now - stamp).total_seconds()
            if age < -1.0:
                return False, "OBSERVATION_FUTURE"
            if max_age_s is not None and age > float(max_age_s):
                return False, f"OBSERVATION_STALE:{age:.1f}s"
        except ValueError:
            return False, "OBSERVATION_TIMESTAMP_INVALID"
    identity = observation.get("scene_id")
    if identity is not None and not str(identity).strip():
        return False, "OBSERVATION_SCENE_IDENTITY_MISSING"
    return True, "FRESH"


def _matching_verification_edge(
    spec: BoundarySpec, boundary_verification: Any
) -> Optional[Any]:
    if boundary_verification is None:
        return None
    edges = getattr(boundary_verification, "edges", ())
    if not edges:
        return None
    spec_mid = (
        (float(spec.start[0]) + float(spec.end[0])) * 0.5,
        (float(spec.start[1]) + float(spec.end[1])) * 0.5,
    )
    return min(
        edges,
        key=lambda edge: math.hypot(
            (float(edge.start_xy_m[0]) + float(edge.end_xy_m[0])) * 0.5
            - spec_mid[0],
            (float(edge.start_xy_m[1]) + float(edge.end_xy_m[1])) * 0.5
            - spec_mid[1],
        ),
    )


def classify_boundary_semantics(
    bay: Any,
    *,
    target_identity: Mapping[str, str],
    scene_id: str,
    entry_xy: Optional[Sequence[float]] = None,
    boundary_verification: Any = None,
    observation: Optional[Mapping[str, Any]] = None,
    entry_evidence: Optional[Mapping[str, Any]] = None,
    now_utc: Optional[datetime] = None,
    max_age_s: Optional[float] = None,
) -> tuple[BoundarySemanticRecord, ...]:
    """Classify every descriptor boundary edge from real evidence."""

    segments = tuple(getattr(bay, "boundary_segments", ()) or ())
    if not segments:
        return ()
    fresh, freshness = _observation_fresh(
        observation, now_utc=now_utc, max_age_s=max_age_s
    )
    observation_id = (
        "static_descriptor" if observation is None else str(
            observation.get("observation_id") or "unknown_observation"
        )
    )
    frame = None if observation is None else observation.get("frame")
    timestamp = (
        "static_measured" if observation is None else str(
            observation.get("captured_at_utc") or "unknown_timestamp"
        )
    )
    entry_point = (
        None
        if entry_xy is None
        else (float(entry_xy[0]), float(entry_xy[1]))
    )
    entry_candidate = dict(entry_evidence or {})
    records: list[BoundarySemanticRecord] = []
    for spec in segments:
        verification_edge = _matching_verification_edge(
            spec, boundary_verification
        )
        physically_supported = bool(
            verification_edge is not None
            and getattr(verification_edge, "role", "") != "ENTRY"
            and verification_edge.verified
        )
        verification_contradicts = bool(
            verification_edge is not None
            and not verification_edge.verified
            and spec.kind == BOUNDARY_COLLISION
        )
        is_entry = False
        if entry_point is not None:
            dx = spec.end[0] - spec.start[0]
            dy = spec.end[1] - spec.start[1]
            length_sq = dx * dx + dy * dy
            if length_sq <= _EPS:
                distance = math.hypot(
                    entry_point[0] - spec.start[0],
                    entry_point[1] - spec.start[1],
                )
            else:
                t = max(
                    0.0,
                    min(
                        1.0,
                        (
                            (entry_point[0] - spec.start[0]) * dx
                            + (entry_point[1] - spec.start[1]) * dy
                        )
                        / length_sq,
                    ),
                )
                distance = math.hypot(
                    entry_point[0] - (spec.start[0] + t * dx),
                    entry_point[1] - (spec.start[1] + t * dy),
                )
            is_entry = distance <= 0.10

        evidence_refs = tuple(
            dict.fromkeys(
                (
                    f"descriptor:{spec.source}",
                    *(
                        ()
                        if boundary_verification is None
                        else (f"boundary_verification:{verification_edge.edge_id}",)
                    ),
                    *(tuple(entry_candidate.get("evidence_refs") or ()) if is_entry else ()),
                )
            )
        )
        common = dict(
            boundary_id=str(spec.edge_id),
            target_identity=dict(target_identity),
            scene_id=str(scene_id),
            start_m=(float(spec.start[0]), float(spec.start[1])),
            end_m=(float(spec.end[0]), float(spec.end[1])),
            source_kind=(
                "SENSOR" if physically_supported else "MAP_GEOMETRY"
            ),
            evidence_source=(
                "CARLA world.cast_ray"
                if physically_supported
                else f"descriptor boundary kind={spec.kind}"
            ),
            frame=None if frame is None else int(frame),
            timestamp_utc=timestamp,
            observation_id=observation_id,
            freshness=freshness,
            evidence_refs=evidence_refs,
        )

        if not fresh:
            records.append(
                BoundarySemanticRecord(
                    boundary_type=UNKNOWN_BOUNDARY,
                    confidence=0.0,
                    verification_status="REJECTED_STALE_OR_INVALID",
                    unknown_reason=freshness,
                    **common,
                )
            )
            continue
        if is_entry:
            entry_open = bool(
                entry_candidate.get("legal") is True
                and (
                    boundary_verification is None
                    or str(getattr(boundary_verification, "entry_status", ""))
                    == "ENTRY_OPEN"
                )
            )
            if entry_open:
                records.append(
                    BoundarySemanticRecord(
                        boundary_type=OPEN_BOUNDARY,
                        confidence=0.8,
                        verification_status="ENTRY_OPEN_WITH_MEASURED_ENTRY",
                        **common,
                    )
                )
            else:
                records.append(
                    BoundarySemanticRecord(
                        boundary_type=UNKNOWN_BOUNDARY,
                        confidence=0.0,
                        verification_status="ENTRY_EVIDENCE_INSUFFICIENT",
                        unknown_reason="ENTRY_OPEN_NOT_ESTABLISHED",
                        **common,
                    )
                )
            continue
        if physically_supported:
            records.append(
                BoundarySemanticRecord(
                    boundary_type=PHYSICAL_BOUNDARY,
                    confidence=1.0,
                    verification_status="PHYSICAL_SUPPORT_VERIFIED",
                    **common,
                )
            )
            continue
        if spec.kind == BOUNDARY_COLLISION:
            if verification_contradicts:
                records.append(
                    BoundarySemanticRecord(
                        boundary_type=UNKNOWN_BOUNDARY,
                        confidence=0.0,
                        verification_status="EVIDENCE_CONFLICT",
                        unknown_reason="DESCRIPTOR_COLLISION_WITHOUT_PHYSICAL_SUPPORT",
                        **common,
                    )
                )
            else:
                records.append(
                    BoundarySemanticRecord(
                        boundary_type=PHYSICAL_BOUNDARY,
                        confidence=0.7,
                        verification_status="DESCRIPTOR_STRUCTURAL_BOUNDARY",
                        **common,
                    )
                )
            continue
        if spec.kind == BOUNDARY_PAINTED:
            records.append(
                BoundarySemanticRecord(
                    boundary_type=MARKED_BOUNDARY,
                    confidence=0.7,
                    verification_status="MARKED_NOT_COLLISION",
                    **common,
                )
            )
            continue
        records.append(
            BoundarySemanticRecord(
                boundary_type=UNKNOWN_BOUNDARY,
                confidence=0.0,
                verification_status="BOUNDARY_KIND_UNRESOLVED",
                unknown_reason=f"BOUNDARY_KIND_{spec.kind.upper()}",
                **common,
            )
        )
    return tuple(records)


def semantics_to_boundary_specs(
    records: Sequence[BoundarySemanticRecord],
) -> tuple[BoundarySpec, ...]:
    """Project resolved semantics back onto the existing BoundarySpec model."""

    specs: list[BoundarySpec] = []
    for record in records:
        specs.append(
            BoundarySpec(
                edge_id=record.boundary_id,
                start=record.start_m,
                end=record.end_m,
                kind=record.boundary_spec_kind,
                source=record.evidence_source,
            )
        )
    return tuple(specs)