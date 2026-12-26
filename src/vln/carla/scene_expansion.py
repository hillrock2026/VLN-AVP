"""CAP-18.03-02-03: denser scene-derived target discovery.

The accepted CAP-18.03-02-01 discovery is reused unchanged. This module only
expands the *candidate sampling density* over the same real SceneSnapshot
(``center_step_cells=1`` instead of 2) and runs the production
``discover_parking_targets`` again with the real merged occupancy. No safety
threshold, footprint, clearance, boundary or occupancy rule is changed.

Identity-aware dedupe compares the new inventory with the accepted 33 targets
by measured geometry, not by record order or candidate id alone.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.parking_target_discovery import (
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    ParkingTargetInventory,
    ParkingTargetRecord,
    TARGET_INVALID,
    TARGET_UNKNOWN,
    TARGET_VALID,
    discover_parking_targets,
)
from vln.carla.scene_geometry import (
    DiscoveryConfig,
    SceneGeometryModel,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import SceneSnapshot

__all__ = [
    "EXPANSION_CANDIDATE_CONFIG",
    "ExpandedInventory",
    "build_expanded_model",
    "discover_expanded_inventory",
    "geometry_identity_match",
]

#: Only candidate sampling density changes. Every safety/geometry threshold is
#: the production default from ``DiscoveryConfig``.
EXPANSION_CANDIDATE_CONFIG = {
    "center_step_cells": 1,
    "max_center_samples": 12000,
    "max_candidates": 600,
    "max_floor_levels": 2,
}

_CENTER_TOLERANCE_M = 0.75
_HEADING_TOLERANCE_DEG = 10.0
_SIZE_TOLERANCE_M = 0.75


def build_expanded_model(snapshot: SceneSnapshot) -> SceneGeometryModel:
    if not isinstance(snapshot, SceneSnapshot):
        raise TypeError("snapshot must be a SceneSnapshot")
    return reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(**EXPANSION_CANDIDATE_CONFIG),
    )


def geometry_identity_match(
    first: Mapping[str, Any], second: Mapping[str, Any]
) -> bool:
    """Measured-geometry identity match used for cross-inventory dedupe."""

    a = first.get("center_xy_m") or ()
    b = second.get("center_xy_m") or ()
    if len(a) != 2 or len(b) != 2:
        return False
    if math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1])) > _CENTER_TOLERANCE_M:
        return False
    heading = abs(
        math.remainder(
            float(first.get("heading_deg") or 0.0)
            - float(second.get("heading_deg") or 0.0),
            360.0,
        )
    )
    if heading > _HEADING_TOLERANCE_DEG:
        return False
    for key in ("length_m", "width_m"):
        if abs(float(first.get(key) or 0.0) - float(second.get(key) or 0.0)) > _SIZE_TOLERANCE_M:
            return False
    return True


@dataclass(frozen=True)
class ExpandedInventory:
    inventory: ParkingTargetInventory
    previous_records: tuple[ParkingTargetRecord, ...]
    new_records: tuple[ParkingTargetRecord, ...]
    dedupe: tuple[Mapping[str, Any], ...]
    summary: Mapping[str, Any]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @property
    def new_valid_records(self) -> tuple[ParkingTargetRecord, ...]:
        return tuple(item for item in self.new_records if item.target_status == TARGET_VALID)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.scene_expansion.v1",
            "successor_inventory": self.inventory.to_metadata(),
            "previous_target_count": len(self.previous_records),
            "new_target_count": len(self.new_records),
            "new_target_ids": [item.target_id for item in self.new_records],
            "new_valid_target_ids": [item.target_id for item in self.new_valid_records],
            "dedupe": [dict(item) for item in self.dedupe],
            "summary": dict(self.summary),
            "provenance": dict(self.provenance),
        }

    def save(self, path: str | Any) -> Any:
        import json
        from pathlib import Path

        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


def discover_expanded_inventory(
    model: SceneGeometryModel,
    occupancy: Any,
    previous_records: Sequence[ParkingTargetRecord],
    *,
    now_utc: Optional[str] = None,
    max_evidence_age_s: Optional[float] = None,
    max_capture_skew_s: float = 900.0,
) -> ExpandedInventory:
    """Run production discovery again and dedupe against the accepted set."""

    inventory = discover_parking_targets(
        model,
        occupancy=occupancy,
        now_utc=now_utc,
        max_evidence_age_s=max_evidence_age_s,
        max_capture_skew_s=max_capture_skew_s,
        max_records=600,
    )
    previous = tuple(previous_records)
    kept: list[ParkingTargetRecord] = []
    dedupe: list[Mapping[str, Any]] = []
    previous_geometries = [
        (item, dict(item.geometry)) for item in previous
    ]
    for record in inventory.records:
        match = next(
            (
                (old, geometry)
                for old, geometry in previous_geometries
                if old.target_id == record.target_id
                or geometry_identity_match(record.geometry, geometry)
            ),
            None,
        )
        if match is not None:
            dedupe.append(
                {
                    "new_target_id": record.target_id,
                    "new_candidate_id": record.source_candidate_id,
                    "matched_previous_target_id": match[0].target_id,
                    "match": (
                        "target_id"
                        if match[0].target_id == record.target_id
                        else "measured_geometry"
                    ),
                    "new_status": record.target_status,
                    "new_occupancy": record.occupancy_status,
                }
            )
            continue
        kept.append(record)
    status_counts: dict[str, int] = {}
    occupancy_counts: dict[str, int] = {}
    for item in kept:
        status_counts[item.target_status] = status_counts.get(item.target_status, 0) + 1
        occupancy_counts[item.occupancy_status] = (
            occupancy_counts.get(item.occupancy_status, 0) + 1
        )
    summary = {
        "successor_target_count": len(inventory.records),
        "previous_target_count": len(previous),
        "new_target_count": len(kept),
        "new_target_status_counts": dict(sorted(status_counts.items())),
        "new_target_occupancy_counts": dict(sorted(occupancy_counts.items())),
        "deduped_against_previous_count": len(dedupe),
        "new_valid_count": sum(1 for item in kept if item.target_status == TARGET_VALID),
        "new_unknown_count": sum(1 for item in kept if item.target_status == TARGET_UNKNOWN),
        "new_invalid_count": sum(1 for item in kept if item.target_status == TARGET_INVALID),
        "new_clear_count": sum(
            1
            for item in kept
            if item.occupancy_status == OCCUPANCY_CLEAR_AT_TESTED_QUERY
        ),
        "expansion_candidate_config": dict(EXPANSION_CANDIDATE_CONFIG),
        "no_safety_threshold_changed": True,
    }
    return ExpandedInventory(
        inventory=inventory,
        previous_records=previous,
        new_records=tuple(kept),
        dedupe=tuple(dedupe),
        summary=summary,
        provenance={
            "source": "vln.carla.scene_expansion",
            "discovery": "vln.carla.parking_target_discovery.discover_parking_targets",
            "candidate_generation": "vln.carla.scene_geometry.reconstruct_scene_geometry",
            "identity_match": (
                f"center<={_CENTER_TOLERANCE_M}m, heading<={_HEADING_TOLERANCE_DEG}deg, "
                f"size<={_SIZE_TOLERANCE_M}m"
            ),
        },
    )