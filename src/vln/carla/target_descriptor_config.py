"""Descriptor configuration shared by production and the CAP-17 evidence runner.

The JSON file names the same measured evidence used by
:mod:`vln.carla.parking_target_descriptor`; the loader verifies identity and
the measured Entry candidate before any consumer uses it.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from vln.carla.parking_target_descriptor import (
    ParkingTargetDescriptor,
    load_descriptor_from_measured_json,
)

__all__ = [
    "DEFAULT_TARGET_DESCRIPTOR_CONFIG",
    "TargetDescriptorConfig",
    "load_target_descriptor_config",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_TARGET_DESCRIPTOR_CONFIG = _REPO_ROOT / "configs/parking_targets/east11.json"


@dataclass(frozen=True)
class TargetDescriptorConfig:
    target_id: str
    bay_id: str
    slot_node_id: str
    map_name: str
    bay_geometry_path: Path
    entry_plan_path: Path
    occupancy_path: Optional[Path]
    registration_id: str
    candidate_id: str
    instruction: str
    instruction_terms: tuple[str, ...]
    live_region_polygon: Optional[tuple[tuple[float, float], ...]]
    source_understanding_path: Optional[Path]
    descriptor: ParkingTargetDescriptor

    @property
    def evidence_root(self) -> Path:
        return self.bay_geometry_path.parent

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.target_descriptor_config.v1",
            "target_id": self.target_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "map_name": self.map_name,
            "bay_geometry_path": str(self.bay_geometry_path),
            "entry_plan_path": str(self.entry_plan_path),
            "occupancy_path": (
                None if self.occupancy_path is None else str(self.occupancy_path)
            ),
            "registration_id": self.registration_id,
            "candidate_id": self.candidate_id,
            "instruction": self.instruction,
            "instruction_terms": list(self.instruction_terms),
            "source_understanding_path": (
                None
                if self.source_understanding_path is None
                else str(self.source_understanding_path)
            ),
            "descriptor": self.descriptor.to_metadata(),
        }


def load_target_descriptor_config(
    path: Path,
    *,
    repo_root: Path = _REPO_ROOT,
) -> TargetDescriptorConfig:
    path = Path(path)
    if not path.is_absolute():
        path = repo_root / path
    payload = json.loads(path.read_text(encoding="utf-8"))
    target_id = str(payload["target_id"])
    bay_id = str(payload.get("bay_id", target_id))
    slot_node_id = str(payload["slot_node_id"])
    map_name = str(payload["map_name"])
    bay_geometry_path = (repo_root / payload["bay_geometry_path"]).resolve()
    entry_plan_path = (repo_root / payload["entry_plan_path"]).resolve()
    occupancy_payload = payload.get("occupancy_path")
    occupancy_path = (
        None
        if occupancy_payload is None
        else (repo_root / occupancy_payload).resolve()
    )
    region_payload = payload.get("live_region_polygon")
    live_region_polygon = (
        None
        if region_payload is None
        else tuple((float(point[0]), float(point[1])) for point in region_payload)
    )
    understanding_payload = payload.get("source_understanding_path")
    source_understanding_path = (
        None
        if understanding_payload is None
        else (repo_root / understanding_payload).resolve()
    )
    descriptor = load_descriptor_from_measured_json(
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        map_name=map_name,
        bay_geometry_path=bay_geometry_path,
        entry_plan_path=entry_plan_path,
        occupancy_path=occupancy_path,
        live_region_polygon=live_region_polygon,
    )
    registration_id = str(
        payload.get("registration_id", f"{bay_id}:{slot_node_id}")
    )
    expected_registration = f"{bay_id}:{slot_node_id}"
    if registration_id != expected_registration:
        raise ValueError(
            f"registration_id {registration_id!r} does not match "
            f"{expected_registration!r}"
        )
    candidate_id = str(
        payload.get("candidate_id")
        or (
            None
            if descriptor.entry_candidate is None
            else descriptor.entry_candidate.candidate_id
        )
        or ""
    )
    if not candidate_id:
        raise ValueError("candidate_id is required")
    candidate = descriptor.entry_candidate
    if candidate is None or candidate.candidate_id != candidate_id:
        raise ValueError(
            f"candidate {candidate_id!r} is not the measured legal Entry candidate"
        )
    instruction = str(payload.get("instruction") or "")
    if not instruction.strip():
        raise ValueError("instruction must be non-blank")
    terms = tuple(str(item) for item in payload.get("instruction_terms") or ())
    if not terms:
        raise ValueError("instruction_terms must be non-empty")
    return TargetDescriptorConfig(
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        map_name=map_name,
        bay_geometry_path=bay_geometry_path,
        entry_plan_path=entry_plan_path,
        occupancy_path=occupancy_path,
        registration_id=registration_id,
        candidate_id=candidate_id,
        instruction=instruction,
        instruction_terms=terms,
        live_region_polygon=live_region_polygon,
        source_understanding_path=source_understanding_path,
        descriptor=descriptor,
    )