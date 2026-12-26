"""Measured production parking-target profiles.

The parking pipeline's libraries (Alignment, Entry, Refinement, Final
Verification, Completion Gate) are already target-parameterised. This module
is the single table that binds a bound target identity to its measured
geometry and the two existing factories, so the stage runners do not need a
bay03-specific branch:

* ``alignment_target`` - the measured ``AlignmentTarget`` factory;
* ``entry_route`` - the measured ``EntryRoute`` factory;
* ``bay_polygon`` / ``bay_center`` / ``slot_pose`` - the measured parking
  region and final pose used by refinement and final verification;
* ``entry_xy`` / ``arc_radius_m`` - the measured Entry arc the route follows.

Only targets with real measured geometry belong here. An absent identity is
refused, never substituted.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable, Mapping

from vln.carla.alignment_scene import (
    bay03_alignment_target,
    bay11_alignment_target,
)
from vln.carla.entry_scene import (
    build_bay03_entry_route,
    build_bay11_entry_route,
)
from vln.carla.parking_target_descriptor import (
    PARKING_TARGET_DESCRIPTORS,
    ParkingTargetDescriptor,
)
from vln.carla.target_profile_factories import (
    make_descriptor_alignment_target,
    make_descriptor_entry_route,
)
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_RADIUS_M,
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)

__all__ = [
    "PARKING_TARGET_PROFILES",
    "ParkingTargetProfile",
    "require_target_profile",
    "resolve_target_profile",
]


@dataclass(frozen=True)
class ParkingTargetProfile:
    """One measured target's production geometry and factory pair."""

    bay_id: str
    slot_node_id: str
    approach_node_id: str
    bay_polygon: tuple[tuple[float, float], ...]
    bay_center: tuple[float, float]
    slot_pose: tuple[float, float, float]
    entry_xy: tuple[float, float]
    arc_radius_m: float
    alignment_target: Callable[..., Any]
    entry_route: Callable[..., Any]

    def __post_init__(self) -> None:
        for name in ("bay_id", "slot_node_id", "approach_node_id"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank str")
        if len(self.bay_polygon) < 3:
            raise ValueError("bay_polygon needs at least three points")
        if len(self.slot_pose) != 3:
            raise ValueError("slot_pose must be (x, y, yaw_rad)")
        if len(self.entry_xy) != 2:
            raise ValueError("entry_xy must be (x, y)")
        if not callable(self.alignment_target):
            raise ValueError("alignment_target must be callable")
        if not callable(self.entry_route):
            raise ValueError("entry_route must be callable")

    @property
    def target_id(self) -> str:
        return self.bay_id

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.parking_target_profile.v1",
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "bay_polygon": [
                [round(float(x), 6), round(float(y), 6)]
                for x, y in self.bay_polygon
            ],
            "bay_center": [round(float(v), 6) for v in self.bay_center],
            "slot_pose": {
                "x": round(float(self.slot_pose[0]), 6),
                "y": round(float(self.slot_pose[1]), 6),
                "yaw_rad": round(float(self.slot_pose[2]), 9),
            },
            "entry_xy": [round(float(v), 6) for v in self.entry_xy],
            "arc_radius_m": round(float(self.arc_radius_m), 6),
            "alignment_target": (
                f"{self.alignment_target.__module__}."
                f"{self.alignment_target.__name__}"
            ),
            "entry_route": (
                f"{self.entry_route.__module__}.{self.entry_route.__name__}"
            ),
        }


#: Legacy measured graph factories keep bay03/bay11 route bytes unchanged.
_LEGACY_PROFILES = {
    (BAY03_ID, PARKING_SLOT_NODE_ID): ParkingTargetProfile(
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        approach_node_id="park_entry",
        bay_polygon=tuple(BAY03_POLYGON),
        bay_center=tuple(BAY03_CENTER),
        slot_pose=(*PARKING_SLOT_XY, PARKING_SLOT_HEADING_RAD),
        entry_xy=tuple(PARKING_ENTRY_XY),
        arc_radius_m=PARKING_ARC_RADIUS_M,
        alignment_target=bay03_alignment_target,
        entry_route=build_bay03_entry_route,
    ),
    (BAY11_ID, BAY11_SLOT_NODE_ID): ParkingTargetProfile(
        bay_id=BAY11_ID,
        slot_node_id=BAY11_SLOT_NODE_ID,
        approach_node_id=BAY11_TURN_NODE_ID,
        bay_polygon=tuple(BAY11_POLYGON),
        bay_center=tuple(BAY11_CENTER),
        slot_pose=(*BAY11_SLOT_XY, PARKING_SLOT_HEADING_RAD),
        entry_xy=tuple(BAY11_ARC_START_XY),
        arc_radius_m=BAY11_ARC_RADIUS_M,
        alignment_target=bay11_alignment_target,
        entry_route=build_bay11_entry_route,
    ),
}


def _profile_from_descriptor(
    descriptor: ParkingTargetDescriptor,
) -> ParkingTargetProfile:
    key = (descriptor.bay_id, descriptor.slot_node_id)
    legacy = _LEGACY_PROFILES.get(key)
    if legacy is not None:
        return legacy
    reference = descriptor.entry_reference
    return ParkingTargetProfile(
        bay_id=descriptor.bay_id,
        slot_node_id=descriptor.slot_node_id,
        approach_node_id=reference.approach_node_id,
        bay_polygon=descriptor.bay_geometry.slot_polygon,
        bay_center=descriptor.bay_geometry.center_xy,
        slot_pose=reference.target_pose,
        entry_xy=reference.entry_xy,
        arc_radius_m=(
            0.0 if reference.arc_radius_m is None else reference.arc_radius_m
        ),
        alignment_target=make_descriptor_alignment_target(descriptor),
        entry_route=make_descriptor_entry_route(descriptor),
    )


PARKING_TARGET_PROFILES: Mapping[tuple[str, str], ParkingTargetProfile] = {
    (profile.bay_id, profile.slot_node_id): profile
    for profile in (
        _profile_from_descriptor(descriptor)
        for descriptor in PARKING_TARGET_DESCRIPTORS.values()
    )
}


def register_dynamic_profile(
    descriptor: "ParkingTargetDescriptor",
) -> ParkingTargetProfile:
    """Register the production profile for a runtime-built descriptor."""

    key = (descriptor.bay_id, descriptor.slot_node_id)
    if key in _LEGACY_PROFILES:
        raise ValueError(f"dynamic profile {key!r} collides with a legacy bay")
    if key in PARKING_TARGET_PROFILES:
        raise ValueError(f"dynamic profile {key!r} is already registered")
    profile = _profile_from_descriptor(descriptor)
    PARKING_TARGET_PROFILES[key] = profile
    return profile


def resolve_target_profile(
    bay_id: str, slot_node_id: str
) -> ParkingTargetProfile | None:
    """Return the measured profile for a bound identity, or ``None``."""

    return PARKING_TARGET_PROFILES.get((str(bay_id), str(slot_node_id)))


def require_target_profile(
    bay_id: str, slot_node_id: str
) -> ParkingTargetProfile:
    profile = resolve_target_profile(bay_id, slot_node_id)
    if profile is None:
        raise KeyError(
            "no measured production target profile for "
            f"{bay_id!r}/{slot_node_id!r}"
        )
    return profile
