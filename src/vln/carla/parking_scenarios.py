"""Data-driven CARLA multi-scenario definitions for CAP-10A-01.

The scenario file names a registered target pair ``(target_bay,
target_slot_node)`` from :data:`vln.carla.parking_entities.BAY_ENTITIES` and
one registered obstruction bay that differs from the target. Target identity
is therefore configuration-driven for Scenario, Goal Understanding, Target
Binding and Target Verification.

The full nine-stage parking chain (Alignment, Entry, Pose Refinement and Final
Verification) still has measured geometry only for bay03; a non-bay03 target
must stop after Target Verification until that geometry exists. This module
does not silently accept an arbitrary bay id: only registered pairs are
allowed.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping, Sequence

from vln.carla.parking_entities import BAY_ENTITIES, bay_entity
from vln.carla.parking_geometry import point_in_polygon

__all__ = [
    "SCENARIO_SCHEMA",
    "REGISTERED_BAY_IDS",
    "SUPPORTED_TARGETS",
    "SUPPORTED_TARGET_BAY",
    "SUPPORTED_TARGET_SLOT",
    "ParkingScenario",
    "load_scenario_manifest",
    "parked_obstacle_footprint_corners",
    "scenario_config_hash",
]

#: CARLA ``vehicle.dodge.charger`` local bounding box and spawn yaw used by
#: ``scripts/carla_vln_bind_target.py::spawn_parked_vehicle``. The obstacle
#: footprint is the XY projection of this box under the commanded 180 deg yaw;
#: it is not the rounded planning footprint and not a centre-point check.
_PARKED_VEHICLE_HALF_LENGTH_M = 2.503022
_PARKED_VEHICLE_HALF_WIDTH_M = 0.940476
_PARKED_VEHICLE_BBOX_CENTER_X_M = -0.006238
_PARKED_VEHICLE_BBOX_CENTER_Y_M = 0.0
_PARKED_VEHICLE_YAW_DEG = 180.0

SCENARIO_SCHEMA = "vln.cap10a01.scenarios.v1"

#: The verified bay03 target pair, kept as the default for older configs.
SUPPORTED_TARGET_BAY = "bay03"
SUPPORTED_TARGET_SLOT = "park_slot"

#: Registered map bays and their target pairs. A scenario may only name one of
#: these pairs, so identity validation is never relaxed to free-form strings.
REGISTERED_BAY_IDS = frozenset({entity.bay_id for entity in BAY_ENTITIES})
SUPPORTED_TARGETS = frozenset(
    (entity.bay_id, entity.slot_node_id) for entity in BAY_ENTITIES
)


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    if not float("-inf") < float(value) < float("inf"):
        raise ValueError(f"{name} must be finite")
    return float(value)


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _string_tuple(value: object, name: str) -> tuple[str, ...]:
    if not isinstance(value, (list, tuple)) or not value:
        raise ValueError(f"{name} must be a non-empty list")
    result = tuple(_nonblank(item, f"{name}[{index}]") for index, item in enumerate(value))
    return result


def _optional_string(value: object, name: str) -> str | None:
    if value is None or value == "":
        return None
    return _nonblank(value, name)


def _obstacle_offset(value: object) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(
            "parked_obstacle_offset_m must be a two-value [x, y] list in metres"
        )
    return (
        _finite(value[0], "parked_obstacle_offset_m[0]"),
        _finite(value[1], "parked_obstacle_offset_m[1]"),
    )


def parked_obstacle_footprint_corners(
    bay_id: str, offset_m: Sequence[float]
) -> tuple[tuple[float, float], ...]:
    """Return the world-XY corners of the parked Charger footprint.

    ``offset_m`` is a world-coordinate ``(x, y)`` displacement from the bay
    centre. The corners are the XY projection of the actor bounding-box bottom
    face under the spawn yaw, including the local bounding-box centre offset.
    """

    entity = bay_entity(bay_id)
    offset = _obstacle_offset(offset_m)
    yaw = math.radians(_PARKED_VEHICLE_YAW_DEG)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    origin_x = float(entity.center[0]) + offset[0]
    origin_y = float(entity.center[1]) + offset[1]
    corners: list[tuple[float, float]] = []
    for step_x in (-1.0, 1.0):
        for step_y in (-1.0, 1.0):
            local_x = (
                _PARKED_VEHICLE_BBOX_CENTER_X_M
                + step_x * _PARKED_VEHICLE_HALF_LENGTH_M
            )
            local_y = (
                _PARKED_VEHICLE_BBOX_CENTER_Y_M
                + step_y * _PARKED_VEHICLE_HALF_WIDTH_M
            )
            corners.append(
                (
                    origin_x + cos_yaw * local_x - sin_yaw * local_y,
                    origin_y + sin_yaw * local_x + cos_yaw * local_y,
                )
            )
    return tuple(corners)


@dataclass(frozen=True)
class ParkingScenario:
    scenario_id: str
    start_node: str
    start_previous_node: str
    start_yaw_deg: float
    spawn: Mapping[str, float]
    target_bay: str
    target_slot_node: str
    parked_obstacle_bay: str | None
    instruction: str
    expected_navigable_approach: tuple[str, ...]
    success_conditions: tuple[str, ...]
    description: str = ""
    parked_obstacle_offset_m: tuple[float, float] = (0.0, 0.0)

    def __post_init__(self) -> None:
        _nonblank(self.scenario_id, "scenario_id")
        _nonblank(self.start_node, "start_node")
        _nonblank(self.start_previous_node, "start_previous_node")
        if self.start_node == self.start_previous_node:
            raise ValueError("start_previous_node must differ from start_node")
        _finite(self.start_yaw_deg, "start_yaw_deg")
        if not isinstance(self.spawn, Mapping):
            raise ValueError("spawn must be an object")
        if set(self.spawn) != {"x", "y", "z", "yaw_deg"}:
            raise ValueError("spawn must contain exactly x, y, z, yaw_deg")
        for key in ("x", "y", "z", "yaw_deg"):
            _finite(self.spawn[key], f"spawn.{key}")
        object.__setattr__(
            self,
            "spawn",
            MappingProxyType({key: float(self.spawn[key]) for key in ("x", "y", "z", "yaw_deg")}),
        )
        if (self.target_bay, self.target_slot_node) not in SUPPORTED_TARGETS:
            # Dynamically bridged bays register after this module was
            # imported (SUPPORTED_TARGETS is an import-time snapshot). Fall
            # back to the live registry so a bridged dynamic pair stays
            # identity-checked against a registered entity — never free-form.
            try:
                live = bay_entity(self.target_bay)
            except KeyError:
                live = None
            if live is None or live.slot_node_id != self.target_slot_node:
                raise ValueError(
                    "unsupported target pair "
                    f"{self.target_bay!r}/{self.target_slot_node!r}; registered "
                    f"pairs are {sorted(SUPPORTED_TARGETS)}"
                )
        if self.parked_obstacle_bay is not None:
            if self.parked_obstacle_bay not in REGISTERED_BAY_IDS:
                raise ValueError(
                    "parked_obstacle_bay must be a registered bay "
                    f"{sorted(REGISTERED_BAY_IDS)} or empty/None; got "
                    f"{self.parked_obstacle_bay!r}"
                )
            if self.parked_obstacle_bay == self.target_bay:
                raise ValueError(
                    "parked_obstacle_bay must differ from the target bay; "
                    f"got {self.parked_obstacle_bay!r}"
                )
        offset = _obstacle_offset(self.parked_obstacle_offset_m)
        object.__setattr__(self, "parked_obstacle_offset_m", offset)
        if offset != (0.0, 0.0) and self.parked_obstacle_bay is None:
            raise ValueError(
                "parked_obstacle_offset_m requires a configured parked_obstacle_bay"
            )
        if self.parked_obstacle_bay is not None:
            entity = bay_entity(self.parked_obstacle_bay)
            outside = [
                (round(x, 6), round(y, 6))
                for x, y in parked_obstacle_footprint_corners(
                    self.parked_obstacle_bay, offset
                )
                if not point_in_polygon(x, y, entity.polygon)
            ]
            if outside:
                raise ValueError(
                    "parked_obstacle_offset_m places the Charger footprint "
                    f"outside {self.parked_obstacle_bay}: {outside}"
                )
        _nonblank(self.instruction, "instruction")
        object.__setattr__(
            self,
            "expected_navigable_approach",
            _string_tuple(self.expected_navigable_approach, "expected_navigable_approach"),
        )
        object.__setattr__(
            self,
            "success_conditions",
            _string_tuple(self.success_conditions, "success_conditions"),
        )
        if not isinstance(self.description, str):
            raise ValueError("description must be a string")

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            "scenario_id": self.scenario_id,
            "description": self.description,
            "start_node": self.start_node,
            "start_previous_node": self.start_previous_node,
            "start_yaw_deg": self.start_yaw_deg,
            "spawn": dict(self.spawn),
            "target_bay": self.target_bay,
            "target_slot_node": self.target_slot_node,
            "parked_obstacle_bay": self.parked_obstacle_bay,
            "instruction": self.instruction,
            "expected_navigable_approach": list(self.expected_navigable_approach),
            "success_conditions": list(self.success_conditions),
        }
        # Keep the legacy payload byte-identical for scenarios that do not use
        # an explicit obstacle placement.
        if self.parked_obstacle_offset_m != (0.0, 0.0):
            payload["parked_obstacle_offset_m"] = list(
                self.parked_obstacle_offset_m
            )
        return payload

    @classmethod
    def from_dict(cls, value: object) -> "ParkingScenario":
        if not isinstance(value, Mapping):
            raise ValueError("scenario must be an object")
        required = {
            "scenario_id",
            "start_node",
            "start_previous_node",
            "start_yaw_deg",
            "spawn",
            "target_bay",
            "target_slot_node",
            "parked_obstacle_bay",
            "instruction",
            "expected_navigable_approach",
            "success_conditions",
        }
        missing = required - set(value)
        extra = set(value) - required - {"description", "parked_obstacle_offset_m"}
        if missing:
            raise ValueError(f"scenario is missing fields: {sorted(missing)}")
        if extra:
            raise ValueError(f"scenario has unsupported fields: {sorted(extra)}")
        return cls(
            scenario_id=value["scenario_id"],
            start_node=value["start_node"],
            start_previous_node=value["start_previous_node"],
            start_yaw_deg=value["start_yaw_deg"],
            spawn=value["spawn"],
            target_bay=value["target_bay"],
            target_slot_node=value["target_slot_node"],
            parked_obstacle_bay=_optional_string(value["parked_obstacle_bay"], "parked_obstacle_bay"),
            instruction=value["instruction"],
            expected_navigable_approach=value["expected_navigable_approach"],
            success_conditions=value["success_conditions"],
            description=value.get("description", ""),
            parked_obstacle_offset_m=value.get(
                "parked_obstacle_offset_m", (0.0, 0.0)
            ),
        )

    @classmethod
    def from_path(cls, path: str | Path) -> "ParkingScenario":
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(payload)

    @property
    def config_hash(self) -> str:
        return scenario_config_hash(self.to_dict())


def scenario_config_hash(scenario: Mapping[str, Any]) -> str:
    canonical = json.dumps(scenario, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def load_scenario_manifest(path: str | Path) -> tuple[ParkingScenario, ...]:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping):
        raise ValueError("scenario manifest must be an object")
    if payload.get("schema") != SCENARIO_SCHEMA:
        raise ValueError(f"unsupported scenario manifest schema {payload.get('schema')!r}")
    raw = payload.get("scenarios")
    if not isinstance(raw, list) or not 4 <= len(raw) <= 6:
        raise ValueError("scenario manifest must contain 4 to 6 scenarios")
    scenarios = tuple(ParkingScenario.from_dict(item) for item in raw)
    ids = [scenario.scenario_id for scenario in scenarios]
    if len(set(ids)) != len(ids):
        raise ValueError("scenario_id values must be unique")
    return scenarios
