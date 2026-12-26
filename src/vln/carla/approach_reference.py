"""Explicit approach-terminal reference contract.

An Approach endpoint answers two different geometric questions and they must
not be conflated:

* the **Alignment entry reference** (``AlignmentTarget.entry_xy``) - where the
  measured Entry/Alignment geometry begins;
* the **approach terminal reference** (``AlignmentTarget.approach_node_id``) -
  the scene node the executor actually stops against.

CAP-18.01C-01 proved that bay-11 violated this distinction: the pre-session
planner measured the endpoint against ``BAY11_ARC_START_XY`` (the Alignment
entry point) while the executor measured it against the ``bay11_turn`` graph
node 5.26 m away. The planner therefore accepted endpoints the executor could
never reach.

This module is the single resolver used by candidate generation, feasibility
filtering, selection and the execution boundary. It never falls back to
``entry_xy``: a missing, malformed, unknown or conflicting approach node is a
hard refusal with a stable reason code.

Reference sources, in order:

1. the measured parking graph node (``approach_node_id`` looked up in
   :data:`vln.carla.underground_carpark_parking.UNDERGROUND_CARPARK_PARKING_NODES`);
2. a measured derived mouth node (``<slot>_mouth``) that carries its own
   explicit ``approach_node_xy`` on the target.

An explicit ``approach_node_xy`` on a *registered* node is cross-checked
against the graph; a disagreement is a conflict, never a silent override.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Optional

from vln.carla.target_approach import approach_node_for_slot
from vln.carla.underground_carpark_parking import (
    UNDERGROUND_CARPARK_PARKING_NODES,
)

__all__ = [
    "APPROACH_NODE_MOUTH_SUFFIX",
    "APPROACH_NODE_ID_MISSING",
    "APPROACH_NODE_ID_INVALID",
    "APPROACH_NODE_UNKNOWN",
    "APPROACH_NODE_CONFLICT",
    "ApproachReferenceError",
    "ApproachTerminalReference",
    "resolve_approach_terminal_reference",
]

APPROACH_NODE_ID_MISSING = "approach_node_id_missing"
APPROACH_NODE_ID_INVALID = "approach_node_id_invalid"
APPROACH_NODE_UNKNOWN = "approach_node_unknown"
APPROACH_NODE_CONFLICT = "approach_node_conflict"

#: Suffix of the derived measured mouth node used by
#: :func:`vln.carla.target_entry_geometry.build_alignment_target`.
APPROACH_NODE_MOUTH_SUFFIX = "_mouth"

_COORDINATE_EPSILON_M = 1e-6


class ApproachReferenceError(ValueError):
    """The target has no usable, unambiguous approach-terminal reference."""

    def __init__(self, code: str, reason: str) -> None:
        if type(code) is not str or not code.strip():
            raise ValueError("code must be a non-blank str")
        if type(reason) is not str or not reason.strip():
            raise ValueError("reason must be a non-blank str")
        self.code = code
        self.reason = reason
        super().__init__(f"{code}: {reason}")


@dataclass(frozen=True)
class ApproachTerminalReference:
    """The resolved node an Approach endpoint is measured against.

    Two measured geometries are kept apart:

    * ``approach_node_xy`` is the parking-graph node identity the executor
      route ends at (``park_entry`` / ``bay11_turn``).
    * ``terminal_xy`` is the centre of the staging area the Approach stage may
      actually stop in. For a full parking handoff it is the target's measured
      Alignment staging reference, not the graph node. For bay-11 the node is
      the Entry arc exit 5.26 m past the staging line; using it as the terminal
      area made every Alignment-receivable endpoint unreachable.
    """

    approach_node_id: str
    approach_node_xy: tuple[float, float]
    entry_xy: tuple[float, float]
    slot_node_id: str
    source: str
    terminal_xy: Optional[tuple[float, float]] = None
    terminal_source: str = ""

    def __post_init__(self) -> None:
        for name in ("approach_node_id", "slot_node_id", "source"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank str")
        for name in ("approach_node_xy", "entry_xy"):
            point = getattr(self, name)
            if not isinstance(point, (tuple, list)) or len(point) != 2:
                raise ValueError(f"{name} must be an (x, y) pair")
            for value in point:
                if type(value) not in (int, float):
                    raise ValueError(f"{name} must contain numbers")
                if not math.isfinite(float(value)):
                    raise ValueError(f"{name} must be finite")
            object.__setattr__(self, name, (float(point[0]), float(point[1])))
        if self.terminal_xy is not None:
            point = self.terminal_xy
            if not isinstance(point, (tuple, list)) or len(point) != 2:
                raise ValueError("terminal_xy must be an (x, y) pair")
            if any(
                type(value) not in (int, float)
                or not math.isfinite(float(value))
                for value in point
            ):
                raise ValueError("terminal_xy must contain finite numbers")
            object.__setattr__(
                self, "terminal_xy", (float(point[0]), float(point[1]))
            )
        if not self.terminal_source.strip():
            if self.terminal_xy is not None and self.terminal_xy != self.approach_node_xy:
                raise ValueError(
                    "a terminal point that differs from the graph node needs a "
                    "measured terminal_source"
                )
            object.__setattr__(self, "terminal_source", self.source)

    @property
    def terminal_point(self) -> tuple[float, float]:
        return self.approach_node_xy if self.terminal_xy is None else self.terminal_xy

    def distance_to(self, x: float, y: float) -> float:
        point = self.terminal_point
        return math.hypot(float(x) - point[0], float(y) - point[1])

    def to_metadata(self) -> dict:
        return {
            "approach_node_id": self.approach_node_id,
            "approach_node_xy": [
                round(self.approach_node_xy[0], 6),
                round(self.approach_node_xy[1], 6),
            ],
            "terminal_xy": [
                round(self.terminal_point[0], 6),
                round(self.terminal_point[1], 6),
            ],
            "terminal_source": self.terminal_source,
            "entry_xy": [
                round(self.entry_xy[0], 6),
                round(self.entry_xy[1], 6),
            ],
            "slot_node_id": self.slot_node_id,
            "source": self.source,
        }


def _finite_pair(value: object, name: str) -> tuple[float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise ApproachReferenceError(
            APPROACH_NODE_ID_INVALID, f"{name} must be an (x, y) pair"
        )
    for item in value:
        if type(item) not in (int, float) or not math.isfinite(float(item)):
            raise ApproachReferenceError(
                APPROACH_NODE_ID_INVALID, f"{name} must contain finite numbers"
            )
    return (float(value[0]), float(value[1]))


def _registered_slot_approach_node(slot_node_id: str) -> Optional[str]:
    try:
        return approach_node_for_slot(slot_node_id)
    except (KeyError, ValueError):
        return None


def _resolve_terminal_point(
    target: object,
    node_xy: tuple[float, float],
    node_source: str,
) -> tuple[tuple[float, float], str]:
    """Resolve the measured staging area centre without falling back sideways.

    ``approach_terminal_xy`` is an explicit measured point owned by the target.
    When it is absent the legacy graph node remains the terminal area; a target
    never inherits another target's region.
    """

    explicit_raw = getattr(target, "approach_terminal_xy", None)
    if explicit_raw is None:
        return node_xy, node_source
    explicit = _finite_pair(explicit_raw, "approach_terminal_xy")
    region_contains = getattr(target, "region_contains", None)
    if callable(region_contains) and not region_contains(*explicit):
        raise ApproachReferenceError(
            APPROACH_NODE_CONFLICT,
            f"approach terminal {explicit} is outside the target's measured "
            "alignment region",
        )
    entry_xy = _finite_pair(getattr(target, "entry_xy", None), "entry_xy")
    heading = getattr(target, "reference_heading_rad", None)
    if type(heading) in (int, float) and math.isfinite(float(heading)):
        forward = (math.cos(float(heading)), math.sin(float(heading)))
        before_entry_m = (
            (entry_xy[0] - explicit[0]) * forward[0]
            + (entry_xy[1] - explicit[1]) * forward[1]
        )
        if before_entry_m <= 0.0:
            raise ApproachReferenceError(
                APPROACH_NODE_CONFLICT,
                f"approach terminal {explicit} is not before Entry along the "
                "target heading",
            )
    return explicit, (
        "AlignmentTarget.approach_terminal_xy:measured_staging_reference"
    )


def resolve_approach_terminal_reference(
    target: object,
    *,
    registry: Optional[Mapping[str, object]] = None,
) -> ApproachTerminalReference:
    """Resolve and validate the terminal reference of an Alignment target.

    Raises :class:`ApproachReferenceError` with ``code`` in
    ``{approach_node_id_missing, approach_node_id_invalid,
    approach_node_unknown, approach_node_conflict}``. It never substitutes
    ``entry_xy`` for a missing node.
    """

    node_id = getattr(target, "approach_node_id", None)
    if node_id is None:
        raise ApproachReferenceError(
            APPROACH_NODE_ID_MISSING,
            "target does not declare an approach_node_id",
        )
    if type(node_id) is not str:
        raise ApproachReferenceError(
            APPROACH_NODE_ID_INVALID,
            f"approach_node_id must be a str, got {type(node_id).__name__}",
        )
    if not node_id.strip():
        raise ApproachReferenceError(
            APPROACH_NODE_ID_MISSING, "approach_node_id is blank"
        )

    slot_node_id = getattr(target, "slot_node_id", None)
    if type(slot_node_id) is not str or not slot_node_id.strip():
        raise ApproachReferenceError(
            APPROACH_NODE_CONFLICT,
            "the target has no slot identity to validate the approach node",
        )

    entry_xy_raw = getattr(target, "entry_xy", None)
    entry_xy = _finite_pair(entry_xy_raw, "entry_xy")

    explicit_raw = getattr(target, "approach_node_xy", None)
    explicit_xy = (
        None
        if explicit_raw is None
        else _finite_pair(explicit_raw, "approach_node_xy")
    )

    nodes = (
        UNDERGROUND_CARPARK_PARKING_NODES
        if registry is None
        else registry
    )
    node = nodes.get(node_id)
    if node is not None:
        node_xy = (float(node.x), float(node.y))
        if explicit_xy is not None and (
            math.hypot(
                explicit_xy[0] - node_xy[0], explicit_xy[1] - node_xy[1]
            )
            > _COORDINATE_EPSILON_M
        ):
            raise ApproachReferenceError(
                APPROACH_NODE_CONFLICT,
                f"target approach_node_xy {explicit_xy} disagrees with the "
                f"registered node {node_id!r} at {node_xy}",
            )
        expected = _registered_slot_approach_node(slot_node_id)
        if expected is not None and expected != node_id:
            raise ApproachReferenceError(
                APPROACH_NODE_CONFLICT,
                f"approach node {node_id!r} does not match the registered "
                f"approach node {expected!r} for slot {slot_node_id!r}",
            )
        terminal_xy, terminal_source = _resolve_terminal_point(
            target,
            node_xy,
            "vln.carla.underground_carpark_parking."
            "UNDERGROUND_CARPARK_PARKING_NODES",
        )
        return ApproachTerminalReference(
            approach_node_id=node_id,
            approach_node_xy=node_xy,
            entry_xy=entry_xy,
            slot_node_id=slot_node_id,
            source=(
                "vln.carla.underground_carpark_parking."
                "UNDERGROUND_CARPARK_PARKING_NODES"
            ),
            terminal_xy=terminal_xy,
            terminal_source=terminal_source,
        )

    derived_id = f"{slot_node_id}{APPROACH_NODE_MOUTH_SUFFIX}"
    if node_id != derived_id or explicit_xy is None:
        raise ApproachReferenceError(
            APPROACH_NODE_UNKNOWN,
            f"approach node {node_id!r} is not a registered scene node and "
            "carries no measured approach_node_xy",
        )

    terminal_xy, terminal_source = _resolve_terminal_point(
        target, explicit_xy, "AlignmentTarget.approach_node_xy:measured_derived_mouth"
    )
    return ApproachTerminalReference(
        approach_node_id=node_id,
        approach_node_xy=explicit_xy,
        entry_xy=entry_xy,
        slot_node_id=slot_node_id,
        source="AlignmentTarget.approach_node_xy:measured_derived_mouth",
        terminal_xy=terminal_xy,
        terminal_source=terminal_source,
    )