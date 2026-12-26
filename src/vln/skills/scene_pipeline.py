"""Scene evidence -> derived target inventory -> Skill Graph composition.

This is the production glue between the measured-scene readers and the Skill
Framework. It adds no runtime and no planner:

* :func:`scene_evidence_from_slot_candidate` adapts an existing measured
  :class:`~vln.carla.target_slot_geometry.TargetSlotGeometryCandidate`;
* :func:`derive_scene_target_bundle` calls
  :func:`vln.carla.scene_target_geometry.derive_scene_targets`, selects one
  derivable slot, and converts it into the standard ``ApproachScene``;
* :func:`scene_facts_from_inventory` turns the derived inventory into the
  composer's :class:`~vln.skills.composer.SceneFacts` (geometry completeness,
  Entry ambiguity, obstacle/unknown counts, direct-entry decision);
* :func:`plan_scene_skill_graph` is the one-call production entry: evidence in,
  composed graph out.

The connector stage is *not* inserted by this module. The composer decides from
the derived facts whether a connector is needed at all, and which registered
connector planner (obstacle-aware topology / kinodynamic / analytic) fits.
A graph that passes validation still has no motion authorization: every motion
node remains delegated to Agent-Kernel ``parking.move``.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional

from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchInputs,
)
from vln.carla.runtime_occupancy import (
    RuntimeOccupancySnapshot,
    occupancy_for_footprint,
)
from vln.carla.scene_approach_planning import ApproachScene
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_GEOMETRY_MEASURED,
    SLOT_GEOMETRY_UNVERIFIED,
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_OUTSIDE,
    SLOT_OCCUPANCY_UNKNOWN,
    DerivedSlot,
    SceneBoundary,
    SceneTargetInventory,
    SceneWheelStop,
    SlotDetectionConfig,
    build_slot_approach_scene,
    derive_scene_targets,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_OPEN,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    BoundarySpec,
)
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_VISUAL_UNVERIFIED as SLOT_VISUAL_UNVERIFIED,
    TargetSlotGeometryCandidate,
)

from .composer import (
    CompositionRequest,
    CompositionResult,
    ParkingTaskSpec,
    SceneFacts,
    SkillComposer,
    TaskConstraints,
    VehicleSnapshot,
)
from .planning import PlanningEvidence
from .registry import SkillRegistry

__all__ = [
    "MeasuredTargetEvidence",
    "RuntimeObservationEvidence",
    "SceneEvidence",
    "SceneGraphResult",
    "SceneTargetBundle",
    "compose_scene_graph",
    "derive_scene_target_bundle",
    "plan_scene_skill_graph",
    "scene_evidence_from_slot_candidate",
    "scene_facts_from_inventory",
]

_SLOT_BOUNDARY_KIND = {
    BOUNDARY_PAINTED_LINE: BOUNDARY_PAINTED,
    BOUNDARY_STRUCTURAL_WALL: BOUNDARY_COLLISION,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM: BOUNDARY_COLLISION,
    SLOT_VISUAL_UNVERIFIED: BOUNDARY_VISUAL_UNVERIFIED,
}
_READY_GEOMETRY = (SLOT_GEOMETRY_MEASURED, SLOT_GEOMETRY_UNVERIFIED)


@dataclass(frozen=True)
class SceneEvidence:
    """Measured parking-row evidence in the generic boundary vocabulary."""

    boundaries: tuple[SceneBoundary, ...]
    wheel_stops: tuple[SceneWheelStop, ...] = ()
    source: str = "measured_scene_evidence"

    def __post_init__(self) -> None:
        if not self.boundaries:
            raise ValueError("scene evidence needs at least one boundary")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("evidence source must be non-blank")


def scene_evidence_from_slot_candidate(
    candidate: TargetSlotGeometryCandidate,
) -> SceneEvidence:
    """Adapt the existing measured slot record into generic scene evidence."""

    if not isinstance(candidate, TargetSlotGeometryCandidate):
        raise TypeError("candidate must be a TargetSlotGeometryCandidate")
    boundaries = tuple(
        SceneBoundary(
            edge_id=str(segment.edge_id),
            start=(
                float(segment.start[0]),
                float(segment.start[1]),
            ),
            end=(float(segment.end[0]), float(segment.end[1])),
            kind=_SLOT_BOUNDARY_KIND.get(str(segment.source), BOUNDARY_UNKNOWN),
            source=str(segment.source),
        )
        for segment in candidate.boundary_segments
    )
    wheel_stops = tuple(
        SceneWheelStop(
            stop_id=str(stop.actor_id),
            center=(float(stop.center[0]), float(stop.center[1])),
            start=(
                float(stop.segment_start[0]),
                float(stop.segment_start[1]),
            ),
            end=(float(stop.segment_end[0]), float(stop.segment_end[1])),
        )
        for stop in candidate.wheel_stops
    )
    return SceneEvidence(
        boundaries=boundaries,
        wheel_stops=wheel_stops,
        source=f"vln.carla.target_slot_geometry:{candidate.slot_id}",
    )


@dataclass(frozen=True)
class MeasuredTargetEvidence:
    """Production measured target geometry used as scene evidence.

    The live runner resolves the bound target through the measured-geometry
    table *before* any occupancy grid exists. That record already carries the
    measured bay polygon, Entry point and staging region, so it is used as a
    one-slot inventory instead of re-detecting dividers from a grid that has
    not been measured yet.
    """

    target: Any
    obstacle_count: int = 0
    unknown_cell_count: int = 0
    occupancy_grid_available: bool = False
    boundary_kind: str = BOUNDARY_PAINTED
    #: Offline/test callers keep these defaults for measured fixtures. Every
    #: production descriptor path must pass the descriptor's real state; see
    #: ``ParkingTargetDescriptor.geometry_production_ready``.
    boundary_unverified: bool = False
    geometry_production_ready: bool = True
    boundary_semantics: tuple[Any, ...] = ()
    source: str = "measured_alignment_target"

    def __post_init__(self) -> None:
        for attribute in (
            "bay_polygon",
            "bay_center",
            "reference_heading_rad",
            "entry_xy",
            "reference_xy",
            "standoff_m",
        ):
            if not hasattr(self.target, attribute):
                raise ValueError(
                    f"measured target is missing {attribute!r}"
                )
        if self.boundary_kind not in (
            BOUNDARY_COLLISION,
            BOUNDARY_PAINTED,
            BOUNDARY_VISUAL_UNVERIFIED,
            BOUNDARY_UNKNOWN,
            BOUNDARY_OPEN,
        ):
            raise ValueError(f"unknown boundary kind {self.boundary_kind!r}")
        for name in ("obstacle_count", "unknown_cell_count"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        for name in ("boundary_unverified", "geometry_production_ready"):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a bool")
        if type(self.boundary_semantics) is not tuple:
            raise ValueError("boundary_semantics must be a tuple")
        if type(self.boundary_semantics) is not tuple:
            raise ValueError("boundary_semantics must be a tuple")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("evidence source must be non-blank")


@dataclass(frozen=True)
class RuntimeObservationEvidence:
    """Runtime occupancy observed during the task layered on startup evidence.

    ``base`` keeps the measured target identity/geometry; ``snapshot`` carries
    the fresh grid and its observation provenance. The startup grid is never
    assumed for unobserved cells: the snapshot marks them ``UNKNOWN``.
    """

    base: SceneEvidence | MeasuredTargetEvidence
    snapshot: RuntimeOccupancySnapshot
    base_search_inputs: Optional[SearchInputs] = None
    bound_bay_id: Optional[str] = None
    bound_slot_node_id: Optional[str] = None

    def __post_init__(self) -> None:
        if not isinstance(self.base, (SceneEvidence, MeasuredTargetEvidence)):
            raise TypeError(
                "base must be SceneEvidence or MeasuredTargetEvidence"
            )
        if not isinstance(self.snapshot, RuntimeOccupancySnapshot):
            raise TypeError("snapshot must be a RuntimeOccupancySnapshot")
        if isinstance(self.base, SceneEvidence) and self.base_search_inputs is None:
            raise ValueError(
                "divider-based runtime evidence requires base_search_inputs"
            )


def _runtime_slot_occupancy(
    inputs: SearchInputs, slot: DerivedSlot
) -> str:
    cells = intersected_cells(
        inputs, slot.center_xy[0], slot.center_xy[1], slot.heading_rad
    )
    if cells is None:
        return SLOT_OCCUPANCY_OUTSIDE
    if any(status == STATUS_KNOWN for _, _, status in cells):
        return SLOT_OCCUPANCY_OCCUPIED
    if any(status == STATUS_UNKNOWN for _, _, status in cells):
        return SLOT_OCCUPANCY_UNKNOWN
    return SLOT_OCCUPANCY_CLEAR


def _grid_status_counts(grid: CellGrid) -> dict[str, int]:
    counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for status in grid.statuses:
        counts[status] += 1
    return counts


def _grid_digest(grid: CellGrid) -> str:
    return hashlib.sha256("".join(grid.statuses).encode("utf-8")).hexdigest()


def _conflict_bundle(
    scene_id: str,
    inventory: SceneTargetInventory,
    snapshot: RuntimeOccupancySnapshot,
    reason: str,
    *,
    obstacle_count: int = 0,
    extra_facts: Optional[Mapping[str, str]] = None,
) -> SceneTargetBundle:
    facts = SceneFacts(
        scene_id=scene_id,
        target_identity_verified=False,
        occupancy_grid_available=True,
        alignment_target_available=False,
        measured_bay_geometry_available=False,
        geometry_complete=False,
        geometry_production_ready=False,
        boundary_unverified=True,
        entry_direction_ambiguous=True,
        direct_entry_approach=False,
        obstacle_count=obstacle_count,
        unknown_cell_count=snapshot.counts()[STATUS_UNKNOWN],
        facts={
            "target_identity_conflict": "UNSATISFIED",
            "connector_scene_available": "UNSATISFIED",
            **dict(extra_facts or {}),
        },
    )
    metadata = snapshot.to_metadata()
    metadata["conflict"] = reason
    return SceneTargetBundle(
        scene_id=scene_id,
        inventory=inventory,
        facts=facts,
        slot=None,
        approach_scene=None,
        evidence_source="runtime_observation",
        runtime_observation=metadata,
        occupancy_grid=snapshot.cells,
    )


def _edge_midpoint(
    edge: tuple[tuple[float, float], tuple[float, float]]
) -> tuple[float, float]:
    return (
        0.5 * (edge[0][0] + edge[1][0]),
        0.5 * (edge[0][1] + edge[1][1]),
    )


def _measured_slot_from_target(evidence: MeasuredTargetEvidence) -> DerivedSlot:
    target = evidence.target
    polygon = tuple(
        (float(point[0]), float(point[1])) for point in target.bay_polygon
    )
    if len(polygon) < 4:
        raise ValueError("the measured bay polygon needs at least four points")
    center = (float(target.bay_center[0]), float(target.bay_center[1]))
    entry = (float(target.entry_xy[0]), float(target.entry_xy[1]))
    edges = tuple(
        (polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    )
    mouth_index = min(
        range(len(edges)),
        key=lambda index: math.dist(_edge_midpoint(edges[index]), entry),
    )
    back_index = (mouth_index + len(edges) // 2) % len(edges)
    mouth = edges[mouth_index]
    back = edges[back_index]
    mouth_mid = _edge_midpoint(mouth)
    back_mid = _edge_midpoint(back)
    depth = math.dist(mouth_mid, back_mid)
    if depth <= 0.0:
        raise ValueError("measured bay mouth and back edges coincide")
    heading = (
        (back_mid[0] - mouth_mid[0]) / depth,
        (back_mid[1] - mouth_mid[1]) / depth,
    )
    boundaries = tuple(
        BoundarySpec(
            edge_id=f"{evidence.source}:edge{index}",
            start=edge[0],
            end=edge[1],
            kind=evidence.boundary_kind,
            source=evidence.source,
        )
        for index, edge in enumerate(edges)
    )
    return DerivedSlot(
        slot_id=f"{target.bay_id}:{target.slot_node_id}",
        geometry_status=SLOT_GEOMETRY_MEASURED,
        occupancy_status=SLOT_OCCUPANCY_UNKNOWN,
        entry_status=SLOT_ENTRY_DERIVED,
        center_xy=center,
        heading_rad=math.atan2(heading[1], heading[0]),
        width_m=math.dist(mouth[0], mouth[1]),
        depth_m=depth,
        slot_polygon=polygon,
        mouth_segment=mouth,
        back_segment=back,
        boundary_segments=boundaries,
        wheel_stops=(),
        bay=None,
        entry_plan=None,
        entry_candidate=None,
        alignment_target=target,
        approach_endpoints=(),
        unresolved=("occupancy_status_not_measured",),
        evidence={
            "source": evidence.source,
            "target_id": getattr(target, "target_id", None),
            "bay_id": getattr(target, "bay_id", None),
            "slot_node_id": getattr(target, "slot_node_id", None),
            "entry_xy_m": [round(entry[0], 6), round(entry[1], 6)],
            "reference_xy_m": [
                round(float(target.reference_xy[0]), 6),
                round(float(target.reference_xy[1]), 6),
            ],
            "standoff_m": round(float(target.standoff_m), 6),
            "target_geometry_status": getattr(
                target, "geometry_status", "valid"
            ),
        },
    )


def _facts_from_measured_target(
    scene_id: str,
    evidence: MeasuredTargetEvidence,
    *,
    target_identity_verified: bool,
    extra_facts: Optional[Mapping[str, str]],
    runtime_snapshot: Optional[RuntimeOccupancySnapshot] = None,
    slot_occupancy: Optional[str] = None,
) -> SceneFacts:
    facts = dict(extra_facts or {})
    # A measured target has no derived ApproachScene, so a connector planner
    # cannot consume it; the live approach planner uses the binding instead.
    facts.setdefault("connector_scene_available", "UNSATISFIED")
    if runtime_snapshot is None:
        return SceneFacts(
            scene_id=scene_id,
            target_identity_verified=target_identity_verified,
            occupancy_grid_available=evidence.occupancy_grid_available,
            alignment_target_available=True,
            measured_bay_geometry_available=False,
            geometry_complete=True,
            geometry_production_ready=evidence.geometry_production_ready,
            boundary_unverified=evidence.boundary_unverified,
            entry_direction_ambiguous=False,
            direct_entry_approach=(
                evidence.obstacle_count == 0
                and evidence.unknown_cell_count == 0
            ),
            obstacle_count=evidence.obstacle_count,
            unknown_cell_count=evidence.unknown_cell_count,
            boundary_semantics=evidence.boundary_semantics,
            facts=facts,
        )
    counts = runtime_snapshot.counts()
    unknown_cells = counts[STATUS_UNKNOWN]
    known_cells = counts[STATUS_KNOWN]
    direct = (
        evidence.obstacle_count == 0
        and known_cells == 0
        and unknown_cells == 0
        and slot_occupancy == SLOT_OCCUPANCY_CLEAR
    )
    return SceneFacts(
        scene_id=scene_id,
        target_identity_verified=target_identity_verified,
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=False,
        geometry_complete=True,
        geometry_production_ready=evidence.geometry_production_ready,
        boundary_unverified=evidence.boundary_unverified,
        entry_direction_ambiguous=False,
        direct_entry_approach=direct,
        obstacle_count=evidence.obstacle_count,
        unknown_cell_count=unknown_cells,
        boundary_semantics=evidence.boundary_semantics,
        facts=facts,
    )


@dataclass(frozen=True)
class SceneTargetBundle:
    """Derived inventory, composer facts and the selected planning scene."""

    scene_id: str
    inventory: SceneTargetInventory
    facts: SceneFacts
    slot: Optional[DerivedSlot]
    approach_scene: Optional[ApproachScene]
    evidence_source: str
    runtime_observation: Optional[Mapping[str, Any]] = None
    #: The actual measured cell states. The observation metadata is a summary;
    #: a change check needs the grid itself to compare cell by cell.
    occupancy_grid: Optional[CellGrid] = None

    def session_context(self) -> dict:
        """Runtime context entries the composed graph binds against.

        ``scene.approach_scene`` feeds the approach/connector nodes; the
        inventory, selected target, bay geometry and occupancy inputs are
        exposed so the geometry node and any downstream planner read the
        derived facts instead of a hand-built scene.
        """

        return {
            "scene": {
                "approach_scene": self.approach_scene,
                "target_inventory": self.inventory,
                "selected_target": self.slot,
                "bay_geometry": None if self.slot is None else self.slot.bay,
                "search_inputs": self.inventory.inputs,
                "runtime_observation": self.runtime_observation,
            }
        }

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skills.scene_target_bundle.v1",
            "scene_id": self.scene_id,
            "evidence_source": self.evidence_source,
            "inventory": self.inventory.to_metadata(include_slots=False),
            "selected_slot_id": None if self.slot is None else self.slot.slot_id,
            "selected_slot": (
                None if self.slot is None else self.slot.to_metadata(False)
            ),
            "facts": {
                "target_identity_verified": self.facts.target_identity_verified,
                "geometry_complete": self.facts.geometry_complete,
                "geometry_production_ready": self.facts.geometry_production_ready,
                "alignment_target_available": self.facts.alignment_target_available,
                "boundary_unverified": self.facts.boundary_unverified,
                "entry_direction_ambiguous": self.facts.entry_direction_ambiguous,
                "direct_entry_approach": self.facts.direct_entry_approach,
                "connector_required": self.facts.connector_required(),
                "obstacle_count": self.facts.obstacle_count,
                "unknown_cell_count": self.facts.unknown_cell_count,
                "aisle_width_m": self.facts.aisle_width_m,
            },
            "approach_scene": (
                None
                if self.approach_scene is None
                else self.approach_scene.to_metadata()
            ),
            "runtime_observation": (
                None
                if self.runtime_observation is None
                else dict(self.runtime_observation)
            ),
            "occupancy": (
                None
                if self.occupancy_grid is None
                else {
                    "grid": self.occupancy_grid.to_metadata(),
                    "status_counts": _grid_status_counts(self.occupancy_grid),
                    "status_digest": _grid_digest(self.occupancy_grid),
                }
            ),
        }


def _select_slot(
    inventory: SceneTargetInventory, preferred_slot_id: Optional[str]
) -> Optional[DerivedSlot]:
    if preferred_slot_id is not None:
        return inventory.slot(preferred_slot_id)
    candidates = [
        item
        for item in inventory.slots
        if item.geometry_status in _READY_GEOMETRY
        and item.entry_status == SLOT_ENTRY_DERIVED
        and item.occupancy_status == SLOT_OCCUPANCY_CLEAR
    ]
    if not candidates:
        return None
    return min(
        candidates,
        key=lambda item: (
            0 if item.geometry_status == SLOT_GEOMETRY_MEASURED else 1,
            item.slot_id,
        ),
    )


def scene_facts_from_inventory(
    inventory: SceneTargetInventory,
    slot: Optional[DerivedSlot],
    *,
    target_identity_verified: bool,
    aisle_width_m: Optional[float] = None,
    extra_facts: Optional[Mapping[str, str]] = None,
) -> SceneFacts:
    """Composer facts derived from the inventory; no default geometry is filled."""

    inputs = inventory.inputs
    statuses = () if inputs is None else inputs.cells.statuses
    unknown_cells = sum(1 for status in statuses if status == "UNKNOWN")
    obstacles = (
        ()
        if inputs is None
        else getattr(inputs.w6, "known_obstacles", ())
    )
    extra = dict(extra_facts or {})
    if slot is None:
        return SceneFacts(
            scene_id=inventory.scene_id,
            target_identity_verified=target_identity_verified,
            occupancy_grid_available=bool(statuses),
            alignment_target_available=False,
            measured_bay_geometry_available=bool(inventory.measured_slots),
            geometry_complete=False,
            geometry_production_ready=False,
            boundary_unverified=True,
            entry_direction_ambiguous=True,
            direct_entry_approach=False,
            obstacle_count=len(obstacles),
            unknown_cell_count=unknown_cells,
            aisle_width_m=aisle_width_m,
            facts=extra,
        )
    entry_ready = slot.entry_status == SLOT_ENTRY_DERIVED
    production_ready = (
        slot.production_geometry
        and slot.entry_candidate is not None
        and slot.entry_candidate.geometry_status == "production_route"
    )
    return SceneFacts(
        scene_id=inventory.scene_id,
        target_identity_verified=target_identity_verified,
        occupancy_grid_available=bool(statuses),
        alignment_target_available=slot.alignment_target is not None,
        measured_bay_geometry_available=bool(inventory.measured_slots),
        geometry_complete=entry_ready and slot.geometry_status in _READY_GEOMETRY,
        geometry_production_ready=production_ready,
        boundary_unverified=not slot.production_geometry,
        entry_direction_ambiguous=not entry_ready,
        direct_entry_approach=(
            len(obstacles) == 0
            and unknown_cells == 0
            and slot.occupancy_status == SLOT_OCCUPANCY_CLEAR
        ),
        obstacle_count=len(obstacles),
        unknown_cell_count=unknown_cells,
        aisle_width_m=aisle_width_m,
        facts=extra,
    )


def derive_scene_target_bundle(
    scene_id: str,
    evidence: SceneEvidence | MeasuredTargetEvidence | RuntimeObservationEvidence,
    inputs: Optional[SearchInputs] = None,
    *,
    preferred_slot_id: Optional[str] = None,
    target_identity_verified: bool = False,
    config: Optional[SlotDetectionConfig] = None,
    aisle_width_m: Optional[float] = None,
    extra_facts: Optional[Mapping[str, str]] = None,
) -> SceneTargetBundle:
    """Derive the inventory, select one slot and build its ``ApproachScene``.

    ``SceneEvidence`` requires a measured occupancy grid. A
    ``MeasuredTargetEvidence`` is the production path used before the live
    occupancy grid exists; it yields a one-slot inventory from the measured
    target polygon and Entry/staging record.
    """

    if isinstance(evidence, RuntimeObservationEvidence):
        return _derive_from_runtime_observation(
            scene_id,
            evidence,
            preferred_slot_id=preferred_slot_id,
            target_identity_verified=target_identity_verified,
            config=config,
            aisle_width_m=aisle_width_m,
            extra_facts=extra_facts,
        )
    if isinstance(evidence, MeasuredTargetEvidence):
        slot = _measured_slot_from_target(evidence)
        inventory = SceneTargetInventory(
            scene_id=scene_id,
            inputs=None,
            config=config or SlotDetectionConfig(),
            slots=(slot,),
            detection={
                "source": evidence.source,
                "slot_count": 1,
                "slot_ids": [slot.slot_id],
            },
        )
        facts = _facts_from_measured_target(
            scene_id,
            evidence,
            target_identity_verified=target_identity_verified,
            extra_facts=extra_facts,
        )
        return SceneTargetBundle(
            scene_id=scene_id,
            inventory=inventory,
            facts=facts,
            slot=slot,
            approach_scene=None,
            evidence_source=evidence.source,
        )
    if not isinstance(evidence, SceneEvidence):
        raise TypeError(
            "evidence must be SceneEvidence, MeasuredTargetEvidence or "
            "RuntimeObservationEvidence"
        )
    if inputs is None:
        raise ValueError(
            "divider-based scene evidence requires the measured occupancy grid"
        )
    inventory = derive_scene_targets(
        scene_id,
        evidence.boundaries,
        evidence.wheel_stops,
        inputs,
        config=config,
    )
    slot = _select_slot(inventory, preferred_slot_id)
    facts = scene_facts_from_inventory(
        inventory,
        slot,
        target_identity_verified=target_identity_verified,
        aisle_width_m=aisle_width_m,
        extra_facts=extra_facts,
    )
    approach_scene: Optional[ApproachScene] = None
    if slot is not None and slot.alignment_target is not None:
        approach_scene = build_slot_approach_scene(inventory, slot.slot_id)
    facts = replace(
        facts,
        facts={
            **dict(facts.facts),
            "connector_scene_available": (
                "SATISFIED" if approach_scene is not None else "UNSATISFIED"
            ),
        },
    )
    return SceneTargetBundle(
        scene_id=scene_id,
        inventory=inventory,
        facts=facts,
        slot=slot,
        approach_scene=approach_scene,
        evidence_source=evidence.source,
        occupancy_grid=inputs.cells,
    )


def _derive_from_runtime_observation(
    scene_id: str,
    evidence: RuntimeObservationEvidence,
    *,
    preferred_slot_id: Optional[str],
    target_identity_verified: bool,
    config: Optional[SlotDetectionConfig],
    aisle_width_m: Optional[float],
    extra_facts: Optional[Mapping[str, str]],
) -> SceneTargetBundle:
    base = evidence.base
    snapshot = evidence.snapshot
    if isinstance(base, MeasuredTargetEvidence):
        target = base.target
        conflict: Optional[str] = None
        if evidence.bound_bay_id is not None and str(
            getattr(target, "bay_id", "")
        ) != str(evidence.bound_bay_id):
            conflict = "bound_bay_id_mismatch"
        elif evidence.bound_slot_node_id is not None and str(
            getattr(target, "slot_node_id", "")
        ) != str(evidence.bound_slot_node_id):
            conflict = "bound_slot_node_id_mismatch"
        slot = _measured_slot_from_target(base)
        inventory = SceneTargetInventory(
            scene_id=scene_id,
            inputs=None,
            config=config or SlotDetectionConfig(),
            slots=(slot,),
            detection={
                "source": base.source,
                "slot_count": 1,
                "slot_ids": [slot.slot_id],
                "runtime_observation_run_id": snapshot.source_run_id,
            },
        )
        if conflict is not None:
            return _conflict_bundle(
                scene_id,
                inventory,
                snapshot,
                conflict,
                obstacle_count=base.obstacle_count,
                extra_facts=extra_facts,
            )
        occupancy: Optional[str] = None
        occupancy_detail: dict = {}
        if evidence.base_search_inputs is not None:
            runtime_inputs = snapshot.search_inputs(evidence.base_search_inputs)
            occupancy = _runtime_slot_occupancy(runtime_inputs, slot)
        else:
            occupancy, occupancy_detail = occupancy_for_footprint(
                snapshot,
                target.footprint,
                slot.center_xy[0],
                slot.center_xy[1],
                slot.heading_rad,
            )
        slot = replace(
            slot,
            occupancy_status=occupancy,
            evidence={
                **dict(slot.evidence),
                "occupancy_source": snapshot.source_run_id,
                "occupancy_observed_at_utc": snapshot.captured_at_utc,
                "occupancy_view_count": len(snapshot.views),
                "occupancy_detail": dict(occupancy_detail),
            },
        )
        facts = _facts_from_measured_target(
            scene_id,
            base,
            target_identity_verified=target_identity_verified,
            extra_facts=extra_facts,
            runtime_snapshot=snapshot,
            slot_occupancy=occupancy,
        )
        return SceneTargetBundle(
            scene_id=scene_id,
            inventory=inventory,
            facts=facts,
            slot=slot,
            approach_scene=None,
            evidence_source=base.source,
            runtime_observation=snapshot.to_metadata(),
            occupancy_grid=snapshot.cells,
        )

    runtime_inputs = snapshot.search_inputs(evidence.base_search_inputs)  # type: ignore[arg-type]
    try:
        bundle = derive_scene_target_bundle(
            scene_id,
            base,
            runtime_inputs,
            preferred_slot_id=preferred_slot_id,
            target_identity_verified=target_identity_verified,
            config=config,
            aisle_width_m=aisle_width_m,
            extra_facts=extra_facts,
        )
    except KeyError:
        fallback = derive_scene_target_bundle(
            scene_id,
            base,
            runtime_inputs,
            preferred_slot_id=None,
            target_identity_verified=target_identity_verified,
            config=config,
            aisle_width_m=aisle_width_m,
            extra_facts=extra_facts,
        )
        return _conflict_bundle(
            scene_id,
            fallback.inventory,
            snapshot,
            "bound_target_not_in_inventory",
            extra_facts=extra_facts,
        )
    return replace(
        bundle,
        evidence_source=f"{bundle.evidence_source}+runtime_observation",
        runtime_observation=snapshot.to_metadata(),
        occupancy_grid=runtime_inputs.cells,
    )


@dataclass(frozen=True)
class SceneGraphResult:
    bundle: SceneTargetBundle
    composition: CompositionResult

    @property
    def context(self) -> dict:
        return self.bundle.session_context()


def compose_scene_graph(
    bundle: SceneTargetBundle,
    registry: SkillRegistry,
    *,
    task: ParkingTaskSpec,
    constraints: Optional[TaskConstraints] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    planning: Optional[PlanningEvidence] = None,
    advisor: Optional[Any] = None,
) -> SceneGraphResult:
    """Compose the graph from the bundle's derived facts."""

    if not isinstance(bundle, SceneTargetBundle):
        raise TypeError("bundle must be a SceneTargetBundle")
    composition = SkillComposer().compose(
        CompositionRequest(
            task=task,
            scene=bundle.facts,
            constraints=constraints or TaskConstraints(),
            vehicle=vehicle or VehicleSnapshot(),
            planning=planning or PlanningEvidence(),
        ),
        registry,
        advisor=advisor,
    )
    return SceneGraphResult(bundle=bundle, composition=composition)


def plan_scene_skill_graph(
    scene_id: str,
    evidence: SceneEvidence | MeasuredTargetEvidence | RuntimeObservationEvidence,
    inputs: Optional[SearchInputs],
    registry: SkillRegistry,
    *,
    task: ParkingTaskSpec,
    constraints: Optional[TaskConstraints] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    preferred_slot_id: Optional[str] = None,
    target_identity_verified: bool = False,
    config: Optional[SlotDetectionConfig] = None,
    aisle_width_m: Optional[float] = None,
    extra_facts: Optional[Mapping[str, str]] = None,
    planning: Optional[PlanningEvidence] = None,
    advisor: Optional[Any] = None,
) -> SceneGraphResult:
    """One-call production entry: scene evidence -> inventory -> graph."""

    bundle = derive_scene_target_bundle(
        scene_id,
        evidence,
        inputs,
        preferred_slot_id=preferred_slot_id,
        target_identity_verified=target_identity_verified,
        config=config,
        aisle_width_m=aisle_width_m,
        extra_facts=extra_facts,
    )
    return compose_scene_graph(
        bundle,
        registry,
        task=task,
        constraints=constraints,
        vehicle=vehicle,
        planning=planning,
        advisor=advisor,
    )