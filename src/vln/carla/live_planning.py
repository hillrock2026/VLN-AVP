"""AB-03-03-04: current-session grounding/planning preflight helpers.

The functions here turn real objects that already exist in a live CARLA
session into the inputs the AB-03 grounding gate and the AB-02 joint planner
require:

* production bay identity <-> measured geometry candidate association;
* one combined live occupancy capture covering the approach corridor and the
  measured bays, with the ego footprint excluded (the ego is not an obstacle);
* a RuntimeSceneState whose occupancy coverage is exactly that grid;
* a thin joint-planner call.

No model is called here, no vehicle moves and no Kernel session is created.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.dynamic_hit_attribution import (
    ActorBox,
    DynamicIdentityEvidence,
    SemanticLidarIdentityProbe,
)

from vln.carla.candidate_bay_consistency import (
    assess_candidate_bay_consistency,
)
from vln.carla.north_corridor_inventory import collect_dynamic_actors
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_entities import (
    BAY_ENTITIES,
    BayEntity,
    polygon_area,
    polygon_intersection_area,
)
from vln.carla.runtime_floor_evidence import (
    RuntimeFloorMeasurement,
    build_floor_measurement_from_capture,
)
from vln.carla.runtime_occupancy import (
    CellEvidence,
    RuntimeOccupancySnapshot,
    snapshot_from_capture_result,
)
from vln.carla.runtime_scene_state import (
    FLOOR_EVIDENCE_MEASURED,
    FLOOR_EVIDENCE_UNKNOWN,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    associate_runtime_scene_state,
)
from vln.carla.scene_constraints import CANDIDATE_DISCOVERED
from vln.carla.scene_snapshot import (
    EgoState,
    collect_frame_anchored_ego,
)
from vln.carla.target_profiles import resolve_target_profile
from vln.carla.target_region_capture import (
    build_target_region_spec,
    capture_target_region,
)

__all__ = [
    "LiveBayIdentity",
    "LiveOccupancyCapture",
    "build_live_runtime_state",
    "capture_live_occupancy",
    "derive_live_bay_identities",
    "exclude_ego_footprint_cells",
    "probe_live_dynamic_identities",
    "qualified_identity_mappings",
]

#: Combined approach corridor + both measured bays. The production bays sit
#: inside this rectangle, so one grid can serve both runtime association and
#: the joint planner without a coverage-bounds mismatch.
DEFAULT_LIVE_REGION_POLYGON = (
    (-15.0, -24.5),
    (-1.0, -24.5),
    (-1.0, -5.0),
    (-15.0, -5.0),
)
DEFAULT_GROUND_TOP_M = 5.82
DEFAULT_BODY_BOTTOM_M = 5.90
DEFAULT_BODY_TOP_M = 7.40


@dataclass(frozen=True)
class LiveBayIdentity:
    """One production bay and the measured candidate it corresponds to."""

    bay_id: str
    slot_node_id: str
    candidate_key: Optional[str]
    candidate_status: Optional[str]
    overlap_ratio: Optional[float]
    center_delta_m: Optional[float]
    qualified: bool
    reasons: tuple[str, ...] = ()

    def to_dict(self) -> dict:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "candidate_key": self.candidate_key,
            "candidate_status": self.candidate_status,
            "overlap_ratio": self.overlap_ratio,
            "center_delta_m": self.center_delta_m,
            "qualified": self.qualified,
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class LiveOccupancyCapture:
    occupancy: RuntimeOccupancySnapshot
    grid: CellGrid
    frame_before: int
    frame_after: int
    captured_at_utc: str
    ego_excluded_cell_count: int
    original_status_counts: Mapping[str, int]
    spec_metadata: Mapping[str, Any]
    floor_measurement: Optional[RuntimeFloorMeasurement] = None
    identity_probe: Optional[DynamicIdentityEvidence] = None
    capture_cells: tuple[Mapping[str, Any], ...] = ()
    #: Frame-anchored ego recheck taken inside this capture's stable world
    #: frame (``frame_before == frame_after``). ``None`` when no recheck was
    #: attempted or the capture window was not stable.
    ego_recheck: Optional[EgoState] = None

    def to_dict(self) -> dict:
        counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
        for status in self.grid.statuses:
            counts[status] = counts.get(status, 0) + 1
        return {
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "captured_at_utc": self.captured_at_utc,
            "ego_excluded_cell_count": self.ego_excluded_cell_count,
            "original_status_counts": dict(self.original_status_counts),
            "status_counts": counts,
            "coverage_xy_m": list(self.grid.coverage_bounds),
            "spec": dict(self.spec_metadata),
            "floor_measurement": (
                None
                if self.floor_measurement is None
                else self.floor_measurement.to_summary()
            ),
            "dynamic_identity_probe": (
                None
                if self.identity_probe is None
                else self.identity_probe.to_metadata()
            ),
            "ego_recheck": (
                None if self.ego_recheck is None else self.ego_recheck.to_metadata()
            ),
            "cell_evidence_summary": {
                "record_count": len(self.occupancy.cell_evidence),
                "cause_counts": self.occupancy.cell_cause_counts(),
                "conflict_record_count": sum(
                    1 for item in self.occupancy.cell_evidence if item.conflict
                ),
            },
            "cell_evidence": [
                evidence.to_metadata()
                for evidence in self.occupancy.cell_evidence
            ],
            "note": (
                "live ray-cast capture; cells under the ego footprint are "
                "excluded because the ego is not an environment obstacle"
            ),
        }

    def evidence_metadata(self) -> dict:
        return self.occupancy.evidence_metadata()


def derive_live_bay_identities(
    constraints: Any,
    *,
    bays: Sequence[BayEntity] = BAY_ENTITIES,
    min_overlap_ratio: float = 0.30,
) -> tuple[LiveBayIdentity, ...]:
    """Associate each production bay with the unique executable candidate.

    The association requires geometry evidence (overlap with the production
    bay polygon) and exactly one ``DISCOVERED`` candidate. A ``PARTIAL``
    candidate cannot qualify a production identity; a bay with zero or several
    discovered overlaps stays unmapped.
    """

    results: list[LiveBayIdentity] = []
    for entity in bays:
        bay_area = polygon_area(entity.polygon)
        overlaps: list[tuple[float, Any]] = []
        if bay_area <= 0.0:
            results.append(
                LiveBayIdentity(
                    bay_id=entity.bay_id,
                    slot_node_id=entity.slot_node_id,
                    candidate_key=None,
                    candidate_status=None,
                    overlap_ratio=None,
                    center_delta_m=None,
                    qualified=False,
                    reasons=("PRODUCTION_BAY_POLYGON_DEGENERATE",),
                )
            )
            continue
        for candidate in constraints.candidates:
            overlap = polygon_intersection_area(
                candidate.polygon_xy_m, entity.polygon
            ) / bay_area
            if overlap >= min_overlap_ratio:
                overlaps.append((overlap, candidate))
        discovered = [
            (overlap, candidate)
            for overlap, candidate in overlaps
            if candidate.candidate_status == CANDIDATE_DISCOVERED
        ]
        if len(discovered) != 1:
            results.append(
                LiveBayIdentity(
                    bay_id=entity.bay_id,
                    slot_node_id=entity.slot_node_id,
                    candidate_key=None,
                    candidate_status=None,
                    overlap_ratio=None,
                    center_delta_m=None,
                    qualified=False,
                    reasons=(
                        "PRODUCTION_IDENTITY_NOT_MAPPED"
                        if not discovered
                        else "PRODUCTION_IDENTITY_AMBIGUOUS",
                        f"overlapping_candidates={len(overlaps)}",
                        f"discovered_candidates={len(discovered)}",
                    ),
                )
            )
            continue
        overlap, candidate = discovered[0]
        center_delta = math.dist(
            candidate.center_world_m[:2], entity.center
        )
        # Overlap alone can be satisfied by a candidate that spans an adjacent
        # bay: the shared area may be large while the candidate is centred
        # elsewhere. Require the measured candidate itself to sit inside the
        # declared bay before it can establish that bay's identity.
        consistency = assess_candidate_bay_consistency(
            candidate.polygon_xy_m, entity.polygon
        )
        if not consistency.centroid_inside_bay:
            results.append(
                LiveBayIdentity(
                    bay_id=entity.bay_id,
                    slot_node_id=entity.slot_node_id,
                    candidate_key=candidate.constraint_candidate_key,
                    candidate_status=candidate.candidate_status,
                    overlap_ratio=round(overlap, 6),
                    center_delta_m=round(center_delta, 6),
                    qualified=False,
                    reasons=(
                        "PRODUCTION_IDENTITY_GEOMETRY_INCONSISTENT",
                        f"overlap_ratio={overlap:.3f}",
                        "candidate_centroid_outside_bay",
                        f"center_delta_m={center_delta:.3f}",
                    ),
                )
            )
            continue
        results.append(
            LiveBayIdentity(
                bay_id=entity.bay_id,
                slot_node_id=entity.slot_node_id,
                candidate_key=candidate.constraint_candidate_key,
                candidate_status=candidate.candidate_status,
                overlap_ratio=round(overlap, 6),
                center_delta_m=round(center_delta, 6),
                qualified=True,
                reasons=(
                    f"overlap_ratio={overlap:.3f}",
                    f"candidate_status={candidate.candidate_status}",
                    f"center_delta_m={center_delta:.3f}",
                ),
            )
        )
    return tuple(results)


def qualified_identity_mappings(
    identities: Sequence[LiveBayIdentity],
) -> tuple[Any, ...]:
    """Build explicit ``ProductionIdentityMapping`` records for qualified bays."""

    from vln.carla.automatic_target_grounding import ProductionIdentityMapping

    mappings = []
    for identity in identities:
        if not identity.qualified or identity.candidate_key is None:
            continue
        mappings.append(
            ProductionIdentityMapping(
                constraint_candidate_key=identity.candidate_key,
                bay_id=identity.bay_id,
                slot_node_id=identity.slot_node_id,
                source=(
                    "live measured geometry association: production bay polygon "
                    "overlap with the unique DISCOVERED scene candidate"
                ),
                evidence_ref=(
                    f"vln.carla.live_planning:{identity.bay_id}:"
                    f"{identity.candidate_key}:"
                    f"overlap={identity.overlap_ratio}:"
                    f"center_delta_m={identity.center_delta_m}"
                ),
            )
        )
    return tuple(mappings)


def _point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    inside = False
    points = list(polygon)
    for index in range(len(points)):
        x1, y1 = points[index]
        x2, y2 = points[(index + 1) % len(points)]
        if (y1 > y) != (y2 > y):
            x_cross = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_cross:
                inside = not inside
    return inside


def _ego_footprint_polygon(
    x: float,
    y: float,
    yaw_rad: float,
    footprint: Any,
) -> tuple[tuple[float, float], ...]:
    half_length = float(footprint.half_length)
    half_width = float(footprint.half_width)
    cos_yaw = math.cos(yaw_rad)
    sin_yaw = math.sin(yaw_rad)
    corners = (
        (half_length, half_width),
        (half_length, -half_width),
        (-half_length, -half_width),
        (-half_length, half_width),
    )
    return tuple(
        (
            x + dx * cos_yaw - dy * sin_yaw,
            y + dx * sin_yaw + dy * cos_yaw,
        )
        for dx, dy in corners
    )


def exclude_ego_footprint_cells(
    grid: CellGrid,
    cell_evidence: Sequence[CellEvidence],
    *,
    ego_x: float,
    ego_y: float,
    ego_yaw_rad: float,
    footprint: Any,
    run_id: str,
    timestamp_utc: str,
    observation_id: str,
) -> tuple[CellGrid, int, tuple[CellEvidence, ...]]:
    """Set ego cells to CLEAR and record why they are not environment evidence.

    The status change is the existing production behaviour; the new evidence
    entry keeps the cell's previous measured status/cause so a coverage report
    can tell a measured-clear cell from an ego-excluded one.
    """

    ego_polygon = _ego_footprint_polygon(ego_x, ego_y, ego_yaw_rad, footprint)
    statuses = list(grid.statuses)
    evidence = list(cell_evidence)
    excluded = 0
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            cx, cy = grid.center(ix, iy)
            if not _point_in_polygon(cx, cy, ego_polygon):
                continue
            index = grid.index(ix, iy)
            prior_status = statuses[index]
            if prior_status == STATUS_CLEAR:
                continue
            excluded += 1
            prior = next(
                (
                    item
                    for item in reversed(evidence)
                    if item.ix == ix and item.iy == iy and item.in_template
                ),
                None,
            )
            evidence.append(
                CellEvidence(
                    ix=ix,
                    iy=iy,
                    status=STATUS_CLEAR,
                    capture_status="EGO_FOOTPRINT_EXCLUDED",
                    cause="EGO_FOOTPRINT_EXCLUDED",
                    processed=False,
                    in_template=True,
                    run_id=run_id,
                    evidence_timestamp_utc=timestamp_utc,
                    observation_id=observation_id,
                    source="vln.carla.live_planning:ego_exclusion",
                    prior_status=prior_status,
                    prior_cause=None if prior is None else prior.cause,
                )
            )
            statuses[index] = STATUS_CLEAR
    return (
        CellGrid(
            origin_x=grid.origin_x,
            origin_y=grid.origin_y,
            step_m=grid.step_m,
            nx=grid.nx,
            ny=grid.ny,
            statuses=tuple(statuses),
        ),
        excluded,
        tuple(evidence),
    )


def capture_live_occupancy(
    world: Any,
    carla_module: Any,
    *,
    target: Any,
    scene_id: str,
    run_id: str,
    timestamp_utc: str,
    ego_x: float,
    ego_y: float,
    ego_yaw_rad: float,
    polygon: Sequence[Sequence[float]] = DEFAULT_LIVE_REGION_POLYGON,
    ground_top_m: float = DEFAULT_GROUND_TOP_M,
    body_bottom_m: float = DEFAULT_BODY_BOTTOM_M,
    body_top_m: float = DEFAULT_BODY_TOP_M,
    resolution_m: float = 0.4,
    margin_m: float = 0.2,
    sample_step_m: float = 0.10,
    max_cells: Optional[int] = 6000,
    ego_actor_id: Optional[int] = None,
    enable_dynamic_identity_probe: bool = False,
    identity_probe_config: Optional[Mapping[str, Any]] = None,
    identity_probe_evidence: Optional[DynamicIdentityEvidence] = None,
) -> LiveOccupancyCapture:
    """Capture the combined corridor/bay occupancy and exclude the ego cells.

    ``identity_probe_evidence`` lets the caller run the semantic-lidar probe
    *before* the scene snapshot, so the snapshot and this capture share one
    world frame. When it is supplied the probe is not run again here.
    """

    spec = build_target_region_spec(
        polygon,
        scene_id=scene_id,
        ground_top_m=ground_top_m,
        body_bottom_m=body_bottom_m,
        body_top_m=body_top_m,
        footprint=target.footprint,
        resolution_m=resolution_m,
        margin_m=margin_m,
        sample_step_m=sample_step_m,
    )
    identity_probe = identity_probe_evidence
    if identity_probe is None and enable_dynamic_identity_probe:
        if type(ego_actor_id) is not int:
            raise ValueError(
                "ego_actor_id is required when the dynamic identity probe is "
                "enabled"
            )
        identity_probe = _probe_dynamic_actor_identities(
            world,
            carla_module,
            spec=spec,
            scene_id=scene_id,
            timestamp_utc=timestamp_utc,
            ego_actor_id=ego_actor_id,
            config=identity_probe_config,
        )
    frame_before = int(world.get_snapshot().frame)
    capture = capture_target_region(
        spec,
        world,
        carla_module,
        run_id=run_id,
        timestamp_utc=timestamp_utc,
        max_cells=max_cells,
        dynamic_identity_evidence=identity_probe,
        ego_actor_id=ego_actor_id,
    )
    frame_after = int(world.get_snapshot().frame)
    # Re-read the ego inside this capture's stable frame window. When the
    # world did not tick (frame_before == frame_after), a frame-confirmed
    # read yields the ego pose that provably belongs to the exact world
    # frame the occupancy grid was captured in. Any instability leaves the
    # recheck unavailable; the runtime association then fails closed.
    ego_recheck: Optional[EgoState] = None
    if frame_before == frame_after and ego_actor_id is not None:
        ego_recheck = collect_frame_anchored_ego(
            world,
            carla_module,
            ego_actor_id=ego_actor_id,
            expected_frame=frame_after,
            captured_at_utc=timestamp_utc,
        )
        moved_reasons: list[str] = []
        if ego_recheck.available:
            if ego_recheck.world_location is None:
                moved_reasons.append("anchored ego returned no location")
            else:
                delta_xy_m = math.hypot(
                    ego_recheck.world_location.x - float(ego_x),
                    ego_recheck.world_location.y - float(ego_y),
                )
                if delta_xy_m > 1e-4:
                    moved_reasons.append(
                        "ego position changed between the capture exclusion "
                        f"read and the anchored recheck ({delta_xy_m:.6f} m)"
                    )
            if ego_recheck.world_rotation is not None:
                delta_yaw_rad = abs(
                    math.remainder(
                        math.radians(ego_recheck.world_rotation.yaw_deg)
                        - float(ego_yaw_rad),
                        2.0 * math.pi,
                    )
                )
                if delta_yaw_rad > 1e-3:
                    moved_reasons.append(
                        "ego yaw changed between the capture exclusion read "
                        f"and the anchored recheck ({delta_yaw_rad:.6f} rad)"
                    )
        if moved_reasons:
            ego_recheck = replace(
                ego_recheck,
                available=False,
                errors=tuple(ego_recheck.errors) + tuple(moved_reasons),
            )
    occupancy = snapshot_from_capture_result(
        capture,
        scene_id=scene_id,
        template=spec.grid_template(),
        source="vln.carla.live_planning:capture_live_occupancy",
    )
    grid = occupancy.cells
    original_counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for status in grid.statuses:
        original_counts[status] = original_counts.get(status, 0) + 1

    grid, excluded, evidence = exclude_ego_footprint_cells(
        grid,
        occupancy.cell_evidence,
        ego_x=ego_x,
        ego_y=ego_y,
        ego_yaw_rad=ego_yaw_rad,
        footprint=target.footprint,
        run_id=run_id,
        timestamp_utc=timestamp_utc,
        observation_id=occupancy.views[0].observation_id,
    )
    occupancy = RuntimeOccupancySnapshot(
        scene_id=occupancy.scene_id,
        cells=grid,
        views=occupancy.views,
        captured_at_utc=occupancy.captured_at_utc,
        source_run_id=occupancy.source_run_id,
        merge_notes=tuple(occupancy.merge_notes)
        + (
            f"live_planning:ego_excluded_cells={excluded}",
        ),
        cell_evidence=tuple(evidence),
    )
    return LiveOccupancyCapture(
        occupancy=occupancy,
        grid=grid,
        frame_before=frame_before,
        frame_after=frame_after,
        captured_at_utc=timestamp_utc,
        ego_excluded_cell_count=excluded,
        original_status_counts=original_counts,
        spec_metadata=spec.to_metadata(),
        floor_measurement=build_floor_measurement_from_capture(
            capture,
            scene_id=scene_id,
            run_id=run_id,
            captured_at_utc=timestamp_utc,
            expected_ground_top_m=ground_top_m,
            frame_before=frame_before,
            frame_after=frame_after,
        ),
        identity_probe=identity_probe,
        capture_cells=tuple(capture.cells),
        ego_recheck=ego_recheck,
    )


def _actor_box_from_scene_object(actor: Any, ego_actor_id: Optional[int]) -> ActorBox:
    box = actor.world_box
    return ActorBox(
        actor_id=str(actor.object_id),
        type_id=str(actor.name),
        x_span=tuple(float(v) for v in box.x_span),
        y_span=tuple(float(v) for v in box.y_span),
        z_span=tuple(float(v) for v in box.z_span),
        is_ego=(
            ego_actor_id is not None
            and str(actor.object_id) == str(ego_actor_id)
        ),
    )


def _ego_pose(world: Any, ego_actor_id: int) -> Optional[tuple[float, ...]]:
    try:
        ego = world.get_actor(ego_actor_id)
    except Exception:
        return None
    if ego is None:
        return None
    transform = ego.get_transform()
    return (
        float(transform.location.x),
        float(transform.location.y),
        float(transform.location.z),
        float(transform.rotation.yaw),
        float(transform.rotation.pitch),
        float(transform.rotation.roll),
    )


def _probe_dynamic_actor_identities(
    world: Any,
    carla_module: Any,
    *,
    spec: Any,
    scene_id: str,
    timestamp_utc: str,
    ego_actor_id: int,
    config: Optional[Mapping[str, Any]],
) -> DynamicIdentityEvidence:
    """Probe every dynamic actor that can overlap this capture region.

    The probe ticks the simulator (the ego is braked and stationary) because a
    semantic lidar only produces data on a tick. The ego pose is compared
    before/after; any motion marks the evidence invalid so no cell can be
    cleared from it.
    """

    bounds = spec.bounds_m()
    margin = float(spec.resolution_m)
    x_min, x_max, y_min, y_max = bounds
    x_min -= margin
    x_max += margin
    y_min -= margin
    y_max += margin
    body_low = float(spec.effective_body_lower_m)
    body_top = float(spec.body_top_m)
    actors = collect_dynamic_actors(world)
    selected: list[ActorBox] = []
    ego_seen = False
    for actor in actors:
        box = actor.world_box
        if box.z_span[1] <= body_low or box.z_span[0] > body_top:
            continue
        if (
            box.x_span[1] < x_min
            or box.x_span[0] > x_max
            or box.y_span[1] < y_min
            or box.y_span[0] > y_max
        ):
            continue
        actor_box = _actor_box_from_scene_object(actor, ego_actor_id)
        selected.append(actor_box)
        if actor_box.is_ego:
            ego_seen = True
    if not ego_seen:
        raise ValueError(
            "the ego actor does not have a measurable bounding box in the "
            f"capture region (ego_actor_id={ego_actor_id})"
        )
    pose_before = _ego_pose(world, ego_actor_id)
    probe = SemanticLidarIdentityProbe(
        world,
        carla_module,
        scene_id=scene_id,
        ego_actor_id=ego_actor_id,
        captured_at_utc=timestamp_utc,
        body_lower_m=float(spec.effective_body_lower_m),
        body_top_m=float(spec.body_top_m),
        config=config,
    )
    evidence = probe.capture(selected)
    pose_after = _ego_pose(world, ego_actor_id)
    reasons = list(evidence.reasons)
    if pose_before is None or pose_after is None:
        reasons.append("EGO_UNAVAILABLE_DURING_PROBE")
    elif any(
        abs(a - b) > 1e-4 for a, b in zip(pose_before[:3], pose_after[:3])
    ) or any(abs(a - b) > 1e-3 for a, b in zip(pose_before[3:], pose_after[3:])):
        reasons.append(
            "EGO_POSE_CHANGED_DURING_PROBE:"
            f"{pose_before}->{pose_after}"
        )
    if reasons:
        evidence = replace(evidence, valid=False, reasons=tuple(reasons))
    return evidence


def probe_live_dynamic_identities(
    world: Any,
    carla_module: Any,
    *,
    target: Any,
    scene_id: str,
    timestamp_utc: str,
    ego_x: float,
    ego_y: float,
    ego_yaw_rad: float,
    ego_actor_id: int,
    polygon: Sequence[Sequence[float]] = DEFAULT_LIVE_REGION_POLYGON,
    ground_top_m: float = DEFAULT_GROUND_TOP_M,
    body_bottom_m: float = DEFAULT_BODY_BOTTOM_M,
    body_top_m: float = DEFAULT_BODY_TOP_M,
    resolution_m: float = 0.4,
    margin_m: float = 0.2,
    sample_step_m: float = 0.10,
    config: Optional[Mapping[str, Any]] = None,
) -> DynamicIdentityEvidence:
    """Run the identity probe for the same region the occupancy capture uses.

    Call this *before* the scene snapshot so the semantic-lidar ticks do not
    separate the snapshot frame from the occupancy capture frame.
    """

    spec = build_target_region_spec(
        polygon,
        scene_id=scene_id,
        ground_top_m=ground_top_m,
        body_bottom_m=body_bottom_m,
        body_top_m=body_top_m,
        footprint=target.footprint,
        resolution_m=resolution_m,
        margin_m=margin_m,
        sample_step_m=sample_step_m,
    )
    return _probe_dynamic_actor_identities(
        world,
        carla_module,
        spec=spec,
        scene_id=scene_id,
        timestamp_utc=timestamp_utc,
        ego_actor_id=ego_actor_id,
        config=config,
    )


def _live_floor_evidence(capture: LiveOccupancyCapture) -> RuntimeFloorEvidence:
    """Runtime floor evidence from this capture's real ground ray measurements."""

    measurement = capture.floor_measurement
    median_z = None if measurement is None else measurement.median_ground_z_m
    if measurement is None or median_z is None:
        return RuntimeFloorEvidence(
            status=FLOOR_EVIDENCE_UNKNOWN,
            level_id=None,
            z_m=None,
            source=(
                "no valid runtime ground ray measurement was collected in "
                "this live capture"
            ),
            independent_of_candidate_geometry=False,
        )
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_MEASURED,
        level_id=None,
        z_m=median_z,
        source=(
            f"{measurement.method}: {len(measurement.valid_samples)}/"
            f"{len(measurement.samples)} cells measured, frame "
            f"{measurement.frame_before}"
        ),
        independent_of_candidate_geometry=True,
    )


def build_live_runtime_state(
    constraints: Any,
    snapshot: Any,
    occupancy_capture: LiveOccupancyCapture,
    *,
    target: Any,
    candidate_key: str,
    runtime_scene_id: str,
    source_paths: Mapping[str, str],
    ground_top_m: float = DEFAULT_GROUND_TOP_M,
    dynamic_actor_ids: Sequence[str] = (),
    parking_envelope_pose: Optional[tuple[float, float, float]] = None,
    entry_trajectory: Optional[Any] = None,
) -> RuntimeSceneState:
    """Associate the live snapshot with the exact captured occupancy grid.

    The final-parking occupancy is queried with the same vehicle footprint at
    the measured production parking pose from
    :data:`vln.carla.target_profiles.PARKING_TARGET_PROFILES`. When the
    profile is absent the pose is ``None`` and no envelope claim is made: the
    candidate-pose association stays the only recorded evidence.
    """

    envelope_source: Optional[str] = None
    if parking_envelope_pose is not None:
        envelope_source = "caller-supplied parking envelope pose"
    else:
        profile = resolve_target_profile(
            str(getattr(target, "bay_id", "") or ""),
            str(getattr(target, "slot_node_id", "") or ""),
        )
        if profile is not None:
            parking_envelope_pose = tuple(profile.slot_pose)
            envelope_source = (
                "vln.carla.target_profiles:"
                f"{profile.bay_id}/{profile.slot_node_id}.slot_pose"
            )

    clock = OccupancyCaptureClock(
        frame_before=occupancy_capture.frame_before,
        frame_after=occupancy_capture.frame_after,
        captured_at_utc=occupancy_capture.captured_at_utc,
        source=(
            "world.get_snapshot().frame before/after the live combined "
            "corridor/bay capture"
        ),
    )
    return associate_runtime_scene_state(
        constraints,
        snapshot,
        occupancy_capture.occupancy,
        footprint=target.footprint,
        capture_clock=clock,
        runtime_scene_id=runtime_scene_id,
        candidate_keys=(candidate_key,),
        runtime_floor_evidence=_live_floor_evidence(occupancy_capture),
        capture_plane_z_m=ground_top_m,
        capture_plane_source=(
            f"measured static floor model z_m={ground_top_m:.3f}; not derived "
            "from candidate z"
        ),
        dynamic_actor_ids=dynamic_actor_ids,
        source_paths=dict(source_paths),
        parking_envelope_pose=parking_envelope_pose,
        parking_envelope_source=envelope_source,
        floor_measurement=occupancy_capture.floor_measurement,
        entry_trajectory=entry_trajectory,
        ego_state=occupancy_capture.ego_recheck,
    )