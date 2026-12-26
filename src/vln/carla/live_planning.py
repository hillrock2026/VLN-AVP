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

import hashlib
import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.dynamic_hit_attribution import (
    STATE_NO_ACTOR_OVERLAP,
    STATE_SEMANTIC_EGO,
    STATE_SEMANTIC_NON_EGO,
    STATE_SEMANTIC_STATIC_BODY,
    STATE_MIXED_IDENTITY,
    ActorBox,
    DynamicIdentityEvidence,
    SemanticLidarIdentityProbe,
    canonical_json_bytes,
)

from vln.carla.boundary_semantics import classify_boundary_semantics
from vln.carla.boundary_verification import (
    BOUNDARY_UNVERIFIED,
    BOUNDARY_VERIFIED,
    verify_boundary_support,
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
from vln.carla.parking_geometry import Footprint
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
    NON_OBSTACLE_ACTOR_KINDS,
    SECTION_COMPLETE,
    EgoState,
    collect_frame_anchored_ego,
    collect_live_actor_records,
)
from vln.carla.target_profiles import resolve_target_profile
from vln.carla.target_region_capture import (
    build_target_region_spec,
    capture_target_region,
)

__all__ = [
    "LIVE_SCENE_GEOMETRY_SCHEMA",
    "LIVE_DYNAMIC_IDENTITY_SCHEMA",
    "LIVE_DYNAMIC_ATTRIBUTION_SCHEMA",
    "LiveBayIdentity",
    "LiveOccupancyCapture",
    "build_live_runtime_state",
    "build_live_scene_geometry_input",
    "capture_live_occupancy",
    "compute_live_dynamic_attribution_digest",
    "derive_live_bay_identities",
    "exclude_ego_footprint_cells",
    "live_scene_dynamic_evidence",
    "obstacle_points_from_live_grid",
    "probe_live_dynamic_identities",
    "qualified_identity_mappings",
    "verify_live_boundary_evidence",
]

#: Schema of the live-scene geometry input consumed by the WP2-R2 live path.
LIVE_SCENE_GEOMETRY_SCHEMA = "vln.carla.live_scene_geometry_input.v1"
LIVE_DYNAMIC_IDENTITY_SCHEMA = "vln.carla.live_scene_dynamic_identity.v1"
LIVE_DYNAMIC_ATTRIBUTION_SCHEMA = (
    "vln.carla.live_scene_dynamic_attribution.v1"
)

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
    dynamic_actor_geometry: tuple[Mapping[str, Any], ...] = ()
    dynamic_actor_geometry_frame: Optional[int] = None
    dynamic_actor_geometry_timestamp_utc: Optional[str] = None
    dynamic_actor_geometry_errors: tuple[str, ...] = ()
    identity_probe_evidence_ref: Mapping[str, Any] = field(default_factory=dict)
    dynamic_attribution_summary: Mapping[str, Any] = field(default_factory=dict)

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
            "dynamic_identity_probe_evidence_ref": dict(
                self.identity_probe_evidence_ref
            ),
            "dynamic_actor_geometry": [
                dict(record) for record in self.dynamic_actor_geometry
            ],
            "dynamic_actor_geometry_frame": self.dynamic_actor_geometry_frame,
            "dynamic_actor_geometry_timestamp_utc": (
                self.dynamic_actor_geometry_timestamp_utc
            ),
            "dynamic_actor_geometry_errors": list(
                self.dynamic_actor_geometry_errors
            ),
            "dynamic_attribution_summary": dict(
                self.dynamic_attribution_summary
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


def _nearest_polygon_edge_midpoint(
    polygon: Sequence[Sequence[float]],
    toward: Sequence[float],
) -> tuple[tuple[float, float], int]:
    points = tuple((float(p[0]), float(p[1])) for p in polygon)
    target_x, target_y = float(toward[0]), float(toward[1])
    best_index = 0
    best_mid = (
        0.5 * (points[0][0] + points[1][0]),
        0.5 * (points[0][1] + points[1][1]),
    )
    best_distance = math.hypot(best_mid[0] - target_x, best_mid[1] - target_y)
    for index in range(len(points)):
        a = points[index]
        b = points[(index + 1) % len(points)]
        mid = (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]))
        distance = math.hypot(mid[0] - target_x, mid[1] - target_y)
        if distance < best_distance:
            best_distance = distance
            best_mid = mid
            best_index = index
    return best_mid, best_index


def verify_live_boundary_evidence(
    world: Any,
    carla_module: Any,
    *,
    target: Any,
    descriptor: Any = None,
    floor_z_m: Optional[float] = None,
    timestamp_utc: str,
    frame: int,
    scene_id: Optional[str] = None,
    observation_id: Optional[str] = None,
) -> dict:
    """Independently verify the target boundary with live read-only rays.

    The legacy descriptor's ``verified_boundary`` flag is static registration
    metadata; it is not live evidence.  This helper runs the existing
    production ``verify_boundary_support`` gate over the target polygon and
    then classifies each edge with ``classify_boundary_semantics``.  The
    effective status is fail-closed: it is ``BOUNDARY_VERIFIED`` only when the
    live physical-support verification passes AND the descriptor boundary is
    not marked unverified.  Painted lines are never promoted to physical
    support.  No threshold is changed and no vehicle or Kernel action occurs.
    """

    if type(timestamp_utc) is not str or not timestamp_utc.strip():
        raise ValueError("timestamp_utc must be a non-blank str")
    if type(frame) is not int or frame < 0:
        raise ValueError("frame must be a non-negative int")
    bay_id = str(getattr(target, "bay_id", "") or "")
    slot_node_id = str(getattr(target, "slot_node_id", "") or "")
    raw_polygon = getattr(target, "bay_polygon", None) or ()
    polygon = tuple(
        (float(point[0]), float(point[1]))
        for point in raw_polygon
        if isinstance(point, (list, tuple)) and len(point) >= 2
    )
    if not bay_id or not slot_node_id:
        raise ValueError("target must carry bay_id and slot_node_id")
    if len(polygon) < 3:
        raise ValueError("target bay_polygon needs at least three points")
    entry_value = getattr(target, "entry_xy", None)
    if entry_value is None and descriptor is not None:
        entry_reference = getattr(descriptor, "entry_reference", None)
        entry_value = getattr(entry_reference, "entry_xy", None)
    if entry_value is None or len(entry_value) < 2:
        raise ValueError("target entry_xy is unavailable")
    entry_point = (float(entry_value[0]), float(entry_value[1]))
    entry_midpoint, entry_edge_index = _nearest_polygon_edge_midpoint(
        polygon, entry_point
    )
    descriptor_flag = bool(getattr(descriptor, "boundary_verified", False))
    descriptor_semantics = tuple(
        getattr(descriptor, "boundary_semantics", ()) or ()
    )
    resolved_scene_id = str(scene_id or bay_id)
    resolved_observation_id = str(
        observation_id or "live_boundary_verification"
    )
    base = {
        "schema": "vln.carla.live_boundary_evidence.v1",
        "bay_id": bay_id,
        "slot_node_id": slot_node_id,
        "scene_id": resolved_scene_id,
        "observation_id": resolved_observation_id,
        "timestamp_utc": timestamp_utc,
        "frame": frame,
        "polygon_xy_m": [
            [round(x, 6), round(y, 6)] for x, y in polygon
        ],
        "registered_entry_xy": [
            round(entry_point[0], 6),
            round(entry_point[1], 6),
        ],
        "entry_edge_midpoint_xy_m": [
            round(entry_midpoint[0], 6),
            round(entry_midpoint[1], 6),
        ],
        "entry_edge_index": entry_edge_index,
        "descriptor_boundary_verified": descriptor_flag,
        "descriptor_boundary_semantics": [
            item.to_metadata()
            if hasattr(item, "to_metadata")
            else dict(item)
            for item in descriptor_semantics
        ],
        "evidence_layers": {
            "descriptor_geometry": "registered measured map/visual polygon",
            "live_verification": "SENSOR CARLA world.cast_ray body-height support",
            "paint_evidence": (
                "descriptor boundary kind only; no independent RGB/semantic "
                "paint-line verification exists in this path"
            ),
        },
    }
    if floor_z_m is None or not math.isfinite(float(floor_z_m)):
        reasons = ["BOUNDARY_FLOOR_Z_UNAVAILABLE"]
        if not descriptor_flag:
            reasons.append("DESCRIPTOR_BOUNDARY_UNVERIFIED")
        return {
            **base,
            "status": BOUNDARY_UNVERIFIED,
            "verified": False,
            "live_verification_status": "NOT_RUN",
            "live_verification_passed": False,
            "entry_edge_id": None,
            "entry_status": None,
            "floor_z_m": None,
            "boundary_verification": None,
            "boundary_semantics": [],
            "semantics_status_counts": {},
            "reasons": reasons,
            "source": "vln.carla.live_planning:verify_live_boundary_evidence",
        }
    verification = verify_boundary_support(
        world,
        carla_module,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        polygon=polygon,
        entry_xy=entry_midpoint,
        floor_z_m=float(floor_z_m),
        timestamp_utc=timestamp_utc,
        frame=frame,
    )
    semantics_records = ()
    bay_geometry = getattr(descriptor, "bay_geometry", None)
    if bay_geometry is not None:
        from datetime import datetime, timezone

        try:
            stamp = datetime.fromisoformat(
                timestamp_utc.replace("Z", "+00:00")
            )
            if stamp.tzinfo is None:
                stamp = stamp.replace(tzinfo=timezone.utc)
        except ValueError:
            stamp = None
        semantics_records = classify_boundary_semantics(
            bay_geometry,
            target_identity={
                "bay_id": bay_id,
                "slot_node_id": slot_node_id,
            },
            scene_id=resolved_scene_id,
            entry_xy=entry_midpoint,
            boundary_verification=verification,
            observation={
                "scene_id": resolved_scene_id,
                "observation_id": resolved_observation_id,
                "frame": frame,
                "captured_at_utc": timestamp_utc,
            },
            entry_evidence={
                "legal": True,
                "evidence_refs": ("registered_target_entry",),
            },
            now_utc=stamp,
            max_age_s=None,
        )
    live_passed = bool(verification.boundary_verified)
    effective_verified = bool(live_passed and descriptor_flag)
    reasons: list[str] = []
    if not live_passed:
        reasons.append(
            f"LIVE_BOUNDARY_NOT_VERIFIED:{verification.status}"
        )
        for edge in verification.edges:
            if edge.required and not edge.verified:
                reasons.extend(
                    f"{edge.edge_id}:{reason}" for reason in edge.reasons
                )
    if not descriptor_flag:
        reasons.append("DESCRIPTOR_BOUNDARY_UNVERIFIED")
    counts: dict[str, int] = {}
    for item in semantics_records:
        counts[item.boundary_type] = counts.get(item.boundary_type, 0) + 1
    return {
        **base,
        "status": (
            BOUNDARY_VERIFIED if effective_verified else BOUNDARY_UNVERIFIED
        ),
        "verified": effective_verified,
        "live_verification_status": verification.status,
        "live_verification_passed": live_passed,
        "entry_edge_id": verification.entry_edge_id,
        "entry_status": verification.entry_status,
        "floor_z_m": round(float(floor_z_m), 6),
        "boundary_verification": verification.to_metadata(),
        "boundary_semantics": [
            item.to_metadata() for item in semantics_records
        ],
        "semantics_status_counts": counts,
        "reasons": reasons,
        "source": (
            "vln.carla.boundary_verification:verify_boundary_support+"
            "vln.carla.boundary_semantics:classify_boundary_semantics"
        ),
        "non_claims": [
            "Painted/registered side lines are not promoted to physical support.",
            "Boundary verification is read-only planning evidence; it is not motion or Kernel authorization.",
        ],
    }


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
    identity_probe_evidence_ref: Optional[Mapping[str, Any]] = None,
) -> LiveOccupancyCapture:
    """Capture the combined corridor/bay occupancy and exclude the ego cells.

    ``identity_probe_evidence`` lets the caller run the semantic-lidar probe
    *before* the scene snapshot, so the snapshot and this capture share one
    world frame. The evidence is explicitly bound to this capture's frame
    window; a probe that did not finish at ``frame_before`` (or any frame
    mismatch / missing frame / unstable capture window) is marked invalid and
    classified fail-closed.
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
    (
        actor_geometry,
        actor_geometry_errors,
    ) = _collect_capture_actor_geometry(
        world,
        spec=spec,
        captured_at_utc=timestamp_utc,
        frame=frame_before,
        ego_actor_id=ego_actor_id,
    )
    if identity_probe is not None:
        identity_probe = identity_probe.bind_capture_frame(
            capture_frame_before=frame_before,
            capture_frame_after=frame_before,
            capture_timestamp_utc=timestamp_utc,
        )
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
    if frame_after != frame_before and identity_probe is not None:
        # The capture window moved while identity evidence was in use. Fail
        # closed by invalidating the provenance and re-capturing so no cell
        # can have been cleared from stale frame evidence.
        identity_probe = identity_probe_evidence if identity_probe_evidence is not None else identity_probe
        identity_probe = identity_probe.bind_capture_frame(
            capture_frame_before=frame_before,
            capture_frame_after=frame_after,
            capture_timestamp_utc=timestamp_utc,
        )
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
    evidence_ref: dict[str, Any] = dict(identity_probe_evidence_ref or {})
    if identity_probe is not None:
        evidence_ref.update(
            {
                "schema": "vln.carla.dynamic_identity_evidence.v1",
                "evidence_digest": identity_probe.evidence_digest(),
                "probe_frame_before": identity_probe.frame_before,
                "probe_frame_after": identity_probe.frame_after,
                "probe_captured_at_utc": identity_probe.captured_at_utc,
                "capture_frame_before": frame_before,
                "capture_frame_after": frame_after,
                "capture_timestamp_utc": timestamp_utc,
                "probe_valid": bool(identity_probe.valid),
                "hit_count": len(identity_probe.hits),
                "frame_provenance": (
                    None
                    if identity_probe.frame_provenance is None
                    else identity_probe.frame_provenance.to_metadata()
                ),
            }
        )
    dynamic_summary = _build_dynamic_attribution_summary(
        capture_cells=capture.cells,
        grid=grid,
        identity_probe=identity_probe,
        evidence_ref=evidence_ref,
        geometry_records=actor_geometry,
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
        dynamic_actor_geometry=actor_geometry,
        dynamic_actor_geometry_frame=frame_before,
        dynamic_actor_geometry_timestamp_utc=timestamp_utc,
        dynamic_actor_geometry_errors=actor_geometry_errors,
        identity_probe_evidence_ref=evidence_ref,
        dynamic_attribution_summary=dynamic_summary,
    )


def _collect_capture_actor_geometry(
    world: Any,
    *,
    spec: Any,
    captured_at_utc: str,
    frame: int,
    ego_actor_id: Optional[int],
) -> tuple[tuple[Mapping[str, Any], ...], tuple[str, ...]]:
    """Preserve live actor geometry (ActorRecord) for the capture region."""

    records = collect_live_actor_records(
        world, captured_at_utc=captured_at_utc, frame=frame
    )
    x_min, x_max, y_min, y_max = spec.bounds_m()
    margin = float(spec.resolution_m)
    x_min -= margin
    x_max += margin
    y_min -= margin
    y_max += margin
    body_low = float(spec.effective_body_lower_m)
    body_top = float(spec.body_top_m)
    selected: list[Mapping[str, Any]] = []
    errors: list[str] = []
    for record in records:
        if record.kind in NON_OBSTACLE_ACTOR_KINDS:
            continue
        if record.actor_id is None:
            errors.append(
                f"actor record without stable id: {record.identity_key}"
            )
        is_ego = bool(
            ego_actor_id is not None and record.actor_id == ego_actor_id
        )
        include = is_ego
        if not include and record.world_box is not None:
            box = record.world_box
            include = bool(
                box.z_span[1] > body_low
                and box.z_span[0] <= body_top
                and box.x_span[1] >= x_min
                and box.x_span[0] <= x_max
                and box.y_span[1] >= y_min
                and box.y_span[0] <= y_max
            )
        elif not include and record.world_location is not None:
            loc = record.world_location
            include = bool(
                x_min <= loc.x <= x_max and y_min <= loc.y <= y_max
            )
        if not include:
            continue
        metadata = dict(record.to_metadata())
        geometry_complete = bool(
            record.status == SECTION_COMPLETE and record.world_box is not None
        )
        if not geometry_complete:
            errors.append(
                f"actor geometry incomplete: {record.identity_key}"
            )
        metadata.update(
            {
                "geometry_ref": (
                    f"actor:{record.actor_id}"
                    if record.actor_id is not None
                    else record.identity_key
                ),
                "is_ego": is_ego,
                "geometry_complete": geometry_complete,
                "identity_complete": bool(
                    record.identity_status == SECTION_COMPLETE
                ),
            }
        )
        selected.append(metadata)
    return tuple(selected), tuple(errors)


def _build_dynamic_attribution_summary(
    *,
    capture_cells: Sequence[Mapping[str, Any]],
    grid: CellGrid,
    identity_probe: Optional[DynamicIdentityEvidence],
    evidence_ref: Mapping[str, Any],
    geometry_records: Sequence[Mapping[str, Any]],
) -> dict:
    status_counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for status in grid.statuses:
        status_counts[status] = status_counts.get(status, 0) + 1
    state_counts: dict[str, int] = {}
    classification_counts: dict[str, int] = {}
    aabb_overlap_cells = 0
    for cell in capture_cells:
        record = cell.get("dynamic_cell_attribution")
        if not isinstance(record, Mapping):
            continue
        state = str(record.get("identity_evidence_state"))
        state_counts[state] = state_counts.get(state, 0) + 1
        aabb = record.get("aabb_overlap")
        if (
            isinstance(aabb, Mapping)
            and aabb.get("status") == "ACTOR_AABB_OVERLAP_CONFIRMED"
        ):
            aabb_overlap_cells += 1
        semantic = record.get("semantic_hit_attribution")
        if isinstance(semantic, Mapping):
            classification = semantic.get("classification")
            if classification is not None:
                key = str(classification)
                classification_counts[key] = (
                    classification_counts.get(key, 0) + 1
                )
    semantic_attributed_cells = sum(
        state_counts.get(state, 0)
        for state in (
            STATE_SEMANTIC_EGO,
            STATE_SEMANTIC_NON_EGO,
            STATE_SEMANTIC_STATIC_BODY,
            STATE_MIXED_IDENTITY,
        )
    )
    return {
        "schema": "vln.carla.live_dynamic_attribution_summary.v1",
        "actor_geometry_record_count": len(geometry_records),
        "actor_geometry_complete_count": sum(
            1
            for record in geometry_records
            if bool(record.get("geometry_complete"))
        ),
        "aabb_overlap_confirmed_cell_count": aabb_overlap_cells,
        "semantic_hit_attributed_cell_count": semantic_attributed_cells,
        "identity_evidence_state_counts": dict(
            sorted(state_counts.items())
        ),
        "dynamic_hit_attribution_classification_counts": dict(
            sorted(classification_counts.items())
        ),
        "final_occupancy_status_counts": dict(status_counts),
        "remaining_unknown_cell_count": status_counts.get(STATUS_UNKNOWN, 0),
        "unknown_preserved": True,
        "probe_present": identity_probe is not None,
        "probe_valid": (
            None if identity_probe is None else bool(identity_probe.valid)
        ),
        "frame_provenance": (
            None
            if identity_probe is None
            or identity_probe.frame_provenance is None
            else identity_probe.frame_provenance.to_metadata()
        ),
        "evidence_reference": dict(evidence_ref),
    }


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

# --------------------------------------------------------------------------- #
# WP3-B Phase 2A: live scene geometry input (production planner hand-off)
# --------------------------------------------------------------------------- #


def _live_grid_geometry(grid: CellGrid) -> dict:
    return {
        "origin_x": round(float(grid.origin_x), 6),
        "origin_y": round(float(grid.origin_y), 6),
        "step_m": round(float(grid.step_m), 6),
        "nx": int(grid.nx),
        "ny": int(grid.ny),
        "coverage_bounds_m": [
            round(float(value), 6) for value in grid.coverage_bounds
        ],
    }


def _live_grid_sha256(grid: CellGrid) -> str:
    return hashlib.sha256("".join(grid.statuses).encode("utf-8")).hexdigest()


def obstacle_points_from_live_grid(
    grid: CellGrid,
    *,
    ego_pose: Optional[tuple[float, float, float]] = None,
    ego_footprint: Any = None,
    ego_margin_m: float = 0.2,
    max_points: int = 4000,
) -> dict:
    """Derive planar obstacle points from the live occupancy grid.

    Only cells explicitly observed as ``KNOWN_OBSTACLE`` become obstacle
    points (the four cell corners). ``UNKNOWN`` cells are never treated as
    free or obstacle evidence and stay counted in the returned metadata. Cells
    under the stopped ego's inflated footprint are excluded so the vehicle
    does not plan around its own body.

    When no known-obstacle cell exists (empty or entirely unknown capture),
    the status is ``UNKNOWN_NO_KNOWN_OBSTACLE_CELLS`` with zero points: a
    missing obstacle set fails closed downstream instead of being fabricated.
    """

    if not isinstance(grid, CellGrid):
        raise TypeError("grid must be a CellGrid")
    if not isinstance(ego_margin_m, (int, float)) or ego_margin_m < 0.0:
        raise ValueError("ego_margin_m must be non-negative")
    if not isinstance(max_points, int) or max_points <= 0:
        raise ValueError("max_points must be a positive int")
    if ego_pose is not None:
        if len(ego_pose) != 3 or not all(
            math.isfinite(float(value)) for value in ego_pose
        ):
            raise ValueError("ego_pose must be (x, y, yaw_rad) with finite values")

    inflated = None
    if ego_pose is not None and ego_footprint is not None:
        if isinstance(ego_footprint, Footprint):
            inflated = Footprint(
                half_length=ego_footprint.half_length + float(ego_margin_m),
                half_width=ego_footprint.half_width + float(ego_margin_m),
                front_margin=ego_footprint.front_margin,
            )
        else:
            raise TypeError("ego_footprint must be a Footprint or None")

    status_counts = {
        STATUS_CLEAR: 0,
        STATUS_KNOWN: 0,
        STATUS_UNKNOWN: 0,
    }
    known_cells = 0
    excluded_ego = 0
    points: list[tuple[float, float]] = []
    seen: set[tuple[float, float]] = set()
    half_step = 0.5 * float(grid.step_m)
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            status = grid.statuses[grid.index(ix, iy)]
            if status in status_counts:
                status_counts[status] += 1
            if status != STATUS_KNOWN:
                continue
            known_cells += 1
            center_x, center_y = grid.center(ix, iy)
            corners = (
                (center_x - half_step, center_y - half_step),
                (center_x + half_step, center_y - half_step),
                (center_x + half_step, center_y + half_step),
                (center_x - half_step, center_y + half_step),
            )
            if inflated is not None and ego_pose is not None:
                if any(
                    inflated.contains(
                        float(ego_pose[0]),
                        float(ego_pose[1]),
                        float(ego_pose[2]),
                        px,
                        py,
                    )
                    for px, py in ((center_x, center_y), *corners)
                ):
                    excluded_ego += 1
                    continue
            for px, py in corners:
                rounded = (round(float(px), 3), round(float(py), 3))
                if rounded in seen:
                    continue
                seen.add(rounded)
                points.append(rounded)

    overflow = len(points) > max_points
    if overflow:
        status = "UNKNOWN_OBSTACLE_POINT_OVERFLOW"
        returned_points: list[tuple[float, float]] = []
    elif points:
        status = "PROVIDED"
        returned_points = points
    else:
        status = "UNKNOWN_NO_KNOWN_OBSTACLE_CELLS"
        returned_points = []
    return {
        "schema": LIVE_SCENE_GEOMETRY_SCHEMA + ".obstacle_points",
        "status": status,
        "source": "live_runtime_occupancy_grid:KNOWN_OBSTACLE_cells",
        "points": [[px, py] for px, py in returned_points],
        "point_count": len(returned_points),
        "known_obstacle_cell_count": known_cells,
        "unknown_cell_count": status_counts[STATUS_UNKNOWN],
        "clear_cell_count": status_counts[STATUS_CLEAR],
        "status_counts": dict(status_counts),
        "excluded_ego_cells": excluded_ego,
        "ego_exclusion_applied": inflated is not None and ego_pose is not None,
        "ego_margin_m": float(ego_margin_m),
        "grid_geometry": _live_grid_geometry(grid),
        "grid_sha256": _live_grid_sha256(grid),
        "unknown_cells_preserved": True,
        "note": (
            "only ray-captured KNOWN_OBSTACLE cells become obstacle points; "
            "UNKNOWN cells stay UNKNOWN and are never promoted to CLEAR"
        ),
    }


def _target_bay_metadata(target: Any) -> dict:
    if target is None:
        return {
            "status": "UNKNOWN_MISSING_TARGET",
            "bay_id": None,
            "slot_node_id": None,
        }
    if hasattr(target, "to_metadata"):
        metadata = dict(target.to_metadata())
        metadata["status"] = "PROVIDED"
        return metadata
    footprint = getattr(target, "footprint", None)
    tolerances = getattr(target, "tolerances", None)
    return {
        "status": "PROVIDED",
        "bay_id": getattr(target, "bay_id", None),
        "slot_node_id": getattr(target, "slot_node_id", None),
        "approach_node_id": getattr(target, "approach_node_id", None),
        "entry_xy": list(getattr(target, "entry_xy", ()) or ()),
        "reference_xy": list(getattr(target, "reference_xy", ()) or ()),
        "reference_heading_rad": getattr(target, "reference_heading_rad", None),
        "bay_polygon": [
            list(point) for point in (getattr(target, "bay_polygon", ()) or ())
        ],
        "bay_center": list(getattr(target, "bay_center", ()) or ()),
        "footprint": (
            footprint.to_metadata()
            if hasattr(footprint, "to_metadata")
            else None
        ),
        "region": {
            "x_min": getattr(target, "region_x_min", None),
            "x_max": getattr(target, "region_x_max", None),
            "y_min": getattr(target, "region_y_min", None),
            "y_max": getattr(target, "region_y_max", None),
        },
        "tolerances": (
            tolerances.to_metadata()
            if hasattr(tolerances, "to_metadata")
            else None
        ),
        "source": getattr(target, "source", None),
        "geometry_status": getattr(target, "geometry_status", None),
    }


def compute_live_dynamic_attribution_digest(block: Mapping[str, Any]) -> str:
    """Recomputable SHA-256 digest over the dynamic attribution block."""

    body = {key: value for key, value in block.items() if key != "digest"}
    return hashlib.sha256(canonical_json_bytes(body)).hexdigest()


def _dynamic_identity_input_blocks(
    capture: LiveOccupancyCapture,
) -> tuple[dict, dict]:
    evidence = capture.identity_probe
    geometry = [dict(record) for record in capture.dynamic_actor_geometry]
    actor_summaries: list[dict[str, Any]] = []
    for record in geometry:
        box = record.get("world_bounding_box")
        world_aabb = None
        if isinstance(box, Mapping):
            world_aabb = {
                "x_span_m": box.get("x_span_m"),
                "y_span_m": box.get("y_span_m"),
                "z_span_m": box.get("z_span_m"),
            }
        actor_summaries.append(
            {
                "actor_id": record.get("actor_id"),
                "type_id": record.get("type_id"),
                "role_name": record.get("role_name"),
                "kind": record.get("kind"),
                "is_ego": record.get("is_ego"),
                "geometry_ref": record.get("geometry_ref"),
                "geometry_complete": record.get("geometry_complete"),
                "identity_complete": record.get("identity_complete"),
                "frame": record.get("frame"),
                "captured_at_utc": record.get("captured_at_utc"),
                "world_location_m": record.get("world_location_m"),
                "world_rotation_deg": record.get("world_rotation_deg"),
                "world_aabb": world_aabb,
                "ground_footprint_xy_m": record.get("ground_footprint_xy_m"),
                "linear_velocity_mps": record.get("linear_velocity_mps"),
                "angular_velocity_deg_s": record.get(
                    "angular_velocity_deg_s"
                ),
                "source": record.get("source"),
            }
        )
    probe_rigs = None
    probe_actor_boxes = None
    probe_reasons: list[str] = []
    hit_summary = None
    if evidence is not None:
        hit_summary = evidence.hit_summary()
        probe_rigs = [rig.to_metadata() for rig in evidence.rigs]
        probe_actor_boxes = {
            key: value.to_metadata()
            for key, value in evidence.actor_boxes.items()
        }
        probe_reasons = list(evidence.reasons)
    frame_provenance = (
        None
        if evidence is None or evidence.frame_provenance is None
        else evidence.frame_provenance.to_metadata()
    )
    identity_block: dict[str, Any] = {
        "schema": LIVE_DYNAMIC_IDENTITY_SCHEMA,
        "status": "PROVIDED" if evidence is not None else "UNAVAILABLE",
        "evidence_present": evidence is not None,
        "probe_valid": None if evidence is None else bool(evidence.valid),
        "probe_frame_before": (
            None if evidence is None else evidence.frame_before
        ),
        "probe_frame_after": (
            None if evidence is None else evidence.frame_after
        ),
        "probe_captured_at_utc": (
            None if evidence is None else evidence.captured_at_utc
        ),
        "capture_frame_before": capture.frame_before,
        "capture_frame_after": capture.frame_after,
        "capture_timestamp_utc": capture.captured_at_utc,
        "frame_provenance": frame_provenance,
        "evidence_reference": dict(capture.identity_probe_evidence_ref),
        "probe_reasons": probe_reasons,
        "hit_evidence_summary": hit_summary,
        "probe_rigs": probe_rigs,
        "probe_actor_boxes": probe_actor_boxes,
        "actor_geometry": geometry,
        "actor_identity_summary": {
            "actor_count": len(actor_summaries),
            "actor_ids": [
                item.get("actor_id") for item in actor_summaries
            ],
            "geometry_complete_count": sum(
                1 for item in actor_summaries if item.get("geometry_complete")
            ),
            "actors": actor_summaries,
        },
        "planner_consumption": "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
        "unknown_preserved": True,
    }
    identity_block["digest"] = compute_live_dynamic_attribution_digest(
        identity_block
    )

    attribution_cells: list[dict[str, Any]] = []
    for cell in capture.capture_cells:
        record = cell.get("dynamic_cell_attribution")
        if not isinstance(record, Mapping):
            continue
        state = record.get("identity_evidence_state")
        if state == STATE_NO_ACTOR_OVERLAP and not record.get(
            "intersecting_actor_ids"
        ):
            continue
        attribution_cells.append(dict(record))
    summary = dict(capture.dynamic_attribution_summary)
    if evidence is not None:
        attribution_status = "PROVIDED"
    elif capture.capture_cells:
        attribution_status = "PROVIDED_WITHOUT_IDENTITY_PROBE"
    else:
        attribution_status = "UNAVAILABLE"
    attribution_block: dict[str, Any] = {
        "schema": LIVE_DYNAMIC_ATTRIBUTION_SCHEMA,
        "status": attribution_status,
        "evidence_present": evidence is not None,
        "evidence_digest": (
            None
            if evidence is None
            else dict(capture.identity_probe_evidence_ref).get(
                "evidence_digest"
            )
        ),
        "evidence_frame_before": (
            None if evidence is None else evidence.frame_before
        ),
        "evidence_frame_after": (
            None if evidence is None else evidence.frame_after
        ),
        "evidence_captured_at_utc": (
            None if evidence is None else evidence.captured_at_utc
        ),
        "capture_frame_before": capture.frame_before,
        "capture_frame_after": capture.frame_after,
        "capture_timestamp_utc": capture.captured_at_utc,
        "frame_provenance": frame_provenance,
        "evidence_reference": dict(capture.identity_probe_evidence_ref),
        "aabb_overlap_confirmed_cell_count": int(
            summary.get("aabb_overlap_confirmed_cell_count", 0)
        ),
        "semantic_hit_attributed_cell_count": int(
            summary.get("semantic_hit_attributed_cell_count", 0)
        ),
        "identity_evidence_state_counts": dict(
            summary.get("identity_evidence_state_counts", {})
        ),
        "dynamic_hit_attribution_classification_counts": dict(
            summary.get(
                "dynamic_hit_attribution_classification_counts", {}
            )
        ),
        "final_occupancy_status_counts": dict(
            summary.get("final_occupancy_status_counts", {})
        ),
        "remaining_unknown_cell_count": int(
            summary.get("remaining_unknown_cell_count", 0)
        ),
        "unknown_preserved": True,
        "aabb_overlap_note": (
            "actor AABB/cell-square overlap is kept separate from semantic "
            "lidar hit attribution and is never reported as a surface hit"
        ),
        "planner_consumption": "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
        "summary": summary,
        "cells": attribution_cells,
    }
    attribution_block["digest"] = compute_live_dynamic_attribution_digest(
        attribution_block
    )
    return identity_block, attribution_block


def live_scene_dynamic_evidence(capture: LiveOccupancyCapture) -> dict:
    """Return the validated-input shape consumed by the dynamic constraint."""

    if not isinstance(capture, LiveOccupancyCapture):
        raise TypeError("capture must be a LiveOccupancyCapture")
    identity_block, attribution_block = _dynamic_identity_input_blocks(capture)
    return {
        "dynamic_actor_identity": identity_block,
        "dynamic_actor_to_cell_attribution": attribution_block,
        "dynamic_attribution_evidence_digest": attribution_block["digest"],
    }


def build_live_scene_geometry_input(
    *,
    scene_id: str,
    captured_at_utc: str,
    map_name: str,
    carla_endpoint: str,
    runtime_state: RuntimeSceneState,
    capture: LiveOccupancyCapture,
    target: Any,
    scene_revision: Optional[str] = None,
    boundary_status: str = "UNKNOWN",
    boundary_evidence: Optional[Mapping[str, Any]] = None,
    ego_footprint: Any = None,
    ego_margin_m: float = 0.2,
    source_paths: Optional[Mapping[str, str]] = None,
    provenance: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Build the provenance-labelled live scene input for the WP2-R2 path.

    Consumes only the existing live-session objects (``RuntimeSceneState`` and
    ``LiveOccupancyCapture``) and the measured ``AlignmentTarget``. Every
    missing value stays explicitly UNKNOWN; no boundary, occupancy or ego
    value is fabricated.
    """

    for name, value in (
        ("scene_id", scene_id),
        ("captured_at_utc", captured_at_utc),
        ("map_name", map_name),
        ("carla_endpoint", carla_endpoint),
    ):
        if type(value) is not str or not value.strip():
            raise ValueError(f"{name} must be a non-blank str")
    if not isinstance(runtime_state, RuntimeSceneState):
        raise TypeError("runtime_state must be a RuntimeSceneState")
    if not isinstance(capture, LiveOccupancyCapture):
        raise TypeError("capture must be a LiveOccupancyCapture")

    unknown_fields: list[str] = []
    ego = runtime_state.ego
    if (
        ego.available
        and ego.location_xyz_m is not None
        and ego.yaw_deg is not None
    ):
        ego_x, ego_y, ego_z = (float(value) for value in ego.location_xyz_m)
        ego_yaw_deg = float(ego.yaw_deg)
        ego_yaw_rad = math.radians(ego_yaw_deg)
        live_ego_pose = {
            "status": "AVAILABLE_LIVE_EGO_SNAPSHOT",
            "pose_source": "LIVE_RUNTIME_SCENE_STATE_EGO",
            "frame": "CARLA world",
            "units": "metres; yaw_rad = radians(yaw_deg), CCW positive",
            "x": round(ego_x, 6),
            "y": round(ego_y, 6),
            "z": round(ego_z, 6),
            "yaw_rad": ego_yaw_rad,
            "yaw_deg": round(ego_yaw_deg, 6),
            "actor_id": ego.actor_id,
            "frame_id": ego.frame,
            "captured_at_utc": ego.captured_at_utc,
            "source": ego.source,
            "unknown_fields": [],
        }
    else:
        ego_x = ego_y = ego_yaw_rad = None
        live_ego_pose = {
            "status": "UNKNOWN_MISSING_LIVE_EGO",
            "pose_source": "UNKNOWN",
            "frame": "CARLA world",
            "x": None,
            "y": None,
            "z": None,
            "yaw_rad": None,
            "yaw_deg": None,
            "actor_id": ego.actor_id,
            "frame_id": ego.frame,
            "captured_at_utc": ego.captured_at_utc,
            "source": ego.source,
            "unknown_fields": ["live_ego_pose"],
        }
        unknown_fields.append("live_ego_pose")

    footprint = ego_footprint
    if footprint is None:
        footprint = getattr(target, "footprint", None)
    ego_pose = (
        (ego_x, ego_y, ego_yaw_rad)
        if ego_x is not None and ego_y is not None and ego_yaw_rad is not None
        else None
    )
    obstacle_geometry = obstacle_points_from_live_grid(
        capture.grid,
        ego_pose=ego_pose,
        ego_footprint=footprint,
        ego_margin_m=ego_margin_m,
    )
    if obstacle_geometry["status"] != "PROVIDED":
        unknown_fields.append("obstacle_geometry_unavailable")
    if obstacle_geometry["unknown_cell_count"] > 0:
        unknown_fields.append("occupancy_grid_unknown_cells")

    candidate_association = (
        runtime_state.candidate_associations[0]
        if runtime_state.candidate_associations
        else None
    )
    if candidate_association is not None:
        occupancy_status = str(candidate_association.occupancy_status)
        occupancy_detail = {
            "coverage_status": candidate_association.coverage_status,
            "parking_envelope_status": candidate_association.parking_envelope_status,
            "intersected_cell_count": candidate_association.intersected_cell_count,
            "clear_cell_count": candidate_association.clear_cell_count,
            "known_obstacle_cell_count": (
                candidate_association.known_obstacle_cell_count
            ),
            "unknown_cell_count": candidate_association.unknown_cell_count,
            "trusted_clear": candidate_association.trusted_clear,
            "association_status": candidate_association.association_status,
            "constraint_candidate_key": (
                candidate_association.constraint_candidate_key
            ),
        }
    else:
        occupancy_status = "UNKNOWN"
        occupancy_detail = {
            "coverage_status": "UNKNOWN",
            "parking_envelope_status": "UNKNOWN",
            "intersected_cell_count": 0,
            "clear_cell_count": 0,
            "known_obstacle_cell_count": 0,
            "unknown_cell_count": obstacle_geometry["unknown_cell_count"],
            "trusted_clear": False,
            "association_status": "UNKNOWN_NO_CANDIDATE_ASSOCIATION",
            "constraint_candidate_key": None,
        }
        unknown_fields.append("runtime_occupancy_association")
    occupancy = {
        "status": occupancy_status,
        "source": "live_occupancy_capture+RuntimeSceneState",
        "scene_id": capture.occupancy.scene_id,
        "capture_run_id": capture.occupancy.source_run_id,
        "captured_at_utc": capture.captured_at_utc,
        "frame_before": capture.frame_before,
        "frame_after": capture.frame_after,
        "grid_status_counts": obstacle_geometry["status_counts"],
        "grid_geometry": obstacle_geometry["grid_geometry"],
        "grid_sha256": obstacle_geometry["grid_sha256"],
        "coverage_bounds_m": [
            round(float(value), 6)
            for value in capture.occupancy.coverage_bounds
        ],
        "unknown_cell_count": obstacle_geometry["unknown_cell_count"],
        "known_obstacle_cell_count": obstacle_geometry[
            "known_obstacle_cell_count"
        ],
        "candidate_association": occupancy_detail,
        "unknown_preserved": True,
        "unknown_not_promoted_to_clear": True,
        "capture_plane_z_m": None,
        "note": (
            "live ray-cast occupancy provenance; UNKNOWN cells are preserved "
            "and never reported as CLEAR"
        ),
    }

    boundary_map = dict(boundary_evidence or {})
    resolved_boundary_status = str(
        boundary_map.get("status") or boundary_status or "UNKNOWN"
    )
    boundary_verified = resolved_boundary_status == "BOUNDARY_VERIFIED"
    boundary = {
        "status": resolved_boundary_status,
        "verified": boundary_verified,
        "source": boundary_map.get("source", "UNKNOWN"),
        "boundary_evidence": boundary_map,
        "unknown_preserved": not boundary_verified,
        "note": (
            "BOUNDARY_UNVERIFIED/UNKNOWN is preserved; it is never treated "
            "as verified geometry support"
        ),
    }

    reasons: list[str] = []
    if live_ego_pose["status"] != "AVAILABLE_LIVE_EGO_SNAPSHOT":
        reasons.append("LIVE_EGO_UNAVAILABLE")
    if obstacle_geometry["status"] != "PROVIDED":
        reasons.append(f"OBSTACLE_GEOMETRY_{obstacle_geometry['status']}")
    target_bay = _target_bay_metadata(target)
    if target_bay.get("status") != "PROVIDED" or not target_bay.get("bay_id"):
        reasons.append("TARGET_GEOMETRY_UNAVAILABLE")
    adapter_status = (
        "READY_FOR_WP2_R2_LIVE_PLANNING" if not reasons else "UNKNOWN_BLOCKED"
    )
    dynamic_evidence = live_scene_dynamic_evidence(capture)
    dynamic_identity_block = dynamic_evidence["dynamic_actor_identity"]
    dynamic_attribution_block = dynamic_evidence[
        "dynamic_actor_to_cell_attribution"
    ]

    return {
        "schema": LIVE_SCENE_GEOMETRY_SCHEMA,
        "adapter_status": adapter_status,
        "reasons": reasons,
        "source_kind": "LIVE_CARLA_SCENE",
        "live_scene_input": True,
        "generated_utc": captured_at_utc,
        "carla": {"map": map_name, "endpoint": carla_endpoint},
        "obstacle_points": obstacle_geometry["points"],
        "obstacle_point_count": obstacle_geometry["point_count"],
        "obstacle_point_provenance": obstacle_geometry,
        "coordinate_frame": {
            "obstacle_points": "CARLA world (x, y) metres",
            "ego_pose": (
                "CARLA world (x, y, z) metres; yaw_rad = radians(yaw_deg), "
                "CCW positive"
            ),
            "units": {"length": "m", "angle": "rad (yaw_rad) / deg (raw)"},
            "consistent_world_xy_frame": True,
        },
        "live_ego_pose": live_ego_pose,
        "target_bay": target_bay,
        "occupancy": occupancy,
        "boundary": boundary,
        "dynamic_actor_identity": dynamic_identity_block,
        "dynamic_actor_to_cell_attribution": dynamic_attribution_block,
        "dynamic_attribution_evidence_digest": dynamic_attribution_block[
            "digest"
        ],
        "observation": {
            "scene_id": scene_id,
            "runtime_scene_id": runtime_state.runtime_scene_id,
            "captured_at_utc": captured_at_utc,
            "frame_before": capture.frame_before,
            "frame_after": capture.frame_after,
            "scene_revision": scene_revision,
            "constraints_snapshot_id": runtime_state.constraints.snapshot_id,
            "runtime_snapshot_id": runtime_state.runtime_snapshot.snapshot_id,
            "association_status": runtime_state.association_status,
            "is_valid_runtime_state": runtime_state.is_valid_runtime_state,
            "source_paths": dict(source_paths or {}),
            "provenance": dict(provenance or {}),
        },
        "unknown_fields": sorted(set(unknown_fields)),
        "unknowns_policy": (
            "missing or unverified fields stay UNKNOWN; no boundary, "
            "occupancy or ego value is fabricated"
        ),
        "non_claims": [
            "Live scene input for planning only; no vehicle motion or Kernel authorization.",
            "UNKNOWN occupancy/boundary evidence is preserved and never promoted to CLEAR or VACANT.",
            "Obstacle points are sampled KNOWN_OBSTACLE grid-cell corners, not a complete occupancy grid.",
            "Dynamic actor attribution is visible in the WP2-R2 input; the current planner does not consume it.",
            "Actor AABB overlap is not a semantic lidar surface hit and never upgrades UNKNOWN.",
        ],
    }
