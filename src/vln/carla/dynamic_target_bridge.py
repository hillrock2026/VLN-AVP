"""Evidence-gated bridge from live discovery candidates to production targets.

CAP-SIM-LOOP-17 WP2. A discovered open-scene candidate may only become a
production binding target when its evidence chain is complete and current:

    discovery record
      -> identity + geometry evidence
      -> occupancy evidence (CLEAR_AT_TESTED_QUERY, never VACANT)
      -> freshness within the occupancy TTL
      -> direction constraint via the production ``classify_side``
      -> entry evidence from the discovered approach
      -> descriptor built by the measured-payload factory (same path as the
         static east11 descriptor)
      -> registration into the process-local descriptor/profile/entity
         registries the production binder and planner already read.

Every gate is fail-closed: one rejected field rejects the whole bridge with a
reason code, and nothing is registered. Occupancy CLEAR is never promoted to
VACANT; the production multi-view binding stays the only VACANT authority.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.parking_entities import (
    BayEntity,
    EgoPose2D,
    classify_side,
    register_dynamic_bay_entity,
)
from vln.carla.parking_geometry import point_in_polygon
from vln.carla.parking_target_descriptor import (
    ParkingTargetDescriptor,
    _descriptor_from_measured_payloads,
    register_dynamic_descriptor,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentTolerances
from vln.carla.target_profiles import ParkingTargetProfile, register_dynamic_profile

OCCUPANCY_CLEAR = "CLEAR_AT_TESTED_QUERY"
OCCUPANCY_TTL_S = 900.0
CAPTURE_SKEW_LIMIT_S = 900.0
#: Minimum bay envelope: production footprint plus the painted-line margin.
_MIN_LENGTH_M = 2.0 * PARKING_FOOTPRINT.half_length + 0.10
_MIN_WIDTH_M = 2.0 * PARKING_FOOTPRINT.half_width + 0.10
_VALID_OPEN_SIDES = frozenset({"front", "back", "left", "right"})


class BridgeRejected(ValueError):
    """One discovery candidate failed a bridge gate; nothing is registered."""

    def __init__(self, reason: str, detail: str = "") -> None:
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason = reason
        self.detail = detail


def _require(condition: bool, reason: str, detail: str = "") -> None:
    if not condition:
        raise BridgeRejected(reason, detail)


def _parse_utc(value: object, field: str) -> datetime:
    _require(isinstance(value, str) and value.strip(), "OCCUPANCY_EVIDENCE_MISSING", field)
    try:
        parsed = datetime.fromisoformat(str(value))
    except ValueError as error:
        raise BridgeRejected(
            "OCCUPANCY_EVIDENCE_MISSING", f"{field} is not ISO-8601: {error}"
        ) from None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed


def _polygon_points(payload: object, field: str) -> tuple[tuple[float, float], ...]:
    _require(
        isinstance(payload, (list, tuple)) and len(payload) >= 4,
        "GEOMETRY_MISSING",
        f"{field} needs at least four points",
    )
    points = []
    for index, point in enumerate(payload):
        _require(
            isinstance(point, (list, tuple)) and len(point) == 2
            and all(isinstance(value, (int, float)) and math.isfinite(value) for value in point),
            "GEOMETRY_MISSING",
            f"{field}[{index}] must be a finite (x, y) pair",
        )
        points.append((float(point[0]), float(point[1])))
    return tuple(points)


def _side_normal(side: str, heading_deg: float) -> tuple[float, float]:
    yaw = math.radians(heading_deg)
    lon = (math.cos(yaw), math.sin(yaw))
    lat = (-math.sin(yaw), math.cos(yaw))
    if side == "front":
        return lon
    if side == "back":
        return (-lon[0], -lon[1])
    if side == "right":
        return lat
    if side == "left":
        return (-lat[0], -lat[1])
    raise BridgeRejected("GEOMETRY_MISSING", f"unknown open side {side!r}")


def _edge_for_normal(
    polygon: Sequence[tuple[float, float]], outward: tuple[float, float]
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Polygon edge on the extreme outward projection of ``outward``."""

    scores = [
        (point[0] * outward[0] + point[1] * outward[1], index, point)
        for index, point in enumerate(polygon)
    ]
    # the open-side edge has the LARGEST projection onto the outward normal
    scores.sort(key=lambda item: (-item[0], item[1]))
    top = scores[0]
    runner = min(
        (item for item in scores[1:] if item[0] >= top[0] - 1e-6),
        key=lambda item: item[1],
        default=top,
    )
    return (runner[2], top[2]) if runner[1] < top[1] else (top[2], runner[2])


@dataclass(frozen=True)
class BridgedTarget:
    """A validated discovery candidate ready for production registration."""

    bay_id: str
    slot_node_id: str
    target_id: str
    source_target_id: str
    source_candidate_id: str
    snapshot_id: str
    scene_id: str
    map_name: str
    polygon: tuple[tuple[float, float], ...]
    center: tuple[float, float]
    heading_deg: float
    open_side: str
    entry_heading_deg: float
    mouth_xy: tuple[float, float]
    standoff_m: float
    occupancy_captured_at: str
    occupancy_capture_skew_s: float
    side: str
    side_bearing_deg: float
    side_distance_m: float
    bridge_reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.dynamic_target_bridge.bridged_target.v1",
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "target_id": self.target_id,
            "source": {
                "target_id": self.source_target_id,
                "candidate_id": self.source_candidate_id,
                "snapshot_id": self.snapshot_id,
                "scene_id": self.scene_id,
                "map_name": self.map_name,
            },
            "geometry": {
                "slot_polygon": [[x, y] for x, y in self.polygon],
                "center_xy_m": [self.center[0], self.center[1]],
                "heading_deg": self.heading_deg,
                "open_side": self.open_side,
                "entry_heading_deg": self.entry_heading_deg,
                "mouth_xy_m": [self.mouth_xy[0], self.mouth_xy[1]],
                "standoff_m": self.standoff_m,
            },
            "occupancy_evidence": {
                "status": OCCUPANCY_CLEAR,
                "captured_at_utc": self.occupancy_captured_at,
                "capture_skew_s": self.occupancy_capture_skew_s,
                "note": "CLEAR_AT_TESTED_QUERY is not VACANT",
            },
            "side_classification": {
                "side": self.side,
                "bearing_deg": round(self.side_bearing_deg, 6),
                "distance_m": round(self.side_distance_m, 6),
            },
            "bridge_reasons": list(self.bridge_reasons),
        }


def bridge_discovery_target(
    record: Mapping[str, Any],
    *,
    ego: EgoPose2D,
    side_constraint: str = "",
    now_utc: Optional[datetime] = None,
    occupancy_ttl_s: float = OCCUPANCY_TTL_S,
    capture_skew_limit_s: float = CAPTURE_SKEW_LIMIT_S,
) -> BridgedTarget:
    """Validate one discovery record and build a bridgeable target.

    Raises :class:`BridgeRejected` on the first failed gate.
    """

    now = now_utc or datetime.now(timezone.utc)
    reasons: list[str] = []

    _require(
        record.get("schema") == "vln.carla.parking_target_record.v1",
        "SCHEMA", f"unexpected schema {record.get('schema')!r}",
    )
    scene = record.get("scene")
    _require(isinstance(scene, Mapping), "IDENTITY", "scene block missing")
    source_target_id = str(record.get("target_id") or "")
    source_candidate_id = str(record.get("source_candidate_id") or "")
    snapshot_id = str(scene.get("snapshot_id") or "")
    scene_id = str(scene.get("scene_id") or "")
    map_name = str(scene.get("map_name") or "")
    _require(
        all(value.strip() for value in (source_target_id, source_candidate_id, snapshot_id, scene_id, map_name)),
        "IDENTITY", "target/candidate/snapshot/scene identity incomplete",
    )

    _require(record.get("target_status") == "VALID", "STATUS_NOT_VALID",
             f"target_status={record.get('target_status')!r}")
    for field in ("semantic_status", "geometric_status", "evidence_status"):
        _require(record.get(field) == "VALID", "STATUS_NOT_VALID",
                 f"{field}={record.get(field)!r}")

    geometry = record.get("geometry")
    _require(isinstance(geometry, Mapping), "GEOMETRY_MISSING", "geometry block missing")
    polygon = _polygon_points(geometry.get("polygon_xy_m"), "polygon_xy_m")
    center_payload = geometry.get("center_xy_m")
    _require(
        isinstance(center_payload, (list, tuple)) and len(center_payload) == 2
        and all(isinstance(value, (int, float)) and math.isfinite(value) for value in center_payload),
        "GEOMETRY_MISSING", "center_xy_m must be a finite (x, y) pair",
    )
    center = (float(center_payload[0]), float(center_payload[1]))
    heading_deg = float(geometry.get("heading_deg", float("nan")))
    _require(math.isfinite(heading_deg), "GEOMETRY_MISSING", "heading_deg must be finite")
    length_m = geometry.get("length_m")
    width_m = geometry.get("width_m")
    _require(
        isinstance(length_m, (int, float)) and length_m >= _MIN_LENGTH_M,
        "GEOMETRY_INCONSISTENT",
        f"length_m={length_m!r} < minimum {_MIN_LENGTH_M:.3f}",
    )
    _require(
        isinstance(width_m, (int, float)) and width_m >= _MIN_WIDTH_M,
        "GEOMETRY_INCONSISTENT",
        f"width_m={width_m!r} < minimum {_MIN_WIDTH_M:.3f}",
    )
    _require(
        point_in_polygon(center[0], center[1], polygon),
        "GEOMETRY_INCONSISTENT", "declared centre is outside the declared polygon",
    )
    _require(bool(geometry.get("support_validation")), "GEOMETRY_INCONSISTENT",
             "support validation failed at discovery time")
    approach_status = str(geometry.get("approach_status") or "")
    _require(
        approach_status == "CLEAR_OF_STATIC_GEOMETRY",
        "APPROACH_NOT_CLEAR", f"approach_status={approach_status!r}",
    )
    _require(bool(geometry.get("entry_axis_supported")), "ENTRY_AXIS_UNSUPPORTED",
             "discovery found no supported entry axis")
    open_side = str(geometry.get("open_side") or "")
    _require(open_side in _VALID_OPEN_SIDES, "GEOMETRY_MISSING",
             f"open_side={open_side!r}")
    approach_depth = geometry.get("approach_depth_m")
    _require(
        isinstance(approach_depth, (int, float)) and float(approach_depth) > 0.0,
        "GEOMETRY_MISSING", "approach_depth_m must be positive",
    )
    reasons.append(f"approach:{approach_status}")

    occupancy = record.get("occupancy")
    _require(isinstance(occupancy, Mapping), "OCCUPANCY_UNKNOWN",
             "occupancy block missing")
    occupancy_status = str(record.get("occupancy_status") or occupancy.get("status") or "")
    _require(
        occupancy_status == OCCUPANCY_CLEAR,
        "OCCUPANCY_UNKNOWN" if occupancy_status.upper() == "UNKNOWN"
        else "OCCUPANCY_NOT_CLEAR",
        f"occupancy_status={occupancy_status!r}",
    )
    evidence = record.get("evidence")
    _require(isinstance(evidence, Mapping), "OCCUPANCY_EVIDENCE_MISSING",
             "evidence block missing")
    captured_raw = evidence.get("occupancy_captured_at_utc")
    if not isinstance(captured_raw, str) or not captured_raw.strip():
        captured_raw = evidence.get("occupancy_captured_at")
    captured_at = _parse_utc(captured_raw, "evidence.occupancy_captured_at_utc")
    age_s = (now - captured_at).total_seconds()
    _require(
        0.0 <= age_s <= occupancy_ttl_s,
        "OCCUPANCY_STALE",
        f"evidence age {age_s:.1f}s exceeds TTL {occupancy_ttl_s:.0f}s",
    )
    skew = evidence.get("capture_skew_s")
    _require(
        isinstance(skew, (int, float)) and 0.0 <= float(skew) <= capture_skew_limit_s,
        "CAPTURE_SKEW_EXCEEDED", f"capture_skew_s={skew!r}",
    )
    _require(
        str(occupancy.get("capture_scene_id") or scene_id) == scene_id,
        "OCCUPANCY_EVIDENCE_MISSING",
        "occupancy evidence belongs to a different scene",
    )

    digest = hashlib.sha1(
        f"{source_target_id}|{snapshot_id}".encode("utf-8")
    ).hexdigest()[:8]
    bay_id = f"dyn-{digest}"
    entity = BayEntity(
        bay_id=bay_id,
        slot_node_id=f"{bay_id}_slot",
        polygon=polygon,
        center=center,
    )
    side, bearing, distance = classify_side(entity, ego)
    constraint = (side_constraint or "").strip().upper()
    _require(
        constraint in ("", "UNKNOWN", side),
        "SIDE_MISMATCH",
        f"candidate classifies {side} but the task constrains {constraint}",
    )

    outward = _side_normal(open_side, heading_deg)
    inward = (-outward[0], -outward[1])
    entry_heading_deg = math.degrees(math.atan2(inward[1], inward[0]))
    edge = _edge_for_normal(polygon, outward)
    mouth_xy = (
        0.5 * (edge[0][0] + edge[1][0]),
        0.5 * (edge[0][1] + edge[1][1]),
    )
    # EXP-05 alignment-consistency: the staging/reference must keep the whole
    # origin-referenced footprint outside the bay polygon with the Alignment
    # boundary tolerance at every staging-grid offset - the same measured
    # convention as the static east11 sibling of this bay family (standoff
    # 2.9 m for a 5.006 m footprint: entry_xy = the polygon mouth, reference
    # 2.9 m outside). The legacy 1.2 m cap put the 5.0 m vehicle's nose 1.3 m
    # inside the bay at staging and failed the production boundary gate.
    legacy_standoff_m = min(1.2, max(0.4, float(approach_depth) * 0.4))
    standoff_m = max(
        legacy_standoff_m,
        PARKING_FOOTPRINT.half_length
        + AlignmentTolerances().boundary_clearance_m
        + 0.2,
    )
    reasons.append(f"occupancy:{OCCUPANCY_CLEAR}@{captured_at.isoformat()}")
    reasons.append(f"side:{side}")

    return BridgedTarget(
        bay_id=bay_id,
        slot_node_id=f"{bay_id}_slot",
        target_id=bay_id,
        source_target_id=source_target_id,
        source_candidate_id=source_candidate_id,
        snapshot_id=snapshot_id,
        scene_id=scene_id,
        map_name=map_name,
        polygon=polygon,
        center=center,
        heading_deg=heading_deg,
        open_side=open_side,
        entry_heading_deg=entry_heading_deg,
        mouth_xy=mouth_xy,
        standoff_m=standoff_m,
        occupancy_captured_at=captured_at.isoformat(),
        occupancy_capture_skew_s=float(skew),
        side=side,
        side_bearing_deg=bearing,
        side_distance_m=distance,
        bridge_reasons=tuple(reasons),
    )


def _bay_payload(bridged: BridgedTarget) -> dict:
    xs = [point[0] for point in bridged.polygon]
    ys = [point[1] for point in bridged.polygon]
    yaw = math.radians(bridged.heading_deg)
    lon = (math.cos(yaw), math.sin(yaw))
    lat = (-math.sin(yaw), math.cos(yaw))
    return {
        "bay_id": bridged.bay_id,
        "slot_node_id": bridged.slot_node_id,
        "center_xy_m": [bridged.center[0], bridged.center[1]],
        "heading_deg": bridged.heading_deg,
        "longitudinal_axis": [lon[0], lon[1]],
        "lateral_axis": [lat[0], lat[1]],
        "envelope_m": {"x_m": [min(xs), max(xs)], "y_m": [min(ys), max(ys)]},
        "usable_region_m": {"x_m": [min(xs), max(xs)], "y_m": [min(ys), max(ys)]},
        "slot_polygon": [[x, y] for x, y in bridged.polygon],
        "target_pose": {
            "x_m": bridged.center[0],
            "y_m": bridged.center[1],
            "yaw_deg": bridged.heading_deg,
        },
        "footprint": {
            "half_length_m": PARKING_FOOTPRINT.half_length,
            "half_width_m": PARKING_FOOTPRINT.half_width,
            "length_m": 2.0 * PARKING_FOOTPRINT.half_length,
            "width_m": 2.0 * PARKING_FOOTPRINT.half_width,
            "front_margin_m": PARKING_FOOTPRINT.front_margin,
        },
        "boundary_segments": [],
        "wheel_stops": [],
        "sources": (
            f"discovery:{bridged.scene_id}",
            f"candidate:{bridged.source_candidate_id}",
        ),
        "unresolved": [],
        "verified_boundary": False,
    }


def _entry_payload(bridged: BridgedTarget) -> dict:
    xs = [point[0] for point in bridged.polygon]
    ys = [point[1] for point in bridged.polygon]
    margin = 1.0
    outward = _side_normal(bridged.open_side, bridged.heading_deg)
    inward = (-outward[0], -outward[1])
    staging_x = bridged.mouth_xy[0] + outward[0] * bridged.standoff_m
    staging_y = bridged.mouth_xy[1] + outward[1] * bridged.standoff_m
    # The staging reference is the standoff point outside the mouth (the
    # same semantics as the static descriptors: entry_xy - standoff*forward),
    # never the mouth itself: the mouth lies on the slot polygon edge and an
    # on-edge point fails the AlignmentTarget in-polygon rejection.
    reference_xy = (staging_x, staging_y)
    # The acceptance region must contain its own staging point, which sits
    # standoff_m beyond the mouth on the open side (plus the connector
    # search's endpoint tolerance, covered by margin); a plain margin < the
    # standoff would make the region geometrically unsatisfiable.
    outward_margin = bridged.standoff_m + margin
    x_min = min(xs) - (outward_margin if outward[0] < 0 else margin)
    x_max = max(xs) + (outward_margin if outward[0] > 0 else margin)
    y_min = min(ys) - (outward_margin if outward[1] < 0 else margin)
    y_max = max(ys) + (outward_margin if outward[1] > 0 else margin)
    open_direction = {
        "direction_id": f"{bridged.bay_id}_approach_end",
        "mouth_xy_m": [bridged.mouth_xy[0], bridged.mouth_xy[1]],
        "entry_heading_deg": bridged.entry_heading_deg,
        "boundary": {
            "edge_id": f"{bridged.bay_id}:open:{bridged.open_side}",
            "start_m": [bridged.polygon[0][0], bridged.polygon[0][1]],
            "end_m": [bridged.polygon[1][0], bridged.polygon[1][1]],
                    "kind": "open",
            "source": f"DISCOVERY:{bridged.snapshot_id}",
        },
        "mouth_segment_m": None,
        "source_object_ids": [],
        "face_status": "DISCOVERY_OPEN_SIDE",
        "legal": True,
        "reasons": [],
        "unverified": True,
    }
    return {
        "bay_id": bridged.bay_id,
        "status": "OK",
        "reasons": [],
        "directions": [
            open_direction,
            {
                "direction_id": f"{bridged.bay_id}_far_end",
                "mouth_xy_m": [
                    bridged.center[0] - inward[0],
                    bridged.center[1] - inward[1],
                ],
                "entry_heading_deg": (bridged.entry_heading_deg + 180.0) % 360.0,
                "boundary": None,
                "mouth_segment_m": None,
                "source_object_ids": [],
                "face_status": "DISCOVERY_FAR_SIDE",
                "legal": False,
                "reasons": ["no_measured_boundary_segment", "entry opposes open side"],
                "unverified": True,
            },
        ],
        "entry_candidates": [
            {
                "candidate_id": f"{bridged.bay_id}-entry-c1",
                "bay_id": bridged.bay_id,
                "direction": open_direction,
                "target_pose": {
                    "x_m": bridged.center[0],
                    "y_m": bridged.center[1],
                    "yaw_deg": bridged.heading_deg,
                },
                "reference_xy_m": [reference_xy[0], reference_xy[1]],
                "standoff_m": bridged.standoff_m,
                "standoffs_m": [bridged.standoff_m],
                "lateral_offsets_m": [0.0],
                "staging_endpoints": [
                    {
                        "endpoint_id": f"{bridged.bay_id}_mouth_staging",
                        "x": staging_x,
                        "y": staging_y,
                        "yaw_rad": math.radians(bridged.entry_heading_deg),
                        "standoff_m": bridged.standoff_m,
                        "lateral_m": 0.0,
                        "source": "discovery_clear_approach_envelope",
                    }
                ],
                "alignment_region_m": {
                    "x_m": [x_min, x_max],
                    "y_m": [y_min, y_max],
                },
                "slot_polygon": [[x, y] for x, y in bridged.polygon],
                "fully_outside_standoff_m": bridged.standoff_m,
                "fully_outside_pose_clear": True,
                "fully_outside_pose_detail": {
                    "source": "discovery approach_status CLEAR_OF_STATIC_GEOMETRY",
                },
                "geometry_status": "VALID",
                "unresolved": [],
                "sources": (
                    f"discovery:{bridged.scene_id}",
                    f"candidate:{bridged.source_candidate_id}",
                ),
            }
        ],
    }


def _occupancy_payload(bridged: BridgedTarget) -> dict:
    return {
        "capture": {
            "captured_at_utc": bridged.occupancy_captured_at,
            "capture_skew_s": bridged.occupancy_capture_skew_s,
            "status_counts": {"CLEAR_AT_TESTED_QUERY": 1},
            "scene_id": bridged.scene_id,
        },
        "status": OCCUPANCY_CLEAR,
        "source": "live-discovery",
    }


def register_bridged_target(
    bridged: BridgedTarget,
) -> tuple[ParkingTargetDescriptor, ParkingTargetProfile, BayEntity]:
    """Build and register descriptor, profile and entity for one bridge.

    Uses the same measured-payload factory as the static east11 descriptor,
    so the generated alignment/entry callables and every downstream consumer
    behave exactly as for a static registered target.
    """

    descriptor = register_dynamic_descriptor(
        _descriptor_from_measured_payloads(
            _bay_payload(bridged),
            _entry_payload(bridged),
            _occupancy_payload(bridged),
            target_id=bridged.target_id,
            bay_id=bridged.bay_id,
            slot_node_id=bridged.slot_node_id,
            map_name=bridged.map_name,
            geometry_provenance=(
                f"live-discovery:{bridged.snapshot_id}",
                f"live-discovery:{bridged.source_candidate_id}",
            ),
            occupancy_provenance=(
                f"live-discovery-occupancy:{bridged.occupancy_captured_at}",
            ),
        )
    )
    profile = register_dynamic_profile(descriptor)
    # EXP-05 attempt 17: the Entry driver resolves its fixed route through
    # ``profile.entry_route`` (select_profile_entry_route), not through the
    # registered selector. Give the dynamic profile the same straight sampled
    # variant the selector uses as its candidate zero: the measured
    # straight-in Entry is collinear through the mouth, and the mouth
    # waypoint's kink under real stop-pose jitter (~1.4 deg steering demand)
    # routed the production route into the per-direction steering-evidence
    # gate and left the driver with no execution-ready candidate. The
    # straight variant carries zero steering demand and is qualified by the
    # pooled closed-loop evidence. Static targets are untouched: only this
    # process-registered dynamic profile entry is replaced.
    from dataclasses import replace as _dc_replace  # noqa: PLC0415

    from vln.carla.target_profile_factories import (  # noqa: PLC0415
        build_descriptor_entry_route,
    )
    from vln.carla.target_profiles import (  # noqa: PLC0415 - process-local
        PARKING_TARGET_PROFILES,
    )

    def _dynamic_straight_entry_route(
        *,
        task_id: str,
        actual_pose: Sequence[float],
        obstacle_points: Sequence[Sequence[float]] = (),
        tolerances=None,
        budget=None,
    ):
        return build_descriptor_entry_route(
            descriptor,
            task_id=task_id,
            actual_pose=actual_pose,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            include_mouth_waypoint=False,
        )

    profile = _dc_replace(profile, entry_route=_dynamic_straight_entry_route)
    PARKING_TARGET_PROFILES[
        (bridged.bay_id, bridged.slot_node_id)
    ] = profile
    entity = register_dynamic_bay_entity(
        BayEntity(
            bay_id=bridged.bay_id,
            slot_node_id=bridged.slot_node_id,
            polygon=bridged.polygon,
            center=bridged.center,
        )
    )
    # EXP-05: the live stage machine resolves Entry routes through the two
    # static registries (approach endpoint evaluation, Entry selection,
    # entry recovery). Register the descriptor-driven measured route under
    # this process-registered dynamic identity so every downstream consumer
    # behaves exactly as for a static target. The selected-route adapter is
    # the same production selection the static descriptor targets use:
    # the measured descriptor route is candidate zero, and the
    # recovery/replan branches search the same audited scene-derived
    # families with the fresh closed-loop evidence.
    # EXP-05 attempts 12/13 recorded two defects on the way here: the
    # earlier fail-closed adapter rejected the alignment Entry precondition
    # purely on the recovery flags (recover_from_rejection is the normal
    # mode whenever fresh evidence exists), and the mouth waypoint made the
    # "straight Entry" route non-straight under real stop-pose jitter
    # (0.255 deg steering demand), which routed it into the per-direction
    # steering-evidence gate (200 usable samples per direction) that no
    # bounded maneuver set at this spawn geometry can satisfy - a static
    # flow satisfies it only through its long drive to the bay. The
    # selected fixed route is therefore the exact straight segment from the
    # measured pose to the measured bay target (the mouth lies on it by
    # construction of the staging standoff); it carries zero steering
    # demand, so the reachability layer consumes the pooled closed-loop
    # evidence, exactly as for the static straight-in profiles. The
    # approach-side ENTRY_ROUTE_BUILDERS registration keeps the original
    # waypoint route byte-identical.
    from vln.carla.entry_scene import (  # noqa: PLC0415 - process-local
        ENTRY_ROUTE_BUILDERS,
        ENTRY_ROUTE_SELECTORS,
        _selected_entry_route,
    )
    from vln.carla.target_profile_factories import (  # noqa: PLC0415
        build_descriptor_alignment_target,
        build_descriptor_entry_route,
    )

    registry_key = (bridged.bay_id, bridged.slot_node_id)
    if registry_key not in ENTRY_ROUTE_BUILDERS:
        ENTRY_ROUTE_BUILDERS[registry_key] = profile.entry_route
    if registry_key not in ENTRY_ROUTE_SELECTORS:

        def _selected_dynamic_entry_route(
            *,
            task_id,
            actual_pose,
            obstacle_points=(),
            tolerances=None,
            budget=None,
            recover_from_rejection=False,
            recovery_evidence_mode="live",
            recovery_evidence_now_utc=None,
            recovery_evidence_expectation=None,
            recovery_closed_loop_evidence=None,
            include_alignment_replan=False,
            planning_only=False,
        ):
            fixed_route, fixed_audit = build_descriptor_entry_route(
                descriptor,
                task_id=task_id,
                actual_pose=actual_pose,
                obstacle_points=obstacle_points,
                tolerances=tolerances,
                budget=budget,
                include_mouth_waypoint=False,
            )

            def alignment_target_factory(**kwargs):
                return build_descriptor_alignment_target(
                    descriptor, **kwargs
                )

            return _selected_entry_route(
                task_id=task_id,
                actual_pose=(
                    float(actual_pose[0]),
                    float(actual_pose[1]),
                    float(actual_pose[2]),
                ),
                fixed_route=fixed_route,
                fixed_audit=fixed_audit,
                entry_xy=descriptor.entry_reference.entry_xy,
                slot_pose=descriptor.entry_reference.target_pose,
                bay_polygon=descriptor.bay_geometry.slot_polygon,
                alignment_target_factory=alignment_target_factory,
                obstacle_points=obstacle_points,
                tolerances=tolerances,
                budget=budget,
                recover_from_rejection=bool(recover_from_rejection),
                recovery_evidence_mode=recovery_evidence_mode,
                recovery_evidence_now_utc=recovery_evidence_now_utc,
                recovery_evidence_expectation=recovery_evidence_expectation,
                recovery_closed_loop_evidence=recovery_closed_loop_evidence,
                include_alignment_replan=bool(include_alignment_replan),
                planning_only=bool(planning_only),
            )

        _selected_dynamic_entry_route.__name__ = (
            f"{descriptor.target_id}_entry_route_selected"
        )
        ENTRY_ROUTE_SELECTORS[registry_key] = _selected_dynamic_entry_route
    return descriptor, profile, entity


def joint_plan_metadata(
    bridged: BridgedTarget,
    *,
    start_pose: Sequence[float],
    staging_pose: Sequence[float],
    poses: Sequence[Sequence[float]],
    endpoint_id: str,
    terminal_kind: str = "LINE",
) -> dict:
    """JointConnectorExecutionPlan metadata bound to one bridged identity.

    ``poses`` entries are ``(x, y, yaw_rad)`` triples (or ``(x, y)`` pairs,
    completed with the nearest declared pose yaw), matching the schema the
    production ``load_joint_connector_plan`` validates.
    """

    def _triple(pose: Sequence[float], fallback_yaw: float) -> list[float]:
        yaw = float(pose[2]) if len(pose) >= 3 else float(fallback_yaw)
        return [float(pose[0]), float(pose[1]), yaw]

    staging = _triple(staging_pose, 0.0)
    triples = [_triple(pose, staging[2]) for pose in poses]
    if not triples or triples[0][:2] != [float(start_pose[0]), float(start_pose[1])]:
        triples.insert(0, _triple(start_pose, staging[2]))
    if triples[-1][:2] != staging[:2]:
        triples.append(list(staging))
    return {
        "schema": "vln.carla.joint_connector_execution.v1",
        "candidate_id": f"{bridged.bay_id}:joint-c1",
        "endpoint_id": str(endpoint_id),
        "connector_planner": "vln.connector.discovery_bridge",
        "terminal_kind": str(terminal_kind),
        "start_pose": {
            "x": float(start_pose[0]),
            "y": float(start_pose[1]),
            "yaw_rad": float(triples[0][2]),
        },
        "staging_pose": {
            "x": staging[0],
            "y": staging[1],
            "yaw_rad": staging[2],
        },
        "poses": triples,
        "source": "live-discovery_bridge",
    }


def joint_plan_identity_matches(candidate_id: object, bridged: BridgedTarget) -> bool:
    """True when a joint plan was built for exactly this bridged target."""

    text = str(candidate_id or "")
    return text.split(":", 1)[0] == bridged.bay_id
