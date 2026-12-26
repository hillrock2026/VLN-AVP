"""CAP-SIM-LOOP-13-WP2-B: dynamic actor obstacle constraint for WP2-R2.

Consumes the verified live dynamic-actor evidence block produced by
``vln.carla.live_planning.build_live_scene_geometry_input``:

* ``dynamic_actor_identity.actor_geometry`` (ActorRecord geometry: footprint
  polygon, world AABB/OBB, identity, frame, timestamp);
* ``dynamic_actor_to_cell_attribution`` (provenance digest, frame provenance,
  attribution summary).

Non-ego actors become an independent obstacle constraint. Ego overlaps/hits
are ignored here (the ego is never an obstacle to itself); AABB/cell overlap
is never treated as a semantic lidar hit; unattributed/mixed/UNKNOWN cell
states keep their existing occupancy semantics and are reported, not
converted. A non-ego actor with incomplete geometry is an unresolved
constraint (UNKNOWN, fail closed), never CLEAR.

Collision checking is conservative polygon geometry: ego footprint at each
sampled pose plus the convex hull swept between consecutive poses against the
actor footprint polygon. It never widens an existing threshold; callers pass
the existing ``EntryTolerances.obstacle_clearance_m``.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.dynamic_hit_attribution import canonical_json_bytes
from vln.carla.parking_geometry import (
    Footprint,
    segment_to_segment_distance,
)

__all__ = [
    "DYNAMIC_OBSTACLE_CONSTRAINT_SCHEMA",
    "DYNAMIC_OBSTACLE_CHECK_SCHEMA",
    "DYNAMIC_EVIDENCE_CONSUMED",
    "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
    "STATUS_NOT_APPLICABLE",
    "STATUS_CLEAR",
    "STATUS_CONFLICT",
    "STATUS_UNKNOWN",
    "DynamicActorObstacle",
    "DynamicObstacleConstraint",
    "build_dynamic_obstacle_constraint",
    "polygon_polygon_clearance",
]

DYNAMIC_OBSTACLE_CONSTRAINT_SCHEMA = (
    "vln.carla.dynamic_obstacle_constraint.v1"
)
DYNAMIC_OBSTACLE_CHECK_SCHEMA = (
    "vln.carla.dynamic_obstacle_check.v1"
)
DYNAMIC_EVIDENCE_CONSUMED = "DYNAMIC_EVIDENCE_CONSUMED"
EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED = (
    "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED"
)

STATUS_NOT_APPLICABLE = "NOT_APPLICABLE"
STATUS_CLEAR = "CLEAR"
STATUS_CONFLICT = "CONFLICT"
STATUS_UNKNOWN = "UNKNOWN"

_EPS = 1e-9
_ATTRIBUTION_INPUT_SCHEMA = "vln.carla.live_scene_dynamic_attribution.v1"


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _polygon(
    raw: object, name: str
) -> tuple[tuple[float, float], ...]:
    if not isinstance(raw, (list, tuple)) or len(raw) < 3:
        raise ValueError(f"{name} needs at least three points")
    points: list[tuple[float, float]] = []
    for index, point in enumerate(raw):
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            raise ValueError(f"{name}[{index}] must be an (x, y) pair")
        points.append(
            (
                _finite(point[0], f"{name}[{index}].x"),
                _finite(point[1], f"{name}[{index}].y"),
            )
        )
    return tuple(points)


def _point_in_polygon(
    point: tuple[float, float],
    polygon: Sequence[tuple[float, float]],
) -> bool:
    x, y = point
    inside = False
    for index in range(len(polygon)):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % len(polygon)]
        if (y1 > y) != (y2 > y):
            x_cross = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_cross:
                inside = not inside
    return inside


def _convex_hull(
    points: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    unique = sorted(set(points))
    if len(unique) <= 2:
        return tuple(unique)

    def cross(
        origin: tuple[float, float],
        a: tuple[float, float],
        b: tuple[float, float],
    ) -> float:
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (
            a[1] - origin[1]
        ) * (b[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def polygon_polygon_clearance(
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
) -> float:
    """Minimum edge-to-edge clearance between two simple polygons (m)."""

    poly_a = tuple(first)
    poly_b = tuple(second)
    if len(poly_a) < 3 or len(poly_b) < 3:
        raise ValueError("polygon clearance needs two polygons")
    if any(_point_in_polygon(point, poly_b) for point in poly_a):
        return 0.0
    if any(_point_in_polygon(point, poly_a) for point in poly_b):
        return 0.0
    best = float("inf")
    for index_a in range(len(poly_a)):
        a1 = poly_a[index_a]
        a2 = poly_a[(index_a + 1) % len(poly_a)]
        for index_b in range(len(poly_b)):
            b1 = poly_b[index_b]
            b2 = poly_b[(index_b + 1) % len(poly_b)]
            distance = segment_to_segment_distance(
                a1[0], a1[1], a2[0], a2[1], b1[0], b1[1], b2[0], b2[1]
            )
            if distance < best:
                best = distance
                if best <= 0.0:
                    return 0.0
    return best


@dataclass(frozen=True)
class DynamicActorObstacle:
    actor_id: str
    type_id: str
    role_name: str
    kind: str
    footprint_xy_m: tuple[tuple[float, float], ...]
    world_aabb_m: Mapping[str, Any]
    world_location_m: Optional[Sequence[float]]
    world_rotation_deg: Optional[Sequence[float]]
    linear_velocity_mps: Optional[Sequence[float]]
    angular_velocity_deg_s: Optional[Sequence[float]]
    frame: Optional[int]
    captured_at_utc: str
    geometry_ref: str
    geometry_complete: bool
    semantic_hit_count: int = 0

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "type_id": self.type_id,
            "role_name": self.role_name,
            "kind": self.kind,
            "geometry_ref": self.geometry_ref,
            "geometry_complete": self.geometry_complete,
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "world_location_m": (
                None
                if self.world_location_m is None
                else list(self.world_location_m)
            ),
            "world_rotation_deg": (
                None
                if self.world_rotation_deg is None
                else list(self.world_rotation_deg)
            ),
            "world_aabb_m": dict(self.world_aabb_m),
            "footprint_xy_m": [
                [round(x, 6), round(y, 6)]
                for x, y in self.footprint_xy_m
            ],
            "linear_velocity_mps": (
                None
                if self.linear_velocity_mps is None
                else list(self.linear_velocity_mps)
            ),
            "angular_velocity_deg_s": (
                None
                if self.angular_velocity_deg_s is None
                else list(self.angular_velocity_deg_s)
            ),
            "semantic_hit_count": int(self.semantic_hit_count),
            "collision_geometry_note": (
                "footprint polygon is the actor's measured ground box "
                "projection; AABB/cell overlap is not a semantic lidar hit"
            ),
        }


class DynamicObstacleConstraint:
    """Independent non-ego dynamic obstacle constraint + usage tracker."""

    def __init__(
        self,
        *,
        actors: Sequence[DynamicActorObstacle],
        unresolved_actor_ids: Sequence[str],
        evidence_digest: Optional[str],
        evidence_status: str,
        probe_valid: Optional[bool],
        frame_provenance_status: Optional[str],
        evidence_frame_before: Optional[int],
        evidence_frame_after: Optional[int],
        capture_frame_before: Optional[int],
        capture_frame_after: Optional[int],
        captured_at_utc: Optional[str],
        attribution_state_counts: Mapping[str, int],
        attribution_classification_counts: Mapping[str, int],
        unresolved_cell_count: int,
        evidence_reasons: Sequence[str],
        trusted: bool,
    ) -> None:
        self.actors = tuple(actors)
        self.unresolved_actor_ids = tuple(unresolved_actor_ids)
        self.evidence_digest = evidence_digest
        self.evidence_status = str(evidence_status)
        self.probe_valid = probe_valid
        self.frame_provenance_status = frame_provenance_status
        self.evidence_frame_before = evidence_frame_before
        self.evidence_frame_after = evidence_frame_after
        self.capture_frame_before = capture_frame_before
        self.capture_frame_after = capture_frame_after
        self.captured_at_utc = captured_at_utc
        self.attribution_state_counts = dict(attribution_state_counts)
        self.attribution_classification_counts = dict(
            attribution_classification_counts
        )
        self.unresolved_cell_count = int(unresolved_cell_count)
        self.evidence_reasons = tuple(evidence_reasons)
        self.trusted = bool(trusted)
        self.usage: dict[str, Any] = {
            "check_count": 0,
            "scope_counts": {},
            "candidate_ids": set(),
            "actor_ids": set(),
            "conflicting_actor_ids": set(),
            "evaluated_pose_count": 0,
            "swept_pair_count": 0,
            "conflict_check_count": 0,
            "unknown_check_count": 0,
            "rejection_reasons": [],
        }

    # ------------------------------------------------------------------ #
    # Metadata
    # ------------------------------------------------------------------ #

    @property
    def actor_count(self) -> int:
        return len(self.actors)

    def cache_key(self) -> dict:
        return {
            "schema": DYNAMIC_OBSTACLE_CONSTRAINT_SCHEMA,
            "trusted": self.trusted,
            "evidence_digest": self.evidence_digest,
            "evidence_status": self.evidence_status,
            "probe_valid": self.probe_valid,
            "frame_provenance_status": self.frame_provenance_status,
            "evidence_frame_before": self.evidence_frame_before,
            "evidence_frame_after": self.evidence_frame_after,
            "capture_frame_before": self.capture_frame_before,
            "capture_frame_after": self.capture_frame_after,
            "unresolved_actor_ids": list(self.unresolved_actor_ids),
            "actors": [
                {
                    "actor_id": actor.actor_id,
                    "type_id": actor.type_id,
                    "geometry_ref": actor.geometry_ref,
                    "footprint_xy_m": [
                        [round(x, 6), round(y, 6)]
                        for x, y in actor.footprint_xy_m
                    ],
                }
                for actor in self.actors
            ],
        }

    def base_metadata(self) -> dict:
        return {
            "schema": DYNAMIC_OBSTACLE_CONSTRAINT_SCHEMA,
            "trusted": self.trusted,
            "evidence_status": self.evidence_status,
            "evidence_digest": self.evidence_digest,
            "probe_valid": self.probe_valid,
            "frame_provenance_status": self.frame_provenance_status,
            "evidence_frame_before": self.evidence_frame_before,
            "evidence_frame_after": self.evidence_frame_after,
            "capture_frame_before": self.capture_frame_before,
            "capture_frame_after": self.capture_frame_after,
            "captured_at_utc": self.captured_at_utc,
            "actor_count": len(self.actors),
            "actors": [actor.to_metadata() for actor in self.actors],
            "unresolved_actor_ids": list(self.unresolved_actor_ids),
            "attribution_state_counts": dict(self.attribution_state_counts),
            "attribution_classification_counts": dict(
                self.attribution_classification_counts
            ),
            "unresolved_cell_count": self.unresolved_cell_count,
            "evidence_reasons": list(self.evidence_reasons),
            "non_claims": [
                "Dynamic actors constrain candidate geometry only; they are not a semantic lidar hit proof for any cell.",
                "Ego overlaps/hits are excluded from this constraint.",
                "UNKNOWN/unattributed/mixed cells keep their existing occupancy semantics.",
            ],
        }

    def consumption_summary(self) -> dict:
        usage = self.usage
        consumed = bool(usage["check_count"] > 0)
        reason_counts: dict[str, int] = {}
        for reason in usage["rejection_reasons"]:
            key = str(reason).split(":", 1)[0]
            reason_counts[key] = reason_counts.get(key, 0) + 1
        return {
            **self.base_metadata(),
            "planner_consumed": consumed,
            "consumption_status": (
                DYNAMIC_EVIDENCE_CONSUMED
                if consumed
                else EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED
            ),
            "usage": {
                "check_count": int(usage["check_count"]),
                "scope_counts": dict(sorted(usage["scope_counts"].items())),
                "candidate_count": len(usage["candidate_ids"]),
                "candidate_ids": sorted(usage["candidate_ids"])[:50],
                "checked_actor_ids": sorted(usage["actor_ids"]),
                "conflicting_actor_ids": sorted(
                    usage["conflicting_actor_ids"]
                ),
                "evaluated_pose_count": int(usage["evaluated_pose_count"]),
                "swept_pair_count": int(usage["swept_pair_count"]),
                "conflict_check_count": int(
                    usage["conflict_check_count"]
                ),
                "unknown_check_count": int(usage["unknown_check_count"]),
                "rejection_reason_counts": dict(
                    sorted(reason_counts.items())
                ),
            },
        }

    # ------------------------------------------------------------------ #
    # Checks
    # ------------------------------------------------------------------ #

    def _evidence_ids(self) -> list[str]:
        ids = [actor.geometry_ref for actor in self.actors]
        ids.extend(f"unresolved:{aid}" for aid in self.unresolved_actor_ids)
        if self.evidence_digest:
            ids.append(f"probe_evidence:{self.evidence_digest}")
        return ids

    def _record_usage(
        self,
        *,
        scope: str,
        report: dict,
        candidate_id: Optional[str],
    ) -> None:
        usage = self.usage
        usage["check_count"] += 1
        usage["scope_counts"][scope] = (
            usage["scope_counts"].get(scope, 0) + 1
        )
        if candidate_id:
            usage["candidate_ids"].add(str(candidate_id))
        for actor in self.actors:
            usage["actor_ids"].add(actor.actor_id)
        for actor_id in self.unresolved_actor_ids:
            usage["actor_ids"].add(str(actor_id))
        for actor_id in report.get("conflicting_actor_ids") or ():
            usage["conflicting_actor_ids"].add(str(actor_id))
        usage["evaluated_pose_count"] += int(
            report.get("pose_count") or 0
        )
        usage["swept_pair_count"] += int(
            report.get("swept_pair_count") or 0
        )
        if report["status"] == STATUS_CONFLICT:
            usage["conflict_check_count"] += 1
        elif report["status"] == STATUS_UNKNOWN:
            usage["unknown_check_count"] += 1
        for reason in report.get("reasons") or ():
            if len(usage["rejection_reasons"]) < 200:
                usage["rejection_reasons"].append(str(reason))

    def _base_report(
        self,
        *,
        scope: str,
        required_clearance_m: float,
        pose_count: int,
        swept_pair_count: int,
    ) -> dict:
        return {
            "schema": DYNAMIC_OBSTACLE_CHECK_SCHEMA,
            "scope": scope,
            "status": STATUS_CLEAR,
            "consumed": True,
            "planner_consumed": True,
            "trusted": self.trusted,
            "evidence_digest": self.evidence_digest,
            "evidence_status": self.evidence_status,
            "evidence_frame_before": self.evidence_frame_before,
            "evidence_frame_after": self.evidence_frame_after,
            "capture_frame_before": self.capture_frame_before,
            "capture_frame_after": self.capture_frame_after,
            "evidence_captured_at_utc": self.captured_at_utc,
            "evidence_ids": self._evidence_ids(),
            "checked_actor_ids": [actor.actor_id for actor in self.actors],
            "unresolved_actor_ids": list(self.unresolved_actor_ids),
            "conflicting_actor_ids": [],
            "required_clearance_m": round(float(required_clearance_m), 6),
            "min_clearance_m": None,
            "worst": None,
            "pose_count": int(pose_count),
            "swept_pair_count": int(swept_pair_count),
            "reasons": [],
            "aabb_overlap_note": (
                "collision uses actor footprint polygons and ego footprint "
                "poses; AABB/cell overlap is not used as a hit"
            ),
        }

    def check_poses(
        self,
        poses: Sequence[Sequence[float]],
        footprint: Footprint,
        *,
        required_clearance_m: float,
        scope: str = "trajectory",
        candidate_id: Optional[str] = None,
        swept: bool = True,
    ) -> dict:
        if not isinstance(footprint, Footprint):
            raise TypeError("footprint must be a Footprint")
        tolerance = _finite(required_clearance_m, "required_clearance_m")
        if tolerance < 0.0:
            raise ValueError("required_clearance_m must be non-negative")
        normalized: list[tuple[float, float, float]] = []
        for index, pose in enumerate(poses):
            if len(pose) < 3:
                raise ValueError(f"pose[{index}] must be (x, y, yaw)")
            normalized.append(
                (
                    _finite(pose[0], f"pose[{index}].x"),
                    _finite(pose[1], f"pose[{index}].y"),
                    _finite(pose[2], f"pose[{index}].yaw"),
                )
            )
        pair_count = (
            max(0, len(normalized) - 1) if swept and normalized else 0
        )
        report = self._base_report(
            scope=scope,
            required_clearance_m=tolerance,
            pose_count=len(normalized),
            swept_pair_count=pair_count,
        )
        reasons: list[str] = []
        if not self.trusted:
            reasons.append(
                "dynamic_obstacle_evidence_not_verified:"
                + (self.evidence_status or "UNKNOWN")
            )
        for actor_id in self.unresolved_actor_ids:
            reasons.append(
                f"dynamic_obstacle_geometry_incomplete:{actor_id}"
            )
        if not normalized:
            reasons.append("dynamic_obstacle_check_no_poses")
        worst: Optional[dict] = None
        if self.actors and normalized:
            best = float("inf")
            actor_worst: dict[str, tuple[float, dict]] = {}
            for actor in self.actors:
                for x, y, yaw in normalized:
                    corners = tuple(
                        footprint.corners(x, y, yaw)
                    )
                    clearance = polygon_polygon_clearance(
                        corners, actor.footprint_xy_m
                    )
                    if clearance < best:
                        best = clearance
                        worst = {
                            "actor_id": actor.actor_id,
                            "geometry_ref": actor.geometry_ref,
                            "pose": {
                                "x": round(x, 4),
                                "y": round(y, 4),
                                "yaw_deg": round(math.degrees(yaw), 4),
                            },
                            "clearance_m": round(clearance, 4),
                            "kind": "pose_footprint",
                        }
                    previous = actor_worst.get(actor.actor_id)
                    if previous is None or clearance < previous[0]:
                        actor_worst[actor.actor_id] = (
                            clearance,
                            {
                                "pose": {
                                    "x": round(x, 4),
                                    "y": round(y, 4),
                                    "yaw_deg": round(
                                        math.degrees(yaw), 4
                                    ),
                                },
                                "clearance_m": round(clearance, 4),
                                "kind": "pose_footprint",
                            },
                        )
            if swept and len(normalized) >= 2:
                for index in range(len(normalized) - 1):
                    x_a, y_a, yaw_a = normalized[index]
                    x_b, y_b, yaw_b = normalized[index + 1]
                    hull = _convex_hull(
                        tuple(footprint.corners(x_a, y_a, yaw_a))
                        + tuple(footprint.corners(x_b, y_b, yaw_b))
                    )
                    if len(hull) < 3:
                        continue
                    for actor in self.actors:
                        clearance = polygon_polygon_clearance(
                            hull, actor.footprint_xy_m
                        )
                        if clearance < best:
                            best = clearance
                            worst = {
                                "actor_id": actor.actor_id,
                                "geometry_ref": actor.geometry_ref,
                                "pose_pair_index": index,
                                "clearance_m": round(clearance, 4),
                                "kind": "swept_hull",
                            }
                        previous = actor_worst.get(actor.actor_id)
                        if previous is None or clearance < previous[0]:
                            actor_worst[actor.actor_id] = (
                                clearance,
                                {
                                    "pose_pair_index": index,
                                    "clearance_m": round(clearance, 4),
                                    "kind": "swept_hull",
                                },
                            )
            conflicting = sorted(
                actor_id
                for actor_id, (clearance, _detail) in actor_worst.items()
                if clearance < tolerance - _EPS
            )
            report["conflicting_actor_ids"] = conflicting
            if best != float("inf"):
                report["min_clearance_m"] = round(best, 4)
                report["worst"] = worst
            for actor_id in conflicting:
                clearance, detail = actor_worst[actor_id]
                reasons.append(
                    f"dynamic_obstacle_clearance:actor:{actor_id}:"
                    f"{clearance:.3f}m<{tolerance:.3f}m"
                    f":{detail.get('kind')}"
                )
        if reasons:
            report["status"] = (
                STATUS_CONFLICT
                if report["conflicting_actor_ids"]
                else STATUS_UNKNOWN
            )
        report["reasons"] = list(dict.fromkeys(reasons))
        self._record_usage(scope=scope, report=report, candidate_id=candidate_id)
        return report

    def check_route(self, route: Any, footprint: Footprint, *,
                    required_clearance_m: float,
                    scope: str = "entry_route",
                    candidate_id: Optional[str] = None,
                    sample_step_m: float = 0.10) -> dict:
        if route is None:
            report = self._base_report(
                scope=scope,
                required_clearance_m=float(required_clearance_m),
                pose_count=0,
                swept_pair_count=0,
            )
            report["status"] = STATUS_UNKNOWN
            report["reasons"] = ["dynamic_obstacle_route_missing"]
            self._record_usage(
                scope=scope, report=report, candidate_id=candidate_id
            )
            return report
        raw_points = getattr(route, "points", route)
        points = [
            (_finite(point[0], "route.x"), _finite(point[1], "route.y"))
            for point in (raw_points or ())
            if isinstance(point, (list, tuple)) and len(point) >= 2
        ]
        if len(points) < 2:
            report = self._base_report(
                scope=scope,
                required_clearance_m=float(required_clearance_m),
                pose_count=0,
                swept_pair_count=0,
            )
            report["status"] = STATUS_UNKNOWN
            report["reasons"] = ["dynamic_obstacle_route_points_insufficient"]
            self._record_usage(
                scope=scope, report=report, candidate_id=candidate_id
            )
            return report
        step = _finite(sample_step_m, "sample_step_m")
        if step <= 0.0:
            raise ValueError("sample_step_m must be positive")
        poses: list[tuple[float, float, float]] = []
        for index in range(len(points) - 1):
            ax, ay = points[index]
            bx, by = points[index + 1]
            length = math.hypot(bx - ax, by - ay)
            if length <= 1e-9:
                continue
            heading = math.atan2(by - ay, bx - ax)
            count = max(1, int(math.ceil(length / step)))
            start = 0 if not poses else 1
            for step_index in range(start, count + 1):
                fraction = step_index / count
                poses.append(
                    (
                        ax + (bx - ax) * fraction,
                        ay + (by - ay) * fraction,
                        heading,
                    )
                )
        return self.check_poses(
            poses,
            footprint,
            required_clearance_m=required_clearance_m,
            scope=scope,
            candidate_id=candidate_id,
            swept=True,
        )


def build_dynamic_obstacle_constraint(
    scene_input: Mapping[str, Any],
) -> Optional[DynamicObstacleConstraint]:
    """Build the constraint from a live scene input; None if no block exists.

    A present but unverified/invalid block still yields a constraint with
    ``trusted=False`` so candidate checks fail closed instead of silently
    falling back to the pre-dynamic behaviour.
    """

    if not isinstance(scene_input, Mapping):
        return None
    identity = scene_input.get("dynamic_actor_identity")
    attribution = scene_input.get("dynamic_actor_to_cell_attribution")
    if not isinstance(identity, Mapping) and not isinstance(
        attribution, Mapping
    ):
        return None
    identity_map = identity if isinstance(identity, Mapping) else {}
    attribution_map = (
        attribution if isinstance(attribution, Mapping) else {}
    )
    reasons: list[str] = []
    trusted = True
    schema_ok = (
        attribution_map.get("schema") == _ATTRIBUTION_INPUT_SCHEMA
        and bool(attribution_map)
    )
    if not schema_ok:
        trusted = False
        reasons.append("dynamic_attribution_schema_missing_or_mismatch")
    digest_recorded = attribution_map.get("digest")
    digest_expected = scene_input.get("dynamic_attribution_evidence_digest")
    evidence_digest = (
        digest_recorded if isinstance(digest_recorded, str) else None
    )
    if schema_ok:
        body = {
            key: value
            for key, value in attribution_map.items()
            if key != "digest"
        }
        try:
            recomputed = hashlib.sha256(
                canonical_json_bytes(body)
            ).hexdigest()
        except Exception as error:  # noqa: BLE001
            recomputed = None
            reasons.append(
                f"dynamic_attribution_digest_recompute_failed:"
                f"{type(error).__name__}:{error}"
            )
        if recomputed != digest_recorded:
            trusted = False
            reasons.append("dynamic_attribution_digest_mismatch")
        if (
            digest_expected is not None
            and digest_recorded is not None
            and str(digest_expected) != str(digest_recorded)
        ):
            trusted = False
            reasons.append("dynamic_attribution_top_level_digest_mismatch")
    probe_valid = identity_map.get("probe_valid")
    if identity_map.get("evidence_present") is not True:
        trusted = False
        reasons.append("dynamic_identity_evidence_missing")
    if probe_valid is not True:
        trusted = False
        reasons.append("dynamic_identity_probe_invalid")
    frame_provenance = attribution_map.get("frame_provenance")
    if not isinstance(frame_provenance, Mapping):
        frame_provenance = identity_map.get("frame_provenance")
    provenance_status = (
        None
        if not isinstance(frame_provenance, Mapping)
        else frame_provenance.get("status")
    )
    if provenance_status != "VALID":
        trusted = False
        reasons.append("dynamic_frame_provenance_not_valid")
    capture_before = attribution_map.get("capture_frame_before")
    capture_after = attribution_map.get("capture_frame_after")
    if capture_before != capture_after:
        trusted = False
        reasons.append("dynamic_capture_frame_window_unstable")
    if not identity_map.get("actor_geometry") and not (
        (identity_map.get("actor_identity_summary") or {}).get("actors")
        if isinstance(identity_map.get("actor_identity_summary"), Mapping)
        else None
    ):
        trusted = False
        reasons.append("dynamic_actor_geometry_missing")

    geometry_records = identity_map.get("actor_geometry")
    if not isinstance(geometry_records, (list, tuple)):
        geometry_records = (
            (identity_map.get("actor_identity_summary") or {}).get(
                "actors"
            )
            if isinstance(identity_map.get("actor_identity_summary"), Mapping)
            else ()
        )
    hit_counts = (
        (identity_map.get("hit_evidence_summary") or {}).get(
            "hit_actor_counts"
        )
        if isinstance(identity_map.get("hit_evidence_summary"), Mapping)
        else {}
    )
    hit_counts = hit_counts if isinstance(hit_counts, Mapping) else {}
    actors: list[DynamicActorObstacle] = []
    unresolved: list[str] = []
    for index, record in enumerate(geometry_records or ()):
        if not isinstance(record, Mapping):
            unresolved.append(f"invalid_record_{index}")
            continue
        actor_id = record.get("actor_id")
        if actor_id is None:
            unresolved.append(f"missing_actor_id_{index}")
            continue
        actor_id_text = str(actor_id)
        if record.get("is_ego") is True:
            continue
        geometry_complete = bool(record.get("geometry_complete"))
        try:
            footprint = _polygon(
                record.get("ground_footprint_xy_m"),
                f"actor:{actor_id_text}.ground_footprint_xy_m",
            )
        except ValueError as error:
            unresolved.append(actor_id_text)
            reasons.append(
                f"actor_geometry_incomplete:{actor_id_text}:"
                f"{type(error).__name__}"
            )
            continue
        if not geometry_complete:
            unresolved.append(actor_id_text)
            reasons.append(f"actor_geometry_incomplete:{actor_id_text}")
            continue
        world_box = record.get("world_bounding_box")
        world_aabb = {}
        if isinstance(world_box, Mapping):
            world_aabb = {
                "x_span_m": world_box.get("x_span_m"),
                "y_span_m": world_box.get("y_span_m"),
                "z_span_m": world_box.get("z_span_m"),
                "center_m": world_box.get("center_m"),
                "half_extent_m": world_box.get("half_extent_m"),
                "rotation_deg": world_box.get("rotation_deg"),
            }
        semantic_hits = 0
        try:
            semantic_hits = int(hit_counts.get(actor_id_text, 0))
        except (TypeError, ValueError):
            semantic_hits = 0
        actors.append(
            DynamicActorObstacle(
                actor_id=actor_id_text,
                type_id=str(record.get("type_id") or ""),
                role_name=str(record.get("role_name") or ""),
                kind=str(record.get("kind") or "UNKNOWN"),
                footprint_xy_m=footprint,
                world_aabb_m=world_aabb,
                world_location_m=record.get("world_location_m"),
                world_rotation_deg=record.get("world_rotation_deg"),
                linear_velocity_mps=record.get("linear_velocity_mps"),
                angular_velocity_deg_s=record.get(
                    "angular_velocity_deg_s"
                ),
                frame=(
                    None
                    if record.get("frame") is None
                    else int(record["frame"])
                ),
                captured_at_utc=str(record.get("captured_at_utc") or ""),
                geometry_ref=str(
                    record.get("geometry_ref") or f"actor:{actor_id_text}"
                ),
                geometry_complete=geometry_complete,
                semantic_hit_count=semantic_hits,
            )
        )
    state_counts = attribution_map.get("identity_evidence_state_counts")
    classification_counts = attribution_map.get(
        "dynamic_hit_attribution_classification_counts"
    )
    return DynamicObstacleConstraint(
        actors=actors,
        unresolved_actor_ids=sorted(set(unresolved)),
        evidence_digest=evidence_digest,
        evidence_status=str(
            attribution_map.get("status")
            or identity_map.get("status")
            or "UNKNOWN"
        ),
        probe_valid=(
            None if probe_valid is None else bool(probe_valid)
        ),
        frame_provenance_status=(
            None if provenance_status is None else str(provenance_status)
        ),
        evidence_frame_before=attribution_map.get("evidence_frame_before"),
        evidence_frame_after=attribution_map.get("evidence_frame_after"),
        capture_frame_before=capture_before,
        capture_frame_after=capture_after,
        captured_at_utc=attribution_map.get("evidence_captured_at_utc"),
        attribution_state_counts=(
            dict(state_counts) if isinstance(state_counts, Mapping) else {}
        ),
        attribution_classification_counts=(
            dict(classification_counts)
            if isinstance(classification_counts, Mapping)
            else {}
        ),
        unresolved_cell_count=int(
            attribution_map.get("remaining_unknown_cell_count") or 0
        ),
        evidence_reasons=reasons,
        trusted=trusted,
    )
