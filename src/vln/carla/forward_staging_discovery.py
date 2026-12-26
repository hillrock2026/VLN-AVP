"""CAP-SIM-LOOP-09: forward-feasible staging pose discovery.

Generates a diverse staging pose domain (alignment reference grid, forward
straight/arc/S families from the measured pose, and target-slot axis family),
applies a cheap forward-only restaging geometry/plan screen before any
production Entry selector call, reuses deterministic input-bound cache entries,
ranks candidates by joint forward/Entry/safety objectives, and records every
pose disposition with explicit forward/reverse/unknown classification.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.deterministic_cache import current_cache
from vln.carla.entry_maneuvers import (
    _screen_staging_pose,
    qualify_production_entry_route,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    evaluate_steering_evidence_validity,
)
from vln.carla.evidence_deadline import (
    deadline_snapshot,
    evidence_deadline_scope,
    raise_if_active_deadline_expired,
)
from vln.carla.performance_instrumentation import (
    fingerprint_payload,
    record_operation,
    traced_operation,
)
from vln.carla.reverse_staging_evaluation import obstacle_geometry_metadata
from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    MAX_STEER_EFF,
    WHEELBASE,
    _DEFAULT_RADIUS_FACTORS,
    derive_forward_only_reposition_maneuvers,
    plan_reposition,
)
from vln.carla.route_control import wrap_angle
from vln.carla.parking_geometry import footprint_clearance, footprint_polygon_clearance
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "FORWARD_FEASIBLE",
    "REVERSE_REQUIRED",
    "REVERSE_UNMEASURED",
    "GEOMETRICALLY_INFEASIBLE",
    "EXECUTION_SUPPORT_INSUFFICIENT",
    "UNKNOWN",
    "FORWARD_STAGING_DISCOVERY_SCHEMA",
    "discover_forward_staging_pose",
]

FORWARD_STAGING_DISCOVERY_SCHEMA = "vln.carla.forward_staging_discovery.v1"
FORWARD_FEASIBLE = "FORWARD_FEASIBLE"
REVERSE_REQUIRED = "REVERSE_REQUIRED"
REVERSE_UNMEASURED = "REVERSE_UNMEASURED"
GEOMETRICALLY_INFEASIBLE = "GEOMETRICALLY_INFEASIBLE"
EXECUTION_SUPPORT_INSUFFICIENT = "EXECUTION_SUPPORT_INSUFFICIENT"
UNKNOWN = "UNKNOWN"

FORWARD_SCREEN_ALGORITHM_VERSION = "cap_sim_loop_09.forward_screen.v1"
FORWARD_RECHECK_ALGORITHM_VERSION = "cap_sim_loop_09.forward_recheck.v1"
ENTRY_SCREEN_ALGORITHM_VERSION = "cap_sim_loop_09.entry_screen.v1"


def _pose_meta(pose: Sequence[float]) -> dict:
    return {
        "x": round(float(pose[0]), 4),
        "y": round(float(pose[1]), 4),
        "yaw_deg": round(math.degrees(float(pose[2])), 4),
    }


def _evidence_fingerprint(evidence: Any, validity: Any) -> dict:
    return {
        "source_id": getattr(evidence, "source_id", None),
        "captured_at": getattr(evidence, "captured_at", None),
        "support_envelope_deg": getattr(evidence, "support_envelope_deg", None),
        "response_ratio_low": getattr(evidence, "response_ratio_low", None),
        "response_ratio_median": getattr(evidence, "response_ratio_median", None),
        "response_ratio_high": getattr(evidence, "response_ratio_high", None),
        "max_observed_command": getattr(evidence, "max_observed_command", None),
        "high_command_sample_count": getattr(
            evidence, "high_command_sample_count", None
        ),
        "sample_count": getattr(evidence, "sample_count", None),
        "quality": getattr(evidence, "quality", None),
        "live_eligible": getattr(validity, "live_eligible", None),
        "max_age_s": getattr(validity, "max_age_s", None),
    }


def _generate_pose_records(
    *,
    current_pose: tuple[float, float, float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    reference_xy: Sequence[float],
    reference_heading_rad: float,
    lateral_offsets: Sequence[float],
    longitudinal_offsets: Sequence[float],
    heading_offsets_deg: Sequence[float],
    region_y_min: Optional[float],
    region_y_max: Optional[float],
) -> list[dict]:
    records: list[dict] = []
    seen: dict[tuple[int, int, int], dict] = {}

    def add(pose: tuple[float, float, float], family: str, **meta: Any) -> None:
        key = (
            round(pose[0] * 1000),
            round(pose[1] * 1000),
            round(math.degrees(pose[2]) * 1000),
        )
        if key in seen:
            return
        if region_y_min is not None and pose[1] < float(region_y_min) - 1e-9:
            return
        # The relocated Alignment target extends its north (y_max) and x
        # bounds over the measured reposition path; only the south boundary
        # y_min is never extended into the bay.
        record = {
            "pose": (float(pose[0]), float(pose[1]), float(pose[2])),
            "pose_meta": _pose_meta(pose),
            "staging_family": family,
            **meta,
        }
        seen[key] = record
        records.append(record)

    x0, y0, yaw0 = (float(v) for v in current_pose)
    forward0 = (math.cos(yaw0), math.sin(yaw0))
    left0 = (-math.sin(yaw0), math.cos(yaw0))
    rmin = WHEELBASE / math.tan(MAX_STEER_EFF)
    radii = tuple(float(f) * rmin for f in _DEFAULT_RADIUS_FACTORS)

    # 1. Alignment reference staging grid (compatibility / reverse baseline).
    # The measured reference pose is evaluated first so a bounded pose budget
    # never spends itself on far lateral offsets before the reference line.
    ref = (float(reference_xy[0]), float(reference_xy[1]))
    ref_heading = float(reference_heading_rad)
    ref_forward = (math.cos(ref_heading), math.sin(ref_heading))
    ref_left = (-math.sin(ref_heading), math.cos(ref_heading))
    reference_records: list[tuple[tuple, tuple[float, float, float], dict]] = []
    for longitudinal in longitudinal_offsets:
        for lateral in lateral_offsets:
            for heading_offset in heading_offsets_deg:
                x = ref[0] + ref_left[0] * float(lateral) - ref_forward[0] * float(longitudinal)
                y = ref[1] + ref_left[1] * float(lateral) - ref_forward[1] * float(longitudinal)
                pose = (x, y, ref_heading + math.radians(float(heading_offset)))
                abs_lat = abs(float(lateral))
                abs_lon = abs(float(longitudinal))
                abs_hdg = abs(float(heading_offset))
                priority = (
                    round(abs_lat + abs_lon, 9),
                    round(abs_hdg, 9),
                    abs_lat,
                    abs_lon,
                    float(longitudinal),
                    float(lateral),
                    float(heading_offset),
                )
                reference_records.append(
                    (
                        priority,
                        pose,
                        {
                            "longitudinal_offset_m": float(longitudinal),
                            "lateral_offset_m": float(lateral),
                            "heading_offset_deg": float(heading_offset),
                        },
                    )
                )
    reference_records.sort(key=lambda item: item[0])
    for _priority, pose, meta in reference_records:
        add(pose, "reference_grid", **meta)

    # 2. Straight forward poses along the measured heading.
    for distance in (0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0):
        add(
            (
                x0 + forward0[0] * distance,
                y0 + forward0[1] * distance,
                yaw0,
            ),
            "forward_straight",
            forward_distance_m=distance,
        )

    # 3. Forward arc endpoints (both steering signs, multiple radii).
    for radius in radii:
        for angle_deg in (
            -120.0, -90.0, -75.0, -60.0, -45.0, -30.0, -15.0,
            15.0, 30.0, 45.0, 60.0, 75.0, 90.0, 120.0,
        ):
            angle = math.radians(angle_deg)
            # Forward arc: signed radius selects left (+) or right (-) centre.
            sign = 1.0 if angle > 0.0 else -1.0
            x = x0 + sign * radius * (
                math.sin(yaw0 + angle) - math.sin(yaw0)
            )
            y = y0 - sign * radius * (
                math.cos(yaw0 + angle) - math.cos(yaw0)
            )
            add(
                (x, y, wrap_angle(yaw0 + angle)),
                "forward_arc",
                arc_radius_m=radius,
                arc_angle_deg=angle_deg,
            )

    # 4. Forward S-curve endpoints (heading preserved, lateral shift families).
    for radius in radii:
        for lateral in (-1.5, -1.0, -0.6, -0.3, 0.3, 0.6, 1.0, 1.5):
            ratio = abs(float(lateral)) / (2.0 * radius)
            if ratio >= 1.0 - 1e-9:
                continue
            psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
            if psi <= 1e-6:
                continue
            advance = 2.0 * radius * math.sin(psi)
            sign = 1.0 if lateral >= 0.0 else -1.0
            # Sign convention is irrelevant for generating both sides.
            shift = abs(float(lateral)) * sign
            add(
                (
                    x0 + forward0[0] * advance + left0[0] * shift,
                    y0 + forward0[1] * advance + left0[1] * shift,
                    yaw0,
                ),
                "forward_s_curve",
                s_radius_m=radius,
                lateral_shift_m=float(lateral),
                forward_advance_m=advance,
            )

    # 5. Target-slot axis family (behind the slot along its heading).
    tx, ty = float(target_pose[0]), float(target_pose[1])
    slot_heading = float(target_heading_rad)
    behind = (-math.cos(slot_heading), -math.sin(slot_heading))
    slot_left = (-math.sin(slot_heading), math.cos(slot_heading))
    for distance in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0):
        for lateral in (-0.4, -0.2, 0.0, 0.2, 0.4):
            for heading_offset in (0.0, -3.0, 3.0):
                x = tx + behind[0] * distance + slot_left[0] * lateral
                y = ty + behind[1] * distance + slot_left[1] * lateral
                add(
                    (
                        x,
                        y,
                        wrap_angle(slot_heading + math.radians(heading_offset)),
                    ),
                    "target_axis",
                    distance_behind_slot_m=distance,
                    lateral_offset_m=lateral,
                    heading_offset_deg=heading_offset,
                )

    return records


def _no_forward_classification(
    current_pose: Sequence[float],
    goal_pose: Sequence[float],
) -> tuple[str, str]:
    x0, y0, yaw0 = (float(v) for v in current_pose)
    dx = float(goal_pose[0]) - x0
    dy = float(goal_pose[1]) - y0
    heading = yaw0
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = abs(dx * left[0] + dy * left[1])
    heading_delta = abs(wrap_angle(float(goal_pose[2]) - heading))
    if longitudinal < -1e-3:
        if lateral <= 0.05 and heading_delta <= math.radians(5.0):
            return REVERSE_REQUIRED, "reverse_straight_only_connection"
        return REVERSE_UNMEASURED, "reverse_steering_required_for_connection"
    if lateral > 0.05 or heading_delta > math.radians(5.0):
        return (
            REVERSE_UNMEASURED
            if longitudinal < 0.25
            else GEOMETRICALLY_INFEASIBLE,
            "forward_only_no_feasible_maneuver_within_budget",
        )
    return GEOMETRICALLY_INFEASIBLE, "forward_only_no_feasible_maneuver_within_budget"


def discover_forward_staging_pose(
    *,
    task_id: str,
    current_pose: Sequence[float],
    production_route: Any,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Any,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    boundary_clearance_m: Optional[float] = None,
    closed_loop_evidence: Any = None,
    evidence_expectation: Any = None,
    evidence_validity: Any = None,
    entry_route_selector: Optional[Callable[..., Any]] = None,
    entry_route_selector_source: str = "ENTRY_ROUTE_SELECTORS",
    alignment_reference_xy: Sequence[float] = (-4.0, -17.19),
    alignment_reference_heading_rad: float = -math.pi / 2.0,
    lateral_offsets: Sequence[float] = (-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0),
    longitudinal_offsets: Sequence[float] = (0.0, 0.5, 1.0, 2.0, 3.0),
    heading_offsets_deg: Sequence[float] = (0.0, -3.0, 3.0),
    region_y_min: Optional[float] = None,
    region_y_max: Optional[float] = None,
    max_candidates: Optional[int] = None,
    max_selector_invocations: int = 20,
    require_tracking_preview: bool = True,
    evidence_deadline: Any = None,
    evidence_clock: Optional[Callable[[], Any]] = None,
    performance_recorder: Any = None,
    reverse_profile: Any = None,
    reverse_profile_mode: str = "live",
    reverse_profile_now_utc: Any = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
    allow_offline_evidence: bool = False,
    obstacle_geometry_source: Optional[str] = None,
    entry_qualification_fn: Optional[Callable[..., Any]] = None,
    max_generated_per_pose: int = 100,
    max_evaluated_per_pose: int = 12,
    include_reeds_shepp: bool = False,
    preview_uncertainty_sigma: float = 1.0,
    max_poses: Optional[int] = None,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    """Discover forward-only staging candidates within the measured scene.

    Forward-only callers keep the historical behavior when ``reverse_profile``
    is ``None``.  Passing a typed reverse profile delegates to the bidirectional
    sibling implementation without changing the forward path.
    """

    if reverse_profile is not None:
        from vln.carla.bidirectional_staging_discovery import (
            discover_bidirectional_staging_pose,
        )

        return discover_bidirectional_staging_pose(
            task_id=task_id,
            current_pose=current_pose,
            production_route=production_route,
            entry_xy=entry_xy,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            boundary_clearance_m=boundary_clearance_m,
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            evidence_validity=evidence_validity,
            entry_route_selector=entry_route_selector,
            entry_route_selector_source=entry_route_selector_source,
            alignment_reference_xy=alignment_reference_xy,
            alignment_reference_heading_rad=alignment_reference_heading_rad,
            lateral_offsets=lateral_offsets,
            longitudinal_offsets=longitudinal_offsets,
            heading_offsets_deg=heading_offsets_deg,
            region_y_min=region_y_min,
            region_y_max=region_y_max,
            max_candidates=max_candidates,
            max_selector_invocations=max_selector_invocations,
            require_tracking_preview=require_tracking_preview,
            evidence_deadline=evidence_deadline,
            evidence_clock=evidence_clock,
            performance_recorder=performance_recorder,
            reverse_profile=reverse_profile,
            reverse_profile_mode=reverse_profile_mode,
            reverse_profile_now_utc=reverse_profile_now_utc,
            expected_vehicle_configuration_hash=(
                expected_vehicle_configuration_hash
            ),
            expected_vehicle_type_id=expected_vehicle_type_id,
            allow_offline_evidence=allow_offline_evidence,
            obstacle_geometry_source=obstacle_geometry_source,
            entry_qualification_fn=entry_qualification_fn,
            max_generated_per_pose=max_generated_per_pose,
            max_evaluated_per_pose=max_evaluated_per_pose,
            include_reeds_shepp=include_reeds_shepp,
            preview_uncertainty_sigma=preview_uncertainty_sigma,
            max_poses=max_poses,
        )

    started = time.monotonic()
    current_pose = (
        float(current_pose[0]),
        float(current_pose[1]),
        float(current_pose[2]),
    )
    if len(target_pose) < 2:
        raise ValueError("target_pose must be an (x, y) pair")
    if len(alignment_reference_xy) < 2:
        raise ValueError("alignment_reference_xy must be an (x, y) pair")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    boundary_required = float(
        boundary_clearance_m
        if boundary_clearance_m is not None
        else 0.10
    )
    if evidence_validity is None:
        evidence_validity = evaluate_steering_evidence_validity(
            closed_loop_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=evidence_expectation,
        )
    clock = evidence_clock
    deadline = evidence_deadline

    def _now():
        if clock is not None:
            return clock()
        from datetime import datetime, timezone

        return datetime.now(timezone.utc)

    started_utc = _now()

    def _ensure_utc(value: Any) -> Any:
        if isinstance(value, str):
            from datetime import datetime, timezone

            value = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if value is not None and getattr(value, "tzinfo", None) is None:
            value = value.replace(tzinfo=timezone.utc)
        return value

    def _utc_iso(value: Any) -> Optional[str]:
        try:
            normalized = _ensure_utc(value)
            return normalized.isoformat() if normalized is not None else None
        except Exception:  # noqa: BLE001
            return None

    def _evidence_age_s(at_utc: Any) -> Optional[float]:
        captured = getattr(closed_loop_evidence, "captured_at", None)
        if captured is None or at_utc is None:
            return None
        try:
            from datetime import datetime, timezone

            if isinstance(at_utc, str):
                at_dt = datetime.fromisoformat(
                    at_utc.replace("Z", "+00:00")
                )
            else:
                at_dt = at_utc
            if isinstance(captured, str):
                captured_dt = datetime.fromisoformat(
                    captured.replace("Z", "+00:00")
                )
            else:
                captured_dt = captured
            if at_dt.tzinfo is None:
                at_dt = at_dt.replace(tzinfo=timezone.utc)
            if captured_dt.tzinfo is None:
                captured_dt = captured_dt.replace(tzinfo=timezone.utc)
            return round(
                (at_dt.astimezone(timezone.utc)
                 - captured_dt.astimezone(timezone.utc)).total_seconds(),
                3,
            )
        except Exception:  # noqa: BLE001
            return None

    def _deadline_expired() -> bool:
        if deadline is None:
            return False
        try:
            return bool(deadline.expired(_now()))
        except Exception:  # noqa: BLE001 - fail closed
            return True

    def _deadline_meta() -> Optional[dict]:
        if deadline is None:
            return None
        try:
            return deadline_snapshot(deadline, _now())
        except Exception:  # noqa: BLE001
            return None

    def _abort_result(reason: str) -> dict:
        return {
            "schema": FORWARD_STAGING_DISCOVERY_SCHEMA,
            "status": "EVIDENCE_INSUFFICIENT",
            "selected": None,
            "candidates": [],
            "candidates_returned": 0,
            "candidate_capacity": max_candidates,
            "candidates_truncated": False,
            "executable_pose_count": 0,
            "evaluated_pose_count": 0,
            "unevaluated_pose_count": 0,
            "selector_invocations": 0,
            "max_selector_invocations": int(max_selector_invocations),
            "pose_dispositions": [],
            "status_counts": {},
            "termination_reason": reason,
            "forward_only": True,
            "search_bounds": {
                "domain_pose_count": 0,
                "poses_enumerated": 0,
                "max_selector_invocations": int(max_selector_invocations),
                "selector_invocations": 0,
                "max_candidates": max_candidates,
            },
            "completeness_claim": "aborted before screening: evidence deadline",
            "evidence": {
                "source_id": getattr(closed_loop_evidence, "source_id", None),
                "captured_at": getattr(closed_loop_evidence, "captured_at", None),
                "support_envelope_deg": getattr(
                    closed_loop_evidence, "support_envelope_deg", None
                ),
                "validity": (
                    evidence_validity.to_metadata()
                    if hasattr(evidence_validity, "to_metadata")
                    else None
                ),
            },
            "evidence_deadline": _deadline_meta(),
            "dynamic_obstacle_constraint": (
                None
                if dynamic_obstacle_constraint is None
                else dynamic_obstacle_constraint.consumption_summary()
            ),
        }

    if _deadline_expired():
        return _abort_result("evidence_expired_before_forward_staging_search")
    if closed_loop_evidence is None or not getattr(
        evidence_validity, "live_eligible", False
    ):
        result = _abort_result("evidence_not_live_eligible")
        result["status"] = UNKNOWN
        result["completeness_claim"] = (
            "not attempted: steering evidence is not live-eligible"
        )
        return result
    if entry_route_selector is None:
        result = _abort_result("entry_route_selector_unavailable")
        result["status"] = UNKNOWN
        return result

    evidence_key = _evidence_fingerprint(
        closed_loop_evidence, evidence_validity
    )
    support_envelope = getattr(closed_loop_evidence, "support_envelope_deg", None)
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": support_envelope,
        "forward_support_status": (
            "MEASURED_AND_SUPPORTED"
            if support_envelope is not None
            else "UNMEASURED"
        ),
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
        "source_id": getattr(closed_loop_evidence, "source_id", None),
        "captured_at": getattr(closed_loop_evidence, "captured_at", None),
    }

    with traced_operation(
        "forward_staging_pose_generation",
        candidate_id="forward_staging_domain",
        input_fingerprint=fingerprint_payload(
            {
                "current_pose": [round(v, 6) for v in current_pose],
                "target_pose": [round(float(v), 6) for v in target_pose[:2]],
                "target_heading": round(float(target_heading_rad), 9),
            }
        ),
    ) as gen_ctx:
        pose_records = _generate_pose_records(
            current_pose=current_pose,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            reference_xy=alignment_reference_xy,
            reference_heading_rad=alignment_reference_heading_rad,
            lateral_offsets=lateral_offsets,
            longitudinal_offsets=longitudinal_offsets,
            heading_offsets_deg=heading_offsets_deg,
            region_y_min=region_y_min,
            region_y_max=region_y_max,
        )
        gen_ctx.result = f"poses_{len(pose_records)}"
    for index, record in enumerate(pose_records):
        record["index"] = index
        record["classification"] = UNKNOWN
        record["forward_reasons"] = []
        record["forward_plan"] = None
        record["cheap_screen"] = None
        record["selector_invoked"] = False
        record["qualification"] = None
        record["reasons"] = []
        record["disposition"] = "NOT_EVALUATED"

    poses_enumerated = len(pose_records)
    cache = current_cache()
    screen_cache_hits = 0
    restaging_cache_hits = 0

    # Cheap forward-only restaging geometric screen (and plan audit when a
    # forward maneuver exists).
    for record in pose_records:
        if _deadline_expired():
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_during_forward_screening"]
            continue
        pose = record["pose"]
        if _deadline_expired():
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_during_forward_screening"]
            continue
        # Region retainer: target relocation never extends south of the
        # original Alignment region y_min.
        if region_y_min is not None and pose[1] < float(region_y_min) - 1e-9:
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = GEOMETRICALLY_INFEASIBLE
            record["reasons"] = ["outside_alignment_region_south_boundary"]
            continue

        # Point clearance at the staging pose itself (fail closed on
        # non-positive / unmeasured obstacle or boundary clearance).
        obstacle_at_pose = footprint_clearance(
            pose[0], pose[1], pose[2], footprint, obstacle_points
        ).get("min_clearance_m")
        boundary_at_pose = footprint_polygon_clearance(
            pose[0], pose[1], pose[2], footprint, bay_polygon
        ).get("min_clearance_m")
        pose_clearances = {
            "min_obstacle_clearance_m": obstacle_at_pose,
            "min_boundary_clearance_m": boundary_at_pose,
        }
        record["pose_clearances"] = pose_clearances
        if (
            obstacle_at_pose is None
            or float(obstacle_at_pose) < float(tolerances.obstacle_clearance_m) - 1e-9
        ):
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = GEOMETRICALLY_INFEASIBLE
            record["reasons"] = ["staging_pose_obstacle_clearance"]
            continue
        if (
            boundary_at_pose is None
            or float(boundary_at_pose) < boundary_required - 1e-9
        ):
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = GEOMETRICALLY_INFEASIBLE
            record["reasons"] = ["staging_pose_boundary_clearance"]
            continue
        if dynamic_obstacle_constraint is not None:
            dynamic_pose_check = dynamic_obstacle_constraint.check_poses(
                [pose],
                footprint,
                required_clearance_m=float(tolerances.obstacle_clearance_m),
                scope="staging_pose",
                candidate_id=(
                    f"pose:{pose[0]:.4f},{pose[1]:.4f},"
                    f"{math.degrees(pose[2]):.4f}"
                ),
            )
            record["dynamic_pose_check"] = dynamic_pose_check
            if dynamic_pose_check.get("status") != "CLEAR":
                record["classification"] = (
                    UNKNOWN
                    if dynamic_pose_check.get("status") == "UNKNOWN"
                    else GEOMETRICALLY_INFEASIBLE
                )
                record["disposition"] = record["classification"]
                record["reasons"] = list(
                    dynamic_pose_check.get("reasons")
                    or ("dynamic_obstacle_conflict",)
                )[:10]
                continue

        # Fast exact derivation of pure-forward maneuvers.
        try:
            forward_maneuvers = derive_forward_only_reposition_maneuvers(
                start_pose=current_pose,
                goal_pose=pose,
                wheelbase_m=WHEELBASE,
                max_steer_rad=MAX_STEER_EFF,
                radius_factors=_DEFAULT_RADIUS_FACTORS,
                max_path_length_m=float(budget.max_total_distance_m),
                max_candidates=160,
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            record["classification"] = UNKNOWN
            record["disposition"] = UNKNOWN
            record["reasons"] = [
                f"forward_maneuver_generation_error:{type(error).__name__}:{error}"
            ]
            continue
        if not forward_maneuvers:
            classification, reason = _no_forward_classification(
                current_pose, pose
            )
            record["classification"] = classification
            record["disposition"] = classification
            record["reasons"] = [reason]
            continue

        cache_key = {
            "algorithm": FORWARD_SCREEN_ALGORITHM_VERSION,
            "start_pose": [round(v, 6) for v in current_pose],
            "goal_pose": [round(v, 6) for v in pose],
            "footprint": (
                footprint.to_metadata()
                if hasattr(footprint, "to_metadata")
                else repr(footprint)
            ),
            "obstacle_points": [[round(float(x), 6), round(float(y), 6)] for x, y in obstacle_points],
            "bay_polygon": [[round(float(x), 6), round(float(y), 6)] for x, y in bay_polygon],
            "tolerances": (
                tolerances.to_metadata()
                if hasattr(tolerances, "to_metadata")
                else repr(tolerances)
            ),
            "boundary_clearance_m": boundary_required,
            "total_budget_m": float(budget.max_total_distance_m),
            "alignment_budget_m": float(DEFAULT_ALIGNMENT_BUDGET_M),
            "evidence": evidence_key,
            "telemetry": telemetry,
            "dynamic_obstacle_constraint": (
                None
                if dynamic_obstacle_constraint is None
                else dynamic_obstacle_constraint.cache_key()
            ),
        }

        def _compute_forward_plan() -> dict:
            plan = plan_reposition(
                start_pose=current_pose,
                goal_pose=pose,
                footprint=footprint,
                obstacle_points=obstacle_points,
                bay_polygon=bay_polygon,
                entry_route_length_m=0.0,
                total_budget_m=float(budget.max_total_distance_m),
                alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
                required_clearance_m=float(tolerances.obstacle_clearance_m),
                boundary_clearance_m=boundary_required,
                telemetry=telemetry,
                forward_only=True,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            )
            selected = plan.selected
            plan_candidates = getattr(plan, "candidates", ()) or ()
            dynamic_rejection_reasons = [
                str(reason)
                for item in plan_candidates
                for reason in (getattr(item, "reasons", ()) or ())
                if str(reason).startswith("dynamic_obstacle")
            ]
            first_dynamic_check = next(
                (
                    getattr(item, "dynamic_obstacle_check", None)
                    for item in plan_candidates
                    if getattr(item, "dynamic_obstacle_check", None)
                    is not None
                ),
                None,
            )
            selected_dynamic_check = (
                None
                if selected is None
                else getattr(selected, "dynamic_obstacle_check", None)
            )
            if selected_dynamic_check is not None:
                selected_dynamic_check = dict(selected_dynamic_check)
            return {
                "status": plan.status,
                "ok": bool(plan.ok),
                "reasons": list(plan.reasons)[:10],
                "checked": int(plan.checked),
                "dynamic_obstacle_check": selected_dynamic_check,
                "dynamic_obstacle_rejection_reasons": list(
                    dict.fromkeys(dynamic_rejection_reasons)
                )[:10],
                "dynamic_obstacle_first_check": (
                    None
                    if first_dynamic_check is None
                    else dict(first_dynamic_check)
                ),
                "selected": (
                    None
                    if selected is None
                    else {
                        "maneuver_id": selected.maneuver.maneuver_id,
                        "topology": selected.maneuver.topology,
                        "gear_sequence": list(selected.maneuver.gear_sequence),
                        "path_length_m": selected.maneuver.path_length_m,
                        "required_steer_deg": selected.required_steer_deg,
                        "min_radius_m": selected.min_radius_m,
                        "min_obstacle_clearance_m": selected.min_obstacle_clearance_m,
                        "min_boundary_clearance_m": selected.min_boundary_clearance_m,
                        "total_budget_m": selected.total_budget_m,
                        "remaining_budget_m": selected.remaining_budget_m,
                        "dynamic_obstacle_check": selected_dynamic_check,
                    }
                ),
            }

        try:
            with evidence_deadline_scope(deadline, clock):
                raise_if_active_deadline_expired("forward_restaging_screen_start")
                if cache is not None:
                    forward_plan, hit, _ = cache.get_or_compute(
                        "forward_staging_restaging_plan_v1",
                        cache_key,
                        _compute_forward_plan,
                    )
                    if hit:
                        restaging_cache_hits += 1
                else:
                    forward_plan = _compute_forward_plan()
                raise_if_active_deadline_expired("forward_restaging_screen_exit")
        except Exception as error:  # noqa: BLE001 - deadline or geometry error
            if _deadline_expired():
                record["classification"] = UNKNOWN
                record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
                record["reasons"] = ["evidence_expired_during_forward_screening"]
                continue
            record["classification"] = UNKNOWN
            record["disposition"] = UNKNOWN
            record["reasons"] = [
                f"forward_restaging_screen_error:{type(error).__name__}:{error}"
            ]
            continue
        record["forward_plan"] = forward_plan
        if not forward_plan.get("ok"):
            reasons = list(forward_plan.get("reasons") or [])
            dynamic_reasons = list(
                forward_plan.get("dynamic_obstacle_rejection_reasons") or ()
            )
            reasons = list(dict.fromkeys([*reasons, *dynamic_reasons]))
            reason_text = " ".join(reasons)
            if any(
                "geometry_incomplete" in str(reason)
                or "evidence_not_verified" in str(reason)
                or "evidence_unknown" in str(reason)
                for reason in reasons
            ):
                classification = UNKNOWN
            elif any(
                token in reason_text
                for token in (
                    "telemetry_support",
                    "forward_steering_unmeasured",
                    "required_steer",
                )
            ):
                classification = EXECUTION_SUPPORT_INSUFFICIENT
            else:
                classification = GEOMETRICALLY_INFEASIBLE
            record["classification"] = classification
            record["disposition"] = classification
            record["forward_reasons"] = reasons[:10]
            record["reasons"] = reasons[:10]
            if forward_plan.get("dynamic_obstacle_first_check") is not None:
                record["dynamic_obstacle_check"] = forward_plan.get(
                    "dynamic_obstacle_first_check"
                )
            continue
        record["classification"] = "FORWARD_RESTAGING_GEOMETRIC_FEASIBLE"
        record["disposition"] = "PENDING_ENTRY_SCREEN"

    # Cheap Entry screen for poses whose forward restaging plan is feasible.
    geometric_forward = [
        record
        for record in pose_records
        if record.get("disposition") == "PENDING_ENTRY_SCREEN"
    ]
    for record in geometric_forward:
        if _deadline_expired():
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_before_entry_screen"]
            continue
        pose = record["pose"]
        screen_key = {
            "algorithm": ENTRY_SCREEN_ALGORITHM_VERSION,
            "task_id": task_id,
            "pose": [round(v, 6) for v in pose],
            "production_route_hash": getattr(production_route, "route_hash", None),
            "obstacle_points": [[round(float(x), 6), round(float(y), 6)] for x, y in obstacle_points],
            "bay_polygon": [[round(float(x), 6), round(float(y), 6)] for x, y in bay_polygon],
            "footprint": (
                footprint.to_metadata()
                if hasattr(footprint, "to_metadata")
                else repr(footprint)
            ),
            "tolerances": (
                tolerances.to_metadata()
                if hasattr(tolerances, "to_metadata")
                else repr(tolerances)
            ),
            "evidence": evidence_key,
            "require_tracking_preview": bool(require_tracking_preview),
        }

        def _compute_screen() -> dict:
            return _screen_staging_pose(
                task_id=task_id,
                pose=pose,
                production_route=production_route,
                entry_xy=entry_xy,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                bay_polygon=bay_polygon,
                footprint=footprint,
                obstacle_points=obstacle_points,
                tolerances=tolerances,
                budget=budget,
                closed_loop_evidence=closed_loop_evidence,
                validity=evidence_validity,
                max_scene_maneuvers=0,
                max_reachable_maneuvers=0,
                require_tracking_preview=bool(require_tracking_preview),
            )

        try:
            with evidence_deadline_scope(deadline, clock):
                raise_if_active_deadline_expired("forward_entry_screen_start")
                if cache is not None:
                    screen, hit, _ = cache.get_or_compute(
                        "forward_staging_entry_screen_v1",
                        screen_key,
                        _compute_screen,
                    )
                    if hit:
                        screen_cache_hits += 1
                else:
                    screen = _compute_screen()
                raise_if_active_deadline_expired("forward_entry_screen_exit")
        except Exception as error:  # noqa: BLE001
            if _deadline_expired():
                record["classification"] = UNKNOWN
                record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
                record["reasons"] = ["evidence_expired_before_entry_screen"]
                continue
            record["classification"] = UNKNOWN
            record["disposition"] = UNKNOWN
            record["reasons"] = [
                f"forward_entry_screen_error:{type(error).__name__}:{error}"
            ]
            continue
        record["cheap_screen"] = {
            "ready": bool(screen.get("ready")),
            "validated_count": int(screen.get("validated_count") or 0),
            "best": screen.get("best"),
            "gap": screen.get("gap"),
            "reasons": list(screen.get("reasons") or [])[:10],
        }
        record["disposition"] = "READY_FOR_SELECTOR"

    # Selector order: forward restaging cost, measured steering headroom,
    # cheap-screen safety margins, then fair diversity across families.
    selector_records = [
        record
        for record in geometric_forward
        if record.get("disposition") == "READY_FOR_SELECTOR"
    ]

    def _record_rank(record: Mapping[str, Any]) -> tuple:
        selected = (record.get("forward_plan") or {}).get("selected") or {}
        screen = record.get("cheap_screen") or {}
        best = screen.get("best") or {}
        margins = best.get("margins") or {}
        required = best.get("required_steer_deg")
        if required is None:
            required = selected.get("required_steer_deg")
        try:
            required_value = float(required)
        except (TypeError, ValueError):
            required_value = 1e9
        support = float(support_envelope) if support_envelope is not None else 0.0
        baseline_margin = support - required_value
        def margin(key: str) -> float:
            value = margins.get(key)
            return -1e9 if value is None else float(value)
        return (
            0 if screen.get("ready") else 1,
            -float(screen.get("validated_count") or 0),
            -baseline_margin,
            float(selected.get("path_length_m") or 1e9),
            float(selected.get("required_steer_deg") or 1e9),
            -float(selected.get("min_boundary_clearance_m") or 0.0),
            -float(selected.get("min_obstacle_clearance_m") or 0.0),
            -margin("preview_clearance_margin_m"),
            -margin("preview_cross_track_margin_m"),
            -margin("route_clearance_margin_m"),
            abs(float(record["pose_meta"]["yaw_deg"])),
            str(record.get("staging_family")),
        )

    selector_records.sort(key=_record_rank)

    # Diversity reservation: round-robin across (family, heading bucket) while
    # preserving each bucket's rank order.
    buckets: dict[tuple, list[dict]] = {}
    for record in selector_records:
        key = (
            str(record.get("staging_family")),
            round(float(record["pose_meta"]["yaw_deg"]) / 15.0),
        )
        buckets.setdefault(key, []).append(record)
    ordered_selector: list[dict] = []
    bucket_keys = sorted(buckets)
    cursor = {key: 0 for key in bucket_keys}
    while True:
        progressed = False
        for key in bucket_keys:
            index = cursor[key]
            if index < len(buckets[key]):
                ordered_selector.append(buckets[key][index])
                cursor[key] = index + 1
                progressed = True
        if not progressed:
            break

    selector_invocations = 0
    feasible_rows: list[dict] = []
    deadline_abort = False
    qualification_fn = entry_qualification_fn or qualify_production_entry_route
    for record in ordered_selector:
        if _deadline_expired():
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_before_production_selector"]
            deadline_abort = True
            break
        if selector_invocations >= int(max_selector_invocations):
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_SELECTOR_BUDGET"
            record["reasons"] = [
                f"selector_budget_exhausted:{selector_invocations}/"
                f"{int(max_selector_invocations)}"
            ]
            continue
        selector_invocations += 1
        record["selector_invoked"] = True
        pose = record["pose"]
        with traced_operation(
            "forward_staging_selector",
            candidate_id=f"pose:{pose[0]:.4f},{pose[1]:.4f},{math.degrees(pose[2]):.4f}",
            input_fingerprint=fingerprint_payload(
                {"pose": [round(v, 6) for v in pose], "task_id": task_id}
            ),
        ) as selector_ctx:
            try:
                with evidence_deadline_scope(deadline, clock):
                    qualification = qualification_fn(
                        task_id=task_id,
                        start_pose=pose,
                        entry_route_selector=entry_route_selector,
                        obstacle_points=obstacle_points,
                        closed_loop_evidence=closed_loop_evidence,
                        evidence_expectation=evidence_expectation,
                        tolerances=tolerances,
                        budget=budget,
                        require_tracking_preview=bool(require_tracking_preview),
                        include_alignment_replan=False,
                        selector_source=entry_route_selector_source,
                        evidence_deadline=deadline,
                        evidence_clock=clock,
                    )
            except Exception as error:  # noqa: BLE001
                if _deadline_expired():
                    record["classification"] = UNKNOWN
                    record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
                    record["reasons"] = ["evidence_expired_during_production_selector"]
                    selector_ctx.result = "deadline_expired"
                    deadline_abort = True
                    break
                record["classification"] = UNKNOWN
                record["disposition"] = UNKNOWN
                record["reasons"] = [
                    f"production_selector_error:{type(error).__name__}:{error}"
                ]
                selector_ctx.failure_reason = record["reasons"][0]
                continue
            record["qualification"] = {
                "ok": bool(qualification.ok),
                "candidate_id": qualification.candidate_id,
                "family": qualification.family,
                "required_steer_deg": qualification.required_steer_deg,
                "required_command": qualification.required_command,
                "overall_reachability": qualification.overall_reachability,
                "execution_ready": bool(qualification.execution_ready),
                "support_envelope_deg": qualification.support_envelope_deg,
                "min_obstacle_clearance_m": qualification.min_obstacle_clearance_m,
                "route_length_m": qualification.route_length_m,
                "reasons": list(qualification.reasons)[:10],
            }
            selector_ctx.result = "qualified" if qualification.ok else "rejected"
            if not qualification.ok:
                selector_ctx.failure_reason = (
                    qualification.reasons[0]
                    if qualification.reasons
                    else "production_selector_rejected"
                )
        dynamic_entry_check = None
        dynamic_entry_reasons: list[str] = []
        qualification_route = getattr(qualification, "route", None)
        if (
            dynamic_obstacle_constraint is not None
            and qualification_route is not None
        ):
            dynamic_entry_check = dynamic_obstacle_constraint.check_route(
                qualification_route,
                footprint,
                required_clearance_m=float(tolerances.obstacle_clearance_m),
                scope="entry_route",
                candidate_id=qualification.candidate_id,
            )
            record["dynamic_entry_check"] = dynamic_entry_check
            if dynamic_entry_check.get("status") != "CLEAR":
                dynamic_entry_reasons = list(
                    dynamic_entry_check.get("reasons")
                    or ("dynamic_obstacle_conflict",)
                )
        if not (qualification.ok and qualification.execution_ready):
            reason_text = " ".join(str(r) for r in qualification.reasons)
            if dynamic_entry_reasons and all(
                "geometry_incomplete" in str(r)
                or "evidence_not_verified" in str(r)
                for r in dynamic_entry_reasons
            ):
                classification = UNKNOWN
            elif "evidence" in reason_text or "telemetry" in reason_text:
                classification = UNKNOWN
            elif any(
                token in reason_text
                for token in ("required_steer", "observed_response", "support")
            ):
                classification = EXECUTION_SUPPORT_INSUFFICIENT
            else:
                classification = GEOMETRICALLY_INFEASIBLE
            record["classification"] = classification
            record["disposition"] = "ENTRY_SELECTOR_REJECTED"
            record["reasons"] = list(
                dict.fromkeys(
                    [*qualification.reasons, *dynamic_entry_reasons]
                )
            )[:10]
            continue
        if dynamic_entry_reasons:
            record["classification"] = (
                UNKNOWN
                if dynamic_entry_check.get("status") == "UNKNOWN"
                else GEOMETRICALLY_INFEASIBLE
            )
            record["disposition"] = "ENTRY_REJECTED_DYNAMIC_OBSTACLE"
            record["reasons"] = dynamic_entry_reasons[:10]
            continue

        # Final restaging budget/availability audit with the actual measured
        # Entry route length before admitting the candidate.
        actual_entry_length = qualification.route_length_m
        actual_entry_length_value = (
            float(actual_entry_length)
            if actual_entry_length is not None
            else 0.0
        )
        recheck_key = {
            "algorithm": FORWARD_RECHECK_ALGORITHM_VERSION,
            "start_pose": [round(v, 6) for v in current_pose],
            "goal_pose": [round(v, 6) for v in pose],
            "footprint": (
                footprint.to_metadata()
                if hasattr(footprint, "to_metadata")
                else repr(footprint)
            ),
            "obstacle_points": [
                [round(float(x), 6), round(float(y), 6)]
                for x, y in obstacle_points
            ],
            "bay_polygon": [
                [round(float(x), 6), round(float(y), 6)]
                for x, y in bay_polygon
            ],
            "tolerances": (
                tolerances.to_metadata()
                if hasattr(tolerances, "to_metadata")
                else repr(tolerances)
            ),
            "boundary_clearance_m": boundary_required,
            "total_budget_m": float(budget.max_total_distance_m),
            "alignment_budget_m": float(DEFAULT_ALIGNMENT_BUDGET_M),
            "entry_route_length_m": actual_entry_length_value,
            "evidence": evidence_key,
            "telemetry": telemetry,
            "dynamic_obstacle_constraint": (
                None
                if dynamic_obstacle_constraint is None
                else dynamic_obstacle_constraint.cache_key()
            ),
        }

        def _compute_recheck() -> Any:
            return plan_reposition(
                start_pose=current_pose,
                goal_pose=pose,
                footprint=footprint,
                obstacle_points=obstacle_points,
                bay_polygon=bay_polygon,
                entry_route_length_m=actual_entry_length_value,
                total_budget_m=float(budget.max_total_distance_m),
                alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
                required_clearance_m=float(tolerances.obstacle_clearance_m),
                boundary_clearance_m=boundary_required,
                telemetry=telemetry,
                forward_only=True,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            )

        try:
            with evidence_deadline_scope(deadline, clock):
                raise_if_active_deadline_expired(
                    "forward_restaging_recheck_start"
                )
                if cache is not None:
                    forward_plan, hit, _ = cache.get_or_compute(
                        "forward_staging_restaging_recheck_v1",
                        recheck_key,
                        _compute_recheck,
                    )
                    if hit:
                        restaging_cache_hits += 1
                else:
                    forward_plan = _compute_recheck()
                raise_if_active_deadline_expired(
                    "forward_restaging_recheck_exit"
                )
        except Exception as error:  # noqa: BLE001
            if _deadline_expired():
                record["classification"] = UNKNOWN
                record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
                record["reasons"] = ["evidence_expired_after_production_selector"]
                deadline_abort = True
                break
            record["classification"] = UNKNOWN
            record["disposition"] = "ENTRY_REJECTED_JOINT_RESTAGING_ERROR"
            record["reasons"] = [
                f"forward_restaging_recheck_error:{type(error).__name__}:{error}"
            ]
            continue
        if not forward_plan.ok or forward_plan.selected is None:
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = "ENTRY_REJECTED_JOINT_RESTAGING"
            record["reasons"] = [
                "joint_forward_restaging_infeasible:"
                + ",".join(str(r) for r in forward_plan.reasons[:4])
            ]
            continue
        selected_plan = forward_plan.selected
        selected_meta = {
            "maneuver_id": selected_plan.maneuver.maneuver_id,
            "topology": selected_plan.maneuver.topology,
            "gear_sequence": list(selected_plan.maneuver.gear_sequence),
            "path_length_m": selected_plan.maneuver.path_length_m,
            "required_steer_deg": selected_plan.required_steer_deg,
            "min_radius_m": selected_plan.min_radius_m,
            "min_obstacle_clearance_m": selected_plan.min_obstacle_clearance_m,
            "min_boundary_clearance_m": selected_plan.min_boundary_clearance_m,
            "total_budget_m": selected_plan.total_budget_m,
            "remaining_budget_m": selected_plan.remaining_budget_m,
            "dynamic_obstacle_check": (
                None
                if getattr(selected_plan, "dynamic_obstacle_check", None)
                is None
                else dict(
                    getattr(selected_plan, "dynamic_obstacle_check")
                )
            ),
        }
        if any(direction != "FORWARD" for direction in selected_plan.maneuver.gear_sequence):
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = "ENTRY_REJECTED_NON_FORWARD_RESTAGING"
            record["reasons"] = ["restaging_not_pure_forward"]
            continue
        record["forward_plan"] = {
            "status": "FEASIBLE",
            "ok": True,
            "reasons": [],
            "checked": int(forward_plan.checked),
            "selected": selected_meta,
        }
        record["classification"] = FORWARD_FEASIBLE
        record["disposition"] = "FORWARD_FEASIBLE"
        record["reasons"] = []
        row = {
            "pose": record["pose_meta"],
            "disposition": "FORWARD_FEASIBLE",
            "candidate_id": qualification.candidate_id,
            "family": qualification.family,
            "required_steer_deg": qualification.required_steer_deg,
            "required_command": qualification.required_command,
            "overall_reachability": qualification.overall_reachability,
            "execution_ready": bool(qualification.execution_ready),
            "support_envelope_deg": qualification.support_envelope_deg,
            "min_obstacle_clearance_m": qualification.min_obstacle_clearance_m,
            "route_length_m": qualification.route_length_m,
            "production_route_hash": (
                None
                if qualification.route is None
                else getattr(qualification.route, "route_hash", None)
            ),
            "cheap_candidate_id": (
                ((record.get("cheap_screen") or {}).get("best") or {}).get(
                    "candidate_id"
                )
            ),
            "cheap_ready": bool(
                (record.get("cheap_screen") or {}).get("ready")
            ),
            "distance_from_current_m": round(
                math.hypot(pose[0] - current_pose[0], pose[1] - current_pose[1]),
                4,
            ),
            "heading_delta_deg": round(
                math.degrees(abs(wrap_angle(pose[2] - current_pose[2]))), 4
            ),
            "longitudinal_offset_m": record.get(
                "longitudinal_offset_m",
                record.get("forward_distance_m"),
            ),
            "lateral_offset_m": record.get(
                "lateral_offset_m",
                record.get("lateral_shift_m"),
            ),
            "heading_offset_deg": record.get("heading_offset_deg"),
            "tracking_preview": qualification.tracking_preview,
            "predicted_executed_clearance_m": (
                None
                if qualification.tracking_preview is None
                else qualification.tracking_preview.get(
                    "min_obstacle_clearance_m"
                )
            ),
            "margins": dict(qualification.margins),
            "start_offset_m": qualification.start_offset_m,
            "start_heading_error_deg": qualification.start_heading_error_deg,
            "reasons": [],
            "forward_only": True,
            "staging_family": record.get("staging_family"),
            "forward_restaging": selected_meta,
            "dynamic_pose_check": record.get("dynamic_pose_check"),
            "dynamic_entry_check": record.get("dynamic_entry_check"),
            "dynamic_obstacle_check": selected_meta.get(
                "dynamic_obstacle_check"
            ),
            "source": "forward_staging_discovery",
        }
        feasible_rows.append(row)

    if _deadline_expired():
        deadline_abort = True
    for record in pose_records:
        if record.get("disposition") in ("PENDING_ENTRY_SCREEN", "READY_FOR_SELECTOR"):
            record["classification"] = UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_before_production_selector"]

    status_counts: dict[str, int] = {}
    for record in pose_records:
        key = str(record.get("classification") or UNKNOWN)
        status_counts[key] = status_counts.get(key, 0) + 1

    # Deterministic selected: lowest forward path length, then steering.
    feasible_rows.sort(
        key=lambda row: (
            float((row.get("forward_restaging") or {}).get("path_length_m") or 1e9),
            float(row.get("required_steer_deg") or 1e9),
            str(row.get("candidate_id") or ""),
        )
    )
    if max_candidates is not None:
        returned = feasible_rows[: int(max_candidates)]
        truncated = len(feasible_rows) > len(returned)
    else:
        returned = list(feasible_rows)
        truncated = False
    if deadline_abort:
        status = "EVIDENCE_INSUFFICIENT"
        termination = "evidence_expired_during_forward_staging_discovery"
    elif feasible_rows:
        status = "EXECUTABLE_STAGING_FOUND"
        termination = "forward_feasible_staging_found"
    elif any(
        record.get("disposition") == "UNEVALUATED_SELECTOR_BUDGET"
        for record in pose_records
    ):
        status = "SEARCH_BUDGET_EXHAUSTED"
        termination = "forward_selector_budget_exhausted"
    else:
        status = "NO_FORWARD_FEASIBLE_STAGING"
        termination = "no_forward_feasible_staging_candidate"

    for row in returned:
        if row is returned[0]:
            row["disposition"] = "SELECTED"
    selected = returned[0] if returned else None
    pose_dispositions = [
        {
            "pose": record["pose_meta"],
            "staging_family": record.get("staging_family"),
            "selector_invoked": bool(record.get("selector_invoked")),
            "classification": record.get("classification"),
            "disposition": record.get("disposition"),
            "reasons": list(record.get("reasons") or [])[:10],
            "forward_plan_reasons": list(record.get("forward_reasons") or [])[:10],
            "forward_plan": record.get("forward_plan"),
            "pose_clearances": record.get("pose_clearances"),
            "cheap_screen": record.get("cheap_screen"),
            "qualification": record.get("qualification"),
            "dynamic_pose_check": record.get("dynamic_pose_check"),
            "dynamic_entry_check": record.get("dynamic_entry_check"),
            "dynamic_obstacle_check": record.get("dynamic_obstacle_check"),
        }
        for record in pose_records
    ]
    disposition_counts: dict[str, int] = {}
    for item in pose_dispositions:
        key = str(item.get("disposition"))
        disposition_counts[key] = disposition_counts.get(key, 0) + 1

    finished_utc = _now()
    elapsed_s = round(time.monotonic() - started, 3)
    timing = {
        "started_utc": _utc_iso(started_utc),
        "finished_utc": _utc_iso(finished_utc),
        "elapsed_s": elapsed_s,
        "evidence_age_at_start_s": _evidence_age_s(started_utc),
        "evidence_age_at_end_s": _evidence_age_s(finished_utc),
        "evidence_deadline_at_start": deadline_snapshot(
            deadline, _ensure_utc(started_utc)
        )
        if deadline is not None
        else None,
        "evidence_deadline_at_end": deadline_snapshot(
            deadline, _ensure_utc(finished_utc)
        )
        if deadline is not None
        else None,
        "cheap_screen_count": len(geometric_forward),
        "selector_invocations": selector_invocations,
        "restaging_plan_evaluations": len(pose_records),
        "max_selector_invocations": int(max_selector_invocations),
    }
    result = {
        "schema": FORWARD_STAGING_DISCOVERY_SCHEMA,
        "status": status,
        "selected": selected,
        "poses_checked": poses_enumerated,
        "executable_pose_count": len(feasible_rows),
        "candidates": returned,
        "candidates_returned": len(returned),
        "candidate_capacity": max_candidates,
        "candidates_truncated": truncated,
        "evaluated_pose_count": poses_enumerated,
        "unevaluated_pose_count": sum(
            1
            for record in pose_records
            if str(record.get("disposition") or "").startswith("UNEVALUATED")
        ),
        "selector_invocations": selector_invocations,
        "selector_source": entry_route_selector_source,
        "dynamic_obstacle_constraint": (
            None
            if dynamic_obstacle_constraint is None
            else dynamic_obstacle_constraint.consumption_summary()
        ),
        "require_tracking_preview": bool(require_tracking_preview),
        "pose_dispositions": pose_dispositions,
        "disposition_counts": disposition_counts,
        "classification_counts": status_counts,
        "status_counts": status_counts,
        "termination_reason": termination,
        "forward_only": True,
        "cache": {
            "enabled": cache is not None,
            "restaging_hits": restaging_cache_hits,
            "entry_screen_hits": screen_cache_hits,
        },
        "search_bounds": {
            "domain_pose_count": poses_enumerated,
            "poses_enumerated": poses_enumerated,
            "max_selector_invocations": int(max_selector_invocations),
            "selector_invocations": selector_invocations,
            "uninvoked_pose_count": sum(
                1
                for record in pose_records
                if not record.get("selector_invoked")
            ),
            "max_candidates": max_candidates,
        },
        "completeness_claim": (
            "forward-only domain evaluated geometrically; selector calls bounded "
            "by max_selector_invocations"
        ),
        "obstacle_geometry": obstacle_geometry_metadata(
            obstacle_points, source=obstacle_geometry_source
        ),
        "evidence": {
            "source_id": getattr(closed_loop_evidence, "source_id", None),
            "captured_at": getattr(closed_loop_evidence, "captured_at", None),
            "support_envelope_deg": support_envelope,
            "response_ratio_low": getattr(
                closed_loop_evidence, "response_ratio_low", None
            ),
            "response_ratio_high": getattr(
                closed_loop_evidence, "response_ratio_high", None
            ),
            "max_observed_command": getattr(
                closed_loop_evidence, "max_observed_command", None
            ),
            "validity": (
                evidence_validity.to_metadata()
                if hasattr(evidence_validity, "to_metadata")
                else None
            ),
        },
        "evidence_deadline": _deadline_meta(),
        "elapsed_s": elapsed_s,
        "operation_timing": timing,
        "note": (
            "planning/evidence only; forward-only candidates are classified "
            "separately from reverse-required/unmeasured and infeasible poses"
        ),
    }
    record_operation(
        "forward_staging_candidate_aggregation",
        candidate_id="forward_staging_candidates",
        input_fingerprint=fingerprint_payload(
            {
                "poses_enumerated": poses_enumerated,
                "selector_invocations": selector_invocations,
                "executable_pose_count": len(feasible_rows),
            }
        ),
        result=status,
        failure_reason=(
            None if status == "EXECUTABLE_STAGING_FOUND" else termination
        ),
        elapsed_ms=elapsed_s * 1000.0,
        metadata={
            "classification_counts": status_counts,
            "selector_invocations": selector_invocations,
        },
    )
    return result
