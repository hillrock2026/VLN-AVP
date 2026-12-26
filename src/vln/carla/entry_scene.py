"""Measured bay-03 Entry route from the validated parking graph.

The route is the only physical entry path used by CAP-07B-04:

    actual alignment staging pose
      -> short straight connector to ``park_entry``
      -> validated 3.56 m forward-right arc
      -> validated final straight to the parking slot pose (west heading)

The arc/straight constants come from :mod:`vln.carla.underground_carpark_parking`
and :func:`vln.carla.parking_control.build_forward_right_arc`; no new curve,
waypoint or acceptance threshold is invented. The terminal pose is the same
``PARKING_SLOT_XY`` / west heading used by the validated parking runs, but this
stage only claims ``ENTRY_COMPLETED``; it does not run a parking verdict.
"""

from __future__ import annotations

import math
from datetime import datetime
from typing import Any, Optional

from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
)
from vln.carla.entry_route import build_segments, route_geometry_audit, validate_entry_route
from vln.carla.parking_control import build_forward_right_arc
from vln.carla.parking_verdict import (
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_FOOTPRINT,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.route_control import cumulative_lengths
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_POINTS,
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
    UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
)
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

__all__ = [
    "ENTRY_ROUTE_BUILDERS",
    "ENTRY_ROUTE_SELECTORS",
    "bay03_entry_route",
    "bay11_entry_route",
    "build_bay03_entry_route",
    "build_bay03_entry_route_selected",
    "build_bay11_entry_route",
    "build_bay11_entry_route_selected",
    "build_east11_entry_route",
    "build_east11_entry_route_selected",
    "select_profile_entry_route",
]


def build_bay03_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
) -> tuple[EntryRoute, dict]:
    """Build the bay-03 Entry route and return its geometry audit.

    This is the exact route the Entry skill would execute; the caller can
    inspect ``audit["ok"]``/reasons instead of receiving an exception. The
    validating wrapper :func:`bay03_entry_route` is unchanged.
    """

    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    if len(actual_pose) != 3:
        raise EntryGeometryError("actual_pose must be (x, y, yaw)")
    for value in actual_pose:
        if not math.isfinite(float(value)):
            raise EntryGeometryError("actual_pose values must be finite")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    entry_x, entry_y = PARKING_ENTRY_XY
    arc = build_forward_right_arc(
        entry_x,
        entry_y,
        PARKING_ARC_RADIUS_M,
        final_x=PARKING_SLOT_XY[0],
    )
    start_x, start_y = float(actual_pose[0]), float(actual_pose[1])
    points: list[tuple[float, float]] = [(start_x, start_y)]
    if math.hypot(start_x - entry_x, start_y - entry_y) > 0.02:
        points.append((float(entry_x), float(entry_y)))
    points.extend((float(x), float(y)) for x, y in arc[1:])
    # Remove a duplicate start point if the spawn is numerically on park_entry.
    deduped: list[tuple[float, float]] = []
    for point in points:
        if deduped and math.hypot(
            point[0] - deduped[-1][0], point[1] - deduped[-1][1]
        ) <= 1e-6:
            continue
        deduped.append(point)
    route_points = tuple(deduped)
    cumulative = tuple(cumulative_lengths(route_points))
    target_pose = (float(PARKING_SLOT_XY[0]), float(PARKING_SLOT_XY[1]))
    target_heading = float(PARKING_SLOT_HEADING_RAD)
    segments = build_segments(
        route_points,
        cumulative,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=target_heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        approach_node_id=UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
    )
    route = EntryRoute(
        task_id=task_id,
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        approach_node_id=UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
        start_pose=(start_x, start_y, float(actual_pose[2])),
        points=route_points,
        cumulative=cumulative,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_polygon=tuple((float(x), float(y)) for x, y in BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=tuple(
            (float(x), float(y)) for x, y in obstacle_points
        ),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{BAY03_ID}-entry-{route_hash[:12]}",
        source=(
            "park_entry + build_forward_right_arc(3.56 m) + validated final "
            "straight to PARKING_SLOT_XY"
        ),
    )
    audit = route_geometry_audit(route)
    return route, audit


def bay03_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
) -> tuple[EntryRoute, dict]:
    """Build and geometrically validate the bay-03 Entry route."""

    route, audit = build_bay03_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    validate_entry_route(route)
    return route, audit


def build_bay11_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
) -> tuple[EntryRoute, dict]:
    """Build the validated bay-11 Entry route and return its geometry audit.

    The route is the already-validated bay-11 parking graph path, not a new
    curve: a short connector from the measured pose to the aisle tangent
    ``BAY11_ARC_POINTS[0]``, the validated R3.5 tangent arc, and the validated
    straight to ``BAY11_SLOT_XY``. The same three parking-arc constants are the
    ones executed by the accepted bay-11 runs.
    """

    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    if len(actual_pose) != 3:
        raise EntryGeometryError("actual_pose must be (x, y, yaw)")
    for value in actual_pose:
        if not math.isfinite(float(value)):
            raise EntryGeometryError("actual_pose values must be finite")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    start_x, start_y = float(actual_pose[0]), float(actual_pose[1])
    tangent_x, tangent_y = (float(BAY11_ARC_POINTS[0][0]), float(BAY11_ARC_POINTS[0][1]))
    points: list[tuple[float, float]] = [(start_x, start_y)]
    if math.hypot(start_x - tangent_x, start_y - tangent_y) > 0.02:
        points.append((tangent_x, tangent_y))
    points.extend(
        (float(x), float(y)) for x, y in BAY11_ARC_POINTS[1:]
    )
    points.append((float(BAY11_SLOT_XY[0]), float(BAY11_SLOT_XY[1])))
    deduped: list[tuple[float, float]] = []
    for point in points:
        if deduped and math.hypot(
            point[0] - deduped[-1][0], point[1] - deduped[-1][1]
        ) <= 1e-6:
            continue
        deduped.append(point)
    route_points = tuple(deduped)
    cumulative = tuple(cumulative_lengths(route_points))
    target_pose = (float(BAY11_SLOT_XY[0]), float(BAY11_SLOT_XY[1]))
    target_heading = float(PARKING_SLOT_HEADING_RAD)
    segments = build_segments(
        route_points,
        cumulative,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=target_heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_id=BAY11_ID,
        slot_node_id=BAY11_SLOT_NODE_ID,
        approach_node_id=BAY11_TURN_NODE_ID,
    )
    route = EntryRoute(
        task_id=task_id,
        bay_id=BAY11_ID,
        slot_node_id=BAY11_SLOT_NODE_ID,
        approach_node_id=BAY11_TURN_NODE_ID,
        start_pose=(start_x, start_y, float(actual_pose[2])),
        points=route_points,
        cumulative=cumulative,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_polygon=tuple((float(x), float(y)) for x, y in BAY11_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=tuple(
            (float(x), float(y)) for x, y in obstacle_points
        ),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{BAY11_ID}-entry-{route_hash[:12]}",
        source=(
            "validated bay11 aisle tangent + R3.5 tangent arc + validated "
            "straight to BAY11_SLOT_XY"
        ),
    )
    audit = route_geometry_audit(route)
    return route, audit


def bay11_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
) -> tuple[EntryRoute, dict]:
    """Build and geometrically validate the bay-11 Entry route."""

    route, audit = build_bay11_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    validate_entry_route(route)
    return route, audit


def build_east11_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
) -> tuple[EntryRoute, dict]:
    """Descriptor-driven Entry route for the measured east11 target."""

    from vln.carla.parking_target_descriptor import require_target_descriptor
    from vln.carla.target_profile_factories import build_descriptor_entry_route

    return build_descriptor_entry_route(
        require_target_descriptor("east11"),
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )


#: Production Entry-route builders keyed by the bound target identity. An
#: absent identity is reported as unsupported instead of being substituted.
#:
#: These are the fixed, previously validated profile routes. They are kept for
#: joint-candidate/approach evidence, which evaluates the profile route at the
#: alignment reference pose. The Alignment -> Entry production path uses
#: :data:`ENTRY_ROUTE_SELECTORS` below.
ENTRY_ROUTE_BUILDERS = {
    (BAY03_ID, PARKING_SLOT_NODE_ID): build_bay03_entry_route,
    (BAY11_ID, BAY11_SLOT_NODE_ID): build_bay11_entry_route,
    ("east11", "east11_slot"): build_east11_entry_route,
}


def _selected_entry_route(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    fixed_route,
    fixed_audit: dict,
    entry_xy,
    slot_pose,
    bay_polygon,
    alignment_target_factory,
    obstacle_points=(),
    tolerances=None,
    budget=None,
    recover_from_rejection: bool = False,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    recovery_closed_loop_evidence: Any = None,
    include_alignment_replan: bool = True,
    planning_only: bool = False,
):
    """Return the selected validated Entry route, or the rejected profile.

    The fixed profile route is candidate zero inside the planner; when it is
    feasible the returned route is byte-identical to today's production route.
    When it is not, a scene-derived candidate is selected. If nothing is
    feasible, the profile route is returned with ``ok=False`` and the real
    candidate rejection reasons for the caller's SAFE_STOP.
    """

    # Lazy import keeps the fixed profile builders importable without pulling
    # the scene maneuver / north-W6 connector graph into every caller (that
    # graph transitively imports this module).
    from vln.carla.entry_maneuvers import (
        ENTRY_SELECTION_SELECTED,
        select_entry_route,
    )

    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    obstacles = tuple(
        (float(point[0]), float(point[1])) for point in obstacle_points
    )
    alignment_target = alignment_target_factory(
        task_id=task_id, obstacle_points=obstacles
    )
    selection = select_entry_route(
        task_id=task_id,
        start_pose=actual_pose,
        production_route=fixed_route,
        entry_xy=entry_xy,
        target_pose=slot_pose[:2],
        target_heading_rad=float(slot_pose[2]),
        bay_polygon=bay_polygon,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=tolerances,
        budget=budget,
        alignment_target=alignment_target,
        recover_from_rejection=bool(recover_from_rejection),
        recovery_evidence_mode=recovery_evidence_mode,
        recovery_evidence_now_utc=recovery_evidence_now_utc,
        recovery_evidence_expectation=recovery_evidence_expectation,
        recovery_closed_loop_evidence=recovery_closed_loop_evidence,
        include_alignment_replan=bool(include_alignment_replan),
        planning_only=bool(planning_only),
        include_planning_directions=bool(planning_only),
    )
    selection_metadata = selection.to_metadata()
    if selection.status == ENTRY_SELECTION_SELECTED and selection.selected is not None:
        audit = dict(selection.selected.audit)
        audit["candidate_selection"] = selection_metadata
        # Carry the actuator/closed-loop verdict with the selected route so a
        # downstream READY_FOR_EXECUTION check cannot silently drop it.
        audit["execution_ready"] = bool(selection.execution_ready)
        audit["reachability"] = selection.selected_reachability
        audit["summary_route_source"] = (
            (selection.selected.audit or {}).get("route_source")
            or getattr(selection.selected.route, "source", None)
            or "SELECTED_ROUTE"
        )
        audit["returned_route_source"] = getattr(
            selection.selected.route, "source", None
        )
        audit["returned_route_selected"] = True
        audit["reachability_counts"] = selection_metadata.get(
            "reachability_counts"
        ) or {}
        if not selection.execution_ready:
            audit["execution_reasons"] = list(
                (selection.selected_reachability or {}).get("reasons") or ()
            )
        try:
            from vln.skills.entry_candidate_binding import (
                build_entry_candidate_binding,
            )

            binding = build_entry_candidate_binding(
                selection.selected.route,
                audit,
                task_id=task_id,
                pose_state={
                    "x": float(actual_pose[0]),
                    "y": float(actual_pose[1]),
                    "yaw_rad": float(actual_pose[2]),
                },
                pose_source="entry_route_selector.actual_pose",
                budget=budget,
            )
            audit["entry_candidate_binding"] = binding.to_metadata()
        except Exception as error:  # noqa: BLE001 - binding evidence only
            audit["entry_candidate_binding_error"] = (
                f"{type(error).__name__}: {error}"
            )
        return selection.selected.route, audit
    audit = dict(fixed_audit)
    reasons = list(fixed_audit.get("reasons") or ())
    reasons.extend(selection.reasons)
    audit["ok"] = False
    audit["reasons"] = list(dict.fromkeys(reasons))
    audit["candidate_selection"] = selection_metadata
    audit["execution_ready"] = False
    audit["reachability"] = selection.selected_reachability
    # Never present the fixed profile route as a selected result when no
    # candidate was selected; keep it as an explicitly labelled fallback.
    audit["summary_route_source"] = "NONE_UNSELECTED"
    audit["returned_route_source"] = getattr(fixed_route, "source", None)
    audit["returned_route_selected"] = False
    audit["reachability_counts"] = selection_metadata.get(
        "reachability_counts"
    ) or {}
    return fixed_route, audit


def build_east11_entry_route_selected(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
    recover_from_rejection: bool = False,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    recovery_closed_loop_evidence: Any = None,
    include_alignment_replan: bool = True,
    planning_only: bool = False,
) -> tuple[EntryRoute, dict]:
    """Descriptor-driven selected Entry route for the measured east11 target."""

    from vln.carla.parking_target_descriptor import require_target_descriptor
    from vln.carla.target_profile_factories import (
        build_descriptor_alignment_target,
    )

    descriptor = require_target_descriptor("east11")
    fixed_route, fixed_audit = build_east11_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )

    def alignment_target_factory(**kwargs):
        return build_descriptor_alignment_target(descriptor, **kwargs)

    return _selected_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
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


def build_bay03_entry_route_selected(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
    recover_from_rejection: bool = False,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    recovery_closed_loop_evidence: Any = None,
    include_alignment_replan: bool = True,
    planning_only: bool = False,
) -> tuple[EntryRoute, dict]:
    """Selected production Entry route for the bay-03 bound target."""

    from vln.carla.alignment_scene import bay03_alignment_target

    fixed_route, fixed_audit = build_bay03_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    return _selected_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        fixed_route=fixed_route,
        fixed_audit=fixed_audit,
        entry_xy=PARKING_ENTRY_XY,
        slot_pose=(*PARKING_SLOT_XY, PARKING_SLOT_HEADING_RAD),
        bay_polygon=tuple(BAY03_POLYGON),
        alignment_target_factory=bay03_alignment_target,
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


def build_bay11_entry_route_selected(
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
    recover_from_rejection: bool = False,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    recovery_closed_loop_evidence: Any = None,
    include_alignment_replan: bool = True,
    planning_only: bool = False,
) -> tuple[EntryRoute, dict]:
    """Selected production Entry route for the bay-11 bound target."""

    from vln.carla.alignment_scene import bay11_alignment_target

    fixed_route, fixed_audit = build_bay11_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    return _selected_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        fixed_route=fixed_route,
        fixed_audit=fixed_audit,
        entry_xy=BAY11_ARC_START_XY,
        slot_pose=(*BAY11_SLOT_XY, PARKING_SLOT_HEADING_RAD),
        bay_polygon=tuple(BAY11_POLYGON),
        alignment_target_factory=bay11_alignment_target,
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


#: Production Entry-route *selectors* used by the Alignment feasibility check
#: and the Entry stage. Same callable signature as the fixed builders above.
ENTRY_ROUTE_SELECTORS = {
    (BAY03_ID, PARKING_SLOT_NODE_ID): build_bay03_entry_route_selected,
    (BAY11_ID, BAY11_SLOT_NODE_ID): build_bay11_entry_route_selected,
    ("east11", "east11_slot"): build_east11_entry_route_selected,
}


def select_profile_entry_route(
    profile,
    *,
    task_id: str,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...] = (),
    tolerances: EntryTolerances | None = None,
    budget: EntryBudget | None = None,
    recover_from_rejection: bool = False,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    recovery_closed_loop_evidence: Any = None,
    include_alignment_replan: bool = True,
    planning_only: bool = False,
) -> tuple[EntryRoute, dict]:
    """Selected production Entry route for a resolved target profile.

    The profile's validated fixed route is candidate zero; an alternate is
    returned only when the fixed route fails the production audit. This keeps
    ``PARKING_TARGET_PROFILES.entry_route`` as the measured profile factory
    while giving the Entry stage the same selection the Alignment feasibility
    check sees.
    """

    fixed_route, fixed_audit = profile.entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    return _selected_entry_route(
        task_id=task_id,
        actual_pose=actual_pose,
        fixed_route=fixed_route,
        fixed_audit=fixed_audit,
        entry_xy=profile.entry_xy,
        slot_pose=profile.slot_pose,
        bay_polygon=profile.bay_polygon,
        alignment_target_factory=profile.alignment_target,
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
