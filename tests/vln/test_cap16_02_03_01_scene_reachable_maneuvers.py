"""CAP-16-02-03-01: scene-derived reachable Entry maneuver tests.

Covers the new radius-adaptive arc / multi-arc / extended lead-in / approach-pose
families, their analytic continuity, the production budget guard, the
conservative curvature peak and sampling-resolution guard (P3-2/P3-3), the
fail-closed execution_ready semantics (P3-4), and a real-scene regression that
reproduces the pre-change 86-candidate baseline.

No CARLA, Kernel or motion is involved. A selected candidate is a planning
result, never an execution authorization.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import pytest

from vln.carla.entry_maneuver_extension import (
    FAMILY_APPROACH_POSE,
    FAMILY_ARC_ADAPTIVE,
    FAMILY_ARC_LINE_ARC,
    FAMILY_LEAD_IN_EXTENDED,
    FAMILY_MULTI_ARC,
    SCENE_MANEUVER_FAMILIES,
    command_feasible_radius,
    continuity_metrics,
    forward_free_depth,
    generate_scene_maneuvers,
    kinematic_min_radius,
    radius_ladder,
    solve_tangent_arc,
)
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_REJECTED,
    ENTRY_CANDIDATE_VALIDATED,
    _REACHABILITY_TIER,
    _candidate_from_route,
    build_entry_route_from_points,
    generate_entry_candidates,
)
from vln.carla.entry_reachability import (
    STATUS_FEASIBLE_ACTUATOR,
    STATUS_FEASIBLE_CLOSED_LOOP,
    STATUS_INFEASIBLE,
    STATUS_UNKNOWN,
    curvature_summary,
    evaluate_entry_reachability,
)
from vln.carla.entry_scene import select_profile_entry_route
from vln.carla.north_w6_connector_search import Pose2D, arc_primitive, line_primitive
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    cumulative_lengths,
)
from vln.carla.target_profiles import require_target_profile
from vln.carla.underground_carpark_parking import (
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"

REAL_POSE = (-4.0633, -17.1743, math.radians(-89.7109))


@dataclass(frozen=True)
class _Route:
    points: tuple
    cumulative: tuple
    length_m: float


def _route(points) -> _Route:
    pts = tuple((float(p[0]), float(p[1])) for p in points)
    cumulative = [0.0]
    for a, b in zip(pts, pts[1:]):
        cumulative.append(cumulative[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return _Route(pts, tuple(cumulative), cumulative[-1])


# --------------------------------------------------------------------------- #
# A. Vehicle / scene derived bounds
# --------------------------------------------------------------------------- #


def test_kinematic_and_command_radius_bounds_come_from_the_model() -> None:
    assert kinematic_min_radius(WHEELBASE, MAX_STEER_EFF) == pytest.approx(
        3.0, abs=1e-6
    )
    assert command_feasible_radius(
        WHEELBASE, MAX_STEER_EFF, STEER_COMMAND_LIMIT
    ) == pytest.approx(3.51255, abs=1e-4)
    # A command-feasible radius always needs less than the kinematic limit.
    assert command_feasible_radius(
        WHEELBASE, MAX_STEER_EFF, STEER_COMMAND_LIMIT
    ) > kinematic_min_radius(WHEELBASE, MAX_STEER_EFF)


def test_forward_free_depth_uses_polygon_and_obstacles() -> None:
    polygon = ((-5.0, -5.0), (5.0, 0.0), (-5.0, 5.0))
    # From the interior, heading north, the first polygon edge is 2.5 m away.
    depth = forward_free_depth(
        start_pose=(0.0, 0.0, math.pi / 2.0),
        bay_polygon=polygon,
        obstacle_points=(),
        footprint=PARKING_FOOTPRINT,
        max_probe_m=20.0,
    )
    assert depth == pytest.approx(2.5, abs=1e-6)
    # An obstacle inside the swept band shortens the measured depth.
    blocked = forward_free_depth(
        start_pose=(0.0, 0.0, math.pi / 2.0),
        bay_polygon=polygon,
        obstacle_points=((0.2, 1.0),),
        footprint=PARKING_FOOTPRINT,
        max_probe_m=20.0,
    )
    assert blocked <= depth
    assert blocked == pytest.approx(1.0, abs=1e-6)


def test_solve_tangent_arc_lands_on_the_target_line() -> None:
    # Heading south at (0,0), ending west at (-5,-5): a 90 deg right turn of
    # R=5 exactly reaches the target, so the final straight is zero.
    solved = solve_tangent_arc(
        start_pose=(0.0, 0.0, -math.pi / 2.0),
        target_pose=(-5.0, -5.0),
        target_heading_rad=math.pi,
    )
    assert solved is not None
    radius, straight, delta = solved
    assert radius == pytest.approx(5.0, abs=1e-4)
    assert straight == pytest.approx(0.0, abs=1e-4)
    assert delta == pytest.approx(-math.pi / 2.0, abs=1e-6)
    primitives = [
        arc_primitive(Pose2D(0.0, 0.0, -math.pi / 2.0), radius, delta)
    ]
    end = primitives[0].end
    assert math.hypot(end.x - (-5.0), end.y - (-5.0)) <= 1e-3
    assert math.remainder(end.yaw_rad - math.pi, 2.0 * math.pi) == pytest.approx(
        0.0, abs=1e-6
    )


def test_solve_tangent_arc_rejects_degenerate_headings() -> None:
    assert (
        solve_tangent_arc(
            start_pose=(0.0, 0.0, 0.0),
            target_pose=(5.0, 0.0),
            target_heading_rad=0.0,
        )
        is None
    )
    assert (
        solve_tangent_arc(
            start_pose=(0.0, 0.0, 0.0),
            target_pose=(5.0, 0.0),
            target_heading_rad=math.pi,
        )
        is None
    )


def test_radius_ladder_is_bounded_and_contains_the_solved_radius() -> None:
    ladder = radius_ladder(
        r_min=3.0, r_command=3.51, r_solved=4.10, r_cap=5.2, steps=5
    )
    assert ladder == tuple(sorted(ladder))
    assert any(abs(value - 4.10) < 1e-3 for value in ladder)
    assert min(ladder) >= 3.51 - 1e-6
    assert max(ladder) <= 5.2 + 1e-6
    assert len({round(value, 3) for value in ladder}) == len(ladder)


# --------------------------------------------------------------------------- #
# B. Generated families: shape, continuity, limits
# --------------------------------------------------------------------------- #


def _synthetic_maneuvers():
    return generate_scene_maneuvers(
        start_pose=(0.0, 0.0, -math.pi / 2.0),
        target_pose=(-5.0, -5.0),
        target_heading_rad=math.pi,
        bay_polygon=((-8.0, -8.0), (2.0, -8.0), (2.0, 2.0), (-8.0, 2.0)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        command_limit=STEER_COMMAND_LIMIT,
        max_total_length_m=15.0,
    )


def test_generated_families_are_forward_and_continuous() -> None:
    maneuvers = _synthetic_maneuvers()
    assert maneuvers, "synthetic scene must generate maneuvers"
    families = {maneuver.family for maneuver in maneuvers}
    assert FAMILY_ARC_ADAPTIVE in families
    for maneuver in maneuvers:
        assert maneuver.family in SCENE_MANEUVER_FAMILIES
        assert maneuver.points[0] == pytest.approx((0.0, 0.0), abs=1e-6)
        assert maneuver.points[-1] == pytest.approx((-5.0, -5.0), abs=1e-4)
        assert maneuver.metrics["position_continuous"] is True
        assert maneuver.metrics["tangent_continuous"] is True
        # Forward-only: no reverse primitive is ever generated.
        assert all(
            primitive.signed_curvature_1pm is not None
            for primitive in maneuver.primitives
        )
        assert maneuver.path_length_m <= 15.0 + 1e-6


def test_larger_radius_reduces_peak_steering_demand() -> None:
    tight = _route(
        [
            (
                4.0 * math.cos(math.radians(90.0) * index / 40),
                4.0 * math.sin(math.radians(90.0) * index / 40),
            )
            for index in range(41)
        ]
    )
    wide = _route(
        [
            (
                6.0 * math.cos(math.radians(90.0) * index / 40),
                6.0 * math.sin(math.radians(90.0) * index / 40),
            )
            for index in range(41)
        ]
    )
    tight_result = evaluate_entry_reachability(tight)
    wide_result = evaluate_entry_reachability(wide)
    assert wide_result.required_steer_deg < tight_result.required_steer_deg
    assert wide_result.required_command < tight_result.required_command


def test_multi_arc_curvature_does_not_exceed_its_declared_radius() -> None:
    for maneuver in _synthetic_maneuvers():
        if maneuver.radius_m is None:
            continue
        result = evaluate_entry_reachability(_route(maneuver.points))
        assert result.max_curvature_m1 is not None
        # Curvature is bounded by the arc radius; the small tolerance covers
        # polyline sampling noise at a joint.
        assert result.max_curvature_m1 <= 1.0 / maneuver.radius_m + 2e-3


def test_continuity_metrics_flag_a_position_gap() -> None:
    first = line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0)
    displaced = line_primitive(Pose2D(0.0, 0.5, 0.0), 1.0)
    metrics = continuity_metrics((first, displaced))
    assert metrics["position_continuous"] is False
    assert metrics["time_continuous"] is False


def test_continuity_metrics_report_a_gear_free_arc_line_join() -> None:
    arc = arc_primitive(Pose2D(0.0, 0.0, 0.0), 4.0, math.pi / 2.0)
    straight = line_primitive(arc.end, 1.0)
    metrics = continuity_metrics((arc, straight))
    assert metrics["position_continuous"] is True
    assert metrics["tangent_continuous"] is True
    assert metrics["max_curvature_step_1pm"] == pytest.approx(0.25, abs=1e-6)


# --------------------------------------------------------------------------- #
# C. Reachability propagation, sampling and fail-closed readiness
# --------------------------------------------------------------------------- #


def test_vertex_curvature_upper_bound_is_the_reported_peak() -> None:
    points = _route(
        [
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (2.0, 1.0),
            (2.0, 2.0),
        ]
    )
    summary = curvature_summary(points.points, points.cumulative)
    assert summary["max_abs_curvature_m1"] == pytest.approx(
        max(
            summary["windowed_max_abs_curvature_m1"],
            summary["vertex_max_abs_curvature_m1"],
        ),
        abs=1e-6,
    )


def test_long_chord_across_a_real_turn_is_flagged_as_coarse() -> None:
    points = _route([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    summary = curvature_summary(points.points, points.cumulative)
    assert summary["sampling_resolution_ok"] is False
    assert summary["coarse_turn_segments"] >= 1
    result = evaluate_entry_reachability(points)
    assert result.geometric_status == "INFEASIBLE"
    assert result.overall_reachability == STATUS_INFEASIBLE
    assert any(
        reason.startswith("trajectory_sampling_coarse")
        for reason in result.reasons
    )


def test_a_long_straight_is_not_flagged_as_coarse() -> None:
    points = _route([(0.0, 0.0), (3.0, 0.0), (6.0, 0.0)])
    summary = curvature_summary(points.points, points.cumulative)
    assert summary["sampling_resolution_ok"] is True
    assert summary["coarse_turn_segments"] == 0


def test_duplicate_points_are_geometry_infeasible() -> None:
    points = _route([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0)])
    result = evaluate_entry_reachability(points)
    assert result.geometric_status == "INFEASIBLE"
    assert result.execution_ready is False


def test_execution_ready_is_fail_closed() -> None:
    # A synthetic actuator-only result is never execution ready.
    gap = evaluate_entry_reachability(
        _route(
            [
                (
                    4.1 * math.cos(math.radians(90.0) * index / 40),
                    4.1 * math.sin(math.radians(90.0) * index / 40),
                )
                for index in range(41)
            ]
        )
    )
    assert gap.overall_reachability == STATUS_FEASIBLE_ACTUATOR
    assert gap.execution_ready is False
    metadata = gap.to_metadata()
    assert metadata["execution_ready"] is False


def test_unknown_never_outranks_a_proven_executable_tier() -> None:
    assert (
        _REACHABILITY_TIER[STATUS_FEASIBLE_CLOSED_LOOP]
        < _REACHABILITY_TIER[STATUS_UNKNOWN]
    )
    assert (
        _REACHABILITY_TIER[STATUS_FEASIBLE_ACTUATOR]
        < _REACHABILITY_TIER[STATUS_UNKNOWN]
    )
    assert (
        _REACHABILITY_TIER[STATUS_UNKNOWN]
        < _REACHABILITY_TIER[STATUS_INFEASIBLE]
    )


def test_entry_budget_rejects_an_over_long_route() -> None:
    route = build_entry_route_from_points(
        task_id="cap16-02-03-01-budget",
        bay_id="synthetic",
        slot_node_id="slot",
        approach_node_id="approach",
        start_pose=(0.0, 0.0, 0.0),
        points=[(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)],
        target_pose=(20.0, 0.0),
        target_heading_rad=0.0,
        bay_polygon=((-5.0, -5.0), (25.0, -5.0), (25.0, 5.0), (-5.0, 5.0)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="synthetic over-long route",
    )
    candidate = _candidate_from_route(
        candidate_id="LONG",
        family="TEST",
        route=route,
        start_pose=(0.0, 0.0, 0.0),
        obstacle_evidence_present=True,
        execution_supported=True,
        directions=("FORWARD",),
        gear_transitions=0,
        budget=EntryBudget(max_total_distance_m=15.0),
    )
    assert candidate.status == ENTRY_CANDIDATE_REJECTED
    assert any(
        reason.startswith("route_length_exceeds_budget")
        for reason in candidate.reasons
    )


# --------------------------------------------------------------------------- #
# D. Real bay-03 scene: baseline reproduction and capability comparison
# --------------------------------------------------------------------------- #

pytestmark_scene = pytest.mark.skipif(
    not PROBE.is_file(), reason="geometry probe evidence is absent"
)


@pytest.fixture(scope="module")
def real_probe():
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )
    return obstacles


@pytest.fixture(scope="module")
def enhanced_selection(real_probe):
    route, audit = select_profile_entry_route(
        require_target_profile("bay03", "park_slot"),
        task_id="cap16-02-03-01-scene",
        actual_pose=REAL_POSE,
        obstacle_points=real_probe,
    )
    return route, audit


@pytest.fixture(scope="module")
def baseline_candidates(real_probe):
    from vln.carla.entry_scene import build_bay03_entry_route

    route, _audit = build_bay03_entry_route(
        task_id="cap16-02-03-01-baseline",
        actual_pose=REAL_POSE,
        obstacle_points=real_probe,
    )
    return generate_entry_candidates(
        task_id="cap16-02-03-01-baseline",
        start_pose=REAL_POSE,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=real_probe,
        include_scene_reachable=False,
    )


@pytestmark_scene
def test_original_baseline_is_reproduced(baseline_candidates) -> None:
    # The pre-change pipeline produced exactly 86 candidates on this scene.
    assert len(baseline_candidates) == 86
    assert {item.candidate_id for item in baseline_candidates}


@pytestmark_scene
def test_enhanced_generation_is_additive(enhanced_selection, baseline_candidates):
    _route, audit = enhanced_selection
    selection = audit["candidate_selection"]
    assert selection["counts"]["generated"] > len(baseline_candidates)
    enhanced_ids = {item["candidate_id"] for item in selection["candidates"]}
    baseline_ids = {item.candidate_id for item in baseline_candidates}
    assert baseline_ids <= enhanced_ids
    new_families = {
        FAMILY_ARC_ADAPTIVE,
        FAMILY_ARC_LINE_ARC,
        FAMILY_LEAD_IN_EXTENDED,
        FAMILY_APPROACH_POSE,
    }
    assert new_families & {item["family"] for item in selection["candidates"]}


@pytestmark_scene
def test_every_candidate_keeps_the_production_limits(enhanced_selection) -> None:
    _route, audit = enhanced_selection
    for candidate in audit["candidate_selection"]["candidates"]:
        reachability = candidate["reachability"]
        assert reachability["max_physical_steer_deg"] == pytest.approx(45.0)
        assert reachability["max_commandable_steer_deg"] == pytest.approx(40.5)
        assert reachability["overall_reachability"] in {
            "FEASIBLE_GEOMETRY",
            "FEASIBLE_ACTUATOR",
            "FEASIBLE_CLOSED_LOOP",
            "UNKNOWN",
            "BLOCKED",
            "INFEASIBLE",
        }


@pytestmark_scene
def test_real_selection_is_command_feasible_but_not_execution_ready(
    enhanced_selection,
) -> None:
    _route, audit = enhanced_selection
    selection = audit["candidate_selection"]
    assert selection["status"] == "SELECTED"
    assert audit["execution_ready"] is False
    assert selection["execution_ready_count"] == 0
    selected = selection["selected"]
    assert selected["status"] == ENTRY_CANDIDATE_VALIDATED
    assert selected["family"] in SCENE_MANEUVER_FAMILIES
    reachability = selected["reachability"]
    assert reachability["geometric_status"] == "FEASIBLE"
    assert reachability["physical_steering_status"] == "FEASIBLE"
    assert reachability["command_mapping_status"] == "FEASIBLE"
    assert reachability["required_command"] <= 0.9 + 1e-9
    assert reachability["closed_loop_status"] == "UNKNOWN"
    assert reachability["overall_reachability"] == STATUS_FEASIBLE_ACTUATOR
    # The new candidate is a larger-radius arc than the validated 3.56 m one.
    assert reachability["min_curvature_radius_m"] >= 3.56
    assert selected["route_length_m"] <= EntryBudget().max_total_distance_m


@pytestmark_scene
def test_real_scene_has_zero_execution_ready_and_no_widened_band(
    enhanced_selection,
) -> None:
    _route, audit = enhanced_selection
    selection = audit["candidate_selection"]
    # No candidate is execution-ready in this scene: the closed-loop response
    # evidence band (not geometry/command) is the binding constraint.
    assert selection["execution_ready_count"] == 0
    reachability = audit["reachability"]
    assert reachability["closed_loop_status"] in {"UNKNOWN", "INFEASIBLE"}
    assert any(
        reason.startswith(
            ("required_steer_inside_evidence_gap", "required_steer_exceeds")
        )
        for reason in reachability["reasons"]
        + [
            reason
            for candidate in selection["candidates"]
            for reason in candidate["reachability"]["reasons"]
        ]
    )
