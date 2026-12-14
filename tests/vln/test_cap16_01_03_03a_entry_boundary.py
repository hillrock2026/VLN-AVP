"""CAP-16-01-03-03A offline tests: directional Entry bay-boundary semantics.

These tests replay the run-05 real pose
(``cap-16-01-03-02/carla/run-05-live-pipeline``) against the production
bay03 route and assert that:

* the opening edges the authorised route is allowed to cross are no longer
  counted as wall penetration;
* the back wall (south) and the row end (west) still report real
  penetration, including the exact 0.9238 m excursion that stopped run-05;
* every ambiguous or missing piece of evidence falls back to the previous
  strict metric (deepest corner to the nearest polygon edge) instead of
  silently granting an exemption.

No CARLA, Kernel or model call is involved.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.bay_boundary import (
    EDGE_OPENING,
    EDGE_WALL,
    FAIL_POLYGON_NOT_CONVEX,
    FAIL_ROUTE_ENDPOINTS,
    FAIL_ROUTE_LEAVES_BAY,
    FAIL_ROUTE_TOUCHES_BOUNDARY,
    FAIL_TARGET_OUTSIDE,
    FAIL_REFERENCE_NOT_INSIDE,
    REASON_AUTHORIZED_ROUTE_CROSSING,
    REASON_ENTRY_END_START_FOOTPRINT,
    REASON_WALL_AMBIGUOUS_ORIENTATION,
    build_entry_bay_boundary,
    entry_bay_boundary_for_route,
    evaluate_entry_boundary_guard,
    evaluate_footprint_wall_penetration,
)
from vln.carla.entry_scene import build_bay03_entry_route, build_bay11_entry_route
from vln.carla.entry_terminal import boundary_floor_guard, footprint_bay_penetration_m
from vln.carla.parking_geometry import point_in_polygon
from vln.carla.parking_verdict import (
    BAY03_POLYGON,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)

LIMIT_M = 0.75

#: The measured post-Alignment pose the run-05 Entry route started from.
ENTRY_START = (-4.0633, -17.1743, math.radians(-89.7109))
#: The real pose recorded when the production guard stopped run-05.
REAL_FINAL = (-5.7167, -20.6982, math.radians(-122.5488))
#: The analytically route-aligned pose at the segment boundary (s=4.2 m).
ALIGNED_AT_SEGMENT_END = (-5.6784, -20.7614, math.radians(-148.75))

#: A synthetic 6 m x 2.5 m slot with its mouth on the east end.
PERPENDICULAR_BAY = (
    (-6.0, -18.5),
    (-12.0, -18.5),
    (-12.0, -21.0),
    (-6.0, -21.0),
)
PERPENDICULAR_START = (-2.0, -19.75, math.pi)
PERPENDICULAR_ROUTE = (
    (-2.0, -19.75),
    (-4.0, -19.75),
    (-6.5, -19.75),
    (-9.0, -19.75),
)
PERPENDICULAR_TARGET = (-9.0, -19.75)


_ROUTE_CACHE: dict = {}


def _bay03_route():
    if "bay03" not in _ROUTE_CACHE:
        route, _audit = build_bay03_entry_route(
            task_id="cap16-01-03-03a",
            actual_pose=ENTRY_START,
            obstacle_points=(),
        )
        _ROUTE_CACHE["bay03"] = route
    return _ROUTE_CACHE["bay03"]


def _bay11_route():
    if "bay11" not in _ROUTE_CACHE:
        route, _audit = build_bay11_entry_route(
            task_id="cap16-01-03-03a",
            actual_pose=(-4.2228, -10.9304, math.radians(-81.3826)),
            obstacle_points=(),
        )
        _ROUTE_CACHE["bay11"] = route
    return _ROUTE_CACHE["bay11"]


def _bay03_model():
    if "bay03_model" not in _ROUTE_CACHE:
        _ROUTE_CACHE["bay03_model"] = entry_bay_boundary_for_route(_bay03_route())
    return _ROUTE_CACHE["bay03_model"]


def _perpendicular_model():
    if "perp_model" not in _ROUTE_CACHE:
        _ROUTE_CACHE["perp_model"] = build_entry_bay_boundary(
            bay_polygon=PERPENDICULAR_BAY,
            start_pose=PERPENDICULAR_START,
            target_xy=PERPENDICULAR_TARGET,
            target_heading_rad=math.pi,
            footprint=PARKING_FOOTPRINT,
            route_points=PERPENDICULAR_ROUTE,
        )
    return _ROUTE_CACHE["perp_model"]


def _evaluate(pose, model=None):
    model = model or _bay03_model()
    return evaluate_footprint_wall_penetration(
        pose[0], pose[1], pose[2], PARKING_FOOTPRINT, model
    )


def _legacy(pose, polygon=BAY03_POLYGON):
    return footprint_bay_penetration_m(
        pose[0], pose[1], pose[2], PARKING_FOOTPRINT, polygon
    )


# 1. Opening-edge identity from measured evidence.
def test_bay03_openings_follow_route_crossing_and_entry_end() -> None:
    model = _bay03_model()
    assert model.fail_closed_reason is None
    # Polygon order: 0 north/aisle long edge, 1 west end, 2 south/back wall,
    # 3 east end.
    assert model.opening_edge_indices == (0, 3)
    assert model.wall_edge_indices == (1, 2)
    assert model.route_crossing_edge_indices == (0,)
    assert model.edges[0].kind == EDGE_OPENING
    assert model.edges[0].reason == REASON_AUTHORIZED_ROUTE_CROSSING
    assert model.edges[3].kind == EDGE_OPENING
    assert model.edges[3].reason == REASON_ENTRY_END_START_FOOTPRINT
    assert model.edges[1].kind == EDGE_WALL
    assert model.edges[2].kind == EDGE_WALL


# 2. Vehicle footprint legally crossing the opening edge.
def test_mid_entry_opening_crossing_is_not_a_wall_penetration() -> None:
    # The aligned pivot pose overhangs the aisle edge by 1.23 m and the east
    # entry end by 0.95 m; neither is a wall. Only the 0.47 m back-wall
    # excursion remains.
    result = _evaluate(ALIGNED_AT_SEGMENT_END)
    assert result.fail_closed_reason is None
    assert result.reference_inside is True
    assert result.edge_index == 2
    assert result.edge_kind == EDGE_WALL
    assert result.depth_m == pytest.approx(0.4735, abs=2e-3)
    assert result.depth_m < LIMIT_M
    assert _legacy(ALIGNED_AT_SEGMENT_END) == pytest.approx(1.2307, abs=2e-3)
    assert _legacy(ALIGNED_AT_SEGMENT_END) > LIMIT_M


# 3. A pose whose only out-of-bay corners are opening crossings.
def test_opening_only_overhang_has_zero_wall_penetration() -> None:
    pose = (
        ALIGNED_AT_SEGMENT_END[0],
        ALIGNED_AT_SEGMENT_END[1] + 0.5,
        ALIGNED_AT_SEGMENT_END[2],
    )
    result = _evaluate(pose)
    assert result.fail_closed_reason is None
    assert result.footprint_inside is False
    assert result.depth_m == 0.0
    assert _legacy(pose) > LIMIT_M  # the old metric was opening-dominated


# 4. Normal state before the reference point enters the bay.
def test_pre_entry_pose_falls_back_to_the_strict_metric() -> None:
    result = _evaluate(ENTRY_START)
    assert result.reference_inside is False
    assert result.fail_closed_reason == FAIL_REFERENCE_NOT_INSIDE
    assert result.depth_m == pytest.approx(_legacy(ENTRY_START), abs=1e-9)
    assert result.depth_m > LIMIT_M


# 5. The real far-wall excursion recorded in run-05 is still detected.
def test_real_final_pose_detects_the_back_wall_not_the_opening() -> None:
    result = _evaluate(REAL_FINAL)
    assert result.fail_closed_reason is None
    assert result.edge_index == 2
    assert result.edge_kind == EDGE_WALL
    assert result.corner_xy == pytest.approx((-6.2710, -23.3138), abs=1e-3)
    assert result.depth_m == pytest.approx(0.9238, abs=1e-3)
    assert result.depth_m > LIMIT_M
    # The old metric was dominated by the 1.8074 m opening crossing.
    assert _legacy(REAL_FINAL) == pytest.approx(1.8074, abs=1e-3)
    assert result.depth_m < _legacy(REAL_FINAL)


# 6. Side walls and the far end of a perpendicular bay are still walls.
def test_side_and_far_wall_penetration_is_still_detected() -> None:
    model = _perpendicular_model()
    assert model.opening_edge_indices == (3,)
    assert model.wall_edge_indices == (0, 1, 2)

    north_side = _evaluate((-9.0, -18.6, math.pi), model)
    assert north_side.edge_index == 0
    assert north_side.edge_kind == EDGE_WALL
    assert north_side.depth_m == pytest.approx(0.84, abs=1e-3)
    assert north_side.depth_m > LIMIT_M

    south_side = _evaluate((-9.0, -20.9, math.pi), model)
    assert south_side.edge_index == 2
    assert south_side.depth_m == pytest.approx(0.84, abs=1e-3)
    assert south_side.depth_m > LIMIT_M

    far_end = _evaluate((-10.8, -19.75, math.pi), model)
    assert far_end.edge_index == 1
    assert far_end.edge_kind == EDGE_WALL
    assert far_end.depth_m == pytest.approx(1.303, abs=1e-3)
    assert far_end.depth_m > LIMIT_M

    # Crossing the authorised mouth end is not a penetration.
    mouth = _evaluate((-7.5, -19.75, math.pi), model)
    assert mouth.depth_m == 0.0
    assert _legacy((-7.5, -19.75, math.pi), PERPENDICULAR_BAY) > LIMIT_M


# 7. Footprint-corner attribution uses the boundary the corner exits through.
def test_corner_attribution_uses_the_exit_edge() -> None:
    real = _evaluate(REAL_FINAL)
    assert real.corner_xy == pytest.approx((-6.2710, -23.3138), abs=1e-3)
    assert real.edge_index == 2
    aligned = _evaluate(ALIGNED_AT_SEGMENT_END)
    assert aligned.corner_xy == pytest.approx((-7.3306, -22.8635), abs=1e-3)
    assert aligned.edge_index == 2


# 8. Missing boundary identity / inconsistent geometry fails closed.
def test_missing_or_inconsistent_boundary_evidence_fails_closed() -> None:
    cases = [
        (
            FAIL_TARGET_OUTSIDE,
            dict(
                bay_polygon=PERPENDICULAR_BAY,
                start_pose=PERPENDICULAR_START,
                target_xy=(20.0, 20.0),
                target_heading_rad=math.pi,
                footprint=PARKING_FOOTPRINT,
                route_points=PERPENDICULAR_ROUTE,
            ),
            (-9.0, -20.9, math.pi),
        ),
        (
            FAIL_ROUTE_ENDPOINTS,
            dict(
                bay_polygon=PERPENDICULAR_BAY,
                start_pose=PERPENDICULAR_START,
                target_xy=PERPENDICULAR_TARGET,
                target_heading_rad=math.pi,
                footprint=PARKING_FOOTPRINT,
                route_points=((-2.0, -19.75), (-1.0, -19.75)),
            ),
            (-9.0, -20.9, math.pi),
        ),
        (
            FAIL_POLYGON_NOT_CONVEX,
            dict(
                bay_polygon=(
                    (0.0, 0.0),
                    (4.0, 0.0),
                    (4.0, 2.0),
                    (2.0, 2.0),
                    (2.0, 4.0),
                    (0.0, 4.0),
                ),
                start_pose=(6.0, 3.0, math.radians(135.0)),
                target_xy=(3.0, 1.0),
                target_heading_rad=math.radians(135.0),
                footprint=PARKING_FOOTPRINT,
                route_points=((6.0, 3.0), (3.0, 3.0), (3.0, 1.0)),
            ),
            (3.0, 1.9, math.radians(135.0)),
        ),
    ]
    for reason, kwargs, pose in cases:
        model = build_entry_bay_boundary(**kwargs)
        assert model.fail_closed_reason == reason
        assert model.fail_closed is True
        assert model.opening_edge_indices == ()
        assert model.wall_edge_indices == tuple(range(len(model.edges)))
        # The strict fallback must reproduce the legacy metric exactly.
        result = _evaluate(pose, model)
        assert result.fail_closed_reason == reason
        assert result.depth_m == pytest.approx(
            _legacy(pose, model.polygon), abs=1e-9
        )
        assert result.depth_m > 0.0


# 9. A route that touches or leaves the bay boundary is conflicting evidence.
def test_route_touching_or_leaving_the_boundary_fails_closed() -> None:
    touching = build_entry_bay_boundary(
        bay_polygon=PERPENDICULAR_BAY,
        start_pose=PERPENDICULAR_START,
        target_xy=PERPENDICULAR_TARGET,
        target_heading_rad=math.pi,
        footprint=PARKING_FOOTPRINT,
        route_points=((-2.0, -19.75), (-6.0, -19.75), (-9.0, -19.75)),
    )
    assert touching.fail_closed_reason == FAIL_ROUTE_TOUCHES_BOUNDARY
    leaving = build_entry_bay_boundary(
        bay_polygon=PERPENDICULAR_BAY,
        start_pose=PERPENDICULAR_START,
        target_xy=PERPENDICULAR_TARGET,
        target_heading_rad=math.pi,
        footprint=PARKING_FOOTPRINT,
        route_points=(
            (-2.0, -19.75),
            (-8.0, -19.75),
            (-2.0, -19.75),
            (-9.0, -19.75),
        ),
    )
    assert leaving.fail_closed_reason == FAIL_ROUTE_LEAVES_BAY


# 10. Direction-ambiguous edges never receive the start-overhang exemption.
def test_ambiguous_edge_orientation_stays_a_wall() -> None:
    model = build_entry_bay_boundary(
        bay_polygon=((0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)),
        start_pose=(6.0, 3.0, math.radians(135.0)),
        target_xy=(2.0, 2.0),
        target_heading_rad=math.radians(135.0),
        footprint=PARKING_FOOTPRINT,
        route_points=((6.0, 3.0), (3.0, 3.0), (2.0, 2.0)),
    )
    assert model.fail_closed_reason is None
    assert model.opening_edge_indices == (1,)  # only the route-crossed edge
    north = model.edges[2]
    assert north.kind == EDGE_WALL
    assert north.reason == REASON_WALL_AMBIGUOUS_ORIENTATION
    assert north.faces_entry_start is True
    assert north.start_footprint_beyond is True

    result = evaluate_footprint_wall_penetration(
        2.0, 3.9, math.radians(135.0), PARKING_FOOTPRINT, model
    )
    assert result.depth_m > 0.0
    assert result.edge_kind == EDGE_WALL


# 11. Predicted pose and current pose disagree: the worst one decides.
def test_predicted_pose_can_trigger_when_current_is_below_limit() -> None:
    model = _bay03_model()
    route = _bay03_route()
    predicted_only = evaluate_entry_boundary_guard(
        model,
        x=ALIGNED_AT_SEGMENT_END[0],
        y=ALIGNED_AT_SEGMENT_END[1],
        yaw_rad=ALIGNED_AT_SEGMENT_END[2],
        footprint=route.footprint,
        predicted_x=REAL_FINAL[0],
        predicted_y=REAL_FINAL[1],
        predicted_yaw_rad=REAL_FINAL[2],
        limit_m=LIMIT_M,
    )
    assert predicted_only.current.depth_m < LIMIT_M
    assert predicted_only.predicted.depth_m > LIMIT_M
    assert predicted_only.triggered is True
    assert predicted_only.depth_m == pytest.approx(0.9238, abs=1e-3)

    current_only = evaluate_entry_boundary_guard(
        model,
        x=REAL_FINAL[0],
        y=REAL_FINAL[1],
        yaw_rad=REAL_FINAL[2],
        footprint=route.footprint,
        predicted_x=ALIGNED_AT_SEGMENT_END[0],
        predicted_y=ALIGNED_AT_SEGMENT_END[1],
        predicted_yaw_rad=ALIGNED_AT_SEGMENT_END[2],
        limit_m=LIMIT_M,
    )
    assert current_only.predicted.depth_m < LIMIT_M
    assert current_only.triggered is True

    inside = evaluate_entry_boundary_guard(
        model,
        x=ALIGNED_AT_SEGMENT_END[0],
        y=ALIGNED_AT_SEGMENT_END[1],
        yaw_rad=ALIGNED_AT_SEGMENT_END[2],
        footprint=route.footprint,
        predicted_x=-9.5,
        predicted_y=-21.3,
        predicted_yaw_rad=math.pi,
        limit_m=LIMIT_M,
    )
    assert inside.current.depth_m < LIMIT_M
    assert inside.predicted.depth_m == 0.0
    assert inside.triggered is False


# 12. Prediction across the segment transition is stable and attributed.
def test_segment_transition_prediction_is_continuous_and_wall_attributed() -> None:
    route = _bay03_route()
    model = _bay03_model()
    values = []
    for s in (4.190, 4.199, 4.201, 4.210):
        route_x, route_y = route.point_at_s(s)
        look_s = min(route.length_m, s + 0.30)
        look_x, look_y = route.point_at_s(look_s)
        decision = evaluate_entry_boundary_guard(
            model,
            x=ALIGNED_AT_SEGMENT_END[0],
            y=ALIGNED_AT_SEGMENT_END[1],
            yaw_rad=ALIGNED_AT_SEGMENT_END[2],
            footprint=route.footprint,
            predicted_x=look_x + (ALIGNED_AT_SEGMENT_END[0] - route_x),
            predicted_y=look_y + (ALIGNED_AT_SEGMENT_END[1] - route_y),
            predicted_yaw_rad=route.tangent_at_s(look_s),
            limit_m=LIMIT_M,
        )
        assert decision.predicted.reference_inside is True
        assert decision.predicted.fail_closed_reason is None
        assert decision.predicted.edge_index == 2
        assert decision.predicted.edge_kind == EDGE_WALL
        assert decision.predicted.depth_m < LIMIT_M
        assert decision.triggered is False  # current aligned pose is legal too
        values.append(decision.predicted.depth_m)
    # No discontinuity at the 4.2 m segment boundary.
    assert max(values) - min(values) < 0.01
    assert all(
        values[index] >= values[index + 1] - 1e-9
        for index in range(len(values) - 1)
    )


# 13. bay11 regression: same semantics, previous sub-limit pose unchanged.
def test_bay11_regression_keeps_the_previous_sub_limit_pose() -> None:
    route = _bay11_route()
    model = entry_bay_boundary_for_route(route)
    assert model.fail_closed_reason is None
    assert model.opening_edge_indices == (0, 3)
    failed = (-8.788, -16.401, math.radians(-161.56))
    result = _evaluate(failed, model)
    assert result.edge_index == 2
    assert result.edge_kind == EDGE_WALL
    assert result.depth_m == pytest.approx(
        _legacy(failed, BAY11_POLYGON), abs=1e-9
    )
    assert result.depth_m < LIMIT_M
    terminal = _evaluate((*route.target_pose, route.target_heading_rad), model)
    assert terminal.depth_m == 0.0


# 14. The route polyline recorded in the run-05 evidence classifies the same.
def test_run05_recorded_route_polyline_derives_the_same_openings() -> None:
    route_points = (
        (-4.0633, -17.1743),
        (-4.0305, -18.2047),
        (-4.0541, -18.3582),
        (-4.0844, -18.5105),
        (-4.1213, -18.6614),
        (-4.1648, -18.8105),
        (-4.2147, -18.9576),
        (-4.2710, -19.1024),
        (-4.3335, -19.2445),
        (-4.4022, -19.3838),
        (-4.4769, -19.5200),
        (-4.5575, -19.6528),
        (-4.6438, -19.7819),
        (-4.7357, -19.9072),
        (-6.0555, -20.9665),
        (-7.5600, -21.3000),
        (-9.5000, -21.3000),
    )
    model = build_entry_bay_boundary(
        bay_polygon=BAY03_POLYGON,
        start_pose=ENTRY_START,
        target_xy=(-9.5, -21.3),
        target_heading_rad=math.pi,
        footprint=PARKING_FOOTPRINT,
        route_points=route_points,
    )
    assert model.fail_closed_reason is None
    assert model.route_crossing_edge_indices == (0,)
    assert model.opening_edge_indices == (0, 3)
    result = _evaluate(REAL_FINAL, model)
    assert result.edge_index == 2
    assert result.depth_m == pytest.approx(0.9238, abs=1e-3)


# 15. Existing production guard primitives are unchanged.
def test_legacy_penetration_and_floor_guard_regression() -> None:
    assert _legacy(REAL_FINAL) == pytest.approx(1.8074, abs=1e-3)
    assert _legacy((-9.5, -21.3, math.pi)) == 0.0
    corners = PARKING_FOOTPRINT.corners(*REAL_FINAL)
    assert not all(point_in_polygon(px, py, BAY03_POLYGON) for px, py in corners)

    outside = boundary_floor_guard(
        floor_m=0.05,
        x=REAL_FINAL[0],
        y=REAL_FINAL[1],
        yaw_rad=REAL_FINAL[2],
        frame=1,
        half_length=PARKING_FOOTPRINT.half_length,
        half_width=PARKING_FOOTPRINT.half_width,
        bay_polygon=BAY03_POLYGON,
    )
    assert outside.triggered is True
    assert outside.reason == "boundary_footprint_outside_bay"

    inside = boundary_floor_guard(
        floor_m=0.0,
        x=-9.5,
        y=-21.3,
        yaw_rad=math.pi,
        frame=1,
        half_length=PARKING_FOOTPRINT.half_length,
        half_width=PARKING_FOOTPRINT.half_width,
        bay_polygon=BAY03_POLYGON,
    )
    assert inside.triggered is False