"""CAP-REAL-PARKING-EXPERIMENT-04-WP3-B path-family expansion tests.

WP3-B expands the production connector search family space: radii at and
above the corrected steering bound (r >= 3.8385 m for the Charger's d=1.548
origin offset), the left-left S family (LALAL_LL splits), wider left-right
splits and non-zero leading straights. NO clearance, boundary, wheel-stop,
UNKNOWN or dynamics threshold is relaxed - the expansion only ADDS
candidates, and every added candidate passes the SAME full evaluation
chain (footprint-at-pose audit, UNKNOWN, wheel-stop, boundary, corrected
steering gate, dynamics evaluator).

The reachable-spawn fixture (0.9 m north of the EXP-02 spawn) exists
because the EXP-02 spawn geometry is PROVEN closure-impossible for
bound-radius two-arc paths (depth 3.1 m < r_min 3.8385 m); the family
mechanics are observable only at a spawn whose south-depth to the staging
line is at least the bound. The EXP-02 evidence itself is asserted
separately: the expanded production search still yields NO candidate there.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.dynamics_feasibility import (
    DYNAMICS_FEASIBLE,
    evaluate_dynamics_feasibility,
    resolve_vehicle_dynamics_model,
)
from vln.carla.dynamic_connector_planning import (
    DYNAMIC_JOINT_SEARCH_CONFIG,
    OUT_OF_DOMAIN,
    plan_dynamic_joint_connector,
    write_dynamic_joint_plan,
)
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    Obstacle,
    W6Inputs,
    footprint_obstacle_clearance,
)
from vln.carla.north_w6_connector_search import (
    CellGrid,
    PathCandidate,
    Pose2D,
    SearchConfig,
    SearchInputs,
    arc_primitive,
    evaluate_candidate,
    run_search,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentTolerances
from vln.carla.target_slot_geometry import ObservedEnvelope

REPO = Path(__file__).resolve().parents[2]
EXP02 = REPO / "artifacts/cap-real-parking-experiment-02"

D_CHARGER = 1.548
STAGING = (-3.282828, -21.6, 0.0)
#: EXP-02 real spawn: 3.1 m north of the staging line (closure-impossible
#: for r >= 3.8385 m - the recompute documents the proof).
EXP02_START = (-9.3, -18.5, math.radians(-90.0))
#: reachable spawn: 4.0 m north of the staging line (depth >= r_min).
REACHABLE_START = (-9.3, -17.6, math.radians(-90.0))

MODEL = resolve_vehicle_dynamics_model("vehicle.dodge.charger")


def _commandable_bound_radius() -> float:
    """Smallest radius whose origin-tracking steering demand is commandable."""

    assert MODEL is not None
    limit = MODEL.commandable_steer_rad

    def demand(r: float) -> float:
        return MODEL.steer_demand_rad(1.0 / r)

    lo, hi = 3.0, 10.0
    assert demand(lo) > limit and demand(hi) < limit
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if demand(mid) > limit:
            lo = mid
        else:
            hi = mid
    return hi


R_BOUND = _commandable_bound_radius()


def _clear_grid() -> CellGrid:
    """All-CLEAR grid covering the full reachable-spawn corridor sweep
    (footprint corners included, so no pose falls outside cell coverage)."""

    return CellGrid(
        origin_x=-13.0,
        origin_y=-25.8,
        step_m=0.4,
        nx=34,
        ny=29,
        statuses=tuple(
            "KNOWN_CLEAR_AT_TESTED_QUERY" for _ in range(34 * 29)
        ),
    )


def _unknown_grid(box) -> CellGrid:
    x0, x1, y0, y1 = box
    cells = _clear_grid()
    statuses = []
    for iy in range(cells.ny):
        for ix in range(cells.nx):
            cx, cy = cells.center(ix, iy)
            inside = x0 <= cx <= x1 and y0 <= cy <= y1
            statuses.append(
                "UNKNOWN" if inside else "KNOWN_CLEAR_AT_TESTED_QUERY"
            )
    return CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=tuple(statuses),
    )


def make_inputs(
    *,
    cells=None,
    known_obstacles=(),
    wheel_stop=((0.0, 15.0), (1.0, 15.0), (1.0, 16.0), (0.0, 16.0)),
    offset=D_CHARGER,
    search_start=REACHABLE_START,
    endpoint=STAGING,
):
    """Controlled SearchInputs mirroring the production builder's frame."""

    cells = cells or _clear_grid()
    x0, x1, y0, y1 = cells.coverage_bounds
    w6 = W6Inputs(
        evidence_dir=None,
        start=ApproachStart(
            start_id="wp3b", x=search_start[0], y=search_start[1],
            yaw_rad=search_start[2], source="wp3b test",
        ),
        endpoints=(
            ApproachEndpoint(
                endpoint_id="wp3b",
                x=endpoint[0], y=endpoint[1], yaw_rad=endpoint[2],
                standoff_m=0.6, lateral_m=0.0, source="wp3b test",
            ),
        ),
        known_obstacles=tuple(known_obstacles),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(endpoint[0], endpoint[1]),
        target_heading_rad=endpoint[2],
        edge_y_m=endpoint[1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            boundary_id="wp3b_west", source="test",
            start=(-20.0, y0), end=(-20.0, y1),
            required_clearance_m=0.2, is_collision_boundary=True,
        ),
        south_line=Boundary(
            boundary_id="wp3b_south", source="test",
            start=(x0, y0), end=(x1, y0),
            required_clearance_m=0.0, is_collision_boundary=False,
        ),
        east_visual_boundary=Boundary(
            boundary_id="wp3b_east", source="test",
            start=(x1, y0), end=(x1, y1),
            required_clearance_m=0.0, is_collision_boundary=False,
        ),
        wheel_stop_polygon=tuple(wheel_stop),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=3.0,
        max_steer_rad=math.radians(45.0),
        stripped_north_segment_note="wp3b",
        vehicle_origin_offset_m=offset,
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _mechanics_config() -> SearchConfig:
    """Trimmed grid over the SAME families/gates (mechanics tests only)."""

    return SearchConfig(
        lal_radii_m=(3.10, 3.85, 4.00),
        lal_turn_modes=("short",),
        lal_lal_radii_m=(3.52, 3.85, 4.00),
        lal_lal_leading_straight_m=(0.0, 0.25),
        lal_lal_angle_sets_deg=(
            ("LALAL_LR", 105.0, -15.0),
            ("LALAL_LR", 95.0, -5.0),
            ("LALAL_LL", 60.0, 30.0),
            ("LALAL_LL", 45.0, 45.0),
            ("LALAL_RR", -135.0, -135.0),
        ),
    )


def _feasible(inputs, config=None):
    result = run_search(inputs, config or _mechanics_config())
    return [
        e for e in result.candidates
        if e.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
    ], result


def _box_obstacle(object_id, x0, x1, y0, y1):
    return Obstacle(
        object_id=object_id,
        name=object_id,
        x_span_m=(x0, x1),
        y_span_m=(y0, y1),
        z_span_m=(0.0, 4.0),
        status="KNOWN_OBSTACLE",
        source_path="wp3b test",
        source_pointer=object_id,
        ray_confirmed=True,
    )


def _exp02_evidence():
    record_path = EXP02 / "bridge_record.json"
    occ_path = EXP02 / "discovery/clusters/cluster-01/occupancy_capture.json"
    snap_path = EXP02 / "discovery/scene_snapshot.json"
    for path in (record_path, occ_path, snap_path):
        if not path.exists():
            pytest.skip("EXP-02 artifacts not present")
    from datetime import datetime

    record = json.loads(record_path.read_text(encoding="utf-8"))
    occ = json.loads(occ_path.read_text(encoding="utf-8"))
    snap = json.loads(snap_path.read_text(encoding="utf-8"))
    statics = {str(o["object_id"]): o for o in snap["static_obstacles"]}
    capture = datetime.fromisoformat(
        record["evidence"]["occupancy_captured_at_utc"]
    )
    return record, occ, statics, capture


# ---------------------------------------------------------------------------
# 1. the corrected steering bound and the radius expansion
# ---------------------------------------------------------------------------

class TestSteeringBound:
    def test_the_commandable_bound_radius_matches_the_wp3a_figure(self):
        # the WP3-A derivation: r >= atan-solve of the origin-tracking
        # demand at 40.5 deg commandable for L=3.0, d=1.548
        assert R_BOUND == pytest.approx(3.8385, abs=0.002)

    def test_radius_below_the_bound_is_rejected_by_the_search_gate(self):
        feasible, result = _feasible(make_inputs())
        assert feasible, "the bound-radius family must be feasible here"
        rejected = [
            e for e in result.candidates
            if any(f.startswith("steering_limit_exceeded") for f in e.hard_failures)
        ]
        assert rejected, "sub-bound constructions (3.52 family) close here"
        for evaluation in rejected:
            assert evaluation.max_required_steer_deg > 40.5
            assert evaluation.min_arc_radius_m < R_BOUND

    def test_every_feasible_candidate_is_at_or_above_the_bound(self):
        feasible, _result = _feasible(make_inputs())
        assert feasible
        for evaluation in feasible:
            assert evaluation.min_arc_radius_m >= R_BOUND - 1e-9
            assert evaluation.max_required_steer_deg <= 40.5
            assert not any(
                f.startswith("steering_limit_exceeded")
                for f in evaluation.hard_failures
            )


# ---------------------------------------------------------------------------
# 2. passing the steering bound does not imply geometric feasibility
# ---------------------------------------------------------------------------

class TestSteeringIsNotFeasibility:
    def test_bound_radius_candidate_with_an_obstacle_on_the_path(self):
        # a 0.4 m obstacle box centred ON the swept L-arc: the steering gate
        # passes at r=3.85 but the footprint-at-pose clearance audit must
        # reject the candidate for clearance, not for steering
        arc_point_x = -9.3 + 3.85 * (1.0 - math.cos(math.radians(45.0)))
        arc_point_y = -17.6 - 3.85 * math.sin(math.radians(45.0))
        obstacle = _box_obstacle(
            "on_path",
            arc_point_x - 0.2, arc_point_x + 0.2,
            arc_point_y - 0.2, arc_point_y + 0.2,
        )
        feasible, result = _feasible(
            make_inputs(known_obstacles=(obstacle,))
        )
        assert not feasible, "an obstacle on the swept path blocks all"
        # bound-radius candidates pass the steering gate, so their
        # rejection must be purely geometric (a sub-bound candidate may
        # legitimately carry BOTH failures - the list is cumulative)
        bound_clearance_rejected = [
            e for e in result.candidates
            if e.min_arc_radius_m >= R_BOUND - 1e-9
            and any("clearance" in f or "obstacle" in f for f in e.hard_failures)
        ]
        assert bound_clearance_rejected
        for evaluation in bound_clearance_rejected:
            assert not any(
                f.startswith("steering_limit_exceeded")
                for f in evaluation.hard_failures
            )


# ---------------------------------------------------------------------------
# 3. multi-segment continuity and curvature correctness
# ---------------------------------------------------------------------------

class TestMultisegmentGeometry:
    def _ll_evaluation(self):
        feasible, _result = _feasible(make_inputs())
        for evaluation in feasible:
            if (
                evaluation.candidate.family == "LALAL_LL"
                and "+60.0" in evaluation.candidate.candidate_id
                and "R3.85" in evaluation.candidate.candidate_id
            ):
                return evaluation
        pytest.fail("LALAL_LL 60/30 r=3.85 candidate not generated")

    def test_ll_candidate_is_continuous_with_exact_per_arc_curvature(self):
        evaluation = self._ll_evaluation()
        # analytic family: joints are exact
        assert evaluation.max_primitive_position_gap_m <= 1e-6
        assert evaluation.max_primitive_heading_gap_deg <= 1e-4
        arcs = [
            p for p in evaluation.candidate.primitives if p.kind == "ARC"
        ]
        assert len(arcs) == 2
        for primitive in evaluation.candidate.primitives:
            if primitive.kind == "ARC":
                assert primitive.signed_curvature_1pm == pytest.approx(
                    1.0 / 3.85, abs=1e-9
                )
                # heading change integral equals curvature * arc length
                assert primitive.signed_curvature_1pm * primitive.length_m == (
                    pytest.approx(primitive.delta_psi_rad, abs=1e-9)
                )
            else:
                assert primitive.signed_curvature_1pm == 0.0
                assert primitive.delta_psi_rad == 0.0
        # both arcs turn left and the net heading change is exactly +90 deg
        total = sum(
            p.delta_psi_rad for p in evaluation.candidate.primitives
        )
        assert math.degrees(total) == pytest.approx(90.0, abs=1e-6)

    def test_nonzero_leading_advances_along_the_spawn_heading(self):
        feasible, _result = _feasible(make_inputs())
        with_leading = [
            e for e in feasible
            if e.candidate.primitives[0].kind == "LINE"
            and e.candidate.primitives[0].length_m == pytest.approx(0.25)
        ]
        assert with_leading, "the lead-0.25 LR(95,-5) closure must exist"
        evaluation = with_leading[0]
        inputs = make_inputs()
        stored = evaluate_candidate(
            inputs, evaluation.candidate, _mechanics_config(), store_poses=True
        )
        poses = list(stored.poses)
        assert poses
        leading_end_station = 0.25
        on_leading = [
            p for p in poses if p["station_m"] <= leading_end_station + 1e-9
        ]
        assert len(on_leading) >= 2
        for pose in on_leading:
            # the leading straight advances due south along the spawn
            # heading before any curvature appears
            assert pose["x_m"] == pytest.approx(-9.3, abs=1e-6)
            assert pose["yaw_deg"] == pytest.approx(-90.0, abs=1e-6)
        after = [p for p in poses if p["station_m"] > leading_end_station + 1e-9]
        assert after
        assert any(
            abs(p["yaw_deg"] + 90.0) > 1e-6 for p in after
        ), "curvature must appear after the leading straight"
        assert poses[-1]["yaw_deg"] == pytest.approx(0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# 4. different staging positions each get candidates ending at themselves
# ---------------------------------------------------------------------------

class TestStagingEndpoints:
    @pytest.mark.parametrize(
        "endpoint",
        [
            (-3.183, -21.7, 0.0),
            (-3.282828, -21.6, 0.0),
            (-3.383, -21.5, 0.0),
        ],
    )
    def test_candidates_end_exactly_at_their_own_staging(self, endpoint):
        feasible, _result = _feasible(make_inputs(endpoint=endpoint))
        assert feasible, f"no feasible candidate for endpoint {endpoint}"
        for evaluation in feasible:
            assert evaluation.target_position_error_m <= 1e-6
            assert evaluation.target_heading_error_deg <= 1e-4
            last = evaluation.candidate.primitives[-1].end
            assert last.x == pytest.approx(endpoint[0], abs=1e-6)
            assert last.y == pytest.approx(endpoint[1], abs=1e-6)
            assert last.yaw_rad == pytest.approx(endpoint[2], abs=1e-9)


# ---------------------------------------------------------------------------
# 5. the expansion cannot bypass UNKNOWN or wheel-stop gates
# ---------------------------------------------------------------------------

class TestGatesNotBypassed:
    def test_unknown_across_the_shared_approach_line_blocks_everything(self):
        # every family's final straight reaches the staging along
        # y = -21.6; UNKNOWN cells across that corridor must leave NO
        # feasible candidate even though the expanded family provides many
        inputs = make_inputs(
            cells=_unknown_grid((-4.9, -4.1, -22.0, -21.2))
        )
        feasible, result = _feasible(inputs)
        assert not feasible
        assert result.classification == "UNKNOWN"
        assert any(
            e.unknown_pose_count > 0 for e in result.candidates
        )

    def test_unknown_far_from_the_corridor_does_not_block(self):
        inputs = make_inputs(
            cells=_unknown_grid((-11.9, -11.1, -16.9, -16.1))
        )
        feasible, _result = _feasible(inputs)
        assert feasible, "the corridor itself is clear - feasible must exist"
        for evaluation in feasible:
            assert evaluation.unknown_pose_count == 0

    def test_wheel_stop_across_the_approach_line_rejects(self):
        inputs = make_inputs(
            wheel_stop=(
                (-4.9, -23.0), (-4.1, -23.0), (-4.1, -20.0), (-4.9, -20.0),
            )
        )
        feasible, result = _feasible(inputs)
        assert not feasible
        assert any(
            "wheel_stop_clearance_below_required" in e.hard_failures
            for e in result.candidates
        )

    def test_wheel_stop_far_away_keeps_the_family_feasible(self):
        feasible, _result = _feasible(make_inputs())
        assert feasible


# ---------------------------------------------------------------------------
# 6. search and dynamics-evaluator steering demands stay identical
# ---------------------------------------------------------------------------

class TestLayerConsistency:
    @pytest.mark.parametrize("radius", [3.85, 4.00, 4.25])
    def test_search_demand_equals_the_evaluator_demand(self, radius):
        # a pure L-arc candidate at each expanded radius: the search's
        # recorded demand must equal the evaluator's steer_demand_rad
        arc = arc_primitive(_start_pose(radius), radius, math.radians(90.0))
        target = Pose2D(arc.end.x, arc.end.y, arc.end.yaw_rad)
        candidate = PathCandidate(
            candidate_id=f"wp3b_arc_r{radius}",
            family="LAL",  # label only; the evaluator audits primitives
            endpoint_id="wp3b",
            target=target,
            primitives=(arc,),
        )
        endpoint = (arc.end.x, arc.end.y, arc.end.yaw_rad)
        inputs = make_inputs(endpoint=endpoint)
        evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
        expected = math.degrees(MODEL.steer_demand_rad(1.0 / radius))
        assert evaluation.max_required_steer_deg == pytest.approx(
            expected, abs=1e-6
        )


def _start_pose(radius):
    from vln.carla.north_w6_connector_search import Pose2D

    return Pose2D(
        REACHABLE_START[0], REACHABLE_START[1], REACHABLE_START[2]
    )


# ---------------------------------------------------------------------------
# 7. vehicle model isolation under the expanded config
# ---------------------------------------------------------------------------

class TestVehicleIsolation:
    def test_unknown_blueprint_stays_out_of_domain(self):
        record, occ, statics, capture = _exp02_evidence()
        result = plan_dynamic_joint_connector(
            discovery_record=record,
            origin_start_pose=EXP02_START,
            side_constraint="RIGHT",
            occupancy_payload=occ,
            static_obstacles=statics,
            vehicle_blueprint_id="vehicle.tesla.model3",
            now_utc=capture,
        )
        # the expansion only widens the SEARCH grid: the model registry is
        # consulted first and an uncalibrated vehicle never reaches it
        assert result.status == OUT_OF_DOMAIN
        assert result.model is None
        assert result.candidates == ()


# ---------------------------------------------------------------------------
# 8. no feasible candidate -> no executable plan (the EXP-02 outcome)
# ---------------------------------------------------------------------------

class TestNoCandidateNoPlan:
    def test_exp02_evidence_yields_no_executable_plan_under_the_expansion(
        self,
    ):
        record, occ, statics, capture = _exp02_evidence()
        result = plan_dynamic_joint_connector(
            discovery_record=record,
            origin_start_pose=EXP02_START,
            side_constraint="RIGHT",
            occupancy_payload=occ,
            static_obstacles=statics,
            vehicle_blueprint_id="vehicle.dodge.charger",
            now_utc=capture,
        )
        # the honest EXP-02 outcome: the spawn-to-staging pair is
        # closure-impossible at bound radii; the expansion does NOT
        # manufacture a plan
        assert result.status == "NO_GEOMETRIC_CANDIDATE"
        assert result.selected is None
        assert result.plan_payload is None
        assert tuple(result.candidates or ()) == ()
        # the sub-bound legacy closures still generate and are rejected by
        # the corrected steering gate - reviewable evidence, not silence
        assert any(
            key.startswith("steering_limit_exceeded")
            for key in result.evaluation_rejections
        )
        # the NEW families ran and were rejected at closure (generation),
        # not silently skipped
        assert any(
            key.startswith("lalal_ll:") for key in result.search_rejections
        )
        assert any(
            key.startswith("lalal_lr:") for key in result.search_rejections
        )
        with pytest.raises(ValueError, match="no plan payload"):
            write_dynamic_joint_plan(result, "/tmp/wp3b_should_not_exist.json")


# ---------------------------------------------------------------------------
# 9. the expanded family is functional end to end on a reachable pair
# ---------------------------------------------------------------------------

class TestExpandedFamilyEndToEnd:
    def test_expanded_family_produces_a_dynamics_feasible_candidate(self):
        inputs = make_inputs()
        result = run_search(inputs, DYNAMIC_JOINT_SEARCH_CONFIG)
        feasible = [
            e for e in result.candidates
            if e.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        ]
        assert len(feasible) >= 20, (
            "the full production config must provide many bound-radius "
            f"candidates at a reachable pair (got {len(feasible)})"
        )
        bound_feasible = [
            e for e in feasible if e.min_arc_radius_m >= R_BOUND - 1e-9
        ]
        assert bound_feasible
        evaluation = bound_feasible[0]
        stored = evaluate_candidate(
            inputs, evaluation.candidate, DYNAMIC_JOINT_SEARCH_CONFIG,
            store_poses=True,
        )
        poses = [
            (p["x_m"], p["y_m"], math.radians(p["yaw_deg"]))
            for p in stored.poses
        ]
        verdict = evaluate_dynamics_feasibility(
            path_poses=poses,
            model=MODEL,
            # an empty obstacle table fails closed by design; a far
            # reference obstacle yields real clearance samples without
            # constraining anything
            obstacle_polygons={
                "far": ((500.0, 500.0), (501.0, 500.0), (501.0, 501.0), (500.0, 501.0)),
            },
            footprint=PARKING_FOOTPRINT,
            clearance_fn=footprint_obstacle_clearance,
            speed_mps=0.45,
        )
        # the full chain: footprint-at-pose audit + corrected steering gate
        # (search) + dynamics evaluator all pass on a new-family candidate
        assert verdict.classification == DYNAMICS_FEASIBLE, verdict.to_metadata().get("notes")

# ---------------------------------------------------------------------------
# 10. the straight family (already-aligned targets)
# ---------------------------------------------------------------------------

class TestStraightFamily:
    def _aligned_inputs(self, **overrides):
        overrides.setdefault("search_start", (-9.0, -21.6, 0.0))
        overrides.setdefault("endpoint", STAGING)
        return make_inputs(**overrides)

    def _search(self, inputs):
        from vln.carla.north_w6_connector_search import SearchConfig
        cfg = SearchConfig(
            straight_family=True,
            lal_radii_m=(3.85,),
            lal_turn_modes=("short", "long"),
            lal_lal_radii_m=(3.85,),
            lal_lal_leading_straight_m=(0.0,),
            lal_lal_angle_sets_deg=(("LALAL_LR", 105.0, -15.0),),
        )
        return run_search(inputs, cfg)

    def test_aligned_target_gets_a_feasible_straight_candidate(self):
        result = self._search(self._aligned_inputs())
        straights = [
            e for e in result.candidates
            if e.candidate.family == "STRAIGHT"
        ]
        assert len(straights) == 1
        evaluation = straights[0]
        assert evaluation.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        # zero curvature: the steering gate is trivially satisfied
        assert evaluation.max_required_steer_deg == pytest.approx(0.0)
        assert evaluation.min_arc_radius_m is None
        assert evaluation.target_position_error_m <= 1e-6
        assert evaluation.target_heading_error_deg <= 1e-4
        assert evaluation.path_length_m == pytest.approx(
            -3.282828 - (-9.0), abs=1e-6
        )

    def test_lateral_offset_beyond_tolerance_gets_no_straight(self):
        # the endpoint is NOT on the start ray: no straight may be
        # generated (the arc families are evaluated instead)
        result = self._search(
            self._aligned_inputs(endpoint=(-3.282828, -22.1, 0.0))
        )
        assert not [
            e for e in result.candidates if e.candidate.family == "STRAIGHT"
        ]

    def test_heading_mismatch_gets_no_straight(self):
        result = self._search(
            self._aligned_inputs(endpoint=(-3.282828, -21.6, math.radians(20.0)))
        )
        assert not [
            e for e in result.candidates if e.candidate.family == "STRAIGHT"
        ]

    def test_straight_is_audited_like_any_family(self):
        # an obstacle ON the straight corridor must reject the straight
        # candidate for clearance - the family must not bypass any gate
        obstacle = _box_obstacle(
            "on_line", -6.2, -5.8, -21.8, -21.4,
        )
        result = self._search(
            self._aligned_inputs(known_obstacles=(obstacle,))
        )
        straights = [
            e for e in result.candidates if e.candidate.family == "STRAIGHT"
        ]
        assert straights
        assert straights[0].classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY"
        assert any(
            f.startswith("obstacle_clearance_below_required")
            for f in straights[0].hard_failures
        )

    def test_unknown_across_the_line_blocks_the_straight(self):
        result = self._search(self._aligned_inputs(
            cells=_unknown_grid((-6.2, -5.8, -22.0, -21.2)),
        ))
        straights = [
            e for e in result.candidates if e.candidate.family == "STRAIGHT"
        ]
        assert straights
        assert straights[0].unknown_pose_count > 0
        assert straights[0].classification != "FEASIBLE_UNDER_KNOWN_GEOMETRY"

    def test_legacy_default_keeps_the_family_off(self):
        from vln.carla.north_w6_connector_search import SearchConfig
        result = run_search(self._aligned_inputs(), SearchConfig(
            lal_radii_m=(3.85,),
            lal_turn_modes=("short",),
            lal_lal_radii_m=(3.85,),
            lal_lal_leading_straight_m=(0.0,),
            lal_lal_angle_sets_deg=(("LALAL_LR", 105.0, -15.0),),
        ))
        assert not [
            e for e in result.candidates if e.candidate.family == "STRAIGHT"
        ]
