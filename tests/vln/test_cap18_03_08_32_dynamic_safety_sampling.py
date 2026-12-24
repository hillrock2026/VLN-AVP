"""CAP-18.03-08-32: corridor sampling closure and RPC budget regression tests.

Offline only: production probe geometry/evaluator plus fake CARLA ray/floor
observation sessions. No CARLA server, Kernel Session, Permit or motion.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_GROUND_Z

REPO_ROOT = Path(__file__).resolve().parents[2]
CAP31_PATH = (
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap18_03_08_31_restaging_dynamic_safety.py"
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP31 = _load_module("cap18_03_08_32_cap31_fixtures", CAP31_PATH)


def _plan(
    *,
    yaw_deg=0.0,
    steer=0.0,
    reverse=False,
    corridor_lateral_fractions=None,
    stop_distance_m=1.0,
):
    kwargs = {}
    if corridor_lateral_fractions is not None:
        kwargs["corridor_lateral_fractions"] = corridor_lateral_fractions
    return rs.build_safety_probe_plan(
        pose=CAP31._pose(yaw_deg=yaw_deg),
        footprint=PARKING_FOOTPRINT,
        command_steer=steer,
        command_reverse=reverse,
        stop_distance_m=stop_distance_m,
        **kwargs,
    )


def _check(
    session,
    *,
    yaw_deg=0.0,
    steer=0.0,
    reverse=False,
    corridor_lateral_fractions=None,
    probe_timeout_s=1.0,
    max_observation_age_s=1.5,
    monotonic_clock=rs.time.monotonic,
):
    kwargs = {}
    if corridor_lateral_fractions is not None:
        kwargs["corridor_lateral_fractions"] = corridor_lateral_fractions
    return rs.check_reposition_dynamic_safety(
        session=session,
        target=CAP31._target(),
        phase=SimpleNamespace(
            phase_index=0,
            direction="REVERSE" if reverse else "FORWARD",
        ),
        current_state=CAP31._state(z=5.8, yaw_deg=yaw_deg),
        command=CAP31._command(steer=steer, reverse=reverse),
        carla_module=CAP31._FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        max_observation_age_s=max_observation_age_s,
        probe_timeout_s=probe_timeout_s,
        monotonic_clock=monotonic_clock,
        ego_geometry=CAP31._default_ego_geometry(),
        ego_hull_margin_m=0.0,
        **kwargs,
    )


def _corridor_origin_for_lateral_offset(
    *,
    pose_x=0.0,
    pose_y=0.0,
    z=5.8,
    yaw_deg=0.0,
    reverse=False,
    lateral_offset_m=0.0,
):
    yaw = math.radians(yaw_deg)
    sign = -1.0 if reverse else 1.0
    forward = (math.cos(yaw), math.sin(yaw))
    travel = (sign * forward[0], sign * forward[1])
    left = (-forward[1], forward[0])
    half_length = PARKING_FOOTPRINT.half_length
    edge_x = pose_x + travel[0] * half_length
    edge_y = pose_y + travel[1] * half_length
    ox = (
        edge_x
        + left[0] * lateral_offset_m
        + travel[0] * rs.DEFAULT_ORIGIN_OFFSET_M
    )
    oy = (
        edge_y
        + left[1] * lateral_offset_m
        + travel[1] * rs.DEFAULT_ORIGIN_OFFSET_M
    )
    return ox, oy, z + rs.DEFAULT_RAY_HEIGHTS_M[0], travel, left


def _point_ahead_of_corridor_origin(
    *,
    yaw_deg=0.0,
    reverse=False,
    lateral_offset_m=0.0,
    longitudinal_from_origin_m=0.5,
):
    ox, oy, oz, travel, _left = _corridor_origin_for_lateral_offset(
        yaw_deg=yaw_deg,
        reverse=reverse,
        lateral_offset_m=lateral_offset_m,
    )
    return (
        ox + travel[0] * longitudinal_from_origin_m,
        oy + travel[1] * longitudinal_from_origin_m,
        oz,
    ), (ox, oy, oz)


def test_corridor_sampling_has_nine_offsets_and_78_observations():
    plan = _plan(yaw_deg=0.0, steer=0.0, reverse=False)
    half_width = plan.footprint_half_width_m
    expected_offsets = tuple(
        fraction * half_width
        for fraction in (-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0)
    )
    assert plan.corridor_lateral_offsets_m == pytest.approx(expected_offsets)
    assert expected_offsets == pytest.approx(
        (
            -0.94,
            -0.705,
            -0.47,
            -0.235,
            0.0,
            0.235,
            0.47,
            0.705,
            0.94,
        ),
        abs=1e-3,
    )

    radial = [b for b in plan.beams if b.kind == "radial"]
    corridor = [b for b in plan.beams if b.kind == "corridor"]
    assert len(radial) == 48  # 16 directions x 3 heights
    assert len(corridor) == 27  # 9 offsets x 3 heights
    assert len(plan.beams) == 75
    assert len(plan.grounds) == 3
    assert len(plan.expected_ray_ids) == 75
    assert len(set(plan.expected_ray_ids)) == 75
    assert len(set(b.ray_id for b in corridor)) == 27
    assert len(plan.beams) + len(plan.grounds) == 78

    # Every height has the same 9 distinct lateral offsets and stable IDs.
    for height_index in range(3):
        height_corridor = [
            b
            for b in corridor
            if b.ray_id.endswith(f"_h{height_index}")
        ]
        assert len(height_corridor) == 9
        assert len({b.ray_id for b in height_corridor}) == 9
        assert sorted(round(b.origin[1], 6) for b in height_corridor) == (
            pytest.approx(
                sorted(round(v, 6) for v in expected_offsets), abs=1e-6
            )
        )
        assert all(b.origin[0] > 0.0 for b in height_corridor)

    old_plan = _plan(
        yaw_deg=0.0,
        steer=0.0,
        reverse=False,
        corridor_lateral_fractions=(-1.0, -0.5, 0.0, 0.5, 1.0),
    )
    assert len([b for b in old_plan.beams if b.kind == "corridor"]) == 15
    assert len(old_plan.beams) == 63
    assert len(old_plan.beams) + len(old_plan.grounds) == 66
    assert len(plan.beams) - len(old_plan.beams) == 12


def test_reverse_corridor_offsets_follow_rear_leading_edge_and_footprint():
    plan = _plan(yaw_deg=0.0, steer=0.0, reverse=True)
    assert plan.travel_direction == pytest.approx((-1.0, 0.0))
    corridor = [b for b in plan.beams if b.kind == "corridor"]
    assert len(corridor) == 27
    assert all(b.origin[0] < 0.0 for b in corridor)
    assert all(b.end[0] < b.origin[0] < 0.0 for b in corridor)
    # The symmetric 9-lateral layout remains relative to the vehicle body.
    for height_index in range(3):
        offsets = sorted(
            abs(b.origin[1])
            for b in corridor
            if b.ray_id.endswith(f"_h{height_index}")
        )
        assert offsets == pytest.approx(
            sorted(abs(v) for v in plan.corridor_lateral_offsets_m),
            abs=1e-6,
        )
    assert all(g.x < 0.0 for g in plan.grounds)


@pytest.mark.parametrize("lateral_offset", [-0.235, 0.235, -0.705, 0.705])
@pytest.mark.parametrize("reverse", [False, True])
def test_old_blind_band_thin_obstacle_is_now_detected(
    lateral_offset, reverse
):
    # A 0.05 m radius obstacle exactly at an old 5-ray blind midpoint
    # (old rays were at 0, ±0.47, ±0.94): the old layout misses it, the new
    # 9-ray layout has a ray through this lateral position and detects it.
    point, _origin = _point_ahead_of_corridor_origin(
        reverse=reverse,
        lateral_offset_m=lateral_offset,
        longitudinal_from_origin_m=0.5,
    )
    obstacle = CAP31._CircleObstacle(
        point[0],
        point[1],
        radius=0.05,
        z_min=point[2] - 0.05,
        z_max=point[2] + 0.05,
    )
    session_new = CAP31._FakeSafetySession([obstacle])
    new_result = _check(session_new, reverse=reverse)
    assert new_result.status == rs.SAFETY_BLOCKED
    assert new_result.metadata["valid_hit_count"] >= 1
    assert any(
        hit["ray_id"].startswith("corridor_")
        for hit in new_result.metadata["hits"]
    )

    session_old = CAP31._FakeSafetySession([obstacle])
    old_result = _check(
        session_old,
        reverse=reverse,
        corridor_lateral_fractions=(-1.0, -0.5, 0.0, 0.5, 1.0),
    )
    assert old_result.metadata["valid_hit_count"] == 0
    assert old_result.status == rs.SAFETY_CLEAR


def _rays_hit_lateral_offsets(result):
    lateral_offsets = []
    for hit in result.metadata["hits"]:
        ray_id = hit["ray_id"]
        if not ray_id.startswith("corridor_"):
            continue
        # ray id corridor_XX_hY; lateral offset value is recoverable from
        # the recorded beam origin/pose in metadata through the plan layout.
        lateral_offsets.append(ray_id)
    return lateral_offsets


@pytest.mark.parametrize(
    "reverse,steer,yaw_deg",
    [
        (False, 0.0, 0.0),
        (True, 0.0, 0.0),
        (False, 0.5, 0.0),
        (True, -0.5, 0.0),
    ],
)
def test_lateral_offsets_cover_old_and_new_midpoints_forward_reverse_curve(
    reverse, steer, yaw_deg
):
    # Radius 0.13 m > half of the new 0.235 m spacing; every tested offset
    # must intersect at least one new corridor ray. Offsets include the
    # new-adjacent midpoints ±0.1175 / ±0.3525 / ±0.5875 / ±0.8225 and the
    # old blind centers ±0.235 / ±0.705.
    offsets = [
        0.1175,
        0.235,
        0.3525,
        0.5875,
        0.705,
        0.8225,
        0.94,
    ]
    for base_offset in offsets:
        for sign in (-1.0, 1.0):
            lateral_offset = sign * base_offset
            point, _origin = _point_ahead_of_corridor_origin(
                yaw_deg=yaw_deg,
                reverse=reverse,
                lateral_offset_m=lateral_offset,
                longitudinal_from_origin_m=0.5,
            )
            obstacle = CAP31._CircleObstacle(
                point[0],
                point[1],
                radius=0.13,
                z_min=point[2] - 0.05,
                z_max=point[2] + 0.05,
            )
            session = CAP31._FakeSafetySession([obstacle])
            result = _check(
                session,
                yaw_deg=yaw_deg,
                steer=steer,
                reverse=reverse,
            )
            corridor_hits = _rays_hit_lateral_offsets(result)
            assert result.metadata["valid_hit_count"] >= 1, (
                reverse,
                steer,
                lateral_offset,
            )
            assert corridor_hits, (reverse, steer, lateral_offset)
            assert result.status == rs.SAFETY_BLOCKED


def test_new_beam_missing_duplicate_error_stale_cannot_clear():
    plan = _plan(yaw_deg=0.0, reverse=False)
    new_beam = next(
        b
        for b in plan.beams
        if b.ray_id == "corridor_03_h0"  # -0.235 m offset in new layout
    )
    clearance = 0.20

    missing = CAP31._evaluate(
        plan,
        missing_ray_ids={new_beam.ray_id},
        obstacle_clearance_m=clearance,
    )
    assert missing.status == rs.SAFETY_UNKNOWN
    assert missing.reason_code == "observation_missing"

    # Duplicate observation for the same new beam id.
    observations, grounds = CAP31._observations(plan)
    duplicate = list(observations)
    duplicate.append(
        rs.RayObservation(
            ray_id=new_beam.ray_id,
            status="OK",
            hit=None,
            captured_monotonic_s=100.0,
        )
    )
    duplicate_result = rs.evaluate_dynamic_safety(
        plan,
        ray_observations=duplicate,
        ground_observations=grounds,
        now_monotonic_s=100.2,
        max_observation_age_s=1.5,
        stop_distance_m=1.0,
        obstacle_clearance_m=clearance,
        max_ground_z=MAX_GROUND_Z,
        observation_started_monotonic_s=99.0,
    )
    assert duplicate_result.status == rs.SAFETY_ERROR
    assert duplicate_result.reason_code == "duplicate_ray_observation"

    error = CAP31._evaluate(
        plan,
        overrides={
            new_beam.ray_id: rs.RayObservation(
                ray_id=new_beam.ray_id,
                status="ERROR",
                captured_monotonic_s=100.0,
                error="raycast rpc failed",
            )
        },
        obstacle_clearance_m=clearance,
    )
    assert error.status == rs.SAFETY_ERROR
    assert error.reason_code == "raycast_error"

    stale = CAP31._evaluate(
        plan,
        timestamp_s=100.0,
        now_s=105.0,
        max_observation_age_s=1.5,
        obstacle_clearance_m=clearance,
    )
    assert stale.status == rs.SAFETY_UNKNOWN
    assert stale.reason_code == "observation_stale"


def test_new_beam_targeted_wrapper_error_is_error_not_clear():
    plan = _plan(yaw_deg=0.0, reverse=False)
    target_beam = next(
        b for b in plan.beams if b.ray_id == "corridor_03_h0"
    )

    class _TargetedErrorSession(CAP31._FakeSafetySession):
        def ray_hit(self, start, end):
            self.ray_calls += 1
            if (
                abs(float(start.y) - target_beam.origin[1]) < 1e-6
                and abs(float(start.x) - target_beam.origin[0]) < 1e-6
                and abs(float(start.z) - target_beam.origin[2]) < 1e-6
            ):
                raise RuntimeError("targeted new beam error")
            return None

    session = _TargetedErrorSession()
    result = _check(session)
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "raycast_error"


class _AdvancingClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def _budget_session(dt):
    clock = _AdvancingClock()

    def floor_fn(x, y, z):
        clock.t += dt
        return 5.8

    session = CAP31._FakeSafetySession(
        clock=clock,
        slow_ray_advance_s=dt,
        floor_z=floor_fn,
    )
    return session, clock


def test_rpc_budget_counts_and_strict_1s_deadline_enforcement():
    # Offline accounting: 78 observations = 75 rays + 3 ground probes. Each
    # production probe call issues one CARLA raycast RPC.
    clear_dt = 0.01  # 78 * 0.01 = 0.78 s < 1.0 s
    session, clock = _budget_session(clear_dt)
    result = _check(
        session,
        probe_timeout_s=1.0,
        monotonic_clock=clock,
    )
    assert result.status == rs.SAFETY_CLEAR
    assert session.ray_calls == 75
    assert session.floor_calls == 3
    assert result.metadata["probe_rpc_calls"] == 78
    assert result.metadata["expected_probe_rpc_calls"] == 78
    assert result.metadata["total_observation_count"] == 78
    assert result.metadata["completed_ray_count"] == 75
    assert result.metadata["completed_ground_count"] == 3
    assert result.metadata["timed_out"] is False

    # 78 * 0.013 = 1.014 s > 1.0 s: the deadline must produce ERROR, never
    # CLEAR, and must not execute the remaining RPCs after the deadline.
    timeout_dt = 0.013
    session_timeout, clock_timeout = _budget_session(timeout_dt)
    timeout_result = _check(
        session_timeout,
        probe_timeout_s=1.0,
        monotonic_clock=clock_timeout,
    )
    assert timeout_result.status == rs.SAFETY_ERROR
    assert timeout_result.status != rs.SAFETY_CLEAR
    assert timeout_result.metadata["timed_out"] is True
    assert timeout_result.metadata["probe_rpc_calls"] < 78
    assert session_timeout.ray_calls + session_timeout.floor_calls == (
        timeout_result.metadata["probe_rpc_calls"]
    )
    assert session_timeout.ray_calls + session_timeout.floor_calls < 78
    assert any(
        item.get("error") == "probe_timeout"
        for item in timeout_result.metadata["errors"]
    )


def test_new_layout_rpc_budget_66_vs_78_observations_and_no_duplicate_grounds():
    new_plan = _plan()
    old_plan = _plan(
        corridor_lateral_fractions=(-1.0, -0.5, 0.0, 0.5, 1.0)
    )
    assert (len(old_plan.beams), len(old_plan.grounds), 66) == (63, 3, 66)
    assert (len(new_plan.beams), len(new_plan.grounds), 78) == (75, 3, 78)

    # Ground points are distinct; no duplicate ground probe exists.
    ground_points = {(round(g.x, 6), round(g.y, 6)) for g in new_plan.grounds}
    assert len(ground_points) == len(new_plan.grounds) == 3

    # Beam ids and segments are deterministic and unique by id.
    assert len({b.ray_id for b in new_plan.beams}) == len(new_plan.beams)
    # One raycast per expected beam, no hidden repeat in the wrapper.
    session = CAP31._FakeSafetySession()
    result = _check(session)
    assert result.status == rs.SAFETY_CLEAR
    assert session.ray_calls == 75
    assert session.floor_calls == 3
    assert result.metadata["probe_rpc_calls"] == 78


def test_new_sampling_dynamic_obstacle_later_tick_stops_before_apply(monkeypatch):
    with CAP31._load_align("cap32_dynamic_later_tick") as align03:
        session, ego, events = CAP31._drive_harness(align03, dx=0.05)
        phase = CAP31._phase_from_maneuver(
            CAP31._straight_maneuver(0.4)
        )
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        real_check = align03.reposition_safety.check_reposition_dynamic_safety
        check_results = []

        def spy_check(**kwargs):
            result = real_check(**kwargs)
            check_results.append(result.status)
            events.append(("dynamic_check", result.status))
            return result

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        original_tick = session.tick

        def tick_with_obstacle(n=1):
            original_tick(n)
            session._cap31_obstacles.append(
                CAP31._CircleObstacle(
                    3.0,
                    0.0,
                    radius=0.03,
                    z_min=5.8 + 0.30,
                    z_max=5.8 + 0.40,
                )
            )

        session.tick = tick_with_obstacle
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=CAP31._target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert check_results == [rs.SAFETY_CLEAR, rs.SAFETY_BLOCKED]
    assert len(ego.controls) == 1
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_blocked:")
    assert result["records"][-1]["record_kind"] == "dynamic_safety_stop"
    assert result["records"][-1]["dynamic_safety"]["completed_ray_count"] == 75
    assert session._cap31_ray_calls == 75 * 2
    assert session._cap31_floor_calls == 3 * 2
    # No apply follows the second (blocked) dynamic check.
    check_indices = [
        i for i, item in enumerate(events) if item[0] == "dynamic_check"
    ]
    second_blocked = check_indices[1]
    second_apply = [
        i for i, item in enumerate(events) if item[0] == "apply"
    ]
    assert len(second_apply) == 1
    assert second_apply[0] < second_blocked


def test_new_sampling_all_valid_clear_continues_control_chain(monkeypatch):
    with CAP31._load_align("cap32_clear_chain") as align03:
        session, ego, _events = CAP31._drive_harness(align03, dx=0.05)
        phase = CAP31._phase_from_maneuver(
            CAP31._straight_maneuver(0.4)
        )
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=CAP31._target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert ego.controls
    assert result["safety_stop"] is False
    assert result["status"] == "completed"
    for record in result["records"]:
        assert record.get("record_kind") != "dynamic_safety_stop"
        assert record["dynamic_safety"]["status"] == rs.SAFETY_CLEAR
        assert record["dynamic_safety"]["completed_ray_count"] == 75
        assert record["dynamic_safety"]["completed_ground_count"] == 3
