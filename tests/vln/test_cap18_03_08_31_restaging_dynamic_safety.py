"""CAP-18.03-08-31: Restaging execution-time dynamic safety checks.

Pure offline tests with fake CARLA ray/floor observations and the shared fake
CARLA harness. No CARLA server, Agent-Kernel Session, Permit, HMAC or real
vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
)
from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    RepositionManeuver,
    build_reposition_phases,
)
from vln.carla.route_control import MAX_GROUND_Z, MAX_STEER_EFF
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_module(
    "cap18_03_08_31_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name, SCRIPTS / "carla_cap07b03_align.py", nav_constants=True
    )


def _target():
    return SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
        reference_heading_rad=0.0,
    )


def _pose(
    *,
    x=0.0,
    y=0.0,
    z=5.8,
    yaw_deg=0.0,
    speed=0.1,
) -> rs.SafetyPose:
    return rs.SafetyPose(
        x=float(x),
        y=float(y),
        z=float(z),
        yaw_rad=math.radians(float(yaw_deg)),
        speed_mps=float(speed),
    )


def _state(
    *,
    x=0.0,
    y=0.0,
    z=5.8,
    yaw_deg=0.0,
    speed=0.1,
    frame=1,
):
    return {
        "x": float(x),
        "y": float(y),
        "z": float(z),
        "yaw_deg": float(yaw_deg),
        "yaw_rad": math.radians(float(yaw_deg)),
        "speed": float(speed),
        "frame": frame,
        "sim_time": 1.0,
    }


def _command(*, steer=0.0, reverse=False):
    return SimpleNamespace(
        steer=float(steer),
        reverse=bool(reverse),
        throttle=0.4,
        brake=0.0,
        done=False,
        to_metadata=lambda: {
            "steer": round(float(steer), 4),
            "reverse": bool(reverse),
            "throttle": 0.4,
            "brake": 0.0,
            "done": False,
        },
    )


def _plan(
    *,
    x=0.0,
    y=0.0,
    z=5.8,
    yaw_deg=0.0,
    steer=0.0,
    reverse=False,
    stop_distance_m=1.0,
    obstacle_clearance_m=0.20,
    **kwargs,
):
    plan = rs.build_safety_probe_plan(
        pose=_pose(x=x, y=y, z=z, yaw_deg=yaw_deg),
        footprint=PARKING_FOOTPRINT,
        command_steer=steer,
        command_reverse=reverse,
        stop_distance_m=stop_distance_m,
        **kwargs,
    )
    return plan, obstacle_clearance_m


def _point_on_beam(beam: rs.BeamSpec, fraction: float):
    ox, oy, oz = beam.origin
    ex, ey, ez = beam.end
    return (
        ox + (ex - ox) * fraction,
        oy + (ey - oy) * fraction,
        oz + (ez - oz) * fraction,
    )


def _corridor_center_beam(plan: rs.SafetyProbePlan, height_index: int = 0):
    return next(
        beam
        for beam in plan.beams
        if beam.kind == "corridor"
        and beam.ray_id == f"corridor_04_h{height_index}"
    )


def _radial_beam(plan: rs.SafetyProbePlan, direction_deg: float, height_index=0):
    return next(
        beam
        for beam in plan.beams
        if beam.kind == "radial"
        and abs(beam.direction_deg - direction_deg) <= 1e-6
        and beam.ray_id.endswith(f"_h{height_index}")
    )


def _observations(
    plan: rs.SafetyProbePlan,
    *,
    hits=None,
    timestamp_s=100.0,
    overrides=None,
    ground_floor=5.8,
    missing_ray_ids=(),
    missing_ground_ids=(),
):
    hits = hits or {}
    overrides = overrides or {}
    missing_ray_ids = set(missing_ray_ids)
    missing_ground_ids = set(missing_ground_ids)
    observations = []
    for beam in plan.beams:
        if beam.ray_id in missing_ray_ids:
            continue
        if beam.ray_id in overrides:
            observations.append(overrides[beam.ray_id])
            continue
        observations.append(
            rs.RayObservation(
                ray_id=beam.ray_id,
                status="OK",
                hit=hits.get(beam.ray_id),
                captured_monotonic_s=timestamp_s,
            )
        )
    grounds = []
    for ground in plan.grounds:
        if ground.probe_id in missing_ground_ids:
            continue
        grounds.append(
            rs.GroundObservation(
                probe_id=ground.probe_id,
                status="OK",
                floor_z=ground_floor,
                captured_monotonic_s=timestamp_s,
            )
        )
    return observations, grounds


def _evaluate(
    plan: rs.SafetyProbePlan,
    *,
    hits=None,
    timestamp_s=100.0,
    now_s=100.2,
    max_observation_age_s=1.5,
    stop_distance_m=1.0,
    obstacle_clearance_m=0.20,
    overrides=None,
    ground_floor=5.8,
    missing_ray_ids=(),
    missing_ground_ids=(),
    observation_started_monotonic_s=99.0,
):
    observations, grounds = _observations(
        plan,
        hits=hits,
        timestamp_s=timestamp_s,
        overrides=overrides,
        ground_floor=ground_floor,
        missing_ray_ids=missing_ray_ids,
        missing_ground_ids=missing_ground_ids,
    )
    return rs.evaluate_dynamic_safety(
        plan,
        ray_observations=observations,
        ground_observations=grounds,
        now_monotonic_s=now_s,
        max_observation_age_s=max_observation_age_s,
        stop_distance_m=stop_distance_m,
        obstacle_clearance_m=obstacle_clearance_m,
        max_ground_z=MAX_GROUND_Z,
        observation_started_monotonic_s=observation_started_monotonic_s,
    )


# --------------------------------------------------------------------------- #
# Fake ray/floor session
# --------------------------------------------------------------------------- #
class _CircleObstacle:
    def __init__(
        self,
        x,
        y,
        *,
        radius=0.02,
        z_min=-1e9,
        z_max=1e9,
        active=True,
    ):
        self.x = float(x)
        self.y = float(y)
        self.radius = float(radius)
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.active = bool(active)


def _ray_circle_hit(start, end, obstacle: _CircleObstacle):
    if not obstacle.active:
        return None
    z = float(getattr(start, "z", 0.0))
    if z < obstacle.z_min or z > obstacle.z_max:
        return None
    sx = float(getattr(start, "x", 0.0))
    sy = float(getattr(start, "y", 0.0))
    dx = float(getattr(end, "x", 0.0)) - sx
    dy = float(getattr(end, "y", 0.0)) - sy
    fx = sx - obstacle.x
    fy = sy - obstacle.y
    a = dx * dx + dy * dy
    if a <= 1e-18:
        return None
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - obstacle.radius * obstacle.radius
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    root = math.sqrt(max(0.0, disc))
    for t in ((-b - root) / (2.0 * a), (-b + root) / (2.0 * a)):
        if 0.0 <= t <= 1.0:
            return (sx + dx * t, sy + dy * t, z)
    return None


class _FakeSafetySession:
    def __init__(
        self,
        obstacles=(),
        *,
        floor_z=5.8,
        ray_error=None,
        floor_error=None,
        invalid_ray=False,
        clock=None,
        slow_ray_advance_s=0.0,
    ):
        self.obstacles = list(obstacles)
        self.floor_z = floor_z
        self.ray_error = ray_error
        self.floor_error = floor_error
        self.invalid_ray = invalid_ray
        self.clock = clock
        self.slow_ray_advance_s = float(slow_ray_advance_s)
        self.ray_calls = 0
        self.floor_calls = 0
        self.events = []

    def ray_hit(self, start, end):
        self.ray_calls += 1
        self.events.append(("ray", self.ray_calls, getattr(start, "z", None)))
        if self.clock is not None and self.slow_ray_advance_s:
            self.clock.t += self.slow_ray_advance_s
        if self.ray_error == "exception":
            raise RuntimeError("raycast rpc failed")
        if self.ray_error == "timeout_error":
            raise TimeoutError("raycast timeout")
        if self.invalid_ray:
            return SimpleNamespace(location=None)
        hits = []
        for obstacle in self.obstacles:
            hit = _ray_circle_hit(start, end, obstacle)
            if hit is not None:
                length_sq = (
                    (float(end.x) - float(start.x)) ** 2
                    + (float(end.y) - float(start.y)) ** 2
                )
                hits.append((length_sq, hit))
        if not hits:
            return None
        _length, nearest = min(hits, key=lambda item: item[0])
        return SimpleNamespace(
            location=SimpleNamespace(x=nearest[0], y=nearest[1], z=nearest[2])
        )

    def floor_at(self, x, y, z=7.0):
        self.floor_calls += 1
        self.events.append(("floor", self.floor_calls, round(float(x), 4)))
        if self.floor_error == "exception":
            raise RuntimeError("floor rpc failed")
        if callable(self.floor_z):
            return self.floor_z(x, y, z)
        return self.floor_z


class _FakeCarlaLocation:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


_FAKE_CARLA = SimpleNamespace(Location=_FakeCarlaLocation)


def _default_ego_geometry():
    return {
        "location": {"x": 0.0, "y": 0.0, "z": 0.0},
        "rotation_deg": {"pitch": 0.0, "yaw": 0.0, "roll": 0.0},
        "extent": {
            "x": PARKING_FOOTPRINT.half_length,
            "y": PARKING_FOOTPRINT.half_width,
            "z": 0.7702,
        },
    }


def _check_wrapper(
    *,
    state,
    command,
    session,
    stop_distance_m=1.0,
    obstacle_clearance_m=0.20,
    max_observation_age_s=1.5,
    probe_timeout_s=1.0,
    monotonic_clock=rs.time.monotonic,
    phase=None,
    ego_geometry=None,
    ego_hull_margin_m=0.0,
):
    return rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=phase or SimpleNamespace(phase_index=0, direction="FORWARD" if not command.reverse else "REVERSE"),
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=stop_distance_m,
        obstacle_clearance_m=obstacle_clearance_m,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        max_observation_age_s=max_observation_age_s,
        probe_timeout_s=probe_timeout_s,
        monotonic_clock=monotonic_clock,
        ego_geometry=(
            _default_ego_geometry() if ego_geometry is None else ego_geometry
        ),
        ego_hull_margin_m=ego_hull_margin_m,
    )


# --------------------------------------------------------------------------- #
# Pure probe geometry tests
# --------------------------------------------------------------------------- #
def test_forward_clear_observations_are_clear_and_cover_full_probe_grid():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    assert len(plan.beams) == 75
    assert len(plan.grounds) == 3
    assert plan.heights_m == (0.35, 0.80, 1.25)
    assert len(plan.radial_directions_deg) == 16
    assert len(set(plan.expected_ray_ids)) == 75
    assert len(plan.sweep_poses) == 5
    assert plan.travel_direction == pytest.approx((1.0, 0.0))

    result = _evaluate(plan, obstacle_clearance_m=clearance)
    assert result.status == rs.SAFETY_CLEAR
    assert result.reason_code == "clear"
    assert result.metadata["completed_ray_count"] == 75
    assert result.metadata["completed_ground_count"] == 3
    assert result.metadata["valid_hit_count"] == 0
    assert result.metadata["min_hit_m"] is None
    assert result.metadata["min_footprint_clearance_m"] is None


def test_reverse_clear_observations_use_rear_leading_origin_and_clear():
    plan, clearance = _plan(
        yaw_deg=0, steer=0.0, reverse=True
    )
    assert plan.travel_direction == pytest.approx((-1.0, 0.0))
    corridor = [b for b in plan.beams if b.kind == "corridor"]
    assert corridor
    assert all(beam.origin[0] < 0.0 for beam in corridor)
    # Ground probes are behind the vehicle for reverse travel.
    assert all(ground.x < 0.0 for ground in plan.grounds)

    result = _evaluate(plan, obstacle_clearance_m=clearance)
    assert result.status == rs.SAFETY_CLEAR


def test_forward_and_reverse_near_obstacles_are_blocked():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    beam = _corridor_center_beam(plan)
    lead_x = (
        plan.pose.x
        + plan.travel_direction[0]
        * (plan.footprint_half_length_m + plan.front_margin_m)
    )
    point = (lead_x + 0.20, 0.0, beam.origin[2])
    result = _evaluate(
        plan,
        hits={beam.ray_id: point},
        obstacle_clearance_m=clearance,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert result.reason_code == "stop_distance_violation"
    assert any(
        item["code"] == "stop_distance_violation"
        for item in result.metadata["violations"]
    )

    reverse_plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=True)
    reverse_beam = _corridor_center_beam(reverse_plan)
    reverse_lead_x = -(
        reverse_plan.footprint_half_length_m + reverse_plan.front_margin_m
    )
    reverse_point = (reverse_lead_x - 0.20, 0.0, reverse_beam.origin[2])
    reverse_result = _evaluate(
        reverse_plan,
        hits={reverse_beam.ray_id: reverse_point},
        obstacle_clearance_m=clearance,
    )
    assert reverse_result.status == rs.SAFETY_BLOCKED
    assert reverse_result.reason_code == "stop_distance_violation"


def test_stop_distance_threshold_boundary_and_outside_obstacle_semantics():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    beam = _corridor_center_beam(plan)
    lead_x = plan.pose.x + plan.travel_direction[0] * (
        plan.footprint_half_length_m + plan.front_margin_m
    )
    stop = 1.0
    blocked = _evaluate(
        plan,
        hits={beam.ray_id: (lead_x + stop - 1e-4, 0.0, beam.origin[2])},
        obstacle_clearance_m=clearance,
        stop_distance_m=stop,
    )
    assert blocked.status == rs.SAFETY_BLOCKED
    assert blocked.reason_code == "stop_distance_violation"

    exact = _evaluate(
        plan,
        hits={beam.ray_id: (lead_x + stop, 0.0, beam.origin[2])},
        obstacle_clearance_m=clearance,
        stop_distance_m=stop,
    )
    assert exact.status == rs.SAFETY_CLEAR
    assert exact.metadata["min_hit_m"] == pytest.approx(stop)

    outside = _evaluate(
        plan,
        hits={beam.ray_id: (lead_x + stop + 1e-4, 0.0, beam.origin[2])},
        obstacle_clearance_m=clearance,
        stop_distance_m=stop,
    )
    assert outside.status == rs.SAFETY_CLEAR
    assert outside.metadata["valid_hit_count"] == 1
    assert outside.metadata["min_hit_m"] == pytest.approx(stop + 1e-4, abs=1e-3)

    far = _evaluate(
        plan,
        hits={beam.ray_id: (lead_x + 1.25, 0.0, beam.origin[2])},
        obstacle_clearance_m=clearance,
        stop_distance_m=stop,
    )
    assert far.status == rs.SAFETY_CLEAR
    assert far.metadata["valid_hit_count"] == 1
    assert far.metadata["min_hit_m"] == pytest.approx(1.25, abs=1e-3)


def test_side_and_oblique_obstacles_use_clearance_and_stop_corridor():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    half_width = plan.footprint_half_width_m

    # Side obstacle 0.10 m from the side: footprint clearance < 0.20 m.
    side_beam = _radial_beam(plan, 90.0)
    side_point = (0.0, half_width + 0.10, side_beam.origin[2])
    side_blocked = _evaluate(
        plan,
        hits={side_beam.ray_id: side_point},
        obstacle_clearance_m=clearance,
    )
    assert side_blocked.status == rs.SAFETY_BLOCKED
    assert side_blocked.reason_code == "swept_footprint_clearance_violation"
    assert side_blocked.metadata["violations"][0]["clearance_m"] == pytest.approx(
        0.10, abs=1e-3
    )

    # Same side direction at 0.30 m: outside the 0.20 m clearance and outside
    # the leading corridor -> CLEAR, with the hit recorded.
    side_far = (0.0, half_width + 0.30, side_beam.origin[2])
    side_clear = _evaluate(
        plan,
        hits={side_beam.ray_id: side_far},
        obstacle_clearance_m=clearance,
    )
    assert side_clear.status == rs.SAFETY_CLEAR
    assert side_clear.metadata["valid_hit_count"] == 1
    assert side_clear.metadata["min_footprint_clearance_m"] == pytest.approx(
        0.30, abs=1e-3
    )

    # Oblique front-left/right points lie on the +0.5 / -0.5 lateral corridor
    # beams and are within the stop corridor.
    lead_x = plan.pose.x + plan.travel_direction[0] * (
        plan.footprint_half_length_m + plan.front_margin_m
    )
    for ray_id in ("corridor_02_h0", "corridor_06_h0"):
        beam = next(b for b in plan.beams if b.ray_id == ray_id)
        point = (lead_x + 0.20, beam.origin[1], beam.origin[2])
        result = _evaluate(
            plan,
            hits={ray_id: point},
            obstacle_clearance_m=clearance,
        )
        assert result.status == rs.SAFETY_BLOCKED
        assert result.reason_code == "stop_distance_violation"

    # Oblique rear for reverse travel is symmetric behind the rear bumper.
    reverse_plan, reverse_clearance = _plan(
        yaw_deg=0, steer=0.0, reverse=True
    )
    reverse_lead_x = -(
        reverse_plan.footprint_half_length_m + reverse_plan.front_margin_m
    )
    rear_beam = next(
        b for b in reverse_plan.beams if b.ray_id == "corridor_01_h0"
    )
    rear_point = (
        reverse_lead_x - 0.20,
        rear_beam.origin[1],
        rear_beam.origin[2],
    )
    rear_result = _evaluate(
        reverse_plan,
        hits={rear_beam.ray_id: rear_point},
        obstacle_clearance_m=reverse_clearance,
    )
    assert rear_result.status == rs.SAFETY_BLOCKED
    assert rear_result.reason_code == "stop_distance_violation"


def _unique_sweep_point(
    plan: rs.SafetyProbePlan, other_plan: rs.SafetyProbePlan
):
    half_length = plan.footprint_half_length_m
    half_width = plan.footprint_half_width_m

    def clearance(px, py, x, y, yaw):
        dx = px - x
        dy = py - y
        c = math.cos(yaw)
        s = math.sin(yaw)
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
        qx = max(abs(lx) - half_length, 0.0)
        qy = max(abs(ly) - half_width, 0.0)
        return 0.0 if qx <= 0.0 and qy <= 0.0 else math.hypot(qx, qy)

    for beam in plan.beams:
        if beam.kind != "radial":
            continue
        for index in range(1, 100):
            fraction = index / 100.0
            px, py, pz = _point_on_beam(beam, fraction)
            current_clearance = clearance(
                px, py, plan.pose.x, plan.pose.y, plan.pose.yaw_rad
            )
            if current_clearance < 0.25:
                continue
            own_sweep = min(
                clearance(px, py, sx, sy, syaw)
                for sx, sy, syaw in plan.sweep_poses
            )
            if own_sweep >= 0.20:
                continue
            other_sweep = min(
                clearance(px, py, sx, sy, syaw)
                for sx, sy, syaw in other_plan.sweep_poses
            )
            if other_sweep > 0.35:
                return beam, (px, py, pz), own_sweep, other_sweep
    raise AssertionError("no unique swept-region probe point found")


@pytest.mark.parametrize("steer", [0.6, -0.6])
def test_left_and_right_turn_swept_region_obstacles_are_blocked(steer):
    plan, clearance = _plan(yaw_deg=0, steer=steer, reverse=False)
    other_plan, _ = _plan(yaw_deg=0, steer=-steer, reverse=False)
    beam, point, own_sweep, other_sweep = _unique_sweep_point(
        plan, other_plan
    )
    assert own_sweep < 0.20
    assert other_sweep > 0.35
    result = _evaluate(
        plan,
        hits={beam.ray_id: point},
        obstacle_clearance_m=clearance,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert result.reason_code == "swept_footprint_clearance_violation"
    assert result.metadata["violations"][0]["ray_id"] == beam.ray_id
    assert result.metadata["violations"][0]["clearance_m"] < 0.20


def test_s_curve_changing_steer_sweeps_and_blocks_midphase_obstacle():
    first_plan, _ = _plan(steer=0.5, reverse=False)
    second_plan, clearance = _plan(steer=-0.5, reverse=False)
    assert first_plan.sweep_poses != second_plan.sweep_poses
    first_clear = _evaluate(first_plan, obstacle_clearance_m=clearance)
    assert first_clear.status == rs.SAFETY_CLEAR
    beam, point, _own, _other = _unique_sweep_point(
        second_plan, first_plan
    )
    second_blocked = _evaluate(
        second_plan,
        hits={beam.ray_id: point},
        obstacle_clearance_m=clearance,
    )
    assert second_blocked.status == rs.SAFETY_BLOCKED
    assert second_blocked.reason_code == "swept_footprint_clearance_violation"


def test_different_height_obstacle_blocks_or_unknown_fail_closed():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    per_height = len(plan.beams) // len(plan.heights_m)
    assert per_height == 25
    for height_index, height in enumerate(plan.heights_m):
        beam = _corridor_center_beam(plan, height_index)
        assert beam.origin[2] == pytest.approx(plan.pose.z + height)
        lead_x = plan.pose.x + plan.travel_direction[0] * (
            plan.footprint_half_length_m + plan.front_margin_m
        )
        point = (lead_x + 0.25, 0.0, beam.origin[2])
        result = _evaluate(
            plan,
            hits={beam.ray_id: point},
            obstacle_clearance_m=clearance,
        )
        assert result.status == rs.SAFETY_BLOCKED
        assert result.metadata["hits"][0]["hit"][2] == pytest.approx(
            plan.pose.z + height, abs=1e-3
        )


def test_reverse_direction_invalid_or_missing_observation_is_unknown():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=True)
    missing = _evaluate(
        plan,
        missing_ray_ids={plan.beams[0].ray_id},
        obstacle_clearance_m=clearance,
    )
    assert missing.status == rs.SAFETY_UNKNOWN
    assert missing.reason_code == "observation_missing"

    # Stale observations on the direction-change/reverse probe.
    stale = _evaluate(
        plan,
        timestamp_s=100.0,
        now_s=105.0,
        max_observation_age_s=1.5,
        obstacle_clearance_m=clearance,
    )
    assert stale.status == rs.SAFETY_UNKNOWN
    assert any(
        item["code"] == "observation_stale"
        for item in stale.metadata["unknowns"]
    )


def test_missing_or_invalid_ground_probe_is_blocked_or_error():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    hole = _evaluate(plan, ground_floor=None, obstacle_clearance_m=clearance)
    assert hole.status == rs.SAFETY_BLOCKED
    assert hole.reason_code == "ground_missing"

    high = _evaluate(plan, ground_floor=MAX_GROUND_Z + 0.5, obstacle_clearance_m=clearance)
    assert high.status == rs.SAFETY_BLOCKED
    assert high.reason_code == "ground_too_high"

    missing = _evaluate(
        plan,
        missing_ground_ids={plan.grounds[0].probe_id},
        obstacle_clearance_m=clearance,
    )
    assert missing.status == rs.SAFETY_UNKNOWN
    assert missing.reason_code == "ground_observation_missing"


def test_invalid_hit_off_beam_and_bad_observation_are_error():
    plan, clearance = _plan(yaw_deg=0, steer=0.0, reverse=False)
    beam = _corridor_center_beam(plan)
    bad_hit = _evaluate(
        plan,
        hits={beam.ray_id: (100.0, 100.0, beam.origin[2])},
        obstacle_clearance_m=clearance,
    )
    assert bad_hit.status == rs.SAFETY_ERROR
    assert bad_hit.reason_code == "ray_hit_off_beam"

    bad_override = _evaluate(
        plan,
        overrides={
            beam.ray_id: rs.RayObservation(
                ray_id=beam.ray_id,
                status="OK",
                hit=(float("nan"), 0.0, 0.0),
                captured_monotonic_s=100.0,
            )
        },
        obstacle_clearance_m=clearance,
    )
    assert bad_override.status == rs.SAFETY_ERROR
    assert bad_override.reason_code == "ray_invalid_hit"

    missing_timestamp = _evaluate(
        plan,
        overrides={
            beam.ray_id: rs.RayObservation(
                ray_id=beam.ray_id,
                status="OK",
                hit=None,
                captured_monotonic_s=None,
            )
        },
        obstacle_clearance_m=clearance,
    )
    assert missing_timestamp.status == rs.SAFETY_ERROR
    assert missing_timestamp.reason_code == "observation_timestamp_invalid"


# --------------------------------------------------------------------------- #
# Wrapper tests with real raycast geometry (fake CARLA session)
# --------------------------------------------------------------------------- #
def test_wrapper_clear_forward_and_reverse():
    session = _FakeSafetySession()
    forward = _check_wrapper(
        state=_state(yaw_deg=0),
        command=_command(steer=0.0, reverse=False),
        session=session,
    )
    assert forward.status == rs.SAFETY_CLEAR
    assert session.ray_calls == 75
    assert session.floor_calls == 3

    reverse = _check_wrapper(
        state=_state(yaw_deg=0),
        command=_command(steer=0.0, reverse=True),
        session=_FakeSafetySession(),
    )
    assert reverse.status == rs.SAFETY_CLEAR


@pytest.mark.parametrize("reverse", [False, True])
def test_wrapper_blocks_near_forward_and_reverse_obstacle(reverse):
    direction = -1.0 if reverse else 1.0
    lead_x = direction * (
        PARKING_FOOTPRINT.half_length + PARKING_FOOTPRINT.front_margin
    )
    obstacle_x = lead_x + direction * 0.25
    obstacle = _CircleObstacle(
        obstacle_x,
        0.0,
        radius=0.02,
    )
    session = _FakeSafetySession([obstacle])
    result = _check_wrapper(
        state=_state(),
        command=_command(steer=0.0, reverse=reverse),
        session=session,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert result.metadata["valid_hit_count"] >= 1
    assert result.metadata["min_hit_m"] < 1.0


def test_wrapper_side_obstacle_near_vehicle_is_blocked():
    side_y = PARKING_FOOTPRINT.half_width + 0.10
    session = _FakeSafetySession(
        [_CircleObstacle(0.0, side_y, radius=0.015)]
    )
    result = _check_wrapper(
        state=_state(),
        command=_command(steer=0.0, reverse=False),
        session=session,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert any(
        item["code"] == "swept_footprint_clearance_violation"
        for item in result.metadata["violations"]
    )


@pytest.mark.parametrize("steer", [0.6, -0.6])
def test_wrapper_turn_swept_obstacle_is_blocked(steer):
    plan, _ = _plan(yaw_deg=0, steer=steer, reverse=False)
    other_plan, _ = _plan(yaw_deg=0, steer=-steer, reverse=False)
    _beam, point, _own, _other = _unique_sweep_point(plan, other_plan)
    obstacle = _CircleObstacle(
        point[0],
        point[1],
        radius=0.015,
        z_min=point[2] - 0.1,
        z_max=point[2] + 0.1,
    )
    session = _FakeSafetySession([obstacle])
    result = _check_wrapper(
        state=_state(),
        command=_command(steer=steer, reverse=False),
        session=session,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert any(
        item["code"] == "swept_footprint_clearance_violation"
        for item in result.metadata["violations"]
    )


def test_wrapper_height_specific_obstacle_blocks():
    plan, _ = _plan(yaw_deg=0, steer=0.0, reverse=False)
    beam = _corridor_center_beam(plan, 1)
    lead_x = plan.pose.x + plan.travel_direction[0] * (
        plan.footprint_half_length_m + plan.front_margin_m
    )
    x = lead_x + 0.25
    obstacle = _CircleObstacle(
        x,
        0.0,
        radius=0.02,
        z_min=beam.origin[2] - 0.05,
        z_max=beam.origin[2] + 0.05,
    )
    session = _FakeSafetySession([obstacle])
    result = _check_wrapper(
        state=_state(),
        command=_command(steer=0.0, reverse=False),
        session=session,
    )
    assert result.status == rs.SAFETY_BLOCKED
    assert any(
        item["hit"][2] == pytest.approx(beam.origin[2], abs=1e-2)
        for item in result.metadata["hits"]
    )


def test_wrapper_raycast_invalid_result_is_error():
    session = _FakeSafetySession(invalid_ray=True)
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
    )
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "raycast_error"


def test_wrapper_raycast_exception_is_error():
    session = _FakeSafetySession(ray_error="exception")
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
    )
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "raycast_error"
    assert "RuntimeError" in result.metadata["errors"][0]["error"]


def test_wrapper_raycast_timeout_is_error():
    class _Clock:
        def __init__(self):
            self.t = 0.0

        def __call__(self):
            return self.t

    clock = _Clock()
    session = _FakeSafetySession(clock=clock, slow_ray_advance_s=2.0)
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
        probe_timeout_s=0.5,
        monotonic_clock=clock,
    )
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "raycast_error"
    assert any(
        item.get("error") == "probe_timeout"
        for item in result.metadata["errors"]
    )


def test_wrapper_floor_probe_exception_is_error():
    session = _FakeSafetySession(floor_error="exception")
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
    )
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "ground_probe_error"


def test_wrapper_missing_raycast_api_is_error():
    session = SimpleNamespace()
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
    )
    assert result.status == rs.SAFETY_ERROR
    assert result.reason_code == "raycast_api_unavailable"


@pytest.mark.parametrize(
    "state",
    [
        {},
        {"x": 0.0, "y": 0.0, "z": 5.8, "yaw_rad": 0.0},
        {"x": float("nan"), "y": 0.0, "z": 5.8, "yaw_rad": 0.0, "speed": 0.1},
        {"x": 0.0, "y": 0.0, "z": 5.8, "yaw_rad": 0.0, "speed": -0.1},
    ],
)
def test_wrapper_missing_or_invalid_pose_is_unknown_without_rays(state):
    session = _FakeSafetySession()
    result = _check_wrapper(
        state=state,
        command=_command(),
        session=session,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert result.reason_code == "invalid_safety_inputs"
    assert session.ray_calls == 0
    assert session.floor_calls == 0


def test_wrapper_stale_observation_is_unknown():
    class _Clock:
        def __init__(self):
            self.t = 100.0

        def __call__(self):
            return self.t

    clock = _Clock()
    session = _FakeSafetySession(clock=clock, slow_ray_advance_s=0.02)
    result = _check_wrapper(
        state=_state(),
        command=_command(),
        session=session,
        max_observation_age_s=0.01,
        probe_timeout_s=10.0,
        monotonic_clock=clock,
    )
    assert result.status == rs.SAFETY_UNKNOWN
    assert any(
        item["code"] == "observation_stale"
        for item in result.metadata["unknowns"]
    )


# --------------------------------------------------------------------------- #
# Integration with the real Restaging driver / executor
# --------------------------------------------------------------------------- #
def _phase_from_maneuver(maneuver):
    phases = build_reposition_phases(maneuver)
    assert phases
    return phases[0]


def _straight_maneuver(length: float, *, reverse: bool = False):
    if reverse:
        primitive = line_primitive(Pose2D(0.0, 0.0, 0.0), -length)
    else:
        primitive = line_primitive(Pose2D(0.0, 0.0, 0.0), length)
    return RepositionManeuver(
        maneuver_id="cap31-straight",
        topology="REVERSE_STRAIGHT" if reverse else "FORWARD_STRAIGHT",
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=(-length if reverse else length, 0.0, 0.0),
        primitives=(primitive,),
        points=((0.0, 0.0), (-length if reverse else length, 0.0)),
        directions=("REVERSE" if reverse else "FORWARD",),
    )


def _drive_harness(
    align03,
    *,
    dx=0.05,
    obstacles=(),
    floor_z=5.8,
):
    ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=dx, dy=0.0)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    events = []
    base_dx = dx

    original_apply = ego.apply_control

    def apply_control(control):
        events.append(("apply", world.frame, round(float(control.steer), 4)))
        moving = float(getattr(control, "throttle", 0.0) or 0.0) > 0.0
        sign = -1.0 if bool(getattr(control, "reverse", False)) else 1.0
        ego.dx = base_dx * sign if moving else 0.0
        original_apply(control)

    ego.apply_control = apply_control
    original_tick = session.tick

    def tick(n=1):
        events.append(("tick", world.frame))
        original_tick(n)

    session.tick = tick
    session.brake_to_stop = lambda ego_arg, max_ticks=100: setattr(
        ego_arg, "dx", 0.0
    )
    session._cap31_events = events
    session._cap31_obstacles = list(obstacles)
    session._cap31_floor_z = floor_z
    session._cap31_ray_calls = 0
    session._cap31_floor_calls = 0

    def ray_hit(start, end):
        session._cap31_ray_calls += 1
        events.append(("ray", world.frame, session._cap31_ray_calls))
        hits = []
        for obstacle in session._cap31_obstacles:
            hit = _ray_circle_hit(start, end, obstacle)
            if hit is not None:
                hits.append(hit)
        if not hits:
            return None
        hx, hy, hz = hits[0]
        return SimpleNamespace(
            location=SimpleNamespace(x=hx, y=hy, z=hz)
        )

    def floor_at(x, y, z=7.0):
        session._cap31_floor_calls += 1
        events.append(("floor", world.frame, session._cap31_floor_calls))
        return session._cap31_floor_z

    session.ray_hit = ray_hit

    def ray(start, end):
        hit = session.ray_hit(start, end)
        return None if hit is None else hit.location

    session.ray = ray
    session.floor_at = floor_at
    return session, ego, events


def _record_target_preflight_ok(align03, monkeypatch):
    monkeypatch.setattr(
        align03, "_reposition_preflight", lambda **kwargs: {"ok": True}
    )


def test_drive_reposition_every_tick_checks_and_new_obstacle_stops_before_apply(
    monkeypatch,
):
    with _load_align("cap31_dynamic_tick_loop") as align03:
        session, ego, events = _drive_harness(align03, dx=0.05)
        phase = _phase_from_maneuver(_straight_maneuver(0.4))
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0

        check_calls = []
        real_check = align03.reposition_safety.check_reposition_dynamic_safety

        def spy_check(**kwargs):
            check_calls.append(kwargs["current_state"].get("frame"))
            events.append(("dynamic_check_start", kwargs["current_state"].get("frame")))
            result = real_check(**kwargs)
            events.append(("dynamic_check_end", result.status))
            return result

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )

        # Clear on the first motion tick; an obstacle appears immediately after.
        original_tick = session.tick

        def tick_with_obstacle(n=1):
            original_tick(n)
            session._cap31_obstacles.append(
                _CircleObstacle(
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
            target=_target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert len(ego.controls) == 1, "no command may be sent after a blocked check"
    assert len(check_calls) == 2, "each motion tick must run a fresh check"
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_blocked:")
    assert result["records"][-1]["record_kind"] == "dynamic_safety_stop"
    stop_record = result["records"][-1]
    assert stop_record["dynamic_safety"]["status"] == rs.SAFETY_BLOCKED
    assert stop_record["pose"]["x"] == pytest.approx(ego.x, abs=1e-9)
    assert stop_record["direction"] == "FORWARD"
    assert stop_record["trigger_utc"]

    # Order: dynamic check completes before every apply; second check stops
    # before any second apply, and no apply follows it.
    first_check_end = next(
        i for i, item in enumerate(events) if item[0] == "dynamic_check_end"
    )
    first_apply = next(i for i, item in enumerate(events) if item[0] == "apply")
    first_tick = next(i for i, item in enumerate(events) if item[0] == "tick")
    assert first_check_end < first_apply < first_tick
    second_check_start = [
        i for i, item in enumerate(events) if item[0] == "dynamic_check_start"
    ][1]
    assert first_tick < second_check_start
    second_check_end = [
        i for i, item in enumerate(events) if item[0] == "dynamic_check_end"
    ][1]
    assert not any(
        item[0] == "apply" for item in events[second_check_start:second_check_end]
    )
    assert not any(
        item[0] == "apply" for item in events[second_check_end:]
    )
    assert session._cap31_ray_calls == 75 * 2
    assert session._cap31_floor_calls == 3 * 2


def test_reverse_cusp_invalid_observation_stops_without_command(monkeypatch):
    with _load_align("cap31_reverse_invalid_obstacle") as align03:
        session, ego, _events = _drive_harness(align03, dx=0.05)
        phase = SimpleNamespace(
            points=((0.0, 0.0), (-0.4, 0.0)),
            length_m=0.4,
            phase_index=0,
            direction="REVERSE",
            reverse=True,
            start_pose=(0.0, 0.0, 0.0),
            end_pose=(-0.4, 0.0, 0.0),
            start_station_m=0.0,
            end_station_m=0.4,
            to_metadata=lambda: {
                "phase_index": 0,
                "direction": "REVERSE",
                "length_m": 0.4,
            },
        )
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        session.ray_hit = lambda start, end: (_ for _ in ()).throw(
            RuntimeError("raycast failed during cusp")
        )
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=2,
        )

    assert ego.controls == []
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_error:")
    assert result["records"][-1]["direction"] == "REVERSE"
    assert result["records"][-1]["dynamic_safety"]["status"] == rs.SAFETY_ERROR


def test_dynamic_check_clear_continues_existing_control_chain(monkeypatch):
    with _load_align("cap31_clear_drive") as align03:
        session, ego, events = _drive_harness(align03, dx=0.05)
        phase = _phase_from_maneuver(_straight_maneuver(0.4))
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        check_count = {"n": 0}
        real_check = align03.reposition_safety.check_reposition_dynamic_safety

        def spy_check(**kwargs):
            check_count["n"] += 1
            return real_check(**kwargs)

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
        )

    assert ego.controls, "clear dynamic check must allow the existing command"
    assert check_count["n"] == len(ego.controls)
    assert result["safety_stop"] is False
    for record in result["records"]:
        if record.get("record_kind") == "dynamic_safety_stop":
            raise AssertionError("clear run must not contain a safety stop")
        assert record["dynamic_safety"]["status"] == rs.SAFETY_CLEAR
        assert record["dynamic_safety"]["completed_ray_count"] == 75
    assert result["status"] == "completed"
    assert any(item[0] == "apply" for item in events)


class _FakeBridge:
    def __init__(self):
        self.handler = None
        self.permits = {}
        self.transactions = {}

    def set_handler(self, handler):
        self.handler = handler

    def register_permit(
        self, *, request_id, intent_id, target, payload, context=None
    ):
        permit = SimpleNamespace(
            request_id=request_id,
            intent_id=intent_id,
            target=target,
            payload=payload,
            context=context,
            session_id=None,
            context_revision=None,
        )
        self.permits[request_id] = permit
        return permit

    def revoke_permit(self, request_id):
        self.permits.pop(request_id, None)

    def get_transaction(self, request_id):
        return self.transactions.get(request_id)


class _FakeHost:
    def __init__(self, bridge):
        self.bridge = bridge
        self.requests = []
        self.revision = 0

    def send(self, request):
        self.requests.append(request)
        permit = self.bridge.permits[request.request_id]
        vehicle = self.bridge.handler(permit)
        self.revision += 1
        self.bridge.transactions[request.request_id] = {
            "request_id": request.request_id,
            "intent_id": permit.intent_id,
            "session_id": getattr(request, "session_id", None),
            "context_revision": getattr(
                request, "expected_context_revision", None
            ),
            "authorized": True,
            "handler_started": True,
            "handler_finished": True,
            "status": (
                "completed" if vehicle.get("phase_success") else "failed"
            ),
            "vehicle": vehicle,
        }
        return SimpleNamespace(
            request_id=request.request_id,
            context_revision=self.revision,
            execution_status=(
                "completed" if vehicle.get("phase_success") else "failed"
            ),
        )


def test_executor_dynamic_stop_sends_no_next_phase_permit_or_control(monkeypatch):
    with _load_align("cap31_executor_pending_control") as align03:
        session, ego, _events = _drive_harness(
            align03,
            dx=0.05,
            obstacles=[
                _CircleObstacle(
                    3.0,
                    0.0,
                    radius=0.03,
                    z_min=5.8 + 0.30,
                    z_max=5.8 + 0.40,
                )
            ],
        )
        align03.nav01e.PARKING_STOP_DISTANCE_M = 1.0
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda *a, **k: (None, None),
            raising=False,
        )
        _record_target_preflight_ok(align03, monkeypatch)
        maneuver = _straight_maneuver(2.0)
        plan = SimpleNamespace(
            ok=True,
            reasons=(),
            selected=SimpleNamespace(maneuver=maneuver),
            to_metadata=lambda: {"maneuver_id": maneuver.maneuver_id},
        )
        bridge = _FakeBridge()
        host = _FakeHost(bridge)
        result = align03.execute_reposition_plan(
            session=session,
            ego=ego,
            target=_target(),
            plan=plan,
            host_client=host,
            bridge=bridge,
            out_dir=Path("/tmp/cap18-03-08-31"),
            request_prefix="cap31-rep",
            session_id="sess-31",
            task_id="task-31",
            parking_context={},
            collision_events=[],
            max_replans=0,
            total_budget_m=21.0,
            phase_label="reposition",
        )

    assert result["ok"] is False
    assert result["failure_class"] == "safety_stop"
    assert "dynamic_safety_" in result["reason"]
    assert ego.controls == [], "the blocked tick must not apply a control"
    assert len(host.requests) == 1, "no second phase permit may be submitted"
    assert len(bridge.transactions) == 1
    vehicle = bridge.transactions[host.requests[0].request_id]["vehicle"]
    assert vehicle["safety_stop"] is True
    assert vehicle["phase_success"] is False
    assert vehicle["stop_class"] == "safety_stop"
    assert any(
        record.get("record_kind") == "dynamic_safety_stop"
        for record in vehicle["records"]
    )


def test_existing_safety_thresholds_are_unchanged():
    assert math.degrees(MAX_STEER_EFF) == pytest.approx(45.0)
    assert EntryTolerances().obstacle_clearance_m == pytest.approx(0.20)
    assert EntryTolerances().route_deviation_m == pytest.approx(0.50)
    assert EntryTolerances().boundary_clearance_m == pytest.approx(0.05)
    assert EntryBudget().max_total_distance_m == pytest.approx(15.0)
    assert (
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
        == pytest.approx(1800.0)
    )
    source = (SCRIPTS / "carla_vln_navigate.py").read_text(encoding="utf-8")
    assert re.search(
        r"^PARKING_STOP_DISTANCE_M\s*=\s*1\.0\s*$", source, flags=re.MULTILINE
    )
    assert re.search(
        r"^SAFETY_RAY_Z_OFFSET\s*=\s*0\.35\s*$", source, flags=re.MULTILINE
    )
    assert re.search(
        r"^FLOOR_PROBE_Z\s*=\s*7\.0\s*$", source, flags=re.MULTILINE
    )
