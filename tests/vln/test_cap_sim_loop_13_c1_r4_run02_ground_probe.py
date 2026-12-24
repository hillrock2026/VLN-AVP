"""CAP-SIM-LOOP-13-C1-R4-RUN-02 Phase A offline regression tests.

Covers the confirmed RUN-01 Ground Probe root cause: a 0.225 m RIGHT -0.8
calibration step predicted ``ground_02`` 5.303 m / 73.6 deg away along an
unbounded full-steer arc, hitting a non-ground structure top (6.80 m) that was
misread as floor height.  All tests are offline: no CARLA server, Agent-Kernel
session, permit, HMAC, Taichu call or real vehicle motion.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_GROUND_Z, MAX_STEER_EFF, WHEELBASE

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
RUN01_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-c1-r4-run-01"
    / "run-20261221T145321Z"
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class _FakeLocation:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


_FAKE_CARLA = SimpleNamespace(Location=_FakeLocation)


class _FakeGroundSession:
    def __init__(
        self,
        *,
        floor_hit=None,
        floor_at=None,
        ray_hit=None,
    ):
        if floor_hit is not None:
            self.floor_hit = floor_hit
        if floor_at is not None:
            self.floor_at = floor_at
        self._ray_hit = ray_hit
        self.ray_calls = 0
        self.ground_calls = 0

    def ray_hit(self, start, end):
        self.ray_calls += 1
        if self._ray_hit is not None:
            return self._ray_hit(start, end)
        return None


def _target():
    return SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
        bay_polygon=((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0)),
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
    )


def _state(*, x=0.0, y=0.0, z=5.8, yaw_deg=0.0, speed=0.121, frame=1):
    return {
        "x": float(x),
        "y": float(y),
        "z": float(z),
        "yaw_deg": float(yaw_deg),
        "yaw_rad": math.radians(float(yaw_deg)),
        "speed": float(speed),
        "frame": int(frame),
        "sim_time": 1.0,
    }


def _command(*, steer=0.0, reverse=False):
    return SimpleNamespace(
        steer=float(steer),
        reverse=bool(reverse),
        throttle=0.0,
        brake=0.0,
        done=False,
        to_metadata=lambda: {
            "steer": round(float(steer), 4),
            "reverse": bool(reverse),
        },
    )


def _ego_geometry():
    return {
        "location": {"x": 0.0, "y": 0.0, "z": 0.0},
        "rotation_deg": {"pitch": 0.0, "yaw": 0.0, "roll": 0.0},
        "extent": {
            "x": PARKING_FOOTPRINT.half_length,
            "y": PARKING_FOOTPRINT.half_width,
            "z": 0.7702,
        },
    }


def _check(
    session,
    *,
    state,
    command,
    action_distance_m=None,
    stopping_extension_m=None,
):
    return rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=SimpleNamespace(
            phase_index=0,
            direction="REVERSE" if command.reverse else "FORWARD",
        ),
        current_state=state,
        command=command,
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        ego_hull_margin_m=0.0,
        action_distance_m=action_distance_m,
        stopping_extension_m=stopping_extension_m,
    )


def _plan(
    *,
    state,
    steer,
    reverse=False,
    footprint=PARKING_FOOTPRINT,
    action_distance_m=None,
    stopping_extension_m=None,
):
    pose = rs.SafetyPose(
        x=float(state["x"]),
        y=float(state["y"]),
        z=float(state["z"]),
        yaw_rad=float(state["yaw_rad"]),
        speed_mps=float(state["speed"]),
    )
    return rs.build_safety_probe_plan(
        pose=pose,
        footprint=footprint,
        command_steer=float(steer),
        command_reverse=bool(reverse),
        stop_distance_m=1.0,
        action_distance_m=action_distance_m,
        stopping_extension_m=stopping_extension_m,
    )


def _run01_stop_record():
    path = RUN01_DIR / "calibration_execution_transaction.json"
    assert path.is_file(), f"missing RUN-01 evidence: {path}"
    payload = json.loads(path.read_text(encoding="utf-8"))
    records = payload["vehicle"]["records"]
    record = next(
        item
        for item in records
        if item.get("record_kind") == "dynamic_safety_stop"
    )
    return payload, record


def _run01_inputs():
    _payload, record = _run01_stop_record()
    safety = record["dynamic_safety"]
    footprint = SimpleNamespace(
        half_length=float(safety["footprint"]["half_length_m"]),
        half_width=float(safety["footprint"]["half_width_m"]),
        front_margin=float(safety["footprint"]["front_margin_m"]),
    )
    pose = safety["pose"]
    state = {
        "x": float(pose["x"]),
        "y": float(pose["y"]),
        "z": float(pose["z"]),
        "yaw_deg": float(pose["yaw_deg"]),
        "yaw_rad": float(pose["yaw_rad"]),
        "speed": float(pose["speed_mps"]),
        "frame": int(record["pose"]["frame"]),
        "sim_time": 24689.4,
    }
    command = _command(
        steer=float(safety["command"]["steer"]),
        reverse=bool(safety["command"]["reverse"]),
    )
    return record, safety, footprint, state, command


def test_run01_evidence_matches_confirmed_root_cause():
    record, safety, footprint, _state_payload, _command_payload = _run01_inputs()
    assert safety["status"] == "BLOCKED"
    assert safety["reason_code"] == "ground_too_high"
    assert safety["reasons"] == ["ground_too_high:ground_02"]
    assert safety["max_ground_z"] == pytest.approx(5.95)
    assert MAX_GROUND_Z == pytest.approx(5.95)
    assert safety["command"] == {"steer": -0.8, "reverse": False}
    assert record["travelled_m"] == pytest.approx(0.801)
    violations = safety["violations"]
    assert violations == [
        {
            "code": "ground_too_high",
            "probe_id": "ground_02",
            "floor_z": 6.8,
            "max_ground_z": 5.95,
        }
    ]
    assert safety["ground_probes"][2] == {
        "probe_id": "ground_02",
        "floor_z": 6.8,
    }
    assert footprint.half_length == pytest.approx(2.503)
    assert footprint.front_margin == pytest.approx(0.3)


def test_run01_short_right_action_replay_clears_after_fix_while_legacy_fails():
    _record, _safety, footprint, state, command = _run01_inputs()
    legacy_plan = _plan(
        state=state,
        steer=command.steer,
        reverse=command.reverse,
        footprint=footprint,
    )
    old_ground_02 = legacy_plan.grounds[2]
    assert old_ground_02.predicted_distance_m == pytest.approx(5.303, abs=1e-3)
    old_heading_change = abs(
        math.degrees(
            (old_ground_02.predicted_yaw_rad - legacy_plan.pose.yaw_rad)
        )
    )
    assert old_heading_change == pytest.approx(73.58, abs=0.1)
    old_xy = (old_ground_02.x, old_ground_02.y)

    def floor_at(x, y, z=7.0):
        if math.hypot(x - old_xy[0], y - old_xy[1]) <= 0.25:
            return 6.8
        return 5.801

    # Legacy route-preview probe still reproduces the RUN-01 false stop.
    legacy_result = _check(
        _FakeGroundSession(floor_at=floor_at),
        state=state,
        command=command,
    )
    assert legacy_result.status == rs.SAFETY_BLOCKED
    assert legacy_result.reason_code == "ground_too_high"
    assert legacy_result.metadata["ground_probe_mode"] == "route_preview"

    # The real calibration step is 0.225 m; the RUN-01 stop occurred 0.1501 m
    # into cal_s3, leaving 0.0749 m.  Both dynamic ranges must stay reachable.
    for action_distance in (0.225, 0.225 - 0.1501):
        plan = _plan(
            state=state,
            steer=command.steer,
            reverse=command.reverse,
            footprint=footprint,
            action_distance_m=action_distance,
        )
        assert plan.ground_probe_mode == "action_reachable"
        assert plan.action_reachable_distance_m == pytest.approx(
            action_distance + plan.stopping_extension_m, abs=1e-9
        )
        assert plan.stopping_extension_m == pytest.approx(0.05337, abs=1e-4)
        leading_extent = footprint.half_length + footprint.front_margin
        assert all(
            ground.probe_offset_m <= plan.action_reachable_distance_m + 1e-9
            for ground in plan.grounds
        )
        assert all(
            ground.predicted_distance_m
            <= leading_extent + plan.action_reachable_distance_m + 1e-9
            for ground in plan.grounds
        )
        assert all(
            math.hypot(ground.x - plan.pose.x, ground.y - plan.pose.y)
            <= leading_extent + plan.action_reachable_distance_m + 1e-6
            for ground in plan.grounds
        )
        new_ground_02 = plan.grounds[2]
        assert math.hypot(
            new_ground_02.x - old_xy[0], new_ground_02.y - old_xy[1]
        ) > 1.0
        assert all(
            math.hypot(ground.x - old_xy[0], ground.y - old_xy[1]) > 0.25
            for ground in plan.grounds
        )

        result = _check(
            _FakeGroundSession(floor_at=floor_at),
            state=state,
            command=command,
            action_distance_m=action_distance,
        )
        assert result.status == rs.SAFETY_CLEAR
        assert result.metadata["ground_probe_mode"] == "action_reachable"
        assert result.metadata["action_distance_m"] == pytest.approx(
            action_distance, abs=1e-4
        )
        assert result.metadata["action_reachable_distance_m"] == pytest.approx(
            plan.action_reachable_distance_m, abs=1e-4
        )
        assert result.metadata["ground_probes"] == [
            {
                "probe_id": f"ground_{index:02d}",
                "floor_z": 5.801,
                "ground_evidence_status": rs.GROUND_EVIDENCE_LEGACY,
                "hit_is_ground": None,
            }
            for index in range(3)
        ]


def test_ground_probe_range_is_dynamic_not_hardcoded():
    state = _state(yaw_deg=-88.0132, speed=0.121)
    footprint = SimpleNamespace(half_length=2.503, half_width=0.94, front_margin=0.3)
    rows = []
    for distance in (0.05, 0.225, 0.5, 1.0, 5.0):
        plan = _plan(
            state=state,
            steer=-0.8,
            footprint=footprint,
            action_distance_m=distance,
        )
        expected_extension = rs.stopping_extension_for_speed(0.121)
        assert plan.stopping_extension_m == pytest.approx(expected_extension)
        assert plan.action_reachable_distance_m == pytest.approx(
            distance + expected_extension
        )
        offsets = [ground.probe_offset_m for ground in plan.grounds]
        assert len(set(offsets)) == 3
        assert max(offsets) == pytest.approx(
            min(distance + expected_extension, max(rs.DEFAULT_GROUND_OFFSETS_M))
        )
        rows.append(
            (
                distance,
                max(offsets),
                [ground.predicted_distance_m for ground in plan.grounds],
            )
        )
    offsets_by_distance = {row[0]: row[1] for row in rows}
    assert offsets_by_distance[0.05] < offsets_by_distance[0.225]
    assert offsets_by_distance[0.225] < offsets_by_distance[0.5]
    assert offsets_by_distance[1.0] < offsets_by_distance[5.0]
    assert offsets_by_distance[0.225] != pytest.approx(0.225)
    assert offsets_by_distance[5.0] == pytest.approx(2.5)
    assert rows[3][2][2] == pytest.approx(2.503 + 0.3 + 1.0 + 0.05337)
    assert rows[4][2] == pytest.approx(
        [2.503 + 0.3 + offset for offset in rs.DEFAULT_GROUND_OFFSETS_M]
    )


def test_rich_ground_evidence_ground_label_clear_and_diagnostics_complete():
    state = _state(x=-3.9915, y=-15.3356, z=5.7906, yaw_deg=-88.0132)
    session = _FakeGroundSession(
        floor_hit=lambda x, y, z=7.0: {
            "hit_position": [x, y, 5.801],
            "label": "Ground",
        }
    )
    result = _check(
        session,
        state=state,
        command=_command(steer=-0.8),
        action_distance_m=0.225,
    )
    assert result.status == rs.SAFETY_CLEAR
    diagnostics = result.metadata["ground_probe_diagnostics"]
    assert len(diagnostics) == 3
    required = {
        "probe_id",
        "ray_origin",
        "ray_endpoint",
        "hit_position",
        "hit_actor_id",
        "hit_actor_type",
        "hit_normal",
        "hit_z",
        "capture_timestamp",
        "vehicle_pose",
        "predicted_pose",
        "predicted_distance",
        "action_reachable_distance",
        "stopping_extension",
        "hit_is_ground",
        "ground_evidence_status",
    }
    for diagnostic in diagnostics:
        assert required <= set(diagnostic)
        assert diagnostic["hit_is_ground"] is True
        assert diagnostic["ground_evidence_status"] == rs.GROUND_EVIDENCE_GROUND
        assert diagnostic["hit_label"] == "ground"
        assert diagnostic["hit_actor_id"] is None
        assert diagnostic["hit_normal"] is None
        assert diagnostic["hit_actor_type"] == "ground"
        assert diagnostic["hit_z"] == pytest.approx(5.801)
        assert diagnostic["hit_position"][2] == pytest.approx(5.801)
        assert diagnostic["capture_timestamp"] is not None
        assert diagnostic["capture_timestamp_utc"]
        assert diagnostic["vehicle_pose"]["x"] == pytest.approx(
            state["x"], abs=1e-4
        )
        assert diagnostic["vehicle_pose"]["y"] == pytest.approx(
            state["y"], abs=1e-4
        )
        assert diagnostic["predicted_pose"]["x"] is not None
        assert diagnostic["predicted_distance"] > 0.0
        assert diagnostic["floor_z"] == pytest.approx(5.801)
        assert diagnostic["action_reachable_distance"] == pytest.approx(
            result.metadata["action_reachable_distance_m"]
        )
        assert diagnostic["stopping_extension"] == pytest.approx(
            result.metadata["stopping_extension_m"]
        )
        assert len(diagnostic["ray_origin"]) == 3
        assert len(diagnostic["ray_endpoint"]) == 3
        assert diagnostic["ray_origin"][2] == pytest.approx(7.0)
        assert diagnostic["ray_endpoint"][2] == pytest.approx(4.8)


def test_real_ground_height_anomaly_still_blocks_with_unchanged_threshold():
    for session in (
        _FakeGroundSession(floor_at=lambda x, y, z=7.0: 6.8),
        _FakeGroundSession(
            floor_hit=lambda x, y, z=7.0: {
                "hit_position": [x, y, 6.8],
                "label": "Ground",
            }
        ),
    ):
        result = _check(
            session,
            state=_state(),
            command=_command(),
            action_distance_m=0.225,
        )
        assert result.status == rs.SAFETY_BLOCKED
        assert result.reason_code == "ground_too_high"
        assert result.metadata["max_ground_z"] == pytest.approx(5.95)
        assert any(
            item["code"] == "ground_too_high"
            and item["floor_z"] == pytest.approx(6.8)
            and item["max_ground_z"] == pytest.approx(5.95)
            for item in result.metadata["violations"]
        )


def test_non_ground_structure_top_is_never_read_as_floor_height():
    # z=5.85 is BELOW MAX_GROUND_Z=5.95: without labels it would pass as a
    # normal floor.  A guardrail/pole/wall/vehicle top must still fail closed.
    for label in ("GuardRail", "Poles", "Walls", "Car"):
        for hit_z in (5.85, 6.8):
            session = _FakeGroundSession(
                floor_hit=lambda x, y, z=7.0, _label=label, _z=hit_z: {
                    "hit_position": [x, y, _z],
                    "label": _label,
                }
            )
            result = _check(
                session,
                state=_state(),
                command=_command(),
                action_distance_m=0.225,
            )
            assert result.status == rs.SAFETY_UNKNOWN
            assert result.status != rs.SAFETY_CLEAR
            assert result.reason_code == "ground_hit_non_ground_structure"
            assert not any(
                item["code"] == "ground_too_high"
                for item in result.metadata["violations"]
            )
            assert any(
                item["code"] == "ground_hit_non_ground_structure"
                and item["ground_evidence_status"]
                == rs.GROUND_EVIDENCE_STRUCTURE
                and item["hit_z"] == pytest.approx(hit_z)
                for item in result.metadata["unknowns"]
            )
            for diagnostic in result.metadata["ground_probe_diagnostics"]:
                assert diagnostic["hit_is_ground"] is False
                assert (
                    diagnostic["ground_evidence_status"]
                    == rs.GROUND_EVIDENCE_STRUCTURE
                )
                assert diagnostic["hit_label"] == label.lower()
                assert diagnostic["hit_z"] == pytest.approx(hit_z)
                assert diagnostic["floor_z"] is None


def test_unknown_or_missing_ground_label_fails_closed_unknown():
    for payload in (
        {"hit_position": [0.0, 0.0, 5.8]},
        {"location": {"x": 0.0, "y": 0.0, "z": 5.8}, "label": None},
        {"hit_position": [0.0, 0.0, 5.8], "label": "MysterySurface"},
    ):
        session = _FakeGroundSession(
            floor_hit=lambda x, y, z=7.0, _payload=payload: dict(
                _payload, hit_position=[x, y, 5.8]
            )
        )
        result = _check(
            session,
            state=_state(),
            command=_command(),
            action_distance_m=0.225,
        )
        assert result.status == rs.SAFETY_UNKNOWN
        assert result.status != rs.SAFETY_CLEAR
        assert result.reason_code == "ground_evidence_unknown"
        assert any(
            item["code"] == "ground_evidence_unknown"
            and item["ground_evidence_status"] == rs.GROUND_EVIDENCE_UNKNOWN
            for item in result.metadata["unknowns"]
        )
        assert all(
            diagnostic["ground_evidence_status"] == rs.GROUND_EVIDENCE_UNKNOWN
            and diagnostic["hit_is_ground"] is False
            for diagnostic in result.metadata["ground_probe_diagnostics"]
        )


def test_missing_ground_probe_fails_closed_blocked_and_observation_missing_unknown():
    session = _FakeGroundSession(floor_hit=lambda x, y, z=7.0: None)
    blocked = _check(
        session,
        state=_state(),
        command=_command(),
        action_distance_m=0.225,
    )
    assert blocked.status == rs.SAFETY_BLOCKED
    assert blocked.reason_code == "ground_missing"
    assert all(
        diagnostic["ground_evidence_status"] == rs.GROUND_EVIDENCE_NO_HIT
        for diagnostic in blocked.metadata["ground_probe_diagnostics"]
    )

    class _RaisingSession(_FakeGroundSession):
        def floor_hit(self, x, y, z=7.0):
            raise RuntimeError("floor probe failed")

    error = _check(
        _RaisingSession(),
        state=_state(),
        command=_command(),
        action_distance_m=0.225,
    )
    assert error.status == rs.SAFETY_ERROR
    assert error.reason_code == "ground_probe_error"

    plan = _plan(
        state=_state(),
        steer=0.0,
        action_distance_m=0.225,
    )
    rays = [
        rs.RayObservation(
            ray_id=beam.ray_id,
            status="OK",
            hit=None,
            captured_monotonic_s=100.0,
        )
        for beam in plan.beams
    ]
    missing = rs.evaluate_dynamic_safety(
        plan,
        ray_observations=rays,
        ground_observations=[],
        now_monotonic_s=100.2,
        max_observation_age_s=1.5,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        max_ground_z=MAX_GROUND_Z,
        observation_started_monotonic_s=99.0,
        floor_probe_z=7.0,
    )
    assert missing.status == rs.SAFETY_UNKNOWN
    assert missing.reason_code == "ground_observation_missing"


def test_footprint_and_stopping_constraints_still_block_in_action_mode():
    state = _state(yaw_deg=0.0, speed=0.3)
    plan = _plan(
        state=state,
        steer=0.0,
        action_distance_m=0.05,
    )
    assert len(plan.beams) == 75
    assert len(plan.grounds) == 3
    beam = next(item for item in plan.beams if item.ray_id == "corridor_04_h0")
    hit_point = beam.origin

    def ray_hit(start, end):
        if (
            abs(float(start.x) - beam.origin[0]) < 1e-6
            and abs(float(start.y) - beam.origin[1]) < 1e-6
            and abs(float(start.z) - beam.origin[2]) < 1e-6
        ):
            return SimpleNamespace(
                location=SimpleNamespace(
                    x=float(hit_point[0]),
                    y=float(hit_point[1]),
                    z=float(hit_point[2]),
                )
            )
        return None

    session = _FakeGroundSession(
        ray_hit=ray_hit,
        floor_hit=lambda x, y, z=7.0: {
            "hit_position": [x, y, 5.8],
            "label": "Ground",
        },
    )
    blocked = _check(
        session,
        state=state,
        command=_command(steer=0.0),
        action_distance_m=0.05,
    )
    assert blocked.status == rs.SAFETY_BLOCKED
    codes = {item["code"] for item in blocked.metadata["violations"]}
    assert codes & {
        "stop_distance_violation",
        "swept_footprint_clearance_violation",
    }
    assert blocked.metadata["obstacle_clearance_m"] == pytest.approx(0.20)

    # The reachable horizon includes the dynamic kinematic stopping extension;
    # a ground anomaly at the extension endpoint still blocks.
    extension = rs.stopping_extension_for_speed(0.3)
    assert extension == pytest.approx(0.10)
    assert plan.action_reachable_distance_m == pytest.approx(0.05 + extension)
    assert plan.grounds[2].probe_offset_m == pytest.approx(0.05 + extension)
    assert plan.grounds[2].probe_offset_m > 0.05
    extension_ground = (plan.grounds[2].x, plan.grounds[2].y)

    def floor_hit(x, y, z=7.0):
        if math.hypot(x - extension_ground[0], y - extension_ground[1]) <= 0.05:
            return {"hit_position": [x, y, 6.8], "label": "Ground"}
        return {"hit_position": [x, y, 5.8], "label": "Ground"}

    stopped = _check(
        _FakeGroundSession(floor_hit=floor_hit),
        state=state,
        command=_command(steer=0.0),
        action_distance_m=0.05,
    )
    assert stopped.status == rs.SAFETY_BLOCKED
    assert stopped.reason_code == "ground_too_high"

    wider = _plan(
        state=state,
        steer=0.0,
        action_distance_m=0.05,
        stopping_extension_m=0.5,
    )
    assert wider.action_reachable_distance_m == pytest.approx(0.55)
    assert wider.grounds[2].probe_offset_m == pytest.approx(0.55)


def test_longer_action_covers_reachable_range_without_unbounded_arc():
    state = _state(yaw_deg=0.0, speed=0.3)
    footprint = SimpleNamespace(half_length=2.503, half_width=0.94, front_margin=0.3)
    long_plan = _plan(
        state=state,
        steer=-0.8,
        footprint=footprint,
        action_distance_m=5.0,
    )
    extension = rs.stopping_extension_for_speed(0.3)
    assert long_plan.action_reachable_distance_m == pytest.approx(5.0 + extension)
    assert [g.probe_offset_m for g in long_plan.grounds] == pytest.approx(
        list(rs.DEFAULT_GROUND_OFFSETS_M)
    )
    assert [g.predicted_distance_m for g in long_plan.grounds] == pytest.approx(
        [2.503 + 0.3 + offset for offset in rs.DEFAULT_GROUND_OFFSETS_M]
    )
    wheel_angle = -0.8 * MAX_STEER_EFF
    kappa = math.tan(wheel_angle) / WHEELBASE
    for ground in long_plan.grounds:
        yaw_change = abs(
            math.atan2(
                math.sin(ground.predicted_yaw_rad - long_plan.pose.yaw_rad),
                math.cos(ground.predicted_yaw_rad - long_plan.pose.yaw_rad),
            )
        )
        # Curvature is integrated only over real motion offset, never over the
        # 2.8 m body lead + 2.5 m lookahead.
        assert yaw_change == pytest.approx(abs(kappa * ground.probe_offset_m), abs=1e-6)
        assert yaw_change < math.radians(35.0)
    legacy_curved = _plan(
        state=state,
        steer=-0.8,
        footprint=footprint,
    )
    legacy_max_yaw_change = max(
        abs(
            math.atan2(
                math.sin(g.predicted_yaw_rad - legacy_curved.pose.yaw_rad),
                math.cos(g.predicted_yaw_rad - legacy_curved.pose.yaw_rad),
            )
        )
        for g in legacy_curved.grounds
    )
    assert legacy_max_yaw_change > math.radians(70.0)
    assert legacy_max_yaw_change > max(
        abs(kappa * g.probe_offset_m) for g in long_plan.grounds
    )

    # Straight long action remains identical to the historical route preview.
    straight_state = _state(yaw_deg=0.0, speed=0.3)
    action_straight = _plan(
        state=straight_state,
        steer=0.0,
        footprint=footprint,
        action_distance_m=5.0,
    )
    legacy_straight = _plan(
        state=straight_state,
        steer=0.0,
        footprint=footprint,
    )
    assert legacy_straight.ground_probe_mode == "route_preview"
    assert legacy_straight.action_reachable_distance_m is None
    assert [(round(g.x, 6), round(g.y, 6)) for g in action_straight.grounds] == [
        (round(g.x, 6), round(g.y, 6)) for g in legacy_straight.grounds
    ]
    assert [round(g.y, 6) for g in legacy_straight.grounds] == pytest.approx(
        [0.0, 0.0, 0.0]
    )


def test_long_reverse_action_keeps_ground_probes_behind_vehicle():
    state = _state(yaw_deg=0.0, speed=0.121)
    plan = _plan(
        state=state,
        steer=0.0,
        reverse=True,
        action_distance_m=0.225,
    )
    assert all(ground.x < 0.0 for ground in plan.grounds)
    leading_extent = PARKING_FOOTPRINT.half_length + PARKING_FOOTPRINT.front_margin
    assert all(
        abs(ground.x) <= leading_extent + plan.action_reachable_distance_m + 1e-6
        for ground in plan.grounds
    )


def test_calibration_step_decision_exposes_dynamic_remaining_distance():
    fixtures = _load_module(
        "cap_sim_loop_13_c1_r4_run02_cap16_fixtures",
        REPO_ROOT
        / "tests"
        / "vln"
        / "test_cap16_02_03_02a03b_steering_experiment_integration.py",
    )
    runtime, _binding, _auth = fixtures._future_runtime()
    d0 = runtime.observe(0.0, 0.0)
    assert d0.step_id == "s0"
    assert d0.step_max_distance_m == pytest.approx(0.1)
    assert d0.step_remaining_distance_m == pytest.approx(0.1)
    d_mid = runtime.observe(0.04, 0.04)
    assert d_mid.step_id == "s0"
    assert d_mid.step_remaining_distance_m == pytest.approx(0.06)
    d_next = runtime.observe(0.10, 0.11)
    assert d_next.step_id == "s1"
    assert d_next.step_remaining_distance_m == pytest.approx(0.1)
    d_next_mid = runtime.observe(0.14, 0.13)
    assert d_next_mid.step_id == "s1"
    assert d_next_mid.step_remaining_distance_m == pytest.approx(0.08)
    metadata = d_mid.to_metadata()
    assert metadata["step_max_distance_m"] == pytest.approx(0.1)
    assert metadata["step_remaining_distance_m"] == pytest.approx(0.06)


def test_calibration_alignment_driver_passes_real_step_remaining_distance(monkeypatch):
    fixtures = _load_module(
        "cap_sim_loop_13_c1_r4_run02_cap16_driver_fixtures",
        REPO_ROOT
        / "tests"
        / "vln"
        / "test_cap16_02_03_02a03b_steering_experiment_integration.py",
    )
    with fixtures.A02._load_script(
        "cap_sim_loop_13_c1_r4_run02_align_driver",
        SCRIPTS / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        runtime, _binding, _auth = fixtures._future_runtime()
        real_check = align03.reposition_safety.check_reposition_dynamic_safety
        observed_action_distances = []
        observed_extensions = []

        def spy_check(**kwargs):
            observed_action_distances.append(kwargs.get("action_distance_m"))
            result = real_check(**kwargs)
            observed_extensions.append(
                result.metadata.get("stopping_extension_m")
            )
            return result

        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            spy_check,
        )
        result, _ego = fixtures._run_alignment(align03, runtime)

    assert result["records"], "the authorized schedule must execute at least one tick"
    assert observed_action_distances
    assert observed_action_distances[0] == pytest.approx(0.1)
    assert all(value is not None and 0.0 < value <= 0.1 + 1e-9 for value in observed_action_distances)
    assert min(observed_action_distances) < 0.1
    assert all(value is not None and value > 0.0 for value in observed_extensions)
    command_records = [r for r in result["records"] if "dynamic_safety" in r]
    assert command_records
    for record in command_records:
        summary = record["dynamic_safety"]
        assert summary["ground_probe_mode"] == "action_reachable"
        assert summary["action_distance_m"] is not None
        assert summary["stopping_extension_m"] > 0.0
        assert (
            summary["action_reachable_distance_m"]
            == pytest.approx(
                summary["action_distance_m"] + summary["stopping_extension_m"],
                abs=1e-3,
            )
        )
        assert summary["ground_probe_diagnostics"]


def test_safety_thresholds_and_fail_closed_contract_unchanged():
    assert MAX_GROUND_Z == 5.95
    assert rs.DEFAULT_PROBE_DISTANCE_M == 7.0
    assert rs.DEFAULT_MAX_OBSERVATION_AGE_S == 1.5
    assert rs.DEFAULT_GROUND_OFFSETS_M == (0.5, 1.5, 2.5)
    # No ground probe can be removed: same ray grid and 3 ground probes.
    plan = _plan(state=_state(), steer=0.0, action_distance_m=0.225)
    assert len(plan.beams) == 75
    assert len(plan.grounds) == 3
    assert len(set(plan.expected_ground_ids)) == 3
    assert len({(round(g.x, 6), round(g.y, 6)) for g in plan.grounds}) == 3
    # Invalid action inputs fail closed before any probe call.
    session = _FakeGroundSession(floor_hit=lambda x, y, z=7.0: {"label": "Ground", "hit_position": [x, y, 5.8]})
    invalid = rs.check_reposition_dynamic_safety(
        session=session,
        target=_target(),
        phase=SimpleNamespace(phase_index=0, direction="FORWARD"),
        current_state=_state(),
        command=_command(),
        carla_module=_FAKE_CARLA,
        stop_distance_m=1.0,
        obstacle_clearance_m=0.20,
        floor_probe_z=7.0,
        max_ground_z=MAX_GROUND_Z,
        ego_geometry=_ego_geometry(),
        action_distance_m=-0.1,
    )
    assert invalid.status == rs.SAFETY_UNKNOWN
    assert invalid.reason_code == "invalid_safety_inputs"
    assert session.ray_calls == 0
    assert session.ground_calls == 0
