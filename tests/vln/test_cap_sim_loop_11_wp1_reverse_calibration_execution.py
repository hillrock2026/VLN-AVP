"""CAP-SIM-LOOP-11-WP1: offline tests for real reverse-calibration helpers.

All tests use a fake CARLA surface only.  No CARLA server, Kernel session,
permit, HMAC token, Taichu call or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reverse_calibration as rc
from vln.carla import reverse_calibration_execution as ex
from vln.carla import reverse_qualification as rq
from vln.carla.reverse_calibration_protocol import (
    build_default_reverse_calibration_protocol,
)
from vln.intent import AgentIntent, Target
from vln.runtime_mode import RunMode
from vln.simulation_motion import (
    SimulationMotionGateway,
    build_simulation_motion_request,
)

NOW = datetime(2026, 12, 18, 12, 5, 0, tzinfo=timezone.utc)
FRESH_CAPTURED = "2026-12-18T12:00:00+00:00"


class _Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Rotation:
    def __init__(self, yaw=0.0, pitch=0.0, roll=0.0):
        self.yaw, self.pitch, self.roll = yaw, pitch, roll


class _Transform:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0):
        self.location = _Location(x, y, z)
        self.rotation = _Rotation(yaw)


class _FakeControl:
    def __init__(self):
        self.throttle = 0.0
        self.steer = 0.0
        self.brake = 1.0
        self.reverse = False
        self.hand_brake = False
        self.manual_gear_shift = False
        self.gear = 0


class _ActorSnapshot:
    def __init__(self, ego):
        self._ego = ego

    def get_transform(self):
        return self._ego.get_transform()

    def get_velocity(self):
        return self._ego.get_velocity()

    def get_angular_velocity(self):
        return _Vector(0.0, 0.0, 0.0)

    def get_acceleration(self):
        return _Vector(0.0, 0.0, 0.0)


class _WorldSnapshot:
    def __init__(self, frame, sim_time, ego):
        self.frame = frame
        self.timestamp = SimpleNamespace(elapsed_seconds=sim_time)
        self._ego = ego

    def find(self, actor_id):
        return _ActorSnapshot(self._ego) if actor_id == self._ego.id else None


class _FakeEgo:
    id = 101
    type_id = "vehicle.vln_revcal_test"

    def __init__(self):
        self.frame = 0
        self.sim_time = 0.0
        self.x = 0.0
        self.y = 0.0
        self.z = 5.8
        self.yaw_deg = 0.0
        self.v = 0.0
        self.control = _FakeControl()
        self.moved_ticks = 0

    def get_transform(self):
        return _Transform(self.x, self.y, self.z, self.yaw_deg)

    def get_velocity(self):
        yaw = math.radians(self.yaw_deg)
        return _Vector(self.v * math.cos(yaw), self.v * math.sin(yaw), 0.0)

    def get_control(self):
        return self.control

    def apply_control(self, control):
        self.control = control

    def step(self, dt=0.05):
        control = self.control
        if control.brake > 0.0:
            decel = 0.04 * control.brake
            if abs(self.v) <= decel:
                self.v = 0.0
            else:
                self.v -= math.copysign(decel, self.v)
        elif control.throttle > 0.0:
            accel = 0.03 * control.throttle / 0.45
            self.v += -accel if control.reverse else accel
        yaw = math.radians(self.yaw_deg)
        dx = self.v * dt * math.cos(yaw)
        dy = self.v * dt * math.sin(yaw)
        self.x += dx
        self.y += dy
        delta_yaw = math.degrees(
            -float(control.steer) * 0.5 * (self.v * dt)
        )
        self.yaw_deg += delta_yaw
        if abs(dx) + abs(dy) > 1e-9:
            self.moved_ticks += 1


class _FakeWorld:
    def __init__(self, ego):
        self.ego = ego
        self.snapshot = _WorldSnapshot(0, 0.0, ego)

    def tick(self):
        self.ego.frame += 1
        self.ego.sim_time += 0.05
        self.ego.step(0.05)
        self.snapshot = _WorldSnapshot(
            self.ego.frame, self.ego.sim_time, self.ego
        )
        return self.snapshot

    def get_snapshot(self):
        return self.snapshot


def _fake_carla_env():
    ego = _FakeEgo()
    return SimpleNamespace(VehicleControl=_FakeControl), _FakeWorld(ego), ego


def _permit_factory(*, request_id, intent_id, maneuver_id, step_id):
    return SimpleNamespace(
        request_id=request_id,
        intent_id=intent_id,
        session_id="test-session",
        context={
            "maneuver_id": maneuver_id,
            "calibration_id": "test-cal",
            "step_id": step_id,
        },
    )


# ---------------------------------------------------------------------------
# Commands / measurement window / test-area geometry
# ---------------------------------------------------------------------------


def test_reverse_drive_command_is_bounded_and_reverse_only():
    cfg = ex.ReverseCalibrationExecutionConfig()
    slow = ex.reverse_drive_command(0.0, 0.6, cfg)
    assert slow["reverse"] is True
    assert slow["steer"] == pytest.approx(0.6)
    assert slow["throttle"] == cfg.launch_throttle
    assert slow["brake"] == 0.0
    accelerate = ex.reverse_drive_command(0.095, 0.6, cfg)
    assert accelerate["throttle"] == cfg.accelerate_throttle
    cruise = ex.reverse_drive_command(0.120, 0.6, cfg)
    assert cruise["throttle"] == cfg.cruise_throttle and cruise["brake"] == 0.0
    trim = ex.reverse_drive_command(0.133, 0.6, cfg)
    assert trim["throttle"] == cfg.trim_throttle
    light_brake = ex.reverse_drive_command(0.138, 0.6, cfg)
    assert light_brake["throttle"] == 0.0
    assert light_brake["brake"] == cfg.brake_command
    hard = ex.reverse_drive_command(0.145, -0.9, cfg)
    assert hard["throttle"] == 0.0 and hard["brake"] == cfg.hard_brake_command
    with pytest.raises(ValueError):
        ex.ReverseCalibrationExecutionConfig(target_speed_mps=0.2)
    stop = ex.stop_control_command()
    assert stop["brake"] == 1.0 and stop["reverse"] is False


def test_measurement_window_rejects_settling_and_non_reverse_ticks():
    cfg = ex.ReverseCalibrationExecutionConfig()
    good = {
        "available": True,
        "displacement_m": 0.006,
        "signed_longitudinal_m": -0.006,
        "post_speed_mps": 0.11,
        "longitudinal_velocity_mps": -0.11,
    }
    assert ex.tick_in_measurement_window(good, cfg) is True
    settling = {**good, "displacement_m": 0.002, "signed_longitudinal_m": -0.002}
    assert ex.tick_in_measurement_window(settling, cfg) is False
    forward = {**good, "signed_longitudinal_m": 0.006, "longitudinal_velocity_mps": 0.11}
    assert ex.tick_in_measurement_window(forward, cfg) is False
    assert ex.tick_in_measurement_window({"available": False}, cfg) is False


class _Box:
    def __init__(self, x0, x1, y0, y1, z0, z1):
        self.x_span = (x0, x1)
        self.y_span = (y0, y1)
        self.z_span = (z0, z1)
        self.non_volumetric = (x1 - x0 <= 1e-9 or y1 - y0 <= 1e-9 or z1 - z0 <= 1e-9)


def _static_item(object_id, box, footprint):
    return SimpleNamespace(
        object_id=object_id,
        name=object_id,
        world_box=box,
        ground_footprint=tuple(footprint),
    )


def _floor_item():
    return _static_item(
        "floor",
        _Box(-20.0, 20.0, -20.0, 20.0, 5.75, 5.85),
        ((-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)),
    )


def _wall_item(name, x0, x1, y0, y1):
    return _static_item(
        name,
        _Box(x0, x1, y0, y1, 5.8, 7.2),
        ((x0, y0), (x1, y0), (x1, y1), (x0, y1)),
    )


def test_static_test_area_clear_and_blocked():
    snapshot = SimpleNamespace(
        static_obstacles=[_floor_item(), _wall_item("far_wall", 6.0, 6.5, -10.0, 10.0)],
        dynamic_obstacles=[],
    )
    clear = ex.analyze_static_test_area(
        snapshot,
        spawn_x_m=0.0,
        spawn_y_m=0.0,
        spawn_z_m=6.7,
        spawn_yaw_deg=-90.0,
        total_distance_m=0.70,
        observed_at_utc=FRESH_CAPTURED,
    )
    assert clear["floor_supported"] is True
    assert clear["swept_area_clear"] is True
    assert clear["min_body_band_clearance_m"] >= 0.30
    assert clear["verified_extent_m"] >= 0.70

    blocked_snapshot = SimpleNamespace(
        static_obstacles=[
            _floor_item(),
            _wall_item("near_wall", 0.0, 0.2, -3.0, 3.0),
        ],
        dynamic_obstacles=[],
    )
    blocked = ex.analyze_static_test_area(
        blocked_snapshot,
        spawn_x_m=0.0,
        spawn_y_m=0.0,
        spawn_z_m=6.7,
        spawn_yaw_deg=-90.0,
        total_distance_m=0.70,
    )
    assert blocked["swept_area_clear"] is False
    assert blocked["obstacle_clear"] is False

    no_floor = ex.analyze_static_test_area(
        SimpleNamespace(
            static_obstacles=[_wall_item("far_wall", 6.0, 6.5, -10.0, 10.0)],
            dynamic_obstacles=[],
        ),
        spawn_x_m=0.0,
        spawn_y_m=0.0,
        spawn_z_m=6.7,
        spawn_yaw_deg=-90.0,
        total_distance_m=0.70,
    )
    assert no_floor["floor_supported"] is False
    assert no_floor["swept_area_clear"] is False


# ---------------------------------------------------------------------------
# One bounded motion execution with real recorder
# ---------------------------------------------------------------------------


def test_static_test_area_ignores_carla_spectator_but_rejects_real_dynamic_actor():
    spectator = SimpleNamespace(
        type_id="spectator", identity_key="actor:1", role_name=""
    )
    clear = ex.analyze_static_test_area(
        SimpleNamespace(
            static_obstacles=[
                _floor_item(),
                _wall_item("far_wall", 6.0, 6.5, -10.0, 10.0),
            ],
            dynamic_obstacles=[spectator],
        ),
        spawn_x_m=0.0,
        spawn_y_m=0.0,
        spawn_z_m=6.7,
        spawn_yaw_deg=-90.0,
        total_distance_m=0.70,
    )
    assert clear["swept_area_clear"] is True
    assert clear["dynamic_clear"] is True
    assert clear["dynamic_obstacle_count"] == 0
    assert clear["excluded_spectator_actor_count"] == 1

    vehicle = SimpleNamespace(
        type_id="vehicle.dodge.charger",
        identity_key="actor:2",
        role_name="other",
    )
    blocked = ex.analyze_static_test_area(
        SimpleNamespace(
            static_obstacles=[
                _floor_item(),
                _wall_item("far_wall", 6.0, 6.5, -10.0, 10.0),
            ],
            dynamic_obstacles=[spectator, vehicle],
        ),
        spawn_x_m=0.0,
        spawn_y_m=0.0,
        spawn_z_m=6.7,
        spawn_yaw_deg=-90.0,
        total_distance_m=0.70,
    )
    assert blocked["dynamic_clear"] is False
    assert blocked["dynamic_obstacle_count"] == 1
    assert blocked["swept_area_clear"] is False


def test_execute_motion_records_real_recorder_pairs_and_evidence_window():
    carla_module, world, ego = _fake_carla_env()
    step = build_default_reverse_calibration_protocol().steps[1]
    permit = _permit_factory(
        request_id="req-left-06",
        intent_id="intent-left-06",
        maneuver_id="maneuver-left-06",
        step_id=step.step_id,
    )
    result = ex.execute_reverse_calibration_motion(
        permit=permit,
        world=world,
        ego=ego,
        carla_module=carla_module,
        step=step,
        step_index=1,
        run_id="run-1",
        session_id="test-session",
        calibration_id_prefix="run-1:cal",
        operator_channel=lambda: False,
        collision_events=[],
        collision_baseline_count=0,
        now_utc=lambda: FRESH_CAPTURED,
    )
    assert result["status"] == "completed"
    assert result["stopped"] is True
    assert result["stop_reason"] == "distance_limit"
    assert result["raw_tick_count"] > len(result["records"]) > 3
    assert result["measurement_window"]["transient_ticks"] > 0
    assert result["post_state"]["speed"] <= 0.02
    assert result["path_length_m"] >= result["moved_m"] > 0.03
    for record in result["records"]:
        tx = record["transaction"]
        assert tx["maneuver_id"] == "maneuver-left-06"
        assert tx["request_id"] == "req-left-06"
        assert tx["intent_id"] == "intent-left-06"
        assert tx["session_id"] == "test-session"
        assert tx["direction"] == "REVERSE"
        assert tx["simulation_development"] is True
        evidence = rc.extract_reverse_evidence(
            record,
            config=rc.ReverseCalibrationConfig(),
            now_utc=NOW,
            transaction_context={
                "request_id": "req-left-06",
                "intent_id": "intent-left-06",
                "session_id": "test-session",
                "status": "completed",
                "handler_finished": True,
                "runtime_mode": "simulation_development",
                "simulation_development": True,
                "production_evidence_allowed": False,
            },
        )
        assert evidence.sample_validity == rc.VALIDITY_VALID
        assert evidence.direction == rc.DIRECTION_REVERSE
        assert evidence.actual_curvature is not None
        assert evidence.command_feedback_pairing["status"] == rc.PAIRING_COMPLETE


def test_execute_motion_aborts_before_command_on_operator_abort():
    carla_module, world, ego = _fake_carla_env()
    step = build_default_reverse_calibration_protocol().steps[1]
    permit = _permit_factory(
        request_id="req-abort",
        intent_id="intent-abort",
        maneuver_id="maneuver-abort",
        step_id=step.step_id,
    )
    result = ex.execute_reverse_calibration_motion(
        permit=permit,
        world=world,
        ego=ego,
        carla_module=carla_module,
        step=step,
        step_index=1,
        run_id="run-abort",
        session_id="test-session",
        calibration_id_prefix="run-abort:cal",
        operator_channel=lambda: True,
        collision_events=[],
        collision_baseline_count=0,
        now_utc=lambda: FRESH_CAPTURED,
    )
    assert result["status"] == "stopped"
    assert result["safety_stop"] is True
    assert result["stop_reason"] == "operator_abort"
    assert result["records"] == []
    assert result["moved_m"] == 0.0
    assert ego.moved_ticks == 0


def test_execute_motion_stops_on_reverse_direction_conflict():
    carla_module, world, ego = _fake_carla_env()

    def _forward_step(dt=0.05):
        control = ego.control
        if control.brake > 0.0:
            ego.v = 0.0
        elif control.throttle > 0.0:
            ego.v += 0.04 * control.throttle / 0.45
        yaw = math.radians(ego.yaw_deg)
        ego.x += ego.v * dt * math.cos(yaw)
        ego.y += ego.v * dt * math.sin(yaw)

    ego.step = _forward_step
    step = build_default_reverse_calibration_protocol().steps[1]
    permit = _permit_factory(
        request_id="req-direction-conflict",
        intent_id="intent-direction-conflict",
        maneuver_id="maneuver-direction-conflict",
        step_id=step.step_id,
    )
    result = ex.execute_reverse_calibration_motion(
        permit=permit,
        world=world,
        ego=ego,
        carla_module=carla_module,
        step=step,
        step_index=1,
        run_id="run-dir",
        session_id="test-session",
        calibration_id_prefix="run-dir:cal",
        operator_channel=lambda: False,
        collision_events=[],
        collision_baseline_count=0,
        now_utc=lambda: FRESH_CAPTURED,
    )
    assert result["status"] == "stopped"
    assert result["safety_stop"] is True
    assert result["stop_reason"] == "reverse_direction_conflict"
    assert result["records"] == []
    assert any(
        "reverse_direction_conflict" in (event.get("reasons") or ())
        for event in result["guard_events"]
    )
    assert result["stopped"] is True


# ---------------------------------------------------------------------------
# Full gateway + R2 extraction/analysis/qualification (offline fake CARLA)
# ---------------------------------------------------------------------------


def _run_fake_gateway_transactions():
    carla_module, world, ego = _fake_carla_env()
    protocol = build_default_reverse_calibration_protocol()
    steps_by_id = {step.step_id: step for step in protocol.steps}
    gateway = SimulationMotionGateway(
        RunMode.SIMULATION_DEVELOPMENT,
        simulation_motion_enabled=True,
        run_id="fake-run-1",
        session_id="fake-session",
    )
    gateway.create_session("fake-session")
    bridge = gateway.bridge
    host_client = gateway.host_client

    def _handler(permit):
        step = steps_by_id[permit.context["step_id"]]
        return ex.execute_reverse_calibration_motion(
            permit=permit,
            world=world,
            ego=ego,
            carla_module=carla_module,
            step=step,
            step_index=list(steps_by_id).index(step.step_id),
            run_id="fake-run-1",
            session_id="fake-session",
            calibration_id_prefix="fake-run-1:cal",
            operator_channel=lambda: False,
            collision_events=[],
            collision_baseline_count=0,
            now_utc=lambda: FRESH_CAPTURED,
        )

    bridge.set_handler(_handler)
    for index, step in enumerate(protocol.steps):
        maneuver_id = f"fake-run-1:{step.step_id}"
        request_id = f"fake-run-1:{step.step_id}:motion"
        intent_id = f"revcal-fake-run-1-{step.step_id}"
        intent = AgentIntent(
            intent_id=intent_id, target=Target(x=0.0, y=0.0, heading=0.0)
        )
        request = build_simulation_motion_request(
            intent,
            request_id=request_id,
            session_id="fake-session",
            expected_context_revision=gateway.current_revision(),
            domain={
                "maneuver_id": maneuver_id,
                "calibration_id": "fake-run-1:cal",
                "step_id": step.step_id,
                "stage": "reverse_calibration",
            },
            provenance=gateway.provenance,
        )
        bridge.register_permit(
            request_id=request_id,
            intent_id=intent_id,
            target=intent.target.to_object(),
            payload=request.payload,
            context={
                "maneuver_id": maneuver_id,
                "calibration_id": "fake-run-1:cal",
                "step_id": step.step_id,
                "step_index": index,
            },
            session_id="fake-session",
            context_revision=gateway.current_revision(),
        )
        response = host_client.send(request)
        assert response.accepted is True
        assert response.submission_status == "completed"
        tx = bridge.get_transaction(request_id)
        assert tx is not None
        assert tx["maneuver_id"] == maneuver_id
        assert tx["status"] == "completed"
        assert tx["vehicle"]["stopped"] is True
        assert tx["vehicle"]["records"]

    transactions = bridge.transactions
    assert len(transactions) == len(protocol.steps)
    return protocol, transactions


def test_gateway_transactions_feed_r2_and_qualify_offline():
    protocol, transactions = _run_fake_gateway_transactions()
    result = ex.analyze_reverse_calibration_transactions(
        transactions,
        simulation_run_id="fake-run-1",
        now_utc=NOW,
        config=rc.ReverseCalibrationConfig(),
        policy=rq.ReverseQualificationPolicy(),
    )
    qualification = result["qualification"]
    assert qualification["status"] == rq.REVERSE_QUALIFIED
    assert qualification["qualified"] is True
    assert qualification["execution_ready"] is False
    ledger = result["motion_ledger"]
    assert ledger["verified_independent_motions"] == len(protocol.steps)
    assert ledger["ledger_supports_all_verified_samples"] is True
    assert ledger["identity_uniqueness_alone_used"] is False
    assert result["analysis"]["coverage"]["direction_coverage"] == "BIDIRECTIONAL"
    assert result["analysis"]["conclusions"]["valid_reverse_samples"] >= 10


def test_motion_ledger_rejects_duplicate_transaction_identity():
    carla_module, world, ego = _fake_carla_env()
    step = build_default_reverse_calibration_protocol().steps[1]
    permit = _permit_factory(
        request_id="req-dup",
        intent_id="intent-dup",
        maneuver_id="maneuver-dup",
        step_id=step.step_id,
    )
    result = ex.execute_reverse_calibration_motion(
        permit=permit,
        world=world,
        ego=ego,
        carla_module=carla_module,
        step=step,
        step_index=1,
        run_id="run-dup",
        session_id="test-session",
        calibration_id_prefix="run-dup:cal",
        operator_channel=lambda: False,
        collision_events=[],
        collision_baseline_count=0,
        now_utc=lambda: FRESH_CAPTURED,
    )
    transaction = {
        "request_id": "req-dup",
        "intent_id": "intent-dup",
        "session_id": "test-session",
        "maneuver_id": "maneuver-dup",
        "status": "completed",
        "handler_started": True,
        "handler_finished": True,
        "handler_error": None,
        "authorization_path": ex.SIMULATION_AUTHORIZATION_PATH,
        "runtime_mode": "simulation_development",
        "simulation_development": True,
        "production_evidence_allowed": False,
        "vehicle": result,
    }
    samples, _ = rc.reverse_evidence_from_transactions(
        [transaction],
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
        simulation_run_id="run-dup",
    )
    ledger = ex.build_motion_ledger([transaction, transaction], samples)
    assert ledger["verified_independent_motions"] == 1
    assert ledger["rows"][1]["duplicate_request_id"] is True
    assert ledger["rows"][1]["verified_independent_motion"] is False


def _load_script_module():
    path = (
        Path(__file__).resolve().parents[2]
        / "scripts"
        / "cap_sim_loop_11_wp1_reverse_calibration.py"
    )
    name = "cap_sim_loop_11_script_fixture"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def test_analyze_only_reproduces_qualification_from_saved_transactions(tmp_path):
    script = _load_script_module()
    protocol, transactions = _run_fake_gateway_transactions()
    evidence_dir = tmp_path / "evidence"
    evidence_dir.mkdir()
    (evidence_dir / "raw_transactions.json").write_text(
        json.dumps(transactions, indent=1), encoding="utf-8"
    )
    (evidence_dir / "run_meta.json").write_text(
        json.dumps(
            {
                "run_id": "fake-run-1",
                "finished_utc": FRESH_CAPTURED,
                "protocol": protocol.to_metadata(),
            },
            indent=1,
        ),
        encoding="utf-8",
    )
    output_dir = tmp_path / "reproduced"
    code = script.main(
        [
            "--analyze-only",
            str(evidence_dir),
            "--output-dir",
            str(output_dir),
        ]
    )
    assert code == 0
    qualification = json.loads(
        (output_dir / "reverse_qualification.json").read_text(encoding="utf-8")
    )
    assert qualification["status"] == rq.REVERSE_QUALIFIED
    ledger = json.loads(
        (output_dir / "motion_ledger.json").read_text(encoding="utf-8")
    )
    assert ledger["ledger_supports_all_verified_samples"] is True


def test_fresh_output_refuses_existing_evidence_root(tmp_path):
    script = _load_script_module()
    existing = tmp_path / "existing_run"
    existing.mkdir()
    (existing / "run_summary.json").write_text("{}", encoding="utf-8")
    with pytest.raises(RuntimeError):
        script._prepare_fresh_output(existing)
