"""CAP-18.03-08-01: standard production paired steering telemetry.

All tests are offline. Fake CARLA objects exercise the same recorder contract
the production loops now call; no CARLA server, Kernel session, permit or
motion is created. The 45 degree rejection test uses the unchanged production
steering model.
"""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_response_analysis as analysis
from vln.carla import steering_telemetry as telemetry
from vln.carla.entry_reachability import (
    curvature_summary,
    evaluate_entry_reachability,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)


REPO_ROOT = Path(__file__).resolve().parents[2]


class _Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Rotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = float(pitch), float(yaw), float(roll)


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Transform:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
        self.location = _Location(x, y, z)
        self.rotation = _Rotation(pitch, yaw, roll)


class _Control:
    def __init__(self, **kwargs):
        self.throttle = 0.0
        self.steer = 0.0
        self.brake = 0.0
        self.reverse = False
        self.hand_brake = False
        self.manual_gear_shift = False
        self.gear = 0
        self.__dict__.update(kwargs)


class _WheelLocation:
    Front_Wheel = 0
    Back_Wheel = 1
    FL_Wheel = 0
    FR_Wheel = 1
    values = {
        0: SimpleNamespace(name="Front_Wheel"),
        1: SimpleNamespace(name="Back_Wheel"),
    }


def _carla_module():
    return SimpleNamespace(
        VehicleWheelLocation=_WheelLocation,
        __version__="0.10.0-test",
    )


class _ActorSnapshot:
    def __init__(self, transform, velocity):
        self._transform = transform
        self._velocity = velocity

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return self._velocity

    def get_angular_velocity(self):
        return _Vector(0.0, 0.0, 0.0)

    def get_acceleration(self):
        return _Vector(0.0, 0.0, 0.0)


class _Snapshot:
    def __init__(self, frame, elapsed, actors):
        self.frame = frame
        self.timestamp = SimpleNamespace(elapsed_seconds=elapsed)
        self._actors = actors

    def find(self, actor_id):
        return self._actors.get(actor_id)


class _World:
    def __init__(self, ego):
        self.frame = 100
        self.elapsed = 1.0
        self.yaw = 0.0
        self.ego = ego
        self.map = SimpleNamespace(name="Carla/Maps/TestMap")
        self.settings = SimpleNamespace(
            synchronous_mode=True,
            no_rendering_mode=False,
            fixed_delta_seconds=0.05,
            substepping=False,
            max_substeps=0,
        )

    def advance(self, *, frames=1, delta=0.05, yaw_delta=2.0):
        self.frame += frames
        self.elapsed += delta
        self.yaw += yaw_delta

    def get_snapshot(self):
        actor = None
        if self.ego.id is not None:
            actor = _ActorSnapshot(
                _Transform(x=self.ego.x, y=self.ego.y, yaw=self.yaw),
                _Vector(x=1.0, y=0.0, z=0.0),
            )
        return _Snapshot(
            self.frame,
            self.elapsed,
            {self.ego.id: actor} if actor is not None else {},
        )

    def get_map(self):
        return self.map

    def get_settings(self):
        return self.settings


class _Ego:
    def __init__(self, *, ego_id=7, with_id=True):
        self.id = ego_id if with_id else None
        self.type_id = "vehicle.dodge.charger"
        self.attributes = {"role_name": "hero"}
        self.x = 0.0
        self.y = 0.0
        self._control = _Control()

    def apply(self, control):
        self._control = control

    def get_control(self):
        return self._control

    def get_wheel_steer_angle(self, member):
        return 0.0

    def get_physics_control(self):
        return SimpleNamespace(
            wheels=[],
            steering_curve=[],
            use_sweep_wheel_collision=False,
            mass=1000.0,
            drag_coefficient=0.3,
        )


class _Session:
    def __init__(self, world):
        self.world = world


def _pre_state(world, ego, speed=1.0):
    return {
        "snapshot_frame": world.frame,
        "sim_timestamp": world.elapsed,
        "x": ego.x,
        "y": ego.y,
        "z": 0.0,
        "yaw": world.yaw,
        "speed": speed,
    }


def _base_transaction():
    return telemetry.build_transaction_provenance(
        request_id="req-1",
        intent_id="intent-1",
        session_id="session-1",
        context_revision=3,
        stage=None,
        round_index=1,
        direction="ahead",
        run_id="run-1",
        source="test permit",
    )


def _step(ego, world, *, frame_advance=True, yaw_delta=2.0):
    pre = _pre_state(world, ego)
    record = {"step": world.frame}
    control = _Control(steer=0.5, throttle=0.4, brake=0.0, reverse=False)
    ego.apply(control)
    if frame_advance:
        world.advance(yaw_delta=yaw_delta)
    telemetry.attach_production_step(
        record,
        carla_module=_carla_module(),
        world=world,
        ego=ego,
        pre_state=pre,
        command=control,
        transaction=_base_transaction(),
        stage="approach",
        route_s=1.0,
        cross_track_m=0.01,
    )
    return record


def _transaction(records):
    return {
        "index": 1,
        "request_id": "req-1",
        "intent_id": "intent-1",
        "session_id": "session-1",
        "received_utc": "2026-12-10T00:00:00+00:00",
        "status": "completed",
        "handler_finished": True,
        "vehicle": {
            "records": records,
            "steering_telemetry": {
                "schema_version": telemetry.SCHEMA_VERSION,
                "configuration_hash": "configuration-hash",
                "missing_fields": [],
            },
        },
    }


def test_production_pre_state_maps_handler_metadata():
    mapped = telemetry.build_production_pre_state(
        {
            "snapshot_frame": 12,
            "sim_timestamp": 3.5,
            "x": 1.0,
            "y": 2.0,
            "z": 3.0,
            "yaw": 4.0,
            "speed": 0.3,
        }
    )
    assert mapped == {
        "frame": 12,
        "sim_time": 3.5,
        "x": 1.0,
        "y": 2.0,
        "z": 3.0,
        "yaw_deg": 4.0,
        "pitch": None,
        "roll": None,
        "speed": 0.3,
    }


def test_attach_production_step_produces_usable_paired_records():
    ego = _Ego()
    world = _World(ego)
    records = [
        _step(ego, world),
        _step(ego, world),
        _step(ego, world),
    ]

    assert all(record["telemetry_health"]["healthy"] for record in records)
    assert records[0]["command"]["steer"] == 0.5
    assert records[0]["transaction"]["request_id"] == "req-1"
    assert records[0]["transaction"]["stage"] == "approach"
    assert records[0]["transaction"]["captured_utc"]

    report = analysis.analyze_transactions([_transaction(records)])
    assert report["conclusions"]["status"] == "AVAILABLE"
    assert report["evidence"]["paired_records"] == 3
    assert report["evidence"]["legacy_unpaired_records"] == 0
    assert report["samples"]["usable_primary"] == 3
    assert report["evidence"]["transaction_provenance"] == {
        "records_with_transaction_block": 3,
        "transaction_identity_mismatches": 0,
        "stages": {"approach": 3},
        "note": (
            "A record's transaction block is compared with the enclosing "
            "transaction's request/intent/session identity; a mismatch is "
            "reported and flagged, never repaired."
        ),
    }
    capture = report["evidence"]["capture_provenance"]
    assert capture["status"] == "OBSERVED"
    assert capture["records_with_capture_timestamp"] == 3
    assert capture["freshness_ttl_s"] == 1800.0
    assert capture["freshness_decision"] in ("FRESH", "EXPIRED")


def test_missing_feedback_identity_fails_closed():
    ego = _Ego(with_id=False)
    world = _World(ego)
    record = _step(ego, world)

    assert record["response_state"]["ego_actor_id"] is None
    assert record["response_state"]["status"] == telemetry.STATUS_PARTIAL
    assert record["telemetry_health"]["healthy"] is False

    report = analysis.analyze_transactions([_transaction([record])])
    assert report["evidence"]["paired_records"] == 1
    assert report["samples"]["usable_primary"] == 0
    assert report["conclusions"]["status"] == "PAIRED_BUT_NOT_USABLE"


def test_non_advancing_frame_is_not_usable():
    ego = _Ego()
    world = _World(ego)
    record = _step(ego, world, frame_advance=False)

    assert record["command_interval"]["interval_sim_seconds"] == 0.0
    assert record["telemetry_health"]["healthy"] is False
    report = analysis.analyze_transactions([_transaction([record])])
    assert report["samples"]["usable_primary"] == 0
    assert (
        report["samples"]["exclusion_reason_counts"].get(
            "NON_POSITIVE_INTERVAL", 0
        )
        >= 1
    )


def test_transaction_identity_mismatch_is_flagged_not_repaired():
    ego = _Ego()
    world = _World(ego)
    record = _step(ego, world)
    record["transaction"]["request_id"] = "different-request"

    report = analysis.analyze_transactions([_transaction([record])])
    assert report["evidence"]["transaction_provenance"][
        "transaction_identity_mismatches"
    ] == 1
    sample = report["sample_records"][0]
    assert "TRANSACTION_IDENTITY_MISMATCH" in sample["flags"]
    assert sample["transaction"]["status"] == "MISMATCH"


def test_production_path_emits_no_experiment_authorization():
    ego = _Ego()
    world = _World(ego)
    record = _step(ego, world)

    assert "experiment" not in record
    assert "experiment_id" not in record["transaction"]
    assert record["telemetry_health"]["checks"]["association_valid"] is None
    # The normal recorder never requires the experimental signer.
    assert record["transaction"]["authorization_path"] == "agent_kernel_permit"


def test_production_loops_are_wired_to_the_recorder():
    source = (REPO_ROOT / "scripts" / "carla_vln_navigate.py").read_text(
        encoding="utf-8"
    )
    for stage in (
        'stage="approach"',
        'stage="entry"',
        'stage="alignment"',
        'stage="terminal_fine"',
    ):
        assert stage in source
    # One definition plus one call per production loop site.
    assert source.count("_record_step_telemetry(") >= 6
    assert 'handler_kwargs["telemetry_context"] = telemetry_context' in source
    assert "steering_telemetry.record_configuration(" in source


@pytest.mark.parametrize("demand_deg", [46.7865, 49.8821, 53.4119])
def test_unchanged_45_degree_limit_still_rejects_arc_insertion(demand_deg):
    assert math.isclose(MAX_STEER_EFF, math.radians(45.0))
    assert STEER_COMMAND_LIMIT == 0.9

    radius = WHEELBASE / math.tan(math.radians(demand_deg))
    points = []
    for index in range(121):
        s = index * 0.05
        angle = s / radius
        points.append((radius * math.sin(angle), radius * (1.0 - math.cos(angle))))
    cumulative = [0.0]
    for index in range(1, len(points)):
        cumulative.append(
            cumulative[-1]
            + math.hypot(
                points[index][0] - points[index - 1][0],
                points[index][1] - points[index - 1][1],
            )
        )
    route = SimpleNamespace(
        points=tuple(points),
        cumulative=tuple(cumulative),
        length_m=cumulative[-1],
    )
    summary = curvature_summary(points, cumulative, step_m=0.10)
    assert summary["max_abs_curvature_m1"] == pytest.approx(
        math.tan(math.radians(demand_deg)) / WHEELBASE, rel=1e-3
    )
    reachability = evaluate_entry_reachability(route)
    assert reachability.required_steer_deg == pytest.approx(
        demand_deg, abs=1e-3
    )
    assert reachability.required_steer_deg > math.degrees(MAX_STEER_EFF)
    assert reachability.physical_steering_status == "INFEASIBLE"
    assert reachability.overall_reachability == "INFEASIBLE"