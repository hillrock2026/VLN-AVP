"""WP4-A2-2: controlled calibration-only start-pose integration (offline).

No CARLA connection, Kernel Session/Permit/HMAC, teleportation or motion is
created.  Production orchestration functions are driven with typed fixtures
and explicit fake observation/plan/execution callables.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import calibration_start_pose as cal_start
from vln.carla.parking_verdict import PARKING_FOOTPRINT

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "wp4a2_cap08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)
_ALIGN_COUNTER = iter(range(1, 10000))


@pytest.fixture
def align03():
    with CAP08._load_align(f"wp4a2_align_{next(_ALIGN_COUNTER)}") as module:
        yield module


FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"


class _FakeLocation:
    def __init__(self, x=0.0, y=0.0, z=5.8):
        self.x, self.y, self.z = x, y, z


class _FakeRotation:
    def __init__(self, yaw=0.0):
        self.yaw, self.pitch, self.roll = yaw, 0.0, 0.0


class _FakeTransform:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.location = _FakeLocation(x, y)
        self.rotation = _FakeRotation(yaw)


class _FakeVelocity:
    x = 0.0
    y = 0.0


class _FakeMap:
    name = MAP_NAME


class _FakeWorld:
    def __init__(self):
        self.frame = 100

    def get_map(self):
        return _FakeMap()

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame)


class _FakeEgo:
    def __init__(self, x=0.0, y=0.0, yaw_deg=0.0):
        self.type_id = VEHICLE_ID
        self.id = 7
        self.transform = _FakeTransform(x, y, yaw_deg)
        self.frame = 100

    def get_transform(self):
        return self.transform

    def get_velocity(self):
        return _FakeVelocity()

    def place(self, x, y, yaw_rad):
        self.transform.location.x = float(x)
        self.transform.location.y = float(y)
        self.transform.rotation.yaw = math.degrees(float(yaw_rad))


class _FakeSession:
    def __init__(self):
        self.world = _FakeWorld()
        self.actors = []

    def sim_time(self):
        return 10.0


def _request(x=-3.0, y=-16.19, yaw_rad=math.radians(-90.0), request_id="cal-req-1"):
    return cal_start.CalibrationStartPoseRequest(
        request_id=request_id,
        pose=(x, y, yaw_rad),
    )


def _observation(
    request,
    *,
    x=-3.0,
    y=-16.19,
    yaw_rad=math.radians(-90.0),
    frame=120,
    captured_at=None,
    vehicle_id=VEHICLE_ID,
    map_name=MAP_NAME,
    obstacles=FAR_OBSTACLES,
    dynamic_records=None,
    scene_status="COMPLETE",
    frame_consistency="COMPLETE",
    map_identity_status="COMPLETE",
    obstacle_source_status="PROVIDED",
    dynamic_status="COMPLETE",
    dynamic_errors=(),
    scene_errors=(),
    phase="post_staging",
    request_id=None,
):
    now = datetime.now(timezone.utc)
    captured = now if captured_at is None else captured_at
    captured_text = (
        captured.isoformat() if isinstance(captured, datetime) else str(captured)
    )
    records = (
        ({"is_ego": True, "actor_id": 7},)
        if dynamic_records is None
        else tuple(dynamic_records)
    )
    return cal_start.CalibrationSceneObservation(
        request_id=request.request_id if request_id is None else request_id,
        ego_state={
            "x": float(x),
            "y": float(y),
            "yaw_rad": float(yaw_rad),
            "speed": 0.0,
            "frame": int(frame),
            "sim_time": 10.0,
        },
        scene_snapshot_id=f"snap-{frame}",
        scene_frame=int(frame),
        scene_captured_at_utc=captured_text,
        scene_status=scene_status,
        scene_frame_consistency=frame_consistency,
        scene_map_identity_status=map_identity_status,
        scene_map_name=map_name,
        scene_errors=tuple(scene_errors),
        vehicle_id=vehicle_id,
        vehicle_configuration_hash="cfg-hash-wp4a2",
        obstacle_points=tuple(obstacles),
        obstacle_source_status=obstacle_source_status,
        dynamic_actor_geometry=records,
        dynamic_actor_geometry_errors=tuple(dynamic_errors),
        dynamic_occupancy_frame=int(frame),
        dynamic_occupancy_captured_at_utc=captured_text,
        dynamic_occupancy_status=dynamic_status,
        source="offline_test_fixture",
        phase=phase,
    )


def _target():
    return SimpleNamespace(
        task_id="cap07b-03",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        entry_node_id="park_entry",
        entry_xy=(0.0, -21.0),
        reference_xy=(-4.0, -17.19),
        reference_heading_rad=math.radians(-90.0),
        standoff_m=0.55,
        bay_polygon=FAR_BAY,
        bay_center=(92.5, 92.5),
        footprint=PARKING_FOOTPRINT,
        region_x_min=-20.0,
        region_x_max=20.0,
        region_y_min=-30.0,
        region_y_max=10.0,
        tolerances=SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        ),
        obstacle_points=FAR_OBSTACLES,
        source="offline fixture target",
        to_metadata=lambda: {"bay_id": "bay03", "target_id": "bay03"},
    )


def _measurement():
    return SimpleNamespace(
        stability=SimpleNamespace(stable=True),
        to_metadata=lambda: {"stable": True},
    )


def _authorization():
    return SimpleNamespace(
        entry_authorization_id="entry-auth-1",
        expires_at="2099-01-01T00:00:00+00:00",
        is_active=lambda **kwargs: True,
        to_metadata=lambda: {"decision": "ALIGNMENT_AUTHORIZED"},
    )


class _AbortChannel:
    def __init__(self):
        self.called = False

    def __call__(self):
        self.called = True
        return False


def _acquisition_ok(experiment_id="wp4a2-cal-exp-1"):
    return {
        "ok": True,
        "skipped": False,
        "evidence": SimpleNamespace(sample_count=300),
        "meta": {"population_scope": "calibration_only"},
        "validity": None,
        "record": {
            "schema": "vln.carla.steering_evidence_acquisition.v1",
            "status": "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID",
            "ok": True,
            "calibration_executed": True,
            "execution_ok": True,
            "vehicle_stop_verified": True,
            "experiment_id": experiment_id,
            "reasons": [],
            "execution": {
                "ok": True,
                "stop_verified": True,
                "vehicle_stopped": True,
                "status": "EXECUTED",
            },
            "calibration_qualification": {
                "ok": True,
                "provenance_ok": True,
                "target_demand_covered": True,
                "reasons": [],
                "population_scope": "calibration_only",
                "calibration_experiment_ids": [experiment_id],
            },
            "post_calibration": {
                "evidence": {
                    "captured_at": datetime.now(timezone.utc).isoformat(),
                    "sample_count": 300,
                    "high_command_sample_count": 300,
                },
                "validity": {"live_eligible": True},
            },
            "calibration_qualification_reasons": [],
        },
    }


def _run_helper(
    align03,
    monkeypatch,
    tmp_path,
    *,
    request,
    pre_observation,
    post_observation,
    post_calibration_observation=None,
    continuation=None,
    plan_result=None,
    execution_result=None,
    acquisition=None,
    authorization=None,
):
    session = _FakeSession()
    ego = _FakeEgo(-1.0, -10.0, 0.0)
    target = _target()
    binding = SimpleNamespace(bay_id="bay03", slot_node_id="park_slot")
    collision_events = []
    target_for_capture = {"calls": []}

    def fake_capture(*, session, ego, target, request, run_id, phase):
        target_for_capture["calls"].append(phase)
        if phase == "pre_staging":
            obs = pre_observation
        elif phase == "post_staging":
            obs = post_observation
        elif phase == "post_calibration":
            obs = post_calibration_observation
            if obs is None:
                from dataclasses import replace as _replace

                stamp = datetime.now(timezone.utc).isoformat()
                obs = _replace(
                    post_observation,
                    phase="post_calibration",
                    scene_captured_at_utc=stamp,
                    dynamic_occupancy_captured_at_utc=stamp,
                )
        else:
            obs = post_observation
        if isinstance(obs, Exception):
            raise obs
        if phase in ("post_staging", "post_calibration"):
            from dataclasses import replace as _replace

            try:
                stamp = datetime.fromisoformat(
                    obs.scene_captured_at_utc.replace("Z", "+00:00")
                )
            except ValueError:
                stamp = None
            if (
                stamp is not None
                and abs(
                    (datetime.now(timezone.utc) - stamp).total_seconds()
                )
                < 60.0
            ):
                fresh = datetime.now(timezone.utc).isoformat()
                obs = _replace(
                    obs,
                    scene_captured_at_utc=fresh,
                    dynamic_occupancy_captured_at_utc=fresh,
                )
        return obs, {"status": "PROVIDED", "points": list(obs.obstacle_points)}

    def fake_plan(**kwargs):
        if plan_result is not None:
            return plan_result
        return SimpleNamespace(
            ok=True,
            reasons=(),
            selected=SimpleNamespace(maneuver=SimpleNamespace(maneuver_id="m")),
            to_metadata=lambda: {"status": "REPOSITION_FEASIBLE", "ok": True},
        )

    execution_calls = []

    def fake_execute(**kwargs):
        execution_calls.append(kwargs)
        if execution_result is not None:
            result = execution_result
        else:
            result = {
                "ok": True,
                "reason": None,
                "state": {"x": request.x_m, "y": request.y_m, "speed": 0.0},
                "total_moved_m": 1.0,
                "record": {"ok": True},
            }
            ego.place(request.x_m, request.y_m, request.yaw_rad)
            session.world.frame = int(
                getattr(post_observation, "scene_frame", session.world.frame + 1)
            )
        return result

    acquisition_calls = []

    def fake_acquisition(**kwargs):
        acquisition_calls.append(kwargs)
        if acquisition is not None:
            return acquisition
        return _acquisition_ok()

    monkeypatch.setattr(align03, "_capture_calibration_scene_observation", fake_capture)
    monkeypatch.setattr(cal_start, "plan_calibration_staging", fake_plan)
    monkeypatch.setattr(align03, "execute_reposition_plan", fake_execute)
    monkeypatch.setattr(align03, "_ensure_steering_evidence_for_entry", fake_acquisition)
    post_reference = (
        post_calibration_observation
        if post_calibration_observation is not None
        else post_observation
    )
    post_frame = getattr(post_reference, "scene_frame", session.world.frame)
    if type(post_frame) is not int:
        post_frame = session.world.frame
    monkeypatch.setattr(
        align03,
        "_post_calibration_alignment_state",
        lambda **kwargs: (
            _measurement(),
            {
                "x": request.x_m,
                "y": request.y_m,
                "speed": 0.0,
                "yaw_rad": request.yaw_rad,
                "yaw_deg": math.degrees(request.yaw_rad),
                "frame": post_frame,
            },
            [],
            None,
        ),
    )
    monkeypatch.setattr(
        align03,
        "verify_alignment",
        lambda *a, **k: SimpleNamespace(
            stage="ALIGNMENT_PENDING",
            completed=False,
            reasons=(),
            to_metadata=lambda: {"stage": "ALIGNMENT_PENDING"},
        ),
    )
    monkeypatch.setattr(
        align03,
        "make_alignment_handler",
        lambda **kwargs: (lambda permit: {}),
    )
    monkeypatch.setattr(
        align03,
        "_validate_operator_abort_channel",
        lambda channel: {
            "available": channel is not None,
            "abort_requested": False,
            "reason": None if channel is not None else "operator_abort_channel_missing",
        },
        raising=False,
    )
    base = {
        "schema": "vln.cap07b03.result.v1",
        "task_id": "cap07b-03",
        "entry_executed": False,
        "parking_executed": False,
    }
    out_dir = tmp_path / "align"
    out_dir.mkdir(parents=True)
    code = align03._run_calibration_start_pose_only(
        session=session,
        ego=ego,
        target=target,
        binding=binding,
        request=request,
        authorization=authorization or _authorization(),
        out_dir=out_dir,
        base=base,
        host_client=SimpleNamespace(name="host"),
        bridge=SimpleNamespace(name="bridge"),
        collision_events=collision_events,
        operator_abort=_AbortChannel(),
        alignment_handler=lambda permit: {},
        ensure_kernel_runtime=lambda: None,
        continuation=continuation,
    )
    result_path = out_dir / "result.json"
    result = (
        json.loads(result_path.read_text(encoding="utf-8"))
        if result_path.is_file()
        else {}
    )
    return SimpleNamespace(
        code=code,
        result=result,
        base=base,
        calls=target_for_capture["calls"],
        execution_calls=execution_calls,
        acquisition_calls=acquisition_calls,
        out_dir=out_dir,
        continuation=continuation,
        session=session,
        ego=ego,
    )


# ---------------------------------------------------------------------------
# Request / independent start pose
# ---------------------------------------------------------------------------


def test_calibration_start_pose_request_is_typed_and_independent_of_reference():
    request = cal_start.parse_calibration_start_pose_request(
        {
            "schema": cal_start.CALIBRATION_START_POSE_SCHEMA,
            "request_id": "req-independent",
            "target_pose": {"x_m": -3.0, "y_m": -16.19, "yaw_deg": -90.0},
            "expected_vehicle_id": VEHICLE_ID,
            "expected_map_name": MAP_NAME,
        }
    )
    assert request.pose == pytest.approx((-3.0, -16.19, -math.pi / 2.0))
    target = _target()
    assert target.reference_xy == (-4.0, -17.19)
    observation = _observation(request, phase="post_staging")
    staged_target = cal_start.with_calibration_scene_target(
        target,
        request=request,
        observation=observation,
        phase_label="test",
    )
    assert staged_target.reference_xy == (-3.0, -16.19)
    assert staged_target.reference_heading_rad == pytest.approx(-math.pi / 2.0)
    assert staged_target.bay_polygon == target.bay_polygon
    assert staged_target.tolerances is target.tolerances
    assert target.reference_xy == (-4.0, -17.19)


def test_calibration_target_adaptation_keeps_real_alignment_target_type():
    from vln.carla.alignment_scene import bay03_alignment_target
    from vln.parking.alignment import AlignmentTarget

    request = _request(x=-4.05, y=-14.5, yaw_rad=math.radians(-90.0))
    observation = _observation(request, phase="post_staging")
    target = bay03_alignment_target(
        task_id="wp4a2-real-target",
        obstacle_points=tuple(FAR_OBSTACLES),
    )
    assert request.y_m > target.region_y_max
    staged = cal_start.with_calibration_scene_target(
        target,
        request=request,
        observation=observation,
        phase_label="post_staging",
    )
    assert isinstance(staged, AlignmentTarget)
    assert staged.reference_xy == (-4.05, -14.5)
    assert staged.region_y_max >= request.y_m
    assert staged.bay_polygon == target.bay_polygon
    assert staged.tolerances == target.tolerances


def test_missing_or_invalid_calibration_start_pose_fails_closed(tmp_path):
    with pytest.raises(cal_start.CalibrationStartPoseError):
        cal_start.parse_calibration_start_pose_request({"request_id": "x"})
    with pytest.raises(cal_start.CalibrationStartPoseError):
        cal_start.load_calibration_start_pose_request(tmp_path / "missing.json")
    bad = tmp_path / "bad.json"
    bad.write_text("{not-json", encoding="utf-8")
    with pytest.raises(cal_start.CalibrationStartPoseError):
        cal_start.load_calibration_start_pose_request(bad)


def test_align_cli_allows_calibration_start_pose_for_continuous_session():
    source = (
        REPO_ROOT / "scripts" / "carla_cap07b03_align.py"
    ).read_text(encoding="utf-8")
    assert "--calibration-start-pose-request requires" not in source
    assert "continuation is not None" in source
    assert "calibration_reobservation_post_calibration.json" in source


def test_align_cli_missing_request_file_fails_closed(align03, tmp_path):
    out_dir = tmp_path / "out"
    code = align03.main(
        [
            "--output-dir",
            str(out_dir),
            "--stop-after-calibration",
            "--calibration-start-pose-request",
            str(tmp_path / "missing.json"),
        ]
    )
    assert code == 3
    result = json.loads((out_dir / "result.json").read_text(encoding="utf-8"))
    assert result["status"] == "SAFE_STOP"
    assert "calibration_start_pose_request_invalid" in result["error"]


# ---------------------------------------------------------------------------
# Safe staging / observation / dynamic occupancy
# ---------------------------------------------------------------------------


def test_unsafe_staging_route_is_rejected_by_production_planner():
    request = _request(x=5.0, y=0.0, yaw_rad=0.0)
    observation = _observation(
        request,
        x=5.0,
        y=0.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        # Dense obstacle points directly over the staging footprint.
        obstacles=((5.0, 0.0), (5.1, 0.0), (5.0, 0.1), (4.9, 0.0)),
    )
    plan = cal_start.plan_calibration_staging(
        current_pose=(0.0, 0.0, 0.0),
        request=request,
        target=_target(),
        observation=observation,
    )
    assert plan.ok is False
    assert plan.reasons


def test_calibration_staging_forward_bootstrap_reaches_a_feasible_plan():
    request = _request(x=-3.0734, y=-15.1693, yaw_rad=math.radians(-89.7109))
    observation = _observation(
        request,
        x=-4.0633,
        y=-17.1743,
        yaw_rad=math.radians(-89.7109),
        frame=100,
        phase="pre_staging",
    )
    plan = cal_start.plan_calibration_staging(
        current_pose=(-4.0633, -17.1743, math.radians(-89.7109)),
        request=request,
        target=_target(),
        observation=observation,
    )
    assert plan.ok is True, plan.reasons
    selected = plan.selected
    assert selected is not None
    telemetry = selected.telemetry
    # No forward envelope exists yet: the staging bootstrap is visible and
    # never reported as measured support.
    assert telemetry.get("forward_support_envelope_deg") is None
    assert telemetry["forward_steer_status"] == "UNMEASURED_BOOTSTRAP"
    assert telemetry["forward_steer_status"] != "MEASURED_AND_SUPPORTED"
    assert any(
        direction == "FORWARD"
        for direction in selected.maneuver.directions
    )
    assert selected.required_steer_deg is not None
    assert selected.required_steer_deg > 0.0


def test_post_staging_missing_or_stale_observation_is_rejected():
    request = _request()
    staging_time = datetime.now(timezone.utc) - timedelta(seconds=10)
    valid, reasons = cal_start.validate_calibration_scene_observation(
        None,
        request=request,
        staging_final_frame=110,
        staging_completed_at_utc=staging_time.isoformat(),
        expected_vehicle_id=VEHICLE_ID,
        expected_map_name=MAP_NAME,
    )
    assert not valid
    assert "calibration_observation_missing_or_invalid" in reasons

    stale_time = datetime.now(timezone.utc) - timedelta(seconds=4000)
    stale = _observation(request, captured_at=stale_time)
    valid, reasons = cal_start.validate_calibration_scene_observation(
        stale,
        request=request,
        staging_final_frame=110,
        staging_completed_at_utc=staging_time.isoformat(),
        expected_vehicle_id=VEHICLE_ID,
        expected_map_name=MAP_NAME,
    )
    assert not valid
    assert any("stale" in reason for reason in reasons)

    wrong_vehicle = _observation(request, vehicle_id="vehicle.other")
    valid, reasons = cal_start.validate_calibration_scene_observation(
        wrong_vehicle,
        request=request,
        staging_final_frame=110,
        staging_completed_at_utc=staging_time.isoformat(),
        expected_vehicle_id=VEHICLE_ID,
        expected_map_name=MAP_NAME,
    )
    assert not valid
    assert any("vehicle_identity_mismatch" in reason for reason in reasons)

    incomplete_scene = _observation(request, scene_status="PARTIAL")
    valid, reasons = cal_start.validate_calibration_scene_observation(
        incomplete_scene,
        request=request,
        staging_final_frame=110,
        staging_completed_at_utc=staging_time.isoformat(),
        expected_vehicle_id=VEHICLE_ID,
        expected_map_name=MAP_NAME,
    )
    assert not valid
    assert any("scene_capture_not_complete" in reason for reason in reasons)


def test_dynamic_occupancy_conflict_is_rejected():
    request = _request()
    observation = _observation(
        request,
        dynamic_records=(
            {"is_ego": True, "actor_id": 7},
            {
                "is_ego": False,
                "actor_id": 99,
                "type_id": "vehicle.other",
                "role_name": "",
                "kind": "vehicle",
                "geometry_complete": True,
                "identity_complete": True,
                "ground_footprint_xy_m": [
                    [-3.2, -18.2],
                    [-2.8, -18.2],
                    [-2.8, -17.8],
                    [-3.2, -17.8],
                ],
                "frame": 120,
                "captured_at_utc": observation_time_iso(),
            },
        ),
    )
    # Candidate schedule poses traverse y=-16.19..-17.98 near the actor.
    from vln.carla import steering_calibration as sc

    q = sc.qualify_calibration_trajectory(
        current_state={
            "x": -3.0,
            "y": -16.19,
            "yaw_rad": math.radians(-90.0),
            "speed": 0.0,
        },
        target=_target(),
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=1800.0,
        speed_cap_mps=0.12,
        experiment_id="wp4a2-dyn",
    )
    assert q.ok, q.reasons
    ok, report = cal_start.check_calibration_dynamic_occupancy(
        observation,
        q.candidate,
        footprint=PARKING_FOOTPRINT,
        required_clearance_m=0.20,
    )
    assert not ok
    assert report["status"] in ("CONFLICT", "UNKNOWN")
    assert report["reasons"]


def observation_time_iso():
    return datetime.now(timezone.utc).isoformat()


def test_historical_alternative_pose_is_not_automatically_qualified():
    # The request alone carries no qualification/evidence claim.
    request = _request(x=-3.0, y=-16.19, yaw_rad=math.radians(-90.0))
    assert "qualified" not in json.dumps(request.to_metadata()).lower()
    assert cal_start.CALIBRATION_STAGING_MAX_DISTANCE_M == 15.0
    with pytest.raises(cal_start.CalibrationStartPoseError):
        cal_start.plan_calibration_staging(
            current_pose=(-3.0, -16.19, math.radians(-90.0)),
            request=request,
            target=_target(),
            observation=_observation(request, obstacles=()),
        )


# ---------------------------------------------------------------------------
# Integration orchestration (offline fakes, no Kernel authorization bypass)
# ---------------------------------------------------------------------------


def test_calibration_speed_hold_avoids_bang_bang_speed_dips(align03):
    from vln.carla.alignment_control import AlignmentCommand

    driving = AlignmentCommand(
        steer=0.0,
        throttle=0.4,
        brake=0.0,
        reverse=False,
        done=False,
        done_reason="driving",
        heading_error_deg=0.0,
        longitudinal_error_m=0.0,
    )
    held = align03._calibration_speed_hold_command(
        driving, speed_mps=0.115, speed_cap_mps=0.12
    )
    assert held.throttle == 0.0 and held.brake == 0.0
    low = align03._calibration_speed_hold_command(
        driving, speed_mps=0.08, speed_cap_mps=0.12
    )
    assert low.throttle == 0.4 and low.brake == 0.0
    braking = replace(driving, throttle=0.0, brake=0.25)
    high = align03._calibration_speed_hold_command(
        braking, speed_mps=0.145, speed_cap_mps=0.12
    )
    assert high.throttle == 0.0
    assert 0.0 < high.brake <= 0.25


def test_calibration_start_pose_success_is_calibration_only(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(
        request,
        x=-1.0,
        y=-10.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        obstacles=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )
    post = _observation(
        request,
        frame=121,
        phase="post_staging",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
    )
    assert run.code == 0, run.result
    assert run.calls == ["pre_staging", "post_staging"]
    assert len(run.execution_calls) == 1
    assert run.execution_calls[0]["plan"] is not None
    assert len(run.acquisition_calls) == 1
    kw = run.acquisition_calls[0]
    # Existing Kernel authorization path/host/bridge are passed unchanged.
    assert kw["host_client"].name == "host"
    assert kw["bridge"].name == "bridge"
    assert kw["authorization"] is not None
    assert kw["dynamic_obstacle_constraint"] is not None
    assert kw["dynamic_obstacle_observation"].request_id == post.request_id
    assert kw["dynamic_obstacle_observation"].phase == "post_staging"
    # Fresh post-staging obstacle points (not the pre-staging fixture).
    assert kw["target"].obstacle_points == post.obstacle_points
    # Production Entry steering demand is measured on the original Entry
    # target geometry, not the conservative live-grid corner points.
    assert kw["target_demand_target"] is not None
    assert kw["target_demand_target"].obstacle_points != post.obstacle_points
    assert run.result["status"] == "CALIBRATION_COMPLETE"
    assert run.result["decision"] == "CALIBRATION_COMPLETE"
    assert run.result["terminal_state"] == "CALIBRATION_COMPLETE"
    assert run.result["entry_executed"] is False
    assert run.result["parking_completed"] is False
    assert run.result["calibration_only_start_pose"]["enabled"] is True
    artifact = json.loads(
        (run.out_dir / "steering_calibration_evidence.json").read_text(
            encoding="utf-8"
        )
    )
    assert artifact["entry_executed"] is False
    assert artifact["parking_completed"] is False
    assert artifact["alignment_completed"] is False


def test_calibration_start_pose_continuous_returns_live_continuation(
    align03, monkeypatch, tmp_path
):
    request = _request()
    pre = _observation(
        request,
        x=-1.0,
        y=-10.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        obstacles=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )
    post = _observation(
        request,
        frame=121,
        phase="post_staging",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    continuation = {}
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        continuation=continuation,
    )
    assert run.code == 0, continuation
    assert run.calls == ["pre_staging", "post_staging", "post_calibration"]
    assert run.result == {}
    assert continuation["ok"] is True
    assert continuation["calibration_executed"] is True
    assert continuation["acquisition"]["evidence"] is not None
    assert continuation["acquisition"]["meta"]["population_scope"] == (
        "calibration_only"
    )
    assert continuation["post_state"]["x"] == pytest.approx(request.x_m)
    assert continuation["post_state"]["y"] == pytest.approx(request.y_m)
    assert continuation["post_state"]["frame"] == post.scene_frame
    assert run.ego.get_transform().location.x == pytest.approx(request.x_m)
    assert run.ego.type_id == VEHICLE_ID
    kw = run.acquisition_calls[0]
    assert kw["host_client"].name == "host"
    assert kw["bridge"].name == "bridge"
    assert kw["authorization"] is not None
    assert (
        run.out_dir / "steering_calibration.json"
    ).is_file()
    assert not (
        run.out_dir / "steering_calibration_evidence.json"
    ).exists()
    assert (
        run.out_dir / "calibration_reobservation_post_calibration.json"
    ).is_file()
    assert "calibration_only_start_pose" not in run.base
    assert run.base["calibration_start_pose_continuous"][
        "continuous_after_calibration"
    ] is True


def test_post_calibration_dynamic_actor_change_requires_revalidation(
    align03, monkeypatch, tmp_path
):
    request = _request()
    pre = _observation(
        request,
        x=-1.0,
        y=-10.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        obstacles=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )
    post = _observation(
        request,
        frame=121,
        phase="post_staging",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    changed = _observation(
        request,
        frame=121,
        phase="post_calibration",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
        dynamic_records=(
            {"is_ego": True, "actor_id": 7},
            {
                "is_ego": False,
                "actor_id": 99,
                "type_id": "vehicle.other",
                "role_name": "",
                "kind": "vehicle",
                "geometry_complete": True,
                "identity_complete": True,
                "ground_footprint_xy_m": [
                    [-3.2, -18.2],
                    [-2.8, -18.2],
                    [-2.8, -17.8],
                    [-3.2, -17.8],
                ],
                "frame": 121,
                "captured_at_utc": observation_time_iso(),
            },
        ),
    )
    continuation = {}
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        post_calibration_observation=changed,
        continuation=continuation,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_post_occupancy_revalidation_required" in run.result["error"]
    assert continuation == {}
    assert len(run.acquisition_calls) == 1


def test_post_calibration_observation_missing_fails_closed(
    align03, monkeypatch, tmp_path
):
    request = _request()
    pre = _observation(
        request,
        x=-1.0,
        y=-10.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        obstacles=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )
    post = _observation(
        request,
        frame=121,
        phase="post_staging",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    continuation = {}
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        post_calibration_observation=RuntimeError("capture_failed"),
        continuation=continuation,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_post_calibration_reobservation_invalid" in (
        run.result["error"]
    )
    assert continuation == {}


def test_post_calibration_observation_pose_mismatch_fails_closed(
    align03, monkeypatch, tmp_path
):
    request = _request()
    pre = _observation(
        request,
        x=-1.0,
        y=-10.0,
        yaw_rad=0.0,
        frame=100,
        phase="pre_staging",
        obstacles=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )
    post = _observation(
        request,
        frame=121,
        phase="post_staging",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    newer = _observation(
        request,
        frame=122,
        phase="post_calibration",
        obstacles=((110.0, 110.0), (111.0, 110.0), (110.0, 111.0)),
    )
    continuation = {}
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        post_calibration_observation=newer,
        continuation=continuation,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_post_calibration_state_changed_before_entry_feasibility" in (
        run.result["error"]
    )
    assert continuation == {}


def test_entry_feasibility_expired_evidence_fails_closed(align03, tmp_path):
    from vln.carla.alignment_scene import bay03_alignment_target
    from vln.carla.entry_reachability import ClosedLoopEvidence

    session = _FakeSession()
    ego = _FakeEgo()
    captured = (datetime.now(timezone.utc) - timedelta(seconds=3700)).isoformat()
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("fixture-transactions",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle=VEHICLE_ID,
        map_name=MAP_NAME,
        speed_range_mps=(0.1, 0.15),
        sample_count=300,
        high_command_sample_count=300,
        response_ratio_low=0.79,
        response_ratio_median=0.85,
        response_ratio_high=0.95,
        max_observed_command=0.9,
        notes="expired evidence fixture",
        scope_notes="offline",
        captured_at=captured,
        source_episode_id="expired-run",
        source_telemetry_ref="fixture-transactions",
        measurement_method="fixture",
        support_envelope_deg=31.995,
    )
    target = bay03_alignment_target(
        task_id="wp4-a5-expired", obstacle_points=((100.0, 100.0),)
    )
    feasibility, meta = align03._evaluate_entry_feasibility_live(
        target=target,
        pose=(-4.0, -17.0, math.radians(-90.0)),
        out_dir=tmp_path,
        session=session,
        ego=ego,
        bridge=None,
        precomputed_evidence=evidence,
        precomputed_meta={"population_scope": "calibration_only"},
    )
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status in ("INVALID", "EXPIRED")
    assert meta["population_scope"] == "calibration_only"


def test_staging_route_infeasible_safe_stops_without_motion(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging")
    post = _observation(request, frame=121, phase="post_staging")
    failed_plan = SimpleNamespace(
        ok=False,
        reasons=("obstacle_clearance:0.0<0.2",),
        selected=None,
        to_metadata=lambda: {"ok": False, "reasons": ["obstacle_clearance:0.0<0.2"]},
    )
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        plan_result=failed_plan,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_staging_route_infeasible" in run.result["error"]
    assert run.execution_calls == []
    assert run.acquisition_calls == []


def test_staging_execution_failure_safe_stops_without_calibration(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging")
    post = _observation(request, frame=121, phase="post_staging")
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        execution_result={
            "ok": False,
            "reason": "path_acquisition_preflight_failed",
            "rotation": None,
            "state": {"x": -1.0, "y": -10.0, "speed": 0.0},
        },
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_staging_execution_failed" in run.result["error"]
    assert run.acquisition_calls == []


def test_post_staging_observation_missing_safe_stops(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging")
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=RuntimeError("capture_failed"),
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_post_staging_reobservation_invalid" in run.result["error"]
    assert run.acquisition_calls == []


def test_post_staging_observation_stale_safe_stops(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging")
    stale = _observation(
        request,
        frame=121,
        captured_at=datetime.now(timezone.utc) - timedelta(seconds=4000),
        phase="post_staging",
    )
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=stale,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_post_staging_reobservation_invalid" in run.result["error"]
    assert run.acquisition_calls == []


def test_failed_calibration_qualification_safe_stops(align03, monkeypatch, tmp_path):
    request = _request()
    pre = _observation(request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging")
    post = _observation(request, frame=121, phase="post_staging")
    failed = {
        "ok": False,
        "skipped": False,
        "evidence": None,
        "meta": {},
        "validity": None,
        "record": {
            "schema": "vln.carla.steering_evidence_acquisition.v1",
            "status": "SAFE_STOP",
            "ok": False,
            "reasons": ["calibration_trajectory_not_qualified"],
        },
    }
    run = _run_helper(
        align03,
        monkeypatch,
        tmp_path,
        request=request,
        pre_observation=pre,
        post_observation=post,
        acquisition=failed,
    )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "steering_calibration_evidence_unavailable" in run.result["error"]
    assert run.result["entry_executed"] is False
    assert run.result["parking_completed"] is False


def test_live_parking_cli_propagates_calibration_start_pose_request():
    source = (
        REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
    ).read_text(encoding="utf-8")
    assert "--calibration-start-pose-request" in source
    assert "calibration_start_pose_request=(" in source
    assert '"--calibration-start-pose-request",' in source


def test_calibration_start_pose_module_does_not_create_kernel_auth():
    source = (
        REPO_ROOT / "src" / "vln" / "carla" / "calibration_start_pose.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "CarlaExecutionBridge",
        "HostClient",
        "register_permit",
        "hmac",
        "VLN_KERNEL_AUTHORIZATION_KEY",
    ):
        assert forbidden not in source
