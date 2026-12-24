"""CAP-18.03-08-35: Restaging-to-Entry handoff regression tests.

Offline fixtures only. No CARLA server, Kernel Session/Permit/HMAC, Taichu call
or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import reposition_safety as rs
from vln.carla.alignment_route import (
    ALIGNMENT_BUDGET_SETTLE_M,
    plan_alignment_restage_round,
    plan_endpoint_admission_violations,
)
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentMeasurement,
    AlignmentStability,
    measure_alignment,
)
from vln.parking.autonomous import (
    AutonomousParkingStage,
    TargetVerificationResult,
    authorize_entry,
)
from vln.parking.restage_lifecycle import (
    RESTAGE_LOOP_STOP,
    decide_phase_continuation,
    run_restage_phase_loop,
    validate_phase_execution,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"

_SCRIPT_DEPENDENCIES = (
    "carla_cap07b03_align",
    "carla_cap07b04_entry",
    "carla_cap07b05_refine",
    "carla_cap07b06_final_verify",
    "carla_cap08b01_planner_navigation",
    "carla_cap08c01_session_parking",
    "carla_parking_nav",
    "carla_vln_bind_target",
    "carla_vln_navigate",
)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "cap35_alignment_recovery_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)
CAP06 = _load_module(
    "cap35_restage_lifecycle_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_06_01_restage_lifecycle.py",
)
CAP23 = _load_module(
    "cap35_handoff_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_23_execution_telemetry_readiness.py",
)


@contextmanager
def _live_driver():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_cap35_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name,
            REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py",
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules[module_name] = module
        spec.loader.exec_module(module)
        yield module
    finally:
        sys.modules.pop(module_name, None)
        for name, original in saved.items():
            if original is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = original


def _fake_alignment_measurement():
    return SimpleNamespace(
        inside_allowed_region=True,
        reference_inside_bay=False,
        boundary_clearance_m=1.0,
        obstacle_clearance_m=1.0,
        lateral_error_m=0.05,
        heading_error_deg=0.1,
        longitudinal_error_m=0.2,
    )


def _fake_alignment_plan():
    return SimpleNamespace(
        phase="FORWARD_TO_STAGING",
        round_index=1,
        reverse=False,
        max_sim_seconds=1.0,
        max_distance_m=1.0,
    )


class _CommandSequence:
    def __init__(self, *, stop_after: int):
        self.calls = 0
        self.stop_after = int(stop_after)

    def __call__(self, *args, **kwargs):
        self.calls += 1
        done = self.calls >= self.stop_after
        return SimpleNamespace(
            steer=0.1,
            throttle=0.0 if done else 0.4,
            brake=1.0 if done else 0.0,
            reverse=False,
            done=done,
            done_reason="staging_reached" if done else "driving",
            to_metadata=lambda: {
                "steer": 0.1,
                "throttle": 0.0 if done else 0.4,
                "brake": 1.0 if done else 0.0,
                "reverse": False,
                "done": done,
                "done_reason": "staging_reached" if done else "driving",
            },
        )


def _run_alignment_driver(
    monkeypatch,
    name,
    *,
    stop_after=2,
    ray_hit=None,
    floor_at=None,
):
    with CAP08._load_align(name) as align03:
        session, ego = CAP08._session(
            align03, x=0.0, y=0.0, yaw_deg=0.0, dx=0.05
        )
        if ray_hit is not None:
            session.ray_hit = ray_hit
        if floor_at is not None:
            session.floor_at = floor_at
        align03.measure_alignment = (
            lambda *args, **kwargs: _fake_alignment_measurement()
        )
        align03.alignment_phase_command = _CommandSequence(
            stop_after=stop_after
        )
        result = align03._drive_alignment_phase(
            session,
            ego,
            CAP08._RelocatableTarget(),
            _fake_alignment_plan(),
            baseline_collisions=0,
            collision_events=[],
        )
    return result, ego


# --------------------------------------------------------------------------- #
# 1/2. Endpoint/target and feedback/terminal-state consistency
# --------------------------------------------------------------------------- #
def test_relocated_alignment_target_matches_measured_endpoint():
    with CAP08._load_align("cap35_relocated_target") as align03:
        target = CAP08._RelocatableTarget()
        relocated = align03._relocated_alignment_target(
            target,
            (-3.24, -15.20, math.radians(-89.7)),
            path_points=[(-3.0, -16.0)],
        )

    assert relocated.reference_xy == (-3.24, -15.20)
    assert relocated.reference_heading_rad == pytest.approx(
        math.radians(-89.7)
    )
    assert relocated.approach_terminal_xy == (-3.24, -15.20)
    assert relocated.bay_id == target.bay_id
    assert relocated.slot_node_id == target.slot_node_id
    assert relocated.footprint == target.footprint
    assert relocated.bay_polygon == target.bay_polygon
    assert relocated.tolerances == target.tolerances
    assert relocated.region_y_min == target.region_y_min
    assert relocated.region_y_max >= target.region_y_max


def test_failed_phase_returns_actual_post_phase_pose_not_pre_phase_pose(
    monkeypatch, tmp_path
):
    with CAP08._load_align("cap35_failure_handoff") as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        evidence = SimpleNamespace(
            support_envelope_deg=32.0,
            source_id="fixture",
            captured_at="2026-01-01T00:00:00+00:00",
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (evidence, {"source": "fixture"}),
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: SimpleNamespace(
                valid=True,
                live_eligible=True,
                reasons=(),
                to_metadata=lambda: {"valid": True, "live_eligible": True},
            ),
        )
        monkeypatch.setitem(
            align03.ENTRY_ROUTE_SELECTORS,
            (target.bay_id, target.slot_node_id),
            lambda **kwargs: (
                CAP08._fake_entry_route(kwargs["actual_pose"]),
                CAP08._fake_entry_audit(),
            ),
        )
        monkeypatch.setattr(
            align03,
            "find_executable_entry_staging_pose",
            lambda **kwargs: {
                "status": "EXECUTABLE_STAGING_FOUND",
                "candidates": [
                    {
                        "pose": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
                        "route_length_m": 9.0,
                        "candidate_id": "c1",
                        "required_steer_deg": 5.0,
                        "distance_from_current_m": 1.0,
                    }
                ],
            },
        )
        maneuver = CAP08._straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        monkeypatch.setattr(
            align03,
            "plan_reposition",
            lambda **kwargs: CAP08._plan(maneuver),
        )
        monkeypatch.setattr(
            align03,
            "execute_reposition_plan",
            lambda **kwargs: {
                "ok": True,
                "reason": None,
                "failure_class": None,
                "record": {},
                "attempts": [{"phase_index": 0}],
                "recoveries": [],
                "replan_count": 0,
                "total_moved_m": 1.0,
                "trace_poses": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
                "state": {"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            },
        )
        def fake_measurement(x, y, yaw):
            return SimpleNamespace(
                x=x,
                y=y,
                yaw_rad=yaw,
                lateral_error_m=0.0,
                heading_error_deg=0.0,
                longitudinal_error_m=0.0,
                stability=SimpleNamespace(stable=True),
                to_metadata=lambda: {
                    "x": x,
                    "y": y,
                    "yaw_rad": yaw,
                    "lateral_error_m": 0.0,
                    "heading_error_deg": 0.0,
                    "longitudinal_error_m": 0.0,
                },
            )

        initial_measurement = fake_measurement(1.0, 0.0, 0.0)
        initial_state = {"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0}
        actual_measurement = fake_measurement(
            1.24, -0.32, math.radians(-2.5)
        )
        actual_state = {
            "x": 1.24,
            "y": -0.32,
            "yaw_rad": math.radians(-2.5),
            "yaw_deg": -2.5,
            "speed": 0.0,
        }
        measure_calls = {"n": 0}

        def fake_measure(*args, **kwargs):
            measure_calls["n"] += 1
            if measure_calls["n"] == 1:
                return initial_measurement, initial_state, []
            return actual_measurement, actual_state, []

        monkeypatch.setattr(align03, "_measure", fake_measure)
        monkeypatch.setattr(
            align03,
            "plan_alignment_round",
            lambda *args, **kwargs: SimpleNamespace(ok=True),
        )
        monkeypatch.setattr(
            align03, "_lateral_correction_required", lambda *a, **k: False
        )
        monkeypatch.setattr(
            align03,
            "_run_post_reposition_alignment",
            lambda **kwargs: {
                "ok": False,
                "reason": (
                    "phase_execution_invalid; "
                    "budget_distance_overrun:6.0020>6.0000"
                ),
                "loop_status": "RESTAGE_STOP",
                "budget": AlignmentBudget(max_rounds=4).to_metadata(),
                "phases": [],
                "final_measurement": actual_measurement.to_metadata(),
            },
        )
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=CAP08._valid_authorization(target),
            out_dir=tmp_path,
            measurement=initial_measurement,
            state=initial_state,
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=CAP08._FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )

    assert result["ok"] is False
    assert "post_reposition_alignment_failed" in result["reason"]
    assert result["state"]["x"] == pytest.approx(1.24)
    assert result["state"]["y"] == pytest.approx(-0.32)
    assert result["measurement"].x == pytest.approx(1.24)
    assert result["measurement"].y == pytest.approx(-0.32)
    after_failure = result["record"]["post_reposition_alignment"][
        "actual_after_failure"
    ]
    assert after_failure["state"]["x"] == pytest.approx(1.24)
    assert after_failure["state"]["y"] == pytest.approx(-0.32)


def test_phase_feedback_and_terminal_state_consistency():
    target = CAP06._target()
    before = AlignmentBudget(max_rounds=4)
    after = before.record_round(0.30)
    measurement = CAP06._measurement(target)
    valid = validate_phase_execution(
        execution=CAP06._execution(),
        actual_state=CAP06._state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert valid.ok is True
    assert valid.feedback_complete is True
    assert valid.stopped is True

    not_stopped = validate_phase_execution(
        execution=CAP06._execution(stopped=False),
        actual_state=CAP06._state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert not_stopped.ok is False
    assert any("phase_not_stopped" in reason for reason in not_stopped.reasons)
    decision = decide_phase_continuation(
        phase_validity=not_stopped,
        phase_improved=False,
        final_verified=False,
        next_phase_available=True,
        next_preflight_ok=True,
        budget_ok=True,
    )
    assert decision.action == "STOP"
    assert "phase_execution_invalid" in decision.reasons

    stale_post = CAP06._execution()
    stale_post["post_state"] = {"x": -4.2, "y": -16.8, "speed": 0.0}
    mismatch = validate_phase_execution(
        execution=stale_post,
        actual_state=CAP06._state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert mismatch.ok is False
    assert any(
        reason.startswith("post_state_mismatch_position")
        for reason in mismatch.reasons
    )


# --------------------------------------------------------------------------- #
# 3. Budget accounting / run-23 reproduction and settle reserve
# --------------------------------------------------------------------------- #
def test_run23_budget_overrun_is_reproduced_and_planner_reserves_settle():
    run23_target = replace(
        bay03_alignment_target(
            task_id="cap35-run23",
            obstacle_points=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
        ),
        reference_xy=(-3.0734, -15.1693),
        reference_heading_rad=math.radians(-89.7101),
        approach_terminal_xy=(-3.0734, -15.1693),
        region_x_min=-4.836066873450274,
        region_x_max=-2.3134221979094427,
        region_y_min=-18.0,
        region_y_max=-11.92435759264929,
    )
    run23_measurement = AlignmentMeasurement(
        x=-3.1788,
        y=-15.0951,
        yaw_rad=math.radians(-84.842),
        speed_mps=0.0,
        stopped=True,
        lateral_error_m=-0.105,
        heading_error_deg=4.8681,
        longitudinal_error_m=0.0747,
        standoff_m=2.6407,
        boundary_clearance_m=2.22,
        obstacle_clearance_m=3.076,
        reference_inside_bay=False,
        inside_allowed_region=True,
        stability=AlignmentStability(0, 0.0, 0.0, True),
    )
    budget_before = AlignmentBudget(max_rounds=4, distance_used_m=4.7615)
    assert budget_before.remaining_distance_m() == pytest.approx(1.2385)
    budget_after = budget_before.record_round(1.2405)
    assert budget_after.distance_used_m == pytest.approx(6.002)
    execution = {
        "status": "completed",
        "stop_reason": "distance_limit",
        "safety_stop": False,
        "phase_success": True,
        "stopped": True,
        "collision_count": 0,
        "travelled_m": 1.2405,
        "sim_seconds": 10.4,
        "post_state": {
            "x": -3.326,
            "y": -13.8634,
            "speed": 0.0029,
        },
    }
    actual_state = {
        "x": -3.326,
        "y": -13.8634,
        "yaw_rad": math.radians(-88.6622),
        "speed": 0.0029,
    }
    rejected = validate_phase_execution(
        execution=execution,
        actual_state=actual_state,
        measurement=run23_measurement,
        target=run23_target,
        budget_before=budget_before,
        budget_after=budget_after,
    )
    assert rejected.ok is False
    assert any(
        reason == "budget_distance_overrun:6.0020>6.0000"
        for reason in rejected.reasons
    )

    budget = AlignmentBudget(max_rounds=4, distance_used_m=4.7615)
    route = plan_alignment_restage_round(
        run23_target,
        run23_measurement,
        budget=budget,
        round_index=1,
    )
    assert route.ok is True, route.reason
    assert route.plan.max_distance_m <= (
        budget.remaining_distance_m()
        - ALIGNMENT_BUDGET_SETTLE_M
        + 1e-9
    )
    assert plan_endpoint_admission_violations(
        run23_target, route.plan, budget=budget
    ) == ()
    assert ALIGNMENT_BUDGET_SETTLE_M >= 0.02


def test_alignment_driver_charges_braking_distance_in_travelled_m(monkeypatch):
    with CAP08._load_align("cap35_braking_accounting") as align03:
        ego = CAP08.A02._TickEgo(
            None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.05, dy=0.0
        )
        world = CAP08.A02._TickWorld(ego)
        ego.world = world
        session = CAP08.A02._TickSession(ego)
        align03.measure_alignment = (
            lambda *args, **kwargs: _fake_alignment_measurement()
        )
        align03.alignment_phase_command = _CommandSequence(stop_after=2)
        result = align03._drive_alignment_phase(
            session,
            ego,
            CAP08._RelocatableTarget(),
            _fake_alignment_plan(),
            baseline_collisions=0,
            collision_events=[],
        )

    assert result["control_travelled_m"] == pytest.approx(0.05)
    assert result["braking_distance_m"] > 0.0
    assert result["travelled_m"] == pytest.approx(
        result["control_travelled_m"] + result["braking_distance_m"]
    )
    assert result["travelled_m"] > result["control_travelled_m"]


# --------------------------------------------------------------------------- #
# 4/5. Fresh Reobservation and Entry route rebuild
# --------------------------------------------------------------------------- #
def _confirmed_verification():
    return TargetVerificationResult(
        stage=AutonomousParkingStage.TARGET_CONFIRMED,
        task_id="cap35",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        observation_ids=("fresh_a", "fresh_b"),
        observation_image_hashes=("sha_a", "sha_b"),
        identity_verified=True,
        occupancy_verified=True,
        evidence_sufficient=True,
        target_confirmed=True,
        reasons=(),
        stage_history=("TARGET_VERIFICATION", AutonomousParkingStage.TARGET_CONFIRMED),
    )


@pytest.mark.parametrize(
    "frame_ids,expected_ok,expected_status",
    [
        ([101, 102], True, "POST_ALIGNMENT_REOBSERVED"),
        ([100, 101], False, "SAFE_STOP"),
        ([], False, "SAFE_STOP"),
    ],
)
def test_fresh_reobservation_requires_new_frames_after_alignment(
    tmp_path, frame_ids, expected_ok, expected_status
):
    with _live_driver() as live:
        calls = []

        def fake_verification(**kwargs):
            calls.append(kwargs)
            return {
                "ok": bool(frame_ids),
                "attempts": [
                    {
                        "requests": [
                            {
                                "frame_id": frame,
                                "observation_id": f"obs_{frame}",
                            }
                            for frame in frame_ids
                        ]
                    }
                ],
                "result_object": _confirmed_verification()
                if frame_ids
                else None,
                "reasons": [] if frame_ids else ["no_observation"],
            }

        live.session01._context_payload = lambda state: {}
        live.session01._write_json = lambda path, payload: None
        live.session01._run_verification_attempts = fake_verification
        result = live._run_post_alignment_reobservation(
            session=SimpleNamespace(),
            ego=SimpleNamespace(),
            out_dir=tmp_path,
            binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
            approach_live=SimpleNamespace(),
            host_client=SimpleNamespace(),
            session_id="cap35",
            state={"x": 0.0, "y": 0.0},
            collision_count=0,
            alignment_final_state={
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": 0.0,
                "frame": 100,
            },
        )

    assert calls, "fresh verification/acquisition must actually be invoked"
    assert result["ok"] is expected_ok
    assert result["status"] == expected_status
    if not expected_ok:
        assert result["reasons"]


def test_entry_route_is_rebuilt_from_measured_post_restaging_pose():
    observed = (0.06, -0.02, math.radians(89.4))
    predicted = (-3.7, -16.19, math.radians(-89.7112))
    calls = []

    def selector(**kwargs):
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        calls.append(pose)
        return CAP23._fake_route(pose), CAP23._fake_audit()

    from vln.carla.entry_maneuvers import qualify_production_entry_route
    from vln.parking.entry import EntryBudget, EntryTolerances

    result = qualify_production_entry_route(
        task_id="cap35-entry-rebuild",
        start_pose=observed,
        entry_route_selector=selector,
        obstacle_points=((10.0, 10.0),),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        require_tracking_preview=True,
    )
    assert result.ok is True, result.reasons
    assert calls and calls[0] == pytest.approx(observed)
    assert calls[0] != pytest.approx(predicted)

    stale = qualify_production_entry_route(
        task_id="cap35-entry-rebuild",
        start_pose=observed,
        entry_route_selector=lambda **kwargs: (
            CAP23._fake_route(predicted),
            CAP23._fake_audit(),
        ),
        obstacle_points=((10.0, 10.0),),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        require_tracking_preview=True,
    )
    assert stale.ok is False
    assert any(
        reason.startswith("entry_route_start") for reason in stale.reasons
    )


# --------------------------------------------------------------------------- #
# 6/7. Dynamic safety UNKNOWN/BLOCKED/ERROR fail-closed in Alignment driver
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    "status,reason_code",
    [
        (rs.SAFETY_BLOCKED, "swept_footprint_clearance_violation"),
        (rs.SAFETY_UNKNOWN, "observation_missing"),
        (rs.SAFETY_ERROR, "raycast_error"),
    ],
)
def test_alignment_driver_non_clear_dynamic_safety_stops_before_control(
    monkeypatch, status, reason_code
):
    calls = []

    def fake_check(**kwargs):
        calls.append(kwargs)
        return rs.DynamicSafetyResult(
            status=status,
            reason_code=reason_code,
            reasons=(reason_code,),
            metadata={
                "completed_ray_count": 75,
                "expected_ray_count": 75,
                "completed_ground_count": 3,
                "expected_ground_count": 3,
                "valid_hit_count": 0,
                "min_hit_m": None,
                "min_footprint_clearance_m": None,
                "probe_timeout_s": 1.0,
            },
        )

    # Patch the shared module function; monkeypatch restores it after test.
    real_module = rs
    with CAP08._load_align(f"cap35_alignment_{status.lower()}") as align03:
        monkeypatch.setattr(
            align03.reposition_safety,
            "check_reposition_dynamic_safety",
            fake_check,
        )
        result, ego = _run_alignment_driver(
            monkeypatch, f"cap35_alignment_driver_{status.lower()}"
        )

    assert calls
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith(
        f"dynamic_safety_{status.lower()}:"
    )
    assert result["records"]
    stop_record = result["records"][-1]
    assert stop_record["record_kind"] == "dynamic_safety_stop"
    assert stop_record["command_not_applied"]["throttle"] == pytest.approx(0.4)
    assert stop_record["dynamic_safety"]["status"] == status
    assert ego.controls, "existing brake/stop path must still run"
    assert all(
        control.throttle == 0.0 for control in ego.controls
    ), "the blocked driving command must never be applied"


def test_alignment_first_tick_ego_self_hit_is_blocked_without_apply():
    def self_hit(start, end):
        return SimpleNamespace(
            location=SimpleNamespace(
                x=float(start.x), y=float(start.y), z=float(start.z)
            )
        )

    result, ego = _run_alignment_driver(
        None,
        "cap35_alignment_self_hit",
        stop_after=2,
        ray_hit=self_hit,
        floor_at=lambda x, y, z=7.0: 5.8,
    )
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_blocked:")
    stop_record = result["records"][-1]
    assert stop_record["record_kind"] == "dynamic_safety_stop"
    assert "swept_footprint_clearance_violation" in [
        item["code"] for item in stop_record["dynamic_safety"]["violations"]
    ]
    assert all(control.throttle == 0.0 for control in ego.controls)


def test_alignment_raycast_error_fails_closed_before_apply():
    def failing_ray(start, end):
        raise RuntimeError("raycast boom")

    result, ego = _run_alignment_driver(
        None,
        "cap35_alignment_ray_error",
        stop_after=2,
        ray_hit=failing_ray,
        floor_at=lambda x, y, z=7.0: 5.8,
    )
    assert result["phase_success"] is False
    assert result["safety_stop"] is True
    assert result["stop_reason"].startswith("dynamic_safety_error:")
    assert result["records"][-1]["record_kind"] == "dynamic_safety_stop"
    assert all(control.throttle == 0.0 for control in ego.controls)


def test_alignment_clear_dynamic_safety_continues_control_chain():
    result, ego = _run_alignment_driver(
        None,
        "cap35_alignment_clear",
        stop_after=2,
        floor_at=lambda x, y, z=7.0: 5.8,
    )
    assert result["safety_stop"] is False
    assert result["phase_success"] is True
    assert any(control.throttle > 0.0 for control in ego.controls)
    command_records = [
        record
        for record in result["records"]
        if record.get("record_kind") != "dynamic_safety_stop"
    ]
    assert command_records
    assert command_records[0]["dynamic_safety"]["status"] == rs.SAFETY_CLEAR
    assert command_records[0]["dynamic_safety"]["completed_ray_count"] == 75


# --------------------------------------------------------------------------- #
# 8. Stop verification failure must not request the next Permit
# --------------------------------------------------------------------------- #
def test_stop_verification_failure_stops_loop_without_next_phase_permit():
    target = CAP06._target()
    initial = CAP06._measurement(target)
    budget = AlignmentBudget(max_rounds=4)
    permitted_rounds = []

    def plan_phase(measurement, budget_candidate, round_index):
        return CAP06._FakeRoute()

    def preflight_phase(plan):
        return {"ok": True}

    def execute_phase(plan, round_index):
        permitted_rounds.append(round_index)
        execution = CAP06._execution(stopped=False)
        return {
            "ok": True,
            "kernel": {"request_id": f"permit-{round_index}"},
            "execution": execution,
        }

    def measure_state():
        return initial, CAP06._state(), []

    result = run_restage_phase_loop(
        target=target,
        initial_measurement=initial,
        budget=budget,
        max_rounds=4,
        verify_phase=lambda measurement: CAP06._Verification(False),
        plan_phase=plan_phase,
        preflight_phase=preflight_phase,
        execute_phase=execute_phase,
        measure_state=measure_state,
        phase_improved=lambda plan, before, after: (True, ()),
    )

    assert result.status == RESTAGE_LOOP_STOP
    assert permitted_rounds == [1], "no next Permit may be requested"
    assert result.phases
    validity = result.phases[0]["phase_validity"]
    assert validity["ok"] is False
    assert "phase_not_stopped" in validity["reasons"]
    assert result.phases[0]["continuation"]["action"] == "STOP"
