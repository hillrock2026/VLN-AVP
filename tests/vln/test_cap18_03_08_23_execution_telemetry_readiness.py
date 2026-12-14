"""CAP-18.03-08-23 WP1: execution telemetry and Restaging readiness.

Offline only: the real production reposition executor and the paired telemetry
recorder are exercised through the shared fake-CARLA harness. No CARLA server,
Agent-Kernel session, permit, HMAC or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_telemetry as telemetry
from vln.carla.entry_maneuvers import qualify_production_entry_route
from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    RepositionManeuver,
    build_reposition_phases,
)
from vln.parking.autonomous import (
    AutonomousParkingStage,
    TargetVerificationResult,
    authorize_entry,
    post_alignment_reobservation_reasons,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import merge_transaction_files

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
    "cap23_telemetry_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name, SCRIPTS / "carla_cap07b03_align.py", nav_constants=True
    )


def _straight(start, goal):
    length = math.hypot(goal[0] - start[0], goal[1] - start[1])
    return RepositionManeuver(
        maneuver_id="test-straight",
        topology="FORWARD_STRAIGHT",
        start_pose=tuple(start),
        goal_pose=tuple(goal),
        primitives=(line_primitive(Pose2D(*start), length),),
        points=(
            (start[0], start[1]),
            ((start[0] + goal[0]) / 2.0, (start[1] + goal[1]) / 2.0),
            (goal[0], goal[1]),
        ),
        directions=("FORWARD",),
    )


def _plan(maneuver):
    return SimpleNamespace(
        ok=True,
        reasons=(),
        selected=SimpleNamespace(maneuver=maneuver),
        to_metadata=lambda: {"maneuver_id": maneuver.maneuver_id},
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
            "context_revision": getattr(request, "expected_context_revision", None),
            "authorized": True,
            "handler_started": True,
            "handler_finished": True,
            "status": "completed" if vehicle.get("phase_success") else "failed",
            "vehicle": vehicle,
        }
        return SimpleNamespace(
            request_id=request.request_id,
            context_revision=self.revision,
            execution_status=(
                "completed" if vehicle.get("phase_success") else "failed"
            ),
        )


def _session(align03, *, dx=0.10, dy=0.0):
    ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=dx, dy=dy)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    base_dx, base_dy = dx, dy
    original_apply = ego.apply_control

    def apply_control(control):
        moving = float(getattr(control, "throttle", 0.0) or 0.0) > 0.0
        ego.dx = base_dx if moving else 0.0
        ego.dy = base_dy if moving else 0.0
        original_apply(control)

    ego.apply_control = apply_control
    session.brake_to_stop = lambda ego_arg, max_ticks=100: setattr(
        ego_arg, "dx", 0.0
    )
    return session, ego, world


def _run_reposition(align03, monkeypatch, *, maneuver, session, ego):
    bridge = _FakeBridge()
    host = _FakeHost(bridge)
    monkeypatch.setattr(
        align03, "_reposition_preflight", lambda **kwargs: {"ok": True}
    )
    align03.nav01e._validate_kernel_correlation = lambda *a, **k: (None, None)
    result = align03.execute_reposition_plan(
        session=session,
        ego=ego,
        target=_target(),
        plan=_plan(maneuver),
        host_client=host,
        bridge=bridge,
        out_dir=Path("/tmp/cap18-03-08-23"),
        request_prefix="cap23-rep",
        session_id="sess-telemetry",
        task_id="task-telemetry",
        parking_context={},
        collision_events=[],
        max_replans=0,
        total_budget_m=15.0,
        phase_label="reposition",
    )
    return result, bridge, host


# --------------------------------------------------------------------------- #
# WP1-A: transaction-level telemetry and correlation
# --------------------------------------------------------------------------- #
def test_reposition_ticks_correlate_with_transaction_and_keep_separate_values(
    monkeypatch,
):
    with _load_align("cap23_telemetry_correlation") as align03:
        align03.CONTEXT_REVISION = 7
        session, ego, _world = _session(align03)
        result, bridge, host = _run_reposition(
            align03,
            monkeypatch,
            maneuver=_straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            session=session,
            ego=ego,
        )

    assert result["ok"] is True, result["reason"]
    assert result["attempts"]
    attempt = result["attempts"][0]
    transaction = attempt["transaction"]
    vehicle = transaction["vehicle"]
    records = vehicle["records"]
    assert records, "real driver must produce per-tick records"

    first = records[0]
    assert first["transaction"]["request_id"] == attempt["request_id"]
    assert first["transaction"]["intent_id"] == attempt["intent_id"]
    assert first["transaction"]["session_id"] == "sess-telemetry"
    assert first["transaction"]["captured_utc"]
    assert first["transaction"]["authorization_path"] == "agent_kernel_permit"
    assert first["transaction"]["capture_source"] == (
        "vln.carla.reposition_control"
    )

    # Commanded / predicted / observed values remain distinguishable.
    assert "command" in first and "steer" in first["command"]
    assert first["command_context"]["route_s_m"] == pytest.approx(
        first["route_s"], abs=1e-3
    )
    assert first["command_context"]["cross_track_m"] == pytest.approx(
        first["cross_track_m"], abs=1e-3
    )
    assert first["planned_x_m"] is not None
    assert first["planned_y_m"] is not None
    assert first["planned_heading_deg"] is not None
    assert first["heading_tracking_error_deg"] is not None
    assert first["phase_start_station_m"] == pytest.approx(0.0)
    assert first["phase_end_station_m"] > 0.0
    response = first["response_state"]
    assert response["status"] == telemetry.STATUS_COMPLETE
    assert response["transform"]["yaw_deg"] is not None
    assert response["speed_horizontal_mps"] is not None
    assert response["angular_velocity_world_deg_s"] is not None
    assert response["angular_velocity_world_rad_s"] is not None
    assert first["control_state_readback"]["available"] is True
    assert first["wheel_steer_raw"]["evidence_level"] == telemetry.EVIDENCE_UNKNOWN

    # Phase-level transaction summary has explicit timestamps and heading move.
    assert vehicle["started_utc"] and vehicle["finished_utc"]
    assert vehicle["start_frame"] < vehicle["end_frame"]
    assert vehicle["heading_change_deg"] == pytest.approx(0.0, abs=0.5)
    assert attempt["phase_displacement_m"] == pytest.approx(
        vehicle["moved_m"], abs=1e-3
    )
    assert attempt["phase_heading_change_deg"] is not None
    assert attempt["cumulative_goal_position_error_m"] is not None
    assert attempt["cumulative_goal_heading_error_deg"] is not None
    assert host.requests and bridge.transactions


def test_reposition_phase_transition_and_reconstruction_across_transactions(
    monkeypatch,
):
    with _load_align("cap23_phase_transitions") as align03:
        align03.CONTEXT_REVISION = 3
        session, ego, _world = _session(align03)
        maneuver = _straight((0.0, 0.0, 0.0), (2.0, 0.0, 0.0))
        phases = build_reposition_phases(maneuver)
        assert len(phases) >= 2
        result, _bridge, _host = _run_reposition(
            align03,
            monkeypatch,
            maneuver=maneuver,
            session=session,
            ego=ego,
        )

    assert result["ok"] is True, result["reason"]
    attempts = result["attempts"]
    assert len(attempts) == len(phases)
    request_ids = [item["request_id"] for item in attempts]
    assert len(set(request_ids)) == len(request_ids)

    reconstructed = []
    for item in attempts:
        vehicle = item["transaction"]["vehicle"]
        pre = vehicle["pre_state"]
        post = vehicle["post_state"]
        displacement = math.hypot(post["x"] - pre["x"], post["y"] - pre["y"])
        heading = math.degrees(
            math.atan2(
                math.sin(post["yaw_rad"] - pre["yaw_rad"]),
                math.cos(post["yaw_rad"] - pre["yaw_rad"]),
            )
        )
        reconstructed.append((pre, post, displacement, heading))
        assert item["phase_displacement_m"] == pytest.approx(
            displacement, abs=1e-3
        )
        assert item["phase_heading_change_deg"] == pytest.approx(
            heading, abs=1e-3
        )
    # Phase-to-phase drift is measured at the transaction boundary, not by
    # assuming one continuous maneuver.
    for index in range(1, len(attempts)):
        prev_post = reconstructed[index - 1][1]
        cur_pre = reconstructed[index][0]
        drift = math.hypot(
            cur_pre["x"] - prev_post["x"], cur_pre["y"] - prev_post["y"]
        )
        assert attempts[index]["phase_to_phase_drift_m"] == pytest.approx(
            drift, abs=1e-3
        )
    final_post = reconstructed[-1][1]
    goal = (2.0, 0.0)
    cumulative = math.hypot(final_post["x"] - goal[0], final_post["y"] - goal[1])
    assert attempts[-1]["cumulative_goal_position_error_m"] == pytest.approx(
        cumulative, abs=1e-3
    )


def test_permit_transaction_provenance_carries_kernel_identity():
    with _load_align("cap23_permit_provenance") as align03:
        permit = SimpleNamespace(
            request_id="req-x",
            intent_id="intent-x",
            session_id="sess-x",
            context_revision=12,
            context={
                "attempt_index": 2,
                "phase": SimpleNamespace(direction="FORWARD"),
            },
        )
        context = align03._permit_transaction_provenance(
            permit, run_id="run-x", stage="path_acquisition"
        )
        fallback = align03._permit_transaction_provenance(
            SimpleNamespace(
                request_id="req-y",
                intent_id="intent-y",
                session_id=None,
                context_revision=None,
                context={"attempt_index": 3, "direction": "REVERSE"},
            ),
            run_id="run-x",
            stage="path_acquisition",
            session_id="sess-fallback",
        )

    assert context["request_id"] == "req-x"
    assert context["intent_id"] == "intent-x"
    assert context["session_id"] == "sess-x"
    assert context["context_revision"] == 12
    assert context["stage"] == "path_acquisition"
    assert context["round_index"] == 2
    assert context["direction"] == "FORWARD"
    assert context["run_id"] == "run-x"
    assert fallback["session_id"] == "sess-fallback"
    assert fallback["round_index"] == 3
    assert fallback["direction"] == "REVERSE"


def test_phase_transition_telemetry_leaves_missing_measurements_none():
    with _load_align("cap23_missing_phase_fields") as align03:
        record = {}
        returned = align03._attach_phase_transition_telemetry(
            record,
            {
                "pre_state": {"x": 0.0, "y": 0.0},
                "post_state": {"x": 1.0, "y": 0.0},
            },
            None,
            (2.0, 0.0, 1.57),
        )

    assert record["phase_displacement_m"] == pytest.approx(1.0)
    assert record["phase_heading_change_deg"] is None
    assert record["phase_to_phase_drift_m"] is None
    assert record["cumulative_goal_position_error_m"] == pytest.approx(1.0)
    assert record["cumulative_goal_heading_error_deg"] is None
    assert returned == {
        "x": 1.0,
        "y": 0.0,
        "yaw_rad": None,
        "speed": None,
    }


def test_missing_yaw_rate_stays_unknown_and_is_never_fabricated(monkeypatch):
    with _load_align("cap23_missing_yaw_rate") as align03:
        session, ego, world = _session(align03)

        def snapshot_without_angular():
            actor = A02._ActorSnapshot(
                transform=ego.get_transform(),
                velocity=ego.get_velocity(),
                angular=A02._Vector(0.0, 0.0, 0.0),
                error_on="get_angular_velocity",
            )
            return A02._Snapshot(
                world.frame, world.elapsed, {ego.id: actor}
            )

        world.get_snapshot = snapshot_without_angular
        result, _bridge, _host = _run_reposition(
            align03,
            monkeypatch,
            maneuver=_straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            session=session,
            ego=ego,
        )

    assert result["ok"] is True, result["reason"]
    records = result["attempts"][0]["transaction"]["vehicle"]["records"]
    record = records[0]
    response = record["response_state"]
    assert response["angular_velocity_world_deg_s"] is None
    assert response["angular_velocity_world_rad_s"] is None
    assert response["status"] != telemetry.STATUS_COMPLETE
    assert any("get_angular_velocity" in item for item in response["errors"])
    resolved = telemetry.resolve_angular_velocity_rad_s(response)
    assert resolved["status"] != "OK"
    assert resolved["value"] is None
    assert record["transaction"]["request_id"] == result["attempts"][0]["request_id"]


# --------------------------------------------------------------------------- #
# WP1-C: observed endpoint qualification and fail-closed evidence
# --------------------------------------------------------------------------- #
def _fake_route(start_pose, *, offset=(0.0, 0.0), heading_delta_deg=0.0):
    x, y, yaw = start_pose
    yaw = yaw + math.radians(heading_delta_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    first = (x + offset[0], y + offset[1])
    middle = (first[0] + forward[0], first[1] + forward[1])
    last = (middle[0] + forward[0], middle[1] + forward[1])
    return SimpleNamespace(
        points=(first, middle, last),
        target_pose=last,
        target_heading_rad=yaw,
        length_m=2.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.3f}-{y:.3f}-{math.degrees(yaw):.3f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def _fake_audit():
    return {
        "ok": True,
        "candidate_selection": {
            "status": "SELECTED",
            "selected": {"candidate_id": "PROD", "family": "DUBINS_DIRECT"},
            "reasons": [],
        },
        "execution_ready": True,
        "reachability": {
            "overall_reachability": "FEASIBLE_CLOSED_LOOP",
            "execution_ready": True,
            "required_command": 0.59,
            "support_envelope_deg": 31.0,
            "reasons": [],
        },
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": 0.47,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": True,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": 0.40,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def test_entry_route_is_rebuilt_from_the_observed_endpoint_not_prediction():
    observed = (0.06, -0.02, math.radians(89.4))
    predicted = (-3.7, -16.19, math.radians(-89.7112))
    calls = []

    def selector(**kwargs):
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        calls.append(pose)
        return _fake_route(pose), _fake_audit()

    result = qualify_production_entry_route(
        task_id="cap18-03-08-23",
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

    # A selector that returns a predicted-pose route for the observed pose is
    # rejected by the existing start-compatibility gate.
    def stale_selector(**kwargs):
        return _fake_route(predicted), _fake_audit()

    stale = qualify_production_entry_route(
        task_id="cap18-03-08-23",
        start_pose=observed,
        entry_route_selector=stale_selector,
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
    ), stale.reasons


def test_missing_or_stale_restaging_reobservation_evidence_fails_closed(tmp_path):
    # No merged transactions -> the restaged Entry evidence builder cannot
    # produce evidence; the caller must fail closed.
    assert merge_transaction_files(
        [tmp_path / "missing.jsonl"], tmp_path / "merged.jsonl"
    ) is None

    confirmed = TargetVerificationResult(
        stage=AutonomousParkingStage.TARGET_CONFIRMED,
        task_id="cap18-03-08-23",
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
    authorization = authorize_entry(
        confirmed, stopped=True, collision_count=0
    )
    stale = post_alignment_reobservation_reasons(
        verification=confirmed,
        frame_ids=(100, 101),
        alignment_final_frame=100,
        bay_id="bay03",
        slot_node_id="park_slot",
        authorization=authorization,
    )
    assert any(
        reason.startswith("post_alignment_frame_not_after_alignment")
        for reason in stale
    )
    conflict = post_alignment_reobservation_reasons(
        verification=TargetVerificationResult(
            stage=AutonomousParkingStage.UNVERIFIED,
            task_id="cap18-03-08-23",
            target_id="bay03",
            bay_id="bay03",
            slot_node_id="park_slot",
            approach_node_id="park_entry",
            observation_ids=("fresh_a", "fresh_b"),
            observation_image_hashes=("sha_a", "sha_b"),
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
            target_confirmed=False,
            conflict=True,
            reasons=("occupancy_conflict",),
            stage_history=("TARGET_VERIFICATION", AutonomousParkingStage.UNVERIFIED),
        ),
        frame_ids=(102,),
        alignment_final_frame=100,
        bay_id="bay03",
        slot_node_id="park_slot",
        authorization=None,
    )
    assert "post_alignment_occupancy_conflict" in conflict
    assert "post_alignment_verification_authorization_missing" in conflict or any(
        "authorization" in reason for reason in conflict
    )
