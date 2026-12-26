"""CAP-18.03-08-08: Alignment reposition recovery and post-Alignment Entry audit.

Offline only.  The production executor and the production Alignment recovery
are driven with the shared fake-CARLA harness used by the CAP-16 tests; no
CARLA server, Kernel, permit, Taichu call or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    RepositionManeuver,
    build_reposition_phases,
)
from vln.parking.alignment import alignment_authorization_from_metadata

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_test_module(
    "cap18_03_08_08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))


def _load_align(name: str):
    return A02._load_script(
        name, SCRIPTS / "carla_cap07b03_align.py", nav_constants=True
    )


def _valid_authorization(
    target,
    *,
    task_id: str = "cap07b-03",
    expires_at: str = "2099-01-01T00:00:00+00:00",
    revoked: bool = False,
):
    identity = {
        "task_id": task_id,
        "target_id": getattr(target, "target_id", "bay03"),
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "approach_node_id": getattr(target, "approach_node_id", "park_entry"),
    }
    metadata = {
        "schema": "vln.parking.alignment_authorization.v1",
        "authorization_id": "a" * 64,
        "entry_authorization_id": "b" * 64,
        "entry_observation_image_hashes": ["hash-a", "hash-b"],
        "decision": "ALIGNMENT_AUTHORIZED",
        "reason": "cap18-03-08 fixture",
        "created_at": "2026-01-01T00:00:00+00:00",
        "expires_at": expires_at,
        "consumed_at": "2026-01-01T00:00:01+00:00",
        "revoked": revoked,
        "stage_scope": "ALIGNMENT",
        "permits_alignment": True,
        "permits_entry": False,
        "permits_parking_arc": False,
        "executes_motion": False,
        "single_use": True,
        "budget": {
            "max_rounds": 4,
            "max_phase_distance_m": 1.3,
            "max_total_distance_m": 6.0,
            "max_phase_sim_seconds": 25.0,
            "reverse_speed_cap_mps": 0.15,
            "forward_speed_cap_mps": 0.12,
        },
        "target_definition": dict(identity),
        **identity,
    }
    return alignment_authorization_from_metadata(metadata)


def _target():
    return SimpleNamespace(
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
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


def _fake_entry_route(pose):
    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = (
        (x, y),
        (x + forward[0], y + forward[1]),
        (x + 2.0 * forward[0], y + 2.0 * forward[1]),
    )
    return SimpleNamespace(
        points=points,
        target_pose=points[-1],
        target_heading_rad=yaw,
        length_m=2.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.3f}-{y:.3f}-{yaw:.4f}",
        footprint=PARKING_FOOTPRINT,
        bay_polygon=FAR_BAY,
        obstacle_points=(),
        segments=(),
    )


def _fake_entry_audit():
    return {
        "ok": True,
        "candidate_selection": {
            "status": "SELECTED",
            "selected": {"candidate_id": "PROD", "family": "TEST"},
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


@dataclass(frozen=True)
class _RelocatableTarget:
    """Minimal dataclass accepted by ``_relocated_alignment_target``."""

    task_id: str = "cap18-08-08"
    target_id: str = "bay03"
    bay_id: str = "bay03"
    slot_node_id: str = "park_slot"
    approach_node_id: str = "park_entry"
    footprint: object = PARKING_FOOTPRINT
    obstacle_points: tuple = FAR_OBSTACLES
    bay_polygon: tuple = FAR_BAY
    tolerances: object = field(
        default_factory=lambda: SimpleNamespace(
            stop_speed_mps=0.05,
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
        )
    )
    entry_xy: tuple = (0.0, -21.0)
    reference_xy: tuple = (0.0, 0.0)
    reference_heading_rad: float = 0.0
    approach_terminal_xy: tuple = (0.0, 0.0)
    region_x_min: float = -10.0
    region_x_max: float = 10.0
    region_y_min: float = -10.0
    region_y_max: float = 10.0
    source: str = "offline fixture"

    def to_metadata(self) -> dict:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "reference_xy": list(self.reference_xy),
            "reference_heading_rad": self.reference_heading_rad,
            "region": {
                "x_min": self.region_x_min,
                "x_max": self.region_x_max,
                "y_min": self.region_y_min,
                "y_max": self.region_y_max,
            },
            "source": self.source,
        }


def _straight(start, goal_pose):
    length = math.hypot(goal_pose[0] - start[0], goal_pose[1] - start[1])
    return RepositionManeuver(
        maneuver_id="test-straight",
        topology="FORWARD_STRAIGHT",
        start_pose=tuple(start),
        goal_pose=tuple(goal_pose),
        primitives=(line_primitive(Pose2D(*start), length),),
        points=((start[0], start[1]), (goal_pose[0], goal_pose[1])),
        directions=("FORWARD",),
    )


def _plan(maneuver):
    return SimpleNamespace(
        ok=True,
        reasons=(),
        selected=SimpleNamespace(maneuver=maneuver),
        to_metadata=lambda: {"maneuver_id": maneuver.maneuver_id},
    )


class _FakeBridge:
    def __init__(self, handler=None):
        self.handler = handler
        self.permits = {}
        self.transactions = {}
        self.revision = 0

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
        )
        self.permits[request_id] = permit
        return permit

    def revoke_permit(self, request_id):
        self.permits.pop(request_id, None)

    def get_transaction(self, request_id):
        return self.transactions.get(request_id)


class _FakeHost:
    """Executes the installed handler for every request and records evidence."""

    def __init__(self, bridge):
        self.bridge = bridge
        self.requests = []

    def send(self, request):
        self.requests.append(request)
        permit = self.bridge.permits[request.request_id]
        vehicle = self.bridge.handler(permit)
        self.bridge.revision += 1
        self.bridge.transactions[request.request_id] = {
            "request_id": request.request_id,
            "intent_id": permit.intent_id,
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
            context_revision=self.bridge.revision,
            execution_status=(
                "completed" if vehicle.get("phase_success") else "failed"
            ),
        )


def _session(align03, *, x=0.0, y=0.0, yaw_deg=0.0, dx=0.1, dy=0.0):
    ego = A02._TickEgo(None, x=x, y=y, yaw_deg=yaw_deg, dx=dx, dy=dy)
    world = A02._TickWorld(ego)
    ego.world = world
    session = A02._TickSession(ego)
    session.brake_calls = 0
    base_dx, base_dy = dx, dy
    original_apply = ego.apply_control

    def apply_control(control):
        # The production controller resumes motion with throttle after the
        # previous phase's brake-to-stop.
        moving = float(getattr(control, "throttle", 0.0) or 0.0) > 0.0
        ego.dx = base_dx if moving else 0.0
        ego.dy = base_dy if moving else 0.0
        original_apply(control)

    ego.apply_control = apply_control

    def brake_to_stop(ego_arg, max_ticks=100):
        session.brake_calls += 1
        ego_arg.dx = 0.0
        ego_arg.dy = 0.0

    session.brake_to_stop = brake_to_stop
    return session, ego


def _projection_override(align03, deviate_starts, tracker):
    def fake_project(points, cumulative, x, y, last_s, window_m=3.0):
        total = float(cumulative[-1])
        origin = points[0]
        s = min(total, max(float(last_s), float(x) - float(origin[0])))
        key = (round(float(origin[0]), 3), round(float(origin[1]), 3))
        tracker[key] = tracker.get(key, 0) + 1
        cross = 0.0
        # Deviate only after the phase has really travelled: the fake ego
        # alternates throttle/coast ticks, so a call count is not a distance.
        if key in deviate_starts and (float(x) - key[0]) >= 0.15:
            cross = 0.6
        return s, x, y, cross

    align03.project_to_path = fake_project
    align03.nav01e._validate_kernel_correlation = lambda *a, **k: (None, None)


def _run_executor(
    align03,
    *,
    plan,
    session,
    ego,
    target,
    replan=None,
    max_replans=0,
    total_budget_m=15.0,
):
    bridge = _FakeBridge()
    host = _FakeHost(bridge)
    result = align03.execute_reposition_plan(
        session=session,
        ego=ego,
        target=target,
        plan=plan,
        host_client=host,
        bridge=bridge,
        out_dir=Path("/tmp/cap18-03-08-08"),
        request_prefix="cap07b-03-rep",
        session_id="sess-1",
        task_id="task-1",
        parking_context={},
        collision_events=[],
        replan=replan,
        max_replans=max_replans,
        total_budget_m=total_budget_m,
        phase_label="reposition",
    )
    return result, bridge, host


def test_alignment_route_deviation_replans_from_the_measured_pose():
    with _load_align("cap18_03_08_08_route_deviation") as align03:
        target = _target()
        # p00: (0,0)->(1,0); p01: (1,0)->(2,0).
        initial = RepositionManeuver(
            maneuver_id="initial",
            topology="FORWARD_STRAIGHT",
            start_pose=(0.0, 0.0, 0.0),
            goal_pose=(2.0, 0.0, 0.0),
            primitives=(
                line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),
                line_primitive(Pose2D(1.0, 0.0, 0.0), 1.0),
            ),
            points=((0.0, 0.0), (2.0, 0.0)),
            directions=("FORWARD", "FORWARD"),
        )
        session, ego = _session(align03)
        tracker: dict = {}
        # The first bounded phase ends at station 1.30 m; the second phase is
        # the one whose tracking deviates (run-07 rep-p01 shape).
        _projection_override(align03, {(1.3, 0.0)}, tracker)
        # Capture the production preflight calls to prove the new plan is
        # re-validated from scratch.
        real_preflight = align03._reposition_preflight
        preflight_calls = []

        def spy_preflight(**kwargs):
            preflight_calls.append(kwargs["phase"].phase_index)
            return real_preflight(**kwargs)

        align03._reposition_preflight = spy_preflight
        replan_calls = []

        def replan(pose, remaining_budget_m, goal_pose):
            replan_calls.append(
                {
                    "pose": tuple(pose),
                    "budget": remaining_budget_m,
                    "goal": tuple(goal_pose),
                }
            )
            return {
                "ok": True,
                "plan": _plan(
                    _straight(pose, (goal_pose[0], goal_pose[1], goal_pose[2]))
                ),
            }

        result, bridge, host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=2,
        )

    assert result["ok"] is True, result["reason"]
    assert result["failure_class"] is None
    # One Kernel request per executed phase: p00, p01, replanned p00.
    assert len(host.requests) == 3
    assert set(bridge.transactions) == {
        request.request_id for request in host.requests
    }
    # The replan used the real stopped pose, never the invalidated phase end.
    assert len(replan_calls) == 1
    assert replan_calls[0]["pose"][0] == pytest.approx(1.5, abs=1e-6)
    assert replan_calls[0]["pose"][1] == pytest.approx(0.0, abs=1e-6)
    assert replan_calls[0]["goal"] == (2.0, 0.0, 0.0)
    # Remaining budget is decremented by the real distance already moved.
    assert replan_calls[0]["budget"] == pytest.approx(15.0 - 1.5, abs=0.05)
    # Full preflight ran on the replanned phases as well.
    assert preflight_calls == [0, 1, 0]
    assert result["recoveries"][0]["stop_reason"] == "route_deviation"
    assert result["recoveries"][0]["stopped"] is True
    assert session.brake_calls >= 1
    assert result["trace_poses"]


def test_alignment_recovery_fails_closed_without_fresh_telemetry():
    with _load_align("cap18_03_08_08_pending_evidence") as align03:
        target = _target()
        initial = RepositionManeuver(
            maneuver_id="initial",
            topology="FORWARD_STRAIGHT",
            start_pose=(0.0, 0.0, 0.0),
            goal_pose=(2.0, 0.0, 0.0),
            primitives=(
                line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),
                line_primitive(Pose2D(1.0, 0.0, 0.0), 1.0),
            ),
            points=((0.0, 0.0), (2.0, 0.0)),
            directions=("FORWARD", "FORWARD"),
        )
        session, ego = _session(align03)
        _projection_override(align03, {(1.3, 0.0)}, {})

        def replan(pose, remaining_budget_m, goal_pose):
            return {
                "ok": False,
                "failure_class": "pending_evidence",
                "reason": "telemetry_evidence_unavailable:offline",
            }

        result, _bridge, host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=2,
        )

    assert result["ok"] is False
    assert result["pending_evidence"] is True
    assert result["failure_class"] == "pending_evidence"
    assert "telemetry_evidence_unavailable" in result["reason"]
    # The vehicle stopped after p01; no further request was sent.
    assert len(host.requests) == 2


def test_alignment_recovery_round_limit_stops_the_loop():
    with _load_align("cap18_03_08_08_round_limit") as align03:
        target = _target()
        initial = RepositionManeuver(
            maneuver_id="initial",
            topology="FORWARD_STRAIGHT",
            start_pose=(0.0, 0.0, 0.0),
            goal_pose=(2.0, 0.0, 0.0),
            primitives=(
                line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),
                line_primitive(Pose2D(1.0, 0.0, 0.0), 1.0),
            ),
            points=((0.0, 0.0), (2.0, 0.0)),
            directions=("FORWARD", "FORWARD"),
        )
        session, ego = _session(align03)
        # Both the original second phase and the replanned phase deviate.
        _projection_override(align03, {(1.3, 0.0), (1.5, 0.0)}, {})
        replans = []

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append(tuple(pose))
            return {
                "ok": True,
                "plan": _plan(
                    _straight(pose, (goal_pose[0], goal_pose[1], goal_pose[2]))
                ),
            }

        result, _bridge, host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=1,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "recovery_round_limit"
    assert result["record"]["replan_count"] == 1
    assert len(replans) == 1
    assert len(host.requests) == 3


def test_replan_that_reuses_a_stale_start_pose_is_refused():
    with _load_align("cap18_03_08_08_stale_replan") as align03:
        target = _target()
        initial = RepositionManeuver(
            maneuver_id="initial",
            topology="FORWARD_STRAIGHT",
            start_pose=(0.0, 0.0, 0.0),
            goal_pose=(2.0, 0.0, 0.0),
            primitives=(
                line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),
                line_primitive(Pose2D(1.0, 0.0, 0.0), 1.0),
            ),
            points=((0.0, 0.0), (2.0, 0.0)),
            directions=("FORWARD", "FORWARD"),
        )
        session, ego = _session(align03)
        _projection_override(align03, {(1.3, 0.0)}, {})

        def replan(pose, remaining_budget_m, goal_pose):
            # A plan that starts from the pre-execution pose (0, 0) instead of
            # the freshly measured pose must never be executed.
            return {
                "ok": True,
                "plan": _plan(_straight((0.0, 0.0, 0.0), goal_pose)),
            }

        result, _bridge, host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=2,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "replan_pose_mismatch"
    # The stale plan was refused before any new Kernel request.
    assert len(host.requests) == 2


def test_unrecoverable_safety_stop_never_replans():
    with _load_align("cap18_03_08_08_collision") as align03:
        target = _target()
        initial = _straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        session, ego = _session(align03)
        _projection_override(align03, set(), {})
        replans = []

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append(pose)
            return {"ok": False, "reason": "must_not_be_called"}

        def driver(**kwargs):
            return {
                "status": "failed",
                "phase_index": kwargs["phase"].phase_index,
                "direction": kwargs["phase"].direction,
                "reverse": kwargs["phase"].reverse,
                "stop_reason": "collision",
                "stop_class": "safety_stop",
                "recoverable": False,
                "safety_stop": True,
                "phase_success": False,
                "stopped": True,
                "collision_count": 1,
                "travelled_m": 0.3,
                "records": [],
                "moved_m": 0.3,
                "pre_state": {},
                "post_state": {},
            }

        align03._drive_reposition_phase = driver
        result, _bridge, _host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=2,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "safety_stop"
    assert replans == []


def test_recovery_requires_the_vehicle_to_be_stopped():
    with _load_align("cap18_03_08_08_not_stopped") as align03:
        target = _target()
        initial = _straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        session, ego = _session(align03)
        # The brake never slows the vehicle: the executor's own post-stop
        # recheck must refuse to replan.
        session.brake_to_stop = lambda ego_arg, max_ticks=100: None
        _projection_override(align03, set(), {})
        replans = []

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append(pose)
            return {"ok": True, "plan": _plan(_straight(pose, goal_pose))}

        def driver(**kwargs):
            return {
                "status": "failed",
                "phase_index": kwargs["phase"].phase_index,
                "direction": kwargs["phase"].direction,
                "reverse": kwargs["phase"].reverse,
                "stop_reason": "route_deviation",
                "stop_class": "recoverable_tracking",
                "recoverable": True,
                "safety_stop": True,
                "phase_success": False,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": 0.2,
                "records": [],
                "moved_m": 0.2,
                "pre_state": {},
                "post_state": {},
            }

        align03._drive_reposition_phase = driver
        result, _bridge, host = _run_executor(
            align03,
            plan=_plan(initial),
            session=session,
            ego=ego,
            target=target,
            replan=replan,
            max_replans=2,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "vehicle_not_stopped"
    assert replans == []
    assert len(host.requests) == 1


def test_alignment_wide_recovery_uses_the_shared_executor(monkeypatch, tmp_path):
    with _load_align("cap18_03_08_08_shared_executor") as align03:
        target = _RelocatableTarget()
        session, ego = _session(align03, dx=0.0)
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
                _fake_entry_route(kwargs["actual_pose"]),
                _fake_entry_audit(),
            ),
        )
        staging_kwargs = {}

        def fake_staging_search(**kwargs):
            staging_kwargs.update(kwargs)
            return {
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
            }

        monkeypatch.setattr(
            align03, "find_executable_entry_staging_pose", fake_staging_search
        )
        maneuver = _straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        shared_plan = _plan(maneuver)
        monkeypatch.setattr(
            align03, "plan_reposition", lambda **kwargs: shared_plan
        )
        calls = []

        def spy_execute(**kwargs):
            calls.append(kwargs)
            return {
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
            }

        monkeypatch.setattr(
            align03, "execute_reposition_plan", spy_execute
        )
        measurement = SimpleNamespace(
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0}
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *a, **k: (measurement, state, []),
        )
        monkeypatch.setattr(
            align03,
            "plan_alignment_round",
            lambda *a, **k: SimpleNamespace(ok=True),
        )
        monkeypatch.setattr(
            align03, "_lateral_correction_required", lambda *a, **k: False
        )
        monkeypatch.setattr(
            align03,
            "_run_post_reposition_alignment",
            lambda **kwargs: {
                "ok": True,
                "loop_status": "ALIGNMENT_COMPLETED",
                "budget": {},
                "phases": [],
                "final_measurement": {},
            },
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *a, **k: SimpleNamespace(
                completed=True, reasons=(), stage="ALIGNMENT_COMPLETED"
            ),
        )
        feasibility = SimpleNamespace(
            ok=True, reasons=(), to_metadata=lambda: {"ok": True}
        )
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: (feasibility, {"source": "fixture"}),
        )
        monkeypatch.setattr(
            align03,
            "finalize_restage_recovery",
            lambda **kwargs: (True, "ok"),
        )

        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=_valid_authorization(target),
            out_dir=tmp_path,
            measurement=measurement,
            state=state,
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=_FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )

    assert result["ok"] is True, result["reason"]
    assert len(calls) == 1
    call = calls[0]
    assert call["plan"] is shared_plan
    assert callable(call["replan"])
    assert call["max_replans"] == 2
    # The executor must use the same joint Entry(15) + Alignment(6) envelope
    # under which plan_reposition accepted the maneuver.
    assert call["total_budget_m"] == pytest.approx(21.0)
    assert call["phase_label"] == "reposition"
    assert call["request_prefix"].endswith("-rep")
    assert call["target"].reference_xy[0] == pytest.approx(1.0)
    # Live recovery stops on the first fully Entry-qualified executable row;
    # broad-phase READY / geometry SELECTED never triggers the stop.
    assert staging_kwargs["stop_on_first"] is True
    assert staging_kwargs["max_scene_maneuvers"] == 0
    assert staging_kwargs["max_selector_invocations"] == 20
    assert staging_kwargs["max_reachable_maneuvers"] == 0
    assert staging_kwargs["max_candidates"] is None
    assert staging_kwargs["require_tracking_preview"] is True
    assert callable(staging_kwargs["entry_route_selector"])


def test_recovery_replans_to_an_alternative_staging_pose(monkeypatch, tmp_path):
    with _load_align("cap18_03_09_alternative_staging") as align03:
        target = _RelocatableTarget()
        session, ego = _session(align03, dx=0.0)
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
                _fake_entry_route(kwargs["actual_pose"]),
                _fake_entry_audit(),
            ),
        )
        staging_calls = []

        def fake_staging_search(**kwargs):
            staging_calls.append(
                {
                    "current_pose": tuple(kwargs["current_pose"]),
                    "reference_xy": tuple(kwargs["alignment_reference_xy"]),
                }
            )
            if len(staging_calls) == 1:
                candidates = [
                    {
                        "pose": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
                        "route_length_m": 9.0,
                        "candidate_id": "initial-stage",
                        "required_steer_deg": 5.0,
                        "distance_from_current_m": 1.0,
                        "family": "test",
                    }
                ]
            else:
                # Five Entry-executable alternatives; only the last one is
                # reachable by an executable Current -> Staging connection.
                candidates = [
                    {
                        "pose": {
                            "x": 2.0 + 1.0 * index,
                            "y": 0.0,
                            "yaw_deg": 0.0,
                        },
                        "route_length_m": 9.0,
                        "candidate_id": f"alt-{index}",
                        "required_steer_deg": 5.0 + index,
                        "distance_from_current_m": 0.5 + 0.1 * index,
                        "family": "test",
                    }
                    for index in range(5)
                ]
            return {
                "status": "EXECUTABLE_STAGING_FOUND",
                "poses_checked": 1,
                "executable_pose_count": len(candidates),
                "candidates_returned": len(candidates),
                "candidate_capacity": None,
                "candidates_truncated": False,
                "evidence_gap_count": 0,
                "evidence": {"source_id": "fixture"},
                "candidates": candidates,
            }

        monkeypatch.setattr(
            align03, "find_executable_entry_staging_pose", fake_staging_search
        )

        def fake_plan_reposition(**kwargs):
            start = tuple(kwargs["start_pose"])
            goal = tuple(kwargs["goal_pose"])
            if start[0] >= 1.4 and goal[0] < 1.2:
                # The original staging pose is no longer reachable.
                return SimpleNamespace(
                    ok=False,
                    reasons=("test_original_staging_unreachable",),
                    selected=None,
                )
            if start[0] >= 1.4 and goal[0] < 6.0 - 1e-9:
                # Four of the five alternatives are unreachable as well.
                return SimpleNamespace(
                    ok=False,
                    reasons=("test_alternative_unreachable",),
                    selected=None,
                )
            return _plan(_straight(start, goal))

        monkeypatch.setattr(
            align03, "plan_reposition", fake_plan_reposition
        )
        replan_decisions = []

        def spy_execute(**kwargs):
            decision = kwargs["replan"](
                (1.5, 0.0, 0.0), 13.5, (1.0, 0.0, 0.0)
            )
            replan_decisions.append(decision)
            return {
                "ok": True,
                "reason": None,
                "failure_class": None,
                "record": {
                    "recoveries": [
                        {"replan_decision": {
                            key: value
                            for key, value in decision.items()
                            if key not in ("plan", "evidence")
                        }}
                    ]
                },
                "attempts": [{"phase_index": 0}],
                "recoveries": [
                    {"replan_decision": {
                        key: value
                        for key, value in decision.items()
                        if key not in ("plan", "evidence")
                    }}
                ],
                "replan_count": 1,
                "goal_pose": decision["goal_pose"],
                "total_moved_m": 4.5,
                "trace_poses": [
                    [0.0, 0.0, 0.0],
                    [1.5, 0.0, 0.0],
                    [6.0, 0.0, 0.0],
                ],
                "state": {"x": 6.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        monkeypatch.setattr(
            align03, "execute_reposition_plan", spy_execute
        )
        measurement = SimpleNamespace(
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {"x": 6.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0}
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *a, **k: (measurement, state, []),
        )
        monkeypatch.setattr(
            align03,
            "plan_alignment_round",
            lambda *a, **k: SimpleNamespace(ok=True),
        )
        monkeypatch.setattr(
            align03, "_lateral_correction_required", lambda *a, **k: False
        )
        monkeypatch.setattr(
            align03,
            "_run_post_reposition_alignment",
            lambda **kwargs: {
                "ok": True,
                "loop_status": "ALIGNMENT_COMPLETED",
                "budget": {},
                "phases": [],
                "final_measurement": {},
            },
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *a, **k: SimpleNamespace(
                completed=True, reasons=(), stage="ALIGNMENT_COMPLETED"
            ),
        )
        entry_audit_targets = []

        def fake_entry_feasibility(**kwargs):
            entry_audit_targets.append(kwargs["target"])
            return (
                SimpleNamespace(
                    ok=True, reasons=(), to_metadata=lambda: {"ok": True}
                ),
                {"source": "fixture"},
            )

        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            fake_entry_feasibility,
        )
        monkeypatch.setattr(
            align03,
            "finalize_restage_recovery",
            lambda **kwargs: (True, "ok"),
        )

        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=_valid_authorization(target),
            out_dir=tmp_path,
            measurement=measurement,
            state=state,
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=_FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )

    assert result["ok"] is True, result["reason"]
    assert len(staging_calls) == 2
    assert staging_calls[1]["current_pose"][0] == pytest.approx(1.5)
    assert staging_calls[1]["reference_xy"][0] == pytest.approx(0.0)
    assert len(replan_decisions) == 1
    decision = replan_decisions[0]
    assert decision["ok"] is True
    assert decision["source"] == "alternative_staging"
    assert decision["goal_pose"][0] == pytest.approx(6.0)
    record = result["record"]
    assert record["alternative_staging"]["to"][0] == pytest.approx(6.0)
    assert record["alternative_staging"]["source"] == "measured_pose_replan"
    assert record["relocated_alignment_target"]["reference_xy"][0] == pytest.approx(6.0)
    assert record["alternative_staging_search"]["status"] == (
        "EXECUTABLE_STAGING_FOUND"
    )
    # The old rows[:3] limit is gone: all five alternatives were evaluated.
    assert len(record["alternative_staging_attempts"]) == 5
    assert [row["ok"] for row in record["alternative_staging_attempts"]] == [
        False,
        False,
        False,
        False,
        True,
    ]
    # The post-Alignment Entry audit uses the alternative target.
    assert entry_audit_targets[-1].reference_xy[0] == pytest.approx(6.0)


def _feasibility(ok):
    return SimpleNamespace(
        ok=ok,
        reasons=() if ok else ("entry_route_not_execution_ready",),
        to_metadata=lambda: {"ok": ok},
    )


def test_post_alignment_entry_audit_uses_the_real_pose(monkeypatch):
    with _load_align("cap18_03_08_08_entry_reaudit") as align03:
        session, ego = _session(align03, x=1.0, y=2.0, yaw_deg=-90.0, dx=0.0)
        seen = {}

        def fake_evaluate(**kwargs):
            seen.update(kwargs)
            return _feasibility(True), {"source": "fresh_live_transactions"}

        monkeypatch.setattr(
            align03, "_evaluate_entry_feasibility_live", fake_evaluate
        )
        audit = align03.reaudit_entry_after_alignment(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap18-03-08-08"),
            bridge=_FakeBridge(),
            alignment_final_state={
                "x": 1.0,
                "y": 2.0,
                "yaw_rad": math.radians(-90.0),
                "speed": 0.0,
            },
        )

    assert audit["ok"] is True
    assert audit["status"] == "ENTRY_FEASIBLE"
    assert seen["pose"][0] == pytest.approx(1.0)
    assert seen["pose"][1] == pytest.approx(2.0)
    assert audit["pose_gate"]["ok"] is True


def test_post_alignment_entry_audit_rejects_a_stale_alignment_pose(monkeypatch):
    with _load_align("cap18_03_08_08_entry_stale_pose") as align03:
        session, ego = _session(align03, x=1.0, y=2.0, dx=0.0)
        called = []
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: called.append(kwargs) or (_feasibility(True), {}),
        )
        audit = align03.reaudit_entry_after_alignment(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap18-03-08-08"),
            bridge=_FakeBridge(),
            alignment_final_state={"x": 5.0, "y": 2.0, "yaw_rad": 0.0, "speed": 0.0},
        )

    assert audit["ok"] is False
    assert audit["status"] == "ALIGNMENT_POSE_MISMATCH"
    assert called == []


def test_post_alignment_entry_audit_pending_evidence(monkeypatch):
    with _load_align("cap18_03_08_08_entry_pending") as align03:
        session, ego = _session(align03, x=1.0, y=2.0, dx=0.0)
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: (
                _feasibility(False),
                {"source": "unavailable", "error": "no telemetry"},
            ),
        )
        audit = align03.reaudit_entry_after_alignment(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap18-03-08-08"),
            bridge=_FakeBridge(),
            alignment_final_state={
                "x": 1.0,
                "y": 2.0,
                "yaw_rad": 0.0,
                "speed": 0.0,
            },
        )

    assert audit["ok"] is False
    assert audit["status"] == "PENDING_EVIDENCE"


def test_post_alignment_entry_audit_requires_the_alignment_final_pose():
    with _load_align("cap18_03_08_08_entry_no_pose") as align03:
        session, ego = _session(align03, x=1.0, y=2.0, dx=0.0)
        audit = align03.reaudit_entry_after_alignment(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap18-03-08-08"),
            bridge=_FakeBridge(),
            alignment_final_state=None,
        )

    assert audit["ok"] is False
    assert audit["status"] == "ALIGNMENT_POSE_UNAVAILABLE"

def test_lateral_correction_permit_context_uses_alignment_contract(monkeypatch):
    """The lateral permit must not reference Approach-scoped tolerance names."""

    with _load_align("cap18_03_08_14_lateral") as align03:
        target = _target()
        session, ego = _session(align03, x=0.0, y=0.0, yaw_deg=0.0)
        phase = build_reposition_phases(
            _straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        )[0]
        captured = []

        def fake_drive(**kwargs):
            captured.append(kwargs)
            return {
                "phase_success": True,
                "stop_reason": "phase_endpoint",
                "records": [],
                "travelled_m": 0.0,
                "sim_seconds": 0.0,
                "safety_stop": False,
                "collision_count": 0,
            }

        monkeypatch.setattr(
            align03,
            "plan_lateral_correction",
            lambda **kwargs: SimpleNamespace(
                required=True,
                ok=True,
                phases=(phase,),
                reason=None,
                to_metadata=lambda: {},
            ),
        )
        monkeypatch.setattr(
            align03,
            "_reposition_preflight",
            lambda **kwargs: {"ok": True},
        )
        monkeypatch.setattr(align03, "_drive_reposition_phase", fake_drive)
        monkeypatch.setattr(
            align03.steering_telemetry,
            "record_configuration",
            lambda result, **kwargs: result,
        )
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda *args, **kwargs: (None, None),
            raising=False,
        )
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *args, **kwargs: (
                SimpleNamespace(
                    lateral_error_m=0.0,
                    heading_error_deg=0.0,
                    longitudinal_error_m=0.0,
                    to_metadata=lambda: {},
                ),
                {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "yaw_deg": 0.0, "speed": 0.0},
                [],
            ),
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *args, **kwargs: SimpleNamespace(
                completed=True, reasons=(), to_metadata=lambda: {}
            ),
        )
        monkeypatch.setattr(
            align03,
            "validate_phase_execution",
            lambda **kwargs: SimpleNamespace(
                ok=True, reasons=(), to_metadata=lambda: {}
            ),
        )
        bridge = _FakeBridge()
        host = _FakeHost(bridge)

        result = align03._run_lateral_correction(
            session=session,
            ego=ego,
            target=target,
            binding=SimpleNamespace(),
            measurement=SimpleNamespace(
                x=0.0,
                y=0.0,
                yaw_rad=0.0,
                lateral_error_m=0.0,
                heading_error_deg=0.0,
                longitudinal_error_m=0.0,
                reference_inside_bay=False,
                to_metadata=lambda: {},
            ),
            budget=align03.AlignmentBudget(max_rounds=4),
            collision_events=[],
            round_records=[],
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            out_dir=Path("/tmp/cap18-03-08-14"),
            telemetry={},
        )

    assert result["ok"] is True, result["reason"]
    assert captured
    assert captured[0]["terminal_position_tolerance_m"] is None
    assert captured[0]["terminal_heading_tolerance_deg"] is None
    permit = next(iter(bridge.permits.values()))
    assert permit.context["terminal_position_tolerance_m"] is None
    assert permit.context["terminal_heading_tolerance_deg"] is None


def test_align_script_has_no_undefined_names():
    import subprocess

    pytest.importorskip("pyflakes")
    script = SCRIPTS / "carla_cap07b03_align.py"
    completed = subprocess.run(
        [sys.executable, "-m", "pyflakes", str(script)],
        capture_output=True,
        text=True,
        check=False,
    )
    output = completed.stdout + completed.stderr
    assert "undefined name" not in output, output
