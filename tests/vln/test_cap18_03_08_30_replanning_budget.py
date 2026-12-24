"""CAP-18.03-08-30 WP1: replanning joint budget closure regression tests.

Pure offline tests: synthetic plans, fake host/bridge only. No CARLA server,
Agent-Kernel Session, Permit, HMAC, or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import alignment_authorization_from_metadata
from vln.carla.reposition_maneuvers import (
    REASON_BUDGET,
    plan_reposition,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
TELEMETRY = {
    "evidence_valid": True,
    "support_envelope_deg": 32.0,
    "forward_support_status": "MEASURED_AND_SUPPORTED",
    "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
    "reverse_support_envelope_deg": None,
}


@dataclass(frozen=True)
class _RelocatableTarget:
    task_id: str = "cap30-test"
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
        return {"bay_id": self.bay_id, "slot_node_id": self.slot_node_id}


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_module(
    "cap18_03_08_30_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name, SCRIPTS / "carla_cap07b03_align.py", nav_constants=True
    )


def _valid_authorization(target):
    identity = {
        "task_id": "cap07b-03",
        "target_id": getattr(target, "target_id", "bay03"),
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "approach_node_id": getattr(target, "approach_node_id", "park_entry"),
    }
    return alignment_authorization_from_metadata(
        {
            "schema": "vln.parking.alignment_authorization.v1",
            "authorization_id": "a" * 64,
            "entry_authorization_id": "b" * 64,
            "entry_observation_image_hashes": ["hash-a", "hash-b"],
            "decision": "ALIGNMENT_AUTHORIZED",
            "reason": "cap30 fixture",
            "created_at": "2026-01-01T00:00:00+00:00",
            "expires_at": "2099-01-01T00:00:00+00:00",
            "consumed_at": "2026-01-01T00:00:01+00:00",
            "revoked": False,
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
    )


def _plan(
    start=(0.0, 0.0, 0.0),
    goal=(12.0, 0.0, 0.0),
    *,
    path_length=None,
    entry_length=9.0,
    joint_budget_m=None,
    prefer=(),
):
    return plan_reposition(
        start_pose=start,
        goal_pose=goal,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        entry_route_length_m=entry_length,
        total_budget_m=15.0,
        alignment_budget_m=6.0,
        joint_budget_m=joint_budget_m,
        required_clearance_m=0.20,
        boundary_clearance_m=0.10,
        telemetry=TELEMETRY,
        radius_factors=(2.0,),
        max_candidates=40,
        prefer_topologies=prefer or ("FORWARD_STRAIGHT",),
    )


class _Phase:
    def __init__(self, index, start, end, length, direction="FORWARD"):
        self.phase_index = index
        self.direction = direction
        self.reverse = direction == "REVERSE"
        self.points = ((start[0], start[1]), (end[0], end[1]))
        self.start_pose = tuple(start)
        self.end_pose = tuple(end)
        self.length_m = float(length)
        self.start_station_m = 0.0
        self.end_station_m = float(length)

    def to_metadata(self):
        return {
            "phase_index": self.phase_index,
            "direction": self.direction,
            "length_m": self.length_m,
        }


class _Maneuver:
    def __init__(self, maneuver_id, start, goal, path_length, phases):
        self.maneuver_id = maneuver_id
        self.topology = "TEST"
        self.start_pose = tuple(start)
        self.goal_pose = tuple(goal)
        self.path_length_m = float(path_length)
        self.gear_sequence = ("FORWARD",)
        self.points = ((start[0], start[1]), (goal[0], goal[1]))
        self.directions = ("FORWARD",)
        self._phases = tuple(phases)

    def to_metadata(self):
        return {
            "maneuver_id": self.maneuver_id,
            "path_length_m": self.path_length_m,
        }


def _synthetic_plan(
    plan_id,
    start,
    goal,
    path_length,
    *,
    phases=None,
    total_budget_m=None,
):
    if phases is None:
        phases = [_Phase(0, start, goal, path_length)]
    maneuver = _Maneuver(plan_id, start, goal, path_length, phases)
    selected = SimpleNamespace(
        maneuver=maneuver,
        total_budget_m=(
            float(path_length)
            if total_budget_m is None
            else float(total_budget_m)
        ),
    )
    return SimpleNamespace(
        ok=True,
        reasons=(),
        selected=selected,
        to_metadata=lambda: {"maneuver_id": plan_id},
    )


class _FakeBridge:
    def __init__(self):
        self.handler = None
        self.permits = {}
        self.transactions = {}
        self.revision = 0

    def set_handler(self, handler):
        self.handler = handler

    def register_permit(self, *, request_id, intent_id, target, payload, context=None):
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
            "status": "completed" if vehicle.get("phase_success") else "failed",
            "vehicle": vehicle,
        }
        return SimpleNamespace(
            request_id=request.request_id,
            context_revision=self.bridge.revision,
            execution_status=(
                "completed" if vehicle.get("phase_success") else "failed"
            ),
        )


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


def _run_executor(
    align03,
    monkeypatch,
    *,
    plan,
    holder,
    driver,
    replan=None,
    max_replans=0,
    total_budget_m=21.0,
):
    bridge = _FakeBridge()
    host = _FakeHost(bridge)
    session = SimpleNamespace(brake_to_stop=lambda ego, max_ticks=100: None)
    ego = SimpleNamespace()
    monkeypatch.setattr(align03, "_state", lambda *a, **k: dict(holder))
    monkeypatch.setattr(
        align03, "_reposition_preflight", lambda **kwargs: {"ok": True}
    )
    monkeypatch.setattr(
        align03, "_drive_reposition_phase", lambda **kwargs: driver(kwargs)
    )
    monkeypatch.setattr(
        align03.steering_telemetry,
        "record_configuration",
        lambda result, **kwargs: result,
    )
    monkeypatch.setattr(
        align03.nav01e,
        "_validate_kernel_correlation",
        lambda *a, **k: (None, None),
        raising=False,
    )
    original_build = align03.build_reposition_phases

    def fake_build(maneuver):
        phases = getattr(maneuver, "_phases", None)
        if phases is not None:
            return list(phases)
        return original_build(maneuver)

    monkeypatch.setattr(align03, "build_reposition_phases", fake_build)
    result = align03.execute_reposition_plan(
        session=session,
        ego=ego,
        target=_target(),
        plan=plan,
        host_client=host,
        bridge=bridge,
        out_dir=Path("/tmp/cap18-03-08-30"),
        request_prefix="cap30-rep",
        session_id="sess-30",
        task_id="task-30",
        parking_context={},
        collision_events=[],
        replan=replan,
        max_replans=max_replans,
        total_budget_m=total_budget_m,
        phase_label="reposition",
    )
    return result, host, bridge


# --------------------------------------------------------------------------- #
# Case A: initial planning does not double-count the Alignment grace
# --------------------------------------------------------------------------- #
def test_case_a_initial_joint_planning_uses_15_plus_6_not_double_grace():
    # 12 m reposition + 9 m Entry = 21 m exactly: accepted at the initial joint cap.
    plan_ok = _plan(
        start=(0.0, 0.0, 0.0),
        goal=(12.0, 0.0, 0.0),
        entry_length=9.0,
    )
    assert plan_ok.ok, plan_ok.reasons
    assert plan_ok.selected.maneuver.path_length_m == pytest.approx(12.0)
    assert plan_ok.selected.total_budget_m == pytest.approx(21.0)
    assert plan_ok.selected.remaining_budget_m == pytest.approx(0.0)
    assert plan_ok.search_space["joint_budget_m"] == pytest.approx(21.0)

    # 12 m reposition + 10 m Entry = 22 m: must be rejected. A double-counted
    # grace (27 m) would wrongly admit it.
    plan_over = _plan(
        start=(0.0, 0.0, 0.0),
        goal=(12.0, 0.0, 0.0),
        entry_length=10.0,
    )
    assert plan_over.ok is False
    codes = set(plan_over.search_space.get("rejection_reason_codes") or ())
    assert REASON_BUDGET in codes
    assert any(
        reason.startswith("joint_budget:22.000m>21.000m")
        for reason in plan_over.reasons
    ), plan_over.reasons


def test_plan_reposition_rejects_joint_budget_larger_than_initial_envelope():
    with pytest.raises(ValueError, match="joint_budget_m must not exceed"):
        _plan(joint_budget_m=21.1)


# --------------------------------------------------------------------------- #
# Case B: a recoverable failure uses the real remaining joint budget
# --------------------------------------------------------------------------- #
def test_case_b_recoverable_failure_reports_remaining_joint_budget(monkeypatch):
    with _load_align("cap30_replan_budget_case_b") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (12.0, 0.0, 0.0), 12.0
        )
        budgets = []

        def driver(kwargs):
            holder.update({"x": 5.0, "frame": 2})
            return {
                "status": "failed",
                "stop_reason": "route_deviation",
                "recoverable": True,
                "safety_stop": False,
                "phase_success": False,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": 5.0,
                "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            budgets.append(float(remaining_budget_m))
            return {
                "ok": False,
                "failure_class": "test_stop",
                "reason": "capture_only",
            }

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is False
    assert budgets == [pytest.approx(16.0)]
    assert len(host.requests) == 1
    assert result["total_moved_m"] == pytest.approx(5.0)


# --------------------------------------------------------------------------- #
# Case C: replanned Restaging + Entry exceeding the remaining joint budget
# --------------------------------------------------------------------------- #
def test_case_c_replan_combined_budget_over_remaining_is_rejected(monkeypatch):
    # Planner level: 8 m restage + 9 m Entry = 17 m > 16 m remaining.
    plan = _plan(
        start=(0.0, 0.0, 0.0),
        goal=(8.0, 0.0, 0.0),
        entry_length=9.0,
        joint_budget_m=16.0,
    )
    assert plan.ok is False
    assert any(
        reason.startswith("joint_budget:17.000m>16.000m")
        for reason in plan.reasons
    ), plan.reasons

    # Executor level: the maneuver itself is 8 m <= 16 m remaining, but the
    # combined plan budget (8 m restage + 8 m Entry = 16? use 17) exceeds it.
    with _load_align("cap30_replan_budget_case_c") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (12.0, 0.0, 0.0), 12.0
        )
        replans = []

        def driver(kwargs):
            holder.update({"x": 5.0, "frame": 2})
            return {
                "status": "failed",
                "stop_reason": "route_deviation",
                "recoverable": True,
                "safety_stop": False,
                "phase_success": False,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": 5.0,
                "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append((pose, remaining_budget_m))
            new_plan = _synthetic_plan(
                "replanned",
                pose,
                (13.0, 0.0, 0.0),
                8.0,
                total_budget_m=17.0,
            )
            return {"ok": True, "plan": new_plan}

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "budget_exhausted"
    assert "joint=17.000m>16.000m" in result["reason"]
    assert len(replans) == 1
    assert len(host.requests) == 1


# --------------------------------------------------------------------------- #
# Case D: exact remaining-budget boundary is admitted
# --------------------------------------------------------------------------- #
def test_case_d_replan_exactly_equal_to_remaining_joint_budget_is_accepted(
    monkeypatch,
):
    plan = _plan(
        start=(0.0, 0.0, 0.0),
        goal=(8.0, 0.0, 0.0),
        entry_length=8.0,
        joint_budget_m=16.0,
    )
    assert plan.ok is True, plan.reasons
    assert plan.selected.total_budget_m == pytest.approx(16.0)
    assert plan.selected.remaining_budget_m == pytest.approx(0.0)

    with _load_align("cap30_replan_budget_case_d") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (12.0, 0.0, 0.0), 12.0
        )
        calls = []

        def driver(kwargs):
            calls.append(kwargs["phase"].length_m)
            if len(calls) == 1:
                holder.update({"x": 5.0, "frame": 2})
                return {
                    "status": "failed",
                    "stop_reason": "route_deviation",
                    "recoverable": True,
                    "safety_stop": False,
                    "phase_success": False,
                    "stopped": True,
                    "collision_count": 0,
                    "travelled_m": 5.0,
                    "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                    "post_state": {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                }
            holder.update({"x": 13.0, "frame": 3})
            return {
                "status": "completed",
                "stop_reason": "phase_endpoint",
                "recoverable": False,
                "safety_stop": False,
                "phase_success": True,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": kwargs["phase"].length_m,
                "pre_state": {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 13.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            new_plan = _synthetic_plan(
                "replanned",
                pose,
                (13.0, 0.0, 0.0),
                8.0,
                total_budget_m=16.0,
            )
            return {"ok": True, "plan": new_plan}

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is True, result["reason"]
    assert result["total_moved_m"] == pytest.approx(13.0)
    assert len(host.requests) == 2


# --------------------------------------------------------------------------- #
# Case E: insufficient remaining budget fails closed
# --------------------------------------------------------------------------- #
def test_case_e_insufficient_remaining_budget_fails_closed(monkeypatch):
    with _load_align("cap30_replan_budget_case_e") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (12.0, 0.0, 0.0), 12.0
        )
        replans = []

        def driver(kwargs):
            holder.update({"x": 20.98, "frame": 2})
            return {
                "status": "failed",
                "stop_reason": "route_deviation",
                "recoverable": True,
                "safety_stop": False,
                "phase_success": False,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": 20.98,
                "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 20.98, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append(remaining_budget_m)
            return {"ok": False, "reason": "must_not_be_called"}

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "budget_exhausted"
    assert "recovery_budget_exhausted" in result["reason"]
    assert replans == []
    assert len(host.requests) == 1


# --------------------------------------------------------------------------- #
# Case F: missing or untrusted actual traveled distance fails closed
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    "raw_value",
    [None, "5.0", float("nan"), float("inf"), -0.1, True, object()],
)
def test_case_f_untrusted_recoverable_distance_fails_closed(monkeypatch, raw_value):
    with _load_align(f"cap30_replan_budget_case_f_{type(raw_value).__name__}") as align03:
        holder = {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 2}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (12.0, 0.0, 0.0), 12.0
        )
        replans = []

        def driver(kwargs):
            return {
                "status": "failed",
                "stop_reason": "route_deviation",
                "recoverable": True,
                "safety_stop": False,
                "phase_success": False,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": raw_value,
                "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 5.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            replans.append(remaining_budget_m)
            return {"ok": False, "reason": "must_not_be_called"}

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "budget_unverifiable"
    assert "travelled_distance_unavailable" in result["reason"]
    assert replans == []
    assert len(host.requests) == 1


def test_case_f_missing_distance_on_success_phase_fails_closed(monkeypatch):
    with _load_align("cap30_replan_budget_case_f_success") as align03:
        holder = {"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 2}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 1.0
        )

        def driver(kwargs):
            return {
                "status": "completed",
                "stop_reason": "phase_endpoint",
                "recoverable": False,
                "safety_stop": False,
                "phase_success": True,
                "stopped": True,
                "collision_count": 0,
                "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            total_budget_m=15.0,
        )

    assert result["ok"] is False
    assert result["failure_class"] == "budget_unverifiable"
    assert len(host.requests) == 1


# --------------------------------------------------------------------------- #
# Case G: multi-phase movement accumulates each phase exactly once
# --------------------------------------------------------------------------- #
def test_case_g_multiphase_distance_accumulates_once_per_phase(monkeypatch):
    with _load_align("cap30_replan_budget_case_g") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        phases = [
            _Phase(0, (0.0, 0.0, 0.0), (0.7, 0.0, 0.0), 0.7),
            _Phase(1, (0.7, 0.0, 0.0), (1.5, 0.0, 0.0), 0.8),
        ]
        initial = _synthetic_plan(
            "initial",
            (0.0, 0.0, 0.0),
            (1.5, 0.0, 0.0),
            1.5,
            phases=phases,
        )

        def driver(kwargs):
            phase = kwargs["phase"]
            previous = holder["x"]
            holder.update({"x": previous + phase.length_m, "frame": phase.phase_index + 2})
            return {
                "status": "completed",
                "stop_reason": "phase_endpoint",
                "recoverable": False,
                "safety_stop": False,
                "phase_success": True,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": phase.length_m,
                "pre_state": {
                    "x": previous,
                    "y": 0.0,
                    "yaw_rad": 0.0,
                    "speed": 0.0,
                },
                "post_state": {
                    "x": holder["x"],
                    "y": 0.0,
                    "yaw_rad": 0.0,
                    "speed": 0.0,
                },
            }

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            total_budget_m=15.0,
        )

    assert result["ok"] is True, result["reason"]
    assert result["total_moved_m"] == pytest.approx(1.5)
    assert len(result["attempts"]) == 2
    assert len(host.requests) == 2


# --------------------------------------------------------------------------- #
# Case H: repeated recovery never re-adds grace or double-deducts history
# --------------------------------------------------------------------------- #
def test_case_h_repeated_recovery_keeps_one_shared_remaining_budget(monkeypatch):
    with _load_align("cap30_replan_budget_case_h") as align03:
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        initial = _synthetic_plan(
            "initial", (0.0, 0.0, 0.0), (0.5, 0.0, 0.0), 0.5
        )
        budgets = []
        calls = []

        def driver(kwargs):
            calls.append(kwargs["phase"].length_m)
            if len(calls) == 1:
                holder.update({"x": 0.2, "frame": 2})
                return {
                    "status": "failed",
                    "stop_reason": "route_deviation",
                    "recoverable": True,
                    "safety_stop": False,
                    "phase_success": False,
                    "stopped": True,
                    "collision_count": 0,
                    "travelled_m": 0.2,
                    "pre_state": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                    "post_state": {"x": 0.2, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                }
            if len(calls) == 2:
                holder.update({"x": 0.4, "frame": 3})
                return {
                    "status": "failed",
                    "stop_reason": "route_deviation",
                    "recoverable": True,
                    "safety_stop": False,
                    "phase_success": False,
                    "stopped": True,
                    "collision_count": 0,
                    "travelled_m": 0.2,
                    "pre_state": {"x": 0.2, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                    "post_state": {"x": 0.4, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                }
            holder.update({"x": 0.5, "frame": 4})
            return {
                "status": "completed",
                "stop_reason": "phase_endpoint",
                "recoverable": False,
                "safety_stop": False,
                "phase_success": True,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": 0.1,
                "pre_state": {"x": 0.4, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                "post_state": {"x": 0.5, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
            }

        def replan(pose, remaining_budget_m, goal_pose):
            budgets.append(float(remaining_budget_m))
            path_length = 0.5 - float(pose[0])
            new_plan = _synthetic_plan(
                f"replan-{len(budgets)}",
                pose,
                (0.5, 0.0, 0.0),
                path_length,
                total_budget_m=path_length,
            )
            return {"ok": True, "plan": new_plan}

        result, host, _bridge = _run_executor(
            align03,
            monkeypatch,
            plan=initial,
            holder=holder,
            driver=driver,
            replan=replan,
            max_replans=2,
            total_budget_m=21.0,
        )

    assert result["ok"] is True, result["reason"]
    assert budgets == [pytest.approx(20.8), pytest.approx(20.6)]
    assert result["total_moved_m"] == pytest.approx(0.5)
    assert len(host.requests) == 3


# --------------------------------------------------------------------------- #
# Production recovery callback: remaining joint envelope, no double grace
# --------------------------------------------------------------------------- #
def test_production_replan_callback_uses_joint_budget_without_second_grace(
    monkeypatch, tmp_path
):
    with _load_align("cap30_production_replan_budget") as align03:
        target = _RelocatableTarget()
        holder = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 1}
        evidence = SimpleNamespace(
            support_envelope_deg=32.0,
            source_id="fixture",
            captured_at="2026-12-15T00:00:00+00:00",
        )
        validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            reasons=(),
            to_metadata=lambda: {
                "valid": True,
                "live_eligible": True,
                "reasons": [],
            },
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (evidence, {"source": "fixture"}),
        )
        monkeypatch.setattr(
            align03,
            "_entry_expectation",
            lambda *a, **k: SimpleNamespace(),
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: validity,
        )
        monkeypatch.setattr(align03, "_state", lambda *a, **k: dict(holder))
        monkeypatch.setattr(
            align03,
            "_reposition_preflight",
            lambda **kwargs: {"ok": True},
        )
        selector_calls = {"count": 0}

        def fake_selector(**kwargs):
            selector_calls["count"] += 1
            if selector_calls["count"] == 1:
                return (
                    SimpleNamespace(
                        target_pose=(0.0, 0.0),
                        target_heading_rad=0.0,
                        bay_polygon=FAR_BAY,
                        footprint=PARKING_FOOTPRINT,
                    ),
                    {"ok": False},
                )
            raise RuntimeError("test selector unavailable")

        monkeypatch.setitem(
            align03.ENTRY_ROUTE_SELECTORS,
            (target.bay_id, target.slot_node_id),
            fake_selector,
        )
        row = {
            "pose": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
            "route_length_m": 9.0,
            "candidate_id": "c1",
            "family": "test",
            "required_steer_deg": 5.0,
            "distance_from_current_m": 1.0,
        }

        def fake_staging_search(**kwargs):
            return {
                "status": "EXECUTABLE_STAGING_FOUND",
                "candidates": [row],
                "search_bounds": {},
                "executable_pose_count": 1,
                "candidates_returned": 1,
                "candidate_capacity": None,
                "candidates_truncated": False,
            }

        monkeypatch.setattr(
            align03, "find_executable_entry_staging_pose", fake_staging_search
        )
        selected_plan = _synthetic_plan(
            "selected",
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            1.0,
            total_budget_m=10.0,
        )
        selection = SimpleNamespace(
            status="ROBUST_EXECUTABLE",
            termination_reason="robust_found",
            robust=True,
            robust_candidates=(
                SimpleNamespace(
                    row=row,
                    plan=selected_plan,
                    pose=(1.0, 0.0, 0.0),
                    joint=SimpleNamespace(status="ROBUST_EXECUTABLE"),
                ),
            ),
            to_metadata=lambda: {"status": "ROBUST_EXECUTABLE"},
        )
        monkeypatch.setattr(
            align03,
            "select_robust_staging",
            lambda **kwargs: selection,
        )
        plan_calls = []

        def fake_plan_reposition(**kwargs):
            plan_calls.append(dict(kwargs))
            return SimpleNamespace(
                ok=False,
                reasons=("test_plan_rejected",),
                selected=None,
                to_metadata=lambda: {"ok": False},
            )

        monkeypatch.setattr(align03, "plan_reposition", fake_plan_reposition)
        decisions = []

        def spy_execute(**kwargs):
            decisions.append(
                kwargs["replan"]((2.0, 0.0, 0.0), 16.0, (1.0, 0.0, 0.0))
            )
            decisions.append(
                kwargs["replan"]((2.0, 0.0, 0.0), None, (1.0, 0.0, 0.0))
            )
            return {
                "ok": False,
                "reason": "test_stop",
                "failure_class": "test_stop",
                "record": {},
                "attempts": [],
                "recoveries": [],
                "replan_count": 0,
                "total_moved_m": 0.0,
                "state": dict(holder),
                "trace_poses": [],
                "goal_pose": (1.0, 0.0, 0.0),
            }

        monkeypatch.setattr(
            align03, "execute_reposition_plan", spy_execute
        )
        measurement = SimpleNamespace(to_metadata=lambda: {})
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *a, **k: (measurement, dict(holder), []),
        )
        monkeypatch.setattr(align03, "verify_alignment", lambda *a, **k: None)
        original_build = align03.build_reposition_phases

        def fake_build(maneuver):
            phases = getattr(maneuver, "_phases", None)
            if phases is not None:
                return list(phases)
            return original_build(maneuver)

        monkeypatch.setattr(align03, "build_reposition_phases", fake_build)
        outcome = align03._execute_wide_reposition_recovery(
            session=SimpleNamespace(),
            ego=SimpleNamespace(),
            target=target,
            binding=None,
            authorization=_valid_authorization(target),
            out_dir=tmp_path,
            measurement=measurement,
            state=dict(holder),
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

    assert plan_calls, (
        "production replan must consult plan_reposition",
        outcome.get("reason"),
        outcome.get("record"),
    )
    budget_kwargs = plan_calls[0]
    assert budget_kwargs["total_budget_m"] == pytest.approx(15.0)
    assert budget_kwargs["alignment_budget_m"] == pytest.approx(6.0)
    assert budget_kwargs["joint_budget_m"] == pytest.approx(16.0)
    assert budget_kwargs["entry_route_length_m"] == pytest.approx(9.0)
    # Missing remaining budget fails closed before planning.
    assert decisions[1]["ok"] is False
    assert decisions[1]["failure_class"] == "budget_unverifiable"
