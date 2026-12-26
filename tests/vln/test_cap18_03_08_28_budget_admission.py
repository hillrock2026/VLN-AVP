"""CAP-18.03-08-28: budget propagation in preflight and kernel admission."""

from __future__ import annotations

import importlib.util
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.alignment_route import (
    plan_alignment_round,
    plan_endpoint_admission_violations,
)
from vln.carla.alignment_scene import bay03_alignment_target
from vln.parking.alignment import AlignmentBudget, measure_alignment

REPO_ROOT = Path(__file__).resolve().parents[2]

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
CAP25_P1 = (-3.4347, -16.2564, math.radians(-86.9262))


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_module(
    "cap18_03_08_28_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name,
        REPO_ROOT / "scripts" / "carla_cap07b03_align.py",
        nav_constants=True,
    )


def _target():
    base = bay03_alignment_target(
        task_id="cap18-03-08-28", obstacle_points=FAR_OBSTACLES
    )
    return replace(
        base,
        reference_xy=(-3.4, -16.19),
        reference_heading_rad=math.radians(-90.0),
        approach_terminal_xy=(-3.4, -16.19),
        region_x_min=-4.837246200843438,
        region_x_max=-2.65,
        region_y_min=-18.0,
        region_y_max=-11.674360360439811,
    )


def _measurement(target, pose=CAP25_P1):
    return measure_alignment(
        target,
        x=pose[0],
        y=pose[1],
        yaw_rad=pose[2],
        speed_mps=0.0,
        stopped=True,
    )


def _fake_session_ego(pose=CAP25_P1):
    ego = SimpleNamespace(
        get_transform=lambda: SimpleNamespace(
            location=SimpleNamespace(x=pose[0], y=pose[1], z=6.0),
            rotation=SimpleNamespace(
                yaw=math.degrees(pose[2]), pitch=0.0, roll=0.0
            ),
        ),
        get_velocity=lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0),
    )
    world = SimpleNamespace(
        get_snapshot=lambda: SimpleNamespace(
            frame=1, timestamp=SimpleNamespace(elapsed_seconds=0.0)
        )
    )
    session = SimpleNamespace(
        world=world,
        sim_time=lambda: 0.0,
    )
    return session, ego


def _plan_for_budget():
    target = _target()
    route = plan_alignment_round(
        target,
        _measurement(target),
        budget=AlignmentBudget(max_rounds=4),
        round_index=1,
    )
    assert route.ok
    assert route.plan.intermediate is False
    assert route.plan.length_m > 0.10
    return target, route.plan


def test_admission_requires_explicit_budget_and_checks_final_and_intermediate():
    target, plan = _plan_for_budget()

    sufficient = AlignmentBudget(max_rounds=4)
    assert plan_endpoint_admission_violations(
        target, plan, budget=sufficient
    ) == ()

    length = float(plan.length_m)
    too_short = AlignmentBudget(
        max_rounds=4, max_phase_distance_m=1.3, max_total_distance_m=length * 0.5
    )
    assert too_short.can_start_round is True
    violations = plan_endpoint_admission_violations(
        target, plan, budget=too_short
    )
    assert any(
        "phase_length_exceeds_remaining_budget" in reason
        for reason in violations
    )

    exhausted_rounds = AlignmentBudget(max_rounds=1, rounds_used=1)
    assert not exhausted_rounds.can_start_round
    assert "alignment_budget_exhausted" in plan_endpoint_admission_violations(
        target, plan, budget=exhausted_rounds
    )

    exhausted_distance = AlignmentBudget(
        max_rounds=4, max_total_distance_m=length, distance_used_m=length
    )
    assert not exhausted_distance.can_start_round
    assert "alignment_budget_exhausted" in plan_endpoint_admission_violations(
        target, plan, budget=exhausted_distance
    )

    # First round consumes the budget; the same plan as a subsequent phase
    # must no longer pass admission with the real exhausted budget.
    after_first = sufficient.record_round(length)
    later = AlignmentBudget(max_rounds=1, rounds_used=1)
    assert plan_endpoint_admission_violations(
        target, plan, budget=after_first
    ) == ()
    assert "alignment_budget_exhausted" in plan_endpoint_admission_violations(
        target, plan, budget=later
    )


def test_preflight_requires_and_enforces_current_budget(monkeypatch):
    with _load_align("cap18_03_08_28_preflight_budget") as align03:
        target, plan = _plan_for_budget()
        session, ego = _fake_session_ego()
        monkeypatch.setattr(
            align03.nav01b,
            "safety_check",
            lambda *args, **kwargs: (False, None, 6.0),
        )
        with pytest.raises(TypeError):
            align03._preflight(session, ego, target, plan)

        sufficient = AlignmentBudget(max_rounds=4)
        ok = align03._preflight(
            session, ego, target, plan, budget=sufficient
        )
        assert ok["ok"] is True, ok["reasons"]
        assert ok["budget"]["rounds_used"] == 0

        exhausted = AlignmentBudget(max_rounds=1, rounds_used=1)
        rejected = align03._preflight(
            session, ego, target, plan, budget=exhausted
        )
        assert rejected["ok"] is False
        assert any(
            "alignment_budget_exhausted" in reason
            for reason in rejected["reasons"]
        )
        # The rejected check reports the caller's exhausted budget; it does
        # not recreate a fresh default budget.
        assert rejected["budget"]["rounds_used"] == 1
        assert rejected["budget"]["max_rounds"] == 1

        short_distance = AlignmentBudget(
            max_rounds=4,
            max_total_distance_m=float(plan.length_m) * 0.5,
        )
        rejected_distance = align03._preflight(
            session, ego, target, plan, budget=short_distance
        )
        assert rejected_distance["ok"] is False
        assert any(
            "phase_length_exceeds_remaining_budget" in reason
            for reason in rejected_distance["reasons"]
        )


def test_kernel_admission_requires_and_enforces_current_budget():
    with _load_align("cap18_03_08_28_kernel_budget") as align03:
        target, plan = _plan_for_budget()
        session, ego = _fake_session_ego()
        exhausted = AlignmentBudget(max_rounds=1, rounds_used=1)
        with pytest.raises(TypeError):
            align03._run_round_via_kernel(
                session=session,
                ego=ego,
                target=target,
                plan=plan,
                host_client=None,
                bridge=None,
                round_index=2,
                baseline_collisions=0,
                collision_events=[],
            )
        rejected = align03._run_round_via_kernel(
            session=session,
            ego=ego,
            target=target,
            plan=plan,
            host_client=None,
            bridge=None,
            round_index=2,
            baseline_collisions=0,
            collision_events=[],
            budget=exhausted,
        )
        assert rejected["ok"] is False
        assert rejected["kernel"]["called"] is False
        assert rejected["kernel"]["budget"]["rounds_used"] == 1
        assert "alignment_budget_exhausted" in rejected["error"]
        assert rejected["execution"] is None

        short_distance = AlignmentBudget(
            max_rounds=4,
            max_total_distance_m=float(plan.length_m) * 0.5,
        )
        rejected_distance = align03._run_round_via_kernel(
            session=session,
            ego=ego,
            target=target,
            plan=plan,
            host_client=None,
            bridge=None,
            round_index=1,
            baseline_collisions=0,
            collision_events=[],
            budget=short_distance,
        )
        assert rejected_distance["ok"] is False
        assert rejected_distance["kernel"]["called"] is False
        assert "phase_length_exceeds_remaining_budget" in rejected_distance[
            "error"
        ]
