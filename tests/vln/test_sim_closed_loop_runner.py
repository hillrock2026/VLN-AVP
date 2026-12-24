"""Offline tests for the simple simulation_development closed-loop runner."""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
OBSTACLES_FILE = REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"


_SCRIPT_DEPENDENCIES = (
    "carla_cap07b04_entry",
    "carla_cap07b05_refine",
    "carla_cap07b06_final_verify",
    "carla_parking_nav",
    "carla_vln_bind_target",
)


@contextmanager
def _load_runner():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    fake_carla = types.ModuleType("carla")
    for name in ("Location", "Rotation", "Transform", "VehicleControl", "Vector3D"):
        setattr(fake_carla, name, type(name, (), {}))
    sys.modules["carla"] = fake_carla
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_sim_parking_loop_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name, SCRIPTS / "carla_sim_parking_loop.py"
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


def _obstacles() -> tuple[tuple[float, float], ...]:
    import json

    payload = json.loads(OBSTACLES_FILE.read_text(encoding="utf-8"))
    return tuple((float(p[0]), float(p[1])) for p in payload["obstacle_points"])


def test_simulation_runner_requires_explicit_simulation_motion(tmp_path):
    with _load_runner() as runner:
        with pytest.raises(SystemExit):
            runner.main(
                [
                    "--run-mode",
                    "simulation_development",
                    "--output-dir",
                    str(tmp_path / "no-motion"),
                ]
            )
        with pytest.raises(SystemExit):
            runner.main(
                [
                    "--run-mode",
                    "production_execution",
                    "--simulation-motion",
                    "--output-dir",
                    str(tmp_path / "wrong-mode"),
                ]
            )


def test_entry_route_check_uses_physical_limits_not_closed_loop_evidence():
    with _load_runner() as runner:
        profile = require_target_profile("bay03", "park_slot")
        obstacles = _obstacles()
        target = profile.alignment_target(task_id="sim", obstacle_points=obstacles)
        pose = (
            target.reference_xy[0],
            target.reference_xy[1],
            target.reference_heading_rad,
        )
        route, audit = build_bay03_entry_route(
            task_id="sim",
            actual_pose=pose,
            obstacle_points=obstacles,
        )
        check = runner._entry_route_check(
            route=route,
            audit=audit,
            actual_pose=pose,
            budget=EntryBudget(),
        )
        assert check["ok"] is True
        assert check["reasons"] == []
        assert check["max_commandable_steer_deg"] == pytest.approx(
            math.degrees(math.radians(45.0)) * 0.9
        )
        assert check["required_steer_deg"] <= check["max_commandable_steer_deg"]
        assert check["tracking_preview"]["ok"] is True
        assert (
            check["tracking_preview"]["min_obstacle_clearance_m"]
            >= 0.20
        )


def test_entry_route_check_rejects_obstacle_on_swept_path():
    with _load_runner() as runner:
        profile = require_target_profile("bay03", "park_slot")
        obstacles = tuple(_obstacles()) + ((-4.0, -18.6),)
        target = profile.alignment_target(task_id="sim", obstacle_points=obstacles)
        pose = (
            target.reference_xy[0],
            target.reference_xy[1],
            target.reference_heading_rad,
        )
        route, audit = build_bay03_entry_route(
            task_id="sim",
            actual_pose=pose,
            obstacle_points=obstacles,
        )
        check = runner._entry_route_check(
            route=route,
            audit=audit,
            actual_pose=pose,
            budget=EntryBudget(),
        )
        assert check["ok"] is False
        assert any("clearance" in reason for reason in check["reasons"])


def test_abort_guard_fails_closed_when_requested():
    with _load_runner() as runner:
        from vln.carla.operator_abort import OperatorAbortChannel

        channel = OperatorAbortChannel(source="test")
        guard = runner._AbortGuard(channel)
        assert guard.check() is None
        channel.request("operator_input:abort", source="operator_stdin")
        reason = guard.check()
        assert reason is not None
        assert "operator_abort_requested" in reason


def test_live_parking_simulation_mode_delegates_to_closed_loop_runner(
    monkeypatch, tmp_path
):
    from test_cap18_03_08_40a_r1_authorization_boundary import (
        _load_live_parking,
    )

    captured = {}
    with _load_live_parking() as live:
        def fake_run(command, cwd=None, env=None):
            captured["command"] = list(command)
            return SimpleNamespace(returncode=0)

        monkeypatch.setattr(live.subprocess, "run", fake_run)
        code = live._run_development_planning_delegate(
            args=SimpleNamespace(
                host="127.0.0.1",
                port=2000,
                session_id="sim-test",
                max_new_tokens=4096,
                model_timeout=240.0,
                binding_recovery_max_views=4,
                binding_recovery_min_vacant=2,
                scenario_config=str(
                    REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"
                ),
                target_binding_json=None,
            ),
            scenario=SimpleNamespace(to_dict=lambda: {}),
            output=tmp_path / "sim",
            instruction="请将车辆停入左侧靠近出口的空闲车位",
            runtime_policy=live.runtime_policy_for_mode("simulation_development"),
            simulation_motion=True,
        )
    assert code == 0
    command = captured["command"]
    assert command[1].endswith("scripts/carla_sim_parking_loop.py")
    assert "--simulation-motion" in command
    assert "--run-mode" in command
    assert command[command.index("--run-mode") + 1] == "simulation_development"
    assert "--live-planning" not in command
