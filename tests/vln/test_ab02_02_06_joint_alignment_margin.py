"""AB-02-02-06: joint terminal kind defines the live/offline Alignment margin."""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from contextlib import contextmanager
from pathlib import Path

import pytest

from vln.carla.alignment_reachability import (
    alignment_region_margin_for_terminal,
    evaluate_alignment_reachability,
    terminal_residuals_for_connector,
)
from vln.carla.alignment_scene import bay11_alignment_target
from vln.carla.approach_endpoint_execution import ApproachTerminalError
from vln.carla.joint_execution import (
    joint_connector_plan_from_candidate,
    load_joint_connector_plan,
    write_joint_connector_plan,
)

REPO_ROOT = Path(__file__).resolve().parents[2]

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


def _line_candidate():
    return {
        "candidate_id": "synthetic_line_candidate",
        "connector_planner": "vln.connector.analytic",
        "feasible": True,
        "start_pose": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0},
        "staging_pose": {
            "endpoint_id": "staging",
            "x": 2.0,
            "y": 0.0,
            "yaw_rad": 0.0,
        },
        "connector": {
            "path": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            "terminal": {"kind": "LINE", "heading_change_deg": 0.0},
        },
    }


def _arc_candidate():
    # The last 1.5 m turn 28.6 deg, so the terminal is ARC, not LINE.
    path = [
        [0.0, 0.0, 0.0],
        [0.5, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.4, 0.1, 0.2],
        [1.6, 0.3, 0.5],
    ]
    return {
        "candidate_id": "synthetic_arc_candidate",
        "connector_planner": "vln.connector.analytic",
        "feasible": True,
        "start_pose": {"x": 0.0, "y": 0.0, "yaw_rad": 0.0},
        "staging_pose": {
            "endpoint_id": "staging",
            "x": 1.6,
            "y": 0.3,
            "yaw_rad": 0.5,
        },
        "connector": {
            "path": path,
            "terminal": {"kind": "ARC", "heading_change_deg": 28.6},
        },
    }


def test_line_and_arc_margins_match_the_reachability_contract() -> None:
    target = bay11_alignment_target(task_id="ab020206")
    # A staging pose that is far enough north to have correction room.
    forward = target.forward
    staging = (
        target.entry_xy[0] - forward[0] * 1.38,
        target.entry_xy[1] - forward[1] * 1.38,
        target.reference_heading_rad,
    )
    expected = {"LINE": 0.10, "ARC": 0.35}
    for kind, margin_m in expected.items():
        assert alignment_region_margin_for_terminal(kind) == margin_m
        _, residual_margin, _ = terminal_residuals_for_connector(kind)
        assert residual_margin == margin_m
        reachability = evaluate_alignment_reachability(
            target, staging, terminal_kind=kind
        )
        assert reachability.region_margin_m == margin_m


def test_unknown_terminal_kind_fails_closed() -> None:
    for value in ("NONE", "", None, "DUBINS", "HYBRID"):
        with pytest.raises(ValueError):
            alignment_region_margin_for_terminal(value)
    with pytest.raises(ValueError):
        terminal_residuals_for_connector("NONE")
    target = bay11_alignment_target(task_id="ab020206")
    forward = target.forward
    staging = (
        target.entry_xy[0] - forward[0] * 1.38,
        target.entry_xy[1] - forward[1] * 1.38,
        target.reference_heading_rad,
    )
    with pytest.raises(ValueError):
        evaluate_alignment_reachability(
            target, staging, terminal_kind="NONE"
        )


def test_joint_plan_requires_and_carries_the_terminal_kind(tmp_path) -> None:
    for candidate, kind, margin_m in (
        (_line_candidate(), "LINE", 0.10),
        (_arc_candidate(), "ARC", 0.35),
    ):
        plan = joint_connector_plan_from_candidate(candidate)
        assert plan.terminal_kind == kind
        path = write_joint_connector_plan(
            plan, tmp_path / f"joint_{kind}.json"
        )
        payload = json.loads(path.read_text(encoding="utf-8"))
        assert payload["terminal_kind"] == kind
        loaded = load_joint_connector_plan(path)
        assert loaded.terminal_kind == kind
        assert alignment_region_margin_for_terminal(
            loaded.terminal_kind
        ) == margin_m


def test_missing_unknown_or_inconsistent_terminal_is_refused() -> None:
    missing = _line_candidate()
    del missing["connector"]["terminal"]
    with pytest.raises(ValueError, match="terminal"):
        joint_connector_plan_from_candidate(missing)

    unknown = _line_candidate()
    unknown["connector"]["terminal"]["kind"] = "DUBINS"
    with pytest.raises(ValueError, match="LINE or ARC"):
        joint_connector_plan_from_candidate(unknown)

    inconsistent = _arc_candidate()
    inconsistent["connector"]["terminal"]["kind"] = "LINE"
    with pytest.raises(ValueError, match="does not match"):
        joint_connector_plan_from_candidate(inconsistent)


def test_legacy_plan_without_terminal_is_refused_at_load(tmp_path) -> None:
    plan = joint_connector_plan_from_candidate(_line_candidate())
    path = write_joint_connector_plan(plan, tmp_path / "joint.json")
    payload = json.loads(path.read_text(encoding="utf-8"))

    legacy = dict(payload)
    legacy.pop("terminal_kind")
    legacy_path = tmp_path / "legacy.json"
    legacy_path.write_text(json.dumps(legacy), encoding="utf-8")
    with pytest.raises(ApproachTerminalError) as error:
        load_joint_connector_plan(legacy_path)
    assert error.value.code == "ROUTE_PLANNING_FAILED"

    bogus = dict(payload)
    bogus["terminal_kind"] = "BOGUS"
    bogus_path = tmp_path / "bogus.json"
    bogus_path.write_text(json.dumps(bogus), encoding="utf-8")
    with pytest.raises(ApproachTerminalError):
        load_joint_connector_plan(bogus_path)

    inconsistent = dict(payload)
    inconsistent["terminal_kind"] = "ARC"
    inconsistent_path = tmp_path / "inconsistent.json"
    inconsistent_path.write_text(json.dumps(inconsistent), encoding="utf-8")
    with pytest.raises(ApproachTerminalError):
        load_joint_connector_plan(inconsistent_path)


@contextmanager
def _live_driver():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_margin_under_test"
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


@pytest.mark.parametrize(
    "candidate_factory, kind, margin_m",
    [(_line_candidate, "LINE", 0.10), (_arc_candidate, "ARC", 0.35)],
)
def test_live_policy_uses_the_same_margin_as_offline(
    candidate_factory, kind, margin_m
) -> None:
    plan = joint_connector_plan_from_candidate(candidate_factory())
    target = bay11_alignment_target(task_id="ab020206")
    forward = target.forward
    staging = (
        target.entry_xy[0] - forward[0] * 1.38,
        target.entry_xy[1] - forward[1] * 1.38,
        target.reference_heading_rad,
    )
    offline = evaluate_alignment_reachability(
        target, staging, terminal_kind=kind
    )
    with _live_driver() as module:
        policy = module._joint_alignment_policy(plan)
        # The live policy derives the margin from the loaded plan; it must not
        # keep the LINE constant as a fallback.
        assert not hasattr(module, "LINE_TRACKING_REGION_MARGIN_M")
    assert policy["terminal_kind"] == kind
    assert policy["region_margin_m"] == margin_m
    assert policy["region_margin_m"] == offline.region_margin_m
    assert policy["max_lateral_worsening_m"] == 0.10


def test_live_policy_fails_closed_for_a_plan_without_terminal() -> None:
    with _live_driver() as module:
        assert module._joint_alignment_policy(None) is None
        plan = types.SimpleNamespace(terminal_kind="NONE")
        with pytest.raises(ValueError):
            module._joint_alignment_policy(plan)
        plan = types.SimpleNamespace(terminal_kind=None)
        with pytest.raises(ValueError):
            module._joint_alignment_policy(plan)
