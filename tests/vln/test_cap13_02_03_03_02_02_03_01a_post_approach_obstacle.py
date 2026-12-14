"""CAP-13-02-03-03-02-02-03-01A: post-approach dynamic obstacle injection.

Offline only: no CARLA process, no Actor spawn and no vehicle motion. Covers
the CLI validation of the injection request, the approach-complete/stopped
gating, the wiring that injects before the decision observation and reuses
``_spawn_demo_obstacle``/``session.actors``/the session cleanup, and the
offline position analysis of the recommended bay-03 candidate against the
production geometry and planning functions.

The runner script is imported with a faked ``carla`` module (the same
pattern as ``test_carla_parking_dock_script.py``), and the CLI cases call
its ``main()`` in-process: argument validation happens before any simulator
access, so the whole file runs without a CARLA wheel.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import (
    generate_approach_endpoints,
    evaluate_approach_endpoint,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.parking_geometry import footprint_clearance
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.target_region_capture import build_target_region_spec
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
NAVIGATE = REPO_ROOT / "scripts" / "carla_vln_navigate.py"
GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
SCENARIO = REPO_ROOT / "configs/cap12_w7_yaw90_scenario.json"

#: Recommended bay-03 candidate: inside the observed region (north margin
#: band), outside the painted bay, clear of the static probe obstacles, a
#: real Entry-clearance influence (0.858 -> 0.620 m) with every staging
#: candidate still feasible. Derived with the production functions below,
#: not from a model answer.
CANDIDATE_X = -9.0
CANDIDATE_Y = -19.4
CANDIDATE_YAW_DEG = 90.0

#: Recorded trafficcone01 bounding-box half extents (carla-demo-04b
#: mid-segment obstacle evidence); the offline planning analysis uses them
#: as the cone's clearance points, exactly like the live mechanism does.
CONE_HALF_ALONG = 0.34
CONE_HALF_ACROSS = 0.583

#: The production physical-obstacle guard used while driving.
OBSTACLE_GUARD_M = 0.20


def _load_runner_module():
    """Import the graph-parking script with a fake ``carla`` module."""

    fake = types.ModuleType("carla")
    fake.Location = type("Location", (), {"__init__": lambda self, x=0.0, y=0.0, z=0.0: None})
    fake.Rotation = type("Rotation", (), {"__init__": lambda self, pitch=0.0, yaw=0.0, roll=0.0: None})
    fake.Transform = type("Transform", (), {"__init__": lambda self, location=None, rotation=None: None})
    fake.VehicleControl = type("VehicleControl", (), {"__init__": lambda self, **kw: None})
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake
    try:
        spec = importlib.util.spec_from_file_location(
            "cap130102_graph_parking_under_test", RUNNER
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


def _cone_points(x: float, y: float, yaw_deg: float) -> tuple[tuple[float, float], ...]:
    yaw = math.radians(yaw_deg)
    cos, sin = math.cos(yaw), math.sin(yaw)
    return tuple(
        (
            x + cos * CONE_HALF_ALONG * step_x - sin * CONE_HALF_ACROSS * step_y,
            y + sin * CONE_HALF_ALONG * step_x + cos * CONE_HALF_ACROSS * step_y,
        )
        for step_x in (-1.0, 1.0)
        for step_y in (-1.0, 1.0)
    )


def _point_in_polygon(poly: tuple, px: float, py: float) -> bool:
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > py) != (yj > py) and px < (xj - xi) * (py - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _probe_points() -> tuple[tuple[float, float], ...]:
    payload = json.loads(GEOMETRY_PROBE.read_text(encoding="utf-8"))
    return tuple((float(p[0]), float(p[1])) for p in payload["obstacle_points"])


def _feasible_ids(obstacle_points) -> list[str]:
    target = bay03_alignment_target(
        task_id="cap13-01-02", obstacle_points=tuple(obstacle_points)
    )
    evaluations = [
        evaluate_approach_endpoint(endpoint, target=target, task_id="cap13-01-02")
        for endpoint in generate_approach_endpoints(target)
    ]
    return [ev.endpoint.endpoint_id for ev in evaluations if ev.ok]


def _entry_audit(obstacle_points) -> dict:
    target = bay03_alignment_target(
        task_id="cap13-01-02", obstacle_points=tuple(obstacle_points)
    )
    pose = (
        target.reference_xy[0],
        target.reference_xy[1],
        target.reference_heading_rad,
    )
    _, audit = build_bay03_entry_route(
        task_id="cap13-01-02",
        actual_pose=pose,
        obstacle_points=tuple(obstacle_points),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    return audit


# ----------------------------------------------------------------------
# CLI: parameter parsing and unsafe-configuration rejection
# ----------------------------------------------------------------------


@pytest.fixture()
def runner(capsys):
    module = _load_runner_module()
    yield module
    capsys.readouterr()


def _expect_cli_error(runner, capsys, *extra: str) -> str:
    with pytest.raises(SystemExit) as raised:
        runner.main(
            ["--scenario-config", str(SCENARIO), *extra]
        )
    assert raised.value.code == 2
    return capsys.readouterr().err


def test_cli_rejects_half_a_position(runner, capsys):
    message = _expect_cli_error(
        runner, capsys, "--post-approach-obstacle-x", "-9.0"
    )
    assert "must be given together" in message


def test_cli_rejects_z_outside_the_spawn_band(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-9.0",
        "--post-approach-obstacle-y", "-19.4",
        "--post-approach-obstacle-z", "9.0",
    )
    assert "--post-approach-obstacle-z must be in [4.0, 8.0]" in message


def test_cli_rejects_blank_blueprint(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-9.0",
        "--post-approach-obstacle-y", "-19.4",
        "--post-approach-obstacle-blueprint", " ",
    )
    assert "--post-approach-obstacle-blueprint must be non-blank" in message


def test_cli_rejects_non_finite_yaw(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-9.0",
        "--post-approach-obstacle-y", "-19.4",
        "--post-approach-obstacle-yaw-deg", "nan",
    )
    assert "--post-approach-obstacle-yaw-deg must be finite" in message


def test_cli_accepts_a_full_valid_configuration(runner, capsys, tmp_path):
    host = tmp_path / "kernel_host"
    host.write_text("#!/bin/sh\n", encoding="utf-8")
    host.chmod(0o755)
    code = runner.main(
        [
            "--scenario-config", str(SCENARIO),
            "--kernel-host", str(host),
            "--output-dir", str(tmp_path / "out"),
            "--compose-only",
            "--post-approach-obstacle-x", str(CANDIDATE_X),
            "--post-approach-obstacle-y", str(CANDIDATE_Y),
            "--post-approach-obstacle-z", "5.8",
            "--post-approach-obstacle-yaw-deg", str(CANDIDATE_YAW_DEG),
            "--post-approach-obstacle-blueprint", "static.prop.trafficcone01",
        ]
    )
    assert code == 0
    assert '"COMPOSED_ONLY"' in capsys.readouterr().out


def test_cli_rejects_a_position_outside_the_observation_region(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-16.0",
        "--post-approach-obstacle-y", "-20.0",
    )
    assert "obstacle_outside_observation_region" in message


def test_cli_rejects_a_position_inside_the_target_footprint(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-9.5",
        "--post-approach-obstacle-y", "-21.3",
    )
    assert "obstacle_overlaps_target_footprint" in message


def test_cli_rejects_a_position_that_blocks_the_only_entry_path(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-6.5",
        "--post-approach-obstacle-y", "-19.3",
    )
    assert "obstacle_blocks_the_only_entry_path" in message


def test_cli_rejects_a_position_that_does_not_affect_any_candidate(runner, capsys):
    message = _expect_cli_error(
        runner,
        capsys,
        "--post-approach-obstacle-x", "-14.0",
        "--post-approach-obstacle-y", "-19.4",
    )
    assert "obstacle_does_not_affect_an_unexecuted_candidate" in message


def test_position_audit_accepts_the_recommended_candidate(runner):
    assert runner._post_approach_position_problems(
        bay_id="bay03",
        slot_node_id="park_slot",
        x=CANDIDATE_X,
        y=CANDIDATE_Y,
        yaw_deg=CANDIDATE_YAW_DEG,
        half_length_m=CONE_HALF_ALONG,
        half_width_m=CONE_HALF_ACROSS,
    ) == []


# ----------------------------------------------------------------------
# Gating: inject only after a completed approach on a stopped vehicle
# ----------------------------------------------------------------------


_STOPPED_STATE = {
    "stage_results": {"APPROACH": {"ok": True}},
    "completed_stages": [
        "GOAL_UNDERSTANDING",
        "TARGET_BINDING",
        "APPROACH_PLANNING",
        "APPROACH",
    ],
}


def test_gating_allows_a_stopped_completed_approach(runner):
    allowed, reason = runner._post_approach_injection_gating(
        _STOPPED_STATE, {"task_status": "done"}, 0.0
    )
    assert allowed
    assert reason is None


def test_gating_refuses_when_the_approach_is_not_completed(runner):
    allowed, reason = runner._post_approach_injection_gating(
        {"stage_results": {}, "completed_stages": []}, {"x": 1}, 0.0
    )
    assert not allowed
    assert reason == "approach_not_completed"


def test_gating_refuses_when_approach_is_missing_from_completed_stages(runner):
    allowed, reason = runner._post_approach_injection_gating(
        {
            "stage_results": {"APPROACH": {"ok": True}},
            "completed_stages": ["GOAL_UNDERSTANDING"],
        },
        {"x": 1},
        0.0,
    )
    assert not allowed
    assert reason == "approach_not_in_completed_stages"


def test_gating_refuses_without_the_approach_result_payload(runner):
    allowed, reason = runner._post_approach_injection_gating(
        _STOPPED_STATE, {}, 0.0
    )
    assert not allowed
    assert reason == "approach_result_unavailable"


def test_gating_refuses_a_moving_vehicle(runner):
    allowed, reason = runner._post_approach_injection_gating(
        _STOPPED_STATE, {"task_status": "done"}, 0.4
    )
    assert not allowed
    assert reason is not None
    assert reason.startswith("vehicle_not_stopped:")


# ----------------------------------------------------------------------
# Wiring: injection before the decision observation, evidence, cleanup
# ----------------------------------------------------------------------


def test_injection_runs_inside_verify_target_before_the_decision_observation():
    text = RUNNER.read_text(encoding="utf-8")
    verify_block = text[
        text.index("def verify_target(inputs):") : text.index("def align_vehicle(inputs):")
    ]
    assert "_inject_post_approach_obstacle(inputs)" in verify_block
    assert verify_block.index("_inject_post_approach_obstacle(inputs)") < (
        verify_block.index("_runtime_observation_record(")
    )
    assert 'checkpoint_id="after_approach"' in verify_block
    assert 'role="decision"' in verify_block


def test_injection_reuses_the_existing_spawn_and_session_actor_paths():
    text = RUNNER.read_text(encoding="utf-8")
    inject_block = text[
        text.index("def _inject_post_approach_obstacle(") : text.index(
            "def verify_target(inputs):"
        )
    ]
    assert "nav01e._spawn_demo_obstacle(" in inject_block
    assert 'phase="post_approach"' in inject_block
    # No parallel actor management: the closure never destroys actors itself.
    assert ".destroy()" not in inject_block
    # The spawn helper is the one that registers actors for session cleanup.
    navigate_text = NAVIGATE.read_text(encoding="utf-8")
    spawn_block = navigate_text[
        navigate_text.index("def _spawn_demo_obstacle(") : (
            navigate_text.index("def _remove_injected_obstacles(")
        )
    ]
    assert "session.actors.append(actor)" in spawn_block


def test_blocked_injection_fails_closed_with_safe_stop():
    text = RUNNER.read_text(encoding="utf-8")
    verify_block = text[
        text.index("def verify_target(inputs):") : text.index("def align_vehicle(inputs):")
    ]
    assert 'injection.get("blocked")' in verify_block
    assert '"outcome": "SAFE_STOP"' in verify_block


def test_actor_evidence_reaches_run_result_and_episode():
    text = RUNNER.read_text(encoding="utf-8")
    assert 'run["post_approach_obstacle"]' in text
    assert 'result["post_approach_obstacle"]' in text
    assert 'episode_payload["post_approach_obstacle"]' in text
    assert "post_approach_obstacle.json" in text
    assert '"post_approach_obstacle": None' in text
    assert 'result["post_approach_obstacle"]["cleanup"]' in text


def test_exception_path_keeps_the_evidence_and_the_session_cleanup():
    text = RUNNER.read_text(encoding="utf-8")
    except_block = text[
        text.index("except Exception as error:") : text.index("finally:")
    ]
    assert 'result["post_approach_obstacle"] = run.get("post_approach_obstacle")' in (
        except_block
    )
    finally_block = text[text.index("finally:") :]
    assert "cleanup_session(session.world, session.actors, session.original)" in (
        finally_block
    )


def test_unsafe_measured_outline_fails_closed():
    text = RUNNER.read_text(encoding="utf-8")
    inject = text[
        text.index("def _inject_post_approach_obstacle(") : text.index(
            "def verify_target(inputs):"
        )
    ]
    assert '"injection_status"] = "unsafe_outline"' in inject
    assert "failed the runtime geometry" in inject
    assert 'return {**spawn, "blocked": True}' in inject
    verify = text[
        text.index("def verify_target(inputs):") : text.index("def align_vehicle(inputs):")
    ]
    assert 'injection.get("blocked")' in verify
    assert '"outcome": "SAFE_STOP"' in verify


def test_idempotent_reentry_never_spawns_a_second_actor():
    text = RUNNER.read_text(encoding="utf-8")
    inject = text[
        text.index("def _inject_post_approach_obstacle(") : text.index(
            "def verify_target(inputs):"
        )
    ]
    assert 'existing = run.get("post_approach_obstacle")' in inject
    assert 'existing.get("injection_status") == "injected"' in inject
    assert "return existing" in inject
    # A stored refusal/failure is blocked again instead of continuing.
    assert "return {**existing, \"blocked\": True}" in inject


def test_spawn_failure_is_recorded_and_fails_closed():
    text = RUNNER.read_text(encoding="utf-8")
    inject = text[
        text.index("def _inject_post_approach_obstacle(") : text.index(
            "def verify_target(inputs):"
        )
    ]
    assert '"injection_status"] = "spawn_failed"' in inject
    assert "injection_error" in inject
    assert "post-approach obstacle spawn failed" in inject
    assert 'return {**record, "blocked": True}' in inject


# ----------------------------------------------------------------------
# Position analysis: production geometry and planning functions
# ----------------------------------------------------------------------


def test_candidate_lies_inside_the_observed_region():
    spec = build_target_region_spec(
        BAY03_POLYGON,
        scene_id="cap13-position",
        ground_top_m=0.0,
        body_bottom_m=0.0,
        body_top_m=1.0,
        footprint=PARKING_FOOTPRINT,
    )
    x_min, x_max, y_min, y_max = spec.bounds_m()
    for px, py in _cone_points(CANDIDATE_X, CANDIDATE_Y, CANDIDATE_YAW_DEG):
        assert x_min <= px <= x_max
        assert y_min <= py <= y_max


def test_candidate_stays_off_the_target_bay_and_terminal_footprint():
    corners = _cone_points(CANDIDATE_X, CANDIDATE_Y, CANDIDATE_YAW_DEG)
    for px, py in corners:
        assert not _point_in_polygon(BAY03_POLYGON, px, py)
    # The parked terminal footprint (slot pose, heading west).
    clearance = footprint_clearance(
        -9.5, -21.3, math.pi, PARKING_FOOTPRINT, corners
    )
    assert clearance["min_clearance_m"] >= OBSTACLE_GUARD_M


def test_candidate_does_not_overlap_the_static_probe_obstacles():
    corners = _cone_points(CANDIDATE_X, CANDIDATE_Y, CANDIDATE_YAW_DEG)
    xs = [px for px, _ in corners]
    ys = [py for _, py in corners]
    for qx, qy in _probe_points():
        overlap = (
            min(xs) - OBSTACLE_GUARD_M <= qx <= max(xs) + OBSTACLE_GUARD_M
            and min(ys) - OBSTACLE_GUARD_M <= qy <= max(ys) + OBSTACLE_GUARD_M
        )
        assert not overlap, f"static obstacle ({qx}, {qy}) inside the cone guard"


def test_candidate_influences_the_unexecuted_entry_candidates():
    probe = _probe_points()
    cone = _cone_points(CANDIDATE_X, CANDIDATE_Y, CANDIDATE_YAW_DEG)
    baseline_audit = _entry_audit(probe)
    with_cone_audit = _entry_audit(probe + cone)
    assert baseline_audit["ok"] and with_cone_audit["ok"]
    assert with_cone_audit["min_obstacle_clearance_m"] < (
        baseline_audit["min_obstacle_clearance_m"]
    )
    assert with_cone_audit["min_obstacle_clearance_m"] >= OBSTACLE_GUARD_M


def test_candidate_keeps_a_safe_feasible_follow_up_plan():
    probe = _probe_points()
    cone = _cone_points(CANDIDATE_X, CANDIDATE_Y, CANDIDATE_YAW_DEG)
    baseline = _feasible_ids(probe)
    with_cone = _feasible_ids(probe + cone)
    assert baseline, "the baseline must have feasible staging candidates"
    assert with_cone == baseline, (
        "the cone must not remove any unexecuted safe alternative"
    )


def test_a_corridor_blocking_position_is_detected_as_unsafe():
    # (-6.5, -19.3) sits on the shared Entry sweep: every staging candidate
    # would lose the 0.20 m obstacle guard, so no safe follow-up remains.
    probe = _probe_points()
    cone = _cone_points(-6.5, -19.3, CANDIDATE_YAW_DEG)
    with_cone = _feasible_ids(probe + cone)
    assert not with_cone


def test_the_west_margin_position_is_rejected_by_static_overlap():
    # The GLM-proposed west-side margin lies against the west wall column
    # (probe x=-14.6/-14.5): the static-overlap check must refuse it.
    corners = _cone_points(-15.0, -20.5, CANDIDATE_YAW_DEG)
    xs = [px for px, _ in corners]
    ys = [py for _, py in corners]
    assert any(
        min(xs) - OBSTACLE_GUARD_M <= qx <= max(xs) + OBSTACLE_GUARD_M
        and min(ys) - OBSTACLE_GUARD_M <= qy <= max(ys) + OBSTACLE_GUARD_M
        for qx, qy in _probe_points()
    )
