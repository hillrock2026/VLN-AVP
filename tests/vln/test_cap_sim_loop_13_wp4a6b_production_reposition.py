"""CAP-SIM-LOOP-13-WP4-A6-B: production reposition planner + Alignment handoff.

Offline only: the planner is evaluated on the historical WP4-A5 real pose and
on synthetic geometries; the Alignment integration is driven with the existing
fake-CARLA style helpers.  No CARLA motion, Kernel Session or Taichu call is
started here.
"""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import calibration_start_pose as cal_start
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.production_reposition import (
    plan_production_reposition as _plan_production_reposition,
    production_reposition_target,
)
from vln.carla.reposition_maneuvers import (
    RepositionCandidate,
    RepositionManeuver,
    RepositionPlan,
)
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE_RUN = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp4a-real"
    / "run-20261220T120600Z"
)
ALIGN_SCRIPT = REPO_ROOT / "scripts" / "carla_cap07b03_align.py"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"
#: Search-budget reduction for offline tests only; production uses the full
#: default radius-family table.  This preserves every safety threshold while
#: keeping the planner test suite fast.
_TEST_RADIUS_FACTORS = (1.5,)


def plan_production_reposition(**kwargs):
    kwargs.setdefault("radius_factors", _TEST_RADIUS_FACTORS)
    return _plan_production_reposition(**kwargs)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "wp4a6b_align_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


@pytest.fixture
def align03():
    with CAP08._load_align("wp4a6b_align") as module:
        yield module


def _evidence(
    *,
    support_envelope_deg=34.3006,
    source_id="paired_telemetry_analysis",
    captured_at="2026-12-20T12:15:12.246806+00:00",
):
    return SimpleNamespace(
        source_id=source_id,
        captured_at=captured_at,
        source_episode_id="run-14",
        support_envelope_deg=support_envelope_deg,
        sample_count=300,
        high_command_sample_count=300,
    )


def _validity(*, live_eligible=True, reasons=()):
    return SimpleNamespace(
        valid=bool(live_eligible),
        live_eligible=bool(live_eligible),
        structural_ok=True,
        freshness_ok=True,
        reasons=tuple(reasons),
        captured_at="2026-12-20T12:15:12.246806+00:00",
        max_age_s=1800.0,
        source_id="paired_telemetry_analysis",
        to_metadata=lambda: {
            "live_eligible": bool(live_eligible),
            "valid": bool(live_eligible),
            "reasons": list(reasons),
        },
    )


class _ClearDynamicConstraint:
    def check_poses(self, poses, footprint, **kwargs):
        return {
            "status": "CLEAR",
            "reasons": [],
            "trusted": True,
            "pose_count": len(poses),
        }


class _BlockingDynamicConstraint:
    def __init__(self, reason="dynamic_obstacle_collision:actor:1026@0.0m"):
        self.reason = reason

    def check_poses(self, poses, footprint, **kwargs):
        return {
            "status": "CONFLICT",
            "reasons": [self.reason],
            "trusted": True,
            "pose_count": len(poses),
        }


def _simple_target(
    *,
    reference_xy=(0.0, 0.0),
    reference_heading_rad=0.0,
    obstacle_points=FAR_OBSTACLES,
    source="vln.carla.alignment_scene measured bay03 target",
):
    return SimpleNamespace(
        task_id="wp4a6b",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        reference_xy=reference_xy,
        reference_heading_rad=reference_heading_rad,
        approach_terminal_xy=reference_xy,
        entry_xy=(reference_xy[0], reference_xy[1] - 0.55),
        region_x_min=reference_xy[0] - 1.0,
        region_x_max=reference_xy[0] + 1.0,
        region_y_min=reference_xy[1] - 1.0,
        region_y_max=reference_xy[1] + 1.0,
        bay_polygon=FAR_BAY,
        footprint=bay03_alignment_target(task_id="fp").footprint,
        obstacle_points=tuple(obstacle_points),
        tolerances=AlignmentTolerances(),
        source=source,
    )


def _real_run14_inputs():
    if not LIVE_RUN.is_dir():
        pytest.skip("historical WP4-A5 real run artifact is not present")
    alignment = json.loads(
        (LIVE_RUN / "alignment" / "result.json").read_text(encoding="utf-8")
    )
    obstacle_geometry = json.loads(
        (LIVE_RUN / "alignment" / "obstacle_geometry.json").read_text(
            encoding="utf-8"
        )
    )
    observation = json.loads(
        (
            LIVE_RUN
            / "alignment"
            / "calibration_reobservation_post_calibration.json"
        ).read_text(encoding="utf-8")
    )
    target = bay03_alignment_target(
        task_id="wp4a6b-real-data",
        obstacle_points=tuple(
            (float(x), float(y))
            for x, y in obstacle_geometry["points"]
        ),
    )
    return alignment, target, observation


# ---------------------------------------------------------------------------
# A. Real post-calibration start and staging target
# ---------------------------------------------------------------------------


def test_real_run14_post_calibration_pose_plans_to_alignment_reference() -> None:
    alignment, target, observation = _real_run14_inputs()
    post_state = alignment["post_calibration_state"]
    live_target = production_reposition_target(
        target,
        obstacle_points=observation["obstacles"]["points"],
        scene_snapshot_id=observation["scene"]["snapshot_id"],
    )
    result = plan_production_reposition(
        start_state=post_state,
        start_source="fresh_carla_read_after_calibration",
        target=live_target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=8.8691,
        scene_evidence={
            "snapshot_id": observation["scene"]["snapshot_id"],
            "scene_frame": observation["scene"]["frame"],
            "obstacle_point_count": observation["obstacles"]["point_count"],
        },
        # Offline geometry recompute only: the historical observation has no
        # dynamic actor footprint, so an explicitly clear offline fixture is
        # used here.  Production runs always pass the fresh live constraint.
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is True, result.reasons
    metadata = result.to_metadata()
    assert metadata["start"]["x"] == pytest.approx(post_state["x"])
    assert metadata["start"]["y"] == pytest.approx(post_state["y"])
    assert metadata["start"]["yaw_rad"] == pytest.approx(
        post_state["yaw_rad"]
    )
    assert metadata["start"]["source"] == "fresh_carla_read_after_calibration"
    assert metadata["goal"]["x"] == pytest.approx((-4.0))
    assert metadata["goal"]["y"] == pytest.approx((-17.19))
    assert metadata["goal"]["yaw_rad"] == pytest.approx(-math.pi / 2.0)
    assert metadata["candidate_count"] > 0
    selected = metadata["selected"]
    assert selected is not None
    assert selected["feasible"] is True
    assert selected["topology"] in {
        "REVERSE_CUSP_FORWARD",
        "FORWARD_DUBINS",
        "FORWARD_S_CURVE",
        "FORWARD_TURN_S_CURVE",
        "FORWARD_CUSP_REVERSE",
        "REEDS_SHEPP_CUSP",
    }
    assert selected["phases"]
    assert all(phase["length_m"] > 0.0 for phase in selected["phases"])
    terminal = selected["terminal_error_m"]
    assert abs(terminal["longitudinal_m"]) <= 0.08 + 1e-6
    assert abs(terminal["lateral_m"]) <= 0.15 + 1e-6
    assert abs(terminal["heading_deg"]) <= 2.0 + 1e-6
    assert selected["swept_hull"]["obstacle_clearance_m"] >= 0.2 - 1e-9
    assert selected["swept_hull"]["boundary_clearance_m"] >= 0.1 - 1e-9
    assert metadata["evidence"]["support_envelope_deg"] == pytest.approx(
        34.3006
    )
    assert metadata["dynamic_constraint_provided"] is True


def test_planner_rejects_cached_start_and_invalid_or_validation_goal() -> None:
    target = _simple_target(reference_xy=(2.0, 0.0))
    state = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 10}
    cached = plan_production_reposition(
        start_state=state,
        start_source="cached_predicted_calibration_pose",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert cached.ok is False
    assert "start_source" in cached.reasons[0]

    validation_target = _simple_target(
        reference_xy=(2.0, 0.0),
        source="validation_only_forced_endpoint",
    )
    validation = plan_production_reposition(
        start_state=state,
        start_source="fresh_carla_read_after_calibration",
        target=validation_target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert validation.ok is False
    assert "validation" in validation.reasons[0].lower()

    moving = plan_production_reposition(
        start_state={**state, "speed": 0.5},
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert moving.ok is False
    assert "start_not_stopped" in moving.reasons[0]


# ---------------------------------------------------------------------------
# B. Forward / Reverse / combined candidates and explainability
# ---------------------------------------------------------------------------


def test_forward_straight_is_selected_when_feasible() -> None:
    target = _simple_target(reference_xy=(2.0, 0.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is True
    assert result.metadata["selected"]["topology"] == "FORWARD_STRAIGHT"
    assert result.metadata["selected"]["gear_sequence"] == ["FORWARD"]


def test_reverse_straight_is_selected_and_needs_no_unmeasured_reverse_steer() -> None:
    target = _simple_target(reference_xy=(-2.0, 0.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is True
    assert result.metadata["selected"]["topology"] == "REVERSE_STRAIGHT"
    assert result.metadata["selected"]["gear_sequence"] == ["REVERSE"]
    assert (
        result.metadata["selected"]["steering_support"]["reverse_steer_status"]
        == "NOT_REQUIRED"
    )


def test_unmeasured_reverse_arc_is_rejected_with_explained_reason() -> None:
    target = _simple_target(reference_xy=(-2.0, 1.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    reverse_arc_candidates = [
        item
        for item in result.metadata["candidates"]
        if "REVERSE" in item["directions"]
        and item["steering_support"]["reverse_required_steer_deg"]
        and item["steering_support"]["reverse_required_steer_deg"] > 0.0
    ]
    assert reverse_arc_candidates
    assert any(
        "reverse_steering_unmeasured" in reason
        for item in reverse_arc_candidates
        for reason in item["reasons"]
    )
    assert all(not item["feasible"] for item in reverse_arc_candidates)


def test_combined_forward_reverse_candidate_is_evaluated() -> None:
    alignment, target, observation = _real_run14_inputs()
    post = alignment["post_calibration_state"]
    live_target = production_reposition_target(
        target,
        obstacle_points=observation["obstacles"]["points"],
        scene_snapshot_id=observation["scene"]["snapshot_id"],
    )
    result = plan_production_reposition(
        start_state=post,
        start_source="fresh_carla_read_after_calibration",
        target=live_target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=8.8691,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is True
    selected = result.metadata["selected"]
    assert set(selected["gear_sequence"]) == {"REVERSE", "FORWARD"}
    assert selected["gear_transitions"] >= 1
    assert len(selected["directions"]) >= 2


def test_all_candidates_infeasible_fails_closed_with_reasons() -> None:
    target = _simple_target(
        reference_xy=(2.0, 0.0),
        obstacle_points=((2.0, 1.04), (2.1, 1.04), (2.0, 1.14)),
    )
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is False
    assert result.plan is None
    assert result.reasons
    assert result.metadata["candidates"]
    assert any(
        any(
            "obstacle_clearance" in reason or "no_geometry" in reason
            for reason in item["reasons"]
        )
        for item in result.metadata["candidates"]
    )


# ---------------------------------------------------------------------------
# C. Geometry / steering / evidence / dynamic safety
# ---------------------------------------------------------------------------


def test_swept_hull_obstacle_rejection_uses_clearance_rule() -> None:
    target = _simple_target(
        reference_xy=(2.0, 0.0),
        obstacle_points=((2.0, 1.04), (2.1, 1.04), (2.0, 1.14)),
    )
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is False
    assert any(
        item["reason_code"] in ("CLEARANCE", "OCCUPANCY")
        for item in result.metadata["candidates"]
    )


def test_unknown_dynamic_actor_geometry_from_observation_is_not_clear() -> None:
    observation = SimpleNamespace(
        dynamic_occupancy_status="COMPLETE",
        dynamic_actor_geometry=(
            {
                "actor_id": "1026",
                "is_ego": False,
                "geometry_complete": False,
                "identity_complete": True,
            },
        ),
        dynamic_actor_geometry_errors=(),
        dynamic_occupancy_frame=120,
        dynamic_occupancy_captured_at_utc=(
            datetime.now(timezone.utc).isoformat()
        ),
    )
    constraint = cal_start.build_calibration_dynamic_constraint(observation)
    assert "1026" in constraint.unresolved_actor_ids
    target = _simple_target(reference_xy=(2.0, 0.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=constraint,
    )
    assert result.ok is False
    assert any(
        any(
            "dynamic_obstacle_geometry_incomplete" in reason
            for reason in item["reasons"]
        )
        for item in result.metadata["candidates"]
    )


def test_unknown_or_unresolved_dynamic_actor_is_not_clear() -> None:
    target = _simple_target(reference_xy=(2.0, 0.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_BlockingDynamicConstraint(
            "dynamic_obstacle_geometry_incomplete:actor:1026"
        ),
    )
    assert result.ok is False
    assert result.metadata["selected"] is None
    assert any(
        any(
            "dynamic_obstacle" in reason
            for reason in item["reasons"]
        )
        for item in result.metadata["candidates"]
    )


def test_dynamic_actor_entering_route_rejects_candidates() -> None:
    target = _simple_target(reference_xy=(2.0, 0.0))
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_BlockingDynamicConstraint(),
    )
    assert result.ok is False
    assert any(
        item["swept_hull"]["dynamic_obstacle_check"] is not None
        and item["swept_hull"]["dynamic_obstacle_check"]["status"] != "CLEAR"
        for item in result.metadata["candidates"]
    )


def test_steering_demand_beyond_measured_envelope_is_rejected() -> None:
    target = _simple_target(
        reference_xy=(2.0, 1.0),
        reference_heading_rad=0.0,
    )
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(support_envelope_deg=2.0),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is False
    assert any(
        item["steering_support"]["support_ok"] is False
        or item["reason_code"] == "EVIDENCE_STALE"
        for item in result.metadata["candidates"]
    )


def test_expired_evidence_and_missing_dynamic_constraint_fail_closed() -> None:
    target = _simple_target(reference_xy=(2.0, 0.0))
    state = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 10}
    expired = plan_production_reposition(
        start_state=state,
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(
            live_eligible=False, reasons=("evidence_expired",)
        ),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert expired.ok is False
    assert "evidence_invalid" in expired.reasons[0]
    assert "evidence_expired" in expired.reasons[0]

    missing_dynamic = plan_production_reposition(
        start_state=state,
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=None,
    )
    assert missing_dynamic.ok is False
    assert "dynamic_constraint_missing" in missing_dynamic.reasons[0]


def test_terminal_out_of_production_tolerance_fails_closed(monkeypatch) -> None:
    import vln.carla.production_reposition as module

    target = _simple_target(reference_xy=(2.0, 0.0))
    maneuver = RepositionManeuver(
        maneuver_id="fake",
        topology="FORWARD_DUBINS",
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=(2.0, 0.0, 0.0),
        primitives=(),
        points=((0.0, 0.0), (2.2, 0.0)),
        directions=("FORWARD",),
        gear_sequence=("FORWARD",),
    )
    candidate = RepositionCandidate(
        maneuver=maneuver,
        feasible=True,
        reasons=(),
        reason_code=None,
        required_steer_deg=0.0,
        min_radius_m=None,
        min_obstacle_clearance_m=5.0,
        min_boundary_clearance_m=5.0,
        endpoint_position_error_m=0.2,
        endpoint_heading_error_deg=0.0,
        total_budget_m=2.2,
        remaining_budget_m=17.8,
    )
    plan = RepositionPlan(
        status="FEASIBLE",
        reasons=(),
        selected=candidate,
        candidates=(candidate,),
        checked=1,
    )
    monkeypatch.setattr(module, "plan_reposition", lambda **kwargs: plan)
    monkeypatch.setattr(
        module,
        "sample_maneuver",
        lambda maneuver, **kwargs: (
            (0.0, 0.0, 0.0, 0.0, "FORWARD", 0),
            (2.2, 2.2, 0.0, 0.0, "FORWARD", 0),
        ),
    )
    result = plan_production_reposition(
        start_state={
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=_ClearDynamicConstraint(),
    )
    assert result.ok is False
    assert "terminal_out_of_tolerance" in result.reasons[0]


# ---------------------------------------------------------------------------
# D/E. Alignment integration: real state, Kernel path, no new Session/Ego
# ---------------------------------------------------------------------------


class _FakeBridge:
    def __init__(self):
        self.handlers = []

    def set_handler(self, handler):
        self.handlers.append(handler)


class _FakeVerification:
    def __init__(self, completed=True, stage="ALIGNMENT_COMPLETED", reasons=()):
        self.completed = completed
        self.stage = stage
        self.reasons = tuple(reasons)

    def to_metadata(self):
        return {
            "stage": self.stage,
            "completed": self.completed,
            "reasons": list(self.reasons),
        }


class _FakeEntryFeasibility:
    def __init__(self, ok=True, route_length_m=8.0, reasons=()):
        self.ok = ok
        self.route_length_m = route_length_m
        self.reasons = tuple(reasons)

    def to_metadata(self):
        return {
            "ok": self.ok,
            "route_length_m": self.route_length_m,
            "reasons": list(self.reasons),
        }


def _measurement():
    return SimpleNamespace(
        stability=SimpleNamespace(stable=True, to_metadata=lambda: {"stable": True}),
        to_metadata=lambda: {"stopped": True, "stable": True},
    )


def _observation(ego_state, *, frame=110):
    now = datetime.now(timezone.utc).isoformat()
    return SimpleNamespace(
        obstacle_points=FAR_OBSTACLES,
        scene_snapshot_id="snap-post-reposition",
        scene_frame=frame,
        scene_captured_at_utc=now,
        dynamic_occupancy_frame=frame,
        dynamic_occupancy_captured_at_utc=now,
        dynamic_actor_geometry=({"actor_id": "1026", "is_ego": False},),
        dynamic_actor_geometry_errors=(),
        dynamic_occupancy_status="COMPLETE",
        vehicle_id=VEHICLE_ID,
        scene_map_name=MAP_NAME,
        ego_state=ego_state,
        to_metadata=lambda: {
            "phase": "post_reposition",
            "scene": {"snapshot_id": "snap-post-reposition", "frame": frame},
            "ego_state": ego_state,
        },
    )


def _patch_common(monkeypatch, align03, *, execution_result, final_verify=None,
                  dynamic_changed=False, evidence_after_valid=True):
    target = bay03_alignment_target(
        task_id="wp4a6b-integration", obstacle_points=FAR_OBSTACLES
    )
    start_state = {
        "x": -3.811,
        "y": -16.1919,
        "yaw_rad": -1.452555,
        "yaw_deg": -83.2253,
        "speed": 0.0,
        "frame": 100,
    }
    final_state = {
        "x": -4.0,
        "y": -17.19,
        "yaw_rad": -math.pi / 2.0,
        "yaw_deg": -90.0,
        "speed": 0.0,
        "frame": 110,
    }
    calls = []

    def fake_measure(session, ego, target_arg, ticks=5):
        calls.append(("measure", len(calls)))
        if sum(1 for item in calls if item[0] == "measure") == 1:
            return _measurement(), dict(start_state), []
        return _measurement(), dict(final_state), []

    feasibility_calls = []

    def fake_entry_feasibility(**kwargs):
        feasibility_calls.append(kwargs.get("pose"))
        return _FakeEntryFeasibility(ok=True, route_length_m=8.0), {
            "source": "fresh_live_transactions"
        }

    def fake_validity(evidence, **kwargs):
        if not evidence_after_valid and len(calls) > 0 and execution_result.get("_called"):
            return _validity(
                live_eligible=False, reasons=("evidence_expired",)
            )
        return _validity()

    def fake_execute(**kwargs):
        calls.append(("execute", kwargs.get("session"), kwargs.get("ego")))
        execution_result["_called"] = True
        return execution_result

    post_observation = _observation(dict(final_state), frame=110)
    monkeypatch.setattr(align03, "_measure", fake_measure)
    monkeypatch.setattr(align03, "_state", lambda session, ego: dict(final_state))
    monkeypatch.setattr(
        align03, "evaluate_steering_evidence_validity", fake_validity
    )
    monkeypatch.setattr(align03, "_entry_expectation", lambda *a, **k: None)
    monkeypatch.setattr(
        align03, "_evaluate_entry_feasibility_live", fake_entry_feasibility
    )
    monkeypatch.setattr(
        align03,
        "cal_start",
        SimpleNamespace(
            build_calibration_dynamic_constraint=lambda obs: _ClearDynamicConstraint(),
        ),
        raising=False,
    )
    monkeypatch.setattr(
        align03,
        "_reposition_preflight",
        lambda **kwargs: {"ok": True, "reasons": []},
    )
    monkeypatch.setattr(align03, "execute_reposition_plan", fake_execute)
    real_plan_production_reposition = align03.plan_production_reposition
    monkeypatch.setattr(
        align03,
        "plan_production_reposition",
        lambda **kwargs: real_plan_production_reposition(
            radius_factors=_TEST_RADIUS_FACTORS, **kwargs
        ),
    )
    monkeypatch.setattr(
        align03,
        "_capture_calibration_scene_observation",
        lambda **kwargs: (post_observation, {"points": list(FAR_OBSTACLES)}),
    )
    monkeypatch.setattr(
        align03,
        "_calibration_observation_valid",
        lambda *a, **k: (True, []),
    )
    monkeypatch.setattr(
        align03,
        "_calibration_dynamic_geometry_changes",
        lambda before, after: (
            (True, ["actor_added:actor:9"])
            if dynamic_changed
            else (False, [])
        ),
    )
    verification = final_verify or _FakeVerification(completed=True)
    verify_calls = []

    def fake_verify(*args, **kwargs):
        verify_calls.append(kwargs)
        return verification

    monkeypatch.setattr(align03, "verify_alignment", fake_verify)
    bridge = _FakeBridge()
    session = SimpleNamespace(name="same-carla-session")
    ego = SimpleNamespace(name="same-ego")
    request = SimpleNamespace(request_id="cal-request-1")
    observation = SimpleNamespace(
        obstacle_points=FAR_OBSTACLES,
        scene_snapshot_id="snap-post-calibration",
        scene_frame=100,
        scene_captured_at_utc="2026-12-20T12:15:12.246806+00:00",
        dynamic_occupancy_frame=100,
        dynamic_occupancy_captured_at_utc="2026-12-20T12:15:12.246806+00:00",
        vehicle_id=VEHICLE_ID,
        scene_map_name=MAP_NAME,
    )
    runtime = []

    def fake_ensure():
        runtime.append("ensure")

    return SimpleNamespace(
        target=target,
        start_state=start_state,
        final_state=final_state,
        calls=calls,
        bridge=bridge,
        session=session,
        ego=ego,
        request=request,
        observation=observation,
        ensure=fake_ensure,
        runtime=runtime,
        feasibility_calls=feasibility_calls,
        verify_calls=verify_calls,
        alignment_handler=SimpleNamespace(name="alignment-handler"),
    )


def test_integration_executes_kernel_path_and_continues_after_real_state(
    align03, monkeypatch, tmp_path
) -> None:
    execution = {
        "ok": True,
        "reason": None,
        "record": {"ok": True, "attempts": [{"phase_index": 0}]},
        "attempts": [{"phase_index": 0}],
        "phases": [],
    }
    ctx = _patch_common(monkeypatch, align03, execution_result=execution)
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=_evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is True, result.get("reason")
    assert result["state"] == ctx.final_state
    assert result["measurement"] is not None
    assert result["verification"].completed is True
    assert result["entry_feasibility"].ok is True
    assert ctx.runtime == ["ensure"]
    execute_calls = [item for item in ctx.calls if item[0] == "execute"]
    assert len(execute_calls) == 1
    assert execute_calls[0][1] is ctx.session
    assert execute_calls[0][2] is ctx.ego
    # Real state read occurs after the Kernel execution.
    assert [item[0] for item in ctx.calls].count("measure") == 2
    assert ctx.bridge.handlers[-1] is ctx.alignment_handler
    record = result["record"]
    assert record["schema"] == "vln.carla.production_reposition_stage.v1"
    assert record["plan"]["candidates"]
    assert record["post_observation_validation"]["ok"] is True
    assert record["post_dynamic_change"]["changed"] is False
    assert record["evidence_validity_after"]["live_eligible"] is True
    assert (tmp_path / "production_reposition_plan.json").is_file()
    assert (tmp_path / "production_reposition_execution.json").is_file()
    assert (tmp_path / "production_reposition_post_reobservation.json").is_file()
    assert (tmp_path / "production_reposition.json").is_file()


def test_kernel_failure_stops_without_reobservation_or_alignment_handoff(
    align03, monkeypatch, tmp_path
) -> None:
    execution = {
        "ok": False,
        "reason": "path_acquisition_permit_refused:kernel_authorization_denied",
        "failure_class": "permit",
        "record": {"ok": False, "attempts": []},
        "attempts": [],
        "unresolved": False,
    }
    ctx = _patch_common(monkeypatch, align03, execution_result=execution)
    capture_calls = []

    def fake_capture(**kwargs):
        capture_calls.append(kwargs)
        raise AssertionError("post-reobservation must not run after failure")

    monkeypatch.setattr(
        align03, "_capture_calibration_scene_observation", fake_capture
    )
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=_evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is False
    assert "production_reposition_execution_failed" in result["reason"]
    assert "kernel_authorization_denied" in result["reason"]
    assert len([item for item in ctx.calls if item[0] == "execute"]) == 1
    assert ctx.verify_calls == []
    assert capture_calls == []
    assert ctx.bridge.handlers[-1] is ctx.alignment_handler


def test_stage_rejects_when_final_pose_is_not_alignment_staging(
    align03, monkeypatch, tmp_path
) -> None:
    execution = {
        "ok": True,
        "reason": None,
        "record": {"ok": True, "attempts": [{"phase_index": 0}]},
        "attempts": [],
        "phases": [],
    }
    ctx = _patch_common(
        monkeypatch,
        align03,
        execution_result=execution,
        final_verify=_FakeVerification(
            completed=False,
            stage="ALIGNMENT_PENDING",
            reasons=("lateral_within_tolerance",),
        ),
    )
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=_evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is False
    assert "alignment_staging_not_satisfied" in result["reason"]
    assert "lateral_within_tolerance" in result["reason"]


def test_stage_rejects_dynamic_change_after_reposition(
    align03, monkeypatch, tmp_path
) -> None:
    execution = {
        "ok": True,
        "reason": None,
        "record": {"ok": True, "attempts": [{"phase_index": 0}]},
        "attempts": [],
        "phases": [],
    }
    ctx = _patch_common(
        monkeypatch, align03, execution_result=execution, dynamic_changed=True
    )
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=_evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is False
    assert "dynamic_geometry_changed" in result["reason"]
    assert ctx.verify_calls == []


def test_stage_rejects_expired_evidence_after_reposition(
    align03, monkeypatch, tmp_path
) -> None:
    execution = {
        "ok": True,
        "reason": None,
        "record": {"ok": True, "attempts": [{"phase_index": 0}]},
        "attempts": [],
        "phases": [],
    }
    ctx = _patch_common(
        monkeypatch,
        align03,
        execution_result=execution,
        evidence_after_valid=False,
    )
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=_evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is False
    assert "evidence_expired_after_reposition" in result["reason"]
    assert ctx.verify_calls == []


def test_alignment_main_wires_reposition_after_calibration_with_same_session() -> None:
    source = ALIGN_SCRIPT.read_text(encoding="utf-8")
    tree = ast.parse(source)
    helper = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name == "_run_production_reposition_after_calibration"
    )
    helper_source = ast.get_source_segment(source, helper) or ""
    assert "nav01b.Session(" not in helper_source
    assert "spawn_vehicle(" not in helper_source
    assert "HostClient(" not in helper_source
    assert "_run_approach(" not in helper_source
    main_node = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "main"
    )
    call_lines = [
        node.lineno
        for node in ast.walk(main_node)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "_run_production_reposition_after_calibration"
    ]
    assert len(call_lines) == 1
    call = next(
        node
        for node in ast.walk(main_node)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "_run_production_reposition_after_calibration"
    )
    keywords = {keyword.arg: keyword.value for keyword in call.keywords}
    assert isinstance(keywords.get("session"), ast.Name)
    assert keywords["session"].id == "session"
    assert isinstance(keywords.get("ego"), ast.Name)
    assert keywords["ego"].id == "ego"
    assert isinstance(keywords.get("bridge"), ast.Name)
    assert keywords["bridge"].id == "bridge"


def test_entry_handoff_gate_accepts_verified_post_reposition_pose() -> None:
    result = {
        "calibration_start_pose_continuous": {"enabled": True},
        "post_calibration_state": {
            "x": -3.811,
            "y": -16.1919,
            "yaw_rad": -1.452555,
            "frame": 1941195,
        },
        "post_reposition_state": {
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "frame": 1941300,
        },
        "initial_state": {
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "frame": 1941300,
        },
        "production_reposition": {"ok": True},
        "post_calibration_state_refresh": {"ok": True},
        "calibration_post_calibration_reobservation": {
            "validation_ok": True,
            "consistency_ok": True,
        },
    }
    ok, reasons = cal_start.verify_calibration_pose_handoff(result)
    assert ok is True and reasons == []

    stale_initial = dict(result)
    stale_initial["initial_state"] = dict(
        result["post_calibration_state"]
    )
    ok, reasons = cal_start.verify_calibration_pose_handoff(stale_initial)
    assert ok is False
    assert any(
        "post_reposition_pose_not_passed_to_alignment" in reason
        for reason in reasons
    )

    unverified = dict(result)
    unverified["production_reposition"] = {"ok": False}
    ok, reasons = cal_start.verify_calibration_pose_handoff(unverified)
    assert ok is False
    assert "production_reposition_not_verified" in reasons
