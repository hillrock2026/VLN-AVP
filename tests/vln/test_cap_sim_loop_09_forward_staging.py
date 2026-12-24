"""CAP-SIM-LOOP-09: forward-only staging discovery, ranking and endpoint replan.

Offline only: no CARLA server, Kernel session/permit, Taichu call or vehicle
motion is created.
"""

from __future__ import annotations

import copy
import importlib.util
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import forward_staging_discovery as fsd
from vln.carla import joint_staging_feasibility as joint
from vln.carla import reposition_maneuvers as rm
from vln.carla.deterministic_cache import deterministic_cache_scope
from vln.carla.entry_maneuvers import ProductionEntryQualification
from vln.carla.evidence_deadline import EvidenceDeadline, EvidenceDeadlineSource
from vln.carla.north_w6_connector_search import Pose2D, arc_primitive
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
START = (-4.0, -10.0, math.radians(-90.0))
BASE_TIME = datetime(2026, 12, 18, 9, 0, 0, tzinfo=timezone.utc)


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_test_module(
    "cap_sim_loop_09_cap08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


def _load_align(name: str):
    return CAP08._load_align(name)


def _validity(
    *,
    live_eligible: bool = True,
    captured_at: str | None = None,
    max_age_s: float = 1800.0,
):
    def to_metadata():
        return {
            "valid": bool(live_eligible),
            "live_eligible": bool(live_eligible),
            "reasons": [],
            "captured_at": captured_at,
            "max_age_s": float(max_age_s),
        }

    return SimpleNamespace(
        valid=bool(live_eligible),
        live_eligible=bool(live_eligible),
        reasons=(),
        captured_at=captured_at,
        max_age_s=float(max_age_s),
        to_metadata=to_metadata,
    )


def _evidence(
    *,
    captured_at: str = "2026-12-18T08:41:13+00:00",
    source_id: str = "loop09-fixture",
):
    return SimpleNamespace(
        source_id=source_id,
        captured_at=captured_at,
        support_envelope_deg=31.991566255740914,
        response_ratio_low=0.7899152161911336,
        response_ratio_median=0.8457317951767424,
        response_ratio_high=0.918661106961842,
        max_observed_command=0.757488,
        high_command_sample_count=66,
        sample_count=341,
        quality="REAL_CARLA_INFERRED_FROM_YAW",
    )


def _deadline(
    captured: datetime,
    *,
    max_age_s: float = 1800.0,
) -> EvidenceDeadline:
    return EvidenceDeadline(
        sources=(
            EvidenceDeadlineSource(
                "steering_evidence",
                captured,
                max_age_s,
                captured + timedelta(seconds=max_age_s),
                policy_id="loop09-fixture",
            ),
        )
    )


def _production_route():
    return SimpleNamespace(route_hash="prod-route-fixture")


def _qualification(pose, required_steer_deg=18.0, *, ok=True, execution_ready=True):
    x, y, yaw = (float(v) for v in pose)
    return ProductionEntryQualification(
        ok=bool(ok),
        reasons=() if ok else ("entry_route_not_execution_ready",),
        pose=(x, y, yaw),
        route=SimpleNamespace(route_hash=f"route-{x:.4f}-{y:.4f}-{yaw:.5f}"),
        audit={},
        selected={"candidate_id": "FAKE_FORWARD"} if ok else None,
        candidate_id="FAKE_FORWARD" if ok else None,
        family="FAKE_FORWARD",
        required_steer_deg=float(required_steer_deg),
        required_command=0.55,
        support_envelope_deg=31.991566255740914,
        overall_reachability="FEASIBLE_CLOSED_LOOP" if ok else "UNKNOWN",
        execution_ready=bool(ok and execution_ready),
        min_obstacle_clearance_m=0.50,
        route_length_m=6.0,
        start_offset_m=0.01,
        start_heading_error_deg=0.2,
        tracking_preview={
            "ok": True,
            "min_obstacle_clearance_m": 0.40,
            "max_cross_track_m": 0.05,
            "reached_route_end": True,
        },
        margins={
            "steer_margin_deg": 31.991566255740914 - float(required_steer_deg),
            "preview_clearance_margin_m": 0.20,
            "preview_cross_track_margin_m": 0.45,
            "route_clearance_margin_m": 0.30,
        },
    )


def _fake_screen(**kwargs):
    return {
        "ready": True,
        "validated_count": 1,
        "best": {
            "candidate_id": "FAKE_CHEAP",
            "family": "FAKE",
            "required_steer_deg": 18.0,
            "margins": {
                "preview_clearance_margin_m": 0.20,
                "preview_cross_track_margin_m": 0.45,
                "route_clearance_margin_m": 0.30,
            },
        },
        "gap": None,
        "reasons": [],
    }


def _fake_plan(goal_pose, *, ok=True, gear_sequence=("FORWARD",), path_length=3.0):
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_DUBINS_LSL_FAKE",
        topology="FORWARD_DUBINS",
        gear_sequence=tuple(gear_sequence),
        path_length_m=float(path_length),
    )
    selected = (
        SimpleNamespace(
            maneuver=maneuver,
            required_steer_deg=18.0,
            min_radius_m=5.25,
            min_obstacle_clearance_m=0.45,
            min_boundary_clearance_m=1.20,
            total_budget_m=float(path_length) + 6.0,
            remaining_budget_m=9.0,
        )
        if ok
        else None
    )
    return SimpleNamespace(
        ok=bool(ok),
        status="FEASIBLE" if ok else "INFEASIBLE",
        reasons=() if ok else ("fake_infeasible",),
        selected=selected,
        checked=1,
    )


def _small_pose_records():
    arc_primitive_value = arc_primitive(
        Pose2D(*START), 5.25, math.radians(30.0)
    )
    poses = (
        ((-4.0, -10.5, START[2]), "forward_straight", {"forward_distance_m": 0.5}),
        ((-4.0, -11.0, START[2]), "forward_straight", {"forward_distance_m": 1.0}),
        (
            (arc_primitive_value.end.x, arc_primitive_value.end.y, arc_primitive_value.end.yaw_rad),
            "forward_arc",
            {"arc_radius_m": 5.25, "arc_angle_deg": 30.0},
        ),
        ((-4.0, -9.0, START[2]), "forward_straight", {"forward_distance_m": -1.0}),
    )
    return [
        {
            "pose": tuple(float(v) for v in pose),
            "pose_meta": fsd._pose_meta(pose),
            "staging_family": family,
            **meta,
        }
        for pose, family, meta in poses
    ]


def _discover(monkeypatch, **overrides):
    if overrides.pop("small_domain", True):
        monkeypatch.setattr(
            fsd,
            "_generate_pose_records",
            lambda **kwargs: copy.deepcopy(_small_pose_records()),
        )
    timeline = overrides.pop("timeline", None)
    validity = overrides.pop("validity", _validity(captured_at="2026-12-18T08:41:13+00:00"))
    evidence = overrides.pop("evidence", _evidence())
    if timeline is None:
        now = [datetime(2026, 12, 18, 8, 50, 0, tzinfo=timezone.utc)]
    else:
        now = timeline
    base = dict(
        task_id="cap-sim-loop-09",
        current_pose=START,
        production_route=_production_route(),
        entry_xy=(0.0, -21.0),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=FAR_BAY,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        closed_loop_evidence=evidence,
        evidence_expectation=SimpleNamespace(),
        evidence_validity=validity,
        entry_route_selector=lambda **kwargs: (_production_route(), {}),
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        alignment_reference_xy=(START[0], START[1]),
        alignment_reference_heading_rad=START[2],
        lateral_offsets=(-0.5, 0.0, 0.5),
        longitudinal_offsets=(0.0, 1.0),
        heading_offsets_deg=(0.0,),
        region_y_min=-100.0,
        region_y_max=100.0,
        max_candidates=None,
        max_selector_invocations=20,
        require_tracking_preview=True,
        evidence_deadline=None,
        evidence_clock=lambda: now[0],
        performance_recorder=None,
    )
    base.update(overrides)
    return fsd.discover_forward_staging_pose(**base)


def _joint_selector(*, ok=True, required_fn=None):
    calls = []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["start_pose"])
        calls.append(pose)
        required = (
            required_fn(pose) if required_fn is not None else 25.0
        )
        return _qualification(pose, required_steer_deg=required, ok=ok)

    selector.calls = calls
    return selector


def _support_bound(evidence, *, required_steer_deg, lower=30.0, reserve=1.5):
    return SimpleNamespace(
        available=True,
        baseline_support_deg=lower + reserve,
        support_lower_deg=float(lower),
        support_upper_deg=40.0,
        required_steer_deg=float(required_steer_deg),
        support_margin_deg=float(lower) - float(required_steer_deg),
        degradation_reserve_deg=float(reserve),
        lower_tail_dispersion_deg=1.0,
        quantile_uncertainty_deg=float(reserve),
        command_load=0.95,
        duration_factor=0.95,
        maneuver_profile={},
        evidence_timestamp="2026-12-18T08:41:13+00:00",
        evidence_source_id="loop09-fixture",
        evidence_source_episode_id=None,
        evidence_provenance=("loop09-fixture",),
        evidence_validity=None,
        reasons=(),
        basis="fixture",
        to_metadata=lambda: {
            "available": True,
            "support_lower_deg": float(lower),
            "degradation_reserve_deg": float(reserve),
        },
    )


# --------------------------------------------------------------------------- #
# WP1: generation, screening, forward-only classification
# --------------------------------------------------------------------------- #
def test_forward_only_maneuvers_contain_only_forward_gears():
    goal = (-4.0, -11.5, math.radians(-90.0))
    maneuvers = rm.derive_forward_only_reposition_maneuvers(
        start_pose=START,
        goal_pose=goal,
        max_path_length_m=15.0,
    )
    assert maneuvers
    for maneuver in maneuvers:
        assert maneuver.gear_sequence
        assert all(gear == "FORWARD" for gear in maneuver.gear_sequence)
        assert "REVERSE" not in maneuver.topology

    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": 31.991566255740914,
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
    }
    plan = rm.plan_reposition(
        start_pose=START,
        goal_pose=goal,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        entry_route_length_m=6.0,
        total_budget_m=15.0,
        required_clearance_m=0.20,
        boundary_clearance_m=0.10,
        telemetry=telemetry,
        forward_only=True,
    )
    assert plan.ok is True
    assert all(
        gear == "FORWARD" for gear in plan.selected.maneuver.gear_sequence
    )
    assert plan.selected.maneuver.path_length_m == pytest.approx(1.5, abs=0.05)


def test_forward_pose_domain_keeps_diverse_families_and_arc_signs():
    records = fsd._generate_pose_records(
        current_pose=START,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        reference_xy=(START[0], START[1]),
        reference_heading_rad=START[2],
        lateral_offsets=(-1.0, -0.3, 0.0, 0.3, 1.0),
        longitudinal_offsets=(0.0, 1.0, 2.0),
        heading_offsets_deg=(0.0, -3.0, 3.0),
        region_y_min=-100.0,
        region_y_max=100.0,
    )
    families = {item["staging_family"] for item in records}
    assert {
        "reference_grid",
        "forward_straight",
        "forward_arc",
        "forward_s_curve",
        "target_axis",
    } <= families
    arcs = [
        item for item in records if item["staging_family"] == "forward_arc"
    ]
    assert {item["arc_angle_deg"] for item in arcs} >= {-90.0, 90.0}
    assert len({item["arc_radius_m"] for item in arcs}) >= 5
    # Each generated arc endpoint must match the production arc primitive
    # convention for both left (+) and right (-) turns.
    for record in arcs:
        if record["arc_angle_deg"] not in (-90.0, -45.0, 45.0, 90.0):
            continue
        if abs(record["arc_radius_m"] - 3.3) > 1e-9:
            continue
        primitive = arc_primitive(
            Pose2D(*START),
            record["arc_radius_m"],
            math.radians(record["arc_angle_deg"]),
        )
        assert record["pose"][0] == pytest.approx(primitive.end.x, abs=1e-6)
        assert record["pose"][1] == pytest.approx(primitive.end.y, abs=1e-6)
        assert record["pose"][2] == pytest.approx(
            primitive.end.yaw_rad, abs=1e-6
        )

    filtered = fsd._generate_pose_records(
        current_pose=START,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        reference_xy=(START[0], START[1]),
        reference_heading_rad=START[2],
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        region_y_min=-10.5,
        region_y_max=100.0,
    )
    assert all(item["pose"][1] >= -10.5 - 1e-9 for item in filtered)
    # Deduplication keeps one record per rounded pose.
    keys = {
        (
            round(item["pose"][0] * 1000),
            round(item["pose"][1] * 1000),
            round(math.degrees(item["pose"][2]) * 1000),
        )
        for item in filtered
    }
    assert len(keys) == len(filtered)


def test_no_forward_classification_distinguishes_reverse_and_unknown():
    behind_straight = (-4.0, -9.0, math.radians(-90.0))
    status, reason = fsd._no_forward_classification(START, behind_straight)
    assert status == fsd.REVERSE_REQUIRED
    assert reason == "reverse_straight_only_connection"

    behind_steer = (-3.4, -9.0, math.radians(-90.0))
    status, reason = fsd._no_forward_classification(START, behind_steer)
    assert status == fsd.REVERSE_UNMEASURED
    assert reason == "reverse_steering_required_for_connection"

    ahead_rotated = (-4.0, -11.0, math.radians(-60.0))
    status, _ = fsd._no_forward_classification(START, ahead_rotated)
    assert status == fsd.GEOMETRICALLY_INFEASIBLE


def test_forward_staging_discovery_finds_ranked_forward_candidates(
    monkeypatch,
):
    monkeypatch.setattr(fsd, "_screen_staging_pose", _fake_screen)
    monkeypatch.setattr(
        fsd, "plan_reposition", lambda **kwargs: _fake_plan(kwargs["goal_pose"])
    )
    monkeypatch.setattr(
        fsd,
        "qualify_production_entry_route",
        lambda **kwargs: _qualification(kwargs["start_pose"], 18.0),
    )
    result = _discover(monkeypatch)
    assert result["schema"] == fsd.FORWARD_STAGING_DISCOVERY_SCHEMA
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["forward_only"] is True
    assert result["selected"] is not None
    assert result["executable_pose_count"] >= 1
    assert result["selector_invocations"] <= 20
    assert result["unevaluated_pose_count"] == 0
    assert all(
        row["forward_only"] is True
        and row["execution_ready"] is True
        and row["source"] == "forward_staging_discovery"
        and row["forward_restaging"]["gear_sequence"] == ["FORWARD"]
        for row in result["candidates"]
    )
    families = {row["staging_family"] for row in result["candidates"]}
    assert "forward_straight" in families
    assert len(families) >= 2
    selected_lengths = [
        row["forward_restaging"]["path_length_m"]
        for row in result["candidates"]
    ]
    assert selected_lengths == sorted(selected_lengths)
    assert result["selected"]["disposition"] == "SELECTED"
    assert result["classification_counts"].get(fsd.FORWARD_FEASIBLE, 0) >= 1
    assert "parking_completed" not in result
    timing = result["operation_timing"]
    assert timing["started_utc"] and timing["finished_utc"]
    assert timing["elapsed_s"] >= 0.0
    assert timing["evidence_age_at_start_s"] is not None
    assert timing["evidence_age_at_end_s"] >= timing["evidence_age_at_start_s"]


def test_cheap_screen_runs_before_selector_and_never_calls_selector_for_rejected_pose(
    monkeypatch,
):
    events = []
    screen_poses = []

    def screen(**kwargs):
        events.append(("screen", tuple(kwargs["pose"])))
        screen_poses.append(tuple(kwargs["pose"]))
        return _fake_screen(**kwargs)

    def selector(**kwargs):
        events.append(("selector", tuple(kwargs["start_pose"])))
        return _qualification(kwargs["start_pose"], 18.0)

    monkeypatch.setattr(fsd, "_screen_staging_pose", screen)
    monkeypatch.setattr(
        fsd, "plan_reposition", lambda **kwargs: _fake_plan(kwargs["goal_pose"])
    )
    monkeypatch.setattr(fsd, "qualify_production_entry_route", selector)
    result = _discover(monkeypatch, max_selector_invocations=3)
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    first_selector_index = next(
        index for index, item in enumerate(events) if item[0] == "selector"
    )
    assert all(
        item[0] == "screen" for item in events[:first_selector_index]
    )
    assert len(screen_poses) >= len(
        [item for item in events if item[0] == "selector"]
    )
    for item in result["pose_dispositions"]:
        if item["selector_invoked"]:
            assert item["cheap_screen"] is not None
        if item["forward_plan"] is None or not item["forward_plan"].get("ok"):
            assert item["selector_invoked"] is False


def test_forward_discovery_respects_boundary_clearance_and_never_returns_unknown_as_ready(
    monkeypatch,
):
    monkeypatch.setattr(fsd, "_screen_staging_pose", _fake_screen)
    monkeypatch.setattr(
        fsd,
        "qualify_production_entry_route",
        lambda **kwargs: _qualification(kwargs["start_pose"], 18.0),
    )
    # With no live evidence the discovery must fail closed as UNKNOWN without
    # invoking any selector.
    calls = []
    monkeypatch.setattr(
        fsd,
        "qualify_production_entry_route",
        lambda **kwargs: calls.append(kwargs) or _qualification(kwargs["start_pose"]),
    )
    result = _discover(
        monkeypatch,
        validity=_validity(live_eligible=False),
    )
    assert result["status"] == fsd.UNKNOWN
    assert result["selected"] is None
    assert result["candidates"] == []
    assert calls == []


def test_cache_input_identity_prevents_stale_reuse(monkeypatch):
    compute_count = [0]

    def counting_planner(**kwargs):
        compute_count[0] += 1
        return _fake_plan(kwargs["goal_pose"])

    monkeypatch.setattr(fsd, "_screen_staging_pose", _fake_screen)
    monkeypatch.setattr(fsd, "plan_reposition", counting_planner)
    monkeypatch.setattr(
        fsd,
        "qualify_production_entry_route",
        lambda **kwargs: _qualification(kwargs["start_pose"], 18.0),
    )
    with deterministic_cache_scope("loop09-cache-test") as cache:
        first = _discover(monkeypatch)
        first_count = compute_count[0]
        second = _discover(monkeypatch)
        assert second["status"] == first["status"]
        assert compute_count[0] == first_count
        assert cache.stats["hits"] > 0
        assert "forward_staging_restaging_plan_v1" in cache.stats["by_namespace"]
        assert (
            cache.stats["by_namespace"]["forward_staging_restaging_plan_v1"][
                "hits"
            ]
            > 0
        )
        # Changing the obstacle geometry must invalidate the input-bound cache.
        third = _discover(
            monkeypatch,
            obstacle_points=((100.0, 100.0), (102.0, 100.0), (100.0, 102.0)),
        )
        assert compute_count[0] > first_count
        assert third["status"] == first["status"]
        # Changing evidence identity must also miss rather than reuse stale
        # evidence-keyed results.
        before_evidence_change = compute_count[0]
        fourth = _discover(
            monkeypatch,
            evidence=_evidence(
                captured_at="2026-12-18T08:42:13+00:00",
                source_id="loop09-fixture-2",
            ),
            validity=_validity(captured_at="2026-12-18T08:42:13+00:00"),
        )
        assert compute_count[0] > before_evidence_change
        assert fourth["status"] == first["status"]


def test_deadline_expiry_stops_discovery_and_preserves_unevaluated(monkeypatch):
    captured = datetime(2026, 12, 18, 8, 41, 13, tzinfo=timezone.utc)
    deadline = _deadline(captured)
    now = [captured + timedelta(seconds=10.0)]

    def expiring_planner(**kwargs):
        now[0] = captured + timedelta(seconds=1801.0)
        return _fake_plan(kwargs["goal_pose"])

    monkeypatch.setattr(fsd, "_screen_staging_pose", _fake_screen)
    monkeypatch.setattr(fsd, "plan_reposition", expiring_planner)
    calls = []
    monkeypatch.setattr(
        fsd,
        "qualify_production_entry_route",
        lambda **kwargs: calls.append(kwargs) or _qualification(kwargs["start_pose"]),
    )
    result = _discover(
        monkeypatch,
        timeline=now,
        evidence_deadline=deadline,
        validity=_validity(captured_at=captured.isoformat()),
        evidence=_evidence(captured_at=captured.isoformat()),
    )
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["selected"] is None
    assert calls == []
    assert result["selector_invocations"] == 0
    assert result["unevaluated_pose_count"] > 0
    assert result["evidence_deadline"]["expired"] is True
    assert any(
        item["disposition"] == "UNEVALUATED_EVIDENCE_EXPIRED"
        and item["classification"] == fsd.UNKNOWN
        for item in result["pose_dispositions"]
    )


def test_selector_budget_exhaustion_is_not_marked_infeasible(monkeypatch):
    monkeypatch.setattr(fsd, "_screen_staging_pose", _fake_screen)
    monkeypatch.setattr(
        fsd, "plan_reposition", lambda **kwargs: _fake_plan(kwargs["goal_pose"])
    )

    def rejecting_selector(**kwargs):
        return _qualification(
            kwargs["start_pose"],
            40.0,
            ok=False,
            execution_ready=False,
        )

    monkeypatch.setattr(fsd, "qualify_production_entry_route", rejecting_selector)
    result = _discover(monkeypatch, max_selector_invocations=1)
    assert result["status"] == "SEARCH_BUDGET_EXHAUSTED"
    assert result["selected"] is None
    assert result["selector_invocations"] == 1
    budget_items = [
        item
        for item in result["pose_dispositions"]
        if item["disposition"] == "UNEVALUATED_SELECTOR_BUDGET"
    ]
    assert budget_items
    assert all(item["classification"] == fsd.UNKNOWN for item in budget_items)
    assert all(
        "selector_budget_exhausted" in " ".join(item["reasons"])
        for item in budget_items
    )
    assert result["unevaluated_pose_count"] == len(budget_items)


# --------------------------------------------------------------------------- #
# WP2: joint support margin, multi-grade endpoint scenarios, forward priority
# --------------------------------------------------------------------------- #
def _joint_scenario(
    monkeypatch,
    *,
    required_steer_deg,
    required_fn=None,
    support_lower=30.0,
    restaging_ok=True,
    forward_only=True,
    endpoint_scenarios=None,
    fail_fast=False,
):
    evidence = SimpleNamespace(
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        high_command_sample_count=10,
        support_envelope_deg=31.991566255740914,
        response_ratio_low=0.7,
        captured_at=BASE_TIME.isoformat(),
    )
    nominal_pose = (-3.4, -16.19, math.radians(-90.0))
    nominal_qual = _qualification(nominal_pose, required_steer_deg)
    nominal = joint.nominal_from_qualification(nominal_qual, pose=nominal_pose)
    restaging = joint.RestagingQualification(
        ok=bool(restaging_ok),
        status=(
            joint.JOINT_STATUS_RESTAGING_INFEASIBLE
            if not restaging_ok
            else "FEASIBLE"
        ),
        maneuver_id="FAKE_FORWARD",
        topology="FORWARD_DUBINS",
        gear_sequence=("FORWARD",) if forward_only else ("REVERSE", "FORWARD"),
        path_length_m=2.0,
        phase_count=1,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.0,
        min_obstacle_clearance_m=0.45,
        min_boundary_clearance_m=0.50,
        remaining_budget_m=6.0,
        reasons=() if restaging_ok else ("no_geometry_fits_remaining_budget",),
        predicted_endpoint_pose=nominal_pose,
        predicted_position_error_m=0.0,
        predicted_heading_error_deg=0.0,
        maneuver_profile={"max_required_steer_deg": 27.0},
    )
    selector = _joint_selector(required_fn=required_fn)
    monkeypatch.setattr(joint, "qualify_production_entry_route", selector)
    monkeypatch.setattr(
        joint,
        "evaluate_post_execution_support",
        lambda ev, **kwargs: _support_bound(
            ev,
            required_steer_deg=kwargs["required_steer_deg"],
            lower=support_lower,
        ),
    )
    if endpoint_scenarios is None:
        endpoint_scenarios = [
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ]
    evaluation = joint.evaluate_joint_candidate(
        task_id="cap-sim-loop-09",
        nominal=nominal,
        current_pose=(-4.0343, -17.2351, math.radians(-88.959)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        entry_route_selector=lambda **kwargs: (_production_route(), {}),
        closed_loop_evidence=evidence,
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(captured_at=BASE_TIME.isoformat()),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        total_budget_m=15.0,
        endpoint_scenarios=endpoint_scenarios,
        restaging_qualification=restaging,
        fail_fast_endpoints=fail_fast,
        evidence_clock=lambda: BASE_TIME + timedelta(seconds=100.0),
    )
    return evaluation, selector


def test_joint_steering_margin_uses_support_lower_bound_across_endpoints(
    monkeypatch,
):
    nominal_pose = (-3.4, -16.19, math.radians(-90.0))

    def required_fn(pose):
        heading_delta = abs(
            math.degrees(pose[2] - nominal_pose[2])
        )
        return 25.0 + heading_delta

    evaluation, selector = _joint_scenario(
        monkeypatch,
        required_steer_deg=25.0,
        required_fn=required_fn,
        support_lower=30.0,
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            ),
            joint.EndpointScenario(
                "alignment_tolerance",
                joint.EndpointError(0.0, 0.0, 2.0),
                joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE,
            ),
        ],
    )
    assert evaluation.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert evaluation.robust is True
    metrics = evaluation.metrics
    assert metrics["steering_margin_deg"] == pytest.approx(3.0)
    assert metrics["worst_endpoint_support_steer_margin_deg"] == pytest.approx(
        3.0
    )
    assert metrics["support_lower_deg"] == pytest.approx(30.0)
    assert metrics["steering_degradation_reserve_deg"] == pytest.approx(1.5)
    assert metrics["restaging_forward_only"] is True
    assert metrics["restaging_max_steering_deg"] == pytest.approx(27.0)
    assert metrics["evidence_remaining_s"] > 0
    by_grade = metrics["worst_endpoint_support_steer_margin_by_grade"]
    assert by_grade[joint.ENDPOINT_EVIDENCE_PLAN_PREDICTION] == pytest.approx(5.0)
    assert by_grade[joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED] == pytest.approx(4.0)
    assert by_grade[joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE] == pytest.approx(3.0)
    margins = metrics["endpoint_steering_margins"]
    assert len(margins) == 3
    assert all(item["support_lower_deg"] == pytest.approx(30.0) for item in margins)
    assert len(selector.calls) == 3


@pytest.mark.parametrize(
    "required_steer,support_lower",
    (
        (30.417, 29.8587),  # R5.110 known failure (CAP-SIM-LOOP-08 fixture)
        (31.708, 30.8713),  # R4.856 known failure (CAP-SIM-LOOP-08 fixture)
    ),
)
def test_known_staging_support_failures_stay_execution_support_insufficient(
    monkeypatch, required_steer, support_lower
):
    evaluation, selector = _joint_scenario(
        monkeypatch,
        required_steer_deg=required_steer,
        support_lower=support_lower,
    )
    assert (
        evaluation.status
        == joint.JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
    )
    assert evaluation.robust is False
    assert selector.calls == []


def test_r6_110_forward_only_infeasible_is_rejected_without_endpoint_selector(
    monkeypatch,
):
    evaluation, selector = _joint_scenario(
        monkeypatch,
        required_steer_deg=26.151,
        support_lower=30.8713,
        restaging_ok=False,
    )
    assert evaluation.status == joint.JOINT_STATUS_RESTAGING_INFEASIBLE
    assert evaluation.robust is False
    assert selector.calls == []


def test_forward_only_candidate_ranks_ahead_even_with_smaller_margin():
    def evaluation(candidate_id, *, forward_only, margin, path=2.0):
        nominal = joint.NominalEntryEvidence(
            ok=True,
            pose=(-3.4, -16.19, math.radians(-90.0)),
            candidate_id=candidate_id,
        )
        restaging = joint.RestagingQualification(
            ok=True,
            status="FEASIBLE",
            gear_sequence=("FORWARD",) if forward_only else ("REVERSE", "FORWARD"),
            path_length_m=path,
            maneuver_profile={"max_required_steer_deg": 20.0},
        )
        return joint.JointCandidateEvaluation(
            status=joint.JOINT_STATUS_ROBUST_EXECUTABLE,
            nominal=nominal,
            restaging=restaging,
            metrics={
                "worst_endpoint_support_steer_margin_deg": margin,
                "worst_steer_margin_deg": 15.0,
                "worst_endpoint_preview_clearance_m": 0.3,
                "restaging_min_boundary_clearance_m": 0.5,
                "restaging_min_obstacle_clearance_m": 0.4,
                "restaging_remaining_budget_m": 5.0,
                "restaging_path_length_m": path,
                "restaging_max_steering_deg": 20.0,
                "restaging_forward_only": forward_only,
                "evidence_remaining_s": 1000.0,
            },
        )

    forward = evaluation("FORWARD", forward_only=True, margin=2.0)
    reverse = evaluation("REVERSE", forward_only=False, margin=8.0)
    ordered = sorted([reverse, forward], key=joint._lexicographic_rank)
    assert ordered[0] is forward


def test_select_robust_staging_requests_forward_only_restaging(monkeypatch):
    calls = []

    def planner(**kwargs):
        calls.append(dict(kwargs))
        return rm.plan_reposition(
            start_pose=kwargs["start_pose"],
            goal_pose=kwargs["goal_pose"],
            footprint=kwargs["footprint"],
            obstacle_points=kwargs["obstacle_points"],
            bay_polygon=kwargs["bay_polygon"],
            entry_route_length_m=kwargs["entry_route_length_m"],
            total_budget_m=kwargs.get("total_budget_m", 15.0),
            required_clearance_m=kwargs.get("required_clearance_m", 0.2),
            boundary_clearance_m=kwargs.get("boundary_clearance_m", 0.1),
            telemetry=kwargs.get("telemetry"),
            forward_only=bool(kwargs.get("forward_only")),
        )

    row = {
        "pose": {"x": -4.0, "y": -11.5, "yaw_deg": -90.0},
        "candidate_id": "FORWARD_CANDIDATE",
        "family": "FORWARD_DUBINS",
        "production_route_hash": "route-forward",
        "route_length_m": 6.0,
        "predicted_executed_clearance_m": 0.4,
        "min_obstacle_clearance_m": 0.5,
        "required_steer_deg": 10.0,
        "support_envelope_deg": 31.991566255740914,
        "margins": {
            "steer_margin_deg": 21.99,
            "preview_clearance_margin_m": 0.2,
            "preview_cross_track_margin_m": 0.45,
            "route_clearance_margin_m": 0.3,
        },
        "start_heading_error_deg": 0.1,
        "start_offset_m": 0.01,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
        "forward_only": True,
        "source": "forward_staging_discovery",
    }
    selector = _joint_selector(required_fn=lambda pose: 10.0)
    monkeypatch.setattr(joint, "qualify_production_entry_route", selector)
    monkeypatch.setattr(
        joint,
        "evaluate_post_execution_support",
        lambda ev, **kwargs: _support_bound(
            ev,
            required_steer_deg=kwargs["required_steer_deg"],
            lower=30.0,
        ),
    )
    selection = joint.select_robust_staging(
        task_id="cap-sim-loop-09",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": [row],
            "selector_invocations": 1,
            "search_bounds": {"poses_enumerated": 1},
        },
        current_pose=START,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_BAY,
        entry_route_selector=lambda **kwargs: (_production_route(), {}),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=planner,
        error_aware_candidates=False,
        stop_on_first_robust=True,
        forward_only_restaging=True,
    )
    assert calls
    assert all(call.get("forward_only") is True for call in calls)
    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.selected is not None
    assert all(
        gear == "FORWARD"
        for gear in selection.selected.restaging.gear_sequence
    )
    assert selection.stats["forward_only_restaging"] is True


# --------------------------------------------------------------------------- #
# WP4-WP5: forward discovery failure is SAFE_STOP; actual endpoint replanning
# --------------------------------------------------------------------------- #
def _recovery_target():
    return CAP08._RelocatableTarget()


def _recovery_harness(monkeypatch, align03, target, *, discovery_result):
    session, ego = CAP08._session(align03, dx=0.0)
    controlled_now = BASE_TIME + timedelta(seconds=120.0)

    class _FrozenDatetime(datetime):
        @classmethod
        def now(cls, tz=None):
            if tz is None:
                return controlled_now.replace(tzinfo=None)
            return controlled_now.astimezone(tz)

    monkeypatch.setattr(align03, "datetime", _FrozenDatetime)
    evidence = SimpleNamespace(
        support_envelope_deg=32.0,
        source_id="fixture",
        captured_at=BASE_TIME.isoformat(),
    )
    monkeypatch.setattr(
        align03,
        "_fresh_steering_evidence",
        lambda **kwargs: (evidence, {"source": "fixture"}),
    )
    monkeypatch.setattr(
        align03,
        "evaluate_steering_evidence_validity",
        lambda *args, **kwargs: _validity(captured_at=BASE_TIME.isoformat()),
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
        lambda **kwargs: pytest.fail("legacy reverse staging search was used"),
    )
    discovery_calls = []

    def fake_discovery(**kwargs):
        discovery_calls.append(dict(kwargs))
        return copy.deepcopy(discovery_result)

    monkeypatch.setattr(
        align03, "discover_forward_staging_pose", fake_discovery
    )
    return session, ego, evidence, discovery_calls


def test_forward_discovery_failure_is_safe_stop_without_motion(
    monkeypatch, tmp_path
):
    with _load_align("cap_sim_loop_09_forward_safe_stop") as align03:
        target = _recovery_target()
        discovery = {
            "schema": fsd.FORWARD_STAGING_DISCOVERY_SCHEMA,
            "status": "NO_FORWARD_FEASIBLE_STAGING",
            "selected": None,
            "candidates": [],
            "candidates_returned": 0,
            "candidate_capacity": None,
            "candidates_truncated": False,
            "executable_pose_count": 0,
            "selector_invocations": 0,
            "pose_dispositions": [
                {
                    "pose": {"x": -4.0, "y": -9.0, "yaw_deg": -90.0},
                    "disposition": fsd.REVERSE_REQUIRED,
                    "classification": fsd.REVERSE_REQUIRED,
                    "reasons": ["reverse_straight_only_connection"],
                }
            ],
            "search_bounds": {"domain_pose_count": 1},
            "termination_reason": "no_forward_feasible_staging_candidate",
        }
        session, ego, _evidence, discovery_calls = _recovery_harness(
            monkeypatch,
            align03,
            target,
            discovery_result=discovery,
        )
        executed = []
        monkeypatch.setattr(
            align03,
            "execute_reposition_plan",
            lambda **kwargs: executed.append(kwargs) or pytest.fail(
                "motion must not execute without a forward candidate"
            ),
        )
        measurement = SimpleNamespace(
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0}
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=CAP08._valid_authorization(target),
            out_dir=tmp_path,
            measurement=measurement,
            state=state,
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
            forward_only_staging=True,
        )
        assert result["ok"] is False
        assert result["reason"] == "no_forward_feasible_staging"
        assert result["record"]["staging_status"] == "NO_FORWARD_FEASIBLE_STAGING"
        assert result["record"]["forward_staging_discovery"]["status"] == (
            "NO_FORWARD_FEASIBLE_STAGING"
        )
        assert result["record"]["evaluated_candidates"]
        assert result["record"]["unevaluated_candidates"] == []
        assert discovery_calls
        assert discovery_calls[0]["boundary_clearance_m"] == pytest.approx(0.10)
        assert discovery_calls[0]["region_y_min"] == pytest.approx(-10.0)
        assert executed == []
        assert (tmp_path / "forward_staging_discovery.json").is_file()


def test_forward_restaging_replans_entry_from_actual_terminal_pose(
    monkeypatch, tmp_path
):
    with _load_align("cap_sim_loop_09_forward_replan") as align03:
        target = _recovery_target()
        row = {
            "pose": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
            "candidate_id": "FORWARD_CANDIDATE",
            "family": "FORWARD_DUBINS",
            "required_steer_deg": 5.0,
            "route_length_m": 9.0,
            "distance_from_current_m": 1.0,
            "forward_only": True,
            "source": "forward_staging_discovery",
        }
        discovery = {
            "schema": fsd.FORWARD_STAGING_DISCOVERY_SCHEMA,
            "status": "EXECUTABLE_STAGING_FOUND",
            "selected": dict(row, disposition="SELECTED"),
            "candidates": [row],
            "candidates_returned": 1,
            "candidate_capacity": None,
            "candidates_truncated": False,
            "executable_pose_count": 1,
            "selector_invocations": 1,
            "pose_dispositions": [
                {
                    "pose": row["pose"],
                    "disposition": "FORWARD_FEASIBLE",
                    "classification": fsd.FORWARD_FEASIBLE,
                    "reasons": [],
                }
            ],
            "search_bounds": {"domain_pose_count": 1},
            "termination_reason": "forward_feasible_staging_found",
        }
        session, ego, _evidence, discovery_calls = _recovery_harness(
            monkeypatch,
            align03,
            target,
            discovery_result=discovery,
        )
        maneuver = CAP08._straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        forward_plan = CAP08._plan(maneuver)
        selection_meta = {"status": "ROBUST_EXECUTABLE", "robust": True}
        candidate = SimpleNamespace(
            row=row,
            pose=(1.0, 0.0, 0.0),
            plan=forward_plan,
            restaging=SimpleNamespace(
                gear_sequence=("FORWARD",),
                path_length_m=1.0,
                maneuver_profile={"max_required_steer_deg": 0.0},
            ),
            joint=SimpleNamespace(
                status="ROBUST_EXECUTABLE",
                to_metadata=lambda: {"status": "ROBUST_EXECUTABLE"},
            ),
        )
        selection = SimpleNamespace(
            status="ROBUST_EXECUTABLE",
            robust=True,
            selected=candidate,
            robust_candidates=(candidate,),
            termination_reason="robust_found",
            stats={
                "evaluated_candidates": [{"candidate_id": "FORWARD_CANDIDATE"}],
                "unevaluated_candidates": [],
                "termination_category": "robust_found",
            },
            to_metadata=lambda: selection_meta,
        )
        selection_calls = []

        def fake_select(**kwargs):
            selection_calls.append(dict(kwargs))
            return selection

        monkeypatch.setattr(align03, "select_robust_staging", fake_select)
        monkeypatch.setattr(
            align03, "plan_reposition", lambda **kwargs: forward_plan
        )
        execution_calls = []

        def spy_execute(**kwargs):
            execution_calls.append(dict(kwargs))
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
                "state": {
                    "x": 1.0,
                    "y": 0.0,
                    "yaw_rad": 0.0,
                    "speed": 0.0,
                },
            }

        monkeypatch.setattr(align03, "execute_reposition_plan", spy_execute)
        # Actual measured endpoint after forward restaging differs from the
        # planned staging pose; Entry must be rebuilt/re-evaluated there.
        actual_pose = (1.06, -0.032, math.radians(0.9))
        measurement = SimpleNamespace(
            lateral_error_m=-0.032,
            heading_error_deg=0.9,
            longitudinal_error_m=0.06,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {
            "x": actual_pose[0],
            "y": actual_pose[1],
            "yaw_rad": actual_pose[2],
            "yaw_deg": 0.9,
            "speed": 0.0,
        }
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
        feasibility_targets = []

        def fake_entry_feasibility(**kwargs):
            feasibility_targets.append(dict(kwargs))
            return (
                SimpleNamespace(
                    ok=True,
                    reasons=(),
                    execution_ready=True,
                    evidence_status="VALID",
                    required_steer_deg=12.0,
                    support_envelope_deg=31.99,
                    to_metadata=lambda: {
                        "ok": True,
                        "execution_ready": True,
                        "pose": list(kwargs["pose"]),
                    },
                ),
                {"source": "fresh-fixture"},
            )

        monkeypatch.setattr(
            align03, "_evaluate_entry_feasibility_live", fake_entry_feasibility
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
            authorization=CAP08._valid_authorization(target),
            out_dir=tmp_path,
            measurement=SimpleNamespace(
                lateral_error_m=0.0,
                heading_error_deg=0.0,
                longitudinal_error_m=0.0,
                stability=SimpleNamespace(stable=True),
                to_metadata=lambda: {},
            ),
            state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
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
            forward_only_staging=True,
        )
    assert result["ok"] is True, result.get("reason")
    assert discovery_calls
    assert discovery_calls[0]["region_y_min"] == pytest.approx(-10.0)
    assert selection_calls
    assert selection_calls[0]["forward_only_restaging"] is True
    assert execution_calls
    assert execution_calls[0]["plan"] is forward_plan
    assert all(
        gear == "FORWARD"
        for gear in forward_plan.selected.maneuver.gear_sequence
    )
    assert feasibility_targets
    assert tuple(feasibility_targets[-1]["pose"]) == pytest.approx(actual_pose)
    record = result["record"]
    assert record["forward_staging_discovery"]["status"] == (
        "EXECUTABLE_STAGING_FOUND"
    )
    assert record["entry_feasibility_after_reposition"]["ok"] is True
    assert record["post_execution_revalidation"]["measured_pose"]["x"] == (
        pytest.approx(actual_pose[0])
    )
    assert record["post_execution_revalidation"]["measured_pose"]["y"] == (
        pytest.approx(actual_pose[1])
    )
    assert result["entry_final"] is not None

def test_forward_discovery_stays_in_simulation_authorization_boundary():
    from vln.runtime_mode import (
        RunMode,
        motion_capability,
        production_dispatch_decision,
        tagged_evidence_scope,
    )

    simulation = motion_capability(
        RunMode.SIMULATION_DEVELOPMENT,
        simulation_motion_enabled=True,
    )
    assert simulation["allowed"] is True
    assert simulation["simulation_motion"] is True
    assert simulation["production_vehicle_connected"] is False
    assert motion_capability(
        RunMode.SIMULATION_DEVELOPMENT,
        simulation_motion_enabled=False,
    )["allowed"] is False
    assert motion_capability(
        RunMode.PRODUCTION_EXECUTION,
        production_authorization_configured=False,
    )["allowed"] is False
    assert production_dispatch_decision(
        {
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
            "simulation_motion": True,
        }
    ) == "motion_dispatch_forbidden_in_simulation_development"
    assert production_dispatch_decision(
        {"runtime_mode": RunMode.PRODUCTION_EXECUTION}
    ) is None
    scope = tagged_evidence_scope(RunMode.SIMULATION_DEVELOPMENT)
    assert scope["production_evidence_allowed"] is False
    assert scope["simulation_development"] is True

