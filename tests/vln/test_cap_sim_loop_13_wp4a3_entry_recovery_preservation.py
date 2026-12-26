"""CAP-SIM-LOOP-13-WP4-A3: Entry recovery preservation and deadline propagation.

Offline unit tests only. No CARLA, Kernel, session or vehicle motion is used.
"""

from __future__ import annotations

import math
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import (
    find_executable_entry_staging_pose,
    staging_search_budget_preflight,
)
from vln.carla.entry_reachability import ClosedLoopEvidence
from vln.carla.evidence_deadline import (
    active_deadline_snapshot,
    build_evidence_deadline,
    evidence_deadline_scope,
    raise_if_active_deadline_expired,
)
from vln.parking import entry_recovery
from vln.parking.entry import EntryBudget, EntryRoute, EntryTolerances
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT

BASE = datetime(2026, 12, 16, 3, 0, 0, tzinfo=timezone.utc)
CAPTURED = BASE - timedelta(seconds=178.0)
POSE = (0.0, 0.0, math.radians(90.0))
STAGING_POSE = (-3.4, -16.19, math.radians(-90.0))


def _evidence(captured=CAPTURED):
    low = 0.79
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-wp4a3",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=341,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=0.757488,
        notes="WP4-A3 test",
        scope_notes="offline",
        captured_at=captured.isoformat(),
        source_episode_id="run-wp4a3",
        source_telemetry_ref="alignment/kernel_bridge_transactions.live.jsonl",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
    )


def _fake_route(pose):
    from vln.carla.entry_route import build_segments
    from vln.carla.route_control import cumulative_lengths
    from vln.parking.entry import entry_route_hash

    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = tuple(
        (x + forward[0] * step, y + forward[1] * step)
        for step in (0.0, 1.0, 2.0, 3.0)
    )
    cumulative = tuple(cumulative_lengths(points))
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=yaw,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=points[-1],
        target_heading_rad=yaw,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="wp4a3-test",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=pose,
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=points[-1],
        target_heading_rad=yaw,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"bay03-entry-{route_hash[:12]}",
        source="wp4a3 test route",
    )


def _fake_audit(*, clearance=0.30, selected=True, candidate_id="FAKE"):
    return {
        "ok": selected,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {
                    "candidate_id": candidate_id,
                    "family": "FAKE",
                    "route_source": "fake",
                }
                if selected
                else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": selected,
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": selected,
            "required_command": 0.6,
            "support_envelope_deg": 32.0,
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": clearance,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": selected,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": clearance,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


@pytest.fixture
def fake_screen(monkeypatch):
    def _screen(**kwargs):
        pose = kwargs["pose"]
        return {
            "ready": True,
            "validated_count": 1,
            "generation_error": None,
            "best": {
                "candidate_id": "BROAD_PHASE_BEST",
                "margins": {
                    "preview_clearance_margin_m": 0.11,
                    "preview_cross_track_margin_m": 0.10,
                    "route_clearance_margin_m": 0.12,
                    "steer_margin_deg": 10.0,
                },
            },
            "gap": None,
            "reasons": [],
            "pose": pose,
        }

    monkeypatch.setattr(em, "_screen_staging_pose", _screen)


def _staging_search(
    *,
    selector,
    evidence_deadline=None,
    evidence_clock=None,
    stop_on_first=False,
    labels=(0.0, -1.0, 1.0),
    max_poses=3,
    max_selector_invocations=3,
    restaging_reserve_s=None,
    entry_execution_reserve_s=None,
    estimated_pose_screen_s=None,
    estimated_entry_qualification_s=None,
):
    evidence = _evidence()
    kwargs = dict(
        task_id="wp4a3-test",
        current_pose=POSE,
        production_route=_fake_route(POSE),
        entry_xy=(0.0, 1.0),
        target_pose=(0.0, 2.0),
        target_heading_rad=POSE[2],
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((10.0, 10.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(POSE[0], POSE[1]),
        alignment_reference_heading_rad=POSE[2],
        closed_loop_evidence=evidence,
        entry_route_selector=selector,
        evidence_validity=SimpleNamespace(
            live_eligible=True,
            reasons=(),
            mode="live",
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=labels,
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=max_poses,
        max_selector_invocations=max_selector_invocations,
        require_tracking_preview=True,
        stop_on_first=stop_on_first,
        max_candidates=None,
        evidence_deadline=evidence_deadline,
        evidence_clock=evidence_clock,
    )
    if restaging_reserve_s is not None:
        kwargs["restaging_reserve_s"] = restaging_reserve_s
    if entry_execution_reserve_s is not None:
        kwargs["entry_execution_reserve_s"] = entry_execution_reserve_s
    if estimated_pose_screen_s is not None:
        kwargs["estimated_pose_screen_s"] = estimated_pose_screen_s
    if estimated_entry_qualification_s is not None:
        kwargs["estimated_entry_qualification_s"] = (
            estimated_entry_qualification_s
        )
    return find_executable_entry_staging_pose(**kwargs)


def _deadline(captured=CAPTURED, max_age_s=1800.0):
    return build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": captured.isoformat(),
                "max_age_s": max_age_s,
            }
        ]
    )


# ---------------------------------------------------------------------------
# P0-A: deadline abort preserves fully qualified executable candidates
# ---------------------------------------------------------------------------


def test_deadline_abort_without_executable_candidate_preserves_empty(
    fake_screen,
):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        now[0] = CAPTURED + timedelta(seconds=1801)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit(
            selected=False
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
    )
    assert len(calls) == 1
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["deadline_aborted"] is True
    assert result["selected"] is None
    assert result["candidates"] == []
    assert result["executable_pose_count"] == 0
    assert result["broad_phase_ready_count"] >= 1
    assert result["qualification_status"] == (
        "NO_FULLY_QUALIFIED_EXECUTABLE_CANDIDATE"
    )
    assert result["evidence_freshness"]["expired"] is True


def test_deadline_abort_preserves_single_fully_qualified_candidate(
    fake_screen,
):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(kwargs["actual_pose"])
        if len(calls) == 1:
            return _fake_route(pose), _fake_audit(
                selected=True, candidate_id="QUALIFIED_ONE"
            )
        now[0] = CAPTURED + timedelta(seconds=1801)
        return _fake_route(pose), _fake_audit(selected=False)

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        stop_on_first=False,
    )
    assert len(calls) == 2
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["deadline_aborted"] is True
    assert result["termination_reason"] == "evidence_expired_during_staging_search"
    assert result["qualification_status"] == (
        "FULLY_QUALIFIED_EXECUTABLE_CANDIDATES_PRESERVED"
    )
    assert result["executable_pose_count"] == 1
    assert len(result["candidates"]) == 1
    assert result["selected"] is not None
    assert result["selected"]["candidate_id"] == "QUALIFIED_ONE"
    assert result["selected"]["qualification_status"] == (
        "FULLY_QUALIFIED_EXECUTABLE"
    )
    assert result["selected"]["usable_after_abort"] is False
    assert result["selected"]["evidence_expired"] is True
    assert result["evidence_freshness"]["usable_for_execution"] is False


def test_deadline_abort_multiple_candidates_uses_existing_ranking(fake_screen):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(kwargs["actual_pose"])
        if len(calls) == 1:
            return _fake_route(pose), _fake_audit(
                clearance=0.30, selected=True, candidate_id="LOW_MARGIN"
            )
        if len(calls) == 2:
            return _fake_route(pose), _fake_audit(
                clearance=0.35, selected=True, candidate_id="HIGH_MARGIN"
            )
        now[0] = CAPTURED + timedelta(seconds=1801)
        return _fake_route(pose), _fake_audit(selected=False)

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        labels=(0.0, -1.0, 1.0),
        stop_on_first=False,
    )
    assert len(calls) == 3
    assert result["deadline_aborted"] is True
    assert result["executable_pose_count"] == 2
    assert [row["candidate_id"] for row in result["candidates"]] == [
        "HIGH_MARGIN",
        "LOW_MARGIN",
    ]
    assert result["selected"]["candidate_id"] == "HIGH_MARGIN"


def test_broad_phase_ready_candidate_is_not_upgraded_on_abort(fake_screen):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]

    def selector(**kwargs):
        now[0] = CAPTURED + timedelta(seconds=1801)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit(
            selected=False
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        labels=(0.0,),
        max_poses=1,
        max_selector_invocations=1,
    )
    assert result["broad_phase_ready_count"] == 1
    assert result["executable_pose_count"] == 0
    assert result["selected"] is None
    assert result["candidates"] == []


def test_qualification_completed_then_deadline_expires_is_preserved(
    fake_screen, monkeypatch
):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    original = em.qualify_production_entry_route

    def wrapped(**kwargs):
        result = original(**kwargs)
        # The qualification completed while evidence was still valid; the
        # clock crosses the deadline exactly at the handoff boundary.
        now[0] = CAPTURED + timedelta(seconds=1800, microseconds=1)
        return result

    monkeypatch.setattr(em, "qualify_production_entry_route", wrapped)

    def selector(**kwargs):
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit(
            selected=True, candidate_id="BOUNDARY_OK"
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        labels=(0.0,),
        max_poses=1,
        max_selector_invocations=1,
    )
    assert result["deadline_aborted"] is True
    assert result["selected"] is not None
    assert result["selected"]["candidate_id"] == "BOUNDARY_OK"
    assert result["selected"]["usable_after_abort"] is False


def test_evidence_already_expired_before_search_aborts_without_selector(
    fake_screen,
):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=1801)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit()

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
    )
    assert calls == []
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["deadline_aborted"] is True
    assert result["termination_reason"] == "evidence_expired_during_staging_search"
    assert result["selected"] is None
    assert result["selector_invocations"] == 0


# ---------------------------------------------------------------------------
# P0-B: stop-on-first-executable semantics
# ---------------------------------------------------------------------------


def test_first_ready_but_not_executable_continues_search(fake_screen):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(kwargs["actual_pose"])
        if len(calls) == 1:
            return _fake_route(pose), _fake_audit(selected=False)
        return _fake_route(pose), _fake_audit(
            selected=True, candidate_id="SECOND_EXECUTABLE"
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        stop_on_first=True,
        labels=(0.0, -1.0),
        max_poses=2,
        max_selector_invocations=2,
    )
    assert len(calls) == 2
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["selected"]["candidate_id"] == "SECOND_EXECUTABLE"
    assert result["stop_on_first"] is True


def test_first_executable_candidate_stops_live_search(fake_screen):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit(
            selected=True, candidate_id="FIRST_EXECUTABLE"
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        stop_on_first=True,
        labels=(0.0, -1.0, 1.0),
        max_poses=3,
        max_selector_invocations=3,
    )
    assert len(calls) == 1
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["selector_invocations"] == 1
    assert result["selected"]["candidate_id"] == "FIRST_EXECUTABLE"


def test_non_live_full_search_still_collects_all_candidates(fake_screen):
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit(
            selected=True, candidate_id=f"CALL_{len(calls)}"
        )

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        stop_on_first=False,
        labels=(0.0, -1.0, 1.0),
        max_poses=3,
        max_selector_invocations=3,
    )
    assert len(calls) == 3
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["executable_pose_count"] == 3
    assert result["candidates_returned"] == 3


# ---------------------------------------------------------------------------
# P0-C / P0-D: budget preflight and deadline propagation
# ---------------------------------------------------------------------------


def test_budget_preflight_fails_closed_when_execution_reserve_unavailable():
    deadline = _deadline(
        captured=BASE - timedelta(seconds=1750.0), max_age_s=1800.0
    )
    snapshot = staging_search_budget_preflight(
        evidence_deadline=deadline,
        evidence_clock=lambda: BASE,
        max_poses=105,
        max_selector_invocations=20,
    )
    assert snapshot["ok"] is False
    assert snapshot["status"] == "SEARCH_BUDGET_INSUFFICIENT"
    assert snapshot["enforced"] is True
    assert any(
        "evidence_deadline_insufficient_for_search_with_execution_reserve"
        in reason
        for reason in snapshot["reasons"]
    )
    assert snapshot["available_search_s"] == pytest.approx(50.0 - 120.0)
    assert snapshot["budgets"]["pose_generation_budget"] == 105
    assert snapshot["budgets"]["geometry_audit_budget"] == 105
    assert snapshot["budgets"]["entry_qualification_budget"] == 20


def test_budget_preflight_failure_prevents_any_selector_call(fake_screen):
    deadline = _deadline(
        captured=BASE - timedelta(seconds=1750.0), max_age_s=1800.0
    )
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        return _fake_route(tuple(kwargs["actual_pose"])), _fake_audit()

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: BASE,
    )
    assert calls == []
    assert result["status"] == "SEARCH_BUDGET_INSUFFICIENT"
    assert result["selected"] is None
    assert result["selector_invocations"] == 0
    assert result["budget_preflight"]["ok"] is False


def test_search_budget_abort_reserves_time_and_preserves_candidate(
    fake_screen,
):
    captured = BASE - timedelta(seconds=1000.0)
    deadline = _deadline(captured=captured, max_age_s=1800.0)
    now = [BASE]
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(kwargs["actual_pose"])
        if len(calls) == 1:
            return _fake_route(pose), _fake_audit(
                selected=True, candidate_id="QUALIFIED_BEFORE_RESERVE"
            )
        now[0] = BASE + timedelta(seconds=500.0)
        return _fake_route(pose), _fake_audit(selected=False)

    result = _staging_search(
        selector=selector,
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
        stop_on_first=False,
        labels=(0.0, -1.0),
        max_poses=2,
        max_selector_invocations=2,
        restaging_reserve_s=400.0,
        entry_execution_reserve_s=0.0,
        estimated_pose_screen_s=0.0,
        estimated_entry_qualification_s=0.0,
    )
    assert result["status"] == "SEARCH_BUDGET_EXHAUSTED"
    assert result["abort_kind"] == "search_budget_deadline"
    assert result["abort_reason"] == "search_budget_reserved_for_execution"
    assert result["deadline_aborted"] is True
    assert result["selected"]["candidate_id"] == "QUALIFIED_BEFORE_RESERVE"
    assert result["evidence_freshness"]["expired"] is False
    assert result["selected"]["usable_after_abort"] is False


def test_entry_feasibility_propagates_deadline_and_fails_closed(
    monkeypatch,
):
    from vln.carla.alignment_scene import bay03_alignment_target

    target = bay03_alignment_target(
        task_id="wp4a3-test", obstacle_points=((100.0, 100.0),)
    )
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]
    calls = []

    def fake_builder(**kwargs):
        calls.append(kwargs)
        snapshot = active_deadline_snapshot()
        assert snapshot is not None
        assert snapshot["eligible"] is True
        now[0] = CAPTURED + timedelta(seconds=1801)
        raise_if_active_deadline_expired("fake_entry_builder")
        return None, {}

    monkeypatch.setitem(
        entry_recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        fake_builder,
    )
    feasibility = entry_recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=(0.0, 0.0, 0.0),
        task_id="wp4a3-test",
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
    )
    assert len(calls) == 1
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status == "EXPIRED"
    assert any(
        "evidence_deadline_expired_during_fake_entry_builder" in reason
        for reason in feasibility.reasons
    )


def test_entry_feasibility_rejects_expired_deadline_before_builder(monkeypatch):
    from vln.carla.alignment_scene import bay03_alignment_target

    target = bay03_alignment_target(
        task_id="wp4a3-test", obstacle_points=((100.0, 100.0),)
    )
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=1801)]
    calls = []

    def fake_builder(**kwargs):
        calls.append(kwargs)
        return None, {}

    monkeypatch.setitem(
        entry_recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        fake_builder,
    )
    feasibility = entry_recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=(0.0, 0.0, 0.0),
        task_id="wp4a3-test",
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
    )
    assert calls == []
    assert feasibility.ok is False
    assert feasibility.evidence_status == "EXPIRED"
    assert feasibility.reasons == (
        "evidence_deadline_expired_before_entry_feasibility",
    )


def test_expired_evidence_cannot_pass_historical_audit(monkeypatch):
    from vln.carla.alignment_scene import bay03_alignment_target

    target = bay03_alignment_target(
        task_id="wp4a3-test", obstacle_points=((100.0, 100.0),)
    )
    audit = _fake_audit(selected=True)
    audit["candidate_selection"]["candidate_id"] = "FAKE"
    audit["route_length_m"] = 8.0
    audit["returned_route_source"] = "fake"
    fake_route = _fake_route(POSE)

    def fake_builder(**kwargs):
        return fake_route, audit

    monkeypatch.setitem(
        entry_recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        fake_builder,
    )
    expired_validity = SimpleNamespace(
        mode="live",
        live_eligible=False,
        live_reasons=(),
        reasons=("evidence_expired",),
        policy_id="test",
        captured_at=CAPTURED.isoformat(),
        max_age_s=1800.0,
        to_metadata=lambda: {
            "valid": False,
            "live_eligible": False,
            "reasons": ["evidence_expired"],
        },
    )
    feasibility = entry_recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=POSE,
        task_id="wp4a3-test",
        closed_loop_evidence=_evidence(),
        evidence_validity=expired_validity,
        require_fresh_evidence=True,
    )
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status == "INVALID"
    assert any("evidence_expired" in reason for reason in feasibility.reasons)


def test_post_builder_deadline_expiry_is_rejected(monkeypatch):
    from vln.carla.alignment_scene import bay03_alignment_target

    target = bay03_alignment_target(
        task_id="wp4a3-test", obstacle_points=((100.0, 100.0),)
    )
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=10)]

    def fake_builder(**kwargs):
        now[0] = CAPTURED + timedelta(seconds=1801)
        return None, {}

    monkeypatch.setitem(
        entry_recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        fake_builder,
    )
    feasibility = entry_recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=(0.0, 0.0, 0.0),
        task_id="wp4a3-test",
        evidence_deadline=deadline,
        evidence_clock=lambda: now[0],
    )
    assert feasibility.ok is False
    assert feasibility.evidence_status == "EXPIRED"
    assert feasibility.reasons == (
        "evidence_deadline_expired_after_entry_feasibility",
    )


def test_nested_entry_feasibility_inherits_parent_deadline(monkeypatch):
    from vln.carla.alignment_scene import bay03_alignment_target

    target = bay03_alignment_target(
        task_id="wp4a3-test", obstacle_points=((100.0, 100.0),)
    )
    deadline = _deadline()
    now = [CAPTURED + timedelta(seconds=1801)]
    calls = []

    def fake_builder(**kwargs):
        calls.append(kwargs)
        return None, {}

    monkeypatch.setitem(
        entry_recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        fake_builder,
    )
    with evidence_deadline_scope(deadline, lambda: now[0]):
        feasibility = entry_recovery.evaluate_entry_start_feasibility(
            target=target,
            pose=(0.0, 0.0, 0.0),
            task_id="wp4a3-test",
        )
    assert calls == []
    assert feasibility.ok is False
    assert feasibility.evidence_status == "EXPIRED"
    assert feasibility.reasons == (
        "evidence_deadline_expired_before_entry_feasibility",
    )


def test_recovery_deadline_abort_helper_blocks_second_search(monkeypatch):
    import importlib.util
    import sys
    from pathlib import Path

    repo = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location(
        "wp4a3_align_helper", repo / "scripts" / "carla_cap07b03_align.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules["wp4a3_align_helper"] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        # The script imports CARLA-adjacent modules only inside functions; if a
        # local dependency is unavailable, read the helper source contract.
        source = (repo / "scripts" / "carla_cap07b03_align.py").read_text(
            encoding="utf-8"
        )
        assert "def _recovery_result_deadline_aborted(" in source
        assert "if deadline_aborted:" in source
        assert "deadline abort must not start a second unguarded" in source.lower()
        return
    assert module._recovery_result_deadline_aborted(
        {"ok": False, "reason": "telemetry_evidence_expired_during_search", "record": {}}
    ) is True
    assert module._recovery_result_deadline_aborted(
        {
            "ok": False,
            "reason": "no_executable_entry_staging_pose",
            "record": {"deadline_aborted": True},
        }
    ) is True
    assert module._recovery_result_deadline_aborted(
        {"ok": False, "reason": "no_executable_entry_staging_pose", "record": {}}
    ) is False
