"""CAP-SIM-LOOP-08: Entry recovery candidate prioritization and deadline closure.

Offline only: no CARLA, Kernel, permit or motion.
"""

from __future__ import annotations

import importlib.util
import math
import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import joint_staging_feasibility as joint
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.evidence_budget import build_evidence_budget_snapshot
from vln.carla.evidence_deadline import build_evidence_deadline
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
RUN6_ALIGNMENT = (
    REPO_ROOT
    / "docs/evidence/cap-sim-closed-loop-20261217-211943/alignment"
)
D2_REPLAY = (
    REPO_ROOT
    / "artifacts/cap-18-03-08-39-d2/replay/cache_enabled/result.json"
)
CURRENT = (-4.0343, -17.2351, math.radians(-88.959))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


def _load_test_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_test_module(
    "cap_sim_loop_08_a02_fixtures",
    REPO_ROOT / "tests/vln/test_cap16_02_03_02a02_steering_telemetry.py",
)


def _load_align(name: str):
    return A02._load_script(
        name, SCRIPTS / "carla_cap07b03_align.py", nav_constants=True
    )


def _validity(
    *,
    live_eligible: bool = True,
    reasons=(),
    captured_at: str | None = None,
    max_age_s: float = 1800.0,
):
    reasons = tuple(reasons)

    def to_metadata():
        payload = {
            "valid": bool(live_eligible),
            "live_eligible": bool(live_eligible),
            "reasons": list(reasons),
            "max_age_s": float(max_age_s),
        }
        if captured_at is not None:
            payload["captured_at"] = captured_at
        return payload

    return SimpleNamespace(
        live_eligible=live_eligible,
        reasons=reasons,
        captured_at=captured_at,
        max_age_s=float(max_age_s),
        to_metadata=to_metadata,
    )


def _row(
    pose,
    candidate_id,
    *,
    required_steer_deg=30.0,
    steer_margin_deg=None,
    preview_margin=0.20,
):
    if steer_margin_deg is None:
        steer_margin_deg = 31.991566255740914 - float(required_steer_deg)
    return {
        "pose": {
            "x": float(pose[0]),
            "y": float(pose[1]),
            "yaw_deg": math.degrees(float(pose[2])),
        },
        "candidate_id": candidate_id,
        "family": "FAKE",
        "production_route_hash": f"route-{candidate_id}",
        "route_length_m": 8.5,
        "predicted_executed_clearance_m": 0.30,
        "min_obstacle_clearance_m": 0.30,
        "required_steer_deg": float(required_steer_deg),
        "support_envelope_deg": 31.991566255740914,
        "margins": {
            "steer_margin_deg": float(steer_margin_deg),
            "preview_clearance_margin_m": float(preview_margin),
            "preview_cross_track_margin_m": 0.49,
            "route_clearance_margin_m": 0.25,
            "start_heading_margin_deg": 4.7,
            "start_offset_margin_m": 0.05,
        },
        "start_heading_error_deg": 0.2,
        "start_offset_m": 0.0,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
    }


def _fake_route(pose):
    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = (
        (x, y),
        (x + forward[0] * 1.5, y + forward[1] * 1.5),
        (x + forward[0] * 3.0, y + forward[1] * 3.0),
    )
    return SimpleNamespace(
        points=points,
        target_pose=points[-1],
        target_heading_rad=yaw,
        length_m=3.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.5f}-{y:.5f}-{yaw:.7f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def _fake_audit(*, clearance=0.30):
    selected = clearance >= EntryTolerances().obstacle_clearance_m
    return {
        "ok": selected,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {"candidate_id": "FAKE", "family": "FAKE"}
                if selected
                else None
            ),
            "reasons": (
                [] if selected else ["no_feasible_executable_entry_candidate"]
            ),
        },
        "execution_ready": selected,
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": selected,
            "required_command": 0.6,
            "support_envelope_deg": 31.0,
            "reasons": (
                [] if selected else ["no_feasible_executable_entry_candidate"]
            ),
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


def _selector(*, clearance_fn=None, on_call=None):
    calls = []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        calls.append(pose)
        if on_call is not None:
            on_call(pose)
        clearance = 0.30 if clearance_fn is None else float(clearance_fn(pose))
        return _fake_route(pose), _fake_audit(clearance=clearance)

    selector.calls = calls
    return selector


def _planner(*, ok=True, on_call=None):
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_S_CURVE_TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=3.3,
    )
    selected = SimpleNamespace(
        maneuver=maneuver,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.2,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=5.0,
    )
    plan = SimpleNamespace(
        ok=ok,
        status="FEASIBLE" if ok else "INFEASIBLE",
        reasons=() if ok else ("no_feasible",),
        selected=selected if ok else None,
    )

    def planner_fn(**kwargs):
        if on_call is not None:
            on_call(kwargs)
        return plan

    planner_fn.calls = []
    return planner_fn


def _select(
    rows,
    selector,
    planner,
    *,
    validity=None,
    clock=None,
    **overrides,
):
    base = dict(
        task_id="cap-sim-loop-08",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": rows,
            "selector_invocations": len(rows),
            "search_bounds": {"poses_enumerated": 105},
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=validity if validity is not None else _validity(),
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
        stop_on_first_robust=False,
    )
    if clock is not None:
        base["evidence_clock"] = clock
    base.update(overrides)
    return joint.select_robust_staging(**base)


def _run6_rows():
    path = RUN6_ALIGNMENT / "entry_recovery.json"
    if not path.is_file():
        pytest.skip("CAP-SIM-LOOP-06 staging fixture unavailable")
    record = json.loads(path.read_text(encoding="utf-8"))
    return list(record["staging_search"]["candidates"])


def test_low_steering_candidates_sort_first_and_keep_every_row():
    rows = [
        _row((-3.4, -16.19, -math.pi / 2), "R5110", required_steer_deg=30.417),
        _row((-3.7, -16.19, -math.pi / 2), "R4856", required_steer_deg=31.708),
        _row((-3.0, -15.19, -math.pi / 2), "R6110", required_steer_deg=26.151),
        _row((-3.4, -16.19, -math.pi / 2 - 0.05), "R5392", required_steer_deg=29.09),
    ]
    with _load_align("cap_sim_loop_08_align_sort") as align03:
        original_ids = [item["candidate_id"] for item in rows]
        ordered = sorted(
            rows,
            key=lambda row: align03._staging_candidate_sort_key(CURRENT, row),
        )
        assert [item["candidate_id"] for item in ordered] == [
            "R6110",
            "R5392",
            "R5110",
            "R4856",
        ]
        assert [item["candidate_id"] for item in ordered] == [
            "R6110",
            "R5392",
        ] + [cid for cid in original_ids if cid in ("R5110", "R4856")]
        assert sorted(item["candidate_id"] for item in ordered) == sorted(
            original_ids
        )
        assert len(ordered) == len(rows)

        fixture_rows = _run6_rows()
        fixture_sorted = sorted(
            fixture_rows,
            key=lambda row: align03._staging_candidate_sort_key(
                CURRENT, row
            ),
        )
        assert len(fixture_sorted) == len(fixture_rows) == 10
        assert fixture_sorted[0]["candidate_id"] == (
            "ARC_ADAPTIVE_SOLVED_R6.110"
        )
        assert fixture_sorted[0]["required_steer_deg"] == pytest.approx(26.151)
        assert fixture_sorted[-1]["candidate_id"] == (
            "ARC_ADAPTIVE_SOLVED_R4.856"
        )


def test_r6_110_enters_joint_evaluation_first_without_deleting_candidates():
    fixture_rows = _run6_rows()
    with _load_align("cap_sim_loop_08_align_joint") as align03:
        ordered = sorted(
            fixture_rows,
            key=lambda row: align03._staging_candidate_sort_key(
                CURRENT, row
            ),
        )
    selector = _selector()
    planner = _planner(ok=False)
    selection = _select(ordered, selector, planner)
    assert selection.evaluations
    assert selection.evaluations[0].nominal.candidate_id == (
        "ARC_ADAPTIVE_SOLVED_R6.110"
    )
    evaluated_ids = [
        item.nominal.candidate_id for item in selection.evaluations
    ]
    assert len(evaluated_ids) == len(ordered) == 10
    assert set(evaluated_ids) == {
        item["candidate_id"] for item in ordered
    }
    assert selection.stats["unevaluated_candidate_count"] == 0
    assert selection.stats["evaluated_candidate_count"] == 10
    assert all(
        item["outcome_category"] == "candidate_infeasible"
        for item in selection.stats["evaluated_candidates"]
    )


def test_candidate_order_does_not_change_feasibility_verdict():
    poses = [
        ((-3.4, -16.19, -math.pi / 2), "A", 30.417),
        ((-3.0, -15.19, -math.pi / 2), "B", 26.151),
        ((-3.7, -16.19, -math.pi / 2), "C", 31.708),
    ]
    rows = [
        _row(pose, cid, required_steer_deg=steer)
        for pose, cid, steer in poses
    ]
    first = _select(rows, _selector(), _planner(ok=True))
    second = _select(list(reversed(rows)), _selector(), _planner(ok=True))
    assert first.status == second.status
    assert first.robust == second.robust
    assert (first.selected is None) == (second.selected is None)
    if first.selected is not None:
        assert (
            first.selected.row["candidate_id"]
            == second.selected.row["candidate_id"]
        )
    first_map = {
        item.nominal.candidate_id: (item.status, tuple(item.reasons))
        for item in first.evaluations
    }
    second_map = {
        item.nominal.candidate_id: (item.status, tuple(item.reasons))
        for item in second.evaluations
    }
    assert first_map == second_map
    assert len(first.evaluations) == len(second.evaluations) == len(rows)
    assert len(first.stats["evaluated_candidates"]) == len(rows)


def test_deadline_between_candidates_stops_immediately_and_lists_unevaluated():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    now = [base + timedelta(seconds=10.0)]
    validity = _validity(
        captured_at=base.isoformat(), max_age_s=1800.0
    )
    rows = [
        _row((-3.4, -16.19, -math.pi / 2), "A", required_steer_deg=26.151),
        _row((-3.7, -16.19, -math.pi / 2), "B", required_steer_deg=30.417),
    ]

    def expire_after_first(_pose):
        if now[0] <= base + timedelta(seconds=100.0):
            now[0] = base + timedelta(seconds=1801.0)

    selector = _selector(on_call=expire_after_first)
    selection = _select(
        rows,
        selector,
        _planner(ok=True),
        validity=validity,
        clock=lambda: now[0],
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selection.robust is False
    assert selection.termination_reason == "evidence_expired_during_search"
    assert selection.stats["evidence_expired_during_search"] is True
    assert len(selector.calls) == 1  # second candidate never evaluated
    evaluated = selection.stats["evaluated_candidates"]
    unevaluated = selection.stats["unevaluated_candidates"]
    assert len(evaluated) == 1
    assert unevaluated
    assert all(
        item["assessment"] == joint.JOINT_STATUS_UNASSESSED
        and item["infeasible"] is False
        and item["outcome_category"] == "evidence_expired"
        for item in unevaluated
    )
    assert unevaluated[0]["candidate_id"] == "B"


def test_deadline_inside_candidate_after_restaging_plan_stops_immediately():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    now = [base + timedelta(seconds=10.0)]
    validity = _validity(
        captured_at=base.isoformat(), max_age_s=1800.0
    )
    rows = [
        _row((-3.4, -16.19, -math.pi / 2), "A", required_steer_deg=26.151),
        _row((-3.7, -16.19, -math.pi / 2), "B", required_steer_deg=30.417),
    ]

    def expire_during_plan(_kwargs):
        now[0] = base + timedelta(seconds=1801.0)

    selector = _selector()
    selection = _select(
        rows,
        selector,
        _planner(ok=True, on_call=expire_during_plan),
        validity=validity,
        clock=lambda: now[0],
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selection.termination_reason == "evidence_expired_during_search"
    assert selector.calls == []
    assert selection.stats["evaluated_candidate_count"] == 0
    unevaluated = selection.stats["unevaluated_candidates"]
    assert len(unevaluated) == 2
    assert unevaluated[0]["candidate_id"] == "A"
    assert unevaluated[0]["infeasible"] is False
    assert unevaluated[0]["assessment"] == joint.JOINT_STATUS_UNASSESSED
    assert "evidence_expired" in unevaluated[0]["assessment_reason"]
    assert unevaluated[0]["outcome_category"] == "evidence_expired"
    assert selection.stats["evidence_expired_boundary"].startswith("nominal:")
    assert selection.stats["evidence_expired_boundary"].endswith(
        "after_restaging_plan"
    )


def test_evaluated_and_unevaluated_accounting_distinguishes_budget():
    rows = [
        _row((-3.4, -16.19, -math.pi / 2), "A", required_steer_deg=26.151),
        _row((-3.7, -16.19, -math.pi / 2), "B", required_steer_deg=30.417),
        _row((-3.0, -15.19, -math.pi / 2), "C", required_steer_deg=31.708),
    ]
    selection = _select(
        rows,
        _selector(),
        _planner(ok=False),
        max_candidates=1,
    )
    assert selection.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    assert selection.stats["planning_budget_exhausted"] is True
    assert selection.stats["termination_category"] == "planning_budget_exhausted"
    evaluated = selection.stats["evaluated_candidates"]
    unevaluated = selection.stats["unevaluated_candidates"]
    assert len(evaluated) == 1
    assert evaluated[0]["candidate_id"] == "A"
    assert evaluated[0]["outcome_category"] == "candidate_infeasible"
    assert len(unevaluated) == 2
    assert {item["candidate_id"] for item in unevaluated} == {"B", "C"}
    assert all(
        item["assessment"] == joint.JOINT_STATUS_UNASSESSED
        and item["infeasible"] is False
        and item["outcome_category"] == "planning_budget_exhausted"
        for item in unevaluated
    )
    meta = selection.to_metadata()
    assert len(meta["evaluated_candidates"]) == 1
    assert len(meta["unevaluated_candidates"]) == 2
    assert meta["termination_category"] == "planning_budget_exhausted"


def test_stale_evidence_cannot_be_selected_or_authorized():
    rows = [_row((-3.4, -16.19, -math.pi / 2), "A")]
    selector = _selector()
    selection = _select(
        rows,
        selector,
        _planner(ok=True),
        validity=_validity(
            live_eligible=False, reasons=("closed_loop_evidence_expired",)
        ),
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.robust is False
    assert selection.selected is None
    assert selector.calls == []


def _evidence_with_window(captured: datetime) -> ClosedLoopEvidence:
    low = 0.7899152161911336
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-06",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=341,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=0.8457317951767424,
        response_ratio_high=0.918661106961842,
        max_observed_command=0.757488,
        notes="offline budget fixture",
        scope_notes="offline",
        captured_at=captured.isoformat(),
        source_episode_id="cap-sim-closed-loop-20261217-211943",
        source_telemetry_ref="alignment/kernel_bridge_transactions.live.jsonl",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
        phase_qualification={
            "schema": "vln.carla.motion_phase_qualification.v1",
            "max_phase_age_s": 1800.0,
            "now_utc": "2026-12-17T13:44:52.360858+00:00",
            "qualified_capture_window": {
                "first_utc": "2026-12-17T13:30:30.601726+00:00",
                "last_utc": captured.isoformat(),
            },
        },
    )


def test_unified_evidence_budget_has_no_contradictory_age_or_remaining():
    captured = datetime.fromisoformat(
        "2026-12-17T13:41:13.128209+00:00"
    )
    evidence = _evidence_with_window(captured)
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    recovery_start = datetime.fromisoformat(
        "2026-12-17T13:44:52.525990+00:00"
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode="live",
        expectation=expectation,
        now_utc=recovery_start,
    )
    deadline = build_evidence_deadline(validity=validity, evidence=evidence)
    entry = build_evidence_budget_snapshot(
        validity=validity,
        evidence=evidence,
        evidence_deadline=deadline,
        now_utc=recovery_start,
        boundary="recovery_start",
    )
    assert entry["authoritative_evidence_timestamp"] == (
        "2026-12-17T13:41:13.128209+00:00"
    )
    assert entry["authoritative_deadline_at"] == (
        "2026-12-17T14:11:13.128209+00:00"
    )
    assert entry["max_age_s"] == pytest.approx(1800.0)
    assert entry["authoritative_age_s"] == pytest.approx(219.398, abs=0.01)
    assert entry["authoritative_remaining_s"] == pytest.approx(
        1580.602, abs=0.01
    )
    assert entry["authoritative_age_s"] + entry["authoritative_remaining_s"] == (
        pytest.approx(1800.0, abs=0.01)
    )
    assert entry["oldest_qualified_sample_timestamp"] == (
        "2026-12-17T13:30:30.601726+00:00"
    )
    assert entry["last_qualified_sample_timestamp"] == entry[
        "authoritative_evidence_timestamp"
    ]
    assert entry["time_fields"]["age_definition"].startswith("now_utc -")
    assert "received_utc" in entry["time_fields"]["transaction_timestamp"]
    assert entry["expired"] is False
    assert entry["eligible"] is True

    staging_exit = datetime.fromisoformat(
        "2026-12-17T14:02:18.551153+00:00"
    )
    later = build_evidence_budget_snapshot(
        validity=validity,
        evidence=evidence,
        evidence_deadline=deadline,
        now_utc=staging_exit,
        boundary="after_staging_search",
    )
    assert later["authoritative_deadline_at"] == entry[
        "authoritative_deadline_at"
    ]
    assert later["authoritative_age_s"] == pytest.approx(1265.423, abs=0.01)
    assert later["authoritative_remaining_s"] == pytest.approx(534.577, abs=0.01)
    assert later["authoritative_age_s"] + later["authoritative_remaining_s"] == (
        pytest.approx(1800.0, abs=0.01)
    )
    assert later["authoritative_age_s"] - entry["authoritative_age_s"] == (
        pytest.approx(
            (staging_exit - recovery_start).total_seconds(), abs=0.01
        )
    )
    # Exact boundary remains eligible; one microsecond later expires.
    at_deadline = build_evidence_budget_snapshot(
        validity=validity,
        evidence=evidence,
        evidence_deadline=deadline,
        now_utc=deadline.deadline_utc,
    )
    assert at_deadline["expired"] is False
    after_deadline = build_evidence_budget_snapshot(
        validity=validity,
        evidence=evidence,
        evidence_deadline=deadline,
        now_utc=deadline.deadline_utc + timedelta(microseconds=1),
    )
    assert after_deadline["expired"] is True


def test_initial_failure_is_preserved_alongside_recovery_terminal_reason():
    with _load_align("cap_sim_loop_08_align_merge") as align03:
        base = {}
        initial_meta = {
            "ok": False,
            "reasons": ["entry_recovery_no_execution_ready_candidate"],
        }
        initial_reasons = [
            "entry_recovery_no_execution_ready_candidate",
            "preview_obstacle_clearance:0.061<0.2",
        ]
        record = {
            "reason": "telemetry_evidence_expired_during_selection",
            "attempts": [{"attempt": 1}],
            "evaluated_candidates": [{"candidate_id": "A"}],
            "unevaluated_candidates": [{"candidate_id": "B"}],
            "evidence_age_at_recovery_start": 219.398,
            "evidence_age_at_each_selection_boundary": [
                {"boundary": "recovery_start"}
            ],
            "evidence_deadline": {"deadline_at": "14:11:13Z"},
            "evidence_budget": {"schema": "vln.carla.evidence_budget.v1"},
        }
        recovery_result = {
            "ok": False,
            "reason": "telemetry_evidence_expired_during_selection",
            "record": record,
        }
        merged = align03._merge_recovery_reporting_fields(
            base=base,
            recovery_result=recovery_result,
            initial_entry_feasibility=initial_meta,
            initial_rejection_reasons=initial_reasons,
        )
        assert merged is record
        assert base["initial_entry_feasibility"] == initial_meta
        assert base["initial_rejection_reasons"] == initial_reasons
        assert base["recovery_terminal_reason"] == (
            "telemetry_evidence_expired_during_selection"
        )
        assert base["recovery_terminal_reason"] not in (
            base["initial_rejection_reasons"]
        )
        assert record["initial_entry_feasibility"] == initial_meta
        assert record["initial_rejection_reasons"] == initial_reasons
        assert record["recovery_attempts"] == [{"attempt": 1}]
        assert record["evaluated_candidates"] == [{"candidate_id": "A"}]
        assert record["unevaluated_candidates"] == [{"candidate_id": "B"}]
        assert base["evaluated_candidates"] == [{"candidate_id": "A"}]
        assert base["unevaluated_candidates"] == [{"candidate_id": "B"}]
        assert base["evidence_age_at_recovery_start"] == pytest.approx(
            219.398
        )
        assert base["evidence_age_at_each_selection_boundary"] == [
            {"boundary": "recovery_start"}
        ]
        assert base["evidence_budget"] == {
            "schema": "vln.carla.evidence_budget.v1"
        }


def test_recovery_builder_replan_disable_matches_original_fixture_route():
    if not D2_REPLAY.is_file() or not (
        RUN6_ALIGNMENT / "reposition_performance.jsonl"
    ).is_file():
        pytest.skip("original recovery fixture unavailable")
    d2 = json.loads(D2_REPLAY.read_text(encoding="utf-8"))
    d2_route_hash = d2["phases"]["production_route_builder"]["route_hash"]
    first_record = None
    with (
        RUN6_ALIGNMENT / "reposition_performance.jsonl"
    ).open(encoding="utf-8") as handle:
        for line in handle:
            if line.strip():
                first_record = json.loads(line)
                break
    assert first_record is not None
    assert d2_route_hash.startswith("12c1347fc1fe")
    assert first_record["candidate_id"] == "bay03-entry-12c1347fc1fe"
    source = (SCRIPTS / "carla_cap07b03_align.py").read_text(
        encoding="utf-8"
    )
    start = source.index("def _execute_wide_reposition_recovery(")
    end = source.find("\ndef ", start + 10)
    recovery_source = source[start : end if end != -1 else None]
    assert "include_alignment_replan=False" in recovery_source
