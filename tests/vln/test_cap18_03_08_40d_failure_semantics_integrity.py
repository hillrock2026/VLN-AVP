"""CAP-18.03-08-40D: failure-stage and candidate-feasibility semantics.

Offline only: no CARLA server, Agent-Kernel Session/Permit/HMAC or vehicle
motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.parking import entry_recovery as recovery
from vln.parking.alignment import AlignmentTarget
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import restaging_failure_class
from vln.parking.restage_lifecycle import (
    POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE,
    POST_RESTAGE_FEASIBILITY_DEFERRED,
    POST_RESTAGE_FEASIBILITY_FEASIBLE,
    classify_post_restage_entry_feasibility,
    finalize_restage_recovery,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
TESTS = REPO_ROOT / "tests" / "vln"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "cap40d_cap08_fixtures",
    TESTS / "test_cap18_03_08_08_alignment_recovery.py",
)
R1 = _load_module(
    "cap40d_r1_fixtures",
    TESTS / "test_cap18_03_08_40a_r1_authorization_boundary.py",
)

FRESH_META = {"source": "fresh_live_transactions"}


def _route_stub():
    return SimpleNamespace(
        route_id="route-1",
        route_hash="hash-1",
        source="SELECTED_ROUTE",
        length_m=9.0,
        segments=(),
        points=(),
    )


def _alignment_target():
    return AlignmentTarget(
        task_id="cap40d-feasibility",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        entry_node_id="park_entry",
        entry_xy=(0.0, -21.0),
        reference_xy=(0.0, 0.0),
        reference_heading_rad=0.0,
        standoff_m=0.5,
        bay_polygon=BAY03_POLYGON,
        bay_center=(0.0, 0.0),
        footprint=PARKING_FOOTPRINT,
        region_x_min=-10.0,
        region_x_max=10.0,
        region_y_min=-10.0,
        region_y_max=10.0,
        obstacle_points=((100.0, 100.0),),
        source="offline fixture",
    )


def _candidate(
    candidate_id: str,
    *,
    status: str = "REJECTED",
    reasons: tuple[str, ...] = (),
    route=None,
    reachability: dict | None = None,
):
    return em.EntryCandidate(
        candidate_id=candidate_id,
        family="TEST",
        status=status,
        reasons=tuple(reasons),
        execution_supported=True,
        route=route,
        audit={"reachability": dict(reachability or {})},
    )


def _select(*candidates):
    return em._select(
        list(candidates),
        start_pose=(0.0, 0.0, 0.0),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )


def _row(
    candidate_id: str,
    state: str,
    *,
    status: str = "REJECTED",
    reasons: tuple[str, ...] = (),
    evidence_status: str | None = None,
    evaluation_complete: bool = True,
):
    return {
        "candidate_id": candidate_id,
        "family": "TEST",
        "status": status,
        "state": state,
        "evaluation_complete": evaluation_complete,
        "reasons": list(reasons),
        "reachability_status": None,
        "closed_loop_status": None,
        "evidence_status": evidence_status,
    }


def _feasibility(
    *,
    ok: bool = False,
    states: tuple[dict, ...],
    complete: bool = True,
    status: str = "INFEASIBLE",
    count: int | None = None,
    evidence_status: str = "VALID",
    reasons: tuple[str, ...] = (),
    reachability=None,
):
    return recovery.EntryStartFeasibility(
        ok=ok,
        reasons=(
            ()
            if ok
            else tuple(reasons or ("no_feasible_executable_entry_candidate",))
        ),
        required_steer_deg=46.507,
        max_steer_deg=45.0,
        route_length_m=9.0,
        min_obstacle_clearance_m=0.5,
        terminal_footprint_inside_bay=True,
        selection_status=status,
        candidate_count=len(states) if count is None else count,
        execution_ready=False,
        evidence_status=evidence_status,
        reachability=reachability,
        candidate_states=tuple(states),
        candidate_evaluation_complete=complete,
    )


def _feasibility_from_selection(
    monkeypatch,
    selection,
    *,
    evidence_valid: bool = True,
):
    target = _alignment_target()
    metadata = selection.to_metadata()
    audit = {
        "ok": False,
        "reasons": list(metadata.get("reasons") or ()),
        "candidate_selection": metadata,
        "turn": {"max_required_steer_deg": 46.507, "min_radius_m": 1.2},
        "reachability": None,
        "execution_ready": False,
        "min_obstacle_clearance_m": 0.5,
        "route_length_m": 9.0,
        "terminal_footprint_inside_bay": True,
        "summary_route_source": "NONE_UNSELECTED",
        "returned_route_source": "NONE_UNSELECTED",
    }
    route = SimpleNamespace(source="NONE_UNSELECTED")
    monkeypatch.setitem(
        recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        lambda **kwargs: (route, dict(audit)),
    )
    return recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=(0.0, 0.0, 0.0),
        task_id="cap40d-feasibility",
        closed_loop_evidence=SimpleNamespace(),
        evidence_validity=SimpleNamespace(
            live_eligible=evidence_valid,
            reasons=() if evidence_valid else ("evidence_expired",),
        ),
    )


def _feasible_selection_metadata() -> dict:
    feasible = _candidate(
        "FEASIBLE_CANDIDATE",
        status="VALIDATED",
        route=_route_stub(),
        reachability={"overall_reachability": "FEASIBLE_CLOSED_LOOP"},
    )
    unknown = _candidate(
        "UNKNOWN_CANDIDATE",
        status="VALIDATED",
        reasons=("sensor_frame_not_available",),
        route=_route_stub(),
    )
    selection = em.EntryCandidateSelection(
        status=em.ENTRY_SELECTION_SELECTED,
        candidates=(feasible, unknown),
        selected=feasible,
        execution_ready=True,
        selected_reachability={"overall_reachability": "FEASIBLE_CLOSED_LOOP"},
        candidate_states=(
            _row(
                "FEASIBLE_CANDIDATE",
                "FEASIBLE",
                status="VALIDATED",
                evidence_status="VALID",
            ),
            _row(
                "UNKNOWN_CANDIDATE",
                "UNKNOWN",
                status="VALIDATED",
                reasons=("sensor_frame_not_available",),
            ),
        ),
        candidate_evaluation_complete=False,
    )
    return selection.to_metadata()


# --------------------------------------------------------------------------- #
# Group A: failure-stage classification
# --------------------------------------------------------------------------- #
def test_a1_entry_not_feasible_after_restage_maps_to_entry_planning():
    assert (
        restaging_failure_class("entry_not_feasible_after_restage")
        == "ENTRY_PLANNING"
    )
    assert (
        restaging_failure_class("entry_not_feasible_after_restage:detail")
        == "ENTRY_PLANNING"
    )


def test_a2_unrelated_restaging_failures_remain_staging():
    for reason in (
        "no_executable_entry_staging_pose",
        "no_feasible_reposition_maneuver",
        "staging_search_budget_exhausted:20",
        "no_robust_staging:RESTAGING_INFEASIBLE",
        "no_robust_staging:SEARCH_BUDGET_EXHAUSTED",
    ):
        assert restaging_failure_class(reason) == "STAGING", reason


def test_a3_and_c1_production_restaging_failure_preserves_phase_and_reason(
    monkeypatch, tmp_path
):
    with R1.CAP08._load_align("cap40d_restaging_failure") as align03:
        with R1._load_live_parking() as live:
            target = R1.CAP08._RelocatableTarget()
            recovery_record = {
                "ok": False,
                "executed": True,
                "total_moved_m": 2.4,
                "reason": "entry_not_feasible_after_restage",
                "selected_staging": {"pose": {"x": 1.0, "y": 2.0, "yaw_deg": 3.0}},
                "endpoint": {"x": 1.0, "y": 2.0, "yaw_deg": 3.0},
                "entry_feasibility_after_reposition": {
                    "ok": False,
                    "selection_status": "INFEASIBLE",
                },
            }
            live.align03 = align03
            live.carla = SimpleNamespace(Transform=lambda: object())
            live.session01 = SimpleNamespace(
                _write_json=lambda path, payload: path.write_text(
                    json.dumps(payload), encoding="utf-8"
                ),
                _context_payload=lambda state: {"state": dict(state)},
            )
            monkeypatch.setattr(
                align03,
                "_measure",
                lambda *a, **kw: (
                    SimpleNamespace(to_metadata=lambda: {"pose": "fixture"}),
                    {
                        "x": 0.0,
                        "y": 0.0,
                        "yaw_deg": 0.0,
                        "yaw_rad": 0.0,
                        "speed": 0.0,
                        "frame": 0,
                    },
                    [],
                ),
            )
            monkeypatch.setattr(
                align03,
                "make_alignment_handler",
                lambda **kw: (lambda permit: {}),
            )
            monkeypatch.setattr(
                align03,
                "_execute_wide_reposition_recovery",
                lambda **kw: {
                    "ok": False,
                    "reason": "entry_not_feasible_after_restage",
                    "record": recovery_record,
                    "target": kw["target"],
                },
            )
            entry_calls = []
            monkeypatch.setattr(
                live.entry04,
                "main",
                lambda *a, **kw: entry_calls.append((a, kw)) or 0,
                raising=False,
            )
            record = live._run_entry_restaging(
                session=R1._Session(),
                ego=object(),
                host_client=None,
                bridge=None,
                binding=None,
                binding_path="",
                target=target,
                entry_result=R1._eligible_entry_result(),
                entry_dir=tmp_path / "entry",
                host_session_id="cap40d-session",
                host_context_revision=1,
                collision_events=[],
                state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
                approach_live={},
                out_dir=tmp_path / "restaging",
                authorization_metadata=R1._metadata(target),
                args=SimpleNamespace(host="127.0.0.1", port=2000),
                kernel_host="kernel_host",
                after_entry=None,
            )
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert record["reason"] == "entry_not_feasible_after_restage"
    assert record["failure_class"] == "ENTRY_PLANNING"
    assert "STAGING_FEASIBILITY_VALIDATION" in record["stages"]
    assert record["recovery"]["executed"] is True
    assert record["recovery"]["total_moved_m"] == pytest.approx(2.4)
    assert record["recovery"]["reason"] == "entry_not_feasible_after_restage"
    assert (
        record["recovery"]["entry_feasibility_after_reposition"]
        == recovery_record["entry_feasibility_after_reposition"]
    )
    assert entry_calls == []
    assert record.get("entry_motion") is False


# --------------------------------------------------------------------------- #
# Group B: candidate aggregation
# --------------------------------------------------------------------------- #
def test_b1_all_deterministically_infeasible_is_definitive(monkeypatch):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("obstacle_clearance:0.05<0.2",)),
    )
    assert selection.status == em.ENTRY_SELECTION_INFEASIBLE
    assert selection.candidate_evaluation_complete is True
    assert [row["state"] for row in selection.candidate_states] == [
        "INFEASIBLE",
        "INFEASIBLE",
    ]
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert feasibility.ok is False
    assert feasibility.selection_status == "INFEASIBLE"
    assert feasibility.evidence_status == "VALID"
    assert feasibility.candidate_count == 2
    assert feasibility.candidate_evaluation_complete is True
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )


def test_b2_infeasible_plus_unknown_is_not_definitive(monkeypatch):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate(
            "B",
            status="UNKNOWN",
            reasons=("sensor_frame_not_available",),
            route=_route_stub(),
        ),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert {row["state"] for row in selection.candidate_states} == {
        "INFEASIBLE",
        "UNKNOWN",
    }
    direct = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row("B", "UNKNOWN", reasons=("sensor_frame_not_available",)),
        )
    )
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b3_infeasible_plus_deferred_remains_recoverable():
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("closed_loop_evidence_expired",)),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert [row["state"] for row in selection.candidate_states] == [
        "INFEASIBLE",
        "DEFERRED",
    ]
    assert "entry_candidate_evidence_deferred" in selection.reasons
    direct = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row("B", "DEFERRED", reasons=("closed_loop_evidence_expired",)),
        )
    )
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b4_infeasible_plus_pending_evidence_remains_recoverable():
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate(
            "B",
            status="UNKNOWN",
            reasons=("clearance_evidence_missing",),
            route=_route_stub(),
        ),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert "entry_clearance_evidence_incomplete" in selection.reasons
    assert [row["state"] for row in selection.candidate_states] == [
        "INFEASIBLE",
        "PENDING_EVIDENCE",
    ]
    direct = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row("B", "PENDING_EVIDENCE", reasons=("clearance_evidence_missing",)),
        )
    )
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b5_expired_evidence_cannot_support_definitive_rejection():
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("closed_loop_evidence_expired",)),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    states = (
        _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
        _row("B", "INFEASIBLE", reasons=("closed_loop_evidence_expired",)),
    )
    assert (
        classify_post_restage_entry_feasibility(
            _feasibility(states=states), FRESH_META
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    assert (
        classify_post_restage_entry_feasibility(
            _feasibility(states=states),
            {"source": "fresh_live_transactions", "expired": True},
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    invalid_row = (
        _row(
            "A",
            "INFEASIBLE",
            reasons=("required_steer_exceeds_limit:46.5",),
            evidence_status="INVALID",
        ),
    )
    assert (
        classify_post_restage_entry_feasibility(
            _feasibility(states=invalid_row), FRESH_META
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b6_missing_evidence_cannot_support_definitive_rejection():
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate(
            "B",
            status="UNKNOWN",
            reasons=("clearance_evidence_missing",),
            route=_route_stub(),
        ),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    states = (
        _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
        _row("B", "INFEASIBLE", reasons=("clearance_evidence_missing",)),
    )
    assert (
        classify_post_restage_entry_feasibility(
            _feasibility(states=states), FRESH_META
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b7_evidence_conflict_prevents_definitive_infeasibility():
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("evidence_conflict:two_sources_disagree",)),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert "entry_candidate_evidence_conflict" in selection.reasons
    assert [row["state"] for row in selection.candidate_states] == [
        "INFEASIBLE",
        "EVIDENCE_CONFLICT",
    ]
    direct = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row(
                "B",
                "EVIDENCE_CONFLICT",
                reasons=("evidence_conflict:two_sources_disagree",),
            ),
        )
    )
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b8_feasible_candidate_wins_over_infeasible_and_unknown(
    monkeypatch,
):
    direct = _feasibility(
        ok=True,
        status="SELECTED",
        states=(
            _row("FEASIBLE", "FEASIBLE", status="VALIDATED"),
            _row("INFEASIBLE", "INFEASIBLE"),
            _row("UNKNOWN", "UNKNOWN"),
        ),
        complete=True,
    )
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_FEASIBLE
    )
    not_proven = _feasibility(
        ok=True,
        status="SELECTED",
        states=(_row("UNKNOWN", "UNKNOWN"),),
        complete=True,
    )
    assert (
        classify_post_restage_entry_feasibility(not_proven, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    target = _alignment_target()
    metadata = _feasible_selection_metadata()
    audit = {
        "ok": True,
        "reasons": (),
        "candidate_selection": metadata,
        "turn": {"max_required_steer_deg": 20.0, "min_radius_m": 4.5},
        "reachability": {
            "overall_reachability": "FEASIBLE_CLOSED_LOOP",
            "closed_loop_status": "FEASIBLE",
            "execution_ready": True,
            "reasons": (),
        },
        "execution_ready": True,
        "min_obstacle_clearance_m": 0.5,
        "route_length_m": 9.0,
        "terminal_footprint_inside_bay": True,
        "summary_route_source": "SELECTED_ROUTE",
        "returned_route_source": "SELECTED_ROUTE",
    }
    monkeypatch.setitem(
        recovery.ENTRY_ROUTE_SELECTORS,
        (target.bay_id, target.slot_node_id),
        lambda **kwargs: (_route_stub(), dict(audit)),
    )
    feasibility = recovery.evaluate_entry_start_feasibility(
        target=target,
        pose=(0.0, 0.0, 0.0),
        task_id="cap40d-feasible",
        closed_loop_evidence=SimpleNamespace(),
        evidence_validity=SimpleNamespace(live_eligible=True, reasons=()),
    )
    assert feasibility.ok is True
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_FEASIBLE
    )


def test_b9_empty_candidate_set_is_not_definitive(monkeypatch):
    selection = _select()
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert selection.selected is None
    assert selection.candidate_evaluation_complete is False
    assert "entry_candidate_set_empty" in selection.reasons
    direct = _feasibility(states=(), complete=False, count=0)
    assert (
        classify_post_restage_entry_feasibility(direct, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert feasibility.ok is False
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b10_incomplete_candidate_evaluation_is_not_definitive(monkeypatch):
    selection = _select(
        _candidate("A", reasons=("entry_route_build_failed:ValueError:x",)),
        _candidate("B", reasons=("required_steer_exceeds_limit:46.5",)),
    )
    assert selection.status == em.ENTRY_SELECTION_UNKNOWN
    assert selection.candidate_evaluation_complete is False
    assert "entry_candidate_evaluation_incomplete" in selection.reasons
    assert [row["state"] for row in selection.candidate_states] == [
        "DEFERRED",
        "INFEASIBLE",
    ]
    assert (
        classify_post_restage_entry_feasibility(
            _feasibility(
                states=(
                    _row(
                        "A",
                        "INFEASIBLE",
                        reasons=("required_steer_exceeds_limit:46.5",),
                    ),
                ),
                complete=False,
                count=2,
            ),
            FRESH_META,
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


def test_b11_distinct_deterministic_reasons_all_infeasible(monkeypatch):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("obstacle_clearance:0.05<0.2",)),
        _candidate("C", reasons=("route_length_exceeds_budget:12>10",)),
    )
    assert selection.status == em.ENTRY_SELECTION_INFEASIBLE
    assert selection.candidate_evaluation_complete is True
    assert [row["state"] for row in selection.candidate_states] == [
        "INFEASIBLE",
        "INFEASIBLE",
        "INFEASIBLE",
    ]
    assert [row["reasons"] for row in selection.candidate_states] == [
        ["required_steer_exceeds_limit:46.5"],
        ["obstacle_clearance:0.05<0.2"],
        ["route_length_exceeds_budget:12>10"],
    ]
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )


def test_b12_reobservation_reevaluates_unknown_without_stale_evidence(
    monkeypatch,
):
    before_selection = _select(
        _candidate(
            "CAND",
            status="UNKNOWN",
            reasons=("sensor_frame_not_available",),
            route=_route_stub(),
        ),
    )
    assert before_selection.status == em.ENTRY_SELECTION_UNKNOWN
    before = _feasibility_from_selection(monkeypatch, before_selection)
    assert before.candidate_states[0]["state"] == "UNKNOWN"
    assert (
        classify_post_restage_entry_feasibility(before, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    after_infeasible_selection = _select(
        _candidate("CAND", reasons=("required_steer_exceeds_limit:46.5",)),
    )
    assert after_infeasible_selection.status == em.ENTRY_SELECTION_INFEASIBLE
    after_infeasible = _feasibility_from_selection(
        monkeypatch, after_infeasible_selection
    )
    assert after_infeasible.candidate_states[0]["state"] == "INFEASIBLE"
    assert (
        classify_post_restage_entry_feasibility(after_infeasible, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )
    after_feasible = _feasibility(
        ok=True,
        status="SELECTED",
        states=(_row("CAND", "FEASIBLE", status="VALIDATED"),),
    )
    assert (
        classify_post_restage_entry_feasibility(after_feasible, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_FEASIBLE
    )
    assert before.candidate_states[0]["state"] == "UNKNOWN"
    assert (
        classify_post_restage_entry_feasibility(before, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )


# --------------------------------------------------------------------------- #
# Group C: production-path integration
# --------------------------------------------------------------------------- #
def test_c2_production_aggregation_carries_candidate_states_to_classifier(
    monkeypatch,
):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("obstacle_clearance:0.05<0.2",)),
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    assert feasibility.ok is False
    assert feasibility.selection_status == "INFEASIBLE"
    assert feasibility.candidate_evaluation_complete is True
    assert len(feasibility.candidate_states) == feasibility.candidate_count == 2
    assert all(
        row["state"] == "INFEASIBLE" for row in feasibility.candidate_states
    )
    assert (
        classify_post_restage_entry_feasibility(feasibility, FRESH_META)
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )


def test_c3_recoverable_unknown_preserves_reobservation_route(monkeypatch):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate(
            "B",
            status="UNKNOWN",
            reasons=("sensor_frame_not_available",),
            route=_route_stub(),
        ),
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    decision = classify_post_restage_entry_feasibility(
        feasibility, FRESH_META
    )
    assert decision == POST_RESTAGE_FEASIBILITY_DEFERRED
    ok, reason = finalize_restage_recovery(
        loop_status="RESTAGE_COMPLETE",
        final_verification_completed=True,
        entry_feasibility_ok=None,
        entry_feasibility_status=decision,
        stopped=True,
        collision_count=0,
    )
    assert ok is True
    assert reason == "entry_feasibility_deferred_to_post_reobservation"


def test_c4_all_deterministic_infeasible_still_supports_early_stop(
    monkeypatch,
):
    selection = _select(
        _candidate("A", reasons=("required_steer_exceeds_limit:46.5",)),
        _candidate("B", reasons=("obstacle_clearance:0.05<0.2",)),
    )
    feasibility = _feasibility_from_selection(monkeypatch, selection)
    decision = classify_post_restage_entry_feasibility(
        feasibility, FRESH_META
    )
    assert decision == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    ok, reason = finalize_restage_recovery(
        loop_status="RESTAGE_COMPLETE",
        final_verification_completed=True,
        entry_feasibility_ok=None,
        entry_feasibility_status=decision,
        stopped=True,
        collision_count=0,
    )
    assert ok is False
    assert reason == "entry_not_feasible_after_restage"
    assert restaging_failure_class(reason) == "ENTRY_PLANNING"


def _run_recovery_with_feasibility(monkeypatch, tmp_path, feasibility):
    name = f"cap40d_recovery_{id(tmp_path)}"
    with CAP08._load_align(name) as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        evidence = SimpleNamespace(
            support_envelope_deg=32.0,
            source_id="fixture",
            captured_at="2026-12-16T09:44:54+00:00",
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (
                evidence,
                {"source": "fresh_live_transactions"},
            ),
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
                CAP08._fake_entry_route(kwargs["actual_pose"]),
                CAP08._fake_entry_audit(),
            ),
        )
        monkeypatch.setattr(
            align03,
            "find_executable_entry_staging_pose",
            lambda **kwargs: {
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
            },
        )
        maneuver = CAP08._straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        shared_plan = CAP08._plan(maneuver)
        monkeypatch.setattr(
            align03, "plan_reposition", lambda **kwargs: shared_plan
        )
        authorization = CAP08._valid_authorization(target)
        measured_pose = (2.25, -0.15, -0.04)

        def spy_execute(**kwargs):
            return {
                "ok": True,
                "reason": None,
                "failure_class": None,
                "record": {},
                "attempts": [{"phase_index": 0}],
                "recoveries": [],
                "replan_count": 0,
                "total_moved_m": 1.0,
                "trace_poses": [[0.0, 0.0, 0.0]],
                "state": {
                    "x": measured_pose[0],
                    "y": measured_pose[1],
                    "yaw_rad": measured_pose[2],
                    "speed": 0.0,
                },
            }

        monkeypatch.setattr(align03, "execute_reposition_plan", spy_execute)
        measurement = SimpleNamespace(
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {
            "x": measured_pose[0],
            "y": measured_pose[1],
            "yaw_rad": measured_pose[2],
            "yaw_deg": math.degrees(measured_pose[2]),
            "speed": 0.0,
            "frame": 123,
        }
        monkeypatch.setattr(
            align03, "_measure", lambda *a, **k: (measurement, state, [])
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
                "loop_status": "RESTAGE_COMPLETE",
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
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: (
                feasibility,
                {
                    "source": "fresh_live_transactions",
                    "captured_at": "2026-12-16T10:12:37+00:00",
                },
            ),
        )
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=authorization,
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
        )
        return result


def test_c3_production_recovery_defers_when_candidate_is_unknown(
    monkeypatch, tmp_path
):
    feasibility = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row("B", "UNKNOWN", reasons=("sensor_frame_not_available",)),
        )
    )
    result = _run_recovery_with_feasibility(monkeypatch, tmp_path, feasibility)
    assert result["ok"] is True
    record = result["record"]
    assert (
        record["entry_feasibility_decision"]
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    assert (
        record["restage_finalize_reason"]
        == "entry_feasibility_deferred_to_post_reobservation"
    )
    assert record["post_execution_revalidation"]["gate_reason"] is None


def test_c4_production_recovery_early_stops_on_all_infeasible(
    monkeypatch, tmp_path
):
    feasibility = _feasibility(
        states=(
            _row("A", "INFEASIBLE", reasons=("required_steer_exceeds_limit:46.5",)),
            _row("B", "INFEASIBLE", reasons=("obstacle_clearance:0.05<0.2",)),
        )
    )
    result = _run_recovery_with_feasibility(monkeypatch, tmp_path, feasibility)
    assert result["ok"] is False
    assert result["reason"] == "entry_not_feasible_after_restage"
    record = result["record"]
    assert (
        record["entry_feasibility_decision"]
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )
    assert record["restage_finalize_reason"] == "entry_not_feasible_after_restage"
