"""CAP-SIM-LOOP-13-WP4-A3: evidence-aware Alignment terminal pose tests.

The geometry chain is replaced by deterministic in-memory candidates so the
test isolates the evidence/support gating added to the Alignment terminal-pose
Entry feasibility search. No CARLA, Kernel, session or motion is involved.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import (
    EntryCandidate,
    evaluate_alignment_terminal_entry_feasibility,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.parking.entry import EntryBudget, EntryTolerances

BASE_SUPPORT = 34.3035


def _install_pipeline(
    monkeypatch,
    *,
    support_deg,
    reference_xy=(0.0, 0.0),
    heading_rad=0.0,
    bay_id="bay03",
    slot_node_id="park_slot",
):
    generation_calls = []
    evaluate_calls = []

    def demand_for(pose):
        ref_x, ref_y = reference_xy
        forward = (math.cos(heading_rad), math.sin(heading_rad))
        longitudinal = -(
            (float(pose[0]) - ref_x) * forward[0]
            + (float(pose[1]) - ref_y) * forward[1]
        )
        # Reference pose demand 40.121 deg; 0.20 m up-route reduces it to
        # 33.29 deg (the real WP4-A demand relation used in the narrative).
        return max(0.0, 40.121 - 34.155 * max(0.0, longitudinal))

    def fake_build_route(**kwargs):
        return SimpleNamespace(
            points=tuple(kwargs["points"]),
            start_pose=tuple(kwargs["start_pose"]),
            bay_id=kwargs["bay_id"],
            slot_node_id=kwargs["slot_node_id"],
            approach_node_id=kwargs["approach_node_id"],
            length_m=8.0,
        )

    def fake_generate(**kwargs):
        generation_calls.append(tuple(kwargs["start_pose"]))
        pose = tuple(kwargs["start_pose"])
        demand = demand_for(pose)
        route = SimpleNamespace(
            start_pose=pose,
            points=((pose[0], pose[1]), (pose[0], pose[1] + 1.0)),
            length_m=8.0,
            segments=(),
        )
        return (
            EntryCandidate(
                candidate_id="FAKE_TERMINAL_CANDIDATE",
                family="FAKE",
                status=em.ENTRY_CANDIDATE_VALIDATED,
                reasons=(),
                execution_supported=True,
                route=route,
                audit={
                    "turn": {
                        "max_required_steer_deg": demand,
                        "min_radius_m": 6.0,
                        "max_steer_deg": 45.0,
                    },
                    "min_obstacle_clearance_m": 0.5,
                },
            ),
        )

    def fake_reachability(
        route, *, closed_loop_evidence=None, evidence_validity=None, **kwargs
    ):
        evaluate_calls.append(tuple(route.start_pose))
        pose = tuple(route.start_pose)
        demand = demand_for(pose)
        live_blocked = bool(
            evidence_validity is not None
            and getattr(evidence_validity, "mode", "live") == "live"
            and not getattr(evidence_validity, "live_eligible", False)
        )
        feasible = bool(
            not live_blocked
            and closed_loop_evidence is not None
            and demand <= float(closed_loop_evidence.support_envelope_deg) + 1e-9
        )
        meta = {
            "overall_reachability": (
                em.STATUS_FEASIBLE_CLOSED_LOOP
                if feasible
                else em.STATUS_FEASIBLE_ACTUATOR
            ),
            "execution_ready": feasible,
            "support_envelope_deg": getattr(
                closed_loop_evidence, "support_envelope_deg", None
            ),
            "required_steer_deg": demand,
            "required_command": 0.5,
            "reasons": () if feasible else ("required_steer_inside_evidence_gap",),
        }
        return SimpleNamespace(to_metadata=lambda: dict(meta))

    def fake_select(candidates, **kwargs):
        for candidate in candidates:
            reachability = (candidate.audit or {}).get("reachability") or {}
            if reachability.get("execution_ready") is True:
                return SimpleNamespace(
                    status=em.ENTRY_SELECTION_SELECTED,
                    selected=candidate,
                )
        return SimpleNamespace(
            status=em.ENTRY_SELECTION_INFEASIBLE, selected=None
        )

    monkeypatch.setattr(em, "build_entry_route_from_points", fake_build_route)
    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(em, "evaluate_entry_reachability", fake_reachability)
    monkeypatch.setattr(em, "_select", fake_select)

    production_route = SimpleNamespace(
        points=((0.0, 0.0), (0.0, 1.0), (0.0, 2.0), (0.0, 3.0), (0.0, 4.0)),
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id="entry",
    )
    target = SimpleNamespace(
        reference_xy=reference_xy,
        reference_heading_rad=heading_rad,
        tolerances=SimpleNamespace(lateral_m=0.15, heading_deg=2.0),
    )
    evidence = SimpleNamespace(
        support_envelope_deg=support_deg,
        captured_at="2026-12-20T07:02:17.916817+00:00",
    )

    def validity(*, live=True, reasons=()):
        return SimpleNamespace(
            mode="live",
            live_eligible=bool(live),
            reasons=tuple(reasons),
            to_metadata=lambda: {
                "mode": "live",
                "live_eligible": bool(live),
                "reasons": list(reasons),
            },
        )

    def run(
        *,
        current_pose=(0.0, 0.0, 0.0),
        max_poses=25,
        evidence_validity=None,
        entry_deadline=None,
        evidence_clock=None,
    ):
        return evaluate_alignment_terminal_entry_feasibility(
            task_id="wp4a3-alignment-test",
            current_pose=current_pose,
            alignment_target=target,
            production_route=production_route,
            entry_xy=(0.0, 2.0),
            target_pose=(0.0, 4.0),
            target_heading_rad=0.0,
            bay_polygon=tuple(BAY03_POLYGON),
            footprint=PARKING_FOOTPRINT,
            obstacle_points=((100.0, 100.0),),
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
            wheelbase_m=WHEELBASE,
            max_steer_rad=MAX_STEER_EFF,
            max_insertions=8,
            max_poses=max_poses,
            closed_loop_evidence=evidence,
            evidence_validity=(
                evidence_validity if evidence_validity is not None else validity()
            ),
            evidence_deadline=entry_deadline,
            evidence_clock=evidence_clock,
        )

    return run, generation_calls, evaluate_calls


def test_alignment_pose_outside_evidence_support_is_rejected(monkeypatch):
    run, _gen, _eval = _install_pipeline(
        monkeypatch, support_deg=BASE_SUPPORT
    )
    result = run(max_poses=1)
    assert result["required"] is True
    assert result["status"] == "NO_FEASIBLE_ALIGNMENT"
    assert result["fail_closed"] is True
    assert result["reason"] == "no_feasible_alignment_terminal_pose_found"
    assert result["checked_pose_count"] == 1
    assert result["feasible_pose_count"] == 0
    assert "suggested_pose" not in result
    assert result["evidence_status"] == "VALID"
    assert result["evidence_support_envelope_deg"] == pytest.approx(
        BASE_SUPPORT
    )


def test_alignment_pose_inside_evidence_support_is_selected(monkeypatch):
    run, _gen, _eval = _install_pipeline(monkeypatch, support_deg=41.0)
    result = run()
    assert result["status"] == "ALIGNMENT_TERMINAL_POSE_FEASIBLE"
    assert result["fail_closed"] is False
    assert result["suggested_pose"]["x"] == pytest.approx(0.0, abs=1e-4)
    assert result["suggested_pose"]["y"] == pytest.approx(0.0, abs=1e-4)
    assert result["suggested_required_steer_deg"] == pytest.approx(
        40.121, abs=1e-3
    )
    assert result["suggested_required_steer_deg"] <= 41.0 + 1e-9
    assert result["feasible_pose_count"] >= 1


def test_multiple_alignment_candidates_prefer_fully_entry_feasible(
    monkeypatch,
):
    run, _gen, _eval = _install_pipeline(
        monkeypatch, support_deg=BASE_SUPPORT
    )
    result = run(current_pose=(0.0, 0.0, 0.0))
    assert result["status"] == "ALIGNMENT_TERMINAL_POSE_FEASIBLE"
    # Only the 0.20 m up-route candidates stay inside the 34.3035 deg support.
    assert result["feasible_pose_count"] == 5
    assert result["suggested_pose"]["x"] == pytest.approx(-0.2, abs=1e-4)
    assert result["suggested_pose"]["y"] == pytest.approx(0.0, abs=1e-4)
    assert result["suggested_required_steer_deg"] == pytest.approx(
        33.29, abs=0.01
    )
    assert result["suggested_required_steer_deg"] <= BASE_SUPPORT + 1e-9
    assert result["delta_from_current_m"] == pytest.approx(0.2, abs=1e-3)


def test_all_alignment_candidates_outside_support_fail_closed(monkeypatch):
    run, _gen, _eval = _install_pipeline(monkeypatch, support_deg=20.0)
    result = run()
    assert result["status"] == "NO_FEASIBLE_ALIGNMENT"
    assert result["fail_closed"] is True
    assert result["feasible_pose_count"] == 0
    assert result["checked_pose_count"] == 25
    assert "suggested_pose" not in result


def test_expired_evidence_cannot_reuse_historical_qualification(monkeypatch):
    run, gen_calls, eval_calls = _install_pipeline(
        monkeypatch, support_deg=41.0
    )
    expired = SimpleNamespace(
        mode="live",
        live_eligible=False,
        reasons=("evidence_expired",),
        to_metadata=lambda: {
            "mode": "live",
            "live_eligible": False,
            "reasons": ["evidence_expired"],
        },
    )
    result = run(evidence_validity=expired)
    assert result["status"] == "SAFE_STOP"
    assert result["fail_closed"] is True
    assert result["reason"].startswith("evidence_expired")
    assert result["checked_pose_count"] == 0
    assert "suggested_pose" not in result
    assert gen_calls == []
    assert eval_calls == []


def test_alignment_terminal_search_inherits_parent_deadline(monkeypatch):
    from datetime import datetime, timedelta, timezone
    from vln.carla.evidence_deadline import (
        build_evidence_deadline,
        evidence_deadline_scope,
    )

    run, gen_calls, eval_calls = _install_pipeline(
        monkeypatch, support_deg=41.0
    )
    base = datetime(2026, 12, 16, 3, 0, 0, tzinfo=timezone.utc)
    deadline = build_evidence_deadline(
        extra_sources=[
            {
                "name": "steering",
                "captured_at": (base - timedelta(seconds=2000)).isoformat(),
                "max_age_s": 1800.0,
            }
        ]
    )
    with evidence_deadline_scope(deadline, lambda: base):
        result = run()
    assert result["status"] == "SAFE_STOP"
    assert result["fail_closed"] is True
    assert result["checked_pose_count"] == 0
    assert gen_calls == []
    assert eval_calls == []


def test_alignment_terminal_search_uses_new_scene_and_start_pose(monkeypatch):
    reference = (50.0, -30.0)
    heading = 1.1
    run, _gen, _eval = _install_pipeline(
        monkeypatch,
        support_deg=41.0,
        reference_xy=reference,
        heading_rad=heading,
        bay_id="bay11",
        slot_node_id="bay11_slot",
    )
    current_pose = (48.5, -28.0, 0.3)
    result = run(current_pose=current_pose)
    assert result["status"] == "ALIGNMENT_TERMINAL_POSE_FEASIBLE"
    assert result["fail_closed"] is False
    suggested = result["suggested_pose"]
    assert math.hypot(
        float(suggested["x"]) - reference[0],
        float(suggested["y"]) - reference[1],
    ) <= 0.25
    # bay03 coordinates are not hard-coded anywhere in the selected result.
    assert abs(float(suggested["x"]) - (-4.0)) > 1.0
    assert abs(float(suggested["y"]) - (-17.0)) > 1.0
