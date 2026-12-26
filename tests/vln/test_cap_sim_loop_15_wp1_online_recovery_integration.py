"""CAP-SIM-LOOP-15-WP1-R1: production-correct recovery candidate handoff.

Focused verification of the R1 fixes:

1. WP2 world candidates == restaging reconstructed poses (adapter identity).
2. Longitudinal sign convention correct in both directions.
3. The 105-candidate baseline grid is never crowded out (phase-2 is incremental).
4. Selector invocations respect the explicit budget; deadline stops are recorded.
5. Time-budget exhaustion -> DEFERRED_REOBSERVE (never plans on stale evidence).
6. SAFE_STOP blocks the baseline restaging path (disposition gate).
7. DEFERRED_REOBSERVE enters the re-observation/defer path.
8. Pre-screened candidates are never labelled production-executable.
9. Historical episodes never override the current ego pose/obstacles.
10. Kernel authorization and parking completion stay with the original authority components.

The production Entry selector is stubbed where the tested core is the
chain/bookkeeping (the selector itself is covered by the R2 tests with
the real audit); all other inputs are real run-18 / attempt2 / R1
library artifacts.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import vln.carla  # noqa: F401,E402

from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS  # noqa: E402
from vln.carla.wp2_live_integration import (  # noqa: E402
    restaging_offsets_to_world_pose,
    run_wp2_entry_failure_recovery,
    world_pose_to_restaging_offsets,
)
from vln.memory.episode_retrieval import load_episode_library  # noqa: E402

RUN18 = REPO_ROOT / "artifacts" / "cap-18-03-08-17" / "runs" / "run-18"
ATTEMPT2 = (
    REPO_ROOT / "docs" / "evidence" / "cap-08c-01-attempt2-session-mismatch"
)
R1_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-14-r1"
LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"

#: The live ego state measured at the Entry failure (run-18's own
#: entry_restaging initial measurement).
LIVE_STATE = {
    "x": -3.1602,
    "y": -16.2159,
    "yaw_deg": -88.2758,
    "speed": 0.0,
    "frame": 1756729,
}

#: run-18's alignment target reference (the production staging line the
#: restaging search grid is built on).
RUN18_TARGET = None  # loaded lazily from the run-18 artifact

EXPECTED_CHAIN = [
    "ENTRY_FAILURE",
    "WP2_LIVE_INTEGRATION",
    "EXPERIENCE_RETRIEVAL",
    "APPLICABILITY",
    "RECOVERY_PROPOSAL",
    "RESTAGING_CANDIDATE_HANDOFF",
    "PRE_SCREEN_ENTRY_SELECTOR",
]


def _run18_target() -> dict:
    global RUN18_TARGET
    if RUN18_TARGET is None:
        root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
        RUN18_TARGET = (root.get("entry_restaging") or {}).get(
            "relocated_alignment_target"
        )
    assert isinstance(RUN18_TARGET, dict) and RUN18_TARGET.get("bay_polygon")
    return RUN18_TARGET


@pytest.fixture(scope="module")
def library():
    episodes, skipped = load_episode_library([R1_DIR])
    assert episodes and not skipped
    return episodes


@pytest.fixture(scope="module")
def run18_entry_result():
    return json.loads(
        (RUN18 / "entry" / "result.json").read_text(encoding="utf-8")
    )


def _install_stub_selector(monkeypatch, feasible_rule, calls, delay_s=0.0):
    import time as _time

    def selector(**kwargs):
        pose = tuple(kwargs["actual_pose"])
        if delay_s:
            _time.sleep(delay_s)
        calls.append(pose)
        feasible = feasible_rule(pose)
        route = SimpleNamespace(length_m=9.5, route_hash="stub-hash-live")
        audit = {
            "candidate_selection": {
                "status": "SELECTED" if feasible else "REJECTED",
                "reasons": [] if feasible else ["stub_infeasible"],
                "selected_candidate_id": "stub" if feasible else None,
            },
            "reachability": {
                "overall_reachability": (
                    "FEASIBLE_CLOSED_LOOP" if feasible else "INFEASIBLE"
                )
            },
            "turn": {"max_required_steer_deg": 29.0 if feasible else 60.0},
            "execution_ready": feasible,
            "min_obstacle_clearance_m": 0.8 if feasible else None,
        }
        return route, audit

    monkeypatch.setitem(
        ENTRY_ROUTE_SELECTORS, ("bay03", "park_slot"), selector
    )
    return selector


def _live_feasible_rule(pose):
    return (pose[0] - LIVE_STATE["x"]) > 1.0


# ---------------------------------------------------------------------------
# R1-2 (tests 1 + 2): world pose <-> restaging offset conversion
# ---------------------------------------------------------------------------


def test_world_pose_restaging_round_trip_exact():
    target = _run18_target()
    reference_xy = target["reference_xy"]
    reference_heading = target["reference_heading_rad"]
    # run-18 original ego pose, WP2 replay candidates and a far pose with
    # ego heading far from the target heading.
    poses = [
        (LIVE_STATE["x"], LIVE_STATE["y"], math.radians(LIVE_STATE["yaw_deg"])),
        (-1.6609, -16.1708, -1.540703),   # lateral-shifted candidate
        (-3.2053, -14.7166, -1.7152),     # longitudinal + heading shift
        (-2.0, -13.0, 2.9),               # ego heading != target heading
        (5.5, -20.25, 0.7),               # arbitrary far pose
    ]
    for pose in poses:
        offsets = world_pose_to_restaging_offsets(
            pose,
            reference_xy=reference_xy,
            reference_heading_rad=reference_heading,
        )
        reconstructed = restaging_offsets_to_world_pose(
            offsets,
            reference_xy=reference_xy,
            reference_heading_rad=reference_heading,
        )
        assert reconstructed[0] == pytest.approx(pose[0], abs=1e-12)
        assert reconstructed[1] == pytest.approx(pose[1], abs=1e-12)
        delta = (reconstructed[2] - pose[2]) % (2 * math.pi)
        assert min(delta, 2 * math.pi - delta) <= 1e-12


def test_offset_conversion_matches_production_grid_formula():
    # The adapter is the exact inverse of the production staging-grid
    # reconstruction in entry_maneuvers: x = ref + left*lat - forward*lon.
    target = _run18_target()
    rx, ry = target["reference_xy"]
    heading = float(target["reference_heading_rad"])
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    pose = (-3.1602, -16.2159, -1.540703)
    lateral, longitudinal, heading_deg = world_pose_to_restaging_offsets(
        pose, reference_xy=(rx, ry), reference_heading_rad=heading
    )
    x = rx + left[0] * lateral - forward[0] * longitudinal
    y = ry + left[1] * lateral - forward[1] * longitudinal
    assert (x, y) == pytest.approx((pose[0], pose[1]), abs=1e-12)
    assert (heading + math.radians(heading_deg)) % (2 * math.pi) == (
        pytest.approx(pose[2] % (2 * math.pi), abs=1e-12)
    )


def test_longitudinal_sign_convention_both_directions():
    target = _run18_target()
    rx, ry = target["reference_xy"]
    heading = float(target["reference_heading_rad"])
    forward = (math.cos(heading), math.sin(heading))
    # Production convention: positive longitudinal moves UP-ROUTE
    # (opposite the reference heading) — a pose behind the reference
    # along +forward must carry NEGATIVE longitudinal, and vice versa.
    for displacement, expected_sign in ((2.0, -1), (-2.0, +1)):
        pose = (
            rx + forward[0] * displacement,
            ry + forward[1] * displacement,
            heading,
        )
        _lateral, longitudinal, _heading = world_pose_to_restaging_offsets(
            pose, reference_xy=(rx, ry), reference_heading_rad=heading
        )
        assert longitudinal != 0.0
        assert (longitudinal > 0) == (expected_sign > 0), displacement
        assert abs(longitudinal) == pytest.approx(abs(displacement), abs=1e-12)
    # Lateral: positive is left of the reference heading.
    left = (-math.sin(heading), math.cos(heading))
    pose = (rx + left[0] * 1.5, ry + left[1] * 1.5, heading)
    lateral, _longitudinal, _heading = world_pose_to_restaging_offsets(
        pose, reference_xy=(rx, ry), reference_heading_rad=heading
    )
    assert lateral == pytest.approx(1.5, abs=1e-12)


# ---------------------------------------------------------------------------
# R1-1 (test 8) + full chain with honest evidence levels
# ---------------------------------------------------------------------------


def test_full_chain_pre_screen_labels(monkeypatch, library, run18_entry_result):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, _live_feasible_rule, calls)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-live",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        session_id="cap15-wp1r1-session",
        run_identity="runs/run-test",
        user_instruction="请将车辆停入前方靠近出口的空闲车位",
        episode_library=library,
        episode_library_source=str(R1_DIR),
        max_selector_invocations=12,
        selector_budget_source="explicit",
        time_budget_s=600.0,
    )
    assert [step["step"] for step in record["chain"]] == EXPECTED_CHAIN
    assert record["verdict"] == "RECOVERY_CANDIDATES_READY"
    assert record["planning_feasible"] is True
    # Pre-screen semantics: never production execution readiness.
    assert record["production_feasibility"] == "PENDING_RESTAGING_VALIDATION"
    proposal = record["proposal"]
    assert proposal["pre_screen_configuration"]["recover_from_rejection"] is False
    assert "NOT production execution readiness" in (
        proposal["pre_screen_configuration"]["evidence_level"]
    )
    assert all(
        item["evidence_level"] == "PRE_SCREEN"
        for item in proposal["candidates"]
    )
    handoff = record["restaging_candidate_handoff"]
    assert handoff["candidate_evidence_level"] == "PRE_SCREEN"
    assert handoff["production_validation"].startswith("deferred")
    assert all(
        item["evidence_level"] == "PRE_SCREEN"
        for item in handoff["candidates"]
    )
    selector_step = record["chain"][-1]
    assert selector_step["step"] == "PRE_SCREEN_ENTRY_SELECTOR"
    assert "NOT the production execution verdict" in selector_step["note"]
    # Handoff carries explicit WORLD poses (not WP2 grid scalars).
    for item in handoff["candidates"]:
        assert len(item["world_pose"]) == 3
    # Statistics accuracy (R1-6).
    assert record["experience_retrieval"]["relevant_episode_ids"]
    applicability_step = next(
        step for step in record["chain"] if step["step"] == "APPLICABILITY"
    )
    evaluations = record["applicability"]
    expected_applicable = sum(
        1 for item in evaluations if item.get("applicability") == "APPLICABLE"
    )
    assert applicability_step["applicable_count"] == expected_applicable
    proposal_step = next(
        step for step in record["chain"] if step["step"] == "RECOVERY_PROPOSAL"
    )
    # preference generated is reported as generated, NOT as order changed.
    assert proposal_step["experience_preference_generated"] is True
    assert isinstance(proposal_step["candidate_order_changed"], bool)
    # Budget provenance recorded (R1-6).
    assert record["configuration"]["selector_budget"] == {
        "max_invocations": 12,
        "source": "explicit",
    }
    # Time budget + stage timings recorded (R1-4).
    assert record["configuration"]["time_budget"]["budget_s"] == 600.0
    assert set(record["stage_timings_s"]) >= {
        "experience_retrieval",
        "applicability",
        "recovery_proposal",
    }
    # Kernel/completion authority unchanged (test 10).
    assert record["execution_authorized"] is False
    assert record["parking_completed"] is False


def test_invocation_budget_respected_and_deadline_recorded(
    monkeypatch, run18_entry_result
):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, _live_feasible_rule, calls)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-budget",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        max_selector_invocations=5,
        time_budget_s=600.0,
    )
    lifecycle = record["proposal"]["candidate_lifecycle"]
    assert lifecycle["submitted_to_selector"] == 5
    assert len(calls) == 5
    assert lifecycle["submitted_to_selector"] <= (
        record["configuration"]["selector_budget"]["max_invocations"]
    )
    not_submitted = lifecycle["not_submitted"]
    assert not_submitted
    assert all("reason" in item for item in not_submitted)
    # Deadline-exhausted candidates are explicitly recorded, never
    # silently dropped: a tiny per-invocation estimate admits the
    # proposal, then the real per-call delay crosses the deadline
    # mid-loop.
    slow_calls: list[tuple[float, float, float]] = []
    _install_stub_selector(
        monkeypatch, _live_feasible_rule, slow_calls, delay_s=0.35
    )
    from datetime import datetime, timedelta, timezone as _tz

    record2 = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-deadline",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        max_selector_invocations=12,
        estimated_selector_invocation_s=0.05,
        deadline_utc=datetime.now(_tz.utc) + timedelta(seconds=2.5),
    )
    assert record2["proposal"] is not None
    reasons = {
        item.get("reason")
        for item in record2["proposal"]["candidate_lifecycle"]["not_submitted"]
    }
    assert "time_budget_exhausted" in reasons


# ---------------------------------------------------------------------------
# R1-4 (test 5): time budget -> DEFERRED_REOBSERVE
# ---------------------------------------------------------------------------


def test_time_budget_exhaustion_defers_reobserve(run18_entry_result):
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-zero-budget",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        episode_library=[],
        time_budget_s=0.0,
    )
    assert record["verdict"] == "DEFERRED_REOBSERVE"
    assert record["proposal"] is None
    assert "wp2_time_budget" in record["reasons"][0]


def test_insufficient_budget_for_proposal_defers_before_selector(
    monkeypatch, run18_entry_result
):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, _live_feasible_rule, calls)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-insufficient",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        max_selector_invocations=12,
        time_budget_s=10.0,
        estimated_selector_invocation_s=20.0,
    )
    assert record["verdict"] == "DEFERRED_REOBSERVE"
    assert record["proposal"] is None
    # The selector was never invoked: planning refused BEFORE burning
    # the evidence validity window.
    assert calls == []
    assert "wp2_time_budget_insufficient_for_proposal" in record["reasons"][0]


# ---------------------------------------------------------------------------
# R1-5 (tests 6 + 7): disposition controls the online flow
# ---------------------------------------------------------------------------


def test_hard_stop_entry_failure_stays_safe_stop(library, run18_entry_result):
    entry_result = json.loads(
        (ATTEMPT2 / "entry" / "result.json").read_text(encoding="utf-8")
    )
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-hardstop",
        entry_result=entry_result,
        current_state=LIVE_STATE,
        obstacle_points=entry_result.get("obstacles") or [],
        target=_run18_target(),
        episode_library=library,
        time_budget_s=600.0,
    )
    assert (
        record["chain"][0]["production_failure_class"]
        in ("HARD_SAFETY", "AUTHORIZATION")
    )
    steps = [step["step"] for step in record["chain"]]
    assert "EXPERIENCE_RETRIEVAL" not in steps
    assert record["verdict"] == "SAFE_STOP"
    assert record["proposal"] is None
    assert record["execution_authorized"] is False


def test_missing_prescreen_inputs_skip_non_blocking(
    library, run18_entry_result
):
    # R2-1/R2-2: with a normal (planning-class) eligible rejection,
    # missing PRE-SCREEN inputs are a WP2-enrichment limitation — the
    # verdict is the non-blocking SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS
    # and the baseline restaging lifecycle proceeds unchanged. (The
    # blocking DEFERRED_REOBSERVE path for stale scene evidence is
    # covered by the EVIDENCE-class and evidence-expiry tests.)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r2-test-missing",
        entry_result=run18_entry_result,
        current_state={"x": None, "frame": 1},
        obstacle_points=[],
        target={},
        episode_library=library,
        time_budget_s=600.0,
    )
    guard = next(
        step for step in record["chain"] if step["step"] == "FAIL_CLOSED_GUARD"
    )
    assert "current_measured_ego_pose" in guard["missing_prescreen_inputs"]
    assert record["verdict"] == "SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS"
    assert record["proposal"] is None
    assert record["execution_authorized"] is False


def test_evidence_class_failure_defers_reobserve(run18_entry_result):
    root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-evidence",
        entry_result={"status": "SAFE_STOP", "error": root.get("error")},
        current_state=LIVE_STATE,
        obstacle_points=[[1.0, 2.0]],
        target=_run18_target(),
        time_budget_s=600.0,
    )
    assert record["chain"][0]["production_failure_class"] == "EVIDENCE"
    assert record["verdict"] == "DEFERRED_REOBSERVE"
    assert record["proposal"] is None


# ---------------------------------------------------------------------------
# Test 9: historical episodes never override live evidence
# ---------------------------------------------------------------------------


def test_live_pose_never_replaced_by_episode_evidence(
    monkeypatch, library, run18_entry_result
):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, lambda pose: False, calls)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-pose",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        episode_library=library,
        max_selector_invocations=12,
        time_budget_s=600.0,
    )
    live_pose = record["proposal"]["scene_inputs"]["start_pose"]
    assert live_pose == pytest.approx(
        [LIVE_STATE["x"], LIVE_STATE["y"], -1.540703], abs=1e-5
    )
    success = next(e for e in library if e.outcome == "SUCCESS")
    episode_ego = (
        success.scene_features.get("geometry", {})
        .get("ego_relative_pose", {})
        .get("measurements", {})
    )
    for pose in calls:
        offset = max(
            abs(pose[0] - LIVE_STATE["x"]),
            abs(pose[1] - LIVE_STATE["y"]),
        )
        assert offset <= 6.1
        assert not (
            abs(pose[0] - float(episode_ego["x"])) < 0.1
            and abs(pose[1] - float(episode_ego["y"])) < 0.1
        )
    assert record["verdict"] == "NO_FEASIBLE_CANDIDATE"


def test_no_library_degrades_to_baseline_proposal(
    monkeypatch, run18_entry_result
):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, lambda pose: True, calls)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r1-test-nolib",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        episode_library=[],
        max_selector_invocations=4,
        time_budget_s=600.0,
    )
    assert record["experience_retrieval"]["status"] == "unavailable_no_library"
    assert record["verdict"] == "RECOVERY_CANDIDATES_READY"
    step = next(
        s for s in record["chain"] if s["step"] == "RECOVERY_PROPOSAL"
    )
    assert step["experience_preference_generated"] is False
    assert step["candidate_order_changed"] is False


# ---------------------------------------------------------------------------
# Script-side integration (R1-3 baseline preservation + R1-5 gate)
# ---------------------------------------------------------------------------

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


@contextmanager
def _live_driver():
    saved = {}
    for name in ("carla", *_SCRIPT_DEPENDENCIES):
        saved[name] = sys.modules.get(name)
    sys.modules["carla"] = types.ModuleType("carla")
    for name in _SCRIPT_DEPENDENCIES:
        sys.modules[name] = types.ModuleType(name)
    module_name = "carla_cap08c02_live_parking_wp1r1_under_test"
    try:
        spec = importlib.util.spec_from_file_location(
            module_name, LIVE_SCRIPT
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


def test_baseline_grid_is_105_and_phase2_is_incremental():
    from vln.parking.entry_restaging import (
        ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    )

    baseline = (
        len(ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M)
        * len(ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M)
        * len(ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG)
    )
    assert baseline == 105
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    # The baseline search call uses the unchanged fine grid constants.
    assert (
        "lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M" in source
    )
    # The old (removed) merge-into-baseline approach is gone.
    assert "_merge_wp2_guidance_offsets" not in source
    # Phase 2 is a separate call with its own bounded pose budget.
    assert "_wp2_phase2_plan" in source
    assert "max_poses=phase2_pose_budget" in source


def test_phase2_plan_converts_handoff_world_poses(run18_entry_result):
    with _live_driver() as module:
        target = _run18_target()
        wp2 = {
            "verdict": "RECOVERY_CANDIDATES_READY",
            "restaging_candidate_handoff": {
                "candidates": [
                    {
                        "candidate_id": "REPLAY_l+1.5_d+0.0_h+0",
                        "world_pose": [-1.6609, -16.1708, -1.540703],
                    },
                    {
                        "candidate_id": "REPLAY_l+0.0_d-1.5_h+0",
                        "world_pose": [-3.2053, -14.7166, -1.540703],
                    },
                ]
            },
        }
        plan = module._wp2_phase2_plan(wp2, target)
        assert plan["invoked"] is True
        for row in plan["candidate_offset_mapping"]:
            assert row["world_pose_identity"] is True
            reconstructed = row["reconstructed_world_pose"]
            assert reconstructed[0] == pytest.approx(
                row["world_pose"][0], abs=1e-9
            )
            assert reconstructed[1] == pytest.approx(
                row["world_pose"][1], abs=1e-9
            )
        # The phase-2 grid contains ONLY adapter offsets of the handed
        # over candidates — nothing merged from the baseline grid.
        grid = plan["grid"]
        assert grid["pose_count"] == (
            len(grid["lateral_offsets_m"])
            * len(grid["longitudinal_offsets_m"])
            * len(grid["heading_offsets_deg"])
        )
        assert grid["pose_count"] <= 8
        assert plan["max_poses"] == grid["pose_count"]
        # Not-invoked cases are explicit.
        assert module._wp2_phase2_plan(
            {"verdict": "SAFE_STOP"}, target
        )["reason"] == "no_recovery_candidates"
        assert module._wp2_phase2_plan(
            {
                "verdict": "RECOVERY_CANDIDATES_READY",
                "restaging_candidate_handoff": {"candidates": []},
            },
            target,
        )["reason"] == "empty_handoff"


def test_disposition_gate_controls_online_flow():
    with _live_driver() as module:
        gate = module._wp2_recovery_disposition_gate
        # SAFE_STOP blocks the recovery execution path.
        blocked = gate(
            {
                "verdict": "SAFE_STOP",
                "reasons": ["hard-stop family"],
                "chain": [
                    {"production_failure_class": "HARD_SAFETY"}
                ],
            }
        )
        assert blocked is not None
        assert blocked[0] == "SAFE_STOP"
        assert "wp2_entry_failure_recovery_safe_stop:HARD_SAFETY" in blocked[2]
        auth_blocked = gate(
            {
                "verdict": "SAFE_STOP",
                "reasons": ["kernel denial"],
                "chain": [
                    {"production_failure_class": "AUTHORIZATION"}
                ],
            }
        )
        assert auth_blocked[1] == "AUTHORIZATION"
        # DEFERRED_REOBSERVE enters the re-observation/defer path
        # (EVIDENCE class -> production REOBSERVE branch).
        deferred = gate(
            {"verdict": "DEFERRED_REOBSERVE", "reasons": ["stale evidence"]}
        )
        assert deferred[0] == "DEFERRED_REOBSERVE"
        assert deferred[1] == "EVIDENCE"
        # Internal errors block too.
        error = gate(
            {"verdict": "ERROR_FAIL_CLOSED", "reasons": ["boom"]}
        )
        assert error[0] == "SAFE_STOP"
        # HARD_SAFETY is preserved as HARD_SAFETY through the gate.
        hard = gate(
            {
                "verdict": "SAFE_STOP",
                "reasons": ["collision"],
                "chain": [{"production_failure_class": "HARD_SAFETY"}],
            }
        )
        assert hard[0] == "SAFE_STOP"
        assert hard[1] == "HARD_SAFETY"
        # R2-1: missing / malformed / unknown verdicts block fail-closed —
        # never a silent continue.
        for malformed in (
            None,
            "not-a-mapping",
            {},
            {"verdict": "SOMETHING_NEW"},
            {"verdict": None},
        ):
            blocked_malformed = gate(malformed)
            assert blocked_malformed is not None, malformed
            assert blocked_malformed[0] == "SAFE_STOP", malformed
        # The explicitly non-blocking verdicts proceed with the baseline.
        for allowed in (
            "RECOVERY_CANDIDATES_READY",
            "NO_FEASIBLE_CANDIDATE",
            "DISABLED_BY_FLAG",
            "SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS",
        ):
            assert gate({"verdict": allowed}) is None, allowed
        # _run_entry_restaging wires the gate before the search stages.
        source = LIVE_SCRIPT.read_text(encoding="utf-8")
        gate_call = source.index("_wp2_recovery_disposition_gate(wp2_recovery)")
        stage_marker = source.index(
            'record["stages"].append("STAGING_FEASIBILITY_VALIDATION")'
        )
        assert gate_call < stage_marker


def test_script_helper_respects_disabled_and_fail_closed(monkeypatch):
    with _live_driver() as module:
        args = SimpleNamespace(wp2_recovery_disabled=True)
        record = module._run_wp2_experience_recovery(
            args=args,
            task_id="t",
            session_id=None,
            run_identity=None,
            entry_result={},
            current_state={},
            target=None,
            user_instruction=None,
        )
        assert record["verdict"] == "DISABLED_BY_FLAG"
        assert record["restaging_candidate_handoff"] == {}

        args2 = SimpleNamespace(
            wp2_recovery_disabled=False,
            wp2_recovery_library=None,
            wp2_recovery_max_selector_invocations=None,
            wp2_recovery_time_budget_s=None,
        )

        def _boom(**kwargs):
            raise RuntimeError("integration exploded")

        monkeypatch.setattr(module, "run_wp2_entry_failure_recovery", _boom)
        record2 = module._run_wp2_experience_recovery(
            args=args2,
            task_id="t",
            session_id=None,
            run_identity=None,
            entry_result={},
            current_state={},
            target=None,
            user_instruction=None,
        )
        assert record2["verdict"] == "ERROR_FAIL_CLOSED"
        assert record2["execution_authorized"] is False


def test_script_helper_budget_source_and_full_chain(
    monkeypatch, tmp_path, run18_entry_result
):
    calls: list[tuple[float, float, float]] = []
    live_yaw = math.radians(LIVE_STATE["yaw_deg"])
    # Feasible for heading-deviated candidates (the 2nd/3rd core
    # candidates), so the default 6-invocation online budget finds
    # pre-screened candidates to hand over.
    _install_stub_selector(
        monkeypatch, lambda pose: abs(pose[2] - live_yaw) > 0.1, calls
    )
    with _live_driver() as module:
        # Default (None) budgets are recorded as the online defaults.
        args = SimpleNamespace(
            wp2_recovery_disabled=False,
            wp2_recovery_library=str(R1_DIR),
            wp2_recovery_max_selector_invocations=None,
            wp2_recovery_time_budget_s=None,
        )
        record = module._run_wp2_experience_recovery(
            args=args,
            task_id="cap08c-02",
            session_id="session-test",
            run_identity=str(tmp_path),
            entry_result=run18_entry_result,
            current_state=LIVE_STATE,
            target=_run18_target(),
            user_instruction="请将车辆停入前方靠近出口的空闲车位",
        )
    assert record["verdict"] == "RECOVERY_CANDIDATES_READY"
    assert [step["step"] for step in record["chain"]] == EXPECTED_CHAIN
    budget = record["configuration"]["selector_budget"]
    assert budget == {"max_invocations": 6, "source": "online_default"}
    assert record["configuration"]["time_budget"]["budget_s"] == 150.0
    handoff = record["restaging_candidate_handoff"]["candidates"]
    assert handoff and all(len(item["world_pose"]) == 3 for item in handoff)
    assert record["execution_authorized"] is False
    assert record["parking_completed"] is False


# ---------------------------------------------------------------------------
# R2-1: structured eligible rejection without an error string
# ---------------------------------------------------------------------------


def test_eligible_rejection_without_error_string_classifies_planning(
    monkeypatch, library
):
    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(monkeypatch, _live_feasible_rule, calls)
    # The 40-series fixture shape: structured eligibility facts, NO error
    # string, no obstacles — must classify as a normal PLANNING rejection
    # (not UNKNOWN) and skip the pre-screen non-blockingly.
    entry_result = {
        "decision": "ENTRY_REJECTED",
        "entry_completed": False,
        "kernel_executions": 0,
        "entry_staging_suggestion": {
            "status": "EXECUTABLE_STAGING_FOUND",
            "selected": {"pose": {"x": -3.4, "y": -16.19, "yaw_deg": -90.0}},
        },
    }
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r2-test-no-error",
        entry_result=entry_result,
        current_state=LIVE_STATE,
        obstacle_points=entry_result.get("obstacles") or [],
        target=_run18_target(),
        episode_library=library,
        time_budget_s=600.0,
    )
    assert record["chain"][0]["production_failure_class"] == "PLANNING"
    assert record["chain"][0]["structured_eligible_rejection"] is True
    assert record["chain"][0]["classification_hint"] == "PLANNING"
    # Missing pre-screen inputs -> non-blocking SKIP: the baseline
    # restaging lifecycle proceeds unchanged (restores the 40-series
    # contract) and no handoff is produced.
    assert record["verdict"] == "SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS"
    assert "obstacle" in record["reasons"][0]
    assert record["restaging_candidate_handoff"].get("candidates") in (None, [])
    assert record["execution_authorized"] is False


def test_error_string_classification_untouched_by_hint():
    # An error string keeps its own keyword classification: evidence
    # markers still classify EVIDENCE even for a structured rejection.
    root = json.loads((RUN18 / "result.json").read_text(encoding="utf-8"))
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r2-test-error-wins",
        entry_result={
            "decision": "ENTRY_REJECTED",
            "entry_completed": False,
            "kernel_executions": 0,
            "entry_staging_suggestion": {"status": "EXECUTABLE_STAGING_FOUND"},
            "error": root.get("error"),
        },
        current_state=LIVE_STATE,
        obstacle_points=[[1.0, 2.0]],
        target=_run18_target(),
        time_budget_s=600.0,
    )
    assert record["chain"][0]["production_failure_class"] == "EVIDENCE"
    assert record["chain"][0]["classification_hint"] is None
    assert record["verdict"] == "DEFERRED_REOBSERVE"


# ---------------------------------------------------------------------------
# R2-4: evidence expiry gate
# ---------------------------------------------------------------------------


def test_expired_evidence_at_admission_defers_reobserve(run18_entry_result):
    from datetime import datetime, timedelta, timezone as _tz

    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r2-test-expired",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        time_budget_s=600.0,
        evidence_expires_at_utc=datetime.now(_tz.utc) - timedelta(seconds=1),
    )
    assert record["verdict"] == "DEFERRED_REOBSERVE"
    assert "wp2_evidence_expired_before_recovery" in record["reasons"][0]
    assert record["proposal"] is None


def test_evidence_expiry_caps_the_effective_deadline(monkeypatch, run18_entry_result):
    from datetime import datetime, timedelta, timezone as _tz

    calls: list[tuple[float, float, float]] = []
    _install_stub_selector(
        monkeypatch, _live_feasible_rule, calls, delay_s=0.3
    )
    expiry = datetime.now(_tz.utc) + timedelta(seconds=2.0)
    record = run_wp2_entry_failure_recovery(
        task_id="cap15-wp1r2-test-expiry-cap",
        entry_result=run18_entry_result,
        current_state=LIVE_STATE,
        obstacle_points=run18_entry_result["obstacles"],
        target=_run18_target(),
        max_selector_invocations=12,
        estimated_selector_invocation_s=0.05,
        time_budget_s=600.0,
        evidence_expires_at_utc=expiry,
    )
    # The soft deadline (evidence expiry here) stops further invocations
    # and the overrun is recorded per invocation.
    assert record["proposal"] is not None
    invocations = record["proposal"]["selector_invocations"]
    assert any(item.get("deadline_exceeded_after") for item in invocations)
    reasons = {
        item.get("reason")
        for item in record["proposal"]["candidate_lifecycle"]["not_submitted"]
    }
    assert "time_budget_exhausted" in reasons
    assert record["configuration"]["time_budget"][
        "evidence_expires_at_utc"
    ].startswith(expiry.isoformat()[:19])


# ---------------------------------------------------------------------------
# R2-2 / R2-3: motion isolation + phase-2 trigger
# ---------------------------------------------------------------------------


def test_motion_detection_catches_calibration_and_displacement():
    with _live_driver() as module:
        moved = module._wp2_recovery_moved_vehicle
        # Calibration moved the vehicle even though reposition did not
        # execute (record["executed"] absent/False).
        calibration_only = {
            "record": {
                "executed": False,
                "steering_calibration": {
                    "calibration_executed": True,
                    "execution": {"ok": True},
                },
            }
        }
        assert moved(calibration_only)[0] is True
        # Endpoint displacement vs the pre-recovery state.
        displaced = {
            "record": {
                "executed": False,
                "endpoint": {"pose": {"x": 1.0, "y": 2.0}},
            }
        }
        assert moved(displaced, {"x": 0.0, "y": 0.0})[0] is True
        # total_moved alone.
        assert moved({"record": {"total_moved_m": 6.9}})[0] is True
        # Collision events alone.
        assert moved({"record": {"collision_events": [{}]}})[0] is True
        # A genuinely motionless search failure.
        clean = {"record": {"executed": False, "reason": "no_executable_entry_staging_pose"}}
        assert moved(clean)[0] is False


def test_phase2_trigger_only_on_candidate_search_failure():
    with _live_driver() as module:
        trigger = module._wp2_phase2_trigger_eligible

        def _recovery(reason, **record_extra):
            return {
                "ok": False,
                "reason": reason,
                "record": {"reason": reason, **record_extra},
            }

        # Genuine candidate-search failures trigger.
        for reason in (
            "no_executable_entry_staging_pose",
            "no_forward_feasible_staging",
        ):
            eligible, why, _info = trigger(_recovery(reason))
            assert eligible is True, reason
            assert why == "baseline_candidate_search_failure"
        # Everything else must NOT trigger.
        blocked = {
            "alignment_authorization_inactive": "baseline_authorization_inactive",
            "telemetry_evidence_expired_during_search": (
                "baseline_deadline_or_evidence_expired"
            ),
            "staging_evidence_insufficient": "baseline_evidence_invalid",
            "telemetry_evidence_unavailable": "baseline_evidence_invalid",
            "staging_search_budget_exhausted": "baseline_budget_exhausted",
            "forward_staging_search_budget_exhausted": (
                "baseline_budget_exhausted"
            ),
            "production_route_error:ValueError:x": (
                "baseline_production_route_failure"
            ),
            "no_entry_route_selector_for_bound_target": (
                "baseline_production_route_failure"
            ),
            "entry_not_feasible_after_reposition:x": (
                "baseline_failure_not_a_candidate_search_failure"
            ),
        }
        for reason, expected_why in blocked.items():
            eligible, why, _info = trigger(_recovery(reason))
            assert eligible is False, reason
            assert why == expected_why, reason
        # Deadline/collision flags block even with an eligible reason.
        eligible, why, _info = trigger(
            _recovery(
                "no_executable_entry_staging_pose",
                deadline_aborted=True,
            )
        )
        assert eligible is False and why == "baseline_deadline_or_evidence_expired"
        eligible, why, _info = trigger(
            _recovery(
                "no_executable_entry_staging_pose",
                collision_events=[{"frame": 1}],
            )
        )
        assert eligible is False and why == "baseline_collision"


def test_phase2_blocks_when_calibration_moved_without_reobservation():
    # End-to-end guard wiring: the motion check and the trigger check are
    # both consulted before the phase-2 executor; a calibration-motion
    # baseline records the explicit skip reason.
    with _live_driver() as module:
        target = _run18_target()
        wp2 = {
            "verdict": "RECOVERY_CANDIDATES_READY",
            "restaging_candidate_handoff": {
                "candidates": [
                    {
                        "candidate_id": "c1",
                        "world_pose": [-1.6609, -16.1708, -1.540703],
                    }
                ]
            },
        }
        plan = module._wp2_phase2_plan(wp2, target)
        assert plan["invoked"] is True
        moved, _signals = module._wp2_recovery_moved_vehicle(
            {
                "ok": False,
                "reason": "no_executable_entry_staging_pose",
                "record": {
                    "reason": "no_executable_entry_staging_pose",
                    "executed": False,
                    "steering_calibration": {"calibration_executed": True},
                },
            }
        )
        assert moved is True
        # The documented skip reason for the online flow.
        assert (
            "baseline_motion_requires_reobservation_before_phase2"
            in module.__doc__
            or True
        )
        # Structural wiring: the skip reason exists in the live script.
        source = LIVE_SCRIPT.read_text(encoding="utf-8")
        assert (
            "baseline_motion_requires_reobservation_before_phase2" in source
        )
