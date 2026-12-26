"""CAP-SIM-LOOP-13-WP4-A6-C0: production reposition readiness (offline).

Covers the P2-2 start-speed fail-closed fix, mandatory production dynamic
constraint, steering evidence/validity gates, artifact persistence and the
production call chain.  No CARLA motion, Kernel session or Taichu call is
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
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    EVIDENCE_MODE_LIVE,
    EVIDENCE_QUALITY_REAL,
    STEERING_EVIDENCE_VALIDITY_POLICY_ID,
    SteeringEvidenceExpectation,
    SteeringModel,
    evaluate_steering_evidence_validity,
)
from vln.carla.production_reposition import (
    START_SPEED_INVALID,
    START_SPEED_MISSING,
    START_VEHICLE_NOT_STOPPED,
    check_production_start_speed,
    plan_production_reposition,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
ALIGN_SCRIPT = REPO_ROOT / "scripts" / "carla_cap07b03_align.py"
TEST_RADIUS_FACTORS = (1.5,)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


WP4A6B = _load_module(
    "wp4a6c0_wp4a6b_fixtures",
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap_sim_loop_13_wp4a6b_production_reposition.py",
)

CAP08 = _load_module(
    "wp4a6c0_align_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


@pytest.fixture
def align03():
    with CAP08._load_align("wp4a6c0_align") as module:
        yield module


def _start_state(**overrides):
    state = {
        "x": 0.0,
        "y": 0.0,
        "yaw_rad": 0.0,
        "speed": 0.0,
        "frame": 10,
    }
    state.update(overrides)
    return state


def _plan(**overrides):
    kwargs = dict(
        start_state=_start_state(),
        start_source="fresh_carla_read_after_calibration",
        target=WP4A6B._simple_target(reference_xy=(2.0, 0.0)),
        steering_evidence=WP4A6B._evidence(),
        evidence_validity=WP4A6B._validity(),
        entry_route_length_m=5.0,
        dynamic_obstacle_constraint=WP4A6B._ClearDynamicConstraint(),
        radius_factors=TEST_RADIUS_FACTORS,
    )
    kwargs.update(overrides)
    return plan_production_reposition(**kwargs)


# ---------------------------------------------------------------------------
# A. Start Speed
# ---------------------------------------------------------------------------


def test_missing_speed_field_fails_closed_and_keeps_pose_evidence() -> None:
    state = {"x": 0.2, "y": -0.4, "yaw_rad": 0.1, "frame": 10}
    result = _plan(start_state=state)
    assert result.ok is False
    assert result.plan is None
    assert result.reasons[0].startswith(START_SPEED_MISSING)
    metadata = result.to_metadata()
    assert metadata["start"]["x"] == pytest.approx(0.2)
    assert metadata["start"]["y"] == pytest.approx(-0.4)
    assert metadata["start"]["speed_mps"] is None
    assert metadata["start"]["speed_evidence"]["reason_code"] == START_SPEED_MISSING


def test_none_speed_fails_closed() -> None:
    result = _plan(start_state=_start_state(speed=None))
    assert result.ok is False
    assert result.plan is None
    assert result.reasons[0].startswith(START_SPEED_MISSING)
    assert (
        result.to_metadata()["start"]["speed_evidence"]["detail"]
        == "value_none"
    )


@pytest.mark.parametrize(
    "invalid_speed",
    [math.nan, math.inf, -math.inf, "0.0", "missing", True, -0.1],
    ids=["nan", "inf", "neg_inf", "numeric_string", "string", "bool", "negative"],
)
def test_invalid_speed_values_fail_closed(invalid_speed) -> None:
    result = _plan(start_state=_start_state(speed=invalid_speed))
    assert result.ok is False
    assert result.plan is None
    assert result.reasons[0].startswith(START_SPEED_INVALID)
    check = check_production_start_speed(
        _start_state(speed=invalid_speed), stop_speed_mps=0.05
    )
    assert check.ok is False
    assert check.reason_code == START_SPEED_INVALID


@pytest.mark.parametrize("speed", [0.05, 0.5])
def test_moving_vehicle_fails_closed_at_existing_stop_threshold(speed) -> None:
    result = _plan(start_state=_start_state(speed=speed))
    assert result.ok is False
    assert result.plan is None
    assert result.reasons[0].startswith(START_VEHICLE_NOT_STOPPED)
    assert "start_not_stopped" in result.reasons[0]
    check = check_production_start_speed(
        _start_state(speed=speed), stop_speed_mps=0.05
    )
    assert check.ok is False
    assert check.reason_code == START_VEHICLE_NOT_STOPPED
    assert check.speed_mps == pytest.approx(speed)


@pytest.mark.parametrize("speed", [0.0, 0.049])
def test_valid_stopped_speed_proceeds_to_planning(speed) -> None:
    result = _plan(start_state=_start_state(speed=speed))
    assert result.ok is True, result.reasons
    metadata = result.to_metadata()
    assert metadata["start"]["speed_mps"] == pytest.approx(speed)
    assert metadata["start"]["speed_evidence"]["ok"] is True
    assert metadata["start"]["speed_evidence"]["reason_code"] is None


@pytest.mark.parametrize(
    "state, expected_code",
    [
        ({"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "frame": 10}, START_SPEED_MISSING),
        (
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": None,
                "frame": 10,
            },
            START_SPEED_MISSING,
        ),
        (
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": math.nan,
                "frame": 10,
            },
            START_SPEED_INVALID,
        ),
        (
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": math.inf,
                "frame": 10,
            },
            START_SPEED_INVALID,
        ),
        (
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": "fast",
                "frame": 10,
            },
            START_SPEED_INVALID,
        ),
        (
            {
                "x": 0.0,
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": 0.5,
                "frame": 10,
            },
            START_VEHICLE_NOT_STOPPED,
        ),
    ],
    ids=["absent", "none", "nan", "inf", "string", "moving"],
)
def test_stage_rejects_invalid_start_speed_before_plan_or_kernel_motion(
    align03, monkeypatch, tmp_path, state, expected_code
) -> None:
    execution = {
        "ok": True,
        "reason": None,
        "record": {"ok": True, "attempts": []},
        "attempts": [],
        "phases": [],
    }
    ctx = WP4A6B._patch_common(
        monkeypatch, align03, execution_result=execution
    )

    def fake_measure(session, ego, target_arg, ticks=5):
        return WP4A6B._measurement(), dict(state), []

    monkeypatch.setattr(align03, "_measure", fake_measure)
    result = align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=WP4A6B._evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )
    assert result["ok"] is False
    assert result["reason"].startswith(expected_code)
    record = result["record"]
    assert record["start_speed"]["reason_code"] == expected_code
    assert [item for item in ctx.calls if item[0] == "execute"] == []
    assert ctx.runtime == []
    assert ctx.verify_calls == []
    assert not (tmp_path / "production_reposition_execution.json").exists()
    record_path = tmp_path / "production_reposition.json"
    assert record_path.is_file()
    persisted = json.loads(record_path.read_text(encoding="utf-8"))
    assert persisted["ok"] is False
    assert persisted["reason"].startswith(expected_code)
    assert persisted["start_speed"]["reason_code"] == expected_code


# ---------------------------------------------------------------------------
# B. Dynamic Constraint
# ---------------------------------------------------------------------------


def test_dynamic_constraint_missing_or_disabled_fails_closed() -> None:
    missing = _plan(dynamic_obstacle_constraint=None)
    assert missing.ok is False
    assert "dynamic_constraint_missing" in missing.reasons[0]

    disabled = _plan(require_dynamic_constraint=False)
    assert disabled.ok is False
    assert "dynamic_constraint_mandatory" in disabled.reasons[0]

    disabled_without_constraint = _plan(
        dynamic_obstacle_constraint=None,
        require_dynamic_constraint=False,
    )
    assert disabled_without_constraint.ok is False
    assert (
        "dynamic_constraint_mandatory"
        in disabled_without_constraint.reasons[0]
    )


def test_unknown_dynamic_actor_geometry_fails_closed() -> None:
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
        dynamic_occupancy_captured_at_utc=datetime.now(
            timezone.utc
        ).isoformat(),
    )
    constraint = cal_start.build_calibration_dynamic_constraint(observation)
    assert "1026" in constraint.unresolved_actor_ids
    result = _plan(
        target=WP4A6B._simple_target(reference_xy=(2.0, 0.0)),
        dynamic_obstacle_constraint=constraint,
    )
    assert result.ok is False
    assert result.plan is None
    assert result.metadata["selected"] is None
    assert any(
        any(
            "dynamic_obstacle_geometry_incomplete" in reason
            for reason in item["reasons"]
        )
        for item in result.metadata["candidates"]
    )


def test_clear_dynamic_constraint_permits_candidate_evaluation() -> None:
    result = _plan(dynamic_obstacle_constraint=WP4A6B._ClearDynamicConstraint())
    assert result.ok is True
    assert result.metadata["dynamic_constraint_provided"] is True
    selected = result.metadata["selected"]
    assert selected["swept_hull"]["dynamic_obstacle_check"]["status"] == "CLEAR"


def test_production_call_chain_never_disables_dynamic_constraint() -> None:
    source = ALIGN_SCRIPT.read_text(encoding="utf-8")
    assert "require_dynamic_constraint=False" not in source
    tree = ast.parse(source)
    helper = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name == "_run_production_reposition_after_calibration"
    )
    plan_calls = [
        node
        for node in ast.walk(helper)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "plan_production_reposition"
    ]
    assert len(plan_calls) == 1
    keywords = {keyword.arg: keyword.value for keyword in plan_calls[0].keywords}
    assert isinstance(keywords["require_dynamic_constraint"], ast.Constant)
    assert keywords["require_dynamic_constraint"].value is True
    assert isinstance(keywords["dynamic_obstacle_constraint"], ast.Name)
    assert keywords["dynamic_obstacle_constraint"].id == "dynamic_constraint"
    helper_source = ast.get_source_segment(source, helper) or ""
    assert (
        "dynamic_constraint = (\n            cal_start."
        "build_calibration_dynamic_constraint("
    ) in helper_source or "build_calibration_dynamic_constraint" in helper_source


# ---------------------------------------------------------------------------
# C. Steering Evidence
# ---------------------------------------------------------------------------


def test_expired_and_missing_steering_evidence_fails_closed() -> None:
    target = WP4A6B._simple_target(reference_xy=(2.0, 0.0))
    expired = _plan(
        target=target,
        evidence_validity=WP4A6B._validity(
            live_eligible=False, reasons=("evidence_expired",)
        ),
    )
    assert expired.ok is False
    assert "evidence_invalid" in expired.reasons[0]
    assert "evidence_expired" in expired.reasons[0]

    missing_validity = evaluate_steering_evidence_validity(
        None, mode=EVIDENCE_MODE_LIVE
    )
    assert missing_validity.live_eligible is False
    assert "evidence_missing" in missing_validity.reasons
    missing = _plan(
        target=target,
        steering_evidence=None,
        evidence_validity=missing_validity,
    )
    assert missing.ok is False
    assert "evidence_invalid" in missing.reasons[0]
    assert "evidence_missing" in missing.reasons[0]

    no_envelope = SimpleNamespace(
        source_id="paired_telemetry_analysis",
        captured_at="2026-12-20T12:15:12.246806+00:00",
    )
    unavailable = _plan(
        target=target,
        steering_evidence=no_envelope,
        evidence_validity=WP4A6B._validity(),
    )
    assert unavailable.ok is False
    assert "evidence_unavailable" in unavailable.reasons[0]
    assert "forward_support_envelope_missing" in unavailable.reasons[0]


def test_steering_demand_beyond_envelope_fails_closed() -> None:
    result = _plan(
        target=WP4A6B._simple_target(
            reference_xy=(2.0, 1.0), reference_heading_rad=0.0
        ),
        steering_evidence=WP4A6B._evidence(support_envelope_deg=2.0),
    )
    assert result.ok is False
    assert result.plan is None
    assert any(
        item["steering_support"]["support_ok"] is False
        or item["reason_code"] == "EVIDENCE_STALE"
        for item in result.metadata["candidates"]
    )


def test_evidence_policy_insufficient_envelope_fails_closed() -> None:
    model = SteeringModel.from_production()
    support_deg = 0.30 * model.max_commandable_steer_deg
    assert support_deg < 20.0
    captured_at = datetime.now(timezone.utc).isoformat()
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("docs/evidence/offline-fixture",),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.50),
        sample_count=300,
        high_command_sample_count=100,
        response_ratio_low=0.30,
        response_ratio_median=0.85,
        response_ratio_high=0.95,
        max_observed_command=0.8,
        notes="offline validity fixture",
        scope_notes="offline validity fixture",
        captured_at=captured_at,
        source_episode_id="cap-offline-episode",
        source_telemetry_ref="offline-fixture",
        measurement_method="offline-fixture",
        support_envelope_deg=support_deg,
        validity_policy=STEERING_EVIDENCE_VALIDITY_POLICY_ID,
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        expectation=SteeringEvidenceExpectation(
            vehicle_id="vehicle.dodge.charger",
            map_name="Carla/Maps/UndergroundCarPark",
            episode_id="cap-offline-episode",
        ),
    )
    assert validity.live_eligible is False
    assert "evidence_support_envelope_insufficient" in validity.reasons
    result = _plan(
        target=WP4A6B._simple_target(reference_xy=(2.0, 0.0)),
        steering_evidence=evidence,
        evidence_validity=validity,
    )
    assert result.ok is False
    assert result.plan is None
    assert "evidence_invalid" in result.reasons[0]
    assert "evidence_support_envelope_insufficient" in result.reasons[0]


# ---------------------------------------------------------------------------
# D. Persistence
# ---------------------------------------------------------------------------


def _successful_measurement_state(align03, monkeypatch):
    execution = {
        "ok": True,
        "reason": None,
        "record": {
            "ok": True,
            "attempts": [
                {
                    "phase_index": 0,
                    "direction": "FORWARD",
                    "request_id": (
                        "cap07b-03-postcal-reposition-p01-req-100"
                    ),
                    "intent_id": "cap07b-03-postcal-reposition-p01-100",
                    "kernel_error": None,
                    "execution_status": "completed",
                    "output": {
                        "request_id": (
                            "cap07b-03-postcal-reposition-p01-req-100"
                        ),
                        "intent_id": "cap07b-03-postcal-reposition-p01-100",
                        "status": "carla_completed",
                    },
                    "transaction": {
                        "index": 7,
                        "request_id": (
                            "cap07b-03-postcal-reposition-p01-req-100"
                        ),
                        "intent_id": "cap07b-03-postcal-reposition-p01-100",
                        "authorized": True,
                        "status": "completed",
                        "stop_verified": True,
                        "vehicle": {
                            "status": "completed",
                            "stopped": True,
                            "stop_reason": "phase_endpoint",
                            "moved_m": 1.25,
                            "collision_count": 0,
                            "records": [
                                {
                                    "step": 0,
                                    "command": {
                                        "throttle": 0.1,
                                        "steer": 0.0,
                                        "brake": 0.0,
                                        "reverse": False,
                                    },
                                    "speed": 0.0,
                                    "cross_track_m": 0.01,
                                }
                            ],
                        },
                    },
                    "phase_success": True,
                }
            ],
            "phases": [{"phase_index": 0, "direction": "FORWARD"}],
            "preflights": [{"ok": True, "reasons": []}],
            "total_moved_m": 1.25,
            "endpoint": {
                "position_error_m": 0.01,
                "heading_error_deg": 0.1,
            },
        },
        "attempts": [
            {
                "phase_index": 0,
                "direction": "FORWARD",
                "request_id": "cap07b-03-postcal-reposition-p01-req-100",
                "transaction": {
                    "index": 7,
                    "request_id": (
                        "cap07b-03-postcal-reposition-p01-req-100"
                    ),
                    "vehicle": {"stopped": True, "collision_count": 0},
                },
            }
        ],
        "phases": [{"phase_index": 0, "direction": "FORWARD"}],
    }
    ctx = WP4A6B._patch_common(
        monkeypatch, align03, execution_result=execution
    )
    # Real measured terminal state deliberately differs from the predicted
    # terminal pose so the handoff cannot pass off a prediction as real.
    ctx.final_state.update(
        {
            "x": -4.015,
            "y": -17.175,
            "yaw_rad": -math.pi / 2.0 + 0.01,
            "yaw_deg": -89.4,
            "speed": 0.0,
            "frame": 110,
        }
    )

    def fake_capture(**kwargs):
        return (
            WP4A6B._observation(dict(ctx.final_state), frame=110),
            {"points": list(WP4A6B.FAR_OBSTACLES)},
        )

    monkeypatch.setattr(
        align03, "_capture_calibration_scene_observation", fake_capture
    )
    return ctx, execution


def _invoke_stage(align03, ctx, tmp_path):
    return align03._run_production_reposition_after_calibration(
        session=ctx.session,
        ego=ctx.ego,
        target=ctx.target,
        binding=SimpleNamespace(bay_id="bay03", slot_node_id="park_slot"),
        out_dir=tmp_path,
        host_client=SimpleNamespace(name="host"),
        bridge=ctx.bridge,
        calibration_evidence=WP4A6B._evidence(),
        calibration_meta={"population_scope": "calibration_only"},
        post_calibration_observation=ctx.observation,
        calibration_start_request=ctx.request,
        collision_events=[],
        operator_abort=None,
        ensure_kernel_runtime=ctx.ensure,
        alignment_handler=ctx.alignment_handler,
    )


def test_stage_persists_plan_preflight_execution_occupancy_and_handoff(
    align03, monkeypatch, tmp_path
) -> None:
    ctx, execution = _successful_measurement_state(align03, monkeypatch)
    result = _invoke_stage(align03, ctx, tmp_path)
    assert result["ok"] is True, result.get("reason")
    record = result["record"]

    plan = json.loads(
        (tmp_path / "production_reposition_plan.json").read_text(
            encoding="utf-8"
        )
    )
    assert plan["ok"] is True
    assert plan["start"]["speed_mps"] == pytest.approx(0.0)
    assert plan["start"]["speed_evidence"]["ok"] is True
    assert plan["start"]["source"] == "fresh_carla_read_after_calibration"
    assert plan["goal"]["x"] == pytest.approx(ctx.target.reference_xy[0])
    assert plan["candidates"] and plan["selected"] is not None
    assert plan["evidence"]["support_envelope_deg"] is not None
    assert plan["evidence"]["validity"]["live_eligible"] is True
    assert plan["dynamic_constraint_provided"] is True
    assert plan["constraints"]["total_budget_m"] > 0.0
    assert plan["constraints"]["alignment_budget_m"] > 0.0

    preflight = json.loads(
        (tmp_path / "production_reposition_preflight.json").read_text(
            encoding="utf-8"
        )
    )
    assert preflight["schema"] == (
        "vln.carla.production_reposition_preflight.v1"
    )
    assert preflight["ok"] is True
    assert preflight["preflights"]

    execution_path = tmp_path / "production_reposition_execution.json"
    execution_payload = json.loads(execution_path.read_text(encoding="utf-8"))
    assert execution_payload["ok"] is True
    assert execution_payload["record"] == execution["record"]
    serialized = execution_path.read_text(encoding="utf-8")
    assert "cap07b-03-postcal-reposition-p01-req-100" in serialized
    assert "transaction" in serialized and "command" in serialized
    assert "hmac" not in serialized.lower()
    assert '"token"' not in serialized.lower()

    occupancy = json.loads(
        (tmp_path / "production_reposition_post_occupancy.json").read_text(
            encoding="utf-8"
        )
    )
    assert occupancy["schema"] == (
        "vln.carla.production_reposition_occupancy.v1"
    )
    assert occupancy["dynamic_actor_geometry"]
    assert occupancy["dynamic_actor_geometry"][0]["actor_id"] == "1026"
    assert occupancy["dynamic_change"]["changed"] is False

    handoff = json.loads(
        (tmp_path / "alignment_handoff.json").read_text(encoding="utf-8")
    )
    assert handoff["source"] == "fresh_carla_read_after_reposition"
    assert handoff["state"] == ctx.final_state
    assert record["alignment_handoff"] == handoff
    # The real measured terminal pose is preserved, not the plan prediction.
    assert record["post_state"] == ctx.final_state
    predicted = plan["selected"]["predicted_terminal_pose"]
    assert not (
        math.isclose(predicted["x"], ctx.final_state["x"], abs_tol=1e-6)
        and math.isclose(predicted["y"], ctx.final_state["y"], abs_tol=1e-6)
    )
    assert result["state"] == ctx.final_state
    assert (tmp_path / "production_reposition.json").is_file()


def test_stage_preserves_preflight_failure_evidence(
    align03, monkeypatch, tmp_path
) -> None:
    ctx, _execution = _successful_measurement_state(align03, monkeypatch)
    monkeypatch.setattr(
        align03,
        "_reposition_preflight",
        lambda **kwargs: {
            "ok": False,
            "reasons": ["synthetic_preflight_block"],
        },
    )
    result = _invoke_stage(align03, ctx, tmp_path)
    assert result["ok"] is False
    assert "production_reposition_preflight_failed" in result["reason"]
    assert "synthetic_preflight_block" in result["reason"]
    assert [item for item in ctx.calls if item[0] == "execute"] == []
    assert ctx.verify_calls == []
    assert (tmp_path / "production_reposition_plan.json").is_file()
    preflight = json.loads(
        (tmp_path / "production_reposition_preflight.json").read_text(
            encoding="utf-8"
        )
    )
    assert preflight["ok"] is False
    assert preflight["preflights"][0]["reasons"] == [
        "synthetic_preflight_block"
    ]
    record = json.loads(
        (tmp_path / "production_reposition.json").read_text(encoding="utf-8")
    )
    assert record["ok"] is False
    assert "production_reposition_preflight_failed" in record["reason"]
    assert record["plan"]["selected"] is not None
    assert record["preflight"][0]["ok"] is False
    assert not (tmp_path / "production_reposition_execution.json").exists()
    assert not (tmp_path / "alignment_handoff.json").exists()


def test_stage_preserves_execution_failure_record_and_real_state(
    align03, monkeypatch, tmp_path
) -> None:
    failing = {
        "ok": False,
        "reason": "path_acquisition_permit_refused:kernel_authorization_denied",
        "failure_class": "permit",
        "unresolved": False,
        "record": {
            "ok": False,
            "reason": (
                "path_acquisition_permit_refused:kernel_authorization_denied"
            ),
            "failure_class": "permit",
            "attempts": [
                {
                    "phase_index": 0,
                    "request_id": (
                        "cap07b-03-postcal-reposition-p01-req-100"
                    ),
                    "kernel_error": "permit_refused",
                    "transaction": {
                        "request_id": (
                            "cap07b-03-postcal-reposition-p01-req-100"
                        ),
                        "authorized": False,
                        "reason": "no_execution_permit",
                        "vehicle": None,
                    },
                }
            ],
            "collision_events": [],
        },
        "attempts": [
            {
                "phase_index": 0,
                "request_id": "cap07b-03-postcal-reposition-p01-req-100",
            }
        ],
        "phases": [],
    }
    ctx = WP4A6B._patch_common(
        monkeypatch, align03, execution_result=failing
    )
    ctx.final_state.update(
        {"x": -4.0, "y": -17.19, "yaw_rad": -math.pi / 2.0}
    )
    result = _invoke_stage(align03, ctx, tmp_path)
    assert result["ok"] is False
    assert "production_reposition_execution_failed" in result["reason"]
    assert "kernel_authorization_denied" in result["reason"]
    execution_payload = json.loads(
        (tmp_path / "production_reposition_execution.json").read_text(
            encoding="utf-8"
        )
    )
    assert execution_payload["ok"] is False
    assert execution_payload["reason"] == failing["reason"]
    assert execution_payload["failure_class"] == "permit"
    assert execution_payload["attempts"] == failing["attempts"]
    assert execution_payload["record"] == failing["record"]
    record = result["record"]
    # The real post-attempt state is still read and preserved on failure.
    assert record["post_state"] == ctx.final_state
    assert record["alignment_handoff"] is None
    assert not (tmp_path / "alignment_handoff.json").exists()
    assert ctx.verify_calls == []


def test_production_stage_source_wires_existing_safety_chain() -> None:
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
    calls = [
        node.func.id
        for node in ast.walk(helper)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
    ]
    for required in (
        "_measure",
        "check_production_start_speed",
        "plan_production_reposition",
        "_reposition_preflight",
        "execute_reposition_plan",
        "_capture_calibration_scene_observation",
        "_calibration_observation_valid",
        "verify_alignment",
        "_evaluate_entry_feasibility_live",
    ):
        assert required in calls, required
    assert helper_source.count("_reposition_preflight") >= 1
    assert "production_reposition_plan.json" in helper_source
    assert 'phase="post_reposition"' in helper_source
    assert "fresh_carla_read_after_reposition" in helper_source
