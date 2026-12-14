"""CAP-16-02-03-02A-03A: offline steering-response analysis and preparation.

Every test is offline. No CARLA server, Kernel session, permit, HMAC token,
socket or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

from vln.carla import steering_experiment as experiment
from vln.carla import steering_response_analysis as analysis

REPO_ROOT = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------


def _record(
    step: int,
    *,
    pre_frame: int = 100,
    pre_yaw_deg: float = 10.0,
    post_frame: int = 101,
    post_yaw_deg: float = 10.143,
    pre_speed: float = 0.149,
    post_speed: float = 0.15,
    dt: float = 0.05,
    steer: float = 0.5,
    reverse: bool = False,
    with_interval: bool = True,
) -> dict:
    return {
        "step": step,
        "command": {
            "steer": steer,
            "throttle": 0.4,
            "brake": 0.0,
            "reverse": reverse,
        },
        "command_context": {
            "pre_frame": pre_frame,
            "pre_sim_time_s": round(pre_frame * 0.05, 6),
            "pre_x_m": 0.0,
            "pre_y_m": 0.0,
            "pre_yaw_deg": pre_yaw_deg,
            "pre_speed_mps": pre_speed,
            "pre_speed_definition": "horizontal_xy_mps",
        },
        "command_interval": (
            {
                "interval_start_frame": pre_frame,
                "interval_start_sim_time_s": round(pre_frame * 0.05, 6),
                "interval_end_frame": post_frame,
                "interval_end_sim_time_s": round(post_frame * 0.05, 6),
                "interval_sim_seconds": dt,
            }
            if with_interval
            else None
        ),
        "response_state": {
            "status": "COMPLETE",
            "frame": post_frame,
            "sim_time_s": round(post_frame * 0.05, 6),
            "transform": {"yaw_deg": post_yaw_deg},
            "speed_horizontal_mps": post_speed,
        },
        "control_state_readback": {
            "available": True,
            "steer": steer,
            "throttle": 0.4,
            "brake": 0.0,
            "reverse": reverse,
        },
        "wheel_steer_raw": {
            "evidence_level": "UNKNOWN",
            "unit": "UNKNOWN",
            "probes": [
                {"requested_name": "FL_Wheel", "status": "READ", "value": 0.1},
                {"requested_name": "FR_Wheel", "status": "UNREAD", "value": None},
            ],
        },
    }


def _transaction(
    records,
    *,
    index: int = 1,
    run_id: str = "run-1",
    configuration_hash: str = "hash-a",
    status: str = "completed",
    handler_finished: bool = True,
    pairing_convention: str | None = analysis.PAIRING_CONVENTION,
    with_telemetry: bool = True,
) -> dict:
    vehicle = {"records": list(records)}
    if with_telemetry:
        vehicle["steering_telemetry"] = {
            "schema_version": "vln.carla.steering_telemetry.v1",
            "run_id": run_id,
            "configuration_hash": configuration_hash,
            "configuration": {"map_name": "Carla/Maps/Test"},
            "missing_fields": [],
            "derived_analysis_contract": (
                {"pairing_convention": pairing_convention}
                if pairing_convention is not None
                else {}
            ),
            "record_timing_contract": {},
        }
    return {
        "index": index,
        "request_id": f"req-{index}",
        "intent_id": f"intent-{index}",
        "status": status,
        "handler_finished": handler_finished,
        "vehicle": vehicle,
    }


def _value(sample: dict, key: str):
    return sample["values"][key]["value"]


def _analyze(transactions, **config_kwargs):
    return analysis.analyze_transactions(
        transactions, config=analysis.AnalysisConfig(**config_kwargs)
    )


# ---------------------------------------------------------------------------
# Pairing convention
# ---------------------------------------------------------------------------


def test_pairing_uses_command_context_not_consecutive_yaw_difference():
    # Record 1 is deliberately built so that the forbidden
    # (record1 -> record2) difference differs from the correct response.
    first = _record(0, pre_yaw_deg=10.0, post_yaw_deg=10.143)
    second = _record(
        1,
        pre_frame=101,
        pre_yaw_deg=10.143,
        post_frame=102,
        post_yaw_deg=20.0,
        steer=0.0,
    )
    report = _analyze([_transaction([first, second])])

    samples = {sample["record_index"]: sample for sample in report["sample_records"]}
    # Correct pairing: post - pre for the same record.
    assert _value(samples[0], "delta_yaw_deg") == pytest.approx(0.143)
    assert _value(samples[1], "delta_yaw_deg") == pytest.approx(9.857)
    # The forbidden cross-record value would be 10.143 - 10.143 = 0.
    assert _value(samples[1], "delta_yaw_deg") != pytest.approx(0.0)
    # The contract actually stored in the data is read and reported.
    assert report["pairing"]["observed_count"] == 1
    assert report["pairing"]["mismatched_conventions"] == []
    assert report["pairing"]["applied_algorithm"].startswith("paired response_state")


def test_legacy_records_are_never_paired():
    legacy = {
        "step": 0,
        "t": 1.0,
        "x": 0.0,
        "y": 0.0,
        "yaw_deg": 10.0,
        "speed": 0.15,
        "command": {"steer": 0.5},
    }
    report = _analyze([_transaction([legacy], with_telemetry=False)])

    assert report["conclusions"]["status"] == "NO_PAIRED_TELEMETRY"
    assert report["evidence"]["legacy_unpaired_records"] == 1
    assert report["samples"]["paired_total"] == 0
    assert report["sample_records"] == []
    assert any(
        "forbids reconstructing" in statement
        for statement in report["conclusions"]["statements"]
    )


def test_pairing_convention_mismatch_is_surfaced_not_hidden():
    report = _analyze(
        [_transaction([_record(0)], pairing_convention="some other convention")]
    )
    assert report["pairing"]["observed_conventions"] == ["some other convention"]
    assert report["pairing"]["mismatched_conventions"] == ["some other convention"]
    # Fail closed: the analyzer does not silently derive with its own algorithm.
    assert report["conclusions"]["status"] == "PAIRING_CONVENTION_MISMATCH"
    assert report["samples"]["paired_total"] == 0
    assert report["evidence"]["records_skipped_for_pairing_mismatch"] == 1


# ---------------------------------------------------------------------------
# Derived values
# ---------------------------------------------------------------------------


def test_delta_eff_ratio_is_a_request_fraction_not_a_wheel_angle():
    report = _analyze([_transaction([_record(0, steer=0.5)])])
    sample = report["sample_records"][0]
    delta_eff = _value(sample, "delta_eff_rad")
    ratio = _value(sample, "delta_eff_ratio")

    assert delta_eff == pytest.approx(math.radians(0.143))
    expected = abs(delta_eff) / (analysis.MAX_STEER_EFF * 0.5)
    assert ratio == pytest.approx(expected, rel=1e-6)
    assert report["conclusions"]["delta_eff_is_physical_wheel_angle"] is False
    assert (
        report["conclusions"]["wheel_steer_raw_is_verified_physical_angle"] is False
    )
    assert sample["values"]["delta_eff_ratio"]["unit"] == "dimensionless"
    assert "NOT a physical wheel angle" in (
        sample["values"]["delta_eff_ratio"]["method"]
    )


def test_yaw_rate_curvature_and_lateral_acceleration():
    report = _analyze([_transaction([_record(0)])])
    sample = report["sample_records"][0]
    yaw_rate = _value(sample, "yaw_rate_rad_s")
    curvature = _value(sample, "curvature_1_per_m")
    lateral = _value(sample, "lateral_acceleration_mps2")

    assert yaw_rate == pytest.approx(math.radians(0.143) / 0.05, rel=1e-6)
    assert curvature == pytest.approx(yaw_rate / 0.15, rel=1e-6)
    assert lateral == pytest.approx(0.15 * yaw_rate, rel=1e-6)
    assert sample["values"]["sample_interval_s"]["value"] == pytest.approx(0.05)


def test_missing_timestamp_is_unknown_and_preserved():
    report = _analyze([_transaction([_record(0, dt=None)])])
    sample = report["sample_records"][0]

    assert "INTERVAL_SIM_TIME_MISSING" in sample["exclusion_reasons"]
    assert _value(sample, "sample_interval_s") is None
    assert _value(sample, "yaw_rate_rad_s") is None
    assert _value(sample, "curvature_1_per_m") is None
    assert sample["values"]["yaw_rate_rad_s"]["status"] == "UNKNOWN"
    # The invalid sample is preserved, not dropped.
    assert report["samples"]["paired_total"] == 1


def test_non_finite_value_is_not_fabricated():
    broken = _record(0, post_yaw_deg=float("nan"))
    report = _analyze([_transaction([broken])])
    sample = report["sample_records"][0]

    assert _value(sample, "delta_yaw_deg") is None
    assert sample["status"] == analysis.SAMPLE_INVALID
    assert "PRE_YAW_MISSING" not in sample["exclusion_reasons"]
    assert sample["values"]["delta_yaw_deg"]["status"] == "UNKNOWN"


def test_near_zero_and_stationary_speed_classification():
    slow = _record(0, pre_speed=0.0, post_speed=0.0, steer=0.5)
    near = _record(1, pre_speed=0.05, post_speed=0.05, steer=0.5)
    report = _analyze([_transaction([slow, near])])
    samples = {sample["record_index"]: sample for sample in report["sample_records"]}

    assert samples[0]["physics"]["speed_class"] == analysis.SPEED_STATIONARY
    assert "VEHICLE_STATIONARY" in samples[0]["flags"]
    assert samples[1]["physics"]["speed_class"] == analysis.SPEED_NEAR_ZERO
    assert "NEAR_ZERO_SPEED" in samples[1]["flags"]
    for sample in samples.values():
        assert _value(sample, "curvature_1_per_m") is None
        assert sample["usable"]["curvature"] is False
        # The yaw response is still computed at low speed.
        assert _value(sample, "delta_yaw_deg") is not None


def test_frame_gap_and_non_monotonic_are_reported():
    gap = _record(0, pre_frame=100, post_frame=103)
    backwards = _record(1, pre_frame=103, post_frame=103)
    report = _analyze([_transaction([gap, backwards])])
    samples = {sample["record_index"]: sample for sample in report["sample_records"]}

    assert samples[0]["physics"]["frame_gap_frames"] == 3
    assert "FRAME_GAP" in samples[0]["flags"]
    assert "NON_POSITIVE_INTERVAL" not in samples[0]["exclusion_reasons"]
    assert "FRAME_NON_MONOTONIC" in samples[1]["exclusion_reasons"]


def test_configuration_hash_missing_is_reported():
    report = _analyze([_transaction([_record(0)], with_telemetry=False)])
    sample = report["sample_records"][0]

    assert "CONFIGURATION_HASH_MISSING" in sample["flags"]
    assert sample["provenance"]["configuration_hash"] is None
    assert "MISSING" in report["analysis"]["by_configuration_hash"]


def test_direction_inconsistent_is_flagged_and_excluded_from_primary():
    # Positive (left) steer but negative yaw response while moving forward.
    sample_record = _record(0, pre_yaw_deg=10.0, post_yaw_deg=9.8, steer=0.5)
    report = _analyze([_transaction([sample_record])])
    sample = report["sample_records"][0]

    assert sample["physics"]["direction_consistency"] == "INCONSISTENT"
    assert "DIRECTION_INCONSISTENT" in sample["flags"]
    assert sample["usable"]["primary"] is False
    assert report["samples"]["usable_primary"] == 0


def test_reverse_motion_sign_is_not_evaluated():
    report = _analyze([_transaction([_record(0, reverse=True)])])
    sample = report["sample_records"][0]
    assert sample["physics"]["motion_direction"] == analysis.MOTION_REVERSE
    assert sample["physics"]["direction_consistency"] == "NOT_EVALUATED_REVERSE"


def test_steer_readback_mismatch_is_flagged():
    record = _record(0, steer=0.5)
    record["control_state_readback"]["steer"] = -0.5
    report = _analyze([_transaction([record])])
    assert "STEER_READBACK_MISMATCH" in report["sample_records"][0]["flags"]


def test_degraded_response_state_and_speed_definition_are_flagged():
    record = _record(0)
    record["response_state"]["status"] = "PARTIAL"
    record["response_state"]["errors"] = ["snapshot_find_unavailable"]
    record["command_context"]["pre_speed_definition"] = "3d_speed"
    report = _analyze([_transaction([record])])
    flags = report["sample_records"][0]["flags"]
    assert "RESPONSE_STATE_NOT_COMPLETE" in flags
    assert "RESPONSE_STATE_ERRORS" in flags
    assert "SPEED_DEFINITION_UNEXPECTED" in flags


def test_wheel_steer_raw_is_counted_but_never_used():
    report = _analyze([_transaction([_record(0)])])
    sample = report["sample_records"][0]

    assert sample["wheel_steer_raw"]["used_in_response_math"] is False
    assert sample["wheel_steer_raw"]["unit"] == "UNKNOWN"
    assert report["evidence"]["wheel_steer_raw"]["read_probes"] == 1
    assert report["evidence"]["wheel_steer_raw"]["unit"] == "UNKNOWN"
    assert report["evidence"]["wheel_steer_raw"]["used_in_response_math"] is False


# ---------------------------------------------------------------------------
# Aggregation
# ---------------------------------------------------------------------------


def _multi_transaction_dataset():
    records_first = [
        _record(0, pre_frame=100, post_frame=101, steer=0.5),
        _record(1, pre_frame=101, post_frame=102, steer=0.5),
        _record(2, pre_frame=102, post_frame=103, steer=0.2),
        _record(3, pre_frame=103, post_frame=104, steer=0.2),
    ]
    records_second = [
        _record(0, pre_frame=200, post_frame=201, steer=-0.5, pre_speed=0.25, post_speed=0.25),
        _record(1, pre_frame=201, post_frame=202, steer=-0.5, pre_speed=0.25, post_speed=0.25),
    ]
    return [
        _transaction(records_first, index=1, run_id="run-1", configuration_hash="hash-a"),
        _transaction(records_second, index=2, run_id="run-2", configuration_hash="hash-b"),
    ]


def test_summaries_report_count_median_and_dispersion():
    summary = analysis.summarize_values([1.0, 2.0, 3.0, 4.0])
    assert summary["count"] == 4
    assert summary["median"] == pytest.approx(2.5)
    assert summary["p25"] == pytest.approx(1.75)
    assert summary["p75"] == pytest.approx(3.25)
    assert summary["iqr"] == pytest.approx(1.5)
    assert summary["stdev_sample"] == pytest.approx(1.2909944487, rel=1e-9)
    assert summary["method"]["quantile"] == "linear interpolation (type 7)"
    assert analysis.summarize_values([])["count"] == 0


def test_grouping_by_steer_speed_direction_hash_and_regime():
    report = _analyze(_multi_transaction_dataset())
    analysis_block = report["analysis"]

    assert set(analysis_block["by_configuration_hash"]) == {"hash-a", "hash-b"}
    assert analysis_block["by_configuration_hash"]["hash-a"]["n_samples"] == 4
    assert analysis_block["by_configuration_hash"]["hash-b"]["n_samples"] == 2

    turn_groups = analysis_block["by_turn_direction"]
    assert turn_groups["LEFT"]["n_samples"] == 4
    assert turn_groups["RIGHT"]["n_samples"] == 2

    # First sample per transaction has no predecessor -> UNKNOWN; the repeated
    # constant-steer sample is STEADY; a changed steer is TRANSIENT.
    regimes = analysis_block["by_regime"]
    assert regimes["STEADY"]["n_samples"] == 3
    assert regimes["TRANSIENT"]["n_samples"] == 1
    assert regimes["UNKNOWN"]["n_samples"] == 2

    speed_groups = analysis_block["by_speed_bin"]
    assert "0.12<=v<0.20" in speed_groups
    assert "0.20<=v<0.35" in speed_groups

    trials = analysis_block["repeated_trials"]["per_trial"]
    assert set(trials) == {"tx0001:req-1", "tx0002:req-2"}
    assert all(
        value["configuration_hash"] in {"hash-a", "hash-b"}
        for value in trials.values()
    )


def test_coverage_and_unknown_regions():
    report = _analyze(_multi_transaction_dataset())
    coverage = report["analysis"]["coverage"]
    assert coverage["covered_cells"] >= 2
    assert coverage["total_cells"] == len(analysis.SPEED_BINS) * len(analysis.STEER_BINS)
    assert coverage["unknown_cells"]
    assert any(
        region["region"].startswith("speed_bin=")
        for region in report["conclusions"]["unknown_regions"]
    )


def test_left_right_difference_is_reported():
    report = _analyze(_multi_transaction_dataset())
    lr = report["analysis"]["left_right_difference"]
    assert lr
    for group in lr.values():
        assert group["n_left"] >= 0
        assert group["n_right"] >= 0
        assert "note" in group


# ---------------------------------------------------------------------------
# Loading and malformed input
# ---------------------------------------------------------------------------


def test_load_transactions_preserves_parse_errors(tmp_path):
    path = tmp_path / "kernel_bridge_transactions.jsonl"
    path.write_text(
        json.dumps(_transaction([_record(0)])) + "\n"
        + "{not json}\n"
        + json.dumps([1, 2, 3]) + "\n",
        encoding="utf-8",
    )
    loaded = analysis.load_transactions([path])
    assert len(loaded["transactions"]) == 1
    assert len(loaded["parse_errors"]) == 2
    assert loaded["line_counts"][str(path)] == 3


def test_analyze_paths_on_real_legacy_archive_is_read_only():
    path = (
        REPO_ROOT
        / "docs"
        / "evidence"
        / "vln-avp-cap-12-03-01"
        / "start01_candidate_C_r1"
        / "entry"
        / "kernel_bridge_transactions.jsonl"
    )
    if not path.exists():
        pytest.skip("legacy archive not present")
    report = analysis.analyze_paths([str(path)], config=analysis.AnalysisConfig(include_samples=False))
    assert report["evidence"]["legacy_unpaired_records"] > 0
    assert report["samples"]["paired_total"] == 0
    assert report["conclusions"]["status"] == "NO_PAIRED_TELEMETRY"
    assert "sample_records" not in report


# ---------------------------------------------------------------------------
# Experiment preparation
# ---------------------------------------------------------------------------


def test_default_spec_is_bounded_and_valid():
    spec = experiment.build_default_spec()
    payload = spec.to_metadata()

    assert payload["execution"]["auto_execute"] is False
    assert payload["execution"]["executed"] is False
    assert payload["execution"]["creates_session"] is False
    assert payload["execution"]["creates_permit"] is False
    assert payload["execution"]["moves_vehicle"] is False
    assert payload["execution_preconditions"]
    assert any(
        "handler.steer_schedule_input" in item
        for item in payload["execution_preconditions"]
    )
    assert payload["totals"]["max_abs_steer"] <= experiment.HARD_LIMITS[
        "max_abs_steer_normalized"
    ]
    assert payload["totals"]["max_speed_cap_mps"] <= experiment.MAX_SPEED_CAP_MPS
    assert payload["totals"]["max_total_sim_seconds"] <= experiment.MAX_TOTAL_SIM_SECONDS
    assert payload["totals"]["max_total_distance_m"] <= experiment.MAX_TOTAL_DISTANCE_M
    assert all(step["reverse"] is False for step in payload["steps"])


@pytest.mark.parametrize(
    "kwargs",
    [
        {"steer": 0.95},
        {"speed_cap_mps": 0.5},
        {"max_sim_seconds": 5.0},
        {"max_distance_m": 3.0},
        {"max_sim_seconds": 0.01},
    ],
)
def test_spec_rejects_out_of_bounds_steps(kwargs):
    base = {
        "step_id": "s0",
        "steer": 0.2,
        "speed_cap_mps": 0.15,
        "max_sim_seconds": 1.0,
        "max_distance_m": 0.3,
    }
    base.update(kwargs)
    step = experiment.ExperimentStep(**base)
    with pytest.raises(experiment.ExperimentError):
        step.validate(0)


def test_spec_rejects_missing_or_disabled_stop_conditions():
    step = experiment.ExperimentStep("s0", 0.2, 0.15, 1.0, 0.3)
    with pytest.raises(experiment.ExperimentError):
        experiment.SteeringExperimentSpec(
            spec_id="x",
            description="x",
            steps=(step,),
            dt_s=0.05,
            stop_conditions={"collision": True},
            provenance={},
        ).validate()
    disabled = {
        "collision": True,
        "boundary_clearance": True,
        "obstacle_clearance": True,
        "safety_stop": False,
        "operator_abort": True,
        "time_limit": True,
        "distance_limit": True,
    }
    with pytest.raises(experiment.ExperimentError):
        experiment.SteeringExperimentSpec(
            spec_id="x",
            description="x",
            steps=(step,),
            dt_s=0.05,
            stop_conditions=disabled,
            provenance={},
        ).validate()


def test_spec_rejects_total_budget_over_limit():
    step = experiment.ExperimentStep("s0", 0.2, 0.15, 3.0, 2.0)
    with pytest.raises(experiment.ExperimentError):
        experiment.SteeringExperimentSpec(
            spec_id="x",
            description="x",
            steps=tuple(
                experiment.ExperimentStep(f"s{index}", 0.2, 0.15, 3.0, 2.0)
                for index in range(7)
            ),
            dt_s=0.05,
            stop_conditions=experiment._stop_conditions(),
            provenance={},
        ).validate()


def test_load_spec_rejects_reverse(tmp_path):
    payload = experiment.build_default_spec().to_metadata()
    payload["steps"][0]["reverse"] = True
    path = tmp_path / "spec.json"
    path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(experiment.ExperimentError):
        experiment.load_spec(path)


def test_schedule_evaluates_time_and_distance_stop_without_state_reads():
    step = experiment.ExperimentStep("s0", 0.4, 0.15, 1.0, 0.2)
    schedule = experiment.SteeringSchedule(steps=(step,))

    by_time = schedule.evaluate(0, elapsed_s=1.0, travelled_m=0.0)
    assert by_time.done is True
    assert by_time.done_reason == "step_time_limit"
    assert by_time.steer == pytest.approx(0.4)

    by_distance = schedule.evaluate(0, elapsed_s=0.1, travelled_m=0.2)
    assert by_distance.done is True
    assert by_distance.done_reason == "step_distance_limit"

    running = schedule.evaluate(0, elapsed_s=0.1, travelled_m=0.05)
    assert running.done is False
    assert running.done_reason is None


def test_dry_run_is_explicitly_predicted_only():
    spec = experiment.build_default_spec()
    plan = experiment.plan_dry_run(spec)
    assert plan["label"] == "PREDICTED_ONLY"
    assert plan["measured"] is False
    assert plan["creates_motion"] is False
    assert plan["ticks"]
    assert all(
        tick["throttle_brake_source"] == "existing production speed law"
        for tick in plan["ticks"]
    )


def test_spec_from_analysis_targets_unknown_cells():
    report = _analyze(_multi_transaction_dataset())
    spec = experiment.build_spec_from_analysis(report, max_steps=8)
    assert spec.steps
    steer_values = {step.steer for step in spec.steps}
    assert any(steer < 0 for steer in steer_values)
    assert any(steer > 0 for steer in steer_values)


def test_readiness_reports_the_missing_capability_grounded_in_handlers():
    readiness = experiment.assess_production_readiness()
    assert readiness["can_execute_bounded_open_loop_schedule"] is False
    assert readiness["can_produce_observational_steer_variation"] is True
    assert readiness["controlled_experiment_capability"] is False
    assert readiness["status"] == "MISSING_PRODUCTION_CAPABILITY"
    assert readiness["assessment"]["command_ranges_from_source"]["steer_command_limit"]
    ids = {item["id"] for item in readiness["missing_capabilities"]}
    assert "handler.steer_schedule_input" in ids
    assert "verification.authorized_run" in ids
    entry = readiness["existing_production_chain"]["entry_handler"]
    alignment = readiness["existing_production_chain"]["alignment_handler"]
    assert entry["accepts_steer_schedule"] is False
    assert alignment["accepts_steer_schedule"] is False
    assert entry["closed_loop"] is True
    assert alignment["closed_loop"] is True
    assert readiness["non_claims"]


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _load_cli():
    path = REPO_ROOT / "scripts" / "cap16_02_03_02a03a_steering_response.py"
    spec = importlib.util.spec_from_file_location(
        "cap16_02_03_02a03a_cli_under_test", path
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_cli_analyze_writes_report_and_exit_code_for_legacy(tmp_path):
    cli = _load_cli()
    transactions = tmp_path / "kernel_bridge_transactions.jsonl"
    legacy = {
        "step": 0,
        "t": 1.0,
        "x": 0.0,
        "y": 0.0,
        "yaw_deg": 0.0,
        "speed": 0.15,
        "command": {"steer": 0.2},
    }
    transactions.write_text(
        json.dumps(_transaction([legacy], with_telemetry=False)) + "\n",
        encoding="utf-8",
    )
    output = tmp_path / "report.json"

    code = cli.main(
        ["analyze", "--input", str(transactions), "--output", str(output)]
    )

    assert code == 3
    report = json.loads(output.read_text(encoding="utf-8"))
    assert report["conclusions"]["status"] == "NO_PAIRED_TELEMETRY"
    assert report["evidence"]["legacy_unpaired_records"] == 1


def test_cli_analyze_paired_data_returns_zero(tmp_path):
    cli = _load_cli()
    transactions = tmp_path / "kernel_bridge_transactions.jsonl"
    transactions.write_text(
        json.dumps(_transaction([_record(0)])) + "\n", encoding="utf-8"
    )
    output = tmp_path / "report.json"
    code = cli.main(
        ["analyze", "--input", str(transactions), "--output", str(output)]
    )
    assert code == 0
    report = json.loads(output.read_text(encoding="utf-8"))
    assert report["samples"]["usable_primary"] == 1


def test_cli_prepare_experiment_writes_declaration_only(tmp_path):
    cli = _load_cli()
    output = tmp_path / "spec.json"
    code = cli.main(["prepare-experiment", "--output", str(output)])
    assert code == 0
    payload = json.loads(output.read_text(encoding="utf-8"))
    assert payload["schema"] == experiment.EXPERIMENT_SCHEMA
    assert payload["execution"]["auto_execute"] is False
    assert payload["execution"]["executed"] is False
    assert payload["execution"]["creates_permit"] is False


def test_cli_prepare_experiment_from_analysis_report(tmp_path):
    cli = _load_cli()
    transactions = tmp_path / "kernel_bridge_transactions.jsonl"
    transactions.write_text(
        json.dumps(_transaction([_record(0)])) + "\n", encoding="utf-8"
    )
    report_path = tmp_path / "report.json"
    cli.main(
        ["analyze", "--input", str(transactions), "--output", str(report_path)]
    )
    spec_path = tmp_path / "spec.json"
    code = cli.main(
        [
            "prepare-experiment",
            "--output",
            str(spec_path),
            "--analysis",
            str(report_path),
        ]
    )
    assert code == 0
    payload = json.loads(spec_path.read_text(encoding="utf-8"))
    assert payload["provenance"]["source"] == "steering_response_analysis report"
    assert payload["execution"]["auto_execute"] is False
