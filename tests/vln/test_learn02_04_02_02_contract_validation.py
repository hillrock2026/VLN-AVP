"""CAP-LEARN-02-04-02-02 contract validation tests.

They use the real 02-04-02-01 candidates and the real
``SkillGraphValidator``. Negative tests mutate a copy of one real candidate or
pass a minimal malformed graph; the validator is never mocked.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.learning.trajectory_skills.cli import main
from vln.learning.trajectory_skills.contract_validation import (
    VALIDATION_CONSTRUCTION_FAILED,
    VALIDATION_CONTRACT_INVALID,
    VALIDATION_GRAPH_INVALID,
    VALIDATION_UNSUPPORTED,
    VALIDATION_VALIDATED,
    VALIDATION_VALIDATED_WITH_NOTES,
    ContractValidationError,
    load_contract_candidates,
    validate_candidate_record,
    validate_contract_candidates,
)
from vln.skills.contract import SkillMode, SkillStatus

REPO_ROOT = Path(__file__).resolve().parents[2]
REAL_CONTRACTS = REPO_ROOT / "artifacts" / "cap-learn-02-04-02"


def _bundle() -> dict:
    return load_contract_candidates(REAL_CONTRACTS)


def _record(behavior: str, motion_class: str, outcome: str | None = None) -> dict:
    matches = [
        item
        for item in _bundle()["records"]
        if item["behavior_type"] == behavior
        and item["motion_class"] == motion_class
        and (
            outcome is None
            or outcome
            in ((item.get("postconditions") or {}).get("observed_outcome_counts") or {})
        )
    ]
    assert len(matches) == 1, matches
    return copy.deepcopy(matches[0])


def _write_input(tmp_path: Path, mutate) -> Path:
    root = REAL_CONTRACTS
    payload = json.loads((root / "contract_candidates.json").read_text())
    payload = copy.deepcopy(payload)
    mutate(payload)
    target = tmp_path / "input"
    target.mkdir(parents=True, exist_ok=True)
    (target / "contract_candidates.json").write_text(json.dumps(payload), encoding="utf-8")
    report = root / "candidate_generation_report.json"
    if report.is_file():
        (target / "candidate_generation_report.json").write_text(
            report.read_text(encoding="utf-8"), encoding="utf-8"
        )
    return target


def _strip_timestamps(value):
    if isinstance(value, dict):
        return {
            key: _strip_timestamps(item)
            for key, item in value.items()
            if key != "created_at_utc"
        }
    if isinstance(value, list):
        return [_strip_timestamps(item) for item in value]
    return value


def _invalid_graph_spec(record: dict, *, port: str = "scene_observation", depends_on=()) -> dict:
    inputs = (
        []
        if port is None
        else [{"port": port, "kind": "context", "ref": f"scene.{port}"}]
    )
    return {
        "graph_id": "g-negative",
        "task_id": "t-negative",
        "scene_id": "s-negative",
        "nodes": [
            {
                "node_id": "candidate_node",
                "skill_id": record["proposed_skill_id"],
                "skill_version": record["version"],
                "inputs": inputs,
                "depends_on": list(depends_on),
                "branches": [],
            }
        ],
        "terminal_node_ids": ["candidate_node"],
        "entry_node_ids": ["candidate_node"],
    }


# ----------------------------------------------------------------------
# Real candidates and three behaviour classes
# ----------------------------------------------------------------------


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_real_six_candidates_are_loaded() -> None:
    bundle = _bundle()
    assert len(bundle["records"]) == 6
    assert bundle["dataset_sha256"]
    assert all(record["contract_spec"] is not None for record in bundle["records"])
    assert {record["motion_class"] for record in bundle["records"]} == {
        "MOTION",
        "NON_MOTION",
        "OBSERVATION",
    }


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_real_candidates_are_validated_with_real_validator(tmp_path: Path) -> None:
    output = tmp_path / "out"
    summary = validate_contract_candidates(REAL_CONTRACTS, output)
    payload = json.loads((output / "candidate_validation.json").read_text())
    records = payload["candidates"]
    assert len(records) == 6
    assert summary["summary"]["validator_run_count"] == 6
    assert summary["summary"]["contract_constructed_count"] == 6
    assert summary["summary"]["graph_constructed_count"] == 6
    assert summary["summary"]["status_counts"] == {VALIDATION_VALIDATED_WITH_NOTES: 6}
    for record in records:
        assert record["contract_construction"]["ok"] is True
        assert record["parameter_evidence"]["ok"] is True
        assert record["contract_checks"]["ok"] is True
        assert record["graph_construction"]["ok"] is True
        validator = record["validator"]
        assert validator["attempted"] is True
        assert validator["execution_ready"] is False
        assert record["production_eligible"] is False
        assert record["kernel_authorization_state"] == "NOT_GRANTED"
        assert record["execution_binding"]["execution_availability"] in (
            "UNAVAILABLE",
            "DECLARED_NOT_EXECUTABLE",
        )
        assert record["graph_identity"]["graph_fingerprint"] == validator["graph_fingerprint"]


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_motion_observation_non_motion_are_distinguished(tmp_path: Path) -> None:
    output = tmp_path / "out"
    validate_contract_candidates(REAL_CONTRACTS, output)
    payload = json.loads((output / "candidate_validation.json").read_text())
    by_class: dict[str, list[dict]] = {}
    for record in payload["candidates"]:
        by_class.setdefault(record["motion_class"], []).append(record)

    for record in by_class["MOTION"]:
        assert record["graph_construction"]["template"] == "observe_then_motion"
        assert record["validator"]["ok"] is False
        assert "SKILL_UNAVAILABLE" in {
            issue["code"] for issue in record["validator"]["availability_notes"]
        }
        assert record["execution_binding"]["execution_availability"] == "UNAVAILABLE"
        assert record["contract_identity"]["proposed_skill_id"].startswith("vln.learned.behavior")

    for record in by_class["OBSERVATION"] + by_class["NON_MOTION"]:
        assert record["graph_construction"]["template"] == "single_candidate_node"
        assert record["validator"]["ok"] is True
        assert record["validator"]["errors"] == []
        assert record["execution_binding"]["execution_availability"] == "DECLARED_NOT_EXECUTABLE"
        assert any(
            issue["code"] == "SKILL_NOT_EXECUTABLE"
            for issue in record["validator"]["warnings"]
        )


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_partial_safe_stop_zero_motion_are_preserved(tmp_path: Path) -> None:
    output = tmp_path / "out"
    validate_contract_candidates(REAL_CONTRACTS, output)
    payload = json.loads((output / "candidate_validation.json").read_text())

    entry_motion = next(
        item
        for item in payload["candidates"]
        if item["behavior_type"] == "ENTRY" and item["motion_class"] == "MOTION"
    )
    assert entry_motion["original_outcome"]["raw_outcome_counts"] == {"PARTIAL": 1}
    assert entry_motion["original_outcome"]["outcome_family_counts"] == {"PARTIAL": 1}
    assert entry_motion["status"] == VALIDATION_VALIDATED_WITH_NOTES

    entry_stop = next(
        item
        for item in payload["candidates"]
        if item["behavior_type"] == "ENTRY" and item["motion_class"] == "NON_MOTION"
    )
    assert entry_stop["original_outcome"]["raw_outcome_counts"] == {"SAFE_STOP": 1}
    assert entry_stop["execution_binding"]["execution_availability"] == "DECLARED_NOT_EXECUTABLE"

    alignment = next(
        item for item in payload["candidates"] if item["behavior_type"] == "ALIGNMENT"
    )
    assert alignment["original_outcome"]["raw_outcome_counts"] == {
        "SUCCEEDED_SATISFIED_ZERO_MOTION": 1
    }
    assert alignment["motion_class"] == "NON_MOTION"

    reobservations = [
        item for item in payload["candidates"] if item["behavior_type"] == "REOBSERVATION"
    ]
    assert len(reobservations) == 2
    outcomes = {json.dumps(item["original_outcome"]["raw_outcome_counts"], sort_keys=True) for item in reobservations}
    assert outcomes == {'{"SAFE_STOP": 1}', '{"SUCCEEDED": 1}'}


# ----------------------------------------------------------------------
# Negative contract tests
# ----------------------------------------------------------------------


def test_missing_contract_spec_is_construction_failed() -> None:
    record = _record("APPROACH", "MOTION")
    record["contract_spec"] = None
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONSTRUCTION_FAILED
    assert result["validator"]["attempted"] is False


def test_missing_required_contract_field_is_contract_invalid() -> None:
    record = _record("APPROACH", "MOTION")
    del record["contract_spec"]["skill_id"]
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONTRACT_INVALID
    assert result["failure_reasons"][0]["stage"] == "contract_construction"
    assert result["validator"]["attempted"] is False


def test_unknown_skill_mode_is_unsupported() -> None:
    record = _record("APPROACH", "MOTION")
    record["contract_spec"]["execution_mode"] = "teleport"
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_UNSUPPORTED
    assert result["failure_reasons"][0]["code"] == "unsupported_skill_mode"
    assert result["validator"]["attempted"] is False


def test_parameter_range_overclaim_is_rejected() -> None:
    record = _record("APPROACH", "MOTION")
    record["parameters"][0]["validated_range"] = 1.0
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONTRACT_INVALID
    assert any(
        item["code"] == "validated_range_overclaimed"
        for item in result["parameter_evidence"]["errors"]
    )


def test_partial_cannot_be_promoted_to_complete_success() -> None:
    record = _record("ENTRY", "MOTION")
    record["postconditions"]["complete_behavior_success"] = True
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONTRACT_INVALID
    assert any(
        item["code"] == "partial_promoted_to_complete_success"
        for item in result["contract_checks"]["errors"]
    )


def test_non_motion_cannot_claim_motion() -> None:
    record = _record("ENTRY", "NON_MOTION")
    record["motion_contract"]["produces_vehicle_motion"] = True
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONTRACT_INVALID
    assert any(
        item["code"] == "non_motion_contract_claims_motion"
        for item in result["contract_checks"]["errors"]
    )


def test_zero_clearance_cannot_become_a_safety_threshold() -> None:
    record = _record("ENTRY", "MOTION")
    record["safety_constraints"]["validated_safe_thresholds"] = "0.0 m"
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_CONTRACT_INVALID
    assert any(
        item["code"] == "zero_clearance_used_as_threshold"
        for item in result["contract_checks"]["errors"]
    )


# ----------------------------------------------------------------------
# Negative graph tests use the real SkillGraph / Validator
# ----------------------------------------------------------------------


def test_invalid_dependency_is_graph_invalid() -> None:
    record = _record("REOBSERVATION", "OBSERVATION", "SUCCEEDED")
    result = validate_candidate_record(
        record, graph_override=_invalid_graph_spec(record, depends_on=("missing_node",))
    )
    assert result["status"] == VALIDATION_GRAPH_INVALID
    assert result["graph_construction"]["ok"] is False
    assert result["failure_reasons"][0]["stage"] == "graph_construction"


def test_invalid_port_binding_is_graph_invalid() -> None:
    record = _record("REOBSERVATION", "OBSERVATION", "SUCCEEDED")
    result = validate_candidate_record(
        record, graph_override=_invalid_graph_spec(record, port="ghost_port")
    )
    assert result["status"] == VALIDATION_GRAPH_INVALID
    assert result["graph_construction"]["ok"] is True
    assert any(
        item["code"] == "INPUT_UNKNOWN_PORT" for item in result["validator"]["errors"]
    )


def test_missing_required_input_is_graph_invalid() -> None:
    record = _record("REOBSERVATION", "OBSERVATION", "SUCCEEDED")
    result = validate_candidate_record(record, graph_override=_invalid_graph_spec(record, port=None))
    assert result["status"] == VALIDATION_GRAPH_INVALID
    assert any(item["code"] == "INPUT_MISSING" for item in result["validator"]["errors"])


# ----------------------------------------------------------------------
# Interpreter availability and production flags
# ----------------------------------------------------------------------


def test_single_observation_parameters_are_not_inferred() -> None:
    record = _record("APPROACH", "MOTION")
    assert record["parameters"]
    for parameter in record["parameters"]:
        assert parameter["observed_member_count"] == 1
        assert parameter["parameterizable"] is False
        assert parameter["validated_range"] is None
        assert parameter["safe_operating_range"] is None
    result = validate_candidate_record(record)
    assert result["status"] == VALIDATION_VALIDATED_WITH_NOTES
    assert result["parameter_evidence"]["ok"] is True
    assert result["contract_checks"]["ok"] is True


def test_missing_interpreter_is_not_faked_as_executable() -> None:
    for behavior, motion_class, outcome in (
        ("APPROACH", "MOTION", None),
        ("ENTRY", "MOTION", None),
        ("REOBSERVATION", "OBSERVATION", "SUCCEEDED"),
    ):
        result = validate_candidate_record(_record(behavior, motion_class, outcome))
        assert result["status"] == VALIDATION_VALIDATED_WITH_NOTES
        binding = result["execution_binding"]
        assert binding["implementation_present"] is False
        assert binding["status_executable"] is False
        assert binding["kernel_dispatch_permitted"] is False
        assert binding["kernel_authorization_state"] == "NOT_GRANTED"
        assert result["validator"]["execution_ready"] is False


def test_production_and_kernel_flags_stay_false(tmp_path: Path) -> None:
    output = tmp_path / "out"
    summary = validate_contract_candidates(REAL_CONTRACTS, output)
    assert summary["summary"]["production_registration_count"] == 0
    assert summary["summary"]["kernel_authorization_count"] == 0
    payload = json.loads((output / "candidate_validation.json").read_text())
    assert all(record["production_eligible"] is False for record in payload["candidates"])
    assert all(
        record["kernel_authorization_state"] == "NOT_GRANTED"
        for record in payload["candidates"]
    )
    assert summary["report"]["validation_scope"]["production_registration"] is False


# ----------------------------------------------------------------------
# Report consistency, determinism, CLI
# ----------------------------------------------------------------------


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_report_matches_candidate_results(tmp_path: Path) -> None:
    output = tmp_path / "out"
    summary = validate_contract_candidates(REAL_CONTRACTS, output)
    payload = json.loads((output / "candidate_validation.json").read_text())
    report = json.loads((output / "validation_report.json").read_text())
    counts: dict[str, int] = {}
    for record in payload["candidates"]:
        counts[record["status"]] = counts.get(record["status"], 0) + 1
    assert report["summary"]["status_counts"] == counts
    assert report["summary"]["candidate_count"] == len(payload["candidates"])
    assert report["summary"]["validator_run_count"] == sum(
        1 for record in payload["candidates"] if record["validator"]["attempted"]
    )
    assert summary["summary"] == report["summary"]


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_output_is_deterministic(tmp_path: Path) -> None:
    first = tmp_path / "a"
    second = tmp_path / "b"
    validate_contract_candidates(REAL_CONTRACTS, first)
    validate_contract_candidates(REAL_CONTRACTS, second)
    for name in ("candidate_validation.json", "validation_report.json"):
        left = json.loads((first / name).read_text())
        right = json.loads((second / name).read_text())
        assert _strip_timestamps(left) == _strip_timestamps(right)


@pytest.mark.skipif(not (REAL_CONTRACTS / "contract_candidates.json").is_file(), reason="02-04-02 artifacts absent")
def test_cli_validates_and_rejects_bad_input(tmp_path: Path) -> None:
    output = tmp_path / "cli-out"
    assert main(["validate-skill-candidates", "--input", str(REAL_CONTRACTS), "--output", str(output)]) == 0
    for name in ("candidate_validation.json", "validation_report.json", "REPORT.md"):
        assert (output / name).is_file()

    with pytest.raises(SystemExit) as missing:
        main(
            [
                "validate-skill-candidates",
                "--input",
                str(tmp_path / "nope"),
                "--output",
                str(tmp_path / "bad"),
            ]
        )
    assert "validate-skill-candidates failed" in str(missing.value)

    def mutate(payload):
        payload["input_dataset_sha256"] = "0" * 64

    bad_input = _write_input(tmp_path, mutate)
    with pytest.raises(SystemExit) as mismatch:
        main(
            [
                "validate-skill-candidates",
                "--input",
                str(bad_input),
                "--output",
                str(tmp_path / "bad-sha"),
            ]
        )
    assert "input_dataset_sha256" in str(mismatch.value)


def test_dataset_sha_mismatch_between_report_and_candidates_fails(tmp_path: Path) -> None:
    input_root = _write_input(tmp_path, lambda payload: None)
    report_path = input_root / "candidate_generation_report.json"
    report = json.loads(report_path.read_text())
    report["input"]["dataset_sha256"] = "0" * 64
    report_path.write_text(json.dumps(report), encoding="utf-8")
    with pytest.raises(ContractValidationError) as error:
        load_contract_candidates(input_root)
    assert "dataset_sha256" in str(error.value)