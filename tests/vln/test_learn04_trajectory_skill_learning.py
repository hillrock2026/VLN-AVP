"""LEARN-04 trajectory-to-skill tests.

The end-to-end test uses a symlinked subset of real archives under
``docs/evidence``. Only the entry stage directory and run-level JSON files are
linked; no artifact is modified.
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import pytest

from vln.learning.trajectory_skills.analysis import analyze_entry_episode, cluster_analyses, segment_transactions
from vln.learning.trajectory_skills.discovery import discover_pattern, filter_analyses
from vln.learning.trajectory_skills.expressions import (
    ExpressionError,
    MissingVariable,
    evaluate_condition,
    evaluate_expression,
)
from vln.learning.trajectory_skills.ingest import discover_stage_archives, load_episode
from vln.learning.trajectory_skills.library import LearnedSkillLibrary, TransitionError
from vln.learning.trajectory_skills.pipeline import run_pipeline
from vln.learning.trajectory_skills.retrieval import (
    compose_planning_graph,
    evidence_from_analysis,
    load_measured_evidence,
    retrieve,
)
from vln.learning.trajectory_skills.schema import canonical_json
from vln.learning.trajectory_skills.validation import validate_candidate

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = REPO_ROOT / "docs" / "evidence"

BAY03_EPISODES = (
    EVIDENCE / "cap-13-01-02" / "carla" / "run-04",
    EVIDENCE / "vln-avp-cap-12-03-02-02" / "w7_full_parking_r1",
    EVIDENCE / "vln-avp-cap-08c-02",
)
BAY11_EPISODES = (
    EVIDENCE / "ab-02-02-08" / "full-joint-03",
    EVIDENCE / "ab-02-02-10-02" / "full-joint-04",
)


def _link_episode(target_root: Path, source: Path) -> None:
    target = target_root / source.name
    target.mkdir(parents=True, exist_ok=True)
    (target / "entry").symlink_to(source / "entry", target_is_directory=True)
    for name in ("result.json", "episode.json"):
        if (source / name).is_file():
            (target / name).symlink_to(source / name)


@pytest.fixture(scope="module")
def subset_evidence(tmp_path_factory: pytest.TempPathFactory) -> Path:
    missing = [
        path
        for path in (*BAY03_EPISODES, *BAY11_EPISODES)
        if not (path / "entry" / "result.json").is_file()
    ]
    if missing:
        pytest.skip(f"archived evidence missing: {missing}")
    root = tmp_path_factory.mktemp("learn04-evidence")
    for index, source in enumerate((*BAY03_EPISODES, *BAY11_EPISODES)):
        _link_episode(root / f"{index:02d}-{source.name}", source)
    return root


@pytest.fixture(scope="module")
def learned_run(
    subset_evidence: Path, tmp_path_factory: pytest.TempPathFactory
) -> dict:
    output = tmp_path_factory.mktemp("learn04-output")
    report = run_pipeline(
        evidence_root=subset_evidence,
        output_dir=output,
        repo_root=REPO_ROOT,
    )
    library = LearnedSkillLibrary.load(output / "skill_library.json")
    return {"report": report, "output": output, "library": library}


# ----------------------------------------------------------------------
# Clearly identified synthetic fixture: segmentation only, not learning claim
# ----------------------------------------------------------------------


def _synthetic_stroke(
    start: tuple[float, float],
    heading_deg: float,
    length_m: float,
    turn_deg: float,
    speed: float,
    direction: int,
    transaction_index: int,
    phase: str,
    t0: float,
    points: int = 40,
) -> tuple[list[dict], tuple[float, float], float, float]:
    x, y = start
    heading = heading_deg
    step = length_m / points
    samples = []
    for index in range(points):
        if turn_deg:
            heading += turn_deg / points
        rad = math.radians(heading)
        x += direction * math.cos(rad) * step
        y += direction * math.sin(rad) * step
        samples.append(
            {
                "t": t0 + index * 0.05,
                "x": x,
                "y": y,
                "yaw_deg": heading,
                "speed_mps": speed,
                "motion_sign": direction,
                "transaction_index": transaction_index,
                "phase": phase,
            }
        )
    return samples, (x, y), heading, t0 + points * 0.05


def _synthetic_fixture() -> tuple[list[dict], dict]:
    samples: list[dict] = []
    start = (0.0, 0.0)
    heading = 90.0
    t = 0.0
    specs = [
        (3.0, 0.0, 0.60, 1, "ANY_LABEL_1"),
        (4.0, -35.0, 0.35, 1, "ANY_LABEL_2"),
        (3.9, -45.0, 0.35, 1, "ANY_LABEL_3"),
        (2.4, -6.0, 0.19, -1, "ANY_LABEL_4"),
        (2.37, -1.0, 0.17, 1, "ANY_LABEL_5"),
    ]
    for index, (length, turn, speed, direction, phase) in enumerate(specs):
        chunk, start, heading, t = _synthetic_stroke(
            start,
            heading,
            length,
            turn,
            speed,
            direction,
            index,
            phase,
            t,
        )
        samples.extend(chunk)
    record = {
        "episode_id": "fixture-episode",
        "environment": {
            "scene_group": "fixture",
            "start_pose": {"x": 0.0, "y": 0.0, "yaw_deg": 90.0},
            "initial_heading_offset_deg": 90.0,
            "target": {
                "identity": "fixture_bay",
                "pose": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
                "geometry": {
                    "width_m": 2.5,
                    "depth_m": 10.4,
                    "entry_depth_m": 5.5,
                    "entry_depth_fraction": 0.528846,
                    "center_xy_m": [-9.2, -21.14],
                    "mouth_center_xy_m": [-4.0, -21.14],
                },
            },
            "vehicle": {
                "half_length_m": 2.503,
                "half_width_m": 0.94,
                "length_m": 5.006,
                "width_m": 1.88,
            },
        },
        "outcome": {"entry_completed": True, "collision_event_count": 0},
        "final_measurement": {"heading_error_deg": 3.5},
        "limitations": [],
    }
    return samples, record


def test_synthetic_segmentation_is_geometry_driven() -> None:
    samples, record = _synthetic_fixture()
    strokes = segment_transactions(samples)
    assert [stroke["kind"] for stroke in strokes] == ["STRAIGHT", "TURN", "TURN", "STRAIGHT", "STRAIGHT"]
    assert [stroke["direction"] for stroke in strokes] == ["FORWARD", "FORWARD", "FORWARD", "REVERSE", "FORWARD"]
    analysis = analyze_entry_episode(record, samples)
    assert analysis["validity"]["ok"] is True
    assert analysis["maneuver"]["coarse"]["turn_count"] == 2
    assert analysis["maneuver"]["terminal"]["cusp_pairs"] == 1
    assert [stroke["role"] for stroke in analysis["strokes"]] == [
        "APPROACH",
        "COARSE_ENTRY",
        "COARSE_ENTRY",
        "TERMINAL_ALIGN",
        "TERMINAL_ALIGN",
    ]
    # The fixture labels are meaningless on purpose; classification must not use them.
    assert analysis["declared_phases"] == []


def test_expression_interpreter_is_closed() -> None:
    with pytest.raises(ExpressionError):
        evaluate_expression("__import__('os').system('true')", {})
    with pytest.raises(ExpressionError):
        evaluate_expression("x.__class__", {"x": 1.0})
    with pytest.raises(MissingVariable):
        evaluate_expression("x + 1", {})
    assert evaluate_condition("x > 1", {"x": None}) is None
    assert evaluate_expression("clip(x * 2, 0, 3)", {"x": 5.0}) == 3.0


# ----------------------------------------------------------------------
# Real archive ingestion
# ----------------------------------------------------------------------


def test_real_episode_ingest_keeps_measured_fields() -> None:
    root = BAY03_EPISODES[0]
    if not (root / "entry" / "result.json").is_file():
        pytest.skip("archived evidence missing")
    archives = discover_stage_archives(root.parent)
    archive = next(item for item in archives if item.stage_dir == root / "entry")
    episode = load_episode(archive, repo_root=REPO_ROOT, evidence_root=root.parent).record
    assert episode["environment"]["vehicle"]["length_m"] == pytest.approx(5.006, abs=1e-6)
    assert episode["environment"]["target"]["geometry"]["width_m"] == pytest.approx(2.5)
    assert episode["environment"]["target"]["geometry"]["depth_m"] == pytest.approx(10.4)
    assert episode["environment"]["initial_heading_offset_deg"] == pytest.approx(91.0541, abs=1e-3)
    assert episode["outcome"]["entry_decision"] == "ENTRY_COMPLETED"
    assert episode["outcome"]["collision_event_count"] == 0
    assert episode["execution"]["entry_sample_count"] == 1850
    assert "ARC_ENTRY" in episode["execution"]["entry_declared_phases"]
    assert episode["execution"]["entry_trajectory_fingerprint"]


# ----------------------------------------------------------------------
# End-to-end learning on a real archived subset
# ----------------------------------------------------------------------


def test_end_to_end_learns_and_accepts_on_held_out_scene(learned_run: dict) -> None:
    report = learned_run["report"]
    summary = report["summary"]
    assert summary["ingestion"]["episode_count"] == 5
    assert summary["ingestion"]["with_entry_trajectory"] == 5
    assert summary["ingestion"]["unique_entry_fingerprints"] == 5
    assert summary["analysis"]["valid"] == 5
    assert summary["discovery"]["independent_clusters"] == 3
    assert summary["discovery"]["supported_clusters"] == 3
    assert summary["candidate"]["safety_scan_ok"] is True
    assert summary["validation"]["ok"] is True
    assert summary["validation"]["clusters"] == 2
    assert summary["validation"]["production_ready"] is False
    assert summary["library"]["state_counts"]["ACCEPTED"] == 1
    assert summary["library"]["state_counts"]["PRODUCTION_READY"] == 0
    assert summary["composition"]["status"] == "PLANNING_GRAPH_VALIDATED"
    assert summary["composition"]["graph_valid"] is True
    assert summary["composition"]["downstream"]["status"] == "MISSING"


def test_held_out_scene_and_trajectory_are_disjoint(learned_run: dict) -> None:
    validation = learned_run["report"]["validation"]
    checks = {item["code"]: item for item in validation["global_checks"]}
    assert checks["SCENE_GROUPS_DISJOINT"]["status"] == "PASS"
    assert checks["TRAJECTORIES_DISJOINT"]["status"] == "PASS"
    assert checks["INDEPENDENT_HELD_OUT_CLUSTERS"]["status"] == "PASS"
    assert checks["SAFETY_GATES_UNCHANGED"]["status"] == "PASS"


def test_candidate_core_has_no_scene_constants(learned_run: dict) -> None:
    report = learned_run["report"]
    output = learned_run["output"]
    candidate = json.loads((output / "candidate.json").read_text())
    assert candidate["safety_scan"]["ok"] is True
    core = canonical_json(
        {
            "contract_spec": candidate["contract_spec"],
            "maneuver_spec": candidate["maneuver_spec"],
            "parameter_schema": candidate["parameter_schema"],
            "applicability": candidate["applicability"],
            "safety_gates": candidate["safety_gates"],
            "evidence_envelope": candidate["evidence_envelope"],
        }
    )
    for token in ("bay03", "bay11", "cap12_w7_yaw90", "-9.2", "-21.3", "-16.14"):
        assert token not in core
    assert report["summary"]["candidate"]["safety_scan_ok"] is True


def test_library_requires_validation_and_authorization(learned_run: dict) -> None:
    candidate = json.loads((learned_run["output"] / "candidate.json").read_text())
    library = LearnedSkillLibrary.create(learned_run["output"] / "guard_library.json")
    library.add_candidate(candidate)
    key = f"{candidate['skill_id']}@{candidate['version']}"
    with pytest.raises(TransitionError):
        library.transition(key, "ACCEPTED", reason="skip", validation_report={"ok": True})
    library.transition(key, "GENERATED", reason="generated")
    library.transition(key, "VALIDATING", reason="validating")
    with pytest.raises(TransitionError):
        library.transition(key, "PRODUCTION_READY", reason="no authorization")
    assert library.get(candidate["skill_id"], candidate["version"])["state"] == "VALIDATING"


def test_retrieval_held_out_and_composition(learned_run: dict) -> None:
    output = learned_run["output"]
    analysis = json.loads((output / "analysis.json").read_text())["analyses"]
    held = [
        item
        for item in analysis
        if item["validity"]["ok"]
        and "full-joint" in item["episode_id"]
        and item["environment"].get("vehicle")
    ]
    assert held
    result = retrieve(learned_run["library"], evidence_from_analysis(held[0]))
    assert result["status"] == "READY"
    assert result["motion_authorized"] is False
    assert result["selected"]["parameters"]["reverse_stroke_cap_m"] == pytest.approx(2.5)
    composition = compose_planning_graph(result, learned_run["library"])
    assert composition["status"] == "PLANNING_GRAPH_VALIDATED"
    assert composition["graph_valid"] is True
    assert composition["motion_authorized"] is False
    assert composition["downstream"]["status"] == "MISSING"


def test_retrieval_on_different_measured_geometry(learned_run: dict) -> None:
    north = REPO_ROOT / "docs/evidence/cap-15-02-02/validation-01/north_strip.json"
    east = REPO_ROOT / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11"
    if not north.is_file() or not east.is_dir():
        pytest.skip("measured geometry evidence missing")
    north_result = retrieve(learned_run["library"], load_measured_evidence(north))
    assert north_result["status"] == "PENDING_EVIDENCE"
    assert "staging_pose_available" in north_result["missing_capabilities"]
    parameters = north_result["selected"]["parameters"]
    assert parameters["entry_depth_m"] == pytest.approx(5.77, abs=1e-6)
    assert parameters["arc1_length_m"] == pytest.approx(4.04, abs=1e-6)
    assert compose_planning_graph(north_result, learned_run["library"])["status"] == "NOT_COMPOSED"

    east_result = retrieve(learned_run["library"], load_measured_evidence(east))
    assert east_result["status"] == "BLOCKED"
    assert "ENTRY_GEOMETRY_UNRESOLVED" in east_result["reasons"]


def test_discovery_uses_unique_trajectory_clusters(learned_run: dict) -> None:
    analyses = json.loads((learned_run["output"] / "analysis.json").read_text())["analyses"]
    train = filter_analyses(analyses, scene="bay03", valid_only=True)
    pattern = discover_pattern(analyses, pattern_name="test", scene_filter="bay03")
    assert pattern["support"]["supported_clusters"] == len(cluster_analyses(train))
    assert pattern["support"]["supported_clusters"] >= 3
    assert pattern["discovery_ok"] is True

def test_rerun_updates_library_without_duplicating_state(
    learned_run: dict, subset_evidence: Path
) -> None:
    report = run_pipeline(
        evidence_root=subset_evidence,
        output_dir=learned_run["output"],
        repo_root=REPO_ROOT,
    )
    assert report["summary"]["validation"]["ok"] is True
    library = LearnedSkillLibrary.load(learned_run["output"] / "skill_library.json")
    entries = library.entries()
    assert len(entries) == 1
    entry = entries[0]
    assert entry["state"] == "ACCEPTED"
    states = [item["state"] for item in entry["state_history"]]
    assert states == ["DISCOVERED", "GENERATED", "VALIDATING", "ACCEPTED"]


def test_versioned_library_binds_latest_accepted_version(learned_run: dict) -> None:
    import copy

    base = json.loads((learned_run["output"] / "candidate.json").read_text())
    library = LearnedSkillLibrary.create(learned_run["output"] / "version_library.json")
    library.add_candidate(base)
    key_v1 = f"{base['skill_id']}@{base['version']}"
    library.transition(key_v1, "GENERATED", reason="v1")
    library.transition(key_v1, "VALIDATING", reason="v1")
    library.transition(
        key_v1,
        "ACCEPTED",
        reason="v1",
        validation_report={"ok": True, "candidate_sha256": base["candidate_sha256"]},
    )

    newer = copy.deepcopy(base)
    newer["version"] = "0.2.0"
    newer["contract_spec"]["version"] = "0.2.0"
    newer["maneuver_spec"]["version"] = "0.2.0"
    newer["candidate_sha256"] = "f" * 64
    library.add_candidate(newer)
    key_v2 = f"{newer['skill_id']}@{newer['version']}"
    library.transition(key_v2, "GENERATED", reason="v2")
    library.transition(key_v2, "VALIDATING", reason="v2")
    library.transition(
        key_v2,
        "ACCEPTED",
        reason="v2",
        validation_report={"ok": True, "candidate_sha256": newer["candidate_sha256"]},
    )
    registry = library.bind_into(__import__("vln.skills.builtin", fromlist=["build_default_registry"]).build_default_registry())
    contract = registry.get(base["skill_id"])
    assert contract.version == "0.2.0"


def test_retrieval_on_third_geometry_with_read_only_live_staging(learned_run: dict) -> None:
    north = REPO_ROOT / "docs/evidence/cap-15-02-02/validation-01/north_strip.json"
    staging = REPO_ROOT / "docs/evidence/cap-15-02-04-01/run-01/result.json"
    if not north.is_file() or not staging.is_file():
        pytest.skip("north strip evidence missing")
    evidence = load_measured_evidence(north, staging_record=staging)
    assert evidence["staging_provenance"]["read_only_capture"] is True
    assert evidence["staging_provenance"]["vehicle_control_applied"] is False
    result = retrieve(learned_run["library"], evidence)
    assert result["status"] == "READY"
    assert result["selected"]["parameters"]["entry_depth_m"] == pytest.approx(5.77, abs=1e-6)
    assert result["selected"]["parameters"]["entry_depth_fraction"] == pytest.approx(0.599656, abs=1e-6)
    assert result["motion_authorized"] is False
    composition = compose_planning_graph(result, learned_run["library"], scene_id="north_strip")
    assert composition["status"] == "PLANNING_GRAPH_VALIDATED"
    assert composition["graph_valid"] is True
    assert composition["motion_authorized"] is False


# ----------------------------------------------------------------------
# CAP-LEARN-02-01 F-01: bounded, failure-safe expression evaluation
# ----------------------------------------------------------------------


def test_expression_valid_results_are_unchanged() -> None:
    variables = {"x": 2.0, "y": 3.5}
    assert evaluate_expression("clip(x * 2, 0, 3)", {"x": 5.0}) == 3.0
    assert evaluate_expression("x + y * 2", variables) == pytest.approx(9.0)
    assert evaluate_expression("sqrt(9)", {}) == pytest.approx(3.0)
    assert evaluate_expression("10 ** 2", {}) == pytest.approx(100.0)
    assert evaluate_condition("x >= 2 and y < 4", variables) is True
    assert evaluate_condition("wrap180(180 + x)", {"x": 1.0}) is True


def test_expression_rejects_zero_division() -> None:
    for expression in ("1 / 0", "1.0 / z", "1 % 0", "1 % z"):
        with pytest.raises(ExpressionError):
            evaluate_expression(expression, {"z": 0.0})


def test_expression_rejects_invalid_sqrt() -> None:
    for expression in ("sqrt(-1)", "sqrt(-x)"):
        with pytest.raises(ExpressionError):
            evaluate_expression(expression, {"x": 4.0})


def test_expression_rejects_numeric_overflow() -> None:
    for expression in ("1e308 * 1e308", "1e308 + 1e308"):
        with pytest.raises(ExpressionError):
            evaluate_expression(expression, {})


def test_expression_rejects_oversized_integer() -> None:
    with pytest.raises(ExpressionError):
        evaluate_expression("9" * 400, {})


def test_expression_rejects_dangerous_power() -> None:
    for expression in ("2 ** 100000", "2 ** -100000", "x ** 100000"):
        with pytest.raises(ExpressionError):
            evaluate_expression(expression, {"x": 2.0})


def test_expression_rejects_deep_expression() -> None:
    expression = "-" * 100 + "1"
    with pytest.raises(ExpressionError):
        evaluate_expression(expression, {})


def test_expression_rejects_oversized_ast() -> None:
    expression = "max(" + ",".join(["1"] * 300) + ")"
    with pytest.raises(ExpressionError):
        evaluate_expression(expression, {})


def test_expression_rejects_non_finite_values() -> None:
    with pytest.raises(ExpressionError):
        evaluate_expression("1e400", {})
    with pytest.raises(ExpressionError):
        evaluate_expression("x + 1", {"x": float("nan")})
    with pytest.raises(ExpressionError):
        evaluate_expression("x + 1", {"x": float("inf")})
    with pytest.raises(ExpressionError):
        evaluate_expression("sqrt(x)", {"x": float("inf")})


def test_expression_rejects_unsupported_nodes() -> None:
    for expression in (
        "[1, 2]",
        "x[0]",
        '{"a": 1}',
        "(lambda: 1)()",
        "x.__class__",
        "__import__('os')",
    ):
        with pytest.raises(ExpressionError):
            evaluate_expression(expression, {"x": 1.0})


# ----------------------------------------------------------------------
# CAP-LEARN-02-01 F-02: collision evidence must fail closed
# ----------------------------------------------------------------------


def _held_out_validation(
    learned_run: dict, mutate_outcome
) -> tuple[dict, list[dict]]:
    output = learned_run["output"]
    candidate = json.loads((output / "candidate.json").read_text())
    analyses = json.loads((output / "analysis.json").read_text())["analyses"]
    held_out = copy.deepcopy(
        filter_analyses(analyses, scene="bay11", valid_only=False)
    )
    for analysis in held_out:
        mutate_outcome(analysis)
    report = validate_candidate(
        candidate,
        held_out,
        discovery_fingerprints=[],
        discovery_scene_groups=[],
    )
    return report, held_out


def _codes(report: dict) -> dict[str, str]:
    statuses: dict[str, str] = {}
    for row in report["clusters"]:
        for check in row["checks"]:
            statuses[check["code"]] = check["status"]
    return statuses


def test_collision_evidence_complete_clear_is_accepted(learned_run: dict) -> None:
    report, _ = _held_out_validation(learned_run, lambda analysis: None)
    codes = _codes(report)
    assert codes["COLLISION_EVIDENCE_VERIFIABLE"] == "PASS"
    assert codes["NO_COLLISION_RECORDED"] == "PASS"
    assert codes["ENTRY_OUTCOME_POSITIVE"] == "PASS"
    assert report["ok"] is True
    assert report["status_recommendation"] == "ACCEPTED"
    assert report["evidence_status"]["collision"] == "COMPLETE"
    assert all(
        row["collision_evidence"]["status"] == "COMPLETE_NO_COLLISION"
        for row in report["clusters"]
    )


def test_collision_evidence_recorded_collision_fails(learned_run: dict) -> None:
    def inject(analysis: dict) -> None:
        analysis["outcome"]["collision_event_count"] = 1

    report, _ = _held_out_validation(learned_run, inject)
    codes = _codes(report)
    assert codes["COLLISION_EVIDENCE_VERIFIABLE"] == "PASS"
    assert codes["NO_COLLISION_RECORDED"] == "FAIL"
    assert codes["ENTRY_OUTCOME_POSITIVE"] == "FAIL"
    assert report["ok"] is False
    assert report["status_recommendation"] == "GENERATED"
    assert all(
        row["collision_evidence"]["status"] == "COMPLETE_COLLISION"
        for row in report["clusters"]
    )


def test_collision_evidence_missing_is_pending(learned_run: dict) -> None:
    def drop(analysis: dict) -> None:
        analysis["outcome"].pop("collision_event_count", None)

    report, _ = _held_out_validation(learned_run, drop)
    codes = _codes(report)
    assert codes["COLLISION_EVIDENCE_VERIFIABLE"] == "PENDING"
    assert codes["NO_COLLISION_RECORDED"] == "PENDING"
    assert codes["ENTRY_OUTCOME_POSITIVE"] == "PENDING"
    assert report["ok"] is False
    assert report["status_recommendation"] == "PENDING_EVIDENCE"
    assert report["evidence_status"]["collision"] == "PENDING"
    assert all(
        row["collision_evidence"]["status"] == "MISSING" for row in report["clusters"]
    )


@pytest.mark.parametrize("raw", [None, "unknown", -1, True, 1.5])
def test_collision_evidence_unverifiable_is_pending(learned_run: dict, raw) -> None:
    def corrupt(analysis: dict) -> None:
        analysis["outcome"]["collision_event_count"] = raw

    report, _ = _held_out_validation(learned_run, corrupt)
    codes = _codes(report)
    assert codes["COLLISION_EVIDENCE_VERIFIABLE"] == "PENDING"
    assert codes["NO_COLLISION_RECORDED"] == "PENDING"
    assert codes["ENTRY_OUTCOME_POSITIVE"] == "PENDING"
    assert report["ok"] is False
    assert report["status_recommendation"] == "PENDING_EVIDENCE"
    expected = "MISSING" if raw is None else "UNVERIFIABLE"
    assert all(
        row["collision_evidence"]["status"] == expected for row in report["clusters"]
    )


def test_missing_collision_evidence_cannot_be_read_as_zero(learned_run: dict) -> None:
    def drop(analysis: dict) -> None:
        analysis["outcome"].pop("collision_event_count", None)

    report, held_out = _held_out_validation(learned_run, drop)
    assert all(
        "collision_event_count" not in analysis["outcome"] for analysis in held_out
    )
    for row in report["clusters"]:
        assert row["collision_evidence"]["count"] is None
        assert row["ok"] is False
    assert report["status_recommendation"] != "ACCEPTED"
