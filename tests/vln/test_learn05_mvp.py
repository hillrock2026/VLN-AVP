"""CAP-LEARN-02-05-MVP cross-scene loop tests.

Every fixture here is a synthetic canonical dataset written under ``tmp_path``.
The real ``docs/evidence`` archives are only read by the data-kind test. No
CARLA process, Kernel session or vehicle motion is involved.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

import test_learn02_04_01_behavior_discovery as base
from vln.learning.trajectory_skills.contract_validation import (
    VALIDATION_CONSTRUCTION_FAILED,
    VALIDATION_VALIDATED,
)
from vln.learning.trajectory_skills.features import extract_dataset_features
from vln.learning.trajectory_skills.ingest import (
    BEHAVIOR_ALIGNMENT,
    BEHAVIOR_APPROACH,
    BEHAVIOR_ENTRY,
)
from vln.learning.trajectory_skills.mvp import (
    DATA_KIND_REAL,
    DATA_KIND_REPLAY,
    DATA_KIND_SYNTHETIC,
    MVP_STATUS_CROSS_SCENE_VALIDATED,
    MVP_STATUS_INSUFFICIENT_EVIDENCE,
    MVP_STATUS_INSUFFICIENT_SCENE_DIVERSITY,
    MVP_STATUS_SCENE_SPECIFIC,
    MVP_STATUS_VALIDATION_FAILED,
    MvpError,
    build_registry,
    classify_episode_data_kind,
    cross_scene_validate_contracts,
    plan_scene_split,
    retrieve_for_scene,
    run_mvp,
)

TRAIN_SCENE = "scene-a:w7"
HOLDOUT_SCENE = "scene-b:w6"
TRAIN_TARGET = "bay03"
HOLDOUT_TARGET = "bay11"


def _episode(scene: str, target: str, index: int) -> dict:
    scene_offset = 0.0 if scene == TRAIN_SCENE else 0.005
    dx = 0.3 + scene_offset + 0.001 * index
    approach = base._behavior(
        BEHAVIOR_APPROACH,
        samples=base._samples(12, dx=dx, steer=0.2),
        outcome="SUCCEEDED",
        phase="ROUTE_FOLLOW",
        request_id=f"req-approach-{scene}-{index}",
        transaction_index=0,
    )
    alignment = base._behavior(
        BEHAVIOR_ALIGNMENT,
        samples=[],
        outcome="SUCCEEDED",
        executed=False,
        moved_m=0.0,
        phase="ALIGN",
        request_id=f"req-alignment-{scene}-{index}",
        transaction_index=1,
    )
    entry = base._behavior(
        BEHAVIOR_ENTRY,
        samples=base._samples(
            12, dx=0.2 + scene_offset + 0.001 * index, dyaw=0.5 + 0.01 * index
        ),
        outcome="SUCCEEDED",
        phase="ARC_ENTRY",
        request_id=f"req-entry-{scene}-{index}",
        transaction_index=2,
    )
    return base._episode(
        f"ep-{scene.replace(':', '-')}-{index}",
        [approach, alignment, entry],
        scene_id=scene,
        target_id=target,
        run_status="PASS",
        parking_completed=True,
    )


def _write_fixture(tmp_path: Path, *, same_samples: bool = False) -> Path:
    root = tmp_path / "fixture_canonical"
    if same_samples:
        episodes = [_episode(TRAIN_SCENE, TRAIN_TARGET, 0), _episode(HOLDOUT_SCENE, HOLDOUT_TARGET, 0)]
        # Force identical APPROACH samples so the fingerprint overlap is visible.
        for episode in episodes:
            episode["behaviors"][0]["_samples"] = base._samples(12, dx=0.3, steer=0.2)
    else:
        episodes = [
            _episode(TRAIN_SCENE, TRAIN_TARGET, 0),
            _episode(TRAIN_SCENE, TRAIN_TARGET, 1),
            _episode(HOLDOUT_SCENE, HOLDOUT_TARGET, 0),
            _episode(HOLDOUT_SCENE, HOLDOUT_TARGET, 1),
        ]
    return base._write_dataset(root, episodes)


def _features(fixture: Path) -> dict:
    return extract_dataset_features(fixture)


def _feature(payload: dict, scene: str, behavior: str) -> dict:
    return next(
        feature
        for feature in payload["features"]
        if feature["identity"]["scene_id"] == scene
        and feature["identity"]["behavior_type"] == behavior
    )


def _contract(feature: dict, **overrides) -> dict:
    contract = {
        "contract_candidate_id": "scc-test-1",
        "behavior_type": feature["identity"]["behavior_type"],
        "motion_class": feature["motion_class"],
        "candidate_kind": "MOTION_SKILL",
        "version": "0.1.0",
        "status": "DISCOVERED",
        "source_candidate_id": "bsc-test",
        "source_cluster_id": "bcl-test",
        "contract_spec": {"skill_id": "vln.test.approach"},
        "evidence": {
            "feature_refs": [feature["feature_id"]],
            "episodes": [
                {
                    "episode_id": feature["identity"]["episode_id"],
                    "scene_id": feature["identity"]["scene_id"],
                }
            ],
        },
        "parameters": [],
        "preconditions": {
            "contract_requirement_codes": [
                "observed_behavior_evidence_available",
                "start_pose_observed",
            ],
            "observed_conditions": [],
        },
        "safety_constraints": {"inferred_safety_thresholds": []},
        "observed_envelope_expressions": [],
        "production_eligible": False,
    }
    contract.update(overrides)
    return contract


def _validation(contract_id: str = "scc-test-1", status: str = VALIDATION_VALIDATED) -> dict:
    return {
        "contract_candidate_id": contract_id,
        "status": status,
        "contract_checks": {"ok": status == VALIDATION_VALIDATED, "errors": []},
    }


def _split(fixture: Path, *, status: str = "OK") -> dict:
    return {
        "schema": "vln.learning.cross_scene_split.v1",
        "dataset_status": status,
        "reasons": [] if status == "OK" else ["synthetic_test_status"],
        "train": {"scene_ids": [TRAIN_SCENE], "episode_ids": ["ep-scene-a-w7-0", "ep-scene-a-w7-1"]},
        "holdout": {
            "scene_ids": [HOLDOUT_SCENE],
            "episode_ids": ["ep-scene-b-w6-0", "ep-scene-b-w6-1"],
            "data_kinds": {DATA_KIND_REAL: 2},
        },
        "leakage_checks": {
            "episode_ids_disjoint": True,
            "scene_ids_disjoint": True,
            "trajectory_fingerprints_disjoint": True,
        },
    }


def test_data_kind_classification_never_promotes_fixtures() -> None:
    assert (
        classify_episode_data_kind(
            "docs/evidence/ab-01/carla/run-01", "docs_evidence_ab-01"
        )
        == DATA_KIND_REAL
    )
    assert (
        classify_episode_data_kind(
            "docs/evidence/cap-14-01/replay-01", "docs_evidence_cap-14-01_replay-01"
        )
        == DATA_KIND_REPLAY
    )
    assert (
        classify_episode_data_kind("/tmp/pytest/fixture", "fixture-episode")
        == DATA_KIND_SYNTHETIC
    )


def test_scene_split_keeps_whole_scenes_and_no_leakage(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    index = json.loads((fixture / "index.json").read_text(encoding="utf-8"))
    split = plan_scene_split(
        fixture,
        index,
        holdout_scenes=[HOLDOUT_SCENE],
        train_scenes=[TRAIN_SCENE],
        require_real=False,
    )
    assert split["dataset_status"] == "OK"
    assert split["leakage_checks"]["episode_ids_disjoint"] is True
    assert split["leakage_checks"]["scene_ids_disjoint"] is True
    assert split["leakage_checks"]["trajectory_fingerprints_disjoint"] is True
    assert set(split["train"]["scene_ids"]).isdisjoint(split["holdout"]["scene_ids"])


def test_single_scene_dataset_reports_insufficient_scene_diversity(tmp_path: Path) -> None:
    root = tmp_path / "single_scene"
    episodes = [
        _episode(TRAIN_SCENE, TRAIN_TARGET, 0),
        _episode(TRAIN_SCENE, TRAIN_TARGET, 1),
    ]
    base._write_dataset(root, episodes)
    index = json.loads((root / "index.json").read_text(encoding="utf-8"))
    split = plan_scene_split(root, index, require_real=False)
    assert split["dataset_status"] == "INSUFFICIENT_SCENE_DIVERSITY"
    assert "fewer_than_two_independent_scene_groups" in split["reasons"]


def test_fingerprint_overlap_is_refused(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path, same_samples=True)
    index = json.loads((fixture / "index.json").read_text(encoding="utf-8"))
    split = plan_scene_split(
        fixture,
        index,
        holdout_scenes=[HOLDOUT_SCENE],
        train_scenes=[TRAIN_SCENE],
        require_real=False,
    )
    assert split["dataset_status"] == MVP_STATUS_INSUFFICIENT_EVIDENCE
    assert split["leakage_checks"]["trajectory_fingerprints_disjoint"] is False


def test_cross_scene_validated_when_semantics_and_parameters_match(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    contract = _contract(train_feature)
    result = cross_scene_validate_contracts(
        [contract],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    row = result["results"][0]
    assert row["status"] == MVP_STATUS_CROSS_SCENE_VALIDATED
    assert row["parameter_evidence"]["status"] == "NO_PARAMETERS"
    assert row["production_eligible"] is False
    assert row["motion_authorized"] is False


def test_scene_specific_condition_marks_scene_specific(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    contract = _contract(train_feature)
    contract["preconditions"]["observed_conditions"] = [
        {
            "code": "target_identity_observed",
            "scene_specific": True,
            "value": TRAIN_TARGET,
        }
    ]
    result = cross_scene_validate_contracts(
        [contract],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    row = result["results"][0]
    assert row["status"] == MVP_STATUS_SCENE_SPECIFIC
    assert any("source_scene_specific" in reason for reason in row["reasons"])


def test_semantic_mismatch_is_validation_failed(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = dict(_feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH))
    holdout_feature["motion_class"] = "OBSERVATION"
    result = cross_scene_validate_contracts(
        [_contract(train_feature)],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    row = result["results"][0]
    assert row["status"] == MVP_STATUS_VALIDATION_FAILED
    assert any("motion_class_mismatch" in reason for reason in row["reasons"])


def test_observed_only_parameters_are_insufficient_evidence(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    contract = _contract(
        train_feature,
        parameters=[
            {
                "name": "duration_s",
                "parameterizable": False,
                "validated_range": None,
                "safe_operating_range": None,
                "observed_min": 1.0,
                "observed_max": 2.0,
            }
        ],
    )
    result = cross_scene_validate_contracts(
        [contract],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    row = result["results"][0]
    assert row["status"] == MVP_STATUS_INSUFFICIENT_EVIDENCE
    assert row["parameter_evidence"]["status"] == "NOT_PARAMETERIZABLE"


def test_blocked_contract_is_insufficient_evidence_not_validation_failed(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    contract = _contract(train_feature, status="BLOCKED", status_reasons=["binding_failed"])
    result = cross_scene_validate_contracts(
        [contract],
        [_validation(status=VALIDATION_CONSTRUCTION_FAILED)],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    row = result["results"][0]
    assert row["status"] == MVP_STATUS_INSUFFICIENT_EVIDENCE
    assert any("contract_not_constructible" in reason for reason in row["reasons"])


def test_registry_preserves_history_and_provenance(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    cross = cross_scene_validate_contracts(
        [_contract(train_feature)],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    registry_path = tmp_path / "registry.json"
    first = build_registry(cross, run_id="run-1")
    from vln.learning.trajectory_skills.mvp import save_registry

    save_registry(first, registry_path)
    senior = first["skills"]
    key = next(iter(senior))
    senior[key]["validation_status"] = MVP_STATUS_CROSS_SCENE_VALIDATED
    senior[key]["history"] = [{"run_id": "run-1", "status": MVP_STATUS_CROSS_SCENE_VALIDATED}]
    second_cross = {**cross, "results": [{**cross["results"][0], "status": MVP_STATUS_SCENE_SPECIFIC}]}
    second = build_registry(second_cross, run_id="run-2", existing_path=registry_path)
    record = next(iter(second["skills"].values()))
    assert len(record["history"]) == 2
    assert record["validation_status"] == MVP_STATUS_SCENE_SPECIFIC
    assert record["source_episode_ids"] == cross["results"][0]["source_episode_ids"]
    assert record["production_eligible"] is False


def test_retrieval_returns_explicit_reasons_and_no_source_values(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    features = _features(fixture)
    train_feature = _feature(features, TRAIN_SCENE, BEHAVIOR_APPROACH)
    holdout_feature = _feature(features, HOLDOUT_SCENE, BEHAVIOR_APPROACH)
    contract = _contract(
        train_feature,
        parameters=[
            {
                "name": "duration_s",
                "parameterizable": False,
                "validated_range": None,
                "observed_min": 1.0,
                "observed_max": 2.0,
            }
        ],
        preconditions={
            "contract_requirement_codes": ["observed_behavior_evidence_available"],
            "observed_conditions": [
                {"code": "target_identity_observed", "scene_specific": True, "value": TRAIN_TARGET}
            ],
        },
    )
    cross = cross_scene_validate_contracts(
        [contract],
        [_validation()],
        {"features": [train_feature]},
        {"features": [holdout_feature]},
        _split(fixture),
        require_real_holdout=False,
    )
    registry = build_registry(cross, run_id="run-retrieval")

    new_scene = retrieve_for_scene(
        registry,
        target_scene_id=HOLDOUT_SCENE,
        target_features=[holdout_feature],
        required_behaviors=[BEHAVIOR_APPROACH],
    )
    assert new_scene["results"][0]["status"] == "NO_APPLICABLE_SKILL"
    assert any(
        "scene_specific_scope" in candidate["not_applicable_reasons"]
        for candidate in new_scene["results"][0]["candidates"]
    )

    source_scene = retrieve_for_scene(
        registry,
        target_scene_id=TRAIN_SCENE,
        target_features=[train_feature],
        required_behaviors=[BEHAVIOR_APPROACH],
    )
    assert source_scene["results"][0]["status"] == "NOT_PARAMETERIZABLE"
    candidate = source_scene["results"][0]["candidates"][0]
    assert candidate["applicable"] is True
    assert candidate["parameterization"]["status"] == "NOT_PARAMETERIZABLE"
    assert candidate["parameterization"]["parameters"] == {}
    assert candidate["parameterization"]["observed_parameter_ranges"]["duration_s"]["observed_min"] == 1.0
    assert source_scene["motion_authorized"] is False


def test_run_mvp_synthetic_end_to_end_and_no_overwrite(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    runs_root = tmp_path / "runs"
    summary = run_mvp(
        canonical_root=fixture,
        runs_root=runs_root,
        run_id="run-test",
        holdout_scenes=[HOLDOUT_SCENE],
        train_scenes=[TRAIN_SCENE],
        require_real_episodes=False,
        stage="all",
    )
    assert summary["dataset"]["dataset_status"] == "OK"
    assert summary["dataset"]["train"]["data_kinds"] == {DATA_KIND_SYNTHETIC: 2}
    assert summary["dataset"]["holdout"]["data_kinds"] == {DATA_KIND_SYNTHETIC: 2}
    assert summary["registry"]["production_eligible_count"] == 0
    assert summary["completed_stages"] == [
        "canonical",
        "discover",
        "contracts",
        "validate",
        "cross-scene",
        "registry",
        "retrieve",
    ]
    run_dir = runs_root / "run-test"
    assert (run_dir / "summary.json").is_file()
    assert (run_dir / "skill_registry.json").is_file()
    assert (run_dir / "retrieval.json").is_file()
    manifest = json.loads((run_dir / "run_manifest.json").read_text(encoding="utf-8"))
    assert manifest["status"] == "completed"
    with pytest.raises(MvpError):
        run_mvp(
            canonical_root=fixture,
            runs_root=runs_root,
            run_id="run-test",
            holdout_scenes=[HOLDOUT_SCENE],
            train_scenes=[TRAIN_SCENE],
            require_real_episodes=False,
            stage="all",
        )


def test_run_mvp_records_failed_stage(tmp_path: Path) -> None:
    runs_root = tmp_path / "runs"
    with pytest.raises(MvpError):
        run_mvp(
            canonical_root=tmp_path / "missing-canonical",
            runs_root=runs_root,
            run_id="run-fail",
            holdout_scenes=[HOLDOUT_SCENE],
            stage="discover",
            require_real_episodes=False,
        )
    manifest = json.loads(
        (runs_root / "run-fail" / "run_manifest.json").read_text(encoding="utf-8")
    )
    assert manifest["status"] == "failed"
    assert manifest["stages"][-1]["stage"] == "discover"
    assert "error" in manifest["stages"][-1]


def test_run_mvp_single_stage_canonical(tmp_path: Path) -> None:
    fixture = _write_fixture(tmp_path)
    runs_root = tmp_path / "runs"
    summary = run_mvp(
        canonical_root=fixture,
        runs_root=runs_root,
        run_id="run-canonical",
        holdout_scenes=[HOLDOUT_SCENE],
        train_scenes=[TRAIN_SCENE],
        require_real_episodes=False,
        stage="canonical",
    )
    assert summary["completed_stages"] == ["canonical"]
    assert (runs_root / "run-canonical" / "split.json").is_file()
    assert not (runs_root / "run-canonical" / "train" / "discovery" / "features.json").exists()