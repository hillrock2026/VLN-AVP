"""Tests for the LEARN-03 Occupancy SFT builder and validator."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.learning import occupancy_sft_dataset as learn03

REPO_ROOT = Path(__file__).resolve().parents[2]
SOURCE_DIR = REPO_ROOT / "docs/learning/learn-01-occupancy-v1"
R1_DIR = REPO_ROOT / "docs/learning/learn-02-occupancy-sft-r1"


def _samples() -> dict[str, dict]:
    return {
        row["sample_id"]: row
        for row in (
            json.loads(line)
            for line in (SOURCE_DIR / "occupancy_samples.jsonl").read_text().splitlines()
            if line.strip()
        )
    }


def _r1_manifest() -> dict:
    return json.loads((R1_DIR / "r1_manifest.json").read_text())


def test_structured_target_is_carla_derived_and_json_safe() -> None:
    manifest = _r1_manifest()
    samples = _samples()
    sample = samples[manifest["roles"]["train"][0]]
    target = learn03.build_structured_target(sample)
    assert target is not None
    assert target["occupancy_state"] == "VACANT"
    assert target["confidence"] == "HIGH"
    assert target["uncertainty"] == "LOW"
    assert target["visibility"] == "VISIBLE"
    assert target["annotation_source"] == "CARLA_GEOMETRY"
    assert target["target_slot_identity"] == "bay03/park_slot"
    assert target["candidate_states"]
    assert target["supporting_evidence"]
    assert "model" not in json.dumps(target).lower()
    json.dumps(target, ensure_ascii=False)


def test_leakage_detects_episode_and_family_overlap() -> None:
    base = {
        "sample_id": "a",
        "split": "train",
        "split_role": "train",
        "episode_id": "e1",
        "scene_family": "f1",
        "scene_group": "g1",
    }
    rows = [
        base,
        {**base, "sample_id": "b", "split": "test", "split_role": "cross_scene_test"},
    ]
    checks = learn03._leakage_checks(rows)
    assert checks["episodes_disjoint"] is False
    assert checks["families_disjoint"] is False
    assert checks["cross_scene_test_samples"] == 1
    assert checks["independent_test_available"] is True

    disjoint = [
        base,
        {
            **base,
            "sample_id": "b",
            "split": "test",
            "split_role": "cross_scene_test",
            "episode_id": "e2",
            "scene_family": "f2",
            "scene_group": "g2",
        },
    ]
    checks = learn03._leakage_checks(disjoint)
    assert checks["episodes_disjoint"] is True
    assert checks["families_disjoint"] is True
    assert checks["cross_scene_groups_disjoint_from_train_validation"] is True


def test_image_check_rejects_corrupt_or_mismatched_image(tmp_path: Path) -> None:
    path = tmp_path / "bad.png"
    path.write_bytes(b"not a png")
    sample = {
        "provenance": {"image_path": "bad.png", "image_sha256": "0" * 64},
        "observation": {"image_width": 10, "image_height": 10},
        "learn03": {"image_dimensions": [10, 10], "model_input_is_derived_crop": False},
    }
    issues = learn03._image_check(tmp_path, sample, decode=True)
    assert any("sha256" in issue for issue in issues)
    assert any("decode" in issue for issue in issues)


def test_builder_produces_isolated_model_ready_splits(tmp_path: Path) -> None:
    output = tmp_path / "learn03"
    build = learn03.build_dataset(REPO_ROOT, SOURCE_DIR, R1_DIR, output)
    assert len(build["canonical_rows"]) == 398
    assert len(build["model_rows"]["train"]) == 48
    assert len(build["model_rows"]["validation"]) == 9
    assert len(build["model_rows"]["test"]) == 22
    roles = build["split_manifest"]["role_counts"]
    assert roles == {
        "train": 48,
        "validation": 9,
        "same_scene_test": 10,
        "cross_scene_test": 12,
    }
    checks = build["split_manifest"]["checks"]
    assert checks["episode_isolation"] is True
    assert checks["scene_family_isolation"] is True
    assert checks["independent_test_subset_available"] is True
    assert (output / "model_ready/test_cross_scene.jsonl").is_file()
    assert (output / "model_ready/production/train.jsonl").is_file()

    first = json.loads(
        (output / "model_ready/train.jsonl").read_text(encoding="utf-8").splitlines()[0]
    )
    assert first["response_format"] == learn03.MODEL_RESPONSE_FORMAT
    assert first["messages"][0]["content"][0]["type"] == "image"
    assert first["messages"][1]["role"] == "assistant"
    response = json.loads(first["response"])
    assert response == first["structured_target"]
    assert response["occupancy_state"] in ("VACANT", "OCCUPIED")


def test_validator_reports_excluded_and_warnings_without_failures(tmp_path: Path) -> None:
    output = tmp_path / "learn03"
    build = learn03.build_dataset(REPO_ROOT, SOURCE_DIR, R1_DIR, output)
    report = learn03.validate_dataset(
        output, REPO_ROOT, sample_limit=8, decode_images=True
    )
    assert report["model_ready_samples"] > 0
    assert not [
        row for row in report["failures"] if row["status"] == "FAIL"
    ]
    assert report["status_counts"].get("EXCLUDED", 0) >= 1
    assert report["checks"]["all_samples_unique"] is True
    assert build["split_manifest"]["checks"]["scene_family_isolation"] is True


def test_source_dataset_is_not_modified(tmp_path: Path) -> None:
    before = {
        path.name: learn03.sha256_file(path)
        for path in (
            SOURCE_DIR / "occupancy_samples.jsonl",
            SOURCE_DIR / "stats.json",
            SOURCE_DIR / "splits.json",
        )
    }
    output = tmp_path / "learn03"
    learn03.build_dataset(REPO_ROOT, SOURCE_DIR, R1_DIR, output)
    after = {
        path.name: learn03.sha256_file(path)
        for path in (
            SOURCE_DIR / "occupancy_samples.jsonl",
            SOURCE_DIR / "stats.json",
            SOURCE_DIR / "splits.json",
        )
    }
    assert before == after
