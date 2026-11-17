"""LEARN-02-01 manifest tests against the real LEARN-01 dataset (read-only)."""

from __future__ import annotations

from pathlib import Path

from vln.learning.r1_manifest import build_r1_manifest

REPO_ROOT = Path(__file__).resolve().parents[2]
DATASET = REPO_ROOT / "docs/learning/learn-01-occupancy-v1"


def test_r1_roles_and_isolation() -> None:
    payload = build_r1_manifest(DATASET, REPO_ROOT)
    manifest = payload["manifest"]
    assert manifest["checks"]["ok"] is True
    counts = manifest["actual_role_counts"]
    assert counts == {
        "train": 48,
        "validation": 9,
        "same_scene_test": 10,
        "cross_scene_test": 12,
    }
    roles = manifest["roles"]
    holdout = set(roles["validation"]) | set(roles["same_scene_test"]) | set(
        roles["cross_scene_test"]
    )
    assert not (set(roles["train"]) & holdout)
    assert len(set(roles["train"])) == 48
    assert len(holdout) == 31
    assert len(set(roles["cross_scene_test"])) == 12


def test_physical_scene_groups_come_from_actor_footprints() -> None:
    payload = build_r1_manifest(DATASET, REPO_ROOT)
    groups = {
        group["scene_group"]: group
        for group in payload["physical_scene_groups"]["groups"]
    }
    assert groups["w7_bay11_charger_static"]["sft_count"] == 67
    assert groups["w7_bay11_charger_static"]["sample_count"] == 160
    assert groups["w6_bay03_charger_static"]["sft_count"] == 6
    assert groups["w5_no_static_actor"]["sft_count"] == 6
    signatures = {
        group["scene_group"]: group["static_actor_signature"]
        for group in groups.values()
    }
    assert signatures["w7_bay11_charger_static"][0][0] == (
        "vln_cap07a_parked_bay11"
    )
    assert signatures["w6_bay03_charger_static"][0][0] == (
        "vln_cap07a_parked_bay03"
    )
    assert signatures["w5_no_static_actor"] == []


def test_cross_scene_holdout_has_no_w7_rows() -> None:
    payload = build_r1_manifest(DATASET, REPO_ROOT)
    cross = {
        row["scene_group"]
        for row in payload["manifest"]["samples"]
        if row["role"] == "cross_scene_test"
    }
    assert cross == {"w6_bay03_charger_static", "w5_no_static_actor"}
    train_groups = {
        row["scene_group"]
        for row in payload["manifest"]["samples"]
        if row["role"] == "train"
    }
    assert train_groups == {"w7_bay11_charger_static"}
