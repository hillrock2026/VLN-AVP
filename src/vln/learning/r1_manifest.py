"""LEARN-02-01: physical-scene-isolated R1 evaluation manifest.

The manifest is derived from the LEARN-01 samples only. A physical scene is
identified by the measured static actor footprints (role, center, half
extents) plus the scenario start context, not by ``scenario_id`` or family
names. Reads are side-effect free; the source dataset is never rewritten.
"""

from __future__ import annotations

import hashlib
import json
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

SCHEMA = "vln.learn02.occupancy_sft_r1.manifest.v1"
DATASET_ID = "learn01-occupancy-v1"
BASE_MODEL_ID = "zdtaichu5.0-9b"
ADAPTER_ID = "taichu-occupancy-lora-r1"

MAP_NAME = "Carla/Maps/UndergroundCarPark"
MAP_EVIDENCE = (
    "docs/evidence/vln-avp-cap-12-03-04-02-03/"
    "mh_w7_090_full_parking_r1/trace.jsonl#carla.session_setup"
)

ROLE_TRAIN = "train"
ROLE_VALIDATION = "validation"
ROLE_SAME_SCENE_TEST = "same_scene_test"
ROLE_CROSS_SCENE_TEST = "cross_scene_test"


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _static_actor_signature(sample: Mapping[str, Any]) -> tuple:
    actors = []
    for footprint in sample["carla_ground_truth"].get("gt_actor_footprints", []):
        if footprint.get("is_ego"):
            continue
        actors.append(
            (
                str(footprint.get("role_name") or ""),
                tuple(round(float(value), 2) for value in footprint.get("center", [])),
                tuple(
                    round(float(value), 3)
                    for value in footprint.get("half_extents", [])
                ),
            )
        )
    return tuple(sorted(actors))


def scene_group(sample: Mapping[str, Any]) -> tuple[str, str]:
    """Return ``(group_id, start_node)`` from measured evidence."""

    config = sample["provenance"].get("scenario_config") or {}
    start = str(config.get("start_node") or "unknown")
    actors = _static_actor_signature(sample)
    role_names = [actor[0] for actor in actors]
    if start == "w7" and role_names == ["vln_cap07a_parked_bay11"]:
        return "w7_bay11_charger_static", start
    if start == "w6" and role_names == ["vln_cap07a_parked_bay03"]:
        return "w6_bay03_charger_static", start
    if start == "w5" and not role_names:
        return "w5_no_static_actor", start
    if not role_names:
        return f"other_{start}_no_static_actor", start
    return f"other_{start}_" + "+".join(role_names), start


def r1_role(sample: Mapping[str, Any], group: str) -> str | None:
    if sample["learning"].get("train_eligibility") != "OCCUPANCY_SFT":
        return None
    split = sample["learning"].get("split")
    if split == "train":
        return ROLE_TRAIN
    if group == "w7_bay11_charger_static":
        if split == "validation":
            return ROLE_VALIDATION
        if split == "test":
            return ROLE_SAME_SCENE_TEST
    if group in {"w6_bay03_charger_static", "w5_no_static_actor"}:
        return ROLE_CROSS_SCENE_TEST
    return None


def _sample_row(sample: Mapping[str, Any], role: str, group: str, start: str) -> dict:
    provenance = sample["provenance"]
    gt = sample["carla_ground_truth"]
    return {
        "sample_id": sample["sample_id"],
        "role": role,
        "scene_group": group,
        "start_node": start,
        "learn01_split": sample["learning"]["split"],
        "scenario_id": provenance.get("scenario_id"),
        "scenario_family": provenance.get("scenario_family"),
        "episode_id": provenance.get("episode_id"),
        "target_bay_id": sample["observation"].get("target_bay_id"),
        "target_occupancy": gt.get("gt_occupancy"),
        "gt_label_confidence": gt.get("gt_label_confidence"),
        "gt_provenance": gt.get("gt_label_provenance"),
        "source_record_path": provenance.get("source_record_path"),
        "image_path": provenance.get("image_path"),
        "image_sha256": provenance.get("image_sha256"),
        "sft_format": sample["learning"]["sft"].get("format"),
        "sft_target": sample["learning"]["sft"].get("target"),
        "candidate_labels": [
            {
                "bay_id": entry.get("bay_id"),
                "label": entry.get("label"),
                "role": entry.get("role"),
                "gt_occupancy": (entry.get("gt") or {}).get("gt_occupancy"),
            }
            for entry in sample.get("targets", [])
        ],
    }


def _check_holdout(samples: Sequence[Mapping[str, Any]], repo_root: Path) -> dict:
    errors: list[str] = []
    ids = [sample["sample_id"] for sample in samples]
    duplicates = [sample_id for sample_id, count in Counter(ids).items() if count > 1]
    if duplicates:
        errors.append(f"duplicate sample ids: {duplicates}")
    for sample in samples:
        provenance = sample["provenance"]
        if sample["learning"].get("supervision_status") != "LABELED":
            errors.append(f"{sample['sample_id']}: not LABELED")
        if sample["carla_ground_truth"].get("gt_occupancy") not in (
            "VACANT",
            "OCCUPIED",
        ):
            errors.append(f"{sample['sample_id']}: target GT not known")
        image = repo_root / str(provenance.get("image_path") or "")
        if not image.exists():
            errors.append(f"{sample['sample_id']}: image missing")
            continue
        actual = sha256_file(image)
        if actual != provenance.get("image_sha256"):
            errors.append(f"{sample['sample_id']}: image sha mismatch")
        if not sample["learning"]["sft"].get("target"):
            errors.append(f"{sample['sample_id']}: missing SFT target")
    return {"errors": errors, "ok": not errors}


def build_r1_manifest(dataset_dir: Path, repo_root: Path) -> dict[str, Any]:
    samples_path = dataset_dir / "occupancy_samples.jsonl"
    samples = [
        json.loads(line)
        for line in samples_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    groups: dict[str, dict[str, Any]] = {}
    sft_rows: list[dict] = []
    for sample in samples:
        group, start = scene_group(sample)
        entry = groups.setdefault(
            group,
            {
                "scene_group": group,
                "start_node": start,
                "static_actor_signature": json.loads(
                    json.dumps(_static_actor_signature(sample))
                ),
                "sample_count": 0,
                "sft_count": 0,
                "sample_ids": [],
                "families": set(),
            },
        )
        entry["sample_count"] += 1
        entry["families"].add(sample["learning"]["split_group_id"])
        role = r1_role(sample, group)
        if role is not None:
            entry["sft_count"] += 1
            entry["sample_ids"].append(sample["sample_id"])
            sft_rows.append(_sample_row(sample, role, group, start))
    for entry in groups.values():
        entry["families"] = sorted(entry["families"])
        entry["sample_ids"] = sorted(entry["sample_ids"])

    checks = _check_holdout(
        [sample for sample in samples if sample["learning"]["train_eligibility"] == "OCCUPANCY_SFT"],
        repo_root,
    )
    roles = {
        role: [row for row in sft_rows if row["role"] == role]
        for role in (
            ROLE_TRAIN,
            ROLE_VALIDATION,
            ROLE_SAME_SCENE_TEST,
            ROLE_CROSS_SCENE_TEST,
        )
    }
    train_ids = {row["sample_id"] for row in roles[ROLE_TRAIN]}
    holdout_ids = {
        row["sample_id"]
        for role in (ROLE_VALIDATION, ROLE_SAME_SCENE_TEST, ROLE_CROSS_SCENE_TEST)
        for row in roles[role]
    }
    overlap = sorted(train_ids & holdout_ids)
    if overlap:
        checks["errors"].append(f"train/holdout overlap: {overlap}")
        checks["ok"] = False
    cross_groups = Counter(row["scene_group"] for row in roles[ROLE_CROSS_SCENE_TEST])
    if "w7_bay11_charger_static" in cross_groups:
        checks["errors"].append("w7 same-scene rows leaked into cross-scene holdout")
        checks["ok"] = False

    counts = {role: len(rows) for role, rows in roles.items()}
    requested = {
        ROLE_TRAIN: 48,
        ROLE_VALIDATION: 15,
        ROLE_SAME_SCENE_TEST: 16,
        ROLE_CROSS_SCENE_TEST: 12,
    }
    reconciliation = {
        "learn01_split_counts": {"train": 48, "validation": 15, "test": 16},
        "cross_scene_sources": {
            "w6_bay03_charger_static": "LEARN-01 validation",
            "w5_no_static_actor": "LEARN-01 test",
        },
        "note": (
            "The review table (15 validation / 16 test) counts the original "
            "LEARN-01 splits. Six w6 rows inside validation and six w5 rows "
            "inside test are reclassified as the isolated cross-scene holdout, "
            "so the R1 isolation partition is 9 validation + 10 same-scene "
            "test + 12 cross-scene test. No sample is added, dropped, or "
            "modified."
        ),
        "actual": counts,
        "requested": requested,
        "matches_request_after_cross_scene_removal": {
            ROLE_VALIDATION: counts[ROLE_VALIDATION] == 9,
            ROLE_SAME_SCENE_TEST: counts[ROLE_SAME_SCENE_TEST] == 10,
            ROLE_CROSS_SCENE_TEST: counts[ROLE_CROSS_SCENE_TEST] == 12,
            ROLE_TRAIN: counts[ROLE_TRAIN] == 48,
        },
    }

    target_distribution = Counter(
        row["target_occupancy"] for row in roles[ROLE_TRAIN]
    )
    candidate_distribution = Counter(
        candidate["gt_occupancy"]
        for row in roles[ROLE_TRAIN]
        for candidate in row["candidate_labels"]
    )
    dataset_files = {
        name: sha256_file(dataset_dir / name)
        for name in (
            "occupancy_samples.jsonl",
            "stats.json",
            "splits.json",
            "manifest.json",
            "excluded.jsonl",
        )
        if (dataset_dir / name).exists()
    }
    identity = {
        "dataset_id": DATASET_ID,
        "schema_version": samples[0]["schema_version"],
        "dataset_dir": str(dataset_dir),
        "dataset_files_sha256": dataset_files,
        "base_model_id": BASE_MODEL_ID,
        "adapter_id": ADAPTER_ID,
        "map_name": MAP_NAME,
        "map_evidence": MAP_EVIDENCE,
    }
    manifest = {
        "schema": SCHEMA,
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "identity": identity,
        "physical_scene_basis": (
            "measured non-ego actor footprints (role, center, half extents) "
            "plus scenario start node; not scenario_id/family names"
        ),
        "requested_role_counts": requested,
        "actual_role_counts": counts,
        "roles": {role: [row["sample_id"] for row in rows] for role, rows in roles.items()},
        "samples": sft_rows,
        "checks": checks,
        "training_label_distribution": {
            "target_gt_occupancy": dict(sorted(target_distribution.items())),
            "candidate_gt_occupancy": dict(sorted(candidate_distribution.items())),
        },
        "reconciliation": reconciliation,
    }
    physical = {
        "schema": "vln.learn02.physical_scene_groups.v1",
        "generated_utc": manifest["generated_utc"],
        "basis": manifest["physical_scene_basis"],
        "map_name": MAP_NAME,
        "groups": sorted(groups.values(), key=lambda item: item["scene_group"]),
    }
    split_summary = {
        "schema": "vln.learn02.r1_split_summary.v1",
        "generated_utc": manifest["generated_utc"],
        "role_counts": counts,
        "requested_counts": requested,
        "reconciliation": reconciliation,
        "checks": checks,
        "role_by_scene_group": {
            role: dict(sorted(Counter(row["scene_group"] for row in rows).items()))
            for role, rows in roles.items()
        },
        "role_by_family": {
            role: dict(sorted(Counter(row["scenario_family"] for row in rows).items()))
            for role, rows in roles.items()
        },
    }
    return {
        "manifest": manifest,
        "physical_scene_groups": physical,
        "split_summary": split_summary,
        "dataset_hashes": {
            "schema": "vln.learn02.dataset_hashes.v1",
            "generated_utc": manifest["generated_utc"],
            "dataset_id": DATASET_ID,
            "files": dataset_files,
            "sample_image_hashes": {
                row["sample_id"]: row["image_sha256"] for row in sft_rows
            },
            "sample_count": len(sft_rows),
        },
    }


def write_r1_manifest(dataset_dir: Path, output_dir: Path, repo_root: Path) -> dict:
    output_dir.mkdir(parents=True, exist_ok=True)
    payload = build_r1_manifest(dataset_dir, repo_root)
    filenames = {
        "manifest": "r1_manifest.json",
        "physical_scene_groups": "physical_scene_groups.json",
        "split_summary": "split_summary.json",
        "dataset_hashes": "dataset_hashes.json",
    }
    for name, value in payload.items():
        (output_dir / filenames[name]).write_text(
            json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True),
            encoding="utf-8",
        )
    return payload
