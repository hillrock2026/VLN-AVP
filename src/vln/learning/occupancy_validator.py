"""Validation and summary helpers for an on-disk LEARN-01 dataset."""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path
from typing import Any, Iterable

from .occupancy_schema import validate_sample


def load_jsonl(path: Path) -> Iterable[dict[str, Any]]:
    with path.open("r", encoding="utf-8") as handle:
        for line_number, line in enumerate(handle, 1):
            text = line.strip()
            if not text:
                continue
            try:
                value = json.loads(text)
            except json.JSONDecodeError as error:
                yield {"__line_error__": f"line {line_number}: {error}"}
                continue
            if not isinstance(value, dict):
                yield {"__line_error__": f"line {line_number}: not a JSON object"}
                continue
            yield value


def _samples_path(target: Path) -> Path:
    if target.is_dir():
        return target / "occupancy_samples.jsonl"
    return target


def validate_dataset(target: Path) -> dict[str, Any]:
    path = _samples_path(target)
    errors: list[dict[str, Any]] = []
    ids: Counter[str] = Counter()
    total = 0
    for sample in load_jsonl(path):
        total += 1
        if "__line_error__" in sample:
            errors.append({"sample_id": None, "errors": [sample["__line_error__"]]})
            continue
        sample_id = str(sample.get("sample_id") or "")
        ids[sample_id] += 1
        sample_errors = validate_sample(sample)
        if sample_errors:
            errors.append({"sample_id": sample_id, "errors": sample_errors})
    duplicates = [sample_id for sample_id, count in ids.items() if count > 1]
    return {
        "dataset": str(path),
        "samples": total,
        "unique_sample_ids": len(ids),
        "duplicate_sample_ids": duplicates,
        "invalid_samples": len(errors),
        "errors": errors,
        "ok": not errors and not duplicates,
    }


def summarize_dataset(target: Path) -> dict[str, Any]:
    path = _samples_path(target)
    samples = list(load_jsonl(path))
    occupancy = Counter(
        sample["carla_ground_truth"]["gt_occupancy"] for sample in samples
    )
    supervision = Counter(
        sample["learning"]["supervision_status"] for sample in samples
    )
    eligibility = Counter(
        sample["learning"]["train_eligibility"] for sample in samples
    )
    splits = Counter(sample["learning"]["split"] for sample in samples)
    regions = Counter(
        sample["observation"]["model_input_region"]["status"] for sample in samples
    )
    episodes = {sample["learning"]["episode_group_id"] for sample in samples}
    families = {sample["learning"]["split_group_id"] for sample in samples}
    return {
        "samples": len(samples),
        "episodes": len(episodes),
        "scenario_families": len(families),
        "gt_occupancy": dict(sorted(occupancy.items())),
        "supervision": dict(sorted(supervision.items())),
        "train_eligibility": dict(sorted(eligibility.items())),
        "splits": dict(sorted(splits.items())),
        "model_input_region": dict(sorted(regions.items())),
    }
