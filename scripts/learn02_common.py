"""Shared helpers for LEARN-02 Taichu LoRA SFT train/eval scripts."""

from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path
from typing import Any, Mapping, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
DEPS_DIR = REPO_ROOT / "artifacts/learning/deps"
DATASET_DIR = REPO_ROOT / "docs/learning/learn-01-occupancy-v1"
R1_DIR = REPO_ROOT / "docs/learning/learn-02-occupancy-sft-r1"

_CN_OCCUPANCY = {
    "空闲": "VACANT",
    "占用": "OCCUPIED",
    "无法确定": "UNKNOWN",
}
_LABEL_LINE = re.compile(r"^\s*([A-Ha-h])\s*[:：]\s*(空闲|占用|无法确定)")
_SELECTED_LINE = re.compile(r"^\s*Selected\s*[:：]\s*(.+?)\s*$", re.IGNORECASE)
_EVIDENCE_LINE = re.compile(r"^\s*证据\s*[:：]\s*(充分|不足|无法确定)")


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sha256_json(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, ensure_ascii=False, sort_keys=True).encode("utf-8")
    ).hexdigest()


def load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def load_samples(dataset_dir: Path = DATASET_DIR) -> list[dict]:
    return [
        json.loads(line)
        for line in (dataset_dir / "occupancy_samples.jsonl")
        .read_text(encoding="utf-8")
        .splitlines()
        if line.strip()
    ]


def samples_by_id(dataset_dir: Path = DATASET_DIR) -> dict[str, dict]:
    return {sample["sample_id"]: sample for sample in load_samples(dataset_dir)}


def r1_role_samples(
    repo_root: Path = REPO_ROOT,
    dataset_dir: Path = DATASET_DIR,
) -> dict[str, list[dict]]:
    manifest = load_json(
        repo_root / "docs/learning/learn-02-occupancy-sft-r1/r1_manifest.json"
    )
    index = samples_by_id(dataset_dir)
    return {
        role: [index[sample_id] for sample_id in ids]
        for role, ids in manifest["roles"].items()
    }


def real03_diagnostics(dataset_dir: Path = DATASET_DIR) -> list[dict]:
    frames = {103896592, 103896617, 103896642}
    result = []
    for sample in load_samples(dataset_dir):
        if sample["provenance"]["record_kind"] != "target_verification":
            continue
        if "real-03" not in sample["provenance"]["source_record_path"]:
            continue
        ids = set(sample["provenance"].get("source_frame_ids") or [])
        if ids & frames:
            result.append(sample)
    result.sort(key=lambda sample: sample["provenance"]["source_frame_ids"][0])
    return result


def verify_image(sample: Mapping[str, Any], repo_root: Path = REPO_ROOT) -> Path:
    path = repo_root / sample["provenance"]["image_path"]
    if not path.exists():
        raise FileNotFoundError(path)
    actual = sha256_file(path)
    expected = sample["provenance"]["image_sha256"]
    if actual != expected:
        raise ValueError(f"image hash mismatch for {sample['sample_id']}")
    return path


def chat_messages(sample: Mapping[str, Any]) -> list[dict]:
    return [
        {
            "role": "user",
            "content": [
                {"type": "image"},
                {"type": "text", "text": sample["provenance"]["prompt"]},
            ],
        }
    ]


def training_example(processor, sample: Mapping[str, Any], image):
    """Return full processor batch and prefix length for assistant-only loss.

    The chat template inserts an empty ``<think></think>`` preamble before the
    assistant answer. The prefix is taken from the exact rendered full text up
    to the answer target, so the mask starts at the answer rather than inside
    that preamble.
    """

    target = sample["learning"]["sft"]["target"]
    if not target:
        raise ValueError(f"{sample['sample_id']}: missing SFT target")
    user_messages = chat_messages(sample)
    assistant_messages = user_messages + [
        {"role": "assistant", "content": [{"type": "text", "text": target}]}
    ]
    full_text = processor.apply_chat_template(
        assistant_messages, tokenize=False, add_generation_prompt=False
    )
    target_index = full_text.rfind(target)
    if target_index < 0:
        raise ValueError(f"{sample['sample_id']}: target not found in chat text")
    prefix_text = full_text[:target_index]
    full = processor(text=full_text, images=[image], return_tensors="pt")
    prefix = processor(text=prefix_text, images=[image], return_tensors="pt")
    prefix_len = int(prefix["input_ids"].shape[1])
    if prefix_len >= int(full["input_ids"].shape[1]):
        raise ValueError(f"{sample['sample_id']}: empty assistant target")
    if not (
        full["input_ids"][0, :prefix_len] == prefix["input_ids"][0, :prefix_len]
    ).all():
        raise ValueError(f"{sample['sample_id']}: prompt/target token prefix mismatch")
    labels = full["input_ids"].clone()
    labels[:, :prefix_len] = -100
    return full, labels, prefix_len


def generation_inputs(processor, sample: Mapping[str, Any], image):
    messages = chat_messages(sample)
    text = processor.apply_chat_template(
        messages,
        tokenize=False,
        add_generation_prompt=True,
        enable_thinking=False,
    )
    return processor(text=text, images=[image], return_tensors="pt"), len(text)


def expected_labels(sample: Mapping[str, Any]) -> dict[str, dict]:
    return {
        str(entry["label"]): entry
        for entry in sample.get("targets", [])
        if entry.get("label")
    }


def target_label(sample: Mapping[str, Any]) -> str | None:
    for entry in sample.get("targets", []):
        if entry.get("role") == "REQUESTED_TARGET" and entry.get("label"):
            return str(entry["label"])
    return None


def parse_output(text: str) -> dict[str, Any]:
    labels: dict[str, str] = {}
    selected = None
    evidence = None
    for line in (text or "").splitlines():
        match = _LABEL_LINE.match(line)
        if match:
            labels[match.group(1).upper()] = _CN_OCCUPANCY[match.group(2)]
            continue
        match = _SELECTED_LINE.match(line)
        if match:
            selected = match.group(1).strip()
            continue
        match = _EVIDENCE_LINE.match(line)
        if match:
            evidence = {
                "充分": "SUFFICIENT",
                "不足": "INSUFFICIENT",
                "无法确定": "UNKNOWN",
            }[match.group(1)]
    selected_label = None
    if selected:
        match = re.match(r"^([A-Ha-h])\b", selected)
        if match:
            selected_label = match.group(1).upper()
        elif selected == "无法确定":
            selected_label = "UNKNOWN"
        else:
            selected_label = selected
    return {
        "labels": labels,
        "selected_raw": selected,
        "selected_label": selected_label,
        "evidence_sufficiency": evidence,
    }


def score_sample(sample: Mapping[str, Any], raw_output: str) -> dict[str, Any]:
    parsed = parse_output(raw_output)
    expected = expected_labels(sample)
    target = target_label(sample)
    labels = parsed["labels"]
    schema_valid = bool(expected) and all(label in labels for label in expected)
    schema_valid = schema_valid and parsed["selected_raw"] is not None
    if (sample.get("provenance") or {}).get("record_kind") == "target_verification":
        text = raw_output or ""
        schema_valid = schema_valid and all(
            marker in text for marker in ("Decision:", "边界", "遮挡", "证据")
        )
    target_pred = labels.get(target) if target else None
    target_entry = expected.get(target or "")
    target_gt = (
        (target_entry.get("gt") or {}).get("gt_occupancy") if target_entry else None
    )
    identity_correct = (
        parsed["selected_label"] == target if target is not None else None
    )
    adjacent = []
    for label, entry in expected.items():
        if label == target:
            continue
        gt = (entry.get("gt") or {}).get("gt_occupancy")
        pred = labels.get(label)
        if gt in ("VACANT", "OCCUPIED"):
            adjacent.append(
                {
                    "label": label,
                    "bay_id": entry.get("bay_id"),
                    "gt": gt,
                    "pred": pred,
                    "correct": pred == gt,
                }
            )
    return {
        "sample_id": sample["sample_id"],
        "target_label": target,
        "target_gt": target_gt,
        "target_pred": target_pred,
        "target_correct": (
            None if target_gt not in ("VACANT", "OCCUPIED") else target_pred == target_gt
        ),
        "identity_correct": identity_correct,
        "selected_label": parsed["selected_label"],
        "selected_raw": parsed["selected_raw"],
        "adjacent": adjacent,
        "adjacent_correct": (
            None
            if not adjacent
            else all(item["correct"] for item in adjacent)
        ),
        "evidence_sufficiency": parsed["evidence_sufficiency"],
        "schema_valid": schema_valid,
        "parsed_labels": labels,
        "raw_output": raw_output,
    }
