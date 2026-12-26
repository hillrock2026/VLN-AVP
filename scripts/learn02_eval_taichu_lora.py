#!/usr/bin/env python3
"""Original-vs-LoRA comparison for LEARN-02-02 on CPU.

The same base model instance is used for both arms: the adapter is temporarily
disabled for the original arm and enabled for the LoRA arm. Same image, prompt
and greedy generation parameters.
"""

from __future__ import annotations

import argparse
import gc
import json
import os
import subprocess
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "artifacts/learning/deps"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")

import torch  # noqa: E402
from PIL import Image  # noqa: E402
from peft import PeftModel  # noqa: E402
from transformers import (  # noqa: E402
    AutoModelForCausalLM,
    AutoProcessor,
    BitsAndBytesConfig,
)

from learn02_common import (  # noqa: E402
    DATASET_DIR,
    R1_DIR,
    generation_inputs,
    load_json,
    real03_diagnostics,
    r1_role_samples,
    score_sample,
    sha256_file,
    sha256_json,
    verify_image,
)


def _git_info() -> dict:
    try:
        head = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True
        ).strip()
        status = subprocess.check_output(
            ["git", "status", "--porcelain=v1"], cwd=REPO_ROOT, text=True
        )
        return {"head": head, "dirty": bool(status.strip())}
    except subprocess.SubprocessError as error:
        return {"head": None, "error": str(error)}


def _aggregate(records: list[dict]) -> dict:
    target_total = target_correct = 0
    vacant_total = false_occupied = unknown_on_known = 0
    identity_total = identity_correct = 0
    adjacent_total = adjacent_correct = 0
    schema_valid = 0
    confusion = Counter()
    for record in records:
        score = record["score"]
        if score["target_gt"] in ("VACANT", "OCCUPIED"):
            target_total += 1
            if score["target_correct"]:
                target_correct += 1
            confusion[f"gt={score['target_gt']}|pred={score['target_pred']}"] += 1
            if score["target_gt"] == "VACANT":
                vacant_total += 1
                if score["target_pred"] == "OCCUPIED":
                    false_occupied += 1
            if score["target_pred"] == "UNKNOWN":
                unknown_on_known += 1
        if score["identity_correct"] is not None:
            identity_total += 1
            if score["identity_correct"]:
                identity_correct += 1
        for item in score["adjacent"]:
            adjacent_total += 1
            if item["correct"]:
                adjacent_correct += 1
        if score["schema_valid"]:
            schema_valid += 1
    return {
        "samples": len(records),
        "target_occupancy_accuracy": (
            None if not target_total else target_correct / target_total
        ),
        "target_accuracy_support": target_total,
        "target_false_occupied_rate": (
            None if not vacant_total else false_occupied / vacant_total
        ),
        "target_false_occupied_support": vacant_total,
        "target_unknown_rate_on_known": (
            None if not target_total else unknown_on_known / target_total
        ),
        "target_identity_accuracy": (
            None if not identity_total else identity_correct / identity_total
        ),
        "target_identity_support": identity_total,
        "adjacent_occupancy_accuracy": (
            None if not adjacent_total else adjacent_correct / adjacent_total
        ),
        "adjacent_support": adjacent_total,
        "output_schema_validity": schema_valid / len(records) if records else None,
        "target_confusion": dict(sorted(confusion.items())),
        "unknown_precision": None,
        "unknown_recall": None,
        "unknown_note": "R1 target GT has no UNKNOWN rows, so precision/recall are undefined",
        "evidence_sufficiency_accuracy": None,
        "evidence_sufficiency_note": (
            "R1 binding/single prompts do not ask for an evidence-sufficiency field; "
            "REAL-03 is reported diagnostically"
        ),
    }


def _by_group(records: list[dict], key: str) -> dict:
    buckets: dict[str, list[dict]] = defaultdict(list)
    for record in records:
        buckets[str(record.get(key))].append(record)
    return {name: _aggregate(items) for name, items in sorted(buckets.items())}


def _generate(model, processor, sample, max_new_tokens: int, adapter_enabled: bool):
    image = Image.open(REPO_ROOT / sample["provenance"]["image_path"]).convert("RGB")
    batch, _ = generation_inputs(processor, sample, image)
    prompt_tokens = int(batch["input_ids"].shape[1])
    device = str(getattr(model, "device", "cpu"))
    batch = {
        key: value.to(device) if torch.is_tensor(value) else value
        for key, value in batch.items()
    }
    started = time.time()
    context = model.disable_adapter() if not adapter_enabled else _null_context()
    with context:
        with torch.inference_mode():
            output = model.generate(
                **batch,
                max_new_tokens=max_new_tokens,
                do_sample=False,
                pad_token_id=processor.tokenizer.pad_token_id,
            )
    text = processor.tokenizer.decode(
        output[0, prompt_tokens:], skip_special_tokens=True
    )
    return {
        "text": text,
        "prompt_tokens": prompt_tokens,
        "new_tokens": int(output.shape[1] - prompt_tokens),
        "seconds": round(time.time() - started, 2),
    }


class _null_context:
    def __enter__(self):
        return None

    def __exit__(self, exc_type, exc, tb):
        return False


def _evaluate(model, processor, samples, max_new_tokens, arm):
    records = []
    for index, sample in enumerate(samples, 1):
        generation = _generate(model, processor, sample, max_new_tokens, arm == "lora")
        score = score_sample(sample, generation["text"])
        records.append(
            {
                "arm": arm,
                "sample_id": sample["sample_id"],
                "role": sample["learning"]["split"],
                "scene_group": _scene_group(sample),
                "episode_id": sample["provenance"]["episode_id"],
                "target_bay_id": sample["observation"]["target_bay_id"],
                "image_sha256": sample["provenance"]["image_sha256"],
                "gt_provenance": sample["carla_ground_truth"].get(
                    "gt_label_provenance"
                ),
                "generation": generation,
                "score": score,
            }
        )
        print(
            f"[{arm}] {index}/{len(samples)} {sample['sample_id']} "
            f"gt={score['target_gt']} pred={score['target_pred']} "
            f"{generation['seconds']}s",
            flush=True,
        )
        gc.collect()
    return records


def _scene_group(sample) -> str:
    for entry in sample.get("targets", []):
        if entry.get("role") == "REQUESTED_TARGET":
            break
    config = sample["provenance"].get("scenario_config") or {}
    start = str(config.get("start_node") or "unknown")
    actors = [
        footprint.get("role_name")
        for footprint in sample["carla_ground_truth"].get("gt_actor_footprints", [])
        if not footprint.get("is_ego")
    ]
    if start == "w7" and actors == ["vln_cap07a_parked_bay11"]:
        return "w7_bay11_charger_static"
    if start == "w6" and actors == ["vln_cap07a_parked_bay03"]:
        return "w6_bay03_charger_static"
    if start == "w5" and not actors:
        return "w5_no_static_actor"
    return f"other_{start}_{'+'.join(sorted(actors))}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default=str(REPO_ROOT / "configs/learn02_occupancy_lora_r1.json")
    )
    parser.add_argument("--adapter", default=None)
    parser.add_argument("--output", default=None)
    parser.add_argument("--max-samples", type=int, default=0)
    parser.add_argument("--skip-real03", action="store_true")
    args = parser.parse_args(argv)
    config = load_json(Path(args.config))
    adapter_path = Path(
        args.adapter
        or REPO_ROOT
        / config["output_dir"]
        / "adapter"
    )
    output_dir = Path(
        args.output
        or REPO_ROOT / config["evaluation"]["output_dir"]
    )
    output_dir.mkdir(parents=True, exist_ok=True)
    if not (adapter_path / "adapter_config.json").exists():
        raise FileNotFoundError(f"adapter not found: {adapter_path}")

    torch.set_num_threads(int(config["runtime"]["torch_threads"]))
    torch.set_num_interop_threads(1)
    device = str(config["model"].get("device") or "cpu")
    if device.startswith("cuda"):
        torch.cuda.set_device(int(device.split(":")[1]) if ":" in device else 0)
        torch.cuda.reset_peak_memory_stats()
    model_path = Path(config["model"]["path"])
    base_config_hash = sha256_file(model_path / "config.json")
    adapter_hash = sha256_file(adapter_path / "adapter_model.safetensors")
    adapter_config = load_json(adapter_path / "adapter_config.json")
    processor = AutoProcessor.from_pretrained(
        str(model_path), trust_remote_code=True, local_files_only=True
    )
    quantization = config["model"].get("quantization")
    load_kwargs = {
        "trust_remote_code": True,
        "local_files_only": True,
        "low_cpu_mem_usage": True,
    }
    if quantization:
        load_kwargs["quantization_config"] = BitsAndBytesConfig(
            load_in_4bit=bool(quantization.get("load_in_4bit", True)),
            bnb_4bit_quant_type=str(quantization.get("bnb_4bit_quant_type", "nf4")),
            bnb_4bit_compute_dtype=torch.bfloat16,
            bnb_4bit_use_double_quant=bool(
                quantization.get("bnb_4bit_use_double_quant", True)
            ),
        )
        load_kwargs["device_map"] = {"": "cpu"}
        base = AutoModelForCausalLM.from_pretrained(
            str(model_path), **load_kwargs
        )
        if device.startswith("cuda"):
            base = base.to(device)
    else:
        base = AutoModelForCausalLM.from_pretrained(
            str(model_path), dtype=torch.bfloat16, **load_kwargs
        )
        base.to(device)
    model = PeftModel.from_pretrained(base, str(adapter_path), is_trainable=False)
    model.eval()
    model.config.use_cache = True
    reload_check = {
        "adapter_path": str(adapter_path),
        "adapter_model_sha256": adapter_hash,
        "adapter_config": adapter_config,
        "loaded": True,
        "peft_model_class": type(model).__name__,
    }

    roles = r1_role_samples(REPO_ROOT)
    roles_config = config["evaluation"]["roles"]
    samples = []
    for role in roles_config:
        samples.extend(roles[role])
    if args.max_samples:
        samples = samples[: args.max_samples]
    for sample in samples:
        verify_image(sample)
    diagnostics = [] if args.skip_real03 else real03_diagnostics(DATASET_DIR)
    for sample in diagnostics:
        verify_image(sample)

    max_new_tokens = int(config["evaluation"]["max_new_tokens"])
    started = time.time()
    baseline = _evaluate(model, processor, samples, max_new_tokens, "base")
    lora = _evaluate(model, processor, samples, max_new_tokens, "lora")
    diagnostic_base = _evaluate(
        model, processor, diagnostics, max_new_tokens, "base"
    )
    diagnostic_lora = _evaluate(
        model, processor, diagnostics, max_new_tokens, "lora"
    )

    # Role labels come from the R1 manifest; map ids once.
    role_of = {sample["sample_id"]: role for role in roles_config for sample in roles[role]}
    for record in baseline + lora:
        record["role"] = role_of.get(record["sample_id"], "unknown")

    metrics = {
        "schema": "vln.learn02.evaluation_metrics.v1",
        "base_model": {
            "path": str(model_path),
            "config_sha256": base_config_hash,
            "generation": {"do_sample": False, "max_new_tokens": max_new_tokens},
        },
        "adapter": {
            "path": str(adapter_path),
            "adapter_model_sha256": adapter_hash,
            "adapter_config": adapter_config,
        },
        "device": device,
        "quantization": quantization,
        "peak_gpu_allocated_gb": (
            round(torch.cuda.max_memory_allocated() / 1e9, 3)
            if device.startswith("cuda")
            else 0.0
        ),
        "dataset": {
            "dir": str(DATASET_DIR),
            "r1_manifest_sha256": sha256_file(R1_DIR / "r1_manifest.json"),
            "occupancy_samples_sha256": sha256_file(
                DATASET_DIR / "occupancy_samples.jsonl"
            ),
            "sample_hashes": {
                sample["sample_id"]: sample["provenance"]["image_sha256"]
                for sample in samples + diagnostics
            },
        },
        "git": _git_info(),
        "arms": {
            "base": _aggregate(baseline),
            "lora": _aggregate(lora),
        },
        "by_role": {
            "base": _by_group(baseline, "role"),
            "lora": _by_group(lora, "role"),
        },
        "by_scene": {
            "base": _by_group(baseline, "scene_group"),
            "lora": _by_group(lora, "scene_group"),
        },
        "real03": {
            "base": _aggregate(diagnostic_base),
            "lora": _aggregate(diagnostic_lora),
        },
        "wall_seconds": round(time.time() - started, 1),
        "reload_check": reload_check,
    }
    comparison = []
    by_id = {record["sample_id"]: record for record in baseline}
    for record in lora:
        before = by_id.get(record["sample_id"])
        comparison.append(
            {
                "sample_id": record["sample_id"],
                "role": record["role"],
                "scene_group": record["scene_group"],
                "base": {
                    "target_pred": before["score"]["target_pred"] if before else None,
                    "target_correct": before["score"]["target_correct"] if before else None,
                    "identity_correct": before["score"]["identity_correct"] if before else None,
                    "schema_valid": before["score"]["schema_valid"] if before else None,
                },
                "lora": {
                    "target_pred": record["score"]["target_pred"],
                    "target_correct": record["score"]["target_correct"],
                    "identity_correct": record["score"]["identity_correct"],
                    "schema_valid": record["score"]["schema_valid"],
                },
                "delta": {
                    "target_correct": (
                        None
                        if not before
                        or record["score"]["target_correct"] is None
                        or before["score"]["target_correct"] is None
                        else int(record["score"]["target_correct"])
                        - int(before["score"]["target_correct"])
                    ),
                },
            }
        )
    metrics["comparison"] = {
        "improved": sum(
            1 for item in comparison if item["delta"]["target_correct"] == 1
        ),
        "regressed": sum(
            1 for item in comparison if item["delta"]["target_correct"] == -1
        ),
        "unchanged": sum(
            1 for item in comparison if item["delta"]["target_correct"] == 0
        ),
        "per_sample": comparison,
    }
    (output_dir / "results.jsonl").write_text(
        "\n".join(
            json.dumps(record, ensure_ascii=False)
            for record in baseline + lora + diagnostic_base + diagnostic_lora
        )
        + "\n",
        encoding="utf-8",
    )
    (output_dir / "metrics.json").write_text(
        json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    (output_dir / "real03_diagnostic.json").write_text(
        json.dumps(
            {
                "base": diagnostic_base,
                "lora": diagnostic_lora,
            },
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    print(json.dumps(metrics["arms"], ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
