#!/usr/bin/env python3
"""Minimal real ZDTaichu5.0-9B LoRA SFT for LEARN-02-02.

Runs on CPU because the two 24 GB GPUs are occupied by services that must not
be stopped. The update is a real LoRA gradient update on the real base model
and real model-input images; the base weights stay untouched.
"""

from __future__ import annotations

import argparse
import gc
import json
import os
import random
import resource
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "artifacts/learning/deps"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from PIL import Image  # noqa: E402
from peft import LoraConfig, get_peft_model  # noqa: E402
from transformers import (  # noqa: E402
    AutoModelForCausalLM,
    AutoProcessor,
    BitsAndBytesConfig,
)

from learn02_common import (  # noqa: E402
    DATASET_DIR,
    REPO_ROOT as COMMON_REPO_ROOT,
    R1_DIR,
    load_json,
    r1_role_samples,
    sha256_file,
    sha256_json,
    training_example,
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
        return {
            "head": head,
            "dirty": bool(status.strip()),
            "status_entry_count": len([line for line in status.splitlines() if line]),
        }
    except subprocess.SubprocessError as error:
        return {"head": None, "dirty": None, "error": str(error)}


def _gpu_snapshot() -> str | None:
    try:
        return subprocess.check_output(
            [
                "nvidia-smi",
                "--query-gpu=index,name,memory.total,memory.used,memory.free",
                "--format=csv,noheader",
            ],
            text=True,
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return None


def _base_hashes(model_dir: Path) -> dict[str, str]:
    hashes = {}
    for name in ("config.json", "model.safetensors.index.json"):
        path = model_dir / name
        if path.exists():
            hashes[name] = sha256_file(path)
    for path in sorted(model_dir.glob("*.safetensors")):
        hashes[path.name] = sha256_file(path)
    return hashes


def _rss_gb() -> float:
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / (1024 * 1024)


def _move_batch(batch, device: str):
    moved = {}
    for key, value in batch.items():
        moved[key] = value.to(device) if torch.is_tensor(value) else value
    return moved


def _load_model(model_cfg: dict, device: str):
    kwargs = {
        "trust_remote_code": bool(model_cfg["trust_remote_code"]),
        "local_files_only": True,
        "low_cpu_mem_usage": True,
    }
    quantization = model_cfg.get("quantization")
    if quantization:
        kwargs["quantization_config"] = BitsAndBytesConfig(
            load_in_4bit=bool(quantization.get("load_in_4bit", True)),
            bnb_4bit_quant_type=str(quantization.get("bnb_4bit_quant_type", "nf4")),
            bnb_4bit_compute_dtype=torch.bfloat16,
            bnb_4bit_use_double_quant=bool(
                quantization.get("bnb_4bit_use_double_quant", True)
            ),
        )
        # Quantize on CPU first, then move the 4-bit modules as a unit. Loading
        # directly with device_map on the GPU peaks above the free 15 GB because
        # bf16 shards are materialized on the GPU before quantization.
        kwargs["device_map"] = {"": "cpu"}
        model = AutoModelForCausalLM.from_pretrained(model_cfg["path"], **kwargs)
        if device.startswith("cuda"):
            model = model.to(device)
    else:
        model = AutoModelForCausalLM.from_pretrained(
            model_cfg["path"], dtype=torch.bfloat16, **kwargs
        )
        model.to(device)
    return model


def _save_adapter(model, path: Path, metadata: dict) -> dict:
    path.mkdir(parents=True, exist_ok=True)
    model.save_pretrained(str(path), safe_serialization=True)
    (path / "training_metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    files = {
        item.name: {
            "sha256": sha256_file(item),
            "bytes": item.stat().st_size,
        }
        for item in sorted(path.iterdir())
        if item.is_file()
    }
    return {
        "path": str(path),
        "files": files,
        "adapter_model_sha256": files.get("adapter_model.safetensors", {}).get(
            "sha256"
        ),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default=str(REPO_ROOT / "configs/learn02_occupancy_lora_r1.json")
    )
    parser.add_argument("--output", default=None)
    parser.add_argument("--dry-run-steps", type=int, default=0)
    parser.add_argument("--skip-base-hash", action="store_true")
    parser.add_argument("--skip-validation", action="store_true")
    args = parser.parse_args(argv)

    config = load_json(Path(args.config))
    output_dir = Path(args.output or REPO_ROOT / config["output_dir"])
    output_dir.mkdir(parents=True, exist_ok=True)
    dry_run = args.dry_run_steps > 0
    if dry_run:
        output_dir = output_dir / "dry-run"
        output_dir.mkdir(parents=True, exist_ok=True)

    model_cfg = config["model"]
    optim = config["optim"]
    runtime = config["runtime"]
    device = str(model_cfg.get("device") or "cpu")
    if device.startswith("cuda"):
        if not torch.cuda.is_available():
            raise RuntimeError("CUDA requested but not available")
        torch.cuda.set_device(int(device.split(":")[1]) if ":" in device else 0)
        torch.cuda.reset_peak_memory_stats()
    torch.set_num_threads(int(runtime["torch_threads"]))
    torch.set_num_interop_threads(1)
    random.seed(int(optim["seed"]))
    np.random.seed(int(optim["seed"]))
    torch.manual_seed(int(optim["seed"]))

    roles = r1_role_samples(COMMON_REPO_ROOT)
    train_samples = roles[config["roles"]["train"]]
    val_samples = roles[config["roles"]["validation"]]
    if not dry_run and (len(train_samples) != 48 or len(val_samples) != 9):
        raise RuntimeError(
            f"unexpected R1 role counts: train={len(train_samples)} val={len(val_samples)}"
        )
    for sample in train_samples + val_samples:
        verify_image(sample)

    model_path = Path(model_cfg["path"])
    base_hashes_before = (
        {} if args.skip_base_hash else _base_hashes(model_path)
    )
    started = time.time()
    processor = AutoProcessor.from_pretrained(
        str(model_path),
        trust_remote_code=bool(model_cfg["trust_remote_code"]),
        local_files_only=True,
    )
    model = _load_model(model_cfg, device)
    execution_device = str(getattr(model, "device", device))
    for parameter in model.parameters():
        parameter.requires_grad = False
    lora_cfg = LoraConfig(**config["lora"])
    model = get_peft_model(model, lora_cfg)
    for name, parameter in model.named_parameters():
        parameter.requires_grad = "lora_" in name
    if runtime.get("gradient_checkpointing"):
        try:
            model.gradient_checkpointing_enable()
        except Exception as error:
            print(f"gradient checkpointing outer failed: {error}", flush=True)
        try:
            model.base_model.model.language_model.gradient_checkpointing_enable()
        except Exception as error:
            print(f"gradient checkpointing language_model failed: {error}", flush=True)
    # The custom image-injection code writes into the embedding output in
    # place. Detach that output after PEFT wrapping so it is a leaf; LoRA
    # layers downstream still receive gradients.
    embeddings = model.base_model.model.language_model.get_input_embeddings()
    embeddings.register_forward_hook(
        lambda module, inputs, output: output.detach()
    )
    print(
        f"embedding requires_grad={embeddings.weight.requires_grad}",
        flush=True,
    )
    model.config.use_cache = False
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    total = sum(p.numel() for p in model.parameters())
    print(
        f"model loaded in {time.time() - started:.1f}s on {device} "
        f"(execution={execution_device}); "
        f"trainable={trainable} ({100.0 * trainable / total:.4f}% of {total})",
        flush=True,
    )

    optimizer = torch.optim.AdamW(
        [p for p in model.parameters() if p.requires_grad],
        lr=float(optim["learning_rate"]),
        betas=tuple(float(value) for value in optim["betas"]),
        weight_decay=float(optim["weight_decay"]),
    )
    total_steps = len(train_samples) * int(optim["epochs"])
    if dry_run:
        total_steps = min(total_steps, args.dry_run_steps)
    warmup = int(optim["warmup_steps"])
    grad_accum = int(optim["gradient_accumulation_steps"])
    log_path = output_dir / "training_log.jsonl"
    log_handle = log_path.open("w", encoding="utf-8")

    def learning_rate(step: int) -> float:
        if warmup > 0 and step < warmup:
            return float(optim["learning_rate"]) * (step + 1) / warmup
        return float(optim["learning_rate"])

    def run_validation() -> dict:
        model.eval()
        losses = []
        records = []
        with torch.no_grad():
            for sample in val_samples:
                image = Image.open(
                    COMMON_REPO_ROOT / sample["provenance"]["image_path"]
                ).convert("RGB")
                batch, labels, prefix_len = training_example(processor, sample, image)
                batch = _move_batch(batch, execution_device)
                labels = labels.to(execution_device)
                output = model(**batch, labels=labels)
                losses.append(float(output.loss))
                records.append(
                    {
                        "sample_id": sample["sample_id"],
                        "loss": float(output.loss),
                        "sequence_tokens": int(batch["input_ids"].shape[1]),
                        "target_tokens": int((labels != -100).sum()),
                    }
                )
                print(
                    f"validation {sample['sample_id']} loss={float(output.loss):.6f}",
                    flush=True,
                )
        model.train()
        return {
            "mean_loss": sum(losses) / len(losses) if losses else None,
            "samples": records,
        }

    step = 0
    global_step = 0
    epoch = 0
    train_started = time.time()
    model.train()
    stop = False
    for epoch in range(int(optim["epochs"])):
        for sample in train_samples:
            if step >= total_steps:
                stop = True
                break
            step_started = time.time()
            image = Image.open(
                COMMON_REPO_ROOT / sample["provenance"]["image_path"]
            ).convert("RGB")
            batch, labels, prefix_len = training_example(processor, sample, image)
            batch = _move_batch(batch, execution_device)
            labels = labels.to(execution_device)
            output = model(**batch, labels=labels)
            loss = output.loss
            (loss / grad_accum).backward()
            grad_norm = None
            if global_step % grad_accum == grad_accum - 1:
                grad_norm = float(
                    torch.nn.utils.clip_grad_norm_(
                        [p for p in model.parameters() if p.requires_grad],
                        float(optim["grad_clip"]),
                    )
                )
                lr = learning_rate(global_step)
                for group in optimizer.param_groups:
                    group["lr"] = lr
                optimizer.step()
                optimizer.zero_grad(set_to_none=True)
            else:
                lr = learning_rate(global_step)
            elapsed = time.time() - step_started
            record = {
                "step": step + 1,
                "epoch": epoch + 1,
                "sample_id": sample["sample_id"],
                "loss": float(loss),
                "lr": lr,
                "grad_norm": grad_norm,
                "step_seconds": round(elapsed, 3),
                "sequence_tokens": int(batch["input_ids"].shape[1]),
                "target_tokens": int((labels != -100).sum()),
                "rss_gb": round(_rss_gb(), 3),
            }
            log_handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            log_handle.flush()
            print(
                f"step {step + 1}/{total_steps} loss={float(loss):.6f} "
                f"lr={lr:.2e} grad={grad_norm} {elapsed:.1f}s",
                flush=True,
            )
            step += 1
            global_step += 1
            if step in set(int(value) for value in optim.get("checkpoint_steps", [])):
                meta = {
                    "step": step,
                    "epoch": epoch + 1,
                    "trainable_parameters": trainable,
                    "loss": float(loss),
                }
                saved = _save_adapter(
                    model, output_dir / "checkpoints" / f"step-{step:06d}", meta
                )
                print(f"checkpoint saved: {saved['path']}", flush=True)
            del output, loss, batch, labels
            gc.collect()
        if stop:
            break
    log_handle.close()
    train_seconds = time.time() - train_started

    validation = None
    if not args.skip_validation and not dry_run:
        validation = run_validation()
        (output_dir / "validation.jsonl").write_text(
            "\n".join(
                json.dumps(item, ensure_ascii=False)
                for item in validation["samples"]
            )
            + "\n",
            encoding="utf-8",
        )

    final_meta = {
        "experiment": config["experiment"],
        "steps": step,
        "epochs_completed": epoch + 1,
        "trainable_parameters": trainable,
        "total_parameters": total,
        "seed": optim["seed"],
    }
    adapter = _save_adapter(model, output_dir / "adapter", final_meta)
    base_hashes_after = (
        {} if args.skip_base_hash else _base_hashes(model_path)
    )
    base_unchanged = (
        None
        if args.skip_base_hash
        else base_hashes_before == base_hashes_after
    )
    summary = {
        "schema": "vln.learn02.training_summary.v1",
        "experiment": config["experiment"],
        "status": "DRY_RUN" if dry_run else "TRAINED",
        "device": device,
        "execution_device": execution_device,
        "cuda_device_name": (
            torch.cuda.get_device_name(0) if device.startswith("cuda") else None
        ),
        "quantization": model_cfg.get("quantization"),
        "peak_gpu_allocated_gb": (
            round(torch.cuda.max_memory_allocated() / 1e9, 3)
            if device.startswith("cuda")
            else 0.0
        ),
        "peak_gpu_reserved_gb": (
            round(torch.cuda.max_memory_reserved() / 1e9, 3)
            if device.startswith("cuda")
            else 0.0
        ),
        "gpu_snapshot": _gpu_snapshot(),
        "model_path": str(model_path),
        "base_model_hashes": base_hashes_before,
        "base_model_hashes_after": base_hashes_after,
        "base_model_unchanged": base_unchanged,
        "dataset": {
            "dir": str(DATASET_DIR),
            "r1_manifest_sha256": sha256_file(R1_DIR / "r1_manifest.json"),
            "occupancy_samples_sha256": sha256_file(
                DATASET_DIR / "occupancy_samples.jsonl"
            ),
            "train_sample_ids": [sample["sample_id"] for sample in train_samples],
            "validation_sample_ids": [sample["sample_id"] for sample in val_samples],
            "train_image_hashes": {
                sample["sample_id"]: sample["provenance"]["image_sha256"]
                for sample in train_samples
            },
        },
        "git": _git_info(),
        "config_sha256": sha256_json(config),
        "training_config": config,
        "steps": step,
        "epochs": epoch + 1,
        "trainable_parameters": trainable,
        "total_parameters": total,
        "train_seconds": round(train_seconds, 1),
        "wall_seconds": round(time.time() - started, 1),
        "peak_rss_gb": round(_rss_gb(), 2),
        "validation": validation,
        "adapter": adapter,
    }
    (output_dir / "training_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    (output_dir / "training_config.json").write_text(
        json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "status": summary["status"],
                "steps": step,
                "adapter": adapter["path"],
                "adapter_sha256": adapter["adapter_model_sha256"],
                "base_model_unchanged": base_unchanged,
                "validation_loss": None if not validation else validation["mean_loss"],
                "train_seconds": summary["train_seconds"],
            },
            ensure_ascii=False,
            indent=2,
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
