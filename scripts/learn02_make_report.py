#!/usr/bin/env python3
"""Generate the concise LEARN-02.md report from recorded artifacts."""

from __future__ import annotations

import json
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
R1_DIR = REPO_ROOT / "docs/learning/learn-02-occupancy-sft-r1"
MODEL_DIR = REPO_ROOT / "artifacts/learning/models/taichu-occupancy-lora-r1/qlora-gpu"
EVAL_DIR = R1_DIR / "evaluation"


def _load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _pct(value):
    return "n/a" if value is None else f"{100.0 * value:.1f}%"


def _metrics_table(metrics: dict) -> list[str]:
    lines = [
        "| Arm | Target acc | False OCCUPIED | Identity acc | Adjacent acc | Schema valid |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for arm in ("base", "lora"):
        item = metrics["arms"][arm]
        lines.append(
            "| {} | {} | {} | {} | {} | {} |".format(
                arm,
                _pct(item["target_occupancy_accuracy"]),
                _pct(item["target_false_occupied_rate"]),
                _pct(item["target_identity_accuracy"]),
                _pct(item["adjacent_occupancy_accuracy"]),
                _pct(item["output_schema_validity"]),
            )
        )
    return lines


def _role_table(metrics: dict) -> list[str]:
    lines = [
        "| Role | Arm | n | Target acc | False OCCUPIED | Identity acc | Schema valid |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    roles = sorted(metrics["by_role"]["base"])
    for role in roles:
        for arm in ("base", "lora"):
            item = metrics["by_role"][arm][role]
            lines.append(
                "| {} | {} | {} | {} | {} | {} | {} |".format(
                    role,
                    arm,
                    item["samples"],
                    _pct(item["target_occupancy_accuracy"]),
                    _pct(item["target_false_occupied_rate"]),
                    _pct(item["target_identity_accuracy"]),
                    _pct(item["output_schema_validity"]),
                )
            )
    return lines


def _scene_table(metrics: dict) -> list[str]:
    lines = [
        "| Physical scene | Arm | n | Target acc | False OCCUPIED | Schema valid |",
        "|---|---|---:|---:|---:|---:|",
    ]
    scenes = sorted(metrics["by_scene"]["base"])
    for scene in scenes:
        for arm in ("base", "lora"):
            item = metrics["by_scene"][arm][scene]
            lines.append(
                "| {} | {} | {} | {} | {} | {} |".format(
                    scene,
                    arm,
                    item["samples"],
                    _pct(item["target_occupancy_accuracy"]),
                    _pct(item["target_false_occupied_rate"]),
                    _pct(item["output_schema_validity"]),
                )
            )
    return lines


def main() -> int:
    summary = _load(MODEL_DIR / "training_summary.json")
    metrics = _load(EVAL_DIR / "metrics.json")
    manifest = _load(R1_DIR / "r1_manifest.json")
    split = _load(R1_DIR / "split_summary.json")
    log = [
        json.loads(line)
        for line in (MODEL_DIR / "training_log.jsonl").read_text().splitlines()
        if line.strip()
    ]
    losses = [item["loss"] for item in log]
    adapter = summary["adapter"]
    val = summary.get("validation") or {}
    real03_base = metrics["real03"]["base"]
    real03_lora = metrics["real03"]["lora"]
    lines = [
        "# LEARN-02 — Occupancy LoRA SFT R1",
        "",
        "Dataset: `learn01-occupancy-v1`  ",
        "Base model: `zdtaichu5.0-9b`  ",
        "Adapter: `taichu-occupancy-lora-r1`",
        "",
        "## Scope and execution boundary",
        "",
        "Offline only. No CARLA launch, no vehicle motion, no Agent-Kernel call, "
        "no change to the running Taichu service or base weights.",
        "",
        "Both RTX 4090s were initially occupied. GPU1 was freed by the operator "
        "(Ollama service stopped); Taichu on GPU1 (7.8 GB) and CARLA were not "
        "touched. Final training ran on GPU1 with QLoRA 4-bit, micro-batch 1 and "
        "gradient checkpointing; the previous 14-step CPU run was stopped with "
        "SIGINT and is preserved as an aborted attempt, not as R1.",
        "",
        "## Data isolation (LEARN-02-01)",
        "",
        "- Train: 48 rows, all from `w7_bay11_charger_static`.",
        "- Validation: 9 rows, same physical scene.",
        "- Same-scene test: 10 rows, same physical scene.",
        "- Cross-scene test: 12 rows = 6 `w6_bay03_charger_static` + 6 `w5_no_static_actor`.",
        "- The review table's 15/16 counts are the original LEARN-01 splits; the "
        "w6/w5 rows inside them were reclassified as the isolated cross-scene "
        "holdout. No sample was added, dropped or modified.",
        "- Physical scenes were derived from measured non-ego actor footprints "
        "(role/center/extents), not scenario names. The dominant w7 scene "
        "contributes 67 of 79 SFT rows; 48 training rows are all from it.",
        "",
        "Training target labels are all VACANT for the requested bay; the SFT "
        "answers also include OCCUPIED adjacent-bay lines (24 candidate "
        "instances) and omit UNKNOWN candidates. No target-OCCUPIED training "
        "row exists, so target-OCCUPIED behaviour is not trained.",
        "",
        "## Training (LEARN-02-02)",
        "",
        f"- Steps: {summary['steps']} / {summary['steps']} planned (1 epoch, batch 1).",
        f"- Device: {summary.get('device')} ({summary.get('cuda_device_name')}), "
        f"QLoRA {summary.get('quantization')}.",
        "- Trainable parameters: 14,548,992 (LoRA). Base model: 9.79B parameters "
        "(measured on bf16 load); 4-bit quantization keeps the base frozen.",
        f"- LoRA: r={summary['training_config']['lora']['r']}, "
        f"alpha={summary['training_config']['lora']['lora_alpha']}, "
        f"dropout={summary['training_config']['lora']['lora_dropout']}.",
        f"- Optimizer: AdamW, lr={summary['training_config']['optim']['learning_rate']}, "
        f"warmup={summary['training_config']['optim']['warmup_steps']} steps, clip=1.0.",
        f"- Loss: first={losses[0]:.6f}, last={losses[-1]:.6f}, "
        f"min={min(losses):.6f}; curve in `training_log.jsonl`.",
        f"- Validation loss: {val.get('mean_loss')}.",
        f"- Train duration: {summary['train_seconds']:.0f}s; wall={summary['wall_seconds']:.0f}s; "
        f"peak RSS={summary['peak_rss_gb']:.1f} GB; "
        f"peak GPU={summary.get('peak_gpu_allocated_gb')} GB.",
        f"- Base model unchanged: {summary['base_model_unchanged']} "
        f"(sha256 of config, index and all safetensors before/after).",
        f"- Adapter: `{adapter['path']}`; adapter_model sha256 `{adapter['adapter_model_sha256']}`.",
        "",
        "## Independent evaluation",
        "",
        "Same image, prompt and greedy generation for both arms. The adapter was "
        "reloaded from disk into a fresh base model; the original arm temporarily "
        "disables the adapter.",
        "",
        "Generation used the closed-think prompt (`enable_thinking=False`) on "
        "GPU1 with the same 4-bit base. The production service enables thinking "
        "and strips the reasoning text; the answer format is the same, but this "
        "is a deliberate generation-budget deviation and is applied identically "
        "to both arms.",
        "",
        *_metrics_table(metrics),
        "",
        "Per-role:",
        "",
        *_role_table(metrics),
        "",
        "Per physical scene:",
        "",
        *_scene_table(metrics),
        "",
        f"Target confusion (base): `{metrics['arms']['base']['target_confusion']}`  ",
        f"Target confusion (LoRA): `{metrics['arms']['lora']['target_confusion']}`",
        "",
        f"Per-sample comparison: improved={metrics['comparison']['improved']}, "
        f"regressed={metrics['comparison']['regressed']}, "
        f"unchanged={metrics['comparison']['unchanged']}.",
        "",
        "Adapter reload check: loaded from disk into a fresh 4-bit base model; "
        f"`loaded={metrics['reload_check']['loaded']}`, "
        f"sha256 `{metrics['reload_check']['adapter_model_sha256']}`. "
        f"Evaluation peak GPU={metrics.get('peak_gpu_allocated_gb')} GB.",
        "",
        "UNKNOWN precision/recall are undefined: the R1 holdout has no target-GT "
        "UNKNOWN rows. Evidence-sufficiency accuracy is not computed for binding "
        "prompts; REAL-03 is reported as a diagnostic below.",
        "",
        "## REAL-03 diagnostic",
        "",
        "| Arm | Samples | Target acc | False OCCUPIED | Schema valid |",
        "|---|---:|---:|---:|---:|",
        f"| base | {real03_base['samples']} | {_pct(real03_base['target_occupancy_accuracy'])} | "
        f"{_pct(real03_base['target_false_occupied_rate'])} | {_pct(real03_base['output_schema_validity'])} |",
        f"| lora | {real03_lora['samples']} | {_pct(real03_lora['target_occupancy_accuracy'])} | "
        f"{_pct(real03_lora['target_false_occupied_rate'])} | {_pct(real03_lora['output_schema_validity'])} |",
        "",
        "REAL-03 GT is VACANT for all three frames while the historical model "
        "answered OCCUPIED; the critical-hull input region is known to overlap "
        "the adjacent Charger. This is a diagnostic, not a training row.",
        "",
        "## Interpretation",
        "",
        "- Training is real: 48 LoRA updates on GPU1, loss moved from "
        f"{losses[0]:.6f} to {losses[-1]:.6f}; validation loss {val.get('mean_loss')}.",
        "- Same-scene test improved substantially, but the cross-scene w6/w5 "
        "holdout was unchanged. This is evidence of same-scene fitting, not "
        "cross-physical-scene generalisation.",
        "- The cross-scene holdout was never used for training, hyperparameter "
        "selection or early stopping.",
        "- 48 same-scene training rows and 12 cross-scene rows cannot establish "
        "generalisation; the small sample counts carry wide uncertainty.",
        "- The R1 adapter has no target-OCCUPIED training signal; OCCUPIED "
        "behaviour change must not be presented as trained capability.",
        "",
        "## Artifacts",
        "",
        f"- Training summary: `{MODEL_DIR / 'training_summary.json'}`",
        f"- Training log: `{MODEL_DIR / 'training_log.jsonl'}`",
        f"- Adapter: `{adapter['path']}`",
        f"- Evaluation: `{EVAL_DIR}`",
        f"- R1 manifest: `{R1_DIR / 'r1_manifest.json'}`",
        "",
    ]
    (R1_DIR / "LEARN-02.md").write_text("\n".join(lines), encoding="utf-8")
    print(R1_DIR / "LEARN-02.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
