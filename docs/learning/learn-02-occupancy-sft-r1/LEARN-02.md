# LEARN-02 — Occupancy LoRA SFT R1

Dataset: `learn01-occupancy-v1`  
Base model: `zdtaichu5.0-9b`  
Adapter: `taichu-occupancy-lora-r1`

## Scope and execution boundary

Offline only. No CARLA launch, no vehicle motion, no Agent-Kernel call, no change to the running Taichu service or base weights.

Both RTX 4090s were initially occupied. GPU1 was freed by the operator (Ollama service stopped); Taichu on GPU1 (7.8 GB) and CARLA were not touched. Final training ran on GPU1 with QLoRA 4-bit, micro-batch 1 and gradient checkpointing; the previous 14-step CPU run was stopped with SIGINT and is preserved as an aborted attempt, not as R1.

## Data isolation (LEARN-02-01)

- Train: 48 rows, all from `w7_bay11_charger_static`.
- Validation: 9 rows, same physical scene.
- Same-scene test: 10 rows, same physical scene.
- Cross-scene test: 12 rows = 6 `w6_bay03_charger_static` + 6 `w5_no_static_actor`.
- The review table's 15/16 counts are the original LEARN-01 splits; the w6/w5 rows inside them were reclassified as the isolated cross-scene holdout. No sample was added, dropped or modified.
- Physical scenes were derived from measured non-ego actor footprints (role/center/extents), not scenario names. The dominant w7 scene contributes 67 of 79 SFT rows; 48 training rows are all from it.

Training target labels are all VACANT for the requested bay; the SFT answers also include OCCUPIED adjacent-bay lines (24 candidate instances) and omit UNKNOWN candidates. No target-OCCUPIED training row exists, so target-OCCUPIED behaviour is not trained.

## Training (LEARN-02-02)

- Steps: 48 / 48 planned (1 epoch, batch 1).
- Device: cuda:0 (NVIDIA GeForce RTX 4090), QLoRA {'load_in_4bit': True, 'bnb_4bit_quant_type': 'nf4', 'bnb_4bit_compute_dtype': 'bfloat16', 'bnb_4bit_use_double_quant': True}.
- Trainable parameters: 14,548,992 (LoRA). Base model: 9.79B parameters (measured on bf16 load); 4-bit quantization keeps the base frozen.
- LoRA: r=8, alpha=16, dropout=0.05.
- Optimizer: AdamW, lr=0.0002, warmup=4 steps, clip=1.0.
- Loss: first=1.109375, last=0.000013, min=0.000006; curve in `training_log.jsonl`.
- Validation loss: 0.00026280350155300565.
- Train duration: 132s; wall=222s; peak RSS=21.7 GB; peak GPU=10.85 GB.
- Base model unchanged: True (sha256 of config, index and all safetensors before/after).
- Adapter: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/artifacts/learning/models/taichu-occupancy-lora-r1/qlora-gpu/adapter`; adapter_model sha256 `30c1fe92c96142e0da205a363302b757843288922659388f223482d94c7329d4`.

## Independent evaluation

Same image, prompt and greedy generation for both arms. The adapter was reloaded from disk into a fresh base model; the original arm temporarily disables the adapter.

Generation used the closed-think prompt (`enable_thinking=False`) on GPU1 with the same 4-bit base. The production service enables thinking and strips the reasoning text; the answer format is the same, but this is a deliberate generation-budget deviation and is applied identically to both arms.

| Arm | Target acc | False OCCUPIED | Identity acc | Adjacent acc | Schema valid |
|---|---:|---:|---:|---:|---:|
| base | 58.1% | 41.9% | 77.4% | 78.6% | 100.0% |
| lora | 83.9% | 16.1% | 83.9% | 78.6% | 100.0% |

Per-role:

| Role | Arm | n | Target acc | False OCCUPIED | Identity acc | Schema valid |
|---|---|---:|---:|---:|---:|---:|
| cross_scene_test | base | 12 | 58.3% | 41.7% | 58.3% | 100.0% |
| cross_scene_test | lora | 12 | 58.3% | 41.7% | 58.3% | 100.0% |
| same_scene_test | base | 10 | 30.0% | 70.0% | 80.0% | 100.0% |
| same_scene_test | lora | 10 | 100.0% | 0.0% | 100.0% | 100.0% |
| validation | base | 9 | 88.9% | 11.1% | 100.0% | 100.0% |
| validation | lora | 9 | 100.0% | 0.0% | 100.0% | 100.0% |

Per physical scene:

| Physical scene | Arm | n | Target acc | False OCCUPIED | Schema valid |
|---|---|---:|---:|---:|---:|
| w5_no_static_actor | base | 6 | 66.7% | 33.3% | 100.0% |
| w5_no_static_actor | lora | 6 | 66.7% | 33.3% | 100.0% |
| w6_bay03_charger_static | base | 6 | 50.0% | 50.0% | 100.0% |
| w6_bay03_charger_static | lora | 6 | 50.0% | 50.0% | 100.0% |
| w7_bay11_charger_static | base | 19 | 57.9% | 42.1% | 100.0% |
| w7_bay11_charger_static | lora | 19 | 100.0% | 0.0% | 100.0% |

Target confusion (base): `{'gt=VACANT|pred=OCCUPIED': 13, 'gt=VACANT|pred=VACANT': 18}`  
Target confusion (LoRA): `{'gt=VACANT|pred=OCCUPIED': 5, 'gt=VACANT|pred=VACANT': 26}`

Per-sample comparison: improved=8, regressed=0, unchanged=23.

Adapter reload check: loaded from disk into a fresh 4-bit base model; `loaded=True`, sha256 `30c1fe92c96142e0da205a363302b757843288922659388f223482d94c7329d4`. Evaluation peak GPU=9.591 GB.

UNKNOWN precision/recall are undefined: the R1 holdout has no target-GT UNKNOWN rows. Evidence-sufficiency accuracy is not computed for binding prompts; REAL-03 is reported as a diagnostic below.

## REAL-03 diagnostic

| Arm | Samples | Target acc | False OCCUPIED | Schema valid |
|---|---:|---:|---:|---:|
| base | 3 | 0.0% | 66.7% | 100.0% |
| lora | 3 | 66.7% | 33.3% | 100.0% |

REAL-03 GT is VACANT for all three frames while the historical model answered OCCUPIED; the critical-hull input region is known to overlap the adjacent Charger. This is a diagnostic, not a training row.

## Interpretation

- Training is real: 48 LoRA updates on GPU1, loss moved from 1.109375 to 0.000013; validation loss 0.00026280350155300565.
- Same-scene test improved substantially, but the cross-scene w6/w5 holdout was unchanged. This is evidence of same-scene fitting, not cross-physical-scene generalisation.
- The cross-scene holdout was never used for training, hyperparameter selection or early stopping.
- 48 same-scene training rows and 12 cross-scene rows cannot establish generalisation; the small sample counts carry wide uncertainty.
- The R1 adapter has no target-OCCUPIED training signal; OCCUPIED behaviour change must not be presented as trained capability.

## Artifacts

- Training summary: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/artifacts/learning/models/taichu-occupancy-lora-r1/qlora-gpu/training_summary.json`
- Training log: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/artifacts/learning/models/taichu-occupancy-lora-r1/qlora-gpu/training_log.jsonl`
- Adapter: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/artifacts/learning/models/taichu-occupancy-lora-r1/qlora-gpu/adapter`
- Evaluation: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/docs/learning/learn-02-occupancy-sft-r1/evaluation`
- R1 manifest: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/docs/learning/learn-02-occupancy-sft-r1/r1_manifest.json`
