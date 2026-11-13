# M1-VLN-CARLA-CAP-07B-01-EXEC — Result

Date: 2026-10-30
Scope: connect the CAP-07A bound parking target to the existing real CARLA
multi-round runtime, stop at the target bay's safe approach area, and preserve
target identity. **No parking manoeuvre was executed.** The acceptance target is
the approach area, not the bay interior.

## 1. Verdict

**PASS — target approach only.**

The authorized `w4 -> park_entry` run completed three real model rounds, three
independently arbitrated route segments and three Kernel-authorized
`parking.move` executions. The vehicle stopped at:

- final real pose `(-3.894, -17.177)`, yaw `-86.352°`, speed `0.000 m/s`;
- distance to `park_entry` `0.573 m`, heading error `5.180°`;
- collisions `0`;
- target identity `task_id=cap07b-01`, `target_id=bay03`, `bay_id=bay03`,
  `slot_node_id=park_slot`, `approach_node_id=park_entry` in every round and in
  STM;
- independent `target_approach_verdict.ok = true`, reasons `[]`;
- all acceptance checks true; `status=PASS`, `task_status=goal_reached`;
- Kernel transactions `3`, each `authorized=true`, `handler_finished=true`,
  `status=completed`, `reason=executed`;
- no parking verdict, no parking arc, no recovery, no obstacle injection.

The successful run used `--max-new-tokens 4096`. This is the **only** changed
model-request parameter; it was explicitly authorized after the 1800-token run
returned a blank answer. `temperature=0`, `enable-thinking=true`, the model
weights, the arbitration, the safety precheck and the Kernel authorization were
not changed.

## 2. What was implemented

- `src/vln/carla/target_approach.py`
  - `park_slot -> park_entry`, `bay11_slot -> bay11_turn`: existing parking-graph
    predecessors, not new waypoints, model output or preset turns.
  - `evaluate_target_approach`: independent verdict over the real final pose
    (`GoalEvaluation`), bound `bay_id`/`slot_node_id`, `target_id` stability,
    collision count and final Kernel execution status. It never claims parking.
- `scripts/carla_vln_navigate.py`
  - `--target-approach-only`: resolves the goal to the bound bay's approach node,
    keeps the binding-artifact gate, and skips the parking arc and parking
    verdict.
  - `--task-id` / `--target-id`: task/target identity is recorded; `target-id`
    must equal the bound `bay_id`.
  - Every round records `target_identity`; STM records the bound binding at task
    start and keeps it unchanged.
  - New `TaskStatus.TARGET_APPROACH_NOT_CONFIRMED` plus
    `target_approach_verdict_confirmed` and `target_approach_kernel_executed`
    checks make a failed approach non-PASS.
  - The model still chooses each route edge; no LEFT/RIGHT/STRAIGHT sequence is
    preset in code. The AgentIntent target is built from the selected graph node
    coordinate, never from a model-generated world coordinate.
- Tests: `tests/vln/test_target_approach.py` (6) and the existing binding/round
  tests. Full suite: **1223 passed, 3 skipped, 2 failed**; both failures are the
  pre-existing `images/` file-count assertions (4 expected, 12 present) and are
  unrelated to this task.

Dry-run with the real CAP-07A A artifact:

```
task_id=cap07b-01 target_id=bay03 bay_id=bay03 slot_node_id=park_slot
goal_node=park_entry
planned_route=[w4,w5,w6,w7,w8,park_entry]
```

## 3. Attempt history (disclosed)

All attempts used the CAP-07A A artifact (`bound bay03 / park_slot`) and the
same binding gate. No CARLA or model restart occurred.

### 3.1 w4, 1800 tokens — BLOCKED before motion

HTTP 200 but `assistant_content` was empty; 1800 completion tokens were
consumed by `reasoning_content` (6197 chars, cut mid-thought). Parser:
`VisualDecisionParseError: model response is blank`. No arbitration, no
execution, 0 Kernel transactions; final pose was the w4 spawn, 10.76 m from
`park_entry`, heading error 74.006°. Evidence:
`docs/evidence/cap07b-01/`.

### 3.2 w6, 1800 tokens — BLOCKED before motion

The first invocation needed `--start-previous-node w5` (w6 has `w5` and
`bypass_r1` predecessors); that setup attempt made no model call and spawned no
vehicle (`setup_failure_missing_start_previous.log`). The rerun answered:

```
Target: B1
Identified as: 无法确定
Visible: 否
Relative position: 无法确定
Next direction: 无法确定
Evidence: 画面中未清晰显示 B1 标识，仅可见 B 标识。
```

The existing verifier refused with `TargetNotVisibleError`. No arbitration,
execution or Kernel transaction; final pose was the w6 spawn, 7.916 m from
`park_entry`, heading error 42.112°. Evidence:
`docs/evidence/cap07b-01-w6/`.

### 3.3 w4, 4096 tokens (authorized) — PASS

Command:

```bash
python scripts/carla_vln_navigate.py \
  --scenario carpark_parking \
  --start-node w4 \
  --target-binding-json docs/evidence/cap07a/A/binding.json \
  --parking-instruction "请将车辆停入左侧靠近出口的空闲车位" \
  --target-approach-only \
  --task-id cap07b-01 \
  --task-label M1-VLN-CARLA-CAP-07B-01 \
  --run-prefix cap07b-01-w4-4096 \
  --instruction "请将车辆停入左侧靠近出口的空闲车位。本次只需安全接近目标车位，不要进入车位泊车。" \
  --output-dir docs/evidence/cap07b-01-w4-4096 \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --recover-after-safety-stop --max-recovery-attempts 1 \
  --max-new-tokens 4096
```

Setup: CARLA `UndergroundCarPark`, 0 pre-existing actors, Kernel host
executable, binding `bound bay03 / park_slot`, approach `park_entry`, route
`w4,w5,w6,w7,w8,park_entry`. The three rounds are:

| Round | Real frame | Model answer (verbatim) | Arbitration | Execution | Kernel | Post state |
|---|---|---|---|---|---|---|
| 1 | `round_01_frame_10754191.png` | `Target: B1` / `Identified as: B1` / `Visible: 是` / `Relative position: RIGHT` / `Next direction: RIGHT` / `Evidence: The identifier B1 is clearly visible on the wall to the right of the vehicle.` | `w4->w5`, RIGHT, -17.169° | target `w6`, moved 2.858 m, success | `carla-02-r01-req-10754193`, completed | `(-5.597,-9.639)`, yaw `-42.956°` |
| 2 | `round_02_frame_10754284.png` | same fields; evidence "…on the concrete pillar to the right of the vehicle." | `w6->w7`, RIGHT, -20.479° | target `w8`, moved 4.118 m, success | `carla-02-r02-req-10754286`, completed | `(-4.168,-13.501)`, yaw `-72.381°` |
| 3 | `round_03_frame_10754392.png` | same fields; evidence "…on the concrete pillar to the right of the vehicle." | `w8->park_entry`, RIGHT, -19.151° | target `park_entry`, moved 3.686 m, success | `carla-02-r03-req-10754394`, completed | `(-3.894,-17.177)`, yaw `-86.352°` |

Model usage: prompt/completion tokens `1963/1458`, `2623/908`, `2587/719`;
generation times `75.68 s`, `47.55 s`, `37.52 s`. Each request carried the real
frame (`image_sha256_matches_frame=true`); every round produced a new frame and
the next round's pre-state matched the previous post-state.

Kernel transactions:

| Request | Authorized | Handler | Status | Target | Selected edge | Moved |
|---|---|---|---|---|---|---|
| `carla-02-r01-req-10754193` | true | started/finished | completed | `w6` | `w4->w5` | 2.858 m |
| `carla-02-r02-req-10754286` | true | started/finished | completed | `w8` | `w6->w7` | 4.118 m |
| `carla-02-r03-req-10754394` | true | started/finished | completed | `park_entry` | `w8->park_entry` | 3.686 m |

Final independent checks:

- goal evaluation: `goal_reached`, distance `0.573 m`, heading error `5.180°`,
  speed `0.000 m/s`, stopped;
- `target_approach_verdict`: `ok=true`, `task_id=cap07b-01`, `target_id=bay03`,
  `bay_id=bay03`, `slot_node_id=park_slot`, `approach_node_id=park_entry`,
  reasons `[]`;
- collision events `[]`; `parking_verdict=None`; no parking arc; no recovery;
  no obstacles;
- all `checks` true, including `kernel_host_executed_every_moving_segment`,
  `kernel_bridge_authorized_every_execution`, `kernel_motion_matches_post_state`,
  `target_approach_verdict_confirmed`, `target_approach_kernel_executed`,
  `settings_restored`, `cleanup_no_leftovers`;
- final clean-up: 0 leftover actors, settings restored. The log contains one
  fail-soft destroy warning (actor 641); it did not leave an actor.

The vehicle is at the aisle approach point, not inside bay03 (final x `-3.894`
versus bay centre x `-9.5`). No parking completion is claimed.

## 4. Verified vs not verified

Verified:

- CAP-07A was the only target source; `task_id`, `target_id`, `bay_id`,
  `slot_node_id` and the approach node stayed constant across all rounds and
  STM; no rebinding occurred;
- the bound slot mapped to the existing approach node, the route was
  `w4->w5->w6->w7->w8->park_entry`, and the parking arc was not entered;
- three real Taichu decisions were parsed and independently arbitrated; the
  AgentIntent target came from the selected graph node, not from model
  coordinates;
- three real Kernel-authorized executions completed and their post-state matched
  the next round's pre-state;
- the final stop was checked independently against the real CARLA pose, target
  identity, collision count and Kernel status;
- zero collisions; clean session and restored settings.

Not verified / limitations:

- **Not parking.** The run stops at `park_entry`; entering bay03 remains a
  future task.
- The parking graph is a single corridor. At each decision point only one
  reachable edge led to `park_entry` (at w6 the `bypass_r1` branch was rejected
  as unreachable), so all three model answers were RIGHT. This is a property of
  the validated route, not a preset action sequence; no LEFT/STRAIGHT branch
  toward the target existed to discriminate.
- Target invalidation during motion was not triggered; CAP-07A exercised that
  gate with its own runs.
- Recovery, obstacle injection and post-stop final photo were not exercised. The
  final position is taken from the real CARLA state, not from a photo.
- This is an approach result, not production safety certification.

## 5. Evidence

- `docs/evidence/cap07b-01-w4-4096/result.json` — full run, rounds, arbitration,
  Kernel responses, final pose, approach verdict, checks, STM;
- `docs/evidence/cap07b-01-w4-4096/round_01_frame_10754191.png`,
  `round_02_frame_10754284.png`, `round_03_frame_10754392.png` — per-round real
  frames;
- `docs/evidence/cap07b-01-w4-4096/kernel_bridge_transactions.jsonl` — three
  transactions;
- `docs/evidence/cap07b-01-w4-4096/run.log`;
- previous blocked attempts: `docs/evidence/cap07b-01/` and
  `docs/evidence/cap07b-01-w6/`.
