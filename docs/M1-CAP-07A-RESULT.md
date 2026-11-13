# M1-VLN-CAP-07A — VLM Parking-Target Binding Result

Date: 2026-10-30
Scope: natural-language parking-target understanding, scene-entity binding, and
the hand-off to the existing navigation runtime. **No parking execution was
performed in this task.** Recognition is reported separately from parking.

## 1. What was built

| Module | Responsibility |
|---|---|
| `src/vln/nav/parking_request.py` | Deterministic parser for a Chinese parking instruction: vacancy, left/right/ahead, exit landmark. Refuses contradictions, unsupported targets, and any instruction that names a bay id. |
| `src/vln/carla/parking_entities.py` | Known bay registry (bay03/bay11) and a stdlib pin-hole projection of the measured polygons into the real camera frame. Assigns temporary letters A/B near-to-far; classifies side from the real ego heading. No model numbers, no coordinates. |
| `src/vln/carla/image_annotate.py` | Pure-Python overlay on the real RGB frame (CARLA venv has no Pillow/numpy): light tint, 3-px outline, filled letter badge. Neutral cyan/amber palette, not red/green. |
| `src/vln/vlm/binding_prompt.py` | Closed-vocabulary prompt: per-candidate `空闲/占用/无法确定` plus one `Selected` letter. No bay id, no coordinate, no ground truth. |
| `src/vln/nav/target_binding.py` | Strict parser, entity mapping (`letter -> bay_id -> slot_node_id`), and the status machine `bound / ambiguous / temporarily_not_visible / invalidated / unverified / refused`. Unknown occupancy is never vacant; a second valid candidate makes the result ambiguous even if the model chose one; a bound identity is never silently rebound. |
| `src/vln/stm.py` | `NavigationTaskMemory.record_target_binding` carries the scene identity and status across rounds; no second memory framework. |
| `src/vln/nav/binding_runtime.py` + `scripts/carla_vln_navigate.py` | The runner refuses every non-`bound` artifact before planning/Host contact, and derives `--goal-node` from the bound slot (`park_slot`/`bay11_slot`). `--binding-dry-run` validates without spawning or executing. |
| `scripts/carla_vln_bind_target.py` | Real capture + overlay + real model call + parse + binding + evidence, usable standalone or from the experiment orchestrator. |
| `scripts/carla_cap07a_experiments.py` | Runs A-D on one live CARLA session with real frames, real parked vehicles, and saved evidence. |

Binding pose: ego at w6 `(-5.1, -9.9, 6.65)`, yaw `-75°`; front camera offset
`(2.4, 0, 1.6)`, pitch `-12°`, yaw `-40°`, FOV `110°`, 1280x720. Both bay
polygons are fully inside the frame at this pose. The projection module was
regression-checked against CARLA's own `get_forward_vector`/`get_right_vector`
projection and matches the real corners exactly (test fixture in
`tests/vln/test_parking_entities.py`).

Instruction used in all four cases:

> 请将车辆停入左侧靠近出口的空闲车位

The exit landmark is parsed but explicitly marked unverified (no calibrated exit
anchor exists in this project); it is never used to break a tie. Side and
vacancy are the hard filters.

Model: ZDTaichu5.0-9B, `temperature=0`, `enable_thinking=false`,
`max_new_tokens=512`, timeout 300 s. Each round is one request and one attempt.
The final A-D runs made 7 model calls (A 1, B 1, C 2, D 3). The two aborted D
setup attempts made 4 additional real calls (2 each) before failing at the
parked-car spawn; attempt 1's round JSON is preserved and attempt 2's files are
listed in §4.

## 2. Results

Consolidated evidence: `docs/evidence/cap07a/SUMMARY.json` and `SUMMARY.md`.
Per-case evidence: `docs/evidence/cap07a/<case>/` (raw frame, overlay, round
JSON with prompt + verbatim model text + parse result + binding, `case.json`,
`binding.json`, `stm` context).

| Case | Scene truth | Required | Result | Verdict |
|---|---|---|---|---|
| A | bay11 occupied (real car), bay03 vacant | unique vacant target | `bound bay03 / park_slot`, model `A: 占用 / B: 空闲 / Selected: B` | **PASS** |
| B | both bays vacant | ambiguity, refuse | `bound bay11`; model called the empty bay03 `占用` | **FAIL** |
| C | bay11 occupied, bay03 vacant → look away → look back | bound → temporarily not visible → bound same bay | `bound bay03 → temporarily_not_visible bay03 → bound bay03` | **PASS** |
| D | bay11 occupied, bay03 vacant → pose/lens + letters swapped → bay03 really occupied | bound → bound same bay → invalidated | `bound bay03 → invalidated bay03 → invalidated bay03`; model occupancy flipped after the letters were swapped | **FAIL** (identity behaved; intended status sequence did not) |

Overall: **PARTIAL** — A and C pass; B and D are blocked by real model
occupancy errors, not by a status-machine bug.

### A. Unique target — PASS

Round 0, w6, letters near-to-far: A=bay11 (real car), B=bay03 (empty). Model:

```
A: 占用
B: 空闲
Selected: B
```

System: one visible vacant candidate on the requested side (B=bay03), model
selected B → `bound`, `bay_id=bay03`, `slot_node_id=park_slot`. Overlay
`docs/evidence/cap07a/A/round_00_overlay_10753148.png` visibly contains the real
light-grey vehicle inside candidate A. Recognition 2/2 correct. Duration 3.38 s.

### B. Ambiguous candidates — FAIL

Both bays are genuinely empty (real scene, no parked actor). Model:

```
A: 空闲
B: 占用
Selected: A
```

It reported the empty far bay B as occupied, so the system's hard filter left
one candidate (A=bay11) and bound it. The ambiguity path was therefore not
exercised by the real model in this round. Recognition 1/2 (bay11 correct,
bay03 wrong). The overlay (`B/round_00_overlay_10753236.png`) shows both regions
empty; the far region contains a structural pillar and yellow barriers. The
resulting artifact is `bound` and would be accepted by the runner — this is the
main limitation of trusting a single-frame model occupancy observation.

### C. Temporarily not visible — PASS

Round 0 binds bay03 exactly as in A. Round 1 teleports the ego to w4 and looks
away (no known bay in frame; no model request). System: prior bay03 is preserved,
status `temporarily_not_visible`. Round 2 returns to w6 and re-observes the same
scene; model again selects B=bay03; status returns to `bound bay03` with the same
identity. No rebinding occurs. Recognition 4/4 across the two observed rounds.

### D. Multi-round identity / invalidation — FAIL (identity preserved)

Round 0 at w6 binds bay03 (label B). Round 1 moves to `(-5.1, -10.5)`, yaw
`-78°`, FOV `130°`, and reverses the letter order (A=bay03, B=bay11). Model:

```
A: 占用
B: 空闲
Selected: B
```

i.e. it still called the empty bay03 occupied and the really occupied bay11
vacant. Because the prior identity is bay03 and the new observation says
bay03 is occupied, the system correctly moved to `invalidated` and did not
rebind. Round 2 spawns a real car in bay03; the target remained `invalidated`
(no silent revival). Every round carries `bay_id=bay03`, so identity never
drifted; the failure is the model's occupancy/region association after the
letters swapped, not a system rebinding. Recognition 3/6 across three rounds.

A wider-lens pose was chosen to keep both bays fully visible after moving closer.
The same model behavior reproduced in the aborted first D attempt (see §4), so
this is not a one-off.

## 3. Runner integration evidence

Dry runs against the real artifacts (`--binding-dry-run`, no spawn, no Host):

| Artifact | Result |
|---|---|
| A `bound bay03` | accepted, `goal_node=park_slot`, route `w4,w5,w6,w7,w8,park_entry,park_slot` |
| B `bound bay11` | accepted, `goal_node=bay11_slot` (this is the risk exposed by B) |
| C `bound bay03` | accepted, `goal_node=park_slot` |
| D `invalidated bay03` | exit 2: `refusing to execute: binding status 'invalidated'` |

The gate is implemented in `main()` before `run(args)`, so a refused binding
never builds an intent, spawns the ego, or contacts the Kernel host.

## 4. D setup attempts (disclosed)

`bay03`'s exact centre collides with static geometry and the ceiling there is
lower than above bay11. The first D attempt ran two rounds and then failed to
spawn the parked car at the centre (`D_attempt1_setup_failure/`, statuses
`bound`, `invalidated`). The second attempt failed at the same spawn; its round
JSON was superseded by the final attempt and its raw/overlay frames are kept in
`D_attempt2_setup_failure/`. The final attempt places the parked car at a valid
point inside the same bay polygon and a lower spawn height. All three attempts
are kept; none is hidden.

## 5. Recognition accuracy vs parking

No parking intent was executed. Across the 14 candidate observations offered to
the model: 10 correct, 4 wrong, 0 unknown. All 4 errors are on the far bay03
(`B` one, `D` three). This is the evidence for the project rule that
recognition accuracy must not be presented as parking success or safety
certification.

System-side guarantees that did hold in the real runs:

- candidates came only from measured scene polygons, never from the instruction;
- the model returned only letters and closed-vocabulary occupancy values;
- the chosen letter was mapped to a real `bay_id`/`slot_node_id`;
- `temporarily_not_visible` preserved identity and did not rebind;
- `invalidated` refused execution (runner dry-run);
- no non-bound artifact reached route execution.

System-side guarantee that did **not** hold because it cannot be checked from one
RGB frame: the model's occupancy claim. B is the concrete counter-example.

## 6. Tests

New unit tests (no CARLA/model):

- `tests/vln/test_parking_request.py` (20)
- `tests/vln/test_parking_entities.py` (9; includes the real-camera projection regression)
- `tests/vln/test_image_annotate.py` (9)
- `tests/vln/test_target_binding.py` (35)
- `tests/vln/test_binding_runtime.py` (9)
- STM binding tests appended to `tests/vln/test_stm.py`

Full suite: **1217 passed, 3 skipped, 2 failed**. The two failures are
pre-existing and unrelated: `test_image_input.py::test_existing_repository_image_summary`
and `test_server_client.py::test_the_four_repository_images_are_all_loadable`
assert exactly 4 files in `images/`, while the working tree currently contains
12. No test in this task depends on those files.

## 7. Limits and next steps

1. Single-view occupancy is the weak link. The next step is per-candidate crops
   or two-frame consensus, and/or a prompt that explicitly excludes pillars,
   barriers and wheel stops. Do not silently retry a case to obtain a pass.
2. The far bay polygon contains a structural pillar at this viewpoint. A better
   binding pose or a polygon that excludes the pillar would reduce false
   `占用`; the model's letter/region association also flipped when the letters
   were reversed, which suggests scoring per-region rather than per-letter.
3. The system can only refuse on unverifiable occupancy; it cannot prove
   vacancy from one RGB frame. B shows a `bound` artifact can rest on a false
   occupancy observation. This is not production safety certification.
4. Parking execution was not run and was not authorized here. A `bound`
   artifact only proves the target gate; it does not prove a parking manoeuvre.

## 8. Evidence index

- `docs/evidence/cap07a/SUMMARY.json` — consolidated A-D status and recognition
- `docs/evidence/cap07a/SUMMARY.md` — one-page table
- `docs/evidence/cap07a/A|B|C|D/round_XX.json` — prompt, verbatim model text, parse, candidates, camera/ego pose, binding
- `docs/evidence/cap07a/A|B|C|D/round_XX_raw_*.png` — real sensor frame
- `docs/evidence/cap07a/A|B|C|D/round_XX_overlay_*.png` — real frame with candidate regions/letters
- `docs/evidence/cap07a/<case>/case.json` — case verdict, scene truth, STM context
- `docs/evidence/cap07a/<case>/binding.json` — artifact consumed by the runner
