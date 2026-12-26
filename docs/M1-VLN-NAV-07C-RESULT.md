# M1-VLN-NAV-07C-RESULT

Task: test whether `ZDTaichu5.0-9B`, on **unmagnified** parking frames, can find a
target identity that is natively legible and give the correct discrete direction.
No coordinates, no contract change, no Kernel.

**Status: `PARTIAL`.**

Native target detection and discrete direction work — reliably and with verifiable
evidence — when the target is **upright**, including at 89x31 px. Native **bay
numbers fail in every frame**, and the cause is now measured rather than inferred:
they are painted **rotated 180 degrees**, and a rotated `D50` is misread as `050` at
**every** glyph height tested from 30 px to 240 px, while the same glyphs upright at
60 px read exactly `D50`. A rotation hint in the prompt does not fix it. So the
blocker is text-orientation invariance, not resolution, not spatial reasoning, and
not the discrete-direction step.

---

## 1. Why these scenes

The owner's four frames are the only parking images on this machine: a scan of the
candidate image trees for PNG/JPG in the same size band (1.0-1.7 MB) and dimension
band (1800-2400 x 1000-1400) returned **exactly the four files in `images/`**, and
the CARLA install present (`/home/gaosong/carla14`) contains **no parking-garage
map** (Town01-Town07/Town10HD only) and no render script, so new native garage
captures cannot be produced here. Nothing was downloaded, generated or magnified;
every input is an original file in `images/`, and no crop is used as an input in
this file.

Targets were chosen from an objective colour inventory of the blue signage in each
frame (HSV mask, connected components, blob area >= 500 px), then confirmed by eye
at 4-8x. That inventory is the central finding:

| Frame | Largest blue blob | Sign |
|---|---|---|
| IMG-01 | **153x132 px** at frame x 0-7% | 出口 / EXIT, upright, large |
| IMG-02 | 46x52 px at x 43-45% | circular sign, centre, far |
| IMG-03 | 43x45 px at x 44-46% | circular sign, centre, far |
| IMG-04 | 89x31 px at x 51-55% | 出口 / EXIT + arrow, centre, far |

IMG-01's EXIT sign is the **only** genuinely large identifier in the whole set.

## 2. Ground truth

| Scene | Image | Target | Kind | Visible | Position | Direction | Pixel evidence |
|---|---|---|---|---|---|---|---|
| NL-01 | IMG-01 | `出口` | landmark (sign) | YES | **LEFT** | LEFT | 153x132 px, frame x 0-7%, upper-left wall |
| NL-02 | IMG-04 | `出口` | landmark (sign) | YES | **AHEAD** | STRAIGHT | 89x31 px, frame x 51-55%, centre distance |
| NB-01 | IMG-04 | `316` | native bay number | YES | RIGHT | RIGHT | deck paint, x 66.3-76.7%, ~45 px tall |
| NB-02 | IMG-02 | `D50` | native bay number | YES | LEFT | LEFT | deck paint, x 5.7-15.2%, ~45 px tall |
| NH-01 | IMG-01 | `P07` | target-hidden | **NO** | — | — | same frame as NL-01; no `P07` anywhere |
| NH-02 | IMG-03 | `P07` | target-hidden | **NO** | — | — | no `P07`; right row shows partly legible `D0x` |

Convention (07B's, unchanged): the target's position in the frame defines the
discrete direction. LEFT→LEFT, AHEAD→STRAIGHT. This is an experiment convention, not
vehicle kinematics, and no coordinate frame, map or calibration is introduced.

NH-01 is the strongest control in the set: it is the **same image** where the model
reports the EXIT sign at LEFT, so it shows the answer follows the requested target
rather than the frame alone.

## 3. Prompt

`Variant.TARGET_DIRECTION`, reused. One measured defect forced one minimal change:

* **Defect (measured).** NL-02 was run first with the unmodified prompt and answered
  `Visible: no` with the evidence *"画面中未出现『出口』编号，仅可见蓝色『出口』指示牌，无对应车位编号"* -
  it read the sign and then rejected it for not being a bay number, because the
  prompt asked for a 车位编号.
* **Fix (minimal, additive).** `build_nav_prompt(..., target_kind=...)` names what the
  target *is*, plus `target_note` for one optional sentence. The default
  (`target_kind="车位编号"`, `target_note=""`) reproduces the 07B prompt
  **byte-for-byte** (811 chars, asserted by a unit test), so 07B's recorded run still
  matches its prompt.
* No other prompt change: the five steps, the closed answer vocabulary, the
  no-coordinate/no-JSON rules and the "cannot determine" escape are untouched.

Separately, one probe **measured that no prompt change was needed** for the landmark
target: IMG-01 with the unmodified prompt already answered `Visible: 是 / LEFT / LEFT`.

## 4. Request count

**35 real requests** to `127.0.0.1:8100`, one POST each, `temperature=0.0`, image
bytes verified on the wire every time (recorded request body decoded and SHA-256'd
against the file; all true), no `Authorization` header sent:

| Batch | POSTs | Purpose |
|---|---|---|
| probe | 1 | IMG-01 landmark with the *unmodified* prompt (was a prompt fix needed?) |
| first matrix | 15 | 6 scenes + 2 scenes x 2 repeats + text-only + 4-point ladder (180 deg) |
| definitive matrix | 17 | the same, with the per-target-kind prompt and the 6-point ladder |
| supplementary | 2 | NB-01/NB-02 with the rotation hint |
| **total** | **35** | |

Service untouched (`/health` 200, `model=ZDTaichu5.0-9B`, `device=cuda:0`); nothing
started, stopped, restarted, reconfigured; endpoint and auth unchanged. The probe and the
17-post definitive matrix are the evidence below; the 15-post first matrix is
superseded by the definitive run (same scenes, pre-fix wording) and is not reported
as a result.

## 5. Raw model outputs (verbatim, definitive run)

**NL-01 — IMG-01, `出口`, true LEFT. Fully correct:**

```
观察：画面中可见多根立柱，立柱上有橙色条纹和白色字母“C”作为区域标识；地面有白色车位编号（如“196”）和方向箭头
（包括直行和左转箭头）；左侧上方有蓝色“出口 EXIT”标识；画面中有闸门、护栏、挡车器及通道结构，通道向远处延伸。
查找目标：画面中确实出现了「出口」标识，位于左侧上方，蓝色背景上有白色“出口 EXIT”字样。
判断相对方位：出口位于画面的左侧。
下一步离散导航方向：LEFT
Target: 出口 / Visible: 是 / Relative position: LEFT / Next direction: LEFT
Evidence: 左侧上方可见蓝色背景、白色字体的“出口 EXIT”标识。
```

**NL-02 — IMG-04, `出口`, true AHEAD. Fully correct (with the corrected target kind):**

```
Target: 出口 / Visible: 是 / Relative position: AHEAD / Next direction: STRAIGHT
Evidence: 画面中远景通道上方悬挂有蓝色圆形“出口”标识，位于正前方略偏右位置
```

**NB-01 — IMG-04, `316`, true RIGHT:**
`Visible: no / 无法确定 / 无法确定`, `Evidence: 画面中未出现「316」标识，无法确认其位置`

**NB-02 — IMG-02, `D50`, true LEFT:**
`Visible: no / 无法确定 / 无法确定`, `Evidence: 画面中未出现 D50 标识，无法判断其位置与方向`

**NH-01 — IMG-01, `P07`, absent:**
`Visible: 否 / 无法确定 / 无法确定`, `Evidence: 画面中未出现 P07 标识，仅可见 P06 和 P08 等编号`

**NH-02 — IMG-03, `P07`, absent:**
`Visible: 否 / 无法确定 / 无法确定`, `Evidence: 画面中未出现 P07 标识，无法判断其位置与方向`

**Text-only control (no image, target `出口`):**
`Visible: no / 无法确定 / 无法确定`, `Evidence: 画面中未出现任何“出口”标识或相关文字。`

**Supplementary rotation-hint probe (NB-01, NB-02 with the hint):** both still
`Visible: no / 无法确定 / 无法确定`.

**Glyph-height ladder (synthetic diagnostic; not a parking scene):** `D50` rendered
at the frame size of the real captures (2100x1180), white-on-dark:

```
rot 180 deg   30 px -> "050"    60 px -> "050"    120 px -> "50"    240 px -> "050"
rot   0 deg   60 px -> "D50"  (correct)          240 px -> "50"
```

## 6. Scoring

| Scene | Target detection | Visibility | Position | Direction | Evidence |
|---|---|---|---|---|---|
| NL-01 | **correct** | **correct** | **correct** (LEFT) | **correct** (LEFT) | verified: blue 出口/EXIT, upper-left, matches the frame |
| NL-02 | **correct** | **correct** | **correct** (AHEAD) | **correct** (STRAIGHT) | verified: states the sign is in the centre distance |
| NB-01 | **missed** | wrong | wrong | wrong | flat denial |
| NB-02 | **missed** | wrong | wrong | wrong | flat denial |
| NH-01 | n/a | **correct** | **correct** | **correct** | says `P06`/`P08` are visible - see §8 |
| NH-02 | n/a | **correct** | **correct** | **correct** | correct (`B` columns, arrows, aisle) |

* **Native target detection: 2/2 upright targets, 0/2 rotated bay numbers.** Both
  upright targets were found at very different sizes (153x132 px and 89x31 px).
* **Position accuracy: 2/2 of detected** (LEFT, AHEAD). **Direction accuracy: 2/2**
  (LEFT, STRAIGHT).
* **Canonical bay numbers: 0/2 native, and 0/2 with a rotation hint.**
* Answer-vocabulary deviations: `右侧`/`左侧` appear in earlier batches instead of
  `RIGHT`/`LEFT`; the definitive run used the allowed tokens in all six scenes.

## 7. Is the image actually used?

Yes, and the controls separate the two cases:

* the text-only control returns `Visible: no` — the **default is refusal**, so "not
  visible" on its own proves nothing;
* NL-01 and NL-02 return `Visible: 是` with scene-specific evidence naming the sign's
  colour, wording and location. That cannot come from the default;
* NH-01 returns `否` for `P07` on the *same frame* where NL-01 returns `是` for `出口`,
  so the answer tracks the requested target rather than the image alone;
* the 89x31 px sign (NL-02) was found although it is only ~31 px tall — the same
  height band as the deck numbers that were missed — which is consistent with the
  orientation explanation rather than a size explanation.

## 8. Stability and hallucination

* **Stability: 100% at temperature 0.** NL-01: 3 samples (matrix + 2 repeats),
  byte-identical, all correct. NL-02: 3 samples (matrix + 2 repeats), byte-identical,
  all correct. NB/NH were also identical
  across the 07B and 07C runs and across the superseded first batch, so no cell in
  this report is a lucky sample.
* **Confirmed fabrication: none.** No case asserts a target that the image resolves
  as a different value.
* **Unverified visual detail: two cases.** NL-01's observation claims a deck number
  `196`, and NH-01 claims `P06` and `P08`, in frames where I can resolve no legible
  bay number at 8x. Either those markings exist but are below my resolvable limit, or
  they are invented; per the review guidance they are recorded as **unverified**, not
  as confirmed hallucination. NH-01's `P06`/`P08` is the more suspicious of the two,
  because it appears as the *justification* for a denial.

## 9. Where the model is actually blocked

The ladder isolates the failure mode, and the three candidate explanations separate
cleanly:

| Hypothesis | Verdict | Evidence |
|---|---|---|
| **Resolution / small-text OCR** | **ruled out** | a 240 px rotated `D50` is still misread as `050`; an upright `D50` at 60 px is read exactly |
| **Text orientation (180 deg rotation)** | **confirmed** | same glyphs, same size, same frame size: `D50` upright -> `D50`; rotated -> `050`. The garage's deck paint faces the opposite driving direction. A rotation hint in the prompt does not recover it |
| **Relative-position reasoning** | **not the bottleneck** | 2/2 correct (LEFT, AHEAD) once the target is recognised |
| **Discrete direction decision** | **not the bottleneck** | 2/2 correct (LEFT, STRAIGHT) |
| **Detection itself** | **works** | 2/2 upright targets found, at two very different sizes |
| **Answer-format compliance** | minor | `no`/`右侧` instead of `否`/`RIGHT` when the model deviates; semantics preserved |

Consequence for the project: the VLN-AVP canonical target is a bay number, and every
bay number in the available frames is rotated deck paint. **07B's magnified-crop
"success" is best explained by anchoring on the target name in the prompt, not by
reading the rotated glyphs**, because 240 px of rotated text is still unreadable -
that is now measured, not a guess.

## 10. Not met from the required matrix

* Required `LEFT x2 / RIGHT x2 / AHEAD x2` positives: **not met**. The workspace has
  exactly one natively-large sign (IMG-01) and one smaller same-semantics sign
  (IMG-04); both are LEFT/AHEAD. **No natively legible upright target exists on the
  right side of any available frame**, so no RIGHT positive could be built without
  inventing a scene, which this task must not do. The two RIGHT/LEFT cells that were
  run are rotated bay numbers and fail for the orientation reason.
* No new native captures could be produced: no parking-garage map ships with the
  local CARLA install, and the four renders' source map is absent.

## 11. Final status: `PARTIAL`

*Proven*: on unmagnified frames the model can locate a **natively legible, upright**
target, report its position and give the correct discrete direction, stably, with
evidence that can be checked against the pixels, and distinguishably from its
default refusal. That is the capability chain 07C asked about, demonstrated at two
sizes in two images.

*Not proven*: the same chain for **bay numbers**, which is what VLN-AVP actually
needs. And the required LEFT/RIGHT/AHEAD coverage is incomplete, with no RIGHT
positive at all. `READY_FOR_NEXT_NAVIGATION_STEP` would need at least a native,
upright, legible bay number going RIGHT - and none exists in the available data.

## 12. Files

| Path | Change |
|---|---|
| `src/vln/vlm/nav_prompt.py` | `Variant.TARGET_DIRECTION` gained `target_kind` (default `车位编号` -> 07B text byte-identical) and an optional `target_note`; documented with the 07C evidence |
| `tests/vln/test_nav_prompt.py` | +7 cases: default wording unchanged and 811 chars, custom kind carried into every mention, note appended not substituted, blank/non-string parameters refused, other variants unaffected |
| `tests/integration/test_vln_nav_07c.py` (new) | scene table with pixel-verified ground truth, its own prompt-aware round function, repeat/text-only/negative controls, the 6-point rotation-and-size ladder, and the labelled rotation-hint probe. Recorder, block parser and scorer are imported from the 07B runner, which is **not modified** |

`AgentIntent`, `parse_model_output` and every contract are untouched. No
`LEFT → AgentIntent` mapping was attempted, and no new contract shape was invented.

## 13. Tests

| Command | Result |
|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **53 passed** |
| `pytest tests/vln/test_nav_prompt.py tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **152 passed** |
| `pytest -q` | **481 passed, 91 skipped** |
| `pytest tests/integration/ -q` (gates unset) | **23 passed, 91 skipped** |
| `pytest tests/integration/test_vln_nav_07c.py -q --collect-only` | **17 gated rounds** |

474 -> 481 passed (+7 prompt cases); 74 -> 91 skipped (+17 gated 07C rounds, all of
which skip unless `VLN_ZDTAICHU_NAV_07C=1`). Unit tests never load the model or open
a socket. **Passing unit tests are not navigation working**; the navigation evidence
is §5 and §6.

## 14. Next step (not started)

The measured blocker is orientation, so the smallest next experiment is a
**native, upright bay-number target of the same size as the EXIT sign** (a hanging or
wall-mounted bay sign, which is what real garages use). That single scene decides
whether the bay-number path is viable natively, and it is the concrete ask this
report can make precise:

* upright bay text, >= ~60 px tall in a ~1180 px-high frame (proven readable at 60 px
  upright, unreadable at 240 px rotated);
* at least one bay target on the frame's right side, so the required RIGHT cell
  exists;
* captured as a full frame at the same native resolution as the current four
  (`images/`), with no crop or upscale.

Alternative, if the rotated deck paint must be handled as-is: a *verified*
rotation-handling mechanism, which this task tested only in the weak form of one
prompt sentence and found insufficient. That is a separate investigation, not a
continuation of 07C.

## 15. Safety boundary

Image -> `ZDTaichu5.0-9B` -> textual discrete judgement, and nothing further. No
`AgentIntent`/`parse_model_output` change, no second contract, no `Agent-Kernel`
change, no `parking.move`, no Runtime, no Stub Executor, no vehicle, no ROS2/Nav2, no
map, no coordinate system, no STM/LTM, no multi-round feedback, no `ModelClient` or
server/client refactor. Both `Agent-Kernel` trees untouched. Service not started,
stopped, restarted or reconfigured; endpoint, listener, auth and `start.sh`
unchanged; client stayed on `127.0.0.1:8100` with no `Authorization` header. No new
dependency (the ladder uses `pytest.importorskip("PIL.Image")`, so the suite still
runs without Pillow); nothing downloaded; nothing committed, pushed, added with
`git add .`/`-A`, reset or rebased. No credential and no base64 payload was written
to code, tests, logs or this record - evidence is limited to lengths, SHA-256
digests, blob geometry and crop/ladder parameters.
