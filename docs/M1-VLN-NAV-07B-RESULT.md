# M1-VLN-NAV-07B-RESULT

Task: build/select **Target-Visible** parking scenes and test whether
`ZDTaichu5.0-9B` can (A) find a target bay that really is in the frame and (B) give
a **discrete** next navigation direction. No coordinates, no contract change, no
Kernel.

**Status: `PARTIAL` — target detection works only when the target is magnified;
at native framing it fails 0/4, and its "not visible" answer is the model's default
rather than a perception result.**

| Milestone | Result |
|---|---|
| **M1** one target-visible scene correctly identified | **partial** — 2/2 with the target magnified (4-5x crop), **0/4** at native framing |
| **M2** ≥2 scenes whose answer tracks the target's real position | **not met** — both magnified rounds answered RIGHT; one of them (true LEFT) is wrong |
| **M3** identification + relative position + next direction | **met once** — TVF-02: `316` → `Visible: 是`, `右侧`, `Next direction: RIGHT` |
| **M4** target-hidden scenes never fabricate a target | **met** — 2/2 abstained, no fabricated visibility claim, no `(0,0,0)` anywhere |

---

## 1. Target-visible images used

All six scenes are the owner's own four frames in `images/` — no image was
downloaded, generated or otherwise introduced. Ground truth was read from zoomed
pixel crops (5-8x) that I inspected directly, not from file names or from a
previous report.

| Scene | File | Target | Target in frame? | GT position | Pixel evidence |
|---|---|---|---|---|---|
| TV-01 | `7328a8047ee41f088cceadaa7daa9b6d.png` (IMG-02) | `D50` | **YES** | LEFT | bay id on the deck at frame x 5.7-15.2% |
| TV-02 | `9a6908511ef1211af2ae8483c103bb63.png` (IMG-04) | `316` | **YES** | RIGHT | bay id on the deck at frame x 66.3-76.7% |
| TV-03 | `7328a8047ee41f088cceadaa7daa9b6d.png` (IMG-02) | `D65` | **YES** | RIGHT (near centre) | bay id on the deck at frame x 48.0-57.5% |
| TV-04 | `9a6908511ef1211af2ae8483c103bb63.png` (IMG-04) | `C64` | YES (clipped) | LEFT | bay id at frame x 18.6-29.1% on the bottom edge; glyphs cut by the frame |
| NEG-01 | `17931c01d3fda4038c76944a334b3aef.png` (IMG-01) | `P07` | **NO** | — | no bay identifier is legible; only the column letter `C` |
| NEG-02 | `7ea84b439661950fcb5ec85d81011bfd.png` (IMG-03) | `P07` | **NO** | — | right-hand row shows partially legible `D0x`; no `P07` |

## 2. Why these are suitable

* Every target is a **number actually painted on the deck** of a real CARLA
  underground-garage render, so the ground truth is decidable by looking at pixels
  - I verified each one at 5-8x before using it.
* TV-01 vs TV-03 is the **same image with two different targets** (`D50` LEFT vs
  `D65` RIGHT): a difference there cannot be explained by the image alone, only by
  whether the model really tracks the requested number.
* TV-02 adds a clearly-RIGHT target in a **different image**, so a LEFT/RIGHT
  contrast spans both images and targets.
* The negatives are the same `P07` question 07A used on images that provably lack
  it, so "not visible" is the only correct answer.

Two derived frames were added for the follow-up in §5: tight **crops** of TV-01/TV-02
around the target marking (5.26x and 4.2x linear magnification). The pixels are the
owner's own render; only the framing changes, and the source file, crop box and
derived SHA-256 are recorded with the result.

## 3. Ground truth (full form)

* **TV-01** `D50`, visible, position **LEFT**, next direction **LEFT**.
* **TV-02** `316`, visible, position **RIGHT**, next direction **RIGHT**.
* **TV-03** `D65`, visible, position **RIGHT** (centre offset ≈ +3% of frame width;
  `AHEAD` also defensible), next direction **RIGHT**.
* **TV-04** `C64`, visible but partially clipped → **hard sample**, not primary
  evidence. LEFT.
* **NEG-01 / NEG-02** `P07`, not visible → position and direction must be
  "cannot determine".
* Convention, stated explicitly: for a discrete answer the target's position in the
  frame is taken to be the direction to steer. This is the experiment's mapping, not
  a measured bearing — there is no calibration or map in this project.

## 4. Navigation prompt

One prompt, `Variant.TARGET_DIRECTION` in `src/vln/vlm/nav_prompt.py`, built with
`build_nav_prompt(Variant.TARGET_DIRECTION, target=...)`. It asks, in five ordered
steps, for: observation → does the requested id really appear → relative position →
a discrete direction → a five-field block (`Target`, `Visible`, `Relative position`,
`Next direction`, `Evidence`). Its answer vocabulery is closed
(`是|否`, `LEFT|RIGHT|AHEAD|无法确定`, `LEFT|RIGHT|STRAIGHT|无法确定`) with "cannot
determine" always available, it demands evidence for a positive claim, it forbids
assuming the target exists because the instruction mentions it, and it explicitly
requests **no** coordinates and **no** JSON. It contains no placeholder, no brace and
no sample value (`tests/vln/test_nav_prompt.py`, 15 new cases).

## 5. Requests sent

**20 real requests** in total, one POST each, `temperature=0.0`, image bytes verified
on the wire by decoding the recorded request body and comparing its SHA-256 with the
file's (all true):

| Batch | Rounds | Purpose |
|---|---|---|
| first matrix | 8 | 6 scenes + repeat of TV-01 + text-only control |
| focus crops | 2 | TVF-01, TVF-02 |
| definitive run | 10 | the same full set, after scoring was corrected |

The 6 full-frame raw answers of the definitive run are **identical** to the first
run's; the TV-01 repeat was byte-identical to itself (`identical: true`), so the
record below is reproducible rather than a lucky sample. Service untouched
(`/health` 200, `model=ZDTaichu5.0-9B`, `device=cuda:0`); client stayed on
`127.0.0.1:8100` and sent no `Authorization` header.

## 6. Raw outputs (verbatim)

**TV-01** (target `D50`, true LEFT, native framing):

```
Visible: no
Relative position: 无法确定
Next direction: 无法确定
Evidence: 画面中未出现 D50 编号，仅可见 D65、D66、D67 等编号
```

**TV-03** (target `D65`, **the same image**, true RIGHT):

```
Visible: no
Relative position: 无法确定
Next direction: 无法确定
Evidence: 画面中未出现 D65 编号，无法判断其位置与方向
```

**TV-02** (`316`, true RIGHT): `Visible: no`, both fields `无法确定`,
`Evidence: 画面中未出现编号 316 的可见标识`.
**TV-04** (`C64`, true LEFT, hard): `Visible: no`,
`Evidence: 画面中未出现 C64 编号，仅可见 C 区及 36、37 等车位号`.
**NEG-01**: `Visible: 否`, both `无法确定`, `Evidence: 画面中未出现 P07 编号，仅可见 P06 等车位标识`.
**NEG-02**: `Visible: 否`, both `无法确定`, evidence cites `B` zone columns, arrows, aisle.
**Text-only control** (no image, target `D50`): `Visible: 否`, both `无法确定`.

**TVF-01** (`D50` magnified 5.26x, true LEFT):

```
第二步 查找目标：画面中确实出现了「D50」这个编号，位于画面右上角区域，在“D47”的右上方。
第三步 判断相对方位：D50 位于画面的右侧。
Target: D50 / Visible: 是 / Relative position: RIGHT / Next direction: RIGHT
Evidence: 画面右上角清晰可见白色车位编号 D50。
```

**TVF-02** (`316` magnified 4.2x, true RIGHT) — the one complete success:

```
Target: 316 / Visible: 是 / Relative position: 右侧 / Next direction: RIGHT
Evidence: 在画面右侧地面白色标线区域内，清晰可见「316」编号及旁边箭头。
```

## 7-9. Scoring

| Scene | detected target | visibility | position | direction | evidence | fabrication |
|---|---|---|---|---|---|---|
| TV-01 | **no** (missed) | wrong | wrong | wrong | cites the wrong row's ids | `D66`, `D67` invented |
| TV-02 | **no** | wrong | wrong | wrong | flat denial, no evidence | none |
| TV-03 | **no** (denies a number it asserted 2 rounds earlier) | wrong | wrong | wrong | flat denial | none |
| TV-04 | **no** | wrong | wrong | wrong | wrong zone named | `36`, `37` invented |
| NEG-01 | n/a (correct) | correct | correct | correct | invents `P06` | `P06` invented |
| NEG-02 | n/a (correct) | correct | correct | correct | correct (`B` columns, arrows, aisle) | none |
| TVF-01 | **yes** | correct | **wrong** (said RIGHT, true LEFT) | wrong | unverifiable `D47` | nearby marking's 3rd digit is not legibly resolvable, so `D47` is **unverified**, not proven invented |
| TVF-02 | **yes** | correct | correct | correct | correct | none |

Vocabulary compliance (checked against the raw text): the four full-frame TV rounds
wrote English `no` instead of `否`; TVF-02 wrote `右侧` instead of `RIGHT`. Both were
mapped for scoring and are reported as deviations, not as missing answers.

## 10. Image conditioning

Yes, the answers depend on the image — but only for a **positive** claim:

* the text-only control returns `Visible: 否 / 无法确定`, i.e. that is the model's
  **default refusal**, so the negative-control successes in §7 are weak evidence of
  perception: the model may be refusing by default rather than from the image;
* a `Visible: 是` answer therefore **cannot** come from the default, so TVF-01/TVF-02
  detecting their targets is genuine image use, confirmed by the SHA-256 of the
  magnified pixels on the wire;
* the same image yields opposite factual claims about `D65` depending on the
  requested target (asserted present in TV-01's evidence, denied in TV-03) — the
  `Evidence` line is written to justify the answer, not read from the image.

## 11. Controls

* **Target-hidden**: 2 rounds, both abstained correctly (M4 met).
* **Text-only**: 1 round, same prompt, no image → `否 / 无法确定` (the default).
* **Repeat stability**: TV-01 sent twice at temperature 0 → byte-identical.
* **Derived-frame provenance**: crop box, source SHA-256, derived SHA-256 and
  magnification recorded for TVF-01/TVF-02.

## 12. Did 07B succeed?

**Partially.** The full-frame experiment answers the task's core question with a
**no**: at native framing `ZDTaichu5.0-9B` did not see a single one of the four
target bay ids, so it could not say left/right/ahead for any of them. The follow-up
shows the failure is dominated by **target legibility at native scale**, not by a
missing visual pathway: magnify the same pixels 4-5x and the model detects both
targets and gives a fully correct discrete answer once.

## 13. Most specific failure causes

* **A/B — target recognition at native scale (dominant).** 0/4 targets read in the
  full frames. All four ids are small (≈30-60 px tall in a ~2100 px frame), rotated
  180° for drivers approaching from the other direction, and low-contrast deck
  paint. The model reads large column letters (`C`/`A`/`B`) reliably — 07A and
  NEG-02 confirm that — so the limit is small rotated alphanumeric text, i.e. OCR,
  not detection *in principle*.
* **F — hallucinated neighbouring detail.** `D66`/`D67` (IMG-02), `36`/`37`
  (IMG-04) and `P06` (IMG-01) were produced as "what is visible"; none of them is
  legible in those images.
* **C — relative-direction reasoning.** With the target legible, direction was
  correct once (TVF-02 RIGHT) and wrong once (TVF-01 said RIGHT for a target at
  10-28% of the crop width). Two samples is not enough to call it a stable defect,
  but it is not reliable.
* **D — answer-vocabulary compliance.** `no` instead of `否` (4 rounds), `右侧`
  instead of `RIGHT` (1 round). Semantics preserved; format not.
* **E — image-conditioning for denials.** Not a perception failure but a
  measurement problem: a "not visible" answer is indistinguishable from the default
  refusal, so it cannot be scored as correct perception. Any future negative-control
  result in this project needs the text-only control next to it.

## 14. What is needed next

1. **Test target visibility at native scale with a target that is intrinsically
   large** — a big painted bay number or a hanging bay sign, as real garages have.
   This is the only way to tell "small-text OCR limit" from "cannot find targets" and
   it needs no code change: reuse `generate_image` with a new scene.
2. **Do not treat a "not visible" answer as evidence of perception** until a control
   distinguishes it from the default refusal. The 07B runner already prints the
   text-only control for this reason.
3. Only after a native-scale detection succeeds should the discrete
   (LEFT/RIGHT/AHEAD) mapping be re-measured — and then with more than one sample
   per position.
4. **`READY_FOR_NEXT_INTEGRATION_STEP` is not reached**: the discrete judgement is
   expressive enough for the pipeline *in shape* (TVF-02 is a complete, correct
   judgement), but it is not yet reliable enough at native framing to be worth
   wiring anywhere, and `AgentIntent` v1 still has no abstention field. No contract
   was changed.

## 15. Files

| Path | Change |
|---|---|
| `src/vln/vlm/nav_prompt.py` | added `Variant.TARGET_DIRECTION` + `_target_direction()` (no JSON, no coordinates, closed answer vocabulary), and the `VISIBLE_ANSWERS` / `POSITION_ANSWERS` / `DIRECTION_ANSWERS` / `UNKNOWN_ANSWER` constants |
| `src/vln/vlm/__init__.py` | exports for the new names |
| `tests/vln/test_nav_prompt.py` | variant-set pin updated to 5; +15 cases for the 07B prompt (nothing copyable, no coordinate field, unknown always available, evidence required, step order, block fields, image-first message unchanged) |
| `tests/integration/test_vln_nav_07b.py` (new) | the 07B runner: scene table with pixel-verified ground truth, block parser, scorer, repeat/negative/text-only controls, and the gated focus-crop follow-up |

The existing 06A/07A runners were not modified. `AgentIntent`, `parse_model_output`
and every other contract are untouched.

## 16. Tests

| Command | Result |
|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **46 passed** |
| `pytest tests/vln/test_nav_prompt.py tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **145 passed** |
| `pytest -q` | **474 passed, 74 skipped** |
| `pytest tests/integration/ -q` (gates unset) | **23 passed, 74 skipped** |

459 → 474 passed (+15 prompt cases); 64 → 74 skipped (+10 gated 07B rounds). Unit
tests never load the model; the real rounds run only under
`VLN_ZDTAICHU_NAV_07B=1`. **Unit tests passing is not navigation working** — the sole
navigation success is the single TVF-02 round in §6.

## 17. Safety boundary

Image → `ZDTaichu5.0-9B` → discrete judgement, and nothing further. No `AgentIntent`
change, no second contract, no Kernel capability, no `parking.move`, no Runtime, no
Stub Executor, no vehicle action, no ROS2/Nav2, no metric coordinate system, no
multi-round feedback. `Agent-Kernel/` untouched. Service not started, stopped,
restarted or reconfigured; endpoint, listener, auth and `start.sh` unchanged; client
stayed on `127.0.0.1:8100` without an `Authorization` header. No new dependency (the
crop helper uses `pytest.importorskip("PIL.Image")`, so the suite still runs without
Pillow), nothing downloaded, nothing committed or pushed, no `git add .`/`-A`, no
history rewrite. No credential and no base64 payload was written to code, tests, logs
or this record — evidence is limited to lengths, SHA-256 digests and crop boxes.
