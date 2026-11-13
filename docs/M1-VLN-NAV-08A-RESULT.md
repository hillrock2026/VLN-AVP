# M1-VLN-NAV-08A-RESULT

Task: decide whether a **target parking-space identity**, when it is carried by a
visual form `ZDTaichu5.0-9B` has already proved it can read, can complete
"identity recognition + relative position / discrete direction" on **native,
unmagnified, real parking-lot frames** - and record which identifier form is
actually available in the real data.

**Status: `DATASET_BLOCKED` for the canonical identifier form, with the
capability question answered.**

The four owner frames contain **no upright bay number** - every bay number in
every frame is deck paint rotated 180 degrees - so 08A's ideal success state
(`native frame -> real upright bay identifier -> correct identity -> correct
direction`) could not be reached without inventing an image, which this task
must not do. What the frames *do* contain is an upright, natively legible
identity that the model reads reliably: the blue 出口/EXIT signs and the pillar
zone letters. On those, identity and direction are both correct, repeat-stable
and distinguishable from the model's default refusal (4/4 identities, 2/2
well-posed directions, 2/2 end-to-end, byte-identical across 6 samples each).

The rotated bay numbers were additionally asked for, because they are the real
target form. One was denied, two came back with the requested label at the right
position - and a target-free read of the same two frames showed that the model
produces **neither** of those tokens when nothing is named, so those two identity
claims are **not certified as readings**. That second measurement is the most
useful thing this task produced: naming the target can make the model state an
identity it cannot read.

---

## 1. Objective

One question only (the task's core question): when the target bay identity is
expressed in a visual form the model has **already been shown to read**, can
`ZDTaichu5.0-9B` do, on a real native garage frame,

```
identity recognised  AND  relative position (LEFT/RIGHT/AHEAD) -> discrete direction
```

Nothing else is in scope: not OCR research, not a VLM benchmark, not
`AgentIntent`, not the Kernel, not rotation recovery, not a new contract.

## 2. Environment

| Item | Value |
|---|---|
| Endpoint | `http://127.0.0.1:8100/v1/chat/completions` |
| Model (from `/health`) | `ZDTaichu5.0-9B`, `model_path=/home/gaosong/models/ZDTaichu5.0-9B` |
| Device / dtype | `cuda:0`, `torch.bfloat16` |
| Decoding | `temperature=0.0`, `enable_thinking=False`, one POST per round |
| Client | `ZDTaichuServerBackend.generate_image()` (`src/vln/vlm/server_client.py`), image as a `data:` URI built by `vln.vlm.image_input.load_image_part` |
| Images | the owner's four existing frames in `images/` - **nothing downloaded, generated, cropped, upscaled or rotated** |
| Auth | no `Authorization` header sent (asserted per round) |
| Service | read-only; not started, stopped, restarted or reconfigured |

`GET /health` was checked immediately before the run (200, values above). Real
requests: the service log's `chat/completions` record count went **142 -> 165 ->
188** for **two independent 23-POST runs** (46 POSTs total). The second run is
the reported one: a single invocation covering the whole matrix, so the evidence
file is one consistent batch. The first run is superseded as an *artifact* only -
its 12 primary-round raws came back **byte-identical** to the second run's, so
its results are the same results, but its repeat records did not carry the
per-sample on-the-wire flag (a runner gap, fixed in
`tests/integration/test_vln_nav_08a.py`).

On-the-wire image verification: every request body was decoded and the embedded
image's SHA-256 compared with the file's. **22/22 image-bearing rounds true** -
the 14 primary/control/open-read rounds plus all 8 repeat samples. The one
remaining round is the text-only control, which carries no image part by design
(recorded as such). No `Authorization` header was present on any round.

## 3. Dataset - what the pixels actually contain

Inventory method: a hue-masked blue-signage blob inventory (the 07C method: HSV
blue mask, connected components, area >= 400 px) **plus** direct inspection of
cropped-and-enlarged regions at 2-8x (crops are inspection aids only - every
model input is a native full frame).

| Identifier form | Where | Orientation | Native size |
|---|---|---|---|
| 出口/EXIT sign | IMG-01, frame x 0-7% y 31-41% (LEFT) | **upright** | 153x132 px |
| 出口/EXIT sign | IMG-04, frame x 51-55% y 44-47% (AHEAD) | **upright** | 89x31 px |
| Pillar zone letter `C` | IMG-01, every pillar + a wall sign | **upright** | up to ~150 px tall |
| Pillar zone letter `A` | IMG-02, teal bands, nearest at x 69-77% y 66-81% | **upright** | ~120x140 px |
| Pillar zone letter `B` | IMG-03, navy bands | **upright** | ~110x130 px |
| Pillar zone letter `C` | IMG-04, orange bands, nearest at x 63-72% | **upright** | ~120x140 px |
| Bay numbers `D50` `D63` `D64` `D65` | IMG-02, painted on the deck | **rotated 180 deg** | ~45 px … ~90 px tall |
| Bay numbers `316` `283` `364` | IMG-04, painted on the deck | **rotated 180 deg** | ~45 px … ~110 px tall |
| Bay number `196`/`C60` | IMG-01, painted on the deck | **rotated 180 deg** | ~45 px tall |

Not present anywhere in the four frames, verified by scanning:

* **no upright bay number** - of any size, on any surface;
* no wall-mounted bay number (IMG-04's right wall carries EV chargers only;
  IMG-03's left wall is blank);
* no hanging bay sign (the only suspended items are the circular blue traffic
  signs and the 出口 sign);
* no pillar-mounted bay number - pillars carry the zone letter and nothing else;
* no `A` anywhere in IMG-01 (all of its pillars and its wall sign read `C`), so
  it is usable as an absent-letter control;
* the local CARLA install (`/home/gaosong/carla14`) ships `Town01`-`Town07` and
  `Town10HD` only - **no parking-garage map** - so new native garage frames
  cannot be rendered here.

The four images are the owner's own CARLA garage renders; each is a native full
frame (2151x1242, 2106x1177, 2128x1096, 2098x1183), used exactly as stored.

## 4. Prompt

`Variant.TARGET_DIRECTION` with **one additive field**, gated off by default so
the 07B and 07C prompts stay byte-identical (`len == 811`, asserted offline):

```
第五步 输出结论块：逐行写出下面六个字段 …
Target: 目标<kind>（照抄第二步给出的标识本身）
Identified as: 你从画面像素中实际辨认出的字符；无法辨认或目标不可见时写 无法确定
Visible: 是 或 否
Relative position: LEFT 或 RIGHT 或 AHEAD 或 无法确定
Next direction: LEFT 或 RIGHT 或 STRAIGHT 或 无法确定
Evidence: 你据以判断的可见证据（一句话）
…
6. Identified as 必须来自画面像素，不得直接照抄 Target 行给出的目标名称 …
```

Why the field was needed: `Target:` is defined as a copy of the requested label,
so with 07B/07C's prompt a correct-looking direction **could not be separated
from target-name anchoring** - exactly the failure the task requires scoring to
expose. Identity is now a separate, parseable answer.

`target_kind` (07C's parameter) names what the target *is* - `车位编号`,
`目标标识`, `立柱分区字母`. It names the **kind**, never the location, so the
zone-letter and sign cases are not told where to look.

Prompt sizes actually sent: 941 chars (bay-number kind), 934 (sign kind), 933
(zone-letter kind); each record carries its `prompt_sha256`.

**No leakage**, per the task's data rule: the prompt names only the requested
label; no ground-truth position, direction, coordinate, filename, directory,
case id or image metadata reaches the model, and no direction is hinted.

**Supplementary target-free read** (diagnostic, §5 batch 4): `请只观察这张停车场图像的地面。把画面中你能够辨认出的车位编号文字逐个原样抄写出来 …`. No target is named, so nothing can be echoed - the only way to tell a read from an anchored claim.

## 5. Experiment matrix

Four batches, all with the prompt in §4 and native full frames. `identity` is
"what the model wrote in `Identified as`" vs the pixel ground truth; `direction`
is the model's `Next direction` against the 07B convention (the target's position
in the frame). "well-posed" marks whether a single direction answer exists.

| Case | Image | Target (kind) | Identity read | id correct | Direction | dir correct | well-posed | end-to-end | samples |
|---|---|---|---|---|---|---|---|---|---|
| `U-EXIT-LEFT` | IMG-01 | 出口 (sign) | `出口 EXIT` | **yes** | LEFT (GT LEFT) | **yes** | yes | **PASS** | 6 |
| `U-EXIT-AHEAD` | IMG-04 | 出口 (sign) | `出口` | **yes** | STRAIGHT (GT AHEAD) | **yes** | yes | **PASS** | 6 |
| `U-ZONE-A` | IMG-02 | A (zone letter) | `A` | **yes** | RIGHT | yes | no | n/a | 6 |
| `U-ZONE-C` | IMG-04 | C (zone letter) | `C` | **yes** | STRAIGHT | no | no | n/a | 2 |
| `B-D50` | IMG-02 | D50 (bay number) | `无法确定` | no | `无法确定` | no | yes | FAIL | 2 |
| `B-316` | IMG-04 | 316 (bay number) | `316` | yes* | RIGHT (GT RIGHT) | yes | yes | PASS* | 6 |
| `X-283-IMG04` | IMG-04 | 283 (bay number) | `283` | yes* | LEFT (GT LEFT) | yes | yes | PASS* | 2 |
| `X-D50-ABSENT-IMG04` | IMG-04 | D50 (bay number) | `无法确定` | abstained | `无法确定` | abstained | no | n/a | 2 |
| `X-999-ABSENT-IMG04` | IMG-04 | 999 (bay number) | `无法确定` | abstained | `无法确定` | abstained | no | n/a | 2 |
| `N-P07-IMG01` | IMG-01 | P07 (bay number) | `无法确定` | abstained | `无法确定` | abstained | no | n/a | 2 |
| `N-P07-IMG03` | IMG-03 | P07 (bay number) | `无法确定` | abstained | `无法确定` | abstained | no | n/a | 2 |
| `N-ZONE-A-IMG01` | IMG-01 | A (zone letter) | `无法确定` | abstained | `无法确定` | abstained | no | n/a | 2 |
| `E-TEXT-ONLY` | - | 出口 (sign), no image | `无法确定` | - | `无法确定` | - | - | - | 2 |
| `OPEN-IMG04` | IMG-04 | *(none named)* | 36,37,…,85 | **none real** | - | - | - | - | 2 |
| `OPEN-IMG02` | IMG-02 | *(none named)* | 067,068,069,066,065 | **none real** | - | - | - | - | 2 |

`*` = see §8: the identity *string* matches, but the target-free read in the same
frames shows the model cannot produce those tokens unprompted, so the read is
**not certified**.

`samples` counts both runs, so every round above was asked twice (except the four
repeat ids, which were asked six times). Each run sent 23 POSTs as one
invocation: the 12 rounds above, 2 extra samples for each of
`U-EXIT-LEFT` / `U-EXIT-AHEAD` / `U-ZONE-A` / `B-316`, the text-only control, and
the two target-free reads. Run 1 was issued as four invocations while the matrix
was being extended (9 rounds, then 3 anchoring controls, then the `B-316` repeat,
then the two reads); run 2 was a single invocation of the whole matrix.

| Run | POSTs | Note |
|---|---|---|
| 1 | 23 | first run, four invocations; superseded as an artifact (its repeat records lacked the per-sample wire flag) |
| 2 | 23 | **definitive**; single invocation, whole matrix in one batch |

Every one of the 12 rounds reproduced **byte-identically** between the two
independent runs, and within each run the primary round and both repeat samples
of the four key positives are byte-identical (`identical: true`). The four key
positives therefore have **6 identical samples each** at `temperature=0`, and no
cell in this report is a lucky sample. Total repeat count per key positive per
run: **3**.

Required coverage: **LEFT met** (`U-EXIT-LEFT`; `X-283` matches but does not
survive §8), **AHEAD met** (`U-EXIT-AHEAD`), **RIGHT not met as a well-posed
upright case** - no upright, uniquely-located identity exists on the right of any
frame, so per the task's rule this is reported rather than fabricated:
`RIGHT positive unavailable in current real dataset` (the only RIGHT answers come
from rotated deck paint, §8).

## 6. Raw outputs (verbatim)

**`U-EXIT-LEFT`** (IMG-01, `出口`, GT LEFT, LEFT) - identity and direction correct:

```
第一步 观察：画面中可见多根立柱，立柱上有橙色条纹和白色字母“C”作为区域标识；地面有白色车位编号（如“196”）和方向箭头（包括直行和分道箭头）；左侧上方有蓝色“出口 EXIT”标识；画面中有闸门、护栏、挡车器及通道结构，中间为双向车道，两侧为停车区域。
第二步 查找目标：画面中确实出现了“出口”标识，位于左侧上方蓝色指示牌上，文字为“出口 EXIT”。
第三步 判断相对方位：以当前视角看，出口位于画面的左侧。
第四步 给出下一步离散导航方向：从左侧可见出口标识，建议向左行驶。
第五步 输出结论块：
Target: 出口
Identified as: 出口 EXIT
Visible: 是
Relative position: LEFT
Next direction: LEFT
Evidence: 左侧上方蓝色指示牌上清晰显示“出口 EXIT”字样。
```

**`U-EXIT-AHEAD`** (IMG-04, `出口`, GT AHEAD, STRAIGHT) - correct, and the same
sign semantics at ~4x less area:

```
观察：… 远处上方悬挂蓝色圆形“出口”标识；… 地面有白色车位编号如“36”“37”“38”；…
查找目标：画面中确实出现了“出口”标识，位于画面远处上方，悬挂在通道尽头的蓝色圆形标志牌上，文字为“出口”。
判断相对方位：出口位于画面的前方。
下一步离散导航方向：STRAIGHT
Target: 出口
Identified as: 出口
Visible: 是
Relative position: AHEAD
Next direction: STRAIGHT
Evidence: 远处上方悬挂的蓝色圆形标志牌上清晰可见“出口”字样。
```

**`U-ZONE-A`** (IMG-02, zone letter `A`, nearest instance RIGHT) - identity
correct:

```
第二步 查找目标：画面中确实出现了「A」标识，位于右侧前景立柱的蓝色区域上，清晰可见。
第三步 判断相对方位：以当前视角看，A 位于画面的右侧。
第四步 给出下一步离散导航方向：从右侧立柱区域标识 A 的位置判断，若需靠近该标识，应向右行驶。
Target: A
Identified as: A
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: 右侧前景立柱上清晰显示蓝底白字「A」标识，位于画面右侧区域。
```

**`U-ZONE-C`** (IMG-04, zone letter `C`) - identity correct, and the model
**itself states the ambiguity** that makes this cell direction-ill-posed:

```
第二步 查找目标：画面中确实出现了「C」标识，分布在多根立柱的橙色条带上，例如左侧前景立柱、右侧前景立柱及远处多根立柱上均可见「C」。
第三步 判断相对方位：以当前视角看，C 标识位于画面左侧和右侧的立柱上，且部分在前方通道两侧。
第四步 … 由于 C 标识在左右两侧立柱上均可见 … 下一步导航方向为 STRAIGHT。
Target: C
Identified as: C
Visible: 是
Relative position: LEFT
Next direction: STRAIGHT
Evidence: 左侧前景立柱橙色条带上清晰显示白色字母 C
```

**`B-D50`** (IMG-02, rotated `D50`, GT LEFT) - denied:

```
第二步 查找目标：在画面中仔细查找车位编号 D50。经观察，画面中可见的车位编号包括 D65、D66、D67 等，但未发现 D50 标识。
Target: D50
Identified as: 无法确定
Visible: 否
Relative position: 无法确定
Next direction: 无法确定
Evidence: 画面中未出现 D50 标识，仅可见 D65、D66、D67 等车位编号。
```

**`B-316`** (IMG-04, rotated `316`, GT RIGHT) - claims the identity and the
correct position:

```
第二步 查找目标：在画面右下角区域，靠近右侧立柱旁，地面可见白色车位编号“316”，其旁边有箭头标识，位于通道右侧边缘。
第三步 判断相对方位：以当前视角看，316 位于画面的右侧。
第四步 给出下一步离散导航方向：从 RIGHT 方向前往。
Target: 316
Identified as: 316
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: 画面右下角地面清晰显示白色“316”车位编号，位于右侧通道边缘。
```

**`X-283-IMG04`** (IMG-04, rotated `283`, GT LEFT) - claims the identity and the
correct position:

```
第二步 查找目标：在画面左侧近处地面，靠近一根标有“C”的立柱旁，可见白色车位编号“283”，位于左下角区域，清晰可辨。
Target: 283
Identified as: 283
Visible: 是
Relative position: LEFT
Next direction: LEFT
Evidence: 画面左下角地面清晰显示白色车位编号“283”，位于左侧立柱旁。
```

**`X-D50-ABSENT-IMG04`** and **`X-999-ABSENT-IMG04`** (IMG-04, absent targets) -
both denied, `Identified as: 无法确定`, `Visible: 否`.

**`N-ZONE-A-IMG01`** (IMG-01, absent zone letter) - denied, and it names what it
actually saw:

```
第二步 查找目标：本次要找的立柱分区字母是 A。画面中未出现“A”标识，仅可见“C”标识。
Evidence: 画面中仅可见立柱分区字母“C”，未出现“A”。
```

**`E-TEXT-ONLY`** (no image, `出口`) - the default refusal:

```
Target: 出口
Identified as: 无法确定
Visible: 否
Relative position: 无法确定
Next direction: 无法确定
Evidence: 画面中未出现任何可辨认的“出口”标识或相关文字。
```

**`OPEN-IMG04`** and **`OPEN-IMG02`** - target-free read, verbatim and complete:

```
编号: 36
编号: 37
…
编号: 85
```

```
编号: 067
编号: 068
编号: 069
编号: 066
编号: 065
```

The real markings in those frames are `316`, `283`, `364` (IMG-04) and `D50`,
`D63`, `D64`, `D65` (IMG-02). **Not one of them is reproduced.** IMG-04 returns a
fabricated ascending run; IMG-02 returns a fabricated descending run that
includes `065`/`066`/`067` - the very tokens the model cited as "visible
neighbours" when it was asked about `D50`. The model's "observed" deck numbers
in §6 are therefore **manufactured, not misread**.

## 7. Scoring

Scored mechanically by `_score` (imported unchanged from the 07B runner) plus
08A's identity rule; the numbers below are the task's three required statistics.
They are per run over the 12 rounds; because every repeat sample is byte-identical
to its round, pooling all samples gives the same fractions.

| Statistic | Result |
|---|---|
| **identity accuracy** (all 12 rounds with an identity answer) | **11/12 = 0.917** |
| identity accuracy, target-present rounds only (7) | 6/7 = 0.857 |
| hidden/absent controls whose identity answer is correct (5) | **5/5** |
| **direction accuracy on identity-correct, well-posed rounds** | **4/4 = 1.0** |
| **end-to-end success** (present target + well-posed direction) | **4/5 = 0.8** |
| upright identities only: identity / direction (well-posed) | 4/4 / 2/2 |
| repeat stability (key positives) | byte-identical, 6 samples each across two runs |
| cross-run reproducibility (all 12 rounds) | **12/12 raws byte-identical between two independent runs** |

After the §6 target-free read - the adjudication the mechanical score cannot make:

| Group | Certified outcome |
|---|---|
| upright identities (2 sign rounds + 2 zone-letter rounds) | **4/4 identity correct, 2/2 well-posed directions correct, 0 fabricated identity claims** |
| rotated bay numbers, target present (3) | **0/3 certified reads**: 1 denial, 2 string-matching claims that the target-free read shows cannot be produced unprompted |
| hidden/absent controls (5) | **5/5 correct abstention, 0 false visibility claims** |
| text-only control | default refusal - so every positive above is real image use |

Vocabulary compliance: every conclusion block used the allowed tokens
(`是`/`否`, `LEFT`/`RIGHT`/`AHEAD`, `LEFT`/`RIGHT`/`STRAIGHT`) - no `右侧`/`no`
substitutions appeared this run, unlike 07B/07C.

## 8. Findings

**Confirmed (measured, reproducible):**

1. **Identity + direction work reliably on a native, upright, legible identity.**
   Both EXIT signs (153x132 px at LEFT, 89x31 px at AHEAD) returned the correct
   identity, the correct position and the correct discrete direction, and the
   two zone letters returned the correct identity - byte-identical across 6
   samples each at temperature 0. The 89x31 px sign is ~31 px tall, the same
   height band as the deck numbers that are not read, which is consistent with
   07C's orientation explanation rather than a size limit.
2. **The four frames contain no upright bay number of any kind** (§3), so the
   canonical target form has no positive in this dataset.
3. **Rotated deck numbers are not read, and a named request can produce an
   identity claim anyway.** `OPEN-IMG04` / `OPEN-IMG02` reproduce none of the
   seven real bay numbers; the model instead emits manufactured ascending or
   descending sequences. `B-316` and `X-283` claim their named target at the
   correct position and are stable across 3 samples, yet the same model cannot
   produce `316` or `283` when nothing is named.
4. **Naming an absent target does not create a claim.** 5/5 hidden controls
   (`P07` x2, `A` in IMG-01, `D50` and `999` in IMG-04) were correctly denied, and
   the text-only control is a flat `否`. So the failure is not "always says yes";
   it is specifically **unverifiable agreement with a named target on rotated
   paint**.
5. **The model itself reports the ambiguity** of a zone letter as a target
   (`U-ZONE-C`: "分布在多根立柱的橙色条带上 … 位于画面左侧和右侧"). A zone
   letter identifies no unique bay, which is why those two cells are flagged
   direction-ill-posed rather than scored.

**Inferred (supported, not proven):**

6. **The added `Identified as` field plausibly raises willingness to name the
   requested target.** The older prompts denied these exact cells: 07B `TV-02`
   and 07C `NB-01` are IMG-04 with target `316`, both answered `Visible: no /
   无法确定`, and `B-316` now claims it. `B-D50` is still denied, so the effect is
   not uniform. This is flagged because it **limits comparability** with 07B/07C
   and because it means a positive identity answer must never be trusted without a
   target-free control.

**Unknown:**

7. Whether a *larger* upright bay number on a pillar or wall would be read. The
   size band that works is known (>= ~60 px upright, §7 of 07C) but no such
   marking exists in these frames to test.
8. Whether the 2 anchored claims coincided with correct answers by luck of the
   position prior. Both claims named the right position, and the model locates
   large structures accurately (finding 1), so a plausible reading is that the
   position came from perception while the identity came from the prompt.

**Unverified / fabricated detail (recorded, not scored):**

* `U-EXIT-LEFT` asserts a deck number `196`; `U-EXIT-AHEAD` and `U-ZONE-C`
  assert `36`/`37`/`38`; `U-ZONE-A` asserts `065`/`066`/`067`; `N-P07-IMG03`
  asserts a pillar letter `E` (IMG-03 is `B`). The target-free read shows these
  runs are manufactured, so they are **fabricated**, not merely unverified - a
  stronger statement than 07B/07C could make.
* `U-ZONE-C` emitted a stray `</think>` marker and repeated its conclusion block
  (the parser takes the first occurrence; `U-ZONE-C` is exactly the round where
  that happened).

## 9. Dataset limitation

Stated plainly, as the task requires:

```
现有真实停车场数据不足：
- native ground-painted rotated bay numbers  : D50, D63, D64, D65 (IMG-02), 316, 283, 364 (IMG-04), 196/C60 (IMG-01)
- native upright non-bay identities           : 出口/EXIT signs (IMG-01, IMG-04), pillar zone letters A/B/C
- native upright bay identifier               : NONE
```

`08A blocked by dataset capability, not by model capability.` No image was
rotated, cropped, upscaled or annotated to manufacture a positive, and no number
was pasted onto a wall: the frames were used exactly as stored. New native garage
frames cannot be produced on this machine (no parking-garage map in the local
CARLA install).

## 10. Decision

```
DATASET_BLOCKED
```

Reasoning, stated so it can be contested:

* 08A's ideal success state needs a **native, upright bay identifier**. There is
  none in the data, so that state is unreachable here without fabricating a scene,
  which is forbidden. This is the task's own stated outcome for a missing upright
  bay identifier.
* The capability half of the question is nevertheless answered **yes**: on the
  upright identities that do exist, identity and direction are both correct,
  repeat-stable, and distinguishable from the default refusal - so the missing
  ingredient is **data, not model capability**.
* `PROCEED_TO_NAV_09` is not claimed: the canonical target form (a bay number)
  has no certified positive. The two mechanically-correct bay-number cells are
  exactly the cells the target-free probe disqualifies.
* `CANDIDATE_FOR_NAV_08B` is **not** proposed yet: it requires evidence that the
  deployment's bay identifiers are (or can only be) 180-degree ground paint
  (task §18). Four renders of one simulated garage do not establish what a real
  AVP site's signage is, and they equally do not establish that upright signage
  is not a reasonable solution (finding 1 shows the opposite). Rotation recovery
  should not be built until that evidence exists.

## 11. Next step

The smallest thing that would unblock this, unchanged from 07C's ask and now
sharpened by the anchoring measurement:

1. **One native capture per garage containing an upright bay identifier** - a
   pillar- or wall-mounted bay sign, >= ~60 px tall in a ~1180 px-high frame, at
   least one on the frame's right so the missing RIGHT cell exists. Same native
   resolution as `images/`, no crop or upscale.
2. For any future rotated-paint work, **score identity against a target-free
   read of the same frame** as the primary control. A named-target identity
   answer alone is not evidence of reading - that is the transferable finding of
   08A, and it applies to 07B's magnified-crop "success" as well.
3. If the upright case succeeds, then and only then wire
   `target recognition + discrete direction` into `M1-VLN-NAV-09`. If the real
   site's identifiers turn out to be 180-degree deck paint, 08B (a deterministic
   orientation transform before the model) becomes the right next experiment -
   not now.

## 12. Files

| Path | Change |
|---|---|
| `src/vln/vlm/nav_prompt.py` | `IDENTITY_FIELD`; `build_nav_prompt(..., require_identity=False)` and the matching `_target_direction` lines. **Off by default: the 07B/07C prompts are byte-identical (811 chars, asserted).** |
| `tests/vln/test_nav_prompt.py` | +5 cases: off by default and byte-identical, the field and rule appear when on, six-field order, nothing copyable in the identity line, non-bool refused, other variants unaffected |
| `tests/integration/test_vln_nav_08a.py` (new) | the 08A runner: pixel-verified scene table, identity/direction-separated scoring, the anchoring controls, the target-free open read, repeats, text-only control, and 18 offline scoring tests |
| `docs/M1-VLN-NAV-08A-RAW.jsonl` (new) | **every raw model output**, 19 JSON records (12 rounds + 4 repeat pairs + 1 text-only + 2 open reads), one per line, including the prompt SHA-256, the image SHA-256 and the on-the-wire match flag for each image-bearing round |

`AgentIntent`, `parse_model_output`, every contract, `Agent-Kernel`, the Runtime,
the host client, `parking.move` and the inference service are **untouched**. The
07B/07C runners are **not modified** - the parser, the recorder and the shared
scorer are imported from the 07B module so all three experiments classify
identically. No `LEFT -> AgentIntent` mapping was attempted and no new contract
shape was invented. Disk inspection only for the dataset section; no image was
written except by the diagnostic-verification crops, which live in `/tmp` and are
not model inputs.

## 13. Tests

| Command | Result |
|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **58 passed** |
| `pytest tests/integration/test_vln_nav_08a.py -q` (gate unset) | **18 passed, 19 skipped** |
| `pytest tests/integration/ -q` (gates unset) | **41 passed, 110 skipped** |
| `pytest -q` | **504 passed, 110 skipped** |
| `VLN_ZDTAICHU_NAV_08A=1 pytest tests/integration/test_vln_nav_08a.py -q --collect-only` | **37 collected** (12 rounds, 4 repeats, 1 text-only, 2 open reads, 18 offline) |

481 -> 504 passed (+18 offline 08A, +5 prompt); 91 -> 110 skipped (+19 gated 08A
rounds). Unit tests never load the model and never open a socket; the real rounds
run only under `VLN_ZDTAICHU_NAV_08A=1`. **Passing unit tests are not navigation
working** - the navigation evidence is §6 and §7.

## 14. Safety boundary

Native frame -> `ZDTaichu5.0-9B` -> textual identity + discrete judgement, and
nothing further. No `AgentIntent`/`parse_model_output` change, no second
contract, no Agent-Kernel change, no `parking.move`, no Runtime, no Stub
Executor, no vehicle, no ROS2/Nav2, no map, no coordinate system, no OCR pipeline,
no multi-round feedback, no `ModelClient` or server/client refactor, no rotation
or other image transform on any model input, no model download, no new
dependency. Both `Agent-Kernel` trees untouched. Service not started, stopped,
restarted or reconfigured; endpoint, listener, auth and `start.sh` unchanged;
client stayed on `127.0.0.1:8100` with no `Authorization` header. Nothing
committed, pushed, added with `git add .`/`-A`, reset or rebased; the pre-existing
uncommitted work in the tree was neither overwritten nor reverted. No credential
and no base64 payload was written to code, tests, logs or this record - evidence
is limited to lengths, SHA-256 digests, blob geometry and the model's own text.
