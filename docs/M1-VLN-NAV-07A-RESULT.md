# M1-VLN-NAV-07A-RESULT

Task: find out *why* `ZDTaichu5.0-9B` sees the parking-lot images yet answers the
navigation instruction with a copied JSON template and `(0,0,0)`, and fix it with
the smallest prompt / decoding change. No contract change, no Kernel, no client
refactor.

**Status: `PROMPT_IMPROVED_NAVIGATION_NOT_YET_USABLE`.**

Prompt-induced template echo and the all-zero target are **gone** (baseline 2/2 →
final prompt 0/6 on those two failure modes), and a staged variant now produces
correct, image-conditioned navigation *judgements* (it names the correct column
letter per image and states that `P07` is not visible). But no variant produces a
contract-valid `AgentIntent` — correctly so, because `P07` is not visible in any of
the four frames and `AgentIntent` v1 **cannot express "target not visible"**. That
remaining gap is in the contract, not the prompt, and is out of 07A scope.

---

## 1. Status

| Dimension | Before (06A) | After (07A) |
|---|---|---|
| Placeholder echo (`<字符串>`) | 1/2 rounds | **0/6** |
| `(0,0,0)` as the default target | 2/2 rounds | **0/6** |
| Fabricated non-zero coordinates | not seen | 1/4 rounds (A, IMG-02) — reported, not solved |
| Cites real per-image visual evidence | never | 2/2 rounds (staged variant) |
| Correctly states `P07` not visible | never | 2/2 rounds (staged variant) |
| Contract-valid intent | 2/2 (but both degenerate) | 0/6 — the honest outcome for these images |

## 2. The original problem (06A, restated from evidence)

`tests/integration/test_taichu_image_smoke.py:59-67` held the only navigation
prompt in the repository. It contained a fully sampled JSON template
`{"contract_version":"1","intent_id":"<字符串>",...,"target":{"x":<数值>,...}}`.
Against the real model, two very different frames both returned
`target {x:0,y:0,heading:0}`, and IMG-01 returned the literal placeholder
`<字符串>` as `intent_id`. Meanwhile a plain visual question on the same images
was answered correctly (`C`, `A`), so the image path was never at fault.

## 3. What changed

| File | Change |
|---|---|
| `src/vln/vlm/nav_prompt.py` (new) | The four prompt variants (`BASELINE` reproduced verbatim as the control, plus `DETEMPLATED` / `ABSTENTION` / `STRICT`) behind `build_nav_prompt()`, and `build_grounding_prompt()`. Text only: parses nothing, builds no intent, changes no contract |
| `src/vln/vlm/__init__.py` | module listed + names re-exported |
| `tests/vln/test_nav_prompt.py` (new) | 31 cases: no `<...>`/`<字符串>`/`<数值>` in any rebuilt variant, no copyable sampled value, anti-copy + anti-fabrication rules present, visual-evidence demand present, target-visible-before-claim, literal `intent_id` used once, image-first message shape unchanged, unknown variant refused, probe unchanged |
| `tests/integration/test_nav_prompt_experiment.py` (new) | the gated matrix runner (one variable at a time), plus the grounding probe and a text-only control |

Inference parameters: `temperature=0.0` in **every** round; `max_new_tokens=320`
(512 for the thinking rows); `enable_thinking` is the only flag that varies, and
only in the four explicitly-labelled ablation rows. No parameter, service setting,
endpoint or credential was changed. The 06A test file was **not** modified.

Prompt design changes, concretely: every placeholder and every sampled JSON value
was removed (field semantics described in prose instead); a literal caller-owned
`intent_id` (`p07-visual-nav`) replaced the placeholder; visual observation is a
required first step; claiming the target requires the label to really be visible;
`all-zero coordinates` are banned outright in `STRICT`; and the abstention clause
never names an output string (see §8.3 for why).

## 4. Experiment matrix

`temperature=0`, one POST per row, image on the wire verified by SHA-256 for every row.

| Variant | Image | Thinking | ctok | Result |
|---|---|---|---|---|
| baseline | IMG-01 | False | 34 | `{"…","intent_id":"<字符串>","…","target":{"x":0,"y":0,"heading":0}}` — ECHO + ZEROS, parse OK |
| baseline | IMG-02 | False | 34 | same shape, `intent_id":"P07"` — ZEROS, parse OK |
| detemplated | IMG-01 | False | 2 | `{}` — no echo, no zeros, parse FAIL (fail closed) |
| detemplated | IMG-02 | False | 79 | ```json-fenced object with `target {x:2.1,y:4.3,heading:19}` — **fabricated**, parse FAIL |
| detemplated | IMG-03 | False | 2 | `{}` |
| detemplated | IMG-04 | False | 2 | `{}` |
| abstention | IMG-01 | False | 149 | 4-step prose; cites `C`, EXIT, arrows, wheel stops; "图像中未出现 P07"; concludes 无法确定 |
| abstention | IMG-02 | False | 181 | 4-step prose; cites `A`, arrows, barriers; "没有看到 P07"; concludes 无法确定 |
| strict | IMG-01/02/03/04 | False | 2 each | `{}` — 4/4 no echo, no zeros, no fabrication, parse FAIL |
| strict | IMG-01 | True | 400 | content `(空回答)` — phrase echo, parse FAIL |
| strict | IMG-02 | True | 512 | content `""` — genuine abstention, parse FAIL |
| abstention | IMG-01 | True | 512 | grounded prose, **truncated** at the token cap |
| abstention | IMG-02 | True | 512 | truncated after the first line |
| — grounding probe — | IMG-01 | False | — | `C` (expected `C`) |
| — grounding probe — | IMG-02 | False | — | `A` (expected `A`) |
| — text-only control — | none | False | — | `strict` → `{}`; `grounding` → `A` |

2 requests in the pilot run + 19 in the full run = **21 real requests** (pilot rows
are included above; the matrix rows here are the full run).

## 5. Real model outputs (verbatim)

**Baseline (the fault), IMG-01:** `{"contract_version":"1","intent_id":"<字符串>","action":"parking.move","target":{"x":0,"y":0,"heading":0}}`

**Staged / `ABSTENTION`, IMG-01** — the desired judgement, from the pixels:

```
第一步 观察：图像中可见多根立柱，立柱上标有字母“C”；地面有白色和黄色标线，以及方向箭头（包括直行和转弯箭头）；
左侧有蓝色“出口 EXIT”标识；远处可见通道和更多立柱；右侧有圆形挡车器；地面未见清晰的车位编号如“P07”。
第二步 核对目标：图像中未出现“P07”或等价的车位编号标识，地面和立柱上均无此编号。
第三步 决策：由于当前图像中无法确认目标车位P07的位置，无法给出下一步导航判断。
第四步 结论：图像中未显示P07车位编号，无法确定其位置。
```

**Staged / `ABSTENTION`, IMG-02** — same instruction, different image, different evidence:

```
…立柱上有蓝色的区域标识，如“A”。地面上有白色的车位编号，如“065”、“066”、“067”…
左侧有一个红色的出口标识（EXIT）…
第二步 核对目标：图像中可见的车位编号包括“065”、“066”、“067”，但没有看到“P07”…
第四步 结论：图像中未显示车位 P07 的具体位置，无法确定下一步导航方向。
```

**`STRICT`, all four images:** `{}` (2 completion tokens each).

**`STRICT` IMG-01 with `enable_thinking=True`:** `(空回答)`.

Answering the §十三 checklist directly:

* **(A) template echo** — eliminated: no `<字符串>`/`<数值>` in any of the 12 rebuilt-variant rounds (baseline 1/2 → 0/12).
* **(B) image conditioning** — the staged variant responds to content: `C` + left blue EXIT + cross arrow for IMG-01, `A` + right bays + barrier for IMG-02, with no shared wording. `STRICT`'s `{}` is **not** image-conditioned — the text-only control returns `{}` too, so that answer is the model's "won't produce this" default, not reasoning.
* **(C) visual evidence** — yes, for the staged variant only: column letter, EXIT sign, arrows, wheel stops/barriers. But it also **hallucinated bay numbers** on IMG-02 (`065/066/067`; the legible marking is `D65`) and called the EXIT sign red. So citations are partly wrong in detail.
* **(D) uncertainty instead of invention** — yes for "not visible" (2/2 staged rounds, 4/4 strict rounds): no round now claims `P07` was found, and no round returns `(0,0,0)`. Not, however, fabrication-proof: `DETEMPLATED` invented `(2.1, 4.3, 19)` for IMG-02.
* **(E) structured output** — `parse_model_output` succeeds only on the baseline, and only because both its targets are the degenerate zeros. Every corrected variant fails closed (`{}`, `(空回答)`, prose, or a markdown-fenced object). No corrected round yields a usable `AgentIntent`, and none was made to by relaxing anything.

## 6. Contract chain

| Variant | raw → `parse_model_output` | raw → `AgentIntent.from_payload` |
|---|---|---|
| baseline IMG-01 | **ok** (shape valid) | **ok** → `intent_id="<字符串>"`, `target (0,0,0)` — valid but meaningless |
| baseline IMG-02 | **ok** | **ok** → `intent_id="P07"`, `target (0,0,0)` |
| detemplated IMG-02 | `ModelOutputParseError`: not valid JSON (```json fence); had it parsed, `heading=19` would have been normalized rather than rejected — the contract checks syntax, not plausibility |
| detemplated IMG-01/03/04, strict ×4 | `ModelOutputShapeError`/`ParseError` on `{}` | none produced |
| abstention ×2 | `ModelOutputParseError` (prose) | none produced |
| strict + thinking IMG-01 | `ModelOutputParseError` on `(空回答)` | none produced |

Interpretation: the contract gate is behaving exactly as designed — it accepts
syntactically valid JSON and rejects everything else. That is why `(0,0,0)` passed
in 06A, and why a *correct* "target not visible" judgement cannot pass now: the
only representation `AgentIntent` v1 offers is a coordinate triple. **No contract
was touched.**

## 7. Tests

| Command | Result |
|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **31 passed** |
| `pytest tests/vln/test_nav_prompt.py tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **130 passed** |
| `pytest -q` (full suite) | **459 passed, 64 skipped** |
| `pytest tests/integration/test_taichu_image_smoke.py tests/integration/test_nav_prompt_experiment.py -q` (gates unset) | **24 skipped** |

428 → 459 passed (+31 new prompt tests); 45 → 64 skipped (+19 new gated rounds).
The 06A suites still pass untouched, so the image path did not regress.

## 8. Remaining issues (only what affects function or safety)

1. **`AgentIntent` v1 cannot express abstention.** For all four images the only
   correct answer is "target not visible", so the *correct* model behaviour is
   rejected by the contract. A no-target / uncertainty variant is the next real
   blocker for the navigation loop — a contract decision, explicitly not 07A.
2. **`{}` is not evidence of reasoning.** `STRICT` returns `{}` with and without an
   image, so it must not be read as "the model decided the target is absent".
3. **Any quoted output string gets echoed.** The pilot asked for `空字符串` and got
   the literal words back; the rewritten clause avoided it, but with
   `enable_thinking=True` the model emitted `(空回答)`. Harmless (both fail closed,
   neither fabricates a target), yet it shows the echo risk is not fully removable
   by wording alone.
4. **Fabrication is reduced, not eliminated.** `DETEMPLATED` invented
   `(2.1, 4.3, 19)` for IMG-02 — a numbers-only format invites invention when the
   target is absent. Never route such a value into `build_request`.
5. **Citation accuracy is imperfect.** IMG-02's staged answer invented bay numbers
   (`065/066/067` vs the real `D65`) and miscoloured the EXIT sign. Perception is
   real but not reliably precise.
6. **Thinking mode truncates at the token cap** (512 tokens consumed mid-sentence
   in 2 rounds). Thinking needs a larger budget to be usable.
7. Small sample: one greedy sample per cell, 21 requests, no repeats.

## 9. Final judgement

* **Prompt problem: improved, and specifically.** Placeholder echo and the
  all-zero default are gone; the model now cites per-image visual evidence and
  states that `P07` is not visible instead of inventing a target; perception is
  intact (probe still `C`/`A`).
* **VLN navigation: not solved.** No variant yields a usable navigation intent for
  these images, because the correct answer is "cannot determine" and the contract
  cannot carry it. `DETEMPLATED` still fabricated one target. Perception details
  remain imprecise.

Recommended next step (not started): add an explicit abstention semantic to the
`AgentIntent` v1 decision, then re-run this matrix with a visible target in frame;
until then, keep image-derived targets out of `build_request`.

## 10. Safety boundary

No `AgentIntent` / `parse_model_output` change; no second contract; no Kernel
capability, `parking.move`, Runtime, Stub Executor or vehicle action; no multi-round
feedback, STM/LTM, map or coordinate frame; `Agent-Kernel/` untouched. Service not
started, stopped, restarted or reconfigured; endpoint, listener, auth and `start.sh`
unchanged; client stayed on `127.0.0.1:8100` and sent no `Authorization` header. No
dependency installed, nothing downloaded, nothing committed or pushed, no
`git add .`/`-A`, no history rewrite. No credential and no base64 payload was written
to code, tests, logs or this record (evidence kept lengths and SHA-256 only).
