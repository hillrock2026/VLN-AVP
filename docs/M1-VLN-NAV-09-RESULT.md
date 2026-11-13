# M1-VLN-NAV-09-RESULT

Task: complete the minimal, reliable integration from a **real vision-language
navigation judgement** to the **existing `AgentIntent` v1** contract - "真实视觉
导航决策 → 现有 AgentIntent v1 的最小可靠集成".

## 1. Final status

**`ACCEPTED_WITH_NOTES`**

Accepted for the things that are actually verified, with the mapping convention
and the inherited limitations recorded rather than papered over:

* the visual output format and its relation to `AgentIntent` v1 were established
  from the code, not assumed (§3);
* a legal, identity-matching real-model judgement produces an `AgentIntent` v1
  payload that the pre-existing parsers accept (§7);
* every failure path refuses and provably does not touch the execution path (§6);
* the project's own framing remains `PROPOSED` / `UNRESOLVED`, so the direction
  mapping is declared as a **simulation-only convention** rather than presented as
  vehicle kinematics (§4);
* the unverified capabilities are listed as unverified (§8).

Not `BLOCKED`: the task's stop condition is "the core mapping contract cannot be
safely determined from the available evidence". It *was* determined - by
declaring the irreducible missing information (the vehicle pose) as a required
input and refusing without it (§4). Not plain `ACCEPTED`: the mapping is a
convention with no physical force, and the identity check cannot detect the
08A anchoring failure (§8, §9).

## 2. Scope and file changes

Read-only investigation first (`git status`, branch, HEAD, the 07B/07C/08A
runners and evidence, `AgentIntent` v1, its decisions doc, the `parking.move`
stub decisions doc, the v1 parsers, the pipeline, the app composition, the
client bridge, the simulators). Then implementation.

| Path | Change |
|---|---|
| `src/vln/nav/__init__.py` | **new** - package surface and the layer description |
| `src/vln/nav/errors.py` | **new** - one small error family, rooted at the existing `AgentIntentError` |
| `src/vln/nav/visual_decision.py` | **new** - layer 1 `parse_visual_decision`, layer 2 `verify_visual_decision` |
| `src/vln/nav/adapter.py` | **new** - layer 3 `to_agent_intent`, `VehiclePose`, `DIRECTION_HEADING_DELTA` |
| `pyproject.toml` | one line: `"vln.nav"` added to `[tool.setuptools] packages` |
| `tests/vln/test_visual_decision.py` | **new** - 99 offline tests |
| `tests/vln/test_nav_adapter.py` | **new** - 53 offline tests |
| `tests/integration/test_vln_nav_09.py` | **new** - 23 always-run tests + 4 gated real-model tests |
| `docs/M1-VLN-NAV-09-RAW.jsonl` | **new** - the 4 real-model smoke records |

`pyproject.toml` is the **only** tracked file modified (the other three modified
tracked files in the tree - `src/vln/vlm/__init__.py`, `src/vln/vlm/server_client.py`,
`tests/vln/test_server_client.py` - are pre-existing uncommitted work from the
06A/07B phase and were not touched).

Zero diff on `src/vln/intent/`, `src/vln/ipc/`, `src/vln/client/`, `runtime_host/`
and `Agent-Kernel/` (verified with `git diff --stat` on those paths - empty).
`AgentIntent` v1, `parse_model_output`, the IPC envelope, the `parking.move`
contract, the pipeline and the app composition are unchanged. No new dependency.

## 3. The visual output format and its relation to `AgentIntent` v1

What the model actually returns (measured in 07B/07C/08A, unchanged here):

* a five-step Chinese prose answer ending in a conclusion block of `字段名: 值`
  lines - `Target`, `Identified as` (08A's addition), `Visible`
  (`是`/`否`), `Relative position` (`LEFT`/`RIGHT`/`AHEAD`/`无法确定`),
  `Next direction` (`LEFT`/`RIGHT`/`STRAIGHT`/`无法确定`), `Evidence`.
* no coordinate, no JSON, no number: the prompt explicitly forbids them, because
  06A showed a coordinate-shaped prompt produces a degenerate `{x:0,y:0,heading:0}`
  and template echoes.

`AgentIntent` v1 requires `target.x`, `target.y` (metres) and `target.heading`
(radians, CCW positive from +X to +Y, normalized to `[-pi, pi)`) - all three
finite numbers, no abstention field. So the visual vocabulary and the intent
contract share **no** field: something has to turn "LEFT" into numbers, and that
something did not exist anywhere in the repository before this task.

**The bridge is therefore two-sided and both halves are new:** the model's block
must be read strictly (layer 1), judged executable (layer 2), and only then
mapped (layer 3), which produces the existing v1 object. `AgentIntent` v1 itself
is not extended, renamed or relaxed; the new layer is upstream of it and outputs
it.

## 4. The direction → coordinate/heading mapping: evidence, definition, limits

This is the part that had to be decided rather than copied, so the evidence is
stated in full.

**What the repository defines** (`docs/decisions/M1-03B0_AGENT_INTENT_V1_DECISIONS.md`
§3.5/§7, re-read for this task):

* x/y in metres, `heading` in radians, CCW positive from +X toward +Y - all
  marked **`PROPOSED`** ("无既有证据" for the unit semantics);
* the map frame's origin and axes are explicitly **`UNRESOLVED`**, "依赖尚不
  存在的模拟器";
* a whole-repository search for a coordinate frame, unit, origin or heading
  reference found **nothing**;
* `docs/decisions/M1-04B0_PARKING_MOVE_STUB_DECISIONS.md` §5.3: the
  `parking.move` stub **echoes** `target` verbatim - "不重算、不四舍五入、不规范化
  heading". It interprets nothing, so it establishes no semantics either;
* the only `target` values in code are fabricated demo constants
  (`src/vln/__main__.py`, `tests/integration/test_vln_loop_e2e.py`), explicitly
  documented as a scripted simulation, "not a model";
* **no `direction -> coordinate/heading` rule exists anywhere in `src/`**
  (`grep` for `LEFT|RIGHT|AHEAD|STRAIGHT` in `src/` returns only the prompt's
  answer vocabulary).

**The irreducible missing information** is the vehicle's pose in the map frame.
Without it, "LEFT" cannot become a map coordinate, and no amount of code can
supply it: the project has no localisation, odometry, simulator or map. The task
forbids guessing it and forbids reading `x < 0` out of `LEFT`.

**The decision taken** (frozen in
`src/vln/nav/adapter.py::DIRECTION_HEADING_DELTA` and its module docstring):

```
target.heading = normalize_heading(pose.heading + DIRECTION_HEADING_DELTA[direction])
target.x, target.y = pose.x, pose.y          # no displacement is computed
DIRECTION_HEADING_DELTA = {LEFT: +pi/2, RIGHT: -pi/2, STRAIGHT: 0.0}
```

* the **pose is a required caller input**, not a default and not an estimate; with
  no pose the layer raises `NavigationMappingError` instead of inventing one;
* the delta **signs** follow from the v1 convention that heading increases
  counter-clockwise (a left turn adds, a right turn subtracts). The **magnitudes**
  are a declared convention of this layer;
* the position passthrough is a **declared placeholder**: it exists because v1
  requires two finite position numbers, and the layer refuses to invent a
  displacement. It is visible in the signature rather than hidden in a default.

**Limit, stated plainly.** This is not vehicle kinematics. It is not a road
coordinate, not a drivable trajectory, not a feasible motion, not a distance, and
the position does not change with the direction. A produced intent says nothing
about whether a vehicle moved, and the `parking.move` capability on the other
side of it is a stub that echoes. Replacing this convention is the first item of
NAV-10 (§9).

## 5. New modules: input/output and fail-closed behaviour

```
raw model text
  -> parse_visual_decision(raw_text)                 -> VisualNavigationDecision
  -> verify_visual_decision(decision, expected_identity=...)  -> NavigationDirective
  -> to_agent_intent(directive, pose=..., intent_id=...)      -> AgentIntent v1
```

**Layer 1 - `parse_visual_decision`** (`src/vln/nav/visual_decision.py`).
Structure only. Requires all six block fields, exactly once each; tolerates the
model's step 1-4 prose and markdown decoration. Refuses with
`VisualDecisionParseError`: a non-string or blank response, a missing field, a
**duplicated** field (the block is ambiguous - the first occurrence is *not*
taken), or a present-but-empty field. Nothing is defaulted and nothing is guessed.

**Layer 2 - `verify_visual_decision`.** Executability. Requires `Visible == 是`;
requires the identity the model says it *read* (`Identified as`) to match the
identity the caller asked for; requires `Relative position` and `Next direction`
to be approved tokens (not `无法确定`) and to agree with each other. Refusals are
one class each so the cause is diagnosable:

| Refusal | Error |
|---|---|
| target reported not visible (token `否`) | `TargetNotVisibleError` |
| `Visible` off-vocabulary | `VisualDecisionValidationError` |
| identity read ≠ identity requested | `TargetIdentityMismatchError` |
| position/direction off-vocabulary or `无法确定` | `VisualDecisionValidationError` |
| position and direction contradict each other | `VisualDecisionValidationError` |

**Layer 3 - `to_agent_intent`.** Mapping. Refuses with `NavigationMappingError`
when the argument is not a verified `NavigationDirective` (so **raw model text
cannot reach an intent** - the *type* is the guarantee, since only layer 2
constructs that type), when no `VehiclePose` is supplied, or when the direction
has no declared delta. An invalid `intent_id` surfaces as the authoritative
`AgentIntentValidationError`, unwrapped, so the v1 contract keeps a single
semantics source.

Two deliberate strictness decisions, both traceable to evidence:

* **The approved vocabulary is refused, not translated.** `右侧` for `RIGHT`, `no`
  for `否` - seen in real 07B/07C output - are rejected. Translating them would
  create a second semantics source beside the prompt, the same reasoning M1-04B0
  §4.3 uses for the C++ stub ("避免形成第二套语义").
* **`Identified as` is required.** The prompt (08A, `require_identity=True`) is
  the only variant that emits it, so with the 07B/07C wording every answer is
  refused at layer 1. That is intended: it is exactly the identity check that 08A
  showed to be necessary (§8).

**Errors** (`src/vln/nav/errors.py`): one base, `NavigationDecisionError`,
subclassing the existing `AgentIntentError` - mirroring how `ModelOutputError` is
rooted - so one `except AgentIntentError` still guards the whole intent-producing
boundary. Five leaves, no new framework.

**Execution boundary.** The layer's most public act is returning an
`AgentIntent`. It contains no host client, no request builder, no orchestrator and
no process spawner - asserted both behaviourally (§6) and structurally (a test
reads the modules' source and fails if any of `HostClient`, `run_parking_intent`,
`run_parking_loop`, `build_request`, `subprocess` appears).

## 6. Tests: commands, exit codes, counts

| # | Command | Result |
|---|---|---|
| 1 | `python -m pytest -q` | **679 passed, 114 skipped**, exit 0 |
| 2 | `python -m pytest tests/vln -q` | **615 passed**, exit 0 |
| 3 | `python -m pytest tests/integration -q` (gates unset) | **64 passed, 114 skipped**, exit 0 |
| 4 | `VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host python -m pytest tests/integration -q` | **103 passed, 75 skipped**, exit 0 |
| 5 | `python -m pytest tests/vln/test_visual_decision.py -q` | **99 passed**, exit 0 |
| 6 | `python -m pytest tests/vln/test_nav_adapter.py -q` | **53 passed**, exit 0 |
| 7 | `python -m pytest tests/integration/test_vln_nav_09.py -q` | **23 passed, 4 skipped**, exit 0 |
| 8 | `VLN_ZDTAICHU_NAV_09=1 VLN_ZDTAICHU_NAV_09_OUT=docs/M1-VLN-NAV-09-RAW.jsonl python -m pytest tests/integration/test_vln_nav_09.py -q -s -k smoke` | **4 passed**, exit 0 (23 deselected) |
| 9 | `python -m pytest tests/integration/test_vln_nav_08a.py -q` | **18 passed, 19 skipped**, exit 0 |
| 10 | `python -m pyflakes src/vln/nav tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py tests/integration/test_vln_nav_09.py` | no output, exit 0 |

Baseline before this task was 504 passed / 110 skipped; now 679 / 114, i.e. **+175
passed** (99 + 53 + 23) and **+4 skipped** (the gated real-model tests, which skip
unless `VLN_ZDTAICHU_NAV_09=1`). Command 4 shows the real Agent-Kernel
`parking.move` path still passing after the change. No skipped test is counted as
a pass anywhere in this report.

**Test B - the mock-driven integration group** (`VLN_ZDTAICHU_NAV_09`,
always runs, no network) proves, using the existing `MockModelClient`:

1. a legal, identity-matching judgement reaches the adapter and yields a valid
   `AgentIntent` (and the produced payload is re-accepted by the pre-existing
   `parse_model_output`);
2. the output is exactly the v1 key set - `contract_version`, `intent_id`,
   `action`, `target{x,y,heading}` - and the constant values `"1"` /
   `"parking.move"`;
3. 12 bad inputs cannot produce an intent: malformed/absent/duplicated/empty
   fields, `Visible: 否`, an off-vocabulary visibility token, a mismatched
   identity (`050`, `无法确定`, a real neighbour), `无法确定` as a direction, an
   off-vocabulary position, a self-contradictory pair, and a model-call failure;
4. **failure never reaches the execution path**: the test composition places the
   execution step - a host-client construction, an IPC request build and a send -
   immediately after the three layers, in the position NAV-10 will use, and drives
   it with a counting, non-raising spy (no real host, Kernel or executor). On the
   success path the spy records exactly one build, one request and one send, which
   is what makes the check non-vacuous; on **every** failure path the same spy
   records **zero** of each, because the refusal propagates out of the layers
   before the execution step is reached. Since constructing the host client is the
   only thing in this project that starts a `kernel_host` process, zero builds is
   also zero Kernel execution for that round;
5. visual success and intent success are separately observable: the chain is
   shown returning a `VisualNavigationDecision`, then a `NavigationDirective`,
   then an `AgentIntent`, and cases are included where the judgement verifies but
   the mapping still refuses (no pose) - that refusal too leaves the spy at zero.

## 7. Real-model verification

**Executed**, on the real service, with native unmagnified frames.

| Item | Value |
|---|---|
| Endpoint | `http://127.0.0.1:8100/v1/chat/completions` |
| Model (`/health`) | `ZDTaichu5.0-9B`, `cuda:0`, `torch.bfloat16` |
| Requests | **4 POSTs**; server-log `chat/completions` count 188 -> 192 |
| Decoding | `temperature=0.0`, `enable_thinking=False`, one POST per round |
| Auth | no `Authorization` header on any round |
| Images | the owner's four original PNGs, no crop / upscale / rotation |
| Prompt | `Variant.TARGET_DIRECTION` with `require_identity=True` (934 / 941 chars) |
| Evidence file | `docs/M1-VLN-NAV-09-RAW.jsonl` (4 records) |

Every image-bearing round was wire-verified: the recorded request body was
decoded and the embedded image's SHA-256 compared with the file's - **3/3 true**
(the fourth round is the text-only control, which carries no image by design).

**Results - real model output successfully converted into an `AgentIntent`:**

| Case | Frame / target | Model's `Identified as` | Judgement | 09 outcome |
|---|---|---|---|---|
| `SMOKE-EXIT-LEFT` | IMG-01, `出口` | `出口 EXIT` | `是` / LEFT / LEFT | **intent** `{"contract_version":"1","intent_id":"nav-09-smoke-exit-left","action":"parking.move","target":{"x":12.5,"y":-4.0,"heading":1.8207963267948966}}` |
| `SMOKE-EXIT-AHEAD` | IMG-04, `出口` | `出口` | `是` / AHEAD / STRAIGHT | **intent** ...`"target":{"x":12.5,"y":-4.0,"heading":0.25}` |
| `SMOKE-ABSENT-P07` | IMG-01, `P07` | `无法确定` | `否` | **refused** `TargetNotVisibleError` - no intent |
| `SMOKE-TEXT-ONLY` | no image, `出口` | `无法确定` | `否` | **refused** `TargetNotVisibleError` - no intent |

Heading check: `normalize_heading(0.25 + pi/2) = 1.8207963267948966` (LEFT) and
`0.25` unchanged (STRAIGHT), i.e. the mapping arithmetic is what §4 declares.
Both refusal cases are the *correct* outcome (08A recorded the same denial for
`P07`), and neither produced an intent.

**The positives are 08A's certified positives only.** The two 出口/EXIT signs are
the identifiers 08A certified (identity and direction correct, byte-identical
over 6 samples each). No rotated bay number and no RIGHT case is used as an
acceptance sample.

**Reproducibility across tasks:** all three image-bearing raws here are
**byte-identical** to the raws 08A recorded for the same scene and target
(`U-EXIT-LEFT`, `U-EXIT-AHEAD`, `N-P07-IMG01`), at the same `temperature=0`. The
smoke test therefore re-measures the same behaviour rather than a new one.

**Replay of all 12 recorded 08A rounds through the 09 chain** (offline, real model
text, no new requests) - kept as a regression test:

| Outcome | Count | Cases |
|---|---|---|
| intent produced | 5 | `U-EXIT-LEFT` (LEFT), `U-EXIT-AHEAD` (STRAIGHT), `U-ZONE-A` (RIGHT), `B-316` (RIGHT), `X-283-IMG04` (LEFT) |
| refused, structure | 1 | `U-ZONE-C` - its duplicated conclusion block |
| refused, not visible / identity | 6 | `B-D50`, `N-P07-IMG01`, `N-P07-IMG03`, `N-ZONE-A-IMG01`, `X-D50-ABSENT`, `X-999-ABSENT` |
| refused, mapping | 0 | - |

The 5 intents are **not** 5 verified navigation successes: three of them
(`U-ZONE-A`, `B-316`, `X-283-IMG04`) are cases 08A explicitly declined to certify,
and §8 explains why this layer cannot repair that.

## 8. Capabilities deliberately left unverified

| Capability | Status here |
|---|---|
| **RIGHT upright visual positive** | **Not verified and not claimed.** 08A found no well-posed upright RIGHT target in any of the four frames. The RIGHT cells in §7 come either from a zone letter with no unique direction (`U-ZONE-A`) or from rotated deck paint (`B-316`) - neither is a RIGHT vision positive. The offline unit tests exercise all three deltas; **a unit test for RIGHT is not evidence that the model can see RIGHT.** |
| **Rotated ground-painted bay numbers** | **Still unsolved.** 08A measured that the model cannot produce them unprompted (`OPEN-IMG04`/`OPEN-IMG02` reproduced none of the seven real deck numbers). `B-316`/`X-283` still pass this chain because the model *declares* the requested identity - see the anchoring note below. |
| **Real vehicle kinematics** | **Not verified and not modelled.** §4: the mapping is a declared simulation-only convention; `target.x/y` do not move with the direction, no trajectory, no reachability, no collision check. Nothing here was executed on a vehicle. |
| **Identity claims being reads** | **Not verifiable in-band.** 08A showed that naming a target makes the model state an identity it cannot read. This layer checks that the *declared* identity matches the request; it cannot tell a declared identity from a read one, and the regression test `test_the_chain_still_admits_the_two_anchored_claims_it_cannot_detect` asserts exactly that, so the limitation cannot be silently believed fixed. Only 08A's target-free control can detect it. |
| **`parking.move` / Agent-Kernel execution of a 09 intent** | **Not done here, by design** (§7 of the task scope). The 09 layer stops at the validated intent; a 09-produced intent has never been submitted to the Host in this task. |
| **Zone letters as navigation targets** | `U-ZONE-A` passes as an identity (`A` is really on the pillars) but a zone letter identifies no unique bay and its direction is ill-posed; it is not a navigable target. |

## 9. NAV-10 handoff and open questions

**Interface NAV-10 receives.** Three pure functions and three value types, no
side effects: `parse_visual_decision`, `verify_visual_decision`, `to_agent_intent`,
`VisualNavigationDecision`, `NavigationDirective`, `VehiclePose`. A caller
composes them in that order (see `_run_chain` in
`tests/integration/test_vln_nav_09.py`); the composition is deliberately *not*
offered as one call, so no caller can skip a layer, and `to_agent_intent`'s
argument type makes skipping impossible anyway. To wire it end-to-end NAV-10 needs
to add, in the authorised path only: a `VehiclePose` source, and a bridge from the
returned `AgentIntent` into the existing `build_request` / `HostClient` /
`parking.move` route.

**Open questions, in the order they block progress.**

1. **The mapping convention needs an owner decision or a real frame.** Is
   `LEFT = +pi/2` with position held at the pose acceptable as the simulation
   contract, or must NAV-10 introduce a real (even if simplified) pose/displacement
   model? This is the smallest decision that changes behaviour, and it is the
   reason this task stops at a convention rather than a kinematics claim.
2. **Where does the pose come from?** Nothing in the project supplies one. Until
   that exists, every integration is `pose`-injected, and the position part of
   every intent is a passthrough.
3. **How is an identity claim certified in production?** 08A's target-free read is
   the only mechanism known to work; whether to pay for a second model call per
   round, or to constrain the target to identifiers already proven readable, is a
   product decision.
4. **The canonical target form is still unreadable.** No upright bay number exists
   in the available data (`M1-VLN-NAV-08A-RESULT.md` §9, `DATASET_BLOCKED`), so
   NAV-10 can only be built on the certificate 08A *did* give: upright, natively
   legible identifiers. A capture containing an upright bay identifier - or the
   decision that rotated paint must be handled - is still the gate.
5. **Known documentation debt carried forward (not fixed, per this task's rule
   against touching 08A's results).** The 08A review's notes N1-N4: the
   `196/C60` inventory entry over-claims its third character; the `196`/`E`
   "manufactured" verdicts lack same-frame target-free controls; the phrase
   "07B and 07C stay byte-identical" hides a 3-token 07C-era drift relative to
   07B. None affects this task's conclusions.

## 10. Evidence files, sample ids, reproduction

| Item | Location |
|---|---|
| Real-model smoke evidence (4 records: prompt SHA-256, image SHA-256, wire-match flag, raw answer, outcome) | `docs/M1-VLN-NAV-09-RAW.jsonl` |
| Task-scoped sample ids | `SMOKE-EXIT-LEFT`, `SMOKE-EXIT-AHEAD`, `SMOKE-ABSENT-P07`, `SMOKE-TEXT-ONLY` |
| 08A evidence replayed offline (12 rounds) | `docs/M1-VLN-NAV-08A-RAW.jsonl` |
| Ground truth for the smoke samples | `docs/M1-VLN-NAV-08A-RESULT.md` §3, §5 (IMG-01 x 0-7% y 31-41% 153x132 px LEFT; IMG-04 x 51-55% y 44-47% 89x31 px AHEAD) |
| Images | `images/` - the owner's four original frames, unchanged |

Reproduce: `python -m pytest -q` for everything offline; then
`VLN_ZDTAICHU_NAV_09=1 VLN_ZDTAICHU_NAV_09_OUT=docs/M1-VLN-NAV-09-RAW.jsonl python -m pytest tests/integration/test_vln_nav_09.py -q -s -k smoke`
for the real rounds (requires the service on `127.0.0.1:8100`; the gate unset means
those tests **skip**, never silently pass). The placeholder pose used by the smoke
test is the labelled constant `_SMOKE_POSE` in
`tests/integration/test_vln_nav_09.py` and is documented there as a carrier for
the heading delta, not a measurement.

## 11. Git state and the actual change footprint

* Branch `main`, HEAD **`c25f28e077a4e7d522d64e9ca0fd6c44bda21063`**, unchanged
  throughout this task.
* `git status --short`: **4 modified tracked files** - `pyproject.toml` (mine, one
  line) and the three pre-existing 06A/07B modifications
  (`src/vln/vlm/__init__.py`, `src/vln/vlm/server_client.py`,
  `tests/vln/test_server_client.py`) which were already present and were **not**
  touched or reverted. Plus untracked files: this task's 5 new paths, and the 82
  pre-existing untracked artifacts of earlier milestones.
* `git diff --stat` (tracked): `pyproject.toml | 2 +-`, then the three
  pre-existing files (36 / 63 / 256 lines) which are not this task's work.
* `git diff --stat src/vln/intent src/vln/ipc src/vln/client runtime_host Agent-Kernel`:
  **empty**; `git status --short Agent-Kernel`: **empty** (the vendored snapshot is
  clean). The sibling clone `/home/gaosong/Agentic_Program/Agent-Kernel` was not
  accessed.
* **No commit, no push, no `git add`, no reset, no clean, no rebase, no history
  rewrite.** No destructive command was run. No model was downloaded and no
  environment was rebuilt or reconfigured; the inference service was only sent the
  4 requests above and was neither started, stopped nor reconfigured.

## 12. Evidence levels, stated apart

Per the task's requirement that these not be conflated:

| Level | Status |
|---|---|
| **Code exists** | Yes - `src/vln/nav/` (4 modules, 604 lines). |
| **Offline tests pass** | Yes - 152 new offline unit tests (99 parse/verify + 53 adapter), 23 always-run integration tests (21 mock-driven + 2 replay of the recorded 08A outputs), `pytest -q` 679 passed / 114 skipped, plus the real `kernel_host` regression suite. |
| **Real model output observed** | Yes - 4 rounds against `127.0.0.1:8100`, 3 wire-verified images, raws byte-identical to 08A's. |
| **Model output converted into an `AgentIntent`** | Yes - 2 of the 4 rounds produced an `AgentIntent` v1 payload accepted by the pre-existing `parse_model_output`; the other 2 were refusals. |
| **`AgentIntent` executed through Agent-Kernel** | **No.** Not attempted in this task: nothing produced here was submitted to the Host, the Kernel or the `parking.move` stub. The independent regression run (command 4) shows the *existing* `parking.move` path works; it does not show a 09 intent travelling through it. |
