# M1-VLN-AVP-GITHUB-PUBLISH-01 — CAP-08C-02 Release

Date: 2026-10-31

## 1. Verdict

**PASS — GITHUB_PUBLISHED.**

The CAP-08C-02 source, tests, report and required evidence were committed and
pushed to the correct GitHub repository and branch. The remote branch HEAD
matches the local release commit.

This report distinguishes:

- **CAP-08C-02 parking result**: a real, independently reviewed autonomous
  parking run (`ACCEPTED_WITH_NOTES`); not re-run by this publishing task.
- **GitHub publishing operation**: this task's commit/push; it does not add a
  new parking validation.

## 2. Repository, remote and branch

| Item | Value |
|---|---|
| Repository | `/home/gaosong/workspace/Agentic_Program/VLN-AVP` |
| Remote | `git@github.com:hillrock2026/VLN-AVP.git` |
| GitHub repo | `https://github.com/hillrock2026/VLN-AVP` |
| Branch | `cap-07b-06-final-parking` |
| Tracking | `origin/cap-07b-06-final-parking` |
| Pre-publish HEAD | `8bf61b1f0aaf851294b542ce72a2114c967de623` |
| Post-publish HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| Push relation | fast-forward `8bf61b1..9cd14ce`; no force push |
| SSH auth | `ssh -T git@github.com` → authenticated as `hillrock2026` |

## 3. Commit

- Commit SHA: `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- Message: `feat(vln-avp): complete session-centric autonomous parking`
- Stat: **162 files changed, 740,806 insertions(+), 268 deletions(-)**
- URL:
  `https://github.com/hillrock2026/VLN-AVP/commit/9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`

Commit body:

- Complete live nine-stage parking workflow.
- Use one Agent-Kernel Session as the task lifecycle.
- Integrate real ZDTaichu5.0-9B decision calls.
- Execute vehicle motion through Kernel authorization.
- Verify final parking with FinalParkingVerifier and ParkingCompletionGate.
- Preserve CAP-08C-02 execution evidence.

## 4. Published content

### 4.1 Core code / tests

- Session-centric driver:
  `scripts/carla_cap08c02_live_parking.py`,
  `scripts/carla_cap08c01_session_parking.py`.
- Strict Taichu decision protocol: `src/vln/parking/session_decision.py`.
- Context prompt / host planner client:
  `src/vln/vlm/context_prompt.py`, `src/vln/vlm/host_planner_client.py`.
- Bounded visual recovery: `src/vln/nav/visual_recovery.py`.
- Live binding / planner bridge:
  `scripts/carla_vln_bind_target.py`, `scripts/taichu_planner_bridge.py`,
  `scripts/carla_cap08b01_planner_navigation.py`.
- Entry / Alignment / Refinement runtime integration:
  `scripts/carla_cap07b03_align.py`, `carla_cap07b04_entry.py`,
  `carla_cap07b05_refine.py`, `carla_vln_navigate.py`.
- Kernel bridge handler switching: `src/vln/carla/kernel_bridge.py`.
- Persistent Session/Context support:
  `runtime_host/kernel_host.cpp`, `runtime_host/taichu_planning_engine.*`,
  `runtime_host/autoware_adapter.*`, `runtime_host/CMakeLists.txt`.
- Protocol/IPC/client updates:
  `protocol/v1/*`, `src/vln/ipc/envelope.py`,
  `src/vln/client/request_builder.py`.
- Embedded Agent-Kernel snapshot changes needed by the Host:
  planner, persistent runtime, runtime integration, planner session test.
- Tests:
  `tests/vln/test_session_parking_decision.py`,
  `tests/vln/test_context_prompt.py`,
  `tests/vln/test_visual_recovery.py`,
  `tests/vln/test_taichu_planner_bridge.py`,
  `tests/vln/test_host_planner_client.py`,
  `tests/integration/test_kernel_host_planner.py`,
  `tests/integration/test_carla_kernel_persistent_session.py`,
  plus the modified existing tests.

### 4.2 Reports and evidence

- `docs/M1-VLN-AVP-CAP-08C-02-RESULT.md`
- `docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md`
- `docs/evidence/vln-avp-cap-08c-02/` — 63 files, including:
  - `result.json`, goal/binding/approach/verification/alignment/Entry/
    refinement/final/gate evidence;
  - real images, prompts, model outputs, Kernel transactions, final state.
- `docs/evidence/vln-avp-cap-08c-02-run.log`
- `docs/evidence/vln-avp-cap-08c-02-attempt1-shared-ego-floor/`
  and its run log — preserved failed attempt referenced by the report.
- `docs/evidence/vln-avp-cap-08c-02-preflight-binding*` — no-motion binding
  probes referenced by the report.
- `docs/evidence/carla-07a/geometry_probe.json` — obstacle geometry needed by
  the parking skills.
- `docs/evidence/cap-08a-01-superseded-mission/README.md` — the non-code note
  referenced by the Session-centric architecture decision.

## 5. Pre-publish verification

- Targeted tests:
  `python -m pytest tests/vln/test_session_parking_decision.py
  tests/vln/test_context_prompt.py tests/vln/test_visual_recovery.py
  tests/vln/test_taichu_planner_bridge.py tests/vln/test_host_planner_client.py
  tests/vln/test_carla_kernel_bridge.py -q`
  → **62 passed**.
- Host integration:
  `VLN_KERNEL_HOST_EXE=.../m1-cap08b02-build/kernel_host
  python -m pytest tests/integration/test_kernel_host_planner.py
  tests/integration/test_carla_kernel_persistent_session.py -q`
  → **9 passed**.
- Full suite was not rerun for publishing. Historical known failures remain:
  two `images/` count assertions (expected 4, actual 12) in
  `tests/vln/test_image_input.py` and `tests/vln/test_server_client.py`;
  they were not modified or hidden.
- `git diff --cached --check` found only trailing whitespace in raw CARLA
  evidence logs; logs were preserved verbatim.
- Staged secret scan found no private keys, GitHub tokens, API keys or
  `VLN_*_TOKEN` values.
- No `.gitignore` change, no Git LFS, no model weights, no images directory,
  no demo video task files.
- Remote baseline before push was `8bf61b1`; local commit was a descendant,
  so a normal fast-forward push was safe.

## 6. Remote verification

Verified via SSH remote query after push:

```text
git ls-remote origin refs/heads/cap-07b-06-final-parking
→ 9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e
```

Local and remote HEAD are identical. Remote tree contains:

- `docs/M1-VLN-AVP-CAP-08C-02-RESULT.md`
- `docs/evidence/vln-avp-cap-08c-02/result.json`
- `docs/evidence/vln-avp-cap-08c-02/target_verification/verification.json`
- `scripts/carla_cap08c02_live_parking.py`
- `src/vln/parking/session_decision.py`
- `src/vln/vlm/context_prompt.py`
- `runtime_host/taichu_planning_engine.cpp`

The GitHub commit page could not be checked over HTTPS from this host
(`curl` returned 000); the SSH remote query above is the authoritative
verification. The commit URL is provided for browser access.

## 7. Worktree before/after

- Before publishing: 32 tracked modifications and 276 untracked entries
  (prior validated work, evidence, demo task and unrelated local docs).
- After publishing: **0 staged changes, 0 modified tracked files**; 422
  untracked entries remain (the count expands evidence directories and the
  separate demo task).
- Local demo video/report and other uncommitted work were **not deleted or
  overwritten**.
- The release commit did not remove existing evidence or user files.
- The publish report itself is generated after the push and remains local/
  untracked; it is not part of commit `9cd14ce`.

## 8. Excluded from this release

| Item | Reason |
|---|---|
| `docs/evidence/vln-avp-cap-08c-02-demo/` (211 MB), demo attempt, `docs/M1-VLN-AVP-CAP-08C-02-DEMO-RESULT.md` | separate DEMO task; large video/camera-frame package |
| `scripts/carla_demo_encoder.py`, `carla_demo_recorder.py`, `carla_cap08c02_demo.py` | separate DEMO task |
| `docs/evidence/cap-08c-01*` Mission-wrapper historical evidence | previous architecture; historical, not the current Session-centric release |
| Other CAP-07/CAP-08A/B evidence and old reports | not required for this CAP-08C-02 release |
| `images/` owner-supplied PNGs | local assets, not release artifacts; historical test-count failures remain |
| RFC `.docx`, M1-03/M1-04/M1-05 investigation docs | unrelated local documents |
| Demo/old video scripts, benchmarks, temporary logs | not part of the CAP-08C-02 execution chain |

## 9. Known limitations

1. The two historical `images/` test-count assertions remain failing locally;
   they were not modified or hidden, and they are unrelated to CAP-08C-02.
2. The independent GLM-5.3 review conclusion is `ACCEPTED_WITH_NOTES`
   according to the task; no review file was found in the repository, so no
   review file was committed.
3. CAP-08C-02's own noted limitations remain: the Approach execution Context
   snapshot traceability, binding HTTP response-id recording, and teardown
   notes; see `docs/M1-VLN-AVP-CAP-08C-02-RESULT.md` §11.
4. The release does not include the separate DEMO video task.
5. This publishing operation did not rerun CARLA and does not add a new
   autonomous-parking validation. The CAP-08C-02 result remains the evidence
   authority.
