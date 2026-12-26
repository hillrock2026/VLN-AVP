# CAP-08A-00 — Repository & Runtime Baseline Confirmation

- Date: 2026-10-31
- Working directory: `/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- Mode: read-only audit. The only file created by this task is this report.
- No CARLA experiment was started. No model service was contacted, restarted or reconfigured.
- No `git reset`, `git clean`, `git stash`, commit or push was performed.
- No existing source, test, config or evidence file was modified.

Status labels used below:

| Label | Meaning |
|---|---|
| **CONFIRMED** | Confirmed by actual source, command output or artifact metadata. |
| **TESTED** | Proven by an existing or executed corresponding test. |
| **RUNTIME_PROVEN** | Proven by existing real runtime evidence (not a new CARLA run). |
| **UNKNOWN** | Cannot be confirmed from the current repository/runtime data. |

---

## 0. Executive Summary

1. **Git baseline is confirmed.** Branch `cap-07b-06-final-parking`, HEAD
   `8bf61b1f0aaf851294b542ce72a2114c967de623`, equal to
   `origin/cap-07b-06-final-parking`, one commit ahead of `origin/main`
   (`2d88614bff8ccef2897b8178bf30a2835166c8b0`). The working tree is not
   clean: 14 tracked modifications and 17,157 untracked paths (dominated by
   `docs/evidence/`, 4.5 GB).
2. **The executed Host binary is confirmed but is not reproducible from the
   committed branch.** The CAP-07B-06 run used
   `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`,
   SHA-256 `29eff93c5cfa7ccdf93a62168d7a1710b178656500e4b22b5ae270df2795e2a0`,
   mtime `2026-10-25 20:15:49 +0800`. Its build config points to the embedded
   `VLN-AVP/Agent-Kernel` and `VLN-AVP/runtime_host`, and binary strings contain
   `vln.parking.carla`, `VLN_CARLA_EXEC_BRIDGE` and `carla_completed`.
   **However, the committed branch `8bf61b1` does not contain the CARLA bridge
   Host source at all**; the working-tree `runtime_host/kernel_host.cpp` does.
   The binary is also older than the current working source and does **not**
   contain the Autoware adapter. The exact source revision of the binary is
   **UNKNOWN**.
3. **Kernel Session is one-shot.** The Host creates a new `Runtime` per IPC
   request; `RuntimePublicApiAdapter::Submit` creates a new `Session`, one
   `Workflow` and one `Task` per invocation, and `Runtime::Run` shuts the
   Session down. No Session survives multiple `RuntimeInvocationRequest`s.
4. **Context is not wired into the Host, Planner or Executor.** Context has a
   complete interface and is used by Agent-owned execution compositions, but
   the actual `kernel_host.cpp` / `RuntimePublicApiAdapter` CARLA path neither
   reads nor updates Context. Session and Context have no lifecycle binding.
5. **Planner has a clean injection point but is not wired into the Host.**
   `Planner` accepts an `IPlanningEngine&`; `AgentPlannerHost` hardcodes
   `ImmediatePlanningEngine`. No `Planner`/`AgentPlannerHost` usage exists in
   `runtime_host` or `Agent-Kernel/runtime/src`; only Kernel tests use it.
   A Taichu engine is a CAP-08B/CAP-08A-later composition change, not a
   configuration switch.
6. **The real parking execution chain itself is proven.** Existing CAP-07B-06
   evidence records 6 authorized `parking.move` executions through this Host
   binary and the Python CARLA bridge, all `completed`, with
   `capability_provider=vln.parking.carla`, bridge endpoint
   `127.0.0.1:38229`, and a final `PARKING_COMPLETED` result. This is
   **RUNTIME_PROVEN** for that binary/run, not for the current committed Host
   source.
7. **CAP-08A should not depend on Kernel Session/Context persistence.** The
   minimal safe baseline is: Mission state in VLN-AVP, one-shot Kernel
   `parking.move` invocation per motion skill, one single-use bridge permit per
   motion skill, and existing FinalParkingVerifier/CompletionGate as the only
   completion authority.

---

## 1. Actual Repository Baseline

### 1.1 Git state

Command:

```bash
pwd
git branch --show-current
git rev-parse HEAD
git log -1 --pretty=fuller
git branch -vv
git ls-remote --heads origin
git rev-list --left-right --count origin/main...HEAD
git log --oneline origin/main..HEAD
```

Actual result:

| Item | Value |
|---|---|
| Working directory | `/home/gaosong/workspace/Agentic_Program/VLN-AVP` |
| Branch | `cap-07b-06-final-parking` |
| HEAD | `8bf61b1f0aaf851294b542ce72a2114c967de623` |
| HEAD subject | `feat: complete CAP-07B-06 final parking verification and gate` |
| Tracking | `origin/cap-07b-06-final-parking` |
| Remote feature HEAD | `8bf61b1f0aaf851294b542ce72a2114c967de623` (same) |
| Remote main HEAD | `2d88614bff8ccef2897b8178bf30a2835166c8b0` |
| Divergence vs `origin/main` | `0` behind, `1` ahead |
| Feature commit diff vs main | 78 files, `+41,910 / -1` |

**CONFIRMED**: the local feature branch and the GitHub feature branch point to
the same commit. The commit is a CAP-07B-06 code/test/report commit; it
intentionally does not include generated evidence, images, or the unfinished
CAP-08A `src/vln/mission` core.

### 1.2 Working tree

`git status --short` produced **261 entries** at the start of this audit:

- **14 tracked modifications** (not committed):
  - `runtime_host/CMakeLists.txt`
  - `runtime_host/README.md`
  - `runtime_host/kernel_host.cpp`
  - `src/vln/nav/__init__.py`
  - `src/vln/nav/errors.py`
  - `src/vln/nav/visual_decision.py`
  - `src/vln/stm.py`
  - `src/vln/vlm/nav_prompt.py`
  - `src/vln/vlm/server_client.py`
  - `tests/vln/test_nav_execution.py`
  - `tests/vln/test_nav_prompt.py`
  - `tests/vln/test_server_client.py`
  - `tests/vln/test_stm.py`
  - `tests/vln/test_visual_decision.py`
- **17,157 untracked paths** (`git status --porcelain --untracked-files=all`):
  - `docs/evidence/` — ~4.5 GB of generated CARLA/test evidence.
  - `images/` — ~22 MB of image assets.
  - `src/vln/mission/` — the unfinished CAP-08A Mission core.
  - Many historical reports under `docs/` and the architecture `.docx`.

This report is the **only new file created by CAP-08A-00**. It adds one
untracked path; no existing file was modified.

**CONFIRMED**: the working tree is not clean; no conclusion in this report may
assume a clean checkout.

### 1.3 Embedded Agent-Kernel

Commands:

```bash
git status --short -- Agent-Kernel/
git ls-files Agent-Kernel/ | wc -l
git log -1 --oneline -- Agent-Kernel/
test -e Agent-Kernel/.git
```

Actual result:

| Item | Value |
|---|---|
| Embedded snapshot status | clean (`0` entries) |
| Tracked files | `440` |
| Last VLN-AVP commit touching snapshot | `c25f28e` (`baseline: preserve VLN-AVP real-model text inference chain, tests and vendored Agent-Kernel snapshot`) |
| Nested `.git` | absent (`NO_NESTED_GIT`) |
| Current HEAD commit `8bf61b1` changed Kernel? | no |

**CONFIRMED**: the embedded `Agent-Kernel/` snapshot is clean and was not
modified by this audit.

**UNKNOWN**: the exact upstream Agent-Kernel commit inside the embedded
snapshot cannot be verified from the snapshot itself because there is no nested
`.git`. `runtime_host/README.md` claims a pinned baseline
`a1ea295f0b6da95ccd9140ac7433d8d3bde9b5a2`, but that claim is not independently
provable from the current tree.

### 1.4 Sibling clone

| Path | State |
|---|---|
| `/home/gaosong/Agentic_Program/Agent-Kernel` (task path) | absent |
| `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` | branch `main`, HEAD `dcd1341d768cacd50af640fb47ab627dbf3e1f5e`, clean (`0` status entries) |

**CONFIRMED**: the task-named sibling path does not exist on this machine. The
actual sibling checkout is clean and was only read (HEAD/branch). It was not
modified, pushed, or used by the Host build (see §2.2).

---

## 2. Real Host Build and Execution Chain

### 2.1 Host binaries found

| Path | Size | mtime | SHA-256 |
|---|---:|---|---|
| `/home/gaosong/workspace/Agentic_Program/m1-02a-build/kernel_host` | 351,416 | 2026-10-12 11:55:33 | `821f3e542bb03b0510d186cdb4978eae24b78219e731e9cffe60e29bfeedf16a` |
| `/home/gaosong/workspace/Agentic_Program/m1-04b-build/kernel_host` | 367,160 | 2026-10-12 22:50:21 | `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c` |
| `/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host` | 474,696 | 2026-10-27 10:03:42 | `4a219ceeba7bd18f17b04d80ec9fd858250835e050ce5bb53721e84429570294` |
| **`/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`** | **405,016** | **2026-10-25 20:15:49** | **`29eff93c5cfa7ccdf93a62168d7a1710b178656500e4b22b5ae270df2795e2a0`** |

The CAP-07B-04/05/06 runners default to the last path:

```text
scripts/carla_cap07b04_entry.py:106-108
DEFAULT_KERNEL_HOST = (
    "/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host"
)
```

**CONFIRMED**: this is the Host binary used by the CAP-07B-06 run; the run's
`entry_reestablish/result.json` records the same `host_exe` path.

### 2.2 Build provenance — confirmed source path, but a stale/mismatched artifact

The build directory contains:

```text
CMakeCache.txt:
  CMAKE_HOME_DIRECTORY:INTERNAL=/home/gaosong/workspace/Agentic_Program/VLN-AVP/runtime_host
  AGENT_KERNEL_SOURCE_DIR:UNINITIALIZED=/home/gaosong/workspace/Agentic_Program/VLN-AVP/Agent-Kernel
  CMAKE_BUILD_TYPE:STRING=Release
  CMAKE_CXX_COMPILER:FILEPATH=/usr/bin/c++
```

`build.ninja` compiles:

```text
/home/gaosong/workspace/Agentic_Program/VLN-AVP/runtime_host/kernel_host.cpp
```

and links the embedded Kernel targets:

```text
_agent_kernel/src/runtime_integration/libagent_kernel_runtime_integration.a
_agent_kernel/runtime/libagent_kernel_runtime.a
_agent_kernel/src/libagent_kernel.a
_agent_kernel/src/foundation/libagent_kernel_foundation.a
```

`runtime_host/CMakeLists.txt:60-68` confirms `add_subdirectory` of
`AGENT_KERNEL_SOURCE_DIR` and links `agent_kernel_runtime_integration`,
`agent_kernel_runtime`, `agent_kernel`.

**CONFIRMED**: the binary's build directory was configured against the
**embedded** Agent-Kernel tree, not the sibling clone.

**Critical mismatch (CONFIRMED):**

| Evidence | Committed branch `8bf61b1` | Current working tree | Executed binary `29eff93...` |
|---|---|---|---|
| `runtime_host/kernel_host.cpp` mtime | committed baseline (no bridge) | 2026-10-27 10:02:14 | built 2026-10-25 20:15:49 |
| `runtime_host/CMakeLists.txt` mtime | committed baseline | 2026-10-27 10:02:14 | build config 2026-10-25 20:10:42 |
| `VLN_CARLA_EXEC_BRIDGE` string | absent | present | **present** |
| `vln.parking.carla` string | absent | present | **present** |
| `carla_completed` string | absent | present | **present** |
| `autoware.follow_trajectory` string | absent | present | **absent** |
| `autoware_adapter` in CMake/build | absent | present | **absent** (`build.ninja` has 0 references) |

The binary strings were checked read-only with:

```bash
strings -a /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host
```

Note on `stub_completed`: the literal was not found by `strings`, but the
Host+Bridge integration test `test_simulation_stub_is_unchanged_when_no_bridge_is_configured`
**passed** with this binary. Do not infer that the stub path is absent from the
string observation alone; the Autoware mismatch is the conclusive source/binary
difference.

The committed branch check was:

```bash
git show HEAD:runtime_host/kernel_host.cpp | grep -F 'VLN_CARLA_EXEC_BRIDGE'
git show HEAD:runtime_host/CMakeLists.txt
```

**Conclusion:**

- The executed binary **does contain** the CARLA bridge feature (CONFIRMED by
  strings and by the actual Host+Bridge integration test + CAP-07B-06 runtime
  transactions).
- The executed binary is **not** built from the committed branch's Host source
  (the committed branch has no CARLA bridge source). It was built from an
  uncommitted intermediate version of the working tree.
- The binary predates the current working-tree Autoware adapter:
  `build.ninja` does not compile `autoware_adapter.cpp`, and the binary has no
  Autoware strings. The current source adds Autoware after the binary build.
- The exact source revision used to build the binary is **UNKNOWN**; there is
  no build-time git SHA or source hash in `CMakeCache.txt` / `build.ninja`.
- `runtime_host/README.md` says the build consumes a **clean** Agent-Kernel
  `git archive` tree, but the actual CMakeCache points directly at the embedded
  working tree. Whether that tree was clean at build time is **UNKNOWN**.
- **Do not claim the current committed `runtime_host` source is the source of
  the executed binary.** For CAP-08A, either use the existing binary and record
  its hash, or rebuild from the current working-tree source into a new
  out-of-repo build directory and re-run the Host+Bridge tests.

### 2.3 Actual execution chain in the source

The current working-tree `runtime_host/kernel_host.cpp` implements:

```text
NDJSON stdin
  -> ValidateRequestObject
  -> ExecuteViaKernel
       -> new ak::runtime::Runtime()                         (line 860)
       -> runtime->RegisterCapability("test.echo", ...)       (line 861)
       -> runtime->RegisterCapability("parking.move",
            bridge ? "vln.parking.carla" : "vln.parking.stub",
            invoker)                                         (lines 870-882)
       -> runtime->RegisterCapability("autoware.follow_trajectory",
            "vln.autoware.mock", ...)                         (lines 887-899; current source only)
       -> IssueRuntimeExecutionAuthority(*runtime)            (lines 903-904)
       -> authority.Port().Submit(invocation)                 (line 911)
       -> authority.Port().Observe(request_id)                (line 913)
       -> runtime->GetInvocationResult(request_id)            (lines 917-922)
       -> runtime->Stop()                                     (line 923)
  -> response JSON
```

- **Provider registration/resolution:** `Runtime::RegisterCapability` writes
  `capability name -> CapabilityBinding(provider, invoker)` into the Runtime's
  `CapabilityResolver`. `CapabilityResolver::Resolve(descriptor)` uses
  `descriptor.capability.name` and returns the registered `CapabilityBinding`
  (`Agent-Kernel/runtime/src/capability_resolver.cpp:33-59`,
  `:92-107`). `Runtime::Run` then calls `resolver_.Resolve(...)`,
  `BuildExecutionBinding(...)` and `executor_.Execute(...)`
  (`Agent-Kernel/runtime/src/runtime.cpp:190-216`).
  **CONFIRMED**.
- **Execution authority:** the only production issuer is
  `IssueRuntimeExecutionAuthority(Runtime&)`; it constructs a
  `RuntimePublicApiAdapter` bound to the Runtime
  (`Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp:83-88`).
  The Host uses this path. **CONFIRMED**.
- **Known authority limitation:** `RuntimePublicApiAdapter` still has a public
  constructor (`...runtime_public_api_adapter.hpp:71`) and `Runtime::Run` is
  public (`Agent-Kernel/runtime/include/runtime.h:98`). The authority handle is
  the intended integration path, not a universal type-level boundary. This is
  also stated in `runtime_host/README.md` "Known limits". **CONFIRMED**.
- **Result return:** `Runtime::Run` stores `ExecutionResult` by `request_id`;
  `RuntimePublicApiAdapter::Observe` retrieves it and returns an
  `RuntimeObservation` (`...runtime_public_api_adapter.cpp:225-245`). The Host
  maps `submission_status`, `observation_status`, `execution_status` and
  `output` into the response (`kernel_host.cpp:925-962`). **CONFIRMED**.

### 2.4 Stub vs CARLA

Current source (`runtime_host/kernel_host.cpp`):

- `kParkingProviderId = "vln.parking.stub"` (line 117).
- `kParkingCarlaProviderId = "vln.parking.carla"` (line 118).
- `RunParkingMoveStub` returns `status="stub_completed"` (lines 301-318).
- `LoadCarlaBridgeConfig` reads `VLN_CARLA_EXEC_BRIDGE`,
  `VLN_CARLA_EXEC_TOKEN`, `VLN_CARLA_EXEC_TIMEOUT_MS` (lines 134-136,
  352-396).
- A configured-but-invalid bridge makes `main` exit with code `3`; it never
  silently falls back to the stub (`lines 1001-1008`).
- `RunParkingMove` chooses stub when no bridge is configured, otherwise
  `RunParkingMoveCarla` (lines 628-636).
- `RunParkingMoveCarla` sends the request with token/request_id/intent_id/
  capability_id/payload, validates request_id/intent_id/target/status/vehicle
  pre/post/stopped/stop_reason, recomputes `moved_m`, and returns output v2
  (lines 490-626).

**CONFIRMED** from current source. **TESTED** by the Host+Bridge integration
tests (see §3.4). **RUNTIME_PROVEN** by CAP-07B-06 evidence for the
2026-10-25 binary (see §3.5).

### 2.5 Host status summary

| Claim | Status |
|---|---|
| Host binary path/hash/mtime | CONFIRMED |
| Build configured against embedded Agent-Kernel | CONFIRMED |
| Executed binary contains CARLA bridge | CONFIRMED (strings + integration test + runtime evidence) |
| Executed binary built from committed branch Host source | **CONFIRMED MISMATCH** (committed branch lacks bridge source) |
| Executed binary built from current working-tree source | **UNKNOWN** (binary older, lacks Autoware; exact revision not recorded) |
| Exact embedded Kernel revision at build time | **UNKNOWN** |
| Host uses `IssueRuntimeExecutionAuthority` path | CONFIRMED |
| Provider resolution through `CapabilityResolver` | CONFIRMED |
| Invalid bridge config fails closed | CONFIRMED + TESTED |
| Host one Runtime per request | CONFIRMED |

---

## 3. VLN-AVP Bridge and Authorization Path

### 3.1 Two distinct authorization layers

The real parking path has two separate authorization layers:

1. **Kernel-level execution authority** (C++ Host):
   `IssueRuntimeExecutionAuthority(Runtime&)` -> `RuntimePublicApiAdapter` ->
   `Runtime::Run` -> `CapabilityResolver` -> `Executor` -> invoker.
   This authorizes one Kernel invocation.
2. **CARLA-level single-use permit** (Python bridge):
   `CarlaExecutionBridge.register_permit(...)` -> token check -> permit
   consumption -> intent/target/payload match -> one in-flight handler call.
   This authorizes exactly one CARLA motion segment.

Neither layer replaces the other. The Host must still go through the Kernel
authority; the Python bridge must still see a matching permit and token.

**CONFIRMED** by source: `kernel_host.cpp:903-923`,
`runtime_public_api_adapter.cpp:83-88`, `src/vln/carla/kernel_bridge.py:211-244`,
`:264-351`.

### 3.2 Bridge protocol and validation

`src/vln/carla/kernel_bridge.py`:

- Request fields: `protocol_version=1`, `request_id`, `intent_id`,
  `capability_id=parking.move`, `token`, `payload` (AgentIntent).
- Token: `hmac.compare_digest(token, self._token)` (`:313-317`).
- Protocol/capability/request_id/intent_id/payload shape and
  `contract_version/action/intent_id/target` validation (`:319-338`).
- Permit: single-use pop by `request_id`; intent_id and target must match
  (`:264-275`); payload must equal the registered permit payload (`:343-351`).
- One in-flight execution guard (`:354-357`); only then is the handler called
  (`:358-365`).
- Result validation: status in `{completed, stopped, failed}`, finite
  `pre_state/post_state`, non-blank `stop_reason`, boolean `stopped`, and a
  `completed` result must be stopped (`:370-393`).
- The Host response receives a **summary** `vehicle` object: status,
  pre/post state, stopped, stop_reason, moved_m, and selected diagnostic keys.
  Full `records` are intentionally **not** forwarded to the Host because a
  full parking result can exceed the 1 MB bridge limit; they remain in the
  bridge transaction (`:410-448`).
- `request_id` is a correlation id, not an idempotency key; there is no
  distributed exactly-once claim (`module docstring, lines 21-23`).

**CONFIRMED** from source.

### 3.3 Handler call sites in the real parking chain

| Runner | Bridge construction / handler | Permit registration | Host request |
|---|---|---|---|
| CAP-07B-04 Entry | `scripts/carla_cap07b04_entry.py:1498-1523` defines `_handle_kernel_execution` and constructs `CarlaExecutionBridge` | `:960`, `:1061` `bridge.register_permit(...)` | `:992`, `:1093` `host_client.send(request)` |
| CAP-07B-05 Refinement | `scripts/carla_cap07b05_refine.py:138-194` `_run_phase` | `:162` | `:194` |
| CAP-07B-06 Final | Reuses the Entry/Refinement chain; final verification itself is read-only and makes no Kernel call | — | — |

The handler in the Entry runner dispatches to `_drive_terminal_phase` or
`_drive_entry_segment` (`entry04:1498-1515`); the Refinement runner uses the
same terminal controller through `_run_phase`. The bridge permit context carries
the arbitrated route/plan and the preflight/budget context.

**CONFIRMED** from source.

### 3.4 Tests

Executed read-only tests (no CARLA; no model service):

```bash
python -m pytest tests/vln/test_carla_kernel_bridge.py -q
# 10 passed

VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  python -m pytest tests/integration/test_carla_kernel_execution.py -q
# 8 passed, 1 failed
```

Bridge unit tests cover token mismatch, missing permit, intent/target mismatch,
single-use/duplicate request, failed handler, stop diagnostics, completed
without stop, handler exception, duplicate permit registration.

Host+Bridge integration results:

- **Passed**: real Host reaches the Python bridge through the Kernel path;
  missing permit keeps the Kernel path failed and runs no handler; target
  mismatch is rejected before the handler; wrong token never reaches the
  handler; invalid bridge configuration fails closed at startup; capability
  execution failure is not reported as success; handler exception is
  correlated and fails the Kernel execution; Kernel execution timeout is
  reported as failure; simulation stub is unchanged with no bridge.
- **Failed**: `test_agent_intent_reaches_carla_bridge_through_real_kernel`
  fails at `tests/integration/test_carla_kernel_execution.py:146` because the
  test expects `output["vehicle"]["records"]`, while the bridge intentionally
  does not forward `records` to the Host (`kernel_bridge.py:410-433`). The
  assertions before that line (status `carla_completed`, execution mode,
  capability/action, intent_id, request_id, target, moved_m, stopped) passed.
  This is a **stale test/implementation contract**, not a runtime failure.

**TESTED**: bridge unit path 10/10; Host+Bridge path 8/9, with one stale
summary-shape assertion. The integration test failure must not be reported as a
Host authorization failure.

### 3.5 Existing real runtime evidence (CAP-07B-06)

The CAP-07B-06 run used the same Host binary:

`docs/evidence/vln-carla-cap-07b-06/entry_reestablish/result.json`:

```json
"agent_kernel": {
  "host_exe": "/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host",
  "bridge_endpoint": "127.0.0.1:38229",
  "capability_id": "parking.move",
  "capability_provider": "vln.parking.carla",
  "single_use_permits": true,
  "token_recorded": false,
  "execution_timeout_ms": 180000
}
```

`docs/evidence/vln-carla-cap-07b-06/kernel_correlations.json` contains 6
transactions:

- 4 Entry rounds: `cap07b-04-s01`, `-s02`, `-t03`, `-t04`;
- 2 Refinement rounds: `cap07b-05-r01`, `-r02`;
- all `execution_status=completed`, `request_ok=true`,
  `phase_success=true`, `transaction_present=true`.

`entry_reestablish/kernel_bridge_transactions.jsonl` and
`refinement_reestablish/kernel_bridge_transactions.jsonl` each contain 6
transactions; all 6 are `authorized=true`, `handler_started=true`,
`handler_finished=true`, `status=completed`.

`docs/evidence/vln-carla-cap-07b-06/result.json` records
`status=PASS`, `decision=PARKING_COMPLETED`, `parking_completed=true`.

**RUNTIME_PROVEN** for the 2026-10-25 Host binary and the CAP-07B-06 run:
the Kernel-authorized `parking.move` capability reached the Python CARLA
bridge, executed real segments, and returned the measured post-state. This is
single-executor simulation evidence, not production safety certification.

**UNKNOWN**: whether the current committed/working Host source would produce
byte-identical behavior; the binary/source mismatch in §2.2 must be resolved
before claiming that.

---

## 4. Persistent Session Gap

### 4.1 Actual creation and lifecycle

| Evidence | Finding |
|---|---|
| `runtime_host/kernel_host.cpp:859-860` | `ExecuteViaKernel` creates a **new** `ak::runtime::Runtime()` for every request. |
| `kernel_host.cpp:923` | The Host calls `runtime->Stop()` after each request. |
| `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp:156-163` | `Submit` builds a **new** `Session` via `SessionBuilder`, then `Initialize()`/`Activate()`. |
| `runtime_public_api_adapter.cpp:165` | Creates **one** Workflow for the invocation. |
| `runtime_public_api_adapter.cpp:171` | Adds **one** Task with the invocation descriptor. |
| `runtime_public_api_adapter.cpp:178` | `runtime_.Run(*session)` executes it. |
| `Agent-Kernel/runtime/src/runtime.cpp:73-85` | `Runtime::Run` requires `RuntimeState::kCreated` and Session state `kReady`. |
| `runtime.cpp:262` | After execution the Runtime calls `session.Shutdown()`. |
| `Agent-Kernel/src/session.cpp:41-53` | `Initialize` only Created→Initialized; `Activate` only Initialized→Ready; `Shutdown` sets `kCompleted`; no re-activation. |

**CONFIRMED**: **no Session survives across multiple
`RuntimeInvocationRequest`s.** Each invocation gets a fresh Runtime and a fresh
Session. The `SessionBuilder` counter is per adapter instance
(`runtime_public_api_adapter.hpp:117`), not a persistent session registry.

### 4.2 Multiple Tasks / multiple Workflows

- The Session API supports multiple workflows: `Session::CreateWorkflow()`
  (`session.hpp:93-97`).
- The Workflow API supports multiple tasks: `Workflow::AddTask()`
  (`workflow.hpp:100-105`).
- **However**, the Host path creates exactly one workflow and one task per
  invocation (`runtime_public_api_adapter.cpp:165-171`).
- There is no Host/API path that associates multiple
  `RuntimeInvocationRequest`s with one Session, and no Session correlation
  field on the request/response.

**CONFIRMED**: multi-task/Session composition exists as Kernel API capability,
but is **not exercised or exposed** by the current Host execution path.

### 4.3 Pause / resume / cancel / failure

| Capability | Actual support |
|---|---|
| Session pause/resume | **absent** — Session has Initialize/Activate/Shutdown/Destroy only (`session.hpp:87-90`). |
| Workflow pause/resume | **absent** — Workflow has Initialize/Activate/Complete/Start/Cancel/Destroy (`workflow.hpp:92-97`). |
| Workflow cancel | `Workflow::Cancel()` sets `kFailed` (`workflow.cpp:69`); Runtime calls it on workflow failure (`runtime.cpp:250`). |
| Task reset/complete | `Task::Complete()` and `Task::Reset()` (`task.cpp:55-70`); not used by Host across requests. |
| Runtime stop | `Runtime::Stop()` is called after each Host request (`kernel_host.cpp:923`). |
| Planner suspend/resume | Planner has `Suspend()`/`Resume()` services (`planner_services.hpp:59-60`) and a `Suspended` lifecycle state (`planner_state.hpp:8`), but this is **Planner**, not Session/Runtime, and is not wired into the Host. |

**CONFIRMED**: no persistent Session pause/resume/cancel; a failed workflow is
cancelled, and the Session is shut down. There is no external Host API to pause
or resume a Session.

### 4.4 CAP-08A implication

A multi-step Mission cannot rely on Kernel Session continuity. The Mission
Orchestrator must own mission state in VLN-AVP and treat each Kernel
`parking.move` invocation as a one-shot transaction. If true Kernel Session
persistence is required, it needs a new Runtime/Adapter composition that owns a
long-lived Session; that composition does not exist in the current Host.

**UNKNOWN**: whether a future Kernel Host can safely keep one Session across
multiple capability invocations without violating Runtime's one-shot state
machine; the current code explicitly requires `kCreated` and calls
`Shutdown()`.

---

## 5. Context Runtime Integration Gap

### 5.1 Interfaces exist

- `ak::context::Context` (`Agent-Kernel/include/agent_kernel/context/context.hpp:42`)
  owns identity, configuration, a `ContextStore`, and five services:
  Creation, Access, Update, Composition, Release
  (`context_services.hpp:51-190`).
- `ContextStore` is private to the Context boundary;
  `ContextAgentContract` is the Agent-facing contract.
- Context header explicitly states:
  > "Context does not coordinate peers and performs no Runtime action
  > (Phase 2: no Runtime integration)."
  (`context.hpp:22-25`)

**CONFIRMED**: the Context interface and services are real.

### 5.2 Actual Context/Runtime composition exists outside the Host

- `ak::runtime_backed_agent::RuntimeBackedExecutionComposition` takes
  `ak::agent::RuntimeInteractionPort&`, `ak::context::Context&` and a
  `ContextObjectId` (`runtime_backed_execution_composition.hpp:86-92`).
- `InvokeTool` submits one request, observes it, and
  `ApplyObservation` updates Context through
  `ContextAgentContract::Update()` Begin/Apply/Complete
  (`runtime_backed_execution_composition.cpp:70-146`).
- `FirstWorkingAgentComposition` creates/initializes/activates a Context object
  (`first_working_agent_composition.cpp:154-180`) and reads/updates it during
  its cycle (`:309-325`, `:431-437`).
- These are **Agent-owned compositions**, used by
  `ModelToRuntimeDecisionComposition` and Kernel tests
  (`Agent-Kernel/tests/model_to_runtime/model_to_runtime_composition_test.cpp`),
  not by `kernel_host.cpp`.

**CONFIRMED**: a real Runtime-observation→Context-update composition exists at
the Agent composition layer. It is **not** the Host CARLA execution path.

### 5.3 Host / Planner / Executor do not read or update Context

- `runtime_host/kernel_host.cpp` contains no `Context` include or usage
  (`grep -nE "Context|context" runtime_host/kernel_host.cpp` returns no
  matches).
- `RuntimePublicApiAdapter` has no Context reference; it only implements
  `Submit`/`Observe` and capability bootstrap.
- `Runtime` / `Scheduler` / `Executor` / `CapabilityResolver` contain no
  Context usage (`grep` over `Agent-Kernel/runtime/src` and
  `Agent-Kernel/src/runtime_integration` returns no Context hits).
- `Planner` explicitly does not coordinate Context (`planner.hpp:1-45`,
  "NON-responsibilities").
- `Context` and `Session` have no ownership/lifecycle relationship; Context is
  not created by Runtime or Session.

**CONFIRMED**: the actual `kernel_host.cpp` → `Runtime` → capability →
CARLA bridge path does **not** read or update Context. Planner and Executor do
not read or update Context either.

### 5.4 CAP-08A implication

For CAP-08A, keep the Mission Context in the VLN-AVP Python layer (or a new
VLN-AVP mission package) and do not assume Kernel Context is available in the
Host path. If Kernel Context integration is required, it must be added at a new
Agent/Runtime composition layer and tested; it is not a switch or an existing
Host feature.

**UNKNOWN**: whether the existing `RuntimeBackedExecutionComposition` can be
reused by the Host CARLA path without a new composition root; its constructor
requires an Agent-owned `RuntimeInteractionPort` and a Context object, neither
of which the current Host owns.

---

## 6. Planner Entry Point

### 6.1 Engine interface and Planner constructor

- `IPlanningEngine` (`Agent-Kernel/include/agent_kernel/planner/planning_engine.hpp:48-68`)
  has:
  - `HasOutcome(session_id, request_id)` — non-blocking, noexcept;
  - `Outcome(session_id, request)` — at most once, noexcept.
- `ImmediatePlanningEngine` is the deterministic default (`:70-79`).
- `Planner(PlannerIdentity, IPlanningEngine&, PlannerConfiguration = {})`
  (`planner.hpp:58`) stores a **non-owning** `IPlanningEngine* engine_`
  (`planner.hpp:109`).

**CONFIRMED**: the injection point is the `IPlanningEngine&` constructor
argument. Engine lifetime must be >= Planner lifetime.

### 6.2 AgentPlannerHost currently hardcodes the engine

- `AgentPlannerHost` owns `ImmediatePlanningEngine engine_`,
  `Planner planner_`, `AgentPlannerBinding binding_`
  (`agent_planner_host.hpp:52-55`).
- Its constructor hardcodes `engine_()` and
  `planner_(identity, engine_, std::move(configuration))`
  (`agent_planner_host.cpp:17-20`).
- There is no constructor parameter or setter for a custom engine.

**CONFIRMED**: a Taichu engine cannot be injected through the current
`AgentPlannerHost` constructor without a small composition change.

### 6.3 Planner is not wired into the Host

- `grep -rn "Planner|AgentPlannerHost|IPlanningEngine"` over
  `runtime_host/`, `Agent-Kernel/runtime/src`,
  `Agent-Kernel/src/runtime_integration` returns no Host/runtime usage.
- `AgentPlannerHost` appears only in
  `Agent-Kernel/tests/agent_planner/` and `Agent-Kernel/src/agent_planner/`.
- The Host registers capabilities and executes them directly; it has no
  planning step and no Planner object.

**CONFIRMED**: Planner is a Kernel boundary with tests, not part of the actual
Host CARLA execution path.

### 6.4 Minimal Taichu extension path

The smallest extension consistent with the current design:

1. Implement `IPlanningEngine` (`HasOutcome`/`Outcome`) with a Taichu-backed
   engine.
2. Inject it via `ak::planner::Planner(identity, engine, config)` directly, or
   add a constructor/owner to `AgentPlannerHost` that accepts a custom engine
   instead of the hardcoded `ImmediatePlanningEngine engine_`.
3. Add a composition root that connects Planner results to
   `RuntimeBackedExecutionComposition` / `RuntimeInteractionPort` and Context.
   This composition does not exist in the Host today.
4. Keep the existing `RuntimeExecutionAuthority` path for execution; do not
   let the Planner invoke `Runtime::Run` directly.

**CONFIRMED**: the engine/Planner injection point exists.
**UNKNOWN**: the end-to-end Planner→Runtime→Context composition for the Host;
it is not present in the current code.

---

## 7. CAP-08A Minimal Dependencies and Risks

### 7.1 Recommended minimal CAP-08A dependency set

| Dependency | Recommendation |
|---|---|
| Motion execution | Keep the existing `parking.move` Host capability + `CarlaExecutionBridge`; one single-use permit per motion skill. |
| Host artifact | Either use the existing binary `29eff93...` and record its path/hash, or rebuild from the current working-tree `runtime_host` source into a new out-of-repo build dir; do not claim the committed-branch Host source is the executed one. |
| Mission state | Own `MissionContext`, skill execution ids, mission events and completion decision in VLN-AVP; do not rely on Kernel Session persistence. |
| Correlation | Record `mission_id`, `skill_execution_id`, Kernel `request_id`/`intent_id`, bridge transaction and real pre/post state in the VLN-AVP adapter layer. |
| Context | Keep Mission Context in Python; Kernel Context is not wired into the Host path. |
| Planner | Use a deterministic VLN-AVP planner for CAP-08A; Taichu `IPlanningEngine` is a later (CAP-08B) composition change. |
| Completion | Use `FinalParkingVerifier` + `ParkingCompletionGate` as the only completion authority; never infer completion from Host `execution_status`. |
| Safety | Preserve route arbitration, safety preflight, single-use permits, token checks and `SAFE_STOP`; no bypass. |

### 7.2 Risks

| Risk | Severity | Evidence | Required action |
|---|---|---|---|
| Executed binary is not built from committed branch source | **High** | Committed `runtime_host/kernel_host.cpp` has no CARLA bridge markers; working tree does; binary does; binary mtime 2026-10-25 < source 2026-10-27 | Rebuild from a recorded source revision, or document the binary as the authoritative artifact; do not claim current-source equivalence. |
| Binary lacks Autoware adapter while current source has it | Medium | `build.ninja` has 0 `autoware_adapter`; binary lacks Autoware strings; current source/CMake include it | Rebuild and re-run tests if Autoware is in scope; otherwise explicitly exclude it. |
| Exact embedded Kernel revision unknown | Medium | No nested `.git`; README pinned baseline is a claim, not build metadata | Record the Kernel snapshot hash/revision in the build evidence. |
| No persistent Session across requests | **High** | New Runtime per Host request; new Session per Submit; `Session::Shutdown()` after Run | Keep Mission state in VLN-AVP; do not assume Session continuity. |
| No Host Context integration | **High** | `kernel_host.cpp` has no Context; Planner/Executor no Context | Keep Mission Context in VLN-AVP; plan a new composition if Kernel Context is required. |
| No Planner in Host | Medium | No Planner usage in `runtime_host`; `AgentPlannerHost` only in tests | Implement a new composition for Taichu Planner; deterministic planner in VLN-AVP for CAP-08A. |
| Bridge integration test has one stale failure | Low | `records` assertion at `tests/integration/test_carla_kernel_execution.py:146`; bridge intentionally strips `records` | Fix test expectation or bridge contract before CI gating; do not treat as authorization failure. |
| Host authority boundary is not universal | Medium | Public `RuntimePublicApiAdapter` constructor; public `Runtime::Run` | Keep using `IssueRuntimeExecutionAuthority`; do not add bypasses. |
| No concurrency/cancel/timeout/exactly-once in Host | Medium | README "Known limits"; one Runtime per request; single-threaded | Mission orchestrator must be sequential and fail-closed; no blind retries. |
| Working tree has 4.5 GB evidence / 22 MB images / uncommitted source | Medium | `git status` counts; `du -sh docs/evidence images` | Do not commit large evidence; record paths/hashes; decide separately which Host source changes to commit. |
| CAP-08A Mission core is untracked | Medium | `src/vln/mission/` is untracked; commit `8bf61b1` excluded it | Review/commit separately under explicit authorization before claiming repo reproducibility. |

### 7.3 Open questions (UNKNOWN)

1. What exact `runtime_host/kernel_host.cpp` revision produced the
   `29eff93...` binary? (No build-time source hash/SHA recorded.)
2. Was the embedded Agent-Kernel tree clean at build time, or was it a dirty
   working tree? (README says clean `git archive`; CMakeCache points at the
   working tree.)
3. Can the existing binary be rebuilt reproducibly from the current committed
   branch? (No: the committed branch lacks the CARLA bridge Host source.)
4. Can a future Host keep one Session across multiple capability invocations
   without violating the Runtime's one-shot `kCreated` requirement? (Current
   code: no.)
5. Can the existing `RuntimeBackedExecutionComposition` be reused by the Host
   CARLA path without a new composition root? (It requires a Context and an
   Agent-owned port; the Host does not own either.)

---

## 8. Audit Conclusion

- **Report path:** `docs/CAP-08A-00-BASELINE.md`
- **Current branch:** `cap-07b-06-final-parking`
- **Current HEAD:** `8bf61b1f0aaf851294b542ce72a2114c967de623`
- **Remote feature HEAD:** same
- **Working tree at audit start:** 261 `git status --short` entries
  (14 tracked modifications, 17,157 untracked paths); this report is the only
  new file created by the audit. After writing this report the status count is
  262 (the report is the only new untracked path; the 14 tracked modifications
  are unchanged).
- **No CARLA experiment** was started.
- **No Taichu/model service** was contacted, restarted or reconfigured.
- **No git reset/clean/stash/commit/push** was performed.
- **No existing project file** was modified.

### CAP-08A implementation recommendation

Proceed with a **VLN-AVP-owned Mission Orchestrator** that:

1. keeps Mission Context, skill execution ids and completion decision in
   VLN-AVP;
2. treats each Kernel `parking.move` invocation as a one-shot transaction;
3. registers exactly one single-use CARLA bridge permit per motion skill;
4. records mission/skill/request/transaction correlation in the VLN-AVP
   adapter layer;
5. uses the existing `FinalParkingVerifier` + `ParkingCompletionGate` as the
   only completion authority;
6. does **not** rely on Kernel Session persistence, Host Context integration,
   or Host Planner in CAP-08A;
7. before claiming reproducibility, either records the existing Host binary
   `29eff93...` as the execution artifact or rebuilds the Host from a committed
   source revision and re-runs the Host+Bridge tests.

The current Host CARLA execution chain is real and runtime-proven for the
CAP-07B-06 binary/run, but the committed branch and the executed Host source are
not the same artifact. That mismatch is the main baseline risk for CAP-08A.

---

## Appendix A — Commands and outputs used

### Git

```bash
git branch --show-current                 # cap-07b-06-final-parking
git rev-parse HEAD                        # 8bf61b1f0aaf851294b542ce72a2114c967de623
git rev-list --left-right --count origin/main...HEAD   # 0  1
git status --short | wc -l                # 261
git diff --name-only HEAD | wc -l         # 14
git status --porcelain --untracked-files=all | awk '$1=="??"' | wc -l  # 17157
```

### Host binary

```bash
file /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host
sha256sum /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host
stat -c '%n size=%s mtime=%y' .../kernel_host
```

### Tests executed in this audit (no CARLA)

```bash
python -m pytest tests/vln/test_carla_kernel_bridge.py -q
# 10 passed

VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  python -m pytest tests/integration/test_carla_kernel_execution.py -q
# 8 passed, 1 failed
```

The single integration failure is the stale `records` expectation at
`tests/integration/test_carla_kernel_execution.py:146`; the Host/Bridge output
before that assertion matched `carla_completed`, `execution_mode=carla`,
`action=parking.move`, intent/request ids, target, moved_m and stopped. The
bridge intentionally does not forward `records` to the Host
(`src/vln/carla/kernel_bridge.py:410-433`).

### Existing runtime evidence (not a new CARLA run)

```text
docs/evidence/vln-carla-cap-07b-06/entry_reestablish/result.json
docs/evidence/vln-carla-cap-07b-06/kernel_correlations.json
docs/evidence/vln-carla-cap-07b-06/entry_reestablish/kernel_bridge_transactions.jsonl
docs/evidence/vln-carla-cap-07b-06/refinement_reestablish/kernel_bridge_transactions.jsonl
docs/evidence/vln-carla-cap-07b-06/result.json
```
