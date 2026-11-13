# CAP-08A-01 — Persistent Robotic Agent Runtime 与真实 CARLA 多轮执行闭环

Date: 2026-10-31
Scope: Agent-Kernel persistent Session + Context Runtime Integration, executed
through one new Kernel Host and a real CARLA Entry chain.

**Verdict: PASS — CAP-08A-01 core objective (P0/P1/P2/P3 all have real
evidence).**

Important scope note: this is **not** a full parking completion. The real run
completed the Entry stage (`ENTRY_COMPLETED`) and four real `parking.move`
rounds in one Kernel Session; `parking_completed = false` and no
`PARKING_COMPLETED` claim is made. CAP-08B (Taichu Kernel Planner) remains out
of scope.

---

## 1. Implementation Summary

- New Host built from the current working-tree source and the embedded
  `VLN-AVP/Agent-Kernel` snapshot.
- Kernel Runtime gained a persistent-workflow execution path:
  `Runtime::RunWorkflow(session, workflow_id, keep_session_active)`.
- `RuntimePublicApiAdapter` gained a persistent-Session mode: each Submit
  creates a new Workflow/Task in the supplied Session and runs only that
  Workflow; the Session remains `READY`.
- `IssueRuntimeExecutionAuthority(Runtime&, Session&, bool)` was added as the
  persistent-session authority factory.
- The Host now owns a map of real `ak::Session` objects and real
  `ak::context::Context` objects. Each session has one Context Object; the Host
  reads it before execution, checks `expected_context_revision`, executes the
  Kernel capability, writes the real execution feedback to Context, and returns
  `context_before` / `context_after` / task/workflow ids.
- Host control-plane requests: `session.create`, `session.get`, `session.close`.
  A closed session rejects later requests with `session-closed`; two sessions
  are isolated.
- The Python IPC envelope/client/request builder gained optional
  `session_id`, `expected_context_revision`, `domain` and optional response
  fields; the original one-shot request/response shape is unchanged when those
  fields are absent.
- The Entry runner sends every `parking.move` request with the same persistent
  Session id and the current expected Context revision; the new CAP-08A-01
  runner verifies the two-round continuity and closes the Session.

---

## 2. Repository and Build Baseline

### 2.1 Git

| Item | Value |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `8bf61b1f0aaf851294b542ce72a2114c967de623` |
| HEAD subject | `feat: complete CAP-07B-06 final parking verification and gate` |
| `origin/cap-07b-06-final-parking` | same commit |
| `origin/main` | `2d88614bff8ccef2897b8178bf30a2835166c8b0` |
| Working tree | 274 `git status --short` entries before this report; 275 including this report |
| Tracked modifications | 24 (5 embedded Agent-Kernel files + protocol + runtime_host + scripts + src + pre-existing unrelated work) |
| New CAP-08A-01 files | runner, persistent-session integration test, evidence directory, this report |

The embedded Agent-Kernel snapshot was modified (allowed by the task). The
sibling clone `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` remains
clean at `dcd1341d768cacd50af640fb47ab627dbf3e1f5e`; it was not modified or
used by the build. No commit, push, reset, clean or stash was performed.

### 2.2 New Host build

Build command:

```bash
cmake -S runtime_host \
  -B /home/gaosong/workspace/Agentic_Program/m1-cap08a01-build \
  -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DAGENT_KERNEL_SOURCE_DIR=/home/gaosong/workspace/Agentic_Program/VLN-AVP/Agent-Kernel \
  -DNLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include

cmake --build /home/gaosong/workspace/Agentic_Program/m1-cap08a01-build \
  --target kernel_host -j 4
```

Build result:

| Item | Value |
|---|---|
| Host path | `/home/gaosong/workspace/Agentic_Program/m1-cap08a01-build/kernel_host` |
| SHA-256 | `68e7f8d5416620dd051ca68a6370cf9a26fda484a14de216b828f0caa032e6e4` |
| Size | 594,952 bytes |
| Build type | Release |
| CMake source | `VLN-AVP/runtime_host` |
| Kernel source | `VLN-AVP/Agent-Kernel` (embedded) |
| Linked Context target | `agent_kernel_context` added to `runtime_host/CMakeLists.txt` |
| Binary/source provenance | `docs/evidence/cap-08a-01/host_binary.json`, `docs/evidence/cap-08a-01/build/CMakeCache.txt`, `docs/evidence/cap-08a-01/build/build.ninja` |

The host binary used in the real run is this new binary, not the historical
CAP-07B-06 binary. The build configuration and binary hash are recorded in
evidence.

---

## 3. Kernel Persistent Session

### 3.1 Kernel changes

| File | Change |
|---|---|
| `Agent-Kernel/runtime/include/runtime.h` | Added `RunWorkflow(session, workflow_id, keep_session_active)` and private `RunImpl`. |
| `Agent-Kernel/runtime/src/runtime.cpp` | `RunImpl` executes either all workflows (original `Run`) or exactly one workflow (persistent path); a persistent run leaves the Session `READY` and does not emit/shutdown Session lifecycle. |
| `Agent-Kernel/include/agent_kernel/runtime_integration/runtime_public_api_adapter.hpp` | Added persistent-Session constructor and members. |
| `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp` | Persistent mode creates a new Workflow/Task in the supplied Session and calls `Runtime::RunWorkflow`; original one-shot mode unchanged. |
| `Agent-Kernel/include/agent_kernel/runtime_integration/runtime_execution_authority.hpp` | Added persistent authority factory declaration. |
| `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp` | Implemented `IssueRuntimeExecutionAuthority(Runtime&, Session&, bool)`. |

### 3.2 Host ownership and behavior

`runtime_host/kernel_host.cpp` now keeps:

```text
g_sessions: session_id -> PersistentSession {
    unique_ptr<ak::Session> session;
    unique_ptr<ak::context::Context> context;
    ContextObjectId context_object_id;
    revision, turn, context_json;
}
```

- Session creation: `ak::SessionBuilder` -> `Initialize()` -> `Activate()`.
- Each `parking.move` request creates a **new Runtime** (Runtime remains
  one-shot) and a **new Workflow/Task** in the persistent Session; only that
  Workflow runs (`Runtime::RunWorkflow`).
- The Session stays `READY` across rounds; `session.get` after four rounds
  reports `workflow_count=4`, `task_count=4`, `context_revision=4`, `turn=4`.
- `session.close` calls Context release, `Session::Shutdown()`, and
  `Session::Destroy()`; later requests with that id receive `session-closed`.
- Two different session ids have independent Sessions and Contexts.

**Real evidence:** the CAP-08A-01 run used one Session
`cap08a-01-s1-1793419288` for 4 rounds; task ids `1001`–`1004`, workflow ids
`2001`–`2004`. The `session.get` output shows all four workflows in `COMPLETED`
state with one task each.

---

## 4. Kernel Context Runtime Integration

### 4.1 Context object and update path

- Each persistent session owns a real `ak::context::Context` with one
  `ContextObject` in category `vln.mission`.
- Initial Context content:
  `{"session_id": ..., "turn": 0, "context_revision": 0, "status": "created"}`.
- Before execution the Host reads the Context via
  `ContextAccessService::InspectObject` and returns it as `context_before`.
- If `expected_context_revision` is present and does not match the Session
  revision, the Host rejects **before** any Kernel/bridge execution.
- After execution the Host writes a Context Object via
  `ContextUpdateService::BeginUpdate / ApplyUpdate / CompleteUpdate`.
  The content includes:
  - session id, turn, context revision;
  - request id, capability id, task id, workflow id;
  - status, execution status, observation status;
  - VLN-AVP `domain` (mission id, skill execution id, phase, bay id, route id);
  - parsed AgentIntent;
  - parsed bridge output and `vehicle` pre/post state, moved_m, stop_reason;
  - `real_carla_execution` flag;
  - error information on failure.
- Context revision increments only after a successful Context update. On
  failure the Host returns `context_updated=false` and marks the response
  observation as failure; it does not record success.

### 4.2 Real CARLA continuity evidence

First round:

- Context before: `turn=0`, `status=created`.
- Request: `cap07b-04-s01-req-10772724`, phase `ARC_ENTRY`.
- Real CARLA: pre `(-3.9963, -17.1861)`, post `(-5.7311, -20.6985)`,
  moved `3.9175 m`.
- Context after: `turn=1`, revision 1, `status=completed`,
  `real_carla_execution=true`.

Second round:

- Context before: `turn=1`, post `(-5.7311, -20.6985)` — exactly the first
  round's Context post-state.
- Request: `cap07b-04-s02-req-10773057`, phase `FINAL_STRAIGHT` (domain).
- Real CARLA: pre `(-5.7311, -20.6985)`, post `(-9.475, -21.5435)`,
  moved `3.838 m`.
- Context after: `turn=2`, revision 2.

Rounds 3 and 4 are the terminal phases; their Context revisions are 3 and 4.
The `session.get` after four rounds reports the final Context with
`status=completed` and the final vehicle post-state.

### 4.3 Boundary note

Context read/write is implemented at the **Kernel Host composition layer**
using the real Kernel `ak::context::Context` services. The `Runtime`/
`Executor` internals do not directly read Context; they receive the capability
invocation as before. This is the minimal integration consistent with the
existing Runtime boundary and is exercised by the real run. If a future stage
requires Context access inside Runtime/Executor internals, that is a further
Kernel change and is not claimed here.

---

## 5. Real CARLA Two-Round Closed Loop

Runner:
`scripts/carla_cap08a01_persistent_session.py`

Command (CARLA 0.10.0, UndergroundCarPark):

```bash
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08a01_persistent_session.py \
  --output-dir docs/evidence/cap-08a-01 \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-cap08a01-build/kernel_host
```

Result: `PASS`, exit code 0.

### 5.1 Session / Task / Workflow / Context

| Round | Phase | Request id | Session | Task | Workflow | Context rev | Turn | Real CARLA pre → post |
|---|---|---|---|---|---:|---:|---:|---|
| 1 | `ARC_ENTRY` | `cap07b-04-s01-req-10772724` | `cap08a-01-s1-1793419288` | 1001 | 2001 | 1 | 1 | `(-3.9963,-17.1861)` → `(-5.7311,-20.6985)` |
| 2 | `FINAL_STRAIGHT` | `cap07b-04-s02-req-10773057` | same | 1002 | 2002 | 2 | 2 | `(-5.7311,-20.6985)` → `(-9.475,-21.5435)` |
| 3 | `TERMINAL_REVERSE_ALIGN` | `cap07b-04-t03-req-10773396` | same | 1003 | 2003 | 3 | 3 | `(-9.475,-21.5435)` → `(-7.1134,-21.1062)` |
| 4 | `TERMINAL_FORWARD_RETURN` | `cap07b-04-t04-req-10773770` | same | 1004 | 2004 | 4 | 4 | `(-7.1134,-21.1062)` → `(-9.4862,-21.2488)` |

Checks (all true, from `result.json`):

- `at_least_two_rounds`
- `same_session`
- `distinct_tasks`
- `distinct_workflows`
- `context_revision_increasing`
- `context_updated`
- `real_carla_execution`
- `second_round_context_continuity`

### 5.2 Session lifecycle

`session.get` after four rounds:

```json
{
  "session_id": "cap08a-01-s1-1793419288",
  "session_state": "READY",
  "context_revision": 4,
  "turn": 4,
  "workflow_count": 4,
  "task_count": 4,
  "context_status": "completed",
  "context_post_state": {"x": -9.4862, "y": -21.2488, "speed": 0.0285}
}
```

`session.close`:

```json
{"session_id": "cap08a-01-s1-1793419288", "session_state": "DESTROYED",
 "context_revision": 4, "turn": 4}
```

A subsequent `session.get` is rejected:

```json
{"error": {"code": "session-closed",
 "message": "session cap08a-01-s1-1793419288 is closed"}}
```

The Host stderr log records the lifecycle:

```text
kernel-host: persistent session created session_id=cap08a-01-s1-1793419288
kernel-host: parking.move: carla bridge completed request_id=cap07b-04-s01-req-10772724 moved_m=3.917459
kernel-host: parking.move: carla bridge completed request_id=cap07b-04-s02-req-10773057 moved_m=3.838052
kernel-host: parking.move: carla bridge completed request_id=cap07b-04-t03-req-10773396 moved_m=2.401746
kernel-host: parking.move: carla bridge completed request_id=cap07b-04-t04-req-10773770 moved_m=2.377181
kernel-host: persistent session closed session_id=cap08a-01-s1-1793419288
```

### 5.3 Entry result

- Entry: `PASS`, `ENTRY_COMPLETED`.
- Kernel executions: 4.
- Collision events: 0.
- Final vehicle: `(-9.4864, -21.2488)`, `-176.5466°`, speed 0.
- `parking_completed = false`; no PARKING_COMPLETED artifact.
- CARLA cleanup: `leftover_vln_actors=0`, no Host process remains, world
  actor_count=0 after the run.

The Entry stage is real CARLA motion; the CAP-08A-01 scope does not require
full parking.

---

## 6. Safety and Failure Tests

New persistent-session integration tests
(`tests/integration/test_carla_kernel_persistent_session.py`, fake bridge, no
CARLA): **5/5 passed**.

Covered:

1. Two rounds share one Session; different Task/Workflow; Context revision
   continuity; `session.get`/close.
2. Two sessions are isolated; a wrong `expected_context_revision` is rejected
   before the handler runs.
3. Missing single-use permit (authorization rejection) is not recorded as
   Context success; context status is `failed`, handler calls unchanged.
4. Provider failure is not recorded as success; `real_carla_execution=false`.
5. Bridge unavailable is not recorded as success.

Existing Host+Bridge tests (fake bridge): **13 passed, 1 failed**. The single
failure is the pre-existing stale assertion
`tests/integration/test_carla_kernel_execution.py:146` expecting
`vehicle.records`; the bridge intentionally forwards only a validation summary
to the Host (`src/vln/carla/kernel_bridge.py:410-433`). The Host/Bridge output
before that assertion matched `carla_completed`, moved_m, stopped and the
authorization path. This is a test-contract issue, not an authorization or
execution failure.

Token, single-use permit, route arbitration, safety preflight, SAFE_STOP,
timeout and bridge fail-closed behavior were not removed or relaxed.

---

## 7. Test Results

| Test set | Result |
|---|---|
| Protocol/client (`test_ipc_envelope`, `test_request_builder`) | **32 passed** |
| CAP-07B targeted (`final_parking_verification`, `entry_terminal`, `refinement`) | **104 passed** |
| Host + persistent Session integration (new Host) | **13 passed, 1 stale `records` failure** |
| Kernel C++ (`ContextTest`, `ContextBoundaryCheck`, `PlannerTest`, `PlannerBoundaryCheck`, `AgentPlannerTest`, `PlannerIntegrationTest`, `AgentPlannerBoundaryCheck`, `RuntimeIntegrationTest`, `RuntimeIntegrationBoundaryCheck`) | **9/9 passed** |
| Full VLN-AVP suite | **1511 passed, 3 failed, 173 skipped** |

The 3 full-suite failures are pre-existing and unrelated to this task:
`tests/integration/test_vln_nav_09.py` (stale position/direction assertion) and
two `images/` count assertions in `tests/vln/test_image_input.py` and
`tests/vln/test_server_client.py` (12 files present, 4 expected). They were
present in the CAP-07B-06 baseline.

Raw test output: `docs/evidence/cap-08a-01/test_output.txt`.

---

## 8. Evidence Inventory

`docs/evidence/cap-08a-01/`:

- `read_only_preflight.json` — CARLA map/frame/actors before the run.
- `carla_after.json` — 0 actors / 0 vehicles / 0 vln after cleanup.
- `host_binary.json` — new Host path, SHA-256, size, mtime, CMake source.
- `build/CMakeCache.txt`, `build/build.ninja`, `build/ninja_log.txt` — Host
  build configuration.
- `build/kernel_tests_CMakeCache.txt`, `build/kernel_tests_build.ninja` —
  Kernel C++ test build configuration.
- `git_state.txt` — branch/HEAD/tracked modifications/Agent-Kernel status.
- `entry/` — the full CAP-07B-04 Entry evidence using the new Host:
  `result.json`, `entry_rounds.json`, `entry_verification.json`,
  `kernel_bridge_transactions.jsonl`, `kernel_host_stderr.log`, state files,
  route and geometry audit.
- `rounds.json` — all four rounds with Session/Task/Workflow/Context
  before/after and real vehicle states.
- `session_control.json` — `session.get`, `session.close`,
  `session.get`-after-close and the rounds audit.
- `result.json` — CAP-08A-01 summary, checks, real CARLA evidence.
- `run.log`, `console.log` — run logs.
- `test_output.txt` — protocol/CAP-07B/Host/Kernel/full-suite test outputs.

No historical Host binary or historical evidence was overwritten.

---

## 9. Not Implemented / Not Verified

### 9.1 Status matrix

| Capability | Implemented | Tested | Real CARLA | Not done / not verified |
|---|---|---|---|---|
| Current-source Host build | yes | build successful | used in the real run | not committed |
| Persistent Kernel Session | yes (`ak::Session` in Host map) | yes (5 persistent tests) | yes (4 rounds in one Session) | not durable across Host restart |
| Session get/close/isolation | yes | yes | yes (`session.get`, close, closed rejection) | no mid-execution cancel |
| Kernel Context binding/read/update | yes (`ak::Context` + Context Object) | yes (context revision/failure tests) | yes (round 1 → round 2 continuity) | not inside Runtime/Executor internals |
| Two real rounds | yes | yes | yes (4 rounds) | full parking not completed |
| Authorization / single-use permit / token | yes (unchanged chain) | yes (8/9 host+bridge; 5 persistent) | yes (4 authorized/completed transactions) | no concurrency/exactly-once |
| Provider failure / bridge unavailable | yes (fail-closed Context failure) | yes | not exercised in the real run | no automatic retry |
| Taichu Planner / Kernel Planner | no | no | no | CAP-08B |
| Full parking + FinalParkingVerifier/Gate | prior CAP-07B-06 code exists | prior tests | not in this run | out of CAP-08A-01 scope |

### 9.2 Detailed gaps

- **Not a full parking completion.** The real run finished Entry
  (`ENTRY_COMPLETED`), not FinalParkingVerifier/ParkingCompletionGate;
  `parking_completed=false`.
- **No Taichu Planner integration.** The two rounds use the existing validated
  deterministic Entry route/controller. The second round's real state and the
  Context revision gate provide continuity, but dynamic Taichu target/skill
  selection remains CAP-08B. No Taichu/model call was made in this task.
- **Context read/write is at the Host composition layer**, not inside
  `Runtime::Run`/`Executor` internals. The behavior is proven; deeper Kernel
  coupling is a future change.
- **Session persistence is in-memory in the Host.** A Host restart loses
  Sessions and Contexts; durable recovery is not implemented.
- **No mid-execution pause/cancel.** Session close is between requests; a
  running bridge/Kernel invocation is not cancelled by `session.close`.
- **No concurrency/exactly-once/retry.** The Host remains single-threaded and
  one request at a time; `request_id` is not an idempotency key.
- **Context update is not atomic with execution.** A Host crash between a
  successful CARLA execution and the Context update could leave the Context
  missing that round. The response marks `context_updated`; no transaction log
  is claimed.
- **One stale Host+Bridge test assertion** (`records`) remains failing; the
  execution path itself passed.
- **Three pre-existing full-suite failures** (NAV-09/images) remain.
- The earlier CAP-08A `src/vln/mission` core remains untracked and is not part
  of this task's implementation.

---

## 10. Git Final State

- Branch: `cap-07b-06-final-parking`
- HEAD: `8bf61b1f0aaf851294b542ce72a2114c967de623`
- No commit, push, reset, clean or stash was performed.
- Tracked modifications: **24**, including:
  - 5 embedded `Agent-Kernel` files (Runtime/Adapter/Authority);
  - `runtime_host/kernel_host.cpp`, `runtime_host/CMakeLists.txt`;
  - `protocol/v1/envelope.schema.json`, `protocol/v1/messages.md`;
  - `src/vln/ipc/envelope.py`, `src/vln/client/request_builder.py`;
  - `scripts/carla_cap07b04_entry.py`;
  - pre-existing unrelated nav/STM/VLM/test modifications.
- New CAP-08A-01 files: `scripts/carla_cap08a01_persistent_session.py`,
  `tests/integration/test_carla_kernel_persistent_session.py`,
  `docs/evidence/cap-08a-01/`, this report.
- Embedded `Agent-Kernel/` is modified as allowed; sibling clone is clean and
  untouched.
- Full status snapshot: `docs/evidence/cap-08a-01/git_state.txt`.

---

## 11. Conclusion

**CAP-08A-01 core objective: PASS.**

P0 — current-source Host built with traceable binary/config and real
Kernel→bridge→CARLA execution: **PASS**.
P1 — one real Kernel Session across four rounds, distinct Task/Workflow
records, get/close/isolation: **PASS**.
P2 — Context bound to Session; real round-1 feedback written; round 2 reads
round-1 Context; real CARLA states: **PASS**.
P3 — at least two real CARLA rounds through the same Session and authorization
chain: **PASS** (four rounds).
P4 — related tests: VLN-AVP full suite 1511 passed with 3 pre-existing
failures; protocol 32 passed; Host/persistent integration 13 passed + 1 stale
assertion; Kernel C++ 9/9 passed.

This is a real Persistent Session + Context multi-round execution in CARLA,
not a full parking mission. `parking_completed=false`. The next stage can build
CAP-08B (Taichu Kernel Planner) on the persistent Session/Context foundation,
and separately decide what additional Context/Runtime coupling is required.
