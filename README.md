# VLN-AVP

**Vision-Language Navigation with Action/Verification Pipeline.**

VLN-AVP is the *Intelligence-side* application that turns vision-language
reasoning from **ZDTaichu5.0-9B** into navigation **intent** and action
requests, submits them through the **Agent-Kernel** authorization boundary, and
verifies the execution feedback that comes back. It is the concrete application
scenario for the *Robot Agent Runtime Kernel* defined by RFC v0.3.

> Existing remote tagline: *Vision-Language Navigation with Action and
> Verification Pipeline, powered by ZDTaichu5.0-9B and Agent-Kernel.*

---

## Status

The repository currently contains an NDJSON IPC v1 contract, a Python client,
a test-only stub host, and a C++ host source for a single test-domain
`test.echo` capability through the Agent-Kernel runtime. It does **not** contain
ZDTaichu5.0-9B inference, navigation logic, robot capabilities, or hardware
access. The available test host and test-only capability are not evidence of
K0 completion or production readiness.

> **Status note:** the paragraph above records the original Phase-1 state. It is
> preserved as history, not as a current capability claim. Current capability
> and performance evidence is recorded in the corresponding `docs/` phase
> reports; the long-term direction is defined in
> [Long-Term R&D Strategy](#long-term-rd-strategy).

---

## Goal

- **Adapt** a vision-language model (ZDTaichu5.0-9B) into a navigation-capable
  Intelligence adapter.
- **Orchestrate** VLN-AVP tasks: observe -> reason -> propose -> request ->
  verify.
- **Propose** navigation intent and action requests only as Agent-Kernel
  `AgentIntent` (contract v1) documents.
- **Verify** execution results and feedback returned by the Kernel.

## Hard boundary (security)

Model output is **intent only**. It must never become a physical command.

```text
Intelligence  (ZDTaichu5.0-9B / VLM / LLM)
      |  AgentIntent
      v
Agent-Kernel  (validate / authorize / schedule)
      |  authorized capability execution
      v
Capability    (navigation / locomotion / ...)
      |  physical execution
      v
Robot
```

Rules that VLN-AVP must obey:

- No direct actuator or hardware access: no motor / joint / servo / PWM /
  torque / velocity / hardware register writes.
- `confidence != authorization` (K0 section 32). A high model confidence never
  bypasses Kernel validation.
- The Kernel is the sole execution authority; the Runtime Event Bus is the sole
  event path.
- The Intelligence -> Kernel submission is an `AgentIntent` (contract v1);
  model-specific types stay on the Intelligence side.

## Non-goals (K0 scope freeze, RFC v0.3 sections 4 and 46)

World Model, ROS2/DDS middleware, VLM internal implementation, ZDTaichu
internals, prompt-framework ownership, semantic planner, SLAM, navigation
algorithm, motion planner, gait controller, hardware driver.

## Repository layout

| Path | Purpose |
|---|---|
| `README.md` | This file. |
| `docs/ARCHITECTURE.md` | Module boundaries, contracts, build/test strategy, risks. |
| `docs/` | Project architecture and interface documentation. Local audit records are not part of this baseline. |
| `configs/` | Runtime / pipeline configuration (see `configs/README.md`). |
| `src/vln/` | VLN-AVP Intelligence-side Python package. |
| `tests/vln/` | Tests for `src/vln`. |
| `pyproject.toml` | Python packaging and pytest configuration. |
| `Agent-Kernel/` | Optional independent local checkout; not tracked or vendored by this repository. |
| `AGENTS.md` | Working agreement for automated agents in this repository. |

## Build and test

### VLN-AVP (Python)

```bash
python -m pip install -e ".[dev]"
python -m pytest
```

`pytest` is configured with `pythonpath = ["src"]`, so the tests also run
directly from a checkout, without installing:

```bash
python -m pytest
```

### Agent-Kernel host (C++)

The C++ host is built against a separately supplied, clean Agent-Kernel source
tree; the independent `Agent-Kernel/` checkout is not included in this
repository's tracked files. See [`runtime_host/README.md`](runtime_host/README.md)
for build inputs and the test-only scope. The Kernel-host integration test
requires a prebuilt executable and skips when it is unavailable.

## Model dependency

ZDTaichu5.0-9B is an **external Intelligence adapter**, not a Kernel component
and not part of this repository. No model weights, inference code, or serving
stack is present or verified here; those are provisioned in a later phase.

## Governance

See `AGENTS.md`. In short: never run `git reset --hard` / `git clean` / force
push / history rewrite; never clean, overwrite, or commit the independently
maintained `Agent-Kernel` work tree without explicit authorization; never
present single-executor experimental results as production safety
certification.

## Delivery roadmap (phase 1-5)

The table below records the original phase-level delivery sequence and how the
repository was bootstrapped. It is not the long-term dual-track strategy; the
long-term direction and performance-engineering roadmap are defined in the next
section.

| Phase | Scope |
|---|---|
| 1 | Establish the repository and IPC/host integration baseline. |
| 2 | Define and implement the Intelligence adapter and Kernel submission boundary. |
| 3 | Implement the VLN-AVP pipeline against a single-executor environment. |
| 4 | Verification, feedback handling, and failure/recovery semantics. |
| 5 | Multi-executor / concurrency hardening and production-readiness review. |

---

## Long-Term R&D Strategy

**Status:** long-term direction and evaluation baseline. This section is not a
completion claim and does not certify the current system. Current capability and
performance evidence remains in the corresponding `docs/` phase reports.

VLN-AVP advances two tracks in parallel. Neither track may be reduced to a
single proxy metric: parking success rate alone is not the strategy, and model
tokens per second alone is not the strategy. The two tracks reinforce each
other, but performance work must never trade away safety, evidence quality, or
real task completion.

### Dual-track development

| Track | Scope | Primary evidence |
|---|---|---|
| **A — Autonomous Parking Capability** | Build a real, reliable, verifiable autonomous-parking capability over the complete VLN-AVP task chain. | Real task runs, Kernel transactions, target evidence, final-pose verification, completion gates, collision records. |
| **B — Agent Performance Engineering** | Make the complete Agent execution chain measurable, explainable, and optimizable in time, tokens, compute, model calls, Skill dispatch, and execution overhead. | End-to-end task traces, paired A/B measurements, latency and resource statistics, reliability metrics. |

Performance engineering is not a side branch independent of autonomous parking.
It exists to help the system complete reliable parking tasks with less redundant
computation and more appropriate resource consumption.

### Track A — Autonomous Parking Capability

Track A continuously strengthens the complete task chain:

```text
Instruction / Image / State
  -> Goal Understanding
  -> Target Identification
  -> Occupancy & Reachability Assessment
  -> Planning
  -> Approach
  -> Alignment
  -> Entry
  -> Pose Refinement
  -> Final Verification
  -> Completion
```

It also continuously builds:

- target identification and target-binding reliability;
- occupancy and reachability assessment;
- geometric feasibility analysis;
- real Skill execution;
- failure handling and safe recovery;
- final parking-pose verification;
- task-completion determination;
- multi-scene generalization and repeated-run reliability.

Evidence levels must be kept distinct:

- **unit test** — a code-level check, not a parking success;
- **local real run** — a real subsystem run with a limited scope;
- **end-to-end real run** — the complete task chain executed against the real
  runtime;
- **complete parking success** — a verified parking task that reached the
  completion gate without a collision or an unmet safety condition.

A passing unit test, a single successful run, or a single-executor experiment is
not evidence of production safety certification or general capability.

### Track B — Agent Performance Engineering

Track B builds a measurable, explainable, and optimizable performance
engineering system over the complete Agent execution chain. It covers at least:

1. Taichu model inference performance.
2. Agent-Kernel orchestration performance.
3. VLN-AVP Native Skills and planning performance.
4. Observation and vision-processing performance.
5. CARLA simulation and vehicle-execution performance.
6. Verification, Recovery, and task-level end-to-end performance.

The goal is not to optimize one component in isolation. The goal is to
understand where task time, tokens, compute, and orchestration overhead are
actually spent, and to remove redundant work without weakening the task.

### End-to-end task trace

The Taichu HTTP response time is not a measurement of the complete Agent system.
The system must build a complete task trace and decompose task cost into:

| Stage | Includes |
|---|---|
| **Observation** | Image capture, preprocessing, encoding, projection, and scene analysis. |
| **Taichu Inference** | Prefill, Thinking, Decode, HTTP wait, and token consumption. |
| **Agent-Kernel** | Session, Context, Skill Dispatch, Authorization, and Bridge overhead. |
| **Planning** | Target binding, route planning, Alignment, and Entry feasibility. |
| **Execution** | CARLA Tick, vehicle motion, braking, and arrival detection. |
| **Verification / Recovery** | Target re-check, final verification, failure recovery, and Session close. |

At minimum, trace records should carry:

```text
duration_ms
wait_ms
cpu_ms
gpu_ms
input_tokens
output_tokens
retry_count
success / failure / skipped
session_id
trace_id
```

Measurement rules:

- Separate model computation time from HTTP waiting time.
- Separate real vehicle motion time from waiting time.
- Identify repeated observations, repeated model calls, and repeated planning.
- Analyze the task critical path.
- Do not add or subtract stages that run in parallel or overlap to infer actual
  elapsed time. Overlapping spans are not additive.
- Build P50 and P95 statistics as the sample base grows; do not present a single
  run as a distribution.

### Performance optimization scope

#### Taichu inference

Long-term research areas include:

- prompt length and input-token optimization;
- Prefill and Decode performance;
- Thinking time and reasoning budget;
- KV Cache and Prefix Cache;
- model call count;
- repeated model calls and invalid requests;
- GPU utilization, memory, and concurrency queueing;
- HTTP, serialization, and server-side waiting overhead;
- task-difficulty grading and reasoning-budget allocation.

Principles:

1. Simple, deterministic instructions may use a Deterministic Fast Path.
2. Complex goal understanding and conflicting visual evidence should retain
   Taichu's deep reasoning capability.
3. Geometry, path constraints, motion-safety thresholds, and similar functions
   suitable for deterministic implementation should not be repeatedly delegated
   to a large model.
4. A Thinking strategy must not be changed on speed alone. Output completeness,
   structural correctness, and task quality must be verified.
5. Key visual evidence, task constraints, and necessary failure history must not
   be dropped merely to reduce tokens.
6. Different image frames and different viewpoints must not be treated as the
   same evidence for cache reuse.
7. Do not change multiple inference-system variables at once in a way that makes
   the source of an optimization gain unattributable.

#### Agent-Kernel orchestration

Research scope includes:

- Session initialization and state-transition overhead;
- Context projection, serialization, and injection overhead;
- Skill Dispatch overhead;
- Bridge invocation and serialization waiting;
- Authorization round-trip overhead;
- Feedback handling and state synchronization overhead;
- Failure Closure and Session lifecycle overhead.

The optimization target is to remove unnecessary orchestration overhead and
duplicate operations.

**Hard constraint:** no performance optimization may bypass Kernel
Authorization, remove necessary safety checks, or introduce a second task
lifecycle or a second task state machine.

#### Native Skills, planning, and CARLA

Research scope includes:

- repeated path-geometry computation;
- repeated collision detection;
- repeated route construction;
- invalid planning and repeated planning;
- the division of responsibility between global planning and local correction;
- Observation sampling frequency;
- the timing relationship between planning computation and vehicle execution;
- CARLA Tick, sensor sampling, and control cycles;
- classification of failed plans and suppression of repeated failures.

Speed must not be obtained by reducing necessary braking, collision detection,
target verification, or arrival confirmation.

### Performance evaluation

Performance optimization must evaluate efficiency and reliability together. At
least four metric groups are required:

| Dimension | Metrics |
|---|---|
| **Latency** | End-to-end task P50 / P95; model inference latency; per-Skill execution latency; critical-path time. |
| **Model Efficiency** | Tokens per task; model call count; Thinking time; repeated-call ratio. |
| **Agent Efficiency** | Effective Skill execution ratio; repeated planning count; invalid-request ratio; Recovery overhead; orchestration overhead. |
| **Reliability** | Verified success rate; SAFE_STOP ratio; collision count; wrong-target-binding rate; verifier pass rate; failure-reason distribution. |

Evaluation rules:

- Use paired A/B tests with the same CARLA scene, the same initial state, and
  the same instruction.
- Report the median and P95 over multiple runs, not the fastest single run.
- If a change is faster but reduces parking success rate, lowers evidence
  quality, disables the safe-stop mechanism, or causes a collision, it is not a
  successful optimization.
- Do not present a single successful or single fastest run as evidence of
  generalization.

A useful long-term summary metric is:

```text
Verified Parking Efficiency =
    Verified Successful Parking Tasks / Total Compute Cost
```

`Total Compute Cost` should gradually be decomposed into GPU time, model
tokens, CPU time, and simulation time. The metric emphasizes completing verified,
safe parking tasks at a reasonable compute cost, not merely increasing model
tokens per second.

### Performance engineering roadmap

The following table is a long-term roadmap. It is **not** a statement that these
tasks are complete, and the order may be adjusted based on actual measurements.

| Stage | Task | Core goal |
|---|---|---|
| PERF-01 | End-to-End Trace & Baseline | Use existing profiling data to establish a repeatable end-to-end performance baseline. |
| PERF-02 | Taichu Inference Optimization | Optimize inference time, tokens, Prefill, Decode, and model call count. |
| PERF-03 | Agent-Kernel Orchestration Optimization | Optimize Session, Context, Skill Dispatch, and Bridge overhead. |
| PERF-04 | Native Skill & Planning Optimization | Optimize planning, geometry, repeated observation, and execution efficiency. |
| PERF-05 | Task-Level Performance A/B | Validate both performance gains and reliability at the real-task level. |

Roadmap rules:

- CAP-11A has already performed Runtime Performance Profiling. PERF-01 should
  reuse those results and must not restart a full profiling effort from zero.
  See `docs/M1-VLN-AVP-CAP-11A-RESULT.md` and
  `docs/M1-VLN-AVP-CAP-11A-TRAJECTORY.md`, plus the historical
  `docs/M1-VLN-PERF-*` reports, as inputs.
- PERF-01 and PERF-02 may proceed in parallel with autonomous-parking capability
  development.
- Performance engineering must not interrupt the current CAP capability mainline.
- Later stages must be adjusted according to actual data; the table must not be
  followed mechanically.

### Architecture and safety invariants

All long-term performance work is subordinate to the existing architecture and
safety boundaries. The authoritative architecture reference remains
`docs/ARCHITECTURE.md`; the Session lifecycle decision remains
`docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md`.

1. Taichu is responsible for cognition, planning, and evidence assessment; it
   does not directly control the vehicle.
2. Taichu does not own motion authorization. `confidence != authorization`.
3. Agent-Kernel is the sole task-execution and lifecycle center.
4. Each parking task has exactly one Kernel Session.
5. All vehicle motion must pass through Kernel Authorization.
6. VLN-AVP Native Skills are the parking-domain capability layer.
7. Memory and Context must not override current visual facts and must not grant
   motion authority.
8. Autoware is not a permanent core dependency; it may only be a future source
   of external capability or an algorithm reference.
9. Current vehicle-execution validation is limited to CARLA simulation.
10. Success rate or performance metrics must not be improved by lowering
    evidence requirements, relaxing safety thresholds, or bypassing verification.

These are stable boundaries, not temporary states of the current CAP phase.

### R&D principles

- Do less process work and build more real functionality.
- Prioritize the P0/P1 issues that actually block capability.
- Do not repeat low-value audits merely to make documentation look complete.
- Do not equate passing tests with real task success.
- Preserve real failures, SAFE_STOP outcomes, and uncertain results.
- Every performance optimization must explain its gain through measurement.
- Every optimization must be checked for its effect on safety and reliability.
- Do not use a single success or a single fastest run to claim generalization.
- Performance optimization ultimately serves reliable Agent task execution, not
  model inference speed for its own sake.

### References

- `docs/ARCHITECTURE.md` — module boundaries, contracts, build/test strategy,
  security constraints, and known risks.
- `docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md` — one Kernel Session as the
  only parking task lifecycle.
- `docs/M1-VLN-AVP-CAP-11A-RESULT.md` and
  `docs/M1-VLN-AVP-CAP-11A-TRAJECTORY.md` — existing runtime performance
  profiling inputs.
- `docs/M1-VLN-PERF-01-RESULT.md`, `docs/M1-VLN-PERF-02-RESULT.md`,
  `docs/M1-VLN-CARLA-PERF-03-RESULT.md`, `docs/M1-VLN-PERF-05-RESULT.md`, and
  `docs/M1-VLN-PERF-06-RESULT.md` — historical performance investigations.
  These are local audit records and may not all be tracked in Git; they are
  inputs, not a claim that the long-term roadmap is complete.

## License

TBD.
