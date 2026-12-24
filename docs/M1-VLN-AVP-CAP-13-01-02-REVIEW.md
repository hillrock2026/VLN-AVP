# M1-VLN-AVP-CAP-13-01-02 — Independent Read-Only Review (GLM-5.3)

Review target: `docs/evidence/cap-13-01-02/README.md` (implementation report)
plus the code and evidence it references.

Review date: 2026-11-18. Reviewer session: GLM-5.3, read-only. No repository
state was modified except this review file; no commit, no push, no
Agent-Kernel change.

## Verdict

**PASS.** Every Level 1/2/3 claim in the implementation report is supported by
an artifact I actually read or a command I actually ran. The three architecture
red lines that matter most (one session per task, no direct CARLA control in
the framework, completion written only by the gate) hold in both evidence and
code. Five minor findings below, none blocking; four are P3 observations, one
is a P3 documentation slip. Recommendation: proceed to CAP-13-02 as proposed
in report §J.

## A. Repository state (re-checked, not trusted from the report)

| Item | Checked value |
|---|---|
| Branch | `cap-12-03-05-04-01-ground-plane-e2e`, in sync with origin |
| HEAD | `7c2c4a4` — matches `run-04/result.json` `git_head` |
| Embedded `Agent-Kernel/` | tracked, `git status --porcelain Agent-Kernel/` empty (unmodified) |
| Tracked modifications | `pyproject.toml` + `src/vln/carla/north_w6_required_region_capture.py` (the latter is post-task CAP-13-02 drift, see §F) |
| CAP-13 code | entirely untracked working-tree files (`src/vln/skills/`, script, tests) — see §F limitation |
| Disk | 36 TB free on `/home/gaosong/workspace` |

## B. run-04 evidence verification (all claims re-derived from files)

| Report claim | Verified against | Result |
|---|---|---|
| 13-node graph `sg-cc11110795fb0323` | `graph/graph.json` nodes+deps | exact match, dep structure identical to README §C |
| Validator `execution_ready=true`, 0 issues | `graph/validation.json` | all 6 checks true, `issues: []`, 13 nodes READY |
| Single session `cap13-01-02-w7-r4` | `result.json` `session.create` / `session.closure` | one create, close → DESTROYED, reason SUCCESS |
| 18 graph stage context updates | `result.json` `stage_revisions` | list of 18 (revision 1…18, running/completed pairs) |
| 7 authorized motions, exact request ids | `result.json` `kernel_authorizations` | 7 records, ids identical to README §D table |
| FinalParkingVerifier 30/30 | `final/final_verification_result.json` | `FINAL_PARKING_VERIFIED`, `failed_checks: []`, and correctly `parking_completed: false` |
| Gate `PARKING_COMPLETED`, decision_id `92b57c97…` | `final/completion_gate_decision.json` | 30/30 checks true, decision_id matches, task_state matches |
| 0.0593 m / 2.1512° / clearance 0.160 m / 0.964 m | verifier `measurement` block | exact; all three footprint variants inside bay |
| 0 collisions | `final/collision_evidence.json` | `task_events: []`, `verification_events: []` |
| 0 leftover actors | `result.json` `cleanup` | `leftover_vln_actors: 0`, `destroy_errors: []` |
| Live binding, no hardcoded bay | `target_binding/binding.json` | Chinese instruction → 5 normal + 3 recovery views with image sha256s and preserved PNGs, bay03 selected from candidate evidence; scenario-declared target confirmed by `assert_binding_matches_target` (disclosed in report) |
| Failure episodes preserved | `carla/run-01/02/03/result.json` | all `task_outcome=UNKNOWN`, `parking_completed=false`; run-02 shows `session cap13-01-02-w7-r2 does not exist`, run-03 contains `std::exception`, run-01 shows `reobserve_scene` scheduled and blocked — matching README §E defect accounts |

## C. Test verification

| Evidence log | Claim | Re-read |
|---|---|---|
| `tests/cap13_unit.txt` | 55 passed | yes (10.70 s) |
| `tests/cap13_kernel_integration.txt` | 7 passed, real `kernel_host` | yes (3.82 s) |
| `tests/tests_vln.txt` | 2398 passed / 2 failed / 14 skipped in 9m07s | yes; the 2 failures are exactly the two `images/`-count environmental tests the report discloses |

Current-tree rerun (2026-11-18, after CAP-13-02 drift):

```
PYTHONPATH=src python3 -m pytest tests/vln/test_cap13_01_02_kernel_dispatch.py \
  tests/vln/test_cap13_skill_framework.py tests/vln/test_final_parking_verification.py -q
→ 122 passed
PYTHONPATH=src python3 -m pytest tests/integration/test_cap13_01_02_kernel_session.py -q
→ 7 passed in 3.84s
```

Guard test `test_no_code_path_outside_gate_writes_parking_completed_true`
(scans `src/vln` + `scripts` for literal writes) is present and passes; the
script's completion node mirrors via `gate.get("decision") == "PARKING_COMPLETED"`
comparison, which the regex correctly does not flag and which is not a write.

## D. Code review (files read in full)

* `src/vln/skills/kernel_dispatch.py` — outcome classification is conservative
  and correct: bridge transaction is the authority on motion, Kernel response
  the authority on authorization; `COMPLETED` requires both; any
  bridge-completed-but-kernel-unconfirmed case is `UNKNOWN` and never
  resubmitted; uncertain transport errors → `UNKNOWN`. Ledger +
  `session.get`-history double guard against duplicate dispatch is sound given
  the documented Kernel limitations (no dedup, 64-entry history window,
  in-memory sessions).
* `src/vln/skills/session_runtime.py` — branch sinks skipped when PENDING (the
  run-01 fix); interrupted RUNNING/WAITING_KERNEL nodes resolved *only* against
  Kernel session history and otherwise `UNKNOWN`, never re-executed;
  WAITING_KERNEL is persisted before each motion so a crash mid-motion resumes
  through the Kernel check; motion nodes may only run through
  `KernelMotionDelegate`; recovery (reobserve/replan/retry) bounded by
  `RecoveryBudget` with exhaustion → `SAFE_STOP`; re-observation invalidates
  completed verify nodes feeding pending work; `_resolve_task_outcome` resets
  `parking_completed=False` and only mirrors the gate node output
  (`CompletionStage.COMPLETED == "PARKING_COMPLETED"` verified by import).
* `src/vln/skills/production_stages.py` — live contracts are
  DECLARED/UNAVAILABLE until a session attaches executors (fail-closed);
  `attach_stage_executors` rejects any non-`KernelMotionDelegate` executor for
  motion skills; `MEASURED_TARGET_GEOMETRY` is a single-entry data table keyed
  by bound target identity, and an absent target is `INFEASIBLE`, never a
  substituted bay — the honest disclosure of blocker #1 is accurate.
* `scripts/cap130102_graph_parking.py` — one world / one bridge / one host
  client / one `session.create`; pre-run leftover-actor refusal; shared
  facades whose `close()` is a no-op (the run-02 defect workaround); production
  `--keep-vehicle` handoff for Entry (the run-03 defect fix); result.json is
  written on every exit path including exceptions; exit code 0 only when
  `parking_completed`. The completion node surfaces the gate decision and the
  composite decision; it does not originate one.
* Boundary greps: no `import carla` in `src/vln/skills/*.py`; no
  `parking_completed = True` literal outside `completion.py`; `bay03`/`w7`
  appear only in the measured-geometry table key and its import.

README §H wording nit: "a plain callable is rejected by the contract" — the
rejection actually happens in `attach_stage_executors` (TypeError) and in the
runner's pre-execution check, not in `SkillContract` itself. The guard is real
and tested; only the sentence's attribution is loose.

## E. Findings

1. **P3 (documentation slip).** `_SharedHostClient` docstring
   (`scripts/cap130102_graph_parking.py:209`) says run-01 lost the session
   after Entry. The session-loss defect was **run-02** (evidence:
   `run-02/result.json` "session cap13-01-02-w7-r2 does not exist"); run-01's
   failure was the eagerly scheduled branch sink. Fix the comment when
   convenient.
2. **P3 (theoretical, framework dispatch).** In
   `KernelSessionLink.dispatch_motion`, a `context-revision-mismatch` DENIED
   becomes a terminal ledger entry for that `request_id`, so the same id can
   never be resubmitted through the ledger even though nothing executed
   (`executable_again` is true but the ledger check precedes it). No current
   runtime path retries a motion with the same id (motions went through stage
   delegates in run-04), so impact is nil today; revisit before CAP-13-02
   broadens framework-owned dispatch.
3. **P3 (resume semantics).** A FAILED motion node (bridge reported definite
   failure) is re-executed if the graph is resumed, each attempt being a fresh
   authorized motion with a new request id. This is semantically defensible and
   every attempt is still Kernel-authorized, but the attempts counter is not
   bounded on this path — a crash-loop around a failing motion could move the
   vehicle repeatedly. Consider capping motion-node attempts across resumes.
4. **P3 (heuristic).** `GraphSessionRunner._classify_recovery` classifies
   failures by substring match on the failure reason ("denied", "revision",
   "stale", …). Bounded and conservative in direction, but a reason string
   containing "revision" for a non-auth problem would be classified BLOCK.
   Acceptable for now; worth replacing with structured failure codes later.
5. **P3 (report vs current tree).** The report's "tracked modifications:
   pyproject.toml only" was true at task time but the working tree has since
   drifted (CAP-13-02: `north_w6_required_region_capture.py` modified,
   `scene_pipeline`/`live_observation`/`graph_update`/`runtime_replan` wired
   into `production_stages.py` and the script, `--runtime-observation` default
   `advisory`; run-04 predates it — no `runtime_observation.json` in its
   evidence). All CAP-13-01-02 code is untracked, so git cannot isolate the
   reviewed snapshot. Current-tree tests still pass (§C), and the safety
   properties re-verified on the current tree hold, but reviewers of the next
   task should treat the CAP-13-01-02 boundary as "evidence-anchored, not
   git-anchored".

None of the five findings is a safety violation or an honesty violation. The
report's remaining-blockers list (§I) is accurate and complete as far as I
could check; in particular blocker #1 (single measured geometry) is a real
gate on cross-scene autonomy and run-04's success does depend on it —
correctly disclosed rather than hidden.

## F. Review limitations

* The CAP-13-01-02 snapshot exists only as untracked files; I reviewed the
  current working tree and cross-checked the run-04 evidence anchors
  (`git_head`, timestamps, logs). I could not re-run the full 9-minute suite;
  the two disclosed environmental failures were verified by reading
  `tests_vln.txt` rather than by reproduction.
* CARLA and the Taichu service were not re-driven; run-04 conclusions rest on
  the preserved artifacts (which are internally consistent: frame ids,
  sha256s, request ids, revisions and decision ids all cross-match).
* Single-executor real-run results are treated exactly as the report treats
  them: one validated closed loop, not a production safety certification.

## G. Conclusion

CAP-13-01-02 is confirmed at the quality level claimed: the auto-composed
13-node graph executed a real W7 parking task inside one Kernel session with
7/7 authorized motions, verifier and gate both 30/30, zero collisions, honest
failure episodes, and framework code that structurally cannot bypass Kernel
authorization, duplicate a motion, or fabricate completion. The five P3
findings above should ride along with CAP-13-02 work; none blocks it. The
recommended next task (generalise measured target geometry beyond bay03,
report §J) matches the evidence: it is the actual gate on cross-scene
autonomy.
