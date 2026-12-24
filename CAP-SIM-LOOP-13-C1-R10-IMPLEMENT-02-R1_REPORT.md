# CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-02-R1 — 交付报告
## Production Safety Signal Wiring & Explicit Resume Rejection

- 日期（UTC）：2026-12-24
- 性质：重新完成 IMPLEMENT-02（针对 GLM-5.3 `R10-VERIFY-02` REJECTED 的两项 S1 缺陷 + Task C），非新架构设计
- 实施约束遵守：主仓库 HEAD 不变（`62864eb7…`，未 commit）；Agent-Kernel 未触碰（`main @ dcd1341d…` porcelain=0）；无 reset/clean/stash/checkout；无 commit/push；无 CARLA 运动或 Kernel 调用；无服务启动；用户全部 dirty/untracked 保留

---

## 0. 交付目标达成判定

| 目标 | 状态 |
|---|---|
| 真实生产安全信号能够阻止错误恢复（S1-A） | **达成**（生产调用点提取结构化安全事实 → 事实优先于 failure_class 提示 → HARD_STOP） |
| 显式恢复失败能够阻止新任务创建（S1-B） | **达成**（RESUME_REJECTED 显式终态 + exit 5，先于 Session/任务初始化返回） |
| 合法恢复能够保留原任务历史（Task C） | **达成**（adopt 继承 run_dirs/ledger/transitions/预算；新延期记录追加而非重建） |

---

## 1. S1-A 实际修复位置

**分类器与事实提取（`src/vln/skills/task_continuation.py`，SHA256 `6e9ac9fa…`）**：

1. `extract_safety_facts(*payloads)`（新增生产函数）：从真实 stage result 递归提取结构化硬安全事实——
   - collision：非空 `collision_events`/`collisions`、`collision_count`/`collision_event_count`>0、字面 `collision: true`；
   - kernel_denied：内核桥事务 `authorized: false`（真实形状取自 `docs/evidence/carla-02-safety-auth-fail/kernel_bridge_transactions.jsonl`），或内核状态键（`execution_status`/`kernel_status`/`permit_status`/`authorization_status`/`motion_outcome`/`kernel_outcome`）值为 DENIED/REJECTED；
   - kernel_failed：状态键 FAILED / 事务 `status:"failed"`；
   - kernel_unknown：状态键 UNKNOWN（内核 UNKNOWN 永不当作成功）；
   - verifier_safety：非空 `safety_failures`、truthy `safety_stop`/`phase_safety_stop`、**`stage == "SAFE_STOP"`（entry verifier 判定元数据）**；
   - operator_abort：truthy `operator_abort`/`abort_requested` 或 `stop_reason` 含 `operator_abort`。
2. `classify_stage_failure` 新增 `collision`/`operator_abort`/`motion_unknown` 标志；优先级变为：**硬安全标志（kernel_denied → AUTHORIZATION；collision/abort/verifier/motion_unknown → HARD_SAFETY）→ 结构化理由标记（`_HARD_REASON_MARKERS`：`collision_count`、`phase_collision`、`kernel_denied` 等无歧义结构化令牌）→ failure_class 提示 → 关键词 → UNKNOWN（fail-closed）**。安全事实不再可能被提示压制。
3. `handle_stage_failure` 新增 `stage_payloads=()` 形参：内部调用 `extract_safety_facts` 并合并标志（`kernel_failed` 并入 verifier/hard 判定）；决策携带 `safety_facts`；transition 记录含 `safety` 字段。

**生产调用点接线（`scripts/carla_cap08c02_live_parking.py`，SHA256 `548deaf4…`）**：

4. `_stage_task_failure` 增加 `stage_payloads=()` 并透传给 controller——**全部 10 个调用点均已传入真实 stage 载荷**（binding→`binding_run`；approach→`approach_run`+result；target-verification×2→`verification`；alignment→`alignment_run`+result；handoff→align result；post-align-reobs→`post_alignment_observation`；post-align-audit→`post_alignment_entry`+align result；entry-restaging→`entry_restaging`+`run_state["entry"]`；binding-preflight→`binding_preflight.to_metadata()`）。源码断言测试锁定 10/10 接线。
5. **Entry collision 数据链修复**：`_run_entry_restaging` 在**任何早返回之前**把 source Entry 的安全摘要写入 `record["source_entry"]`（status/decision/entry_completed/kernel_executions/collision_events/collision_count/safety_failures/safety_stop/stop_reason/operator_abort）；entry-restaging 调用点把该 record 传入分类边界 → 碰撞事实覆盖 `ENTRY_PLANNING→PLANNING` 提示 → **HARD_STOP**。

## 2. S1-B 实际修复位置

`scripts/carla_cap08c02_live_parking.py` resume 块（位于 `session = nav01b.Session(` **之前**）：

- load 失败分类映射：`FileNotFoundError → RESUME_REJECTED:state_file_missing`；`json.JSONDecodeError → :state_file_corrupt`；`TaskRunStateError → :state_schema_incompatible`；其他异常 → `:state_file_unreadable`——**不再被通用异常处理器吞掉后继续**。
- 资格失败：`f"RESUME_REJECTED:{resume_decision.reason}"`（覆盖 scenario_config_hash_mismatch / recovery_budget_exhausted / task_state_not_recoverable / authorization_evidence_expired 等）。
- 任一拒绝：`result["status"]="RESUME_REJECTED"`、`result["task_resume"]={"resumed": False, "rejected": True, …}`、`parking_completed=False`、原子写 `result.json`、stderr 提示、**`return 5`（专用退出码）**——控制流在 Kernel Session、actor spawn、阶段上下文写入之前终止。源码序断言测试锁定 `resume 块 < return 5 < Session 创建`，且拒绝段内无 `nav01b.Session(`/`spawn_vehicle`。
- 无 `--resume-from` 时行为完全不变（opt-in，default None）。
- 合法恢复路径：adopt 继承（见 §3），`result["task_resume"]` 记录 resumed=True、run_dirs_inherited 等。

## 3. Task C：run_dirs 恢复结果

- `TaskContinuationController.__init__` 增加 `inherited_run_dirs`；`adopt()` 继承 `prior.run_dirs`。
- `_persist_task_run_state`：`run_dirs = inherited + [当前 output]`（追加，不覆盖、不重建空）。
- 测试锁定：合法恢复后新延期记录的 `run_dirs == ["/prior/run/dir", "<current>"]`，ledger/transitions/预算完整继承（`test_r1_25_27…`、`test_r1_persisted_deferral_appends_to_inherited_run_dirs`）。

## 4. Entry collision 完整数据链（端到端 E2E-A，测试 `test_r1_11…`）

```
entry result（生产形状：decision=SAFE_STOP, kernel_executions=3, collision_events 非空）
→ restaging_eligibility() = (False, "Entry restaging is only defined for a rejection
   without Entry motion", ENTRY_PLANNING)          [src/vln/parking/entry_restaging.py:82]
→ record["source_entry"] = {collision_events: [...], kernel_executions: 3, …}
   （live_parking._run_entry_restaging，早返回前捕获）
→ _RESTAGING_FAILURE_CLASS_MAP["ENTRY_PLANNING"]="PLANNING"（提示）
→ controller.handle_stage_failure(stage_payloads=(record, …))
   → extract_safety_facts → collision=True → 标志优先 → HARD_STOP（defer=False）
→ 持久化 TaskRunState（task_state=HARD_STOP, safety_facts.collision=true）
→ resume_eligibility → 拒绝（task_state_not_recoverable）
```

## 5. Resume rejection 完整控制流（端到端 E2E-B 的可执行部分 + 源序证明）

`--resume-from`（argparse）→ `if args.resume_from:`（live_parking:4180 区段，先于 Session 4700+）→ load（四类异常分别映射拒绝原因）→ `resume_eligibility`（指纹/预算/HARD_STOP/授权证据/姿态门控）→ 拒绝：写 result（status=RESUME_REJECTED, exit 5）**立即返回**；合法：adopt → 继续阶段（各阶段仍对新鲜测量重新验证）。
说明：live 脚本顶层 `import carla` 使 main() 无法在本测试环境执行（与仓库既有测试同一约束），orchestrator 级控制流由源码序断言锁定（resume 块 < return 5 < `nav01b.Session(`，拒绝段无 Session/spawn），纯逻辑全部以生产函数动态执行。

## 6. 新增行为测试结果

`tests/vln/test_cap_sim_loop_13_c1_r10_task_continuation.py`（SHA256 `4d537c2e…`）：**57 项全部通过**（IMPLEMENT-01 原 26 项 + 新增 31 项）。任务书 29 项要求映射：

| 任务书 # | 测试 | 结果 |
|---|---|---|
| 1/2 | Approach/Entry collision → HARD_STOP | ✅（`test_r1_01/02`） |
| 3/4 | Kernel DENIED/FAILED → HARD_STOP | ✅（`test_r1_03/04`，真实拒绝工件形状） |
| 5 | verifier safety → HARD_STOP | ✅（`test_r1_05`，`stage:"SAFE_STOP"` verifier 元数据） |
| 6 | 运行期 operator abort → HARD_STOP | ✅（`test_r1_06`） |
| 7 | UNKNOWN → HARD_STOP | ✅（`test_r1_07`，含 motion UNKNOWN） |
| 8/9/10 | hint 与安全事实冲突 → HARD | ✅（`test_r1_08/09/10`） |
| 11 | Entry collision 过 Restaging mapping 仍 HARD | ✅（`test_r1_11` = E2E-A 全链含持久化+resume 拒绝） |
| 12 | Stage exit 3 按实际结果分类 | ✅（`test_r1_12`：安全 abort→HARD、feasibility→PLANNING、telemetry→EVIDENCE） |
| 13/14/15 | 普通 EVIDENCE_BLOCKED / PLANNING_DEFERRED / LOCAL_STOP | ✅（`test_r1_13/14/15`） |
| 16 | fingerprint mismatch → RESUME_REJECTED | ✅（`test_r1_16` + orchestrator 源序） |
| 17 | JSON 损坏 → `JSONDecodeError → :state_file_corrupt` | ✅（`test_r1_17`） |
| 18 | schema 不兼容 → `TaskRunStateError → :state_schema_incompatible` | ✅（`test_r1_18`） |
| 19 | 文件缺失 → `FileNotFoundError → :state_file_missing` | ✅（`test_r1_19`） |
| 20 | 预算耗尽 → RESUME_REJECTED | ✅（`test_r1_20`） |
| 21 | HARD_STOP 原任务拒绝自动恢复 | ✅（`test_r1_21`） |
| 22 | 拒绝不创建新任务 | ✅（`test_r1_orchestrator_rejection…`：return 5 先于 Session；拒绝段无 Session/spawn） |
| 23 | 拒绝不重置预算 | ✅（adopt 仅在合法分支，源序断言） |
| 24 | 拒绝不改原状态/工件 | ✅（`test_r1_22_24`：字节级不变 + 目录无新文件） |
| 25 | 合法恢复保留 task_id | ✅（`test_r1_25_27`） |
| 26 | 合法恢复保留 run_dirs | ✅（`test_r1_25_27` + `test_r1_persisted_deferral_appends…`） |
| 27 | 合法恢复保留 ledger | ✅（同上） |
| 28 | 无 resume 正常新任务 | ✅（`test_r1_28`） |
| 29 | TASK_DEFERRED ≠ TASK_COMPLETED | ✅（`test_r1_29` + completion_gate_state） |
| E2E-A | Entry collision 全链 | ✅（`test_r1_11`） |
| E2E-B | resume 失败阻止新任务初始化 | ✅（`test_r1_orchestrator_rejection…`：动态生产函数 + 源序控制流证明；见 §5 诚实说明） |

另含：真实内核拒绝工件 extractor 测试、`safety_facts` 持久化/transitions 记录测试、10/10 调用点接线断言、source_entry 早于 eligibility 断言。

## 7. 回归测试结果（真实数量）

| 集合 | 结果 |
|---|---|
| R10 task continuation（含全部新增） | **57 passed** |
| 直接相关（close_reason、session_closure、operator_abort、wp4a3 recovery preservation、persistence_safety、restaging_entry_handoff、authorization_boundary） | **155 passed** |
| 其余 import 被改模块的 14 个测试文件（binding preflight、joint terminal、lifecycle order、wp2 production integration、production continuity 等） | **212 passed, 11 skipped** |
| entry restaging / restage lifecycle 单测（17/06_01/18/40b 四文件） | **38 passed** |
| `test_entry_recovery.py`（覆盖**本次未修改**的 `entry_recovery.py`；VERIFY-02 已记录为 dirty 基线既有失败文件，与本次改动面 import 边为 0——`entry_recovery.py`/`entry_restaging.py` 均不引用 task_continuation/task_run_state/live_parking） | **8 passed, 5 failed**（5 项失败与 VERIFY-02 全量回归时该文件的基线失败一致，属 dirty 基线既有；耗时 1:18:33） |
| 汇总（全部完成） | **470 passed, 5 failed（全部为已记录的基线既有失败，零耦合已证）, 11 skipped** |

未修改任何安全阈值；`session_closure.py` 本次零改动（SHA256 与 VERIFY-02 时一致 `e7553767…`）；`entry_restaging.py` 模块零改动（仅 live_parking 中其调用方 record 增加字段）。

## 8. Git 前后状态

| 项 | 实施前 | 实施后 |
|---|---|---|
| 主仓库 HEAD | `62864eb7efc9ca3eb457d41a0916817017bab1f5` | 同（未 commit） |
| modified tracked | 98 | 98（同一文件集内修改：live_parking 此前已是 modified；task_continuation/task_run_state/测试为此前新建文件的原位修改） |
| untracked | 515 | 515（无新增；VERIFY-02 报告为今日早前验收产物） |
| Agent-Kernel | `dcd1341d…` porcelain=0 | 同，未触碰 |
| 本次修改文件与实施前哈希 | live_parking `76a4870d…→548deaf4…`；task_continuation `1106bd87…→6e9ac9fa…`；task_run_state `b58010e8…→49d4d3a1…`；测试 `4ca5f754…→4d537c2e…`；session_closure `e7553767…` 未变 | 均为叠加在既有 dirty 基线上的增量，可由实施前后哈希溯源 |

## 9. 未解决的问题

1. `test_entry_recovery.py`（基线既有失败文件，未修改模块）本轮已跑完：5 failed / 8 passed；5 项失败与 VERIFY-02 全量回归记录的基线失败一致（如 `test_restage_phases_respect_the_existing_budget`），与本次改动无关（`entry_recovery.py`/`entry_restaging.py` 对本次改动面 import 边为 0）。
2. orchestrator 级 RESUME_REJECTED 的完整 main() 执行仍需真实 CARLA 环境验证（当前为生产函数动态执行 + 源序断言；live 脚本顶层 `import carla` 不可在本环境导入）。建议下一轮授权实车/仿真验证时以一次 `--resume-from`（故意给错指纹）运行确认 exit 5 与 result.json。
3. `_HARD_REASON_MARKERS` 目前覆盖结构化碰撞/内核拒绝令牌；若未来 stage 在 reason 中以新的自由文本报告安全事件，仍依赖 UNKNOWN fail-closed 兜底。可在后续轮次把 verifier 的 safety_failures 全量接入 reason 规范化。
4. `_after_entry` 中 entry 最终验证未完成路径仍记录 `status="safe_stop"` 后返回（无 continuation 分类调用）；该路径的碰撞信息经 `entry_code != 0 → restaging → source_entry` 链路进入分类边界（本修复已覆盖），但直接在 `_after_entry` 处分类可作为后续加固点。

---

**交付声明**：本报告所述全部行为均以生产函数动态测试或源码序断言证明；未实施任何 Learning Policy；未修改 ParkingCompletionGate；未放宽任何安全阈值。
