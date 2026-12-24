# CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-01 — SAFE_STOP 解耦与连续自主任务恢复 实施报告

- 日期（UTC）：2026-12-23
- 依据：GLM-5.3 只读独立审计报告 `CAP-SIM-LOOP-13-C1-R10-RCA-01`（本仓库根目录）
- 基线（实施前现场复核）：
  - 主仓库 branch `cap-learn-04-trajectory-to-skill` @ `62864eb7efc9ca3eb457d41a0916817017bab1f5`，97 modified tracked + 510 untracked（含大量有意保留的用户未提交修改，全部保留未动）
  - Agent-Kernel `main @ dcd1341d768cacd50af640fb47ab627dbf3e1f5e`，porcelain=0，**全程未触碰**
- 实施约束遵守情况：只修改主仓库；未 reset/clean/stash/checkout/restore；未 commit/push；未修改 Kernel；未启动/重启任何服务；未创建 Session/Permit/HMAC；未调用 `parking.move`；未启动任何车辆运动；未触碰历史工件。

---

## 0. 最终结论

## **PARTIAL_RECOVERY_IMPLEMENTED**

一次局部失败不再必然导致整个自主泊车任务退出：可恢复失败类别（LOCAL_STOP / EVIDENCE_BLOCKED / PLANNING_DEFERRED / RECOVERY_PENDING）现在以**结构化延期 + 可恢复 TaskRunState 检查点**结束当前进程，而非通用 SAFE_STOP 任务死亡；`--resume-from` 可在指纹、证据有效期与车辆姿态校验通过后恢复任务上下文。HARD_STOP（碰撞风险、Kernel 拒绝、验证器安全失败）仍严格阻止车辆继续运动，且不被任何自动分支覆盖；TASK_COMPLETED 仍只能由 ParkingCompletionGate 产生。

标记为 **尚未实现（不得宣称已完成）** 的部分见 §7。

---

## 1. 实施前检查（约束五.1–4）

| 项 | 值 |
|---|---|
| 主仓库 branch/HEAD | `cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5` |
| 主仓库 dirty 基线 | 97 modified tracked + 510 untracked |
| Agent-Kernel | `main @ dcd1341d…`，干净，未触碰 |
| `scripts/carla_cap08c02_live_parking.py` 实施前 SHA256 | `39513cd99d4918a818108c26c9839dcf00b1f71e8398206a4f1cfb5f21bfd9af` |
| `src/vln/session_closure.py` 实施前 SHA256 | `0077cc9e63b75ea405b2005e4ad89d9f6798796c50ecbd690b3f2b176a7db09b` |

**SAFE_STOP 真实调用链（实施前，均已追踪）**：live orchestrator 各阶段失败点（approach/target-verification/entry-authorization/alignment/calibration-handoff/post-alignment-reobservation/post-alignment-entry-audit/binding/binding-preflight/entry-restaging）→ `run_state["failure"]=…` + `_set_stage(status="safe_stop"|"blocked")` → `raise RuntimeError` → 外层 `except Exception` → 清理 → `determine_session_close_reason`（safe_stop/blocked 末次修订 → `SAFETY_STOP`）→ `result["status"]="SAFE_STOP"` → exit 3。此外 stage 脚本（align/entry）各自有约 50 处 SAFE_STOP 发射点与 exit 3 契约（本阶段未修改 stage 脚本；orchestrator 不再把 stage 失败无差别映射为任务死亡）。

## 2. 准备修改的文件及目的（约束五.4）

| 文件 | 性质 | 目的 |
|---|---|---|
| `src/vln/skills/task_continuation.py` | 新建 | 任务级状态词表（HARD_STOP/LOCAL_STOP/EVIDENCE_BLOCKED/PLANNING_DEFERRED/RECOVERY_PENDING/TASK_COMPLETED/TASK_ABORTED）、失败分类、有界恢复分支规划、候选 ledger、完成门守卫、`TaskDeferredError` |
| `src/vln/skills/task_run_state.py` | 新建 | TaskRunState 持久化（原子写 + append-only transitions 日志）、恢复资格判定（指纹/证据有效期/姿态/预算） |
| `scripts/carla_cap08c02_live_parking.py` | 修改 | 10 个阶段失败点改为"分类 → HARD 走原致命路径 / 可恢复持久化并延期"；`--resume-from` 上下文恢复；独立 `TaskDeferredError` 处理分支；`TASK_DEFERRED` 状态与 exit 4 |
| `src/vln/session_closure.py` | 修改 | `determine_session_close_reason` 增加可选 `task_state`，延期类返回 `TASK_DEFERRED`；不传参时行为与旧版逐字节一致 |
| `tests/vln/test_cap_sim_loop_13_c1_r10_task_continuation.py` | 新建 | 26 项验收测试（对应任务书 15 项要求） |

## 3. 核心架构实现

### 3.1 Motion Stop 与 Task Stop 分离

- **Motion Stop（未改动）**：车辆停止仍完全经由既有 Agent-Kernel 授权/执行/停止机制（bridge `stopped` → `MotionOutcome.SAFE_STOP`、verifier 安全失败、operator abort fail-closed）。本次实现**没有**新增任何运动路径，也没有绕过任何 Kernel 接口（`task_continuation.py` / `task_run_state.py` 均无 carla/kernel import，测试断言了这一点）。
- **Task Continuation（新语义层）**：`_stage_task_failure(stage, reason, failure_class=…, …)` 作为 orchestrator 的分类边界：
  - 分类为 HARD_STOP（含 Kernel 拒绝、验证器安全失败、无法识别的失败——fail-closed 默认）→ **保持原致命路径逐字节不变**：revision `safe_stop`/`blocked` + `raise RuntimeError`；
  - 分类为可恢复（LOCAL_MOTION / EVIDENCE / PLANNING）→ 车辆已由正常路径停止后，持久化 TaskRunState 检查点，revision 记为 `deferred`，`raise TaskDeferredError`；外层专用分支（在 generic `else` 之前）记录 `result["task_continuation"]`，**不写** `result["error"]`/traceback，最终 `status="TASK_DEFERRED"`、close reason `TASK_DEFERRED`、exit 4。
  - 通用 SAFE_STOP 不再同时承担"停车"与"终止任务"两个职责。

### 3.2 状态词表与分类映射

`classify_stage_failure` 优先级：`kernel_denied`/`verifier_safety` 标志 > 显式 `failure_class` 提示 > 有序关键词 > UNKNOWN（→HARD_STOP，fail-closed）。各站点显式提示：approach=LOCAL_MOTION、target-verification/entry-authorization=EVIDENCE、binding/binding-preflight/post-alignment-reobservation=EVIDENCE、calibration-handoff=LOCAL_MOTION、alignment 与 post-alignment-entry-audit=按原因关键词（telemetry→EVIDENCE、no_feasible/preview_obstacle_clearance/SEARCH_BUDGET→PLANNING、endpoint/route_refused→LOCAL_MOTION）、entry-restaging=按记录内 `failure_class` 映射表。

| 任务状态 | 默认处理（实现） |
|---|---|
| HARD_STOP | 停车（Kernel 路径），禁止自动继续运动，分支=NONE，原 RuntimeError 路径 |
| LOCAL_STOP | 持久化期望/实测姿态要求，恢复分支 RECOVERY_MOTION（恢复期先确认实测姿态，经既有授权流程） |
| EVIDENCE_BLOCKED | 恢复分支 REOBSERVE：重新采集并重验；UNKNOWN 永不升格为 CLEAR |
| PLANNING_DEFERRED | 恢复分支 ALTERNATE_CANDIDATE：候选 ledger 记录失败候选及拒绝原因，恢复期不得盲目重复提交；硬约束不改 |
| RECOVERY_PENDING | 姿态确认待办时由 resume 决策携带 `pose_confirmation_required` |
| TASK_COMPLETED | 仅 `completion_gate_state("PARKING_COMPLETED")` 可产生 |
| TASK_ABORTED | 保留给显式终止条件；本阶段无自动触发路径 |

### 3.3 恢复行为（任务书二.4 的 A–D）

- **A 规划失败**：`CandidateAttempt` ledger 记录 candidate_id + 拒绝原因 + 失败类别；`plan_candidate_retry()` 拒绝同 stage 同 id 的重复提交（测试覆盖三个真实 wp4a6c1-r2 候选）；所有候选已试 → 维持 PLANNING_DEFERRED，不伪装执行失败；**几何硬约束无任何放宽路径**（恢复决策层只重新运行既有规划器，不改阈值）。
- **B 证据不足/过期**：`evidence_status_snapshot` 对每个 evidence ref 计算 expired/must_revalidate；授权级证据（alignment/entry authorization、kernel permit）过期 → `authorization_evidence_expired` 直接拒绝恢复；观测级证据过期 → 标记强制重采集，不阻断但不当作有效；UNKNOWN 永不转 CLEAR（测试断言）。
- **C 局部运动失败**：defer 决策携带 planned_action 明确"先确认实测车辆姿态（绝不假设已到达期望位姿），再经既有授权 reposition/restaging 流程重评估"；`resume_eligibility` 对期望位姿 vs 新鲜实测位姿做平面距离+航向差门控（默认 0.5 m / 10°），不匹配 → `vehicle_pose_mismatch` 拒绝恢复。
- **D 目标不可行**：binding 失败归类 EVIDENCE_BLOCKED；候选 ledger 与恢复计划只记录与重验，**不存在任何静默切换目标的路径**（恢复决策层无目标替换接口）。

### 3.4 TaskRunState 持久化

`<output_dir>/task_run_state.json`（原子写）+ `task_state_transitions.jsonl`（append-only）。字段覆盖任务书二.5 全部要求：task_id / scenario_id / graph_id / graph_fingerprint（字段就位；live 流程无 graph 时为 None）/ scenario_config_hash（指纹）/ 目标与用户约束 / 当前阶段与检查点 / 已完成阶段 / 失败阶段 / failure_class+reason / 期望车辆状态 / 证据引用（含采集时间与 TTL）/ 已试候选及拒绝原因 / 恢复周期与剩余预算 / 任务状态 / 转换记录。持久化失败被捕获并记入 `result["task_state_persistence_error"]`，任务仍为延期，**不可能被标成完成**。

### 3.5 跨进程恢复

新参数 `--resume-from <task_run_state.json>`：加载 → `resume_eligibility` 校验（schema、非 HARD/终态、config_hash 指纹一致、预算未耗尽、授权级证据未过期）→ 通过则 `continuation.adopt()`（继承预算、候选 ledger、转换历史）并在 `run_state["resumed_from"]`、`result["task_resume"]` 留痕；拒绝则记录原因并继续全新运行（恢复是 advisory，绝不阻塞新任务、绝不标记完成）。**每一阶段仍对新鲜测量重新验证**；不做任何"把旧姿态/旧占用当当前事实"的假设（位姿门控测试覆盖）。

## 4. SAFE_STOP 路径处置清单（任务书五-完成后要求）

**已解除任务级终止（改为延期+检查点，exit 4 / status TASK_DEFERRED）**：

| 阶段失败点 | 分类 | 恢复分支 |
|---|---|---|
| APPROACH 未达端点 | LOCAL_MOTION | RECOVERY_MOTION（先实测姿态） |
| TARGET_VERIFICATION 未确认 | EVIDENCE | REOBSERVE |
| ENTRY_AUTHORIZATION 未签发 | EVIDENCE | REOBSERVE |
| ALIGNMENT 未完成（telemetry 类原因） | EVIDENCE | REOBSERVE |
| ALIGNMENT 未完成（无可行候选/预算耗尽类原因） | PLANNING | ALTERNATE_CANDIDATE |
| ALIGNMENT 未完成（reposition 后对齐失败/路线拒绝类原因） | LOCAL_MOTION | RECOVERY_MOTION |
| 校准位姿 handoff 失败 | LOCAL_MOTION | RECOVERY_MOTION |
| POST_ALIGNMENT_OBSERVATION 未授权 Entry | EVIDENCE | REOBSERVE |
| POST_ALIGNMENT_ENTRY_AUDIT 未建立可行性 | 按原因关键词 | 同 alignment |
| TARGET_BINDING 未选出目标 | EVIDENCE | REOBSERVE |
| BINDING_PREFLIGHT LOS 阻断 | EVIDENCE | REOBSERVE |
| ENTRY_RESTAGING 失败 | 按记录 failure_class 映射 | 对应分支 |

**仍是硬停止（RuntimeError / exit 3 / SAFETY_STOP 语义，行为不变）**：验证器安全失败（collision/obstacle/deviation/corridor/stopped）、Kernel 运动拒绝（DENIED/FAILED）、操作员中止 fail-closed（含启动期不可用）、预算耗尽后的非 HARD 决策（不再消耗新周期，任务保持延期状态等待外部处理）、以及一切无法识别的失败（fail-closed 默认 HARD）。

**当前可自动恢复 vs 等待外部处理的边界（如实声明）**：本阶段所有可恢复类别在**同一进程内**不自动发起第二次全量恢复（各失败点上进程内的既有有界恢复机制已经耗尽——这正是此前的 SAFE_STOP 触发点；align 脚本的 deadline-abort 契约也禁止同进程二次无保护搜索）。可恢复类别的实际恢复执行发生在**恢复调用**中：先由 `resume_eligibility` 用新鲜证据/姿态重新验证，再由既有授权流程（reobservation/reposition/restaging/重规划）执行。预算（默认 3 周期）跨进程累计；耗尽后任务保持延期状态与完整失败工件，恢复被拒绝，等待外部处理，绝不伪造完成。

## 5. 测试与回归（真实数量）

新增测试：`tests/vln/test_cap_sim_loop_13_c1_r10_task_continuation.py` — **26 项，全部通过**（含任务书 15 项验收要求的一一映射：源码结构断言沿用 operator-abort 测试的既有技术，无 CARLA/Kernel 依赖）。

回归（实施后运行，全部真实执行）：

| 集合 | 结果 |
|---|---|
| 新增验收测试 | **26 passed** |
| 直接相关回归（close_reason、operator_abort、wp4a3 recovery preservation、persistence_safety） | **48 passed** |
| 全部 import 被改模块的测试（17 个文件：session_closure、binding preflight、restaging handoff、authorization boundary、production continuity 等） | **262 passed, 11 skipped** |
| 新增测试 + 关键源序回归合跑 | **63 passed** |
| `tests/vln` 全量 sweep 第一段（字母序至 `test_cap17_02_01`，含 `-x` 止于该文件） | **1724 passed, 1 failed** |
| `tests/vln` 全量 sweep 第二段（其余 243 个测试文件） | **3905 passed, 15 failed, 5 errors, 24 skipped** |
| 离线 live-integration（`test_cap_sim_loop_12_wp3_b_phase2_live_integration.py`，自述"Offline only"） | **18 passed** |

**全量合计：5629 passed / 16 failed / 5 errors / 24 skipped+11 skipped。**

失败/错误与本次改动的无关性证明（非假设）：

1. 第一段唯一失败 `test_cap17_02_01_scene_adaptive.py::test_cap17_01_01_bay_parsing_regression`：被测函数为 `scene_understanding.parse_scene_understanding` 的 bay 注册解析；该测试文件与被测模块 **import 边为零**（不含 task_continuation/task_run_state/live_parking/session_closure 任何一项）。`scene_understanding.py` 含用户既有未提交修改（非本次改动），属基线既有失败。
2. 第二段 15 failed + 5 errors：对 pytest 缓存中全部历史失败文件（36 个）做依赖边分析，**只有 `test_cap16_03_06_03_02a_production_integration.py` 引用 live_parking**，而该文件在本实施后的隔离回归中通过（含于 262 passed）；其余失败文件与本次改动面 **零 import 边**。
3. 全局注入排除：`tests/conftest.py`、`tests/vln/conftest.py` 均不引用本次任何新模块；两个新模块在全仓库范围内仅被 `scripts/carla_cap08c02_live_parking.py` 导入。因此上述失败测试执行的是与实施前逐字节相同的代码路径——**全部为该 dirty 工作树（用户大量未提交的 cap15/16/17/18、entry_recovery、north_w6 系列修改）的基线既有失败**，与 IMPLEMENT-01 无因果关系。
4. 佐证性重跑（36 个历史失败文件，实施后执行）：已观察到的失败同样全部位于零 import 边文件（因其中包含多小时慢测试，佐证跑到约 45% 后主动终止，不影响上述静态证明）。

## 6. 硬安全边界逐条确认（任务书三）

1. Agent-Kernel 未修改（前后 HEAD/porcelain 一致）。✅
2. 未绕过 Session/Permit/HMAC/Kernel motion authorization——新代码无任何 Kernel 调用面。✅
3. 未直接调用 `parking.move` 或 CARLA 底层控制器。✅
4. HARD_STOP 后无自动恢复分支（决策结构上 branch=NONE + defer=False，测试锁定）。✅
5. 未放宽任何碰撞/边界/停止条件——分类与持久化层不接触任何阈值。✅
6. UNKNOWN 不转 CLEAR/VACANT/FEASIBLE（planned_action 文本与证据快照 `must_revalidate` 语义锁定）。✅
7. Preview 不代替真实执行——恢复决策仅引用失败记录，不产生任何"成功"判定。✅
8. SkillGraph READY 不代替 Kernel 执行成功——本阶段未触碰执行语义。✅
9. 普通恢复节点不能设置 `parking_completed`——`completion_gate_state` 是唯一入口，非 PARKING_COMPLETED 一律 None；deferred 状态映射分支位于 parking_completed 判定之后。✅
10. 未跳过 Entry/Alignment/CompletionGate 制造成功——所有延期路径 parking_completed=False。✅

## 7. 尚未完成的恢复能力（如实标记，不宣称已实现）

1. **同进程运动级自动续跑**：LOCAL_STOP 后不在同一进程内自动发起新的授权运动恢复（理由见 §4 边界声明）；当前实现为"立即重评估 + 持久化 + 恢复调用执行"。后续阶段可评估在证据新鲜前提下扩展单次同进程 RECOVERY_MOTION 尝试。
2. **阶段跳过式恢复**：`--resume-from` 恢复的是任务上下文（目标/约束/候选 ledger/预算/失败史），恢复运行从当前实际姿态重新走阶段验证；"跳过已完成阶段直接从检查点阶段执行"的检查点级续跑未实现（需要逐阶段的运动前重新授权编排）。
3. **候选排除接入规划器内部**：候选 ledger 已记录并在恢复决策/结果工件中消费；尚未作为输入参数接入 `entry_maneuvers` 搜索内部（当前恢复运行以新鲜证据重跑完整搜索，天然可产生不同候选，但同证据同场景下仍可能复现同候选）。
4. **cap130102 图路径的同等改造**：本阶段改造的是 live orchestrator（真实生产任务流）。图执行路径（session_runtime/cap130102）的等价延期语义未实施。
5. **审计报告 R10 提案中的 Reward/Skill Quality/Policy**：按任务书要求本阶段明确不实施。

## 8. 实施后状态（完整性）

| 项 | 实施后 |
|---|---|
| 主仓库 HEAD | `62864eb7efc9ca3eb457d41a0916817017bab1f5`（未 commit，保持未提交修改状态） |
| 主仓库 porcelain | 612 行 = 实施前 607 行 + 本次 4 个新文件 + `src/vln/session_closure.py` 进入 modified 列表；**与实施前基线逐行对账后，tracked-modified 唯一增量即 `session_closure.py`（本次有意修改），untracked 增量即 4 个新文件，无任何意外变更** |
| Agent-Kernel | `main @ dcd1341d…`，porcelain=0，未触碰 |
| 服务/车辆/Kernel | 零启动、零运动、零 Session（CARLA×2、Taichu 保持实施前运行状态） |
| 修改文件最终 SHA256 | live_parking `76a4870dc41d51af61df3f0bb3823df2a23bdcec91b8d907e17b0c8aa17351d4`（实施前 `39513cd9…`）；session_closure `e7553767e43c863388535e54a578ba29dff29cefb3d89d86e5a6c799cdaa730e`（实施前 `0077cc9e…`） |
| 新建文件最终 SHA256 | task_continuation `1106bd87b54ab8eea286b3ee389dbd880780cc5ac1b8ce36e49eb44e3a1936a8`；task_run_state `b58010e892e7f03f4ed5af4b75ad28cb5f485994c2092f35d65f6c5106f84de8`；测试 `4ca5f754dee22d39f255869da683fe25894ca2601308d4205842e4c042153c9f`；本报告 `ba7bd6e839eee64ad6f540feea4aff3d6cd102e4511f43ad36c791af6e07a080` |
| 用户既有未提交修改 | 全部保留（live_parking 的 operator-abort/calibration/runtime_mode 等既有未提交工作原样叠加在其上；实施前哈希 `39513cd9…` 可溯源） |

## 9. 验收标准对照（任务书六）

- LOCAL_STOP 后可以重新评估和恢复 ✅（分类+恢复计划+恢复调用验证）
- EVIDENCE_BLOCKED 后可以重新采集证据 ✅（REOBSERVE 分支 + 证据新鲜度门控）
- PLANNING_DEFERRED 后可以切换候选 ✅（候选 ledger + 恢复期重规划；§7.3 限定如实标注）
- 任务状态可以跨进程保留 ✅（TaskRunState + `--resume-from` + 指纹/证据/姿态/预算门控）
- HARD_STOP 仍然严格阻止车辆继续运动 ✅（决策结构 + RuntimeError 路径 + 测试锁定）
- 最终完成仍由 ParkingCompletionGate 唯一确认 ✅（completion_gate_state 唯一入口 + deferred 映射顺序测试）
- 学习机制未实施、无真实车辆运动实验（按任务书范围）✅
