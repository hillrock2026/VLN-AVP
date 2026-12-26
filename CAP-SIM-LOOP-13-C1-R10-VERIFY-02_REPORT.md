# CAP-SIM-LOOP-13-C1-R10-VERIFY-02 — 独立技术验收报告
## Hard-Stop Classification & Resume Rejection 独立验证

- 验收者：GLM-5.3（独立技术验收者；与实施者 DeepSeek 无关）
- 执行模式：`READ_ONLY_INDEPENDENT_VERIFICATION`（全程只读；独立验证脚本与输出在 `/tmp/r10-verify-02/`；未修改任何源码/测试/配置/工件；未创建 Session/Permit/HMAC；未调用 `parking.move`；未启动任何车辆运动或服务）
- 验证日期：2026-12-24
- 现场基线：主仓库 `cap-learn-04-trajectory-to-skill @ 62864eb7efc9ca3eb457d41a0916817017bab1f5`，98 modified + 514 untracked；Agent-Kernel `main @ dcd1341d…` porcelain=0（未触碰）

---

## 1. Executive Verdict

## **REJECTED**

两条独立依据，任一均足以否决：

**依据一（决定性）：R10-IMPLEMENT-02 在本仓库中不存在。** 五个关键文件（live_parking、task_continuation.py、task_run_state.py、session_closure.py、验收测试）的 SHA256 与 IMPLEMENT-01 定稿状态**逐字节一致**（live_parking `76a4870d…`、task_continuation `1106bd87…`、task_run_state `b58010e8…`、session_closure `e7553767…`、测试 `4ca5f754…`）；全仓无 R10-VERIFY-01 / IMPLEMENT-02 任何工件；无 stash、无相关分支；最近 24 小时内修改的文件仅为 IMPLEMENT-01 交付物。**不存在任何"已实施的修复"可供验收。**

**依据二：对当前代码的独立缺陷复现成功。** 33 项独立检查（独立构造冲突输入、独立驱动生产函数、隔离临时状态目录）中 9 项为缺陷实证：S1-A 六项（硬安全信号可被覆盖）、S1-B 两项（恢复拒绝非显式、静默变为新任务）、加一项"碰撞后状态可恢复"。按验收规则"只要任何 S1 缺陷仍然存在，不得给出 ACCEPTED"。

| 分项 | 判定 |
|---|---|
| A. Hard-Stop Classification | **FAIL** |
| B. Explicit Resume Rejection | **FAIL** |
| C. Kernel Safety Boundary | **PASS** |
| D. Task Identity Preservation | **FAIL** |
| E. Regression | **PASS** |

---

## 2. S1-A 独立证据（硬安全信号可被覆盖）

### 2.1 真实传递链追踪（代码级）

要求的链路：真实执行结果 → stage result → failure metadata → 生产调用点 → task continuation 分类 → 持久化 task state → recovery decision。逐环取证：

1. **分类优先级实现**（`src/vln/skills/task_continuation.py:163-167`）：`kernel_denied` 标志 → `verifier_safety` 标志 → **显式 `failure_class` 提示** → 关键词（`_HARD_KEYWORDS` 行 143 含 `collision`/`operator_abort`）。**提示级参数位于安全关键词之前。**
2. **生产调用点**（`scripts/carla_cap08c02_live_parking.py` 10 处：5248 binding、5796 approach、5897/5911 target-verification、6041 alignment、6130 calibration-handoff、6261 post-align-reobs、6307 post-align-audit、6488 entry-restaging）：**全部 10 处只传 `failure_class` 提示字符串，无一传递 `verifier_safety=True` / `kernel_denied=True`**（全文件 grep 计数：调用点安全标志参数 = 0；这两个形参自 IMPLEMENT-01 起即在生产侧为死参数）。
3. **collision 信息从未进入分类边界**：10 处调用点的实参中 `collision` 出现次数 = 0。approach 阶段的 `collision_events`（`approach_result["collision_events"]`，见 5870 附近）仅用于 `authorize_entry`，从不传入 `_stage_task_failure`。
4. **持久化与恢复决策**：分类结果直接写入 TaskRunState（`_persist_task_run_state`）并决定 `defer`/恢复分支（RECOVERY_MOTION / REOBSERVE / ALTERNATE_CANDIDATE）。

### 2.2 冲突输入测试结果（独立构造，驱动生产函数）

| # | 输入 | 预期 | 实际 | 判定 |
|---|---|---|---|---|
| A1 | hint=`LOCAL_MOTION` + reason 含 `collision`（approach 调用点的实际形态） | HARD_STOP | `LOCAL_MOTION` | **缺陷** |
| A1b | 同上经 `handle_stage_failure` 完整决策 | HARD/不延期 | `LOCAL_STOP, defer=True, branch=RECOVERY_MOTION` | **缺陷** |
| A2 | hint=`PLANNING` + `kernel_denied=True` | HARD | `AUTHORIZATION→HARD` | 机制存在但见 A4 |
| A3 | hint=`EVIDENCE` + `verifier_safety=True` | HARD | `HARD_SAFETY` | 机制存在但见 A4 |
| A5 | **端到端**：entry 结果含 `collision_events`+kernel motion（生产形状）→ `restaging_eligibility`（`src/vln/parking/entry_restaging.py:82`）返回 `(False, "Entry restaging is only defined for a rejection without Entry motion", "ENTRY_PLANNING")` → `_RESTAGING_FAILURE_CLASS_MAP["ENTRY_PLANNING"]="PLANNING"` → 完整决策 | HARD_STOP | **`PLANNING_DEFERRED, defer=True`** | **缺陷（最严重）** |
| A5b | A5 状态持久化后 `resume_eligibility` | 拒绝 | **`ok=True`（碰撞后状态可恢复！）** | **缺陷** |
| A6 | 真实 r1 工件 abort 文本（`operator_abort_channel_unreadable:…`）于 ALIGNMENT（hint=None） | HARD | `HARD_SAFETY`（碰巧经关键词命中） | 通过 |
| A7 | 真实 phase2-abort 工件文本（`ValueError: record.x_must_be_finite_number`，无任何安全关键词） | HARD | `UNKNOWN→HARD`（fail-closed 默认兜底） | 通过 |
| A8 | 运行期 operator abort 出现在 APPROACH 调用点（hint=`LOCAL_MOTION`） | HARD | `LOCAL_MOTION` | **缺陷** |
| A9 | UNKNOWN（全新失败文本） | HARD | `UNKNOWN→HARD` | 通过 |
| A10 | 普通证据过期 / 普通规划失败 / 非安全局部运动失败 | EVIDENCE_BLOCKED / PLANNING_DEFERRED / LOCAL_STOP | 一致 | 通过 |

统计：**S1-A 相关 12 项检查，6 项缺陷实证。**

### 2.3 结论（S1-A = FAIL）

安全标志的优先级机制在**分类函数内部**存在（A2/A3 通过），但**没有任何一条真实生产路径把安全信号送到该机制**：碰撞、Kernel DENIED/FAILED、verifier 安全失败、运行期 operator abort 在 approach/binding/verification/entry 各站点全部被静态提示字符串（LOCAL_MOTION/EVIDENCE/PLANNING）压制为可延期类别。UNKNOWN 的 fail-closed 兜底（A7/A9）是当前唯一的实际安全网，但它依赖"reason 文本恰好不含已知关键词"，且 alignment 站点（hint=None）之外不生效。最严重路径：**entry 真实碰撞 → ENTRY_PLANNING → PLANNING_DEFERRED → 持久化 → resume 被接受**——硬安全状态在持久化之后即失去不可恢复语义。

---

## 3. S1-B 独立证据（显式 Resume Rejection）

### 3.1 真实链路追踪

CLI `--resume-from`（argparse 定义）→ `carla_cap08c02_live_parking.py:4180` `if args.resume_from:` → `load_task_run_state`（4186）→ `resume_eligibility`（4190，指纹/预算/授权证据/姿态门控）→ ok 分支 `continuation.adopt`（4195）/ **else 分支仅记录 `task_resume_info = {"resumed": False, "refused": reason, …}`（4213-4218）→ 控制流直接落入后续新任务初始化（spawn/goal/binding/approach）**。

### 3.2 独立测试结果（隔离临时状态目录）

| # | 场景 | 资格门为单元级行为 | orchestrator 实际行为 | 判定 |
|---|---|---|---|---|
| B1 | 指纹不匹配 | 拒绝 `scenario_config_hash_mismatch`；原状态文件字节+mtime 不变 | 记录 dict 后**继续全新任务** | 资格门✓/显式性✗ |
| B2 | 状态文件损坏（非法 JSON） | loader 抛 `JSONDecodeError` | 外层 `except Exception` 吞掉 → 软继续 | **缺陷** |
| B2b | schema 不识别 | `TaskRunStateError` | 同上软继续 | **缺陷** |
| B3 | 预算耗尽 | 拒绝 `recovery_budget_exhausted` | 软继续 | **缺陷** |
| B4 | 状态文件不存在 | `FileNotFoundError` | 软继续 | **缺陷** |
| B5 | 持久化的 HARD_STOP | 拒绝 `task_state_not_recoverable` | 软继续 | 资格门✓/显式性✗ |
| B6 | 合法恢复 | `ok=True`；ledger/budget 正确继承 | task_id 为常量 `cap08c-02`（平凡保持）；**新 defer 记录的 `run_dirs=[当前 output]` 丢弃先代 run_dirs**（`_persist_task_run_state` 源码），血统断裂 | 部分 |
| B7 | 统一 `RESUME_REJECTED` 标记 | — | **全文件计数 = 0，不存在** | **缺陷** |
| B7b | 拒绝分支是否 raise/exit/阻止新任务 | — | **正则提取拒绝分支体：无任何 raise/SystemExit/return，控制流直接落向新任务初始化** | **缺陷** |
| B8 | 拒绝不改预算/不写状态 | `continuation.adopt` 仅存在于 ok 分支；`save_task_run_state` 全文件仅 1 处（`_persist_task_run_state`） | 通过 | 通过 |
| B9 | 无 `--resume-from` 时正常新任务 | resume 为 opt-in（default None） | 通过 | 通过 |

### 3.3 结论（S1-B = FAIL；D = FAIL）

恢复资格门本身（单元级）全部正确工作且拒绝时不改预算、不写任何状态、原文件零污染（B1/B8、P3）。但**拒绝在 orchestrator 层不是显式事件**：没有 `RESUME_REJECTED` 语义，五种拒绝场景（含损坏/缺失文件被异常吞掉）全部静默落入全新任务初始化——"显式恢复失败悄悄变成新任务"这一 S1 缺陷**在当前代码中真实存在**。合法恢复路径存在血统缺口（run_dirs 丢弃；task_id 为常量，"恢复原 task_id"平凡成立但会话/输出目录全新）。

---

## 4. 真实生产调用链（摘要）

- **分类链**：阶段失败 → `_stage_task_failure`（10 站点，行号见 §2.1）→ `handle_stage_failure`（controller）→ `classify_stage_failure`（`task_continuation.py:150-198`，优先级 163-167）→ HARD:原 RuntimeError 路径；可恢复:`_persist_task_run_state`（`save_task_run_state` 原子写）→ `TaskDeferredError` → orchestrator 独立 except 分支 → `status=TASK_DEFERRED`、close `TASK_DEFERRED`、exit 4。
- **恢复链**：`--resume-from`（4180）→ load → `resume_eligibility`（`task_run_state.py`）→ adopt（仅 ok）→ 全新运行各阶段重新验证。
- **entry 碰撞链（缺陷链）**：entry 碰撞（`collision_events`、kernel_executions>0）→ `restaging_eligibility`（`entry_restaging.py:109-117`）→ `ENTRY_PLANNING` → `_RESTAGING_FAILURE_CLASS_MAP` → `PLANNING` 提示 → 压制关键词 → `PLANNING_DEFERRED` → 持久化 → resume 接受。

## 5-7. 冲突输入测试结果 / Resume 状态持久化对比 / 新任务初始化

见 §2.2、§3.2 表格。持久化对比关键项：拒绝路径原状态文件字节与 mtime 零变化（B1）；拒绝不写任何新文件（B8 + P3：资格检查后目录仅含原文件）；原子写对残留 `.tmp` 稳健（P1）；defer 记录 `parking_completed` 恒为 False（P2）；`TASK_COMPLETED` 仅能来自 gate 决策（P4）。**新任务初始化在恢复拒绝时未被阻止**（B7b），仅在不带 `--resume-from` 时为合法行为（B9）。

## 8. Kernel 安全边界检查（C = PASS）

- 两个新模块无 `import carla` / `parking.move` / `kernel_dispatch` / `spawn_actor`（K1 grep 清洁）。
- 本次验证范围内未发现任何绕过 Session/Permit/HMAC 或 Kernel motion authorization 的新路径；恢复/延期决策层只做分类与持久化，不产生运动。
- 车辆停止仍完全经由既有 Kernel 路径；resume 上下文路径本身无运动调用。
- 注意：C 项通过**不减轻** A 项——问题不在 Kernel 边界，而在任务级分类把安全事件标为可恢复。

## 9. 独立测试数量和结果

- 独立验证脚本 `/tmp/r10-verify-02/verify_s1a_s1b.py`：**33 项检查**（24 通过 / **9 项缺陷实证**），全部以生产函数驱动（`classify_stage_failure`、`TaskContinuationController`、`restaging_eligibility`、`save/load/resume_eligibility`），输入含真实历史工件文本（r1、phase2-abort-01）与生产形状构造，隔离临时状态目录。
- 回归：**87 passed**（task_continuation 26 项 + close_reason + session_closure + operator_abort + wp4a3 recovery preservation + persistence_safety）。既有测试全部通过——但其覆盖面恰好不含本报告的冲突输入场景（实施者测试只测了标志优先级本身，未测"生产调用点从未传标志"）。
- 本验证只读，仓库零修改（验证后 porcelain 与验证前一致）。

## 10. 剩余风险

1. **碰撞后可恢复**（最高风险）：entry/approach 碰撞被分类为可延期；恢复调用通过资格门后可重新授权运动。在真实车辆上这是安全链上的实际漏洞。
2. UNKNOWN 兜底依赖 reason 文本；`_stage_task_failure` 的硬路径 `revision_status` 默认 `safe_stop`，若未来有站点传错提示，安全事件可能静默延期。
3. resume 的 run_dirs 血统断裂使跨延期周期的完整执行史无法从单文件重建（transitions 有部分记录）。
4. 损坏/缺失状态文件的异常被静默吞掉，操作者只能从 `result["task_resume"]` 发现，无退出码区分。

## 11. 是否具备进入 R10-IMPLEMENT-03 的条件

**不具备。** 进入下一阶段前必须先完成 S1 修复（即真正意义上的 IMPLEMENT-02），最小修复要求：

1. **S1-A**：在 `_stage_task_failure` 增加**结构化安全输入**（由调用点从 stage result 实测提取：`collision_events`、kernel execution status、verifier safety reasons、operator abort 状态），任一存在即强制 HARD（标志优先于提示）；entry 碰撞链的 `_RESTAGING_FAILURE_CLASS_MAP` 不得把含碰撞/安全停止的 entry 结果映射为 PLANNING；为"hint 与安全关键词冲突"增加显式拒绝或告警。
2. **S1-B**：恢复拒绝统一为显式 `RESUME_REJECTED` 终态（明确的退出码/结果字段），拒绝时不得进入新任务初始化；损坏/缺失文件不得被通用异常处理器吞掉；合法 resume 持续记录 run_dirs 血统。
3. 补充测试必须覆盖：调用点级安全信号提取（非分类函数级）、碰撞端到端持久化后 resume 被拒、五类拒绝的显式退出行为。

修复完成后需重新执行本验收（VERIFY-03）。

---

## 附：验证完整性

- 本次验证未修改任何文件；独立脚本与输出位于 `/tmp/r10-verify-02/`（`verify_s1a_s1b.py`、`state_a5/`、`state_b/`、`state_p/` 等临时目录）。
- 判定为 REJECTED 的双依据相互独立：工件缺失（§1 依据一）+ 缺陷实证（§1 依据二）。即使 IMPLEMENT-02 事后被找到于其他位置，依据二仍然独立成立。
