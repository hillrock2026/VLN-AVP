# CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-02-R2 — 交付报告
## Production Entry Safety Signal Completion & Resume Artifact Protection

- 日期（UTC）：2026-12-24
- 性质：R1 独立验收 REQUIRES_FIX 后的**定向修复**（不重构、不扩张）
- 实施约束遵守：主仓库 HEAD 不变（`62864eb7…`，未 commit/push）；Agent-Kernel 零修改（`main @ dcd1341d…` porcelain=0）；无 reset/clean/stash/checkout；无 CARLA/Taichu 启停；无车辆运动、Session、Permit、`parking.move`；用户全部 dirty/untracked 保留原状

---

## 1. S1-A 与 S1-B 的真实根因

**S1-A 根因（三个独立缺陷，全部以真实工件复现）**：
1. **内核请求失败信号缺失**：真实 Entry 内核失败形状是 `rounds[N].kernel = {called:true, request_id, request_ok:false, execution_status:null, error:"Kernel response is not ok (…)"}`（grounded：`docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json`）。R1 extractor 只识别 `authorized:false` 事务与状态键 DENIED/FAILED，`request_ok:false` 完全漏检 → attempt2 被判 PLANNING_DEFERRED。
2. **verifier SAFE_STOP**：`final_verification.stage=="SAFE_STOP"`（grounded：`artifacts/cap-18-03-08-11/run-05/entry/result.json`）R1 已识别（本项无需修复，本次补齐来源溯源与回归锁定）。
3. **配置误检**：真实 r2 Alignment 结果中 `steering_calibration.qualification.candidate.spec.stop_conditions = {"collision":true,"safety_stop":true,"operator_abort":true,…}` 是**配置规格**（哪些条件会触发停止），R1 extractor 把其中的布尔旗标当作已发生事件 → 三重误报 HARD_STOP，掩盖真实失败（production_reposition 规划失败，应 PLANNING_DEFERRED）。

**S1-B 根因（两个残留风险）**：
1. R1 的拒绝路径位于 output 目录创建与 TraceRecorder **之后**，且写 `output/result.json`——若该目录已有原始失败 result.json 会被覆盖，且拒绝本身创建运行目录骨架。
2. main() 级控制流未验证。

## 2. 修改文件清单

| 文件 | 实施前 SHA256 | 实施后 SHA256 | 修改内容 |
|---|---|---|---|
| `src/vln/skills/task_continuation.py` | `6e9ac9fa…` | `e131cf2f…` | Task A/B/C：`extract_safety_facts` 重写 |
| `scripts/carla_cap08c02_live_parking.py` | `548deaf4…` | `e3758c48…` | Task D（两处 HARD 持久化顺序）+ Task E（早期 gate + adopt-only） |
| `tests/vln/test_cap_sim_loop_13_c1_r10_task_continuation.py` | `4d537c2e…` | `5b7e78a0…` | R1 两项断言更新为 R2 契约（更严） |
| `tests/vln/test_cap_sim_loop_13_c1_r10_impl02_r2.py` | 新建 | `1e9a818a…` | 17 项 R2 测试（真实工件回归 + HARD 持久化 + main 级拒绝） |
| `src/vln/skills/task_run_state.py` | `49d4d3a1…` | 未变 | 本次零改动 |

## 3. 每个修改对应解决的问题

### Task A（内核失败提取，task_continuation.py）
- 新 fact **`kernel_request_failed`**：仅当节点携带内核 round 记录签名（`request_id`/`capability_id`/`called` 之一）且 `request_ok is False` 时触发——裸 `request_ok:false`（如 planner 诊断字段）不解释为内核失败（测试 `test_r2_request_ok_false_outside_kernel_record_not_a_kernel_failure`）。
- `_HARD_REASON_MARKERS` 增加生产 `stop_reason` 前缀 **`kernel_execution_failed`**（attempt2 顶层错误文本 → HARD）。
- `rounds[].kernel.execution_status=="failed"` 由既有状态键规则覆盖（测试锁定）。
- `handle_stage_failure` 合并：`kernel_request_failed or kernel_failed` → 硬分类；`safety_facts` 与 transitions 记录之。
- **不升级普通失败**：run-16 真实 ENTRY_REJECTED（建议存在、无碰撞、内核无失败）→ 仍 PLANNING_DEFERRED。

### Task B（verifier SAFE_STOP，task_continuation.py）
- 保留 `stage=="SAFE_STOP"` → `verifier_safety`（run-05 实测命中）。
- 新增 **`sources` 溯源**：每个 fact 记录产生它的 JSON 路径（如 `final_verification.stage`、`rounds[2].execution.safety_stop`、`rounds[0].kernel.request_ok`），facts 为幂等布尔——不重复制造虚假事件，保留原始事件来源与执行轮次上下文；`safety_facts["sources"]` 随决策持久化。

### Task C（配置排除，task_continuation.py）
- `_CONFIG_SUBTREE_KEYS = ("stop_conditions",)`：walk 遇到该键的子树**整体跳过**（不解释、不下降）——配置描述与执行事件的区分是结构性的（grounded 于真实 r2 工件的 spec 路径），不是字符串黑名单。
- 真实检测能力保留：同一 payload 同时含配置与真实执行事件时，真实事件照常触发（`test_r2_real_collision_and_abort_still_detected_alongside_config`：真实 `collision_count:1` 与 `operator_abort:true` 触发，配置里的 `safety_stop:true` 不触发）。
- 布尔旗标 `collision:true`/`operator_abort:true` 增加内核记录守卫（内核 round 记录携带的是请求元数据，不是碰撞事件）。

### Task D（HARD_STOP 持久化顺序，live_parking）
- `_stage_task_failure` HARD 分支：**`_persist_task_run_state` → `_set_stage(safe_stop)` → `raise RuntimeError`**（源序测试锁定 persist < raise）。
- BINDING_PREFLIGHT 内联点同样处理。
- 持久化记录含 `task_state=HARD_STOP`、`failure_class`、`safety_facts`（含 sources）、transitions（含 safety）→ 后续 resume 被 `task_state_not_recoverable` 拒绝（测试验证）。
- 持久化失败：`_persist_task_run_state` 捕获并记 `result["task_state_persistence_error"]`，**随后照常 raise**——不静默继续、不伪装成功、HARD 不降级（HARD 分支不设置 `task_deferred`，已验证）。
- 不触碰 entry/result.json（写入目标是 orchestrator 自身的 task_run_state.json）。

### Task E（resume 拒绝工件保护，live_parking）
- resume 验证整体**前移至 `output = Path(args.output_dir)` 之前**（预算校验后；源序：gate < return 5 < output 目录创建 < TraceRecorder < result 初始化 < adopt < Session）。
- 拒绝时：stderr 打印 + `return 5`；**不创建任何目录**（gate 段零 mkdir，main 级实测全新嵌套 output 路径不存在）；**不写 result.json**；不创建 TaskRunState；不初始化替代任务。
- 诊断文件：仅当 output 目录**已存在**且 `resume_rejected.json` **不存在**时写入专用诊断（schema `vln.cap08c02.resume_rejected.v1`，含拒绝原因/detail/指纹/时间）；重复拒绝不覆盖诊断。
- 合法恢复：验证通过后 `prior_task_state` 传递到原位置执行 adopt（budget/ledger/transitions/run_dirs 继承语义不变）。

## 4. 真实 Entry / Alignment 工件回归结果

| 工件 | 真实性质 | 提取 facts | 分类（hint=PLANNING） |
|---|---|---|---|
| `cap-08c-01-attempt2-session-mismatch/entry/result.json` | 内核请求失败（request_ok=false + called=true） | `kernel_request_failed`（源 `rounds[0].kernel.request_ok`） | **HARD_STOP**（R1 误判 PLANNING） |
| `cap-18-03-08-11/run-05/entry/result.json` | verifier SAFE_STOP | `verifier_safety`（源 `final_verification.stage` + 真实 rounds 执行事件） | **HARD_STOP** ✓ |
| `wp4a6c1-r2-real/.../alignment/result.json` | 纯配置 + 规划失败 | **零 facts** | **PLANNING_DEFERRED**（R1 误判三重安全 HARD） |
| `cap-18-03-08-17/run-16/entry/result.json` | 普通 ENTRY_REJECTED | 零 facts | **PLANNING_DEFERRED** ✓（不升级） |

另：真实内核拒绝事务工件（`carla-02-safety-auth-fail`）→ `kernel_denied`（既有测试保持通过）。

## 5. HARD_STOP 持久化结果

- 源序：两处 HARD 分支均为 persist → raise（测试锁定）。
- 行为：HARD 决策持久化后 `load_task_run_state` 得 `task_state="HARD_STOP"`、`safety_facts.kernel_request_failed=true`、transitions 含 safety 块；`resume_eligibility` 拒绝（`task_state_not_recoverable`）。
- 持久化失败路径：错误记录进 result，raise 不受影响（fail-closed 保持）。

## 6. main 级 RESUME_REJECTED 测试结果

`tests/vln/test_cap_sim_loop_13_c1_r10_impl02_r2.py`：以 stub `carla` 模块 import 真实 orchestrator，**实际调用 `main()`**（非 helper），并.spy `nav01b.Session`/`spawn_parked_vehicle` 为 AssertionError sentinel：

| 场景 | 退出码 | result.json | 输入工件 | 新目录 | Session/spawn |
|---|---|---|---|---|---|
| 状态文件不存在 | 5 | 不写 | 不存在/不创建 | 零 | 0 次调用 |
| JSON 损坏 | 5 | 不写 | 字节不变 | 零 | — |
| schema 不兼容 | 5 | 不写 | 不变 | 零 | — |
| HARD_STOP 状态 | 5 | 不写 | 不变 | 零 | — |
| 预算耗尽（output 已有 sentinel result.json） | 5 | **字节不变** | 字节不变 | 零 | 诊断 `resume_rejected.json` 写入且二次拒绝不覆盖 |
| 指纹不匹配（嵌套新 output 路径） | 5 | — | 不变 | **路径不存在** | — |

## 7. 测试数量

| 集合 | 结果 |
|---|---|
| 新增 R2 测试（真实工件回归 8 + HARD 持久化 4 + main 级拒绝 5） | **17 passed** |
| R10 continuation 套件（含 2 项 R1 断言按 R2 契约收紧） | **57 passed** |
| 直接相关回归（close_reason、session_closure、operator_abort、wp4a3、persistence_safety、restaging handoff/authorization/restaging×4） | **210 passed** |
| 更广回归（14 个 import 被改模块的测试文件） | **212 passed, 11 skipped** |
| **合计** | **496 passed, 11 skipped, 0 failed** |

（`test_entry_recovery.py` 为 R1 已记录的基线既有失败文件，本次未修改其覆盖模块，未重复运行。）

## 8. 仓库前后状态

| 项 | 前 | 后 |
|---|---|---|
| 主仓库 HEAD | `62864eb7…` | 同（未 commit） |
| modified / untracked | 98 / 516 | 98 / 517（唯一新增 untracked = R2 测试文件；本报告另计） |
| Agent-Kernel | `dcd1341d…`/0 | 同，零修改 |
| 服务 | CARLA×2、Taichu 运行中 | 同，未触碰；零车辆运动 |

## 9. 尚未解决的问题

1. `_after_entry` 中 entry 最终验证未完成路径的直接分类（当前经 `entry_code != 0 → restaging → source_entry` 链路间接覆盖）仍是可选加固点。
2. `_CONFIG_SUBTREE_KEYS` 目前为 grounded 最小集（`stop_conditions`）；若未来出现其他配置容器键误检，按同样结构化方式扩展。
3. main 级测试以 stub carla import 真实脚本——离线验证控制流与工件保护；**不构成真实 CARLA 执行验证**（见下）。

## 10. 验收条件自评

- 完成标准 S1-A 十项：全部满足（真实工件回归 §4、持久化 §5、fail-closed 与不覆盖已测）。
- 完成标准 S1-B 十项：全部满足（main 级实测 §6）。
- 工程约束六项：全部满足（§8）。
- 诚实声明：本报告所有"通过"均为**离线单元/源序/main-stub 测试**结果，不表示真实 CARLA 执行成功，不宣称自主泊车生产就绪。
- **已满足交给 GLM-5.3 独立只读验收的条件**：修改范围最小且可溯源（§2 哈希）、真实工件回归可复现（§4 路径给出）、main 级控制流可独立重跑（§6 测试文件）、仓库状态可对账（§8）。
