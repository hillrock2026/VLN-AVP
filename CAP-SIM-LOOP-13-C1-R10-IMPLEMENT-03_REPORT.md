# CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-03 — 交付报告
## Production Entry Failure Safety Payload Propagation

- 日期（UTC）：2026-12-24
- 性质：BLOCKING 定向修复（R10 Finding A / S1-A）——只修数据传播，不改分类策略
- 约束遵守：主仓库 HEAD 不变（`62864eb7…`，未 commit/push）；Agent-Kernel 零修改（`main @ dcd1341d…` porcelain=0）；无 reset/clean/stash/checkout；无服务启停、车辆运动、Session/Permit/`parking.move`；用户 dirty/untracked 全部保留

---

## 1. Root Cause

**丢失点**：orchestrator 在 `entry04.main` 非零退出后完整读入原始结果（`result["entry_result"] = json.loads(entry_dir/result.json)`，live_parking:6500——**含 `rounds[].kernel` 与 `final_verification`**），并传入 `_run_entry_restaging(entry_result=…)`；但 Entry 失败分类调用点（live_parking:6603 区段）只传 `stage_payloads=(entry_restaging, run_state.get("entry") or {})`：

1. `record["source_entry"]` 白名单（R2 引入）**不含 `rounds` 与 `final_verification`**——`rounds[].kernel.request_ok=false` 与 `final_verification.stage=SAFE_STOP` 两个安全信号源在生产载荷中不存在；
2. `run_state["entry"]` 依赖 `_after_entry` 回调运行——entry 早期失败时为空；即使运行，其 `kernel_correlations` 只有 request_id/execution_status 摘要（execution_status=null 不触发）。

**实证（真实工件穿过修复前生产载荷构造）**：attempt2（内核请求失败）→ **零安全事实** → 被 `_RESTAGING_FAILURE_CLASS_MAP` 提示（STAGING→LOCAL_MOTION / ENTRY_PLANNING→PLANNING）降级为可恢复；run-05 仅因 `run_state["entry"]` 恰好保留 verifier 元数据才检出——不依赖它的保证不存在。

**旧测试未发现的原因**：R2 测试直接把完整工件 JSON 交给 `extract_safety_facts`（单元级），从未经过 `_run_entry_restaging` 的白名单构造与失败调用点的载荷组装——单元识别成功 ≠ 生产链传播成功。

## 2. Minimal Changes

| 文件 | 前 SHA256 | 后 SHA256 | 修改 |
|---|---|---|---|
| `scripts/carla_cap08c02_live_parking.py` | `e3758c48…` | `e259eefd…` | ① 新增模块级纯函数 `_entry_failure_stage_payloads(entry_restaging, run_state_entry, entry_result, *, entry_executed)`；② Entry 失败调用点 `stage_payloads=` 改为经该 builder 传入 `result.get("entry_result")`（`entry_executed=True`） |
| `tests/vln/test_cap_sim_loop_13_c1_r10_task_continuation.py` | `5b7e78a0…` | `7f714d8a…` | 接线断言接受 builder 形式（1 处，语义更严：builder 即接线） |
| `tests/vln/test_cap_sim_loop_13_c1_r10_impl03_entry_payload.py` | 新建 | `ea63a64d…` | T1–T6 生产路径行为测试（8 项） |

`task_continuation.py` / `task_run_state.py` **零修改**（`e131cf2f…`/`49d4d3a1…` 未变）——分类与持久化接口已遍历全部 payloads（§3.3 合并规则天然满足），本次只让数据到达。

## 3. Production Data Flow

**修复前**：
```
entry04.main ≠ 0 → result["entry_result"](含 rounds[].kernel、final_verification)
→ _run_entry_restaging → record["source_entry"] 白名单(无 rounds/final_verification)
→ _stage_task_failure(stage_payloads=(entry_restaging, run_state["entry"] 或空))
→ extract_safety_facts 拿不到内核/verifier 信号 → LOCAL_STOP/PLANNING_DEFERRED
```
**修复后**：
```
… → _stage_task_failure(stage_payloads=_entry_failure_stage_payloads(
      entry_restaging, run_state.get("entry") or {}, result.get("entry_result"),
      entry_executed=True))
→ payloads = (restaging record, run_state entry[若非空], 原始 entry_result[同一对象引用])
→ extract_safety_facts 遍历全部 → rounds[0].kernel.request_ok / final_verification.stage
   以原始工件内 JSON 路径进入 safety_facts["sources"] → HARD_STOP → 先持久化再 raise(R2 顺序不变)
```
**防护（T5）**：`entry_executed=True` 且 `entry_result is None` → builder 抛 `ValueError("entry safety payload missing…")`（显式不可分类，经通用 except → FAIL，**不静默降级为可恢复**）；未执行 entry（entry_executed=False）缺载正常。不依赖 `source_entry` 白名单、不依赖 `run_state["entry"]` 非空、不修改 `entry_result`（仅引用，T6 以 `json.dumps` 逐字节与 identity 断言）。

## 4. Real Artifact Results（全部经生产函数链）

| 工件 | 生产链入口 | 提取事实（sources） | 最终状态 | 持久化/Resume |
|---|---|---|---|---|
| `docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json` | 真实 `_run_entry_restaging`（早退路径，返回 STAGING 提示）→ builder → `handle_stage_failure` | `kernel_request_failed`（`rounds[0].kernel.request_ok`） | **HARD_STOP**（击败 STAGING 提示） | `task_state=HARD_STOP` 持久化；resume 拒绝 `task_state_not_recoverable`；persist-before-raise 源序锁定 |
| `artifacts/cap-18-03-08-11/run-05/entry/result.json` | 同上，且 `run_state_entry=None`（模拟 after_entry 未运行） | `verifier_safety`（`final_verification.stage` + rounds 真实执行事件） | **HARD_STOP** | 同上 |
| `artifacts/cap-18-03-08-17/runs/run-16/entry/result.json`（普通拒绝；eligible 故用生产形状 restaging 失败 record + builder） | builder + `handle_stage_failure` | 零安全事实 | **LOCAL_STOP/可恢复**（不升级） | 正常延期语义 |
| 构造普通规划失败（SEARCH_BUDGET_EXHAUSTED、kernel_executions=0、无安全事件） | 同上 | 零安全事实 | **PLANNING_DEFERRED**（不升级） | 正常延期语义 |

注：T1/T2 的生产链测试真实调用了 `_run_entry_restaging`（其早退路径仅使用 `entry_result`，在任何 CARLA/Kernel 对象使用之前返回——已核对该函数源序）；attempt2/run-05 均为 ineligible，走早退。run-16 为 eligible，离线不可走完整 restaging（需要 CARLA），故其载荷组装经同一生产 builder 函数。

## 5. Regression Tests

| 命令 | 结果 |
|---|---|
| `pytest tests/vln/test_cap_sim_loop_13_c1_r10_impl03_entry_payload.py`（新增 T1–T6，8 项） | **8 passed** |
| `pytest tests/vln/test_cap_sim_loop_13_c1_r10_impl03… impl02_r2… task_continuation…`（R10 三套件合跑） | **82 passed** |
| 直接相关回归（close_reason、session_closure、operator_abort、wp4a3、persistence_safety、restaging handoff/authorization/17/06_01/18/40b） | **136 passed** |
| `test_cap16_03_06_03_02a_production_integration` + `lifecycle_order`（import live_parking 的集成测试） | **32 passed** |
| **合计** | **218 passed / 0 failed / 0 skipped** |

R2 行为回归确认：`request_ok:false`→HARD、`kernel_execution_failed`→HARD、verifier SAFE_STOP→HARD、Alignment `stop_conditions` 配置不误检（impl02_r2 套件全过）、普通规划/拒绝不升级、持久化 HARD 后 resume exit 5（impl02_r2 main 级测试全过）——全部保持。

## 6. Safety

CARLA 启动/重启：**无**（服务数前后不变 5/2）。车辆运动：**无**。Kernel Session/Permit：**无**。`parking.move` 调用：**无**（测试经 stub carla import 纯函数路径）。Agent-Kernel 修改：**无**。CompletionGate 修改：**无**。安全阈值修改：**无**（`task_continuation.py`/`task_run_state.py` 零改动）。

## 7. Repository Integrity

| 项 | 前 | 后 |
|---|---|---|
| 主仓库 | `cap-learn-04-trajectory-to-skill @ 62864eb7…`，98 modified / 518 untracked | 同 HEAD；98 modified / 519 untracked（唯一新增 = impl03 测试文件；本报告另计） |
| Agent-Kernel | `main @ dcd1341d…` porcelain=0 | 同，零修改 |

## 8. Final Verdict

## **IMPLEMENTATION COMPLETE**

验收对照：A（生产数据传播——原始 `result["entry_result"]` 经生产 builder 以同一对象引用到达分类器，不依赖白名单/run_state，缺失时显式 fail-closed）✅；B（attempt2 与 run-05 经生产路径均 HARD_STOP 并持久化、resume 拒绝）✅；C（run-16 与普通规划失败不升级；Alignment 配置排除保持）✅；D（persist-before-raise 保持；无新 Session/Permit/motion）✅；E（测试真实经生产载荷构造路径——含真实 `_run_entry_restaging` 早退调用；数量精确：新增 8，合计 218 passed/0 failed）✅；F（仓库与安全保护全部满足）✅。

未混入范围外内容：`calibration_safety_stop` 残留问题未触碰；未修改 R2 已修复行为。所有验证为离线生产函数链测试，不构成真实 CARLA 执行。停止于此，等待用户决定独立验收与后续实验授权。
