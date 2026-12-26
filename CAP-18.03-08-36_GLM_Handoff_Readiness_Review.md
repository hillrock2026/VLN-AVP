# CAP-18.03-08-36 GLM-5.3 独立只读评审
## CAP-35 首次受控 Restaging→Entry 交接就绪度

- 评审执行（UTC+8）：2026-12-15
- 评审者：GLM-5.3（CAP-31/32/34 三轮独立评审同一评审者）
- 性质：证据评审，非实施任务，**不构成任何真实车辆运动授权**。CAP-35 未执行真实车辆运动，本评审不声称其改动经真实运动验证。

---

## 1. Verdict

**CONDITIONAL_READY**

裁决依据：run-23 的三个已证失败根因（预算毫米级硬拒绝、失败后 stale pose 交接、corrective Alignment 动态安全缺位）均已在代码层正确修复并以生产函数测试锁定（16/16 通过；287 项相关回归通过）；Kernel 授权链、全部阈值、Agent-Kernel 未动。但**自命中真实行为、动态实体交会、真实运动中的动态检查、真实停车效果、加载场景时延**均 NOT_VERIFIED——这些只能由首次受控运行本身闭合，故为 CONDITIONAL 而非 READY。无 P0/P1/P2，无阻断项。

---

## 2. P0/P1/P2/P3 Findings

**P0/P1/P2：无。**

- **P3-1 `_measure` 异常传播不一致**：`_execute_wide_reposition_recovery` 的 post-reposition alignment 失败路径（carla_cap07b03_align.py:5108）调用 `_measure` 无 try/except——CARLA 状态读失败会以异常传播出 restaging 阶段（此时车辆已安全停、无后续 permit，无运动安全后果）；同函数的 execution 失败路径（:4809）有 try/except 兜底。两条路径处理不一致，属健壮性而非安全性问题。
- **P3-2 自命中在环内不可诊断区分**：`cast_ray` 不返回 actor id（CAP-33 实测 `has_actor=false`、label=NONE），`session.ray_hit` 只回传 location——自命中与"接触障碍物"在环内同为 clearance≈0 → BLOCKED，不可实时区分。这是**正确的 fail-closed 立场**（不应在无 actor 级证据时忽略 ego 命中）；`dynamic_safety_stop` 记录含完整 ray_observations（origin+hit 坐标），事后可按"命中≈origin"签名诊断。首次运行协议必须包含该事后分析步骤。
- **P3-3 死代码 `_run_entry_recovery`（carla_cap07b03_align.py:5190）**：全仓库零调用者；其失败路径仍返回 stale `current_state`（:5337-5346/:5380-5396 未重测）。非生产路径，无安全后果；建议未来清理或对齐，本轮不要求。
- **P3-4 alignment `controller_exception` 早退路径**（:941-968）返回的 `travelled_m` 不含制动距离且 `stopped=False`——该路径本身已是硬失败（validate 拒绝 → STOP），欠计不远行。信息性记录。

---

## 3. Original Root Cause Verification — **确认 CAP-35 的解释**

从 run-23 原始工件独立重建（全部数字自原始 records 重算，非转抄）：

| 量 | 独立重算值 | 与 CAP-35 声明 |
|---|---|---|
| lateral correction 消耗 | result.json budget 链：6.002−1.2405=**4.7615**（剩余 1.2385） | 一致 |
| corrective REVERSE_ALIGN 计划 | result.json rounds[4].plan：`length_m=max_distance_m=1.2385`（把剩余预算全部用作单相上限） | 一致 |
| 控制 tick 实际路径长 | 206 条 records 逐段求和 = **1.2405 m**（曲线路径 segment-sum；endpoint 位移 pre→末记录仅 1.23488 m——两者之差即路径弯曲） | 一致（+2.0 mm 超计划） |
| 制动滑行 | 末记录 (-3.3258,-13.8690) → post (-3.3260,-13.8634) = **0.0056 m**（旧口径未计入） | 一致 |
| moved_m | pre→post 位移 = **1.24046** | 一致 |
| 最终累计 | result.json rounds[4].budget_after：`distance_used_m=6.002` | 一致 |
| 拒绝条件 | restage_lifecycle.py:391-399 `budget_after.distance_used_m > max+1e-9` → `budget_distance_overrun:6.0020>6.0000` | 一致 |

**根因定性确认**：该 phase `phase_success=true`、`stopped=true`、0 collision、transaction `completed`——**是已完成且安全的 phase 被预算执行期硬检查以 2 mm 之差文字拒绝**，不是更早的控制/反馈/生命周期失败。附加发现：以新口径（travelled 含制动）重放同工况为 6.0076——**单靠记账口径改变不会使 run-23 通过**；使其可行的是 settle reserve（`ALIGNMENT_BUDGET_SETTLE_M=0.02`，alignment_route.py:65/:887/:1324，两处 planner 均先扣 2 cm 再定 max_distance）+ 记账诚实化的组合。CAP-35 测试 `test_run23_budget_overrun_is_reproduced_and_planner_reserves_settle` 用生产 `validate_phase_execution` 复现拒绝、并用生产 `plan_alignment_restage_round` 验证同预算下计划满足 reserve 且 admission 无违例——重算逻辑成立。

---

## 4. CAP-35 Implementation Verification

改动范围（WP1 实测）：分支 `cap-learn-04-trajectory-to-skill`，HEAD 62864eb 未变；CAP-35 窗口（21:00–21:03）触碰 `carla_cap07b03_align.py`、3 个 CAP-16 测试 fixture、新增 `test_cap18_03_08_35_restaging_entry_handoff.py`（16 项）与工件报告；跟踪修改文件 30→32（+2 即上述 fixture）。Agent-Kernel/runtime_host mtime 未变；服务在位（CARLA PID 16644:2000、Taichu PID 17261:8100、Kernel:20000）。

**(a) `_drive_alignment_phase` 动态安全**（:714-791）：
- 位置：`alignment_phase_command` 的 `command.done` 判定（:695-697，无运动即 break）之后、`ego.apply_control`（:820）之前——与 reposition 驱动同构。
- 仅 CLEAR 继续；BLOCKED/UNKNOWN/ERROR/异常 → `safety_stop=True`、`stop_reason=dynamic_safety_*`、`dynamic_safety_stop` 记录（含 `command_not_applied`）、break——**当前 tick 不提交**（:761-791）。
- 实验 steer 覆盖时 sweep 用实际 applied_steer（:722-727）——细节正确。
- 覆盖全部生产调用方：`make_alignment_handler`（:904→:1035）供 `_run_round_via_kernel`（post-reposition alignment）与 live :3605/:4697；align main :5832（Alignment 正式阶段）。结合 reposition 驱动（CAP-31/32），**两个生产驱动器现在都有逐 tick 动态检查**——CAP-34 指出的覆盖缺口在代码层闭合。
- 停车与验证独立：制动循环（:970-987）brake=1、逐 tick 位移累计 `braking_distance`、`stopped = post.speed < 0.03` 来自独立 `_state` 读，不依赖 probe verdict；`phase_success` 要求 terminal reason 且非 safety_stop。
- 停车验证失败无下一 Permit：`validate_phase_execution` `phase_not_stopped` → `decide_phase_continuation` STOP（restage_lifecycle.py:322-323/:417+；测试 :827 以真实 `run_restage_phase_loop` 验证仅 1 次 permit）。
- 遥测记录 verdict 与是否提交：正常 record 含 `dynamic_safety` summary（:858），stop record 含完整 metadata + `command_not_applied` ✓。

**(b) 记账**：alignment 制动循环新增 `control_travelled_m`/`braking_distance_m`、`travelled_m = control+braking`（:971-1004）；reposition 驱动在 `brake_to_stop` 后以 `post − last_position`（:3136-3144，last_position 追踪至最后控制 tick :3017）补计制动并新增同名字段（:3271-3273）。预算端 `budget.record_round(travelled_m or moved_m)`（restage_lifecycle:706）——制动距离进入预算口径，无遗漏、无重复计（每 phase travelled 从 0 起，moved_m 仅作 fallback）。

**(c) 失败 endpoint 交接**：:5101-5130 失败后 `_measure()` 重测并返回实测 `measurement/state/samples`，`record.post_reposition_alignment.actual_after_failure` 落档——run-23 的 stale pose 问题在该生产路径修复（stale `final_state` 曾偏离实测 1.4 m）。生产 reobservation 前还有第二次 `_measure`（live:1793-1797，图像采集推进帧后重读）。

**(d) 阈值与授权**：`stop_distance_m=1.0`、`obstacle_clearance_m=0.20`、`probe_timeout_s=1.0`、`max_observation_age_s=1.5`、`max_total_distance_m=6.0`、`ALIGNMENT_BUDGET_SETTLE_M=0.02` 全部未放宽（CAP-31 阈值测试在回归集中通过）；Agent-Kernel/permit/HMAC 零改动；全部运动仍只经 Kernel 单次许可。

---

## 5. Independent Numerical Recalculation

- **预算/制动**：见 §3 表。
- **settle reserve 充分性（新口径下）**：done 判定在 tick 前 → 最后一个 driving tick 超计划 ≤ 1 tick 位移；alignment 速度上限 reverse 0.15/forward 0.12 m/s，run-23 实测瞬时 0.1627 m/s → 单 tick ≤ 8.2 mm；实测制动滑行 5.6 mm。最坏 charge ≈ plan + 13.8 mm ≤ (remaining−20 mm)+13.8 mm = **remaining−6.2 mm < remaining** ✓——0.02 m reserve 在实测控制器行为下充分（约 6 mm 裕度）。极端超限的后果是 `budget_distance_overrun` → phase 拒绝 → STOP（fail-closed，不 unsafe）。
- **测试复跑（独立执行）**：CAP-35 16/16；fixtures+安全/生命周期回归 195；lifecycle/staging/budget 76——共 **287 项全部通过**。

---

## 6. Safety and Lifecycle Gaps

1. **自命中（首要遗留）**：几何上 ray origin 距真实 hull 最小 1.04 cm（CAP-32 复算），行为 NOT_VERIFIED；离线测试以"命中=origin"伪造自命中验证 BLOCKED-不提交（test :760）——证明 fail-closed 路径，不证明真实 PhysX 行为。环内不可区分自命中/接触障碍（P3-2），事后证据链已具备。
2. **真实运动中的动态检查**：零真实数据。CAP-33 静态测量（78 RPC P50 10 ms/max 29 ms、deadline 裕度 ≥971 ms）来自无 actor 冻结世界，外推到加载场景未验证。
3. **真实停车效果**：0.03/0.05 m/s 双阈值、制动滑行的真实表现无新证据；停车验证链离线完备。
4. **动态实体交会**：NOT_VERIFIED（场景 actors=0）。
5. **reobservation→Entry 全链**：九项代码级验证全部成立（fresh acquisition、frame 严格晚于 restaging 终帧、target identity、occupancy/geometry 重验证、provenance/freshness、endpoint 重测、measured-pose 路线重建、start compatibility、诊断可行性不得授权 Entry——live:5150-5152 明确注释 diagnostic-only）；但**无任何真实运行到达过 reobservation 阶段**（run-23 在 recovery 处早停，无 reobservation 目录）——代码路径存在 ≠ 真实执行证明。

---

## 7. Real Execution Preconditions

首次受控运行前必须成立：

1. 明确执行授权，经 Agent-Kernel 唯一许可路径（与历次评审一致，无旁路）。
2. **首 tick 自命中探针协议**：首个动态检查先于任何控制提交即为自命中暴露点；tick-1 BLOCKED 且命中≈origin（<0.1 m）= 自命中签名 → SAFE_STOP，保留 `dynamic_safety_stop` 全量观测做事后诊断，不盲目重试、不忽略 ego 命中。
3. 完整采集：每 tick pose/speed/steer、probe verdict、78 RPC 时延与 deadline 剩余、`control_travelled_m`/`braking_distance_m`/`travelled_m`、`stop_verified`、handler/Host/Bridge 终态、失败/成功 endpoint 的 `_measure` 值、reobservation frame 门、`final_entry_gate`。
4. 加载场景下预算口径验证：若再现 `budget_distance_overrun`，按实测数据评估（不放宽阈值）。
5. CAP-16 两个长时 planner 测试（`06_02_alignment_lateral` 超 120 s）在资源允许时补全回归。

---

## 8. Minimal Required Corrections

无 P0/P1/P2 → **无强制修正**。可选最小改进（不阻断、本轮不要求实施）：P3-1 的 :5108 `_measure` 加与 :4809 一致的 try/except 兜底；P3-3 死代码 `_run_entry_recovery` 清理或对齐。

---

## 结论（回答中心问题）

**CAP-35 修的是真实根因，不是只让离线测试通过**：run-23 的拒绝字符串、6.0020 累计、5.6 mm 制动滑行、1.2385 全额上限规划均在原始工件中独立复现，且修复（settle reserve + 制动记账 + `_measure` 交接 + alignment 驱动逐 tick 动态检查）都有指向生产函数的测试锁定。但"安全且可执行"的最后一环——有 ego、有运动、有加载世界的真实行为——只能由首次受控运行提供；本轮以 CONDITIONAL_READY 与 §7 条件交接。本评审不授权任何真实车辆运动。
