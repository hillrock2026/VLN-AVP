# CAP-18.03-08-34 GLM-5.3 预执行独立评审报告
## 首次受控真实 Restaging 执行准备（read-only 定向评审）

- 评审执行（UTC+8）：2026-12-15
- 评审者：GLM-5.3（CAP-31/32 独立评审同一评审者）
- 性质：只读定向评审。未启动车辆运动、未创建 Session/Permit/HMAC、未调用 `parking.move`、未修改源码、未改变 CARLA 场景。

---

## 1. 结论速览

| 判定项 | 结果 |
|---|---|
| **READY_FOR_FIRST_CONTROLLED_RESTAGING** | **CONDITIONAL**（附 4 项运行协议条件，见 §2） |
| REAL_EGO_SELF_HIT_RISK | **FAIL-SAFE_DIRECTION，LOW(safety)/MEDIUM(availability)；行为 NOT_VERIFIED** |
| DYNAMIC_SAFETY_EXECUTION_COVERAGE | **PARTIAL**（reposition 主运动腿逐 tick 覆盖；corrective Alignment 与有界 restage 恢复环未覆盖） |
| STOP_LIFECYCLE_CONFIDENCE | **OFFLINE_HIGH / REAL_MOTION_NOT_VERIFIED** |
| POST_RESTAGING_ENTRY_REPLAN | **机制完备；真实 endpoint 重建已有证据；reobservation 真实完成 NOT_VERIFIED** |

P0/P1/P2：**无**。P3：4 项（§7）。无阻断项，故不要求任何强制修复；仅提出运行协议层面的最小建议。

**证据分层声明**：本报告严格区分——(A) 代码与离线证据（CAP-31/32 评审 + 本轮源码追踪）；(B) 真实 CARLA **静态观测**（CAP-33，50+4 轮，actors=0，无 tick/无运动）；(C) 真实车辆运动证据（cap-18-03-08-06-02 run-22/23、cap-18-03-08-25 run-01 等 2026-12-11/13 的真实管线运行——**注意：这些运行先于 CAP-31/32，动态检查未在其中激活，它们证明 reposition 驱动器机制，不证明动态检查在运动中的行为**）。

---

## 2. READY_FOR_FIRST_CONTROLLED_RESTAGING = CONDITIONAL

**具备的必要条件**（各层证据）：

1. **RPC 时延与 deadline 裕度（真实静态观测）**：本评审从 `artifacts/cap-18-03-08-33/round_01..50.json` 独立重算 3900 个 RPC 时延——min 0.0463 / P50 0.0973 / P95 0.1825 / P99 0.2576 / max 2.7425 ms，与报告一致；50/50 轮 CLEAR、78/78 观测完成、`timed_out=false`。每 tick 探测耗时 P50≈10 ms、max 29 ms。推算整个 reposition 段（10 phase × ~26 tick × 78 RPC）新增墙钟约 0.3–0.9 分钟，远小于 `REPOSITION_WALL_CLOCK_LIMIT_S = 300`（carla_cap07b03_align.py:240）。**保留**：该测量来自空闲、frame 冻结（frame=0）、无 actor 的世界；加载场景下的时延未验证。
2. **真实命中解析与静态障碍 fail-closed（真实静态观测）**：`LabelledPoint` 解析 400 命中 0 错误、最大离线偏差 1.12e-6 m；补充观测中朝真实静态表面前进 → **BLOCKED**（78 RPC，min_hit 0.3542 m，40 项 violation），反向 → CLEAR——真实 fail-closed 行为已被真实地图几何触发过。
3. **reposition 运动机制（真实运动证据）**：run-23 真实驱动 10.835 m、10/10 phase 全部 `phase_endpoint` 成功、无碰撞无安全停；endpoint 误差 0.1807–0.3482 m / 0.85–1.82°（见 §6）。
4. **停止与生命周期链（代码+离线）**：CAP-31/32 评审已逐行验证非 CLEAR → 不 apply → `brake_to_stop` → `stop_verified` 如实记录 → 非 recoverable → 无下一 permit → `safety_stop`/SAFE_STOP 分类；CAP-24（HEAD 62864eb）关闭了 Host 超时与未验证停车的 bridge 生命周期。CAP-32 精度修正后 54 项测试复跑通过。
5. **Kernel 唯一授权（代码）**：全部运动仍只经 `execute_reposition_plan` / `_run_round_via_kernel` 的 `bridge.register_permit` + `host_client.send` 单次许可；CAP-33 观测脚本为纯只读 adapter（grep 确认无 tick/spawn/control/Kernel）；无新提交、无新控制通道。

**CONDITIONAL 的 4 项运行协议条件（非代码修复）**：

1. **首 tick 即自命中探针**：动态检查位于任何 `apply_control` 之前——首轮第一个 reposition tick 就是 ego 自命中的首次真实暴露点。协议应规定：tick-1 BLOCKED 且命中点距 ray origin < ~0.1 m（clearance≈0 特征）= 自命中签名 → SAFE_STOP 终止，不得盲目重试。
2. **真实停车验证采样**：本轮必须完整捕获首个动态安全停止（若发生）的 `stop_verified`、post-state 速度、handler 终态与 bridge transaction，作为 REAL_MOTION 停车效果的首份证据。
3. **覆盖边界写进验收标准**：corrective Alignment 轮与有界 restage 恢复环不在逐 tick 动态观测内（§4），运行报告需明确标注该窗口的既有保护（每轮 preflight 静态安全检查、planned admission、collision sensor、route deviation、wall-clock、预算闸门）。
4. **时延监控**：在真实加载场景下记录每 tick 探测墙钟与 deadline 剩余，验证 CAP-33 静态测量的外推有效性。

---

## 3. REAL_EGO_SELF_HIT_RISK

**性质：安全方向 fail-safe，可用性方向的中等风险；真实行为 NOT_VERIFIED。**

- **代码事实**：动态检查对命中**无任何 actor/label 过滤**（生产 `session.ray_hit` 返回最近命中；evaluator 只读 location，`LabelledPoint.label`/`has_actor` 未使用）。任何自命中将给出 clearance≈0 → `swept_footprint_clearance_violation` → **BLOCKED**。不存在自命中导致误 CLEAR 的路径。
- **几何事实（离线复算，CAP-32 评审数据）**：ray origin 距真实 charger hull（半宽 0.9405）最小 **1.04 cm**（角部对角方向）、侧面/前后 1.95–2.0 cm；z 层 0.34/0.79/1.24 m（地面以上，真实数据推算）正处车体/顶盖带。PhysX 射线起点在 hull 外 1–2 cm，理论上不应命中自身；但碰撞网格近似、悬挂形变等残余因素使其实际行为无法离线证明。
- **真实静态观测（CAP-33）**：场景无 ego actor（actors=0，生成被禁止），最小命中距离 2.7859 m，0 起点近距命中——**不能外推**到有 ego 的情形（报告已如实标注）。
- **触发后果**：任一 tick 自命中 → 该 tick BLOCKED → 不 apply、安全停 → reposition 失败、SAFE_STOP。**不会产生不安全运动**；代价是该轮 restage 失败。若自命中仅在某些航向发生（如角部射线随 yaw 扫过 hull），表现为间歇性 BLOCKED → 同样安全停。
- **结论**：LOW safety / MEDIUM availability；以"首 tick 探针 + 不盲目重试"的协议条件处置，无需代码修复。

---

## 4. DYNAMIC_SAFETY_EXECUTION_COVERAGE = PARTIAL

对真实 Entry Restaging（`_run_entry_restaging` → `_execute_wide_reposition_recovery`，carla_cap08c02_live_parking.py:1666）的全部运动路径逐条追踪：

| 运动路径 | 驱动器 | 逐 tick 动态检查 |
|---|---|---|
| reposition 机动（:4668 `execute_reposition_plan`，真实运行为 10.8 m/10 phase 主运动量） | `_drive_reposition_phase` | **覆盖**（78 RPC/tick） |
| 横向修正（:4874 `_run_lateral_correction`） | `_drive_reposition_phase` | **覆盖** |
| post-reposition corrective Alignment（:4944 `_run_post_reposition_alignment` → `run_restage_phase_loop` → `_run_round_via_kernel`） | `_drive_alignment_phase`（:904 `make_alignment_handler`） | **未覆盖**（每轮 preflight 静态安全检查 + 每 tick 静态 obstacle/boundary 检查 + collision sensor + route deviation + 预算闸门） |
| 有界 restage 恢复环（main :5100+ `plan_restage` → `_execute_restage_phase` → `_run_round_via_kernel`） | `_drive_alignment_phase` | **未覆盖**（同上保护） |
| Entry 执行 | cap07b04 Entry 驱动器 | Restaging 范围外（Entry 自带每 tick `nav01b.safety_check`） |

真实数据证明未覆盖窗口**运营上真实存在**：run-23 的最终失败正是 `post_reposition_alignment_failed:phase_execution_invalid`——corrective Alignment 实际执行且可能失败。该边界自 CAP-31 起已被两轮评审披露；本轮按"不为 P3 扩大改造"约束不要求补齐，但首次受控运行的验收标准必须如实记录（§2 条件 3）。

---

## 5. STOP_LIFECYCLE_CONFIDENCE = OFFLINE_HIGH / REAL_MOTION_NOT_VERIFIED

- **代码+离线（HIGH 置信）**：非 CLEAR 在 `apply_control` 前截停（:2817，CAP-31 评审逐行验证，CAP-32 未改动该集成）；`brake_to_stop`（既有实现，内部判停 0.2 m/s）后 post-state 独立判停（0.05 m/s）；`stop_verified` 如实上报（不伪造静止）；`recoverable` 分类对 `safety_stop` 全路径排除；executor `execution.safety_stop → _failure("path_acquisition_safety_stop:...")`，无下一 phase permit；`_execute_restage_phase` 对 `execution.safety_stop` 返回 `recovery_execution_safety_stop`；`_run_entry_restaging` 归类 SAFE_STOP；bridge unresolved 守卫（:4692-4701 finally 中 set_handler 被拒则记录不绕行）+ CAP-24 生命周期闭合。
- **真实运动（NOT_VERIFIED）**：制动真实减速/静止效果、0.2 vs 0.05 m/s 双阈值的实际表现、handler/Host/Bridge 真实终态——无任何动态检查激活下的真实运动数据。首次受控运行按 §2 条件 2 采集。
- 附带分类问题（P3-4，§7）：安全停原因经 `restaging_failure_class` 默认落入 "STAGING" 类（status 仍为 SAFE_STOP，无自动重试路径，影响限于遥测分类学准确性）。

---

## 6. POST_RESTAGING_ENTRY_REPLAN

机制链（代码追踪）+ 真实证据状态：

1. **执行中 replan（真实 endpoint）**：`execute_reposition_plan(replan=_replan_from_measured_pose, max_replans=2, total_budget_m=15+6m)`（:4668-4690）——从真实测量位姿重搜 staging、联合预算约束、planned admission 前置校验。真实运动证据：run-22/23 各执行 10 phase 全部成功（replan 未触发但机制在同代代码中）。
2. **endpoint 误差实测（真实运动）**：run-23 0.3482 m / 0.8455°；cap-18-03-08-25 run-01 0.1807 m / 1.8228°。0.348 m 已贴近 0.35 m hand-off 边界——`goal_moved > 1 mm / 0.5°` 时目标自动重定位到真实 endpoint（:4718-4789 `_relocated_alignment_target`）。
3. **生产 Entry 路线从真实 endpoint 重建（真实运动证据 ✓）**：run-23 `entry_feasibility.json` 在真实 post-reposition endpoint 上 `ok=True`（route 10.1063 m、required_steer/steer_margin/terminal_footprint_inside_bay 全记录）——"Restaging 后按真实 endpoint 重建并验证生产 Entry 起点"在真实 CARLA 中已被证明可行。
4. **fresh reobservation（代码完备 / 真实完成 NOT_VERIFIED）**：`_run_restaging_reobservation`（live_parking:1423）→ Kernel 授权两视验证 + frame 新鲜度（`post_alignment_reobservation_reasons` 对齐 alignment_final_frame）+ `authorize_entry`。run-23 在此之前失败（无 reobservation 目录），故真实完成无证据——本轮运行若到达该阶段即为首份证据。
5. **联合预算（真实执行证据 ✓）**：run-23 以 `budget_distance_overrun:6.0020>6.0000`（2 mm）拒绝了接近完成的恢复——预算按当前值严格执行到毫米级（CAP-28/30 前置 admission 之后仍保留执行期硬检查）。2 mm 超限终结近成功运行属真实鲁棒性数据点（P3-3）。
6. **staging 选择鲁棒性**：CAP-29 离线回放 `ROBUST_EXECUTABLE`（offline_only/no_motion 标记如实）；真实运行中 staging search 产出 105 个候选位姿评估（cap-18-03-08-27 run-01）。

---

## 7. Findings

**P0/P1/P2：无。**

- **P3-1 自命中行为未验证（fail-safe 方向）**：§3。最小处置 = §2 条件 1，无需代码改动。
- **P3-2 动态检查未覆盖 corrective Alignment / restage 恢复环**：§4，CAP-31 起已披露的边界；本轮运行按 §2 条件 3 记录。若未来要求全生命周期逐 tick 观测，需单独扩展并评审（不属本轮最小修复）。
- **P3-3 预算毫米级硬失败（真实数据点）**：run-23 因 2 mm 超限（6.0020>6.0000）在接近完成时失败。当前代码 admission 前置已有 CAP-28/30 改进，但执行期硬检查仍无实用容差。建议仅作记录；若首次受控运行再现该模式，再评估是否引入小容差（政策决定，非本轮强制）。
- **P3-4 安全停分类学**：`restaging_failure_class`（src/vln/parking/entry_restaging.py:174-221）对 `path_acquisition_safety_stop:` 前缀无分支 → 落默认 "STAGING"；status 仍为 SAFE_STOP、无自动重试，影响限于失败分类遥测。最小修复（可选，一行分支）不构成本轮阻断项。

---

## 8. 证据来源清单

- **代码/离线**：`carla_cap07b03_align.py`（编排与驱动器逐行追踪：:947/:1192/:3154/:4668/:4874/:4944/:5100+）、`carla_cap08c02_live_parking.py`（:1423/:1581/:1666/:1752）、`src/vln/parking/entry_restaging.py`、`src/vln/carla/reposition_safety.py`（精度修正后复核：0.94 族注释，54 项测试复跑通过）、CAP-31/32 两轮独立评审结论。
- **真实静态观测**：`artifacts/cap-18-03-08-33/`（50 轮逐轮复核 50/50 CLEAR、3900 RPC 时延独立重算一致、补充 4 轮 BLOCKED/CLEAR、actors=0、world before/after 不变、只读 adapter grep 核实）。
- **真实运动（先于 CAP-31/32，动态检查未激活）**：`artifacts/cap-18-03-08-06-02/run-22|23-live-pipeline/`、`artifacts/cap-18-03-08-25/runs/run-01/`（10/10 phase、endpoint 误差、entry_feasibility ok:True、预算超限失败）。
- **规划鲁棒性（离线）**：`artifacts/cap-18-03-08-29/run01_production_selection.json`（ROBUST_EXECUTABLE）。

评审到此结束；未提出强制修复，未扩展到全面架构审计。
