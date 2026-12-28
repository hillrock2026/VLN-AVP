# CAP-REAL-PARKING-EXPERIMENT-05 — Independent Review 01

- Reviewer: DeepSeek
- Role: `READ_ONLY_INDEPENDENT_VERIFIER`
- Target: `CAP-REAL-PARKING-EXPERIMENT-05` (author: GLM-5.3)
- Date: 2026-12-28
- Mode: bounded production-evidence verification
- Review base: `69b469d` (unchanged; no source/config/artifact modified by this review)

---

## 1. Executive Verdict

### `ACCEPTED_WITH_NOTES`

本次“自然语言指令 → 动态发现车位 → Kernel 授权运动 → 最终 `PARKING_COMPLETED`”的真实性、授权链和完成判定成立：

- 4 段真实车辆运动（Approach 2.715 m + 1.462 m，Entry 4.187 m + 1.606 m）全部对应单次 Kernel host 请求、单次 permit、完整 handler 生命周期与 CARLA 实测终点；事务之间的位姿连续，无可解释的运动外位移。
- 动态目标 `target:2d3122ee64c5c61690ece8d8` 来自本次运行时场景发现，并非静态 profile；`dyn-8645f3a2` 可由 `sha1(target_id|snapshot_id)[:8]` 独立复算，Approach/Entry/Final 全链目标身份一致。
- 生产 planner 独立重跑得到同一 S 连接器 `S_R3.85_a10`（`LALAL_RL`，robust clearance **0.8582 m**，max origin-tracking steer **40.419°**）；`verify_dynamic_plan_dynamics` 复算一致。
- Entry 为真实零转向需求（曲率 0，required steer 0）的直线生产路线；86 个 high-command 样本来自本次 Approach 两笔事务，陈旧 session 被 freshness 排除。
- 最终位姿、30/30 verifier 与 `PARKING_COMPLETED` 由生产 `FinalParkingVerifier` + `ParkingCompletionGate` 离线重放复现：结果哈希 `976b3a94…` 与 `decision_id 0331c164…` 完全一致。
- `POSE_REFINEMENT` 确为 zero-phase / verification-only；计划内容哈希 `0df9ed1d…` 已由保存证据独立复算，`verify_refinement` 独立重放得到 `PARKING_POSE_READY`，并在真实 bbox 余量低 1 mm 时正确 fail-closed。

未发现 P0/P1。存在若干 P2（可追溯性、证据卫生、启发式阈值来源、guard floor 语义、近极限转向余量），均不推翻本次完成结论。单执行器、单场景结果仍**不是**生产安全认证。

---

## 2. 审查对象与证据路径

原始证据（只读）：

- `artifacts/cap-real-parking-experiment-05/{preflight.json, RUN_REPORT.md, bridge_record.json, joint_plan.json, path_validation_dyn-1e813b8a.json, scenario_dynamic_ahead.json, cli_live_run.log, cli_live_run_attempts_1_2.log}`
- `artifacts/cap-real-parking-experiment-05/discovery/`（snapshot `ab03-scene-20261228T020807Z-f62842127`）
- `artifacts/cap-real-parking-experiment-05/execution_live_01/`
  - `approach/{result.json, kernel_bridge_transactions.jsonl}`
  - `alignment/{result.json, kernel_bridge_transactions.live.jsonl, kernel_bridge_transactions.jsonl}`
  - `target_binding/`, `target_verification/attempt_0{1,2}/`, `post_alignment_reobservation/`
  - `entry/{result.json, entry_route.json, entry_verification.json, entry_candidate_binding.json, kernel_bridge_transactions.jsonl}`
  - `refinement/{result.json, refinement_route.json, refinement_authorization.json, refinement_verification.json, refinement_final.json}`
  - `final/{final_verification_inputs.json, final_verification_result.json, completion_gate_request.json, completion_gate_decision.json, session_final.json, task_state.json, artifact_chain.json}`

生产代码与 diff：`src/vln/carla/{dynamic_target_bridge.py, entry_terminal.py, north_w6_connector_search.py, target_profile_factories.py, joint_execution.py, target_approach.py, route_control.py, refinement_plan.py}`，`src/vln/carla/dynamic_connector_planning.py`、`dynamics_feasibility.py`（untracked，无 VCS 基线），`scripts/{carla_cap07b04_entry.py, carla_cap07b05_refine.py, carla_cap08c02_live_parking.py, carla_vln_navigate.py}`。`vln.parking.entry/refinement/completion` 未修改。

---

## 3. Verification A — 真实运动与 Kernel 授权

### A1. 逐段核对（request → authorization → execution → CARLA 实测）

| 阶段 | request_id | session | authorized | handler | 执行状态 | 位移 | 起点→终点（frame） |
|---|---|---|---|---|---|---|---|
| Approach coarse | `carla-02-r01-req-62893614-coarse` | `cap08c-02-s1-1798424100` | true | started/finished, terminated | `completed` / `executed`, `stop_verified=true` | **2.715066 m** | (-8.998,-21.500) 62893614 → (-6.2825,-21.5188) 62893776 |
| Approach fine | `carla-02-r01-req-62893776-terminal` | 同上 | true | 同上 | `completed`, stop verified | **1.462329 m** | (-6.2825,-21.5188) → (-4.8212,-21.4877) 62893935 |
| Entry s01 | `cap07b-04-s01-req-62894181` | 同上 | true | 同上 | `completed`, stop verified, `segment_end` | **4.186795 m** | (-4.8212,-21.4877) 62894181 → (-0.6349,-21.4233) 62894482 |
| Entry s02 | `cap07b-04-s02-req-62894487` | 同上 | true | 同上 | `completed`, stop verified, `slot_reached` | **1.605517 m** | (-0.6348,-21.4233) 62894487 → (0.9706,-21.4427) 62894674 |
| POSE_REFINEMENT | 无请求 | — | — | — | `kernel_executions=0`, `rounds=[]` | 0 | initial=final frame 62894695 |

- 4 段位移与报告 2.715/1.462/4.187/1.606 m 一致（INDEPENDENTLY_REPRODUCED）。
- 事务间位姿连续（Δ≤4×10⁻⁴ m），事务外无位置变化；Entry 完成后至 final frame 62894705 位姿不变。
- 全部记录 `command.reverse=false` / `control_state_readback.reverse=false`，Approach 进度单调、Entry `route_s` 单调；无倒车、无失败/取消事务。
- 最终位姿来自 live CARLA 读取（`carla_final_state.json` frame 62894705；verifier `final_transform.source = live CARLA transform`），非计划输出。

### A2. Kernel 边界与会话

- 4 段运动均为 Kernel host 发起的 `parking.move` 请求，绑定 bridge 预注册的单次 permit；bridge 设计上 `register_permit` 不产生运动，只有匹配的 host 请求到达 handler 才执行（`src/vln/carla/kernel_bridge.py`）。每个事务 `authorization cap07b-04` 记录 `IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> Runtime::Run -> registered parking.move invoker`。
- 事务 `authorization_verified=false` 是生产 v1（无签名 HMAC）路径的正常值，**不等于**未授权：授权证据是 host 请求 + 单次 permit 消费 + handler 生命周期 + stop verification + CARLA 实测 post-state；本实验未使用 HMAC，因此不存在伪造 HMAC 的问题。
- `session_closure`: `close_succeeded=true`, `state_after_close=DESTROYED`；`cleanup={settings_restored:true, leftover_vln_actors:0, destroy_errors:[]}`；`planner_bridge_stopped.returncode=0`。
- Agent-Kernel 未被本次实验修改：仓库内 `Agent-Kernel/` 无任何文件 mtime 晚于 2026-12-27 23:30（EXP-05 起点）；diff 内容为 2026-12-03 的既有未提交改动；`kernel_host` 来自 `cap18-03-08-43-r3a-build`，sha256 `cda0aaba…` 已记录。HEAD 仍为 `69b469d`。

状态：运动 SOURCE_CONFIRMED / INDEPENDENTLY_REPRODUCED；Kernel 边界 SOURCE_CONFIRMED（代码 + 事务 + 连续性）。

---

## 4. Verification B — 动态目标与占据证据

- 发现：`discovery/summary.json` 于 2026-12-28T02:08:07–02:14:24Z 对 live snapshot 做场景发现，175 candidates / 44 unique / 4 VALID；本目标 `target:2d3122ee64c5c61690ece8d8`（cand `L5.785:102:-2150:h0:l601x268`，中心 (1.020, -21.5)，6.006×2.68 m，occupancy `CLEAR_AT_TESTED_QUERY`）为 4 个 VALID 之一。
- 身份映射：`bay_id = sha1("target:2d3122ee64c5c61690ece8d8|ab03-scene-20261228T020807Z-f62842127")[:8] = 8645f3a2`（独立复算）。`bridge_record.json` → Approach `target_id/bay_id=dyn-8645f3a2` → Entry/Final `bay_id/slot_node_id=dyn-8645f3a2/dyn-8645f3a2_slot` 全程一致；`joint_plan.json` 的 `search_provenance.record_target_id=target:2d3122ee…`。
- 几何：bay polygon `[(-1.982828,-22.84) … (4.023172,-20.16)]`，中心 (1.020172,-21.5)，heading 0°，来自 discovery 场景几何；`bridge_record.semantic` 三面支撑（front/left 标线、right 物理结构、back open），非静态 bay profile。
- 占据证据：snapshot 同一 scene_id；occupancy captured **02:08:39.261860Z**，78/78 cells tested clear，unknown 0，coverage 覆盖目标 footprint（`[-15.99,3.61,-39.43,-15.83]`）；TTL 900 s。Entry 授权 02:20:24Z 时静态快照年龄 **705 s < 900 s**。
- 视觉复核：target_verification attempt01 两视图 SKIPPED（occluded 0.870 / 1.0），attempt02 两视图 `VALID_VACANT`（frame 62894014/62894039）；Alignment 后 post-alignment re-observation 于 frame 62894134/62894159 再次得到两视图 `VALID_VACANT`，Entry 02:20:24Z 授权。模型（Taichu）真实调用两次。
- 绑定：`binding.json` label `A` = `dyn-8645f3a2`（bay03/bay11/east11 不可见，未绑定）；`binding_preflight` PASS（8/8 visible，critical occlusion 0）。
- 无相邻车位/目标混淆证据：目标 footprint 与其它 VALID 目标（y=-16.5 等）分离；Entry/Final bay identity 均 `dyn-8645f3a2`。
- 动态注册隔离：`register_dynamic_profile`/`register_dynamic_descriptor` 对静态 ID 冲突 fail-closed；`ENTRY_ROUTE_BUILDERS/SELECTORS` 按动态 key 且 `not in` 才写入；静态 profile 未被替换。`entry_route` 的 process-local `replace` 只作用于本次动态 profile。

状态：SOURCE_CONFIRMED；身份哈希 INDEPENDENTLY_REPRODUCED。

---

## 5. Verification C/D — Connector、Entry 与 Steering 语义

### C. Connector

- 生产 planner 独立重跑（`plan_dynamic_joint_connector`，plan-time clock 02:14:59Z，同一 bridge/occupancy/snapshot）：`status=PLANNED`，24 个几何候选中 **2 个 DYNAMICS_FEASIBLE**（同一 S 的两个 endpoint `s±0.050`），选中 `dyn-8645f3a2_mouth_s-0.050_l+0.000`，`family=LALAL_RL`，`path_length=4.277797 m`，`max_required_steer=40.399255°`，`min_known_clearance=0.799746 m`，`min_boundary=0.291876 m`，`unknown_pose=0`。
- `verify_dynamic_plan_dynamics` 对 `joint_plan.json` 复算：`ok=true`，`DYNAMICS_FEASIBLE`，`robust_clearance=0.8582 m`，`max_required_steer=40.4193°`，blueprint/model digest 一致。**0.858 m 可独立复算。**
- 路径几何：L(+10°)-R(-20°)-L(+10°) r=3.85 + 1.59 m final straight；45 poses；需求 40.42° vs commandable 40.50°（余量 0.08°，P2）。粗/细切分：coarse 在 final straight 内 0.1 m 处（staging offset 1.49 m）停止，fine 以 0.5 m lead、live-station trim 接续；handoff `projected_s=2.7306`，无几何缺口。
- 实际跟踪：coarse cross-track max 0.258 m（预测 worst 0.286 m），终点 +1.418°/0.019 m；fine 终点 0.086 m/1.188°（≤0.1 m/1.5°）；Entry 最终 0.0572 m cross-track。
- `bbox_center_offset_m` 仍 UNKNOWN，但最终审计同时计算三种 footprint（actor 实测 bbox、bbox-center、config）；`bbox_vs_config_delta=0.000476 m < 0.01`，最小余量由 actor footprint 给出。未把 UNKNOWN 当 0 使用。

### D. Steering evidence

- 独立复算（生产 analyzer + `qualify_motion_phases`，now=02:18:08Z）：308 raw → 264 qualified（44 PARTIAL）→ **86 high-command**；`forward_left=48`、`forward_right=37`、**NEUTRAL=1**；p10=0.789556 → support **31.977°**；captured_at **02:16:04.813845Z**，session `cap08c-02-s1-1798424100`。
- 第 86 个样本解释：coarse 第一步（steer=0.900，从静止起步，测得 |Δyaw|≤0.01° → `yaw_direction=NEUTRAL`，ratio 0.0348）。它计入 pooled high-command（86）但不属于 LEFT/RIGHT（48+37=85）。剔除它后 support 31.98°→32.18°，结论不受影响。
- 跨 session 污染检查：entry 阶段的 union 输入包含陈旧 `alignment/kernel_bridge_transactions.jsonl`（session `…1798400141`, 19:36Z）。独立复算 union：两条陈旧 phase 被 `stale_phase` 全部排除（155+153），剩余恰为 fresh 264/86，**无跨 attempt 拼接**。
- 门槛未放宽：`closed_loop_evidence_from_analysis` 在 usable<200 或 high<50 时 fail-closed；50/200/20 均为生产默认值，`entry_reachability.py` 不在 EXP-05 diff 中。
- `NO_STEERING_DEMAND`：Entry 路线 `max_required_steer=0.0`、曲率 0、`required_left=required_right=0`；代码仅在两侧需求均为 0 时走 pooled sanity check（`directional_scope="NO_STEERING_DEMAND"`），任一非零需求会进入 per-direction gate。本 run 未把 pooled 扩展到一般 Entry。
- 方向性证据本身：left 48<50、right 37<50、各 1 maneuver<2，均 `INSUFFICIENT`；报告对此的限定描述准确。
- Reverse：`reverse_left/right` 状态 `UNKNOWN`（`reverse_steering_sign_unmeasured`）；4 段运动均非倒车（reverse=false + 进度单调）；refinement 零 motion。未见用 forward 证据推断 reverse。
- 实际执行转向：coarse max |steer|=0.900（命令上限），91 条 raw ≥0.6；fine max 0.166；Entry max ~0.19。近极限但未饱和越界，跟踪在预测包络内，0 collision。

---

## 6. Verification E/F — 最终位姿、Zero-Motion Refinement、CompletionGate

### E. 最终位姿（独立复算，live frame 62894705）

| 量 | 报告 | 独立复算 |
|---|---|---|
| position | (0.9706, -21.4427) | (0.9706019, -21.4427357) |
| heading error | -0.31° | -0.312876° |
| lateral / longitudinal | 0.057 / -0.050 m | 0.057264 / -0.049570 m |
| distance to center | 0.076 m | 0.075739 m |
| boundary clearance | 0.329 m | actor bbox **0.328572 m**；config **0.329082 m**（取较严 actor，显示 0.329） |
| obstacle clearance | 1.501 m | 1.501 m（footprint 边到最近静态点 (0.67,-19.0)） |
| footprint inside bay | true | true（actor/bbox-center/config 三种均 true） |

- Entry 使用本次动态 profile 注册的 straight sampled `entry_route`（`include_mouth_waypoint=False`，≤1 m 共线 spine，required steer 0）；静态 profile 未改。
- `terminal_box_for_bay(..., terminal_pose=profile.slot_pose)` 生成锚定窗口 `x[-0.979828,3.020172] y[-22.75,-20.25]`（bay03 同宽 4.0 m，墙侧 inset 未改），最终位姿在窗口内；terminal correction 未执行（`terminal_trajectory_audit.pose_count=0`）。
- 边界 0.329 m 的参考系是 bay polygon 的北侧标线（实际画线在 polygon 外 0.138 m，物理结构约 1.5 m 外）；数值保守但并非到物理墙的距离，报告“boundary clearance”表述需按此理解。

### F. Zero-motion refinement 与完成门

- 第 18 次（session `…1798422604`, bay `dyn-11c85871`）Entry 同样停在同一 pose，随后 `refinement did not reach PARKING_POSE_READY`（`cli_live_run.log`）。当前 run 的 `candidate_selection.current.accepted=false, reasons=["boundary_clearance"]` 且 `boundary_margin_policy.target_clearance_m=0.367`，与“用 0.367 m 改善目标替代绝对阈值”的根因描述一致。第 18 次细粒度 artifact 已被覆盖，此项为 PARTIALLY_VERIFIED。
- 第 19 次 zero-motion 路径：
  - `identity` 候选由生产 `_candidate` 以未修改的 `RefinementTolerances()` 评估（2.5° / 0.15 m / 0.1 m / 0.2 m），`accepted`；
  - plan `phases=[]`，`simulated_poses=[measured]`，`predicted_travel=0`，`kernel_executions=0`；
  - 内容哈希 `0df9ed1de4c8388e9a014195535c15eec80aef27fcfd1ee08573243ce14a9870` 已由 `plan_kind/current/target/tolerances/real_bbox/boundary_policy` **独立复算一致**；
  - `authorize_refinement` → `consume` → `verify_refinement`（绝对阈值 + real-bbox guard）→ `PARKING_POSE_READY`；独立重放 11/11 checks true，且把 real clearance 改为 0.327 m 时正确返回 `SAFE_STOP/real_boundary_clearance`。
- 30/30 verifier / gate：
  - `FinalParkingVerifier().verify(inputs)` 独立重放 → `FINAL_PARKING_VERIFIED`，30/30，`result_sha256=976b3a94aa07b333be20627d8d3569251cd4efe1b0238e015290c8b7489e2599`（与记录一致）；
  - `ParkingCompletionGate(tolerances).submit(...)` 独立重放 → `PARKING_COMPLETED`，30/30，`decision_id=0331c164519e067eb688d8609c86ab1ee78001751244e88ece48063c332e342e`（与记录一致）；
  - entry artifact hash `804814…`、pose-ready hash `a2cd4f…` 由 canonical JSON 复算一致；`entry_completion_id c76136…` 由链上字段独立复算一致。
  - 完成事件绑定：task `cap07b-06`、bay/slot `dyn-8645f3a2/…_slot`、vehicle 1440、session `cap08c-02-s1-1798424100`、stage chain ENTRY→POSEREFINEMENT→FINAL→COMPLETION 因果成立。
- 关键区分成立：Entry completed ≠ Pose ready ≠ Final verified ≠ `PARKING_COMPLETED`；仅 gate 设置 `PARKING_COMPLETED`（`FinalParkingResult.__post_init__` 强制 verifier `parking_completed=False`）。

---

## 7. Verification G — Attempt Ledger 与两项差异

### 7.1 `21 entries / 19 attempts`

程序化统计 `preflight.json.attempt_history`：**21 entries**，attempt 编号 1..19，其中 **13 与 19 各出现两次**：第一次是执行前记录的 “fresh cycle” plan note（`failure=null`），第二次是该 attempt 的结果。故 21 = 19 个编号 attempt + 2 条预执行记录。`19 attempts` 的编号断言自洽。

### 7.2 `86 = 48 + 37 + 1`

第 86 个 high-command 样本为 NEUTRAL-yaw（见 §5.D），不进入 LEFT/RIGHT 两桶。pooled 仍 QUALIFIED（264≥200、86≥50、support 31.98°≥20°）。

### 7.3 Attempt timeline（仅列真实发生的运动；证据来源：ledger + 保留日志）

| # | 运动（Kernel） | 结果 / 关键状态 |
|---|---|---|
| 1 | 无 | operator abort channel EOF |
| 2 | 无 | spawn z=6.7 碰撞 → z=6.6 |
| 3 | coarse 3.446 m | fine 收到全路径失败；trim 修复 |
| 4 | coarse 在路线上执行 | 动态目标无 Entry route 注册；session 关闭 |
| 5 | 无 | start mismatch（plan y=-21.6 vs bay midline -21.5） |
| 6 | straight approach | 无 high-command → 强制 calibration，全部候选越界；S family 引入 |
| 7 | S coarse 1.99 + fine 2.19 | 停在 -1.6°（>1.5°）；split 修复 |
| 8 | coarse 执行 | split 仍在弧中；fine 无法接续 |
| 9 | coarse 全 S | fine trim 无 lead，拒绝 |
| 10 | coarse 3.036 + fine 1.131 | approach 首次完成；calibration 43/50 |
| 11 | 无（离线复现） | 小 chord 的起始连接器退化 |
| 12 | coarse 2.715 + fine 1.462 | approach CONFIRMED / 86 样本；Entry selector fail-closed |
| 13 | approach 运动 | per-direction 200 样本门槛不可达；straight zero-demand 路线 |
| 14 | approach 运动 | `LIVE` 字面量 / terminal-box inset 缺陷 |
| 15 | approach 运动 | entry 证据误用旧 Dec-2 reference；union 修复 |
| 16 | approach 运动 | staging search 缺 suffix 点；collinear spine |
| 17 | approach 运动 | driver 固定路线仍为 mouth-waypoint 变体；straight `entry_route` |
| 18 | approach 2.715+1.462 + Entry 4.187+1.606 | refinement deadlock；SAFE_STOP |
| 19 | approach 2.715+1.462 + Entry 4.187+1.606 | zero-motion refine → FINAL_PARKING_VERIFIED → **PARKING_COMPLETED** |

- 最终成功来自 attempt 19（session `…1798424100`，request/frame `628…`，最后 bridge `127.0.0.1:37361`）；attempt 18（session `…1798422604`，request 627…，bay `dyn-11c85871`）的 Entry 证据完整保存于日志但细粒度 artifact 已被覆盖。
- 最终 attempt 的 Approach/Entry/Refinement/Final 全部为同一 session、同一 target/profile；陈旧 alignment 事务被 freshness 排除（独立复算）。

**Ledger 可追溯性问题（P2）**：保留的 `cli_live_run.log` 只有 10 个 bridge session（23 次执行）；首个 session 为 req `59676912` 的 3.558 m coarse（session `…1798395919`, bay `dyn-e82531bd`），无法与 ledger 中任何编号的位移完全对应（attempt 3 记为 3.446 m）；`cli_live_run_attempts_1_2.log` 记录的是 `dyn-1341b0af`、spawn 失败于 (-9.00,-21.60)，与 ledger 的 attempt 1/2 描述矛盾。结论：`19` 是编号数量，不是可从保留 artifact 独立重算的完整“真实车辆尝试”流水。

---

## 8. Verification H — 生产变更审查

- 变更进入生产链：`dynamic_target_bridge.standoff_m=2.803 m`（2.503+0.1+0.2）、staging reference/region、dynamic profile `entry_route`、`ENTRY_ROUTE_SELECTORS`、`terminal_box_for_bay(terminal_pose=)`、dynamic joint-only admission、S family + evidence-sufficiency admission。全部由 live 脚本实际调用。
- 无硬编码 target/final pose：`grep 0.9706|21.4427|4.7358|4.8212|8645f3a2|2d3122ee` 在 `src/`、`scripts/` 无命中；staging/entry/terminal 坐标均由 descriptor/profile/bay polygon 计算。
- 动态注册不覆盖静态 profile：见 §4；`register_dynamic_*` 对静态碰撞 fail-closed。
- 阈值：`vln.parking.entry/refinement/completion` 未改；`entry_reachability.py` 未改；`EntryTolerances`/`RefinementTolerances`/`FinalParkingTolerances` 默认值未改；terminal box 复用 bay03 的 4.0 m 宽度与 0.09 m 墙侧 inset。
- 无 broad-exception 掩盖：planner 的候选退化跳过有明确 reason/histogram；bridge 对 UNKNOWN/OCCUPIED/STALE occupancy fail-closed；未发现 UNKNOWN→CLEAR 路径。
- 行为泛化（P2）：`terminal_box_for_bay` 的 4.0 m 锚定窗口对所有“inset 放不下”的直线 bay 生效（含未来静态 bay），此前此类 bay 直接 ValueError；`standoff_m`/alignment region 对所有动态桥接目标生效。本次未影响静态 bay03/bay11，但属于生产语义放宽范围（不是阈值放宽）。
- 两个新模块 `dynamic_connector_planning.py`、`dynamics_feasibility.py` 为 untracked，缺少 VCS 基线，无法用 diff 区分 EXP-04 与 EXP-05 的具体增量；只能审查当前内容与运行行为。

---

## 9. 独立复算结果汇总

| 结论 | 状态 | 说明 |
|---|---|---|
| 4 段运动距离/端点/连续性 | INDEPENDENTLY_REPRODUCED | 事务 pre/post + 相邻事务接续 |
| Kernel 授权/执行映射 | SOURCE_CONFIRMED | host 请求、permit、handler、stop verification；v1 无 HMAC |
| Session 清理 | SOURCE_CONFIRMED | DESTROYED、leftover=0、settings_restored |
| 目标→bay 身份哈希 | INDEPENDENTLY_REPRODUCED | sha1(target_id\|snapshot)[:8] |
| Occupancy freshness/身份 | INDEPENDENTLY_REPRODUCED | 02:08:39Z → Entry 02:20:24Z = 705 s < 900 s |
| Connector 选择/几何 | INDEPENDENTLY_REPRODUCED | 生产 planner 重跑；2 feasible；LALAL_RL |
| robust clearance 0.8582 | INDEPENDENTLY_REPRODUCED | `verify_dynamic_plan_dynamics` |
| 86/264/48/37/1、31.98° | INDEPENDENTLY_REPRODUCED | 生产 analyzer + phase qualification |
| 陈旧 session 排除 | INDEPENDENTLY_REPRODUCED | union 分析 stale_phase 155+153 排除 |
| Entry zero-demand 语义 | SOURCE_CONFIRMED | 路线 required steer 0 + 代码分支审查 |
| 最终位姿/余量 | INDEPENDENTLY_REPRODUCED | 0.32857/0.075739/0.057264/-0.049570/-0.312876° |
| 30/30 verifier + gate | INDEPENDENTLY_REPRODUCED | 同 result_sha256、同 decision_id |
| zero-motion plan hash | INDEPENDENTLY_REPRODUCED | 0df9ed1d… |
| zero-motion verify | INDEPENDENTLY_REPRODUCED | PARKING_POSE_READY；0.327 m fail-closed |
| 21 entries / 19 attempts | PARTIALLY_VERIFIED | 计数与重复项已解释；完整运动流水不可重建 |
| Attempt 18 根因 | PARTIALLY_VERIFIED | ledger+log 一致；细粒度 artifact 已覆盖 |
| Agent-Kernel 未改 | SOURCE_CONFIRMED | mtime + 既有 diff；无内容级 diff 基线 |
| 审批 abort 通道 | SOURCE_CONFIRMED | 启动 armed，未触发；终态 listener 线程仍 alive |

---

## 10. Findings

### P0 — 无

### P1 — 无

### P2（非阻断，按建议优先级）

1. **Attempt ledger 非机器可重建 / `preflight.json` 为拼接文档**
   - `preflight.json` 名为 preflight、时间戳 23:39，但包含完整的 attempt 19 结果；其顶层 `evidence`（snapshot 18:19Z）、`go_table` 值（min_known 1.2529、steering 0.0）与最终 attempt 的 fresh snapshot（02:08Z）及最终 S 计划（min_known 0.7997、max steer 40.4°）不一致；`plan_family` 仍写 r=4.50/robust 0.774。保留日志中的 3.558 m session 无对应编号；`cli_live_run_attempts_1_2.log` 与实际 attempt 1/2 矛盾。
   - 影响：不影响 attempt 19 的成功判定，但削弱“所有尝试均有记录”的可审计性。建议为 EXP-06 引入 per-attempt 目录 + 不可变 ledger（attempt_id/timestamp/session/request ids/motion/summary），preflight 冻结不再改写。

2. **Live 证据目录混杂陈旧 artifact**
   - `execution_live_01/alignment/kernel_bridge_transactions.jsonl` 是 19:36Z 旧 session；`alignment/steering_calibration.json`、`entry/entry_staging_suggestion.json` 为早期 attempt 残留；`target_binding/`、`target_verification/attempt_0*/` 中累积 18 个历史 frame 的 raw/overlay PNG。
   - 本次未造成污染（freshness 排除；JSON 引用特定 frame/hash），但人工审查易误读。建议按 attempt 分目录并从 live 目录移除过期文件。

3. **动态 bay 身份是 snapshot 作用域，跨 attempt 不稳定**
   - `bay_id=sha1(target_id|snapshot_id)[:8]`；attempt 18=`dyn-11c85871`，attempt 19=`dyn-8645f3a2`，同一物理车位每次重发现都会换 ID。单次链内一致；跨 run 对比/回归追踪需额外映射。

4. **Zero-motion 的 “real-bbox guard floor” 是相对一致性检查，不是独立绝对物理下限**
   - `minimum_clearance = current configured clearance`，`guard_floor = min(minimum, real) - 0.001`；在本 run 中 `real=0.329 → floor=0.328`，通过余量 0.57 mm。它在“真实 bbox 比配置差 >1 mm”时才有意义，不能替代绝对边界门。本次真正的绝对检查是 `RefinementTolerances.target_boundary_clearance_m=0.1` 与最终 verifier 的 `0.05`（real bbox）；两者均以 0.329 m 大幅通过（物理障碍 1.501 m）。结论不变，但报告措辞应明确 guard floor 的“无回归”语义。

5. **Planner 的 steering-evidence admission 将 24 个几何候选压到 2 个，并选择近极限转向**
   - `0.45 m/arc` ramp discount 是单次测量（attempt 10）标定；15 个候选因 predicted 0<50 被剔除，最终 S 的 origin-tracking 需求 40.419° 对 commandable 40.50° 仅余 0.08°。本 run 实际跟踪在预测包络内（coarse cross max 0.258 m）且 0 碰撞，但这是 EXP-06 的主要风险：不同 spawn/target 可能出现“几何可行但证据预测不可行”的 NO_GEOMETRIC_CANDIDATE，或迫使更极端的 S。
   - 建议 EXP-06：更换场景时先离线跑 planner，记录候选/拒绝 histogram；考虑增加独立校准机动或在其它阶段获得方向性证据，避免把 S 作为唯一证据来源。

6. **Collision / obstacle 证据范围有限（部分已在 gate limitations 声明）**
   - 最终 verifier/gate 的 collision sensor 仅覆盖 Entry+Final（frame 62894176 起）；Approach 由另一 sensor（`vln_collision_demo02`）覆盖（per-step collision_count=0），但不被 gate 消费。
   - Obstacle 证据为历史静态 29 点 + 2 个 live ray 点，不是完整 live occupancy model；Entry/Refine corridor 审计使用历史 probe，planning obstacle table 才是本次 occupancy 派生。
   - 静态 occupancy 的 TTL 只在 bridge/plan 时检查；本 run Entry 授权时已 705 s（余量 195 s）。更长链路上若静态快照过期，Entry 目前依赖视觉 re-observation 而非重查静态 occupancy。

7. **Pooled steering evidence 含 1 个 NEUTRAL high-command 样本**
   - 见 §5.D / §7.2；不影响 50/200 门槛与 p10 结论，但 pooled 计数语义应在报告中写明（86 = 85 方向性 + 1 NEUTRAL），避免读者误以为 48+37 应等于 86。

8. **Kernel 事务 `authorization_verified=false` 需明确定义**
   - 生产 v1 无签名 HMAC；该字段 false 属正常，不应被读者理解为“未授权”或“绕过 Kernel”。建议在报告中固定表述：授权证据 = host `Submit` + single-use permit + handler lifecycle + stop verification + CARLA post-state。

9. **Operator abort listener 终态不完整**
   - `operator_abort_listener_final` 仍 `thread_alive=true, fifo_fd_closed=false`，channel snapshot 已 `available=false`；未触发 abort。属进程退出生命周期细节，建议清理时 join/close。

---

## 11. 对 EXP-06 的直接建议

1. **直接以 EXP-05 为基线进入 EXP-06，不重跑 EXP-05**。保持同一生产链，仅改变场景条件（起点、动态目标、接近方向/可用空间）。
2. **每次 run 冻结独立 evidence 根目录**：`preflight` 只写一次；attempt 证据不覆盖；在 run 结尾生成机器可读 `attempt_ledger.json`（attempt/timestamp/session/request ids/motion/outcome）。
3. **预先接受 “证据驱动 planner” 的风险**：若新场景下 24→0 候选（predicted<50），先记录 `NO_GEOMETRIC_CANDIDATE`，不要把阈值降到 50 以下；可考虑独立 calibration 或方向性证据采集作为替代路径。
4. **保持 `NO_STEERING_DEMAND` 的严格语义**：任何非零左右需求必须走 directional gate；不要把 pooled 结论推广到一般 Entry。
5. **明确 real-bbox guard floor 的定位**：保留无回归检查，但不要把它当绝对安全下限；完成判定继续以 verifier 的 0.05 m（real bbox）与 0.2 m obstacle 为准。
6. **保留近极限转向的专项检查**：若新场景仍需 >40° demand，先离线检查 tracking prediction 与实测余量；必要时拒绝该候选，而不是接受更低证据门槛。
7. **跨 attempt 身份映射**：在 EXP-06 报告中显式记录 `target_id`、`snapshot_id`、`bay_id` 三元组，避免把不同 snapshot 的 `dyn-*` 当成同一物理车位。
8. **Collision 覆盖**：把 Approach collision sensor 的证据纳入 final 报告或 gate 的输入摘要（至少作为附注），避免“zero collisions”只靠 Entry 段证据。

---

## 12. 明确区分与非声明

- **事实**：上述距离、坐标、时间戳、哈希、帧号、session、事务字段均来自实际读取的文件/事务记录。
- **原始证据**：见 §2。
- **独立复算**：生产 planner、`verify_dynamic_plan_dynamics`、steering analyzer、`verify_refinement`、`FinalParkingVerifier`、`ParkingCompletionGate`、plan/artifact/verifier/entry-completion 哈希均为本次离线执行，未写回任何原始工件。
- **假设**：默认解析器/时间/模型注册表与生产代码一致（python3.10 + repo `src`）；refinement 重放使用记录的 `now=2026-12-28T02:20:31.9Z`（生产即时验证窗口内）。
- **未验证**：
  - attempt 1–11 的完整逐次运动历史（artifact 被覆盖，只有 ledger 叙事与部分日志）；
  - attempt 18 的 refine 细粒度 artifact（已覆盖；根因由当前 run 的 0.367 m effective tolerance + 日志佐证）；
  - Agent-Kernel 的内容级“未被修改”仅由 mtime 与既有 diff 支持，缺少独立基线 diff；
  - CARLA/Taichu 是否重启、服务端日志（未启动服务，未读取）；
  - 其他场景/车辆的泛化；本结论仅针对这一次 CARLA 任务完成，不是生产安全认证。

---

*本报告只新增本文件，未修改任何源代码、配置、测试、原始运行工件或既有报告；未启动 CARLA/Taichu/Kernel，未创建 Session/Permit/HMAC，未执行任何车辆运动，未 commit/push。*
