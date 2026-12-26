# M1-VLN-AVP-CAP-12-01-03-REVIEW
# Execute Selected Entry-Feasible Approach Endpoint — 独立只读评审

- 评审对象：`docs/M1-VLN-AVP-CAP-12-01-03-RESULT.md` 及其声称的实现、测试与真实 CARLA 证据（`docs/evidence/vln-avp-cap-12-01-03/`，重点 r3）
- 评审性质：**只读独立评审**。未修改任何文件；未执行 reset/clean/stash/checkout/commit/push；未启动/停止 CARLA、Taichu、Kernel 服务；未触碰 sibling clone `Agent-Kernel`；未修改 `pyproject.toml`
- 评审方法：实际读取全部相关源码（新模块 + 两脚本集成 + bridge/monitor）；从源码独立追踪完整数据链；对 r3 原始证据（plan/result/verification/check/bridge transactions/trace）逐项解析；对终点误差与 Entry 需求做独立复算；实际重跑专项与全量测试
- 评审日期：2026-11-06（UTC）

---

## 1. 最终裁决

**Endpoint Execution 子任务：PASS**（有充分真实 CARLA 证据）
**CAP-12-01-03 整体：PARTIAL**（Endpoint Execution 全链通过；下游 Target Verification 拒绝导致 Alignment/Entry 未执行，无本实现的 End-to-End 完成证据）

理由：CAP-12-01-02 评审指出的核心缺口（"选中端点未接入执行"）在本次**已被源码与真实运行双重证实闭合**——选中的 Entry-feasible 端点成为 `parking.move` 的完整授权目标（x/y/yaw），真实车辆经 Kernel 授权到达该位姿（0.0446 m / 1.234°，均在 0.10 m / 1.5° 内），Post-Approach 门控以真实终态复验通过（Entry 需求 40.121°、margin +4.879°）。同一会话随后被**既有** Target Verification 阶段的 occupancy 拒绝阻断（`target_occupied:attempt02_02_view_d`，view_b/c 模型请求失败），Alignment/Entry/Refinement/Verifier/Gate 未执行。按任务给定的裁决定义（"Endpoint Execution 有充分证据通过，但整个任务的下游执行没有完成"），整体为 PARTIAL；报告自我声明与之一致，无夸大。

---

## 2. 评审范围与环境保护确认

| 项 | 核实 |
|---|---|
| Branch/HEAD | `cap-07b-06-final-parking` @ `74036d0c1fdbff...`（与前序评审一致，未移动）✅ |
| 未做 git 写操作 | ✅ 评审期间只读 |
| `Agent-Kernel/`、`pyproject.toml` 未被本任务修改 | ✅ 其 M 状态自本系列评审开始前即存在（用户预存） |
| 预存未提交改动的保护 | ✅ `carla_vln_navigate.py`、`carla_cap08c02_live_parking.py`、`route_control.py` 在本任务前均已携带未提交改动（route_control.py 在 CAP-12-01-02 评审时的 git status 中已为 M）；本任务叠加的改动经定位后单独评审，未错误归因 |
| 报告变更表外的新增文件 | `scripts/carla_cap08c02_demo.py`（10/31）、`scripts/run_carla_vln_navigate.sh`（10/25）、`tests/vln/test_carla_route_control.py`（10/26）均**早于**本任务（本任务文件日期 11/06），属用户预存未跟踪文件；报告未将其列入变更表**正确**，test_carla_route_control 仅作回归组运行 |

---

## 3. Endpoint 完整数据链核查（P0 §3）

从源码逐环节追踪（文件:行号），全部闭合：

1. **plan 生成**：`plan_approach_endpoint`（CAP-12-01-02 evaluator）→ `approach/approach_endpoint_plan.json`（live_parking:2365-2371 写入后即传路径）。
2. **加载**：`--approach-endpoint-plan` → `load_approach_endpoint_plan`（navigate:4422-4427；模块 :233-281）。**status≠'selected' → NO_FEASIBLE_ENDPOINT；endpoint 无 yaw_rad/yaw_deg → ROUTE_PLANNING_FAILED "refusing a position-only target"**——位置-only 目标被拒绝，yaw 为必需字段 ✅。文件为本次运行 approach_dir 内刚写入的 plan，无读旧 plan/覆盖路径。
3. **加载时防御**：goal 节点必须是停车入泊节点；端点距节点 >1.5 m → ENDPOINT_UNREACHABLE（navigate:4428-4444，与 plan_approach_terminal 内部检查构成双重防御）。
4. **terminal 路由构造**：`plan_approach_terminal`（模块 :284-438）：lead-in = 目标 − forward×1.5 m（沿目标航向的直线）；join 横向 >0.5 m 或投影到路径起点 → ENDPOINT_UNREACHABLE；末点=端点（post_init 1e-6 强校验）；**末段 bearing 与 yaw 失配 >1e-6 rad → ROUTE_PLANNING_FAILED**（:408-413）。
5. **同一路由用于两条路径**：`_approach_terminal_plan` 助手（navigate:2595-2638）在 `_execute_segment_via_kernel`（:3726，precheck/Intent 侧）与 `_drive_segment`（:3084，Kernel 回调执行侧）被**同参数调用**——授权侧与执行侧的路由/目标不可能分叉 ✅；执行侧 `route_points = list(terminal.route_points)`（:3111-3112）**替换**执行路由（非仅预检）✅。
6. **GoalSpec**：endpoint x/y/heading_rad + 0.10 m/1.5°（navigate:4495-4508）；legacy 分支不变（:4517-4526）。
7. **AgentIntent**：`terminal is not None → heading = target_heading`（:3874-3878）→ `Target(x=target_x, y=target_y, heading=endpoint.yaw)`（:3888-3891）——**完整 x/y/yaw 进入授权目标** ✅。
8. **bridge permit**：`register_permit(target=intent.target.to_object())`（:3894-3905）；`_exact_target` 强制 target 恰为 {x,y,heading}（kernel_bridge.py:92-99）；`_consume_permit` 单次弹出 + intent_id 匹配 + **`_targets_equal` 逐浮点相等**（x/y/heading），不匹配在控制器回调前拒绝（:286-296）✅。
9. **Kernel 授权与相关性**：`_validate_kernel_correlation`（navigate:3556-3658）：request_id/host_kind/ok/completed/output_version/action/intent_id 逐项 + **`output.target == intent.target.to_object()`（:3602）** + bridge 事务 authorized/handler 双完成/状态 completed + 双侧车辆状态 1e-9 一致 ✅。
10. **真实执行**：registered `parking.move` invoker → `_drive_segment`（含 per-tick throttle/steer 记录，无 teleport/直接控制路径）；r3 证据 records 为真实控制序列。

**w7/S4 terminal 路由独立核实**（证据 `approach/result.json` rounds[0].execution.route_points）：
```
[-4.2,-11.7] → [-3.9,-14.0] → [-4.0000005,-15.69] → [-4.0,-17.19]
```
lead_in = (-4.0,-17.19) − (cos(−π/2),sin(−π/2))×1.5 = **(-4.0,-15.69)** ✅（独立复算）；末段 bearing = atan2(-1.5, +4.9e-7) = **-90.000°**（与 yaw 差 3.5e-7 rad < 1e-6 校验阈）✅；路由长度 5.5124 m，prefix 保留 w7→w8，park_entry 仅作 `target_node_id` 身份节点不出现在位姿目标中 ✅。

### 3.1 裁决
| 项 | 裁决 |
|---|---|
| Endpoint 数据完整性（x/y/yaw 同源、yaw 必需、单位/归一化、无旧 plan、无 park_entry 回退） | **PASS** |
| 执行目标一致性（evaluator→loaded→terminal→GoalSpec→Intent→Arbiter→permit→invoker→CARLA 路由） | **PASS** |
| Route 真实可执行性（区域内、lead-in 合理、suffix 连续、末段 bearing=yaw、被执行器采用） | **PASS** |

---

## 4. Terminal Arrival 位置/航向联合验收（P0 §4）

`SegmentMonitor` 改动（route_control.py diff，逐行核实）：

- **单位/含义一致**：`goal_heading_rad`/`heading_tolerance_rad`/`yaw_rad` 全程 rad，诊断输出 deg ✅。
- **配置 heading 时位置不能单独成功**：`distance < arrival_radius AND (heading None OR |wrap(yaw−goal)| ≤ tol+1e-9)`（:554-563）——合取语义 ✅；配置 heading 而 update 未传 yaw_rad → **抛错**（:536-543）✅。
- **角度环绕**：`wrap_angle`（正确处理 ±180°）✅。
- **三层验收区分**（任务要求不得混淆）：
  1. 控制器停止触发：monitor `arrival_radius = max(0.02, 0.10×0.5) = 0.05 m` + heading 1.5°（navigate:3136-3146）；
  2. GoalSpec 最终验收：0.10 m / 1.5°（:4495-4508）；
  3. **制动后真实状态终验**：`_brake_and_state`（best-effort 制动后**真实读态**）→ `terminal_pose_errors`/`terminal_pose_reached`，成功 = normal_stop ∧ reached ∧ stopped 三合取（navigate:3492-3530）✅。
- **terminal 段独立严格半径**：0.05 m，不受 legacy `ARRIVAL_RADIUS_M=0.75`（:241，非 terminal 分支仍用 0.75）影响 ✅。
- **速度参数**：terminal cap 0.50 m/s（`APPROACH_TERMINAL_SPEED_CAP_MPS`）、slowdown 1.5 m/0.15 m/s（:3392-3398，legacy 为 2.5/1.2）、停止起动助力 `PARKING_LAUNCH_THROTTLE=0.40`（:3400-3412，r2 教训的修复）✅——全部与代码一致。
- **legacy 兼容**：不传 heading → goal_heading_rad=None → 原成功条件不变（测试 10 直接覆盖）✅。
- **terminal failure 断路**：`terminal_failure_code` → round `terminal_failed=True` + `break`，注释明示"不续模型轮、不回退 park_entry"（navigate:5969-6001）；live_parking 侧 `terminal_pose_reached=false` 或 Entry 不可行 → APPROACH safe_stop + raise，Alignment/Entry 不可达（live:2462-2517）✅。

**裁决：PASS**

---

## 5. 真实 CARLA 证据及独立复算（P0 §5，r3）

### 5.1 Pre-Approach plan
`approach_endpoint_plan.json`：status=selected，选中 `staging_s0.550_l+0.000` **(-4.0,-17.19,-90.000°)**，预测 Entry 40.121°/margin 4.879°。navigate `meta.approach_terminal.selected_endpoint` 与之**逐字段同一**（含 source）——计划文件与实际运行使用同一端点 ✅。

### 5.2 执行目标与 Kernel 授权
- GoalSpec（证据）：`x=-4.0, y=-17.19, heading_rad=-1.570796, 0.1 m/1.5°` ✅。
- AgentIntent/Kernel 目标（证据 `rounds[0].execution.kernel.target` 及 context request/observation 六处）：`{x:-4.0, y:-17.19, heading:-1.570796}` 全部一致 ✅。
- bridge 事务 1 条：authorized=true、handler_started/finished=true、status=completed、vehicle stopped=true ✅。**注**：事务 JSON 未记录 target 字段（运行时强制由 `_consume_permit` 的逐浮点相等匹配完成，mismatch 会在回调前拒绝且 authorized=false）——据此项判 PASS，持久化证据缺口记 P3-1。
- 无 teleport/绕过路径：per-tick throttle/brake/steer 记录 + output execution_mode=carla + 单一 parking.move 授权（trace kernel caps：session 类 + planner.plan×3 + **parking.move×1**）✅。

### 5.3 实际最终位姿与独立复算
证据 post_state（真实 CARLA 读态）：`(-3.985, -17.148, -91.234°, speed 0.0)`，moved 5.450202932 m。

独立复算：
- 位置误差 = √((−3.985+4.0)² + (−17.148+17.19)²) = √(0.015² + 0.042²) = **0.04460 m** ≤ 0.10 ✅（与证据 0.0446 一致）
- 航向误差 = wrap(−91.234° − (−90°)) = **−1.234°**，|−1.234| ≤ 1.5 ✅（与证据一致）
- 分解：lateral 0.015 m / longitudinal −0.042 m（车停于端点北侧 4.2 cm，符合停止语义）✅

terminal_pose_reached=true、segment_success=true、stop_reason=success、task_status=goal_reached ✅——最终状态来自 CARLA 实际观测（post_state 含 snapshot_frame/sim_timestamp），非计划值。

### 5.4 与 CAP-12-01-02 对比
场景可比性：r3 与 0102 的 `scenario_id`（S4_w7_short_aisle）、`scenario_config_hash`（aa6099…）、`start_node`（w7）**完全相同** ✅。

| | 0102 | 012-01-03 r3 |
|---|---|---|
| 命令目标 | park_entry（执行桥输出 target {x:-4.0,y:-17.74}） | 选中端点（{x:-4.0,y:-17.19,heading:-1.5708}） |
| 最终位姿 | (-3.882,-17.181,-89.089°) | (-3.985,-17.148,-91.234°) |
| lateral error | 0.118 m（可行锥外） | 0.015 m（锥内） |
| Entry demand | 56.887°（拒） | 40.121°（margin +4.879°） |

证据完全支持该对比——同一场景同一 spawn 下，把执行目标换成选中端点后，车辆真实落入 Entry-feasible 锥内。这是 CAP-12-01-02 评审所指最小功能缺口的**直接闭合证据**。

---

## 6. Post-Approach Entry Feasibility（P0 §6）

- `approach_endpoint_verification.json`（live:2427-2429 由 `_compare_selected_endpoint(plan, final_state)` 生成）：selected/commanded/actual 三列 + 误差 + `terminal_pose_reached: true`——**actual 来自真实 final_state**（approach_run result，非预测）✅。
- `approach_endpoint_check.json`（live:2430-2441 由 `evaluate_approach_endpoint(endpoint_from_pose(真实 x/y/yaw))` 生成）：`entry_start_pose = (-3.985,-17.148,-91.234°)` = **真实终态**，非预_approach 端点 ✅；alignment=ALREADY_ALIGNED（预测，未执行 Alignment——报告如实区分）；Entry 需求 40.121°、route 8.1238 m、obstacle 0.858 m（guard 0.20）、boundary 0.15 m、audit ok=true。
- **独立复算**（本地以生产 evaluator + 生产障碍点评估真实位姿）：ok=True、ALREADY_ALIGNED、40.121°/+4.879°、route 8.1238 m——**与证据逐字段一致** ✅；约束（steer limit 45°、WHEELBASE 3.0、footprint、护栏）均为生产 gate 同源（CAP-12-01-02 评审已验证该 evaluator 与生产 Entry 审计的等价性，本次 r3 又以真实位姿复现）。
- 无静默降级/异常 fallback：评估异常（KeyError/TypeError/ValueError）→ 失败路径（live:2442-2447）；`terminal_pose_reached=false` → 终止（live:2462-2475）；Entry 不可行 → TERMINAL_ENTRY_FEASIBILITY_FAILED（live:2476-2484）✅。

**裁决：PASS**（ALREADY_ALIGNED 仅作为门控预测正确使用，未被当作 Alignment 已执行）

---

## 7. 失败分类与安全停止核查（P1 §7）

- 六个失败码全部真实存在于 `TerminalFailureCode`（模块 :79-96）并贯通三层：模块 → navigate（terminal_failure_code 字段 + round 断路 :5969-6001 + 启动期 ApproachTerminalError :7192）→ live_parking（映射入 stage_results/顶层）。
- **真实触发实证**：r2 运行以 `TERMINAL_POSE_NOT_REACHED` 失败（"final CARLA pose does not satisfy the selected endpoint (position_error=5.4916 m…)"，因起动油门不足 moved 0.0）——失败码不是死代码；r1 以 path_origin_s 越界失败（其修复 = navigate:3783-3790 对 terminal 路由过滤 path-origin 预检射线）。两次失败证据均保留（§5.5 表核实）。
- 无可行端点 → 拒绝执行（loader NO_FEASIBLE_ENDPOINT + 测试 5）；位置达/航向不达 → TERMINAL_HEADING_NOT_REACHED（测试 8 分类验证）；terminal 失败 → break + safe_stop + raise，不可能续轮或回退 park_entry（源码 :6001 注释 + r2 实证未回退）。
- Session：r3 `close_reason=SAFETY_STOP, close_succeeded=true`，cleanup 零残留——按既有生命周期正常结束 ✅。

**裁决：PASS**

---

## 8. 测试结果（P1 §8）

实跑复现（全部精确一致）：
- `test_approach_endpoint_execution.py`：**11 passed**（0.30 s）
- 三组专项（+feasibility+route_control）：**51 passed**（0.64 s）
- 全量 `tests/vln`：**1879 passed / 13 skipped / 2 failed**（16.3 s）；2 失败仍为 `test_image_input`/`test_server_client` 的 images/ 数量断言（12 vs 4）——本系列历次评审已确认其为预存问题，与本次改动无关 ✅。

质量评估：
- 数据链覆盖：evaluator plan → JSON → load → terminal 目标位姿/末段 bearing（测试 1/2/3 用**生产** w7 路由与生产 planner，无 mock）✅。
- heading 门：monitor 层面测（位置-only 到达不触发成功，测试 9）而非仅角度函数；legacy 兼容（测试 10）✅。
- no-fallback：no_feasible 拒绝（测试 5）；yaw 缺失拒绝（测试 4）；off-route/超距 UNREACHABLE（测试 6/7）✅。
- 位置/航向失败独立分类（测试 8/11）✅。
- 局限（P3-3）：AgentIntent 构造、permit 匹配、`_validate_kernel_correlation` 等**脚本级 Kernel/bridge 环节无单元测试**——该链条的真实性由 r3 运行证据承担（本评审 §3/§5 已核），单元层缺口如实记 P3。

**裁决：PASS**

---

## 9. Target Verification 阻断归因（§9，只归因）

- **时序**：stage_revisions = TARGET_BINDING running → APPROACH running → TARGET_VERIFICATION running → TARGET_VERIFICATION safe_stop——TV 发生在 Endpoint Execution 与 Post-Approach gate **之后** ✅。
- **归因**：`target_verification/result.json`：attempt1 view_a `vacant`（request_ok=true）+ view_b `request_ok=false`（model_text 空）→ UNVERIFIED；attempt2 view_c `request_ok=false` + view_d `occupied`（model_text "A: 占用…Selected: A"）→ **REJECTED `target_occupied:attempt02_02_view_d`** ✅ 原始证据存在。
- **阻断而非 Endpoint 失败**：APPROACH 无 safe_stop（正常移交）；alignment/entry/refinement/final 目录全空；r3 顶层错误 "live target verification failed"；会话无残留授权（parking.move 全程恰 1 次，即 endpoint 段）、无未结束运动（speed 0.0、stopped）、Session SAFETY_STOP/DESTROYED/零残留 ✅。归因为下游既有验证阶段的模型 occupancy 假阳性 + 两个视角请求失败——**CONFIRMED**，且不影响 Endpoint Execution 子任务的独立通过。
- 未评审 occupancy 算法/未设计融合策略/未提出门控修改（遵守边界）。

**裁决：CONFIRMED**

---

## 10. 关键报告主张逐项结论

| 评审项 | 判断 | 关键依据 |
|---|---|---|
| Endpoint plan 加载 | **PASS** | loader yaw 必需/status 检查/无回退（模块:233-281）；r3 计划=运行同一端点 |
| 完整 x/y/yaw 目标传递 | **PASS** | GoalSpec(:4495-4508)/Intent(:3874-3891)/路由末点=端点 |
| AgentIntent 与 Kernel 授权目标一致 | **PASS** | kernel.target 六处一致；`_validate_kernel_correlation` output==intent（:3602） |
| Bridge permit 与实际执行目标一致 | **PASS** | `_consume_permit` 逐浮点目标相等（bridge:286-296）+ authorized=true；持久化缺口记 P3-1 |
| Terminal route 构造及执行 | **PASS** | 4 点路由/lead_in (-4.0,-15.69)/末段 -90.000°；执行侧替换路由；两路径同助手 |
| 位置与航向联合验收 | **PASS** | monitor 合取 + GoalSpec 0.10/1.5° + 制动后真实态三合取；legacy 兼容 |
| 真实 CARLA endpoint 到达 | **PASS** | moved 5.450；(-3.985,-17.148,-91.234°)；独立复算 0.0446 m/-1.234° 达标 |
| Post-Approach 真实状态复核 | **PASS** | verification JSON 用真实 final_state；selected/commanded/actual 三列 |
| Entry feasibility 真实位姿验证 | **PASS** | check 以真实终态为 Entry 起点；本地复算 40.121/+4.879/8.1238 全同 |
| 失败分类及 no-fallback | **PASS** | 六码贯通；r2 真实触发；断路+无回退+SAFE_STOP |
| 专项测试 | **PASS** | 11/51/1879-13-2 精确复现；生产绑定无 mock |
| Target Verification 阻断归因 | **CONFIRMED** | 阶段顺序/REJECTED 理由/view 原始记录/无残留授权 |

---

## 11. Findings

**P0：None。**（Endpoint 真实进入执行链、授权与执行目标一致、真实到达、安全链未被绕过——四项 FAILED 条件均不成立）

**P1：None。**

**P2：None。**

**P3（非阻塞备注）：**

1. **P3-1 bridge 事务证据不含 permit target**：`kernel_bridge_transactions.jsonl` 记录无 target 字段，permit-目标相等的运行时强制（`_consume_permit`）无法从持久化证据独立复核，只能由 authorized=true + 相关性校验器间接佐证。建议后续在事务记录中加入 permit target（证据完整性，非功能缺陷）。
2. **P3-2 route_control.py 携带预存改动**：该文件在本任务前已有未提交修改（CAP-12-01-02 评审时即为 M），本任务 diff 与预存内容（如 STOP_INTERMEDIATE_LOCALIZATION 等）混在同一工作树 diff 中；报告"+51 行 SegmentMonitor"描述准确但读者无法从 git diff 单独切分。归属已由本评审澄清。
3. **P3-3 Kernel/bridge 链无单元测试**：AgentIntent/permit/相关性校验为脚本级代码，专项测试未覆盖；本次由真实运行证据弥补。后续若重构需补脚本级测试。
4. **P3-4 单次成功样本**：endpoint 到达仅 w7/S4 r3 一次真实运行（另两次为保留的失败尝试）；不推广为多场景能力或生产保证（报告 §7.4 亦如此声明）。

---

## 12. 最终结论

1. **CAP-12-01-02 遗留的最小功能缺口（选中端点接入执行）已闭合并经真实 CARLA 验证**：同一场景同一 spawn 下，命令目标从 park_entry（lateral 0.118 m、Entry 56.887° 拒绝）变为选中端点（lateral 0.015 m、Entry 40.121° 通过），改进真实可测。
2. **Endpoint Execution 子任务 PASS**：数据链、授权一致性、联合验收、真实到达、真实状态 Entry 复核五项全部有源码+原始证据+独立复算三重支持。
3. **整体 PARTIAL**：下游既有 Target Verification 的 occupancy 拒绝（view_d 假阳性 + view_b/c 请求失败）阻断了 Alignment/Entry，本实现无 End-to-End 完成证据；ALREADY_ALIGNED 是门控预测而非 Alignment 执行；无 PARKING_COMPLETED 声明（报告诚实）。
4. 评审边界遵守：未评审/未设计 Target Verification、occupancy 融合、CAP-10B 或后续阶段；单执行器实验结果不构成生产安全认证。

**本次评审到 CAP-12-01-03 为止。**
