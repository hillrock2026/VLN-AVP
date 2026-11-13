# M1-VLN-AVP-CAP-12-03-03-03-PREP-01-REVIEW

## 1. 最终裁决

**`ACCEPTED_WITH_NOTES`**

接受 PREP-01 的 `READY_FOR_USER_AUTHORIZATION`：可以据此向用户申请一次完整真实 CARLA RUN 授权。本次评审用当前生产函数离线复算了预检的全部关键数值（endpoint 候选/选择、start connector 几何与运动学、Entry 横向窗口、历史 pose restage），逐项与报告一致，并确认 connector 已进入真实生产执行链。Notes 为三处非阻断性记录（见第 5 节），不影响申请授权的依据。

该裁决仅代表**可以申请授权**，不代表已授权，不代表真实 Approach / Binding / Entry / 完整泊车通过。

---

## 2. 评审范围与只读声明

**只读：是。** 本次评审未修改任何现有文件（唯一写入为本评审报告自身）、未执行任何 Git 写操作、未触碰 sibling clone `Agent-Kernel`、未连接或控制 CARLA、未启动/停止任何服务、未创建 Session、未调用任何车辆运动接口、未改变任何安全阈值或容差。

实际查看/执行：

| 类别 | 内容 |
|---|---|
| Git（只读） | `git branch --show-current`（`cap-07b-06-final-parking`）、`git rev-parse HEAD`（`74036d0c1fdbff5224d4ccabf538b5c47fffe0c7`）、`git status --short`（596 项）、`git diff --stat`（39 files, +9365/−618）——与报告 §3.1 一致 |
| 配置 | `configs/cap12_w7_yaw90_scenario.json`、`configs/cap12_02_01_recovery_s4.json`（逐字段 diff） |
| 生产代码 | `src/vln/carla/parking_scenarios.py`、`approach_feasibility.py`、`approach_endpoint_execution.py`、`alignment_scene.py`、`underground_carpark_parking.py`、`parking_verdict.py`、`src/vln/parking/entry_recovery.py`、`alignment.py`、`scripts/carla_cap08c02_live_parking.py`、`scripts/carla_vln_navigate.py` |
| 历史 evidence | `docs/evidence/vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/`（target_binding 全套 + approach + result）、`docs/evidence/vln-avp-cap-12-02-01/S6_w7_yaw90_r1/`（approach/result.json）、`docs/evidence/carla-07a/geometry_probe.json`（29 个生产探针点） |
| 离线复算 | 用生产函数 `ParkingScenario.from_path`（hash）、`plan_approach_endpoint`、`generate_approach_endpoints`、`evaluate_approach_endpoint`、`_entry_audit`、`plan_approach_terminal`、`plan_restage`、`measure_alignment` 重算全部报告数值；独立实现 footprint-矩形到 bay11 Charger 的扫掠距离复算 |
| 离线测试 | `python3 -m pytest tests/vln/test_approach_terminal_start_connector.py`（纯几何，无 CARLA 连接）→ **15 passed** |

---

## 3. 关键证据核对表

| 核查项 | PREP 报告结论 | 独立核查结果 | 状态 | 证据位置 |
|---|---|---|---|---|
| 配置与 hash | raw `2b2326af…`、生产 `8c66052f…`；spawn `(-4.2,-11.7,6.7)` yaw `-90°`；bay03/park_slot；bay11；无 override/memory 字段 | `sha256sum` 复算 raw 一致；`ParkingScenario.from_path(...).config_hash` 复算生产 hash 一致（生产 hash 为规范化 JSON 哈希，与 raw 文件哈希不同源，报告未混淆）；配置字段逐项一致；与 w7 基线 diff 仅 `scenario_id/description/yaw` 两字段 | VERIFIED | `configs/cap12_w7_yaw90_scenario.json`、`parking_scenarios.py:199-201` |
| endpoint candidates | 15 候选 / 4 feasible / 7 alignment 拒绝 / 4 entry 拒绝 | 生产 `plan_approach_endpoint` 离线复算：15/4；逐候选拒绝原因（含 `FORWARD_TO_STAGING produced no usable displacement`、`only lateral error outside tolerance`、`52.983/63.569/46.778/57.626°`）全部一致 | VERIFIED | `approach_feasibility.py:326,503,724`；本次复算输出 |
| endpoint 选择 | `staging_s0.550_l+0.000=(-4.0,-17.19,-90°)`，`forced=false`，`validation_override=false` | 复算选中相同；正常路径 `to_metadata` 固定 `forced: False`（`approach_feasibility.py:273`），`forced=true` 仅存在于 `--validation-approach-endpoint` 专用路径（live_parking `2434-2470`：有 override 参数走 forced，否则调用 `plan_approach_endpoint`）——非隐藏 override | VERIFIED | `approach_feasibility.py:273,800`；live_parking `2459-2470` |
| start connector 生产调用链 | navigate 读取 endpoint plan；实测 pre-state 作为 start_pose；横向>0.05m 或航向>1.5° 触发 connector | `carla_vln_navigate.py:4520-4545`（加载 `approach_endpoint_plan.json`，endpoint x/y/yaw 为执行目标）、`3103-3121`（`_approach_terminal_plan(start_pose=实测 pre_state…)`）、`approach_endpoint_execution.py:103-104`（阈值 0.05 m / 1.5°）、`832-840`（off-route 即调 `_plan_start_connector`） | VERIFIED | 上述代码位置 |
| connector 是否真正进入执行 | 是 | `carla_vln_navigate.py:3147-3151`：`terminal` 非空时 `route_points = list(terminal.route_points)` **直接替换**执行路线，SegmentMonitor 使用 terminal 位置/航向容差——connector 点集被控制层消费，非仅诊断 | VERIFIED | navigate `3147-3160` |
| connector 几何与运动学 | heading error `-7.4314°`、lead-in `2.25 m`（上限）、总路线 `5.4979 m`、deviation `0.1346 m`、join `3.2618/0.0748`、最大 steer `14.148°`、最小半径 `11.901 m`、静态 clearance `1.87 m@[-6.81,-19.0]`、lead-in 点 `(-4.0,-14.94)` | 生产 `plan_approach_terminal`（起点 `(-4.2,-11.7,-90°)`、目标 `(-4.0,-17.19,-90°)`、29 探针点、`PARKING_FOOTPRINT`）复算：**全部数值逐位一致**；`used=true`、路线 42 点、首点即实测起点；名义路线 6.0608 m | VERIFIED | 本次复算；`approach_endpoint_execution.py:392,675` |
| 扫掠 footprint–Charger | `2.0166 m` | 独立实现（0.25 m 采样、切向航向、矩形边-边距离）复算 `2.009 m`，差 ~8 mm，源于采样/航向插值方法差；两者均 ≥2 m，远高于 0.2 m 护栏 | VERIFIED（方法差内） | 本次复算 |
| lead-in 与完整路线 | 有效 lead-in 2.25 m 属生产规划结果 | connector 搜索从 1.5 m 按 0.25 m 步进到上限 2.25 m（`APPROACH_TERMINAL_MAX_LEAD_IN_M=2.25`），本例选中 2.25；终点前 2.25 m 直线切向精确 `-90°`（lead-in 点 `(-4.0,-14.94)` 复算一致） | VERIFIED | `approach_endpoint_execution.py:123-124` + 复算 |
| Entry steering 与 clearance | `40.121°/45°/4.879°`、route `8.0816 m`、min obstacle `0.858 m`、boundary `0.15 m`、footprint inside、corridor 0；endpoint exact boundary `0.197 m`、obstacle `1.87 m`、`ALREADY_ALIGNED` | `plan_approach_endpoint` 选中项 metrics 与 `evaluate_approach_endpoint`（endpoint exact）复算逐项一致 | VERIFIED | 本次复算 |
| 横向 sweep | 可行带约 `[-0.05,+0.07] m`；`-0.05→43.614°`、`+0.07→41.507°`、`-0.10→59.361°`、`+0.08→45.941°`、`+0.10→52.951°` | 生产 `_entry_audit` 复算：所列数值**全部精确一致**；audit `ok` 的实际可行带为 `[-0.05,+0.075]`（+0.075 时 43.812° 仍通过），报告的“约 [-0.05,+0.07]”为略保守表述（安全方向）。横向定义：沿 `target.left=(1,0)`（世界 +x / bay-local 东侧）、以 staging 参考 `(-4.0,-17.19)` 为中心、固定 standoff 0.55 m / yaw -90°；该 audit 是完整生产 Entry 审计（路线几何+footprint+boundary+obstacle+corridor+转向），非仅转向检查；航向 ±2° 在横向 0/+0.06/−0.04 下复算 steer 恒 40.121°，报告对航向-横向耦合的保留是如实的 | VERIFIED | 本次复算；`approach_feasibility.py:466`（`build_bay03_entry_route`） |
| Approach 终端容差 | `0.10 m / 1.5°`，宽于 Entry 可行带 | terminal plan metadata 复算 `position_tolerance_m=0.1 / heading_tolerance_deg=1.5`；终端门可接受横向落在 `[-0.10,-0.06]` 或 `[+0.08,+0.10]` 的停靠，而这些位置 Entry audit 复算为不可行——**错配真实存在，报告准确识别** | VERIFIED | 复算 + `approach_endpoint_execution.py` 容差常量 |
| Alignment / restage 承接 | `defer_post_approach_feasibility` 将 envelope 内的 Entry 失败交给 Alignment；restage 后 Entry 可行 | 函数实现核实（`entry_recovery.py:565`）：仅当停靠在 Alignment envelope 内且不在 bay 内才 defer，原失败被记录，Entry 在 Alignment 重新测量并通过前不授权；live_parking `2583-2605` 调用路径一致 | VERIFIED | `entry_recovery.py:565-585`；live_parking `2583-2605` |
| 历史失败 pose 当前 restage | pose1 `(-4.072,-17.198,-88.489°)`：Entry `52.698°`→restage SELECTED offset `-5°`，预测终点 `(-4.0475,-17.1991,-90.217°)`，Entry `43.203°`，margin `1.797°`；pose2 过冲 pose：`88.471°`、`no_feasible_restage` | 生产 `_entry_audit` 复算 52.698°/88.471° 精确一致；生产 `plan_restage` 复算 SELECTED/-5.0°/终点三位小数一致/43.203°/1.797° 精确一致；pose2 `no_feasible_restage` 一致。测量复算 lateral -0.072 / heading 1.511° 与历史 `approach_endpoint_check.json` 一致 | VERIFIED | 本次复算 + 历史 `S6_w7_yaw90_feasibility/approach/approach_endpoint_check.json` |
| Binding 历史视角与 recovery | v_high 不可用；v_high_oblique（0.015625）与 v_high_recovery（0.025）两条 VACANT；v1/v_left/v_left2 因 0.3375/0.275/0.2875 排除；v1_volume NOT_VISIBLE；最终 VACANT_SUFFICIENT 2/7，recovery 真实使用 | `round_00_v_high.json`：`parse.skipped="no candidate is fully visible; no model request"`、`temporarily_not_visible`（无模型调用）；`evidence_assessment.json`：VACANT_SUFFICIENT、accepted 2/excluded 5、两条 vacant 恰为 v_high_oblique（`B: 空闲`）+ v_high_recovery（`A: 空闲`）、identity CONFIRMED、无冲突；`recovery_summary.json`：RECOVERED、v1_volume NOT_VISIBLE、v_high_recovery ACCEPTED critical 0.025、3 帧 PNG 存在。历史场景 spawn/yaw/target 与本次配置一致（两个历史 episode 的 `scenario_config.spawn` 均为 `(-4.2,-11.7,6.7)/-90°`、bay03） | VERIFIED | `vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/target_binding/{evidence_assessment,recovery_summary,round_*,recovery_*}.json` |
| 历史失败对照 | 2026-11-06：`park_entry` 契约 1.5 m/30°、goal_reached、Entry 52.698°→SAFE_STOP；2026-11-09：endpoint 执行已启用（0.1/1.5、lead-in 1.5）、stop `(-3.957,-17.742,-85.921°)`、误差 `0.5537 m/4.079°`→TERMINAL_POSE_NOT_REACHED；当前 connector 晚于两次失败 | 两个历史 result.json 复核：E1 `goal_spec=park_entry distance_tolerance 1.5 / heading 30`、`goal_reached=true`、stop `(-4.072,-17.198,-88.489°)`、Entry audit 52.698；E2 `approach_terminal.enabled=true`、选中同一 endpoint、`lead_in_m=1.5`、`TERMINAL_POSE_NOT_REACHED`、position_error 0.5537 / heading 4.079、stop `(-3.957,-17.742,-85.921°)`；**E2 工件中 0 处 "connector" 字样**（独立佐证当时无 connector）；connector 测试文件存在（mtime 2026-11-09 22:32）且 15/15 通过（含 W7 同点 -74° 用例，line 164） | VERIFIED | 两个历史 `result.json`；`tests/vln/test_approach_terminal_start_connector.py` |
| 当前真实 Binding 不确定性 | UNKNOWN，须真实 RUN 验证；recovery 不可降 gate | 当前生产 normal/recovery 视角表与预算（normal 5 视角、recovery 3 视角≥2 VACANT）与报告一致（live_parking `1085-1091/696-707`）；历史 VACANT 是 2026-11-06 单次运行的相机/遮挡条件产物，不构成对本次的证明——报告的 UNKNOWN 定性正确 | VERIFIED | live_parking 视角表 + 历史 evidence |

---

## 4. 三项关键判断

### A. 当前生产 Approach 是否真正解决了 yaw=-90° 初始航向过渡问题？

**静态规划层面：是，且已进入生产执行链。** 证据链：(1) `plan_approach_terminal` 以实测 pre-state 为 `start_pose`，off-route 判定（横向>0.05 m 或航向>1.5°）触发 `_plan_start_connector`——`-90°` 起点对路线切向误差 `-7.4314°` 必然触发；(2) connector 从实测位姿起始（复算路线首点即 `(-4.2,-11.7)`），以曲率约束（最小半径 11.901 m ≥ 3.3 m）过渡到 2.25 m 终端直线，切向精确 `-90°`；(3) `carla_vln_navigate.py:3147-3151` 用 `terminal.route_points` 替换执行路线，connector 点被控制层实际消费，非离线诊断；(4) 覆盖同量级初始航向误差（-74°，误差 +8.57°）的生产测试存在且通过。**但静态可行不等于实际收敛**——2026-11-09 同目标同容差的过冲 0.552 m/4.079° 失败说明控制器误差真实存在，connector 的真实收敛只能由 RUN 验证。报告对此的措辞（“规划可行不等于实际停靠可达”）是准确的。

### B. Approach 终端容差与 Entry 横向可行带之间是否存在实际风险？生产 recovery 是否能够承接？

**存在，且报告识别正确；生产有承接路径，但余量薄。** 复算证实：终端位置容差 ±0.10 m 可接受横向落在 `[-0.10,-0.06]` 与 `[+0.08,+0.10]` 的停靠，而生产 Entry audit 在这些横向不可行（59.361°/45.941°/52.951° 均超 45°）。承接路径分两层：(1) 停靠仍在 Alignment envelope 内且不在 bay 内 → `defer_post_approach_feasibility` 为真，Alignment 重新测量后由 `plan_restage` 恢复——历史 staging 失败 pose 的当前 restage 复算确有解，但恢复后 Entry `43.203°`、margin 仅 **1.797°**，鲁棒性余量小，控制器再引入 ~2° 级误差即触顶；(2) 停靠越出终端门（如 2026-11-09 过冲）→ SAFE_STOP，不静默通过。另外终端航向门 1.5° 与历史 staging heading 1.511° 仅差 0.011°，同类误差复现会在 Entry 前 SAFE_STOP 而非进 recovery——报告风险项 2 如实记载。**结论：风险真实、披露准确；一次 RUN 即可实证，但预期中应把“Approach 过门后 Entry 不可行→Alignment restage”视为合理可能的中间状态，把 margin 1.797° 视为薄弱点。**

### C. Binding 的 recovery 依赖是否被正确理解？是否仍必须由真实 RUN 验证？

**是；必须。** 历史 yaw=-90 运行的原始工件证实：v_high 因“无完全可见候选”未发起模型调用；最终 2 条独立 VACANT 中 1 条来自 recovery 视角 `v_high_recovery`；其余 normal/recovery 视角因遮挡（≥0.10 阈值）或不可见被排除。报告没有把几何视线可见性当作模型识别能力，没有把历史成功当作本次保证，当前状态保持 UNKNOWN——这是正确的分层。生产 recovery 预算（3 视角、≥2 VACANT）未变，gate 未降低；若真实 RUN 证据不足应 SAFE_STOP，报告亦如实声明。

---

## 5. 阻断问题与非阻断问题

**BLOCKING：NONE。**

**NON_BLOCKING：**

1. **Entry 可行带表述偏保守**：生产 audit 实际 `ok` 区间为 `[-0.05,+0.075] m`（+0.075 时 43.812° 仍可行），报告写“约 [-0.05,+0.07] m”。偏差方向是收窄而非夸大，不影响结论，但结果解释时应按实际边界理解。
2. **PREP 离线复算未归档为工件**：第 5 节的 sweep、扫掠-Charger 距离等数值仅出现在报告文本中，未保存脚本/输出文件。经本次评审用生产函数全部重现（唯一方法差：扫掠-Charger 2.0166 vs 复算 2.009，约 8 mm 采样差），实质可验证性不受影响；建议真实 RUN 的结果报告中沿用可复现命令记录的习惯。
3. **§6 历史视角表的"—"列压缩**：v1/v_left2/v_left 在历史运行中实际产生过模型文本（如 v1 `A: 空闲`）但因遮挡被排除；表中"—"若被读作“无模型输出”则不精确。被排除、不计入证据的结论本身正确。

**不影响裁决的观察项**：connector 引入时序的部分依据是文件 mtime（弱信号），但 E2 历史工件中零 "connector" 字样 + 测试文件用例构成独立的佐证，时序结论成立。

---

## 6. 最终结论

**接受 PREP-01 的 `READY_FOR_USER_AUTHORIZATION`：允许向用户申请一次完整真实 CARLA RUN 授权。**

依据：场景与配置事实经双 hash 复算证实；生产 endpoint 生成/选择（15/4、`staging_s0.550_l+0.000`、`forced=false`）、start connector 几何与运动学（-7.4314°、2.25 m、5.4979 m、14.148°、11.901 m、clearance 1.87 m）、Entry 审计（40.121°/4.879°/0.858 m）、横向窗口与容差错配、历史失败 pose 的当前 restage（43.203°/1.797°）与 Binding recovery 依赖，全部由当前生产函数离线精确复现；connector 确认位于真实生产执行链（执行路线被 terminal 路线替换）。

**本裁决只表示可以申请用户授权**：不代表授权已发生，不代表真实 RUN 会成功，不构成对真实 Approach 收敛、Binding 成功、Entry 通过或完整泊车 `PARKING_COMPLETED` 的预测。RUN 中若 Binding 证据不足、终端门或 Entry 门失败，应保留生产 SAFE_STOP 路径，不自动重试、不使用 endpoint override、不降低任何 gate。
