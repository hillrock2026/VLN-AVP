# CAP-SIM-LOOP-18-WP1-IMPLEMENT-01 — Actuator-Constrained Connector Search & Geometry Validation

- 执行角色：DeepSeek（ZCode 代理执行）
- 日期：2026-12-26
- 模式：BOUNDED_IMPLEMENTATION + OFFLINE_EXPERIMENT（无运动、无服务、无 Kernel 副作用）
- 分支：`cap-learn-04-trajectory-to-skill` @ `7ee76eb`（与任务基线一致，现场核验）
- 唯一候选证据场景：`dyn-edd75145`（target `2d3122ee64c5c61690ece8d8`，snapshot `ab03-scene-20261226T054510Z-f43128795`）

---

## A. Executive Result

**最终状态：`OFFLINE_PATH_FOUND_NEEDS_ENVIRONMENT_EVIDENCE`**

| 问题 | 结论 |
|---|---|
| 是否找到合法几何路径 | **是**。生产 `run_search`（实验性 LR 角度集 + 半径 ≥3.5125 m 的独立 SearchConfig）在固定起点 (-9.3,-18.5,-90°) → staging (-2.582828,-21.6,0°) 之间产出 27 条 `FEASIBLE_UNDER_KNOWN_GEOMETRY` 候选 |
| 是否满足 40.5° | **是**。最优候选最大所需转向 39.8056°，margin 0.6944°；27 条可行候选全部 ≤40.44° |
| 是否存在环境证据缺口 | **是**。(1) 占用证据已陈旧（2026-12-26T05:45:41Z，TTL 900 s）；(2) `min_known_clearance_m=null`（障碍仅以 0.4 m cell 参与，非连续间隙证明）；(3) 多视角 VACANT 无真实证据（WP3 遗留，属运动运行授权范围） |

关键更正：WP3 曾推断"现有任何搜索族都无法输出 r≥3.5125 的 +90° 连接"。该论断对**当时的角度网格**成立，但对几何本身不成立——LALAL_LR 过摆 S 族（δ1>90°，δ2=90°-δ1<0）可以表达该连接。阻塞是搜索表达力，不是几何不可达。

## B. Actuator Model

完整数据流与代码位置见 `reports/wp1a_actuator_data_flow.md`。要点：

1. **45° 的真实含义**：`route_control.py:59` 的 `MAX_STEER_EFF`，01B 校准的**规划/控制模型常数**（前轮自行车模型、左右对称）。CARLA 物理记录（`cap-sim-loop-11-wp1-01/vehicle_configuration.json`，经 `get_physics_control` 读取）显示 ego `vehicle.dodge.charger` 前轮 `max_steer_angle=70°`（左右前轮同值，后轮不受转向影响），生产从不调用 `set_physics_control`。模型相对物理是保守的。
2. **0.900 的真实含义**：所有生产命令律（`pure_pursuit_command`、parking/entry 前馈）对归一化命令 `atan(L·κ)/45°` 的软件饱和钳位。**40.5° 是软件控制模型约束，不是物理验证的前轮转角**——CARLA 线性映射按 70°/unit 缩放并叠加速度相关 steering curve；物理响应验证需要动车，本轮禁止。
3. **Wheelbase 3.0 m**：规划模型参数，搜索器与控制器共用同一常量，无分歧。
4. **曲率映射**：规划侧 `required_steer_deg=atan(L·κ)` 与控制侧前馈完全一致；无转向非线性/Ackermann 修正进入软件路径。
5. **WP1-A 结论与修复**：生产搜索器**原本不强制 40.5°**（`evaluate_candidate` 用 `w6.max_steer_rad`=45°），而 reposition/reverse-staging/entry 等模块已按 40.5° 判定。已在 `evaluate_candidate` 实施最小修复：`steering_cap_deg = min(w6.max_steer_rad, MAX_STEER_EFF×STEER_COMMAND_LIMIT)`——只收紧不放宽，默认搜索网格未动。可执行最小半径精确值为 3.512455 m（常用舍入值 3.5125 m 需 40.5004°，仍非法，已入回归测试）。

## C. Search Results

全部使用生产函数（`solve_lal`/`solve_lal_lal`/`evaluate_candidate`/`run_search`），输入为记录的 cluster-01 占用网格 + 记录起终点；工件在 `artifacts/cap-sim-loop-18-wp1/`。

### A0 原始基线复现（baseline/a0_baseline_reproduction.json）

- 求解器几何**逐位复现**：ARC 4.869469 m（R3.10，+90°）+ LINE 3.617172 m，总长 8.486641 m，弧终点 (-6.2,-21.6,0°)，采样 87 位姿=记录值。
- 修复后生产判定：`INFEASIBLE_WITHIN_SEARCHED_FAMILY`，hard failure `steering_limit_exceeded:44.061deg>40.500deg`（margin -3.561°）。旧 45° 门会通过——与记录的 FEASIBLE 分类一致，超限根因即命令钳位。
- 默认 SearchConfig 全族：LALAL 768/768 生成拒绝均为 `arc_angles_do_not_match_target_heading`；LAL short R3.00-3.20 全部转向超限（43.15°-45.00°）；LAL_LONG 另有 KNOWN cell/西墙拒绝。

### A1 LAL 半径扩展（lal-radius-expansion/a1_lal_radius_expansion.json）

- **short 模式**：3.5125/3.52/3.60/3.80/4.00 全部 `negative_leading_straight`。根因：起点到目标航向线的垂直深度恰为 3.1 m，单弧 +90° LAL 的半径被几何钉死在 3.10 m——**执行器合法半径与该族几何不可兼得**。
- **long 模式**（-270° 环线）：候选可生成（总长 33.4-36.7 m）但全部不可行：穿越西侧实心柱（west_wall_clearance_below_required）、命中 KNOWN_OBSTACLE cell、152-177 个位姿超出覆盖。
- 边界细节：R=3.5125 在 long 模式还触发 `steering_limit_exceeded:40.500deg>40.500deg`（40.50039°>40.5°）。

### B1 LALAL +90° 复合曲率（lalal-90deg/b1_lalal_90deg.json）

- 网格：LR 角度对 (100/-10 … 135/-45)、LL/RL/RR 边界探针、半径 7 档（3.5125-6.00）、前置直线 7 档，共 5145 次 `solve_lal_lal`。
- 生成 54，**可行 27，UNKNOWN 0**；生成拒绝直方图：`negative_final_straight` 2078、`negative_middle_straight` 3013。生成后不可行的 27 条全部且仅因 R=3.5125 的 40.5004° 边界。
- 几何证明（生产方程推得，B1 记录）：LL/RL 族两弧南向下沉 ≥ min(R1,R2) > 3.1 m，走廊内不可能；**唯一可行族是 LR 过摆 S 形**（先左转 >90° 再右回摆）。可行角度窗 δ1 ∈ [100°,115°]，全部 d1=0。
- 生产 `run_search`（实验配置）总体分类 `FEASIBLE_UNDER_KNOWN_GEOMETRY`，其独立选优与我的 margin 排序一致。

### C1 分阶段 staging（staging-search/c1_staged_staging_analysis.md）

直接连接已可行 → 分段方案触发条件为假，未引入任何凭空中间位姿。附带说明：所选 LR 候选扫掠在起点线**以南**（最深 ≈ -22.1 m），WP3 的北带 0.241 m 覆盖缺口不约束该族（0/89 位姿出覆盖）。

## D. Best Candidate

`LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0_dyn-edd75145_mouth_s+0.000_l-0.100`（生产 run_search 按 steering margin 选优）

| 项 | 值 |
|---|---|
| 身份 | `cap18wp1-lr105-15-r36-45:offline-c1`（新身份；非执行 schema `vln.carla.joint_connector_candidate.offline-v1`） |
| 族 / primitives | LALAL_LR：ARC R=3.60 +105°（6.5973 m）→ LINE 0.8655 m（航向 +15°）→ ARC R=4.50 -15°（1.1781 m）→ LINE 0.1848 m |
| 起终点 | (-9.3,-18.5,-90°) → (-2.582828,-21.6,0°)；总长 8.8257 m；90 个 0.10 m 位姿；扫掠包络 y ∈ [-22.10,-18.5]、x ∈ [-9.3,-2.58] |
| 曲率/转向 | κ 序列 0→+0.2778→0→-0.2222→0；最大所需转向 39.8056°（margin 0.6944°）；归一化命令 ≤0.8846 ≤0.9 |
| 几何（独立复算） | 终点位置残差 2.2e-15 m、航向残差 3.5e-14°；关节位置/航向间隙 0/0/0；弧长=|Δψ|·R 全过 |
| 足迹/环境 | 独立 0.05 m SAT 足迹-cell 审计：142,613 次相交全部 KNOWN_CLEAR，0 KNOWN_OBSTACLE，0 UNKNOWN，0 出覆盖；最小边界间隙 3.8028 m（轮挡保守代理），与生产评估一致 |
| UNKNOWN/clearance | `min_known_clearance_m=null` 保留为 null（已知障碍表为空；cell 级证据≠连续间隙证明） |
| provenance | occupancy=cluster-01 capture（05:45:41Z，**已陈旧**）；target `2d3122ee…`；snapshot `ab03-…-f43128795`；scene/map 完整链见工件 |

原始 `dyn-edd75145:joint-c1` 计划未覆盖、未复用；新候选工件在 `independent-validation/cap18wp1_best_candidate.json`。

## E. Regression Tests

- 命令：`/home/gaosong/anaconda3/bin/python3 -m pytest tests/vln/test_cap18_wp1_actuator_feasibility.py -q`
- 新增 `tests/vln/test_cap18_wp1_actuator_feasibility.py`：**21 passed / 0 failed**。覆盖任务 §6 全部 17 项（R3.10 拒绝、40.5° 精确边界（R=3.0/tan(40.5°) 通过）、3.5125 边界容差（40.5004° 拒绝）、R3.52/R4.0 合法、负直线、位置/航向残差、默认族 +90° 不可表达、LR 族完整终点位姿、candidate/endpoint 身份门禁（`joint_plan_identity_matches`/`load_joint_connector_plan`）、occupancy 缺失/陈旧/UNKNOWN fail-closed（`bridge_discovery_target`）、覆盖不足→UNKNOWN、UNKNOWN≠CLEAR、null clearance 保留+真实障碍近距拒绝）。全部走生产函数；无阈值放宽。
- 语义更新 2 个既有测试（均为 45° 时代语义，与新门禁事实不符）：`test_north_w6_alternative_connector.py::test_best_unknown_candidate_is_evidence_limited`（钉住候选 r2=3.00 m 需 45°，现转向不可行优先，证据受限信号仍全量报告）；`test_cap15_02_03_scene_derived_planning.py::test_real_geometry_with_documented_clear_occupancy_drives_the_chain`（北条带场景默认网格全部 >40.5°，清空占用下链路正确 fail-closed，期望从 ≥1 可行改为 0 可行+INFEASIBLE_KINEMATICS>0）。
- 修复后联合回归（12 个测试文件：connector 五族 + reassessment + scene-derived + planning integration + direction support + restaging dynamic safety + 新测试 + WP2 桥 + WP3 链）：**192 passed / 0 failed**。
- 未执行：全仓 `python -m pytest`（约千余项，含与本改动无关的既有套件）；已以受影响模块全集替代。

## F. Workspace Protection

- 起始状态：`baseline/git_state_initial.txt`（branch/HEAD 一致；18 个用户 dirty tracked；369 个用户 untracked）。
- 终态：`reports/git_state_final.txt`。untracked 差集：**删除 0，新增仅 `tests/vln/test_cap18_wp1_actuator_feasibility.py`**（`artifacts/` 目录初始即为 untracked，本任务只在其下新建子目录）。
- 本任务修改 tracked 文件 3 个：`src/vln/carla/north_w6_connector_search.py`（最小修复，diff 见 §B）、上述 2 个测试文件。用户 dirty 文件（含 `joint_staging_feasibility.py` 的 WP2-03 experience_preference 改动）逐字保留，未 stash/reset/checkout/clean。
- 原始计划与 WP2/WP3 工件零覆盖。

## G. Authorization Boundary

声明：未启动/重启/停止 CARLA、Taichu、Agent-Kernel；未创建/销毁/移动任何 Actor；未 ego spawn；未创建 Session/Permit/HMAC；未调用 `parking.move`；未执行任何车辆运动；未修改 CARLA World；未修改 Agent-Kernel 任何文件（含其用户 dirty 内容）；未 commit/push；未使用真实服务。全部结论来自离线代码分析与记录工件的离线重算，未将离线结果表述为真实 CARLA 在线实验；未将任何局部结果表述为泊车成功或安全认证。

## H. Next Blocking Step

一项即可解除当前几何侧阻塞（需用户授权的真实采集，模式与 WP3 §C 同构）：

1. **新鲜占用采集 + 重桥接 + 重搜**：对同一目标 ROI 重新采集 occupancy（TTL 900 s 内）→ 生产桥接（将铸造新 bay 身份，如 WP3 的 `dyn-92ba1fb8` 模式）→ 以本轮验证过的 LR 实验配置（角度集 +105/-15、+110/-20 等，半径 ≥3.52 m）重搜并重走 WP3 预检。北带覆盖扩展**不再是该族的必要项**（LR 扫掠在已覆盖的南侧走廊）。
2. 伴随决策项（不扩大审计范围，仅登记）：是否将 LR 角度集与 ≥3.5125 m 半径档并入生产默认 SearchConfig——本轮已按任务 §5.3 仅以独立配置验证，未改默认行为。
3. 运动授权范围（维持 WP3 结论）：多视角 VACANT 真实证据仍需 ego spawn + Taichu，属下一阶段。
