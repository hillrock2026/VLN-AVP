# CAP-SIM-LOOP-18-WP1-REVIEW-01 — Independent Execution & Evidence Acceptance

- 评审角色：独立技术验收者（Independent Reviewer）
- 日期：2026-12-26
- 评审对象：`CAP-SIM-LOOP-18-WP1-IMPLEMENT-01`
- 范围：仅 CAP-SIM-LOOP-18-WP1；不评审 VLN-AVP 整体架构、不重审 Agent-Kernel、不设计下一阶段
- 方法：只读检查仓库、原始工件、历史 WP3 证据与生产源码；用生产函数在内存中独立重算 A0/A1/B1；独立重写候选几何、采样、SAT 足迹与 occupancy 审计；最后才阅读实施报告并逐项对照
- 副作用声明：本评审未启动/停止 CARLA、Taichu、Agent-Kernel；未创建 Session/Permit/HMAC；未调用 `parking.move`；未创建/移动/销毁 Actor；未执行车辆运动；未修改任何源码、测试、配置或既有工件；未 commit/push。除本报告外未写入仓库。

---

## A. Executive Verdict

**最终结论：`ACCEPTED_WITH_NOTES`。**

| 问题 | 结论 |
|---|---|
| 是否完成原始 WP1 离线任务 | **基本完成**。生产搜索器的 40.5° 门禁修复真实生效；A0/A1/B1 离线实验可独立复现；LR 过摆 S 候选可独立复算；候选几何、静态转向与 cell 级足迹审计成立。 |
| 是否有独立运行证据 | **有，但是“独立重算”而非“原始执行日志”**。仓库中没有 A0/A1/B1 的 stdout/stderr 或命令日志；评审使用相同 `search_harness.py` 和生产函数，在内存中重算，结果与 JSON 逐项一致。原始执行事件本身无法独立时间戳化。 |
| 是否有真实 CARLA 在线运动证据 | **没有。** 本轮没有真实 CARLA 车辆运动、没有新鲜 occupancy、没有在线车辆物理响应、没有 VACANT 真实证据。所有结论均为离线几何/静态转向/cell 级证据。 |
| 环境安全是否已证明 | **没有。** 历史 occupancy 已过期（2026-12-26T05:45:41Z，TTL 900 s）；候选足迹距一个 `KNOWN_OBSTACLE` cell 仅约 **0.1846 m**（小于生产 0.2 m 障碍间隙），而生产评估只检查 cell 相交、不检查 cell 间距；`min_known_clearance_m=null` 必须保持 null。 |
| 生产默认搜索是否已能找到该连接 | **没有。** 默认 `SearchConfig` 仍不能表达 +90° 连接；可行候选来自实验性 LR 角度集与半径网格。报告对此有披露。 |
| 实施报告中的数字是否全部一致 | **否。** 关键结果一致，但存在多处报告/派生值错误：精确最小半径写错（3.512455 vs 实际 3.5125487）、“全部 d1=0”与工件不符、0/89 与 90 位姿不符、0.05 m 审计实际为 0.005 m、轮挡尺寸 provenance 与目标记录不符等。详见 §I。 |

结论含义限定：`ACCEPTED_WITH_NOTES` **不代表**车辆可安全执行，**不代表** occupancy 新鲜或 VACANT 成立，**不代表**停车完成，**不代表**生产默认搜索已具备该能力。

---

## B. Evidence Inventory

| 材料 | 路径 | 能证明什么 | 不能证明什么 |
|---|---|---|---|
| WP1 基线复现脚本/输出 | `artifacts/cap-sim-loop-18-wp1/baseline/a0_baseline_reproduction.py` / `.json` | A0 的求解器几何、87 位姿、新门禁分类、默认搜索统计 | 原始执行时间/执行者；原始边界 3.8477 的逐位复现 |
| 初始 Git 状态 | `artifacts/cap-sim-loop-18-wp1/baseline/git_state_initial.txt` | branch/HEAD、18 个 dirty tracked、369 个 untracked 的名称清单 | 原有 dirty 文件逐字内容（只有名称清单） |
| A1 脚本/输出 | `artifacts/cap-sim-loop-18-wp1/lal-radius-expansion/a1_lal_radius_expansion.py` / `.json` | LAL short/long 半径扩展、拒绝原因、转向/障碍/覆盖统计 | 生产默认搜索行为 |
| B1 脚本/输出 | `artifacts/cap-sim-loop-18-wp1/lalal-90deg/b1_lalal_90deg.py` / `.json` | 5145 次 LALAL 枚举、54 生成/27 可行/27 不可行、拒绝直方图、全部候选明细 | 网格外是否有更优候选（JSON 只含固定网格） |
| C1 分析 | `artifacts/cap-sim-loop-18-wp1/staging-search/c1_staged_staging_analysis.md` | 为什么未触发分阶段搜索；LR 扫掠与北带缺口的关系说明 | 独立的 staged 搜索运行（未执行） |
| 独立验证脚本/输出 | `artifacts/cap-sim-loop-18-wp1/independent-validation/wp1d_independent_validation.py` / `.json` | 独立积分、SAT 足迹、cell 审计、控制审计、provenance | 完全独立于生产求解器（候选 primitives 仍由生产 `solve_lal_lal` 生成） |
| 新候选工件 | `artifacts/cap-sim-loop-18-wp1/independent-validation/cap18wp1_best_candidate.json` | 新身份、primitives、90 个 0.10 m 位姿、离线 schema、provenance | 可执行性；新鲜环境证据 |
| WP1-A 数据流报告 | `artifacts/cap-sim-loop-18-wp1/reports/wp1a_actuator_data_flow.md` | 45°/0.9/3.0 m/40.5° 的数据流与源码位置 | 物理转向响应；本轮在线行为 |
| 实施报告 | `artifacts/cap-sim-loop-18-wp1/reports/CAP-SIM-LOOP-18-WP1-IMPLEMENT-01.md` | 实施者声明、结论、测试清单、下一阻断项 | 声明本身不等于证据 |
| 搜索输入 harness | `artifacts/cap-sim-loop-18-wp1/search_harness.py` | 起终点、occupancy、边界、footprint、W6Inputs 的实际装配 | 原始 WP3 搜索的边界推导完全一致 |
| WP3 记录计划 | `docs/evidence/cap-sim-loop-17/wp2-joint-plans/dyn-edd75145/joint_plan.json` | 记录的 start/staging、87 位姿、LAL_R3.10 几何、44.0608°、FEASIBLE、3.8477 m 边界 | 当前 occupancy 新鲜度 |
| WP3 occupancy capture | `docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01/occupancy_capture.json` | 49×59×0.4 m 网格；2474 clear/122 obstacle/295 unknown；captured_at | 当前场景仍有效 |
| WP3 目标记录 | `.../clusters/cluster-01/targets.json` | target `2d3122ee...`、中心 (1.020172,-21.5)、0°、6.006×2.68 m、多边形 x∈[-1.982828,4.023172] | 真实 VACANT；连续几何 clearance |
| WP3 汇总/报告 | `.../wp1-occupancy-validation/summary.json`、`REPORT.md`、`wp3-fresh-evidence/summary.json` | scene/snapshot/map 身份；WP3 结论；ego UNAVAILABLE | 当前在线状态 |
| 车辆物理配置记录 | `docs/evidence/cap-sim-loop-11-wp1-01/vehicle_configuration.json` | CAP-11 历史运行中 `vehicle.dodge.charger` 前轮 `max_steer_angle=70°`（CONFIGURATION_ONLY） | 本 WP3 场景 ego 的物理参数（本场景 ego UNAVAILABLE） |
| 生产搜索源码 | `src/vln/carla/north_w6_connector_search.py` | `solve_lal`、`solve_lal_lal`、`evaluate_candidate`、`run_search`、门禁实现 | 真实控制器响应 |
| 控制常量源码 | `src/vln/carla/route_control.py` | `WHEELBASE=3.0`、`MAX_STEER_EFF=45°`、`STEER_COMMAND_LIMIT=0.9`、Pure Pursuit 钳位 | CARLA 物理转向角 |
| 新测试 | `tests/vln/test_cap18_wp1_actuator_feasibility.py` | 21 个生产函数回归 | 全仓回归 |
| 两个语义修改测试 | `tests/vln/test_north_w6_alternative_connector.py`、`tests/vln/test_cap15_02_03_scene_derived_planning.py` | 45° 时代测试语义更新 | 原测试覆盖的 staging 身份检查仍完全保留（见 §G） |
| 终态 Git 记录 | `artifacts/cap-sim-loop-18-wp1/reports/git_state_final.txt` | 21 dirty tracked / 370 untracked；本任务新增清单 | 既有 dirty 逐字内容 |

---

## C. Reconstructed Execution

### C.1 输入装配（search_harness）

- 起点：`(-9.3, -18.5, -90°)`，来自 `joint_plan.json` 的 `start_pose`。
- staging：`(-2.582828, -21.6, 0°)`，来自 `joint_plan.json` 的 `staging_pose`；endpoint id `dyn-edd75145_mouth_s+0.000_l-0.100`。
- occupancy：`cluster-01/occupancy_capture.json`；grid origin `(-15.794876, -39.228081)`，step `0.4`，`49×59`；状态 `2474 KNOWN_CLEAR_AT_TESTED_QUERY / 122 KNOWN_OBSTACLE / 295 UNKNOWN`；`captured_at_utc=2026-12-26T05:45:41.552174+00:00`。
- footprint：`PARKING_FOOTPRINT` 5.006 × 1.88 m。
- wheelbase `3.0`，`max_steer_rad=MAX_STEER_EFF=45°`，tolerances `AlignmentTolerances()`（`obstacle_clearance_m=0.2`）。
- harness 边界：
  - west wall：x=-14.8（来自 CAP-SIM-LOOP-17 C7 note）；
  - wheel stop：x∈[3.723,3.923]、y∈[-22.69,-20.31]；
  - south/east visual：非碰撞记账边界。
- 生产函数：`solve_lal`、`solve_lal_lal`、`evaluate_candidate`、`run_search`、`sample_primitives`。没有 CARLA、没有 Kernel。

**输入一致性问题（P2）**：目标记录的实际车位是 6.006×2.68 m，closed end x=4.023172；harness 的 wheel stop 用 3.723（依据“5.406×2.38”的旧尺寸）放在实际 closed end 西侧 0.300 m，因此是**保守代理**，不是真实车位 closed end。实际车位 closed end 对 staging 足迹的间隙约 4.1030 m，而不是报告中的 3.8028 m；3.8028 m 是到保守代理的距离。该差异只会收紧、不会放宽，故不影响“远离车位 closed end”的结论，但 provenance 表述不准确。

### C.2 A0 实际执行

- 实际调用：`solve_lal(start, staging, 3.10, "short")`；`evaluate_candidate(..., SearchConfig(), store_poses=True)`；`run_search(inputs, SearchConfig(lal_radii_m=(3.00,3.05,3.10,3.15,3.20), lal_turn_modes=("short","long")))`。
- 独立重算结果与 A0 JSON 一致：
  - ARC R=3.10、Δψ=+90°、弧长 4.869468613064179 m；
  - LINE 3.617172000000001 m；
  - 总长 8.48664061306418 m；
  - 弧终点 (-6.2,-21.6,0°)；
  - 87 个 0.10 m 位姿；
  - `max_required_steer_deg=44.060809054264425°`；
  - 新门禁分类 `INFEASIBLE_WITHIN_SEARCHED_FAMILY`，hard failure `steering_limit_exceeded:44.061deg>40.500deg`，margin `-3.560809°`；
  - 旧 45° 门会通过（44.0608 ≤ 45），与记录的 `FEASIBLE_UNDER_KNOWN_GEOMETRY` 一致。
- 默认 `run_search`：生成 8 条候选（LAL 3、LAL_LONG 5），全部 `INFEASIBLE_WITHIN_SEARCHED_FAMILY`；768 条 LALAL 全部 `arc_angles_do_not_match_target_heading`（4 族 × 192）。与 A0 JSON 一致。
- **边界差异**：A0 重算 `min_boundary_clearance_m=3.802828`（wheel_stop），记录值 `3.847686638977157`；差值 0.044859 m。harness 已声明边界推导与 CAP-SIM-LOOP-17 C7 不同。A0 的**求解器几何、转向、分类**逐位复现；**边界 clearance 未逐位复现**。

### C.3 A1 实际执行

- 实际调用：对 `R ∈ {3.5125,3.52,3.60,3.80,4.00}` × `{short,long}` 调用 `solve_lal`；对生成的候选调用 `evaluate_candidate`；再用实验 `SearchConfig` 调 `run_search` 隔离 LAL。
- 独立重算结果与 A1 JSON 一致：
  - short 模式全部 `negative_leading_straight`；
  - long 模式全部生成 -270° 环线，总长 33.394438–36.666728 m；
  - long 模式全部不可行：west_wall / KNOWN_OBSTACLE cell；`unknown_pose_count=152–177`；`footprint_outside_cell_coverage_poses=100–123`；
  - R=3.5125 long 的 `max_required_steer_deg=40.5004°`，触发 `steering_limit_exceeded:40.500deg>40.500deg`；
  - 无 UNKNOWN 可行候选。
- 结论成立：单弧 +90° short LAL 的半径被 3.1 m 垂直深度钉死；R>3.1 需要负 leading straight，被生产求解器拒绝。

### C.4 B1 实际执行

- 实际调用：15 个角度集 × 7 半径 × 7 半径 × 7 leading = **5145** 次 `solve_lal_lal`；对生成的 54 条调用 `evaluate_candidate`；再用实验 `SearchConfig` 调 `run_search`。
- 独立重算与 B1 JSON 完全一致：
  - 生成 **54**，可行 **27**，UNKNOWN **0**，不可行 **27**；
  - 拒绝：`negative_final_straight=2078`、`negative_middle_straight=3013`（合计 5091；5091+54=5145）；
  - 生成全部为 `LALAL_LR`；LL/RL/RR 探针全部在生成阶段被拒绝；
  - 27 条不可行全部满足 `min(R1,R2)=3.5125`，hard failure **仅** `steering_limit_exceeded:40.500deg>40.500deg`；
  - 27 条可行全部 `unknown_pose_count=0`、`footprint_outside_cell_coverage_poses=0`、hard failures 空、最大转向 ≤40.44°；
  - 可行分布：δ1=100°:5、105°:11、110°:9、115°:2；leading=0.0:21、0.25:6；R1=3.52:17、3.60:10；
  - 生产 `run_search` 总体 `FEASIBLE_UNDER_KNOWN_GEOMETRY`；best id 与 B1 JSON 一致：`LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0_dyn-edd75145_mouth_s+0.000_l-0.100`。
- **搜索完整性独立检查**：
  - LL：两弧南向下沉 `R2+(R1-R2)sinδ1 ≥ min(R1,R2) ≥3.5125>3.1`；leading/middle 正直线只会增加南向下沉，故 LL 不可能；
  - RL：下沉 `R2+(R1+R2)|sinδ1| > R2 ≥3.5125>3.1`，不可能；
  - RR：ds=+90 的 -270° 大环；独立粗扫 525 组（7 δ1 × 5 R1 × 5 R2 × 3 leading）生成 225 条，**0 可行**；支持“RR 不作为可行族”，但不是全域证明；
  - 因此“唯一可行族为 LR”在已定义 LALAL 四族与已测网格范围内成立，且有几何/粗扫支持。
- **重要限制（P1）**：B1 网格不是连续搜索。半径从 3.60 直接跳到 3.80，角度步长 5°。独立更细网格（δ1 90–130° 步长 0.5°、R1=3.5125/3.52/3.55/3.58/3.60/3.61/3.62/3.63、R2=3.5125–6.0、leading 0/0.25）找到 **1569** 条可行候选，δ1 范围 **99.5°–116.0°**，R1 范围 **3.52–3.63**；其中最优 margin 候选为 δ1=103.5°、R1=3.63、R2=3.8、leading=0，max steer **39.5719°**、margin **0.9281°**、长度 8.84375 m。它**不在** B1 网格中，且比报告的“best”margin 0.6944° 更好。结论：报告的 27/27 枚举、拒绝统计和“best”对**固定网格**可复现；但“best candidate”只是**网格内最优**，不是 LR 族全局最优；“δ1∈[100,115]”也只是网格观测窗，细网格下约 99.5–116。

### C.5 C1 实际执行

- C1 只产出 `staging-search/c1_staged_staging_analysis.md`，没有独立 staged 搜索运行。
- 触发条件：在 B1 实验 LR 配置下，直接连接已可行，故未引入中间 staging pose；未凭空指定位姿。该结论依赖“实验配置 + LR 族”，不是生产默认配置。
- 扫掠与北带缺口：候选中心线 y 范围约 [-22.10,-18.5]，足迹向南最多约 -23.04；全部在 occupancy 覆盖 y∈[-39.428,-15.828] 内。独立审计 90 个 0.10 m 位姿 **0 出覆盖**；1771 个 0.005 m 密集站位 **0 出覆盖**。
- 报告 C1 文字中的 `0/89` 与工件不一致；正确为 **0/90**（生产 `sample_count=90`；新候选 `poses_0p10m` 90 条）。
- “WP3 北带 0.241 m 覆盖缺口”在本仓库可读的 WP3 `REPORT.md`/`summary.json` 中未找到直接文字出处；该数字无法独立追溯。候选自身 0 出覆盖是独立可复算的。

---

## D. Actuator Model Verification

### D.1 源码与公式

| 项 | 源码位置 | 实际值/公式 | 评审结论 |
|---|---|---|---|
| wheelbase | `src/vln/carla/route_control.py:58` | `WHEELBASE=3.0` | 搜索与控制器共用；无分歧 |
| 模型最大转向 | `route_control.py:59` | `MAX_STEER_EFF=radians(45)` | 规划/控制模型常数，不是 CARLA 物理参数 |
| 命令钳位 | `route_control.py:65` | `STEER_COMMAND_LIMIT=0.9` | 软件归一化命令饱和 |
| 曲率→转向 | `north_w6_connector_search.py:204-207` | `degrees(atan(L·|κ|))` | 与 parking/entry 前馈 `atan(Lκ)/45°` 同构；Pure Pursuit 的 `atan2(2L sinα, Ld)` 等价 |
| 新门禁 | `north_w6_connector_search.py:1319-1321,1331-1336` | `steering_cap_deg=min(degrees(w6.max_steer_rad), 40.5)`；`steer > cap + 1e-9` | 只收紧；scene 更低仍生效 |
| margin | `north_w6_connector_search.py:1532` | `cap - max_steer` | 与候选排序一致 |

### D.2 45°/0.900/40.5° 的真实含义

- **45°**：`MAX_STEER_EFF`，01B 校准的规划/控制模型常数（前轮自行车模型、左右对称）。`steering_response_analysis.py:24` 明确说明它不是测量物理轮角。
- **0.900**：所有生产命令律对归一化命令的软件钳位：`pure_pursuit_command`（`route_control.py` 内 `clamp(delta/max_steer_rad, ±0.9)`）、`parking_control.py:342-343/428-429`、`entry_control.py:138/154`、`reposition_maneuvers.py:2171` 等。归一化 `atan(Lκ)/45°` 被钳到 ±0.9 后，对应模型轮角 40.5°。
- **40.5°**：当前软件命令模型的有效上限（45°×0.9），**不是** CARLA 物理前轮极限，也**不是**本轮在线测量结果。

### D.3 精确最小半径：报告数字错误

用源码常量独立计算：

\[
R_{\min}=\frac{L}{\tan(\delta_{\max})}=\frac{3.0}{\tan(40.5°)}
=3.5125486983376177\ \text{m}
\]

- 报告与 `wp1a_actuator_data_flow.md` 写的是 **3.512455 m**；该值**错误**。正确值约 **3.512549 m**。
- `R=3.5125 m` 的相对转向为 `atan(3.0/3.5125)=40.5003922905° > 40.5°`，因此 **3.5125 m 仍然非法**；报告“3.5125 需 40.5004°、仍非法”的结论正确，但其“精确边界 3.512455 m”与“3.5125 非法”自相矛盾（若边界真是 3.512455，3.5125 应合法）。
- 代码与测试没有使用错误的 3.512455：`COMMANDABLE_STEER_LIMIT_DEG` 用 40.5°；新测试用 `WHEELBASE/tan(MAX_STEER_EFF*STEER_COMMAND_LIMIT)` 计算边界。**功能正确，文档数值错误。**
- 浮点容差：门禁 `_EPS=1e-9` 度；3.5125 超出 0.000392°，远大于容差，不会误接受。精确边界测试通过，未发现边界误接受。

### D.4 CARLA 物理 70° 记录

- `docs/evidence/cap-sim-loop-11-wp1-01/vehicle_configuration.json` 真实存在；`vehicle.dodge.charger` 前轮 `max_steer_angle_deg=70.0`（左右前轮同值），后轮 0°、`affected_by_steering=false`；`evidence_level=CONFIGURATION_ONLY`；`run_id=cap-sim-loop-11-01`。
- 该记录是 **CAP-11 历史运行**的车辆配置，不是本 WP3 场景的 ego 记录；WP3 snapshot 明确 `ego: UNAVAILABLE`、`ego_available=false`。因此“该 70° 是本场景 spawned ego 的物理参数”是**过度外推**；它是同一车型的历史配置证据，不是本轮在线物理响应。
- 生产源码/脚本/测试中 `set_physics_control` 匹配数为 0；没有修改 CARLA 物理参数的证据。
- 结论：45° 是模型常数、0.9 是软件钳位、40.5° 是软件有效上限；70° 记录真实但属历史配置，不能证明本轮物理转向响应。

---

## E. Search and Geometry Verification

### E.1 A0（原始基线）

- 求解器逐位复现：ARC 4.869469 m、LINE 3.617172 m、总长 8.486641 m、弧终点 (-6.2,-21.6,0°)、87 位姿 = 记录值。
- 新门禁判定：`INFEASIBLE`，hard failure `44.061°>40.500°`；旧 45° 门会通过，与记录 FEASIBLE 一致。
- 默认搜索：8 条候选全部不可行；LALAL 768/768 `arc_angles_do_not_match_target_heading`。
- 限制：重算边界 3.802828 m ≠ 记录 3.8476866 m；harness 已声明边界推导差异。A0 不是边界逐位复现，但转向/几何/分类复现成立。

### E.2 A1（LAL 半径扩展）

- short 全部 `negative_leading_straight`；long 全部 -270° 环线、33.39–36.67 m、撞西墙/障碍 cell、152–177 位姿出覆盖。
- R=3.5125 long 的 40.5004° 被正确拒绝。
- 无遗漏的其他拒绝原因：A1 JSON 的 10 行与独立重算一致。

### E.3 B1（LALAL +90°）

- 5145 次枚举、54 生成、27 可行、27 不可行、UNKNOWN 0；拒绝 2078/3013；与独立重算一致。
- 27 条不可行全部是 `min(R1,R2)=3.5125`，且 hard failure 仅转向；27 条可行全部 0 UNKNOWN/0 出覆盖、最大转向 ≤40.44°。
- LL/RL 几何不可能性成立；RR 粗扫 225 生成、0 可行，支持“仅 LR”；LR 过摆 S 的真实性成立（独立从起终点和角度/半径重解，残差 ~1e-15 m / ~1e-14°）。
- **网格限制**：B1 的 27 条、拒绝统计、best 对固定网格可复现；但更细网格找到 1569 条可行、δ1 约 99.5–116°、R1 3.52–3.63，best margin 0.9281°（39.5719°）。报告的“best”与“δ1∈[100,115]”是网格内结论，不是 LR 族全局结论。
- **报告事实错误**：报告称“可行角度窗 δ1∈[100,115]，全部 d1=0”；B1 JSON 的实际可行 leading 为 **0.0:21 条、0.25:6 条**。best 是 d1=0，但不是“全部 d1=0”。

### E.4 C1（分阶段 staging）

- 直接连接在实验 LR 配置下可行，故未触发 staged 搜索；未引入人工中间位姿。该判断依赖实验配置，不是生产默认配置。
- 候选在已覆盖走廊内：90 个 0.1 m 位姿 0 出覆盖；1771 个 0.005 m 站位 0 出覆盖。
- 北带缺口不约束 LR 候选的结论成立（候选向南），但“0.241 m”数字本身未在 WP3 可读报告中找到出处；`0/89` 应为 `0/90`。

---

## F. Best Candidate Verification

### F.1 身份与 provenance

候选：`LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0_dyn-edd75145_mouth_s+0.000_l-0.100`。

| 项 | 值 | 一致性 |
|---|---|---|
| 新身份 | `cap18wp1-lr105-15-r36-45:offline-c1` | 离线 schema `vln.carla.joint_connector_candidate.offline-v1`，非执行 |
| endpoint | `dyn-edd75145_mouth_s+0.000_l-0.100` | 与 joint_plan 一致 |
| target | `target:2d3122ee64c5c61690ece8d8` | 与 targets.json 一致 |
| snapshot | `ab03-scene-20261226T054510Z-f43128795` | 与 occupancy capture / target scene 一致 |
| scene | `discovery:carla-maps-undergroundcarpark-923fb102a9:ab03-scene-...f43128795` | 一致 |
| map | `Carla/Maps/UndergroundCarPark` | 一致 |
| occupancy | `docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01/occupancy_capture.json` | 一致 |
| captured_at | `2026-12-26T05:45:41.552174+00:00` | 一致；已过期（TTL 900 s） |
| replaces_plan | `dyn-edd75145:joint-c1` | 原计划未覆盖/未复用 |

### F.2 几何与采样（独立重写求解）

从起点/终点、角度、半径独立重解（不调用生产 `solve_lal_lal`，用 middle-straight 数值求根）：

- primitives：ARC R=3.6 +105°（6.597344573 m）→ LINE 0.865466422 m（+15°）→ ARC R=4.5 -15°（1.178097245 m）→ LINE 0.184761366 m；
- 总长 8.825669606 m；
- 起点 (-9.3,-18.5,-90°)，终点 (-2.582828,-21.6,0°)；
- 终点位置残差 3.55e-15 m，航向残差 ~1.7e-16°；
- 关节位置/航向间隙 0；
- 弧长 = |Δψ|·R 全部成立；
- 采样 90 个 0.10 m 位姿（生产 `sample_count=90`；`poses_0p10m` 90 条）；
- 曲率序列 +0.2777778 / 0 / -0.2222222 / 0；最大静态转向 39.8055710923°；margin 0.6944289077°；归一化命令 0.8845682465 ≤0.9。

### F.3 足迹与 occupancy

- 独立 SAT：1771 个 0.005 m 密集站位（含 4 个 primitive 起点重复），**142,613** 次 cell 相交全部 `KNOWN_CLEAR_AT_TESTED_QUERY`；`0 KNOWN_OBSTACLE`、`0 UNKNOWN`、`0 出覆盖`。
- 上述 142,613 与验证工件一致；注意验证工件把 `audit_step_m` 标成 0.05 m，实际是 0.005 m（1771 站位 / 8.83 m）。报告 D 的“0.05 m SAT”是**误标**；实际审计更密，结论不受损。
- 最小边界间隙 3.8028279999 m，对应 wheel_stop 代理 x=3.723（west wall 更远）。**实际车位 closed end x=4.023172，对应间隙约 4.1030 m**；3.8028 m 是保守代理值。
- `min_known_clearance_m=null` 被保留；已知障碍多边形表为空，cell 级证据不是连续几何 clearance。
- **环境近失（独立补算，报告未量化）**：候选足迹到 `KNOWN_OBSTACLE` cell（中心约 (-7.794876,-19.228081)）的最小距离约 **0.1846 m**，小于生产 `obstacle_clearance_m=0.2 m`。生产 `evaluate_candidate` 对 obstacle cell **只检查相交**，不检查 0.2 m 间距；因此“0 KNOWN_OBSTACLE”只表示“0 个 cell 相交”，**不表示 0.2 m clearance**。原始 R3.1 计划到同一 cell 的距离约 **0.1394 m**，同样通过旧评估；这是既有的 cell 级模型限制，不是 WP1 新引入的回归，但它进一步说明环境安全尚未证明。
- 候选在起始 arc/line 关节存在约 39.8056° 的瞬时曲率/转向阶跃；生产评估已给出 `DISCONTINUOUS_CURVATURE_STEP` note。本候选在**静态 40.5° 门禁**下可行，但**不证明控制器可执行**（转向速率/连续性未建模）。

### F.4 环境证据边界

- occupancy 是 2026-12-26T05:45:41Z 的历史 capture，评审时已远超 900 s TTL；不能代表当前场景。
- `0 UNKNOWN / 0 obstacle / 0 出覆盖` 只针对该历史 capture 的 49×59、0.4 m 网格；不是连续空间证明，不是 VACANT 证明。
- 生产桥接的 stale/unknown fail-closed 测试通过（`bridge_discovery_target`），但 WP1 候选工件没有经过新鲜桥接。

---

## G. Code and Test Verification

### G.1 实际 diff

`git diff` 只涉及本任务声称的 3 个 tracked 文件：

- `src/vln/carla/north_w6_connector_search.py`：新增 `route_control` 常量导入、`COMMANDABLE_STEER_LIMIT_DEG`、`steering_cap_deg=min(...)`、hard failure 与 margin 使用 cap。默认 `SearchConfig`、半径网格、角度集、LAL/LALAL 生成逻辑均未改。
- `tests/vln/test_north_w6_alternative_connector.py`：`test_best_unknown_candidate_is_evidence_limited` 的总体分类由 `UNKNOWN` 改为 `INFEASIBLE_WITHIN_SEARCHED_FAMILY`，并断言 steering hard failure；原有 `known_obstacle_cell_count=0`、`outside_coverage_pose_count=0`、`unknown_cell_count>0`、`gap_unknown_cell_count>0`、`forward_only`、`footprint_validation`、`endpoint_footprint`、`alignment/entry compatibility` 断言全部保留。
- `tests/vln/test_cap15_02_03_scene_derived_planning.py`：原“≥1 几何可行 + alignment confirmed”改为“0 可行、0 alignment、INFEASIBLE_KINEMATICS>0、production_executable=False”，并保留 production blockers 断言。

### G.2 生产路径影响

- `evaluate_candidate` 是 `run_search` 对**所有**候选的唯一评估入口（`run_search` 内 eval 列表 + best/best_exact/representative 重评）；`north_w6_alternative_connector.evaluate_alternative_candidate`、`binding_preflight`、`targeted_observation` 等调用点都走同一函数，因此都受新门禁约束。
- `steering_cap_deg=min(scene 45°, 40.5°)` 只收紧；未发现通过阈值/容差放宽的代码。
- 没有发现仅在测试生效、生产路径不生效的分支。
- 残余不一致（P2）：`north_strip_w6_reassessment.evaluate_candidate` 是**另一个同名评估器**，仍用 `inputs.max_steer_rad`（默认 45°）和 `turn_metrics`，未改为 40.5°。它不在当前 live connector search 链上（调用方是 historical reassessment 脚本/测试），但属于未来可能绕过 40.5° 的路径，报告未提及。

### G.3 测试运行结果（本评审实际执行）

| 命令 | 结果 |
|---|---|
| `pytest tests/vln/test_cap18_wp1_actuator_feasibility.py -q` | **21 passed** |
| `pytest tests/vln/test_north_w6_alternative_connector.py tests/vln/test_cap15_02_03_scene_derived_planning.py -q` | **17 passed**（141.67 s） |
| `pytest tests/vln/test_north_w6_connector_search.py tests/vln/test_north_strip_w6_reassessment.py tests/vln/test_cap18_03_08_09_direction_support.py tests/vln/test_cap17_wp2_dynamic_target_bridge.py tests/vln/test_cap17_wp3_preflight_chain.py -q` | **59 passed** |
| 13 文件扩展集（含 eastward/topology/planning integration/restaging） | 启动后 14+ 分钟未完成，评审窗口内停止；未作为验收硬门槛 |

- 实施报告声称“12 个测试文件、192 passed”。本评审独立确认了其中 3 个最关键文件（新测试 + 2 个语义修改文件）和另外 5 个受影响文件的 **97 passed**；剩余重/慢测试未在窗口内全部复现。按原始任务“受影响模块回归而非全仓”的标准，这不构成失败，但 **192 这个总数未被独立完整复核**。
- 新测试质量：全部调用生产 `solve_lal`/`solve_lal_lal`/`evaluate_candidate`/`run_search`/`bridge_discovery_target`/`load_joint_connector_plan`，没有 mock 结果；覆盖 R3.10 拒绝、40.5° 精确边界、3.5125 拒绝、R3.52/R4.0 合法、负 leading/middle、位置/航向残差、默认族无法表达 +90、LR 完整终点、身份不匹配、occupancy 缺失/陈旧/UNKNOWN、覆盖不足、UNKNOWN≠CLEAR、null clearance 保留、真实障碍近距拒绝。测试与实现没有共用“错误假设”的迹象（精确边界用公式而非硬编码）。
- 未覆盖：转向速率/曲率阶跃可执行性；obstacle cell 的 0.2 m 间距；细网格搜索完整性；默认 SearchConfig 是否应并入 LR。
- 两个旧测试的语义修改判断：**修改原因成立**。
  - `test_best_unknown_candidate...`：被钉候选含 r2=3.00 m arc（45°），新门禁下 steering 先失败；总体分类改为 INFEASIBLE 是 hard-failure 优先级的结果。原“证据受限”信号仍全部断言，且 `test_unknown_never_becomes_feasible` 仍覆盖安全语义。
  - `test_real_geometry_with_documented_clear_occupancy_drives_the_chain`：独立复现该场景 16 个候选 = 8 OUTSIDE_GRID + 5 INFEASIBLE_KINEMATICS（42.274°>40.5°）+ 3 INFEASIBLE_GEOMETRY，0 可行；新门禁确实使原先的 Dubins r3.30 等候选失败。改为 fail-closed 断言是正确语义。唯一弱化：原测试中对 staging pose = measured Entry reference 的断言随 `geometric` 候选清空而被删除；该身份在其他测试有覆盖，但本测试不再直接验证。

---

## H. Git and Artifact Integrity

- branch/HEAD：`cap-learn-04-trajectory-to-skill` @ `7ee76eb`；与 `git_state_initial.txt`、`git_state_final.txt` 一致；评审时当前 HEAD 仍为 `7ee76eb`。
- 初始 tracked dirty：**18**；终态 **21**；新增仅：
  - `M src/vln/carla/north_w6_connector_search.py`
  - `M tests/vln/test_cap15_02_03_scene_derived_planning.py`
  - `M tests/vln/test_north_w6_alternative_connector.py`
- 初始 untracked：**369**；终态 **370**；新增仅 `tests/vln/test_cap18_wp1_actuator_feasibility.py`；**删除 0**（逐行集合比较：current − initial 只有该测试文件；initial − current 为空）。
- 既有 18 个 dirty tracked 文件均仍在；mtime 均早于 WP1 源修改（14:58）/A0（15:03）；没有 `git status` 新增/删除条目。`git stash list` 为空；`git reflog` 最后一次操作是 2026-12-24 的 commit，没有本轮 reset/checkout/clean 记录。
- WP2/WP3 工件：`joint_plan.json` mtime 14:11、`occupancy_capture.json` 13:47、`wp3-fresh-evidence/summary.json` 14:35，均早于 WP1 源修改/A0；`docs/evidence/cap-sim-loop-17/` 在初始和终态均为同一 untracked 目录条目；无覆盖证据。
- 局限：`git_state_initial.txt` 只记录文件名，不记录原有 dirty 文件的逐字 diff；因此“原有 dirty 内容逐字保留”只能由“无新增/删除条目 + mtime 早于本任务 + 无 stash/reset/reflog”支持，**不能从该基线文件独立证明逐字 hash 一致**。本评审未发现反证。
- 评审未做任何修复/清理；未修改用户 dirty/untracked 文件；未 commit/push。

---

## I. Findings

### P0
无。未发现伪造运行结果、伪造测试结果、为掩盖失败而放宽阈值、或把离线结果表述为在线停车成功的证据。

### P1（影响关键结论的可核查性/安全性，但不否定 WP1 离线几何与执行器修复的核心成立）

**P1-1 精确最小半径写错，且与自身结论矛盾。**
- 事实：报告/`wp1a_actuator_data_flow.md` 写 `3.0/tan(40.5°)=3.512455 m`；正确为 **3.5125486983 m**。
- 证据：`src/vln/carla/route_control.py:58-65`；独立计算；`tests/vln/test_cap18_wp1_actuator_feasibility.py:97,352-368`。
- 影响：3.5125 m 实际**低于**精确最小合法半径，故 40.5004° 被拒是正确的；报告“3.5125 非法”结论成立，但“精确边界 3.512455”错误且自相矛盾。代码/测试未使用错误值，故功能不受影响。

**P1-2 “全部 d1=0”与 B1 工件不符。**
- 事实：B1 JSON 可行候选 leading=0.0 有 21 条，leading=0.25 有 6 条。
- 证据：`artifacts/cap-sim-loop-18-wp1/lalal-90deg/b1_lalal_90deg.json` rows；独立重算。
- 影响：best 候选确为 d1=0；但“全部 d1=0”是错误陈述，且说明报告未完整核对 27 条可行候选。

**P1-3 “best / δ1 窗口”是粗网格结论，不是 LR 族全局结论。**
- 事实：B1 半径网格 3.5125/3.52/3.60/3.80/4.00/4.50/6.00，角度步长 5°；细网格（δ1 0.5° 步长，R1 3.5125–3.63，R2 3.5125–6.0，leading 0/0.25）找到 1569 条可行，δ1 99.5–116°，best δ1=103.5°、R1=3.63、R2=3.8、39.5719°、margin 0.9281°、8.84375 m。
- 证据：独立生产函数扫描（本评审）；B1 JSON 网格。
- 影响：WP1“存在合法路径”成立；但“best candidate”只是 B1 网格内 best，“δ1∈[100,115]”只是网格观测窗。报告应明确限定，或在下一阶段使用更细网格重选。

**P1-4 环境近失：足迹距 KNOWN_OBSTACLE cell 约 0.1846 m < 0.2 m。**
- 事实：候选足迹到 obstacle cell（中心约 (-7.794876,-19.228081)）最小距离约 0.1846 m；生产 `evaluate_candidate` 对 cell 只查相交，不查 0.2 m；`min_known_clearance_m=null`。原始 R3.1 计划到同一 cell 约 0.1394 m，同样通过。
- 证据：`occupancy_capture.json`；`north_w6_connector_search.py:1363-1385`；独立 SAT/多边形距离。
- 影响：`0 KNOWN_OBSTACLE` 不能读作“0.2 m clear”；环境安全未证明。报告已在 D/状态中声明 cell 级限制与陈旧证据，故这不是未披露的 WP1 回归；但应把该近失量化为明确的执行前阻断项。

**P1-5 A0 原始边界未逐位复现。**
- 事实：记录 `min_boundary_clearance_m=3.8476866`；A0 重算 `3.802828`；差 0.044859 m。harness provenance 已声明边界推导差异（wheel stop 3.723 等）。
- 证据：`joint_plan.json:463`；`a0_baseline_reproduction.json:33,67`；`search_harness.py:73-99`。
- 影响：A0 的求解器几何/转向/分类复现成立；但“原始基线”不是边界逐位复现。报告 A0 节只强调几何/分类，未突出该差异。

### P2（次要/文档/限定问题）

- **P2-1** 报告 C1 写 `0/89` 位姿出覆盖；生产/验证/独立复算均为 **0/90**（`poses_0p10m` 90 条，`sample_count=90`）。C1 md 自己写的是 0/90。
- **P2-2** 报告 D 写“0.05 m SAT 审计”；验证工件 `audit_station_count=1771`、`audit_step_m=0.05`，但 1771 站位覆盖 8.83 m，实际步长约 0.005 m；142,613 只在 0.005 m 采样（含 4 个重复 primitive 起点）下复现。实际审计更密，结论不受损，但标签错误。
- **P2-3** harness wheel stop provenance 用“5.406×2.38”旧车位尺寸；实际 target `2d3122ee...` 是 6.006×2.68，closed end x=4.023172。3.723 是保守代理，实际间隙约 4.1030 m；报告 3.8028 是代理值。保守，不影响“远离 closed end”，但 provenance 不准确。
- **P2-4** 70° 车辆物理记录来自 CAP-11 `cap-sim-loop-11-wp1-01` 的 `vehicle.dodge.charger`，不是本 WP3 场景 ego（WP3 `ego UNAVAILABLE`）。报告“CARLA 物理记录显示 ego ... 70°”应限定为历史同车型配置，不能外推为本轮在线物理。
- **P2-5** `north_strip_w6_reassessment.evaluate_candidate` 仍用 `inputs.max_steer_rad`（默认 45°），未改为 40.5°；不在当前 live connector search 链，但属于未来潜在的 45° 旁路。
- **P2-6** 候选有约 39.8056° 的曲率/转向阶跃；生产评估标记 `DISCONTINUOUS_CURVATURE_STEP`，报告 D 未在正文强调“静态门禁可行 ≠ 控制器可执行”。工件 schema 已写 NOT executable，但正文应同步。
- **P2-7** 没有 A0/A1/B1 的 stdout/stderr/命令日志；只有 JSON/脚本。评审通过独立重算验证了数值，但原始执行事件无法独立时间戳化。
- **P2-8** “WP3 北带 0.241 m 覆盖缺口”在可读 WP3 `REPORT.md`/`summary.json` 中未找到直接出处；候选 0/90 出覆盖可复算，但 0.241 这个数字本身无法独立追溯。
- **P2-9** best 选择是“margin 优先，再 path length，再 id”；报告只写“按 steering margin 选优”，省略了 path length tiebreak（结果本身一致）。
- **P2-10** `test_real_geometry_with_documented_clear_occupancy_drives_the_chain` 删除 staging pose = measured Entry reference 的断言；该身份在其他测试有覆盖，但本测试不再直接验证。

---

## J. Scope and Limitations

1. **本任务没有真实 CARLA 在线车辆运动验证**：没有 ego spawn、没有 `apply_control`、没有 `set_transform`、没有 Session/Permit/HMAC、没有 `parking.move`、没有 Taichu/Kernel 调用。A0/A1/B1 是离线生产函数重算；候选是离线几何工件。
2. **历史 occupancy 已过期**：capture 时间为 2026-12-26T05:45:41Z，TTL 900 s；评审时已显著超时。任何 `KNOWN_CLEAR/0 obstacle/0 unknown` 只代表该历史 capture 的 0.4 m 网格范围，不代表当前场景。
3. **0.4 m cell 不是连续 clearance**：`0 KNOWN_OBSTACLE` 只表示足迹不与 obstacle cell 相交；独立补算显示足迹距一个 obstacle cell 约 0.1846 m（<0.2 m）。连续障碍几何 clearance、真实 VACANT、真实可通行性均未建立。
4. **`min_known_clearance_m=null` 必须保持 null**：这是“已知障碍多边形表为空”的缺失，不是“通过 clearance”。报告在工件中保留 null，正确。
5. **候选只在实验 SearchConfig 下可被生产 `run_search` 发现**：默认 SearchConfig 仍不能表达 +90°（LALAL 默认角度集和不匹配；LAL 半径 3.0–3.2 需要 43–45°）。是否把 LR 角度集/≥3.52 m 半径并入默认配置，是下一阶段的决策项，不是本轮已完成内容。
6. **“best”是网格内 best**：细网格可找到 1569 条可行、更好 margin 的候选；报告未声明全局最优。评审不把“best”接受为全局最优。
7. **无原始执行日志**：无法独立证明 A0/A1/B1 在何时由谁执行；只能说工件的数值与生产函数当前行为一致，且 mtime 与报告时间线相符。
8. **70° 物理记录不是本场景 ego 记录**：WP3 snapshot ego UNAVAILABLE；该记录是 CAP-11 历史配置。物理转向响应未验证。
9. **曲率阶跃/转向速率未验证**：静态 40.5° 门禁通过，不代表控制器可跟踪该 S 形（39.8° 阶跃）；需要真实运动或速率约束分析。
10. **未评审 WP1 之外的内容**：不评审整体架构、Agent-Kernel、Continuous Skill Learning、下一阶段设计。
11. **未运行全仓 pytest**：按原始任务“受影响模块回归”标准，本评审运行了新测试 + 2 个修改测试 + 5 个受影响文件（97 passed）；剩余重测试未在窗口内完成；192 总数未独立完整复核。

---

## K. Final Acceptance Matrix

| 原始 WP1 要求 | 实施报告声明 | 独立证据 | 评审结果 | 证据路径 |
|---|---|---|---|---|
| WP1-A 追踪 45°/0.9/40.5°/L/κ | 45° 模型常数、0.9 软件钳位、40.5° 有效上限、L=3.0 | 源码 `route_control.py:58-65`；parking/entry/pure pursuit 钳位；公式一致 | **PASS（结论）** | `src/vln/carla/route_control.py`；`wp1a_actuator_data_flow.md` |
| WP1-A 精确最小半径 | 3.512455 m | 正确 3.5125486983 m；3.5125 需 40.500392° 非法 | **PARTIAL（P1 数值错误，功能正确）** | 独立计算；新测试 `R_COMMANDABLE` |
| WP1-A 70° 物理记录 | ego dodge charger 前轮 70° | 真实记录但属 CAP-11；本场景 ego UNAVAILABLE；无 physics 写 | **PARTIAL（P2 外推过度）** | `vehicle_configuration.json`；WP3 `summary.json` |
| WP1-A 原搜索器 45° 不一致 | 原 `evaluate_candidate` 用 `w6.max_steer_rad=45°` | diff 证实；新 gate 只收紧 | **PASS** | `north_w6_connector_search.py` diff |
| WP1-B A0 基线复现 | 几何逐位、87 位姿、新分类 INFEASIBLE | 几何/转向/分类/87 位姿全部复现；边界 3.8028 vs 3.8477 差异 | **PASS（几何/分类）；PARTIAL（边界）** | `a0_baseline_reproduction.json`；`joint_plan.json` |
| WP1-B A1 半径扩展 | short 全负 leading；long 33.4–36.7 m 全不可行；3.5125 40.5004 | 逐行复算一致 | **PASS** | `a1_lal_radius_expansion.json` |
| WP1-B B1 枚举/拒绝 | 5145/54/27/27；2078/3013；27 条仅转向 | 逐项复算一致 | **PASS（固定网格）** | `b1_lalal_90deg.json` |
| WP1-B B1 唯一 LR 族 | LL/RL 不可能，RR 大环 | LL/RL 几何证明；RR 粗扫 225 生成 0 可行 | **PASS（测试范围）** | 独立推导/扫描 |
| WP1-B B1 可行窗/best | δ1∈[100,115]，全部 d1=0，best R3.60/4.50 | 网格内可行 100–115；细网格 99.5–116；leading 0.25 有 6 条；best 非全局 | **PARTIAL（P1）** | B1 JSON；独立细网格 |
| WP1-C1 staging | 直接可行，未触发；无人工中间位姿；0/89 出覆盖 | 实验 LR 下直接可行；0/90 出覆盖；0.241 未追溯 | **PASS（限定）；P2 数字** | C1 md；独立 90/1771 审计 |
| WP1-C 生产代码修复 | `min(45°,40.5°)` 门禁；默认网格未动 | diff 证实；所有 run_search 候选经过；调用点一致 | **PASS** | `north_w6_connector_search.py` |
| WP1-C 旧测试语义 | 2 个测试更新 | 修改原因成立；证据信号保留；staging 断言弱化 | **PASS（P2 弱化）** | 2 个测试 diff |
| WP1-D 候选几何/转向 | 90 位姿、8.8257 m、39.8056°、margin 0.6944° | 独立重解残差 ~1e-15；90 位姿；max 39.805571°；margin 0.694429°；归一化 0.884568 | **PASS** | 独立求解；`wp1d_independent_validation.json` |
| WP1-D 足迹/occupancy | 142,613 SAT；0/0/0；3.8028 m；null | 0.005 m 1771 站位复现 142,613/0/0/0；3.8028 为 wheel-stop 代理；null 保留 | **PASS（cell 级）；P1 环境近失** | 独立 SAT；capture |
| WP1-D provenance | target/snapshot/scene/map/occupancy 一致 | 全部一致；wheel stop 尺寸 provenance 不符（保守） | **PASS（P2 provenance）** | 候选 JSON；targets/summary |
| WP1-E 新测试 | 21 passed | 21 passed；生产函数；无 mock | **PASS** | `test_cap18_wp1_actuator_feasibility.py` |
| WP1-E 12 文件 192 passed | 192 passed | 3 个关键 + 5 个受影响文件 97 passed；剩余未在窗口完成 | **PARTIAL（未完整复核）** | 测试输出 |
| Git/工件保护 | 18/369 → 21/370；删除 0；仅 3+1 新增 | 集合比较一致；HEAD/stash/reflog/mtime 支持；逐字 hash 不可证 | **PASS（逐字内容不可证）** | `git_state_initial/final` |
| 真实在线运动 | 明确未执行 | 确认无 CARLA/Kernel/运动 | **PASS（边界声明）** | 报告 §G；本评审只读 |

---

## L. Final Verdict and Rationale

**唯一结论：`ACCEPTED_WITH_NOTES`。**

理由：

1. **原始 WP1 离线任务的核心目标已达成且有独立证据**：40.5° 门禁真实进入生产 `evaluate_candidate`，且只收紧；A0/A1/B1 的求解器、枚举、拒绝统计与分类可由生产函数独立重算；最佳候选的几何、静态转向、cell 级足迹与 provenance 可由独立实现复算。
2. **不选 `ACCEPTED`**：报告存在多处与原始工件不一致的数值/陈述（3.512455、全部 d1=0、0/89、0.05 m、wheel stop 尺寸、70° 外推、best 全局性），且环境证据未证明（陈旧 occupancy、0.1846 m obstacle-cell 近失、null clearance、曲率阶跃未验证）。这些不是全部“次要”，其中 P1-1/P1-2/P1-3/P1-4 需要明确修正或限定。
3. **不选 `REQUIRES_FIX`**：没有发现关键实现错误或虚假可行性。门禁逻辑、测试行为、候选几何/静态转向均独立成立；错误主要集中在报告/派生值/网格完整性/环境边界，且实施报告已把最终状态定为 `OFFLINE_PATH_FOUND_NEEDS_ENVIRONMENT_EVIDENCE`，没有把离线结果冒充在线成功。可在不改变核心实现的前提下修正报告并进入下一阶段（新鲜 occupancy + 更细网格 + 真实运动授权）。
4. **不选 `BLOCKED`**：关键原始工件、WP3 数据、源码、测试均存在，A0/A1/B1 可独立复现；没有缺少完成离线验收所必需的材料。

**验收含义**：本结论接受 WP1 的“离线几何与执行器约束修复 + 存在合法实验配置路径”的结论；**不接受**“该候选当前环境安全、可在线执行、可完成停车、VACANT 成立或默认生产搜索已具备该能力”。下一阶段应以新鲜 occupancy、更细 LR 网格、连续 clearance/转向速率验证和真实运动授权为前提。
