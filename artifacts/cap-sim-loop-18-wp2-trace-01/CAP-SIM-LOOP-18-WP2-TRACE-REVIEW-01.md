# CAP-SIM-LOOP-18-WP2-TRACE-REVIEW-01
# Independent Execution, Source & Runtime Evidence Verification

- 评审对象：`artifacts/cap-sim-loop-18-wp2-trace-01/CAP-SIM-LOOP-18-WP2-TRACE-01.md`
- 评审模式：READ_ONLY_INDEPENDENT_REVIEW
- 日期：2026-12-26
- 范围：仅判断 TRACE-01 是否真实、准确、完整完成原始任务；不实施 WP2 修复，不扩展架构评审
- 副作用：本评审未修改源码、测试、配置或既有工件；未启动/停止 CARLA、Taichu、Agent-Kernel；未创建 Session/Permit/HMAC；未调用 parking.move；未执行车辆运动。除本评审报告外未写入仓库。

---

## A. Executive Verdict

**最终结论：`REQUIRES_FIX`。**

TRACE-01 的核心根因判断大体成立：

- LR 过摆组合没有进入默认 `SearchConfig` 网格；
- 场景链的 LALAL_LR 分支是反号小角分割（几何上属 RL 型），不是真正的过摆 LR；
- 默认半径档包含 3.00/3.50，低于 40.5° 对应的合法下限；
- `evaluate_candidate` 的 obstacle-cell 审计只查相交、不查 0.2 m 间距；
- 曲率阶跃只记录、不是硬失败，控制器也没有转向率约束。

但报告存在**关键调用链与预算事实错误**，当前不能按“完整生产调用链追踪”验收：

1. 报告称 `cap12030703303b_w6_connector_search.py:78` 是“仓库内唯一 `run_search` 调用者”。**错误**：`src/vln/skills/builtin.py:470` 的 `vln.connector.analytic` 生产技能也调用 `run_search`，且其 `config` 输入可以传入自定义 `SearchConfig`。
2. 报告称“CLI 中无 `plan_scene_derived_parking` 调用”。**错误**：`scripts/carla_cap15_02_04_01_live_scene_planning.py:475/545/614` 明确调用 `plan_scene_derived_parking`。
3. 报告把 `plan_joint_scene` 定位在 `scene_approach_planning.py:2546`。**错误**：`plan_joint_scene` 定义在 `src/vln/carla/joint_parking.py:902`；`scene_approach_planning.py:2532` 是 `plan_scene_approach`。
4. 报告称“场景链每次规划 `MAX_CANDIDATES=80`”。**不准确**：`plan_joint_scene`/`plan_scene_derived_parking` 默认 `max_candidates=60`；80 是 `plan_scene_approach` 的硬上限，且 `plan_scene_approach` 会在**评估前**按生成顺序截断候选（`scene_approach_planning.py:2614-2618`）。这会遗漏候选，报告未提及。
5. 报告未指出 `plan_joint_scene` 实际强制 `include_lead_in_families=True`（`joint_parking.py:957`），因此场景链的 LALAL_LR 分支是**启用**的，只是其几何为 RL 型；报告“仅当 ...=True”的表述容易让读者误以为该分支默认关闭。
6. 报告没有使用原始运行工件。TRACE-01 目录只有报告本身；0.1846 m 虽经本评审独立复算成立，但报告没有自己的原始计算/轨迹/occupancy 工件，也没有按任务要求给出 `INSUFFICIENT_ORIGINAL_RUNTIME_EVIDENCE` 清单。
7. 工作区保护记录不完整：只记录 tracked dirty=21，未记录 untracked=370，未做结束状态复核。

因此：**源码追踪大部分方向正确，但不是完整、准确的“生产调用链追踪”；需要修正后才能关闭 TRACE-01。**

---

## B. Worktree Protection Verification

| 时点 | HEAD | branch | tracked dirty | untracked |
|---|---|---|---|---|
| 评审开始 | `7ee76eba8536b02324fc698e15e074709a5388d0` | `cap-learn-04-trajectory-to-skill` | 21 | 370 |
| 评审结束 | `7ee76eba8536b02324fc698e15e074709a5388d0` | `cap-learn-04-trajectory-to-skill` | 21 | 370 |

- `git stash list` 为空。
- 本评审唯一写入：`artifacts/cap-sim-loop-18-wp2-trace-01/CAP-SIM-LOOP-18-WP2-TRACE-REVIEW-01.md`。`artifacts/` 在评审开始时已是 untracked 目录，因此顶层 untracked 条目数仍为 370。
- 没有修改/删除既有文件；没有 reset/clean/stash/restore/checkout/commit/push。
- TRACE-01 报告自身只记录 tracked dirty=21，**未记录 untracked 数量，也未做结束状态复核**；这是原始任务“开始时记录 HEAD/branch/tracked dirty/untracked，结束时再次检查”的遗漏。

---

## C. Original Runtime Evidence Inventory

### C.1 实际找到的工件

| 工件 | 路径 | 数据类型 | 能证明什么 | 不能证明什么 |
|---|---|---|---|---|
| TRACE-01 报告 | `artifacts/cap-sim-loop-18-wp2-trace-01/CAP-SIM-LOOP-18-WP2-TRACE-01.md` | Markdown，仅报告 | GLM 的源码追踪声明 | 原始运行/几何计算本身 |
| WP1 A0 输出 | `artifacts/cap-sim-loop-18-wp1/baseline/a0_baseline_reproduction.json` | 离线运行 JSON | 原 R3.10 几何、44.0608°、87 位姿、新门禁分类 | 当前 CARLA 场景 |
| WP1 A1 输出 | `artifacts/cap-sim-loop-18-wp1/lal-radius-expansion/a1_lal_radius_expansion.json` | 离线运行 JSON | 合法半径扩展/拒绝原因 | 生产默认搜索 |
| WP1 B1 输出 | `artifacts/cap-sim-loop-18-wp1/lalal-90deg/b1_lalal_90deg.json` | 离线运行 JSON | 5145 枚举、54 生成、27 可行、27 不可行、拒绝统计 | 网格外候选 |
| WP1 新候选 | `artifacts/cap-sim-loop-18-wp1/independent-validation/cap18wp1_best_candidate.json` | 离线候选 JSON | LALAL_LR 4.5/3.6、90 个 0.10 m 位姿、离线身份 | 在线可执行性 |
| WP1 独立验证 | `artifacts/cap-sim-loop-18-wp1/independent-validation/wp1d_independent_validation.json` | 离线验证 JSON | 足迹、SAT、控制审计、142,613 相交 | 连续 clearance、VACANT |
| WP3 occupancy | `docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/cluster-01/occupancy_capture.json` | 真实 CARLA 采集的离线 occupancy JSON（历史） | 49×59、0.4 m、2474 clear/122 obstacle/295 unknown、captured_at | 当前 occupancy |
| WP3 目标记录 | `.../clusters/cluster-01/targets.json` | 离线目标记录 | target 2d3122ee、6.006×2.68、中心/朝向/多边形 | 当前 VACANT |
| WP3 旧计划 | `docs/evidence/cap-sim-loop-17/wp2-joint-plans/dyn-edd75145/joint_plan.json` | 离线计划 JSON | R3.10、87 位姿、44.0608°、FEASIBLE | 当前可执行性 |
| WP3 汇总 | `docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/summary.json`、`REPORT.md`、`wp3-fresh-evidence/summary.json` | 离线汇总 | scene/snapshot/map、ego UNAVAILABLE、target 状态 | 当前在线状态 |
| 生产源码 | `src/vln/carla/north_w6_connector_search.py`、`scene_approach_planning.py`、`joint_parking.py`、`joint_execution.py`、`dynamic_target_bridge.py`、`route_control.py` | 源码 | 调用链/门禁/几何算法 | 真实控制器响应 |
| 生产技能 | `src/vln/skills/builtin.py` | 源码 | 第三个 `run_search` 入口 `vln.connector.analytic` | 当前动态目标 CLI 是否使用该技能 |
| 测试 | `tests/vln/test_cap18_wp1_actuator_feasibility.py`、`tests/vln/test_north_w6_connector_search.py` 等 | 测试 | 单元行为 | 真实运行路径 |

### C.2 缺失项

- TRACE-01 自身**没有**原始计算工件、stdout/stderr、命令日志、候选明细或 occupancy 复算输出；其 0.1846 m 与 27 条可行候选没有在本目录留下可追溯计算记录。
- **没有真实 CARLA 在线运动数据**：没有 ego spawn、没有 apply_control、没有 session/permit、没有轨迹执行日志、没有传感器反馈。
- **没有新鲜 occupancy**：WP3 capture 时间为 2026-12-26T05:45:41Z，TTL 900 s；评审时已过期。
- **没有 TRACE-01 的 end-state 工作区记录**（untracked/end check）。
- 没有 `INSUFFICIENT_ORIGINAL_RUNTIME_EVIDENCE` 清单；但仓库中实际存在可复算的 WP1/WP3 离线工件，故本评审可以独立复核 0.1846 m 和 27 条可行，而不是完全无证据。

### C.3 证据分类（必须区分）

| 类别 | 本任务实际有什么 | 能证明什么 | 不能证明什么 |
|---|---|---|---|
| 源码证据 | `north_w6_connector_search.py`、`scene_approach_planning.py`、`joint_parking.py`、`joint_execution.py`、`dynamic_target_bridge.py`、`route_control.py`、`skills/builtin.py` | 调用链、门禁、几何算法、预算/截断代码 | 真实运行路径是否被调用；真实控制响应 |
| 单元测试证据 | WP1 新测试（21 passed，前序任务）；TRACE-01 未新增测试 | 指定输入下的代码行为 | 真实生产路径；真实车辆 |
| 离线运行证据 | WP1 A0/A1/B1 JSON、候选 JSON、WP3 occupancy/target/joint_plan（历史采集） | 离线几何/静态转向/cell 级足迹；27 条可行；0.1846 m | 当前 occupancy、连续 clearance、VACANT、在线运动 |
| 真实 CARLA 在线证据 | **NONE** | 无 | 真实 ego、真实控制器跟踪、真实碰撞/停车 |

TRACE-01 的核心结论主要建立在**源码证据 + WP1 离线事实**上；没有任何真实 CARLA 在线证据。0.1846 m 虽由本评审从离线工件复算成立，但 TRACE-01 自身没有留下该离线计算工件。

---

## D. Independent Execution Reconstruction

### D.1 真实可确认的执行链

**当前动态目标生产 CLI（`scripts/carla_cap08c02_live_parking.py`）**

1. 非 bay03 目标必须提供 `--joint-connector-plan`：`scripts/carla_cap08c02_live_parking.py:4710-4714`。
2. 运行时装载计划：`:6159-6169`，调用 `load_joint_connector_plan`。
3. 计划装载校验：`src/vln/carla/joint_execution.py:292`；`JointConnectorExecutionPlan.__post_init__`（:86-118）检查：
   - start pose 位置 ≤0.05 m、heading ≤1.0°；
   - staging pose 位置 ≤0.05 m、heading ≤1.0°；
   - `terminal_kind` 必须为 LINE/ARC 且与轨迹终段一致。
4. 动态目标身份门禁：`src/vln/carla/dynamic_target_bridge.py:605-609`，`candidate_id.split(":",1)[0] == bridged.bay_id`。
5. 计划本身是**离线生成**的；当前动态目标 CLI 不调用 `run_search`、`plan_scene_derived_parking` 或 `plan_joint_scene`。

**离线生成侧**

- `scripts/cap12030703303b_w6_connector_search.py:78` 调 `run_search`，是离线研究脚本。
- `src/vln/skills/builtin.py:470` 的 `skill_connector_analytic` 也调 `run_search`；注册为 `vln.connector.analytic`（`builtin.py:986-1019`），输入可提供 `config`（object），因此可传入自定义 `SearchConfig`。这是 TRACE-01 未列的**第三个**生产源码入口。
- `scripts/carla_cap15_02_04_01_live_scene_planning.py:475/545/614` 调 `plan_scene_derived_parking`，是场景规划 CLI；TRACE-01 称“CLI 中无”不成立。

**场景规划链**

- `plan_scene_derived_parking`：`scene_derived_planning.py:975`。
- `plan_joint_scene`：`joint_parking.py:902`；它调用 `plan_scene_approach`（`joint_parking.py:950`），并**强制** `include_lead_in_families=True`（`joint_parking.py:957`）。
- `plan_scene_approach`：`scene_approach_planning.py:2532`；默认 `max_candidates=MAX_CANDIDATES=80`（:2537），但 `plan_joint_scene`/`plan_scene_derived_parking` 默认传 **60**（`joint_parking.py:911`、`scene_derived_planning.py:979`）。
- `default_connector_families`：`scene_approach_planning.py:815`。
- `build_connector_candidates`：`:1001`；`evaluate_candidate`：`:2167`。

### D.2 离线/在线边界

- 动态目标 CLI 的执行链是“**离线计划文件 → 装载/身份校验 → Alignment/Entry 执行**”；计划生成与车辆执行分离。
- TRACE-01 把 LR 能力落在离线生成侧求解器，这个判断正确。
- TRACE-01 没有证明任何计划是由哪一次真实运行生成、由哪一次真实 CLI 装载；它只有源码和“已知基线事实”，没有 WP2 runtime trace。
- 没有真实 CARLA 在线运动；没有证明该计划在车辆上被跟踪。

---

## E. Independent Source Verification (Q1–Q5)

### Q1 生产调用链

| 报告声明 | 独立核验 | 结论 |
|---|---|---|
| 动态目标非 bay03 强制 `--joint-connector-plan` | `carla_cap08c02_live_parking.py:4710-4714` 证实 | **CORRECT** |
| 运行时 `load_joint_connector_plan` | `:6159`；`joint_execution.py:292` | **CORRECT** |
| 计划 start/staging 0.05 m、terminal_kind | `joint_execution.py:51-54,86-118` | **CORRECT** |
| `joint_plan_identity_matches` 身份门禁 | `dynamic_target_bridge.py:605-609` | **CORRECT** |
| `run_search` 唯一调用者为 `cap12030703303b...:78` | `src/vln/skills/builtin.py:470` 也调用；注册为 `vln.connector.analytic` | **FALSE** |
| 场景链 CLI 无 `plan_scene_derived_parking` | `scripts/carla_cap15_02_04_01_live_scene_planning.py:475/545/614` 调用 | **FALSE** |
| `plan_joint_scene` 在 `scene_approach_planning.py:2546` | 实际定义在 `joint_parking.py:902`；`scene_approach_planning.py:2532` 是 `plan_scene_approach` | **WRONG LINE** |
| 当前动态 CLI 不经过 scene plan | `carla_cap08c02_live_parking.py` 只装载 joint plan，未调 scene plan | **CORRECT** |

**Q1 结论：PARTIALLY_SUPPORTED。** 动态目标主链判断正确；但“唯一调用者”和“CLI 无 scene plan”是事实错误，且遗漏了 `vln.connector.analytic` 这个可传入自定义 SearchConfig 的生产技能入口。

### Q2 搜索配置与约束

| 报告声明 | 独立核验 | 结论 |
|---|---|---|
| 默认 `lal_radii_m=(3.00..3.20)`，43.15–45.00° | `north_w6_connector_search.py:750`；`atan(3/R)` | **CORRECT** |
| 默认 `lal_lal_radii_m=(3.00,3.50,4.50,6.00)`；3.00/3.50 非法 | `:752`；3.5→40.601° >40.5 | **CORRECT** |
| 默认 12 组 LALAL 角度；LR 三组和均为 −105°，无过摆 | `:754-767` | **CORRECT** |
| 40.5° 由 `evaluate_candidate` 强制执行 | `north_w6_connector_search.py:1319-1336` | **CORRECT** |
| `run_search` 生成侧最小半径仍按 3.0（45°） | `run_search:1625-1627`；`min_legal_radius_m=3.0` | **CORRECT** |
| 场景链每次 `MAX_CANDIDATES=80` | 实际 joint/scene-derived 默认 **60**；80 是 `plan_scene_approach` 上限；`plan_scene_approach:2614-2618` 在评估前截断 | **INACCURATE / OMITTED** |
| `run_search` 无预算、无首可行即停 | `run_search` 全枚举；`_candidate_sort_key` 全排序 | **CORRECT** |
| “3.5125 m 命令下限” | 精确合法下限为 **3.5125487 m**；3.5125 需 40.5004°，仍非法 | **PRECISION ERROR** |

**Q2 结论：PARTIALLY_SUPPORTED。** 默认角度/半径与 40.5° 传递正确；但候选预算与截断逻辑被错误概括，且 3.5125 不是严格合法值。

### Q3 LR connector 生成能力

| 报告声明 | 独立核验 | 结论 |
|---|---|---|
| `solve_lal_lal` 全参数化，支持 LR | `north_w6_connector_search.py:498-577`；任意 start/target/角度/半径/leading | **CORRECT** |
| 默认 `run_search` 不生成过摆 LR | 默认角度集无 δ1>90°、和=+90° 的组合；B1 工件 5145 次中 LR 仅在实验配置 | **CORRECT** |
| 场景链 LALAL_LR 分支仅当 `include_lead_in_families=True` | `joint_parking.py:957` 强制 True；分支实际启用 | **PARTIAL / MISLEADING** |
| 场景链 LR 角度 `delta1=-delta*fraction`，几何属 RL 型 | `scene_approach_planning.py:898-928`；+90° 时 delta1 为负、delta2 为正 | **CORRECT** |
| 场景链 LR 半径含 rmin=3.0（非法） | 半径对 (rmin,rmin)、(rmin,1.5rmin)、(1.5rmin,rmin)、(1.5rmin,1.5rmin) | **CORRECT** |
| 无族优先级/提前终止导致遗漏 | `plan_scene_approach` 有 `max_candidates` 生成顺序截断；`run_search` 无 | **OMITTED / MISLEADING** |
| 标签与实际几何一致 | 场景 branch 标签 `LALAL_LR`，实际负/正角为 RL 型；报告已指出 | **CORRECT** |

**Q3 结论：PARTIALLY_SUPPORTED。** “过摆未进入默认网格”成立；但场景链分支实际启用、预算截断存在，且 `vln.connector.analytic` 可通过输入 config 生成 LR，报告未覆盖。

### Q4 候选评估与安全约束

| 约束 | 源码 | 独立核验 | 结论 |
|---|---|---|---|
| 最大转向 >40.5° 硬失败 | `north_w6_connector_search.py:1319-1336` | 生产评估对 3.5125/3.50 等拒绝 | **CORRECT** |
| 起终位姿残差 | `evaluate_candidate` start/end + tolerances；`joint_execution.py:86-118` | 1e-6 / 0.08 / 0.15 / 2°；joint plan 0.05 m、1° | **CORRECT** |
| 完整 footprint | `PARKING_FOOTPRINT` 5.006×1.88；`_cell_intersection_summary` | 0.4 m cell 矩形 SAT | **CORRECT** |
| KNOWN_OBSTACLE 相交硬失败 | `:1373-1376` | 只判相交 | **CORRECT** |
| UNKNOWN/出覆盖降级 UNKNOWN | `:1369-1385` | 不是 FEASIBLE | **CORRECT** |
| 0.2 m 间距仅对障碍多边形与 wheel_stop/west_wall | `:1389-1465` | 正确 | **CORRECT** |
| `min_known_clearance_m=null` | `:1348-1352,1534` | known_obstacles 为空时 None | **CORRECT** |
| Joint Plan 装载/身份门禁 | `joint_execution.py:86-118`；`dynamic_target_bridge.py:605` | 正确 | **CORRECT** |

**Q4 结论：SUPPORTED。**

### Q5 0.1846 m 间距与曲率连续性

**A. 障碍物间距**

- 独立复算（本评审，使用 WP1 候选 `cap18wp1_best_candidate.json` + cluster-01 occupancy）：
  - 5.006×1.88 完整 footprint；
  - 122 个 `KNOWN_OBSTACLE` cell，使用 cell 的 0.4 m 矩形边界，不是只比较中心；
  - 0.1 m 的 90 个候选位姿：最小距离 **0.1845871770 m**，位于位姿 (-9.031405,-19.864457,-67.7273°)，最近 cell 中心 (-7.794876,-19.228081)；
  - 0.005 m 密集采样 1767 个位姿：最小距离 **0.1845627097 m**，**0 次 cell 相交**；采样加密没有发现更近或碰撞。
  - 旧 R3.1 计划 87 位姿：最小距离 **0.1393914565 m**，同样 0 相交。
- 结论：**0.1846 m 可独立复现**；它确实小于 0.2 m。候选仍通过评估，是因为：
  - `evaluate_candidate` 对 obstacle **cell** 只检查 footprint 与 cell 是否相交（`:1373-1376`）；
  - 0.2 m 只用于 `w6.known_obstacles` 多边形、wheel_stop、west_wall（`:1389-1465`）；
  - 本场景 `known_obstacles=()`，所以 `min_known_clearance_m=null`。
- 因此 **cell 不相交 ≠ 满足 0.2 m 安全间距**；TRACE-01 对这一点的根因描述正确。

**B. `min_known_clearance_m=null`**

- 源码：`min_known` 初始 None，只有 `w6.known_obstacles` 非空才会被赋值（`north_w6_connector_search.py:1348-1352`，`:1534`）。
- WP1 候选 JSON 与独立验证 JSON 均为 null；报告正确说明“无已知障碍多边形，不是 clearance PASS”。

**C. 曲率连续性**

- 候选 primitives：ARC R3.6 +105° → LINE 0.8655 m（+15°）→ ARC R4.5 −15° → LINE 0.1848 m。
- 曲率序列：+0.2777778 / 0 / −0.2222222 / 0；`curvature_step_deg=39.8056°`。
- `evaluate_candidate` 的 `steering_continuity` 仅写 `DISCONTINUOUS_CURVATURE_STEP` note（`:1505-1515`），**不是 hard failure**；分类仍可为 FEASIBLE。
- `pure_pursuit_command` 只做 ±0.9 幅值钳位，无 rate/slew 约束（`route_control.py`、`parking_control.py`、`entry_control.py` 中未发现 rate/slew）。
- 没有 clothoid/spiral/transition primitive；`rg` 未命中相关实现。
- 结论：**静态几何可行 ≠ 控制器可跟踪**；TRACE-01 的“仅记录、非硬失败、可执行性 UNKNOWN”正确。

**Q5 结论：SUPPORTED（几何/语义）；但 TRACE-01 自身没有留下原始计算工件，0.1846 是由本评审从 WP1 原始数据复核的。**

---

## F. Independent Geometry Recalculation

### F.1 Footprint / KNOWN_OBSTACLE cell / 最小距离

- 候选：`LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0_dyn-edd75145_mouth_s+0.000_l-0.100`。
- Footprint：5.006×1.88 m（半长 2.503、半宽 0.94）。
- Occupancy：cluster-01，49×59，0.4 m；122 个 KNOWN_OBSTACLE cell。
- 0.1 m 位姿：90 个；最小 footprint→cell 距离 **0.1845871770 m**。
- 0.005 m 密集位姿：1767 个；最小距离 **0.1845627097 m**；0 相交。
- 旧 R3.1：87 位姿；最小距离 **0.1393914565 m**；0 相交。
- 结论：0.1846 m 数值稳定；采样密度未漏掉碰撞；但 <0.2 m，且 0.2 m 不覆盖 cell。

### F.2 0.2 m 约束覆盖

- `footprint_intersects_known_obstacle_cell`：仅相交硬失败。
- 0.2 m：`w6.known_obstacles` 多边形、wheel_stop、west_wall。
- `known_obstacles` 为空 → `min_known_clearance_m=null`。
- 结论：当前候选的“0 KNOWN_OBSTACLE”只表示 0 个 obstacle cell 相交；不能解释为 0.2 m clearance。

### F.3 曲率阶跃

- ARC/LINE 关节处转向从 0 到 39.8056°，再从 39.8056° 到 0；arc2 处 0 到 33.6901°；最大阶跃 39.8056°。
- `curvature_step_deg`/`steering_continuity` 仅记录；无硬拒绝。
- 控制器无转向率/连续性限制；无 clothoid/transition primitive。
- 结论：控制器可跟踪性 **UNKNOWN**；需要真实运动或转向率约束验证。

### F.4 无法复算/无法证明

- 真实 CARLA 当前 occupancy：无新鲜 capture。
- 真实 VACANT：无。
- 真实车辆跟踪、转向响应、碰撞：无在线运动数据。
- 真实 WP2 执行 trace：TRACE-01 目录无 trace/日志；本评审只能验证离线 WP1 数据与源码。

---

## G. GLM Report Defects

### G.1 错误事实

1. **“仓库内唯一 `run_search` 调用者”错误。**
   - 报告：`CAP-SIM-LOOP-18-WP2-TRACE-01.md:28`。
   - 反证：`src/vln/skills/builtin.py:470` 的 `skill_connector_analytic` 调 `run_search`；注册为 `vln.connector.analytic`（`builtin.py:986-1019`），`config` 输入可传入 `SearchConfig`。
   - 影响：Q1/Q3 的“唯一/两套入口”结论不完整；技能入口可以在调用方提供 config 时生成 LR，虽然默认 `_connector_config` 仍是 `SearchConfig()`。

2. **“CLI 中无 `plan_scene_derived_parking` 调用”错误。**
   - 报告：`CAP-SIM-LOOP-18-WP2-TRACE-01.md:46`。
   - 反证：`scripts/carla_cap15_02_04_01_live_scene_planning.py:475/545/614` 调用。
   - 影响：至少有一个 live scene planning CLI 走该链；报告应区分“当前动态目标 CLI（carla_cap08c02_live_parking.py）”与“其他 live scene planning CLI”。

3. **`plan_joint_scene` 行号错误。**
   - 报告：`CAP-SIM-LOOP-18-WP2-TRACE-01.md:36` 写 `scene_approach_planning.py:2546 — plan_joint_scene`。
   - 实际：`plan_joint_scene` 在 `src/vln/carla/joint_parking.py:902`；`scene_approach_planning.py:2532` 是 `plan_scene_approach`。
   - 影响：计划生成侧调用链定位不准确。

4. **`MAX_CANDIDATES=80` 与预算截断描述不准确。**
   - 报告：`:57` 称“场景链每次规划 MAX_CANDIDATES=80”。
   - 实际：`plan_joint_scene`/`plan_scene_derived_parking` 默认 `max_candidates=60`（`joint_parking.py:911`、`scene_derived_planning.py:979`）；80 是 `plan_scene_approach` 的默认/上限（`scene_approach_planning.py:2537`）。
   - 更重要：`plan_scene_approach:2614-2618` 在**评估前**按生成顺序截断候选，`truncated=True`；报告未提及，Q2“候选是否被预算/排序/提前终止遗漏”没有回答完整。

5. **`include_lead_in_families=True` 的实际状态未说明。**
   - 报告：`:59` 称场景链 LALAL_LR“仅当 include_lead_in_families=True”。
   - 实际：`plan_joint_scene` 在 `joint_parking.py:957` **强制 True**；该分支在 joint/scene-derived 路径是启用的，只是其角度为负/正（RL 型）且半径含 rmin=3.0。报告没有指出“启用但几何不对”，容易让人误以为默认关闭。

6. **3.5125 m 精度错误。**
   - 报告多处称“3.5125 m 命令下限”（`:56`、`:76`、`:86` 附近）。
   - 精确：`3.0/tan(40.5°)=3.5125486983 m`；3.5125 m 需要 40.500392°，仍非法。报告建议的 `≥3.52 m` 是安全的，但“3.5125 是下限”不精确。

### G.2 过度推断 / 缺乏原始运行证据

- **0.1846 m**：报告称“评审独立补算证实”，但 TRACE-01 目录只有 Markdown，没有 footprint/cell/轨迹计算工件；本评审从 WP1 原始数据独立复算才确认 0.1846。报告自身的证据链不足。
- **“WP1 已实测 27 条通过”**：WP1 B1 JSON 确实有 27 条可行，但 TRACE-01 没有引用该 JSON 或给出候选明细；属于“已知基线事实”，不是本轮运行证据。
- **“LR 生产集成缺的只有两件事”**：对两个主网格成立，但遗漏 `vln.connector.analytic` 技能入口和场景链的预算截断；结论过强。
- **“场景链每次规划 MAX_CANDIDATES=80”**：把上限当默认，遗漏 60 与评估前截断。
- **“CLI 中无 plan_scene_derived_parking”**：至少一个 live scene planning CLI 调用，属于事实错误。
- **没有真实 CARLA 在线运动**：报告末尾有声明，但没有专门章节区分“源码证据 / 单元测试 / 离线运行 / 真实在线”；0.1846 和 27 条是离线证据。

### G.3 遗漏

- 遗漏 `src/vln/skills/builtin.py` 的 `run_search` 调用者。
- 遗漏 `scripts/carla_cap15_02_04_01_live_scene_planning.py` 的 `plan_scene_derived_parking` CLI 调用者。
- 遗漏 `plan_scene_approach` 的评估前截断逻辑。
- 遗漏 `plan_joint_scene` 的 `include_lead_in_families=True` 事实。
- 遗漏 untracked 数量和结束工作区复核。
- 未扫描 `artifacts/`/`docs/`，也没有列出 missing runtime evidence 清单。

---

## H. Original TRACE-01 Acceptance Matrix

| 原始要求 | TRACE-01 声明 | 独立证据 | 评审结果 |
|---|---|---|---|
| Q1 动态目标生产链 | `--joint-connector-plan` → `load_joint_connector_plan` → identity → execution | `carla_cap08c02_live_parking.py:4710/6159`；`joint_execution.py:86-118,292`；`dynamic_target_bridge.py:605` | **ACCEPTED_WITH_NOTES** |
| Q1 所有生产调用者 | `run_search` 唯一调用者；CLI 无 scene plan | 发现 `src/vln/skills/builtin.py:470`；`scripts/carla_cap15_02_04_01_live_scene_planning.py:475/545/614` | **REQUIRES_FIX** |
| Q2 默认 SearchConfig/角度/半径 | 3.00–3.20 全非法；3.50 非法；无过摆；12 组 | `north_w6_connector_search.py:748-767`；独立计算 | **ACCEPTED** |
| Q2 40.5° 传递 | `evaluate_candidate` cap=40.5；生成侧 3.0 | `:1319-1336`；`run_search:1625-1627` | **ACCEPTED** |
| Q2 候选预算/截断 | 场景链 MAX_CANDIDATES=80；无遗漏 | 实际默认 60；`plan_scene_approach:2614-2618` 评估前截断 | **REQUIRES_FIX** |
| Q3 `solve_lal_lal` LR 支持 | 全参数化 | `:498-577`；WP1 B1 27 条可行 | **ACCEPTED** |
| Q3 过摆未进入默认网格 | 默认角度无过摆；场景链 RL 型 | 默认配置；`scene_approach_planning.py:898-928` | **ACCEPTED_WITH_NOTES**（分支实际启用） |
| Q3 `include_lead_in_families` | 仅当 True | `joint_parking.py:957` 强制 True | **ACCEPTED_WITH_NOTES** |
| Q4 评估/安全约束 | 40.5、残差、footprint、cell、UNKNOWN、0.2m、null、joint plan | `north_w6_connector_search.py:1319-1465`；`joint_execution.py:86-118` | **ACCEPTED** |
| Q5 0.1846 m | 独立补算，仍 0 KNOWN_OBSTACLE | 本评审复算 0.184587 m（0.1m）/0.184563 m（0.005m），0 相交 | **ACCEPTED_WITH_NOTES**（报告自身无原始计算工件） |
| Q5 `min_known_clearance_m=null` | 无已知障碍多边形，不是 PASS | 源码 + JSON | **ACCEPTED** |
| Q5 曲率连续性与控制 | 仅记录、无 rate、无 clothoid、可执行性 UNKNOWN | `:1505-1515`；`route_control.py`；rg | **ACCEPTED** |
| 真实运行工件支持 | 使用“已知基线事实” | TRACE-01 目录无原始运行/计算工件；0.1846 由本评审从 WP1 数据复算 | **REQUIRES_FIX** |
| 工作区保护 | tracked dirty=21 | 未记录 untracked=370；无结束复核 | **REQUIRES_FIX** |
| 原始 TRACE-01 完整性 | ROOT_CAUSE_IDENTIFIED | 根因方向成立，但调用链/预算/证据链不完整 | **REQUIRES_FIX** |

---

## I. Final Verdict and Rationale

**最终结论：`REQUIRES_FIX`。**

- **源码追踪是否正确？** 部分正确。动态目标 CLI 的 `--joint-connector-plan` → 装载 → 身份门禁链正确；40.5°/半径/默认角度/评估约束/0.1846 m/曲率记录等核心事实正确。
- **原始运行证据是否充分？** 不足以支持“完整生产调用链追踪”。TRACE-01 只有 Markdown；没有原始计算、候选明细、occupancy 复算或执行日志；0.1846 m 和 27 条可行是 WP1 离线工件事实，不是 TRACE-01 自己生成的运行证据。本评审可以独立复算 0.1846 m，但这不能替代 TRACE-01 的证据链。
- **是否证明真实在线执行？** **没有。** 没有 CARLA 在线运行、没有 session/permit、没有 ego 控制、没有执行 trace。
- **是否证明真实车辆运动？** **没有。** 没有任何车辆运动或传感器反馈。
- **TRACE-01 是否可以关闭？** **暂不可以。** 需要修正：
  1. 补全 `run_search` 的所有生产调用者（至少 `vln.connector.analytic` 技能）并说明其 config 入口；
  2. 修正“CLI 无 `plan_scene_derived_parking`”的事实；
  3. 修正 `plan_joint_scene` 位置与 `include_lead_in_families=True` 的实际状态；
  4. 修正场景链候选预算（默认 60/上限 80）与评估前截断；
  5. 补上 untracked 数量与结束工作区复核；
  6. 为 0.1846 m 与 27 条可行提供原始计算/候选明细，或明确标注 `INSUFFICIENT_ORIGINAL_RUNTIME_EVIDENCE` 并列出缺失项。

**不建议 `ACCEPTED`**：存在关键事实错误与遗漏，不能称为完整调用链追踪。
**不建议 `ACCEPTED_WITH_NOTES`**：`run_search` 唯一调用者、CLI 无 scene plan、预算 80/60 与截断均属于 Q1/Q2 的核心结论，不是次要注释。
**不建议 `INSUFFICIENT_EVIDENCE`**：仓库中存在可复算的 WP1 原始离线工件，0.1846 m 和 27 条可行可独立验证；问题在报告准确性与完整性，而非完全没有证据。
**建议 `REQUIRES_FIX`**：根因方向可保留，但报告必须修正上述调用链、预算、工作区与证据链缺陷后才能关闭。
