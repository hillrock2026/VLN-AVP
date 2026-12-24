# CAP-SIM-LOOP-13-C1-R5 双轨工程报告

- 日期：2026-12-22
- 范围：Track A（RUN-05 Calibration Evidence RCA）+ Track B（Open-Scene Autonomous Parking Functional Trial）
- 约束遵守：未修改任何源码/既有工件；未重启服务；未运行 CARLA 运动、Kernel 会话或模型；未放宽阈值；新增内容仅写入 `artifacts/cap-sim-loop-13-c1-r5/` 与本报告。

## 1. Executive Summary

- **R5-A 根因**：RUN-05 的 calibration 执行与证据本身是真实的（284 可用样本，LEFT 134 / RIGHT 129，中位响应比 ≈1.0），但 pooled support envelope（`entry_reachability.py:1613` 使用 p10）把**每次换向后的 2–4 个 yaw 滞后 tick**（NEUTRAL、ratio 0.0007–0.131，共 20 个）计入总体，导致 p10=0.31499→12.757° < 20°。方向性证据已经排除了这些 tick（LEFT/RIGHT p10 0.8465/0.7392），所以 pooled 与 directional 结果自相矛盾。
- **次要根因**：在 1.8 m / 0.12 m/s 预算下总 tick 只有 300，每方向理论上限约 150，结构上达不到 200/方向；且 Entry 需求 40.121° 需要 p10≥0.9906，即使排除瞬态（steady p10=0.8483）也无法覆盖。
- **R5-B 最早阻塞**：开放场景目标没有生产 identity（`ProductionIdentityMapping` 只能引用已注册 `BAY_ENTITIES`，`automatic_target_grounding.py:208-673`）；已注册的 bay03 真实场景中，251 个 Entry 候选 **0 个 execution-ready**（preview clearance 0.015–0.151 m < 0.2 m；start heading error 10.954° > 5°；required steer 40.121°）。
- **当前系统能否生成真正可行的开放场景泊车方案**：**不能**（有真实证据支撑，见第 4 节）。发现层能产出候选，规划/SkillGraph 层已有实现，但缺“可执行 Entry + 开放目标 identity + 离线 route 驱动”三者中的至少两者。
- **最小下一步**：先做世界无关的 scene-route replay 适配器，对 CAP-18-03-06 真实场景中 3 个 CLEAR 开放目标跑联合规划，得到真实可行性结论（第 6 节）。

## 2. Phase 0 快照（只读）

| 项目 | 值 |
|---|---|
| Branch / HEAD | `cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5` |
| Git dirty | 585 项（494 ?? + 91 M，含 RUN-05 报告；运行前后 tracked 修改数 91 未变） |
| Agent-Kernel clone | `/home/gaosong/workspace/Agentic_Program/Agent-Kernel`，`git status --short` 为空，只读 |
| CARLA 2000 | `Carla/Maps/UndergroundCarPark`，PID 16644，0 actors，sync=True/0.05 |
| Taichu 8100 | `ZDTaichu5.0-9B` 正常，PID 17261 |
| Kernel 20000 | 监听，未使用（生产链自建 kernel_host） |

新增证据目录：`artifacts/cap-sim-loop-13-c1-r5/`（`r5a/reconstruction.json`、`r5a/reconstruct.py`、`r5b/wp3a_replay_reproduction.json`）。

## 3. Track A — RUN-05 Calibration RCA

### 3.1 独立重建方法与一致性

从 `alignment/kernel_bridge_transactions.live.jsonl` 的 300 条原始 telemetry 按生产公式重建（`steer=command.steer`；`Δyaw`；`curvature=yaw_rate/post_speed`；`ratio=|atan(WB·κ)|/MAX_STEER_EFF/|steer|`，WB=3.0，MAX_STEER_EFF=45°；p10=type-7 线性插值）。复算结果与生产摘要**逐位一致**：

| 量 | 生产 | 独立复算 |
|---|---|---|
| pooled n / p10 / p50 | 283 / 0.3149896 / 0.996338 | 283 / 0.31498963 / 0.99633775 |
| LEFT n / p10 / support | 134 / 0.846537 / 34.2847° | 134 / 0.84653680 / 34.28474° |
| RIGHT n / p10 / support | 129 / 0.739207 / 29.9379° | 129 / 0.73920732 / 29.93790° |
| support 公式 | p10 × 45° × 0.9 = ×40.5 | 同 |

按 6 个 transaction 重建：Approach `carla-02-r01-req-1945539`（5.4497 m）、Staging p00–p03（0.0400/1.1327/1.2846/0.2028 m）、Calibration `cap07b-03-cal-1946520-req`（300 records、1.6171 m、time_limit、0 collision）。全部 6/6 authorized、completed、stop_verified。

### 3.2 样本资格与方向

- 300 条：VALID 296，PARTIAL 4（全部在 cal_s0 起步近零速）；qualified FORWARD 284。
- pooled 可用 283（1 条比值无效）；LEFT 134，RIGHT 129（另 1 条比值无效），**NEUTRAL 20**。
- 逐步样本：cal_s0 34（含 4 PARTIAL）、s1–s6 各 36–37、cal_s7 32（time_limit 截断，maneuver 不完整）。
- 帧连续性：300/300 `frame_gap=1`，`dt=0.049968 s` 恒定；`received_utc` 连续。

### 3.3 pooled p10 的具体来源（29 条 ≤0.31499）

| step | 记录索引 | 位置 | Δyaw | ratio 范围 | 方向标记 |
|---|---|---|---|---|---|
| cal_s1 | 39–42 | 换向后 4 tick | +0.0066…−0.0104° | 0.0019–0.1532 | NEUTRAL/NEGATIVE |
| cal_s2 | 77–81 | 换向后 5 tick | −0.0068…+0.0191° | 0.0007–0.2862 | NEUTRAL/POSITIVE |
| cal_s3 | 116–118 | 3 tick | +0.0014…−0.0115° | 0.0199–0.1576 | NEUTRAL/NEGATIVE |
| cal_s4 | 154–157 | 4 tick | −0.0014…+0.0212° | 0.0171–0.2832 | NEUTRAL/POSITIVE |
| cal_s5 | 192–195 | 4 tick | +0.0039…−0.0139° | 0.0110–0.1611 | NEUTRAL/NEGATIVE |
| cal_s6 | 230–234 | 5 tick | −0.0043…+0.0244° | 0.0121–0.3149 | NEUTRAL/POSITIVE |
| cal_s7 | 268–271 | 4 tick | +0.0023…−0.0176° | 0.0290–0.2347 | NEUTRAL/NEGATIVE |

- 20 个 NEUTRAL 样本：ratio p10 0.0101、p50 0.0540、max 0.1313。
- 换向后前 3 tick 的 ratio 中位数 **0.0579**，之后稳态 **1.0088**（约 17 倍差）。
- 所有 29 条低值都出现在 7 次 steer 符号切换后的 3–5 tick 内，属于转向响应滞后，不是物理欠响应；稳态中位 ratio ≈1.0，p90≈1.09。

### 3.4 为什么 LEFT=134、RIGHT=129

- 1.8 m 距离预算 / 0.12 m/s = 15 s = 300 tick；8 maneuver 各约 38 tick（37.5 向上取整），每方向 4 maneuver 理论上限约 152。
- 扣除起步 4 个 PARTIAL、换向 NEUTRAL 20 个、方向不一致/无效等，得到 134/129。
- **在 0.12 m/s 下无论怎样分配 8 个 maneuver，每方向都不可能达到 200。**

### 3.5 容量与替代速度帽（离线计算，1.8 m 预算不变）

| speed cap | sim 时长 | 总 tick | 估计每方向 | ≥200/方向 |
|---|---|---|---|---|
| 0.12 | 15.0 s | 300 | 142 | 否 |
| 0.10 | 18.0 s | 360 | 170 | 否 |
| 0.09 | 20.0 s | 400 | 189 | 否 |
| 0.08 | 22.5 s | 450 | 213 | 是 |
| 0.075 | 24.0 s | 480 | 227 | 是 |
| 0.07 | 25.7 s | 514 | 243 | 是 |
| 0.06 | 30.0 s | 600 | 284 | 是 |

注：估计按本次 284/300 qualified、263/284 directional 比例外推；真实值需一次新的授权运行确认。

### 3.6 40.121° Entry 需求与 support 差距

- `target_demand.required_steer_deg=40.121`（来自 planning-only Entry 候选，无 execution-ready 候选）。
- support = p10 × 40.5°，要覆盖 40.121° 需要 **p10 ≥ 0.99064**。
- 实测：pooled p10 0.315；LEFT 0.847；RIGHT 0.739；稳态（去掉每步前 4 tick）p10 **0.8483** → 34.36°。
- 即：**即使完全排除换向瞬态，p10 支撑也达不到 40.121°**。这属于 Entry 需求/支撑定义的结构性差距，不是校准样本量问题。

### 3.7 最小修正提案（不改任何阈值）

| 方案 | 内容 | 离线预期 | 是否解决 |
|---|---|---|---|
| A. 总体样本修正 | pooled support 只用方向性合格样本（LEFT+RIGHT；排除 NEUTRAL 瞬态），或等价地在 pooled 中排除换向瞬态 | p10 0.7746 → support **31.37°**（>20°） | 解决 20° 门限；不解决 200/方向、不解决 40.121 |
| B. 速度帽 ≤0.08 m/s | 1.8 m 预算内延长采样窗口 | 450 tick，约 213/方向；瞬态占比 ~7.8%，p10≈steady 0.848 → **34.36°** | 解决 200/方向 + 20°；不解决 40.121 |
| C. 需求/规划修正 | Entry 规划给出 required steer ≤ ~34° 的执行就绪候选，或对 demand 覆盖定义做显式策略决策 | 取决于规划，不是校准参数 | 只有 C 能解决 40.121 覆盖 |

**结论**：A+B 可让 calibration evidence 重新变为 live eligible；但 RUN-05 终端仍会因 `target_demand_covered=false` 失败。要恢复 CALIBRATION_COMPLETE，必须同时把 Entry 需求降到 support 可覆盖范围（或显式决定 demand 策略）。不得通过放宽 200/20°/40.121 门限来“修复”。

### 3.8 剩余不确定性

- 速度帽 0.08 的样本数与瞬态占比是离线外推，未在真实运行中验证；实际响应在低速下可能略变。
- 本次 `cal_s7` 被 time_limit 截断（34<38），若采样窗口变化，末尾 maneuver 完整性需重新确认。
- `freshness_ok=false` 是“live_eligible=false”的派生结果（`steering_calibration.py:1880-1887`），实际新鲜度 age=9.7 s 正常。

## 4. Track B — Open-Scene Autonomous Parking

### 4.1 实际调用链（现有实现）

| 阶段 | 实现（file:line） |
|---|---|
| 1 NL 理解 | `auto_task_understanding.py:1613 understand_parking_task`；约束 `_ego_relative_side:1191` |
| 2 场景 grounding | `scene_snapshot.py:2085 collect_scene_snapshot`；`scene_geometry.py:3528 reconstruct_scene_geometry` / `SceneGeometryModel:1307` |
| 3 Occupancy | `live_planning.py:724 capture_live_occupancy`；`scene_target_geometry.py:1153 derive_scene_targets`；`binding_recovery.py:1438 assess_target_occupancy` |
| 4 约束执行 | `scene_constraints.py:1077 extract_scene_constraints`；`auto_task_understanding.py:1277-1332` |
| 5 目标选择/身份 | `automatic_target_grounding.py:1337 ground_targets`；身份 `ProductionIdentityMapping:208`，仅注册 `BAY_ENTITIES`；`live_planning.py:354 qualified_identity_mappings` |
| 6 场景联合规划 | `scene_derived_planning.py:714 build_scene_derived_planning_input` → `:975 plan_scene_derived_parking` → `joint_parking.py:902 plan_joint_scene`；`joint_terminal_planning.py:625`；`entry_reachability.py:2297`；`bidirectional_staging_discovery.py` |
| 7 Skill Requirements | `skills/requirement_extraction.py:1324 extract_skill_requirements`（要求 `SceneDerivedParkingPlan`） |
| 8 SkillGraph | `skills/requirement_composition.py:562 compose_requirement_graph`；`composer.py:693`；`validator.py:951`；`scene_pipeline.py:900 plan_scene_skill_graph` |
| 9 CompletionGate | `parking/completion.py:1542 ParkingCompletionGate`；技能注册 `builtin.skill_completion_gate:592` |

开放场景候选发现：`parking_target_discovery.py:792 discover_parking_targets`（判定结构候选）；路线发现 `scene_route_discovery.py:1351 discover_and_search` **需要 live world/carla**。

### 4.2 真实证据与离线 replay

**B-1 真实场景 replay（当前代码复现）**
- 输入：`artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z`（真实保存场景：217 obstacle、真实视觉/占用证据）。
- 命令：`cap_sim_loop_13_wp3a_real_scene_replay.py --run-dir … --max-poses 5`；输出 `artifacts/cap-sim-loop-13-c1-r5/r5b/wp3a_replay_reproduction.json`；无 CARLA/模型/运动。
- 结果：目标 grounding **GROUNDED bay03 / VACANT**；Entry **251 candidates / 5 poses / 0 execution-ready**；决策 **SAFE_STOP (evidence_insufficient)**。
- 典型拒绝：`preview_obstacle_clearance: 0.041/0.077/0.015 < 0.2`；`entry_route_start_heading_error: 10.954 > 5.0`；`required_steer_exceeds_limit`；`tracking_preview_missing`。候选几何 status 可为 FEASIBLE，但 disposition 全部 `ENTRY_UNKNOWN`。
- 历史同类 replay（2026-12-19）为 400 candidates，同样 SAFE_STOP；本次当前代码为 251（规划器/选择器版本差异），阻塞性质相同。

**B-2 RUN-05 新鲜真实规划证据**
- `steering_calibration.json.target_demand`：route 9.09 m，required steer **40.121°**，无 execution-ready 候选；拒绝原因 `preview_obstacle_clearance 0.001–0.198 < 0.2`、`ARC_INSERTION required steer 46.40–54.13° 超限`、`entry_route_not_execution_ready`。

**B-3 开放场景发现（非固定车位）**
- `artifacts/cap-18-03-06/phase1-final/target_inventory.json`（真实 CARLA 快照 f72819967，构造式东侧布局）：215 候选，**9 VALID，3 CLEAR_AT_TESTED_QUERY**；`route_feasibility=NOT_EVALUATED` 215/215。
- 其中唯一“VALID + CLEAR”为 `target:081bfe9f…`，center (1.02,−21.0)、5.406×2.38 m、open side back、`entry_axis_supported=true`、approach `CLEAR_OF_STATIC_GEOMETRY`——但没有任何 route/plan 被计算。
- AB-03-01-02 真实全场景快照：3372 objects、250 candidates（33 DISCOVERED/117 PARTIAL/100 REJECTED），ego level UNKNOWN。

**B-4 身份与占用证据**
- `ab-03-02-04`：`identity_mapping_count=0`，250 candidates，occupancy UNKNOWN 249 / OCCUPIED 1，结果 NOT_GROUNDED、0 qualified。
- 说明：非注册目标即使几何/语义 VALID，也会在 `IDENTITY_NOT_MAPPED` 失败关闭；这不是 occupancy 误判，而是生产 identity 白名单约束。

### 4.3 最早功能阻塞

1. **开放场景目标 identity（最早，步骤 5）**：`ProductionIdentityMapping` 只能绑定 `BAY_ENTITIES` 中已注册的 bay/slot（`automatic_target_grounding.py:208-219, 673`），开放发现出的 9 个 VALID 目标没有注册 identity → `NOT_MAPPED`，无法进入目标选择。
2. **已注册 bay03 的 Entry 可执行性（步骤 6）**：真实场景 replay 与 RUN-05 都显示 **0 execution-ready Entry 候选**（clearance <0.2 m、heading error >5°、required steer 40.121°，或多处曲率超限），因此没有可行 joint plan。
3. **离线 route 驱动缺失（步骤 6→8）**：`discover_and_search` 需要 live world/carla（ray-cast）；没有世界无关的 replay 适配器，因此无法从保存的 `scene_geometry_model.json + occupancy_capture.json` 直接产出路线，进而无法离线验证 requirements/SkillGraph。

### 4.4 SkillGraph 就绪度

- 现有 composer 可离线组合图：AB-01 `summary.json` 显示 registry 18 skills、两个场景均生成 graph；但 `capability_gaps=[connector_infeasible(analytic/topology), geometry_not_production_ready]`，`execution_plan_ready_for_session=false`。
- `extract_skill_requirements` 要求一个 `SceneDerivedParkingPlan`；当联合规划 `status=BLOCKED`/无 selected candidate 时，无法产生可执行 requirements → 无执行型 SkillGraph。
- **就绪结论：框架就绪（BLOCKED 可表达、验证器存在），但当前没有真实可行方案可供实例化。**

### 4.5 真实 vs replay 区分

| 证据 | 真实性 | 本报告用途 |
|---|---|---|
| wp3a reproduction | 真实保存场景 + 离线 replay 规划（forward evidence 标记 offline） | Entry 可执行性阻塞 |
| RUN-05 target_demand | 2026-12-22 真实生产运行内的规划 | 同一阻塞的最新实例 |
| CAP-18 inventory | 真实 CARLA 快照（构造式布局）离线发现 | 开放目标发现能力 + route 未评估 |
| AB-01 | 离线组合（非生产几何） | SkillGraph 组合能力/缺口 |

所有 replay 证据不得提升为 live eligible 或执行授权；本报告不声称任何在线成功。

### 4.6 当前系统能否生成真正可行的开放场景泊车方案？

**不能。** 依据：
- 开放目标：9 VALID/3 CLEAR，但 identity NOT_MAPPED、route NOT_EVALUATED、无离线 route 驱动。
- 注册目标：bay03 可 grounding，但 251/400 候选均非 execution-ready（clearance/heading/steer）。
- SkillGraph：能组合通用图，但 validator/执行计划因 connector 不可行与非生产几何而不可用。

## 5. 证据支撑的最小修复

| 编号 | 修复 | 证据 | 风险/门限 |
|---|---|---|---|
| A1 | pooled support 只用方向性合格总体（排除 NEUTRAL 换向瞬态） | 0.315→0.7746，support 12.76°→31.37°；directional 已如此处理 | 不改 20°/200/40.121；是总体定义修正 |
| A2 | calibration speed cap ≤0.08 m/s（1.8 m 内） | 450 tick，~213/方向；稳态 p10 0.848→34.36° | 更慢，不削弱安全；需新真实运行 |
| B1 | 世界无关 scene-route replay 适配器（用 occupancy_capture + 静态模型替代 live ray-cast） | `discover_and_search` 目前强制 world/carla；保存证据已含 grid/cell_evidence | 只读 replay，不 promotion |
| B2 | 开放目标 provisional identity（target_id + 测量几何，显式 non-production 标记）仅用于可行性分析 | `identity_mapping_count=0` 导致 NOT_GROUNDED；9 VALID 目标无 bay_id | 不得进入生产授权链，需单独策略决策 |

## 6. 确切的下一实现任务

**R5-NEXT-01：世界无关的开放场景联合规划 replay**

1. 新增（非修改）replay 适配器：从 `artifacts/cap-18-03-06/phase1-final/` 加载 `scene_geometry_model.json`、`occupancy_capture.json`（grid+cell_evidence）、`observation.json`（ego）、`target_inventory.json`。
2. 复用 `load_scene_geometry`、`derive_live_bay_geometry`、`build_scene_derived_planning_input`、`plan_scene_derived_parking`；不调用 `discover_and_search` 的 world 分支。
3. 对 3 个 CLEAR 目标（重点 `target:081bfe9f…`）逐个产出：joint candidates、required steer、clearance、拒绝原因。
4. 若存在 selected candidate，再调用 `extract_skill_requirements` + `compose_requirement_graph`，记录 SkillGraph 就绪/验证结果；不执行、不授权。
5. 产出 `artifacts/cap-sim-loop-13-c1-r5/r5b/open_scene_plan_replay.json`，并明确 non-claims（replay、非生产 identity、无 motion）。

验收：能回答“这 3 个 CLEAR 目标中是否存在 clearance≥0.2 m、required steer≤支撑、heading≤5° 的可行 Entry/joint plan”，并给出每个目标的拒绝原因。

## 7. GLM-5.3 限定只读复核清单

复核范围仅限以下文件与断言，禁止全仓审计、禁止运行 CARLA/模型/Kernel：

1. 用 `artifacts/cap-sim-loop-13-c1-r5/r5a/reconstruct.py` 或独立实现，从 `kernel_bridge_transactions.live.jsonl` 复算：283/0.3149896、134/0.846537、129/0.739207、20 个 NEUTRAL（median 0.054）、29 条 ≤p10 记录索引。
2. 核对 300 条记录的 frame_gap=1、dt=0.049968、逐步 38×7+34。
3. 核对容量算术：0.08 m/s → 450 tick，~213/方向；0.09 → 189（不足）。
4. 核对 40.121/40.5=0.99064 的 demand 比。
5. 核对 replay 复现 JSON：251 candidates、5 poses、SAFE_STOP、clearance/heading/steer 拒绝字符串。
6. 核对 identity 约束代码位置（`automatic_target_grounding.py:208-219, 673`；`live_planning.py:354-382`）与 CAP-18 inventory 计数（215/9/3，route NOT_EVALUATED）。
7. 核对 AB-01 `summary.json` 的 capability_gaps 与 `execution_plan_ready_for_session=false`。

复核输出只需回答：计算是否可复现、结论是否夸大、是否有未标注的 synthetic/offline 证据被当作真实生产证据。

## 8. 非声明

- 本报告不声称 RUN-05 calibration 成功，也不声称自主泊车成功。
- 所有 replay/离线结果均不是 live eligible、不是执行授权、不是生产安全认证。
- 未修改 Agent-Kernel，未修改既有工件，未放宽任何阈值。
