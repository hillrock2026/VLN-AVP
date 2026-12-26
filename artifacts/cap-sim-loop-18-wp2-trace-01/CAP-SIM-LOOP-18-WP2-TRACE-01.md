# CAP-SIM-LOOP-18-WP2-TRACE-01 — Production LR Connector Call-Chain Trace

- 执行模式：READ_ONLY_TARGETED_SOURCE_TRACE（本轮零修改）
- 日期：2026-12-26
- 范围：仅 src/scripts/tests 定向源码追踪 + 已知基线事实核对；未重审 WP1、未扫描 artifacts/docs、未连接任何服务

---

## A. 当前仓库状态

| 项 | 值 |
|---|---|
| HEAD | `7ee76eba8536b02324fc698e15e074709a5388d0`（与历史一致） |
| 分支 | `cap-learn-04-trajectory-to-skill` |
| tracked dirty | **21** 个（18 个用户既有 + 3 个 WP1 修改：`north_w6_connector_search.py`、`test_cap15_02_03_scene_derived_planning.py`、`test_north_w6_alternative_connector.py`） |

## B. 生产调用链（关键函数，文件:行号）

**执行侧（动态目标真实生产路径）**

1. `scripts/carla_cap08c02_live_parking.py:4710` — 非 bay03 目标强制 `--joint-connector-plan`（动态目标门禁）
2. `scripts/carla_cap08c02_live_parking.py:6159` — `load_joint_connector_plan(args.joint_connector_plan)`
3. `src/vln/carla/joint_execution.py:292` — 计划装载校验；`JointConnectorExecutionPlan.__post_init__`（:86-118）：start/staging 位姿一致性 0.05 m、terminal_kind 与轨迹终段一致
4. `src/vln/carla/dynamic_target_bridge.py:605` — `joint_plan_identity_matches`（candidate_id↔bridged bay_id 身份门禁）

**计划生成侧（离线，产出上述计划文件）**

5. `scripts/cap12030703303b_w6_connector_search.py:78` — `run_search(inputs, config)`（仓库内唯一 run_search 调用者，离线研究脚本；CAP-SIM-17 C7 即此模式）
6. `src/vln/carla/north_w6_connector_search.py:1618` — `run_search`：有限族网格枚举 + 逐候选全评估
7. `north_w6_connector_search.py:407 / :538` — `solve_lal` / `solve_lal_lal`：解析求解器，**全参数化**（任意起终点/角度/半径/leading）
8. `north_w6_connector_search.py:1211` — `evaluate_candidate`：唯一连接器评估器（两套入口共用）

**场景规划侧（第二入口，当前动态目标不经过）**

9. `src/vln/carla/scene_derived_planning.py:975` — `plan_scene_derived_parking`
10. `src/vln/carla/scene_approach_planning.py:2546` — `plan_joint_scene`（默认 `SearchConfig()`；`MAX_CANDIDATES=80`，:166）
11. `scene_approach_planning.py:815` — `default_connector_families`：自建族（STRAIGHT / LAL_SHORT@rmin / LAL_LONG@1.5-2×rmin / DUBINS@1.5×rmin（+1.1× if `include_short_dubins`）/ LALAL_RL@Δ/3 / LALAL_LR 仅 if `include_lead_in_families`）
12. `scene_approach_planning.py:1001` — `build_connector_candidates` → 调 solve_lal/dubins/solve_lal_lal
13. `scene_approach_planning.py:2167` — 直接调 `evaluate_candidate`（不经 run_search）

**下游审计与控制**

14. `src/vln/carla/binding_preflight.py:461`、`targeted_observation.py:943` — 复用同一 `evaluate_candidate` 做绑定/观测前审计
15. `src/vln/carla/route_control.py:430` — `pure_pursuit_command`（幅值钳位 ±0.9；无转向率/连续性约束）

**入口结论**：存在两套搜索入口。动态目标（非 bay03）的生产执行链 = ①→④（计划文件离线生成 + 装载校验）；场景规划链 ⑨-⑬ 服务于 bay03/场景推导路径（CLI 中无 `plan_scene_derived_parking` 调用，定向 rg 证实）。WP1 验证的 LR 能力落在生成侧求解器 ⑦，但两套入口的**族网格都没实例化过摆组合**。

## C. 五个问题的调查结果

**Q1 生产调用链**：见 B。参数传递：CLI 只传计划路径；离线生成侧由 `SearchConfig`（族网格）+ `W6Inputs`（场景几何/车辆模型/占用网格）驱动 `run_search`；场景链由 `ApproachScene.min_radius_m`（:367，= wheelbase/tan(max_steer_rad)=3.0 m）驱动族派生。

**Q2 搜索配置**：默认 `SearchConfig`（`north_w6_connector_search.py:748-767`）：
- `lal_radii_m=(3.00..3.20)`：所需转向 43.15°-45.00°，**全部超 40.5°**；
- `lal_lal_radii_m=(3.00,3.50,4.50,6.00)`：3.00→45°、3.50→40.60° **均非法**，仅 4.50/6.00 可用；
- `lal_lal_angle_sets_deg` 12 组：LR 三组 (20°,-125°)/(40°,-145°)/(55°,-160°) 之和均为 -105°，**无 delta1>90° 过摆组合** → +90° 净航向生成期即被 `arc_angles_do_not_match_target_heading` 拒绝；
- 40.5° 传递：WP1 修复后 `evaluate_candidate`（:1322）强制 `min(w6.max_steer_rad, 40.5°)`；但 `run_search:1625-1627` 生成侧半径下限仍按 `w6.min_legal_radius_m`=3.0（45° 模型）——生成宽于评估、最终一致 fail-closed；
- 预算：场景链每次规划 `MAX_CANDIDATES=80`；`run_search` 无预算上限（有限网格全枚举）；排序按 steering margin 降序（`_candidate_sort_key`），无"首可行即停"。

**Q3 LR 候选生成**：`solve_lal_lal` 完全动态（任意起终点/航向/半径/角度/leading，不依赖固定场景或历史参数）；`PathCandidate`/场景链 `to_path_candidate`（:979-980）均接受 LALAL_LR 族标签。被排除的根因**纯在网格**：(a) run_search 默认角度集无过摆组合；(b) 场景链 LALAL_LR 仅当 `include_lead_in_families=True`（:898-928），且角度取 `delta1=-delta·fraction`（反号小角分割，几何属 RL 型——WP1 B1 已证该型在本走廊必 negative_middle_straight），半径含 rmin=3.0（非法）；(c) 无族优先级或提前终止问题。

**Q4 候选过滤**（`evaluate_candidate`，两入口共经）：静态转向 >40.5° 硬失败（:1322）；起终位姿残差 1e-6/容差 0.08 m/0.15 m/2°；完整足迹 5.006×1.88 于 0.10 m 采样做 0.4 m cell 相交审计——KNOWN_OBSTACLE 相交硬失败、UNKNOWN/出覆盖降级 UNKNOWN（永不 FEASIBLE）；0.2 m 间距**仅对障碍多边形与 wheel_stop/west_wall 边界**；Joint Plan 侧再有 ③④ 装载/身份门禁。LR 候选若被生成，会经过全部上述检查——WP1 已实测 27 条通过（当时网格下）。

**Q5 执行可行性**：
- 0.1846 m 近失发生在**连接器 cell 级审计环节**：`_cell_intersection_summary` 对 KNOWN_OBSTACLE cell 只判**相交**、不计算足迹-cell 间距；使用完整车辆足迹（四角矩形），但 0.2m 间距语义未覆盖 cell。评审独立补算证实候选足迹距 obstacle cell（中心约 (-7.795,-19.228)）0.1846 m 仍判"0 KNOWN_OBSTACLE"。
- `min_known_clearance_m=null`：known_obstacles 为空时保持 null 如实输出（=无已知障碍多边形，非 clearance 通过）。
- UNKNOWN/出覆盖：fail-closed 降级 UNKNOWN。
- 曲率阶跃：`curvature_step_deg` + `steering_continuity` 字段记录 DISCONTINUOUS_CURVATURE_STEP，注释明示非控制器可执行声明——**仅记录，非硬失败**。
- 控制器：`pure_pursuit_command` 每刻独立几何计算 + ±0.9 幅值钳位，**无转向率/连续性约束**（route_control.py 全文无 rate/slew，定向 rg 证实）。
- 曲率平滑/过渡曲线机制：**不存在**（rg clothoid/spiral/transition 无命中；BTLC 仅终点欠转向修正）。车辆能否实际跟踪阶跃：**UNKNOWN**（需在线验证，本轮禁止）。

## D. 实际阻塞定位

| 阻塞 | 实际位置 | 根因 | 证据状态 |
|---|---|---|---|
| LR 未进入生产搜索 | `SearchConfig.lal_lal_angle_sets_deg`（north_w6_connector_search.py:754-767）+ `default_connector_families` lead-in 分支（scene_approach_planning.py:898-928） | 默认角度网格无过摆（Δ1>90°、和≡+90°）组合；场景链 LR 为反号分割且半径含 3.0 m | **已证实** |
| 搜索空间不足 | 同上 + `lal_radii_m`/`lal_lal_radii_m`（:749-750）+ `ApproachScene.min_radius_m`（scene_approach_planning.py:367） | 3.00-3.20 与 3.00/3.50 全部低于 3.5125 m 命令下限；场景链 rmin 按 45° 模型派生=3.0 m（LAL_SHORT/short-DUBINS 3.3 m 因此非法） | **已证实** |
| Footprint 近失 | `evaluate_candidate` cell 审计（无 cell 间距检查） | cell 相交≠0.2 m clearance；0.1846 m<0.2 m 通过（历史 R3.1 同一 cell 0.1394 m 亦通过，属既有模型限制非 WP1 回归） | **已证实**（评审独立补算） |
| 曲率阶跃 | 轨迹层仅记录；控制器无连续性约束 | LALAL_LR 在 0↔±1/R 关节存在阶跃；无过渡 primitive；实际可跟踪性未验证 | **部分证实**（记录机制已证实；可执行性 UNKNOWN） |

## E. 最小修复建议

1. **最该修改的生产函数**：不需要新求解器（`solve_lal_lal` 已通用）。若落地在 run_search 路径——只改配置（见 2）。若落地在场景链——改 `default_connector_families`（scene_approach_planning.py:815）：增加 LR 过摆族（`delta1 = delta + swing, delta2 = -swing`，swing∈{15°,20°,25°}，半径取 ≥3.52 m 合法档）。**次选一改多益**：`ApproachScene.min_radius_m`（:367）改按 `COMMANDABLE_STEER_LIMIT_DEG` 派生——LAL_SHORT/short-DUBINS 半径自动合法化（只收紧语义）。
2. **最该修改的配置**：`SearchConfig.lal_lal_angle_sets_deg` 加入过摆组合（如 (105°,-15°)、(110°,-20°)）；`lal_lal_radii_m` 上移为 (3.60,4.00,4.50,6.00)（剔除 3.00/3.50）；`lal_radii_m` 同理 ≥3.52。均只紧不松。
3. **是否需要新增 primitive**：几何上不需要；但若要消除曲率阶跃需新增过渡弧/clothoid primitive——范围更大，应独立立项（且可执行性需在线授权验证）。
4. **不能靠加密搜索解决**：(a) obstacle-cell 间距缺口是验证语义问题；(b) 曲率阶跃可执行性是控制/物理问题；(c) rmin 的 45°/40.5° 基准不一致是模型一致性问题。
5. **下一项最小实施任务（离线验证法）**——CAP-SIM-LOOP-18-WP3-IMPL-01：(i) 落地 E1+E2 配置/族扩展并加回归测试；(ii) `evaluate_candidate` 增加 obstacle-cell 间距检查（足迹角/边到 cell 边界距离 ≥ `obstacle_clearance_m`，fail-closed），用 WP1 既有离线工件（cluster-01 网格 + LR 候选）验证 0.1846 m 近失被正确拒绝且边界行为有测试；(iii) 全程离线、不动车。曲率阶跃登记为独立后续。

---

## 最终结论

**ROOT_CAUSE_IDENTIFIED**

LR 生产集成缺的只有两件事：**族网格里的过摆角度组合**（run_search 默认角度集 + 场景链 lead-in 分支均无）与**合法半径档**（两处网格/rmin 基准仍按 45° 模型）。求解器、评估器、身份链、装载校验均已就绪且全参数化。附带两个非密度可解的独立缺口：obstacle-cell 无间距检查（0.1846 m 近失通过）、曲率阶跃无控制器侧约束（可执行性 UNKNOWN）。本轮只读，未实施任何修改；以上建议等待技术负责人决策。

*本报告为源码追踪结论，不构成任何真实 CARLA 实验、车辆运动或自主泊车成功的表述。*
