# CAP-SIM-LOOP-13-WP3-A — GLM-5.3 Independent Implementation & Real Runtime Evidence Acceptance Review

- 评审人：GLM-5.3（独立技术验证者）
- 评审日期：2026-12-19
- 被评审任务：CAP-SIM-LOOP-13-WP3-A — Live Occupancy-Guided Target Selection & Feasible Parking Planning（实施者：DeepSeek）
- 证据源：WP2-B 真实运行 `artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z/` + WP3-A 离线 replay 输出 `artifacts/cap-sim-loop-13-wp3a/run-20261219T132650Z/`
- 评审方式：完全只读。评审前后仓库状态一致（HEAD `62864eb7efc9…`、80 modified tracked、458 untracked），未修改任何文件、未连接 CARLA/Kernel，临时计算仅写 /tmp。

---

## A. Executive Verdict

**总裁决：ACCEPTED_WITH_NOTES。缺陷计数：P0=0，P1=0，P2=0，P3=6。**

核心问题的直接回答（charter §10 十问）：

1. **Actor 557 是否真正阻止 bay11 被选择？** 是。counterfactual 实测：bay11 → `OCCUPIED`，blocking 含 `DYNAMIC_ACTOR_OCCUPIES_TARGET:557`；我独立复算 Actor 557 footprint×bay11 polygon 交集面积 **9.426936 m²（与 replay 逐位一致）**，且实现用的是 footprint polygon 而非 AABB（AABB 会给 9.426984，两者被正确区分）。
2. **bay03 VACANT 是否有充分原始证据？** 是。visual：**4 个独立视角**（ACTIVE_OBSERVATION 2 + NORMAL_BINDING 1 + RECOVERY 1，9 采 4，`VACANT_SUFFICIENT`、identity CONFIRMED）；runtime：parking envelope 84 cell 全部 known-clear、coverage FULL、**0 个 unknown cell**、`trusted_clear=true`（pose 来自 bay03/park_slot 注册 profile）；dynamic：Actor 557 footprint 到 bay03 polygon 最小距离 **2.809541 m（我独立复算精确一致）**。
3. **UNKNOWN 是否始终得到保护？** 是。235 个 UNKNOWN 候选保持 UNKNOWN；`CLEAR_AT_TESTED_QUERY` 永不晋升 VACANT（模块 docstring 与 `_merge_occupancy` 实现）；篡改 digest → `constraint_trusted=false` → `NOT_GROUNDED`/`NO_TARGET_WITH_VACANT_EVIDENCE`（replay 第三场景实测）。
4. **名义参考位姿是否进入前五？** 是。reference grid 按 (|lat|+|lon|, |hdg|) 升序稳定排序，offset (0,0,0) 的名义位姿 (-4.0,-17.19,-90°) 为 pose[0]。
5. **400 个签名是否 400 条不同轨迹？** 签名级是（400/400 唯一），**几何级无法完全证实**：replay.json 候选摘要未持久化 primitive_sequence/endpoint（只留 hash）；同 pose 的 3 条 FORWARD_DUBINS 路径长 5.4924/5.4924/5.4925 m（<0.1 mm 差）被计为不同签名（P3-1）。
6. **Reverse evaluator 是否真正运行？** MIXED 内的反向段真实评估了（REVERSE_CUSP_FORWARD 120 条，reverse profile offline_replay usable）；**REVERSE_ONLY=0 是拓扑生成器覆盖边界**——该 discovery 路径不生成纯倒车拓扑族，非 evaluator 故障（P3-2 详见 §E）。
7. **410 次 dynamic checks 是否真实？** 是：`410 = staging_pose 5 + restaging_maneuver 400 + entry_route 5`，evaluated_pose_count=34,612、swept_pair 34,202、conflict=0、unknown=0、`DYNAMIC_EVIDENCE_CONSUMED`、evidence digest `f3143493…`（WP2-B 已验收的同一链）。
8. **0.151m preview clearance 是否正确？** 是（**TRUE_CLEARANCE_VIOLATION，保守模型正确**）。根因完全闭环：preview  witness (-9.2453,-21.3066, yaw -183.61°, 航向偏移 +16°, obstacle (-7.0,-19.7))，**我用独立几何实现在该 pose+offset 复算得 0.1513 m**；理想路径扫描为 0.5808 m，±16° 航向容差（前角摆动 ~0.69 m）+ 闭环跟踪偏差（max_cross 0.077 m）合法地将其压至 0.151 < 0.2。障碍点 (-7.0,-19.7) 是真实 KNOWN_OBSTACLE 采样（bay03 北边界附近墙体）。
9. **权威 Entry selector 的 SAFE_STOP 是否正确？** 是。5 次 selector 调用全部 status=UNKNOWN、selected=null，原因即 PRODUCTION_ROUTE/APPROACH_POSE/ARC 候选的 preview clearance 0.001–0.151 全部 <0.2；无候选被错误拒绝（dynamic/steering/heading 全部通过，唯一阻断是 preview 安全门）。SAFE_STOP 是正确安全行为，非实现错误。
10. **DeepSeek 是否完成本阶段任务？** 前两项核心能力（排除占用车位、选择有证据的空车位）真实完成并有独立几何证明；第三项（生成可通过全部门禁的 Entry 路线）**被真实安全门阻断**：当前生产 Entry 路线族在 ±16° 航向容差模型下对 bay03 入口的最近障碍间隙不足 0.2 m。这是能力边界，不是实现错误。

---

## B. Evidence Inventory

| 文件 | 内容 | 证明力 |
|---|---|---|
| `wp3a/run-20261219T132650Z/replay.json`（961 KB，唯一输出） | target_selection 4 场景（saved_baseline / replay_with_dynamic_evidence / counterfactual_bay11 / tampered_digest_fail_closed）+ entry_candidate_generation（inputs/discovery/selector_calls×5/candidates×400） | 全部目标选择与 Entry 规划结论 |
| `wp2-b/.../live_dynamic_identity_probe_reobserve.json`（133,415,537 B） | Semantic LiDAR 全量 hits | WP2-B 已验收，本阶段引用其 digest `635f7ac1…` |
| `wp2-b/.../graph/live_occupancy_after_reobserve.json` | occupancy + per-cell attribution（frame 1786957） | UNKNOWN 保持、84 区域 78+6 |
| `wp2-b/.../graph/live_scene_geometry_input.json` | WP3-A 的 scene input（217 obstacle points、target_bay bay03、dynamic 块） | 数据链源头 |
| `wp2-b/.../graph/live_wp2_r2_result.json` / `wp2b_real_scene_offline_counterfactual_r2.json` | WP2-B 决策与消费 | 链上溯 |
| `wp2-b/.../live_scene_snapshot.json`（frame 1786641） | Actor 556/557 registry | Actor 身份 |

**缺失/局限**：replay.json 未持久化候选 primitive_sequence/endpoint/preview 内部明细（仅 reason 字符串与 hash）——限制了对 400 条轨迹的逐条几何重建（P3-4）；无独立 process/日志文件（replay 单文件自包含）。

数据链（已建立）：WP2-B 原始观测（probe 635f7ac1，frame 1786891–1786957，capture 1786957）→ attribution 块 digest `f3143493…` → `live_scene_geometry_input.json`（dynamic 块 trusted=true，captured 12:01:40.697）→ WP3-A replay 读取同一文件（run_dir 指向 wp2-b 目录）→ ground_targets（replay:183 / counterfactual:244 / fail-closed:263）→ reference grid 排序 → 5 poses → 400 candidates → ENTRY_ROUTE_SELECTORS×5 → SAFE_STOP。`live_execution_claim=false`，non_claims 明确"offline replay only / 不晋升 live eligibility / offline success ≠ online freshness"。

---

## C. Independently Reconstructed Runtime

1. **输入绑定**：replay `run_dir` = WP2-B 运行目录；scene_input digest `b2afc4f7…`；dynamic constraint digest `f3143493…`（= WP2-B attribution digest，WP2-B 评审已独立复算匹配）；probe digest `635f7ac1…`（WP2-B 已独立复算匹配）；frame provenance VALID（1786891→1786957，capture 1786957==1786957）。
2. **Target selection**：`occupancy_counts {VACANT:1, UNKNOWN:235}` 为**按候选 bay 计数**（非 cell 计数）——bay03 唯一 VACANT，GROUNDED / READY_FOR_PLANNER_ADAPTER，blocking_reasons=[]。
3. **bay11 反事实**：OCCUPIED + DYNAMIC_ACTOR_OCCUPIES_TARGET:557（几何证据见 §D），`selected_bay_id_with_bay11_present: bay03`——占用 bay 存在时选择不变。
4. **篡改 digest 反事实**：constraint_trusted=false → NOT_GROUNDED、selected=null、NO_TARGET_WITH_VACANT_EVIDENCE ✓。
5. **Entry generation**：max_poses=5；elapsed 610.36s；decision SAFE_STOP（evidence_insufficient）；5 pose × 80 候选 = 400（FEASIBLE 334 / INFEASIBLE 66）；每 pose 的 reverse_maneuver_generation generated 80→evaluated 74（filter 后）。
6. **最终状态**：5/5 pose UNKNOWN（entry_status=ENTRY_UNKNOWN），selected=null，无候选进入 planner adapter/SkillGraph（replay 脚本无该调用，已核实），live_execution_claim=false。

---

## D. Target Selection Findings

1. **Actor 557×bay11（占用判定）**：bay11 注册 polygon [[-4,-14.89],[-14.4,-14.89],[-14.4,-17.39],[-4,-17.39]]（parking_entities.bay_entity，非本次运行硬编码）；Actor 557 footprint hexagon（scene_input frame 1786957）。独立 polygon 交集复算 **9.426936 m²** = replay 值（逐位）。`footprint_overlap=true`、`aabb_overlap=true`、`aabb_only_overlap=false`——**footprint polygon 交集与 AABB 被显式区分**（注记 "AABB overlap is never an occupancy proof"）。占用判定是 footprint 几何事实，非位置接近启发。
2. **bay03（VACANT 判定）**：bay03 polygon [[-4,-19.89],[-14.4,-19.89],[-14.4,-22.39],[-4,-22.39]]，center (-9.5,-21.14)。四层证据独立验证：(a) visual 4 独立视角 VACANT_SUFFICIENT；(b) runtime parking envelope 84 cell 全 known-clear/0 unknown/FULL coverage/trusted_clear=true（slot pose 来自注册 profile bay03/park_slot.slot_pose）；(c) dynamic CLEAR 2.809541 m（我逐点-逐边独立复算一致）；(d) grounding/planner-readiness 状态分层（`planning_readiness=READY_FOR_PLANNER_ADAPTER` 是规划就绪，不是执行授权）。candidate_region 的 4 个 KNOWN cell（x5_y8..y11）均在 envelope **之外**，未参与 VACANT 判定——**不存在"局部 CLEAR 聚合成整车位 VACANT"**；且 polygon 完整（4 顶点矩形）、坐标系一致（CARLA world）、无退化。
3. **UNKNOWN 保护**：见 §A.3；另 `_merge_occupancy`：visual VACANT + runtime OCCUPIED → CONFLICT（不会覆盖）；dynamic OCCUPIED + visual VACANT → CONFLICT。真 VACANT 需要 visual sufficient + runtime 非 OCCUPIED + dynamic 非 OCCUPIED 三重一致。
4. **用户任务约束**：`automatic_target_grounding.py:1220-1223` 中 floor_requirement/side_requirement（SIDE_LEFT/RIGHT/AHEAD）在候选资格过滤层生效，位于 dynamic 检查与 planner adapter 之前；WP2-B 真实链的 236 候选携带 task_eligibility 状态（150 EXCLUDED / 81 PENDING_GEOMETRY / 4 PENDING_RUNTIME / 1 CANDIDATE_FOR_VERIFICATION），bay11 场景候选不在合格集。不满足用户约束的目标无法到达最终 planner adapter。

---

## E. Entry Candidate Generation Findings

1. **Reference grid 排序**：`forward_staging_discovery.py:152-183`——offset 组合生成后按 `(|lat|+|lon|, |hdg|, |lat|, |lon|, lon, lat, hdg)` 元组稳定排序；名义位姿 offset=(0,0,0) 排第一。实测 5 个 pose 为纵向 offset 0/0.5/1.0/1.5/3.0 的 reference_grid 家族，名义位姿 (-4.0,-17.19,-90°) 为 pose[0] ✓。max_poses=5 在排序后截断。
2. **Kinematic precheck**：每 pose 记录 `entry_kinematic_precheck`：fixed_route_points_source=production_route_arc_suffix，start_heading_error 0.0、max_required_steer 40.121°（<45° 极限）、required_command 0.8916、support_envelope 31.30°、heading_compatible/within_45_deg/within_command_clamp 全 true，non_claim 明确"仅固定路线 broad-phase；替代 Entry 族与权威 selector 仍会评估"。常量核实：MAX_STEER_EFF=45°、WHEELBASE=3.0m（limit_radius=3.0m）保留 ✓。precheck 与权威 selector 共享 `preview_hard_reasons_from_audit`（entry_maneuvers.py:5104-5128，注释 "Shared by the candidate selector and by the staging-pose qualification so the two cannot drift apart"）——语义一致，未发现"precheck 过但 selector 必拒"的结构性错位。
3. **Forward/Reverse/Mixed**：总量 400 = FORWARD_ONLY 29 + MIXED 371 + REVERSE_ONLY 0（拓扑：FORWARD_DUBINS 15、FORWARD_S_CURVE 265、REVERSE_CUSP_FORWARD 120）。每 pose 预算：generated_before_filter=80、evaluation_limit=80、evaluated=74——**前后向共用同一 per-pose 80 预算（预算层面对称 ✓）**。但拓扑层面：该 discovery 路径的生成器只产出 FORWARD_DUBINS / FORWARD_S_CURVE / REVERSE_CUSP_FORWARD 三族，**无纯 REVERSE_ONLY 族生成器** → REVERSE_ONLY=0 是生成覆盖边界，不是 reverse evaluator 被跳过（MIXED 内反向段确实用 reverse profile 离线评估）。结论：预算对称 ≠ 拓扑探索对称，须如实区分（P3-2）。
4. **400 条轨迹真实性**：`trajectory_signature`=SHA-256(pose_key+direction_class+topology+primitive_sequence+endpoint+path_length_m)，实测 400/400 唯一 ✓。但 replay.json 候选摘要将 primitive_sequence/endpoint 置空（仅保留 hash 与 path_length/status/steer 等），几何级唯一性无法从工件完全重建；且同 pose 的 3 条 FORWARD_DUBINS 路径长 5.4924/5.4924/5.4925 m（差异 <0.1 mm）计为 3 条不同签名（P3-1）。按持久化字段，400 条在"拓扑×pose×方向模式"粒度上分属约 40+ 几何族——作为候选枚举是合理的（半径/偏移变体影响转向可行性），但"400 条不同轨迹"的表述夸大了几何多样性。
5. **状态分布**：FEASIBLE 334 / INFEASIBLE 66；400/400 dynamically_rejected=false、steering_rejected=false、heading_rejected=false——候选在 staging/动态/运动学三层全部通过，唯一阻断在权威 selector 的 entry tracking preview（见 §F）。**没有任何候选被错误拒绝**；也没有 READY 候选被错误标 UNKNOWN（selector 的 UNKNOWN 有明确 reason 链）。

---

## F. Tracking Preview Root Cause（0.151 m）

1. **来源**：`_tracking_preview_uncached`（entry_maneuvers.py:4759-4920）——在生产 Entry 跟踪器的闭环仿真（entry_segment_command 控制律、dt=0.05s、steer lag 0.2s、speed cap、accel/brake）中沿 route 逐步推进，每个仿真步以 **0°/±16° 三个航向偏移**（ENTRY_TRACKING_HEADING_ALLOWANCE_DEG=16.0，:270）测量 footprint 4 边到 route.obstacle_points（=scene_input 的 217 个 KNOWN_OBSTACLE 采样点）的最小距离，取全程最小。`preview_hard_reasons_from_audit`（:5120-5128）将 `min_obstacle_clearance_m < tolerances.obstacle_clearance_m(0.2)` 判为硬拒绝——该函数为 selector 与 staging 资质共享。
2. **witness 提取与独立验证**：我对名义 pose 重建生产路线并运行同一 preview 得 **min_obstacle_clearance_m=0.151（精确复现）**，worst_obstacle_pose=(-9.2453, -21.3066, yaw -183.607°, heading_offset +16°, route_s 7.83, obstacle (-7.0,-19.7))。**用我自己的几何实现**（独立 footprint corners + 点-段距离）在该 witness pose + 16° 偏移处复算得 **0.1513 m** ✓。障碍点 (-7.0,-19.7) 是 bay03 北边界附近的真实静态障碍采样。
3. **分层对照**：理想路径几何扫描（无容差无偏差）最小间隙 = **0.5808 m**（我独立采样 272 个 pose 复算，与其 audit 值 0.581 一致）→ 加闭环跟踪偏差（max_cross 0.0769 m）→ 加 ±16° 航向容差（前角横摆 2.503·sin16° ≈ 0.69 m）→ 0.151 m。
4. **判定**：**TRUE_CLEARANCE_VIOLATION**（保守建模下真实不足）。障碍真实、坐标一致、footprint 模型正确（half_length 2.503/half_width 0.94，与实测车辆一致）、采样密度 0.05 m 足够、无重复 margin（0.2 m 阈值单次应用；16° 是显式声明的航向鲁棒容差，见 preview `semantics` 字段）、不存在坐标系或陈旧证据问题。**0.151 < 0.2 → 拒绝正确，不应放宽阈值。**
5. **dynamic CLEAR ≠ preview CLEAR（charter §5 明确要求区分）**：两者障碍对象不同（dynamic=Actor 557 footprint polygon；preview=静态 obstacle 点集）、几何方法不同（多边形-多边形 vs 点-边）、语义不同（未来碰撞 vs 含航向容差的跟踪可达性）。本次 410 次 dynamic check 全 CLEAR 而 preview 拒绝，**不矛盾**——是两套正确的正交安全检查。

---

## G. Entry Selector & SkillGraph Findings

- **selector 真实运行**：`selector_calls` 记录 5 次调用（每 pose 一次，recording_selector 包装权威 `ENTRY_ROUTE_SELECTORS[("bay03","park_slot")]`），全部 status=UNKNOWN、selected_candidate_id=null、execution_ready=false。
- **未选中原因 = tracking preview**：audit_reasons 逐条列出 PRODUCTION_ROUTE 0.151、APPROACH_POSE R3.583 0.001–0.031、R3.513 0.018–0.072、ARC_ADAPTIVE 0.008、ARC_INSERTION 0.121 等 <0.2 的 preview 拒绝（5 pose 的完整数值见 §E.1 表）。
- **`entry_candidate_evidence_deferred`**：selector 内部候选状态含 DEFERRED（评估推迟到证据齐备）时的诚实状态标注（entry_maneuvers.py:5546），非额外独立门禁。
- **`production_route_not_execution_ready`**：是上游 selector UNKNOWN 的传导结果（audit_ok=false → execution_ready=false），非新的独立检查。
- **无误拒/无误标**：未发现"几何+运动学+动态全部通过却被错误状态传播拒绝"的候选——所有候选确实倒在 preview 安全门；也未发现 READY 候选被标 UNKNOWN。
- **SkillGraph**：无 READY 目标 → planner adapter 未调用、无候选进入 SkillGraph（replay 脚本无该调用，已核实）；`live_execution_claim=false`；无规划候选被提升为执行授权。状态传递正确。

---

## H. Source & Test Findings

- 本阶段 9 个文件 git 状态核实：automatic_target_grounding.py / live_candidate_grounding.py / live_planning.py / scene_constraints.py / cap130102_graph_parking.py 为 M；forward/bidirectional discovery、replay 脚本、测试文件为 ??（新增未跟踪）。ground_targets 的 dynamic constraint 参数为**可选**（None → 原行为，向后兼容 ✓）；dynamic evidence 进入两次真实 ground_targets 调用（live_candidate_grounding.py:407 preliminary、:499 final；生产脚本 3632/4323；replay 3 处）。
- `scene_constraints.py` 修改：x/y span 校验 `>=`→`>`，允许零宽退化 span（与 z 轴既有约定一致）——合法的墙体/边界线表达，属保守障碍，非安全放松；z 轴约定未变。
- 无硬编码本次运行特判：bay03 selector 来自生产注册表 entry_scene；replay 脚本的 bay03/bay11 引用是 replay 诊断的合理范畴；目标选择本身对 236 个候选通用。
- **测试**：`tests/vln/test_cap_sim_loop_13_wp3a_occupancy_target_and_entry.py` 本评审实跑 **11 passed**（2.09s）。局限：单元测试只证明实现行为，本报告的真实决策结论全部来自 replay.json + 我的独立几何复算。

---

## I. Acceptance Matrix

| 维度 | 裁决 | 依据 |
|---|---|---|
| **A. Implementation Acceptance** | **ACCEPTED** | 证据接入/目标选择/fail-closed/排序/precheck/预算/dynamic 集成/权威 selector 集成全部经源码+工件验证；可选 constraint 向后兼容；无常量放松（45°/3.0m/3.0m 保留） |
| **B. Real Scene Target Selection** | **ACCEPTED** | bay11 OCCUPIED（9.426936 m² 独立复现）+ bay03 VACANT（4 视角+84 cell envelope 全 clear+dynamic 2.809541 m 独立复现）+ UNKNOWN 保护 + 篡改 fail-closed + 用户约束前置 |
| **C. Real Scene Entry Planning** | **ACCEPTED_WITH_NOTES** | 400 候选真实生成并全链评估（签名 400/400 唯一）；REVERSE_ONLY=0 为生成器覆盖边界（P3-2）；几何多样性表述夸大（P3-1）；**无 READY 候选是正确的 SAFE_STOP**（0.151<0.2 经独立复算证实为真实安全门） |
| **D. Online / Execution** | **NOT DEMONSTRATED** | 本阶段为离线 replay（live_execution_claim=false，声明诚实）；无在线 freshness、无真实 CARLA 规划执行、无 Kernel 授权运动、无泊车完成——均未被声称也未验证 |

---

## J. Next Action

仅 WP3-A 遗留、可直接推动泊车的最小下一步：

1. **针对 0.151m 阻断的根因确认（离线即可）**：对 bay03 入口走廊的 ±16° 航向容差模型做一次专项复核——确认 bay03 北边界 obstacle 采样（如 (-7.0,-19.7)）与生产 arc 的横向关系，评估 (a) 修正 arc 入口几何使名义航向下含容差间隙 ≥0.2m，或 (b) 以实测跟踪统计校准 16° 容差的必要性。二者都不降低 0.2m 安全阈值。
2. **恢复候选完整记录**：replay/发现输出持久化 primitive_sequence 与 preview worst_obstacle_pose（本评审被迫用重跑 preview 提取 witness），使 400 条轨迹可独立几何复验（消除 P3-1/P3-4）。
3. **（可选）纯 REVERSE_ONLY 拓扑族**：若产品需要倒车入位族，补一个 REVERSE_ONLY 生成器——属 WP3-A 边界内的覆盖补全，不是新阶段。

不建议放宽 clearance 阈值、不建议宣称在线能力、不建议进入 WP3-B。

— GLM-5.3 独立验收评审，2026-12-19
