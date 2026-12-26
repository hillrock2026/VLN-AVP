# CAP-SIM-LOOP-13-WP2-B — GLM-5.3 Independent Implementation & Real Runtime Evidence Acceptance Review

- 评审人：GLM-5.3（独立技术验证者）
- 评审日期：2026-12-19
- 被评审任务：CAP-SIM-LOOP-13-WP2-B — Dynamic Actor Evidence Consumption & Live Planning Feasibility（实施者：DeepSeek）
- 评审运行：`cap13-01-02-cap-sim-loop-13-wp2-b-20261219T115740Z`
- 运行目录：`artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z/`
- 评审方式：完全只读。评审开始与结束时仓库状态一致（HEAD `62864eb7efc9…`、77 modified tracked、455 untracked），未修改/删除/覆盖任何文件，未连接/启停 CARLA、Taichu 或 Agent-Kernel，未执行任何车辆运动，临时计算仅写入 /tmp。

---

## A. Executive Verdict

**总裁决：ACCEPTED_WITH_NOTES。**

四个独立验收维度：

| 维度 | 裁决 | 要点 |
|---|---|---|
| A. Implementation acceptance（实现验收） | **ACCEPTED** | 动态约束构建/校验/fail-closed/cache-key/5 个集成点全部进入真实调用路径；几何约定独立复算精确一致 |
| B. Real offline-scene evidence acceptance（真实场景离线消费验收） | **ACCEPTED** | counterfactual 消费同一次真实运行的 scene_input（digest 链独立复算闭环），24 个候选全部唯一轨迹且拒绝原因经我独立几何复算逐位复现 |
| C. Online live integration acceptance（在线集成验收） | **ACCEPTED_WITH_NOTES** | 在线运行在 freshness gate 处 SAFE_STOP（0 候选），动态证据 received+digest_verified 但未达候选评估器；`planner_consumed=false` 是正确状态而非实现失败；在线场景下动态约束被 planner 实际消费这一点**未被证明**（受 freshness 阻断，属预期边界） |
| D. Fresh Forward/Reverse evidence acceptance（新鲜证据验收） | **NOT ACHIEVED（超出本阶段可达范围）** | Forward age 1,494,027.9s、Reverse age 75,787.5s，均远超 TTL 1800s；生产路径存在于源码但取新证据需真实车辆运动（本次评审禁止），未完成属预期 |

关键问题的直接回答：

1. **Actor 557 是否真的被规划器识别为独立障碍物？** 是。`dynamic_consumption.checked_actor_ids=['557']`、每条候选携带 `evidence_ids: ['actor:557','probe_evidence:f3143493…']`，约束由 Actor 557 的实测 ground footprint（frame 1786957，与 scene_input 记录 JSON 级一致）构建，ego 556 被显式排除。
2. **24 个候选是否确实因真实 Entry route 与 Actor footprint 冲突被拒绝？** 是。冲突发生在 entry 插入路径 pose (-5.0, -17.19, yaw=-28.8108°)：我用独立实现的多边形间隙算法（点在多边形内判定 + 逐边 segment-segment 距离）复算得 **0.0000 m**（真实重叠），并逐位复现了 staging pose 的 1.0520/1.0550/0.9451 m。24 个候选的 primitive-sequence 签名全部唯一（无重复计数；maneuver_id 复用源于两个 staging 家族各实例化一次）。
3. **在线运行为什么没有消费动态证据？** 在线运行在 freshness gate 终止：Forward/Reverse 证据均 STALE → SAFE_STOP、candidate_count=0，候选评估器从未被到达。`planner_consumed=false`（`EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED`）是对该状态的诚实报告，不是动态约束实现失败。
4. **Forward/Reverse 为什么不能进入在线规划？** Forward steering evidence（cap-16-01-04，2026-12-02 采集）age=1,494,027.9s ≫ TTL 1800s（`evidence_expired`）；Reverse calibration（cap-sim-loop-11-05）age=75,787.5s ≫ 1800s。`REVERSE_QUALIFIED` 只是结构性资格（5 步协议样本合格），不等于 `production_fresh`。取新证据需要真实运动协议（本次评审禁止执行）。

无 P0/P1/P2 问题；6 项 P3 备注（见 §H）。

---

## B. Evidence Inventory

实际发现并读取的原始工件（均在 `artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z/`）：

| 文件 | 用途 | 完整性 | 能证明 | 不能证明 |
|---|---|---|---|---|
| `live_dynamic_identity_probe.json` / `_reobserve.json`（各 133,415,537 B） | Semantic LiDAR 全量 hit 证据 | 完整（digest 可复算） | hit 统计、object_idx→actor 身份、frame/rig provenance | 在线消费行为 |
| `live_dynamic_identity_probe_summary.json` / `_reobserve_summary.json` | Probe 摘要 | 完整 | 汇总数与全量一致 | — |
| `live_scene_snapshot.json`（frame 1786641） | Actor registry | 完整 | ego=556、non-ego=557 存在及几何 | — |
| `graph/live_occupancy.json` / `_after_reobserve.json`（frame 1786641/1786957） | Occupancy + per-cell attribution | 完整（1898 cell evidence 记录） | 84 区域 78+6 保持 UNKNOWN；attribution 分类 | 静态射线逐 query 原始记录（本运行无 raw_capture_* 文件，同 PHASE1） |
| `graph/live_scene_geometry_input.json`（generated 12:01:40.697） | WP2-R2 输入 | 完整 | attribution digest `f3143493…` 可独立复算；actor 557 几何 frame 1786957 | — |
| `graph/live_wp2_r2_result.json`（evaluated 12:04:27.515） | WP2-R2 输出 | 完整 | SAFE_STOP=evidence_not_live_eligible；receipt/lineage；Forward/Reverse freshness 数值 | — |
| `wp2b_real_scene_offline_counterfactual.json`（3.0 MB，完整版）/ `_r2.json`（1.2 MB，汇总版） | 离线反事实评估 | 完整 | planner_consumed=true、28 checks、24 候选及全部拒绝原因与几何 worst 记录 | 非在线生产运行；不证明实时 freshness 或车辆执行 |
| `result.json` / `run_provenance.json` | 运行终态与出处 | 完整 | kernel_authorization ABSENT_BY_DESIGN、motion_allowed=false、session 无 | CLI 启动参数（未记录，P3-3） |
| `run_stdout/stderr.log`、`planner_bridge_stderr.log` | 运行日志 | 完整 | LIVE_INTEGRATION_SAFE_STOP；planner bridge 启停；teardown 556/557 destroy 噪声 | 服务器侧最终世界状态 |

**报告中提及但本目录不存在的文件**：无关键缺失；`service_state_*.json` 与 `raw_capture_*` 系列文件不存在（延续 PHASE1 的工件口径，已计入 P3）。

---

## C. Independently Reconstructed Runtime

时间线（全部由原始工件独立重建）：

| 时刻 (UTC) | 事件 | frame |
|---|---|---|
| 11:57:40 | 运行启动（run-20261219T115740Z） | — |
| 11:57:53 | 主 occupancy capture（captured_at 11:57:53.170） | **1786641 == 1786641** |
| （之前） | 主 Probe 1786575→1786641，digest `5bf20532…`，hits 1786576–1786640 | — |
| 11:58–12:01 | grounding rounds / recovery / targeted observation（PNG 帧 1786664–1786889） | — |
| 12:01:40.697 | reobserve Probe 1786891→1786957 + reobserve capture + scene_input 生成 | **1786957 == 1786957** |
| 12:04:27.515 | WP2-R2 评估：**SAFE_STOP，termination=evidence_not_live_eligible，planner_invoked=true，candidate_count=0/0** | — |
| 之后 | offline counterfactual replay（elapsed 66.5s） | — |

Actor 身份（独立读取 snapshot + geometry records）：

- **Ego = 556**（`vehicle.dodge.charger`，role `vln_ego_01e`，(-4.200,-11.701) yaw -90°）；
- **Non-ego = 557**（`vehicle.dodge.charger`，role `vln_cap07a_parked_bay11`，(-9.501,-16.140) yaw 180°，AABB x[-12.003576,-6.992038] y[-17.080459,-15.199403]——与历史 485/499 同位，静态）；
- geometry records frame **1786957**、geometry_complete=true、errors=[]、velocity=[0,0,0]（两份 capture 的 ego_recheck 均 available）。

Probe 复算（对 133MB reobserve 文件全量解析）：

- **evidence digest `635f7ac147467bd340895824582977ad8bb81be683f0a9f6fbf13c31045f2d64` 独立重算匹配**（canonical JSON、排除 digest 字段）；
- total 400,495；VALID_ACTOR 80,210（556: 38,643 / 557: 41,567）；ENVIRONMENT 320,285；INVALID 0；unattributed 0；缺失 frame 0；44 个不同 frame（1786892–1786956）全部落在 probe 区间；rig 22/22 valid；frame_provenance **VALID**，capture 1786957==1786957，gap 0；
- occupancy 最终状态 1509/123/218；84 区域（ix 8..21 × iy 19..24）= **78 NON_EGO_HIT_CONFIRMED + 6 UNATTRIBUTED_HIT，全部保持 UNKNOWN**；AABB overlap 168 / semantic attributed 158 / NO_ACTOR_OVERLAP 1682；`unknown_preserved=true` 由数据支撑；
- 证据链闭环：probe `635f7ac1…` → attribution 块 digest `f3143493…`（独立重算匹配，evidence_digest=635f7ac1，引用 reobserve 文件路径）→ counterfactual/WP2 消费 `f3143493…`。

在线运行状态区分（charter §6 要求）：

| 状态 | 实际值 |
|---|---|
| Dynamic evidence received | **true**（`received: true`） |
| Dynamic evidence digest verified | **true**（`digest_verified: true`，复算规则一致） |
| Planner invoked | **true**（bridge 日志 + planner_invoked） |
| Candidate evaluator reached | **否**（candidate_count=0/0，freshness gate 终止） |
| Dynamic constraint evaluated | **否（在线）** / **是（离线 counterfactual）** |
| Dynamic evidence consumed | **在线 false（诚实标记 EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED）；离线 true（DYNAMIC_EVIDENCE_CONSUMED）** |

---

## D. Source and Geometry Findings

本阶段源码（git 状态）：`dynamic_obstacle_constraint.py`、`forward_staging_discovery.py`、`bidirectional_staging_discovery.py`、`reverse_staging_evaluation.py`、`wp2_live_integration.py`、测试文件均为**新增未跟踪（??）**；`reposition_maneuvers.py` 为 modified（M）。

### 构建与出处（§5.1 全部满足）

`build_dynamic_obstacle_constraint`（dynamic_obstacle_constraint.py:689-830）：
1. 由真实 `scene_input` 的 `dynamic_actor_identity` + `dynamic_actor_to_cell_attribution` 构建；
2. attribution schema 校验 + **digest 独立重算**（canonical_json_bytes + SHA-256）+ 与顶层 `dynamic_attribution_evidence_digest` 交叉核对，不一致 → `trusted=False`；
3. `probe_valid` 非 true → fail-closed（`dynamic_identity_probe_invalid`）；
4. `frame_provenance.status != 'VALID'` → fail-closed；`capture_frame_before != capture_frame_after` → fail-closed；
5. `is_ego=True` 的 Actor 被显式跳过（ego hits 不会成为障碍物）；本运行 actors=[557] ✓；
6. `geometry_complete=False` 或 footprint 缺失 → unresolved（UNKNOWN）；
7. `cache_key()`（:298-323）包含 evidence_digest、frame provenance、actor footprint 全量——调用方（forward_staging_discovery.py:722-725）将其并入计划缓存键，**旧缓存不可能绕过动态检查**；
8. `check_route` route 缺失/点不足 → STATUS_UNKNOWN（fail-closed）；untrusted → 所有 check 报 `dynamic_obstacle_evidence_not_verified` 且状态 UNKNOWN，绝不 CLEAR；
9. 无 dynamic 块 → 返回 None（向后兼容，测试 test_no_dynamic_blocks_returns_none 覆盖）。

### 几何正确性（§5.2）

- `Footprint.corners`（parking_geometry.py:105-114）：标准旋转约定 `world = (x + lx·cosθ − ly·sinθ, y + lx·sinθ + ly·c)`，half_length 沿航向——**yaw=-90° 时长轴沿 y，与 CARLA 世界坐标一致**（ego 自身 AABB 印证）。
- `polygon_polygon_clearance`（:144-174）：包含判定（任一顶点在对方内 → 0.0）+ 逐边 segment-segment 距离。**我用独立实现复现了实现值的全部关键数字**：staging pose (-5.0,-17.19,-90°) → 1.0520 m（记录 1.052）；-93° → 1.0550（记录 1.055）；-87° → 0.9451（记录 0.9451）；entry 插入 pose -28.8108° → **0.0000 m（记录 0.000，真实重叠）**。四位小数全部一致。
- `check_poses`（:473-618）：逐 pose footprint + 相邻 pose swept 凸包，逐 actor 计 worst，`clearance < required − ε` 记 CONFLICT 与结构化 reason（`dynamic_obstacle_clearance:actor:ID:X.XXXm<Y.YYYm:kind`）。
- **静态 footprint 与未来运动的关系**：系统将 Actor 557 的**当前实测 footprint**（frame 1786957）当作静态多边形障碍，对 ego 候选的 swept 轨迹做碰撞检查；**没有任何 Actor 运动预测**。能力边界被诚实声明：constraint non_claims 明确 "Dynamic actors constrain candidate geometry only…"；counterfactual `runtime_freshness_claim: false`。这符合"驻车车辆"场景契约，但**不得**声称具备一般意义的动态障碍轨迹预测能力（报告与工件均未作此声称）。
- 多 Actor 支持：actors 为序列，逐 actor 取 worst（本运行仅 557 一个 non-ego）。

### 集成完整性（§5.3 全部为真实门禁，非 receipt 字段）

| 集成点 | 位置 | 行为 |
|---|---|---|
| staging pose | forward_staging_discovery.py:649-670 | `check_poses(scope='staging_pose')`，非 CLEAR → GEOMETRICALLY_INFEASIBLE/UNKNOWN，`continue` 跳过候选 |
| restaging candidate/maneuver swept | reposition_maneuvers.py:1980-1985, 2240 | `check_poses(swept=True)` 写入候选 `dynamic_obstacle_check`（本运行 24 次，含 59 pose/58 swept pair） |
| Entry endpoint/route | forward_staging_discovery.py:1105-1119；bidirectional_staging_discovery.py:573-591 | `check_route(scope='entry_route')`，非 CLEAR → dynamic_reasons → `ok=False` → `execution_ready=False`，候选被拒 |
| 候选合并 | bidirectional_staging_discovery.py:689-733 | candidate+entry 动态 reason 汇总为 `dynamic_obstacle_rejection_reasons` + `dynamic_obstacle_consumed_evidence_ids` |
| WP2 装配 | wp2_live_integration.py:1132,1190 | 从 scene_input 构建约束并传入 discovery/evaluation 链 |

Forward 与 Reverse/Mixed 均经过同一 `check_route`/`check_poses` 门禁（本次 18 FORWARD_ONLY + 6 MIXED 全部带动态拒绝原因，证明 Mixed 也执行）；Entry selector 的 route-level check 即上述 bidirectional 的 entry_route 检查；缺 dynamic evidence 时约束为 None → 行为回退且 receipt 标 `EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED`（测试 test_wp2_result_without_dynamic_blocks_keeps_planner_not_consumed 覆盖）；原有 obstacle_points 语义未变（obstacle_point_count=217 与历史一致，约束为纯增量）。

---

## E. Offline-Counterfactual Findings

`wp2b_real_scene_offline_counterfactual_r2.json`（+ 3MB 完整版交叉验证）独立验证结果：

### 真实性与出处（charter §7 前置确认）

- `scene_input_path` 指向本运行 `live_scene_geometry_input.json`；constraint `evidence_digest=f3143493…` **独立复算匹配**该文件 attribution 块；probe 链 `635f7ac1…` 可追溯到本运行 reobserve 文件；
- Actor 557 的 world_location/rotation/AABB/footprint 与 scene_input geometry 记录 **JSON 级一致**，frame 1786957（原始帧）；
- **无 mock/无数据篡改/无时间戳替换**：counterfactual 中 actor 记录的 `captured_at_utc=12:01:40.697` 承袭自 scene_input 的生成时刻（=在线 reobserve 时刻，早于 replay），frame 字段保留原始 1786957——见 P3-6 的字段语义备注；
- `trusted=true`、`evidence_reasons=[]`、`unresolved_actor_ids=[]`——约束通过全部出处校验；
- `runtime_freshness_claim: false`、non_claims 明确"历史 forward/reverse 证据不新鲜；无 CARLA 运动/Kernel session/parking.move"——离线性质诚实。

### Dynamic Consumption（§7.1）

- `planner_consumed=true`、`consumption_status=DYNAMIC_EVIDENCE_CONSUMED` ✓；
- `check_count=28` = staging_pose **2**（pose yaw -90°/-93°）+ restaging_maneuver **24** + entry_route **2** ✓；
- `checked_actor_ids=['557']`、`conflicting_actor_ids=['557']` ✓；每类 check 有完整计算记录（staging pose 记录 worst/clearance；maneuver 记录 pose_count=59、swept_pair_count=58、min_clearance=0.951；entry_route 记录 CONFLICT worst pose）；
- `evaluated_pose_count=1668`、`swept_pair_count=1640` 与 24 个 maneuver 检查规模一致。

### Candidate Rejection（§7.2）

- **24 个候选**：18 FORWARD_ONLY + 6 MIXED ✓（direction_class 统计一致）；
- 24 个 primitive-sequence 签名**全部唯一**——maneuver_id 仅 18 个（如 `FORWARD_DUBINS_RSL_r5.25` 出现 2 次），因为每个拓扑族在两个 staging 家族（yaw -90°/-93°，start_offset 不同）各实例化一次，轨迹不同——**不是同一轨迹重复计数**；
- **24/24 携带 `dynamic_obstacle_rejection_reasons: ['dynamic_obstacle_clearance:actor:557:0.000m<0.200m:pose_footprint']`**，全部 `entry_evaluation.status=ENTRY_INFEASIBLE`、`entry_evaluation.dynamic_obstacle_check.status=CONFLICT`、`execution_ready=false`；
- 冲突 worst pose 全部相同：(-5.0, -17.19, -28.8108°)，clearance 0.0——我独立复算 **0.0000 m，真实重叠**（yaw 从 -60° 到 0° 的整个插入扇区均重叠）；
- `dynamic_obstacle_consumed_evidence_ids=['actor:557','probe_evidence:f3143493…']` 与原始 Probe/Actor registry 对应 ✓。

### 其他独立拒绝原因（§7.3）

`pose_dispositions` 同时记录了**独立的转向不可行原因**：`PRODUCTION_ROUTE:required_steer_exceeds_limit:77.073`（及 ARC_INSERTION 75.6°/74.1°）、`production_selector_not_selected:UNKNOWN`、`start heading incompatibility` 类原因——与动态拒绝**分开标注、未混淆**。即：即使没有动态障碍，当前 entry 路线也因转向超限不可行；动态障碍是**叠加的真实拒绝原因**，两类原因并存且各自成立。

---

## F. Freshness Findings

在线 WP2 结果独立复算（evaluated_at 2026-12-19T12:04:27.515）：

| 项 | 报告值 | 独立复算 | 一致 |
|---|---|---|---|
| Reverse qualification | REVERSE_QUALIFIED | 同 | ✓ |
| Reverse freshness | STALE | 同 | ✓ |
| Reverse age | ≈75,788 s | **75,787.496 s**（工件记录；profile_use.age_s 与顶层一致） | ✓ |
| TTL | 1800 s | max_age 1800s 策略 | ✓ |
| live_eligible / production_fresh / profile_passed_to_discovery | false/false/false | 同 | ✓ |
| Forward | — | `valid=false, live_eligible=false, age=1,494,027.938s, captured_at=2026-12-02T05:03:59.577Z, reasons=[evidence_expired]`（我按时间戳复算 age≈1,494,028s ✓） | ✓ |

`REVERSE_QUALIFIED != production_fresh` 确认成立（结构性资格 ≠ 新鲜度）。Forward 未被忽略：其 age 甚至更大（来源 episode cap-16-01-04，2026-12-02）。

### 新鲜证据生产路径（源码确认，未执行）

- **Forward**：`entry_reachability.py:176` `min_sample_count=200`、`:183` `min_support_envelope_deg=20.0`、`:525` usable 样本下限校验、1800s 窗口（`max_age_s` 策略）——真实存在合法生产路径，但需要 ≥200 usable 样本（含 |steer|≥0.6 高转角样本）的实车/实仿真转向采集；
- **Reverse**：`reverse_calibration.py`（per-tick telemetry envelope）+ `reverse_staging_profile.py`（distance scope、motion ledger）+ `reverse_qualification.py`（forward telemetry 排除）——5 步协议、总距离/速度约束、stop confirmation、telemetry validity 的机制在源码中存在；
- **simulation_development 与 production 边界**：historical calibration（cap-sim-loop-11-05）被正确标记为 STALE，未被当作 fresh evidence；`profile_passed_to_discovery=false` 防止过期 profile 进入 discovery；
- **本阶段未完成的部分（需真实运动授权，属预期）**：采集 ≥200 样本/20° envelope 的新 Forward steering evidence；执行真实 Reverse 5 步校准以生成 1800s 窗口内的 reverse staging profile。本次评审按规未执行任何运动。

---

## G. Regression Findings

本评审实跑的原始命令与结果：

| 命令 | 结果 | 报告声称 | 一致 |
|---|---|---|---|
| `pytest tests/vln/test_cap_sim_loop_13_wp2b_dynamic_obstacle_consumption.py` | **15 passed**（0.69s） | 15 项新增 | ✓ |
| `pytest tests/vln/test_cap_sim_loop_10_wp1_reverse_calibration.py tests/vln/test_cap_sim_loop_11_wp1_reverse_calibration_execution.py` | **87 passed**（0.79s） | 87 | ✓ |
| `pytest tests/vln/test_cap18_03_08_20_wp2_production_integration.py` | **15 passed**（77.0s） | 14 | ✗ +1（P3-2） |
| （推算）15 + 87 | **= 102** | 102 项相关 | ✓（口径吻合） |

新增测试覆盖性质核查（`test_cap_sim_loop_13_wp2b_dynamic_obstacle_consumption.py` 15 个用例名逐一审阅）：**测试的是几何决策而非仅 receipt**——pose 落入 actor 即拒绝并带标识符（test_pose_inside_dynamic_actor_is_rejected_with_identifiers）、swept hull 拒绝（test_swept_hull…）、entry route 穿越+证据记录（test_entry_route_check_detects_crossing…）、maneuver/候选级拒绝（test_evaluate_maneuver_clearance_rejects…、test_evaluate_reposition_candidate_rejects…）、forward staging 屏蔽+消费（test_forward_staging_pose_screen_rejects…）；fail-closed 覆盖 digest 不匹配、probe/provenance 无效、几何不完整、无块向后兼容。无 skip/xfail（输出干净）。

局限（charter §9 要求声明）：单元测试通过只证明实现行为，**不能替代真实 CARLA 集成证据**——真实集成证据由本次在线运行 + offline counterfactual 提供（分别证明链路接通与几何消费）。

---

## H. Discrepancies and Defects

**P0：0。P1：0。P2：0。**

| ID | 级别 | 描述 |
|---|---|---|
| P3-1 | P3 | `check_count=28` 是**唯一检查**口径（entry_route=2 为两个 staging 家族各一条 route 的唯一检查），而 24 个候选各自嵌入共享的 entry_route CONFLICT 结果（worst pose 全部相同）。报告若被读作"28 次互相独立的完整几何计算"会有轻微夸大；实际是 2 份 entry route 结果被 24 个候选引用 + 24 次 maneuver swept + 2 次 staging pose。数据本身无错，口径需说明。 |
| P3-2 | P3 | 报告称 "WP2 production integration 14 项"，实测 `test_cap18_03_08_20_wp2_production_integration.py` 为 **15 passed**。计数不准确（多报为少），无正确性影响。 |
| P3-3 | P3 | `run_provenance.json`/result.json 未记录 CLI 启动参数；"live-integration-only 模式"由工件（SAFE_STOP、无 session、无 motion）推断而非直接参数记录。 |
| P3-4 | P3 | teardown stderr `failed to destroy actor 556/557` 与 PHASE1 相同：场景 Actor（ego+泊车车）在进程退出阶段的 client 侧 destroy 噪声；probe 的 22 rig 干净销毁、`cleanup.destroy_errors=[]`、`leftover_vln_actors=0`。服务器侧最终世界状态 NOT_VERIFIED（同 PHASE1 遗留）。 |
| P3-5 | P3 | Reverse calibration 的原始 `captured_at` 不在本运行工件内（profile 来自 cap-sim-loop-11-05）；age 75,787.496s 与 evaluated_at 内部自洽，但校准源时间戳需到 cap-sim-loop-11-05 工件二次核对（超出本次范围，已注明）。 |
| P3-6 | P3 | counterfactual/scene_input 中 Actor 记录的 `captured_at_utc`（12:01:40）是 scene_input 构建时刻而非 CARLA actor 读取时刻（原始帧 1786957 另有字段保留）。几何数据本身未被篡改（与 snapshot/scene_input JSON 级一致），但字段语义上 build-time 与 capture-time 未分离，建议后续拆分字段。 |

报告准确性总体评价：Probe 统计、digest、frame、84 区域、28/24/18+6、clearance 数值、freshness 数值、planner_consumed 两态区分——**全部与原始数据一致**；未发现统计口径混淆（AABB 与 semantic hit 在记录中严格分离）。

---

## I. Final Acceptance Matrix

| 项 | 状态 |
|---|---|
| 动态约束实现（构建/校验/fail-closed/cache-key/几何） | **已完成**（源码 + 单测 + 离线运行证据） |
| 5 个集成点真实门禁 | **已完成**（staging pose / restaging candidate / maneuver swept / entry endpoint / entry route） |
| 真实场景离线消费（28 checks、24 候选拒绝） | **已完成**（独立复算闭环） |
| Actor 557 冲突几何正确性 | **已完成**（0.0000/1.0520/1.0550/0.9451 独立复现） |
| UNKNOWN/attribution 语义保持 | **已完成**（84=78+6 保持 UNKNOWN；AABB≠hit 分离） |
| 在线证据接收与 digest 验证 | **已完成**（received=true, digest_verified=true） |
| 在线候选评估器到达并消费动态约束 | **未完成**（freshness gate 提前 SAFE_STOP；状态诚实标记） |
| Fresh Forward evidence（≥200 样本/≥50 高转角/≥20° envelope/1800s） | **需要真实车辆/仿真运动授权**（生产路径已在源码，证据未采集） |
| Fresh Reverse evidence（5 步真实校准，1800s 窗口） | **需要真实车辆运动授权** |
| 在线动态约束改变规划决策 | **不能由本次评审证明**（在线 0 候选；离线证明消费行为，不证明实时 planner 执行） |
| Actor 运动预测 | **不存在亦未声称**（当前 footprint 静态约束 + 诚实 non_claims） |

---

## J. Next Action

仅限 WP2-B 遗留事项的最小下一步：

1. **（需运动授权，非评审可做）** 在授权的真实 CARLA 会话中执行一次 Forward steering 采集（≥200 usable 样本、≥50 个 |steer|≥0.6、支持包络 ≥20°）与一次 Reverse 5 步校准，使两类证据落入 1800s 窗口，然后重跑同一 live integration 入口，验证在线运行越过 freshness gate 后 `planner_consumed=true` 且动态门禁在真实候选评估中生效——这是把 C 维度从 ACCEPTED_WITH_NOTES 提升为完整 ACCEPTED 的唯一途径。
2. **（纯记录改进）** 在 `run_provenance.json` 中记录实际 CLI 参数（消除 P3-3）。
3. **（字段语义）** 在 dynamic constraint actor 记录中区分 `captured_at_utc`（原始采集）与 `built_at_utc`（约束构建）（消除 P3-6）。
4. **（工件口径）** 恢复 `raw_capture_*_cells/queries` 落盘（延续 PHASE1 遗留），使静态射线逐 query 记录可独立复算。

不建议任何超出 WP2-B 范围的架构改动。

— GLM-5.3 独立验收评审，2026-12-19
