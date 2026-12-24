# CAP-SIM-LOOP-13-C1-R9-02 — Fresh Scene-to-Parking Readiness（只读，无运动）

本轮只执行预检、真实感知/规划运行与只读验证。**没有**创建 Kernel Session / Permit，
**没有**调用 `parking.move` 或 `simulation.motion`，**没有**车辆运动，**没有**修改任何
生产代码、阈值或 Agent-Kernel。所有结论来自本轮新产生的真实 CARLA 证据。

> 新增的 4 个脚本仅为只读取证工具（未改动生产模块）：
> `scripts/cap_sim_loop_13_c1_r9_02_{ego_views,deferred_evidence,boundary_fresh,probe_sweep}.py`。

---

## A. Current Experiment Status

| 问题 | 结果 |
|---|---|
| 是否获得 fresh live scene | **是**：snapshot `ab03-scene-20261223T014710Z-f9913403`（2026-12-23T01:47:10Z），ego=现有静止 actor 1261 |
| 是否有 eligible target | **是，5 个**（均为几何/占用上 eligible） |
| 是否有 route-feasible target | **否，0 个** |
| 是否有 execution-ready target | **否，0 个** |
| 是否完成 SkillGraph | 两个 BOUND 目标**已组合并通过 Validator**，但 `PENDING_EVIDENCE`、`SKILL_NOT_EXECUTABLE`（warning）、`planning_evidence_present=false` → 不可执行 |
| 是否通过 Execution Readiness Gate | **否**：`NOT_READY_SAFE_STOP` |
| 是否执行真实运动 | **否**（vehicle_motion = NONE） |
| 是否完成停车 | **否**（未进入执行阶段，ParkingCompletionGate 未到达） |

Fresh occupancy：0.4 m、72×72、origin `(-23.197982, -35.198446)`，
`clear=3073 / occupied=448 / unknown=1663`，digest `58ff507a…`（与 R8-02 同场景完全一致，
但本轮为独立新采集，frames `9919569..10093944`）。9 个 VALID 目标中**仅 bay09
`target:081bfe9f…` 通过本轮 fresh boundary verification**（其余 8 个
`BOUNDARY_UNVERIFIED`）。

---

## B. Target Table（9 个 VALID + 关键聚合）

| target (short) | occupancy | grounding / boundary | planning | SkillGraph | execution | blocking reason |
|---|---|---|---|---|---|---|
| `eb30aa59` | CLEAR | unverified boundary; entry 不可 derive | ENTRY_UNRESOLVED | — | NO | 两个 usable region `INFEASIBLE`（`usable_region_empty`, `bay_boundary_not_verified`；远面还 `entry_heading_incompatible_with_target_heading`, `direction_not_legal`） |
| `f9ee3b5c` | CLEAR | unverified; 入口几何不足 | ENTRY_UNRESOLVED | — | NO | `mouth_offset_exceeds_match:0.796874`、`mouth_segment_too_short:0.371679<0.940000`、`collision_boundary_closes_this_end`、`usable_region_empty` |
| `e43d223f` | CLEAR | unverified; Entry 估计边界 | BOUND / PENDING_REQUIRED_EVIDENCE | PENDING_EVIDENCE（validator ok） | NO | 24/24 connector `INFEASIBLE_KNOWN_OBSTACLE`（known_obstacle_pose_count 148–248）；搜索 15 次均 budget-exhausted（**非穷尽**） |
| `b89f9571` | OCCUPIED（当前观测） | — | DEFERRED_TARGET_OCCUPIED | — | NO | `TARGET_OCCUPIED_IN_CURRENT_OBSERVATION` |
| `e3702bfc` | UNKNOWN | unverified | ENTRY_UNRESOLVED | — | NO | 两个 region `INFEASIBLE`（`bay_boundary_not_verified`；远面 heading/direction 不合法） |
| `081bfe9f` (bay09) | **UNKNOWN（3 cells）** | **BOUNDARY_VERIFIED / ENTRY_OPEN** | 未进入（preflight 即 deferred） | — | NO | `TARGET_OCCUPANCY_UNKNOWN`：3 个 cell 的水平证据只被 `StaticMeshActor_1649_SM_0` unresolved 拖住 |
| `dd0cd6f4` | UNKNOWN | unverified; Entry 估计边界 | BOUND / PENDING_REQUIRED_EVIDENCE | PENDING_EVIDENCE（validator ok） | NO | 2/24 connector 几何可行但 `ALIGNMENT_INCOMPATIBLE`（approach `GEOMETRIC_CONTINUITY_FAILED`、reachability 4/8 与 8/8 `outside_region`、entry `ALIGNMENT_BOUNDARY_UNRESOLVED`）；22/24 障碍 |
| `9e55f04c` | OCCUPIED | unverified | DEFERRED_TARGET_OCCUPIED | — | NO | `TARGET_OCCUPIED_IN_CURRENT_OBSERVATION` |
| `eeda5760` | OUTSIDE | — | DEFERRED_OUTSIDE_COVERAGE | — | NO | `TARGET_OUTSIDE_CURRENT_COVERAGE` / `TARGET_FOOTPRINT_OUTSIDE_GRID` |

聚合：219 targets → `VALID 9 / UNKNOWN 76 / INVALID 134`；eligibility
`5 eligible / 2 occupied / 1 unknown-occupancy / 1 outside`；route
`2 BOUND / 3 ENTRY_UNRESOLVED / 0 feasible`。

工件：`route-01/target_table.json`、`route-01/planning_trace.json`、
`route-01/binding_trace_entry_unresolved.json`。

### B.1 bay09 的三格 UNKNOWN（同场景逐 Cell 因果，补齐 R9-01 缺口）

`route-01/deferred_target_causality.json`（对齐到 route 0.4 m 栅格；8 个 deferred cell
的状态与 route occupancy **全部一致**）：

| route cell | centre (m) | horizontal | vertical | ground | confirmed | unresolved |
|---|---|---|---|---|---|---|
| (59,38) | (0.402, -19.998) | CLEAR（8 queries） | CLEAR | VALID | 93 + **1649** + 972 | **1649 only** |
| (60,38) | (0.802, -19.998) | CLEAR（8） | CLEAR | VALID | 93 + **1649** + 972 | **1649 only** |
| (61,38) | (1.202, -19.998) | CLEAR（8） | CLEAR | VALID | 93 + **1649** + 972 | **1649 only** |

即：这三格**不是**“地面上有障碍”，而是“水平探针无命中、垂直无命中、地面有效”，仅因
0.6 m 邻近带内的 1649 处于 unresolved 而被 fail-closed 拉成 UNKNOWN。主视图原本有 4 格
（x58–61），聚焦视图把 x58 清掉，合并后剩 3 格。

原始探针（节选，完整见 causality 工件）：
- `y=-19.0, z=6.861`：1649 自身面 UNIQUE 命中 x=0.681 / 0.746；同时出现 **NONE** 命中
  x=0.671 / 0.756（比 CARLA environment bbox 宽约 1 cm）→ `_targeted_unresolved` 为 True。
- `y=-18.997, z=6.92`：同样存在 0.671/0.756 的 NONE 命中。
- 机制：hit attribution 容差 **10 mm**（`north_corridor_inventory.py:496`），targeted bbox
  容差 **60 mm**（`north_w6_required_region_capture.py:154/1804`）→ 命中点被判 NONE，
  但仍落在 60 mm 的 `inside_target_bbox` 内。

另外两个 deferred footprint（`b89f9571` 4 格、`9e55f04c` 1 格）的 UNKNOWN 原因不同：
`CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE`（1384/1380、409），与 1649 无关。

### B.2 只读探针布点扫描：存在合法解

`route-01/probe_placement_sweep_1649.json`：对 1649 扫描 **233** 个 (axis, through, z)
布点，**202 个**在真实 CARLA 中满足“命中可归属 + `_targeted_unresolved=False` +
origin 不在几何体内”。

已验证示例（x 轴，through `y=-19.2`，`z=6.88`，正向）：
- origin `(-0.119, -19.2, 6.88)` → endpoint `(1.546, -19.2, 6.88)`
- 命中：`(0.681,-19.2,6.88)` UNIQUE→1649（在 bbox 内）；`0.992/0.993` UNIQUE→93
- **无** NONE/AMBIGUOUS-in-bbox 命中；`confirmed=True`，`unresolved=False`

这说明 1649 的 unresolved **不是目标不可测**，而是当前布点搜索没有枚举
“through 偏移 × blocker-top 高度”的组合。

---

## C. Earliest Blocking Cause

### C.1 最早失败事件（按管线顺序，最优目标 bay09）

1. **事件**：`preflight_targets` 对 `target:081bfe9f…` 返回 `DEFERRED_UNKNOWN_OCCUPANCY`。
2. **具体输入**：fresh occupancy（0.4 m，f9913403）中 bay09 footprint 的 3 格
   `x59–61/y38`（centre y=-19.998）。
3. **具体判定**：`occupancy_for_footprint` 得到 `UNKNOWN` →
   `_target_footprint_status` → `TARGET_OCCUPANCY_UNKNOWN`。
4. **代码位置**：
   - `src/vln/carla/scene_route_discovery.py:403 _target_footprint_status`
   - `src/vln/carla/scene_route_discovery.py:427 preflight_targets`（:466 追加原因）
   - `src/vln/runtime_occupancy.py:434 occupancy_for_footprint`
   - 对象级：`src/vln/carla/north_w6_required_region_capture.py:1703/1706
     _targeted_unresolved`；`:1804` `inside_box = box.contains(..., 0.06)`
5. **原始 evidence**：`route-01/deferred_target_causality.json`——
   3/3 cell 的 `unresolved_object_ids=[1649]`，`confirmed=[93,972]`，
   horizontal CLEAR、vertical CLEAR、ground VALID，且与 route occupancy 状态逐一匹配。
6. **为什么后续无法继续**：deferred 目标不进入 binding / planning / SkillGraph；
   而 bay09 是本轮**唯一** fresh `BOUNDARY_VERIFIED` 的目标，因此整条端到端路径在此处断开。

### C.2 并行阻塞（另外两个 BOUND 目标，进入规划后失败）

- `e43d223f`：24/24 candidates `INFEASIBLE_KNOWN_OBSTACLE`（connector 已知障碍位姿
  148–248），15 次搜索均 `SEARCH_BUDGET_EXHAUSTED`——只证明“预算内未找到路径”，
  不能声称“不存在路径”。
- `dd0cd6f4`：2/24 connector 几何可行（`STRAIGHT_REVERSE`，0 障碍位姿），但
  `alignment_continuity_ok=false`、`alignment_reachability_ok=false`（残差位姿
  4/8、8/8 落在 allowed region 外）、`entry_status=ALIGNMENT_BOUNDARY_UNRESOLVED`
  （`boundary_support_object_not_converted:back`、最小 standoff 未被测量为 clear、
  `directional_usable_region:UNRESOLVED`、`bay_boundary_not_verified`）。
- 其余 3 个 eligible 目标在 binding 阶段 `ENTRY_UNRESOLVED`（slot
  `MEASURED_UNVERIFIED_BOUNDARY`、两个方向 region `INFEASIBLE`）。

---

## D. Minimal Next Action（一个）

**授权一次最小、且不改变任何阈值的探针布点搜索扩展**：
在 `_safe_probe_placement` 中把 **through 轴偏移** 与 **blocker-top z** 组成候选
（当前实现只把 blocker top 与中心 through 配对，through 偏移只与中心 z 配对）。

- 依据：只读扫描 202/233 布点合法；`y=-19.2, z=6.88` 实测 3 个 UNIQUE 命中、无 NONE-in-bbox、
  `unresolved=False`。
- 约束：attribution 10 mm / targeted bbox 60 mm 阈值**不变**；改后必须 fresh 重跑并做
  occupancy diff 与回归；**在重跑实测前不得把 bay09 的 3 格当作 CLEAR**。
- 预期：1649 resolved → 3 格按现有规则有望变 CLEAR → bay09 可能进入 binding/planning；
  这一步只解决“最早证据缺口”，不保证后续 route 一定可行。

本轮**未**实施该代码修改（未获单独授权）。

---

## E. SkillGraph Readiness（分解 + 实际成因）

| 维度 | 状态 | 说明 |
|---|---|---|
| Requirement readiness | **BLOCKED** | 没有 selected feasible `SceneDerivedParkingPlan`；`extract_skill_requirements` 需要一个（`requirement_extraction.py:1324`） |
| Composition readiness | **PENDING_EVIDENCE** | composer 在 evidence gaps / unmet preconditions / unresolved constraints 非空时置 PENDING（`composer.py:1517`） |
| Instantiation readiness | NOT_REACHED | 无 selected candidate，无可绑定的 staging/alignment/entry 实际参数 |
| Node readiness | PARTIAL | compute/verify 为 implemented；`vln.binding.target` / `vln.scene.observe` / `vln.scene.reobserve` 为 DECLARED；motion 为 DELEGATED；reverse contract 未注册 |
| Graph readiness | **NOT_READY** | 图存在且 validator `ok=true`，但 `SKILL_NOT_EXECUTABLE` 仅是 DECLARED skill 的 warning（`validator.py:1008`） |
| Execution readiness | **NO** | 无 selected candidate / execution plan / Kernel 授权 |

`PENDING_EVIDENCE / SKILL_NOT_EXECUTABLE / planning_evidence_present=false` 的真实链条：

1. joint planner 无 selected candidate（e43d 障碍 / dd0c alignment+entry）；
2. `_is_assessment_candidate`（`scene_route_discovery.py:826`）要求 classification 属于
   `_ASSESSMENT_CANDIDATE_CLASSES`（:815）且
   `known/unknown/outside pose count == 0`（:846–851）→ 两个目标全部候选被拒；
3. `_planning_evidence`（:904）因此返回空 `PlanningEvidence()`（:911）；
4. composer 收到空规划证据 → `PENDING_EVIDENCE`；
5. validator 的 `SKILL_NOT_EXECUTABLE` 来自 DECLARED 契约，severity=warning，
   `validation.ok` 仍为 True —— **它不是执行阻塞点**。

工件：`route-01/skillgraph_readiness.json`。

---

## F. Execution Readiness Gate（只读）

`route-01/readiness_gate.json` 结论：**`NOT_READY_SAFE_STOP`**，无运动。

- PASS：dynamic actor 有效（ego 1261 静止 0 m/s，无其它移动体）、snapshot fresh、
  规划与逐 cell 证据同场景（8/8 cell 状态一致）。
- FAIL：target eligible / occupancy 无安全 UNKNOWN（bay09 3 格）/ approach / alignment /
  staging / entry / SkillGraph / execution plan。
- PARTIAL：forward–reverse 证据（dd0c 逆向 connector BIDIRECTIONAL_VALID，但无 reverse 契约、未执行）。
- NOT_REACHED：swept hull clearance、tracking feasibility。
- NOT_EVALUATED：Kernel 契约（未请求 Session/Permit）。

---

## G. Evidence Bundle

目录：`artifacts/cap-sim-loop-13-c1-r9-02/`

```
baseline.json / BASELINE.md              # Phase 0 基线（含输入哈希）
manifest.json                            # 21 个工件 sha256 + 时间线
route-01/
  scene_snapshot.json / scene_geometry_model.json / ego_observation.json
  discovered_target_inventory.json       # 219 targets / 9 VALID
  occupancy.json                         # 0.4 m merged (3073/448/1663)
  route_discovery.json                   # 5 eligible / 2 BOUND / 0 feasible
  deferred_target_evidence.json          # 逐 cell 原始 cells + probes + hits
  deferred_target_causality.json         # bay09 3 格因果（1649 only）
  boundary/boundary_verification.json    # fresh：仅 081bfe9f verified
  binding_trace_entry_unresolved.json    # ENTRY_UNRESOLVED 具体 blockers
  probe_placement_sweep_1649.json        # 233 tested / 202 clean
  target_table.json / planning_trace.json
  skillgraph_readiness.json / readiness_gate.json
scene-views/                             # fresh RGB / depth / semantic（临时传感器已销毁）
```

时间线（本地）：09:47 baseline+snapshot → 10:11 discovery → 10:22 merged occupancy →
10:28 逐 cell 因果 → 11:14 route 搜索完成 → 11:18 fresh views → 11:19 fresh boundary →
11:22 1649 布点扫描。CARLA/Taichu 未重启；Agent-Kernel 干净（`dcd1341`，0/0）；
遗留 ego 1261 继续作为静止观测车使用，未删除。

---

## H. 结论（不夸大）

系统当前达到：**fresh 场景感知 ✔ / occupancy ✔（含未知保持）/ 开放目标发现 ✔ /
target grounding 与 boundary 部分 ✔ / 场景驱动规划 ✔（真实失败原因可追溯）/
SkillGraph 组合+验证 ✔（但 PENDING_EVIDENCE）/ 执行就绪 ✘ / 真实运动 ✘ / 停车 ✘**。

最早的真实阻塞是 bay09 的 1649 归因缺口（一个 1 cm 网格/bbox 差异引发的 fail-closed）；
它可在一个不降低阈值的布点搜索扩展下被重新测量。**本轮不执行该修改，等待单独授权。**
