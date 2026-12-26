# CAP-SIM-LOOP-13-C1-R8-02 — 真实 Occupancy 恢复与开放场景泊车就绪度

本轮全部结论来自 2026-12-22 的真实 CARLA 运行（未使用历史 snapshot 冒充 fresh 证据，
未降低阈值，未合成任何传感器数据）。未创建 Kernel Session、未申请 permit、
未调用 `parking.move`、未控制车辆行驶轨迹；Agent-Kernel 未修改。

---

## 0. 结论摘要（先看这里）

1. **R8-01 targeted-probe 修复在真实场景生效**：
   - `StaticMeshActor_93`：**解析成功**（沿 x 方向、z=6.92 m 的探针直接命中自身表面）。
   - `StaticMeshActor_972`：**解析成功**（沿 y 方向、x=0.861 m、z=6.65 m）。
   - `StaticMeshActor_1649`：**ray 已真实命中其自身表面，但仍按 fail-closed 保留 unresolved**：
     同一探针在 bbox 容差带内记录到 2 个 unattributed 命中（网格表面比 CARLA environment
     bbox 宽约 1 cm），按现有规则不得通过。**未修改任何阈值**。
2. **Occupancy UNKNOWN：420 → 391（净恢复 29 个 cell）**，且全部 29 个 cell 都有真实探针支持
   （水平 clear、垂直 clear、地面 VALID、targeted 证据已确认 93/972）。
   `HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED`：**68 → 39**。
3. **bay09**（唯一 boundary-verified 目标 `target:081bfe9f…`）：
   - 0.2 m 构造场景栅格 footprint UNKNOWN：**12 → 7**（5 个恢复）；
   - 0.4 m 生产 route 栅格 footprint UNKNOWN：**6 → 3**（3 个恢复）；
   - 剩余 3 个 cell **全部由 1649 的容差带问题导致**，因此 bay09 仍为
     `DEFERRED_UNKNOWN_OCCUPANCY`。这**不是路线规划失败**（未进入路线搜索）。
4. **开放场景目标发现**：219 个目标、9 个 VALID、5 个 eligible、**2 个 BOUND**
   （`e43d…`、`dd0c…`），**0 个 route-feasible**。
5. **SkillGraph preflight**：两个 BOUND 目标都成功组合出图并被生产 Validator 接受
   （`validation_ok=true`），但 `composition_status=PENDING_EVIDENCE`、
   issue=`SKILL_NOT_EXECUTABLE`，没有 selected candidate，`planning_evidence_present=false`。
   → **Graph 未达到可执行态**。
6. **不具备进入 Kernel-authorized execution 的条件**：
   `Graph READY`（可执行图）= NO；`Kernel authorized` = NO；`motion executed` = NO；
   `ParkingCompletionGate` = 未到达（N/A）。

---

## 1. 环境（运行前记录，未清理、未重启）

| 项 | 值 |
|---|---|
| 主仓 branch / HEAD | `cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5` |
| 主仓 dirty / untracked | 97 modified / 497 untracked（保持原样） |
| Agent-Kernel | 同一 worktree；8 modified + 3 untracked 目录，**未触碰** |
| CARLA | `127.0.0.1:2000`，PID 16644（2026-12-13 启动），`Carla/Maps/UndergroundCarPark`，`synchronous_mode=False`，`dt=0.05` |
| 服务 | Taichu `:8100` 运行中（本轮未调用）；`kernel_host` 未运行 |
| 运行开始世界 | 49 actors：24 streetbarrier + 15 traffic_light + 9 vendingmachine + 1 spectator；**无车辆、无动态 actor** |
| Python | `/home/gaosong/workspace/.venv-carla010/bin/python`（3.10.12）+ `carla 0.10.0`，`PYTHONPATH=src` |

详见 `artifacts/cap-sim-loop-13-c1-r8-02/ENV_STATE.md`。

---

## 2. Fresh run ID 与工件路径

| 阶段 | run / scene ID | 时间（UTC） | 工件 |
|---|---|---|---|
| 构造场景 + 真实观测 + 生产 occupancy + discovery + boundary | scene `discovery:…:ab03-scene-20261222T134532Z-f4611962`；occupancy run `CAP-18.03-06-occupancy-1797947181` | 13:45–13:50 | `artifacts/cap-sim-loop-13-c1-r8-02/scene-01/` |
| 探针级取证（同一 ROI、同一生产函数） | `R8-02-evidence-1797947465` | 13:51–13:55 | `scene-01/occupancy_evidence.json`（17.7 MB） |
| 生产 route 采集（snapshot + 0.4 m 合并 occupancy + in-run discovery + 9 个聚焦视图） | `CAP-18.03-02-02-ab03-scene-20261222T135652Z-f4695316` | 13:56–14:34 | `artifacts/cap-sim-loop-13-c1-r8-02/route-01/` |
| Route 搜索（同一 snapshot 的已保存证据，未重采集） | `CAP-18.03-02-02-R8-02`，`SEARCH_ONLY_SAME_SNAPSHOT_REUSE` | 15:01–16:02 | `artifacts/cap-sim-loop-13-c1-r8-02/route-02/` |
| 变更 cell 的对齐取证（0.4 m 栅格） | `R8-02-region-1797953072` 等 | 15:30 前后 | `route-01/region_evidence_aligned2.json` |

**超时说明（透明记录）**：完整 route runner 在 60 分钟外部 timeout 于搜索阶段被终止
（occupancy/snapshot/model/inventory 已全部落盘）。为不重复 40 分钟采集，route-02
使用**同一 snapshot 的已保存 model/inventory/ego/merged occupancy**，在真实 CARLA 世界中
调用生产 `discover_and_search`；provenance 已写入 `route-02/summary.json`
（`occupancy_source_run_id`、frame、采集时间）。这不是 AABB replay，也没有合成数据。

---

## 3. 真实探针执行与命中

生产 capture 对 14 个 body-height 环境对象各发 2 个方向探针（28 条 `targeted_object`），
并新增执行了 **388 条 horizontal reverse-origin retry**（R8-01 修复：原点落在无关几何体内时
从远端反向重测）。全部 query（origin / endpoint / direction / 每个 hit 的 location、
candidate ids、attribution）保存在 `scene-01/occupancy_evidence.json`。

### 3.1 三个重点对象

| 对象 | 探针放置（R8-01 选择） | 真实命中 | 结论 |
|---|---|---|---|
| `StaticMeshActor_93_SM_0`（`3827002078048554043`） | 轴 x，origin `(0.193, -18.997, 6.92)` → endpoint `(2.413, -18.997, 6.92)`；两方向 | 4 个 UNIQUE hit，全部落在自身 bbox 内（x=0.992/0.993/1.613/1.614） | **resolved**（`unresolved=false`） |
| `StaticMeshActor_972_SM_0`（`8703454625693416110`） | 轴 y，x=0.861，z=6.65；origin `(0.861, -20.207, 6.65)` → endpoint `(0.861, -17.774, 6.65)`；两方向 | 3 个 UNIQUE hit 位于 y=-19.408/-19.06/-18.573 等自身表面 | **resolved** |
| `StaticMeshActor_1649_SM_0`（`4430700345881188715`） | 轴 x，through y=-19.0，**z 从默认 6.4 抬到 6.861**（越过护栏顶），两方向 | 3 个 UNIQUE hit 在其左右侧面（x=0.681 / 0.746）；**另有 2 个 NONE 命中 x=0.671 / 0.756, z=6.861，落在 bbox 容差带内** | **ray_confirmed=true，unresolved=true**（fail-closed，保留 UNKNOWN） |

1649 的 unresolved 原因：CARLA environment bbox 的 x 范围为 `[0.680917, 0.746248]`，
真实网格表面在 x=0.671 / 0.756 处比 bbox 宽约 1 cm，命中点无可归属 bbox →
`UNATTRIBUTED_HIT_INSIDE_BBOX_TOLERANCE`。这是“真实几何 > 粗 bbox”的测量差异，
**不是**探针仍未找到目标；按规则不得放宽，故保留 UNKNOWN。

### 3.2 护栏 actor 1222 / 1223

`actor:1222`（`vln_scene_cap18_03_06_B_north_2`）与 `actor:1223`（`B_north_3`）
是本轮构造的 `static.prop.streetbarrier`（位于 y=-18.874 的侧墙行），在 capture 中作为
**dynamic actor** 记录：

| actor | 覆盖 cell | KNOWN_OBSTACLE | UNKNOWN（`DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE`） |
|---|---|---|---|
| 1222 | 21 | 14 | 7 |
| 1223 | 21 | 8 | 13 |

它们被真实 body-height 射线命中的 cell 记为 obstacle；其余 overlap cell 因 capture 未绑定
“static identity evidence”而保持 UNKNOWN。**UNKNOWN 未被视为 CLEAR**。

---

## 4. Occupancy Recovery（对比 R7）

### 4.1 总量

| 指标 | R7 | R8-02 fresh | 变化 |
|---|---|---|---|
| `KNOWN_CLEAR_AT_TESTED_QUERY` | 2890 | 2919 | +29 |
| `KNOWN_OBSTACLE` | 54 | 54 | 0 |
| `UNKNOWN` | **420** | **391** | **−29** |
| `…TARGETED_OBJECT_MESH_UNRESOLVED` cells | **68** | **39** | **−29** |
| `DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE` | 344 | 344 | 0 |
| `CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE` | 8 | 8 | 0 |

29 个 cell 全部是 `UNKNOWN → KNOWN_CLEAR_AT_TESTED_QUERY`，无任何 obstacle 被降级为 clear。

### 4.2 恢复 cell 的真实观测支持

对每个恢复 cell 检查完整证据（`occupancy_comparison.json.recovered_cells`）：

- horizontal：`KNOWN_CLEAR_AT_TESTED_QUERY`，真实 query 无命中；
- vertical：`KNOWN_CLEAR_AT_TESTED_QUERY`；
- ground：`VALID`；
- targeted：`confirmed_object_ids = [93, 972]`，`unresolved_object_ids = []`；
- 无 dynamic overlap。

例：cell (41,24) x=1.5, y=-19.9 —— 6 条 query，targeted 确认 93+972；
cell (45,33) x=2.3, y=-18.1 —— 同样确认。

### 4.3 bay09 footprint

以发现的候选多边形 `x[-1.682828, 3.723172] × y[-22.19, -19.81]` 计：

| 栅格 | R7 UNKNOWN | fresh UNKNOWN | 剩余位置 |
|---|---|---|---|
| 0.2 m（构造场景 capture） | 12 | **7** | y=-19.9, x=0.1…1.3（7 个） |
| 0.4 m（生产 route 合并栅格） | 6 | **3** | y≈-20.0, x≈0.4/0.8/1.2 |

R8-01 前 R7 的 12 → fresh 7（而非任务假设的 7→6）；两次测量口径不同，这里给出可复核的实际值。
剩余 cell 的 `unresolved_object_ids` 均为 `[1649]`，即 bay09 继续被 1649 的容差带问题阻塞。
**bay09 = `DEFERRED_UNKNOWN_OCCUPANCY`，不是路线规划失败。** bay09 的 boundary 复核仍为
`BOUNDARY_VERIFIED` + `ENTRY_OPEN`。

### 4.4 0.4 m route 栅格的其他状态变化（如实报告）

| 变化 | 数量 | 位置 | 证据与判断 |
|---|---|---|---|
| occupied → clear | 3 | (38,40/41/42) x=-8.0, y=-19.2/-18.8/-18.4 | **已对齐取证**：4 个高度 × 2 轴共 11 条真实 query 全部 0 命中，垂直 clear、地面 VALID；相邻 cell（x=-7.6）仍为 obstacle。R7 的 occupied 由 origin-inside-geometry 射线造成，R8-01 反向重测后为真实 clear |
| occupied → unknown | 4 | (-8.0,-27.6/-27.2/-26.8)、(2.0,-19.2) | 保守方向（obstacle 变 unknown），不构成放宽 |
| unknown → occupied | 2 | (-22.8,-26.8)、(-22.4,-26.8) | 保守方向（真实 body hit） |
| unknown → clear | 74 | 分布在聚焦视图覆盖区 | 均来自聚焦真实观测的 clear 命中/无命中（merge 规则未变） |

这些 cell 均不在 bay09 footprint 内，不改变 bay09 的 deferred 结论。

---

## 5. 全部开放目标发现结果（fresh）

- 目标总数：**219**；`VALID` **9**；`UNKNOWN` 76；`INVALID` 134。
- boundary verified：**1**（`target:081bfe9f…`，bay09）。
- Eligibility（生产 `preflight_targets`）：

| target | eligibility | occupancy | 说明 |
|---|---|---|---|
| `eb30aa59…` | ELIGIBLE | CLEAR | — |
| `f9ee3b5c…` | ELIGIBLE | CLEAR | usable region infeasible |
| `e43d223f…` | ELIGIBLE | CLEAR | — |
| `e3702bfc…` | ELIGIBLE | UNKNOWN | — |
| `dd0cd6f4…` | ELIGIBLE | UNKNOWN | — |
| `b89f9571…` | DEFERRED_TARGET_OCCUPIED | UNKNOWN | 当前观测占用 |
| `9e55f04c…` | DEFERRED_TARGET_OCCUPIED | OCCUPIED | 当前观测占用 |
| `081bfe9f…` (bay09) | **DEFERRED_UNKNOWN_OCCUPANCY** | UNKNOWN | 仅 3 个 1649 容差带 cell |
| `eeda5760…` | DEFERRED_OUTSIDE_COVERAGE | OUTSIDE | 不在当前覆盖 |

Route 结果（`route-02/summary.json`）：

| binding 状态 | 数量 | 目标 |
|---|---|---|
| BOUND | **2** | `e43d223f…`, `dd0cd6f4…` |
| ENTRY_UNRESOLVED | 3 | `eb30aa59…`, `f9ee3b5c…`, `e3702bfc…` |
| DEFERRED_TARGET_OCCUPIED | 2 | `b89f9571…`, `9e55f04c…` |
| DEFERRED_UNKNOWN_OCCUPANCY | 1 | `081bfe9f…` (bay09) |
| DEFERRED_OUTSIDE_COVERAGE | 1 | `eeda5760…` |
| route_feasible | **0** | — |

对比 R7：eligible 4→5，BOUND 1→2，`dd0c…` 从 DEFERRED_UNKNOWN_OCCUPANCY 变为 BOUND；
`e370…` 等仍 ENTRY_UNRESOLVED；bay09 仍 deferred。

---

## 6. Route feasibility 与执行就绪度

两个 BOUND 目标的 round-0 生产规划：

| target | 24 个 connector 的分类 | alignment 确认 | entry 确认 | joint plan |
|---|---|---|---|---|
| `e43d223f…` | `INFEASIBLE_KNOWN_OBSTACLE` **24/24** | 0 | 0 | INFEASIBLE |
| `dd0cd6f4…` | `ALIGNMENT_INCOMPATIBLE` 2 + `INFEASIBLE_KNOWN_OBSTACLE` 22 | 0 | 0 | INFEASIBLE |

两目标的 route state 均为 `CONFIRMED_PHYSICAL_OBSTACLE`（叠加 `INSUFFICIENT_COVERAGE` /
`GEOMETRY_INFEASIBLE`）；共同的前置缺口：`bay_boundary_not_verified`、
`slot_geometry_status:MEASURED_UNVERIFIED_BOUNDARY`、
`entry_geometry_status:…estimated_boundary`、`directional_region_status:UNRESOLVED`、
`live_geometry_not_production_eligible`。

因此：**0 个 execution-ready 候选；0 个 route-feasible；未产生可执行 Execution Plan。**

---

## 7. 最佳真实候选与选择依据

- **`dd0cd6f4a7b676c5b6a2d783`**（朝西 bay，中心 (-6.48,-21.0)，6.006×2.68）：
  2/24 个 connector 已通过几何可行性（其余 22 个被确认物理障碍阻断），是唯一在 connector
  几何层有解的 BOUND 目标；但其 Alignment 阶段 2/2 不可兼容，且 boundary/方向区域未达生产就绪，
  仍不可执行。
- **`e43d223f…`**：24/24 connector 全部被确认物理障碍阻断，规划进展不如 `dd0c…`。
- **bay09 `081bfe9f…`**：唯一 boundary-verified 的构造目标，当前阻塞只是 occupancy UNKNOWN
  （剩余 3 个 0.4 m cell，均由 1649 引起），其 route 尚未被搜索；按任务要求不将其视为路线失败。
  若下一轮能在**不降低阈值**的前提下解决 1649 的网格/bbox 归因，bay09 是最接近全链路的目标。

结论：本轮“最佳真实候选”选 `dd0c…`（可规划性最靠前）；“最接近完整链路的目标”是 bay09。

---

## 8. SkillGraph preflight

对两个 BOUND 目标，生产 `scene_route_discovery` 已调用
`SkillComposer` + `SkillGraphValidator`：

| target | composition_status | validator | issues | planning_evidence_present |
|---|---|---|---|---|
| `e43d223f…` | `PENDING_EVIDENCE` | **ok=true** | `SKILL_NOT_EXECUTABLE` | false |
| `dd0cd6f4…` | `PENDING_EVIDENCE` | **ok=true** | `SKILL_NOT_EXECUTABLE` | false |

- Skill Requirements / Contracts / Graph 组合：完成（图存在且 validator 通过）。
- Entry / Restaging / Alignment 前置检查：`entry_confirmed_count=0`、
  `alignment_confirmed_count=0`、`connector_geometry_feasible_count` 0 或 2。
- Kernel execution preflight：**未执行**——没有可执行 Execution Plan，调用 Kernel 无授权依据。
- 提取的 preflight 工件：`route-02/skillgraph_preflight.json`。

状态区分：
`Graph READY（可执行）` = **NO**；`Kernel authorized` = **NO**；`motion executed` = **NO**；
`ParkingCompletionGate` = 未到达。

---

## 9. 是否具备进入 Kernel-authorized execution 的条件

**不具备。** 本轮没有出现“所有生产安全门通过”的候选，因此不提出 Kernel 执行方案，
也不创建 Session。若未来满足，执行入口应仍为：生产 route → `PENDING_REQUIRED_EVIDENCE`
清零且 selected candidate 存在 → SkillGraph `SKILL_NOT_EXECUTABLE` 消除 →
用户显式授权后才允许创建 Session 并下发 `parking.move`。

---

## 10. 剩余真实阻塞因素

1. **1649 的网格/bbox 归因差距**（bay09 的直接阻塞）：真实网格比 CARLA environment bbox
   宽约 1 cm，产生 bbox 容差带内 unattributed hit。需要“不降低阈值”的归因/测量手段
   （例如可归属该网格的独立证据），当前保持 UNKNOWN。
2. **bay09 仍是 DEFERRED_UNKNOWN_OCCUPANCY**：0.4 m 栅格仅剩 3 个 cell（x≈0.4/0.8/1.2,
   y≈-20.0）。在解决前不得把 UNKNOWN 当 CLEAR，也不得把它当路线失败。
3. **其他开放目标的真实障碍**：`e43d` 24/24、`dd0c` 22/24 connector 被确认物理障碍阻断
   （route state `CONFIRMED_PHYSICAL_OBSTACLE`）；`dd0c` 另有 2 个 alignment 不可兼容。
4. **边界/方向区域就绪度**：BOUND 目标的 slot 仍为 `MEASURED_UNVERIFIED_BOUNDARY`，
   directional region `UNRESOLVED`，`live_geometry_not_production_eligible`。
5. **344 个动态重叠 UNKNOWN**：构造 props / 交通灯以 actor 形式存在，capture 未绑定
   static identity evidence，overlap cell 按规则保持 UNKNOWN（含护栏 1222 的 7 个、
   1223 的 13 个）。这是“不知道”而非“可通行”。
6. **运行环境**：route 采集被 60 min 外部 timeout 终止，其观测 ego（actor 1261，
   `vln_cap18030202_ego`，静止）仍留在世界中；本轮尝试销毁被安全策略拦截，保持原状。
   下轮如获授权可清理该 ego；构造 props 保持不动。

---

## 11. 本轮安全声明与限制

- 没有降低任何阈值；没有把 UNKNOWN 当 CLEAR/FEASIBLE；没有合成传感器数据。
- 没有使用 AABB replay 作为命中证据；所有 hit 均来自真实 `world.cast_ray`。
- 没有创建 Kernel Session / permit，没有 `parking.move`，没有行驶轨迹控制；
  观测 ego 仅静止 spawn + brake hold（与 R7 相同），route 采集运行于同一静止姿态。
- Agent-Kernel 目录未修改；工作区未清理；服务未重启。
- 证据限制：0.4 m 合并栅格是主视图 + 9 个聚焦视图的产物，生产脚本不持久化每 cell 探针；
  本轮已对发生状态变化的 cell 额外做对齐 0.4 m 取证（`region_evidence_aligned2.json`）。

---

## 12. 工件清单

```
artifacts/cap-sim-loop-13-c1-r8-02/
├─ ENV_STATE.md
├─ occupancy_comparison.json          # R7 vs fresh：cell 迁移/原因/恢复证据/bay09/对象解析
├─ route_comparison.json              # R7 vs fresh route：状态迁移、eligibility、BOUND 详情
├─ scene-01_run.log
├─ scene-01/
│  ├─ constructed_scene.json / observation.json / views/
│  ├─ scene_snapshot.json / scene_geometry_model.json
│  ├─ occupancy_capture.json           # run CAP-18.03-06-occupancy-1797947181
│  ├─ occupancy_evidence.json          # run R8-02-evidence-1797947465（探针级）
│  ├─ target_inventory.json / boundary_verification.json
│  └─ report.json / REPORT.md
├─ route-01/
│  ├─ scene_snapshot.json / scene_geometry_model.json / ego_observation.json
│  ├─ discovered_target_inventory.json / occupancy.json
│  ├─ region_evidence_occupied_to_clear.json
│  └─ region_evidence_aligned2.json    # 3 个 occupied→clear cell 的对齐真实证据
├─ route-02/
│  ├─ route_discovery.json             # 219 targets / 5 eligible / 2 BOUND / 0 feasible
│  ├─ skillgraph_preflight.json        # 生产 composer/validator 结果与就绪度分层
│  └─ summary.json                     # SEARCH_ONLY_SAME_SNAPSHOT_REUSE provenance
└─ scripts:
   scripts/cap_sim_loop_13_c1_r8_02_occupancy_evidence.py
   scripts/cap_sim_loop_13_c1_r8_02_occupancy_compare.py
   scripts/cap_sim_loop_13_c1_r8_02_route_search_reuse.py
   scripts/cap_sim_loop_13_c1_r8_02_region_evidence.py
```

R8-01 代码自检：`tests/vln/test_north_w6_required_region_capture.py` **27 passed**。
