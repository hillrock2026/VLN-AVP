# CAP-SIM-LOOP-13-C1-R9-03 — Stable Object Attribution Recovery & Open-Scene Executability

- 任务：只修复 `_safe_probe_placement` 的候选组合枚举，使 `StaticMeshActor_1649_SM_0` 取得稳定真实归属，再重跑开放场景规划。
- 本轮性质：**只读感知 + 离线规划/SkillGraph 验证**。没有 Kernel Session / Permit / `parking.move`，没有车辆运动、没有生成或移动任何 Actor。
- 结论：`NO_EXECUTABLE_TARGET`（1649 归属与占用已恢复；开放场景仍无满足全部规划与技能层就绪条件的目标）。

---

## A. Baseline（Phase 0）

### A.1 Git

| 项 | 开始 | 结束 |
|---|---|---|
| 主仓库 branch / HEAD | `cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5` | 同左 |
| modified tracked | 97 | 97 |
| untracked entries | 508 | 510（新增 R9-03 boundary 脚本与本报告；`artifacts/` 已作为目录整体未跟踪） |
| Agent-Kernel branch / HEAD | `main` / `dcd1341d768cacd50af640fb47ab627dbf3e1f5e` | 同左 |
| Agent-Kernel `git status --porcelain` | 0 行 | 0 行 |

主仓库原有 97 个 tracked 修改全部保留；本轮只改动下述 2 个 tracked 文件，并新增 2 个只读脚本与报告。Agent-Kernel 全程未触碰。

### A.2 服务与场景

- CARLA `127.0.0.1:2000`，map `Carla/Maps/UndergroundCarPark`；另有 3000 端口 CARLA 未触碰。
- ego 1261（`vehicle.dodge.charger`, `role_name=vln_cap18030202_ego`），起点 `(-8.998, -20.9984, 5.7908)`，速度 0.0 m/s。
- Actor 总数 50（1 车 + 24 streetbarrier + 9 vendingmachine + 15 traffic_light + spectator），全程未变。
- Taichu `:8100` 运行中但本轮未调用；Agent-Kernel host 未运行。
- R9-02 输入证据：`artifacts/cap-sim-loop-13-c1-r9-02/route-01/`，旧 occupancy digest `58ff507a…`。

---

## B. Root Cause & Fix（Phase 1）

### B.1 真实枚举缺口

`_safe_probe_placement`（`src/vln/carla/north_w6_required_region_capture.py`）原先生成四组候选：

1. `(t_center, z_center)`；
2. `(t_center, z 分数)`；
3. `(through 偏移, z_center)`；
4. `(t_center, blocker-top)`。

即 **through 偏移只与中心 z 组合，blocker-top 只与中心 through 组合**，二者从未交叉。

用 R9-02 实测盒（1649 `x[0.680917,0.746248] y[-19.252166,-18.747834] z[5.8,7.7]`，base 972 `z top=6.800001`，column 93 `z[5.8,8.6]`）复现：旧实现选中 `(-19.0, 6.861001)`（base top + 60 mm + 1 mm）。真实射线在该处出现
`x=0.670768` 与 `x=0.756398` 的 **NONE** 命中，落在 60 mm 目标包围盒内、却在 10 mm 归属容差外，导致 `_targeted_unresolved=True`。R9-02 扫描已证明该 NONE 只出现在 `y=-19.0` 中心线；`y∈[-19.20,-19.05]` 对 `z≥6.88` 全部可归属。

### B.2 最小修改

- 新增 `_dedupe_probe_placements()`：仅去除重复/近重复 `(through,z)`，保留首次顺序。
- 候选新增 **blocker-top × through-offset 交叉组合**（通用、由场景几何驱动，无对象 ID 特判、无坐标硬编码）。
- 选择逻辑：优先双向干净；否则取“最高 z（越过 blocker）→ 距中心线与包围盒边缘最远（through 四分之一点）”的单向候选；仍无则返回中心位姿，保持 fail-closed。
- 未改动归属容差（10 mm）、目标包围盒容差（60 mm）、占用/路线/Entry 阈值或任何其他模块。

修改前后（同一实测场景，仅分析用途）：候选评估数 36 → **140**；模型干净候选 1 → **27**；选中 `(-19.0, 6.861001)` → **`(-19.131126, 6.861001)`**（位于 R9-02 实测清洁带）。

### B.3 修改文件与测试

| 文件 | 修改前 SHA256 | 修改后 SHA256 |
|---|---|---|
| `src/vln/carla/north_w6_required_region_capture.py` | `17577536…` | `0783ff12…` |
| `tests/vln/test_north_w6_required_region_capture.py` | `c9377099…` | `a3b7f896…` |

新增测试：交叉组合选中 R9-02 合法候选带；包围体全封闭时仍 fail-closed；候选去重。

| 测试集合 | 结果 |
|---|---|
| `test_north_w6_required_region_capture.py` | **30 passed** |
| runtime occupancy / live observation / dynamic attribution / scene geometry | **88 passed** |
| route discovery / scene snapshot / scene constraints | **55 passed** |

共 **173 passed**（Python 3.13 基座环境，`PYTHONPATH=src`）。

---

## C. Stable Attribution（Phase 2）

两次独立生产捕获（`capture_target_region → capture_required_region → _targeted_probe`），不同帧：

| run | frames before → after | 1649 unresolved | 1649 confirmed |
|---|---|---|---|
| `R9-03-probe-1797998904-r0` | `10982779 → 11055375` | **False** | True |
| `R9-03-probe-1797999483-r1` | `11055446 → 11129285` | **False** | True |

两次命中完全一致（through `-19.131126`, z `6.861001`, 轴 x）：

| 方向 | 命中 | 归属 | 候选 ID | 在目标盒内 |
|---|---|---|---|---|
| +x | `(0.680917,-19.131126,6.861001)` | UNIQUE | `4430700345881188715`（1649） | True |
| +x | `(0.992315,-19.131126,6.861001)` | UNIQUE | `3827002078048554043`（93） | False |
| +x | `(0.993315,-19.131126,6.861001)` | UNIQUE | `3827002078048554043`（93） | False |
| -x | `(0.746248,-19.131126,6.861001)` | UNIQUE | `4430700345881188715`（1649） | True |

- NONE 命中 **0**；AMBIGUOUS 命中 **0**；unresolved **False**。
- 对象身份按名称与 ID 复核一致，无硬编码 ID 参与选择。
- 反向射线 origin `(1.546248,-19.131126,6.861001)` 位于 column 93 的盒内，因此该方向不作为主证据；前向射线独立到达目标。

---

## D. Occupancy Recovery（Phase 2）

### D.1 bay09 三格逐格证据

| route cell | centre (m) | R9-02 | R9-03（两次一致） | horizontal | vertical | ground | unresolved |
|---|---|---|---|---|---|---|---|
| (59,38) | (0.402,-19.998) | unknown | **KNOWN_CLEAR_AT_TESTED_QUERY** | CLEAR | CLEAR | VALID | 空 |
| (60,38) | (0.802,-19.998) | unknown | **KNOWN_CLEAR_AT_TESTED_QUERY** | CLEAR | CLEAR | VALID | 空 |
| (61,38) | (1.202,-19.998) | unknown | **KNOWN_CLEAR_AT_TESTED_QUERY** | CLEAR | CLEAR | VALID | 空 |

三格不再是“仅由 1649 unresolved 拉成 UNKNOWN”；两次独立帧结论一致。

### D.2 新旧 occupancy digest

| | digest | clear | occupied | unknown | frames |
|---|---|---|---|---|---|
| R9-02 | `58ff507a699eda27034d0c9b4d8bbbaa4e8733b7b87d4b14f2ea8f1aa4d65d58` | 3073 | 448 | 1663 | 9919569–10093944 |
| R9-03 | `bd77b7da60af194af5aae8b7d7d6093f401053384d6f17df3978f59e72333d6e` | 3084 | 447 | 1653 | 11138207–11475831 |

状态迁移（新鲜射线采样差异已如实保留）：

- `unknown→clear` 12：bay09 三格 `(59/60/61,38)`；bay09 邻行 `(59,39)、(59,42)、(61,42)、(62,42)`；y≈-34.4/-34.8 的边界行 `(58,0..2)、(59,2)、(61,2)`。
- `unknown→occupied` 1：`(41,19)`；`occupied→unknown` 2：`(59,1)、(62,2)`；`clear→unknown` 1：`(66,1)`。

边界行/邻行的少量变化来自两次 fresh 采样的覆盖差异，**不能归因于 1649 修复**；bay09 三格均有同场景、同 cell 的 fresh 证据。

### D.3 仍然存在的 UNKNOWN（与 1649 无关）

- `b89f9571…` 4 格、`9e55f04c…` 1 格：两次 fresh 均为
  `CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE`（已确认对象包围盒与 cell 重叠），unresolved 为空。
- 结论：1649 已稳定归属，但场景中仍有独立来源的 UNKNOWN；本轮没有把它们改成 CLEAR。

---

## E. Open-Scene Planning（Phase 3）

Fresh scene：`ab03-scene-20261223T042811Z-f11132301`（ego 1261 复用，`control_applied=false`）。

### E.1 目标阶梯

| 状态 | 数量 | 说明 |
|---|---|---|
| 发现目标 | 219 | INVALID 134 / UNKNOWN 76 / VALID 9 |
| VALID | 9 | 与 R9-02 相同集合 |
| ELIGIBLE | **6** | R9-02 为 5；bay09 首次进入 |
| BOUND | **3** | e43d、dd0c、**bay09** |
| ROUTE_FEASIBLE | **0** | — |
| EXECUTION_READY | **0** | 规划与技能层均未就绪 |

Fresh boundary：仅 bay09 `BOUNDARY_VERIFIED / ENTRY_OPEN`；其余 8 个 `BOUNDARY_UNVERIFIED`。

### E.2 关键目标与最早阻断

| target | 阶梯 | 关键证据 | 最早阻断 |
|---|---|---|---|
| **bay09** `081bfe9f…` | BOUND；OBSERVED_CLEAR；0 feasible | 24 connector：18 known-obstacle / 4 geometry-infeasible / 2 OBSERVED_CLEAR；路线搜索 12+10 次 `ROUTE_FOUND`；connector 0 obstacle / 0 unknown / 0 outside；`alignment_continuity_ok=true`；Entry `ENTRY_ROUTE_OK`（5.603 m，目标 `(1.020172,-21.0)`，heading 0°） | **Alignment reachability**：8 个生产终端残差位姿（lat/lon ±0.100 m，heading ±1.5°）全部 `outside_region` → `ALIGNMENT_UNREACHABLE:alignment_stop_outside_region`；无 joint candidate `feasible=true` |
| `e43d223f…` | BOUND；CONFIRMED_PHYSICAL_OBSTACLE | 24/24 known obstacle；round0 15/15、round2 12/12 `SEARCH_BUDGET_EXHAUSTED` | 已知障碍；**预算耗尽 ≠ 已证明不存在路径** |
| `dd0cd6f4…` | BOUND；CONFIRMED_PHYSICAL_OBSTACLE | 22 known-obstacle + 2 GEOMETRY_INFEASIBLE；round0/2 `SEARCH_CLOSURE_BLOCKED` 15/13；round0 `CONNECTOR_GEOMETRIC_ALIGNMENT_NOT_CONFIRMED` | 搜索闭包受阻 + 已知障碍/下游对齐 |
| `eb30aa59…` / `e3702bfc…` | ENTRY_UNRESOLVED | `TARGET_BINDING_NOT_PLANNABLE` | Entry/可用区域不可派生 |
| `f9ee3b5c…` | ENTRY_UNRESOLVED | `usable_region_assessment_infeasible` | 可用区域评估不可行 |
| `b89f9571…` / `9e55f04c…` | DEFERRED_TARGET_OCCUPIED | `TARGET_OCCUPIED_IN_CURRENT_OBSERVATION` | 当前观测占用 |
| `eeda5760…` | DEFERRED_OUTSIDE_COVERAGE | `TARGET_OUTSIDE_CURRENT_COVERAGE` | 覆盖范围外 |

### E.3 Forward / Reverse

- 生成的 connector family 同时包含前向（`STRAIGHT_FORWARD`、`DUBINS_LSL/LSR` 等）与含倒车弧的 family（`STRAIGHT_REVERSE`、`DUBINS_RSR/RSL/RLR/LRL`）。
- 三个 BOUND 目标的实际路线搜索 `gear_transitions_total = 0`、`reverse_segments_total = 0`：找到的路线均为前向；本轮**没有**执行倒车，也**没有**证明倒车不可行。
- bay09 的两条 `OBSERVED_CLEAR` connector 为 `DUBINS_RSL_r3.30/r4.50`；它们未改变 Alignment reachability 结论。
- 未强制 Reverse 获胜；Forward 未被排除。

### E.4 SkillGraph readiness

| 维度 | 结果 |
|---|---|
| Requirement readiness | **BLOCKED**：无 selected feasible `SceneDerivedParkingPlan`，`planning_evidence_present=false` |
| Composition readiness | **PENDING_EVIDENCE**（3 个 BOUND 目标） |
| Instantiation readiness | NOT_REACHED |
| Validator | `validation_ok=true`，但 `SKILL_NOT_EXECUTABLE` 仅为 DECLARED skill 的 warning，不构成执行就绪 |
| Execution readiness | **NO**：无 route-feasible / selected candidate / execution plan |
| Kernel authorization | 未请求（ABSENT_BY_DESIGN） |
| ParkingCompletionGate | 未到达 |

### E.5 Phase 4 判定：11 条就绪条件

| # | 条件 | 结果 |
|---|---|---|
| 1 | 目标身份与边界有效证据 | 仅 bay09 满足 |
| 2 | 占用充分、UNKNOWN 不被当空闲 | bay09 三格 CLEAR；其余目标不满足 |
| 3 | 真实可行停车路线 | **全部不满足（0 route-feasible）** |
| 4 | 路线满足转向/曲率/距离/偏差/碰撞 | bay09 connector 层满足（0 obstacle），joint 层未成立 |
| 5 | 停车姿态满足 Alignment | bay09 **不满足**（reachability outside region） |
| 6 | Entry 路径连续可行 | bay09 满足（`ENTRY_ROUTE_OK`） |
| 7 | Forward/Reverse 能力有有效证据 | 仅前向路线；倒车未执行、未证明不可行 |
| 8 | Evidence / TTL / provenance | fresh，但 `required_evidence` 仍未闭合 |
| 9 | Skill Requirements / Contracts / Graph 完整 | 不完整（BLOCKED / PENDING_EVIDENCE） |
| 10 | Validator 与 execution readiness gate 实际通过 | 不通过 |
| 11 | 无未解决关键 UNKNOWN | 不满足 |

**EXECUTION_READY 目标数：0。** 即使未来出现，本轮也只能表述为“规划与技能层就绪”，不等于 Kernel 授权、执行成功或泊车完成。

---

## F. Final Verdict

**`NO_EXECUTABLE_TARGET`**

- 1649：通过两次独立 fresh 观测取得稳定、唯一、可复核的真实归属；bay09 三格占用据此合法更新为 CLEAR。
- 开放场景：bay09 首次从 `DEFERRED_UNKNOWN_OCCUPANCY` 前进到 `BOUND`，并在 connector 几何、路线搜索与 Entry 上取得真实进展；但 **Alignment reachability** 使所有 joint candidate 失败，`route_feasible=0`。
- 因此本轮**没有**产生满足全部规划与技能层执行就绪条件的停车目标。

---

## G. Integrity

### G.1 文件

修改（tracked，均在原 dirty 工作树内追加）：

- `src/vln/carla/north_w6_required_region_capture.py`
- `tests/vln/test_north_w6_required_region_capture.py`

新增：

- `scripts/cap_sim_loop_13_c1_r9_03_probe_evidence.py`（只读证据采集）
- `scripts/cap_sim_loop_13_c1_r9_03_boundary_fresh.py`（只读边界验证）
- `artifacts/cap-sim-loop-13-c1-r9-03/`（baseline、phase2、route-01、boundary、analysis、target_table、integrity、manifest）
- 本报告

### G.2 服务与副作用

| 项 | 结果 |
|---|---|
| CARLA | 未重启；2000/3000 均保持原状 |
| Taichu 8100 | 未重启、未调用 |
| Agent-Kernel | `main` / `dcd1341`，status 0 行，未修改 |
| Kernel Session / Permit / `parking.move` | 全部 ABSENT_BY_DESIGN |
| 车辆控制 / 运动 | NONE；ego 1261 速度 0.0、位姿未变 |
| Actor 生成/销毁 | NONE；Actor 总数 50 前后一致 |
| 历史运行工件 | 未清理、未覆盖 |

### G.3 Manifest

`artifacts/cap-sim-loop-13-c1-r9-03/manifest.json` 记录本目录全部工件的 SHA256、时间线与输入哈希。
