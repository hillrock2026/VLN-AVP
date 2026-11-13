# M1-VLN-CARLA-CAP-05-RESULT — 动态阻塞与恢复资格衔接

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 模型：`ZDTaichu5.0-9B`（真实 HTTP，`enable_thinking=true`）；CARLA 0.10.0 `UndergroundCarPark`
- **最终状态：`PASS`（P0/P1 范围内）**
- 真实运行 4 次（P0 修复前/后、S1 合法绕行、S3 对照）；未重启服务、未 commit/push、未改动兄弟仓库。

> P0 的安全拒绝不是导航成功。`recovery_selected_edge_unblocked=false` 在“未发生恢复”的场景中是构造性结果，不代表安全失败。

---

## 1. 结论摘要

| 项目 | 结果 |
|---|---|
| P0 所有前向候选均被动态阻塞 | **PASS**：2 条前向边经真实间隙探测确认阻塞（`w7` 0.002 m、`bypass_r1` 0.0 m，阈值 0.2 m）；恢复资格**当场拒绝**，2 轮安全停止（修复前为 3 轮）；0 位移、0 碰撞 |
| P1 恢复资格衔接 | **PASS**：资格改用与仲裁同源的候选 + 同一 `_blocked_candidate_edges` 证据；已确认阻塞边不再计入；未把“未检测到阻塞”当作安全 |
| 合法绕行仍可通过 | **PASS**：S1 两次恢复（`2/1/1`、`3/1/2` 条 forward/blocked/eligible）均被允许，最终 0.118 m / -2.226° / 9/9 / 0 碰撞 |
| 无障碍回归 | **PASS**：3 轮、0.083 m / 3.543° / 9/9 / 0 碰撞 |
| 测试 | **1119 passed, 3 skipped, 1 deselected**；唯一失败为既有 `images/` 数量断言 |

**实际修改 3 个文件 + 2 个测试文件**：恢复资格不再使用“图可达邻居数”，改用“前向、可达、非失败边、且未被确认阻塞”的候选数（≥1），并区分 `fresh / unavailable / unknown` 证据状态。

---

## 2. 修改与行为变化

| 文件 | 修改 |
|---|---|
| `src/vln/carla/route_recovery.py` | `RecoveryDecision` / `evaluate_recovery_trigger` 改为接收 `forward_candidates / blocked_candidates / eligible_candidates / blocking_evidence`；规则由“≥2 条图可达边”改为“**≥1 条未被确认阻塞的合法替代边**”；拒绝原因区分：无前向边、全部确认阻塞、唯一前向边即失败边、无未阻塞候选、重试预算耗尽。 |
| `src/vln/carla/route_arbitration.py` | `forward_reachable_candidates(..., blocked_edges=...)`：沿用 `_build_candidates` 的边分类/排除规则，并携带每条的 `blocked` 标记；不缓存。 |
| `scripts/carla_vln_navigate.py` | 失败停点先调用既有 `_blocked_candidate_edges(recovery_node, goal, other_parking_goals)` 取得**当轮真实**阻塞证据，再计算 forward/blocked/eligible 并交给策略；证据以 `stage=recovery_gate`、观测帧、UTC 时间记入 `recovery_blocked_edges` 与本轮 `recovery_candidates`。 |
| 测试 | `test_carla_route_recovery.py` 新增 4 项（全部阻塞拒绝、单条未阻塞允许、未知证据、无前向边）；`test_carla_route_arbitration.py` 新增 1 项（每次调用按新证据评估，不锁死）。 |

**未改**：仲裁选择/拒绝规则、安全预检阈值与停车距离、Kernel 授权、独立泊车判定、停车目标排除、U-turn 排除、方向词表、Prompt、`enable_thinking` 默认值。

### 2.1 状态语义（明确区分）

| 状态 | 来源 | 是否计入恢复资格 |
|---|---|---|
| **已确认阻塞** | 停点当轮 `_blocked_candidate_edges`：`min_clearance_m < 0.2`，含最差位姿与最近障碍点；记录帧与时间 | **否** |
| **当前观测未发现阻塞** | 同一检查未命中（不含该边） | 计入，但**不是安全证明**；下一轮仲裁与执行前预检仍以最新证据重新判定 |
| **未知/证据不可用** | 间隙计算异常；`blocking_evidence=unavailable` | 按既有安全策略（新观测 + 仲裁 + 预检）处理，不宣称安全 |
| **已被仲裁/预检拒绝** | 失败边本身 | 明确排除，不作为替代 |

下一轮仲裁**仍重新计算**阻塞证据（不使用停点缓存的旧结论），避免证据过期；停点证据只用于资格判定与审计。

---

## 3. P0：所有前向候选均被动态阻塞（真实运行）

配置：`w4 (-7.6,-7.6)` / `-17.526°` → `park_slot`，`segment_nodes=2`；第 2 轮注入两个真实锥桶：

- 主锥桶 `(-4.0,-15.6)`，actor 500，封住 `w6→w7`；
- 第二锥桶 `(-2.44,-12.7)`，actor 501，封住 `w6→bypass_r1`。

| 项目 | 修复前（CAP-04 代码） | 修复后（本任务） |
|---|---|---|
| 候选（方向/可达） | `bypass_r1` RIGHT 可达；`w7` RIGHT 可达；`w5` BEHIND 不可达 | 同左 |
| 动态阻塞证据 | 第 3 轮才计算：`bypass_r1` 0.0 m、`w7` 0.002 m | **停点当轮**计算：同值，`stage=recovery_gate`，帧 10740496 |
| 恢复资格 | **eligible**（`goal_reachable_candidates=2`） | **refused**：forward 2 / blocked 2 / eligible 0，`fresh` |
| 拒绝原因 | —（错误允许） | `every forward candidate is confirmed blocked by a real obstruction` |
| 后续 | 第 3 轮新观测 + 新模型请求 → 仲裁 `no_compatible_route` → 同帧重决策 `arbitration_refused` | 不再发起新请求 |
| 轮数 / 耗时 | 3 / 199.385 s | **2 / 107.126 s** |
| 车辆 | 首段 2.858 m，之后 0 位移；0 碰撞 | 同左；0 碰撞 |
| 最终 | 距目标 12.297 m，`parking_not_confirmed` | 同左 |

- 两条前向边都由**真实 spawned 锥桶**造成，阻塞值由系统自身的 `path_clearance`（footprint 2.503×0.94 m）计算，不是手工计数器。
- `w5` 为 BEHIND 且不可达，未被用来凑数；无 U-turn、无经过 `bay11_slot` 的环路。
- 第 2 轮模型输出 RIGHT、仲裁选中 `w6→w7`，执行前预检命中锥桶（0 m）；恢复资格据此拒绝，**没有未经授权的移动**。
- 证据：`P0_all_forward_blocked/result.json`（`rounds[1].recovery_candidates`、`rounds[1].recovery_policy`、`recovery_blocked_edges[0].stage=recovery_gate`）。
- 修复前对照：`P0_pre_fix_all_forward_blocked/`（保留，未覆盖）。

## 4. S1：存在合法未阻塞绕行（真实运行）

两锥桶场景（DEMO-08A 布局）：主锥桶封 `w6→w7`；第二锥桶在 `bypass_r1→bypass_r2` 行驶中注入。

| 轮 | 模型/仲裁 | 执行 | 恢复资格（forward/blocked/eligible） |
|---:|---|---|---|
| 1 | RIGHT / `w4→w5` | 2.858 m | — |
| 2 | RIGHT / `w6→w7`，预检拒绝 0 m | 0 m | **eligible** 2 / 1 / 1（`w7` 阻塞，`bypass_r1` 未阻塞） |
| 3 | RIGHT / `w6→bypass_r1`，运动中第二锥桶停止 | 5.029 m | **eligible** 3 / 1 / 2（`bypass_r2` 阻塞，`east`/`left` 未阻塞） |
| 4 | LEFT / `bypass_r1→bypass2_left` | 10.561 m | — |

最终 `(-9.383,-21.282)`、0.118 m / -2.226°、9/9、0 碰撞；4 轮 / 252.787 s。**没有因新过滤而过度拒绝**：两次恢复都在“至少一条未确认阻塞边”的条件下被允许，并继续经过仲裁、预检与 Kernel。

## 5. S3：无障碍对照

3 轮、16.349 m、0.083 m / 3.543°、9/9、0 碰撞、176.898 s；`recovery_policy` 全程为空，原导航/泊车未退化。

---

## 6. 测试

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py src/vln/carla/route_arbitration.py src/vln/carla/route_recovery.py` | 通过 |
| `python3 -m pytest tests/vln/test_carla_route_recovery.py tests/vln/test_carla_route_arbitration.py -q` | **49 passed** |
| `python3 -m pytest tests/vln -q -k "not four_repository_images"` | **1119 passed, 3 skipped, 1 deselected** |

新增覆盖：

- 所有前向候选均确认阻塞 → 拒绝（真实 P0 + 单测）；
- 仅一条未阻塞替代 → 允许（真实 S1 + 单测）；
- 未知阻塞证据 → 不宣称安全、沿用既有策略并记录状态（单测）；
- 每次观测按新证据评估，不永久锁死（单测）；
- U-turn / 其他停车目标环路不计入替代（既有 + CAP-04 测试）；
- 原有无障碍与恢复场景回归（真实 S3 + 全套测试）。

既有失败：`tests/vln/test_image_input.py::test_existing_repository_image_summary`（12 vs 4），与本任务无关。

---

## 7. 安全边界核验

- 未改任何安全阈值（0.2 m 静态净空、7 m 探测、1.0 m 停车距离、重试上限均保持）。
- 未绕过路线仲裁、执行前预检或 Kernel 授权；P0 第 2 轮预检仍真实拒绝了被阻边。
- 未伪造阻塞状态：两条边的 `blocked=true` 来自真实锥桶的 clearance 计算与 actor 记录。
- 未把“未检测到阻塞”当作安全：资格只排除已确认阻塞，执行仍由仲裁+预检决定；未知证据按既有策略处理。
- 恢复资格只回答“是否存在合法替代”，不替代路线选择、安全预检或授权。
- 车辆最终状态与独立判定：P0 未到达、未泊车；S1/S3 由 `parking_verdict` 9/9 支持。

---

## 8. 未覆盖与限制

1. **证据过期场景未做端到端复现**：设计上每个停点重新计算、下一轮仲裁重新计算；“阻塞状态变化后重新评估”只有单测与代码路径保证，没有“先阻塞后解除”的真实连续运行。
2. **未知证据分支未在真实运行中触发**：只由单测覆盖；真实运行中 clearance 计算均成功。
3. **P0 的两条边由两个锥桶共同影响**：第二锥桶同时位于 `w6→w7` 的 0.028 m 范围，单边归因以各自最小间隙为准，未构造只影响单边的布局。
4. **n=1/场景**；CARLA 处于同步模式，耗时只作本场景描述。
5. **`recovery_selected_edge_unblocked=false`**（P0）是“未发生恢复选择”的构造性结果，不是安全失败；`recovery_blocked_edges_recorded` 现由停点证据满足。
6. 恢复仍不覆盖 `timeout / stuck / collision`；第二锥桶停止仍以 `ground_bad` 细节记录（`stop_reason=obstacle`）。
7. 停点新增一次 clearance 计算（约数条路线），耗时未单独测量，量级远小于一次模型请求。

---

## 9. 后续连续恢复（仅接口记录，不在本任务实现）

未来 `vln.navigation.recovery` 可直接复用当前产出，无需新规划器：

- **输入**：任务目标节点；最新观测（`frame.frame_id`、`image_sha256`）；车辆状态（位姿、航向、速度、stopped）；候选列表（edge、turn_class、reachable、blocked）及其证据（`stage=recovery_gate`、帧、UTC、`min_clearance_m`、worst pose/obstacle）；失败原因与失败边；剩余重试预算。
- **输出**：`recover`（存在合法未阻塞候选）、`safe_stop`（无候选/预算耗尽）、`need_observation`（证据不可用或过期）、`failed`（执行/传输失败）之一，附带计数与原因。
- **执行**：仍必须经过现有 `arbitrate_route` → 安全预检 → Agent-Kernel 授权；恢复层不得直接控制车辆或跳过任一环节。

---

## 10. 交付物

```text
docs/M1-VLN-CARLA-CAP-05-RESULT.md
docs/evidence/vln-carla-cap-05/
├── environment.json                 HEAD、服务、最终代码/测试哈希、测试结果
├── analysis.json                    4 次运行的逐轮候选/阻塞证据/资格/执行/耗时
├── run_summary.txt                  人读版逐轮摘要（含每条边 clearance）
├── repro_commands.txt               P0/S1/S3 命令、修复前对照、GPU、测试
├── code_change.txt                  修改范围、状态语义、未改项
├── sha256sums.txt                   证据文件哈希（PNG 除外）
├── P0_all_forward_blocked/          修复后：2 轮、恢复拒绝、0 位移、0 碰撞
├── P0_pre_fix_all_forward_blocked/  修复前：3 轮、错误 eligible、随后拒绝
├── S1_legal_alternative_recovery/   合法绕行：2 次恢复 + 泊车 PASS
└── S3_no_obstacle_control/          无障碍对照 PASS
```

**最终状态：`PASS`（P0/P1 范围内）；真实场景均按预期拒绝或恢复，无安全阈值放宽。**
