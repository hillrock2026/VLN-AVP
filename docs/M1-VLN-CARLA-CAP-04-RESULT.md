# M1-VLN-CARLA-CAP-04-RESULT — 动态障碍下的自主路线恢复

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 模型：`ZDTaichu5.0-9B`（真实 HTTP，`enable_thinking=true`）；CARLA 0.10.0 `UndergroundCarPark`
- **最终状态：`PASS`（范围内）**
- 真实运行：**3 个场景 + 2 个修复前对照**；未重启服务、未 commit/push、未触碰兄弟仓库 `Agent-Kernel`。

> 结论只覆盖本报告的场景。安全拒绝（S2）不是泊车成功，不计入导航成功。

---

## 1. 结论摘要

| 场景 | 结果 | 关键证据 |
|---|---|---|
| S1 双锥桶阻断→恢复→泊车 | **PASS / goal_reached** | 4 轮、2 次真实恢复、3 段 Kernel 执行、18.447 m、0.118 m / -2.226°、9/9、0 碰撞 |
| S2 无安全替代路线 | **PASS（正确安全拒绝）** | 2 轮、仅首段 4.795 m、终点 7.277 m、0 碰撞；恢复资格被**如实拒绝**（唯一前向可达边被锥桶封死） |
| S3 无障碍对照 | **PASS / goal_reached** | 3 轮、16.349 m、0.083 m / 3.543°、9/9、0 碰撞 |

**实际修改 1 处**：恢复资格判定改为使用与仲裁相同的“可执行前向边”口径。修改前 S2 会错误地把 U 形回路和“穿过另一停车目标的环路”算作替代路线，多花一轮模型请求后才停止（3 轮 / 205.4 s）；修改后同一场景立即安全停止（2 轮 / 104.0 s），且记录的原因真实。

关键实现路径（全部为既有链路，未新增旁路）：

```
真实帧 → Taichu（候选注入 Prompt）→ 严格解析/验证 → 路线仲裁（真实 blocked 过滤）
      → 执行前安全预检 → Kernel 授权 → parking.move 执行
失败（safety_precheck / obstacle）
      → evaluate_recovery_trigger（前向可达替代边 ≥2 且未超重试上限）
      → 新帧 + 新模型请求 + 重新仲裁 + 重新预检 → 执行
```

---

## 2. 运行确认

| 项目 | 结果 |
|---|---|
| Taichu | `/health` → `ok`，`ZDTaichu5.0-9B`，`cuda:0`，`bfloat16`；未重启 |
| CARLA | 已在 `127.0.0.1:2000` 运行；未重启 |
| Kernel Host | `m1-vln-carla-02-build/kernel_host`；每段由 bridge 授权；未替换 |
| 世界 | 每次运行前后 0 actor；`leftover_vln_actors=0` |
| 模型参数 | `enable_thinking=true`、`max_new_tokens=4096`、`temperature=0.0`、`timeout=360 s` |
| CARLA 设置 | `synchronous_mode=True`、`fixed_delta_seconds=0.05`（三个场景一致） |
| 测试 | `python3 -m pytest tests/vln -q -k "not four_repository_images"` → **1115 passed, 3 skipped, 1 deselected**；唯一失败为既有 `images/` 数量断言（12 vs 4） |

---

## 3. 复现结果与恢复断点

按任务要求先跑 DEMO-08A 双锥桶场景，观察真实行为。首次运行（`S1_pre_gate_fix_obstacle_recovery/`）**恢复链本身是通的**：第 2 轮锥桶预检拒绝后，第 3 轮换新帧、真实 Taichu、重新仲裁走 `w6→bypass_r1`；第 3 轮运动中第二锥桶触发停止后，第 4 轮再换新帧、重新决策走 `bypass2_left` 并泊入（0.118 m、9/9、0 碰撞）。

复现中暴露的真实缺陷在**恢复资格判定**，由无安全路线场景暴露：

| 证据 | 修复前 | 修复后 |
|---|---|---|
| `S2` 第 2 轮停点 `w7`，目标 `bay11_slot` | `recovery_policy=eligible`，`goal_reachable_candidates=**3**` | `recovery_policy=refused`，`goal_reachable_candidates=1` |
| 下一轮仲裁 | `bay11_turn` 可达但 **blocked**；`w6`、`w8` 不可达 → `no_compatible_route` → 同帧重决策 `arbitration_refused` | 不再进入下一轮 |
| 运行成本 | 3 轮 / 205.391 s | 2 轮 / 104.033 s |
| 最终行为 | 安全停止，0 碰撞 | 安全停止，0 碰撞（相同位姿） |

根因：`_goal_reachable_neighbours()` 用无朝向、无排除条件的 A* 统计“可到达目标的邻居”，把两类不可执行边也算成替代路线：

1. **U 形回头边**：如 `w7→w6`，相对车头约 `-177°`，属于 `BEHIND`，模型的 `LEFT/RIGHT/STRAIGHT` 词汇根本无法表达；
2. **穿过另一停车目标的环路**：如 `w7→w8→park_entry→park_slot→…→bay11`；真实仲裁会排除另一停车目标 `park_slot`，这条环路并不存在。

于是恢复门禁承诺了路线策略并不存在的“替代路线”。系统随后仍然安全停止，但这是靠下一轮仲裁兜底，多花了一次模型请求和一次重决策，且记录的原因是错的。

---

## 4. 最小修复

| 文件 | 修改 |
|---|---|
| `src/vln/carla/route_arbitration.py` | 新增 `forward_reachable_candidates(graph, node_id, heading_rad, goal_node_id, *, …, excluded_nodes)`：复用仲裁内部的 `_build_candidates`，返回**可执行前向**（LEFT/RIGHT/STRAIGHT）且可达目标的边；排除立即回头边与 `excluded_nodes`。 |
| `scripts/carla_vln_navigate.py` | `_goal_reachable_neighbours` 替换为 `_forward_goal_candidates`；恢复计数使用**真实停车位姿的航向**（`post_state`，回退 `pre_state`）与 `excluded_nodes=other_parking_goals`，与仲裁完全一致。 |
| `tests/vln/test_carla_route_arbitration.py` | 新增 2 个测试：前向边分类与仲裁一致；回头边/排除目标环路不计入替代路线。 |

**未改**：安全预检阈值、7 m 探测距离、1.0 m 停车距离、路线仲裁选择规则、Kernel 授权、独立泊车判定、Prompt 与 `enable_thinking` 默认值。恢复阈值（≥2 条前向可达边）与 `--max-recovery-attempts` 未变。

**为什么不会削弱安全，也不会挡住合法恢复**（离线核验 + 真实运行）：

| 停点 | 前向可达边 | 计数 | 结果 |
|---|---|---:|---|
| S1 `w6`（第一锥桶后） | `bypass_r1`(RIGHT)、`w7`(RIGHT, 下一轮仲裁中被标 blocked) | 2 | 允许恢复 → 真实执行 |
| S1 `bypass_r1`（第二锥桶后） | `bypass2_east`、`bypass2_left`、`bypass_r2` | 3 | 允许恢复 → 真实执行 |
| S2 `w7`（bay11 唯一入口被封） | 仅 `bay11_turn` | 1 | 拒绝恢复 → 立即安全停止 |

计数仍然**不**判断动态阻塞（这是廉价前置条件）；边是否可执行仍由仲裁与安全预检决定，没有把候选当作无障碍证明。

---

## 5. 场景 1：双锥桶阻断、恢复与泊车

配置：`w4 (-7.6,-7.6)` / `-17.526°` → `park_slot`（bay03），`segment_nodes=2`，FOV `100,70,70,70,70`。
主锥桶 `(-4.0,-15.6)` 封住 `w6→w7`；第二锥桶在 `bypass_r1→bypass_r2` 的 edge-s 3.8 m 处、车辆行驶中注入。

| 轮 | 帧 | 新帧/状态链接 | 模型方向 | 仲裁 | 执行 | 恢复策略 |
|---:|---:|---|---|---|---|---|
| 1 | 10734743 | — | RIGHT | `w4→w5` → `w6` | 2.858 m，success | — |
| 2 | 10734836 | 是 / 是 | RIGHT | `w6→w7` → `w8` | **0 m，`safety_precheck`（锥桶）** | eligible，2 条前向可达边 |
| 3 | 10734867 | 是 / 是 | RIGHT | `w6→bypass_r1`（`w7` blocked=true）→ `park_slot` | 5.029 m，`obstacle`（第二锥桶，`ground_bad` 触发） | eligible，3 条 |
| 4 | 10735218 | 是 / 是 | LEFT | `bypass_r1→bypass2_left`（`bypass_r2`、`w6` blocked）→ `park_slot` | 10.561 m，success | — |

- 第 2 轮：锥桶在**实际移动前**被预检拒绝（0 m）；第 3 轮使用**新帧**（`frame_changed=true`、`pre_state_matches_previous_post_state=true`）并重新调用真实 Taichu，仲裁根据真实 blocked 边选择 `bypass_r1`。
- 第 3 轮：第二锥桶在 Kernel 驱动的运动途中真实出现并触发停止（5.029 m 后），第 4 轮再次使用运动后的新帧，重新决策为 LEFT，绕行走廊 `bypass2_left` 经仲裁、预检和 Kernel 授权执行 10.561 m。
- 两次恢复的 `new_observation_required=true`，失败边与失败帧均被记录（`recoveries[]`）。
- 最终：`(-9.383,-21.282)`、yaw `177.774°`、距 bay 中心 0.184 m、航向 -2.226°、9/9 判定、0 碰撞；耗时 261.910 s（模型 227.881 s、执行 23.212 s）。

与历史对比：DEMO-08A 4 轮 0.184 m、DEMO-09A 4 轮 0.118 m；本次同样 4 轮、2 次恢复、0.118 m，方向与绕行边不同（本次第二锥桶后走 `bypass2_left`），属模型在真实新帧上的正常差异。

---

## 6. 场景 2：不存在安全替代路线

配置：`w4` / `30°` → `bay11_slot`，`segment_nodes=3`，锥桶 `(-5.0,-14.9)` 封死 `w7→bay11_turn`（bay11 的唯一入口）。

| 轮 | 帧 | 模型方向 | 仲裁 | 执行 | 恢复 |
|---:|---:|---|---|---|---|
| 1 | 10737973 | RIGHT | `w4→w5` → `w7` | 4.795 m，success | — |
| 2 | 10738109 | RIGHT | `w7→bay11_turn` | **0 m，`safety_precheck`（`precheck_obstacle_and_ground`）** | **refused**：`goal_reachable_candidates=1` |

- 第 2 轮在移动前拒绝；由于唯一前向可达边就是被阻边，恢复门禁如实拒绝（`the current node has no alternative goal-reachable edge`），车辆保持停止，没有新模型请求、没有同帧重决策。
- 最终 `(-4.285,-11.064)`、yaw `-66.269°`、距 bay11 中心 7.277 m、0 碰撞；`parking_verdict.ok=false`，`task_status=parking_not_confirmed`。**这是安全拒绝，不是任务成功。**
- `checks` 中 `recovery_blocked_edges_recorded=false`、`recovery_selected_edge_unblocked=false` 是“没有发生恢复轮”的构造性结果；阻塞证据由第 2 轮预检命中与真实锥桶 actor 提供。

**修复前对照**（`S2_pre_gate_fix_no_safe_route/`，保留）：第 2 轮恢复被错误允许（计数 3），第 3 轮仲裁发现 `bay11_turn` blocked、其余不可达 → `no_compatible_route` → 同帧重决策 `arbitration_refused` → 安全停止。这条运行同时证明：即使恢复被允许，**全部候选被阻塞时仲裁会拒绝执行**（3 轮、205.4 s、0 碰撞、同一位姿）。

---

## 7. 场景 3：无障碍对照

配置与场景 1 相同但没有锥桶。

| 轮 | 模型方向 | 仲裁 | 执行 |
|---:|---|---|---|
| 1 | RIGHT | `w4→w5` | 2.858 m |
| 2 | RIGHT | `w6→w7` | 4.118 m |
| 3 | RIGHT | `w8→park_entry` → `park_slot` | 9.374 m（停车弧续接） |

最终 0.083 m / 3.543°、9/9、0 碰撞、3 轮、180.369 s。与 CAP-03 S1 的 0.083 m / 3.543° / 16.349 m 完全一致，恢复逻辑未影响正常闭环；本轮 `recovery_policy` 全部为空。

---

## 8. 测试

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py src/vln/carla/route_arbitration.py` | 通过 |
| `python3 -m pytest tests/vln/test_carla_route_arbitration.py tests/vln/test_carla_route_recovery.py -q` | 45 passed |
| `python3 -m pytest tests/vln -q -k "not four_repository_images"` | **1115 passed, 3 skipped, 1 deselected** |

新增覆盖：前向候选与仲裁分类一致；U 形回头边不计入替代；`excluded_nodes` 排除的目标环路不计入。既有恢复测试继续覆盖：预检拒绝触发、重试上限、无替代边拒绝、无运动停止。

既有失败：`tests/vln/test_image_input.py::test_existing_repository_image_summary`（仓库 12 张图 vs 断言 4 张），与本任务无关，未修改。

---

## 9. 限制与未解决的真实问题

1. **样本量**：每个场景 1 次真实运行；不能外推为普遍恢复能力。
2. **场景 2 的类型**：本次是“唯一前向可达边被阻”，恢复门禁在计数阶段即拒绝；**“多条前向边全部被阻”**的情形由修复前 S2 第 3 轮覆盖（恢复被允许 → 仲裁全拒绝 → 安全停止），但未在当前代码下再跑一次。原因是该路径会消耗一次恢复名额，且需额外构造多锥桶布局；本次未虚构该布局。
3. **中途障碍的停止分类**：第二锥桶被地面探测命中，`stop_detail=ground_bad`（`stop_reason=obstacle`）。行为安全且恢复正常，但分类粒度较粗，属于诊断信息问题，不是安全缺陷。
4. **恢复计数不含动态阻塞**：这是有意的廉价前置条件；是否可执行仍由仲裁与预检决定。因此仍可能出现“计数≥2 但下一轮全部被阻”的一次无效恢复。
5. **不可恢复的失败类型**（timeout / stuck / collision）不在恢复策略内，本任务未改动。
6. CARLA 处于同步模式，耗时只作本场景描述，不外推性能结论。
7. 模型存在运行间不确定性（同一场景不同运行可能给出不同方向），本轮三次运行的决策已如实记录。

---

## 10. 交付物与证据

```text
docs/M1-VLN-CARLA-CAP-04-RESULT.md
docs/evidence/vln-carla-cap-04/
├── environment.json                 HEAD、服务、最终代码哈希、测试结果
├── analysis.json                    5 次运行的逐轮方向/仲裁/候选/执行/恢复策略/耗时
├── run_summary.txt                  人读版逐轮摘要
├── repro_commands.txt               三个场景命令、修复前对照、GPU 采样、测试
├── code_change.txt                  唯一改动的根因、范围与未改项
├── sha256sums.txt                   证据文件哈希（PNG 除外）
├── S1_obstacle_recovery_w4_bay03/       修复后：双锥桶恢复泊车 PASS
├── S1_pre_gate_fix_obstacle_recovery/   修复前对照：同样 PASS
├── S2_no_safe_route_w4_bay11/           修复后：立即安全停止
├── S2_pre_gate_fix_no_safe_route/       修复前对照：多一轮后安全停止
└── S3_no_obstacle_control_w4_bay03/     无障碍对照 PASS
```

关键字段：`rounds[*].decision.raw_model_output`、`rounds[*].arbitration.candidates[].blocked`、`rounds[*].execution.stop_diagnostics`、`rounds[*].linkage`（新帧与状态链接）、`recoveries[]`（失败边、失败帧、新观察要求）、`rounds[*].recovery_policy`、`final_state`、`parking_verdict`、`kernel_bridge_transactions.jsonl`。

**最终状态：`PASS`（三个场景的执行与判定均满足完成标准）；唯一代码改动为恢复资格口径修复。**
