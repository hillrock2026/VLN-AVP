# M1-VLN-CAP-01-RESULT — 多起点、多目标真实闭环导航与泊车

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 模型：`ZDTaichu5.0-9B`，`127.0.0.1:8100`
- 地图：CARLA 0.10.0 `UndergroundCarPark`
- **结论：3 个新的起点—目标组合完成真实运行；其中 `w7 → bay03` 经配置粒度修正后取得真实 `PARKING_SUCCESS`。另两个组合分别暴露模型输出自相矛盾和起点航向—路线方向冲突，均被既有严格解析/路线仲裁安全拒绝，未发生运动或碰撞。未修改源码，未放宽任何安全阈值。**

> **CAP-02A 更正（2026-10-29）**：本文 B 节曾按边首切向推断 `park_entry→park_slot` 为 `STRAIGHT`；实际仲裁使用边的末切向 `edge_end_bearing`，该边末切向为 180°，相对 B 第三轮航向为 -88.549°，分类为 `RIGHT`。B 的首个失败点是 `_locate_node` 将停车图中孤立的 `w9` 作为 `park_entry` 的竞争节点。CAP-02A 已修复该定位缺陷，并在原 `segment_nodes=1` 下完成真实闭环；详见 `docs/M1-VLN-CAP-02A-RESULT.md`。本文的原始运行数据与最终状态不变。

本次没有把 B2 当作第四个组合：B 与 B2 是同一组合 `w7 → bay03`，B 的首次失败原样保留，B2 是改变执行段粒度后的独立复测。按不同组合计，成功率为 **1/3**；按全部 4 次运行计为 **1/4**，不将复测重复计为新的泛化证据。

---

## 1. 任务组合与选择理由

| ID | 起点 / 初始航向 / 出生 | 目标 | A* 路径 | 执行粒度 | 结果 |
|---|---|---|---|---|---|
| A | `w6` / -49.399°（w5→w6 派生）/ 节点出生 | `bay11_slot` | `w6→w7→bay11_turn→bay11_slot`（10.348 m） | `segment_nodes=1` | `PARTIAL`：模型输出自相矛盾，严格解析拒绝，0 运动 |
| B | `w7` / -63.435°（w6→w7 派生）/ 节点出生 | `park_slot`（bay03） | `w7→w8→park_entry→park_slot`（13.592 m） | `segment_nodes=1` | `PARTIAL`：两段真实执行后在 `park_entry` 定位歧义，安全停止 |
| C | `w8` / -82.569°（w7→w8 派生）/ 显式出生 `(-3.771,-14.991)` | `park_slot`（bay03） | `w8→park_entry→park_slot`（11.273 m） | `segment_nodes=2` | `PARTIAL`：模型 `RIGHT` 与 `w8→park_entry` 的 `STRAIGHT` 分类冲突，仲裁拒绝，0 运动 |
| B2 | 同 B | 同 B | 同 B | `segment_nodes=3` | **`PASS` / `goal_reached`**：0.082 m / 3.534° / 0 碰撞 |

选择理由：

- 保留 PERF-06 的 `w4 → park_slot` 作为已知基线，不重复配对性能实验。
- 06A 已覆盖 `w4/w6` 与 `bay03/bay11` 的多种组合；本批选择此前未作为真实闭环起点的 `w7`、`w8`，并新增 `w6 → bay11` 这一跨起点/目标组合。
- 地图中只有 bay03、bay11 两个已标定停车目标；没有凭空新增第三个未标定车位。
- `w8` 节点本身 `try_spawn_actor` 与静态几何冲突。预检在 w8 邻域找到显式可行位姿 `(-3.771,-14.991)`，距 w8 1.019 m、距 w7 3.8 m，最近节点为 w8；该位姿用于 C。
- 预检只做静态 `try_spawn_actor` 并立即销毁，不产生车辆运动，也不改变 CARLA 世界设置；实际运动只发生在获得授权后的 A/B/C/B2 四次受控运行中。

---

## 2. 实际运行配置

| 项目 | 值 |
|---|---|
| CARLA | 0.10.0，`127.0.0.1:2000`，运行前已存在；未重启 |
| Taichu | `127.0.0.1:8100`，`/health` 返回 `ZDTaichu5.0-9B`；未重启 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`；未替换/未重建 |
| 模型模式 | thinking-off：`enable_thinking=false`，`stop=["</think>"]`，`max_new_tokens=4096`，`temperature=0`，`timeout_s=360`，`stream=false` |
| 生产默认 | `enable_thinking=True` 未修改 |
| 每轮证据 | `result.json` 保存真实请求、HTTP 200、响应模型、prompt/completion token、图像 SHA、解析/仲裁/执行/Kernel/后状态 |
| 安全链 | 严格解析、目标身份与可见性校验、方向—路线仲裁、Kernel `parking.move` 授权、碰撞监测、安全停车、独立泊车判定均未改动 |

实际请求与运行记录一致：所有轮次 `response_model=ZDTaichu5.0-9B`、`http_status=200`、`image_sha256_matches_frame=true`。A/C 的 `finish_reason=stop`，不是 token 耗尽或服务失败。

---

## 3. 每个组合的结果与关键指标

| ID | 状态 | 轮次 / 成功段 | 总运动 | 最终距目标 / 航向误差 | 泊车判定 | 碰撞 | 墙钟 / 模型 / 执行 |
|---|---|---|---|---|---|---|---|
| A | `PARTIAL` / `parking_not_confirmed` | 1 / 0 | 0.000 m | 7.635 m / 130.580° | 否 | 0 | 16.832 s / 11.844 s / 0 s |
| B | `PARTIAL` / `parking_not_confirmed` | 3 / 2 | 5.491 m | 6.900 m / 88.549° | 否 | 0 | 43.204 s / 32.287 s / 2.741 s |
| C | `PARTIAL` / `parking_not_confirmed` | 1 / 0 | 0.000 m | 8.523 m / 97.421° | 否 | 0 | 20.736 s / 12.399 s / 0 s |
| B2 | **`PASS` / `goal_reached`** | 1 / 1 | 10.888 m | **0.082 m / 3.534°** | **是** | **0** | 43.314 s / 10.662 s / 27.604 s |

唯一 run_id：

- A：`carla-cap01-A-w6-bay11-carpark_parking-20261028T154909Z`
- B：`carla-cap01-B-w7-bay03-carpark_parking-20261028T154941Z`
- C：`carla-cap01-C-w8-bay03-carpark_parking-20261028T155139Z`
- B2：`carla-cap01-B2-w7-bay03-carpark_parking-20261028T155442Z`

结果分类：

| 分类 | 对应运行 | 说明 |
|---|---|---|
| 成功完成任务 | B2 | `PARKING_SUCCESS`，独立泊车判定全项通过 |
| 途中执行但未到达 | B | 2 段真实运动 5.491 m，第 3 轮在 `park_entry` 安全停止 |
| 模型输出失败 | A | 严格解析拒绝自相矛盾输出，未授权执行 |
| 路线决策 / 安全仲裁拒绝 | C | 模型 `RIGHT` 与唯一可达边的 `STRAIGHT` 分类冲突，未运动 |
| 环境或基础设施无效运行 | 无 | CARLA/Taichu/Kernel Host 均正常；w8 节点出生冲突通过显式位姿规避，未计为模型失败 |

每轮真实请求用量与模型耗时：

| run / round | prompt tokens | completion tokens | model wall |
|---|---|---|---|
| A / 1 | 1514 | 221 | 11.844 s |
| B / 1 | 1503 | 200 | 10.969 s |
| B / 2 | 2041 | 176 | 9.989 s |
| B / 3 | 2170 | 210 | 11.327 s |
| C / 1 | 1503 | 228 | 12.399 s |
| B2 / 1 | 1503 | 200 | 10.662 s |

B 的三轮输入帧分别为 `B_w7_bay03/round_01_frame_10710966.png`、`round_02_frame_10711052.png`、`round_03_frame_10711152.png`。

B2 独立泊车判定（`parking_verdict.ok=true`，全部检查为真）：

- 距 bay03 中心 0.080 m（容差 0.25 m）
- 航向误差 3.534°（容差 5°）
- 最终车体完整位于 bay03 多边形内；线边界净空 0.079 m
- 稳定停止，位置漂移 0.000 m，速度 0.000 m/s
- 0 碰撞；Kernel 执行状态 `completed`
- 最终位姿 `(-9.485, -21.219)`，yaw `-176.466°`

---

## 4. 关键轮次：模型输出、仲裁与执行

### A — w6 → bay11（模型输出契约失败）

- 输入帧：`A_w6_bay11/round_01_frame_10710846.png`
- 模型结论块（真实输出节选）：

```text
Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: STRAIGHT
```

- 严格解析拒绝原因：`the answer contradicts itself: Relative position 'RIGHT' does not correspond to Next direction 'STRAIGHT'`
- `decision.status=intent_rejected`；没有进入路线仲裁，没有 Kernel 授权，没有车辆运动，0 碰撞。
- 请求用量：prompt 1514 / completion 221，`finish_reason=stop`；不是 token 预算问题。

### B — w7 → bay03（`segment_nodes=1`，在 park_entry 连续导航失败）

| 轮次 | 模型方向 | 仲裁 | 执行 | 后状态 |
|---|---|---|---|---|
| 1 | `RIGHT` | 选中 `w7→w8`，相对 -19.127° | Kernel completed，1.711 m | `(-3.986,-13.399)`，yaw -76.748° |
| 2 | `RIGHT` | 选中 `w8→park_entry` | Kernel completed，3.780 m | `(-3.966,-17.179)`，yaw -91.451° |
| 3 | `RIGHT` | `pose_uncertain`，无候选 | 未执行 | 保持原位 |

- 第 3 轮真实原因：真实位姿距 `park_entry` 0.562 m、距图中孤立节点 `w9` 0.822 m，差 0.261 m，小于既有 0.5 m 歧义阈值，`_locate_node` 拒绝识别节点。
- 仲裁使用边的末切向：`park_entry→park_slot` 的末切向为 180°，相对当前航向为 **-88.549°**，分类为 `RIGHT`；因此定位歧义是首个失败点，不能据此推断方向也会冲突（CAP-02A 已修正并验证）。
- 既有已验证的 bay03 执行方式是由上游节点一次执行覆盖 `park_entry→park_slot` 泊车弧，不在 `park_entry` 重新决策。B 使用 `segment_nodes=1` 把该点暴露为新的仲裁点，因此失败是执行粒度与既有边界共同导致的，不是模型方向错误，也不是共享安全逻辑被绕过。
- B 的两段真实 Kernel 事务均 `authorized=true`、`status=completed`；0 碰撞。

### C — w8 → bay03（起点航向与路线方向冲突）

- 输入帧：`C_w8_bay03/round_01_frame_10711278.png`
- 模型真实输出：`Target: B1`、`Identified as: B1`、`Visible: 是`、`Relative position: RIGHT`、`Next direction: RIGHT`。
- 仲裁候选：
  - `w8→park_entry`：相对航向 **-8.953°**，分类 `STRAIGHT`；
  - `w8→w7`：`BEHIND`；
  - 没有可达且未阻断的 `RIGHT` 边。
- 结果：`no_compatible_route`；一次同帧重决策仍为 `arbitration_refused`；0 运动、0 碰撞。
- 这是起点切向航向（-82.569°）与泊车入口边几乎共线造成的方向分类冲突，不是目标识别错误；模型正确看到 B1 在右侧，但“目标在右”不等于“下一段可执行边是右转”。

### B2 — w7 → bay03（`segment_nodes=3`，真实闭环成功）

- 输入帧：`B2_w7_bay03/round_01_frame_10711410.png`
- 模型真实输出：`Target: B1`、`Identified as: B1`、`Visible: 是`、`Relative position: RIGHT`、`Next direction: RIGHT`。
- 仲裁：选中 `w7→w8`，相对 -19.127°，`turn_class=RIGHT`，可达目标 `park_slot`。
- 执行：一次 Kernel `parking.move` 覆盖 `w7→w8→park_entry→park_slot`，`status=completed`，运动 10.888 m，860 步，执行 27.604 s。
- 最终：`goal_reached`，距目标 0.082 m，航向误差 3.534°，0 碰撞；`parking_verdict` 全项通过。
- 最终照片：`B2_w7_bay03_final_photo/final_parking_10713142.png`（静态停车位相机，车辆完整位于 03 号车位）。

---

## 5. 失败原因判断与最小修复决策

| 失败 | 首次出现层级 | 证据 | 判断 | 处理 |
|---|---|---|---|---|
| A | 模型输出契约 / 严格解析 | `result.json` 第 1 轮 `raw_model_output`、`error_message`、`intent_rejected` | 模型自相矛盾：位置 RIGHT、方向 STRAIGHT | 不放宽解析器；保留失败。未实施“无效输出自动重决策”，因为会改变现有契约，需单独设计与验证 |
| B | 连续导航 / 节点定位 | 第 3 轮 `pose_uncertain`，`park_entry` 与孤立 `w9` 距离差 0.261 m | `park_entry` 与孤立 `w9` 定位歧义；修复定位后该点可安全重新决策 | 不改共享定位/仲裁代码；用 B2 的 `segment_nodes=3` 按既有已验证方式一次覆盖泊车弧，保留 B 失败；CAP-02A 已修复定位根因 |
| C | 决策与路线冲突 | 第 1 轮候选 `w8→park_entry` 为 STRAIGHT，模型 RIGHT | 起点航向使入口边几乎共线；模型按目标方位而非可执行边决策 | 不放宽仲裁；保留失败。未为了成功而改用 06A 的到达航向 -76.748° |

**源码改动：无。** 没有修改解析器、验证器、路线仲裁、Agent-Kernel、安全停车或泊车阈值。B2 的变化是运行参数 `--segment-nodes`，属于执行粒度配置，不是代码修复。

**测试：** 未新增测试（无源码改动）。运行相关既有离线回归：

```text
tests/vln/test_carla_demo06a_scenarios.py
tests/vln/test_carla_carpark_parking_scene.py
tests/vln/test_carla_route_selection.py
31 passed
```

未运行全量测试套件；本任务没有改动源码，全量结果不用于替代真实运行结论。

---

## 6. PERF-06 基线

- 本任务没有修改任何影响 PERF-06 的源码或配置；PERF-06 证据仍保留在 `docs/evidence/vln-carla-perf-06/`。
- 未重复执行 PERF-06 的四次配对运行（需要单独授权）；不以 B2 的 bay03 成功替代基线回归。
- B2 使用的是同一严格解析、路线仲裁、Kernel `parking.move`、安全停车和独立泊车判定链；其 bay03 结果与既有 PERF-06/06A 的 bay03 终态一致（约 0.08 m、约 3.5°、0 碰撞）。

---

## 7. 实际限制与未解决问题

1. **模型输出稳定性**：A 在 thinking-off、4096 token、`finish_reason=stop` 下给出自相矛盾结论。未测试 thinking-on 是否能消除该矛盾；本次没有自动重试。
2. **park_entry 的定位与执行粒度**：该点与孤立 `w9` 的定位歧义曾导致 `pose_uncertain`；CAP-02A 已修复定位匹配，原 `segment_nodes=1` 可完成闭环。该点仍有执行粒度差异（1 会在入口重新决策，3 会一次覆盖泊车弧），但不是安全缺陷。
3. **起点航向影响决策分类**：C 的 w8 切向航向使 `w8→park_entry` 落入 `STRAIGHT`，模型按目标方位输出 `RIGHT`，仲裁拒绝。更换起点航向可能改变结果，但本次没有为追求成功而修改起点。
4. **w8 节点出生不可用**：w8 精确节点与静态几何冲突；C 使用其前方 1.0 m 的显式位姿。该位姿最近节点仍为 w8。
5. **目标覆盖**：只验证 bay03/bay11 两个已标定车位；没有新增未标定目标。
6. **动态与恢复场景**：本批只验证标称闭环，没有注入障碍、没有验证 bay11 障碍恢复。
7. **证据范围**：单执行器、单次成功；不构成生产安全认证，也不证明所有停车场/所有起点泛化。

---

## 8. Git 状态

- 分支 `main`，HEAD `2d88614bff8ccef2897b8178bf30a2835166c8b0`。
- 任务开始前已存在未提交修改：`pyproject.toml`、`runtime_host/*`、`src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`src/vln/vlm/server_client.py`、`tests/vln/test_server_client.py`、`tests/vln/test_stm.py` 等；本任务未覆盖、未清理、未提交这些改动。
- 本任务新增：
  - `docs/M1-VLN-CAP-01-RESULT.md`
  - `docs/evidence/vln-carla-cap-01/`（4 个 run 的 `result.json`、真实轮次图像、视频帧、最终照片、Kernel 事务、控制台日志、`run_summary.txt`）
- 未执行 commit 或 push。
- 未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 9. 最终结论

当前证据支持：

- 在 thinking-off 下，`w7 → bay03` 这一个新起点—目标组合可以经过真实 Taichu 视觉请求、严格解析、路线仲裁、Agent-Kernel 授权执行、CARLA 运动与独立泊车判定，完成完整闭环泊车。
- 既有安全链在模型输出矛盾、定位歧义和方向—路线冲突时均能安全停止，没有发生碰撞，也没有被本任务放宽。

当前证据不支持：

- 宣称已具备普遍的多起点、多目标自主泊车泛化能力。
- 把 `w6 → bay11` 的模型自相矛盾、`w8 → bay03` 的起点航向冲突，或 `park_entry` 的重新决策失败，解释为环境问题或已解决。
- 用 1 次新组合成功外推到所有停车场、所有车位或所有初始航向。

本批不同组合成功率为 **1/3**；全部运行成功率为 **1/4**（含同组合的 B2 复测）。后续若要提升，优先方向是模型输出一致性与起点/决策点选择策略，而不是放宽解析、仲裁或安全阈值。
