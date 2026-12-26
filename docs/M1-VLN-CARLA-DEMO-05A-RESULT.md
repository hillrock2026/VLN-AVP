# M1-VLN-CARLA-DEMO-05A-RESULT — 多起点、多朝向真实模型连续导航

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`，分支 `main`
- **任务裁决**
  - **A 不同起点、相同目标（bay 03）：PASS**
  - **B 相同起点、不同初始航向（bay 03）：PASS**
  - **C 不同起点、不同目标（bay 11）：PARTIAL（真实执行安全停止，未完成泊入）**
  - 最终代码 A 回归：PASS
- **后续进展**：DEMO-05B 已修复 bay 11 入口收敛并完成真实泊入（PASS），见 `docs/M1-VLN-CARLA-DEMO-05B-RESULT.md`。
- 证据目录：`docs/evidence/carla-demo-05a/`
- 未 commit / push；未重启 CARLA 或 Taichu；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 1. 起始检查

| 项目 | 结果 |
|---|---|
| Git HEAD / 分支 | `2d88614bff8ccef2897b8178bf30a2835166c8b0` / `main` |
| 工作区 | 既有未提交修改保持：`pyproject.toml`、`runtime_host/*`、`src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py`；CARLA 场景/脚本/测试/报告为未跟踪文件 |
| CARLA | 0.10.0，`Carla/Maps/UndergroundCarPark`，16 个 map actor，异步模式，正常 tick |
| Taichu | `127.0.0.1:8100` `/v1/models` 正常；PID 5699 未重启、未中断 |
| 模型目录 | 实际为 `/home/gaosong/workspace/models/ZDTaichu5.0-9B`（任务文本中的 `/home/gaosong/models/...` 不存在） |

本任务遵守“不得重启 CARLA/Taichu”：CARLA 与 Taichu 均为起始时已健康运行的服务，未做重启或配置修改。

---

## 2. 场景结果

| 场景 | run_id / 证据 | 起点 / 初始 yaw / 目标 | 结果 | 关键数据 |
|---|---|---|---|---|
| A（最终） | `carla-demo05a-A-w6-carpark_parking-20261027T140929Z` / `A_start_w6` | w6 / -49.399°（自然航向，上一节点 w5）/ bay 03 | **PASS** | 2 轮真实 Taichu（RIGHT/RIGHT）、2 次 Kernel；最终 `(-9.488,-21.218)` yaw -176.458°；0.079 m / 3.542° / 0.079 m / 0 碰撞；verdict 9/9 |
| A（最终代码回归） | `carla-demo05a-A-reg-carpark_parking-20261027T143302Z` / `A_regression_final` | w6 / -49.399° / bay 03 | **PASS** | 2 轮真实 Taichu、2 次 Kernel；最终 `(-9.488,-21.218)`；0.079 m / 3.542° / 0.079 m / 0 碰撞 |
| B | `carla-demo05a-B-carpark_parking-20261027T141135Z` / `B_yaw30` | w4 / **显式 30.0°**（自然 -17.526°，差 47.5°）/ bay 03 | **PASS** | 2 轮真实 Taichu（RIGHT/RIGHT）、2 次 Kernel；第 1 段 4.861 m（含起始 65° 右转收敛）；最终 `(-9.492,-21.219)`；0.079 m / 3.540° / 0.078 m / 0 碰撞 |
| C | 见第 3 节三个真实尝试 | w4 / 见各尝试 / **bay 11** | **PARTIAL（安全停止，未泊入）** | 目标/路线/仲裁/独立判定已参数化并在真实运行中使用；最终泊车段因分支入口收敛失败；0 碰撞 |

### A 的安全拒绝子尝试（保留）

| 证据 | 起点 / yaw | 真实原因 |
|---|---|---|
| `A_start_w5` | w5 / -34.695° | 真实 Taichu 把最近的 B1 判在**左侧**，唯一前向边 `w5→w6` 为 RIGHT；仲裁 `no_compatible_route`；重决策按冲突规则输出“无法确定”，验证层拒绝。车辆保持 w5，0 位移、0 碰撞 |
| `A_start_w6_fov100_failed` | w6 / -49.399° | 首轮 FOV 100 下模型只辨认出“B”、未识别“B1”，`Visible=否`，按规则拒绝。改用 DEMO-04 已验证的 w6 镜头 FOV 70 后 A 通过 |

A 的最终场景确认：定位、路线生成、执行和独立泊车判定不依赖固定起点（w4→w6），且真实模型参与了全部决策。

---

## 3. C（bay 11）真实尝试与根因

### 3.1 目标参数化（已真实使用）

新增可达目标 **bay 11**（bay 03 北侧相邻 2.5 m 车位行）：

- 节点：`bay11_turn=(-4.9,-12.64)`（w7 分支入口）、`bay11_slot=(-9.5,-16.14)`；
- 入口弧：`build_forward_right_arc` R3.5，南→西，终态 y=-16.14，接 `bay11_slot`；
- 独立判定：`bay11` 多边形 `x[-4,-14.4] / y[-14.89,-17.39]`、中心 `(-9.5,-16.14)`、同样的 0.25 m / 5° / 0.05 m / 0.05 m/s / 0.02 m 容忍度；
- 路线：`w4→w5→w6→w7→bay11_turn→bay11_slot`（A*）；模型指令明确“B1 区域的 11 号车位”；执行/泊车/终态判定按 `--goal-node bay11_slot` 选择同一 bay spec；
- 目标隔离：去往 bay 11 的路线搜索排除另一个已声明停车目标 `park_slot`（bay 03），反之亦然；否则无向图会给出经 bay 03/绕行的长回路，且在 w7 与 `w7→w8` 只差 0.1°，仲裁会（正确地）ambiguous。

### 3.2 三个真实尝试

| 尝试 | 起点 / yaw / 段节点 | 结果 | 真实原因 |
|---|---|---|---|
| `C_start_w4_bay11_safe_reject`（run `…T142114Z`） | w4 / -17.526° / 4 | **SAFE_REJECT** | 首轮真实 Taichu 把 B1 判在左侧，`w4→w5` 为 RIGHT；仲裁 `no_compatible_route`；重决策输出“无法确定”（验证层拒绝）。车辆保持 w4 `(-7.599,-7.600)`，0 位移、0 碰撞 |
| `C_bay11_yaw30_pose_uncertain`（`…T142529Z`） | w4 / 30° / 4 | **PARTIAL（定位安全拒绝）** | 第 1 段成功到达分支区域（5.437 m，停在 `(-4.552,-12.102)`），但停车点距 w7 0.534 m、距期望的 `bay11_turn` 0.641 m；下一轮期望 `bay11_turn`，真实最近节点为 w7 → `pose_uncertain`。车辆保持原位，0 碰撞 |
| `C_bay11_yaw30`（`…T142837Z`） | w4 / 30° / 3 | **PARTIAL（执行安全停止）** | 第 1 段到 w7（4.795 m，`(-4.285,-11.064)` yaw -66.269°）；第 2 轮真实 Taichu 首判 `STRAIGHT`（B1 在前方）→ `w7` 无可匹配边；**一次重决策改判 RIGHT**，携带目标隔离后选中 `w7→bay11_turn`，路线 `[w7,bay11_turn,bay11_slot]`；低速泊车控制器在 1.515 m 后于 `(-3.915,-12.533)` yaw -74.885° 触发 `off_route`，安全停止，0 碰撞；车辆未入位 |

第三次尝试的 `parking_verdict`：
- `target_identity=true`（目标节点 `bay11_slot`、bay id `bay11`），说明执行/终态判定确实使用了当前目标；
- 失败原因是 `position_inside_tolerance`、`heading_aligned`、`footprint_inside_bay`、`no_unresolved_safety_stop`；
- `no_collision=true`；车辆在车位外安全停止，**不记为泊车成功**。

### 3.3 C 的直接根因与已做的修复

- **根因**：`w7` 处车辆航向约 -66°，而 `w7→bay11_turn` 入口边方向约 -116°；泊车控制器从 w7 直接跟随该边，初始约 50° 偏差，在 `off_route` 0.6 m / 0.8 s 走廊内 1.515 m 后安全停止。该问题与 DEMO-04 第二绕行修复前的“停车后大角度转向”同类。
- 已修复且真实生效：
  1. bay11 分支节点从 `(-4.077,-12.64)` 移到 `(-4.9,-12.64)`，使 w8 决策位姿不再与分支节点落入 0.5 m 定位歧义（A 回归在最终代码上仍 PASS）；
  2. 目标隔离 `excluded_nodes`（bay11 不经过 bay03，bay03 不经过 bay11），消除无向图长回路造成的 w7 误选/歧义；
  3. `_parking_precheck_plan` 支持“起始节点即分支入口”的短前缀（否则单点路径异常）；
  4. 段节点 3/4 的真实试跑区分了“中间目标与到达半径/最近节点”的问题，最终采用 w7 作为第 1 段目标。
- **尚未完成**：bay11 分支的泊车入口需要类似 DEMO-04 的**切向引入**（从 w7 的实际航向平滑转入 bay11 弧），或调整分支几何使 w7 的航向与入口一致；之后重新验证 C。当前 C 为真实的 PARTIAL（安全停止）。

---

## 4. 代码修改（最小范围）

| 文件 | 修改 |
|---|---|
| `src/vln/carla/underground_carpark_parking.py` | 新增 bay 11 目标：`bay11_turn`/`bay11_slot` 节点、`w7→bay11_turn` 分支、`bay11_turn→bay11_slot` R3.5 南→西入口弧、`BAY11_*` 常量；不改既有 bay 03/绕行边 |
| `src/vln/carla/parking_verdict.py` | 新增 `BAY11_ID/POLYGON/CENTER/SLOT_NODE_ID`；`evaluate_parking_verdict` 增加 `slot_node_id` 参数；`ParkingVerdict` 记录实际 bay/polygon/center/heading；容忍度不变 |
| `src/vln/carla/__init__.py` | 导出 bay 11 判定常量 |
| `src/vln/carla/waypoints.py` | `RouteGraph.astar` 增加 `excluded_nodes`（只影响本次搜索） |
| `src/vln/carla/route_arbitration.py` | `arbitrate_route` 增加 `excluded_nodes`（当前目标隔离） |
| `src/vln/carla/route_redecision.py` | 重决策透传 `excluded_nodes` |
| `scripts/carla_vln_navigate.py` | `PARKING_GOAL_SPECS/NODES`；预检计划支持 bay11_turn/短前缀/停车目标 stop=1.0；泊车控制器/目标航向/预检按当前目标；终态判定按目标 bay spec；每轮排除其他已声明停车目标；A/B/C 的起点/航向/目标均通过既有 CLI |
| 测试 | bay 11 判定（通过/位置失败/身份失败）；bay 11 路线/弧/净空/仲裁与目标隔离；A* `excluded_nodes`；全量回归 |

安全性未降低：未关闭预检、仲裁、Kernel 授权、真实障碍检测或独立泊车判定；未修改泊车容忍度。

---

## 5. 测试

- 全量 `tests/vln`：**1074 passed, 2 failed, 3 skipped**。
- 两个失败为仓库既有 `images/` 图片数量断言（12 vs 4），与本任务无关，未删除图片、未修改无关测试。
- 定向：bay 11 判定/场景测试、路线仲裁、恢复、A* 隔离、既有 DEMO-02/03/04 场景测试均通过。

---

## 6. 真实运行 vs 离线证据

**真实 CARLA 运行证明**：
- A（w6）和最终代码 A 回归的完整多轮真实导航与 bay 03 泊入；
- B（w4、显式 yaw 30°）的真实起始转向收敛和 bay 03 泊入；
- C 的目标切换真实生效：真实 Taichu 的指令/观察/决策、`bay11_slot` 路线 A*、目标隔离、仲裁与独立判定（`target_identity=true`）；C 的三次真实安全拒绝/安全停止；
- A 的 w5/w6-FOV100 真实模型/路线/镜头拒绝；C 的 w4 自然航向真实模型/路线拒绝。

**离线/单元测试证明**：
- bay 11 分支节点/弧/R3.5/净空（07A 点集最小 0.864 m）、判定多边形/中心/容忍度；
- 目标隔离后的 w7 仲裁选择、无隔离时的错误长回路选择；
- A* `excluded_nodes`；预检短前缀；既有场景回归。

**未完成**：C 的最终泊入（真实执行在 bay11 入口前 `off_route` 安全停止）。

---

## 7. 遗留问题与后续建议（仅依据真实结果）

1. **C 的 bay11 分支入口收敛**：为 `w7→bay11_turn` 增加与 DEMO-04 第二绕行相同的切向圆弧引入（从 w7 实际航向平滑到 bay11 弧），或把分支入口放在 w7 航向一致的方向；在真实状态/轨迹上验证 `off_route` 不再触发，再跑最终 C。
2. **中间目标/到达半径**：`bay11_turn` 与 w7 间距 1.17 m、`SegmentMonitor` 到达半径 0.75 m；若以分支入口为段目标，停车点可能更近 w7，导致下一轮 `pose_uncertain`。最终采用 w7 作为第 1 段目标；后续分支几何若改变，需要重新检查节点间距与期望节点的一致性。
3. **模型 B1 侧别与镜头**：w4 自然航向的 B1 有时被判在左侧（A w5、C 第一次），而路线为 RIGHT；w6 的 FOV 100 可能只看到“B”。A/B 使用已验证镜头/航向；后续可在场景定义中固定每个决策点的镜头，但不得硬编码方向。
4. **bay 11 边界**：其多边形按相邻 2.5 m 行结构推导，尚未像 bay 03 那样做独立视觉标定；在 C 真正泊入前应单独标定并记录不确定度。
5. **C 的验证顺序**：C 的前两次尝试分别暴露了模型/路线冲突与定位/到达半径问题；这些是真实缺陷证据，已保留，不应通过跳过仲裁或放宽阈值绕过。

---

## 8. 约束遵守

- 仅在 CARLA 仿真中执行；未连接/控制真实车辆。
- 未自动 commit / push；未做破坏性 Git 操作；既有未提交修改未覆盖。
- 未修改或推送兄弟仓库 `Agent-Kernel`；未修改内嵌 `Agent-Kernel/`。
- 未重启 CARLA 或 Taichu；未安装依赖、未改系统配置。
- 未关闭安全检查、未放宽泊车容忍度、未用 mock 模型结果。
- A 的两次安全拒绝、C 的三次安全拒绝/安全停止均保留原始证据与真实根因。
