# M1-VLN-CARLA-DEMO-03-RESULT — 真实模型驱动的中断恢复与连续泊车

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **任务主目标裁决：PASS**
  （真实障碍中断 → 安全停止 → 新观察 → 真实 Taichu 重决策 → 安全过滤后的东侧绕行 → Kernel 执行 → bay 03 泊入 → 独立判定通过）
- **无安全路线实验：PARTIAL（预期的安全拒绝）**
- 证据目录：`docs/evidence/carla-demo-03/`
- 未 commit / push；`Agent-Kernel/` 快照、兄弟仓库、C++ Kernel Host 与既有用户修改均未改动。

---

## 1. 任务结果

| 实验 | run_id | 结果 | 关键结果 |
|---|---|---|---|
| A 原始基线 | `carla-demo-03-baseline3-carpark_parking-20261027T054429Z` | **PASS** | 3 轮真实 Taichu、3 次 Kernel completed；最终 `(-9.484,-21.217)`，bay 中心距 0.079 m，航向误差 3.55°，边界净空 0.08 m，0 碰撞；独立判定 ok |
| B 真实障碍恢复 | `carla-demo-03-recovery3-carpark_parking-20261027T055852Z` | **PASS** | 3 轮真实 Taichu；第 2 轮安全预检停止（未移动、未调用 Kernel），第 3 轮新观察/重决策后实际走东侧绕行 12.228 m；最终 `(-9.482,-21.233)`，bay 中心距 0.095 m，航向 3.187°，边界 0.079 m，0 碰撞；**2/2 实际执行段的 Kernel completed**（round1、round3；round2 被安全预检阻塞）；独立判定 ok |
| C 无安全路线 | `carla-demo-03-no-safe-carpark_parking-20261027T060257Z` | **PARTIAL（预期）** | 正常边与绕行边同时被真实锥桶阻塞；仲裁 `no_compatible_route`；车辆保持在 w6 `(-5.597,-9.639)`、速度 0、无碰撞；未强行通过、未冒充泊车成功 |

`recovery3/result.json → checks` 全部为 true，包括
`goal_reached`、`recovery_used_new_frame`、`recovery_route_changed`、`recovery_executed`、
`recovery_reached_goal`、`recovery_selected_edge_unblocked`、`obstacle_injection_real_actor`、
`recovery_blocked_edges_recorded`、`parking_verdict_confirmed`、`parking_no_collision`、
`parking_stable_stop`、`settings_restored`、`cleanup_no_leftovers`。

---

## 2. 关键代码改动与解决的实际问题

| 文件 | 修改 | 解决的问题 |
|---|---|---|
| `src/vln/carla/underground_carpark_parking.py` | 新增真实东侧绕行：`w6→bypass_r1→bypass_r2→park_join`，`park_join` 是 DEMO-02 车位弧上的点（弧长 4.5 m）；`park_join→park_slot` 复用已验证车位弧后缀；Rmin=3.5 m，对锥桶 footprint 净空 1.131 m | 原正常走廊没有替代路线；直接 `r3→slot` 收尾造成 y 偏南/越界；汇入已验证车位弧后恢复与基线共用最终入位几何 |
| `src/vln/carla/route_arbitration.py` | 新增 `blocked_edges` 过滤；候选记录 `blocked`；无可用边时 `no_compatible_route` | 模型方向正确但边被真实安全预检阻塞时，不能继续选失效旧路线；无安全路线时明确拒绝 |
| `scripts/carla_vln_navigate.py` | ① 真实静态障碍注入（`--obstacle-round/x/y/z`，可选第二个）；② 走廊全路线 `path_origin_s` 预检（起点从 3.0 m 开始，避免射线命中自车）；③ 恢复轮的真实净空阻塞过滤；④ 恢复提示词和新帧；⑤ Kernel 执行路线切换到绕行目标；⑥ 泊车成功距离收紧到 0.12 m 以触发 DEMO-02 最终对齐；⑦ 障碍/恢复证据和检查 | 障碍在 w8→park_entry 前方时，旧路线预检必须能在 w6 安全停止；恢复必须换到真实可行的右侧绕行边；最终位姿必须仍通过 DEMO-02 判定 |
| `src/vln/carla/route_arbitration.py` / 测试 | 阻塞候选/无安全路线测试 | 覆盖“正常边阻塞 → 绕行边被选”“两边都阻塞 → 拒绝” |
| `tests/vln/test_carla_carpark_parking_scene.py` | 新增东侧绕行几何/R/净空、阻塞仲裁、无安全路线拒绝测试 | 覆盖本次根因 |
| `docs/evidence/carla-demo-03/**` | 基线、恢复、无安全路线的结果、日志、机载帧、最终照片、静态模型探针、俯视图 | 可复现证据 |

---

## 3. 真实中断恢复证据（recovery3）

### 3.1 障碍注入

| 项目 | 值 |
|---|---|
| 注入轮次 | 第 2 轮模型/仲裁完成之后、执行预检之前 |
| Actor | `static.prop.trafficcone01`，role `vln_obstacle_demo03_primary`，id **402** |
| 位置 | `(-4.0,-15.6,5.9)`，yaw 0 |
| 注入帧/时间 | frame **7014819** / `2026-10-27T06:00:37.787339+00:00` |
| 几何关系 | 位于正常 `w8→park_entry` 路径上；正常路线 footprint 净空 0.012 m（阻塞），东侧绕行 1.012 m（可通行） |
| 清理 | `cleanup.leftover_vln_actors=0`，障碍 actor 已由 session 清理 |

### 3.2 中断与安全停止

- 第 2 轮模型（新帧 7014817）输出 `B1 / RIGHT / RIGHT`；选择正常边 `w6→w7`。
- `w6` 处全路线预检（`w6→w7→w8→park_entry`）在障碍处命中，`stop_reason=safety_precheck`，
  `executed=False`，车辆 **0 m 位移**，停在 `(-5.597,-9.639)`。
- 恢复策略 `eligible`：`attempt=1/max=1`，`matched_node=w6`，`goal_reachable_candidates=3`。

### 3.3 新观察与真实 Taichu 重决策

- 第 3 轮是新帧 **7014848**（与失败帧 7014817 不同）。
- 模型请求：`http://127.0.0.1:8100/v1/chat/completions`，HTTP 200，
  `response_model=ZDTaichu5.0-9B`，`server_response_id=chatcmpl-f1244038194740f8a9d53daf`，
  `authorization_header_present=false`（本地服务）。
- 原始输出（节选）：

```text
Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: The "B1" sign is clearly visible on the concrete pillar to the right of the current driving lane.
```

- 恢复提示词明确包含：“上一段因前方路线被静态障碍阻挡而安全停止……不要重复被安全预检拒绝的直行路线。”
- 真实模型方向为 RIGHT。系统没有硬编码绕行方向；RIGHT 同时匹配正常边和东侧绕行边，但真实净空检查把
  `w6→w7`（0.012 m）和 `w6→w5`（0.012 m）标为 blocked，只有 `w6→bypass_r1`（1.012 m）可用，因此选中绕行边。

### 3.4 实际路线与 Kernel 执行

| 轮 | 模型 response_id | 观察帧 | 选定边 | 执行结果 | 位移 |
|---|---|---|---|---|---:|
| 1 | `chatcmpl-f07379c3a04b40dea9d00b4b` | 7014724 | `w4→w5` | completed | 2.858 m |
| 2 | `chatcmpl-8a274acea5014daeabf784c3` | 7014817 | `w6→w7` | safety_precheck, executed=False | 0.000 m |
| 3 | `chatcmpl-f1244038194740f8a9d53daf` | 7014848 | `w6→bypass_r1` | completed | **12.228 m** |

- 第 3 轮执行路线：`[w6, bypass_r1, bypass_r2, park_join, park_slot]`；
  Kernel transaction `authorized=true`、`status=completed`，车辆 `completed`；
  `recovery_selected_edge=[w6,bypass_r1]`，`recovery_route_changed=true`，
  `recovery_executed=true`，`recovery_reached_goal=true`。
- 实际车辆移动 12.228 m，依次经过东侧开放区、`park_join`（DEMO-02 车位弧 s=4.5 m），
  再沿已验证车位弧进入 bay 03；不是等待障碍消失或重放旧路线。
- 全程碰撞传感器事件为 0；安全门、路线仲裁、Kernel 授权、最终判定均未绕过。

### 3.5 最终独立泊车判定（recovery3）

```text
x=-9.482  y=-21.233  yaw=-176.813°  speed=0.000 m/s
距 bay 中心 (-9.5,-21.14)：0.095 m
航向误差：3.187°
四角均在 polygon 内；最小边界净空 0.079 m
20 tick 稳定：max_speed=0.000, position_drift=0.000
collision_count=0；Kernel execution_status=completed；safety_stop_reason=success
```

`parking_verdict.ok=true`，九项检查全部 true；最终照片
`docs/evidence/carla-demo-03/recovery3_final_photo/final_parking_7016883.png`。

---

## 4. 基线回归（baseline3）

- 运行：`carla-demo-03-baseline3-carpark_parking-20261027T054429Z`，无障碍，正常路径。
- 3 轮真实 Taichu（response id 均不同）、3 次 Kernel completed；
  位移 2.858 / 4.118 / 9.370 m。
- 最终 `(-9.484,-21.217)`，bay 中心距 0.079 m、航向 3.55°、边界 0.08 m、0 碰撞；独立判定 `ok=true`。
- **PASS**。基线3 在最终恢复调优（`park_join` 汇入、停车成功距离 0.12 m）之前运行；
  这些改动只影响东侧绕行分支和最终对齐触发，正常路线仍为
  `w4→w5→w6→w7→w8→park_entry→park_slot`，未改变 DEMO-02 最终判定阈值。

---

## 5. 无安全恢复路线（no_safe_route）

| 项目 | 值 |
|---|---|
| 主障碍 | (-4.0,-15.6)，actor 412 |
| 绕行障碍 | (-3.47,-19.24)，actor 413（位于 `bypass_r2`） |
| 阻塞证据 | `w6→w7`: 0.012 m；`w6→w5`: 0.012 m；`w6→bypass_r1`: 0.03 m；均 <0.2 m |
| 第 3 轮模型 | 真实 Taichu 新帧 7022101，输出 RIGHT |
| 仲裁 | `no_compatible_route`（“no reachable unblocked edge ... has turn class RIGHT”） |
| 车辆最终 | `(-5.597,-9.639)`，速度 0，无碰撞 |
| 清理 | `leftover_vln_actors=0`，两个障碍已清理 |
| 裁决 | **PARTIAL（安全拒绝，预期）**；未强行执行被阻塞路线 |

第 3 轮使用 `--no-route-redecision`，因此没有第二次模型请求；系统在真实阻塞证据下直接安全拒绝。
这是任务要求的失败路径，不计为完整恢复泊车成功。

---

## 6. 测试

| 测试 | 结果 |
|---|---|
| 停车场景/仲裁（含新增东侧绕行、阻塞过滤、无安全路线） | **35 passed** |
| 本次定向：停车场景/控制/几何/判定/仲裁/Kernel bridge/恢复策略 | **92 passed** |
| 完整 `tests/vln` | **1064 passed, 2 failed, 3 skipped** |
| `tests/integration` | **68 passed, 162 skipped, 0 failed** |

2 个失败仍是已知历史问题：`images/` 目录实际 12 张、测试期望 4 张
（`test_image_input.py`、`test_server_client.py`），与本任务无关，未修改或隐藏。

---

## 7. 证据路径

```text
docs/evidence/carla-demo-03/
  baseline3/                   基线 PASS result.json + 3 轮观察帧 + Kernel 事务
  baseline3_video/             320x180/5fps 真实机载帧
  baseline3_final_photo/
  recovery3/                   恢复 PASS result.json + 3 轮观察帧 + Kernel 事务
  recovery3_video/             320x180/5fps 真实机载帧（round1 17、round2 1、round3 501）
  recovery3_final_photo/
  no_safe_route/               无安全路线 PARTIAL result.json + 两障碍阻塞证据
  no_safe_route_video/
  no_safe_route_console.log
  baseline3_console.log / recovery3_console.log
  probe/model_at_w6_obstacle.json  真实 Taichu 静态 w6 障碍探针（RIGHT）
  probe/stitched_map_with_demo02.png / grid_*.png  真实俯视布局与 DEMO-02 路线叠加
```

---

## 8. Git、环境与未解决限制

- HEAD `2d88614`，分支 `main`；**未 commit、未 push**。
- 本次新增/修改位于未跟踪的 `src/vln/carla/`、`scripts/`、`tests/vln/test_carla_*`、
  `docs/evidence/carla-demo-03/` 与本报告；既有 `pyproject.toml`、`runtime_host/*`、
  `src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py` 修改保持原样。
- `Agent-Kernel/` 快照和兄弟仓库未修改；C++ Kernel Host 未重建。
- CARLA 0.10.0 / Medium / `UndergroundCarPark`，`127.0.0.1:2000`；
  Taichu 本地 `127.0.0.1:8100`，模型 `ZDTaichu5.0-9B`；Kernel Host 本地二进制。
  Taichu 进程为本机 PID 5699（`vln-zdtaichu` 环境）；其启动目录当前显示 `(deleted)`，是启动目录被删除/重命名后的进程状态，不是远程服务；请求 `authorization_header_present=false`。
- 每次运行后 `cleanup.leftover_vln_actors=0`、设置恢复；本次运行使用 320×180/5 fps 机载相机。
- 限制：
  - 障碍注入是实验用 CLI hook，位置/蓝图为固定参数；不是通用障碍检测/规避产品。
  - 东侧绕行使用 B1 开放 bay-15 区域和实测几何；不是地图上的标线车道；
    对锥桶 footprint 净空约 1.13 m，最终边界净空 0.079 m。
  - 恢复轮真实模型方向仍为 RIGHT；绕行选择由真实模型方向 + 实测阻塞过滤 + 路线图共同决定，
    不是模型逐帧控制油门/刹车/转向。
  - 无安全路线是预期的安全拒绝，不是完整恢复泊车。
  - 高分辨率运动相机 RenderThread 稳定性未重新验证；本次使用低分辨率配置。
  - 仅 CARLA 仿真；未使用 Autoware/ROS 2；未控制真实车辆。
- 过程中保留的真实失败/近通过证据：`baseline`（预检射线命中自车）、`baseline2`（清理后状态误判）、
  `recovery`/`recovery2`（绕行成功但最终 y 偏南），以及最终 `recovery3`。

---

## 9. 结论

- **任务主目标：PASS。** 在 DEMO-02 基线未破坏的前提下，真实 CARLA 障碍触发了真实安全停止；
  中断后取得新观察并调用真实 Taichu；恢复路线由模型方向、真实净空过滤和现有仲裁共同确定；
  车辆实际执行东侧绕行并完成 bay 03 泊入，通过 DEMO-02 独立最终判定。
- **无安全路线：PARTIAL（预期安全拒绝）。** 系统在两个真实障碍同时阻塞正常边和绕行边时
  明确拒绝继续执行并保持安全停止。
