# M1-VLN-CARLA-DEMO-04-RESULT — 连续两次真实障碍中断

> **2026-10-27 后续更新：DEMO-04B 已在用户明确授权下重启 CARLA demo server，并完成最终代码的真实 B/C/A 验收。**
> B 连续两次中断 + 最终泊车 **PASS**；C 无安全路线 **PASS（预期 PARTIAL 安全拒绝）**；A 基线回归 **PASS**。
> 本文件第 1/5/6 节的 BLOCKED 是 04 阶段状态；最终真实结果与证据见
> `docs/M1-VLN-CARLA-DEMO-04B-RESULT.md` 与 `docs/evidence/carla-demo-04b/`。

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **本次任务裁决：BLOCKED（未完成 B/C 真实验收）**
  - A 基线：**PASS**（真实 Taichu + Agent-Kernel + CARLA，bay 03 泊入，独立判定通过）。
  - B 连续两次中断：**未完成**。第一次中断/恢复、第二次真实中断/安全停止/新观察/模型再决策/仲裁均已真实发生；第二次恢复的执行未能在当前低速跟踪器下完成（详见第 4 节）。
  - C 无安全路线：**未执行**。一次为修正障碍位姿而主动终止的运行把 CARLA 世界留在了 `frame=0`、`actors=0` 的状态；`load_world/apply_settings` 属于对常驻 CARLA 服务的重配置，未获授权，因此停止真实车辆运行并如实记录。
- 证据目录：`docs/evidence/carla-demo-04/`
- 未 commit / push；`Agent-Kernel/` 快照、兄弟仓库、Taichu 服务均未改动或中断。

> 本报告不把“第二次恢复的路线几何离线可行”当作“真实运行成功”。A 的结果来自真实运行；B/C 的未完成状态与失败运行全部保留在证据目录中。

---

## 1. 实验与运行结果

| 实验 | run_id / 目录 | 结果 | 关键事实 |
|---|---|---|---|
| A 原始基线 | `carla-demo04-baseline-carpark_parking-20261027T090348Z` / `baseline` | **PASS** | 3 轮真实 Taichu（全部 `RIGHT`）、3 次 Kernel `completed`；最终 `(-9.489,-21.218)` yaw `-176.452°`；bay 中心距 0.079 m、航向误差 3.548°、边界净空 0.079 m、0 碰撞、稳定停止；独立 `parking_verdict.ok=true` |
| B 连续两次中断 | `carla-demo04-continuous-carpark_parking-20261027T090704Z` / `continuous_failed_1` | FAIL（已修复） | 第 1 轮正常；第 2 轮主障碍安全预检停止；第 3 轮恢复轮在阻塞边审计时抛 `path needs at least two points`（不可达反向邻居 `w5` 产生单点路径）。车辆停在 w6，0 碰撞 |
| B | `carla-demo04-continuous-carpark_parking-20261027T091223Z` / `continuous_failed_2` | PARTIAL（安全拒绝） | 第 3 轮真实第二次中断：`static.prop.trafficwarning`（actor 476，frame 8545283）在绕行途中被前方射线/安全门检测到，车辆移动 5.029 m 后停于 `bypass_r1`（节点距 0.133 m），`stop_reason=obstacle`；第 4 轮新帧、真实 Taichu 输出 `RIGHT`、仲裁基于真实阻塞边拒绝旧绕行，但当时可用的新绕行边只有 `LEFT` 类；随后的一次重决策（当时尚未传递 blocked_edges）选中被阻塞的旧边，执行预检再次停止；恢复预算 2/2 用尽，车辆停在 r1 `(-2.307,-13.442)`，0 碰撞 |
| B | `carla-demo04-continuous-carpark_parking-20261027T092215Z` / `continuous_failed_3` | PARTIAL（安全拒绝） | 第 1 轮真实 Taichu 把最近的 B1 判在左侧，输出 `LEFT`；w4 只有 `RIGHT` 正常边，仲裁 `no_compatible_route`；车辆保持在 w4，0 运动、0 碰撞。该失败表明 B1 标识在画面两侧同时存在，模型侧别判定并非完全稳定 |
| B | `carla-demo04-continuous-carpark_parking-20261027T092817Z` / `continuous_failed_4` | PARTIAL（安全拒绝） | 第 3 轮真实第二次中断与 post-motion 恢复同上；第 4 轮真实 Taichu 输出 `LEFT`，双入口机制选中 `bypass_r1→bypass2_left`；执行 0.855 m 后在 `(-1.598,-13.92)` yaw `-46.2°` 触发 `off_route`。原因：当时的新入口路径仍以 `+9°` 东向切线开始，与车辆实际停车航向 `-57.1°` 相差约 66°，低速跟踪器在 0.6 m/0.8 s 的偏航走廊内无法收敛。恢复预算用尽，车辆安全停止，0 碰撞 |
| B（配置纠正中主动终止） | `continuous_aborted_cone_s5` | 主动终止（无 result.json） | 为把第二个锥桶从 `edge-s=5.0`（停车点更晚、航向会偏离 -57.1°）改到 `edge-s=3.8` 而终止；只保留 3 个观察帧和日志。此操作后 CARLA 世界进入异常状态（见第 5 节） |
| B（最终代码首次重跑） | `carla-demo04-continuous-carpark_parking-20261027T094808Z` / `continuous_failed_5` | FAIL（环境） | `waypoint_floor_validation` 在 w5/w6/w7 读到 `floor_z=7.0/7.0/6.635`，拒绝行驶；`w4/w8/park_entry/park_slot` 仍为 5.801。世界 `frame=0`、`actors=0`，与代码无关 |
| C 无安全路线 | — | 未执行 | CARLA 世界异常；`load_world`/`apply_settings` 需用户授权（常驻服务重配置） |

A 基线在 DEMO-04 运行器/恢复策略下完成；该次运行使用的是第二绕行几何定型之前的代码，基线路由与决策不使用第二绕行节点。最终代码的 A 复跑需与 B/C 一起在 CARLA 世界恢复后执行（第 5/6 节）。

`baseline/result.json → checks` 中与基线相关的检查全部为 true；`parking_verdict` 全部通过。B 的失败运行均保留 `result.json`、控制台日志、观察帧、视频与最终照片（`continuous_failed_*`）。

---

## 2. 已完成的代码与测试

| 文件 | 修改 | 目的 |
|---|---|---|
| `src/vln/carla/route_recovery.py` | 恢复策略新增 post-motion 触发：`stop_reason ∈ {obstacle, clearance_margin}`、`stopped=True`；保留预执行拒绝；`RecoveryDecision.trigger` 区分 `pre_execution_refusal` / `post_motion_blocked_stop`；仍要求真实节点、预算与 ≥2 条可达边 | 第二次真实中断后允许新观察/再决策，而不是把真实安全停止误判为不可恢复 |
| `src/vln/carla/route_arbitration.py`、`waypoints.py` | 候选路线 A* 增加“不得立即原路返回刚离开的节点”的 `excluded_edges`；根路线保持原语义 | 无向图下，新绕行入口的 A* 曾通过被阻塞的旧边回退；现在候选路线与新分支一致 |
| `src/vln/carla/route_redecision.py` | 重决策新增 `blocked_edges` 透传 | 重决策不得再选择已被真实净空检查拒绝的边（failed_2 的直接原因） |
| `src/vln/carla/underground_carpark_parking.py` | 新增第二绕行：`bypass_r1 → bypass2_left / bypass2_east → park_join2 → park_slot`；以实测停车航向 `-57.142°` 为起点的 R3.5 切向圆弧（38°）+ 经真实柱网之间的东/南环线；双入口共享同一几何，分别读出 LEFT（弧端）与 RIGHT（南东角）；最小半径 3.1 m（车辆运动学极限 3.0 m） | 第二次恢复不再要求停车后立即 90° 转向；模型 B1 侧别为 LEFT 或 RIGHT 都有对应且同一安全几何的边 |
| `scripts/carla_vln_navigate.py` | ① Kernel 处理器对合法停止返回 `status=completed`（`segment_success` 独立记录），保留真实 `stop_reason`；② `--mid-obstacle-*` 在 Kernel 驱动的运动途中注入真实障碍；③ 真实障碍 bbox 世界角点加入净空点集（修复刚生成 actor `get_transform()` 仍为单位变换导致的局部坐标错误）；④ post-motion 恢复使用真实停车后最近图节点；⑤ 段目标切换覆盖双入口；⑥ 额外 `--extra-obstacle-round` 用于无安全路线；⑦ 新检查（中途注入、障碍在车前方、第二次恢复有真实位移、第二次恢复换路线、无安全路线且未运动） | 第二次中断必须由真实安全门触发、保持 Kernel 证据、按真实位姿恢复；失败必须可审计 |
| 测试 | `test_carla_route_recovery.py` 重写/扩展；`test_carla_carpark_parking_scene.py` 新增双入口几何/R/净空、LEFT/RIGHT 仲裁、无安全路线、A* 排除回退；仲裁/重决策回归 | 覆盖本次根因 |

测试结果（最终代码）：`1071 passed, 2 failed, 3 skipped`。两个失败为仓库既有的 `images/` 图片数量断言（12 vs 4），与本任务无关，未修改、未隐藏。定向测试 `test_carla_route_recovery.py`、`test_carla_carpark_parking_scene.py`、`test_carla_route_arbitration.py` 共 47 passed。

最终第二绕行（尚未真实运行）的离线校验：
- 路径：`bypass_r1` 起点的 R3.5 切向圆弧（航向 `-57.142°→-19.1°`，38°）→ 东/南环线 → `park_join2`（DEMO-02 车位弧 s=6.0）→ `park_slot`；长度约 26.4 m。
- `turn_metrics`：`min_radius_m=3.1`，`limit_radius_m=3.0`，`kinematically_feasible=true`。
- 保守点集（07A + 主锥桶 + 第二锥桶 + 实测柱网 `(1.25,-19)/(8.6,-19)/(1.4,-26.9)/(8.6,-26.9)`）最小 footprint 净空 0.59 m（最差点为 07A 柱点 `(1.0,-26.57)` 的保守表示）。
- 真实停车位姿 `(-2.307,-13.442, -57.142°)` 下，两个入口的整车预检均 `blocked=false`、`min_hit=3.51 m`、地面 5.80 m。
- 双入口在真实位姿下的仲裁：`LEFT → bypass2_left`，`RIGHT → bypass2_east`；两条路线均为 `bypass_r1→entry→park_join2→park_slot`，旧 `bypass_r1→bypass_r2` 与 `bypass_r1→w6` 均被真实净空标记为 blocked。

---

## 3. 第一次中断与恢复（已真实证明）

来自 `continuous_failed_2` / `_4` 的共同前 3 轮（与 DEMO-03 的已验证链一致）：

1. 第 1 轮：真实 Taichu `B1/RIGHT`，Kernel 执行 `w4→w6`，2.858 m。
2. 第 2 轮：真实 Taichu `B1/RIGHT`，选择正常边 `w6→w7`；注入主锥桶 `(-4.0,-15.6,5.9)`（failed_2 为 actor 472 / frame 8544934；failed_4 为 actor 493 / frame 8624563）；执行预检 `safety_precheck`，0 m 位移。
3. 第 3 轮：新帧、真实 Taichu `B1/RIGHT`，恢复策略 `eligible`（`attempt=1`，node `w6`），真实净空审计把 `w6→w7` 标为 blocked、`w6→bypass_r1` 可通行；仲裁选中 `w6→bypass_r1`，Kernel 执行绕行。

这三次真实模型调用、真实障碍注入、真实安全预检和 Kernel 完成均有 `request`/`kernel_bridge_transactions.jsonl`/`round_*_frame_*.png` 证据。

## 4. 第二次真实中断与再决策（已真实证明）

`continuous_failed_2`（trailer 版本）与 `_4`（trailer 版本）的第 3 轮：

| 项目 | 值（failed_2 / failed_4 同构） |
|---|---|
| 第二障碍 | `static.prop.trafficwarning`，role `vln_obstacle_demo03_secondary_mid`，actor 476（failed_4 为 497） |
| 注入方式 | Kernel 驱动的绕行段内，车辆进度 `s=4.66` 时在旧 `bypass_r1→bypass_r2` 的 `edge-s=5.0` 处生成 |
| 注入帧 | failed_2：8545283；failed_4：8624912 |
| 停止 | `stop_reason=obstacle`，移动 5.029 m，停于 `(-2.307,-13.442)`（bypass_r1 距 0.133 m），速度 0 |
| 恢复策略 | `post_motion_blocked_stop`，`attempt=2/max=2`，node `bypass_r1`，可达候选 3 |
| 第 4 轮新观察 | 新帧；真实 Taichu 输出 `B1`；failed_2 为 `RIGHT`，failed_4 为 `LEFT` |
| 仲裁 | 真实阻塞边审计标记 `bypass_r1→bypass_r2` 与 `bypass_r1→w6` blocked；新绕行边可通行 |
| 结果 | failed_2：当时新边只有 LEFT 类，RIGHT 无可用边 → 旧重决策选中被阻塞旧边 → 预检停止；failed_4：LEFT 选中 `bypass2_left`，执行 0.855 m 后 `off_route` |

**结论**：第二次真实中断、真实安全停止、新帧、真实模型再决策、基于真实净空的仲裁都已发生；失败点是第二次恢复的**执行收敛/方向分类**，不是“没有触发再决策”。

根因与修复：
- `failed_2` 的根因之一：重决策没有携带 blocked_edges（已修复）；另一根因：新环线入口的 `edge_end_bearing` 分类与模型 B1 侧别不一致（已用双入口修复）。
- `failed_4` 的根因：新环线以 `+9°` 东向切线开始，而实际停车航向为 `-57.1°`，低速跟踪器在 0.6 m/0.8 s 的 `off_route` 走廊内无法完成约 66° 的收敛。最终代码已把第二绕行改为**以实测停车航向 -57.142° 为起点的 R3.5 切向圆弧（38°）**，再用双入口覆盖 LEFT/RIGHT；该几何已完成离线 R/净空/预检校验，但因 CARLA 世界异常尚未真实运行。
- 第二障碍从 `trafficwarning` 改回 `trafficcone01`：前者 3.58 m 宽的 footprint 会占满 `bypass_r1` 东侧与柱网之间的通道，并使最终汇入车位弧的走廊过窄；锥桶在 `edge-s=3.8` 处可把车稳定停在 `bypass_r1`（实测 yaw `-57.1°`），且不侵入新环线的南侧走廊。模型的方向判定来自 B1 标识，不要求它必须看见第二个锥桶；真实安全/仲裁仍使用该锥桶的真实 actor 与净空。

---

## 5. CARLA 世界异常（BLOCKED 的直接原因）

- 为修正第二锥桶位姿（`edge-s: 5.0 → 3.8`），我主动终止了一次正在运行的 B 运行（`continuous_aborted_cone_s5`）。终止后 CARLA 世界变为：
  - `map = Carla/Maps/UndergroundCarPark`，`spawn_points=28`，但 `frame=0`、`actors=0`（连 spectator/交通灯都不在）；
  - 下一次运行的 `validate_waypoints` 在 `w5/w6/w7` 读到 `floor_z=7.0/7.0/6.635`，而 `w4/w8/park_entry/park_slot` 仍为 5.801，导致拒绝行驶（`continuous_failed_5`）。
- 恢复该世界需要 `client.load_world(...)` 或 `world.apply_settings(...)`；这两者会重置常驻 CARLA 服务/销毁全部 actor，属于“重启/重配置常驻服务”。按用户约束未擅自执行；该操作已被运行策略拦截，需用户显式授权后才能继续。
- 因此 B/C 的最终真实运行与证据在当前会话内无法完成。没有把离线几何或旧证据冒充为 DEMO-04 的 B/C 成功。

**需要用户授权的最小后续动作**：重载/重启 `127.0.0.1:2000` 的 CARLA 世界（`load_world('Carla/Maps/UndergroundCarPark')` 或重启该 demo server），然后执行第 6 节的 B/C 命令。Taichu 服务无需改动。

---

## 6. 待执行的真实 B/C（获授权后）

B（第二次障碍为锥桶，位于旧绕行 `edge-s=3.8`；最终切向圆弧 + 双入口）：

```bash
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_vln_navigate.py \
  --scenario carpark_parking --targets B1,B1,B1,B1 --round-fovs 100,70,70,70,70 \
  --segment-nodes 2 --rounds 5 --task-label M1-VLN-CARLA-DEMO-04 \
  --run-prefix carla-demo04-continuous \
  --output-dir docs/evidence/carla-demo-04/continuous \
  --video-dir docs/evidence/carla-demo-04/continuous_video \
  --video-width 320 --video-height 180 --video-fps 5 \
  --final-photo-dir docs/evidence/carla-demo-04/continuous_final_photo \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --kernel-exec-timeout-ms 300000 \
  --obstacle-round 2 --obstacle-x -4.0 --obstacle-y -15.6 --obstacle-z 5.9 \
  --obstacle-blueprint static.prop.trafficcone01 \
  --recover-after-safety-stop --max-recovery-attempts 2 \
  --mid-obstacle-round 3 --mid-obstacle-edge bypass_r1,bypass_r2 \
  --mid-obstacle-edge-s 3.8 --mid-obstacle-trigger-edge-s 0.1 \
  --mid-obstacle-blueprint static.prop.trafficcone01 --mid-obstacle-z 5.9 \
  --mid-obstacle-yaw-offset-deg 0.0 \
  --max-parking-steps 4000 --max-parking-sim-seconds 240
```

C（在 B 的第 4 轮观察前，用真实锥桶封住新环线入口 `(3.8,-17.4)`，并要求无重决策的安全拒绝）：

```bash
# 同上，外加：
  --extra-obstacle-round 4 --extra-obstacle-x 3.8 --extra-obstacle-y -17.4 \
  --extra-obstacle-z 5.9 --extra-obstacle-blueprint static.prop.trafficcone01 \
  --no-route-redecision
```

验收口径（不降低）：B 需要真实两次中断、两次新观察/模型/仲裁、第二次恢复真实执行到 bay 03，且 `parking_verdict.ok=true`、0 碰撞；C 需要真实额外障碍把全部候选边标为 blocked，车辆不运动、不碰撞、`no_safe_route_refused_without_motion=true`，结果按预期为 PARTIAL。

---

## 7. 约束遵守

- 未连接/控制真实车辆；仅 CARLA。
- 未 commit / push；未做破坏性 Git 操作。
- 未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。
- 未中断或重启 Taichu（PID 5699 仍健康，`/v1/models` 正常）。
- 未安装依赖、未改系统配置；未擅自重启/重配置 CARLA 常驻服务（因此 B/C 标记 BLOCKED）。
- 证据中未写入密钥/令牌；Kernel bridge token 仅以 `token_recorded=false` 记录。
- 失败运行（`continuous_failed_1..5`、`continuous_aborted_cone_s5`）均保留，未只保留成功日志。
