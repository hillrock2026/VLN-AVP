# M1-VLN-CARLA-DEMO-04B-RESULT — 最终代码真实闭环验收

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **任务裁决**
  - **B 连续两次真实障碍中断 + 第二次恢复 + bay 03 泊入：PASS**
  - **C 无安全路线安全拒绝：PASS（预期结果状态为 PARTIAL）**
  - **A 最终代码基线回归：PASS**
  - 最小运行确认：PASS
- 证据目录：`docs/evidence/carla-demo-04b/`
- 未 commit / push；未修改兄弟仓库 `Agent-Kernel`；Taichu 服务未重启、未中断。

---

## 1. 结果总览

| 实验 | run_id / 目录 | 结果 | 关键结果 |
|---|---|---|---|
| 最小确认 | `minimal_confirm/` | **PASS** | CARLA 0.10.0、`UndergroundCarPark`、28 spawn point、16 个 map actor；ego 在 w4 生成并落到 `(-7.599,-7.600,5.785)`，速度 0；真实相机帧 8365（1280×720，3,686,400 B）；清理后 16 个 map actor、设置恢复 |
| A 基线回归 | `carla-demo04b-baseline-carpark_parking-20261027T131051Z` / `baseline_final` | **PASS** | 3 轮真实 Taichu（全部 RIGHT）、3 次 Kernel completed；最终 `(-9.484,-21.217)` yaw `-176.450°`；bay 中心距 0.079 m、航向 3.550°、边界 0.080 m、0 碰撞、稳定；`parking_verdict` 全部通过 |
| B 连续两次中断 | `carla-demo04b-continuous-carpark_parking-20261027T130207Z` / `continuous` | **PASS** | 4 轮真实 Taichu（全部 RIGHT）、3 次 Kernel 执行（r1 成功、r3 真实障碍停止、r4 成功）；第一次中断在 w6 预检、第二次中断在绕行途中 `obstacle` 停止（移动 5.029 m，停于 `bypass_r1` 0.133 m）；第 4 轮真实再决策选择 `bypass_r1→bypass2_east`，沿最终切向圆弧双入口环线执行；最终 `(-9.384,-21.285)` yaw `177.778°`；bay 中心距 0.186 m、航向误差 -2.222°、边界净空 0.069 m、0 碰撞、稳定；`parking_verdict` 9/9 通过；44 项适用检查全部 true |
| C 无安全路线 | `carla-demo04b-no-safe-carpark_parking-20261027T130634Z` / `no_safe_route` | **PARTIAL（预期安全拒绝）** | 第 4 轮真实注入第三个锥桶 actor 67 `(3.8,-17.4)`，真实净空审计把 `bypass2_east`/`bypass2_left`/`bypass_r2`/`w6` 全部标为 blocked（0.001–0.003 m）；真实 Taichu 输出 LEFT，仲裁 `no_compatible_route`；未执行任何被阻塞路线；车辆保持 `(-2.307,-13.442)`、速度 0、0 碰撞；`no_safe_route_refused_without_motion=true` |

B 的关键检查全部为 true：`recovery_used_new_frame`、`recovery_route_changed`、`recovery_executed`、`recovery_reached_goal`、`recovery_selected_edge_unblocked`、`mid_obstacle_real_actor_spawned`、`mid_obstacle_was_ahead_of_the_moving_vehicle`、`second_recovery_followed_real_motion`、`second_recovery_used_a_new_route`、`parking_verdict_confirmed`、`parking_no_collision`、`parking_stable_stop`、`settings_restored`、`cleanup_no_leftovers`。

---

## 2. 环境恢复（用户明确授权）

- 上一轮主动终止的运行把 CARLA 进程留在 `frame=0`、`actors=0`、`sync=true`；`load_world` 抛 `RuntimeError: std::exception`，服务日志为 `Invalid session: no stream available with id 6`。
- 只读检查确认：RPC 正常、地图 `Carla/Maps/UndergroundCarPark`、28 spawn point、w4–w8/park_entry/park_slot/r1/park_join2 地面高度 5.801–5.802 m。
- 获得用户明确授权后：旧 CARLA 进程忽略 SIGTERM，按授权 SIGKILL 停止旧 PID 2608702/2608687/2608685；以相同参数重新启动
  `CarlaUnreal.sh -RenderOffScreen -nosound -quality-level=Medium -graphicsadapter=1 -carla-rpc-port=2000`，日志 `carla_demo_server7.log`。
- 新进程默认地图即 `UndergroundCarPark`，16 个 map actor（spectator + 交通灯），世界正常 tick；地面高度 5.8 m。无需再 `load_world`。
- Taichu（PID 5699）全程未重启、未中断；`/v1/models` 正常。

---

## 3. 本次代码修复（直接根因）

| 文件 | 修改 | 解决的问题 |
|---|---|---|
| `scripts/carla_vln_navigate.py` | 恢复证据回填：每次恢复执行结束后，把 `observation_frame_id`/`selected_edge`/`route_changed`/`executed`/`moved_m`/`kernel_execution_status` 等写回 `result["recoveries"]` 中对应 `after_round` 的条目 | 第一次（非最终）恢复的证据条目此前只在 `rounds[i].recovery` 里更新，`recoveries[*]` 仍为 None，导致 B 已真实泊入但 `recovery_*` 检查为 false、状态被误判 PARTIAL |
| 运行参数（非安全阈值） | `--max-new-tokens 4096 --timeout 360` | 第 4 轮恢复提示词更长；1800 token 时真实 Taichu 在 `finish_reason=stop` 下把 1800 token 全部用于推理，正文为空（`model_output_invalid`）。提高生成预算后正常输出 |
| 既有最终代码（04 已实现，本次真实运行验证） | 第二绕行切向圆弧 R3.5（38°，起点航向 -57.142°）+ 东/南环线；`bypass2_left`/`bypass2_east` 双入口；`blocked_edges` 透传到重决策；post-motion 最近节点恢复；Kernel 合法停止保留真实 `stop_reason`；真实障碍 bbox 世界角点净空 | 第二次恢复要求停车后不再做 90° 急转；LEFT/RIGHT 两种 B1 侧别都有同几何的安全边；重决策不得重复被阻塞旧边 |

安全性没有降低：路线仲裁、安全预检、Kernel 授权、真实障碍检测、独立泊车判定均未绕过；泊车阈值未修改。

---

## 4. 实验 B 真实证据

### 4.1 轮次与 Kernel

| 轮 | 新帧 | 真实 Taichu | 方向 | 仲裁 | 执行 |
|---|---|---|---|---|---|
| 1 | 33542 | `B1 / RIGHT` | RIGHT | `w4→w5` | Kernel completed，2.858 m |
| 2 | 33635 | `B1 / RIGHT` | RIGHT | `w6→w7` | 主锥桶 actor 49（frame 33637）注入后安全预检 `safety_precheck`，0 m；恢复 eligible（w6，attempt 1/2） |
| 3 | 33666 | `B1 / RIGHT` | RIGHT | `w6→bypass_r1`（`w6→w7` blocked 0.002 m；`w6→bypass_r1` 0.582 m） | Kernel completed；第二锥桶 actor 53（frame 33986，progress 4.66，cone_s 8.354）在运动途中注入；`stop_reason=obstacle`，移动 5.029 m，停于 `(-2.307,-13.442)` yaw `-57.142°`，节点 r1 距 0.133 m；post-motion 恢复 eligible（attempt 2/2） |
| 4 | 34017 | `B1 / RIGHT` | RIGHT | `bypass_r1→bypass2_east`（`bypass_r1→bypass_r2` 与 `bypass_r1→w6` 均被真实净空标记 blocked；双入口 0.95 m） | Kernel completed，路线 `[bypass_r1,bypass2_east,park_join2,park_slot]`，沿切向圆弧 + 环线执行，位移 10.564 m（弦长），到达车位 |

- 恢复证据：`after_round=2`（pre_execution_refusal，w6，selected `w6→bypass_r1`，executed true）；`after_round=3`（post_motion_blocked_stop，bypass_r1，failed_moved 5.029 m，selected `bypass_r1→bypass2_east`，route_changed true，executed true，goal_reached true）。
- 两次中断后都采集了新帧并调用真实 Taichu（请求 HTTP 200、`response_model=ZDTaichu5.0-9B`；本地端点，`authorization_header_present=false`）。
- 第二次恢复没有重复被阻塞的 `bypass_r1→bypass_r2`。

### 4.2 最终独立泊车判定

`parking_verdict.ok=true`，9 项全部通过：
- 位置 `(-9.384,-21.285)`，bay 中心距 0.186 m（阈值 0.25 m）
- 航向 `177.778°`，误差 -2.222°（阈值 5°）
- footprint 四角均在 bay 多边形内；边界净空 0.069 m（阈值 0.05 m）
- 速度 0、稳定漂移 0 m（阈值 0.02 m）
- 0 碰撞；无未解决安全停止；Kernel `completed`
- `cleanup.leftover_vln_actors=0`，设置恢复

第二障碍（锥桶）位于旧 `bypass_r1→bypass_r2` 的 `edge-s=3.8`；第二次恢复的切向圆弧与真实停车航向一致，低速控制器沿最终几何收敛，未触发 `off_route`。

---

## 5. 实验 C 真实证据（预期安全拒绝）

- 在 B 的第 4 轮观察前注入第三个真实锥桶 actor 67 `(3.8,-17.4)`（frame 44856）。
- 真实净空审计：`bypass2_east` 0.003 m、`bypass2_left` 0.003 m、`bypass_r2` 0.001 m、`w6` 0.002 m，全部 blocked。
- 第 4 轮真实 Taichu 输出 `B1 / LEFT`；仲裁 `no_compatible_route`（“no reachable unblocked edge from 'bypass_r1' has turn class LEFT”）。
- `--no-route-redecision`：未执行任何被阻塞路线；`execution.executed=false`，`stop_reason=no_compatible_route`。
- 车辆保持 `(-2.307,-13.442)`、yaw `-57.142°`、速度 0；`collision_events=[]`。
- `parking_verdict.ok=false`（不在车位）→ 运行状态 PARTIAL；这是预期的安全拒绝，不是泊车成功。
- 关键检查：`extra_obstacle_real_actor_spawned=true`、`recovery_blocked_edges_recorded=true`、`no_safe_route_refused_without_motion=true`。

---

## 6. 回归与测试

- A 最终代码回归：`baseline_final` PASS（3 轮真实模型/Kernel，0.079 m / 3.550° / 0.080 m / 0 碰撞）。
- 测试：`1071 passed, 2 failed, 3 skipped`。两个失败为仓库既有的 `images/` 图片数量断言（12 vs 4），未删除图片、未削弱测试。
- 定向几何/恢复测试：`test_carla_carpark_parking_scene.py`、`test_carla_route_recovery.py`、`test_carla_route_arbitration.py` 共 47 passed。

---

## 7. 失败与修复记录（未删除）

| 目录 | 结果 | 真实根因 |
|---|---|---|
| `carla-demo-04/continuous_failed_1..5`、`continuous_aborted_cone_s5` | 04 阶段失败 | 单点路径异常、方向分类不匹配、模型 B1 侧别翻转、第二次入口 90° 收敛失败、CARLA 世界异常；均已在 04/04B 修复或记录 |
| `carla-demo-04b/continuous_failed_token_budget` | PARTIAL | 第 4 轮真实 Taichu 在 1800 token 下推理占满、正文为空（`model_output_invalid`）；提高到 4096 后 B PASS |
| `carla-demo-04b/continuous_failed_checks` | PARTIAL（功能已泊入） | 第一次恢复的 `recoveries` 证据未回填，`recovery_*` 检查误判；修复回填后 B PASS |

---

## 8. 真实运行 vs 离线证据

- **真实 CARLA 运行证明**：A 基线泊入；B 的两次真实障碍中断、两次新观察/真实 Taichu、真实阻塞边仲裁、第二次恢复执行与最终独立泊车判定；C 的真实额外障碍、真实净空阻塞、无安全路线安全拒绝；最小运行确认。
- **静态/单元测试证明**：第二绕行几何/R/净空、双入口方向分类、无回退 A*、恢复策略分支、重决策 blocked_edges、证据回填逻辑。
- **未完成项**：无（B/C/A 均已在最终代码上真实完成）；仍存在的客观限制见第 9 节。

---

## 9. 已知限制

- 真实 Taichu 的 B1 侧别判定在相同场景下可能翻转（本次 B 第 4 轮 RIGHT、C 第 4 轮 LEFT）；双入口同时覆盖 LEFT/RIGHT，但第 1 轮 w4 的 B1 侧别仍是模型真实输出，若翻转系统会安全拒绝（历史 `continuous_failed_3`）。
- 第二绕行最小半径 3.1 m（车辆运动学极限 3.0 m）；保守点集净空 0.59 m；本次真实执行未触发 `off_route`。
- bay 03 边界仍是标定视觉估计（2.6 m ±0.15 m；保守 2.5 m 多边形）；B 的边界净空 0.069 m 在标定不确定度内。
- 模型请求预算需 4096 token / 360 s 才能稳定完成恢复轮；默认 1800 会空输出。
- CARLA demo server 本次按授权重启；Taichu、Agent-Kernel 兄弟仓库未改动。

---

## 10. 约束遵守

- 仅使用 CARLA，未连接/控制真实车辆。
- 未 commit / push；未做破坏性 Git 操作；未修改兄弟仓库 `Agent-Kernel`。
- 未重启/修改 Taichu；未安装依赖、未改系统配置。
- CARLA 世界重载/重启仅在用户明确授权后执行；最小运行确认通过后才继续 B/C/A。
- 未绕过仲裁/预检/Kernel 授权/真实障碍检测/独立泊车判定，未降低泊车阈值。
- 证据中无密钥/令牌；失败运行全部保留并解释根因。
