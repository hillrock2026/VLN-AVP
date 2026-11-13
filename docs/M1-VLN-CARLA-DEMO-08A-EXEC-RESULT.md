# M1-VLN-CARLA-DEMO-08A-EXEC — 障碍后重新规划与目标车位泊车

- 执行日期：2026-10-28
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614`，分支 `main`
- **最终分类：`PARKING_SUCCESS`**
- 主证据：`docs/evidence/carla-demo-08a/two_stops/`（两次真实障碍中断 + 两次新观测/真实 Taichu + 最终 bay03 泊入）
- 附加证据：`docs/evidence/carla-demo-08a/recovery/`（单障碍、单次恢复、3 轮泊入）
- 未 commit / push；未重启 CARLA/Taichu；未修改兄弟仓库 `Agent-Kernel`；未改任何安全/泊车阈值。

---

## 1. 场景与预检

| 项目 | 值 |
|---|---|
| 地图 / 车辆 | `UndergroundCarPark` / Dodge Charger，footprint 5.006×1.88 m，轴距 3.0 m |
| 起点 / 目标 | `w4 (-7.6,-7.6)`，初始航向 `-17.526°`；目标 `park_slot`（bay03，中心 `(-9.5,-21.14)`，航向 180°） |
| 路线 | 正常：`w4→w5→w6→w7→w8→park_entry→park_slot`；旁路：`w6→bypass_r1→bypass_r2→park_join→park_slot` / `bypass_r1→bypass2_east→park_join2→park_slot` |
| 主障碍 | 真实 `static.prop.trafficcone01`，actor **205**，`(-4.0,-15.6,5.9)`，yaw 0，frame **6106667**；封住 `w6→w7` |
| 第二障碍 | 真实锥桶，actor **207**，`(-1.928,-17.069,5.9)`，yaw `-104.742°`，frame **6107016**；位于 `bypass_r1→bypass_r2` 的 edge-s=3.8 m，车辆绕行途中注入 |
| 服务 | CARLA 0.10.0 `127.0.0.1:2000`；Taichu `127.0.0.1:8100` `ZDTaichu5.0-9B`；Kernel Host `m1-vln-carla-02-build/kernel_host`；均未重启 |
| 恢复 | `--recover-after-safety-stop --max-recovery-attempts 2`；恢复段使用真实新帧与新请求 |

预检选择了 DEMO-03/04B 已验证的 bay03 东侧绕行，而不是 DEMO-07B 已判定 `SAFE_REJECTION` 的 bay11；没有假定 bay11 可绕行。

---

## 2. 逐轮真实闭环

| 轮 | 新帧 | 真实 Taichu | 响应 ID / HTTP | 仲裁边 | Kernel / 结果 |
|---|---|---|---|---|---|
| 1 | 6106572 | `B1 / RIGHT / RIGHT` | `chatcmpl-b211576548304ee888939a2b` / 200 | `w4→w5` | completed，2.858 m |
| 2 | 6106665 | `B1 / RIGHT / RIGHT` | `chatcmpl-8c52fdd9127b45858cfd7162` / 200 | `w6→w7` | **safety_precheck**，0 m；主锥桶已注入；恢复 eligible |
| 3 | 6106696 | `B1 / RIGHT / RIGHT` | `chatcmpl-7151a1676d114d0f81df685c` / 200 | `w6→bypass_r1` | completed，5.029 m；第二锥桶在运动中触发 `stop_reason=obstacle`，停在 `bypass_r1` |
| 4 | 6107047 | `B1 / RIGHT / RIGHT` | `chatcmpl-d1482e63142849fd8ae7b519` / 200 | `bypass_r1→bypass2_east` | completed，10.561 m，到达 `park_slot` |

- 轮 2 的模型帧在障碍注入前；轮 3 是障碍出现后的**新帧**，真实模型输出 RIGHT，系统基于新观测选择 `w6→bypass_r1`。
- 轮 3 执行 5.029 m 后第二锥桶出现，Kernel 安全停止；轮 4 再次获取**运动后的新帧**（与轮 3 帧 hash 不同），真实模型再次输出 RIGHT。
- 轮 4 真实净空审计：`bypass_r1→bypass_r2` **0.001 m blocked**、`bypass_r1→w6` **0.002 m blocked**、`bypass_r1→bypass2_east` **0.485 m unblocked**；仲裁选择 `bypass_r1→bypass2_east`，路线 `[bypass_r1,bypass2_east,park_join2,park_slot]`。
- 模型方向没有被硬编码；旁路选择由“真实模型方向 + 真实净空审计 + 现有 A*/仲裁”共同决定。

关键检查均为 true：`obstacle_injection_real_actor`、`mid_obstacle_real_actor_spawned`、`mid_obstacle_was_ahead_of_the_moving_vehicle`、`recovery_used_new_frame`、`second_recovery_followed_real_motion`、`second_recovery_used_a_new_route`、`recovery_route_changed`、`recovery_executed`、`recovery_reached_goal`、`recovery_selected_edge_unblocked`、`goal_reached`、`parking_verdict_confirmed`、`parking_no_collision`、`parking_stable_stop`、`settings_restored`、`cleanup_no_leftovers`。

---

## 3. 最终独立泊车判定

| 项目 | 值 |
|---|---|
| 终态 | `(-9.383,-21.282)`，yaw `177.774°`，speed 0 |
| 距 bay 中心 | **0.184 m**（阈值 0.25 m） |
| 航向误差 | **-2.226°**（阈值 5°） |
| 车体在 bay03 多边形内 | true；最小边界净空 **0.071 m**（阈值 0.05 m） |
| 稳定停止 | 20 采样，max_speed 0，漂移 0 m |
| 碰撞 | **0 事件** |
| 未解决安全停止 | 无；`safety_stop_reason=success` |
| Kernel | `completed` |
| `parking_verdict.ok` | **true**，9/9 通过 |

最终照片：`docs/evidence/carla-demo-08a/two_stops_final_photo/final_parking_6109713.png`。

---

## 4. 分阶段延迟

主运行 `two_stops`，单位秒。原始逐轮账本：`docs/evidence/carla-demo-08a/two_stops/latency_ledger.jsonl`；完整字段在 `result.json → latency`。

| 轮 | 观测 | 模型 wall | 服务器 generation | HTTP/客户端开销 | 仲裁/安全检查 | Kernel 执行 | 单轮 wall | 停车→下一步执行 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 1.512 | 38.474 | 38.330 | 0.144 | 0.000 | 0.588 | 40.593 | — |
| 2 | 1.447 | 43.232 | 43.060 | 0.172 | 0.000 | 0.055 | 44.759 | 44.703 |
| 3 | 1.527 | 31.182 | 31.020 | 0.162 | 0.136 | 2.574 | 35.439 | 32.865 |
| 4 | 1.677 | 55.583 | 55.450 | 0.133 | 0.505 | 20.071 | 77.855 | 57.784 |

- 任务总 wall：**200.928 s**；模型总 wall：**168.471 s（83.8%）**；执行总 wall：**23.288 s**。
- `stop_to_execution_s` 是上一段停止（或上一轮执行结束）到本轮已授权执行开始的时间，包含新帧、真实模型、仲裁与安全审计；轮 4 为 **57.784 s**，其中模型 55.583 s。
- Kernel `transport_seconds`：轮 1 0.580、轮 3 2.558、轮 4 19.998；它是整个 Kernel 请求→响应时长，**无法**在现有接口中拆分为“授权”和“CARLA 行驶”两段。
- 未分别测量：Taichu GPU kernel 时间（`generation_time` 是服务端生成时长，不是 GPU profile）；CARLA 渲染在 `observation_s` 内的占比；Kernel 授权与动作执行的内部拆分。上述已在 `result.json → latency.not_separately_measured` 标记为未知。

单障碍附加运行 `recovery/` 同样 PASS：3 轮真实模型、round 2 安全预检停止、round 3 新帧选择 `w6→bypass_r1` 并 12.228 m 直达泊入；任务总 wall 151.178 s，模型总 wall 128.145 s，执行总 wall 15.937 s。它的绕行与最终泊车在同一授权段内完成，因此不作为“绕行后再次停车观测”的主证据。

---

## 5. 修改与测试

| 文件 | 改动 |
|---|---|
| `scripts/carla_vln_navigate.py` | 仅增加时序字段：每轮 `timing`（观测/模型/仲裁/执行/总 wall/stop-to-execution）、`execution["timing"]`、顶层 `result["latency"]`。未改控制、仲裁、安全预检、Kernel 授权、泊车判定或任何阈值 |
| `docs/evidence/carla-demo-08a/**` | 两次真实运行的结果、帧、Kernel 事务、控制台日志、最终照片、逐轮延迟账本 |
| `tests/vln/test_carla_demo07b_route_feasibility.py` | 07B 的负结果回归（本任务未改其结论；bay11 仍不启用绕行） |

定向测试：`96 passed`（route recovery / arbitration / redecision / parking scene / verdict / bay11 entry / 07A / 07B / kernel bridge）。

全量 `tests/vln`：**1090 passed, 2 failed, 3 skipped**。2 个失败仍是仓库既有的 `images/` 数量断言（12 vs 4），与本任务无关，未修复、未删除图片。

---

## 6. 结论与边界

- 本次真实完成了：障碍物真实存在 → 障碍后的新观测 → 真实 Taichu 决策 → 现有仲裁/净空/安全预检 → Kernel 授权执行 → 真实绕行 → 运动中第二个障碍安全停止 → 再次新观测/真实 Taichu → 恢复目标路线 → bay03 实际泊入 → 独立终态判定通过。
- 没有把 Kernel `completed`、模型自述或接近目标当作成功；成功由独立 `parking_verdict` 9/9 项确认。
- 没有降低 `0.2 m` 静态净空、R3.5 控制限幅、0.25 m 位置、5° 航向、碰撞/安全预检或泊车阈值。
- `docs/M1-VLN-CARLA-DEMO-08A-EXEC-RESULT.md` 与本报告中的数值均来自实际 `result.json`、Kernel 事务和真实帧；未用离线仿真替代真实运动。
- 已知限制：模型侧别仍可能在别处翻转（本次 4 轮均 RIGHT）；第二绕行最小半径 3.1 m，接近运动学极限；bay03 边界仍是视觉标定（本次净空 0.071 m）；Taichu 单轮 31–56 s，是当前端到端延迟的主要部分。
- 未控制真实车辆；未重启/修改 Taichu；未修改兄弟仓库 `Agent-Kernel`；未 commit / push。
