# M1-VLN-CARLA-DEMO-02-RESULT — 真实 Taichu + Agent-Kernel 端到端自主泊车

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：PASS**
- 证据目录：`docs/evidence/carla-demo-02/`
- 演示视频：`docs/evidence/carla-demo-02/vln_avp_parking_demo_02.mp4`
  - 320×180，5 fps，96.4 s，482 帧，1.31 MB，MPEG-4 Part 2（`mpeg4`）
  - 画面来自 **Kernel 执行期间真实 CARLA 机载相机**（`run6_video/round_0X/onboard/`）：
    run6 使用 432 个机载帧（16+20+396）+ 50 张证据卡 = 482 帧；机载目录共 434 个 PNG（2 个在录制关闭竞态中到达）
    标题卡、每轮 Taichu 观察卡、最终照片卡为真实证据的叠加，不是行驶帧
- 未 commit / push；`Agent-Kernel/` 快照、兄弟仓库、C++ Kernel Host 与既有用户修改均未改动。

---

## 1. 任务结果

**PASS。** 以 run4、run5、run6 三次独立真实运行作为验收证据：

| 项目 | run4 | run5 | run6 |
|---|---|---|---|
| 真实 Taichu 轮数 | 3/3 HTTP 200 | 3/3 HTTP 200 | 3/3 HTTP 200 |
| Kernel `parking.move` completed | 3/3 | 3/3 | 3/3 |
| 车辆总位移 | 16.345 m | 16.345 m | 16.345 m |
| 最终距 bay 03 中心 | 0.079 m | 0.079 m | 0.079 m |
| 最终航向误差 | 3.55° | 3.55° | 3.55° |
| 车位边界最小净空 | 0.08 m | 0.08 m | 0.08 m |
| 最终速度 / 稳定漂移 | 0 / 0 m | 0 / 0 m | 0 / 0 m |
| 碰撞 | 0 | 0 | 0 |
| 独立泊车判定 | `ok=true` | `ok=true` | `ok=true` |
| 总裁决 | **PASS** | **PASS** | **PASS** |

run1–run3 是修复过程中的真实开发运行，均如实保留为 `PARTIAL`；它们各自暴露了一个已修复的问题（§7）。
三次验收运行使用不同 run_id、不同 Taichu `server_response_id`、不同观察帧与不同 SHA；
控制结果相同是因为停车段是确定性的低速底层控制，不是回放或硬编码方向。

独立最终判定示例（run6，`result.json → parking_verdict`）：

```json
{"ok": true, "reasons": [],
 "measurements": {"x": -9.484, "y": -21.217, "yaw_deg": -176.45,
  "distance_to_bay_center_m": 0.079, "heading_error_deg": 3.55,
  "boundary_clearance_m": 0.08, "speed_mps": 0.0,
  "stable_position_drift_m": 0.0, "collision_count": 0,
  "safety_stop_reason": "success", "kernel_execution_status": "completed"}}
```

`result.json → checks` 的全部 37 项均为 `true`，包括
`parking_verdict_confirmed`、`parking_no_collision`、`parking_stable_stop`、
`goal_reached`、`kernel_host_executed_every_moving_segment`、`kernel_bridge_authorized_every_execution`、
`settings_restored`、`cleanup_no_leftovers`。

---

## 2. 实际修改文件与解决的问题

| 文件 | 修改 | 解决的问题 |
|---|---|---|
| `src/vln/carla/underground_carpark_parking.py` | 新增 `park_entry (-4.0,-17.74)`；删除不可行的 `goal→park_slot`；新增 R=3.56 m 前进入位弧 + 1.94 m 直线；泊车场景移除 `w8→w9`、`w9→goal` 两个死端边 | 旧弦需要 63.36° 转角（>45°），不可执行；保留 `w8→w9` 会与 `w8→park_entry` 形成相差 0.19° 的同向 RIGHT 边，仲裁正确拒绝为歧义 |
| `src/vln/carla/parking_control.py` | 默认前馈增益 0.2→0.0；新增 `parking_track_command`（路径曲率前馈 + 有符号横向误差 + 航向阻尼）；新增增益常量 | 07B 记录显示 0.2 前馈把 R=3.5 弧切成 R≈3.0，车辆内切撞向立柱；Pure Pursuit 单独存在稳定内偏，新律显式纠偏 |
| `src/vln/carla/parking_geometry.py` | `path_curvature_at_s` 在路径起点/短后向窗口时改用前向窗口 | 起点曲率被算成 0，第一步不转向；这是停车弧跟踪失败的隐藏原因 |
| `src/vln/carla/parking_verdict.py`（新增） | 独立 bay-03 判定：目标身份、位置、航向、四角是否在多边形内、边界净空、速度、稳定漂移、碰撞、未解决安全停止、Kernel 完成状态 | 模型/Kernel 的“成功”不能替代车辆真实入位；判定与执行状态解耦 |
| `src/vln/carla/round_linkage.py` | 新增 `TaskStatus.PARKING_NOT_CONFIRMED` | 泊车未通过时不会被普通 `goal_reached` 掩盖 |
| `src/vln/carla/kernel_bridge.py` | Host 响应只返回验证所需车辆摘要；完整 records/alignment 保留在事务 JSONL | 泊车段完整结果约 1.26 MB，超过 1 MB 桥接上限，Host 报 `capability-invocation-failed`；run3 因此被正确判为未完成 |
| `src/vln/carla/__init__.py` | 导出新判定与控制函数 | 统一包接口 |
| `scripts/carla_vln_navigate.py` | 新增泊车执行分派、低速跟踪、1.0 m 泊车停止距离、最终倒车回正 + 前进到位、碰撞传感器、稳定停止采样、严格判定与状态、低分辨率录像参数 | DEMO-01 最后一段停止距离与目标几何冲突；末端航向/横向残差无法只靠前进弧消除；视频分辨率过高 |
| `scripts/carla_parking_nav.py` | `safety_check` / `forward_safety_verdict` 增加可选 `stop_distance_m` | 泊车终点前保险杠距西墙 2.6 m，而行驶停止阈值为 3.0 m+速度，必然提前停住；只对泊车段使用 1.0 m，前/后向射线、地面探针、碰撞传感器与 0.2 m 物理净空均保留 |
| `scripts/carla_parking_dock.py` | 标定运行改用新跟踪律与 1.0 m 停止距离 | 便于在不调用模型的情况下验证弧线 |
| `scripts/make_demo02_video.py`（新增） | 320×180 / 5 fps 视频合成 | DEMO-01 高分辨率合成慢；本视频合成约 13 s |
| `tests/vln/test_carla_carpark_parking_scene.py`、`test_carla_parking_control.py`、`test_carla_parking_verdict.py`（新增） | 新路线、起点曲率、横向纠偏、独立判定用例 | 覆盖本次修复根因 |
| `docs/evidence/carla-demo-02/**` | 6 次真实运行、标定、俯视探测、视频与照片 | 可复现证据 |

未修改：`pyproject.toml`、`runtime_host/*`、`src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py` 等既有工作区修改；
未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`；未重建 C++ Kernel Host。

---

## 3. DEMO-01 失败根因、复现与修复

### 3.1 已确认并复现的根因

1. **最终边几何不可行。** 07A 实测/几何检查：DEMO-01 的 `goal→park_slot` 弦需要
   **63.356°** 前轮转角，超过车辆 45° 上限（`docs/evidence/carla-07a/geometry_probe.json → candidate_paths.current_full`）。
2. **前进入位弧内切。** 07B 真实运行记录（`docs/evidence/carla-07b/.../result.json`）显示：
   规划 R=3.5 m，实际车辆在 steer 0.69–0.85 时走出的半径约 5–6 m；同时 0.2 的额外前馈在弧首把
   转向推到饱和，车辆整体向立柱内切约 0.5 m，最终因 `collision` 或 `clearance_margin` 停在
   距车位 3.0–3.5 m 处。DEMO-01 run5 第 3 轮在距 `park_slot` 5.674 m 处失败，属于同一类
   “路线/控制/目标到达条件不一致”。
3. **行驶停止距离与泊车终点冲突。** `forward_stop_threshold = 3.0 + speed`；规划最终位姿的前保险杠
   距西墙仅 2.6 m，因此任何前进式泊车都会在最后 0.4–0.7 m 被安全门提前拦停。DEMO-01/07B 的
   “距车位仍有明显距离却结束”直接由这一条造成。
4. **末端航向/横向残差。** 真实低速转向存在响应滞后；前进入位弧到车位时仍有约 6–12° 航向误差和
   0.2–0.4 m 横向偏差，单纯前进直线无法在 1.9 m 内收敛。
5. **Kernel 边界：** 07B 早期出现 `AttributeError: speed_cap_mps`；本次 run3 暴露了新的真实边界：
   完整泊车结果 1.26 MB 超过桥接 1 MB 上限，Host 拒绝已完成执行（§7）。

### 3.2 未复现的 DEMO-01 现象

- DEMO-01 的 **运动相机 RenderThread 崩溃** 未复现。本次在所有 6 次真实运行中使用
  **320×180、5 fps** 机载相机；run4–run6 每次稳定产生 432 个被视频采用的机载帧
  （机载目录 434 个 PNG），无 RenderThread 崩溃。
  这不证明高分辨率运动相机已修复；只证明本次选择的低分辨率演示配置稳定。
- DEMO-01 的入口/坡道缺失仍然存在；本次起点仍是 B1 层 `w4`，不是驶入停车场。

### 3.3 修复后的行为

- 路线：`w4→w5→w6→w7→w8→park_entry→park_slot`，A* 唯一，模型第 3 轮在 `w8` 选择
  `w8→park_entry`（RIGHT），执行目标 `park_slot`；不存在绕过仲裁或强制执行不一致方向。
- 泊车段：`w8→park_entry` 直线 + R=3.56 m 右转弧（最大 40.1°）+ 西向直线；
  在车位附近若航向仍超 3°，进入同一 Kernel 调用内的短倒车回正 + 前进到位，
  两段都保留前后向射线/地面/0.2 m 实测障碍净空/碰撞传感器。
- 独立判定：只依据 CARLA 后状态；run3 证明即使车辆几何已满足，Kernel 状态失败仍判未完成。

---

## 4. 真实运行命令、地图、起终点与配置

### 4.1 命令（run6；run4/run5 仅输出/录像目录不同）

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_vln_navigate.py \
  --scenario carpark_parking \
  --output-dir docs/evidence/carla-demo-02/run6 \
  --task-label M1-VLN-CARLA-DEMO-02 --run-prefix carla-demo-02 \
  --targets B1,B1,B1,B1 --round-fovs 100,70,70,100 \
  --rounds 5 --segment-nodes 2 \
  --max-segment-sim-seconds 100 --max-parking-sim-seconds 120 --max-parking-steps 1800 \
  --parking-speed-cap 0.35 \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --video-dir docs/evidence/carla-demo-02/run6_video \
  --video-width 320 --video-height 180 --video-fps 5 \
  --final-photo-dir docs/evidence/carla-demo-02/run6_final_photo \
  --timeout 240

# 320x180/5 fps 视频合成（约 13 s）
python scripts/make_demo02_video.py --run 6
```

### 4.2 环境与几何

| 项目 | 值 |
|---|---|
| CARLA | 0.10.0，Medium，`127.0.0.1:2000`，`Carla/Maps/UndergroundCarPark`（B1） |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，模型 `ZDTaichu5.0-9B`（未启动/停止/重配） |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（未替换/未重建） |
| 车辆 | `vehicle.dodge.charger`；footprint 5.006×1.88 m，轴距 3.0 m |
| 起点 | `w4 (-7.6,-7.6)`，派生航向 -17.526° |
| 路线 | `w4→w5→w6→w7→w8→park_entry→park_slot`，19.03 m |
| 泊车控制瞄准 | `park_slot (-9.5,-21.3)`，航向 π（朝西，nose-in） |
| Bay 03 判定中心/多边形 | `(-9.5,-21.14)`；`(-4,-19.89),(-14.4,-19.89),(-14.4,-22.39),(-4,-22.39)`（07C 校准、保守 2.5 m 宽） |
| 判定容差（验收前固定） | 位置 0.25 m；航向 5°；边界净空 0.05 m（画线，不是物理障碍）；速度 0.05 m/s；稳定漂移 0.02 m |
| 控制瞄准说明 | 瞄准点比 bay 中心南 0.16 m：实测跟踪在弧末偏南约 0.25 m，回正段再北移约 0.5 m；判定仍以 bay 中心与上述固定容差为准，未放宽 |

**安全参数的边界说明：** 泊车段把前/后向射线的停止距离覆盖为 **1.0 m**，
因为规划终点前保险杠距西墙 2.6 m；行驶段的 3.0 m+速度阈值保持原样。
泊车段同时保留：地面探针、07A 实测静态障碍点的 **0.2 m** footprint 净空、
`carla` 碰撞传感器、0.35 m/s 速度上限；没有关闭或绕过任何安全机制。

---

## 5. Taichu / Kernel / 车辆状态证据关联（run6）

| 轮 | Taichu `server_response_id` | 观察 frame / SHA256 前缀 | 真实模型输出（摘要） | 仲裁边 | Kernel | 实际位移 | 后状态 |
|---|---|---|---:|---|---|---:|---|
| 1 | `chatcmpl-2055643af863441393d74b80` | 5868534 / `d2c48632d324` | `B1 / RIGHT / RIGHT` | `w4→w5` | completed | 2.858 m | `(-5.597,-9.639)` yaw -42.96° |
| 2 | `chatcmpl-5906c5d624d6403aa5ca9601` | 5868627 / `e336f62a8f88` | `B1 / RIGHT / RIGHT` | `w6→w7` | completed | 4.118 m | `(-4.169,-13.501)` yaw -72.41° |
| 3 | `chatcmpl-224a8306f1fd4af7bad6614c` | 5868735 / `109a21b37b7c` | `B1 / RIGHT / RIGHT` | `w8→park_entry` | completed | 9.370 m | `(-9.484,-21.217)` yaw -176.45° |

- 每轮观察图：`run6/round_0X_frame_*.png`（1280×720，真实送入 Taichu）；三轮 SHA/frame 均不同，
  `result.json → checks` 的 `all_rounds_distinct_observations`、`all_rounds_new_image`、
  `model_requests_carry_the_frame` 均为 true。
- 上一轮 post_state 与本轮 pre_state 逐轮一致（`all_rounds_link_previous_post_state=true`）。
- 第 3 轮模型原始输出（完整文本见 `run6/result.json`）：

```text
Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: The "B1" sign is clearly visible on the concrete pillar to the right of the current driving lane.
```

- 第 3 轮仲裁候选：`w7` 为 BEHIND；`w8→park_entry` 为 RIGHT（-19.27° 相对），唯一匹配；
  执行路线 `[w8, park_entry, park_slot]`，Kernel intent 目标 `park_slot`、target heading π。
- 完整控制记录、路线、安全检测、alignment 两阶段记录在
  `run6/kernel_bridge_transactions.jsonl`（事务保留完整车辆结果）；
  Host 收到的响应是精简摘要（§2），因此不再触发 1 MB 上限。

---

## 6. 最终车位几何与停车结果

run6 最终状态（run4/5 数值相同）：

```text
x=-9.484  y=-21.217  z=5.786  yaw=-176.450°  speed=0.000 m/s
距 bay 中心 (-9.5,-21.14): 0.079 m
距控制瞄准 (-9.5,-21.3):  0.085 m
航向误差 (目标 π):         3.55°
四角: (-11.924,-22.310), (-12.040,-20.434), (-7.044,-20.124), (-6.928,-22.000)
四角均在 polygon 内；最小边界净空 0.08 m（>0.05 m）
20 tick 稳定：max_speed=0.000, position_drift=0.000
collision_count=0；Kernel execution_status=completed；safety_stop_reason=success
```

`run6_final_photo/final_parking_5870352.png` 为真实 CARLA 静态后照片
（SHA256 `7fba3cab38e393892e340233e80c0d226e0e2112edb1dceffb3dab7ccb16adb7`，frame 5870352）。
独立判定 `parking_verdict.ok=true`；`checks` 中
`target_identity / position_inside_tolerance / heading_aligned / footprint_inside_bay /
stopped / stop_stable / no_collision / no_unresolved_safety_stop /
kernel_execution_completed` 全部为 true。

---

## 7. 实际运行次数、成功次数与失败原因

| run | run_id | 裁决 | 最终几何/原因 |
|---|---|---|---|
| 1 | `carla-demo-02-carpark_parking-20261027T030822Z` | PARTIAL | 对齐段倒车未动：前进后重刹状态，`reverse=True, throttle=0.22` 无法换挡；车停在 `(-9.307,-21.350)`，12.07°，边界越线 |
| 2 | `...T031522Z` | PARTIAL | 回正后前进段被 400 步上限截断，停在 `(-9.109,-21.196)`，距中心 0.395 m；航向/边界已通过 |
| 3 | `...T031850Z` | PARTIAL | 车辆几何已通过（0.079 m / 3.55° / 边界 0.08 m），但完整泊车响应 1.26 MB 超过 1 MB 桥接上限，Host `capability-invocation-failed`；独立判定正确拒绝 `kernel_execution_completed` |
| 4 | `...T032333Z` | **PASS** | 0.079 m / 3.55° / 0.08 m / 0 碰撞 |
| 5 | `...T032636Z` | **PASS** | 0.079 m / 3.55° / 0.08 m / 0 碰撞 |
| 6 | `...T032921Z` | **PASS** | 0.079 m / 3.55° / 0.08 m / 0 碰撞 |

- **验收运行：run4–run6 连续 3/3 PASS。**
- run1–run3 的真实失败日志、录像、结果与 Kernel 事务均保留，未删除或筛选。
- run3 特别用于证明“Kernel invocation 正常结束/车辆几何看似到位”不会被直接当作成功；
  修复桥接响应大小后才得到 PASS。

---

## 8. 定向测试与回归测试

| 测试 | 结果 |
|---|---|
| 停车场景/控制/几何/判定 | 45 passed（含新增起点曲率、横向纠偏、独立判定用例） |
| 停车 + 仲裁 + 控制 + 轮次联动 + Kernel bridge | 125 passed |
| Kernel bridge | 10 passed |
| 完整 `tests/vln` | **1061 passed, 2 failed, 3 skipped** |
| `tests/integration` | **68 passed, 162 skipped, 0 failed** |

2 个失败是 DEMO-01 已记录的既有图片数量断言：
`images/` 目录实际 12 张、测试期望 4 张（`test_image_input.py`、`test_server_client.py`）；
与本次泊车修改无关，未通过放宽测试掩盖。

新增/更新的定向测试覆盖：
- 路径起点曲率不为 0（否则第一步不转向）；
- `parking_track_command` 对负/正横向误差的纠正方向；
- 新路线 `w4→…→w8→park_entry→park_slot` 的 A*、唯一 RIGHT 仲裁、弧长/净空；
- 独立判定的位置/航向/边界/速度/漂移/碰撞/安全停止/Kernel 状态逐项失败；
- 航向 ±π 回绕、四角跨界、5° 内通过、6° 拒绝。

---

## 9. 尚未解决的缺陷与环境限制

1. **Bay 边界是视觉标定估计**（07C：2.6 m ±0.15 m；保守 2.5 m），CARLA 没有语义停车边界 API。
   最终 0.08 m 净空是对保守多边形的真实几何结果，但仍处于标定不确定度内。
2. **控制瞄准点偏南 0.16 m** 是对实测跟踪偏差与回正北移的补偿；车辆不是几何中心对称入位，
   北/南净空不对称（北约 0.23 m，南约 0.08 m）。判定容差未改变。
3. **最终对齐是确定性低速底层动作**（倒车回正 + 前进到位），不是模型逐步决策；
   但它是仲裁路线 `park_entry→park_slot` 内的执行细节，高层的路线决策仍由真实 Taichu 完成。
4. **仅前进入位（nose-in，朝西）**；未实现倒车入库；未实现入口/坡道；起点仍为 B1 `w4`。
5. 未安装或使用 Autoware/ROS 2；本次没有把 `autoware.follow_trajectory` mock 用于车辆控制。
6. 视频为 320×180 / 5 fps（按任务要求降到最低）；模型观察图仍为 1280×720。
   高分辨率运动相机在 DEMO-01 的 RenderThread 崩溃未被本次重新验证。
7. Kernel Host 的 1 MB 响应上限通过“Host 摘要 + 事务完整证据”解决；若未来在 Host 响应中
   增加大字段，仍会再次触发。C++ Host 未重建。
8. 控制台仍有 CARLA `ERROR: failed to destroy actor ... std::exception`（传感器/actor 异步销毁竞态）；
   每次运行 `cleanup_no_leftovers=true`、实际世界 `leftover vln=[]`，没有遗留 actor。
9. 这是 **CARLA 仿真演示**，不是生产安全认证；未连接或控制真实车辆。

---

## 10. Git HEAD、工作区状态与修改边界

- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（`main`）；未 commit、未 push。
- 既有未提交修改（本次未触碰）：`pyproject.toml`、`runtime_host/CMakeLists.txt`、
  `runtime_host/README.md`、`runtime_host/kernel_host.cpp`、`src/vln/stm.py`、
  `src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py`。
- 本次新增/修改位于未跟踪的 `src/vln/carla/`、`scripts/`、`tests/vln/test_carla_*`、
  `docs/evidence/carla-demo-02/` 以及本报告；未清理、重置或提交其他任务的证据。
- `Agent-Kernel/` 快照与 `/home/gaosong/Agentic_Program/Agent-Kernel` 兄弟仓库均未修改。
- 运行后 CARLA 设置已恢复（`synchronous_mode=false`，`fixed_delta_seconds=null`），
  地图仍为 `Carla/Maps/UndergroundCarPark`，无 `vln_` 遗留 actor/vehicle；
  Taichu 服务保持运行；未启动/停止/重配 Taichu 或 Kernel Host。

---

## 附：证据路径速查

```text
docs/evidence/carla-demo-02/
  vln_avp_parking_demo_02.mp4            320x180/5fps 真实机载演示视频
  vln_avp_parking_demo_02.json           视频元数据
  run4/ run5/ run6/                     三次 PASS 的 result.json + Taichu 观察帧 + Kernel 事务
  run4_video/ run5_video/ run6_video/   每轮真实机载 320x180 帧（run4–6 各 432 个被视频采用，目录 434 PNG）
  run6_final_photo/                     真实静态最终照片
  run1/ run2/ run3/                     三次 PARTIAL 的完整失败证据
  run*_console.log                      运行控制台日志
  alignment-calibration*.json           对齐段单独真实标定
  arc-calibration-*/                    07C 弧线标定开发证据
  bay03_boundary_heading180.json        07C 多边形 + 朝西航向的派生副本
  probe/                                俯视/几何探测静帧
```
