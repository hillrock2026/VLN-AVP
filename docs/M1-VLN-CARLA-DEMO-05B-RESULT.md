# M1-VLN-CARLA-DEMO-05B-RESULT — bay 11 入口收敛修复与真实泊入

- 执行日期：2026-10-27
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`，分支 `main`
- **任务裁决**
  - **bay 11 真实泊入：PASS**（真实 Taichu + VLN-AVP + Agent-Kernel + CARLA 闭环；独立泊车判定 9/9 通过；0 碰撞）
  - **A（bay 03，w6 起点）回归：PASS**
  - **B（bay 03，w4 / 显式 30° 初始航向）回归：PASS**
- 证据目录：`docs/evidence/carla-demo-05b/`
- 未 commit / push；未重启 CARLA 或 Taichu；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 1. 起始检查

| 项目 | 结果 |
|---|---|
| Git HEAD / 分支 | `2d88614bff8ccef2897b8178bf30a2835166c8b0` / `main` |
| 工作区 | 既有未提交修改保持不变（`pyproject.toml`、`runtime_host/*`、`src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py`）；场景/脚本/测试/证据为未跟踪文件 |
| CARLA | 0.10.0，`Carla/Maps/UndergroundCarPark`，16 个 map actor，异步模式，正常 tick；起始检查时已健康运行，**未重启** |
| Taichu | `127.0.0.1:8100` `/v1/models` 正常，模型 `ZDTaichu5.0-9B`；**未启动/停止/中断/重配** |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（未替换/未重建） |
| 车辆 | `vehicle.dodge.charger`；footprint 5.006×1.88 m，轴距 3.0 m |
| 场景参数 | 同步控制由 runner 临时接管并在结束后恢复；直行死区 10°，转向上限 150°，节点匹配半径 2.0 m，歧义边界 0.5 m |

---

## 2. 真实 bay 11 泊入结果

- run_id：`carla-demo05b-bay11-carpark_parking-20261027T151734Z`
- 结果：`status=PASS`，`task_status=goal_reached`
- 起点 / 初始航向 / 目标：`w4 (-7.6,-7.6)` / 显式 `30.0°` / `bay11_slot (-9.5,-16.14)`，航向 180°（朝西 nose-in）
- 真实模型轮次：2；Kernel 执行：2；重决策：1 次（第 2 轮）；恢复：0；碰撞：0

| 轮次 | 真实模型方向 | 执行目标 | 停止原因 | 位移 | 路线 |
|---|---|---|---|---|---|
| 1 | RIGHT（B1 在右） | `w7` | success | 4.795 m | `w4→w5→w6→w7→bay11_turn→bay11_slot` |
| 2 | 首判 STRAIGHT（B1 在前方）→ 一次重决策 **RIGHT** | `bay11_slot` | success | 7.196 m | `w7→bay11_turn→bay11_slot` |

第 2 轮的真实过程与 05A-C 完全相同（首判 STRAIGHT、仲裁 `no_compatible_route`、一次重决策改判 RIGHT），区别只在入口几何；本次车辆沿新入口完成 7.196 m 泊车段并成功停止，而不是在 1.515 m 处触发 `off_route`。

### 2.1 最终状态与独立判定

`final_state`：`(-9.485, -16.038)`，`yaw=-176.404°`，`speed=0.0`，稳定停止 20 个采样、位置漂移 0.0 m。

| 判定项 | 值 | 结果 |
|---|---|---|
| `target_identity` | `bay11_slot` / bay `bay11` | true |
| 距 bay 中心 | 0.103 m（容差 0.25 m） | true |
| 航向误差 | 3.596°（容差 5°） | true |
| 车体在 bay 多边形内 | true（北边界净空 0.053 m） | true |
| 停止 / 稳定 | 0.0 m/s / 漂移 0.0 m | true |
| 碰撞 | 0 | true |
| 未解决的安全停止 | 无（`safety_stop_reason=success`） | true |
| Kernel 执行 | `completed` | true |

`parking_verdict.ok=true`，`reasons=[]`，9/9 检查通过。Kernel 的 `completed` 只作为其中一项，不单独视为泊车成功；几何判定独立成立。

### 2.2 真实闭环证据

- 两轮观察帧：`round_01_frame_980712.png`、`round_02_frame_980848.png`
- 静态最终照片：`bay11_final_photo/final_parking_982306.png`（frame 982306，90° FOV，SHA-256 `0a4a91a4716100e5afd8bd869f15362b0ad27040cfda6d4745fdcac30e545899`）
- 低分辨率 onboard 视频帧：`bay11_video/round_01|round_02/onboard/`（320×180、5 fps）
- Kernel 桥授权/执行流水：`bay11/kernel_bridge_transactions.jsonl`
- 控制台：`bay11_console.log`（`execution finished ... moved_m=7.196 stopped=True`）
- 完整结果：`bay11/result.json`

---

## 3. 根因（实际几何与控制）

05A-C 的真实失败数据（`docs/evidence/carla-demo-05a/C_bay11_yaw30/`）：

- 第 1 轮结束后车辆实际停在 `(-4.285, -11.064)`，航向 `-66.269°`，距 w7 0.642 m；
- 旧分支边 `w7→bay11_turn` 的弦/切线方向为 `-126.674°`，与真实到达航向相差 **60.405°**；该边只有 **1.172 m**，随后立即进入 R3.5 弧；
- 泊车控制器在 1.515 m 后于 `(-3.915, -12.533)`、航向 `-74.885°` 触发 `off_route`（横向 >0.6 m 持续 0.8 s）；最大 |steer| 达到 **0.9**（归一化限幅），最大横track 0.71 m；0 碰撞，安全停止；
- 独立判定：位置/航向/多边形/安全停止均失败，未泊入。

几何上，旧 staging 点 `(-4.9,-12.64)` 与实际到达航向不相容：若从 w7 以真实航向 `-66.3°` 起弧、在 1.17 m 内转到 staging 点所需的航向变化约 126.6°，对应圆弧半径约 0.66 m，远低于车辆与控制器可用的 R3.5。控制器只能在 1.17 m 内用接近最大转向去“追”这条线；同时 R3.5 的曲率前馈本身已到 0.9 限幅（40.6°/45°），没有横track修正余量，因此初始 60° 折角无法在 0.6 m 走廊内收敛。

这不是模型方向问题：首判/重决策都正确给出了 RIGHT；问题是 **w7 分支的局部几何与真实到达切向不连续**。

---

## 4. 修复（最小几何修改）

保持路线、模型轮次、仲裁、Kernel 与全部安全阈值不变，只重建 bay 11 的局部入口曲线：

1. 从 w7 沿已验证的 `w7→w8` 走廊直行到切点 **T=(-4.1364,-12.1873)**，长度 0.491 m，方向 `-82.569°`；
2. 从 T 起一条 **R3.5 右转弧**，在 **E=(-7.6070,-16.14)** 精确转为朝西，弧长 5.952 m；
3. 从 E 沿 bay 11 中心线 `y=-16.14` 直行 **1.893 m** 到 `bay11_slot (-9.5,-16.14)`。

关键性质：

- T 是弧心 (-7.6070,-12.64) 到走廊直线的垂足，因此 **直线→圆弧切向连续**（无航向折角）；弧在 E 处与中心线相切，随后是纯直线；
- 全路径最小半径 **3.5 m**，最大所需前轮转角 **40.601° < 45°**，`turn_metrics.kinematically_feasible=true`；
- `bay11_turn` 从 (-4.9,-12.64) 移到弧出口 E；入口边的末端切向为 **-179.19°**，相对真实到达航向 `-66.269°` 为 **-112.9°（RIGHT）**，不再是 60° 折角；
- A* 路线保持 `w4→w5→w6→w7→bay11_turn→bay11_slot`；bay 03 路线 `w4→…→w7→w8→park_entry→park_slot` 不变；
- 未修改泊车速度上限（0.35 m/s）、转向限幅（0.9）、off_route 0.6 m/0.8 s、静态净空 0.2 m、碰撞传感器、独立判定容差或任何安全检查；未修改模型提示词/解析。

修复后的真实轨迹（第 2 轮，586 步 / 29.3 s）：

| 指标 | 旧 05A-C | 新 05B |
|---|---|---|
| 入口首段方向 | -126.674°（与到达航向差 60.405°） | -82.569°（差 16.3°） |
| 首段长度 | 1.172 m 后立即 R3.5 | 0.491 m 直线 + R3.5 弧 |
| 最大 |steer| | 0.900（限幅） | 0.865 |
| 初始横track（w7 clamp） | 0.642 m | 0.642 m |
| >0.6 m 持续时间（阈值 0.8 s） | 触发 off_route | 0.60 s，未触发 |
| 弧段最大横track | 0.710 m | 0.259 m |
| 结果 | off_route，1.515 m 后停止 | success，7.196 m 后泊入 |

---

## 5. 实际改动

| 文件 | 改动 |
|---|---|
| `src/vln/carla/underground_carpark_parking.py` | 重建 bay 11 入口：由 w7 沿走廊到切点 T、R3.5 弧到 E、直线到 slot；`BAY11_TURN_XY` 改为弧出口 E=(-7.6070,-16.14)；`w7→bay11_turn` 边路径改为该入口路径，`bay11_turn→bay11_slot` 改为 1.893 m 直线。路线节点/边集合、bay 03 几何与所有判定参数不变 |
| `tests/vln/test_carla_carpark_parking_scene.py` | 05A bay11 测试更新为新入口：首段必须沿 w7→w8 走廊（-82.569°）、最小半径 3.5、最大转角 ≤41°、分支末端为清晰 RIGHT；节点定位分离断言更新 |
| `tests/vln/test_carla_bay11_entry.py` | 新增 3 个针对性测试：入口沿走廊而非旧弦、两个真实停车位姿（05A-C / 05A-B）在真实 `parking_track_command` + 运动学自行车模型下均能在 0.6 m/0.8 s 走廊内收敛到 slot |

未修改 `scripts/carla_vln_navigate.py`：bay11 目标参数化、目标隔离、泊车分派、独立判定与安全检查在 05A 已真实生效；本次只改局部几何。

---

## 6. 真实运行

### 6.1 bay 11

```bash
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_vln_navigate.py \
  --scenario carpark_parking \
  --start-node w4 --start-previous-node w3 --start-yaw-deg 30 \
  --goal-node bay11_slot \
  --targets B1,B1,B1,B1 --round-fovs 100,70,70,100 \
  --instruction "观察当前地下停车场环境，前往 B1 区域的 11 号车位；判断下一步适合沿当前通道直行、向左转还是向右转；若图像证据不足或无法确定安全方向，应明确表示不确定，不要猜测。" \
  --segment-nodes 3 --rounds 4 \
  --task-label M1-VLN-CARLA-DEMO-05B --run-prefix carla-demo05b-bay11 \
  --output-dir docs/evidence/carla-demo-05b/bay11 \
  --video-dir docs/evidence/carla-demo-05b/bay11_video \
  --video-width 320 --video-height 180 --video-fps 5 \
  --final-photo-dir docs/evidence/carla-demo-05b/bay11_final_photo \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --kernel-exec-timeout-ms 300000 \
  --max-parking-steps 4000 --max-parking-sim-seconds 240 \
  --max-new-tokens 4096 --timeout 360
```

真实模型输出（两轮）：

- 第 1 轮（w4，FOV 100）：`RIGHT`，证据为右侧柱上的 B1 标识；
- 第 2 轮（w7，FOV 70）：首判 `STRAIGHT`（B1 在前方柱上）→ 仲裁 `no_compatible_route`（w7 没有 STRAIGHT 可行边）→ **一次重决策**（同一帧、车辆静止）输出 `RIGHT` → 选中 `w7→bay11_turn` → Kernel 执行泊车段。

### 6.2 A / B（bay 03 回归）

| 场景 | run_id | 起点 / 航向 | 轮次 | 最终 | 判定 |
|---|---|---|---|---|---|
| A | `carla-demo05b-A-bay03-w6-…T152036Z` | w6 / -49.399°（派生） | 2 轮 RIGHT/RIGHT | `(-9.488,-21.218)` yaw -176.458° | PASS：0.079 m / 3.542° / 0.079 m / 0 碰撞 |
| B | `carla-demo05b-B-bay03-yaw30-…T152221Z` | w4 / 显式 30.0° | 2 轮 RIGHT/RIGHT | `(-9.492,-21.219)` yaw -176.460° | PASS：0.079 m / 3.540° / 0.078 m / 0 碰撞 |

A/B 的最终指标与 05A 的 A/B 完全一致，说明 bay11 几何修改没有影响 bay 03 的路线、仲裁、执行与判定。

---

## 7. 安全结果

bay 11 泊车段（真实数据）：

| 安全项 | 值 |
|---|---|
| 初始预检 | `blocked=false`，最近射线命中 4.997 m，地面探针正常 |
| 初始静态净空（29 个 07A 实测点） | 5.62 m |
| 泊车段最小静态净空 | **0.257 m**（阈值 0.2 m，未触发） |
| 泊车段最近前/后向射线 | 1.32 m（803 个采样） |
| 最大速度 | 0.352 m/s（上限 0.35 + 采样误差） |
| 最大 |steer| | 0.865（未顶到 0.9 限幅） |
| off_route | 启动时 w7 clamp 距离 0.642 m；>0.6 m 仅持续 **0.60 s**（阈值 0.8 s），随后 ≤0.259 m；**未触发** |
| 对齐段（倒车回正 + 前进到位） | 最小静态净空 1.582 / 1.695 m；最近射线 2.324 m；最大速度 0.199 / 0.175 m/s |
| 碰撞传感器 | 0 事件 |
| 未解决的安全停止 | 无（`safety_stop_reason=success`） |
| A/B 回归 | 均 0 碰撞、独立判定通过 |

所有安全门（前/后向射线、地面探针、07A footprint 0.2 m 净空、碰撞传感器、off_route、稳定停止）在泊车与对齐阶段均保持启用；没有放宽阈值、关闭碰撞检查、忽略可见性/身份检查或跳过路线仲裁。

---

## 8. 测试结果

- 全量：**1145 passed, 2 failed, 165 skipped**。
- 2 个失败为既有、与本次改动无关的仓库图片数量断言：`test_image_input.py::test_existing_repository_image_summary` 与 `test_server_client.py::test_the_four_repository_images_are_all_loadable`（`images/` 现有 12 张，断言 4 张；未修改）。
- 定向：
  - `tests/vln/test_carla_carpark_parking_scene.py`：13 passed（含更新后的 bay11 入口几何/仲裁测试）；
  - `tests/vln/test_carla_parking_verdict.py`：16 passed（含 bay11 独立判定测试）；
  - `tests/vln/test_carla_bay11_entry.py`：3 passed（入口沿走廊、真实停车位姿在真实控制器下收敛）；
  - 路线仲裁、恢复、Kernel、安全、STM 等既有测试全部通过。

---

## 9. 证据目录

```text
docs/evidence/carla-demo-05b/
├── bay11/                          # result.json, kernel_bridge_transactions.jsonl
├── bay11_console.log
├── bay11_video/round_01|round_02/  # 320x180/5fps onboard 帧与 recorder.json
├── bay11_final_photo/final_parking_982306.png
├── A_bay03_w6/                     # result.json, kernel_bridge_transactions.jsonl
├── A_bay03_w6_console.log
├── A_bay03_w6_video/…
├── A_bay03_w6_final_photo/final_parking_988088.png
├── B_bay03_yaw30/                  # result.json, kernel_bridge_transactions.jsonl
├── B_bay03_yaw30_console.log
├── B_bay03_yaw30_video/…
└── B_bay03_yaw30_final_photo/final_parking_991858.png
```

---

## 10. 遗留问题与边界

1. **单次真实运行**：本结果证明 bay 11 在一次真实闭环中完成泊入，不构成生产安全认证；bay 11 的静态净空 0.257 m、画线边界净空 0.053 m 都接近固定阈值，几何余量较小。
2. **模型重决策依赖**：第 2 轮真实模型首判为 STRAIGHT，运行依赖一次同帧重决策改判 RIGHT（与 05A-C 相同机制）；若重决策失败，车辆会安全拒绝而不是猜测。模型方向没有被硬编码。
3. **启动横track边界**：泊车段起点仍以 w7 节点为路径起点，车辆实际停在 w7 前约 0.64 m，因此启动时 `project_to_path` 的 clamp 距离为 0.642 m；本次 >0.6 m 仅持续 0.60 s（阈值 0.8 s），在 0.5 m 内衰减到 ≤0.259 m，未触发 off_route。若未来第一段停车距离明显大于 0.75 m 或起步更慢，存在启动即被 off_route 误判的风险；需要时可在执行层加入“实测位姿→首个节点”的显式 lead-in，本次未改。
4. **bay 11 的恢复/绕行未重测**：本次只验证标称泊入；bay 03 的 DEMO-03/04 障碍绕行与安全拒绝路径未改，仍由既有测试与既往证据覆盖。
5. 既有 2 个图片数量测试失败保持不变（与任务无关）。
