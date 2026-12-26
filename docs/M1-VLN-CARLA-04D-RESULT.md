# M1-VLN-CARLA-04D-RESULT — 真实动态障碍下的安全路线恢复

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：PASS**
- 真实成功恢复：**run9 完整 PASS（34/34 检查）**；run8 也在核心链上成功执行了新路线，
  但因证据检查字段命名接线缺陷被 runner 标为 PARTIAL，修复后 run9 复现并 PASS。
- 未执行 Git commit / push。

---

## 1. 最终结果摘要

在一次真实 CARLA 运行中：

1. 真实 Taichu 在 `j2c` 根据红色目标选择 LEFT；
2. 现有路线仲裁选择 `j2c→n1`（北向合法路线）；
3. 现有安全预检检测到真实停靠车辆，`blocked=true`、`min_hit=2.193 m < 3.0 m`，
   拒绝执行，**车辆 0 运动、0 Kernel 调用**；
4. 现有恢复策略（`route_recovery.py`）判定 eligible，下一轮采集**新帧**
   `129777`（首次帧 `129746`，SHA 不同）；
5. 真实 Taichu 对新帧独立响应，选择蓝色目标、AHEAD/STRAIGHT；
6. 通过全部身份/证据/方向验证，重新仲裁选择**不同的合法东向路线**
   `j2c→c_goal2`；
7. `execution_route` 与最终仲裁一致，现有 Kernel Host 真实执行；
8. 车辆真实行驶 **14.288 m**，从 road 296 s=5 进入 **road 255 lane -1 s=19.517**，
   最终距 `c_goal2` **0.517 m**、速度 0、`goal_reached`；
9. STM 记录首次失败（`failed-before-execution`）和恢复成功
   （`software-succeeded`），恢复轮 prompt 逐字包含首次失败历史。

---

## 2. 代码 HEAD、工作区状态和变更文件

### 2.1 仓库状态

- Branch：`main`
- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 未 commit、未 push。
- 任务开始前已有跟踪文件修改仍保留：
  `pyproject.toml`、`runtime_host/README.md`、`runtime_host/kernel_host.cpp`、
  `src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py`。

### 2.2 本任务变更

| 文件 | 变更 | 原因 |
|---|---|---|
| `src/vln/carla/town10_recovery.py`（新增） | `j2c`、`c_goal2` 及两条真实可达路线（北向环 / 东向偏移） | 提供障碍只挡一条、另一条可通行的真实分支 |
| `tests/vln/test_carla_recovery_scene.py`（新增） | 3 个测试：双合法路线、方向选择、真实采样边 | 固定恢复场景语义 |
| `scripts/setup_town10_recovery_targets.py`（新增） | 真实 Sprinter 障碍、红/蓝目标布置与清理 | 可复现实验 |
| `scripts/carla_vln_navigate.py` | 新增 `town10_recovery` 场景；`--safety-probe-distance`；恢复证据检查字段接线；04D 标签/STM task id | 接入真实恢复链 |
| `scripts/carla_parking_nav.py` | `safety_check()` 新增 `min_probe_distance_m`，默认 7.0 | 04D 用 14 m 保守预检；其他场景默认行为不变 |

未修改：
- `Agent-Kernel/`；
- Kernel Host 二进制；
- `runtime_host/`；
- `src/vln/carla/route_recovery.py`（04C 已实现，04D 直接复用）；
- `src/vln/carla/town10_multipoint.py`（04C 图保持不变）；
- `src/vln/stm.py`（04B/04C 实现直接复用）。

---

## 3. 场景与分支几何选择依据

### 3.1 为什么不用 J2 的旧障碍布置

04C 的 J2 分支在 7–9 m 预检范围内共享同一路口入口：
- 在 J2 北向入口放置高大车辆时，预检会同时阻挡东向和北向；
- 放在分支分流后，7 m 预检又看不到障碍；
- 因此 04C 的 J2 障碍实验只能得到安全拒绝或部分执行，无法构成可用的恢复场景。

### 3.2 选定 `j2c` 分支

在 road 296 lane -1 s=5 增加真实节点 `j2c`：

```text
j2c = (-61.594, 24.342)
start heading = -7.698979 deg (road 296 s=5 tangent)
```

`j2c` 的两条真实路线：

| 边 | 终止方向 | 路线 | 可达目标 |
|---|---|---|---|
| `j2c→n1` | LEFT（北向） | `j2c,n1,loop_n,j2,c_goal2` | 是 |
| `j2c→c_goal2` | STRAIGHT（东向） | `j2c,c_goal2` | 是 |

- `c_goal2`：road 255 lane -1 s=20，`(-46.826, 24.550)`。
- 东向边使用**真实车道内的横向偏移**（y≈25.0）绕开停靠的障碍车辆，
  经过障碍车头后回到车道中心；偏移后的车辆实际落点为
  road 255 lane -1 s=19.517。
- 北向边是 04C 已验证的真实环路节点序列 `n1→loop_n→j2`，在图上可达
  `c_goal2`；本次未执行北向环。
- 两条边在 `j2c` 的方向不同（STRAIGHT vs LEFT），不是共享入口的伪分支。

### 3.3 场景选择验证

预检探针（`docs/evidence/carla-04d-preflight/probe_04d_l.log`）：

```text
j2c yaw = -7.698979
red car: Visible=是, LEFT
blue car: Visible=是, AHEAD/STRAIGHT
SAFETY14 j2c->c_goal2: blocked=False, min_hit=None
SAFETY14 j2c->n1:      blocked=True,  min_hit=1.956 m
```

预检使用：
- ray 高度：2.5 m（Town10 场景既有设置）；
- 停车阈值：速度 0 时 3.0 m；
- 本实验预检距离：**14.0 m**（`--safety-probe-distance 14`）；
- 默认 7.0 m 未改变，其他场景/运行器行为不变。

14 m 是**更保守的预检前视距离**，不是降低碰撞/停车阈值；实际拒绝条件仍是
`min_hit < 3.0 m`，且碰撞传感器保持启用。

---

## 4. 障碍物实际配置与阻挡证据

`docs/evidence/carla-04d-recovery-run9/scene.json`：

| 对象 | 蓝图/角色 | 实际位置 | 尺寸（bbox half extents） |
|---|---|---|---|
| 障碍车 | `vehicle.sprinter.mercedes` / `04d_blocker` | `(-55.202, 22.799)`，yaw 0.010° | `2.958, 0.994, 1.363` |
| 红色引导车 | `vehicle.mini.cooper` / `town10_04c_guide` | `(-48.104, 13.496)` | `2.276, 1.048, 0.886` |
| 蓝色目标车 | `vehicle.ue4.audi.tt` / `town10_04c_final` | `(-40.828, 24.570)`，road 255 s=26 | `2.091, 0.997, 0.693` |

首次执行预检记录（run9 round 1）：

```json
{
  "blocked": true,
  "min_hit_m": 2.193,
  "ground_z": [0.059, 1.0, 1.0]
}
```

- 障碍车真实存在于 road 296 北向路线前方；
- `min_hit=2.193 m` 小于速度 0 时的 3.0 m 停车阈值；
- 东向恢复路线预检（round 2）：

```json
{
  "blocked": false,
  "min_hit_m": null,
  "ground_z": [0.057, 0.057, 0.058]
}
```

- 障碍车没有封死东向路线；蓝色目标在障碍车右前方可见。

---

## 5. 真实 Taichu 请求、响应与图像哈希

| 轮 | 目标 | 帧 ID | 图像 SHA256 | HTTP | 服务端 response id | 模型原始输出（摘要） |
|---|---|---|---|---|---|---|
| 1 | red car | `129746` | `c8e9b3efdc2fea7b11db50608be0fd6aceadf768f96ec9efba8403ce59c94bda` | 200 | `chatcmpl-7f65544d6be64197a747c847` | red car / Visible 是 / LEFT / LEFT |
| 2 | blue car | `129777` | `d5ed13e228689aad28b6e8e56f347e98698c247849c7739191832ce357d8e7d1` | 200 | `chatcmpl-5dc676c6347f4447b4ed72d5` | blue car / Visible 是 / AHEAD / STRAIGHT |

- 两轮图像文件 SHA 与结果中的 `image_sha256` 一致；
- 两轮 `request.image_sha256_matches_frame=true`；
- 两轮 prompt 的 SHA256 与保存的实际 prompt 一致；
- 恢复轮帧 `129777` 与失败轮帧 `129746` 不同，图像 SHA 不同；
- 恢复轮 prompt 长 3066 B，STM 上下文 1679 B，逐字包含首次失败历史
  （`history_context_in_prompt=true`）；
- 没有重复使用同一帧或复制上一轮响应。

---

## 6. 首次意图、路线仲裁、安全预检与拒绝

Round 1（真实红车，FOV 100）：

```text
Target: red car
Identified as: red car
Visible: 是
Relative position: LEFT
Next direction: LEFT
Evidence: The red car is visible in the left lane ahead of the white van.
```

验证结果：`success`。

仲裁候选（`j2c`，朝向 -7.699°）：

```text
[('c_goal2', 'STRAIGHT', reachable=True, matches_direction=False),
 ('n1',      'LEFT',     reachable=True, matches_direction=True)]
```

仲裁选择：`j2c→n1`，路线 `j2c,n1,loop_n,j2,c_goal2`。

首次执行前预检：

```text
blocked = true, min_hit = 2.193 m, stop_distance = 3.0 m
```

执行结果：

```text
executed = false
stop_reason = safety_precheck
moved_m = 0.0
kernel = null
pre_state = post_state = (-61.593, 24.342), yaw -7.701, speed 0
```

这是“安全预检发现真实障碍并拒绝执行”，不是模型拒绝、意图验证失败或
无路径；首次路线**没有被执行**，车辆没有发生运动。

---

## 7. 恢复轮的新视觉输入与独立模型输出

恢复策略：

```text
route_recovery.evaluate_recovery_trigger(...)
status = eligible, allowed = true
attempt = 1, max_attempts = 1
matched_node_id = j2c
goal_reachable_candidates = 2
```

条件：
- 首次 `executed=false`、`stop_reason=safety_precheck`；
- 车辆仍匹配 `j2c`；
- `j2c` 有两条 goal-reachable 候选边；
- 真实 goal 尚未成功。

恢复轮采集新帧 `129777`，使用 FOV 100，真实 Taichu 输出：

```text
Target: blue car
Identified as: blue car
Visible: 是
Relative position: AHEAD
Next direction: STRAIGHT
Evidence: The blue car is visible ahead in the distance, driving in the lane
ahead of the white van.
```

验证结果：`success`。

恢复轮 prompt 包含：
- 当前新帧；
- 当前车辆真实位姿（仍为 j2c，首次执行未移动）；
- STM 历史（首次失败轮：`failed-before-execution`、
  `stop_reason=safety_precheck`、`moved_m=0.0`、失败边 `j2c→n1`）；
- 新的 `blue car` 目标。

没有把首次模型方向当作当前道路事实，也没有复用首次帧。

---

## 8. 恢复轮验证结果与最终仲裁路线

恢复轮仲裁候选：

```text
[('c_goal2', 'STRAIGHT', reachable=True,  matches_direction=True),
 ('n1',      'LEFT',     reachable=True,  matches_direction=False)]
```

最终仲裁：`j2c→c_goal2`，路线 `j2c,c_goal2`。

- 恢复路线与首次失败路线不同：
  - 首次：`j2c→n1→loop_n→j2→c_goal2`；
  - 恢复：`j2c→c_goal2`；
- 两条路线都合法且可达 `c_goal2`；
- 恢复路线由真实 Taichu 输出驱动，不是硬编码；
- 恢复轮意图通过现有身份、证据、可见性、方向一致性验证；
- 恢复轮安全预检：`blocked=false, min_hit=null`，东向实际可通行。

---

## 9. `execution_route` 一致性

恢复轮：

```text
arbitration.selected_edge = ['j2c', 'c_goal2']
arbitration.route_node_ids = ['j2c', 'c_goal2']
execution.model_selected_edge = ['j2c', 'c_goal2']
execution.route_node_ids = ['j2c', 'c_goal2']
execution.target_node_id = 'c_goal2'
execution.route_points == graph.points(['j2c','c_goal2'])
```

运行器检查：

```text
execution_route_matches_effective_arbitration = true
all_executed_rounds_arbitrated = true
kernel_motion_matches_post_state = true
```

首次失败轮 `execution.executed=false`，未产生执行事务；恢复轮
`execution_route` 与最终生效仲裁完全一致。

---

## 10. Kernel 事务及执行结果

恢复轮真实 Kernel：

```text
request_id = carla-02-r02-req-129779
intent_id  = carla-01e-r2-f129777
capability = parking.move
response.execution_status = completed
bridge.authorized = true
bridge.handler_started = true
bridge.handler_finished = true
bridge.status = completed
bridge.vehicle.moved_m = 14.288...
```

首次失败轮：

```text
execution.executed = false
execution.stop_reason = safety_precheck
kernel = null
```

因此首次路线没有进入 Kernel；只有恢复路线被 Kernel 真实执行。

---

## 11. CARLA 真实位姿、道路段和运动距离

| 项 | 首次失败轮 | 恢复轮 |
|---|---|---|
| pre pose | `(-61.593, 24.342)`, yaw -7.701°, speed 0 | `(-61.593, 24.342)`, yaw -7.701°, speed 0 |
| post pose | `(-61.593, 24.342)`, yaw -7.701°, speed 0 | `(-47.310, 24.731)`, yaw -4.319°, speed 0 |
| pre road | road 296 lane -1 s=5.0 | road 296 lane -1 s=5.0 |
| post road | road 296 lane -1 s=5.0 | **road 255 lane -1 s=19.517** |
| moved | **0.000 m** | **14.288 m** |
| Kernel | 未调用 | completed |

- 首次失败轮前后坐标、道路、速度完全一致，证明没有不安全运动；
- 恢复轮实际进入 road 255 lane -1 s=19.517，与 `c_goal2`（road 255 s=20）
  一致；
- 后置速度 0，最终 `evaluate_goal`：
  - 距离 0.517 m；
  - 航向误差 -3.343°；
  - 速度 0.000 m/s；
  - `goal_reached`。

---

## 12. STM 历史与 prompt 注入

`result.json` 的 `stm`：

| 轮 | 目标 | 记录数（轮前） | 历史注入 | 上下文长度 | 记录 outcome |
|---|---|---|---|---|---|
| 1 | red car | 0 | 否 | 333 B | `failed-before-execution` |
| 2 | blue car | 1 | 是 | 1679 B | `software-succeeded` |

恢复轮 prompt 的 STM 块逐字包含：
- 首次失败轮；
- `stop_reason=safety_precheck`；
- `moved_m=0.0`；
- 失败边 `j2c→n1`；
- 首次 `task_target=red car`；
- 当前新目标 `blue car`。

检查：

```text
stm_all_rounds_recorded = true
stm_next_round_used_updated_history = true
stm_history_contains_previous_round = true
stm_history_context_present_in_prompt = true
stm_task_identity_stable = true
stm_final_stop_reason_recorded = true
```

STM 任务结束 `stop_reason=goal_reached`，记录数 2。

---

## 13. 专项测试和必要回归测试

### 13.1 专项

```bash
python3 -m pytest \
  tests/vln/test_carla_recovery_scene.py \
  tests/vln/test_carla_town10_multipoint.py \
  tests/vln/test_carla_route_recovery.py \
  tests/vln/test_carla_town10_fork.py \
  tests/vln/test_carla_route_redecision.py \
  tests/vln/test_carla_route_arbitration.py \
  tests/vln/test_carla_route_selection.py \
  tests/vln/test_stm.py \
  tests/vln/test_visual_loop_inputs.py -q
```

实际结果：`125 passed`。

新增 04D 测试覆盖：
- `j2c` 的两条合法路线均可达 `c_goal2`；
- 蓝色目标 STRAIGHT → `j2c→c_goal2`，红色目标 LEFT → `j2c→n1`；
- 两条路线不同且 `execution_route` 一致；
- 新边为真实采样 polyline、图为有向图、无反向边。

### 13.2 全量

```bash
python3 -m pytest tests/vln -q
```

实际结果：

```text
980 passed, 3 skipped, 2 failed
```

两个失败仍是既有图片数量断言：
- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

当前 `images/` 有 12 张图，测试期望 4 张；未删除图片、未修改无关测试。
04C 全量为 977 passed；04D 新增 3 个测试，数量一致增加。

### 13.3 证据静态复核

`docs/evidence/carla-04d-verification.json` 逐项复核：

- 首次失败轮：`executed=false`、`stop_reason=safety_precheck`、
  `blocked=true`、`min_hit=2.193 <3.0`、`pre==post`、`kernel=null`；
- 恢复轮：新帧、真实响应、验证 success、选择 `j2c→c_goal2`、
  `execution_route` 一致、Kernel completed、moved 14.288 m、road 255；
- 图像/prompt/STM 哈希、请求-图像绑定；
- 负例/失败轮保留。

结果：`"problems": [], "ok": true`。

---

## 14. 是否到达目标并停车

是。

```text
final_goal_evaluation:
  node_id = c_goal2
  status = goal_reached
  distance_m = 0.517
  heading_error_deg = -3.343
  speed_mps = 0.000
  reasons = []
```

最终车辆：

```text
x = -47.310, y = 24.731, yaw = -4.319°, speed = 0
road 255 lane -1 s=19.517
```

---

## 15. 失败样本、未完成项与下一步

### 15.1 真实失败样本（全部保留）

| 运行 | 结果 | 原因 |
|---|---|---|
| `carla-04d-recovery-run1` | 执行失败 | 高大消防车太远，预检 `min_hit=5.902 m >3 m`，车辆移动 0.625 m 后 Kernel 失败 |
| `carla-04d-recovery-run2` | 执行失败 | 箱式卡车预检 `min_hit=6.922 m`，移动 0.953 m 后失败 |
| `carla-04d-recovery-run3` | 执行失败 | Sprinter 在 s=12/y=22.0，预检未命中，移动 0.745 m 后失败 |
| `carla-04d-recovery-run4` | `decision_rejected` | 模型身份 `无法确定`，0 运动 |
| `carla-04d-recovery-run5` | PARTIAL | 首次预检拒绝（`min_hit=1.124`），恢复选出东向，但横向净空不足，执行 0.254 m 后失败 |
| `carla-04d-recovery-run6` | `decision_rejected` | 模型返回 `Visible: Yes`（非法中文枚举），0 运动 |
| `carla-04d-recovery-run7` | `decision_rejected` | 模型空输出，0 运动 |
| `carla-04d-recovery-run8` | PARTIAL（核心链成功） | 首次预检拒绝，恢复东向执行 14.316 m、到达 0.49 m；runner 因恢复检查字段接线 bug 判 PARTIAL |
| `carla-04d-recovery-run9` | **PASS** | 修复检查字段后，同一场景再次真实恢复成功，14.288 m，0.517 m，34/34 |

run8 和 run9 都产生了真实成功恢复执行；run9 是最终**完整 PASS**，
run8 保留为检查接线 bug 的失败/部分样本，未修改其原始结果。

### 15.2 未完成项/限制

1. **样本量小**：最终完整 PASS 1 次；run8/run9 两次核心成功，但模型在
   run4/6/7 出现身份/格式/空输出失败。不能据此声称统计鲁棒性。
2. **场景特定几何**：东向恢复路线使用真实车道内的横向偏移绕开停靠车辆；
   该路径真实可行驶，车辆实际通过并到达目标，但不是所有路口都具备同样的
   横向空间。
3. **预检前视距离**：04D 使用 14 m（默认 7 m），仅用于预检；停车阈值仍为
   3 m、ray 高度 2.5 m、碰撞传感器保持启用。其他场景默认不变。
4. **障碍类型有限**：只验证真实 Sprinter 厢式车停靠；未验证移动障碍、行人、
   施工区或不同尺寸障碍。
5. **只验证 Town10HD_Opt 当前天气/光照和单执行器仿真集成**；不构成生产
   安全认证。
6. **目标终点**：`c_goal2` 在 road 255 s=20；蓝色目标在 s=26，位于终点后
   约 6 m，不占据 goal 位姿。
7. **恢复策略未修改**：复用 04C 的 `route_recovery.py`；本次证明该策略在
   真实预检非执行 + 两可达候选条件下可触发，并由真实模型完成新路线选择。

### 15.3 最小下一步

1. 在同一场景做 2–3 次重复真实恢复，统计模型输出稳定性；
2. 寻找不需要车道内偏移的障碍/分支几何（更窄的真实障碍或更宽的路口），
   验证更通用的恢复；
3. 将障碍 actor 的 ID/位置/尺寸纳入 runner meta（目前保存在 `scene.json`）；
4. 对 `min_probe_distance_m` 增加可运行的 CARLA 集成测试（当前由真实预检
   和静态证据覆盖）；
5. 其他天气/路口/障碍类型的最小扩展。

---

## 16. 关键证据索引

| 内容 | 路径 |
|---|---|
| **最终 PASS 运行** | `docs/evidence/carla-04d-recovery-run9/` |
| 最终场景/障碍参数 | `docs/evidence/carla-04d-recovery-run9/scene.json` |
| 静态证据复核 | `docs/evidence/carla-04d-verification.json` |
| 核心成功但检查 bug 的 run8 | `docs/evidence/carla-04d-recovery-run8/` |
| 失败样本 run1–run7 | `docs/evidence/carla-04d-recovery-run1/` … `run7/` |
| 预检/几何探针 | `docs/evidence/carla-04d-preflight/` |
| 04C 多决策基线 | `docs/M1-VLN-CARLA-04C-RESULT.md` |
| 04B 连续导航基线 | `docs/M1-VLN-CARLA-04B-RESULT.md` |

---

## 17. 声明

- 所有模型输出来自真实 `ZDTaichu5.0-9B` 服务；原始输出、响应 ID、图像 SHA
  保存在 `result.json`；
- 首次路线的安全拒绝由真实预检的 `blocked=true, min_hit=2.193 <3.0` 支持；
  首次轮 0 运动、0 Kernel；
- 恢复轮使用新帧 `129777`，真实模型输出、验证、仲裁、`execution_route`、
  Kernel 和 CARLA 遥测全部一致；
- 车辆实际进入 road 255 lane -1 s=19.517，行驶 14.288 m，最终
  `goal_reached`；
- 没有放宽验证器、没有硬编码恢复方向、没有伪造模型/Kernel/车辆数据；
- 本结果是单执行器仿真集成验证，不是生产安全认证。
