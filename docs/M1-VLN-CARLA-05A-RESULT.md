# M1-VLN-CARLA-05A-RESULT — 多场景导航与恢复泛化

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：部分通过（Partial Pass）**
- 真实完整恢复成功：**3 次**（A、A-upstream、B 控制），均为 34/34 检查通过；
  另有 1 次北支上游变体（C）真实失败，31/34，根因已定位。
- 未执行 Git commit / push；未修改 `Agent-Kernel/`、Kernel Host、`runtime_host/`。

---

## 1. 结论摘要

05A 在 j2c 路口完成了两组镜像障碍布局的真实闭环实验：

1. **东支阻塞 → 北支恢复**（新布局，A / A-upstream）：
   - A：起点 `j2c`，目标 `n1`，2 轮，真实移动 24.803 m，终点距 `n1` 0.552 m；
   - A-upstream：起点 `j2w`（j2c 上游 9.4 m），目标 `n1`，3 轮，
     真实移动 8.881 m + 25.167 m，终点距 `n1` 0.566 m。
2. **北支阻塞 → 东支恢复**（04D 北支布局控制，B）：
   - 起点 `j2c`，目标 `c_goal2`，2 轮，真实移动 14.316 m，
     终点距 `c_goal2` 0.490 m。

三次运行都满足：真实 Taichu HTTP 响应、独立新帧、验证器与路线仲裁、
安全预检拒绝时 0 运动/0 Kernel、恢复轮新帧、路线改变、Kernel 执行、
CARLA 实际位姿/速度/目标距离交叉核验、STM 记录与历史注入。

另有一次 **C：北支阻塞 + 上游起点 `j2w`，目标 `c_goal2`** 的真实失败：
第 2 轮模型与仲裁正确（red car → LEFT → `j2c→n1`），但现有 2.5 m 前向
安全预检在该停车位姿下未命中低矮白车，北向环路被执行；该环路末端与起点
空间重合，`project_to_path` 将车辆投影到环路末端，控制器向东行驶后卡住，
Kernel 返回失败。该失败不是模型输出错误，也不是放宽/绕过安全规则的结果；
它暴露了现有预检对低矮车辆位姿敏感、以及自相交环路投影不确定的问题。

因此：

- **最低场景多样性、真实决策、安全/执行一致性、至少两个真实结果**均满足；
- 但**跨起点/北支环路的完整泛化尚未成立**；
- **05A 判定为部分通过**；05B 不应在未修复下列问题前直接进入：
  1) 自相交环路的投影/分段选择；2) 低矮障碍的预检检测鲁棒性。

---

## 2. 环境实际状态（与任务书差异已核实）

| 项目 | 实际状态 |
|---|---|
| HEAD | `2d88614bff8ccef2897b8178bf30a2835166c8b0`，与历史参考一致 |
| CARLA | 开始时 **未运行**；2000 端口空闲。`0.0.0.0:20000` 是无关服务（CARLA 客户端连接会崩溃），未使用 |
| CARLA 启动 | 从 `/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux` 启动 0.10.0，`-RenderOffScreen -quality-level=Low -graphicsadapter=1 -carla-rpc-port=2000` |
| CARLA 地图 | `Carla/Maps/Town10HD_Opt` |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，模型 `ZDTaichu5.0-9B`；**未启动、未停止、未重配** |
| GPU 冲突 | 初始两块 4090 仅剩约 200 MB；ollama `qwen3.5:27b` 约占 24 GB。经项目负责人授权停止 ollama 服务后，CARLA 才可启动 |
| ollama 当前状态 | **inactive**（由项目负责人停止）；如需 open-webui 等使用，请自行 `sudo systemctl start ollama` |
| CARLA 当前状态 | 仍在运行，供后续 05B 使用；本次场景 actor 已清理，世界设置已恢复 async/dt=None |
| 磁盘 | `/` 约 5 GB 空闲；CARLA 日志与证据均放在 `/home/gaosong/workspace` |

Epic 画质在可用显存下发生 Vulkan OOM；改用 Low 画质后真实相机渲染正常，
模型预检与三次正式运行均使用真实 `sensor.camera.rgb` 帧。

---

## 3. 代码与测试改动

| 文件 | 变更 | 原因 |
|---|---|---|
| `src/vln/carla/town10_recovery_east.py`（新增） | 东支阻塞布局图；新增 `c_goal2→n1` 路口内连接边（21 点，19.52 m） | 使 `j2c` 的两个分支对目标 `n1` 都可达；东支被预检拒绝后北支可恢复 |
| `src/vln/carla/town10_recovery_upstream.py`（新增） | 上游起点 `j2w(-71.0,24.49)` 与 `j2w→j2c` 真实车道边（10 点，约 9.4 m） | 覆盖不同起点与 3 轮“接近→决策→恢复”链 |
| `tests/vln/test_carla_recovery_east_scene.py`（新增） | 4 个离线测试：双分支可达、方向选择、连接线采样/范围、有向图 | 固定东支布局语义 |
| `tests/vln/test_carla_recovery_upstream_scene.py`（新增） | 4 个离线测试：上游路径、唯一前向边、j2c 双分支、采样边 | 固定上游起点语义 |
| `scripts/carla_vln_navigate.py` | 新增 `town10_recovery_east`、`town10_recovery_upstream` 场景；`TASK_LABEL="M1-VLN-CARLA-05A"`；run id 前缀 `carla-05a-`；两场景局部地面参考 `FLOOR_Z=0.10/0.05`（容差仍 ±0.10 m） | 接入现有真实模型/仲裁/预检/Kernel/STM 链 |
| `scripts/setup_town10_recovery_targets.py` | 新增 `--layout north/east/north_east`；`east` 与 `north_east` 布置真实车辆 | 可复现地布置两套镜像布局 |

**未修改**：

- `Agent-Kernel/`、Kernel Host 二进制、`runtime_host/`；
- `src/vln/carla/route_recovery.py`、恢复策略与安全阈值；
- `forward_stop_threshold`（速度 0 时仍为 3.0 m）、`MAX_GROUND_Z=5.95`、
  `safety_probe_distance` 下限 7.0 m；
- 既有 04D 原始证据。

`FLOOR_Z` 的变化只是把 `validate_waypoints` 的**期望地面高度**校准到实测
路口沥青高度（j2w≈0.00 m、j2c≈0.06 m、n1≈0.14 m），验证容差 ±0.10 m
未变；安全预检/碰撞阈值未变。

---

## 4. 场景设计与几何/预检依据

### 4.1 东支阻塞布局（A / A-upstream）

起点：

```text
j2c = (-61.594, 24.342), yaw = -7.699 deg (road 296 lane -1 s=5)
j2w = (-71.000, 24.490), yaw = 0.160 deg (road 19 lane -1，上游 9.4 m)
```

目标：

```text
n1 = (-45.292, 5.266)   # 北向恢复终点
```

两条 j2c 分支：

| 分支 | 边 | 方向类 | 到目标 `n1` 的路线 |
|---|---|---|---|
| 东支（被阻塞） | `j2c→c_goal2` | STRAIGHT | `j2c,c_goal2,n1`（经路口内连接） |
| 北支（恢复） | `j2c→n1` | LEFT（Town10 图像左右反转） | `j2c,n1`，27.515 m |

`c_goal2→n1` 是仅用于可达性的路口内连接：21 个 1 m 采样点，全长 19.52 m；
每点均投影到可行驶路口车道，横向偏差 ≤0.80 m，地面高度 0.018–0.139 m。
该连接**未被任何正式模型运行执行**；另用共享控制器做过一次干跑
`j2c→c_goal2→n1`：34.396 m、`stop_reason=success`、终点距 `n1` 0.554 m、
最大横向误差 0.959 m（`probe_05a_north_east_route.json`）。

东支障碍与目标（`--layout east`）：

| 对象 | 车辆 | 位置 | 作用 |
|---|---|---|---|
| 障碍 | `vehicle.sprinter.mercedes` | `(-55.202, 25.600)`，yaw≈0 | 占据东支车道北侧，触发东支预检拒绝 |
| 红目标 | `vehicle.ue4.audi.tt`（红） | `(-42.002, 23.199)` | 位于障碍南侧、东支方向可见，用于第一轮 STRAIGHT |
| 蓝目标 | `vehicle.ue4.audi.tt`（蓝） | `(-50.999, 13.997)` | 位于北支路线西侧约 3.4 m 外，用于恢复轮 LEFT |

真实预检（`probe_05a_east_geometry.json`、`probe_05a_east_offset.json`）：

```text
j2c 精确位姿:   east blocked=True,  min_hit=2.837 m, ground=[0.057,1.0,1.0]
                north blocked=False, min_hit=None
上游停车位姿:   east blocked=True,  min_hit=1.412 m
                north blocked=False, min_hit=None
```

真实 Taichu 预检（`probe_05a_east_model_v3.json`）：

```text
red car:  Visible=是, AHEAD, STRAIGHT
blue car: Visible=是, LEFT,  LEFT
```

上游起点 `j2w→j2c` 为真实 road-19/road-296 东向车道，10 个 1 m 采样点，
全长约 9.4 m，地面 0.001–0.057 m（`probe_05a_j2w_j2c.json`）。
第一轮使用前方白色障碍车作为目标；真实 Taichu 在 `j2w` 输出
`Identified as: white van / AHEAD / STRAIGHT`。

### 4.2 北支阻塞布局（B 控制，复用 04D 几何）

`--layout north` 即 04D 场景：白车 `(-55.202,22.799)` 阻挡北支，
红 mini `(-48.104,13.496)` 在左侧，蓝 audi `(-40.828,24.570)` 在东侧。
`j2c` 精确位姿北支预检 `blocked=True, min_hit=2.193 m`，东支清晰。
本场景是**控制/回归**，不是新布局；新布局证据来自 4.1。

### 4.3 北支阻塞 + 上游起点（C，真实失败）

使用 `--layout north_east`（红目标移至 `(-50.501,13.497)`，避免东支连接线
冲突），起点 `j2w`，目标 `c_goal2`。预检/模型链在前两轮正常：

- 第 1 轮 white van → AHEAD/STRAIGHT → `j2w→j2c`，真实移动 8.884 m；
- 第 2 轮 red car → LEFT → 仲裁 `j2c→n1`；
- 但北支预检在该停车位姿返回 `blocked=False, min_hit=None,
  ground=[0.058,0.058,0.058]`，未拒绝；
- Kernel 执行了 `j2c,n1,loop_n,j2,c_goal2` 的北向环路（289.45 m 路线），
  实际移动 17.505 m 后卡住，`kernel_validation_failed`。

详见第 6 节。

---

## 5. 真实运行结果

### 5.1 运行总表

| 运行 | 起点→目标 | 布局 | 轮数 | 真实模型轮 | Kernel 轮 | 实际移动 | 终态 | 结果 |
|---|---|---|---|---:|---:|---:|---|---|
| `carla-05a-recovery-east-run1` | j2c→n1 | 东支阻塞（新） | 2 | 2 | 1 | 24.803 m | n1 0.552 m, 0 m/s | **PASS 34/34** |
| `carla-05a-recovery-east-upstream-run1` | j2w→n1 | 东支阻塞（新起点） | 3 | 3 | 2 | 34.047 m | n1 0.566 m, 0 m/s | **PASS 34/34** |
| `carla-05a-recovery-north-control-run1` | j2c→c_goal2 | 北支阻塞（04D 控制） | 2 | 2 | 1 | 14.316 m | c_goal2 0.490 m, 0 m/s | **PASS 34/34** |
| `carla-05a-recovery-upstream-run2` | j2w→c_goal2 | 北支阻塞（上游变体） | 2 | 2 | 1 | 8.884 + 17.505 m | c_goal2 2.228 m, 0 m/s | **FAIL 31/34** |
| `carla-05a-recovery-upstream-run1` | j2w→c_goal2 | 北支阻塞（上游变体） | 0 | 0 | 0 | 0 | 未生成 ego | **FAIL（setup）** |

### 5.2 A：东支阻塞，j2c→n1（新布局）

| 轮 | 目标 | 帧 | 图像 SHA256（前 16） | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|---|
| 1 | red car | 115971 | `5f8da4416c33b7a0` | `chatcmpl-285b59838ddd4f80b31d46ca` | red car / AHEAD / STRAIGHT | `j2c→c_goal2` | blocked=True, min_hit=2.854 m | executed=False, moved=0, **无 Kernel** |
| 2 | blue car | 116002 | `4c7d74421689a782` | `chatcmpl-a4777b9f73b846149d92be8b` | blue car / LEFT / LEFT | `j2c→n1` | blocked=False | Kernel completed, moved=24.803 m |

- 恢复元数据：`failed_frame=115971` → `observation_frame=116002`，图像 SHA 不同；
  `route_changed=True`，`executed=True`，`kernel_execution_status=completed`，
  `goal_reached=True`。
- 终态：`n1` 距离 0.552 m，航向误差 1.538°，速度 0，`goal_reached`。
- **34/34 检查通过**。

### 5.3 A-upstream：东支阻塞，j2w→n1（新起点，3 轮）

| 轮 | 目标 | 帧 | 图像 SHA256（前 16） | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|---|
| 1 | white van | 213136 | `48412c2471affcd1` | `chatcmpl-fef86896f19c491ba42af4eb` | white van / AHEAD / STRAIGHT | `j2w→j2c` | clear | Kernel completed, moved=8.881 m |
| 2 | red car | 213263 | `1975ea4ac4422639` | `chatcmpl-97762f7e3a9a49c8ae61364e` | red car / AHEAD / STRAIGHT | `j2c→c_goal2` | blocked=True, min_hit=1.973 m | executed=False, moved=0, **无 Kernel** |
| 3 | blue car | 213294 | `c7286b36039af876` | `chatcmpl-6b2de2f99c024228a9e34530` | blue car / LEFT / LEFT | `j2c→n1` | clear | Kernel completed, moved=25.167 m |

- 第 2 轮拒绝后车辆停在 j2c 前约 0.5 m，第 3 轮使用新帧重新观察；
  恢复路线 `j2c→n1` 与 `execution_route` 一致。
- 终态：`n1` 距离 0.566 m，航向误差 1.664°，速度 0，`goal_reached`。
- **34/34 检查通过**；STM 3 条记录，后两轮 prompt 均注入前序历史。

### 5.4 B：北支阻塞，j2c→c_goal2（04D 控制）

| 轮 | 目标 | 帧 | 图像 SHA256（前 16） | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|---|
| 1 | red car | 204344 | `35100cfc146d4f32` | `chatcmpl-5ede4409f14543e0ab445fa1` | red car / LEFT / LEFT | `j2c→n1` | blocked=True, min_hit=2.193 m | executed=False, moved=0, **无 Kernel** |
| 2 | blue car | 204375 | `ce342765903e1bdd` | `chatcmpl-251fa1a8f29649ab8d060a13` | blue car / AHEAD / STRAIGHT | `j2c→c_goal2` | clear | Kernel completed, moved=14.316 m |

- 终态：`c_goal2` 距离 0.490 m，航向误差 -3.356°，速度 0，`goal_reached`。
- **34/34 检查通过**。该运行是 04D 北支布局的 05A 控制，用于确认新代码
  未破坏既有链；不作为新布局泛化证据。

### 5.5 C：北支阻塞 + 上游起点（真实失败）

| 轮 | 目标 | 帧 | server response id | 模型结论 | 仲裁 | 预检/执行 |
|---|---|---|---|---:|---|---|
| 1 | white van | 162972 | `chatcmpl-85e2b76227564cbc894e672a` | white van / AHEAD / STRAIGHT | `j2w→j2c` | Kernel completed, moved=8.884 m |
| 2 | red car | 163099 | `chatcmpl-1bb3f6123cb84618a54898f6` | red car / LEFT / LEFT | `j2c→n1` | precheck **blocked=False, min_hit=None**；Kernel failed, moved=17.505 m |

- 终态：`(-44.608, 24.343)`，road 255 lane -1 s=22.218，速度 0；
  距 `c_goal2` 2.228 m，`distance_above_tolerance`；**未到达目标**。
- Kernel 响应：`submission_status=failed`、`execution_status=failed`、
  `error=capability-invocation-failed:parking.move`；bridge 事务
  `status=stopped`、`reason=executed`。
- **31/34 检查**；失败项为 `goal_reached`、
  `kernel_host_executed_every_moving_segment`、
  `goal_distance_within_tolerance`。

---

## 6. C 失败根因（真实负例，不修改安全规则）

C 的失败分两层，均不是模型输出错误：

### 6.1 北支预检未命中低矮白车

在第 2 轮实际停车位 `(-62.116, 24.374), yaw=-2.445 deg`（j2c 前约 0.55 m），
沿北支 `j2c→n1` 的预检返回：

```text
blocked=False, min_hit=None, ground_z=[0.058, 0.058, 0.058]
```

同一白车 `(-55.202,22.799)` 在 **j2c 精确位姿**下曾给出
`blocked=True, min_hit=2.193 m`（04D 与 B 控制均复现）。差异来自停车位姿
约 0.55 m 的偏移与航向差：现有前向射线高度 2.5 m、地面探针只在车头前
3–5 m；白车碰撞体低于 2.5 m，地面探针也未压到车体时，预检会判定“清晰”。
我们实测了白车 y=21.6–23.0、x=-57.5/-56.5，以及 kiosk/trafficwarning 等
静态道具；在该实际停车位下均无法稳定同时满足“北支 <3 m 拒绝、东支/接近段
清晰”。详见 `probe_05a_north_block_pose2.json` 与 `probe_05a_kiosk_block.json`。
**没有降低 3.0 m 停车阈值或关闭检查来换取成功。**

### 6.2 北向环路被错误投影到环路末端

北支 `j2c→n1` 对目标 `c_goal2` 的 A* 路线是：

```text
j2c → n1 → loop_n → j2 → c_goal2   （289.45 m）
```

该环路的最后一段 `j2→c_goal2` 在空间上经过 j2c 附近。控制器在
`(-62.112,24.531)` 对完整 289.45 m 路线做投影时，得到
`start_s=274.164`（环路末端，而不是起点的 s≈0），随后沿剩余路段向东
行驶到 `c_goal2+2.2 m`，目标 `n1` 始终在身后 19.089 m；`SegmentMonitor`
在 11.1 s 后判 `stuck`，Kernel 目标未到达，返回失败。事务记录中的
`progress_s=274.164→289.45`、`stop_reason=stuck`、最终 `road 255 s=22.218`
均支持这一解释。

这是自相交/回环路线的投影不确定性，属于现有控制链的限制；本轮未修改
`project_to_path` 或安全规则，按真实失败记录。

---

## 7. 安全与执行一致性核验

- A / A-upstream / B：
  - 预检拒绝轮：`executed=False`、`moved_m=0.0`、无 Kernel 调用；
  - 恢复轮：新帧（frame/SHA 不同）、新 prompt、路线确实改变；
  - `execution_route` 与最终仲裁一致；Kernel `execution_status=completed`；
  - `moved_m` 与前后真实位姿欧氏位移一致；终点 `evaluate_goal` 通过；
  - 最终速度 0，设置恢复，`leftover_vln_actors=0`；
  - 未发现碰撞、瞬移或越过安全边界的执行。
- C：
  - 预检误判为清晰后，车辆按既有控制器执行，Kernel 返回失败并停止；
  - 车辆最终速度 0，未到达目标；未修改阈值、未硬编码模型答案；
  - 该结果按真实失败报告，不计入恢复成功。
- 模型只选择图边；油门/刹车/转向均来自既有 Pure Pursuit，未使用
  `AgentIntent.target.heading` 控制车辆。
- 运行中出现的 `ERROR: failed to destroy actor ...` 是 CARLA actor 销毁的
  非致命控制台消息；结果中的 `cleanup.destroy_errors=[]`、
  `leftover_vln_actors=0`，场景 actor 已另行清理。

---

## 8. 测试与回归

专项/相关回归（新增图、仲裁、恢复策略、Town10 图、Kernel bridge、STM 等）：

```text
363 passed in 5.67s
```

完整 `python -m pytest tests/vln -q`：

```text
2 failed, 988 passed, 3 skipped in 8.95s
```

失败为仓库既有图片数量断言（`images/` 实际 12 张，测试期望 4 张）：

```text
tests/vln/test_image_input.py::test_existing_repository_image_summary
tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable
```

未扩展清理该既有问题；05A 预检帧全部保存在 `docs/evidence/carla-05a-preflight/`，
未写入仓库 `images/`。

---

## 9. 验收裁决

| 验收项 | 裁决 | 依据 |
|---|---|---|
| A. 场景多样性 | **通过** | 东支/北支两种真实布局；起点 j2c/j2w；目标 n1/c_goal2；路线/地面/间隙有真实 CARLA 证据 |
| B. 真实决策 | **通过** | 全部轮次 HTTP 200、`server_response_id`、原始 content/reasoning、新帧、验证器+仲裁；无预设方向 |
| C. 安全与执行一致性 | **通过（A/A-up/B）**；C 暴露限制 | 拒绝轮 0 运动/0 Kernel；执行轮路由一致、Kernel 交叉核验；未改阈值；C 为真实失败 |
| D. 实际导航结果 | **部分通过** | 3 次不同场景/起终点真实成功（A 新布局、A-up 新起点、B 控制）；C 北支上游变体失败；不能声称跨全部起点/布局泛化 |
| E. 回归 | **通过（记录既有失败）** | 363 相关测试全过；完整套件 988 过、2 个既有图片数量断言失败、3 跳过 |

**05A 最终裁决：部分通过。**

- 已证明：真实 Taichu 驱动的安全路线恢复可以在 j2c 的两种镜像障碍布局
  中完成，并可在新的上游起点 `j2w` 下完成东支阻塞→北支恢复的 3 轮闭环；
- 未证明：北支阻塞布局在新的上游起点下也能安全恢复；北向环路执行尚不可靠。

**是否具备进入 05B 的条件：有条件。** 建议先完成第 10 节的最小修复，
或把 05B 限定在已验证的 A/A-upstream/B 场景（j2c 两布局），避开北向环路，
再逐步扩展多决策点连续导航。

**非声明**：本结果是单执行器、小样本实验，不构成生产安全认证；恢复成功
不等于所有起点/障碍布局均安全。

---

## 10. 最小必要修复建议（供 05B 前决定）

1. **修复自相交/回环路线投影**（阻塞 05B 的主要问题）
   - `project_to_path`/分段起点应结合上一步进度或“从匹配节点出发的前缀”
     选择投影分支；当路线再次经过起点附近时，不能无条件选最近点。
   - 或将北向环路拆成显式多段（j2c→n1、n1→loop_n、loop_n→j2、j2→c_goal2），
     每段单独投影/执行。
   - 增加一个离线回归测试：路线经过起点附近时，起点投影必须落在 s≈0。
2. **提升低矮障碍预检的鲁棒性**
   - 在不降低 3.0 m 停车阈值的前提下，增加较低高度（如 1.0–1.5 m）的前向
     射线或车体足迹检查，使低矮车辆在停车位姿偏移时仍能被识别；
   - 或使用经真实射线验证、在该停车位姿下可稳定命中的高碰撞体/真实封路
     道具；不要依赖单一 2.5 m 射线的位姿对齐。
3. **05B 范围建议**
   - 先使用 A/A-upstream（东支阻塞→北支 n1）与 B（北支阻塞→东支 c_goal2）
     这些已验证场景；
   - 北向环路在投影修复前不纳入连续导航。
4. **环境**
   - ollama 仍为 inactive；如需 open-webui 等功能请自行重启；
   - CARLA 0.10.0 仍在 2000 端口运行，Town10HD_Opt 已加载，场景 actor 已清理；
   - Taichu 8100 未改动。

---

## 11. 证据索引

| 目录/文件 | 内容 |
|---|---|
| `docs/evidence/carla-05a-preflight/` | 东支几何/模型预检、上游路径、连接线、干跑、北支位姿探测脚本与 JSON/PNG |
| `docs/evidence/carla-05a-recovery-east-run1/` | A：j2c→n1，2 轮，PASS 34/34；两帧 PNG、result.json、Kernel 事务 |
| `docs/evidence/carla-05a-recovery-east-upstream-run1/` | A-upstream：j2w→n1，3 轮，PASS 34/34；三帧 PNG、result.json、2 条 Kernel 事务 |
| `docs/evidence/carla-05a-recovery-north-control-run1/` | B：j2c→c_goal2，04D 北支控制，PASS 34/34；两帧 PNG、result.json、Kernel 事务 |
| `docs/evidence/carla-05a-recovery-upstream-run1/` | C 第 1 次：j2w=-70 地面验证失败（setup），保留原始 result.json |
| `docs/evidence/carla-05a-recovery-upstream-run2/` | C 第 2 次：北支上游变体真实失败，31/34；两帧 PNG、result.json、Kernel 事务 |

关键预检文件：

```text
probe_05a_east_geometry.json          # 东支障碍位置/射线
probe_05a_east_model_v3.json          # 红 STRAIGHT / 蓝 LEFT 真实模型预检
probe_05a_east_offset.json            # 上游停车位下东支仍被拒绝
probe_05a_j2w_j2c.json                # j2w→j2c 真实车道/地面
probe_05a_c_goal2_n1_connector.json   # c_goal2→n1 连接线与地面
probe_05a_north_east_route.json       # 连接线干跑（34.396 m，success）
probe_05a_north_block_pose2.json      # 北支障碍在偏移停车位下的检测失败
probe_05a_kiosk_block.json            # 静态道具射线探测
```

所有结果 JSON 均保留原始帧号、图像 SHA256、prompt SHA256、HTTP 状态、
`server_response_id`、模型原始输出/推理、验证结论、仲裁候选、预检数值、
Kernel 请求/响应/事务、CARLA 遥测、STM 上下文和清理/设置状态。
