# M1-VLN-CARLA-01B-EXEC 结果报告：地下停车场连续路径规划与跟踪

- 日期：2026-10-24
- 结论：**PASS**（真实 CARLA 运行完成直行 + 约 90° 转弯 + 到达目标）
- 运行地图：`Carla/Maps/UndergroundCarPark`，CARLA `0.10.0`
- 未改动：`Agent-Kernel/`、`src/`、NAV-12A/B/C 安全回归门、Taichu 模型客户端。

## 1. 运行入口

新增：

| 文件 | 作用 |
|---|---|
| `scripts/carla_parking_nav.py` | 路点图、A* 规划、Pure Pursuit 跟踪、安全停止、结果记录 |
| `scripts/run_carla_parking_nav.sh` | 按需启动/关闭 CARLA 服务端并执行导航 |
| `docs/evidence/carla-01b/` | 本轮真实运行结果、轨迹图与截图 |

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP

# 离线路径测试（不需要 CARLA 服务端；脚本仍导入 carla 客户端，
# 因此使用 01A 的 Python venv）
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_parking_nav.py \
  --check-paths --output-dir "$PWD/docs/evidence/carla-01b"

# 名义路线：从起点直行，右转约 90°，到达目标点
CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-01b" \
  ./scripts/run_carla_parking_nav.sh --scenario nominal --screenshots

# 前方障碍安全停止
CARLA_QUALITY=Low OUT_DIR="$PWD/docs/evidence/carla-01b/obstacle" \
  ./scripts/run_carla_parking_nav.sh --scenario obstacle

# 运行超时终止
CARLA_QUALITY=Low OUT_DIR="$PWD/docs/evidence/carla-01b/timeout" \
  ./scripts/run_carla_parking_nav.sh --scenario timeout --max-sim-seconds 4

# 连续重复运行（检查 Actor 清理与可重复性）
CARLA_QUALITY=Low OUT_DIR="$PWD/docs/evidence/carla-01b/repeat" \
  ./scripts/run_carla_parking_nav.sh --scenario nominal --runs 2
```

`run_carla_parking_nav.sh` 只在 2000 端口空闲时启动服务端，并在结束时只关闭自己
启动的服务端。

## 2. 最小路点图与路径搜索

由于 `get_topology()` 返回 0 条边，路点图在脚本中显式定义。节点均位于
`z = 5.80 m` 的实际地板上，转弯弧线沿用 01A 已验证的安全区域。

| 节点 | (x, y) | 说明 |
|---|---|---|
| `start` | (-20.0, -7.0) | 01A 验证的出生点 |
| `w1` | (-16.0, -7.0) | 主通道直行 |
| `w2` | (-12.0, -7.0) | 主通道直行 |
| `w3` | (-9.5, -7.0) | 转弯入口 |
| `w4` | (-7.6, -7.6) | 转弯弧线 |
| `w5` | (-6.3, -8.5) | 转弯弧线 |
| `w6` | (-5.1, -9.9) | 穿越路缘缺口 |
| `w7` | (-4.2, -11.7) | 进入南侧通道 |
| `w8` | (-3.9, -14.0) | 南侧通道 |
| `w9` | (-4.0, -18.0) | 南侧通道 |
| `goal` | (-4.0, -20.0) | 目标点（01A 右转出口附近） |
| `isolated` | (-40.0, -60.0) | 故意不可达节点，仅用于失败测试 |

- 边为相邻节点的双向连接，边权为欧氏距离。
- 实现 A*（启发式为到目标的欧氏距离），返回有序节点序列。
- 无效起点/目标分别返回 `invalid_start` / `invalid_target`；不连通返回 `no_path`，
  不会静默生成虚构路线。
- 运行前用向下射线验证每个路线节点的地板高度；任一节点不在 `z=5.80±0.10` 时
  拒绝行驶并报告 `invalid_route_geometry`。
- 规划路径长度：`26.251 m`。

注意：路点连通不等于几何上必然安全。本轮所有节点均通过地板射线检查，并通过
实际车辆连续运行验证；没有把 A* 的图连通性当作安全证明。

## 3. 路径跟踪控制器

采用 **Pure Pursuit**（前视点 + 几何转角）：

- 前视距离：`ld = clamp(2.5 + 0.5*v, 3.0, 5.5) m`。
- 轴距：`L = 3.0 m`（Dodge Charger 近似值）。
- 几何转角：`delta = atan2(2*L*sin(alpha), ld)`。
- CARLA 0.10 的 `max_steer_angle` 为 70°，但转向曲线非线性；使用 01A 实测转弯
  半径（约 5 m、`steer=0.65`）反推的**有效最大转角 45°** 做归一化。转向输出
  限制在 `[-0.9, 0.9]`。
- 目标速度：直行 `4.0 m/s`，明显转向时 `2.6 m/s`，`|steer|>0.45` 时不超过
  `2.2 m/s`，距目标 6 m 内不超过 `1.8 m/s`。
- 速度控制：`throttle = clamp(0.12 + 0.35*(v_target-v), 0, 0.55)`；
  超速时 `brake = clamp(0.6*(v-v_target), 0, 0.8)`。
- 到达判定：车辆中心到目标点距离 `< 1.2 m` 时制动；成功要求最终目标误差
  `<= 2.0 m`，且 `stop_reason=success`。
- 单次运行连续推进全部路点，不按路点重置车辆或重建世界。

## 4. 最小安全停止机制

安全判断每控制周期执行，**不使用** `sensor.other.collision` 作为安全依据：

- **前向射线**：沿路径切线方向，从车头保险杠外 0.3 m、离地约 0.35 m 处发出
  3 条射线（横向偏移 -0.6 / 0 / +0.6 m），探测距离 `max(7.0, 3.0+v+2.0)` m；
  命中距离小于 `3.0 + v` m（上限 8 m）时判定为前方障碍。
- **地面探测**：在车辆中心前方 3/4/5 m 的路点处向下投射射线。若地板高度
  `> 5.95 m`（路缘）或没有命中（空洞），判定为不安全。该检查覆盖 01A 已证明
  可能不产生碰撞事件的路缘阻挡。
- **偏离路线**：横向误差 `> 2.5 m` 持续 1 s，停止并报告 `off_route`。
- **卡住**：运行 3 s 后，速度 `< 0.5 m/s` 且 5 s 内路径进度增加不足 0.2 m，
  停止并报告 `stuck`。
- **超时**：仿真时间超过 `--max-sim-seconds`（默认 90 s）或步数超过
  `--max-steps`（默认 3600），停止并报告 `timeout`。
- **无路径/非法输入**：规划阶段直接失败，不进入驾驶循环。

停止原因可区分：`success`、`obstacle`、`stuck`、`off_route`、`timeout`、
`no_path`、`invalid_start`、`invalid_target`、`invalid_route_geometry`。

## 5. 实际运行结果

### 5.1 名义路线（最终 Epic 证据运行）

| 项目 | 实际值 |
|---|---|
| 起点 | `(-20.00, -7.00)` |
| 目标 | `(-4.00, -20.00)` |
| 规划路点 | `start → w1 → w2 → w3 → w4 → w5 → w6 → w7 → w8 → w9 → goal` |
| 路径长度 | `26.251 m` |
| 控制步数 | `232`（固定步长 `0.05 s`，循环约 11.6 s） |
| 最终位置 | `(-3.81, -19.20)` |
| 目标误差 | **`0.818 m`** |
| 航向变化 | **`-88.716°`**（完成约 90° 右转） |
| 停止原因 | `success` |
| 最终状态 | 静止，速度 0，制动 1.0 |
| 遗留 Actor | `0` |
| World Settings 恢复 | `before == after` |

### 5.2 其他场景

| 场景 | 结果 | 关键数据 |
|---|---|---|
| 离线路径测试 | PASS | 可达、不可达、非法起点、非法目标、边连续 5/5 |
| 前方障碍 | PASS | 障碍车在 `(-8,-7)`；车辆在 `x=-16.59` 停车，`progress=3.41 m`，`stop_reason=obstacle` |
| 超时 | PASS | `--max-sim-seconds 4`；80 步，停在 `(-10.79,-7.02)`，`progress=9.21 m`，`stop_reason=timeout` |
| 不可达目标 | PASS | `isolated` 节点返回 `no_path`，不生成虚构路线 |
| 连续重复运行 | PASS | 2 次均为 `success`，232 步，目标误差 `0.818 m`，遗留 Actor `0` |

### 5.3 清理与设置恢复

- 每次运行结束销毁自车、障碍车、相机等本任务创建的 Actor；脚本内
  `cleanup_no_leftovers` 为 True，外部 `world.get_actors()` 检查 `vln_*` 角色为 `[]`。
- 01A 的 `Runner.close()` 已改为恢复运行前快照，而不是无条件切回异步模式。
- 01B 在运行前快照 `synchronous_mode / no_rendering_mode / fixed_delta_seconds /
  substepping / max_substeps / max_substep_delta_time`，结束后逐项恢复。
  额外验证：先把服务端设为 `sync=True, fixed_delta_seconds=0.1`，运行导航后
  读取仍为 `sync=True, fixed_delta_seconds=0.1`。
- 名义运行结果中 `settings.before` 与 `settings.after` 完全相同。

## 6. 证据文件

`docs/evidence/carla-01b/`：

| 文件 | 内容 |
|---|---|
| `result.json` | 名义运行完整记录：规划、232 个控制周期、最终状态、检查项、设置快照 |
| `run1_01_start.png` | 起点 |
| `run1_02_turn.png` | 转弯过程 |
| `run1_03_stop.png` | 目标点停车 |
| `run1_trajectory.png` | 轨迹图：蓝色为规划路线/路点，绿色为实际轨迹，绿点为起点，红点为目标，黑点为最终停车位置 |
| `check_paths.json` | 可达/不可达/非法输入/边连续测试 |
| `obstacle/result.json` + `run1_trajectory.png` | 前方障碍停车 |
| `timeout/result.json` + `run1_trajectory.png` | 超时终止 |
| `repeat/result.json` + 2 张轨迹图 | 连续两次运行 |

实际轨迹在转弯处比规划折线略靠内侧（约 1 m），但始终位于可行驶区域，未触发
安全停止，最终到达目标附近。

## 7. 测试覆盖对照

| 要求 | 状态 | 证据 |
|---|---|---|
| 1. 可达目标得到合法路径 | PASS | `check_paths.json`；名义运行 A* 路径 |
| 2. 不可达目标明确失败 | PASS | `isolated` → `no_path` |
| 3. 实际完成直行 + 转弯的连续路线 | PASS | 232 步、航向变化 -88.716°、`success` |
| 4. 到达判定基于真实位姿与目标误差 | PASS | 最终 `(-3.81,-19.20)`，误差 0.818 m |
| 5. 前方障碍触发安全停止 | PASS | `obstacle` 场景，`stop_reason=obstacle` |
| 6. 卡住或超时能够终止 | PASS（超时） | `timeout` 场景在 4 s/80 步终止；`stuck` 分支已实现但未单独构造场景 |
| 7. 清理 Actor 并恢复 World Settings | PASS | `cleanup_no_leftovers`、`settings_restored` |
| 8. 连续重复运行不遗留 Actor | PASS | `repeat/result.json`，2 次运行，遗留 0 |

## 8. 限制与未实现

1. **单条手工路线**：只实现起点到 `(-4,-20)` 的一条路线，不是全停车场自动建图。
2. **无多层/坡道导航**：未验证 01A 中 22 号点附近的坡道/上层。
3. **只停不绕**：检测到障碍、卡住、偏离或超时后制动结束，不做动态重规划或避障。
4. **无 VLM/Agent-Kernel 接入**：未接入 Taichu 模型、AgentIntent、STM 或
   Agent-Kernel 执行链。
5. **控制器参数针对该车型/地图标定**：有效最大转角 45°、轴距 3.0 m、速度/前视
   参数均为本场景实测值，换车型或地图需要重新标定。
6. **障碍停止偏保守**：障碍场景在障碍中心前约 8.6 m（车头前约 5 m）停车，
   安全距离较大，尚未做最小跟车距离优化。
7. **`stuck` 分支未单独实测**：本轮实际验证的是 `timeout` 分支；`stuck` 通过
   速度与路径进度阈值实现，尚未构造专门的卡住场景。
8. **无碰撞传感器日志**：安全不依赖 collision sensor；本轮未统计碰撞事件。
   实际轨迹与最终状态显示车辆正常完成路线。

## 9. 变更清单

新增：

- `scripts/carla_parking_nav.py`
- `scripts/run_carla_parking_nav.sh`
- `docs/evidence/carla-01b/`（本轮真实运行证据）
- 本报告

修改：

- `scripts/carla_parking_smoke.py`：仅将 World Settings 恢复改为运行前快照恢复。

未修改：

- `Agent-Kernel/`、`src/`、`tests/`、`configs/`。
- NAV-12A/B/C 安全回归门、Taichu 模型客户端、CARLA 地图资产。
