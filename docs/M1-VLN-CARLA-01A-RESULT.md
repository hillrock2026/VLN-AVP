# M1-VLN-CARLA-01A-EXEC 结果报告：地下停车场场景可驾驶化

- 日期：2026-10-24
- 结论：**PASS**（自动检查 12/12）
- 范围：CARLA 0.10 停车场地图加载、车辆生成、低速直行、转向、地面/墙/柱碰撞验证。
- 未改动：`src/`、`tests/`、`Agent-Kernel/`、地图资产与 CARLA 引擎源码均未修改。

本任务只完成“场景 + 基础驾驶”验证，不声称已具备完整路网导航能力。下一阶段所需的
路点图、路径搜索与路径跟踪控制器尚未实现。

## 1. 环境与启动方式

| 项目 | 实际值 |
|---|---|
| CARLA 包 | `/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping` |
| 启动脚本 | `Linux/CarlaUnreal.sh` |
| 服务端版本 | `0.10.0`（`get_server_version()`） |
| 客户端 Python | `/home/gaosong/workspace/.venv-carla010/bin/python` |
| 地图 | `Carla/Maps/UndergroundCarPark` |
| 渲染模式 | `-RenderOffScreen -nosound -quality-level=Epic` |
| 同步步长 | `0.05 s`（测试脚本内设置） |

服务端命令：

```bash
cd /home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux
./CarlaUnreal.sh -RenderOffScreen -nosound -quality-level=Epic -carla-rpc-port=2000
```

一键启动 + 测试 + 关闭（仅关闭本脚本启动的服务端）：

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
OUT_DIR="$PWD/docs/evidence/carla-01a" ./scripts/run_carla_parking_smoke.sh
```

直接对已运行的服务端执行测试：

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_parking_smoke.py \
  --output-dir "$PWD/docs/evidence/carla-01a"
```

> 本次没有重新导入或重新 cook 地图。包内已包含
> `Carla/Maps/UndergroundCarPark`，测试脚本通过 `client.load_world()` 显式加载。
> 低质量级别（Low）下场景几乎全黑，只能看到车灯；本次统一使用 Epic。

## 2. 场景勘测结果

### 2.1 地图与出生点

- 地图加载成功，地图名 `Carla/Maps/UndergroundCarPark`。
- `get_spawn_points()` 返回 **28** 个点。
- 测试出生点为 0 号：`(-20.00, -7.00, 6.70)`，yaw `0°`，车头朝 `+x`。
- 车辆静止后中心高度 `z = 5.79 m`；地板射线命中 `z = 5.80 m`。
- 27 个停车层出生点下方地板均为 `z = 5.80 m`；22 号点在坡道/上层，地板为 `z = 9.00 m`。
- 天花板约 `z = 9.1 m`，车辆可在其中正常通行。

### 2.2 可行驶区域与静态几何

LiDAR 占用栅格与射线探测得到下列结构：

| 结构 | 位置/尺寸 |
|---|---|
| 主通道 | `y = -7`，可从 `x ≈ -24` 行驶到 `x ≈ +21` 的端墙 |
| 端墙 | `x = 21.0`（射线与车辆碰撞均验证） |
| 西端墙 | `x ≈ -24` |
| 停车位路缘/护柱行 | 北侧 `y ≈ -3.1`，南侧 `y ≈ -10.7` |
| 柱子（含黄色护柱） | `x ≈ -7.6`、`1.4`、`7.9` 等，沿两条路缘行分布 |
| 北侧路缘缺口 | `x ≈ -6.8 … 0.8` |
| 南侧路缘缺口 | `x ≈ -14.8 … 20.8` |
| 南侧开阔区 | `y < -11`，沿 `+x` 到 `x = 21` 均无碰撞 |
| 北侧开阔区 | 从 `y = -7` 可到 `y ≈ +4` 附近 |

碰撞情况：

- 地板、端墙、柱子/护柱、停车位路缘均存在碰撞几何，**无需修改地图碰撞配置**。
- 车辆压上 `y ≈ -3.1` / `y ≈ -10.7` 的停车位路缘时会被物理挡住，不能直接跨过；
  从主通道转向车位/横向通道必须经过上述路缘缺口。
- 探索阶段发现：车轮压上路缘被挡住时，`sensor.other.collision` 不一定触发；
  正式柱前推挤测试中则稳定触发了大量 `static.unknown` 碰撞事件。碰撞事件不能
  单独作为“路缘存在”的检测手段。

其他发现：

- OpenDrive 拓扑为 **0 条边**（`get_topology()` 返回空），因此没有车道级路由、
  自动驾驶路径或 `get_topology()` 可用的路网。
- 场景中存在 15 个 `traffic.traffic_light`，位于世界坐标 `z ≈ 0.25 m`，属于
  Town10 残留，位于停车层地板以下，当前不影响驾驶，但属于语义噪声。
- 22 号出生点在 `z = 9.9 m` 的坡道/上层，说明该地图包含多层/坡道结构；
  本次只验证了单层主通道。

## 3. 最小驾驶测试

测试脚本：`scripts/carla_parking_smoke.py`。每个场景独立生成
`vehicle.dodge.charger`，使用同步模式、固定步长 `0.05 s`，并挂载
`sensor.other.collision`。截图由 `sensor.camera.rgb`（1280×720）保存到
`docs/evidence/carla-01a/`。

| 检查项 | 实际结果 |
|---|---|
| A. 地图加载 | `Carla/Maps/UndergroundCarPark`，28 个出生点 |
| B. 生成与状态读取 | 0 号点生成，静止于 `z = 5.79`，可读取 transform/velocity/control |
| C. 低速直行 | 前进 `14.80 m`，yaw 漂移 `0.03°`，z 范围 `5.785…5.803` |
| C. 右转 | yaw `0.03° → -84.71°`，无碰撞；继续直行到 `(-3.61, -20.07)` |
| C. 左转 | yaw `0.03° → 84.16°`，无碰撞；最终 `(-3.97, 1.16)` |
| D. 端墙碰撞 | 端墙射线 `x = 21.00`；碰撞 `static.unknown` 后停在 `x = 18.03` |
| D. 柱子/护柱阻挡 | 柱面射线 `y = -10.69`；0.75 油门持续 7 s，车心停在 `y = -8.08`，未穿越 |
| D. 地面碰撞 | 27/28 出生点地板 `z = 5.80`；坡道点 22 为 `z = 9.00` |

补充说明：

- 直行测试使用油门 `0.35`，约 10 s 内从 `x = -20` 到 `x = -5.2`。
- 转向测试从 `x ≈ -9.37` 起步：先直行、刹停，再用 `steer = ±0.65`、
  油门 `0.34` 转到约 90°。右转可继续驶入南侧开阔区；左转在 90° 后立即刹车。
- 柱前推挤测试中，车辆中心最远到 `y = -8.08`，柱面在 `y = -10.69`，
  车头在柱面前被挡住；同时记录了 113 次 `static.unknown` 碰撞事件（不同轮次
  计数可能略有差异）。

## 4. 实际运行证据

完整测试连续执行多次，结果均为 **12/12 PASS**，关键数值一致（直行 `14.80 m`、
左右转约 `84°`、端墙停在 `x = 18.03`、柱前停在 `y = -8.08`）。最后一次通过
`scripts/run_carla_parking_smoke.sh` 完成“启动服务端 → 加载地图 → 执行测试 →
关闭服务端”的端到端流程。

证据目录：`docs/evidence/carla-01a/`

| 文件 | 内容 |
|---|---|
| `result.json` | 12 项检查、测试数值、轨迹、碰撞计数、地图元数据 |
| `01_spawn_state.png` | 0 号出生点静止车辆 |
| `02_straight_13m.png` | 直行结束 |
| `03_turn_right_90.png` | 右转约 90° |
| `04_turn_right_exit.png` | 右转后驶入南侧通道 |
| `05_turn_left_90.png` | 左转约 90° |
| `06_wall_collision.png` | 端墙碰撞停车 |
| `07_pillar_block.png` | 柱子/护柱前被挡住 |

`result.json` 的 `status` 为 `PASS`，`meta.topology_edges` 为 `0`。

运行耗时：Epic + 1280×720 + 20 Hz 同步模式下，单轮完整测试约需数分钟到十分钟；
本次端到端运行接近工具 10 分钟上限，但测试本身正常完成并写出 `result.json`。

最终一次 `run_carla_parking_smoke.sh` 端到端运行的退出码为 `0`，12/12 PASS，
并在结束后关闭了 2000 端口（`ss` 确认无监听）。

## 5. 未解决问题与风险

1. **没有路网**：OpenDrive 拓扑为 0，无法使用 CARLA 自带路由/autopilot；
   `get_topology()` 为空。当前只能手工给定起点和方向。
2. **路缘阻断**：主通道与停车位之间被 `y ≈ -3.1/-10.7` 的路缘隔开；从主通道
   转向车位或横向通道必须经过缺口。若后续直接把任意两点连成路径，会撞上路缘。
3. **碰撞事件不完整**：车辆被路缘挡住时不一定产生 `sensor.other.collision`
   事件；安全逻辑不能只依赖碰撞传感器，需要结合射线/占用栅格或车辆位姿判断。
4. **照明偏暗**：Low 质量级别下几乎全黑；Epic 下可用，但环境光仍偏暗。
   对基于真实 RGB 的 VLN 观察，需要固定曝光/补光或调整地图照明。
5. **多层/坡道**：22 号出生点在 `z = 9.9`，说明存在坡道或上层；本次未验证
   跨层路径、坡道碰撞和坡道行驶。
6. **语义残留**：15 个 `traffic.traffic_light` 位于 `z ≈ 0.25`，属于 Town10
   残留，当前不影响驾驶，但会污染语义查询。
7. **未接入 VLN**：本任务没有实现 CARLA → VLN 观察适配器、模型推理闭环或
   Agent-Kernel 执行；测试只使用固定油门/转角。

## 6. 进入 CARLA-01B 还需具备的能力

1. **停车场路点图/车道图**：在可行驶区域（主通道、横向通道、路缘缺口、坡道）
   上建立带高程的路点图或车道图，并支持从起点到目标车位的路径搜索。
2. **路径跟踪控制器**：至少实现纯跟踪（Pure Pursuit）或 Stanley 控制器，
   把路点序列转换为连续油门/刹车/转角；需要低速、窄通道和 90° 转向参数。
3. **目标车位定义**：停车位 ID、中心位姿、朝向、入口方向与占用状态；
   当前地图只有 28 个出生点，没有“车位语义”。
4. **VLN 观察适配器**：输出 RGB 图像、自车位姿、速度、转向和碰撞/路缘状态，
   与现有 `src/vln/observation.py`、`nav/` 接口对齐；本任务未改动这些模块。
5. **安全层**：基于射线/占用栅格的前向障碍检测，不能只依赖 collision sensor；
   需要覆盖路缘、柱子、墙、坡道边缘。
6. **场景清理与标定**：移除或隔离 `z ≈ 0.25` 的残留红绿灯；固定相机内外参、
   曝光和照明；必要时为相机视角补充照明。
7. **多层与坡道验证**：验证 22 号点附近的坡道/上层，建立坡道限速与高程跟踪。
8. **可重复的场景重置**：固定出生位姿、天气、光照和同步步长；本轮已用固定
   步长和独立生成车辆做到结果可重复，但还需要把“重置到初始位姿”封装成接口。

## 7. 验收对照

| 验收项 | 状态 | 证据 |
|---|---|---|
| A. CARLA 正常加载停车场地图 | PASS | `A.map_load`、`A.spawn_points` |
| B. 指定位置生成并读取真实车辆状态 | PASS | `B.spawn_and_state`、`B.state_readback` |
| C. 地面低速直行与基本转向 | PASS | `C.straight_*`、`C.turn_left_angle`、`C.turn_right_*` |
| D. 地面/墙/柱碰撞有效，不穿透 | PASS | `D.ground_collision`、`D.wall_collision`、`D.pillar_block` |
| E. 可重复运行并提供实际证据 | PASS | 多次 12/12；`docs/evidence/carla-01a/result.json` 与截图 |
| F. 说明 01B 缺口 | PASS | 本报告第 5、6 节 |

## 8. 变更清单

新增：

- `scripts/carla_parking_smoke.py`：12 项自动检查、轨迹记录、截图与 `result.json`。
- `scripts/run_carla_parking_smoke.sh`：可选启动/关闭 CARLA 服务端并执行测试。
- `docs/evidence/carla-01a/`：本轮实际运行证据。
- 本报告。

未修改：

- `src/`、`tests/`、`configs/`、`Agent-Kernel/`。
- CARLA 地图资产、CARLA 引擎源码、`Agent-Kernel` 上游代码。
