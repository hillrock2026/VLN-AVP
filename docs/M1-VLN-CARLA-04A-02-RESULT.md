# M1-VLN-CARLA-04A-02-RESULT — 真实分叉导航闭环

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 最终状态：**FULL SUCCESS**
  - `Town10HD_Opt` 运行时分叉已确认；
  - 路线一致性缺陷已修复并测试；
  - 目标 A、目标 B 均由真实 Taichu 决策、经 Kernel 执行并到达；
  - 错误目标控制实验在仲裁层安全拒绝，0 运动、0 Kernel 调用。
- 未执行 Git commit / push。

---

## 1. 环境与运行时确认

### 1.1 仓库

`git status --short` 显示任务开始前已有 4 个跟踪文件修改：

```text
 M pyproject.toml
 M runtime_host/README.md
 M runtime_host/kernel_host.cpp
 M src/vln/vlm/nav_prompt.py
```

`src/vln/carla/` 与 `scripts/` 是既有未跟踪目录。本任务在这些目录内修改/新增了第 2 节列出的文件；没有提交。

### 1.2 服务

| 项 | 实测 |
|---|---|
| CARLA client / server | `0.10.0` / `0.10.0` |
| CARLA 包 | `CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping` |
| 专用服务端口 | `127.0.0.1:2000`（本任务启动，实验结束后停止） |
| 加载地图 | `Carla/Maps/Town10HD_Opt` |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，模型 `ZDTaichu5.0-9B` |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（既有二进制，未重建） |

### 1.3 J719 运行时分叉证据

加载后：

```text
world.get_map().name = Carla/Maps/Town10HD_Opt
get_topology()       = 200 edges
get_spawn_points()   = 155
```

接近路点 `road 5, lane -1, s=106.0` 的 `next(2.0)` 同时返回：

```text
road 795, lane -1, s=0.25
road 736, lane -1, s=0.25
```

继续查询确认：

- `road 736` lane -1 是分支 A，直线，下游接 `road 6`；
- `road 795` lane -1 是分支 B，曲线，下游接 `road 18 → 19`；
- 两分支车道宽均为 3.5 m，均从同一接近点可达。

这证明了“同一接近位置有两个不同后继方向”，不是仅检查道路 ID 存在。

---

## 2. 实现变更

### 2.1 路线一致性修复

原缺陷：仲裁器 `route_points` 来自 `root_route = astar(matched, goal)`，而模型选择的是
`selected_route_node_ids`；分支图上可能不一致。

修改：

- `src/vln/carla/route_arbitration.py`
  - `SELECTED` 结果的 `route_node_ids` / `route_points` 改为**被选路线本身**；
  - 新增 `execution_route(arbitration, graph)`，校验：
    - 状态必须是 `SELECTED`；
    - 节点必须从 matched node 开始；
    - `route_node_ids` 必须等于 selected route；
    - `route_points` 必须等于 `graph.points(selected route)`；
    - 否则抛错，控制器不得执行。
  - 新增 `invert_turn_direction`（默认 `False`），用于 Town10 的 CARLA 图像左右约定；
    不改变原有停车场默认行为。
- `scripts/carla_vln_navigate.py`
  - direct 和 Kernel 两条执行路径都只调用 `execution_route(...)`；
  - 不再使用 root A* 路径驱动车辆。
- `tests/vln/test_carla_route_arbitration.py`
  - 覆盖 selected route 与执行路由一致；
  - 覆盖 route_points/route_node_ids 不一致时拒绝；
  - 覆盖 refused 路由拒绝执行；
  - 覆盖两个不同目标对应不同控制器路径。

### 2.2 曲线分支与有向图

初版 Town10 图是无向图，错误目标控制实验发现：从 `b_mid` 可以反向回到 `fork`，再前往
`a_goal`，导致“错误分支仍可达目标”。已修复：

- `src/vln/carla/waypoints.py`
  - `RouteGraph` 支持可选 `edge_paths`：曲线边保存真实车道采样点，控制器不再走弦；
  - 新增 `directed` 选项：有向边只允许正向执行；
  - 新增 `predecessors()`，路线选择使用真实前驱；
  - `edge_start_bearing()` / `edge_end_bearing()` 使用采样路径切线。
- `src/vln/carla/town10_fork.py`（新增）
  - J719 两分支图：
    - `fork`（road 5 lane -1 s=106）
    - `fork→a_mid→a_goal`（road 736 lane -1，s=10 / 18）
    - `fork→b_mid→b_goal`（road 795 lane -1 曲线，s=34；road 18 lane -1 s=3）
  - 分支 B 使用 CARLA lane waypoint 采样；图设为 `directed=True`；
  - 两 goal 为终端节点，无跨分支边。
- `src/vln/carla/route_selection.py`
  - 使用边切线计算起点/终点航向，使用 `predecessors()` 判断起点前驱。

### 2.3 Town10 场景接入

- `scripts/carla_parking_nav.py`
  - `Session` 增加 `map_name`；
  - `validate_waypoints` 支持 `nodes`、`expected_floor`、`floor_probe_z`；
  - `safety_check` 支持 `floor_probe_z`、`ray_z_offset`。
- `scripts/carla_vln_navigate.py`
  - 新增 `--scenario town10_fork`；
  - 场景配置：`Town10HD_Opt`、Town10 图、地面 z=0、spawn z=0.5、
    `invert_turn_direction=True`、safety ray 高度 2.5 m；
  - 原有停车场默认值保持不变。
- `scripts/setup_town10_fork_targets.py`（新增）
  - 目标 A：`vehicle.ue4.audi.tt`，蓝色，road 736 lane -1 s=24；
  - 目标 B：`vehicle.mini.cooper`，红色，road 18 lane -1 s=9；
  - 两个目标位于各自 goal 之后约 6 m，不占据 goal 位姿；可重复清理/重建。

### 2.4 图像左右约定

CARLA 相机图像的目标左右与 `atan2` 世界方位符号相反。Town10 场景显式设置
`invert_turn_direction=True`，使仲裁的 LEFT/RIGHT 与模型看到的图像左右一致。
该选项对所有候选边统一生效，不是按目标硬编码方向。

交叉口处的低空不可见几何会在 2.5 m 以下触发前向射线误报；Town10 场景把前向射线
抬到 2.5 m，同时保留 CARLA 碰撞传感器和原有安全停止逻辑。直驱与两次真实运行均
无碰撞。

---

## 3. 目标设置与真实运行结果

两个目标共享同一起点/姿态：

```text
start: fork (-107.242, 44.649), yaw -89.3578°
```

### 3.1 目标 A（blue car）

命令目标：`blue car`，goal `a_goal`（road 736 lane -1 s=18）。

| 轮次 | 模型原始结论（摘要） | 仲裁选择 | Kernel | 实际位移 |
|---|---|---|---|---|
| 1 | `Target: blue car` / `Identified as: blue car` / `Visible: 是` / `AHEAD` / `STRAIGHT` / 蓝色车在前方道路中央 | `fork→a_mid` STRAIGHT | accepted, completed | 10.19 m |
| 2 | `blue car` / `AHEAD` / `STRAIGHT` / 蓝色车在前方道路中央 | `a_mid→a_goal` STRAIGHT | accepted, completed | 8.01 m |

结果：

```text
task_status = goal_reached
rounds = 2, real_model_rounds = 2, kernel_rounds = 2
final pose = (-107.043, 26.447), yaw -89.38°
final road = road 736, lane -1, s≈17.45
goal distance = 0.546 m
heading error = -0.039°
speed = 0.000 m/s
```

### 3.2 目标 B（red car）

命令目标：`red car`，goal `b_goal`（road 18 lane -1 s=3）。

| 轮次 | 模型原始结论（摘要） | 仲裁选择 | Kernel | 实际位移 |
|---|---|---|---|---|
| 1 | `Target: red car` / `Identified as: red car` / `Visible: 是` / `RIGHT` / `RIGHT` / 红色车在画面右侧 | `fork→b_mid` RIGHT | accepted, completed | 26.71 m |
| 2 | `red car` / `AHEAD` / `STRAIGHT` / 红色车在正前方 | `b_mid→b_goal` STRAIGHT | accepted, completed | 3.92 m |

结果：

```text
task_status = goal_reached
rounds = 2, real_model_rounds = 2, kernel_rounds = 2
final pose = (-86.228, 24.301), yaw 3.343°
final road = road 18, lane -1, s≈2.45
goal distance = 0.571 m
heading error = 3.171°
speed = 0.000 m/s
```

两目标实际进入的道路不同：A 在 `road 736`，B 在 `road 18`；不是同一路径的不同终点。

### 3.3 错误目标控制（fail-closed）

对 goal A 请求 `red car`（红色目标在分支 B）：

```text
模型：red car / Visible 是 / RIGHT / RIGHT
仲裁：no_compatible_route
执行：0 运动，0 Kernel 调用
task_status = decision_rejected
final distance to a_goal = 18.746 m
```

该实验证明：分支图是有向的，错误分支不能回到 fork 再绕到另一个 goal；
错误视觉选择被安全拒绝。

---

## 4. 自动化测试

```text
python3 -m pytest tests/vln -q
958 passed, 3 skipped, 2 failed
```

两个失败仍是既有图片数量断言（`tests/vln/test_image_input.py:136`、
`tests/vln/test_server_client.py:923`，期望 4 张、实际 12 张），与本次改动无关。
03B 报告中同样记录了这两个失败。

专项测试：

```text
tests/vln/test_carla_route_arbitration.py
tests/vln/test_carla_town10_fork.py
42 passed
```

新增覆盖包括：

- selected route 与控制器执行 route_points 完全一致；
- route_points/route_node_ids 篡改时 `execution_route` 拒绝；
- 两个目标对应不同有向分支和不同控制器路径；
- 曲线分支 B 使用采样路径而非弦；
- `b_mid` 不能到达 `a_goal`，`a_mid` 不能到达 `b_goal`；
- 错误方向返回 `no_compatible_route`。

---

## 5. 失败实验与修正记录

1. **目标 A 初始距离 53 m 不可见**：模型正确报告 target not visible；把 A goal 移到
   road 736 s=18，目标车放在 s=24，约 19 m 可见。
2. **Kernel 参数为空**：shell 中 `HOST=... ./script --kernel-host "$HOST"` 在参数展开时
   尚未赋值，实际以 direct 模式运行；改用字面量 Kernel 路径后复跑，Kernel 正常。
   direct 运行仅作为过程证据，不计入最终成功。
3. **中文目标身份被拒**：目标 `蓝色轿车` 在图像中可见，但模型 `Identified as:
   无法确定`，冻结的 identity 验证器拒绝；改用图像可读的 `blue car` / `red car`
   后，模型输出 Target/Identified 一致并通过。失败运行保留在 evidence 中。
4. **无向图导致错误分支可达**：错误目标控制首次运行时，`b_mid` 可沿反向边回到
   `fork` 再前往 `a_goal`，错误分支被执行。已改为有向图后，该控制实验变为
   `no_compatible_route`、0 运动。
5. 两次成功运行都是两轮、两帧不同真实图像；未使用同一帧重复推理声称连续导航。

---

## 6. 证据路径

- 目标 A 成功：`docs/evidence/carla-04a02-goalA-final2/`
- 目标 B 成功：`docs/evidence/carla-04a02-goalB-final2/`
- 错误目标控制：`docs/evidence/carla-04a02-goalA-negative2/`
- 双分支直驱（无模型）：`docs/evidence/carla-04a02-direct/direct_graph_drive.json`
- 失败尝试：`docs/evidence/carla-04a02-goalA/`、`goalA-run2/`、`goalA-run3/`、
  `goalA-negative-red/`

每个成功目录包含 `result.json`、每轮真实 RGB PNG、帧号/SHA256、模型原始输出、
仲裁结果、Kernel 请求/响应、执行前后状态和最终 goal 判定。

---

## 7. 未验证 / 限制

- 每个目标只有一次成功运行；没有统计意义上的鲁棒性结论。
- 起点位于 fork，尚未验证更长的公共接近路段上的模型决策稳定性。
- Town10 前向安全射线抬到 2.5 m 是为避开路口不可见的低空触发几何；碰撞传感器
  仍启用，但该阈值未在其他 Town10 区域做通用安全认证。
- 主实验关闭了重决策（`--no-route-redecision`）；重决策路径未在此场景验证。
- 目标身份使用英文 `blue car` / `red car`；当前冻结验证器不接受中文颜色目标
  （失败记录见 §5）。
- 只验证了 J719 与当前天气/光照；其他 junction、天气和长距离路线未验证。
- Kernel Host 使用既有二进制，未重建；本任务证明的是现有执行链在该场景可用。

---

## 8. 复现入口

```bash
# 1. 加载 Town10HD_Opt（专用 CARLA 0.10.0 会话）
# 2. 放置两个目标
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/setup_town10_fork_targets.py

# 3. 目标 A
OUT_DIR="$PWD/docs/evidence/carla-04a02-goalA" \
CARLA_QUALITY=Epic ./scripts/run_carla_vln_navigate.sh \
  --scenario town10_fork \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node fork --goal-node a_goal --start-yaw-deg -89.3578 --spawn-z 0.5 \
  --round-fovs 100 --segment-nodes 1 --rounds 3 --no-route-redecision \
  --targets "blue car" --target-kind "车辆" \
  --instruction "请驶向画面中的 blue car，并沿通往该车的道路继续行驶；到达车辆附近后停止。" \
  --target-note "若画面中出现多辆车，请只以 blue car 为目标，不要以其他车辆或道路结构代替目标判断。"

# 4. 目标 B：同上，--goal-node b_goal --targets "red car"
```

---

## 9. 声明

- 本任务实际修改了运行器、路径图/仲裁/路线选择代码，并新增 Town10 场景与目标脚本；
  未修改独立 Agent-Kernel 仓库、未重建 Kernel Host、未提交或推送 Git。
- 目标 A、B 的成功由真实 CARLA 车辆状态、真实 Taichu 原始输出、Kernel 事务和
  `evaluate_goal` 共同支持；不是仅凭模型方向或 Host 返回成功判定。
- 错误目标控制实验证明错误分支不可达，未通过改写模型意图或预置答案制造成功。
