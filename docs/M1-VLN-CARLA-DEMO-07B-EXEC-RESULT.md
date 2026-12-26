# M1-VLN-CARLA-DEMO-07B-EXEC — bay11 替代进场路线：可行性结论

- 执行日期：2026-10-28
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614`，分支 `main`
- 最终分类：**`SAFE_REJECTION`**（原入口封锁下没有找到同时满足“真实净空 + 车辆转向极限 + 既有控制器有效限幅 + 最终位姿容差”的前向替代路线；既有安全拒绝行为保持）
- 未 `ROUTE_VALIDATED`；**未新增/启用任何未经验证的绕行边**；未 commit / push；未重启 CARLA/Taichu；未修改兄弟仓库 `Agent-Kernel`。
- 生产代码：**未修改**。新增可复现的只读几何证据与 3 个回归测试。

---

## 1. 运行前检查

| 项目 | 结果 |
|---|---|
| Git HEAD / 分支 | `2d88614` / `main` |
| 工作区 | 既有未提交修改保持不变；`src/vln/carla/`、`tests/vln/test_carla_*` 等仍为未跟踪文件 |
| CARLA | 0.10.0，`Carla/Maps/UndergroundCarPark`，RPC `127.0.0.1:2000` 正常；**未重启** |
| Taichu | `127.0.0.1:8100` `/v1/models` 正常，`ZDTaichu5.0-9B`；**未启动/停止/重配** |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（未替换/未重建） |
| 车辆 / footprint | Dodge Charger，5.006×1.88 m，轴距 3.0 m，`front_margin=0.30`；有效转向限幅 `MAX_STEER_EFF` ≈ 40.6°（R≈3.5 m），硬极限 45°（R3.0 m） |
| 既有 bay11 入口 | `w7 → bay11_turn → bay11_slot`；`bay11_turn=(-7.607,-16.14)`，`bay11_slot=(-9.5,-16.14)`，目标航向 180° |

CARLA 场景当前没有运行中的 ego；actor 只有 spectator 与交通灯。本次只做只读射线探测与临时俯视相机单帧，不 spawn 车辆、不 tick、不改世界设置。

---

## 2. 实测几何

只读探测脚本：`docs/evidence/carla-demo-07b/probe_bay11_geometry.py`（`world.cast_ray`，无 actor、无 tick）。证据：

```text
docs/evidence/carla-demo-07b/
├── probe_bay11_geometry.json          # bay11 周边 x[-15,-1] y[-20,-12]
├── probe_east_deck.json               # 东侧开阔区 x[-3,13] y[-25,-8]
├── bay11_topdown_wide_fov150.png      # 临时相机俯视单帧（已销毁）
├── bay11_topdown_wide_fov150_annotated.png
├── bay11_topdown_z84_annotated.png
└── bay11_oblique_yaw0.png / yaw180.png
```

关键实测点（世界坐标，z≈5.8 m 地面）：

- 西墙 `x≈-14.5~-14.6`；
- bay11 与 bay03 之间的柱列 `y≈-19.0`，柱角 `(-7.8,-18.57)…(-6.8,-19.41)`，东侧柱 `(1.0~2.0,-19)`、`(8.5~9.5,-19)` 等；
- bay11 北侧边界柱/梁 `y≈-11.0~-11.4`；
- bay11 行东侧为南北向通道（`x≈-5.6` 以东北），东侧开阔区被 7 m 左右柱网切分。

### 2.1 锥桶对入口的净空

07A 锥桶 `(-5.0,-14.9)`，bbox 角点 `(-5.478,-15.378)…(-4.522,-14.422)`。用生产 `Footprint(2.503,0.94,0.31)` + `path_clearance` 对 `y=-16.14` 直线（x=-4→-9.5）计算：

| 进入直线 | 最小净空 | 相对 0.2 m 门限 |
|---|---:|---|
| `y=-16.14`（标定中心线） | **0.178 m** | 不通过 |
| `y=-16.40` | 0.082 m | 不通过 |
| `y=-16.60` | **0.282 m** | 通过 |

结论：锥桶不仅封住原来的 R3.5 弧，还把 bay11 中心线入口“夹”到只剩南侧约 0.4 m 的偏移通道；任何沿中心线的直入都会被现有 `PARKING_STATIC_CLEARANCE_M=0.2` 判 blocked。

### 2.2 最终横移预算

若从净空可行的 `y=-16.60` 进入，再在 `bay11_turn(-7.607,-16.14)` 到 `slot(-9.5,-16.14)` 的 1.893 m 内回到中心线，需要横移 0.46 m。对称双弧横向换道：

- 需要的最小半径 `R ≈ 2.07 m`（< 车辆硬极限 3.0 m）；
- 在 R3.5 下，同一长度最多只能横移 **0.255 m**。

因此“从南侧偏移线直接回到中心线并停在原 slot”在运动学上不可行；即使把终点放宽到 0.25 m 容差，仍需额外把终点节点偏移约 0.2 m，属于对最终泊车节点的改动，本次未做。

---

## 3. 搜索过的替代拓扑

### 3.1 东侧开阔区绕行

思路：`w7 → 东侧柱网 → 南侧 → 从东向西进入 bay11 南侧偏移线`。用实测点作为障碍、脚 footprint 净空 ≥0.2 m、R3.0~5.5 m 运动基元做栅格/连续状态搜索（1.5M 次扩展）：

- 固定 R3.5：未找到到 slot 的路径；
- 允许 R3.0：找到唯一的短环（`w7 → 东侧 → 南侧柱间 → 西北向入口`），但其精确 `path_clearance` 对实测柱角 `(-7.0,-18.57)` 只有 **0.006 m**，会撞柱；
- 该环的 `turn_metrics` 需要 **45°** 前轮转角，超过生产控制器 `MAX_STEER_EFF≈40.6°`；用生产 `parking_track_command` 运动学仿真的最大横向偏差达 22.5 m（路径跟随失败）。

### 3.2 复用 DEMO-03/04 东侧 bypass

`bypass2_left → park_join2` 的东侧大环是已验证的 bay03 绕行，但：

- 它最终汇入 bay03 泊车弧（`park_join2`），与 bay11 之间隔着 `y≈-19` 柱列；
- 从该环可到达的南侧/西侧位置进入 bay11，需要穿过柱列或从北侧车位内穿过；
- 在 `y≈-18.5` 的柱列间隙净宽约 1.18 m（柱北边到 bay11 行南线），小于车宽 1.88 m；
- 在 `y≈-23.5` 的南侧通道绕回 bay11，需要额外 180°/大半径掉头；可用宽度 7 m 左右，小于 `2R+车宽≈8.9 m`，无安全余量。

因此没有把 bay03 绕行直接接到 bay11。

### 3.3 北侧/车位内穿过

bay11 行北侧是相邻车位/标线区（x≈-5.6 以西），不是通道；从北侧进入会侵入其他车位，且 `y=-13.5` 附近仍在 `y=-11.4` 柱/梁与车位之间，不可作为合法替代。

---

## 4. 为什么最终是 SAFE_REJECTION

1. **原入口唯一性不变**：`w7→bay11_turn` 仍是唯一可行入边；锥桶使其净空 <0.2 m，07A 的 `blocked=true` 正确。
2. **替代路线没有同时满足全部既有约束**：
   - 中心线入口净空 0.178 m <0.2 m；
   - 南侧偏移线可行，但最后 1.9 m 无法在 R3.5 内回到中心线；
   - 唯一运动学候选需要 R3.0（超过控制器有效限幅）且精确净空 0.006 m（撞柱）；
   - 复用 bay03 绕行需要穿过柱列或侵入其他车位。
3. **没有降低阈值、没有强制选边**：`PARKING_STATIC_CLEARANCE_M=0.2`、`MAX_STEER_EFF`、`PARKING_POSITION_TOLERANCE_M=0.25`、bay11 目标身份/航向/多边形、碰撞与安全预检全部未改。
4. **既有安全行为保持**：原入口封锁时，仲裁仍应返回 `no_compatible_route`/`blocked`，车辆停在 w7，不执行、不碰撞；这正是 07A 验证过的 `SAFE_REJECTION`。

> 这不是“无法规划”的托词：本次已经用真实 CARLA 射线几何、footprint 净空、运动学半径、生产控制器仿真和 1.5M 状态搜索逐项排除了候选；唯一看似可行的 R3.0 环在精确几何上撞柱，并被控制器限幅否决。

---

## 5. 测试

新增 `tests/vln/test_carla_demo07b_route_feasibility.py`（3 passed）：

1. 锥桶使中心线入口净空 <0.2 m；南侧 `y=-16.60` 才 ≥0.2 m；
2. 从 `y=-16.60` 到中心线的 1.893 m 内需要 R≈2.07 m（<3.0 m 硬极限），R3.5 最多横移 0.255 m；
3. 唯一 R3.0 候选的 `turn_metrics` 为 45°/R3.0，且对实测柱角净空 <0.2 m。

```bash
python -m pytest tests/vln/test_carla_demo07b_route_feasibility.py -q
# 3 passed
```

既有 07A 回归（`test_carla_demo07a_obstacle.py`）未改动，仍覆盖“阻塞后无路径 + 仲裁拒绝”。

---

## 6. 未完成项与下一步选项

- **未做真实 CARLA 运动验证**：没有候选通过几何/运动学/净空门限，按任务要求不以离线搜索结果冒充真实可行性；因此没有为未验证路线 spawn 车辆。
- **未新增路线边/节点**：避免在图数据里加入“实际不可驾驶”的边，也避免改变原入口畅通时的行为。
- 若要把 bay11 从 `SAFE_REJECTION` 推进到 `ROUTE_VALIDATED`，需要至少一项**显式的架构/能力变更**（需另行授权）：
  1. **倒车/三点掉头路线执行器**：允许在入口外侧用倒车调整航向，再正向进入南侧偏移线；这需要 Kernel/控制器的反向段授权与安全预检扩展，不能只加图边。
  2. **最小拓扑扩展 + 专用控制器**：在东侧柱网中增加一个已验证的掉头节点，并允许 R3.0（45°）低速转向；这会改变 `MAX_STEER_EFF` 或控制律，需单独安全评审。
  3. **场景层调整**：改变 07A 锥桶位置/尺寸，使中心线入口保留 ≥0.2 m 净空；这改变了障碍场景，不属于 07B 的“原入口封锁”设定。
  4. **接受 SAFE_REJECTION**：把 bay11 障碍恢复留作 08A 的“安全拒绝/请求人工/换目标”案例，先推进其他可验证路线。

在上述任一项获得明确授权前，建议保持当前安全拒绝行为，不启用未验证绕行。

---

## 7. 证据与命令

```bash
# 只读几何探测（已在运行中的 CARLA 上执行，未重启）
/home/gaosong/workspace/.venv-carla010/bin/python \
  docs/evidence/carla-demo-07b/probe_bay11_geometry.py \
  --out docs/evidence/carla-demo-07b/probe_bay11_geometry.json

/home/gaosong/workspace/.venv-carla010/bin/python \
  docs/evidence/carla-demo-07b/probe_bay11_geometry.py \
  --region -3 13 -25 -8 \
  --out docs/evidence/carla-demo-07b/probe_east_deck.json

# 回归
python -m pytest tests/vln/test_carla_demo07b_route_feasibility.py -q
```

未 commit / push；未修改 `Agent-Kernel/`；未重启 CARLA/Taichu；未改动任何安全阈值。
