# M1-VLN-AVP-POST-04-01-GEO-01

## W6 Target Geometric Observability Scan — 结果报告

- 运行日期：2026-11-03
- Branch：`cap-07b-06-final-parking`
- HEAD：`9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 场景：`cap08c02_reference_w6`（W6 起点，bay11 停放 Dodge Charger，bay03 为目标）
- **最终分类：`PASS_GEOMETRIC_FEASIBLE`（有限扫描范围内）**
- **W6 车载视角结论：无可行视角（0/103，最佳动态遮挡 21.46%）**

---

## 0. 结论摘要

1. **存在几何上可行的静态观察视角。** 在预先声明的有限扫描空间内，共 306 个候选位置通过 960 点全量静态测量，`combined_occluded_ratio` 全部 < 0.10，最低 0.0，最高 0.09375，中位数 0.013542。
2. **这些可行视角都不在 W6 车载相机包络内。** 它们位于 bay03 东侧（主通道）或南侧/西南侧通道，距 W6  ego 水平 9.06–24.03 m，距 bay03 中心 4.0–12.0 m。W6 历史相机包络内的 103 个候选位置中，**0 个**能把动态车辆遮挡降到 10% 以下；最佳为 21.46%。
3. **失败原因是视点方向，不是 bay03 本身不可观测。** bay11 停放车辆位于 W6 相机与 bay03 之间；从 bay03 东侧或南侧观察时，该车辆不在视线上，动态遮挡为 0。
4. **本文不构成 Target Binding 成功，也不授权车辆运动。** 可行视角需要相机位于 bay03 东/南侧；把该视角用于生产需要改变 Binding 的观察时机（例如车辆到达 bay03 入口附近后）或部署独立相机，并另行完成真实模型与安全验证。
5. **W6 结论严格限定于本扫描空间和采样分辨率。** 这不表示整个 W6 场景在所有可能位置都不可观测，也不表示 bay03 无法绑定。

---

## 1. 实验目的

回答 POST-04-01-REAL-01 之后的核心问题：

> 在 W6 + bay11 占用 + bay03 目标场景下，是否存在其他几何上可行的相机观察位置和朝向，使 bay03 的关键占用区域满足现有 LOS 和遮挡要求？

此前 8 个真实视角全部被统一证据门排除（`accepted_count=0`、`excluded_count=8`、`NO_ACCEPTED_EVIDENCE`），但 8 个视角不能证明所有可能视角都不可用。本次仅做静态几何分析：

- 不调用 ZDTaichu5.0-9B；
- 不发送任何 Prompt；
- 不生成 AgentIntent；
- 不创建/申请 Kernel motion authorization；
- 不执行 `parking.move` / `carla.execution`；
- 不移动车辆、不改变 W6 初始位置、不移动 bay11 Dodge Charger；
- 不修改 Target Binding 证据阈值、OCCUPIED/VACANT 规则、生产 Prompt；
- 不将几何可见性直接标记为 BOUND。

---

## 2. 仓库状态

```text
branch: cap-07b-06-final-parking
HEAD:   9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e
```

- 工作区在本次开始前已存在未提交修改；本次未执行 `git reset`、`git clean`、`git stash`、`commit`、`push`。
- 本次新增（未跟踪）：
  - `src/vln/carla/observability_scan.py`
  - `scripts/carla_post0401_geo01_observability_scan.py`
  - `tests/vln/test_observability_scan.py`
  - `docs/evidence/post-04-01-geo-01/`
  - 本报告
- 未修改 `pyproject.toml`、生产 Target Binding / 证据门 / Goal Understanding / Kernel / 车辆控制代码。
- `Agent-Kernel/` 未触碰。

---

## 3. 场景核实结果

CARLA 0.10.0，headless，端口 2000，Map `Carla/Maps/UndergroundCarPark`。

POST-04-01-REAL-01 结束后世界已被清理（只剩 16 个默认交通灯/spectator），因此本次按原始场景配置重建：

- ego 角色 `vln_ego_01e`，spawn `(-5.1, -9.9, 6.7)`，yaw `-75.0°`；tick 50 后驻车制动。
- bay11 停放车辆角色 `vln_cap07a_parked_bay11`，沿用生产 `spawn_parked_vehicle` 的固定尝试顺序（offset 0.0 / z 6.7 优先）。

重建后与 REAL-01 记录逐项比较：

| 项目 | 重建值 | REAL-01 记录 | 结果 |
|---|---|---|---|
| ego x/y/z | -5.0997 / -9.9013 / 5.7848 | 同左 | 一致 |
| ego yaw/pitch/roll | -75.0001 / 0.2054 / 0.0036 | 同左 | 一致 |
| bay11 车中心 | (-9.4923, -16.14, 6.5476) | 同左 | 距离 0.00005 m |
| bay11 半尺寸 | (2.503, 0.9405, 0.7702) | 同左 | 一致 |
| bay11 z_min/z_max | 5.7684 / 7.3268 | 同左 | 一致 |

结论：**W6 + bay11 occupied + bay03 target 被精确复现**。证据：`scene_check.json`、`scene_geometry.json`。

本次重建的 bay11 车辆 actor id 为 49（REAL-01 为 18）；CARLA actor id 随会话变化，几何与位姿一致。

---

## 4. bay03 关键区域定义

严格复用生产代码 `vln.carla.parking_verdict.BAY03_POLYGON` 与
`vln.carla.occlusion_geometry`：

- 车位多边形：`(-4.0,-19.89), (-14.4,-19.89), (-14.4,-22.39), (-4.0,-22.39)`
- 车位中心：`(-9.5, -21.14)`；面积 26.0 m²
- 生产 floor_z：`5.78`（bay03 中心实测地面 `5.8012`，未替换生产值）
- 关键占用区域（critical）：
  - 高度偏移：`0.05 / 0.45 / 0.85 m`
  - 从喷漆边界向内缩进：`0.35 m`
  - 平面采样间距：`0.25 m`
  - 采样点总数：**960**
- 边界带（boundary）与上部体积（upper）仍由原实现计算；本次分类使用 critical。

验证：同一相机位姿下，本次 `measure_pose` 的 dynamic critical ratio 与生产
`assess_local_occlusion` 逐位一致（1e-9），8 个历史视角的复算值与 REAL-01
记录完全一致（delta 0.0）。

---

## 5. bay11 遮挡车辆几何

| 项目 | 值 |
|---|---|
| actor id（本次） | 49 |
| type | `vehicle.dodge.charger` |
| role | `vln_cap07a_parked_bay11` |
| 中心 | (-9.4923, -16.14, 6.5476) |
| 半尺寸 | (2.503, 0.9405, 0.7702) |
| world yaw | 180°（车头朝西） |
| z 范围 | 5.7684 – 7.3268 |
| bay03 中心距离 | 5.0 m |

其车体沿 x 方向覆盖约 `-12.0 … -7.0`，沿 y 方向覆盖约 `-17.08 … -15.20`，
位于 bay03 正北 2.5 m 的相邻车位内。W6 相机位于该车北侧，bay03 位于该车南侧，
因此从 W6 观察时车体落在相机与 bay03 关键区域之间。

相关静态结构（实景图像可见）：

- bay03 北侧/西北侧的黄色-黑色结构柱（约 x≈-7.0…-7.6，y≈-18.5…-19.4）；
- bay03 西端的低矮挡车器/台阶（约 x≈-13.1，z≈5.80–5.90），会遮挡少量最低层采样点；
- 车库顶部梁/管道（高度约 8.38–9.0 m）；历史高机位相机与顶部碰撞代理相交，但真实图像可用（见限制）。

---

## 6. 历史 8 个视角的复算结果

使用 REAL-01 记录的 world camera transform、FOV、图像尺寸，以及本次重建的实测
bay11 cuboid，重新计算 dynamic critical occlusion ratio：

| 视角 | FOV | 记录 critical ratio | 复算 critical ratio | delta | critical in-frame |
|---|---:|---:|---:|---:|---:|
| v_high | 100 | 0.260417 | 0.260417 | 0.0 | 960/960 |
| v_high_oblique | 100 | 0.231250 | 0.231250 | 0.0 | 960/960 |
| v1 | 110 | 0.512500 | 0.512500 | 0.0 | 960/960 |
| v_left | 110 | 0.475000 | 0.475000 | 0.0 | 960/960 |
| v_left2 | 100 | 0.478125 | 0.478125 | 0.0 | 960/960 |
| v1_volume (recovery) | 110 | 0.512500 | 0.512500 | 0.0 | 960/960 |
| v_high_recovery (recovery) | 110 | 0.246875 | 0.246875 | 0.0 | 960/960 |
| left_volume (recovery) | 110 | 0.475000 | 0.475000 | 0.0 | 960/960 |

**结论：复算与原始 trace 完全一致，最大绝对 delta = 0.0。** 本次几何扫描的坐标系、
相机姿态、Actor 状态和 LOS 口径与 REAL-01 一致，可以继续候选扫描。

另渲染了历史 v_high 位姿（`camera_images/historical_v_high_scene_check_f791599.png`），
与 REAL-01 原始 `round_00_v_high_raw_4122.png` 对照：视角、bay11 车辆、车道、
“01”地面标记和顶部结构一致，进一步确认场景重建正确。

---

## 7. 候选搜索空间

扫描空间在运行前固定并写入 `scan_config.json` / `scan_summary.json`，未根据结果扩大。

### 7.1 第一轮：环状稀疏采样（ring）

以 bay03 中心 `(-9.5, -21.14)` 为参考：

- 半径：`1.5, 3.0, 4.5, 6.0, 7.5, 9.0, 10.5, 12.0 m`（步长 1.5 m）
- 方位：`0–345°`，步长 `15°`
- 高度：`1.0, 1.5, 2.0, 2.5, 3.0, 3.5 m`（相对生产 floor_z 5.78）
- 候选数：**1152**

排除规则（记录到 `candidate_results.json`）：

- 相机在 bay03 / bay11 多边形内；
- 候选点下方没有车库地面（向下射线未命中 5.6–6.0 m）；
- 相机高于实测天花板 + 0.10 m；
- 高度不在声明的 1.0–3.5 m 范围；
- 8 方向水平净空 < 0.30 m，或相机位于静态碰撞代理内部。

### 7.2 W6 车载相机包络（ego_mount）

定义：8 个历史 local offset 的包围盒（x 0.0–2.4、y 0.0–3.0、z 1.6–2.8 m），
按 x 0.6 m / y 0.75 m / z 0.4 m 采样，并加入 8 个精确历史 offset：

- 候选数：**103**

该子集专门回答“仅改变 W6 相机安装位置/朝向是否可行”，不使用静态射线作否决
（历史高机位与顶棚碰撞代理相交，见第 20 节）；只要动态车辆遮挡已 ≥10%，
静态几何只会更差。

### 7.3 第二轮：局部加密（ring_refined）

- 从第一轮 provisional feasible 中按 combined ratio 选最多 10 个种子，种子间水平距离 ≥2.0 m；
- 每个种子在半径 ±0.5 m、方位 ±5°、高度 ±0.25 m 内加密；
- 去重后 **260** 个候选，上限 300。

### 7.4 相机朝向

- 每个位置 9 个朝向：瞄准 critical 区域质心（floor+0.45 m），yaw offset `0, ±8°`，
  pitch offset `0, ±8°`；
- 选择规则：先要求 4 个 bay03 角点全部在画面内，再按 coarse critical 遮挡比最低、
  in-frame 采样最多选择；
- FOV `110°`，图像 `1280×720`（生产允许的 100/110 中最宽者）。

**候选总数：1515**（1152 ring + 103 ego_mount + 260 ring_refined）。

---

## 8. 采样与量化方法

### 8.1 动态遮挡（生产 LOS）

- 对全部 960 个 critical 采样点做投影；
- 对每个 in-frame 采样点，做相机→采样点的精确 segment/cuboid 测试，cuboid 为
  实测 bay11 车辆包围盒（含 settle 后 pitch/roll）；
- `dynamic_occluded_ratio = dynamic_hits / in_frame_count`，与生产
  `assess_local_occlusion` 完全相同；
- 相机在画面外的采样点不计入分母，与生产语义一致。

### 8.2 静态遮挡（本次扫描专有，安全更严格）

生产 LOS 只建模可行驶车辆，不建模墙体/柱体。为了扫描任意自由空间相机位置，
本次额外测量静态几何：

- 对所有 `dynamic < 10%` 的候选，先用 96 个分层抽样 in-frame 点做静态射线筛查；
- 对 **全部** provisional feasible 候选（320 个）以及 3 个 near-threshold 候选
  做 **960 点全量静态射线测量**（共 323 个位置）；
- 射线：CARLA `world.cast_ray`；
- 命中点距采样点 ≤0.12 m 视为“到达目标表面”（可见）；
- 命中点在 bay11 车辆 cuboid 内视为动态遮挡（不计入静态）；
- 命中点距相机 ≤0.5 m 或位于 ego 车体内（相机距 ego ≤3.5 m 时）视为安装/自重伪命中；
- 若短射线返回起点（相机位于静态碰撞代理内部），该位置静态测量标记为不可用；
- `static_occluded_ratio = static_hits / measured_in_frame_samples`；
- `combined_occluded_ratio` = 动态 ∪ 静态，在静态测量样本集上计算；
- 分类阈值直接引用生产常量 `CRITICAL_OCCLUSION_EXCLUDE_RATIO = 0.10`，未新增阈值。

> 静态遮挡是几何射线测量，不是像素级遮挡；本次只用于扫描分类，不改变生产证据规则。

### 8.3 投影质量

记录并输出：bay03 角点 in-frame 数、critical in-frame 数/比例、投影 bbox、
投影宽高像素、critical 投影面积、可见 critical 面积、是否被画面截断。
唯一使用的硬阈值是生产 `image_quality._MIN_ROI_SIDE = 8 px`；本次没有任何候选
因该阈值被排除（`INSUFFICIENT_PROJECTION = 0`）。

### 8.4 视图独立性

- 先按生产 `_views_are_related` 规则（距离 ≤0.5 m 且 yaw/pitch 差 ≤8°）分组；
- 再按相机相对 bay03 的方位扇区（45°）和距离分桶，给出真正有区分度的观察族；
- 明确说明：间距 0.5 m 以上的连续位置不应被当作多个独立实验。

---

## 9. 候选总数与分类

| 分类 | 数量 |
|---|---:|
| 候选总数 | **1515** |
| 有效位姿（非 INVALID） | 704 |
| `GEOMETRICALLY_OCCLUDED` | 207 |
| `OUT_OF_FOV` | 166 |
| `INSUFFICIENT_PROJECTION` | 0 |
| `CAMERA_COLLISION` | 25 |
| `INVALID_CAMERA_POSE` | 811 |
| `GEOMETRICALLY_FEASIBLE` | **306** |
| `UNKNOWN` | 0 |

失败原因分布（一个候选可有一个主因）：

| 原因 | 数量 |
|---|---:|
| camera_above_measured_ceiling | 275 |
| no_orientation_frames_all_bay_corners | 166 |
| camera_inside_bay03_polygon | 156 |
| height_outside_declared_scan_range | 152 |
| no_garage_floor_below_candidate | 150 |
| dynamic_car_occlusion_above_production_gate | 122 |
| critical_region_occluded (combined/static ≥ 0.10) | 85 |
| camera_inside_bay11_polygon | 78 |
| horizontal_collision_within_clearance | 23 |
| camera_inside_static_collision_proxy | 2 |

说明：

- 811 个 INVALID 中，大部分位于车位内部、墙外/无地面、天花板上方或声明高度之外；
  这是有限扫描空间的物理/几何边界，不是扫描失败。
- 207 个 OCCLUDED 中，122 个仅凭动态车辆遮挡就已 ≥10%，无需静态测量；
  85 个在加入静态几何后 combined ≥10%。
- 320 个位置先通过 96 点静态筛查并全部进入全量测量；另对 3 个 near-threshold
  位置做了全量测量（共 323 个位置全量）。全量后 306 个保持 FEASIBLE，17 个被改判
  OCCLUDED（其中 14 个来自 provisional feasible，3 个来自 near-threshold）。
- **306 个 FEASIBLE 全部完成 960 点全量静态测量，无“仅筛查未确认”的可行候选。**

---

## 10. GEOMETRICALLY_FEASIBLE 候选

306 个 confirmed feasible 的统计：

| 指标 | 值 |
|---|---|
| 数量 | 306（ring 107 + ring_refined 199） |
| 在历史车载包络内 | **0** |
| 距 W6 ego 水平距离 | 9.06 – 24.03 m |
| 距 bay03 中心 | 4.0 – 12.0 m |
| 高度（相对生产 floor） | 1.25 – 3.0 m |
| 相机方位扇区（bay03→相机） | 0°: 67；180°: 9；225°: 118；270°: 58；315°: 54 |
| combined occlusion 最小/中位/最大 | 0.0 / 0.013542 / 0.09375 |
| static occlusion 最大值 | 0.09375 |
| dynamic occlusion | **全部为 0.0**（bay11 车辆不在任何可行视角的视线上） |

解读：

- **东侧族（方位 0°，67 个）**：相机位于 bay03 入口以东的主通道，x≈-2.9…2.5，
  y≈-21.1…-18.0，向西/西南看。这是车辆接近 bay03 时最自然的观察方向。
  bay11 车辆位于目标北侧，不在该视线上。
- **南/西南族（225°/270°/315°，230 个）**：相机位于 bay03 以南/西南的通道，
  x≈-14.5…-5.3，y≈-32.7…-21.8，向北/东北看。bay11 车辆在目标后方，不遮挡。
- **180° 扇区（西—西南，9 个）**：x≈-14.5…-13.7，y≈-25.3…-24.7，位于 bay03
  西南角附近，视线同样绕过车辆；按方位它更接近“西南”，只是被 45° 分桶归入 180° 扇区。
- 所有可行位置都要求相机离开 W6 所在位置；没有任何一个在历史车载安装包络内。

---

## 11. 最佳候选位置与朝向

### 11.1 全局最佳（combined = 0）

| 字段 | 值 |
|---|---|
| candidate index | 200010（refined） |
| 位置 | `(-12.0811, -24.8262, 8.28)` |
| yaw / pitch / roll | `63.0001° / -32.2679° / 0°` |
| 距 bay03 中心 | 4.5 m |
| 距 W6 ego | 16.48 m |
| 高度 | 2.5 m above floor |
| dynamic / static / combined | 0.0 / 0.0 / **0.0** |
| bay03 角点 in-frame | 4/4 |
| critical in-frame | 960/960 |
| 投影 critical 面积 | 158,663 px² |
| 图像 | `camera_images/feasible_0_200010_f791607.png` |

### 11.2 东侧最佳（最接近自然接近方向）

| 字段 | 值 |
|---|---|
| candidate index | 200161（refined） |
| 位置 | `(-2.5, -21.14, 7.53)` |
| yaw / pitch / roll | `180.0° / -18.353° / 0°` |
| 距 bay03 中心 | 7.0 m |
| 距 W6 ego | 11.54 m |
| 高度 | 1.75 m above floor |
| dynamic / static / combined | 0.0 / 0.014583 / **0.014583** |
| 静态遮挡来源 | bay03 西端低矮挡车器（14/960 采样点） |
| bay03 角点 in-frame | 4/4 |
| critical in-frame | 960/960 |
| 投影 critical 面积 | 88,692 px² |
| 图像 | `camera_images/feasible_1_200161_f791615.png` |

### 11.3 南侧最佳

| 字段 | 值 |
|---|---|
| candidate index | 405（ring） |
| 位置 | `(-8.3353, -25.4867, 8.28)` |
| yaw / pitch / roll | `97.0001° / -24.2678° / 0°` |
| 距 bay03 中心 | 4.5 m |
| 距 W6 ego | 15.92 m |
| 高度 | 2.5 m above floor |
| dynamic / static / combined | 0.0 / 0.007292 / **0.007292** |
| 图像 | `camera_images/feasible_2_405_f791623.png` |

### 11.4 其他方位最佳

| 扇区 | 位置 | yaw/pitch | combined | 距 bay03 | 距 ego |
|---|---|---|---:|---:|---:|
| 180° | (-13.7132, -24.6753, 7.53) | 48.0° / -21.0894° | 0.007292 | 5.50 m | 17.10 m |
| 315° | (-5.2574, -25.3826, 8.28) | 135.0° / -26.6823° | 0.007292 | 6.00 m | 15.48 m |

### 11.5 W6 车载包络最佳（仍不可行）

| 字段 | 值 |
|---|---|
| local offset | `(2.4, 3.0, 2.8)`（历史包络的极端角点） |
| world pose | `(-1.5835, -11.4334, 8.5936)`，yaw -129.2°，pitch -10.5925° |
| dynamic / combined | **0.214583 / 0.214583** |
| 结论 | 远超 0.10，且静态几何只会增加遮挡 |

W6 包络内 **0/103** 个候选的动态遮挡低于 0.10；历史 8 视角为 0.23125–0.5125。
因此 **不存在 W6 车载相机安装位姿能在现有证据门下证明 bay03 VACANT**。

---

## 12. 视图独立性

- 按生产 `_views_are_related`（≤0.5 m、≤8°）分组，306 个 confirmed feasible 形成
  145 个“组”。
- **但 145 不是 145 个独立观察。** 相机位置在通道内连续分布，0.5 m 网格上的
  相邻位置被生产规则判为不同组；它们共享几乎相同的遮挡路径。
- 按相机相对 bay03 的方位扇区，真正有区分度的观察族是：
  1. **东侧族**（方位 0°，67 个）：从主通道向西看，最接近车辆接近 bay03 的方向；
  2. **南/西南族**（180°/225°/270°/315°，共 239 个）：相机位于 bay03 的南、西南、
     东南及西—西南侧通道，向北/东北/东看；
  3. 两族之间是连续过渡，不是离散的多个独立实验。
- 两种方向的共同点：bay11 车辆都不在“相机→bay03 critical 区域”的视线上；
  不同点主要是相机方位、距离和投影面积。若用于生产，应把它们视为
  **“东侧观察”和“南侧观察”两类视角**，而不是 306 个独立证据。

---

## 13. 必要的相机图像

共 4 张静态图像，全部由临时相机渲染，未交给任何模型：

| 文件 | 对应 | 说明 |
|---|---|---|
| `camera_images/historical_v_high_scene_check_f791599.png` | REAL-01 v_high 位姿 | 场景复现检查；与原始 raw 图对照一致 |
| `camera_images/feasible_0_200010_f791607.png` | 全局最佳 | 从 bay03 西南侧观察；目标车位完整可见 |
| `camera_images/feasible_1_200161_f791615.png` | 东侧最佳 | 从 bay03 东侧主通道向西看；目标车位完整可见 |
| `camera_images/feasible_2_405_f791623.png` | 南侧最佳 | 从 bay03 南侧观察；目标车位完整可见 |

每张图记录：

- 请求的 Camera Transform；
- 实际相机 Transform；
- frame id、宽高、FOV；
- PNG sha256；
- 渲染前后 ego 与 bay11 车辆 Transform 对比（全部未变化）。

人工检查：

- 东侧图（feasible_1）中 bay03（“03”地面标记）完整可见，地面无车辆，bay11 的
  Dodge Charger 位于目标北侧、不在目标内部；
- 南侧/西南侧图中 target 区域同样可见；
- 图像亮度、清晰度正常，未出现遮挡或过暗；
- 人工观察只用于核实几何结论的视觉合理性，**不代替正式证据门**。

证据：`camera_images/images.json`。

---

## 14. 测试结果

```text
tests/vln/test_observability_scan.py            27 passed
tests/vln/test_spatial_occlusion.py
tests/vln/test_binding_recovery.py
------------------------------------------------
62 passed in 0.88s
```

覆盖：

- 相机位姿合成（复现 8 个历史 world transform）；
- 投影与生产 `project_point` 逐点一致（1e-9）；
- critical 采样与生产 critical 区域一致（960 点，z offsets 0.05/0.45/0.85，inset 0.35）；
- dynamic critical ratio 与生产 `assess_local_occlusion` 完全一致；
- 分类顺序与阈值（INVALID / COLLISION / OUT_OF_FOV / INSUFFICIENT_PROJECTION /
  UNKNOWN / OCCLUDED / FEASIBLE）；
- 视图相关性规则与生产 `_views_are_related` 一致；
- 环状扫描空间边界、数量（1152）和确定性；
- 分层抽样与 CSV/JSON 序列化。

完整输出：`docs/evidence/post-04-01-geo-01/test_results.txt`。

---

## 15. 车辆状态未改变的证据

- 场景设置只调用一次 `VehicleControl(throttle=0, brake=1.0, steer=0)` 驻车；
  全 run 没有 throttle/steer 运动指令，没有 `parking.move`，没有 `carla.execution`。
- 渲染前后 ego 与 bay11 车辆 Transform 对比（容差 0.02 m / 0.2°）：
  - 4 次渲染全部 `ego_unchanged=true`、`parked_unchanged=true`。
- 渲染只 tick 同步世界若干帧；ego 始终保持 brake，未施加任何运动。
- 证据：`camera_images/images.json`、`run_result.json` 的
  `safety.vehicle_control_commands`。

---

## 16. Taichu 未调用的证据

- 脚本 AST 检查：`forbidden_imports=[]`、`forbidden_calls=[]`、
  `model_or_kernel_code_path_present=false`。
- 实际导入仅包括 `carla`、`vln.carla.*`、`vln.nav.binding_recovery`（纯几何/常量）
  和标准库；没有 `vln.client`、`vln.vlm`、`requests`、`urllib`、`http`。
- 运行计数器：`model_calls=0`、`prompts_sent=0`。
- 运行前后进程快照：Taichu server PID **601261**（启动时间 2026-11-03 12:16:31）
  完全不变；未对其发起任何请求。
- 证据：`run_result.json` 的 `safety`、`runtime_trace.json`。

---

## 17. Kernel 未授权车辆运动的证据

- 未导入 `vln.client` / `HostClient` / `kernel_bridge` / `vln.ipc`。
- `kernel_motion_authorizations=0`、`parking_move_requests=0`、
  `carla_execution_requests=0`。
- 全 run 只有一次 `VehicleControl(brake=1.0)`；没有会话创建、上下文更新、
  授权事务或运动命令。
- 证据：`run_result.json` 的 `safety`，以及 `runtime_trace.json` 的事件列表。

---

## 18. 临时 Actor 清理

- 每个渲染相机在 `finally` 中 `stop()` + `destroy()`；
- 退出时 `cleanup_session` 销毁 ego、bay11 车辆并清扫所有 `vln_` 前缀 actor；
- 结果：
  - `leftover_vln_actors = 0`
  - `settings_restored = true`
  - `actors_before_count = 16` → `actors_after_count = 16`
    （16 个原有交通灯/spectator，无 ego、无 bay11 车、无相机）
- 说明：CARLA server 日志对 2 个已经移除的 sensor actor 各打印了一次
  `failed to destroy actor ... : std::exception`；最终 actor 快照中没有相机 actor，
  且 `destroy_errors=[]`、`leftover_vln_actors=0`，清理结果以最终快照为准。
- 证据：`run_result.json` 的 `cleanup`、`runtime_trace.json`。

---

## 19. 当前结果能说明什么、不能说明什么

**能说明：**

- 在声明的有限空间内，bay03 的关键占用区域可以被几何上完全观测到；
- 遮挡是方向性的：W6 位于 bay11 车辆北侧，车体挡在视线中；从 bay03 东侧或南侧
  观察时车体不在视线上；
- W6 历史相机包络内不存在能把动态遮挡降到 10% 以下的安装位姿；
- POST-04-01-REAL-01 的 8 个视角复算与记录完全一致，扫描基于真实、可复现的几何。

**不能说明：**

- 不表示 Target Binding 一定能成功；
- 不表示模型能可靠识别/回答 bay03 为空闲；
- 不表示这些视角可以安全部署到真实车辆；
- 不表示 W6 场景在所有可能位置都不可观测（仅限声明的扫描空间和采样分辨率）；
- 不表示证据门、Prompt 或生产逻辑应当修改。

---

## 20. 实验限制与未验证事项

1. **静态几何是碰撞代理，不是视觉网格。** CARLA `cast_ray` 使用碰撞网格；历史
   v_high 相机（z=8.5934）落在顶部碰撞代理内部，短射线返回起点。真实图像仍可用
   （背face culling），因此当相机位于碰撞代理内部时，本次将静态测量标记为不可用；
   W6 结论不依赖静态测量：动态遮挡已达 21.46%–51.25%。
2. **静态射线的端点容差 0.12 m。** 距采样点 ≤0.12 m 的静态薄片遮挡会被视为可见；
   对 <10% 的阈值影响很小，但不是像素级精确。
3. **96 点筛查与 960 点全量。** 所有 306 个 FEASIBLE 都做了 960 点全量静态测量；
   207 个 OCCLUDED 中有 122 个仅凭动态遮挡判定，未做静态测量（静态只会更差）。
4. **图像质量门未做全量评估。** 306 个可行位置只验证了投影尺寸 ≥8 px 和 3 张
   代表性图像的视觉合理性；没有对全部位置计算亮度/动态范围/梯度等
   `image_quality` 硬门。`GEOMETRICALLY_FEASIBLE` 不等于 `image_quality=PASS`。
5. **FOV 仅使用 110°。** 生产还有 100° 视角；100° 下画面更窄，可行位置的
   角点是否全部入画需要逐位重算。本次未对 100° 全量复测。
6. **高度空间受天花板限制。** 环状空间声明 1.0–3.5 m，但大量位置被实测天花板
   排除（275 个 above ceiling）；实际可行高度为 1.25–3.0 m。
7. **场景是新 CARLA 会话。** actor id 与 REAL-01 不同；几何/位姿精确一致，但
   光照、帧号、其他默认 actor 的时间状态不可能逐帧相同。
8. **未做真实车辆运动。** 可行位置距 W6 9.06–24.03 m，均不在历史车载包络内；
   本扫描不评估车辆能否安全到达这些位置，也不评估通道占用/碰撞/交通。
9. **未调用模型。** 几何可行 ≠ 模型可识别 ≠ 证据门通过。本次不产生占用标签。

---

## 21. 下一步最小有效研发建议

按“最小改动、可验证、不放宽安全”排序：

1. **若必须保持 W6 单点 Binding：接受当前安全拒绝。**
   在历史车载包络内没有 <10% 动态遮挡的位姿，继续调整相机安装位姿不会改变结论；
   不应通过放宽 LOS/占用门来促成泊车。

2. **若允许改变观察时机（推荐的最小有效路径）：在车辆到达 bay03 东侧主通道后
   再做一次 Target Binding。**
   - 东侧代表位姿：`(-2.5, -21.14, 7.53)`，yaw `180°`，pitch `-18.35°`，
     dynamic 0、static 1.46%、combined 1.46%；
   - 该位置距 W6 约 11.54 m，接近现有 `w8 / park_entry` 接近段；
   - 需要新的车辆运动授权与 Kernel 执行；本次未授权、未移动。
   - 建议先做一次“到达该位姿后停止、重新 Binding、再继续”的端到端真实验证，
     并保持现有证据门不变。

3. **若希望 W6 不变、又不改任务顺序：部署独立固定相机。**
   在 bay03 东侧或南侧安装一个独立相机（如 `(-2.5,-21.14,7.53)` 附近），
   作为 Target Binding 的补充视角；这属于基础设施变更，需要另行评估安装、
   标定、遮挡和安全性。

4. **若继续研究几何：只对“东侧族”和“南侧族”各选 1–2 个代表位姿做正式图像质量
   与真实模型验证**，而不是把 306 个连续位置当作独立证据。验证时应记录模型输出、
   证据门结果与 Kernel 授权链，不能把本次几何结果当作 Binding 成功。

5. **不建议**为了在 W6 得到 PASS 而修改 critical 区域定义、降低 10% 阈值、
   使用 Ground Truth 占用或绕过统一证据门。

---

## 22. 证据目录

```text
docs/evidence/post-04-01-geo-01/
    environment.json              # branch/HEAD/status、CARLA、进程快照、AST 安全检查
    scene_check.json              # ego/bay11 与 REAL-01 的逐项对比
    scene_geometry.json           # bay03/bay11 多边形、采样、实测地面/天花、车辆几何
    historical_views.json         # 8 个历史视角记录值与复算值（delta 0.0）
    scan_config.json              # 扫描配置与生产阈值引用
    candidate_results.json        # 1515 个候选的完整记录
    candidate_results.csv         # 同一结果的扁平表
    scan_summary.json             # 分类统计、可行族、最佳位姿、独立性
    camera_images/
        images.json               # 4 张图与 Transform、hash、前后车辆状态
        historical_v_high_scene_check_f791599.png
        feasible_0_200010_f791607.png
        feasible_1_200161_f791615.png
        feasible_2_405_f791623.png
    test_results.txt              # 62 passed
    runtime_trace.json            # 事件时间线
    run.log                       # 运行日志
    run_result.json               # 本次运行总结果、安全块、清理块
```

结果报告：本文件 `docs/M1-VLN-AVP-POST-04-01-GEO-01-RESULT.md`。

---

## 23. 最终判定

| 项目 | 结果 |
|---|---|
| 场景精确复现 | **是**（ego 全 pose 一致；bay11 中心差 0.00005 m） |
| 历史 8 视角复算 | **是**（最大 delta 0.0） |
| 扫描边界/步长/候选数 | **已声明并记录**（1515 个候选） |
| 关键区域定义与生产一致 | **是**（960 点，0.25 m，inset 0.35 m，z 0.05/0.45/0.85） |
| 是否存在可行几何视角 | **是，306 个 confirmed feasible** |
| 是否在 W6 车载包络内 | **否，0/103** |
| W6 最佳动态遮挡 | **0.214583（21.46%）** |
| 全局最佳 combined | **0.0**（index 200010） |
| 东侧最佳 combined | **0.014583（1.46%）**（index 200161） |
| Taichu 调用 | **0** |
| Prompt | **0** |
| Kernel motion authorization | **0** |
| 车辆运动 | **0** |
| 临时 Actor 残留 | **0** |
| 世界设置恢复 | **是** |
| 最终分类 | **`PASS_GEOMETRIC_FEASIBLE`（有限扫描范围内）** |

**一句话结论：**

> 在 `cap08c02_reference_w6` 场景中，bay03 的关键占用区域并非几何不可观测；
> 从 bay03 东侧主通道或南侧通道观察可以完全避开 bay11 停放车辆的遮挡。
> 但在 W6 的历史车载相机包络内不存在可行视角，因此 W6 单点 Target Binding
> 的失败是“视点方向 + 邻车遮挡”问题，而不是放宽证据门可以解决的问题。
