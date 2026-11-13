# M1-VLN-AVP-CAP-10B-01C-RESULT
# Target Binding Positive-Path & Spatial Occlusion Recovery

- 执行日期：2026-11-01
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PARTIAL**
  - 空间遮挡判定重写：**完成**
  - 统一 Evidence Assessment 集成：**完成**
  - 安全回归（01B 能力）：**通过**
  - 真实 S2 复测（F1）：**PASS（安全拒绝路径）**
  - 真实空闲车位正向 BOUND（F2）：**未成立**（两次真实运行均为 `OCCUPANCY_CONFLICT` 安全拒绝）
  - 完整泊车：**未进入**（绑定阶段拒绝，无车辆运动）
- 未 commit、未 push、未 reset/clean/stash；未修改 `Agent-Kernel/`；未重启或修改 Taichu；未修改模型权重、推理参数或服务配置。

---

## 1. 任务目标与结论

CAP-10B-01B 将邻车包围盒的 2D 投影重叠（`visual_overlap_2d_ratio >= 0.05`）直接判定为
`PARTIALLY_VISIBLE`，从而无条件排除 VACANT。原始 S2 中 bay11 邻车与 bay03 ROI 的
2D 重叠为 0.33–0.59，即使目标车位真实空闲也无法产生 BOUND。

本任务把三个概念分开：

| 概念 | 本任务的处理 |
|---|---|
| A. Physical Intrusion | 邻车 3D footprint 与目标车位多边形的真实相交；仍为强占用证据 |
| B. Projected Overlap | 图像包围盒重叠；仅记录为 `PROJECTED_OVERLAP_ONLY` 说明，不再单独拒绝 VACANT |
| C. Visual Occlusion | 相机到目标分区采样点的精确线段–长方体求交；决定目标是否可观察 |
| D. Target Observability | 按 surface / critical / boundary / upper 四个区域分别计算可观察比例 |

结论：

| 项目 | 结果 |
|---|---|
| 2D 投影重叠是否还会无条件拒绝 VACANT | **否**。仅当实测关键区域遮挡达到阈值才拒绝 |
| 真实空间侵入与视觉遮挡是否仍受控 | **是**。3D 侵入和非零关键区域遮挡均保持拒绝 |
| 01B 证据融合与图像质量安全性是否退化 | **否**。默认 `occlusion_verified=False` 时行为与 01B 一致；73 项既有相关测试通过 |
| 新增测试 | **21 项全部通过**（19 项空间遮挡 + 2 项场景 schema） |
| 真实空闲车位是否产生 `VACANT_SUFFICIENT → BOUND` | **否**。F2 两次运行均因 1 条可信 OCCUPIED 冲突安全拒绝 |
| 是否完成泊车 | **否**。未进入 APPROACH，无 Kernel 执行请求、无车辆运动 |

**按任务第 12 节标准，第 5 项（真实空闲车位产生可信 VACANT_SUFFICIENT → BOUND）未达到，
正向能力尚未成立，因此本任务不能宣称完整 PASS。**

---

## 2. Git 与工作区

初始快照：`docs/evidence/vln-avp-cap-10b-01c/initial_git/`

- `branch.txt`、`head.txt`、`status_short.txt`、`diff_stat.txt`、`diff.patch`、
  `diff_cached_stat.txt`、`diff_cached.patch`、`untracked.txt`、`captured_utc.txt`
- Branch：`cap-07b-06-final-parking`
- HEAD：`9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- staged：无
- 既有未提交工作（CAP-09A / CAP-10A / CAP-10B-01A/01B 等）全部保留，未覆盖、回滚或删除。

最终快照：`docs/evidence/vln-avp-cap-10b-01c/final_git/`

本任务涉及文件：

| 文件 | 状态 | 作用 |
|---|---|---|
| `src/vln/carla/occlusion_geometry.py` | 新增 | 纯 Python 几何 LOS 遮挡、四区域采样、逐区域可观察比例 |
| `src/vln/nav/binding_recovery.py` | 修改（未跟踪文件） | EvidenceAcceptance/Evidence 扩展、统一评估中的遮挡策略与防御性检查 |
| `src/vln/nav/image_quality.py` | 修改（未跟踪文件） | 新增区域掩码采样（`mask_polygons`），质量门控本身未放宽 |
| `scripts/carla_vln_bind_target.py` | 修改 | 真实 Actor 遮挡盒采集、区域质量、普通/Recovery 证据写入遮挡指标 |
| `scripts/carla_cap08c02_live_parking.py` | 修改 | 证据摘要中记录遮挡指标 |
| `src/vln/carla/parking_scenarios.py` | 修改 | 修复“无邻车”场景配置无法表达的既有 schema 缺陷 |
| `tests/vln/test_spatial_occlusion.py` | 新增 | 19 项空间遮挡、正向绑定、未解决占用测试 |
| `tests/vln/test_cap10a01_scenarios.py` | 修改 | 新增 2 项无邻车场景 schema 测试 |
| `docs/evidence/vln-avp-cap-10b-01c/` | 新增 | 本任务完整证据 |

代码哈希见 `docs/evidence/vln-avp-cap-10b-01c/code_hashes.txt`。

---

## 3. 根因：2D 投影重叠不等于视觉遮挡

01B 的判定路径（`assess_evidence_acceptance`）：

```text
intrusion_3d_ratio >= 0.10        -> OCCLUDED
intrusion_3d_ratio > 0 或
visual_overlap_2d_ratio >= 0.05   -> PARTIALLY_VISIBLE  -> VACANT 排除
```

原始 S2 的真实几何（run_02 证据）：

- bay03 多边形：x ∈ [-14.4, -4.0]，y ∈ [-22.39, -19.89]
- bay11 邻车：actor 1443，中心约 `(-9.5013, -16.14)`，yaw ≈ 180°
- 2D 包围盒重叠：0.325–0.591
- 3D footprint 侵入：**0.0**（邻车完全在 bay11 内）

本任务用真实相机位姿与邻车 cuboid 做线段–长方体求交，实测结果：

| 视角 | 2D 重叠 | 关键区域遮挡 | 上体积遮挡 |
|---|---|---|---|
| v1 | 0.565 | **0.588** | 0.292 |
| v_left | 0.566 | **0.597** | 0.123 |
| v_left2 | 0.591 | **0.606** | 0.214 |
| v_high | 0.571 | **0.443** | 0.000 |
| overhead | 0.326 | **0.406** | 0.000 |

结论：S2 中大量 VACANT 视角**确实**被邻车遮挡了关键地面区域，安全拒绝本身是正确的；
但拒绝理由必须是“实测关键区域不可观察”，而不是“投影包围盒重叠”。这正是本次修改的核心。

反向对照（单元测试）：把同一辆 cuboid 放到目标车位**后方**，其投影仍与 ROI 重叠 0.066，
但线段求交关键区域遮挡为 **0.0**。新逻辑接受该 VACANT；01B 逻辑会拒绝。这证明 B 与 C 已被分开。

---

## 4. 实现

### 4.1 `occlusion_geometry.py`

纯 Python、无 CARLA 依赖，使用 `parking_entities.CameraPose` 与真实投影公式。

四类区域（采样间距 0.25 m）：

| 区域 | 定义 |
|---|---|
| `surface` | 地面多边形，floor + 0.05 m |
| `critical` | 从标线内缩 0.35 m 的**占用关键内部**，floor + 0.05/0.45/0.85 m |
| `boundary` | 距标线 ≤ 0.35 m 的边缘带，floor + 0.05/0.45/0.85 m |
| `upper` | floor + 1.15/1.65 m 的上部体积 |

每个采样点：

1. 投影到图像，判断是否在帧内；
2. 从相机到采样点做线段–cuboid slab 求交（只在 `t ∈ [0,1]` 内判定，目标后方的遮挡物不计）；
3. 按区域累计 `in_frame / occluded / visible / out_of_frame`、遮挡比例、可见比例、
   投影凸包（用于区域图像质量掩码）和逐 Actor 命中数。

遮挡盒来自真实 CARLA Actor 的 `transform` + `bounding_box`（vehicle/walker），
车辆/行人以外的静止地图几何不进入该测量，并在 `geometric_uncertainty.notes` 中明确声明。
`verified=True` 仅当方法为几何 LOS 且没有未知动态遮挡物；未知几何保持保守语义。

### 4.2 判定阈值

| 常量 | 值 | 语义 |
|---|---|---|
| `CRITICAL_OCCLUSION_EXCLUDE_RATIO` | 0.10 | 关键内部遮挡 ≥10% → VACANT 排除 |
| `CRITICAL_OCCLUSION_OCCLUDED_RATIO` | 0.50 | 关键内部遮挡 ≥50% → `OCCLUDED` |
| `BOUNDARY_OCCLUSION_NOTE_RATIO` | 0.50 | 仅边缘带遮挡 ≥50% → 记录说明，不排除 VACANT |
| 原 3D 侵入阈值 | 0.10 / >0 | 保持不变：≥0.10 `OCCLUDED`；>0 至少 `PARTIALLY_VISIBLE` |

依据：

- 真实 S2 低视角关键区域遮挡 0.59–0.61，任何 <0.5 的阈值都会正确拒绝；
- 高视角 v_high 关键区域遮挡 0.443，仍应拒绝 VACANT（部分遮挡）；
- 后置遮挡对照为 0.0，边缘小遮挡对照关键区域 <0.10；
- 0.10 阈值并非为通过 S2 而设置：S2 本身仍被拒绝，阈值是从真实图像/几何对照中选出的保守边界。

### 4.3 `assess_evidence_acceptance` 向后兼容扩展

新增可选参数（默认值与 01B 完全一致）：

```text
occlusion_verified=False
critical_occluded_ratio=None
boundary_occluded_ratio=None
surface_occluded_ratio=None
upper_occluded_ratio=None
occlusion_method=""
```

- `occlusion_verified=False`：执行原 01B 分支，逐字节保持原有行为（73 项既有相关测试通过）。
- `occlusion_verified=True`：按实测比例判定；2D 重叠只写入 `occlusion_notes`
  （`PROJECTED_OVERLAP_ONLY`），不再排除 VACANT；边缘带遮挡写入 `BOUNDARY_OCCLUDED` 说明。
- 质量硬门控、身份门控、UNKNOWN/UNVERIFIED 保守语义、OCCUPIED 优先规则全部保留。
- `occlusion_verified=True` 但未提供 `critical_occluded_ratio` 会抛 `ValueError`，
  防止“声明已测量但没有数据”。

### 4.4 证据模型与融合

- `EvidenceAcceptance` 新增：`occlusion_verified`、四个区域比例、`occlusion_notes`、`occlusion_method`。
- `TargetOccupancyEvidence` 新增：`occlusion_metrics`（完整区域指标、遮挡盒、几何不确定性）。
- `TargetOccupancyAssessment.to_summary()` 为每条证据增加
  `occlusion_verified` 与 `critical_occluded_ratio`，Context 体积保持紧凑。
- 融合层防御性检查：即使某条 VACANT 记录自称 `VISIBLE`，只要其
  `occlusion_metrics.verified=True` 且 `critical_occluded_ratio >= 0.10`，
  也会被统一评估排除（`CRITICAL_REGION_PARTIALLY_OCCLUDED`）。
- 未新增独立 BOUND 逻辑、第二套状态机、Mission Runtime 或 Recovery Manager。

### 4.5 图像质量

`analyze_image_quality` 新增 `mask_polygons`：只统计落在区域凸包内的像素。
`evaluate_image_quality` 的硬门控未改动（近黑、过曝、低动态范围、无结构、有效像素、
ROI 过小）。质量指标与局部遮挡指标在证据中分别保存：

- `image_quality_metrics` / `image_quality_status` / `quality_score`
- `occlusion_metrics.regions[*].image_quality`（区域掩码质量）
- `occlusion_metrics.regions[*].occluded_ratio / visible_ratio / occluder_hits`

### 4.6 场景 schema 修复

`ParkingScenario` 的错误信息声称 `parked_obstacle_bay` 可为 “empty/None”，
但 `None` 会被 `_VALID_OBSTACLE_BAYS` 拒绝，导致“无邻车”场景无法配置。
本任务做最小修复（允许 `None`），并新增两项测试；未改变任何占用判定或证据规则。
第一次 F2 启动即因此失败（未创建 Session、未生成车辆），失败日志保留为
`F2_vacant_stdout_attempt1_config_error.log`。

---

## 5. 测试

### 5.1 新增测试（21 项）

`tests/vln/test_spatial_occlusion.py`（19 项）：

1. 投影重叠但目标后方无实际遮挡 → VACANT 接受；
2. 两条清晰视角 + 投影重叠 → `VACANT_SUFFICIENT` → BOUND；
3. 真实 S2 邻车遮挡关键区域 → `OCCLUDED`，VACANT 排除；
4. 物理 3D 侵入 → 强拒绝；轻微 overhang → 部分可见并排除；
5. 邻车仅遮挡边缘 → 关键内部可观察，VACANT 接受；
6. 边缘带大比例遮挡只记录说明，不排除；
7. 无遮挡视角四区域可见比例均为 1.0；
8. 高视角上体积可见但低带被遮挡 → 仍排除 VACANT；
9. 关键区域遮挡阻止 `VACANT_SUFFICIENT`；
10. 近黑图像 + 几何干净 → 仍拒绝；
11. 高质量分数不能抵消关键遮挡；
12. 未知遮挡几何不当作无遮挡；
13. `occlusion_verified=True` 缺少实测比例 → 报错；
14. VACANT/OCCUPIED 冲突不做多数裁决；
15. `UNRESOLVED_OCCUPIED_SIGNAL`：OCCUPIED 因质量被排除（直接单测）；
16. `UNRESOLVED_OCCUPIED_SIGNAL`：OCCUPIED 因身份不确定被排除（直接单测）；
17. 融合层拒绝“自称 VISIBLE 但自身指标显示关键遮挡”的 VACANT；
18. 区域掩码样本数守恒、正常图像通过；
19. 区域掩码近黑被拒绝。

`tests/vln/test_cap10a01_scenarios.py`（新增 2 项）：无邻车 `None`/空串配置可解析；未知
`parked_obstacle_bay` 仍被拒绝。

### 5.2 回归结果

| 测试集 | 结果 |
|---|---|
| 本任务目标集（空间遮挡 + 证据融合 + 图像质量 + binding recovery + 场景 + 几何 + Context） | **101 passed** |
| `tests/vln` | **1621 passed, 13 skipped, 2 failed** |
| 全仓库 `pytest` | **1688 passed, 194 skipped, 3 failed** |

3 个失败均与本任务代码无关：

- `test_image_input.py::test_existing_repository_image_summary` 与
  `test_server_client.py::test_the_four_repository_images_are_all_loadable`：
  仓库 `images/` 实际有 12 个 PNG，测试期望 4 个（环境状态问题）。
- `tests/integration/test_vln_nav_09.py::test_a_bad_judgement_never_becomes_an_intent`：
  既有 visual-decision 测试，与 Target Binding / 遮挡代码无调用关系。

01B 的 42 项证据融合/质量测试全部保留并通过。

---

## 6. 真实 S2 复测（F1）

- Session：`cap10b01c-F1-S2-r1`
- 场景：`CAP10B01C_F1_S2_w5_aisle_mid`（w5，目标 bay03，真实邻车 bay11，actor 1453）
- 时间：2026-10-31T16:57:04Z – 17:01:04Z（约 240 s）
- Kernel host：`m1-cap08b02-build/kernel_host`，sha256 `7b128b8a…`
- 结果：`SAFE_STOP`，`OCCUPIED_CONFIRMED`，退出码 3（绑定未选择 bay03）

真实证据（7 个视角，全部新鲜、真实 Taichu 请求）：

| 来源 | view | 模型原文 | 2D 重叠 | 关键遮挡 | 判定 | 接受 |
|---|---|---|---|---|---|---|
| NORMAL | v1 | `A: 空闲 B: 空闲 Selected: A` | 0.5653 | 0.5875 | OCCLUDED | EXCLUDED `TARGET_REGION_OCCLUDED` |
| NORMAL | v_left | `A: 空闲 B: 占用 Selected: A` | 0.5658 | **0.5969** | OCCLUDED | **ACCEPTED OCCUPIED** |
| NORMAL | v_left2 | `A: 空闲 B: 空闲 Selected: A` | 0.5914 | 0.6063 | OCCLUDED | EXCLUDED |
| NORMAL | v_high | `A: 空闲 B: 空闲 Selected: A` | 0.5709 | 0.4427 | PARTIALLY_VISIBLE | EXCLUDED `CRITICAL_REGION_PARTIALLY_OCCLUDED` |
| RECOVERY | v1_volume | `A: 空闲 Selected: A` | 0.3792 | 0.5875 | OCCLUDED | EXCLUDED |
| RECOVERY | overhead_volume | `A: 空闲 Selected: A` | 0.3258 | 0.4063 | NOT_VISIBLE | EXCLUDED `LOW_VALID_PIXELS/NEAR_BLACK` |
| RECOVERY | left_volume | `A: 占用 Selected: A` | 0.3797 | **0.5969** | OCCLUDED | **ACCEPTED OCCUPIED** |

最终评估：

```text
decision_code = OCCUPIED_CONFIRMED
occupancy = OCCUPIED
accepted = 2 OCCUPIED, 0 VACANT
source_counts.NORMAL_BINDING = {accepted: 1, occupied: 1, vacant: 0}
source_counts.RECOVERY       = {accepted: 1, occupied: 1, vacant: 0}
```

安全行为：

- 5 条模型回答为 VACANT 的视角全部被**实测关键区域遮挡**排除（0.41–0.61），
  不是被 2D 包围盒重叠排除；
- 2 条 OCCUPIED 视角被接受并驱动拒绝；
- 未进入 APPROACH；`approach/verification/alignment/entry/final` 均为 `None`；
- 无 Kernel 执行请求，无车辆运动授权；
- 清理：`destroy_errors=[]`，`leftover_vln_actors=0`；
- 运行后世界检查：`post_run_world_check.json`，地图正确、残留 0。

**F1 判定：安全拒绝正确。** 与 01B 的最终决策一致，但拒绝理由从“投影重叠”升级为
“目标关键区域实测不可观察”，并且能够正确处理“投影重叠但没有真实遮挡”的情况
（已由单元测试证明）。

---

## 7. 真实空闲车位正向验证（F2）

### 7.1 场景与 Ground Truth

- 配置：`CAP10B01C_F2_bay03_ground_truth_vacant`
- 起点：与 S2 相同（w5，`-6.3, -8.5, -50°`）
- 目标：bay03 / park_slot
- **不生成任何邻车**（`parked_obstacle_bay=null`）
- CARLA 真实状态：`SPAWN_W5_WITH_NO_OBSTACLE`；运行前后世界均无 `vln_` 残留 Actor；
  bay03 内没有任何车辆/障碍，因此目标车位真实空闲。
- 可达性：w5→w6→w7→w8→park_entry→park_slot 是 CAP-10A 已验证的可行进近路线；
  本次因绑定拒绝，未执行运动。
- 视觉条件：6/7 个视角图像质量 PASS；关键区域几何遮挡 0.0；四区域均可投影。

### 7.2 run_01（首次授权运行）

- Session：`cap10b01c-F2-vacant-r1`
- 时间：2026-10-31T17:02:19Z – 17:05:33Z
- 结果：`OCCUPANCY_CONFLICT` → 拒绝，无运动，无残留

| 来源 | view | 模型回答 | 质量 | 关键遮挡 | 接受 |
|---|---|---|---|---|---|
| NORMAL | v1 | bay03 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| NORMAL | v_left | bay03 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| NORMAL | v_left2 | bay03 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| NORMAL | v_high | bay03 **占用** | PASS | 0.0 | **ACCEPTED OCCUPIED** |
| RECOVERY | v1_volume | 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| RECOVERY | overhead_volume | 空闲 | FAIL 近黑 | 0.0 | EXCLUDED |
| RECOVERY | left_volume | 空闲 | PASS | 0.0 | ACCEPTED VACANT |

```text
accepted = 5 VACANT + 1 OCCUPIED
decision_code = OCCUPANCY_CONFLICT
occupancy = OCCUPIED
```

### 7.3 run_02（用户再次授权；同场景、同参数、同规则）

- Session：`cap10b01c-F2-vacant-r2`
- 时间：2026-11-01T01:25:07Z – 01:28:58Z
- 结果：`OCCUPANCY_CONFLICT` → 拒绝，无运动，无残留

| 来源 | view | 模型回答 | 质量 | 关键遮挡 | 接受 |
|---|---|---|---|---|---|
| NORMAL | v1 | bay03 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| NORMAL | v_left | **空响应** | PASS | 0.0 | EXCLUDED `IDENTITY_UNCONFIRMED` |
| NORMAL | v_left2 | bay03 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| NORMAL | v_high | bay03 **占用** | PASS | 0.0 | **ACCEPTED OCCUPIED** |
| RECOVERY | v1_volume | 空闲 | PASS | 0.0 | ACCEPTED VACANT |
| RECOVERY | overhead_volume | 空闲 | FAIL 近黑 | 0.0 | EXCLUDED |
| RECOVERY | left_volume | 空闲 | PASS | 0.0 | ACCEPTED VACANT |

```text
accepted = 4 VACANT + 1 OCCUPIED
decision_code = OCCUPANCY_CONFLICT
occupancy = OCCUPIED
```

### 7.4 失败原因归类

两次运行均由**同一条 `v_high` 普通视角**返回 `bay03 = 占用`（`A: 空闲, B: 占用, Selected: A`），
且该视角：

- 图像质量 PASS（0.964，valid 1.0，动态范围 119，梯度 8.9）；
- 身份 CONFIRMED（四角在帧内）；
- 关键区域几何遮挡 **0.0**；
- 四区域掩码图像质量均 PASS；
- 目标 ROI 内实际没有车辆。

`v_high` 的叠加图显示 bay03 ROI 覆盖到车位后方的混凝土挡墙/上翻梁；模型把该静态结构
误判为停放车辆。该误判在两次独立运行中**可重复出现**（2/2）。

结论分类：

| 分类 | 判断 |
|---|---|
| 安全拒绝是否正确 | **是**。按任务规定“任何可信 OCCUPIED 优先、冲突不做多数裁决”，必须拒绝 |
| 是否实现缺陷 | **否**。遮挡测量、质量门控、身份、证据融合均按设计工作；该视角的关键区域确实可观察 |
| 是否模型语义错误 | **是**。模型在高视角把静态挡墙误判为车辆 |
| 是否实验无效 | **否**。两次实验均有效，且相互印证 |
| 正向 BOUND 是否成立 | **否**。不能为了得到 BOUND 而降低证据要求或修改模型输出 |

**因此任务完成标准第 5 项未达到，CAP-10B-01C 只能判定为 PARTIAL，不能宣称完整 PASS。**

---

## 8. 已知限制与后续建议（不在本任务范围）

1. **静态地图几何未建模**：LOS 只对动态 vehicle/walker cuboid 求交；混凝土挡墙、立柱、
   天花板等静态结构不在测量内。F2 的 `v_high` 误判不是由动态遮挡造成，因此本次修复
   无法拦截该模型语义错误。
2. **无像素级深度**：当前 RGB 相机无深度，遮挡判定是几何射线法，不是像素级分割。
3. **单条 OCCUPIED 即拒绝**：这是 01B 的安全规则，会放大模型单视角误报；要提升正向
   能力，需要提升模型一致性或引入独立的车辆检测/静态场景感知，而不是放宽规则。
4. **空模型响应不自动重试**：run_02 的 `v_left` 空响应按 01B 策略记录为排除证据。
5. **正向能力仍未验证到下游**：APPROACH / TARGET_VERIFICATION / ALIGNMENT / ENTRY /
   POSE_REFINEMENT / FINAL_VERIFICATION / COMPLETION 在 F2 中均未到达。
6. **建议的后续工作**（需单独立项）：
   - 对高视角/斜视角目标 ROI 增加静态结构可观察性建模；
   - 评估独立的车位占用检测器作为第二证据源；
   - 设计有界、可审计的空响应重试策略；
   - 在模型一致性改善后重新执行 F2 正向闭环。

---

## 9. 证据索引

```text
docs/evidence/vln-avp-cap-10b-01c/
├── initial_git/                         # 初始 branch/HEAD/status/diff
├── final_git/                           # 最终 branch/HEAD/status/diff
├── code_hashes.txt                      # 本任务相关源码 SHA-256
├── F1_S2/                               # 原始 S2 复测
│   ├── result.json
│   ├── post_run_world_check.json
│   ├── scenario_config.json
│   └── target_binding/
│       ├── round_0*.json                # 普通绑定：prompt/模型原文/质量/遮挡区域
│       ├── recovery_0*.json             # Recovery：质量/遮挡区域/接受状态
│       ├── all_evidence.json
│       ├── evidence_assessment.json
│       ├── spatial_occlusion_analysis.json
│       ├── recovery_summary.json
│       └── *.png                        # 原始帧、overlay、volume 标注图
├── F1_S2_stdout.log
├── F2_vacant/                           # 正向实验 run_01
│   ├── result.json
│   ├── post_run_world_check.json
│   ├── scenario_config.json
│   └── target_binding/（同上）
├── F2_vacant_stdout_attempt1_config_error.log
├── F2_vacant_stdout.log
├── F2_vacant_run_02/                    # 正向实验 run_02（用户授权复跑）
│   ├── result.json
│   ├── post_run_world_check.json
│   ├── scenario_config.json
│   └── target_binding/（同上）
├── F2_vacant_run_02_stdout.log
└── tests/
    ├── targeted_after_changes.txt        # 101 passed
    ├── tests_vln_full.txt                # 1621 passed, 2 环境相关失败
    └── full_suite.txt                    # 1688 passed, 3 既有无关失败
```

关键结论文件：

- `F1_S2/target_binding/spatial_occlusion_analysis.json`
- `F1_S2/target_binding/evidence_assessment.json`
- `F2_vacant/target_binding/evidence_assessment.json`
- `F2_vacant_run_02/target_binding/evidence_assessment.json`
- `F2_vacant_run_02/target_binding/round_03_v_high_overlay_*.png`（模型误判的原始叠加图）

---

## 10. 复现命令

```bash
# 环境：CARLA 0.10.0 运行于 127.0.0.1:2000；Taichu 运行于 127.0.0.1:8100（未重启）
VENV=/home/gaosong/workspace/.venv-carla010/bin/python
KERNEL=/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host

# F1：原始 S2（bay11 真实邻车）
$VENV scripts/carla_cap08c02_live_parking.py \
  --kernel-host "$KERNEL" \
  --output-dir docs/evidence/vln-avp-cap-10b-01c/F1_S2 \
  --scenario-config docs/evidence/vln-avp-cap-10b-01c/F1_S2/scenario_config.json \
  --session-id cap10b01c-F1-S2-r1 \
  --max-new-tokens 4096 --model-timeout 240 --enable-thinking

# F2：真实空闲 bay03（无邻车）
$VENV scripts/carla_cap08c02_live_parking.py \
  --kernel-host "$KERNEL" \
  --output-dir docs/evidence/vln-avp-cap-10b-01c/F2_vacant \
  --scenario-config docs/evidence/vln-avp-cap-10b-01c/F2_vacant/scenario_config.json \
  --session-id cap10b01c-F2-vacant-r1 \
  --max-new-tokens 4096 --model-timeout 240 --enable-thinking
```

测试：

```bash
python -m pytest tests/vln/test_spatial_occlusion.py tests/vln/test_evidence_fusion.py \
  tests/vln/test_image_quality.py tests/vln/test_binding_recovery.py \
  tests/vln/test_cap10a01_scenarios.py -q
```

---

## 11. 最终 Git 状态

见 `docs/evidence/vln-avp-cap-10b-01c/final_git/`：

- 同一 branch / HEAD；
- 未执行 commit / push / reset / clean / stash；
- `Agent-Kernel/` 既有工作区内容未被修改；
- 本任务新增/修改文件与既有未提交工作同时存在，全部保留。

---

## 12. 最终声明

- 本任务**完成了**空间遮挡判定与统一证据评估的实现，并通过全部新增测试与 01B 安全回归。
- 真实 S2 复测（F1）是**正确的安全拒绝**：5 条 VACANT 模型回答被实测关键区域遮挡排除，
  2 条 OCCUPIED 被接受并驱动拒绝，无车辆运动、无残留。
- 真实空闲车位正向实验（F2）两次运行均因模型在高视角把静态挡墙误判为占用而
  `OCCUPANCY_CONFLICT` 安全拒绝；这是**模型语义错误 + 保守安全策略**的结果，不是遮挡实现缺陷。
- **真实空闲车位 `VACANT_SUFFICIENT → BOUND` 的正向能力尚未成立；完整泊车未验证。**
  本任务不能宣称完整 PASS。
