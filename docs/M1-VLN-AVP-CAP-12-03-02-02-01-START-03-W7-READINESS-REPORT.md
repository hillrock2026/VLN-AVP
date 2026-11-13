# M1-VLN-AVP-CAP-12-03-02-02-01 — START-03 / w7 场景准备度报告

任务性质：有限范围、只读、证据驱动的场景准备度调查。  
未修改生产代码、配置、历史 evidence；未执行 CARLA 车辆运动；未启动/停止 CARLA 或 Taichu 服务；未执行 Git 写操作。  
本报告是本次调查唯一新增文件。

## 0. 结论摘要

**最终判断：A. READY。**

历史 w7 低遮挡场景证据完整、可复现，当前生产 Binding 与历史记录兼容，可以直接复用现有配置 `configs/cap12_02_01_recovery_s4.json` 作为下一次完整泊车验证的起点，无需修改任何配置或生产阈值。

关键事实：

- w7 场景（含规范点、横向偏移点和 yaw -90）在 CAP-12 历史中共有 17 次真实 Binding 记录，**17/17 均至少获得 2 个 accepted VACANT 视图**；其中 15 次为 yaw -83（11 次规范点 + 4 次横向偏移点），均为 2/2 accepted、0 excluded。
- 规范 w7 起点上存在**两次未使用 validation endpoint override 的完整泊车 PASS**：`docs/evidence/vln-avp-cap-12-01-04b-real-01/S4_w7_short_aisle/run_01` 与 `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1`。
- 该运行的 Binding 关键遮挡比为 **0.032292 / 0.022917**，相对生产排除阈值 **0.10** 有 3.1–4.4 倍余量。
- 对照 START-02（w6，`-5.1, -9.9, yaw -75°`）的 8 个视图关键遮挡比为 **0.23125–0.5125**，8/8 被几何遮挡排除；差距来自真实视线几何，而不是不同的相机预设。
- 用当前生产 `assess_local_occlusion` 对证据中记录的真实相机位姿、bay03 多边形和 bay11 Charger 长方体只读复算，w7 两组比例逐位复现；w6 v_high 也逐位复现。当前代码与历史判定一致。
- 语义纠正：START-02 的 evidence 显示 **identity CONFIRMED、occupancy UNKNOWN、decision NO_ACCEPTED_EVIDENCE**。它不是 `IDENTITY_UNKNOWN`；把它与 `OCCUPIED_CONFIRMED` 混为一谈同样不成立。

---

## 1. 仓库状态

调查开始时记录，未做任何 Git 写操作：

| 项 | 值 |
|---|---|
| branch | `cap-07b-06-final-parking` |
| HEAD | `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| status | 大量既有未提交修改与未跟踪文件（含 `Agent-Kernel/`、`configs/`、`docs/evidence/`） |
| 本任务对 Git 工作区的影响 | 仅新增本报告文件 |

历史 w7 运行自身的 `result.json.git` 也记录为同一 HEAD、`worktree_clean=false`，与本仓库当前状态一致。

---

## 2. 找到的历史 w7 Episode

按 `scenario_config.start_node == "w7"` 递归扫描 `docs/evidence` 中所有 `result.json`，共找到 17 次真实 Episode。分组如下。

| 分组 | Episode | 结果 | Binding |
|---|---|---|---|
| 规范 w7 / yaw -83 / 无 override | `vln-avp-cap-12-01-02/S4_w7_feasibility` | SAFE_STOP（Approach） | 2 accepted / 0 excluded |
| 规范 w7 / yaw -83 / 无 override | `vln-avp-cap-12-01-03/S4_w7_endpoint_execution_r1` | SAFE_STOP（Approach） | 2 / 0 |
| 规范 w7 / yaw -83 / 无 override | `vln-avp-cap-12-01-03/S4_w7_endpoint_execution_r2` | SAFE_STOP（Approach） | 2 / 0 |
| 规范 w7 / yaw -83 / 无 override | `vln-avp-cap-12-01-03/S4_w7_endpoint_execution_r3` | SAFE_STOP（Target Verification） | 2 / 0 |
| 规范 w7 / yaw -83 / **无 override** | **`vln-avp-cap-12-01-04b-real-01/S4_w7_short_aisle/run_01`** | **PASS，PARKING_COMPLETED** | **2 / 0** |
| 规范 w7 / yaw -83 / **无 override** | **`vln-avp-cap-12-02-03/S4_w7_unforced_r1`** | **PASS，PARKING_COMPLETED** | **2 / 0** |
| 规范 w7 / yaw -83 / override | `vln-avp-cap-12-02-01/S4_w7_recovery_r1`…`r4` | SAFE_STOP（后续阶段） | 2 / 0 |
| 规范 w7 / yaw -83 / override | `vln-avp-cap-12-02-02/S4_w7_refinement_r1` | PASS，PARKING_COMPLETED | 2 / 0 |
| 偏移 w7 / yaw -83 / 无 override | `vln-avp-cap-12-03-01/start01_lateral_r1`…`r3` | SAFE_STOP（Approach） | 2 / 0 |
| 偏移 w7 / yaw -83 / override | `vln-avp-cap-12-03-01/start01_candidate_C_r1` | PASS，PARKING_COMPLETED | 2 / 0 |
| w7 / yaw -90 / 无 override | `vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility` | SAFE_STOP（Approach） | 2 accepted / 5 excluded |
| w7 / yaw -90 / 无 override | `vln-avp-cap-12-02-01/S6_w7_yaw90_r1` | SAFE_STOP（Approach） | 2 accepted / 5 excluded |

说明：

- 只有 `12-02-02`、`12-02-01 r1–r4`、`12-03-01 candidate_C` 使用了 `--validation-approach-endpoint`（`result.validation_approach_endpoint_override.enabled=true`）。
- **`12-01-04b-real-01` 与 `12-02-03` 是规范 w7 起点上无 override 的完整泊车 PASS**；后者使用当前 `5c98…` 配置，因此是本任务的核心证据。
- `12-03-01` 的三次 SAFE_STOP 发生在 Approach 终端收敛，不是 Binding 失败；其 Binding 同样 2/2 accepted。Approach 失败的具体原因见 `docs/M1-VLN-AVP-CAP-12-03-01-04-PHASE-1-ANALYSIS.md`（connector 末端曲率与 lookahead）。
- 偏移 w7 起点 `(-3.506, -11.609)` 的 Approach 风险高于规范点，本报告不把它作为首选。

---

## 3. 原始 evidence 文件路径

核心 w7 Episode：

- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/result.json`
- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/target_binding/binding_attempts.json`
- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/target_binding/round_00_v_high.json`
- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/target_binding/round_01_v_high_oblique.json`
- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/target_binding/round_00_v_high_raw_63480405.png`
- `docs/evidence/vln-avp-cap-12-02-03/S4_w7_unforced_r1/target_binding/round_01_v_high_oblique_raw_63480430.png`

对照 w6 START-02：

- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/result.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/all_evidence.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/evidence_assessment.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/recovery.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/recovery_summary.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/round_00_v_high.json` … `round_04_v_left2.json`
- `docs/evidence/vln-avp-cap-12-03-02/start02_w6_heading_r1/target_binding/recovery_00_v1_volume.json` … `recovery_02_left_volume.json`

其他 w7 approach/override 证据：

- `docs/evidence/vln-avp-cap-12-01-04b-real-01/S4_w7_short_aisle/run_01/result.json`（无 override 完整 PASS）
- `docs/evidence/vln-avp-cap-12-02-02/S4_w7_refinement_r1/result.json`
- `docs/evidence/vln-avp-cap-12-03-01/start01_lateral_r1|r2|r3/result.json`
- `docs/evidence/vln-avp-cap-12-03-01/start01_candidate_C_r1/result.json`

---

## 4. Spawn / Target / Obstacle 几何

### 4.1 节点与 aisle

节点来自 `src/vln/carla/waypoints.py:393-410`，边来自同文件 `413-422`：

| 节点 | (x, y) |
|---|---|
| w6 | (-5.1, -9.9) |
| w7 | (-4.2, -11.7) |
| w8 | (-3.9, -14.0) |
| w9 | (-4.0, -18.0) |

实测 aisle 段：

| 边 | 长度 | 朝向 |
|---|---:|---:|
| w5 → w6 | 1.8439 m | -49.399° |
| w6 → w7 | 2.0125 m | -63.435° |
| w7 → w8 | 2.3195 m | -82.569° |
| w8 → w9 | 4.0012 m | -91.432° |

- w6 的声明航向 `-75°` 与 w6→w7 切向 `-63.435°` 相差 **-11.565°**；w6 位于 aisle 转折处。
- w7 的声明航向 `-83°` 与 w7→w8 切向 `-82.569°` 只差 **-0.431°**；w7 位于近似直线的 aisle 段上。

### 4.2 Spawn

| 项 | 规范 w7（核心） | 偏移 w7（对照） | w6 START-02 |
|---|---|---|---|
| 配置 | `configs/cap12_02_01_recovery_s4.json` | `configs/cap12_03_01_start01_lateral.json` | `configs/cap12_03_02_start02_w6_heading.json` |
| config hash | `5c98d655…54b5` | `66b4818c…bfb14` | `60714c48…c51f6` |
| start_node / prev | w7 / w6 | w7 / w6 | w6 / w5 |
| spawn (x, y, z) | (-4.2, -11.7, 6.7) | (-3.506, -11.609, 6.7) | (-5.1, -9.9, 6.7) |
| spawn yaw | -83.0° | -83.0° | -75.0° |
| 实测 ego 原点 (z≈5.78 地面) | (-4.1985, -11.7017, 5.7882) | (-3.5028, -11.6099, 5.7932) | (-5.0997, -9.9013, 5.7848) |
| 实测 ego yaw | -83.0048° | -82.9927° | -75.0001° |

配置中的 `z=6.7` 是 spawn transform 的 z；车辆落到地面后 actor 原点 z≈5.788。地面高度常量 `FLOOR_Z = 5.78`（`scripts/carla_vln_bind_target.py:107`）。

### 4.3 Target bay03

来自 `src/vln/carla/parking_verdict.py:55-65`：

- `BAY03_ID = "bay03"`，`slot_node_id = "park_slot"`
- 多边形：`(-4.0,-19.89) → (-14.4,-19.89) → (-14.4,-22.39) → (-4.0,-22.39)`
- 中心：`(-9.5, -21.14)`
- 车位朝向：`PARKING_SLOT_HEADING_RAD = math.pi`（180°）
- 开口在东侧 `x=-4.0`，开口中点 `(-4.0, -21.14)`

### 4.4 Obstacle：bay11 Charger

来自 `src/vln/carla/parking_verdict.py:70-78` 与运行证据：

- bay11 多边形：`(-4.0,-14.89) → (-14.4,-14.89) → (-14.4,-17.39) → (-4.0,-17.39)`
- bay11 中心：`(-9.5, -16.14)`
- 生成代码：`scripts/carla_vln_bind_target.py:1511-1546`，在 bay11 中心附近按固定顺序尝试 spawn，`yaw=180°`
- 证据中的真实长方体（`occlusion_metrics.occluders`）：
  - role_name：`vln_cap07a_parked_bay11`
  - type_id：`vehicle.dodge.charger`
  - center：`[-9.4923, -16.14, 6.5476]`
  - half_extents：`[2.503, 0.9405, 0.7702]`
  - z_min / z_max：`5.7684 / 7.3268`
  - 到 bay03 中心的平面距离：`5.0 m`
- **actor_id 不稳定**：不同运行分别为 1024、1037、1050、1057、1065、1073、1103。它是每次重新 spawn 的运行时 ID，不是场景常量；role_name、type_id、位姿和尺寸稳定。
- Charger 不与 bay03 多边形相交；它的作用是遮挡 bay03 的视线，而不是物理侵入 bay03。

### 4.5 相机与目标相对几何

生产 Binding 的前两个视图（`scripts/carla_cap08c02_live_parking.py:1085-1086`）：

```text
("v_high",         (2.4, 0.0, 2.8), -25.0, -55.0, 100.0)
("v_high_oblique", (2.4, 2.0, 2.8), -25.0, -55.0, 100.0)
```

两组场景使用**完全相同的当地偏移、pitch、yaw、fov**。世界相机位姿的差异只来自 ego 位姿：

| 视图 | w7 相机世界位姿 | w6 相机世界位姿 |
|---|---|---|
| v_high | (-3.9200, -14.0688, 8.6024), yaw -137.8094°, pitch -25.0023° | (-4.4810, -12.2097, 8.5934), yaw -129.9229°, pitch -24.8791° |
| v_high_oblique | (-1.9349, -13.8252, 8.6109), yaw -137.8094° | (-2.5491, -11.6921, 8.5933), yaw -129.9229° |

相对目标方位（由 evidence 的 `projected.bearing_deg` 与实测 ego/yaw 一致复算）：

| 场景 | 到 bay03 中心距离 | bay03 方位 | bay11 方位 |
|---|---:|---:|---:|
| w7 (-4.2,-11.7), yaw -83° | 10.826 m | -36.31°（相对 ego） | -57.05° |
| w6 (-5.1,-9.9), yaw -75° | 12.071 m | -36.38°（相对 ego） | -50.19° |

w7 相对 w6：ego 向 `(+0.9, -1.8) m` 移动（x 增加、y 减小，即向东南），朝向变化 `-8°`。v_high 相机因此向 `(+0.56, -1.86) m` 移动。目标在画面中的相对方位几乎不变（-36.3°），变化的是相机平移后视线与 bay11 Charger 长方体的相交关系。

---

## 5. Binding 原始证据分析

### 5.1 w7 规范起点：`12-02-03`（无 override，完整 PASS）

来源：`target_binding/binding_attempts.json`、`round_00_v_high.json`、`round_01_v_high_oblique.json`。

| 视图 | 模型输出 | 目标可见性 | 可观测性 | critical occlusion | acceptance |
|---|---|---|---|---:|---|
| v_high | `A: 空闲 / Selected: A` | VISIBLE | OBSERVABLE | 0.032292 | ACCEPTED |
| v_high_oblique | `A: 占用 / B: 空闲 / Selected: B` | VISIBLE | OBSERVABLE | 0.022917 | ACCEPTED |

- `normal_evidence` 2 条，`accepted_count=2`，`excluded_count=0`，`decision_code=VACANT_SUFFICIENT`，`occupancy=VACANT`。
- 两个视图的 `occluder_unknown=false`，`occlusion_method=geometric_line_of_sight_v1`。
- 唯一 occluder 是 bay11 Charger（actor 1037）。
- Identity 来自地图投影：`identity_status=CONFIRMED`；occupancy 来自真实模型答案。
- 第二个视图同时给出 bay11 `occupied`，与 bay03 `vacant` 一致，没有跨车位冲突。
- 由于在第二个视图后已达到 2 个独立 VACANT，生产循环提前结束；没有进入 recovery 视图。

同一会话随后完成全部 9 个阶段：

| 阶段 | 结果 |
|---|---|
| GOAL_UNDERSTANDING | ok |
| TARGET_BINDING | ok，bay03 / park_slot |
| APPROACH | ok，`goal_reached: distance=0.045 m, heading_error=-1.234°` |
| TARGET_VERIFICATION | ok，`TARGET_CONFIRMED`（2 个 recovery 视图） |
| ALIGNMENT | ok，`ALIGNMENT_COMPLETED` |
| ENTRY | `ENTRY_COMPLETED`，4 次 Kernel execution |
| POSE_REFINEMENT | `PARKING_POSE_READY`，2 次 Kernel execution |
| FINAL_VERIFICATION | `FINAL_PARKING_VERIFIED`，30/30 checks |
| COMPLETION | `PARKING_COMPLETED`，30/30 gate checks |

最终真实测量（`result.json.final.verifier.measurement`）：

- 到 bay03 中心：`0.0592 m`
- 航向误差：`2.1512°`
- boundary clearance：`0.160 m`
- obstacle clearance：`0.964 m`
- 碰撞：0（`entry_result.collision_events=[]`，`refinement.result.collision_events=[]`）
- 足迹在 bay 内：true

**这是完整泊车 PASS，不是“仅 Binding 成功”。**

独立复核：更早的 `12-01-04b-real-01/S4_w7_short_aisle/run_01`（2026-11-09 03:35 UTC，不同 session、不同 actor、不同 config hash `aa609995…`）同样使用生产 endpoint（`approach_endpoint_plan.validation_override=None`，endpoint `staging_s0.550_l+0.000`，`source=alignment_acceptance_envelope`）完成全部阶段。它的最终 verifier 测量与 `12-02-03` 逐位一致：`0.0592 m / 2.1512° / boundary 0.160 m / obstacle 0.964 m`。两次独立 session 的终端结果一致，支持规范 w7 起点的可重复性。

### 5.2 w6 START-02：`start02_w6_heading_r1`

来源：`target_binding/all_evidence.json`、`evidence_assessment.json`、`recovery_summary.json`。

- 5 个 normal 视图 + 3 个 recovery 视图，共 8 条证据。
- **8/8 全部 EXCLUDED**：6 条 `CRITICAL_REGION_PARTIALLY_OCCLUDED`，2 条 `TARGET_REGION_OCCLUDED + TARGET_NOT_VISIBLE`。
- critical occlusion 逐视图：

| 视图 | critical ratio | 排除原因 |
|---|---:|---|
| v_high | 0.260417 | CRITICAL_REGION_PARTIALLY_OCCLUDED |
| v_high_oblique | 0.23125 | CRITICAL_REGION_PARTIALLY_OCCLUDED |
| v1 | 0.5125 | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE |
| v_left | 0.475 | CRITICAL_REGION_PARTIALLY_OCCLUDED |
| v_left2 | 0.478125 | CRITICAL_REGION_PARTIALLY_OCCLUDED |
| v1_volume | 0.5125 | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE |
| v_high_recovery | 0.246875 | CRITICAL_REGION_PARTIALLY_OCCLUDED |
| left_volume | 0.475 | CRITICAL_REGION_PARTIALLY_OCCLUDED |

- 8 个视图的 occluder 均指向 bay11 Charger（本次运行 actor 1103），center `[-9.4923, -16.14, 6.5476]`，与 w7 完全同一几何。
- 模型本身对 bay03 的回答全部是“空闲”；其中 `v1` 把 bay11 也答成“空闲”，导致该视图 binding `ambiguous`。失败不是模型说“占用”，而是几何遮挡门不允许 VACANT 通过。
- 最终：`identity_status=CONFIRMED`，`occupancy=UNKNOWN`，`accepted_count=0`，`decision_code=NO_ACCEPTED_EVIDENCE`，`status=SAFE_STOP`。
- 未进入 Approach、Target Verification、Alignment、Entry、Refinement；没有 Kernel motion authorization；没有车辆运动；没有 PARKING_COMPLETED。
- `run.log` 的错误是 `live target binding did not select bay03/park_slot`。

### 5.3 语义纠正：START-02 不是 `IDENTITY_UNKNOWN`

`evidence_assessment.json` 明确记录：

```json
"identity_status": "CONFIRMED",
"occupancy": "UNKNOWN",
"decision_code": "NO_ACCEPTED_EVIDENCE"
```

5 个 normal 尝试中 4 个成功绑定 bay03，1 个（v1）ambiguous。因此：

- `IDENTITY_UNKNOWN`：**不成立**。
- `OCCUPIED_CONFIRMED`：**不成立**（没有任何 accepted OCCUPIED 证据）。
- `VACANT`：模型答案层面是 vacant，但**未被生产证据门接受**。
- `UNKNOWN`：这是 **occupancy 层面的 UNKNOWN**，不是 identity 层面。

本次失败的正确分类是：**occupancy evidence 因几何遮挡不足而 censored；identity 已确认**。

### 5.4 Binding 重复性

- 规范 w7 起点 `(-4.2,-11.7)`、yaw -83：11 次运行（12-01-02 S4、12-01-03 ×3、12-01-04B、12-02-01 ×4、12-02-02、12-02-03），全部 2/2 accepted、0 excluded。
- 偏移 w7 `(-3.506,-11.609)`、yaw -83：4 次运行（12-03-01 ×4），全部 2/2 accepted、0 excluded。
- w7 位置、yaw -90：2 次运行，均 2 accepted + 5 excluded（低视角被遮挡，但高视角已足够）。
- 合计 **17/17 w7 Binding 获得至少 2 个 accepted VACANT**。

---

## 6. w6 与 w7 场景差异表

| 对比项目 | START-02 w6 | 历史 w7（规范点） | 证据来源 |
|---|---|---|---|
| Spawn location | (-5.1, -9.9) | (-4.2, -11.7) | `configs/*.json`；`waypoints.py:403-404` |
| Spawn rotation | yaw -75.0° | yaw -83.0° | 同上 |
| 实测 ego yaw | -75.0001° | -83.0048° | `target_binding/round_00_*.json.ego_pose` |
| start_node / prev | w6 / w5 | w7 / w6 | `configs/*.json` |
| Target bay | bay03 | bay03 | `parking_verdict.py:55-65` |
| bay03 中心 | (-9.5, -21.14) | (-9.5, -21.14) | 同上 |
| Charger 位置 | bay11，center (-9.4923, -16.14, 6.5476) | 同左 | `occlusion_metrics.occluders` |
| Charger actor | 1103（本次运行） | 1037（本次运行） | 同上 |
| Charger 尺寸 | 2.503 × 0.9405 × 0.7702 half-extents | 同左 | 同上 |
| Normal views | 5（全部执行） | 2（第 2 个后满足，提前结束） | `binding_attempts.json` |
| Recovery views | 3（全部执行） | 0 | 同上 |
| critical occlusion | 0.23125–0.5125 | 0.022917–0.032292 | `evidence_assessment.json` |
| Accepted evidence | 0 | 2 | 同上 |
| Binding decision | NO_ACCEPTED_EVIDENCE / SAFE_STOP | VACANT_SUFFICIENT / bound | 同上 |
| Downstream stages | 未进入 | 9 阶段全部 PASS（12-02-03） | `result.json.stage_revisions` |

**w7 的优势来自更好的视觉观测几何，而不是不同的相机预设。**

理由：

1. 两次运行使用同一组 `(offset, pitch, yaw, fov)` 常量（`carla_cap08c02_live_parking.py:1085-1086`）。
2. bay03 的相对方位几乎相同（w6 -36.382°，w7 -36.318°），画面构图不是变化点。
3. 变化的是 ego 平移（w7 向东南约 0.9 m / 1.8 m），使高视角相机向东南移动约 0.56 m / 1.86 m。
4. 同一 Charger 长方体下，关键区域遮挡比从 0.260/0.231 降到 0.032/0.023。
5. 生产代码注释也记录了这一点：`carla_cap08c02_live_parking.py:1078-1084` 明确写道，两个高视角在有效 w7 起点为 0.02–0.03 critical LOS occlusion，而在 w6 仍然被遮挡。

---

## 7. 当前生产 Binding 兼容性

### 7.1 代码事实（以当前工作区为准）

| 机制 | 位置 | 事实 |
|---|---|---|
| 遮挡方法 | `src/vln/carla/occlusion_geometry.py:59` | `geometric_line_of_sight_v1`；对每个采样点做相机到长方体射线的 slab 测试 |
| 关键区域排除阈值 | `src/vln/nav/binding_recovery.py:161` | `CRITICAL_OCCLUSION_EXCLUDE_RATIO = 0.10` |
| 完全遮挡阈值 | `src/vln/nav/binding_recovery.py:162` | `CRITICAL_OCCLUSION_OCCLUDED_RATIO = 0.50` |
| 单条证据判定 | `src/vln/nav/binding_recovery.py:312` | `assess_evidence_acceptance(...)` |
| VACANT 接受条件 | `src/vln/nav/binding_recovery.py:441-455` | 必须 `VISIBLE + OBSERVABLE`；部分遮挡的 VACANT 一律排除 |
| 聚合判定 | `src/vln/nav/binding_recovery.py:890` | `assess_target_occupancy(...)`，要求独立 VACANT 视图达到 `min_views` |
| 视图表 | `scripts/carla_cap08c02_live_parking.py:1085-1091` | 5 个 normal 视图，高视角优先 |
| 提前结束 | `scripts/carla_cap08c02_live_parking.py:1184-1190` | VACANT + sufficient + 已绑定 bay03 时 break |
| recovery 视图 | `scripts/carla_cap08c02_live_parking.py:696-707` | 3 个 target-only 视图；`min_agreeing_vacant=2` |
| occluder 收集 | `scripts/carla_vln_bind_target.py:242-275` | 40 m 内所有 vehicle/walker 的实测长方体；不可读时保留保守 UNKNOWN |
| floor z / 体积高度 | `scripts/carla_vln_bind_target.py:107,121` | 5.78 m / 2.2 m |

关键语义：

- 图像质量 PASS 是必要条件，不是充分条件；质量分不能抵消几何遮挡。
- Identity 来自地图投影，occupancy 来自模型答案；两者分离。
- 遮挡比来自真实相机位姿和实测 occluder 长方体，不是 2D bbox 重叠。
- 该方法明确不是像素级方法；静态地图结构（柱子、墙）不作为 occluder 建模。这是生产方法的既定边界，不是本次调查引入的假设。

### 7.2 使用当前生产函数做只读复算

复算输入全部来自真实证据：

- 相机位姿：`target_binding/*.json` 中的 `camera_pose` / `camera.world_transform`
- bay03 多边形：`src/vln/carla/parking_verdict.py:59-63` 的 `BAY03_POLYGON`
- floor z：5.78
- Charger 长方体：证据中的 center、half_extents、z_min/z_max
- fov 100、1280×720
- 调用 `src/vln/carla/occlusion_geometry.py:579` 的 `assess_local_occlusion`

结果：

| 运行 / 视图 | 记录 critical | 复算 critical | 记录 boundary | 复算 boundary | 是否一致 |
|---|---:|---:|---:|---:|---|
| 12-02-03 v_high | 0.032292 | 0.032292 | 0.066667 | 0.066667 | 是 |
| 12-02-03 v_high_oblique | 0.022917 | 0.022917 | 0.050000 | 0.050000 | 是 |
| candidate_C v_high | 0.026042 | 0.026042 | 0.060000 | 0.060000 | 是 |
| candidate_C v_high_oblique | 0.015625 | 0.015625 | 0.043333 | 0.043333 | 是 |
| START-02 w6 v_high | 0.260417 | 0.260417 | 0.263333 | 0.263333 | 是 |
| START-02 w6 v_high_oblique | 0.23125 | 0.229167 | 0.223333 | 0.223333 | 否，Δ=0.002083 |

最后一行差异说明：证据摘录没有保存 occluder yaw/axes，且 `z_min/z_max` 与 `center ± half_extent` 有毫米级差异（5.7684/7.3268 对 5.7774/7.3178）；复算使用 `center ± half_extent` 和 `yaw=0`。该差异为 0.2 个百分点，不改变任何判定：0.229167 仍是 0.10 的 2.29 倍。

### 7.3 兼容性结论

- 当前生产函数在 w7 记录的真实相机位姿下逐位复现 0.032292 / 0.022917，说明历史 accepted 证据不是旧规则残留。
- w7 距 0.10 排除阈值有 3.1–4.4 倍余量；w6 超过阈值 2.3–5.1 倍。阈值不应调整，也不需要调整。
- 核心证据运行之后，相关生产文件未再修改：`occlusion_geometry.py`（2026-11-01）、`binding_recovery.py`（2026-11-01）、`target_view_selection.py`、`parking_entities.py`、`carla_vln_bind_target.py`（本地 2026-11-09 10:32–10:40）和 `carla_cap08c02_live_parking.py`（本地 2026-11-09 17:03）都早于 `12-02-03` 的本地开始时间（2026-11-09 18:25），也早于 `candidate_C`（2026-11-10 22:38）和 START-02（2026-11-11 12:38）。
- 结论：**w7 场景与当前生产 Binding 兼容。**

---

## 8. 配置复用调查

### 8.1 首选：直接复用 `configs/cap12_02_01_recovery_s4.json`

- 使用生产加载器 `ParkingScenario.from_path`（`src/vln/carla/parking_scenarios.py:188`）读取。
- 当前文件计算出的 `config_hash = 5c98d655f648f378abf8cfe69835dd282e0e7b4bbc01c6df51acbfcf423b54b5`，与 `12-02-01`、`12-02-02`、`12-02-03` evidence 中的 `scenario_config_hash` **完全一致**。
- 操作字段：`start_node=w7`、`start_previous_node=w6`、`start_yaw_deg=-83`、spawn `(-4.2,-11.7,6.7,-83)`、`target_bay=bay03`、`target_slot_node=park_slot`、`parked_obstacle_bay=bay11`、instruction 与 route 列表均与 evidence 一致。
- 配置中的 `description` 提到 CAP-12-02-01 的 validation-only terminal pose，但**配置本身不包含 endpoint override**；override 是命令行参数 `--validation-approach-endpoint`。`12-02-03` 的 `validation_approach_endpoint_override=null`，证明不带该参数时就是纯生产 endpoint 选择。
- 因此：**无需修改配置，可直接复用；运行时必须不要传 `--validation-approach-endpoint`。**

### 8.2 配置漂移检查

- `12-01-02` / `12-01-03` / `12-01-04B` 的 evidence 记录 hash `aa609995…`，其 `scenario_id` 为 `S4_w7_short_aisle`。当前 `configs/` 中没有 hash 对应的文件；但逐字段比较显示，除 `scenario_id` 与 `description` 外，spawn / target / obstacle / instruction / route 与 `5c98…` 配置**完全相同**。这是历史文件可追溯性缺口，不是操作参数漂移；其中 `12-01-04B run_01` 是一次无 override 的完整泊车 PASS。
- `12-03-01` 的偏移配置 `configs/cap12_03_01_start01_lateral.json` 当前 hash `66b4818c…` 与 4 次 evidence 一致，无漂移。
- START-02 w6 配置 hash `60714c48…` 与本次运行一致，无漂移。

### 8.3 其他 w7 配置

| 配置 | hash | spawn | 真实运行证据 |
|---|---|---|---|
| `configs/cap12_03_01_start02_longitudinal.json` | `5b52ac0d…` | (-4.148, -12.097), yaw -83 | 无 |
| `configs/cap12_03_01_start03_heading.json` | `42f05c6f…` | (-4.2, -11.7), yaw -74 | 无 |
| `configs/cap12_w7_yaw90_scenario.json` | `8c66052f…` | (-4.2, -11.7), yaw -90 | 有 yaw -90 证据，非本任务首选 |

- 这两个未运行的 w7 变体不能仅凭配置描述中的离线预检当作 READY；它们需要自己的真实 Binding/Approach 证据。
- 若下一次任务明确要求“新的起点姿态”，`longitudinal` 配置是最小风险的候选：它保持在 w7→w8 路线上（配置描述称 cross-track 0.0002 m），且不改变 target/obstacle。但在没有真实运行前，它不应被描述为已验证。
- 本任务不新增、不修改任何配置。

### 8.4 当前入口的强制参数

- `--scenario-config` 必须显式传入。否则入口使用 `DEFAULT_SCENARIO`（`scripts/carla_cap08c02_live_parking.py:160-184`），其 spawn 正是 w6 `(-5.1,-9.9,-75°)`，即本次 Binding 失败的 START-02 场景。
- spawn 以 `scenario.spawn` 为准（`scripts/carla_cap08c02_live_parking.py:2025-2028`），不是默认常量 `BINDING_SPAWN`。
- start node / previous / yaw 传给导航器（同文件 `1345-1347`）。

---

## 9. 未能确认的事项

1. **新 Episode 的模型答案**：Binding 的 VACANT 仍需真实 Taichu 对 bay03 回答“空闲”。历史上 w7 的 17/17 运行都给出了足够 VACANT，但新帧、新模型状态下的输出不能预先保证。
2. **像素级可见性**：`geometric_line_of_sight_v1` 是几何射线方法，不是像素级方法；静态柱子/墙体不作为 occluder 建模。生产门只对实测动态车辆/行人长方体负责。本报告不宣称像素级无遮挡。
3. **Charger actor ID**：每次运行重新 spawn，ID 会变化；可复现的是 role_name、type、中心、尺寸和固定 spawn 顺序，不是 actor ID。
4. **w6 oblique 复算差异**：0.23125 对 0.229167，原因是证据摘要缺少 occluder yaw 且 z 边界有毫米级差异；不影响 0.10 门限判定。
5. **运行时就绪状态**：调查时 127.0.0.1:2000（CARLA）与 127.0.0.1:8100（Taichu）均有监听，`m1-cap08b02-build/kernel_host` 存在；但世界内是否存在残留 `vln_` actor、模型健康状态和 Kernel host 连通性，必须在真实运行启动时由入口检查确认（入口在 `carla_cap08c02_live_parking.py:2017-2022` 会拒绝残留 actor）。
6. **本报告未执行**：没有运行 CARLA、没有调用 Taichu、没有生成新的 Binding 图像、没有验证新 Episode 的 Approach/Entry 结果。
7. **12-01-02/03/04B 的历史配置文件**：当前 `configs/` 没有 `aa609995…` 对应文件；已确认操作字段与 `5c98…` 相同，但原文件不可追溯。

---

## 10. 最终判断

**A. READY**

满足 READY 的全部条件：

- 历史 w7 场景证据完整：规范点 11 次 yaw -83 运行，全部 Binding 2/2 accepted；其中两次无 override 完整泊车 PASS。
- Spawn、目标和障碍物可复现：节点来自 `waypoints.py`，bay 多边形来自 `parking_verdict.py`，Charger 由固定 spawn 顺序生成，几何字段在 evidence 中完整记录。
- 当前生产 Binding 兼容性有充分证据：当前函数逐位复现 w7 遮挡比；阈值 0.10 未改变；w7 有 3.1–4.4 倍余量。
- 可以直接复用现有配置：`configs/cap12_02_01_recovery_s4.json` hash 与历史 evidence 完全一致。
- 没有发现阻止下一次真实运行的关键问题。

**建议：下一次 CAP-12-03-02-02 使用规范 w7 起点，而不是 w4 START-03。**

明确限制：

- 规范 w7 起点与 `12-02-03` 是同一场景（同一 config hash）。本次运行的价值是获得新的完整生产 Episode 与 trace，而不是新的几何场景。若必须使用新的起点姿态，应把 `cap12_03_01_start02_longitudinal.json` 作为单独的 readiness 任务，而不是直接混入本次完整泊车验证。
- 本判断不构成对真实车辆的验证；所有运动仍只允许发生在 CARLA。

---

## 11. 建议的下一次真实 CARLA Episode 参数

以下仅为建议参数，**本次未执行**。执行前需要独立车辆运动授权。

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP

/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08c02_live_parking.py \
  --scenario-config configs/cap12_02_01_recovery_s4.json \
  --session-id cap12-03-02-02-start03-w7-r1 \
  --output-dir docs/evidence/vln-avp-cap-12-03-02-02/start03_w7_r1 \
  --binding-recovery-max-views 3 \
  --binding-recovery-min-vacant 2 \
  --max-new-tokens 4096 \
  --model-timeout 240 \
  --experiment-group baseline
```

强制要求：

- **不要**传 `--validation-approach-endpoint`；必须让 `plan_approach_endpoint` 执行生产 endpoint 选择。
- **不要**省略 `--scenario-config`；否则会回退到 w6 默认场景。
- **不要**修改 `CRITICAL_OCCLUSION_EXCLUDE_RATIO` 或其他生产阈值。
- 保持 Memory 关闭（`--memory-enabled` 不传）。
- 使用新的 output dir，不覆盖 `12-02-03` 或 START-02 的 evidence。

运行时前提：

- CARLA 0.10.0 在 `127.0.0.1:2000`，地图 `UndergroundCarPark`。
- Taichu 服务在 `127.0.0.1:8100`。
- Kernel host 存在：`/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host`。
- 世界内无残留 `vln_` actor；入口会主动拒绝。

运行后应重点收集：

1. Binding 原始视图、模型输出、acceptance 与 critical occlusion；
2. Target Verification 的跨视角一致性；
3. Approach 终端预测与实际 pose；
4. Alignment 的 lateral/heading 修正；
5. Entry 的 predicted/actual steer 与 steering margin；
6. Pose Refinement 的 boundary clearance 变化；
7. FinalParkingVerifier 与 ParkingCompletionGate 的 checks；
8. 是否发生 SAFE_STOP、碰撞或 Session 清理异常。

预期（基于历史证据，不是保证）：前两个高视角应为 accepted VACANT，Binding 在 2 个视图后结束；随后进入 Approach → Target Verification → Alignment → Entry → Refinement → Final Verification。

---

## 12. 附录：证据与代码索引

### 12.1 关键 evidence 字段

| 结论 | 字段 / 文件 |
|---|---|
| w7 Binding 2/2 accepted | `12-02-03/target_binding/binding_attempts.json` → `final_assessment.accepted_count=2` |
| w7 遮挡比 | 同上 → `attempts[].evidence.occlusion_metrics.critical_occluded_ratio` |
| w7 相机位姿 | 同上 → `attempts[].evidence.camera_pose` |
| w7 Charger 长方体 | 同上 → `occlusion_metrics.occluders[0]` |
| w6 8/8 排除 | `start02_w6_heading_r1/target_binding/evidence_assessment.json` |
| w6 identity/occupancy | 同上 → `identity_status=CONFIRMED`，`occupancy=UNKNOWN` |
| w6 视图原因 | `all_evidence.json` → `exclusion_reasons`、`occlusion_metrics` |
| w7 完整阶段链 | `12-02-03/result.json` → `stage_revisions`、`parking_state.stage_results` |
| w7 最终测量 | `12-02-03/result.json` → `final.verifier.measurement` |
| w7 无 override | `12-02-03/result.json` → `validation_approach_endpoint_override=null` |
| 配置 hash | `result.json.scenario_config_hash` 与 `ParkingScenario.from_path(...).config_hash` |

### 12.2 关键代码位置

| 内容 | 位置 |
|---|---|
| w6 / w7 节点 | `src/vln/carla/waypoints.py:403-404` |
| aisle 边 | `src/vln/carla/waypoints.py:413-422` |
| bay03/bay11 多边形与中心 | `src/vln/carla/parking_verdict.py:55-78` |
| 遮挡方法常量 | `src/vln/carla/occlusion_geometry.py:59` |
| 遮挡评估函数 | `src/vln/carla/occlusion_geometry.py:579` |
| 0.10 排除阈值 | `src/vln/nav/binding_recovery.py:161` |
| 0.50 完全遮挡阈值 | `src/vln/nav/binding_recovery.py:162` |
| 单条证据判定 | `src/vln/nav/binding_recovery.py:312` |
| VACANT 接受条件 | `src/vln/nav/binding_recovery.py:441-455` |
| 聚合判定 | `src/vln/nav/binding_recovery.py:890` |
| normal 视图表 | `scripts/carla_cap08c02_live_parking.py:1085-1091` |
| 高视角优先的原因注释 | `scripts/carla_cap08c02_live_parking.py:1078-1084` |
| 2 个 VACANT 后提前结束 | `scripts/carla_cap08c02_live_parking.py:1184-1190` |
| recovery 视图与预算 | `scripts/carla_cap08c02_live_parking.py:696-707` |
| occluder 收集 | `scripts/carla_vln_bind_target.py:243-275` |
| Charger spawn | `scripts/carla_vln_bind_target.py:1511-1546` |
| 场景加载 | `src/vln/carla/parking_scenarios.py:188` |
| spawn 使用 scenario.spawn | `scripts/carla_cap08c02_live_parking.py:2025-2028` |
| 默认 w6 场景 | `scripts/carla_cap08c02_live_parking.py:160-184` |
| validation override 入口 | `scripts/carla_cap08c02_live_parking.py:2430-2481` |

---

**报告结束。**  
本报告只回答 w7 场景是否适合作为下一次完整泊车验证起点；未重新审计 CAP-12-01/02/03 的已完成能力，也未修改任何生产行为。
