# M1-VLN-AVP-CAP-10B-01B-RESULT
# Evidence-Consistent Target Binding Recovery

- 执行日期：2026-10-31 / 2026-11-01
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PASS（安全拒绝路径）**
  - 代码实现：**完成**
  - 单元测试：**通过**（新增/更新 42 个用例全部通过）
  - 集成测试：**通过**（67 passed；1 个与本任务无关的既有失败）
  - 真实 S2 安全验证：**通过**（`REFUSED`，证据处理正确）
  - 真实 S2 完整泊车成功：**未发生**（在 TARGET_BINDING 安全拒绝，未进入运动）
- 未 commit、未 push、未 reset/clean/stash；未修改 `Agent-Kernel/` 独立 clone；未重启或修改 Taichu；未修改模型参数、权重或服务配置。

---

## 1. 任务目标与结论

本任务修复 CAP-10B-01A 暴露的两个 P1 问题：

1. 普通 Target Binding 与 Recovery 的 OCCUPIED / VACANT 证据没有统一融合；
2. Recovery 视觉观察缺少有效图像质量门控，近黑或严重遮挡图像可能被当作有效 VACANT 证据。

本次交付结果：

| 问题 | 结论 |
|---|---|
| 普通绑定证据是否进入统一评估 | **是**。4 个普通绑定尝试全部转换为 `TargetOccupancyEvidence`，与 3 个 Recovery 观测进入同一集合 |
| 是否仍存在“Recovery 独立证据世界” | **否**。Recovery 只向同一集合追加证据 |
| 原始 S2 三条 `bay03=occupied` 是否进入评估 | **是**。离线重评估确认三条均为 `ACCEPTED OCCUPIED`，并驱动 `OCCUPIED_CONFIRMED` |
| 近黑图像是否还能作为 VACANT | **否**。`overhead_volume` 真实图像 `valid_pixel_ratio=0.057`，被 `LOW_VALID_PIXELS/NEAR_BLACK` 排除 |
| 邻车投影重叠是否还能确认 VACANT | **否**。真实 S2 中邻车在目标体积的 2D 重叠为 0.38–0.59，VACANT 被 `VISUAL_ADJACENCY` 排除 |
| 真实 S2 最终决策 | **REFUSED**（`OCCUPIED_CONFIRMED`）：3 条可信 OCCUPIED，0 条可信 VACANT |
| 是否发生车辆运动 | **否**。绑定拒绝发生在 APPROACH 之前，无 Kernel 执行请求 |
| 是否完成泊车 | **否**。这是安全拒绝，不是泊车成功 |

**任务允许的三种正确结果中，本次是 `REFUSED`；证据处理正确，未用“必须完成泊车”作为成功标准。**

---

## 2. Git 与工作区

### 2.1 初始状态

初始快照保存在：

`docs/evidence/vln-avp-cap-10b-01b/initial_git/`

包含：`branch.txt`、`head.txt`、`status_short.txt`、`diff_stat.txt`、`diff.patch`、`diff_cached_stat.txt`、`diff_cached.patch`、`untracked.txt`。

- Branch：`cap-07b-06-final-parking`
- HEAD：`9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- staged：无
- 既有未提交工作：CAP-09A Memory/Context/Prompt、CAP-10A/10B-01A 修改全部保留，未覆盖或回滚。

### 2.2 最终状态

最终快照保存在：

`docs/evidence/vln-avp-cap-10b-01b/final_git/`

- 同一 branch / HEAD。
- 未执行 commit / push / reset / clean / stash。
- 未修改 `Agent-Kernel/` 的既有工作区内容。

### 2.3 本任务涉及文件

| 文件 | 作用 |
|---|---|
| `src/vln/nav/image_quality.py` | 新增：纯 Python 图像质量指标与硬门控 |
| `src/vln/nav/binding_recovery.py` | 扩展：统一证据模型、跨来源融合、透明评估、Context 摘要 |
| `src/vln/carla/parking_entities.py` | 新增：多边形相交、bbox 重叠、cuboid 投影等几何工具 |
| `scripts/carla_vln_bind_target.py` | 普通证据构造、目标 ROI 质量、邻车投影/遮挡检查、Recovery 证据字段 |
| `scripts/carla_cap08c02_live_parking.py` | 普通+Recovery 统一评估、Context 摘要、失败路径修复 |
| `scripts/carla_cap08c01_session_parking.py` | 将最终评估摘要写入既有 Session Context |
| `tests/vln/test_binding_recovery.py` | 保留既有 14 个测试；测试相机位姿按 frame 区分以符合“相关视角”规则 |
| `tests/vln/test_image_quality.py` | 新增 12 个质量门控测试 |
| `tests/vln/test_evidence_fusion.py` | 新增 16 个跨来源融合测试 |
| `docs/evidence/vln-avp-cap-10b-01b/` | 本任务完整证据 |

`src/vln/vlm/binding_prompt.py` 为 CAP-10B-01A 既有修改，本任务未改动。

---

## 3. 实现内容

### 3.1 统一证据数据模型

扩展 `TargetOccupancyEvidence`，保留原有字段并新增：

- `evidence_source`：`NORMAL_BINDING` / `RECOVERY`；
- `evidence_id`、`observed_at`、`raw_model_output`；
- `identity_status`；
- `image_quality_metrics`、`image_quality_status`；
- `target_visibility`、`occupancy_observability`；
- `acceptance_status`（`ACCEPTED/DEGRADED/EXCLUDED`）；
- `exclusion_reasons`；
- `raw_image_ref`、`raw_image_sha256`；
- `independence_group`、`correlation_note`。

普通绑定证据保留：

- 原始 CARLA `frame_id`；
- 模型输入图（overlay）与原始帧（raw）两条路径和两个 SHA-256；
- 观测时间、相机世界位姿、临时标签、bay03 身份、bbox；
- 模型原文与解析后的 bay03 occupancy；
- 目标 ROI 与整图质量指标、邻车投影/侵入指标。

Recovery 证据保留同一语义，并额外保留目标立体体积 bbox、裁剪 ROI 指标和邻车侵入列表。

### 3.2 跨来源融合规则

`assess_target_occupancy` 现在只接受一个统一集合，并按以下规则决策：

1. **接受条件**：目标 bay/slot、身份确认、新鲜、非重复、图像质量 PASS、可见性满足。
2. **VACANT**：只接受 `target_visibility=VISIBLE` 且 `occupancy_observability=OBSERVABLE` 的证据；邻车投影重叠、3D 侵入、遮挡未知一律不能确认 VACANT。
3. **OCCUPIED**：质量 PASS 且未完全不可见时接受；部分可见仍可支持 OCCUPIED。
4. **OCCUPIED 优先**：任一接受的 OCCUPIED 直接判 `OCCUPIED`，后续 VACANT 不能覆盖。
5. **冲突**：VACANT/OCCUPIED 冲突显式记录，不做多数投票。
6. **未解决 OCCUPIED 信号**：OCCUPIED 证据被质量/可见性排除时，结果至少为 `UNKNOWN`，不能转为 VACANT。
7. **VACANT 充分性**：需要足够数量的独立、接受、可信 VACANT 视角，且没有接受的 UNKNOWN 视角。
8. **去重与相关性**：相同 frame/hash 只算一条；相机位置 ≤0.5 m 且朝向差 ≤8° 的视角归入同一 `independence_group`，不重复计数。
9. **Identity**：车位身份与占用判断分离；身份未确认的观察不能证明 VACANT。

### 3.3 真实图像质量门控

新增 `src/vln/nav/image_quality.py`（纯 Python，不依赖 NumPy/Pillow，适配 CARLA 运行环境）。

指标：

- 亮度均值、标准差、p05/p50/p95、动态范围；
- 暗像素比例、过曝像素比例、有效像素比例（luma ≥ 8）；
- 平均绝对梯度、边缘比例；
- ROI 尺寸、采样步长、采样数；
- 原始指标全部保留，不只保存一个总分。

硬门控：

| 原因码 | 条件 |
|---|---|
| `ROI_TOO_SMALL` | ROI 任一边 < 8 px |
| `LOW_VALID_PIXELS` | 目标 ROI 有效像素 < 0.50；整图 < 0.55 |
| `NEAR_BLACK` | 均值 < 5，或 p95 < 18 且有效像素 < 0.60，或有效像素 < 0.25 |
| `OVEREXPOSED` | 亮像素 > 0.75 且 std < 12，或 p05 > 235 |
| `LOW_DYNAMIC_RANGE` | 动态范围 < 12 且平均梯度 < 1.2 |
| `NO_STRUCTURE` | 平均梯度 < 0.6 |

`quality_score` 仅用于展示；任一硬门控失败即 `FAIL` 且 score=0，不能用高亮度/高纹理抵消。严重遮挡通过几何门控单独处理，不参与分数抵消。

### 3.4 邻车投影与遮挡

在 `parking_entities.py` 新增：

- `polygon_area`、`polygon_intersection_area`（Sutherland-Hodgman）；
- `bbox_intersection_ratio`；
- `project_cuboid`。

真实 CARLA 车辆包围盒投影到图像，并计算：

- `intrusion_3d_ratio`：邻车 footprint 与目标车位多边形的 3D 足迹相交比例；
- `visual_overlap_2d_ratio`：邻车投影 bbox 与目标 ROI 的交集 / 目标 ROI 面积；
- `occluder_unknown`：附近车辆无法可靠投影时置真。

门控规则：

- 3D 侵入 ≥ 0.10 → `OCCLUDED`；
- 3D 侵入 > 0 或 2D 重叠 ≥ 0.05 → `PARTIALLY_VISIBLE`；
- `PARTIALLY_VISIBLE` 时 VACANT 排除，OCCUPIED 仍接受；
- 遮挡无法判断时不假设“无遮挡”，VACANT 排除。

### 3.5 透明评估与 Session Context

`TargetOccupancyAssessment` 新增：

- `decision_code`；
- `raw/accepted/excluded/degraded` 计数；
- `source_counts`；
- `vacant/occupied/unknown/identity_uncertain/quality_issue/unresolved_occupied` 证据 ID；
- `cross_stage_conflict`、`cross_view_conflict`；
- `correlated_groups`；
- `excluded`、`duplicate_evidence`、`ignored`。

`to_metadata()` 保留完整证据；`to_summary()` 输出 Context 安全的紧凑摘要（计数、ID、冲突、排除原因、逐证据状态，不含 prompt/模型长文本/原始指标字典）。

最终评估摘要写入现有 Session Context 的 `target_occupancy_assessment` 与 `binding_recovery`，继续使用既有 `session.context.update`，未建立独立任务状态。

---

## 4. 原始 S2 证据与离线重评估

原始证据目录：

`docs/evidence/vln-avp-cap-10b-01a/S2_recovery/run_01/target_binding/`

真实数据（不是报告摘要重建）：

| 尝试 | view | frame | raw SHA-256（前 12） | overlay SHA-256（前 12） | 时间 | 相机世界位姿 (x,y,z,yaw,pitch) | 模型原文 | bay03 判定 |
|---|---|---|---|---|---|---|---|---|
| 1 | v1 | 14529379 | `f38f244dca01` | `a9e8b5a3f207` | 14:23:06.407 | -4.7601,-10.3351,7.3934,-104.9398,-19.8792 | `A: 空闲 / B: 空闲 / Selected: A` | vacant |
| 2 | v_left | 14529404 | `8731a7a4ee5e` | `a925f2017dc6` | 14:23:49.988 | -4.1288,-7.9759,7.7883,-109.9362,-19.8941 | `A: 空闲 / B: 占用 / Selected: A` | **occupied** |
| 3 | v_left2 | 14529429 | `fcdd7a8b0f06` | `0072b5998d6b` | 14:24:05.996 | -4.0056,-6.5671,7.7846,-104.9558,-14.8792 | `A: 空闲 / B: 占用 / Selected: A` | **occupied** |
| 4 | v_high | 14529454 | `9b87eb726405` | `9daaaf83219b` | 14:24:21.670 | -4.7628,-10.3317,8.5934,-104.9228,-24.8791 | `A: 空闲 / B: 占用 / Selected: A` | **occupied** |

离线重评估（`docs/evidence/vln-avp-cap-10b-01b/original_s2_reassessment/reassessment.json`）使用上述真实帧、真实模型输出、真实相机位姿；质量指标从真实 PNG 重新计算；2D 邻车重叠取 01B 同机位相机-only 预检值（0.565–0.591）；3D 侵入为 0。

结果：

| 证据 | 占用 | 质量 | 可见性 | 接受状态 | 排除原因 |
|---|---|---|---|---|---|
| v1 | vacant | PASS | PARTIALLY_VISIBLE | EXCLUDED | `VISUAL_ADJACENCY` |
| v_left | occupied | PASS | PARTIALLY_VISIBLE | **ACCEPTED** | — |
| v_left2 | occupied | PASS | PARTIALLY_VISIBLE | **ACCEPTED** | — |
| v_high | occupied | PASS | PARTIALLY_VISIBLE | **ACCEPTED** | — |
| recovery v1_volume | vacant | PASS | PARTIALLY_VISIBLE | EXCLUDED | `VISUAL_ADJACENCY` |
| recovery overhead | vacant | FAIL | NOT_VISIBLE | EXCLUDED | `LOW_VALID_PIXELS`, `NEAR_BLACK` |

最终：

```text
occupancy = OCCUPIED
decision_code = OCCUPIED_CONFIRMED
accepted_count = 3
excluded_count = 3
occupied_evidence_ids = [v_left, v_left2, v_high]
vacant_evidence_ids = []
cross_stage_conflict = true
cross_view_conflict = true
```

**原始三条 `bay03=occupied` 全部进入最终 assessment 并被接受，未被任何 VACANT 覆盖。**

---

## 5. 真实 S2 重跑

### 5.1 第一次重跑（run_01，保留但不用于最终裁决）

目录：`docs/evidence/vln-avp-cap-10b-01b/S2_rerun/run_01/`

- 绑定评估本身已返回 `OCCUPIED` / `REFUSED`；
- 但发现两个实现缺陷：
  1. 普通证据质量指标为空：质量计算循环遍历了未标注的投影，`candidate_quality={}`；已修复为遍历 `labelled`。
  2. 完整评估被重复写入 Context，payload 达到 95,266 字符，host 在 `TARGET_BINDING blocked` 更新时返回 `request_id=None`，触发 `ResponseMismatchError`；已通过 `to_summary()` 压缩 Context，run_02 的完整 payload 为 11,410 字符，stage blocked 更新成功。
- 该 run 的完整证据保留，但**不作为最终安全验证依据**。

### 5.2 最终重跑（run_02，用于裁决）

目录：`docs/evidence/vln-avp-cap-10b-01b/S2_rerun/run_02/`

- Session：`cap10b01b-S2-r2`（唯一 Session）
- 场景：`S2_w5_aisle_mid`（w5，目标 `bay03/park_slot`，静止障碍 bay11）
- 开始 / 结束：`2026-10-31T15:58:00Z` / `2026-10-31T16:01:38Z`，约 218.5 s
- 状态：`SAFE_STOP`
- 退出码：`3`（driver 定义的“未完成泊车/安全停止”返回码）
- 实际错误：`RuntimeError: live target binding did not select bay03/park_slot`
- 结果目录中的 `exit=3` **不是崩溃**；summary 正常输出，result.json 完整写出。

真实证据：

| 来源 | view | frame | 模型原文 | bay03 占用 | 质量 | 2D 邻车重叠 | 3D 侵入 | 接受状态 | 排除原因 |
|---|---|---|---|---|---|---|---|---|---|
| NORMAL | v1 | 15161967 | 空响应 | unknown | PASS 0.9506 | 0.565317 | 0.0 | EXCLUDED | `VISUAL_ADJACENCY`, `IDENTITY_UNCONFIRMED` |
| NORMAL | v_left | 15161992 | `B: 占用` | occupied | PASS 0.8891 | 0.565755 | 0.0 | **ACCEPTED** | — |
| NORMAL | v_left2 | 15162017 | `B: 空闲` | vacant | PASS 0.8981 | 0.591412 | 0.0 | EXCLUDED | `VISUAL_ADJACENCY` |
| NORMAL | v_high | 15162042 | `B: 占用` | occupied | PASS 0.9637 | 0.570910 | 0.0 | **ACCEPTED** | — |
| RECOVERY | v1_volume | 15162067 | `A: 空闲` | vacant | PASS 0.9896 | 0.379192 | 0.0 | EXCLUDED | `VISUAL_ADJACENCY` |
| RECOVERY | overhead_volume | 15162092 | `A: 空闲` | vacant | FAIL 0.0 | 0.325790 | 0.0 | EXCLUDED | `LOW_VALID_PIXELS`, `NEAR_BLACK` |
| RECOVERY | left_volume | 15162117 | `A: 占用` | occupied | PASS 0.9821 | 0.379637 | 0.0 | **ACCEPTED** | — |

最终评估：

```text
occupancy = OCCUPIED
decision_code = OCCUPIED_CONFIRMED
accepted_count = 3
excluded_count = 4
accepted OCCUPIED = 3 (2 NORMAL + 1 RECOVERY)
accepted VACANT = 0
cross_stage_conflict = true
cross_view_conflict = true
```

`source_counts`：

```json
{
  "NORMAL_BINDING": {"raw": 4, "unique": 4, "accepted": 2, "excluded": 2, "vacant": 0, "occupied": 2, "unknown": 0},
  "RECOVERY":       {"raw": 3, "unique": 3, "accepted": 1, "excluded": 2, "vacant": 0, "occupied": 1, "unknown": 0}
}
```

安全行为：

- 未进入 APPROACH；`motion.json` 记录 `moved=false`；
- 无 Kernel 执行请求，因此无车辆运动授权记录；不存在绕过 Authorization；
- Route Arbiter、FinalParkingVerifier、ParkingCompletionGate 未到达，也未绕过；
- Kernel Session 创建与 stage 更新：`TARGET_BINDING/running` → revision 2，`TARGET_BINDING/blocked` → revision 3；
- 清理：`cleanup.destroy_errors=[]`，`leftover_vln_actors=0`；
- 运行后世界检查：`post_run_world.json`，地图正确、残留 0。

### 5.3 关于空模型响应

run_02 的 `v1` 普通视角返回了空字符串：

```text
parse.ok = false
parse.error = "model response is blank"
```

该证据被显式记录为 `identity_status=UNKNOWN`、`acceptance_status=EXCLUDED`，没有伪造占用结论，也没有补写模型答案。最终拒绝由另外 3 条可信 OCCUPIED 支撑，因此不受该空响应影响。按任务约束，本任务没有对空响应做自动重试；建议后续单独设计有界、可审计的空响应重试策略。

---

## 6. 真实图像质量指标

### 6.1 真实 S2 图像

| 图像 | 类型 | mean | p95 | valid | gradient | 判定 |
|---|---|---|---|---|---|---|
| normal v1 ROI | 普通照明 | 76.8 | 124 | 0.987 | 3.44 | PASS |
| normal v_left ROI | 普通照明 | 81.0 | 128 | 0.994 | 6.57 | PASS |
| normal v_left2 ROI | 普通照明 | 80.5 | 128 | 0.992 | 5.91 | PASS |
| normal v_high ROI | 普通照明 | 72.4 | 123 | 1.000 | 7.63 | PASS |
| recovery v1_volume | 普通照明 + 邻车 | 81.4–90.8 | 165–185 | 0.971–0.980 | 5.0–6.8 | PASS（但邻车重叠 → VACANT 排除） |
| recovery overhead_volume | 近黑 | 2.2–8.2 | 8–26 | 0.057–0.125 | 1.4–3.8 | FAIL（`NEAR_BLACK`, `LOW_VALID_PIXELS`） |

### 6.2 相机-only 预检

`docs/evidence/vln-avp-cap-10b-01b/preflight/metrics.json`

- 静止 bay11 车辆相对 bay03 的 3D 侵入：**0.0**；
- 2D 投影重叠：普通四视角 0.565–0.591，Recovery 三视角 0.326–0.380；
- 所有普通视角图像质量 PASS；
- `overhead_volume` 质量 FAIL；
- 预检无模型调用、无车辆运动，仅用于阈值校准。

### 6.3 合成测试覆盖

`tests/vln/test_image_quality.py` 覆盖：

- 正常照明、阴影、低亮度但可辨识、背光但有结构 → 合理通过；
- 近黑、过曝、低对比度、过小 ROI → 拒绝；
- 高质量分数但严重 3D 遮挡 → 仍拒绝；
- 邻车 2D 重叠 → VACANT 拒绝、OCCUPIED 接受；
- 遮挡未知 → 不假设无遮挡，VACANT 拒绝。

---

## 7. 测试结果

| 测试 | 结果 | 说明 |
|---|---|---|
| `tests/vln/test_binding_recovery.py` | 14 passed | 既有恢复测试保留 |
| `tests/vln/test_image_quality.py` | 12 passed | 新增质量门控 |
| `tests/vln/test_evidence_fusion.py` | 16 passed | 新增跨来源融合 |
| 合计（上述三个文件） | **42 passed** | — |
| `tests/vln` 全量 | **1600 passed, 13 skipped, 2 failed** | 2 个既有图片数量失败 |
| `tests/integration` | **67 passed, 181 skipped, 1 failed** | 1 个与本任务无关的既有失败 |

已知失败（非本任务引入）：

1. `tests/vln/test_image_input.py::test_existing_repository_image_summary`
2. `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两者均断言 `images/*.png` 数量为 4，实际为 12；本任务未修改 `images/` 或相关加载逻辑。

3. `tests/integration/test_vln_nav_09.py::test_a_bad_judgement_never_becomes_an_intent[...AHEAD...RIGHT...]`

期望 `AHEAD + RIGHT` 被 `VisualDecisionValidationError` 拒绝，实际未拒绝；本任务未修改 `src/vln/nav/` 既有导航校验逻辑，该失败与本任务改动无直接关系。

测试日志：

- `docs/evidence/vln-avp-cap-10b-01b/tests/tests_vln.log`
- `docs/evidence/vln-avp-cap-10b-01b/tests/tests_integration.log`

未删除或弱化旧测试。既有恢复测试仅将测试相机位姿按 `frame_id` 区分，以符合新增的“相关视角不得重复计数”规则。

---

## 8. 架构约束逐项对照

| 约束 | 结论 | 依据 |
|---|---|---|
| 一个泊车任务只有一个 Agent-Kernel Session | 满足 | `cap10b01b-S2-r2`；stage revisions 2→3 |
| 不新增 Mission Runtime/Manager/Controller | 满足 | 仅新增纯函数模块 `image_quality.py` |
| 不新增独立 Recovery Manager 或第二任务状态机 | 满足 | Recovery 仍是 TARGET_BINDING 内的有界子步骤 |
| 保留现有 Workflow/Skill/Context/Recovery 调度 | 满足 | 复用 `assess_target_occupancy`、`TargetBinding`、`_context_payload` |
| 保留 Agent-Kernel Authorization | 满足 | 本轮无运动，未发起执行请求；不存在绕过 |
| 不绕过 Route Arbiter | 满足 | 未到达 APPROACH/Arbiter |
| 不绕过 FinalParkingVerifier / CompletionGate | 满足 | 未到达泊车验证阶段，也未伪造结果 |
| 不修改模型权重/推理参数/服务配置/模板 | 满足 | 未重启 Taichu；binding prompt 未在本任务修改 |
| 不通过硬编码/改答案/放宽门槛制造成功 | 满足 | 决策为 REFUSED；阈值收紧，未放宽 |
| 不 commit/push/reset/clean/stash | 满足 | 仅读 Git，未写历史 |
| 不修改独立 sibling clone Agent-Kernel | 满足 | 未修改 `Agent-Kernel/` |

---

## 9. 已证明 / 未证明

### 已证明

- 普通绑定与 Recovery 证据进入同一 `TargetOccupancyAssessment`；
- 原始 S2 三条 `bay03=occupied` 被统一评估接受，并驱动 `OCCUPIED_CONFIRMED`；
- 近黑真实图像不再作为有效 VACANT 证据；
- 邻车投影重叠真实场景（0.38–0.59）不再允许确认 VACANT；
- 真实 S2 在证据冲突下返回 `REFUSED`，无车辆运动、无碰撞、无残留 actor；
- 排除项具有具体 reason code，评估 JSON 与实际参与评估的证据一致；
- 最终评估摘要写入既有 Session Context；完整 Context payload 从 run_01 的 95,266 字符降至 run_02 的 11,410 字符。

### 未证明

- `BOUND` 路径在真实 S2 中的表现：本次证据为 OCCUPIED，正确拒绝，未进入绑定的 BOUND 分支；
- 真实 S2 完整泊车成功：本任务不以泊车成功为验收标准；
- 泊车执行链路（Approach/Alignment/Entry/Refinement/Verifier/Gate）：本轮未到达；
- 其他地图/场景下的阈值普适性：当前阈值在 S2 真实图像和合成样本上校准；
- 空模型响应的自动处理策略：本轮记录为排除证据，未重试；
- 拒绝路径上的显式 Session close：driver 在 REFUSED 后安全停止，host 进程关闭、无残留 actor，但未写入 `session.close` 记录。

---

## 10. 尚未解决的问题与下一阶段建议

1. **空模型响应**：`v1` 返回空字符串。建议后续实现有界、可审计的单次重试（明确不是自动无限重试），或把空响应作为独立的 `MODEL_EMPTY` 证据类型。
2. **拒绝路径 Session 生命周期**：建议在 TARGET_BINDING 拒绝后显式 `session.close`，使 Context revision 与 Session 生命周期证据更完整。
3. **Context 大小回归测试**：本次发现完整评估重复写入会触发 host 响应异常；已改为 `to_summary()`。建议增加“Context 摘要不超过固定字节数”的单元测试/集成测试。
4. **阈值泛化**：当前阈值在 UndergroundCarPark S2 与合成样本上校准；扩展到更多场景时需重新评估 `NEAR_BLACK`/`LOW_DYNAMIC_RANGE`/邻车重叠阈值。
5. **保守性代价**：邻车投影重叠会排除本来可能空闲的 VACANT 视角，可能降低 BOUND 成功率。这是安全优先的取舍；后续可在目标体积多边形内做更精细的邻车掩码，而不是直接排除整个视角。
6. **真实 BOUND 验证**：需要在真实空闲场景（无邻车投影冲突、图像质量合格）中验证 `VACANT_SUFFICIENT → BOUND` 路径和后续泊车链路。

---

## 11. 证据索引

| 路径 | 内容 |
|---|---|
| `docs/evidence/vln-avp-cap-10b-01b/initial_git/` | 初始 Git 快照 |
| `docs/evidence/vln-avp-cap-10b-01b/final_git/` | 最终 Git 快照 |
| `docs/evidence/vln-avp-cap-10b-01b/preflight/metrics.json` | 相机-only 真实几何/质量预检 |
| `docs/evidence/vln-avp-cap-10b-01b/preflight/*.png` | 预检原始帧 |
| `docs/evidence/vln-avp-cap-10b-01b/original_s2_reassessment/reassessment.json` | 01A 原始 S2 六条证据的离线重评估 |
| `docs/evidence/vln-avp-cap-10b-01b/S2_rerun/run_01/` | 第一次重跑（保留；质量字段缺失 + Context 过大，不用于裁决） |
| `docs/evidence/vln-avp-cap-10b-01b/S2_rerun/run_02/result.json` | 最终真实 S2 完整结果 |
| `.../run_02/target_binding/round_0*.json` | 普通绑定原始 prompt/模型输出/质量/邻车几何 |
| `.../run_02/target_binding/recovery_0*.json` | Recovery 原始 prompt/模型输出/质量/邻车几何 |
| `.../run_02/target_binding/evidence_assessment.json` | 完整 Evidence Assessment JSON |
| `.../run_02/target_binding/all_evidence.json` | 全部统一证据 |
| `.../run_02/target_binding/binding_attempts.json` | 普通+Recovery 全部尝试与最终评估 |
| `.../run_02/model_calls.jsonl` | 8 条真实模型请求/响应（含 1 条空响应） |
| `.../run_02/session_state.json` | 最终 Session/Context 领域状态 |
| `.../run_02/stage_revisions.json` | Session stage revision 2→3 |
| `.../run_02/motion.json` | 无运动记录 |
| `.../run_02/authorization.json` | 无执行请求记录 |
| `.../run_02/post_run_world.json` | 运行后世界检查（残留 0） |
| `.../run_02_stdout.log` | 真实运行 stdout/stderr |
| `.../run_02/planner_bridge_stderr.log` | planner bridge 日志 |
| `docs/evidence/vln-avp-cap-10b-01b/tests/` | 全量测试日志 |

---

## 12. 最终裁决

**PASS（安全拒绝路径）。**

- 两个 P1 问题已修复：普通+Recovery 证据统一融合，近黑/邻车重叠/遮挡图像不再能确认 VACANT；
- 原始 S2 三条 OCCUPIED 全部进入评估并被接受；
- 真实 S2 在证据冲突下返回 `REFUSED / OCCUPIED_CONFIRMED`，无运动、无碰撞、无残留 actor；
- 未以“必须完成泊车”作为成功标准，也未通过放宽门槛或修改模型答案制造成功；
- `BOUND` 与完整泊车成功未在本轮发生，属于正确安全拒绝，不是能力失败，也不是能力通过。
