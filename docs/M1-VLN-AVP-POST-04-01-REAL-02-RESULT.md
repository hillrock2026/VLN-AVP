# M1-VLN-AVP-POST-04-01-REAL-02

## Geometry-Guided Real Taichu Target Binding Validation — 结果报告

- 运行日期：2026-11-03
- Branch：`cap-07b-06-final-parking`
- HEAD：`9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 场景：`cap08c02_reference_w6`
- 目标：`bay03 / park_slot`
- 遮挡车辆：bay11 停放 Dodge Charger
- 观察位姿：GEO-01 东侧 `index=200161`、南侧 `index=405`
- **最终结果：`PASS_BINDING`**

> 这是两个静态观察位姿上的真实图像 + 真实 ZDTaichu 推理 + 现有生产证据门验证。
> 它不表示车辆已经具备自主泊车能力，也不构成生产安全认证。

---

## 1. 两个 GEO-01 代表视角是否成功复建

**是。**

场景按 GEO-01/REAL-01 配置重建：

| 项目 | 实测 | REAL-01 记录 | 结果 |
|---|---|---|---|
| ego pose | (-5.0997, -9.9013, 5.7848)，yaw -75.0001，pitch 0.2054，roll 0.0036 | 同左 | 完全一致 |
| bay11 车中心 | (-9.4923, -16.14, 6.5476) | 同左 | 偏差 0.00005 m |
| bay11 半尺寸 | (2.503, 0.9405, 0.7702) | 同左 | 一致 |
| bay11 z 范围 | 5.7684 – 7.3268 | 同左 | 一致 |

相机位姿复现：

| 视角 | 请求 world pose | 实际 world pose 误差 | 结果 |
|---|---|---|---|
| East | (-2.5, -21.14, 7.53)，yaw 180°，pitch -18.353°，roll 0° | 位置 0.000245 m；yaw 0.0006°；pitch 0.0069°；roll -0.21° | 在容差内 |
| South | (-8.3353, -25.4867, 8.28)，yaw 97°，pitch -24.2678°，roll 0° | 位置 0.001049 m；yaw 0.0032°；pitch -0.001°；roll 0.0274° | 在容差内 |

说明：这里的 CARLA `Session` 只是仿真世界/actor 生命周期容器，不是 Agent-Kernel Session；本实验未创建任何 Kernel 任务生命周期。为复用生产 `capture_binding_frame` / `run_binding_round`，临时 RGB 相机以静止 ego 的 child sensor 方式创建；其 world pose 就是 GEO-01 观察位姿，ego 全程未移动。唯一残留差异是继承 ego settle 姿态造成的极小 roll（≤0.21°），位置/yaw/pitch 均在 0.0011 m / 0.004° 内。相机不是车辆运动平台。

证据：`scene_check.json`、`east/metadata.json`、`south/metadata.json`。

---

## 2. 实际图像质量

两张图像均为 CARLA 真实渲染的 1280×720 RGB，FOV 110°。生产 `_candidate_quality` 对 raw 图像测量，模型输入为生产 overlay（raw + 候选车位线框/字母）。raw 与 overlay 均保存。

| 指标 | East | South |
|---|---|---|
| Production quality | **PASS**（score 0.9845，无 reason） | **PASS**（score 0.9416，无 reason） |
| 目标 ROI 尺寸 | 588 × 371 px | 1209 × 206 px |
| Mean luma（target ROI） | 93.755 | 118.081 |
| Grayscale std（target ROI） | 39.547 | 42.913 |
| Dark pixel ratio | 0.0 | 0.0 |
| Mean abs gradient | 5.493 | 4.573 |
| Valid pixel ratio | 1.0 | 1.0 |
| critical 投影比例 | 960/960 = 1.0 | 960/960 = 1.0 |
| critical 遮挡比例 | 0.0 | 0.0 |
| 3D 侵入 / 2D overlap | 0.0 / 0.048814 | 0.0 / 0.0 |
| occluder unknown | false | false |
| 严重遮挡/过曝/欠曝 | 无 | 无 |

说明：

- `visual_overlap_2d_ratio=0.048814`（East）只是相邻车辆投影与 bay03 bbox 的二维重叠；生产几何 LOS 的 critical occlusion 为 0，因此按 CAP-10B-01C 语义仍是 VISIBLE，不构成真实遮挡。
- 目标 ROI 由生产 bay03 polygon / critical region 投影得到；未自行构造 ROI。
- 未新增图像质量阈值；状态直接来自生产 `evaluate_image_quality(profile="target")` 与 full-frame gate。

证据：`east/image_quality.json`、`south/image_quality.json`、`east/image.png`、`south/image.png`、`east/overlay.png`、`south/overlay.png`。

人工核对（不作为模型证据）：East 图像中 bay03（地面“03”）完整可见且为空；bay11 的 Dodge Charger 在相邻车位。South overlay 中 A=cyan 对应 bay03、B=yellow 对应 bay11。

---

## 3. 真实 Taichu 是否识别出 bay03

生产设计中模型永远不接收 bay id 或坐标，只接收系统绘制的候选字母。因此：

- **身份由地图投影固定**：两次观测的 `TargetIdentityObservation.identity_status` 均为 **CONFIRMED**，四个 bay03 角点全部在画面内，label 均为 A。
- **模型选择与地图身份一致**：两次模型都选择 `A`；系统将 A 映射为 `bay03 / park_slot`。
- **相邻车位区分**：South 视角同时标注了 A=bay03、B=bay11；模型回答 `A: 空闲 / B: 占用 / Selected: A`，明确区分了目标与占用的相邻车位。East 视角中 bay11 未完整入画，生产 `visible_candidates` 只标注 A；模型仍选择 A，没有把画面中可见的相邻车辆当成 A。

结论：**模型没有输出 bay id（生产约束），但它的候选选择与地图投影身份一致；South 视角还显式正确区分了 bay03 与 bay11。**

补充：两次调用的 `reasoning_content` 也已逐字保存（`response.json → server_metadata.reasoning_content`）。East 的推理写的是“spot 'A' is clearly empty”，并把左侧相邻车辆识别为“partially visible”而未计入 A；South 的推理明确写“Spot A ... clearly empty. Spot B ... white car parked inside it”，然后选择 A。这是真实模型输出的一部分，可作为身份/占用判断的辅助证据；最终是否接受仍以生产证据门为准。

---

## 4. Identity 与 Occupancy 是否分别判断正确

| 维度 | East | South |
|---|---|---|
| Map-projected Identity | CONFIRMED | CONFIRMED |
| 目标 label | A | A |
| 模型 Selected | A → bay03 | A → bay03 |
| 模型 target Occupancy | `A: 空闲` → VACANT | `A: 空闲` → VACANT |
| 模型 adjacent Occupancy | 未标注 bay11 | `B: 占用` → OCCUPIED |
| 原始模型输出 | `A: 空闲\nSelected: A` | `A: 空闲\nB: 占用\nSelected: A` |

Identity 与 Occupancy 在证据文件中分别保存：

- `identity`：map projection 状态、label、模型选择、选择是否匹配目标；
- `occupancy`：目标 label、模型原始输出、按 label/bay 的 occupancy；
- `raw_model_output` 逐字保存，未只保存解析结果。

证据：`east/evidence.json`、`south/evidence.json`、`east/response.json`、`south/response.json`。

---

## 5. 现有生产证据门是否接受

两次观测均通过生产统一证据门：

| 项目 | East | South |
|---|---|---|
| Evidence acceptance | **ACCEPTED** | **ACCEPTED** |
| Target visibility | VISIBLE | VISIBLE |
| Occupancy observability | OBSERVABLE | OBSERVABLE |
| Identity status | CONFIRMED | CONFIRMED |
| Image quality status | PASS | PASS |
| Critical occluded ratio | 0.0（verified） | 0.0（verified） |
| 3D intrusion | 0.0 | 0.0 |
| Exclusion reasons | 无 | 无 |

统一评估（`assess_target_occupancy`，`min_views=2`）：

| 字段 | 值 |
|---|---|
| decision_code | **VACANT_SUFFICIENT** |
| occupancy | **VACANT** |
| sufficient | true |
| accepted_count | **2** |
| excluded_count | **0** |
| independent_view_count | **2** |
| identity_status | CONFIRMED |
| cross_view_conflict | false |
| cross_stage_conflict | false |
| correlated_groups | `{}`（两视角不被生产规则视为相关） |
| source_counts | NORMAL_BINDING: raw 2 / unique 2 / accepted 2 / vacant 2 |

两个视角的 evidence 分别属于 `view-0`、`view-1`，被现有 `_views_are_related` 规则判定为独立视角（相机位置相距 7.28 m，朝向差 83°；均远超生产规则的 0.5 m / 8° 相关阈值）。

---

## 6. 是否形成可信 Target Binding

**是，最终结果为 `PASS_BINDING`。**

两个视角的 production binding 均为：

- status: `bound`
- bay_id: `bay03`
- slot_node_id: `park_slot`
- selected_label: `A`

统一证据门给出 `VACANT_SUFFICIENT`，两个独立 accepted VACANT 视角，无冲突；两个 binding 都绑定到 bay03/park_slot，因此形成可信 Target Binding。

注意：这里的“可信”是指本次真实观察下生产证据门接受、两个视角独立且绑定目标一致；不等于车辆已具备自主泊车能力。

---

## 7. 如果未形成，真正阻塞原因是什么

本次已形成，不适用。

为完整性保留的拒绝判定路径（本次未触发）：若只有 1 个 accepted VACANT 视角 → `PARTIAL / INSUFFICIENT_VACANT`；若模型对目标回答 OCCUPIED 且证据被接受 → `SAFE_REFUSAL / OCCUPIED_CONFIRMED`；若两视角 accepted 结果冲突 → `SAFE_REFUSAL / OCCUPANCY_CONFLICT`；若生产入口/服务失败 → `BLOCKED`。这些规则未被修改。

---

## 8. 实验约束是否满足

| 约束 | 结果 | 证据 |
|---|---|---|
| ego 未移动 | 是（执行前后完全一致） | `cleanup.json` |
| bay11 车辆未移动 | 是（执行前后完全一致） | `cleanup.json` |
| 无 `VehicleControl` 驱动 | 是；唯一控制是静止驻车制动 brake=1.0 | `run_result.json` safety |
| 无 Kernel Session | 是；未导入/构造 HostClient/Kernel | source audit |
| 无 Kernel Motion Authorization | 是（0） | safety |
| 无 `parking.move` / `carla.execution` | 是（0） | safety |
| 无第二任务生命周期 | 是；仅 CARLA 仿真场景与生产 binding 函数 | source audit |
| 临时相机已销毁 | 是；sensor IDs 62/63，最终 actor 快照无相机 | `cleanup.json` |
| 无遗留 VLN actor | 是（0） | `cleanup.json` |
| world settings 恢复 | 是（synchronous_mode=false, fixed_dt=null） | `cleanup.json` |
| actor 数量 | 16 → 16（仅原有交通灯/spectator） | `cleanup.json` |
| Taichu/CARLA 服务未被重启 | 是；PID/启动时间前后一致 | `environment.json` / `run_result.json` |

说明：CARLA server 日志对已移除的 sensor/vehicle actor 打印了 3 次 `failed to destroy actor ...`；最终只读 actor 快照确认世界只剩 16 个原有 actor，`leftover_vln_actors=0`，`destroy_errors=[]`。清理结果以最终快照为准。

---

## 9. 本次产生了哪些可用于后续模型训练的真实数据

每次模型调用都保留了：

- 真实 CARLA raw RGB PNG（`image.png` / `real02_*_raw_*.png`）；
- 生产 overlay PNG（模型实际输入，`overlay.png` / `real02_*_overlay_*.png`）；
- 完整生产 Prompt（`request.json`）；
- 模型原始输出逐字文本（`response.json` + `evidence.json`）；
- 解析后的 label/occupancy/selected；
- 相机实际 world transform、ego/bay11 transform、frame id、FOV、分辨率、SHA256；
- 生产图像质量指标与几何 LOS 指标；
- 生产证据门 acceptance/exclusion 结果；
- 服务端 response id、usage（prompt/completion tokens）、latency。

两条真实样本：

1. East：bay03 单独标注，模型 `A: 空闲 / Selected: A`，25.9 s，1051/497 tokens。
2. South：bay03（A）与 bay11（B）同时标注，模型 `A: 空闲 / B: 占用 / Selected: A`，12.3 s，1053/228 tokens。

这些是可用于离线评估/后续 SFT 候选的真实“图像-提示-响应-几何/门控标签”样本；本次没有进行任何训练，且 2 条样本不构成训练集。

---

## 10. 东侧 / 南侧对照表

| 项目 | East | South |
|---|---|---|
| Image quality | PASS（0.9845；mean 93.8；std 39.5；dark 0；grad 5.49；ROI 588×371） | PASS（0.9416；mean 118.1；std 42.9；dark 0；grad 4.57；ROI 1209×206） |
| Model call | 1 次；25.888 s；response `chatcmpl-4fa38d7b2029456399242f18`；1051/497 tokens | 1 次；12.252 s；response `chatcmpl-1e87e692a0e044569336a115`；1053/228 tokens |
| Target Identity | CONFIRMED；A=bay03；Selected A；匹配 | CONFIRMED；A=bay03，B=bay11；Selected A；匹配 |
| Target Occupancy | A 空闲（VACANT） | A 空闲（VACANT）；B 占用（OCCUPIED） |
| Evidence accepted | ACCEPTED；VISIBLE；OBSERVABLE | ACCEPTED；VISIBLE；OBSERVABLE |
| Exclusion reason | 无 | 无 |
| Binding contribution | bound bay03 / park_slot；独立视角 view-0 | bound bay03 / park_slot；独立视角 view-1 |

---

## 11. 生产入口与实现摘要

复用（未修改）：

- `scripts/carla_vln_bind_target.py::run_binding_round` — 真实相机采集、生产候选投影/标注、生产 binding Prompt、真实模型调用、生产解析、`resolve_target_binding`；
- `scripts/carla_vln_bind_target.py::capture_binding_frame` — 相机采集、raw PNG、实际 transform、frame；
- `scripts/carla_vln_bind_target.py::build_normal_binding_evidence` — Target Identity + Target Occupancy evidence；
- `vln.nav.binding_recovery::assess_target_occupancy` — 统一证据门；
- 生产 `_candidate_quality` / `assess_local_occlusion` / `image_quality` 规则与阈值。

新增：

- `src/vln/carla/observability_scan.py::world_to_local_camera_pose`（GEO-01 模块的逆变换，用于把 world 观察位姿表达为生产相机的 ego-local offset/pitch/yaw）；
- `src/vln/nav/post0401_validation.py`（纯逻辑：位姿、Identity/Occupancy 分离、请求/响应记录、裁决映射、清理检查、源码安全审计）；
- `scripts/carla_post0401_real02_binding.py`（执行入口）；
- `tests/vln/test_post0401_real02.py`（17 项测试）。

未修改：生产 Prompt、`CRITICAL_OCCLUSION_EXCLUDE_RATIO`、占用/身份判定、`_views_are_related`、binding 成功条件、`pyproject.toml`。

模型配置（沿用 REAL-01）：

- endpoint：`http://127.0.0.1:8100/v1/chat/completions`
- model：`ZDTaichu5.0-9B`
- 实际服务 health：`/home/gaosong/workspace/models/ZDTaichu5.0-9B`，cuda:0，hybrid device map，bfloat16
- max_new_tokens=1024，temperature=0.0，enable_thinking=true，timeout=240 s

说明：任务描述中的模型目录为 `/home/gaosong/models/ZDTaichu5.0-9B`，实际运行服务的 health 报告为 `/home/gaosong/workspace/models/ZDTaichu5.0-9B`；本报告记录实际服务信息，未修改服务。

---

## 12. 测试结果

```text
tests/vln/test_post0401_real02.py            17 passed
tests/vln/test_binding_recovery.py
tests/vln/test_spatial_occlusion.py
---------------------------------------------
52 passed in 0.54s
```

覆盖：两个 GEO-01 位姿常量、world→ego-local 位姿复现、Identity/Occupancy 分离、原始模型输出保存、请求/响应记录、五种裁决状态映射、车辆未动/无遗留/设置恢复检查、源码无 Kernel/运动入口。

测试不使用 mock 模型结果；测试通过只证明软件逻辑，不代表本次真实观察或真实模型识别成功。真实结论来自第 3–6 节的实际运行。

---

## 13. 证据目录

```text
docs/evidence/post-04-01-real-02/
├── environment.json          # branch/HEAD、Python、CARLA、Taichu health、进程快照、源码审计
├── scene_check.json          # ego/bay11 与 REAL-01 的逐项对比
├── east/
│   ├── image.png             # 真实 raw RGB（alias）
│   ├── overlay.png           # 模型实际输入（生产 overlay，alias）
│   ├── metadata.json         # 请求/实际相机位姿、frame、SHA、ego/bay11 transform、labels
│   ├── image_quality.json    # 生产质量指标、critical projection/occlusion
│   ├── request.json          # Prompt、模型参数、endpoint、模型输入图
│   ├── response.json         # 原始响应、response id、usage、latency
│   ├── evidence.json         # Identity、Occupancy、evidence、binding、acceptance
│   ├── real02_east.json      # 生产 run_binding_round 原始记录
│   ├── real02_east_raw_1204501.png
│   └── real02_east_overlay_1204501.png
├── south/                    # 同上；raw frame 1204526
├── binding_result.json       # 两视角结果、统一证据门、最终裁决
├── cleanup.json              # 车辆未动、sensor 清理、settings、actor 数量
├── test_results.txt          # 52 passed
├── runtime_trace.json
├── run.log
└── run_result.json
```

结果报告：本文件 `docs/M1-VLN-AVP-POST-04-01-REAL-02-RESULT.md`。

---

## 14. 限制与未验证事项

1. 这是**静态观察位姿**实验；相机以静止 ego 的 child sensor 创建以复用生产采集函数，未移动车辆、未建立 Kernel Session、未授权运动。
2. 模型不接收 bay id，只接收候选字母；身份由地图投影固定，模型选择只证明“选择与身份一致”，不能证明模型内部具名识别了 bay03。
3. East 视角只有 A（bay03）完整入画，bay11 未标注；因此 East 没有对相邻车位的显式 occupancy 对照。South 视角同时标注 A/B，提供了显式区分。
4. 图像质量按生产 raw-frame gate 评估；模型输入是 overlay。overlay 的线框/字母可能影响模型，但这是生产原样流程。
5. 两个视角均为真实真实图像/真实模型调用；未使用 mock、规则脚本或人工填写输出。
6. 本次只验证 Target Binding，不验证 Approach / Alignment / Entry / Refinement / Final Parking，也不构成生产安全认证。
7. 两条样本可作为后续离线评估/SFT 候选数据，但数量很小，且未做训练/标注质量审计。
8. 相机世界 roll 与 GEO-01 的 level pose 有 ≤0.21° 残差（来自 ego settle 姿态），位置/yaw/pitch 已精确复现；对 LOS/quality 无实质影响，但已在 metadata 中原样记录。

---

## 15. 最终裁决

**`PASS_BINDING`**

依据：

- 两个 GEO-01 观察位姿均成功复现（位置误差 ≤0.0011 m，yaw/pitch 误差 ≤0.007°）；
- 两张真实 CARLA 图像均通过生产图像质量门（PASS）；
- 两次真实 ZDTaichu 调用均成功，原始输出分别为 `A: 空闲 / Selected: A` 与 `A: 空闲 / B: 占用 / Selected: A`；
- 两次观测的 map-projected identity 均为 CONFIRMED，模型选择均映射到 bay03；
- 两条 evidence 均被生产证据门 ACCEPTED（critical occlusion 0，intrusion 0）；
- 统一评估 `VACANT_SUFFICIENT`，2 个独立 accepted VACANT 视角，无冲突；
- 两个 production binding 均 `bound` 到 bay03/park_slot；
- 车辆未移动、无 Kernel 授权/运动、临时相机已清理、world settings 已恢复。

**边界：** 这是本次静态观察实验的可信 Target Binding 结果，不是自主泊车能力认证，也不是对生产证据门或安全标准的修改。
