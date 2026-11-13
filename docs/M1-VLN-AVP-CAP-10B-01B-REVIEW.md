# M1-VLN-AVP-CAP-10B-01B-REVIEW（独立评审）

- 评审人：GLM-5.3（独立评审角色，非执行者）
- 评审日期：2026-11-01
- 评审对象：`docs/M1-VLN-AVP-CAP-10B-01B-RESULT.md`（执行者自评：**PASS（安全拒绝路径）**）
- 评审对象任务：Evidence-Consistent Target Binding Recovery —— 修复 CAP-10B-01A 的两个 P1（跨来源证据融合缺失、视觉质量门控缺失），并以真实 S2 验证
- 评审方式：只读。逐行核对新增/修改源码（`src/vln/nav/binding_recovery.py` 1194 行、`src/vln/nav/image_quality.py`、`src/vln/carla/parking_entities.py`、`scripts/carla_vln_bind_target.py`、`scripts/carla_cap08c02_live_parking.py`、`scripts/carla_cap08c01_session_parking.py`）；核对 run_01/run_02/preflight/reassessment 全部原始证据；**独立复算**：用评审人自写的 PNG 解码与指标实现重算 7 个真实视角的质量指标、以当前代码从记录的输入重跑 `assess_target_occupancy` 并逐字段比对、临时构造三条安全分支用例验证决策不可绕过；复跑 42 项新增测试与全量回归。未修改任何文件，未运行 CARLA，未调用模型，未改变 Git 状态。

## 0. 总体结论

**ACCEPTED_WITH_NOTES。**

- 两个 P1 修复**均在代码、测试、真实运行三个层面独立核实成立**：
  - **P0 跨来源融合成立**：普通绑定每轮即时转为 `TargetOccupancyEvidence` 并与恢复观测进入**同一个** `assess_target_occupancy`；我从 `all_evidence.json` 记录的 7 条输入用当前代码独立重跑评估，输出与 `evidence_assessment.json` **逐字段一致**（occupancy/decision_code/计数/证据 ID/source_counts/冲突标志全部吻合）。
  - **P1 质量门控成立**：我用自写解码器+相同指标定义独立重算 run_02 全部 7 个视角的 ROI 指标，与代码记录**逐位一致**（mean/p95/valid/gradient 到小数点后 3–6 位）；01A 的近黑图在原始帧（无线框）上 valid=0.057 → 确定性 `NEAR_BLACK/LOW_VALID_PIXELS`，01A 的邻车重叠视角质量 PASS 但被 `VISUAL_ADJACENCY` 正确排除；低亮度/阴影/背光合成图像不被误杀。
- 真实 S2 run_02 为**真实、诚实的安全拒绝**：`OCCUPIED_CONFIRMED → REFUSED`，零运动、零执行请求、无绕过；运行代码与当前工作树**完全一致**（01A 的版本漂移问题已消除）；运行后世界残留 0。
- 未发现伪造、掩盖或选择性忽略可信反向证据的行为；run_01 的两次实现缺陷（普通证据质量字段为空、Context 过大触发 `ResponseMismatchError`）均被主动披露并保留证据，修复后重跑。
- 非阻塞遗留（详见 §6）：BOUND 分支未在真实场景验证（S2 类场景在当前邻接门控下结构上不可能绑定）、空模型响应无有界重试、拒绝路径无显式 `session.close`、`UNRESOLVED_OCCUPIED_SIGNAL` 分支无直接单元测试（行为经本次临时验证正确）、报告 §6.1 部分数值溯源不清。

---

## 1. P0 跨来源证据融合 —— 独立追踪与复算

### 1.1 代码路径（全部实读核实）

`NORMAL_BINDING → TargetOccupancyEvidence → 统一评估 → 决策 → Session Context`：

1. **普通证据构造**：`run_binding_round`（carla_vln_bind_target.py:691）对每个可见候选车位计算 ROI 质量+邻车几何（`_candidate_quality`/`_project_vehicle_intrusions`，:317/:227）；`build_normal_binding_evidence`（:405）把每一轮转换为证据——身份来自地图投影（`all_in_frame AND visible` 才 CONFIRMED）、占用来自模型对 bay03 标签的真实回答、保留 overlay+raw 双 SHA、相机位姿、模型原文。
2. **进入评估**：live driver 每轮普通绑定后立即 `assess_target_occupancy(normal_evidence, …)`（carla_cap08c02_live_parking.py:703）；普通绑定仅在统一评估 `VACANT+sufficient` 且存在 bay03 候选时才可被选中（:713-719）——**模型单轮选中 bay03 不再是充分条件**。
3. **恢复并入同一集合**：`_run_binding_recovery` 中 `combined = normal_evidence + recovery_evidence`（:360），每轮恢复观测后重评；恢复观测走同一 `assess_evidence_acceptance` 门控（carla_vln_bind_target.py:1138）。
4. **决策**：`build_recovery_binding` 只依据统一评估（VACANT+sufficient→BOUND，OCCUPIED→REFUSED，其余→UNVERIFIED）；REFUSED 判定来自 `final_assessment.occupancy == OCCUPIED`（:760-763）。
5. **Context**：`to_summary()` 紧凑摘要写入既有 `session.context.update`（cap08c01:213-215），无独立状态机、无第二 Session。

### 1.2 独立复算（评审人执行，非采信报告）

- **run_02 复算**：从 `all_evidence.json` 重建 7 个 `TargetOccupancyEvidence` + 7 个 `TargetIdentityObservation`，以当前代码重跑 `assess_target_occupancy(min_views=2, max_frame_age=300)`：**18 项输出字段全部与 `evidence_assessment.json` 一致**——`OCCUPIED / OCCUPIED_CONFIRMED / sufficient=True`，accepted=3（`normal_02_v_left`、`normal_04_v_high`、`recovery_02_left_volume`），excluded=4（各有明确 reason code），`source_counts` 逐键一致，`cross_stage_conflict=True`、`cross_view_conflict=True`。
- **01A 离线重评估输入真实性**：`reassessment.json` 的 6 条输入记录全部指向 01A 实际文件，**4 组 raw+overlay SHA-256 与 2 个恢复裁剪图 SHA-256 逐一吻合**，模型原文逐字保留（`A: 空闲 / B: 占用 …`）；输出 3 条 occupied 全部 ACCEPTED 并驱动 `OCCUPIED_CONFIRMED`。
- **反忽略检查**：评估输出中每条被排除证据都携带 reason code（`IDENTITY_UNCONFIRMED`/`VISUAL_ADJACENCY`/`LOW_VALID_PIXELS`/`NEAR_BLACK`/`IMAGE_QUALITY_FAILED`/`TARGET_NOT_VISIBLE`）；`ignored` 记录 WRONG_BAY/stale/duplicate；被排除的 occupied 信号进入 `unresolved_occupied_ids` 并强制降级 UNKNOWN（见 §3）。
- **去重/相关性**：同 SHA 或同 frame 任一命中即去重（binding_recovery.py:864-873）；相机位姿 ≤0.5m 且 yaw/pitch 差 ≤8° 归入同一 `independence_group`，VACANT 计数按组而非按条（:965, :1033）。run_02 中 7 条证据帧号互异、位姿互异（4+3 个独立组），无重复计数。
- **时效**：run_02 证据帧跨度 15161967–15162117（150 帧 < 300）；重评估帧跨度 125 帧 < 300——无陈旧排除失真。

### 1.3 裁决

**P0 融合成立。** 证据不是"只保存在日志中"——普通绑定的占用判定真实进入最终决策并决定了 REFUSED 结果；不存在被静默丢弃、覆盖或降级的可信反向证据。

## 2. P1 视觉质量门控 —— 独立复算

### 2.1 实现（实读核实）

- `image_quality.py`：纯 Python 直方图指标（亮度均值/std/p05/p50/p95、动态范围、暗/亮/有效像素比、平均绝对梯度、边缘比），6 类硬门控（ROI_TOO_SMALL/LOW_VALID_PIXELS/NEAR_BLACK/OVEREXPOSED/LOW_DYNAMIC_RANGE/NO_STRUCTURE），**任一硬门控失败即 FAIL 且 score=0，分数不可抵消缺陷**（:319-327）；`quality_score` 仅展示，证据资格由 `image_quality_status` 与几何门控决定（`assess_evidence_acceptance` 只读 `quality_failed`，不读分数，binding_recovery.py:285）。
- 邻车几何：`parking_entities.py` 新增多边形相交（Sutherland-Hodgman）、bbox 交集比、cuboid 投影；真实 CARLA 车辆包围盒 → `intrusion_3d_ratio`（footprint∩bay/bay）与 `visual_overlap_2d_ratio`（投影 bbox∩目标 ROI/目标 ROI）；附近（<20m）车辆无法投影时 `occluder_unknown=True`。
- 门控规则（assess_evidence_acceptance，binding_recovery.py:256-361）：非全角点在帧或质量 FAIL → NOT_VISIBLE；3D 侵入 ≥0.10 → OCCLUDED；3D 侵入 >0 或 2D 重叠 ≥0.05 或遮挡未知 → PARTIALLY_VISIBLE；**PARTIALLY_VISIBLE 下 VACANT 排除、OCCUPIED 仍可接受**；身份未确认一律排除。

### 2.2 独立复算（评审人自写解码器与指标实现）

**run_02 七个视角（ROI 指标与代码记录逐位一致）：**

| 视角 | 记录 mean/p95/valid/grad | 我的复算 | 判定 |
|---|---|---|---|
| normal v1 | 76.827/124/0.986517/3.44 | **完全一致** | PASS |
| normal v_left | 75.914/127/0.972337/4.265 | **完全一致** | PASS |
| normal v_left2 | 79.326/128/0.992662/3.958 | **完全一致** | PASS |
| normal v_high | 70.082/123/0.995768/4.541 | **完全一致** | PASS |
| recovery v1_volume | 90.91/185/0.970797/5.341 | **完全一致** | PASS（但 overlap 0.379 → VACANT 排除） |
| recovery overhead | 2.232/8/0.057098/1.383 | **完全一致** | **FAIL（LOW_VALID_PIXELS+NEAR_BLACK）** |
| recovery left_volume | 95.129/185/0.977207/4.951 | **完全一致** | PASS |

**A. 01A 近黑图不再可能成为有效 VACANT 证据**：01A 的 overhead 视角在**原始帧（无绘制线框）**上复算得 mean=2.224、valid=0.057、p95=8 → `NEAR_BLACK+LOW_VALID_PIXELS`；与 run_02 同机位复测值（2.232/0.057）确定性一致。带线框的 01A 存档裁剪图复算 mean=8.196、valid=0.125 → 同样 FAIL。无论有无线框均被拒。✓

**B. 01A 邻车重叠视角被正确识别为不确定性**：v1_volume 质量本就 PASS（复算 mean=90.8/valid=0.97）——系统没有误判其亮度，而是通过几何门控（overlap 0.379 ≥ 0.05 → PARTIALLY_VISIBLE → VACANT 排除）识别了无法排除邻车侵入的不确定性。✓ 与我在 01A 评审中的像素级发现（体积左段 34-39% 高亮车辆状内容）相互印证。

**C. 低亮度有效图像不被一刀切拒绝**：四个正常视角（mean 70–80）全 PASS；合成测试覆盖 shadow（0.35×）、low_light（0.20×）、backlit → PASS（test_image_quality.py:83-97）。✓

**D. 质量分数非形式化**：`severe_occlusion_cannot_be_masked_by_high_quality_score`（score>0.8 + intrusion 0.40 → 仍排除）+ 代码只读 status 不读 score。✓

**preflight 交叉验证**：`preflight/metrics.json` 为相机-only（无模型字段），v1 的 bay03 bbox 与 01A 记录逐位一致（374.31,254.14,798.17,282.47 —— 同机位确定性投影），重叠值与 run_02 记录一致（0.565317 等）。

### 2.3 裁决

**P1 质量门控成立。** 指标可独立复现、门控不可被分数抵消、两类 01A 问题图像分别被亮度门控与几何门控正确处理、正常低亮度不误杀。

## 3. P2 决策安全性（失败分支逐项验证）

代码逐行审查 + 16 项融合测试 + 评审人临时构造的三条对抗用例：

| 安全性质 | 验证方式 | 结果 |
|---|---|---|
| 新鲜可信 OCCUPIED 不被 VACANT 覆盖 | 代码（:1011-1023，accepted_occupied 优先，无多数表决）+ `test_occupied_vacant_conflict_is_not_resolved_by_majority`（2 vacant vs 1 occupied → OCCUPIED）+ `test_three_normal_occupied_plus_two_recovery_vacant_is_not_bound`（01A 场景形状 → OCCUPANCY_CONFLICT/refused） | ✓ |
| 未解决冲突不能 BOUND | 临时用例：occupied 质量FAIL + 2 条优质独立 vacant → **UNKNOWN/UNRESOLVED_OCCUPIED_SIGNAL**，binding=unverified | ✓（行为正确，但**无直接单元测试**，见 §6-P3） |
| 被排除 occupied（身份未知）不转 VACANT | 临时用例：occupied identity=UNKNOWN + 2 vacant → UNKNOWN/UNRESOLVED_OCCUPIED_SIGNAL | ✓ |
| 3D 侵入遮挡下 occupied 仍可接受 | 临时用例：occupied intrusion=0.4 + 2 vacant → OCCUPIED/OCCUPANCY_CONFLICT（物理侵入本身即占用证据，语义合理） | ✓ |
| UNKNOWN 不能转 VACANT | `assess_target_occupancy`:1032（accepted_vacant 且无 accepted_unknown 才可能 VACANT）+ `test_low_quality_vacant_is_not_counted` | ✓ |
| 身份不确定不能证明 VACANT | `test_identity_unknown_cannot_prove_vacant` → unverified；run_02 的 v1 空响应证据被 `IDENTITY_UNCONFIRMED` 排除 | ✓ |
| 低质量不能作有效 VACANT | `test_near_black_evidence_cannot_be_visible` + run_02 overhead 实测 FAIL | ✓ |
| 重复视角不增独立数 | 同 frame（`test_same_frame_is_not_an_independent_view`）、同 SHA 异 frame（`test_same_image_hash_is_not_an_independent_view`）、同位姿（`test_correlated_views_are_not_independent`，0.05m → 同组） | ✓ |
| 排除可追溯 | 每条排除带 reason code；`ignored` 记录 WRONG_BAY/stale/duplicate；`test_stale_evidence_has_explicit_reason`、`test_assessment_json_matches_evaluated_evidence` | ✓ |
| 仅充分可信才 BOUND | `test_only_sufficient_independent_credible_vacant_binds`（BOUND 分支唯一正向测试） | ✓ |

**测试执行**：本机复跑 `test_binding_recovery.py + test_image_quality.py + test_evidence_fusion.py` = **42/42 通过**；全量 `tests/vln` = **1600 passed / 13 skipped / 2 failed**、`tests/integration` = **67 passed / 181 skipped / 1 failed**——与报告 §7 完全一致，3 个失败均为既有问题（图片计数×2、AHEAD+RIGHT×1，归因在 01A 评审中已核实，本任务未触碰相关代码）。

**既有测试改动核查**：`test_binding_recovery.py` 仅将测试相机位姿改为按 `frame_id` 区分（`x=-4-frame`, `yaw=-100+15×frame`）——这是对新相关性规则的**正当适配**（同位姿两视角现在只算一组），断言未削弱，14 项语义保留。

## 4. P3 真实 S2 run_02 核验

- **场景/目标真实性**：`scenario_id=S2_w5_aisle_mid`、目标 bay03/park_slot、障碍 bay11（actor 1443，`vln_cap07a_parked_bay11`）；唯一 Session `cap10b01b-S2-r2`。
- **真实模型**：`model_calls.jsonl` 8 条 = 1 goal + 4 普通绑定 + 3 恢复；模型原文保留于 round/recovery JSON。v1 空响应被诚实记录（`parse.ok=false: "model response is blank"`）并作为 EXCLUDED 证据，未伪造、未补写；v_left2 本轮返回 `B: 空闲`（与 01A 的 `占用` 不同——真实模型跨日变化），同样诚实入档。Taichu（PID 5699，已运行 8 天）与 CARLA（PID 284234，已运行 4 天）**均未重启**。
- **三条 occupied 参与评估**：v_left/v_high（普通）+ left_volume（恢复）被 ACCEPTED 并构成 `OCCUPIED_CONFIRMED`——已由我的独立重跑确认（§1.2）。
- **门控确实执行**：全部 7 视角带质量状态/重叠/侵入字段，overhead FAIL 于 NEAR_BLACK——已由指标复算确认（§2.2）。
- **无运动/无绕过**：`authorization.json` = `execution_requests: 0`（附原因）、`motion.json` = `moved: false, segments: 0`；stage revisions 仅 `TARGET_BINDING running(2) → blocked(3)`；Route Arbiter / Verifier / CompletionGate 未到达也未伪造。result.json `SAFE_STOP / parking_completed=false / exit=3`，stdout 尾部正常输出 summary——退出码 3 是 driver 定义的"未完成泊车"返回码，非崩溃。
- **版本一致性（01A 漂移问题已消除）**：全部涉改源码 mtime 为 23:43:39–23:57:43，**早于** run_02 开始（23:58:00 本地），运行后无再修改；`final_git/` 快照 HEAD=`9cd14ce`、tracked 状态与当前树一致。**run_02 由当前代码产生。**
- **清理**：`post_run_world.json` 于 16:04:34 实测世界：`leftover_vln_actors=[]`（运行后实测，非仅 entry 阶段计数——较 01A 是改进）。
- **run_01 缺陷披露属实**：run_01 四轮普通绑定 `candidate_quality` 全空（实查）；`result.json.error = ResponseMismatchError: … sent='cap08c-02-stage-binding-blocked' received=None`（实查）；`labelled` 修复（carla_vln_bind_target.py:775）与 `to_summary()` 压缩（binding_recovery.py:539，run_02 Context 摘要实测 5,898+4,722≈10.6K 字符，与报告 11,410 同量级）均在当前代码中。run_01 被正确地不用于裁决。
- **REFUSED 是否符合证据**：是——3 条可信 OCCUPIED（2 普通 + 1 恢复，独立视角）、0 条可信 VACANT，事实层面 bay03 本场景真值为空，但可视证据因邻车重叠无法确认空闲，安全拒绝是当前证据状态下唯一正确决策。**不因未泊车而判失败。**

## 5. 逐项裁决表

| # | 报告声明 | 裁决 | 依据 |
|---|---|---|---|
| 1 | §1 普通绑定 4 证据全部转为 `TargetOccupancyEvidence` 并与 3 恢复观测同集合 | **VERIFIED** | 代码 :681-693/:360；all_evidence.json 4+3；独立重跑 ALL MATCH |
| 2 | §1 原始 S2 三条 occupied 离线重评估均 ACCEPTED 并驱动 OCCUPIED_CONFIRMED | **VERIFIED** | reassessment.json 6 输入 SHA 全吻合 01A 实文件；输出 3 accepted occupied |
| 3 | §1/§6 overhead `valid=0.057` 被 LOW_VALID_PIXELS/NEAR_BLACK 排除 | **VERIFIED** | 独立复算 0.057098（run_02）/0.057022（01A 原始帧）逐位一致 |
| 4 | §1 邻车重叠 0.38–0.59 下 VACANT 被 VISUAL_ADJACENCY 排除 | **VERIFIED** | 7 视角重叠值跨文件一致且与报告表逐一吻合；排除原因入档 |
| 5 | §5.2 run_02 最终 OCCUPIED_CONFIRMED、3 接受/4 排除、source_counts | **VERIFIED** | 独立重跑 18 字段全部一致 |
| 6 | §5.2 无运动/无执行请求/无绕过/清理完整 | **VERIFIED** | authorization=0、motion=false、stage 2→3、post_run_world 残留 0 |
| 7 | §5.3 v1 空响应被排除且不影响最终拒绝 | **VERIFIED** | round_00_v1.json parse fail 原文在档；identity_uncertain_ids=[v1] |
| 8 | §7 测试 42 通过；全量 1600/13/2 与 67/181/1 | **VERIFIED** | 本机复跑数字逐一吻合；失败归因既有 |
| 9 | §5.1 run_01 两缺陷（质量为空/Context 95,266 字符 ResponseMismatch） | **VERIFIED**（95,266 字符数值本身无存档可复算，ResponseMismatchError 与质量为空已实证） | run_01 实查 |
| 10 | §6.1 真实图像质量表 | **VERIFIED_WITH_LIMITATION** | v1/overhead/v1_volume 行与存档吻合；**v_left/v_left2/v_high 行的数值（81.0/80.5/72.4，梯度 6.57/7.63）在任何存档工件（preflight/run_02/reassessment）中均不存在**（存档均为 75–80/3.4–4.5），疑似来自未存档的中间计算；PASS 结论本身稳健（所有存档变体均以大裕度 PASS） |
| 11 | §9 已证明/未证明边界（BOUND 未验证、泊车链路未到达、阈值普适性未证明） | **VERIFIED** | 与独立核查一致，报告未夸大 |
| 12 | §2/§8 Git/工作区/架构约束（未 commit、未改 Agent-Kernel、单 Session、无新状态机） | **VERIFIED** | git status 比对、Agent-Kernel mtime 早于本任务、stage_revisions、纯函数模块 |

## 6. 问题清单

| 编号 | 级别 | 问题 | 位置/证据 | 最小修复建议 |
|---|---|---|---|---|
| 1 | **P2** | **BOUND 路径未在真实场景验证 + S2 类场景结构上不可能绑定**：bay11 障碍使全部视角 2D 重叠 0.33–0.59 ≥0.05 → 永远 PARTIALLY_VISIBLE → 任何 VACANT 永不被接受 → 本场景只能 REFUSED/UNKNOWN。"恢复 bay03 绑定"的原始目标在该场景类下不可达（报告 §10.5/§10.6 已如实承认为安全取舍）。 | assess_evidence_acceptance 门控；run_02/preflight 重叠值 | 在真实空闲场景验证 VACANT_SUFFICIENT→BOUND 全链（含后续泊车）；中期可做目标体积多边形内的邻车掩码替代整视角排除 |
| 2 | **P3** | `UNRESOLVED_OCCUPIED_SIGNAL` 安全分支无直接单元测试（本次以临时用例验证行为正确：occupied 质量FAIL/身份未知 + 2 优质 vacant → 均为 UNKNOWN，绝无 VACANT/BOUND） | binding_recovery.py:1024-1031；tests/vln/test_evidence_fusion.py 无对应用例 | 增补 2 个用例（质量排除、身份排除） |
| 3 | **P3** | 拒绝路径无显式 `session.close`（run_02 stdout `"close": null`；报告 §9/§10.2 已承认） | run_02_stdout.log | REFUSED/SAFE_STOP 后调用 session.close 并记录 |
| 4 | **P3** | 空模型响应无有界重试，本轮证据作废（已诚实排除）；同一真实模型本轮 v_left2 由 01A 的占用翻转为空闲——单视角模型输出漂移现实存在，当前融合规则已能安全消化 | round_00_v1.json | 单次可审计重试或 MODEL_EMPTY 独立证据类型（报告 §10.1） |
| 5 | **P3** | 报告 §6.1 表 v_left/v_left2/v_high 数值无存档溯源（与 preflight/run_02/reassessment 三处存档均不符）；run_01 的 95,266 字符数值同样无存档可复算 | §5 裁决表 #9/#10 | 报告数值应标注来源文件或以存档指标重生成 |
| 6 | **P3** | 01A 重评估的 2D 邻接输入取自 01B preflight 同机位测量而非从 01A 帧重算（需 CARLA actor 几何，无法离线重算）——混合输入已在报告 §4 披露；机位一致性经 bbox 逐位吻合佐证 | reassessment.json note | 保持披露即可；或将 preflight 几何快照一并入档 |
| 7 | **P3** | 次要代码事实：`ACCEPTANCE_DEGRADED` 为不可达状态（`assess_evidence_acceptance` 从不返回，评估循环中视同排除）；`excluded_count` 计入重复/陈旧项（=raw−accepted 而非排除表长度）；视角分组仅与组代表比较（传递性边缘）；恢复循环无 OCCUPIED 早停（正常阶段已确认 OCCUPIED 仍会消耗 3 次恢复调用） | binding_recovery.py:888-889/:1089/:708-734；live driver :339 | 清理或文档化；恢复触发前检查 normal_assessment |

无 P0/P1：未发现伪造、绕过、不安全绑定或可信反向证据被忽略。

## 7. 最终七问

1. **P0 跨来源证据融合是否成立？** —— **成立**。代码路径完整、恢复与普通证据同一模型同一集合、独立重跑与存档输出逐字段一致、16 项融合测试通过。
2. **P1 图像质量门控是否成立？** —— **成立**。7/7 真实视角指标独立复算逐位一致；近黑图确定性拒绝（原始帧与带框图均 FAIL）；邻车重叠图以几何门控识别不确定性；低亮度/阴影/背光不误杀；分数不可抵消硬缺陷。
3. **原始 S2 的三个 OCCUPIED 是否被正确处理？** —— **是**。离线重评估（输入 SHA 全部实证为 01A 原件）三条全部 ACCEPTED 并驱动 OCCUPIED_CONFIRMED；run_02 的 2 普通 + 1 恢复 occupied 亦被接受。
4. **是否存在可信反向证据被忽略？** —— **否**。所有排除均有 reason code 且可追溯；跨阶段/跨视角冲突显式记录；无多数表决覆盖（1 occupied 对抗 2 vacant 仍是 OCCUPIED；被排除的 occupied 信号强制降级 UNKNOWN）。唯一"未参与"的是 01A 历史证据在 run_02 中的角色——它们属于不同运行，已由离线重评估单独处理，属正确设计。
5. **真实 S2 是否得到验证？** —— **作为安全拒绝得到验证**。REFUSED/OCCUPIED_CONFIRMED 与证据状态一致；无运动、无执行请求、无绕过；运行代码=当前代码；运行后世界干净。BOUND 与完整泊车链路本轮未发生、未验证（报告如实承认）——按本任务验收标准（允许 REFUSED）这是正确的通过方式。
6. **CAP-10B-01B 是否可以关闭？** —— **可以，以 ACCEPTED_WITH_NOTES 关闭**。两个 P1 修复经独立核实成立；遗留项均为非阻塞（见 §6），其中"BOUND 真实场景验证"应作为下一能力任务的输入而非本任务扣分。
7. **若不能关闭，最小剩余修复是什么？** —— 不适用（可关闭）。建议的后续最小集：① 补 UNRESOLVED_OCCUPIED 两个单元测试；② 拒绝路径显式 session.close；③ 空响应有界单次重试；④ 在真实空闲场景验证 BOUND→泊车全链；⑤ 报告 §6.1 数值溯源修正。

## 8. 与 CAP-10B-01A 评审结论的对应关闭

| 01A 评审问题 | 01B 状态 |
|---|---|
| P1-1 跨来源证据未融合 | **已修复并独立核实**（§1） |
| P1-2 无视觉质量门控（近黑图计为 VACANT） | **已修复并独立核实**（§2） |
| P2-5 邻车重叠无法排除侵入 | **已通过几何门控处理**（VACANT 排除；代价见 §6-1） |
| P2-3 01A §7.3 预检声明无存档 | 本轮 preflight 已存档（相机-only，metrics.json+PNG）|
| P2-4 代码-证据版本漂移 | **已消除**（源码 mtime < 运行时刻；final_git 快照一致） |
| P3 收尾 actor 销毁/残留计数 | **改进**（post_run_world 运行后实测残留 0） |
| P3 测试覆盖缺口 1-3 | **已补**（融合 16 + 质量 12；新增缺口见 §6-2） |

—— GLM-5.3 独立评审，2026-11-01
