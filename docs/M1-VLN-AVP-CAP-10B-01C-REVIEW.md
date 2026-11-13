# M1-VLN-AVP-CAP-10B-01C-REVIEW（独立评审）

- 评审人：GLM-5.3（独立评审角色，非实施者）
- 评审日期：2026-11-01
- 评审对象：`docs/M1-VLN-AVP-CAP-10B-01C-RESULT.md`（执行者自评：**PARTIAL**）
- 评审对象任务：Target Binding Positive-Path & Spatial Occlusion Recovery —— 将 2D 投影重叠与真实视觉遮挡分离、集成统一 Evidence Assessment、并以 F1（原始 S2）/F2（真实空闲车位正向）两次真实实验验证

---

## 1. 最终裁决

**PARTIAL（维持执行报告自评）。**

理由（简）：空间遮挡重写与统一证据集成**真实、正确、未削弱 01B 安全性**（三项均有源码、测试与独立复算证据）；F1 安全拒绝**正确**（遮挡比例 7/7 经评审人独立实现的采样+线段求交精确复算）；F2 两次运行的真实失败确由**单条 v_high 模型语义误判**驱动——评审人验证：该条证据按既定规则被正确接受（代码执行无误），且去掉它之后两次运行的证据集都会达成 `VACANT_SUFFICIENT → BOUND`（正向路径在真实数据上已打通，唯一阻断是模型语义错误）。按任务验收标准，真实正向 BOUND 未成立，故只能 PARTIAL；不得通过放宽冲突规则换取 BOUND。

## 2. 评审范围与只读声明

实际检查：执行报告全文；`initial_git/`、`final_git/` 快照与 `code_hashes.txt`（8/8 与当前文件 SHA 一致）；源码 `src/vln/carla/occlusion_geometry.py`（全 728 行）、`binding_recovery.py` 新版判定与融合、`image_quality.py` mask_polygons、`carla_vln_bind_target.py` 遮挡集成、`parking_scenarios.py` schema 修复；测试 `test_spatial_occlusion.py`（19 项逐条核对）、`test_cap10a01_scenarios.py` 新增 2 项及既有 01B 42 项；F1/F2×2 全部 result/all_evidence/evidence_assessment/round/recovery JSON、post_run_world_check、stdout 日志（含 attempt-1 配置错误日志）；**独立复算**：F1 七视角遮挡比例（自写采样/分类/求交）、F2 两次融合评估重跑、v_high 像素跨运行比对、去 v_high 反事实评估；复跑目标测试集、`tests/vln` 全量与全仓库 pytest。全程只读，未修改任何文件，未运行 CARLA/Taichu，未改变 Git 状态与环境。

## 3. 空间遮挡实现评审

**LOS 几何（`segment_intersects_box`，occlusion_geometry.py:338-381）——正确。** 世界坐标系下 OBB slab 求交：`t∈[0,1]` 严格限制（`t_max>ε and t_min<1-ε`），目标后方遮挡物因区间 `t_min>1` 被正确排除；零方向分量按平行处理；相机在盒内返回遮挡（保守）；边界接触带 ε 容差。相机与采样点同用 `CameraPose`（与既有 bay 投影同一已验证实现）。**评审人独立实现得到与记录完全一致的比值**（见 §6）。

**四区域采样——合理。** critical=标线内缩 0.35m 的内部、三层高度（0.05/0.45/0.85m，覆盖地面-车轮-车身带）；boundary=边缘带同三层；surface=地面；upper=1.15/1.65m 仅辅助（`test_high_view_sees_upper_volume_but_still_checks_low_band` 证明上部可见不能替代低带）。分母语义：`occluded_ratio=occluded/in_frame`，整区出帧时保守取 1.0（:521-530）。采样 0.25m 对车辆尺度遮挡物足够（bay ~10.4×2.5m，每层 300-500 点）。**边界备注（P3）**：部分出帧的 critical 采样不降低可观察比例（分母仅含 in_frame），存在"半数出帧+零遮挡→ratio 0"的理论窗口，现有测试未覆盖；实际运行中该窗口被 `all_corners_in_frame` 门控压缩。

**阈值——有依据，语义一致。** `>=0.50→OCCLUDED`、`>=0.10→VACANT 排除`、`boundary>=0.50` 仅记 note（binding_recovery.py:385-411，边界使用一致的 `>=`）。真实标定锚点：S2 低视角实测 0.59-0.61（任何 <0.5 阈值同样拒绝）、v_high 0.443（在 0.10-0.50 区间被正确部分排除）、后置对照 0.0（正确接受）。阈值没有为了通过 S2 而放水——S2 依旧被拒绝。

**未知几何——保守且如实声明。** `verified=True` 仅表示"动态 vehicle/walker cuboid 的几何 LOS 已测且无未知遮挡物"；静态结构不进入测量，`geometric_uncertainty.notes` 与 `method_is_pixel_level=False` 在每条证据中声明。不可将 `verified` 扩大解释为"场景无遮挡/语义可判定"——F2 恰是反例（报告 §8.1 已如实承认）。

**mask_polygons（image_quality.py:215-297）——正确。** 仅统计落入区域凸包内的像素（`_inside_any(x+0.5,y+0.5)`），`sample_count` 只计掩码内样本（样本守恒成立，`test_region_mask_measures_only_its_own_pixels` 验证）；硬门控（近黑/过曝/低动态/无结构/有效像素/ROI 过小）未改动；区域质量与几何遮挡分别记录、互不抵消。

## 4. Evidence Assessment 与安全融合评审

**01B 向后兼容——成立。** `occlusion_verified=False`（默认）时分支序列与 01B **逐条对应**（not-corners→NOT_VISIBLE；quality→NOT_VISIBLE；intrusion≥0.10→OCCLUDED；intrusion>0 或 overlap≥0.05→PARTIALLY；occluder_unknown→PARTIALLY；否则 VISIBLE；接受规则不变）；新参数默认值不改变旧调用者；01B 42 项测试全部保留并通过。

**统一入口——成立。** 普通（carla_vln_bind_target.py:450→:634）与恢复（:1127→:1361）证据走同一 `_occluder_boxes`→`assess_local_occlusion`→`assess_evidence_acceptance`→`assess_target_occupancy` 链；两类证据都携带 `occlusion_metrics`，同受融合层防御检查约束。

**防御性——在位。** ① `occlusion_verified=True` 缺 critical 比例 → `ValueError`（:367-370）；② 融合层独立复核：VACANT 证据即使自称 VISIBLE，其 `occlusion_metrics.verified=True` 且 `critical≥0.10` 仍被强制排除（assess_target_occupancy 内 defense-in-depth 块，`test_fusion_rejects_vacant_record_whose_own_metrics_are_occluded` 直测）；③ 比例越界 [0,1] 拒绝。两个入口均无法绕过。

**01B 安全规则——全部保留。** OCCUPIED 优先且冲突不做多数表决（F1/F2 两次真实运行 reasons 含 "not resolved by majority"）；被排除 OCCUPIED → `UNRESOLVED_OCCUPIED_SIGNAL`（本任务补上 01B 评审指出的覆盖缺口：`test_unresolved_occupied_excluded_by_quality_blocks_vacant_binding` / `..._by_identity_...` 两项直接单测）；身份/质量门控、去重（sha OR frame）、independence_group（≤0.5m/≤8° 同组）、新鲜度（300 帧）不变。

**策略备注（P3）**：OCCUPIED 证据在 OCCLUDED 可见性（critical≥0.50）下仍被接受——F1 的两条被接受 occupied 视角 critical 均为 0.597。这是 01B 既有规则（部分可见仍可支持 occupied）的延续，方向保守（只会导致拒绝而非放行），但在模型把邻车误读为目标车时会放大误拒——属能力-安全取舍，非本任务缺陷。

## 5. 测试与回归评审

- 目标集：报告 §10 命令（5 文件）实测 **70 passed**；报告 §5.2 的 **101** 在存档日志中存在（`targeted_after_changes.txt`: "101 passed in 0.60s"）但**构成未在报告中列出**，评审无法从任一文件组合复现 101（P3：文档缺口，非结果造假——全量结果可独立复现）。
- `tests/vln` 全量：**1621 passed, 13 skipped, 2 failed**（图片计数×2）✓ 复现。
- 全仓库：**3 failed, 1688 passed, 194 skipped**（+`test_vln_nav_09` AHEAD+RIGHT）✓ 精确复现（甚至同为 23.31s）。
- 3 个失败归因维持既有结论：`images/*.png` 12 个文件 mtime 为 10-16/10-17（早于本任务）；`src/vln/nav/` 既有导航校验代码零调用关系（本任务仅新增 `occlusion_geometry.py`，未触碰 nav 校验路径）。
- 新增 19 项空间遮挡测试**无 mock**：使用真实 S2 相机位姿、bay03 多边形与真实 charger cuboid（2.503×0.94×0.70），贯穿 `assess_local_occlusion`→`assess_evidence_acceptance`→`assess_target_occupancy`→`build_recovery_binding` 全链；"后置遮挡物投影重叠 0.066 但关键遮挡 0.0 → VACANT 接受"的对照测试直接证明 B/C 分离。2 项 schema 测试覆盖 None/空串/未知 bay。

## 6. F1 真实实验评审

逐项核验（全部通过）：

1. 真实模型请求与原文：4 轮普通 + 3 恢复的 `model_text` 逐字在档（v_left/left_volume 为占用判定，其余空闲），与报告表一致。
2. 同帧对应：每条证据的 frame/身份/质量/遮挡/接受状态来自同一 round/recovery JSON，`all_evidence.json` 汇聚一致。
3. **遮挡比例独立复算：评审人以自写采样（0.25m 网格/0.35m 边缘带/三层高度）+自写线段-盒求交，对 7 个视角全部复算，与记录值精确到小数点后 6 位一致**（0.5875/0.596875/0.60625/0.442708/0.5875/0.40625/0.596875）。遮挡测量是真实几何计算，非编造。
4. 5 条 VACANT 排除原因：4 条 `TARGET_REGION_OCCLUDED`（critical 0.44-0.61，实测）+ 1 条近黑质量 FAIL——**无一条因 2D 投影重叠被排除**（R2 的真实执行路径证据）。
5. 2 条 OCCUPIED（v_left、left_volume）满足身份 CONFIRMED/质量 PASS/新鲜（帧距 ≤150<300）。
6. `OCCUPIED_CONFIRMED` 由 2 条真实接受证据驱动（accepted=2, source_counts 各 1）。
7. 无运动：approach/verification/alignment/entry/final 全部 `None`，stage revisions 仅 running(2)→blocked(3)。
8. 清理：`post_run_world_check.json` 运行后实测 `leftover_vln_actors=0`。

**F1 判定：安全拒绝正确，拒绝依据已从"投影重叠"升级为"实测关键区域不可观察"。** 备注（P3）：本批运行目录缺少 `model_calls.jsonl`（01B 有；模型原文保留于各视角 JSON，证据完整性小幅回退）。

## 7. F2 真实正向实验评审（六层区分）

**物理 Ground Truth**：成立。`scenario_config.parked_obstacle_bay=null`、`parked_obstacle=None`、spawn 标签 `SPAWN_W5_WITH_NO_OBSTACLE`、两次运行后世界 `vln_actors=[]`/`leftover=0`（actor_count 16 为地图静态 actor）。bay03 真实空闲。两次运行独立（Session r1/r2、帧号段 156xxxxx/194xxxxx、相隔 8 小时）。

**几何可观察性**：F2 全部 7 视角 `verified=True`、critical=0.0、四区域全采样在帧内（v_high: surface 420/420、critical 960/960、boundary 300/300、upper 840/840）。无任何动态遮挡物——几何层面完全可观察。

**图像质量**：v_high 质量 PASS（0.964/0.9643，两次一致）；其余 6 视角 5 PASS + 1 近黑 FAIL（overhead，与前两轮任务一致）。

**模型语义判断**：两次运行 v_high 均输出 `A: 空闲, B: 占用, Selected: A`（**逐字节相同**），而 B=bay03（标签映射经 candidates 表核实：A=bay11 距 7.5m、B=bay03 距 11.8m，near_to_far 排序正确；`B: 占用`→bay03 occupied 映射无误）。评审人像素级比对：两次 v_high 的 bay03 ROI 裁剪 mean|Δ|=0.99/max 7（确定性重复）；**且 F1（判"空闲"）与 F2（判"占用"）的同一 ROI 内容几乎相同（mean|Δ|=0.69）**——ROI 内静态结构（车位后部亮色结构，与报告所称挡墙/上翻梁位置一致的图像证据存在）本身不变，判定却随场景上下文（A 位有无真车）翻转；F1 的 v_high 还把真实停有障碍车的 bay11 判成"空闲"。结论：v_high 的占用回答是**可重复、上下文依赖的模型语义错误**，不是固定的"图像里有一辆像车的结构"。报告将具体结构指认为"混凝土挡墙/上翻梁"是合理推断但未达像素级证实（同一像素在 F1 被判空闲）。

**Evidence Acceptance**：v_high 证据按既定规则被正确接受——身份 CONFIRMED、质量 PASS、critical=0 verified、新鲜、独立位姿、OCCUPIED 语义证据要求（部分/完全可见即可）满足。**代码执行规则正确；感知结果错误——两者已明确区分。**

**最终 Binding Decision**：融合评估两次均 `OCCUPANCY_CONFLICT / OCCUPIED`（occupied_ids=[v_high] 单条，无重复计数、无同帧/同 SHA 重复、来源区分正确）；评审人以当前代码从记录输入独立重跑两次评估 **ALL MATCH**。按 01B 规则（任一可信 OCCUPIED 优先、冲突不做多数表决）必须拒绝——**安全拒绝正确**。

**正向 BOUND**：两次运行均未出现 `VACANT_SUFFICIENT`/`BOUND`，未进入 APPROACH，无执行请求、无运动。**评审人反事实验证：从两次运行的证据集中仅去掉 v_high 一条后，评估均变为 `VACANT_SUFFICIENT` 且 `build_recovery_binding → bound`（r1 5 条 vacant、r2 4 条 vacant，多独立组）**——证明 01B 遗留的"S2 类场景结构上不可能绑定"已被本任务真实解除，正向路径完整在位，唯一阻断是单条模型语义误判。不能用该反事实或单元测试替代真实运行结论：**真实正向 BOUND 未验证**。

## 8. DeepSeek 报告声明逐项裁决

| # | 声明 | 裁决 | 依据 |
|---|---|---|---|
| R1 | 空间遮挡判定重写完成 | **CONFIRMED** | occlusion_geometry.py 全文审查（slab 数学正确）；F1 七视角比值独立复算 7/7 精确吻合；19 项真实几何测试 |
| R2 | 2D 投影重叠不再单独拒绝 VACANT | **CONFIRMED** | verified=True 分支中 overlap 仅入 `occlusion_notes`（binding_recovery.py:404-412）；后置遮挡物单测（重叠 0.066/遮挡 0.0→接受）；F1 五条排除理由均非 2D overlap |
| R3 | 01B 安全回归未退化 | **CONFIRMED** | 默认分支逐条对应 01B；42 项 01B 测试保留通过；全量 1621/13/2 与全仓 1688/194/3 精确复现 |
| R4 | 普通/Recovery 统一进入 Evidence Assessment | **CONFIRMED** | 两入口同一几何测量+同一接受门控+同一融合（:450/:634 与 :1127/:1361）；F1/F2 重跑 ALL MATCH |
| R5 | F1 安全拒绝正确 | **CONFIRMED** | §6 全项；比值独立复算；无运动；世界清理实测 |
| R6 | F2 两次冲突均由 v_high OCCUPIED 导致 | **CONFIRMED** | 两次 occupied_ids 均仅 [normal_04_v_high]；单条、无重复、去重正确；反事实去此条即 VACANT_SUFFICIENT |
| R7 | v_high 误判属模型语义错误 | **CONFIRMED_WITH_NOTES** | Ground truth 空闲实证；标签映射核实无误；代码按规则正确接受；2/2 逐字节可重复。备注：①"挡墙/上翻梁"的具体指认是推断而非像素证实；②评审新发现：同一 ROI 在 F1（A 位有车）被判"空闲"、F2（全场无车）被判"占用"，且 F1 的 v_high 同时把真有车的 bay11 误判"空闲"——误判呈上下文依赖的双向不稳定，进一步支持"模型语义"归因 |
| R8 | F2 安全拒绝正确 | **CONFIRMED** | 规则要求拒绝（可信 OCCUPIED 优先/无多数表决）；执行与记录一致（独立重跑 ×2 ALL MATCH）；未建议任何放宽 |
| R9 | 真实正向 BOUND 未成立 | **CONFIRMED** | 两次运行无 VACANT_SUFFICIENT/BOUND/APPROACH/运动；反事实与单元测试不能替代真实运行 |
| R10 | 最终裁决 PARTIAL | **CONFIRMED** | 符合验收标准 §11-C：实现与安全回归成立、F1 成立、F2 正向未成立 |

## 9. 问题清单

| 编号 | 级别 | 问题 | 归类 |
|---|---|---|---|
| 1 | **P2** | F2 正向 BOUND 未成立——根因为模型在高视角把静态结构/空场景误判为占用（上下文依赖），叠加"任一可信 OCCUPIED 即拒绝"的保守规则。非本任务实现缺陷；不能通过修改安全规则解决 | 模型语义错误 + 安全策略保守拒绝 |
| 2 | **P3** | 报告 §5.2 目标集"101 passed"的文件构成未列出，§10 复现命令实测 70 项（存档日志确为 101）；全量结果可复现，仅集合构成不可复现 | 文档/证据改进 |
| 3 | **P3** | `OccluderBox.to_metadata` 不记录 yaw/axes，离线审计需假设遮挡盒轴对齐（本场景 charger yaw≈180° 对称故成立）；旋转遮挡物的未来审计不可完整复算 | 实现改进建议（非缺陷） |
| 4 | **P3** | critical 区域部分出帧时 occluded_ratio 分母仅含 in_frame 样本，存在"半数出帧+零遮挡→0"理论窗口（未被测试覆盖；实际被 all_corners_in_frame 门控压缩） | 实现边界条件 |
| 5 | **P3** | F1/F2 运行目录缺 `model_calls.jsonl`（01B 有）；模型原文保留于各视角 JSON，汇总证据链回退 | 证据完整性 |
| 6 | **P3** | OCCUPIED 在 OCCLUDED 可见性（critical≥0.50）仍被接受（01B 既有规则延续）——F1 的两条被接受 occupied 恰是邻车被误读为目标车的情形；方向保守但放大误拒 | 安全策略取舍（记录，不建议本任务修改） |
| 7 | **P3** | `occlusion_verified=True` 仅覆盖动态 actor LOS；静态结构不在测量内（已在每条证据 notes 声明、报告 §8.1 承认）——任何下游消费不得将其读作"语义可判定" | 实验设计限制（已披露） |

无 P0/P1：未发现几何实现错误、01B 规则削弱、双入口不一致、证据不实或可导致错误放行 VACANT 的缺陷。

## 10. 最终验收意见

- **本任务实现是否可以接受**：可以。空间遮挡与统一证据评估的实现质量高、测试真实、证据链完整可复算。
- **空间遮挡改进是否真实成立**：是。B（投影重叠）与 C（视觉遮挡）经代码、后置遮挡物对照测试与 F1 七视角独立复算三重证实已分离；3D 侵入（A）强语义保留；可观察性（D）四区域实测。
- **01B 安全能力是否保留**：是。默认路径逐字节兼容、42 项安全测试通过、防御性检查新增两处、`UNRESOLVED_OCCUPIED_SIGNAL` 覆盖缺口已补两项直接测试。
- **F1 是否成立**：成立。安全拒绝正确且拒绝理由已升级为实测遮挡。
- **F2 是否成立**：作为**安全拒绝**成立（规则执行正确、归因清晰）；作为**正向验证**不成立。
- **真实正向 BOUND 是否成立**：不成立。两次真实运行均 `OCCUPANCY_CONFLICT` 拒绝，未进入 APPROACH。评审人证实正向链路本身已打通（反事实去单条误判证据即 BOUND），阻断点在模型语义而非系统实现。
- **DeepSeek 的 PARTIAL 是否应维持**：**应维持**。依据验收标准 §11-C 的准确情形；报告对"实现完成"与"能力未验证"的区分诚实且与全部原始证据一致。

## 11. 本任务最小后续修复项

**本任务代码无需为获得 BOUND 修改任何安全规则**——F2 失败已被四层证据（Ground Truth 空闲、规则正确执行、标签映射无误、可重复模型误判）归因为模型语义错误，而非实现缺陷。不建议也不应通过多数表决、降低 OCCUPIED 权重或放宽冲突规则获得 BOUND。

不构成验收阻塞、但属本任务范围内的最小修补（P3）：

1. 在报告中列出"101 项目标集"的准确文件构成（或以 §10 命令的 70 项为准修正文字）。
2. `OccluderBox.to_metadata` 增加 yaw/axes，使遮挡测量可对旋转遮挡物离线复算。
3. 为"critical 区域部分出帧"边界补一项测试并明确分母语义。
4. 恢复 `model_calls.jsonl` 汇总写出（与 01B 证据格式对齐）。

—— GLM-5.3 独立评审，2026-11-01
