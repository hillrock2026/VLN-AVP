# M1-VLN-AVP-CAP-10B-01A-REVIEW（独立评审）

- 评审人：GLM-5.3（独立评审角色，非执行者）
- 评审日期：2026-10-31
- 评审对象：`docs/M1-VLN-AVP-CAP-10B-01A-RESULT.md`（执行者自评：**PARTIAL**）
- 评审对象任务：Target Binding Recovery — Original S2（`S2_w5_aisle_mid`，目标 `bay03/park_slot`，障碍车 `bay11`）
- 评审方式：只读。逐文件核对源码（`src/vln/nav/binding_recovery.py`、`scripts/carla_vln_bind_target.py`、`scripts/carla_cap08c02_live_parking.py`、`scripts/carla_cap08c01_session_parking.py`、`src/vln/carla/parking_entities.py`、`src/vln/vlm/binding_prompt.py`）；逐文件核对原始证据（`docs/evidence/vln-avp-cap-10b-01a/`、`docs/evidence/vln-avp-cap-10a-01/S2_w5_aisle_mid/`）；对两张恢复图像做像素级定量分析（亮度统计、线框多边形内/外分类、分带纹理、聚类检测、原始帧交叉验证）；独立复算全部关键指标；复跑离线测试套件。未修改任何文件，未运行 CARLA，未调用模型，未改变 Git 工作区。

## 0. 总体结论

**PARTIAL（与执行报告自评一致，本次独立核查确认该自评成立）。**

- 恢复链路**真实存在并真实执行**：普通 4 视角绑定失败后有界触发 target-only 恢复，单 Session、纯相机、Kernel 授权运动、30/30 验证、`PARKING_COMPLETED`、Session `DESTROYED`——全部证据自洽，未发现伪造。
- 但"基于可信证据完成恢复绑定"的能力主张**不成立**，两点均为独立核查确认的实质性缺陷（执行报告均已如实承认）：
  1. **跨来源相反证据未进入融合**（P1）：普通绑定 3 次 `bay03=occupied` 判定从未传入 `assess_target_occupancy`，`recovery_assessment.json` 中 `ignored=[]`、`reasons=[]`——系统在结构上无法感知冲突。这违反任务约束"不得选择性忽略相反证据"。
  2. **两个决定性视角之一的图像不含可判信息**（P1）：`recovery_01_overhead_volume` 像素级分析确认其近乎全黑（92.9% 像素 <16/255，全图零个 >200 亮度像素、零红色像素，线框外无可辨识内容），却被 `VISIBLE` + `quality_score=1.0` 计为独立 VACANT 证据。另一个视角（`recovery_00_v1_volume`）目标体积左段存在大面积车辆状明亮内容，无法排除 bay11 障碍车尾部侵入目标体积。
- 本次泊车结果在**事实上**正确（场景真值 bay03 为空，车辆确实停入且 30/30），但该正确性来自运气而非证据质量；同一逻辑在执行报告引用的预检中已出现过对占用车位返回 VACANT 的反向错误（该预检声称本次未能找到存档证据，见 §6 裁决表第 10 项）。

---

## 1. 逐项裁决表

| # | 执行报告声明 | 裁决 | 依据（独立核查） |
|---|---|---|---|
| 1 | §2 Git/工作区：分支 `cap-07b-06-final-parking`、HEAD `9cd14ce`、本任务修改 5 个已跟踪文件 + 新增 2 个源文件、未 commit/push | **VERIFIED** | `git status` 逐项吻合；`src/vln/nav/` 既有文件零修改（`git diff --stat HEAD -- src/vln/nav/` 为空）；Agent-Kernel 修改文件 mtime 为 17:58–18:38（CAP-09A 遗留，早于本任务 22:20 起始） |
| 2 | §3.1 `binding_recovery.py` 身份/占用分离与保守融合规则（目标过滤、按 sha 或 frame 去重、陈旧忽略、非可见忽略、任一新鲜 OCCUPIED 否决不做多数表决、VACANT 需 ≥2 独立视角、BOUND/REFUSED/UNVERIFIED） | **VERIFIED** | 代码逐行核对（`assess_target_occupancy` @291，去重 sha OR frame 任一命中 @348-367，"not resolved by majority" @404）+ 14 项单元测试全部通过 |
| 3 | §3.2 `project_bay_volume`（parking_entities.py:269）、`build_target_occupancy_prompt`（binding_prompt.py:82）、`run_target_occupancy_observation`（carla_vln_bind_target.py:530）纯相机不产生运动 | **VERIFIED** | 三个定义位置全部核实；`run_target_occupancy_observation` 函数体仅含取帧/投影/裁剪/画框/调模型/写盘，无控制接口调用 |
| 4 | §3.3 `RECOVERY_VIEWS`(:297)、`_run_binding_recovery`(:308)、CLI `--binding-recovery-max-views/--binding-recovery-min-vacant` 且校验 `2<=min<=max<=3`、cap08c01:210 `_context_payload` 写入 `binding_recovery` | **VERIFIED**（附 P2 版本漂移，见问题 4） | 全部行号核实；校验链 @831-841；恢复状态确实进入 Session Context（`session_context.json` domain 与 history[2..22] 均含 `binding_recovery.status=RECOVERED`） |
| 5 | §4 "逐字复现"原始 S2 四次普通绑定 | **VERIFIED** | 新旧两次运行 4 次尝试的 `status`/`bay_id`/`model_occupancy_answers` 完全一致，且 `model_text` **逐字节相同**（4/4 identical；temperature=0 + 相同相机位姿的确定性复现） |
| 6 | §5.1 恢复观测 2×VACANT/CONFIRMED、纯相机、时序在首次运动之前 | **VERIFIED** | 恢复帧 14529479/14529504（14:24:58/14:25:23 UTC），两次观测 ego 位姿完全相同（-6.2992,-8.501）；首条授权运动事务 14:26:11（frame 14529534），帧号单调无运动间隔 |
| 7 | §5.2 完整泊车结果全部数字（30/30、PARKING_COMPLETED、距中心 0.0604m、航向 2.1404°、横向/纵向 0.0574/-0.0186m、边界 0.159m、障碍 0.964m、零碰撞、10 段 27.938m、382.13s、11 次模型调用、planner bridge 5 次、10 条唯一授权事务、DESTROYED、revision 23、残留 actor 0） | **VERIFIED**（"残留 actor 0" 为 VERIFIED_WITH_LIMITATION，见 P3 问题 6） | 全部独立复算吻合：verifier measurement 字段逐项一致；`moved_m` 十段求和=27.938；`finished-started`=382.130s；model_calls 11 条；planner bridge 日志恰 5 次调用且 prompt_chars（1059/3218/5673/3129/3207）与 model_calls 各阶段 prompt 长度一一对应；execution_trace 10 条全 `authorized=true`；session close `DESTROYED` 且 close 后 get 被拒绝 |
| 8 | §7.1 跨来源冲突未融合（"相反证据未进入判定"，违反约束） | **VERIFIED**（缺陷自认属实） | 代码：`_run_binding_recovery` 的 `evidence` 列表仅含恢复观测（carla_cap08c02_live_parking.py:332-355），`normal_attempts` 仅以 `len()` 进入摘要；证据：`recovery_assessment.json` 仅 2 条证据、`ignored=[]`、`reasons=[]`；普通绑定 `binding_attempts.json` 中 3 次 `B(bay03)=occupied` 判定客观存在于同一运行 |
| 9 | §7.2 两个决定性视角视觉质量不足（图 1 邻车尾部与体积左段重叠；图 2 近乎全黑） | **VERIFIED**（图 2 比报告描述更严重） | 像素级定量分析见 §3；图 2 无任何亮区/尾灯色，线框外无可辨识场景内容；图 1 体积左段 34-39% 像素亮度 >150（对照中/右段地面纹理带 10-11%），原始帧同区域均值一致（95/100 vs 裁剪图 97/104），确认为真实场景内容 |
| 10 | §7.3 "结果正确 ≠ 证据可信" 及预检反例（"对已占用 bay03，target-only overhead 曾返回 VACANT；v1 返回 OCCUPIED"） | 前半 **VERIFIED**（推理成立）；预检反例 **NOT_VERIFIED** | 全仓库 `docs/evidence/` 及全库搜索 `overhead_volume/v1_volume`，除本任务证据与报告本身外无任何存档；该预检若真实发生，其工件未保留。作为裁决依据引用时不可复核（P2 问题 3） |
| 11 | §8 测试结果（新增 14 通过；tests/vln 1572/13/2；integration 67/181/1；3 项失败均为既有且与本任务无关） | **VERIFIED** | 本机复跑：14/14 通过；`tests/vln` 2 failed, 1572 passed, 13 skipped；`tests/integration` 1 failed, 67 passed, 181 skipped——数字逐一吻合。因果归属核实：`images/*.png` 12 个文件 mtime 全部为 10-16/10-17（早于本任务）；`src/vln/nav/` 既有文件零修改，AHEAD+RIGHT 校验失败路径未被本任务触碰 |
| 12 | §12 自评 PARTIAL 与"已证明/未证明"边界 | **VERIFIED** | 与本次独立核查结论一致：可证明"恢复链路可执行、泊车可完成"；不可证明"占用证据融合安全/证据可信" |

---

## 2. 专项一：代码实现审查（身份/占用分离、证据、决策）

**结论：实现与报告 §3 描述一致，纯函数层面的融合规则本身是保守的；缺陷不在 `binding_recovery.py` 内部规则，而在其输入边界（哪些证据被允许进入）与图像有效性判定。**

- 身份与占用分离属实：`TargetIdentityObservation` 来源固定 `map_geometry_projection`，状态仅 `CONFIRMED/UNKNOWN`；身份未确认时任何占用证据都不能产出可绑定结论（`binding_recovery.py:327-333`，测试 `test_unknown_identity_never_binds`）。
- `assess_target_occupancy` 规则核实：仅接受目标 bay/slot 的证据（@316-323）；按 `image_sha256` **或** `frame_id` 任一命中去重（@348-367，比"sha+frame 双键"更强）；`current_frame - frame_id > 300` 判陈旧（@353）；任一新鲜 OCCUPIED → OCCUPIED 且 `sufficient=true`、reasons 明示"不做多数表决"（@396-411）；全部 VACANT 且独立视角数 ≥ `min_views` 才 VACANT（其余 UNKNOWN）。
- `build_recovery_binding`（@454）：VACANT+sufficient→BOUND，OCCUPIED→REFUSED，其余→UNVERIFIED；候选身份不匹配抛 `ValueError`；恢复绑定复用既有 `TargetBinding` 类型进入原九阶段链路，未绕过 Authorization/Arbiter/Verifier/CompletionGate（`_run_binding_recovery` 触发点在 `TARGET_BINDING` 阶段内，carla_cap08c02_live_parking.py:601-614）。
- 观测路径核实：`run_target_occupancy_observation` 每轮采集真实新帧、投影 2.2m 立体体积、要求 8 角点全部在画面内、裁剪±80px、画青色线框+标签 A 后调用真实模型、解析两行闭集输出（carla_vln_bind_target.py:530-697）。
- 提示词核实：`build_target_occupancy_prompt` 含闭集词汇、`Selected: A` 固定输出、明确"不要因为线框外或相邻车位上的车辆判断本车位"（测试断言原文存在）。

## 3. 专项二：跨来源证据遗漏调查（本节明确裁决）

**裁决：执行报告对缺陷的描述属实，缺陷成立。同一次运行中存在 3 次 `bay03=occupied` 的相反判定，恢复评估对它们零感知——不是"融合后判定为 VACANT"，而是"从未进入判定"。**

证据链（三重确认）：

1. 相反证据客观存在：`binding_attempts.json` 尝试 #2/#3/#4（v_left/v_left2/v_high）的 `model_occupancy_answers` 均为 `{"A(bay11)": "vacant", "B(bay03)": "occupied"}`——同一运行、同一目标车位、帧号 14529404/14529429/14529454（与恢复帧 14529479/14529504 的帧距分别为 75/50/25，全部新鲜）。
2. 代码边界：`_run_binding_recovery` 中传给 `assess_target_occupancy` 的 `evidence` 列表只接收 `run_target_occupancy_observation` 的返回值（carla_cap08c02_live_parking.py:332-355）；`normal_attempts` 参数仅用于 `len(normal_attempts)` 计数与尝试编号。普通绑定对目标车位的占用判定没有任何代码路径转换为 `TargetOccupancyEvidence`。
3. 评估输出自证：`recovery_assessment.json` 的 `evidence` 仅 2 条恢复观测、`ignored=[]`、`reasons=[]`——若融合在位，3 次 occupied 至少应出现在 ignored 或 reasons 中（按现有保守规则本应直接 OCCUPIED→REFUSED）。

违反任务约束"不得选择性忽略相反证据"的定性成立。缓解性事实（不改变定性）：该缺陷被执行报告主动披露并列为未证明项，修复方向（报告 §10.1-10.3）与本评审结论一致。

## 4. 专项三：两张恢复图像直接检查（像素级定量分析）

方法说明：Read 工具读取两图后，远程视觉分析服务对 CDN URL 连续三次返回解析错误（工具侧故障），故改为对 PNG 原文件直接做像素级分析：PNG 解码 → 亮度统计 → 依据观测 JSON 中 `volume_points` 重建线框多边形（凸包）→ 内/外像素分类 → 红色/高亮聚类 → 内部分带纹理 → 原始帧同区域交叉验证。此方法为实际查看图像内容（逐像素），且结论可复现。

**图 A `recovery_00_v1_volume_volume_14529479.png`（617×279，mean luma 81.9，std 41.7）——部分支持、不足以支持 VACANT：**

- 体积中段确为可见的空置地面（分带均值 75/105，纹理均匀），全图红色像素极少落在线框内（仅 24px，为线框抗锯齿）。
- 但体积**左段**（投影 x 81-233，约占体积宽度 1/3）存在大面积高亮结构化内容：分带统计 34.0%/39.4% 像素亮度 >150、std 61-63，与地面纹理带（10.9%/11.1%、std 30-38）差异显著；内容为连续亮面板状区域，位于体积上部高度带，形状与车辆车身一致。
- 原始帧（无线框）同区域均值 95/100 vs 裁剪图 97/104——内容为真实场景而非叠加物；场景真值（scenario_config.json `parked_obstacle_bay: bay11`，actor 1205 停于 bay11）与报告 §7.2"bay11 车辆尾部与目标体积左段重叠"的描述一致。
- 裁决：该图**不能排除障碍车进入目标体积**；以其判定 VACANT 属于证据不足下的乐观判定。模型的 VACANT 回答更可能来自提示词中"不要因为相邻车位上的车辆判断本车位"的引导，而非图像本身排除了侵入。

**图 B `recovery_01_overhead_volume_volume_14529504.png`（676×279）——不支持 VACANT：**

- 92.9% 像素亮度 <16/255，mean luma 8.6/255，p50=1，p95=26；全图 **0 个** >200 亮度像素、**0 个**红色像素。
- 亮度 ASCII 渲染显示：除青色线框（6702px，3.6%）与线框自身外，画面无任何可辨识结构。报告称"仅有线框和少量地面纹理"，实测连地面纹理都几乎不可分（>26 亮度的像素恰约等于线框像素数）。
- 该视角相机位姿（z=9.38，pitch -41.9°）朝向背光地面导致近全黑，属视角设计缺陷；模型对近黑图输出 `A: 空闲` 等价于"没看到东西=空闲"，恰是提示词禁止的"无法确定当作空闲"的图像版。
- 裁决：**该图不构成占用判定的有效证据**，不应被计为第 2 个独立 VACANT 视角。`visibility=VISIBLE` 仅由"8 投影角点在画面内"推导（carla_vln_bind_target.py:613）、`quality_score=1.0` 硬编码（:695），无亮度/对比度/纹理门控——两处代码缺陷与图像实测互为印证。

**两图合并裁决：恢复绑定的 2/2 VACANT 一致性中，1 票信息量接近于零、另 1 票存在无法排除的邻车侵入风险；"2 个独立视角一致"在本案不构成安全证据。**

## 5. 专项四：真实运行真实性

**结论：运行为真实单 Session CARLA + 真实 ZDTaichu5.0-9B 执行，证据链完整自洽，未发现伪造迹象。**

- 唯一 Session `cap10b01a-S2-recovery-r1`：`session.json` 生命周期完整（get READY → close DESTROYED → close 后 get 被拒绝，`accepted=false`）；Context revision 23，`stage_revisions` 与报告一致（TARGET_BINDING=2 … COMPLETED=23）；`binding_recovery=RECOVERED` 写入 domain 并保持至 history 末尾。
- 模型调用 11 条（GU 1 / TARGET_BINDING 4 / BINDING_RECOVERY 2 / APPROACH 2 / TARGET_VERIFICATION 2）；planner bridge 日志恰 5 次调用（15.3s/46.1s/73.6s/25.9s/41.3s），其 prompt_chars 与 model_calls 各阶段 prompt 长度一一对应（1059/3218/5673/3129/3207）——两个独立日志源交叉吻合。
- 恢复 2 次调用直接携带两裁剪图（model_calls 记录 image 路径），模型原文 `A: 空闲\nSelected: A` 保留于观测 JSON 与 assessment。
- 执行链：`execution_trace.jsonl` 10 条事务全部 `authorized=true`、`reason=executed`、无 error；run.log 中 bridge 侧 10 次 `execution authorized/finished` 与之一一对应，`moved_m` 十段求和 27.938m。
- 时序：绑定与恢复帧（14529379-14529504）期间 ego 位姿不变，首条运动事务 14:26:11 晚于恢复完成 14:25:23；恢复阶段纯相机属实。
- Verifier 30 项检查全过、`FINAL_PARKING_VERIFIED`；Gate `PARKING_COMPLETED`；最终车辆静止于 bay03（speed 0，footprint 三口径均 in-bay，边界净距 0.159m，障碍净距 0.964m）；墙钟 382.130s 复算吻合。
- 场景真值：`scenario_config.json`（hash 记录于 result.json）确认障碍车位于 bay11、目标 bay03 为空——本次 VACANT 结论在事实上正确，与"证据是否可信"无关（报告 §7.3 的区分成立）。

## 6. 专项五：测试质量与覆盖缺口

**已运行验证：** `tests/vln/test_binding_recovery.py` 14/14 通过；全量 `tests/vln` = 2 failed, 1572 passed, 13 skipped；`tests/integration` = 1 failed, 67 passed, 181 skipped——与报告 §8 完全一致。3 项失败归属核实：2 项图片计数失败源于 `images/` 现有 12 个 PNG（mtime 10-16/10-17，早于本任务，本任务未触碰 `images/`）；`test_vln_nav_09` 的 AHEAD+RIGHT 失败所涉 `src/vln/nav/` 既有文件零修改。三项均非本任务引入。

**测试质量评价：** 14 项测试对 `binding_recovery.py` 纯函数的规则覆盖良好（两票一致、单票不足、occupied 否决不做多数表决、遮挡/不可见、重复图、陈旧帧、身份未知、跨 bay、标签轮换、BOUND/REFUSED/UNVERIFIED、候选身份不匹配、提示词闭集），断言具体（如 `ignored` 的 reason 字段、`independent_view_count` 数值）。

**覆盖缺口（按风险排序）：**

1. 跨来源相反证据融合（普通绑定 occupied → `TargetOccupancyEvidence`）——**无测试，因为功能缺失**（P1 缺陷的直接后果）。
2. 图像质量门控（亮度/对比度/线框内有效像素比例）——无测试，因为功能缺失；一张 92.9% 近黑的图可通过全部现有测试进入 VACANT 计数。
3. 退化图像用例（近乎全黑/严重遮挡图不得计为独立 VACANT 视角）——无测试；本案 `recovery_01` 恰是该缺口的真实反例。
4. `quality_score` 语义——无任何测试约束（现恒 1.0，字段形同虚设）。
5. `run_target_occupancy_observation` 脚本级行为（裁剪坐标、线框绘制、纯相机无运动、all_in_frame 门）——无脚本级测试，仅有纯函数测试；线框多边形与观测 JSON `volume_points` 的一致性未被测试锁定。
6. 去重规则的部分边界——现测只覆盖 sha 与 frame 均相同；代码实为 sha **或** frame 任一命中即去重（更强），"同 sha 不同 frame / 同 frame 不同 sha"未测。
7. 恢复预算耗尽路径（3 视角仍 UNKNOWN → UNVERIFIED → SAFE_STOP 全链）——`_run_binding_recovery` 循环与停止条件（carla_cap08c02_live_parking.py:383-389）无测试。
8. CLI 校验 `2 <= min_vacant <= max_views <= 3`——argparse 校验逻辑无测试。

## 7. 问题清单

| 编号 | 级别 | 问题 | 位置/证据 |
|---|---|---|---|
| 1 | **P1** | 跨来源相反证据未融合：普通绑定 3 次 `bay03=occupied`（帧距 75/50/25，均新鲜）无任何代码路径进入 `assess_target_occupancy`；`ignored=[]`/`reasons=[]` 表明系统对冲突零感知。违反"不得选择性忽略相反证据"约束。修复方向（转为 `TargetOccupancyEvidence` 并入同一评估、任一新鲜 OCCUPIED→REFUSED/UNKNOWN）正确，尚未实施。 | carla_cap08c02_live_parking.py:332-367；recovery_assessment.json；binding_attempts.json #2-#4 |
| 2 | **P1** | 恢复证据无视觉质量门控：`VISIBLE` 仅由角点在画面内推导、`quality_score` 恒 1.0；近乎全黑图被计为独立 VACANT 证据（本评审核实图 B 无任何可辨识内容）。修复方向（亮度/对比度/有效像素/线框内纹理检查，退化图标 NOT_VISIBLE 不计数）尚未实施。 | carla_vln_bind_target.py:613,695；recovery_01_overhead_volume 像素统计 |
| 3 | **P2** | 报告 §7.3 引用的预检反例（"对已占用 bay03，target-only overhead 曾返回 VACANT"）在全仓库无存档证据，作为裁决依据不可复核。若预检真实发生应补存证据；否则应删除或改为推测性表述。 | 全库搜索仅命中报告本身 |
| 4 | **P2** | 代码-证据版本漂移：live 驱动脚本 mtime 22:33:43 晚于运行结束 22:29:09；当前代码写入的 `normal_binding_attempts`/`normal_binding_results` 摘要键在三份恢复摘要证据（binding_attempts.json 内嵌 / recovery_summary.json / binding_round.json）中均不存在。报告 §7.1"仅作为 normal_binding_attempts 元数据保存"描述的是运行后版本的行为，与实际产生证据的代码不一致。后续真实运行应以最终代码重跑或明确记录代码版本。 | 文件 mtime 对比；三份 JSON 键集核对；carla_cap08c02_live_parking.py:464-473 |
| 5 | **P2** | 恢复视角 1（v1_volume）的 VACANT 判定证据不足：目标体积左段 34-39% 像素 >150 亮度的车辆状内容与 bay11 障碍车（actor 1205）一致，无法排除尾部侵入 2.2m 体积。叠加问题 1/2 后，本次"2 视角一致 VACANT"的实际证据强度远低于其形式强度。 | 像素分带分析；scenario_config.json |
| 6 | **P3** | 收尾 teardown 中 6 个 actor（1204 ego、1205 障碍车、1213/1218-1220 传感器）`failed to destroy: std::exception`；`leftover_vln_actors=0` 记录的是 entry 阶段清理计数（`entry_result.cleanup`），非最终 teardown 后的世界状态实测。下次运行的前置残留检查（:1209-1214）依赖世界确已被清理。 | run.log:25-30；result.json |
| 7 | **P3** | 测试覆盖缺口 8 项（见 §6），其中 1-3 直接对应 P1 缺陷的防线缺失。 | tests/vln/test_binding_recovery.py |

无 P0（未发现伪造、越权运动、双 Session、绕过 Authorization/Verifier/Gate 等安全红线问题）。

## 8. 结论

本次独立评审**确认执行报告的 PARTIAL 自评**：

1. **已证实**：恢复链路真实、有界、单 Session、相机-only、Kernel 授权；真实 S2 中绑定 bay03 并完成 30/30 验证与 `PARKING_COMPLETED`；执行报告对自身缺陷的披露诚实、准确，未夸大。
2. **未证实（且被证实不成立）**："基于可信证据的 Target Binding Recovery 能力"——相反证据被结构性排除在融合之外（P1-1），两个决定性视角之一不含可判信息（P1-2），另一视角无法排除邻车侵入（P2-5）。本次泊车的成功依赖"bay03 恰好为空"的场景运气，而非证据质量。
3. **采纳建议**：在完成跨来源融合、视觉质量门控、冲突显式化（报告 §10.1-10.3 / 本评审 P1-1、P1-2）之前，不应将本次 `PARKING_COMPLETED` 表述为 Target Binding Recovery 能力已验证；修复后的重跑若产出 `UNKNOWN/SAFE_STOP` 安全拒绝，应视为符合预期的正确结果。

—— GLM-5.3 独立评审，2026-10-31
