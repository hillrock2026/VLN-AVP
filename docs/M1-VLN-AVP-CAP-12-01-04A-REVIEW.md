# M1-VLN-AVP-CAP-12-01-04A-REVIEW
# Target Verification Failure Diagnosis — 独立只读评审

- 评审对象：`docs/M1-VLN-AVP-CAP-12-01-04A-DIAGNOSIS.md`（DeepSeek 诊断报告）与 r3 原始证据
- 评审性质：**只读**。未修改任何文件/证据；未执行 git 写操作；未启动/停止/调用 CARLA 或 Taichu；未发送车辆控制请求；未触碰 sibling `Agent-Kernel`；未修改 `pyproject.toml`
- 评审方法：逐条对照源码（`carla_cap08c01_session_parking.py`、`parking_entities.py`、`image_annotate.py`、`autonomous.py`、`session_decision.py`）；解析 r3 全部逐视角 JSON/attempt 记录/trace(105 spans)/bridge log/run.log；**用生产 `project_point`/`polygon_intersection_area`/`convex_hull` 对 view_b/c/d 及历史 S4 view_b 投影与覆盖率做独立复算**；核对 Ground Truth 常量与场景配置
- 评审日期：2026-11-06（UTC）

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心诊断全部成立且经本评审独立复算**加强**（view_b 0.741px 越界、view_c 大幅越界、view_d overlay 覆盖车辆、Ground Truth bay03 为空、聚合逻辑缺陷清单——逐项 CONFIRMED）。但报告存在两类影响读者理解的缺陷：**(a) 模型调用计数/归属错误**（3/4/5 三种口径互不一致，且把 bridge request 1 误归为 goal understanding——本次运行 goal understanding 是确定性通过、无模型调用，该 56.07s 调用实为 Approach 阶段 planner.plan）；**(b) 声称模型 reasoning NOT_AVAILABLE，但完整 reasoning_content 实际已持久化在证据中**，且其内容直接支持 view_d 假阳性机制——报告低估了可得证据。两项均不改变 04B 的修复方向，故为 ACCEPTED_WITH_NOTES 而非 PARTIAL。

| 评审项目 | 结论 |
|---|---|
| view_b 根因诊断 | **CONFIRMED**（且经独立复算将报告中的 LIKELY 因果升级为 CONFIRMED） |
| view_c 根因诊断 | **CONFIRMED** |
| view_d OCCUPIED 根因诊断 | **CONFIRMED**（机制经持久化 reasoning 直接证实；报告自身标注偏保守且其 NOT_AVAILABLE 声明有误） |
| Ground Truth 对照 | **CONFIRMED** |
| Evidence aggregation 分析 | **CONFIRMED**（11 项缺陷逐条代码级核实；r3 触发 vs 潜在缺陷区分正确） |
| 04B 最小修复建议 | **ACCEPTED_WITH_NOTES**（fix-3 前提部分失实；ego 覆盖数依赖未注明假设；其余与根因一一对应） |

---

## 2. 评审范围和只读声明

- Branch `cap-07b-06-final-parking` @ `74036d0c1fdbff...` 与诊断基线一致 ✅；工作树 557 项历史未提交改动，本评审未假设其等于任何干净 commit。
- 诊断报告存在（30,531 字节，2026-11-06 15:38）；r3 证据目录完整（含 4 视角 JSON、2 overlay+4 raw PNG、两 attempt verification.json、trace、bridge log）✅。
- 诊断只新增了报告文件；与任务相关的 `M` 文件（cap08c01/taichu_planner_bridge/parking_entities/session_decision/vlm 系列）均为本系列评审开始前即存在的用户预存改动，非 04A 所为 ✅（04A 自称 read-only 属实）。
- 评审期间零写入、零服务操作。

## 3. 独立检查的代码与证据清单

代码：`scripts/carla_cap08c01_session_parking.py`（`DEFAULT_VIEWS`/`RECOVERY_VIEWS` :103-110、`_capture_view` :250-369、`_verification_observation` :372-436、`_prior_view_evidence` :439-475、`_run_verification_attempts` :812-1053）；`src/vln/carla/parking_entities.py`（`project_point` :207-235、`project_bay_volume` :273-309、`polygon_intersection_area` :389-425、`project_bay` :445-494 含边界判断 :473）；`src/vln/carla/image_annotate.py`（`draw_polygon` :252-264、`annotate_candidates` :345+，青色 (0,210,255) 为首候选色）；`src/vln/parking/autonomous.py`（`VerificationObservation.valid` :213-214、`verify_target` :531-698）；`src/vln/parking/session_decision.py`（`parse_session_decision` :724-750、`evaluate_session_decision` :753-825）。
证据：4 个逐视角 JSON、两 attempt verification.json、target_verification/result.json、顶层 result.json、trace.jsonl（105 spans 双 producer）、planner_bridge_stderr.log、run.log、world_reset.json、binding.json、goal_understanding/result.json；历史 `vln-avp-cap-10a-01/S4_w7_short_aisle/run_01` view_b 记录。

## 4. view_b 核实结果 — **CONFIRMED（含因果升级）**

1. **代码路径**：`_capture_view` 在 `projected.all_in_frame` 为 false 时记录 `reasons=["target_not_fully_visible"]` 并 **return（:353-356）**，`overlay_image` 保持 None；`_run_verification_attempts` 仅当 `record["overlay_image"] is not None` 才进入模型分支（:866），否则追加同一 reason（:986）——view_b 无 prompt、无 client、无 `record["model_called"]`（该字段只在模型分支写入 :980）✅。
2. **无请求实证**：trace 中 view_b 时段仅有 `vision.capture`(1.499s) + `vision.overlay`(0.153ms, **status=error, all_in_frame=false, visible_corners=3**)，无任何 `model.http`/`planner.*` span；bridge log 恰 3 条 planner 调用（无 view_b）；attempt-1 request 记录无 request_id/context_revision/prompt ✅。
3. **`request_ok=false` 表示"没有请求"**：skip 路径不触碰 request_ok（默认 False :861）→ `verify_target` :656-657 输出 `model_request_failed:attempt01_02_view_b` —— **错误标注成立**（attempt-1 evidence reasons 恰为该串）✅。
4. **投影独立复算（超出报告的核实深度）**：以证据记录的 view_b 相机世界变换（**含被报告忽略的 roll -0.2234°**）+ 生产 `BAY03_POLYGON` + `FLOOR_Z=5.78` + fov 110° 复算四角 = (1261.359,398.312)/(663.860,272.052)/(727.532,264.934)/**(1280.745,353.917)**，与证据差 ≤0.005px。第四角超出右缘 **0.74–0.745px**，其余三角在框内 → `visible_corners=3`、`all_in_frame=false`（边界判断 `0.0<=u<width` 无任何余量，parking_entities.py:473）✅。
5. **历史对照与因果升级**：CAP-10A-01 S4 历史记录（相机 (-4.16,-12.1742,7.765, roll -0.2362°)）同样被本评审**独立复现**（四角差 ≤0.004px，东角 1244.289 在框内，余量 35.7px）。同一相机 offset 在历史位姿→角点在框内、在 r3 端点位姿→越界 0.74px，投影由记录量（相机变换/bay 多边形/fov/floor_z）完全决定且全部可得 → "新端点位姿 + 零像素余量导致该越界"由报告的 LIKELY **升级为 CONFIRMED**（位姿差 0.1029m 西/0.0328m 北/2.1446° 为简单算术，与报告 §5.2 一致）。

## 5. view_c 核实结果 — **CONFIRMED**

同一门控路径；投影独立复算 (3384.145,949.556)/(810.516,321.592)/(891.072,315.706)/(2843.327,670.361) vs 证据（差 ≤0.08px）——两角越界 **1500–2100px**，与 view_b 的 0.74px 完全不同量级；`vision.overlay` span status=error visible_corners=2；无请求 span。"固定 recovery 相机未按实际 ego 位姿/几何选择"（`RECOVERY_VIEWS` 为常量 :107-110）✅。任何小的边缘余量都不会拯救 view_c，门控此处分类正确。

## 6. view_d 核实结果 — **CONFIRMED**

1. **原始输出与解析**：model_text 六行与报告逐字一致；`parse_session_decision` 成功解析全部字段；`session_action` checks 显示 `occupancy_vacant:false` 其余 true、action=PROPOSE_REPLAN——OCCUPIED 为模型原始输出直接产生，非 parser 默认/UNKNOWN 映射 ✅（`_verification_observation` 中 verification 为 None 才落 "unknown"，view_d verification 非空）。
2. **模型输入为 overlay**：`server_response.image.path` = `attempt02_02_view_d_overlay_31599588.png`（sha 55bf…、1,795,808 字节、编码 2,394,434 字符）✅；overlay 由 `annotate_candidates`→`draw_polygon`（floor 多边形 2D 填充 alpha=36 + 描边，无深度/遮挡裁剪；`project_bay_volume` 存在但验证路径未使用）绘制为青色 ✅。
3. **覆盖几何独立复算**：以 view_d 相机变换（roll -0.0546°）复算 floor 投影与证据差 <0.9px；bay03 投影多边形面积 **12,849.3 px² 与报告一致**；bay11 车（(-9.5,-16.14), yaw180°, 5.006×1.88m）投影 hull 覆盖 **42.17%——精确复现**；ego（(-3.9847,-17.1479,-91.2341°)）hull 覆盖：**全车高（1.52m）39.34%**，仅在 **~1.12m 车顶假设下复现报告的 27.92%**（报告未注明其 hull 高度）。定性结论（两车投影大量覆盖高亮区域、合计远超半数）在任何合理高度假设下稳健；27.92% 单值 PARTIAL（P3-1）。相机位于 ego 后方 6.02m（offset [-6.0,0.4,2.2] 复算）✅。
4. **模型内部推理——报告声称 NOT_AVAILABLE 是错误的**：`attempt_02/verification.json → requests[1].server_response.reasoning_content` 保存了 **4,475 字符完整推理**（view_a 1,594 字符亦在 attempt_01），并镜像入顶层 result.json。view_d reasoning 明确写道："Looking inside the blue box, there is a **dark-colored car parked there. It is clearly visible**… The presence of the car is clear"，随后推出 占用/PROPOSE_REPLAN。这**直接证实**了"模型把高亮区域内（被 overlay 投影覆盖）的车辆当作目标车位占用"的机制——比报告引用的间接证据更强，view_d 因果由 LIKELY 实质升级为 CONFIRMED（false positive 定性仍以 Ground Truth 为参照成立）。
5. **Ground Truth**：`BAY03_POLYGON`（生产常量 (-4..-14.4, -19.89..-22.39)）与 ego（前保险杠 y≈-19.651，距 bay 北缘 0.239m——复算吻合报告 0.240m）、bay11 车（y=-16.14 一侧）均在 bay03 之外；scenario `parked_obstacle_bay=bay11`、`target_bay=bay03`；r3 binding.json：bay03 vacant(label B)/bay11 occupied(label A)。Ground Truth 独立于模型分类（生产地图常量 + 场景配置 + 绑定期多视角证据）✅。`LIKELY_FALSE_POSITIVE` 分类恰当（本评审据持久化 reasoning 后支持更高级别，但尊重"无法重跑模型"的保守性）。
6. 图像质量：报告 §7.2 为离线诊断（验证路径确无质量计算——cap08c01 无 image_quality/assess_local_occlusion 引用 ✅）；本评审未复算 luma 表（次要，不影响结论——两视角解析成功且 reasoning 表明图像可辨）。

## 7. Evidence aggregation 核实结果 — **CONFIRMED**

§9.1 正确项 5 条与 §9.2 缺陷 11 条逐条核实：skip/请求失败混用（:861+ :656）、skipped 无 model_called、**occupied 判定先于有效性/质量检查**（:597-628 正环在前 :651-678 有效性环在后；r3 中 view_d 旗标全真故非本次直接根因——报告区分正确；"低质量 occupied 仍可 decisive"在代码中可达：parse 成功但 边界不清/遮挡/证据不足 的 occupied 仍立即 REJECTED）、无质量/遮挡门（验证路径）、标注非遮挡感知、固定 recovery 视角、identity_verified 不含 selected（:423-428）、skipped 计入 `len(obs)>=2`（:586）、最终结果仅携带末次 attempt（evidence：attempt-2 result observation_ids 仅 view_c/view_d；view_d prompt 的 prior_views 仅含同 attempt 的 view_c）、skipped `occluded=false` 语义混淆（evidence 证实）、reason 重复（evidence `["target_not_fully_visible","target_not_fully_visible"]`）——**全部属实**。无 last-write-wins、两 attempt 有界（`MAX_VERIFICATION_ATTEMPTS=2` :115）、attempt-1 VACANT 不覆盖 attempt-2 OCCUPIED（逐 attempt 独立评估）✅。

## 8. 04B 修复建议评估 — **ACCEPTED_WITH_NOTES**

- **P0 可观测性（建议 1/2）**：与确认缺陷一一对应（skip 缺 `model_called`/`skip_reason`；`verify_target` 误报 `model_request_failed`）。✅ 直接采纳。
- **P0 持久化（建议 3）**：方向合理但**前提部分失实**——assistant text（model_text）、finish_reason、usage、response 元数据乃至 **reasoning_content 均已持久化**（attempt verification.json）；真实缺口仅是"未并入逐视角 JSON"与"未存完整 HTTP body"。"per-view view_d record … `model_response=null`"引用了**不存在的字段**（证据与代码中均无 model_response，grep 证实）。采纳方向、修正范围。
- **P0/P1 边缘余量（建议 4）**：复算证实 0.74px 越界，1–2px 有界余量恰好恢复 view_b（1280.741<1281/1282）且 view_c（越界 1500px+）仍被排除——与根因定量匹配。✅。
- **P0/P1 ROI/遮挡（建议 6/7）**：bay11 覆盖 42.17% 精确复现、ego 28–39% 区间复现，覆盖门/遮挡感知方向成立；**门限必须注明 hull 高度定义**（27.92 vs 39.34 敏感于该假设）。
- **P1 聚合（建议 8–13）**：与 §7 核实的缺陷一一对应；保留两视角规则/有界 attempt/冲突即 SAFE_STOP（建议 13）与安全边界一致。✅。
- **P2（建议 14）**：不触碰 Endpoint Execution 与 Kernel 授权链，符合范围。✅。
- 无过度设计（未要求重设计 occupancy/绑定门控、未放宽安全阈值）、无关键遗漏；"用放宽门控把严重越界视角变有效证据"被明确避免（view_c 保持拒绝）。

## 9. 报告内部不一致项

1. **模型调用计数三处互不一致且归属错误（P2）**：§4"planner bridge log confirms exactly three model calls in the whole run: request 1 (goal understanding) 56071ms"与 §3"All four model calls that did occur returned session_state=READY"矛盾（3 vs 4）。实况（trace 实证）：**goal understanding 为确定性通过（0.221s，server_response_id=null，无模型调用）**；bridge request 1（56,071ms，33,87 prompt chars，2551/1074 tokens）是 **stage.APPROACH 的 planner.plan 导航调用**（06:53:18，ctx 2→3）；view_a=view 2、view_d=request 3 归属正确；全 run 模型 HTTP 共 **5 次**（另 2 次为 TARGET_BINDING 直连绑定调用 1051/1053 prompt tokens），planner.plan kernel 请求 3 次。三/四/五三种口径均不准确，且 goal-understanding 误归属会误导 04B 读者。
2. **reasoning NOT_AVAILABLE 声明失实（P2）**：§12 与 §7.4/§10 的"reasoning body NOT保存/UNKNOWN"与证据相反（见 §6.4）。该错误使报告置信度标注系统性偏低。
3. **幻影字段（P3）**：`model_response=null` 无处存在。
4. 时间线、context revision（5→6→7→8）、view_a/view_d 延迟（24,541/62,909ms）、usage、finish_reason、session_state=READY、最终 DESTROYED——**全部与 trace 精确吻合** ✅。

## 10. Findings

**P0：None。**（诊断核心结论全部成立，无建立于错误证据/错误代码理解之上的关键结论）
**P1：None。**

- **P2-1 诊断报告模型调用计数/归属错误**：3/4/5 口径互斥；request 1 误归 goal understanding（实为 Approach planner.plan；goal understanding 无模型调用）。影响读者对运行行为的理解与 fix-3 的范围判断；不影响 view_b/c/d 诊断与 04B 主方向。需在进入 04B 前修正表述。
- **P2-2 诊断报告遗漏已持久化的模型推理**：reasoning_content（view_a 1,594 / view_d 4,475 字符）已存于 attempt verification.json 并镜像入 result.json，直接证实 view_d 假阳性机制；报告声称 NOT_AVAILABLE 并将置信度标为 LIKELY 属证据检索遗漏。04B fix-3 应据此缩小为"并档/补 body"而非"从头保存"。

- **P3-1 ego 覆盖率 27.92% 方法依赖**：仅在 ~1.12m 车顶 hull 假设下复现（全高 1.52m 为 39.34%，均质于高度带上方）；bay11 42.17% 精确复现；04B 覆盖门限需文档化 hull 定义。
- **P3-2 幻影字段名** `model_response=null`。
- **P3-3 行号引用为约数**（如 `_run_verification_attempts` 实际 :812-1053 而非 "~850–980"）；不影响可追溯性。

## 11. 是否可以依据现有诊断进入 CAP-12-01-04B

**可以。** 六项评审对象中五项 CONFIRMED、修复建议 ACCEPTED_WITH_NOTES；诊断对"r3 为何停在 Target Verification、04B 应修什么"的回答准确且经独立复算加强（view_b 0.74px 边缘越界可被有界余量恢复、view_c 固定相机严重越界应几何选视角、view_d overlay 覆盖 ego/bay11 车辆致假阳性——其机制有模型自身持久化推理直接佐证、聚合层 skip/失败混用与 occupied 先于有效性）。建议 04B 开工前先吸收两条 P2 修正：模型调用账目（Approach 调用≠goal understanding；全 run 5 次 HTTP/3 次 planner）与 reasoning 已持久化的事实（fix-3 收窄为并档与 body 保存）；fix-6 门限注明 hull 高度定义。本评审未扩展至 04B 实现设计、Endpoint Execution 重审或整体架构。
