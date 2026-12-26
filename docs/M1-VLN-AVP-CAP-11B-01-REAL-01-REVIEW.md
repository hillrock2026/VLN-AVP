# M1-VLN-AVP-CAP-11B-01-REAL-01-REVIEW — 真实 CARLA 运行验证 独立证据评审

- 评审对象：`docs/M1-VLN-AVP-CAP-11B-01-REAL-01-RESULT.md`（执行方自评 PARTIAL）及其声称的原始证据 `docs/evidence/vln-avp-cap-11b-01-real-01/`
- 评审性质：**只读独立评审**。未修改任何源码/测试/配置/证据；未启动或停止 CARLA / Taichu / Kernel Host / planner bridge；未重跑泊车任务；未改动 Agent-Kernel sibling 工作树；未执行任何 git 写操作。
- 评审方法：对 result.json、trace.jsonl（89 spans）、all_evidence.json、8 个逐视角 JSON、gpu_before/gpu_during.csv、planner_bridge_stderr.log、run_stdout.log 逐项独立解析与合计；对原始 PNG 做 sha256 完整性校验；对遮挡门控的记录几何测量逐视角复核。
- 评审日期：2026-11-06（UTC）。证据时间戳为 2026-11-05T14:05–14:10Z。

## 0. 裁决总表

| # | 评审项 | 裁决 | 依据摘要 |
|---|---|---|---|
| 1 | 原始运行证据一致性 | **VERIFIED** | 全部数值声明（session、时间、span 计数、token、延迟、GPU、stage_revisions、清理字段）独立复现；仅 2 项 P3 证据卫生备注 |
| 2 | 真实 Taichu 调用（限定绑定路径） | **VERIFIED** | trace 8 条 `model.http` 全部 HTTP 200，服务端 `usage` 完整，与 8 视角一一对应；独立合计 6720/3290/10010 精确吻合 |
| 3 | Agent-Kernel Session 生命周期 | **VERIFIED** | 6 次 kernel.request = create + context.update×2 + get + close + close 后 get（accepted=False，墓碑语义正确）；close_reason=SAFETY_STOP、DESTROYED、revision=2 |
| 4 | TARGET_BINDING 安全门控（8 视角排除） | **VERIFIED** | 8/8 视角排除分类与记录的 `geometric_line_of_sight_v1` 几何测量一致；阈值行为连续自洽；遮挡源全部同一（bay11 停放车辆）；sha256 完整性通过（见 §2 评审限制） |
| 5 | SAFE_STOP 终态合理性 | **VERIFIED** | accepted_count=0 → occupancy=UNKNOWN（未被提升为 VACANT）；identity=CONFIRMED 与 occupancy=UNKNOWN 正确分离；0 运动、0 碰撞、无残留 actor |
| 6 | APPROACH Projection 真实验证 | **NOT_VERIFIED** | 未进入 APPROACH；无任何 `planner.context_select` / `planner.prompt_compose` / `planner.model_call` span |
| 7 | TARGET_VERIFICATION Projection 真实验证 | **NOT_VERIFIED** | 未到达 TV；result.verification=null；无 prior_views |
| 8 | Evidence conflict presentation | **NOT_TRIGGERED** | 未进入多视角验证阶段；绑定阶段 cross_view_conflict=false |
| 9 | Kernel motion authorization | **NOT_TRIGGERED** | 全程无 parking.move / 运动类 capability 请求 |
| 10 | CARLA 车辆运动 | **NOT_TRIGGERED** | 0 m 行驶、0 碰撞，SAFE_STOP 于 TARGET_BINDING |
| — | **Overall** | **PARTIAL** | 真实运行、真实模型、真实 Session 与安全终态全部成立；但 CAP-11B-01 的两个核心投影在本次运行中未被执行，不能宣称验证通过 |

## 1. 原始运行证据核对

以下每一项均为本次评审实际解析原始文件后独立复现，非转抄报告：

**result.json**（2.4 MB）：
- `session`：`cap11b01-real01-s1-1793887542`，close=DESTROYED，revision=2 — 吻合。
- `stage_revisions` 恰为 2 条，均为 TARGET_BINDING：`running`(rev 1) → `blocked`(rev 2)，request_id 分别为 `cap08c-02-stage-target-binding` / `cap08c-02-stage-binding-blocked` — 吻合报告 §C "stage_revisions 只有 TARGET_BINDING 两条"。
- `final.verifier=null, final.gate=null` — FinalParkingVerifier / CompletionGate 未执行，吻合。
- `memory.enabled=false, group=baseline` — Memory 关闭，吻合 §A。
- `cleanup={"destroy_errors":[],"leftover_vln_actors":0}` — 吻合 §B。
- 终止错误 `RuntimeError: live target binding did not select bay03/park_slot` — 吻合。

**trace.jsonl**（89 spans）：
- producer 唯一为 `live_parking`（89/89）— 与 "bridge 未被请求、无跨进程写入" 一致。
- 事件分布：`model.http`×8、`binding.model_call`×5、`occupancy.model_call`×3、`binding.assessment`×8、`vision.capture/frame_convert/png_write`×8、`vision.candidate_quality`×5、`vision.overlay`×5、`vision.roi_analysis`×3、`vision.roi_overlay`×3、`kernel.request`×6、`session.create/close/get`、`context.build/update/verify`×2、`stage.GOAL_UNDERSTANDING`、`stage.TARGET_BINDING`、`task.e2e`、planner_bridge start/stop。
- **无任何 `planner.context_select` / `planner.prompt_compose` / `planner.model_call` span** — 投影链路未执行，与报告一致。
- 6 次 `kernel.request` 的 capability_id：`session.create`(accepted=true) → `session.context.update`×2(均 true) → `session.get`(true) → `session.close`(true) → `session.get`(**accepted=false**，close 后探测，与 Kernel host 墓碑行为一致)。无任何运动类 capability — 吻合 "Kernel Authorization 0 次"。

**run_stdout.log**：
- 第 5–7 行确有 `ERROR: failed to destroy actor 769/770/778 : std::exception`（C++ bridge 销毁提示），报告如实披露；最终 `cleanup.leftover_vln_actors=0` 与 stdout 末尾 `"close": "DESTROYED"` 一致。3 条告警与 `destroy_errors=[]` 并存属非阻塞观察项（首次销毁失败后重试或 CARLA 侧清理成功，证据无法独立追溯该过渡，记 P3-2）。

**planner_bridge_stderr.log**：仅 ready/stopped 两行 — 吻合。

**结论**：报告 §A/§B 的全部可核字段与原始证据一致，无伪造迹象。报告自评 PARTIAL 且如实声明投影未触达，叙事诚实。

## 2. TARGET_BINDING 视觉证据与安全停止分析

**8 视角排除分类独立复核**（`all_evidence.json`，normal_evidence×5 + recovery_evidence×3）：

| viewpoint | visibility | exclusion_reasons | critical_occluded_ratio | boundary | surface | 遮挡源 |
|---|---|---|---|---|---|---|
| v_high | PARTIALLY_VISIBLE | CRITICAL_REGION_PARTIALLY_OCCLUDED | 0.2604 | 0.2633 | 0.5119 | dodge.charger@bay11 |
| v_high_oblique | PARTIALLY_VISIBLE | 同上 | 0.2313 | 0.2233 | 0.3929 | 同上 |
| v1 | OCCLUDED | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE | 0.5125 | 0.5100 | 0.5119 | 同上 |
| v_left | PARTIALLY_VISIBLE | CRITICAL_REGION_PARTIALLY_OCCLUDED | 0.4750 | 0.4800 | 0.4762 | 同上 |
| v_left2 | PARTIALLY_VISIBLE | 同上 | 0.4781 | 0.4800 | 0.4786 | 同上 |
| v1_volume | OCCLUDED | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE | 0.5125 | 0.5100 | 0.5119 | 同上 |
| v_high_recovery | PARTIALLY_VISIBLE | CRITICAL_REGION_PARTIALLY_OCCLUDED | 0.2469 | 0.2433 | 0.4476 | 同上 |
| left_volume | PARTIALLY_VISIBLE | 同上 | 0.4750 | 0.4800 | 0.4762 | 同上 |

与报告 §D 表格逐格一致。关键判定依据：

- 全部 8 视角 `occlusion_verified=true`、`occluder_unknown=false`、`occlusion_method=geometric_line_of_sight_v1`（确定性几何视线采样，逐区域有点数记录，如 v1 surface 420 采样中 215 被遮挡 → 0.5119）。
- **阈值行为连续自洽**：两个 OCCLUDED 视角 critical_occluded_ratio=0.5125（>0.5），六个 PARTIALLY_VISIBLE 视角为 0.231–0.478（<0.5），分界干净，无临界游移。
- 遮挡源 8/8 一致为 `vehicle.dodge.charger @ vln_cap07a_parked_bay11`（actor 770），与场景配置 `cap08c02_reference_w6`（bay11 障碍）一致。
- identity 基础：`identity_observations` 8/8 `CONFIRMED`，全部 bay03/park_slot/label B、`all_corners_in_frame=true`、来源 `map_geometry_projection` — identity_status=CONFIRMED 有据。
- 图像完整性：抽检 binding（round_00_v_high）与 recovery（recovery_01_v_high_recovery）原始 PNG 的磁盘 sha256 与 JSON 记录值**逐字节吻合**。

**评审限制（非缺陷）**：本评审环境无法对 PNG 做像素级目视复核（Read 返回带签名的 CDN URL，图像分析服务对该 URL 返回 HTTP 400）。替代验证为上述记录在案的几何视线测量——这本身就是门控决策的真实依据，证明力强于目视抽查；sha256 校验排除了图像事后篡改。

**SAFE_STOP 合理性**：`accepted_count=0` → `occupancy=UNKNOWN`、`decision_code=NO_ACCEPTED_EVIDENCE` — 模型文本虽 8 次均判"空闲"，但无一视角通过几何可见性门控，系统**未将遮挡证据当作 VACANT**，identity（确认是 bay03）与 occupancy（无法判定）正确分离，未发生任何运动即安全终止。符合"不降低安全阈值、不把 SAFE_STOP 写成泊车成功"的约束。

## 3. Taichu 真实调用与 Token 核对

- 8 条 `model.http` span 全部 HTTP 200，含服务端返回的 `usage`；`binding.model_call`×5 + `occupancy.model_call`×3 与 8 视角（含图像 ref）一一对应。
- 独立合计：prompt 1053×5 + 485×3 = **6720**；completion 381+318+640+228+230+526+497+470 = **3290**；total = **10010** — 与报告 §E 精确一致。
- 单次 HTTP 耗时（25.97/23.41/46.16/17.13/16.59/38.23/33.49/31.82 s）合计 **232.8 s**、均值 **29.1 s** — 一致。
- `stage.TARGET_BINDING`=255.256 s、`task.e2e`=256.566 s — 一致。
- 报告如实区分：8 次调用为 live_parking 直连 `/v1/chat/completions` 的绑定路径，**不经过 planner bridge、不经过 CAP-11B-01 投影**；未把不同计时区间相加。

## 4. 两条投影验证状态

- **APPROACH Projection：NOT_VERIFIED（未触达）** — 本次运行止于 TARGET_BINDING，无任何 planner 请求。报告自我声明一致。
- **TARGET_VERIFICATION Projection：NOT_VERIFIED（未触达）** — `result.verification=null`，无视角请求、无 prior_views、无跨视角冲突呈现。
- 绑定阶段（直接模型路径）与 CAP-11B-01 投影（planner bridge 链路）是两条不同通路；本次仅前者被真实执行。报告未混淆两者，验证级别标注诚实。

## 5. Latency / GPU 核对

- gpu_before.csv：GPU0 20809 MiB / 71% / 55 C / 144.15 W，GPU1 20361 / 11% / 47 C / 53.60 W — 与 §A 基线表一致。
- gpu_during.csv：以每卡**前 73 个样本**（约覆盖任务窗口）独立求峰值，得 GPU0 22207 MiB / 76% / 57 C / 146.74 W、GPU1 20389 / 58% / 52 C / 103.79 W — 与报告§A 运行期表**逐项精确复现**。
- P3-1：该 CSV 实际每卡含 360 个样本（约 30 分钟，采样器在任务结束后继续运行约 26 分钟才停止），报告将其描述为"73 次/卡"未说明文件含超时运行部分；且 CSV 无表头行。报告数值本身正确（取任务窗口），但文件描述不完整。

## 6. 问题清单

| 编号 | 级别 | 问题 | 说明 |
|---|---|---|---|
| P3-1 | P3（证据卫生） | gpu_during.csv 采样超时运行 | 文件每卡 360 样本 ≈ 30 min，报告称"73 次/卡"未披露采样器超时运行；CSV 无表头。不影响报告数值正确性 |
| P3-2 | P3（观察项） | 3 条 destroy 告警与 destroy_errors=[] 并存 | stdout 有 actor 769/770/778 首次销毁失败提示，最终 leftover=0；过渡过程（重试/服务端清理）无法从证据独立追溯。报告已如实披露 |
| P3-3 | P3（评审限制） | 像素级图像目视未执行 | 评审环境限制（CDN URL 被图像服务拒绝）；以几何视线测量 + sha256 完整性替代，证明力充分但形式上不同于人工看图 |

无 P0/P1/P2。未发现任何伪造、夸大或验证级别混淆。

## 7. 后续建议（仅限本次范围）

1. **合法触达 APPROACH**：需要一个在现有 CAP-10B 几何门控下自然通过 TARGET_BINDING 的场景（例如目标湾与相邻障碍车的相对位置使 critical_occluded_ratio < 0.5 于至少一个主视角，或换用无近邻遮挡的目标湾/出生位姿），**通过调整场景几何而非降低遮挡阈值**实现。现有 w6 场景（bay11 障碍）已证明会在绑定处安全停止，不适合作投影验证载体。
2. **TV 投影验证途径**：需先完成一次通过 APPROACH 的真实运行进入 TARGET_VERIFICATION，产生 ≥2 个视角请求后检查 prior_views 注入与冲突呈现；或如报告"未决事项"所述，评估一个专门绕过绑定的 APPROACH/TV 验证入口（作为测试入口而非降低生产门控）。
3. **无其它阻塞**：本次运行未暴露投影链路本身的缺陷（因其未执行）；Kernel session 生命周期、清理与安全终态在本次路径上表现正确，无需先行修复即可支撑下一次验证运行。

## 8. 评审声明

- 本评审全程只读；所有论断基于实际读取的文件与实际执行的解析命令。
- 本次被评审运行是单执行器、单场景（w6）、单次真实运行：其安全行为可信，但**不构成多场景泛化结论，更不构成生产安全认证**。
- SAFE_STOP 是安全终止，不是泊车成功；本次运行未产生任何 APPROACH / TARGET_VERIFICATION 阶段的真实验证结论。
