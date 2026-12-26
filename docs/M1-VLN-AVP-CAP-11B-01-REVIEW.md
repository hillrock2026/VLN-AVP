# M1-VLN-AVP-CAP-11B-01-REVIEW

- 评审日期：2026-11-05
- 评审性质：独立、只读、证据驱动。未修改任何文件；未启动/停止 CARLA、Kernel Host、Taichu 或任何用户进程；未触碰 sibling Agent-Kernel clone。
- 评审模型：GLM-5.3（相关测试与全量测试实际复跑；合成上下文测量独立复现）

---

### 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心结论：Skill-aware Context Projection 的两条链路（APPROACH 历史投影、TARGET_VERIFICATION 多视角证据注入）均为**真实生产实现**且语义正确——skill/stage 从真实调用点经 bridge 传入 `select_context`，投影按 profile 过滤历史而不放松任何 Context 校验、不修改原始 Context；TARGET_VERIFICATION 的 `prior_views` 全部字段来自真实证据对象，冲突保留双方、UNKNOWN 不升级为 VACANT、被排除证据保留原因且不参与冲突计算；generic（无 Skill）行为与 HEAD 逐键一致。测试真实绑定生产函数与端到端 bridge 路径，全量结果与报告一致。

备注（非阻塞）：无真实模型/CARLA 运行验证（报告已如实声明）；3 个 P3 级渲染语义细节；跨 attempt 证据缺口裁决为 A（本任务范围内不构成阻塞）。

---

### 2. 真实调用链核查

链路实测（非依据报告）：

```
HostPlannerModelClient.generate(image_path, instruction, domain)
  domain 携带 skill/stage → Kernel planner.plan → bridge process_request
    taichu_planner_bridge.py:170-201  skill = domain.get("skill");
                                     stage = domain.get("stage") or domain.get("domain_stage")
    → select_context(context, ..., current_domain=domain, skill=skill, stage=stage)
    → compose_prompt(instruction, selection)          (:227)
    → backend.generate_image_with_metadata(image_path, prompt)   (:249-251)
```

- **APPROACH**：三个调用点全部真实传递——主轮（`carla_vln_navigate.py:4663-4664`，skill=`vln.navigation.approach`==`SKILL_APPROACH` 常量、stage=APPROACH、pose/sim_time/frame_id/image_sha256/route_goal 全部来自真实 state/frame）、视觉恢复再观察（:1895-1896，用 new_frame/new_state）、重决策（:4989-4990，用 pre_redecision_state）。三处一致 ✓。
- **TARGET_VERIFICATION**：`carla_cap08c01_session_parking.py:897-904` domain 携带 `stage="TARGET_VERIFICATION"` + `skill="vln.parking.autonomous"`——共享 Skill 下由 stage 区分，`resolve_projection_profile`（context_prompt.py:95-114）的 stage 优先规则正确处理此情形 ✓。
- **无 Skill 旧调用**：bridge 对缺失 skill/stage 传 None → generic；不抛异常、无错误回退 ✓。
- 投影失败仍是硬失败（`ContextPromptError` → `_failure`，不回退裸 prompt，bridge :214-221，保持既有安全行为）✓。
- span 元数据记录 skill/stage/profile/excluded_by_kind（bridge :179-213）——投影行为可追溯 ✓。
- `compose_prompt`（:1027-1034）= instruction + 投影后的 context 块；instruction（含 route facts）在前、不被覆盖；投影头单次渲染，无重复注入。

### 3. APPROACH 评审

**正确实现**（`context_prompt.py`）：

- Profile（:65-84）：allowed_kinds=(execution, stage_transition)、`keep_failed_any`、`keep_pose`；分类与 Kernel 实际写入的 4 种 history kind（`_ENTRY_KINDS` :135-137）一致。
- **失败条目不漏**：`keep_failed_any` 按 `entry.status == "failed"` 精确匹配（:944-946）；经核对 Kernel 写入端词表——planning 失败写 `"failed"`（kernel_host.cpp:1658）、execution 失败写 `"failed"`（:2119 取自 context.status，:2086 二值为 completed/failed）、stage_transition 可携带调用方 status（:1824-1830）——精确匹配覆盖全部失败写入，无变体遗漏。我以含 failed planning 的合成上下文实测：该条目被保留 ✓。
- **当前状态来源真实**：pose/sim_time/frame_id/image_sha256 来自本轮 Kernel 请求 domain（真实 state/frame，navigate:4670-4677），渲染时明确标注"来自本轮 Kernel 请求 domain，不是历史"（:398-405），与历史条目无混淆；新 Observation 由 instruction/当前图像承载，历史规则块明示"当前图像优先"（:494-499）。
- **字符预算**：投影头计入总预算（:489-491 先并入 header，:513 再计算 budget），无预算外膨胀。
- **不改写 Context**：只读构建 `ContextSelection`；`test_approach_projection_does_not_mutate_the_kernel_context`（deepcopy 比对）通过 ✓。
- **排除语义**：成功 planning（被真实执行取代）与 experience_retrieval（Memory 独立块渲染）排除并带原因计数（:87-92, :949-951），渲染为"已排除条目：kind=N（原因）"。

**字符数声明核查**：独立复现（5 种 kind 合成上下文 + 真实形态 domain）：generic 5 条/1145 字符 → approach 3 条/1229 字符——与报告同构（条目 5→3，字符 +84）。增量来自投影头的 skill/stage/位姿行/排除原因，均为**真实必要信息**，无重复数据（位姿单点渲染；progress 行与 execution 条目为既有设计），无模板膨胀。报告的 1301/1329 为其自身合成样本数值，方向与构成本次复算支持。

**route facts**：`format_route_facts` 仍在 navigate 的 instruction 构造中（:104-105, :1434-1465），位于投影块之前，未丢失、未重复 ✓。

### 4. TARGET_VERIFICATION 评审

**多视角证据完整**（`session_decision.py:516-641` + `cap08c01:439-483, 876-888`）：

- `_prior_view_evidence`（cap08c01:439-483）逐字段取自真实对象：observation_id/frame_id/captured_at/image_sha256/camera/view_signature/occupancy/边界/遮挡/证据/identity/model_request_id/server_response_id 来自 observation 记录，view/visible/context_revision 来自 request 记录——**无默认值虚构**；缺失字段渲染为 None/"无"，不伪装可信。
- `requests`/`observations` 在同一视图迭代内成对 append（:1003-1004），index 配对安全；camera 位姿随视角采集写入，关联正确。
- raw_output_preview 截断 240（采集侧）/200（渲染侧），request/response ID 均渲染，可追溯原始输出 ✓。
- **冲突语义保留**：`summarize_prior_views` 对 accepted 视图检测 occupied+vacant 并存 → 输出 conflict（含双方 observation_ids），渲染"证据冲突：存在——occupancy=occupied/vacant 观察=…"（:627-634）；不合并、不覆盖、不以最后一条观察取代先前观察（逐视角独立渲染 + "不得合并、覆盖或改写"指令 :583-585）。
- **UNKNOWN 不升级**：缺失/unknown → `occupancy=无法确定(unknown)`（:588-589，`_OCCUPANCY_LABELS` 仅三值 + 兜底"无法确定"）；无任何路径把 UNKNOWN/UNVERIFIED 写为 vacant。
- **排除证据**：`status="excluded"` 视图保留 `excluded_reason` 渲染（:621-623）与汇总 `excluded_reasons`（:561-567）；**不参与** occupancy 冲突计算（conflict 仅统计 accepted，:530-536）——测试 `test_unknown_and_low_quality_views_are_not_promoted_to_vacant` 验证"被排除的 vacant 视图不制造假冲突" ✓。
- 去重/排序：按采集顺序渲染，`_MAX_PRIOR_VIEWS=8` 上限 + 汇总含全部 observation_ids，无证据丢失路径。
- `prior_context_revision`：块级取 prompt 构建时的 `entry04.CONTEXT_REVISION`（cap08c01:888），每条视角另渲染自己的 `context_revision`（来自采集时 request 记录）——逐视角准确；块级为"当前证据链 revision"语义（见问题清单 P3-2）。

**跨 attempt 证据裁决：A——不构成本任务范围内的阻塞。** 依据：`observations`/`requests` 在每个 attempt 循环内重建（:830-831），`_prior_view_evidence` 只接收本轮列表——**同一 attempt 内已采集视角确实全部注入**（view 2 的 prompt 含 view 1，实测于 CAP-11A-04 证据流与测试）；attempt 间聚合由代码侧 `verify_target` + attempt 循环决策（:1007-1043，REJECTED/TARGET_CONFIRMED/safe_stop 终止逻辑）承担，属既有代码职责且边界定义明确；同一物理证据不会跨 attempt 重复出现（列表隔离）。在"单次模型调用的输入改善"这一任务定义下，把跨 attempt 策略留给代码侧是合理分工，不构成功能缺口；如未来需要模型感知跨 attempt 历史，属 CAP-11B-02+ 范畴。

### 5. Memory 与 Context 边界

- Memory 经 `_select_historical_experience`（context.domain）独立渲染，块头明示"【历史已验证泊车经验（仅作参考，不是当前事实）】"，每条带"适用性：historical_reference_only（历史参考，不代表当前 CARLA 事实）"（:315, 323-331 区段）✓。
- Skill 投影下 experience_retrieval **历史条目**被排除（APPROACH/TARGET_VERIFICATION），Memory 信息仅在独立参考块出现一次——不重复注入；generic 保持既有双处渲染（历史行为，未变）。
- Memory 不进入 current_task/pose/progress 等当前事实通道；无路径使历史经验覆盖当前 Observation。测试 `test_historical_memory_stays_reference_only_under_skill_projection` 覆盖 ✓。
- 关键失败历史：`keep_failed_any` 保证任何 kind 的失败条目（含含 Memory 检索失败的条目）不被过滤 ✓。

### 6. 默认行为与兼容性

- **generic 逐键不变**：与 HEAD（74036d0）版本对照——`current_task` 的 7 个键（target/target_kind/route_goal_node_id/round/intent_id/frame_id/trigger）与 HEAD 完全相同；allowed_kinds=None 保留全部条目；generic 的 `projection_header` 为空（:387-388），渲染文本与 HEAD 一致；新增字段（profile/skill/stage/excluded_by_kind）仅进 metadata（增量）。`test_generic_profile_keeps_previous_behaviour` 覆盖 ✓。
- **其他 Skill/stage**：binding/goal/alignment 等 stage 归一化后不匹配两个目标 → generic，无意外变化 ✓。
- **domain 缺 skill/stage**：None → generic，无异常 ✓。
- **空 Context/缺字段**：select_context 的全部校验（revision/turn/history 一致性）保持既有严格性，未因投影放松；缺字段仍按原规则抛 ContextPromptError。
- **不触碰执行边界**：本任务改动限于 prompt/domain/渲染；AgentIntent、Kernel Authorization、Session lifecycle、CompletionGate、后端请求参数（max_new_tokens/temperature/enable_thinking）与图像输入均未改变。

### 7. 测试评估

- 实跑：`test_skill_context_projection.py`（11）+ `test_taichu_planner_bridge.py`（17）= **28 passed**；全量 `tests/vln` = **2 failed, 1853 passed, 13 skipped**——与报告完全一致（较 F1-R2 的 1840 恰增 13 = 11+2 新增）。
- **测试绑定生产**：11 项直接 import `select_context`/`compose_prompt`/`summarize_prior_views`/`build_session_decision_prompt`；2 个新 bridge 测试（`test_approach_skill_projection_reaches_the_final_model_prompt`、`test_target_verification_skill_projection_excludes_motion_history`）驱动**真实 `process_request`**，断言 domain → profile → 最终 prompt 全链（含被排除内容不出现在 prompt、投影头与位姿出现在 prompt）——非仅 helper 测试。
- **语义覆盖真实**：非变异（deepcopy）、冲突双方 observation_ids、excluded 不造假冲突、UNKNOWN 不升级、generic 不变、失败条目保留、输出块仍在末尾。
- **两个失败既有**：`test_image_input.py::test_existing_repository_images_summary`、`test_server_client.py::test_the_four_repository_images_are_all_loadable`——连续四轮评审已核实为 `images/` 12 张 vs 期望 4 张的数据漂移（多出的 8 张 mtime 2026-10-17），本任务 diff 不触及这两个测试与图片目录。非本次引入。
- 缺失边界（轻微）：未测 bridge 层 TARGET_VERIFICATION prior_views 注入（cap08c01 侧的 `_prior_view_evidence` → prompt 组装无直接测试，但 11 项中有 5 项覆盖 summarize/render/prompt 组装语义）；未测 pose 缺失时 APPROACH 头的降级渲染。非阻塞。

### 8. 验证范围限制

| 层级 | 状态 |
|---|---|
| 代码级实现 | ✓ 成立（本评审逐文件核查） |
| Prompt 构造级验证 | ✓ 成立（28 项测试 + 本评审独立复现合成测量：条目 5→3、字符增量来自投影头真实信息） |
| 真实模型输入验证 | ✗ 未执行（无真实 Taichu 调用；服务端 usage/latency 仅具备记录能力，无本次数据——报告已声明） |
| 真实 CARLA 行为验证 | ✗ 未执行 |

不得将前两项表述为后两项已通过。本次未做真实运行不构成实现失败，但上述边界在关闭本 CAP 时应保留。

### 9. 问题清单

**P0/P1：无。**

| # | 级别 | 位置 | 问题 | 影响 | 最小修复 |
|---|---|---|---|---|---|
| 1 | P3 | `session_decision.py:598`、`cap08c01:455` | `visible` 字段缺失时默认 True（渲染为 visible） | 生产中 request_record 恒显式写入 visible（:855-857），不可达；仅在未来调用方省略时可能把未知显示为可见 | 缺失时渲染 `visible=unknown` |
| 2 | P3 | `cap08c01:888` | `prior_context_revision` 为 prompt 构建时的当前 revision，非每条先前视角采集时刻的 revision（后者已逐视角渲染） | 语义近似准确；视角间 revision 若推进，块级行与早期视角的 per-view 值可能不同 | 接受现状或将块级行改为"本轮证据链 revision"表述 |
| 3 | P3 | `session_decision.py:548-552` | identity_mismatch 冲突统计包含 excluded 视图，与 occupancy 冲突（仅 accepted）不对称 | 方向保守（多披露不压制）；语义不一致仅影响汇总措辞 | 统一为仅 accepted，或注明 identity 冲突含全部视角 |

### 10. 验收建议

- **CAP-11B-01 达到代码实现验收标准**：两条投影链路真实生效、证据语义正确、generic 兼容、测试绑定生产并通过全量回归。
- **无必须修复的 P0/P1。**
- 保留为非阻塞备注：3 项 P3 渲染语义细节；跨 attempt 证据注入缺口裁决 A（属后续 CAP 范畴）；真实模型/CARLA 验证未执行——建议在下一次真实实验中检查 trace 的 `planner.context_select` span（profile/excluded_by_kind）与 verification prompt 的 prior_views 块，以补齐第 3/4 层验证。

**本次评审不包含真实 CARLA/模型运行验证；代码级与 Prompt 构造级验证不等于真实模型输入或真实泊车行为验证。**
