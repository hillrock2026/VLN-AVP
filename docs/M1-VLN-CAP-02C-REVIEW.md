# M1-VLN-CAP-02C-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CAP-02C-RESULT.md`（自报 **PASS**）及 `docs/evidence/vln-carla-cap-02c/`
- 评审方式：只读。未修改源码、测试、配置、证据或 Git 状态；未重启服务；未执行车辆运动。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心结论全部有原始证据支持：真实 Taichu+CARLA+Kernel 完成 `w6→bay11_slot` 闭环泊车，独立判定 9/9 通过，视觉位置/路线动作解耦正确且不兼容动作仍被拒绝，停车弧继续规则无阻断性安全缺陷。备注项为非阻断的观测可追溯性与跨场景验证限制（见 §7）。

---

## 2. 评审范围与版本一致性

- HEAD `2d88614bff8ccef2897b8178bf30a2835166c8b0` / `main`，与报告一致；无新提交（`git log` 复核）。
- 本任务改动以未提交状态存在于工作树：已跟踪修改 `src/vln/nav/{visual_decision,errors,__init__}.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/{test_visual_decision,test_nav_execution,test_nav_prompt}.py`；`src/vln/carla/parking_control.py`、`scripts/carla_vln_navigate.py`、`tests/vln/test_carla_*` 为未跟踪文件。运行↔源码对应关系由两条证据建立：(a) 源码 mtime（10:35-10:42 本地）早于 PASS 运行开始（run_id `20261029T024235Z` = 10:42:35 本地）与 `result.json` 写入（10:43:29）；(b) `code_change.txt` 记录的 12 个 sha256 经本评审脚本逐一复核 **全部匹配当前文件**。
- 透明性说明：`code_change.txt` 的哈希段是执行阶段在运行之后补录的（文件 mtime 可证）。补录值为当前文件实际哈希且与运行时代码一致（源码在运行后未再修改，本评审期间全部测试复跑行为一致），可追溯性成立但属事后补录——已计入 §7 备注。
- 实际检查材料：上述源码/测试的完整 diff 或全文；`A_cont_w6_bay11/result.json` 逐轮与终态、`A_w6_bay11/result.json`（首次失败）、两个 `kernel_bridge_transactions.jsonl`、控制台日志、`run_summary.txt`、`repro_commands.txt`、`code_change.txt`、`diagnostics/` 两个探针；聚焦与全量测试独立复跑。

---

## 3. 真实闭环泊车核验

**结论：真实闭环成立，关键数值经独立复算一致。**

1. **真实模型/图像**：`model_health` 为本地 `cuda:0` 的 `ZDTaichu5.0-9B`；两轮 HTTP 200、独立 `server_response_id`、`image_sha256_matches_frame=true`、推理时间窗严格有序（R1 02:42:38→50，R2 02:42:52→03:04）、token `1625/225`、`2170/222`，无 mock/缓存特征。
2. **决策→仲裁→执行时序链**：R1 模型 `RIGHT/RIGHT`（证据文本"右侧立柱上清晰可见B1…右侧通道可通行"）→ 匹配 `w6`（-5.099,-9.901,-49.42°，与 CAP-01/02B 起点位姿一致）→ 选中 `w6→w7`（-14.015°）→ Kernel `carla-02-r01-req-10717204` `authorized=true, completed`，移动 1.4277 m；R2 模型 `RIGHT/RIGHT` → 匹配 `w7` → 选中 `w7→bay11_turn`（-114.698°，候选中唯一可达 bay11）→ `carla-02-r02-req-10717285` `completed`，`parking_phase=true`，移动 6.767 m 至 `bay11_slot`。控制台日志与 jsonl、result.json 内嵌事务三处一致。
3. **车辆确实到达目标（非仅事务状态）**：`final_state (-9.487,-16.038,yaw -176.413°,speed 0)`；本评审用图常量 bay11 中心 (-9.5,-16.14) 复算：距离 `0.103 m`、航向误差 `3.587°`，与 `final_goal_evaluation` 和 `parking_verdict.measurements` 记录值**逐位一致**；`stop.reason='goal_reached'`。
4. **独立判定 9/9 来自真实终态**：`checks` 九项全 true（target_identity/position/heading/footprint/stopped/stop_stable/no_collision/no_unresolved_safety_stop/kernel_execution_completed）；测量字段全部由 `final_state` 坐标派生（复算吻合），非模型自述。`collision_events=[]`、`collision_count=0`；稳定漂移 `0.000 m`；总运动 `8.195 m = 1.4277 + 6.767`。
5. **最终照片被正确排除**：报告声明静态 helper 相机照片显示 03 号位、不作为判定依据。判定数据源已核实为 `final_state`→几何复算；照片内容本身本评审未能目视验证（图像分析服务不可用），但其不影响判定的这一事实已由 JSON 数据链证实。
6. **边界净空 `0.053 m`（阈值 0.05）**：满足既定判据。按评审要求记录：**裕度仅 3 mm，属贴近阈值的通过，不构成充足工程安全裕度**；未修改任何阈值。

---

## 4. 视觉目标关联与路线动作解耦

**结论：解耦机制成立，拒绝路径完整保留。**

1. `visual_decision.py` 的 git diff 证实**删除**了 `POSITION_TO_DIRECTION` 映射与相等断言（非仅改提示语）；全仓 `grep` 证实 `src/`、`scripts/`、`tests/` 无任何残留引用（含导出与测试导入）。
2. 其余严格检查全部保留并被测试固定：闭集词表（位置/方向分别校验）、必需字段与重复字段解析拒绝、`Identified as` 整词身份匹配、`Visible=否` 拒绝、证据纯不确定答案拒绝（`test_visual_decision.py` 复跑通过）。
3. `AHEAD/RIGHT` 在视觉验证层合法（`test_visual_position_and_route_action_may_differ` 参数化含 4 组合），其动作仍须经 `arbitrate_route` 真实候选校验；真实首次运行（`A_w6_bay11`）中 R2 主决策 `AHEAD/STRAIGHT` 被 `no_compatible_route` 拒绝且**未创建 Kernel 事务**，同帧重决策 `AHEAD/RIGHT` 才被选中——解耦与可达性约束在真实运行中同时生效。
4. w7 候选事实与报告一致（PASS 运行 R2 仲裁元数据）：`bay11_turn RIGHT -114.7° 可达`、`w8 RIGHT -18.1° 不可达`、`w6 BEHIND -178.9° 不可达`。**两个候选同为 RIGHT**，选择由 `reachable`（生产 `excluded_nodes` 剪枝其他停车目标后的 A* 可达性）决定，非动作词匹配；`w8` 因 `reachable=false` 被 `matches_direction=false` 排除。`route_arbitration.py` 本任务未改动（CAP-02A 评审时已核），无 `w7→RIGHT`/`bay11→RIGHT` 硬编码；新增测试在真实图+真实位姿上固定了该行为（`test_w7_ahead_position_with_right_action_selects_the_bay11_branch`、`test_w7_straight_action_is_refused_when_only_right_reaches_bay11`，后者断言 `NO_COMPATIBLE_ROUTE` 且 `selected is None`）。
5. 多同名标识约束真实存在且非空话：`nav_prompt.py:318-326` route_rule 要求"Next direction 只能是路线事实中可到达目标的候选方向""多个同名目标标识时选择与可到达目标分支一致的标识作为关联证据""无法确定目标关联或无可达候选时三个字段写无法确定"，并禁止编造视觉证据。诊断探针 `w7_independence_probe.json` 证实解耦语义下真实模型能输出 `AHEAD/RIGHT`、加关联引导后输出 `RIGHT/RIGHT`。
6. 主/重决策契约一致性：两条路径均经 `build_nav_prompt(TARGET_DIRECTION, clarify_decision_fields=True, require_identity/require_evidence=True)` 构造、经**同一个** `verify_visual_decision` 验证、目标身份同源（runner 的 target 配置）；重决策额外携带 route_context（同字段语义的超集）。重决策测试断言生产构建的 prompt 含"二者允许不同"新语义。未见主新契约/重旧契约的分歧。
7. 离线执行路径安全：`offline_e2e.py` 的 direction 经 `constraint_from_directive`→规划层消费，无未经验证直接执行 direction 的路径。

---

## 5. 停车弧继续规则

**结论：作用边界正确，无阻断性缺陷；跨场景实证有限（记录为备注）。**

1. **触发条件**（`parking_control.py:90-119`）：`requested_nodes` 截断后的目标索引落在 `entry_node_ids` **且** 路线末节点属于 `goal_node_ids`，才返回路线末索引；否则返回原边界。
2. **无场景硬编码**：函数只依赖传入的路线/集合参数；runner 侧 `PARKING_ARC_ENTRY_NODE_IDS = {park_entry, bay11_turn}` 来自图模块常量（两个停车入口的通称，非方向特例）。
3. **只改执行终点**：函数仅返回 `target_index`；模型 directive、`execution_route` 校验、仲裁结果、AgentIntent v1、安全预检均不在其作用域。延伸仍在**同一条已仲裁路线**内（到该路线自身的末节点），不会跨越其他分支或目标。
4. **输入防御**：`requested_nodes` 非正整数或 `route_node_ids` 为空即 `ValueError`；索引恒被 `min(..., len-1)` 截断，无越界；空候选不适用（函数仅在仲裁 `SELECTED` 后被调用）。
5. **路径一致性**：`_drive_segment`（L1793）、`_execute_segment_via_kernel`（L2220）、异常路径（L2916）三处统一调用；重决策选中时 `execution_arbitration = redecision.arbitration`（L3361）后进入**同一**执行函数——主/重决策、Kernel/直接四条路径语义一致，无"一条继续、一条停中间点"的分歧。
6. **执行期安全链保持**：延伸段进入 `_drive_parking_segment`，`parking_phase=true`，沿用停车控制器的安全门（静态净空、预算、稳定停止）与 Kernel 授权（PASS 运行事務链完整）。
7. **首次失败的安全停止被保留**：`A_w6_bay11` 证据完整（2 个 Kernel 事务、R2 重决策后普通路段执行在弧上 `stop_reason='obstacle'` 安全停止、PARTIAL 如实记录、目录未被覆盖）。成功来自把弧段识别为停车连续执行（改用停车控制器），而非抑制 obstacle 门——首次运行中 obstacle 停止与最终运行停车相执行的证据并存，可对比。
8. **测试覆盖**：`test_carla_parking_control.py` 覆盖 bay11 触发、bay03/park_entry 触发、非停车边界不触发、越界钳制、非法输入拒绝。缺口：**"边界为入口节点但路线终点非停车目标"的组合无显式测试**（代码条件已覆盖该情形）——非阻断备注。
9. **实证范围**：真实场景仅在 bay11 验证；bay03 路径有单元测试但未重新运行 CAP-02A B/B2 真实场景（报告 §11 已如实声明）。

---

## 6. 测试结果与历史失败

本评审独立复跑，与报告**逐字一致**：

- 聚焦五文件（`test_visual_decision` + `test_nav_prompt` + `test_carla_route_arbitration` + `test_carla_route_redecision` + `test_carla_parking_control`）：**273 passed**
- 全量 `tests/vln`：**1107 passed, 2 failed, 3 skipped**

两项失败为 `test_existing_repository_image_summary` 与 `test_the_four_repository_images_are_all_loadable`，断言体均为 `assert len(images) == 4`；本评审实际清点 `images/` 目录为 **12** 张 PNG（含 10 月 17 日加入的 8 张微信图片）。与本任务改动（视觉决策契约/停车控制/导航脚本）无代码或数据交集，属既有失败；全套测试非全绿，报告如实区分。

关键回归测试测的是**行为**而非字符串：w7 真实图上 `AHEAD/RIGHT` 选中 bay11 分支（完整 `arbitrate_route` 调用断言 `selected_edge`/`selected_route_node_ids`）、`AHEAD/STRAIGHT` 返回 `NO_COMPATIBLE_ROUTE` 且无 selected；验证器参数化拒绝非法词表/身份/证据；继续规则为行为断言（返回索引值）。

首次中间失败证据完整保留（`A_w6_bay11/` 目录、独立事务文件、控制台日志），未被成功运行覆盖。

---

## 7. 问题分级

**阻断项：无。**

非阻塞备注：

1. **边界净空 0.053 m / 阈值 0.05 m**：满足既定判据但裕度仅 3 mm，工程裕度有限（按评审要求记录；不构成拒绝理由）。
2. **源码哈希事后补录**：`code_change.txt` 哈希段由执行阶段在运行后补录；当前哈希经脚本复核全部匹配，且源码 mtime 早于运行，运行↔代码对应关系成立，但属事后归档补全。
3. **继续规则跨场景实证有限**：仅 bay11 真实验证；bay03 路径仅单元测试（报告已声明）。"入口边界+路线终点非停车目标"组合缺显式单元测试（代码已覆盖）。
4. **最终照片内容未目视核验**（图像分析服务不可用）；照片不作为判定依据的事实已由 JSON 数据链证实。
5. **主决策 prompt 未预注入路线候选**（仅重决策携带）；本次真实主决策已直接选中可达分支，其他场景下的充分性未验证——报告 §11 已如实声明，不将其表述为已证实的泛化能力（报告边界准确，无夸大）。
6. **两项既有 `images/` 数量断言失败**（12 vs 4），与本任务无关，维持现状。

---

## 8. 最终结论

**CAP-02C 验收通过（ACCEPTED_WITH_NOTES）。** 在报告版本（HEAD `2d88614` 工作树状态，哈希与 mtime 双重锚定）上：`w6→bay11_slot` 的真实闭环泊车由真实模型、真实仲裁、双 Kernel 授权事务与来自真实终态的独立 9/9 判定共同证实，关键指标经本评审独立复算一致；视觉位置与路线动作的语义解耦以"词表/身份/证据严格性不变 + 可达性仲裁兜底"的方式实现，不兼容动作在真实运行中仍被拒绝且不产生执行事务；停车弧继续规则作用边界经源码与测试核验无阻断缺陷。结论范围限于 `w6→bay11` 单场景（bay03 方向未重新实测）与当前代码状态；备注项均不动摇上述核心结论。本评审到 CAP-02C 为止。
