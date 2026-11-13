# M1-VLN-STM-01-REVIEW — GLM-5.3 独立实施后评审

评审对象：`M1-VLN-STM-01-EXEC — 最小可运行导航记忆闭环`（DeepSeek 实施，报告 `docs/M1-VLN-STM-01-RESULT.md`）。

评审方式：只读源码核验 + 独立离线测试执行。未修改任何生产代码、测试、配置或报告；未执行任何 Git 写操作；未启动 Host、未调用真实模型、未发起网络请求。本评审报告本身是本次评审唯一新建文件。

## 1. 最终裁决

**`ACCEPTED_WITH_NOTES`**

理由：核心验收项全部有直接源码与独立复现的测试证据支持——记忆确实经真实循环路径进入下一轮模型输入（在生产组装的文本中被测试实际捕获）、真实 Response 反馈未被替代、账本与 task/round/request/Response 关联正确、事实语义与失败/Stub/有界性符合声明、禁用路径与既有校验/执行路径未被改变、报告的四条测试结果全部独立复现。两条非阻塞备注见第 6 节（传输异常轮的 request_id 完整性、一个异常分支缺循环级专项测试），均不推翻核心闭环。

## 2. 实际核验的文件与函数锚点

| 文件 | 核验内容 |
|---|---|
| `src/vln/stm.py` | 全文（673 行）。`classify_response`（:88-123）、`MemoryFact`（:126-136）、`NavigationRoundRecord`（:148-168）、`record_execution`（:240-278）、`record_unsubmitted`（:280-315）、`record_uncertain`（:317-354）、`remember_fact` 冲突逻辑（:367-417）、`render_context` 截断（:479-528）、`_append_record` 严格递增（:532-540）、`_update_from_execution`（:550-606） |
| `src/vln/visual_loop.py` | 全文（233 行）。`VisualLoopModelClient.stm` 字段（:81）、`generate` 的 Response 分支（:86-105）、`run_visual_parking_loop` 的 memory 接线与同一性校验（:150-164）、`_round_executor` 三类异常分支 + 成功记录（:166-213）、`mark_stopped`（:226-231） |
| `src/vln/vlm/image_path_client.py` | 全文（142 行）。`STM_SECTION_HEADER`（:47）、`generate_with_feedback` 的 context_text 追加与"无反馈不许带记忆"防御（:94-141） |
| `tests/vln/test_stm.py` | 全文（368 行，9 个测试函数，其中 1 个参数化 5 例） |
| `tests/vln/test_visual_loop_inputs.py` | 测试替身（:87-212）与 5 个 STM 循环级测试（:967、:1053、:1079、:1112、:1143） |
| `src/vln/nav_execution.py`、`src/vln/pipeline.py` | 仅核对未被本任务修改（mtime 与 git 状态）及其在闭环中的既有角色 |

## 3. 关键闭环调用链核验结果（源码级，逐环确认）

`run_visual_parking_loop(memory=...)`（visual_loop.py:109）
→ memory 非 None 时要求 `VisualLoopModelClient` 并设置/校验 `model.stm` 同一对象（:150-164）
→ `run_parking_loop(round_executor=...)`（pipeline.py:154-261，未改动）
→ 每轮 `_round_executor(raw_text, round_index)`（visual_loop.py:166）调用真实 `execute_visual_decision`（nav_execution.py:243-281，未改动：六字段解析/验证 → `to_agent_intent` → `build_request` → `HostClient.send`）
→ 成功后 `memory.record_execution(execution, round_index=round_index)`（visual_loop.py:211-212），`round_index` 来自 `run_parking_loop` 的真实循环变量
→ 下一轮 `current_observation = 上一轮 Response`（pipeline.py:258-259）
→ `VisualLoopModelClient.generate`（visual_loop.py:83-106）：Response 分支先用注入编码器编码真实 Response（`prepared.text`），再 `stm.render_context()` 得 `context_text`
→ `generate_with_feedback(image_path, instruction, prepared.text, context_text=context_text)`（image_path_client.py:94-141）：合并文本 = 当前指令 + `FEEDBACK_SECTION_HEADER` + 真实反馈，再追加 `STM_SECTION_HEADER` + 记忆摘要；`context_text` 无 `feedback_text` 时直接拒绝（:120-126），记忆不可能脱离真实反馈单独出现
→ 循环结束 `memory.mark_stopped(result.stop_reason)`；异常路径 `mark_stopped("exception")` 后原样重抛（visual_loop.py:226-231）。

对验收项 C 的八个要点的结论：

1. **真实循环路径读取**：是。`render_context` 的唯一生产调用点在 `VisualLoopModelClient.generate`（visual_loop.py:98-99），该客户端是循环注入的 model。
2. **记忆来自上一轮真实执行/视觉决策**：是。记录发生在 `_round_executor` 内、下一轮 `generate` 之前。
3. **进入下一轮实际模型输入**：是。追加进传给后端的合并文本（image_path_client.py:139-141），不是日志或测试变量。
4. **与真实反馈分开、不替换**：是。反馈段在前、STM 段在后，结构上追加而非替换；且无反馈时禁止携带记忆。
5. **明确标注历史信息**：是。节标题"短期导航记忆（历史信息，不是当前图像观测）" + payload 内 `"source":"history"` 与 note。
6. **事实与执行状态符合来源**：是。事实仅来自 decision/directive/intent/真实 Response 分类；`physical_arrival` 固定 `"unknown"`。
7. **未绕过六字段与 AgentIntent 校验**：是。`nav_execution.py` 未被本任务修改（mtime 19:00 前无变动），测试 1079 证明无效输出 `host.builds == 0 and host.sends == 0`。
8. **不污染严格解析的输出区**：是。STM 只出现在输入文本；模型输出的解析路径未变。

**对关键测试的独立性检查**（验收项 C 重点）：`test_stm_context_reaches_the_next_model_input_and_rounds_are_linked`（test_visual_loop_inputs.py:967）使用 `_FakeImageBackend` 在 `generate_image(image_path, instruction)` 这一生产缝记录**实际调用参数**，并驱动完整 `run_visual_parking_loop`（Host 与 HTTP 后端为测试替身，NAV-09/NAV-10/编码器/STM 全为真实实现）。断言针对 `backend.calls[1][1]`：包含 `ResponseFeedbackEncoder().encode(result.responses[0]).text` 原文（生产编码器对真实 Response 的输出）、`STM_SECTION_HEADER`、且反馈段索引先于 STM 段；STM 段 JSON 解析出 `task_id == "task-stm-1"`、`rounds[0].round == 0`、`rounds[0].request_id == "nav11a-req-0"`、`target_identity` 事实；反馈段单独解析出 `request_id == "nav11a-req-0"`、`ok is True`。账本断言含 `record.response is result.responses[index]`（同一对象）。**该测试不是预先拼接字符串的假阳性**。

## 4. 核心测试独立执行结果

| 命令 | 结果 | 与报告比对 |
|---|---|---|
| `PYTHONPATH=src python -m pytest tests/vln/test_stm.py tests/vln/test_visual_loop_inputs.py -q` | 退出码 0，**45 passed**（0.11s） | 一致 |
| `PYTHONPATH=src python -m pytest tests/vln -q -k "not existing_repository_image_summary and not the_four_repository_images_are_all_loadable"` | 退出码 0，**745 passed, 2 deselected**（3.41s） | 一致 |
| `PYTHONPATH=src python -m pytest tests/vln -q` | **745 passed, 2 failed**（pytest 退出码 1） | 一致 |
| `PYTHONPATH=src python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_nav_11c.py tests/integration/test_vln_loop_e2e.py -q` | 退出码 0，**6 skipped**（0.08s）；本评审环境 `VLN_KERNEL_HOST_EXE` 未设置 | 一致 |

（环境说明：以上均为离线确定性测试，未启动 Host、未联网。）

## 5. 对 DeepSeek 报告关键声明的逐项判定

| 报告声明 | 判定 | 依据 |
|---|---|---|
| `stm.py` 实现 FactStatus/RoundOutcome/NavigationRoundRecord/NavigationTaskMemory，冲突时旧事实 stale 并保留 previous_value/superseded_by_round | **已证实**（源码+测试） | stm.py:49-85、:126-136、:401-415；test_stm.py:152-171 |
| `render_context()` 有界、确定性、标注历史、固定 `physical_arrival:"unknown"` | **已证实** | stm.py:479-528；test_stm.py:291-293、:357-367 |
| `visual_loop.py` 新增可选 stm 字段与显式 memory 参数，`memory=None` 保持原行为 | **已证实** | visual_loop.py:81、:121、:150-164、:97-105 |
| `_round_executor` 记录成功/拒绝/传输不确定轮次 | **已证实** | visual_loop.py:177-213 |
| `image_path_client.py` 独立 STM 段、不替换真实反馈 | **已证实** | image_path_client.py:47、:120-141 |
| 下一轮模型输入包含上一轮记忆（测试在生产缝捕获） | **已证实** | 第 3 节分析；test:967 |
| 禁用路径 `context_text=None` 与原输入一致 | **已证实** | 源码：feedback 存在且 context None 时合并串与旧构造逐字节相同；测试 1053 断言反馈段 JSON 与编码器输出**全等**（非仅"无 STM 标题"），证据充分 |
| 无效输出不达 Host、记录 not-submitted | **已证实** | test:1079（builds==0、sends==0） |
| 失败 Response 记录为 execution-failed、不产生到达事实 | **已证实** | test:1112；stm.py:601-606 |
| 传输异常记录 uncertain、无重试 | **已证实** | test:1143（sends==2 后停止） |
| 四条测试命令的结果数字 | **已证实**（第 4 节全部复现） | 独立执行 |
| 未修改 Kernel/Host/IPC/app.py；6 个 tracked 修改文件保持原状（399 insertions / 12 deletions） | **已证实** | `git diff --stat` 完全一致；Agent-Kernel/、runtime_host/、protocol/ 在本任务时间窗（今日 19:00 后）无文件变动；STM 相关文件 mtime 为 20:13-20:14 |
| 报告 §2 调用链锚点（visual_loop.py:166-213、:83-106、:230-231；stm.py:240-278、:479-528；image_path_client.py:94-141；pipeline.py:258-259 等） | **已证实**（逐个行号核对无误；`run_visual_parking_loop` 实际跨 :109-232，报告写 :109-164 仅覆盖签名段，非错误） | 源码 |
| 对 `NavigationExecutionError` 记录真实 request_id/Response 并标 uncertain | **部分证实**：源码正确（visual_loop.py:184-197 取 `exc.request.request_id` 与 `exc.response`，异常类定义确认携带二者，nav_execution.py:86-107），且有 `record_uncertain` 单元测试与无记忆时的既有循环测试（test:712）；但**缺少带 memory 的循环级专项测试** | 源码+测试 |

## 6. 发现的问题

### 阻塞核心验收的问题

无。

### 非阻塞备注

1. **传输异常轮的 request_id 完整性轻微不足**。`_round_executor` 的通用异常分支（visual_loop.py:198-209）将 `request_id=None` 记入 uncertain 轮，即使该轮的 request 已构造并可能已达 Host（测试 1143 中 `host.builds == 2` 证明第二轮请求已构建）。该 request_id 本可由闭包内的 `request_id_factory(round_index)` 确定性获得。STM-00 已指出 uncertain 轮的 request_id 关联是关键事实。影响有限：不产生虚假事实、不伪造成功、循环以异常终止，不破坏轮次关联链；属验收项 E"记录失败时没有丢失已存在的真实 request_id"的部分未满足（`NavigationExecutionError` 路径已满足，纯传输路径未满足）。
2. **`NavigationExecutionError` → `record_uncertain` 分支缺循环级专项测试**（见第 5 节末行）。该分支的组件（异常携带 request/response、record_uncertain 保留二者）分别有测试，接线本身仅源码核实。

## 7. 两项图片数量失败与集成跳过的证据判断

- **两项失败与 STM 无关：接受该判断**。独立复现的实际失败输出为 `assert 12 == 4`（`tests/vln/test_server_client.py:923` 与 `tests/vln/test_image_input.py` 对 `images/*.png` 数量的断言）；两个测试文件均无任何 stm 引用（grep 为空）；`images/` 目录整体为既有未跟踪内容（`?? images/`），非本任务产生。STM 代码不涉及文件系统图像清点，改动不可能造成该失败。按评审指令作为既有工作区限制记录，不要求修改图片或测试。
- **集成测试 6 skipped：不视为通过**。独立执行确认 6 skipped，原因是 `VLN_KERNEL_HOST_EXE` 未设置（本评审环境同样未设置），未重建/启动 Host，符合指令约束；本评审报告中这些测试仅记录为"跳过"。

## 8. 工作区边界核验

- HEAD 仍为 `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`，无新提交。
- 6 个 tracked 修改文件与实现前基线完全一致（`git diff --stat`：6 文件、399 insertions / 12 deletions，与报告 §6 数字一致）。
- Agent-Kernel/、runtime_host/、protocol/ 在本任务时间窗内零文件变动（find -newermt 2026-10-17 19:00 为空）；本任务实际触碰的文件为 `src/vln/stm.py`（新增）、`tests/vln/test_stm.py`（新增）、`docs/M1-VLN-STM-01-RESULT.md`（新增）、`src/vln/visual_loop.py`、`src/vln/vlm/image_path_client.py`、`tests/vln/test_visual_loop_inputs.py`（均为更新既有未跟踪文件，报告如实区分了"新增"与"更新"）及 pycache。
- 独立兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`：本评审未做任何写操作；其在本仓库内的快照目录无时间窗内变动。
- **无法独立证实的事项**：实施过程中的 Git 操作历史（如是否曾执行过又被撤销的写操作）无法从当前工作区证据排除或证明，本评审只能确认当前状态与报告声明一致；`src/vln/pipeline.py`、`src/vln/nav_execution.py` 的既有修改早于本任务（mtime 与 STM-00 期一致），"本任务未改动"基于 mtime 与 diff 形态推断，无更早基线快照可做逐字节比对。

## 9. 范围遵守

本评审仅针对 M1-VLN-STM-01-EXEC 的交付验收。未评估 STM-02/后续阶段、未评审 VLN-AVP 总体架构、未重新审计 NAV-09/11/13A 或 STM-00 成果（仅核验本次直接依赖的接口语义）、未对 Agent-Kernel/Host/IPC 提出任何重构要求。任务范围外事项（仅提及不展开）：`images/` 下有 8 张超出既有测试预期的图片属工作区内容管理问题，与本次任务无关。

---

**最终裁决：`ACCEPTED_WITH_NOTES`** —— 最小可运行导航记忆闭环成立：记忆经真实循环路径进入下一轮模型输入、真实 Response 反馈完整保留、账本关联与事实语义正确、禁用兼容与失败路径可靠、报告测试结果全部独立复现。两条非阻塞备注（传输异常轮 request_id 记为 None、一个异常分支缺循环级专项测试）不影响上述核心结论。
