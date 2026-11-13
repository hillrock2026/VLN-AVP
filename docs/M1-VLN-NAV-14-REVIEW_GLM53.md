# M1-VLN-NAV-14-REVIEW — GLM-5.3 独立实施后评审

评审对象：`M1-VLN-NAV-14-EXEC — 逐轮视觉观测输入`（DeepSeek 实施，报告 `docs/M1-VLN-NAV-14-RESULT.md`）。

评审方式：只读源码核验 + 独立离线测试执行。未修改任何生产代码、测试、配置或文档；未执行 Git 写操作；未启动 Host、未调用真实模型。本评审报告是本次评审唯一新建文件。

## 1. 最终裁决

**`ACCEPTED_WITH_NOTES`**

理由：NAV-14 的核心目标——逐轮图像按序到达真实模型客户端调用边界、第二轮同时收到新图像 + 真实 Response 反馈 + STM 上下文、缺图显式拒绝且不复用旧图、旧单图接口逐字节保持、严格校验与授权执行路径未被触碰——全部由源码阅读与独立复现的测试（49 passed）支持。报告的所有测试数字、接口行为声明与源码锚点经逐项核对准确。备注项均非阻断（见第 6 节）。

## 2. 评审范围、HEAD 与工作区状态

- HEAD：`c25f28e077a4e7d522d64e9ca0fd6c44bda21063`（分支 `main`，与前序任务一致，无新提交）。
- 已跟踪修改文件仍为既有 6 个（`git diff --stat`：6 文件、399 insertions / 12 deletions，与实现前基线一致）。
- 本任务实际改动（mtime 20:46 窗口）：`src/vln/visual_loop.py`、`tests/vln/test_visual_loop_inputs.py`（均更新既有未跟踪文件）。`stm.py`（20:13）、`image_path_client.py`（20:11）、`nav_execution.py`（13:16）、`pipeline.py`（16:41）均早于本任务窗口——报告"未修改 stm.py / image_path_client.py / Agent-Kernel / Host / IPC"的声明由 mtime 与 git 状态证实；`Agent-Kernel/`、`runtime_host/`、`protocol/` 在 20:15 后零文件变动。

## 3. 核心验收点逐项结论

### A. 逐轮图像输入是否真实成立 — 成立

- `image_paths` 传入：`run_visual_parking_loop`（visual_loop.py:170-245）校验序列（拒 str/bytes、非空、每项 path-like 且非空白），与 `image_path` 同时提供时强制 `image_path == image_paths[0]`（:232-237），与 `model.image_paths` 冲突时拒绝（:238-241），随后 `model.image_paths = normalized; model.reset_observations()`（:242-243）。循环入口未提供序列但模型自带时自动采纳（:212-214），保证游标总在有序列时重置。
- `_round_image`（:114-142）：有序列时**调用序号是唯一权威**——要么返回 `image_paths[_call_index]`，要么在越界时抛 `MissingRoundObservationError`（:125-129）；任何分支都不返回 `self.image_path` 或上一条目，**不存在退回上一张图的路径**。无序列时保持旧规则（非 Response 轮用 observation、反馈轮用 `image_path`，:122-123）。
- `generate()`（:144-167）：本轮图像作为第一个实参传给**实际图像客户端**——轮 0 走 `image_client.generate(self._round_image(...), ...)`（:167），反馈轮走 `generate_with_feedback(self._round_image(...), ...)`（:161-166）。不是日志、状态对象或回调参数。
- 消费语义：`_call_index` 每次模型调用恰好 +1（`_round_image` 每调用一次消费一条），第 N 轮用 `image_paths[N]`。测试 1194 断言后端实收 `[A, B, C]` 且 `calls[1][0] != calls[0][0]`。
- 缺图时机：异常在该轮 `generate` 的图像选择处抛出，先于任何图像后端调用与该轮任何 Host 工作；`MissingRoundObservationError` 是 `ModelCallError` 子类，经 `run_parking_loop` 的 `except ModelCallError: raise`（pipeline.py:218-219）原样传播，`run_visual_parking_loop` 记 `mark_stopped("exception")` 后重抛。测试 1227 证明后端只有 1 次调用、`host.builds == 1`、无复用。
- 连续多循环的游标重置：源码级可靠（凡有序列即入口重置，:243；纯旧模式不使用游标）。无同实例连续两循环的专项测试（见第 6 节备注 3）。
- 两种接口：`image_paths=[A,B,C]`（测试 1194）与旧 `image_path=A`（测试 1257，三轮全用 A、无 STM 段）均验证。混合提供时一致性校验与报错清晰（:232-241）。
- 仅 `VisualLoopModelClient` 支持逐轮注入（:216-219 fail-fast）：与既有设计一致——图像输入本来就是该类的接缝（STM-01 同样选择此接缝），通用 `ModelClient` 不受影响，不构成 NAV-14 的兼容性风险。

### B. 第二轮是否同时收到图像 B、真实 Response 与 STM 上下文 — 成立（本次最重要项）

`test_stm_context_reaches_the_next_model_input_and_rounds_are_linked`（test:971-1062）与 `test_each_round_sends_its_own_image_to_the_model`（test:1194-1224）独立核验结论：

- 断言在 `_FakeImageBackend.generate_image(image_path, instruction)` 生产缝读取**实际调用参数**：测试驱动完整 `run_visual_parking_loop`（Host 与 HTTP 后端为替身，NAV-09/NAV-10、编码器、STM、图像序列消费全部为真实生产代码），不是测试预拼接的字符串。
- 第一轮用图 A、第二轮用图 B：`[call[0] for call in backend.calls] == [A, B, C]`（:1027、:1214）。
- 第二轮文本含真实反馈：`ResponseFeedbackEncoder().encode(result.responses[0]).text in second_text`（:1033，生产编码器对真实 Response 的原文）；反馈段 JSON 单独解析出 `request_id == "nav11a-req-0"`、`ok is True`（:1055-1062）。
- 第二轮文本含 STM 段：`STM_SECTION_HEADER` 存在、位于反馈段**之后**（:1031-1036），段内 JSON 含 `task_id`、`rounds[0].round/request_id/outcome`、`target_identity` 事实、`physical_arrival: "unknown"`（:1038-1051）——STM 未替代真实 Response。
- 任务级 STM 对象跨轮一致：`model.stm is memory`（:995）；账本 `task_id` 稳定、`round_index [0,1]`、`intent_id`/`request_id` 来自工厂、`record.response is result.responses[index]`（:1003-1020）。
- 证据边界（如实表述）：以上证明到 `ServerImageModelClient` 之下、后端 `generate_image` 的参数为止；真实 HTTP 传输与 ZDTaichu 模型行为未验证。报告 §5 已如实声明此边界，未夸大。

### C. 缺图与兼容性 — 成立

- `test_missing_round_observation_is_refused_not_reused`（:1227-1254）：仅 [A] 时第 2 轮抛 `MissingRoundObservationError`；后端仅 1 次调用、`host.builds == 1 / sends == 1`；账本 1 条（轮 0 成功）、`stop_reason == "exception"`。明确拒绝、时机正确、无复用。
- `test_single_image_path_is_still_reused_without_a_per_round_sequence`（:1257-1280）：旧接口三轮全用同一 `image_path`，反馈段存在、STM 段不存在——旧行为逐字节保持（源码层面 `_round_image` 无序列分支返回值与 NAV-14 前实现等价）。
- 边界缺陷排查：游标越界即抛（无 wrap-around）；重入由入口重置覆盖；序列与调用次数一一对应（每轮一次 `generate`、每次消费一条）。未发现本任务内的真实缺陷。

### D. 既有反馈、记忆与错误语义 — 保持

`visual_loop.py` 的 STM 接线（:254-268）与 `_round_executor` 三个异常分支 + 成功记录（:270-317）与 STM-01 版本逐行一致（本评审对比阅读确认）；STM-01 全部测试仍在 49 passed 中。新增 `test_navigation_execution_error_keeps_the_real_response_as_uncertain`（:1283-1322）填补了 STM-01 评审指出的缺口：ok=True 但输出契约不可信 → `NavigationExecutionError` 分支记录真实 `request_id == "nav11a-req-0"`、`record.response is host.responses[0]`（同一真实对象）、outcome `uncertain`、不标成功、无 `arrived` 事实——与报告声明一致，且未扩大断言范围。

### E. 导航意图与授权执行边界 — 未发现 NAV-14 引入的绕过

调用链仍为：模型输出 → `parse_visual_decision`/`verify_visual_decision`/`to_agent_intent`（nav_execution.py:262-264，文件未被本任务触碰）→ `build_request` → `HostClient.send`（:268-269）→ 既有 Host/Kernel 授权路径。图像逻辑完全位于模型客户端一侧，与执行授权无耦合；无效输出不达 Host（测试 1091 仍在套件中并通过）。`parking.move` 仍为 Stub，`stub_completed` 未被解释为真实到达（测试 971 断言 `physical_arrival: "unknown"`）。此结论仅为调用链检查，不构成对 Kernel 全部安全属性的重新验证。

## 4. 独立运行的测试结果

| 命令 | 退出码 | 结果 | 与报告比对 |
|---|---|---|---|
| `PYTHONPATH=src python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_stm.py -q` | 0 | **49 passed**（0.11s） | 一致 |
| `PYTHONPATH=src python -m pytest tests/vln -q -k "not existing_repository_image_summary and not the_four_repository_images_are_all_loadable"` | 0 | **749 passed, 2 deselected**（3.37s） | 一致 |
| `PYTHONPATH=src python -m pytest tests/vln -q` | 1 | **749 passed, 2 failed**（3.43s） | 一致 |
| `PYTHONPATH=src python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_nav_11c.py tests/vln/test_vln_loop_e2e.py 所在集成目录 -q`（三文件） | 0 | **6 skipped**（`VLN_KERNEL_HOST_EXE` 未设置） | 一致；跳过不视为通过 |

## 5. 对 DeepSeek 报告准确性的判断

| 声明 | 判定 |
|---|---|
| 新增 `MissingRoundObservationError`、`image_paths`/`reset_observations()`/`_round_image()`、`image_path` 可选 | **已证实**（visual_loop.py:61-68、:103、:109-142、:173-174） |
| 逐轮消费语义、缺图抛错不复用、入口重置游标 | **已证实**（源码 + 测试 1194/1227） |
| 旧单图行为完全保留 | **已证实**（测试 1257 + 源码 :122-123 无序列分支等价） |
| 双提供一致性校验 | **已证实**（:232-241；测试 971 实际同时提供两者） |
| 四组测试数字（49/749+2deselected/749+2failed/6 skipped） | **已证实**（全部独立复现，含退出码） |
| 测试行号锚点 971/1194/1227/1257/1283 | **已证实**（全部精确） |
| 源码行号锚点 | **基本准确**（:61-68、:103 精确；reset/_round_image 实际 109-142、generate 实际 144-167、循环入口校验实际 212-243，报告区间略偏，语义全部存在，不构成缺陷） |
| 未修改 stm.py/image_path_client.py/Kernel/Host/IPC | **已证实**（mtime + git 状态） |
| 仅 Fake 后端/Fake Host 验证、未验证真实模型与 Host | **如实声明，未夸大** |
| 集成跳过不算通过 | **如实记录** |
| Stub 非真实到达 | **如实声明**（`physical_arrival: "unknown"` 有测试断言） |
| 遗漏会改变验收结论的失败或限制 | **未发现** |

## 6. 阻断问题或非阻断备注

**阻断问题：无。**

非阻断备注：

1. **仅离线替身验证**：图像序列、反馈与 STM 到达的是 Fake 后端的 `generate_image` 参数边界；真实 HTTP 传输与 ZDTaichu 模型行为未验证（报告已声明；影响范围：不改变输入组装结论，但真实多模态传输留待后续真实链路任务）。
2. **全量套件 2 个既有失败**：`test_existing_repository_image_summary` 与 `test_the_four_repository_images_are_all_loadable` 实际断言 `assert len(images) == 4`，当前 `images/*.png` 独立清点为 12 张——与本任务改动无关（纯文件系统计数断言，两个测试文件不涉及 visual_loop/stm），保持既有工作区限制记录，不要求修改。
3. **连续循环游标重置无专项测试**：同一模型实例先后执行两个 `run_visual_parking_loop` 时游标重置的正确性仅源码级核实（:212-214 采纳 + :243 重置），无直接测试。影响范围：当前单线程、每轮一次模型调用的用法下无风险；不阻断验收。

## 7. 范围遵守

本评审仅覆盖 NAV-14 的验收问题。未审计 Agent-Kernel 内部实现（调用链检查仅确认 NAV-14 未引入绕过）、未重新全面评审 STM-01 语义（仅核验保留）、未评审或规划 NAV-15/16 及其他任务、未对通用 `ModelClient` 提出泛化重构要求。
