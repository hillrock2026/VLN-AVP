# M1-VLN-STM-01-RESULT — 最小可运行导航记忆闭环

## 1. 实施结果

已实现应用层 STM，并接入现有视觉导航循环：

- 新增 `src/vln/stm.py`
  - `FactStatus`：`observed` / `confirmed` / `hypothesized` / `stale`。
  - `RoundOutcome`：`not-submitted` / `rejected` / `failed-before-execution` / `execution-failed` / `observation-failed` / `software-succeeded` / `uncertain`。
  - `NavigationRoundRecord`：保存 `task_id`、`round_index`、`intent_id`、`action`、`target`、视觉判断、验证结果、`request_id`、完整 `Response`、结果分类、错误和停止原因。
  - `NavigationTaskMemory`：有界的轮次账本、事实、未解决问题；冲突时新事实优先，旧事实标记为 `stale` 并保留 `previous_value` / `superseded_by_round`。
  - `render_context()`：生成有长度上限的确定性历史摘要，明确标注“历史信息、不是当前图像证据”，并固定写入 `physical_arrival: "unknown"`。
- 修改 `src/vln/visual_loop.py`
  - `VisualLoopModelClient` 新增可选 `stm` 字段。
  - `run_visual_parking_loop(...)` 新增显式 `memory` 参数；`memory=None` 保持原有行为。
  - `_round_executor` 记录成功执行、被拒绝、以及传输不确定的轮次。
  - 下一轮模型调用前读取 `memory.render_context()` 并传给图像输入客户端。
- 修改 `src/vln/vlm/image_path_client.py`
  - 新增 `STM_SECTION_HEADER`。
  - `generate_with_feedback(..., context_text=None)` 在真实 Response 反馈段之后追加独立 STM 段；不替换真实反馈。
- 新增测试 `tests/vln/test_stm.py`，并在 `tests/vln/test_visual_loop_inputs.py` 增加 5 个循环级测试。

未修改：Agent-Kernel 快照、Runtime Host、IPC 协议、能力注册/授权逻辑、`src/vln/app.py` 的既有默认组合路径。未运行真实模型、未启动 Host、未控制车辆。

## 2. 真实调用链

```text
调用方创建 NavigationTaskMemory(task_id=...)
  -> run_visual_parking_loop(memory=memory)              src/vln/visual_loop.py:109-164
     -> run_parking_loop(round_executor=...)             src/vln/pipeline.py:154-261
        -> _round_executor(raw_text, round_index)        src/vln/visual_loop.py:166-213
           -> execute_visual_decision(...)               src/vln/nav_execution.py:243-281
              -> parse_visual_decision / verify / to_agent_intent
              -> build_request -> HostClient.send -> 真实 Response
           -> memory.record_execution(...)               src/vln/stm.py:240-278
        -> 下一轮 current_observation = 上一轮 Response    src/vln/pipeline.py:258-259
        -> VisualLoopModelClient.generate(...)           src/vln/visual_loop.py:83-106
           -> ResponseFeedbackEncoder 编码真实 Response   src/vln/observation.py:214-237
           -> stm.render_context()                       src/vln/stm.py:479-528
           -> generate_with_feedback(..., context_text)  src/vln/vlm/image_path_client.py:94-141
        -> memory.mark_stopped(stop_reason)              src/vln/visual_loop.py:230-231
```

关键锚点：

1. **task_id**：由调用方构造 `NavigationTaskMemory(task_id=...)`；`task_id` 在一次任务内稳定，最大 128 字符。
2. **round_index / 轮次记录**：`run_parking_loop` 提供 `round_index`；`record_execution` / `record_unsubmitted` / `record_uncertain` 写入账本。
3. **视觉判断与意图校验**：`execute_visual_decision` 仍走既有 NAV-09 三层和 `AgentIntent` 校验，未被绕过。
4. **授权执行路径**：仍通过 `HostClient.send` → 现有 Host；未直接调用执行器。
5. **Response / request_id 关联**：`record_execution` 使用 `execution.request.request_id` 和 `execution.response`（同一个真实对象）。
6. **记忆更新**：成功轮更新 `target_identity` / `navigation_direction` / `subgoal` / `last_action` / `last_action_outcome`；失败或不确定轮不会写成成功。
7. **下一轮模型输入**：`VisualLoopModelClient.generate` 读取 `stm.render_context()`，由图像客户端追加到反馈段之后。
8. **禁用路径**：`memory=None` 且 `VisualLoopModelClient.stm is None` 时，`context_text=None`，与原有输入一致。

## 3. 关键证据

证明“下一轮实际收到的模型输入包含前一轮记忆”的测试：

- `tests/vln/test_visual_loop_inputs.py:967`
  `test_stm_context_reaches_the_next_model_input_and_rounds_are_linked`
  - 使用假图像后端记录实际 `generate_image(image_path, instruction)` 调用。
  - 第二轮实际文本 `backend.calls[1][1]` 同时包含：
    - `FEEDBACK_SECTION_HEADER`
    - `ResponseFeedbackEncoder().encode(result.responses[0]).text`（真实上一轮 Response）
    - `STM_SECTION_HEADER`
    - STM JSON 中的 `task_id`、`rounds[0].request_id`、`target_identity` 等。
  - 断言 STM 段位于真实反馈段之后，说明没有用记忆摘要替代真实 Response。
- `tests/vln/test_visual_loop_inputs.py:1053`
  `test_stm_is_off_by_default_and_keeps_the_old_input_contract`
  - 未传 `memory` 时第二轮只有真实 Response 反馈，没有 STM 段。
- `tests/vln/test_visual_loop_inputs.py:1079`
  `test_invalid_visual_output_is_recorded_and_never_reaches_the_host`
  - 无效六字段输出被既有校验拒绝，Host 构建/发送均为 0；STM 记录 `not-submitted`。
- `tests/vln/test_visual_loop_inputs.py:1112`
  `test_stm_records_a_failed_response_without_calling_it_success`
  - 真实失败 Response 被保留，结果分类为 `execution-failed`，没有到达/停车事实。
- `tests/vln/test_visual_loop_inputs.py:1143`
  `test_stm_records_transport_uncertainty_and_stops_without_retry`
  - 传输异常记录为 `uncertain`，没有重试或伪造成成功。

记忆语义测试：

- `tests/vln/test_stm.py:124`：任务/意图/request/response 关联。
- `tests/vln/test_stm.py:152`：新观测冲突时旧事实变为 `stale`。
- `tests/vln/test_stm.py:174`：未提到的地标不会被推断为不存在。
- `tests/vln/test_stm.py:248`：失败执行不产生成功或到达事实。
- `tests/vln/test_stm.py:275`：`stub_completed` 不创建到达事实，上下文写 `physical_arrival: "unknown"`。
- `tests/vln/test_stm.py:290`：未提交/不确定轮次不是成功。
- `tests/vln/test_stm.py:324`：账本、事实、未解决问题和上下文长度均有上限。

## 4. 测试结果

| 命令 | 退出码 | 结果 |
|---|---|---|
| `PYTHONPATH=src python -m pytest tests/vln/test_stm.py tests/vln/test_visual_loop_inputs.py -q` | `0` | `45 passed` |
| `PYTHONPATH=src python -m pytest tests/vln -q -k "not existing_repository_image_summary and not the_four_repository_images_are_all_loadable"` | `0` | `745 passed, 2 deselected` |
| `PYTHONPATH=src python -m pytest tests/vln -q` | `1` | `745 passed, 2 failed` |
| `PYTHONPATH=src python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_nav_11c.py tests/integration/test_vln_loop_e2e.py -q` | `0` | `6 skipped` |

未运行项及原因：

- 全量 `tests/vln` 的 2 个失败是既有图片数量断言：
  - `tests/vln/test_image_input.py::test_existing_repository_image_summary`
  - `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`
  - 两者均断言 `images/*.png` 为 4 张，但当前工作区有 12 张；不是本次 STM 改动造成，未修改这些图片或测试。
- 集成测试 6 项跳过：`VLN_KERNEL_HOST_EXE` 未设置，且未重建/启动 Host；未执行真实模型或网络请求。

## 5. 边界说明

- `parking.move` 仍是 Stub 仿真：`stub_completed` 只表示仿真执行完成，STM 不生成 `arrived` / `parked` 事实，并在上下文固定写 `physical_arrival: "unknown"`。
- STM 是显式启用：`run_visual_parking_loop(..., memory=NavigationTaskMemory(...))`；`memory=None` 保持原行为。`src/vln/app.py` 的模拟默认循环未改动，因为它不产生 `VisualParkingExecution`。
- 视觉反馈轮仍复用同一 `image_path`（既有行为）；STM 记录历史，但不声称新图像已到达。
- 记忆为内存结构，有 `max_entries` / `max_facts` / `max_unresolved` / `max_context_chars` 限制，无持久化。
- 对 `NavigationExecutionError`（有 Response 但输出契约不可信）会记录真实 `request_id`/`Response` 并标为 `uncertain`；异常路径不重建视觉判断字段。
- 未修改 Kernel/Host/IPC，未改变授权规则或安全边界。

## 6. 工作区保护

实现前工作区已有 6 个 tracked 修改文件：

- `pyproject.toml`
- `src/vln/observation.py`
- `src/vln/pipeline.py`
- `src/vln/vlm/__init__.py`
- `src/vln/vlm/server_client.py`
- `tests/vln/test_server_client.py`

这些文件在实现后保持原有修改，未被本任务重置、覆盖或提交（`git diff --stat` 仍为原有 6 文件、399 insertions / 12 deletions）。

本任务新增/修改的内容：

- 新增 `src/vln/stm.py`
- 新增 `tests/vln/test_stm.py`
- 新增本报告 `docs/M1-VLN-STM-01-RESULT.md`
- 更新既有未跟踪文件 `src/vln/visual_loop.py`、`src/vln/vlm/image_path_client.py`、`tests/vln/test_visual_loop_inputs.py`

未执行 `git commit` / `push` / `reset` / `clean` / `checkout`；未修改独立兄弟仓库；未重建 Host。

## 7. 结论

`ACCEPTED_WITH_NOTES`

理由：STM 的轮次账本、任务/请求/Response 关联、冲突处理、失败/不确定/Stub 语义、长度限制和禁用兼容性均已实现并通过确定性离线测试；测试实际捕获了下一轮模型输入中的前一轮记忆，同时保留了真实 Response 反馈。备注：STM 目前显式接入视觉导航循环而非 `app.py` 的模拟默认循环；视觉轮仍复用同一图像；全量 `tests/vln` 的 2 个图片数量失败为工作区既有内容导致的非 STM 问题。
