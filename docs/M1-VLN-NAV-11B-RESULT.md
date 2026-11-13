# M1-VLN-NAV-11B-RESULT

Task: 验证并补齐多轮导航控制流在各种结果/异常下的继续、停止和报错语义，为
NAV-11C 真实 ZDTaichu 两轮闭环准备可靠基础。

**Final status: `IMPLEMENTED`**

## 1. 结论摘要

- 复核后**没有发现生产代码缺陷**。`run_parking_loop` 的默认 JSON 路径和
  `round_executor` 注入路径在正常、非法输出、执行失败、模型失败、反馈编码失败、
  异常传播与 `max_rounds` 边界上的行为均符合既有契约。
- 发现的缺口是**测试覆盖缺口**：NAV-11A 注入路径缺少对执行失败、后续轮非法输出、
  模型调用失败、请求构建失败、Host 响应契约错误、传输异常和 `max_rounds` 精确边界的
  直接断言。
- 因此 NAV-11B **只新增/扩展测试**，没有修改生产代码、NAV-09/NAV-10 契约、
  Agent-Kernel、`runtime_host/` 或真实模型适配器。
- 默认旧循环仍使用原有 `parse_model_output -> build_request -> HostClient` 路径；
  NAV-11A 注入路径继续使用 `execute_visual_decision`。两者均保持兼容。

## 2. 发现的实际缺口与原因

### 2.1 已有充分覆盖的行为

`tests/vln/test_pipeline.py` 和 `tests/integration/test_vln_loop_e2e.py` 已经直接覆盖：

- 旧循环两轮反馈：上一轮真实 `Response` 驱动下一轮输入；
- 旧循环执行失败：`EXECUTION_FAILED`，不再执行下一轮；
- 旧循环非法模型输出：`INVALID_OUTPUT`，Host 调用为 0；
- 旧循环 `max_rounds`：恰好执行 `max_rounds` 轮并返回 `MAX_ROUNDS`；
- 非正 `max_rounds` 拒绝；
- 真实 Host 的成功循环和失败循环。

### 2.2 需要补测的注入路径行为

NAV-11A 的 `run_visual_parking_loop` 走 `round_executor` 分支。以下行为此前没有
直接测试：

1. `accepted=False` 拒绝和 `submission_status=failed` 两种失败 Response；
2. 第一轮成功、第二轮非法视觉输出：应 `INVALID_OUTPUT`，不能调用第三轮模型；
3. 模型在反馈轮失败：不能产生第二次 Host 请求；
4. 请求构建失败：不能启动 Host；
5. 成功的 Host Response 但 output 违反 NAV-10 契约：`NavigationExecutionError`
   必须向上传播，不能被循环吞掉；
6. Host 传输异常：按既有 IPC 异常传播，不重试、不伪造 Response；
7. `max_rounds=1/2` 的精确边界：模型调用数、Host 执行数和逐轮 ID 都不越界；
8. 第一轮非法输出：除 Host 为 0 外，还应断言没有第二轮模型调用。

这些缺口通过新增测试补齐；源码无需修改。

## 3. 修改文件

| 文件 | 修改 |
|---|---|
| `tests/vln/test_visual_loop_inputs.py` | 扩展 10 个控制流测试用例（含参数化），覆盖上述缺口。 |
| `tests/integration/test_vln_nav_11a.py` | 新增 1 个“真实 kernel_host 拒绝 → `EXECUTION_FAILED` → 不再调用第二轮模型/Host”的集成测试。 |
| `docs/M1-VLN-NAV-11B-RESULT.md` | 本报告。 |

**NAV-11B 没有修改任何生产代码。** `src/vln/pipeline.py`、`visual_loop.py`、
`nav_execution.py`、`image_path_client.py` 的哈希与 NAV-11A 完成时一致
（见 §7）。

## 4. 测试命令与准确结果

证据目录：`/tmp/vln-m1-nav-11b-20261017T133813/`
（`04_tests.txt` 为完整输出与退出码，`05_final_state.txt` 为最终工作区状态）。

| 命令 | 结果 |
|---|---|
| `python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_pipeline.py tests/vln/test_observation.py tests/vln/test_nav_execution.py -q` | **110 passed**，exit 0 |
| `VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_loop_e2e.py tests/integration/test_vln_nav_10.py -q` | **8 passed, 2 skipped**，exit 0 |
| `python -m pyflakes tests/vln/test_visual_loop_inputs.py tests/integration/test_vln_nav_11a.py` | 无输出，exit 0 |
| `VLN_KERNEL_HOST_EXE=... python -m pytest -q` | **784 passed, 77 skipped**，exit 0 |

- `tests/vln/test_visual_loop_inputs.py` 现有 **24** 个用例（NAV-11A 原有 14 个 +
  NAV-11B 新增 10 个）。
- `tests/integration/test_vln_nav_11a.py` 现有 **2** 个用例（NAV-11A 成功路径 +
  NAV-11B 真实 Host 失败路径）。
- 2 个跳过项是 NAV-10 的真实模型门控测试；77 个全量跳过项包含各阶段真实模型门控。
- **没有启用任何 `VLN_ZDTAICHU_*` 真实模型测试，没有发起真实模型请求。**

## 5. 关键行为验证结果

| 行为 | 测试 | 结果 |
|---|---|---|
| 正常两轮，第二轮收到第一轮真实 Response | `test_the_existing_loop_carries_image_and_real_response_feedback`；真实 Host 版 `test_two_visual_rounds_use_real_kernel_and_real_feedback` | 通过 |
| 第一轮无虚构反馈，图像路径与指令正确 | `test_first_round_sends_only_the_image_and_current_instruction` | 通过 |
| 第一轮非法输出 | `test_a_refused_decision_stops_without_starting_a_host` | 通过；Host 0，模型 1 |
| 第二轮非法输出 | `test_an_invalid_second_decision_stops_without_a_third_model_call` | 通过；Host 1，模型 2，无第三轮 |
| 执行失败（`accepted=False` / `submission=failed`） | `test_execution_failure_stops_without_another_model_or_host_call[...]` | 通过；`EXECUTION_FAILED`，Host 1，模型 1 |
| 真实 Host 拒绝 | `test_a_real_host_failure_stops_the_visual_loop_without_a_second_round` | 通过；`capability-not-found`，Host 1，模型 1 |
| 模型调用失败（首轮 / 反馈轮） | `test_a_model_call_failure_propagates_without_any_host_call`；`test_a_model_failure_on_the_feedback_round_does_not_execute_again` | 通过；异常传播，无额外 Host |
| 请求构建失败 | `test_a_request_builder_failure_stops_before_the_host` | 通过；Host 0 |
| Host 成功但 output 违反 NAV-10 契约 | `test_a_post_host_response_contract_error_propagates_without_retry` | 通过；`NavigationExecutionError` 向上传播，无重试 |
| Host 传输异常 | `test_a_host_transport_error_propagates_without_retry_or_response` | 通过；`HostTerminatedError` 向上传播，无 Response |
| 反馈编码失败 | `test_feedback_encoding_failure_stops_before_a_second_host_call` | 通过；Host 1，模型后端 1，无第二轮执行 |
| `max_rounds` 精确边界 | `test_max_rounds_is_an_exact_cap_without_extra_calls[1/2]` | 通过；模型/Host 各恰好 max 次，ID 与轮次对应 |
| 每轮最多一次执行 | 上述执行次数断言 + 真实 Host 集成 | 通过 |
| 默认旧路径兼容 | 既有 `tests/vln/test_pipeline.py`、`tests/integration/test_vln_loop_e2e.py` | 全部通过 |

失败语义说明：

- 决策层 `AgentIntentError` 仍映射为 `INVALID_OUTPUT`；
- 非成功 Response 仍映射为 `EXECUTION_FAILED`，并保留真实 Response；
- `NavigationExecutionError`、请求构建异常、IPC 传输异常、模型异常按既有契约向上
  传播，**没有被循环吞掉或改写成成功**；
- 没有自动重试；每轮执行器最多被调用一次。

## 6. NAV-11A 默认/注入路径兼容性

- `run_parking_loop(..., round_executor=None)` 的默认分支保持原样：
  `parse_model_output -> request_builder -> HostClient`；原 `test_pipeline.py` 与
  `test_vln_loop_e2e.py` 全部通过。
- `run_visual_parking_loop` 继续使用 NAV-11A 的
  `VisualLoopModelClient` + `execute_visual_decision`；两轮成功和真实 Host 失败
  路径均通过。
- `run_visual_parking_intent`、NAV-09 三层、`AgentIntent v1`、IPC、HostClient、
  `parking.move` Stub 均未修改。
- 没有删除或弱化任何既有断言。

## 7. 工作区状态

基线（NAV-11B 开始时）与最终状态：

- 分支 `main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`，未提交、未推送。
- `Agent-Kernel/`、`runtime_host/`：`git status --short` 为空，未修改。
- Host 二进制未重建：
  `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`，
  SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`，
  mtime 仍为 2026-10-12 22:50:21。
- `git diff --stat` 中的 5 个 tracked 文件均为 NAV-11B 之前已存在/NAV-11A 已完成的
  修改，不是本任务新增：
  - `pyproject.toml`、`src/vln/vlm/__init__.py`、`src/vln/vlm/server_client.py`、
    `tests/vln/test_server_client.py`：更早阶段的既有修改；
  - `src/vln/pipeline.py`：NAV-11A 的 `round_executor` 钩子。
- 本任务的实际改动仅为两个现有未跟踪测试文件的扩展，以及本报告。
  工作区中其他未跟踪文件（包括 `docs/M1-VLN-NAV-11A-REVIEW_GLM53.md`）不是本任务
  产生，未修改、未删除。
- 未下载模型、未安装依赖、未发起真实模型请求、未重建 Host。

## 8. 未验证事项与限制

- 没有真实 ZDTaichu 多轮推理；所有模型/图像后端证据来自测试替身，真实模型两轮
  行为属于 NAV-11C。
- 真实 Host 集成测试覆盖成功两轮和第一轮失败；没有用真实 Host 覆盖后续轮
  反馈编码失败（该失败由离线测试覆盖）。
- 没有验证当前生产 `run_visual_parking_loop` 在每轮使用不同相机帧时的行为；
  NAV-11A 的契约是单一 `image_path`，更换帧来源属于后续工作。
- 没有真实定位/车辆运动；`SIMULATED_TEST_POSE` 仅是测试注入值，Stub 回显不代表
  车辆移动。
- 反馈编码状态由既有 `ResponseFeedbackEncoder` 保证；本任务未修改该编码器。

## 9. 进入 NAV-11C 的前置条件

1. 真实 ZDTaichu 服务可用（`127.0.0.1:8100`），并显式启用真实模型测试门控；
2. 使用 08A/09 已认证的原生 EXIT 图像与对应指令；
3. 明确真实模型两轮的候选场景（例如 EXIT/LEFT、EXIT/AHEAD）与可接受的失败/拒绝
   结果；
4. 保留每轮原始模型输出、NAV-09 解析/校验结果、AgentIntent、IPC request 和真实
   Host Response 的关联证据；
5. 继续使用真实 `kernel_host`，不重建二进制；若二进制来源无法证明，报告限制；
6. 不把单次 Stub 回显当作车辆运动或生产安全认证。

复现 NAV-11B 相关测试：

```bash
python -m pytest tests/vln/test_visual_loop_inputs.py -q
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest tests/integration/test_vln_nav_11a.py -q
```
