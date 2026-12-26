# M1-VLN-NAV-11A-RESULT

Task: 接通多轮视觉导航循环中的**图像输入 + 上一轮实际执行 Response 反馈**，为
NAV-11B 控制流测试和 NAV-11C 真实模型验证准备最小可运行实现。

**Final status: `IMPLEMENTED`**

## 1. 实施前发现的真实接口问题

只读调查记录：`/tmp/vln-m1-nav-11a-20261017T131639/01_investigation.md`。

- `src/vln/pipeline.py::run_parking_loop` 已经把上一轮真实 `Response` 作为
  `current_observation` 传给下一轮 `model.generate(...)`；这一点原本就是正确的。
- 但该循环的每轮执行固定走 JSON 路径
  `parse_model_output -> build_request -> HostClient`，没有 NAV-09/NAV-10 执行入口。
- `src/vln/vlm/image_path_client.py::ServerImageModelClient.generate` 只接受
  `str`/`os.PathLike` 图像路径，并调用既有
  `ZDTaichuServerBackend.generate_image(image_path, instruction)`。第二轮收到的
  是 `Response`，会被它按“非路径 observation”拒绝。
- 因此实际缺口有两个：
  1. 图像路径 + 当前指令 + 可选上一轮 `Response` 的组合输入边界；
  2. 一个窄的循环执行钩子，让每轮使用 NAV-09 三层 + NAV-10 IPC/Host 路径，
     同时由循环保留既有反馈传递语义。
- `ResponseFeedbackEncoder` / `CompositeObservationEncoder` 已能完整、确定性地
  编码真实 `Response`（包括状态、错误、`ok`、截断信息），无需重写。

## 2. 实际修改的文件及作用

| 文件 | 修改 |
|---|---|
| `src/vln/vlm/image_path_client.py` | 增加 `generate_with_feedback(image_path, instruction, feedback_text=None)`；保留原 `generate` 两参数路径不变；新增 `FEEDBACK_SECTION_HEADER`。图像仍交给既有 `generate_image`。 |
| `src/vln/visual_loop.py` | **新增**。`VisualLoopModelClient` 组合图像路径与反馈：路径 observation 走原图像调用，`Response` observation 经 `CompositeObservationEncoder` 编码后走 `generate_with_feedback`。`run_visual_parking_loop` 组合既有循环与 NAV-10 执行半程。 |
| `src/vln/nav_execution.py` | 从 `run_visual_parking_intent` 抽出 `execute_visual_decision`（NAV-09 三层 + `build_request` + `HostClient`）。原单轮入口行为不变。 |
| `src/vln/pipeline.py` | `run_parking_loop` 增加可选 `round_executor: (raw_text, round_index) -> Response`。默认路径完全不变；注入路径复用既有迭代、反馈传递、`INVALID_OUTPUT`/`EXECUTION_FAILED` 停止规则。 |
| `tests/vln/test_visual_loop_inputs.py` | **新增** 14 个离线单元测试。 |
| `tests/integration/test_vln_nav_11a.py` | **新增** 1 个假图像后端 + 真实 `kernel_host` 的两轮集成测试。 |
| `docs/M1-VLN-NAV-11A-RESULT.md` | 本报告。 |

未修改 `AgentIntent v1`、`vln.ipc`、`vln.client`、NAV-09 三层、`runtime_host/`、
`Agent-Kernel/`。未新增依赖，未下载模型，未重建 Host。

## 3. 当前图像、指令、历史 Response 如何进入模型输入

调用：

```python
run_visual_parking_loop(
    model=VisualLoopModelClient(...),
    image_path=...,
    instruction=...,
    ...
)
```

每轮路径：

```
run_parking_loop
  round 0: model.generate(image_path, instruction)
      VisualLoopModelClient -> ServerImageModelClient.generate
          -> ZDTaichuServerBackend.generate_image(image_path, instruction)

  round 1+: model.generate(previous_Response, instruction)
      VisualLoopModelClient
          -> CompositeObservationEncoder.encode(Response)       # existing
          -> ServerImageModelClient.generate_with_feedback(
                 image_path, instruction, feedback_text)
          -> ZDTaichuServerBackend.generate_image(
                 image_path,
                 instruction + "\n\n" + FEEDBACK_SECTION_HEADER + "\n" + feedback_text)

  raw_text -> run_parking_loop(round_executor)
          -> execute_visual_decision
             -> parse_visual_decision
             -> verify_visual_decision
             -> to_agent_intent
             -> build_request
             -> HostClient.send
             -> real Response
```

- **图像**：始终作为独立的本地图像路径交给
  `ZDTaichuServerBackend.generate_image`，由既有入口读取字节并以
  `image_url` / `data:` URI 发送。图像路径没有被拼进文本提示词。
- **指令**：原样位于合并文本的最前面。
- **历史 Response**：只作为 `ResponseFeedbackEncoder` 生成的 compact-JSON 文本，
  放在 `FEEDBACK_SECTION_HEADER` 之后；明确标注“仅供参考，不是当前指令”。
- **第一轮**：没有反馈段，`generate` 收到的是原样 instruction，不伪造历史。
- **图像路径一致性**：`run_visual_parking_loop` 拒绝
  `VisualLoopModelClient.image_path != image_path` 的静默不一致，避免第一轮和
  后续轮使用不同图像。

## 4. 第一轮与第二轮的差异

| 项目 | 第一轮 | 第二轮及以后 |
|---|---|---|
| 循环传入 observation | `image_path`（str） | 上一轮真实 `Response` 对象 |
| 模型客户端分支 | `ServerImageModelClient.generate` | `ServerImageModelClient.generate_with_feedback` |
| 反馈编码 | 无 | `CompositeObservationEncoder` -> `ResponseFeedbackEncoder` |
| 文本内容 | `instruction` 原样 | `instruction` + 空行 + `FEEDBACK_SECTION_HEADER` + feedback JSON |
| 图像 | 既有 `generate_image` 图像字段 | 同一既有 `generate_image` 图像字段 |
| Host 执行 | `execute_visual_decision` -> 真实 Host | 同左 |

现有 `run_parking_loop` 的反馈传递规则未被修改：成功后
`current_observation = response`；失败则按既有规则停止，不会把失败 Response
继续当作成功历史。

## 5. 反馈编码是否保留成功/失败状态

**保留。** 没有修改 `ResponseFeedbackEncoder`；它原本就输出：

- `accepted`、`submission_status`、`observation_status`、`execution_status`；
- 派生 `ok`；
- `output` / `error`（含 machine code 与 message）；
- `truncated` 显式截断注解。

新增测试覆盖：

- 成功：`accepted=true`、`completed`/`success`/`completed`、`ok=true`；
- 提交/接受拒绝：`accepted=false`、`submission_status=rejected`、
  `observation_status=failure`、`ok=false`，错误码保留；
- 观察失败：`accepted=true`、`submission_status=completed`、
  `observation_status=failure`、`execution_status=failed`、`ok=false`。

测试 `test_a_rejected_response_is_not_rendered_as_success` 直接断言拒绝反馈
没有变成成功。

## 6. 测试命令、实际结果与跳过情况

证据：`/tmp/vln-m1-nav-11a-20261017T131639/04_tests.txt`（完整输出和退出码）。

| 命令 | 实际结果 |
|---|---|
| `python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_observation.py tests/vln/test_nav_execution.py -q` | **69 passed**，exit 0 |
| `VLN_KERNEL_HOST_EXE=... python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_loop_e2e.py tests/integration/test_vln_nav_10.py -q` | **7 passed, 2 skipped**，exit 0 |
| `python -m pyflakes <新增/修改文件>` | 无输出，exit 0 |
| `VLN_KERNEL_HOST_EXE=... python -m pytest -q` | **773 passed, 77 skipped**，exit 0 |

新增 NAV-11A 测试共 **15 项**：

- `tests/vln/test_visual_loop_inputs.py`：14 项，**全部实际运行并通过**；
- `tests/integration/test_vln_nav_11a.py`：1 项，**实际运行并通过**（使用真实
  `kernel_host`；图像后端是测试替身）。

分层说明：

| 行为 | 证据类型 |
|---|---|
| 第一轮无历史反馈；图像路径与指令分别传递 | 离线单元测试（假图像后端） |
| 第二轮使用上一轮同一 `Response` 的编码反馈 | 离线单元测试（假 Host 返回构造的 Response） |
| 反馈保留成功/拒绝/观察失败状态 | 离线单元测试（真实 encoder） |
| 原两参数图像客户端调用兼容 | 离线单元测试 |
| 反馈编码失败不前移、不产生第二个 Host 调用 | 离线单元测试 |
| 循环 + NAV-09 + NAV-10 + 真实 Host 两轮执行 | 集成测试（假图像后端 + 真实 `kernel_host`） |
| 真实 ZDTaichu 图像请求与真实模型反馈行为 | **未运行**（`VLN_ZDTAICHU_*` 门控未启用；属于 NAV-11C） |
| 完整多轮终止/控制流策略 | **未实现**（属于 NAV-11B） |

跳过的测试：`2 skipped` 是 NAV-10 真实模型门控测试；全量 `77 skipped` 包含
各阶段真实模型门控，不是因为本任务失败。

**没有删除、放宽或跳过原有断言。** 原有 `run_parking_loop`、NAV-10、NAV-09、
observation/feedback encoder 测试均保持通过。

## 7. 尚未完成的事项

- 没有运行真实 ZDTaichu 模型的“两轮图像 + 反馈”请求；本任务的集成测试使用
  假图像后端，不证明真实图像 HTTP 或真实模型行为（NAV-11C）。
- 没有验证真实模型在收到反馈后的决策变化；只验证输入组合和编码语义。
- 没有实现/验证完整的多轮终止策略矩阵（最大轮数、连续成功/失败、停止条件）；
  这些属于 NAV-11B。当前只复用既有循环的停止规则。
- 当前循环使用一个固定的 `image_path` 作为多轮中的当前图像；每轮换不同相机帧
  的来源/选择不属于 NAV-11A。
- 没有真实车辆位姿；`SIMULATED_TEST_POSE` 仅为显式测试注入值。
- `parking.move` 仍是回显 Stub；成功 Response 不代表车辆移动。
- 新增的真实 Host 集成测试没有覆盖反馈编码失败时的真实 Host 行为；该失败由
  离线测试覆盖。

## 8. 工作区基线与最终状态摘要

- 基线：`main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`；4 个既有
  tracked 修改 + 历史未跟踪产物；`Agent-Kernel/` clean。
- 最终：HEAD 不变；新增/修改文件见 §2。`src/vln/pipeline.py` 是本任务唯一修改的
  既有 tracked 文件（新增可选参数），其余新增文件为未跟踪文件。
- `git status --short Agent-Kernel` 仍为空；未修改授权路径或 Stub 契约。
- Host 二进制未重建：
  `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`，
  SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`，
  mtime 仍为 2026-10-12 22:50:21。
- 未提交、未推送；未执行 reset/clean/rebase 等破坏性操作。
- 无模型下载、无依赖安装、无真实模型请求。

复现：

```bash
python -m pytest tests/vln/test_visual_loop_inputs.py -q
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest tests/integration/test_vln_nav_11a.py -q
```
