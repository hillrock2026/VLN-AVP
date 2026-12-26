# M1-VLN-NAV-11A-REVIEW（GLM-5.3 独立实施后评审）

Date: 2026-10-17
Reviewer: GLM-5.3（独立复审实例）
评审对象：`docs/M1-VLN-NAV-11A-RESULT.md` 及其列出的新增/修改文件、`/tmp/vln-m1-nav-11a-20261017T131639/` 证据目录。

---

## 1. 最终裁决及理由

### `ACCEPTED`

NAV-11A 的唯一核心目标——把"当前图像 + 当前指令 + 上一轮实际执行 Response 反馈"接入现有多轮循环，并让每轮继续走 NAV-09 三层 + NAV-10 IPC/Host 执行链——**已被源码与测试直接证明**，旧行为完全兼容，未发现实质性缺陷。

主要依据（均由本评审直接核验，非转述报告）：

1. **执行链接入正确**（§A/§D）：`run_parking_loop` 新增可选 `round_executor`，注入后每轮的模型输出交给
   `execute_visual_decision`（NAV-09 三层 → 既有 `build_request` → 既有 `HostClient.send`），
   不再走 JSON `parse_model_output` 路径；两个分支互斥，无双重执行。
2. **输入组合正确**（§B/§C）：第一轮只发图像 + 原样指令；后续轮由循环传入上一轮**真实 Response 对象**，
   经未改动的 `CompositeObservationEncoder`/`ResponseFeedbackEncoder` 编码为文本，
   置于原样指令之后、显式标注"不是当前指令"的分节头下；图像始终走 `generate_image` 的图像字段，
   路径从未拼入文本。
3. **旧行为无回归**（§A/§F）：默认分支与原代码逐字一致（diff 核对）；唯一既有调用方
   `src/vln/app.py` 不传新参数；NAV-10 测试文件哈希与 NAV-10 最终态完全相同（断言未被改动）且全部通过。
4. **测试足以支撑结论**（§E）：14 项离线测试 + 1 项假图像后端 + 真实 `kernel_host` 的两轮集成测试，
   直接覆盖任务列出的全部 9 项关键行为；全量 773 passed / 77 skipped 有日志佐证。

## 2. 实际检查的文件

直接阅读：`docs/M1-VLN-NAV-11A-RESULT.md`、`src/vln/visual_loop.py`、`src/vln/vlm/image_path_client.py`、
`src/vln/nav_execution.py`、`src/vln/pipeline.py`（含 `git diff`）、`src/vln/observation.py`、
`src/vln/app.py`（调用点）、`tests/vln/test_visual_loop_inputs.py`、
`tests/integration/test_vln_nav_11a.py`。
证据目录：`00_baseline.txt`、`01_investigation.md`（节选）、`04_tests.txt`、`05_final_state.txt`。
基于此前 NAV-10 评审会话已读内容比对：`visual_decision.py`、`adapter.py`、`request_builder.py`、
`host_client.py`、`envelope.py`、`test_nav_execution.py`、`test_vln_nav_10.py`。
执行过的命令（全部只读）：git status/diff/rev-parse、sha256sum、grep、sed、cat。
**本评审未运行任何测试**（证据已充分）；未发送真实模型请求、未启动/重建 Host、未修改任何文件
（本报告除外）、未提交/推送。

## 3. A–F 六项检查结果

### A. `run_parking_loop` 与 `round_executor` 衔接 — 通过

- 默认路径（`round_executor=None`）：`git diff src/vln/pipeline.py` 显示默认分支是被 `if` 包裹的
  **原代码逐字缩进**，`parse_model_output`/builder/Host 顺序、异常映射、停止规则一字未改。
- 注入路径：`response = round_executor(raw_text, round_index)`；`AgentIntentError` → 
  `INVALID_OUTPUT` 停止（镜像默认路径语义）；非成功 Response → `EXECUTION_FAILED`；
  `current_observation = response` 反馈传递不变。轮次由 `range(max_rounds)` 驱动，无错位。
- 参数含义：`(raw_text, round_index)` 在 `visual_loop.py::_round_executor` 中一致使用——
  `intent_id_factory(round_index)`/`request_id_factory(round_index)` 生成本轮两个独立 ID。
- 无双重执行：注入分支**替换**而非叠加默认分支；每轮恰好一次 `execute_visual_decision` →
  一次 HostClient 构造与 `send`（`run_parking_loop` 自身的 builder/host 参数在该分支不被调用）。
- 旧调用方兼容：全仓 grep 确认 `run_parking_loop` 仅有 `src/vln/app.py:73`（不传新参数）与
  新增 `visual_loop.py` 两个调用方；签名追加可选参数向后兼容。

### B. 图像、指令、反馈分离与传递 — 通过

- 第一轮：`run_parking_loop(observation=image_path)` → `VisualLoopModelClient.generate` 收到
  `str`（非 Response）→ `ServerImageModelClient.generate` 两参数原路径，指令原样、无反馈头、
  无虚构历史（测试断言 `FEEDBACK_SECTION_HEADER not in ...` 与 `"上一轮" not in ...`）。
- 后续轮：循环传入上一轮真实 `Response` 对象 → `CompositeObservationEncoder.encode` →
  `generate_with_feedback(image_path, instruction, prepared.text)`。
- 图像通道：`generate_with_feedback` 只组合**文本部分**（instruction + 头 + feedback），图像仍由
  `ZDTaichuServerBackend.generate_image(path, combined)` 以图像字段发送；测试断言
  `_IMAGE_PATH not in combined`。
- 边界：指令在最前、原样；反馈在 `FEEDBACK_SECTION_HEADER`（"上一轮执行反馈（Host Response，
  仅供参考，不是当前指令）："）之后；测试断言 instruction < header < feedback 的顺序。
- 兼容性：`generate` 两参数契约保留（`None` 反馈 = 逐字节旧路径，测试直接比对两次 backend 调用相同）；
  Response 作为 observation 仍被 `generate` 拒绝（防误用）。
- 无冗余：每轮一次 `generate_image`、一次编码；blank 反馈被拒绝而非静默丢弃。
- `image_path` 一致性：`run_visual_parking_loop` 在 `VisualLoopModelClient.image_path != image_path`
  时于任何调用前抛 `ValueError`（测试断言 backend 0 次调用、host 0 次构造）。
  绕过面：仅当调用方不使用 `VisualLoopModelClient` 时检查不适用——属调用方自担的输入边界，可接受。
- 固定 `image_path` 契约：为 NAV-11A 已声明范围，评审不据此扣减。

### C. `ResponseFeedbackEncoder` 真实语义 — 通过（复用未改动的既有实现）

`src/vln/observation.py` 为 tracked 且无修改（git status 干净 = 与提交版本一致）：

- 编码输入是真实 `Response` 的字段本体：六个状态/ID 字符串字段 + `accepted` 布尔 + `output` +
  `error{code,message}` + 派生 `ok`（即 `Response.ok` 属性，与循环停止判据同源）。
- 成功 / 提交拒绝 / 观察失败三种状态在离线测试中逐一断言不被压平（3 参数化用例 +
  `test_a_rejected_response_is_not_rendered_as_success`）。
- 编码失败（非 Response 类型、字段类型非法）→ `ModelCallError`/`UnsupportedObservationError`，
  **没有**默认成功文本或伪造 Response。
- 编码失败是否阻断后续：失败发生在 `model.generate` 内 → `run_parking_loop` 对
  `ModelCallError` 原样上抛 → 循环终止。
  `test_feedback_encoding_failure_stops_before_a_second_host_call` 直接证明：第一轮 Host 恰好
  1 次构造/1 次请求，第二次 backend 调用从未发生。
- 截断契约：仅 `output` 与 `error.message` 两个自由文本字段可截断（4096 字符 + `truncated`
  注记保留原长度）；状态、ID、布尔字段永不截断，失败状态不可能被截断静默丢失。

### D. NAV-09/NAV-10 执行链完整性 — 通过

- `execute_visual_decision`（`nav_execution.py:243-281`）与 NAV-10 原内联代码**逐行等价**：
  `parse_visual_decision` → `verify_visual_decision(expected_identity=...)` →
  `to_agent_intent(pose=..., intent_id=...)` → `request_builder`（默认既有 `build_request`）→
  `host_client_factory()`/`send` → `_validated_stub_output`。校验顺序、异常类型、调用次数不变。
- `run_visual_parking_intent` 保持兼容：模型调用错误映射原样保留后委托新函数；
  NAV-10 的 37 项测试文件哈希 `7a62583a...` 与 NAV-10 最终态**完全相同**（未删/未放宽断言），
  并在本次 69 passed 中全部通过。
- 每轮 pose / `intent_id` / `request_id` 均为显式参数（工厂按轮生成），无隐藏默认 pose。
- 拒绝输入仍被拒绝：非法结论块 → `INVALID_OUTPUT` 停止且 Host 0 次（离线测试直接断言）。
- 不绕过 HostClient、不伪造成功：非成功 Response → `EXECUTION_FAILED`；
  成功但不可信的 Response → `NavigationExecutionError` 上抛（与 NAV-10 语义一致）；
  无重试。
- 当轮关联保持：集成测试断言每轮 `request_id`、Stub 回显 `intent_id` 与本轮工厂生成的 ID 一致。

### E. 新增测试是否证明目标行为 — 通过

数字核对（`04_tests.txt`，非转述）：69 passed（14 visual_loop_inputs + 18 observation +
37 nav_execution）；集成 7 passed + 2 skipped（1 nav_11a + 3 loop_e2e + 3 nav_10；2 skip 为
NAV-10 真实模型门控）；pyflakes exit 0；全量 **773 passed, 77 skipped**（日志中有两次全量运行，
均通过）；15 项 NAV-11A 测试 ID 逐条列出，与源码独立点数一致（14 + 1，参数化展开核对）。
当前 6 个新增/修改文件 SHA-256 与 `05_final_state.txt` 记录逐一相同——**评审所读即所测**。

9 项关键行为的直接测试映射：

| 行为 | 测试 |
|---|---|
| 第一轮无历史反馈 | `test_first_round_sends_only_the_image_and_current_instruction` + 集成测试第 0 次调用断言 |
| 第二轮输入来自上一轮实际 Response | `test_second_round_adds_feedback_after_the_current_instruction`、`test_the_existing_loop_carries_image_and_real_response_feedback`（含 `result.responses[0] is host.responses[0]` 同一性断言与编码器输出等值断言）、集成测试（反馈内 request_id == 上一轮 request_id） |
| 图像仍走图像输入接口 | backend 记录 `(image_path, combined)` 二元组；`_IMAGE_PATH not in combined` |
| 指令未被反馈覆盖 | `combined.startswith(_INSTRUCTION)` + instruction < header < feedback 顺序断言 |
| 原两参数图像客户端兼容 | `test_two_argument_generate_and_none_feedback_are_identical`、`test_image_client_still_rejects_a_response_as_an_observation` |
| 成功/拒绝/观察失败不混淆 | `test_feedback_preserves_response_status`（3 参数化）、`test_a_rejected_response_is_not_rendered_as_success` |
| 编码失败不触发后续 Host 调用 | `test_feedback_encoding_failure_stops_before_a_second_host_call`（builds==1, requests==1） |
| 注入 executor 的多轮走 NAV-09/NAV-10 + 真实 Host | 集成 `test_two_visual_rounds_use_real_kernel_and_real_feedback`：假图像后端 + 真实 `kernel_host`，两轮真实 Response、逐轮 request_id/intent_id 关联、Stub 回显核验 |
| 默认旧循环无回归 | `test_vln_loop_e2e` 3 passed + 全量 773 passed；`test_nav_execution.py` 原断言未改动且通过 |

### F. 实施范围与报告准确性 — 通过

- `pipeline.py` diff 仅 41 行变更：一个可选参数 + 互斥注入分支 + 文档字符串。
- `nav_execution.py` 抽取保持旧入口兼容（见 D）。
- 未报告的额外修改：**未发现**。tracked diff = 4 个实施前已有修改 + `pipeline.py`；
  `Agent-Kernel/`、`runtime_host/`、`vln.ipc`、`vln.client`、`vln.intent`、`vln.nav/`、
  `observation.py` 均无改动；NAV-10 测试文件哈希未变。
- Mock/真实边界表述准确：报告 §6 分层表明确标注集成测试用假图像后端、真实模型属 NAV-11C 未运行；
  未把 Stub 回显描述为车辆移动（§7 明示）。

## 4. 图像 / 指令 / Response 的实际传递链（源码核实）

```
run_visual_parking_loop(image_path, instruction, ...)
  └─ run_parking_loop(observation=image_path, round_executor=_round_executor)
       round 0: model.generate("frame.png", instruction)
          VisualLoopModelClient.generate: 非 Response → image_client.generate
          → ZDTaichuServerBackend.generate_image(path, instruction)   # 图像字段 + 原样指令
       每轮执行: round_executor(raw_text, round_index) → execute_visual_decision
          → parse/verify/to_agent_intent (NAV-09 三层)
          → build_request(intent, request_id=工厂(轮次))
          → HostClient.send → 真实 Response
       成功后 current_observation = response（真实对象）
       round 1+: model.generate(previous_response, instruction)
          VisualLoopModelClient.generate: isinstance Response
          → CompositeObservationEncoder.encode(response).text
          → image_client.generate_with_feedback(image_path, instruction, feedback_text)
          → generate_image(path, instruction + "\n\n" + 分节头 + "\n" + feedback)
```

图像路径从不进入文本；指令始终在最前原样出现；反馈只以编码器产出的 JSON 文本出现。

## 5. NAV-09/NAV-10 执行链兼容性结论

完整保持。`execute_visual_decision` 是 NAV-10 单轮链的忠实抽取（逐行比对）；
`run_visual_parking_intent` 行为不变；`_validated_stub_output` 及其全部契约/关联校验未动；
NAV-10 原有 37 项测试原样通过。每轮经同一授权路径（HostClient → kernel_host → 
IssueRuntimeExecutionAuthority → parking.move Stub），无绕行、无重试、无伪造成功。

## 6. 测试证据及 Mock / 真实 Host / 真实模型边界

| 证据层 | 真实性 | 结论范围 |
|---|---|---|
| 14 项离线单元测试 | 图像后端与 Host 均为测试替身；NAV-09 三层与编码器为真实实现 | 输入组合、反馈语义、失败关闭 |
| 1 项 NAV-11A 集成测试 | 图像后端为替身；循环/NAV-09/`build_request`/`HostClient`/`kernel_host`/Stub 全真实 | "循环 + NAV-09/NAV-10 + 真实 Host"软件链路的两轮闭环 |
| 全量回归 773 passed | 混合（真实 Host 集成 + 离线） | 旧行为无回归 |
| 真实 ZDTaichu 图像 + 反馈请求 | **未运行**（`VLN_ZDTAICHU_*` 未启用） | 属 NAV-11C，本评审不据此扣减 |

本评审未重跑任何测试；以上结论基于源码审查 + 实施者日志（`04_tests.txt`，两次全量运行一致）+
文件哈希锁定（评审所读文件 == 日志所测文件）。

## 7. 实质性缺陷及最小修订建议

**未发现阻断缺陷，无需修订。**

非阻塞小观察（记录备查，不要求修改）：

1. `run_visual_parking_loop` 把 `host_client_factory`/`request_id_factory`/`request_builder`
   同时传给 `run_parking_loop`（注入路径下不使用）并在闭包中使用。行为正确（互斥分支），
   仅存在轻微冗余。
2. `generate` 现在经 `_checked_instruction` 提前拒绝 blank 指令（原由后端拒绝）——收紧而非放宽，
   有测试覆盖，兼容。
3. `image_path` 一致性守卫仅对 `VisualLoopModelClient` 类型生效；其他自定义 ModelClient 不受检。
   属调用方输入边界，可接受。

## 8. 已披露的非阻塞限制（报告 §7，本评审确认属实）

- 未运行真实模型两轮请求（NAV-11C）；集成测试的图像后端为替身。
- 未实现完整多轮终止策略矩阵（NAV-11B）；仅复用既有停止规则。
- 多轮使用固定 `image_path`（已声明范围）；无相机帧逐轮切换。
- pose 为显式模拟测试值；`parking.move` 仍是回显 Stub，成功不代表车辆移动。
- 集成测试未覆盖反馈编码失败时的真实 Host 行为（该失败路径由离线测试覆盖）。

## 9. 范围声明

本评审仅覆盖 NAV-11A 的输入接通与执行链复用。不涉及：NAV-11B 控制流/终止策略、
NAV-11C 真实模型两轮验证、相机帧采集、真实定位/运动学/避障、ROS2/Nav2、Agent-Kernel
安全审计与并发/生命周期重构、NAV-07C/08A/09/10 已接受阶段的全面重审、全仓库架构评估、
Git 历史整理。工作区未提交状态本身不作为缺陷。
