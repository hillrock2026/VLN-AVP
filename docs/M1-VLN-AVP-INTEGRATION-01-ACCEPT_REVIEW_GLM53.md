# M1-VLN-AVP-INTEGRATION-01-ACCEPT — GLM-5.3 独立验收复审报告

- 复审对象：`M1-VLN-AVP-INTEGRATION-01-ACCEPT`（执行后验收）
- 被复审报告：`docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md`
- 复审者：GLM-5.3（独立复审会话）
- 复审时间：2026-10-15（只读复审；未运行测试、未启动 Host、未重新构建、未修改任何既有文件）
- 复审报告路径：`docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REVIEW_GLM53.md`（创建前已确认不存在，无文件冲突）

---

## 1. 最终裁决

**`ACCEPTED_WITH_NOTES`** —— 与原报告裁决一致。

核心 L3 验收目标（真实 Host 跨进程集成、`parking.move` 经正式 Runtime 执行路径执行、
实际执行结果经 IPC 返回 Python 侧、已声明范围内的失败关闭）均有**直接、可独立复核的证据**。
无 BLOCKER、无 MAJOR。存在 4 条 NOTE 级备注（见 §10），均不推翻核心结论。

---

## 2. 复审范围与证据可访问性

本会话**实际直接读取/执行**的材料：

| 类别 | 材料 | 状态 |
|---|---|---|
| 原验收报告 | `docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md`（全文 549 行） | ✅ 已读 |
| 原始日志（7/7） | `/tmp/vln-m1-integration-01-accept/` 下全部 7 个 `.log` | ✅ 已读，mtime 22:58–22:59，与声称执行窗口一致 |
| Host 二进制 | `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`（`sha256sum`、`stat`、`grep -a` 字节搜索、Python 字节级分析） | ✅ 已核 |
| 构建目录 | `m1-04b-build/CMakeCache.txt`、`CMakeFiles/kernel_host.dir/kernel_host.cpp.o`（mtime） | ✅ 已核 |
| Host 源码 | `runtime_host/kernel_host.cpp`（全文 638 行）、`runtime_host/stub_host.py`（前 80 行含 `SUPPORTED_CAPABILITIES`） | ✅ 已读 |
| Python 生产源码 | `src/vln/client/host_client.py`、`src/vln/client/request_builder.py`、`src/vln/pipeline.py`、`src/vln/observation.py`、`src/vln/ipc/envelope.py`（`parse_response_line`/`HostKind`/`ok` 区域）、`src/vln/intent/agent_intent.py` 与 `model_output.py`（关键行）、`src/vln/app.py`（`build_simulated_loop` 签名区） | ✅ 已读 |
| 测试源码 | `tests/integration/test_kernel_host.py`（全文 748 行）、`tests/integration/test_vln_loop_e2e.py`（全文 218 行）、`tests/vln/test_ipc_client.py`（125–270 行）、`tests/vln/test_pipeline.py`（引用行区域 + 测试名索引）、`tests/integration/test_stub_host.py`（测试名索引） | ✅ 已读 |
| Agent-Kernel（vendored，只读） | `runtime/include/runtime.h`（全文）、`runtime/src/runtime.cpp`（85–234 行）、`src/runtime_integration/runtime_public_api_adapter.cpp`（全文）、`include/agent_kernel/runtime_integration/runtime_execution_authority.hpp`（全文） | ✅ 已读 |
| Git 状态 | `git rev-parse HEAD`、`git branch --show-current`、`git status --short | wc -l`、8 个已跟踪修改文件的 `stat` mtime、`find . -newermt '2026-10-15 22:56:00'` | ✅ 已核 |

**能力受限声明**：按评审规则，本次未运行任何测试、未启动 Host、未重新构建。所有动态行为
结论基于原始日志 + 测试断言源码 + 二进制静态核验的组链，而非复现执行。原报告 §6.1 的手动
smoke 输出无独立日志文件（见 NOTE-2）。除该项外，报告所列证据全部实际取得。

---

## 3. 核心验收矩阵

| 项 | 内容 | 裁定 | 关键依据（详见后文对应节） |
|---|---|---|---|
| R1 | 真实 Host 身份与跨进程执行 | **VERIFIED** | strace `execve=0` + `/proc/<pid>/exe` + `HostClient` 源码 + skip 计数算术 |
| R2 | 正式 Agent-Kernel Runtime 执行路径 | **VERIFIED** | `kernel_host.cpp:503-580` + `runtime_public_api_adapter.cpp:178,226` + `runtime.cpp:99,221` + 测试断言 `execution_status` |
| R3 | `parking.move` Stub 实际执行与结果回传 | **VERIFIED** | crossproc 日志 + e2e 断言（精确字段集/回显/无 arrival 字段）+ `parse_response_line` |
| R4 | 失败关闭（本次声明范围） | **VERIFIED**（两项披露限制属实且不扩大） | §6 矩阵逐测试核对 |
| R5 | 反馈闭环证据边界 | **VERIFIED**（边界如实：真实 Host + Fake 模型） | `test_vln_loop_e2e.py:116-158` + `pipeline.py:214-236` |
| R6 | 测试计数与跳过情况 | **VERIFIED**（退出码除外，见 NOTE-3） | 7 个原始日志逐一比对 |
| R7 | 禁止重构与工作区保护 | **VERIFIED**（免重构佐证为间接证据，报告已如实降级） | SHA-256 重算一致、mtime、`find -newermt`、git 状态 |

无 `CONTRADICTED` 项。复审中发现并解决了一个表面矛盾（NOTE-1，`stub_completed`
在 `strings` 中不可见），经指令立即数分析确认为编译器内联所致，**不构成对报告结论的反驳**，
但报告 §4.3 的取证方法描述对个别常量不精确。

---

## 4. 真实 Host 身份与跨进程证据（R1）

### 4.1 逐项回答

1. **strace 是否含目标路径的成功 `execve`？** 是。
   `phaseD_strace_execve.log` 第 2 行：
   `2508494 execve("/home/gaosong/Agentic_Program/m1-04b-build/kernel_host", [...]) = 0`。
   同日志第 6 行 `2508478 +++ exited with 0 +++` 为 pytest 进程以退出码 0 结束——即该次
   单测运行（`test_e2e_python_intent_roundtrip_through_real_host`）在目标二进制于其进程树内
   被 `execve` 之后**通过**。

2. **测试是否通过 `HostClient` 启动该可执行文件？** 是。
   `tests/integration/test_kernel_host.py:50-69`：`_kernel_host_command()` 读取
   `VLN_KERNEL_HOST_EXE`，`client` fixture 以 `HostClient(command)` 构造并 `start()`；
   `:624-625` `_kernel_host_client()` 同源。`src/vln/client/host_client.py:90-99` 用
   `subprocess.Popen(..., stdin/stdout/stderr=PIPE)` 启动子进程，`:194-218` 以
   NDJSON（一行请求 → 一行响应）交换并经 `envelope.parse_response_line` 解析。

3. **`/proc/<pid>/exe` 是否足以关联子进程与 Host 路径？** 是。
   `phaseD_crossproc_proof.log`：`child exe (via /proc): /home/gaosong/Agentic_Program/m1-04b-build/kernel_host`，
   `is same process as python? False`，且响应体含 `host_kind: kernel` 与
   `status:"stub_completed"` 的 `parking.move` 输出，`close()` 后子进程退出。该证明与
   strace 相互独立（一个证明进程身份，一个证明 pytest 进程树内 execve）。

4. **被复审的具体测试是否确实使用真实 Host？** 是。env 未设置时
   `phaseC_fullsuite_env_unset.log` 显示 39 个 skip（原因均为
   `VLN_KERNEL_HOST_EXE is not set`）；env 设置时 `phaseD_test_kernel_host.log`
   49 passed、`phaseD_fullsuite_env_set.log` 353 passed 0 skipped。skip 位置归属经
   核对完全自洽：`SKIPPED [2] ...:53` 恰为两个不经 fixture、在函数内调用
   `_kernel_host_command()` 的测试（`:628`、`:685`）；`SKIPPED [15] ...:464` 为 S1–S8
   参数化 15 例。36+3=39、314+39=353，两种全量运行互洽。

5. **是否存在部分测试实际用 Fake/Stub Host 的可能？** 未发现。
   `runtime_host/stub_host.py:55` `SUPPORTED_CAPABILITIES = frozenset({"test.echo"})`——
   Stub Host 不注册 `parking.move`，无法产生其成功输出；且其 `host_kind="stub"`、
   `execution_status=None`（`stub_host.py` 模块文档 12–13 行），与测试断言
   `host_kind == HostKind.KERNEL`（`envelope.py:115` `KERNEL = "kernel"`）且
   `!= HostKind.STUB`（`test_kernel_host.py:91,119,251-252,331-332,554-555`）不相容。
   strace 显示 execve 的正是 env 指向的 ELF 二进制，而非 Python 脚本。

6. **能否证明 Host 处理了目标请求而非仅被启动？** 能（组链）：
   crossproc 日志中子进程返回了 `intent-proc-proof` 请求的 `parking.move` stub 输出；
   pytest 内 `execution_status=="completed"` 与 `output` 字段集断言（见 §5）只有在该
   子进程于 stdout 写回协议响应时才可能通过；`HostClient.send()` 逐一校验
   `request_id` 匹配（`host_client.py:166-175`），排除错配响应。strace 本身只追踪
   `execve`，不含读写内容——这是组链中由测试断言补上的一环。

### 4.2 R1 结论

**VERIFIED**。注意点：strace 仅覆盖一个代表性用例的进程树；其余 35 个真实 Host 用例
使用同一 fixture 路径，其真实执行由「env 设置运行 0 skip + 断言内容只可能由真实 Host 满足」
推断支撑。该推断在本证据集内可靠，但严格说 execve 证据是单用例级的。

---

## 5. Runtime 正式执行路径与结果回传证据（R2、R3）

### 5.1 源码层（已逐行核对，报告引用行号全部准确）

- `runtime_host/kernel_host.cpp:503-580` `ExecuteViaKernel()`：
  - `:505` 每请求创建一次性 `ak::runtime::Runtime`；
  - `:513-516` `RegisterCapability("parking.move", "vln.parking.stub", λ→RunParkingMoveStub)`；
  - `:520-521` `IssueRuntimeExecutionAuthority(*runtime)` 取得授权 Handle；
  - `:527-530` `authority.Port().Submit(invocation)` / `authority.Port().Observe(request_id)`；
  - `:534-539` `execution_status` 仅当 `runtime->GetInvocationResult(request_id)` 返回
    `ak::ExecutionResult` 时由 `MapExecutionStatus` 写入。
- `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp`：
  - `:83-88` `IssueRuntimeExecutionAuthority` 是唯一生产签发点，绑定真实
    `RuntimePublicApiAdapter`；`runtime_execution_authority.hpp:79-84` 以 friend 私有构造
    封闭了其他构造路径（"NO public constructor that accepts a port"）；
  - `:178` `Submit` 内部 `const ak::runtime::RuntimeResult result = runtime_.Run(*session);`
    ——授权端口的提交**确实进入 `Runtime::Run`**；
  - `:225-226` `Observe` 内部 `runtime_.GetInvocationResult(id)`。
- `Agent-Kernel/runtime/src/runtime.cpp`：
  - `:99` `invocationResults_.clear()`（每次 Run 开始清空）；
  - `:213-223` 仅在调度循环内经 `executor_.Execute(...)` 取得 `ExecutionResult` 后按
    `request_id` 写入 `invocationResults_`；
  - `:326-327` `GetInvocationResult` 只读该表。
  **因此 `execution_status` 非空 ⟺ 该 `request_id` 经过了 `Runtime::Run` 的真实执行。**
  这一举证判据在测试注释中亦有明示（`test_kernel_host.py:336-340`）。
- 失败分类：`kernel_host.cpp:487-501` `ClassifyFailure` 将
  `capability-not-found:`/`capability-invocation-failed:` 前缀映射为协议错误码，
  `adapter Submit:133-137`、`Observe:215-257` 的失败前缀与之对应。

**边界事实（源码自披露，非复审新发现缺陷）**：`kernel_host.cpp:23-30` 注释明示授权
Handle 是"intended integration path"而非类型级硬边界（`Runtime::Run` 公开可达、
adapter 构造函数 public）。本次 L3 验收以"实际经由授权路径"为准，源码事实如此。

### 5.2 运行层（测试实际执行了该路径）

- `test_parking_move_stub_executes_through_real_kernel`（`test_kernel_host.py:319-354`，
  phaseD 日志 PASSED）：断言 `execution_status == "completed"`（`:340`）——按 §5.1
  只可能来自 `Runtime::Run` 写入的 per-invocation 结果；另断言输出字段集恰为
  `{output_version, status, execution_mode, action, intent_id, target}`（`:347`）。
- `test_parking_move_stub_rejects_invalid_payload`（`:464-480`，15 例 PASSED）：断言
  `execution_status == "failed"`（`:474`）——失败也会写入 per-invocation 结果，同样
  只有 `Run` 执行过 invoker（invoker 抛异常）才可能产生。
- `test_e2e_python_intent_roundtrip_through_real_host`（`:527-578`，即 strace 用例）：
  断言 `intent_id != response.request_id`（`:571`，两套身份独立回环）、
  `output["target"] == 输入 target`（`:572`）、`status=="stub_completed"`、
  `execution_mode=="simulation"`（`:574-575`）、输出不含
  `arrived/pose/position/located/timestamp`（`:576-578`）。
- `test_mock_model_output_runs_through_real_host_pipeline`（`:628-664`）：经
  `run_parking_intent`（`pipeline.py:59-98`：model→parse→build_request→HostClient.send）
  全链路获得同一套真实 Kernel 结果。
- 回显值证据：反馈闭环测试中 `json.loads(feedback["output"])["target"]["x"] == 1.0`
  （`test_vln_loop_e2e.py:157`）——上一轮**真实响应**经
  `ResponseFeedbackEncoder`（`observation.py:105-198`，字段全部取自 Response 本体）
  编码后仍携带真实回显 target，非人工拼接。

### 5.3 「源码存在」与「动态执行」的区分

报告 §7.2（源码链路）与 §7.4（L3 断言）分开陈述；将二者组链后，
`execution_status` 断言构成动态证据。未发现报告把仅由静态分析支持的事实写成动态事实。
Stub 输出被各方（源码注释 `kernel_host.cpp:100-104`、测试 `:260-262`、报告 §7.3）
一致界定为**仿真完成，不代表真实车辆到达**。

### 5.4 R2/R3 结论

均 **VERIFIED**。完整链路
「Python 请求 → 真实 Host 子进程 → 授权端口 → `Runtime::Run` → Stub → IPC 响应 →
Python `Response`」每一环均有直接证据，无绕行 Runtime 直调 invoker 的证据，且
`execution_status` 机制使该绕行无法产生已观测到的响应形态。

---

## 6. 失败关闭证据矩阵（R4）

| 契约项 | 测试（核对本体验证） | Host 层级 | 是否实际执行（phaseD 日志） | 关键断言 | 状态 |
|---|---|---|---|---|---|
| 非法模型输出 → Host 构造/调用为 0 | `test_invalid_model_output_never_reaches_the_host`（`test_vln_loop_e2e.py:166-182`） | 真实 Host 装配 | ✅ PASSED | `factory.calls == 0`、`stop_reason==INVALID_OUTPUT`、`responses == ()` | ✅ L3 |
| 未注册 Capability 不报成功 | `test_unknown_capability_fails_without_fake_success`（`test_kernel_host.py:124-142`）；`test_unregistered_parking_capability_maps_to_not_found`（`:496-515`）；`test_pipeline_surfaces_a_real_host_failure_as_failure`（`:685-722`，经 `run_parking_intent`） | 真实 Host | ✅ 3 项 PASSED | `accepted==True` 但 `submission_status==FAILED`、`execution_status is None`、`ok is False`、`CAPABILITY_NOT_FOUND` | ✅ L3 |
| 非法 Stub Payload 不报成功 | `test_parking_move_stub_rejects_invalid_payload`（`:464-480`，S1–S8 共 15 参数）；`test_e2e_overflow_number_payload_cannot_produce_success`（`:725-747`） | 真实 Host | ✅ 16 项 PASSED | `execution_status=="failed"`、`output is None`、`ok is False`、`CAPABILITY_INVOCATION_FAILED` 且 ≠ `INVALID_FIELD` | ✅ L3 |
| 协议非法/空白 Payload 拒绝且不执行 | `test_malformed_json_is_rejected`（`:175`）、`test_unsupported_version_is_rejected`（`:185`）、`test_unknown_type_is_rejected`（`:196`）、`test_missing_field_is_rejected`（`:207`）、`test_oversize_line_is_rejected`（`:217`）、`test_blank_payload_is_rejected_not_executed`（`:145`）、`test_parking_move_blank_payload_is_rejected_at_envelope`（`:483-493`） | 真实 Host | ✅ 7 项 PASSED | `accepted is False`、`submission_status is None`、`execution_status is None`、对应错误码 | ✅ L3 |
| Host 启动失败/IPC 失败/响应异常不虚假成功 | `tests/vln/test_ipc_client.py`：`test_host_termination_raises`、`test_response_id_mismatch_raises`、`test_no_automatic_retry_after_uncertain_outcome`、`test_uncertain_outcome_does_not_restart_the_host`、`test_uncertain_outcome_is_reported_as_uncertain`、`test_invalid_response_envelope_rejected`、`test_non_json_stdout_is_protocol_violation`（本复审已读 125–270 行区域）；`test_pipeline.py:362 test_host_send_error_propagates_and_is_not_a_fake_success` | **Fake host 脚本（tmp_path 一次性脚本）** | ✅（含于全量 353 passed；测试源码断言已核对） | 各类 Transport/ProtocolViolation/UncertainOutcomeError 抛出、写盘恰一次 `x`、启动恰一次 `L`、无重试 | ✅ **L2**（与报告披露一致） |
| 停止原因语义 | `MODEL_STOP`/`INVALID_OUTPUT`/`EXECUTION_FAILED` 真实 Host 证据：`test_vln_loop_e2e.py:136,178,213`；L2：`test_pipeline.py:731,767,782,804,920,997`（区域已核对）；`MAX_ROUNDS` **仅 L2**：`test_pipeline.py:810-830`（`:823` 断言 `MAX_ROUNDS`、`stopped_by_model is False`） | 混合 | ✅ | 四值互斥（`pipeline.py:111-124`） | ✅（含披露限制） |

**对报告自身披露的两项限制的裁定**：

- **限制 R1（传输类失败关闭仅 L2）**：属实。这些测试用一次性 fake host 脚本制造
  终止/断管/坏信封，非真实 `kernel_host`。对**本次 L3 核心**（真实 Host 集成与
  Runtime 执行路径）无影响：核心失败关闭（非法输出 0 调用、未注册 Capability、
  非法 Stub Payload、协议非法）均有 L3 直接证据。维持 NOTE 级，不升级为阻断。
- **限制 R2（`MAX_ROUNDS` 仅 L2）**：属实。真实 Host E2E 无 `max_rounds` 用例
  （`test_vln_loop_e2e.py` 全文仅 3 个测试，无此项）。`MAX_ROUNDS` 是 Python 侧循环
  上限语义（`pipeline.py:204,238`），与 Host 边界正交，不推翻 L3 结论。维持 NOTE 级。

---

## 7. 反馈闭环证据边界（R5）

`test_vln_loop_e2e.py::test_app_entry_injects_composite_encoder_and_drives_two_real_rounds`
（`:116-158`，phaseD 日志 PASSED）核实：

- **两轮真实模型交互确实发生**：`len(result.responses) == 2`、`factory.calls == 2`
  （每轮一个真实 Host 进程，`_CountingHostFactory`，`:66-75`）。
- **每轮经真实 Host**：每条 response `host_kind == KERNEL`、`ok is True`、
  `output["status"]=="stub_completed"`、`execution_mode=="simulation"`（`:139-144`）。
- **上一轮真实 Response 被反馈编码器编码**：`second.text ==
  ResponseFeedbackEncoder().encode(result.responses[0]).text`（`:154`）；
  第二、三轮观测对象是 `PreparedObservation` 而非 `Response`（`:152-153`）。
- **下一轮输入确实使用该编码结果**：fake backend 的后续轮从
  `json.loads(json.loads(observation.text)["output"])["target"]["x"]` 读取上一轮真实回显值
  并 +1（`:95-98`），测试断言反馈内 `target.x == 1.0`（`:157`）——即驱动值来自真实
  Host 输出。第三轮观测等于第二轮响应的编码（`:158`）。
- **`MODEL_STOP` 来自真实循环停止逻辑**：`pipeline.py:214-215` 空输出判定先于解析；
  backend 在读到 `last_x >= done_x`（真实反馈驱动）后返回空文本触发停止（`:96-97`）。
- **模型后端为 Fake**：`_FeedbackDrivenBackend`/`_ConstantBackend`（`:78-108`），
  模块 docstring `:1-11` 明示「inference backend is a fake…NOT evidence of real
  ZDTaichu5.0-9B inference」。

**边界结论**：本测试证明的是**真实 Host + Fake 模型的多轮闭环**，不证明真实模型单轮
推理（L4）或真实模型多轮闭环（L5）。原报告 §10.1 对 L4/L5 标 `NOT_VERIFIED`，
边界划分正确，无越界声明。

---

## 8. 测试计数与原始日志核验（R6）

| 报告声称 | 日志实际 | 一致性 |
|---|---|---|
| Stub Host `10 passed` | `phaseC_stub_host.log`：`10 passed in 0.54s`，10 个测试名与 `test_stub_host.py` 中 10 个 `def test_` 一一对应 | ✅ |
| `test_kernel_host.py` `49 passed` | `phaseD_test_kernel_host.log`：`49 passed in 0.17s`，49 项列表 = 13 个纯 Python 拒绝参数（`test_python_agent_intent_rejects_illegal_payloads`，无需 env）+ 36 个真实 Host 用例 | ✅ |
| `test_vln_loop_e2e.py` `3 passed` | `phaseD_test_vln_loop_e2e.log`：`3 passed in 0.03s` | ✅ |
| 全量未设 env：`314 passed, 39 skipped` | `phaseC_fullsuite_env_unset.log`：末行 `314 passed, 39 skipped in 2.65s`；skip 明细求和 36+3=39，全部原因为 env 未设置 | ✅ |
| 全量设 env：`353 passed` | `phaseD_fullsuite_env_set.log`：`353 passed in 2.64s`，无 skip；314+39=353 互洽 | ✅ |

- **计数未跨运行相加**（两次全量运行为同一集合的两种条件，报告亦如此处理）。
- **退出码**：日志文件不含显式退出码记录（pytest 摘要行显示全通过，推断为 0，但
  `=0` 为报告自述）——见 NOTE-3。
- 日志 mtime（22:58/22:59）落在声称执行窗口 22:56–23:00 内；日志内 python/pytest 版本、
  rootdir、configfile 与环境一致。

---

## 9. 授权遵循与工作区保护核验（R7）

| 检查项 | 复审实测 | 与报告 |
|---|---|---|
| Host 二进制身份 | `sha256sum` = `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`；size 367160；mtime `2026-10-12 22:50:21`（早于会话 3 天） | ✅ 一致 |
| 构建来源 | `m1-04b-build/CMakeCache.txt`：`vln_avp_kernel_host_SOURCE_DIR=/home/gaosong/Agentic_Program/VLN-AVP/runtime_host`、`agent-kernel_SOURCE_DIR=.../VLN-AVP/Agent-Kernel` | ✅ 一致（本仓库源码 + 仓库外构建目录） |
| 免重构佐证 | `kernel_host.cpp.o` mtime `22:50:21.022` > 源文件 `22:49:04.096`；`find runtime_host Agent-Kernel -newer <.o>`（限 .cpp/.hpp/.h/CMakeLists.txt）结果为空 | ✅ 属实（间接证据，报告已如此定性） |
| 旧构建对照 | `m1-02a-build/kernel_host` 存在，`cmp` DIFFERENT；其中 `parking.move`/`stub_completed` 出现 0 次 | ✅ 属实 |
| 二进制含本源码特有符号/常量 | `IssueRuntimeExecutionAuthority` 1 次、`GetInvocationResult`（含 `.cold`）符号在；S1–S8 全部校验文本在；`vln.parking.stub`、`simulation`、`output_version` 在。**但 `stub_completed`/`test.echo`/`[kernel-echo]:`/`vln.test.host` 无连续字节**——经字节级反查确认为 GCC 将短字符串常量拆为 `movabs`/`mov imm` 指令立即数（例：偏移 55227 处 `48 B9 "stub_com"` + `mov [rax+0x18],"plet"` + `mov edx,"ed\0\0"` 拼出 `stub_completed`；偏移处 `48 B8 "test.ech"` 同理）。**常量确实存在于二进制，但 `strings` 不可见** | ⚠️ 实质成立、方法表述不精确（NOTE-1） |
| Git 基线 | HEAD `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`、分支 `main`、`git status --short` 57 条（= 报告初始 56 + 本报告前新增的验收报告 1 条） | ✅ 一致 |
| 8 个已跟踪修改文件未触碰 | mtime 全部为 10-12/10-13/10-14（如 `runtime_host/kernel_host.cpp` 10-12 22:49、`tests/integration/test_kernel_host.py` 10-14 09:31），无 10-15 | ✅ 属实 |
| 仓库内本会话外无新增/修改 | `find . -newermt '2026-10-15 22:56:00' -type f -not -path './.git/*'` 仅 `./docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md` | ✅ 属实（含 `Agent-Kernel/`、`__pycache__/` 均无晚于会话开始者） |
| 无重构/无依赖安装/无模型下载 | 无从复现历史，但：二进制与 `.o` mtime 均为 10-12、构建目录无新产物、仓库无 10-15 变更、`/tmp` 仅证据日志——与「未构建」相容，无反证 | ✅（间接） |

本复审未执行任何写操作（除新建本报告）、未启动/构建 Host、未运行测试、未动 `Agent-Kernel/`。

---

## 10. 阻断项、重要问题、一般备注

**BLOCKER：无。MAJOR：无。**

**NOTE-1（取证方法表述不精确，不影响结论）**：报告 §4.3 称
「`strings`/符号表显示二进制包含……常量：`parking.move`、`vln.parking.stub`、
`stub_completed`、`simulation`」。实测前两者与 `simulation` 可由 `strings` 检出，但
`stub_completed`、`test.echo`、`[kernel-echo]:`、`vln.test.host` 因被编译器拆为指令
立即数，`strings`（乃至任意连续字节搜索）均不可见。本复审通过字节级立即数分析独立确认
这些常量确实存在于二进制中，故仅为报告对取证手段的表述精度问题，不构成
`CONTRADICTED`，也不影响「二进制由当前 `kernel_host.cpp` 构建而成」的判断。

**NOTE-2（无独立日志的引用）**：报告 §6.1 的手动 smoke 输出为报告内引文，
`/tmp` 证据目录中无对应日志文件。其响应形态与 `phaseD_crossproc_proof.log`（同一二进制、
同构请求、同字段响应）相互印证，故核心结论不依赖该引文。

**NOTE-3（退出码为报告自述）**：7 个日志均以 pytest 摘要行结束，未记录进程退出码。
「退出码 0」与摘要（无 failed/error）相容，但属报告陈述而非日志直接内容。

**NOTE-4（strace 覆盖面）**：strace 证据针对单个代表性用例；其余真实 Host 用例使用
同一 env→fixture→`HostClient` 机制，由 0-skip 运行与断言内容补链（§4.1 第 4/6 项）。
如需逐一坐实可对全文件 strace，但本证据集内已足够支撑 R1。

报告自身披露的限制 R1（传输失败关闭仅 L2）、R2（`MAX_ROUNDS` 仅 L2）、R3（Stub Host
不执行 `parking.move`）、R4（免重构一致性为间接佐证）经核对**全部属实**，且均被恰当地
限定为不推翻 L3 核心结论，未被静默扩大为项目级阻断项。

---

## 11. 最终裁决理由

1. **核心问题有直接证据链**：`parking.move` 请求由 Python `HostClient` 经
   `subprocess.Popen` 跨进程送达真实 `m1-04b-build/kernel_host`（strace `execve=0` +
   `/proc/<pid>/exe` + skip 计数算术），经授权端口 `Submit`→`Runtime::Run`（adapter
   `:178`）真实执行 Stub（`runtime.cpp:221` 写入 per-invocation 结果是
   `execution_status` 非空的唯一来源，成功 `"completed"`/失败 `"failed"` 两态均有
   L3 断言），结果经 stdout NDJSON 回到 Python `Response`（`parse_response_line`），
   并作为真实反馈进入下一轮（E2E 反馈断言）。全链无缺口。
2. **失败关闭在声明范围内成立**：非法输出 0 调用、未注册 Capability、非法 Stub
   Payload（15 例）、协议非法/空白（7 项）均有真实 Host 直接证据；传输类失败关闭与
   `MAX_ROUNDS` 如实标注为 L2 并说明理由，界定恰当。
3. **无虚假成功路径**：Stub 仿真完成与真实车辆到达在各层（源码注释、断言、报告措辞）
   保持区分；输出契约精确字段集与「无 arrival 字段」均有断言。
4. **授权与工作区保护有可核证据**：SHA-256 重算一致、二进制/构建产物 mtime 早于会话、
   仓库唯一新增为验收报告、8 个既有修改未被触碰、无重构迹象。
5. **不构成无条件 `ACCEPTED` 的原因**：NOTE-1 的取证表述精度、NOTE-2/3 的引文/退出码
   属性、以及报告已披露的 L2-only 限制——均为备注级，不构成实质缺口。

同时排除其余裁决：非 `REJECTED`（未发现任何契约违背的直接证据）；非 `BLOCKED`
（全部关键材料可访问）；非 `NOT_VERIFIED`（核心目标证据充分）。L4/L5 不属本次范围，
不参与裁定。

---

## 12. 对本任务的最小后续动作

本次验收**通过**，无必须的补证。以下为可选的最小修正（均属文档级，且需另行授权方可执行，
本次复审未做任何修改）：

1. 将报告 §4.3 中「`strings` 显示……`stub_completed`」的表述修正/加注：该常量以编译器
   指令立即数形式存在，`strings` 不可见（本复审已提供字节级定位，偏移 55227 附近）。
2. 如后续执行者希望消除 NOTE-3：在证据日志中一并记录命令退出码（如 `; echo EXIT=$?`）。

---

*复审结束。本报告所有判断均基于本会话实际读取的文件与实际执行的只读命令；未运行测试、
未启动或重建 Host、未修改任何既有文件（本报告为新建文件，创建前已确认目标路径不存在）。*
