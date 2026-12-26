# M1-VLN-AVP-INTEGRATION-01-PREP 独立复审报告（GLM-5.3）

**评审对象**：`docs/M1-VLN-AVP-INTEGRATION-01-PREP_REPORT.md`（DeepSeek 提交，自评 `CHAIN_PARTIALLY_CONNECTED`）

**评审性质**：实施后、限定范围、只读复审。唯一目标是判断该 PREP 报告的源码调用链分析、测试证据分级、缺口判断与最终状态裁定是否有充分、准确、可追溯的证据。不重新规划项目路线，不审计 Agent-Kernel 整体（K0/并发/生命周期），不复审 ZDTaichu 自定义代码，不执行任何后续任务。

**评审时间**：2026-10-15（工作区本地时间）

---

## 1. 最终裁决

### `ACCEPTED`

报告核心事实与调用链分析准确；"已编写 / 已收集 / 历史执行 / 本次未执行"四类证据等级区分清楚；测试计数与 skip 依赖拆分经本评审**独立静态复原后逐数吻合**；`CHAIN_PARTIALLY_CONNECTED` 可由证据支持。**未发现 BLOCKER 或 MAJOR**；3 条 NOTE 不影响任何结论（见 §6）。

---

## 2. 独立核验方式及基线

### 2.1 基线保护核验（全部通过）

- 工作区 `/home/gaosong/Agentic_Program/VLN-AVP`、分支 `main`、HEAD `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`——与报告一致。
- 当前 `git status --short` 排除报告自身行后的 SHA-256 = `3c0d4a30cff5fa8933dd00770277868e43a6a4ff86832df34a49fd4530b09e3e`，与报告 §2 **逐字一致**——基线快照真实取自报告写入之前，除报告外无文件变动。
- 8 已跟踪修改 / 0 删除 / 暂存区空 / stash 空；未跟踪 47 = 报告基线 46 + 报告自身，无未解释差异。
- 目标报告写入前不存在（mtime 22:19，为该时点唯一新增）。

### 2.2 本评审执行的只读操作

`git` 只读查询；SHA-256 重算；`pytest --collect-only`（仅收集，不执行任何测试——本评审未运行任何测试、未设置 `VLN_KERNEL_HOST_EXE`、未启动任何 Host 进程）；源码全文/定点阅读（`runtime_host/kernel_host.cpp` 关键段、`Agent-Kernel` 头文件、`tests/integration/*` fixture 与断言、`src/vln/**` 相关模块）；`stat`/`strings` 只读检查仓外构建产物；`CMakeCache.txt` 只读检查；以 Python AST 精确解析 `test_kernel_host.py` 的参数化与 fixture 依赖。未修改任何文件；未执行 Git 写操作；未安装依赖；未加载模型。唯一写入为本复审报告（写入前确认不存在）。

---

## 3. 关键事实与调用链核验结果（按 A–D）

### A. 报告真实性与证据等级 — `CONFIRMED`

1. 报告标注 `[直接证据]` 的事实经本评审逐项抽查**全部属实**（含基线哈希、源码行号、测试计数、二进制 mtime/strings、CMakeCache 取值、`Agent-Kernel/.git` 不存在）。
2. 来自历史报告的信息（08B-PREP 的依赖现状、07A 的历史执行结果）均标注 `[历史报告]`，未冒充本次独立验证；报告并自行复现了 07A 的 23/39 拆分（见 §4）。
3. `pytest --collect-only` 被准确描述为"仅收集，不执行任何测试，用于计数"（§3）——未被写成执行结果。
4. 仓外二进制：报告仅主张 mtime（22:50:21，晚于 `kernel_host.cpp` 的 22:49:04——本评审 `stat` 复核**逐秒一致**）与 `strings` 内容（含 `parking.move`/`vln.parking.stub`——本评审复核命中 11 处），并在 U2 明确"能否成功驱动 Runtime **未执行（禁止）**"——未过度解释为已运行。§1 表"是否可运行：可"是"具备可运行条件"的压缩表述，同表其余行与 U1/U2 保持未执行口径，不构成证据越级（见 NOTE-2）。
5. "未执行 Host 集成测试"在 §1/§3/§4.F/§7/§9/§10 全文一致。

### B. 模型输出至 AgentIntent 的路径 — `CONFIRMED`

以下均经源码逐行核实（多数在本会话前几轮已完成，本轮经基线哈希确认源码未漂移）：

- `ModelClient.generate(observation: object, instruction: str) -> str` Protocol（`model_client.py:42-52`）✓；`ZDTaichuModelClient.generate`（`zdtaichu_client.py:183`）与 `ZDTaichuBackend.generate`（`zdtaichu_backend.py:290`）仅返回 `str` ✓。
- 原始文本进 parser：`pipeline.py:86/93`（单轮）、`:206/218`（循环）✓；parse 先于 `request_builder`/`HostClient` ✓。
- 失败关闭：parse 失败即抛（单轮）；循环中 `AgentIntentError` → `INVALID_OUTPUT` 且不构造 Host（`pipeline.py:217-220`）✓；`build_request` 非 `AgentIntent` 即 `TypeError`（`request_builder.py:40-44`），未发现绕过路径 ✓。
- 校验与授权边界：parser 成功仅是"已验证意图值"；执行授权在 Host 侧 `ExecuteViaKernel` 的能力注册/提交/观察路径（见 C）——Intelligence 侧无独立授权环节 ✓。
- Fake 注入能力：`backend_factory`/`encoder`/`host_client_factory` 均可注入 ✓（测试广泛使用，`test_pipeline.py:91` `_FakeHostClient` 位置核实）。

### C. Python IPC 至 Agent-Kernel Runtime 的连接 — `CONFIRMED`（附 NOTE-1）

三层区分核实：

1. **符号存在** ✓：`runtime_execution_authority.hpp`、`runtime_interaction_port.hpp`、`execution_result.hpp`、`runtime.h` 全部存在于报告所引路径。
2. **源码连接** ✓：`HostClient`（`host_client.py:42`，"long-lived NDJSON client bound to one host child process"）以子进程驱动 host；`kernel_host.cpp` 的 `ExecuteViaKernel`（:503 起）实际代码顺序经本评审逐行核实为：
   `make_unique<Runtime>` → `RegisterCapability(test.echo)` → **`RegisterCapability("parking.move", "vln.parking.stub", →RunParkingMoveStub)`** → `IssueRuntimeExecutionAuthority(*runtime)` → 构造 `RuntimeInvocationRequest{request_id, capability_id, payload}`（:523-525）→ `authority.Port().Submit(invocation)` → `authority.Port().Observe(request_id)` → `runtime->GetInvocationResult(...)` 经 `MapExecutionStatus`（:471-485）填 `execution_status` → `runtime->Stop()` → 按 submission/observation 状态组装响应（output 或 error{code,message}）——与报告 §5 表"条件与返回值处理"**一致**。
   `RuntimePublicApiAdapter` 不被直接构造：代码仅经 `IssueRuntimeExecutionAuthority` 取端口，`runtime_host/README.md:34-37` 逐字印证（"never constructs RuntimePublicApiAdapter directly"）；授权头文件自身声明生产调用者无法注入/替换端口实现。
3. **执行证据** ✓（未越级）：报告明确该层"已编写、默认跳过、未执行"，未写成已通过。

**NOTE-1**：报告 §4.C 链条中的"`→ Runtime::Run`"不是 `:503-540` 中的宿主侧显式调用（宿主在 `GetInvocationResult` 后调用的是 `Stop()`）；`Runtime::Run` 是该文件自身架构注释（`kernel_host.cpp:10`"→ Runtime::Run → capability invoker → ak::ExecutionResult"）与授权端口内部驱动的阶段。语义无误、授权顺序无误，但链条把"宿主可见调用"与"内部阶段"并列而未标注区分——建议未来版本加一短语（如"（经授权端口内部驱动）"）。不构成 MAJOR。

### D. Stub 泊车执行与反馈 — `CONFIRMED`

- `RunParkingMoveStub` 存在并注册为 `parking.move`（provider `vln.parking.stub`，`kernel_host.cpp:100-111` 常量 + `:513-516` 注册）✓。
- 输入契约 S1–S8（合法 JSON/根对象/精确顶层键/`contract_version=="1"`/`action=="parking.move"`/`intent_id` 非空白/`target` 恰含 `x,y,heading`/有限数值——`HasExactKeys`、`IsFiniteJsonNumber`，:188-266）✓。
- 成功输出为确定性 output v1（`output_version/status=stub_completed/execution_mode=simulation/action/intent_id/target`，目标值按解析原样回显，:268-283）✓；失败路径全部抛出（执行失败，绝不合成成功）✓。
- 反馈：`Response.output` 文本经 `ResponseFeedbackEncoder`（`observation.py:106,117`）编码；`CompositeObservationEncoder`（:202）✓；`run_parking_loop` 把上一轮真实 `Response` 赋给 `current_observation`（`pipeline.py:236`）✓；四类停止条件与 `MAX_ROUNDS` 非成功的语义（:196-238）✓。
- **测试存在 vs 已执行的区别处理正确**：报告对 `test_kernel_host.py:319-354`（`test_parking_move_stub_executes_through_real_kernel`）与 `:464-480`（`test_parking_move_stub_rejects_invalid_payload`，15 参数化）均标注"跳过"——两处锚点经本评审核实存在且确用 `client` fixture（依赖 env var）。
- `test_vln_loop_e2e.py:146-158` 的"第二轮模型输入 = 真实第一轮 Response 的编码反馈"断言（`second.text == ResponseFeedbackEncoder().encode(result.responses[0]).text`）**逐字核实** ✓。

---

## 4. 测试计数及执行状态核验（E 项） — `CONFIRMED`

本评审独立复核的全部计数（`pytest --collect-only`）：

| 文件 | 报告数 | 本评审复测 | 一致 |
|---|---|---|---|
| `tests/vln`（11 文件，含 `test_smoke.py` 2 例） | 291 | 291（61/53/10/18/26/8/50/31/22/10/2） | ✓ |
| `test_kernel_host.py` | 49 | 49 | ✓ |
| `test_vln_loop_e2e.py` | 3 | 3 | ✓ |
| `test_stub_host.py` | 10 | 10 | ✓ |

**关键拆分（13 无 Host / 36 依赖 Host）的独立复原**：本评审以 AST 解析 + fixture 追踪得到——

- **无 Host（13）**：`test_python_agent_intent_rejects_illegal_payloads`（13 参数化，纯 Python，无任何 Host 依赖）。
- **依赖 Host（36）**：19 个单例 `client`-fixture 用例 + `test_parking_move_stub_rejects_invalid_payload`（15 参数化，`_INVALID_PARKING_PAYLOADS` 实测 15 项）= 34，**加** 2 个虽无 fixture 但经 `_kernel_host_client() → _kernel_host_command()`（内部 `pytest.skip`）直接依赖 Host 的用例（`test_mock_model_output_runs_through_real_host_pipeline`、`test_pipeline_surfaces_a_real_host_failure_as_failure`）= **36**。
- 13 + 36 = 49 ✓；加 e2e 3 例（三个用例均以 `kernel_host_command` fixture 为参数，本评审逐一核实）→ 跳过 39；`test_stub_host.py` 10 + 13 = 可运行 23。
- **历史执行对应**：07A 报告 :155 记录 `tests/integration` → "23 passed, 39 skipped"——**逐数吻合**；本评审确认 `VLN_KERNEL_HOST_EXE` 当前确未设置（skip 条件活跃）。
- 三个数字的**性质表述**均准确：49/3/10 为本次收集数；13/36 为 fixture 静态推断的依赖关系；23/39 为历史执行记录——未混写。
- `test_stub_host.py` 的"协议/进程行为、`host_kind="stub"`、非 Agent-Kernel"定位经其模块 docstring 与报告一致 ✓。

（NOTE-3：07A :163 括注"test_kernel_host.py 34 项"与其自身总数 39（34+3+2）不精确自洽；本报告未依赖该括注，而是从源码独立导出 36 并仅对齐 07A 的最终行 23/39——处理正确，但读者交叉核对 07A 时可能疑惑，见 §6。）

---

## 5. 对 `CHAIN_PARTIALLY_CONNECTED` 的独立裁定（F 项） — **成立**

1. **源码层贯通**：§5 表十一个环节经本评审逐一核实存在且相互衔接（B–D 节）；Agent-Kernel 仅由 `kernel_host.cpp` 引用、Python 侧无旁路（`FirstWorkingAgentComposition` 在 `src/`、`tests/`、`runtime_host/` 零引用——本评审检索确认）。
2. **执行证据缺失被如实保留**：跨进程真实执行环节"已编写、默认跳过、本次禁止执行"（U1/U2/U5），未升级为已通过。
3. **非 `CHAIN_CONFIRMED`**：缺"已执行"的集成证据——正确。
4. **非 `CHAIN_NOT_CONFIRMED`**：源码链完整 + 集成测试存在 + 仓外二进制存在——不能仅因未运行而否定连接——正确。
5. **P0 判定**：报告"未发现 P0 代码缺口"与本评审全部环节核实结果一致（运行只需已构建二进制 + env var，无需改代码）；真实模型按任务范围列为 P1 而非 P0——符合任务规定。
6. 状态、摘要、缺口清单与证据矩阵相互**无矛盾**。

---

## 6. 对下一任务建议的有限核验（G 项）与问题清单

### G 项核验 — 合理，未越界

1. `M1-VLN-AVP-INTEGRATION-01-ACCEPT` 直接来自本次发现的最大缺口 P1-1（"已编写、未执行"）✓。
2. 限定为最小集成验收（运行现有测试 + `python -m vln --host-exe` + 验收报告），**允许零源码修改**、明确禁止修改清单 ✓。
3. 明确区分"验收任务"与"-IMPL 实施任务"（§8 引言）✓。
4. 成功/失败关闭标准引用的断言（`test_vln_loop_e2e:146-158` 反馈断言、`factory.calls == 0`、`CAPABILITY_NOT_FOUND`/`CAPABILITY_INVOCATION_FAILED` 错误码——错误码常量在 `kernel_host.cpp:88-93` 核实）均与现有测试/源码对应 ✓；与 PREP 调查范围无矛盾。

### 问题清单

**BLOCKER：无。MAJOR：无。MINOR：无。**

**NOTE（不影响裁定的补充观察）**：

- **NOTE-1**（§4.C）：链条中"`Runtime::Run`"为授权端口内部驱动的阶段（宿主侧代码调用 `Stop()` 而非 `Run()`）；建议补注"（内部驱动）"以区分宿主可见调用。授权顺序、条件与返回值处理本身全部核实无误。
- **NOTE-2**（§1 表）："是否可运行：可"是"存在可执行二进制与驱动入口"的压缩表述；U2 已如实限定"实际驱动未验证"。建议未来摘要行改为"具备运行条件（未执行）"。
- **NOTE-3**（§4.F）：07A :163 的括注（"test_kernel_host.py 34 项"）与其总数 39 不精确自洽；本报告的 36 系源码独立导出且仅对齐 07A 最终行 23/39——可在报告加半句说明"07A 括注为非正式拆分，本报告以源码导出为准"以消歧。

---

## 7. 未能独立核验的事项（`UNVERIFIED`）

1. 集成测试的**实际执行结果**（含 07A 历史执行的真伪）——本任务禁止执行测试；07A 记录作为历史报告采信，报告已如此分级。
2. 仓外 `kernel_host` 二进制能否实际驱动 Runtime（U2 同）——仅核实存在性、可执行位、mtime 晚于源码、`strings` 含相关符号。
3. `Agent-Kernel/` 本地树是否等于 README 基线 `a1ea295f0b6da95ccd9140ac7433d8d3bde9b5a2`（README:72 引用核实存在；无嵌套 `.git`，无法核对——与报告 P1-6/U3 一致）。
4. CMakeCache 中 `NLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include` 已核实，但该头文件实际可用性未验证（超出边界）。
5. DeepSeek 会话中 `strings`/`stat`/collect-only 之外的任何历史行为，只能以工作区现状一致性佐证（基线哈希逐字匹配已提供强佐证）。

---

## 8. 结论

**最终裁决：`ACCEPTED`。** 报告的核心主张——源码层链路完整连接（Python NDJSON IPC → C++ `kernel_host` → `Runtime::RegisterCapability` → `IssueRuntimeExecutionAuthority` → `Port().Submit/Observe` → `parking.move` stub → `GetInvocationResult` → 反馈编码 → 下一轮/停止）、集成测试已编写但默认跳过、无 P0 代码缺口、真实模型未接入为 P1——**全部经本评审独立核实成立**；测试矩阵计数与 13/36/3/10 → 23/39 拆分**逐数复原吻合**；`CHAIN_PARTIALLY_CONNECTED` 裁定符合其自身判定标准与证据。3 条 NOTE 均不影响结论，不要求修订。

**本次复审未执行任何测试、未启动任何 Host、未设置环境变量、未修改任何文件（唯一写入为本复审报告）；本裁决不构成对 `M1-VLN-AVP-INTEGRATION-01-ACCEPT` 或任何后续任务的批准或执行。**
