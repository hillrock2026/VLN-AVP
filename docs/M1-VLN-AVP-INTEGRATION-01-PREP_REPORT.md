# M1-VLN-AVP-INTEGRATION-01-PREP — VLN-AVP 最小端到端功能链路只读核查报告

**最终状态裁定：`CHAIN_PARTIALLY_CONNECTED`**

**证据等级记号**：`[直接证据]`（本会话实读源码/实查状态）、`[历史报告]`（工作区既有报告，本次未独立复核）、`[推断]`、`[尚未验证]`。

---

## 1. 执行摘要

**结论一句话**：VLN-AVP 的“合法模型输出 → 严格 parser → `AgentIntent` → 正式授权执行路径 → Stub 泊车动作 → 执行结果反馈 → 下一轮输入/明确停止”这条最小功能链路，**在源码层面已经完整连接**（Python 侧经 NDJSON IPC 驱动 C++ `kernel_host`，后者真实持有 `ak::runtime::Runtime` 并经 `IssueRuntimeExecutionAuthority` 授权路径执行 `parking.move` stub），并且**已有覆盖该链路的集成测试**；但**缺少“已执行”的集成证据**（相关集成测试默认因 `VLN_KERNEL_HOST_EXE` 未设置而跳过），且真实模型与真实视觉路径未接入／未验证。

| 关键判断 | 结果 |
|---|---|
| 链路是否在源码层面贯通 | **是** `[直接证据]` |
| 是否有真实 Host 的集成测试 | **有**（`test_kernel_host.py` 49 例、`test_vln_loop_e2e.py` 3 例）`[直接证据]` |
| 这些集成测试是否已执行 | **否 / 未在本会话执行**；历史记录显示其**跳过**（`VLN_KERNEL_HOST_EXE` 未设）`[直接证据]+[历史报告]` |
| 是否存在阻止链路的 P0 代码缺口 | **未发现** |
| 真实模型（ZDTaichu5.0-9B）是否接入 | **否**（P1，按任务范围不作为离线 Stub 闭环阻断项） |
| 是否可运行 | **可**：存在已构建的 `kernel_host` 二进制（仓外），并有可运行驱动入口 |

**核心发现（一句话）**：本链路**不缺代码，缺的是“执行过的证据”**——因此下一任务应当是**最小集成验收**，而不是为产出代码而制造修改。

---

## 2. 工作区基线和保护核验 `[直接证据]`

| 项 | 值 |
|---|---|
| 实际工作区绝对路径 | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel` 一致；任务书提到的 `D:/…` 在本机不存在） |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| `git status --short` 构成 | 8 已跟踪修改 / 0 删除 / 46 未跟踪（含本任务将新增的报告前为 46） |
| `git status --short` SHA-256 | `3c0d4a30cff5fa8933dd00770277868e43a6a4ff86832df34a49fd4530b09e3e` |
| 暂存区 / stash | 空 / 空 |
| 目标报告 | `docs/M1-VLN-AVP-INTEGRATION-01-PREP_REPORT.md` **写入前不存在**（`ls` 无匹配） |

**保护措施**：本任务未修改/创建/删除/覆盖任何项目文件（唯一写入为本报告）；未执行任何 Git 写操作；未安装依赖、未下载资产、未加载模型、未执行推理、未调用 Host；未修改环境变量。详见 §3。

---

## 3. 调查范围与未执行操作声明

**实际执行的只读操作**：`git` 状态查询；源码阅读（`src/vln/**`、`runtime_host/**`、`tests/**`）；`Agent-Kernel/` 头文件与符号检索；`strings`/`stat` 只读检查仓外构建产物；`CMakeCache.txt` 只读检查；`pytest --collect-only`（**仅收集，不执行任何测试**，用于计数）；环境变量与缓存只读查询。

**明确未执行**：

- 未运行任何测试（包括集成测试）——**未调用 Agent-Kernel Host、未启动 `kernel_host` 进程**、未启动 `stub_host.py`；仅用 `--collect-only` 静态计数。
- 未设置 `VLN_KERNEL_HOST_EXE` 或任何环境变量。
- 未加载模型、未推理、未执行 `trust_remote_code`；未安装/升级/卸载依赖；未下载资产。
- 未修改任何文件/配置/脚本；未执行任何 Git 写操作；未清理工作区。
- 未重新审计 Agent-Kernel 的并发/生命周期/取消治理/K0（任务 §8 明确排除）。

**范围控制**：仅核查与最小功能链路直接相关的接口；对 Agent-Kernel 的引用均为“是否存在、是否被 VLN 侧使用”，非全面审计。

---

## 4. A–F 各模块源码证据

### A. 模型后端 `[直接证据]`

| 项 | 结论 | 位置 |
|---|---|---|
| 调用入口/签名 | `ModelClient.generate(observation: object, instruction: str) -> str`（Protocol）；`ZDTaichuModelClient.generate` 同签名；`ZDTaichuBackend.generate(PreparedObservation, str) -> str` | `model_client.py:42-52`；`zdtaichu_client.py:183`；`zdtaichu_backend.py:290` |
| 视觉输入要求 | 经 `ObservationEncoder` 归一化为 `PreparedObservation{text, images}`；默认编码器只接受 `str` 与 PIL 图像；后端再拒绝一切 `str` 图像（URL/路径）与 `bytes` | `zdtaichu_client.py:66-78,110-134`；`zdtaichu_backend.py:158-208` |
| 返回对象/类型 | **仅 `str`**（原始文本）；不暴露 `output_ids`/token 计数 | `zdtaichu_client.py:202-207`；`zdtaichu_backend.py:332` |
| 初始化是否惰性 | **是**：`runtime_factory` 首次 `generate` 才调用并缓存；导入模块不加载 torch/transformers | `zdtaichu_backend.py:270-352`；`zdtaichu_client.py:209-219` |
| 失败/空输出传递 | 加载/处理器/生成/切片/解码失败 → `ModelCallError`（或 `UntrustedImageInputError` 子类）；空字符串**原样返回**（供循环判定停止） | `zdtaichu_backend.py:290-352`；`pipeline.py:214-215` |
| 是否支持注入 Fake/Mock | **是**：`backend_factory` 与 `encoder` 均可注入（测试广泛使用） | `zdtaichu_client.py:154-181`；`tests/vln/test_zdtaichu_backend.py`（50 例） |
| 真实模型额外前置 | 需安装 torch/transformers 等依赖、获取权重、`trust_remote_code` 授权（当前均未满足） `[历史报告]`（08B-PREP 报告） | `zdtaichu_backend.py:113-155` |

### B. 原始输出与严格 parser `[直接证据]`

| 项 | 结论 | 位置 |
|---|---|---|
| 传递路径 | `backend.generate -> str` → `run_parking_intent`/`run_parking_loop` 内 `raw_text` → `parse_model_output(raw_text)` | `pipeline.py:86,93,206,218` |
| JSON/字段/数值约束 | 顶层**恰为** `{contract_version,intent_id,action,target}`；`contract_version=="1"`；`intent_id` 非空白且 ≤128；`action=="parking.move"`；`target` 恰含有限数值 `x/y/heading` | `model_output.py:138-163`；`agent_intent.py:46-59,172-200,245-278` |
| 异常输入处理 | Markdown fence/额外文本/前后解释 → `ModelOutputParseError`（`json.loads` 拒绝）；重复键 → `ModelOutputParseError`；`NaN/Infinity` → 拒绝；截断 → `ModelOutputParseError`；未知/缺失字段 → `ModelOutputShapeError`；值违规 → `ModelOutputValidationError` | `model_output.py:88-163` |
| 是否失败关闭 | **是**：解析失败即抛出，不产生任何可执行意图 | `pipeline.py:217-220` |
| 能否绕过校验产生可执行意图 | **未发现**：`build_request` 仅接受 `AgentIntent` 实例，否则 `TypeError` | `request_builder.py:40-44` |
| parser 成功 与 执行授权 的边界 | parser 成功**仅**是“已验证的意图值”；执行授权在 Host 侧（`Runtime` 的能力解析/提交/执行）。**Intelligence 侧无独立授权环节** | `request_builder.py`；`kernel_host.cpp:503-580` |

### C. `AgentIntent` 到 Agent-Kernel 的连接 `[直接证据]`

**关键结构事实**：Agent-Kernel **只在 C++ 侧**被引用，VLN 的 Python 侧**从不**链接 Agent-Kernel；两侧通过 IPC（NDJSON）解耦。

| 项 | 结论 | 位置 |
|---|---|---|
| `AgentIntent` 消费者 | `build_request(intent, *, request_id)` → IPC `Request(capability_id=intent.action, payload=intent.to_payload())` | `request_builder.py:30-50` |
| 转换入口 | `request_builder.build_request`（Python）；C++ 侧 `RuntimeInvocationRequest{request_id, capability_id, payload}` | `request_builder.py:46-50`；`kernel_host.cpp:523-525` |
| 能力注册/授权/提交路径 | `Runtime::RegisterCapability("parking.move", …)` → `IssueRuntimeExecutionAuthority(*runtime)` → `RuntimeExecutionAuthorityHandle::Port().Submit/Observe` → `Runtime::Run` | `kernel_host.cpp:503-540` |
| 是否存在绕过授权的旁路 | Host **未**直接构造 `RuntimePublicApiAdapter`，仅经授权工厂取端口（注释明确）。VLN 侧 Python 无直达 executor 的路径 | `kernel_host.cpp:517-530`；`runtime_host/README.md:34-37` |
| VLN 侧到 Host 的调用是否已存在 | **已存在**：`HostClient` 以子进程 NDJSON 驱动 host | `host_client.py:42-221`；`pipeline.py:97` |
| 缺口性质 | **非“缺少某函数”**：链路已连接；缺的是**已执行**的集成证据（见 §7） | — |
| 可复用的 AK 接口 | `Runtime`、`RegisterCapability`、`IssueRuntimeExecutionAuthority`、`RuntimeInteractionPort::Submit/Observe`、`GetInvocationResult`、`ak::ExecutionResult` 全部存在且已被 host 使用 | `Agent-Kernel/include/agent_kernel/runtime_integration/runtime_execution_authority.hpp`、`…/agent/runtime/runtime_interaction_port.hpp`、`…/executor/execution_result.hpp`、`Agent-Kernel/runtime/include/runtime.h` |
| **未被 VLN 链路使用**的 AK 符号 | `FirstWorkingAgentComposition`（存在于 AK，但 VLN 侧**零引用**）；`Session`/`Workflow`/`Task`/`Scheduler` 亦未被本链路使用——host 直接用 `Runtime` + capability | 全仓检索：`FirstWorkingAgentComposition` 仅出现在 `Agent-Kernel/**` |

### D. Stub / Mock 泊车执行能力 `[直接证据]`

| 项 | 结论 | 位置 |
|---|---|---|
| 可调用的泊车 Stub | **有**：`RunParkingMoveStub(payload)`，注册为 `parking.move`（provider `vln.parking.stub`），经 `Runtime` 调用 | `kernel_host.cpp:214-283,513-516` |
| 输入参数契约 | AgentIntent v1 的**防御性子集 S1–S8**（合法 JSON / 根为对象 / 精确顶层键 / `contract_version=="1"` / `action=="parking.move"` / `intent_id` 非空白字符串 / `target` 恰含 `x,y,heading` / 三者有限数值） | `kernel_host.cpp:188-266` |
| 成功/失败表达 | 成功：确定性 output v1（`output_version,status=stub_completed,execution_mode=simulation,action,intent_id,target`）；失败：**抛异常** → 执行失败（绝不合成成功） | `kernel_host.cpp:268-283`；`MapExecutionStatus` `:471-485` |
| 结果能否转为下一轮 Observation | **能**：`Response.output`（文本）经 `ResponseFeedbackEncoder` 编码为文本观测 | `observation.py:117-198`；`test_vln_loop_e2e.py:146-158` |
| 是否有测试证明动作经过注册/授权/调用 | **有测试源码**（`test_kernel_host.py` 的 parking 段与 `test_vln_loop_e2e.py`）；**但默认跳过**（见 §7） | `tests/integration/test_kernel_host.py:319-354` |
| 仅独立 Stub 单元测试？ | 不适用——Stub 的正确性由**集成测试**（真实 host）覆盖；`tests/vln` 侧覆盖的是 Python 侧输入契约 | — |
| 是否触及真实设备/外部系统 | **未发现**：`parking.move` 为 `execution_mode="simulation"`，无位置/到达/时间戳字段，无硬件路径；`test.echo` 为回显 | `kernel_host.cpp:100-111,268-283` |

### E. 最小反馈闭环 `[直接证据]`

| 项 | 结论 | 位置 |
|---|---|---|
| 第一轮模型输入 | `observation`（round 0 为原始传入对象）+ `instruction` | `pipeline.py:154-215` |
| 原始输出→`AgentIntent` | `parse_model_output` | `pipeline.py:218` |
| 执行结果返回上层 | 每轮真实 `Response` 追加进 `ParkingLoopResult.responses` | `pipeline.py:226-233` |
| 下一轮输入 | 上一轮**真实 `Response` 对象**赋给 `current_observation`；由编码器转为文本观测 | `pipeline.py:236`；`observation.py:202-224` |
| 是否保留原始 Response 证据 | **是**，`responses` 为真实 `Response` 元组；`last_response` 可达 | `pipeline.py:127-151` |
| 停止条件 | `MODEL_STOP`（空输出，**先于** parse）/`INVALID_OUTPUT`/`EXECUTION_FAILED`/`MAX_ROUNDS`（默认 4，硬上限） | `pipeline.py:111-124,196-238` |
| 非法/失败/停止/超轮数控制流 | 四类均显式处理；`MAX_ROUNDS` 明确**不**等于成功 | `pipeline.py:196-238` |
| 是否已与真实 Stub 执行路径集成 | **源码层已集成**（`run_parking_loop` → `HostClient` → 真实 host）；**已执行的集成证据缺失**（`test_vln_loop_e2e.py` 跳过） | `pipeline.py`；`tests/integration/test_vln_loop_e2e.py` |

> 特别说明（与任务 §4.E 要求一致）：`tests/vln/test_pipeline.py`（31 例，含 M1-VLN-FUNCTION-03 段）中的反馈闭环使用 `_FakeHostClient`（`test_pipeline.py:91`）——它证明**循环逻辑**，**不证明**与真实 Agent-Kernel 执行入口连通。

### F. 测试与历史验收证据

| 测试层 | 文件 | 用例数（collect-only） | 是否执行 |
|---|---|---|---|
| 单元（模型/parser/intent/请求/编码） | `tests/vln/*`（11 文件） | 291 | 可执行（本会话仅计数） |
| 反馈闭环（FakeHost） | `tests/vln/test_pipeline.py` | 31 | 可执行 |
| 协议/进程（Python stub host） | `tests/integration/test_stub_host.py` | 10 | 可执行（本会话未执行） |
| **VLN→Agent-Kernel 集成**（真实 host） | `tests/integration/test_kernel_host.py` | 49（含 13 例不需 host 的纯 Python 参数化） | **默认跳过**（无 env var） |
| **端到端多轮**（真实 host + fake 模型） | `tests/integration/test_vln_loop_e2e.py` | 3 | **默认跳过**（无 env var） |
| 真实模型单轮推理 | — | 0 | **不存在** |
| 真实模型驱动端到端闭环 | — | 0 | **不存在** |

- 集成测试总数 **62**；其中依赖 `VLN_KERNEL_HOST_EXE` 的为 **52**（`test_kernel_host.py` 的 49 − 13 例无 fixture 的纯 Python 用例 = 36，加 `test_vln_loop_e2e.py` 3 = **39 跳过**），不需 host 的 **23** 可运行（`test_stub_host.py` 10 + `test_kernel_host.py` 中 13 例纯 Python 断言）。
- 该 **23 passed / 39 skipped** 拆分与 `07A` 报告记录的历史执行结果**逐数吻合** `[历史报告]`，并可由本会话 collect-only 计数 + 源码 fixture 依赖**独立复原** `[直接证据]`。
- **`VLN_KERNEL_HOST_EXE` 当前未设置** → 真实 Host 集成测试**跳过**（原因：编译产物为仓外、机器相关制品）。

---

## 5. 端到端调用链证据表

| 环节 | 实际入口/符号 | 源码位置 | 输入 | 输出 | 已有测试 | 当前结论 |
|---|---|---|---|---|---|---|
| 用户指令与视觉观测 | `run_parking_loop(observation, instruction)` | `pipeline.py:154-163` | `observation`（str/PIL/Response）、`instruction: str` | — | `test_pipeline`（FakeHost）、`test_vln_loop_e2e`（跳过） | CONNECTED；**真实视觉输入未验证** |
| 模型后端调用 | `ModelClient.generate` / `ZDTaichuModelClient.generate` / `ZDTaichuBackend.generate` | `model_client.py:52`；`zdtaichu_client.py:183`；`zdtaichu_backend.py:290` | `PreparedObservation`、`instruction` | `str`（原始文本） | `test_vlm_model_client`(8)、`test_zdtaichu_client`(26)、`test_zdtaichu_backend`(50)（fake backend） | CONNECTED（fake）；**真实模型 UNVERIFIED** |
| 原始模型输出 | `raw_text` | `pipeline.py:86,206` | — | `str` | 同上 | CONNECTED |
| 严格 parser | `parse_model_output` | `model_output.py:138-163` | `str` | `AgentIntent` | `test_model_output`(53) | CONNECTED |
| AgentIntent 验证 | `AgentIntent.from_payload` / `AgentIntent.__post_init__` | `agent_intent.py:172-278` | `str`/字段 | `AgentIntent` | `test_intent`(61) | CONNECTED |
| AgentIntent 到 Runtime 的转换 | `build_request`（`capability_id<-action`、`payload<-to_payload`）→ `Request`；C++ `RuntimeInvocationRequest` | `request_builder.py:30-50`；`kernel_host.cpp:523-525` | `AgentIntent` | `Request`/`RuntimeInvocationRequest` | `test_request_builder`(10)；`test_kernel_host`（跳过） | CONNECTED（源码）；**执行证据缺失** |
| 能力注册与授权 | `Runtime::RegisterCapability` → `IssueRuntimeExecutionAuthority` → `handle.Port().Submit/Observe` | `kernel_host.cpp:503-540` | `capability_id`、`payload` | submission/observation | `test_kernel_host:84-101`（跳过） | CONNECTED（源码）；**执行证据缺失** |
| Stub/parking capability 执行 | `RunParkingMoveStub`（经 `Runtime` 调用） | `kernel_host.cpp:214-283,513-516` | payload（S1–S8） | output v1 JSON | `test_kernel_host:319-354,464-480`（跳过） | CONNECTED（源码）；**执行证据缺失** |
| ExecutionResult/Observation | `runtime->GetInvocationResult` → `ak::ExecutionResult`；`observation.output` | `kernel_host.cpp:529-540,559-564` | `request_id` | `Response` 各字段 | `test_kernel_host:319-354`（跳过） | CONNECTED（源码）；**执行证据缺失** |
| 下一轮模型输入 | `ResponseFeedbackEncoder` + `CompositeObservationEncoder` | `observation.py:117-224`；`pipeline.py:236` | `Response` | `PreparedObservation(text=…)` | `test_observation`(18)、`test_vln_loop_e2e:146-158`（跳过） | CONNECTED（源码） |
| 停止条件与错误处理 | `LoopStopReason`{MODEL_STOP, INVALID_OUTPUT, EXECUTION_FAILED, MAX_ROUNDS} | `pipeline.py:111-124,196-238` | — | `ParkingLoopResult` | `test_pipeline`(31)、`test_vln_loop_e2e:166-217`（跳过） | CONNECTED |

**未出现的符号**（如实记录）：
- `FirstWorkingAgentComposition` — 在 `Agent-Kernel/` 存在，但 VLN 链路**零引用** → `FOUND_NOT_CONNECTED`。
- `Session` / `Workflow` / `Task` / `Scheduler` / `CapabilityInvoker`（作为 VLN 侧入口）→ 本链路直接使用 `Runtime` + `RegisterCapability`，未见这些入口被 VLN 引用 → `FOUND_NOT_CONNECTED`（不推断其名称或行为）。
- `RuntimePublicApiAdapter` → 仅由 C++ host 经授权工厂**间接**使用（host 不直接构造）→ `FOUND`（AK 内），VLN 侧无直接引用。

---

## 6. P0 / P1 / P2 缺口清单

### P0：阻止最小功能链路运行的缺口

**未发现 P0 代码缺口。**

依据：构成目标的七个环节（合法输出 → parser → `AgentIntent` → 授权执行路径 → Stub 动作 → 结果反馈 → 下一轮/停止）在源码中**逐一存在且相互连接**（§5 表），并已有**真实 host 集成测试**（§4.F）。无需修改任何生产代码即可运行该链路：只需提供已构建的 `kernel_host` 并设置 `VLN_KERNEL_HOST_EXE`（或经 `python -m vln --host-exe …` 驱动）。

按任务 §6 要求，**未将“真实模型依赖未安装”列为离线 Stub 闭环的 P0**。

### P1：影响真实模型接入或闭环验证的缺口

| # | 缺口 | 证据 | 状态 |
|---|---|---|---|
| P1-1 | **真实 Host 集成测试默认跳过**，缺少“已执行”的端到端证据 | `VLN_KERNEL_HOST_EXE` 未设；`test_kernel_host.py:50-59`、`test_vln_loop_e2e.py:56-63` 的 skip fixture | `[直接证据]`；非代码缺口 |
| P1-2 | 真实模型（ZDTaichu5.0-9B）未接入：依赖未装、权重未取、`trust_remote_code` 未授权 | 08B-PREP 报告；`vln-zdtaichu` 环境仅 packaging/pip/pygame/setuptools/wheel `[历史报告]` | `[尚未验证]` |
| P1-3 | 真实视觉输入契约（PIL 图像经 Processor 组装）未在运行时验证 | `zdtaichu_client.py:110-134`、`zdtaichu_backend.py:179-208` 仅离线测试 | `[尚未验证]` |
| P1-4 | 真实模型输出格式遵循性（thinking 与严格 JSON 冲突）未裁定 | 08A/08B-PREP 报告；`pipeline.py:218`+`model_output.py` 失败关闭 | `[尚未验证]` |
| P1-5 | 在真实模型下，反馈观测（上一轮 `Response` 编成 JSON 文本）作为模型输入的可理解性未验证 | `observation.py:117-198` | `[尚未验证]` |
| P1-6 | `kernel_host` 的可复现构建链未在工作区固定：构建依赖仓外 `Agent-Kernel/`（**无嵌套 `.git`**，无法核对是否等于 README 所述基线 `a1ea295f…`）与 anaconda 的 nlohmann/json 头 | `m1-04b-build/CMakeCache.txt`：`AGENT_KERNEL_SOURCE_DIR=…/VLN-AVP/Agent-Kernel`；`Agent-Kernel/.git` 不存在 | `[直接证据]`（事实）+`[尚未验证]`（基线一致性） |

### P2：非当前主线的改进（仅列与闭环直接相关者）

| # | 项 | 说明 |
|---|---|---|
| P2-1 | `request_builder` 采用 `capability_id <- intent.action` 的 1:1 绑定，无 action→capability 映射表（注释已声明） | v1 仅一个动作，够用；多动作时需评估 |
| P2-2 | `runtime_host/README.md` 记述的“clean tree via `git archive`”与实际构建使用本地 `Agent-Kernel/` 有出入 | 可复现性文档一致性 |

---

## 7. 测试与证据等级矩阵

| 证据等级 | 内容 | 数量/结果 | 能证明什么 | 不能证明什么 |
|---|---|---|---|---|
| 单元测试 | `tests/vln/test_intent.py`(61)、`test_model_output.py`(53)、`test_request_builder.py`(10)、`test_observation.py`(18)、`test_zdtaichu_client.py`(26)、`test_vlm_model_client.py`(8)、`test_ipc_envelope.py`(22)、`test_ipc_client.py`(10) | 可执行 | 各模块契约与失败关闭 | 跨进程/真实宿主行为 |
| Fake/Mock 后端测试 | `tests/vln/test_zdtaichu_backend.py`(50)、`test_pipeline.py`(31，`_FakeHostClient`) | 可执行 | 适配器契约、循环逻辑、失败关闭 | 真实模型；真实 Agent-Kernel |
| Stub capability 测试 | `tests/integration/test_stub_host.py`(10) | 可执行（本会话未执行） | 协议/客户端/进程行为（`host_kind="stub"`，**非** Agent-Kernel） | Agent-Kernel 执行 |
| **VLN→Agent-Kernel 集成测试** | `tests/integration/test_kernel_host.py`(49)、`test_vln_loop_e2e.py`(3) | **默认跳过 39**（`VLN_KERNEL_HOST_EXE` 未设）；历史记录 `23 passed/39 skipped` `[历史报告]` | （若执行）真实 Runtime + parking.move stub 的跨进程执行 | 真实模型；实车；生产安全 |
| 真实模型单轮推理 | — | **不存在** | — | — |
| 真实模型端到端闭环 | — | **不存在** | — | — |

**矩阵结论**：链路各层的**单元与 Fake 证据充分**；**跨进程真实 Host 的集成证据“已编写、未执行”**；真实模型证据**不存在**。**未**将低等级证据写成高等级成功。

---

## 8. 下一项最小实施任务建议

**关键判断：本链路无需代码修改即可运行**（P0 未发现）。因此按任务 §7 要求，**不建议为产出代码而制造修改**，而建议一个**最小集成验收任务**：

### 建议任务：`M1-VLN-AVP-INTEGRATION-01-ACCEPT`（最小集成验收，非实施）

> 若负责人坚持使用 `-IMPL` 编号，其实际内容仍应为“验收 + 必要的少量脚本/文档”，而非生产代码改动。

1. **唯一实施目标**：取得**已执行**的真实 Agent-Kernel Host 端到端证据，证明 §5 调用链在跨进程真实执行下成立（并以失败关闭用例验证安全边界）。
2. **允许修改的最小范围**：**允许零源码修改**。最多新增一份**验收执行单/报告**（`docs/`）；如需脚本，仅限仓外或 `docs/` 下的调用说明。**不得**修改 `src/vln/**`、`tests/**`、`runtime_host/**`。
3. **明确禁止修改**：`model_output.py`、`agent_intent.py`、`pipeline.py`、`request_builder.py`、`ipc/envelope.py`、`host_client.py`、`kernel_host.cpp`、任何 Agent-Kernel 代码。
4. **是否必须修改 Agent-Kernel 内部代码**：**否**。复用现有公开接口（`Runtime`/`IssueRuntimeExecutionAuthority`/`InteropPort`/`ExecutionResult`）。
5. **可否复用现有公开接口完成**：**是**（`HostClient` + `kernel_host` + 现有集成测试）。
6. **最小测试集合**：
   - `VLN_KERNEL_HOST_EXE=<已构建 kernel_host>` 下运行 `tests/integration/test_kernel_host.py` 与 `tests/integration/test_vln_loop_e2e.py`；
   - `tests/integration/test_stub_host.py`（对照，证明 stub 与 kernel 不可混淆）；
   - 手工/脚本执行 `python -m vln --host-exe <kernel_host>`（scripted 后端）观察闭环输出。
7. **成功标准**：
   - 0 failed；集成用例实际执行（非 skip）；
   - 响应 `host_kind=="kernel"`、`submission_status=="completed"`、`observation_status=="success"`、`execution_status=="completed"`、`output.status=="stub_completed"`、`execution_mode=="simulation"`；
   - 多轮 E2E 中第二轮的模型输入是**真实上一轮 Response 的编码反馈**（`test_vln_loop_e2e:146-158`）。
8. **失败关闭标准**：
   - 非法模型输出 → `INVALID_OUTPUT` 且 **Host 零调用**（`factory.calls == 0`）；
   - 未注册能力 → `CAPABILITY_NOT_FOUND`，**无**合成成功；
   - Stub 拒收 → `CAPABILITY_INVOCATION_FAILED`，`output is None`。
9. **必须保持不变的现有行为**：parser 严格性、`AgentIntent` 契约、失败关闭顺序（parse 先于 `build_request`/Host）、IPC v1 envelope、`stub_host` 与 `kernel_host` 的区分。
10. **实施后独立复审范围**：仅复审该验收运行的**日志与结论**及其与 §5 调用链表的对应关系；不做 Agent-Kernel 全面审计。

**同时建议记录**（P1-6）：在验收执行单中固定并记录 `AGENT_KERNEL_SOURCE_DIR` 与 `NLOHMANN_JSON_INCLUDE_DIR` 的实际取值及 Agent-Kernel 树的内容校验（如 SHA-256 清单），以补足可复现性证据。

### 真实模型接入：独立后续阶段（不在本建议内）

真实模型依赖、权重、`trust_remote_code`、输出格式裁定属 08B 系列（已由 08B-PREP 报告与 GLM-5.3 复审追踪），与本次最小 Stub 闭环验收解耦。

---

## 9. 仍未验证事项及原因

| # | 事项 | 原因 |
|---|---|---|
| U1 | 真实 Host 集成测试的**实际执行结果** | 任务禁止调用 Host；`VLN_KERNEL_HOST_EXE` 未设；未执行测试 |
| U2 | 仓外 `kernel_host` 二进制能否在本机成功驱动 Runtime | 未执行（禁止）；仅经 `strings`/`stat` 确认其含 `parking.move`/`vln.parking.stub` 且 mtime 晚于源码 |
| U3 | 本地 `Agent-Kernel/` 是否等于 README 所述基线 `a1ea295f…` | 该目录**无嵌套 `.git`**，无法用 git 核对；未做内容校验 |
| U4 | 真实模型加载/视觉输入/输出格式遵循性 | 依赖未装、资产未取、未授权（08B 系列） |
| U5 | `python -m vln --host-exe …` 的实际运行结果 | 未执行（会启动真实 Host） |
| U6 | Agent-Kernel 是否存在绕过授权的其他入口（K0 面） | 任务 §8 明确排除整体审计；仅记录 host 自身不绕过 |

---

## 10. 最终状态裁定

### `CHAIN_PARTIALLY_CONNECTED`

**裁定依据**（不以目录结构或单元测试数量为依据）：

1. **已连接的部分（源码层）**：§5 表中十一个环节**逐一存在**，且 `AgentIntent → Request → RuntimeInvocationRequest → Runtime.RegisterCapability/IssueRuntimeExecutionAuthority → 授权端口 Submit/Observe → parking.move stub → ExecutionResult/Observation → ResponseFeedbackEncoder → 下一轮` 构成一条闭合链路；Agent-Kernel 仅由 `runtime_host/kernel_host.cpp` 引用，边界清晰、无 Python 侧旁路。
2. **证据不充分的环节**：上述链路中“真实授权执行路径 → Stub 动作 → 结果反馈”的**跨进程真实执行**，其集成测试**已编写但默认跳过**（`VLN_KERNEL_HOST_EXE` 未设；历史记录 39 skipped），本任务**被禁止执行**以获得直接证据；因此该关键环节**尚未得到足够的已执行证据**。
3. **不构成阻断的部分**：真实模型未接入属 P1（任务明确规定不作为离线 Stub 闭环阻断项）；未发现 P0 代码缺口。

因此既非 `CHAIN_CONFIRMED`（缺“必要集成证据已满足”），亦非 `CHAIN_NOT_CONFIRMED`（源码已足以确认连接，且集成测试存在），而是 **`CHAIN_PARTIALLY_CONNECTED`**：链路在源码层贯通，等待一次最小集成验收来补足“已执行”证据。

**状态声明**：本报告不代表任何真实推理成功、实车能力或生产安全；未执行任何 Host、模型或依赖操作。

---

## 11. 证据索引（路径 / 符号）

- Python 侧：`src/vln/pipeline.py`（`run_parking_intent`:59、`run_parking_loop`:154、`LoopStopReason`:111、`:214-238`）；`src/vln/intent/model_output.py:138-163`；`src/vln/intent/agent_intent.py:46-59,172-278`；`src/vln/client/request_builder.py:30-50`；`src/vln/client/host_client.py:42-221`；`src/vln/ipc/envelope.py:131-155,296-445`；`src/vln/observation.py:117-224`；`src/vln/vlm/zdtaichu_backend.py:60-64,113-155,158-208,270-352`；`src/vln/vlm/zdtaichu_client.py:66-78,110-134,154-219`；`src/vln/vlm/model_client.py:42-89`；`src/vln/app.py`；`src/vln/__main__.py:38-113`。
- C++ 侧：`runtime_host/kernel_host.cpp`（`:100-111` 常量、`:188-283` parking stub、`:471-580` 内核执行、`:503-540` 授权路径）；`runtime_host/CMakeLists.txt:36-77`；`runtime_host/README.md:15-96`；`runtime_host/stub_host.py:1-25`。
- Agent-Kernel：`include/agent_kernel/runtime_integration/runtime_execution_authority.hpp`、`…/runtime_public_api_adapter.hpp`、`include/agent_kernel/agent/runtime/{runtime_interaction_port,runtime_invocation_request,runtime_observation,runtime_submission_result}.hpp`、`include/agent_kernel/executor/execution_result.hpp`、`runtime/include/runtime.h`、`include/agent_kernel/fwa/first_working_agent_composition.hpp`（存在但未连接）。
- 测试：`tests/vln/*`（11 文件，291 例 collect-only）；`tests/integration/test_kernel_host.py`(49)、`test_vln_loop_e2e.py`(3)、`test_stub_host.py`(10)。
- 仓外/环境：`/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`（mtime 2026-10-12 22:50:21，晚于 `kernel_host.cpp` 22:49:04；含 `parking.move`、`vln.parking.stub`）；`m1-04b-build/CMakeCache.txt`（`AGENT_KERNEL_SOURCE_DIR=/home/gaosong/Agentic_Program/VLN-AVP/Agent-Kernel`、`NLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include`）。
- 历史报告：`docs/M1-04A — VLN-AVP 与 Agent-Kernel 本地只读调查报告.txt`（已记述该链路）；`docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md`（`tests/integration`: 23 passed / 39 skipped）；`docs/M1-VLN-MODEL-08B-PREP_REPORT.md`（环境/依赖现状）。
