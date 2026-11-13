# M1-04B0 — `parking.move` Stub Capability 设计确认与契约冻结

**文档状态：`M1-04B0_ACCEPTED`**（独立评审结论 `M1-04B0_ACCEPTED_WITH_NOTES`；负责人确认见 §15。本状态不代表 `parking.move` 已实现或泊车链路可运行，也不代表已获准开始 M1-04B 编码）

**任务编号：** M1-04B0
**任务名称：** `parking.move` Stub Capability 设计确认与契约冻结
**声明：** 本任务仅做只读复核与设计冻结，**不实现任何代码**。本文档是 M1-04B 的唯一设计输入。

---

## 1. 文档状态与任务范围

### 1.1 目的

- 冻结 `parking.move` Stub Capability 的**输入契约、校验责任边界、输出契约、错误语义、请求 ID / 能力名规则、最小实现范围与测试验收标准**。
- 明确区分三个不得混淆的层次：**IPC envelope 合法性**、**AgentIntent JSON 契约合法性**、**Stub 模拟执行是否成功**。
- 明确哪些结论来自本次只读复核（`CONFIRMED`）、哪些来自历史报告（`报告声称`）、哪些证据不足（`证据不足`）。

### 1.2 范围内

- 只读复核与设计直接相关的现有源码、测试、决策文档。
- 冻结 D1–D7 设计决策。
- 产出本文档。

### 1.3 范围外（明确排除）

- 不实现 `parking.move`；不修改 `runtime_host/kernel_host.cpp`。
- 不修改任何 Python 功能代码；不修改 `AgentIntent` v1 实现或契约；不修改 IPC envelope 契约。
- 不修改 Agent-Kernel 任何文件；不把 `Agent-Kernel/` 转为 submodule。
- 不接入真实模型；不实现模型输出适配、结果验证、重新规划（属 M1-05/M1-06）。
- 不连接真实车辆/执行机构；不引入 ROS2/Nav2/规划框架。
- 不处理 Agent-Kernel 的并发/生命周期/取消治理。
- 不运行测试、编译、构建、推理；不安装依赖；不做任何 Git 写操作。
- 不扩大到项目整体架构审计。

---

## 2. 参考基线与证据来源

本次设计基于以下本地实际文件（已由本次只读复核确认存在；行号为本文件读取时的实际行号）：

| 类别 | 文件 | 本次复核确认的关键事实 |
|---|---|---|
| 真实 Host | `runtime_host/kernel_host.cpp` | 只注册 `test.echo`（`:90,:391`）；`payload` 必须是字符串（`:335`）；Host 不解析 `payload`（直接透传，`:404`）；`ExecuteViaKernel`（`:388`）为唯一执行入口；`ClassifyFailure`（`:372`）映射 failure→错误码 |
| Host 构建 | `runtime_host/CMakeLists.txt` | 依赖 `AGENT_KERNEL_SOURCE_DIR`、`NLOHMANN_JSON_INCLUDE_DIR`（`:26-29`）；链接 `agent_kernel_runtime_integration`/`agent_kernel_runtime`/`agent_kernel`（`:66-70`） |
| 构建配置 | `m1-02a-build/CMakeCache.txt` | 实际使用的 Kernel 源码树 = `…/VLN-AVP/Agent-Kernel`；nlohmann 头 = `/home/gaosong/anaconda3/include` |
| Kernel 运行时 API | `Agent-Kernel/runtime/include/runtime.h` | `RegisterCapability(name,provider,CapabilityInvoker)`（`:109`）；`HasCapability`（`:114`）；`GetInvocationResult`（`:120`）；重名覆盖（`:107-108`） |
| Kernel Invoker | `Agent-Kernel/runtime/include/capability_binding.h` | `using CapabilityInvoker = std::function<std::string(const std::string& payload)>`（`:36-37`） |
| Kernel 执行体 | `Agent-Kernel/runtime/src/runtime_executor.cpp` | invoker 无值→`kFailed`（`:106-110`）；invoker 抛异常→`catch(...)`→`kFailed`（`:115-119`） |
| Kernel Run 循环 | `Agent-Kernel/runtime/src/runtime.cpp` | 失败结果**仍**写入 `invocationResults_`（`:219-223`）；`Resolve` 失败→任务失败（`:192-209`） |
| Kernel 适配器 | `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp` | 空白 capability/payload→`invalid-invocation` 拒绝（`:108-115`）；未注册→`capability-not-found:<name>`（`:133-138`）；Submit→`Runtime::Run`（`:178`） |
| 授权工厂 | `Agent-Kernel/include/agent_kernel/runtime_integration/runtime_execution_authority.hpp` | `IssueRuntimeExecutionAuthority(Runtime&)`（`:92-93`）；Handle 仅暴露 `Port()`（`:73`） |
| AgentIntent v1 | `src/vln/intent/agent_intent.py` | 常量与 API：`CONTRACT_VERSION="1"`（`:46`）、`ACTION_PARKING_MOVE="parking.move"`（`:49`）、`MAX_INTENT_ID_CHARS=128`（`:53`）；`to_payload()`（`:202`）、`from_payload()`（`:223`）、`Target`（`:123`）；错误族（`:67-80`） |
| IPC envelope | `src/vln/ipc/envelope.py` | `Request`（`:132`）、`Response`（`:297`）、`parse_request_line`（`:246`）、`is_non_blank`（`:120`）、`MAX_REQUEST_LINE_BYTES=64KiB`（`:37`）、`MAX_PAYLOAD_BYTES=1MiB`（`:43`） |
| 客户端 | `src/vln/client/host_client.py` | `HostClient.send()`（`:159`）/`request_line()`（`:177`）；不匹配→`ResponseMismatchError`；无自动重试 |
| 集成测试入口 | `tests/integration/test_kernel_host.py` | `client` fixture（`:57`）+ `_kernel_host_command()` 经 `VLN_KERNEL_HOST_EXE`，缺失则 skip（`:45-54`）；既有 `test.echo`/未知能力/协议拒绝用例 |
| AgentIntent 决策 | `docs/decisions/M1-03B0_AGENT_INTENT_V1_DECISIONS.md` | 契约文本存在；自述状态 `M1-03B0_READY_FOR_REVIEW`（`:3,:421`） |
| Kernel 快照来源 | `docs/AGENT_KERNEL_SNAPSHOT.md` | 嵌套 `Agent-Kernel/` 为普通快照（非 submodule，无 `.git`）；本地补丁只改 4 文件，不含 `runtime.h`/`runtime.cpp`（`:50-57`） |

**证据等级约定：** `CONFIRMED` = 本次只读复核源码/测试直接证实；`报告声称` = 来自历史报告（M1-04A/M1-03B0/M1-03B1），本次未独立运行验证；`证据不足` = 现有证据无法确定。

---

## 3. 输入契约（M1-04B0-D2）

### 3.1 唯一输入契约来源

`parking.move` Stub 的 payload 契约**以既有 `AgentIntent v1` 为唯一来源**（`src/vln/intent/agent_intent.py`；决策文档 `docs/decisions/M1-03B0_AGENT_INTENT_V1_DECISIONS.md`）。本文档**不重新设计** v1，不修改其字段名、单位或语义。

### 3.2 payload JSON 契约（冻结）

线上形态为**一个紧凑 JSON 字符串**（即 `AgentIntent.to_payload()` 的输出）：

```json
{"contract_version":"1","intent_id":"intent-0001","action":"parking.move","target":{"x":1.0,"y":2.0,"heading":0.5}}
```

| 项 | 冻结内容 | 证据 |
|---|---|---|
| 根类型 | JSON object | `agent_intent.py:240-241`（`from_payload` 要求 Mapping） |
| 顶层必需字段（精确集合） | `contract_version`、`intent_id`、`action`、`target` | `agent_intent.py:56` |
| 顶层未知字段 | **拒绝** | `agent_intent.py:255-257` |
| `target` 必需字段（精确集合） | `x`、`y`、`heading` | `agent_intent.py:59` |
| `target` 未知字段 | **拒绝** | `agent_intent.py:265-267` |
| `target` 类型 | JSON object | `agent_intent.py:260-261` |
| `x`、`y` | 有限数值，单位**米**；拒绝 bool | `agent_intent.py:96-99`；M1-03B0 §5.3 |
| `heading` | 有限数值，单位**弧度**，逆时针为正；构造时规范化到 `[-π, π)` | `agent_intent.py:102-109,:143` |
| `contract_version` | 严格字符串 `"1"`（数字 `1` 拒绝） | `agent_intent.py:173-176` |
| `action` | 严格字符串 `"parking.move"` | `agent_intent.py:187-188` |
| `intent_id` | 字符串，非空白，长度 ≤128 | `agent_intent.py:177-186` |
| 非有限数值（NaN/±Infinity） | 解析端与构造端均拒绝 | `agent_intent.py:98,:112-115,:235` |
| `payload` 长度 | 受 IPC envelope 现有限制：整行 ≤64 KiB（先于 payload 校验），`payload` ≤1 MiB | `envelope.py:37,:43`；`kernel_host.cpp:70,:72` |
| JSON 解析失败 / 结构非法 | 见 §5 错误语义（不得返回成功） | — |

**重要限制（`CONFIRMED`）：** `AgentIntent.to_payload()` 成功**仅**证明 Python 侧生成了符合其契约的 payload；它**不能**证明任何直达 Host 的请求都经过该校验。Host 的 `ValidateRequestObject` 只校验 IPC envelope（`kernel_host.cpp:266-353`），**不解析 AgentIntent JSON**。

### 3.3 三层区分（不得混为一谈）

| 层 | 名称 | 判定者 | 失败表现 |
|---|---|---|---|
| **L1** | IPC envelope 合法性 | Host `ValidateRequestObject`（`kernel_host.cpp:266`） | 提交前拒绝；`accepted=false`，现有 envelope 错误码 |
| **L2** | AgentIntent JSON 契约合法性 | **Python 权威**（`AgentIntent.from_payload`）+ C++ Stub 防御性子集（§4） | Python：发送前抛 `AgentIntent*Error`；C++ 子集失败：Stub 明确失败（§5） |
| **L3** | Stub 模拟执行是否成功 | `parking.move` Stub invoker | 成功：确定性 JSON 输出；失败：经 Invoker 异常 → `capability-invocation-failed` |

---

## 4. 校验责任（M1-04B0-D1）

### 4.1 最终决策

**采用双层防御：Python 侧执行完整 AgentIntent v1 校验（权威）；C++ Stub 内执行最小防御性结构校验（fail-closed 的严格子集）。**

### 4.2 责任边界

**Python 侧（权威，负责完整契约）：**
- 将待发送意图转换为 `AgentIntent`（构造或 `from_payload`）。
- 校验 `contract_version`、`action`、`target` 字段集合、数值有限性与非 bool、`intent_id`（非空白、≤128）。
- 用 `to_payload()` 生成 payload，使用 `allow_nan=False`，拒绝 NaN/Infinity。
- **在发送 IPC 前阻止不合法的 AgentIntent**（不合法的意图不得序列化成功并被发送）。

**C++ Stub 侧（防御，最小子集 S）：** 仅校验 Stub 产生输出**所依赖**的字段：

| # | S 检查项 | 说明 |
|---|---|---|
| S1 | payload 是合法 UTF-8 JSON | 用 nlohmann 解析；失败→Stub 失败 |
| S2 | 根是 object | 否则失败 |
| S3 | 顶层键集合**精确等于** `{contract_version,intent_id,action,target}` | 未知/缺失→失败（fail-closed） |
| S4 | `contract_version` 是字符串且 `=="1"` | 否则失败 |
| S5 | `action` 是字符串且 `=="parking.move"` | 否则失败 |
| S6 | `intent_id` 是字符串且非空白（复用 Host 现有 `IsNonBlank`，`kernel_host.cpp:160`） | 否则失败 |
| S7 | `target` 是 object，键集合**精确等于** `{x,y,heading}` | 否则失败 |
| S8 | `x`/`y`/`heading` 均为 JSON **number** 且有限 | 否则失败（JSON `true`/`false` 在 nlohmann 中 `is_number()==false`，天然被拒） |

**S 是 v1 契约的严格子集**，即：任何被 Python 权威校验接受的合规 payload，也必然通过 S（`target` 之外无未知键、字段类型一致）。

### 4.3 需要明确记录的限制（不得声称已实现）

1. **Stub 不强制 `intent_id` ≤128 长度**（仅强制非空白）：长度上限的权威在 Python；C++ 侧不复刻该数值规则，以避免第二语义源。→ 直达 Host 且 `intent_id` 超长但非空白的请求，Stub 会接受（**已记录的限制**，非未实现的功能）。
2. **Stub 不校验/不规范化 `heading` 的范围**：v1 对 heading 的策略是**规范化而非拒绝**，故 Stub 只要求**有限**，不要求落在 `[-π,π)`，也不重新计算规范化（**避免形成与 v1 不一致的第二套语义**）。合规生产者经 Python 构造后其 heading 必已 ∈ `[-π,π)`。
3. **Stub 不产生 IPC 层 `invalid-field`**：C++ Stub 无法指定任意 IPC 错误码；S 失败只能经 Invoker 异常 → 现有 `capability-invocation-failed`（§5）。
4. **Host 不使用 `RuntimePublicApiAdapter::RegisterCapability` 的 bootstrap 表**：Host 直接在 Runtime 上注册（`kernel_host.cpp:391`），adapter 的 `capabilities_` 表为空，其 bootstrap 分支（`runtime_public_api_adapter.cpp:122-127`）不触发——不影响 S 的生效（S 在 Invoker 内，与注册方式无关）。

### 4.4 不在本阶段

- 路径规划、碰撞检查、可达性校验、地图边界校验。
- 结果验证与重新规划（`vln.verify`，M1-06）。
- 模型输出适配（`vln.vlm`、M1-05）。

---

## 5. 输出契约（M1-04B0-D3）

### 5.1 最终决策：确定性 JSON 字符串

`parking.move` Stub 的 Invoker **正常输出**为一段**紧凑、确定性**的 JSON 字符串（与 `CapabilityInvoker` 的 `std::string` 返回类型兼容）。冻结形态：

```json
{"output_version":"1","status":"stub_completed","execution_mode":"simulation","action":"parking.move","intent_id":"intent-0001","target":{"x":1.0,"y":2.0,"heading":0.5}}
```

### 5.2 字段冻结

| 字段 | 取值 | 语义 | 理由 |
|---|---|---|---|
| `output_version` | **字符串 `"1"`** | Stub 输出模式版本 | 与 `AgentIntent.contract_version`、IPC `protocol_version` **相互独立**；便于验证层在不动其他两个版本的前提下演进 |
| `status` | **字符串 `"stub_completed"`**（当前唯一取值） | 模拟执行已完成 | 非成功经失败路径表达（无输出），故本阶段只有一个取值 |
| `execution_mode` | **字符串 `"simulation"`** | 明示为模拟执行 | 满足“不得暗示真实车辆动作” |
| `action` | **字符串 `"parking.move"`** | 回显意图动作 | 标识所执行的 action |
| `intent_id` | 回显 payload 中的字符串 | **仅追踪关联** | 见 §7；不代表幂等/去重/一次性 |
| `target` | 回显 `{x,y,heading}` 数值 | 确定性目标值 | 便于集成测试与后续验证层比对 |

### 5.3 已决策项（逐条）

- **是否含版本字段：** 含，使用独立字段 `output_version`（不复用 `contract_version`）。
- **是否回显 `intent_id`：** 回显。**明确：它只是追踪关联字段，不代表幂等、去重或 exactly-once 保证。**
- **`status`/`action`/`target`/`execution_mode` 名称：** 如上表冻结。
- **目标数值是否按输入值返回：** 是，**原样回显**已通过 S8 的有限数值（不重算、不四舍五入、不规范化 heading）。
- **输出 JSON 是否拒绝 NaN/Infinity：** 是——Stub 输入已要求有限数值（S8），输出只回显有限值，故输出必为标准 JSON（不含 NaN/Infinity）。
- **集成测试如何解析与验证输出：** 由 `HostClient` 收到 `Response.output`（字符串）后，测试用 `json.loads` 解析并按上表字段断言（见 §9）。

### 5.4 明确排除的字段（防止暗示真实执行）

Stub 输出 **不包含**：`request_id`（Invoker 签名无此参数，见 §7.4）、车辆位姿/定位结果、`arrived`/`located` 等到达事实、时间戳、随机量、物理速度/加速度/力矩。输出**必须**能从 `execution_mode="simulation"` 与 `status="stub_completed"` 判定为模拟。

---

## 6. 错误语义（M1-04B0-D4）

### 6.1 五类结果（冻结）

| # | 类别 | 发生层 | 是否进入 Runtime 提交路径 | 预期 Host response | 预期 `error.code`（仅现有支持者） | 测试应断言的字段 | 不保证 |
|---|---|---|---|---|---|---|---|
| 1 | IPC envelope 校验失败 | L1（Host `ValidateRequestObject`，`kernel_host.cpp:266`） | **否**（提交前拒绝） | `accepted=false`，`submission_status=null`，`observation_status=null`，`execution_status=null`，`output=null` | `missing-field`/`invalid-field`/`unsupported-version`/`unsupported-type`/`invalid-request-id`/`payload-too-large`/`malformed-json`/`oversize-line` | `accepted, error.code, output` | 与 Capability 执行失败**不等价** |
| 2 | Capability 不存在 | L2/执行（Host 执行层） | **是**（adapter 在 Run 前判定） | `accepted=true`，`submission_status=failed`，`observation_status=failure`，`execution_status=null`，`output=null` | `capability-not-found` | `accepted, submission_status, observation_status, execution_status, output, error.code` | — |
| 3 | Stub payload 无效（S 失败） | L2（Stub invoker 内） | **是**（Submit 成功、Run 执行、Invoker 抛异常） | `accepted=true`，`submission_status=failed`，`observation_status=failure`，`execution_status="failed"`，`output=null` | `capability-invocation-failed` | `accepted, submission_status, observation_status, execution_status, output, error.code` | 不得返回正常成功输出；**不得**期望 `invalid-field` |
| 4 | Stub 执行内部失败 | L3（Stub invoker 抛异常） | **是** | 同 #3 | `capability-invocation-failed` | 同 #3 | 无更细分类（保留粗粒度） |
| 5 | Stub 正常完成 | L3 | **是**（正式授权 + Runtime 提交路径） | `accepted=true`，`submission_status=completed`，`observation_status=success`，`execution_status="completed"`，`output=<§5 JSON>` | `null` | `accepted, submission_status, observation_status, execution_status, output, error` | 不得表述为真实车辆执行 |

**关于 #3/#4 的 `execution_status="failed"`：** 源码可推导——`Runtime::Run` 在任务失败时**仍**将失败结果写入 `invocationResults_`（`runtime.cpp:219-223`），Host 随后**无条件**读取 `GetInvocationResult`（`kernel_host.cpp:413-418`）并映射为 `"failed"`（`:356-370`）。此点**建议由 M1-04B 测试断言确认**（本次未运行测试）。对比 #2：`capability-not-found` 在 adapter 内 `Run` 之前返回，`invocationResults_` 无该条目 → `execution_status=null`（与既有测试 `test_kernel_host.py:133` 一致，`CONFIRMED`）。

### 6.2 冻结约束

- **不修改现有 IPC 错误码**；**不为更细的 Stub 错误分类改动 Agent-Kernel**。
- 现有 Invoker 接口**只能**返回字符串或经异常表示失败（`capability_binding.h:36`），**不能**直接返回结构化错误码。
- 若某更细错误类别（如“payload 契约非法”）无法由现有机制表达，则**保留较粗粒度**（归入 `capability-invocation-failed`），并在 §11 记录。

---

## 7. 请求 ID 与能力名称规则（M1-04B0-D5）

1. **`AgentIntent.intent_id` 保留在 payload 内**（字段 `intent_id`），不进 IPC envelope 字段。
2. **IPC `request_id` 由请求构造方提供**（构造 `vln.ipc.envelope.Request` 时给出，`envelope.py:132-136`）；**无自动生成**（`CONFIRMED`，`envelope.py` 无生成逻辑）。
3. **两者语义不同，不得混用**：`intent_id` 标识一次语义意图；`request_id` 是 IPC 关联标识。
4. **不声称机制强制二者字符串不同**：源码中**没有**任何强制 `request_id != intent_id` 的检查（`CONFIRMED`）。二者分离是**语义约定**，非机制保证。测试仅断言二者**各自独立往返**，不断言“被强制不同”。
5. **`capability_id` 必须与 `AgentIntent.action` 一致**，当前唯一取值为 `"parking.move"`（`agent_intent.py:49`）。
6. **不引入动态 Capability 注册机制**（无 action→capability 映射）。
7. **不承诺**幂等、去重、恰好一次执行、失败自动重试。
8. **不修改既有 IPC envelope 字段**。
9. **`request_id` 不可被 Stub 输出回显**：`CapabilityInvoker` 签名只接收 `payload`（`capability_binding.h:36`），invoker 无法获得 IPC `request_id`；`request_id` 由 envelope 响应层承载。故 §5 输出**不含** `request_id`。

---

## 8. 最小实现范围（M1-04B0-D6）

> 本节仅为设计；**不得实际修改**下列功能文件。

### 8.1 `runtime_host/kernel_host.cpp`

- **计划变更点：**
  1. 新增常量 `kParkingCapabilityId = "parking.move"`（与 `kTestCapabilityId` 并列，`:90` 附近）。
  2. 在 `ExecuteViaKernel` 内、紧邻 `test.echo` 注册处（`:391-395` 之后）新增 `runtime->RegisterCapability(kParkingCapabilityId, <provider>, <parking stub invoker>)`。
  3. `parking` stub invoker：对 `payload` 执行 §4.2 的 S1–S8 校验；通过则返回 §5.1 的确定性 JSON；失败则**抛异常**（→ 现有 `capability-invocation-failed`）。
- **为什么必需：** `parking.move` 当前未注册（`CONFIRMED`）；Host 是唯一拥有 Runtime 的进程。
- **可复用接口：** `Runtime::RegisterCapability`（`runtime.h:109`）；`IssueRuntimeExecutionAuthority`（`kernel_host.cpp:399`）；`Port().Submit/Observe`（`:406-408`）；`GetInvocationResult`（`:414`）；现有 `IsNonBlank`（`:160`）；nlohmann（已 `#include`，`:50`）。**不改动** 提交/观察/结果/响应路径。
- **相关测试：** §9 A/B/C。
- **风险与防护：**
  - *风险*：C++ S 子集与 Python 权威契约漂移。
  - *防护*：S 明确为 **v1 严格子集**（§4.2）；新增一条“**用 Python `to_payload()` 产出的真实 payload 驱动 Stub 成功**”的集成用例（§9 A），作为两侧一致性的活证据；失败时 fail-closed（不返回成功）。
- **不改变** 现有 IPC 请求/响应格式、错误码、协议常量。

### 8.2 `tests/integration/test_kernel_host.py`

- **计划变更点：** 新增 `parking.move` 正常执行用例（§9 A）、非法 payload 失败用例（§9 B 的“C++ Stub 子集”部分）、失败映射断言（§9 C）、`test.echo` 兼容性回归（§9 D）。
- **为什么必需：** 证明经**正式授权 Runtime 提交路径**执行，而非绕过 Runtime 直调 Invoker。
- **可复用接口：** `client` fixture（`:57-64`）、`_kernel_host_command()`（`VLN_KERNEL_HOST_EXE`，缺失则 skip，`:45-54`）、`HostClient`、`Request`。
- **风险与防护：** 依赖外部预编译 `kernel_host` → 通过 `VLN_KERNEL_HOST_EXE` 提供，缺失时照既有约定 **skip 而非失败**（`:47-50`）。

### 8.3 其他文件

- **本阶段无必需新增。** 特别声明：
  - **不修改** Agent-Kernel（`CONFIRMED` 无需改：注册 API 与授权工厂在基线即可用，`docs/AGENT_KERNEL_SNAPSHOT.md:50-57`）。
  - **不修改** `AgentIntent` v1 契约与实现。
  - **不修改** IPC envelope 契约。
  - Python 侧“意图→`Request` 组装”辅助（若需要）不是 M1-04B 的必需项：测试可直接构造 `Request`；此类适配器归 M1-05。

---

## 9. 测试与验收矩阵（M1-04B0-D7）

> 本阶段只冻结测试设计，**不运行测试**。测试位置默认 `tests/integration/test_kernel_host.py`（真实 Kernel Host，复用 `client` fixture）；“Python 侧”用例默认 `tests/vln/test_intent.py`（已存在，可复用）。

### A. 正常执行（真实 Kernel Host）

| 用例 | 输入 | 预期响应字段 | 断言内容 | 验收标准 |
|---|---|---|---|---|
| A1 `parking.move` 正常执行 | `capability_id="parking.move"`，payload = 由 `AgentIntent(...).to_payload()` 生成（合法）；`request_id` 由测试提供 | `host_kind="kernel"`，`accepted=true`，`submission_status="completed"`，`observation_status="success"`，`execution_status="completed"`，`output`=JSON，`error=null` | 解析 `output` 为 JSON；断言 `output_version=="1"`、`status=="stub_completed"`、`execution_mode=="simulation"`、`action=="parking.move"`、`intent_id` 回显一致、`target` 与输入数值一致 | 全字段符合 §5；`ok is True` |
| A2 确定性 | 同一合法 payload 连发两次（不同 `request_id`） | 同上 | 两次 `output` **字符串相等** | 确定性成立 |
| A3 使用真实 Host | 同上 | `host_kind=="kernel"` | 断言 **不使用** `stub_host.py`（`host_kind != "stub"`） | 证明真实 Kernel Host |

### B. 输入失败

**B-1 Python 侧拦截（在 `tests/vln/test_intent.py` 或新增适配测试内断言）：**
| 用例 | 输入 | 断言 |
|---|---|---|
| 非法 JSON / 根非 object | `AgentIntent.from_payload("{not json")` 等 | 抛 `AgentIntentParseError` |
| 缺失必需字段 / 未知字段 | 缺失或多余键 | 抛 `AgentIntentValidationError` |
| 错误版本 / 未知 action | `contract_version=1` 或 `"2"`；`action="parking.stop"` | 抛 `AgentIntentValidationError` |
| 数值类型错 / bool 作数值 | `x=true`、`x="1"` | 抛 `AgentIntentValidationError` |
| NaN / Infinity | `x=NaN` 等（构造或解析） | 构造端 `AgentIntentValidationError`；解析端 `AgentIntentParseError` |
| 空白 / 超长 `intent_id` | `""`、`"   "`、129 字符 | 抛 `AgentIntentValidationError` |

> 说明：**不得**要求一个非法 `AgentIntent` 经正常 Python API 序列化后能成功发送——非法输入应在 Python 侧被阻止。

**B-2 直构 Host IPC 请求，验证 C++ Stub 防御性校验（`tests/integration/test_kernel_host.py`，用 `client.request_line(...)` 直发原始行）：**
| 用例 | 输入（`capability_id="parking.move"`） | 预期响应 | 断言 |
|---|---|---|---|
| 非法 JSON | `payload` 为非法 JSON 字符串（如 `"{nope"`） | `accepted=true`，`submission_status="failed"`，`observation_status="failure"`，`output=null`，`error.code="capability-invocation-failed"` | S1 生效；无假成功 |
| 根非 object | `payload='"[1,2]"'` | 同上 | S2 生效 |
| 缺失/未知字段 | 缺 `action`；或含未知顶层键 | 同上 | S3 生效（fail-closed） |
| 错误版本 / 未知 action | `contract_version:"2"`；`action:"parking.stop"` | 同上 | S4/S5 生效 |
| `target` 键集合错 | 缺 `heading`；或含未知 `target` 键 | 同上 | S7 生效 |
| 数值类型错 / bool | `x:true`；`x:"1"`；`x:null` | 同上 | S8 生效（nlohmann `is_number()` 不含 bool/null） |
| `heading` 非有限 | `heading:NaN`（若可经原始行表达） | 同上 | S8 生效 |
| `intent_id` 空白 / 非字符串 | `intent_id:"   "`；`intent_id:1` | 同上 | S6 生效 |
| 空 payload | `payload:""` | `accepted=false`，`error.code="invalid-field"` | **L1**（envelope）拒绝，非 L2/L3（§6.1 #1） |

> 注：B-2 用例中“`intent_id` 长度 >128 但非空白”**不被** Stub 拒绝（§4.3 限制 1），应记录为**已知限制**，不作为失败用例断言（除非负责人裁决要求在 C++ 侧也强制，届时需在评审中确认，见 §11）。

### C. 执行失败

| 用例 | 输入 | 预期响应 | 断言 |
|---|---|---|---|
| Stub 校验失败不返回成功 | 见 B-2 任一 | `submission_status="failed"`，`output=null` | 无伪造成功输出 |
| Invoker 异常映射 | B-2 用例（Stub 以异常表示失败） | `error.code="capability-invocation-failed"`，`execution_status="failed"` | 现有失败语义（源码推导，测试确认） |
| 未注册 Capability | `capability_id="parking.stop"`（未注册名） | `accepted=true`，`submission_status="failed"`，`execution_status=null`，`error.code="capability-not-found"` | 复用既有语义（`test_kernel_host.py:119-137`） |

### D. 兼容性

| 用例 | 断言 |
|---|---|
| `test.echo` 保持原行为 | 既有 `test_test_echo_runs_through_real_kernel` 等仍通过；`output=="[kernel-echo]:"+payload` |
| IPC envelope 字段不变 | 响应仍为 9 字段（`kernel_host.cpp:171-185`）；无新增/删除字段 |
| `HostClient` 解析不受影响 | 既有 client 测试与集成测试不变 |
| 不改 Agent-Kernel / AgentIntent v1 / envelope 契约 | 由 §8.3 的“无其他改动”保证 |

### E. 授权与执行路径

| 用例/结构性证据 | 断言 |
|---|---|
| 结构性：Stub 注册在 Runtime 上，Host 经 `IssueRuntimeExecutionAuthority`→`Port().Submit/Observe` 执行（`kernel_host.cpp:391-409`） | 响应带真实 `execution_status`（"completed"/"failed"），**区别于** stub host 的 `null` |
| E1 | `parking.move` 成功响应 `execution_status=="completed"` 且 `host_kind=="kernel"` → 证明经真实 Runtime 提交，而非绕过 Runtime 直调 Invoker（直调不会产生 `GetInvocationResult` 的 `execution_status`） |

---

## 10. 明确不在本阶段范围内的事项

- 实现 `parking.move`、修改 `kernel_host.cpp`、运行测试/构建。
- 模型接入与输出适配（`vln.vlm`，M1-05）。
- 结果验证与重新规划（`vln.verify`，M1-06）。
- 真实车辆/执行机构、路径规划、碰撞检查、地图边界。
- Agent-Kernel 并发/生命周期/取消/安全治理。
- 修改 AgentIntent v1、IPC envelope、协议常量或错误码。
- 把 `Agent-Kernel/` 转为 submodule。
- 为 M1-03B0/M1-03B1 补写接受记录（须经负责人确认后另立任务）。

---

## 11. 未决问题

**（a）阻止设计冻结的问题：无。** D1–D7 均给出可执行决策；M1-04B 可在评审通过后直接编码。

**（b）建议由项目负责人在评审时裁决的问题：**
1. **C++ Stub 是否对未知字段 fail-closed（S3/S7）**：本文档决策为 **是**（安全优先，且为 v1 严格子集）。若负责人认为 C++ 应更宽松（忽略未知字段），需相应放宽 S3/S7。
2. **`intent_id` ≤128 是否也需在 C++ 侧强制**：本文档决策为 **否**（长度权威在 Python，避免第二语义源），并记录为限制（§4.3-1）。
3. **输出契约字段名与 `output_version` 的引入**：本文档冻结 §5.1；如验证层（M1-06）希望不同命名，应在评审时统一。
4. **`execution_status="failed"`（#3/#4）**：本文档据源码推导为 `"failed"` 并建议 M1-04B 测试确认；若实测为 `null`，以实测为准修正本表。

> 上述四项的负责人确认结果见 §15（C1–C4，均为 `APPROVED_BY_OWNER`）。

**（c）不属于 M1-04B0 的问题：**
- Agent-Kernel 授权边界的类型级强度（`RuntimePublicApiAdapter` 仍有公开构造、`Runtime::Run` 仍可达）——既有已知限制，不在本任务处理。
- 并发/取消/超时语义。
- 真实模型与真实车辆。

---

## 12. 设计冻结条件

满足以下全部条件后，本设计视为**可冻结**（在独立评审 + 负责人确认后，状态方可改为 `ACCEPTED`）：

1. D1–D7 决策被独立评审（GLM-5.3）审阅并接受。
2. §11(b) 的四项裁决明确。
3. 确认 `AgentIntent v1` 作为 M1-04B 输入基线（见 §13 基线状态）。
4. 确认 M1-04B 改动范围**仅**为 `runtime_host/kernel_host.cpp` 与 `tests/integration/test_kernel_host.py`（不新增其他功能文件；不改 Agent-Kernel/AgentIntent/envelope）。
5. §9 测试矩阵（A–E）被接受为 M1-04B 验收标准。

> 上述条件已满足：独立评审结论为 `M1-04B0_ACCEPTED_WITH_NOTES`（无阻断项），负责人确认结果见 §15（C1–C6 全部获批）。故本文档状态由 `M1-04B0_READY_FOR_REVIEW` 更新为 `M1-04B0_ACCEPTED`。

---

## 13. M1-03B0 / M1-03B1 基线状态

本次只读复核结果（区分五类证据）：

| 项目 | 当前文档/代码状态（`CONFIRMED`） | 契约文本存在 | 实现代码存在 | 历史报告声称通过 | 独立评审报告落盘 | 正式接受记录 | M1-04B0 的处理 |
|---|---|---|---|---|---|---|---|
| M1-03B0 AgentIntent v1 决策 | `docs/decisions/M1-03B0_AGENT_INTENT_V1_DECISIONS.md`，自述状态 `M1-03B0_READY_FOR_REVIEW`（`:3,:421`） | ✅ | —（决策文档不含实现） | 报告声称 `M1-03B0-C_ACCEPTED` | ❌ 文档自述“不代表已通过独立评审” | ❌ 未见 | **作为拟用输入契约**；不宣称其接受状态已被证明 |
| M1-03B1 AgentIntent 实现 | `src/vln/intent/agent_intent.py`、`src/vln/intent/__init__.py`、`tests/vln/test_intent.py` 均存在（工作区未跟踪） | ✅（v1 契约） | ✅ | 报告声称 `M1-03B1_ACCEPTED` | ❌ 未见 | ❌ 未见（`grep M1-03B1_ACCEPTED` 无命中） | **作为拟用输入实现**；不宣称其接受状态已被证明 |
| M1-02B（HostClient 无重试） | `.gitignore`、`src/vln/client/host_client.py`、`src/vln/ipc/errors.py`、`tests/vln/test_ipc_client.py` 为工作区 `M` | — | ✅ | — | ❌ 未见 | ❌ 未见 | 作为既有实现使用 |
| M1-03A 调查记录 | `docs/M1-03A …Interface Baseline.txt` 等（未跟踪） | ✅（报告） | — | — | — | — | 仅作参考 |
| M1-04A 调查+评审 | `docs/M1-04A …本地只读调查报告.txt`（已落盘） | ✅（报告） | — | 报告声称 `M1-04A_ACCEPTED` | ❌ 未见独立评审文件 | ❌ 未见 | 其事实性结论已在本次只读复核中**独立复现**（见 §2） |

**处理规则遵守声明：** 未伪造任何接受记录；未把 `READY_FOR_REVIEW` 改写为 `ACCEPTED`；未因记录缺口重做或修改 M1-03B0/M1-03B1 文件；本文档对既有报告结论标注为 `报告声称`，仅将本次只读复核可复现的事实标为 `CONFIRMED`。

**建议（供负责人）：** 由于 `M1-03B0`/`M1-03B1` 缺少落盘的正式接受记录，建议项目负责人**明确确认** `AgentIntent v1` 契约与其现有实现（`src/vln/intent/`）是否继续作为 M1-04B 的输入基线；确认后如需补记录，应另立独立任务，不在本任务内进行。

---

## 14. 最终结论

**`M1-04B0_ACCEPTED`**

- 已冻结：输入契约（§3）、校验责任（§4）、输出契约（§5）、错误语义（§6）、请求 ID/能力名规则（§7）、最小实现范围（§8）、测试验收矩阵（§9）。
- 独立评审结论：`M1-04B0_ACCEPTED_WITH_NOTES`（无阻断项）。
- 负责人确认：C1–C6 全部按建议获批（`APPROVED_BY_OWNER`），见 §15。
- 明确限制：Host 不解析 payload（§3.2）；Stub 为防御性子集、不产生 IPC 层 `invalid-field`、不强制 `intent_id` 长度与 heading 范围（§4.3）。
- 本状态表示**设计已通过独立评审并经负责人确认**；不代表 `parking.move` 已实现或泊车链路可运行，也不代表已获准开始 M1-04B 编码（准入状态见 §15）。

---

## 15. 负责人确认记录（M1-04B0-C）

**记录时间：** 2026-10-12
**独立评审结论：** `M1-04B0_ACCEPTED_WITH_NOTES`（无阻断问题）。评审报告**未在本仓库落盘**，该结论来自对话提供的评审结果（证据等级见 §13）。
**负责人决定：** C1–C6 全部按本文档建议决策批准（指令：`C1-C6按照建议决策`），并授权将确认结果写入本文档。

| 编号 | 决策事项 | 负责人决定（决策 ID） | 状态 |
|---|---|---|---|
| C1（H1） | C++ Stub 对未知字段 fail-closed（根与 `target` 精确键集合；§4.2 S3/S7） | `APPROVE_STRICT_UNKNOWN_FIELD_REJECTION` | `APPROVED_BY_OWNER` |
| C2（H2） | `intent_id` ≤128 长度权威在 Python，C++ 不重复实施（记为防御子集限制；§4.3-1） | `APPROVE_PYTHON_AUTHORITATIVE_LENGTH_VALIDATION` | `APPROVED_BY_OWNER` |
| C3（H3） | Stub 输出契约（独立 `output_version="1"` + `status`/`execution_mode`/`action`/`intent_id`/`target`；§5） | `APPROVE_PARKING_MOVE_STUB_OUTPUT_V1` | `APPROVED_BY_OWNER` |
| C4（H4） | 失败语义先按源码静态推导实现（预期 `execution_status="failed"` / `capability-invocation-failed`），运行时验证留 M1-04B | `APPROVE_FAILURE_MAPPING_PENDING_M1_04B_TESTS` | `APPROVED_BY_OWNER` |
| C5 | 以 `AgentIntent v1` 作为 M1-04B 输入基线（不宣称历史正式接受记录已落盘，不补造记录） | `APPROVE_AGENT_INTENT_V1_AS_M1_04B_BASELINE` | `APPROVED_BY_OWNER` |
| C6 | M1-04B 实现范围仅 `runtime_host/kernel_host.cpp` 与 `tests/integration/test_kernel_host.py` | `APPROVE_M1_04B_TWO_FILE_SCOPE` | `APPROVED_BY_OWNER` |

**批准范围界定：**
- 上述批准**仅限**本文档的设计决策内容；**不改变** `AgentIntent v1` 契约、IPC envelope、错误码或协议常量。
- C6 的批准是**实现文件范围**的批准；**不等同于**授权开始 M1-04B 编码（负责人批准决策 ≠ 授权修改代码）。

**准入状态：** `M1_04B_READY_FOR_EXPLICIT_IMPLEMENTATION_AUTHORIZATION`（准入条件满足；仍**未**获准开始实现——需负责人另行明确授权 M1-04B）。

**本次记录范围：** 仅更新本文档的状态标记与决策记录；**未**改动 `AgentIntent v1`、IPC envelope、`runtime_host/kernel_host.cpp`、`tests/integration/test_kernel_host.py`、M1-03B0/M1-03B1 或任何其他文件。
