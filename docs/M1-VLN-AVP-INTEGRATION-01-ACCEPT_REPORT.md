# M1-VLN-AVP-INTEGRATION-01-ACCEPT — 验收报告

- 任务：`M1-VLN-AVP-INTEGRATION-01-ACCEPT`
- 目标：在不重新构建 Host、不破坏既有工作区的前提下，取得可独立复核的直接证据，证明
  VLN 功能链路能通过**真实 Agent-Kernel Host** 执行 `parking.move` Stub，并将实际执行结果返回
  VLN Python 侧。重点验收层级为 **L3**。
- 执行者（qoder）执行时间：2026-10-15 22:56 – 23:00 (+08:00)
- 证据目录：`/tmp/vln-m1-integration-01-accept/`
- 最终裁决：**`ACCEPTED_WITH_NOTES`**

> 本报告只陈述实际执行过的命令及其原始输出。所有未经实际执行验证的结论均明确标注为
> `NOT_VERIFIED`。本报告不使用任何模型推理结果，也不含任何秘密。

---

## 1. 执行摘要与最终裁决

### 1.1 核心结论（均有直接证据）

1. **真实 Host 集成实际运行** — 已确认并获得证据。真实 Host 可执行文件
   `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host` 被 pytest 子进程通过 `execve` 启动
   （strace 证据），并以独立子进程方式跨进程通信（`/proc/<pid>/exe` 证据）。
2. **`parking.move` Stub 经过了正式 Runtime 执行路径** — 已确认。响应中
   `execution_status:"completed"` 来源于 Kernel 的 per-invocation `ak::ExecutionResult`
   （`Runtime::GetInvocationResult`），只有经 `Runtime::Run` 执行过 Capability 才可能存在。
3. **实际执行结果返回 VLN Python 侧** — 已确认。`parking.move` Stub 输出
   （`status:"stub_completed"`、`execution_mode:"simulation"`、回显 `intent_id`/`target`）经 Host IPC
   响应回到 Python `Response`，并被 `ResponseFeedbackEncoder` 编码进入下一轮模型输入。
4. **失败关闭得到直接测试证据** — 已确认。非法模型输出时 Host 构造/调用次数为 0；未注册
   Capability、非法 Stub Payload、协议非法、空白 Payload 均返回失败而非伪造成功。
5. **未修改任何生产代码、配置、依赖或模型资产**（见 §9）。
6. **未重新构建 Host，未替换/覆盖二进制**（见 §4、§9）。

### 1.2 最终裁决

**`ACCEPTED_WITH_NOTES`**

理由：本次范围内的核心验收目标（L3 真实 Host 集成、正式 Runtime 路径、结果回传 Python 侧、
失败关闭）均有**直接证据**，无未解决的阻断。同时存在若干**已明确披露、不会推翻核心结论**的
限制（见 §10），故不判定为无保留 `ACCEPTED`。

`ACCEPTED_WITH_NOTES` 不是 `REJECTED`：本任务未取得任何"关键契约或失败关闭行为不符合要求"的
直接证据；相反，失败关闭与停止原因区分均通过测试。也不是 `BLOCKED`：核心验证已完成。

`L4`（真实模型单轮推理）与 `L5`（真实模型多轮闭环）**不属于**本次 Host 验收自动验收范围，
按 §6 规则标记为 `NOT_VERIFIED`（未实际执行）——见 §10。

---

## 2. 实际工作区、HEAD、分支和初始状态

以下为**执行前只读基线**（Phase A，2026-10-15 会话开始时核验）：

| 项目 | 值 |
|---|---|
| 当前工作目录 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| 仓库根目录 | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel`） |
| 分支 | `main` |
| HEAD 完整哈希 | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| 上游跟踪 | `origin/main` |
| 操作系统 | Ubuntu 22.04.5 LTS (jammy)，Linux 6.8.0-79-generic，x86_64 |
| Python 解释器 | `/home/gaosong/anaconda3/bin/python`（Python 3.13.5，pytest 8.3.4） |
| `git status --short` 条目数 | 56 |

初始 `git status --short` 摘要（完整清单见 §9）：

- **已跟踪且已修改（8 个，均为本任务之前既有）**：
  `.gitignore`、`pyproject.toml`、`runtime_host/kernel_host.cpp`、`src/vln/client/__init__.py`、
  `src/vln/client/host_client.py`、`src/vln/ipc/errors.py`、
  `tests/integration/test_kernel_host.py`、`tests/vln/test_ipc_client.py`。
- **未跟踪（48 个目录/文件）**：`Agent-Kernel/`（本地纯源码快照，无内嵌 `.git`）、`docs/` 下大量
  阶段报告、`src/vln/{app,observation,pipeline}.py`、`src/vln/intent/`、`src/vln/vlm/`、
  新增测试 `tests/integration/test_vln_loop_e2e.py`、`tests/vln/test_{intent,model_output,observation,pipeline,request_builder,vlm_model_client,zdtaichu_backend,zdtaichu_client}.py` 等。

**初始环境变量核验**：未发现 `VLN_*` / `KERNEL_*` / `AK_*` 类环境变量已存在于当前环境
（`env` 过滤结果为空）。因此真实 Host 测试所需的 `VLN_KERNEL_HOST_EXE` 在初始状态下**未设置**，
测试默认走 skip 分支（见 §5）。

---

## 3. 授权范围及执行遵循情况

已批准权限与本任务实际操作对照：

| 授权项 | 本任务是否使用 | 说明 |
|---|---|---|
| 1. 只读核验 | ✅ 使用 | Phase A 全部只读 |
| 2. 真实 Host 集成测试 | ✅ 使用 | `test_kernel_host.py`、`test_vln_loop_e2e.py` |
| 3. Stub Host 测试 | ✅ 使用 | `test_stub_host.py` |
| 4. 单次命令/进程内临时环境变量 | ✅ 使用 | 仅以 `VAR=value cmd` 前缀形式设置 `VLN_KERNEL_HOST_EXE`；未写入任何持久配置 |
| 5. 新建验收证据文件 | ✅ 使用 | 证据日志建于 `/tmp/vln-m1-integration-01-accept/`；本报告目标路径此前不存在（已核验） |
| 6. 修改生产代码/配置 | ❌ 未使用 | 无需修改（无阻断，见 §9） |
| 7. 安装依赖/下载模型 | ❌ 未使用 | 现有环境足以运行全部相关测试 |

**明确禁止项 — 重新构建 Host**：**未执行**。全流程未调用 CMake / make / 编译器；未生成或
覆盖任何二进制。§4 的兼容性判断完全基于对**既有二进制**的只读核验（`file`、`sha256sum`、
`ldd`、`strings`、符号、mtime），未通过重新构建达成交付。（见 §4.4 对"二进制是否与当前源码一致"
的**免重构**佐证。）

**其他约束遵循**：

- 未执行 `git reset --hard`、`git clean`、`git push --force` 或任何历史改写。
- 未覆盖任何既有报告、源码、配置、用户文件（本报告为新文件，创建前已确认不存在）。
- 未使用 `git add .` / `git add -A`；未执行任何 `git add` / `commit` / `push`。
- 未清理任何测试前已存在的未跟踪文件。
- 未修改或删除 `Agent-Kernel/` 内容。
- 未向独立 Agent-Kernel 上游推送任何内容。

---

## 4. Host 二进制身份、来源和兼容性证据

### 4.1 实际使用的 Host 可执行文件

| 项目 | 值 |
|---|---|
| 路径 | `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host` |
| 类型 | ELF 64-bit LSB pie executable, x86-64, dynamically linked, not stripped |
| 大小 | 367160 字节 |
| SHA-256 | `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c` |
| BuildID | `62afc357607218fc4e5e681e349e7b994aa06132` |
| mtime | 2026-10-12 22:50:21 +0800 |
| 动态依赖 | `libstdc++.so.6`、`libgcc_s.so.1`、`libc.so.6`、`libm.so.6`、`ld-linux-x86-64.so.2`（无缺失依赖） |

### 4.2 来源与构建信息（来自 CMake 构建目录，只读）

`/home/gaosong/Agentic_Program/m1-04b-build/CMakeCache.txt`：

```
CMAKE_HOME_DIRECTORY:INTERNAL=/home/gaosong/Agentic_Program/VLN-AVP/runtime_host
vln_avp_kernel_host_SOURCE_DIR:STATIC=/home/gaosong/Agentic_Program/VLN-AVP/runtime_host
AGENT_KERNEL_SOURCE_DIR:UNINITIALIZED=/home/gaosong/Agentic_Program/VLN-AVP/Agent-Kernel
agent-kernel_SOURCE_DIR:STATIC=/home/gaosong/Agentic_Program/VLN-AVP/Agent-Kernel
```

即：该二进制由**本仓库** `runtime_host/kernel_host.cpp` 与**本仓库内 vendored** 的
`Agent-Kernel/` 源码构建，构建目录在仓库之外（`m1-04b-build/`），符合 `runtime_host/README.md`
所述的"out-of-repo build artifact"约定。

### 4.3 二进制与当前源码一致性的证据（免重构佐证）

- **符号证据**：`strings`/符号表显示二进制包含本源码特有的符号：
  - `ak::runtime_integration::IssueRuntimeExecutionAuthority(ak::runtime::Runtime&)`
  - `ak::runtime::Runtime::GetInvocationResult(std::string const&)`（含 `.cold` 变体）
  - `ak::ExecutionResult` 相关符号
  - 常量：`parking.move`、`vln.parking.stub`、`stub_completed`、`simulation`
  - 全部 S1–S8 校验文本（如 `parking.move stub: payload is not valid JSON` 等）——这些字符串与
    `runtime_host/kernel_host.cpp` 第 214–283 行逐条对应。
- **对照旧二进制**：`/home/gaosong/Agentic_Program/m1-02a-build/kernel_host` 中
  `parking.move`/`stub_completed` 字符串**出现 0 次**，且与 m1-04b 二进制 `cmp` 结果为 `DIFFERENT`，
  说明本次使用的确为包含 `parking.move` Stub 的 M1-04B 构建，而非旧构建。
- **mtime 证据**：`kernel_host.cpp.o` 编译产物 mtime = `2026-10-12 22:50:21`，
  晚于源文件 `runtime_host/kernel_host.cpp` mtime = `2026-10-12 22:49:04`。
- **无更新输入证据**：在 `runtime_host/` 与 `Agent-Kernel/` 下，**不存在**任何
  `.cpp/.hpp/.h/CMakeLists.txt` 文件的 mtime 晚于 `kernel_host.cpp.o`（`find -newer` 结果为空）。
  即：二进制相对其全部输入是**最新的**，无需重新构建。

> 结论：现有二进制可安全用于本次验收，**不需要重新构建 Host**。

### 4.4 现有测试确实调用"该真实 Host"而非 Fake/Stub 的确认

- 测试通过环境变量 `VLN_KERNEL_HOST_EXE` 定位二进制，测试内断言
  `response.host_kind == HostKind.KERNEL` 且 `!= HostKind.STUB`
  （`tests/integration/test_kernel_host.py:91`、`:119`、`:251-252`、`:331-332`、`:554-555`）。
- Stub Host（`runtime_host/stub_host.py`）报告 `host_kind = "stub"` 且 `execution_status = None`；
  真实 Host 报告 `host_kind = "kernel"` 且 `execution_status = "completed"`。二者可区分。
- `runtime_host/stub_host.py:55` 的 `SUPPORTED_CAPABILITIES = frozenset({"test.echo"})`
  表明 **Stub Host 不注册 `parking.move`**，因此 `parking.move` 的成功执行只能来自真实 Host。

---

## 5. 实际运行的命令、退出码、测试计数和跳过原因

所有命令的**工作目录**均为 `/home/gaosong/Agentic_Program/VLN-AVP`；**解释器**均为
`/home/gaosong/anaconda3/bin/python`（3.13.5，pytest 8.3.4）。

### 5.1 Phase C — Stub Host 测试

```bash
python -m pytest tests/integration/test_stub_host.py -v -p no:cacheprovider
```
- 退出码：`0`
- 结果：**10 passed**
- Host 类型：**TEST-ONLY STUB**（`runtime_host/stub_host.py`，`sys.executable` 启动）
- 是否实际执行 `parking.move`：**否**（该 stub 仅注册 `test.echo`；`parking.move` 会得到
  `capability-not-found`）
- 是否把执行结果真实返回 Python 侧：是（`test.echo` 的 `[stub-echo]:...` 返回并通过断言）
- 日志：`/tmp/vln-m1-integration-01-accept/phaseC_stub_host.log`

### 5.2 Phase D — 真实 Host 集成测试

命令（环境变量仅作用于该单次命令）：

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest tests/integration/test_kernel_host.py -v -p no:cacheprovider
```
- 退出码：`0`，结果：**49 passed**（含 13 个纯 Python `AgentIntent` 拒绝用例 + 36 个依赖真实 Host 的用例）
- 日志：`/tmp/vln-m1-integration-01-accept/phaseD_test_kernel_host.log`

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest tests/integration/test_vln_loop_e2e.py -v -p no:cacheprovider
```
- 退出码：`0`，结果：**3 passed**
- 日志：`/tmp/vln-m1-integration-01-accept/phaseD_test_vln_loop_e2e.log`

### 5.3 全量回归

```bash
# 环境变量未设置
python -m pytest -q -p no:cacheprovider -rs
# 环境变量已设置
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest -q -p no:cacheprovider -rs
```

| 场景 | 结果 | 退出码 | 日志 |
|---|---|---|---|
| 环境变量未设置 | **314 passed, 39 skipped** | 0 | `phaseC_fullsuite_env_unset.log` |
| 环境变量已设置 | **353 passed** | 0 | `phaseD_fullsuite_env_set.log` |

- **跳过原因**（仅出现在未设置场景）：`VLN_KERNEL_HOST_EXE is not set; build kernel_host
  (see runtime_host/README.md)`。共 39 个跳过 = 36 个依赖真实 Host 的 `test_kernel_host.py`
  用例 + 3 个 `test_vln_loop_e2e.py` 用例。314 + 39 = 353，与设置场景一致，无失败、无错误。
- 无 `xfail`、无静默跳过、无失败用例被隐藏。

### 5.4 测试副作用评估

- 集成测试通过 `subprocess.Popen` 启动子进程并以 stdin/stdout/stderr 管道通信，**不修改共享数据、
  不写持久配置、不连接外部服务**。
- `test_ipc_client.py` 使用 pytest `tmp_path` 生成一次性 fake host 脚本（写入系统临时目录），
  不污染仓库。
- 全程 `-p no:cacheprovider`，未写 `.pytest_cache`；仓库内无今日（10-15）新增/修改文件（见 §9）。

---

## 6. 真实 Host 身份与跨进程执行证据

### 6.1 手动实时 Smoke（二进制可用性）

```bash
printf '%s\n' '{"protocol_version":"1","request_id":"smoke-1","type":"submit","capability_id":"parking.move","payload":"{\"contract_version\":\"1\",\"intent_id\":\"intent-smoke\",\"action\":\"parking.move\",\"target\":{\"x\":1.5,\"y\":-2.25,\"heading\":0.5}}"}' \
  | /home/gaosong/Agentic_Program/m1-04b-build/kernel_host
```
实际输出：
```
kernel-host: ready (kernel host; real Agent-Kernel runtime integration)
{"protocol_version":"1","request_id":"smoke-1","host_kind":"kernel","accepted":true,"submission_status":"completed","observation_status":"success","execution_status":"completed","output":"{\"output_version\":\"1\",\"status\":\"stub_completed\",\"execution_mode\":\"simulation\",\"action\":\"parking.move\",\"intent_id\":\"intent-smoke\",\"target\":{\"x\":1.5,\"y\":-2.25,\"heading\":0.5}}","error":null}
kernel-host: stdin closed; exiting
```
（`kernel-host:` 前缀行均为 **stderr** 诊断；stdout 仅有协议响应。）

### 6.2 跨进程证据 — 子进程确实是该二进制

以 `HostClient` 启动 Host 后读取 `/proc/<child_pid>/exe`：

```
child PID: 2508279
child exe (via /proc): /home/gaosong/Agentic_Program/m1-04b-build/kernel_host
child cmdline: /home/gaosong/Agentic_Program/m1-04b-build/kernel_host
is same process as python? False
host_kind: kernel | accepted: True | submission: completed | observation: success | execution_status: completed
output: {"output_version":"1","status":"stub_completed","execution_mode":"simulation",...}
child alive after close: False
```
- 日志：`/tmp/vln-m1-integration-01-accept/phaseD_crossproc_proof.log`
- 证明：Python 侧与其 Host **不是同一进程**；子进程 exe 正是目标二进制；`close()` 后子进程被回收。

### 6.3 跨进程证据 — 测试进程 `execve` 了该二进制

对单个真实 Host 用例做 `strace -f -e trace=execve`：

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  strace -f -e trace=execve -o .../phaseD_strace_execve.log \
  python -m pytest "tests/integration/test_kernel_host.py::test_e2e_python_intent_roundtrip_through_real_host" -q -p no:cacheprovider
```
strace 日志关键行：
```
2508494 execve("/home/gaosong/Agentic_Program/m1-04b-build/kernel_host", ["/home/gaosong/Agentic_Program/m1"...], 0x26387b70 /* 89 vars */) = 0
```
- 日志：`/tmp/vln-m1-integration-01-accept/phaseD_strace_execve.log`
- 证明：pytest 进程树中确实**以 `execve` 启动了目标二进制**，而非在进程内直接调用 Python fake。
- 结论：请求经过**跨进程 IPC**（NDJSON over stdin/stdout）。

---

## 7. `parking.move` 从请求到 Stub 执行结果返回的完整证据链

### 7.1 源码链路（L1，契约与调用关系）

| 环节 | 文件 | 关键事实 |
|---|---|---|
| 模型边界 | `src/vln/vlm/model_client.py`、`zdtaichu_client.py` | `ModelClient.generate` 只返回原始文本，无 IPC 依赖 |
| 严格解析 | `src/vln/intent/model_output.py` | `parse_model_output` 拒绝非对象、缺字段、未知字段、非标准常量、重复键 |
| 意图契约 | `src/vln/intent/agent_intent.py` | `AgentIntent` v1，`action=="parking.move"`，`target` 严格 `{x,y,heading}` 有限数 |
| 请求桥接 | `src/vln/client/request_builder.py` | `capability_id <- intent.action`，`payload <- intent.to_payload()`，不重解析 |
| IPC 客户端 | `src/vln/client/host_client.py` | 单子进程 NDJSON，stdout 仅协议、stderr 诊断，无自动重试 |
| Host 执行 | `runtime_host/kernel_host.cpp` | `ExecuteViaKernel()` 见 §7.2 |
| 反馈编码 | `src/vln/observation.py` | `ResponseFeedbackEncoder` 把真实 `Response` 编码为确定性 JSON 文本 |

### 7.2 真实 Runtime 正式执行路径（L3/D2）

`runtime_host/kernel_host.cpp:503-580` `ExecuteViaKernel()`：

1. 每个请求创建一个 `ak::runtime::Runtime`（Runtime 为一次性生命周期）。
2. `runtime->RegisterCapability("parking.move", "vln.parking.stub", λ → RunParkingMoveStub(payload))`
   （第 513–516 行）——与 `test.echo` 一样仅通过同一提交/观测路径到达。
3. **正式授权路径**（第 520–530 行）：
   ```
   IssueRuntimeExecutionAuthority(*runtime) -> handle
   handle.Port().Submit(invocation)
   handle.Port().Observe(request_id)
   ```
4. `execution_status`（第 534–539 行）来自
   `runtime->GetInvocationResult(request.request_id)` 返回的 `ak::ExecutionResult`。

Agent-Kernel 侧对应（只读核验，`Agent-Kernel/`）：
- `runtime/include/runtime.h`：`Runtime::Run(ak::Session&)`、`RegisterCapability(...)`、
  `GetInvocationResult(request_id) -> std::optional<ak::ExecutionResult>`。
- `include/agent_kernel/runtime_integration/runtime_execution_authority.hpp`：仅
  `IssueRuntimeExecutionAuthority(Runtime&)` 可构造绑定真实 Runtime 的 Handle。
- `src/runtime_integration/runtime_public_api_adapter.cpp:178`：
  `RuntimePublicApiAdapter::Submit` 内调用 `runtime_.Run(*session)`；
  `:226` `Observe` 内调用 `runtime_.GetInvocationResult(id)`。

**为什么这是正式执行路径的判据**：`execution_status` 只在 `Runtime::Run` 真正执行 Capability 后
由 Runtime 写入其内部 per-invocation 结果表；直接调用 invoker lambda 不会产生该结果。测试注释亦
明确此点（`test_kernel_host.py:336-340`）。

### 7.3 Stub 输出契约（M1-04B0 §5）

成功输出字段集**恰好**为 `{output_version, status, execution_mode, action, intent_id, target}`，
无 `request_id`、无到达/位姿/时间戳字段（`kernel_host.cpp:268-282`；测试断言见 §7.4）。Stub 明确为
**仿真**：`status:"stub_completed"`、`execution_mode:"simulation"`，**不表示真实车辆到达**。

### 7.4 端到端断言证据（L3）

- **回环**：`test_e2e_python_intent_roundtrip_through_real_host`
  （`test_kernel_host.py:527`）断言 `host_kind==KERNEL`、`accepted`、`submission_status==completed`、
  `observation_status==success`、`execution_status=="completed"`、`output` 字段集精确匹配、
  `output["intent_id"] != response.request_id`（两套身份独立回环），且输出中**不含**
  `arrived/pose/position/located/timestamp`。
- **Mock 模型 → 解析 → 请求构建 → 真实 Host**：`test_mock_model_output_runs_through_real_host_pipeline`
  （`:628`）经 `run_parking_intent` 全链路获得真实 Kernel 结果。
- **确定性**：`test_parking_move_output_is_deterministic_and_request_id_independent`（`:357`）断言
  同一 intent 的输出逐字节一致，且不包含 IPC `request_id`。
- **Python 侧收到的真实响应对象**：`test_kernel_host.py` 中 `client.send()` 返回的即
  `vln.ipc.envelope.Response`（见 `host_client.py:159-175`）。

---

## 8. 失败关闭与停止原因的验证结果（L3/D3、D4）

### 8.1 反馈闭环（D3）

`tests/integration/test_vln_loop_e2e.py::test_app_entry_injects_composite_encoder_and_drives_two_real_rounds`
（对**真实 Host** 执行 `build_simulated_loop`）：

- `stop_reason == LoopStopReason.MODEL_STOP`；`len(result.responses) == 2`；`factory.calls == 2`
  （每轮一个真实 Host 进程）。
- 每轮 `response.host_kind == HostKind.KERNEL`、`response.ok is True`、`output["status"]=="stub_completed"`。
- **下一轮输入确为上一轮真实响应的编码反馈**：断言
  `second.text == ResponseFeedbackEncoder().encode(result.responses[0]).text` 且第二、三轮模型观测
  对象**不是** `Response` 本身，而是编码后的 `PreparedObservation`；反馈内
  `json.loads(feedback["output"])["target"]["x"] == 1.0`（即上一轮真实回显值），非人为拼接的成功结果。

### 8.2 失败关闭（D4）

| D4 要求 | 覆盖测试 | 结果 | 层级 |
|---|---|---|---|
| 非法模型输出 → Host 调用次数为 0 | `test_invalid_model_output_never_reaches_the_host`（真实 Host 装配下 `factory.calls == 0`，`stop_reason==INVALID_OUTPUT`） | ✅ 直接证据 | L3 |
| Capability 不存在 → 不报告成功 | `test_unknown_capability_fails_without_fake_success`（`capability-not-found`，`execution_status is None`，`ok is False`）；`test_unregistered_parking_capability_maps_to_not_found`；`test_pipeline_surfaces_a_real_host_failure_as_failure` | ✅ 直接证据 | L3 |
| Stub 执行失败 → 返回失败而非伪造成功 | `test_parking_move_stub_rejects_invalid_payload`（S1–S8 共 15 例：`capability-invocation-failed`、`output is None`、`ok is False`、`execution_status=="failed"`）；`test_e2e_overflow_number_payload_cannot_produce_success` | ✅ 直接证据 | L3 |
| 协议非法（JSON/版本/类型/缺字段/超长/空白 payload）不进入执行 | `test_malformed_json_is_rejected`、`test_unsupported_version_is_rejected`、`test_unknown_type_is_rejected`、`test_missing_field_is_rejected`、`test_oversize_line_is_rejected`、`test_blank_payload_is_rejected_not_executed`、`test_parking_move_blank_payload_is_rejected_at_envelope` | ✅ 直接证据 | L3 |
| Host 启动失败 / IPC 失败 / 响应异常 不报虚假成功 | `tests/vln/test_ipc_client.py`（`test_host_termination_raises`、`test_response_id_mismatch_raises`、`test_no_automatic_retry_after_uncertain_outcome`、`test_uncertain_outcome_*`、`test_invalid_response_envelope_rejected`、`test_non_json_stdout_is_protocol_violation`）；`tests/vln/test_pipeline.py:test_host_send_error_propagates_and_is_not_a_fake_success` | ✅ 直接证据 | **L2**（fake host 脚本，见 §10 限制 R1） |
| 非法模型输出 → Host 调用 0 次（补充 L2） | `tests/vln/test_pipeline.py:test_loop_rejects_invalid_model_output_before_any_host_call`、`test_parse_failure_blocks_all_host_work` | ✅ | L2 |

### 8.3 停止原因语义区分

| 停止原因 | 真实 Host（L3）证据 | 单元（L2）证据 |
|---|---|---|
| `MODEL_STOP`（空输出=模型显式停止） | `test_app_entry_...drives_two_real_rounds` | `test_pipeline.py:731,767,920` |
| `INVALID_OUTPUT`（非法输出，未提交） | `test_invalid_model_output_never_reaches_the_host` | `test_pipeline.py:804,997` |
| `EXECUTION_FAILED`（真实 Host 失败即停，无恢复） | `test_execution_failure_propagates_from_the_real_host` | `test_pipeline.py:782` |
| `MAX_ROUNDS`（硬上限，非成功） | ❌ 无（见 §10 限制 R2） | `test_pipeline.py:823` |

`LoopStopReason.ALL = {MODEL_STOP, EXECUTION_FAILED, INVALID_OUTPUT, MAX_ROUNDS}`
（`src/vln/pipeline.py:124`），四者语义互不混同。

---

## 9. 所有文件修改、临时产物及最终 Git 状态差异

### 9.1 生产代码/配置/依赖/模型 —— 本任务修改：**无**

Phase E 判定：**未发现阻断**，无需任何代码或配置修改。因此：

- 生产代码修改：**0**
- 配置修改：**0**
- 依赖安装：**0**
- 模型下载：**0**
- Host 重新构建：**0**

### 9.2 本任务新建文件

| 文件 | 说明 |
|---|---|
| `docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md` | 本报告（创建前已确认目标路径不存在，未覆盖任何文件） |
| `/tmp/vln-m1-integration-01-accept/*.log`（7 个） | 原始测试/证据日志，位于系统临时目录，**不在仓库内** |

证据日志清单：
```
/tmp/vln-m1-integration-01-accept/phaseC_stub_host.log            (Phase C，stub host)
/tmp/vln-m1-integration-01-accept/phaseC_fullsuite_env_unset.log (全量，env 未设)
/tmp/vln-m1-integration-01-accept/phaseD_test_kernel_host.log    (真实 Host 集成，49 passed)
/tmp/vln-m1-integration-01-accept/phaseD_test_vln_loop_e2e.log   (多轮 E2E，3 passed)
/tmp/vln-m1-integration-01-accept/phaseD_fullsuite_env_set.log   (全量，env 已设)
/tmp/vln-m1-integration-01-accept/phaseD_crossproc_proof.log     (跨进程 /proc 证据)
/tmp/vln-m1-integration-01-accept/phaseD_strace_execve.log       (execve 证据)
```

### 9.3 执行前后 Git 状态对比

| 项目 | 执行前 | 执行后 | 变化 |
|---|---|---|---|
| HEAD | `a9ef90a...` | `a9ef90a...` | 无 |
| 分支 | `main` | `main` | 无 |
| `git status --short` 条目数 | 56 | 56 + 1（本报告） | 仅新增报告 |
| 已跟踪修改文件（`M`） | 8 | 8 | **无变化** |

**逐项解释新增/变化**：

- 8 个已跟踪修改文件（`.gitignore`、`pyproject.toml`、`runtime_host/kernel_host.cpp`、
  `src/vln/client/{__init__,host_client}.py`、`src/vln/ipc/errors.py`、
  `tests/integration/test_kernel_host.py`、`tests/vln/test_ipc_client.py`）均为**本任务之前的既有
  未提交工作**，其 mtime 全部早于本次会话（10-12 / 10-13 / 10-14），本任务**未触碰**。
- 所有 48 个未跟踪条目均为既有工作；仓库中**没有任何文件** mtime 晚于本次会话开始
  （`find -newermt '2026-10-15 22:56:00'` 结果为空）。
- `__pycache__/` 目录为 gitignored，且其 mtime 均为本次会话之前（13:43、20:10 等），运行测试未改写。
- 不存在被本任务覆盖或删除的既有文件；不存在向独立 Agent-Kernel 上游的推送。

> 结论：**工作区受到保护，无未解释的变更**。

---

## 10. 未验证项、限制、残余风险与下一步建议

### 10.1 未验证项（`NOT_VERIFIED`）

| 项 | 状态 | 原因 |
|---|---|---|
| L4 真实模型单轮推理（ZDTaichu5.0-9B 真实权重/视觉编码器） | `NOT_VERIFIED` | 不属于本次 Host 验收范围；本次未下载/加载真实模型 |
| L5 真实模型多轮闭环 | `NOT_VERIFIED` | 同上；E2E 的推理后端为 fake（无模型加载） |
| 真实车辆执行 / 真实泊车到达 | `NOT_VERIFIED` | `parking.move` 为仿真 Stub，`execution_mode:"simulation"` |
| Agent-Kernel K0 并发/取消/生命周期治理 | `NOT_VERIFIED`（非本次阻断项） | 已知限制，本次不要求解决 |

### 10.2 已披露限制（不推翻核心结论）

- **R1**：D4 中"Host 启动失败 / IPC 失败 / 响应异常 → 不虚假成功"的直接证据位于 **L2**
  （`tests/vln/test_ipc_client.py` 使用一次性 fake host 脚本），**非真实 Host**。理由是真实
  `kernel_host` 在正常环境下难以稳定复现"启动失败/管道断裂"。核心失败关闭（非法输出、
  未注册 Capability、非法 Stub payload、协议非法）均已有 **L3** 直接证据。
- **R2**：`MAX_ROUNDS` 停止原因**仅在 L2**（`test_pipeline.py:823`，fake host）有证据；真实 Host
  E2E 未覆盖 `MAX_ROUNDS`（其语义与 Host 边界无关，属循环上限）。不推翻 L3 核心结论。
- **R3**：`test_stub_host.py` 的 Stub Host **不执行 `parking.move`**（仅 `test.echo`），故 Phase C
  不能为 `parking.move` 提供证据；`parking.move` 的证据全部来自 Phase D 的真实 Host。
- **R4**：本任务未重新构建 Host，二进制与当前源码的一致性依赖 §4.3 的**间接佐证**（符号/字符串、
  object mtime 晚于源文件、无更新输入）。此为"禁止重新构建"约束下的最优可得证据，非位级复现。

### 10.3 残余风险

- 单一执行器（single-executor）实验证据，**不构成生产安全认证**。
- `kernel_host` 为单线程、每请求一个一次性 Runtime；**无并发、取消、超时、去重、恰好一次**保证
  （源码注释 `kernel_host.cpp:25-30` 明示）。这些非本次阻断项，记录为后续风险。

### 10.4 下一步建议

1. 如需 L3 覆盖 `MAX_ROUNDS`：可在真实 Host E2E 中设置小 `max_rounds` 并断言
   `stop_reason==MAX_ROUNDS`（需单独授权，因涉及新增测试）。
2. 如需真实 Host 的传输失败关闭证据：可在受控条件下对真实 `kernel_host` 注入终止/断管场景。
3. L4/L5 需在获得模型/权重授权后单独立项，不应混入本次 Host 验收。

---

## 11. 供 GLM-5.3 复审的逐项证据索引

复审应核查**原始材料**（源码、测试源码、原始日志、二进制只读核验），而非仅读本结论摘要。

### 11.1 环境与身份

| 编号 | 结论 | 直接证据位置 |
|---|---|---|
| E-1 | 仓库/分支/HEAD | 本报告 §2；`git rev-parse HEAD` = `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| E-2 | 初始 git status（56 条） | 本报告 §2、§9；`git status --short` |
| E-3 | Host 二进制身份 | `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`，SHA-256 `c1236280...a754c`；`file`/`sha256sum` 输出 |
| E-4 | 二进制来源（CMake） | `/home/gaosong/Agentic_Program/m1-04b-build/CMakeCache.txt`（§4.2） |
| E-5 | 二进制与源码一致（免重构） | §4.3：`strings` 符号/常量、object mtime 22:50:21 > 源文件 22:49:04、`find -newer` 为空 |

### 11.2 执行证据（原始日志）

| 编号 | 结论 | 直接证据位置 |
|---|---|---|
| E-6 | Stub Host 10 passed | `phaseC_stub_host.log` |
| E-7 | 真实 Host 49 passed | `phaseD_test_kernel_host.log` |
| E-8 | 多轮 E2E 3 passed | `phaseD_test_vln_loop_e2e.log` |
| E-9 | 全量 314 passed / 39 skipped；353 passed | `phaseC_fullsuite_env_unset.log`、`phaseD_fullsuite_env_set.log` |
| E-10 | 跨进程（/proc exe） | `phaseD_crossproc_proof.log` |
| E-11 | 跨进程（strace execve） | `phaseD_strace_execve.log` 第 2 行 |

### 11.3 关键源码（复审请直接阅读）

| 编号 | 结论 | 直接证据位置 |
|---|---|---|
| E-12 | 正式 Runtime 路径 | `runtime_host/kernel_host.cpp:503-580`（`ExecuteViaKernel`、`IssueRuntimeExecutionAuthority`、`Port().Submit/Observe`、`GetInvocationResult`） |
| E-13 | Stub 校验与输出契约 | `runtime_host/kernel_host.cpp:188-283`（S1–S8、`stub_completed`、`simulation`） |
| E-14 | 授权端口 → Runtime::Run | `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp:178,226`；`Agent-Kernel/include/agent_kernel/runtime_integration/runtime_execution_authority.hpp`；`Agent-Kernel/runtime/include/runtime.h`（`Run`/`RegisterCapability`/`GetInvocationResult`） |
| E-15 | L1 链路（解析/意图/请求/客户端/反馈） | `src/vln/intent/model_output.py`、`agent_intent.py`、`src/vln/client/request_builder.py`、`host_client.py`、`src/vln/observation.py`、`src/vln/pipeline.py` |
| E-16 | L3 断言（回环/失败关闭/反馈闭环） | `tests/integration/test_kernel_host.py:84-747`、`tests/integration/test_vln_loop_e2e.py:116-217` |
| E-17 | 传输失败关闭（L2） | `tests/vln/test_ipc_client.py:132-268`、`tests/vln/test_pipeline.py:362` |
| E-18 | 停止原因区分 | `src/vln/pipeline.py:111-124`；L3 见 E-16；`MAX_ROUNDS` 仅 L2（`test_pipeline.py:823`） |

### 11.4 授权遵循

| 编号 | 结论 | 直接证据位置 |
|---|---|---|
| E-19 | 未重构 Host | §3、§4.4：无 CMake/make/编译器调用；二进制 mtime 早于会话 |
| E-20 | 未改生产代码/依赖/模型 | §9.1；仓库无今日新增/修改文件（§9.3） |
| E-21 | 未覆盖文件、未推送 | §9.3；`git status` 仅新增本报告 |

### 11.5 供 DeepSeek 的证据完整性核对点

请 DeepSeek 对以下逐条指出其对应的直接证据，并指出证据不足之处：

1. §1.1 第 1 条（真实 Host 实际运行）→ E-11、E-10、E-7。
2. §1.1 第 2 条（正式 Runtime 路径）→ E-12、E-14、E-16。
3. §1.1 第 3 条（结果回传 Python）→ E-16、E-15。
4. §1.1 第 4 条（失败关闭）→ §8.2、E-16、E-17。
5. §10.2 R1（传输失败关闭为 L2）→ E-17（注意：非真实 Host）。
6. §10.2 R2（MAX_ROUNDS 仅 L2）→ E-18（注意：L3 无覆盖）。

> 不得将 DeepSeek 的审查替代 GLM-5.3 的独立复审；最终复审应核查上述原始材料本身。

---

*报告结束。本报告所有结论均基于实际执行的命令与只读核验的文件；任何没有直接证据支持的
结论均已标注为 `NOT_VERIFIED`。*
