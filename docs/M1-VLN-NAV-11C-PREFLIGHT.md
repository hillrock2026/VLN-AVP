# M1-VLN-NAV-11C-PREFLIGHT

Task: 真实 ZDTaichu5.0-9B 多轮闭环验证的只读准入调查。

Date: 2026-10-17
Workspace: `/home/gaosong/Agentic_Program/VLN-AVP`

**Admission status: `READY_FOR_OWNER_AUTHORIZATION`**

> 本报告只记录只读调查。**没有发送任何真实模型推理请求**；唯一模型服务访问是
> `GET /health`。没有启动/停止服务、没有下载/安装、没有重建 Host、没有修改生产代码。

## 1. 工作区基线与保护

- 分支：`main`
- HEAD：`c25f28e077a4e7d522d64e9ca0fd6c44bda21063`
- `git status --short` 中已有的 tracked 修改：
  - `pyproject.toml`
  - `src/vln/pipeline.py`（NAV-11A 的 `round_executor` 钩子）
  - `src/vln/vlm/__init__.py`
  - `src/vln/vlm/server_client.py`
  - `tests/vln/test_server_client.py`
- 其余为历史未跟踪文件，包括 NAV-09/10/11A/11B 报告、RAW 证据、
  `src/vln/nav_execution.py`、`src/vln/visual_loop.py`、
  `src/vln/vlm/image_path_client.py` 和相关测试。
- 以下既有报告存在且未被修改：
  - `docs/M1-VLN-NAV-09-RESULT.md`
  - `docs/M1-VLN-NAV-10-RESULT.md`
  - `docs/M1-VLN-NAV-11A-RESULT.md`
  - `docs/M1-VLN-NAV-11A-REVIEW_GLM53.md`
  - `docs/M1-VLN-NAV-11B-RESULT.md`
  - `docs/M1-VLN-NAV-11B-REVIEW_GLM53.md`
- `Agent-Kernel/`、`runtime_host/`：本任务未修改，`git status --short` 为空。
- 本任务目前只新增本 preflight 报告；未清理、覆盖、重置或删除任何既有内容。

## 2. 真实模型适配器与入口

实际源码位置：

- `src/vln/vlm/server_client.py::ZDTaichuServerBackend`
  - 固定 loopback endpoint：`http://127.0.0.1:8100/v1/chat/completions`
  - `generate_image(image_path, instruction)` 读取本地图像并以 `data:` URI + 图像
    content part 发送；一次 POST，无重试、无重定向。
  - 文本路径只接受 `PreparedObservation`，内存图像会被明确拒绝。
- `src/vln/vlm/image_path_client.py::ServerImageModelClient`
  - `generate(image_path, instruction)`：既有图像入口。
  - `generate_with_feedback(image_path, instruction, feedback_text)`：把反馈放在当前
    指令之后、`FEEDBACK_SECTION_HEADER` 之下；图像仍走既有 `generate_image`。
- `src/vln/visual_loop.py::VisualLoopModelClient`
  - 第一轮路径 observation → 既有图像调用；
  - 后续轮 `Response` → `CompositeObservationEncoder` / `ResponseFeedbackEncoder`
    → `generate_with_feedback`。
- `src/vln/visual_loop.py::run_visual_parking_loop`
  - 复用 `run_parking_loop` 的轮次/停止规则；
  - 每轮通过 `execute_visual_decision` 进入 NAV-09 三层、`build_request`、
    `HostClient`。
- `src/vln/nav_execution.py::execute_visual_decision`
  - `parse_visual_decision` → `verify_visual_decision` → `to_agent_intent`
    → `build_request` → `HostClient.send`。
- `src/vln/observation.py::ResponseFeedbackEncoder`
  - 将真实 `Response` 编码为确定性的 compact JSON 文本，保留 accepted/submission/
    observation/execution 状态、`ok`、`output`、`error` 和 `truncated`。

现有真实模型门控（不得用旧门控代替本任务）：

- `VLN_ZDTAICHU_NAV_09`
- `VLN_ZDTAICHU_NAV_10`（NAV-10 单轮真实模型，已有 RAW 证据）
- 本任务计划新增：`VLN_ZDTAICHU_NAV_11C`

## 3. 环境、依赖、模型权重与服务

### Python / 依赖

- 基础解释器：`/home/gaosong/anaconda3/bin/python`，Python 3.13.5。
- 基础环境 PyTorch：`2.8.0+cu129`，`torch.cuda.is_available() == True`，
  CUDA 12.9。
- 模型服务解释器：`/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python`，
  Python 3.13.16。
- 未安装或下载任何依赖。

### 服务

- 服务进程：`/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python server.py`，
  PID `3910404`，cwd `/home/gaosong/taichu_server`。
- `GET http://127.0.0.1:8100/health` 当前返回：
  - `status=ok`
  - `model=ZDTaichu5.0-9B`
  - `model_path=/home/gaosong/models/ZDTaichu5.0-9B`
  - `device=cuda:0`
  - `dtype=torch.bfloat16`
  - 分层 device map 使用 GPU 0/1。
- 未读取服务源码（位于本工作区之外）；服务协议由现有客户端固定 endpoint 和
  `/health` 响应确认。**未发送 `/v1/chat/completions` 请求。**
- 服务进程环境含名为 `API_KEY` 的变量；只观察了变量名，没有读取值。
- 当前终端环境没有设置 `VLN_ZDTAICHU_API_KEY`、`VLN_ZDTAICHU_NAV_09`、
  `VLN_ZDTAICHU_NAV_10`、`VLN_ZDTAICHU_NAV_11C` 或 `VLN_KERNEL_HOST_EXE`。
- 现有 `server_client` 行为：未配置 `VLN_ZDTAICHU_API_KEY` 时不发送
  `Authorization` header，而不是伪造 key。NAV-10 历史真实记录显示
  `authorization_header_present=false` 且请求成功；当前服务是否仍接受无
  Authorization 请求，尚未通过本任务的真实推理确认。

### GPU

- GPU 0：RTX 4090，24564 MiB 总量，约 14528 MiB 已用。
- GPU 1：RTX 4090，24564 MiB 总量，约 8896 MiB 已用。
- 只读 `nvidia-smi`，未改变服务或 GPU 状态。

### 模型权重

- 模型目录：`/home/gaosong/models/ZDTaichu5.0-9B`
- 目录大小约 19 GiB，21 个文件。
- 5 个 safetensors 分片均存在；实际大小与既往
  `docs/M1-VLN-REAL-MODEL-03-ASSET-ACQUISITION-REPORT.md` 记录的预期大小逐项一致：
  - `model-1-of-5.safetensors`：4,268,658,872 B
  - `model-2-of-5.safetensors`：4,265,727,128 B
  - `model-3-of-5.safetensors`：4,215,379,968 B
  - `model-4-of-5.safetensors`：3,123,658,752 B
  - `model-5-of-5.safetensors`：3,715,076,700 B
  - 合计：19,588,501,420 B，与既往资产报告一致。
- 既往 `docs/M1-VLN-REAL-MODEL-04B_ASSET_COMPLETION_AND_STAGE_GATES.md` 记录
  **21/21 PASS**；本 preflight **没有重新计算 19 GiB 权重哈希**，只核对文件存在性
  和分片大小。
- 代码固定模型与 revision：
  - `src/vln/vlm/zdtaichu_backend.py::MODEL_ID = "TaichuAI/ZDTaichu5.0-9B"`
  - `MODEL_REVISION = "bc125a9819a421755f4dcebe498eb81c139b65a3"`
- 本地目录本身不携带可读的 revision 标签；当前文件与既往固定 revision 的对应关系
  依赖既往资产获取/哈希报告，而不是本次重新下载或重新哈希。

## 4. NAV-10 图像与指令

既有 NAV-09/NAV-10 真实 RAW 证据给出以下已认证原生样本：

| 场景 | 图像 | SHA-256 | target / target_kind | 历史结果 |
|---|---|---|---|---|
| `SMOKE-EXIT-LEFT` / `NAV10-EXIT-LEFT` | `images/17931c01d3fda4038c76944a334b3aef.png` | `da9f92932ae401ae16dda1e262379cf34bc324cf13da5e5d15aac5f123420eba` | `出口` / `目标标识` | LEFT / LEFT，生成 intent |
| `SMOKE-EXIT-AHEAD` / `NAV10-EXIT-AHEAD` | `images/9a6908511ef1211af2ae8483c103bb63.png` | `07e1c631aa9a6a5f2c070b32fc096a2023b0b5034fd64dd167414b6ebed14505` | `出口` / `目标标识` | AHEAD / STRAIGHT，生成 intent |

- 图片来源：NAV-09/NAV-10 真实模型证据，未被本任务修改或重新制作。
- 指令构造必须复用：
  ```python
  build_nav_prompt(
      Variant.TARGET_DIRECTION,
      target="出口",
      target_kind="目标标识",
      require_identity=True,
  )
  ```
  既往真实记录中 prompt 为 934 字符，SHA-256 前缀为
  `3f2746e607cd9595...`；不得修改提示词。
- NAV-10 RAW 记录显示两例真实模型调用各 1 次、Host builds 各 1 次，
  `wire_image_matches_file=true`，Response 为 `host_kind=kernel`、
  `submission_status=completed`、`observation_status=success`、
  `execution_status=completed`、`ok=true`。
- 这些是**历史单轮证据**，不能替代 NAV-11C 的新两轮真实调用。

## 5. Runtime Host

- 路径：`/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`
- 存在、可执行，大小 367,160 B，mtime `2026-10-12 22:50:21`。
- SHA-256：
  `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`
- 与既有记录一致。
- 既有 CMakeCache：
  - `CMAKE_HOME_DIRECTORY=/home/gaosong/Agentic_Program/VLN-AVP/runtime_host`
  - `CMAKE_BUILD_TYPE=Release`
  - `agent-kernel_SOURCE_DIR=/home/gaosong/Agentic_Program/VLN-AVP/Agent-Kernel`
- `runtime_host/kernel_host.cpp` 包含 `parking.move` 注册和
  `IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> Runtime::Run` 路径；
  既有 `tests/integration/test_kernel_host.py` 与 NAV-10 测试使用该 Host。
- 现有测试通过 `VLN_KERNEL_HOST_EXE` 指定该二进制。
- 本任务不重建 Host；若运行前哈希变化，必须停止并报告。

## 6. 可直接复用的命令与副作用

### 不触发真实模型的基线测试

```bash
python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_nav_execution.py -q
```

副作用：仅本地 Python 测试；不访问模型服务，不启动 Host。

### 获得授权后计划使用的 NAV-11C 入口

计划新增门控测试
`tests/integration/test_vln_nav_11c.py`，使用：

```bash
VLN_ZDTAICHU_NAV_11C=1 \
VLN_ZDTAICHU_NAV_11C_OUT=/tmp/vln-m1-nav-11c-<unique>/03_two_round_evidence.jsonl \
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
python -m pytest tests/integration/test_vln_nav_11c.py -q -s
```

预期副作用（**尚未执行**）：

- 每轮一次真实 POST 到 `127.0.0.1:8100/v1/chat/completions`；两轮共 2 次；
- 每轮启动一个既有 `kernel_host` 子进程并执行 `parking.move` Stub；
- 写入新的证据文件；不覆盖历史证据；
- 不重建 Host、不下载模型、不安装依赖、不修改服务配置。

## 7. 已确认、未确认与阻断项

### 已确认

- 工作区 HEAD/分支和既有变更边界。
- 真实模型适配器入口、协议 endpoint、门控变量。
- 服务当前健康、模型名、模型路径、GPU/dtype。
- 模型目录存在，21 个文件，5 个分片大小与既往资产记录一致。
- 固定模型 revision 常量。
- NAV-10 已认证图像、指令、历史单轮证据。
- Host 存在且 SHA-256 匹配，包含 `parking.move` Stub 路径。
- 当前没有启用真实模型门控。

### 未确认

- 当前服务是否仍接受无 `Authorization` header 的推理请求。服务进程环境含
  `API_KEY` 变量（值未读取），客户端环境 `VLN_ZDTAICHU_API_KEY` 未设置；NAV-10
  历史记录曾以无 Authorization 成功。首次获授权的推理请求可能返回 401，若发生
  必须停止并报告，不得自行启动/重配服务。
- 当前真实推理是否成功，以及第二轮带反馈的请求是否仍能产生合法 NAV-09 结论块。
- 当前 21 个模型文件未在本次 preflight 重新做 19 GiB 全量哈希；依据既往
  21/21 PASS 和当前分片大小。
- 服务源码位于工作区外，未读取；服务配置来源只能确认到进程 cwd/cmdline 和
  `/health`，没有未经授权地探测其他接口。

### 阻断项

- 当前没有硬阻断。
- 若首次获授权推理返回 401/服务错误，或 Host 哈希在运行前变化，则转为
  `BLOCKED` 并停止；最小解决方式由负责人决定（配置/凭据或授权修复），本任务不
  自行启动、重配或下载任何东西。

## 8. 下一阶段最小命令与预期影响

获得负责人明确授权后：

1. 新增 `tests/integration/test_vln_nav_11c.py`（门控、记录 HTTP 请求/响应、
   复用 `VisualLoopModelClient` 和 `run_visual_parking_loop`）。
2. 先执行一次真实单轮图像推理，确认原始输出通过 NAV-09。
3. 单轮成功后再执行两轮，`max_rounds=2`；第二轮请求必须包含第一轮真实
   Response 的反馈。
4. 保存 raw 输出、反馈文本、AgentIntent、request/response 关联和测试日志。
5. 若第一候选场景失败，最多再尝试另一个已认证图像；总真实 POST 不超过 4 次。

预期影响：2 次真实模型推理（单轮 + 两轮会更多；实际预算需在授权时明确），
每轮一个 Host 子进程，写入新证据文件。不会修改 Agent-Kernel、runtime_host、
NAV-09/NAV-10 契约或模型服务配置。

## 9. 准入结论

**`READY_FOR_OWNER_AUTHORIZATION`**

调查完成，具备请求负责人授权的条件，但**尚未执行任何真实推理**。请负责人明确
批准：

- 允许 NAV-11C 发送真实 ZDTaichu 推理请求；
- 授权预算（建议先单轮 1 次，单轮成功后再两轮 2 次；失败时最多再换一个已认证
  图像，总 POST 不超过 4 次）；
- 若服务要求 API key，是否提供 `VLN_ZDTAICHU_API_KEY`（本任务不会读取或打印其值）；
- 是否允许在 `VLN_ZDTAICHU_NAV_11C=1` 下运行新的门控集成测试。

在收到明确授权前，本任务停在此处。
