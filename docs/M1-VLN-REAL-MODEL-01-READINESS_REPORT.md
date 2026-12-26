# M1-VLN-REAL-MODEL-01 — 真实 ZDTaichu5.0-9B 推理准入只读核查报告

**任务编号：** `M1-VLN-REAL-MODEL-01`
**任务名称：** 真实 ZDTaichu5.0-9B 推理准入只读核查
**核查时间窗口：** 2026-10-15 23:20 – 23:40 (+08:00)
**最终状态：** **`BLOCKED`**

---

## 1. 任务范围与只读声明

本任务为**只读调查**，唯一目的是查明真实 `ZDTaichu5.0-9B` 推理的实际准备状态，确定从
已验证的 L3（真实 Host + Runtime + `parking.move` Stub）推进到 L4（真实模型单轮推理）所需的
最小前置条件、最小代码范围和后续实施建议。

**本任务实际执行的操作（全部只读、无副作用）：**

- `git` 只读状态查询（`rev-parse`、`status`、`ls` 报告文件）。**未执行任何 git 写操作。**
- 只读阅读源码：`src/vln/vlm/*`、`src/vln/intent/*`、`src/vln/pipeline.py`、`src/vln/app.py`、
  `src/vln/observation.py`、`src/vln/__main__.py`、`src/vln/client/request_builder.py`。
- 只读阅读历史报告：`docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`、`07A`、`08A`、`08B-PREP`、
  `08B-PREP-R1`、`MODEL_OUTPUT_CONTRACT.md`。
- 只读文件系统检查：模型缓存目录、conda 环境、site-packages、GPU、磁盘、内存。
- 只读环境变量**存在性**检查（**未输出任何敏感值**；相关变量均未设置）。
- 只读导入探测（`importlib.util.find_spec`，**不导入模块、不加载模型、不联网**）。
- 只读 `pytest --collect-only`（**仅收集**，配合 `PYTHONDONTWRITEBYTECODE=1` 与
  `-p no:cacheprovider`，**不写字节码、不写缓存、不运行用例**）。

**本任务明确未执行的操作（与授权边界一致）：**

- 未下载模型权重/Tokenizer/配置/自定义代码（**本会话未做任何网络访问**）。
- 未安装、升级、卸载任何依赖。
- 未加载模型、未调用 GPU 推理、未执行 `trust_remote_code` 自定义代码。
- **未启动 `kernel_host`，未提交任何 Capability 调用，未触发任何 Host 执行行为。**
- 未重建/重链接任何二进制。
- 未执行 `git reset/clean/checkout/stash/commit/push`。
- 未修改、删除、重命名、清理任何既有源码/测试/配置/文档/缓存/日志。
- 未修改环境变量的持久配置。
- 唯一写入：**本报告**（写入前已 `ls` 确认目标路径不存在）。

---

## 2. 仓库和工作区初始状态

| 项 | 值 | 证据 |
|---|---|---|
| 仓库根（绝对路径） | `/home/gaosong/Agentic_Program/VLN-AVP` | `git rev-parse --show-toplevel` 一致 |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` | `git rev-parse` |
| `git status --short` 条目数 | **58**（8 已跟踪修改 + 50 未跟踪；0 删除、0 重命名） | `git status --short \| wc -l` |
| 暂存区 / stash | 空 / 空 | 未观察到暂存与 stash 条目 |
| 本机 Python（base） | `/home/gaosong/anaconda3/bin/python` = 3.13.5 | `--version` |
| 本机 Python（专用 env） | `vln-zdtaichu` = 3.13.16 | `--version` |
| 目标报告文件 | `docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` **不存在**（无覆盖风险） | `ls` 返回 “没有那个文件或目录” |

**上一阶段报告存在性确认：**

- `docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md` — **存在**（32787 B，mtime 2026-10-15 23:00）。
- `docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT_REVIEW_GLM53.md` — **存在**（27539 B，mtime 2026-10-15 23:20）。
- 另有 `docs/M1-VLN-AVP-INTEGRATION-01-PREP_REPORT.md`、`...-PREP_REVIEW_GLM53.md` 存在。

**未提交工作：** 存在。仓库当前有大量未跟踪源码（`src/vln/vlm/`、`src/vln/intent/`、
`src/vln/pipeline.py`、`src/vln/app.py`、`src/vln/observation.py` 等）与未跟踪文档——**全部原样保留，
本次未触碰**。

**与上一阶段摘要的一致性：** 与任务书 §二 的基线描述一致（8 已跟踪修改 + 未跟踪源码/文档，
HEAD 未变）。**未发现与摘要冲突之处。**

---

## 3. 模型资产调查结果

**结论：模型资产 `NOT_FOUND`（在已检查范围内）。**

检查范围与证据：

| 检查项 | 命令/方式 | 结果 |
|---|---|---|
| HuggingFace 缓存根 | `ls ~/.cache/huggingface` | **不存在**（`~/.cache` 下无 `huggingface` 目录） |
| ModelScope 缓存 | `ls ~/.cache/modelscope` | **不存在** |
| HF/ModelScope 缓存环境变量 | 存在性检查 | `HF_HOME`/`TRANSFORMERS_CACHE`/`HF_HUB_CACHE`/`MODELSCOPE_CACHE`/`TORCH_HOME` **均未设置** |
| 全盘 HF hub 风格目录 | `find / -maxdepth 7 -type d -name 'models--*' -o -name '*ZDTaichu*'` | 仅命中**无关**模型：`models--deepseek-ai--DeepSeek-R1-Distill-Qwen-1.5B`、`models--sentence-transformers--all-MiniLM-L6-v2`（均在 `~/project_code/LLaMA-Factory/Hugging-Face/hub`） |
| 名称含 zdtaichu/taichu 的目录 | `find /home /data /media /srv /opt /var/lib -maxdepth 6 -iname '*taichu*'` | 仅命中**专用 conda 环境目录** `~/.cache/../anaconda3/envs/vln-zdtaichu` 与两个测试文件；**无模型资产** |
| 权重/索引文件 | `find /home/gaosong -maxdepth 7 \( -name '*.safetensors' -o -name 'pytorch_model*.bin' -o -name '*.index.json' \)` | 命中均为**无关**项目（`LLaMA-Factory` 的 deepseek-1.5b、`LMDrive` 的 llava-v1.5-7b 等）；**无 ZDTaichu 权重** |
| 自定义代码文件 | `find … \( -name 'vision_utils.py' -o -name 'modeling_zdtaichu*.py' -o -name 'processing_zdtaichu*.py' -o -name 'configuration_zdtaichu*.py' \)` | **无匹配** |
| 模型路径环境变量 | `VLN_MODEL_PATH` | **未设置** |

**代码常量（只读核实，与资产缺失形成对照）：**

- `src/vln/vlm/zdtaichu_backend.py:60` → `MODEL_ID = "TaichuAI/ZDTaichu5.0-9B"`
- `src/vln/vlm/zdtaichu_backend.py:64` → `MODEL_REVISION = "bc125a9819a421755f4dcebe498eb81c139b65a3"`

**模型加载入口（若加载会发生的动作）：** `load_zdtaichu_runtime()`
（`zdtaichu_backend.py:113-155`）内部调用 `AutoProcessor.from_pretrained(model_id, revision=…,
trust_remote_code=True, use_fast=False)` 与 `AutoModel.from_pretrained(..., trust_remote_code=True,
torch_dtype=bfloat16, device_map="auto", attn_implementation="sdpa")`。由于本机无缓存、且
`from_pretrained` 在无本地缓存时会**尝试联网**，本任务**未调用**该函数。

**限制声明：** `NOT_FOUND` 仅表示“在上述检查范围内未发现”，**不等于**“整台机器绝对不存在”。
未扫描的路径包括无读取权限的目录与超出 `maxdepth` 的深层路径。最小补证方法：由负责人指定
候选资产目录后逐一 `ls` 确认；该操作无需新授权（只读）。

---

## 4. 推理框架、设备与依赖调查结果

### 4.1 硬件与驱动（`VERIFIED`）

| 项 | 值 | 来源 |
|---|---|---|
| GPU | **2 × NVIDIA GeForce RTX 4090**，各 24564 MiB | `nvidia-smi` |
| 驱动版本 | 575.64.03（`nvidia-smi` 报告 CUDA Version 12.9） | `nvidia-smi` |
| GPU 当前占用 | GPU0 88MiB、GPU1 1016MiB（有其它进程占用） | `nvidia-smi` |
| 内存 | 251 GiB 总，237 GiB 可用 | `free -h` |
| 磁盘 | `/home` 1.7T（可用 **1.2T**）；`/` 92G（可用 14G，已用 85%） | `df -h` |
| torch 报告设备 | base env：`torch 2.8.0+cu129`，`cuda available=True`，`device_count=2`，`get_device_name(0)=NVIDIA GeForce RTX 4090` | base python 只读探测 |

**区分（依任务要求）：** 驱动 ✓ 存在；CUDA 运行时（`nvidia-smi` 报告 12.9；torch 构建 `+cu129`）✓；
**框架构建版本** 与 **实际设备可用性** 仅在 **base env** 得到直接验证（`cuda.is_available()==True`）。
**该可用性尚未在“将用于推理的 env”中验证**（见 4.2）。**“检测到 CUDA” ≠ “模型能运行”。**

### 4.2 推理依赖（关键阻断项）

**专用环境 `vln-zdtaichu`（`/home/gaosong/anaconda3/envs/vln-zdtaichu`，Python 3.13.16）
推理依赖缺失**（`VERIFIED`）：

- `site-packages` 仅含 11 项：`_distutils_hack`、`packaging`、`pip`、`setuptools`、`wheel` 及其
  `dist-info`。
- `importlib.util.find_spec` 探测：`torch` **MISSING**、`transformers` **MISSING**、
  `torchvision` **MISSING**、`timm` **MISSING**、`PIL` **MISSING**、`numpy` **MISSING**、
  `requests` **MISSING**、`accelerate` **MISSING**、`safetensors` **MISSING**。
- 注：`pygame` 探测为 present，但其来源是**用户级 site** `/home/gaosong/.local/lib/python3.13/site-packages/pygame`
  （不是 env 自带），且与推理无关。（与 `08B-PREP` “vln-zdtaichu 含 pygame”一致，来源更精确。）

**base env（`/home/gaosong/anaconda3/bin/python`，3.13.5）：部分具备**（`VERIFIED`）：

| 包 | 状态 |
|---|---|
| `torch` (2.8.0+cu129)、`torchvision` (0.23.0+cu129) | present |
| `numpy` (2.1.3)、`pillow` (11.1.0)、`requests` | present |
| **`transformers`** | **MISSING** |
| **`timm`**、**`accelerate`**、**`safetensors`**、**`tokenizers`** | **MISSING** |

**其它 conda 环境（均非本次目标 env，且版本不满足约束）**（`VERIFIED`）：

| env | Python | torch | transformers | 备注 |
|---|---|---|---|---|
| `llama-factory` | 3.10.18 | 2.8.0 | **4.55.0** | transformers < 5.3.0 |
| `LMdrive` | 3.9.23 | 2.8.0+cu129 | **4.55.2** | 同上 |
| `open-webui` | 3.11.13 | 2.8.0 | **4.56.1** | 同上 |
| `fastApi` | 3.10.18 | 1.12.1.post200 | **4.55.4** | torch 过旧 |

**依赖硬约束（来自历史报告，本次未独立复核模型源码）：** `modeling.py` 运行期硬断言
`transformers >= 5.3.0`（`06A`/`08B-PREP` 记录 `modeling.py:77,178-184`）。因此**上述任何已装
transformers 的环境都不满足**该模型的要求。`08B-PREP` 列出的官方安装行为
`transformers==5.3.0 torch==2.10.0 torchvision==0.25.0 accelerate timm`（`[仅与历史报告一致]`）。

**Python 3.13 + transformers 5.3.0 + torch 2.10 的运行时组合：`NOT_VERIFIED`**（未安装，无法验证）。

### 4.3 环境维度小结

| 状态 | 结论 |
|---|---|
| ① GPU 硬件存在 | **是** `VERIFIED` |
| ② 推理软件依赖齐备（目标 env） | **否** `VERIFIED`（`vln-zdtaichu` 空，base 缺 transformers/timm 等） |
| ③ 模型资产齐备 | **否** `VERIFIED`（见 §3） |
| ④ 模型能够成功加载 | `NOT_VERIFIED`（前置 ②③ 未满足） |
| ⑤ 真实推理成功 | `NOT_VERIFIED`（未执行） |

---

## 5. 模型适配器和调用路径

### 5.1 代码中的调用链（`VERIFIED`，本次直接阅读源码）

```
instruction + observation
  → ZDTaichuModelClient.generate(observation, instruction) -> str        (zdtaichu_client.py:183-207)
       ├─ self.encoder.encode(observation) -> PreparedObservation          (:187; 默认 DefaultObservationEncoder)
       ├─ backend = self._load_backend()   # backend_factory 惰性调用一次并缓存 (:209-219)
       └─ backend.generate(prepared, instruction) -> str                   (:196)
            → ZDTaichuBackend.generate(prepared, instruction) -> str       (zdtaichu_backend.py:290-332)
                 ├─ _build_messages(...)                                   (:179-208)
                 ├─ processor.from_messages(messages, return_tensors="pt")  (:298)
                 ├─ model.generate(**inputs, max_new_tokens, do_sample)     (:313-317)
                 ├─ _strip_prompt_tokens(output_ids, inputs)                (:221-250)
                 └─ processor.batch_decode(generated, skip_special_tokens=True)[0] (:326, :253-266)
```

- **模块级无 torch/transformers 导入**（`VERIFIED`）：`src/vln/` 下无任何顶层 `import torch` /
  `from transformers import …`；`transformers` 与 `torch` 仅在
  `load_zdtaichu_runtime()`（`zdtaichu_backend.py:137-138`）与 `_default_inference_context()`
  （`:107`）内部延迟导入。→ **导入本包不会加载模型**。

### 5.2 推理入口是否存在（关键区分）

| 层次 | 结论 | 证据 |
|---|---|---|
| ① 代码中存在模型适配器 | **是** `VERIFIED` | `ZDTaichuBackend`（真实 `InferenceBackend`）、`ZDTaichuModelClient`、`load_zdtaichu_runtime` |
| ② 运行环境具备其依赖 | **否** `VERIFIED` | §4.2 |
| ③ 模型资产或服务端点可用 | **否** `VERIFIED`（本地资产缺失；未检查远程端点可用性——禁止联网） | §3 |
| ④ 真实推理已成功执行 | **否 / 未执行** | 本任务禁止 |

**可运行入口缺失（`VERIFIED`）：** `load_zdtaichu_runtime` / `ZDTaichuBackend` 在全仓库
（`src/` 非测试代码）中**仅被 `vln/vlm/__init__.py` 导出**，**未接入任何可运行入口**：

- `src/vln/__main__.py` 使用的是 `_ScriptedPlanBackend`（**脚本化仿真，非模型**，`:38-64`）。
- `src/vln/app.py:build_simulated_loop` 通过注入的 `backend_factory` 装配；生产/CLI 代码**没有**
  任何地方把 `load_zdtaichu_runtime` 作为 `backend_factory` 传入。

→ 因此当前**存在的是“可被调用的适配器 API”，而不是“已装配的真实推理入口”**。L4 需要一个
（最小）装配点，或由测试/脚本直接调用 `ZDTaichuModelClient(...)`。

### 5.3 配置来源

- `configs/` 目录**仅有 `README.md`，无任何具体配置 schema**（`VERIFIED`）。
  `configs/README.md` 明确称“Phase 1 defines the directory only”，并列出**计划中的**
  “Model-adapter configuration: ZDTaichu5.0-9B endpoint / weights location, referenced by path or URL only”。
- 模型 ID / revision / 生成参数的**唯一来源是代码常量与构造参数**：
  `zdtaichu_backend.py:60,64,70,71`（`MODEL_ID`、`MODEL_REVISION`、
  `DEFAULT_MAX_NEW_TOKENS=1024`、`DEFAULT_DO_SAMPLE=False`），以及
  `load_zdtaichu_runtime` 的关键字默认（`use_fast=False, torch_dtype="bfloat16",
  device_map="auto", attn_implementation="sdpa", trust_remote_code=True`）。
- **无环境变量/外部配置读取路径**：`zdtaichu_backend.py` 不读取任何 env（`VERIFIED`，全文无
  `os.environ`/`getenv`）。`__main__.py` 只读 `VLN_KERNEL_HOST_EXE`（与模型无关）。
- **远程服务接口：** 代码中**不存在**任何 HTTP 客户端/端点调用路径（模型经
  `transformers.from_pretrained`，非自建远程服务）。**未发送任何请求。**
- **完整性/回退：** 未见重试；`from_pretrained` 的本地/远程解析由 transformers 内部负责
  （本次未验证离线行为）。

### 5.4 输出与异常处理

- 适配器**原样返回**解码文本，**不做任何修复/剥离**（`zdtaichu_backend.py` 模块 docstring 与
  `:332` 明确）。
- 所有 加载/processor/generate/切片/解码 异常 → `ModelCallError`
  （`zdtaichu_backend.py:301-330`、`:339-350`）。
- **超时限制：无**（`model.generate` 未设超时）；**输出长度限制：** `max_new_tokens=1024`
  （构造参数，`zdtaichu_backend.py:70,283`）。
- **重试：无**（`_load_runtime` 失败后下次 `generate` 会重试加载一次，但无循环重试）。

---

## 6. 视觉输入链路现状

| 项 | 结论 | 证据 |
|---|---|---|
| 项目实际构造的模型输入 | `PreparedObservation{text: str, images: tuple}` | `zdtaichu_client.py:66-78` |
| 是否支持图像 | **结构上支持**：`images` 为图像对象元组；`DefaultObservationEncoder` 支持 `str` 与 **PIL `Image.Image`** | `zdtaichu_client.py:110-134` |
| 图像如何进入模型 | `_build_messages` 将每个 image 转为 `{"type":"image","image":<obj>}`，text/instruction 合并为 `{"type":"text","text":…}`，组成 Qwen 风格 messages | `zdtaichu_backend.py:179-208` |
| 图像对象是否会被误当文本 | **否**（对 `str`/`bytes` 显式拒绝） | `zdtaichu_backend.py:158-176`：`str`（URL 或本地路径）与 `bytes`/`bytearray` 一律抛 `UntrustedImageInputError`；只接受内存图像对象 |
| 是否已有可复用视觉封装 | `DefaultObservationEncoder`（str/PIL）+ `CompositeObservationEncoder`（`Response` → 反馈文本，或委托 default） | `zdtaichu_client.py:110-134`；`observation.py:201-224` |
| 视觉输入是否已在项目中**被实际使用/验证** | **否** `NOT_VERIFIED` | 所有闭环/E2E 测试与 `__main__.py` 的观测输入均为 **`str`**（如 `"a parking-lot scene"`）；仓库内**无摄像头/图像采集源**，**无任何用例向模型传入真实图像** |

**网络风险（`VERIFIED`，静态源码）：** 模型仓库自定义代码 `vision_utils.py`
（pin revision）在图像值为 `http(s)://` 时会执行 `requests.get(...)`。
本项目的适配器**在图像进入 processor 前即拒绝 `str`/`bytes`**（`zdtaichu_backend.py:158-176`），
因此**本项目路径不会触发该网络访问**。（模型自定义代码本身**尚未逐行审计**，见 §11。）

**最小视觉缺口（若要 L4 视觉推理）：**
1. 需要一个**真实图像来源**（本机图片文件 → `PIL.Image.open` 得到内存对象）。当前项目无此来源。
2. 需要确认模型在该图 + 指令下能被提示到输出契约 JSON（见 §7 R3 缺口）。
3. 上述均不要求修改现有编码器接口；`DefaultObservationEncoder` 已接受 PIL 对象。

**明确否定：** 本报告**不**依据模型宣传材料推断“视觉能力已接通”。当前可确证的仅为**代码路径
支持内存图像对象**，**无真实图像推理证据**。

---

## 7. 模型输出到 `AgentIntent` 的契约审查（Phase 3）

追踪路径：`模型输入 → ModelClient → 原始输出 → parse_model_output → AgentIntent → Request → Host IPC → Runtime`。

### 7.1 逐问回答

1. **模型必须返回什么格式？** **恰好一个紧凑 JSON 对象**，顶层字段**恰为**
   `{contract_version, intent_id, action, target}`（`model_output.py:138-163`；`MODEL_OUTPUT_CONTRACT.md §1-2`）。
2. **是否要求严格 JSON？是否允许 Markdown 代码围栏？** 要求严格 JSON；**不接受** Markdown 围栏、
   前后解释文本或任何包装（仅允许单个对象周围的空白）。`VERIFIED`（`model_output.py:113-135`；契约文档 §4）。
3. **`AgentIntent` 必需字段/允许动作/类型与边界？**
   - `contract_version` 恰为字符串 `"1"`；`intent_id` 非空非空白且 ≤128；`action` 恰为
     `"parking.move"`（v1 唯一动作）；`target` 恰含 `x`/`y`/`heading` 三个**有限数值**（米/弧度）；
     `heading` 构造时归一化到 `[-π, π)`；`bool` 冒充数值被拒；**未知字段一律拒绝**。
   - 证据：`agent_intent.py:46-59,123-200,245-278`。
4. **未知字段/缺失字段/非法数值/非 JSON/超长/空输出如何处理？**
   - 三层拒绝（各自独立）：`ModelOutputParseError`（非 JSON、截断、尾随内容、重复键、非标准常量、
     顶层非对象、空/空白）、`ModelOutputShapeError`（顶层字段集合不符）、
     `ModelOutputValidationError`（内容被 `AgentIntent` 拒绝）。`model_output.py:59-85,113-163`。
   - **空输出**在**循环层**先于 parse 被判为**模型显式停止**（`MODEL_STOP`），不属于 parse 错误
     （`pipeline.py:212-215`）。**超长**由 `max_new_tokens=1024` 约束（生成侧），非解析侧限制。
5. **模型输出是否可能绕过严格解析直接进入执行路径？** **未发现绕过路径**（`VERIFIED`）：
   - 单轮 `run_parking_intent` 中 `parse_model_output` 先于 `request_builder`/`HostClient`
     （`pipeline.py:93-98`）。
   - 循环中 `AgentIntentError` → `INVALID_OUTPUT` 且**不构造 Host**（`pipeline.py:217-220`）。
   - `build_request` **仅接受 `AgentIntent` 实例**，否则 `TypeError`（`request_builder.py:40-44`）→
     未校验原始 JSON **无法**抵达 Host。
6. **解析器能否区分“提出意图”与“获得执行授权”？** 能，且**明确**：解析成功**仅**得到一个
   已校验的 intent 值；**它不等于授权、提交或执行**（`model_output.py` docstring；
   `MODEL_OUTPUT_CONTRACT.md §4` 末段）。真正的执行闸门在 **Agent-Kernel Host** 的能力注册/执行路径。
7. **Capability 执行失败时是否避免伪造成功？** 是（L3 已验收）：失败返回 `failed` 状态，
   `output is None`，`ok is False`，无伪造成功（见 `M1-VLN-AVP-INTEGRATION-01-ACCEPT_REPORT.md`）。
8. **哪些验证有自动化测试，哪些只是静态推断？**

### 7.2 契约相关的自动化测试覆盖（本次 `--collect-only` 实测计数，`VERIFIED`）

| 测试文件 | 收集用例数 | 覆盖 |
|---|---|---|
| `tests/vln/test_model_output.py` | **53** | parse/shape/validate 三层拒绝、重复键、非标准常量、截断、尾随内容等 |
| `tests/vln/test_intent.py` | **61** | `AgentIntent`/`Target` 字段、类型、范围、归一化、未知字段 |
| `tests/vln/test_zdtaichu_backend.py` | **50** | 惰性加载、输入构造、Processor/生成/解码契约、网络输入防护、**T8：`<think>` 前缀被严格 parser 拒绝且不触碰 Host、后端不剥离该前缀** |
| `tests/vln/test_zdtaichu_client.py` | **26** | 客户端惰性装配、编码器拒绝、错误映射 |
| `tests/vln/test_vlm_model_client.py` | **8** | `MockModelClient` / `ModelCallError` |
| `tests/vln/test_pipeline.py` | **31** | 单轮/循环顺序、失败关闭、`INVALID_OUTPUT` 不构造 Host |

**关键测试（`VERIFIED`，直接读取 `tests/vln/test_zdtaichu_backend.py:631-660`）：**

- `test_raw_output_is_returned_verbatim_without_think_stripping`（`:631`）——后端**不**剥离 `<think>`。
- `test_thinking_prefixed_output_is_rejected_by_the_strict_parser`（`:636`）——`<think>…</think>\n{json}`
  被 `parse_model_output` 以 `ModelOutputParseError` **拒绝**。
- `test_invalid_model_output_never_reaches_the_host`（`:652`）——非法输出下 **Host 从未被调用**。

**证据分级：** 上述测试全部使用 **fake/脚本化 backend**（无真实模型、无权重、无 GPU）。
因此“thinking 输出会失败关闭”是 **`VERIFIED` 于 fake 输出**，**并非**真实模型行为的验证。

### 7.3 契约与执行链路的已知不匹配（`VERIFIED`，静态）

- **R3（格式指令缺口）：** 现有链路**没有任何**“必须输出 JSON 契约”的指令。`__main__.py` 默认
  instruction 为 `"park at the target"`（`:76`），`app.py` **原样透传** instruction；
  `zdtaichu_backend._build_messages` 仅把 `text` 与 `instruction` 拼接（`:204-207`）。
  → 在**无格式指令**下，模型（尤其默认开启 thinking）**很可能**输出不符合契约的内容。
- **B1（thinking vs 严格 JSON 冲突）：** 历史报告 `06A`/`08A`/`08B-PREP` 记录——`` 相关
  chat 模板默认 `enable_thinking` 未定义 → **思考开启**，默认输出形如 `\n…\n\n\n{json}`；
  而 `parse_model_output` 要求纯 JSON，会 fail-closed 拒绝。**本次未独立复核模型侧源码**
  （模型资产不在本机，禁止联网），该冲突记为本报告**未独立复核的历史结论**
  （见 §11 证据上界）。
- **不匹配的最小差异表（不改契约，仅登记）：**

| 环节 | 现有实现期望 | 真实模型（据历史报告）可能产出 | 处置方向（需授权） |
|---|---|---|---|
| 生成侧提示 | instruction 原样透传，无格式约束 | 自然语言/thinking 包装 | 增补**固定格式指令**（最小改动：调用点传 instruction，不改适配器） |
| 生成侧模板 | `from_messages` 不透传 `enable_thinking` | 默认开思考 | 需决策：验证 `enable_thinking=False` 是否可得（可能须绕 `from_messages`，影响图像组装），或加**窄桥接层** |
| 解析侧 | 严格纯 JSON | 可能 `…{json}` | **不得放宽 parser**；若需桥接，须独立任务 + 离线 fixture 测试 |

---

## 8. L4 准入矩阵

| 维度 | 状态 | 说明 |
|---|---|---|
| 模型身份/revision（代码常量） | `READY` | `MODEL_ID`/`MODEL_REVISION` 已在代码中固定（`zdtaichu_backend.py:60,64`） |
| 模型资产（本机） | `BLOCKED` | `NOT_FOUND`；需授权获取 ≈18.24 GiB（5 分片，历史报告值） |
| 推理依赖（目标 env） | `BLOCKED` | `vln-zdtaichu` 缺全部推理依赖；base 缺 `transformers/timm/accelerate/safetensors`；已装 transformers 均 `<5.3.0` |
| GPU/驱动/磁盘 | `READY` | 2×RTX 4090 24GB，驱动 575.64.03，`/home` 可用 1.2T |
| 运行时兼容（3.13 + tf5.3 + torch2.10） | `NOT_VERIFIED` | 未安装，无法验证 |
| 适配器实现与官方调用链一致性 | `PARTIALLY_VERIFIED` | 代码与 README 示例同构（历史报告 `08B-PREP` 称已独立核实）；本次**未独立复核**模型侧源码 |
| 可运行的推理入口 | `BLOCKED` | 适配器存在但**未接入任何可运行入口**（`__main__.py` 用脚本后端） |
| 视觉输入链路 | `PARTIALLY_VERIFIED` | 代码支持 PIL 内存图像；**从未实际使用**，无图像来源 |
| 输出契约（解析侧） | `READY` | 严格契约 + 三层拒绝 + fail-closed，测试覆盖充分 |
| 输出契约（模型能否产出合规 JSON） | `NOT_VERIFIED` | 无真实推理；thinking 冲突未裁定 |
| `trust_remote_code` 执行授权 | `BLOCKED` | 未授权；自定义代码（8 文件）未逐行审计 |

**综合：L4 = `BLOCKED`。**

---

## 9. `M1-VLN-REAL-MODEL-02` 最小实施方案（建议，本次不执行）

### P0 — 阻止真实单轮推理的必要条件（必须先解决）

| # | 条件 | 直接证据 |
|---|---|---|
| P0-1 | **推理依赖未安装**（目标 env 无 torch/transformers；base 缺 transformers/timm/accelerate/safetensors；已装 transformers 均 <5.3.0） | §4.2 `find_spec` / `pip list` |
| P0-2 | **模型资产缺失**（本机无缓存、无权重、无自定义代码） | §3 `ls`/`find` |
| P0-3 | **`trust_remote_code` 未授权 + 模型自定义代码未逐行审计** | 历史报告 `06A §8`/`08B-PREP §4`（本次未独立复核模型侧） |
| P0-4 | **无可运行推理入口**：`load_zdtaichu_runtime`/`ZDTaichuBackend` 未接入任何 CLI/app 装配点 | §5.2 `grep`（仅 `__init__.py` 导出） |
| P0-5 | **无格式指令**：链路不告知模型必须输出契约 JSON（R3） | §7.3；`__main__.py:76`、`app.py`、`zdtaichu_backend.py:204-207` |
| P0-6 | **thinking/JSON 冲突未裁定**（B1） | 历史报告 `06A §5 C3`、`08A §6`（本次未独立复核） |

### P1 — 单轮推理的最低验收条件

1. **使用真实模型后端**（`ZDTaichuBackend` + `load_zdtaichu_runtime`），**非** `MockModelClient`/脚本后端。
2. 在**单独授权**下完成**一次**真实推理（固定 revision `bc125a98…`）。
3. 保存**可脱敏、可复查**的输入摘要与**逐字原始输出**证据（证据目录：任务专用临时目录）。
4. 验证输出**符合契约**，或被严格解析器**明确拒绝**（记录确切异常类型）。
5. 非法输出 / 调用异常 / （若实现）超时 → **失败关闭**，不伪造成功。
6. **不因模型输出而绕过执行授权**：先做**纯离线单轮**验证，**默认不提交 Host 执行**。
7. **Host 零调用证明**：首选“只调 `backend.generate` + `parse_model_output`，不经 pipeline/Host”；
   或注入 fail-if-called spy（注入缝已存在：`app.py:84-114`、`pipeline.py:59-98`）。

### P2 — 单轮通过后的后续工作（仅规划）

1. 将真实模型输出接入现有 Host（`parking.move` Stub 单轮仿真执行）。
2. 视 §7.3 裁定结果，决定是否需要**窄输出桥接层**（经负责人批准 + 离线 fixture 测试）。
3. 推进真实模型 **多轮反馈闭环**（L5）。

---

## 10. 必需修改与不应修改的文件清单

> **注意：以下均为“预计”，在未获授权前不得实施。** 未在证据中确认的文件名一律不臆造。

### 10.1 必需修改（预计，均需独立授权）

| 文件 | 原因 | 类型 |
|---|---|---|
| （**无需修改**即可完成 P1 实验本身）| P1 可直接调用现有 `ZDTaichuModelClient`/`ZDTaichuBackend`/`load_zdtaichu_runtime` + `parse_model_output` | — |
| `src/vln/app.py`（或新增极小入口）**仅当**需“可运行真实入口” | 当前无可运行真实装配点（P0-4） | 装配点（可选） |
| 后端/调用点的 **instruction 文本**（R3） | 需向模型提供固定 JSON 格式指令 | 调用参数（无需改适配器代码） |
| **新增**隔离的**输出桥接层**（仅当 B1 裁定为“必须剥离”） | 若模型无法关闭 thinking 且无法产出纯 JSON | 新模块（须负责人批准 + 离线测试）；**不得**放宽 `parse_model_output` |

### 10.2 可复用且不应修改的模块（`READY`）

- `src/vln/vlm/model_client.py`（`ModelClient`/`ModelCallError`/`MockModelClient`）
- `src/vln/vlm/zdtaichu_client.py`（`PreparedObservation`/`InferenceBackend`/`DefaultObservationEncoder`/
  `ZDTaichuModelClient`）
- `src/vln/vlm/zdtaichu_backend.py`（`ZDTaichuBackend`/`load_zdtaichu_runtime`）——调用链与官方 README 同构
- `src/vln/intent/model_output.py`、`src/vln/intent/agent_intent.py`（**权威契约，禁止放宽**）
- `src/vln/client/request_builder.py`（`AgentIntent → Request`，仅接受已校验 intent）
- `src/vln/pipeline.py`（fail-closed 顺序与停止语义）
- `src/vln/observation.py`（`ResponseFeedbackEncoder`/`CompositeObservationEncoder`）

### 10.3 暂时不应碰的模块

- 任何 `Agent-Kernel/` 内容（只读，禁止写入/推送）。
- `runtime_host/`（Host 已验收，禁止重建）。
- IPC 协议层 `src/vln/ipc/`（协议冻结）。
- `tests/` 既有用例（除非另立任务新增**独立**测试）。

### 10.4 需另行授权的操作

| # | 操作 | 性质 |
|---|---|---|
| G1 | 安装推理依赖（`transformers>=5.3.0`、`torch`、`torchvision`、`timm`、`accelerate`、`Pillow`、`numpy` 等，含 `+cu129` wheel；建议在 `vln-zdtaichu` 内并保留 `pip freeze` 快照） | 依赖安装 |
| G2 | 获取模型资产（≈18.24 GiB，5 分片）并按 `revision=bc125a98…` + `model.safetensors.index.json` 校验 | 模型下载 |
| G3 | 对模型自定义代码（8 文件）逐行审计并确认 | 安全审计 |
| G4 | 批准执行 `trust_remote_code` | 自定义代码执行 |
| G5 | 批准加载真实模型并执行**一次**受控单轮推理 | 模型加载 + 推理 |
| G6 | 批准任何后续代码修改（输出桥接层、格式指令、可运行入口） | 代码修改 |
| G7 | 真实推理阶段保证 **Host 零调用** | 方案已就绪（P1-7） |

---

## 11. 尚未验证的条件和阻断项

### 11.1 阻断项（阻断 L4 / `M1-VLN-REAL-MODEL-02` 执行）

| # | 阻断项 | 状态 | 最小解决方案 |
|---|---|---|---|
| B-1 | 目标 env 推理依赖缺失 | `BLOCKED` `VERIFIED` | 授权 G1，在 `vln-zdtaichu` 内安装并冻结快照 |
| B-2 | 模型资产缺失 | `BLOCKED` `VERIFIED` | 授权 G2，按 pinned revision + index 校验 |
| B-3 | `trust_remote_code` 未授权 / 自定义代码未审计 | `BLOCKED`（历史）| 授权 G3 + G4 |
| B-4 | 无可运行推理入口 | `BLOCKED` `VERIFIED` | 最小装配点（可先由测试/脚本直调，避免改生产入口） |
| B-5 | 无格式指令（R3） | `BLOCKED` `VERIFIED`（静态） | 调用点传入固定 JSON 格式指令 |
| B-6 | thinking/JSON 冲突未裁定（B1） | `NOT_VERIFIED`（未独立复核模型侧） | 单轮实验观测真实输出后裁定 |

### 11.2 非阻断项（不阻断规划/准备）

- 运行时组合（3.13 + tf5.3 + torch2.10）兼容性 `NOT_VERIFIED`——需安装后验证（G1 之后）。
- `do_sample` 取值差异（`generation_config=true` vs README `false`）——决策项，当前适配器显式用 `False`。
- `attn_implementation="sdpa"` 在混合注意力骨干的可行性、单卡 bf16 显存 `NOT_VERIFIED`。
- 视觉输入**从未实际使用**：需真实图片与观察源。
- 模型自定义代码本会话未逐行审计（禁止联网）。

### 11.3 证据上界（必须明示）

本报告对**模型侧**（模型仓库源码/配置/权重）的所有陈述均来自**历史报告**
（`06A`/`08A`/`08B-PREP`），**本会话未独立复核**，因为本机无模型资产且本任务禁止联网。
本报告**独立核实**的是：本机环境（§4）、本机资产缺失（§3）、本仓库代码与契约（§5–§7）。

---

## 12. 命令清单及结果摘要

所有命令均为只读，工作目录 `/home/gaosong/Agentic_Program/VLN-AVP`。**未保存命令日志到生产目录**；
本任务未生成日志文件（如需，可写入任务专用临时目录，但本次无需）。

| # | 命令（摘要） | 结果 |
|---|---|---|
| C-1 | `git rev-parse --show-toplevel / --abbrev-ref HEAD / HEAD` | 根=/home/gaosong/Agentic_Program/VLN-AVP；main；a9ef90ae… |
| C-2 | `git status --short \| wc -l` | 58（8 M + 50 ??） |
| C-3 | `ls docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` | 不存在（无覆盖风险） |
| C-4 | `ls docs/M1-VLN-AVP-INTEGRATION-01-ACCEPT{,_REVIEW_GLM53}.md` | 均存在 |
| C-5 | `for v in HF_HOME … VLN_MODEL_PATH; do …; done` | HF_HOME/TRANSFORMERS_CACHE/HF_HUB_CACHE/MODELSCOPE_CACHE/TORCH_HOME/CUDA_VISIBLE_DEVICES/CUDA_HOME/NVIDIA_VISIBLE_DEVICES/VLN_MODEL_PATH/VLN_KERNEL_HOST_EXE **全部未设置** |
| C-6 | `ls ~/.cache/huggingface`、`ls ~/.cache/modelscope` | 均不存在 |
| C-7 | `find / -maxdepth 7 -type d -name 'models--*' -o -name '*ZDTaichu*'` | 仅无关的 deepseek-1.5B / MiniLM |
| C-8 | `find /home/gaosong -maxdepth 7 … -name '*.safetensors' …` | 无 ZDTaichu 权重 |
| C-9 | `find … -name 'vision_utils.py' -o -name 'modeling_zdtaichu*.py' …` | 无匹配 |
| C-10 | `nvidia-smi` | 2×RTX 4090 24GB；驱动 575.64.03；CUDA 12.9 |
| C-11 | `df -h` | /home 可用 1.2T；/ 可用 14G |
| C-12 | `free -h` | 251GiB 总 / 237GiB 可用 |
| C-13 | `vln-zdtaichu/bin/python -c "find_spec(...)"` | torch/transformers/torchvision/timm/PIL/numpy/requests/accelerate/safetensors **MISSING**；pygame 来自用户级 site |
| C-14 | `base python -c "find_spec(...)"` | torch/torchvision/PIL/numpy/requests present；transformers/timm/accelerate/safetensors/tokenizers **MISSING** |
| C-15 | 各 env 版本探测（`importlib.metadata`） | llama-factory/LMdrive/open-webui/fastApi 的 transformers 为 4.55–4.56（**<5.3.0**） |
| C-16 | `base python -c "torch.cuda.is_available()"` | True；device_count=2；RTX 4090 |
| C-17 | `grep -rn 'load_zdtaichu_runtime\|ZDTaichuBackend' src tests` | 仅 `vln/vlm/__init__.py` 导出，无生产装配点 |
| C-18 | `grep -rn '^import torch\|^from transformers' src/` | 无匹配（全部延迟导入） |
| C-19 | `pytest --collect-only -q`（`PYTHONDONTWRITEBYTECODE=1`、`-p no:cacheprovider`） | test_model_output 53、test_intent 61、test_zdtaichu_backend 50、test_zdtaichu_client 26、test_vlm_model_client 8、test_pipeline 31 |
| C-20 | `stat -c '%y' src/vln/**` | 源码 mtime 均早于本次会话，无漂移 |

**未执行（依授权边界）：** 未联网、未下载、未安装、未加载模型、未执行 `trust_remote_code`、
**未启动 `kernel_host`**、未提交 Capability 调用、未重建二进制、未做 git 写操作。

---

## 13. 最终工作区保护核验

| 检查 | 结果 |
|---|---|
| HEAD 是否变化 | **未变化**（`a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`） |
| 分支是否变化 | 未变化（`main`） |
| 除本报告外是否引入仓库变更 | **无**（本任务唯一写入为 `docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md`） |
| 是否修改/删除原有未提交文件 | **无** |
| 是否有模型下载/依赖安装/模型加载/Host 执行 | **无** |
| 是否有 git 写操作 | **无** |
| 是否向上游推送 | **无** |
| 是否为“收集测试”写入字节码/缓存 | 否（`PYTHONDONTWRITEBYTECODE=1` + `-p no:cacheprovider`；`__pycache__` 未被本次写入） |

> 未发现任何无法解释的差异。

---

## 14. 最终裁决

# 最终状态：`BLOCKED`

存在**明确的必要前置条件缺失**（依赖未装、资产未获取、`trust_remote_code` 未授权、
无可运行入口、无格式指令、thinking/JSON 冲突未裁定），因此**不能**进入
`M1-VLN-REAL-MODEL-02` 的**执行**阶段。**最小解决方案**见 §9（P0）与 §10.4（G1–G7）。

### 逐项回答（任务书 §十）

1. **真实模型资产是否已确认可用？** **否。** 本机 `NOT_FOUND`（检查范围见 §3）。
2. **当前是否存在可识别的真实推理入口？** **API 层存在，可运行入口不存在。**
   `ZDTaichuBackend`/`ZDTaichuModelClient`/`load_zdtaichu_runtime` 已在代码中就绪，但**未接入任何
   可运行入口**，且无依赖/资产无法运行（§5.2）。
3. **视觉输入链路是否已在本项目中得到证据支持？** **部分支持。** 代码路径支持**内存 PIL 图像**
   （`DefaultObservationEncoder` + `_build_messages`），并显式拒绝 `str`/`bytes`；
   但**从未以真实图像实际执行过**，项目内无图像来源（§6）。
4. **模型输出是否能安全进入现有 `AgentIntent` 契约？** **安全侧成立，兼容侧未验证。**
   非法/不合约输出会在 Host 之前被严格解析器拒绝且**不触发 Host**（已有测试覆盖，但为 fake 输出）；
   **真实模型能否产出合规 JSON 尚未验证**（thinking 冲突为已知风险，§7.3）。
5. **下一阶段最小改动范围是什么？** 完成 P0-1…P0-6（依赖、资产、授权、入口、格式指令、thinking 裁定）；
   P1 实验本身**可零代码修改**完成（直接调用现有适配器 + `parse_model_output`），
   尽量**不改**生产代码（§9、§10）。
6. **是否需要安装依赖/下载模型/修改配置？** **是。** 需安装推理依赖（`transformers>=5.3.0` 等，G1）
   与获取 ≈18.24 GiB 模型资产（G2）；“配置”方面需**固定格式指令**与（可选）**最小可运行入口**；
   全部需**另行授权**。
7. **哪些操作必须另行授权？** G1 依赖安装、G2 模型下载、G3 自定义代码审计、G4 `trust_remote_code`
   执行、G5 加载模型并单轮推理、G6 任何后续代码修改、G7 Host 零调用保证（方案已就绪）。

**本任务不自行批准下一阶段的下载、安装、推理、生产代码修改或 Host 执行。**

---

*报告结束。本报告中 `VERIFIED` 项均基于本次实际只读检查；模型侧结论均标注为来自历史报告、
本会话未独立复核；任何未验证事项均未包装为成功结论。*
