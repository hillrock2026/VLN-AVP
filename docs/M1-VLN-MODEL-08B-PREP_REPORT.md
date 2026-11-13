# M1-VLN-MODEL-08B-PREP — 真实模型推理前置核验与最小执行方案

**最终裁决：`ACCEPTED_WITH_NOTES`**

**三种状态的区别（全文遵守）**

| 状态 | 本报告结论 |
|---|---|
| 方案已准备 | **是** — 单轮实验方案、依赖清单、资产方案、授权清单、停止条件已完备 |
| 执行前置已满足 | **否** — 依赖未装、资产未获取、自定义代码未获执行授权、`trust_remote_code` 未授权 |
| 真实推理已成功 | **否** — 未加载模型、未推理 |

**证据等级记号**

| 记号 | 含义 |
|---|---|
| `[已独立核实]` | 本会话实际从 pin revision 官方源码/配置读取并亲眼确认 |
| `[仅与历史报告一致]` | 仅复核到“历史报告确实如此陈述”，未独立验证其对真机成立 |
| `[推断]` | 基于上述证据的推理 |
| `[尚未验证]` | 无证据，须实测/授权后确认 |

---

## 1. 最终结论与当前执行准入状态

- **模型调用契约已获本会话独立核实**（§3）：`from_messages` 签名、`enable_thinking` 无透传、图像路径、`generate`/`batch_decode` 契约、`generation_config`、自定义文件清单，均从 pin revision `bc125a98…` 官方源码**直接读取确认**，且 `config.json` 的 SHA-256 与 06A 记录逐字一致——**08A 的 R4（模型侧契约未独立复核）在本任务中已消除**。
- **07A 适配器的调用链与官方 README 示例逐句一致** `[已独立核实]`，未发现不兼容。
- **自定义代码清单已重新确认：8 个 `.py` 文件**（含 `__init__.py`），06A 正文曾出现“7 个”的旧计数（遗漏 `__init__.py`）；风险面扫描与 06A 结论一致：**仅 `vision_utils.py` 存在可由“URL 形式的图像输入”触发的网络访问**，而适配器拒绝 `str`/`bytes` 图像，该路径**不会被本项目触发** `[已独立核实]`。
- **执行前置未满足** `[已独立核实]`：`vln-zdtaichu` 环境仅含 `packaging/pip/pygame/setuptools/wheel`（无 torch/transformers）；本机无任何模型资产缓存；`trust_remote_code` 与真实推理均未授权。
- **环境硬件具备** `[已独立核实]`：2×RTX 4090 24 GB，驱动 575.64.03；`/home` 可用 1.2 TB（权重大小 18.24 GiB）。

---

## 2. 工作区保护和基线证据 `[已独立核实]`

核查时间：2026-10-15T12:36Z 起（CST 20:36 起）。

| 项 | 值 |
|---|---|
| 实际工作区（绝对路径） | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel` 一致） |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| `git status --short` | 8 已跟踪修改 / 0 删除 / 42 未跟踪；SHA-256 = `7feb31ee0e1c0bb9f8f174511d14fd6982c5ef2bef51f38ca874cd0d0fc1276e` |
| 暂存区 / stash | 空 / 空 |
| Python（本机） | `vln-zdtaichu` env 3.13.16；base 3.13.5 |

**已存在的相关报告**（均存在且未触碰）：

- `docs/M1-VLN-MODEL-08A_DECISION_REPORT.md`（08A，31151 B，mtime 2026-10-15 20:36:55 +0800）
- `docs/M1-VLN-MODEL-08A_REVIEW_GLM53.md`（GLM-5.3 独立评审，裁决 `ACCEPTED_WITH_NOTES`）
- `docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`、`docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md`

**目标报告冲突检查**：`docs/M1-VLN-MODEL-08B-PREP_REPORT.md` **不存在**（`ls` 无匹配），无覆盖风险，本次新建。

**保护措施**：本任务未修改任何现有源码/测试/配置/依赖清单/既有报告；唯一写入为本报告。全部只读核实命令无副作用（见 §10）。

---

## 3. 固定 revision 的模型调用契约核验表（§4.B）

**版本身份（分别独立核验，不混用）**：

| 项 | 值 | 方式 | 等级 |
|---|---|---|---|
| 模型仓库 ID | `TaichuAI/ZDTaichu5.0-9B` | 本仓库常量 `zdtaichu_backend.py:60` | `[已独立核实]` |
| 模型 revision | `bc125a9819a421755f4dcebe498eb81c139b65a3` | HF API `sha` + tree API | `[已独立核实]` |
| 模型仓库元信息 | `pipeline_tag=image-text-to-text`、`gated=false`、`private=false`、`lastModified=2026-09-20T08:25:39Z` | HF API | `[已独立核实]` |
| 官方代码/文档仓库 | `Taichu-AI/ZDTaichu5.0-9B`（GitHub），HEAD `10dad43419ebb2555c672553763e9b292f8c1d40`（2026-09-17，共 3 提交） | GitHub API `/commits` | `[已独立核实]` |
| 两仓库相互独立 | 是：模型仓库含权重/config/自定义代码；GitHub 仓库仅 README/docs/媒体 | tree 列表 | `[已独立核实]` |

**核验结果表**（来源均为 pin revision `bc125a98…` 的官方文件；本地副本 SHA-256 见 §9）：

| # | 契约点 | 结论 | 证据（文件:行） | 等级 |
|---|---|---|---|---|
| B1 | `from_messages` 真实签名 | `from_messages(self, messages: list, return_tensors: str = "pt", add_vision_id: bool = True, **kwargs) -> BatchFeature` | `processing.py:424-430` | `[已独立核实]` |
| B2 | 流程 | `process_vision_info(messages)` → `tokenizer.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, add_vision_id=add_vision_id)` → `self(images=…, text=prompt, videos=…, return_tensors=…, **kwargs)` | `processing.py:480,485-490,517-524` | `[已独立核实]` |
| B3 | **`enable_thinking` 是否传给聊天模板** | **否**。`apply_chat_template` 只接收 `tokenize/add_generation_prompt/add_vision_id`；`**kwargs` 被转发到 `self.__call__`（Processor 调用），**不是**聊天模板 | `processing.py:485-490 vs :517-524` | `[已独立核实]` |
| B4 | 模板 thinking 行为 | `{% if enable_thinking is defined and enable_thinking is false %}` → 输出 `<think>\n\n</think>\n\n`；`{% else %}` → 输出 `<think>\n`（开启思考） | `chat_template.jinja:149-153` | `[已独立核实]` |
| B5 | 默认路径的 thinking 状态 | `from_messages` 不透传 → `enable_thinking` **未定义** → 走 `else` → **思考开启** | `processing.py:485-490` + `chat_template.jinja:151-153` | `[已独立核实]` |
| B6 | 图像路径 | `fetch_image(ele)`：`PIL.Image.Image` → 直接使用（**无网络**）；`http(s)://` → `requests.get(..., timeout=30)`；`file://` → `Image.open`；`data:image;base64,` → 解码；其它 → 本地路径 `Image.open` | `vision_utils.py:97-130` | `[已独立核实]` |
| B7 | 图像处理参数 | `image_size=512`、`max_num_tiles=12`、`num_image_token=256`、`use_thumbnail=true`、`data_format=channels_first`、CLIP `norm_mean/std`、`rescale_factor=1/255` | `processor_config.json`、`preprocessor_config.json` | `[已独立核实]` |
| B8 | 输入键 | `model_input_names` = tokenizer 输入名 + image processor 输入名 + `["mm_token_type_ids"]` | `processing.py:415-421` | `[已独立核实]` |
| B9 | 生成入口 | 官方 README：`output_ids = model.generate(**inputs, max_new_tokens=1024, do_sample=False)`；`with torch.inference_mode():` | `README.md:488-489` | `[已独立核实]` |
| B10 | 输入 token 剔除 | `generated_ids = output_ids[:, inputs["input_ids"].shape[1]:]`（README）；适配器实现同构 | `README.md:490`；`zdtaichu_backend.py:221-250` | `[已独立核实]` |
| B11 | 解码 | `batch_decode(self, *args, **kwargs)` → `self.tokenizer.batch_decode(...)`；README 用 `skip_special_tokens=True` 取 `[0]` | `processing.py:373-378`；`README.md:491` | `[已独立核实]` |
| B12 | `generation_config` 默认 | `do_sample=true`、`bos/pad=248040`、`eos=[248044,248040,248046]`、`repetition_penalty=1.0`、`temperature=1.0`、`top_k=20`、`top_p=0.95`、`transformers_version=5.3.0` | `generation_config.json` | `[已独立核实]` |
| B13 | 模型类 / GenerationMixin | `class ZDTaichu5_0_ForConditionalGeneration(PreTrainedModel, GenerationMixin)`；`_MIN_TRANSFORMERS="5.3.0"`；运行期 `assert _version_ge(...)` 与 `assert _HAS_QWEN3_5` | `modeling.py:134,63,77,178-184` | `[已独立核实]` |
| B14 | 自定义文件完整清单 | **8 个**：`__init__.py`、`configuration.py`、`cradio_config.py`、`cradio_model.py`、`image_processing.py`、`modeling.py`、`processing.py`、`vision_utils.py` | tree API + `wc -l` | `[已独立核实]` |
| B15 | 是否有原生结构化输出/JSON 模式 | 未见任何 JSON 模式/schema 约束解码；`README.md` 无 `enable_thinking` 用法；`generation_config.json` 无相关键 | 全文件检索 | `[已独立核实]`（“未见”而非“不存在”） |
| B16 | 现有 `zdtaichu_backend.py` 兼容性 | 适配器的 `from_messages(..., return_tensors="pt")`、`.to(model.device)`、`generate(**inputs, max_new_tokens=…, do_sample=…)`、`[:, prompt_len:]`、`batch_decode(..., skip_special_tokens=True)[0]` 与 README 逐句一致 | `zdtaichu_backend.py:298,305,313-317,323,326` | `[已独立核实]` |

**关于 thinking 标签的一个未决细节** `[尚未验证]`：`<think>` / `</think>` **未**出现在 `tokenizer_config.json` 或 `config.json` 的已声明特殊 token 中（该文件只声明 `<|im_end|>`/`<|endoftext|>`/`<|image_pad|>`/`<|vision_start|>`/`<|vision_end|>`/`<|video_pad|>`）。它们的真实 token 身份在 `tokenizer.json`（19.9 MB，属 Processor 资产，按本任务边界**未下载**）。因此“`skip_special_tokens=True` 是否会剥离 `<think>`”**无法在边界内判定**，须在 08B-1 通过对真实原始输出与解码输出的对照观察确定。

**契约核验的边界声明**：以上为 pin revision 的**静态源码/配置**读取结论。它证明“源码怎么调用”，**不证明**“模型在真实运行中一定产生何种输出”。真实推理行为仍为 `[尚未验证]`。

---

## 4. 自定义代码清单与安全审查结论（§4.C）

**清单（8 个文件，pin revision `bc125a98…`）**：

| 文件 | 行数 | 顶层导入（要点） |
|---|---|---|
| `__init__.py` | 16 | 仅 re-export 4 个公开类 |
| `configuration.py` | 231 | `transformers.configuration_utils`、`.cradio_config` |
| `cradio_config.py` | 54 | `transformers.PretrainedConfig` |
| `cradio_model.py` | 699 | `torch`、`torch.nn`、`transformers.PreTrainedModel`、`contextlib`、`types.MethodType` |
| `image_processing.py` | 268 | `PIL`、`torch`、`torchvision.transforms`、`transformers.image_*` |
| `modeling.py` | 1109 | `torch`、`transformers`、`GenerationMixin`、`AutoModel`（**导入但未使用**）、`.` 相对导入 |
| `processing.py` | 529 | `numpy`、`torch`、`transformers.*`；函数内延迟 `from .vision_utils import process_vision_info` |
| `vision_utils.py` | 582 | `base64/copy/logging/math/os/sys/time/warnings/functools/io`、`numpy`、**`requests`**、`torch`、`PIL` |

**风险面扫描结论**（对 8 个文件检索 `requests./urllib/socket/subprocess/os.system/os.popen/eval(/exec(/__import__/importlib/open(/os.environ/getenv/tempfile/shutil./pickle/torch.load/from_pretrained/hf_hub_download/snapshot_download`）：

| 命中 | 位置 | 性质 | 处置 |
|---|---|---|---|
| `requests.get(image, stream=True, timeout=30)` | `vision_utils.py:119` | **唯一网络访问**，仅当 `ele["image"]` 为 `http(s)://` 时触发 | 适配器拒绝 `str` 图像（URL/路径）与 `bytes`，改用 PIL 对象 → **不触发** `[已独立核实]` |
| `Image.open(...)` ×3 | `vision_utils.py:121,123,127,130` | 本地/base64 图像读取（无写、无路径遍历） | 仅本地读取 |
| `importlib.util.find_spec("decord")` | `vision_utils.py:333-334` | **仅探测**可选视频库 | 无副作用 |
| `os.getenv("TAICHU_VIDEO_READER")` | `vision_utils.py:339` | 读环境变量（视频读取器选择） | 只读、可选 |
| `model.forward_features = MethodType(_forward_cpe, model)`；`model.cpe_video_mode = MethodType(_video_mode, model)` | `cradio_model.py:372-373` | **实例级 monkeypatch**（动态修改模型对象行为），无 `eval/exec`、无全局副作用 | 记录；属模型内部实现，需在静态审阅中知悉 |
| `setattr(ns, k, v)` | `cradio_model.py:544` | 把 dict 转成简单命名空间对象（`_as_namespace`），非文件/环境写入 | 无风险 |
| `AutoModel` 导入但未调用 | `modeling.py:62` | 死导入，**无** `from_pretrained` 调用 | 记录；非风险 |

**未命中**：`subprocess`、`os.system`、`os.popen`、`eval(`、`exec(`、`__import__`、`torch.load`、`from_pretrained`、`hf_hub_download`、`snapshot_download`、`pickle`、`shutil.`、`tempfile`、文件写入、`os.environ[...]=`。

**未审查/无法审查的部分（如实披露）**：

1. `modeling.py` 1109 行**未逐行全量审计**（本任务为风险模式定位，非逐行审阅）。其中包含自定义生成逻辑：`prepare_inputs_for_generation` 与 `_prepare_position_ids_for_generation`（3D M-RoPE 位置编码）——**属数值/正确性问题，非安全风险**，但会影响输出正确性。
2. `cradio_model.py` 699 行同样仅做风险模式扫描。
3. `Qwen3_5ForCausalLM` 来自**外部 `transformers` 库**（`modeling.py:79-90` 延迟导入），其行为不在本仓可审范围。
4. `tokenizer.json`（Processor 资产）未获取，无法核验 `<think>` token 身份与 `added_tokens` 全表。
5. 未执行任何自定义代码；以上为**静态**结论。

**审查结论**：自定义代码的**安全风险面集中于一条已被适配器封堵的网络路径**，未见动态执行/子进程/文件写入/凭据访问等高风险模式。但**逐行全量审计未完成**（尤其 `modeling.py`/`cradio_model.py`），因此**本审查结果不等于批准执行 `trust_remote_code`**。

---

## 5. 依赖、GPU、缓存和运行环境现状（§4.D）

**五种状态严格区分**：

| 状态 | 结论 | 证据 |
|---|---|---|
| ① GPU 硬件存在 | **是** | `nvidia-smi`：2×`NVIDIA GeForce RTX 4090`，各 24564 MiB，驱动 575.64.03 `[已独立核实]` |
| ② 软件依赖齐备 | **否** | `vln-zdtaichu` 的 `pip list` 仅 `packaging/pip/pygame/setuptools/wheel`；**无** torch/transformers/torchvision/timm/Pillow/numpy `[已独立核实]` |
| ③ 模型资产齐备 | **否** | `~/.cache/huggingface`、`~/.cache/modelscope` **均不存在**；全盘无 ZDTaichu 缓存 `[已独立核实]` |
| ④ 模型能够成功加载 | **未验证** | 前置 ②③ 未满足，无法进行 |
| ⑤ 真实推理成功 | **未验证** | 未执行 |

**环境明细**：

| 项 | 值 | 来源 |
|---|---|---|
| Python（VLN env） | 3.13.16 | `vln-zdtaichu/bin/python --version` |
| Python（base） | 3.13.5 | `/home/gaosong/anaconda3/bin/python --version` |
| VLN 虚拟环境 | `vln-zdtaichu`（`/home/gaosong/anaconda3/envs/vln-zdtaichu`） | `conda envs` |
| 已有非推理包 | `packaging 26.3`、`pip 26.2.1`、`pygame 2.6.1`、`setuptools 84.0.0`、`wheel 0.47.0` | `pip list` |
| GPU | 2×RTX 4090 24 GB（驱动 575.64.03） | `nvidia-smi` |
| 磁盘 | `/home` 1.7 T，可用 **1.2 T**；`/` 可用 14 G | `df -h` |
| 模型资产 | 5 分片 `model-{1..5}-of-5.safetensors`，metadata `total_size=19588395036 B` ≈ **18.24 GiB** | `model.safetensors.index.json` + tree |
| 资产缓存 | 无 | `find` |
| 适配器依赖要求 | 适配器本身仅依赖 `torch`/`transformers`（延迟导入）；`Pillow` 由 `DefaultObservationEncoder` 可选探测 | `zdtaichu_backend.py`、`zdtaichu_client.py` |
| 依赖硬约束 | `transformers>=5.3.0`（源码硬断言）；官方安装行 `transformers==5.3.0 torch==2.10.0 torchvision==0.25.0 accelerate timm` | `modeling.py:77,178`；`README.md` |
| 连通性 | `hf-mirror.com` 200、`api.github.com` 200、`raw.githubusercontent.com` 301、`modelscope.cn` 302、`huggingface.co` 直连 000（不可达） | `curl` |
| 是否有真实图像推理的必要条件 | **否**（缺 ②③，且未授权） | 综合 |

**结论**：具备**硬件**条件与**磁盘**条件；**软件依赖**与**模型资产**均缺失——这是进入真实推理的硬前置。

---

## 6. 真实单轮推理的最小实验方案（§4.E）

**本任务只冻结设计，不执行。** 依据：`parse_model_output` 契约与 `AgentIntent` 约束已由 08A 核实并获 GLM-5.3 复核 `[仅与历史报告一致]`；本会话另确认关键锚点未漂移（`model_output.py:138,150,159`；`agent_intent.py:46-59`；`pipeline.py:93,214-215,218`）`[已独立核实]`。

### 6.1 现有输出契约复核（以代码为准）

- `parse_model_output` 仅接受**恰好一个 JSON 对象**，顶层字段恰为 `{contract_version,intent_id,action,target}`（`model_output.py:138,150,159`）`[已独立核实]`。
- `AgentIntent`：`contract_version` 恰为 `"1"`；`intent_id` 非空白且 ≤128；`action` 恰为 `"parking.move"`；`target` 恰含有限数值 `x/y/heading`（`agent_intent.py`）`[已独立核实]`。
- 非法输出在 **Host 请求构造之前**被拒绝：单轮 `parse_model_output` 先于 `request_builder`/`HostClient`（`pipeline.py:93`）；循环中空输出 → `MODEL_STOP`（`pipeline.py:214-215`，**先于** parse），非空非法输出 → `INVALID_OUTPUT` 且**不构造 Host**（`pipeline.py:218` 捕获）`[已独立核实]`。
- **08A 的 R3 缺口仍然存在** `[已独立核实]`：管道无任何“必须输出 JSON 契约”的指令；`__main__.py` 默认指令为 `"park at the target"`，`app.py` 原样传递。

### 6.2 实验设计（冻结，待批准后执行）

| 要素 | 规格 |
|---|---|
| 固定模型 revision | `bc125a9819a421755f4dcebe498eb81c139b65a3` |
| 加载入口 | 现有 `load_zdtaichu_runtime(model_id=MODEL_ID, revision=MODEL_REVISION, use_fast=False, torch_dtype="bfloat16", device_map="auto", attn_implementation="sdpa", trust_remote_code=True)`（`zdtaichu_backend.py:113-155`）——**不改代码** |
| 调用路径 | 现有 `ZDTaichuModelClient(backend_factory=…, encoder=DefaultObservationEncoder())` → `ZDTaichuBackend.generate(prepared, instruction)`（`zdtaichu_client.py:154-207`；`zdtaichu_backend.py:290-332`） |
| 观测输入 | **一张受控停车场图像**，以**内存 PIL 对象**形式传入（适配器拒绝 `str` 路径/URL 与 `bytes`，见 `zdtaichu_backend.py:158-176`） |
| 指令 | **固定、显式的格式指令**：明确要求“只输出符合 `{"contract_version":"1","intent_id":…,"action":"parking.move","target":{"x":…,"y":…,"heading":…}}` 的单个 JSON 对象，不要输出任何解释或 `Thinking` 内容”。目的是判断模型在**最优提示**下能否遵循契约（约束实验的变量） |
| 生成参数 | `max_new_tokens=1024`、`do_sample=False`（现有默认，不预调） |
| 记录项（按优先级排序） | ① 原始输出字符串（逐字，写入证据日志）；② `type(raw_text)`；③ JSON 完整性特征（是否为完整闭合的单个 JSON 对象）；④ `parse_model_output` 接受/拒绝结果；⑤ 若拒绝，**确切异常类型**（`ModelOutputParseError`/`ModelOutputShapeError`/`ModelOutputValidationError`）；⑥ 停止原因（若经由循环路径，`MODEL_STOP`/`INVALID_OUTPUT` 等）与异常类型；⑦ 该输出是否含 `Thinking` 标签；⑧ **生成 token 数——当前接口不可直接获得**：`ZDTaichuModelClient.generate` 与 `ZDTaichuBackend.generate` 均只返回 `str`（`zdtaichu_client.py:183,202,207`；`zdtaichu_backend.py:290,332`），不暴露 `output_ids` 或任何 token 计数。替代做法仅可记录 **近似** token 数（用 Processor tokenizer 对原始输出**重编码**计数，受 `skip_special_tokens` 与模板重编码影响，**不等于**实际生成 token 数）与**输出字符长度**，用于推断截断；如需真值，须按 G6 另立批准的接口变更 |
| Host 零调用证明 | 使用 **fake/空 `host_client_factory`**（注入缝已存在：`app.py:84-114`、`pipeline.py:59-98`），并**双保险**：调用 `run_parking_intent(..., host_client_factory=<fail-if-called spy>)`，断言在输出非法时 **Host 从未被构造/调用**；或**直接只调用 backend.generate + parse_model_output**，完全不经过 pipeline/`build_request`/`HostClient`（推荐的首选方式，物理上无 Host 路径） |
| 禁止事项 | 不修改 parser、不放宽校验、不从 thinking/解释文本猜测动作、目标坐标或方向；**不为取得 token 数而修改现有后端接口或新增任何模型执行路径**；输出不符合契约即**保留证据并失败关闭** |

### 6.3 判据（通过 / 阻断）

| 结果 | 判定 |
|---|---|
| 输出为纯 JSON 且 `parse_model_output` 接受 | 记录为**单例成功**；**仍不得**推定“可靠支持”（§4.E-8） |
| 输出含 `Thinking` 包装但被 parser 拒绝、Host 零调用 | **实验通过**（失败关闭得到真实模型实例验证）；thinking 冲突仍需方案裁定 |
| 出现截断特征（输出 JSON 未完整闭合，或近似 token 数接近 `max_new_tokens=1024`） | 记录；作为方案裁定输入，**不得**在 08B-1 顺手调参 |
| Host 被调用 | **立即阻断并停止**（安全边界破坏） |
| 模型加载/推理报错 | 保留完整日志与栈、停止；**不得**绕过或降级校验 |

### 6.4 本实验不覆盖的范围

不验证物理可行性、不验证 Agent-Kernel 执行路径、不做多轮闭环、不做参数寻优、不做多图/视频。

---

## 7. 逐项授权清单（§4.F）

**默认状态一律为“未批准”。** 下列每项均需负责人**分别明确授权**：

| # | 事项 | 状态 | 责任边界 |
|---|---|---|---|
| G1 | 推理依赖安装（transformers==5.3.0、torch==2.10.0、torchvision==0.25.0、accelerate、timm、Pillow、numpy 等，及 `+cu129` wheel） | **未批准** | 需负责人授权；建议先在 `vln-zdtaichu` 内并保留 `pip freeze` 快照以便回退 |
| G2 | 模型资产获取（≈18.24 GiB，5 分片）与 pin revision 校验 | **未批准** | 需授权；建议以 `revision=bc125a98…` + `model.safetensors.index.json` 校验；来源限 `hf-mirror.com`（`huggingface.co` 直连不可达） |
| G3 | 自定义代码审查结果确认（含 `modeling.py`/`cradio_model.py` 逐行审计） | **未完成/未批准** | 本任务仅完成风险模式扫描；逐行全量审计需另立任务 |
| G4 | 批准执行 `trust_remote_code`（将执行 §4 的 8 个文件） | **未批准** | 需负责人在 G3 结论基础上明确批准 |
| G5 | 批准加载真实模型并执行**一次**真实单轮推理 | **未批准** | 需授权；范围严格限于 §6.2 |
| G6 | 批准任何后续代码修改（如输出桥接层、输入格式指令） | **未批准** | 任何修改须独立任务 + 独立评审；本任务不做任何修改 |
| G7 | 真实推理阶段保证 **Host 零调用** | **方案已就绪（§6.2）** | 由“只调 backend + parser、不经 pipeline/Host”实现；或注入 fail-if-called spy |

---

## 8. 阻断项、非阻断项与下一步建议

### 8.1 阻断项（阻断 08B **执行**）

| # | 事项 | 性质 |
|---|---|---|
| X1 | 依赖未安装（G1） | 硬前置；无 torch/transformers 无法加载 |
| X2 | 模型资产未获取（G2） | 硬前置 |
| X3 | `trust_remote_code` 未授权 + 逐行审计未完成（G3/G4） | 安全前置 |
| X4 | 真实推理未授权（G5） | 授权前置 |
| X5 | thinking/JSON 冲突未作实测裁定 | 功能性前置（08B-1 的产物） |

### 8.2 非阻断项（不阻断规划/准备）

| # | 事项 | 说明 |
|---|---|---|
| Y1 | `<think>` token 身份未定（§3 未决细节） | 08B-1 通过解码对照确定，无需前置 |
| Y2 | `do_sample=false` 与 `generation_config` 的 `do_sample=true` 冲突 | 已作为构造参数暴露；08B-1 使用 `False` |
| Y3 | 权重完整性基准（ModelScope 逐文件 SHA-256 是否采信） | 建议采用并记录 |
| Y4 | `modeling.py` 自定义 M-RoPE 生成逻辑未逐行审阅 | 影响正确性而非安全；可随 G3 一并处理 |
| Y5 | `AutoModel` 死导入、`cradio_model.py` 实例级 monkeypatch | 实现细节，记录备查 |

### 8.3 推荐的下一任务及最小范围

**`M1-VLN-MODEL-08B0`（依赖与资产准备，最小范围）**：在**单独授权**下执行 G1 + G2；安装后做 `pip check` + import 冒烟（`import torch, transformers` 与 `AutoProcessor.from_pretrained(..., revision=bc125a98…)` 的 **Processor-only** 加载，`trust_remote_code` 在 G4 授权后）。**不加载权重、不 `generate()`、不触 Host。**
随后 **`M1-VLN-MODEL-08B1`**：在 G5 授权下执行 §6.2 的**单轮受控推理**（Host 零调用）。

---

## 9. 证据来源、路径与版本链接

**官方固定版本（只读核验）**

- 模型仓库：`https://hf-mirror.com/TaichuAI/ZDTaichu5.0-9B`（revision `bc125a9819a421755f4dcebe498eb81c139b65a3`）
- 文件树：`https://hf-mirror.com/api/models/TaichuAI/ZDTaichu5.0-9B/tree/bc125a98…?recursive=true`（42 项）
- 代码/文档仓库：`https://api.github.com/repos/Taichu-AI/ZDTaichu5.0-9B/commits` → HEAD `10dad43419ebb2555c672553763e9b292f8c1d40`（2026-09-17，共 3 提交）

**本会话下载的文本源文件（仅源码/配置，**未**下载权重或 `tokenizer.json`）；本地副本**：`/tmp/zdt-verify/`**

| 文件 | 字节 | SHA-256（前缀） |
|---|---|---|
| `__init__.py` | 487 | `854a695a9b3732f6` |
| `configuration.py` | 9699 | `57a04f680bcbaede` |
| `cradio_config.py` | 2049 | `4971a6d6c0abb55e` |
| `cradio_model.py` | 26514 | `4c4d3bafb13cd472` |
| `image_processing.py` | 10095 | `a68a34f5426b1886` |
| `modeling.py` | 50552 | `b3f46b9f16356637` |
| `processing.py` | 27232 | `0e1fe5d7706886a4` |
| `vision_utils.py` | 22068 | `f4eb3b4b28886f35` |
| `chat_template.jinja` | 7756 | `a4aee8afcf2e0711` |
| `config.json` | 11200 | `02c34050…`（**与 06A 记录逐字一致**） |
| `generation_config.json` | 284 | `fc84e407226adee4` |
| `processor_config.json` | 724 | `ca2ea029533bcad9` |
| `preprocessor_config.json` | 528 | `a9bd6d2e6a32ed98` |
| `tokenizer_config.json` | 930 | `78311f543bf15a71` |
| `README.md` | 22696 | `c47e34f33e04b4af` |
| `model.safetensors.index.json` | 73674 | `4966ca30211015e6` |

**本仓库源码锚点（本会话确认未漂移）**

- `src/vln/vlm/zdtaichu_backend.py`：`60`(MODEL_ID)、`64`(MODEL_REVISION)、`70-71`(默认参数)、`113-155`(load)、`158-176`(图像拒绝)、`179-208`(消息构造)、`221-250`(切片)、`290-332`(generate)
- `src/vln/vlm/zdtaichu_client.py`：`66-78`(PreparedObservation)、`137-150`(InferenceBackend)、`154-219`(客户端)
- `src/vln/intent/model_output.py`：`138`、`150`、`159`
- `src/vln/intent/agent_intent.py`：`46`、`49`、`53`、`56`、`59`
- `src/vln/pipeline.py`：`59-98`(单轮)、`111-151`(停止原因)、`154-238`(循环)、`93`、`214-215`、`218`
- `src/vln/app.py`：`84-114`(组合根/注入缝)；`src/vln/__main__.py`：`76`(默认指令)

---

## 10. 未执行操作声明

**本任务实际执行（全部只读）**：只读核实工作区/Git；只读读取本仓库源码与既有报告；对本任务报告目标路径做存在性检查；只读检查环境（`pip list`/`python --version`/`nvidia-smi`/`df`/缓存 `find`）；`curl` 只读访问官方公开仓库的**元数据与文本源码/配置**；只读静态审查自定义代码；新建本报告。

**本任务未执行**：

- 未修改任何现有源码/测试/配置/依赖清单/既有报告；未覆盖或删除任何文件。
- 未执行任何 Git 写操作（`add/commit/push/reset/clean/checkout/stash`）。
- 未安装/升级/卸载任何依赖。
- **未下载模型权重**（`.safetensors`）；**未下载** `tokenizer.json` 等 Processor 二进制资产。
- 未加载模型、未执行真实推理、未执行 `trust_remote_code` 自定义代码。
- 未调用 Host、未触发 Agent-Kernel 执行路径。
- 未把任何未执行的真实推理表述为成功。

**边界披露**：本任务产生了对官方公开仓库的只读网络访问（元数据 + 文本源码/配置，共 16 个文本文件落盘至仓库外的 `/tmp/zdt-verify/`）。该访问依据任务 §3「对官方公开仓库进行只读核验」的允许项执行；未获取任何权重或二进制 Processor 资产。
