# M1-VLN-REAL-MODEL-04B — 补齐 15 个模型文件 + 阶段门状态报告

**报告路径：** `docs/M1-VLN-REAL-MODEL-04B_ASSET_COMPLETION_AND_STAGE_GATES.md`（写入前已确认不存在）
**执行时间：** 2026-10-16 12:20 – 12:45 (+08:00)
**资产目录：** `/home/gaosong/models/ZDTaichu5.0-9B/`（仓库之外，21 个文件，19,608,734,556 B）
**证据目录：** `/tmp/vln-04b/`

## 阶段状态总览

| 阶段 | 状态 | 说明 |
|---|---|---|
| **阶段 A（补齐 15 文件）** | **`PASS`** | 15/15 下载并逐字校验通过；原 6 文件未触碰 |
| **G3（真实模型加载与最小推理）** | **`BLOCKED`** | **卡在授权门**：加载**必须** `trust_remote_code=True` 并执行 8 个自定义代码文件；须负责人**明确批准**（见 §3） |
| **G4（真实视觉输入与停车意图）** | **`NOT_STARTED`** | 依赖 G3 |
| **G5（Agent-Kernel 意图提交与 Stub 执行）** | **`NOT_STARTED`** | 依赖 G4 |

> 本任务**未**加载模型、**未**执行推理、**未**启用 `trust_remote_code`、**未**执行自定义代码、
> **未**启动 Host/Runtime/Capability、**未**调用 `parking.move`、**未**安装依赖、**未**修改任何生产文件。

---

## 1. 阶段 A：15 个文件补齐结果

### 1.1 精确清单与校验（`MEASURED`，完整证据 `/tmp/vln-04b/verify15.txt`）

来源：**ModelScope**，URL 形式
`https://modelscope.cn/api/v1/models/TaichuAI/ZDTaichu5.0-9B/repo?Revision=<per-file rev>&FilePath=<path>`
（**逐文件固定 revision，未使用可变 `master`**；下载采用 `.<file>.part` 临时文件 + 完成后原子 `mv`）。

| # | 文件 | 用途 | 固定 revision | 预期=实际大小 | 预期 SHA-256 = 实际 | 判定 |
|---|---|---|---|---|---|---|
| 1 | `config.json` | 模型配置（`auto_map`/`model_type`） | `2647298073…` | 11,200 ✅ | `02c340502872ebe9…` ✅ 逐字 | **PASS** |
| 2 | `model.safetensors.index.json` | 分片索引（分片加载必需） | `2647298073…` | 73,674 ✅ | `4966ca30211015e6…` ✅ 逐字 | **PASS** |
| 3 | `tokenizer_config.json` | Tokenizer 配置 | `2647298073…` | 930 ✅ | `78311f543bf15a71…` ✅ 逐字 | **PASS** |
| 4 | `preprocessor_config.json` | 图像预处理参数 | `2647298073…` | 528 ✅ | `a9bd6d2e6a32ed98…` ✅ 逐字 | **PASS** |
| 5 | `processor_config.json` | Processor 组装配置 | `2647298073…` | 724 ✅ | `ca2ea029533bcad9…` ✅ 逐字 | **PASS** |
| 6 | `chat_template.jinja` | 提示词模板（★见 §1.3） | **`64257a5b78a9…`** | 7,757 ✅ | `d2cb9a5730cdd5f4…` ✅ 逐字 | **PASS** |
| 7 | `generation_config.json` | 生成默认参数 | `2647298073…` | 284 ✅ | `fc84e407226adee4…` ✅ 逐字 | **PASS** |
| 8 | `__init__.py` | 自定义代码包入口 ★代码 | `2647298073…` | 487 ✅ | `854a695a9b3732f6…` ✅ 逐字 | **PASS** |
| 9 | `configuration.py` | `ZDTaichu5_0_Config` ★代码 | `2647298073…` | 9,699 ✅ | `57a04f680bcbaede…` ✅ 逐字 | **PASS** |
| 10 | `cradio_config.py` | 视觉编码器配置 ★代码 | `2647298073…` | 2,049 ✅ | `4971a6d6c0abb55e…` ✅ 逐字 | **PASS** |
| 11 | `cradio_model.py` | 视觉编码器实现 ★代码 | `2647298073…` | 26,514 ✅ | `4c4d3bafb13cd472…` ✅ 逐字 | **PASS** |
| 12 | `image_processing.py` | `ZDTaichu5_0_ImageProcessor` ★代码 | `2647298073…` | 10,095 ✅ | `a68a34f5426b1886…` ✅ 逐字 | **PASS** |
| 13 | `modeling.py` | `ZDTaichu5_0_ForConditionalGeneration` ★代码 | `2647298073…` | 50,552 ✅ | `b3f46b9f16356637…` ✅ 逐字 | **PASS** |
| 14 | `processing.py` | `ZDTaichu5_0_Processor`（含 `from_messages`）★代码 | `2647298073…` | 27,232 ✅ | `0e1fe5d7706886a4…` ✅ 逐字 | **PASS** |
| 15 | `vision_utils.py` | 图像/视频预处理工具 ★代码 | `2647298073…` | 22,068 ✅ | `f4eb3b4b28886f35…` ✅ 逐字 | **PASS** |

- 完整 64 位 SHA-256 全值见证据文件；上表为便于阅读做了中段省略，**比较基于全值**。
- 15 文件合计 **243,793 B**。
- **★代码** = 属于 `trust_remote_code` 将执行的自定义 Python 文件（共 8 个）。

### 1.2 原有 6 个文件未被触碰（`MEASURED`）

5 个 `model-*-of-5.safetensors`（mtime 10:37–11:37）与 `tokenizer.json`（10:28）**mtime 未变**，
SHA-256 复核仍与已批准预期值逐字一致。资产目录现有 **21** 个文件，**无 `.part` 残留**。

### 1.3 ★ 需负责人决策：`chat_template.jinja` 版本差异（`B-5`，仍未关闭）

| 来源 | 版本 | 大小 | SHA-256 |
|---|---|---|---|
| **ModelScope（本次下载）** | 提交 `64257a5b78a96e7ce4a1c9f10699ea65c350f595`（`refresh chat_template.jinja checksum metadata`） | **7,757 B** | `d2cb9a5730cdd5f44bce3ada2dc1b0e00c6c59788b6d1c4d8d49c40a274dffb0` |
| HF 固定 revision `bc125a98…`（元数据） | 该 revision 下的版本 | **7,756 B**（内容不同） | HF 未提供非 LFS 文件摘要 |

本次按“**优先使用已批准的 ModelScope 固定 revision**”下载了 ModelScope 版本，并**完整记录差异**。
**该选择在加载前仍需负责人确认**（它直接决定 thinking 行为与提示词内容）。
**备选**：若负责人要求与 HF 固定 revision 对齐，需从授权来源另取 7,756 B 版本后替换。
→ **不视二者等价；本次未擅自统一。**

---

## 2. G3 准入条件核对（`MEASURED` / `STATIC`）

| # | 准入条件 | 结果 |
|---|---|---|
| 1 | 15 文件已核验，原 6 文件仍通过 | ✅ 21/21 PASS |
| 2 | 配置/Tokenizer/视觉处理器/实现入口已识别 | ✅ `config.json` 的 `auto_map` 明确指向 5 个自定义类 |
| 3 | Python 环境、依赖版本、GPU 型号与可用显存已确认 | ✅ Py 3.13.16；torch 2.10.0+cu129；transformers 5.3.0；2×RTX 4090（compute 8.9，空闲 23.0/22.1 GiB）；bf16 支持 = True |
| 4 | 自定义代码/依赖执行/安全风险已说明 | ✅ 见 §3.1 |
| 5 | 有独立最小可重复、且不调用 Agent-Kernel 的测试方案 | ✅ 见 §3.4 |

**准入第 1–3、5 项满足；第 4 项已说明，但由此触发 G3 执行边界的“自定义代码”门（§3）。**

---

## 3. G3 = `BLOCKED`（授权门）

### 3.1 为什么必须执行自定义代码（`STATIC`，决定性证据）

1. `config.json`：`model_type = zdtaichu5_0`、`architectures = ["ZDTaichu5_0_ForConditionalGeneration"]`，
   且 `auto_map` 将全部入口指向**模型仓库内的自定义模块**：
   ```
   AutoConfig        -> configuration.ZDTaichu5_0_Config
   AutoImageProcessor-> image_processing.ZDTaichu5_0_ImageProcessor
   AutoModel         -> modeling.ZDTaichu5_0_ForConditionalGeneration
   AutoModelForCausalLM -> modeling.ZDTaichu5_0_ForConditionalGeneration
   AutoProcessor     -> processing.ZDTaichu5_0_Processor
   ```
2. **本机 transformers 5.3.0 无原生支持**：`transformers/models/` 无 `zdtaichu*`/`cradio*` 目录；
   `--include='*.py'` 全量检索 `zdtaichu` **零命中**；auto 映射中无 `zdtaichu5_0` 注册。

→ **结论：`AutoProcessor/AutoModel.from_pretrained` 必须 `trust_remote_code=True`，否则必然失败；
加载即执行上述 8 个自定义 `.py` 文件。** 这正落在 G3 边界要求的“先报告并停止等待批准”情形。

### 3.2 将执行的代码文件与执行路径（供负责人审阅）

- **文件（8 个，共 146,608 B）**：`__init__.py`(16 行)、`configuration.py`(231)、`cradio_config.py`(54)、
  `cradio_model.py`(699)、`image_processing.py`(268)、`modeling.py`(1109)、`processing.py`(529)、
  `vision_utils.py`(582)。
- **执行路径**：`transformers.dynamic_module_utils` 从本地目录加载上述模块（`has_local_code` 分支），
  随后 `AutoConfig/AutoProcessor/AutoModel` 实例化其中的类。
- **适配器侧入口**：`src/vln/vlm/zdtaichu_backend.py:load_zdtaichu_runtime()`
  （默认 `trust_remote_code=True`，且**会**沿本地路径执行自定义代码）。

### 3.3 安全风险（静态扫描，`STATIC`）

对 8 个文件扫描 `requests/urllib/socket/subprocess/os.system/os.popen/eval/exec/__import__/importlib/open/os.environ/torch.load/from_pretrained/pickle`：

- **仅 `vision_utils.py` 有命中**：
  - `:119` `requests.get(image, stream=True, timeout=30)` —— **网络访问**，仅当图像值为 `http(s)://` 时触发；
  - `:123/:127/:130` `Image.open(...)` —— 本地路径 / `file://` / `base64` 解码；
  - `:333` `importlib.util.find_spec("decord")` —— 仅探测。
- 其余 7 个文件：**无**命中。
- **缓解（既有）**：适配器 `_reject_untrusted_image`（`zdtaichu_backend.py:158-176`）在图像进入 processor 前
  **拒绝 `str`（URL/路径）与 `bytes`**，故本项目路径**不触发**该网络访问。
- **未做**：`modeling.py`(1109 行) 与 `cradio_model.py`(699 行) 的**逐行**审计（属 G3 审查范围，本次未授权）。

### 3.4 已就绪的最小验证方案（不调用 Agent-Kernel）

外置脚本（仓库外、`PYTHONPATH=src`、`HF_HUB_OFFLINE=1`/`TRANSFORMERS_OFFLINE=1`）：

```python
from vln.vlm.zdtaichu_backend import load_zdtaichu_runtime, ZDTaichuBackend
from vln.vlm.zdtaichu_client import PreparedObservation
from vln.intent import parse_model_output
LOCAL = "/home/gaosong/models/ZDTaichu5.0-9B"
backend = ZDTaichuBackend(
    runtime_factory=lambda: load_zdtaichu_runtime(model_id=LOCAL, revision=None),
    max_new_tokens=1024, do_sample=False)
raw = backend.generate(PreparedObservation(text="a parking-lot scene: target slot ahead-left"),
    'Only output one JSON object: {"contract_version":"1","intent_id":"...","action":"parking.move",'
    '"target":{"x":..,"y":..,"heading":..}}. No explanation.')
print("RAW:", repr(raw))                     # 逐字保留
try:    print("ACCEPTED:", parse_model_output(raw))
except Exception as e: print("REJECTED:", type(e).__name__, e)
```
**Host 零调用**：脚本不 import/构造 `HostClient`；不调用 `parking.move`。

### 3.5 替代方案（供负责人权衡）

| 方案 | 可行性 | 说明 |
|---|---|---|
| A. 批准 `trust_remote_code=True` 并完成 8 文件逐行审计 | **可行（推荐路径）** | 需 G3 批准；审计重点 `modeling.py`/`cradio_model.py`；网络路径已由适配器阻断 |
| B. 将 8 个自定义文件**内置**到 VLN-AVP（`trust_remote_code=False` + 本地模块） | 可行但**改动大** | 需修改生产代码/包结构，**超出本阶段授权**；且仍需审计代码 |
| C. 等待官方 HF 通道，从官方来源复核后再执行 | 可行但**时间不可控** | 官方 `huggingface.co` 仍不可达 |
| D. 不加载，停在 G3 | 保守 | 无法推进 L4 |

### 3.6 G3 需要的明确批准事项

> **请负责人明确批准**：允许 `load_zdtaichu_runtime(trust_remote_code=True)` 在本机
> **执行上述 8 个自定义 Python 文件**以完成一次最小加载 + 单次文本生成；
> 并确认 §1.3 的 `chat_template.jinja` 版本选择。
> **未获此批准前，本任务不加载模型。**

---

## 4. G4 / G5 状态

| 阶段 | 状态 | 原因 |
|---|---|---|
| G4 真实视觉输入与停车意图 | **`NOT_STARTED`** | 依赖 G3 通过 |
| G5 Agent-Kernel 意图提交与 Stub 执行 | **`NOT_STARTED`** | 依赖 G4 通过 |

**附注（供后续 G4/G5 规划，不影响本任务）**：现有输出契约（`AgentIntent` v1 / `parse_model_output`）
只接受 `{contract_version,intent_id,action,target:{x,y,heading}}` 且 `action=="parking.move"`；
G4 提示中建议的 `observation_summary/candidate_parking_areas/uncertainties/proposed_intent/requires_confirmation`
**不是**现有冻结契约的字段。G4 若采用这些字段，需**另立契约决策**，不得与既有 `AgentIntent` 冲突（本任务不做）。

---

## 5. 失败、缺项与未验证事项

| 项 | 状态 |
|---|---|
| 下载失败 / 摘要不匹配 / 大小异常 | **无**（15/15 逐字一致） |
| 路径越界 / 不明文件 | **无**（文件名均在清单内，无子目录穿越） |
| 依赖缺项 | **无**（04A 已判定不需要安装） |
| `chat_template.jinja` 版本 | **待负责人决策（B-5 未关闭）** |
| 模型能否加载 / 推理 | `UNVERIFIED`（G3 未执行） |
| `bfloat16` + `device_map="auto"` + `sdpa` 可行性、显存是否足够 | `UNVERIFIED`（推断 bf16 权重 ~18.2 GiB，对照空闲 23.0/22.1 GiB 与双卡合计 45.1 GiB 可行） |
| 自定义代码逐行审计 | **未做**（G3 范围，未授权） |
| 模型输出是否为合规 JSON | `UNVERIFIED` |

---

## 6. 工作区保护核验

| 检查 | 结果 |
|---|---|
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`（**未变**） |
| `git status --short` | 开始 **69**（8 `M` + 61 `??`）→ 结束 **70**（仅新增本报告） |
| 暂存区 / stash | 空 / 空；未使用 `git add .`/`-A` |
| 仓库内 12:40 后被修改的文件 | **无**（`find -newermt` 结果为空；报告写入后仅本报告） |
| 模型文件是否进入 Git | **否**（全部在仓库之外 `/home/gaosong/models/`） |
| 是否触碰 `VLN-AVP/Agent-Kernel/` 或上游 | **否** |
| 是否下载 / 安装 / 加载模型 / 推理 / 启动 Host / 调用泊车能力 | **下载：是（仅阶段 A 授权的 15 文件）；安装/加载/推理/Host/泊车：均否** |

---

## 7. 证据文件清单

| 文件 | 用途 | 等级 |
|---|---|---|
| `/tmp/vln-04b/fetch15.sh` | 15 文件下载脚本（逐文件 revision、`.<f>.part` + 原子 `mv`、重试） | `MEASURED` |
| `/tmp/vln-04b/fetch15.log` | 逐文件 HTTP 码、字节数、下载时计算的 SHA-256 | `MEASURED` |
| `/tmp/vln-04b/verify15.sh` | 独立复核脚本 | `MEASURED` |
| `/tmp/vln-04b/verify15.txt` | 15 文件大小 + 完整 SHA-256 逐字比对（`VERBATIM_EQUAL`，`OVERALL_15 = PASS`） | `MEASURED` |
| 本报告 | 唯一仓库写入 | — |

---

## 8. 结论与下一步（**已停止，等待授权**）

**阶段 A 完成**：15 个文件已按固定 revision 补齐并逐字校验通过，资产目录 21 文件完整，
原有 6 文件未被触碰。**最短路径只剩一个授权门**：

1. **负责人明确批准 G3 的 `trust_remote_code` 执行**（8 个自定义文件；建议同时批准对这 8 个文件的逐行审计重点），
2. **确认 `chat_template.jinja` 版本选择**（ModelScope 7,757 B 已就位 vs HF 固定 revision 7,756 B）。

批准后即可运行 §3.4 的最小脚本，完成一次真实单轮推理（G3）。
**G4/G5 仍为 `NOT_STARTED`，须在各阶段准入满足后另行授权。**

**本任务到此停止。未加载模型、未执行推理、未启用 `trust_remote_code`、未执行自定义代码、
未启动 Host/Runtime/Capability、未调用 `parking.move`、未安装依赖、未修改生产代码、未执行 Git 写操作。**

---

*报告结束。已执行的均附实际证据；未执行的均标 `NOT_STARTED` 或 `UNVERIFIED`，未包装为成功。*
