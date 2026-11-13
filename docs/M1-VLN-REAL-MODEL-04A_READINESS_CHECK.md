# M1-VLN-REAL-MODEL-04A — 真实模型运行条件与最小加载准备（只读检查结果）

**报告路径：** `docs/M1-VLN-REAL-MODEL-04A_READINESS_CHECK.md`（写入前已确认不存在）
**检查时间：** 2026-10-16 12:15 – 12:35 (+08:00)
**性质：** 只读检查。**未**联网、**未**下载、**未**安装/升级依赖、**未**加载模型、**未**推理、
**未**执行自定义模型代码、**未**启动 Host/Runtime/Capability、**未**修改任何文件、**未**执行 Git 写操作。

**证据等级：** `MEASURED`（本机实测）/ `STATIC`（读源码或元数据的静态推断）/ `UNVERIFIED`。

---

## 1. Python 环境与 GPU/显存（`MEASURED`）

解释器：`/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python` = **Python 3.13.16**
（`pip 26.2.1`）。关键包版本（`pip list`）：

| 包 | 版本 |
|---|---|
| `torch` | **2.10.0+cu129** |
| `torchvision` | 0.25.0+cu129 |
| `transformers` | **5.3.0** |
| `tokenizers` | 0.22.2 |
| `timm` | 1.0.30 |
| `accelerate` | 1.15.0 |
| `safetensors` | 0.8.0 |
| `numpy` | 2.5.2 |
| `pillow` | 12.3.0 |
| `requests` | 2.34.2 |
| `huggingface_hub` | 1.33.0 |

**GPU 实测（`nvidia-smi` + `torch` 运行时）：**

| 项 | 值 |
|---|---|
| 驱动 / nvidia-smi CUDA | 575.64.03 / CUDA 12.9 |
| `torch.version.cuda` | 12.9 |
| `torch.cuda.is_available()` | **True** |
| 设备数 | **2** |
| GPU0 | NVIDIA GeForce RTX 4090，compute **8.9**，总 23.5 GiB，**空闲 23.0 GiB** |
| GPU1 | NVIDIA GeForce RTX 4090，compute **8.9**，总 23.5 GiB，**空闲 22.1 GiB** |
| `torch.cuda.is_bf16_supported()` | **True** |

> **区分（不改由驱动推断可运行性）：** 以上是**驱动 + CUDA 运行时 + PyTorch 构建 + 设备可见性**
> 的实测。**“检测到 CUDA ≠ 模型能运行”**；模型能否真正加载/推理仍为 `UNVERIFIED`（见 §6）。

---

## 2. 当前模型文件清单（`MEASURED`）

目录 `/home/gaosong/models/ZDTaichu5.0-9B/`（仅 **6** 个文件，共 19,608,490,763 B）：

```
model-1-of-5.safetensors   4,268,658,872   (SHA-256 已核验 PASS)
model-2-of-5.safetensors   4,265,727,128   (PASS)
model-3-of-5.safetensors   4,215,379,968   (PASS)
model-4-of-5.safetensors   3,123,658,752   (PASS)
model-5-of-5.safetensors   3,715,076,700   (PASS)
tokenizer.json                19,989,343   (PASS)
```

参照 02C 证据（同 revision 下该仓库共 39 个文件），本地**缺 33 个**；其中 **15 个是加载必需**，
18 个是文档/图片（加载不需要）。

---

## 3. 完成最小真实推理所需但缺失的文件（`STATIC`，依据：02C 元数据 + transformers 源码）

| # | 缺失文件 | 用途 / 为什么必需 | 判断依据 |
|---|---|---|---|
| 1 | `config.json` | `AutoConfig` 读取；其中 `auto_map` 指向自定义类、`model_type=zdtaichu5_0`。无此文件 `from_pretrained` 直接失败 | `config.json` 的 `auto_map` 见 02C `hfm-models.json` |
| 2 | `model.safetensors.index.json` | 分片索引：把权重键映射到 `model-*-of-5.safetensors`。**分片权重加载必需** | `transformers/utils/hub.py:860-872`（本地目录分支读取 index 后 join 分片名）`STATIC` |
| 3 | `tokenizer_config.json` | 指定 tokenizer 类（`TokenizersBackend`/fast）与特殊 token | 02C 文件清单 |
| 4 | `preprocessor_config.json` | 图像预处理参数（`image_size=512`、`max_num_tiles=12` 等） | 02C 文件清单 |
| 5 | `processor_config.json` | `AutoProcessor` 组装 image processor + tokenizer | 02C 文件清单 |
| 6 | `chat_template.jinja` | `apply_chat_template` / `from_messages` 组装提示词；**决定 thinking 行为** | 02C 证据；`processing.py` 流程记录 |
| 7 | `generation_config.json` | `generate()` 默认参数（`do_sample`、`eos_token_id` 等）。缺失会退化为框架默认，**建议补齐** | 02C 文件清单 |
| 8 | `__init__.py` | 自定义代码包入口（`trust_remote_code` 动态模块加载） | 02C 文件清单 |
| 9 | `configuration.py` | `ZDTaichu5_0_Config`（`auto_map` 指向） | 同上 |
| 10 | `modeling.py` | `ZDTaichu5_0_ForConditionalGeneration`（`auto_map` 指向） | 同上 |
| 11 | `cradio_config.py` | 视觉编码器配置 | 同上 |
| 12 | `cradio_model.py` | 视觉编码器实现（RADIO/C-RADIO） | 同上 |
| 13 | `image_processing.py` | `ZDTaichu5_0_ImageProcessor` | 同上 |
| 14 | `processing.py` | `ZDTaichu5_0_Processor`，含适配器调用的 **`from_messages`** | 同上 |
| 15 | `vision_utils.py` | 图像/视频预处理工具（`process_vision_info`，顶层 `import requests`） | 同上 |

**依赖缺口：无。** §1 已列出的依赖集合覆盖模型声明的硬约束（`transformers>=5.3.0` → 已装 5.3.0）
与直接 import（`torch`/`torchvision`/`timm`/`Pillow`/`numpy`/`requests`）。**本任务未安装任何包。**

**不加载所必需（无需补齐）**：`README.md`、`LICENSE`、`NOTICE`、`LICENSES/*`、`assets/*.svg|png`、
`.gitattributes`、`.gitignore`、`THIRD_PARTY_LICENSES.md`。

---

## 4. 可复用的适配器入口与具体阻碍

### 4.1 可直接复用（**无需改生产代码**）`STATIC`

- 入口：`src/vln/vlm/zdtaichu_backend.py`
  - `load_zdtaichu_runtime(model_id=..., revision=..., *, use_fast=False, torch_dtype="bfloat16", device_map="auto", attn_implementation="sdpa", trust_remote_code=True)`
    —— **`model_id` 是参数**，因此可直接传**本地目录** `/home/gaosong/models/ZDTaichu5.0-9B`。
  - `ZDTaichuBackend.generate(PreparedObservation, instruction) -> str`（`runtime_factory` 惰性调用一次）。
  - 调用链固定：`_build_messages` → `processor.from_messages(...)` → `model.generate(...)` → 切掉输入 token → `batch_decode`。
- 输入契约：`PreparedObservation{text: str, images: tuple}`；`DefaultObservationEncoder` 接受 `str` 或 PIL 图像。
- 输出契约：**原始文本**，交由 `vln.intent.parse_model_output` 严格校验（纯 JSON 对象，三层拒绝）。
- 观测源：`src/vln/vlm/zdtaichu_client.py`（`ZDTaichuModelClient`、`PreparedObservation`、`DefaultObservationEncoder`）。

### 4.2 具体阻碍

| # | 阻碍 | 影响 | 状态 |
|---|---|---|---|
| B-1 | **15 个加载必需文件缺失**（§3） | `from_pretrained` 必然失败（缺 `config.json`/`index.json`/自定义代码） | 需**下载授权** |
| B-2 | 自定义代码（8 个 `.py`）**未审查** | `trust_remote_code=True` 将执行这些文件 | 需 **G3**（未授权） |
| B-3 | `trust_remote_code` 执行**未授权** | 适配器默认 `True`；加载即执行第三方代码 | 需 **G4**（未授权） |
| B-4 | 真实推理**未授权** | 需一次受控单轮 | 需 **G5**（未授权） |
| B-5 | `chat_template.jinja` 两源版本不同（HF 7,756 B / ModelScope 7,757 B） | 影响提示词与 thinking 行为 | 需负责人**显式决策**（R-2） |
| B-6 | `revision` 对本地目录无意义 | 传 `revision=MODEL_REVISION` 可能告警 | **建议脚本中传 `revision=None`**（`STATIC`，执行时确认） |
| B-7 | `attn_implementation="sdpa"` 在混合注意力骨干上的可行性 | 未验证 | `UNVERIFIED`，加载时确认 |

---

## 5. 推荐的最小真实推理验证方案（**仅方案，不执行**）

优先**外置脚本**（仓库之外，`PYTHONPATH=src`），**零生产代码修改**、**Host 零调用**（物理上不 import `HostClient`）。

拟放置示例：`/tmp/vln-04a-smoke/run_once.py`（仓库外）

```python
import os
os.environ.setdefault("HF_HUB_OFFLINE", "1")      # 本地加载，禁止联网
os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
from vln.vlm.zdtaichu_backend import load_zdtaichu_runtime, ZDTaichuBackend
from vln.vlm.zdtaichu_client import PreparedObservation
from vln.intent import parse_model_output

LOCAL = "/home/gaosong/models/ZDTaichu5.0-9B"
backend = ZDTaichuBackend(
    runtime_factory=lambda: load_zdtaichu_runtime(model_id=LOCAL, revision=None),
    max_new_tokens=1024, do_sample=False,             # 现有默认，不调参
)
raw = backend.generate(
    PreparedObservation(text="a parking-lot scene: target slot ahead-left"),
    'Only output one JSON object: {"contract_version":"1","intent_id":"...",'
    '"action":"parking.move","target":{"x":..,"y":..,"heading":..}}. No explanation.',
)
print("RAW:", repr(raw))                               # 逐字保留，不剥离 think
try:
    print("ACCEPTED:", parse_model_output(raw))
except Exception as e:
    print("REJECTED:", type(e).__name__, e)
# 不 import/构造 HostClient；未调用 parking.move
```

**运行命令（待授权）：**
```bash
cd /home/gaosong/Agentic_Program/VLN-AVP
PYTHONPATH=src HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
  /home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python /tmp/vln-04a-smoke/run_once.py
```

**判据：** ① 返回值必须是 `str`；② 若为纯 JSON → `parse_model_output` 接受（**单例成功 ≠ 可靠支持**）；
③ 若含 `Thinking` 包装 → 被 `ModelOutputParseError` 拒绝且**未触碰 Host**（失败关闭在真实模型上成立）；
④ 出现截断特征 → 记录，**不得**顺手调参；⑤ 任何拒绝 → 保留逐字原始输出。
**G7 约束（执行时）：** Host 零调用、不启动 Runtime、不执行泊车动作。

---

## 6. 已实测 / 静态推断 / 未验证（明确区分）

| 类别 | 内容 |
|---|---|
| **`MEASURED`（本机实测）** | Python 3.13.16；torch 2.10.0+cu129；transformers 5.3.0；CUDA 可用、2×RTX 4090 compute 8.9、空闲 23.0/22.1 GiB；bf16 支持；模型目录 6 文件及大小；仓库 git 基线未变 |
| **`STATIC`（源码/元数据推断）** | 15 个缺失加载必需文件及其用途；`os.path.isdir` 本地目录分支与 `index.json` 必需性（`transformers/utils/hub.py`）；适配器入口与 `model_id` 可传本地路径；`revision` 对本地目录无意义 |
| **`UNVERIFIED`（无证据）** | 模型能否真正加载；`bfloat16` + `device_map="auto"` + `sdpa` 是否可用；单卡/双卡显存是否足够（**推断**：bf16 权重约 18.2 GiB，对照 GPU0 空闲 23.0 GiB 与双卡合计 45.1 GiB 可行，但**未实测**）；模型是否输出合规 JSON；`chat_template` 选择后的 thinking 行为；自定义代码安全性 |

---

## 7. 需负责人授权后才能执行的后续操作（**本任务已停止，未执行**）

| # | 操作 | 影响 / 备注 |
|---|---|---|
| 1 | **下载 §3 的 15 个文件**（约数十 MB；自定义代码 + config/processor 类） | 需授权来源（沿用 03 的 ModelScope 固定 revision `2647298073…`）与哈希比对方式；**需先解决 B-5 的 `chat_template.jinja` 版本选择** |
| 2 | **G3**：对 8 个自定义 `.py` 做静态审查 | 未授权；是 G4 的前置 |
| 3 | **G4**：批准 `trust_remote_code` 生效 | 未授权；需 G3 结论 |
| 4 | **G5**：运行 §5 的最小单轮脚本 | 未授权；须遵守 **G7**（Host 零调用等） |
| 5 | （可选）依赖变更 | **当前判定为不需要**（§3 末） |

---

## 8. 最短路径结论

**当前距离一次真实单轮推理只差“补齐 15 个加载必需文件 + G3/G4/G5 三项授权”。**
环境（Python/torch/transformers/CUDA/显存/bf16）已就绪且实测通过；适配器入口可直接复用本地目录，
**无需修改生产代码**。执行顺序：①下载 15 文件（含 `chat_template.jinja` 版本决策）→ ②G3 审查 →
③G4 授权 → ④G5 运行外置脚本。**全部需负责人单独授权；本任务到此停止。**

---

## 9. 工作区保护核验

| 检查 | 结果 |
|---|---|
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`（**未变**） |
| `git status --short` | 68 条（8 `M` + 60 `??`）；本任务**新增仅本报告** |
| 暂存区 / stash | 空 / 空 |
| 是否修改既有文件 | **否** |
| 是否下载 / 安装 / 加载模型 / 推理 / 启动 Host | **否** |
| 是否联网 | **否**（全部为本地只读；python 检查已设 `HF_HUB_OFFLINE=1`/`TRANSFORMERS_OFFLINE=1`） |
| 是否 Git 写操作 / 触碰 `Agent-Kernel/` | **否** |

---

*报告结束。仅陈述本机实测与源码/元数据可支持的结论；未验证项均标 `UNVERIFIED`。*
