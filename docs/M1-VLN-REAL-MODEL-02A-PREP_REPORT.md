# M1-VLN-REAL-MODEL-02A — 真实模型单轮推理前置准备与执行授权

**任务编号：** `M1-VLN-REAL-MODEL-02A`
**交付文件：** `docs/M1-VLN-REAL-MODEL-02A-PREP_REPORT.md`（写入前已确认不存在）
**核查时间窗口：** 2026-10-15 23:44 – 00:05 (+08:00)
**最终状态：** **`READY_FOR_OWNER_DECISION`**

**证据类别记号（全文统一）**

| 记号 | 含义 |
|---|---|
| `DIRECTLY_VERIFIED` | 本任务直接只读核验（文件内容 / 文件系统元数据 / git 只读 / 静态搜索） |
| `PRIOR_REPORT` | 上一阶段报告（`M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` 及其 GLM-5.3 复审）中的证据 |
| `HISTORICAL_REPORT` | 更早历史报告（`06A`/`07A`/`08A`/`08B-PREP`）中的记载 |
| `INFERRED` | 根据已知事实作出的推断 |
| `NOT_VERIFIED` | 当前条件下无法核验 |

---

## 1. 执行摘要

**最终状态：`READY_FOR_OWNER_DECISION`。**

- **方案完整性结论：** 真实模型单轮离线推理所需的**模型资产方案、环境依赖方案、自定义代码审查方案、
  最小调用设计、输出契约与安全边界、G1–G7 授权矩阵**均已形成，**完整、具体、可逐项决策**。
- **真实推理当前是否可执行：`否`。** 目标环境无推理依赖（`DIRECTLY_VERIFIED`），本机无模型资产
  （`DIRECTLY_VERIFIED`），且**未获任何下载/安装/自定义代码执行/模型加载授权**
  （`DIRECTLY_VERIFIED`：工作区无授权痕迹；所有 G 项默认 `NOT_AUTHORIZED`）。
- **是否需要生产代码修改：`否`（P1 文本单轮）**。现有公开 API 可直接完成单轮离线验证；
  建议采用**外置实验脚本**（仓库外、`PYTHONPATH=src`），**零生产代码修改**。
- **当前是否拥有真实推理执行授权：`否`。** 本任务**未**授予、也**未**默认任何授权。

**本任务明确声明：本报告**未**执行任何真实模型推理，**未**下载/安装/加载模型，**未**执行模型自定义代码，
**未**启动 Host 或调用任何 Capability。**

### 1.1 状态定义对照（依任务书 §7）

| 结论项 | 结果 |
|---|---|
| 方案完整性 | **已完成**（可决策） |
| 真实推理是否可执行 | **否**（前置未满足 + 未授权） |
| 是否需要生产代码修改 | **否**（外置脚本即可；可选装配点非必需） |
| 是否拥有真实推理执行授权 | **否** |

> 依任务书要求：**准备方案完成 ≠ 真实模型 `READY`**。本报告不将真实模型状态标记为 `READY`；
> `READY_FOR_OWNER_DECISION` 仅表示“负责人可以开始逐项决定是否授权”，**不代表模型已就绪或已获准执行**。

---

## 2. 任务范围与只读声明

### 2.1 实际执行的操作（全部只读、无副作用）`DIRECTLY_VERIFIED`

- git 只读查询：`git rev-parse`、`git status --short`、`git diff --cached --name-only`、`git stash list`。
- 只读阅读源码：`src/vln/vlm/*`、`src/vln/intent/*`、`src/vln/pipeline.py`、`src/vln/app.py`、
  `src/vln/__main__.py`、`src/vln/observation.py`、`src/vln/client/request_builder.py`。
- 只读阅读报告：`docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` 及其
  `..._REVIEW_GLM53.md`、`docs/M1-VLN-MODEL-0{6A,7A,8A,8B-PREP}*`、`docs/MODEL_OUTPUT_CONTRACT.md`。
- 只读文件系统检查（`ls` / `find` / `stat`）：模型缓存目录、conda 环境 site-packages 目录清单、
  模型资产与自定义代码文件、源文件 mtime。
- 只读静态文本搜索（grep）：导入结构、调用点、授权痕迹。
- **唯一写入**：新建本报告（写入前已 `ls` 确认目标路径不存在）。

### 2.2 明确未执行的操作（依任务书 §3.1）

- **未**运行任何 Python / Conda / Pip 命令（**未**执行 `find_spec`、`pip list`、`pip check`、真实导入测试）。
- **未**运行 pytest（**包括 `--collect-only`**）。
- **未**运行 GPU 检测命令（**未**执行 `nvidia-smi`）；未执行 `df` / `free`。
- **未**联网、**未**下载/复制模型权重、**未**安装/升级/卸载任何依赖。
- **未**执行模型自定义代码、**未**以 `trust_remote_code=True` 加载模型、**未**实例化模型或调用 `generate()`。
- **未**启动 VLN Host / Agent-Kernel Runtime / ROS2 / 仿真执行器 / 停车执行器。
- **未**调用 `parking.move`（含 Stub）。
- **未**执行任何 Git 写操作（`add`/`commit`/`reset`/`checkout`/`restore`/`clean`/`stash`/`pull`/`merge`/`rebase`）。
- **未**修改/删除/重命名任何既有源码、测试、配置、依赖声明或报告；**未**触碰 `Agent-Kernel/`。
- **未**向任何上游仓库推送内容。

---

## 3. 基线与工作区保护

### 3.1 任务开始状态 `DIRECTLY_VERIFIED`

| 项 | 值 |
|---|---|
| 仓库根（实际） | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel` 一致） |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| `git status --short` 条目数 | **60**（8 已跟踪修改 `M` + 52 未跟踪 `??`；0 删除、0 重命名） |
| 暂存区 | 空（`git diff --cached --name-only` 0 行） |
| stash | 空（`git stash list` 0 行） |
| `Agent-Kernel/` | 存在，**无 `.git`**（纯源码快照，非嵌套仓库）`DIRECTLY_VERIFIED` |

**状态链自洽性：** 56（INTEGRATION-01 初始）→ 57（ACCEPT_REPORT）→ 58（ACCEPT_REVIEW_GLM53）
→ 59（READINESS_REPORT）→ 60（READINESS_REVIEW_GLM53）。本任务开始即 **60**，与 `M1-01` 复审
§9 记载一致（`PRIOR_REPORT` + `DIRECTLY_VERIFIED`）。

### 3.2 交付文件冲突检查 `DIRECTLY_VERIFIED`

- `ls docs/M1-VLN-REAL-MODEL-02A-PREP_REPORT.md` → **不存在**（“没有那个文件或目录”）。
- **无覆盖风险**，本任务按指定路径新建。

### 3.3 待核对路径存在性 `DIRECTLY_VERIFIED`

| 路径 | 状态 |
|---|---|
| `src/vln/vlm/zdtaichu_backend.py` | 存在（mtime 2026-10-15 20:08:56） |
| `src/vln/vlm/zdtaichu_client.py` | 存在（2026-10-14 18:46:27） |
| `src/vln/intent/model_output.py` | 存在（2026-10-13 00:00:35） |
| `src/vln/intent/agent_intent.py` | 存在（2026-10-12 19:33:02） |
| `src/vln/pipeline.py` | 存在（2026-10-14 10:02:02） |
| `src/vln/client/request_builder.py` | 存在（2026-10-13 08:49:06） |
| `src/vln/observation.py` | 存在（2026-10-15 11:23:38） |
| `src/vln/app.py` / `src/vln/__main__.py` | 存在（2026-10-15 13:42） |
| `docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` | 存在（38664 B，2026-10-15 23:30） |
| `docs/M1-VLN-REAL-MODEL-01-READINESS_REVIEW_GLM53.md` | 存在（22339 B，2026-10-15 23:43） |

**未跟踪的模型相关目录：** `src/vln/vlm/`、`src/vln/intent/` 及其余 VLN 源码均为未跟踪状态——
**本任务未触碰其中任何文件**。

### 3.4 结束状态 `DIRECTLY_VERIFIED`

见 §14。任务窗口（23:44 起）内仓库新增文件**仅本报告**；源码 mtime 均早于任务窗口，无漂移。

---

## 4. M1-01 准入结论复核

### 4.1 复核来源与方式

- 阅读 `docs/M1-VLN-REAL-MODEL-01-READINESS_REPORT.md`（`PRIOR_REPORT`）。
- 阅读 `docs/M1-VLN-REAL-MODEL-01-READINESS_REVIEW_GLM53.md`（GLM-5.3 复审裁决
  `ACCEPTED_WITH_NOTES`，BLOCKER 0 / MAJOR 0 / NOTE 5）。
- 本次**独立复核**（`DIRECTLY_VERIFIED`）：模型缓存缺失、site-packages 目录清单、模型资产缺失、
  源码常量与调用链、`Agent-Kernel/` 无 `.git`。

### 4.2 与真实单轮准备直接相关的结论（提取）

| # | 结论 | 状态 | 本任务证据类别 |
|---|---|---|---|
| A1 | 模型 ID = `TaichuAI/ZDTaichu5.0-9B`；revision = `bc125a9819a421755f4dcebe498eb81c139b65a3` | 代码常量固定 | `DIRECTLY_VERIFIED`（`zdtaichu_backend.py:60,64`） |
| A2 | 本机（已检查范围）无模型权重、无配置、无自定义代码 | 缺失 | `DIRECTLY_VERIFIED`（§5.3） |
| A3 | 目标环境 `vln-zdtaichu` 无任何推理依赖 | 缺失 | `DIRECTLY_VERIFIED`（§6.1） |
| A4 | 适配器 API 已就绪，但**无可运行真实推理入口** | 缺口 | `DIRECTLY_VERIFIED`（§5.4、§8.1） |
| A5 | `trust_remote_code=True` 已在代码中配置，但**执行该自定义代码未经授权** | 未授权 | `DIRECTLY_VERIFIED`（代码）+ `HISTORICAL_REPORT`（授权状态） |
| A6 | 严格 JSON 契约与 `AgentIntent` 校验已冻结，非法输出 fail-closed | 就绪 | `DIRECTLY_VERIFIED`（源码）+ `PRIOR_REPORT` |
| A7 | 历史记录权重大小 ≈18.24 GiB / 5 分片 | **历史值，非本机实测** | `HISTORICAL_REPORT` |
| A8 | 模型侧调用契约（`from_messages`/`generate`/`batch_decode`）、thinking 冲突、`transformers>=5.3.0` 硬约束 | **历史记载，本会话未独立复核模型源码** | `HISTORICAL_REPORT` |

### 4.3 两份报告之间的差异

- **未发现**两份报告在技术结论上的**实质冲突**。
- GLM-5.3 复审提出 **5 项 NOTE**（均为表述/标签精度，不影响 `BLOCKED` 裁决）。与本任务相关者：
  - **NOTE-1**：`vision_utils` 网络访问风险应标为“历史报告静态证据”而非本机 `VERIFIED`——本报告 §7 已按此处理。
  - **NOTE-2**：存在**合成 2×2 PIL 图像**经编码器抵达 **fake backend** 的单元测试
    （`test_zdtaichu_client.py:238-248`，`DIRECTLY_VERIFIED`）。本报告 §8.4 据此明确：**该测试不是真实视觉推理证据**。
  - **NOTE-3**：`G7` 应表述为 **G5/G6 执行时必须遵守的执行约束**，而非独立授权事项——本报告 §10 已按任务书要求如此处理。
  - **NOTE-4/5**：`--collect-only` 计数与 GPU/磁盘数值为报告自述；本任务依授权**未复测**，标 `NOT_VERIFIED`（见 §6.4）。

### 4.4 仍未验证的事项（承接 M1-01）

- 真实模型能否产出合规 JSON（B-6）——`NOT_VERIFIED`，需真实推理。
- 运行时组合（Python 3.13 + transformers 5.3.0 + torch 2.10）兼容性——`NOT_VERIFIED`，需安装后验证。
- 模型自定义代码逐行审计——`NOT_VERIFIED`（模型不在本机，禁止联网）。

---

## 5. 模型资产准备方案

### 5.1 版本身份（来源分级）

| 项 | 值 | 证据 |
|---|---|---|
| 模型仓库 ID | `TaichuAI/ZDTaichu5.0-9B` | `DIRECTLY_VERIFIED`（`zdtaichu_backend.py:60`） |
| 目标 revision（不可变） | `bc125a9819a421755f4dcebe498eb81c139b65a3` | `DIRECTLY_VERIFIED`（`zdtaichu_backend.py:64`） |
| 该 SHA 的历史来源 | HF 模型仓库 main HEAD | `HISTORICAL_REPORT`（`06A §4`、`08B-PREP §3`） |
| 官方代码/文档仓库（独立） | `github.com/Taichu-AI/ZDTaichu5.0-9B`，HEAD `10dad434…` | `HISTORICAL_REPORT`（`06A §4`） |

> **重要：** revision 已固定在**代码常量**中（`DIRECTLY_VERIFIED`），但该 SHA **对应的远端内容**
> 属 `HISTORICAL_REPORT`，本会话**未联网复核**。资产获取时须以该 SHA 拉取并校验。

### 5.2 文件清单与磁盘需求（来源分级）

| 项 | 值 | 证据 |
|---|---|---|
| 权重格式 | `.safetensors` 分片 | `HISTORICAL_REPORT`（`06A §3`） |
| 分片数量 | 5（`model-{1..5}-of-5.safetensors`） | `HISTORICAL_REPORT` |
| 权重总体积 | `19,588,501,420 B` ≈ 18.24 GiB | `HISTORICAL_REPORT`（`06A:44`；`08B-PREP:160`） |
| 配置/Tokenizer/Processor | 与模型仓库同 revision（`config.json`、`generation_config.json`、`tokenizer.json`、`preprocessor_config.json`、`chat_template.jinja` 等） | `HISTORICAL_REPORT` |
| 自定义代码文件 | **8 个**：`__init__.py`、`configuration.py`、`cradio_config.py`、`cradio_model.py`、`image_processing.py`、`modeling.py`、`processing.py`、`vision_utils.py` | `HISTORICAL_REPORT`（`08B-PREP §4`） |

> **本机实测值：** 以上体积/分片/文件清单**均未在本机核实**（资产不存在）。**不得**将其当作本机实测。

### 5.3 本机资产状态 `DIRECTLY_VERIFIED`

| 检查 | 方式 | 结果 |
|---|---|---|
| `~/.cache/huggingface` | `ls -d` | **不存在** |
| `~/.cache/modelscope` | `ls -d` | **不存在** |
| 名称含 `*zdtaichu*`/`*taichu*` 的路径 | `find /home/gaosong -maxdepth 6 -iname` | 仅命中：conda env 目录 `anaconda3/envs/vln-zdtaichu`、仓库内 `zdtaichu_{client,backend}.py` 及其测试与 `.pyc`——**无模型资产** |
| `.safetensors` 权重（排除已知无关项目） | `find … -name '*.safetensors'` | **无 ZDTaichu 权重**（无关命中均在 `LLaMA-Factory`/`LMDrive`） |
| 自定义代码文件 | `find … -name 'vision_utils.py' -o -name 'modeling_zdtaichu*.py' …` | **无匹配** |

**范围限定：** 上述为 `/home/gaosong` 下 `maxdepth 6–7` 的有界搜索，**不等于**“全机绝对不存在”。
最小补证：由负责人指定候选目录后 `ls`（只读，无需授权）。

### 5.4 资产获取最小方案（**仅设计，不在本任务执行**）

| 要素 | 方案 |
|---|---|
| 目标目录 | **建议** `/home/gaosong/models/ZDTaichu5.0-9B`（位于 `/home`，可用空间约 1.2 T，远超 18.24 GiB）。**本任务未创建该目录。** |
| 版本固定 | 拉取时显式指定 `revision=bc125a9819a421755f4dcebe498eb81c139b65a3`（或 `snapshot_download` 的 `revision=`），**禁止**使用 `main`/`master` 等可变分支 |
| 完整性校验 | ① 以 `model.safetensors.index.json` 的 `total_size` 与分片字节数比对；② 逐文件哈希与官方基准比对（`HISTORICAL_REPORT` 记载 ModelScope 提供逐文件 SHA-256；**是否采信该基准需负责人确认**）；③ 重新计算并保存本地 SHA-256 清单 |
| 来源 | `HISTORICAL_REPORT` 记载 `huggingface.co` 本机不可达、经 `hf-mirror.com` 读取——**本任务未联网确认**，来源选择需负责人决定（`NOT_VERIFIED`） |
| 失败处理 | 校验不一致**立即停止**、保留日志、**不得**用未校验资产继续；**不得**自动重试覆盖 |
| 授权 | **需 G1 授权**（§10） |

---

## 6. 推理环境准备方案

### 6.1 当前环境事实 `DIRECTLY_VERIFIED`

| 环境 | Python | site-packages 关键内容 |
|---|---|---|
| **`vln-zdtaichu`（目标 env）** | 3.13.16 | **仅 11 项**：`_distutils_hack`、`distutils-precedence.pth`、`packaging`(+dist-info)、`pip`(+dist-info)、`README.txt`、`setuptools`(+egg-info)、`wheel`(+dist-info)。**无 torch/transformers/torchvision/timm/PIL/numpy/requests/accelerate/safetensors** |
| **base** (`/home/gaosong/anaconda3/bin/python`) | 3.13.5 | 有 `torch`(2.8.0+cu129)、`torchvision`(0.23.0+cu129)、`numpy`(2.1.3)、`pillow`(11.1.0)；**缺** `transformers`/`timm`/`accelerate`/`safetensors` |
| `llama-factory` | 3.10.x | transformers **4.55.0**（<5.3.0） |
| `LMdrive` | 3.9.x | transformers **4.55.2**（<5.3.0） |
| `open-webui` | 3.11.x | transformers **4.56.1**（<5.3.0） |
| `fastApi` | 3.10.x | torch 1.12.1.post200、transformers **4.55.4**（<5.3.0） |

> **环境边界结论：** 目标 env `vln-zdtaichu` 是**空依赖环境**；现有已装 transformers 的 env
> **均不满足** `>=5.3.0`（该约束为 `HISTORICAL_REPORT`）。**依赖必须安装到目标 env**，
> 不应跨 env 拼装（包污染 / ABI 不一致风险）。

### 6.2 依赖准备表

> **证据来源列说明：** `C` = 本机代码静态引用；`H` = 历史报告（`06A §7`/`08B-PREP §5`）。
> **本任务未安装、未导入、未验证任何依赖。**

| 依赖/组件 | 目标版本或约束 | 当前证据 | 证据来源 | 尚未确认事项 | 后续动作 |
|---|---|---|---|---|---|
| `transformers` | **`>=5.3.0`（硬约束）**；历史安装行为 `==5.3.0` | 模型源码运行期硬断言；目标 env 未安装 | `H`（`modeling.py:77,178-184`、README 安装行） | 实际可用版本；与 Python 3.13/torch 的兼容 | G2 安装后实测 |
| `torch` | 历史安装行 `==2.10.0`（`+cu129`）；官方示例依赖 | base 装 2.8.0+cu129；目标 env 无 | `H` + `DIRECTLY_VERIFIED`（base 目录名） | 2.10.0 是否有 cu129 wheel；GPU 兼容 | G2 安装后实测 |
| `torchvision` | 历史安装行 `==0.25.0`；模型 `image_processing.py` 直接 import | base 装 0.23.0+cu129 | `H`（`image_processing.py:22`） | 与 torch 版本配对 | G2 |
| `timm` | 官方安装行含；`cradio_model.py` 延迟 import | 未安装 | `H`（`cradio_model.py:37,80`） | 版本上限 | G2 |
| `accelerate` | 官方示例（`device_map="auto"`）需要 | 未安装 | `H`（README） | 版本上限 | G2 |
| `safetensors` | 权重格式支撑 | 未安装 | `H` | — | G2 |
| `Pillow` | `image_processing.py`/`vision_utils.py` 直接 import | base 装 11.1.0 | `H` + `DIRECTLY_VERIFIED` | — | G2 |
| `numpy` | `processing.py`/`vision_utils.py` 直接 import | base 装 2.1.3 | `H` | 与 torch 2.10 的 ABI | G2 |
| `requests` | `vision_utils.py` 顶层 import（**网络风险点**） | base 装 | `H`（`vision_utils.py:58`） | 由 transformers 传递依赖带入 | G2 + G3 |
| `tokenizers` | `tokenizer_config.json` 指定 fast 后端 | 未安装 | `H` | 由 transformers 带入 | G2 |
| `packaging` | 模型 `modeling.py` import | **目标 env 已装** | `H` + `DIRECTLY_VERIFIED` | — | 无需 |
| `sentencepiece` | **非必需**（tokenizer 为 fast 后端） | — | `H` | — | 不纳入 |
| `decord` | 可选（仅视频路径） | — | `H`（`vision_utils.py:333`） | — | 不纳入（单图场景） |
| Python | 目标 env 3.13.16 | 实测 | `DIRECTLY_VERIFIED` | 3.13 与 transformers 5.3/torch 2.10 运行时组合 | G2 后实测（`NOT_VERIFIED`） |

**硬版本约束的归属：** `transformers>=5.3.0` 为**模型源码**硬断言，属 `HISTORICAL_REPORT`
（本会话**未**独立复核模型源码，因资产不在本机且禁止联网）。适配器**自身代码不含**版本约束
（`DIRECTLY_VERIFIED`：`zdtaichu_backend.py` 仅延迟 `import torch` / `from transformers import …`，无版本判断）。

### 6.3 设备 / dtype / 注意力配置（**现有适配器默认，`DIRECTLY_VERIFIED`**）

| 参数 | 适配器默认值 | 位置 |
|---|---|---|
| `use_fast` | `False` | `zdtaichu_backend.py:117`（签名） |
| `torch_dtype` | `"bfloat16"` | `:118` |
| `device_map` | `"auto"` | `:119` |
| `attn_implementation` | `"sdpa"` | `:120` |
| `trust_remote_code` | `True` | `:121` |
| `max_new_tokens` | `1024` | `:70`（`DEFAULT_MAX_NEW_TOKENS`） |
| `do_sample` | `False` | `:71`（`DEFAULT_DO_SAMPLE`） |

> 上述**均为代码默认**，其**运行时可行性未验证**（如 `sdpa` 在混合注意力骨干上的支持、
> 单卡 bf16 显存占用）→ `NOT_VERIFIED`，需 G5 实测。

### 6.4 兼容性未知项与最小后续验证 `NOT_VERIFIED`

| 未知项 | 最小验证方法（**获授权后**） |
|---|---|
| transformers 5.3.0 是否可安装于 Python 3.13 | G2 安装后 `import transformers`（属 G2 范围） |
| torch 2.10.0+cu129 wheel 可用性 | G2 安装解析结果 |
| `sdpa` / `device_map="auto"` 在 2×RTX 4090 上可用 | G5 加载时观察 |
| 单卡 bf16 显存是否足够（模型 9B） | G5 加载时观察 |
| GPU/驱动/磁盘/内存数值 | 本任务**未执行** `nvidia-smi`/`df`/`free`；数值见 `PRIOR_REPORT`（`NOT_VERIFIED`，非裁决承重项） |

### 6.5 环境准备最小方案（**仅设计**）

1. 在 **`vln-zdtaichu`** 内安装（不修改 base、不跨 env）；安装前 `pip freeze` 快照以便回退。
2. 安装集合以官方 README 安装行为基准（`transformers==5.3.0 torch==2.10.0 torchvision==0.25.0
   accelerate timm`，`HISTORICAL_REPORT`），补充 `Pillow`/`numpy`/`safetensors`。
3. 安装后**先做纯导入与版本一致性检查**（不加载模型），再进入 G4/G5。
4. 失败处理：解析冲突即停止，保留日志与 `pip freeze`，**不得**降级/绕过硬约束。

---

## 7. 模型自定义代码审查与授权

### 7.1 `trust_remote_code` 风险（`DIRECTLY_VERIFIED` 于本仓库代码）

- 适配器 `load_zdtaichu_runtime` 的 `trust_remote_code` 默认 **`True`**
  （`zdtaichu_backend.py:121`），并透传给 `AutoProcessor.from_pretrained`（`:141-146`）与
  `AutoModel.from_pretrained`（`:147-154`）。
- **关键界定（必须明示）：** 现有适配器**配置** `trust_remote_code=True`
  **不等于**用户已**授权执行**模型仓库代码。二者是**配置事实**与**授权决定**两回事。
- 本仓库**无任何授权记录**：源码、配置、报告均无“已批准执行自定义代码”的痕迹（`DIRECTLY_VERIFIED`）。

### 7.2 自定义代码实际文件集合与审查方式

- **文件集合**：8 个 `.py`（§5.2 清单，`HISTORICAL_REPORT`）。**本机不存在这些文件**
  （§5.3 `DIRECTLY_VERIFIED`），因此**无法在本任务或本机完成模型侧源码审查**。
- **审查方式（设计）：** 在**固定 revision** 上逐文件审计，重点：
  1. **网络访问**：`vision_utils.py` 的 `requests.get` 触发条件（`HISTORICAL_REPORT` 记载为
     `http(s)://` 图像值；`06A:128`）。
  2. **动态导入**：`importlib.util.find_spec("decord")`（`HISTORICAL_REPORT`）。
  3. **文件/环境访问**：`Image.open`、`os.getenv("TAICHU_VIDEO_READER")`（`HISTORICAL_REPORT`）。
  4. **`modeling.py`**（1000+ 行）与 `cradio_model.py` 的逐行审查（`HISTORICAL_REPORT` 记录
     `06A` **未**做逐行全量审计）。
- **缓解措施（已有，`DIRECTLY_VERIFIED`）：** 适配器在图像进入 processor 前**拒绝 `str`（URL/路径）
  与 `bytes`**（`_reject_untrusted_image`，`zdtaichu_backend.py:158-176`），故本项目路径**不触发**
  该网络访问——**但这是适配器侧护栏，不替代对模型代码本身的审查**。

### 7.3 操作阶段分离（必须分开授权）

| 阶段 | 内容 | 与其他阶段的关系 |
|---|---|---|
| ① 依赖安装 | 安装推理依赖 | **独立**（G2）；可先于资产执行 |
| ② 资产获取 | 下载并校验模型文件 | **独立**（G1）；不执行任何模型代码 |
| ③ 代码审查 | 静态审计 8 个自定义文件 | **独立**（G3）；不执行代码 |
| ④ 执行授权 | 批准 `trust_remote_code` 生效 | **独立**（G4）；以 ③ 结论为前提 |
| ⑤ 真实推理 | 加载模型并单轮推理 | **独立**（G5/G6）；以 ①②③④ 为前提 |

> **顺序约束（`INFERRED`）：** ③ 应在 ④ 之前完成；①②③④ 应在 ⑤/⑥ 之前完成。

---

## 8. 最小真实模型单轮调用设计

### 8.1 现有 API 与调用链 `DIRECTLY_VERIFIED`

```
ZDTaichuModelClient(backend_factory=…, encoder=DefaultObservationEncoder())   # zdtaichu_client.py:154-181
  .generate(observation, instruction) -> str                                  # :183-207
    ├─ encoder.encode(observation) -> PreparedObservation{text, images}       # :187, :110-134
    └─ backend.generate(prepared, instruction) -> str                         # :196
         → ZDTaichuBackend(backend_factory=…) .generate(...)                  # zdtaichu_backend.py:290-332
              ├─ _build_messages(...)                                          # :179-208
              ├─ processor.from_messages(messages, return_tensors="pt")        # :298
              ├─ model.generate(**inputs, max_new_tokens, do_sample)           # :313-317
              ├─ _strip_prompt_tokens(output_ids, inputs)                      # :221-250, :323
              └─ processor.batch_decode(generated, skip_special_tokens=True)[0] # :326, :253-266
```

- 关键签名（`DIRECTLY_VERIFIED`）：
  - `ZDTaichuModelClient.generate(self, observation: object, instruction: str) -> str`
  - `ZDTaichuBackend.generate(self, observation: PreparedObservation, instruction: str) -> str`
  - `load_zdtaichu_runtime(model_id=MODEL_ID, revision=MODEL_REVISION, *, use_fast=False, torch_dtype="bfloat16", device_map="auto", attn_implementation="sdpa", trust_remote_code=True) -> ZDTaichuRuntime`
  - `PreparedObservation(text: str = "", images: tuple[object, ...] = ())`
  - `DefaultObservationEncoder.encode(observation) -> PreparedObservation`（`str` → text；PIL `Image.Image` → images；其余 → `UnsupportedObservationError`）
  - `parse_model_output(raw_text: str) -> AgentIntent`
  - `AgentIntent(intent_id: str, target: Target, contract_version="1", action="parking.move")`

### 8.2 可否零生产代码修改完成？**是**（`DIRECTLY_VERIFIED` + `INFERRED`）

- 上述全部为**公开 API**，无需修改即可组合出单轮离线调用。
- **推荐方式：外置实验脚本**（仓库**之外**，例如任务专用临时目录），以 `PYTHONPATH=src` 引入本包：
  - 优点：**零生产代码修改**、不产生新的仓库跟踪文件、不触碰 Fake 路径与既有测试。
  - 组内**无** `scripts/` / `experiments/` 目录（`DIRECTLY_VERIFIED`：`ls` 不存在），故**不建议**
    在仓库内新建脚本目录（会增加未跟踪文件）。
- **生产代码修改：不需要。** 若将来需要“可运行入口”，最小修改点为 `src/vln/app.py` 或新增极小程序，
  但**非本阶段必需**（见 §8.5）。

### 8.3 文本单轮离线验证方案（**仅设计，不执行**）

| 要素 | 设计 |
|---|---|
| 固定 revision | `bc125a9819a421755f4dcebe498eb81c139b65a3` |
| 加载入口 | `load_zdtaichu_runtime(revision=MODEL_REVISION, use_fast=False, torch_dtype="bfloat16", device_map="auto", attn_implementation="sdpa", trust_remote_code=True)`（**不改代码**；`trust_remote_code` 须先获 G4） |
| 观测输入 | **固定文本**观测，例如 `"a parking-lot scene: 3 markers visible; target slot ahead-left"` |
| 指令 | **固定格式指令**：显式要求“只输出符合 `{"contract_version":"1","intent_id":…,"action":"parking.move","target":{"x":…,"y":…,"heading":…}}` 的**单个 JSON 对象**，不要输出任何解释或思考内容”。**经 `instruction` 参数传入**（`_build_messages` 已将其与 text 用 `\n` 连接，`zdtaichu_backend.py:204-207`），**无需改适配器** |
| 生成参数 | `max_new_tokens=1024`、`do_sample=False`（现有默认，**不预调**） |
| 调用路径 | **只调 `ZDTaichuModelClient.generate` + `parse_model_output`**——**物理上不经 pipeline / `build_request` / `HostClient`**（首选）；不调用 `parking.move` |
| 记录项 | 见 §9.1 |
| 判据 | 见 §9.3 |
| 禁止 | 不放宽 parser；不从 think/解释文本猜测 action/target/坐标；不修改原始输出后作为证据 |

### 8.4 视觉单轮离线验证方案（**仅设计，不执行；且应在文本路径就绪后进行**）

| 要素 | 设计 |
|---|---|
| 前置 | 文本单轮验证**已通过或已明确裁定**（`INFERRED` 顺序约束） |
| 图像来源 | **明确来源、许可证与场景语义的真实静态图像**（受控停车场场景）。**本任务未选定、未获取任何图像** |
| 传入方式 | **内存 `PIL.Image.Image` 对象**（`DefaultObservationEncoder` 已支持，`zdtaichu_client.py:128-134`；适配器**拒绝** `str` 路径/URL 与 `bytes`，`zdtaichu_backend.py:158-176`） |
| 必须核实 | 图像**真实进入视觉通道**：`_build_messages` 产生 `{"type":"image","image":<obj>}`（`:200-202`），而非被当作文本或路径描述 |
| 反例界定 | **不得**把 `test_zdtaichu_client.py:238-248` 的**合成 2×2 PIL 图像 + fake backend** 单元测试描述为“真实视觉推理证据”（该测试不涉及真实图像数据、不涉及真实模型） |
| 记录项 | 图像来源/许可/尺寸/哈希摘要 + §9.1 全部记录项 |
| 禁止 | 同上；**不得**用合成图像或 Fake backend 结果充当真实视觉证据 |

### 8.5 若必须修改生产代码：最小范围与证据要求

| 情形 | 是否需要改生产代码 | 说明 |
|---|---|---|
| 文本单轮验证（P1） | **否** | 外置脚本直调公开 API |
| 视觉单轮验证（P2） | **否** | `DefaultObservationEncoder` 已支持 PIL 对象 |
| 固定格式指令 | **否** | 经 `instruction` 参数传入 |
| “可运行真实入口” | **可选** | 最小点：`src/vln/app.py`（或在仓库外脚本内自装配）。**非前置必需** |
| 输出桥接层（仅当 thinking 冲突裁定为必须剥离） | **条件性** | 须独立任务 + 独立评审 + 离线 fixture 测试；**不得放宽 `parse_model_output`** |

> **对既有 Fake 路径与测试的影响：** 采用外置脚本方案时，**零影响**（不新增/不修改任何测试或生产模块）。
> 故本报告**不建议**在本阶段修改任何生产代码。

---

## 9. 输出契约与安全边界

### 9.1 原始输出与证据记录要求（冻结）

后续单轮推理**至少**记录：

1. 模型标识与 revision。
2. 实际环境与依赖版本。
3. 输入文本/图像的来源、类型及必要摘要（图像另记尺寸/哈希）。
4. 模型调用参数（`max_new_tokens`、`do_sample`、`device_map`、`attn_implementation`、dtype）。
5. **原始模型输出（逐字）**——**禁止**先剥离 `think` 或修改后再作为原始证据。
6. `parse_model_output` 解析结果（接受/拒绝）。
7. `AgentIntent` 校验结果。
8. 错误类型、失败阶段与必要日志。
9. 推理耗时与资源使用（若可获取）。
10. **是否发生网络访问或其他副作用**；**若未能证明，写 `NOT_VERIFIED`**。

### 9.2 严格契约与 fail-closed（保持不变）`DIRECTLY_VERIFIED`

- 三层拒绝（`model_output.py:59-85`）：`ModelOutputParseError` / `ModelOutputShapeError` /
  `ModelOutputValidationError`。
- 严格解析（`:113-135`）：非 str、空/空白、畸形/截断、尾随内容、重复键、`NaN`/`Infinity`、
  顶层非对象 **全部拒绝**。
- 顶层字段集合**恰为** `{contract_version, intent_id, action, target}`（`:138-163`）。
- `AgentIntent`：`contract_version=="1"`、`intent_id` 非空非空白且 ≤128、`action=="parking.move"`、
  `target` 恰含有限数值 `x/y/heading`（`agent_intent.py:46-59,123-140,245-278`）。
- **解析成功 ≠ 执行授权**（`model_output.py:30-31` docstring）。
- 空输出在循环层 = `MODEL_STOP`（`pipeline.py:212-215`，**先于** parse）。

### 9.3 Host 零调用 / Stub 零执行 / 失败关闭约束（**执行约束**，见 G7）

| 约束 | 实现方式 |
|---|---|
| Host 零调用 | **首选**：只调 `ZDTaichuModelClient.generate` + `parse_model_output`，**不经** `run_parking_intent`/`run_parking_loop`，**物理上无 Host 路径**（`DIRECTLY_VERIFIED`：parse 是纯数据层，`model_output.py` 无 host 依赖） |
| 双保险（可选） | 若经 pipeline，则用 **fail-if-called spy** 作 `host_client_factory`（注入缝已存在：`pipeline.py:59-98`、`app.py:84-114`） |
| Stub / `parking.move` 零执行 | 不构造 `Request`、不调用 `build_request`、不启动 `kernel_host` |
| 失败关闭 | 非法/不合约输出**保留原始证据并失败**，**不**进入任何执行路径 |
| 判据 | ① 输出纯 JSON 且 parser 接受 → 记录**单例成功**（**仍不得**推定可靠）；② 含 `think` 包装被拒且 Host 零调用 → **实验通过**（真实模型实例验证 fail-closed）；③ 出现截断特征 → 记录，**不得**顺手调参；④ **Host 被调用 → 立即阻断停止**；⑤ 加载/推理报错 → 保留栈并停止，**不得**绕过或降级校验 |

---

## 10. G1–G7 授权与执行门槛矩阵

> **默认状态：`NOT_AUTHORIZED`。** 本任务**不授予**任何下载、安装、代码执行、模型加载、
> 真实推理或 Host 执行权限。

| # | 事项 | 当前状态 | 授权主体 | 前置条件 | 执行内容 | 禁止事项 | 验收证据 | 失败停止条件 |
|---|---|---|---|---|---|---|---|---|
| **G1** | 获取模型资产（≈18.24 GiB，5 分片） | **NOT_AUTHORIZED** | 负责人 | 选定来源（HF/镜像/ModelScope） | 按 pinned revision 拉取至 `/home/gaosong/models/ZDTaichu5.0-9B`，校验 index/哈希 | 不用 `main` 等可变分支；不跳过校验；失败不自动重试覆盖 | 文件清单 + 字节数 + SHA-256 清单 | 校验不一致 / 空间不足 → 停止 |
| **G2** | 安装/调整专用环境依赖 | **NOT_AUTHORIZED** | 负责人 | 仅限 `vln-zdtaichu` | 安装 `transformers`/`torch`/`torchvision`/`timm`/`accelerate`/`Pillow`/`numpy`/`safetensors`；安装前 `pip freeze` | 不改 base、不跨 env 拼装、不降级硬约束 | `pip freeze` 前后 + 导入与版本检查通过 | 解析冲突 / 导入失败 → 停止并回退 |
| **G3** | 审查模型自定义代码（8 文件） | **NOT_AUTHORIZED** | 负责人 | G1 完成（文件在机） | 静态逐文件审计：网络/动态导入/文件/环境访问、`modeling.py` 与 `cradio_model.py` 逐行 | **不执行**自定义代码；不边审边跑 | 审计清单 + 风险结论 | 发现未缓解的高风险 → 停止并上报 |
| **G4** | 授权执行自定义代码 / 启用 `trust_remote_code` | **NOT_AUTHORIZED** | 负责人 | G3 结论 | 批准 `trust_remote_code=True` 生效 | 未过 G3 不得启用 | G3 结论 + 明确批准记录 | G3 未完成 → 不启用 |
| **G5** | 运行真实模型**文本**单轮离线推理 | **NOT_AUTHORIZED** | 负责人 | G1+G2+G4，及 G7 约束就绪 | 按 §8.3 执行一次；记录 §9.1 全部项 | 不调 Host/`parking.move`；不放宽 parser；不改原始输出 | 原始输出逐字 + parser 结果 + Host 零调用证据 | Host 被调用 / 未预期副作用 → 立即停止 |
| **G6** | 运行真实模型**视觉**单轮离线推理 | **NOT_AUTHORIZED** | 负责人 | G5 通过或已裁定 | 按 §8.4 执行一次（真实图像，PIL 内存对象） | 同上；不得用合成图像冒充真实视觉证据 | 图像来源/许可/哈希 + 原始输出 + 视觉通道证据 | 图像被当作文本 / 网络访问发生 → 停止 |
| **G7** | **执行约束**（非独立授权项）：G5/G6 期间 Host 零调用、`parking.move` 零执行、失败关闭 | **NOT_APPLICABLE（作为独立授权）** | — | 随 G5/G6 生效 | 由 §9.3 的实现方式保证 | 违反即中止实验 | Host 零调用的直接证据（spy 未被触发 / 未经 pipeline） | 一旦 Host 被调用 → 立即阻断并停止 |

> **G7 说明（依任务书 §5.G 与 GLM-5.3 NOTE-3）：** G7 **不是**需要单独授权的操作，而是
> G5/G6 **执行期间必须遵守的约束**，因此其“授权”栏为 `NOT_APPLICABLE`，与 G5/G6 绑定生效。

---

## 11. 阻断项、风险与未验证证据

### 11.1 阻断项（阻断真实推理执行）

| # | 阻断项 | 状态 | 证据 | 解除条件 |
|---|---|---|---|---|
| B-1 | 目标 env 无推理依赖 | `DIRECTLY_VERIFIED` | §6.1 | G2 |
| B-2 | 本机无模型资产 | `DIRECTLY_VERIFIED` | §5.3 | G1 |
| B-3 | 自定义代码未审查 / `trust_remote_code` 未授权 | 组织性事实 | §7.1（无授权痕迹）+ `HISTORICAL_REPORT` | G3 + G4 |
| B-4 | 无可运行真实推理入口 | `DIRECTLY_VERIFIED` | §8.1（仅导出，无装配点） | 外置脚本（无需改生产代码）|
| B-5 | 链路无格式指令 | `DIRECTLY_VERIFIED`（静态） | §8.3（`instruction` 无格式约束） | 调用点传入格式指令 |
| B-6 | thinking 与严格 JSON 冲突未裁定 | `NOT_VERIFIED` | `HISTORICAL_REPORT`（`06A`/`08A`） | G5 观察真实输出后裁定 |

### 11.2 风险

| # | 风险 | 级别 | 缓解 |
|---|---|---|---|
| R-1 | `trust_remote_code` 执行未知第三方代码 | 高 | G3 审查 + G4 独立授权；适配器已拒绝 `str`/`bytes` 图像（阻断网络路径） |
| R-2 | 依赖版本不兼容（3.13+tf5.3+torch2.10） | 中 | G2 安装后先做导入/版本检查再加载模型 |
| R-3 | 模型输出不合约（含 think / 非 JSON） | 中 | fail-closed 保持；**不放宽 parser**；必要时独立评估窄桥接层 |
| R-4 | 真实推理误触 Host | 高 | §9.3：不经 pipeline + fail-if-called spy 双保险 |
| R-5 | 资产来源不可达/被篡改 | 中 | G1 固定 revision + 逐文件校验；失败即停 |

### 11.3 未验证证据（`NOT_VERIFIED`）

| 项 | 原因 |
|---|---|
| 模型侧一切事实（权重体积、分片、thinking 模板、`vision_utils` 网络路径、安装行、8 文件清单） | 模型资产不在本机，禁止联网 → 仅 `HISTORICAL_REPORT` |
| revision `bc125a98…` 远端内容 | 禁止联网 |
| 依赖可安装性与运行时兼容 | 禁止安装/导入 |
| GPU/驱动/磁盘/内存数值 | 本任务**未执行** `nvidia-smi`/`df`/`free`（`PRIOR_REPORT` 自述） |
| `--collect-only` 测试计数 | 本任务**未运行 pytest**（`PRIOR_REPORT` 自述，GLM-5.3 记为 `PARTIALLY_VERIFIED`） |
| 模型能否产出合规 JSON；视觉推理能否成立 | 需真实推理（G5/G6） |
| `from_messages` 是否透传 `enable_thinking` | 模型源码不在本机（`HISTORICAL_REPORT` 记载“不透传”） |

---

## 12. 后续任务建议

### 12.1 最小下一步（建议负责人批准的最小操作）

**建议先批准 `G2`（依赖安装）与 `G1`（资产获取）两项前置，二者彼此独立、且不改动任何仓库代码。**
理由：B-1 与 B-2 是**各自独立**的充分必要条件缺失（无依赖或无资产则任何真实推理都不可能）；
先解除这两项，才能让 G3/G4/G5 具备可执行前提。

### 12.2 建议的 `M1-VLN-REAL-MODEL-02B` 范围

**只做“文本单轮离线推理”一件事（G5），并以 Host 零调用为硬约束：**

1. 在 `vln-zdtaichu` 内完成依赖安装并记录 `pip freeze`。
2. 以固定 revision 获取资产并校验。
3. 完成自定义代码静态审查并决定 `trust_remote_code` 授权。
4. 以**外置脚本**（`PYTHONPATH=src`，**不改生产代码**）执行**一次**文本单轮推理，
   记录 §9.1 全部项目，断言 Host 零调用。
5. 依真实输出格式**裁定** thinking 冲突的后续方案（不实施）。

**明确不在 02B 范围：** 视觉推理（G6）、多轮闭环（L5）、参数寻优、真实车辆/Host 执行。

### 12.3 02B 的可验证验收标准

- 环境：`vln-zdtaichu` 依赖版本与安装前快照可复现；导入检查通过。
- 资产：文件清单、字节数、SHA-256 与 pinned revision 一致。
- 审查：8 文件审计清单存在且风险结论明确；授权决定有记录。
- 推理：**原始输出逐字**落盘；`parse_model_output` 结果与确切异常类型（若拒绝）记录；
  **Host 零调用**有直接证据；无未预期副作用（否则标 `NOT_VERIFIED`）。
- 结果裁定：**单例成功 ≠ 可靠支持**（不得由一次通过推定契约已满足）。

### 12.4 必须等待负责人授权的操作

**G1–G6 全部**（下载、安装、自定义代码执行、`trust_remote_code`、文本推理、视觉推理）。
**G7 为执行约束**，随 G5/G6 生效，无须单独授权。

---

## 13. 最终裁决

# **`READY_FOR_OWNER_DECISION`**

**方案完整性结论：已完成。** 模型资产方案（§5.4）、依赖准备表（§6.2）、自定义代码审查与
操作阶段分离（§7）、最小单轮调用设计（§8，含文本/视觉）、输出契约与安全边界（§9）、
G1–G7 授权矩阵（§10）均已形成，负责人可**逐项决定**批准与否。

**四项状态回答（依任务书 §7）：**

1. **方案完整性：** 完整，可决策。
2. **真实推理当前是否可执行：** **否。** 前置 B-1/B-2 未满足（`DIRECTLY_VERIFIED`），
   B-3/B-4/B-5 未解决，B-6 未裁定。
3. **是否需要生产代码修改：** **否**（P1 文本单轮经外置脚本零改动完成；
   视觉单轮亦无需改动；任何代码修改须独立任务 + 独立评审）。
4. **当前是否拥有真实推理执行授权：** **否。** G1–G6 全部 `NOT_AUTHORIZED`。

> **本任务结束时停留在准备与授权决策阶段；未自行启动 `M1-VLN-REAL-MODEL-02B`。**

---

## 14. 结束时工作区保护核验 `DIRECTLY_VERIFIED`

| 检查 | 结果 |
|---|---|
| 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP`（未变） |
| HEAD | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`（**未变**） |
| 分支 | `main`（未变） |
| 开始 `git status --short` | 60（8 M + 52 ??） |
| 结束 `git status --short` | 61（8 M + 53 ??）——**新增仅本报告** |
| 已跟踪修改数 | 8（**未变**，均早于本任务） |
| 除本报告外的本任务新增/修改 | **无** |
| 是否修改/删除既有未跟踪或已跟踪文件 | **无** |
| 是否覆盖目标文件 | **否**（新建前已确认不存在） |
| 是否有模型下载/依赖安装/模型加载/自定义代码执行/Host 执行 | **无** |
| 是否运行 Python/Conda/Pip/pytest/GPU 检测 | **无** |
| 是否联网 | **无** |
| 是否 Git 写操作 | **无** |
| 是否向上游推送 | **无** |
| `Agent-Kernel/` | 未触碰；确认无 `.git` |

> 本任务唯一写入：`docs/M1-VLN-REAL-MODEL-02A-PREP_REPORT.md`（新建）。

---

*报告结束。`DIRECTLY_VERIFIED` 项均基于本任务实际只读核验；模型侧结论均标注为 `HISTORICAL_REPORT`
且本机未复核；未验证事项均标 `NOT_VERIFIED`，未包装为成功结论。*
