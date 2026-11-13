# M1-VLN-REAL-MODEL-02B-G1G2-EXEC — 执行报告

**任务编号：** `M1-VLN-REAL-MODEL-02B-G1G2-EXEC`
**报告路径：** `docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md`（写入前已确认不存在）
**执行时间窗口：** 2026-10-16 09:00 – 09:40 (+08:00)
**证据目录（仓库外临时目录）：** `/tmp/vln-02b-g1g2/`

## 最终裁定

| 项 | 裁定 |
|---|---|
| **G1 模型资产获取** | **`BLOCKED`** |
| **G2 隔离推理环境准备** | **`PASS`** |

**一句话结论：** G2 已在隔离环境 `vln-zdtaichu` 内完成并通过导入检查；G1 因**官方来源
`huggingface.co` 在本机不可达**而未能执行任何下载，**未擅自切换镜像/第三方托管**，需负责人决策
后方可继续。

**证据标记：** `DIRECTLY_VERIFIED` / `PRIOR_REPORT` / `HISTORICAL_REPORT` / `INFERRED` / `NOT_VERIFIED` / `CONTRADICTED`。

---

## 1. 任务范围、负责人授权与禁止事项

### 1.1 负责人已批准范围（不可扩大解释）

| 编号 | 事项 | 决策 | 本任务执行情况 |
|---|---|---|---|
| G1 | 获取模型资产 | **APPROVED**（来源策略 `official_first`；哈希策略 `require_verified`） | **未执行** — 官方来源不可达 → `BLOCKED` |
| G2 | 准备隔离推理环境 | **APPROVED**（环境策略 `isolated`） | **已执行并通过** |
| G3 | 审查模型自定义代码 | `NOT_AUTHORIZED` | 未执行（本报告未进入 G3） |
| G4 | 授权执行自定义代码 / `trust_remote_code` | `NOT_AUTHORIZED` | 未执行 |
| G5 | 真实文本单轮推理 | `NOT_AUTHORIZED` | 未执行 |
| G6 | 真实视觉单轮推理 | `NOT_AUTHORIZED` | 未执行 |
| G7 | G5/G6 期间的强制约束（Host 零调用等） | 强制约束 | 未进入适用阶段 |

### 1.2 本任务**未**执行的操作（如实声明）

- **未**执行模型仓库中的任何自定义代码。
- **未**设置或启用 `trust_remote_code=True`。
- **未**调用 `from_pretrained()` 或任何会加载模型权重/执行模型代码的接口。
- **未**进行任何真实文本推理或视觉推理。
- **未**启动 VLN-AVP Host。
- **未**调用 Agent-Kernel Runtime / Capability / `parking.move`。
- **未**进行真实车辆或机器人控制。
- **未**修改生产代码、模型适配器、`AgentIntent` 契约或任何测试。
- **未**自动开始 G3/G4/G5/G6。
- **未**向任何上游仓库推送内容；**未**触碰 `Agent-Kernel/` 内容。
- **未**执行 `git add/reset/clean/checkout/stash/commit` 等 Git 写操作。

> 本任务对仓库的**唯一写入**为新建本报告。

---

## 2. 开始时与结束时的工作区状态

### 2.1 任务开始（2026-10-16 09:0x）`DIRECTLY_VERIFIED`

| 项 | 值 |
|---|---|
| 实际工作目录 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| Git 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel` 一致） |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| `git status --short` | **62** 条（8 已跟踪修改 `M` + 54 未跟踪 `??`） |
| 暂存区 / stash | 空 / 空 |
| 目标报告文件 | `docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md` **不存在**（无覆盖风险） |
| 目标模型目录 | `/home/gaosong/models` **不存在** |
| 已有模型资产 / 下载中文件 | **无**（无 `.incomplete`/`.tmp`/`.part` 模型下载残留） |

**状态链自洽：** 60（02A 开始）→ 61（02A PREP_REPORT）→ 62（02A PREP_REVIEW_GLM53，
mtime 2026-10-16 00:12）。本任务开始即 **62**，与既有报告链条一致。

### 2.2 任务结束（2026-10-16 09:4x）`DIRECTLY_VERIFIED`

| 项 | 值 |
|---|---|
| HEAD | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`（**未变**） |
| 分支 | `main`（未变） |
| `git status --short` | **63** 条（8 M + 55 ??）——新增仅为**本报告** |
| 暂存区 / stash | 空 / 空 |
| 仓库内 09:00 之后被修改的文件 | **仅本报告** |
| 目标模型目录 | **仍不存在**（G1 BLOCKED，未创建） |

---

## 3. 模型官方来源、revision 和资产目录

| 项 | 值 | 证据 |
|---|---|---|
| 模型仓库 ID（代码常量） | `TaichuAI/ZDTaichu5.0-9B` | `DIRECTLY_VERIFIED`（`src/vln/vlm/zdtaichu_backend.py:60`） |
| 目标 revision（不可变） | `bc125a9819a421755f4dcebe498eb81c139b65a3` | `DIRECTLY_VERIFIED`（`zdtaichu_backend.py:64`） |
| 官方托管方 | HuggingFace（`huggingface.co/TaichuAI/ZDTaichu5.0-9B`） | `PRIOR_REPORT`（02A §5.1）/ `HISTORICAL_REPORT`（06A） |
| 建议目标目录 | `/home/gaosong/models/ZDTaichu5.0-9B` | 任务书 §3 |
| 目标目录当前状态 | **不存在**（未创建） | `DIRECTLY_VERIFIED` |

**官方来源可达性核验结果（G1 阻断根因）`DIRECTLY_VERIFIED`：**

| 探测目标 | 命令 | 结果 |
|---|---|---|
| 官方 API | `curl -m 20 https://huggingface.co/api/models/TaichuAI/ZDTaichu5.0-9B` | **`000`（超时）** |
| 官方根 | `curl -m 15 https://huggingface.co` | **`000`（超时）** |
| 官方 CDN | `curl -m 15 https://cdn-lfs.huggingface.co` | **`000`（超时）** |
| 复测（3 次，各 15 s） | `curl` 重试 | 3/3 **超时**，`time_connect=0.000000s`（**TCP 从未建立**） |
| DNS（A 记录） | `getent ahostsv4` / `dig +short A` | `huggingface.co → 31.13.96.192` |
| DNS（AAAA） | `getent hosts` | `2a03:2880:f112:83:face:b00c:0:25de` |
| 强制 IPv4 | `curl -4 https://huggingface.co` | **`000`（超时）** |
| 代理环境变量 | `env \| grep -i proxy/hf` | **未设置**（无 `HTTP_PROXY` 等） |

**DNS 异常判定：** `huggingface.co` 的 A 记录解析为 **`31.13.96.192`**，属 **Meta/Facebook 网段**
（`31.13.0.0/16`），并非 HuggingFace 的实际地址；且 IPv4/IPv6 均无法建立 TCP 连接。
`INFERRED`：本机对该域名存在 **DNS 污染/网络层阻断**，而非服务端故障或本地配置错误。

**结论：** 在 `official_first` 策略下，**官方来源不可用**。依任务书 §4.1 规定，
**停止并报告，不得擅自切换镜像/第三方托管/其他 revision/其他模型仓库**。
故本任务**未发起任何下载**，**未使用任何镜像**。

**为便于负责人决策而执行的只读可达性探测（仅连通性，未取内容、未下载）`DIRECTLY_VERIFIED`：**

| 备选来源 | 探测 | 结果 |
|---|---|---|
| `modelscope.cn` | `curl -m 15 -o /dev/null -w %{http_code}` | **`302`（可达）** |
| `hf-mirror.com` | 同上 | **`200`（可达）** |

> 上述两项仅为**连通性诊断**，用于支撑负责人的决策请求；**未**查询其内容、**未**下载任何文件、
> **未**将其采纳为资产来源。

---

## 4. 下载文件清单、大小及可信哈希验证证据

**本任务未下载任何模型文件。** 因此：

| 项 | 结果 |
|---|---|
| 下载文件清单 | **空**（未执行下载） |
| 文件大小 | 不适用 |
| 可信预期哈希 | **未取得**（官方来源不可达，无法获取官方发布的哈希基准） |
| 实际计算哈希 | 不适用（无文件） |
| 哈希比对结果 | 不适用 |
| 分片完整性 | 不适用 |
| 缺失/多余/异常文件 | 不适用 |

**未使用文件大小、下载成功、可打开性或分片索引存在性替代哈希验证。**

---

## 5. 哈希来源无法确认时的阻断原因（G1）

### 5.1 阻断的直接证据

1. 官方托管 `huggingface.co`（含 API、根站点、CDN-LFS）在本机**全部超时且 TCP 从未建立**
   （`DIRECTLY_VERIFIED`，见 §3）。
2. 其 DNS A 记录被解析到非 HuggingFace 网段（`31.13.96.192`），指向网络层干扰（`INFERRED`）。
3. 本机**未配置任何代理**（无 `HTTP_PROXY`/`HTTPS_PROXY`），无可用替代官方通道（`DIRECTLY_VERIFIED`）。

### 5.2 为何不能降级通过

- 负责人哈希策略为 **`require_verified`**：必须有**可信预期值**（官方发布的哈希清单，或官方仓库中
  可验证来源、与该 revision 对应的可信文件元数据）。
- 官方来源不可达 → **无法取得可信预期哈希**；`require_verified` 明确**禁止**用本地自算 SHA-256
  充当可信预期值，**禁止**以大小/下载成功/可打开代替哈希验证，**禁止**以另一套未获批准的哈希
  策略绕过。
- 因此 G1 **不得**标记为 `PASS`，也**不得**标记为 `PARTIAL`（连资产都不存在）；正确状态为 **`BLOCKED`**。

### 5.3 需负责人决策的事项

请负责人在以下选项中**明确指定**（本任务不自行选择）：

| 选项 | 说明 | 需负责人确认的点 |
|---|---|---|
| **A. 授权 `modelscope.cn` 作为来源** | 同一发布方 `TaichuAI` 在 ModelScope 亦有同名发布（`HISTORICAL_REPORT`）；该站可达 | 是否认可其为“官方渠道”；以何种基准建立可信哈希（历史报告记载 ModelScope 提供**逐文件 SHA-256**） |
| **B. 授权 `hf-mirror.com` 作为来源** | 该镜像可达；`HISTORICAL_REPORT` 记载其内容与 HF 逐文件 SHA-256 一致 | 是否接受第三方镜像作为可信来源及其哈希基准 |
| **C. 先恢复官方通道** | 为本机提供可达 `huggingface.co` 的网络（代理/VPN 等） | 网络侧改动属环境外变更，需负责人安排 |
| **D. 其他** | 负责人指定其他来源与哈希基准 | 来源身份 + revision + 可信哈希基准三者齐备 |

> **无论选择哪项，G1 继续执行前均需满足：** 官方/授权来源身份核实、revision
> `bc125a98…` 核实、文件清单与分片索引符合预期、**每个文件有可信预期哈希且实际值全部匹配**。

---

## 6. 隔离环境身份、Python 版本及安装前后包快照（G2）

### 6.1 环境身份 `DIRECTLY_VERIFIED`

| 项 | 值 |
|---|---|
| 环境名 | `vln-zdtaichu` |
| 环境根 | `/home/gaosong/anaconda3/envs/vln-zdtaichu` |
| Python 可执行文件 | `/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python` → `python3.13` |
| Python 版本 | **3.13.16** |
| pip | **26.2.1**（`.../site-packages/pip`） |
| 环境管理工具 | conda（`/home/gaosong/anaconda3/bin/conda env list` 已列出该环境） |
| 安装方式 | **仅在该环境内 `pip install`**（未使用 `conda install`、未改 base、未跨 env） |
| 基础环境（base） | **未修改**（`torch 2.8.0+cu129` / `torchvision 0.23.0+cu129` 保持；`transformers`/`timm` 仍不存在）`DIRECTLY_VERIFIED` |
| 其他项目环境 | **未修改**（例：`llama-factory` 仍为 `transformers 4.55.0`）`DIRECTLY_VERIFIED` |

### 6.2 安装前快照

- **观测值（会话 stdout）`DIRECTLY_VERIFIED`：**
  ```
  packaging==26.3
  pygame==2.6.1
  setuptools==84.0.0
  wheel==0.47.0
  ```
- **证据文件：** `/tmp/vln-02b-g1g2/pip-freeze-before-RECONSTRUCTED.txt`
  （**标注为“重建”**：原始 `tee` 目标因临时目录尚未创建而未能写入，故该文件为事后按会话
  输出忠实重建，非原始捕获件；内容与 `PRIOR_REPORT`（02A §6.1、08B-PREP）记载一致。）

### 6.3 安装后快照

- **证据文件：** `/tmp/vln-02b-g1g2/pip-freeze-after.txt`（`pip freeze`，`DIRECTLY_VERIFIED`）
- 安装后新增（节选，完整见证据文件）：`torch==2.10.0+cu129`、`torchvision==0.25.0+cu129`、
  `transformers==5.3.0`、`timm==1.0.30`、`accelerate==1.15.0`、`numpy==2.5.2`、`pillow==12.3.0`、
  `safetensors==0.8.0`、`tokenizers==0.22.2`、`huggingface_hub==1.33.0`、`requests==2.34.2`、
  `triton==3.6.0`、`cuda-bindings==12.9.4` 及 `nvidia-*-cu12` 系列。

### 6.4 磁盘与资源 `DIRECTLY_VERIFIED`

| 项 | 值 |
|---|---|
| `/home` 可用空间（安装前） | 1.2 T（已用 25%） |
| `/home` 可用空间（安装后） | 1.2 T（已用 26%） |
| 环境占用 | 8.1 G |
| pip 缓存占用 | 28 G（`/home/gaosong/.cache/pip`，未清理） |

> **未执行** `nvidia-smi`；GPU 与驱动信息见 §8 导入检查中的 torch 运行时探测。

---

## 7. 每个实际安装的依赖、版本、来源与安装结果

**安装命令与日志（`DIRECTLY_VERIFIED`，退出码均为 0）：**

| 步骤 | 命令 | 索引来源 | 退出码 | 日志 |
|---|---|---|---|---|
| 0 | `pip install --dry-run --index-url https://download.pytorch.org/whl/cu129 torch==2.10.0 torchvision==0.25.0` | PyTorch 官方索引 | **0** | `/tmp/vln-02b-g1g2/dryrun-torch.txt` |
| 1 | `pip install --index-url https://download.pytorch.org/whl/cu129 torch==2.10.0 torchvision==0.25.0` | PyTorch 官方索引 | **0** | `/tmp/vln-02b-g1g2/install-torch.log` |
| 2 | `pip install --index-url https://pypi.org/simple transformers==5.3.0 accelerate timm` | PyPI | **0** | `/tmp/vln-02b-g1g2/install-transformers.log` |
| 3 | `pip install --index-url https://pypi.org/simple requests` | PyPI | **0** | `/tmp/vln-02b-g1g2/install-requests.log` |

**步骤 0（解析预览）结果：** 解析**无冲突**，`Would install … torch-2.10.0+cu129 torchvision-0.25.0+cu129 …`
（完整列表见 `dryrun-torch.txt`）。

**关键依赖与来源：**

| 依赖 | 安装版本 | 来源索引 | 可追溯依据 | 结果 |
|---|---|---|---|---|
| `torch` | **2.10.0+cu129** | `download.pytorch.org/whl/cu129` | 索引链接带 `#sha256=e116126decbfbd1fc6f8e07c0d1527f014b0b787b50479d84592ccc44870f8d5`（cp313/x86_64 wheel）`DIRECTLY_VERIFIED` | 成功 |
| `torchvision` | **0.25.0+cu129** | `download.pytorch.org/whl/cu129` | 索引链接带 `#sha256=cfab8bae06354a09485b9890fc8b909e54c5ac0df84113f44ef0d7dbbba444b3`（cp313/x86_64）`DIRECTLY_VERIFIED` | 成功 |
| `transformers` | **5.3.0** | `pypi.org/simple` | PyPI `transformers/5.3.0/json`：`requires_python >=3.10.0`，wheel `transformers-5.3.0-py3-none-any.whl` `DIRECTLY_VERIFIED` | 成功 |
| `timm` | 1.0.30 | PyPI | 官方安装行含 `timm`（`HISTORICAL_REPORT`） | 成功 |
| `accelerate` | 1.15.0 | PyPI | 官方安装行含 `accelerate`（`HISTORICAL_REPORT`） | 成功 |
| `requests` | 2.34.2 | PyPI | 模型 `vision_utils.py` 直接 import（`HISTORICAL_REPORT`）；`transformers 5.3.0` 不再传递引入 | 成功 |
| `safetensors` | 0.8.0 | PyPI | 经 transformers 传递 | 成功 |
| `numpy` | 2.5.2 | PyPI（经 torchvision） | 传递依赖 | 成功 |
| `pillow` | 12.3.0 | PyPI（经 torchvision） | 模型 `image_processing.py` 直接 import（`HISTORICAL_REPORT`） | 成功 |
| `tokenizers` | 0.22.2 | PyPI（经 transformers） | — | 成功 |
| `huggingface_hub` | 1.33.0 | PyPI（经 transformers） | — | 成功 |
| `triton` / `cuda-bindings` / `nvidia-*-cu12` | 见快照 | PyTorch 索引 | torch 2.10.0+cu129 依赖 | 成功 |

**版本方案的依据与证据等级：**

- 版本集合来自 `HISTORICAL_REPORT` 记载的**官方 README 安装行**
  （`transformers==5.3.0 torch==2.10.0 torchvision==0.25.0 accelerate timm`）
  与 `PRIOR_REPORT`（02A §6.2 依赖表）。
- `transformers>=5.3.0` 为**模型源码硬断言**（`HISTORICAL_REPORT`；本机无模型源码，**未独立复核**）。
- **本任务独立验证的是“这些版本真实存在且可安装/可导入”**（`DIRECTLY_VERIFIED`）；
  **未**独立验证其与模型仓库 `requirements`/`config.json` 的逐项一致性——因官方来源不可达（见 §5）。
  → 该项 **`NOT_VERIFIED`**。

**未安装且有意不安装：** `sentencepiece`（tokenizer 为 fast 后端，模型源码无该 import）、
`decord`（仅视频路径可选）——依 02A §6.2 判定。

**明确未执行：** 未执行模型自定义代码；未 `from_pretrained()`；未加载权重；未推理；未启动 Host。

---

## 8. 导入检查结果 `DIRECTLY_VERIFIED`

证据文件：`/tmp/vln-02b-g1g2/import-check.txt`

```
=== import + version checks ===
  OK   torch            2.10.0+cu129
  OK   torchvision      0.25.0+cu129
  OK   transformers     5.3.0
  OK   timm             1.0.30
  OK   PIL              ?            (Pillow 12.3.0)
  OK   numpy            2.5.2
  OK   accelerate       1.15.0
  OK   safetensors      0.8.0
  OK   requests         2.34.2
  OK   tokenizers       0.22.2
  OK   huggingface_hub  1.33.0
  OK   packaging        26.3
=== torch device info (informational; no model loaded) ===
  torch.__version__: 2.10.0+cu129
  torch.version.cuda: 12.9
  cuda.is_available(): True
  device_count: 2
  device0: NVIDIA GeForce RTX 4090
=== NO model was loaded, no from_pretrained called, no custom code executed ===
```

**说明与边界：**

- 上述为**轻量导入检查**：仅 `import`，**未**调用 `from_pretrained()`、**未**加载任何权重、
  **未**执行模型自定义代码（`trust_remote_code` 未启用）。
- `torch.cuda.is_available()==True`、`device_count==2` 属**运行时探测**；**不等价于**
  “模型可成功加载或推理”。
- **不得**由本节推断 `torch_dtype=bfloat16` / `device_map="auto"` / `attn_implementation="sdpa"`
  在 9B 模型上的可行性——该组配置 **`NOT_VERIFIED`**（属 G5 范围）。

### 8.1 G2 验证等级（依任务书 §5.4）

| 等级 | 状态 |
|---|---|
| 依赖已下载 | ✅ 是 |
| 依赖已安装 | ✅ 是（pip 报告成功，退出码 0） |
| 依赖可导入 | ✅ 是（上表全部 OK） |
| **真实模型可运行** | ❌ **本任务不验证，且不声称通过** |

---

## 9. 失败、警告、未验证项及后续建议

### 9.1 失败 / 警告

| 项 | 说明 |
|---|---|
| G1 官方来源不可达 | **阻断**（§3、§5）；无下载发生 |
| 安装前快照文件未原始落盘 | **流程瑕疵**：`tee` 目标目录当时尚未创建；已用**标注为重建**的文件补齐（§6.2），值与会话输出及历史报告一致 |

其余安装步骤**无失败、无警告升级**（三次 pip 安装均退出码 0；无 `ERROR`；无依赖冲突）。

### 9.2 未验证项 `NOT_VERIFIED`

| 项 | 原因 | 最小补证方法（需授权） |
|---|---|---|
| 依赖与模型仓库 `requirements`/`config.json` 的逐项一致性 | 官方来源不可达 | G1 解决后核对 |
| `bfloat16` / `device_map="auto"` / `sdpa` 在 9B 模型上的可行性 | 需加载模型 | G5 |
| 单卡 bf16 显存是否足够 | 需加载模型 | G5 |
| 模型是否可用 `enable_thinking=False` 产出纯 JSON | 需真实推理 | G5 |
| 模型自定义代码的网络/动态导入行为 | 需 G1+G3 | G3 |
| 模型资产完整性（哈希） | 无资产 | G1 |

### 9.3 后续建议

1. **先解决 G1 来源决策**（§5.3），再执行下载与 `require_verified` 哈希校验。
2. G2 环境已就绪，**无需**重复安装；若后续调整版本，先 `pip freeze` 快照并保留回退路径。
3. 在 G1+G2 完成后，**再**申请 **G3**（对**实际获取的** 8 个自定义代码文件做静态审查）。
4. G3 通过后由负责人**单独**决定 **G4**；G5/G6 另行申请，并全程遵守 **G7**（Host 零调用、
   不启动 Runtime、不执行泊车动作）。
5. 后续真实单轮验证优先使用**外置实验脚本**（`PYTHONPATH=src`），避免先改生产代码。

---

## 10. 是否执行过禁操的如实回答

**必须明确回答的问题：**

| 问题 | 回答 |
|---|---|
| 是否执行过模型自定义代码？ | **否** |
| 是否设置/启用 `trust_remote_code=True`？ | **否**（代码中该默认值仅为静态配置，**未被触发/执行**） |
| 是否加载过模型（`from_pretrained()` 等）？ | **否** |
| 是否运行过真实文本推理？ | **否** |
| 是否运行过真实视觉推理？ | **否** |
| 是否启动过 VLN-AVP Host？ | **否** |
| 是否调用过 Agent-Kernel Runtime / Capability / `parking.move`？ | **否** |
| 是否调用过 `parking.move`（含 Stub）？ | **否** |
| 是否进行过真实车辆/机器人控制？ | **否** |
| 是否修改过生产代码/测试/配置？ | **否**（唯一写入为本报告） |
| 是否执行过 Git 写操作？ | **否** |
| 是否向 Agent-Kernel 上游推送？ | **否** |
| 是否下载过模型权重？ | **否**（G1 未执行） |
| 是否安装过依赖？ | **是** — 仅限 G2 批准的依赖，**仅**在隔离环境 `vln-zdtaichu` 内 |

---

## 11. Git 工作区前后对比

| 项 | 开始 | 结束 | 变化 |
|---|---|---|---|
| 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP` | 同 | 无 |
| HEAD | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` | 同 | **无** |
| 分支 | `main` | `main` | 无 |
| 已跟踪修改 | 8 | 8 | **无** |
| 删除 / 重命名 | 0 / 0 | 0 / 0 | 无 |
| 未跟踪文件 | 54 | 55 | **+1（本报告）** |
| `git status --short` 总数 | 62 | 63 | +1（本报告） |
| 暂存区 | 空 | 空 | 无 |
| stash | 空 | 空 | 无 |
| `Agent-Kernel/` | 未触碰 | 未触碰 | 无 |

**逐项解释变化：** 唯一新增为 `?? docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md`（本报告）。
无覆盖既有文件；无删除；08:00 之后仓库内被修改的文件经 `find -newermt` 复核**仅本报告**。
本次依赖安装写入的是**环境目录**（`anaconda3/envs/vln-zdtaichu`）与 **pip 缓存**
（`~/.cache/pip`），**不在仓库内**。

---

## 12. G1、G2 分别裁定

### G1 = `BLOCKED`

| 验收条件（任务书 §8） | 结果 |
|---|---|
| 官方来源身份已核实 | ❌ **无法核实**（官方不可达） |
| 固定 revision 已核实 | ⚠️ 仅 **代码常量** 已核实（`DIRECTLY_VERIFIED`）；远端内容 **`NOT_VERIFIED`** |
| 所需模型文件齐全 | ❌ 无资产 |
| 文件清单与分片索引符合预期 | ❌ 无法获取 |
| 每个文件具有可信预期哈希 | ❌ **无法取得**（`require_verified` 未满足） |
| 实际哈希与可信预期全部匹配 | ❌ 未执行 |
| 下载未覆盖/破坏既有资产与工作区 | ✅ 未下载（且无既有资产可破坏） |

**裁定：`BLOCKED`。** 阻断根因：**官方来源 `huggingface.co` 在本机不可达（网络层阻断）**，
且**未获授权**切换镜像/第三方托管。**不得**以大小/下载成功/可打开/索引存在替代哈希验证。

### G2 = `PASS`

| 验收条件（任务书 §8） | 结果 |
|---|---|
| 目标环境身份、位置、Python 版本已核实 | ✅ `vln-zdtaichu` / `…/envs/vln-zdtaichu` / 3.13.16 |
| 安装前环境快照已保存 | ✅（原始 tee 失败，已用**标注重建**文件补齐） |
| 依赖版本与来源有可追溯依据 | ✅ PyTorch 官方索引（含 `#sha256`）+ PyPI（含 `requires_python`/wheel）+ 历史官方安装行 |
| 安装在指定隔离环境内完成 | ✅ |
| 安装后环境快照已保存 | ✅ `pip-freeze-after.txt` |
| 必要的轻量导入检查通过 | ✅ §8 全部 OK |
| 未修改基础环境或其他项目环境 | ✅ 已复核（§6.1） |
| 未执行模型自定义代码、模型加载、真实推理、Host/Capability 调用 | ✅ §10 |

**裁定：`PASS`**（**附带声明**：依赖版本集合与模型仓库自身依赖声明的一致性
**`NOT_VERIFIED`**，因官方来源不可达；该项不影响“依赖已安装、可导入”的直接结论，但**不能**
据此声称“真实模型可运行”。）

---

## 13. G3/G4/G5/G6 授权状态声明

**G3、G4、G5、G6 **仍为 `NOT_AUTHORIZED`**。** 本任务**未**自动开始 G3/G4/G5/G6，
也**未**将后续阶段视为已预先获批。**G7 为 G5/G6 期间的强制执行约束**，当前未进入适用阶段。

**特别注意：**

- `G2 PASS` **不代表**模型调用已经成功。
- **G3** 必须审查**实际获取的**模型代码（当前资产不存在，故 G3 亦无对象可审）。
- **G4** 必须由负责人在 G3 审查后**单独**授权。
- **G5** 必须在其前置条件满足且**单独获批**后，才可验证真实文本推理。
- **G6** 必须**单独获批**，并在文本路径通过后验证真实视觉输入。
- **G5/G6 必须满足 G7**：Host 零调用、不启动 Runtime、不执行泊车动作。

---

## 14. 最终裁决与后续建议

### 14.1 最终输出

- **G1：`BLOCKED`** —— 官方来源 `huggingface.co` 本机不可达（TCP 从未建立，DNS A 记录指向
  `31.13.96.192`），未下载、未切换镜像。
- **G2：`PASS`** —— 依赖已在隔离环境 `vln-zdtaichu` 安装（step1/2/3 退出码均 0）并通过导入检查
  （12/12 OK，`torch 2.10.0+cu129`、`transformers 5.3.0`、CUDA 可见 2×RTX 4090）。
- **报告路径：** `docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md`
- **证据目录：** `/tmp/vln-02b-g1g2/`（dryrun/install×3/import-check/freeze-after/freeze-before-RECONSTRUCTED）
- **关键直接证据：** 官方连通性探测（§3）、`dryrun-torch.txt`、三次 `install-*.log`（退出码 0）、
  `import-check.txt`、`pip-freeze-after.txt`。
- **未解决的阻断项：** 仅 **G1 来源不可达**（§5）。
- **工作区保护结果：** HEAD/分支未变；`git status --short` 62 → 63（**仅新增本报告**）；
  8 个已跟踪修改未触碰；无 Git 写操作；未触碰 `Agent-Kernel/`；无上游推送。

### 14.2 对 VLN-AVP 后续真实模型接入的影响

- 真实模型调用所需的**隔离运行环境已就绪**（G2），可支撑后续 G5 的“文本单轮离线推理”。
- 但**资产缺失**（G1 BLOCKED）意味着：**当前无法**加载模型、无法进入 G3 审查、更无法进行
  G5/G6 推理。**L4 仍不可达。**
- `G1/G2 PASS`（或任一）**均不**代表模型调用成功；距 `Human Instruction + Visual Observation →
  ZDTaichu5.0-9B → Strict Parsing → AgentIntent → Agent-Kernel → parking.move Stub → Feedback`
  全链路验证，仍需 **G1 → G3 → G4 → G5（→ G6）** 依次完成。

### 14.3 需要负责人再次决定的事项

1. **G1 资产来源与哈希基准**：请从 §5.3 的 A/B/C/D 中指定其一，或提供其他可行官方通道。
2. 是否同步批准**在 G1 完成后**启动 **G3**（对实际获取的 8 个自定义代码文件做静态审查）。
3. 确认 **G4/G5/G6 仍保持 `NOT_AUTHORIZED`**，直至各自前置条件满足。

> **本任务到此停止，不启动 G3/G4/G5/G6。**

---

## 15. 结束时工作区保护核验

| 检查 | 结果 |
|---|---|
| 除本报告外是否有仓库变更 | **无** |
| 是否修改/删除既有已跟踪或未跟踪文件 | **无** |
| 是否覆盖同名文件 | **否**（新建前已确认不存在） |
| 是否修改基础环境/其他项目环境 | **否**（base 与其他 env 已复核未变） |
| 是否创建目标模型目录 | **否**（G1 BLOCKED） |
| 是否下载模型 | **否** |
| 是否执行模型自定义代码/加载模型/推理/Host/Capability | **否** |
| 是否 Git 写操作 | **否** |
| 是否向上游推送 | **否** |
| 安装写入位置 | 仅 `anaconda3/envs/vln-zdtaichu` 与 `~/.cache/pip`（均在仓库外） |

---

*报告结束。所有关键结论均标注证据等级；未执行的操作均明确声明为未执行；未验证项均标
`NOT_VERIFIED`，未包装为成功。*
