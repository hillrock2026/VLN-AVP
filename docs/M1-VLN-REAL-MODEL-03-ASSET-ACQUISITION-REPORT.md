# M1-VLN-REAL-MODEL-03 — 受控模型资产获取与本地哈希校验报告

**任务编号：** `M1-VLN-REAL-MODEL-03`
**报告路径：** `docs/M1-VLN-REAL-MODEL-03-ASSET-ACQUISITION-REPORT.md`（写入前已确认不存在）
**执行时间窗口：** 2026-10-16 10:20 – 11:45 (+08:00) / 02:20 – 03:45 UTC
**资产目录：** `/home/gaosong/models/ZDTaichu5.0-9B/`（**仓库之外**）
**证据目录（仓库外）：** `/tmp/vln-03-asset/`

## 最终裁定

| 项 | 结果 |
|---|---|
| 准入检查 | **PASS**（既有策略允许经负责人显式授权的 B+C 来源） |
| 六文件下载 | **COMPLETE**（6/6 落盘） |
| 六文件完整性校验 | **6/6 `PASS`**（大小 + 完整 SHA-256 逐字一致） |
| 资产整体状态 | **`ASSET_CHECKSUMS_VERIFIED`** |

---

## 1. 负责人授权摘要

| 编号 | 事项 | 授权状态 | 本任务执行 |
|---|---|---|---|
| 来源方案 | **B+C**（B = ModelScope；C = HF 镜像 `hf-mirror.com`） | **APPROVED** | 采用 |
| G1 受控下载 + 哈希校验 | — | **APPROVED** | 已执行 |
| 修改信任策略 | `official_first` / `require_verified` / `isolated` | **NOT_AUTHORIZED** | **未修改** |
| 模型加载 / 真实推理 | — | **NOT_AUTHORIZED** | 未执行 |
| Host / Runtime / Capability 执行 | — | **NOT_AUTHORIZED** | 未执行 |
| G3 / G4 / G5 / G6 | — | **NOT_AUTHORIZED** | 未进入 |

---

## 2. 现有策略的准入检查结论

### 2.1 策略定义的出处与文本

`official_first` / `require_verified` / `isolated` 三条策略**未**写在独立的 `docs/decisions/` 文件中
（该目录仅有 `M1-03B0_AGENT_INTENT_V1_DECISIONS.md` 与 `M1-04B0_PARKING_MOVE_STUB_DECISIONS.md`）。
其定义出现在 02A/02B/02C 系列报告与任务书之中。关键表述：

| 策略 | 出处 | 关键表述 |
|---|---|---|
| `official_first` | 02C 报告 §7 选项 C | “违反 `official_first` 的字面要求（**需负责人显式将其列为受信来源**）” |
| `official_first` | 02C 报告 §3.1 | “在 `official_first` 策略下，**不能由本任务自行**改用其他来源” |
| `require_verified` | 02C 报告 §7 选项 B ② | “采用**逐文件 SHA-256 作为预期哈希基准**（`require_verified` 的预期值来源）” |
| `isolated` | G2（02B） | 依赖仅安装于 `vln-zdtaichu`，不改 base — **与本次下载无关** |

### 2.2 准入判定

**结论：准入 `PASS`。**

- 既有策略对第三方来源的约束是“**不得自行（擅自）改用**”，即**需负责人显式授权**；
  策略本身**未禁止**经负责人显式批准的第三方来源。
- 本任务书记载负责人已作出决定：**来源方案 B+C**，并授权“在既有约束允许的范围内，开展受控下载与哈希校验”。
  → 该显式授权满足 `official_first` 的解锁条件（“需负责人显式将其列为受信来源”）。
- `require_verified` 的“可信预期值”本任务采用 **02C 原始证据中逐文件 SHA-256**（见 §4.1），
  且该值在两源（HF 镜像 LFS oid / ModelScope Sha256）**完全一致**。
- 因此**无需修改任何策略**，也**未修改**。

> 若负责人未作此显式批准，则 G1 将保持 02C 的 `BLOCKED`，本次不得下载 —— 本报告不适用
> `DOWNLOAD_NOT_STARTED_POLICY_BLOCKED`。

### 2.3 环境与工具检查 `DIRECTLY_VERIFIED`

| 项 | 结果 |
|---|---|
| 模型目录 `/home/gaosong/models` | **不存在**（首次创建） |
| `/home` 可用空间 | 1.2 T（远大于 19.6 GB） |
| 本地模型缓存 | `~/.cache/huggingface`、`~/.cache/modelscope` **均不存在** |
| 下载工具 | `curl`（`anaconda3/bin/curl`）、`wget`（`/usr/bin/wget`）、`huggingface-cli`、`hf`；`aria2c`/`rclone` 不存在 |
| 本任务实际使用 | **`curl`**（内置的系统工具，**未安装任何新依赖**） |

---

## 3. 下载来源、固定版本和文件清单

### 3.1 来源选择与理由

| 角色 | 来源 | 固定版本标识 | 理由 |
|---|---|---|---|
| **实际下载来源（字节）** | **ModelScope**（`modelscope.cn`） | 逐文件提交 **`264729807a9633c84906a40b30570752603801e3`** | ① 该提交为 6 个目标文件在 ModelScope 上的共同 `Revision`（02C 证据）；② 发布方自有渠道（`CreatedBy=TaichuAI`）；③ 实测速度约 **4.4–5.6 MB/s** |
| **元数据交叉核验来源** | **HF 镜像 `hf-mirror.com`** | 固定 revision **`bc125a9819a421755f4dcebe498eb81c139b65a3`** | 提供 6 文件的 `lfs.oid`（SHA-256）用于与 ModelScope 声明的 `Sha256` 交叉比对 |

**未下载两套权重**（依任务书 §6 Step B.2）：仅从 ModelScope 取字节，`hf-mirror` 仅作元数据交叉核验。

**速度实测（本任务现场）：** 同样 100 MB 范围请求 —— `hf-mirror` **1.59 MB/s**（19.6 GB 约需 3.4 h）、
ModelScope **5.50 MB/s**（约需 1 h）。据此选择 ModelScope 为字节来源，属**效率驱动的来源内选择**，
不改变 B+C 授权范围。

**下载 URL 形式（固定逐文件 revision，未使用可变 `master`）：**
```
https://modelscope.cn/api/v1/models/TaichuAI/ZDTaichu5.0-9B/repo?Revision=264729807a9633c84906a40b30570752603801e3&FilePath=<文件名>
```
该端点 302 跳转至 `cdn-lfs-cn-1.modelscope.cn`，且 LFS 路径内嵌该文件的 SHA-256
（例：`/prod/lfs-objects/87/a7/830d63…/tokenizer.json`），与 §4.1 预期值一致。

**关于 hf-mirror 的旁证（`THIRD_PARTY_SOURCE_VERIFIED`，`head-probe.log`）：**
`hf-mirror.com/…/resolve/bc125a98…/<file>` 返回 `302` → 官方 `cas-bridge.xethub.hf.co`，
其响应头 `x-linked-etag` 即 HF 声明的 SHA-256（例：`"b24abf34…a8dbcd"`、`"87a7830d…db72de4"`），
`x-linked-size` 与预期大小一致。**该旁证仅用于交叉核验，未用于取字节。**

### 3.2 六文件清单（下载范围）

本任务**仅**下载以下 6 个文件；**未**下载 `config.json`、8 个自定义 `.py`、`chat_template.jinja`
或其他任何文件（依任务书“不擅自扩大下载清单”）。

| # | 文件 | 预期大小 (B) |
|---|---|---|
| 1 | `model-1-of-5.safetensors` | 4,268,658,872 |
| 2 | `model-2-of-5.safetensors` | 4,265,727,128 |
| 3 | `model-3-of-5.safetensors` | 4,215,379,968 |
| 4 | `model-4-of-5.safetensors` | 3,123,658,752 |
| 5 | `model-5-of-5.safetensors` | 3,715,076,700 |
| 6 | `tokenizer.json` | 19,989,343 |
| | **合计** | **19,608,490,763** |

### 3.3 预期哈希基准的复核与差异记录

**基准来源：** `/tmp/vln-02c-source-trust/hfm-tree.json`（HF 镜像，固定 revision 下的 `lfs.oid`）
与 `/tmp/vln-02c-source-trust/ms-files.json`（ModelScope，逐文件 `Sha256`）。本任务**从原始证据
重新读取并逐字核验**了全部 6 个完整 SHA-256 与大小；两源**逐项完全相同**。

**⚠️ 差异声明（依任务书 §5 要求）：**

> 任务书 §5 记载“五个权重分片的预期总大小为 **19,568,501,420 B**”。
> 本次从 02C **原始证据**复核得到的实际合计为 **19,588,501,420 B**，二者**相差 20,000,000 B**。
> **以原始证据为准**（两源元数据一致，且与全部 5 个分片的逐项大小之和精确吻合）。
> 任务书的该数字疑为笔误，**本报告不采用**，并在此显式记录差异。

---

## 4. 六文件预期 / 实际大小、预期 / 实际 SHA-256 与校验结果

### 4.1 预期值（来自 02C 原始证据，两源一致）

| 文件 | 预期 SHA-256 |
|---|---|
| `model-1-of-5.safetensors` | `b24abf3449d27be6ef4fa946645fce51367c88b416d52f6e7cffb6b960a8dbcd` |
| `model-2-of-5.safetensors` | `e4bdaef762f9bb5390bdb048335224540ccfd98e54d99e8642617083e369aa51` |
| `model-3-of-5.safetensors` | `492fa6e31164aef91b421f30427a6265b8e54b2b4872673c0663773a63ea4c90` |
| `model-4-of-5.safetensors` | `173356de7e662da8de2193bb5d7bc46f05e33c41d8a0c53131b5595b7785708b` |
| `model-5-of-5.safetensors` | `2dc98857aceb6617a438370292f7bb3572ef61967b31b2cd19096370e60fe16f` |
| `tokenizer.json` | `87a7830d63fcf43bf241c3c5242e96e62dd3fdc29224ca26fed8ea333db72de4` |

### 4.2 校验结果表（`DIRECTLY_VERIFIED`；原始证据 `/tmp/vln-03-asset/verification.txt`）

| 文件 | 预期大小 | 实际大小 | 大小一致 | 预期 SHA-256 | 实际 SHA-256 | 哈希一致 | 判定 |
|---|---|---|---|---|---|---|---|
| `model-1-of-5.safetensors` | 4,268,658,872 | 4,268,658,872 | ✅ | `b24abf34…a8dbcd` | `b24abf34…a8dbcd` | ✅ 逐字 | **`PASS`** |
| `model-2-of-5.safetensors` | 4,265,727,128 | 4,265,727,128 | ✅ | `e4bdaef7…69aa51` | `e4bdaef7…69aa51` | ✅ 逐字 | **`PASS`** |
| `model-3-of-5.safetensors` | 4,215,379,968 | 4,215,379,968 | ✅ | `492fa6e3…3ea4c90` | `492fa6e3…3ea4c90` | ✅ 逐字 | **`PASS`** |
| `model-4-of-5.safetensors` | 3,123,658,752 | 3,123,658,752 | ✅ | `173356de…7785708b` | `173356de…7785708b` | ✅ 逐字 | **`PASS`** |
| `model-5-of-5.safetensors` | 3,715,076,700 | 3,715,076,700 | ✅ | `2dc98857…e60fe16f` | `2dc98857…e60fe16f` | ✅ 逐字 | **`PASS`** |
| `tokenizer.json` | 19,989,343 | 19,989,343 | ✅ | `87a7830d…db72de4` | `87a7830d…db72de4` | ✅ 逐字 | **`PASS`** |

> 完整 64 位十六进制预期与实际值均见 `/tmp/vln-03-asset/verification.txt` 与
> `/tmp/vln-03-asset/sha256sum-local.txt`；本表为便于阅读做了中段省略，**比较基于全值**。

### 4.3 截断 / 错误页 / 损坏检查

| 检查 | 结果 |
|---|---|
| 大小是否与预期**精确相等**（非近似） | ✅ 6/6 精确相等 → 无截断 |
| safetensors 结构头 | 每个分片以 8 字节小端头长度前缀开头，随后为 JSON 头 `{"…` （如 model-1 `0x3026`=`12336` → `{"langua…`；model-5 `0xc638`=`50744` → `{"vision…`）→ **非 HTML/错误页** |
| `tokenizer.json` 结构 | 以 `{\n  "version": "…` 开头 → 合法 JSON |
| 是否存在残留部分文件（`.tmp`/`.part`/`.incomplete`） | ✅ 无（资产目录仅 6 个目标文件） |
| 5 分片大小合计 | **19,588,501,420 B**（与 02C 证据一致） |

### 4.4 瞬态错误记录

下载过程中出现过**一次** `curl: (92) HTTP/2 stream 1 was not closed cleanly: INTERNAL_ERROR`。
下载脚本已配置 `--retry 5 --retry-delay 5 --retry-all-errors -C -`（断点续传），
受影响文件的**最终大小与 SHA-256 均通过校验**，故该瞬态错误**未影响完整性**。
原始记录见 `/tmp/vln-03-asset/download.log`。

---

## 5. 下载失败、未完成及剩余风险

| 项 | 状态 |
|---|---|
| 下载失败 | **无**（6/6 完成，`curl` 退出码 0，HTTP 200） |
| 未完成 | **无**（无 `INCOMPLETE`/`NOT_STARTED`） |
| 未下载的文件 | `config.json`、`generation_config.json`、`preprocessor_config.json`、`processor_config.json`、`tokenizer_config.json`、`model.safetensors.index.json`、`chat_template.jinja`、8 个自定义 `.py`、`LICENSE`/`NOTICE`/`README.md` 等 —— **本任务范围外**，后续加载阶段按需另行处理 |

**剩余风险（如实登记）：**

| # | 风险 | 说明 |
|---|---|---|
| R-1 | 预期哈希基准来自**第三方元数据** | 两源（ModelScope / HF 镜像）声明一致，但 02C GLM-5.3 复审 MINOR-1 指出：**两平台是否完全独立运营为 `INFERRED`**，哈希可能同源于发布方。本任务**未**将其表述为“来源已获官方认证”，仅表示“实际文件与已批准的预期摘要相符”。 |
| R-2 | `chat_template.jinja` 版本差异未处理 | 两源该文件不同（HF 7,756 B / ModelScope 7,757 B）。**本次未下载、未选择、未统一**该文件（依任务书 §7 禁止擅自处理）。后续加载阶段必须显式决策。 |
| R-3 | 下载来源为 ModelScope，非官方 HF | 属负责人已批准的 B+C 范围；`official_first` 的“官方不可达”根因仍为 `INFERRED`（02C 结论），未因本次下载改变。 |
| R-4 | 模型可用性未验证 | 本次**未**加载模型、未推理；`ASSET_CHECKSUMS_VERIFIED` **不等于**模型可加载或推理环境已就绪。 |

---

## 6. 模型资产目录与总体状态

| 项 | 值 |
|---|---|
| 资产目录 | `/home/gaosong/models/ZDTaichu5.0-9B/`（**仓库之外**，符合任务书 §3） |
| 文件数 | 6 |
| 目录占用 | 19 G（`du -sh`） |
| 5 分片合计 | 19,588,501,420 B |
| 全部文件合计 | 19,608,490,763 B |
| 下载耗时 | 约 69 分钟（10:28 → 11:37） |
| 总体状态 | **`ASSET_CHECKSUMS_VERIFIED`** |

**状态含义（严格界定）：** 该状态**仅**表示这 6 个实际文件与**已批准的预期摘要**逐字相符。
它**不**表示：模型已成功加载、来源已获得官方真实性认证、两个平台的运营主体相互独立、
或推理环境已准备完成。

---

## 7. Git 工作区开始与结束状态

| 项 | 开始（10:20） | 结束（11:45） | 变化 |
|---|---|---|---|
| 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP` | 同 | 无 |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` | 同 | **无** |
| `git status --short` 总数 | 66（8 `M` + 58 `??`） | 66（8 `M` + 58 `??`）→ 本报告写入后 **67** | +1（仅本报告） |
| 已跟踪修改 | 8 | 8 | **无** |
| 暂存区 / stash | 空 / 空 | 空 / 空 | 无 |
| 仓库内本任务窗口（10:20 后）被修改的文件 | — | **仅本报告** | `find -newermt` 结果为空（写入报告前） |
| `Agent-Kernel/` | 未触碰 | 未触碰 | 无 |
| 模型权重是否进入 Git | — | **否**（资产在仓库之外的 `/home/gaosong/models/`） | — |

**说明：** 下载与校验产物全部落在**仓库外**（资产目录 + `/tmp/vln-03-asset/` 证据目录），
故 Git 工作区**零变更**（除本报告）。

---

## 8. 明确声明

**必须明确回答：**

| 问题 | 回答 |
|---|---|
| 是否安装/升级/卸载任何依赖（Python 包、驱动、CUDA、推理框架）？ | **否**（仅使用系统既有 `curl`；`vln-zdtaichu` 未被触碰） |
| 是否加载模型？ | **否** |
| 是否执行推理（文本或视觉）？ | **否** |
| 是否启用 `trust_remote_code` 或执行模型自定义代码？ | **否** |
| 是否启动 Host / Runtime / Capability？ | **否** |
| 是否调用 `parking.move` 或任何泊车动作？ | **否** |
| 是否修改 `official_first` / `require_verified` / `isolated` 策略？ | **否** |
| 是否修改 VLN-AVP 生产代码 / 测试 / 配置？ | **否**（唯一写入为本报告） |
| 是否擅自处理 `chat_template.jinja` 版本差异？ | **否**（该文件本次未下载、未选择、未统一） |
| 是否以下载成功代替 SHA-256 校验？ | **否**（6/6 逐文件完成完整 SHA-256 比对） |
| 是否把跨源元数据哈希一致表述为“来源已完全可信”？ | **否**（§5 R-1 明确标为 `INFERRED` 风险） |
| 是否执行 Git 写操作 / 推送？ | **否** |
| 是否自动开始 M1-VLN-REAL-MODEL-04 或 G3/G4/G5/G6？ | **否** |

---

## 9. 后续最小建议（**不自动执行**）

1. **提交本报告供 GLM-5.3 独立复审**（资产清单、逐文件哈希、来源绑定的可复核性）。
2. 复审通过后，**另行申请**后续所需文件（`config.json`、`model.safetensors.index.json`、
   `preprocessor_config.json`、`processing.py` 等）——本任务**未**下载它们，且这些文件的
   跨源哈希一致性**弱于**权重（02C 显示非 LFS 文件仅有单侧 SHA-256）。
3. `chat_template.jinja` 的版本差异（R-2）必须在加载前由负责人**显式决策**。
4. **G3**（对实际获取的自定义代码做静态审查）需**单独授权**；当前资产中**尚无自定义代码文件**。
5. **G4/G5/G6** 仍未授权；未来 G5/G6 必须遵守 **G7**（Host 零调用、不启动 Runtime、不执行泊车动作）。
6. 真实单轮推理优先使用**外置实验脚本**（`PYTHONPATH=src`），避免先改生产代码。

**本任务到此停止，不启动下一阶段。**

---

## 10. 证据文件清单（本次新增）

仓库外 `/tmp/vln-03-asset/`（**未覆盖任何既有文件**）：

| 文件 | 用途 | 等级 |
|---|---|---|
| `head-probe.log` | 下载端点 HEAD 探测（含 `x-linked-etag`/`x-linked-size`/302 目标） | `DIRECTLY_VERIFIED` |
| `download.sh` | 实际使用的下载脚本（固定逐文件 revision、`-C -` 断点续传、重试策略） | `DIRECTLY_VERIFIED` |
| `download.log` | 6 文件的 `curl` 结果行（http 码、字节数、速度、耗时）+ 1 次瞬态错误 | `DIRECTLY_VERIFIED` |
| `download-driver.log` | 逐文件 START/END 与最终 `ALL DONE` 时间戳 | `DIRECTLY_VERIFIED` |
| `verification.txt` | 6 文件预期/实际大小与完整 SHA-256 比对（`VERBATIM_EQUAL`） | `DIRECTLY_VERIFIED` |
| `verify.sh` | 校验脚本 | `DIRECTLY_VERIFIED` |
| `sha256sum-local.txt` | 资产目录 `sha256sum *` 原始输出 | `DIRECTLY_VERIFIED` |

资产目录本身（`/home/gaosong/models/ZDTaichu5.0-9B/`）含 6 个文件，见 §6。

---

## 11. 报告结束

- 六文件全部落盘、大小精确、SHA-256 逐字一致 → **`ASSET_CHECKSUMS_VERIFIED`**。
- 未修改任何策略；未安装依赖；未加载模型；未推理；未启动 Host/Runtime/Capability；
  未执行 Git 写操作；模型权重未进入 Git。
- 立即停止，等待负责人决定是否启动真实模型加载与推理冒烟测试。

---

*报告结束。所有关键结论均基于本任务实际执行并向仓库外落盘的证据；未验证项与残余风险均如实标注。*
