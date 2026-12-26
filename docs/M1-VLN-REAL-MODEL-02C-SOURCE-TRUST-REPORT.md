# M1-VLN-REAL-MODEL-02C — 模型资产来源可信性调查与负责人决策准备

**任务编号：** `M1-VLN-REAL-MODEL-02C`
**报告路径：** `docs/M1-VLN-REAL-MODEL-02C-SOURCE-TRUST-REPORT.md`（写入前已确认不存在）
**调查时间窗口：** 2026-10-16 09:50 – 09:56 (+08:00) / 01:50 – 01:56 UTC
**证据目录（仓库外）：** `/tmp/vln-02c-source-trust/`

## 最终裁定

| 项 | 裁定 |
|---|---|
| `SOURCE_INVESTIGATION_STATUS` | **`PARTIAL`** |
| `G1_STATUS` | **`BLOCKED`** |
| `TRUSTED_ASSET_INTEGRITY_BASELINE` | **`AVAILABLE`**（**限权重分片 + `tokenizer.json`**；非 LFS 文件的跨源哈希 `NOT_VERIFIED`） |
| `OWNER_DECISION_REQUIRED` | **`YES`** |
| `DOWNLOAD_AUTHORIZED_BY_THIS_TASK` | **`NO`** |
| `G3_G4_G5_G6_AUTHORIZED_BY_THIS_TASK` | **`NO`** |

**一句话结论：** 官方来源 `huggingface.co` 在本机仍不可达（已落盘完整日志）；两个可访问的候选来源
（`hf-mirror.com`、`modelscope.cn`）均提供**可用元数据**，且二者对 **5 个权重分片与
`tokenizer.json` 声明的 SHA-256 完全一致**（交叉印证）；但 **ModelScope 的 `master` 与 HF 固定
revision 并不整体一致**（`chat_template.jinja` 等在模型上传后另有提交），因此**调查标记 `PARTIAL`、
G1 保持 `BLOCKED`**，需负责人就来源与信任基准作出决定。

**证据等级：** `DIRECTLY_VERIFIED` / `OFFICIAL_SOURCE_VERIFIED` / `THIRD_PARTY_SOURCE_VERIFIED` /
`EXECUTION_REPORT_ONLY` / `INFERRED` / `NOT_VERIFIED` / `CONTRADICTED`。

---

## 1. 执行摘要

- **本次调查是否完成：** 已完成规定的调查范围（官方来源、ModelScope、HF 镜像三类，§五 5.1–5.3），
  全部六个问题（任务书 §二）均已作答。因**未能在替代来源上建立与固定 revision 的整体对应关系**
  （见 §4、§5），整体状态定为 **`PARTIAL`**（依任务书 §九 末段规则）。
- **G1 是否仍为 `BLOCKED`：** **是。** 官方来源不可达 + 未获授权采用替代来源 + 未取得与固定
  revision 整体对应的可信基准 → G1 执行仍阻断。
- **是否发现可供负责人进一步评估的候选来源：** **是**，两个：
  ① `hf-mirror.com`（HF Hub API 中继，可用 `/revision/<sha>` 直取固定 revision 元数据）；
  ② `modelscope.cn`（发布方 `TaichuAI` 同名仓库，提供**逐文件 SHA-256**）。
- **是否找到可信的模型资产完整性验证基准：** **部分找到。** 权重分片与 `tokenizer.json` 的
  逐文件 SHA-256 在两个独立平台**完全一致** → 对这 6 个文件构成可用基准；其余非 LFS 文件
  仅有 ModelScope 单侧 SHA-256，**跨源一致性 `NOT_VERIFIED`**。
- **本次是否发生下载 / 安装 / 模型加载 / 推理 / Host 调用：** **全部为否**（仅只读 GET 元数据）。

---

## 2. 执行边界和环境基线

### 2.1 工作区与 Git 基线 `DIRECTLY_VERIFIED`

| 项 | 开始（09:50） | 结束（09:56） |
|---|---|---|
| 工作区路径 | `/home/gaosong/Agentic_Program/VLN-AVP` | 同 |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` | **未变** |
| `git status --short` 条目 | **64**（8 `M` + 56 `??`） | **65**（+本报告） |
| 暂存区 / stash | 空 / 空 | 空 / 空 |
| 目标报告文件 | 不存在 | 新建（未覆盖） |
| `/home/gaosong/models` | 不存在 | **仍不存在** |
| `~/.cache/huggingface`、`~/.cache/modelscope` | 不存在 | **仍不存在** |

**状态链：** 62（02B 开始）→ 63（02B EXEC_REPORT）→ 64（02B REVIEW_GLM53，09:41）→ 本任务开始 64。
与既有报告链条自洽。

### 2.2 已读取的历史报告与证据 `EXECUTION_REPORT_ONLY`（本次复核了文件存在性）

| 文件 | 状态 |
|---|---|
| `docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md` | 存在（26,798 B，09:29） |
| `docs/M1-VLN-REAL-MODEL-02B-G1G2-REVIEW_GLM53.md` | 存在（17,595 B，09:41）；裁决 G1 `ACCEPTED`、G2 `ACCEPTED_WITH_NOTES`；BLOCKER 0 / MAJOR 0 / MINOR 2 / NOTE 4 |
| `/tmp/vln-02b-g1g2/` | 存在，7 个文件（mtime 09:17–09:28），与 02B 报告一致 |

**对 02B MINOR-1 的直接回应：** 该 MINOR 指出“G1 连通性探测无落盘日志”。本任务已将**全部网络探测
逐条落盘**至 `/tmp/vln-02c-source-trust/`（含 ISO 时间戳、URL、HTTP 状态、关键响应头、curl 退出码），
见 §9。

### 2.3 本次网络访问范围 `DIRECTLY_VERIFIED`

- 方式：仅 **只读 `GET`**（`curl`），无并发、无高频重试、无镜像枚举、无凭据、无 Cookie。
- 未改动 **DNS / 代理 / 路由 / 证书** 配置（仅在 `curl -4` 层强制 IPv4，未修改系统解析）。
- **未调用任何下载权重的接口**（未请求 `resolve/`、未请求 `*.safetensors` body、未使用
  `hf download`/`snapshot_download`/`from_pretrained`）。
- 目标 URL 仅限：`huggingface.co`、`hf.co`、`cdn-lfs.huggingface.co`、`hf-mirror.com`、
  `modelscope.cn` 的**公开元数据端点**。
- 全程未登录、未访问私有仓库、未读取任何令牌。

### 2.4 本次未执行的操作（依任务书 §七）

未下载任何模型权重/分片/压缩包/资产；未安装/升级/降级/卸载依赖；未激活并改变隔离环境；
未执行模型仓库 Python/安装脚本/自定义代码；未启用 `trust_remote_code`；未加载权重或推理；
未启动 Host/Runtime/Capability；未调用 `parking.move`；未修改生产代码/测试/后端/依赖配置；
未修改信任策略；未执行 Git 写操作；未推送；未触碰 Agent-Kernel；未启动 G3/G4/G5/G6。

---

## 3. 官方来源调查结果

| 检查项 | 结果 | 证据 | 证据等级 | 未解决问题 |
|---|---|---|---|---|
| 官方模型标识对应 `TaichuAI/ZDTaichu5.0-9B` | **无法从官方端点直接确认**（不可达）；代码常量固定为 `TaichuAI/ZDTaichu5.0-9B` | `src/vln/vlm/zdtaichu_backend.py:60` | 常量 `DIRECTLY_VERIFIED`；远端 `NOT_VERIFIED` | 官方通道不可达 |
| 固定 revision 可达性 | **无法确认**（官方端点超时） | `official-probe.log` | `DIRECTLY_VERIFIED`（超时事实） | 同上 |
| API `…/api/models/TaichuAI/ZDTaichu5.0-9B` | **`http_code=000`，TCP 未建立** | `official-probe.log`：`connect=0.000000`、`num_connects=0`、`curl_exit=28` | `DIRECTLY_VERIFIED` | — |
| API `…/revision/bc125a98…` | 同上，`000` | 同上 | `DIRECTLY_VERIFIED` | — |
| 根站点 `https://huggingface.co` | 同上，`000` | 同上 | `DIRECTLY_VERIFIED` | — |
| `cdn-lfs.huggingface.co` | 同上，`000` | 同上 | `DIRECTLY_VERIFIED` | — |
| 官方短域 `hf.co` | **可达但仅 307 重定向到 `huggingface.co`**，跟随即超时 | `hfco-probe.log`：`Location: https://huggingface.co/…` | `DIRECTLY_VERIFIED` | 非可用官方通道 |
| DNS A 记录 | **两次会话取值不同**：02B 为 `31.13.96.192`；本次为 `104.244.43.228` | `official-probe.log`；02B 报告 §3 | `DIRECTLY_VERIFIED`（观察值） | 取值不稳定 → 根因 `INFERRED` |
| DNS AAAA 记录 | `2a03:2880:f134:183:face:b00c:0:25de` | 同上 | `DIRECTLY_VERIFIED` | — |
| 代理环境变量 | **未设置**（无 `HTTP_PROXY`/`HTTPS_PROXY`） | §2.3 | `DIRECTLY_VERIFIED` | — |
| 官方是否提供可信哈希/签名/校验清单 | **无法取得**（官方不可达） | — | `NOT_VERIFIED` | 需官方通道或授权来源 |
| 官方模型说明能否确认隔离环境依赖版本 | **无法取得**（不可达） | — | `NOT_VERIFIED` | 见 §6 依赖兼容未验证项 |

**关于根因（严格遵守 02B 复审 MINOR/NOTE 的限定）：**
`huggingface.co` 的 A 记录在两次会话中分别解析到 `31.13.96.192` 与 `104.244.43.228`，
且强制 IPv4/IPv6 均**无法建立 TCP 连接**。可确证的仅是**“官方通道在该时间窗口不可用”**。
“DNS 污染 / 网络层阻断”属 **`INFERRED`**，本次**不**将其表述为已查明确认。
本机防火墙、路由策略等替代解释**未被排除**。

### 3.1 官方来源小节

**结论：官方来源不可达（`DIRECTLY_VERIFIED`），官方元数据与官方哈希基准均无法取得
（`NOT_VERIFIED`）。** 在 `official_first` 策略下，不能由本任务自行改用其他来源。

---

## 4. 候选替代来源调查结果

### 4.1 候选 A：`hf-mirror.com`（Hugging Face Hub API 中继）

| 项 | 结果 | 证据 | 等级 |
|---|---|---|---|
| 可达性 | HTTP `200`（首页与 API） | `hfmirror-probe.log`、`hfm-root.hdr` | `DIRECTLY_VERIFIED` |
| 服务性质 | 自述为“**加速访问 Hugging Face 的门户…公益项目…镜像服务**” | `hfm-root.html` `<meta name="description">`；`<title>HF-Mirror</title>` | `DIRECTLY_VERIFIED`（自述） |
| 上游关系证据 | 响应头含 `x-powered-by: huggingface-moon`、`via: … cloudfront.net`、`via: 2.0 Caddy` —— 与官方 HF 服务同源特征 | `hfm-models.hdr` | `DIRECTLY_VERIFIED`（技术旁证） |
| 仓库身份 | `GET /api/models/TaichuAI/ZDTaichu5.0-9B` → `id=TaichuAI/ZDTaichu5.0-9B`、`author=TaichuAI`、`gated=false`、`private=false`、`pipeline_tag=image-text-to-text`、tags 含 `custom_code` | `hfm-models.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| **固定 revision 对应** | `GET /api/models/…/revision/bc125a98…` → `200`；`sha=bc125a9819a421755f4dcebe498eb81c139b65a3`（**与固定 revision 逐字一致**）；`lastModified=2026-09-20T08:25:39Z` | `hfm-rev.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 文件清单 | `GET /api/models/…/tree/bc125a98…?recursive=true` → 42 条（39 文件 + 3 目录），见 §4.1.1 | `hfm-tree.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 权重完整性依据 | 5 个分片各带 `lfs.oid`（= SHA-256），见 §4.1.1 | `hfm-tree.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 同步机制 / 同步延迟 / 版本映射规则 | **未声明、未验证** | — | `NOT_VERIFIED` |
| 运营主体法律身份 | 首页未给出实体信息 | `hfm-root.html` | `NOT_VERIFIED` |

#### 4.1.1 `hf-mirror.com` 固定 revision 下的文件清单（摘录，`THIRD_PARTY_SOURCE_VERIFIED`）

```
model-1-of-5.safetensors   4,268,658,872  lfs.oid=b24abf3449d27be6ef4fa946645fce51367c88b416d52f6e7cffb6b960a8dbcd
model-2-of-5.safetensors   4,265,727,128  lfs.oid=e4bdaef762f9bb5390bdb048335224540ccfd98e54d99e8642617083e369aa51
model-3-of-5.safetensors   4,215,379,968  lfs.oid=492fa6e31164aef91b421f30427a6265b8e54b2b4872673c0663773a63ea4c90
model-4-of-5.safetensors   3,123,658,752  lfs.oid=173356de7e662da8de2193bb5d7bc46f05e33c41d8a0c53131b5595b7785708b
model-5-of-5.safetensors   3,715,076,700  lfs.oid=2dc98857aceb6617a438370292f7bb3572ef61967b31b2cd19096370e60fe16f
tokenizer.json                19,989,343  lfs.oid=87a7830d63fcf43bf241c3c5242e96e62dd3fdc29224ca26fed8ea333db72de4
（分片合计 19,588,501,420 B；另有 config.json / generation_config.json / preprocessor_config.json /
 processor_config.json / tokenizer_config.json / model.safetensors.index.json / chat_template.jinja /
 8 个自定义 .py / LICENSE / LICENSES/ / NOTICE / README.md / assets/ 等，共 39 个文件）
```

**注：** `lfs.oid` 是 Hub 为 LFS 载荷提供的**内容摘要（SHA-256）**，属**上游声明的预期值**，
非本地自算值。但其经**第三方中继**返回，无法从技术上排除中继篡改 → 需 §4.2 的独立平台交叉印证。

### 4.2 候选 B：`modelscope.cn`（ModelScope，发布方 `TaichuAI` 同名仓库）

| 项 | 结果 | 证据 | 等级 |
|---|---|---|---|
| 可达性 | `302`（站点）/ `200`（API） | `modelscope-probe.log` | `DIRECTLY_VERIFIED` |
| 仓库身份 | `Name=ZDTaichu5.0-9B`、`Path=TaichuAI`、**`CreatedBy=TaichuAI`**、`Architectures=["ZDTaichu5_0_ForConditionalGeneration"]`、`CreatedTime=1789410729`（2026-09-14T18:32:09Z） | `ms-info.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 与目标模型的对应证据 | 架构名一致；权重分片 SHA-256 与 HF 侧一致（见 §5）；LICENSE/NOTICE 等文件大小一致 | `ms-files.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| **固定/不可变版本标识** | 仓库 `Revision=master`（**可变分支**）；**未取得**整体 commit SHA | `ms-info.json`（`Revision: master`） | `PARTIALLY`（无不可变整体版本） |
| **逐文件不可变标识** | 每个 blob 带 `Revision`（提交 SHA）+ `Sha256` + `Size`；权重与代码同属提交 `264729807a9633c84906a40b30570752603801e3`（`Upload model (batch 1/1)`，2026-09-14T18:48:42Z） | `ms-files.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 文件清单 | 39 条（3 tree + 36 blob） | `ms-files.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 权重完整性依据 | 5 个分片各有 `Sha256`，且 `Shards with Sha256 = 5/5` | `ms-files.json` | `THIRD_PARTY_SOURCE_VERIFIED` |
| 发布者声明/迁移记录 | 未发现**显式**的“与 HF 同源”声明 | — | `NOT_VERIFIED` |
| 与 HF 固定 revision 的整体对应 | **未建立**：`chat_template.jinja` 等在模型上传后**另有提交**（见 §5.2） | `ms-files.json` | `CONTRADICTED`（整体一致假设被证据否定） |

---

## 5. 候选来源对比

### 5.1 四维对照（严格区分：可达性 / 身份 / 版本对应 / 完整性）

| 维度 | 官方来源（huggingface.co） | ModelScope | HF 镜像（hf-mirror.com） | 其他候选 |
|---|---|---|---|---|
| 来源身份可信性 | `NOT_VERIFIED`（不可达） | `THIRD_PARTY_SOURCE_VERIFIED`（`CreatedBy=TaichuAI`，与 HF 同 namespace） | `THIRD_PARTY_SOURCE_VERIFIED`（技术旁证为中继；**运营主体未知**） | 无（未发现其他有证据的候选） |
| 固定版本可验证性 | `NOT_VERIFIED` | **整体：无不可变 SHA**；**逐文件：有 `Revision`+`Sha256`** | **可**：`/revision/bc125a98…` 返回 `sha` 一致 | — |
| 与目标 revision 的对应证据 | `NOT_VERIFIED` | **权重/`tokenizer.json`：SHA-256 与 HF 一致（强）**；**文档/模板：已证实不同** | `sha == bc125a98…`（中继声明） | — |
| 文件清单可验证性 | `NOT_VERIFIED` | 可（39 条，含逐文件哈希） | 可（39 文件，LFS 文件带 oid） | — |
| 可信完整性基准 | `NOT_VERIFIED` | **AVAILABLE**（逐文件 SHA-256，含权重） | `AVAILABLE`（仅 LFS 文件的 oid） | — |
| 当前可达性证据 | `http=000`，TCP 未建立（`DIRECTLY_VERIFIED`） | `200/302`（`DIRECTLY_VERIFIED`） | `200`（`DIRECTLY_VERIFIED`） | — |
| 主要风险 | 不可用 | `master` 可变；与固定 revision **整体不等价**；需逐文件固定 | 运营主体/同步机制未知；**中继可能篡改元数据**；非官方渠道 | — |
| 证据等级 | `DIRECTLY_VERIFIED`（超时） | `THIRD_PARTY_SOURCE_VERIFIED` | `THIRD_PARTY_SOURCE_VERIFIED` | — |

### 5.2 跨源逐文件比对（`DIRECTLY_VERIFIED`，由两份元数据直接比对）

**结论一：关键资产内容一致（跨源 SHA-256 相同）**

| 文件 | HF（镜像，固定 revision）`lfs.oid` | ModelScope `Sha256` | 判定 |
|---|---|---|---|
| `model-1-of-5.safetensors` | `b24abf34…a8dbcd` | `b24abf34…a8dbcd` | **EQUAL** |
| `model-2-of-5.safetensors` | `e4bdaef7…69aa51` | `e4bdaef7…69aa51` | **EQUAL** |
| `model-3-of-5.safetensors` | `492fa6e3…3ea4c90` | `492fa6e3…3ea4c90` | **EQUAL** |
| `model-4-of-5.safetensors` | `173356de…7785708b` | `173356de…7785708b` | **EQUAL** |
| `model-5-of-5.safetensors` | `2dc98857…e60fe16f` | `2dc98857…e60fe16f` | **EQUAL** |
| `tokenizer.json` | `87a7830d…db72de4` | `87a7830d…db72de4` | **EQUAL** |
| 分片大小合计 | 19,588,501,420 B | 19,588,501,420 B | **EQUAL** |

> 两个**独立运营**的平台对 6 个文件声明了**完全相同**的 SHA-256，且与历史报告
> （`PRIOR_REPORT`：06A 记载 `19,588,501,420 B`）一致。这是本次调查**最强的完整性证据**。

**结论二：仓库整体**不**一致（差异清单）`DIRECTLY_VERIFIED`**

| 文件 | HF（固定 revision） | ModelScope（master） | 差异 |
|---|---|---|---|
| `chat_template.jinja` | 7,756 B | **7,757 B** | **不同**（MS 另有提交 `64257a5b…`，`refresh chat_template.jinja checksum metadata`，2026-09-15T10:10:37Z，**晚于**上传） |
| `README.md` | 22,696 B | 22,725 B | 不同（文档） |
| `.gitattributes` | 631 B | 604 B | 不同（平台侧） |
| `THIRD_PARTY_LICENSES.md` | 1,711 B | 1,823 B | 不同（文档） |
| `assets/logos/*` | 6 个 `.png` | 3 个 `.txt/.md` | 文件集不同 |
| 文件总数 | 39 文件 | 36 blob | 差 3 |
| 其余（8 个 `.py`、`config.json`、`generation_config.json`、`preprocessor_config.json`、`processor_config.json`、`tokenizer_config.json`、`model.safetensors.index.json`、`LICENSE`、`LICENSES/*`、`NOTICE`、`.gitignore`、`assets/*.svg`） | — | — | **大小一致**（非 LFS 文件无跨源哈希，故仅**大小**一致） |

**关键判定：**
- `chat_template.jinja` 的差异**不是噪声**：该文件直接决定**推理时的消息模板与 thinking 行为**
  （见 `PRIOR_REPORT`：06A/08A 已记录其 `enable_thinking` 分支与默认思考开启）。
  因此 **“ModelScope `master` = HF `bc125a98…`” 这一假设被证据否定（`CONTRADICTED`）**。
- 差异**集中在文档/平台元数据 + chat_template**；**权重与 tokenizer 不受影响**（SHA-256 相同）。

### 5.3 完整的五层区分（依任务书 §6.3）

| 层次 | 官方 | ModelScope | hf-mirror |
|---|---|---|---|
| ① 来源可达性 | ❌ 不可达 | ✅ 可达 | ✅ 可达 |
| ② 候选仓库身份可信性 | `NOT_VERIFIED` | `THIRD_PARTY_SOURCE_VERIFIED`（`CreatedBy=TaichuAI`） | `THIRD_PARTY_SOURCE_VERIFIED`（中继；主体未知） |
| ③ 版本与固定 revision 对应 | `NOT_VERIFIED` | **权重/tokenizer ✅；整体 ❌** | ✅（`sha` 一致） |
| ④ 文件完整性 | `NOT_VERIFIED` | ✅ 逐文件 SHA-256 | ✅ 仅 LFS oid |
| ⑤ 权重确属目标模型 | 不能单独证明 | **由 ②+③+④ 合议**（跨源哈希一致 + 发布者一致 + 架构一致） | 同左 |

> **明确否定：** 本报告**不**以“HTTP 200/302”“文件名相同”“目录结构相似”或“文件大小相同”
> 作为权重一致的证明；权重一致性只由**跨源 SHA-256 相等**支撑。
> **本报告也未将任何本地自算哈希当作可信预期值**（本次未计算任何文件哈希）。

---

## 6. 02B 既有结论的影响

| 问题 | 本次结论 |
|---|---|
| 是否有新证据足以把 G1 改为 `PASS`？ | **否。** 无资产被获取、无下载发生；替代来源**未经负责人授权**，且与固定 revision 的**整体对应关系未建立**。G1 维持 **`BLOCKED`**。 |
| G2 的隔离环境是否需要重新准备？ | **不需要。** 本次未改动任何环境（无安装/卸载/激活变更）；`vln-zdtaichu` 状态不变（`EXECUTION_REPORT_ONLY`，本次未复测）。 |
| 依赖与模型的实际兼容性仍有哪些未验证项？ | ① 依赖版本集合与模型仓库 `requirements`/`config.json` 的逐项一致性（官方不可达 → `NOT_VERIFIED`）；② `bfloat16`/`device_map="auto"`/`sdpa` 在 9B 模型上的可行性（`NOT_VERIFIED`，属 G5）；③ 单卡 bf16 显存（`NOT_VERIFIED`）；④ 模型能否产出合规纯 JSON（`NOT_VERIFIED`）。 |
| 02B 的 MINOR/NOTE 是否需要纠正？ | **MINOR-1（G1 探测无落盘日志）：本次已直接纠正**——全部探测落盘（§9）。**MINOR-2（安装前快照为重建件）：属 02B 已充分披露的历史事实，本任务不重做、不覆盖，保持原样**。**NOTE-1…4：均为表述/自述层面，本任务无需纠正，且本次已用落盘日志补强同类证据**。 |

**关于 `chat_template.jinja` 的新发现（对上游决策的影响）：**
若负责人最终批准 ModelScope，则**必须逐文件固定**，并**特别处理 `chat_template.jinja`**：
要么采用 HF 固定 revision 侧的 7,756 B 版本（需从授权来源取得），要么明确采用 ModelScope 的
7,757 B 更新版并**重新评估 thinking 行为**。**不得默认为两者等价。**

---

## 7. 负责人决策选项

> 以下为**建议**，不构成授权。本任务不改变 `official_first` / `require_verified` / `isolated` 三条策略。

### 选项 A — 继续等待/恢复官方来源
- **好处：** 完全满足 `official_first`；官方哈希基准最权威；一次性解决 revision 对应问题。
- **风险：** 时间不可控；当前无可用官方通道。
- **所需信任依据：** 官方端点可达 + 官方发布的校验依据。
- **未解决问题：** 网络不可用（根因 `INFERRED`）。
- **若批准，下一步最小动作：** 由负责人提供可达 `huggingface.co` 的网络通道（代理/VPN 等，
  **属环境外变更，需负责人安排**），随后重跑 G1。

### 选项 B — 批准 `modelscope.cn` 作为候选来源（**建议优先评估**）
- **好处：** 发布方 `TaichuAI` 同名仓库（`CreatedBy=TaichuAI`）；提供**逐文件 `Sha256`**；
  权重/tokenizer 哈希与 HF 侧**完全一致**；可达性稳定。
- **风险：** 仓库为 `master`（可变）；**与固定 revision 整体不等价**（已证实 `chat_template.jinja`
  等不同）；未发现显式的“与 HF 同源”声明；`License` 字段在仓库信息中为空（实际 license 文件存在）。
- **所需信任依据：** ① 负责人认可 ModelScope 的 `TaichuAI` 为同一发布方渠道；
  ② 采用**逐文件 SHA-256 作为预期哈希基准**（`require_verified` 的预期值来源）；
  ③ 对 `chat_template.jinja` 等差异文件作出**显式取舍**。
- **未解决问题：** 无整体不可变 commit SHA；非 LFS 文件无跨源哈希（仅单侧 SHA-256 + 大小一致）。
- **若批准，下一步最小动作：** 授权**按逐文件 `Revision`/`Sha256` 拉取**（非 `master` 全量），
  并对每个文件做本地哈希比对；差异文件单独决策。

### 选项 C — 批准 `hf-mirror.com` 作为候选来源（**建议与 B 交叉使用**）
- **好处：** 可直接按**固定 revision `bc125a98…`** 取元数据（`sha` 一致）；响应头与官方 HF 服务
  同源特征（`x-powered-by: huggingface-moon`）；LFS 文件带 oid。
- **风险：** 第三方中继，**运营主体与同步机制未公开、未验证**；理论上可篡改返回的元数据；
  违反 `official_first` 的字面要求（需负责人**显式**将其列为受信来源）。
- **所需信任依据：** 负责人接受该镜像为受信渠道；**并用 ModelScope 的 SHA-256 做独立交叉校验**
  （本次已证明二者在权重上一致）。
- **未解决问题：** 镜像的同步延迟与版本映射规则；运营主体法律身份。
- **若批准，下一步最小动作：** 以 `revision=bc125a98…` 下载权重分片，并与**两源一致的 SHA-256**
  逐一比对；任何不匹配立即停止。

### 选项 D — 选择其他经核实的来源
- **好处：** 可规避 B/C 的已知缺陷。
- **风险：** 本次**未发现**其他有可靠证据的候选来源（未做镜像枚举）。
- **所需信任依据：** 来源身份 + 固定版本 + 可信哈希基准三者齐备。
- **未解决问题：** 需负责人指定来源，届时另行调查。
- **若批准，下一步最小动作：** 指定来源后，执行与本次同等的只读可信性核查。

### 选项 E — 暂不下载，保留 G1 `BLOCKED`
- **好处：** 零风险；不影响已在 L3 验证过的链路。
- **风险：** L4 无法推进；真实模型接入停滞。
- **所需信任依据：** 不适用。
- **未解决问题：** 与 A/B/C/D 相同。
- **若批准，下一步最小动作：** 无（等待）。

**建议（`INFERRED`，仅供参考）：** 若负责人希望尽快推进，**B 与 C 交叉使用**风险最低——
用 `hf-mirror.com` 的**固定 revision** 元数据确定“取哪些文件、每个文件应是什么哈希”，
用 `modelscope.cn` 的**独立 SHA-256** 作为第二信源比对；任何一源不一致即停止。
该组合可同时缓解“中继篡改”与“可变分支”两类风险。**但这一取舍属负责人的信任决策，本任务不作授权。**

---

## 8. 最终裁定（汇总）

| 字段 | 值 | 依据 |
|---|---|---|
| `SOURCE_INVESTIGATION_STATUS` | **`PARTIAL`** | 调查范围已完成，但**未能在候选来源上建立与固定 revision 的“整体”可信对应**（`chat_template.jinja` 等已证实不同；镜像运营主体未验证）→ 依 §九 保持保守判定 |
| `G1_STATUS` | **`BLOCKED`** | 官方不可达 + 替代来源未获授权 + 无与固定 revision 整体对应的可信基准 |
| `TRUSTED_ASSET_INTEGRITY_BASELINE` | **`AVAILABLE`**（**限权重分片 + `tokenizer.json`**，跨源 SHA-256 一致）；非 LFS 文件 **`NOT_VERIFIED`** | §5.2 结论一/二 |
| `OWNER_DECISION_REQUIRED` | **`YES`** | §7 选项 A–E |
| `DOWNLOAD_AUTHORIZED_BY_THIS_TASK` | **`NO`** | 本任务仅只读 GET 元数据 |
| `G3_G4_G5_G6_AUTHORIZED_BY_THIS_TASK` | **`NO`** | 未进入、未启动 |

> `PARTIAL` 的含义：**调查已完成且证据方向明确，但尚不足以在不降低 `require_verified` 标准的前提下
> 确立一个覆盖整个固定 revision 的可信替代来源。** 这不否定已取得的强证据（权重跨源哈希一致）。

**确切证据缺口（补齐路径）：**

| # | 缺口 | 补齐方式（需授权） |
|---|---|---|
| GAP-1 | 无“官方发布方显式声明 ModelScope 与 HF 同源” | 查官方 README/NOTICE 或发布方公告（需可访问官方或授权来源） |
| GAP-2 | ModelScope 无整体不可变 commit SHA | 使用逐文件 `Revision`+`Sha256` 固定；或由负责人接受该限制 |
| GAP-3 | 非 LFS 文件无跨源哈希（仅大小一致） | 下载后本地比对单侧 SHA-256；或由负责人裁定接受 |
| GAP-4 | `chat_template.jinja` 两源不同（7,756 vs 7,757） | 明确采用哪一版；并重评 thinking 行为 |
| GAP-5 | `hf-mirror.com` 运营主体与同步机制未知 | 负责人接受或改由 ModelScope 主供 |
| GAP-6 | `vln-zdtaichu` 现有依赖与模型声明的一致性 | 需官方/授权来源的 `requirements`（`NOT_VERIFIED`） |

---

## 9. 证据文件清单（本次新增）

全部位于 `/tmp/vln-02c-source-trust/`（仓库外临时目录；**未覆盖任何既有文件**）：

| 文件 | 用途 | 等级 |
|---|---|---|
| `official-probe.log` | 官方端点探测完整日志（DNS、HTTP 码、`time_connect`、curl 退出码、时间戳） | `DIRECTLY_VERIFIED` |
| `official-api.hdr` | 官方 API 响应头（空，超时未建立连接） | `DIRECTLY_VERIFIED` |
| `hfco-probe.log` | `hf.co` 307 重定向链证据 | `DIRECTLY_VERIFIED` |
| `hfmirror-probe.log` | `hf-mirror.com` 探测日志 | `DIRECTLY_VERIFIED` |
| `hfm-models.hdr` / `hfm-models.json` | 镜像仓库信息 + 响应头（`x-powered-by` 等） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `hfm-rev.json` | 镜像固定 revision 端点响应（`sha` 一致） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `hfm-tree.json` | 镜像固定 revision 文件清单（含 `lfs.oid`） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `hfm-root.hdr` / `hfm-root.html` | 镜像首页（自述性质） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `modelscope-probe.log` | ModelScope 探测日志 | `DIRECTLY_VERIFIED` |
| `ms-info.hdr` / `ms-info.json` | ModelScope 仓库信息（`CreatedBy=TaichuAI`、`Revision=master`） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `ms-files.json` | ModelScope 文件清单（逐文件 `Size`+`Sha256`+`Revision`） | `THIRD_PARTY_SOURCE_VERIFIED` |
| `identity-probe.log` | 身份/替代官方域名探测汇总 | `DIRECTLY_VERIFIED` |
| `docs/M1-VLN-REAL-MODEL-02C-SOURCE-TRUST-REPORT.md` | 本报告（唯一仓库写入） | — |

> 本次未“重新制造”02B 的历史日志；02B 的证据缺口保持原样，仅在 §6 说明其状态。

---

## 10. 结束声明

本任务到此**立即停止**。**未下载任何模型资产、未安装或修改任何依赖、未加载权重、未执行推理、
未启动 Host/Runtime/Capability、未调用 `parking.move`、未执行任何 Git 写操作、未推送、
未触碰 Agent-Kernel 上游。** 本任务**不**自动进入 G3/G4/G5/G6，也**不**将本报告结论解释为
允许下载或推理。等待负责人就 §7 的 A–E 作出决定。

---

## 11. 结束时工作区保护核验

| 检查 | 结果 |
|---|---|
| 除本报告外是否有仓库变更 | **无**（`find -newermt 09:45` 于仓库内无命中） |
| HEAD / 分支 | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` / `main`（**未变**） |
| `git status --short` | 64 → **65**（新增仅本报告） |
| 暂存区 / stash | 空 / 空 |
| 是否覆盖既有文件 | **否** |
| 是否创建模型目录 / 缓存 | **否**（`/home/gaosong/models`、`~/.cache/huggingface`、`~/.cache/modelscope` 均不存在） |
| 是否下载权重 / 安装依赖 / 加载模型 / 推理 / Host | **否** |
| 是否 Git 写操作 / 推送 | **否** |
| 网络副作用 | 仅只读 GET；未改 DNS/代理/路由/证书 |

---

*报告结束。所有关键主张均标注证据等级；可达性、身份、版本对应与完整性四层严格区分；
未验证项均标 `NOT_VERIFIED`，未包装为成功结论。*
