# M1-VLN-REAL-MODEL-02C — GLM-5.3 独立执行后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-02C-SOURCE-TRUST-REPORT.md`（DeepSeek，来源可信性调查）
- 评审任务：`M1-VLN-REAL-MODEL-02C-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-02C-SOURCE-TRUST-REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁决

| 裁定项 | 结论 |
|---|---|
| **`SOURCE_INVESTIGATION_REPORT`** | **`ACCEPTED_WITH_NOTES`** |
| **`G1_BLOCKED_VERDICT`** | **`ACCEPTED`**（`G1=BLOCKED` 成立） |
| **`HASH_BASELINE_CLAIM`** | **`ACCEPTED_WITH_NOTES`**（六文件跨源元数据哈希全等经本评审**逐字节独立复核**成立；"平台独立性"前提未标注 `INFERRED` 为唯一实质弱点） |
| **`REVISION_CORRESPONDENCE_CLAIM`** | **`ACCEPTED`**（镜像 `sha` 逐字等于目标 revision；MS `master` 与固定 revision **整体不等价**的每一条差异主张均与原始元数据精确吻合，零偏差） |
| **`OWNER_DECISION_REQUIRED`** | **`YES`** |
| **`DOWNLOAD_AUTHORIZED`** | **`NO`**（本次与评审均未产生任何下载授权） |
| **`G3_G4_G5_G6_AUTHORIZED`** | **`NO`** |

**缺陷计数：BLOCKER 0 / MAJOR 0 / MINOR 1 / NOTE 3。**

本次评审对报告的**全部可核主张**做了独立复核（含六文件完整 64 位 SHA-256 的逐字节比对），
未发现任何与原始证据不符之处；02B 复审提出的"探测无落盘日志"（MINOR-1）在本次已彻底纠正。

---

## 2. 评审方式、实际读取材料与只读声明

**实际读取/检查：**

| 类别 | 材料 |
|---|---|
| 被评审报告 | 全文 390 行 |
| 证据目录（16/16 文件） | `/tmp/vln-02c-source-trust/` 全部文件：`official-probe.log`、`official-api.hdr`（0 B）、`hfco-probe.log`、`hfmirror-probe.log`、`modelscope-probe.log`、`identity-probe.log`、`hfm-models.hdr`、`hfm-models.json`、`hfm-rev.json`、`hfm-tree.json`、`hfm-root.hdr`、`hfm-root.html`（title/meta）、`ms-info.hdr`、`ms-info.json`、`ms-files.json` |
| 本地只读解析 | 以 Python 对两份 JSON 做纯本地解析：提取/比对完整 SHA-256、大小、类型计数、revision、提交信息、epoch 时间换算（任务书 §4.1 第 8 项明示允许；无网络、无文件写入） |
| Git/工作区 | HEAD/分支/`status --short`（65 = 8 M + 57 ??）、stash 0；`find . -newermt 09:45`；最新 `.pyc`；`Agent-Kernel/`；`~/.cache/{huggingface,modelscope}`、`/home/gaosong/models` 均不存在 |
| 历史材料（存在性+有限内容） | 02B EXEC/REVIEW（17,595 B @ 09:41，与 02C §2.2 记载一致）；06A §4/§6（哈希与体积历史值） |

**只读声明：** 本次评审**未发起任何网络请求**（含 DNS/HTTP 复探，依任务书 §4.2 绝对禁止）；
未下载、未安装、未加载模型、未执行模型代码、未启用 `trust_remote_code`、未启动
Host/Runtime/Capability、未调用 `parking.move`、未执行 Git 写操作、未修改任何既有文件
（唯一写入为本报告新建）。所有网络层结论按"证据文件在场 + 内容核对"评级，不做复探。

---

## 3. 官方来源不可达证据评审

| 核查点 | 结果 |
|---|---|
| URL/时间戳/状态/退出码/连接时间一致性 | ✅ `official-probe.log`：4 项探测（API、API+revision、根站点、cdn-lfs）均 `http_code=000`、`connect=0.000000`、`num_connects=0`（探针 1）、`curl_exit=28`，时间戳 2026-10-16T01:50:56Z，与报告 §3 表逐项一致 |
| `000` 与 TCP 未建立的表述 | ✅ 相符（`connect=0.000000` + exit 28 = 连接阶段超时，未收到任何 HTTP 响应；`official-api.hdr` 为 0 字节与"无响应头"一致，且报告 §9 如实披露"空，超时未建立连接"） |
| `hf.co` 重定向指向 | ✅ `hfco-probe.log`：root 与 api 均 `HTTP/1.1 307`，`Location: https://huggingface.co/…`；`-L` 跟随后 exit 28、`redirects=1`、final_url 为 huggingface.co——"可达但仅作为指向不可达官方域的跳转"表述准确 |
| 结论是否限定于时间窗口 | ✅ 报告明示"官方通道**在该时间窗口**不可用" |
| 两次 DNS 观察值不同是否有材料支持 | ✅ 02C 日志：A=`104.244.43.228`（STREAM/DGRAM/RAW 三通道 + `dig` 复核一致）、AAAA=`2a03:2880:f134:183:face:b00c:0:25de`；02B 报告 §3（`PRIOR_REPORT`）：A=`31.13.96.192`。两次确不同（顺带核验：`identity-probe.log` 显示 `hf.co` 解析为 `44.212.132.255` 且可连——进一步支持"仅 `huggingface.co` 域名解析异常"的表述） |
| DNS 根因是否保留为推断 | ✅ 报告将"DNS 污染/网络层阻断"标 `INFERRED`，并明示"本机防火墙、路由策略等替代解释未被排除" |
| 是否过度解释 | ✅ 未声称官方仓库不存在/资产不存在/根因确诊；官方元数据与哈希基准均标 `NOT_VERIFIED` |

**小节裁定：官方不可达证据链完整、落盘、自洽，且直接纠正了 02B 复审 MINOR-1。**

---

## 4. HF 镜像固定 revision 与文件清单评审

| 核查点 | 结果 |
|---|---|
| 模型标识/作者字段 | ✅ `hfm-models.json`：`id=TaichuAI/ZDTaichu5.0-9B`、`author=TaichuAI`、`gated=false`、`private=false`、`pipeline_tag=image-text-to-text`、tags 含 `custom_code`——与报告 §4.1 逐项一致 |
| `sha` 是否逐字等于目标 revision | ✅ `hfm-rev.json` 的 `sha` 字段 = `bc125a9819a421755f4dcebe498eb81c139b65a3`，**逐字符相等**（本评审独立比对）。`lastModified=2026-09-20T08:25:39Z` 一致 |
| 文件树数量（文件/目录不混淆） | ✅ `hfm-tree.json` 42 条 = **39 file + 3 directory**（本评审按 `type` 字段独立计数） |
| 六文件 LFS SHA-256 | ✅ 见 §6 矩阵（全部 64 位十六进制完整值，非前缀） |
| 大小/合计自洽 | ✅ 分片合计 19,588,501,420 B（本评审求和复核），与 06A 历史值（`PRIOR_REPORT`）一致 |
| 镜像第三方性质 | ✅ 报告通篇标 `THIRD_PARTY_SOURCE_VERIFIED`，明示"中继可能篡改元数据"并因此引入 §4.2 交叉印证 |
| 响应头用途 | ✅ `x-powered-by: huggingface-moon`、`via: …cloudfront.net (CloudFront)`、`via: 2.0 Caddy` 在 `hfm-models.hdr` 在场，报告仅作"技术旁证"，未当作运营主体/真实性证明 |
| 运营主体/同步机制/延迟 | ✅ 标 `NOT_VERIFIED`；首页自述（`hfm-root.html` meta：公益镜像项目）如实引为"自述" |

**附带发现（NOTE-2）：** `hfm-models.json` 与 `hfm-rev.json` 逐字节相同（`cmp` IDENTICAL，
11140 B）——与"当前最新 revision 即固定 revision"相容（06A 记载 `bc125a98…` 为 main HEAD），
可作旁证；报告未提及该事实，无碍结论。

---

## 5. ModelScope 来源身份与版本对应关系评审

| 核查点 | 结果 |
|---|---|
| `CreatedBy=TaichuAI` 等 | ✅ `ms-info.json`：`Name=ZDTaichu5.0-9B`、`Path=TaichuAI`、`CreatedBy=TaichuAI`、`Architectures=["ZDTaichu5_0_ForConditionalGeneration"]`、`CreatedTime=1789410729`→本评审换算 `2026-09-14T18:32:09Z`，与报告一致 |
| 可变 `master` | ✅ `ms-info.json` `Revision: master`；报告正确指出无整体不可变 commit SHA |
| 逐文件 `Revision`/`Sha256`/`Size` | ✅ `ms-files.json` 39 条（**36 blob + 3 tree**，本评审按 `Type` 独立计数），blob 均带三字段；非 LFS 文件（如 `config.json`、`modeling.py`、`chat_template.jinja`）也有单侧 Sha256 |
| 同一提交 vs 后续提交 | ✅ 5 分片 + tokenizer 同属 `264729807a9633c84906a40b30570752603801e3`（"Upload model (batch 1/1)"，2026-09-14T18:48:42Z）；`chat_template.jinja` 属后续提交 `64257a5b78a96e7ce4a1c9f10699ea65c350f595`（"refresh chat_template.jinja checksum metadata"，2026-09-15T10:10:37Z）——全部字段本评审直接提取核对，与报告 §4.2/§5.2 逐字一致 |
| 同名/同发布者/同架构未被过度解释 | ✅ 报告仅以"②+③+④合议"表述（§5.3 第⑤层），且 GAP-1 明示"无官方显式同源声明"；`CreatedBy` 始终标 `THIRD_PARTY_SOURCE_VERIFIED`，未升格为官方背书 |
| 逐文件版本 vs 整体版本 | ✅ 严格区分："整体：无不可变 SHA；逐文件：有 Revision+Sha256"；GAP-2 给出逐文件固定路径 |

**额外正面旁证（本评审发现）：** MS `config.json` 当前 `Sha256` 前缀 `02c340502872ebe9a456…`
与 06A:66 记载的 ModelScope `config.json` SHA-256（`02c340502872ebe9a456cdd2974d17a815cfa4c…`）
一致——该元数据跨约一个月保持稳定，为 MS 元数据可靠性增加了一条 `PRIOR_REPORT` 级旁证
（报告未引用此点，不构成缺陷）。

---

## 6. 六个文件的完整跨源 SHA-256 比较矩阵（本评审独立提取全值）

| 文件 | HF 镜像 `lfs.oid`（完整 64 位） | ModelScope `Sha256`（完整 64 位） | 相等 | 大小（两源） |
|---|---|---|---|---|
| `model-1-of-5.safetensors` | `b24abf3449d27be6ef4fa946645fce51367c88b416d52f6e7cffb6b960a8dbcd` | `b24abf3449d27be6ef4fa946645fce51367c88b416d52f6e7cffb6b960a8dbcd` | **EQUAL** | 4,268,658,872 = 4,268,658,872 |
| `model-2-of-5.safetensors` | `e4bdaef762f9bb5390bdb048335224540ccfd98e54d99e8642617083e369aa51` | `e4bdaef762f9bb5390bdb048335224540ccfd98e54d99e8642617083e369aa51` | **EQUAL** | 4,265,727,128 = 4,265,727,128 |
| `model-3-of-5.safetensors` | `492fa6e31164aef91b421f30427a6265b8e54b2b4872673c0663773a63ea4c90` | `492fa6e31164aef91b421f30427a6265b8e54b2b4872673c0663773a63ea4c90` | **EQUAL** | 4,215,379,968 = 4,215,379,968 |
| `model-4-of-5.safetensors` | `173356de7e662da8de2193bb5d7bc46f05e33c41d8a0c53131b5595b7785708b` | `173356de7e662da8de2193bb5d7bc46f05e33c41d8a0c53131b5595b7785708b` | **EQUAL** | 3,123,658,752 = 3,123,658,752 |
| `model-5-of-5.safetensors` | `2dc98857aceb6617a438370292f7bb3572ef61967b31b2cd19096370e60fe16f` | `2dc98857aceb6617a438370292f7bb3572ef61967b31b2cd19096370e60fe16f` | **EQUAL** | 3,715,076,700 = 3,715,076,700 |
| `tokenizer.json` | `87a7830d63fcf43bf241c3c5242e96e62dd3fdc29224ca26fed8ea333db72de4` | `87a7830d63fcf43bf241c3c5242e96e62dd3fdc29224ca26fed8ea333db72de4` | **EQUAL** | 19,989,343 = 19,989,343 |

- **证据位置**：HF 侧 `hfm-tree.json` 各条目 `lfs.oid`；MS 侧 `ms-files.json` 各 blob `Sha256`。
  两值均长度 64（十六进制），比较为**全值逐字符比对，非前缀**；报告 §4.1.1/§5.2 的缩写值
  与全值一致，无任何误配、缺漏或仅前缀比对。
- **分片合计**：19,588,501,420 B（两源一致；与 06A 历史值一致）。六个文件双方完整哈希齐备
  （6/6）。
- **该比较能证明什么（命题 A）**：两份**第三方元数据**对这六个文件声明的内容摘要完全相同
  ——构成可用于未来下载后本地校验的**预期哈希基准**，并显著提高"任一中继单方篡改元数据"
  的难度。
- **该比较不能证明什么（命题 B/C）**：**B** 未成立——没有任何文件被下载，实际字节未经过
  本地计算验证；**C** 未成立——平台独立性与发布链路均未验证（报告未声称 B；对 C 的处理见
  MINOR-1）。

---

## 7. `chat_template.jinja` 及其他仓库差异评审

| 核查点 | 结果 |
|---|---|
| 大小与提交信息有原始元数据支持 | ✅ HF 7,756 B（`hfm-tree.json`）vs MS 7,757 B（`ms-files.json`，提交 `64257a5b…`，晚于上传提交 16.4 小时，提交信息 "refresh chat_template.jinja checksum metadata"） |
| 后续更新可证 | ✅ 提交时间链（09-14T18:48:42Z 上传 → 09-15T10:10:37Z 刷新）直接支持"MS 侧该文件在模型上传后另有提交" |
| 限定为"文件不等价"、未虚称内容变化 | ✅ 报告仅主张文件不同与"不得默认等价"，未声称模板逻辑的具体改动（1 字节差异的具体性质正确地保留为未知） |
| `enable_thinking` 行为引用 | ✅ 标注 `PRIOR_REPORT`（06A/08A），未当作本次直接验证 |
| 差异需负责人决策、未擅自择版 | ✅ §6 列出两种取舍（HF 7,756 版 / MS 7,757 版+重评 thinking），未选择 |
| 其他差异准确性 | ✅ 本评审逐项复核：`README.md` 22,696 vs 22,725；`.gitattributes` 631 vs 604；`THIRD_PARTY_LICENSES.md` 1,711 vs 1,823；HF `assets/logos/` 6 个 `.png` vs MS 3 个 `.txt/.md`（LICENSE-Lobe-Icons.txt/README.md/README_zh.md）；HF 39 文件 vs MS 36 blob——**与报告 §5.2 差异清单完全一致**；其余 8 个 `.py`、`config.json`、`generation_config.json`、`preprocessor_config.json`、`processor_config.json`、`tokenizer_config.json`、`model.safetensors.index.json`、`LICENSE`、`LICENSES/*`、`NOTICE`、`.gitignore`、2 个 `.svg` **大小全部相等**（非 LFS 无跨源哈希，报告如实只声称"大小一致"） |

**边界确认：** 报告既未因仓库整体不一致而否定权重可信性，也未因哈希一致而宣称模板等价——
两端的推理边界均正确。

---

## 8. `TRUSTED_ASSET_INTEGRITY_BASELINE=AVAILABLE` 的准确性评审

- **实质准确**：裁定表对值做了三重限定——"限权重分片 + `tokenizer.json`"、"跨源 SHA-256 一致"、
  "非 LFS 文件 `NOT_VERIFIED`"；§1 表述为"对这 6 个文件构成可用基准"（即命题 A 意义上的
  预期哈希基准）；GAP-3 进一步登记非 LFS 缺口。配合 `DOWNLOAD_AUTHORIZED=NO`、
  `OWNER_DECISION_REQUIRED=YES`，不构成"已下载/已验证/已批准"的误导。
- **措辞残留风险（NOTE-1）**：字段名中的 "TRUSTED" 与 §5.2 "两个**独立运营**的平台"（见
  MINOR-1）叠加，仍可能被快速读者误读为"信任已最终确立"。建议后续文档统一表述为
  **"候选资产的跨源元数据哈希基准可用"**。此为表述精度问题，非实质错误——
  `HASH_BASELINE_CLAIM = ACCEPTED_WITH_NOTES`。

---

## 9. `G1=BLOCKED` 与 `SOURCE_INVESTIGATION_STATUS=PARTIAL` 的裁定

**`G1=BLOCKED`：`ACCEPTED`（成立）。**

- 决定性证据：官方来源在调查窗口内不可达（落盘日志，本评审核对）；无任何资产被下载
  （`~/.cache/{huggingface,modelscope}`、`/home/gaosong/models` 不存在，仓库/文件系统零下载痕迹）；替代来源**未获负责人批准**；`official_first`/`require_verified`/`isolated` 三策略未被擅自变更。
- 逐文件元数据哈希一致**不**直接改变 G1：它提供的是"若获授权，可按何基准校验"，而非授权本身
  ——报告对此的把握准确（§6 第一行明确"无新证据把 G1 改为 PASS"）。
- 同时，本评审确认报告**没有**因整体不一致而贬低已取得的权重交叉证据（§8 注明"不否定强证据"）。

**`SOURCE_INVESTIGATION_STATUS=PARTIAL`：恰当。** 报告把两层分开表述：§1"已完成规定的调查范围
（官方/MS/HF 镜像，六问均答）"与 §8"PARTIAL = 调查完成但不足以在不降低 `require_verified` 的
前提下确立覆盖整个固定 revision 的可信替代来源"。这是保守而准确的自我裁定，无需改为
`COMPLETED`，也不存在用 `PARTIAL` 掩盖未做步骤的情况（16 个证据文件与 §9 清单一一对应）。

---

## 10. 负责人决策选项的证据充分性评审

- 选项 A–E 结构完整：每项均含好处/风险/所需信任依据/未解决问题/下一步最小动作（§7 逐项核对）。
- **B+C 交叉使用建议**：作为**待评估方案**有直接证据支撑（镜像提供固定 revision 元数据 + MS
  提供逐文件独立 SHA-256，且六文件已证一致）；哈希一致的适用范围（仅六文件）在裁定表与
  GAP-3 中明确；MS 整体不等价与 `chat_template.jinja` 差异在选项 B 风险中显式列出；结尾明示
  "这一取舍属负责人的信任决策，本任务不作授权"。**唯一不足**：未把"两平台声明可能并非完全
  独立（哈希可能同源）"作为残余风险写进建议段（MINOR-1）。
- 评审者未替负责人批准任何来源，未生成任何下载授权。

---

## 11. 授权边界与工作区保护核验

| 检查 | 结果 | 依据 |
|---|---|---|
| 仅只读 GET 元数据、未触权重接口 | 无反证，日志边界一致 | `hfmirror-probe.log`/`modelscope-probe.log` 仅含 API 端点；证据目录内无任何 `.safetensors`/分片内容 |
| 未下载/未建缓存 | **`DIRECTLY_VERIFIED`** | HF/MS 缓存与 `~/models` 均不存在；`find -newermt 08:00` 无模型文件 |
| 未安装依赖/未改环境 | **`DIRECTLY_VERIFIED`**（无变更痕迹） | 仓库与环境目录无相关变更；本评审未复测 env 内容（`EXECUTION_REPORT_ONLY` 部分） |
| 未执行模型代码/未推理/未启 Host | 无反证 + 强旁证 | 无资产可执行；无进程/日志痕迹；仓库零变更 |
| Git 与状态链 | **`DIRECTLY_VERIFIED`** | 62→63→64→65 链与本评审者连续四次会话实测一致；当前 65 = 8 M + 57 ??；HEAD `a9ef90a…`/`main` 未变；stash 0、无暂存 |
| 唯一新增仓库文件 | **`DIRECTLY_VERIFIED`** | `find . -newermt 09:45` 仅 `M1-VLN-REAL-MODEL-02C-SOURCE-TRUST-REPORT.md`；最新 `.pyc` 仍为 10-15 20:10 |
| `Agent-Kernel/` | **`DIRECTLY_VERIFIED`** | 10-15 23:00 后零变更 |

---

## 12. 缺陷分级

**BLOCKER：0。MAJOR：0。**

| # | 级别 | 位置 | 问题 | 对裁定的影响 | 最小修正建议 |
|---|---|---|---|---|---|
| MINOR-1 | MINOR | 报告 §5.2（"两个**独立运营**的平台"）、§7-C（"独立交叉校验"） | 将 ModelScope 与 hf-mirror 的**平台独立性**作为既定前提陈述，未标 `INFERRED`；B+C 建议段未把"两平台哈希可能同源/非完全独立"列为残余风险 | 轻微加强了"最强完整性证据"的强度表述；不改变 G1=BLOCKED、不构成下载依据、不推翻六文件哈希全等的事实 | 在 §5.2 将"独立运营"改标 `INFERRED`，并在 §7 建议段补一句残余风险声明 |

| # | 级别 | 内容 |
|---|---|---|
| NOTE-1 | NOTE | `TRUSTED_ASSET_INTEGRITY_BASELINE=AVAILABLE` 字段名宜限定为"候选资产的跨源元数据哈希基准可用"；报告括注与 §8 已做实质限定（命题 A 而非 B/C），属命名精度问题 |
| NOTE-2 | NOTE | `hfm-models.json` 与 `hfm-rev.json` 逐字节相同（cmp IDENTICAL）未在报告中说明；与"最新 revision = 固定 revision"相容，可作旁证 |
| NOTE-3 | NOTE | `ms-info.hdr` 显示服务端下发 `Set-Cookie`（csrf 等）；报告"未登录、未读取任何令牌"与此不矛盾（服务端下发 ≠ 凭据使用），作为边界记录 |

---

## 13. 总体证据矩阵

| 检查项 | 报告声明 | 实际证据 | 等级 | 裁定 | 差异 |
|---|---|---|---|---|---|
| 官方 API/根/CDN 不可达 | `000`/exit 28/connect=0 | `official-probe.log` 逐项吻合；`official-api.hdr` 0 B 且已披露 | `DIRECTLY_VERIFIED` | ✅ | 无 |
| `hf.co` 307 → huggingface.co | 是 | `hfco-probe.log` Location 链吻合 | `DIRECTLY_VERIFIED` | ✅ | 无 |
| DNS 两次观察值不同 | 31.13.96.192 vs 104.244.43.228 | 02C 日志 + 02B `PRIOR_REPORT` | `DIRECTLY_VERIFIED`+`PRIOR_REPORT` | ✅ | 无 |
| DNS 根因 | 污染/阻断 `INFERRED` | 未越界断言 | — | ✅ | 无 |
| 镜像 `sha` = 目标 revision | 逐字一致 | `hfm-rev.json` 本评审独立比对 | `THIRD_PARTY_SOURCE_VERIFIED` | ✅ | 无 |
| 镜像文件树 | 42 = 39 文件 + 3 目录 | 本评审按 type 独立计数 | `THIRD_PARTY_SOURCE_VERIFIED` | ✅ | 无 |
| 六文件跨源 SHA-256 | 全等 | **本评审全值逐字节比对：6/6 EQUAL**，大小亦等 | `DIRECTLY_VERIFIED`（比对）/`THIRD_PARTY_SOURCE_VERIFIED`（值本身） | ✅ | 无 |
| 分片合计 | 19,588,501,420 B | 本评审求和复核；与 06A 一致 | 混合 | ✅ | 无 |
| MS 身份字段 | CreatedBy=TaichuAI / master / 架构 / 创建时间 | `ms-info.json` + epoch 换算复核 | `THIRD_PARTY_SOURCE_VERIFIED` | ✅ | 无 |
| 权重/模板提交链 | 26472980… / 64257a5b… | `ms-files.json` 字段直接提取核对 | `THIRD_PARTY_SOURCE_VERIFIED` | ✅ | 无 |
| MS 条目数 | 39 = 36 blob + 3 tree | 本评审独立计数 | `THIRD_PARTY_SOURCE_VERIFIED` | ✅ | 无 |
| `chat_template.jinja` 差异 | 7,756 vs 7,757 + 后续提交 | 两源元数据 + 提交时间链 | `DIRECTLY_VERIFIED`（差异比对） | ✅ | 无 |
| README/.gitattributes/THIRD_PARTY/assets 差异 | 见 §5.2 清单 | 本评审逐项复核，含 MS logos 3 个 txt/md、HF 6 个 png | `DIRECTLY_VERIFIED` | ✅ | 无 |
| 非 LFS 文件"仅大小一致" | 是 | 8 个 .py + 配置/许可文件大小全等；HF 侧无 lfs.oid | `DIRECTLY_VERIFIED` | ✅ | 无 |
| 平台独立性 | "两个独立运营的平台" | 无独立性证据文件 | `INFERRED`（报告未如此标注） | ⚠️ | MINOR-1 |
| 未下载/未建缓存 | 是 | 缓存/目录均不存在 | `DIRECTLY_VERIFIED` | ✅ | 无 |
| 工作区/Git 保护 | 64→65，仅新增报告 | 实测 65=8M+57??，HEAD/分支未变，09:45 后仅报告 | `DIRECTLY_VERIFIED` | ✅ | 无 |
| 02B MINOR-1 纠正 | 探测已全部落盘 | 16 个证据文件在场 | `DIRECTLY_VERIFIED` | ✅ | 无 |

---

## 14. 评审结束声明

- 本报告仅评审 `M1-VLN-REAL-MODEL-02C`；未评审 VLN-AVP 整体方案、Agent-Kernel 架构/治理、
  导航算法或后续任务设计。
- 本次评审**未发起任何网络请求**、未下载模型、未安装依赖、未执行模型代码、未启用
  `trust_remote_code`、未启动 Host/Runtime/Capability、未调用 `parking.move`、未执行 Git 写
  操作、未触碰 `Agent-Kernel/`。
- 未替负责人批准 ModelScope、HF 镜像或任何其他来源；未生成下载授权；`DOWNLOAD_AUTHORIZED=NO`、
  `G3_G4_G5_G6_AUTHORIZED=NO` 维持不变。
- 唯一写入为本报告（新建，写入前已确认目标路径不存在）。
- 六文件哈希相等仅为**跨源元数据一致**（命题 A）；实际字节校验（命题 B）与平台独立性/
  发布链路（命题 C）均未成立，保留为未验证。
- 评审到此停止，等待负责人就选项 A–E 作出决定。

---

*评审结束。*
