# M1-VLN-REAL-MODEL-03 — GLM-5.3 独立执行后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-03-ASSET-ACQUISITION-REPORT.md`（DeepSeek，受控资产获取与本地哈希校验）
- 评审任务：`M1-VLN-REAL-MODEL-03-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-03-ASSET-ACQUISITION-REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁定

| 裁定项 | 结论 |
|---|---|
| **`ASSET_ACQUISITION_REPORT`** | **`ACCEPTED_WITH_NOTES`** |
| **`LOCAL_HASH_VERIFICATION`** | **`PASS`**（本评审对全部 6 个文件独立计算 SHA-256，6/6 与预期逐字相等——非转述执行方结论） |
| **`SOURCE_REVISION_BINDING`** | **`PASS`**（下载 URL 显式绑定逐文件 revision `26472980…`，无 `master`；02C 两源证据与预期值三方一致） |
| **`ASSET_CHECKSUMS_VERIFIED`** | **可接受**——严格限定为"6 个实际文件与负责人已批准的预期摘要（02C 双源一致元数据）逐字相符"；**不**构成官方真实性认证或模型可加载证明 |
| **授权边界与工作区保护** | **`PASS`** |

**缺陷计数：BLOCKER 0 / MAJOR 0 / MINOR 1 / NOTE 2。**

---

## 2. 实际读取的文件与执行的只读核验

| 类别 | 内容 |
|---|---|
| 被评审报告 | 全文 298 行 |
| 证据目录（7/7） | `/tmp/vln-03-asset/` 全部文件全文读取：`head-probe.log`、`download.sh`、`download.log`、`download-driver.log`、`verification.txt`、`verify.sh`、`sha256sum-local.txt` |
| 模型目录 | `ls -la`（恰好 6 个文件，无 `.tmp/.part/.incomplete` 或意外文件）；逐文件 `stat` 大小；**独立 `sha256sum` 全量计算（6/6，约 18.25 GiB）**；safetensors 头结构检查（8 字节小端长度 + JSON 起始）；`tokenizer.json` 标准库 JSON 解析 |
| 02C 前置证据 | `hfm-rev.json`（revision）、`hfm-tree.json`（六文件 oid/size）、`ms-files.json`（六文件 Sha256/Size/Revision）——重新独立提取比对 |
| Git/工作区 | HEAD `a9ef90a…`/`main` 未变；`status --short` 67（8 M + 59 ??）；stash 0；`find . -newermt 10:15`；最新 `.pyc`；`Agent-Kernel/`；`du -sh` 资产目录；`vln-zdtaichu` dist-info 抽查 |

**只读声明：** 未发起任何网络请求（含 DNS/HEAD/GET）、未重下/续传/移动任何模型文件、未安装依赖、
未加载模型、未执行模型代码、未启用 `trust_remote_code`、未启动 Host/Runtime/Capability、
未调用 `parking.move`、未执行 Git 写操作、未触碰 `Agent-Kernel/`。唯一写入为本报告新建文件。

---

## 3. 六文件独立计算结果（命题 A：`DIRECTLY_VERIFIED`）

本评审以 `sha256sum` 对资产目录现有文件**从零独立计算**（未沿用 `verification.txt` /
`sha256sum-local.txt` 的值），并独立 `stat` 大小：

| 文件 | 实际大小 (B) | 预期大小 | 大小 | 本评审独立计算 SHA-256 | 预期 SHA-256 | 哈希 |
|---|---:|---:|---|---|---|---|
| `model-1-of-5.safetensors` | 4,268,658,872 | 4,268,658,872 | ✅ | `b24abf3449d27be6ef4fa946645fce51367c88b416d52f6e7cffb6b960a8dbcd` | 同左 | ✅ **逐字相等** |
| `model-2-of-5.safetensors` | 4,265,727,128 | 4,265,727,128 | ✅ | `e4bdaef762f9bb5390bdb048335224540ccfd98e54d99e8642617083e369aa51` | 同左 | ✅ **逐字相等** |
| `model-3-of-5.safetensors` | 4,215,379,968 | 4,215,379,968 | ✅ | `492fa6e31164aef91b421f30427a6265b8e54b2b4872673c0663773a63ea4c90` | 同左 | ✅ **逐字相等** |
| `model-4-of-5.safetensors` | 3,123,658,752 | 3,123,658,752 | ✅ | `173356de7e662da8de2193bb5d7bc46f05e33c41d8a0c53131b5595b7785708b` | 同左 | ✅ **逐字相等** |
| `model-5-of-5.safetensors` | 3,715,076,700 | 3,715,076,700 | ✅ | `2dc98857aceb6617a438370292f7bb3572ef61967b31b2cd19096370e60fe16f` | 同左 | ✅ **逐字相等** |
| `tokenizer.json` | 19,989,343 | 19,989,343 | ✅ | `87a7830d63fcf43bf241c3c5242e96e62dd3fdc29224ca26fed8ea333db72de4` | 同左 | ✅ **逐字相等** |

`verification.txt`（预期/实际全值）与 `sha256sum-local.txt`（本地原始输出）中的六个值与本评审
独立计算结果**完全一致**——执行方校验结论被独立复现。

## 4. 合计数字（独立计算）

- **五分片合计：19,588,501,420 B**（4,268,658,872 + 4,265,727,128 + 4,215,379,968 +
  3,123,658,752 + 3,715,076,700）——与 02C 两源元数据及 06A 历史值一致。
- **六文件合计：19,608,490,763 B**（上值 + 19,989,343）——与资产目录本地总字节数**精确相等**。
- 报告 §3.3 声称其任务书误载"19,568,501,420 B"（差 20,000,000 B）：该任务书文本本评审不可见
  （`EXECUTION_REPORT_ONLY`），但**算术依据独立成立**——正确值为 19,588,501,420，报告采用原始
  证据值的处理正确。

## 5. 下载来源与固定版本绑定（命题 B/C）

| 核查点 | 结果 | 等级 |
|---|---|---|
| 字节来源 = ModelScope | ✅ `download.sh` 的 URL 基 `https://modelscope.cn/api/v1/models/TaichuAI/ZDTaichu5.0-9B/repo?Revision=…&FilePath=…` | `DIRECTLY_VERIFIED`（脚本/日志在场） |
| 绑定逐文件 revision `264729807a9633c84906a40b30570752603801e3` | ✅ 脚本 `MSREV` 常量逐字相等；02C `ms-files.json` 六文件 `Revision` 全部等于该值（本评审重新提取核对）；**无 `master`、无可变引用** | `DIRECTLY_VERIFIED` + `THIRD_PARTY_SOURCE_VERIFIED`（02C 元数据） |
| 镜像仅作元数据交叉 | ✅ `head-probe.log` 仅 HEAD（`302 → cas-bridge.xethub.hf.co`、`200`、`Content-Length` 与预期一致）；`x-linked-etag` 即预期 SHA-256（`b24abf34…a8dbcd`、`87a7830d…db72de4`）、`x-linked-size` 一致；**未取字节**；报告明确"未下载两套权重" | `THIRD_PARTY_SOURCE_VERIFIED`（仅旁证，未升格为官方证明） |
| 每文件日志可关联 | ✅ `download.log` 6 行 `http=200` 且 `size_download` 与最终大小逐字节相等；`download-driver.log` 逐文件 START/END（rc=0）且 **END 时刻与资产目录 mtime 逐分钟吻合**（10:28/10:37/10:48/11:03/11:21/11:37）；总耗时 02:28:15→03:37:40 UTC ≈ 69 分钟 | `DIRECTLY_VERIFIED` |
| 瞬态错误处理 | ✅ `download.log` 含一次 `curl: (92) HTTP/2 … INTERNAL_ERROR`（如实落盘）；脚本配置 `--retry 5 --retry-delay 5 --retry-all-errors -C -`；受影响文件（model-2）最终大小与哈希均通过（含本评审独立复核） | `DIRECTLY_VERIFIED` |
| 02C 两源 vs 预期值 | ✅ 六文件 `lfs.oid`/`Sha256`/size 与本任务预期值**三方逐项全等**（本评审重新比对）；`hfm-rev.json` `sha` == `bc125a98…` | `THIRD_PARTY_SOURCE_VERIFIED` |

## 6. 报告数字错误与缺陷

**BLOCKER：0。MAJOR：0。**

| # | 级别 | 位置 | 问题 | 影响 | 最小修正 |
|---|---|---|---|---|---|
| MINOR-1 | MINOR | 报告 §4.3 | model-1 分片头长引用错误：写"`0x3026`=`12336`"。实测（本评审 `struct.unpack('<Q')`）：model-1 头长 = **9,776**（=0x2630；首二字节 `30 26` 系小端序，报告按大端样式误写为 `0x3026`，且 0x3026 的正确十进制为 12,326 而非 12,336——两处换算均误）。model-5 的引用（`0xc638`=50,744）正确 | 不承重：结构检查仅为防"HTML 错误页/截断"的辅助判据，五个分片头部均为合法 JSON 开头（`{"language_m…`/`{"vision_mod…`），完整性判定完全由 SHA-256 承担且已独立复核通过 | 将 §4.3 model-1 引用更正为 `0x2630`=`9776` |

| # | 级别 | 内容 |
|---|---|---|
| NOTE-1 | NOTE | 报告 §3.3 所称"任务书记载 19,568,501,420 B"无法由本评审核实（DeepSeek 任务书不在可访问范围，`EXECUTION_REPORT_ONLY`）；但差异算术（实际 19,588,501,420，差恰 20,000,000）独立成立，报告以原始证据为准的处理正确 |
| NOTE-2 | NOTE | `head-probe.log` 仅覆盖 6 文件中的 2 个（model-1、tokenizer.json）；报告措辞为"例"，与之相符。镜像侧旁证非完整性判据（完整性由本地哈希决定），无碍；若追求完备可补齐其余 4 文件的 HEAD 记录 |

## 7. 授权边界与工作区状态核验

| 检查 | 结果 | 等级 |
|---|---|---|
| 资产目录在仓库外 | ✅ `/home/gaosong/models/`（仓库根之外）；权重未进入 Git | `DIRECTLY_VERIFIED` |
| 目录内容受控 | ✅ 恰好 6 个目标文件；无 `.tmp/.part/.incomplete`、无范围外文件 | `DIRECTLY_VERIFIED` |
| 未修改策略 | ✅ 报告 §2 论证"负责人显式授权 B+C 满足 `official_first` 解锁条件"，未改写任何策略文本；无反证 | `DIRECTLY_VERIFIED`（无变更）+ `EXECUTION_REPORT_ONLY`（决策过程） |
| 未安装依赖/未触碰 env | ✅ `vln-zdtaichu` dist-info 抽查未变；下载仅用既有 `curl` | `DIRECTLY_VERIFIED`（无痕迹） |
| 未加载模型/未推理/未启 Host/未执行自定义代码 | 无反证 + 强旁证（无进程痕迹、仓库零变更、仅下载与哈希日志）；报告自述一致 | `EXECUTION_REPORT_ONLY` + 旁证 |
| `chat_template.jinja` 未下载/未选择 | ✅ 资产目录无该文件；报告 R-2 如实保留差异待负责人决策 | `DIRECTLY_VERIFIED` |
| Git 状态 | ✅ HEAD/分支未变；67 = 66 + 本报告（8 M + 59 ??，暂存空、stash 0）；10:15 后仓库内唯一变更即执行报告；`Agent-Kernel/` 零变更；最新 `.pyc` 仍为 10-15 20:10 | `DIRECTLY_VERIFIED` |
| `du -sh` | ✅ 19 G（本评审复测一致） | `DIRECTLY_VERIFIED` |

## 8. 证据等级汇总（按命题）

- **命题 A（六文件字节与摘要一致）**：`DIRECTLY_VERIFIED` ✅（本评审独立计算）。
- **命题 B（请求绑定固定 revision）**：`DIRECTLY_VERIFIED`（脚本 + 日志在场且自洽）+
  `THIRD_PARTY_SOURCE_VERIFIED`（02C revision 元数据）✅。
- **命题 C（两第三方元数据一致）**：`THIRD_PARTY_SOURCE_VERIFIED` ✅（重新比对）。
- **命题 D（官方真实性认证）**：**不成立亦未被声称**——报告 §5 R-1/§6 明确排除；平台独立性
  保持 `INFERRED`（承接 02C 复审 MINOR-1）。
- **命题 E（模型已加载/可推理）**：**不成立亦未被声称**——`ASSET_CHECKSUMS_VERIFIED` 的含义
  在报告 §6 中被严格限定。

## 9. 未验证事项与剩余限制

| 项 | 状态 | 原因 |
|---|---|---|
| DeepSeek 任务书原文中的合计数字（19,568,501,420） | `EXECUTION_REPORT_ONLY` | 任务书不在本评审可访问范围 |
| 来源官方真实性 / 两平台运营独立性 | `INFERRED`（未证） | 无官方通道；承接 02C 结论 |
| 模型可加载性、显存适配、`config.json`/自定义代码等其余 33 个仓库文件 | 未获取、未验证 | 不在本任务批准范围（报告 §9.2 已如实列为后续另行申请事项） |
| `chat_template.jinja` 版本取舍 | 未决策 | 报告 R-2 正确保留给负责人 |
| 历史执行过程（下载当时的网络状态） | 无法回溯 | 仅能以落盘日志 + 当前文件状态交叉印证（已做，自洽） |

## 10. 停止声明

本评审到此停止：未下载其他模型文件、未安装依赖、未加载模型、未执行推理、未进入
G3/G4/G5/G6、未修改生产代码或测试、未启动 Host/Runtime/Capability、未执行任何 Git 写操作、
未触碰 `Agent-Kernel/`。唯一写入为本评审报告（新建，写入前已确认目标路径不存在）。

**结论：M1-VLN-REAL-MODEL-03 的六文件受控获取与本地完整性校验有充分、可独立复核的证据
支持（`LOCAL_HASH_VERIFICATION=PASS`、`SOURCE_REVISION_BINDING=PASS`）；该结论不构成模型加载、
推理或后续任何阶段的授权。**

---

*评审结束。*
