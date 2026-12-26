# M1-VLN-REAL-MODEL-04B — GLM-5.3 独立执行后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-04B_ASSET_COMPLETION_AND_STAGE_GATES.md`（DeepSeek）
- 评审任务：`M1-VLN-REAL-MODEL-04B-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-04B_ASSET_COMPLETION_AND_STAGE_GATES_REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁定

| 裁定项 | 结论 | 依据 |
|---|---|---|
| `ASSET_COMPLETION` | **`PASS`** | 15/15 新增文件的大小与完整 SHA-256 由本评审**独立计算**并逐字核对通过（三方一致：本地实测 = `verify15.sh` 嵌入预期 = 02C `ms-files.json` 元数据 = `fetch15.log` 下载时哈希） |
| `ORIGINAL_6_ASSETS_PRESERVED` | **`PASS`** | 原有 6 文件 SHA-256 独立复算 6/6 与 M1-VLN-REAL-MODEL-03 已批准预期值逐字相等；mtime 仍为 10:28–11:37（未被触碰） |
| `FIXED_REVISION_BINDING` | **`PASS`** | `fetch15.sh` 逐文件 `Revision=` 参数（14×`26472980…` + 模板 `64257a5b…`），无 `master`；与 02C 元数据的逐文件 revision 全等 |
| `CHAT_TEMPLATE_VERSION_HANDLING` | **`PASS`** | MS 版（7,757 B，`d2cb9a57…dffb0`）独立复核通过；HF 版差异（7,756 B、内容不同、无摘要）如实保留；明确"不视二者等价、待负责人确认" |
| `G3_BLOCKING_JUSTIFICATION` | **`PASS`** | `config.json` auto_map/`model_type`、transformers 5.3.0 无原生支持、适配器 `trust_remote_code=True`、8 文件清单与行数——全部经本评审静态核验成立 |
| `WORKSPACE_PROTECTION` | **`PASS`** | Git 69→70 仅新增本报告；HEAD/分支/stash 未变；`Agent-Kernel/` 零变更；资产在仓库外 |
| `G4_G5_STATUS` | **`PASS`** | 如实标 `NOT_STARTED`；无模型加载/推理/Host/自定义代码执行的任何可观察证据 |

**整体裁定：`ACCEPTED_WITH_NOTES`**（BLOCKER 0 / MAJOR 0 / MINOR 2 / NOTE 3）

G3 因需执行自定义代码而 `BLOCKED` 等待负责人批准——这是授权门的正确使用，**不构成执行失败**。

---

## 2. 实际读取的文件与只读检查

| 类别 | 内容 |
|---|---|
| 被评审报告 | 全文 238 行 |
| 证据目录（4/4） | `/tmp/vln-04b/fetch15.sh`、`fetch15.log`、`verify15.sh`、`verify15.txt` 全文 |
| 资产目录 | `ls -la`（恰 21 文件，无 `.part`/意外文件）；15 新文件 + **原 6 文件全部 21 个**的独立 `sha256sum`（约 18.26 GiB，从零计算，未沿用执行方结论）；逐文件 `stat` |
| 02C 前置证据 | `ms-files.json` 重新提取 15 文件的 `Revision`/`Size`/`Sha256` 并与本地实测比对 |
| G3 静态核验 | `config.json` 字段解析（JSON 数据读取）；已安装 transformers 5.3.0 的 `models/` 目录清单与 `*.py` 全文检索；8 个自定义文件的 `wc -l` 与模式扫描（**纯文本 grep，未执行任何代码**）；适配器 `zdtaichu_backend.py` 关键行复核 |
| Git/工作区 | HEAD/分支/`status --short`（70 = 8 M + 62 ??）/stash 0；`find -newermt 12:15`；`Agent-Kernel/`；最新 `.pyc` |

**只读声明：** 零网络请求；未下载/移动/替换/删除任何模型文件；未安装依赖；**未导入、未加载、未执行模型自定义代码**（仅作文本读取与 grep）；未启用 `trust_remote_code`；未推理；未启动 Host/Runtime/Capability；未调用 `parking.move`；无 Git 写操作；未触碰 `Agent-Kernel/`。唯一写入为本报告新建文件。

---

## 3. 15 个新增文件的独立核验（`DIRECTLY_VERIFIED`）

本评审对 15 个文件逐一从零计算 SHA-256 并 `stat` 大小；下表"预期"= 02C `ms-files.json`（与
`verify15.sh` 嵌入值、`fetch15.log` 下载时哈希、报告 §1.1 缩写值**全部一致**）：

| 文件 | 实际大小 (B) | 本评审独立 SHA-256（全值） | 判定 |
|---|---:|---|---|
| `config.json` | 11,200 | `02c340502872ebe9a456cdd2974d17a815cfa4c40293d248b32de35861a879d9`（与 06A 历史值亦一致） | ✅ |
| `model.safetensors.index.json` | 73,674 | `4966ca30211015e6875a3777cf71888aaf34bd86deb14a2e57ff11fd4dd33450` | ✅ |
| `tokenizer_config.json` | 930 | `78311f543bf15a7153eff52ca8d692dbaf5bdc094f265d082ec3909807cc3db7` | ✅ |
| `preprocessor_config.json` | 528 | `a9bd6d2e6a32ed98335351904c6f129613f7c14f22bd556d4bf660b461112b9b` | ✅ |
| `processor_config.json` | 724 | `ca2ea029533bcad96c9e8650e1c32d7412af9d51d934f1358153d20c4fdf5c01` | ✅ |
| `chat_template.jinja` | 7,757 | `d2cb9a5730cdd5f44bce3ada2dc1b0e00c6c59788b6d1c4d8d49c40a274dffb0` | ✅ |
| `generation_config.json` | 284 | `fc84e407226adee495fc06cb354223d4912fea7ba6e8cee1b0b5f2c08e04badc` | ✅ |
| `__init__.py` | 487 | `854a695a9b3732f6a4841bacfa83463f6b0e51ffbba692bb3ada8e647e3e37aa` | ✅ |
| `configuration.py` | 9,699 | `57a04f680bcbaede0791bfc8d2653a7f82c11cb8f8e38c68b00452b315a4ce0f0` | ✅ |
| `cradio_config.py` | 2,049 | `4971a6d6c0abb55eaddd0cb94753f4941f50928804b1766c09d7b9bb98f51dfe` | ✅ |
| `cradio_model.py` | 26,514 | `4c4d3bafb13cd47203ffacb78e1932c809cb48cc254b0f042cbb90121f8827e8` | ✅ |
| `image_processing.py` | 10,095 | `a68a34f5426b1886f5904f0b75940737a67caec2006a3ddf9387a199b6b10303` | ✅ |
| `modeling.py` | 50,552 | `b3f46b9f1635663778eb30bff8b90c474d45b3186f469367df058a5f6a7117fa` | ✅ |
| `processing.py` | 27,232 | `0e1fe5d7706886a4520604f3cdb0d7402866158db3636997ee7bb798587ad5f6` | ✅ |
| `vision_utils.py` | 22,068 | `f4eb3b4b28886f358691976d7910833c811c92f594a3c247985d1040f3bac6b6` | ✅ |

- **15 文件合计：243,793 B**（本评审独立求和，与报告一致）；21 文件总计 19,608,734,556 B ✓。
- `fetch15.log`：15 行全部 `http=200`，`size_download` 与最终大小逐字节相等，下载时哈希在场；
  `fetch15.sh`：`.<file>.part` 临时文件 + 原子 `mv`、`--retry` 配置、已存在即跳过——与报告
  §1.1 描述一致；无 `.part` 残留。
- 恰好 15 个指定文件，无遗漏/重复/意外文件/子目录穿越。

## 4. 原有 6 个文件的保全（`DIRECTLY_VERIFIED`）

独立复算（非转述）：五分片 `b24abf34…a8dbcd` / `e4bdaef7…69aa51` / `492fa6e3…3ea4c90` /
`173356de…7785708b` / `2dc98857…e60fe16f` 与 `tokenizer.json` `87a7830d…db72de4`——
**6/6 与 M1-VLN-REAL-MODEL-03 已批准预期值逐字相等**；mtime 仍为 10:28–11:37（04B 窗口为
12:20–12:45，未被触碰）；大小 6/6 不变。21 文件集合 = 已验证 6 + 新增 15，与预期资产集合并集
一致。

## 5. `chat_template.jinja` 版本差异核验（`DIRECTLY_VERIFIED` + `THIRD_PARTY_SOURCE_VERIFIED`）

1. 实际文件对应 MS revision `64257a5b78a96e7ce4a1c9f10699ea65c350f595`（`fetch15.sh` 的 `CT`
   常量逐字相等；02C `ms-files.json` 该文件 `Revision` 同值）✅。
2. 大小 7,757 B、本地 SHA-256 `d2cb9a57…dffb0` 独立复核通过 ✅（02C 元数据同值）。
3. 报告如实保留两版差异：HF 固定 revision 侧 7,756 B、内容不同、未提供非 LFS 摘要——与 02C
   证据一致，**未声称等价** ✅。
4. **无擅自统一/替换/隐瞒**：报告明示"该选择在加载前仍需负责人确认"、给出备选路径、将
   B-5 标记为未关闭 ✅。本评审同样不替负责人选择版本。

## 6. G3 阻断理由的源码核验（`DIRECTLY_VERIFIED`，全部静态）

| 报告主张 | 本评审核验 | 结果 |
|---|---|---|
| `config.json`：`model_type=zdtaichu5_0`、`architectures=["ZDTaichu5_0_ForConditionalGeneration"]`、`auto_map` 5 项全指仓库内自定义模块 | 本地 JSON 解析：逐字一致（AutoConfig→configuration、AutoImageProcessor→image_processing、AutoModel/AutoModelForCausalLM→modeling、AutoProcessor→processing）；`transformers_version=5.3.0` | ✅ |
| 本机 transformers 5.3.0 无原生支持 | 已安装包（`transformers-5.3.0.dist-info` 在场）`models/` 下 `zdtaichu*`/`cradio*` 目录 **0 个**；`*.py` 全量检索 `zdtaichu` **0 命中** | ✅ |
| `load_zdtaichu_runtime()` 使用 `trust_remote_code=True` | `zdtaichu_backend.py:121`（默认 True）、`:144`/`:150`（透传两处 `from_pretrained`） | ✅ |
| 8 个自定义文件清单与行数 | `wc -l`：16/231/54/699/268/1109/529/582 —— **与报告 §3.2 逐项精确一致** | ✅ |
| 静态扫描仅 `vision_utils.py` 命中 | `:119 requests.get(image, stream=True, timeout=30)` ✅ 精确；`Image.open` 于 `:121/:123/:127/:130`（报告引后三处，属 http 分支 `:121` 已被 `:119` 覆盖的准确子集）；`find_spec("decord")` 实际在 **`:334`**（报告引 `:333`，见 MINOR-1）；**其余 7 文件对报告完整模式（含 `open(`/`os.environ`）零命中** | ✅（一处行号偏差） |
| 适配器图像拒绝护栏 | `_reject_untrusted_image` 定义 `zdtaichu_backend.py:158`、在 `_build_messages` `:201` 调用；拒绝 `str`/`bytes`（前次会话已全文核读） | ✅ |

**结论：G3 的"加载必须 `trust_remote_code=True` 并执行 8 个自定义文件"判断有直接静态证据支持，
`BLOCKED`（授权门）成立。** 报告对静态检查/实测/未验证的区分清楚（§2 环境行为 `MEASURED`、
§3 标 `STATIC`、§5 标 `UNVERIFIED`）。

## 7. 工作区保护与授权边界

| 检查 | 结果 | 等级 |
|---|---|---|
| Git 链 | 68（03 复审）→ 69（`04A_READINESS_CHECK.md`，12:22，**另一独立任务的产物，非 04B 写入**）→ 70（04B 报告，12:29）；04B 自述 69→70 与实测一致；HEAD `a9ef90a…`/`main` 未变；stash 0、无暂存 | `DIRECTLY_VERIFIED` |
| 12:15 后仓库变更 | 仅 04A 与 04B 两份报告（04A 在 04B 之前落盘）；最新 `.pyc` 仍为 10-15 20:10 | `DIRECTLY_VERIFIED` |
| 资产在仓库外 | `/home/gaosong/models/`；权重未进 Git | `DIRECTLY_VERIFIED` |
| `Agent-Kernel/` | 10-15 23:00 后零变更 | `DIRECTLY_VERIFIED` |
| 未加载模型/未推理/未启 Host/未执行自定义代码 | 无可观察反证（无进程痕迹、无缓存变化、仓库零相关变更）；报告自述一致 | 执行方声明 + 间接证据 |
| 未安装依赖 | `vln-zdtaichu` dist-info 抽查未变 | `DIRECTLY_VERIFIED`（无痕迹） |

## 8. 事实 / 推断 / 执行方声明 / 未验证的区分

- **本评审直接事实**：21 文件哈希与大小、revision 绑定、config/auto_map、transformers 无原生
  支持、8 文件行数与扫描、工作区状态。
- **静态推断**：加载需执行自定义代码（由 auto_map + 无原生支持 + transformers 动态模块机制
  推出，证据充分）；bf16 显存可行性（报告 §5 的推断，未验证）。
- **执行方声明（未独立复核）**：§2 行 3 的 GPU 型号/空闲显存/compute 8.9/bf16 支持（需运行
  `nvidia-smi`/torch，本评审禁止）——与历史一贯记载（2×RTX 4090 24 GB）相容。
- **未验证**：模型可加载性、推理、合规 JSON 输出、逐行安全审计（均属 G3+，未授权未执行）。

## 9. 缺陷清单与最小修正建议

**BLOCKER：0。MAJOR：0。**

| # | 级别 | 位置 | 问题 | 影响 | 最小修正 |
|---|---|---|---|---|---|
| MINOR-1 | MINOR | 报告 §3.3 | `vision_utils.py` 的 `find_spec("decord")` 行号引为 `:333`，本地实测为 **`:334`**（疑沿用 06A 历史行号而非本地复测；发现本身为真） | 不承重（该行为已独立证实） | 更正为 `:334` |
| MINOR-2 | MINOR | 报告 §3.2 | 8 个自定义代码文件字节合计写为 **146,608 B**；逐文件实际合计为 **148,696 B**（487+9,699+2,049+26,514+10,095+50,552+27,232+22,068，本评审独立求和），差 2,088 B | 不承重（逐文件大小/哈希全部正确；该合计仅为规模描述） | 更正为 148,696 B |

| # | 级别 | 内容 |
|---|---|---|
| NOTE-1 | NOTE | §2 行 3 的 GPU/显存/bf16 实测值为执行方声明（本评审依授权未复测 nvidia-smi/torch） |
| NOTE-2 | NOTE | `vision_utils.py` 的 `Image.open` 实有 4 处（`:121/:123/:127/:130`），报告引 3 处（`:123/:127/:130`）；`:121` 属 `:119` 已标注的 http 分支，属准确子集，非误述 |
| NOTE-3 | NOTE | Git 基线中出现的 `docs/M1-VLN-REAL-MODEL-04A_READINESS_CHECK.md`（12:22）为 04B 之前的独立 04A 任务产物，不在本评审范围；04B 的起始状态 69 已如实将其计入，链条自洽 |

**两项 MINOR 均为记录性数字/行号瑕疵，不触发任何重做；建议在下一次文档修订中一并更正。**

---

## 10. 停止声明

本评审到此停止：未加载模型、未执行自定义代码、未启用 `trust_remote_code`、未推理、未启动
Host/Runtime/Capability、未调用 `parking.move`、未选择 `chat_template.jinja` 版本、未启动
G4/G5、无 Git 写操作、未触碰 `Agent-Kernel/`。唯一写入为本评审报告（新建，写入前已确认目标
路径不存在）。

**结论：M1-VLN-REAL-MODEL-04B 的阶段 A（15 文件补齐）与阶段门状态有充分、可独立复核的证据
支持；G3 的 `BLOCKED` 是授权门的正确使用。剩余负责人决策点：(1) 是否批准
`trust_remote_code` 执行 8 个自定义文件；(2) `chat_template.jinja` 版本选择。**

---

*评审结束。*
