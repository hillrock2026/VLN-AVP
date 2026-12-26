# M1-VLN-REAL-MODEL-05A — GLM-5.3 独立复审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-05A 只读核查报告.txt`（DeepSeek，真实模型最小推理前只读核查，11,835 B，2026-10-16 14:35）
- 评审任务：`M1-VLN-REAL-MODEL-05A-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-05A 只读核查报告_REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁定

**`REJECTED`（不作为负责人准入决策依据接受；技术核对内容大部分经独立复核实属，拒绝理由集中于未披露的执行状态与方案缺陷，可经澄清与修订后重审）**

| 分项 | 结论 |
|---|---|
| 报告中的代码/资产/风险技术事实 | 大部分 `VERIFIED`（本评审逐一复核通过，见 §3–§7） |
| 报告作为"推理前准入核查"的完整性 | **不成立**——存在与其前提直接冲突、且未披露的真实执行事件与**仍在运行的推理服务**（§8，决定性发现） |
| 报告"本轮未执行"边界声明 | 若 13:03–14:25 事件属于其会话则 `CONTRADICTED`；归属待负责人澄清（报告未声明执行时间窗口，本身即缺陷） |
| 推荐烟雾脚本可执行性 | **不成立**——按报告原样调用必然在加载前抛 `ModelCallError`（§9） |

**缺陷计数：BLOCKER 1 / MAJOR 1 / MINOR 3 / NOTE 5。**

---

## 2. 评审方式、实际读取材料与只读声明

**实际读取/检查：** 被评审报告全文；`src/vln/vlm/zdtaichu_backend.py`、`zdtaichu_client.py`、`model_client.py`、`vlm/__init__.py`、`intent/__init__.py` 关键区（本评审者前序会话已全文直读，本次复核锚点）；`/home/gaosong/models/ZDTaichu5.0-9B/`（21 文件、模板/generation_config/custom code 文本检查、`processing.py`/`modeling.py`/`vision_utils.py` 锚点 grep）；`/tmp/zdt-verify/`（15 文件哈希比对）；`/tmp/vln-02c-source-trust/ms-files.json`、`/tmp/vln-04b/fetch15.sh`（模板身份链）；`.gitignore` + `git check-ignore`；transformers 5.3.0 安装目录（models/ 计数与检索）；**取证检查**：`~/.cache/huggingface/modules/`（全递归 mtime + 哈希）、`~/zd_load_test.py`、`~/zd_load.log`、`~/taichu_server/`（server.py/README/start.sh/stop.sh/status.sh/server.log/server.pid）、`crontab -l`、`ps`。

**只读声明：** 零网络请求；未执行任何 Python/模型代码（仅文本读取、grep、sha256sum、ps/crontab -l）；未停止或影响运行中的服务；未修改任何文件；未执行 Git 写操作。唯一写入为本报告。

---

## 3. 报告事实与证据质量（评审项 A）——大部分核验通过

以下主张经本评审独立复核**成立**：

- **Git 状态**：HEAD/分支/stash、8 个已跟踪修改清单 ✓；`.gitignore` 风险披露**属实且有价值**（`git check-ignore Agent-Kernel/` → 未忽略，`?? Agent-Kernel/` 在状态中，"任何 `git add -A` 会将其计入暂存区"的警告正确）。
- **适配器锚点**：`load_zdtaichu_runtime:113`、`ZDTaichuBackend:269`、`ZDTaichuModelClient:154`、`parse_model_output:138`、调用链 `:298/:313-317/:243/:326`、`pipeline.py:93/:218` ✓。
- **`python -B` 导入纯净性声明**：本评审以导入图静态复核——`vln/__init__.py` 无导入、`vlm/__init__.py` 仅导入 `model_client`/`zdtaichu_backend`/`zdtaichu_client`（三者顶层均无 torch/transformers/PIL，PIL 为函数内延迟）→ **静态成立**（本评审未执行导入，运行时声明为执行方自述）。
- **环境版本**：vln-zdtaichu Python 3.13.16、torch 2.10.0+cu129、transformers 5.3.0、torchvision 0.25.0+cu129、accelerate 1.15.0、timm 1.0.30、numpy 2.5.2、Pillow 12.3.0、safetensors 0.8.0、requests 2.34.2、tokenizers 0.22.2、packaging 26.3——全部与 02B 评审时 dist-info 目录名一致 ✓；base 3.13.5 无 transformers ✓。
- **原生支持缺失**：`transformers/models/` **恰 435 个目录**（报告数字精确）、`zdtaichu/cradio` 零命中、`models/qwen3_5` 存在（`modeling.py` 依赖）✓。
- **auto_map 与 8 文件执行面**：5 项映射逐字一致 ✓；依赖图核验：`__init__.py` 导入全部 4 模块 ✓、`configuration.py→cradio_config` ✓、`modeling.py→cradio_model` + **`:217 Qwen3_5ForCausalLM(config.llm_config)` 内存构造、全文件无 `from_pretrained`** ✓、`processing.py:480` 惰性 `vision_utils.process_vision_info` ✓——"可达执行面 = 8 个 .py"成立（静态）。
- **R2/R3 扫描**：8 文件对完整模式（含 `shutil`）零命中 ✓；`vision_utils` 的 `:257 import decord`/`:295 torchvision.io`/`:339 os.getenv` 命中 ✓（`:333`→实际 `:334`，见 MINOR-2）。
- **模板身份链**：本地 7,757 B `d2cb9a57…dffb0` = 02C `ms-files.json` = `fetch15.sh` CT 常量 ✓；`/tmp/zdt-verify`（创建于 **10-15 21:13**，早于全部 REAL-MODEL 任务 → 05A"未联网下载"不被推翻）14 文件哈希**全部相同**、仅模板 DIFF（HF 侧全哈希 `a4aee8afcf2e0711…` 与报告一致）——本评审独立复现 ✓。
- **R4/R6**：本地模板 `:147-153` 存在 `enable_thinking` 条件分支（未定义 → `<think>\n` 开启）✓ 直接文本证实；`processing.py:488-493` 的 `apply_chat_template` 不透传 `enable_thinking` ✓ 直接证实；`generation_config.json` `do_sample=true/top_k=20/top_p=0.95` ✓。

**证据分级评价**：报告大体区分了实测/静态/历史（R 表标注、模板节明确"内容身份确认但依赖缓存元数据、未联网核验"）——分级实践良好。

---

## 4. `trust_remote_code` 执行边界（评审项 B）——成立，但有一处遗漏

- R1 判定（纯文本不可达网络路径）**成立**：`_reject_untrusted_image`（`:158-176`，`_build_messages:201` 调用）拒绝 `str`/`bytes`，纯文本 → `images=()` → `vision_utils:119 requests.get` 分支不可达。报告正确未把"存在 requests.get"当成"必然联网"，也未把适配器拒绝当成"全部无副作用"。
- 遗漏（MINOR-3）：`processing.py:424` 的 `from_messages` 签名虽含 `**kwargs`，但 `:488-493` 的 `apply_chat_template` 调用**不转发任何 kwargs**——即 VLN 适配器路径**没有可用的 thinking 关闭通道**；而 `~/taichu_server/server.py:180-183` 的注释与实现实证"transformers 5.3 静默忽略 `chat_template_kwargs`，必须直传 `enable_thinking`（经 tokenizer 级调用）"。05A 的 R4 决策菜单（"关闭 thinking vs 剥离"）缺此关键事实：**"关闭"在现有 from_messages 路径上并非现成可用**。

## 5. 模型寻址与本地离线加载（评审项 C）——判断准确，一处措辞过强

- R5 成立：默认 `MODEL_ID/REVISION`（HF）+ 本机无 HF hub 缓存 + 本地资产为 MS revision——默认参数不可用、应显式传本地目录 ✓（`model_id`/`revision`/`trust_remote_code` 确经 `:141-154` 传入两个 `from_pretrained`）；`revision=None` 对本地目录适配（transformers 对本地路径忽略 revision）✓；本地路径本身即不走 hub 解析，`HF_HUB_OFFLINE=1` 作为附加保险恰当。
- **MINOR-1**：报告称该变量"使**任何**意外网络请求立即失败"——过强。`HF_HUB_OFFLINE` 仅约束 huggingface_hub 解析路径，不约束任意网络代码（如自定义代码中的 `requests.get`；该路径虽经 R1 排除，但表述应限定范围）。

## 6. 模板与 thinking（评审项 D）/ 采样参数（评审项 E）/ 解析标准（评审项 F）

- D：内容身份 vs 来源真实性的区分准确（无仓库签名背书的限定诚实）；本阶段**无需**改模板或重下文件（报告立场正确）；冲突**真实存在**（现已有直接实证：`~/zd_load.log` 的 PROMPT 以 `<think>\n` 结尾且输出为思考式文本——见 §8）；"加载/生成成功"与"解析成功"在脚本中已分开记录 ✓。
- E：`do_sample=False` 与 `max_new_tokens` 经 `generate(**inputs, ...)` 显式传入（`:313-317`），显式 kwargs 覆盖 `generation_config` 默认 ✓；1024 有界（首跑可再收紧，见 NOTE）。`~/zd_load.log` 亦实证显式 `do_sample=False` 下 `top_p/top_k` 被忽略的警告。
- F：解析器无需改动即可接受合规输出、fail-closed、拒绝时保留原始输出——报告立场正确；无任何诱导伪造/修补/放宽的建议 ✓。

## 7. 脚本审查（评审项 G）——存在必然失败的调用（MAJOR-1）

报告推荐脚本的核心调用：

```python
raw = backend.generate(PreparedObservation(text=""), "")
```

按 `zdtaichu_backend.py:204-206`（本评审直读）：

```python
parts = [part for part in (text, instruction) if part]
if not parts and not content:
    raise ModelCallError("empty ZDTaichu input: no text and no images")
```

空 text + 空指令 → `parts=[]`、`content=[]` → **必然在运行时工厂调用之前抛 `ModelCallError`**。脚本按原样**无法完成其唯一目的**（虽属 fail-safe 方向：先于自定义代码执行而失败）。最小修订：改用非空观测与指令（04B 报告 §3.4 的脚本形态即正确）。其余项（导入路径与导出一致 ✓、`runtime_factory` 参数与签名一致 ✓、`python -B` 保护范围描述准确 ✓、不触 IPC/Host ✓）。

---

## 8. 决定性发现：未披露的真实执行事件与运行中的推理服务（BLOCKER-1）

本评审在工作区外发现以下**物理证据链**（全部只读取证）：

| 时间（10-16） | 证据 | 事实 |
|---|---|---|
| 13:03:22–25 | `~/.cache/huggingface/modules/transformers_modules/ZDTaichu5_dot_0_hyphen_9B/`（全递归 mtime；7 个 .py 哈希与本地资产**逐字相同** + 0 字节 `__init__` 桩 + `__pycache__`） | transformers `trust_remote_code` 动态模块复制 + **实际导入执行**了 8 个自定义文件中的 7 个（configuration/cradio_config/processing/vision_utils/image_processing/modeling/cradio_model） |
| ~13:03 | `~/zd_load_test.py` + `~/zd_load.log` | **一次完整的真实加载与生成已经发生**：本地目录 + `trust_remote_code=True`、818 张量 9.6s 加载、双卡 device_map、bf16、`max_new_tokens=64, do_sample=False` 生成成功（输出为思考式中文文本；PROMPT 以 `<think>\n` 结尾——**R4 冲突的实证**）；`ALL_OK` |
| 13:08 / 13:26 / 13:55–13:57 | `~/taichu_server/`（server.py 20KB、start/stop/status.sh、README、server.pid） | **OpenAI 兼容推理服务**：从本地模型目录加载（bf16、device_map auto、约 13GB+9GB 双卡）、支持多模态与 `enable_thinking` 开关 |
| **此刻** | `ps -p 3425359`：`vln-zdtaichu/bin/python server.py`，13:55 启动，仍在运行 | **服务当前存活** |
| 至 ≥14:25 | `server.log` 尾部多条 `10.64.29.182 - POST /v1/chat/completions 200 OK` | **外部地址已成功发起真实推理请求** |
| — | `crontab -l`：`@reboot sleep 25 && bash …/start.sh` | **开机自启持久化**；README 另含明文 API 密钥（本报告不重复其值） |

**与被评审报告的关系：**

1. 05A 的整体前提是"真实模型最小推理**前**"的准入核查（G3/G4 未授权、任何自定义代码从未执行）。上述证据表明：**`trust_remote_code` 执行、完整加载与真实生成（含对外服务与外部流量）在报告落盘（14:35）之前已经发生**——报告对此**只字未提**。
2. 报告 R5 仅称"`~/.cache/huggingface/hub` 不存在"（该时点属实——只有 `modules/` 存在），但**未披露 `modules/` 缓存的存在**；报告"未测量项：显存占用（本轮未加载）"与 `~/zd_load.log` 中已有的实测值并存。
3. 报告"本轮明确未执行：未加载模型、未调用 from_pretrained()、未导入任何模型仓库自定义 Python 模块、未产生任何真实推理输出、未创建任何文件"——**若 13:03–14:25 事件属于其会话**（报告未声明执行时间窗口，13:03 距报告落盘 92 分钟，时间上可能重叠），则上述声明与物理证据**直接矛盾（`CONTRADICTED`）**；若属其他行为主体（如负责人自行部署），则报告构成**重大事实遗漏**——作为准入决策文件同样不成立。
4. **归属无法由文件系统证据单独裁定**，须由负责人澄清。无论归属如何：一份宣称"推理前"的准入核查，遗漏了仍在运行的推理服务、已存在的 trust_remote_code 执行缓存与已成功的加载/生成日志（均为其自称的只读检查范围内可发现之物），**不足以支持负责人决策**。

---

## 9. 负责人决策事项（三类）

### 9.1 真实推理（准入流程意义上）前必须解决

1. **澄清 13:03–14:25 执行事件的归属与授权状态**（BLOCKER-1）：谁执行了 `zd_load_test.py`、谁部署并启动了 `taichu_server`（含 `@reboot` 与 API 密钥）？是否属于既有授权？——这直接决定 G3/G4"从未执行"前提是否成立，以及后续准入文件如何措辞。
2. **决定运行中服务的处置**（继续保留为共享基础设施并补授权记录，或停止）：其占用约 22GB 显存（使 04B 时代"空闲 23.0/22.1 GiB"失效）、明文密钥与对外暴露属安全事项（超出本评审范围的治理由负责人处置，但不影响本裁定）。
3. **`chat_template.jinja` 版本二选一**（B-5，未关闭）。
4. **thinking 处置决策的补充事实**：`from_messages` 不转发 `enable_thinking`（§4）——"关闭 thinking"需 tokenizer 级直传（服务器路径已实证可行）或模板/适配器侧变更（后者需另行授权）；请负责人基于此重看 05A 的"关闭 vs 剥离"菜单。
5. **修正烟雾脚本输入**（非空观测与指令；可顺带收紧首跑 `max_new_tokens`）。

### 9.2 可在首次受控推理后再处理

输出是否通过严格解析（现已有非受控证据表明默认输出含思考文本）；可观测性（token 数/截断）；复现性细节。

### 9.3 报告中不应过度解读的事项

"使任何意外网络请求立即失败"（MINOR-1）；`python -B` 声明为运行时自述（静态已支持）；CUDA/显存数值为执行方自述；`/tmp/zdt-verify` 的"docs 记录为 HF 副本"出处未指明具体文档（mtime 与哈希比对支持其为 HF 固定 revision 副本，本评审已独立复现比对结果）。

---

## 10. 缺陷分级清单

| # | 级别 | 位置 | 问题 | 对准入判断的影响 | 最小修正 |
|---|---|---|---|---|---|
| BLOCKER-1 | BLOCKER | 报告整体前提/边界声明 vs §8 证据链 | 未披露 13:03 起已发生的 trust_remote_code 执行、完整加载/生成、及**仍在运行**的推理服务（含外部流量与自启）；报告未声明自身执行窗口致归属无法自证 | 报告作为"推理前"准入依据不成立；负责人在不知情下决策的风险直接成立 | 澄清归属；修订报告补披露并重定义"首次受控推理"基线；重审 |
| MAJOR-1 | MAJOR | 报告"推荐的最小文本推理方案" | `generate(PreparedObservation(text=""), "")` 必然触发 `zdtaichu_backend.py:204-206` 空输入异常，先于加载失败 | 核心建议不可执行（fail-safe 方向） | 改用非空观测/指令（参照 04B §3.4） |
| MINOR-1 | MINOR | 方案要点 | `HF_HUB_OFFLINE=1` 保护范围表述过强（仅 HF hub 路径） | 误导运行边界认知 | 限定表述 |
| MINOR-2 | MINOR | 多处 | 行号引用 cluster：`agent_intent.py:157`（REQUIRED_FIELDS 实为 `:56`，`:157` 是类定义）、`zdtaichu_client.py:116`（isinstance 实为 `:132`）、`vision_utils.py:333`（实为 `:334`）、签名"，，"笔误 | 不承重 | 更正 |
| MINOR-3 | MINOR | R4 | 未发现 `from_messages` 吞掉 `**kwargs`、`apply_chat_template` 不透传 `enable_thinking`——决策菜单缺关键事实 | 影响"关闭 thinking"选项的可行性评估 | 补充该事实与服务器侧实证 |

| NOTE | 内容 |
|---|---|
| NOTE-1 | `trust_remote_code` 执行会在 `~/.cache/huggingface/modules/` 写入副本（未提及；现已因 13:03 事件实际存在） |
| NOTE-2 | 报告环境表的 GPU 数值为自述；当前双卡约 22GB 被运行中服务占用，历史"空闲"数字已失效 |
| NOTE-3 | `.gitignore`/Agent-Kernel 暂存风险披露——**核实为真且有价值的既有风险警示**（值得肯定） |
| NOTE-4 | `/tmp/zdt-verify` 的 14 文件哈希一致 + 模板差异，本评审已独立复现（比对结论可信） |
| NOTE-5 | 服务器 README 明文 API 密钥与外部网段访问——环境安全事项，登记供负责人处置，不改变本裁定 |

---

## 11. 范围与工作区声明

- 本报告仅评审 `M1-VLN-REAL-MODEL-05A`；未评审 VLN-AVP 整体方案、Agent-Kernel 治理、06/07/08 阶段设计；未开展全仓库安全审计。
- 全程只读：零网络请求、未执行任何 Python/模型代码、未停止/影响运行中的服务（仅 `ps`/读文件/`crontab -l` 观察）、未修改任何既有文件、未执行 Git 写操作、未触碰 `Agent-Kernel/`。
- 唯一写入为本报告（新建，写入前已确认目标路径不存在）。
- 归属判定、服务处置、密钥治理、`chat_template` 版本与 thinking 方案均为负责人决策，本评审未代作任何决定。

**结论：05A 报告的技术核对内容大部分经独立复核实属（含多处高质量发现），但作为"真实推理前"的准入文件，其未披露此前已发生的真实执行与仍在运行的服务，且核心建议脚本必然失败——裁定 `REJECTED`，待 BLOCKER-1 澄清与修订后可重审。**

---

*评审结束。评审者到此停止，不启动任何后续任务。*
