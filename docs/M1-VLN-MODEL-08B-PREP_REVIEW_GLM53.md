# M1-VLN-MODEL-08B-PREP 独立评审报告（GLM-5.3）

**评审对象**：`docs/M1-VLN-MODEL-08B-PREP_REPORT.md`（DeepSeek 提交，报告自评 `ACCEPTED_WITH_NOTES`）

**评审性质**：实施后、限定范围、只读独立评审。评审对象是 08B-PREP 任务（真实推理前置核验与最小执行方案）及其交付报告；不评审 VLN-AVP 整体架构、Agent-Kernel、08A 全部内容或 08B 执行本身。

**评审时间**：2026-10-15（工作区本地时间）

---

## 1. 最终裁决

### `ACCEPTED_WITH_NOTES`

**存在 1 项必须修订项**（记录项⑥ token 数的可行性未如实标注，见 §4.1），但它是**局部的、一句话级的设计修正**：不推翻报告任何主结论、不影响证据可信度、不阻断负责人决策、不阻断 08B0（依赖与资产准备）——仅须在 **08B-1 执行方案定稿前**修订。除此之外未发现实质问题：模型调用契约的独立核验证据（16 个 pin revision 文件副本）经本评审逐哈希、逐行号复核**全部属实**，这使 08A 遗留的 R4（模型侧契约未经独立复核）在**静态源码层面**确实被消除。

**再次强调（按任务书要求）**：本裁决只表示 PREP 报告可用于负责人决策，**不代表批准**依赖安装、模型下载、`trust_remote_code` 执行或真实推理——该报告自身的 G1–G7 授权清单全部为"未批准"，本评审维持该状态。

---

## 2. 实际核查的文件与操作

### 2.1 本评审具备的能力与执行的操作（全部只读）

- **工作区基线**：`git rev-parse HEAD`（`main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`，与报告一致）；`git status --short` 计数（8 已跟踪修改 / 排除报告后 42 未跟踪，与报告一致）；**状态哈希重算**：排除 PREP 报告行后的 SHA-256 = `7feb31ee0e1c0bb9f8f174511d14fd6982c5ef2bef51f38ca874cd0d0fc1276e`，与报告 §2 **逐字一致**——证明基线快照真实取自报告创建之前，且除新增报告外无任何文件被改动。
- **`/tmp/zdt-verify/` 证据副本独立复核**（本次评审最关键的核查）：目录存在（mtime 21:13–21:14，先于报告 21:16）；**16 个文件的全部 SHA-256 前缀与报告 §9 表格逐字一致**（本评审逐一重算）；`config.json` 完整哈希前缀 `02c340502872ebe9…` 与 06A 历史报告独立记录的完整值一致（跨报告交叉验证）；目录中**无** `.safetensors`、**无** `tokenizer.json`——与"未下载权重与二进制 Processor 资产"的声明一致。
- **源码行号逐点复核**（对照 `/tmp/zdt-verify/` 副本）：`processing.py` 的 `from_messages` 签名、`apply_chat_template` 调用（只传 `tokenize/add_generation_prompt/add_vision_id`，`**kwargs` 转发 `self(...)`）、`batch_decode` 转发、`model_input_names`；`chat_template.jinja:147-153` 的 `enable_thinking` 条件分支；`vision_utils.py` 的 `fetch_image` 全部分支与 `requests.get(..., timeout=30)`、`find_spec("decord")`、`os.getenv("TAICHU_VIDEO_READER")`；`modeling.py` 的 `_MIN_TRANSFORMERS="5.3.0"`、`Qwen3_5ForCausalLM` 延迟导入、双 `assert`、类定义、`AutoModel` 死导入；`cradio_model.py:372-373` 的 `MethodType` 实例级 monkeypatch 与 `:544` 的 `setattr`；`README.md:451` 官方安装行与 `:486-491` 生成示例；`generation_config.json` 全部键值；`tokenizer_config.json` 声明的特殊 token 集合；`processor_config.json`/`preprocessor_config.json` 图像参数；`model.safetensors.index.json` 的 `total_size=19588395036`；`tree.json` 42 项、其中 8 个 `.py`。
- **风险模式独立重扫**：对 8 个 `.py` 检索 `subprocess/os.system/os.popen/eval(/exec(/__import__/torch.load/from_pretrained/hf_hub_download/snapshot_download/pickle/shutil./tempfile/os.environ[` —— **零命中**，与报告 §4"未命中"声明一致。
- **本仓库源码**：`src/vln/vlm/zdtaichu_client.py` 全文读取（本评审新增）；`zdtaichu_backend.py`、`model_output.py`、`agent_intent.py`、`pipeline.py`、`app.py`、`__main__.py`、`request_builder.py` 沿用上一轮 08A 评审已完成的逐行核实（期间工作区无变化，由状态哈希一致性证明）。
- **环境只读复核**：base Python 3.13.5、`/home` 可用 1.2 T、`/` 可用 14 G、08A 报告 31151 B——均与报告一致（GPU/`vln-zdtaichu` 环境已在上一轮复核，本轮未重复）。

### 2.2 无法独立复核、仅能与报告陈述核对一致的事项

- DeepSeek 会话中的 HF/GitHub API 调用本身（`gated=false`、`lastModified`、GitHub HEAD 日期等元信息）：本评审未重新联网取数，以 `/tmp/zdt-verify/` 副本 + `config.json` 哈希与 06A 交叉一致作为间接支撑，标记为**与报告一致但未独立复取**。
- 连通性探测结果（`hf-mirror.com` 200、`huggingface.co` 直连 000 等）：时点性观察，未复测。
- 一切运行期行为（模型能否加载、`generate` 实际行为）：按设计未验证，报告亦如实如此标注。

### 2.3 本评审未执行的操作

未修改任何现有文件；未安装/卸载依赖；未下载权重或 Processor 二进制资产（未新增任何网络请求）；未加载模型、未推理、未执行 `trust_remote_code` 代码；未调用 Host；未执行 Git 写操作。唯一写入为本评审报告（写入前确认目标文件不存在）。

---

## 3. A–E 五方面审查结果

### A. 固定 revision 与证据等级 — `CONFIRMED`

**核查结果**：

1. **两仓库 revision 区分正确**：模型仓库 `TaichuAI/ZDTaichu5.0-9B` @ `bc125a98…`（权重/config/自定义代码）与 GitHub 代码仓库 @ `10dad434…`（仅 README/docs）分别列出；本仓库常量 `zdtaichu_backend.py:60,64` 与模型仓库 ID/revision 一致（上轮已核）。tree 42 项、8 个 `.py` 的清单经 `tree.json` 独立确认。
2. **`from_messages` 签名与 `enable_thinking` 传递方式**：报告 B1–B5 与源码**逐字一致**——签名 `(self, messages, return_tensors="pt", add_vision_id=True, **kwargs)`；`apply_chat_template` 只接收 `tokenize/add_generation_prompt/add_vision_id`，`**kwargs` 转发到 Processor `__call__` 而非聊天模板；模板 `{% if enable_thinking is defined and enable_thinking is false %}` → `<think>\n\n</think>\n\n`，否则 `<think>\n`；`from_messages` 不透传 → 默认思考开启。这比 08A（仅 06A 转述）升级为**本会话源码直读**，证据等级标注 `[已独立核实]` 成立。
3. **图像路径**：`fetch_image` 分支结构逐行核实（PIL 直用无网络 / `http(s)://` → `requests.get(timeout=30)` / `file://` / base64 / 本地路径）；B7 图像参数（512/12/256/thumbnail/channels_first）在两配置文件中核实。
4. **生成/切片/解码契约**：README `:486-491` 与报告 B9–B11 逐句一致；适配器实现同构（上轮已核 `zdtaichu_backend.py:298,305,313-317,323,326`）。
5. **generation_config 与显式参数的区别**：B12 键值全部核实（`do_sample=true` 等）；报告明确适配器仅显式传 `max_new_tokens/do_sample`，与源码一致。
6. **8 个自定义文件清单**：`tree.json` 确认 8 个 `.py`（含 `__init__.py`，487 B，仅 re-export）。06A 正文确以"7 个"列出（无 `__init__.py`）——PREP 的更正**属实且必要**（`trust_remote_code` 执行面应含 `__init__.py`）。
7. **JSON/结构化输出**：B15 表述为"未见任何……（'未见'而非'不存在'）"——本评审独立检索 README/`generation_config.json`/`config.json` 确无相关键与用法。措辞正确，未把缺乏证据升级为能力不存在。
8. **静态/运行期边界**：§3 末尾明确"证明源码怎么调用，不证明模型真实输出"——区分准确。`<think>` token 身份未决（`tokenizer_config.json` 确未声明该 token，Y1 处置得当）。

### B. 自定义代码审查充分性 — `CONFIRMED`

**核查结果**：

1. **风险扫描真实性**：本评审独立重扫 8 文件，全部阳性命中（`requests.get` @ `vision_utils.py:119`、`Image.open` ×4、`find_spec("decord")`、`os.getenv`、`MethodType` monkeypatch、`setattr`、`AutoModel` 死导入）位置与性质与报告逐一吻合；全部阴性模式确认为零命中。
2. **未全量审计的如实披露**：`modeling.py`(1109 行)/`cradio_model.py`(699 行) 仅风险模式扫描、未逐行——已明示；`Qwen3_5ForCausalLM` 属外部 `transformers` 信任边界——已明示（`modeling.py:79-90` 延迟导入核实）；`tokenizer.json` 未获取——已明示。
3. **适配器封堵是否足以证明 PIL 路径不触发网络访问**：**是，且为结构性成立**，非仅断言——`fetch_image` 的网络分支仅当 `ele["image"]` 为以 `http(s)://` 开头的**字符串**时可达；适配器 `_build_messages` 前置拒绝一切 `str`（含 URL/路径）与 `bytes`（`zdtaichu_backend.py:158-176`，上轮已核）；非 PIL 的非字符串对象（如 `Path`、ndarray）在 `image.startswith(...)` 处抛 `AttributeError` 而失败关闭，同样不产生网络访问。预定实验（内存 PIL 对象）落在 `isinstance(image, Image.Image)` 直用分支，无网络。
4. **报告未把静态扫描等同于执行安全**：§4 结论明文"本审查结果不等于批准执行 `trust_remote_code`"。

**本评审的明确裁决**（按任务书要求）：

- **足以支持批准后续依赖准备（G1）？是。** 安装 torch/transformers 等不执行模型自定义代码；静态契约核验已确认版本约束与调用面，风险扫描已覆盖安装后仍不触发的边界。
- **足以批准 `trust_remote_code` 执行（G4）？否。** 报告自身亦如此裁定（G3 未完成）。最小补齐范围（与报告 G3/Y4 一致，本评审确认无遗漏的关键项）：`modeling.py` 逐行审计（重点 `prepare_inputs_for_generation`、`_prepare_position_ids_for_generation` 的 M-RoPE 正确性——影响输出正确性）；`cradio_model.py` 逐行审计（含两处实例级 monkeypatch 的行为影响）；下载资产后对 `tokenizer.json` 的 `added_tokens`/`<think>` token 身份核验；`processing.py`/`image_processing.py` 的全量通读（合计 <800 行，契约核验已覆盖大部分）。
- **静态审查通过 ≠ 真实执行安全已被证明**——报告已遵守，本评审维持。

### C. 依赖、模型资产与环境方案 — `CONFIRMED`

**核查结果**：

1. **版本约束一致性**：官方安装行 `transformers==5.3.0 torch==2.10.0 torchvision==0.25.0 accelerate timm`（README:451，逐字核实）与 `transformers>=5.3.0` 源码硬断言（`modeling.py:77,178-184`，核实）一致；报告另补 `Pillow`/`numpy`——`image_processing.py` 导入 PIL/torchvision、`processing.py` 导入 numpy（核实），补充正确。
2. **硬件 ≠ 软件可运行**：五种状态表（①硬件是/②依赖否/③资产否/④加载未验证/⑤推理未验证）严格区分，未见等同。磁盘 1.2 T 可用、权重 18.24 GiB（`total_size=19588395036` 核实）。
3. **资产方案**：pin revision + `model.safetensors.index.json` 校验 + 来源限 `hf-mirror.com` + 建议采信 ModelScope 逐文件 SHA-256（Y3）——方案明确、可执行。
4. **分别授权**：G1（依赖）与 G2（资产）各自独立未批准——符合任务书要求。
5. **在现有环境内准备**：G1 明确"先在 `vln-zdtaichu` 内安装并保留 `pip freeze` 快照以便回退"——不新建环境、不动其他项目，符合偏好。
6. **未把未验证的组合猜测为兼容**：报告未声称 torch 2.10.0+cu129 与 Python 3.13.16 cp313 wheel 必然可安装/可运行；②状态为"否"。运行时组合留待 08B0 冒烟——定位正确。

非阻断备注 N2（见 §4.2）：cu129 wheel 的具体来源（如 `download.pytorch.org/whl/cu129` 索引）与 cp313 可用性应在 08B0 执行单中先固定，报告未落到该粒度（不构成错误，因其未声称已确定）。

### D. 最小真实单轮推理方案与 Host 零调用 — `CONFIRMED_WITH_SCOPE_LIMIT`

**核查结果**：

1. **直接调用 `backend.generate` 是否确实避开 Host 路径？是（结构性）。** `ZDTaichuBackend.generate`（`zdtaichu_backend.py:290-332`）不触及 pipeline/`build_request`/`HostClient`/IPC；`parse_model_output` 为纯函数。报告推荐的"只调 backend + parser"方式**物理上无 Host 路径**；备选的 fail-if-called spy 注入缝（`app.py:84-114`、`pipeline.py:59-98`）确实存在。G7"方案已就绪"成立。
2. **token 数能否经当前适配器接口可靠获得？——不能，报告未标注（必须修订项 R-1）。** 本评审核实：`ZDTaichuModelClient.generate -> str`（`zdtaichu_client.py:183-207`，且强制 `type(raw_text) is str`）、`ZDTaichuBackend.generate -> str`（`_first_decoded_text`），接口**不暴露** `output_ids` 或任何 token 计数。因此记录项⑥"生成的 token 数"在"不改代码"（G6）约束下**无法按字面执行**。最小修订：将⑥改标为"当前接口不可直接获得"——以"对原始输出字符串用 Processor tokenizer 重编码的**近似**计数（标注近似性与 `skip_special_tokens` 导致的偏差）+ 字符长度 + 截断特征（JSON 是否完整闭合）"替代，或经独立批准的后续接口变更再取真值。此项**须在 08B-1 执行方案定稿前修订**，但不影响本报告其余设计。
3. **"含 thinking 且被拒绝 = 实验通过"的判据是否准确？是。** 实验目的是观察真实输出格式并验证失败关闭：输出含 thinking 包装 → parser 拒绝 → Host 零调用，正是"失败关闭得到真实模型实例验证"；同时 X5 保留"冲突未裁定"，未把实验通过混同于契约支持。与第 1 行"纯 JSON 接受 = 单例成功"的区分一致。
4. **单次合法 JSON ≠ 可靠支持**：§6.3 第 1 行明文"记录为单例成功；仍不得推定可靠支持"——准确。
5. **其余设计要素**：内存 PIL 输入（适配器拒绝 str/bytes，核实）；pin revision 经现有 `load_zdtaichu_runtime` 不改代码（`zdtaichu_backend.py:113-155`，核实）；显式 JSON 格式指令（针对 08A R3 缺口，`__main__.py:76` 默认指令无格式要求的事实核实）；`max_new_tokens=1024/do_sample=False` 定位为初始诊断、截断只记录不顺手调参；禁止放宽 parser/猜测动作——全部与实际接口一致。

### E. 当前裁决和下一阶段建议 — `CONFIRMED`

1. **08B-PREP 是否完成？是。** 任务的交付（独立核验模型契约、自定义代码清单与风险扫描、依赖/资产/环境现状、最小实验方案、逐项授权清单）全部在场且经本评审核实；遗留项均以 G/X/Y 编号如实追踪。
2. **报告是否足以支撑负责人决策？是。** 证据等级、三状态区分、授权边界、下一步最小范围（08B0 → 08B1）清晰可执行。
3. **必须修订项**：仅 R-1（§4.1），局部且不阻断 08B0。
4. **授权状态**：依赖安装（G1）、模型资产获取（G2）、`trust_remote_code` 执行（G4）、真实推理（G5）**全部未批准**；本评审亦不构成任何批准。
5. **下一步最小任务**：`M1-VLN-MODEL-08B0`（单独授权下 G1+G2：安装 + `pip check`/import 冒烟 + 资产获取与校验；Processor-only 加载须待 G4；不加载权重、不 `generate()`、不触 Host）→ 随后 `08B-1`（G5 授权下的单轮受控观察，含 R-1 修订后的记录清单）。报告 §8.3 的排序合理，本评审无异议。

**三种状态的分别回答**（不得合并）：

| 状态 | 判断 |
|---|---|
| 方案已准备 | **是**（实验设计、依赖清单、资产方案、授权清单、停止条件齐备；R-1 为定稿前微调） |
| 执行前置已满足 | **否**（依赖未装、资产未取、逐行审计未完成、G1–G5 均未批准） |
| 真实推理已成功 | **否**（未加载、未推理；任何静态/伪造证据均未被称为真实推理） |

---

## 4. 必须修订项与非阻断备注

### 4.1 必须修订项（1 项）

- **R-1（§6.2 记录项⑥）**：**"生成的 token 数"不可经现有适配器接口获得。** 原文将⑥列为记录项（"判断是否触及 1024 上限、有无截断"），但 `ZDTaichuModelClient.generate` 与 `ZDTaichuBackend.generate` 均只返回 `str`，不暴露 `output_ids`/token 计数；在 G6"不改代码"约束下该记录项无法按字面执行。**最小修订**：将⑥标注为"当前接口不可直接获得"，以近似手段替代（Processor tokenizer 对原始输出重编码计数，明确标注为近似且受 `skip_special_tokens=True` 影响；辅以字符长度与 JSON 完整性作为截断特征）；如需真值，须按 G6 另立批准的接口变更。**时限**：08B-1 执行方案定稿前。**不阻断**：本报告的采纳、08B0、负责人决策。

### 4.2 非阻断备注

- **N1（§9/§10 落盘计数）**：`/tmp/zdt-verify/` 实有 18 个文件——§9 表列 16 个之外还有 `tree.json`（tree API 响应）与 `THIRD_PARTY_LICENSES.md`，§10"共 16 个文本文件落盘"未计入。均为只读元数据，无实质影响；下版可改为"16 个核验文件 + 2 个辅助元数据文件"。
- **N2（G1 执行细节）**：`+cu129` wheel 的具体索引来源与 cp313 wheel 可用性应在 08B0 执行单中先固定并记录（报告未声称已确定，故非错误）。
- **N3（§5 连通性）**：连通性探测为 2026-10-15 时点结果，08B0/08B1 执行时宜复测（尤其 `hf-mirror.com` 可达性），避免以旧观察替代当次验证。
- **N4（§3 B4 行号）**：`enable_thinking` 分支实际横跨 `chat_template.jinja:147-153`（含 `<|im_start|>assistant\n` 行），报告引 149-153 为该 if 块本身——语义无误，仅供引用时参考。

---

## 5. 对下一阶段准入状态的判断

1. **08B0（依赖与资产准备）**：方案层面**可进入**（G1/G2 获负责人单独批准后执行；静态审查充分性已确认支持依赖准备）。
2. **`trust_remote_code` 执行（G4）**：**不可进入**——须先完成 G3 逐行审计（`modeling.py`/`cradio_model.py`，及资产到位后的 `tokenizer.json` 核验）并由负责人批准。
3. **08B-1（单轮受控真实推理，G5）**：**不可进入**——前置为 08B0 完成、G4 批准、R-1 修订定稿、G5 授权。
4. **任何"真实推理已成功"的表述**：当前**不存在**依据；08B-1 之前的一切证据均为静态源码/配置/离线测试性质。

---

## 6. 最小下一任务建议

**`M1-VLN-MODEL-08B0`（依赖与资产准备）**——与报告 §8.3 一致，本评审补充三点执行单要求：

1. 固定 wheel 来源与版本（cu129 索引、cp313 可用性确认）后再安装，安装前后各留 `pip freeze` 快照（N2）。
2. 资产获取后立即做 pin revision + 逐文件完整性校验（ModelScope SHA-256 基准，按 Y3 采信并记录）。
3. 冒烟范围严格限定：`pip check` + `import torch, transformers`；**Processor-only 加载属 G4 后事项**，08B0 内不做。

随后 **`M1-VLN-MODEL-08B1`**：按修订 R-1 后的 §6.2 执行单轮受控观察（Host 零调用、失败关闭、逐字证据日志）。

---

## 7. 未执行操作声明

本评审全程只读：未修改任何源码、测试、配置、依赖清单或既有报告；未覆盖或删除任何文件；未执行 Git 写操作；未安装/升级/卸载依赖；未下载模型权重或 Processor 资产（本评审未发起任何网络请求，模型侧核验全部基于 DeepSeek 会话遗留的 `/tmp/zdt-verify/` 本地副本）；未加载模型、未执行真实推理、未执行 `trust_remote_code` 自定义代码；未调用 Host、未触发 Agent-Kernel 执行路径。唯一写入为本评审报告新文件 `docs/M1-VLN-MODEL-08B-PREP_REVIEW_GLM53.md`（写入前确认不存在）。

**范围遵守**：未扩展至 VLN-AVP 整体架构、Agent-Kernel 并发/生命周期/K0、M1-VLN-FUNCTION-03 历史、08A 全文重审、ROS2/Nav2/实车部署、08B 真实推理执行；未要求重构适配器、修改 parser 或实施桥接层。

**重申**：本评审通过（`ACCEPTED_WITH_NOTES`）仅表示 PREP 报告可作为负责人决策依据；**不构成**对依赖安装、模型资产获取、`trust_remote_code` 执行或真实推理的任何批准。
