# M1-VLN-MODEL-08A — 真实推理准入与输出契约决策报告

**最终状态：`ACCEPTED_WITH_NOTES`**

**证据等级记号（全文统一）**

| 记号 | 含义 |
|---|---|
| `[直接证据]` | 本次会话在本机实际读取/执行并观察到 |
| `[历史报告]` | 来自工作区已有报告（06A/07A 等），本次会话**未**独立复核 |
| `[分析推断]` | 基于上述证据的推理，非直接观察 |
| `[尚未验证]` | 无证据，需实测/授权后确认 |

**本任务未修改任何现有源码、未安装依赖、未下载模型资产、未加载模型、未执行真实推理、未执行 `git` 写操作。**

---

## 1. 任务范围与操作边界

本任务对固定 revision 的 `ZDTaichu5.0-9B` 真实推理准入与输出契约做**限定范围的只读调查**，产出一份可复核的技术决策记录，回答：调用契约、thinking 与严格 JSON 的冲突、可行的输出方案、初始生成参数、输入组合、08B 准入清单。

**实际执行的操作**（全部只读）：

- 只读核实工作区、Git 分支/HEAD/状态。
- 只读阅读源码：`vln/vlm/*`、`vln/intent/*`、`vln/observation.py`、`vln/pipeline.py`、`vln/app.py`、`vln/__main__.py`、`vln/client/request_builder.py`。
- 只读阅读历史报告与文档：`docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`、`docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md`、`docs/MODEL_OUTPUT_CONTRACT.md`。
- 只读检查本机是否存在固定 revision 的模型资产缓存（`~/.cache/huggingface`、`~/.cache/modelscope`）。
- 只读检查 `vln-zdtaichu` conda 环境已安装包、Python 版本、GPU 型号/显存。
- 只读执行 `pytest --collect-only`（仅收集测试，不运行、不产生副作用）以核实测试覆盖计数。

**未执行的操作**（明确声明）：

- 未联网下载/读取任何模型仓库文件、权重或元数据（本会话**未做任何网络访问**）。
- 未安装/升级/卸载任何依赖。
- 未加载模型、未调用 GPU 推理、未执行 `trust_remote_code` 自定义代码。
- 未修改 parser、`AgentIntent` 校验器、授权逻辑、Host 边界或模拟执行路径。
- 未执行任何 `git add/commit/push/reset/clean/checkout/stash`。
- 未覆盖/删除/重命名任何既有文件。

---

## 2. 实际工作区和文件基线 `[直接证据]`

核查时间：2026-10-15T12:36Z 前后（CST 20:36）。

| 项 | 值 |
|---|---|
| 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP`（`git rev-parse --show-toplevel` 一致） |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| 工作区状态 | 8 已跟踪修改 + 40 未跟踪；`git status --short` SHA-256 = `4e6e6a46257ff0fcdc0ecefe0c7cc9670a693cc43bd5d5424a9a314142822c42` |
| 暂存区 / stash | 空 / 空 |
| Python（本机可用） | `/home/gaosong/anaconda3/bin/python` 3.13.5；`vln-zdtaichu` env 3.13.16 |

**目标报告文件冲突检查**：`docs/M1-VLN-MODEL-08A_DECISION_REPORT.md` **不存在**（`ls docs/M1-VLN-MODEL-08A*` 无匹配），无覆盖风险，本次按建议文件名新建。

**关键基线事实（对后续实施重要）**：本仓库当前仅有 2 个提交（`a9ef90a`、`7b062f6`），**绝大多数 VLN 源码处于未跟踪状态**（`?? src/vln/vlm/`、`?? src/vln/intent/`、`?? src/vln/pipeline.py`、`?? src/vln/observation.py`、`?? src/vln/app.py`、`?? src/vln/__main__.py`、`?? src/vln/client/request_builder.py` 等）。因此“保护既有交付物”在本工作区等价于：**不触碰任何未跟踪文件**（07A 新增的适配器与测试也在其中）。

**关键路径确认（均存在，本次实际读取）**：

| 模块 | 路径 | 职责 |
|---|---|---|
| 模型调用缝 | `src/vln/vlm/model_client.py` | `ModelClient` Protocol / `ModelCallError` / `MockModelClient` |
| ZDTaichu 客户端 | `src/vln/vlm/zdtaichu_client.py` | `PreparedObservation` / `InferenceBackend` / `ZDTaichuModelClient` / `DefaultObservationEncoder` |
| 真实后端（07A） | `src/vln/vlm/zdtaichu_backend.py` | 真实 `InferenceBackend` 实现；`MODEL_ID` / `MODEL_REVISION` |
| 输出解析 | `src/vln/intent/model_output.py` | `parse_model_output` |
| 意图契约 | `src/vln/intent/agent_intent.py` | `AgentIntent` / `Target` 校验器 |
| 观测编码 | `src/vln/observation.py` | `ResponseFeedbackEncoder` / `CompositeObservationEncoder` |
| 编排 | `src/vln/pipeline.py` | `run_parking_intent` / `run_parking_loop` |
| 组合根 | `src/vln/app.py`、`src/vln/__main__.py` | 装配与命令行 |
| 请求桥 | `src/vln/client/request_builder.py` | `AgentIntent -> Request` |

---

## 3. 模型与官方代码 revision 的证据

| 项 | 值 | 来源 / 等级 |
|---|---|---|
| 模型仓库 ID | `TaichuAI/ZDTaichu5.0-9B` | 06A `[历史报告]`；代码常量 `zdtaichu_backend.py:60` `[直接证据]` |
| 模型仓库 revision（不可变） | `bc125a9819a421755f4dcebe498eb81c139b65a3` | 06A `[历史报告]`；代码常量 `zdtaichu_backend.py:64` `[直接证据]` |
| 官方代码/文档仓库 revision | `10dad43419ebb2555c672553763e9b292f8c1d40` | 06A `[历史报告]` |
| 两 revision 属不同仓库 | 是（代码仓库仅 README/docs/媒体，不含权重/配置） | 06A `[历史报告]` |

**本会话的独立核验边界（必须明示）**：本机**不存在**固定 revision 的任何本地缓存（`~/.cache/huggingface`、`~/.cache/modelscope` 均无 ZDTaichu 内容 `[直接证据]`）。本任务禁止联网获取资料，因此 §4 的模型侧调用契约**全部来自 06A 历史报告**（06A 自称在 2026-10-15 直接读取了 pin revision 的源码/配置）。**本次会话未独立复核 06A 对 pin revision 的读取结果**——这是本报告全部模型侧结论的证据上界。

---

## 4. 真实调用契约调查结果（M08A-02）

以下全部为 `[历史报告]`（06A，针对 revision `bc125a98…`），本次会话**未复核**，但为与代码一致的既有基线。

### C1 加载入口
- `config.json.auto_map` 指向模型仓库自定义实现；`AutoProcessor`/`AutoModel` 必须 `trust_remote_code=True`。
- 官方示例：`AutoProcessor.from_pretrained(model_id, trust_remote_code=True, use_fast=False)`；`AutoModel.from_pretrained(..., torch_dtype=torch.bfloat16, device_map="auto", attn_implementation="sdpa").eval()`。
- 将执行的自定义文件：`processing.py`/`modeling.py`/`configuration.py`/`cradio_model.py`/`cradio_config.py`/`image_processing.py`/`vision_utils.py` 等 7 个。

### C2 Processor 与输入格式
- `from_messages(self, messages, return_tensors="pt", add_vision_id=True, **kwargs) -> BatchFeature`（`processing.py:424`）。
- 流程：`process_vision_info(messages)` → `tokenizer.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, add_vision_id=add_vision_id)` → `self(images=…, text=prompt, …)`。
- 单图最小消息格式：`[{"role":"user","content":[{"type":"image","image":<obj>},{"type":"text","text":"…"}]}]`。
- 图像处理参数：`image_size=512`、`max_num_tiles=12`、`num_image_token=256`、`use_thumbnail=true`、`data_format=channels_first`。
- `BatchFeature.model_input_names` = tokenizer 输入名 + image processor 输入名 + `["mm_token_type_ids"]`（含 `input_ids`/`attention_mask`/`pixel_values`/`image_grid_thw`/`mm_token_type_ids` 等）。
- **重要**：`from_messages` **不**向 `apply_chat_template` 透传 `enable_thinking`（仅透传 `add_vision_id`）。

### C3 生成调用与输出
- `model.generate(inputs, max_new_tokens=1024, do_sample=False)`（README 逐字）。
- `output_ids` 含输入 token；官方切片：`generated_ids = output_ids[:, inputs["input_ids"].shape[1]:]`。
- 解码：`processor.batch_decode(generated_ids, skip_special_tokens=True)[0]`。
- `generation_config.json`：`do_sample=true`、`top_k=20`、`top_p=0.95`、`temperature=1.0`、`repetition_penalty=1.0`、`eos_token_id=[248044,248040,248046]`。

### 结构化输出 / JSON 模式能力
- 06A 报告**未**记录 pin revision 提供任何 JSON 模式、结构化输出、schema 约束解码或等价机制。`generation_config.json` 中也无此类字段。
- **结论**：**没有证据**表明该模型/Processor/模板在 pin revision 上原生支持结构化输出（详见 §6 方案 A）。`[尚未验证 / 证据不足]`

### 可关闭 thinking 的正式机制
- `chat_template.jinja:147-153`（06A 记录）：当 `add_generation_prompt` 时追加 assistant 提示；**若 `enable_thinking` 已定义且为 `false` → 输出空推理块（`\n\n\n`）；否则 → 开启思考**。
- 由于 `from_messages` 不透传 `enable_thinking`，**默认路径下 `enable_thinking` 未定义 → 思考开启**，模型会在 `…` 之后才给出答案。
- **结论**：`enable_thinking` 是**聊天模板变量**，不是 `generate()`/`generation_config` 的正式参数；是否存在可用的透传路径**尚未验证**（§6 方案 B）。

---

## 5. 现有 parser 和 `AgentIntent` 契约（M08A-03）

`[直接证据]`（本次实际读取源码）。

### 5.1 parser 接受的确切输入
`parse_model_output(raw_text)`（`model_output.py:138`）要求 `raw_text` 是**恰好一个紧凑 JSON 对象**，且顶层字段集合**恰为** `{contract_version, intent_id, action, target}`。三层拒绝，各自独立：

| 层 | 异常 | 触发 |
|---|---|---|
| Parse | `ModelOutputParseError` | 非字符串；空/空白；畸形或截断 JSON；尾部多余内容（含第二个 JSON 对象）；重复键；非标准常量（`NaN`/`Infinity`/`-Infinity`）；顶层非对象 |
| Shape | `ModelOutputShapeError` | 顶层缺字段或含未知字段 |
| Validate | `ModelOutputValidationError` | 结构正确但内容被 `AgentIntent.from_payload` 拒绝 |

`parse_model_output` **不**接受 Markdown 代码围栏、前后解释文本或任何包装；**不**从自然语言中读取坐标；**不**补默认值。仅允许单个 JSON 对象周围的空白。

### 5.2 `AgentIntent` 字段、类型、允许值（`agent_intent.py`）

| 字段 | 类型 | 规则 |
|---|---|---|
| `contract_version` | str | 恰为 `"1"`（数字 `1` 被拒） |
| `intent_id` | str | 非空、非空白、长度 ≤ 128 |
| `action` | str | 恰为 `"parking.move"`（唯一允许值） |
| `target` | object | 恰含 `x`、`y`、`heading` |
| `target.x` / `target.y` | 有限 JSON 数值 | 米；`bool` 冒充数值被拒 |
| `target.heading` | 有限 JSON 数值 | 弧度，逆时针为正；构造时归一化到 `[-π, π)` |

- **无可选字段**；未知顶层/`target` 字段一律拒绝，不忽略。
- 契约中**不存在**距离、移动方向、停止条件、置信度、metadata 等字段。`ACTION_PARKING_MOVE` 是 v1 唯一动作。
- “停止”不是契约字段，而是**循环层**约定：`run_parking_loop` 把**空输出**视为模型显式停止（`pipeline.py:214`）。

### 5.3 校验失败是否阻止 Host 请求 `[直接证据]`

- 单轮：`run_parking_intent` 中 `parse_model_output` 在任何 `request_builder`/`HostClient` 构造**之前**执行；失败即抛出（`pipeline.py:93`）。
- 循环：`AgentIntentError` → `LoopStopReason.INVALID_OUTPUT`，**不构造 Host**（`pipeline.py:217-220`）。
- `build_request` 仅接受 `AgentIntent` 实例，否则 `TypeError`（`request_builder.py:40`）→ 未校验的原始 JSON **无法**抵达 Host。
- **未发现**绕过校验直达 Host 的路径。

### 5.4 四个层次的严格区分（本报告要求明示）

| 层次 | 含义 | 当前实现落点 |
|---|---|---|
| ① 语法有效 JSON | 能被 `json.loads` 解析（严格，无重复键/非标准常量） | `_parse_strict_object` |
| ② 结构符合协议 | 顶层字段恰为契约 4 字段 | Shape 层 |
| ③ 语义合理的停车意图 | 字段值/`target` 结构/有限性/版本/动作合法 | `AgentIntent.from_payload` |
| ④ 已通过安全校验、可提交执行 | ①②③ 全通过 → 构造 `Request(capability_id="parking.move")` | `build_request` + Host |

**重要限定**：在 Intelligence 侧，**④ 等价于 ①②③ 全过**——当前代码**没有**独立于校验的“授权/批准”环节；真正的执行授权由 Agent-Kernel Host 在其能力注册与执行路径上承担。因此“模型输出合法 JSON ≠ 获得执行权限”在本仓库中的具体含义是：合法 JSON 只是**进入** ④ 的必要条件，Host 边界仍是最终闸门。

### 5.5 测试覆盖（本次 `--collect-only` 实测计数）

| 测试文件 | 收集用例数 | 覆盖 |
|---|---|---|
| `tests/vln/test_model_output.py` | **53** | 三层拒绝、重复键、非标准常量、截断、尾随内容等 |
| `tests/vln/test_intent.py` | **61** | 字段/类型/范围/归一化/未知字段等 |
| `tests/vln/test_zdtaichu_backend.py` | **50** | T1–T8：惰性加载、输入构造、Processor/生成/解码契约、网络输入防护、**T8 断言 `<think>` 前缀被严格 parser 拒绝且不触碰 Host、后端不剥离该前缀** |

---

## 6. thinking 与 JSON 冲突分析（M08A-04）

### 6.1 模型可能输出的内容形式（需分析，非已证实）

由 06A 证据推出的**可能**形式：① 纯 JSON；② thinking 后接 JSON；③ JSON 前后混有解释文本；④ 截断/不完整 JSON；⑤ 空输出；⑥ 其它非预期输出。

**关键点**：06A 记录 chat 模板默认 `enable_thinking` 未定义 → **思考开启**，故其**预期**原始输出形如 `…\n\n\n{json}`。这是**模板层证据**，**不等于**已观察到真实模型行为（本阶段未运行推理）。因此“必然出现 thinking”**未被证实**，但作为**首要风险**处理是合理的。

### 6.2 方案比较

**方案 A：模型原生结构化输出**
- 证据：06A 未发现任何 JSON 模式/结构化输出/schema 约束解码机制；`generation_config.json` 无相关字段。`[尚未验证 / 证据不足]`
- **结论：不可用**（无证据支持）。不得据此改 parser 或声称模型原生保证 JSON。

**方案 B：通过消息模板或生成参数约束输出**
- 证据：`enable_thinking` 是**模板变量**，`from_messages(**kwargs)` 是否透传未证实；06A 明确称**未透传**。即便 `enable_thinking=False`，模板仍产出**空推理块**（而非无块）。`[尚未验证]`
- 若要强制关闭，需**绕过 `from_messages`** 直接 `tokenizer.apply_chat_template(..., enable_thinking=False)`——但这会**跳过** `process_vision_info`/`pixel_values` 的多模态组装，图像路径不可用，除非重实现该组装。
- **结论：待验证**。这是 08B 应优先用一两个受控样例实测的点（“关闭 thinking 是否真的产出纯 JSON”），但**不得**在本阶段声称可行。

**方案 C：增加独立、显式的输出桥接层**
- 仅在 A、B 不足时评估。本阶段**只做设计分析，不修改源码**。
- 设计约束（若将来实施，须经负责人批准并配离线测试）：
  1. **输入边界**：仅接受 `str`；其唯一职责是把原始文本映射为“**恰好一个**可交给既有 `parse_model_output` 的 JSON 对象字符串”。
  2. **应拒绝的输入**：任何无法**确定性**归约为单一 JSON 对象的文本——多个 JSON 对象、JSON 之外的非空非空白内容（除非**逐字精确匹配**一个已证实、已批准的固定包装）、被截断的对象、空/空白（空/空白**必须**继续作为循环的“显式停止”信号，不得改写）。
  3. **禁止猜测**：**不得**从 thinking/解释文本/模糊自然语言中推断 `action`、`target`、坐标、方向或任何参数。桥接层**只能**做“定位并取出模型中已存在的 JSON”，**不能**生成或补全任何字段。
  4. **失败关闭**：任何不确定情形 → 抛出 `ModelOutputError`，最终**不触发** Host 执行。
  5. **不得放宽 parser**：桥接层通过后仍须经既有 `parse_model_output` + `AgentIntent`；桥接层本身**不得**接受“混合文本/未经验证 JSON”。
  6. **可验证的离线测试**：用**真实捕获的原始输出**作 fixture（取自 08B 第一步的观察），断言对各形式（纯 JSON / think+JSON / 前后文本 / 多对象 / 截断 / 空）的接受或拒绝，并断言拒绝时 Host 未被调用。
- **关键前提**：桥接层的内容取决于**真实观察到的**格式；在无实测格式前**无法**确定其规则，故**当前不能实施**。

### 6.3 推荐决策

**推荐（证据等级：`[分析推断]` + `[尚未验证]`）**：采用“**先观察、不修改**”的渐进路径，**不**在获得实测格式前选定剥离/桥接策略。

- **对 08B 的要求**：第一步只做**单轮受控真实推理**并把原始输出**逐字**记录为证据，断言仅限：① 返回值是 `str`；② `parse_model_output` 是否接受；③ 若拒绝，确切异常类型；④ Host **从未**被调用。**不做任何剥离、不改 parser**。
- **第二步再决策**：依据实测格式，若“关闭 thinking 即得纯 JSON”被证实 → 采方案 B（最小改动）；否则评估方案 C（窄桥接层，经负责人批准 + 离线 fixture 测试）。
- **安全界定理由（`[直接证据]`）**：在无任何改动的情况下，现有系统对“thinking 包装输出”**已经失败关闭**——`test_zdtaichu_backend.py` 的 T8 断言 `<think>…</think>\n{json}` 被真实 parser 以 `ModelOutputParseError` 拒绝且不触碰 Host。因此**冲突存在可证明的安全处置（=拒绝执行）**；本阶段未解决的是**功能性**（如何稳定获得合法 JSON），而非**安全性**。
- **明确禁止**：放宽 parser、接受解释性/混合文本、从自然语言猜测动作。

---

## 7. 初始生成参数建议（M08A-05）

`[直接证据]`（源码）与 `[历史报告]`（模型默认值）。

| 参数 | 适配器显式设置（源码） | 模型/Processor 默认（06A） | 冲突/状态 |
|---|---|---|---|
| `max_new_tokens` | `1024`（`zdtaichu_backend.py:70,283`） | generation_config 未设该键 | README 示例值；`[直接证据]` |
| `do_sample` | `False`（`:71,284`） | `true`（generation_config） | **存在差异**；`[历史报告]` |
| `top_k` / `top_p` / `temperature` | 未设置 | `20` / `0.95` / `1.0` | 仅采样时生效；`do_sample=False` 时**不适用** |
| `repetition_penalty` | 未设置 | `1.0` | 无影响 |
| `eos_token_id` 等 | 未设置 | `[248044,248040,248046]` 等 | 由 generation_config 提供 |

**只有两部分由适配器显式设置**：`max_new_tokens=1024`、`do_sample=False`；其余全部由模型/Processor 默认提供。两组值以**构造参数**暴露，未伪装为已解决（07A 明确保留差异）。

**建议 08B 初始配置（最小、可复现）**：

- `max_new_tokens=1024`、`do_sample=False`（**贪心解码 → 确定性、可复现**，适合单轮受控准入验证）。
- 显式传入这两个键会覆盖 generation_config 的对应键；其余键（eos 等）沿用默认。

**该配置适合初始验证的理由**：`do_sample=False` 消除随机性，使“同一输入 → 同一输出”可复现，便于判断输出格式（是否含 thinking）与 parser 是否接受；这正是 08B 第一阶段的判据。

**仍需真实推理才能验证（`[尚未验证]`）**：
1. 1024 token 是否**足够**——若 thinking 开启且冗长，JSON 可能被截断（→ 截断 JSON → 解析失败）。**不得**据此提前调参，须先观察。
2. 自定义 `GenerationMixin` 是否接受显式 `do_sample=False` 且行为如预期。
3. `eos` 是否正确终止生成。
4. 单卡 bf16 显存与 `attn_implementation="sdpa"` 的实际可行性。

**未声称**任何参数组合已达最佳效果。

---

## 8. 观测文本与指令的组合建议（M08A-06）

`[直接证据]`（源码：`zdtaichu_backend.py:179-208`）。

`_build_messages(observation, instruction)` 的实际行为：

1. `images` 中每个元素 → `{"type":"image","image":<原对象>}`（原样转发；`str` URL/路径与 `bytes` 被 `UntrustedImageInputError` 拒绝）。
2. **单一** text part：`"\n".join([text, instruction])`（仅取非空部分），**图像在前、文本在后**。
3. 文本与图像**同时为空** → `ModelCallError`，且发生在加载 runtime **之前**。

**模型实际接收的文本** = `PreparedObservation.text` + `"\n"` + `instruction`。
**图像路径** = 消息 `content` 中的独立 `{"type":"image",...}` 项（符合 06A 记录的单图最小格式）。

**问题与风险**：

- **无格式指令（关键缺口）**：`[直接证据]` `instruction` 完全由调用方提供（`--instruction`，默认 `"park at the target"`；`app.py`/`__main__.py`），**管道中没有任何地方告诉模型要输出 AgentIntent JSON 契约**。因此即便模型无 thinking，也**无依据**知道需产出 4 字段 JSON。`[直接证据]` + `[分析推断]`
- **边界歧义**：观察文本与指令仅以 `"\n"` 连接，无标签/分隔语义；多轮时 `observation` 是上一轮 `Response` 的**紧凑 JSON 文本**（`observation.py`），它与期望的**输出** JSON 同形，可能干扰模型。`[分析推断]`
- **无证据表明该组合能产生符合契约的输出**：当前消息格式有 06A 的单图/文本支持（C2），但**没有**任何官方示例或契约表明“图文 + 自由指令 → AgentIntent JSON”。`[尚未验证]`

**建议（列为后续实施项，本阶段不修改代码）**：
1. 在 08B 观察阶段，`instruction` 应使用一个**固定的、显式的格式指令**（例如明确要求“只输出符合以下字段的 JSON：…；不要输出任何解释”），以便判断模型在**最优提示**下能否遵循契约。
2. 评估是否用显式标签/分节区分观察与指令（避免歧义）。
3. 任何输入格式改动都须作为**独立、经批准的后续变更**，且**不得**为迁就模型而放宽 parser。

---

## 9. 08B 真实推理准入清单（M08A-07）

**状态说明**：本阶段只制定清单。无实测证据者一律标为“未确认”，**不**填为“已通过”。

| # | 准入项 | 状态 | 证据/说明 |
|---|---|---|---|
| 1 | 实际 Python 版本 | **部分确认** | `vln-zdtaichu` = 3.13.16 `[直接证据]`；transformers 5.3.0 `requires_python>=3.10` 满足元数据，但运行时组合未验证 |
| 2 | PyTorch/Transformers 等依赖兼容性 | **未确认** | `vln-zdtaichu` 当前**仅有 `packaging`**，torch/transformers/torchvision/timm/Pillow 等**均未安装** `[直接证据]`；需单独授权安装并 `pip check`/import 冒烟 |
| 3 | GPU 型号/显存/可用设备 | **环境已确认，运行时未验证** | 本机 2×`NVIDIA GeForce RTX 4090`，各 24564 MiB，驱动 575.64.03 `[直接证据]`；9B bf16 权重 ≈ 18.24 GiB `[历史报告]`，标称可容纳单卡，但**未负载验证** |
| 4 | 磁盘空间/资产获取条件/网络 | **未确认** | 本机**无**任何 ZDTaichu 缓存 `[直接证据]`；权重 ≈ 18.24 GiB（5 分片）需单独授权获取；本会话**未**测试连通性 |
| 5 | 固定 revision 自定义代码审查结果 | **未确认** | 06A 仅做风险模式扫描，**未**逐行全量审计；`trust_remote_code` 将执行 7 个自定义文件 |
| 6 | 真实加载/推理执行授权 | **未授权** | 本任务明确禁止；07A 亦未授权 |
| 7 | 输出契约及 thinking 冲突决策 | **未定（本报告已给框架）** | §6.3 推荐“先观察后决策”；方案 A 证据不足、B 待验证、C 待批准 |
| 8 | 单张受控停车场图像 + 明确指令准备 | **未准备** | 适配器只接受**内存图像对象**（如 PIL），拒绝 `str` 路径/URL 与 `bytes` `[直接证据]`；Pillow 当前**未安装**，测试脚手架须能产出 PIL 图像 |
| 9 | 只验证输出、不提交 Host 的隔离方式 | **可行（有既有缝）** | `backend_factory`/`host_client_factory` 均可注入 `[直接证据]`（`app.py`、`pipeline.py`）；可用 fake/空 Host，仅断言原始文本与解析结果 |
| 10 | 失败时保留日志并停止、不绕过 parser/校验器 | **须遵守** | 要求：捕获原始文本与确切异常，停止；**禁止**任何 `try/except` 绕过 `parse_model_output` |

**结论**：第 3 项（硬件）本机满足；第 1 项部分满足；第 2、4、5、6、7、8 项**均未满足**，是 08B **执行**的硬前置；第 9 项所需的注入缝**已具备**。

---

## 10. 未解决问题、风险和阻断项

| # | 事项 | 等级 | 性质 |
|---|---|---|---|
| R1 | thinking 与严格 JSON 的功能性冲突**未解除** | 高 | 首选方案待实测；安全侧已失败关闭（可证明） |
| R2 | `enable_thinking=False` 是否可经 `from_messages`/模板真正产出纯 JSON | 高 | `[尚未验证]`；须 08B 实测 |
| R3 | 管道**从未**向模型下达 JSON 契约格式要求 | 高 | `[直接证据]`；无格式指令，模型无从遵循 |
| R4 | 06A 模型侧契约**本会话未独立复核** | 中 | 无本地缓存且禁止联网；证据上界为历史报告 |
| R5 | 环境前置（依赖/资产/`trust_remote_code`）未满足 | 高（阻断执行） | 需单独授权；不阻断 08B **规划** |
| R6 | `do_sample` 冲突（`generation_config=true` vs 适配器/README `false`） | 低 | 已作为构造参数暴露；建议初始用 `False` |
| R7 | 图片输入词汇受限（仅内存图像对象） | 中 | 测试脚手架须产出 PIL 图像；Pillow 当前未装 |
| R8 | 权重完整性基准（ModelScope 逐文件 SHA-256 是否采信） | 中 | 06A 列为需负责人确认 |
| R9 | `05A`/GLM 复审报告在工作区缺失 | 低 | 文档治理；不影响技术结论 |

---

## 11. 下一阶段的最小执行方案（08B）

按依赖顺序，每步独立授权、独立停止：

1. **（本报告产出）决策框架已定**：同意“先观察、不修改”路径。
2. **授权依赖安装**（单独）：在 `vln-zdtaichu` 安装 05A 已证可解析的集合（transformers==5.3.0、torch==2.10.0、torchvision==0.25.0、accelerate、timm、Pillow 等）；随后 `pip check` + import 冒烟。
3. **授权 pin revision 的 Processor-only 加载 + 逐文件代码审阅**（不加载权重、不 `generate()`）；产出审计结论。
4. **授权资产获取**（≈18.24 GiB，含完整性校验）与 **`trust_remote_code` 执行**。
5. **08B-1 单轮受控真实推理（只观察、不执行）**：
   - 输入：**单张受控停车场图像**（内存 PIL 对象）+ **固定格式指令**（明确要求只输出 AgentIntent JSON）。
   - 生成参数：`max_new_tokens=1024`、`do_sample=False`。
   - 断言：返回 `str`；`parse_model_output` 接受或**按契约拒绝**并记录确切异常；**Host 从未被调用**（fake/空 Host）。
   - 产物：原始输出**逐字**日志（作为方案 B/C 的证据与 fixture 来源）。
6. **08B-2 输出方案裁定**：依据 08B-1 实测格式，选择方案 B（若关 thinking 即得纯 JSON）或方案 C（窄桥接层，经负责人批准 + 离线 fixture 测试）。
7. **08B-3 端到端（在 08B-2 决策后）**：合法 JSON → `AgentIntent` 校验 → 模拟 Host 多轮闭环。

**红线（贯穿 08B）**：不得放宽 parser；不得从自然语言猜坐标/动作；不得把 fake/模拟证据表述为真实模型证据；失败即停、保留日志。

---

## 12. 证据索引

| 编号 | 内容 | 来源 | 等级 |
|---|---|---|---|
| E1 | 工作区/HEAD/分支/状态 SHA | 本会话 `git` 只读命令 | `[直接证据]` |
| E2 | 目标报告不存在 | 本会话 `ls docs/M1-VLN-MODEL-08A*` | `[直接证据]` |
| E3 | parser 三层拒绝契约 | `src/vln/intent/model_output.py:113-163` | `[直接证据]` |
| E4 | `AgentIntent` 字段/值契约 | `src/vln/intent/agent_intent.py:46-59,88-99,137-200,245-278` | `[直接证据]` |
| E5 | 失败关闭（parse 先于 Host） | `src/vln/pipeline.py:93,214-220`；`request_builder.py:40` | `[直接证据]` |
| E6 | 输入组合 `"\n".join`、图像转发、空输入拒绝 | `src/vln/vlm/zdtaichu_backend.py:179-208` | `[直接证据]` |
| E7 | 生成参数默认与暴露 | `zdtaichu_backend.py:70-71,283-285` | `[直接证据]` |
| E8 | `MODEL_ID`/`MODEL_REVISION` 常量 | `zdtaichu_backend.py:60,64` | `[直接证据]` |
| E9 | 无本地模型缓存 | 本会话 `find ~/.cache/...`、全盘 `find` | `[直接证据]` |
| E10 | `vln-zdtaichu` 环境（py3.13.16，仅 packaging） | 本会话 `pip list` | `[直接证据]` |
| E11 | GPU 2×RTX 4090 24GB | 本会话 `nvidia-smi` | `[直接证据]` |
| E12 | 测试计数 53/61/50 | 本会话 `pytest --collect-only` | `[直接证据]` |
| E13 | 调用契约 C1–C3、`enable_thinking` 模板行为、generation_config | `docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt` §5 | `[历史报告]` |
| E14 | 07A 适配器职责/边界/测试 | `docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md` §4–§10 | `[历史报告]` |
| E15 | 输出契约文档 v1 | `docs/MODEL_OUTPUT_CONTRACT.md` §1–§6 | `[直接证据]`（本次读取） |
| E16 | revision `bc125a98…` / `10dad434…` | 06A §4；本仓库 `zdtaichu_backend.py:64` | 历史/直接 |

---

## 13. 操作声明

**本阶段实际执行**：只读核实工作区与 Git 状态；只读阅读源码、测试、历史报告与契约文档；只读检查模型资产缓存与环境（`pip list`、`nvidia-smi`）；只读执行 `pytest --collect-only`；创建本报告文件（唯一新增文件，确认此前不存在）。

**本阶段未执行**：未修改任何现有源码/测试/配置/锁文件/依赖清单；未放宽或改动 parser、`AgentIntent` 校验器、授权逻辑、Host 边界、模拟执行路径；未安装/升级/卸载任何依赖；未下载任何模型资产；未加载模型、未推理、未执行 `trust_remote_code`；未执行任何 `git` 写操作；未联网访问任何外部资源；未覆盖/删除/重命名任何既有文件。

**证据上界声明**：模型侧调用契约（§4）与 thinking 模板行为（§6.1）**来自 06A 历史报告**；本次会话因无本地缓存且任务禁止联网，**未独立复核**。本报告未将任何静态分析或 fake 测试表述为真实模型推理证据。

---

## 14. 验收状态

**`ACCEPTED_WITH_NOTES`**

理由：主要决策已形成——方案 A（原生结构化输出）证据不足判定为不可用、方案 B（模板/参数关闭 thinking）待 08B 实测、方案 C（窄桥接层）给出设计约束且需负责人批准；初始生成参数与输入组合建议已给出；08B 准入清单已量化。**非阻断待办**包括：R1/R2（thinking 功能性问题待实测）、R3（无格式指令，须在 08B 用固定格式指令）、R4（06A 未本会话复核）。**08B 执行**另有硬前置（R5：依赖安装、资产获取、`trust_remote_code` 授权——均需单独批准），但**不阻断 08B 规划**。

**安全侧已可证明**：对 thinking 包装输出，现有系统失败关闭（T8 断言），任何不可靠输出**不会**转为可执行动作。
