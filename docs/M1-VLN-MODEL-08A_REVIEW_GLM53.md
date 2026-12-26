# M1-VLN-MODEL-08A 独立评审报告（GLM-5.3）

**评审对象**：`docs/M1-VLN-MODEL-08A_DECISION_REPORT.md`（DeepSeek 提交，报告自评 `ACCEPTED_WITH_NOTES`）

**评审性质**：实施后、限定范围、只读独立评审。评审对象是 08A 任务及其交付报告，不是 VLN-AVP 整体方案、Agent-Kernel 架构或 08B 执行任务。

**评审时间**：2026-10-15（工作区本地时间）

---

## 1. 最终裁决

### `ACCEPTED_WITH_NOTES`

**未发现必须修订项。** 08A 的六项交付（调用契约调查、输出协议核查、thinking 冲突决策、生成参数建议、输入组合建议、08B 准入清单）全部完成；关键结论的证据分级准确、边界清晰；对"08A 规划完成"与"08B 执行获准"的区分严格且贯穿全文。本评审对报告中所有可在当前工作区核查的事实性声明进行了独立复核，未发现实质错误。存在 4 条非阻断性措辞备注（见第 4 节），均不改变任何主结论。

与报告自评 `ACCEPTED_WITH_NOTES` 一致。

---

## 2. 评审范围与证据能力

### 2.1 实际读取的报告与文件

- 被评审报告：`docs/M1-VLN-MODEL-08A_DECISION_REPORT.md`（全文）。
- 历史报告：`docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`（重点核查 §3/§5/§8/§9 中被 08A 引用的模型侧声明）；`docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md`（存在性确认）；`docs/MODEL_OUTPUT_CONTRACT.md`（章节结构确认，§4 fail-closed 拒绝策略存在）。
- 源码（全文读取）：`src/vln/intent/model_output.py`、`src/vln/intent/agent_intent.py`、`src/vln/pipeline.py`、`src/vln/client/request_builder.py`、`src/vln/vlm/zdtaichu_backend.py`、`src/vln/app.py`、`src/vln/__main__.py`。
- 测试：`tests/vln/test_zdtaichu_backend.py` T8 段落（第 560–679 行）全文读取。

### 2.2 独立核查能力与实际执行

本评审具备当前工作区的只读访问能力，实际执行了以下核查（全部只读）：

- `git rev-parse HEAD`、`git status --short`（含计数与 SHA-256 重算）、`git diff --cached --stat`、`git stash list`。
- `pytest --collect-only`（仅收集，不运行）：三个测试文件分别收集 **53 / 61 / 50** 例，总计 164，与报告 E12 一致。
- `nvidia-smi`：2×`NVIDIA GeForce RTX 4090`，各 24564 MiB，驱动 575.64.03，与报告 E11 一致。
- `vln-zdtaichu` 环境：Python 3.13.16；`pip list` 为 packaging/pip/pygame/setuptools/wheel（无 torch/transformers/torchvision/timm/Pillow），与报告 E10 的实质内容一致（措辞备注见 4.2-N1）。
- 模型缓存检查：`~/.cache/huggingface`、`~/.cache/modelscope` 均无 ZDTaichu 内容，与报告 E9 一致。
- 文件时间戳：08A 报告 mtime 为 2026-10-15 20:36:55 +0800，与报告自称核查时间（CST 20:36）一致；以 07A 报告 mtime 为基准做 `find -newer` 检查，08A 报告是其后唯一新增文件（`.pytest_cache` 为 pytest 收集缓存，非交付物）。

### 2.3 证据能力边界（无法独立复核的事项）

- **06A 历史报告对 pin revision 源码/配置的联网读取结果**：本评审仅核实"06A 报告确实包含 08A 所引用的全部声明"，无法核实这些声明对真实模型仓库是否成立——这与 08A 自身声明的证据上界（R4）相同，不是 08A 的缺陷。
- DeepSeek 会话内部的操作过程只能通过其对工作区的影响间接核实（见 3.A，影响与声明完全一致）。
- `05A` 依赖解析报告未读取（超出本次评审范围）。

### 2.4 本评审未执行的操作

未修改任何源码/测试/配置/依赖清单/既有报告；未安装依赖；未下载或加载模型；未执行真实推理或 `trust_remote_code` 自定义代码；未执行任何 Git 写操作；未联网。唯一写入是新建本评审报告（写入前已确认目标文件名不存在）。

---

## 3. 按 A–F 分类的审查结果

### A. 工作区基线与操作边界 — `CONFIRMED`

**关键证据**：

1. 分支/HEAD：`main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`，与报告 §2 逐字一致。
2. 状态构成：当前 `git status --short` 为 8 个已跟踪修改 + 41 个未跟踪；41 中含 08A 报告自身，即调查时点为 40，与报告"8 已跟踪修改 + 40 未跟踪"一致。暂存区、stash 均为空，一致。
3. **决定性核查**：将当前 `git status --short` 去除 08A 报告那一行后重算 SHA-256，得到 `4e6e6a46257ff0fcdc0ecefe0c7cc9670a693cc43bd5d5424a9a314142822c42`，与报告 §2 记录的哈希**逐字一致**。这同时证明：(i) 报告的基线快照真实取自创建报告之前；(ii) 从该快照至本评审时点，除新增 08A 报告外**没有任何文件被修改、删除或新增**——"未修改任何现有文件"的声明获得强验证。
4. 目标报告不存在后创建：mtime 证据 + 上述哈希一致性 + `find -newer`（08A 报告是 07A 报告之后唯一新增文件）共同支持。
5. 未装依赖/未载模型/未推理/未执行自定义代码：`vln-zdtaichu` 环境至今无 torch/transformers（真实推理在该环境不可能发生）；无模型缓存；仓库仍仅 2 个提交，无任何 Git 写操作痕迹。
6. 报告 §2 列出的全部路径（07A 适配器、测试、parser、`AgentIntent`、既有报告）均存在且本评审实际读取。

**是否发现问题**：无实质问题。一处措辞备注见 4.2-N1。

### B. 模型调用契约与证据等级 — `CONFIRMED`

**关键证据**：

1. 证据分级体系（`[直接证据]/[历史报告]/[分析推断]/[尚未验证]`）全文一致使用；§3 表格逐行标注来源；§3 末尾"证据上界"声明与 §13 重复强调——本次会话未独立复核 06A 对 pin revision 的读取。区分清晰，无越级。
2. 本评审对 06A 逐项核对：`bc125a98…`（模型仓库 revision）、`10dad434…`（代码仓库 revision）、两仓库相互独立、`from_messages`（processing.py:424）不透传 `enable_thinking`（仅 `add_vision_id`）、`chat_template.jinja:147-153` 的 `enable_thinking` 条件行为、README 逐字 `model.generate(inputs, max_new_tokens=1024, do_sample=False)`、`output_ids[:, prompt_len:]` 切片、`batch_decode(..., skip_special_tokens=True)`、`generation_config.json`（`do_sample=true`、`top_k=20`、`top_p=0.95`、`temperature=1.0`、`repetition_penalty=1.0`、`eos_token_id=[248044,248040,248046]`）、7 个自定义文件——**06A 确实包含全部这些声明，08A 的转述准确无添加**。此外 08A 报告引用的 `zdtaichu_backend.py:60,64` 两个常量（`MODEL_ID`/`MODEL_REVISION`）经源码核实逐字一致，构成模型身份的 `[直接证据]` 锚点。
3. 结构化输出：06A 通篇无 JSON 模式/结构化输出/schema 约束解码的记录（本评审以多组关键词检索确认）。08A 表述为"**没有证据**表明……原生支持结构化输出"并标注 `[尚未验证 / 证据不足]`——这是正确的"缺乏证据"表述，**没有**升级为"已证明不存在"。方案 A 的"结论：不可用（无证据支持）"是规划层面的决策（不得据此规划/不得改 parser），且紧跟"不得据此……声称模型原生保证 JSON"的反向护栏，未构成过度断言。
4. `enable_thinking=False`：全文保持"待验证"（方案 B `[尚未验证]`、R2 高风险待实测），未当作可用方案。
5. 模板预期 vs 真实输出：§6.1 明确"'必然出现 thinking'未被证实，但作为首要风险处理是合理的"——区分准确。

**是否发现问题**：无。模型侧结论依赖 06A 历史报告这一限制被如实、反复声明，且报告正确地未据此认定真实推理具备执行准入（见 F）。

### C. 现有输出协议及失败关闭行为 — `CONFIRMED`

**关键证据**（本评审逐行核对源码）：

1. 三层拒绝契约与 `model_output.py:113-163` 完全一致：Parse 层拒非字符串/空白/畸形/截断/尾随内容/重复键（`object_pairs_hook`）/非常量数字（`parse_constant`）/顶层非对象；Shape 层拒字段集合偏差（`set(obj) != set(REQUIRED_FIELDS)`）；Validate 层委托 `AgentIntent.from_payload`。语法解析与结构校验相互独立、异常类型分明。不接受围栏/解释文本/默认值，仅容对象周围空白——`json.loads` 语义如报告所述。
2. `AgentIntent` 契约（`agent_intent.py`）：`contract_version` 恰为字符串 `"1"`（`type is not str` 先于相等检查，数字 1 确被拒）；`intent_id` 非空白且 ≤128；`action` 恰为 `"parking.move"`；`target` 恰含 `x/y/heading`；数值须有限且 `bool` 被精确类型检查拒绝；`heading` 构造时归一化 `[-π, π)`；未知顶层/`target` 字段一律拒绝。报告无任何擅自扩展。
3. 空输出语义：`pipeline.py:214` 在 parse **之前**检查空白输出 → `MODEL_STOP`；非空非法输出 → parse 抛出 → `pipeline.py:217-220` 捕获 `AgentIntentError` → `INVALID_OUTPUT`，不构造 Host。报告 §5.2 对"停止是循环层约定而非契约字段"的描述与源码逐字吻合，两种语义区分准确。
4. 失败关闭边界：单轮 `pipeline.py:93`（parse）先于 `:95`（request_builder）与 `:97`（host_client_factory）；`build_request` 非 `AgentIntent` 实例即 `TypeError`（`request_builder.py:40`）。本评审另核查 `app.py`/`__main__.py`：Intelligence 侧通往 Host 的路径只有 `run_parking_loop`→parse→`build_request`→`HostClient`，未发现绕过校验的路径——"未发现绕过路径"的表述与源码事实一致。
5. **§5.4 四层区分**：报告未将"通过 VLN 侧数据契约校验"等同于"获得 Agent-Kernel 执行授权"。其"重要限定"段落明确：Intelligence 侧 ④ 等价于 ①②③ 全过、**当前代码没有独立于校验的授权环节**、真正的执行授权由 Host 承担、合法 JSON 只是进入 ④ 的必要条件。该"无独立授权环节"的描述经 `pipeline.py`/`app.py`/`__main__.py`/`request_builder.py` 实际接口核实**准确**（校验通过后代码立即构造并提交，中间无批准闸门）——不是仅凭措辞的推测。④ 行标题本身（"已通过安全校验、可提交执行"）因紧随的限定段落而不构成混淆，可选的更精确措辞见 4.2-N3。

**是否发现问题**：无实质问题。

### D. Thinking 与严格 JSON 的冲突决策（核心） — `CONFIRMED`

逐项核对评审要点：

1. **功能性问题 vs 不放宽 parser**：§6.3 明确"本阶段未解决的是功能性（如何稳定获得合法 JSON），而非安全性"，并"明确禁止：放宽 parser、接受解释性/混合文本、从自然语言猜测动作"。定性正确。
2. **模板变量 / Processor 参数 / `generate()` 参数的区分**：§4 明确 `enable_thinking` 是聊天模板变量、不是 `generate()`/`generation_config` 的正式参数；`from_messages(**kwargs)` 是否透传未证实（06A 称不透传）。区分正确。
3. **不把 `enable_thinking=False` 当作可用方案**：方案 B 结论"待验证……不得在本阶段声称可行"；R2 列为高风险待实测。正确。
4. **绕过 `from_messages` 的代价**：方案 B 指出直接 `tokenizer.apply_chat_template` 会跳过 `process_vision_info`/`pixel_values` 组装、图像路径不可用——与 06A 记录的 `from_messages` 内部流程（先 `process_vision_info` 再 `apply_chat_template` 再 `self(images=…)`）一致，推断成立。
5. **方案 C 的条件性**：明确"在无实测格式前无法确定其规则，故当前不能实施"，仅给设计约束不实施。正确。
6. **禁止猜测**：设计约束第 3 条禁止从 thinking/解释文本推断 `action`/`target`/坐标/方向/任何参数，"只能定位并取出模型中已存在的 JSON，不能生成或补全"。约束充分。
7. **失败关闭与不放宽 parser**：约束第 4、5 条规定不确定情形抛 `ModelOutputError` 且不触发 Host；桥接层通过后仍须经既有 `parse_model_output` + `AgentIntent`。充分。
8. **空输出语义**：约束第 2 条规定空/空白必须继续作为循环显式停止信号、不得改写。与 §5.2 的语义区分前后一致。
9. **先观察后修改**：08B-1 断言严格限定为"返回 str / parser 接受与否及异常类型 / Host 从未被调用"，不做剥离、不改 parser。正确。

**关于核心安全判断的证据核查**："在当前严格 parser 下，即使输出含 thinking 包装，系统也应拒绝而不是尝试执行"——该判断的支撑有两层，且两层均经本评审独立核实：

- **结构性**：`parse_model_output` 只接受"周围仅空白 的单个 JSON 对象"（`json.loads` 对任何前导非空白文本抛 `JSONDecodeError` → `ModelOutputParseError`）。因此拒绝保证**不依赖 thinking 的具体格式**——`<think>` 标签、裸推理文本、markdown 围栏等一律同等被拒。报告 §5.1 已以 `[直接证据]` 记录这一结构契约。
- **端到端实例**：T8 三个测试（本评审读取 `test_zdtaichu_backend.py:592-663`）断言 `<think>\nreason about the lot\n</think>\n\n{json}` 被后端逐字返回（不剥离）、被真实 parser 以 `ModelOutputParseError` 拒绝、且 `run_parking_intent` 抛出时 `requests == []`（Host 零调用）。

T8 确实只覆盖一种具体 `<think>` 格式，但报告的通用安全结论建立在 §5.1 的结构契约之上，T8 是其实例化验证——技术判断成立，无需重构。一条可选的措辞增强见 4.2-N2（在 §14 明确该保证来自结构属性而非格式枚举）。

**是否发现问题**：无。该节是报告的核心，判断准确、克制、证据锚定清楚。

### E. 生成参数与输入格式建议 — `CONFIRMED_WITH_SCOPE_LIMIT`（仅措辞）

1. **显式参数 vs 默认参数的区分**：经源码核实，`zdtaichu_backend.py:313-317` 向 `model.generate` 仅显式传 `max_new_tokens` 与 `do_sample`（默认值定义于 `:70-71`、暴露为构造参数 `:283-284`）；其余（top_k/top_p/temperature/repetition_penalty/eos）均未设置、由模型 generation_config 提供。报告 §7 表格与源码完全一致。
2. **`do_sample=False` 的定位**：报告将其表述为"建议 08B 初始配置（最小、可复现）"、"未声称任何参数组合已达最佳效果"，未冒充生产最优参数。正确。
3. **确定性表述**：§7 括注"贪心解码 → 确定性、可复现"——在单机单轮准入验证语境下成立，但报告同节又把"自定义 `GenerationMixin` 是否接受显式 `do_sample=False` 且行为如预期"列为待验证，两处存在轻微的内部张力。属措辞级问题（建议 N2），不构成实质错误：报告未声称跨环境必然逐位一致。
4. **`max_new_tokens=1024` 不足风险**：明确列为待实测第一项（thinking 冗长 → JSON 截断 → 解析失败），并"不得据此提前调参，须先观察"。充分。
5. **输入组合**：`zdtaichu_backend.py:179-208` 核实——图像原样转发（str/bytes 被 `UntrustedImageInputError` 拒绝）、单一 text part 为 `"\n".join` 过滤空部分、图像在前文本在后、全空输入在 runtime 加载**之前**抛 `ModelCallError`。报告描述与实现逐点一致。
6. **无格式指令缺口（R3）**：`__main__.py:76` 默认 `"park at the target"`，`app.py` 原样传递，管道全程无任何 JSON 契约要求——报告的关键缺口发现属实且重要。
7. **建议与实测结论的区分**：§8 明确"无证据表明该组合能产生符合契约的输出 `[尚未验证]`"，格式指令建议仅为 08B 观察手段（"判断模型在最优提示下能否遵循契约"）；所有输入格式改动保留为"独立、经批准的后续变更"。区分清楚。
8. **参数建议的适用范围**：限定于 08B 第一阶段诊断（"这正是 08B 第一阶段的判据"），未外推。

**是否发现问题**：仅一条措辞备注（4.2-N2）。

### F. 08B 准入清单与最终状态 — `CONFIRMED`

1. **规划 vs 执行的区分**：§9 结论（第 3 项硬件满足、第 1 项部分、第 2/4/5/6/7/8 项为"08B **执行**的硬前置"）、R5（"高（阻断执行）……不阻断 08B **规划**"）、§14（"08B 执行另有硬前置……但不阻断 08B 规划"）三处一致。
2. **分别批准事项**：§11 第 2/3/4 步（依赖安装、Processor-only 加载与代码审阅、资产获取与 `trust_remote_code` 执行）每步"单独授权、独立停止"。
3. **08A 不授权 08B**：§9 第 6 项"未授权"；§13 未执行声明；§14 明确执行前置未满足。
4. **环境证据范围**：GPU/显存/驱动（本评审重跑 `nvidia-smi` 一致）、Python 版本、依赖缺失、无模型缓存、注入缝（`backend_factory`/`host_client_factory`，经 `app.py`/`pipeline.py` 核实存在）——全部准确，且"未负载验证""未测试连通性"等边界如实保留。
5. **未完成事项的状态**：清单中无一被提前填为"已通过"；"部分确认""环境已确认，运行时未验证""未定（本报告已给框架）"等分级恰当。
6. **`ACCEPTED_WITH_NOTES` 作为 08A 最终状态**：适当。08A 是只读决策任务，六项交付完成、无实质错误；待办（R1–R9）为该阶段固有开放项且已被如实追踪。不得以"真实模型未加载/未推理"否定 08A——报告本身也未如此主张。
7. **过强措辞**：未发现影响准入判断的过强措辞；候选微调见第 4 节。

**是否发现问题**：无实质问题。

---

## 4. 必须修订项与非阻断备注

### 4.1 必须修订项

**未发现必须修订项。**

### 4.2 非阻断备注（不改变主结论，供下版措辞参考）

- **N1（§9 第 2 项 / E10）**："`vln-zdtaichu` 当前仅有 `packaging`"——实测该环境还装有 `pygame`、`setuptools`、`wheel`、`pip`。实质结论（torch/transformers/torchvision/timm/Pillow 等推理依赖均未安装）成立，但"仅有 packaging"字面不准。最小修订："仅有 `packaging` 等非推理依赖（另有 pygame/setuptools/wheel/pip）；torch/transformers 等推理依赖均未安装"。
- **N2（§7）**："贪心解码 → 确定性、可复现"宜加"预期"，与同节"自定义 `GenerationMixin` 是否接受显式 `do_sample=False` 且行为如预期 `[尚未验证]`"保持一致。最小修订："贪心解码 → **预期**确定性、可复现（自定义 generate 行为待 08B 验证）"。
- **N3（§14，可选）**："对 thinking 包装输出，现有系统失败关闭（T8 断言）"可补一句说明该保证的真正基础是 parser 的结构属性（只接受周围仅空白的单个 JSON 对象，见 §5.1），T8 是其端到端实例之一——避免读者误以为保证仅覆盖被枚举的 `<think>` 格式（实际覆盖任意包装形式，结论比字面更强而非更弱）。
- **N4（§5.4，可选）**：④ 行标题"已通过安全校验、可提交执行"可改为"①②③ 全通过，可构造并提交 Host 请求（执行授权在 Host 侧）"，使行标题与紧随的限定段落一致，消除孤立引用该行时的歧义。

---

## 5. 三项最终判断

1. **`M1-VLN-MODEL-08A` 决策规划是否完成？——是。** 任务书要求的只读调查与六项交付全部完成；关键事实经本评审独立抽查（git 基线哈希、parser/契约源码、失败关闭边界、T8、测试计数、环境证据、06A 引用逐项）均获证实；模型侧结论的证据上界（依赖 06A 历史报告）被如实声明。

2. **该报告是否足以支持负责人决定是否进入 08B 规划？——是。** 冲突三方案的证据等级、推荐路线（先观察、不修改）、08B 分步最小方案与红线、准入清单的逐项状态均足以支撑该决策；使用时应带着 R4 的已知限制（模型侧契约未经本会话独立复核，08B 执行前宜在 Processor-only 加载与代码审阅步骤中顺带复核关键契约点）。

3. **`M1-VLN-MODEL-08B` 真实推理执行准入是否已经满足？——否。** 依赖安装、模型资产获取、`trust_remote_code` 自定义代码审查与执行授权、真实推理授权均未完成；输出契约与 thinking 冲突的实测裁定也未发生。报告对此的记录准确，且 08A 本身明确不构成 08B 执行授权。三项判断不应合并：第 1、2 项为"是"与第 3 项为"否"同时成立，正是本报告边界纪律的体现。

---

## 6. 范围遵守声明

本评审严格限定于 M1-VLN-MODEL-08A 任务及其交付报告的六个方面（A–F），未对 VLN-AVP 整体架构、Agent-Kernel 并发/生命周期/K0 状态、M1-VLN-FUNCTION-03 / 06A / 07A 的历史实施、08B 各步执行方案做重新设计或全面审计；未要求重构 07A 适配器；未涉及 ROS2/Nav2/实体部署。全程只读：未修改任何源码、测试、配置、依赖清单或既有报告；未安装依赖、未下载/加载模型、未执行真实推理或自定义代码；未执行任何 Git 写操作；未联网。唯一写入为本评审报告新文件（写入前确认 `docs/M1-VLN-MODEL-08A_REVIEW_GLM53.md` 不存在）。

**范围外备注（一句，不展开）**：`vln-zdtaichu` 环境中存在 `pygame` 与本管道无引用关系，属环境治理事项，不影响 08A 任何结论。
