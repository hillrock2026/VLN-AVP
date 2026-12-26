# M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT

## 1. 任务摘要与最终状态

**最终状态：`M1-VLN-MODEL-07A_IMPLEMENTED`**

新增了一个真实 `ZDTaichu5.0-9B` 的 :class:`InferenceBackend` 实现，并配以 50 项**离线**单元测试全部通过。实现在不加载模型、不安装依赖、不联网、不执行 `trust_remote_code` 的前提下，把 06A 确认的调用契约（`from_messages` → `generate` → 剔除输入 token → `batch_decode`）**准确、可注入、可测试**地接入现有 VLN-AVP 链路，并保持严格的 JSON / `AgentIntent` 验证与失败关闭边界。

按件状态标记：

| 交付件 | 状态 |
|---|---|
| 适配器 `src/vln/vlm/zdtaichu_backend.py` | `IMPLEMENTED_AND_TESTED`（离线单元测试） |
| 真实加载路径 `load_zdtaichu_runtime` | `IMPLEMENTED_NOT_RUNTIME_VERIFIED`（已实现，未运行） |
| thinking / 纯 JSON 冲突 | `BLOCKED_PENDING_OWNER_DECISION`（按任务要求未自行处理） |
| 真实模型推理 / 依赖安装 | `NOT_IMPLEMENTED`（本任务禁止） |

**不得**将本报告的 fake-runtime 测试表述为真实模型验证：真实推理、真实 Processor、真实权重与 CUDA 组合均**未运行、未验证**。

## 2. 实际工作区和基线

实施窗口：2026-10-15 12:07:37–12:11:17 UTC（20:07:37–20:11:17 CST）。

| 项 | 实施前 | 实施后（写本报告前） |
|---|---|---|
| 仓库根 | `/home/gaosong/Agentic_Program/VLN-AVP` | 同 |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` | 同（未变） |
| `git status --short` SHA-256 | `f4ad02cfd7996dc39dc98a0132de7374f6ca71aff13b09ae17db3ee8315b8df8` | `74dfd8d139c808e688a12ced0ea6b7929ac3292f604f706ea89f604bdad398b3`（因新增本任务文件而变化） |
| 条目（M / ??） | 8 / 38 | 8 / 39 |
| 暂存区 | 空 | 空（未接入暂存区） |
| stash | 空 | 空 |
| 解释器 / 测试工具 | `/home/gaosong/anaconda3/bin/python` 3.13.5，pytest 8.3.4 | 同 |

基线说明：相对上一次任务（06A），工作区多出一个**用户**落盘的未跟踪文件 `docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`（37→38 ??），本任务**未触碰**它。`src/vln/vlm/` 包整体为未跟踪目录（`git ls-files` 对 `src/vln/vlm/__init__.py` 报 “未匹配任何 git 已知文件”），因此对其中文件的修改不改变已跟踪状态。

## 3. 修改文件及逐文件修改理由

| 文件 | 类型 | 理由 |
|---|---|---|
| `src/vln/vlm/zdtaichu_backend.py` | **新增** | 现有仓库只有 `InferenceBackend` Protocol（`zdtaichu_client.py:137-150`），**不存在任何真实实现**。新增单文件承载真实调用契约：可注入 runtime 工厂、惰性加载、消息构造、网络输入防护、生成/切片/解码与错误映射。 |
| `src/vln/vlm/__init__.py` | 修改（未跟踪文件的既有文件） | 仅新增对新模块公共符号的导入与 `__all__` 条目，并补一行模块文档；与本包既有导出风格一致（`model_client` / `zdtaichu_client` 均已导出）。**未改动任何既有导出或行为。** |
| `tests/vln/test_zdtaichu_backend.py` | **新增** | T1–T8 的离线单元测试（fake runtime），覆盖惰性初始化、输入构造、Processor/生成/解码调用契约、错误路径、网络输入限制、失败关闭边界。 |
| `docs/M1-VLN-MODEL-07A_IMPLEMENTATION_REPORT.md` | **新增** | 本报告（任务 §十 指定的落盘交付物）。同名文件实施前不存在，无覆盖。 |

**未修改**：`pyproject.toml`（未新增任何依赖、`dependencies` 仍为 `[]`）、`pipeline.py`、`model_output.py`、`agent_intent.py`、`observation.py`、`zdtaichu_client.py`、`model_client.py`、`app.py`、`__main__.py`、任何现有测试、`Agent-Kernel/`。

## 4. 适配器的职责与调用路径

`ZDTaichuBackend.generate(observation: PreparedObservation, instruction: str) -> str` 严格实现现有 `InferenceBackend` Protocol（已由测试 `isinstance(backend, InferenceBackend)` 断言）。职责与边界：

```
ZDTaichuBackend.generate(prepared, instruction)
  1. _build_messages(prepared, instruction)        # 文本/图像 -> Qwen 风格 messages；含网络输入防护
  2. _load_runtime()                               # 惰性、至多成功加载一次（见 §5）
  3. processor.from_messages(messages, return_tensors="pt")
  4. _move_to_model_device(inputs, model)          # 若输入对象支持 .to 且模型有 .device
  5. with inference_context(): model.generate(**inputs,
         max_new_tokens=self.max_new_tokens, do_sample=self.do_sample)
  6. _strip_prompt_tokens(output_ids, inputs)      # output_ids[:, prompt_len:]
  7. processor.batch_decode(generated, skip_special_tokens=True)
  8. _first_decoded_text(texts) -> str             # 原样返回
```

适配器**不**构造 `AgentIntent`、**不**解析/修复 JSON、**不**调用 Host/Capability/Runtime/Agent-Kernel、**不**实现第二套停车解析逻辑、**不**放宽输出契约，返回普通 `str`。第 3–8 步全部通过 `**inputs` 与 `batch_decode` 传递 Processor 产出的字段——**不手工丢弃** `input_ids`/`attention_mask`/`pixel_values`/`image_grid_thw`/`mm_token_type_ids` 中的任何字段。

与既有链路的衔接（测试 `test_valid_output_drives_the_real_pipeline_without_bypassing_it` 覆盖）：`ZDTaichuModelClient(backend_factory=…)` → `run_parking_intent` → 真实 `parse_model_output`/`AgentIntent` → `build_request` → Host（测试中为 fake）。

## 5. 惰性初始化和依赖注入机制

- `ZDTaichuBackend` 的构造**不**加载任何模型：`runtime_factory` 只在首次 `generate` 时调用一次并缓存（`_load_runtime`），与 `ZDTaichuModelClient._load_backend` 同构。测试证明：构造后 `factory.calls == 0`；两次 `generate` 后 `factory.calls == 1`。
- **加载失败的重试语义**：失败时缓存槽保持为空，下一次 `generate` 会再次调用工厂——**严格沿用现有客户端契约**（`ZDTaichuModelClient._load_backend` 同样在失败后不缓存）。测试 `test_load_failure_is_a_model_call_error_and_the_next_call_retries` 显式覆盖，未擅自改为“缓存失败”。
- **注入点**：
  - `runtime_factory: Callable[[], ZDTaichuRuntime]` —— 处理器/模型的来源，测试注入 fake。
  - `inference_context: Callable[[], AbstractContextManager]` —— 唯一与 torch 相关的关注点（`torch.inference_mode()`）；默认实现**在调用时**才 `import torch`，因此模块导入、构造与测试收集都不触碰推理栈。
- **不在导入期加载**：`torch`/`transformers` **仅**在 `load_zdtaichu_runtime` 内导入；结构测试断言导入 `vln.vlm.zdtaichu_backend` 后 `torch`/`transformers`/`PIL`/`vln.client`/`vln.ipc` 均不在 `sys.modules`。
- **模型加载契约（已实现，未运行）**：`load_zdtaichu_runtime(model_id=MODEL_ID, revision=MODEL_REVISION, *, use_fast=False, torch_dtype="bfloat16", device_map="auto", attn_implementation="sdpa", trust_remote_code=True)`。**revision 固定为不可变 commit SHA** `bc125a9819a421755f4dcebe498eb81c139b65a3`（测试断言其非 `main`/`master`、长度 40、可解析为十六进制），参数取自 06A 的官方 README 证据。该函数在本任务中**从未被调用**。

## 6. 图像与文本输入处理

`_build_messages` 将 `PreparedObservation` 映射为单条 user 消息：

- `images` 中每个元素 → `{"type": "image", "image": <原对象>}`（**原样转发**，不复制、不编码、不隐式下载）。
- 文本 → 一个 `{"type": "text", "text": <观察文本 + 指令>}`，二者以 `"\n"` 连接（非空部分）。
- 内容顺序保持“图像在前、文本在后”。
- 空输入（无文本、无图像）→ 失败关闭（`ModelCallError`），且发生在加载 runtime 之前。

**网络安全边界（依 06A 的 `vision_utils.fetch_image` 证据）**：`http(s)://` 形式的图像会让 `vision_utils` 执行 `requests.get`，因此本适配器**在送入 Processor 之前**拒绝：

| 输入 | 结果 |
|---|---|
| `str` 且以 `http://` / `https://` 开头（含大写、含前后空白） | `UntrustedImageInputError`（URL） |
| 其它 `str`（本地/`file://` 路径） | `UntrustedImageInputError`（路径）——本最小适配器不接受字符串路径输入 |
| `bytes` / `bytearray` | `UntrustedImageInputError`（不做隐式图像识别） |
| 其它对象（如 PIL 图像） | 原样转发给 Processor |

`UntrustedImageInputError` 继承 `ModelCallError`，因此既有失败关闭规则不变；错误消息**不回显**输入值（测试用带凭证的 URL 断言无泄漏）。全部防护测试断言：拒绝时 `factory.calls == 0` 且 `processor.from_messages` **未被调用**——不存在隐式下载路径。未新增视频/多图协议。

## 7. 生成与解码契约

- **生成参数**：`max_new_tokens=1024`、`do_sample=False`，默认值取自 06A 记录的官方 README 示例（`model.generate(**inputs, max_new_tokens=1024, do_sample=False)`）。
  **差异已如实保留、未伪装为解决**：`generation_config.json` 的默认是 `do_sample=true, top_k=20, top_p=0.95, temperature=1.0`。二者不一致且运行时行为未验证，因此两组值都作为**构造参数**暴露（可测试、可覆盖），而不是隐藏默认。测试分别断言默认值与覆盖值。
- **输入 token 剔除**：读取 `inputs["input_ids"].shape[1]` 作为提示长度，取 `output_ids[:, prompt_len:]`（与官方示例 `output_ids[:, inputs["input_ids"].shape[1]:]` 一致）。测试断言切片键恰为 `(slice(None), slice(prompt_len, None))`，并对不同提示长度得到不同切片。
- **解码**：`processor.batch_decode(generated, skip_special_tokens=True)`，取 `[0]`。测试断言 `skip_special_tokens is True`，且送入解码的是切片结果对象。
- **输出结构校验**：`output_ids` 不可切片、Processor 输出缺 `input_ids`、`input_ids` 无二维形状、提示长度非非负整数、解码结果非序列/为空、解码首元素非 `str` —— 全部抛出明确的 `ModelCallError`。
- **空字符串的语义**：解码结果恰为 `""` 时**原样返回**（不是错误）。理由：`run_parking_loop` 把空输出当作模型“显式停止”（`pipeline.py:214`），若在此处改为异常会破坏既有循环契约。此为**有据的决定**（源码 `pipeline.py:214-215`），并在测试中固定。禁止的“编造空字符串掩盖失败”行为不存在——异常路径一律抛出，不返回任何文本。

## 8. thinking / 纯 JSON 冲突的处理状态

**状态：`BLOCKED_PENDING_OWNER_DECISION`。**

- 已只读检查 `docs/decisions/`：仅 `M1-03B0_AGENT_INTENT_V1_DECISIONS.md` 与 `M1-04B0_PARKING_MOVE_STUB_DECISIONS.md`，**不存在**任何关于 `enable_thinking` / thinking 剥离的负责人批准决策。
- 因此按任务 §五要求**未实现任何剥离策略**：适配器把解码文本**原样**返回，不剥离 `<think>`、不放宽 `parse_model_output`、不从自然语言猜测坐标/动作、不修改解析器。
- 测试覆盖现有拒绝行为：`<think>…</think>\n\n{json}` 形式的输出被真实 `parse_model_output` 以 `ModelOutputParseError` 拒绝，且在 `run_parking_intent` 中**不会**构造 Host 请求 / 触发 Host（`requests == []`）；同时断言后端**未**剥离该前缀（返回值与 `batch_decode` 输出逐字相等）。
- **未声称**真实模型输出已满足项目 JSON 契约。

## 9. 错误处理与失败关闭

所有失败路径映射为 `ModelCallError`（或更具体的 `UntrustedImageInputError`），保留 `__cause__`，**绝不**返回伪造文本或固定停车动作：

| 阶段 | 触发 | 抛出 |
|---|---|---|
| 运行期加载 | 工厂抛异常 / 返回非 runtime / 返回 `None` | `ModelCallError`（保留 `__cause__`） |
| 输入构造 | 非 `PreparedObservation`、`text` 非 `str`、`images` 非序列、`instruction` 非 `str`、空输入 | `ModelCallError` |
| 网络输入 | URL / 字符串路径 / `bytes` 图像 | `UntrustedImageInputError`（`ModelCallError` 子类） |
| 设备迁移 | `.to(device)` 抛错 | `ModelCallError` |
| Processor | `from_messages` 抛错 | `ModelCallError` |
| 生成 | `generate` 抛错 | `ModelCallError` |
| 切片 | 缺 `input_ids` / 形状非法 / 不可切片 | `ModelCallError` |
| 解码 | `batch_decode` 抛错 / 返回空 / 首元素非 `str` | `ModelCallError` |

边界保证：解析/校验由既有 `parse_model_output` + `AgentIntent` 负责，适配器不参与；若原始输出非法，`run_parking_intent` 在构造 `HostClient` **之前**抛出，Host 不被调用（测试 `test_invalid_model_output_never_reaches_the_host`）。拒绝消息不含 `{`（不产生“看起来像 JSON”的伪造内容）。

## 10. 新增测试与执行结果

新增文件：`tests/vln/test_zdtaichu_backend.py`（**50 项测试**）。覆盖 T1–T8 + 结构/契约不变量：

| 组 | 覆盖 |
|---|---|
| T1 惰性初始化/注入 | 构造不加载；一次加载并缓存；失败→`ModelCallError` 且下次重试；工厂返回非 runtime/`None` 被拒；满足 `InferenceBackend` Protocol |
| T2 输入构造 | 文本+指令合成单条 user 消息；图像原样转发；图文顺序；空输入/非法 observation/非法 instruction/非法 images 被拒 |
| T3 Processor 调用 | `from_messages(messages, return_tensors="pt")`；输出经设备迁移后原字段转发 |
| T4 生成调用 | 默认 `max_new_tokens=1024`/`do_sample=False`；可配置；输入构造失败时**不加载** runtime |
| T5 切片与解码 | 切片键精确；`skip_special_tokens=True`；不同提示长度不同切片；空解码文本原样返回 |
| T6 错误处理 | 加载/输入/设备/Processor/生成/切片/解码各失败路径；空解码/非 str 元素/裸 str 结果；失败不产生伪造 JSON |
| T7 网络输入限制 | `http(s)` URL（大小写/空白）、字符串路径、`bytes` 均被拒；拒绝发生在任何 Processor/网络调用之前；错误不泄漏输入值 |
| T8 输出边界 | 原样返回不剥离 think；think 前缀被严格解析器拒绝；合法输出解析为 `AgentIntent`；非法输出不触 Host；合法输出走完整真实管线 |
| 结构/不变量 | revision 为 40 位十六进制 SHA（非 `main`/`master`）；默认 inference context 可用；导入模块不拉入 `torch`/`transformers`/`PIL`/`vln.client`/`vln.ipc` |

**实际执行的命令与结果**（本会话实测，退出码即所列）：

| 命令 | 结果 | 退出码 |
|---|---|---|
| `/home/gaosong/anaconda3/bin/python -m pytest tests/vln/test_zdtaichu_backend.py -q` | **50 passed** | 0 |
| `/home/gaosong/anaconda3/bin/python -m pytest tests/vln -q` | **291 passed** | 0 |
| `/home/gaosong/anaconda3/bin/python -m pytest tests/integration -q -rs` | **23 passed, 39 skipped** | 0 |
| `/home/gaosong/anaconda3/bin/python -m pytest -q` | **314 passed, 39 skipped, 0 failed** | 0 |

（实现过程中该新增文件先出现 16 项失败——原因是我自己的测试脚手架让 fake `batch_decode` 返回了 `str` 而非 `list`；修正脚手架后全部通过。这是**本次实现导致的失败并已修复**，非环境缺失。）

## 11. 现有回归测试结果

- `tests/vln`（含新增件）291 passed。
- `tests/integration`：23 passed；**39 skipped**，全部原因是 `VLN_KERNEL_HOST_EXE is not set`（`test_kernel_host.py` 34 项、`test_vln_loop_e2e.py` 3 项等）。
- 未修改任何现有测试、配置或生产代码以促成通过。
- **我未设置 `VLN_KERNEL_HOST_EXE`**：任务 §八 明令禁止“直接调用真实 Host”，为保守起见不启动 `kernel_host` 进程；按任务 T9“依赖缺失则记录并停止在该范围”，此处记录跳过而非安装/构造依赖。
- 未区分出的其它失败：**无**（0 failed）。

## 12. 未完成事项与阻断

| # | 事项 | 状态 | 性质 |
|---|---|---|---|
| B1 | thinking / 纯 JSON 冲突 | `BLOCKED_PENDING_OWNER_DECISION` | 需负责人决策（关闭 thinking 的可行路径，或批准后端显式、可测试的剥离策略） |
| B2 | `do_sample` / 生成参数取值 | 未决 | `generation_config`(true) vs README(false)；已暴露为参数，取值待决策 |
| B3 | 真实依赖安装 | `NOT_IMPLEMENTED` | 禁止；另需授权（05A 仅证可解析） |
| B4 | 模型资产（权重/Processor）获取 | `NOT_IMPLEMENTED` | 禁止；本机无资产 |
| B5 | `trust_remote_code` 执行授权 + 逐行代码审计 | `NOT_IMPLEMENTED` | 06A 已列为未授权/未全量审阅 |
| B6 | 运行时兼容性（py3.13.16 + transformers 5.3.0 + torch 2.10.0+cu129，CUDA） | `NOT_VERIFIED` | 需真实安装/加载 |
| B7 | 真实模型单轮推理 | `NOT_IMPLEMENTED` | 本任务禁止 |
| B8 | 消息文本合成格式（观察文本与指令以 `"\n"` 连接） | 有据决定，未验证 | 无官方契约；如与负责人预期不符需调整 |
| B9 | 集成 Host 测试未运行 | 记录 | `VLN_KERNEL_HOST_EXE` 未设；保守未启动 Host |

## 13. 工作区保护核验

| 项 | 结果 |
|---|---|
| HEAD / 分支 | `a9ef90ae…` / `main` —— **未变** |
| 暂存区 | 空 —— **未变** |
| stash | 空 —— **未变** |
| 既有未提交修改（8 项） | 全部保留，未触碰 |
| 既有未跟踪文件 | 全部保留（含用户新增的 `docs/M1-VLN-MODEL-06A_READ_ONLY_REPORT.txt`，本任务未触碰） |
| 本任务新增/修改 | 恰为 §3 所列 4 个文件：`src/vln/vlm/zdtaichu_backend.py`、`src/vln/vlm/__init__.py`、`tests/vln/test_zdtaichu_backend.py`、本报告 |
| 依赖安装 | **无**（`vln-zdtaichu` 仍为 packaging/pip/setuptools/wheel 四个基础包；未运行任何 pip） |
| 模型资产下载 | **无** |
| 模型加载 / 真实推理 / `trust_remote_code` | **无** |
| Git 写操作 | **无**（未 `add`/`commit`/`push`/`reset`/`clean`/`checkout`/`stash`） |
| 非预期文件变动 | 未发现（`find` 仅列出上述 3 个源文件；`__pycache__` 与 `.pytest_cache` 均在 `.gitignore` 内） |

说明：`git status --short` 的 ?? 计数由 38 增至 **40**（写入本报告后）—— 分别是 `tests/vln/test_zdtaichu_backend.py` 与本报告（`docs/` 与 `tests/vln/` 未被整体折叠）；`src/vln/vlm/zdtaichu_backend.py` 位于已折叠的未跟踪目录 `src/vln/vlm/` 内，不改变顶层计数；对 `src/vln/vlm/__init__.py` 的修改发生在未跟踪文件上，不改变已跟踪状态。**未通过清理或恢复制造“干净工作区”。**

## 14. 下一步建议

1. **负责人决策 B1/B2**（必须）：确定 thinking 处置（优先验证 `enable_thinking=False` 是否可经 chat template 生效；否则批准后端显式、可单测的剥离策略）与 `do_sample`/`max_new_tokens` 取值。在此之前**不得**向 Host 提交真实模型原始输出。
2. **单独授权依赖安装**（05A 的 `--dry-run` 已证可解析）；安装后用 `pip check` 与 import 冒烟验证 B6。
3. **单独授权 revision `bc125a98…` 的 Processor-only 加载**与逐文件代码审阅（不加载权重、不 `generate()`）。
4. **单独授权资产获取**（权重约 18.3 GiB，含 SDH-256 校验）与**单轮真实推理**验证：单图 + 指令 → 非空 `str` → `parse_model_output` 接受或按契约拒绝且不触 Host。
5. 若需覆盖既有集成 Host 链路：在单独授权下设置 `VLN_KERNEL_HOST_EXE` 运行 `tests/integration/`（本任务保守跳过）。
6. 本报告交付后停止；**不**自动进入安装、下载、远程代码审计或真实推理。
