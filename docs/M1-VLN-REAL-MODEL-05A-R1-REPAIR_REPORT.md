# M1-VLN-REAL-MODEL-05A-R1 — 05A 评审问题纠偏与最小修复报告

- 任务：`M1-VLN-REAL-MODEL-05A-R1`
- 被纠偏对象：`docs/M1-VLN-REAL-MODEL-05A 只读核查报告.txt`（2026-10-16 14:35，11,835 B，**未修改**）
- 依据评审：`docs/M1-VLN-REAL-MODEL-05A 只读核查报告_REVIEW_GLM53.md`（2026-10-16 14:46，17,729 B，**未修改**，裁定 `REJECTED`：BLOCKER 1 / MAJOR 1 / MINOR 3 / NOTE 5）
- 本报告：新建（写入前确认目标路径不存在）
- 报告时间：2026-10-16（本会话）

---

## 1. 任务范围与禁止事项

**范围内**：核对 GLM-5.3 复审指出的可证实程序问题；修复烟雾测试输入构造；修复 thinking 参数传递；执行相关**离线**测试；补披露真实执行历史证据；新建本报告。

**本轮未执行且被明确禁止（全程遵守）**：模型加载、`from_pretrained`、模型仓库自定义代码导入、`model.generate`、真实推理请求、Host/Runtime/Capability/Stub 执行；对运行中的 `taichu_server` 的任何请求、启停、重启或修改；依赖安装/升级；联网下载；Git 写操作（reset/clean/checkout/stash/commit/push）；对独立上游仓库 `hillrock2026/Agent-Kernel` 的任何读写；crontab、自启动、防火墙、端口、密钥的修改；打印或复制任何明文凭据。

**只读取样方式**：`ps`/`/proc`/`ss`/`stat`/`find`/文本读取/`sha256sum`/`nvidia-smi`/`crontab -l`/`git status|diff|reflog`。所有 Python 调用均加 `-B`，输出仅打印到终端。

---

## 2. 开始时的 Git 状态与证据保全

- 分支 `main`，HEAD `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`，与 `origin/main` 同步；`git stash list` 为空。
- 已跟踪改动 8 个（与 05A 报告一致）：`.gitignore`、`pyproject.toml`、`runtime_host/kernel_host.cpp`、`src/vln/client/__init__.py`、`src/vln/client/host_client.py`、`src/vln/ipc/errors.py`、`tests/integration/test_kernel_host.py`、`tests/vln/test_ipc_client.py`（合计 763 insertions / 13 deletions，**本轮前后完全一致**）。
- 未跟踪项（含 `Agent-Kernel/`、40+ docs 报告、`src/vln/vlm/`、`src/vln/intent/` 等）全部保留，无删除、无覆盖、无移动。
- **证据保全**：`/home/gaosong/taichu_server/`（含 `server.py`、`start.sh`、`stop.sh`、`status.sh`、`README.md`、`server.log`、`server.pid`）、`/home/gaosong/zd_load_test.py`、`/home/gaosong/zd_load.log`、`/home/gaosong/.cache/huggingface/modules/`、`/tmp/zdt-verify/`、`/tmp/vln-02c-source-trust/ms-files.json`、`/tmp/vln-04b/fetch15.sh`、`/home/gaosong/models/ZDTaichu5.0-9B/` —— 本轮全部 mtime 未变（见 §3 与 §8 的 write-check）。唯一新增写入为本报告与 §7 列出的三个仓库内文件。
- `git reflog` 仅含初始 `clone` 记录 —— 无提交、无 reset、无 stash。

---

## 3. 真实加载、生成、服务启动与接口调用的证据时间线

分级：`CONFIRMED`（可复核直接证据）/ `SUPPORTED`（多项互证）/ `UNKNOWN` / `CONFLICT`。

| 时间（2026-10-16） | 证据（本轮实测） | 事实 | 级别 |
|---|---|---|---|
| 12:22 / 12:29 | `docs/M1-VLN-REAL-MODEL-04A_READINESS_CHECK.md`、`…04B_ASSET_COMPLETION_AND_STAGE_GATES.md` | 记录 G3 `BLOCKED`、G4/G5 `NOT_STARTED`；此时**无**任何加载/服务痕迹 | `CONFIRMED` |
| 13:03:14 | `~/zd_load_test.py`（2,027 B，mtime 13:03:14.755） | 一个真实加载测试脚本被写入（内容含本地模型目录 + `trust_remote_code`） | `CONFIRMED` |
| 13:03:22.296–13:03:25.195 | `~/.cache/huggingface/modules/transformers_modules/ZDTaichu5_dot_0_hyphen_9B/`：7 个 `.py`（configuration/cradio_config/processing/vision_utils/image_processing/modeling/cradio_model，大小与本地资产一致）+ 3 个 0 字节 `__init__.py` 桩 + 8 个 `__pycache__/*.cpython-313.pyc`（含 `modeling` 40,778 B、`cradio_model` 40,031 B） | transformers `trust_remote_code` 动态模块复制 + **编译/导入执行**了自定义代码（`.pyc` 存在即证明导入发生） | `CONFIRMED` |
| 13:03:35.894 | `~/zd_load.log` 尾部 `ALL_OK`；正文含 `config: ZDTaichu5_0_Config`、`processor: ZDTaichu5_0_Processor`、`Loading weights … 818/818`、`loaded in 9.6s`、双卡 `device_map`（层 0-13→卡0、14-31+其余→卡1）、`dtype: torch.bfloat16`、`mem: 8.1GB / 25.3GB`、`PROMPT: '…<|im_start|>assistant\n<think>\n'`、`GEN_TIME: 4.0s for 64 tokens`、生成输出为思考式中文文本 | **一次完整真实加载 + 真实生成已经发生**；且**默认提示词以 `<think>\n` 结尾**（thinking 冲突的实证） | `CONFIRMED` |
| 13:08 / 13:09 / 13:26:05 | `stop.sh`、`status.sh`、`server.py`（20,061 B） | OpenAI 兼容推理服务被创建 | `CONFIRMED` |
| 13:55:25 / 13:55:29 / 13:55:30 / 13:55:44 | `start.sh`（1,407 B）、进程 `3425359`（`vln-zdtaichu/bin/python server.py`，PPID 1，cwd `/home/gaosong/taichu_server`）、`server.pid`=`3425359`、`server.log` 中 `Model ready. device=cuda:0` | 服务被后台启动并**再次加载模型** | `CONFIRMED` |
| 13:57:42 | `README.md`（4,764 B） | 服务使用说明被写入 | `CONFIRMED` |
| 13:37–14:25 | `server.log`（54,580 B，mtime 14:25:22）：`GET /health 200`、来自 `10.64.29.182` 的 `POST /v1/chat/completions 200 OK`（多条，含 `401 Unauthorized` 与 `GET /v1/models 200`） | **服务成功处理了真实推理请求，其中包括来自其他主机的请求** | `CONFIRMED` |
| — | `crontab -l`：`@reboot sleep 25 && bash /home/gaosong/taichu_server/start.sh >> …/cron.log 2>&1` | 服务已配置开机自启持久化 | `CONFIRMED` |
| 14:35 / 14:46 | 05A 报告 / GLM-5.3 复审报告 | 05A 未披露上述任何一项 | `CONFIRMED` |
| 15:12–15:14（本任务） | `ss -ltnp`：`0.0.0.0:8100 users:(("python",pid=3425359,fd=71))`；`ps -p 3425359`：ELAPSED 约 1h22m；`nvidia-smi`：卡0 15,296 MiB、卡1 9,139 MiB 已占用，pid 3425359 两个进程分别占 15,200 / 8,056 MiB | **服务此刻仍存活并占用约 23 GB 显存**；`server.log` 自 14:25 后无新写入 | `CONFIRMED` |
| — | 卡 0/1 利用率 17% / 43–45%（连续两次采样），但期间无新 HTTP 记录 | 利用率归因 | `UNKNOWN` |

**对 05A 报告两处表述的补正**：
1. 05A 的 R5 称「`~/.cache/huggingface/hub` 不存在」——该时点属实，但**遗漏**了 `~/.cache/huggingface/modules/`（自 13:03 起存在，是 `trust_remote_code` 执行的直接物证）。`hub/` 至今仍不存在，`HF_*`/`TRANSFORMERS_*` 环境变量仍未设置。
2. 05A 的「未测量项：权重加载显存占用（本轮未加载）」与 `zd_load.log` 中已有的实测值（8.1 GB，加载后）以及当前服务的 15.2 GB + 8.1 GB 占用并存。

---

## 4. 执行归属与授权状态（四个命题分离）

| 命题 | 结论 | 依据 |
|---|---|---|
| P1 **是否发生了模型加载与生成** | `CONFIRMED`：是，至少两次（13:03 的 `zd_load_test.py`、13:55 的服务启动），且 13:03 已产生一次真实生成 | 动态模块缓存 + `zd_load.log` 全流程 + `server.log` `Model ready` + 显存占用 |
| P2 **某服务是否成功处理了请求** | `CONFIRMED`：是，`0.0.0.0:8100` 上的 OpenAI 兼容端点对 `10.64.29.182` 等来源返回 200 | `server.log` 访问记录 |
| P3 **谁发起了这些操作** | `UNKNOWN`：无法从文件系统证据裁定执行主体。`server.py`/`start.sh` 由会话之外的进程（PPID 1）启动；无 shell history、无审计记录被读取或可读取 | 证据仅能证明「发生了什么」，不能证明「谁做的」 |
| P4 **是否得到授权** | `CONFLICT`：仓库内**未发现**任何记录授权 13:03 加载、`taichu_server` 部署或对外暴露的文档（`grep` 全 `docs/` 仅 GLM 复审报告提及这些路径）；而 04B 报告（12:29）明确记录 G3 `BLOCKED`、G4/G5 `NOT_STARTED`。文档记录的授权状态与观测到的执行事实不一致 | 04B 报告 + `docs/` 全文检索 + crontab |

**本报告不将上述任何操作归因于特定执行者，也不断言其授权状态**；服务访问者身份、密钥使用者身份同样为 `UNKNOWN`。以上均为负责人待决事项（§10）。

---

## 5. 烟雾测试输入问题：根因、修复前后、测试证据（对应 MAJOR-1）

**根因（`CONFIRMED`，源码直读）**：`src/vln/vlm/zdtaichu_backend.py` 的输入校验在**任何运行时工厂调用之前**执行：

```python
parts = [part for part in (text, instruction) if part]
if not parts and not content:
    raise ModelCallError("empty ZDTaichu input: no text and no images")
```

05A 报告的推荐脚本使用 `PreparedObservation(text="")` 加空指令 → `parts=[]` 且 `content=[]` → **必然**在 `_load_runtime()` 之前抛 `ModelCallError`，脚本无法完成其唯一目的（该行为方向是 fail-safe 的，但脚本本身不可执行）。GLM-5.3 的判定成立。

**修复前（05A 原文）**：

```python
raw = backend.generate(PreparedObservation(text=""), "")
```

**修复后**（`tests/integration/test_taichu_smoke.py`，非空观测 + 明确指令）：

```python
_OBSERVATION = "a parking-lot scene: the target slot is ahead-left of the vehicle"
_INSTRUCTION = ("Output exactly one JSON object and nothing else, with the keys "
                'contract_version ("1"), intent_id, action ("parking.move") and '
                'target ({"x": <metres>, "y": <metres>, "heading": <radians>}).')
```

**测试证据（离线，全绿）**：
- `test_empty_observation_and_instruction_fail_before_any_load` —— 空输入抛 `ModelCallError("empty ZDTaichu input")`，且 `factory.calls == 0`、`from_messages`/`apply_chat_template`/`processor.__call__` 均**零调用**（证明失败先于加载，且不吞异常、不改契约）。
- `test_non_empty_observation_and_instruction_reach_the_processor` —— 修正后的输入到达处理器，且拼接文本逐字为 `"<观测>\n<指令>"`。
- `test_whitespace_only_observation_is_still_accepted_by_the_contract` —— 明确边界：只有**空**输入被拒绝，非空（含纯空白）字符串属契约内输入（不新增该校验，仅固化现状）。

**未以任何方式放宽契约**：未删除校验、未吞异常、未用空串绕过、未改动 `PreparedObservation`/`ModelCallError` 语义。

---

## 6. thinking 参数传递问题：根因、修复前后、测试证据（对应 MINOR-3）

**根因（`CONFIRMED`，双向源码直读）**
1. 模型侧 `processing.py:424` `from_messages(self, messages, return_tensors="pt", add_vision_id=True, **kwargs)`；其内部（`processing.py:488-493`）调用
   `self.tokenizer.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, add_vision_id=add_vision_id)` —— **不透传任何 `**kwargs`**；`from_messages` 的 `**kwargs` 最终流向 `processing.py:516-523` 的 `self(...)`（即 Processor `__call__`），**到不了模板渲染**。
2. 模型侧模板 `chat_template.jinja:147-153`：
   `{%- if enable_thinking is defined and enable_thinking is false %}` → `<think>\n\n</think>\n\n`；否则 → `<think>\n`。
3. 因此 VLN 适配器原有路径（`from_messages`）**没有可用的 thinking 关闭通道**；`enable_thinking` 未定义时模板默认**开启**思考。
4. 正确的 API 层（静态复核 transformers 5.3.0 安装源码）：`ProcessorMixin.apply_chat_template` 在 `processing_utils.py:1714` 执行 `template_kwargs.update(kwargs)`，随后 `:1799-1804` `render_jinja_template(..., **template_kwargs, **special_tokens_map)` —— **自定义 kwarg 确实被送入 Jinja 渲染器**。
5. 旁证（只读、非本仓库）：`~/taichu_server/server.py:180-190` 已在生产路径以 `processor.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, enable_thinking=…)` 直传，并留注「transformers 5.3 会静默忽略 `chat_template_kwargs`」。

**修复前**：`ZDTaichuBackend.generate` 只有 `processor.from_messages(messages, return_tensors="pt")` 一条路径，thinking 恒为模板默认（开启）。

**修复后（最小、显式、可测）**：
- 新增 `ZDTaichuBackend.enable_thinking: Optional[bool] = None`。
  - `None`（默认）→ **完全保留**原 `from_messages` 路径与原有错误消息，逐字不变；
  - `False` / `True` → 走新增 `_prepare_inputs_with_thinking()`，渲染层为
    `processor.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, add_vision_id=True, enable_thinking=<bool>)`，随后按 `processing.py:516-523` 的**同一形状**调用处理器：`processor(images=<accepted>, text=prompt, videos=None, return_tensors="pt", videos_kwargs={})`。
- 为取得该路径所需的图片对象，消息构造拆为 `_build_message_parts()`（返回 `(messages, accepted_images)`），`_build_messages()` 保留为兼容包装（行为不变）。
- **未**修改模板文件、**未**升级 transformers、**未**引入未经核实的参数名、**未**放宽解析器、**未**自动剥离未知文本；解析失败仍 fail-closed。

**测试证据（离线，全绿）**
| 测试 | 断言 |
|---|---|
| `test_default_path_is_unchanged_and_never_calls_apply_chat_template` | `enable_thinking=None` 时用 `from_messages`，且 `apply_chat_template` 零调用 |
| `test_thinking_flag_is_passed_to_apply_chat_template[False/True]` | 参数**确实到达** `apply_chat_template`，且 `tokenize=False`、`add_generation_prompt=True`、`add_vision_id=True` |
| `test_processor_call_shape_mirrors_the_official_from_messages_call` | 处理器调用形状与 `processing.py:516-523` 一致（`text`/`images=[]`/`videos=None`/`return_tensors="pt"`/`videos_kwargs={}`） |
| `test_accepted_images_are_forwarded_to_the_processor` | 通过校验的图片对象逐字进入模板消息与处理器调用 |
| `test_blank_rendered_prompt_is_rejected_rather_than_generated_from` | 空渲染结果 → `ModelCallError`，且**未**调用 `model.generate` |
| `test_template_rendering_failure_is_a_model_call_error` | 渲染异常 → 包装为 `ModelCallError`（fail-closed） |
| `test_thinking_field_defaults_to_none` | 默认值确为 `None`（不改变既有行为） |
| **`test_local_template_renders_an_empty_thinking_block_when_disabled`** | 用 Jinja2 **真实渲染本地 `chat_template.jinja`**：`enable_thinking=False` → 结尾为 `<think>\n\n</think>\n\n`，且不再以 `<think>` 结尾 |
| **`test_local_template_leaves_thinking_open_otherwise[True/未定义]`** | `enable_thinking=True` 与未定义 → 结尾为 `<think>` |

即：既验证了「参数到达正确 API 层」，也验证了「模板渲染行为与预期一致」（后者是对**本地模板文件**的真实渲染，而非仅断言传参）。渲染使用 Jinja2 3.1.6 直接读取模板文本，**未**加载模型、**未**调用 `from_pretrained`、**未**导入自定义模块。

**仍未验证（`NOT_EXECUTED`）**：真实 `processor.apply_chat_template` 在真实 tokenizer 上对 `enable_thinking` 的端到端生效性，以及开启/关闭 thinking 后模型实际输出是否可被 `parse_model_output` 接受。这些**必须**由经授权的受控真实推理确认，本轮离线测试不得作为其证据。

---

## 7. 修改文件清单与理由

| 文件 | 类型 | 理由 | 变化 |
|---|---|---|---|
| `src/vln/vlm/zdtaichu_backend.py` | 修改 | §5 输入契约已成立、无需修改；§6 thinking 需要显式通道：新增 `enable_thinking` 字段与 `_prepare_inputs_with_thinking()`，消息构造拆出 `_build_message_parts()`；默认路径逐字不变。模块 docstring 增补该 seam 说明 | 353 → 432 行（17,031 B） |
| `tests/vln/test_zdtaichu_thinking.py` | 新增 | §5/§6 的离线证据：输入契约（含 05A 被拒输入的 fail-closed 固化）+ thinking 传参 + 真实模板渲染 | 10,838 B，15 用例 |
| `tests/integration/test_taichu_smoke.py` | 新增 | §4 的烟雾脚本修复载体：**默认跳过**（`VLN_ZDTAICHU_SMOKE=1` 才运行），仅供后续经授权的受控推理；沿用 `tests/integration/test_kernel_host.py` 的环境变量门控约定 | 4,486 B，1 用例（默认 skip） |
| `docs/M1-VLN-REAL-MODEL-05A-R1-REPAIR_REPORT.md` | 新增 | 本报告 | — |

未修改：`zdtaichu_client.py`、`model_output.py`、`agent_intent.py`、`pipeline.py`、`app.py`、`__main__.py`、`pyproject.toml`、`.gitignore`、`Agent-Kernel/**`、`/home/gaosong/models/**`、`/home/gaosong/taichu_server/**`、`/tmp/**`、任何 05A/GLM 既有报告。

**关于脚本位置的选择**：仓库内**不存在** `scripts/`、`tools/`、`examples/` 目录；04A §5 记录的历史约定是「仓库外 `/tmp/vln-04a-smoke/run_once.py`」，而 `tests/integration/`（含环境变量门控的 skip 约定）是仓库内**已有**的可执行脚本约定。本轮采用后者：脚本进入版本控制、默认不执行、且明确要求负责人授权后才可运行；同时**未**在 `/tmp` 或仓库外新建任何文件。

**MINOR-2 行号更正**（05A 报告的引用簇）：`REQUIRED_FIELDS` 在 `src/vln/intent/agent_intent.py:56`（`:157` 是 `class AgentIntent`）；`zdtaichu_client.DefaultObservationEncoder` 的 `isinstance` 分支在 `:132`；`vision_utils._is_decord_available` 的 `importlib.util.find_spec` 在 `:334`；05A 签名行中的「，，」笔误不再沿用。**MINOR-1 表述更正**：`HF_HUB_OFFLINE`/`TRANSFORMERS_OFFLINE` 仅约束 huggingface_hub 解析路径，**不**约束第三方代码的任意网络调用——该限定已写入新脚本的 docstring。

---

## 8. 实际执行的离线测试、结果、未执行项

**执行命令与结果（全部真实执行、可复核）**

| 命令 | 结果 |
|---|---|
| `python -m pytest tests/vln/test_zdtaichu_backend.py tests/vln/test_zdtaichu_client.py tests/vln/test_model_output.py tests/vln/test_pipeline.py tests/vln/test_zdtaichu_thinking.py -q` | **175 passed in 1.59s**（含新增 15 例；原有用例全部通过，无回归） |
| `python -m pytest tests/integration/test_taichu_smoke.py -q -rs` | **1 skipped** —— `VLN_ZDTAICHU_SMOKE is not set to 1; …`（证明门控有效，默认不触碰模型） |
| `python -m py_compile src/vln/vlm/zdtaichu_backend.py tests/vln/test_zdtaichu_thinking.py tests/integration/test_taichu_smoke.py` | `py_compile OK`（静态语法检查，未导入自定义模型模块） |
| Jinja2 离线渲染本地模板（3 组） | `off → …<think>\n\n</think>\n\n`；`on → …<think>\n`；`undefined → …<think>\n` |

解释器：`/home/gaosong/anaconda3/bin/python`（3.13.5，pytest 8.3.4，Jinja2 3.1.6）。`vln-zdtaichu` 环境**未安装 pytest**，故未在其中执行测试；本轮**未**在 vln-zdtaichu 环境中导入任何模块（仅在 05A 阶段用过 `python -B` 做导入纯净性检查）。

**未执行的测试及原因**

| 未执行 | 原因 |
|---|---|
| `tests/integration/test_taichu_smoke.py` 实体（真实加载 + 生成） | 需 G3/G4/G5 授权；本任务明令禁止真实推理 |
| 全部 `tests/integration/test_kernel_host.py` | 会拉起真实 host 进程（禁止启动 Host/Runtime/Capability/Stub） |
| 全量 `python -m pytest` | 任务要求只跑与本次修复相关的离线测试；且全量含上述集成用例 |
| 任何针对 `:8100` 服务的请求 | 明令禁止调用推理服务 |
| 真实 `apply_chat_template` / tokenizer 渲染的端到端确认 | 需 `from_pretrained`（明令禁止）→ 标记 `NOT_EXECUTED` |

**write-check（测试前后）**：HEAD/分支/stash `git reflog` 不变；已跟踪 8 文件 diff 统计不变（763/13）；`git status` 仅新增本任务 §7 的四个文件（其中后端文件位于未跟踪目录 `src/vln/vlm/` 内）；`Agent-Kernel/` 未触碰；`/home/gaosong/models/ZDTaichu5.0-9B/config.json`（12:28:13）、`chat_template.jinja`（12:28:26）、`/home/gaosong/taichu_server/server.py`（13:26:05）、`server.log`（14:25:22）、`~/zd_load.log`（13:03:35）mtime **全部未变**；`server.pid` 仍为 `3425359`，进程存活未受任何影响。

---

## 9. 服务、缓存、密钥与自启动风险（不含明文凭据）

| 项 | 事实 | 风险 | 处置 |
|---|---|---|---|
| 运行中的推理服务 | `server.py`（pid 3425359，13:55:29 启动，PPID 1）监听 `0.0.0.0:8100`；`/proc/<pid>/environ` 含 `PORT=8100`、`HOST=0.0.0.0` 与一个 API 鉴权变量（**值未读取、未记录、未复制**） | **对全部网络接口开放**；已存在跨主机访问（`10.64.29.182`） | 负责人决定继续（补授权与环境记录）或停止；本任务**未**触碰 |
| 凭据 | `start.sh` 以 `export API_KEY=…` 形式注入；GLM 复审报告记录 `README.md` 含明文密钥 | 明文密钥落盘 + 服务对外暴露 | 负责人治理（轮换/收敛暴露面）；本报告与任何仓库文件均**不包含**其值 |
| 自启动 | `crontab -l`：`@reboot sleep 25 && bash …/start.sh >> …/cron.log 2>&1` | 重启后服务自动恢复并再次加载模型（占用约 23 GB 显存，历史「空闲 23.0/22.1 GiB」已失效） | 负责人决定是否保留；本任务**未**修改 crontab |
| `trust_remote_code` 动态模块缓存 | `~/.cache/huggingface/modules/transformers_modules/ZDTaichu5_dot_0_hyphen_9B/`（13:03 创建，7 `.py` + `.pyc`） | 证明自定义代码已被复制并导入执行；该缓存是后续审计与复现的重要物证 | **保留**（未删除、未清理） |
| 引擎 | 服务与缓存共占卡0 约 15.2 GB、卡1 约 8.1 GB；`nvidia-smi` 利用率 17%/43%（无对应新请求记录） | 显存被长期占用；利用率归因 `UNKNOWN` | 仅记录 |

---

## 10. 未解决问题、负责人待决事项、后续受控推理前置条件

**负责人待决（本任务无权处置）**
1. **归属与授权澄清**：谁执行了 13:03 的 `zd_load_test.py`、谁部署并启动了 `taichu_server`（含 `@reboot` 与密钥）？是否属既有授权？（P3 `UNKNOWN`、P4 `CONFLICT`）
2. **运行中服务的处置**：保留为共享基础设施并补授权+环境记录，或停止；以及明文凭据与 `0.0.0.0` 暴露面的治理。
3. **`chat_template.jinja` 版本二选一**：本地 7,757 B / `d2cb9a57…dffb0`（ModelScope revision `64257a5b…`）vs HF 固定 revision 侧 7,756 B / `a4aee8af…`（两版**不等价**，沿用 05A 结论）。
4. **thinking 策略**：关闭（`enable_thinking=False`，现已可由适配器显式传入，但端到端生效性 `NOT_EXECUTED`）vs 保持开启并另行约定 JSON 提取方案——**不得**放宽 `parse_model_output`。
5. **采样参数**：`do_sample`（`generation_config.json` 为 `true`，适配器/README 为 `false`）与首跑 `max_new_tokens` 的显式取值。
6. **G3/G4/G5 准入**：`trust_remote_code` 执行 8 个自定义文件、真实视觉输入、Agent-Kernel 意图提交，均需另行授权。

**进入受控真实推理的前置条件（全部满足方可）**
- 上述 1–4 有明确负责人决策书面记录；
- 以本地目录寻址（`model_id=<本地路径>`、`revision=None`），**不**依赖 HF 默认 revision；
- 只调用 `ZDTaichuBackend` + `parse_model_output`，**不**触碰 Host/Runtime/Capability/Stub，**不**提交 `parking.move`；
- 记录 `config.json` 与 `chat_template.jinja` 的 SHA-256、模型目录、提示词、原始输出与解析结果（原始输出逐字保留，不修复）；
- 结论性表述限定为「单次受控运行的可观测结果」，**不**等同于生产安全认证。

**已知但未解决的技术限制**：现有 `-> str` 接口不暴露 token 数/是否截断（08B 评审 R-1）；thinking 关闭后的真实输出是否可解析，只能由该次真实运行回答。

---

## 11. 声明

**本任务没有执行**：模型加载、`from_pretrained`、模型仓库自定义 Python 模块导入、`trust_remote_code` 执行、`model.generate`、真实推理请求；对 `http://…:8100` 或任何推理服务的调用；服务启停/重启/重新部署/配置修改；Host/Runtime/Capability/Stub 执行；依赖安装或升级；联网下载；Git 写操作（reset/clean/checkout/stash/commit/push）；对独立上游仓库 `hillrock2026/Agent-Kernel` 的任何读写；crontab、自启动、防火墙、端口、密钥的任何修改。

**本任务没有**覆盖、删除或移动任何既有报告、日志、缓存、服务文件、模型资产或证据目录；没有打印、复制或写入任何明文凭据。

**本任务的实际写入**仅为 §7 列出的四个文件（三个新建 + 一个既有未跟踪文件的必要修改），以及测试运行产生的 `__pycache__`/`.pytest_cache` 缓存。

**本轮结论不是**「已获授权运行真实模型」，也**不是**对 ZDTaichu5.0-9B 或服务的安全认证。
