# M1-VLN-REAL-MODEL-05A-R1 — GLM-5.3 独立复审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-05A-R1-REPAIR_REPORT.md` 及其三个代码/测试交付物（DeepSeek）
- 评审任务：`M1-VLN-REAL-MODEL-05A-R1-REVIEW`
- 评审者：GLM-5.3（独立只读复审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-05A-R1-REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 两项独立裁决

| 维度 | 裁决 | 说明 |
|---|---|---|
| **A. R1 代码与测试修复** | **`ACCEPTED_WITH_NOTES`** | 全部关键契约经源码级与安装包级独立核验成立；测试为真实断言且**由本评审独立复跑通过**；余下为非阻断说明（§6-NOTES） |
| **B. R1 报告与证据完整性** | **`ACCEPTED`** | P1–P4 四命题分离准确；证据来源分列；无凭据泄露；归属保持 `UNKNOWN`；测试命令与结果**全部独立复现**；范围控制声明逐项核实成立 |

**缺陷计数：BLOCKER 0 / MAJOR 0 / MINOR 0 / NOTE 5。**

**本裁决不构成真实模型运行授权；代码修复通过 ≠ 真实推理准入。**

---

## 2. 评审对象与证据边界

**实际读取/检查**：四个交付物全文（`zdtaichu_backend.py` 432 行、`test_zdtaichu_thinking.py`、`test_taichu_smoke.py`、修复报告 231 行）；安装版 transformers 5.3.0 `processing_utils.py:1712-1716/:1797-1806`（kwargs 路由锚点）；模型侧 `processing.py:44/:512-524`（类继承与官方调用形状）；本地 `chat_template.jinja:147-153`（前次已直读）；原 05A 报告与本评审者前次复审（未修改性核验）；证据时间线全部物证（`zd_load.log`/`taichu_server`/modules 缓存/`server.pid`+活进程/`crontab -l`）的 mtime 与状态复核；`git reflog`/`git diff --stat`/`git status`；`Agent-Kernel/` 变更检查。

**独立执行的离线测试**（base 解释器 `/home/gaosong/anaconda3/bin/python` 3.13.5，pytest 8.3.4，jinja2 3.1.6；`PYTHONDONTWRITEBYTECODE=1` + `-p no:cacheprovider`，零写入）：见 §4。

**未执行**（依 §3.2 边界）：任何模型加载/`from_pretrained`/自定义模块导入/`model.generate`；对 `:8100` 服务的任何请求；服务启停；依赖安装；联网；Git 写操作。烟雾测试实体未运行（仅验证默认跳过路径）。

---

## 3. 评审维度 A——`zdtaichu_backend.py` thinking 修复（核验通过）

| 核查问题 | 结论 | 依据 |
|---|---|---|
| A1 `enable_thinking: Optional[bool] = None` 接口一致性 | ✅ | `:350` dataclass 字段，位于既有字段之后，位置/关键字构造均兼容；`test_thinking_field_defaults_to_none` 以 `dataclasses.fields` 实断言默认值 |
| A2 `None` 时原路径逐字保持 | ✅ | `:363-371` 分支与修改前 `from_messages(messages, return_tensors="pt")` 调用及错误消息 `"processor.from_messages failed"` 逐字一致；`_build_message_parts`（:193-230）为原 `_build_messages` 函数体**原样拆出**（类型校验、逐图拒绝、parts 连接、空输入检查 :226-228 逐行相同），`_build_messages` 保留为兼容包装（:186-190）；`test_default_path_is_unchanged_and_never_calls_apply_chat_template` 断言 `from_messages` 恰一次且 `apply_chat_template`/`processor.__call__` 零调用 |
| A3 显式 True/False 到达渲染 API 层 | ✅ | `:250-256` `processor.apply_chat_template(messages, tokenize=False, add_generation_prompt=True, add_vision_id=True, enable_thinking=<bool>)`；**路由验证**：安装版 transformers 5.3.0 `processing_utils.py:1714` `template_kwargs.update(kwargs)` → `:1799-1804` `render_jinja_template(..., **template_kwargs, ...)` —— 自定义 kwarg 确实进入 Jinja 渲染器；模型侧 `ZDTaichu5_0_Processor(ProcessorMixin)`（`processing.py:44`）**无** `apply_chat_template` override → 继承实现即上述路由，对真实处理器成立 |
| A4 `_prepare_inputs_with_thinking` 正确性 | ✅ | 消息/图像/文本/返回值处理完备；空渲染拒绝（:257-258 `ModelCallError("chat template produced no prompt text")`，`test_blank_rendered_prompt…` 断言 `generate` 零调用）；渲染异常包装不吞（:377-382） |
| A5 拆分是否引入回归 | ✅ 无 | 图像逐个按序 append（消息与 accepted 同序），单一 text part 仍按 `\n` 连接于末尾；两分支共用同一 `messages`；175 例既有+新增套件独立复跑全绿（§4） |
| A6 参数被静默忽略的风险 | ✅ 已排除 | 路由经安装源码逐行核验（A3）；旁证 `taichu_server/server.py:180-190` 生产路径同法直传 |
| A7 与当前 transformers 版本兼容 | ✅ | 锚点核验基于**本机安装的 5.3.0**（`transformers-5.3.0.dist-info` 在场），非未验证版本 |
| A8 重复渲染/重复消息/吞异常 | ✅ 无 | 两分支互斥（:363/:373）；messages 构造一次（:359）；`ModelCallError` 直抛、其余包装（:366-371/:377-382） |
| A9 客户端与既有测试兼容 | ✅ | `generate` 签名未变；`ZDTaichuModelClient` 无需改动（其 mtime 未变）；`test_zdtaichu_backend.py` 全部通过（§4） |
| 附加：未放宽解析器/未剥离输出 | ✅ | 后端仍逐字返回原始文本；docstring 明示冲突留给负责人 |

**"调用时传入 ≠ 渲染时采用"的验证**：除传参断言外，`test_local_template_renders_an_empty_thinking_block_when_disabled` 与 `[True/未定义]` 用 Jinja2 对**本地真实模板文件**渲染：`enable_thinking=False` → 尾部 `<think>\n\n</think>\n\n`；`True`/未定义 → 尾部 `<think>`——本评审独立复跑通过。端到端（真实 processor/tokenizer）生效性报告已如实标 `NOT_EXECUTED` ✓。

---

## 4. 独立运行的离线测试（命令与结果）

| 命令（均含 `PYTHONDONTWRITEBYTECODE=1 … -p no:cacheprovider`） | 本评审结果 | 与执行方声称对照 |
|---|---|---|
| `python -m pytest tests/vln/test_zdtaichu_thinking.py -q` | **15 passed in 1.35s** | 一致（15 用例） |
| `python -m pytest tests/vln/test_zdtaichu_backend.py tests/vln/test_zdtaichu_client.py tests/vln/test_model_output.py tests/vln/test_pipeline.py tests/vln/test_zdtaichu_thinking.py -q` | **175 passed in 1.60s** | 一致（报告：175 passed in 1.59s；无回归） |
| `python -m pytest tests/integration/test_taichu_smoke.py -q -rs` | **1 skipped**（`VLN_ZDTAICHU_SMOKE is not set to 1; … G3/G4/G5`） | 一致（门控有效，零模型接触，0.01s 收集即跳过） |

**关于评审任务书提及的"306 passed"**：R1 报告**从未声称** 306（全文无该数字）；其声称值为 175 passed + 1 skipped，均已独立复现。任务书中的 306 疑为笔误，不影响裁决。

---

## 5. 评审维度 B/C/D/E 结论

### B——15 项离线测试（核验通过）

15 个收集用例逐一核对（名称/契约/输入/断言见 `test_zdtaichu_thinking.py:139-295`），任务书要求的 8 个维度**全部覆盖**：空输入失败位置（:139-148，断言 `factory.calls==0` 且三个 processor 方法零调用）；合法非空构造（:151-166，拼接文本逐字断言）；`None` 兼容（:182-190）；True/False 分别到达 `apply_chat_template`（:193-203，含 `tokenize/add_generation_prompt/add_vision_id` 断言）；真实模板两种配置差异（:286-295，Jinja2 真渲染）；参数到达正确 API 层（同上）；图像与文本构造保留（:219-232，图像对象同一性进入模板消息与处理器调用）；失败明确报错（:235-251，空白渲染拒绝 + 渲染异常包装）。断言均为**行为断言**（调用记录 + 返回值 + 真实渲染），非"mock 被调用即通过"。

### C——默认跳过的真实烟雾测试（核验通过，2 项 NOTE）

1. ✅ 默认跳过：`_model_dir()` 首行检查 `VLN_ZDTAICHU_SMOKE != "1"` → `pytest.skip`（:57-61）。
2. ✅ 门控先于一切：模块级仅导入 stdlib+pytest（:33-41）；`vln` 导入位于测试函数内（:77-79）且在门控之后——**收集阶段零副作用**（维度 10：不因文件名含 `zdtaichu` 而断言执行了模型代码；本测试收集仅导入标准库，独立复跑 0.01s 即跳过证实）。
3. ✅ 非空观测与指令（:48-53）。
4. ✅ 本地目录 + `revision=None`（:82-86，默认 `/home/gaosong/models/ZDTaichu5.0-9B`，可经 `VLN_ZDTAICHU_MODEL_DIR` 覆盖；加载前检查 config/template/index 在场）。
5. ✅ 显式固定参数：`max_new_tokens=64`（比 1024 更适合首跑）、`do_sample=False`、`enable_thinking=False`（:87-89）。
6. ✅ `PreparedObservation(text=…)` 与适配器接口一致。
7. ⚠️ 输出验证：断言 `type(raw) is str` 并逐字打印，解析拒绝被显式记录后返回（fail-closed 哲学一致）——但**未断言 raw 非空**（空串会以"解析拒绝"路径通过）（NOTE-1）。
8. ⚠️ 无超时机制（NOTE-2；实践中受 `max_new_tokens=64` 约束， zd_load.log 实测 64 token 4s）。
9. ✅ 离线变量作用域表述准确：docstring 明示仅约束 huggingface_hub 解析路径、不约束第三方代码网络（MINOR-1 修正已落实；:74-75 `setdefault` 在门控之后）。
10. ✅ 见第 2 项。

（NOTE-3：`vln-zdtaichu` 环境无 pytest——未来授权运行需环境规划，属 05B 前置事项，非本次缺陷。）

### D——修复报告忠实性（核验通过）

1. ✅ 修改清单与实际一致：`find` 15:00 后仓库内变更恰为四个交付文件（backend 位于未跟踪目录内，不计入 status）+ 测试缓存（报告 §11 已如实声明缓存写入）。
2. ✅ 原件未覆盖：05A 报告 11,835 B@14:35、本评审者前次复审 17,729 B@14:46，均未变。
3. ✅ 四命题分离：P1 `CONFIRMED`（≥2 次加载 + 1 次生成）、P2 `CONFIRMED`（0.0.0.0:8100 服务处理跨主机请求）、P3 `UNKNOWN`（无归因）、P4 `CONFLICT`（文档授权状态 vs 观测执行）——与物证一致且不越界推断。
4. ✅ 证据分列：模块缓存/加载日志/服务脚本/服务日志/接口记录各自成行，未混同。
5. ✅ `UNKNOWN`/`CONFLICT` 标注明确。
6. ✅ 安全披露充分且无凭据：`0.0.0.0:8100`、跨主机 `10.64.29.182`、`@reboot` 自启、明文密钥**存在性**（值未读取/未记录/未复制——`/proc` environ 处理恰当）。
7. ✅ 历史 PID 与实时进程区分（§3 末行 15:12-15:14 实时 `ss`/`ps`/`nvidia-smi` vs 13:55 启动记录；本评审复核进程仍存活、pid 3425359 一致）。
8. ✅ thinking 修复仅离线证据、端到端 `NOT_EXECUTED`（§6 末段）。
9. ✅ 测试命令/范围/结果/跳过项/未执行项如实记录且**全部独立复现**（§4）。
10. ✅ `BLOCKED`（归属/授权/模板版本/G3-G5 待决）与已完成代码修复明确区分（§10）。

### E——工作区保护（核验通过）

- ✅ Git：HEAD/分支未变；`git reflog` 仅 1 条（初始 clone）——全程无提交/reset/stash；已跟踪 8 文件 diff 统计 763/13 修复前后一致（本评审实测同值）；status 73→76 恰为三个新文件。
- ✅ 证据保全：`zd_load.log`(13:03:35)、`server.py`(13:26:05)、`server.log`(14:25:22)、`server.pid`(13:55:30, pid 仍为 3425359 且进程存活)、`config.json`(12:28:13)、`chat_template.jinja`(12:28:26)、modules 缓存(13:03:25)——mtime 全部未变。
- ✅ 未触碰：`zdtaichu_client.py`(10-14)/`model_client.py`(10-13)/`pipeline.py`(10-14) 等其余源码、`Agent-Kernel/`（10-15 23:00 后零变更）、模型目录、crontab、服务。
- 说明：当前状态只能证明"未发现写操作痕迹"+ reflog 无记录，不能数学意义上证明历史无操作——报告自身措辞亦如此限定，恰当。

---

## 6. NOTE 清单（全部非阻断）

| # | 内容 | 位置 |
|---|---|---|
| NOTE-1 | 烟雾测试对 `raw` 仅断言 `type is str`，未断言非空；空输出将以"解析拒绝"路径通过（逐字打印可人工发现） | `test_taichu_smoke.py:94-103` |
| NOTE-2 | 烟雾测试无超时护栏（实践中受 `max_new_tokens=64` 约束） | 同上 |
| NOTE-3 | `vln-zdtaichu` 无 pytest——未来授权运行该测试需环境规划（属 05B 前置，非本次缺陷） | 报告 §8 已如实说明 |
| NOTE-4 | 报告 §3 的 `nvidia-smi` 显存数值为执行方实测（本评审未复测；进程存活与占用事实互证，方向一致） | 报告 §3/§9 |
| NOTE-5 | 评审任务书提及的"306 passed"在 R1 报告中不存在（实际声称 175+1 skip，均已复现），疑为任务书笔误 | — |

---

## 7. 对执行方声称结果的逐项裁定

| 声称 | 裁定 |
|---|---|
| MAJOR-1（空输入缺陷）已修复：非空观测+指令、fail-closed 固化测试 | **确认**（源码 + 3 项测试 + 独立复跑） |
| MINOR-3（thinking 传递）已修复：显式通道 + 真实模板渲染验证 + 端到端诚实标 `NOT_EXECUTED` | **确认**（含安装版 transformers 路由锚点独立核验） |
| MINOR-1/2（表述与行号）已更正 | **确认**（`HF_HUB_OFFLINE` 限定已写入脚本 docstring；行号更正与实际一致：`:56/:132/:334`） |
| BLOCKER-1（执行历史披露）已补：时间线 + P1-P4 + 安全披露（无凭据） | **确认**（全部物证独立复核一致；归属/授权正确保持 `UNKNOWN`/`CONFLICT` 留待负责人） |
| 测试结果 175 passed / 1 skipped / py_compile OK / Jinja2 三组渲染 | **确认**（前三者独立复现；渲染行为经 15 例中的模板测试复现） |
| 仅修改四个文件、证据保全、无 Git 写、服务未触碰 | **确认**（§5-E 全项核实） |

---

## 8. 声明

本次评审**未执行**：真实模型加载、`from_pretrained`、模型仓库自定义代码导入、`trust_remote_code` 执行、`model.generate`、真实推理请求；对 `taichu_server` 的任何调用或启停；依赖安装、联网、模型下载；Host/Runtime/Capability/Stub 启动；Git 写操作。唯一写入为本报告（新建，写入前已确认目标路径不存在）。

**本裁决仅为 R1 修复质量裁定，不构成 `M1-VLN-REAL-MODEL-05B` 或任何真实推理的准入或授权**；负责人待决事项（归属/授权澄清、服务处置、模板版本、thinking 策略、G3/G4/G5）不变。

---

*评审结束。评审者到此停止，不提出或实施其他阶段任务。*
