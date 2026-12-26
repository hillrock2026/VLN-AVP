# M1-VLN-NAV-11C-REVIEW（GLM-5.3 独立实施后评审）

Date: 2026-10-17
Reviewer: GLM-5.3（独立复审实例）
评审对象：`docs/M1-VLN-NAV-11C-RESULT.md`、`docs/M1-VLN-NAV-11C-RAW.jsonl`、
`docs/M1-VLN-NAV-11C-FAILURE-ANALYSIS.json`、`tests/integration/test_vln_nav_11c.py`、
`/tmp/vln-m1-nav-11c-20261017T141428/`。
评审性质：只读。**本评审未发送任何推理请求、未运行任何测试、未执行/重建 Host、未触碰服务或
凭据、未修改任何既有文件**（本报告除外）。本评审的核心验证手段是对 RAW 证据的**离线逐字复算**
（用真实 `ResponseFeedbackEncoder` 与 NAV-09 三层重放记录数据）。

---

## 1. 最终裁决

### `PARTIAL`（与执行报告自报状态一致，本裁决为独立复核后确认）

- **单轮探针成功**：1 次真实 POST 的完整链路（图像 wire 一致 → 原始输出 → NAV-09 →
  真实 `kernel_host`/Agent-Kernel → Stub Response → 三项关联）经本评审离线复算**逐项证实**。
- **两轮闭环的反馈链真实成立**：第一轮真实 Response 经既有编码器的输出，与第二轮**实际 HTTP
  请求文本**逐字节一致（本评审重建第一轮 Response 并运行真实编码器比对）；第一轮 Host 执行
  及其 Response 记录完整。
- **第二轮被既有 NAV-09 身份校验真实拒绝**：模型声明 `Identified as: EXIT` 而请求目标为
  `出口`，本评审对记录的 HTTP 原始回答重放 NAV-09，确实触发 `TargetIdentityMismatchError`，
  错误文本逐字一致；第二轮未进入 Host（`host_builds=1`），无伪造 Response。
- 因此两轮 Host 执行闭环**未完成**，不满足 `ACCEPTED` 条件；关键事实均有直接证据，
  亦不构成 `BLOCKED`。

## 2. 执行摘要

授权（上限 4 次 POST）内实际执行：非推理基线 → 门控关闭检查 → 探针 1 次（成功）→
两轮闭环 2 次（第一轮成功、第二轮被 NAV-09 拒绝）→ 停止。POST 账本 3 条，
`post_count_total=3`，无第 4 次请求。闭环验证断言 `factory.calls == 2` 以 `1 == 2` 失败
（测试进程 exit 1），证据记录在断言之前落盘。报告未修改提示词、契约、生产代码或 Host
（哈希逐一核实），未使用替代图像，未放宽任何校验。

## 3. 关键证据核验表

| # | 项目 | 状态 | 依据 |
|---|---|---|---|
| 1 | POST 总次数与预算合规 | `VERIFIED` | `post_ledger.jsonl` 恰 3 条（probe:0 / closed_loop:0 / closed_loop:1）；测试源码 `_install_recorder` 在调用真实 opener **之前**写账本（失败/超时也计数）；`_PostLedger.append` 在 ≥4 时抛错、`_gate` 对既有账本预检；两条证据记录 `post_count_total` 分别为 1 与 3；无第 4 条目 |
| 2 | 单轮探针真实执行链 | `VERIFIED` | RAW probe 记录离线复算：prompt 934 字符/SHA `3f2746e6...` 一致；图像 SHA/wire SHA 一致；原始输出 384 字符、SHA `c1c8b24f...` 一致；NAV-09 重放通过（`Identified as: 出口 EXIT`/LEFT）；复算 intent payload 与记录逐字节一致；`request_id=nav11c-probe-req`、`host_kind=kernel`、completed/success/completed/`ok=true`；Stub 回显 intent/target 与复算 intent 一致；三项 correlation 全 true；`01_probe.log`：`1 passed`、EXIT=0 |
| 3 | 两轮闭环第一轮 Host 执行 | `VERIFIED` | rounds[0]：`nav11c-req-0` / kernel / completed / success / completed / ok=true；Stub `intent_id=nav11c-intent-0`、`stub_completed`；correlation 全 true；其原始输出与探针逐字节相同（temperature=0 的一致性行为，与既往证据模式相符） |
| 4 | 第一轮实际 Response 的身份与完整性 | `VERIFIED` | 记录含完整 Response 字段；本评审按记录重建 Response 对象并运行**真实** `ResponseFeedbackEncoder`，产出与记录的 `feedback_expected_from_round_1` **逐字节一致** |
| 5 | 第二轮真实请求包含该 Response 的编码反馈 | `VERIFIED` | `calls[1].text_part`（实际 HTTP 文本部分）以原样 prompt 开头、`FEEDBACK_SECTION_HEADER` 位于指令之后、**编码器输出原文嵌入**（`text.find(enc) != -1` 且 `calls[1].feedback_text == enc`）；`text_starts_with_prompt=true`、`feedback_after_instruction=true`；wire 图像一致、`request_body_chars` ≈2.0M（与 base64 图像一致）且记录请求体 SHA。**不是仅有布尔值**——完整反馈文本与请求文本均在证据中，可复核 |
| 6 | 第二轮原始模型输出与 NAV-09 拒绝 | `VERIFIED` | `calls[1].raw_assistant_from_http`（HTTP 响应原文）== 失败分析 `second_raw`（131 字符，SHA `c3855b14...` 一致）；本评审重放：parse OK，`identified_as='EXIT'` vs 请求 `出口` → `TargetIdentityMismatchError`，错误文本与记录逐字一致。异常来自生产 NAV-09，非测试构造 |
| 7 | 第二轮未进入 Host | `VERIFIED` | `host_builds=1`、`rounds` 仅 1 项（循环只记录已执行轮的 Response）；无任何第二轮 Response 字段；无伪造 |
| 8 | 停止规则与失败关闭行为 | `VERIFIED` | `stop_reason='invalid-output'` 与循环既有语义（`AgentIntentError` → `INVALID_OUTPUT`）一致；闭环失败后无追加请求（账本 3 条、测试单次运行后退出）；测试断言失败而非放行（`02_closed_loop.log`：`assert 1 == 2`，exit 1） |
| 9 | 未修改提示词、契约、生产代码 | `VERIFIED` | 五个生产文件 + Host 二进制 + 三个既有测试文件（`72e3f965`/`7a62583a`/`ce2a123d`）当前 SHA-256 与本评审者在前序评审中独立记录的状态**全部一致**；prompt SHA 即冻结值；tracked diff 仍为 NAV-11B 前的 5 文件；`Agent-Kernel/`、`runtime_host/` 干净 |
| 10 | `PARTIAL` 裁决恰当性 | `VERIFIED` | 单轮成功 + 两轮真实请求与反馈关联证实 + 第二轮 NAV-09 拒绝且未进 Host，精确符合 `PARTIAL` 定义 |

辅助核对：`docs/...RAW.jsonl` 与 `/tmp/.../evidence.jsonl` diff 为空；`FAILURE-ANALYSIS.json`
与 `/tmp/.../06_failure_analysis.json` diff 为空；`00_baseline.txt` 显示运行前门控全部 unset、
健康 OK、Host/图像哈希吻合。

## 4. 两轮反馈关联与第二轮失败的独立分析

**反馈关联（本次评审的核心复核，方法与结论）**：从 RAW 记录重建第一轮 Response 对象（字段：
`nav11c-req-0`/kernel/accepted/completed/success/completed/output/error=null），用仓库现有
`ResponseFeedbackEncoder` 编码，得到 compact JSON 文本；该文本与记录的
`feedback_expected_from_round_1` **完全一致**；再检查第二轮实际 HTTP 请求的文本部分
（`calls[1].text_part`，由 wire 记录器从请求体解析保存）：以 934 字符原样 prompt 开头，
反馈分节头在指令之后，编码器输出原文逐字嵌入，记录的 `feedback_text` 亦与编码器输出相等。
配合请求体 SHA/字节数与 wire 图像哈希，"第二轮真实请求确实携带第一轮实际 Response 的编码
反馈"这一关键事实成立，且唯一对应关系由反馈 JSON 内的 `request_id=nav11c-req-0` 与
`intent_id=nav11c-intent-0`（Stub 回显）锚定。

**第二轮失败的两个层面（分开表述）**：

1. *模型行为层*：带反馈的第二轮真实推理输出结论块 `Identified as: EXIT`。既有
   `identity_matches` 为整词匹配——`EXIT` 不含 `出口`，判为不匹配，`TargetIdentityMismatchError`
   由生产校验抛出（本评审重放证实）。这是真实模型行为，与报告"非输入链路伪造"的判断一致
   （证据侧：该轮请求结构与第一轮除反馈段外逐字段一致）。
2. *测试执行层*：`_run_closed_loop` 的循环函数正常返回（`INVALID_OUTPUT` 停止不是异常），
   证据记录先落盘（其 `status: "success"` 仅表示"循环函数返回、证据已记录"，报告 §5 已明确
   此字段不可解读为两轮成功），随后验收断言 `factory.calls == 2` 以 `1 == 2` 失败，
   pytest exit 1。测试**正确地拒绝**把该结果记为闭环成功。

失败关闭链条完整：身份不匹配 → 无第二轮 Host 构造/请求 → 无伪造 Response → 无预算追加 →
无替代图像尝试（探针已成功，授权规则未触发）。

## 5. 与授权边界的偏差

**未发现偏差。** 逐条对照：总 POST 3/4 ✓；探针 1 次 ✓；闭环 2 次 ✓；闭环失败后未追加、
未开替代闭环 ✓（账本无第 4 条；测试结构为单次运行）；未读取/记录任何凭据值（证据仅含
`authorization_header_present=false` 布尔，源码注释明确不存值；三次调用均无 Authorization 且
服务接受了请求——认证风险未发生）✓；Host 哈希在门控中冻结校验（不符即 fail 而非重建）✓；
未改提示词/契约/生产代码（哈希核实）✓；未重建 Host、未动服务 ✓。

## 6. 剩余证据缺口（均非阻断）

- "非推理基线 61 passed"与"门控关闭 1 skipped"无独立日志文件（证据目录仅含 00/01/02/06/
  evidence/ledger）。该数字与未改动测试文件的已知计数（24+37=61）算术一致，且账本总数佐证
  门控关闭运行未产生 POST——标记为 `SUPPORTED_BY_EXISTING_EVIDENCE`（报告声明、间接一致）。
- `06_failure_analysis.json` 的生成过程无日志，但其全部字段（second_raw、SHA、decision、
  错误类型与文本）与 RAW 记录及本评审独立重放**逐字一致**，权威证据以 RAW 为准。

## 7. 对 `PARTIAL` 的建议

**接受 `PARTIAL` 作为本次结果。** 真实单轮成功与两轮反馈链已由直接证据证实；第二轮被既有
严格身份契约拒绝是本轮观察到的真实模型行为，不应通过放宽校验或改写输出来"修复"；两轮 Host
执行闭环未完成，`ACCEPTED`/`ACCEPTED_WITH_NOTES` 均不适用。后续若继续两轮验证，需新的明确
授权（报告 §9 的建议方向——换已认证 EXIT/AHEAD 场景重试或评估反馈措辞影响、且任何提示词
变更先经负责人批准——与证据一致，本评审不展开）。

---

### 附：本评审执行过的只读命令

`git branch/rev-parse/status`（含 Agent-Kernel/runtime_host 路径）、`sha256sum`（5 个生产文件、
Host 二进制、2 帧图像、3 个既有测试文件）、`cat`/`diff`（报告、失败分析、账本、基线、两份
日志、RAW 与 tmp 副本比对）、`wc -l`、四次 `PYTHONPATH=src python` 离线解析/复算（RAW 结构
解包；探针链复算；闭环反馈链逐字比对；第二轮 NAV-09 重放）。未执行任何 pytest、任何网络
请求、任何 Host/服务操作。
