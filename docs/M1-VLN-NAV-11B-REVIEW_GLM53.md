# M1-VLN-NAV-11B-REVIEW（GLM-5.3 独立实施后评审）

Date: 2026-10-17
Reviewer: GLM-5.3（独立复审实例）
评审对象：`docs/M1-VLN-NAV-11B-RESULT.md`、两个被扩展的测试文件、
`/tmp/vln-m1-nav-11b-20261017T133813/` 证据目录。

---

## 1. 最终裁决及理由

### `ACCEPTED`

NAV-11B 的目标——验证并补齐多轮控制流在正常结果、失败响应和异常下的继续、停止及报错语义
（注入执行路径）——已由**真实存在、断言严谨的新增测试**直接证明；"未修改生产代码"的声明经
哈希独立比对**逐字节证实**；报告的测试计数、命令与退出码与证据日志完全一致。未发现实质缺陷，
无需修订。

三条最硬的证据：

1. **生产代码零改动（独立验证）**：`pipeline.py`（`8379624a...`）、`visual_loop.py`
   （`30e84787...`）、`nav_execution.py`（`0788c3af...`）、`image_path_client.py`
   （`1c4206dd...`）、`observation.py`（`f3908a4c...`）的当前 SHA-256 与本评审者在
   NAV-11A 评审时独立计算的哈希**完全一致**，也与 `05_final_state.txt` 记录一致。
   本任务实际差异仅为两个未跟踪测试文件的扩展 + 报告。
2. **新增测试真实且断言严谨**：10 项离线控制流测试（含 4 个参数化分支）+ 1 项真实
   `kernel_host` 失败路径集成测试，全部"异常类型 + 精确调用次数"双断言；无放宽、无
   全量捕获、无跳过关键路径。
3. **计数三方一致**：`04_tests.txt`（110 passed / 8 passed 2 skipped / 784 passed
   77 skipped / pyflakes exit 0）与报告一致；26 项 collected ID 与本评审独立点数一致
   （24 + 2）；784 = 773（NAV-11A 全量）+ 11（新增）算术吻合。

## 2. 实际检查的文件与证据

直接阅读：`docs/M1-VLN-NAV-11B-RESULT.md`、`tests/vln/test_visual_loop_inputs.py`（全文，
与 NAV-11A 版本逐段比对）、`tests/integration/test_vln_nav_11a.py`（原测试尾部 + 新增测试）、
`tests/vln/test_pipeline.py`（测试清单与数量）、`/tmp/vln-m1-nav-11b-20261017T133813/`
的 `00_baseline.txt`、`04_tests.txt`、`05_final_state.txt`。
生产源码未重读全文——哈希已证明其与 NAV-11A 评审时逐字节相同，当时已全文审阅。

执行过的命令（只读）：git rev-parse/status/ls-files、sha256sum（生产文件 + 既有测试文件）、
grep/sed（测试清单）、一次离线 `pytest --collect-only -q`（test_pipeline.py +
test_visual_loop_inputs.py，收集 55 项，无任何执行）。**未运行任何真实测试套件、未发起
真实模型请求、未启动/重建 Host、未修改任何既有文件**（本报告除外）。

## 3. A–G 各项结果

### A. 新增测试真实存在且与报告一致 — 通过

- **NAV-11A 原 14 项全部保留且断言未削弱**：与 NAV-11A 评审时读到的版本逐段比对，
  原 12 个测试函数（含 3 参数化 = 14 项）断言原样；其中
  `test_a_refused_decision_stops_without_starting_a_host` 还**新增**了
  `assert len(backend.calls) == 1`（加强为"无第二轮模型调用"），属收紧而非放宽。
- **10 项新增**（`test_execution_failure_stops_without_another_model_or_host_call`
  ×2 参数化、`test_an_invalid_second_decision_stops_without_a_third_model_call`、
  `test_a_model_call_failure_propagates_without_any_host_call`、
  `test_a_model_failure_on_the_feedback_round_does_not_execute_again`、
  `test_a_request_builder_failure_stops_before_the_host`、
  `test_a_post_host_response_contract_error_propagates_without_retry`、
  `test_a_host_transport_error_propagates_without_retry_or_response`、
  `test_max_rounds_is_an_exact_cap_without_extra_calls` ×2 参数化）：与报告 §5 表格
  一一对应，参数化数量与日志 collected ID 一致（文件合计 24 项）。
- **新增集成测试为真实 Host 路径**：`kernel_host_command` fixture + `_CountingFactory`
  启动真实 `kernel_host` 子进程；失败由真实 Kernel 能力解析路径产生（未注册能力
  `parking.stop`，intent payload 原样保留），不是 mock 伪造。
- 无放宽断言、无 `except Exception` 吞错、无跳过关键路径；新增的 `_FailingModel` /
  `_FailsOnFeedbackModel` / `_failure_response` / `sends` 计数器均为测试替身基础设施。

### B. 执行失败正确停止 — 通过

- `accepted=False`（rejected）与 `submission_status=failed` 两种失败 Response：离线参数化
  ×2，断言 `EXECUTION_FAILED`、`stopped_by_model is False`、单 Response、`ok is False`、
  error code 保留、`host.builds == 1`、单请求、`backend.calls` 恰为第一轮（**无第二次
  模型调用**）。
- 真实 Host 失败：集成测试断言 `host_kind=kernel`、`ok=False`、`output is None`、
  `error.code == capability-not-found`、`factory.calls == 1`（单次 Host 进程）、
  backend 恰一次调用（无第二轮模型）。
- 停止原因均为既有契约 `LoopStopReason.EXECUTION_FAILED`。
- 报告 §5 将"离线失败 Response 测试"与"真实 Host 拒绝测试"分行列出，区分准确。
  措辞细节：该真实失败为 `accepted=true` + submission failed（能力解析失败），
  严格说不是 `accepted=false` 的授权拒绝——报告表格标为"真实 Host 拒绝"略有口语化，
  但错误码 `capability-not-found` 已如实写明，不构成失实（与本评审者在 NAV-10 指出的
  "授权拒绝未被直接触发"限制一脉相承，NAV-11B 报告 §8 未对此过度声称）。

### C. 非法模型输出与模型异常 — 通过

- 第一轮非法视觉输出：`INVALID_OUTPUT`、Host 0 次、且（NAV-11B 加强后）无第二轮模型调用。
- 第二轮非法输出：第一轮执行恰 1 次（host 1 / requests 1）、模型恰 2 次（无第三轮），
  并断言第二轮输入确含反馈分节头（证明是真实的反馈轮拒绝）。
- 首轮模型失败：`ModelCallError` 传播，`model.calls == 1`、Host 0。
- 反馈轮模型失败：`ModelCallError` 传播，`model.calls == 2`、Host 恰 1 次、无第二次请求。
- 均无伪造 Response、无吞异常、无继续执行。

### D. 请求构建、Host 契约与传输异常 — 通过

三项均同时断言异常类型与调用次数：

- 请求构建失败：`pytest.raises(RuntimeError)` + `host.builds == 0` + backend 恰 1 次。
- 成功状态但 output 违反 NAV-10 契约（`'{"unexpected":true}'`）：
  `pytest.raises(NavigationExecutionError)` + Host 恰 1 次构造/1 次请求 + 无重试无下一轮
  ——证明 `execute_visual_decision` 的契约校验错误不被循环吞掉（符合 pipeline 文档声明的
  传播语义）。
- 传输异常：`pytest.raises(HostTerminatedError)` + `host.sends == 1`（单次尝试）+
  `host.responses == []`（无伪造 Response）+ 无重试。

### E. `max_rounds` 与逐轮关联 — 通过

`max_rounds=1/2` 参数化：停止原因 `MAX_ROUNDS` 且 `stopped_by_model is False`；
`responses`/Host 构造/请求/模型调用四项计数全部恰等于 `max_rounds`（无边界外调用）；
逐轮 `(request_id, intent_id)` 与 `range(max_rounds)` 精确对应。注入路径的
`max_rounds` 覆盖与默认路径（`test_pipeline.py` 的
`test_loop_stops_at_max_rounds_and_does_not_claim_completion`、
`test_loop_rejects_a_non_positive_max_rounds`）互补，无重复要求。

### F. 旧路径与 NAV-11A 注入路径兼容 — 通过

- 生产代码哈希与 NAV-11A 测试态完全一致（本评审独立复算）：默认分支与注入分支均未被改动。
- `tests/vln/test_pipeline.py`（tracked、未修改、31 项，含 parse 失败阻断 Host、模型/构建
  失败传播、循环停止规则、真实适配器反馈编码）与 `tests/integration/test_vln_loop_e2e.py`
  （tracked、未修改、真实 Host 默认路径，哈希 `93864de4...` 与历史记录一致）全部保留并通过。
- `tests/vln/test_nav_execution.py`（哈希 `7a62583a...`，NAV-10 以来未变）37 项通过。
- NAV-09/NAV-10 契约未被触碰。

### G. 测试结果与证据可信度 — 通过

`04_tests.txt` 与报告逐项一致：110 passed（24 visual_loop_inputs + 31 pipeline +
18 observation + 37 nav_execution）、8 passed 2 skipped（2 nav_11a + 3 loop_e2e +
3 nav_10 通过；2 skip = NAV-10 真实模型门控）、pyflakes exit 0、全量 784 passed
77 skipped（= 773 + 11 新增）。26 项 collected ID 清单与独立点数一致。
`05_final_state.txt` 的文件哈希与当前工作区逐字节吻合——**评审所读即日志所测**。
本评审另以离线 `--collect-only` 复核两个文件共 55 项，无执行副作用。

分层边界（如实区分）：

| 证据 | 真实性 |
|---|---|
| 24 项离线控制流测试 | 模型/图像后端/Host 均为替身；NAV-09 三层与编排为真实实现 |
| 新增真实 Host 失败集成测试 | 图像后端为替身；`kernel_host`/Kernel/能力解析失败为真实 |
| 既有真实 Host 集成回归 | 同 NAV-11A 边界 |
| 真实 ZDTaichu 多轮推理 | **未运行**（属 NAV-11C；784 passed 不代表真实模型验证通过） |

## 4. 新增测试是否真实覆盖声明的缺口

是。报告 §2.2 列出的 8 项注入路径缺口与新增测试一一对应：缺口 1 → 执行失败参数化 ×2；
缺口 2 → 第二轮非法输出；缺口 3 → 反馈轮模型失败；缺口 4 → 构建失败；缺口 5 → 契约错误
传播；缺口 6 → 传输异常；缺口 7 → max_rounds 边界；缺口 8 → 第一轮非法输出加强。
报告 §2.1 对既有覆盖（`test_pipeline.py`/`test_vln_loop_e2e.py`）的归因经核实准确，
未重复添加已覆盖项。

## 5. 测试计数与证据一致性

全部一致（见 §1、§3-G）。报告未声称运行真实模型；跳过原因说明准确。

## 6. 是否发现阻断问题

**没有。** 无需修订。唯一记录在案的措辞细节（§3-B：报告表格将真实
capability-not-found 失败口语化称为"真实 Host 拒绝"）不影响结论，错误码在报告与测试中
均如实呈现，不构成失实。

## 7. 最小修订建议

无。如后续阶段愿意改进措辞：报告 §5 中"真实 Host 拒绝"可改称"真实 Host 能力解析失败
（capability-not-found）"，与 `accepted=true` 的实际响应字段更精确对齐——纯文字修正，
不要求执行。

## 8. 范围声明与限制

- 真实 ZDTaichu 多轮验证（NAV-11C）**尚未进行**——这是既定边界，不构成 NAV-11B 的失败
  理由；本裁决不将其计入。
- 后续轮反馈编码失败未用真实 Host 覆盖（离线已覆盖）；`accepted=false` 的真实授权拒绝
  仍未被任何阶段直接触发（沿袭 NAV-10 已披露限制）；单一固定 `image_path` 契约未变。
- 本评审未覆盖：NAV-11C、相机帧更换、真实定位/运动学/车辆控制/ROS2、Agent-Kernel 安全
  与并发治理、NAV-07C/08A/09/10 全面重审、全仓库架构评估、Git 治理。未提交工作区状态
  不作为缺陷。
