# M1-VLN-NAV-10-REVIEW（GLM-5.3 独立实施后评审）

Date: 2026-10-17
Reviewer: GLM-5.3（独立复审，与实施者不同实例）
评审对象: `docs/M1-VLN-NAV-10-RESULT.md` + `docs/M1-VLN-NAV-10-RAW.jsonl` + NAV-10 新增代码/测试 + `/tmp/vln-m1-nav-10-accept-20261017T121923/` 辅助证据

---

## 1. 评审对象与方法

范围：仅 M1-VLN-NAV-10 的实现正确性、失败关闭行为、真实链路证据与报告一致性。

工作区实际状态（本评审开始时亲自核验）：

- 分支 `main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`（与报告基线一致）。
- `git status --short`：4 个 tracked 修改（`pyproject.toml`、`src/vln/vlm/__init__.py`、
  `src/vln/vlm/server_client.py`、`tests/vln/test_server_client.py`）与大量历史未跟踪文件。
  与 `00_baseline.txt`（实施前 12:19:23 快照）逐项比对：这 4 个修改在 NAV-10 开始前已存在，
  **不是 NAV-10 的改动**。NAV-10 净新增仅：`src/vln/nav_execution.py`、
  `src/vln/vlm/image_path_client.py`、`tests/vln/test_nav_execution.py`、
  `tests/integration/test_vln_nav_10.py`、结果报告、RAW 证据。
- `Agent-Kernel/`、`runtime_host/`、`src/vln/ipc`、`src/vln/client`、`src/vln/intent`、
  `src/vln/observation.py` 的 `git status --short` 为空（无改动）。
- Host 二进制 `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host` 存在；
  本评审独立计算 SHA-256 =
  `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`，与报告及两条 RAW 记录一致；
  mtime 2026-10-12 22:50（早于任务日期 10-17，与"未重建"声明一致）。
- 两条真实图像 SHA-256 本评审独立重算，与 RAW 记录逐字节一致。

评审方式：只读静态源码审阅 + 既有证据核验。**本评审执行过的计算**（均为纯离线、无网络、
无 Host 进程、无副作用）：用 `PYTHONPATH=src` 复算 prompt 长度/SHA-256、复算 heading 映射
数学、把两条 RAW 记录中的 `raw_model_output` 重新喂给 NAV-09 三层并比对生成的
intent payload / request payload / stub 回显（见 §4）。未重跑任何 pytest 套件。

明确声明：本评审**没有**重新发送真实模型请求、没有设置 `VLN_ZDTAICHU_NAV_10=1`、
没有重建 Host、没有启动 Host、没有操作真实车辆、没有修改任何文件（本报告除外）、
没有提交或推送。

## 2. 最终裁决

### `ACCEPTED_WITH_NOTES`

核心理由：NAV-10 的主要目标——由 NAV-09 三层决策链实际生成的 `AgentIntent` 经既有
`build_request`/`HostClient` 提交到真实 Agent-Kernel 授权执行路径并获得对应真实 Stub
Response——**有直接、内部交叉一致且可独立复算的证据**。本评审通过离线复算独立确认：
记录的模型原始输出经 NAV-09 三层确实精确重现记录的 intent payload、request payload 与
Stub 回显的 intent_id/target；prompt SHA-256 与 heading 数学完全吻合；Host 二进制与图像
哈希独立重算一致；真实模型测试日志（`2 passed, 3 deselected in 22.34s`）中的记录与耐久
RAW 副本逐字一致。失败关闭行为有源码与 37 项单元测试（本评审独立点数确认）直接支撑。
剩余问题均为已明确披露的范围限制或证据强度限制（见 §5），不阻止本阶段目标。

## 3. 关键验收矩阵

| 验收项 | 结论 | 直接证据 | 发现的问题及影响 |
|---|---|---|---|
| NAV-09 三层真实参与编排 | 通过 | `src/vln/nav_execution.py:266-277`（`model.generate` → `parse_visual_decision` → `verify_visual_decision(expected_identity=...)` → `to_agent_intent(pose=..., intent_id=...)` → `request_builder`）；单测 `test_the_nav09_intent_is_what_the_request_builder_receives` 以独立重算链断言 builder 收到的就是三层产物；本评审对 RAW 数据离线复算逐字段吻合 | 无 |
| 无绕过/无修复模型输出 | 通过 | `nav_execution.py` 全文无 try/except 包裹三层、无默认值、无字段补全；非 `ModelCallError` 的模型异常包装为 `ModelCallError` 后终止（266-271 行） | 无 |
| 图像经既有模型服务入口 | 通过 | `src/vln/vlm/image_path_client.py:41-49` 原样委托既有 `ZDTaichuServerBackend.generate_image(image_path, instruction)`（`server_client.py:371`）；`data:` URI 单次 POST、无重试；失败以 `ServerClientError` 族传播 | 注 N1：`generate_image` 本身属于先于 NAV-10 的未提交工作区改动（基线快照证实），非 NAV-10 缺陷 |
| wire 图像一致性 | 通过（客户端侧） | RAW 两例 `wire_image_matches_file=true`、图像 SHA-256 本评审独立重算一致；wire 记录器捕获 HTTP 请求体并比对 base64 解码后哈希（`test_vln_nav_10.py:429-435`、`test_vln_nav_07b.py:171-180`） | 注 N2：证明到"发出的请求体字节 == 文件字节"，不能密码学证明服务端内部接收；报告未过度声称 |
| IPC 请求构建复用 | 通过 | `nav_execution.py:252` 默认 `request_builder=build_request`；`request_builder.py:46-50`：`capability_id <- intent.action`、`payload <- intent.to_payload()`、`request_id` 调用方独立提供；集成测试断言 `result.request.payload == result.intent.to_payload()` | 无 |
| HostClient 复用、无重试 | 通过 | `nav_execution.py:279-280` 经工厂构造并 `send(request)` 一次；`host_client.py:159-175` 自带 request_id 不匹配拒绝（`ResponseMismatchError`）、`request_line` 置 `_outcome_uncertain`、任何路径无重发；单测 `test_a_transport_failure_...` 断言 `sends == 1` | 无 |
| 真实 Kernel/Stub 执行证据（最高优先级） | 通过 | 两条 RAW 记录完整含 response：`host_kind="kernel"`、`accepted=true`、`submission_status="completed"`、`observation_status="success"`、`execution_status="completed"`、`ok=true`、output 为 Stub v1；`kernel_host.cpp:503-580` 证实 output 只在 `Observe` 成功且 `Runtime::Run` 执行 capability 后由 `observation.output` 填入，`execution_status` 来自 `runtime->GetInvocationResult`（Kernel 自己的 per-invocation ExecutionResult）；`03_real_model_test.log` 显示实时 pytest 输出与记录逐字一致 | 注 N5：二进制与源码的一致性只有构建元数据（mtime/CMakeCache）支持，报告已如实披露 |
| Response 关联验证 | 通过 | `_validated_stub_output`（`nav_execution.py:142-239`）：request_id 匹配（先于 ok 判断）、`response.ok`、`host_kind==KERNEL`、output 存在且为 JSON 对象、字段集精确等于 v1 六字段、固定值校验、`action/intent_id/target` 与本轮 intent 逐一相等；非成功 Response 返回 `ok=False`、`stub_output=None` 不伪装成功 | 注 N3（次要）：编排层未单独断言 `execution_status=="completed"`；由 output 存在 + Kernel 行为 + 集成测试断言覆盖 |
| 失败关闭 | 通过 | 单测 37 项（本评审独立点数）：11 项参数化决策拒绝、模型失败 2 项、身份不匹配、pose 缺失/非有限、非法 intent_id、builder 失败均断言 builder=0/host=0；传输失败不重试；被拒 Response 不伪造；8 项参数化不可信成功 Response 全部 `NavigationExecutionError` 且保留原始 request/response | 注 N4：真实 Host 的授权拒绝（`accepted=false`）未被直接触发——已诚实披露，可观察分支由离线测试 + 一个真实 capability-not-found 失败覆盖 |
| 模拟 pose 语义 | 通过 | `pose` 为必填关键字参数无默认值（`inspect` 断言 `test_pose_has_no_hidden_default`）；`SIMULATED_TEST_POSE` 在两个测试文件均标注 SIMULATED/TEST；RAW 记录 pose 带 `"simulated": true, "note": "explicit caller-supplied test pose; not a measurement"`；映射只继承 x/y + 方向增量并规范化（`adapter.py:155-162`），无位移/运动学声称 | 无（非阻塞、已声明） |
| 报告与测试/日志一致性 | 通过 | `04_tests.txt` 逐项匹配报告 §7 全部数字（37/3+2/23+4/52/758+77/pyflakes exit 0）；`03_real_model_test.log` 匹配"2 passed, 3 deselected"；42 项 collected ID 清单与源码一致 | 无 |
| 修改范围与仓库边界 | 通过 | `00_baseline.txt` vs 当前 status：NAV-10 净新增 4 文件 + 2 文档；tracked diff 与基线完全相同（4 文件 354 插入）；`Agent-Kernel/`、`runtime_host/` 无改动；无提交/推送 | 无 |

## 4. 两条真实链路的证据核对

### 4.1 `NAV10-EXIT-LEFT`

| 环节 | RAW 记录值 | 本评审独立核验 |
|---|---|---|
| 原始模型输出 | 自由文本推理 + 结论块 `Target: 出口 / Identified as: 出口 EXIT / Visible: 是 / Relative position: LEFT / Next direction: LEFT / Evidence: ...` | 离线重喂 `parse_visual_decision` 得同字段值；`verify_visual_decision(expected_identity="出口")` 通过（`出口` 在 `出口 EXIT` 中整词匹配），direction=LEFT, position=LEFT |
| AgentIntent | `{"contract_version":"1","intent_id":"nav-10-real-exit-left","action":"parking.move","target":{"x":12.5,"y":-4.0,"heading":1.8207963267948966}}` | 离线复算 `to_agent_intent` 逐字节重现该 payload；`1.8207963267948966 = normalize(0.25 + pi/2)` 独立复算一致 |
| request | `request_id="nav-10-real-req-exit-left"`、`capability_id="parking.move"`、`payload == intent_payload` | payload 与复算一致；request_id 与 intent_id 分离 |
| Response | `host_kind="kernel"`、`accepted=true`、`submission_status="completed"`、`observation_status="success"`、`execution_status="completed"`、`ok=true`、`error=null` | 与 `kernel_host.cpp` 契约吻合 |
| Stub output | 精确 v1 六字段；`intent_id="nav-10-real-exit-left"`；`target` 三值与 intent 完全一致 | 离线比对复算 intent：`intent_id` 与 `target` 均匹配 |
| 关联 | `{"request_id_matches":true,"stub_intent_id_matches":true,"stub_target_matches":true}` | 三项独立复核为真 |
| 佐证 | prompt_chars=934、prompt_sha256=`3f2746e6...`、图像 sha `da9f9293...`、host_sha `c1236280...`、usage 2315/203/2518、wire=true | prompt 哈希与长度独立重算一致；图像与 Host 哈希独立重算一致 |

### 4.2 `NAV10-EXIT-AHEAD`

同表结构核对：原始输出结论块 `Identified as: 出口 / Visible: 是 / Relative position: AHEAD / Next direction: STRAIGHT`；intent `heading=0.25`（STRAIGHT 增量 0，独立复算一致）；`request_id="nav-10-real-req-exit-ahead"`；Response 同为 kernel/completed/ok=true；Stub 回显 `intent_id="nav-10-real-exit-ahead"`、target 与 intent 一致；三项 correlated=true。图像 sha `07e1c631...` 独立重算一致。两例 prompt SHA-256 相同且与独立重算一致（同一 prompt 模板、同 target）。

### 4.3 是否为真实执行记录（而非 mock 拼接）

支持真实性的证据：

1. `03_real_model_test.log` 为实时 pytest 运行输出（含 `-s` 打印的 NAV10 行、`2 passed, 3 deselected in 22.34s`、`EXIT=0`），两条记录与 `docs/M1-VLN-NAV-10-RAW.jsonl` 及 `/tmp/.../02_real_model_raw.jsonl` 三方逐字一致（diff 为空）。
2. 记录生成逻辑在 `test_vln_nav_10.py::_real_round`（源码已审）：prompt/图像/wire/usage/host 哈希均在运行时计算并断言；`usage` 两例不同（2315/203/2518 vs 2827/184/3011），与两帧不同视觉内容一致。
3. 编排层无任何手工合成 Response 的路径：`_response_record` 只序列化 `HostClient.send` 的返回对象；`output` 只能来自 Host stdout，由 `envelope.parse_response_line` 解析。
4. 本评审离线复算证明：记录的 `raw_model_output` → NAV-09 → intent payload → request payload → stub echo 是一条算术与契约上完全自洽的链，非事后拼接所能轻易构造（拼接需精确预知三层实现的解析细节与规范化浮点结果）。

不能进一步证明的（如实记录）：本评审未重发请求，无法排除"日志与记录被同一实施过程伪造"的极端假设；对此的信心来自上述内部交叉一致性 + 测试源码审查 + 哈希独立重算，而非独立重放。这属于单实施者证据的固有上限，报告的证据分层表述与此相符。

## 5. 缺陷和限制

阻断裁决的缺陷：**无**。

非阻断限制（均已在实施报告 §10/§11 披露，本评审确认披露属实）：

- N1 依赖未提交基线：NAV-10 链依赖的 `generate_image` 多模态入口与 `src/vln/nav/` 三层本身是
  HEAD `c25f28e` 之后累积的未提交工作区内容（06A/07B/09 遗留）。从 HEAD 单独检出无法复现本链。
  这是仓库状态事实且报告 §2 已如实区分，不是 NAV-10 引入的缺陷，但削弱"从提交复现"的能力。
- N2 wire 证据为客户端侧捕获：证明请求体字节 == 文件字节，不等于服务端接收证明。
- N3 编排层成功判据未单独断言 `execution_status=="completed"`：由"output 存在 + 精确 v1 契约 +
  Kernel 只在 Observe 成功时填 output"间接保证，且真实 Host 集成测试直接断言了该字段。
  理论上若 Kernel 未来出现"observation 成功但 execution 未完成仍带 output"的行为，编排层不会拒绝。
- N4 真实 Host 授权拒绝（`accepted=false`）未直接触发；已有：离线被拒 Response 测试 +
  真实 Host capability-not-found 失败测试。报告未将其冒充为真实授权拒绝证据。
- N5 Host 二进制与当前源码的一致性仅有 mtime/CMakeCache 支持，无密码学绑定；未重建（按约束）。
- N6 真实模型仅两条 EXIT 正例、无 RIGHT 正例、NAV-10 未重跑真实模型负例；pose 为模拟值；
  Stub 只回显、无运动学。均为阶段目标外的已声明限制。

已明确声明、且不属于 NAV-10 目标的事项：多轮闭环（NAV-11）、真实定位/位移、完整视觉能力认证、
08A 的身份锚定限制（prompt 锚定下 `Identified as` 无法区分真读与声明读）。

## 6. 测试与证据可信度

有直接日志支持的（本评审读取并核对）：

- `tests/vln/test_nav_execution.py` 37 passed（`04_tests.txt` 第 1-4 行；测试源码本评审独立点数为 37 项，参数化展开一致）。
- `tests/integration/test_vln_nav_10.py` 3 passed + 2 skipped（同文件第 6-9 行；skip 为真实模型门控，符合源码 `_gate()`）。
- NAV-09 回归 23 passed + 4 skipped；既有 Host 回归 52 passed；全量 758 passed + 77 skipped；pyflakes exit 0（同文件）。
- 真实模型 + 真实 Host：`2 passed, 3 deselected in 22.34s, EXIT=0`（`03_real_model_test.log`，含两行实时记录）。

本评审自行执行的计算（非测试运行）：prompt 长度/SHA-256 复算、heading 数学复算、
RAW `raw_model_output` → NAV-09 三层 → payload/stub 一致性复算、Host/图像 SHA-256 重算、
`02_real_model_raw.jsonl` 与 `docs/M1-VLN-NAV-10-RAW.jsonl` diff（为空）。

仅见于实施报告、无法独立重放的：两条真实链路本身的模型推理内容（本评审按约束未重发请求；
以 §4.3 所列交叉证据采信）。

## 7. 最小修订建议

未发现需要阻止 NAV-10 接受的实质性缺陷，无必须修订项。供 NAV-11 参考的改进（非本任务要求）：
`_validated_stub_output` 可增加对 `response.execution_status == "completed"` 的显式断言，
把 N3 的间接保证变为直接保证（单行检查 + 一个参数化用例即可）。

## 8. 范围声明

本评审未覆盖：NAV-11 多轮闭环设计与实施、真实车辆运动学/定位/路径规划、ROS2/Nav2 集成、
RIGHT 方向能力研究、完整视觉能力认证、Agent-Kernel 全面安全审计、全仓库质量治理、
NAV-07C/08A/09 已接受结论的重审、Git 历史整理与提交流程。K0 并发/生命周期已知风险未重审。

## 9. 证据清单

直接读取的文件：

- 报告/证据：`docs/M1-VLN-NAV-10-RESULT.md`、`docs/M1-VLN-NAV-10-RAW.jsonl`、
  `/tmp/vln-m1-nav-10-accept-20261017T121923/{00_baseline,04_tests,05_final_state}.txt`、
  `.../01_investigation_report.md`（节选）、`.../02_real_model_raw.jsonl`（diff 比对）、
  `.../03_real_model_test.log`。
- 新增实现：`src/vln/nav_execution.py`、`src/vln/vlm/image_path_client.py`。
- 新增测试：`tests/vln/test_nav_execution.py`、`tests/integration/test_vln_nav_10.py`。
- 既有实现：`src/vln/nav/visual_decision.py`、`src/vln/nav/adapter.py`、
  `src/vln/client/request_builder.py`、`src/vln/client/host_client.py`、
  `src/vln/ipc/envelope.py`、`runtime_host/kernel_host.cpp`、
  `src/vln/vlm/server_client.py`（`generate_image` 段）、
  `tests/integration/test_vln_nav_07b.py`（`_install_recorder` 段）。

执行过的命令（全部只读或纯计算）：`pwd`/`git branch --show-current`/`git rev-parse HEAD`/
`git status --short`（含 Agent-Kernel、runtime_host、ipc、client、intent、observation 路径）、
`git diff --stat` 及 `server_client.py`/`__init__.py`/`pyproject.toml` 定向 diff、
`ls`（证据目录与核心文件）、`sha256sum`（Host 二进制 + 两帧图像）、
`diff`（tmp 与 docs 的 RAW）、`sed -n`/`grep -n`（源码定位）、
两次 `PYTHONPATH=src python -c`（prompt 哈希/heading 复算；RAW 数据 NAV-09 链复算）。

引用的实施报告陈述（未独立重放）：两条真实模型请求的服务端行为、真实 Host 进程当时的运行时状态。
