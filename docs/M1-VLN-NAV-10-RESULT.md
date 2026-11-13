# M1-VLN-NAV-10-RESULT

Task: 建立并验证首次真实功能链 —— 真实图像 + 停车指令 → 现有模型客户端 →
NAV-09 视觉决策解析/校验 → NAV-09 `AgentIntent v1` 适配 → 现有 IPC 请求构建器 →
现有 `HostClient` → Agent-Kernel 能力注册、授权及 Runtime Host →
`parking.move` Stub → 实际 Response → 意图与 Response 关联验证。

## 1. 任务目标与范围

本任务要证明的不是“生成了 JSON”、不是“单元测试通过”、也不是“Host 能独立执行”，
而是：**由 NAV-09 决策链实际生成的 `AgentIntent` 被提交到既有 Agent-Kernel 授权执行链，
并获得与该请求对应的真实 Stub Response。**

范围与边界：

- 仅在 `/home/gaosong/Agentic_Program/VLN-AVP` 内工作。
- `Agent-Kernel/` 快照未修改（`git status --short Agent-Kernel` 为空）。
- 未修改 `AgentIntent v1`、`vln.ipc`、`vln.client`、NAV-09 三层、`runtime_host/`。
- 未重建 Host，未下载模型，未安装依赖，未提交、未推送。
- 只执行了 `parking.move` simulation stub；没有车辆或真实执行器被操作。

## 2. 实施前只读接口调查

完整调查报告：`/tmp/vln-m1-nav-10-accept-20261017T121923/01_investigation_report.md`。
实施前工作区快照：同目录 `00_baseline.txt`。

- 分支 `main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`（与历史参照一致）。
- `git status --short`：4 个既有未提交修改（`pyproject.toml` 的 NAV-09 包列表，
  以及 06A/07B 遗留的 `src/vln/vlm/__init__.py`、`src/vln/vlm/server_client.py`、
  `tests/vln/test_server_client.py`），其余为历史未跟踪产物；没有清理或恢复。
- NAV-09 交付文件、`docs/M1-VLN-NAV-09-RESULT.md`、`docs/M1-VLN-NAV-09-RAW.jsonl`
  均存在。
- Host 二进制 `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host` 存在且可执行。
- 真实模型服务 `http://127.0.0.1:8100` 的 `/health` 返回
  `status=ok`、`model=ZDTaichu5.0-9B`、`device=cuda:0`、`dtype=torch.bfloat16`。
- `images/` 中存在 08A/09 使用并认证的原生 EXIT 帧；未做任何裁剪/旋转/放大。

## 3. 实际接口与调用链

### 3.1 NAV-09

源码：`src/vln/nav/visual_decision.py`、`src/vln/nav/adapter.py`、`src/vln/nav/errors.py`。

- `parse_visual_decision(raw_text: str) -> VisualNavigationDecision`
  - 只判断结构：六个字段各出现一次；缺失、重复（歧义块）、空值、非字符串/空白
    都抛 `VisualDecisionParseError`；不默认、不猜测。
- `verify_visual_decision(decision, *, expected_identity: str) -> NavigationDirective`
  - `Visible == 是`；`Identified as` 必须与调用方请求的身份整词匹配；
    `Relative position` / `Next direction` 必须为闭集词表且相互一致。
  - 拒绝类型：`TargetNotVisibleError`、`TargetIdentityMismatchError`、
    `VisualDecisionValidationError`。
- `to_agent_intent(directive, *, pose: VehiclePose, intent_id: str) -> AgentIntent`
  - `target.x/y = pose.x/y`；
    `target.heading = normalize_heading(pose.heading + DIRECTION_HEADING_DELTA[direction])`；
    LEFT `+pi/2`、RIGHT `-pi/2`、STRAIGHT `0.0`；无位移、无运动学。
  - 缺失/非法 pose、未声明方向抛 `NavigationMappingError`；非法 `intent_id`
    原样抛出 `AgentIntentValidationError`。
- 所有 NAV-09 错误根植于 `AgentIntentError`。

### 3.2 IPC 与 HostClient

- `src/vln/client/request_builder.py::build_request(intent, *, request_id) -> Request`
  - `capability_id <- intent.action`；`payload <- intent.to_payload()`；
    `request_id` 由调用方提供，**不从 `intent_id` 派生**。
- `Request` 字段：`protocol_version`、`request_id`、`type`、`capability_id`、`payload`。
- `HostClient(command, ...)`：惰性启动子进程；`send(Request) -> Response`；
  严格校验响应 `request_id` 与请求一致；无自动重试；传输失败/结果不确定分别用
  `TransportError` / `HostTerminatedError` / `UncertainOutcomeError` 表达。
- `Response` 字段：`protocol_version`、`request_id`、`host_kind`、`accepted`、
  `submission_status`、`observation_status`、`execution_status`、`output`、`error`；
  `ok = accepted and submission_status=="completed" and observation_status=="success"`。

### 3.3 Agent-Kernel 授权与 Stub

`runtime_host/kernel_host.cpp`：

```
Runtime::RegisterCapability("test.echo", ...)
Runtime::RegisterCapability("parking.move", RunParkingMoveStub)
IssueRuntimeExecutionAuthority(*runtime) -> Port().Submit(...) / Observe(request_id)
  -> Runtime::Run -> capability invoker -> ak::ExecutionResult
```

成功输出 v1（精确字段集）：

```
output_version, status="stub_completed", execution_mode="simulation",
action="parking.move", intent_id, target{x,y,heading}
```

Host 返回 `host_kind="kernel"`；`execution_status` 来自 Kernel 自己的
per-invocation `ExecutionResult`。Stub 只回显输入目标，不表示车辆移动。

### 3.4 真实图像模型入口

- `ZDTaichuServerBackend.generate_image(image_path, instruction) -> str`
  是现有已确认的多模态入口；图片以 `data:` URI 发送，单次 POST，无重试、无重定向。
- 现有 `ZDTaichuModelClient` 的 server backend 文本路径明确拒绝内存图片，因此
  NAV-10 新增一个极小的 `ModelClient` 适配器
  `src/vln/vlm/image_path_client.py::ServerImageModelClient`：
  把“本地图像路径”作为 observation，原样委托给现有
  `ZDTaichuServerBackend.generate_image`，不新增模型、不新增端点、不解析/修复输出。

## 4. 修改文件及理由

新增（本任务净改动）：

| 路径 | 理由 |
|---|---|
| `src/vln/nav_execution.py` | 唯一的单轮编排入口：模型 → NAV-09 三层 → `build_request` → `HostClient` → Response 校验/关联。不重实现任何既有层。 |
| `src/vln/vlm/image_path_client.py` | 以现有 `ModelClient` 形状复用现有 server backend 的 `generate_image`，因为现有 `ZDTaichuModelClient` 的文本路径不支持本地图像文件。 |
| `tests/vln/test_nav_execution.py` | 37 个离线单元测试：成功顺序/关联、所有拒绝路径、builder/host 零调用断言、Host 失败、Response 结构。 |
| `tests/integration/test_vln_nav_10.py` | 3 个 mock-model + 真实 Host 集成测试；2 个门控真实模型 + 真实 Host 测试；反馈编码测试。 |
| `docs/M1-VLN-NAV-10-RESULT.md` | 本报告。 |
| `docs/M1-VLN-NAV-10-RAW.jsonl` | 2 条真实模型 + 真实 Host 运行的原始证据记录。 |

未修改任何 tracked 文件；`git diff --stat` 仍只有任务开始前已存在的 4 个修改。
`Agent-Kernel/`、`runtime_host/`、`src/vln/nav/` 既有三层、`vln.ipc`、`vln.client`、
`vln.intent` 均无 diff。

## 5. NAV-09 到 Host 的真实编排流程

`src/vln/nav_execution.py::run_visual_parking_intent`：

1. `model.generate(observation, instruction)`：observation 为本地图像路径时，
   `ServerImageModelClient` 委托现有 `ZDTaichuServerBackend.generate_image`；
2. `parse_visual_decision(raw_text)`；
3. `verify_visual_decision(decision, expected_identity=...)`；
4. `to_agent_intent(directive, pose=..., intent_id=...)`；
5. `request_builder(intent, request_id=...)`（默认即现有 `build_request`）；
6. `with host_client_factory() as client: client.send(request)`；
7. `_validated_stub_output(response, request, intent)`：
   - `response.request_id == request.request_id`；
   - `response.ok`；
   - `host_kind == "kernel"`；
   - output 是合法 JSON、字段集精确、`output_version/status/execution_mode/action`
     符合 Stub v1；
   - output `intent_id` 等于本轮 intent 的 `intent_id`；
   - output `target` 等于本轮 intent 的 target。

顺序上的 fail-closed：Host client 只在三层 NAV-09 成功且 `build_request` 成功后
才构造；模型失败、决策拒绝、映射失败、请求构建失败都不会启动 Host 进程。
Host 传输错误原样向上传播，不重试。

返回的 `VisualParkingExecution` 保留 `raw_model_output`、`decision`、`directive`、
`intent`、`pose`、`request`、`response`、`stub_output`，因此一轮的完整证据可关联。
非成功 Host Response 不被转成成功：`ok=False`、`stub_output=None`。

## 6. 模拟 pose 的来源及语义

本仓库没有定位、里程计或模拟器，无法提供真实车辆 pose。NAV-10 使用调用方显式注入的：

```python
SIMULATED_TEST_POSE = VehiclePose(x=12.5, y=-4.0, heading=0.25)
```

- 该常量只出现在测试中，明确标注 `SIMULATED/TEST`；
- `run_visual_parking_intent` 的 `pose` 是**必填关键字参数，没有默认值**
  （单元测试 `test_pose_has_no_hidden_default` 断言）；
- 它不是测量值、不是真实车辆位置；heading 只是 NAV-09 约定的载体；
- 实际映射严格沿用 NAV-09：x/y 原样继承，heading 按方向增量并规范化：
  - EXIT/LEFT：`normalize_heading(0.25 + pi/2) = 1.8207963267948966`
  - EXIT/AHEAD：`0.25` 不变
- 不计算位移，不做路径规划、运动学或碰撞检查。

## 7. 测试分层结果

完整命令与退出状态：`/tmp/vln-m1-nav-10-accept-20261017T121923/04_tests.txt`。

| 层级 | 命令 | 结果 |
|---|---|---|
| NAV-10 新增单元测试 | `python -m pytest tests/vln/test_nav_execution.py -q` | **37 passed**，exit 0 |
| NAV-10 新增集成测试（mock model + 真实 Host；门控真实模型跳过） | `VLN_KERNEL_HOST_EXE=... python -m pytest tests/integration/test_vln_nav_10.py -q` | **3 passed, 2 skipped**，exit 0 |
| NAV-09 回归 | `python -m pytest tests/integration/test_vln_nav_09.py -q` | **23 passed, 4 skipped**，exit 0 |
| 既有真实 Host 回归 | `VLN_KERNEL_HOST_EXE=... python -m pytest tests/integration/test_kernel_host.py tests/integration/test_vln_loop_e2e.py -q` | **52 passed**，exit 0 |
| 全量回归（带 Host） | `VLN_KERNEL_HOST_EXE=... python -m pytest -q` | **758 passed, 77 skipped**，exit 0 |
| lint | `python -m pyflakes src/vln/nav_execution.py src/vln/vlm/image_path_client.py tests/vln/test_nav_execution.py tests/integration/test_vln_nav_10.py` | 无输出，exit 0 |
| 真实模型 + NAV-09 + 真实 Host + Stub | 见 §8 | **2 passed, 3 deselected**，exit 0 |

分层说明（不合并为“所有测试通过”）：

1. **NAV-10 单元测试**：模型和 Host 都是显式测试替身。只证明编排顺序、失败关闭、
   intent/request/response 关联和 Response 契约校验；**不证明真实推理或真实执行**。
2. **NAV-10 集成测试（mock model + 真实 Host）**：
   `test_nav09_intent_executes_through_real_kernel`、
   `test_real_host_rejection_is_returned_as_failure_not_faked`、
   `test_the_real_host_response_is_encoded_by_the_existing_feedback_encoder`。
   Mock 只提供受控 raw text；NAV-09 三层真实执行，随后经真实
   `build_request`/`HostClient`/`kernel_host` 执行。证明 NAV-09 意图进入真实 Kernel，
   **不证明真实推理**。
3. **既有真实 Host 回归**：上述 52 项，证明原有 `test.echo` / `parking.move` /
   失败路径仍工作；不是 NAV-09 意图执行的证据。
4. **真实模型请求及原始输出**：2 条，见 §8；raw 与 NAV-09 历史记录逐字节一致。
5. **完整链路证据**：2 条真实模型 + 真实 Host + Stub，均 `executed`、`ok=True`，
   request_id / intent_id / target 三项关联均为 true。

## 8. 真实模型试验的原始证据位置

- 证据目录：`/tmp/vln-m1-nav-10-accept-20261017T121923/`
- 原始记录（未改写）：`02_real_model_raw.jsonl`；耐久副本：
  `docs/M1-VLN-NAV-10-RAW.jsonl`
- 测试日志：`03_real_model_test.log`
- 每条记录含：prompt SHA-256（934 字符，与 NAV-09 相同）、image 的路径/媒体类型/
  字节数/SHA-256、`wire_image_matches_file=true`、模型原始回答、usage、
  NAV-09 解析/校验结果、AgentIntent payload、IPC request、真实 Response、
  Stub output、pose 的 simulated 标注、Host 路径与 SHA-256。

| Case | 帧 / 目标 | 模型 `Identified as` | 决策 | Intent target | 结果 |
|---|---|---|---|---|---|
| `NAV10-EXIT-LEFT` | IMG-01 / 出口 | `出口 EXIT` | 是 / LEFT / LEFT | `x=12.5,y=-4.0,heading=1.8207963267948966` | `executed` |
| `NAV10-EXIT-AHEAD` | IMG-04 / 出口 | `出口` | 是 / AHEAD / STRAIGHT | `x=12.5,y=-4.0,heading=0.25` | `executed` |

- 模型服务：已有 loopback 服务，`/health` 为 `ZDTaichu5.0-9B` / `cuda:0` /
  `torch.bfloat16`；本轮共 2 次 POST，`temperature=0.0`、`enable_thinking=False`、
  `max_new_tokens=400`。
- 图像：两帧均为原生 PNG，`wire_image_matches_file=true`；未做预处理。
- **raw 与 NAV-09 记录逐字节一致**（两例均 true），说明这是对同一行为的复测，
  不是新的随机结果。
- 未保存 base64 图像体（避免大体积/敏感数据）；以文件 SHA-256 + wire 校验证明
  实际发送的就是该文件。

## 9. AgentIntent 与实际 Response 的关联证据

关联使用两个既有身份，不依赖“目标坐标相同”这一弱证据：

1. **IPC 信封 `request_id`**：请求 `nav-10-real-req-exit-left` /
   `nav-10-real-req-exit-ahead`；响应 `request_id` 分别相同。
   `HostClient.send` 本身拒绝不匹配的 `request_id`，编排层再次校验。
2. **Stub 回显的 `intent_id` + `target`**：
   - `nav-10-real-exit-left` / `nav-10-real-exit-ahead`；
   - 与本轮 `to_agent_intent` 生成的 intent 完全一致；
   - target 的三个数值也与 intent 完全一致。

两例记录中的 `correlated` 均为：

```json
{"request_id_matches": true, "stub_intent_id_matches": true, "stub_target_matches": true}
```

响应字段由不同层产生，联合断言才构成真实执行证据：

- `accepted` / `submission_status` / `observation_status`：Host 授权端口；
- `execution_status="completed"`：Kernel 自己的 per-invocation ExecutionResult；
- `output`：只有 `Runtime::Run` 执行 Stub 后才存在；
- `host_kind="kernel"`：不是 test-only stub host。

## 10. Host / Kernel / Stub 失败路径

| 场景 | 证据 | 结果 |
|---|---|---|
| 模型失败 | `test_a_model_failure_...`、`test_an_arbitrary_model_exception_...` | `ModelCallError`；Host/builder 均 0 次 |
| 结构/可见性/身份/方向/自相矛盾 | 11 个参数化离线用例 | NAV-09 对应错误；Host/builder 均 0 次 |
| 缺失 pose / 非法 intent_id | `test_a_missing_pose_...`、`test_an_invalid_intent_id_...` | `NavigationMappingError` / `AgentIntentValidationError`；不执行 |
| 请求构建失败 | `test_a_request_builder_failure_...` | 原始异常传播；builder 1 次、Host 0 次 |
| Host 传输失败 | `test_a_transport_failure_...` | `HostTerminatedError` 传播；1 次发送、不重试 |
| Host 不可用 | `test_an_unavailable_host_...` | `OSError` 传播；无伪造成功 |
| 真实 Host/Kernel 拒绝 | `test_real_host_rejection_is_returned_as_failure_not_faked` | `accepted=True` 但 `submission_status=failed`、`observation_status=failure`、`execution_status=None`、`output=None`、`error.code=capability-not-found`；`ok=False` |
| 授权/提交被拒（`accepted=False`） | `test_a_rejected_response_...`（离线） | 返回 `ok=False`、`stub_output=None`，不伪装成功 |
| 成功的 Response 但 host_kind 非 kernel | `test_an_untrustworthy_success_response_...` | `NavigationExecutionError` |
| output 非法 JSON/字段缺失/intent_id 或 target 不匹配 | 同上参数化 | `NavigationExecutionError`，保留实际 response |
| 成功但无 output | `test_a_success_response_without_output_...` | `NavigationExecutionError` |

不透明重试：`HostClient` 和编排层都不重试。真实 Host 的授权拒绝输入在当前 stub
Host 中没有可配置的拒绝开关，因此“真实授权拒绝”未被直接触发；其可观察分支
（`accepted=False`、非成功状态）由离线测试覆盖，未将其宣称为真实 Host 证据。

## 11. 尚未完成的事项

- 真实模型只跑了两个 EXIT 正例；没有在 NAV-10 中再次执行真实模型的“目标不可见/
  身份不匹配”轮次（NAV-09 已有 P07 拒绝证据；NAV-10 的拒绝路径由离线测试覆盖）。
- 没有真实 RIGHT 正例；08A 已说明现有四帧没有可认证的直立 RIGHT 目标。
- pose 是模拟/测试值；没有真实定位/里程计，没有位移模型、轨迹、可达性或碰撞检查。
- `parking.move` 是回显 Stub；`stub_completed` 不表示车辆移动或到达。
- 单轮执行；`ResponseFeedbackEncoder` / `CompositeObservationEncoder` 已对一个
  **真实 Host Response** 做过编码验证，但没有在 NAV-10 中扩展为多轮真实闭环。
- Host 二进制未重建。其 SHA-256 为
  `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`；
  mtime 晚于 `runtime_host/kernel_host.cpp`，CMakeCache 指向本仓库源码树，
  但构建元数据不能密码学地证明二进制与当前源码完全一致。
- 08A 的身份锚定限制仍存在：`Identified as` 是模型“声明的读取”，本链无法区分
  真读与因 prompt 锚定而声明；只有 target-free 对照能检测。
- 未直接触发真实 Host 的授权拒绝（见 §10）。

## 12. NAV-11 建议

1. 用真实定位/里程计或明确冻结的仿真 pose 源替换测试注入的
   `SIMULATED_TEST_POSE`；如果需要位移，先决定并记录 map frame 语义。
2. 把单轮编排扩展为多轮反馈闭环：将本轮真实 Response 经现有
   `ResponseFeedbackEncoder`/`CompositeObservationEncoder` 编码后交给下一轮模型，
   并保留每轮 intent/request/response 关联。
3. 增加真实模型的负例轮次（目标不可见、身份不匹配、方向不确定），验证
   “拒绝即不调用 Host”在真实模型输出上的行为。
4. 扩大真实样本集，优先补充可认证的 RIGHT 正例；继续禁止用单样本结果宣称
   生产安全认证。
5. 在 Host 侧提供可配置的授权拒绝/取消/超时测试入口，以便直接验证授权拒绝
   不会伪装成执行成功；仍不重试可能已执行的停车动作。
6. 记录 Host 构建来源（源码 commit/构建命令/产物哈希）以便复现；本任务按约束
   未重建。

## 13. 最终裁决建议

**`ACCEPTED_WITH_NOTES`**

理由：

- 完整真实链路已直接验证：真实原生图像 → 真实 ZDTaichu 服务 → NAV-09 三层 →
  由 NAV-09 实际生成的 `AgentIntent` → 现有 `build_request` → 现有 `HostClient` →
  真实 Agent-Kernel 授权/Runtime Host → `parking.move` Stub → 实际 Response；
  两例均 `host_kind="kernel"`、`execution_status="completed"`、`ok=True`。
- 意图与响应关联有直接证据：信封 `request_id` 匹配，Stub 回显的 `intent_id`
  与 target 与本轮 intent 完全一致；不是仅凭“目标坐标相同”推断。
- 核心失败路径有直接或参数化证据：决策拒绝/模型失败/请求构建失败均在 Host 前
  停止；真实 Host/Kernel 拒绝返回真实失败且无伪造输出；传输失败不重试。
- 未达到 plain `ACCEPTED` 的原因：pose 是模拟值，映射是约定而非车辆运动学；
  Stub 只回显；真实模型只有两个 EXIT 正例，未在本任务中重跑真实拒绝轮次；
  Host 二进制未重建且来源只能以构建元数据支持；真实授权拒绝未被直接触发。
  这些限制已明确记录，不阻止 NAV-10 的阶段目标。

## 14. 证据、复现与 Git 状态

- 证据目录：`/tmp/vln-m1-nav-10-accept-20261017T121923/`
  - `00_baseline.txt` - 实施前 HEAD/status/host/health/images
  - `01_investigation_report.md` - 只读接口调查报告
  - `02_real_model_raw.jsonl` - 2 条真实模型原始记录
  - `03_real_model_test.log` - 真实模型测试输出与退出码
  - `04_tests.txt` - 所有测试命令、完整输出、退出码、NAV-10 test ids
  - `05_final_state.txt` - 最终 HEAD/status/diff stat/文件哈希/host 哈希
- 耐久原始证据：`docs/M1-VLN-NAV-10-RAW.jsonl`
- Host：`/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`，
  SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`；
  **未重建**。
- 模型：未下载、未安装/重建推理环境；只向已在运行的 loopback 服务发送 2 次请求。
- Git：HEAD 仍为 `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`；未提交、未推送；
  `Agent-Kernel/` 无改动。

复现：

```bash
python -m pytest tests/vln/test_nav_execution.py -q
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
  python -m pytest tests/integration/test_vln_nav_10.py -q
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
VLN_ZDTAICHU_NAV_10=1 \
VLN_ZDTAICHU_NAV_10_OUT=/tmp/vln-m1-nav-10-real.jsonl \
  python -m pytest tests/integration/test_vln_nav_10.py -q -s -k real_model
```
