# M1-VLN-CARLA-02-EXEC 结果报告：Agent-Kernel 真实执行集成

- 日期：2026-10-25
- **最终状态：`PARTIAL`**
  - Kernel Runtime Host、能力注册/授权、`parking.move` 实现、真实 CARLA 运动、后置状态关联、多轮新图像闭环与安全失败关闭均已实际验证。
  - **最终目标到达未完成**：真实模型在 w8 连续选择 `STRAIGHT`，而路线唯一可行边为右转，路线仲裁按既有规则拒绝，车辆安全停止。没有绕过仲裁或模型来制造到达。
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`（起始与结束相同）
- 未执行 `git commit`、`git push` 或任何历史改写；`Agent-Kernel/` 未修改。

## 1. 工作区说明

起始工作区已有大量未跟踪文档；`scripts/`、`src/vln/carla/` 及 01B–01E 的测试文件在本次开始前就属于**未跟踪的既有工作区文件**。本次在这些文件上修改/新增，未触碰 `pyproject.toml` 等无关修改，未清理任何既有文件。

## 2. 修改文件

| 文件 | 状态 | 目的 |
|---|---|---|
| `runtime_host/kernel_host.cpp` | 修改（已跟踪） | `parking.move` 可选 CARLA 执行桥；无桥时保持原 stub 逐字节行为；输出 v2；失败关闭；由真实前后状态重算 `moved_m` |
| `runtime_host/README.md` | 修改（已跟踪） | 记录桥接环境变量、授权语义与无桥回退 |
| `src/vln/carla/kernel_bridge.py` | 新增 | 回环 JSONL 执行桥：token、单次执行许可、request/intent/target/payload 关联、单执行互斥、失败关闭、事务证据 |
| `src/vln/carla/__init__.py` | 修改 | 导出桥接类型 |
| `scripts/carla_vln_navigate.py` | 修改 | 新增 `--kernel-host`；每轮经真实 Kernel 执行仲裁后的路段；记录 Kernel/桥/车辆关联；异常制动 |
| `tests/vln/test_carla_kernel_bridge.py` | 新增 | 9 项桥接授权/拒绝/异常/位移计算单元测试 |
| `tests/integration/test_carla_kernel_execution.py` | 新增 | 9 项真实 C++ Host + 桥接的链路与失败关闭测试 |
| `docs/M1-VLN-CARLA-02-RESULT.md` | 新增 | 本报告 |

未修改：`Agent-Kernel/`、`src/vln/nav/` 核心契约、`src/vln/vlm/` 核心接口、`src/vln/intent/` 核心契约、01B/01D/01E 控制与目标判定语义、NAV-12A/B/C 安全边界。

## 3. 核实后的真实接口

### 3.1 Runtime Host 调用入口

`runtime_host/kernel_host.cpp`（真实 C++ Host）：

```
main -> HandleRequestLine -> ExecuteViaKernel
  -> IssueRuntimeExecutionAuthority(*runtime)          // 唯一生产授权工厂
  -> RuntimeExecutionAuthorityHandle::Port()
  -> Port().Submit(RuntimeInvocationRequest)
  -> Port().Observe(request_id)
  -> Runtime::Run -> CapabilityResolver -> 已注册 invoker
  -> runtime->GetInvocationResult(request_id)          // 真实 ExecutionResult
```

- `Runtime` 是 one-shot：每个请求新建一个 Runtime，进程串行处理请求。
- 关联字段语义：IPC `request_id` 是关联 ID；`intent_id` 是语义意图 ID；二者独立，不互相覆盖。
- 失败表达：能力未注册 → `capability-not-found`；invoker 抛错 → Kernel `ExecutionStatus::kFailed`、Host `execution_status="failed"`、`error.code="capability-invocation-failed"`；协议层错误在进入执行前返回。

### 3.2 `parking.move` 注册与授权

- 注册：`runtime->RegisterCapability("parking.move", provider, invoker)`；provider 在桥接模式为 `vln.parking.carla`，否则为 `vln.parking.stub`。
- 授权：Host 只能通过 `IssueRuntimeExecutionAuthority` 获得 port；没有直接构造 `RuntimePublicApiAdapter`，也没有直接调用底层实现。
- 本 Kernel 基线**不存在按调用者 identity 的 capability grant 模型**；本次没有发明或扩大权限，也没有移除任何授权检查。桥接的单次执行许可是在 Kernel 授权路径之外的**额外**执行前置条件，不是绕过 Kernel 的替代授权。

### 3.3 CARLA 执行入口

- 会话/车辆生命周期、受限控制器、安全门、制动、后置状态和清理均在既有 01B/01E 代码中：
  - `scripts/carla_parking_nav.py`: `Session`、`safety_check`、`pure_pursuit_command`、`SegmentMonitor`、`brake_to_stop`、`state_of`
  - `scripts/carla_vln_navigate.py`: `_drive_segment`、`_state_metadata`、`_capture_round_observation`
  - `src/vln/carla/session.py`: `cleanup_session`
- 本次没有在 Kernel 外先执行 CARLA 再回填结果：每个路段的 `_drive_segment` 只由 Kernel 已授权并在阻塞等待中的 `parking.move` invoker 通过桥接同步调用。

### 3.4 实际链路

```
CARLA 新帧 + 真实状态
  -> 真实 ZDTaichu5.0-9B HTTP
  -> parse_visual_decision -> verify_visual_decision -> to_agent_intent
  -> arbitrate_route（相对航向 + 图可达性）
  -> 执行前 safety_check
  -> 由仲裁后的路段目标构造导航 AgentIntent v1（不是模型方向编码）
  -> build_request -> HostClient -> Kernel Host
  -> IssueRuntimeExecutionAuthority -> Port.Submit/Observe -> Runtime::Run
  -> 已注册 parking.move invoker
  -> 回环桥（token + 单次许可）-> 既有 _drive_segment / Pure Pursuit / 安全门
  -> CARLA VehicleControl -> brake_to_stop -> 真实 post_state
  -> Host 输出 v2（由 pre/post 重算 moved_m）
  -> 下一轮使用新图像与该 post_state
```

说明：`to_agent_intent` 产生的方向意图按既有契约把 `target.x/y` 设为当前位姿、`heading` 设为方向编码。它不作为车辆控制目标；Kernel 执行请求的 `target` 是**仲裁选中路段的目标节点坐标**，由 `AgentIntent` 构造器重新校验。模型中没有任何油门/刹车/转向数值进入执行。

## 4. 构建与运行命令

```bash
cmake -S runtime_host -B /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build \
  -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DAGENT_KERNEL_SOURCE_DIR="$PWD/Agent-Kernel" \
  -DNLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include
cmake --build /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build --target kernel_host

CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-02" \
  ./scripts/run_carla_vln_navigate.sh \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host
```

CARLA：0.10.0，`Carla/Maps/UndergroundCarPark`；Taichu：`http://127.0.0.1:8100/v1/chat/completions`（未启动/停止/重配该服务）。

## 5. 主运行逐轮证据

主运行：`docs/evidence/carla-02/result.json`。3 次真实模型 HTTP 200，3 张不同新图像，2 段 Kernel 驱动真实运动，第 3 轮路线仲裁拒绝。

| 轮次 | 图像 / 帧 | intent_id | Kernel request_id | Host 结果 | 桥事务 | pre_state | post_state | 实际位移 | 段目标 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `round_01_frame_000082.png` / 82 | `carla-01e-r1-f82` | `carla-02-r01-req-84` | kernel / completed | authorized, started, finished, completed | `(-7.599,-7.600)` yaw `-17.526°` speed 0 | `(-5.597,-9.639)` yaw `-42.956°` speed 0 | **2.858 m** | w6，58 步 |
| 2 | `round_02_frame_000175.png` / 175 | `carla-01e-r2-f175` | `carla-02-r02-req-177` | kernel / completed | authorized, started, finished, completed | `(-5.597,-9.639)` yaw `-42.956°` speed 0 | `(-4.166,-13.501)` yaw `-72.348°` speed 0 | **4.119 m** | w8，73 步 |
| 3 | `round_03_frame_000283.png` / 283 | `carla-01e-r3-f283` | 未提交 | **未调用 Kernel** | 无事务 | `(-4.166,-13.501)` speed 0 | 同 pre（安全停止） | **0 m** | 仲裁拒绝 |

- 累计实际位移：**6.976 m**。
- 每段 `segment_success=true`、`stop_reason=success`、`stopped=true`；`post_state.speed=0`。
- 第 2 轮 `pre_state` 与第 1 轮 `post_state` 一致；每轮图像 SHA 不同；`linkage` 检查全部为 True。
- Host 输出 v2 的 `moved_m` 与 Python 桥事务、以及由 pre/post 重新计算的位移一致（检查 `kernel_motion_matches_post_state=true`）。
- 模型响应：`chatcmpl-c1eb4a36743a4fe5a7458160`、`chatcmpl-674407d7d62649e6a9e6a687`、`chatcmpl-9acc2fce859142718bb4f6de`，均 HTTP 200。
- 图像 SHA-256：`f00712bf…b821`、`a64921f8…61f6`、`4d541174…4360`。

### 第 3 轮拒绝

- 模型输出：`Identified as B1 / Visible 是 / Relative position AHEAD / Next direction STRAIGHT`。
- 仲裁：`no_compatible_route`；w8 唯一可达前进边为 w8→w9，相对航向为右转，STRAIGHT 与可行路线冲突。
- 结果：未向 Kernel 提交请求、未调用底层控制器、车辆制动并保持原位。

## 6. 最终目标判定（01E 真实判定）

- 最终位姿：`(-4.166,-13.501,5.786)`，yaw `-72.348°`，speed `0`。
- `final_goal_evaluation.status = not_reached`
- 目标距离 **6.501 m**（容差 1.5 m）→ `distance_above_tolerance`
- 航向误差 **17.652°**（容差 30°，通过）
- 速度 `0 < 0.25 m/s`，`stopped=true`
- 没有用中间路点完成替代目标到达；未报告成功。

### 多次真实运行

同一默认配置共运行 6 次，另有 2 次配置变化：

| 运行 | 配置 | 完成段数 | 总位移 | 最终目标距离 | 失败点 |
|---|---|---|---|---|---|
| `carla-02`（主） | 01E 默认 | 2 | 6.976 m | 6.501 m | w8 模型 STRAIGHT，仲裁拒绝 |
| `carla-02-run2` | 默认 | 2 | 6.976 m | 6.501 m | 同上 |
| `carla-02-run3` | 默认 | 1 | 2.858 m | 10.483 m | w6 模型 STRAIGHT，仲裁拒绝 |
| `carla-02-run4` | `--round-fovs 100,60` | 2 | 6.976 m | 6.501 m | w8 同上 |
| `carla-02-run5` | 最大/最清晰 B1 消歧提示 | 2 | 6.976 m | 6.501 m | w8 同上 |
| `carla-02-run6` | 默认 | 2 | 6.976 m | 6.501 m | w8 同上 |

这些运行都使用真实模型、真实 CARLA 与真实目标判定；失败原因是模型对 w6/w8 的画面判断，而不是 Kernel 或车辆执行链路。现场图像显示画面中央与右侧同时存在 B1 标识。

## 7. 安全失败测试

### 7.1 授权失败（真实链路，真实 CARLA）

用测试包装器让 Host 使用错误 token，其余保持真实：

```
docs/evidence/carla-02-safety-auth-fail/
```

- Host 实际收到并执行了 `parking.move` 请求；桥返回 `token mismatch`，事务：`authorized=false`、`handler_started=false`、`handler_finished=false`。
- 车辆未运动：`moved_m=0.0`，最终位置与 spawn 完全相同 `(-7.599,-7.600)`，speed 0。
- Host/Kernel 结果：`execution_status=failed`、`capability-invocation-failed`；任务 `FAIL / execution_error`。
- 没有用 stub 成功或伪造返回值掩盖拒绝。

### 7.2 意图拒绝（真实链路，真实 CARLA）

```
docs/evidence/carla-02-safety-intent-reject/
```

- `--targets B9`（画面不存在）；真实模型返回 B9 不可见。
- `verify_visual_decision` 抛出 `TargetNotVisibleError`，`decision.status=intent_rejected`。
- 未构造执行请求、无 Kernel 调用、无桥事务；最终位置与 spawn 相同，speed 0；清理正常。

### 7.3 路线拒绝（真实链路，真实 CARLA）

主运行第 3 轮：仲裁 `no_compatible_route`，未调用底层控制器，车辆安全停止，原因明确记录。没有把拒绝包装成成功。

### 7.4 执行异常

- 真实 Host + 桥接集成测试：桥接 handler 抛 `RuntimeError` → Kernel `execution_status=failed`；事务 `authorized=true`、`handler_started=true`、`handler_finished=false`，异常与 `request_id` 关联。
- 运行器中的真实 handler 用 `try/except` 捕获控制器异常，先 `_brake_and_state` 制动并读取真实状态，再返回 `status=failed`；若制动本身失败，`brake_error` 被记录，不会声称已安全停止。
- 本次**没有**对真实 CARLA 控制器注入异常；该项由真实 Host/桥接集成测试 + 代码路径验证，报告中不把它表述为真实车辆异常运行。

## 8. 测试与回归（本次实际执行）

| 范围 | 命令/证据 | 结果 |
|---|---|---|
| 新增桥接单元测试 | `tests/vln/test_carla_kernel_bridge.py` | **9 passed** |
| 新增 Kernel–CARLA 集成测试 | `tests/integration/test_carla_kernel_execution.py` | **9 passed** |
| Kernel Host + NAV-19 既有测试 | `test_kernel_host.py`、`test_nav19_host_execution.py` + 新增两项 | **69 passed** |
| CARLA/意图关键单元回归 | 控制、仲裁、目标、轮次关联、观察、NAV-19、请求构建、意图 | **242 passed** |
| NAV-12A/B/C 与决策链回归 | prompt、visual decision、observation、pipeline、model output、offline E2E | **315 passed** |
| 完整套件 | `python -m pytest`（`VLN_KERNEL_HOST_EXE` 已设置） | **1052 passed, 82 skipped, 2 failed** |
| 01B 真实 nominal | `docs/evidence/carla-02-regression-01b-nominal/` | **PASS**，232 步，最终 `(-3.81,-19.20)`，误差 0.82 m |
| 01B 真实 obstacle | `docs/evidence/carla-02-regression-01b-obstacle/` | **PASS**，47 步，`stop_reason=obstacle` |

完整套件的 2 个失败是既有问题：两个旧测试硬编码 `images/` 有 4 张图片，实际有 12 张。本次未修改 `images/` 或这两个测试，不是本次引入。

## 9. 资源清理

- 主运行：`leftover_vln_actors=0`、`destroy_errors=[]`、WorldSettings `restored=true`。
- 安全运行同样恢复设置并清理。
- 每次运行由 launcher 启动的 CARLA 均已停止；最终端口 2000 关闭，无遗留 `CarlaUnreal` 进程。
- 观察到一条 CARLA 客户端警告 `ERROR: failed to destroy actor 17`，出现在 01E 系运行末尾。已核实其来源：CARLA `LibCarla/source/carla/client/detail/Client.cpp:386-392` 的 `DestroyActor` 会捕获服务端异常、打印该日志并返回 `false`，因此不会进入 Python 的 `destroy_errors`。清理后的权威读取为 `leftover_vln_actors=0`，说明没有 VLN actor 残留；该警告对应一个已被服务端移除的陈旧句柄，不影响设置恢复结论。
- 桥 token 未写入日志或报告；证据中仅保留 endpoint 和 `token_recorded=false`。

## 10. 未完成事项、原因与限制

1. **最终目标到达未完成**：模型在 w6/w8 选择 `STRAIGHT`，与唯一可行右转路线冲突；仲裁与安全停止工作正确。没有绕过模型/仲裁制造到达。这是 `PARTIAL` 的唯一实质缺口。
2. **C++/Python 适配边界**：Kernel Host 是 C++ 进程，CARLA 控制器是 Python；本次通过回环、token 保护、单次许可的同步执行桥接入。Kernel 能力 invoker 在调用中阻塞，直到 CARLA 控制器完成制动并返回真实后置状态；但 CARLA 控制循环本身运行在 Python 进程中，不是在 C++ 内直接调用 CARLA C++ 客户端。这一点已在实现和本报告中明确，不表述为同进程 C++ 执行。
3. **执行异常的真实 CARLA 注入未做**：仅用真实 Host/桥接 + 异常 handler 验证关联与失败关闭；真实控制器异常制动由运行器代码路径保证，未做故障注入运行。
4. **Kernel 基线限制**：每请求一个 Runtime、单线程、无并发/取消/重试/幂等；没有 per-caller capability grant 模型；本任务没有扩展这些能力，也不构成生产安全认证。
5. **模型方向稳定性**：6 次默认/变体运行均未通过 w6/w8 的路线一致性判断；这是模型感知问题，不是本次 Kernel 集成代码问题。下一步最小任务是单独处理该决策点（例如更明确的感知/提示实验或使用另一条已验证短路线），且不得绕过路线仲裁与安全门。

## 11. 证据路径

- 主运行：`docs/evidence/carla-02/`
  - `result.json`（逐轮观察、决策、仲裁、Kernel、执行、目标判定、清理）
  - `kernel_bridge_transactions.jsonl`（原始桥事务）
  - `round_01_frame_000082.png`、`round_02_frame_000175.png`、`round_03_frame_000283.png`
  - `run.log`、`full_pytest.log`
- 重复/变体运行：`docs/evidence/carla-02-run2/` … `carla-02-run6/`
- 授权失败：`docs/evidence/carla-02-safety-auth-fail/`
- 意图拒绝：`docs/evidence/carla-02-safety-intent-reject/`
- 01B 回归：`docs/evidence/carla-02-regression-01b-nominal/`、`...-obstacle/`
- 构建产物（仓库外）：`/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`

## 12. 验收对照

| 条件 | 状态 | 证据 |
|---|---|---|
| Kernel Runtime Host 参与真实 CARLA 运动 | **PASS** | 两轮 `host_kind=kernel`、`execution_status=completed`；桥事务 authorized/started/finished |
| `parking.move` 走注册与授权路径 | **PASS** | `RegisterCapability` + `IssueRuntimeExecutionAuthority` → `Port.Submit/Observe` → `Runtime::Run` |
| 车辆位移由 CARLA 后置状态证明 | **PASS** | 2.858 m / 4.119 m，均由 post-pre 状态计算 |
| Kernel 结果与运动/前后状态关联 | **PASS** | 相同 request_id/intent_id/target；Host 与桥 `moved_m`、pre/post 一致 |
| 多轮闭环使用新图像和真实状态 | **PASS** | 3 帧不同 SHA；round2 pre == round1 post |
| 最终目标到达使用现有目标判定 | **PARTIAL** | 判定已真实执行并返回 `not_reached`（6.501 m）；未到达 |
| 授权失败安全关闭 | **PASS** | 真实链路 0 位移、未授权、未启动 handler、车辆停止 |
| 意图拒绝安全关闭 | **PASS** | 真实链路 B9 拒绝、0 位移、无 Kernel 调用 |
| 路线/安全门拒绝不执行 | **PASS** | 主运行第 3 轮、run2/4/5/6 同类拒绝均无运动 |
| 执行异常安全关闭 | **PASS（受控测试）** | 真实 Host/桥 handler 异常；未做真实 CARLA 控制器故障注入 |
| NAV-12A/B/C、01B、01D、01E 回归 | **PASS** | 1052 passed；01B 真实 nominal/obstacle PASS |
| 车辆停止与资源清理 | **PASS** | speed 0；leftover 0；destroy_errors []；settings restored；端口关闭 |
| 不提交/不推送 | **PASS** | HEAD 未变，无 commit/push |
