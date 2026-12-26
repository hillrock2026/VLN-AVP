# M1-VLN-CARLA-CAP-08B-01 结果报告

## 1. 结论

**最终判定：PARTIAL。**

CAP-08B-01 的**集成验收项全部满足**：真实 Taichu 经 Agent-Kernel 的
`ak::planner::Planner -> TaichuPlanningEngine -> loopback planner bridge` 实际执行了
3 次规划；其中 2 次决策分别改变了路线（`fork -> b_mid`、`b_mid -> b_goal`），并产生了
2 次真实 CARLA 移动（26.713 m、3.982 m）；规划与执行共享同一个持久 Kernel Session 和
同一个 Context，修订号与 history 连续；所有失败路径均 fail-closed，未记录到碰撞事件。

但**声明的多路口导航任务未到达目标**：第 3 轮真实 Taichu 输出
`Identified as: 无法确定`，VLN-AVP 的既有身份校验以 `TargetIdentityMismatchError`
拒绝该决策，未进入仲裁与执行，车辆停在距 `c_goal` 34.338 m 处。把该运行写成 PASS
会掩盖真实模型输出不可验证这一事实，因此整体判定为 **PARTIAL**，而不是 PASS。

这不是 Stub/Mock/固定输出运行：模型调用、服务响应 ID、Kernel Planner ID、持久
Session/Context、Kernel 授权执行与 CARLA 前后状态均有证据（见 §11）。

## 2. 验收矩阵

| 验收项 | 要求 | 实际 | 判定 |
|---|---|---|---|
| 真实 Taichu planner 调用 | ≥3 次 | 3 次（`chatcmpl-06f7ac...`、`chatcmpl-5c46...`、`chatcmpl-428a...`，模型 `ZDTaichu5.0-9B`） | PASS |
| 决策影响路线/skill | ≥2 次 | 2 个不同决策节点：`fork`（RIGHT→`b_mid`）、`b_mid`（STRAIGHT→`b_goal`） | PASS |
| 真实移动 | ≥2 次 | 2 段 Kernel/CARLA 执行：26.713 m、3.982 m；合计 30.695 m | PASS |
| 同一持久 Session | 规划与执行共用 | 全部 planner 与 execution 的 `session_id = cap08b-01-s1-1793423516` | PASS |
| Context 连续性 | 读取/写入/修订连续 | revision 0→1→2→3→4→5，history 长度 1→2→3→4→5，逐事件 turn 衔接 | PASS |
| 模型输出只是 Candidate | 不得作为执行许可 | `is_execution_permit=false`；VLN-AVP 解析/身份校验/路由仲裁后才执行 | PASS |
| Kernel 授权路径 | 不得绕过 | `IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> Runtime::Run -> parking.move invoker` | PASS |
| 安全/失败 fail-closed | 不得放行失败 | revision 不匹配、缺少 session、planner bridge 不可达均被拒绝；第 3 轮真实身份不匹配被拒绝且 0 运动 | PASS |
| 全流程到达目标 | 到 `c_goal` 停止 | 未到达；第 3 轮安全拒绝，距目标 34.338 m | **未满足** |
| 碰撞 | 未记录 | collision sensor 未产生事件记录；cleanup 0 个残留 `vln_` actor | PASS |

**整体：PARTIAL**（集成验收通过，导航任务未完成；原因是真实模型身份输出不可验证，
系统按既有规则安全拒绝）。

## 3. 真实执行链

```
scripts/carla_vln_navigate.py --host-planner
  -> HostClient.send(capability_id="planner.plan")
  -> runtime_host/kernel_host.cpp HandlePlannerPlan()
       -> 读取持久 ak::Session + ak::context::Context
       -> ak::planner::Planner::Submit()
       -> TaichuPlanningEngine::Outcome()
            -> loopback NDJSON planner bridge
            -> scripts/taichu_planner_bridge.py
            -> ZDTaichuServerBackend.generate_image_with_metadata()
            -> 127.0.0.1:8100 /v1/chat/completions
       -> CompletePlanningExchange()
       -> PlanningArtifact(payload = bridge response)
       -> 写回 Context（turn/revision/history）
  -> 原始模型文本返回 HostPlannerModelClient
  -> 既有 generate_and_decide -> parse_visual_decision -> verify_visual_decision
  -> 既有 arbitrate_route / 安全预检
  -> HostClient.send(capability_id="parking.move", session_id, expected_context_revision)
  -> IssueRuntimeExecutionAuthority -> Runtime::Run -> CARLA bridge -> 真实车辆控制
```

关键边界：

- `planner.plan` 是 Kernel Planner 边界，不是 Runtime 执行能力；它不会直接调用
  `parking.move`。
- `TaichuPlanningEngine` 只传输规划输入并返回原始模型文本；不解析决策、不选路、
  不控制车辆。
- 模型输出未经 VLN-AVP 校验前不具备任何执行意义；本轮第 3 次输出被
  `TargetIdentityMismatchError` 拒绝，未产生执行请求。

## 4. 代码实现

### 4.1 Agent-Kernel

- `Agent-Kernel/include/agent_kernel/planner/planner.hpp`
  - 新增只读访问器 `Planner::GetPrimarySessionId()`。
- `Agent-Kernel/src/planner/planner.cpp`
  - 在 Planner 单锁边界内返回当前 primary session；Activate 前/终止后为无效值。
- `Agent-Kernel/tests/planner/planner_session_test.cpp`
  - 新增 `PrimarySessionIdAccessorMatchesActivation`，覆盖 Activate 前无效、
    Activate 后等于 fixture primary session、Terminate 后再次无效。

### 4.2 Host

- `runtime_host/taichu_planning_engine.hpp/.cpp`（新增）
  - 实现 `ak::planner::IPlanningEngine`；
  - 通过 `VLN_TAICHU_PLANNER_BRIDGE`、`VLN_TAICHU_PLANNER_TOKEN`、
    `VLN_TAICHU_PLANNER_TIMEOUT_MS` 配置 loopback bridge；
  - 每个请求建立一次 TCP 连接，发送 NDJSON（含 token、planner/session/context、
    image_path、instruction、domain），读取一行响应；
  - 桥接/传输失败不抛出到 Kernel，而是返回带 `status=failed` 的 artifact payload，
    由 Host 拒绝。
- `runtime_host/kernel_host.cpp`
  - 启动时加载并校验 planner bridge 配置；配置非法则退出码 4；未配置时
    `planner.plan` 返回 `planner-unavailable`；
  - 新增 `planner.plan` 控制路径：持久 Session/Context 读取、revision 校验、
    Planner Submit/Complete、artifact 解析、失败映射、Context 写回；
  - Context 新增 `phase`（planning/execution）与有界 `history`（最多 64 条）；
  - 执行路径新增 execution 的 history 条目，原先的车辆/状态字段保持不变；
  - `shutdown` 时先 Terminate Planner，再关闭持久 Session。
- `runtime_host/CMakeLists.txt`
  - 编译 `taichu_planning_engine.cpp`，链接 `agent_kernel_planner`。

### 4.3 Python 侧

- `scripts/taichu_planner_bridge.py`（新增）
  - loopback NDJSON + 常量时间 token 比较；
  - 复用既有 `ZDTaichuServerBackend`（同一 127.0.0.1:8100、同一请求路径）；
  - 返回 `raw_output` 原文、image/instruction/context 摘要、server response 元数据；
  - 不重试、不解析、不修复模型输出；失败返回 `status=failed`。
- `src/vln/vlm/host_planner_client.py`（新增）
  - `ModelClient` 适配器：`generate(image_path, prompt)` 发送 `planner.plan`；
  - 只接受 `status=candidate` 且非空 `raw_output`；失败抛 `HostPlannerError`；
  - 记录 planner/session/context/response 元数据，供证据使用。
- `scripts/carla_vln_navigate.py`
  - 新增 `--host-planner`、`--session-id`；
  - 新建/读取/关闭持久 Session；模型调用走 `HostPlannerModelClient`；
  - 每次 planner 与 execution 请求携带同一 session 和当前 revision；
  - `session.get/close/get-after-close` 写入 `meta.host_session`；
  - 修复 multipoint 场景的排除节点集合：只排除当前图中存在的泊车目标节点；
  - `real_model_rounds` 统计同时识别 Kernel planner 路径转发的 server response。
- `scripts/carla_cap08b01_planner_navigation.py`（新增）
  - 启动 planner bridge、加载 Town10HD_Opt、目标布置、物理预热、运行导航；
  - 执行 session/revision 守卫与 bridge 不可达守卫；
  - 汇总模型调用、路线决策、移动、Context 连续性和安全检查；
  - 证据写入 `docs/evidence/cap-08b-01/`。
- 测试新增：
  - `tests/vln/test_host_planner_client.py`（6）
  - `tests/vln/test_taichu_planner_bridge.py`（10）
  - `tests/integration/test_kernel_host_planner.py`（3）
  - `tests/vln/test_carla_town10_multipoint.py` 新增排除节点回归。

## 5. 真实运行结果

- 运行时间：2026-10-31T05:11:56Z 至 05:15:18Z（CARLA 任务 200.168 s）。
- CARLA：0.10.0，`Carla/Maps/Town10HD_Opt`，同步模式，`fixed_delta_seconds=0.05`。
- 场景复用 04C 已验证的 Town10 multipoint 拓扑：`fork` 分支决策（红车所在支路）
  与 `j2` 第二路口（蓝车目标方向），对应 junction 719 / 多路口分叉工况。
- 路线：`fork -> b_mid -> b_goal -> j2 -> c_goal`，规划长度 69.849 m。
- 起点：`(-107.243, 44.646, 0.008)`，yaw `-89.357°`。
- Host：`m1-cap08b01-build/kernel_host`，SHA-256
  `96c09acf0c2f7f31b38cc109ee6c6660afc13ee86aa8f61386d6f130fd14fd10`。
- Planner bridge：`127.0.0.1:34965`，模型端点
  `http://127.0.0.1:8100/v1/chat/completions`，`max_new_tokens=4096`、
  `temperature=0.0`、`enable_thinking=true`；token 未记录。
- 持久 Session：`cap08b-01-s1-1793423516`。

### 5.1 3 次真实规划

| 轮次 | Planner request/artifact | 模型响应 ID | 延迟 | 原始输出字符数 | 决策 | 仲裁结果 |
|---|---|---|---|---|---|---|
| 1 | `1` / `1` | `chatcmpl-06f7ac7dca9d4d32a5117959` | 66.872 s | 200 | red car, RIGHT | `fork -> b_mid` |
| 2 | `2` / `2` | `chatcmpl-5c4633f45e44431ab2894ac2` | 53.165 s | 191 | blue car, STRAIGHT | `b_mid -> b_goal` |
| 3 | `3` / `3` | `chatcmpl-428a7fb62a3645f5871a8bc0` | 70.949 s | 187 | `Identified as: 无法确定` | 未仲裁（身份校验拒绝） |

第 1 轮原始输出：

```
Target: red car
Identified as: red car
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: The red car is visible as a red SUV crossing the intersection on the right side of the image.
```

第 3 轮原始输出：

```
Target: blue car
Identified as: 无法确定
Visible: 是
Relative position: AHEAD
Next direction: STRAIGHT
Evidence: The blue car is visible driving away in the distance in the center of the road.
```

第 3 轮被 `verify_visual_decision` 以
`TargetIdentityMismatchError: the model reports reading '无法确定', which is not the requested target 'blue car'`
拒绝；未生成 AgentIntent，未进入路由仲裁，未提交 `parking.move`。

说明：导航脚本原始 `result.json` 的 `summary.real_model_rounds` 是本进程 HTTP
recorder 的计数；Kernel planner 路径的 HTTP 请求发生在 bridge 进程，因此该字段为
0。真实调用数以 `planner_bridge_stderr.log`、`result.json.planner_calls[]` 的
`server_response_id` 和 Host stderr 的 3 条 `planner.plan ... status=candidate` 为准。
运行后已修正导航脚本的该统计，使其识别 Kernel planner 路径，但未改写本次原始证据。

### 5.2 真实移动

| 轮次 | 请求 | 目标节点 | 移动距离 | Kernel execution_status | Context revision |
|---|---|---|---|---|---|
| 1 | `carla-02-r01-req-10799101` | `b_mid` | 26.712590 m | completed | 2 |
| 2 | `carla-02-r02-req-10799408` | `b_goal` | 3.982133 m | completed | 4 |

`session.get` 在关闭前返回 `workflow_count=2`、`task_count=2`；对应
`workflow_id=2001/task_id=1001` 与 `workflow_id=2002/task_id=1002`，两个
Workflow 均为 `COMPLETED`。总移动 30.695 m；最终位置
`(-86.162, 24.219)`，yaw `1.312°`，速度 0.000 m/s；最终距 `c_goal` 34.338 m，
航向误差 1.083°。

### 5.3 Host stderr 证据

```
kernel-host: carla execution bridge configured at 127.0.0.1:35041
kernel-host: Taichu planner bridge configured at 127.0.0.1:34965
kernel-host: persistent session created session_id=cap08b-01-s1-1793423516
kernel-host: planner.plan request_id=cap08b-plan-r1-carla-01e-r1-f10799099-001 planner_request_id=1 status=candidate context_revision=1
kernel-host: parking.move: carla bridge completed request_id=carla-02-r01-req-10799101 moved_m=26.712590
kernel-host: planner.plan request_id=cap08b-plan-r2-carla-01e-r2-f10799406-001 planner_request_id=2 status=candidate context_revision=3
kernel-host: parking.move: carla bridge completed request_id=carla-02-r02-req-10799408 moved_m=3.982133
kernel-host: planner.plan request_id=cap08b-plan-r3-carla-01e-r3-f10799508-001 planner_request_id=3 status=candidate context_revision=5
kernel-host: persistent session closed session_id=cap08b-01-s1-1793423516
```

## 6. Context 连续性

5 个 Context 事件（3 次 planning + 2 次 execution）的逐事件审计：

| 事件 | kind | revision | before.turn | after.turn | history 长度 | session |
|---|---|---|---|---|---|---|
| r1 planning | planning | 1 | 0 | 1 | 1 | `cap08b-01-s1-1793423516` |
| r1 execution | execution | 2 | 1 | 2 | 2 | 同上 |
| r2 planning | planning | 3 | 2 | 3 | 3 | 同上 |
| r2 execution | execution | 4 | 3 | 4 | 4 | 同上 |
| r3 planning | planning | 5 | 4 | 5 | 5 | 同上 |

- 每次事件 `revision` 严格 +1；
- 每次事件 `before.turn == 上一事件 after.turn`；
- 每次事件 `history` 严格追加 1 条；
- 规划与执行共享同一个 `session_id`；
- `session.get` 最终返回 revision 5、turn 5；
- `session.close` 返回 `DESTROYED`，关闭后 `session.get` 返回
  `session-closed`。

## 7. 安全与失败路径

### 7.1 真实运行中的安全拒绝

- 第 3 轮模型 `Identified as: 无法确定` 与请求目标 `blue car` 不一致；
  `verify_visual_decision` 返回 `TargetIdentityMismatchError`，任务停止，
  0 次新增执行、0 移动，collision sensor 未产生事件记录。
- 2 次真实执行均通过既有安全预检和 Kernel 授权；执行后速度为 0.000 m/s，
  未发生碰撞。
- cleanup：`destroy_errors=[]`、`leftover_vln_actors=0`；CARLA 恢复异步模式。

### 7.2 Host 守卫（真实 Host，非 mock）

`session_guard.json`（`ok=true`）：

- `planner.plan` 带错误 `expected_context_revision=999`：
  `context-revision-mismatch`，`context_updated=false`，revision 保持 0；
- 缺少 `session_id`：`planner-unavailable`；
- 之后 `session.get` 仍为 revision 0，`session.close` 为 `DESTROYED`。

`bridge_failure_guard.json`（`ok=true`）：

- Host 配置的 planner bridge 指向关闭端口；
- `planner.plan` 被接受并完成 planning exchange，但 observation=failure、
  `error.code=planner-failed`（`cannot connect to 127.0.0.1:55535`）；
- Context 写入失败状态，revision 1，`status=failed`；没有执行请求。

关于 `PlanningResultStatus=success` 的语义说明：`TaichuPlanningEngine` 用
`PlanningOutcome::kSuccess` 表示“规划交换产生了 artifact”，并不表示“模型给出了可用
决策”。bridge/模型失败被编码在 artifact payload 的 `status=failed` 中；Host 读取该
payload 后返回 `observation_status=failure`、`error.code=planner-failed`，并且
`is_execution_permit=false`。该失败 artifact 不会进入 VLN-AVP 的候选决策链，也不会
产生 `parking.move`。Kernel 冻结的 Planner 失败消息是静态字符串，无法携带动态
传输错误，因此这里选择保留 artifact 以保存诊断细节。

## 8. 测试与回归

### 8.1 Python 单元测试

命令：`python -m pytest tests/vln -q`

- 1461 passed，6 skipped，2 failed。
- 2 个失败均为既有 `images/` 目录图片数量断言（期望 4，实际 12）：
  - `tests/vln/test_image_input.py::test_existing_repository_image_summary`
  - `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`
- 与本任务无关；未修改图片资产。

### 8.2 Host 集成测试

命令：
`VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap08b01-build/kernel_host python -m pytest tests/integration/test_kernel_host_planner.py tests/integration/test_carla_kernel_persistent_session.py -q`

- 8 passed（planner 3 + persistent session 5）。
- 覆盖：planner.plan 真实 Host/Planner 路径、planner/session/context 连续性、
  revision mismatch、session 关闭后拒绝、bridge token 拒绝、bridge 不可达、
  planner 与 parking.move 共享 revision。

既有 `tests/integration/test_carla_kernel_execution.py`：1 failed，8 passed。
失败为已知的过期断言：测试期望输出 `vehicle.records`，而 CARLA bridge 按契约只
转发摘要、不转发逐 tick `records`；该失败在 CAP-08A-01 中已记录，本任务未改动该
契约。

### 8.3 Kernel C++ 测试

构建：`m1-cap08b01-kernel-tests`（Release、GTest 1.11.0、Ninja）。

- `ctest -R "Planner|planner"`：5/5 passed（PlannerTest、PlannerBoundaryCheck、
  AgentPlannerTest、PlannerIntegrationTest、AgentPlannerBoundaryCheck）。
- 全量 `ctest`：36/36 passed（需
  `LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu`）。
  - 不加该路径时，`ToolTest`、`AgentToolTest`、`FirstWorkingAgentTest` 因
    Anaconda 自带 `libstdc++.so.6` 缺少 `GLIBCXX_3.4.30` 而无法启动；这是运行
    环境动态库优先级问题，不是代码失败。

## 9. 运行中发现并修复的问题

这些问题在真实运行前置阶段暴露；均在任何真实车辆运动之前修复，失败尝试证据保留，
未删除或覆盖。

1. **multipoint 默认 `--mid-obstacle-edge` 不适用**
   - 现象：`unknown --mid-obstacle-edge node 'bypass_r1'`，参数校验阶段退出，未进入
     CARLA。
   - 修复：runner 显式传入 multipoint 图真实边 `fork,b_mid`，并保持
     `--mid-obstacle-round 0`（不注入障碍）。
   - 证据：`docs/evidence/cap-08b-01-attempt1-arg-validation/`。

2. **地图重载后首次同步射线读到陈旧物理帧**
   - 现象：`fork` 的 floor 射线返回 1.0，期望 0.0，waypoint 校验拒绝。
   - 修复：runner 在目标布置前启用同步模式并 tick 5 次，再恢复异步；导航脚本
     自己重新启用同步模式。
   - 证据：`docs/evidence/cap-08b-01-attempt3-stale-floor/`。

3. **multipoint 排除了仅属于泊车场的 `park_slot` 节点**
   - 现象：`excluded node 'park_slot' is not in the graph`，在第 1 次真实模型
     决策后、执行前失败。
   - 修复：导航脚本只把当前图中存在的泊车目标节点传给仲裁。
   - 回归：`tests/vln/test_carla_town10_multipoint.py::
     test_parking_goals_are_filtered_to_the_scenario_graph`。
   - 证据：`docs/evidence/cap-08b-01-attempt4-real-model-arbitration-bug/`。

最终运行（`docs/evidence/cap-08b-01/`）使用上述修复后的代码与 Host。

## 10. 限制与已知风险

- Host 单线程：一次 `planner.plan` 会阻塞 stdin 读取，最长到 planner bridge
  超时；没有并发、取消、超时中断或 exactly-once 语义。
- Planner bridge 每连接一次请求，无重试；模型服务只作为既有客户端使用，未修改
  权重、服务默认参数、temperature、enable_thinking，也未重启服务。
- 持久 Session/Context 仅存在于当前 Host 进程内；Host 重启后不保留。
- Context history 最多 64 条，raw output 预览最多 2048 字节；完整 raw output 在
  Planner artifact 与 round 证据中，不在 Context 中无限增长。
- 一个 Host 进程只有一个全局 Planner 与 primary session id `1`；不是多租户设计。
- Host 读取持久 Context 并随 planner 请求转发给 bridge（证据中记录
  `context_sha256`、revision、turn），但 bridge 不把 Context 拼入模型 prompt；
  模型 prompt 仍由既有导航脚本构建（包含既有 STM 历史）。Context 的作用是
  Kernel 侧状态连续性与证据，不是新增的 prompt 注入通道。
- 模型输出不是执行许可；第 3 轮真实身份不匹配被安全拒绝，说明该边界实际生效。
- 本次真实运行未到达目标，整体 PARTIAL；不能据此宣称完整自主导航成功。
- 运行时间受后台 GPU 负载影响（GPU0/GPU1 均有非本任务负载），不作为性能基准。
- 该证据是单次实验，不构成生产安全认证。

## 11. 证据索引

最终运行：

- `docs/evidence/cap-08b-01/result.json`：runner 汇总、planner calls、decisions、
  movements、Context events、checks。
- `docs/evidence/cap-08b-01/host.json`：Host 路径/SHA/CMake 配置。
- `docs/evidence/cap-08b-01/planner_bridge.json`：bridge 端点、就绪信息、命令、
  token 未记录。
- `docs/evidence/cap-08b-01/planner_bridge_stderr.log`：3 次真实模型调用延迟与
  字符数。
- `docs/evidence/cap-08b-01/session_guard.json`：revision/session 守卫。
- `docs/evidence/cap-08b-01/bridge_failure_guard.json`：bridge 不可达 fail-closed。
- `docs/evidence/cap-08b-01/world_warmup.json`、`map_setup.json`、
  `targets_setup.log`：CARLA 世界准备。
- `docs/evidence/cap-08b-01/navigation/result.json`：导航每轮 observation、真实
  图像、prompt、决策、仲裁、Kernel 响应、Context before/after、STM。
- `docs/evidence/cap-08b-01/navigation/round_*.png`：本轮真实相机帧。
- `docs/evidence/cap-08b-01/navigation/kernel_bridge_transactions.jsonl`：两次
  Kernel 请求的 bridge 事务（若存在）。

保留的失败尝试（未覆盖、未删除）：

- `docs/evidence/cap-08b-01-attempt1-arg-validation/`
- `docs/evidence/cap-08b-01-attempt2-stopped-before-model/`
- `docs/evidence/cap-08b-01-attempt3-stale-floor/`
- `docs/evidence/cap-08b-01-attempt4-real-model-arbitration-bug/`

## 12. 复现入口

前置条件：CARLA 0.10.0 在 2000 端口运行；Taichu 服务已在
`127.0.0.1:8100` 运行；**不重启或不改配置模型服务**。

构建 Host：

```bash
mkdir -p /home/gaosong/workspace/Agentic_Program/m1-cap08b01-build
cd /home/gaosong/workspace/Agentic_Program/m1-cap08b01-build
cmake -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DAGENT_KERNEL_SOURCE_DIR=/home/gaosong/workspace/Agentic_Program/VLN-AVP/Agent-Kernel \
  -DNLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include \
  /home/gaosong/workspace/Agentic_Program/VLN-AVP/runtime_host
ninja
```

运行（会加载 Town10HD_Opt、布置目标、启动 planner bridge、执行一次真实导航）：

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08b01_planner_navigation.py
```

runner 默认：

- 3 次计划调用所需的最少轮次为 6（实际由模型与仲裁决定）；
- 目标 `red car,blue car,blue car,blue car`；
- 起点 `fork`，目标 `c_goal`；
- 不自动重试；真实车辆运行每次需要单独授权。

## 13. Git 状态

- 当前分支：`cap-07b-06-final-parking`
- HEAD：`8bf61b1f0aaf851294b542ce72a2114c967de623`（本任务未 commit、未 push）
- 未执行 `git reset`、`git clean`、`git stash`、commit 或 push。
- 独立 sibling clone
  `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` 仍为
  `dcd1341d768cacd50af640fb47ab627dbf3e1f5e`，本任务未修改该 clone。
- 本任务新增/修改的关键文件见 §4；其余 `git status` 条目为仓库既有未提交工作。
