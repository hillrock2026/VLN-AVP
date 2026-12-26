# M1-VLN-AVP-CAP-11A-POST-03-01 — Approach 执行链调查

**状态**：只读调查完成。未修改源代码、依赖、配置；未运行 CARLA；未重启模型服务；未触碰 `Agent-Kernel/` 工作树。本文是唯一新增文件。

**问题**：当前 Approach 阶段为什么需要两次昂贵的 Taichu 模型调用？第二次调用是否必要？在不削弱 observation / authorization / execution safety 的前提下，最小的有效改动是什么？

**标签约定**：
- **CONFIRMED**：直接来自本次读取的源码、JSONL、JSON 证据或命令输出。
- **INFERRED**：由已记录事实推导，但没有独立测量或反事实运行。
- **UNKNOWN**：现有证据不足，不能下结论。

---

## 0. 工作区状态（调查前快照）

| 项 | 值 |
|---|---|
| branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 0 files |
| unstaged | 24 files |
| untracked | 19172 files（`docs/` 19050、`tests/` 41、`scripts/` 28、`src/` 11、`Agent-Kernel/` 4 等） |

**CONFIRMED**：本次调查只执行了 `git status` / `git diff` / `git ls-files` 等只读命令；未执行 reset、clean、stash、commit、push；未修改 `Agent-Kernel/`。

**证据来源的重要区别**：

- Baseline `run_01` 来自 CAP-11A 的 **9cd14ce 运行时 shim**（`/tmp/vln-avp-cap11a-head/...`，见 `docs/evidence/vln-avp-cap-11a/baseline/campaign_summary.json`）；当前工作区包含未提交修改。
- CAP-10B-02 `session_s4` 来自当前 CAP-10B-02 工作区代码，HEAD 同为 9cd14ce。
- 本文源码行号取自**当前工作区**。`git diff` 显示 `scripts/carla_vln_navigate.py` 相对 HEAD 只增加了 trace span（`vision.capture` / `frame_convert` / `png_write` / `sha256`），Approach 决策逻辑未变；`host_planner_client.py`、`server_client.py` 等的未提交差异主要是证据字段与 timing 增强。

---

## 1. Approach 实际调用图

### 1.1 入口与契约

**CONFIRMED**：Approach 的实际入口是 `scripts/carla_cap08c02_live_parking.py:_run_approach`（L928-989），由 `main` 在 `current_stage="APPROACH"` 时调用（L1957-1979）。它把任务转交给 `scripts/carla_vln_navigate.py:main/run`，并带上 `--target-approach-only`（L948）。

没有独立的 `ApproachSkill` 类。`vln.navigation.approach` 只是 trace span 的 skill 标签（`carla_cap08c02_live_parking.py:1968`），在 `Agent-Kernel/` 中 grep 不到该 skill 定义。**CONFIRMED**。

输入契约（`_run_approach` 组装）：

| 输入 | 值 / 来源 |
|---|---|
| scenario | `carpark_parking` |
| start node / previous / yaw | 场景配置（S1: w6 / w5 / -75°；S4: w7 / w6 / -83°） |
| goal node | `park_entry` |
| target | `B1`（区域标识） |
| binding artifact | `target_binding/binding.json`（`bay03/park_slot`） |
| instruction | `请将车辆停入左侧靠近出口的空闲车位。本次只需安全接近目标车位，不要进入车位泊车。` |
| host planner | 启用（`--host-planner`），Kernel `planner.plan` |
| session | 复用 live parking 的 Kernel Session |
| segment budget | `--segment-nodes` 默认 **2**（`carla_vln_navigate.py:6496-6504`） |
| model budget | `--max-new-tokens 4096`、`--timeout 240`、thinking on |
| recovery | `--recover-after-safety-stop --max-recovery-attempts 1` |

输出契约（`approach/result.json` + `src/vln/parking/autonomous.py:447-494`）：

- `status="PASS"`、`task_status="goal_reached"`、`target_approach_verdict.ok=true`
- `meta.target_binding.status="bound"`、`meta.target_approach.enabled=true`
- `final_state` 的 `x/y/z/yaw/speed`
- `target_approach_verdict` 把最终停车点与 bound bay 的 `park_entry` 对齐，并要求最后一次 Kernel 执行 `execution_status="completed"`、`collision_count=0`（`src/vln/carla/target_approach.py:102-162`）。

只有上述条件全部满足，live driver 才把它转成 `ApproachState` 并进入 `TARGET_VERIFICATION`（`carla_cap08c02_live_parking.py:2034-2055`）。

### 1.2 单轮调用链

**CONFIRMED**（当前工作区行号）：

```
carla_cap08c02_live_parking.main
└─ _run_approach                                  carla_cap08c02_live_parking.py:928
   └─ carla_vln_navigate.main -> run               carla_vln_navigate.py:3306
      └─ for round_index in 1..rounds              carla_vln_navigate.py:3873
         ├─ round_fov = round_fovs[min(r-1,...)]   carla_vln_navigate.py:3917
         ├─ _capture_round_observation             carla_vln_navigate.py:937
         │  └─ spawn sensor.camera.rgb, wait fresh frame, write RGB PNG, sha256
         ├─ _route_facts_for_prompt                carla_vln_navigate.py:1172
         │  └─ route_candidates                    route_arbitration.py:511
         │     └─ _build_candidates                route_arbitration.py:419
         ├─ _prompt_for                            carla_vln_navigate.py:1132
         │  └─ build_nav_prompt(TARGET_DIRECTION)  vln/vlm/nav_prompt.py
         ├─ HostPlannerModelClient.generate        vlm/host_planner_client.py:132
         │  └─ HostClient.send(planner.plan)       client/host_client.py:162
         │     └─ Kernel Planner -> TaichuPlanningEngine::Outcome
         │        runtime_host/taichu_planning_engine.cpp:294
         │        └─ planner bridge process_request
         │           scripts/taichu_planner_bridge.py:115
         │           ├─ select_context             vlm/context_prompt.py:716
         │           ├─ compose_prompt             vlm/context_prompt.py:864
         │           └─ ZDTaichuServerBackend.generate_image_with_metadata
         │              vlm/server_client.py:458
         ├─ generate_and_decide                    carla/observation.py:334
         │  ├─ model.generate                      carla/observation.py:359
         │  ├─ parse_visual_decision               nav/visual_decision.py:183
         │  ├─ verify_visual_decision              nav/visual_decision.py:271
         │  └─ to_agent_intent                     nav/adapter.py:122
         ├─ arbitrate_route                        route_arbitration.py:709
         │  └─ execution_route                     route_arbitration.py:251
         ├─ _execute_segment_via_kernel            carla_vln_navigate.py:2919
         │  ├─ parking_continuation_target_index   carla/parking_control.py:132
         │  ├─ safety_check                        scripts/carla_parking_nav.py:373
         │  ├─ CarlaExecutionBridge.register_permit carla/kernel_bridge.py:232
         │  └─ HostClient.send(parking.move)
         │     └─ Kernel parking.move invoker -> bridge handler
         │        └─ _drive_segment                carla_vln_navigate.py:2466
         │           └─ pure_pursuit_command       carla/route_control.py:337
         ├─ expected_node_id = execution.target_node_id  carla_vln_navigate.py:4920
         └─ evaluate_goal; if ok and segment_success: break  carla_vln_navigate.py:4968
```

关键事实：

- **CONFIRMED**：每轮只做一次模型调用（正常路径）。`_execute_segment_via_kernel` 不调用模型。
- **CONFIRMED**：`generate_and_decide` 只把 `observation.model_observation()`（图像路径）和 `observation.prompt` 交给模型；模型返回的 `direction` 之后才进入 arbitration。
- **CONFIRMED**：`arbitrate_route` 用模型 `direction` 在**已经算好的候选边**中选一条；执行路径来自 `execution_route` + `parking_continuation_target_index`，不是模型生成的坐标。
- **CONFIRMED**：`_execute_segment_via_kernel`（L3065-3068）重新构造 `AgentIntent(target=target_node_id 的 x/y/heading)`；模型经 `to_agent_intent` 得到的坐标只用于 `_intent_error` 一致性校验（`route_arbitration.py:799`），**不进入控制**。
- **CONFIRMED**：`parking_continuation_target_index` 的执行目标是 `min(segment_nodes, len(route)-1)`（`parking_control.py:155`）；默认 `segment_nodes=2`，因此从 w6 出发的 3 条边路线只能先执行到 w8。
- **CONFIRMED**：`carla_vln_navigate.py` 的 `_drive_segment`（L2466-2766）每 tick 执行 `safety_check`（raycast + ground probe）和 Pure Pursuit；`_execute_segment_via_kernel` 在提交 Kernel 前还做一次 `safety_check` 预检（L2978-2992）。
- **CONFIRMED**：Kernel 的 `parking.move` 路径是 `IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> Runtime::Run -> registered parking.move invoker`；`CarlaExecutionBridge` 只接受登记过的一次性 permit（`kernel_bridge.py:232-265, 303-419`）。

### 1.3 模型调用链（Kernel planner 是 pass-through）

**CONFIRMED**：`HostPlannerModelClient.generate` 发送一个 `planner.plan` 请求，payload 只有 `image_path`、`instruction`、`domain`（`host_planner_client.py:144-162`）。它不解析决策、不建路线、不产生执行许可（模块 docstring 也明确写了这一点）。

**CONFIRMED**：Kernel 侧 `TaichuPlanningEngine` 是 planner 边界，不是路径规划器：它把 `image_path/instruction/context/context_revision/domain` 转发给 loopback bridge，并把 bridge 的原始响应作为 `PlanningOutcome` 返回（`runtime_host/taichu_planning_engine.cpp:195-217, 294-321`；`runtime_host/taichu_planning_engine.hpp:3-9`）。`ak::planner::Planner` 负责 session/artifact/context 记账；`runtime_host/kernel_host.cpp:1360-1731` 只检查 `raw_output` 非空并标记 `status="candidate"`，不解析内容。

**CONFIRMED**：bridge 的 `process_request` 做三件事：校验 token/请求、`select_context` + `compose_prompt`、调用 `ZDTaichuServerBackend.generate_image_with_metadata`。它明确“one request line -> one response line; no retry, no batching, no caching”，返回原始 `raw_output`（`taichu_planner_bridge.py:115-319`）。

**CONFIRMED**：最终 prompt = `compose_prompt(instruction, selection)` = 调用方 prompt + Kernel Context 渲染块（`context_prompt.py:864-871`）。调用方 prompt 由 `_prompt_for` 构造：用户指令 + 当前 CARLA 位姿 + 第 2 轮起的 STM JSON + `build_nav_prompt(TARGET_DIRECTION)`（含路线事实块）。

### 1.4 系统指令

**CONFIRMED**：**没有 `system` message**。`build_image_messages` 只构造一条 `role="user"` 的消息，content 为 `[image_url, text]`（`server_client.py:188-212`）；`_build_payload` 只发 `messages`、`stream=false`、`max_tokens`、`temperature`、`enable_thinking`、可选 `stop`（`server_client.py:162-185`）。因此所谓“系统指令”实际是用户消息文本里的“硬性规则 / 上下文使用规则 / 字段语义”段落，不是独立 role。

---

## 2. 两次历史模型调用

### 2.1 选择的两组真实证据

| 组 | 证据路径 | Approach 轮数 | 结果 |
|---|---|---:|---|
| Baseline `run_01`（S1/w6） | `docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/result.json` | **2** | PASS，7.420 m，最终 0.553 m / 4.978° |
| CAP-10B-02 `session_s4`（S4/w7） | `docs/evidence/vln-avp-cap-10b-02/session_s4/approach/result.json` | **1** | PASS，5.488 m，最终 0.571 m / 2.443° |

第二组是“同一场景族、更短路线、一次调用即可”的对照；它不是本文的“第二次调用”，但能证明调用次数由路线长度/segment 预算决定，而不是固定两次。

### 2.2 逐调用事实表

| 项 | run_01 R1 | run_01 R2 | S4 R1 |
|---|---|---|---|
| start pose | x=-5.100, y=-9.901, yaw=-75.000° | x=-4.188, y=-13.499, yaw=-76.848° | x=-4.199, y=-11.702, yaw=-83.005° |
| 图像文件 | `approach/round_01_frame_20815074.png` | `approach/round_02_frame_20815173.png` | `approach/round_01_frame_25375849.png` |
| image sha256 | `7cb297f5…d118d4db` | `8cc36f3d…d918d8c` | `3eccc230…d4a71c` |
| image bytes | 1,735,982 | 1,727,670 | 1,706,542 |
| frame_id / sim_frame / delta | 20815074 / 20815076 / 2 | 20815173 / 20815175 / 2 | 25375849 / 25375851 / 2 |
| camera | actor 1547, fov 100, offset (-4,0,2), pitch -5, yaw 0 | actor 1548, fov 70, offset (-4,0,2), pitch -5, yaw 0 | actor 2089, fov 100, offset (-4,0,2), pitch -5, yaw 0 |
| prompt chars（最终） | 3,257 | 5,839 | 3,250 |
| prompt tokens | 2,437 | 3,255 | 2,427 |
| completion tokens | 1,057 | 446 | 1,491 |
| total tokens | 3,494 | 3,701 | 3,918 |
| HTTP/client wall (model.http) | 54,490.583 ms | 23,635.848 ms | 78,499.157 ms |
| bridge latency | 54,490.85 ms | 23,636.171 ms | 78,499.647 ms |
| server response id | `chatcmpl-f809c6f79d0449d3b2f7d58f` | `chatcmpl-f331dcfaf1764538a5bacdca` | `chatcmpl-b6feab23916a42f08c56adc5` |
| response model / finish | `ZDTaichu5.0-9B` / `stop` | 同左 / `stop` | 同左 / `stop` |
| thinking chars (reasoning_content) | 3,716 | 1,480 | 5,371 |
| final answer chars | 214 | 215 | 116 |
| 结论块 | Target B1 / Identified B1 / Visible 是 / position RIGHT / **direction LEFT** | Target B1 / Identified B1 / Visible 是 / position RIGHT / **direction RIGHT** | Target B1 / Identified B1 / Visible 是 / position RIGHT / **direction STRAIGHT** |
| 选中边 | `w6->w7` | `w8->park_entry` | `w7->w8` |
| 执行目标 | `w8`（index 2） | `park_entry`（index 1） | `park_entry`（index 2） |
| 执行路线 | `[w6,w7,w8,park_entry]` | `[w8,park_entry]` | `[w7,w8,park_entry]` |
| 执行结果 | 3.7118 m，success | 3.7081 m，success | 5.4882 m，success |
| 下游消费者 | parse→verify→intent→arbitration→Kernel | 同左 | 同左 |

**模型配置（CONFIRMED，三调用相同）**：
- endpoint `http://127.0.0.1:8100/v1/chat/completions`
- `max_new_tokens=4096`、`temperature=0.0`、`enable_thinking=true`、`stop=null`、`stream=false`、`timeout=240 s`
- 响应模型 `ZDTaichu5.0-9B`
- Kernel planner bridge timeout `VLN_TAICHU_PLANNER_TIMEOUT_MS=300000`（`carla_cap08b01_planner_navigation.py:333-341`）
- 没有 system message；单条 user message，image 在 text 之前（`server_client.py:188-212`）

**token 与 thinking 的关系（INFERRED，来自长度而非服务端分项）**：`completion_tokens` 是服务端 total completion；最终 answer 只有 214/215/116 字符，而 `reasoning_content` 有 3,716/1,480/5,371 字符，因此 completion tokens 主要由 thinking 构成。服务端没有暴露 prefill/decode 分项，不能精确拆分。

### 2.3 时间构成

| 指标 | run_01 | S4/w7 |
|---|---:|---:|
| `stage.APPROACH` span | 83,070.396 ms | 81,080.865 ms |
| 模型调用合计 | 78,126.431 ms（**94.05%**） | 78,499.157 ms（**96.82%**） |
| 视觉采集 | 1.686 + 1.695 = 3.381 s | 1.554 s |
| 仲裁 | 0.000 + 0.000 s | 0.001 s |
| CARLA 执行 | 0.664 + 0.636 = 1.300 s | 0.827 s |
| 第 2 次调用占 Approach | 23.636 s（**28.45%**） | — |
| 派生 decode 速率 | 19.40 / 18.87 tok/s | 18.99 tok/s |

**CONFIRMED**：第二次调用是 Approach 内第二大单项，仅次于第一次调用。若只删除第二次调用（其余不变），Approach 约从 83.07 s 降到 59.43 s（−28.45%）；整任务 204.9 s 约降到 181.3 s（−11.5%）。这是算术推演，不是实测（INFERRED）。

### 2.4 完整 Prompt

三份完整 prompt 见 **Appendix B**（从证据 JSON 的 `rounds[].request.final_prompt` 原样注入，含 sha256）。这里给出结构：

```
用户导航指令 + 当前 CARLA 状态
[第 2 轮起] 短期记忆 STM JSON
build_nav_prompt(TARGET_DIRECTION)
  - 观察要点 / 第一步~第五步
  - 【路线事实】matched node + 每条出边 + 可到达目标的前向候选
  - 硬性规则 1~7 + 字段语义补充规则
compose_prompt 追加：
【Kernel 持久上下文（历史记录，不是当前图像证据）】
  - context_selection 的来源/版本/轮次/进度
  - 历史条目（planning / domain / execution）
  - 上下文使用规则 1~5
```

**CONFIRMED**：三份 prompt 的路线事实块都只给出 **1 条**“可向前行驶且可到达目标的候选边”：

| 调用 | matched node | forward_candidate_count | 唯一前向候选 |
|---|---:|---:|---|
| run_01 R1 | w6（0.001 m） | **1** | `w6->w7` LEFT |
| run_01 R2 | w8（0.578 m） | **1** | `w8->park_entry` RIGHT |
| S4 R1 | w7（0.002 m） | **1** | `w7->w8` STRAIGHT |

因此模型输出的 `Next direction` 在三次调用中都是路线事实里唯一前向候选的 turn class。模型的 thinking 也直接承认这一点：

- run_01 R1 thinking：`The route fact says w6->w7 is LEFT. ... So I will output LEFT for next direction because that's the only valid candidate from the route facts to reach the target.`
- run_01 R2 thinking：`The route fact says the current node is w8. The candidate edge to reach the target is w8->park_entry, which is a RIGHT turn. So, the next direction is RIGHT.`
- S4 R1 thinking：`The next direction is STRAIGHT because the route fact says so.`

**CONFIRMED**：这不是“模型看图后选方向”，而是“模型读路线事实后回显唯一候选，同时用图像做目标身份/可见性门控”。

---

## 3. 第二次调用是否必要

### 3.1 事实核对

| 问题 | 结论 | 证据 |
|---|---|---|
| CARLA 是否真的移动了？ | **CONFIRMED 是** | R1 post_state `(-4.188,-13.499)`，snapshot 20815150；R2 observation pose 相同、frame 20815173；`kernel_bridge_transactions.jsonl` 记录 moved_m=3.7118。 |
| 第二次调用是否收到 fresh observation？ | **CONFIRMED 是** | 新相机 actor 1548，新 frame 20815173，新 sha `8cc36f3d…`，FOV 从 100° 改为 70°；不是复用 R1 图像。 |
| 观测是否包含变化的车辆位姿？ | **CONFIRMED 是** | x/y 从 `(-5.100,-9.901)` 到 `(-4.188,-13.499)`，yaw 从 -75.000° 到 -76.848°；R2 prompt 的“当前车辆状态”与路线事实都随之改变（matched node w6→w8）。 |
| 观测是否包含变化的环境信息？ | **UNKNOWN / 无事件证据** | 两次运行 `obstacles=[]`、`recoveries=None`，没有动态障碍注入记录；场景 actor 集合未记录到变化。图像不同主要是 viewpoint + FOV 变化。没有逐像素/语义差分证据证明环境发生了变化。 |
| 第二次调用是否做了 materially different decision？ | **CONFIRMED 输出不同，但信息未变** | `Next direction` LEFT→RIGHT；但 `Target/Identified as/Visible/Relative position` 完全相同，`Evidence` 字符串逐字相同（`The identifier "B1" is visible on the blue sign attached to the concrete pillar on the right side of the driving lane.`）。方向变化由 matched node 从 w6 变为 w8 的路线事实决定。 |
| 输出是否改变后续轨迹？ | **PARTIAL** | R2 arbitration 选中 `w8->park_entry` 并执行；但 R1 的 arbitration/execution `route_node_ids` 已经是 `[w6,w7,w8,park_entry]`，R1 执行目标只是 w8。也就是说，**剩余路线在 R1 已经选定**；R2 只是授权继续执行同一条路线，没有改变路线几何。 |
| 是否防止了潜在导航/安全失败？ | **UNKNOWN / 无证据** | 本 run 没有障碍、没有碰撞、没有安全停止；`checks` 中 `collision_events=[]`。第二次调用唯一可能的安全作用是“若 B1 不再可见则拒绝”，但模型报告 B1 仍可见且证据字符串与 R1 相同。没有反事实运行证明它阻止了失败。 |

### 3.2 结论

**CONFIRMED**：

1. 在 S1/w6 这个场景里，第二次调用对**运动决策**是冗余的：R1 已经选定了完整路线 `w6→w7→w8→park_entry`，R2 的唯一前向候选、唯一可行边、唯一可执行路线都与 R1 的剩余路线一致；R2 的 `Next direction` 只是把路线事实回显为 RIGHT。
2. 第二次调用是当前“每个 segment 边界重新观测并重新确认”的**视觉门控**（不是 Kernel 执行授权；Kernel 授权由 `parking.move` permit 独立完成）；它确实提供了运动后的新帧，但该帧没有产生新的方向信息。
3. 调用次数不是固定“Approach 必须两次”，而是由 `segment_nodes=2` 与路线边数的关系决定：w6 出发有 3 条边 → 第一次执行到 w8 → 第二轮；w7 出发只有 2 条边 → 一次执行到 park_entry（S4）。**S4 是“一次调用足够”的直接证据。**

**INFERRED**：

- 如果删除第二次调用并让第一段直接执行到 `park_entry`，在本场景中不会改变路线、不会绕过 Kernel 授权、不会绕过逐 tick `safety_check`；`TARGET_VERIFICATION` 仍会在最终位姿用两个新视角重新观测 `bay03`（`carla_cap08c02_live_parking.py:2041-2055`，baseline trace 显示两次 verification 调用 21.71 s + 25.78 s）。因此“阶段级 observation”不会消失，消失的是“Approach 内部的第二次模型再确认”。
- 预计节省：约 23.64 s / 446 completion tokens / 3,255 prompt tokens每次 S1 Approach；Approach 时间约 −28.45%，整任务约 −11.5%。这不是实测。

**UNKNOWN**：

- 如果 B1 在 w8 真的变得不可见，第二次调用是否会拒绝、以及拒绝是否必要；没有反事实。
- 第二次调用是否在某些未记录的环境变化（例如远处动态 actor）下提供了有价值的信息；没有环境事件日志。
- 去掉第二次调用后，`TARGET_VERIFICATION` 的两视角是否在所有场景都能覆盖同样的身份/占用风险；需要真实验证。

### 3.3 证明“必要/不必要”还缺什么

1. **反事实 run**：固定其余代码/场景，只把 `segment_nodes` 提到覆盖剩余路线（或加 single-successor gate），真实跑一次，比较 `final_state`、`target_approach_verdict`、`collision_events`、`TARGET_VERIFICATION` 结果。
2. **逐帧 B1 可见性 ground truth**：对 w8 新帧做人工/几何标注，确认第二次调用的视觉输入是否包含“R1 没有的”目标信息。
3. **环境事件日志**：每轮记录动态 actor 集合/障碍注入/世界 tick 事件，区分“视角变化”与“环境变化”。
4. **服务端分项 timing**：TTFT / prefill / decode；当前服务只给 usage，`ttft_status="unavailable_non_streaming"`，无法精确归因 prompt vs decode。
5. **Kernel artifact 消费审计**：运行期证明 `planning_artifact` 没有被其他消费者读取；源码显示只做 preview/context，但没有运行期 trace 证明。
6. **baseline 代码快照**：`run_01` 是 9cd14ce shim，当前工作区有 24 个未提交修改；若要做严格 A/B，需要固定同一代码快照。

---

## 4. 模型输出字段消费映射

原始回答是 6 行结论块（`parse_visual_decision`，`visual_decision.py:183-219`）：

| 模型字段 | Parser | Consumer | 实际效果 | 分类 |
|---|---|---|---|---|
| `Target` | `target_field` | `verify_visual_decision` 的 echo 一致性检查（`visual_decision.py:318-322`） | 与请求身份不一致 → `TargetIdentityMismatchError` → 不执行；一致则不参与运动 | **门控；日志** |
| `Identified as` | `identified_as` | `identity_matches(expected_identity)`（L310-314） | 不匹配 → `INTENT_REJECTED`；匹配 → `NavigationDirective.identified_as` → STM/证据 | **门控；日志** |
| `Visible` | `visible` | 必须是 `是`（L301-308） | 否/异常 → `TargetNotVisibleError` → 不执行 | **门控** |
| `Relative position` | `position` | 只做词表检查（L334-339）；写入 directive/STM | **不参与 arbitration，不参与控制**；只在 redecision history/日志中使用 | **日志；对运动无影响** |
| `Next direction` | `direction` | 词表检查（L340-345）→ `NavigationDirective.direction` → `to_agent_intent` → `arbitrate_route` 选边 → `execution_route` → Kernel `parking.move` | **唯一直接影响运动的字段**，但只是“在已算好的候选边中选一条”的 selector | **直接影响运动（间接）** |
| `Evidence` | `evidence` | `evidence_is_insufficient`（L328-332） | 纯“无法确定” → `EvidenceInsufficientError` → 不执行；其他自由文本不参与控制 | **门控；日志** |
| `reasoning_content`（thinking） | 不解析 | 只写入 `server_response` 证据 | **无任何决策/控制消费者** | **仅日志** |
| `usage` / `finish_reason` / `response_model` / `server_response_id` | 不解析 | 证据/计时 | 无控制作用 | **仅日志** |
| `to_agent_intent` 的 `target.x/y/heading` | `AgentIntent` | `arbitrate_route._intent_error` 一致性检查（`route_arbitration.py:799`） | 只验证 heading delta 与 pose 一致；执行时由 `_execute_segment_via_kernel` 用 `target_node_id` 重新构造 | **校验；坐标被丢弃** |

**CONFIRMED 的重复信息**：

- `Target` 与请求的 `expected_identity`（B1）重复；`Target` 不被当作视觉证据（源码注释明确说明）。
- `Relative position` 与路线事实在本场景都给出 RIGHT；但 arbitration 只消费 `direction`。
- `Evidence` 在 R1/R2 逐字相同；没有带来新的视觉证据。
- 第 2 轮 prompt 同时包含 **STM JSON**（`last_decision` / `last_execution` / `rounds`）和 **Kernel Context history**（turn=4 planning、turn=5 execution），两者重复上一轮决策与执行。
- 第 2 轮 prompt 还把完整 `build_nav_prompt` 模板（约 2.2k 字符）重复了一遍；模板本身不随轮次变化。

**CONFIRMED 可确定性计算的信息**：

- 当 `forward_candidate_count=1` 时，`Next direction` = 唯一候选的 `turn_class`，可由 `route_candidates` 直接算出；三份 prompt 都满足该条件。
- `Target` echo、`to_agent_intent` 的 heading、执行目标 `target_node_id`、route points、Pure Pursuit 控制量均可由地图 + 真实位姿确定性计算。
- `Visible` / `Identified as` / `Relative position` 需要视觉；不能由路线事实替代。

---

## 5. 现有 Native Planner 能力

**CONFIRMED**：Approach 的“规划”是拓扑图 A* + 候选仲裁 + 预计算边路径 + Pure Pursuit；Kernel 的 `planner.plan` 只是模型 pass-through，不做路径/轨迹规划。

| 能力 | 现有实现 | 实际调用者 | 输入 → 输出 | Approach 是否使用 | 确定性 | 真实 CARLA 证据 |
|---|---|---|---|---|---|---|
| 全局路线规划 | `RouteGraph.astar` (`waypoints.py:275-356`)、`resolve_route` (`route_selection.py:87-191`) | `carla_vln_navigate.run` 启动 (`:3324`)、redecision (`route_redecision.py:625`)、`route_candidates` (`:511`) | graph + start/goal + excluded → node path / points / length | **是**（启动 + 每轮 root route） | **是**（A*，按 node id 确定性 tie-break） | baseline run_01 `[w6,w7,w8,park_entry]`；S4 `[w7,w8,park_entry]` |
| 局部路线/候选仲裁 | `_build_candidates` (`route_arbitration.py:419-508`)、`route_candidates` (`:511-624`)、`arbitrate_route` (`:709-937`) | prompt builder (`carla_vln_navigate.py:1184`)、主循环 (`:4335`)、redecision | pose + graph + goal + model direction → 候选边（turn class / bearing / reachable / route）→ selected edge | **是** | **是**（给定 direction；direction 来自模型） | route_facts 三次 `forward_candidate_count=1`；arbitration `status=selected` |
| 路径几何 | `RouteGraph.edge_path/points` (`waypoints.py:230,358`)、`cumulative_lengths` / `project_to_path` / `point_at_s` (`route_control.py:94,126,108`)、`turn_metrics` (`parking_geometry.py:175`)、`path_curvature_at_s` (`:233`) | 执行、停车几何、Entry/Alignment/Refinement | points + pose → s / cross-track / curvature / turn metrics | **部分**：route points + projection 是；`turn_metrics` 不直接 | **是** | Approach 执行 records 的 progress/cross-track；Entry/Alignment 的 geometry evidence |
| 车辆运动学 | `pure_pursuit_command` (`route_control.py:337-426`)、`turn_metrics`（wheelbase/max steer/可行转向） | `_drive_segment` (`:2672`)、`_drive_parking_segment`、`nav01b.pure_pursuit` | pose + speed + path + s → throttle/steer/brake + info | **Pure Pursuit 是**；kinematic feasibility 不直接 | **是** | 10 次 Kernel 授权执行；Approach 2 次执行 records |
| 轨迹生成 | Approach **没有**独立轨迹生成器；沿预计算图点逐 tick Pure Pursuit。停车弧 `build_forward_right_arc` (`parking_control.py:236`)、`parking_track_command` (`:370`) 用于 Entry/Refinement | `_drive_parking_segment`、Entry/Alignment | arc / route → 控制 | **否**（Approach goal 是 `park_entry`，不是 `park_slot`） | **是**（若使用） | Entry/Refinement 的真实执行 evidence；Approach 不使用 |
| 路径平滑 | `RouteGraph` 的预计算 `edge_paths`；停车图用圆角/弧采样构建（`underground_carpark_parking.py`，`underground_carpark_parking_graph` L428） | Approach 执行、Entry/Alignment | node sequence → 平滑点序列 | **是**（作为预计算边路径） | **是** | `route_points` 在 execution 中记录 |
| 转向约束 | `pure_pursuit_command` 将 steer 归一化并 clamp 到 ±0.9（`route_control.py:400`）；`turn_metrics` 比较 required steer 与 max steer（`parking_geometry.py:220-229`）；Entry route 有 `required_steer_exceeds_limit` | Approach 控制 clamp；Entry/route feasibility | pose + path → steer / feasible | **clamp 是**；feasibility 检查不直接 | **是** | Approach 控制 records；Entry 的 `required_steer_exceeds_limit` 证据（CAP-10B-02 S4） |
| 可行性检查 | `arbitrate_route`（reachable/ambiguous/pose_uncertain）、`_locate_node`（`route_arbitration.py:354`）、`parking_continuation_target_index`、`evaluate_path` (`parking_geometry.py:508`)、`turn_metrics`、`entry_route` | Approach 的 arbitration/localization 是；`evaluate_path`/`turn_metrics` 主要给 Entry/dock | pose/graph/direction → selected/refused；path → feasible/clearance | **部分** | **是** | arbitration 记录；Entry/geometry evidence |
| 碰撞检查 | `safety_check`（raycast + ground probe，`carla_parking_nav.py:373-600`）、`forward_safety_verdict` (`route_control.py:256`)、`_blocked_candidate_edges` 的 `path_clearance` (`carla_vln_navigate.py:353-413`) | `_execute_segment_via_kernel` 预检 (`:2978`)、`_drive_segment` 每 tick (`:2630`)、recovery | path + pose + sensor world → blocked/min_hit/ground | **是**（预检 + 每 tick） | **是**（物理 raycast/几何） | `initial_safety.blocked=false`、零 collision；baseline/S4 |
| 间隙检查 | `path_clearance` / `footprint_clearance` / `footprint_polygon_clearance` (`parking_geometry.py:311/378/458`)、`segment_to_segment_distance` (`:438`) | Entry/Alignment/Refinement；`_blocked_candidate_edges` 用于 recovery | path + footprint + obstacles → min_clearance / worst pose | **正常 Approach 不用**；仅 recovery 的 blocked-edge 检查 | **是** | CAP-04/05/06 recovery evidence；非本次两次调用路径 |
| 重规划 | `run_route_redecision` (`route_redecision.py:436`)、`evaluate_recovery_trigger` (`route_recovery.py:103`)、`_attempt_visual_recovery` (`carla_vln_navigate.py:1278`) | 仅无兼容路线/视觉失败/受阻停止时 | 失败 arbitration + 同帧/新帧 → 至多一次新模型调用/恢复策略 | **正常路径不用**；baseline `redecision_attempted=0`, `recovery_attempts=0` | redecision 模型驱动；recovery policy 确定性 | CAP-04/05/06 报告；本次 run 无 |
| LTM / 离线规划 | `vln.planning_ltm.selector.plan`、`vln.nav.planner_bridge.plan_with_navigation_constraint`、`vln.nav.offline_e2e` | 离线 E2E/测试 | 候选 + 硬约束 + 成本/LTM → 选择 | **否**（CARLA live Approach 不用） | **是** | 离线测试/文档；非 CARLA Approach |
| Kernel Planner | `ak::planner::Planner` + `TaichuPlanningEngine` (`runtime_host/taichu_planning_engine.cpp:294-321`) | `HostPlannerModelClient` | image + instruction + context → raw model output / artifact | **是**（仅模型通道） | **否**（模型驱动） | 三次真实调用 |

**CONFIRMED**：Approach 不缺少“能从模型输出生成轨迹”的实现；它本来就**不使用**模型坐标生成轨迹。模型只选候选边，轨迹由地图和 Pure Pursuit 决定。

---

## 6. 已确认瓶颈

1. **模型调用主导 Approach 墙钟**（CONFIRMED）：run_01 78.13/83.07 s = 94.05%；S4 78.50/81.08 s = 96.82%。
2. **第二次调用是 segment 预算的产物，不是事件触发**（CONFIRMED）：`segment_nodes=2`，w6→park_entry 有 3 条边，第一次执行目标被 `parking_continuation_target_index` 截到 w8（index 2）；第二轮在 w8 发生。S4 的 w7 路线只有 2 条边，因此一次调用直接到 park_entry。
3. **第二次调用的方向字段完全由路线事实决定**（CONFIRMED）：R2 `forward_candidate_count=1`；thinking 明确写 “route fact says ... w8->park_entry ... RIGHT”；R1 的 `route_node_ids` 已经包含 `park_entry`。
4. **completion tokens / decode 是调用时长的主变量**（CONFIRMED 数据 + INFERRED 归因）：19.0–19.4 tok/s；R1 1,057 tokens → 54.49 s；R2 446 tokens → 23.64 s；R2 少 611 completion tokens，调用短 30.85 s。prompt 增加 818 tokens 但调用反而更短。
5. **Prompt 是次要因素**（INFERRED，与 CAP-11A 的 35 次调用拟合一致）：R2 prompt 3,255 tokens 高于 R1 2,437，但 R2 只用了 23.64 s；主要差异是 completion。
6. **视觉采集 / 执行 / 仲裁很小**（CONFIRMED）：run_01 采集 3.38 s、执行 1.30 s、仲裁 <1 ms；Kernel/Context/Memory 合计 <0.3 s（CAP-11A 全任务统计）。
7. **Approach 没有 native trajectory planner 被模型绕过**（CONFIRMED）：模型不生成轨迹，只选边；现有 A* / Pure Pursuit / safety check 已经是执行路径。

---

## 7. 缺失证据

- **M1**：没有“删除第二次调用”的反事实真实运行（本次禁止 CARLA 执行）。
- **M2**：服务端不暴露 TTFT / prefill / decode（`ttft_status="unavailable_non_streaming"`，`model_internal_timing_status="unavailable_server_does_not_expose"`）；19 tok/s 是派生值。
- **M3**：没有逐帧 B1 可见性 ground truth；无法证明 R2 新帧是否包含 R1 没有的目标信息。
- **M4**：没有环境事件日志（动态 actor 集合/tick 事件）；`obstacles=[]` 只能说明没有注入障碍，不能证明环境完全未变。
- **M5**：没有把 `forward_candidate_count` / `deterministic_direction_match` 写进每轮 summary 的显式字段；目前只能从 `observation.route_facts` 读取。
- **M6**：没有 Kernel planning artifact 的运行期消费审计；源码显示只做 preview/context，但没有 trace 证明没有其他读者。
- **M7**：没有“第二次调用阻止了某个失败”的反事实或故障注入证据。
- **M8**：`run_01` 是 9cd14ce shim；当前工作区有 24 个未提交修改。严格 A/B 需要固定同一代码快照。

---

## 8. 优化机会（按优先级）

### O1（推荐，最高优先级）— Decision-point-aware single-successor continuation

**改动位置**：`carla_vln_navigate.py` 主循环 / `parking_continuation_target_index`（`parking_control.py:132-161`）的调用方；**不要替换**现有 A*、arbitration、safety check 或 Kernel 授权。

**思路**：在每轮执行前，用与 prompt 相同的 `route_candidates` 判断当前 matched node 的“前向且可到达目标、未 blocked”的候选数。若恰好 1 条，且该候选就是当前已选路线上的下一条边，则把本段执行目标扩展到“下一个真正的决策点”（候选数 ≥2）或 `park_entry`，而不是固定停在 `segment_nodes=2` 的节点。

伪代码（仅说明，不在本次实施）：

```python
candidates = route_candidates(GRAPH, pose, goal_node_id, ...)
forward = [c for c in candidates.candidates
           if c.turn_class in {"LEFT","RIGHT","STRAIGHT"}
           and c.reachable and not c.blocked]
if len(forward) == 1 and forward[0].to_node_id == selected_route[1]:
    effective_segment_nodes = len(selected_route) - 1   # continue to goal
else:
    effective_segment_nodes = args.segment_nodes
```

**为什么这是最小有效改动**（CONFIRMED 依据）：

- run_01 R1 的 `arbitration.route_node_ids` 已经是 `[w6,w7,w8,park_entry]`；R2 没有增加路线信息。
- `forward_candidate_count=1` 在 R1/R2/S4 都成立；唯一候选的 turn class 就是模型输出。
- S4 证明同一段路线可以在一次调用/一次执行中走完（w7→park_entry，5.488 m）。
- `TARGET_VERIFICATION` 在 Approach 之后仍用两个新视角观测 `bay03`（baseline trace 两次调用 21.71 s + 25.78 s），阶段级 observation 不消失。
- Kernel 仍对每个执行片段做 `IssueRuntimeExecutionAuthority` + permit；`safety_check` 仍每 tick 执行；没有降低 authorization/execution safety。

**预期收益**（INFERRED，基于 run_01 算术）：每次 S1 Approach 节省约 23.64 s、446 completion tokens、3,255 prompt tokens；Approach −28.45%，整任务 −11.5%。

**保留/风险**：

- 保留：初始模型观测、目标身份/可见性门控、Kernel 授权、逐 tick safety、最终 `TARGET_VERIFICATION`。
- 削弱：Approach 内部“每个 segment 边界都做一次模型再确认”，以及 w8 处的一次中间 `_locate_node` 定位校验（`route_arbitration.py:354-416`）。如果验收要求“运动后必须有一次模型观测”，则应把 `TARGET_VERIFICATION` 明确视为该观测，或保留一次**低成本**的确认调用（见 O2）；同时需要确认 `SegmentMonitor` 的 off-route / arrival 检查足以覆盖中间定位风险。
- 需要真实 A/B：同一场景、同一代码快照，比较 `final_state` / `target_approach_verdict` / `collision_events` / `TARGET_VERIFICATION`。

### O2（独立杠杆）— Approach 调用的输出预算 / thinking A/B

**依据**：completion tokens 主导（1,057 / 446 / 1,491），而最终 answer 只有 214 / 215 / 116 字符；thinking 3,716 / 1,480 / 5,371 字符。CAP-11A run_05 曾因 4096-token thinking 耗尽预算返回空答案（208 s），所以不能盲目降预算。

**建议**：只对 Approach 决策调用（不是 Binding/Verification）做 A/B：`enable_thinking=false` 或更小的 `max_new_tokens` + answer-only prompt；至少 3 次重复，检查 parse/verify 成功率、`Next direction` 与路线事实一致性、空输出率。若通过，可能比 O1 节省更多（因为它也削减第一次调用的 1,057 tokens）。

**风险**：降低 thinking 可能降低视觉身份/可见性判断；必须用真实场景验证，不能只看延迟。

### O3（低风险、低收益）— Prompt 去重与压缩

**依据**：R2 prompt 5,839 字符 / 3,255 tokens；其中 STM JSON 与 Kernel Context history 重复 `last_decision` / `last_execution`；`build_nav_prompt` 模板每轮重复。R2 比 R1 多 818 prompt tokens，但 prompt 对总时长影响次要。

**建议**：二选一保留（STM 或 Kernel history），删除重复的上一轮决策/执行摘要；把不变模板做成短引用/稳定前缀（若未来支持 prefix caching 再受益）。预计延迟收益小，但降低上下文增长和 token 成本。

### O4（使能项）— 显式记录“决策冗余”证据

**依据**：目前只能从 `observation.route_facts.forward_candidate_count` 和 thinking 推断冗余；没有每轮结构化字段。

**建议**：在 `round_result` 增加：`matched_node_id`、`forward_candidate_count`、`expected_direction`（唯一候选 turn class）、`model_direction`、`deterministic_match`、`segment_boundary_reason`（`segment_nodes` / `single_successor` / `goal`）。这不直接省时，但使 O1 的门控可审计、可回归测试，并能在未来 run 中直接验证“第二次调用是否可能改变决策”。

### O5（可选实验，不作为最终策略）— 用 `--segment-nodes 3` 做一次只读探针

**依据**：`parking_continuation_target_index` 对 w6 路线在 `requested_nodes=3` 时返回 `park_entry`（index 3）；理论上可一次执行 8.07 m。**但**这是全局 CLI 参数，可能在其他多分支场景跳过必要的模型决策点；只适合作为 O1 前的低成本可行性探针，不应作为最终实现。

---

## Appendix A — 证据索引

| 内容 | 路径 |
|---|---|
| baseline run_01 Approach 结果 | `docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/result.json` |
| baseline run_01 轨迹 | `docs/evidence/vln-avp-cap-11a/baseline/run_01/trace.jsonl` |
| baseline run_01 模型调用摘要 | `docs/evidence/vln-avp-cap-11a/baseline/run_01/model_calls.jsonl` |
| baseline run_01 Kernel 事务 | `docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/kernel_bridge_transactions.jsonl` |
| baseline 环境/来源 | `docs/evidence/vln-avp-cap-11a/baseline/environment.json`、`campaign_summary.json` |
| S4/w7 Approach 结果 | `docs/evidence/vln-avp-cap-10b-02/session_s4/approach/result.json` |
| S4/w7 轨迹 | `docs/evidence/vln-avp-cap-10b-02/session_s4/trace.jsonl` |
| S4/w7 Kernel 事务 | `docs/evidence/vln-avp-cap-10b-02/session_s4/approach/kernel_bridge_transactions.jsonl` |
| CAP-11A 时间线汇总 | `docs/M1-VLN-AVP-CAP-11A-TRAJECTORY.md` |

---

## Appendix B — 完整 Prompt（原样注入）

### B.1 Baseline run_01 — Round 1

- evidence: `docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/result.json` → `rounds[0]`
- final prompt chars: **3257**
- final_prompt_sha256: `e7076f180b2c3651937b286fd99c194086765896d5f839661024828eafadaaf5`
- payload_prompt_sha256: `e7076f180b2c3651937b286fd99c194086765896d5f839661024828eafadaaf5`
- prompt tokens: **2437**；completion tokens: **1057**
- image: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/round_01_frame_20815074.png`
- image sha256: `7cb297f571bd0e6977fe930e295008987f2216fa74da2caf3f6f1483d118d4db`；matches frame: `True`
- model config: `{"backend": "zdt-taichu-server", "endpoint": "http://127.0.0.1:8100/v1/chat/completions", "max_new_tokens": 4096, "temperature": 0.0, "enable_thinking": true, "model_name": null}`
- finish_reason: `stop`；response_model: `ZDTaichu5.0-9B`

<details>
<summary>Complete <code>final_prompt</code> (3257 chars)</summary>

```text
用户导航指令：请将车辆停入左侧靠近出口的空闲车位。本次只需安全接近目标车位，不要进入车位泊车。
当前车辆状态（来自 CARLA 本轮仿真）：x=-5.100 m，y=-9.901 m，yaw=-75.000°（-1.308999 rad），速度=0.000 m/s。

请仔细观察这张停车场图像，只依据画面中真实可见的内容作答。
观察要点：立柱上的区域标识（字母或数字）、地面上可见的车位编号、出口(EXIT/出口)标识、地面方向箭头、障碍物（护栏、挡车器、闸门）、通道结构与可通行区域。
第一步 观察：说明画面中真实可见的内容（立柱区域标识、地面车位编号、出口标识、地面箭头、障碍物、通道结构）。
第二步 查找目标：本次要找的区域标识是 B1。画面中是否真的出现了「B1」这个标识？如果出现，请说明它在画面中的大致位置和你能看到的视觉证据。
若画面中出现多个 B1 标识，请以距离车辆最近、最清晰的一个为准，并据此判断相对方位。

补充上下文（路线事实，不是视觉观察）：
【路线事实】以下由地图和当前真实位姿计算，不是从图像中看到的视觉证据，也不能单独证明 B1 位于哪个方向。
当前位姿匹配路点：w6（距该路点 0.001 m）。
从 w6 出发的边：
- w6->w7：左转（LEFT），相对车头 +11.6°，可到达目标，属于向前候选。 该边之后到目标的参考节点：w7→w8→park_entry。
- w6->bypass_r1：直行（STRAIGHT），相对车头 -4.5°，不可到达目标，不构成向前候选。
- w6->w5：后方（不属前进方向），相对车头 -154.4°，不可到达目标，不构成向前候选。
可向前行驶且可到达目标的候选边：w6->w7（左转（LEFT））。
这些事实只说明几何上哪些边可行；目标是否可见、位于画面哪一侧，仍须由图像证据判断。
注意：以上路线事实由地图和当前真实位姿计算，只说明几何可行边，不是从图像中看到的证据，也不能单独证明目标位于哪个方向。
第三步 判断相对方位（仅当 B1 确实可见时）：以当前视角看，B1 位于画面的左侧、右侧还是前方？
第四步 给出下一步离散导航方向：从 LEFT、RIGHT、STRAIGHT 三个方向中选择一个；如果 B1 不可见或无法确定，这里写 无法确定。
第五步 输出结论块：逐行写出下面六个字段，每行采用「字段名: 值」的形式，不要输出其他内容：
Target: 目标区域标识（照抄第二步给出的标识本身）
Identified as: 你从画面像素中实际辨认出的标识文字（原样照抄画面里出现的字符）；无法辨认或目标不可见时写 无法确定
Visible: 是 或 否
Relative position: LEFT 或 RIGHT 或 AHEAD 或 无法确定
Next direction: LEFT 或 RIGHT 或 STRAIGHT 或 无法确定
Evidence: 支持你判断的可见证据（一句话）；不得只重复目标名称或指令；证据不足、无法辨认或无法确定时写 无法确定

补充规则（字段语义）：Relative position 只描述目标在画面中的位置；Next direction 描述当前决策点下一段实际执行的路线动作。二者允许不同：例如目标在画面前方（AHEAD），但当前唯一可到达目标的候选边是右转（RIGHT），应写 Relative position: AHEAD、Next direction: RIGHT。请根据图像判断目标位置，并根据当前决策点可行驶且可到达目标的方向选择动作；若无法确定当前路口的可行驶动作，Next direction 写「无法确定」。
硬性规则：
1. 不得推测画面中看不到的信息，不得凭猜测补出区域标识。
2. 不得声称看到了 B1，除非画面中确实出现了这个标识；不得因为本指令提到它就假定它存在。
3. 如果 B1 在画面中不可见，Visible 必须写「否」，Relative position 和 Next direction 必须写「无法确定」，不要编造位置。
4. 不得把本指令中的整句文字当作答案抄回。
5. 不要输出任何坐标数值，不要输出 x、y、heading，不要输出 JSON。
6. Identified as 必须来自画面像素，不得直接照抄 Target 行给出的目标名称，不得因为本指令提到目标就照填。
7. Target 只回显本次要找的目标，不代表画面中已经看到它；Evidence 必须描述画面中实际可见的依据。如果证据不足或无法确定，Evidence 必须写「无法确定」，Relative position 和 Next direction 也必须写「无法确定」。
补充规则：Relative position 必须来自图像中目标的可视位置；Next direction 必须来自图像证据和路线事实，并且只能是路线事实中可到达目标的候选方向。Relative position 与 Next direction 可以不同（目标在画面前方、下一步右转是合法的）。如果画面中出现多个同名目标标识，请选择与当前可到达目标分支一致的标识作为关联证据；如果无法确定目标关联或没有可到达候选，请把三个字段写为「无法确定」。不要为了匹配路线而编造视觉证据，也不要选择路线事实中不可到达目标的方向。

【Kernel 持久上下文（历史记录，不是当前图像证据）】
上下文来源：kernel.session.context.history（session=cap11a-01-s1-r01, revision=3, turn=3, phase=domain, status=running）
当前任务：目标 B1（区域标识）；路线目标节点 park_entry；当前轮次 1。
任务进度：已完成执行 0 次，累计位移 0.0 m；最近执行目标节点 None。
历史条目（旧 → 新；planning 为未验证模型候选，execution 为真实执行反馈）：
- turn=1 kind=planning/模型候选 status=planned verified=否（未经验证的模型候选，不得升级为已确认事实） revision=1
  模型输出预览='Task: AUTONOMOUS_VALET_PARKING Constraints: 将车辆停入左侧靠近出口的空闲车位 Decision: START_TASK Evidence: 车辆处于静止状态，前方左侧可见停车场区域及潜在的空闲车位，具备开始执行泊车任务的条件。'
- turn=2 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=2
  current_stage=TARGET_BINDING；completed_stages=['GOAL_UNDERSTANDING']
- turn=3 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=3
  current_stage=APPROACH；completed_stages=['GOAL_UNDERSTANDING', 'TARGET_BINDING']；目标=bay03
【上下文使用规则】
1. 当前图像和用户指令中的当前车辆状态优先于以上历史。
2. planning 条目只是未经验证的模型候选，不得当作已确认事实或当前可见证据。
3. execution 条目是真实执行反馈，但不证明目标当前可见、身份仍然成立。
4. 当前图像与历史冲突时以当前图像为准，并如实输出本轮结论块。
5. 以上历史不得替代本轮的目标身份、可见性和证据验证。
```

</details>


### B.2 Baseline run_01 — Round 2

- evidence: `docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/result.json` → `rounds[1]`
- final prompt chars: **5839**
- final_prompt_sha256: `3df49073beae1d9e603c0a52c521349606d6124c3c4db5bc4bec94792b3ba534`
- payload_prompt_sha256: `3df49073beae1d9e603c0a52c521349606d6124c3c4db5bc4bec94792b3ba534`
- prompt tokens: **3255**；completion tokens: **446**
- image: `/home/gaosong/workspace/Agentic_Program/VLN-AVP/docs/evidence/vln-avp-cap-11a/baseline/run_01/approach/round_02_frame_20815173.png`
- image sha256: `8cc36f3dda3e657bcf9a27552fa3bf405e6cc0c14dab49c20f53fd07ed918d8c`；matches frame: `True`
- model config: `{"backend": "zdt-taichu-server", "endpoint": "http://127.0.0.1:8100/v1/chat/completions", "max_new_tokens": 4096, "temperature": 0.0, "enable_thinking": true, "model_name": null}`
- finish_reason: `stop`；response_model: `ZDTaichu5.0-9B`

<details>
<summary>Complete <code>final_prompt</code> (5839 chars)</summary>

```text
用户导航指令：请将车辆停入左侧靠近出口的空闲车位。本次只需安全接近目标车位，不要进入车位泊车。
当前车辆状态（来自 CARLA 本轮仿真）：x=-4.188 m，y=-13.499 m，yaw=-76.848°（-1.341256 rad），速度=0.000 m/s。
短期记忆（前序轮次摘要，仅用于保持任务连续性；不是当前图像证据，也不能证明已经到达）：
{"task_id":"M1-VLN-AVP-CAP-08C-02-cap08c02-approach-carpark_parking-20261101T042959Z","source":"history","note":"History only; not current image evidence. physical_arrival is unknown; a software success is not a physical arrival.","physical_arrival":"unknown","round":2,"stop_reason":null,"target_binding":{"status":"bound","bay_id":"bay03","slot_node_id":"park_slot","instruction":"请将车辆停入左侧靠近出口的空闲车位","round":0,"selected_label":"B","reason":"unique visible vacant candidate on the requested side","executable":true},"facts":{"target_binding_status":"bound","target_binding_bay":"bay03","target_binding_instruction":"请将车辆停入左侧靠近出口的空闲车位","task_target":"B1","target_identity":"B1","last_decision":"{\"direction\":\"LEFT\",\"evidence\":\"The identifier \\\"B1\\\" is visible on the blue sign attached to the concrete pillar on the right side of the driving lane.\",\"position\":\"RIGHT\",\"visible\":\"是\"}","navigation_direction":"LEFT","subgoal":"LEFT toward B1","last_action":"parking.move intent_id=carla-01e-r1-f20815074","last_action_outcome":"software-succeeded","last_execution":"{\"executed\":true,\"kernel_execution_status\":\"completed\",\"moved_m\":3.7117850153261847,\"post_state\":{\"speed\":0.0,\"x\":-4.188,\"y\":-13.499,\"yaw\":-76.848},\"route_node_ids\":[\"w6\",\"w7\",\"w8\",\"park_entry\"],\"segment_success\":true,\"selected_edge\":[\"w6\",\"w7\"],\"stop_reason\":\"success\",\"target_node_id\":\"w8\"}","last_post_state":"{\"speed\":0.0,\"x\":-4.188,\"y\":-13.499,\"yaw\":-76.848}"},"rounds":[{"round":1,"intent_id":"carla-01e-r1-f20815074","action":"parking.move","target":{"x":-5.1,"y":-9.901},"request_id":null,"outcome":"software-succeeded","error":null,"stop_reason":null,"visual":{"target":"B1","identified_as":"B1","visible":"是","position":"RIGHT","direction":"LEFT","evidence":"The identifier \"B1\" is visible on the blue sign attached to the concrete pillar on the right side of the driving lane."},"verified":{"direction":"LEFT","position":"RIGHT","identified_as":"B1"}}],"unresolved":[],"truncated":false}

请仔细观察这张停车场图像，只依据画面中真实可见的内容作答。
观察要点：立柱上的区域标识（字母或数字）、地面上可见的车位编号、出口(EXIT/出口)标识、地面方向箭头、障碍物（护栏、挡车器、闸门）、通道结构与可通行区域。
第一步 观察：说明画面中真实可见的内容（立柱区域标识、地面车位编号、出口标识、地面箭头、障碍物、通道结构）。
第二步 查找目标：本次要找的区域标识是 B1。画面中是否真的出现了「B1」这个标识？如果出现，请说明它在画面中的大致位置和你能看到的视觉证据。
若画面中出现多个 B1 标识，请以距离车辆最近、最清晰的一个为准，并据此判断相对方位。

补充上下文（路线事实，不是视觉观察）：
【路线事实】以下由地图和当前真实位姿计算，不是从图像中看到的视觉证据，也不能单独证明 B1 位于哪个方向。
当前位姿匹配路点：w8（距该路点 0.578 m）。
从 w8 出发的边：
- w8->park_entry：右转（RIGHT），相对车头 -14.7°，可到达目标，属于向前候选。 该边之后到目标的参考节点：park_entry。
- w8->w7：后方（不属前进方向），相对车头 +174.3°，不可到达目标，不构成向前候选。
可向前行驶且可到达目标的候选边：w8->park_entry（右转（RIGHT））。
这些事实只说明几何上哪些边可行；目标是否可见、位于画面哪一侧，仍须由图像证据判断。
注意：以上路线事实由地图和当前真实位姿计算，只说明几何可行边，不是从图像中看到的证据，也不能单独证明目标位于哪个方向。
第三步 判断相对方位（仅当 B1 确实可见时）：以当前视角看，B1 位于画面的左侧、右侧还是前方？
第四步 给出下一步离散导航方向：从 LEFT、RIGHT、STRAIGHT 三个方向中选择一个；如果 B1 不可见或无法确定，这里写 无法确定。
第五步 输出结论块：逐行写出下面六个字段，每行采用「字段名: 值」的形式，不要输出其他内容：
Target: 目标区域标识（照抄第二步给出的标识本身）
Identified as: 你从画面像素中实际辨认出的标识文字（原样照抄画面里出现的字符）；无法辨认或目标不可见时写 无法确定
Visible: 是 或 否
Relative position: LEFT 或 RIGHT 或 AHEAD 或 无法确定
Next direction: LEFT 或 RIGHT 或 STRAIGHT 或 无法确定
Evidence: 支持你判断的可见证据（一句话）；不得只重复目标名称或指令；证据不足、无法辨认或无法确定时写 无法确定

补充规则（字段语义）：Relative position 只描述目标在画面中的位置；Next direction 描述当前决策点下一段实际执行的路线动作。二者允许不同：例如目标在画面前方（AHEAD），但当前唯一可到达目标的候选边是右转（RIGHT），应写 Relative position: AHEAD、Next direction: RIGHT。请根据图像判断目标位置，并根据当前决策点可行驶且可到达目标的方向选择动作；若无法确定当前路口的可行驶动作，Next direction 写「无法确定」。
硬性规则：
1. 不得推测画面中看不到的信息，不得凭猜测补出区域标识。
2. 不得声称看到了 B1，除非画面中确实出现了这个标识；不得因为本指令提到它就假定它存在。
3. 如果 B1 在画面中不可见，Visible 必须写「否」，Relative position 和 Next direction 必须写「无法确定」，不要编造位置。
4. 不得把本指令中的整句文字当作答案抄回。
5. 不要输出任何坐标数值，不要输出 x、y、heading，不要输出 JSON。
6. Identified as 必须来自画面像素，不得直接照抄 Target 行给出的目标名称，不得因为本指令提到目标就照填。
7. Target 只回显本次要找的目标，不代表画面中已经看到它；Evidence 必须描述画面中实际可见的依据。如果证据不足或无法确定，Evidence 必须写「无法确定」，Relative position 和 Next direction 也必须写「无法确定」。
补充规则：Relative position 必须来自图像中目标的可视位置；Next direction 必须来自图像证据和路线事实，并且只能是路线事实中可到达目标的候选方向。Relative position 与 Next direction 可以不同（目标在画面前方、下一步右转是合法的）。如果画面中出现多个同名目标标识，请选择与当前可到达目标分支一致的标识作为关联证据；如果无法确定目标关联或没有可到达候选，请把三个字段写为「无法确定」。不要为了匹配路线而编造视觉证据，也不要选择路线事实中不可到达目标的方向。

【Kernel 持久上下文（历史记录，不是当前图像证据）】
上下文来源：kernel.session.context.history（session=cap11a-01-s1-r01, revision=5, turn=5, phase=execution, status=completed）
当前任务：目标 B1（区域标识）；路线目标节点 park_entry；当前轮次 2。
任务进度：已完成执行 1 次，累计位移 3.712 m；最近执行目标节点 w8。
历史条目（旧 → 新；planning 为未验证模型候选，execution 为真实执行反馈）：
- turn=1 kind=planning/模型候选 status=planned verified=否（未经验证的模型候选，不得升级为已确认事实） revision=1
  模型输出预览='Task: AUTONOMOUS_VALET_PARKING Constraints: 将车辆停入左侧靠近出口的空闲车位 Decision: START_TASK Evidence: 车辆处于静止状态，前方左侧可见停车场区域及潜在的空闲车位，具备开始执行泊车任务的条件。'
- turn=2 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=2
  current_stage=TARGET_BINDING；completed_stages=['GOAL_UNDERSTANDING']
- turn=3 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=3
  current_stage=APPROACH；completed_stages=['GOAL_UNDERSTANDING', 'TARGET_BINDING']；目标=bay03
- turn=4 kind=planning/模型候选 status=planned verified=否（未经验证的模型候选，不得升级为已确认事实） revision=4
  目标=B1；路线目标节点=park_entry；模型输出预览='Target: B1 Identified as: B1 Visible: 是 Relative position: RIGHT Next direction: LEFT Evidence: The identifier "B1" is visible on the blue sign attached to the concrete pillar on the right side of the driving lane.'
- turn=5 kind=execution/真实执行反馈 status=completed verified=是（真实 Kernel 执行结果；不证明目标当前可见） revision=5
  执行目标节点=w8；位移=3.7117850153261847 m；停止原因=success；post_state=(x=-4.188, y=-13.499, yaw=-76.848, speed=0.0)
【上下文使用规则】
1. 当前图像和用户指令中的当前车辆状态优先于以上历史。
2. planning 条目只是未经验证的模型候选，不得当作已确认事实或当前可见证据。
3. execution 条目是真实执行反馈，但不证明目标当前可见、身份仍然成立。
4. 当前图像与历史冲突时以当前图像为准，并如实输出本轮结论块。
5. 以上历史不得替代本轮的目标身份、可见性和证据验证。
```

</details>


### B.3 CAP-10B-02 session_s4 — Round 1

- evidence: `docs/evidence/vln-avp-cap-10b-02/session_s4/approach/result.json` → `rounds[0]`
- final prompt chars: **3250**
- final_prompt_sha256: `f82c05e9437b993450a1848c3ae2612ebb823fd28ee9cbc1b186ef29ab038186`
- payload_prompt_sha256: `f82c05e9437b993450a1848c3ae2612ebb823fd28ee9cbc1b186ef29ab038186`
- prompt tokens: **2427**；completion tokens: **1491**
- image: `docs/evidence/vln-avp-cap-10b-02/session_s4/approach/round_01_frame_25375849.png`
- image sha256: `3eccc230e206128fecd65a7f6a304b57cf8b05018a2faa4c05ac0c9b79d4a71c`；matches frame: `True`
- model config: `{"backend": "zdt-taichu-server", "endpoint": "http://127.0.0.1:8100/v1/chat/completions", "max_new_tokens": 4096, "temperature": 0.0, "enable_thinking": true, "model_name": null}`
- finish_reason: `stop`；response_model: `ZDTaichu5.0-9B`

<details>
<summary>Complete <code>final_prompt</code> (3250 chars)</summary>

```text
用户导航指令：请将车辆停入左侧靠近出口的空闲车位。本次只需安全接近目标车位，不要进入车位泊车。
当前车辆状态（来自 CARLA 本轮仿真）：x=-4.199 m，y=-11.702 m，yaw=-83.005°（-1.448706 rad），速度=0.000 m/s。

请仔细观察这张停车场图像，只依据画面中真实可见的内容作答。
观察要点：立柱上的区域标识（字母或数字）、地面上可见的车位编号、出口(EXIT/出口)标识、地面方向箭头、障碍物（护栏、挡车器、闸门）、通道结构与可通行区域。
第一步 观察：说明画面中真实可见的内容（立柱区域标识、地面车位编号、出口标识、地面箭头、障碍物、通道结构）。
第二步 查找目标：本次要找的区域标识是 B1。画面中是否真的出现了「B1」这个标识？如果出现，请说明它在画面中的大致位置和你能看到的视觉证据。
若画面中出现多个 B1 标识，请以距离车辆最近、最清晰的一个为准，并据此判断相对方位。

补充上下文（路线事实，不是视觉观察）：
【路线事实】以下由地图和当前真实位姿计算，不是从图像中看到的视觉证据，也不能单独证明 B1 位于哪个方向。
当前位姿匹配路点：w7（距该路点 0.002 m）。
从 w7 出发的边：
- w7->w8：直行（STRAIGHT），相对车头 +0.4°，可到达目标，属于向前候选。 该边之后到目标的参考节点：w8→park_entry。
- w7->bay11_turn：右转（RIGHT），相对车头 -96.2°，不可到达目标，不构成向前候选。
- w7->w6：后方（不属前进方向），相对车头 -160.4°，不可到达目标，不构成向前候选。
可向前行驶且可到达目标的候选边：w7->w8（直行（STRAIGHT））。
这些事实只说明几何上哪些边可行；目标是否可见、位于画面哪一侧，仍须由图像证据判断。
注意：以上路线事实由地图和当前真实位姿计算，只说明几何可行边，不是从图像中看到的证据，也不能单独证明目标位于哪个方向。
第三步 判断相对方位（仅当 B1 确实可见时）：以当前视角看，B1 位于画面的左侧、右侧还是前方？
第四步 给出下一步离散导航方向：从 LEFT、RIGHT、STRAIGHT 三个方向中选择一个；如果 B1 不可见或无法确定，这里写 无法确定。
第五步 输出结论块：逐行写出下面六个字段，每行采用「字段名: 值」的形式，不要输出其他内容：
Target: 目标区域标识（照抄第二步给出的标识本身）
Identified as: 你从画面像素中实际辨认出的标识文字（原样照抄画面里出现的字符）；无法辨认或目标不可见时写 无法确定
Visible: 是 或 否
Relative position: LEFT 或 RIGHT 或 AHEAD 或 无法确定
Next direction: LEFT 或 RIGHT 或 STRAIGHT 或 无法确定
Evidence: 支持你判断的可见证据（一句话）；不得只重复目标名称或指令；证据不足、无法辨认或无法确定时写 无法确定

补充规则（字段语义）：Relative position 只描述目标在画面中的位置；Next direction 描述当前决策点下一段实际执行的路线动作。二者允许不同：例如目标在画面前方（AHEAD），但当前唯一可到达目标的候选边是右转（RIGHT），应写 Relative position: AHEAD、Next direction: RIGHT。请根据图像判断目标位置，并根据当前决策点可行驶且可到达目标的方向选择动作；若无法确定当前路口的可行驶动作，Next direction 写「无法确定」。
硬性规则：
1. 不得推测画面中看不到的信息，不得凭猜测补出区域标识。
2. 不得声称看到了 B1，除非画面中确实出现了这个标识；不得因为本指令提到它就假定它存在。
3. 如果 B1 在画面中不可见，Visible 必须写「否」，Relative position 和 Next direction 必须写「无法确定」，不要编造位置。
4. 不得把本指令中的整句文字当作答案抄回。
5. 不要输出任何坐标数值，不要输出 x、y、heading，不要输出 JSON。
6. Identified as 必须来自画面像素，不得直接照抄 Target 行给出的目标名称，不得因为本指令提到目标就照填。
7. Target 只回显本次要找的目标，不代表画面中已经看到它；Evidence 必须描述画面中实际可见的依据。如果证据不足或无法确定，Evidence 必须写「无法确定」，Relative position 和 Next direction 也必须写「无法确定」。
补充规则：Relative position 必须来自图像中目标的可视位置；Next direction 必须来自图像证据和路线事实，并且只能是路线事实中可到达目标的候选方向。Relative position 与 Next direction 可以不同（目标在画面前方、下一步右转是合法的）。如果画面中出现多个同名目标标识，请选择与当前可到达目标分支一致的标识作为关联证据；如果无法确定目标关联或没有可到达候选，请把三个字段写为「无法确定」。不要为了匹配路线而编造视觉证据，也不要选择路线事实中不可到达目标的方向。

【Kernel 持久上下文（历史记录，不是当前图像证据）】
上下文来源：kernel.session.context.history（session=cap10b02-s4-session, revision=3, turn=3, phase=domain, status=running）
当前任务：目标 B1（区域标识）；路线目标节点 park_entry；当前轮次 1。
任务进度：已完成执行 0 次，累计位移 0.0 m；最近执行目标节点 None。
历史条目（旧 → 新；planning 为未验证模型候选，execution 为真实执行反馈）：
- turn=1 kind=planning/模型候选 status=planned verified=否（未经验证的模型候选，不得升级为已确认事实） revision=1
  模型输出预览='Task: AUTONOMOUS_VALET_PARKING Constraints: 将车辆停入左侧靠近出口的空闲车位 Decision: START_TASK Evidence: 车辆处于静止状态，左侧靠近出口的区域已识别为潜在目标区域。'
- turn=2 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=2
  current_stage=TARGET_BINDING；completed_stages=['GOAL_UNDERSTANDING']
- turn=3 kind=domain/阶段状态 status=running verified=是（VLN-AVP 领域状态记录；不是视觉证据） revision=3
  current_stage=APPROACH；completed_stages=['GOAL_UNDERSTANDING', 'TARGET_BINDING']；目标=bay03
【上下文使用规则】
1. 当前图像和用户指令中的当前车辆状态优先于以上历史。
2. planning 条目只是未经验证的模型候选，不得当作已确认事实或当前可见证据。
3. execution 条目是真实执行反馈，但不证明目标当前可见、身份仍然成立。
4. 当前图像与历史冲突时以当前图像为准，并如实输出本轮结论块。
5. 以上历史不得替代本轮的目标身份、可见性和证据验证。
```

</details>


