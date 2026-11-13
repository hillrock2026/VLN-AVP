# M1-VLN-CARLA-CAP-08B-02-EXEC 结果报告

## 1. 结论（按三层分开陈述）

### 1.1 功能实现层

**已实现。**

1. **Kernel Context 真正进入 Taichu 模型输入**：
   `Kernel Session/Context -> planner.plan -> TaichuPlanningEngine -> loopback
   planner bridge -> context selection/serialization -> final prompt ->
   ZDTaichuServerBackend -> ZDTaichu5.0-9B` 已打通。真实运行中第 2/3/4 轮
   分别向模型发送了包含 2/4/6 条 Kernel Context 条目的最终 prompt；prompt
   长度从 2740 字符增长到 4839/5773/6337 字符，且 prompt 中可见上一轮的模型
   候选输出与真实执行反馈。
2. **视觉不确定性自主恢复**：新增有限次数的恢复状态机与导航脚本接线。
   验证失败不产生执行许可；只有安全停止、采集新帧、Context revision 前进、
   真实 Taichu 再推理并重新通过原 `parse -> verify` 链后，才进入路由仲裁与
   Kernel 授权。确定性测试覆盖身份未知、身份不匹配、目标不可见、证据不足、
   历史冲突、次数上限、新帧要求和 revision 失败。

### 1.2 模型能力层

**本次真实运行中模型 4/4 轮均正确输出目标身份，未触发视觉不确定性恢复。**

- 第 3 轮（CAP-08B-01 的失败点，目标 `blue car`）本次输出
  `Identified as: blue car`、`Visible: 是`、`AHEAD/STRAIGHT`，并通过验证与
  仲裁执行了 17.584 m。
- 该轮最终 prompt 为 5773 字符，包含 4 条 Kernel Context 条目。与
  CAP-08B-01 同一决策点相比，模型输出从 `无法确定` 变为 `blue car`；但这是
  单次运行，帧内容、历史 prompt 和上下文同时变化，**不能仅凭本次结果证明
  Context 注入导致了该改善**。
- 因为模型没有产生不确定性，本次运行**没有真实触发恢复流程**。恢复机制目前
  由确定性状态机测试验证，不能据此宣称真实模型已成功处理不确定性。

### 1.3 任务结果层

**车辆到达 `c_goal`。**

- `task_status = goal_reached`，最终距 `c_goal` **0.531 m**（容差 1.5 m），
  航向误差 **-0.641°**，最终速度 **0.000 m/s**。
- 4 轮真实模型决策、4 段真实 Kernel/CARLA 执行，累计移动 **64.506 m**。
- 碰撞传感器无事件记录；cleanup 报告 `leftover_vln_actors=0`。
- **聚合 runner 状态为 `PARTIAL`**，原因不是任务未到达，而是导航脚本旧的
  `model_requests_carry_the_frame` 检查通过进程内 HTTP recorder 读取请求；
  Kernel 路径的真实 HTTP 发生在 bridge 进程，recorder 看不到，因此该检查为
  `None`。运行记录中 bridge 返回的 `image_sha256` 与每轮观察帧 SHA 完全一致
  （见 §7.4）。该证据检查已在运行后修正，但**未进行第二次真实车辆运行**。

## 2. 实际修改

| 文件 | 修改 |
|---|---|
| `src/vln/vlm/context_prompt.py`（新增） | Kernel Context 校验、时效性筛选、条目选择、边界渲染；planning 永远标记为未验证候选，execution 标记为真实执行反馈。 |
| `scripts/taichu_planner_bridge.py` | 在调用模型前把 Context 选择结果拼入最终 prompt；Context 缺失/格式错误/revision 不匹配时 fail-closed；响应返回 `prompt`、`prompt_sha256`、`context_selection`。 |
| `src/vln/nav/visual_recovery.py`（新增） | 视觉不确定性分类、任务级/类型级有限预算、恢复状态机、针对性再观察提示、新帧校验、Context revision 前进校验。 |
| `scripts/carla_vln_navigate.py` | 接入视觉恢复循环；新增 `--max-visual-recovery-attempts`（默认 3）、`--max-visual-recovery-per-type`（默认 2）、`--no-visual-recovery`；记录最终 prompt 与桥接图像哈希；host-planer 请求帧证据修正。 |
| `runtime_host/kernel_host.cpp` | 转发 bridge 的 `prompt/prompt_sha256/prompt_chars/context_selection`；Context history 增加 `revision`、planning `error`、execution `pre_state/post_state/stop_reason/error`。未修改 Agent-Kernel。 |
| `scripts/carla_cap08b01_planner_navigation.py` | 增加 task/output/recovery 参数；汇总恢复尝试、Context 注入检查和恢复预算检查。 |
| 测试 | 新增 `tests/vln/test_context_prompt.py`、`tests/vln/test_visual_recovery.py`；扩展 `tests/vln/test_taichu_planner_bridge.py`、`tests/integration/test_kernel_host_planner.py`。 |

未修改模型权重、模型服务参数或服务进程；未修改 sibling Agent-Kernel clone；
未执行 commit/push/reset/clean/stash。

## 3. Context -> 模型最终 prompt 的真实数据路径

```
Kernel persistent Session/Context
  -> runtime_host/kernel_host.cpp HandlePlannerPlan()
       goal["context"] = context_before
       goal["domain"]   = current VLN domain (target/pose/frame/round/...)
  -> ak::planner::Planner -> TaichuPlanningEngine::Outcome()
  -> loopback NDJSON planner bridge
  -> scripts/taichu_planner_bridge.py
       select_context(context, request_revision, request_session_id, domain)
       compose_prompt(instruction, selection)
  -> ZDTaichuServerBackend.generate_image_with_metadata(image_path, final_prompt)
  -> 127.0.0.1:8100 /v1/chat/completions
```

本次运行的直接证据：

- 第 1 轮：2740 字符，0 条历史（Context 刚创建）。
- 第 2 轮：4839 字符，2 条历史（第 1 轮 planning + execution）。
- 第 3 轮：5773 字符，4 条历史。
- 第 4 轮：6337 字符，6 条历史。
- 每轮 bridge 返回的 `image_sha256` 与该轮 CARLA 帧文件 SHA 完全一致。
- 最终 prompt 中可见：
  `turn=1 kind=planning/模型候选 ... verified=否 ... 模型输出预览='Target: red car ...'`
  与
  `turn=2 kind=execution/真实执行反馈 ... verified=是 ... 执行目标节点=... 位移=... post_state=(...)`。

该路径不是"把 Context 放入 goal 或计算 hash"：bridge 实际把选择后的文本拼入
传给 `ZDTaichuServerBackend` 的 `instruction`，并记录最终 `prompt` 与
`prompt_sha256`。

## 4. Context 条目选择、时效性与冲突处理

- 当前任务的 target/target_kind/route_goal/round 来自本轮 `domain`，不来自历史。
- history 只接受 `planning` / `execution`；每条必须含非空 `status` 和递增 `turn`。
- `turn > context.turn`、最后一条 `turn != context.turn`、revision 非递增、
  history 非数组、`context_revision`/`session_id` 缺失或请求 revision 不一致，
  均抛 `ContextPromptError`，bridge 在调用模型前返回 `status=failed`。
- 超过 `MAX_CONTEXT_TURNS=6` 的条目计入 stale 并从 prompt 排除；超过
  `MAX_CONTEXT_ENTRIES=8` 的较新条目也会被省略并计数；prompt 受
  `MAX_CONTEXT_CHARS=2600` 限制。
- planning 条目永远是 `verified=否（未经验证的模型候选，不得升级为已确认事实）`；
  execution 条目是 `verified=是（真实 Kernel 执行结果；不证明目标当前可见）`。
- 当前图像和当前车辆状态保留在 instruction 前部；Context 块明确写入"当前图像
  和用户指令中的当前车辆状态优先于以上历史"。

## 5. 视觉不确定性分类与恢复状态机

分类（`vln.nav.visual_recovery`）：

| 类型 | 触发 |
|---|---|
| `identity_unknown` | `TargetIdentityMismatchError` 且 `Identified as` 为空/无法确定 |
| `identity_mismatch` | `Identified as` 是具体但非请求目标 |
| `target_not_visible` | `TargetNotVisibleError` |
| `evidence_insufficient` | `EvidenceInsufficientError` |
| `observation_conflict` | 当前具体身份与已确认历史身份冲突 |
| 不可恢复 | 模型输出结构错误、模型/传输失败、一般方向词表错误 |

流程：

```
normal
 -> visual verification failure
 -> VisualRecoveryMachine.on_failure(kind)
 -> 安全停止并确认 speed <= 0.1 m/s
 -> 采集新 CARLA 帧（frame_id 更新、SHA 不同）
 -> 在 STM 记录失败，在下一轮 planner domain 记录
    trigger/uncertainty/attempt/previous frame/previous error
 -> 真实 Taichu 再推理（完整 parse -> verify 链）
 -> Context revision 必须前进
 -> 仅 verified SUCCESS 后进入原路由仲裁/Kernel 授权/parking.move
```

恢复预算：

- 单任务默认最多 3 次重新观察；每种不确定性默认最多 2 次。
- 每次授权/失败/成功均记录在 `visual_recovery` 元数据；`execution_permitted`
  恒为 `false`（该模块不产生执行许可）。
- 达到上限进入 `exhausted`，车辆保持停止，保留拒绝原因；不产生 AgentIntent。
- bridge/模型/Context revision 失败进入 `refused`，不重试、不执行。

## 6. 测试结果

### 6.1 新增/相关单元测试

`python -m pytest tests/vln/test_context_prompt.py tests/vln/test_visual_recovery.py tests/vln/test_taichu_planner_bridge.py -q`

- **32 passed**。
- 覆盖：Context 当前任务/进度/来源、Context 变化导致 prompt 变化、stale 排除、
  planning 不得升级为 confirmed、缺失/格式错误/revision/session 不匹配 fail-closed、
  超长 Context 有界、恢复分类、总预算/类型预算、连续未知/不可见/不匹配后拒绝、
  新帧校验、revision 前进校验。

### 6.2 全量 VLN 回归

`python -m pytest tests/vln -q`

- **1483 passed, 6 skipped, 2 failed**。
- 2 个失败为历史已知的 `images/` 图片数量断言（期望 4，实际 12）：
  - `tests/vln/test_image_input.py::test_existing_repository_image_summary`
  - `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`
- 与本任务无关，未修改图片资产。

### 6.3 Host 集成回归

构建 `m1-cap08b02-build/kernel_host`（Ninja/Release，SHA-256
`b1797d17e3eace2fee405914761292fe9c29cce6d974e5ad11442792d77436c1`）。

`VLN_KERNEL_HOST_EXE=.../m1-cap08b02-build/kernel_host python -m pytest tests/integration/test_kernel_host_planner.py tests/integration/test_carla_kernel_persistent_session.py -q`

- **8 passed**。
- 其中 planner 集成测试验证了：第 2 轮真实 Host 路径的模型 instruction 中含
  第 1 轮 Context 的 `RAW-ONE` 预览，Host 返回的 `prompt` 与 bridge 实际
  instruction 完全一致，且 `image_sha256` 等于请求帧文件 SHA。

## 7. 真实 CARLA 运行结果

### 7.1 运行条件

- CARLA 0.10.0，`Town10HD_Opt`，`fork -> b_mid -> b_goal -> j2 -> c_goal`。
- 真实 ZDTaichu5.0-9B，服务端点 `127.0.0.1:8100`，`max_new_tokens=4096`，
  `temperature=0.0`，`enable_thinking=true`。
- 真实 `ak::planner::Planner / TaichuPlanningEngine`，同一持久 Session
  `cap08b-02-s1-1793425410`。
- 运行时间：2026-10-31T05:43:30Z 至 05:47:09Z。
- 未重启模型服务，未修改模型参数。

### 7.2 每轮证据

| 轮次 | frame | Context rev (before) | prompt 字符 | Context 条目 | 模型响应 ID | bridge latency | 决策 | Kernel 执行 | 移动 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 10983590 | 0 | 2740 | 0 | `chatcmpl-2ac81fcdb0a64734a83dec7e` | 40.511 s | red car / RIGHT | completed, `b_mid`, rev 2 | 26.713 m |
| 2 | 10983897 | 2 | 4839 | 2 | `chatcmpl-4e58397d8ca04dad8605b86c` | 63.280 s | blue car / STRAIGHT | completed, `b_goal`, rev 4 | 3.982 m |
| 3 | 10983999 | 4 | 5773 | 4 | `chatcmpl-351be04fb1e04c708cc6e277` | 52.997 s | blue car / STRAIGHT | completed, `j2`, rev 6 | 17.584 m |
| 4 | 10984169 | 6 | 6337 | 6 | `chatcmpl-277a726410f74f7d8361ee76` | 47.289 s | blue car / STRAIGHT | completed, `c_goal`, rev 8 | 16.227 m |

车辆状态（pre -> post，速度均为 0）：

| 轮次 | pre (x,y,yaw) | post (x,y,yaw) |
|---|---|---|
| 1 | (-107.243, 44.646, -89.357°) | (-90.143, 24.124, -1.933°) |
| 2 | (-90.143, 24.124, -1.933°) | (-86.162, 24.219, 1.312°) |
| 3 | (-86.162, 24.219, 1.312°) | (-68.583, 24.648, 0.640°) |
| 4 | (-68.583, 24.648, 0.640°) | (-52.356, 24.575, -0.412°) |

### 7.3 Context 连续性

8 个 Context 事件（4 planning + 4 execution），revision 1→8，turn 1→8；
每次 `revision+1`、`before.turn == previous.after.turn`、history 严格 +1；
全部 `same_session=true`。`session.get` 最终 revision 8/turn 8；
`session.close` 返回 `DESTROYED`，关闭后 `session.get` 返回 `session-closed`。

### 7.4 最终状态与证据检查

- 最终位置 `(-52.356, 24.575)`，yaw `-0.412°`，speed `0.000 m/s`。
- 距 `c_goal` **0.531 m**，航向误差 **-0.641°**。
- 4 个 Workflow 全部 `COMPLETED`。
- 碰撞传感器：无事件；cleanup：`destroy_errors=[]`、`leftover_vln_actors=0`。
  CARLA 日志有一条 `failed to destroy actor 736`，但 cleanup 报告无残留，
  不作为碰撞或任务失败处理。
- 每轮 bridge `image_sha256` 与观察帧 SHA：
  - round 1 `65161fc361bb...`
  - round 2 `315bd8e22142...`
  - round 3 `ae342fefc978...`
  - round 4 `13d61805cc23...`
  全部匹配。旧检查 `model_requests_carry_the_frame` 未读取 bridge 转发字段，
  因此 runner 汇总为 `PARTIAL`；这是证据采集器伪失败，不是安全或任务失败。

### 7.5 恢复机制在真实运行中的状态

- `recovery_attempts=0`，`recovery_successes=0`。
- 4 轮模型均输出可验证的 `blue car`/`red car`，没有出现身份未知、不可见或
  证据不足，因此恢复状态机未被真实触发。
- 恢复能力目前由 32 项确定性测试验证；本次真实运行不能证明模型在不确定性下
  经再观察后恢复成功。

## 8. 是否到达 c_goal

**是。** 最终距离 0.531 m，航向误差 -0.641°，速度 0.000 m/s，满足现有
1.5 m 到达容差与停止要求。

## 9. 未完成事项与已知限制

1. **未进行第二次真实车辆运行**。首次运行已到达目标；runner 的 `PARTIAL`
   仅由旧帧证据检查引起，已在运行后修正，但未复跑取得干净 PASS。
2. **真实运行未触发视觉恢复**，因此"真实模型 + CARLA 下的恢复成功/耗尽"
   尚未得到运行级验证；只有状态机测试。
3. 最后一次恢复尝试的验证失败原因不会在该次 planner 交换后再次写入 Kernel
   Context（预算耗尽时没有下一次规划调用）；该原因保留在 STM、导航证据和
   bridge/planner 证据中。前一失败原因会写入下一次 planner domain。
4. 运行记录中的 prompt 里"最近执行目标节点"显示为 None：运行时选择器只读取
   `route_goal_node_id`，而 execution history 使用 `target_node_id`。该渲染已在
   运行后修正并测试（未复跑）；不影响 Context 条目注入、模型调用或安全。
5. 恢复期间只做停车状态下的新图像观察；未实现主动改变视角/位置的再观察策略，
   因而远处小目标仍可能持续不可见。
6. Host 单线程、Planner bridge 每连接一次请求、无重试；持久 Session 仅存在于
   当前 Host 进程。
7. 本次为单次实验，不构成生产安全认证。

## 10. Git 状态

- 分支：`cap-07b-06-final-parking`
- HEAD：`8bf61b1f0aaf851294b542ce72a2114c967de623`
- 未 commit、未 push、未 reset/clean/stash。
- 工作区包含仓库既有的未提交修改/未跟踪文档；本任务新增文件见 §2。
- `Agent-Kernel/` 未被本任务修改；sibling clone 未被触碰。

## 11. 证据索引

- `docs/evidence/cap-08b-02/result.json`：runner 汇总、checks、planner calls、
  Context events、movements、恢复计数。
- `docs/evidence/cap-08b-02/navigation/result.json`：每轮 observation、最终
  prompt、决策、仲裁、Kernel 响应、Context before/after、恢复 evidence。
- `docs/evidence/cap-08b-02/navigation/round_*.png`：每轮真实相机帧。
- `docs/evidence/cap-08b-02/planner_bridge_stderr.log`：4 次真实模型调用的
  request_id、latency、prompt 字符数。
- `docs/evidence/cap-08b-02/session_guard.json`、`bridge_failure_guard.json`：
  revision/session 与 bridge 不可达 fail-closed。
- `docs/evidence/cap-08b-02/host.json`、`planner_bridge.json`、
  `map_setup.json`、`world_warmup.json`、`targets_setup.log`：运行准备。
- `docs/evidence/cap-08b-02-run.log`：runner stdout。
