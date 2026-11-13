# M1-VLN-CARLA-01D-EXEC 结果报告：模型决策驱动的路线约束 CARLA 连续导航

- 日期：2026-10-25
- 最终正式运行：**PASS**
- 运行地图：`Carla/Maps/UndergroundCarPark`，CARLA `0.10.0`
- 模型：真实 `ZDTaichu5.0-9B` 服务，`127.0.0.1:8100`，HTTP 200，真实响应
- 结论边界：完成了**两轮真实模型推理 + 两段经仲裁的真实 CARLA 运动**；不是完整停车场导航，也不是生产安全认证。

## 1. 实际修改的文件

新增：

| 文件 | 作用 |
|---|---|
| `src/vln/carla/waypoints.py` | 01B 路点图与确定性 A* 的单一来源；01B/01D 共用。 |
| `src/vln/carla/route_control.py` | 从 01B 抽出的 Pure Pursuit、前向/地面安全判定、有界段停止状态机；纯 Python、可测试。 |
| `src/vln/carla/route_arbitration.py` | 本任务关键新功能：已验证视觉方向 + 真实位姿 + 路点图 → 唯一可行边。 |
| `src/vln/carla/round_linkage.py` | 两轮观察/状态关联检查与“决策成功且仲裁成功才可行驶”的执行门。 |
| `scripts/carla_vln_navigate.py` | 两轮真实闭环入口：真实相机 → 真实 Taichu → 严格解析/验证 → 仲裁 → 01B 控制器 → 新状态/新图像。 |
| `scripts/run_carla_vln_navigate.sh` | 只启动/关闭自己启动的 CARLA；Taichu 服务只使用、不管理。 |
| `tests/vln/test_carla_route_arbitration.py` | 25 个仲裁测试。 |
| `tests/vln/test_carla_route_control.py` | 22 个控制器/安全/停止测试。 |
| `tests/vln/test_carla_round_linkage.py` | 12 个决策门、轮次关联、清理测试。 |
| `docs/evidence/carla-01d/` | 最终 PASS 证据、独立核验、真实 Kernel Host 接受性检查及历史安全拒绝尝试。 |

修改：

| 文件 | 改动 |
|---|---|
| `src/vln/carla/__init__.py` | 导出新增路点图、仲裁、控制、轮次关联和清理接口。 |
| `src/vln/carla/session.py` | 新增 `cleanup_session`：成功/异常路径统一销毁 Actor、清扫 `vln_*`、恢复 World Settings。 |
| `scripts/carla_parking_nav.py` | 改为复用共享图/A*/Pure Pursuit/安全判定/段监控；参数与原有阈值保持一致。 |

未修改：

- `src/vln/nav/`、`src/vln/vlm/`、`src/vln/intent/`、`src/vln/observation.py`、NAV-12A/B/C 语义。
- `src/vln/carla/observation.py` 的 01C 观察/模型链。
- `Agent-Kernel/`、独立上游仓库、CARLA 地图资产、Taichu 服务配置。
- `pyproject.toml` 的 `vln.carla` 条目是 01C 之前的既有未提交改动，01D 未修改它。

## 2. 路线仲裁：视觉方向如何变成可行路线

入口：`arbitrate_route(graph, pose, directive, intent=..., goal_node_id=...)`。

按顺序执行，任一步失败即返回有类型的拒绝：

1. **输入意图有效性**：只接受 `NavigationDirective`；方向必须在 `LEFT/RIGHT/STRAIGHT`；`AgentIntent` 必须是 `parking.move`，且其 `target.x/y` 等于真实位姿、`target.heading` 必须等于
   `normalize(pose.heading + DIRECTION_HEADING_DELTA[direction])`。不匹配即 `invalid_intent`。
   **`target.heading` 从不用于转向控制**，只做一致性校验。
2. **位姿定位**：匹配最近的唯一图节点，距离上限 2.0 m；两个节点距离差 ≤0.5 m 视为无法消歧；多轮调用可传 `expected_node_id`，若真实位姿最近点不是上一段的目标节点则拒绝（不静默重新定位）。
3. **候选边**：只从匹配节点的出边生成；用**边世界方位角 − 车辆真实航向**计算相对转角，再分类：
   - `|Δ| ≤ 10°` → `STRAIGHT`（01D 的连续右弯死区）
   - `10° < Δ ≤ 150°` → `LEFT`
   - `-150° ≤ Δ < -10°` → `RIGHT`
   - `|Δ| > 150°` → `BEHIND`（模型词表没有掉头，永不被横向方向选中）
4. **连通性**：每条候选边都用 A* 检查到 `goal` 的可达性；不可达边不参与选择。
5. **方向约束**：只有 `turn_class == model_direction` 且可达的边才是候选。
6. **确定性消歧**：多个兼容边时按 `(|相对转角|, 目标节点 id)` 排序，选最小绝对转角；前两名绝对转角差 ≤5° 时返回 `ambiguous` 并拒绝，不做猜测。
7. **安全前置**：调用方可传 `safety_ok=False`，返回 `safety_unsatisfied`。

状态区分：`selected`、`no_compatible_route`、`ambiguous`、`unreachable_target`、`pose_uncertain`、`invalid_intent`、`safety_unsatisfied`。只有 `selected` 携带可行驶路线；其余均为安全拒绝。

最终运行中的实际仲裁：

| 轮次 | 位姿 | 模型方向 | 候选边（相对转角/类别） | 选择 |
|---|---|---|---|---|
| 1 | `w4 (-7.599,-7.600)`, yaw `-17.526°` | `RIGHT` | `w3` `-180.000°`/BEHIND；`w5` `-17.169°`/RIGHT | `w4 → w5`，路线 `w4→w5→w6→w7→w8→w9→goal` |
| 2 | `w6 (-5.597,-9.639)`, yaw `-42.956°` | `RIGHT` | `w5` `173.557°`/BEHIND；`w7` `-20.479°`/RIGHT | `w6 → w7`，路线 `w6→w7→w8→w9→goal` |

## 3. 复用的 01B/01C 能力

- 01C：`CameraFrame.from_bgra`、`write_rgb_png`、`CarlaVisualObservation`、`ServerImageModelClient`、`ZDTaichuServerBackend`、`generate_and_decide`、`parse_visual_decision`、`verify_visual_decision`、`to_agent_intent`、请求记录/证据函数、健康检查。
- 01B：路点图与 A*（抽为共享模块）、Pure Pursuit 几何（同一前视距离、45° 等效最大转角、速度/油门/刹车公式）、前向三射线 + 3/4/5 m 地面射线、Actor 生命周期、World Settings 快照恢复。
- 01D 没有新建模型客户端、第二套解析器、宽松验证器或第二套车辆控制器。模型原始文本只进入既有严格解析/验证链；油门/刹车/转向只由 `pure_pursuit_command` 产生。

执行链：

```
新观察（真实 RGB）
  -> 真实 Taichu（enable_thinking=True，max_new_tokens=1800）
  -> content 进入 parse_visual_decision / verify_visual_decision / to_agent_intent
  -> arbitrate_route（真实位姿 + 相对航向 + A* 可达性）
  -> may_drive（decision==success 且 arbitration==selected）
  -> 共享 01B Pure Pursuit + 前向/地面安全 + SegmentMonitor
  -> CARLA VehicleControl -> brake_to_stop -> 读取真实后状态 -> 下一轮新图像
```

`reasoning_content` 只作为证据保存，未进入解析器；解析器只消费最终 `content`。

## 4. 测试

新增：**59 passed**

- `test_carla_route_arbitration.py`：25
- `test_carla_route_control.py`：22
- `test_carla_round_linkage.py`：12

覆盖对照：

| 要求 | 覆盖 |
|---|---|
| 1 唯一兼容路线成功 | `test_unique_compatible_route_is_selected` |
| 2 不同航向下同一世界方向的相对转向 | `test_same_world_edge_is_reclassified_when_the_vehicle_turns`、阈值参数化测试、10° 连续弧测试 |
| 3 方向冲突拒绝 | `test_model_direction_conflicting_with_every_edge_is_refused`、真实图 w5/w4 冲突测试 |
| 4 无可达路线拒绝 | `test_unreachable_target_is_refused` |
| 5 位姿无法可靠匹配拒绝 | 远离图、两节点等距、上一段目标节点不匹配 |
| 6 候选歧义拒绝 | 两条 RIGHT 边近角差 ≤5° 返回 `ambiguous`；角差大时确定性选择 |
| 7 身份/证据不足不能进入控制器 | 假模型 `B2` 身份不匹配、`Evidence: 无法确定` → `intent_rejected` 且 `intent=None` |
| 8 解析/验证/模型失败不执行 | 重复结论块 → `model_output_invalid`；异常 → `model_request_failed`；`may_drive` 均为 False |
| 9 不绕过 NAV-12A/B/C | 未修改 `vln.nav`；目标回归 427 passed；完整套件除既有图片数量断言外全部通过 |
| 10 模型不能直接输出控制量 | 控制量只来自 `pure_pursuit_command`；证据核验确认模型原文不含 throttle/brake/steer；58+73 条控制记录均在 `steer∈[-0.9,0.9]`、`throttle∈[0,0.55]`、`brake∈[0,0.8]` |
| 11 合法决策影响路线/运动 | 仲裁单测 + 最终真实运行两段运动（2.858 m、4.119 m） |
| 12 障碍触发停车 | 前向/地面判定单测、`SegmentMonitor` obstacle 单测；01B 真实 obstacle 回归 PASS（47 步，`x=-16.59`，`stop_reason=obstacle`） |
| 13 超时/卡住终止 | `SegmentMonitor` stuck/timeout 单测 |
| 14 下一轮观察对应执行后状态 | `build_round_linkage` 单测 + 最终运行 `pre_state_matches_previous_post_state=True` |
| 15 两轮使用不同真实图像 | 最终运行 frame 83 vs 176，SHA 不同，timestamp 3.754 s vs 8.404 s |
| 16 成功/异常路径清理 | `cleanup_session` 单测（含 destroy 抛异常仍继续清扫并恢复设置）+ 最终运行 leftover 0、settings 恢复 |

回归结果：

- 目标回归（NAV-12A/B/C 相关 + 01C + 新增）：**427 passed**
- 完整套件：**963 passed, 128 skipped, 2 failed**
- 两个失败均为 01C 已记录的既有 `images/` 数量断言（期望 4，实际 12）；01D 未修改 `images/` 或这两个测试。
- 01B 真实回归：nominal PASS（232 步，最终 `(-3.81,-19.20)`，目标误差 0.82 m，`success`）；obstacle PASS。
- `carla_parking_nav.py --check-paths`：PASS（可达/不可达/非法起点/非法目标/边连续）。

## 5. 最终真实运行结果

命令：

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-01d" \
  ./scripts/run_carla_vln_navigate.sh
```

Launcher 自己启动 CARLA、运行、退出时关闭 CARLA；Taichu 服务未启动/停止/重配。退出码 0。

运行配置：

- 起点 `w4`，朝向 `-17.526°`（`w3→w4` 的实际方位）；目标节点 `goal`，规划路径 `w4→w5→w6→w7→w8→w9→goal`，13.758 m。
- 每轮沿已选路线前进 2 个节点后再重新观察；模型只选择第一段边，控制器沿同一 A* 路线继续到有界决策点。
- 每轮相机：真实 `sensor.camera.rgb`，位置 `(-4,0,2)` 相对自车、pitch `-5°`、yaw `0`（图像中心仍是车辆正前方）；FOV 第 1 轮 100°、第 2 轮 70°。第 2 轮更窄的镜头是为了让真实画面中的 B1 标识达到模型可辨认的像素尺寸；两轮都是真实相机帧，配置逐轮记录。
- 目标：两轮均为 `B1`；既有 `target_note` 增加“若画面中出现多个 B1，取距离车辆最近、最清晰者”的实例消歧说明，不提供方向或位置答案。
- 模型：`enable_thinking=True`，`temperature=0.0`，`max_new_tokens=1800`，超时 240 s。

服务健康：

- `/health`：`status=ok`，`model=ZDTaichu5.0-9B`，`device=cuda:0`，`dtype=torch.bfloat16`。
- 风险：`/health` 报告的 `/home/gaosong/models/ZDTaichu5.0-9B` 目录当前不存在；已加载权重的服务进程仍能完成真实推理（本轮 2/2 成功）。服务重启可能无法加载模型，这是既有环境风险，不是本轮伪造。

逐轮结果：

| 项 | 第 1 轮 | 第 2 轮 |
|---|---|---|
| 图像文件 | `round_01_frame_000083.png` | `round_02_frame_000176.png` |
| 尺寸 / 帧 | 1280×720，frame 83 / sim 85 | 1280×720，frame 176 / sim 178 |
| 时间戳 | 3.753957 s | 8.403957 s |
| 图像 SHA-256 | `c2a368b0ee795b6690852f048f2d51712a7625b7dae8569086d9c5d7c542323f` | `ff380410f588e753e188e9287bd89996fc33d9e8a70cd82267ca95821397d788` |
| 真实位姿 | `(-7.599,-7.600,5.785)`, yaw `-17.526°`, speed 0 | `(-5.597,-9.639,5.787)`, yaw `-42.956°`, speed 0 |
| HTTP / 响应 ID | 200 / `chatcmpl-967a2e82d13a4faab48bbbd2` | 200 / `chatcmpl-3803ccb5e3434aa790969674` |
| completion tokens / 用时 | 461 / 23.1 s | 1189 / 59.35 s |
| 模型最终 content | `Target: B1`, `Identified as: B1`, `Visible: 是`, `Relative position: RIGHT`, `Next direction: RIGHT` | 同上：`B1 / B1 / 是 / RIGHT / RIGHT` |
| 解析/验证 | 通过 | 通过 |
| AgentIntent | `parking.move`，heading `-1.876682731` | `parking.move`，heading `-2.320519960` |
| 仲裁 | `selected`，`w4→w5` | `selected`，`w6→w7` |
| 执行段 | 到 `w6`，58 控制步，sim 3.804→7.204 s | 到 `w8`，73 控制步，sim 8.454→12.604 s |
| 实际位移 | 2.858 m | 4.119 m |
| 停车 | `success`，距目标 0.561 m，post speed 0，`brake_to_stop` | `success`，距目标 0.565 m，post speed 0，`brake_to_stop` |
| 后位姿 | `(-5.597,-9.639)`, yaw `-42.956°` | `(-4.166,-13.501)`, yaw `-72.348°` |

两轮合计实际位移 6.977 m。最终车辆停在 `(-4.166,-13.501)`，**未到达** `goal (-4,-20)`；这是一条短的两轮演示路线，不是完整停车导航。

请求与图像一致性：

- `request.image_sha256_in_request == png 文件 SHA-256`，两轮均为 True。
- `payload_prompt_sha256 == 观察 prompt SHA-256`，两轮均为 True（用记录的状态/目标/说明重建 prompt 后独立核验）。
- 模型 `content` 与解析器输入一致；`reasoning_content` 单独保存，未被当作答案。
- 独立核验：`docs/evidence/carla-01d/verification.txt`，**29/29 PASS**。

## 6. 两轮观察、状态和请求的关联证据

- 第 2 轮使用第 1 轮执行后的**真实状态**：第 1 轮 post `(-5.597,-9.639,5.787)` == 第 2 轮 pre `(-5.597,-9.639,5.787)`；`pre_state_matches_previous_post_state=True`。
- 第 2 轮使用**新图像**：frame 83 → 176，SHA `c2a368…` → `ff3804…`，timestamp 3.754 s → 8.404 s；`frame_changed=True`。
- 第 2 轮请求中的图像 SHA 与第 2 轮 PNG 文件 SHA 一致；不是复用第 1 轮图像。
- 第 1 轮决策确实影响运动：`RIGHT` 经相对航向 `-17.169°` 选中 `w4→w5`，车辆实际移动到 `w6`；第 2 轮重新经过模型、解析、验证、仲裁，选中 `w6→w7`，再移动到 `w8`。
- 模型没有输出任何油门/刹车/转向数值；所有控制值来自共享 Pure Pursuit，并被逐条记录和边界核验。

## 7. Agent-Kernel 边界

实际检查结果（以 `runtime_host/kernel_host.cpp` 为准；`runtime_host/README.md` 的“仅 test.echo”说明已过时）：

- 真实 Kernel Host 注册了 `test.echo` 和 **`parking.move` 仿真 stub**。
- `parking.move` stub 会严格校验 AgentIntent v1 的字段/有限数值，然后返回 `status=stub_completed`、`execution_mode=simulation`，并**原样回显 target**；它没有 CARLA 适配器，不会移动车辆。
- 本轮对最终运行记录的两个合法 AgentIntent 做了**运行后**真实 Host 接受性检查：
  - 两轮均 `host_kind=kernel`、`accepted=true`、`submission_status=completed`、`observation_status=success`、`execution_status=completed`；
  - stub 输出 `stub_completed`，回显 target 与提交 intent 一致；
  - 证据：`docs/evidence/carla-01d/kernel_host_acceptance.json`。
- **边界声明**：这次检查只证明 Host/Kernel 接受并执行了 `parking.move` 仿真 stub；它**不**证明 CARLA 车辆运动。CARLA 运动由 01D 的共享控制器执行并读取真实状态，二者在报告中分开记录。
- 未把 Host 调用接入实时闭环，原因是现有能力只有校验/回显，没有 CARLA 执行适配器；强行接入会产生“Host 成功 = 车辆运动”的误导。下一步应实现受约束的 CARLA 仿真执行能力，而不是改写控制器。
- `result.json` 的 `meta.agent_kernel` 静态说明在运行后按源码事实更正，并带有 `annotation_amended_after_run`；**未修改任何测量字段**。历史 attempt_01/02/03 保留旧说明。

## 8. 失败、拒绝与未完成项

最终 PASS 之前保留了 3 次真实的安全拒绝尝试（均为真实 CARLA + 真实模型，未使用模拟响应）：

| 归档目录 | 结果 | 原因 |
|---|---|---|
| `attempt_01_partial_round2_targetB` | PARTIAL | 第 2 轮目标 `B` 被判不可见，`verify_visual_decision` 拒绝；无运动。 |
| `attempt_02_partial_round2_straight` | PARTIAL | 第 2 轮模型说 `STRAIGHT`，但 `w6→w7` 相对航向 `-20.479°` 为 `RIGHT`；`no_compatible_route`，安全拒绝。 |
| `attempt_03_partial_round1_left` | PARTIAL | 第 1 轮模型说 `LEFT`（画面中左右均有 B1），而唯一可行边为右/直；`no_compatible_route`，安全拒绝。 |

这些尝试说明：

- 真实模型对同一场景的方向判断存在波动；仲裁层没有为了成功而放宽方向约束。
- 当模型方向与可行路线冲突时，车辆不执行新动作，且仍执行清理与设置恢复。
- 最终配置通过逐轮真实镜头（100°/70°）和“多个 B1 取最近/最清晰者”的实例消歧说明，稳定了第 1/2 轮的 B1 识别；最终正式运行两轮均为 `RIGHT`。该说明是既有 prompt 的任务澄清参数，不包含方向或位置答案。
- 消歧说明先在已归档的真实帧上验证能把 `LEFT`/`AHEAD` 变为 `RIGHT`，随后才用于最终运行；不是针对最终结果改验收条件。

未完成/限制：

1. 不是完整停车场导航；只在 `w4→w8` 的两段短路线运行，未到 `goal`。
2. 最终运行没有触发障碍/超时/卡住停车；这些规则由单测和 01B 真实 obstacle 回归覆盖，01D 实时段未单独构造障碍场景。
3. 无动态重规划/绕障、无多层/坡道、无倒车/掉头。
4. 模型方向仍有随机性；单次运行成功不等于稳定复现。建议增加多帧一致性或目标实例选择的工程化策略。
5. 模型服务路径目录缺失（见 §5），服务重启风险未解决。
6. 未把 `parking.move` 仿真 stub 扩展为 CARLA 执行适配器；当前 Host 成功与 CARLA 运动是两条独立证据。
7. 未提交 git commit（遵循仓库 `AGENTS.md` 的“未经明确授权不提交/不推送”约束）；所有改动在工作区可见。

## 9. 资源恢复

最终运行结果文件：

```json
"cleanup": {"destroy_errors": [], "leftover_vln_actors": 0},
"settings": {"restored": true}
```

- 结束时本任务创建的 ego、相机、障碍车等 Actor 全部销毁，`vln_*` 残留 0。
- World Settings `before == after`：`synchronous_mode=False`、`fixed_delta_seconds=None`、`no_rendering_mode=False`、`substepping=True`、`max_substeps=10`、`max_substep_delta_time=0.01`。
- Launcher 在退出时关闭了它自己启动的 CARLA 服务；端口 2000 已关闭，无遗留 `CarlaUnreal` 进程。
- 启动日志中 CARLA 打印过一次 `failed to destroy actor 17`，属于服务启动时对上次遗留 Actor 的清理尝试；本轮结束后的 `leftover_vln_actors=0` 是最终事实。

## 10. 建议的下一项最小功能任务

**M1-VLN-CARLA-01E（建议）**：把 `parking.move` 从“校验/回显 stub”扩展为受约束的 CARLA 仿真执行适配器，作为 Kernel Host 的可注入能力：

- 输入仍是已验证 `AgentIntent v1`；
- 适配器只选择命名路线/段，不接收模型原始文本；
- 返回真实 CARLA 前/后状态、停止原因和观察帧标识；
- 保留现有 stub 作为测试能力；
- Host 响应中的 `execution_status` 与 CARLA 真实结果显式关联，避免把 stub 成功当成运动成功。

这会自然承接 01D 的仲裁与控制器，同时不重写安全边界。若优先级在感知稳定性，另一个更小的任务是“多帧/多目标实例一致性 + 方向稳定性评估”，但会扩大模型调用预算，需单独评审。

## 验收对照

| 验收项 | 状态 | 证据 |
|---|---|---|
| A 真实模型 | **PASS** | 两轮 HTTP 200、真实 response ID、真实 completion tokens、真实图像 SHA 与请求一致 |
| B 严格决策链 | **PASS** | `parse_visual_decision`/`verify_visual_decision` 两轮通过；3 次历史尝试按具体验证/冲突安全拒绝 |
| C 路线仲裁 | **PASS** | 相对真实航向 `-17.169°`/`-20.479°` 分类 RIGHT；A* 可达性；无坐标符号/屏幕左右直选 |
| D 真实运动 | **PASS** | 两段仲裁后运动 2.858 m + 4.119 m；post 位姿为 CARLA 真实读取 |
| E 多轮观察 | **PASS** | frame 83→176、SHA 不同、round2 pre == round1 post、两轮独立模型请求 |
| F 安全失败 | **PASS** | 3 次真实尝试均在模型拒绝/方向冲突时停止，无不约束运动；单测覆盖障碍/超时/卡住 |
| G 资源恢复 | **PASS** | leftover 0、settings restored、CARLA 端口关闭 |
| H 证据真实性 | **PASS** | 真实模型/真实 CARLA/拒绝尝试/离线测试桩/未接入项分开记录；29/29 独立核验 |

## 复现命令

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP

# 新增仲裁/控制/轮次关联离线测试（不需要 CARLA 服务端）
python -m pytest tests/vln/test_carla_route_arbitration.py \
  tests/vln/test_carla_route_control.py \
  tests/vln/test_carla_round_linkage.py -q

# 既有 NAV-12A/B/C 与 01C 回归
python -m pytest tests/vln/test_visual_decision.py tests/vln/test_nav_prompt.py \
  tests/vln/test_nav_adapter.py tests/vln/test_observation.py \
  tests/vln/test_visual_loop_inputs.py tests/vln/test_pipeline.py \
  tests/vln/test_carla_observation.py -q

# 01B 共享控制器真实回归
CARLA_QUALITY=Low OUT_DIR=/tmp/carla01b_regression \
  ./scripts/run_carla_parking_nav.sh --scenario nominal
CARLA_QUALITY=Low OUT_DIR=/tmp/carla01b_obstacle \
  ./scripts/run_carla_parking_nav.sh --scenario obstacle

# 01D 两轮真实闭环（launcher 管理自己的 CARLA；Taichu 服务需已运行）
CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-01d" \
  ./scripts/run_carla_vln_navigate.sh
```

## 证据索引

- `docs/evidence/carla-01d/result.json`：最终通过的两轮完整记录（帧、SHA、请求、解析、意图、仲裁、控制、状态、清理、设置）。
- `docs/evidence/carla-01d/round_01_frame_000083.png`、`round_02_frame_000176.png`：两轮真实相机帧。
- `docs/evidence/carla-01d/verification.txt`：29/29 独立字节/状态/控制边界核验。
- `docs/evidence/carla-01d/kernel_host_acceptance.json`：两个合法意图的真实 Kernel Host `parking.move` stub 接受性检查。
- `docs/evidence/carla-01d/attempt_01_partial_round2_targetB/`、`attempt_02_partial_round2_straight/`、`attempt_03_partial_round1_left/`：真实安全拒绝尝试。
- `/tmp/carla01b_regression/`、`/tmp/carla01b_obstacle/`：01B 真实 nominal/obstacle 回归结果（临时路径，非仓库证据）。
