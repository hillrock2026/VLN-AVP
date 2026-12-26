# M1-VLN-CARLA-01E-EXEC 结果报告：多轮连续导航与目标到达

- 日期：2026-10-25
- 最终正式运行：**PASS，`task_status=goal_reached`**
- 地图：`Carla/Maps/UndergroundCarPark`，CARLA `0.10.0`
- 模型：真实 `ZDTaichu5.0-9B` 服务，`127.0.0.1:8100`，3 轮真实请求，HTTP 200
- 结论边界：完成了 3 轮真实视觉决策驱动、经路线仲裁和共享控制器执行的连续导航，并真实到达目标区域；不是全停车场覆盖，也不是生产安全认证。

## 1. 实际实现的功能

1. 现有入口支持可配置的最大轮数、每轮控制步数/模拟时间上限、总墙钟时间上限。
2. 每轮独立采集真实 CARLA 图像、读取真实位姿、调用真实 Taichu、走既有严格解析/验证/AgentIntent 链，再经路线仲裁与执行门。
3. 每轮结束用真实 `VehicleControl(brake=1.0)` 制动，并读取真实后置状态；下一轮使用该状态与新图像。
4. 新增明确目标区域判定：`goal_reached` 必须同时满足真实距离、真实航向和真实停止速度条件。
5. 新增最终任务状态：`goal_reached`、`running`、`decision_rejected`、`safety_stopped`、`timeout`、`max_rounds`、`execution_error`。
6. 未到达目标时不报告成功：Stage B 单轮运行明确给出 `max_rounds` + `not_reached`。

## 2. 关键代码改动

新增：

- `src/vln/carla/goal.py`：`GoalSpec`、`GoalEvaluation`、`evaluate_goal`。目标判定是纯函数，返回失败原因而不是布尔值。
- `tests/vln/test_carla_goal.py`：21 个目标判定测试。

修改：

- `src/vln/carla/round_linkage.py`：新增 `TaskStatus` 与 `resolve_task_status`；最终状态优先级固定为 goal > execution_error > decision_rejected > safety_stopped > timeout > max_rounds > running。
- `src/vln/carla/__init__.py`：导出目标判定与任务状态。
- `scripts/carla_vln_navigate.py`：
  - 从两轮演示扩展为最多 `--rounds` 轮（默认 8，实际第 3 轮到达后提前停止）；
  - 每轮后执行 `evaluate_goal`，到达即停止；
  - 增加 `--max-total-wall-seconds`、目标距离/航向/停止速度参数；
  - 增加 `decision_rejected`、`safety_stopped`、`timeout`、`max_rounds`、`execution_error` 的实际映射；
  - 修正 01D 评审指出的 docstring：实际死区为 **10°**，不是 15°；
  - 输出默认目录改为 `docs/evidence/carla-01e`。
- `scripts/run_carla_vln_navigate.sh`：默认证据目录改为 `docs/evidence/carla-01e`。

未修改：`src/vln/nav/`、`src/vln/vlm/`、`src/vln/intent/`、`src/vln/carla/observation.py`、`route_arbitration.py`、`route_control.py`、`waypoints.py` 的核心语义；`Agent-Kernel/` 未改。

## 3. 测试

- 新增 25 项：`test_carla_goal.py` 21 + `test_carla_round_linkage.py` 新增 4（round-3 关联、任务状态优先级、未到目标不报告成功）。
- 目标回归：**452 passed**（目标判定、仲裁、控制、01C 观察、NAV-12A/B/C 相关、pipeline）。
- 完整套件：**988 passed, 128 skipped, 2 failed**；两个失败仍是既有 `images/` 数量断言（期望 4，实际 12），01E 未修改 `images/` 或这两个测试。
- 01B 真实回归：nominal **PASS**（232 步，最终 `(-3.81,-19.20)`，误差 0.82 m）；obstacle **PASS**（47 步，`x=-16.59`，`stop_reason=obstacle`）。
- 01E 证据独立核验：`verification.txt` **55/55 PASS**。

关键覆盖：

| 要求 | 覆盖 |
|---|---|
| 多轮状态关联与每轮新观察 | `build_round_linkage` round-3 测试 + 真实运行 round2/3 均 `pre_state_matches_previous_post_state=True`、`frame_changed=True` |
| 达到目标正确终止 | `evaluate_goal` 目标测试 + 真实第 3 轮 `goal_reached` |
| 未到达不能报告成功 | Stage B 单轮真实运行 `max_rounds`/`not_reached`；`resolve_task_status` 测试 |
| 决策拒绝无运动 | 既有 `may_drive`/无 intent 测试；01D 三次真实拒绝证据仍保留 |
| 仲裁拒绝无运动 | 仲裁冲突/歧义/位姿拒绝测试；01D attempt_02/03 真实拒绝且无运动 |
| 安全停止/超时/最大轮数 | `SegmentMonitor` 五类停止测试；`resolve_task_status` 优先级测试；01B obstacle 真实回归 |
| 每轮制动与真实状态 | 真实运行每轮 `brake_to_stop` 后 post speed 0；下轮 pre 与上轮 post 逐位一致 |
| 清理与异常恢复 | `cleanup_session` destroy 异常测试 + 真实运行 leftover 0、settings 恢复 |
| 既有回归 | 988/128/2 与 01B nominal/obstacle 真实 PASS |

离线测试使用 fake model / fake world 的部分均已明确标注；不作为真实模型或真实运动证据。

## 4. 实际运行配置

| 项 | 值 |
|---|---|
| 地图 / 服务 | `Carla/Maps/UndergroundCarPark`，CARLA 0.10.0，Epic，`127.0.0.1:2000` |
| 模型 | ZDTaichu5.0-9B，`/v1/chat/completions`，`enable_thinking=True`，`temperature=0.0`，`max_new_tokens=1800`，timeout 240 s |
| 起点 | `w4 (-7.6,-7.6)`，朝向 `w3→w4` 方位 `-17.526°` |
| 规划路径 | `w4→w5→w6→w7→w8→w9→goal`，13.758 m |
| 目标区域 | `goal (-4,-20)`；距离 ≤1.5 m；朝向 `-90°±30°`；速度 <0.25 m/s 且停止确认 |
| 最大轮数 / 时间 | 8 轮（第 3 轮到达提前停止）；总墙钟 900 s；单段模拟 30 s / 800 步 |
| 每轮观察点 / 段目标 | 第 1 轮 w4→w6；第 2 轮 w6→w8；第 3 轮 w8→goal |
| 观察相机 | 自车后上方 `(-4,0,2)`、pitch `-5°`、yaw `0`；FOV 100°/70°/70° |
| 模型目标 | 每轮 `B1`；既有 `target_note` 仅说明“多个 B1 时取最近、最清晰者” |
| 执行入口 | `CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-01e" ./scripts/run_carla_vln_navigate.sh` |

Launcher 自己启动/关闭 CARLA；Taichu 服务未启动、停止或重配。

## 5. 真实运行结果

任务 `task_status=goal_reached`，`status=PASS`，launcher 退出码 0；实际墙钟 **98.272 s**（三次真实模型调用合计约 88.5 s）。

| 轮次 | 帧 / 时间 | 真实位姿 | 模型最终输出 | 仲裁选中 | 执行段 | 运动 | 目标距离 |
|---|---|---|---|---|---|---|---|
| 1 | frame 82, sim 84, 3.739 s | `(-7.599,-7.600)`, yaw `-17.526°` | `B1 / 是 / RIGHT / RIGHT` | `w4→w5`（`-17.169°`） | 到 `w6`，58 步 | 2.858 m | 10.483 m（未到） |
| 2 | frame 175, sim 177, 8.389 s | `(-5.597,-9.639)`, yaw `-42.956°` | `B1 / 是 / RIGHT / RIGHT` | `w6→w7`（`-20.479°`） | 到 `w8`，73 步 | 4.119 m | 6.501 m（未到） |
| 3 | frame 283, sim 285, 13.789 s | `(-4.166,-13.501)`, yaw `-72.348°` | `B1 / 是 / RIGHT / RIGHT` | `w8→w9`（`-19.084°`） | 到 `goal`，79 步 | 5.971 m | **0.556 m（到达）** |

- 累计实际运动 **12.948 m**。
- 每轮均以 `stop_reason=success` 结束，`brake_to_stop` 后真实 speed = 0。
- 第 3 轮后最终位姿 `(-3.853,-19.464,5.789)`，yaw `-90.475°`，speed 0。
- 最终目标判定：距离 **0.556 m ≤ 1.5 m**；航向误差 **-0.475° ≤ 30°**；速度 **0 < 0.25 m/s**；`stopped=True`；无失败原因。
- 各轮真实响应：
  - `chatcmpl-e9083284a6f142d79e80f938`（461 completion tokens，23.48 s）
  - `chatcmpl-008b7855fc524b4194b68285`（495 tokens，25.25 s）
  - `chatcmpl-283ce076640140b193e0253f`（776 tokens，39.77 s）
- 各轮图像 SHA-256：
  - `22d183bf26d3c6c04116c0e045e0ceccc4089f421f23fde040f3e84fffbf315f`
  - `afcede702348296a74702ac3b1fc436fdd92d4b51682bcb8b59b7b49f1369e7f`
  - `79b0f09440d6bee37d2a30171c34612bf7c1164ffdd79819a36bb88cf74ae683`
- 请求内图像 SHA 与对应 PNG 文件 SHA 全部一致；prompt 哈希由仓库代码 + 记录状态独立重建后全部一致。
- `content` 单独进入解析器；`reasoning_content` 只存档，未作为导航答案。
- 控制量只来自共享 01B Pure Pursuit；58/73/79 条记录全部在 `steer∈[-0.9,0.9]`、`throttle∈[0,0.55]`、`brake∈[0,0.8]` 内；模型原文不含 throttle/steer/brake。

## 6. 成功/未到达的直接证据

- 成功证据：`docs/evidence/carla-01e/result.json` 第 3 轮 `goal_evaluation.status=goal_reached`，`final_goal_evaluation` 同样；`summary.final_goal_distance_m=0.556`；14/14 运行检查为 True；独立 `verification.txt` 55/55。
- 未到达证据（Stage B）：`docs/evidence/carla-01e/short_run/result.json`，1 轮真实模型、1 段真实运动 2.858 m，`task_status=max_rounds`，`final_goal_distance_m=10.483`，明确不是成功。Stage B 直接使用已运行的 CARLA 探测服务；Stage C 正式运行由 launcher 启动/关闭自己的 CARLA 服务。
- 安全语义：本正式运行 3 轮均合法；模型/仲裁拒绝的真实无运动证据沿用 01D 的 `attempt_01/02/03`，未改写或删除。
- Agent-Kernel：`kernel_host_acceptance.json` 对 3 个记录的 AgentIntent 做运行后真实 Host 检查，均 `host_kind=kernel`、`execution_status=completed`、`stub_completed`，且 `physical_motion_claimed=false`；Host stub 成功不等同于 CARLA 运动。

## 7. 资源恢复

- `cleanup.leftover_vln_actors = 0`，`destroy_errors = []`。
- `settings.before == settings.after`，`restored=true`。
- Launcher 结束时关闭其启动的 CARLA；端口 2000 已关闭，无遗留 `CarlaUnreal` 进程。
- Stage B 短程运行也执行了相同的清理与设置恢复。

## 8. 未解决的阻塞问题

1. **模型方向仍有随机性**：本轮 3/3 均为 `RIGHT`，但不构成方向稳定性结论；更长的路线需要多帧一致性或更明确的决策提示策略。
2. **模型服务路径风险**：`/health` 报告 `/home/gaosong/models/ZDTaichu5.0-9B`，但该目录当前不存在；已加载权重的进程仍可真实推理，服务重启可能失败。
3. **未接入实时 Kernel→CARLA 适配器**：真实 Host 的 `parking.move` 仍是校验/回显 stub；本任务按要求未提前实现。
4. **路线范围有限**：仅覆盖 `w4→goal` 的 13.758 m 短路线，无动态绕障、多层/坡道或倒车。
5. 本轮正式运行未触发安全停止/拒绝；安全失败行为由单测、01B obstacle 真实回归和 01D 真实拒绝证据支持。
6. 未执行 git commit（遵循 `AGENTS.md` 的未授权不提交约束）。

## 验收对照

| 验收项 | 状态 | 证据 |
|---|---|---|
| A 多轮真实推理 | **PASS** | 3 轮真实 HTTP 200、3 个不同响应 ID、3 个不同帧（82/175/283） |
| B 闭环状态连续性 | **PASS** | round2/3 pre 与上一轮 post 逐位一致；3 张图像 SHA 均不同 |
| C 受约束真实运动 | **PASS** | 每段均先 decision success + arbitration selected + may_drive，再执行；3 段共 12.948 m |
| D 目标判定正确 | **PASS** | 最终距离 0.556 m、航向误差 -0.475°、speed 0、stopped；`goal_reached` |
| E 安全失败行为 | **PASS** | 决策/仲裁/安全停止规则保留；01B obstacle 真实 PASS；01D 真实拒绝证据保留 |
| F 既有回归 | **PASS** | 988 passed / 128 skipped / 2 既有图片数量失败；01B nominal+obstacle 真实 PASS |
| G 资源恢复 | **PASS** | leftover 0、settings restored、CARLA 关闭 |
| H 证据可信 | **PASS** | 真实模型/真实 CARLA/离线桩/Host stub 分开记录；55/55 独立核验 |

## 证据路径

- 正式运行：`docs/evidence/carla-01e/result.json`
- 三轮图像：`round_01_frame_000082.png`、`round_02_frame_000175.png`、`round_03_frame_000283.png`
- 独立核验：`docs/evidence/carla-01e/verification.txt`（55/55）
- Host 接受性检查：`docs/evidence/carla-01e/kernel_host_acceptance.json`
- Stage B 未到达证据：`docs/evidence/carla-01e/short_run/result.json`
- 01B 回归：`/tmp/carla01e_01b_nominal/result.json`、`/tmp/carla01e_01b_obstacle/result.json`（临时路径）
