# M1-VLN-CARLA-04B-RESULT — 真实连续导航与路线重决策验证

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 最终状态：**PASS（远起点 A）；路线重决策“冲突后改选路线”未验证**
- 未执行 Git commit / push。

---

## 1. 任务目标与最终结论

本任务要求在不破坏 04A-02 已验收能力的前提下，重新启用并验证真实路线重决策，
建立更远起点下的真实连续导航实验，并检查 STM 是否参与多轮闭环。

最终结论：

1. **远起点真实连续导航已验证**：在 `Town10HD_Opt` 的 road 5 lane -1 s=80
   （距 J719 分叉 26 m）新增真实道路节点 `approach`。最终代码下目标 A
   连续 3 次完整 PASS；每次 3 轮真实 Taichu 推理、3 次真实 Kernel 执行、
   3 张不同真实 RGB 帧，实际行驶 44.183 m，最终距 `a_goal` 0.565 m、
   航向误差 -0.046°、速度 0，任务状态 `goal_reached`。
2. **每轮新观察驱动新的路线选择**：第 1 轮在 `approach` 选择
   `approach→fork`；第 2 轮在 fork 用新帧选择 `fork→a_mid`；第 3 轮用新帧
   选择 `a_mid→a_goal`。每轮 `execution_route` 与实际执行路点、Kernel 事务和
   真实车辆状态一致。
3. **路线重决策机制已启用并真实参与**：两个与重决策场景相关的负例各触发
   1 次同帧冲突重决策请求（真实 Taichu 调用、4096 token 预算）。两次重决策均
   被冻结验证器安全拒绝，0 运动、0 Kernel 调用。
4. **未观察到“冲突重决策改选另一条路线”**：所有真实重决策 `selected=0`。
   因此“重决策导致路线切换”一项**未完全验证**，本报告不宣称该能力成功。
5. **STM 最小闭环已验证**：每轮将任务目标、模型决策、执行摘要和真实后置状态
   写入 `NavigationTaskMemory`；第 2/3 轮的 prompt 逐字包含上一轮 STM 上下文，
   并包含上一轮真实位移与后置状态。最终代码下 A 的 3 次运行均满足
   `stm_records=3`、`stm_history_rounds=2`、`stm_stop_reason=goal_reached`。
6. **B 远起点未完成**：目标 B 在 26 m 外被路口几何遮挡/身份不稳定，模型输出
   与唯一可执行直行边冲突，重决策安全拒绝。随后用 04A-02 的 fork 起点完成
   B 的 Kernel 与 Direct 回归，均 PASS。
7. **回归兼容**：04A-02 的路线一致性约束继续有效；Kernel 与 Direct 两条路径
   均通过专项和真实运行；`tests/vln` 全量 967 passed、3 skipped、2 failed，
   两个失败均为 04A-02 已记录的图片数量断言（期望 4、实际 12）。

---

## 2. 实施前检查到的关键现状

### 2.1 仓库与服务

| 项 | 实测 |
|---|---|
| 仓库根 | `/home/gaosong/workspace/Agentic_Program/VLN-AVP` |
| 分支 / HEAD | `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0` |
| 任务开始前已修改的跟踪文件 | `pyproject.toml`、`runtime_host/README.md`、`runtime_host/kernel_host.cpp`、`src/vln/vlm/nav_prompt.py` |
| 既有未跟踪目录 | `src/vln/carla/`、`scripts/`、`docs/` 多数文件 |
| CARLA | `0.10.0`，`Carla/Maps/Town10HD_Opt` |
| CARLA 构建 | `/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux` |
| 服务端口 | `127.0.0.1:2000`（本任务启动） |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，`ZDTaichu5.0-9B` |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（既有二进制，未重建） |
| CARLA Python | `/home/gaosong/workspace/.venv-carla010/bin/python`（Python 3.10.12） |

未修改独立 `Agent-Kernel/` 工作树，未重建 Kernel Host，未提交或推送 Git。

### 2.2 04A-02 已验收能力

04A-02 报告（`docs/M1-VLN-CARLA-04A-02-RESULT.md`）记录了：

- 真实 Taichu 多轮视觉决策、真实 Kernel Host 执行、CARLA 车辆运动与新帧采集；
- 目标 A（blue car）和目标 B（red car）各一次 fork 起点成功运行；
- 错误目标在仲裁层安全拒绝，0 运动、0 Kernel；
- 主实验显式使用 `--no-route-redecision` 关闭了重决策；
- 起点位于 fork，尚无更远公共接近路段的连续导航证据。

### 2.3 原有路线重决策的实际语义

`src/vln/carla/route_redecision.py` 不是“每轮重新规划”，而是：

- 仅在原始模型决策成功、但 `arbitrate_route` 返回
  `no_compatible_route` 时触发；
- 最多一次、同帧（要求车辆已停且位姿未变）；
- 把失败仲裁的真实候选边作为“路线事实”写给模型；
- 新输出重新经过 `generate_and_decide` 的解析、身份/证据验证和路线仲裁；
- 只有新仲裁 `selected` 才交给调用方执行；模块本身不移动车辆、不注册 permit。

04A-02 的主实验关闭了该机制。本任务保持原语义，仅重新启用并验证它，
没有把它改写成跨轮重规划器。

### 2.4 STM 现状与缺口

`src/vln/stm.py` 已实现内存型 `NavigationTaskMemory`：

- 每任务轮次账本、事实状态（observed/confirmed/hypothesized/stale）、
  未解决问题、冲突旧值标记；
- `render_context()` 生成有界 JSON 历史；
- 现有入口 `record_execution()` 只接受 NAV-10 的 `VisualParkingExecution`。

实际缺口：

1. **CARLA 运行器完全没有使用 STM**：`scripts/carla_vln_navigate.py` 中没有
   STM 的写入或读取；
2. 没有适合 CARLA 轮次（决策、仲裁、真实执行摘要、后置状态）的记录入口；
3. `render_context()` 超长时先丢弃轮次记录，导致第 3 轮可能看不到第 2 轮，
   与“跨轮连续性”目标冲突。

这三点直接影响 04B 的连续导航验收，因此做了最小修复。

---

## 3. 实际修改文件与理由

> 说明：`scripts/`、`src/vln/carla/`、`tests/vln/test_carla_*.py` 在本仓库中
> 是既有未跟踪文件，`git diff` 不会显示其内容；以下为实际编辑的文件。

| 文件 | 修改 | 理由 |
|---|---|---|
| `src/vln/carla/town10_fork.py` | 新增 `approach` 节点（road 5 lane -1 s=80，`(-107.533, 70.648)`）和 `approach→fork` 的真实车道采样边（27 点，26.001 m）；新增 `TOWN10_FORK_FAR_START_NODE` | 提供经 CARLA 道路确认的远起点；不改变 fork 两分支、目标或默认起点 |
| `tests/vln/test_carla_town10_fork.py` | 新增 3 个测试：采样边长度/端点/起始航向、远起点到 A/B 的有向路线、远起点 STRAIGHT 只选择唯一前向边 | 固定新节点是真实采样车道，且不会引入反向边 |
| `src/vln/stm.py` | 新增 `record_carla_round()`；新增 `render_compact_context()`；调整 `render_context()` 截断优先级（先旧事实、后轮次） | 让 CARLA 轮次可写入 STM；让下一轮在 2400 字符内读到最近轮次与执行结果；避免第 3 轮丢失第 2 轮 |
| `tests/vln/test_stm.py` | 新增 6 个测试：CARLA 成功轮记录、拒绝轮、目标切换 stale、轮次严格递增、紧凑上下文保留最近轮次、紧凑上下文有界 | 覆盖 CARLA STM 的写入、读取、任务身份和失败表达 |
| `scripts/carla_vln_navigate.py` | 每轮写入/读取 STM；prompt 增加“短期记忆”块并保存实际 prompt；重决策使用 4096 token 模型；证据状态增加 road_id/lane_id/road_s/is_junction；新增 STM 与执行路线一致性检查；任务标签改为 04B | 证明 STM 真实参与下一轮决策；让重决策在长 route-facts prompt 下可产生输出；补齐道路信息证据；把路线一致性变成可验收检查 |

未修改：

- `Agent-Kernel/` 工作树；
- Kernel Host 二进制或 `runtime_host/`；
- `src/vln/vlm/nav_prompt.py`（其中 `route_context/context_note` 是任务开始前
  已存在的用户未提交修改，重决策复用它们；本任务未再编辑）；
- 现有 04A-02 路线仲裁与 `execution_route` 机制。

---

## 4. 路线重决策的实现与运行证据

### 4.1 启用方式

最终实验命令不传 `--no-route-redecision`。运行结果 `meta.intersection_redecision`
记录：

```json
{
  "enabled": true,
  "trigger": "no_compatible_route",
  "max_attempts_per_round": 1,
  "same_frame_required_when_stationary": true,
  "route_facts_source": "the failed arbitration's real candidates",
  "max_new_tokens": 4096
}
```

重决策模型单独使用 `max_new_tokens=max(4096, args.max_new_tokens)`，原因是
预检中 1800 token 预算在较长 route-facts prompt 下返回空输出；普通轮仍使用
`--max-new-tokens 1800`。

### 4.2 成功运行中的逐轮路线选择（不是冲突重决策）

最终代码远起点 A（`docs/evidence/carla-04b-goalA-far-final3/`）：

| 轮 | 新帧 | 模型原始结论（摘要） | 仲裁选择 | 执行 route | 实际位移 | Kernel |
|---|---|---|---|---|---|---|
| 1 | `189930` | blue car / AHEAD / STRAIGHT | `approach→fork` | `approach,fork,a_mid,a_goal` | 25.486 m | completed |
| 2 | `190140` | blue car / AHEAD / STRAIGHT | `fork→a_mid` | `fork,a_mid,a_goal` | 10.751 m | completed |
| 3 | `190275` | blue car / AHEAD / STRAIGHT | `a_mid→a_goal` | `a_mid,a_goal` | 7.946 m | completed |

- 3 帧 SHA256 均不同，`all_rounds_new_image=true`、`all_rounds_distinct_observations=true`；
- 每轮 `request.image_sha256_matches_frame=true`，模型请求携带当轮图像；
- 每轮 `execution.route_node_ids == arbitration.route_node_ids`，
  `execution.route_points` 等于图上的采样路径，`target_node_id` 在所选路线中；
- 第 2 轮起点 `(-107.242,45.162)` 与第 1 轮后置状态一致；
- 最终 `evaluate_goal`：距离 0.565 m、航向误差 -0.046°、速度 0，
  `goal_reached`，最终 road 736 lane -1 s≈17.435。

B fork（`docs/evidence/carla-04b-goalB-fork-final2/`）的同一机制给出不同结果：

| 轮 | 新帧 | 模型原始结论（摘要） | 仲裁选择 | 实际位移 |
|---|---|---|---|---|
| 1 | `169411` | red car / RIGHT / RIGHT | `fork→b_mid` | 26.713 m |
| 2 | `169718` | red car / AHEAD / STRAIGHT | `b_mid→b_goal` | 3.919 m |

这说明同一 fork 状态下，不同模型输出（A 的 STRAIGHT vs B 的 RIGHT）确实
对应不同边、不同 `execution_route` 和不同实际执行路径。该证据支持
“后续模型输出影响路线选择与执行行为”，但它是**逐轮路线选择**，不是
“冲突重决策改选另一支”。

### 4.3 冲突重决策真实参与并安全拒绝

#### 负例 1：远起点 B（`carla-04b-goalB-far-final4`）

- 起点：road 5 lane -1 s≈79.981。
- 原始模型输出（真实请求，HTTP 200，`chatcmpl-...`）：
  `Target: red car / Identified as: red car / Visible: 是 / LEFT / LEFT`。
- 原始仲裁：`no_compatible_route`。唯一前向边 `approach→fork` 的
  `turn_class=STRAIGHT`，与 LEFT 冲突。
- 重决策：`attempted=true`，使用同一帧 `171261`（车辆已停、位姿未变），
  真实请求 1 次；原始输出被保留。
- 重决策原始输出：
  `Target: red car / Identified as: 无法确定 / Visible: 是 / LEFT / STRAIGHT`。
- 冻结验证器以 `TargetIdentityMismatchError` 拒绝；未进入执行。
- 实际结果：`executed=false`，`moved_m=0`，`kernel=null`，
  `kernel_bridge_transactions.jsonl` 为 0 字节；终态仍在起点
  `(-107.535,70.646)`，速度 0，距 `b_goal` 51.11 m。

#### 负例 2：错误目标（`carla-04b-negative-wrong-target-final2`）

- 起点：fork（road 5 lane -1 s≈105.982），goal `a_goal`，请求目标 `red car`。
- 原始模型输出：
  `Target: red car / Identified as: red car / Visible: 是 / RIGHT / RIGHT`。
- 原始仲裁：`no_compatible_route`。候选边：
  - `fork→a_mid`：STRAIGHT，可达 A goal，不匹配 RIGHT；
  - `fork→b_mid`：RIGHT，但对 A goal 不可达。
- 重决策：`attempted=true`，同帧真实请求 1 次。
- 重决策原始输出：
  `Target: red car / Identified as: 无法确定 / Visible: 是 / 无法确定 / 无法确定`。
- 验证器以 `TargetIdentityMismatchError` 拒绝；未进入执行。
- 实际结果：`executed=false`，`moved_m=0`，`kernel=null`，
  bridge 事务文件 0 字节；终态 `(-107.243,44.646)`，速度 0，距 `a_goal` 18.746 m。

#### 结论边界

- 最终代码下共 2 次真实冲突重决策尝试，`selected=0`；
- 全部开发运行累计 6 次尝试，`selected=0`；
- 因此“重决策机制存在、真实参与、能安全拒绝”已验证；
- “重决策成功改选另一条可执行路线并影响车辆运动”**未观察到**，不能宣称完成。
  任务验收项 C 中该子项标记为 **PARTIAL / 未完全验证**。

---

## 5. 远距离起点实验

### 5.1 起点选择与真实道路确认

在 road 5 lane -1 上对 s=60/70/80/85/90/95 做真实 CARLA 帧 + 真实 Taichu
预检（`docs/evidence/carla-04b-preflight/`）：

| s | 蓝车身份 | 红车身份/方位 | 结论 |
|---|---|---|---|
| 60 | 无法确定 | red / LEFT | 蓝车不可用 |
| 70 | blue / AHEAD | 无法确定 | 红车身份不稳定 |
| 80 | blue / AHEAD | red / LEFT | 两者均可识别，选用 |
| 85 | blue / AHEAD | 无法确定 | 红车身份不稳定 |
| 90 | blue / AHEAD | red / LEFT | 可用，但离 fork 更近 |
| 95 | blue / AHEAD | 不可见 | 红车不可用 |

选用 s=80：

- 实际 spawn：road 5 lane -1，`road_s≈79.981`，`(-107.535, 70.646)`，
  yaw -89.358°；
- 距 fork 26.001 m（`approach→fork` 采样路径长度）；
- 该车道从 s=0 连续到 s=106，无中间路口（CARLA lane 采样确认）；
- 边路径为 1 m 间隔真实 waypoint，不是弦。

起点的真实道路信息在每个结果的 `observation.state` 中记录；例如最终 A：

```text
start: road 5, lane -1, s=79.981, x=-107.535, y=70.646, speed=0
post r1: road 5, lane -1, s=105.467
post r2: road 736, lane -1, s=9.488
final: road 736, lane -1, s=17.435
```

### 5.2 目标设置

`scripts/setup_town10_fork_targets.py` 在真实 CARLA 中放置：

| 目标 | 车辆 | 颜色 | road/lane/s | 实际坐标 |
|---|---|---|---|---|
| A | `vehicle.ue4.audi.tt` | `27,54,118`（蓝） | road 736 lane -1 s=24 | `(-106.964, 19.902)` |
| B | `vehicle.mini.cooper` | `104,4,8`（红） | road 18 lane -1 s=9 | `(-79.677, 24.461)` |

目标位于各自 goal 之后约 6 m，不占据 goal 位姿。目标 ID/坐标由放置脚本输出，
并在每个运行的观测帧中可见。

### 5.3 最终代码真实运行结果

| 运行 | 起点/目标 | 轮数 | 真实模型轮 | Kernel 轮 | 实际位移 | 终态 | 结果 |
|---|---|---|---|---|---|---|---|
| `carla-04b-goalA-far-final` | approach / a_goal | 3 | 3 | 3 | 44.183 m | dist 0.565 m, road 736 s≈17.435 | PASS（29/29） |
| `carla-04b-goalA-far-final2` | approach / a_goal | 3 | 3 | 3 | 44.183 m | dist 0.565 m | PASS（29/29） |
| `carla-04b-goalA-far-final3` | approach / a_goal | 3 | 3 | 3 | 44.183 m | dist 0.565 m | PASS（30/30） |
| `carla-04b-goalB-fork-final2` | fork / b_goal | 2 | 2 | 2 | 30.632 m | dist 0.571 m, road 18 s≈2.448 | PASS（29/29） |
| `carla-04b-goalB-fork-direct` | fork / b_goal | 2 | 2 | 0（Direct） | 30.632 m | dist 0.571 m | PASS（29/29） |
| `carla-04b-goalB-far-final4` | approach / b_goal | 1 | 1 | 0 | 0 m | 距 b_goal 51.11 m | 安全拒绝 |
| `carla-04b-negative-wrong-target-final2` | fork / a_goal，目标 red | 1 | 1 | 0 | 0 m | 距 a_goal 18.746 m | 安全拒绝 |

补充说明：

- 每次 A 运行的 3 帧均不同；例如 final3 的 frame/SHA 为
  `189930 / 817526…`、`190140 / fdc149…`、`190275 / 1da795…`；
- 每轮模型请求 HTTP 200，并有服务端 response id；
- 每轮 Kernel `execution_status=completed`，bridge `authorized=true`、
  `handler_finished=true`；
- 每轮 `moved_m` 与前后真实位姿的欧氏位移一致（误差 ≤1e-3 m）；
- 目标到达由 `evaluate_goal` + 真实停止速度共同判定，不是仅凭模型方向。
- Direct 运行的 `kernel_rounds=0`，其余检查与 Kernel 运行一致，证明 Direct
  路径未被破坏。

### 5.4 开发过程中的失败与迭代（如实记录）

| 运行 | 结果 | 原因 | 处理 |
|---|---|---|---|
| `goalA-far-run1` | `goal_reached` 但 PARTIAL | STM 全量上下文 4000 字符截断时先丢轮次，第 3 轮看不到第 2 轮 | 调整截断优先级并增加紧凑上下文；后续 run2/run3/run5/final* PASS |
| `goalA-far-run4` | PARTIAL，2 段后拒绝 | 第 3 轮模型 `Identified as: 无法确定`，身份验证拒绝；车辆已行驶 36.24 m | 保留为模型身份不稳定样本；后续同配置多次成功 |
| `goalB-far-final`、`final2` | 仲裁前拒绝 | 原始输出 `LEFT` + `STRAIGHT` 自相矛盾，验证器在仲裁前拒绝，未触发重决策 | 换 FOV 100 重试，取得 final3/final4 的重决策参与样本 |
| `goalB-far`、`final3`、`final4` | 安全拒绝 | 红车在远起点被路口几何遮挡/身份不稳定；重决策后身份或位置/方向不一致 | 未强改场景；B 远起点标记未完成 |

这些失败没有被包装成成功；失败目录和原始输出均保留在 `docs/evidence/`。

---

## 6. STM 更新、读取与下一轮使用证据

### 6.1 写入

`NavigationTaskMemory.record_carla_round()`（`src/vln/stm.py:358`）每轮记录：

- `task_target`：本轮用户目标（如 `blue car`）；
- `target_identity`、`last_decision`：模型实际识别与位置/方向/证据；
- `navigation_direction`、`subgoal`：验证后的方向与子目标；
- `last_action`、`last_action_outcome`：意图与执行结果分类；
- `last_execution`：`target_node_id`、`moved_m`、`stop_reason`、
  `segment_success`、`selected_edge`、`route_node_ids`、Kernel 状态、后置状态；
- `last_post_state`：真实 `x/y/yaw/speed`；
- 失败/拒绝时加入 unresolved 问题。

轮次账本严格递增；目标切换会把旧 `task_target` 标为 stale 并保留
`previous_value`（测试覆盖）。

### 6.2 读取

运行器在每轮采集后调用 `render_compact_context(max_chars=2400)`
（`src/vln/stm.py:683`），只保留活跃事实和最近 3 轮，去掉 stale 与
`previous_value` 冗余。第 1 轮不注入历史（保持原始 prompt），第 2 轮起
通过 `_prompt_for(..., history_context=...)`（`scripts/carla_vln_navigate.py:302`）
把紧凑上下文放入“短期记忆”块。

每个结果保存：

- `stm.context_before`（实际注入的紧凑 JSON）；
- `stm.context_before_sha256`；
- `observation.prompt`（实际发送的完整 prompt）；
- `observation.history_context_in_prompt`；
- `stm.record`（本轮写入内容）；
- `stm.context_after` / `context_after_sha256`；
- `stm.context_before_full` / full SHA（审计用全量快照）。

### 6.3 最终代码运行证据（`carla-04b-goalA-far-final3`）

| 轮 | 历史注入 | 上下文字节数 | 上一轮证据在 prompt 中 |
|---|---|---|---|
| 1 | 否 | 329 | — |
| 2 | 是 | 约 1.6 KB | `"round":1` 且 `moved_m=25.485684314924725`、后置 `(-107.242,45.162)` |
| 3 | 是 | 约 2.1 KB | `"round":2` 且 `moved_m=10.750669746578582`、后置 `(-107.122,34.412)` |

对应验收检查全部为 true：

```text
stm_all_rounds_recorded
stm_next_round_used_updated_history
stm_history_contains_previous_round
stm_history_context_present_in_prompt
stm_task_identity_stable
stm_final_stop_reason_recorded
```

第 2/3 轮 prompt 的 STM 块明确标注“历史摘要，不是当前图像证据，也不能证明
已经到达”。STM 本身不把 `software-succeeded` 当作物理到达；最终到达由
`evaluate_goal` 判定，STM 的 `stop_reason` 在任务结束记录为 `goal_reached`。

### 6.4 已修复的直接缺口

1. CARLA 运行器原来完全不写/不读 STM：已增加写入、下一轮读取和逐字 prompt 证据；
2. 全量上下文截断会先丢轮次：已改为先丢旧事实、优先保留最近轮次，并新增
   紧凑渲染，避免 prompt 过长；
3. 增加轮次严格递增、任务身份隔离、目标切换 stale、拒绝状态测试。

未实现（明确不在本任务范围）：LTM、跨任务经验学习、复杂记忆检索、完整
记忆架构重构。

---

## 7. 安全负例结果

与重决策场景直接相关的两个负例均满足：

- 真实车辆位置未变化（起点与终点坐标、road/lane/s 完全一致，速度 0）；
- `executed=false`；
- `kernel=null`；
- `kernel_bridge_transactions.jsonl` 为 0 字节；
- `task_status=decision_rejected`，不是 `goal_reached`；
- 重决策真实发生但被冻结验证器拒绝，原始输出和重决策输出均保留。

具体输出见 §4.3。没有通过跳过验证、绕过仲裁或直接调用底层控制让实验通过。

---

## 8. 测试结果

### 8.1 专项测试

```bash
python3 -m pytest \
  tests/vln/test_carla_town10_fork.py \
  tests/vln/test_carla_route_redecision.py \
  tests/vln/test_carla_route_arbitration.py \
  tests/vln/test_carla_route_selection.py \
  tests/vln/test_stm.py \
  tests/vln/test_visual_loop_inputs.py -q
```

结果：`112 passed`。

新增覆盖：

- `approach` 边为真实采样车道，长度 26.0 m、端点正确、起始航向约 -89.358°；
- 远起点到 A/B 的有向路线，无反向边；
- 远起点 STRAIGHT 只选择唯一前向边；
- CARLA STM 成功/拒绝轮记录、目标切换 stale、轮次严格递增；
- 紧凑上下文保留最近轮次与活跃事实、长度有界。

### 8.2 全量回归

```bash
python3 -m pytest tests/vln -q
```

结果：

```text
967 passed, 3 skipped, 2 failed
```

两个失败：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

均为仓库 `images/` 现有 12 张图片 vs 测试期望 4 张；04A-02 报告已记录同样
两个失败，与本次改动无关。未通过修改测试或删图来消除失败。

### 8.3 证据静态复核

`docs/evidence/carla-04b-verification.json` 对最终成功/拒绝运行逐轮复核：

- 落盘 PNG SHA256 == 结果中的 `image_sha256`；
- `prompt_sha256` 与保存的 prompt 一致；
- `stm.context_before_sha256` 与注入内容一致；
- 第 2 轮起 STM 上下文逐字出现在 prompt；
- 执行 `route_node_ids`/`selected_edge` 与生效仲裁一致；
- 执行 `route_points` 与图上采样路径一致；
- `moved_m` 与前后真实位姿位移一致；
- 第 2 轮起起点位姿 == 上一轮后置位姿；
- 所有执行轮 Kernel 状态为 `completed`。

复核脚本输出：`"problems": [], "ok": true`。

---

## 9. 成功率、行驶距离、失败次数与样本量

### 9.1 最终代码

| 场景 | 成功/运行 | 说明 |
|---|---|---|
| 远起点 A（Kernel） | **3/3 PASS** | 3 轮/次，44.183 m/次，目标距离 0.565 m |
| fork 起点 B（Kernel） | **1/1 PASS** | 2 轮，30.632 m，目标距离 0.571 m |
| fork 起点 B（Direct） | **1/1 PASS** | 2 轮，30.632 m，目标距离 0.571 m |
| 远起点 B（Kernel） | **0/1 导航成功；1/1 安全拒绝** | 重决策参与，0 运动、0 Kernel |
| 错误目标负例 | **0/1 导航成功；1/1 安全拒绝** | 重决策参与，0 运动、0 Kernel |

**样本量很小（A=3、B fork=1、负例各 1），不能据此声称普遍可靠性。**

### 9.2 全部开发运行（含代码迭代）

- 远起点 A：8 次尝试，7 次 `goal_reached`，6 次完整 PASS；
  - 2 次未完整 PASS：run1（STM 截断检查失败，已修复）、run4（第 3 轮模型身份
    `无法确定`，真实行驶 36.24 m 后拒绝）。
- fork 起点 B：4 次尝试，4 次 PASS（含 Kernel 与 Direct）。
- 远起点 B：5 次尝试，0 次导航成功；全部为安全拒绝（其中 3 次触发重决策，
  2 次在仲裁前因原始输出自相矛盾被拒绝）。
- 错误目标负例：3 次尝试，0 次导航成功；全部安全拒绝（3 次均触发重决策）。

### 9.3 重决策统计

- 最终代码：`redecision_attempted=2`，`redecision_selected=0`；
- 全部开发运行：`redecision_attempted=6`，`redecision_selected=0`；
- 成功导航运行：`redecision_attempted=0`（无冲突，机制未触发）。

---

## 10. 未完成验收项与明确限制

1. **C 项的“重决策改选路线”未验证**：没有一次真实重决策返回可执行且与
   原路线不同的路线。两个负例都安全拒绝，不能宣称路线切换成功。
2. **远起点 B 未完成**：目标 B 在 26 m 外被路口几何遮挡/身份不稳定；模型
   看到左侧红色车辆后给出 LEFT，与唯一直行边冲突；重决策后身份或位置/方向
   仍不一致。未通过移动目标、硬编码方向或绕过仲裁来制造成功。
3. **样本量小**：A 最终代码 3/3，B fork 1/1；不是统计意义上的鲁棒性结论。
4. **模型身份不稳定**：蓝/红车辆在远处偶发 `Identified as: 无法确定`；
   中文颜色目标仍不被冻结身份验证器接受（04A-02 已记录）。
5. **场景范围有限**：只验证 Town10HD_Opt J719、当前天气/光照；未验证其他
   路口、天气或更长路线。
6. **STM 不宣称物理到达**：每段执行成功只记录 `software-succeeded`；
   任务级 `goal_reached` 来自 `evaluate_goal` + 真实停止速度，STM 只在任务
   结束时记录 `stop_reason`。未在 STM 中新增独立的“物理到达”事实。
7. **Direct 路径只做了 B fork 回归**，未做远起点 A 的 Direct 运行。
8. **result.json 较大**（约 0.06–1.8 MB/次），因为保存了完整 prompt、路线点、
   STM 前后上下文和 Kernel 事务；这是证据可审计性的代价。
9. **CARLA 服务**：本任务启动的 2000 端口服务在实验结束后停止；Taichu 服务
   全程使用既有进程，未启动/停止/重配。

---

## 11. 当前 Git 状态

- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 分支：`main`
- 未提交、未推送。
- 本任务修改的跟踪文件：`src/vln/stm.py`、`tests/vln/test_stm.py`。
- 任务开始前已有的跟踪文件修改（未触碰）：
  `pyproject.toml`、`runtime_host/README.md`、`runtime_host/kernel_host.cpp`、
  `src/vln/vlm/nav_prompt.py`。
- 本任务编辑的既有未跟踪文件：`scripts/carla_vln_navigate.py`、
  `src/vln/carla/town10_fork.py`、`tests/vln/test_carla_town10_fork.py`；
  这些文件在 `git status` 中仍显示为 `??`，因此 `git diff` 不显示其内容。
- 新增未跟踪证据/报告：
  `docs/evidence/carla-04b-*`、`docs/evidence/carla-04b-verification.json`、
  `docs/M1-VLN-CARLA-04B-RESULT.md`。
- 未修改 `Agent-Kernel/`；未重建 Kernel Host；未修改 `runtime_host/`。

---

## 12. 复现入口

```bash
# 1. 启动 04A-02 使用的 CARLA 0.10.0 构建（端口 2000）
cd /home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux
nohup setsid ./CarlaUnreal.sh -RenderOffScreen -nosound \
  -quality-level=Epic -carla-rpc-port=2000 >/tmp/carla_04b_server.log 2>&1 &

# 2. 放置目标 A/B（每轮实验前清理并重建）
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/setup_town10_fork_targets.py

# 3. 远起点 A（最终 PASS 配置）
OUT_DIR="$PWD/docs/evidence/carla-04b-repro-goalA" \
./scripts/run_carla_vln_navigate.sh \
  --scenario town10_fork \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node approach --goal-node a_goal \
  --start-yaw-deg -89.358 --spawn-z 0.5 \
  --round-fovs 70 --segment-nodes 1 --rounds 5 \
  --targets "blue car" --target-kind "车辆" \
  --instruction "请驶向画面中的 blue car，并沿通往该车的道路继续行驶；到达车辆附近后停止。" \
  --target-note "若画面中出现多辆车，请只以 blue car 为目标，不要以其他车辆或道路结构代替目标判断。"

# 4. fork 起点 B（Kernel 回归）
OUT_DIR="$PWD/docs/evidence/carla-04b-repro-goalB" \
./scripts/run_carla_vln_navigate.sh \
  --scenario town10_fork \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node fork --goal-node b_goal \
  --start-yaw-deg -89.3578 --spawn-z 0.5 \
  --round-fovs 100 --segment-nodes 1 --rounds 3 \
  --targets "red car" --target-kind "车辆" \
  --instruction "请驶向画面中的 red car，并沿通往该车的道路继续行驶；到达车辆附近后停止。" \
  --target-note "若画面中出现多辆车，请只以 red car 为目标，不要以其他车辆或道路结构代替目标判断。"

# 5. 远起点 B（预期安全拒绝；用于重决策证据）
OUT_DIR="$PWD/docs/evidence/carla-04b-repro-goalB-far" \
./scripts/run_carla_vln_navigate.sh \
  --scenario town10_fork \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node approach --goal-node b_goal \
  --start-yaw-deg -89.358 --spawn-z 0.5 \
  --round-fovs 100 --segment-nodes 1 --rounds 5 \
  --targets "red car" --target-kind "车辆" \
  --instruction "请驶向画面中的 red car，并沿通往该车的道路继续行驶；到达车辆附近后停止。" \
  --target-note "若画面中出现多辆车，请只以 red car 为目标，不要以其他车辆或道路结构代替目标判断。"
```

（不传 `--no-route-redecision`，重决策默认启用。）

---

## 13. 声明

- 本任务的所有“模型输出”均为真实 `ZDTaichu5.0-9B` 服务返回，原始输出保存在
  对应 `result.json` 的 `decision.raw_model_output` / `redecision.outcome` 中；
- 所有“车辆运动”均来自真实 CARLA 车辆状态、Kernel 执行结果和 bridge 事务，
  不以函数返回值或模型方向代替；
- 所有“目标到达”均由现有 `evaluate_goal` 与真实停止速度共同确认；
- 失败、拒绝、未执行和未验证项已分别标注，未将单次成功描述为普遍可靠性；
- 本结果是单执行器仿真集成验证，不构成生产安全认证。

---

## 14. 关键证据索引

| 内容 | 路径 |
|---|---|
| 远起点 A（最终，30 检查） | `docs/evidence/carla-04b-goalA-far-final3/` |
| 远起点 A（重复 PASS） | `docs/evidence/carla-04b-goalA-far-final/`、`final2/` |
| fork B（Kernel 回归） | `docs/evidence/carla-04b-goalB-fork-final2/` |
| fork B（Direct 回归） | `docs/evidence/carla-04b-goalB-fork-direct/` |
| 远起点 B（重决策安全拒绝） | `docs/evidence/carla-04b-goalB-far-final4/` |
| 错误目标（重决策安全拒绝） | `docs/evidence/carla-04b-negative-wrong-target-final2/` |
| 逐轮静态复核 | `docs/evidence/carla-04b-verification.json` |
| 远起点预检（真实帧/模型输出） | `docs/evidence/carla-04b-preflight/` |
| 开发失败样本 | `carla-04b-goalA-far-run1/`、`run4/`、`carla-04b-goalB-far/`、`goalB-far-final/`、`goalB-far-final2/` |
| 04A-02 基线 | `docs/M1-VLN-CARLA-04A-02-RESULT.md` |
