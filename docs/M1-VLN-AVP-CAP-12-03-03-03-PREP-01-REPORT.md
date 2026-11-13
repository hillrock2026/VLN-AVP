# M1-VLN-AVP-CAP-12-03-03-03-PREP-01-REPORT

## 1. 最终裁决

**`READY_FOR_USER_AUTHORIZATION`**

当前生产 Approach planner 能为 MH-W7-090（w7 同点、初始 yaw `-90°`）生成 Entry-feasible 的 pre-entry endpoint，终端 connector、路线几何、运动学和 Entry 起步审计均通过离线预检；未发现必须先修复的生产代码或硬约束问题。

该裁决只表示可以申请一次完整真实 CARLA RUN 的授权，**不代表真实 Approach 已通过、Binding 已成功或完整泊车会成功**。本次不执行车辆运动。

---

## 2. 只读边界

| 项 | 本次是否发生 |
|---|---|
| 修改生产代码/配置/测试/安全阈值 | 否 |
| 执行 CARLA 车辆运动（spawn/控制/teleport/tick 世界） | 否 |
| 调用 `apply_control` / `set_transform` / spawn / destroy | 否 |
| 创建 Agent-Kernel Session 或发送 `session.create`、`parking.move` | 否 |
| 启动或停止 CARLA / Taichu / Kernel Host / Planner Bridge | 否 |
| 使用 `--validation-approach-endpoint` 或 endpoint override | 否 |
| 启用 Memory | 否 |
| 修改 sibling `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` | 否 |
| 执行 Git reset/clean/checkout/stash/commit/push | 否 |
| 创建 Episode 证据目录 | 否 |

实际执行的操作：Git/文件读取、`sha256sum`、CARLA 世界只读查询、Taichu 健康检查，以及纯离线的生产 planner 调用与几何复算。离线调用包括 `plan_approach_endpoint`、`plan_approach_terminal`、`evaluate_approach_endpoint`、`plan_restage`、`measure_alignment`；这些函数不连接 CARLA、不创建 Session、不产生运动。

---

## 3. 仓库与配置状态

### 3.1 Git

| 项 | 值 |
|---|---|
| Repository | `/home/gaosong/workspace/Agentic_Program/VLN-AVP` |
| Branch | `cap-07b-06-final-parking` |
| HEAD | `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| Working tree | 39 个 tracked 修改 + 556 个 untracked（共 595 项，检查时） |
| Diff stat | 39 files changed, 9365 insertions(+), 618 deletions(-) |
| sibling Agent-Kernel | `git status --porcelain` = 0 项 |

工作区原本 dirty，属于用户既有修改；本次未清理、恢复或覆盖。

### 3.2 实际配置

文件：`configs/cap12_w7_yaw90_scenario.json`（800 bytes，mtime `2026-11-06 09:18:02 +0800`）

| 项 | 值 |
|---|---|
| raw SHA-256 | `2b2326af4a0ffa611b8754b40c26522c25bc2dcffe00e26b33985d4984248335` |
| 生产 `ParkingScenario.config_hash` | `8c66052f39a35339dcc77398525cdf6390f699e9077cdc788d91d19b16a80284` |
| scenario_id | `cap12_w7_yaw90` |
| start_node / previous | `w7` / `w6` |
| spawn | `(-4.2, -11.7, 6.7)` |
| spawn yaw / start_yaw | `-90.0°` / `-90.0°` |
| target | `bay03` / `park_slot` |
| parked obstacle | `bay11` |
| instruction | `请将车辆停入左侧靠近出口的空闲车位` |
| expected approach | `w7 → w8 → park_entry → park_slot` |
| endpoint override 字段 | 无 |
| Memory 字段 | 无；生产入口默认 Memory OFF |
| 其他字段 | 无天气、时间、随机种子、额外 actor 或动态障碍参数 |

与规范 w7 基线 `configs/cap12_02_01_recovery_s4.json` 对比，仅以下字段不同：

- `scenario_id`
- `description`
- `spawn.yaw_deg`：`-83.0° → -90.0°`
- `start_yaw_deg`：`-83.0° → -90.0°`

位置、目标、障碍物、指令、路线和 success conditions 完全一致。航向变化为 `-7°`。

### 3.3 当前服务与世界

| 项 | 值 |
|---|---|
| CARLA | `0.10.0`，`Carla/Maps/UndergroundCarPark` |
| world frame（检查时） | `85247645` |
| actors | 16（15 traffic light + 1 spectator） |
| vehicles / walkers / `vln_` actors | `0 / 0 / 0` |
| synchronous mode（检查时） | `False`（正式运行由生产 Session 开启同步模式） |
| Taichu | `127.0.0.1:8100`，`ZDTaichu5.0-9B`，`/v1/models` 与 `/health` 正常 |
| 运行中 live_parking/navigate/planner_bridge/kernel_host | 无 |

---

## 4. 当前生产 Approach 调用链

以下均以当前仓库代码为准。

| 环节 | 当前生产实现 |
|---|---|
| 场景加载与 spawn | `scripts/carla_cap08c02_live_parking.py` 读取 `--scenario-config`，使用 `scenario.spawn` 的 x/y/z/yaw（`ParkingScenario.from_path`；spawn 使用场景值，不叠加 override） |
| Target Binding | `_run_binding`，normal 视图 5 个；高视角优先 `v_high`、`v_high_oblique`（`scripts/carla_cap08c02_live_parking.py:1085-1091`） |
| Binding Recovery | `RECOVERY_VIEWS = v1_volume / v_high_recovery / left_volume`，最多 3 个视图，至少 2 个独立 VACANT（`scripts/carla_cap08c02_live_parking.py:696-707`） |
| Endpoint 生成 | `plan_approach_endpoint`（`src/vln/carla/approach_feasibility.py:724`），目标来自 `bay03_alignment_target` |
| Endpoint 选择 | 硬过滤 Alignment 区域/边界/障碍与 Entry 路线审计；可行候选按 lexicographic 软成本排序（steering margin、clearance、alignment 修正、route length 等），`approach_feasibility.py:703` |
| 正常生产路径 | `args.validation_approach_endpoint` 默认 `None` 时调用 `plan_approach_endpoint`；只有显式传入验证参数才走强制 endpoint（`scripts/carla_cap08c02_live_parking.py:2434-2470`） |
| Endpoint 执行 | `carla_vln_navigate.py` 读取 `approach_endpoint_plan.json`，将选中 endpoint 的 x/y/yaw 作为执行目标（`carla_vln_navigate.py:4520-4545`） |
| Terminal route | `plan_approach_terminal`（`src/vln/carla/approach_endpoint_execution.py:675`），用实测 pre-state 作为 `start_pose`（`carla_vln_navigate.py:3109-3121`） |
| Start connector | 当实测横向误差 > `0.05 m` 或航向误差 > `1.5°` 时，按曲率约束生成 connector（`approach_endpoint_execution.py:392`） |
| 终点语义 | 选中的 endpoint `x/y/yaw` 是 Approach 执行目标；`park_entry` 只保留为路线/identity 节点 |
| Approach 后 Entry 检查 | `evaluate_approach_endpoint` 从实际停止 pose 重新审计；若 Entry 不可行但仍在 Alignment envelope 内，调用 `defer_post_approach_feasibility` 延迟到 Alignment（`scripts/carla_cap08c02_live_parking.py:2537-2605`） |
| Alignment Entry recovery | `--entry-recovery-max-attempts` 默认 `2`（`scripts/carla_cap07b03_align.py:1057-1060`）；`plan_restage` 生成 bounded reverse + forward 两相重排（`src/vln/parking/entry_recovery.py:599`） |
| Entry 约束来源 | `WHEELBASE = 3.0`、`MAX_STEER_EFF = radians(45.0)`（`src/vln/carla/route_control.py:58-59`）；Entry 路线和转角审计来自 `entry_scene.py` / `entry_route.py` / `parking_geometry.turn_metrics` |
| Alignment/Entry 消费 | Alignment 从 Approach 实际停止 pose 重新测量；Entry 使用生产 Entry route、terminal footprint、boundary `0.15 m`、obstacle guard `0.2 m`、corridor `3.0 m` |

结论：endpoint 在正常生产路径中产生，不是从配置或验证参数强制注入；本次没有使用 override。

---

## 5. Planner 预检结果

### 5.1 Candidate endpoint

使用真实配置、`bay03_alignment_target`、29 个生产几何探针点和当前生产车辆 footprint 离线重算：

| 项 | 结果 |
|---|---|
| candidate 总数 | `15` |
| feasible / rejected | `4 / 11` |
| 主要拒绝 | `7` 个 alignment_refused，`4` 个 entry 拒绝 |
| 最终选择 | `staging_s0.550_l+0.000` |
| 位置 / 航向 | `(-4.0, -17.19)` / `-90.0°` |
| 来源 | `alignment_acceptance_envelope` |
| override | `forced=false`，`validation_override=false` |
| Endpoint 到 `park_entry` | `0.55 m`（在生产 `1.5 m` approach area 内） |

端点候选是从 bay03 Alignment 目标几何生成的，与初始 yaw 无关；本次 yaw 变化影响的是执行侧的 start connector 和终端收敛，不改变 endpoint 候选集合与选中项。

候选明细：

| Endpoint | 结果 | 原因 |
|---|---|---|
| `staging_s0.470_l-0.150 / -0.075 / 0.000 / +0.075 / +0.150` | refused | `alignment_refused: refused_no_phase: FORWARD_TO_STAGING produced no usable displacement` |
| `staging_s0.550_l-0.150` | refused | `alignment_refused: only lateral error outside tolerance` |
| `staging_s0.550_l-0.075` | refused | `entry: required_steer_exceeds_limit: 52.983°` |
| `staging_s0.550_l+0.000` | **selected** | entry `40.121°`，margin `4.879°` |
| `staging_s0.550_l+0.075` | feasible | entry `43.812°` |
| `staging_s0.550_l+0.150` | refused | `entry: 63.569°` |
| `staging_s0.630_l-0.150` | refused | `alignment_refused: FORWARD_TO_STAGING no usable displacement` |
| `staging_s0.630_l-0.075` | refused | `entry: 46.778°` |
| `staging_s0.630_l+0.000 / +0.075` | feasible | entry `40.121°` |
| `staging_s0.630_l+0.150` | refused | `entry: 57.626°` |

Endpoint Entry 审计：

| 项 | 值 |
|---|---|
| Entry route length | `8.0816 m` |
| 最大 required steer | `40.121°` |
| Steering limit | `45°` |
| Steering margin | `4.879°` |
| Entry 最小障碍 clearance | `0.858 m` |
| Terminal footprint inside bay | `true` |
| Terminal boundary clearance | `0.15 m` |
| Corridor violations | `0` |
| Alignment 预测 | `ALREADY_ALIGNED`（endpoint exact） |
| Endpoint boundary clearance | `0.197 m` |

### 5.2 Route feasibility（yaw=-90 实测起点）

离线调用 `plan_approach_terminal`，输入：

- 名义路线 `w7 (-4.2,-11.7) → w8 (-3.9,-14.0) → park_entry (-4.0,-17.74)`
- 实测起点 `(-4.2,-11.7,-90°)`
- 目标 `(-4.0,-17.19,-90°)`
- `PARKING_FOOTPRINT`（5.006 m × 1.88 m，front margin 0.3 m）
- 29 个生产几何探针点，`required_clearance=0.2 m`

结果：

| 项 | 值 |
|---|---|
| Start connector | **used = true** |
| 初始 cross-track | `0.0000 m` |
| 初始 heading error vs w7→w8 | `-7.4314°` |
| Connector deviation from approved route | `0.1346 m` |
| 有效 lead-in | `2.25 m`（最大允许 2.25 m） |
| Lead-in 点 | `(-4.0, -14.94)` |
| join_s / join_lateral | `3.2618 m` / `0.0748 m` |
| 终端路线总长 | `5.4979 m` |
| 名义路线长度 | `约 6.06 m`（生产 summary 6.061 m） |
| 终点前最终直线 | `2.25 m`，切向精确 `-90°` |
| Connector 最小半径 | `11.901 m` |
| 最大 required steer | `14.148°` |
| 最大单样本转角 | `0.44°` |
| 静态障碍最小 clearance | `1.87 m`（点 `[-6.81,-19.0]`） |
| 扫掠 footprint 与 bay11 Charger 最小距离 | `2.0166 m` |
| Path audit | `feasible=true`，`reasons=[]` |

几何判定：

- 起点初始航向 `-90°` 与路线切向 `-82.5686°` 的差为 `-7.4314°`，超过了 `1.5°` start-heading tolerance，因此生产会使用 connector；connector 从实测位姿起始，按其实际航向切线进入，再在 `2.25 m` 终端直线上收敛到 `-90°`。
- 无路线穿越 Charger 或静态障碍；connector 与批准路线的最大偏差 `0.1346 m`，小于生产上限 `1.0 m`。
- 车辆运动学：最大 required steer `14.148°`，远低于 `45°` 上限；最小半径 `11.901 m`，高于生产 connector 最小半径 `3.3 m`。
- 这些是规划路径和运动学可行性，不是实际 CARLA 跟踪结果。

### 5.3 Approach terminal feasibility

| 项 | 值 |
|---|---|
| Endpoint 目标 heading | `-90.0°` |
| 起点到 endpoint 直线距离 | `5.4918 m` |
| 终端路线长度 | `5.4979 m` |
| 终端位置容差 | `0.10 m` |
| 终端航向容差 | `1.5°` |
| 终端速度 cap | `0.50 m/s` |
| Endpoint 与 park_entry 距离 | `0.55 m`（approach area 1.5 m 内） |
| Alignment 预测 | `ALREADY_ALIGNED`（endpoint exact） |
| 终端前直线 | `2.25 m` |

历史失败中的位置/航向误差约 `0.55 m / 3–4°`：

- 旧 2026-11-09 运行**已经执行 endpoint**：`goal_spec.node_id` 名为 `park_entry`，但执行 x/y/yaw 是 `(-4.0,-17.19,-90°)`，容差 `0.1 m / 1.5°`。实际 stop 为 `(-3.957,-17.742,-85.921°)`，纵向误差 `-0.552 m`（越过 endpoint、接近 `park_entry`）、航向 `4.079°`，因此 `TERMINAL_POSE_NOT_REACHED`。这是旧控制器从 `-90°` 初始航向（相对路线切向 `-7.43°`）出发时的终端过冲/航向收敛失败，不是目标位姿写错。
- 旧 2026-11-09 运行的 lead-in 为 `1.5 m`，且该运行早于当前 `start_connector`/`2.25 m` lead-in 实现（当前文件 mtime `2026-11-09 22:32`，运行时间 `2026-11-09 05:16`）。
- 旧的 `0.547 m / 3.043°`（2026-11-06）运行落在 staging 附近，但其执行契约仍是 `park_entry`（1.5 m / 30°），Entry 审计从该停止 pose 得到 `52.698°`；当前生产会执行 endpoint exact，并在实测停靠后重新审计。

### 5.4 Entry feasibility 与边界

从选中 endpoint 出发，Entry 路线的硬/软指标：

| 项 | 值 | 性质 |
|---|---|---|
| Required steer | `40.121°` | 硬约束，≤45° |
| Steering margin | `4.879°` | 软排序指标，同时是安全余量 |
| Min obstacle clearance | `0.858 m` | 硬约束，≥0.2 m |
| Terminal boundary clearance | `0.15 m` | 生产 audit 值，通过 |
| Terminal footprint inside bay | `true` | 硬约束 |
| Corridor violations | `0` | 硬约束 |
| Entry route length | `8.0816 m` | 软排序/执行预算 |
| Alignment 起点预测 | `ALREADY_ALIGNED` | endpoint exact |

补充边界复算（固定 standoff 0.55 m、yaw `-90°`）：

| 实际横向误差 | Entry 结果 |
|---|---|
| `-0.15 ~ -0.06 m` | 不可行（lateral 越小，Entry steer 越大；-0.10 m 时 `59.361°`） |
| `-0.05 ~ +0.07 m` | **可行**（`-0.05 m` 时 `43.614°`，`+0.07 m` 时 `41.507°`；中心 `40.121°`） |
| `+0.08 ~ +0.15 m` | 不可行（`+0.08 m` 时 `45.941°`，`+0.10 m` 时 `52.951°`） |

航向在横向 `0` 时从 `-2°` 到 `+2°` 的 Entry required steer 仍为 `40.121°`，但实际 Entry 审计还受 Alignment/路线拼接影响；不能仅凭航向判断全部边界。

结论：endpoint exact pose 有 `4.879°` 的 steering margin；但 Entry-feasible 的横向区间约 `[-0.05,+0.07] m`，**窄于终端位置容差 `±0.10 m`**。这是明确的执行边界，不是 planner 失败。当前生产已对这种情况保留 `defer_post_approach_feasibility` + Alignment Entry recovery。

历史 S6 失败 pose 的当前恢复复算：

| 历史 pose | Entry | 当前 `defer_post_approach_feasibility` | 当前 `plan_restage` |
|---|---|---|---|
| `(-4.072,-17.198,-88.489°)`（lateral -0.072，heading 1.511°） | `52.698°` 不可行 | `true` | **SELECTED**，offset `-5.0°`，预测终点 `(-4.0475,-17.1991,-90.217°)`，Entry `43.203°`，margin `1.797°` |
| `(-3.957,-17.742,-85.921°)`（旧 endpoint 执行过冲，0.5537 m / 4.079°） | `88.471°` 不可行 | `true`（但终端 pose 不满足当前 0.1 m / 1.5° 门） | `no_feasible_restage`；该 pose 已越过 endpoint 0.552 m，当前生产在终端门即 SAFE_STOP，不会把它当作可恢复的 staging 起点 |

这说明：

- 旧的 `52.698°` Entry 失败类，在**实际停靠在 staging 附近且终端门通过**时，有当前生产 recovery 解（Entry `43.203°`，margin `1.797°`）。
- 旧的 `0.5537 m / 4.079°` 失败不会在“当前 endpoint 执行 + 终端门”下静默通过；若不收敛，生产会 SAFE_STOP，不会伪造成功。当前新增的 `start_connector` + 最长 `2.25 m` 终端直线专门改善本次 `-7.43°` 初始航向误差，但其真实收敛仍需 RUN 验证。

---

## 6. Binding 可观测性

当前生产 normal 视角（`scripts/carla_cap08c02_live_parking.py:1085-1091`）：

| 视角 | offset | pitch | yaw | fov |
|---|---:|---:|---:|---:|
| `v_high` | `(2.4, 0.0, 2.8)` | -25° | -55° | 100° |
| `v_high_oblique` | `(2.4, 2.0, 2.8)` | -25° | -55° | 100° |
| `v1` | `(2.4, 0.0, 1.6)` | -20° | -55° | 110° |
| `v_left` | `(1.0, 2.0, 2.0)` | -20° | -60° | 110° |
| `v_left2` | `(0.0, 3.0, 2.0)` | -15° | -55° | 100° |

Recovery 视角仍为 `v1_volume / v_high_recovery / left_volume`，最多 3 个、至少 2 个独立 VACANT（`scripts/carla_cap08c02_live_parking.py:696-707`）。

历史真实 yaw=-90 运行（`docs/evidence/vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/target_binding/`）的实际证据：

| 视角 | 模型/可用性 | bay03 critical occlusion | 结论 |
|---|---|---:|---|
| `v_high` | 未完全可见，无可用 label，未产生 model 答案 | 不可用 | 无法提供 VACANT 证据 |
| `v_high_oblique` | `A: 占用 / B: 空闲 / Selected B` | `0.015625` | ACCEPTED |
| `v1` | — | `0.3375` | EXCLUDED（critical partially occluded） |
| `v_left` | — | `0.275` | EXCLUDED |
| `v_left2` | — | `0.2875` | EXCLUDED |
| `v1_volume`（recovery） | NOT_VISIBLE | 无测量 | EXCLUDED |
| `v_high_recovery`（recovery） | `A: 空闲 / Selected A` | `0.025` | ACCEPTED |
| `left_volume`（recovery） | — | `0.275` | EXCLUDED |

历史最终评估：`VACANT_SUFFICIENT`，accepted `2 / 7`，excluded `5`，identity `CONFIRMED`，cross-view conflict `false`，recovery 使用。也就是说：

- yaw=-90 时 **两个高视角并不都能独立提供 bay03 VACANT 证据**：`v_high` 历史不可用，`v_high_oblique` 可用；其余 normal 视角 critical occlusion 已超过生产排除阈值 `0.10`。
- 历史 Binding 依赖 `v_high_recovery`，最终仍得到 2 条独立 VACANT 证据。
- 当前代码保留相同视角与 recovery 预算；当前真实 Binding 结果仍为 **UNKNOWN**。如果模型输出或图像质量导致 recovery 证据不足，生产应 SAFE_STOP，不能人工指定 bay03 为 VACANT。

对比：规范 w7 yaw=-83 的高视角历史 critical occlusion 为 `0.032292 / 0.022917`，两者均 accepted；yaw 变化 `-7°` 后，`v_high` 的可见性变差，Binding 的恢复路径变得更关键。这是本场景与 yaw=-83 的主要差异之一。

---

## 7. 历史失败对照

只对照规范 w7 成功、MH-W7-090 两次历史停止和当前离线规划。

| 运行 | 目标/代码语义 | 实际/规划停止 | 结果 | 当前代码关系 |
|---|---|---|---|---|
| 规范 w7 yaw=-83 完整 PASS | endpoint 执行；yaw -83 | Approach `0.0405 m / -1.367°`；Final `0.0592 m / 2.1491°` | `PARKING_COMPLETED`，7 motions，0 collision | 当前 endpoint/connector 路径的已验证基线 |
| S6 yaw=-90，2026-11-06 | 旧 `goal_spec=park_entry`，容差 1.5 m / 30°；endpoint 仅审计未作为执行目标 | `(-4.072,-17.198,-88.489°)`；lateral -0.072，heading 1.511° | Approach 标称 `goal_reached`，Entry `52.698°` → SAFE_STOP | 当前执行 endpoint exact，且 connector 从实测 pose 开始；该 Entry 失败类当前 `plan_restage` 有解（Entry `43.203°`） |
| S6 yaw=-90，2026-11-09 | endpoint 执行已启用：`goal_spec` x/y/yaw 为 `(-4.0,-17.19,-90°)`，容差 0.1 m / 1.5°，lead-in 1.5 m；**无 start connector** | `(-3.957,-17.742,-85.921°)`；纵向 `-0.552 m`（越过 endpoint），航向 `4.079°` | Approach `TERMINAL_POSE_NOT_REACHED` → SAFE_STOP | 目标未变；当前新增 `start_connector` + 最长 2.25 m 终端直线，专门处理 `-7.43°` 初始航向误差；真实收敛仍需 RUN 验证 |
| 当前离线 yaw=-90 | endpoint `staging_s0.550_l+0.000`；connector | 规划终点 `(-4.0,-17.19,-90°)`；connector 最大 steer `14.148°`，clearance `1.87 m`；Entry `40.121°` | **规划可行，未执行** | 需一次真实 RUN 验证终端收敛/Binding |

当前实现晚于两次历史失败：

- `src/vln/carla/approach_endpoint_execution.py` mtime `2026-11-09 22:32`，包含 `start_connector` 和 endpoint 执行语义；
- `scripts/carla_vln_navigate.py` mtime `2026-11-10 09:22`；
- `tests/vln/test_approach_terminal_start_connector.py` mtime `2026-11-09 22:32`，其中 `test_start03_heading_offset_gets_a_feasible_start_connector` 直接覆盖 W7 同点、`-74°` 初始航向（heading error `+8.57°`，与本次 `-7.43°` 同量级、方向相反），断言 connector feasible、最大 steer ≤45°、clearance ≥0.2 m。
- 旧 S6 两次运行分别发生在 `2026-11-06 01:10` 和 `2026-11-09 05:16`。2026-11-09 运行已有 endpoint 执行语义（`goal_spec` 指向 endpoint），但早于当前 `start_connector`/2.25 m lead-in 版本（当前文件 mtime `2026-11-09 22:32`）；2026-11-06 运行则早于 endpoint 执行语义。

因此，两次旧失败的性质不同：2026-11-06 运行仍以 `park_entry` 为执行契约（endpoint 只审计、不执行），2026-11-09 已执行 endpoint 但缺少当前 `start_connector`/最长 2.25 m 终端直线，最终从 `-90°` 初始航向过冲到 `park_entry` 附近并产生 `4.079°` 航向误差。当前生产 planner 的 endpoint 生成能力本身不是失败点；当前新增的 connector/终端直线针对的正是 2026-11-09 这一类初始航向收敛失败。当前离线几何/运动学证据不能替代真实运行验证。

---

## 8. 风险与限制

### 硬约束失败

**未发现。** 选中的 endpoint 通过：

- Entry required steer `40.121° < 45°`；
- Entry min obstacle clearance `0.858 m > 0.2 m`；
- terminal footprint inside bay；
- corridor violations `0`；
- terminal boundary clearance `0.15 m`；
- route/connector kinematic audit feasible。

### 软成本/边界条件

1. **Entry 可行横向带窄**：`[-0.05,+0.07] m`，窄于终端位置容差 `±0.10 m`。实际停靠若落在边界外，Approach 可能仍通过 `0.1 m / 1.5°` 终端门，但 post-approach Entry audit 会失败；当前生产会 `defer_post_approach_feasibility` 到 Alignment，必要时进行 Entry recovery。历史 staging pose `(-4.072,-17.198,-88.489°)` 的当前 restage 有解（Entry `43.203°`，margin `1.797°`）。
2. **终端航向门 `1.5°` 较紧**：历史 staging stop heading `1.511°` 只比门限大 `0.011°`；若同类误差在真实 yaw=-90 运行中复现，Approach 会在 Entry 前 SAFE_STOP，而不是进入 recovery。当前 connector + 2.25 m 终端直线从几何上应改善收敛，但实际控制器误差未验证。
3. **Binding 可能依赖 recovery**：yaw=-90 历史 `v_high` 不可用，只有 `v_high_oblique` 与 `v_high_recovery` 提供 2 条 VACANT。当前运行可能消耗 3 个 recovery 视图；若证据不足，应允许 SAFE_STOP。
4. **真实终端收敛未验证**：2026-11-09 同目标 `(-4.0,-17.19,-90°)`、同 `0.1 m / 1.5°` 门的运行曾过冲 `0.552 m`、航向 `4.079°` 并 SAFE_STOP；当前代码的 connector + 2.25 m 终端直线是针对该初始航向误差的改动，但本次没有 CARLA 运动、车辆动力学、轮胎/悬挂/执行延迟数据，规划可行不等于实际停靠可达。

### 尚未验证的真实执行风险

- 实际 yaw=-90 起点经过物理沉降后的 pose；
- Approach connector/2.25 m 直线能否在真实车辆动力学下把位置和航向带入 `0.1 m / 1.5°`；
- Taichu 在 yaw=-90 Binding 视角下的真实模型答案与图像质量；
- Binding recovery 是否会在 3 视角预算内得到 2 条独立 VACANT；
- 若 Entry 不满足，Alignment Entry recovery 的真实 Kernel 执行与最终 Entry；
- Entry/Refinement/FinalVerification 的完整下游链。

### 非关键观察项

- 工作区 dirty 属于用户既有修改，本次未触碰；
- CARLA 当前为异步模式，正式运行会由生产 Session 切换同步模式；
- 当前无残留 vehicle/walker/`vln_` actor；
- 当前无 Session、Kernel host、Planner Bridge 进程。

---

## 9. 最终结论

1. **当前生产 planner 是否能为 yaw=-90 起点生成可行 pre-entry endpoint？**
   **是。** 选中 `staging_s0.550_l+0.000 = (-4.0,-17.19,-90°)`，`forced=false`，`validation_override=false`；Entry required steer `40.121°`，margin `4.879°`，clearance `0.858 m`。

2. **当前 Approach 路线是否通过离线几何和运动学预检？**
   **是。** 实测起点触发 start connector；cross-track `0.0 m`，初始航向误差 `-7.4314°`；connector + 2.25 m 终端直线，路线 `5.4979 m`，最大 required steer `14.148°`，最小半径 `11.901 m`，静态 clearance `1.87 m`，与 Charger 扫掠 clearance `2.0166 m`，path audit `feasible=true`。

3. **endpoint 是否支持后续 Alignment 和 Entry？**
   **是，但有边界。** Endpoint exact pose 的 Entry 可行，Alignment 预测 `ALREADY_ALIGNED`；Entry-feasible 横向带约 `[-0.05,+0.07] m`，窄于终端容差。若实际停靠越界，生产会延迟到 Alignment；历史 `52.698°` 失败类的当前 restage 有解（Entry `43.203°`）。最终仍以真实 post-approach audit 和 Kernel 执行为准。

4. **是否发现必须先修复的生产代码问题？**
   **否。** 未发现需要修改代码、阈值、输入 pose 或使用 endpoint override 的硬性问题。终端容差/Entry 锥宽不匹配是已知边界，已有生产 `defer_post_approach_feasibility` + Alignment Entry recovery 处理路径。

5. **是否可以进入一次完整真实 CARLA 运行的用户授权阶段？**
   **可以。** 裁决为 `READY_FOR_USER_AUTHORIZATION`。这不代表已授权车辆运动，也不保证真实 Approach/Binding/Entry 通过。建议只执行一次完整 Episode，保持单 Session、Memory OFF、无 endpoint override；若 Binding 证据不足或终端/Entry 门失败，保留生产 SAFE_STOP，不自动重试。

---

## 10. 本次证据来源

- Git/config：本报告第 3 节
- 当前生产代码：`scripts/carla_cap08c02_live_parking.py`、`scripts/carla_vln_navigate.py`、`src/vln/carla/approach_feasibility.py`、`src/vln/carla/approach_endpoint_execution.py`、`src/vln/parking/entry_recovery.py`、`src/vln/carla/route_control.py`
- Endpoint/terminal/Entry 离线复算：本报告第 5 节，输入为 `configs/cap12_w7_yaw90_scenario.json`、`docs/evidence/carla-07a/geometry_probe.json` 的 29 个点、`PARKING_FOOTPRINT`
- 历史失败：`docs/evidence/vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/approach/*`、`docs/evidence/vln-avp-cap-12-02-01/S6_w7_yaw90_r1/approach/result.json`
- 历史 Binding：`docs/evidence/vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/target_binding/{binding_attempts,evidence_assessment,recovery_summary}.json`
- 当前服务/世界：CARLA 0.10.0 `UndergroundCarPark`、Taichu `127.0.0.1:8100`

本次报告是 PREP-01 的唯一交付；不执行 RUN-01，不创建 Session/Episode，不修改生产代码或配置。
