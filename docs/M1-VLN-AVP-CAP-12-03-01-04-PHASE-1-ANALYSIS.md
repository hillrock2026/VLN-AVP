# M1-VLN-AVP-CAP-12-03-01-04-PHASE-1
# Approach Terminal Convergence and Low-Speed Steering Response Analysis

只读分析。未修改生产代码、测试、配置或 evidence；未执行 CARLA 车辆运动；未启动/停止任何服务。
Branch `cap-07b-06-final-parking`, HEAD `74036d0c`。工作区存在大量既有未提交修改，本报告只分析当前状态与 R2/R3 实际运行记录。

## 结论摘要

R2/R3 的终端航向误差不是 endpoint 最后几厘米的 Pure Pursuit 参数问题。

车辆在 connector 的**最后约 0.3–0.5 m** 才失去航向：1.6 m 名义 lookahead 在 `s≈2.04 m` 已经越过 connector/直线 join（join 在 `s=3.6367 m`），控制器提前瞄准 2.0 m 直线，停止跟踪 connector 末段约 5° 的切线回归。车辆 yaw 在约 `-94.5°` 平台化，带着约 `-4.3°` 进入 terminal window。

connector 末端几何同时存在两个问题：

1. 精确 Bézier 末端曲率约 `0.2148 1/m`（R≈4.66 m），在 join 处直接阶跃到 0；
2. 40 点离散路径的最后一个 connector 弦方向为 `-90.663°`，与 2.0 m 直线 `-90.000°` 之间有 `0.663°` 的离散切向折角。

终端 2.0 m 直线在 0.15 m/s、实际低速 yaw 响应约为控制器运动学模型 0.30 倍的条件下，只能消除约 2.3°，最终停在 `-2.03°`（R2）/ `-2.21°`（R3）。R3 的 BTLC 改善了中段航向，但没有改变终端结果。

首选最小改进方向：**Direction B，connector 出口 lookahead 钳制/跟踪改善**，不是继续修 terminal Pure Pursuit。

## 1. 证据来源

- `docs/evidence/vln-avp-cap-12-03-01/start01_lateral_r2/result.json`
  - `approach.result.rounds[0].execution.records`：407 步，`dt=0.05 s`，`x/y/yaw` 记录精度 0.001，`speed` 0.001。
  - `approach.result.rounds[0].execution.route_points`：42 点；总长 5.636655 m；最后 2.0 m 为直线。
  - `approach.result.rounds[0].execution.approach_terminal`：endpoint `(-4.0,-17.19,-90°)`，lead-in 2.0 m，join `s=3.5117 m`（原图路径投影），connector `used=true`，cross-track 0.7028 m，fraction 未直接记录；由 R2 评审与当前代码可重建为 0.40。
- `docs/evidence/vln-avp-cap-12-03-01/start01_lateral_r3/result.json`
  - 同配置、同 spawn、同 endpoint；407 步；BTLC 生产启用 197 帧（step 196–392）。
  - `btlc_analysis.json`：本次同状态复算摘要。
- R2/R3 `planner_bridge_stderr.log`、`trace.jsonl`：运行身份与 3 次模型调用，不是车辆重试。
- 代码：
  - `scripts/carla_parking_nav.py:341-351` `state_of`
  - `scripts/carla_vln_navigate.py:1092-1122` `_state_metadata`
  - `src/vln/carla/route_control.py:58-59` `WHEELBASE=3.0`, `MAX_STEER_EFF=45°`
  - `src/vln/carla/route_control.py:424` `pure_pursuit_command`
  - `src/vln/carla/approach_endpoint_execution.py:190-213` `_bezier_samples`
  - `src/vln/carla/approach_endpoint_execution.py:366-390` `_connector_candidate`
  - `src/vln/carla/approach_endpoint_execution.py:935-945` final-segment heading check
  - `src/vln/carla/approach_endpoint_execution.py:294-347` `_audit_terminal_path`

## 2. 关键代码事实

- 车辆状态来自 `ego.get_transform().location` 与 `.rotation.yaw`，即 **actor 原点 + actor yaw**；`speed` 是该 actor 原点速度矢量模长。
- 控制器使用自行车模型：`delta = atan2(2*3.0*sin(alpha), L)`，`steer = delta / 45°`，限幅 `[-0.9, 0.9]`。
- connector 为三次 Bézier；选中 fraction 0.40、lead-in 2.0 m。
- 路径组装为 `connector 的 41 个采样点 + endpoint`，因此最后一段是 2.0 m 直线；直线方向严格 `-89.999981°`。
- `plan_approach_terminal` 的 final-heading 检查只验证最后一段 `lead_in -> endpoint` 与 endpoint yaw 一致（`approach_endpoint_execution.py:935`），**不检查 connector 最后弦与直线之间的切向折角，也不检查末端曲率是否收敛到 0**。
- `_audit_terminal_path` 对离散折线做 min-radius/steer/clearance 审计，不计算曲率连续性；末端曲率阶跃不会被该审计直接捕获。
- R2/R3 的 connector 控制使用 parking lookahead：`base=1.5, gain=0.2, min=1.2, max=2.5`；在 0.5 m/s 时 `L=1.6 m`。

## 3. R2/R3 定量分析

### 3.1 Connector 几何

R2/R3 的 `route_points` 相同，几何逐位一致。

| 项 | 值 |
|---|---:|
| 路径总长 | 5.636655 m |
| connector 弧长 | 3.636655 m（41 点 / 40 段，平均段长 0.0909 m） |
| 最后直线 | 2.000 m，方向 -89.999981° |
| 精确起点切向 | -82.993° |
| 精确末端切向 | -90.000° |
| 精确切向范围 | -105.49° … -82.99°，摆幅 22.50° |
| 精确末端曲率 | 0.2148 1/m，R≈4.656 m |
| 精确最大曲率 | 0.2735 1/m，R≈3.657 m |
| 40 点末弦方向 | -90.663°，与直线折角 0.663° |
| 末端曲率行为 | 0.2148 1/m → 0（join 处阶跃） |

结论：

- 终端**切向**严格等于 endpoint yaw（CONFIRMED）。
- 终端**曲率连续性**不成立：末端仍有 R≈4.66 m 的曲率，join 处直接变 0（NOT_SUPPORTED for C2 continuity）。
- 离散路径在 join 处有 0.663° 切向折角（采样伪影，但它是实际执行的 polyline 参考）。

### 3.2 实际 yaw 跟踪（相对局部折线切向）

局部切向取当前所在折线段的方​​向；不跨越 ±180°，使用 `wrap_angle`。

| s (m) | 实际 yaw | 局部切向 | 跟踪误差 | 备注 |
|---:|---:|---:|---:|---|
| 0.000 | -82.993° | -83.739° | +0.746° | 精确起点切向为 -82.993° |
| 0.489 | -87.992° | -89.798° | +1.806° | |
| 1.003 | -91.143° | -98.144° | +7.001° | |
| 1.498 | -93.151° | -103.803° | +10.652° | |
| **1.821** | **-93.944°** | **-105.384°** | **+11.440°** | 最大滞后 |
| 1.993 | -94.204° | -105.455° | +11.251° | |
| 2.504 | -94.488° | -102.915° | +8.427° | 首次 lookahead 越 join 之后 |
| 3.001 | -94.503° | -98.178° | +3.675° | |
| 3.302 | -94.473° | -94.573° | +0.100° | 车辆已追上局部切向 |
| 3.503 | -94.416° | -91.987° | -2.429° | 末段快速回归开始 |
| 3.604 | -94.374° | -90.663° | -3.711° | 最后一个 connector 弦 |
| 3.629 | -94.362° | -90.663° | -3.699° | |
| 3.803 | -94.263° | -90.000° | -4.263° | 2.0 m 直线内 |
| 4.126 | -94.005° | -90.000° | -4.005° | d=1.5 m |
| 5.138 | -92.961° | -90.000° | -2.961° | R2 d=0.5 m |
| 5.637 | -92.028° | -90.000° | -2.028° | R2 endpoint |

关键事实：

- 车辆不是全程跟不上 connector：它在 `s≈3.30 m` 时局部跟踪误差仅 `+0.10°`。
- 误差在**最后约 0.3–0.5 m** 快速形成：局部切向从约 `-94.6°` 回归到 `-90°`，车辆 yaw 基本停在 `-94.5°`。
- 1.6 m lookahead 在 **step 111, s=2.041 m** 就已经越过 join（join `s=3.6367 m`）。从该点起，Pure Pursuit 目标落在 2.0 m 直线上，控制器不再跟踪 connector 末段曲率。
- 这不是“全程 Pure Pursuit 跟随不足”；而是 **connector 末端曲率 + lookahead 越界导致的最后一段切向回归丢失**。

### 3.3 进入 terminal window 的姿态误差

| 定义 | R2 | R3 |
|---|---:|---:|
| join 前最后 connector 弦（s=3.629） | yaw -94.362°，局部误差 -3.699° | 同 |
| 2.0 m 直线起点（s≈3.64） | yaw≈-94.36°，相对 endpoint 切向约 -4.36° | 同 |
| d=1.5 m（s=4.126） | -4.005° | -4.005° |
| d=1.0 m | -3.531° | -3.357° |
| d=0.5 m | -2.970° | -2.617° |
| d=0.1 m | -2.309° | -2.305° |
| 最近点 | 0.002 m / -2.028° | 0.003 m / -2.222° |
| 最终 | 0.1071 m / -2.026° | 0.1101 m / -2.210° |

- 直线段航向收敛：R2 约 `2.33°/2.0 m = 1.17°/m`；R3 约 `2.13°/2.0 m = 1.07°/m`。
- 要通过 1.5° 门限，R2/R3 还差约 `0.5–0.7°`。系统离通过并不远，但最后一段的边际收敛不足。
- R3 的 BTLC 在 1.0 m / 0.5 m 改善了中段航向（-3.53→-3.36，-2.97→-2.62），但没有改善终端：BTLC 只缩短转向分母，Pure Pursuit 的 alpha 仍指向 endpoint 点，接近终点时 alpha 随“指向该点”而坍缩；最后厘米的横向符号决定残余 alpha。R3 最终反而略差（-2.21 vs -2.03）。

### 3.4 低速 yaw 响应复核（GLM 0.33 说法）

方法：

- 每个控制周期 `dt = t[i+1] - t[i] = 0.05 s`（R2/R3 全部 406 个间隔均为 0.05 s）。
- `actual_dyaw = wrap(yaw[i+1] - yaw[i])`。
- 控制器运动学预测 `pred = v[i]/3.0 * tan(steer[i]*45°) * dt`。
- 同时用曲率法独立复核：`actual_curvature = actual_dyaw / hypot(dx,dy)`，`pred_curvature = tan(steer[i]*45°)/3.0`。

结果：

| 区域 | R2 actual/pred median | R3 median | R2 mean | R3 mean |
|---|---:|---:|---:|---:|
| connector `s<3.6` | 0.513 | 0.495 | 0.486 | 0.476 |
| 终端直线 `s≥3.6` | **0.307** | **0.298** | 0.312 | 0.297 |
| 全部 | 0.324 | 0.320 | 0.380 | 0.373 |

- 终端直线的曲率法结果一致：R2 median 0.307，R3 median 0.299；p10/p90 约 0.22–0.41。
- 时移检查：直线段 lag 0–6 tick 的 median 为 0.307–0.310（R2）/0.297–0.306（R3），**没有证据支持 1–6 tick 的显著控制滞后**。
- 0.33 不是全局常数：connector median 约 0.50；低速/大转向/瞬态区间散布很大（connector p10/p90 约 0.07–0.91）。按速度分箱也有明显差异，但部分分箱样本少且处于加减速瞬态，不能当作稳定模型。
- 结论：终端直线存在稳定的约 **0.30×** 运动学模型 yaw 响应；这与 GLM 的 0.33 说法方向一致，但**不能**据此宣称已识别真实转向执行器模型。没有前轮转角/转向状态反馈，实际最大转角、转向比、轮胎松弛/侧偏均无法分离（INSUFFICIENT_DATA）。
- 这是**放大因素**，不是入口误差的起源：入口误差在 connector 末段已经形成。

### 3.5 Actor 参考点

代码使用 actor 原点 `location` 与 actor `yaw`；控制器把该点当作沿 yaw 方向运动的自行车参考点。

用连续位置估计运动方向：

- 终端直线，0.25–1.0 s 窗口：弦方向 − 平均 yaw 的中位数约 `+1.44°…+1.69°`（R2），`+1.49°…+1.54°`（R3）；p10/p90 约 `+0.4°…+2.9°`。
- connector 内该差值中位数约 `-4.2°…-3.3°`，散布更大；与较高 yaw rate 和曲线弦平均一致。
- 终端直线的 `+1.5°` 稳定偏置与“actor 原点在 rear axle 前方、车辆左转时该点速度方向领先 yaw”在定性上一致，但同样可以由轮胎侧偏/转向动力学解释。**不能仅凭现有记录确认参考点偏置是主因**（PARTIALLY_SUPPORTED / INSUFFICIENT_DATA）。
- 该偏置量级接近 1.5° 航向门限，值得在 Phase-2 的观测中保留，但不应作为首选修复。

### 3.6 Connector 出口固定状态 replay

使用生产 `pure_pursuit_command`，输入 R2 记录的真实 `x/y/yaw/speed/s`，只改变 lookahead。固定状态 replay，不是闭环仿真。

| s | 实际 steer | L=1.6 m | L=1.2 m | L=0.8 m |
|---:|---:|---:|---:|---:|
| 2.504 | -0.083 | -0.082 | -0.307 | **-0.804** |
| 3.001 | +0.036 | +0.036 | -0.103 | **-0.568** |
| 3.503 | +0.140 | +0.140 | +0.087 | **-0.170** |

- `L=1.6` 逐值与实际记录一致，说明 replay 对齐正确。
- `L=0.8` 在 connector 末段命令**负向（右转）**转向，与局部切向比车辆 yaw 更负一致；当前 `L=1.6` 命令接近零/正向，正好错失末段回归。
- `L=0.8` 在 s=2.5 已接近 -0.8，接近限幅；会增加饱和与振荡风险。这必须由 Phase-2 的离线/实车小步验证处理。

## 4. 根因判断

| 项目 | 判定 | 证据 |
|---|---|---|
| Connector terminal tangent | **CONFIRMED** | 最后一段 -89.999981°，endpoint yaw -90°；精确 Bézier 末端切向 -90.000° |
| Connector terminal curvature continuity | **NOT_SUPPORTED** | 精确末端曲率 0.2148 1/m（R≈4.66 m）在 join 阶跃到 0；离散末弦 -90.663°，折角 0.663° |
| Connector tracking error | **CONFIRMED** | 最大局部滞后 +11.44° @ s=1.821；s≈3.30 已追平；最后 0.3–0.5 m 重新拉开到 -4.26° |
| Terminal window entrance yaw error | **CONFIRMED** | s≈3.64 约 -4.36°；d=1.5 m 为 -4.005°；R2/R3 直线段只剩约 2.1–2.3° 收敛 |
| Low-speed steering response | **PARTIALLY_SUPPORTED** | 终端直线 median 0.30；connector median 0.50；非全局常数；无前轮转角反馈，物理模型 INSUFFICIENT_DATA |
| Actor reference-point geometry | **PARTIALLY_SUPPORTED / INSUFFICIENT_DATA** | 直线段运动方向相对 yaw 稳定约 +1.5°；无法与轮胎/转向动力学分离 |
| Terminal Pure Pursuit | **PARTIALLY_SUPPORTED as downstream limiter, NOT origin** | BTLC 改善中段但最终 -2.21°；alpha 在 endpoint 附近坍缩；入口 -4.3° 已决定大部分结果 |

根因链：

1. connector 末端仍有 R≈4.66 m 曲率，最后约 0.3–0.5 m 需要约 5° 的切向回归；
2. 1.6 m lookahead 在 s≈2.04 m 已越过 join，控制器提前瞄准 2.0 m 直线，停止跟踪该回归；
3. 车辆 yaw 在约 -94.5° 平台化，进入 terminal window 时约 -4.3°；
4. 实际低速 yaw 响应约为模型 0.30×，2.0 m 直线只能消除约 2.3°；
5. 终点差约 0.5–0.7°；BTLC 只改终端转向分母，不能补回入口损失。

## 5. 数据缺口

下一次实验最值得增加的少量观测：

1. **实际前轮转角 / 转向状态反馈**（最优先）。用于区分转向比、最大转角、转向速率限制与轮胎侧偏；没有它，0.30/0.50 只能称为“有效响应比”，不能称为车辆动力学参数。
2. **控制指令时间戳与 apply 时刻**。当前 `t` 为 20 Hz，`dt=0.05 s`，但无法确认 `apply_control` 与状态采样之间的精确相位；虽然 lag 0–6 未见显著差异，精确时间戳可排除残余错位。
3. **更高频率/未取整的 pose 与 yaw**。当前 0.001 m / 0.001° 取整；低速 0.007 m/tick 时位置量化对运动方向估计有影响。建议至少记录未取整 `x,y,yaw` 和 50–100 Hz pose。
4. **逐帧 connector 参考切向/曲率**。当前可由 `route_points` 离线重建，但运行时未记录；建议在 trace 中增加 `path_tangent_deg`、`path_curvature_1pm`、`remaining_connector_m`。
5. **精确 connector 控制点/末端曲率**。当前报告由 start pose、lead-in、fraction 重建；建议在 `approach_terminal` metadata 中记录 `connector_control_points`、`end_curvature`、`end_radius_m`、`last_chord_heading`。
6. **actor 参考点定义**（location 相对 rear axle/bbox center 的偏移）。可从车辆 blueprint/物理配置读取；当前 Python blueprint 属性不可读，NOT_AVAILABLE。

不建议建设完整车辆动力学监控系统；以上 1–5 足以支撑 Phase-2 的最小验证。

## 6. 最小改进建议（首选方向）

**首选：Direction B — connector 出口 lookahead 钳制/跟踪改善。**

具体最小改动（Phase-2 实现，不在本阶段修改）：

- 仅在 `terminal.start_connector_used` 且 `s < connector_end_s` 时生效；
- `connector_end_s = cumulative[-1] - terminal.lead_in_m`（本例 3.6367 m）；
- `L_eff = min(L_nominal, max(connector_end_s - s, L_floor))`，候选 `L_floor=0.8 m`；
- 只改 connector 段的 Pure Pursuit 目标距离，不改变：
  - 2.0 m 终端直线；
  - R3 的 terminal BTLC；
  - 速度律、throttle/brake；
  - terminal overshoot 0.10 m；
  - SegmentMonitor 双条件、Kernel Authorization、任何安全门限；
  - 普通 aisle / 非 connector 路径。

依据：

- 1.6 m lookahead 在 s≈2.04 m 越 join，是控制器停止跟踪末段回归的直接原因；
- 固定状态 replay 表明 `L=0.8` 会在 s=2.5–3.5 命令正确的负向转向，而当前 `L=1.6` 命令接近零/正向；
- 入口误差只需改善约 0.5–0.7° 即可让 2.0 m 直线收敛到 1.5° 以内；
- 改动范围小，不影响普通路径和安全门限。

风险与约束：

- `L=0.8` 在 s=2.5 命令约 -0.804，接近 -0.9 限幅；可能引入饱和、振荡或横向偏差。
- 实际低速响应 0.30–0.50 意味着即使命令正确，车辆也未必能完全跟踪末端 R≈4.66 m 曲率；该方案是“减少 cut”，不是“保证跟踪”。
- Phase-2 必须先做固定状态 replay，检查 steer 饱和、符号切换、横向偏差；不得把固定状态 replay 称为闭环验证。

为什么不首选 Direction A（改 connector 几何）：

- 末端曲率阶跃是真实缺陷，但当前可行候选族的末端半径只有约 3.7–6.8 m；按观测到的 0.5 低速响应，车辆在该速度下的有效可跟踪半径约 9 m，单靠候选参数（0.40→0.45）只能把末端 R 从 4.66 提高到 5.71 m，仍低于有效能力，且 0.45 的切向摆幅更大（24.1° vs 22.5°）。
- 要真正解决几何，需要不同曲线族（如末端曲率收敛到 0 的五次曲线/曲率过渡段）或更宽的接近机动；这是比 lookahead 钳制更大的改动，应作为 B 不足时的第二阶段候选，而不是首选。
- 但 Phase-2 应同时记录/审计 `end_curvature` 和 `last_chord_heading`；若 B 后入口误差仍 >2.5°，再启动几何族研究。

为什么不首选 Direction C（参考点）：

- +1.5° 的稳定偏置存在，但无法与轮胎/转向动力学分离；在没有前轮转角/参考点定义前，不应据此改控制器。

为什么不首选 Direction D（terminal PP）：

- R3 BTLC 已证明：缩短终端 lookahead 能改善中段（1.0 m: -3.53→-3.36；0.5 m: -2.97→-2.62），但终点仍 -2.21°；入口 -4.3° 才是主因。继续修最后几厘米不符合本阶段原则。

## 7. PHASE-2 是否具备实施条件

**READY_FOR_PHASE_2**，但范围限定为：

1. 在纯函数层实现 connector 出口 lookahead 钳制（不改生产控制调用，先离线）；
2. 用 R2/R3 的 407 帧记录做固定状态 replay，报告：
   - connector 末段 steer 变化、符号、饱和帧；
   - terminal window 入口的预测航向改善（仅几何/指令层，不称为闭环）；
   - throttle/brake 不变；
   - 普通路径/非 connector 位级不变；
3. 增加针对性单元测试（边界：remaining=0、remaining<floor、remaining>L_nominal、非 connector、终点后）；
4. 由用户决定是否进行 R4 真实运行；R4 仍需单独授权。

若 Phase-2 的固定状态 replay 显示 `L=0.8` 在 s=2.5 的 -0.80 命令不可接受（饱和/符号振荡），则应改为更温和的 `L_floor=1.0–1.2` 或只钳制到最后 0.8 m，不直接进入实车。

不得在本阶段修改 BTLC、Pure Pursuit 全局参数、connector 几何、速度律、overshoot、SegmentMonitor 或任何安全门限。
