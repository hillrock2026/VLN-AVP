# CAP-18.03-08-31 GLM-5.3 独立评审报告
## Restaging Execution-Time Dynamic Safety Check Closure

- 评审执行（UTC+8）：2026-12-15
- 评审者：GLM-5.3（独立验收，非实施方）
- 评审对象：DeepSeek 声称完成的 CAP-18.03-08-31 实施（`artifacts/cap-18-03-08-31/restaging_dynamic_safety_report.md`）
- 评审性质：只读独立验收。未修改任何源码/测试/配置/运行工件；未启动 CARLA；未创建 Session/Permit/HMAC；未调用 `parking.move`；未执行 prepared command。

---

## 1. Final Verdict

**ACCEPTED_WITH_NOTES**

1. **DeepSeek 是否完成本轮指定实现任务：是。** 在 `_drive_reposition_phase` 运动循环内、`command.done` 判定之后、`ego.apply_control` 之前，新增了逐 tick 真实观测的动态环境安全检查（`src/vln/carla/reposition_safety.py`），只有 `CLEAR` 才允许本 tick 控制提交；Agent-Kernel 唯一执行权与全部既有阈值未被修改。两条实际进入该函数的调用分支（`execute_reposition_plan` 与 `_run_lateral_correction`）均已覆盖。
2. **是否存在 P0/P1 问题：未发现。** 未发现绕过 Kernel 的控制通道、未发现非 CLEAR 继续运动的分支、未发现缺观测判 CLEAR 的路径、未发现既有阈值被削弱。
3. **直接影响动态安全判断的问题：1 项 P2**（corridor 射线中线间盲带，见 §13 P2-1）。它不产生错误数据导致的误 CLEAR，而是有效观测的采样分辨率缺口：直线段上横间距中线之间的细障碍物（横向尺度 < 0.47 m）不被任何 beam 命中，直到碰撞传感器接触才停止。生产 reposition 速度上限极低（实测配置 0.12/0.15 m/s），接触后果有界。
4. **已由源码与离线测试证明的结论**：调用顺序、fail-closed 判定语义（缺观测/过期/异常/超时/无效 pose 均 UNKNOWN/ERROR）、停止后的控制流生命周期（不 apply、brake_to_stop、非 recoverable、不提交下一 phase permit）、Kernel 授权链不变、既有常量不变。
5. **缺少真实运行证据的结论**：真实 CARLA 中逐 tick 检查的实际执行、66 次 RPC 的真实时延与 1.0s 总超时的相互作用、`cast_ray` 是否会命中自车、真实命中点与 sweep 预测的一致性、`brake_to_stop` 后车辆实际静止与 handler/Host/Bridge 终态。全部标记 NOT_VERIFIED。
6. **是否阻止后续真实运行：无单项问题构成阻止。** 但 `READY_FOR_REAL_EXECUTION = NOT_VERIFIED`：真实运行授权评估前应先裁决 P2-1 是否需要加密 corridor 采样，并在首次授权只读/运动运行中实测 §6 所列未知项。

---

## 2. 评审范围与实际检查文件

本轮只检查 CAP-31 直接修改/新增/依赖的内容。实际读取（全部为只读）：

| 文件 | 方式 |
|---|---|
| `artifacts/cap-18-03-08-31/restaging_dynamic_safety_report.md` | 通读（DeepSeek 报告，仅作为待验证声明清单） |
| `src/vln/carla/reposition_safety.py`（新增，1314 行） | 通读全部源码 |
| `scripts/carla_cap07b03_align.py`（6621 行） | 精读 `_drive_reposition_phase`（:2610-3180）、`execute_reposition_plan`（:1854-2530）、`_run_lateral_correction`（:3302-3430）、`_state`（:338）、全部 7 处 `apply_control` 调用点；git diff hunk 逐一定位 |
| `tests/vln/test_cap18_03_08_31_restaging_dynamic_safety.py`（新增，1440 行） | 通读全部 34 项测试与 fixture |
| `tests/vln/test_cap16_02_03_02a02_steering_telemetry.py` | git diff 逐行核对（仅 +9 行增量） |
| `scripts/carla_parking_nav.py` | `Session.ray_hit/ray/floor_at/brake_to_stop`（:301-338）、`VEHICLE_BP/FIXED_DT` |
| `src/vln/carla/route_control.py` | `pure_pursuit_command`、`forward_safety_verdict`、`MAX_STEER_EFF/WHEELBASE/MAX_GROUND_Z/STEER_COMMAND_LIMIT` |
| `src/vln/carla/reposition_control.py` | `reposition_phase_command`、速度上限、steer 符号注释（:274-277） |
| `src/vln/carla/parking_verdict.py` | `PARKING_FOOTPRINT` 生产值 |
| `src/vln/parking/entry.py` | `EntryTolerances` 阈值 |
| 真实历史工件（仅用于接口语义与几何基准，非 CAP-31 证据） | `artifacts/cap-18-03-08-27/runs/run-01/`（kernel_bridge_transactions、alignment result、ground_probes、ego z） |

修改时间戳核验（`stat`）：CAP-31 触碰的文件仅 4 个，mtime 全部落在 2026-12-15 18:23–18:28：`reposition_safety.py`（新）、`carla_cap07b03_align.py`、`test_cap16_02_03_02a02_steering_telemetry.py`、`test_cap18_03_08_31_restaging_dynamic_safety.py`（新）。`runtime_host/kernel_host.cpp` 与 `Agent-Kernel/src/runtime_integration/runtime_public_api_adapter.cpp` mtime 均为 2026-12-03，早于 CAP-31 12 天，属既有 dirty 状态。`carla_parking_nav.py`（10-27）、`route_control.py`（12-02）、`carla_vln_navigate.py`（12-10）、`entry.py`（12-04）均未被 CAP-31 触碰。

---

## 3. CAP-31 原始运行数据与工件检索结果

强制检索步骤已执行，结果如下：

- `artifacts/cap-18-03-08-31/` 目录仅含 **1 个文件**：`restaging_dynamic_safety_report.md`（DeepSeek 自述汇总）。**无任何运行日志、tick 记录、raycast 原始数据、collision sensor 记录、录屏或状态快照。**
- 全仓库 `grep -rl "dynamic_safety" artifacts/` 唯一命中即上述报告文件本身。
- 全仓库检索 `"dynamic_safety_stop"` 的 JSON/JSONL/log 记录：**0 条**。
- `git log` 无新提交（HEAD 仍为 62864eb，与会话开始时一致）；无新运行目录。

**结论：本轮不存在任何 CAP-31 真实 CARLA 运行数据。** DeepSeek 报告中"未启动 CARLA 真实运动"的自述与工件检索结果一致。

---

## 4. 是否存在本轮真实 CARLA 运行数据

**不存在。**（判定依据见 §3。）

---

## 5. 真实执行过程重建

**不适用**——无 CAP-31 真实运行过程可重建。

为核实实现所依赖的真实环境语义（不作为 CAP-31 证据，仅作接口基准），读取了 2026-12-10 的真实运行 `artifacts/cap-18-03-08-27/runs/run-01/`：

- ego transform z 实测 5.785–5.7908；`ground_probes` 实测 `floor_z = 5.801`；既有 preflight 探针 origin z = ego z + 0.35（6.141），与 `SAFETY_RAY_Z_OFFSET` 约定一致。
- 由此推得（离线推导，标注为非 CAP-31 实测）：新检查三层 ray 高度（ego z + 0.35/0.80/1.25）在本场景约位于地面以上 **0.34 / 0.79 / 1.24 m**——覆盖车体主要碰撞高度带（该结论本身仍待真实运行确认命中行为）。
- 生产 reposition 速度上限（真实工件 `alignment/result.json`）：forward 0.12 m/s、reverse 0.15 m/s；FIXED_DT = 0.05 s → 每 tick 位移 ≤ 7.5 mm，制动距离远小于 1.0 m 检查包络。

---

## 6. 无法验证的实际运行行为（因无本轮真实数据）

以下全部标记 **NOT_VERIFIED**，不以离线测试替代：

1. 逐 tick 动态检查在真实 CARLA 同步模式下的实际执行（63 ray + 3 ground 观测是否每 tick 真实发生并返回有效数据）。
2. 66 次顺序 RPC 的真实时延：总超时 1.0 s 与 `max_observation_age_s=1.5 s` 在真实 RPC 时延下的相互作用（若平均单次 RPC > ~15 ms，每 tick 将超时/过期 → ERROR/UNKNOWN → Restaging 被完全阻断；方向是 fail-safe，但功能性影响未实测）。
3. `world.cast_ray` 是否命中自车：radial origin 距真实 hull 最近仅 **1.04 cm**（§8 复算），若发生自命中将每 tick BLOCKED（fail-safe 方向，但会瘫痪 Restaging）。
4. 真实 `cast_ray` 返回元素类型（`LabelledPoint` vs `Vector3D`）在本部署版本上的实际行为（代码两种都兼容，但未实测）。
5. 真实障碍物动态出现后系统在接触前停车的证据。
6. `brake_to_stop` 后车辆实际静止（其内部判停阈值 0.2 m/s 低于 post-state 判停阈值 0.05 m/s，`stop_verified` 可能为 false）以及 handler transaction / Host / Bridge 的真实终态。
7. 观测时戳在真实时钟域的 freshness 表现。

---

## 7. 实际源码修改与执行调用链

### 7.1 实际修改范围（与 DeepSeek 声明一致）

1. `src/vln/carla/reposition_safety.py` **新增**（1314 行）：probe plan 构建（footprint/16 radial×3 高度/5 corridor×3 高度/3 ground/恒曲率 sweep）、观测采集（`check_reposition_dynamic_safety`）、fail-closed 判定（`evaluate_dynamic_safety`）。该模块只调用 `session.ray_hit`/`session.floor_at`（只读观测），**不含任何 `apply_control`/`session.tick`/Kernel 调用**（已通读核实）。
2. `scripts/carla_cap07b03_align.py`：git diff 中属于 CAP-31 的 hunk 仅 3 处——(a) `+from vln.carla import reposition_safety`（import hunk 内其余 import 增量系先前 dirty 工作来自 CAP-30）；(b) `_drive_reposition_phase` 内 +111 行（动态检查 + `dynamic_safety_stop` 记录，现 :2778-2851）；(c) 正常 tick record 中 +1 行 `"dynamic_safety": dynamic_safety_summary`（现 :2923）。
3. `tests/vln/test_cap16_02_03_02a02_steering_telemetry.py`：diff 仅 +9 行，为共享 `_TickSession` 增加 `ray_hit`（恒 None）/`ray`（恒 None）/`floor_at`（恒 5.8），纯增量，未削弱任何既有断言。
4. `tests/vln/test_cap18_03_08_31_restaging_dynamic_safety.py` **新增**（34 项测试）。

### 7.2 调用顺序（源码逐行核实，非引用报告）

`_drive_reposition_phase` 每 tick 循环（scripts/carla_cap07b03_align.py:2702-3000）：

```
wall-clock 检查 → _state 读取 → 路径投影 → collision / route_deviation(0.50) /
boundary_clearance / 静态 obstacle_clearance（全部原样保留）
→ reposition_phase_command(...)
→ if command.done: break（无运动，不 apply）
→ [CAP-31 新增 :2778-2795] check_reposition_dynamic_safety(...)
     （异常被捕获并转换为 ERROR dynamic_safety_check_exception，:2796-2816）
→ if not dynamic_safety.ok: safety_stop=True; 记录 dynamic_safety_stop;
   break（:2817-2851）——本 tick 不调用 ego.apply_control，不调用 session.tick
→ [仅 CLEAR] command_submission_ns → ego.apply_control(...)（:2882-2890）
→ session.tick() → 记录（含 dynamic_safety 摘要）→ endpoint 判定
```

关键控制流问题逐项核实结果：

- **每个运动 tick 都重新检查**：循环体内每 tick 重新构建 plan 并采集观测，无任何缓存/跨 tick 复用（`check_reposition_dynamic_safety` 每次调用新建 plan；集成测试以 `ray_calls == 63×2`、`floor_calls == 3×2` 与事件顺序断言验证）。
- **无先提交后检查的分支**：`apply_control` 在此函数内唯一一处（:2883），位于检查之后；循环异常出口（:3001-3003）置 `safety_stop` 后 break，不会继续执行。
- **两条进入该函数的调用分支均覆盖**：`execute_reposition_plan`（:1984，经 Kernel permit handler `_handle`）与 `_run_lateral_correction`（:3396，经 `_handle_lateral`），均经 `bridge.register_permit` + `host_client.send` 授权链。
- **无其他 Restaging reposition 运动路径绕过检查**：本文件其余 6 处 `apply_control` 分别为静止保持/制动工具（:397 `_hold_and_sample`、:5624 恢复位）与 `_drive_alignment_phase`（:586/:714/:835/:863，见 §13 P3-3 范围说明）。`carla_parking_nav.brake_to_stop`（:331）为既有停止路径，保持原样。

### 7.3 判定优先级与 fail-closed（源码核实）

`evaluate_dynamic_safety`（reposition_safety.py:597-1020）：`ERROR > UNKNOWN > BLOCKED > CLEAR`；仅 `CLEAR` 时 `ok=True`。逐项核验：

- 预期 beam 缺观测 → UNKNOWN `observation_missing`（:654-656）；观测多余 ray_id 被忽略、重复 → ERROR（:640-646）。
- status ≠ OK → ERROR `raycast_error`；缺/非有限时间戳 → ERROR；未来时戳/早于 probe start → UNKNOWN；age > max → UNKNOWN `observation_stale`（:652-705）。
- hit 为 None → 仅在全部观测完整有效时计入 completed（合法"无命中"，:706-709）；非 3 元有限 hit → ERROR `ray_invalid_hit`；hit 偏离 beam 线段 > 0.05 m → ERROR `ray_hit_off_beam`（:710-741）。
- ground：None（洞）→ BLOCKED `ground_missing`；> MAX_GROUND_Z → BLOCKED `ground_too_high`；缺失 → UNKNOWN；异常/非有限 → ERROR（:764-852）。
- 采集层：session API 不可调用 → ERROR（不发射任何 ray，:1098-1129）；无效 pose/footprint/command → UNKNOWN `invalid_safety_inputs`（0 次 ray 调用，测试断言 `ray_calls == 0`）；单次调用超时或总 deadline（1.0 s）超限 → 后续全部标 ERROR `probe_timeout`（fail-closed，:1131-1247）。
- 时钟域：started/captured/deadline/now 全部来自同一 `monotonic_clock`（默认 `time.monotonic`）；age 以采集完成时刻计算；在采集层内 66 次观测总耗时受 1.0 s deadline 约束，因此正常完成路径 age ≤ ~1.0 s < 1.5 s，freshness 自洽。
- 既有 `forward_safety_verdict`（route_control.py:275-316）语义对照：`min_hit_m < stop_distance_m` 严格小于、None/超限地面判 blocked——新模块规则与其一致（阈值相等不阻塞，离线复算验证：0.20−1e-6 → BLOCKED，0.20 → CLEAR）。
- evaluator 自身异常被 `check_reposition_dynamic_safety` 捕获 → ERROR `safety_evaluator_error`（:1290-1304）。

**未发现任何"缺观测/异常/超时/过期被判 CLEAR"的路径。**

---

## 8. 动态探测几何与 footprint/sweep 独立复算

以下数值为本评审用生产源码独立重算（离线推导），非转抄报告。

### 8.1 计数与布局

- beams = 16 radial × 3 高度 + 5 corridor × 3 高度 = 48 + 15 = **63**；grounds = **3**；sweep poses = **5**（`steps=ceil(1.0/0.25)=4`，距离 0/0.25/0.50/0.75/1.0 m）。
- radial 方向间隔恒 **22.5°**（复算 gap 集合 = {22.5}），世界系固定角度。
- corridor 横向偏移 = (−0.94, −0.47, 0, +0.47, +0.94) m，间距 **0.47 m**，起点在前/后保险杠（±half_length）沿 travel 方向外推 0.02 m，方向 = 实际运动方向。

### 8.2 footprint

- 生产值实测：`PARKING_FOOTPRINT = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)`（src/vln/carla/parking_verdict.py:80）。DeepSeek 报告写 "half_width=0.9405" **与生产值不符**（0.9405 是 charger bbox 半宽，见测试 fixture 与真实几何数据）；实际采用 0.94，比真实 bbox 窄 0.5 mm，影响可忽略（见 §13 P3-1）。
- ray origin 至**真实 hull**（半宽 0.9405）的最小距离复算：radial **1.04 cm**、corridor **2.0 cm**，均为正值 → 几何上起点在车体外（自碰撞风险仍属 §6 NOT_VERIFIED 的真实行为问题）。

### 8.3 sweep 预测

- `wheel_angle = clamp(steer × MAX_STEER_EFF, ±MAX_STEER_EFF)`；生产 steer 命令 ∈ [−0.9, 0.9]（STEER_COMMAND_LIMIT，route_control），故实际 wheel ≤ 40.5°——sweep 在极限命令下略高估曲率（保守方向正确）。
- **曲率符号**：`kappa = sign × tan(wheel)/WHEELBASE`（sign=−1 倒挡）。该符号约定与生产 Pure Pursuit（`delta = atan2(2·L·sin α, ld)`，`steer = delta/MAX_STEER_EFF`，steer 直接传入 `carla.VehicleControl`）以及 `reposition_control.py:274-277` 记录的 run-08 真实经验（"倒挡无需翻转符号"）一致；倒挡 sweep yaw 变化复算 = −7.91°/1 m（steer=0.5），符合自行车模型。**符号一致性成立。**
- 最大曲率 kappa = tan(40.5°)/3.0 = 0.2847 1/m，1 m horizon 内 yaw 变化 16.31°，sweep pose 间隔 4.08°；相邻 sweep pose 弦弧偏差 ≈ 2 mm，远小于 0.20 m clearance——**离散 sweep 采样误差可忽略**。
- `command.done` 后不再有 sweep 需求；cusp 处方向由本 tick `command.reverse` 立即切换，plan 每 tick 重建，无方向残留。
- **horizon ≠ 制动能力**：生产 reposition 速度上限 0.12/0.15 m/s（真实工件实测），每 tick ≤ 7.5 mm，制动距离 cm 级 ≪ 1.0 m corridor 包络——在本生产参数下 1 m horizon 提供足量制动裕度；该结论依赖速度上限不变。

### 8.4 hit point clearance

- 点到 footprint 距离：局部坐标 `qx = max(|lx|−half_length, 0)`、`qy = max(|ly|−half_width, 0)`、`hypot(qx,qy)`，标准点到矩形距离，对当前 pose 与全部 5 个 sweep pose 取最小（含当前位姿）——**单 hit 点距离是真实障碍物-车体距离的上界**（命中点在障碍物表面），不会低估 violation；只会因采样缺失而高估 clearance（归入 §13 P2-1 采样问题）。
- leading 参考点 = 中心 + travel×(half_length+front_margin) = 2.803 m，与既有 nav01b 前探点（extent.x + FRONT_MARGIN）结构一致；forward/reverse 参考点随 travel 自动翻转（复算：reverse corridor origin 局部 x = −2.523、ground0 局部 x = −3.19，均正确落在运动方向）。
- stop_distance 比较严格 `<`（1.0−1e-4 → BLOCKED；恰 1.0 → CLEAR）；clearance 比较严格 `< 0.20 − 1e-9`（0.1999990 → BLOCKED；恰 0.20 → CLEAR）——与既有"等于阈值不阻塞"语义一致。
- ground probe 位于 leading 弧上 2.837/3.305/3.506 m（= half_length+front_margin+0.5/1.5/2.5），probe 从 z=7.0 打到 4.8，命中真实地面 5.8（历史数据验证 probe 设计），None/超 5.95 判 BLOCKED。

### 8.5 覆盖布局的系统性盲带（P2-1 核心证据）

用生产 `build_safety_probe_plan` + `evaluate_dynamic_safety` 直接复算：位于 leading edge 前方 0.5 m、横向偏移 ±0.235 / ±0.705 m（即 corridor 相邻射线**中间**）的点，**没有任何 beam 携带该点**（16 条世界固定角度的 radial ray 与 5 条车体固定偏移的 corridor ray 均不经过）；而横向恰在 0 / ±0.47 / ±0.94 的点 → BLOCKED。直线运动中障碍物相对 travel 线的横向偏移不变，因此该盲带在直线段**持续存在**，不随 tick 推进自愈。详见 §13 P2-1。

---

## 9. CLEAR/BLOCKED/UNKNOWN/ERROR 判定审查结论

见 §7.3。补充评审问项回答：

1. `None` hit 的合法含义 = 该 beam 线段上无碰撞体，且仅在全部 63 观测完整有效时允许 CLEAR。
2. 空 hit list（`hits[0] if hits else None` → None）= 有效无命中；raycast 异常 = ERROR——严格区分（session.ray_hit 既有封装，未改动）。
3. `floor_at` None → BLOCKED `ground_missing`（fail-closed，不区分"洞"与 API 异常——异常路径已被 try/except 分流为 ERROR，语义成立）。
4. 观测时间戳来自采集时真实 `monotonic` 时刻（每次调用后立即采样）。
5. 全部时戳同一 monotonic 时钟域。
6. 首末观测年龄差受总 deadline 1.0 s 约束 < 1.5 s freshness 上限——正常路径不会因顺序执行而 stale。
7. 单次 1 s 与总 1 s 双重超时均已实现（`captured - call_started > timeout or captured > deadline` + 循环头 deadline 检查）；阻塞型 RPC 仍无法中断（既有 Host/Bridge 超时兜底，未新增绕行通道）——与披露一致。
8. `max_observation_age_s=1.5`：在采集层内被 1.0 s deadline 实质约束，66 个观测全部新鲜；仅在直接调用 `evaluate_dynamic_safety` 的路径下 1.5 s 才是活跃约束。

---

## 10. 动态失败后的停止与 handler 生命周期审查

逐环节源码追踪（scripts/carla_cap07b03_align.py）：

1. 非 CLEAR 在当前控制提交前被识别（:2817，位于 :2883 apply 之前）。
2. 本 tick 不调用 `ego.apply_control`（break 于 :2851）。
3. 本 tick 不通过 `session.tick()` 推进运动（同上）。
4. `brake_to_stop(ego, max_ticks=100)`（:3008）沿用既有实现（carla_parking_nav.py:331-338：brake=1、steer=0、tick 至 <0.2 m/s 再 5 tick），位于同一已授权 handler 内。
5. 停止效果：`post=_state` 复读速度，`stopped = speed < 0.05`（:3024）独立验证；`stop_verified` 如实记录。注意 `brake_to_stop` 内部阈值 0.2 宽于 0.05——若 5 个额外 tick 后仍 ≥0.05，`stopped=False` 被如实上报（不伪造静止）。
6. `phase_success` 要求 `not safety_stop and stopped and stop_reason ∈ {phase_endpoint, distance_limit}`（:3033-3040）——动态失败不可能被标记成功。
7. `recoverable` 各分支均要求 `not safety_stop`（terminal_miss/terminal_heading_miss）或 `stop_reason=="route_deviation"`（:3046-3073）——`dynamic_safety_*` 不可能进入 recoverable。
8. executor 侧（:2247-2268）recoverable 分类再次独立排除 `safety_stop=true`；`execution.get("safety_stop") → _failure("path_acquisition_safety_stop:...", failure_class="safety_stop")`（:2498-2502）——**不注册/发送下一 phase permit**（集成测试以 `host.requests == 1` 验证）。
9. 无异步控制队列：每 tick `apply_control` 后立即 `session.tick()`；动态失败时上一 tick 已完成，在途命令不存在。被阻断 tick 的命令从未进入 CARLA。
10. `parking_completed` 仍只由 CompletionGate 产生，动态失败路径不经过（源码结构未变）。
11. 失败分类不被降级：`stop_reason = "dynamic_safety_<status>:<reason>"` 且 `stop_class="safety_stop"`、`failure_class="safety_stop"` 全链路保留。

评审基准中"当前命令未提交 / 停止请求已发出 / 停止动作已完成 / 车辆实际静止 / Kernel-Host-Bridge 确认终止"五个层次的区分：前两层由源码与离线测试证明；后三层**无本轮真实证据**（NOT_VERIFIED，见 §6 第 6 条）。

---

## 11. 新增测试有效性审查

通读全部 34 项测试（非仅 pytest 汇总）。独立复跑结果：**34 passed（0.66s）**；相关回归（telemetry 24 + CAP-30/24/23/08/28/29 61 + restage lifecycle/entry-aware 38）全部通过；DeepSeek 声明的"34 passed / 24 passed"复现，其"95 passed"为不同文件组合（本评审组合为 85+38，无失败）。

五项重点测试逐项核实：

- `test_drive_reposition_every_tick_checks_and_new_obstacle_stops_before_apply`：驱动**真实** `_drive_reposition_phase`（经 `_load_script` 加载生产脚本），fake session 用几何 ray-circle 求交（非固定返回值）；事件序列断言 `dynamic_check_end < apply < tick`、第二次 check start 后无任何 apply、`ray_calls == 63×2`、`floor_calls == 3×2`。**真实验证了逐 tick 顺序与"新障碍出现即停"**。限制：fake ego 为恒速平移，不代表真实车辆动力学；`brake_to_stop` 被替换为置零速度的 lambda——只能证明调用链，不能证明实际停止。
- `test_reverse_cusp_invalid_observation_stops_without_command`：REVERSE phase 首tick raycast 抛异常 → ERROR → `ego.controls == []`。证明异常 fail-closed 进入停止路径。
- `test_executor_dynamic_stop_sends_no_next_phase_permit_or_control`：真实 `execute_reposition_plan` + fake bridge/host（handler 真实执行）→ `failure_class == "safety_stop"`、`host.requests == 1`、`bridge.transactions == 1`、无下一 phase 控制。**证明 executor 停止生命周期**（在 fake transport 语义内）。
- `test_dynamic_check_clear_continues_existing_control_chain`：check 次数 == apply 次数、全部 record 为 CLEAR、`status == "completed"`——证明 CLEAR 不改变既有执行链。
- `test_existing_safety_thresholds_are_unchanged`：import 真实常量（MAX_STEER_EFF=45°、obstacle_clearance 0.20、route_deviation 0.50、boundary 0.05、budget 15.0、telemetry TTL 1800）+ 正则读取生产源文件（PARKING_STOP_DISTANCE_M=1.0、SAFETY_RAY_Z_OFFSET=0.35、FLOOR_PROBE_Z=7.0）——**独立于测试 fixture**。缺口：未断言 `MAX_GROUND_Z=5.95` 与 7.0 probe distance 常量本身（本评审已另行核实二者未被改动）。

fake 与真实 CARLA 语义差异（如实界定）：fake ray 为解析圆求交、fake floor 恒 5.8、fake 时戳由受控时钟给出——能证明判定逻辑与调用顺序，不能证明真实 RPC 行为、自碰撞、时延分布（§6）。未发现"因 fixture 默认无障碍而掩盖误命中/漏检"的情形——盲带问题（P2-1）正是本评审绕开测试套件、直接对生产几何函数复算发现的。

---

## 12. Kernel 唯一执行权与既有阈值保护审查

### 12.1 Kernel 执行权

- `git status`/mtime 核验：CAP-31 时间窗（12-15 18:23–18:28）内未触碰 `Agent-Kernel/**`、`runtime_host/**`（二者 mtime 2026-12-03，属既有 dirty/untracked 状态）；无新提交。
- `reposition_safety.py` 无任何 Kernel/permit/control 接口，仅 `session.ray_hit`/`floor_at` 只读观测。
- 动态检查位于既有 `_drive_reposition_phase` 内部，即既有 Kernel permit → Host → bridge handler → transaction 链内；未新增授权、通道或绕行。既有 unresolved lifecycle（`handler_terminated`/`stop_verified`）代码未改动。
- 工作区既有 dirty/untracked 文件未被清理或重置（本评审全程只读）。

### 12.2 既有阈值

被 CAP-31 触碰的文件中无任何生产常量改动；`carla_vln_navigate.py`、`route_control.py`、`entry.py`、`entry_reachability.py`、`carla_parking_nav.py` 均不在 CAP-31 修改集内。45° steering、0.20 m preview clearance、1800 s TTL、1.0 m PARKING_STOP_DISTANCE_M、7.0 m probe distance、MAX_GROUND_Z=5.95、既有 route deviation 0.50 / boundary / collision / wall-clock / 静态 obstacle 检查全部保持原样（源码位置逐一核实）。

新逻辑未以不同参数语义削弱既有约束：`stop_distance_m` 与 `obstacle_clearance_m` 直接引用生产常量/配置（carla_cap07b03_align.py:2786-2791），比较语义（严格 <）与既有 `forward_safety_verdict` 一致；动态检查是在既有静态检查**之后追加**的额外闸门，不替换。

---

## 13. Findings（P0–P3）

### P2-1 corridor 射线中线间盲带：直线段上细障碍物系统性漏检（至碰撞传感器接触才停）

- **位置**：`src/vln/carla/reposition_safety.py:99`（`DEFAULT_CORRIDOR_LATERAL_FRACTIONS = (-1.0, -0.5, 0.0, 0.5, 1.0)`）及 :445-466（corridor beam 构建）；判定依赖有效 hit（:870-936），无 hit 即无 violation。
- **证据**（本评审独立复算，使用生产函数）：leading edge 前方 0.5 m、横向 ±0.235 / ±0.705 m 的点不被 63 条 beam 中任何一条携带（radial 为世界固定 22.5° 角度线，corridor 为车体固定 ±0.47 m 间距平行线）；而横向恰在 0/±0.47/±0.94 → BLOCKED。横向盲带为连续区间 (0,0.47)、(0.47,0.94) 及镜像（合计约 1.88 m 车宽内 4 条 0.47 m 盲带）。直线段上该相对偏移不随 tick 变化，盲带**不自愈**。
- **触发条件**：厚度/横向尺度 < 0.47 m 的动态或未建模障碍物（立柱、锥桶、行人等），位于运动方向 leading corridor 内且横向偏移落在盲带中。
- **影响**：动态检查输出 CLEAR（数据有效、判定正确，属采样分辨率缺口），车辆继续运动直至 collision sensor 接触触发 `safety_stop`。生产 reposition 速度上限 0.12/0.15 m/s（真实工件实测），接触为低速接触且随后不可恢复失败——后果有界；宽障碍物（墙、车辆、货架）仍会被多条 beam 命中提前停车。
- **对报告披露的修正**：DeepSeek 披露为"极小物体若恰好落在相邻 ray 之间可能未被命中"——低估了缺口（不是"恰好"的稀有事件，而是所有横向尺度 < 0.47 m 且不在 5 条射线上的障碍物的必然结果）。报告同时自评 `DYNAMIC_SAFETY_COVERAGE_COMPLETE = NO`，方向诚实，但量化不准确。
- **不升级为 P1 的理由**：不产生错误数据型误 CLEAR；后果受极低生产速度 + collision sensor 兜底 + 宽障碍物可检出的三重约束；属已披露类限制的量化修正。但**真实运行授权评估前应裁决是否加密 corridor 采样**。
- **最小修复建议**：corridor fractions 改为 9 条（±0.94/±0.705/±0.47/±0.235/0，间距 0.235 m，beams 增至 78）；或每 tick 在盲带内交替偏置射线（相位抖动使盲带逐 tick 移动）；代价为每 tick RPC 数上升 ~24%（与 §6 第 2 条时延风险联动评估）。

### P3-1 报告事实性偏差（不阻断）

- footprint half_width：报告称 0.9405，生产实为 **0.94**（parking_verdict.py:80；0.9405 是 charger bbox 半宽）。
- 高度带描述："low/body/above-roof bands"不准确：以真实数据（ego z≈5.79、地面 5.801）推算三层约在地面以上 0.34/0.79/1.24 m——覆盖车体碰撞高度带良好，但 1.24 m 低于 roof（≈1.5 m），"above-roof"措辞错误；地面至 0.34 m 之间的极低障碍（路缘）依赖最低层与 ground probe，未完全覆盖。

### P3-2 真实环境行为未知项（NOT_VERIFIED，非缺陷）

见 §6 全部 7 条。其中两项值得在首次授权运行前重点观测：(a) origin 距真实 hull 最近仅 1.04 cm 时的自命中行为（若发生则每 tick BLOCKED，Restaging 瘫痪——fail-safe 方向）；(b) 66 次 RPC/tick 的时延分布对 1.0 s 总 deadline 的裕度。

### P3-3 范围边界：Restaging 内 post-reposition Alignment corrective phases 无逐 tick 动态检查

`_drive_alignment_phase`（:586-863 区间）仍为每轮 preflight + 既有检查，无本轮动态检查。DeepSeek 已如实披露为本轮任务范围之外；若"Restaging 执行路径"需覆盖 corrective Alignment，需单独扩展并评审。本评审确认其余 Restaging reposition 运动路径（含 `_run_lateral_correction`）无绕过。

### P3-4 测试缺口（不阻断）

- 无 0.20 m clearance 恰好边界测试（本评审已独立验证边界语义正确）。
- `test_existing_safety_thresholds_are_unchanged` 未直接断言 MAX_GROUND_Z=5.95 与 7.0 probe distance。
- 集成 harness 以置零速度 lambda 替代真实 `brake_to_stop`，不能离线证明实际停止效果（本质性离线限制）。
- fake 障碍为小圆（r=0.015–0.03 m）解析求交，非完整 CARLA actor 碰撞语义。

---

## 14. 独立状态判定表

| 状态 | 判定 | 依据摘要 |
|---|---|---|
| IMPLEMENTATION_COMPLETE | **PASS** | 4 文件改动与任务规格一致；检查位于指定位置；两调用分支全覆盖 |
| EXECUTION_ORDER_CORRECT | **PASS** | 源码逐行：done→check→apply 顺序；无缓存；无先提交后检查分支；集成测试以事件序与 63×2 ray 计数证明（fake 环境内） |
| FAIL_CLOSED_CORRECT | **PASS** | 缺观测/过期/未来/异常/超时/无效 hit/无效 pose/API 缺失全部 UNKNOWN/ERROR；优先级 ERROR>UNKNOWN>BLOCKED>CLEAR；仅 CLEAR ok=True（离线全路径核实） |
| STOP_LIFECYCLE_CORRECT | **PARTIAL** | 控制流生命周期（不 apply、brake_to_stop、非 recoverable、无下一 permit、safety_stop 分类）离线证明充分；车辆实际静止与 Kernel/Host/Bridge 真实终态无本轮证据 |
| KERNEL_AUTHORITY_PRESERVED | **PASS** | mtime/git 核验 Kernel 与 host 未触碰；模块无控制接口；检查在既有授权 handler 内 |
| EXISTING_SAFETY_CONSTRAINTS_PRESERVED | **PASS** | 全部生产常量与既有检查未改动；新检查为追加闸门，比较语义一致 |
| OFFLINE_TESTS_VALID | **PASS** | 34 项测试通读+复跑通过；驱动真实生产函数；边界/顺序/executor 行为有实际断言；限制如实列于 P3-4 |
| REAL_CARLA_RUNTIME_VERIFIED | **NOT_VERIFIED** | 无任何本轮真实运行数据（§3、§4、§6） |
| DYNAMIC_SAFETY_COVERAGE_COMPLETE | **FAIL** | 有限采样下存在系统性盲带（P2-1）与高度/距离/方向披露边界；与 DeepSeek 自评 NO 一致，量化修正后仍不完整 |
| READY_FOR_REAL_EXECUTION | **NOT_VERIFIED** | 无真实运行证据；P2-1 需先裁决；首次授权运行须实测 §6 未知项 |

---

## 15. 最终结论

1. **本轮任务已完成**：DeepSeek 按指定范围实现了 Restaging reposition 执行循环的逐 tick 动态环境安全检查，只有有效 `CLEAR` 允许当前运动指令提交，保留 Agent-Kernel 唯一执行权与全部既有阈值/安全约束。实现质量良好：fail-closed 语义完整、判定边界正确、曲率/方向/高度约定与生产一致、调用顺序无绕行。
2. **存在 1 项 P2**（corridor 中线间盲带，细障碍物在直线段漏检至接触）与 4 项 P3（报告数值/措辞偏差、真实环境未知项、Alignment corrective 范围边界、测试小缺口）。无 P0/P1。
3. **真实运行验证缺失是本评审最重要的保留项**：`REAL_CARLA_RUNTIME_VERIFIED = NOT_VERIFIED`。动态检查在真实 CARLA 中的每 tick 时延可行性、自碰撞行为、真实命中语义、停止效果与 handler 终态均未验证。本轮禁止真实运动，故此项不可在本轮闭合。
4. **是否具备进入后续真实运行授权评估的条件**：具备"提交评估"的条件（实现、离线验证、证据链完备），但本评审**不构成**真实运行授权。进入授权评估前建议：(a) 裁决 P2-1 是否加密 corridor 采样或以逐 tick 偏置消除静态盲带；(b) 首次授权运行安排为低速、可中断的受控场景，重点采集 §6 所列证据（RPC 时延、自命中、真实 BLOCKED 停车、stop_verified、handler 终态）。

本评审到此结束；未实施修复，未扩展至 CAP-30 或其他项目步骤。
