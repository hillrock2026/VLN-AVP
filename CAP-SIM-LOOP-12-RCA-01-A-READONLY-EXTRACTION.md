# CAP-SIM-LOOP-12-RCA-01-A — Read-only Evidence Extraction

> 目的：为 GLM-5.3 独立调查提供可复核的原始证据、独立复算结果与真实源码调用关系。
> 性质：只读调查（离线计算 + 源码阅读），未修改源码/测试/配置/Agent-Kernel，未执行车辆运动，未重跑 Reverse Calibration，未启动/停止任何服务。
> 生成时间：2026-12-18（本文件为仓库根目录新增的未跟踪文件）。

---

## 1. Repository baseline

- Repo: `/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- Branch: `cap-learn-04-trajectory-to-skill`
- HEAD: `62864eb7efc9ca3eb457d41a0916817017bab1f5`
- `git status --short`: 调查开始时已存在大量既有 dirty/untracked（约 491 条；含 `Agent-Kernel/`、`runtime_host/`、`src/vln/**`、`tests/**`、两个 LOOP evidence 目录等）。**保留原状，未清理、未 stash、未 restore、未 commit。**
- 本次调查期间唯一新增文件：本报告 `CAP-SIM-LOOP-12-RCA-01-A-READONLY-EXTRACTION.md`（开始前已确认不存在，未覆盖任何文件）。
- 服务只读状态快照（`ps -ef`）：
  - CARLA 0.10.0 `CarlaUnreal-Linux-Shipping`（PID 16644，`-carla-rpc-port=2000`，运行中）
  - Taichu server（PID 17261，`/home/gaosong/workspace/taichu_server/server.py`，运行中）
- 相关源码/evidence 文件来源：均为当前工作区文件；LOOP-11-05 证据 `run_meta.json` 记录 `git_head=62864eb7...`、LOOP-09 `alignment/result.json.git.head` 同为 `62864eb7...`。本报告引用的是当前工作区版本（含未提交的 untracked/modified 文件），不是历史 commit 快照。

---

## 2. Evidence inventory

### 2.1 LOOP-11-WP1-05 — `docs/evidence/cap-sim-loop-11-wp1-05/`

| 文件 | 作用 | 关键字段/备注 |
|---|---|---|
| `run_meta.json` | Run 元数据 | `run_id=cap-sim-loop-11-05`, `started_utc=2026-12-18T15:01:16.338048+00:00`, `finished_utc=15:01:20.018723+00:00`, `git_head=62864eb...`, `carla.map_name=Carla/Maps/UndergroundCarPark`, `spawn_pose=(-4.2,-11.7,6.7,yaw=-90)`, `authorization.explicit_user_authorization=true` |
| `protocol.json` | 声明式协议 | 5 steps: `rev_straight_00 (0.0)`, `rev_left_06 (0.6)`, `rev_right_06 (-0.6)`, `rev_left_09 (0.9)`, `rev_right_09 (-0.9)`, 均 `direction=REVERSE`, `speed_cap_mps=0.15`, `max_distance_m=0.1/0.15`, `max_abs_steering_command=0.9` |
| `preflight.json` | 前置检查 | `actors_before.actor_count=0`, `test_area.swept_area_clear=true`, `initial_state.speed_mps=0.0`, `vehicle_actor_id=416`, `start_preconditions.status=ALLOWED` |
| `vehicle_configuration.json` | 车辆配置 | `vehicle.dodge.charger`，`configuration_hash=50d2c480...`，`record_timing_contract` / `derived_analysis_contract` 定义了 command/response 配对语义 |
| `raw_transactions.json` | 5 个 motion transaction 原始记录 | 每项含 `request_id`, `handler_*`, `status=completed`, `vehicle.records`（稳态窗口 10/16/15/17/17 条）, `vehicle.raw_ticks`（16/25/25/23/23 条）, `vehicle.moved_m`, `stopped`, `stop_verification`, `operator_abort`, `collision_events_delta=0`, `guard_events=[]` |
| `raw_records.json` | 75 条原始 command-step 遥测 | 每条含 `step_index/tick_index`, `command_context`（pre_frame/pre_sim_time_s/pre_x/pre_y/pre_yaw/pre_speed）, `command_interval`（start/end frame/sim_time/interval_s/command_submission_monotonic_ns）, `response_state`（frame/sim_time/transform/velocity/angular_velocity/acceleration）, `control_state_readback`, `wheel_steer_raw`, `command`, `transaction`, `telemetry_health`, `evidence_window` |
| `reverse_evidence.json` | 75 条规范化 reverse evidence | `samples[].direction/gear_state/steering_command/vehicle_position/vehicle_yaw/vehicle_velocity/actual_displacement/actual_yaw_change/actual_curvature/tracking_error/command_feedback_pairing/evidence_provenance/evidence_freshness/sample_validity/invalidation_reason` |
| `reverse_analysis.json` | Reverse response analysis | `counts`, `steering_response.by_side`, `coverage`, `latency`, `repeatability`, `measurement_uncertainty`, `tracking_deviation`, `pairing_integrity`, `sample_records[75]`, `conclusions` |
| `reverse_qualification.json` | R2 qualification 输入/输出 | `status=REVERSE_QUALIFIED`, `qualified=true`, `execution_ready=false`, `reverse_execution_ready=false`, `staging_execution_ready=false`, `envelope`, `metadata` |
| `motion_ledger.json` | Motion ledger | 5 rows；每行 `verified_independent_motion=true`；`ledger_supports_all_verified_samples=true`；`identity_uniqueness_alone_used=false` |
| `run_summary.json` | Run 汇总 | `status=REVERSE_QUALIFICATION_PASSED`, `protocol_status=ALL_STEPS_COMPLETED`, `real_reverse_calibration=PERFORMED`, `motion_executed=true`, `qualification_status=REVERSE_QUALIFIED`, `motion_ledger_supports_verified_samples=true`, `transactions=5`, `step_results[5]`, `final_state`, `collision_events_snapshot=[]`, `non_claims[5]` |
| `reproduced_analysis/` | 从 `raw_transactions.json` 离线复现 | `reverse_analysis.json` 与顶层逐字节一致；`reverse_evidence.json` 仅 `evaluated_at_utc`/`evidence_freshness.checked_at_utc` 微秒差（75 samples 的 freshness status 均 `FRESH`）；`reverse_qualification.json` 仅 `metadata.evaluated_at_utc` 差，状态/qualified/reasons 相同；`motion_ledger.json` 仅一行 `record_signed_longitudinal_sum_m` 浮点末位差（`...869` vs `...866`） |

### 2.2 LOOP-09 — `docs/evidence/cap-sim-closed-loop-09-20261218-013417/`

| 文件 | 作用 | 关键字段/备注 |
|---|---|---|
| `result.json` | 全流程结果 | `run_id/session_id=cap-sim-loop-09-01`, `scenario_id=cap15_05_06_01a_w7_bay03_intent_consistent`, `started_utc=01:34:18.185231`, `finished_utc=01:53:44.900304`, `status=SAFE_STOP`, `task_outcome=SAFE_STOP`, `parking_completed=false`, `simulation_motion.transactions=3`, `episode_id=simg-67e2611011cdec58db862ca3` |
| `episode.json` | Episode 记录 | `simulation_motion_transactions=3`, `parking_completed=false`, `task_outcome=SAFE_STOP`, `simulation_provenance` |
| `live_parking_task.json` | 任务理解/候选 grounding | 236 个候选（`CANDIDATE_FOR_VERIFICATION=1`, `PENDING_CANDIDATE_GEOMETRY=81`, `PENDING_RUNTIME_EVIDENCE=4`, `EXCLUDED_CANDIDATE_STATUS=150`） |
| `live_scene_snapshot.json` | 场景快照 | `snapshot_id=ab03-scene-20261218T013419Z-f1782597`, `ego.actor_id=390`, `static_obstacles=2388`, `actors=17` |
| `approach/result.json` | Approach 结果 | `status=PASS`; transactions 3（见 `simulation_motion_transactions.json`：2 个 joint approach + 1 个 Alignment round） |
| `target_verification/result.json`, `entry_authorization.json` | 目标验证/Entry 授权 | `ok=true`, `decision=ENTRY_AUTHORIZED`, `created_at=01:43:59.783224` |
| `alignment/result.json` | Alignment 阶段完整结果 | `started_utc=01:43:59.813659`, `finished_utc=01:53:43.742153`, `status=PARTIAL`, `decision=SAFE_STOP`, `final_verification.stage=ALIGNMENT_COMPLETED`, `rounds=1`, `kernel_executions=1`, `entry_executed=false`, `parking_executed=false`, `stop_reason=entry_feasibility_unrecovered: no_forward_feasible_staging; ...` |
| `alignment/run.log` | Alignment 简要日志 | 同上起止时间/状态/错误摘要 |
| `alignment/alignment_rounds.json` / `result.json.rounds[0]` | Round 1 详细记录 | `route_arbitration.plan.phase=FORWARD_TO_STAGING`, length 0.15 m, `execution.moved_m=0.18610002686727342`, `stop_reason=overshoot`, `phase_success=false`, `safety_stop=false`, `collision_count=0`, `sim_seconds=2.2`, `terminal_feasibility.ok=true` |
| `alignment/alignment_state_initial.json` / `final.json` | 初始/终态测量 | 初态 `(-4.0344,-17.049,yaw=-88.8152)`, 终态 `(-4.0343,-17.2351,yaw=-88.959)`; 终态 `boundary_clearance_m=0.135`, `obstacle_clearance_m=1.867`, `standoff_m=0.5049`, `inside_allowed_region=true`, `reference_inside_bay=false` |
| `alignment/initial_entry_feasibility.json` / `entry_feasibility.json` / `result.json.initial_entry_feasibility` / `final_entry_feasibility` | Entry 起点可行性（116 candidates） | **四个文件/字段内容相同**；`ok=false`, `execution_ready=false`, `candidate_count=116`, `candidate_state_counts={INFEASIBLE:115, UNKNOWN:1}`, `reachability_counts={FEASIBLE_ACTUATOR:1, INFEASIBLE:115}`, `selected_candidate_id=null`, `selection_status=UNKNOWN`, `evidence_status=VALID`，`evidence_timestamp=01:47:03.795407`。该文件是 **round 1 之后的**可行性（用于 recovery 起点），不是 round 1 之前的 `entry_start_feasibility_initial` |
| `alignment/result.json.entry_start_feasibility_initial` | Alignment 起始位姿的 Entry 可行性 | `ok=false`, `execution_ready=false`, `candidate_count=116`, `selection_status=UNKNOWN`，14 条 reasons（preview_obstacle_clearance 0.061/0.059/0.0/...，与 round 后 0.11/0.106/... 不同） |
| `alignment/forward_staging_discovery.json` | **107 个 forward staging pose 的完整 disposition** | `status=NO_FORWARD_FEASIBLE_STAGING`, `poses_checked=107`, `executable_pose_count=0`, `selector_invocations=0`, `selector_source=ENTRY_ROUTE_SELECTORS`, `disposition_counts={REVERSE_UNMEASURED:99, REVERSE_REQUIRED:6, GEOMETRICALLY_INFEASIBLE:2}`, `candidates=[]`, `pose_dispositions[107]` |
| `alignment/entry_recovery.json` / `reposition.json` | Recovery/Reposition 阶段结果（两文件逐字节相同） | `enabled=true`, `max_attempts=2`, `attempts=[]`, `executed=false`, `ok=false`, `reason=no_forward_feasible_staging`, `evaluated_candidates[107]`, `unevaluated_candidates=[]`, `staging_search_bounds={domain_pose_count:107,poses_enumerated:107,max_selector_invocations:20,selector_invocations:0,uninvoked_pose_count:107,max_candidates:null}`, `steering_evidence`, `steering_evidence_validity_at_entry`, `evidence_deadline*`, `forward_staging_discovery`（嵌套副本） |
| `alignment/reposition_performance.json` + `.jsonl` | Candidate evaluator / selector trace | 157 records；`by_operation`: `route_geometry_audit` 136, `tracking_preview` 17, `generate_entry_candidates` 2, `entry_route_selector` 1, `production_route_builder` 1；`wall_start_utc` 首条 `01:50:07.006342`, 末条 `01:50:33.817733` |
| `alignment/reposition_cache_stats.json` | 确定性缓存统计 | `hits=42, misses=111`; `route_geometry_audit 41/95`, `tracking_preview 1/16` |
| `alignment/steering_calibration.json` | 阶段内 steering 校准 | `status=SKIPPED_SIMULATION_DEVELOPMENT`, `skipped=true`, `calibration_executed=false`, `simulation_development=true` |
| `alignment/alignment_authorization.json` | Alignment 授权 | `decision=ALIGNMENT_AUTHORIZED`, `consumed_at=01:44:00.031068`, `budget={max_rounds:4,max_phase_distance_m:1.3,max_total_distance_m:6.0,max_phase_sim_seconds:25.0,reverse_speed_cap_mps:0.15,forward_speed_cap_mps:0.12}`, `target_definition`（bay03 polygon, reference `(-4,-17.19)`, heading -90°, tolerances `boundary_clearance_m=0.1`, `obstacle_clearance_m=0.2`） |
| `approach/approach_endpoint_plan.json`, `approach/joint_execution_plan.json` | 选定的 joint staging/approach 计划 | `candidate_id=I_staging_s0.630_l+0.000_DUBINS_LSR_r3.30`, `endpoint_id=staging_s0.630_l+0.000`, staging pose `(-4.0,-17.11,-90°)`, start `(-4.2,-11.7013,-90°)` |
| `graph/*` | 场景/规划图/占用证据 | `validation.json ok=true`, `live_planner_result.json` 等（本次 STAGING 未被使用到） |
| `simulation_motion_transactions.json` | Simulated motion transactions | 3 笔：2 笔 approach（3.149 m、2.203 m），1 笔 Alignment round（0.1861 m，`stop_reason=overshoot`） |

---

## 3. LOOP-11-WP1-05 independent recalculation

### 3.1 Raw records → samples

- `raw_records.json` = `raw_transactions.json[*].vehicle.records` 串接，共 **75** 条。验证：`evidence` 中 `samples=75`, `extraction_audit.input_records=75`, `valid=75`, `invalid=0`, `insufficient_evidence=0`, `duplicate=0`, `out_of_order=0`, `mixed_direction=0`。
- 每条 record：`command_context.pre_sim_time_s` 为命令前时刻，`response_state.sim_time_s = pre_sim_time_s + 0.05`；`command_interval.interval_start_frame == pre_frame`，`interval_end_frame == response_state.frame`，frame 步长 1；75 条 `telemetry_health.status=HEALTHY`；`command.steer` 与 `control_state_readback.steer` 在 75/75 条完全相等（命令值分组：`0.0×10, 0.6×16, -0.6×15, 0.9×17, -0.9×17`）。`wheel_steer_raw.probes` 全部返回 `(0.0,0.0)`，且该字段标注 `evidence_level=UNKNOWN`、`unit=UNKNOWN`、`position_binding_verified=false`，**不能当作物理前轮角反馈**。
- `reverse_evidence.json` 75 条：`sample_validity=VALID` 75/75，`invalidation_reason=[]` 75/75，`direction=REVERSE` 75/75，`command_feedback_pairing.status=COMPLETE` 75/75，`evidence_freshness.status=FRESH` 75/75（顶层 run 的 `checked_at=15:01:20.018751`，age 0.054–1.044 s，TTL 1800 s；`reproduced_analysis` 的 checked_at 早 2.8e-5 s，仍全部 FRESH）。
- 每 maneuver 的样本窗：`rev_straight_00` 10 条；`rev_left_06` 16；`rev_right_06` 15；`rev_left_09` 17；`rev_right_09` 17（=75）。时间区间（sim time）：straight 16659.721447→16660.371447；left06 16660.721447→16661.821447；right06 16662.221447→16663.271447；left09 16663.621447→16664.621447；right09 16664.971447→16665.971447（每段 0.05 s cadence）。

### 3.2 Displacement — 必须区分两种口径

历史预期值来自 **完整 motion（handler 的 pre/post state，含 transient settling ticks）**，不是 75 条稳态 samples 的路径和。

| Maneuver | 历史预期 | `run_summary.step_results[].moved_m` | `raw_transactions[].vehicle.pre_state→post_state` 欧氏距离（独立复算） | 75-sample 稳态窗口 `raw_records` 路径和（逐 tick pre→post 距离累加） | 稳态窗口首 pre→末 post 欧氏距离 |
|---|---:|---:|---:|---:|---:|
| Straight (`0.0`) | 0.0832 m | 0.0831890106214838 | 0.0831890106214838 (diff 0.0) | 0.062649727 (10 条) | 0.076475 |
| Left 0.6 | 0.1365 m | 0.1365380563872853 | 0.1365380563872853 (diff 0.0) | 0.100755694 | 0.128486 |
| Right 0.6 | 0.1363 m | 0.1363395035685979 | 0.1363395035685979 (diff 0.0) | 0.095436773 | 0.123166 |
| Left 0.9 | 0.1342 m | 0.13422267616492842 | 0.13422267616492842 (diff 0.0) | 0.109155226 | 0.126173 |
| Right 0.9 | 0.1340 m | 0.13400225173692354 | 0.13400225173692354 (diff 0.0) | 0.109057584 | 0.126027 |
| **Total** | **0.6243 m** | **0.624291106**（5 项求和） | **0.624291106** | **0.477055004**（仅稳态窗口） | — |

- 原因：`run_summary` / `raw_transactions.vehicle.moved_m` 是全 motion 位移；`raw_records`/`reverse_evidence` 只收 `measurement_window` 内的 steady reverse 记录（每 maneuver `raw_ticks` 为 16/25/25/23/23，included_ticks 为 10/16/15/17/17，transient_ticks 为 6/9/10/6/6）。`moved_m` 与 pre/post 欧氏距离精确相等，历史值 0.6243 可核实为完整 motion 位移之和（0.624291）。
- 所有 5 个 motion `transaction_status=completed`, `stop_reason=distance_limit`, `stopped=true`, `stop_verification.confirmed=true`, `guard_event_count=0`, `guard_events=[]`, `collision_events_delta=0`, `operator_abort.abort_requested=false`；`final_state.speed=0.0`；session `DESTROYED`；`collision_events_snapshot=[]`。

### 3.3 Steering command、实际 steering feedback 与响应统计（独立复算）

- 字段语义：`command.steer` / `steering_command` 是 normalized CARLA `VehicleControl.steer`（positive=LEFT command，negative=RIGHT command）；`control_state_readback.steer` 只是提交控制回读，不是物理前轮角；`wheel_steer_raw` 为 UNKNOWN/未绑定，全部 0.0。真正的车辆响应只能从 yaw/curvature 测出。
- 独立复算（由 `reverse_evidence.samples`，按 maneuver 分组）：

| Maneuver | cmd | n | mean Δyaw/tick (deg) | stdev Δyaw/tick (deg) | mean curvature (1/m) | sum signed longitudinal (m) | sum per-tick distance (m) | max tracking abs diff |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| rev_straight_00 | 0.0 | 10 | +0.000001 | 0.000004 | -0.000002 | -0.062650 | 0.062650 | 0.0 |
| rev_left_06 | 0.6 | 16 | -0.044763 | 0.005504 | +0.125714 | -0.099093 | 0.100756 | 0.0 |
| rev_right_06 | -0.6 | 15 | +0.046032 | 0.002521 | -0.128420 | -0.093834 | 0.095437 | 0.0 |
| rev_left_09 | 0.9 | 17 | -0.106671 | 0.028801 | +0.324914 | -0.097504 | 0.109155 | 0.0 |
| rev_right_09 | -0.9 | 17 | +0.106632 | 0.028774 | -0.325077 | -0.097433 | 0.109058 | 0.0 |

- 响应方向：LEFT 33 条全部 `yaw_sign=NEGATIVE`, curvature 全为正（因 reverse: `curvature = delta_yaw_rad / signed_longitudinal_m`，两个负数相除为正）；RIGHT 32 条全部 `POSITIVE`, curvature 全为负；`steering_response.reverse_response_sign_source=MEASURED_FROM_VEHICLE_FEEDBACK`、`assumed_from_forward_model=false`。
- 侧别/bins：LEFT n=33（0.6/0.9 混合），RIGHT n=32（-0.6/-0.9），STRAIGHT n=10；`coverage.bins` = `0.00<=|s|<0.05`:10，`0.05<=|s|<0.15`:0，`0.15<=|s|<0.30`:0，`0.30<=|s|<0.50`:0，`0.50<=|s|<0.70`:31（L16/R15），`0.70<=|s|<=0.90`:34（L17/R17）。非零覆盖仅 2 个 bin（0.50–0.70、0.70–0.90）；0.05–0.50 三个 bin 未测。
- 0.6 vs 0.9 的实际响应并**非线性**：同一侧 0.9 的平均 |curvature| ≈ 0.325 vs 0.6 ≈ 0.127，约 **2.56×**，而 command 只增加 1.5×；0.9 的 within-motion Δyaw stdev ≈ 0.0288° vs 0.6 ≈ 0.0025–0.0055°。
- 重复性/离散（聚合统计）：LEFT/RIGHT curvature CV = 0.526127 / 0.512375（policy 上限 1.5）；relative CI95 = 0.179511 / 0.177529（上限 1.0）；cross-motion medians 的重复性统计来自 `reverse_qualification`（`repeatability_statistics_source=CROSS_MOTION_MEDIANS`）；`reverse_analysis.repeatability` 为样条层次统计（两条路径不同，均在 evidence 中）。
- 代码中**没有响应模型拟合**（无线性/多项式回归、无 per-bin 映射函数）：`reverse_response_analysis.py:1-10` 明确“不复用前向 steering-response sign model”，只做描述性统计（`_row_from_meta` 176-218, `analyze_reverse_evidence` 434-599）；`reverse_qualification.py` 也只有阈值判定与 envelope 描述（698-749, 1036-1202）。全仓 grep `fit/regression/polyfit` 在 reverse/steering_calibration/steering_response_analysis 无匹配。

### 3.4 Qualification 输入/输出与独立复算 gate

`reverse_qualification.json`：`status=REVERSE_QUALIFIED`, `qualified=true`, `reasons=[]`；但 `execution_ready=false`, `reverse_execution_ready=false`, `staging_execution_ready=false`（源码 `reverse_qualification.py:180-186, 193-195` 硬编码 False）；`envelope.status=MEASURED_SUBSET_ONLY`, `extrapolation_allowed=false`, `full_steering_envelope_claimed=false`, `unmeasured_steer_bins=[0.05-0.15,0.15-0.30,0.30-0.50]`；`observed_steer_ranges_by_side`: LEFT n=33 min 0.6 max 0.9 sign NEGATIVE，RIGHT n=32 min -0.9 max -0.6 sign POSITIVE。

Policy（`reverse_qualification.py:91-110`，evidence `metadata.policy`）逐项核实：

| Gate | 阈值 | 实测 | 结论 |
|---|---:|---:|---|
| min_valid_samples | 10 | 75 | PASS |
| min_samples_per_side | 5 | L33/R32 | PASS |
| min_samples_per_bin | 3 | covered bins 31/34；未覆盖 bins 0 | PASS（对已覆盖 bin） |
| min_independent_motions_per_side | 2 | L2/R2 | PASS（identity source 计数） |
| min_independent_motions_per_bin | 1 | 0.50–0.70: L/R 各1；0.70–0.90: L/R 各1 | PASS |
| min_covered_steer_bins | 2 | 2 (nonzero) | PASS |
| min_sign_consistency | 0.9 | 1.0 / 1.0 | PASS |
| min_response_discernible_sign_consistency | 0.6 | 1.0 / 1.0 | PASS |
| min_signal_yaw_change_deg | 0.01 | median abs 0.049431 / 0.04945 | PASS |
| max_curvature_cv | 1.5 | 0.526127 / 0.512375 | PASS |
| max_relative_uncertainty | 1.0 | 0.179511 / 0.177529 | PASS |
| max_tracking_error | 0.10 | 0.0 | PASS |
| require_bidirectional_steering | true | bidirectional=true | PASS |
| require_simulation_development | true | 全部 provenance simulation_development | PASS |

- **注意**：`metadata.maneuver_identity_boundary.motion_ledger_available=false`（`reverse_qualification.py:791` 初始值；`evaluate_reverse_qualification` 无 ledger 入参）。`motion_ledger.json` 是在同一 `analyze_reverse_calibration_transactions` 中**在 qualification 之后**由 `build_motion_ledger` 生成（`reverse_calibration_execution.py:1406-1415`），未回传给 qualification。外部 `run_summary.motion_ledger_supports_verified_samples=true` 与 ledger 5/5 verified 是独立结果，不能写成“R2 qualification 使用了 motion ledger”。
- 5 个独立 motion 来源（qualification `motion_source_identity`）：session/vehicle/maneuver/request key 各 1，ticks 10/16/15/17/17；`maneuver_id_synthesized=0`；`physical_independence_proven_by_identity=false`（qualification 自身明确声明身份唯一性不等同物理独立）。
- 资格证的时间有效性：`evaluated_at_utc=2026-12-18T15:01:20.018751+00:00`，TTL=1800 s（`evidence_ttl_s`），即该资格证的名义新鲜窗口截止 15:31:20 UTC；任何未来使用必须重新评估 freshness（`reverse_qualification.py:866-879`）。

---

## 4. LOOP-09 execution timeline（原始记录重建）

### 4.1 关键时间线（UTC，2026-12-18）

| 时间 | 事件 | 证据字段 |
|---|---|---|
| 01:34:18.185 | run 开始 | `result.json.started_utc` |
| 01:34:19.916 | scene snapshot 采集 | `live_scene_snapshot.timestamp_utc` |
| 01:36:38.890 | live task understanding 完成 | `live_parking_task.created_at_utc` |
| 01:40:31.481 / 01:40:33.728 | Approach joint 两段 motion（3.149 m, stop `terminal_overshoot`; 2.203 m, stop `success`）→ 停在 `(-4.034,-17.049)` | `simulation_motion_transactions.json` tx1/tx2；`approach/result.json` status PASS |
| 01:43:59.783 | target verification `ENTRY_AUTHORIZED` | `target_verification/entry_authorization.json` |
| 01:43:59.814 | Alignment 开始；01:44:00.031 授权被消费 | `alignment/result.json`; `alignment_authorization.json` |
| 01:43:59 之后（未记录 wall time） | `entry_start_feasibility_initial` 在起始位姿 `(-4.0344,-17.049,-88.8152)` 评估：**false**，116 candidates，0 execution_ready，14 reasons（preview_obstacle_clearance 0.061/0.059/0.0…） | `alignment/result.json.entry_start_feasibility_initial` |
| 01:47:03.795407 | Alignment round 1 motion 执行完成：0.1861 m，`overshoot`，终点 `(-4.0343,-17.2351,-88.959)`；steering evidence capture timestamp = 最后合格 forward sample 时间 | `simulation_motion_transactions.json` tx3; `alignment/result.json.rounds[0].execution`; `reposition.json.steering_evidence.captured_at` |
| 01:47:03.795407（evidence capture 时间） | `final_verification.stage=ALIGNMENT_COMPLETED`；round `terminal_feasibility.ok=true`；`initial_entry_feasibility`（round 后诊断）仍在终态评估 **false**，116 candidates，115 INFEASIBLE + 1 UNKNOWN，0 execution_ready | `alignment/result.json`; `alignment/entry_feasibility.json`（= `initial_entry_feasibility.json`） |
| 01:50:06.860 | steering evidence 有效性检查 now；`live_eligible=true`, age 183.21 s | `reposition.json.steering_evidence_validity_at_entry`, `phase_qualification.now_utc` |
| 01:50:07.006 → 01:50:33.818 | `_execute_wide_reposition_recovery` 开始：`production_route_builder` 一次（26.81 s），内层 `entry_route_selector` 一次（26.73 s，`result=UNKNOWN`, failure `entry_recovery_no_execution_ready_candidate`）；`generate_entry_candidates` 2 次、`tracking_preview` 17 次、`route_geometry_audit` 136 次 | `alignment/reposition_performance.jsonl`（wall_start_utc/wall_end_utc）; `reposition_performance.json.by_operation` |
| 01:50:33.818 → 01:50:42.414 | **forward_staging_discovery** 运行 8.596 s：107 poses 全部枚举，`selector_invocations=0`，`executable_pose_count=0`，status `NO_FORWARD_FEASIBLE_STAGING`；evidence age 210.0→218.6 s（deadline 02:17:03.795） | `alignment/forward_staging_discovery.json`; `alignment/reposition.json.operation_timing` |
| 01:50:42.414 之后 | `_execute_wide_reposition_recovery` 返回 ok=false, reason `no_forward_feasible_staging`；`attempts=[]`, `executed=false` | `alignment/reposition.json` |
| 01:53:43.742 / .945 | Alignment 阶段以 `PARTIAL` / `SAFE_STOP` 结束；`stop_reason=entry_feasibility_unrecovered: no_forward_feasible_staging; recovery_initial_reasons: ...` | `alignment/result.json`; `result.json.run_state` |
| 01:53:44.900 | 全流程结束，`task_outcome=SAFE_STOP`，`parking_completed=false` | `result.json.finished_utc/task_outcome` |

- 期间 **3 笔 simulation.motion**（2 笔 approach + 1 笔 Alignment round），**0 碰撞**（`alignment/result.json.collision_events=[]`, `rounds[0].execution.collision_count=0`）；未执行 Entry/parking（`entry_executed=false`, `parking_arc_executed=false`, `parking_executed=false`）。
- wall 时间空隙说明：`01:47:03`→`01:50:07` 之间及 `01:50:42`→`01:53:43` 之间没有对应细粒度 wall 时间字段在现有 evidence 中（见 §11 Missing evidence）。

### 4.2 逐项重建 107 个 staging candidates（不是复述数字）

**生成域**：`discover_forward_staging_pose` 的调用参数来自 alignment recovery（`scripts/carla_cap07b03_align.py:6683-6732`，并传入 `lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M`, `longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M`, `heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG`，见 `entry_restaging.py:36-46`、脚本 9737-9739）：
- reference grid：`7 lateral × 5 longitudinal × 3 heading = 105`（`staging_family=reference_grid`）；
- forward_straight：沿当前 heading +yaw（-88.959°，朝南）距离 `0.25, 0.5, 1.0, ..., 6.0`，其中距离 0.25/0.5 落在 `region_y_min=-18` 内（y=-17.4851/-17.735），共 2 个（`staging_family=forward_straight`）；更远的 forward_straight 被 `region_y_min` 过滤。
- **raw evidence 核对**：`pose_dispositions` 长度 107；family 计数 `reference_grid=105`, `forward_straight=2`；x 取值 9 个（-5,-4.6,-4.3,-4.0298,-4.0252,-4,-3.7,-3.4,-3.0），y 取值 7 个（-17.735,-17.4851,-17.19,-16.69,-16.19,-15.19,-14.19），yaw 取值 4 个（-93,-90,-88.959,-87）。
  - **注意**：历史 GLM 报告（`docs/evidence/CAP-SIM-LOOP-09-RCA-GLM-REPORT.md`，untracked）写作“84 网格 + 21 直行”等，与原始 `staging_family` 计数不符；以 raw evidence 为权威（105 reference_grid + 2 forward_straight）。

**每位姿执行顺序（源码 `forward_staging_discovery.py`）**：
1. `record["selector_invoked"]=False`, `forward_plan=None`, `cheap_screen=None`, `qualification=None` 初始化（504-513）。
2. region 南界检查（536-540）。
3. 位姿点 clearance：`footprint_clearance`（obstacle）与 `footprint_polygon_clearance`（bay polygon）（544-554）；若 `< tolerances.obstacle_clearance_m`（0.2）→ `GEOMETRICALLY_INFEASIBLE` reason `staging_pose_obstacle_clearance`；若 `< boundary_clearance_m`（target tolerance = **0.1 m**，`alignment_authorization.json.target_definition.tolerances.boundary_clearance_m`）→ `GEOMETRICALLY_INFEASIBLE` reason `staging_pose_boundary_clearance`（555-570）。
4. `derive_forward_only_reposition_maneuvers(... max_path_length_m=budget.max_total_distance_m=15.0, max_candidates=160)`（573-582）。若返回空，则调用 `_no_forward_classification(current_pose, pose)` 并 `continue`（590-597）：
   - `longitudinal < -1e-3`：若 `lateral <= 0.05` 且 `|Δheading| <= 5°` → `REVERSE_REQUIRED / reverse_straight_only_connection`；否则 `REVERSE_UNMEASURED / reverse_steering_required_for_connection`（258-261）；
   - 否则若 `lateral > 0.05` 或 `|Δheading| > 5°`：`longitudinal < 0.25` → `REVERSE_UNMEASURED`，否则 `GEOMETRICALLY_INFEASIBLE`，reason 都是 `forward_only_no_feasible_maneuver_within_budget`（262-268）；
   - 否则 `GEOMETRICALLY_INFEASIBLE / forward_only_no_feasible_maneuver_within_budget`（269）。
5. 只有 forward_maneuvers 非空才进入 `plan_reposition`（622-706）；失败则分类 `EXECUTION_SUPPORT_INSUFFICIENT` 或 `GEOMETRICALLY_INFEASIBLE`（688-706）。
6. 只有 `plan_reposition` ok 才进入 `_screen_staging_pose` cheap Entry screen（710-797），成功后 `disposition=READY_FOR_SELECTOR`。
7. 只有 `READY_FOR_SELECTOR` 进入 selector loop（801-862 排序/分桶；864-958 调用 `qualify_production_entry_route`），每次调用前 `selector_invocations += 1`、`selector_invoked=True`（882-883）。

**独立复算结果（读取 raw `pose_dispositions`）**：
- 107/107 `selector_invoked=false`；`qualification` 非空 0 个；`cheap_screen` 非空 0 个；`forward_plan` 非空 0 个 → **没有任何 pose 到过 step 5/6/7**。
- 99 个 `REVERSE_UNMEASURED`：全部 reason `reverse_steering_required_for_connection`；相对于 round 后 current pose `(-4.0343,-17.2351,yaw=-88.959)`，独立几何复算 `longitudinal ∈ [-3.0621, -0.0263]`（全部 < -1e-3，即全部在后方），`lateral` max abs 1.0895，`Δheading ∈ [-4.041°, +1.959°]`；其中 0 个 `longitudinal >= -1e-3`。位姿 clearance：obstacle [0.747, 3.574]（全部 ≥0.2），boundary [0.151, 3.242]（全部 >0.1）。
- 6 个 `REVERSE_REQUIRED`：全部 reason `reverse_straight_only_connection`；全部在 `x=-4.0, y∈{-17.19,-16.69}, yaw∈{-87,-90,-93}`，独立复算 `longitudinal=-0.0445/-0.5444`（后方），`lateral=0.0351/0.0442`（≤0.05），`|Δheading|≤4.041°`（≤5°）；obstacle [1.745,1.987]，boundary [0.151,0.697]。
- 2 个 `GEOMETRICALLY_INFEASIBLE`：全部 reason `staging_pose_boundary_clearance`；即 `forward_straight` 的 `(-4.0298,-17.4851)` 与 `(-4.0252,-17.735)`，`min_obstacle_clearance_m=1.867`，`min_boundary_clearance_m=0.0`（阈值 0.1）→ 在 step 3 即被拒。
- **独立几何复算校验**：用 `_no_forward_classification` 公式对 107 个 pose 以 round 后 pose 为 current 重新分类，**class 计数精确复现 99/6/2**；2 个 mismatch 仅是那 2 个 forward_straight pose 在 step 3 先因边界被拒，而几何公式会给出 `GEOMETRICALLY_INFEASIBLE / forward_only_no_feasible_maneuver_within_budget`（class 相同，reason 不同，来源明确）。
- **selector_invocations=0 的原因**：`ordered_selector` 只包含 `READY_FOR_SELECTOR`（801-805），它要求先过位姿 clearance、非空 forward_maneuvers、`plan_reposition` ok 与 cheap screen；LOOP-09 中位姿侧没有产生任何 `geometric_forward`（`cheap_screen_count=0`，`restaging_plan_evaluations=107` 只是 `len(pose_records)` 的计数名，不是 107 次 plan 调用；源码 `forward_staging_discovery.py:1227-1230`），因此 loop 从未进入；这是**筛选结果，不是提前终止或预算耗尽**（`max_selector_invocations=20` 未用，`evaluated_pose_count=107`, `unevaluated_pose_count=0`, 耗时 8.596 s, evidence 未过期）。

**需要同时说明的“另一个 selector”**：`alignment/reposition_performance.jsonl` 显示在 forward staging discovery 之前，`production_route_builder` / `entry_route_selector` 各被调用了 **1 次**（wall 01:50:07.006→01:50:33.818；`entry_route_selector.result=UNKNOWN`, failure `entry_recovery_no_execution_ready_candidate`；`production_route_builder.result=selected`）。它用于构建当前位姿的 production route 并评估 116 个 Entry candidates，**不是** `forward_staging_discovery` 的 pose→selector 调用计数（后者才是 `selector_invocations=0`）。两个概念不可混淆。

### 4.3 116 个 Entry feasibility candidates（与 107 staging poses 是不同集合）

`alignment/entry_feasibility.json`（= `initial_entry_feasibility.json`；round 后的终态 `(-4.0343,-17.2351,-88.959)`）：
- `candidate_count=116`；状态计数：`INFEASIBLE/REJECTED/SAFE_STOP=88`，`INFEASIBLE/VALIDATED/PLANNING_ONLY=27`，`UNKNOWN/VALIDATED/PLANNING_ONLY=1`（`ARC_ADAPTIVE_SOLVED_R3.992`, reason `required_steer_inside_evidence_gap:31.992<36.925<=37.206`, tracking preview ok=true, min_obstacle_clearance_m=0.296）。
- reason 前缀计数（116 行）：`required_steer_exceeds_observed_response=89`、`required_command_exceeds_clamp=85`、`required_steer_exceeds_physical_limit=62`、`trajectory_sampling_coarse=32`、`required_steer_exceeds_limit=30`、`entry_route_start_heading_error=25`、`route_length_exceeds_budget=21`、`local_curvature_required_steer_exceeds_limit=7`、`obstacle_clearance_at_s=*` 多家（0.45–1.30 s，合计 36+ 条，每条候选可能多个采样点）、`required_steer_inside_evidence_gap=1`。
- `selected_candidate_id=null`, `selection_status=UNKNOWN`；`support_envelope_deg=31.9916`, `supported_steering_bounds_deg={lower:31.9916, upper:37.2058}`, `candidate_required_steer_deg=40.121`（`PRODUCTION_ROUTE`）, `support_margin_deg=-8.129434`；`evidence_provenance` 指向本 episode 的 `kernel_bridge_transactions.live.jsonl`，`high_command_sample_count=66`, response_ratio_low/median/high = 0.789915/0.845732/0.918661, `quality=REAL_CARLA_INFERRED_FROM_YAW`。
- 这 116 个候选的 production route/ArcInsertion 等由 `select_entry_route` 在终态生成（`entry_route_selector` 一次，含 `generate_entry_candidates` 2 次、`tracking_preview` 17 次），不是 107 个 staging poses 的 selector 调用。
- `alignment/result.json.entry_start_feasibility_initial`（round 前的起始位姿）也为 `ok=false`、`candidate_count=116`、0 execution_ready，但 reasons 的 preview clearance 值不同（如 0.061/0.059 vs round 后的 0.11/0.106），是另一次独立评估。

---

## 5. Production source call graph（A–M）

> 说明：以下均为**当前工作区**未提交源码（HEAD=62864eb，但 `src/vln/carla/forward_staging_discovery.py`、`reverse_*.py` 等为 untracked/现有文件）。行号为当前文件真实行号。

### A. Reverse calibration data loading
- 定义：`src/vln/carla/reverse_calibration.py`
  - `ReverseCalibrationConfig` L176；`evaluate_evidence_freshness` L302；`verify_direction_from_feedback` L355；`_evaluate_pairing` L478；`_transaction_provenance` L597；`_gear_state` L754；`_tracking_error` L796；`extract_reverse_evidence` L843（curvature 计算 L951-969）；`extract_reverse_evidence_set` L1229（set integrity L1310）；`reverse_evidence_from_transactions` L1407。
- 实际调用方：
  - `src/vln/carla/reverse_calibration_execution.py:analyze_reverse_calibration_transactions` L1389-1426（L1400 调用 `reverse_evidence_from_transactions`）。
  - `scripts/cap_sim_loop_11_wp1_reverse_calibration.py:874-887`（execute 后调用 `exec_mod.analyze_reverse_calibration_transactions`），`run_analyze_only` L1044-1094（从 `raw_transactions.json` 复现）。
- **生产 staging/Entry/parking 路径没有读取 reverse calibration evidence 的 loader**：`grep` `reverse_qualification|reverse_evidence|reverse_response_analysis|reverse_calibration` 在 `src/`、`scripts/` 中，除上述 reverse 模块/执行脚本/tests 外无其他命中；`forward_staging_discovery.py`、`entry_maneuvers.py`、`entry_reachability.py`、`reposition_maneuvers.py`、`carla_cap07b03_align.py` 均未 import 它们。

### B. Reverse response analysis
- 定义：`src/vln/carla/reverse_response_analysis.py`
  - `ReverseAnalysisConfig` L56；`_row_from_meta` L176（`yaw_rate = radians(yaw_change)/interval_s` L194-196；`curvature_1_per_m` L210 来自 evidence 的 `actual_curvature`）；`_side_summary` L221；`_latency_from_samples` L296；`_coverage` L370；`analyze_reverse_evidence` L434。
  - 只做描述性统计/分位/重复性/coverage/unknown regions；无拟合模型。
- 调用方：`reverse_qualification.py` L778、L981、L994；`reverse_calibration_execution.py` L1406；无生产 evaluator 调用。

### C. R2 qualification
- 定义：`src/vln/carla/reverse_qualification.py`
  - `ReverseQualificationPolicy` L91-165；`ReverseQualification` L169（`execution_ready=False` L180-186；`to_metadata` L188-208 硬编码 `reverse_execution_ready=False`, `staging_execution_ready=False`）；`_sample_identity` L302；`_audit_motion_identities` L367；`_motion_statistics` L498；`_freshness_at` L669；`_empty_envelope` L698（`MEASURED_SUBSET_ONLY` L705-709；`extrapolation_allowed=False` L727）；`_side_ranges` L735；`evaluate_reverse_qualification` L751-1202（freshness 重评 L866-879；fresh valid L902-929；tracking check L1025-1034；sign/cv/CI/coverage/independent-motion gates L1036-1196；终态 L1198-1202）。
- 调用方：仅 `reverse_calibration_execution.py:1389-1426`（L1407）；`scripts/cap_sim_loop_11_wp1_reverse_calibration.py`；`tests/vln/test_cap_sim_loop_10_wp1_reverse_calibration.py`、`test_cap_sim_loop_11_wp1_reverse_calibration_execution.py`、`test_cap18_03_08_18_phase_telemetry.py`（grep 命中）。
- **未接入生产**：`forward_staging_discovery`、`entry_maneuvers`、`entry_reachability`、`reposition_maneuvers`、`joint_staging_feasibility`、`scripts/carla_cap07b03_align.py` 均无 import/调用；`reverse_qualification.json` 无生产 loader。

### D. Staging candidate generation
- Forward-only staging pose 域：`src/vln/carla/forward_staging_discovery.py`
  - `_generate_pose_records` L99-242（5 个 family：reference_grid L143-159、forward_straight L161-171、forward_arc L173-193、forward_s_curve L195-218、target_axis L220-240；按 region_y_min / dedupe 过滤）。
  - `discover_forward_staging_pose` L272-1325。
  - 唯一真实调用方：`scripts/carla_cap07b03_align.py:6683`（在 `_execute_wide_reposition_recovery` 内，L5973 定义；flag `forward_only_staging=bool(simulation_motion)` L9747 传入；DEFAULT false 但 LOOP-09 simulation_motion=true）。
  - 注意：`src/vln/` 内无任何模块 import `discover_forward_staging_pose`（只有 `__all__` 自己）。
- Entry candidate generation（116 候选侧）：`src/vln/carla/entry_maneuvers.py`
  - `generate_entry_candidates` L2217（wrapper）→ `_generate_entry_candidates_impl` L2322；family 生成含 `_arc_insertion_candidates` L1640、`_scene_family_candidates` L1730、`_scene_reachable_candidates` L1886、`_evidence_conditioned_candidates` L2075、`_tangent_insertion_candidates` L4622、`_baseline` 等。
  - 调用方：`select_entry_route` L5741（Stage1 L5809, planning_only L5821, Stage2 L5924+）；`_screen_staging_pose` L3334；`evaluate_entry_start_feasibility`(`parking/entry_recovery.py:368-389`) 通过 `ENTRY_ROUTE_SELECTORS[(bay,slot)]`（`entry_scene.py:620-625`）调用；`_qualify_production_entry_route_impl` L3030 调用同一 `entry_route_selector`。
- Reposition maneuver generation：`src/vln/carla/reposition_maneuvers.py`
  - `derive_reposition_maneuvers` L744（含 forward/reverse/Dubins/cusp）；`derive_forward_only_reposition_maneuvers` L1370-1559（只允许 `DIRECTION_FORWARD`；straight/Dubins 6 词/S-curve/turn+S）；`_accept_maneuver` L676（path length 上限 L696，端点容差 5e-3 L698-700，terminal heading capability L705-721）；`plan_reposition` L1913。

### E. Forward trajectory evaluation
- 生产 Entry 评估主链：
  - `entry_maneuvers.py:qualify_production_entry_route` L2897 → `_qualify_production_entry_route_impl` L2970：L3030 调 `entry_route_selector`（`select_entry_route`），随后检查 selection/audit ok/execution_ready/reachability/clearance/corridor/tracking preview 等 L3074-3146；support/margins L3170-3187。
  - `entry_maneuvers.py:_screen_staging_pose` L3277-3493：broad-phase，L3334 生成候选，L3397 `evaluate_entry_reachability`，L3421 `_tracking_preview`，L3430 `_preview_hard_reasons`。
  - `entry_maneuvers.py:select_entry_route` L5741：Stage1 生成 + `_select` L5866；Stage2 recovery L5924+；`_select` L5310-5583（L5351 逐 preview，L5363 hard reasons，L5371+ 选择，L5506+ 失败原因）。
- 轨迹评估工具：`entry_reachability.py:evaluate_entry_reachability` L1409-1616（五层：geometry L1497-1508、physical L1510-1516、command L1518-1526、closed-loop L1528-1543、总体 L1546-1563）；`curvature_summary` L1204-1366；`SteeringModel` L103-142。
- Forward steering evidence 生成：`entry_reachability.py:closed_loop_evidence_from_analysis` L393-592（`require_forward_phases=True` 默认，L419-448 调 `qualify_motion_phases` 排除 reverse；high-command ratios L487-545）；`evaluate_steering_evidence_validity` L671-867。
- `steering_calibration.py` 另有 forward steering calibration trajectory qualification（`qualify_calibration_trajectory` L582；`evaluate_calibration_evidence_qualification` L1726），LOOP-09 中 `alignment/steering_calibration.json` 为 `SKIPPED_SIMULATION_DEVELOPMENT`。

### F. Reverse trajectory evaluation
- 纯 reverse route 校验：`src/vln/carla/reverse_motion.py:validate_reverse_route` L94-218（检查 gear/cusp/steering/radius、occupancy footprint 采样、terminal）。生产引用仅 `src/vln/skills/production_stages.py:378` 的 `production_reference` 文本（`vln.carla.reverse_motion:validate_reverse_route + Agent-Kernel parking.move dispatch`）；实际调用只在 `scripts/cap18_03_04_reverse_preflight.py:117` 和 tests（`grep` 结果）。`vln.motion.reverse` 的 SkillContract 说明 `UNAVAILABLE until a live session attaches a KernelMotionDelegate`（`production_stages.py:345-366`），即**没有已接线的 reverse 生产执行/求值**。
- Reposition 反向前瞻：`reposition_maneuvers.py:derive_reposition_maneuvers` L744 可生成 reverse/混合 maneuver；`_evaluate_candidate` L1620 对 forward/reverse 分方向检查支持：forward `telemetry.support_envelope_deg`、reverse `telemetry.reverse_support_envelope_deg`（L1693-1748），`_direction_support_status` L1574-1618。但 LOOP-09/LOOP-11 的 telemetry 构造把 reverse 硬编码为未测：`forward_staging_discovery.py:466-478`  `reverse_support_status="UNMEASURED_BY_RECORDER_CONTRACT"`, `reverse_support_envelope_deg=None`；`scripts/carla_cap07b03_align.py:7035-7044` 同样硬编码。
- Alignment recovery reverse 阶段：`src/vln/parking/entry_recovery.py:_reverse_preview` L827-859（kinematic preview，无 steering evidence 查询）、`plan_reverse_phase` L908-948；`plan_restage` L1053 调用 `plan_reverse_phase` L1135、`plan_forward_phase` L1153。
- 结论：源码中**没有把 R2 reverse qualification/envelope 传给任何 trajectory evaluator**；`reverse_motion.validate_reverse_route` 不消费 qualification，`_evaluate_candidate` 只消费传入的 telemetry 字典（而调用方传 `None`）。

### G. Candidate prefilter
- `forward_staging_discovery.py`：
  - 位姿点 clearance L544-570；`derive_forward_only_reposition_maneuvers` 空判 L573-597；`_no_forward_classification` L245-269；
  - `plan_reposition(forward_only=True)` L622-706（`_compute_forward_plan`）；
  - `_screen_staging_pose` cheap Entry screen L710-797；
  - 排序/分桶 L799-862；selector budget/deadline L864-958；最终 disposition L1188-1203。
- `entry_maneuvers.py`：
  - `_screen_staging_pose` L3277；`_stratified_pose_order` L3496；`_fair_pose_order` L3574；`preview_hard_reasons_from_audit` L5052；`_preview_hard_reasons` L5130；`_candidate_execution_ready` L5144；`_with_evidence_validity` L5153；`_candidate_planning_feasible` L1224。
- `reposition_maneuvers.py`：`_accept_maneuver` L676（长度/端点/terminal heading 预筛）；`_evaluate_candidate` L1620（steering/direction support/clearance/budget）。

### H. Candidate selector
- Entry pose selector：`entry_maneuvers.py:select_entry_route` L5741（注释 L2986-2990 说明它是 Entry stage 同一个 callable），`_select` L5310；`qualify_production_entry_route` L2897-2967（包装 trace `route_qualification`）；`_find_executable_entry_staging_pose_impl` L3686-4490（非 forward-only 路径的 bounded pose search，L4494 wrapper）；`_stratified_pose_order` L3496。
- Forward staging pose selector：`forward_staging_discovery.py` L864-958（对 `ordered_selector` 调用 `qualify_production_entry_route`，`selector_source="ENTRY_ROUTE_SELECTORS"`）。
- **会导致 selector 不执行的 early-return/continue（关键）**：
  1. evidence deadline 过期 / evidence 非 live_eligible / `entry_route_selector is None` → 整个 discovery abort（L446-460）；
  2. 每 pose：deadline（L523-533）、region 南界（L536-540）、位姿 obstacle/boundary clearance 不足（L555-570）；
  3. `derive_forward_only_reposition_maneuvers` 异常/返回空（L573-597）——LOOP-09 的 105 个 reference grid 在此全部终止（99 REVERSE_UNMEASURED + 6 REVERSE_REQUIRED）；
  4. `forward_plan` 不 ok（L688-706）；
  5. cheap Entry screen 异常/未跑到 READY_FOR_SELECTOR（L710-797）→ `geometric_forward` 为空时 `selector_records=[]`，L864 循环不进入；
  6. selector 循环内 deadline（L868-873）、`selector_invocations >= max_selector_invocations`（20）（L874-881）、selector 异常（L909-923）。
  - 另：`_find_executable_entry_staging_pose_impl` 中 evidence 无效直接 `EVIDENCE_INSUFFICIENT`（L3763-3811）。
- 真实调用证据：`forward_staging_discovery.json` 的 `selector_invocations=0` 与 `search_bounds.uninvoked_pose_count=107`；脚本 L6758-6848 在该 status 下写 record 并 return，从未到达 L7060 `select_robust_staging` / L7682 `execute_reposition_plan`。

### I. Steering feasibility
- `entry_reachability.py`：`SteeringModel.from_production` L127-132（wheelbase=3.0m, max_steer=45°, command_limit=0.9，`route_control.py:58-65`）；`SteeringEvidenceValidityPolicy` L160-200（`max_age_s=1800`, `min_sample_count=200`, `min_high_command_samples=50`, `min_support_envelope_deg=20`）；`ClosedLoopEvidence` L266-357；`evaluate_steering_evidence_validity` L671；`evaluate_entry_reachability` L1409（`required_steer_deg` L138-139，`required_command` L141-142，闭环限 `_closed_loop_status` L1369-1406）；`evaluate_post_execution_support` L944。
- 调用点：`entry_maneuvers._screen_staging_pose` L3397；`_with_evidence_validity` L5153；`select_entry_route` recovery validity L5851-5858；`parking/entry_recovery.evaluate_entry_start_feasibility` L435-471；`entry_maneuvers.derive_entry_recovery_evidence` L452-559。
- reverse qualification policy 是独立模块（不共享 `evaluate_entry_reachability` 的 forward `ClosedLoopEvidence`；`reverse_qualification.py:1-6` 明确独立）。

### J. Tracking preview
- 定义：`entry_maneuvers.py:_tracking_preview_uncached` L4759-4917（确定性前向运动学预览：`dt=0.05`, `steer_lag_s=0.20`, `accel=1.5`, `brake=3.0`；`entry_segment_command` L4847；yaw/pose 积分 L4871-4873；`max_cross_track`, `max_wall_penetration`, `min_obstacle_clearance_m`, `end_position_error`, `end_heading_error`；`ok` 条件 L4876-4880）；`_tracking_preview_cache_payload` L4920；`_tracking_preview` L4944（cache `tracking_preview`）。
- 调用点：`_screen_staging_pose` L3421；`_select` L5353；两者都只在 forward 路线（EntryRoute）上执行。`forward_staging_discovery` 仅在 L744 的 `_screen_staging_pose` 间接调用；LOOP-09 未进入（cheap_screen_count=0）。
- 没有 reverse tracking preview 实现（`_tracking_preview_uncached` 假设 forward：`yaw += speed/WHEELBASE * tan(steer*MAX_STEER_EFF) * dt`，x/y 沿 heading 正向积分，未支持 reverse 方向速度/曲率）。反向类似 preview 只有 `parking/entry_recovery.py:_reverse_preview` L827（纯几何，无 steering evidence/无 tracking 反馈约束）。

### K. Swept-hull clearance
- 工程中多个层次：
  1. 位姿点 clearance：`parking_geometry.footprint_clearance` L378-412（obstacle points 到旋转 footprint 边距离）与 `footprint_polygon_clearance` L458（bay polygon）；`forward_staging_discovery.py:544-570` 用这两个。
  2. 沿路径 sampled footprint：`parking_geometry.path_clearance` L311-375（沿 path 按 `sample_step_m` 采样 footprint，对 obstacle points 求最小距离；docstring L318-322 明确“不是完整 swept-volume check”）；被 `reposition_maneuvers._evaluate_candidate` L1754（`_SAMPLE_STEP_M`）与 `steering_calibration.py:799/836` 调用。
  3. 真正 convex-hull swept cells：`src/vln/carla/entry_clearance.py` `_swept_pair_cells` L809（凸包 + SAT `_convex_polygons_intersect` L780+；模块 docstring L1-60 定义 swept union）；`assess_entry_clearance` L1298，`entry_trajectory_from_entry_route` L1930；这不是 LOOP-09 `forward_staging_discovery` 路径的 prefilter（它在 Entry/parking clearance 流程）。
  4. `alignment_scene_preflight.py` `_envelope_footprint_polygons` / `swept_hull_xy_m` L1219-1443；`reposition_safety.py` 动态检查（`evaluate_dynamic_safety` L830，`swept_footprint_clearance_violation` L1145，`check_reposition_dynamic_safety` L1263）用于执行期动态 safety 探针（LOOP-09 recovery 未执行 motion，未触发）。
- LOOP-09 中 107 pose 只执行 (1) 位姿点 clearance；2 个 forward_straight 被 boundary=0.0 拒绝；105 个 reference_grid 的 (2)/(3)/(4) 均未评估（`forward_plan=null`, `cheap_screen=null`）。

### L. Entry feasibility
- `parking/entry_recovery.py:evaluate_entry_start_feasibility` L323-667：调用 `ENTRY_ROUTE_SELECTORS[(bay,slot)]` L369-389；`planning_only_evidence_missing` L354-388（缺失 fresh evidence 时 `planning_only=True`，仍做真实几何分析但 verdict fail-closed）；evidence validity L435-471；state `PRODUCTION_FEASIBLE/PLANNING_ONLY/NOT_EVALUABLE/SAFE_STOP` L603-617。
- `entry_maneuvers.qualify_production_entry_route` L2897 / `select_entry_route` L5741：包装 Entry 路由审计。
- `scripts/carla_cap07b03_align.py:_evaluate_entry_feasibility_live` L3441-3483（调 `evaluate_entry_start_feasibility`，传 fresh evidence）；调用处 L9327（初始位姿评估）与 L9677-9695（round 后评估）；输出 `initial_entry_feasibility.json` L9709、`entry_feasibility.json` L9990-9992；`reaudit_entry_after_alignment` L3486+。
- `alignment/entry_feasibility.json` / `initial_entry_feasibility.json` 的内容对应 round 后（`final_state`）的评估；`entry_start_feasibility_initial` 对应 round 前初态。

### M. Restaging execution handoff
- 高位入口：`scripts/carla_cap07b03_align.py:_execute_wide_reposition_recovery` L5973-8100+；LOOP-09 路径：initial/post-round feasibility false → L9718 调用该函数 → L6683 `discover_forward_staging_pose` → status `NO_FORWARD_FEASIBLE_STAGING` → L6758-6848 记录并 return ok=false；因此**未到达** L7060 `select_robust_staging`、L7682 `execute_reposition_plan`、L5221 `_run_post_reposition_alignment`、L8033 之后 post-reposition entry feasibility。
- 若进入成功路径：
  - `joint_staging_feasibility.select_robust_staging` L3983 (impl `_select_robust_staging_impl`)，`qualify_restaging` L972，`restaging_qualification_from_plan` L1191；脚本 L7060-7095 传 `restaging_planner=plan_reposition`, `forward_only_restaging=forward_only_staging`。
  - 执行：`scripts/carla_cap07b03_align.py:execute_reposition_plan` L3848（预检 `_reposition_preflight` L3636，`_drive_reposition_phase` L4610，`reposition_phase_command`、`reposition_safety.check_reposition_dynamic_safety` L4808）；执行完成后 `_run_post_reposition_alignment` L5221；阶段划分 `reposition_maneuvers.build_reposition_phases` L655；`_execute_wide_reposition_recovery` 文档 L5980-5985 明确每 phase 是独立 Kernel `parking.move` + single-use permit（此路径在 LOOP-09 未触发，`kernel_executions=1` 是 Alignment round 本身）。
  - Entry-stage restaging 生命周期（另一入口）：`parking/entry_restaging.py`（constants L36-53; `restaging_eligibility` L71; `merge_transaction_files` L122; `restaging_failure_class` L174）；`parking/restage_lifecycle.py`（`validate_phase_execution` L260; `decide_phase_continuation` L421; `run_restage_phase_loop` L577; `classify_post_restage_entry_feasibility` L1030; `finalize_restage_recovery` L1106）。LOOP-09 未执行 Entry，故该生命周期未触发。
- 源码存在/测试/真实运行区分：
  - `forward_staging_discovery`：源文件存在（untracked）、17 个单测（`tests/vln/test_cap_sim_loop_09_forward_staging.py`；其中 L496 `test_cheap_screen_runs_before_selector_and_never_calls_selector_for_rejected_pose`、L844 `test_r6_110_forward_only_infeasible_is_rejected_without_endpoint_selector`、L1040 `test_forward_discovery_failure_is_safe_stop_without_motion` 直接覆盖本机制）；生产调用只有 `scripts/carla_cap07b03_align.py:6683`；真实运行证据 = LOOP-09。
  - reverse calibration/qualification：源文件存在（untracked），测试 61+11 个（loop10/loop11）+ phase telemetry；生产调用**无**（除脚本生成/分析）；真实运行证据 = LOOP-11-05。
  - `reverse_motion`：源文件存在，测试/预检脚本调用，无生产运行接线（`vln.motion.reverse` contract 声明 UNAVAILABLE）。
  - 本次调查**未运行 pytest**（保持只读，不产生写入副作用）；测试只做源码存在与 test 名计数核对。

---

## 6. H1–H6 evidence matrix

> 说明：H1–H6 是假设/问题，按“支持证据 / 反驳证据 / 缺失证据 / 验证方法 / 源码行 / 原始 evidence 字段 / 状态”列出。状态只用 CONFIRMED / REFUTED / UNKNOWN；范围受限时在状态后标注 scoped。

### H1：R2 qualification 是否进入生产 staging evaluator？
- **状态：REFUTED**
- Supporting evidence：`reverse_qualification.py:751` 能产出 `REVERSE_QUALIFIED`；LOOP-11-05 `reverse_qualification.json` 存在且 `qualified=true`；源文件与测试存在（loop10/loop11）。
- Contradicting evidence：
  - `reverse_qualification` 仅被 `reverse_calibration_execution.py:1407`、`scripts/cap_sim_loop_11_wp1_reverse_calibration.py` 与 tests 引用；全 `src/`/`scripts/` grep 无其他生产 import/调用（除定义文件自身）。
  - `forward_staging_discovery.py:448-460` 只接受 `closed_loop_evidence` + `evidence_validity`（forward `ClosedLoopEvidence`）；`metadata` 构造 L466-478 硬编码 `reverse_support_status="UNMEASURED_BY_RECORDER_CONTRACT"`, `reverse_support_envelope_deg=None`。
  - `scripts/carla_cap07b03_align.py:7035-7044` 同样硬编码 reverse 未测；`6683-6732` discover 调用只传 forward `evidence`/`entry_validity`。
  - 时间顺序：LOOP-09 证据发生于 2026-12-18 01:34–01:53 UTC；LOOP-11-05 发生于 15:01 UTC（晚约 13.5 h）；LOOP-09 不可能消费 LOOP-11 的结果。
  - `reverse_qualification.py:180-186,193-195` 硬编码 `execution_ready=false`/`staging_execution_ready=false`；`reverse_qualification.json.execution_ready=false`。
- Missing evidence：任何把 `reverse_qualification.json`/envelope 转换为 staging evaluator 输入的接口或运行日志（不存在）。
- Verification method：AST/grep import graph；运行 `discover_forward_staging_pose` 断言传入 evidence 类型；检查两个 run 的 UTC 时间线。
- Source：`forward_staging_discovery.py:448-478`; `reverse_calibration_execution.py:1389-1426`; `reverse_qualification.py:169-208`; `scripts/carla_cap07b03_align.py:6683-6732,7035-7044`。
- Raw evidence：`docs/evidence/cap-sim-loop-11-wp1-05/reverse_qualification.json.{status,qualified,execution_ready,staging_execution_ready}`; `docs/evidence/cap-sim-closed-loop-09-20261218-013417/alignment/forward_staging_discovery.json.{evidence,pose_dispositions[].qualification}`; `simulation_motion_transactions.json[].received_utc`。

### H2：LOOP-09 selector invocation=0 是否成立？为什么？
- **状态：CONFIRMED（scoped：forward_staging_discovery 的 pose→Entry selector 调用计数）**
- Supporting evidence：
  - `alignment/forward_staging_discovery.json`：`selector_invocations=0`, `search_bounds.selector_invocations=0`, `uninvoked_pose_count=107`, 107/107 `selector_invoked=false`; `disposition_counts={REVERSE_UNMEASURED:99, REVERSE_REQUIRED:6, GEOMETRICALLY_INFEASIBLE:2}`; `candidates=[]`; `executable_pose_count=0`; `cheap_screen_count=0`; `operation_timing.restaging_plan_evaluations=107` 是 `len(pose_records)`（源码 L1229），不是 107 次 plan。
  - 源码 gating：`forward_staging_discovery.py:520-597` 位姿 clearance + forward-only 推导 + `_no_forward_classification`；`801-805` `selector_records` 仅 `READY_FOR_SELECTOR`；`864-883` 循环不进入则 `selector_invocations=0`。
  - 独立几何复算：99 个全部位于 current pose 后方（longitudinal ∈ [-3.062, -0.026]）；6 个后向直线（lat≤0.044, |Δheading|≤4.041°）；2 个 forward_straight 边界 clearance 0.0 < 0.1；用 `_no_forward_classification` 公式可精确复现 99/6/2。
  - Evidence deadline 未过期：discovery 时间 01:50:33.817→01:50:42.414，evidence age 210.023→218.619 s <1800 s（deadline 02:17:03.795），所以不是 TTL abort。
- Contradicting evidence：`alignment/reposition_performance.jsonl` 显示 01:50:07–01:50:33 有一次 `entry_route_selector`（`result=UNKNOWN`）和一次 `production_route_builder`（`result=selected`）；这是当前位姿的 production route 构建/116 candidate 评估，**不是** `forward_staging_discovery.selector_invocations` 统计；若把二者混用会得出错误结论。
- Missing evidence：107 个 pose 的每次 forward-only maneuver 推导尝试明细（`_accept_maneuver` 拒绝日志未保存；`forward_plan_reasons=[]` 因未进入 plan；只有最终 reason 字符串），无法仅从 evidence 复现“具体 6 个 Dubins 词/半径均失败”的中间记录（可从源码+geometry 离线重算）。
- Verification method：读取 raw JSON 逐 pose 核对；用 current_pose = round 后 pose 复算 `_no_forward_classification`；检查源码 L590-597 和 L864-883；检查 performance trace 的 operation 名称与时间。
- Source：`forward_staging_discovery.py:245-269,504-597,799-883,1188-1273`。
- Raw evidence：`alignment/forward_staging_discovery.json`（whole）；`alignment/reposition.json.staging_search_bounds`; `alignment/reposition_performance.json/.jsonl`。

### H3：真实 Reverse response 是否足以支持候选轨迹？
- **状态：UNKNOWN**
- Supporting evidence：
  - 75/75 samples `VALID`/`FRESH`/`REVERSE`/pairing `COMPLETE`；两侧都有样本（L33/R32），0.6 与 0.9 两档均有（0.50–0.70 bin 31, 0.70–0.90 bin 34）；sign consistency 1.0；curvature CV 0.526/0.512 <1.5；relative CI95 0.180/0.178 <1.0；tracking abs error 0.0；5 个独立 verified motions, ledger supports all samples。
  - 有可用的每 sample `steering_command / yaw_change_deg / curvature_1_per_m / signed_longitudinal_m`，可在离线用样本均值/中位数构造 0.6/0.9 档的粗略响应（如 0.6: |curv|≈0.127，0.9: |curv|≈0.325）。
- Contradicting evidence：
  - `reverse_qualification.json.envelope.status=MEASURED_SUBSET_ONLY`, `extrapolation_allowed=false`, `full_steering_envelope_claimed=false`, 未测 bins `[0.05-0.15,0.15-0.30,0.30-0.50]`；**没有连续响应模型或 per-bin 的 evaluator 可用函数**（代码无 fit；analysis 只存统计/样本）。
  - 0.6→0.9 非线性（curvature ~2.56×，command 1.5×），0.9 的 within-motion Δyaw stdev 0.0288° 明显更大（相对 0.6 的 0.0025–0.0055°）；每条 maneuver 仅 ~0.13 m、~0.12 m/s、低速直线/固定转向样本，不能直接证明弯道跟踪/大曲率轨迹安全。
  - `execution_ready=false`, `reverse_execution_ready=false`, `staging_execution_ready=false`（硬编码）；`qualification` 未使用 motion ledger（`metadata.maneuver_identity_boundary.motion_ledger_available=false`，ledger 在 L1412 才在 qualification 之后生成）。
  - 没有任何 real trajectory-level reverse 评估证据：没有 reverse candidate 被 selector 调用；`forward_staging_discovery` 对所有 pose 将 reverse 状态硬编码为 UNMEASURED；`_tracking_preview_uncached` 是 forward-only 模型（L4871-4873），没有 reverse tracking preview；`reverse_calibration_execution.py:107-116` 注释提到 0.9 steering 有 ~29° slip angle（说明 command 与真实运动关系复杂，不能用简单运动学外推）。
- Missing evidence：reverse steering 响应模型/映射（例如 command→curvature 按 bin 或连续）、reverse tracking preview、reverse 轨迹的 swept-hull clearance 与 Entry selection 评估、0.05–0.50 bins（若候选需要）的测量、bounded speed/displacement 范围外推依据、qualification→evaluator 的接口/运行日志。
- Verification method：用 75 samples 构造 per-bin 曲线/模型并做交叉验证；对 107 pose 的 reverse 几何候选做离线 preview + swept clearance；需要时授权新的 bounded reverse calibration 覆盖未测区间（本任务禁止执行 motion）。
- Source：`reverse_response_analysis.py:1-10,176-218,434-599`; `reverse_qualification.py:91-165,698-749,1036-1202`; `reverse_calibration_execution.py:107-117,1389-1426`; `reposition_maneuvers.py:1574-1748`; `entry_maneuvers.py:4759-4917`。
- Raw evidence：`reverse_evidence.json` 75 samples; `reverse_analysis.json.{counts,steering_response,coverage,repeatability,measurement_uncertainty}`; `reverse_qualification.json.{envelope,metadata,non_claims}`; `motion_ledger.json`; `run_summary.json.step_results`。

### H4：真实场景 geometry / obstacle / swept-hull 是否阻塞？
- **状态：CONFIRMED（scoped：2/107 位姿点边界 + Entry candidate preview/obstacle；105/107 的 swept-hull 未评估，UNKNOWN）**
- Supporting evidence：
  - 107 pose 中 2 个 forward_straight `(-4.0298,-17.4851)` / `(-4.0252,-17.735)`：`min_boundary_clearance_m=0.0 < 0.1`（`staging_pose_boundary_clearance`）→ GEOMETRICALLY_INFEASIBLE；evidence 与源码 L555-570 一致。
  - 105 个 reference grid pose 的位姿点 clearance 均满足：obstacle min 0.747 ≥0.2；boundary min 0.151 >0.1（因此不是被 obstacle/boundary 挡住）。
  - Entry feasibility 116 候选存在真实 preview hard constraints：`preview_obstacle_clearance` 0.0–0.11 < 0.2（`APPROACH_POSE_d0.75_l+0.00_R3.583:...0.11<0.2` 等 7 条顶层 reasons），大量候选 reasons 含 `obstacle_clearance_at_s=*`；`PRODUCTION_ROUTE.min_obstacle_clearance_m=0.858` 虽大于 0.2，但其 preview `max_wall_penetration_m=0.7388`, `max_cross_track=0.2295`，且 required steer 超限。
  - 真实障碍点包括 `[-7.0,-19.41]`、`[-7.5,-19.41]` 等（`entry_feasibility.candidate_states[].tracking_preview.worst_obstacle_pose`）。
- Contradicting evidence：
  - 对 105 个 reference_grid pose，`forward_plan=null`, `cheap_screen=null`，`path_clearance` / swept-hull 从未执行；因此不能说这些 pose 被 swept-hull 阻塞。它们被 `derive_forward_only_reposition_maneuvers` 返回空（前向词汇/预算）挡住。
  - 116 Entry 候选的 `min_obstacle_clearance_m` 范围 0.0–0.88（95 个非 null；部分候选在采样点 clearance 为 0.0–0.11），顶层 `min_obstacle_clearance_m=0.858` 本身 ≥0.2；preview 障碍 rejection 只在部分候选（7 条顶层 + 若干采样点）出现。故 geometry 不是唯一失败原因，与 steering/support 超限并存。
  - 这些 preview 值是确定性跟踪器模型 + obstacle sample points 的结果，不是 CARLA collision（未执行 Entry）；未在真实运动中验证。
- Missing evidence：105 个 reference_grid 的 reverse/非前向连接路径的 swept-hull clearance（未计算）；Entry 候选的完整 route 点序列未保存在 `entry_feasibility.json`（只有 summary/preview），无法独立重算 `preview_obstacle_clearance=0.11` 的每个采样点（需要原始 route 或 kernel 日志中的轨迹点）；没有执行阶段的 collision 证据（因为 entry/restage 未执行，`collision_events=[]`）。
- Verification method：用 `parking_geometry.path_clearance`/`entry_clearance.assess_entry_clearance` 对保存的候选 route 点重算；用 `footprint_clearance` 对 107 pose 重算（可复现）；检查 obstacle points 列表与 footprint 常量；需要时授权真实入口运动（本任务不授权）。
- Source：`forward_staging_discovery.py:544-570`; `parking_geometry.py:311-412,458`; `entry_maneuvers.py:3277-3493,4759-4917`; `entry_clearance.py:809,1298`。
- Raw evidence：`alignment/forward_staging_discovery.json.pose_dispositions[].pose_clearances/reasons`; `alignment/entry_feasibility.json.{reasons,candidate_states[].tracking_preview,min_obstacle_clearance_m}`; `alignment/result.json.rounds[0]`; `target_definition` obstacle points count 29。

### H5：Steering / tracking / speed / distance / execution budget 是否阻塞？
- **状态：CONFIRMED（scoped：Entry 可行性中 steering/observed-response 与 preview/tracking 是真实阻塞项；speed 未显示阻塞；distance/pose/selector budget 未耗尽）**
- Supporting evidence：
  - Steering/evidence：`entry_feasibility.json` `evaluate_entry_start_feasibility` 结果：`required_steer_deg=40.121`（PRODUCTION_ROUTE）> `supported_steering_bounds_deg.upper=37.2058`（forward evidence `response_ratio_high=0.918661 × 45° × 0.9`），`support_margin_deg=-8.129434`；candidate reasons：`required_steer_exceeds_observed_response` 89 次、`required_steer_exceeds_physical_limit` 62 次（如 45.323>45.000）、`required_command_exceeds_clamp` 85 次、`required_steer_exceeds_limit` 30 次；1 个 UNKNOWN 是 `required_steer_inside_evidence_gap:31.992<36.925<=37.206`。
  - Tracking：17 次 `tracking_preview` 已计算（trace）；preview reasons include `joint_hard_constraint:preview_obstacle_clearance`；`max_wall_penetration_m` 0.4445–0.7388（PRODUCTION_ROUTE/ARC_ADAPTIVE），`max_cross_track_m` 0.2295（允许 0.5? preview ok 但 wall penetration）；`entry_route_start_heading_error` 25 次。
  - Distance/budget：`alignment_authorization.budget` max_rounds 4, max_total_distance_m 6.0, max_phase_distance_m 1.3；实际 `budget.rounds_used=1`, `distance_used_m=0.1861`, `remaining_distance_m=5.8139`, `can_start_round=true`；`max_selector_invocations=20` 实际 0；`poses_enumerated=107` 无截断；因此 alignment/recovery 预算未阻塞。
  - Speed：alignment round `stop_reason=overshoot`, `speed=0.0`, `collision_count=0`; no speed_limit/safety_stop event recorded; `brake` 等未见；`max_phase_sim_seconds=25`，实际 sim_seconds=2.2。
- Contradicting evidence：
  - 107 staging 的 99/6 分类没有调用 steering feasibility；它们的 `REVERSE_UNMEASURED` reason 是 `_no_forward_classification` 的几何分类，不是 `required_steer_exceeds_*` 数值判定。因此不能把 99/6 归因于“steering 数值超限”。
  - `entry_start_feasibility_initial`（round 前）reasons 中 preview 值为 0.061/0.059 等，round 后改善到 0.11/0.106；说明部分阻塞是真实几何余量而非代码异常。
  - `required_steer_exceeds_observed_response` 是基于 **forward** evidence 的 37.206 deg upper bound；LOOP-11 的 reverse qualification 尚未接入（H1 REFUTED），所以该数值不能证明 reverse 能力或说明 reverse 无法执行。
- Missing evidence：没有 `tracking_preview` 对 reverse 轨迹的结果；没有 speed-limit 事件日志（只有最终状态）；没有 `candidate_states` 之外的逐 route 失败明细（to 独立重算）；`entry_feasibility` 中 116 candidates 的 `route_length_m` 多数存在但未逐候选取出；`support_upper=37.2058` 与 `production route 40.121` 的原始 ratio 计算公式可复核（`closed_loop_evidence_from_analysis`），但 ROOT forwarded evidence 的唯一输入是 66 high-command forward samples + 352 qualified forward samples，未包含 reverse。
- Verification method：读取 `entry_feasibility.json` reason 计数；核对 `SteeringEvidenceValidityPolicy` 与 `ClosedLoopEvidence` 计算；对同一 final pose 在 `mirror`/offline 以 `planning_only` 复跑 `select_entry_route`（会产生 trace/无 motion，需注意只读）；重新计算 116 candidate preview/route（需要 route 点，见缺失）。
- Source：`entry_feasibility.json`; `entry_reachability.py:103-142,671-867,1369-1406,1409-1616`; `entry_maneuvers.py:2897-3274,5130-5153,5310-5583`; `entry_recovery.py:323-667`; `carla_cap07b03_align.py:9327-9393,9677-9756`; `reposition.json.evidence_budget`.
- Raw evidence：`alignment/entry_feasibility.json.{reasons,required_steer_deg,support_margin_deg,candidate_rejection_reasons,candidate_states}`; `alignment/reposition.json.{evidence_budget,evidence_age_at_each_selection_boundary}`; `alignment/result.json.{budget,rounds[0].execution,initial_rejection_reasons}`; `alignment/forward_staging_discovery.json.search_bounds`。

### H6：Restaging endpoint 是否满足 Entry start compatibility？
- **状态：UNKNOWN**
- Supporting evidence（为何目前无法判定/相关事实）：
  - LOOP-09 **没有任何 restaging endpoint 被选中/执行**：`reposition.json.attempts=[]`, `executed=false`, `selected=null`（recovery 提前 `no_forward_feasible_staging` 返回）；`evaluated_candidates[107]` 的 `candidate_id` 均为 null，无 qualification 记录。
  - 107 poses 从未进入 `select_entry_route`/`_qualify_production_entry_route_impl`（L3030）进行 `_start_compatibility` 检查（`entry_maneuvers.py:1069-1097` 要求 route 起点距 start pose ≤0.05 m 且首切线与 heading error ≤5°）；因此无 restaging endpoint 的 start compatibility 结果。
  - 当前 Alignment 终态通过 `evaluate_entry_start_feasibility` 的 route candidate 生成，但 116 候选中 25 个因 `entry_route_start_heading_error:...>5.0` 被拒（如 `ARC_INSERTION_s1.09` 5.775°）；这是**当前终态生成候选**的 start 约束证据，不是 restaging endpoint。
  - 终态 Alignment pose `(-4.0343,-17.2351,-88.959)` 在 `alignment` target tolerances 内（lateral -0.0343, heading 1.041°, longitudinal -0.0451, boundary 0.135, obstacle 1.867, inside_allowed_region=true, reference_inside_bay=false）且 `final_verification.stage=ALIGNMENT_COMPLETED`；但 Entry feasibility 仍 false 主要由 preview/steering/support 造成，不是 start_pose 约束（PRODUCTION_ROUTE 未报 start reason）。
- Contradicting evidence：
  - 没有反例（无 endpoint 被评估）。若把 `alignment/result.json.final_verification` 误读为 “Entry start compatible”，它只是 Alignment verification（`vln.parking.alignment_result.v1`），不等价于 Entry start compatibility。若把 `alignment/result.json.final_verification` 误读为 “Entry start compatible”，它只是 Alignment verification（`vln.parking.alignment_result.v1`），不等价于 Entry start compatibility。
- Missing evidence：任选 107 候选 endpoint 后的 Entry route 构建 + `_start_compatibility` 输出；reverse connection endpoint 的最终 pose（包括是否能在 stop/settle 后满足 0.05m/5°）；真实的 restage 执行记录（Kernel 未执行，无 `kernel_executions` 增量，仅 Alignment round 1 的 1 次）。
- Verification method：在离线用 `select_entry_route`/`evaluate_entry_start_feasibility` 对候选 pose 构造 route 并检查 `_start_compatibility`；或经授权后运行完整 recovery 并读取 `post_reposition_alignment` 与 `entry_feasibility_after_reposition`（本任务不执行 motion/不以代码修改“模拟”此结果）。
- Source：`entry_maneuvers.py:1069-1097,2897-3146,5741-5923`; `parking/entry_recovery.py:323-474`; `scripts/carla_cap07b03_align.py:6758-6848,9718-9756,8033-8108`。
- Raw evidence：`alignment/reposition.json.{attempts,executed,ok,reason,evaluated_candidates}`; `alignment/forward_staging_discovery.json.{status,selected,candidates,pose_dispositions}`; `alignment/entry_feasibility.json.candidate_states[].reasons`（25 个 start heading reason）; `alignment/result.json.{final_measurement,final_verification,initial_entry_feasibility}`。

---

## 7. Earliest failure event

按真实执行顺序的最早失败门槛：

1. **Alignment 起始位姿的 Entry feasibility（最早失败记录）**：`alignment/result.json.entry_start_feasibility_initial` = `ok=false`、`execution_ready=false`、`candidate_count=116`、`selection_status=UNKNOWN`、14 reasons（含 `APPROACH_POSE_d0.75_l+0.00_R3.583:joint_hard_constraint:preview_obstacle_clearance:0.061<0.2`、`ARC_INSERTION_s0.31:local_curvature_required_steer_exceeds_limit:47.1506`、`entry_route_not_execution_ready` 等）。该评估在 Alignment round 1 之前（初始位姿 `(-4.0344,-17.049,-88.8152)`），但现有 evidence 未保存其 wall time。
2. **Round 1 之后（终态）的 Entry feasibility 仍失败**：`alignment/initial_entry_feasibility.json` / `entry_feasibility.json`（`ok=false`, `execution_ready=false`, 116 candidates, 115 INFEASIBLE + 1 UNKNOWN；`PRODUCTION_ROUTE` required steer 40.121 vs support 31.9916/upper 37.2058；7 个 preview obstacle clearance 0.0–0.11<0.2；`entry_recovery_no_execution_ready_candidate`）。这是 recovery 的触发条件（脚本 L9718 `if final_verification.completed and not entry_feasibility.ok`）。
3. **Recovery 内第一次实际求值事件**：01:50:07.006 `production_route_builder` 内部 `entry_route_selector` 返回 `UNKNOWN` / failure `entry_recovery_no_execution_ready_candidate`（`reposition_performance.jsonl` 唯一一条 entry_route_selector 记录）。
4. **直接终止事件**：01:50:33.818→01:50:42.414 `discover_forward_staging_pose` 返回 `NO_FORWARD_FEASIBLE_STAGING`（107 poses, 0 executable, selector_invocations=0）；脚本 L6758-6848 将该状态写成 `reason=no_forward_feasible_staging`，recovery 以 `executed=false` 返回；最终 `SAFE_STOP`。

---

## 8. Direct trigger

- **直接触发链（均有源码/原始记录）**：`discover_forward_staging_pose` 对所有 107 个 forward-only staging poses 都未产生可执行候选（`executable_pose_count=0`, `candidates=[]`, `status=NO_FORWARD_FEASIBLE_STAGING`）→ `scripts/carla_cap07b03_align.py:6758-6848` 设置 `record["reason"]="no_forward_feasible_staging"` 并提前 `return ok=False` → `_execute_wide_reposition_recovery` 的 recovery 结果 `ok=false, executed=false, attempts=[]` → Alignment `stop_reason/error="entry_feasibility_unrecovered: no_forward_feasible_staging; ..."` → `alignment/result.json.status=PARTIAL, decision=SAFE_STOP` → `result.json.task_outcome=SAFE_STOP`, `parking_completed=false`。
- **直接原因不是**：selector 预算耗尽（0/20）、evidence 过期（age 218.6/1800 s）、CARLA collision（0）、车辆运动失败（Alignment round completed, overshoot, final stopped）、Entry 执行失败（Entry 未执行，`entry_executed=false`）。
- 107 个 pose 的直接筛选原因（按证据字段）：
  - 99 个：`_no_forward_classification` 几何判定 + 无 pure-forward maneuver（reason `reverse_steering_required_for_connection`）→ `REVERSE_UNMEASURED`；
  - 6 个：后向直线（lat≤0.05, heading≤5°）→ `REVERSE_REQUIRED` / `reverse_straight_only_connection`；
  - 2 个：forward_straight 位姿边界 clearance 0.0 < 0.1 → `GEOMETRICALLY_INFEASIBLE` / `staging_pose_boundary_clearance`。
- **注意**：`derived_forward_only_reposition_maneuvers` 空 → `_no_forward_classification` 是无 forward-only plan 时的**确定性兜底分类**（源码 L590-597），不是对 reverse trajectory 的评估结果。

---

## 9. Potential upstream causes（待 GLM 独立确认，不是本报告结论）

1. **几何可达性/Alignment 终态位置**：round 1 从 `(-4.0344,-17.049)` 前进 0.1861 m 至 `(-4.0343,-17.2351)`（`overshoot`，目标 0.15 m 路径参数），终态 boundary clearance 0.135 m（>0.1 容差），但 105 个 reference_grid pose 相对终态全部在后方/侧后方（longitudinal 全部 < -0.026）；`forward_only` 推导词汇（straight + 6 Dubins + S-curve + turn+S，rmin=3.3 m，budget 15 m）在这些 pose 上没有返回 maneuver。需要判断是否“几何上确实前向不可达”，还是 Alignment 终态/搜索域选择导致。
2. **Forward-only 设计开关**：LOOP-09 的 `_execute_wide_reposition_recovery` 调用 `discover_forward_staging_pose` 时 `forward_only_staging=bool(simulation_motion)=True`（脚本 L9747），且 discover 工具本身固定 forward-only；`reverse_support_status` 在 discovery/alignment script 被硬编码 `UNMEASURED_BY_RECORDER_CONTRACT`（`forward_staging_discovery.py:466-478`, script L7035-7044）。即使 LOOP-11 已后有 reverse qualification，LOOP-09 的 forward-only 分支不会读它。
3. **Entry start（Alignment 终态）本身的可行性**：round 前/后 `entry_start_feasibility` 都 false；`PRODUCTION_ROUTE` 需求 40.121° 超过当前 forward evidence 的 upper 37.2058°（support lower 31.9916°），大量候选 `required_command_exceeds_clamp`/`required_steer_exceeds_physical_limit`；preview obstacle clearance 0.0–0.11<0.2。需独立判断这是因“真实够不到”还是“forward evidence 覆盖/Alignment 终态/geometry 选择”叠加。
4. **证据时间线**：LOOP-09 01:34–01:53 UTC 发生在 LOOP-11-05 15:01 UTC 之前；因此任何“LOOP-11 qualification 已经可以解锁 LOOP-09”的假设都至少缺一个时间/接线前提。
5. **当前 worktree 改动**：`forward_staging_discovery.py`、reverse_*.py、reposition_*.py 等均为 untracked/modified 状态（HEAD 未包含）；必须确认 LOOP-09/11 运行时实际加载的是同一份工作区文件（`run_meta.git_head=62864eb` 只说明 git HEAD，不自动证明 untracked 文件内容；现有 `alignment/result.json.git.status_short_count=476` 记录运行时有未提交文件）。source 行号可能随未提交改动变化。

---

## 10. Secondary failures / limitations

- `entry_feasibility` 唯一 UNKNOWN 候选 `ARC_ADAPTIVE_SOLVED_R3.992`：`required_steer_inside_evidence_gap:31.992<36.925<=37.206`；其他 115 个 INFEASIBLE。`entry_candidate_feasibility_unknown` 出现在 final reasons（但主因仍是 `entry_recovery_no_execution_ready_candidate` + `no_feasible_executable_entry_candidate`）。
- 25/116 candidates `entry_route_start_heading_error:...>5.0`；21/116 `route_length_exceeds_budget`；32 `trajectory_sampling_coarse`；`PRODUCTION_ROUTE` 也有 `trajectory_sampling_coarse:long_chords_across_turn=1`。
- Alignment round `stop_reason=overshoot`, `phase_success=false`（`moved_m=0.1861` vs plan length 0.15 m；`longitudinal_error=-0.0451` 在 ±0.08 容差内，`final_verification.stage=ALIGNMENT_COMPLETED`，所以 Alignment 阶段本身判 PASS/COMPLETED；但 overshoot 消耗边界余量是上游限制因素之一）。
- `alignment/steering_calibration.json` `SKIPPED_SIMULATION_DEVELOPMENT`（不是 forward/reverse calibration 结果）。
- 历史 GLM 报告 `docs/evidence/CAP-SIM-LOOP-09-RCA-GLM-REPORT.md`（untracked）中的某些描述（如 pose family 计数“84 网格 +21 直行”）与 raw `forward_staging_discovery.json`（105 reference_grid + 2 forward_straight）不一致；它未作为本报告输入。本报告所有数值均从当前 raw JSON 独立计算。
- `alignment/entry_feasibility.json` 与 `initial_entry_feasibility.json` 逐字节相同；`entry_recovery.json` 与 `reposition.json` 逐字节相同（都是同一对象写两次）；理解时间时不要把文件名“initial”当作 round 前（round 前是 `entry_start_feasibility_initial` 字段）。

---

## 11. Missing evidence / unreadable evidence

- **未缺失/可读**：两个 evidence 目录均存在且所有引用 JSON 可读；`reproduced_analysis/` 可读；LOOP-11 的 `raw_transactions/raw_records/reverse_*` 完整；LOOP-09 的 `forward_staging_discovery/entry_feasibility/reposition_performance/result` 完整。
- **明显缺失**：
  1. LOOP-09 105 个 reference_grid pose 的 forward-only maneuver 逐族尝试日志（`forward_plan_reasons=[]`、`forward_plan=null`）：无法仅从 evidence 列出每个 Dubins/S 词/半径的失败原因；只能从源码+几何复算推断。
  2. LOOP-09 116 Entry 候选的完整 route 点序列未保存在 `entry_feasibility.json`（只有 `candidate_states` 摘要与部分 `tracking_preview`）；因此 `preview_obstacle_clearance` 的 0.11/0.106/0.061 等只能接受 evidence 值，无法从该文件逐点复算（除非从 `kernel_bridge_transactions.live.jsonl` 或 route audit trace 中找路线点；本报告未声称独立复算该预览值）。
  3. LOOP-09 的部分 wall-clock：01:47:03→01:50:07、01:50:42→01:53:43 的细粒度事件（如 initial feasibility 精确时刻、post-recovery 收尾）没有在现有 JSON 中逐个时间戳记录；只能给出时间下界与最终时间。
  4. LOOP-11 R2 qualification 与 motion ledger 的连接：qualification 输出 `metadata.maneuver_identity_boundary.motion_ledger_available=false`，而 `motion_ledger.json` 存在且 `ledger_supports_all_verified_samples=true`；没有证据表明 qualification 曾消费 ledger（代码也确认 ledger 在 qualification 之后生成）。
  5. 没有 reverse trajectory evaluator / reverse tracking preview / reverse swept-hull clearance 的真实运行结果或接口参数；没有 qualification→production 的 integration contract 或调用日志。
  6. 没有 LOOP-09 之后使用 LOOP-11 结果的重跑证据（LOOP-11 05 的时间晚于 LOOP-09；不存在 post-LOOP-11 staging run evidence 在两个目录中）。
  7. `reproduced_analysis/` 与顶层的差异仅为时间戳/浮点末位（见 §2.1），不是缺失；但其中的 `checked_at_utc` 与顶层略不同，引用 age/status 时以原始顶层文件为准。
- 本项目任务是只读，**未执行任何 motion（NO）**、**未修改源码（NO）**、**未修改 Agent-Kernel（NO）**；仅运行了离线 Python 解析/算术/JSON 读取和 `git status`/`ps`/`grep` 等只读命令。

---

## 12. GLM-5.3 independent investigation checklist

1. **接线核查（H1）**：用 AST/import graph 验证 `reverse_qualification`/`reverse_response_analysis`/`reverse_evidence` 是否真无生产消费者；检查 `forward_staging_discovery.py:448-478` 与 `carla_cap07b03_align.py:7035-7044` 的 `reverse_support_status` 是否仍硬编码 `UNMEASURED_BY_RECORDER_CONTRACT`；核对 LOOP-09/LOOP-11 UTC 时间线。
2. **selector=0 复现（H2）**：以 LOOP-09 round 后 pose `(-4.0343,-17.2351,-88.959)` 为 current，使用 `_no_forward_classification` 与 `_generate_pose_records` 参数（`entry_restaging.py:36-46`）离线重建 107 pose，核对 99/6/2 与每 pose 的 reason/clearance；检查 `forward_staging_discovery.py:590-597,801-805,864-883,1227-1230`，解释 `restaging_plan_evaluations=107` 只是 `len(pose_records)`。
3. **区分两个 selector**：检查 `reposition_performance.jsonl` 中 01:50:07–01:50:33 的 1 次 `entry_route_selector`（当前位姿 116 Entry candidates）与 01:50:33–01:50:42 的 forward staging pose selector（0 次）是否被报告混写；不要把 `production_route_builder` 的 1 次选择当作 pose selector 调用。
4. **Reverse 能力充分性（H3）**：用 75 个 `reverse_evidence.json` samples 自行复算 0.6/0.9 两档 per-bin curvature/yaw response、stdev、CV/CI；判断 `reverse_qualification.py` 的阈值/输出是否足以给 trajectory evaluator 提供 `command→curvature`、tracking preview、swept clearance；标注未测 bins `0.05–0.50` 与 0.6→0.9 非线性/高 dispersion 的外推风险；检查 `motion_ledger` 是否被 qualification 使用（证据是 `motion_ledger_available=false`）。
5. **几何/clearance 复核（H4）**：用 `forward_staging_discovery.json` 校验 2 个 boundary=0 的 forward_straight；用 `parking_geometry.footprint_clearance/footprint_polygon_clearance/path_clearance` 对 105 grid pose 复算；尝试从 `entry_feasibility.json`/`reposition_performance.jsonl`/`kernel_bridge_transactions.live.jsonl` 找回 116 候选 route 点，独立重算 `preview_obstacle_clearance` 0.0–0.11；检查 `entry_clearance._swept_pair_cells` 是否在 staging prefilter 被调用（证据显示未调用）。
6. **Steering/tracking/budget 复核（H5）**：核对 `entry_feasibility.json` reasons 计数（89/85/62/32/30/25/21/7/36+）；用 `closed_loop_evidence_from_analysis` 解释 support lower 31.9916/upper 37.2058 与 required 40.121；核对 `budget`（0.1861/6.0）、`max_selector_invocations=20` 未用；区分“forward evidence 超限”与“reverse 未接入”。
7. **Entry start compatibility（H6）**：检查 `_start_compatibility`（`entry_maneuvers.py:1069-1097`）和 25 个 `entry_route_start_heading_error`；确认 107 pose 没有任何 endpoint Entry route/run；不要用 Alignment `final_verification` 冒充 Entry start compatibility。
8. **上游假设复核**：独立检查 Alignment 终态/overshoot（`rounds[0].execution: 0.1861 m, stop_reason=overshoot`）、终态 `boundary_clearance=0.135` 与 105 grid pose 相对几何；决定最小根因是“forward-only 词汇/预算不可达 + Alignment 终态靠近边界”还是“reverse 能力未接入/未评估”。
9. **工作区/可复现性**：确认 `git status --short` 中 `forward_staging_discovery.py` 等为 untracked/modified（非 HEAD 提交）；核对 `git status` 在本次调查前后无额外变化（除本报告新增）；用 `reproduced_analysis/` 的差异只限时间戳/浮点末位的事实作为可复现性检查。
10. **证据完整性**：接受本报告 §11 列出的缺失项（107 forward 尝试明细、116 route 点、reverse trajectory evaluator 结果、qualification-ledger 连接），不要从历史 GLM 报告（含 family 计数不一致）补足；如需新数据，应按项目授权流程在后续任务中明确范围，不在本只读任务内执行 motion 或改阈值。

---

## Appendix — key evidence fingerprints (sha256)

```
5429b62588c3174ee3271230bd4f6a343a5a56661f11d3fc3f8ec57b9de469b5  docs/evidence/cap-sim-loop-11-wp1-05/raw_records.json
91be03110e2e63675996b76ee9e35306906f08168fa571539627b9808040813b  docs/evidence/cap-sim-loop-11-wp1-05/raw_transactions.json
fc3d113b404ed8e2530307b7dbf7b2f8f095096c3174420b0626bd6d1f33c423  docs/evidence/cap-sim-loop-11-wp1-05/reverse_evidence.json
b507ec606d72c0751bde3565a246d662262562e01baff8cadb6eefc06fc3d29e  docs/evidence/cap-sim-loop-11-wp1-05/reverse_analysis.json
8655a6c1544e5b0f680fd5bd2ec2e248a90c1a6da77e22c534150199fa2cc418  docs/evidence/cap-sim-loop-11-wp1-05/reverse_qualification.json
ba1591b1cbb45a825593a365481887bfcc8fa66d998b62607601cabef16eba08  docs/evidence/cap-sim-closed-loop-09-20261218-013417/alignment/forward_staging_discovery.json
431097f674d92793bdfe61ac15800dfd581de59f2a59214b33861ef36329dd86  docs/evidence/cap-sim-closed-loop-09-20261218-013417/alignment/entry_feasibility.json
60b7a09f1d66ab138c9c5218ac951bdbb86be3dddb6c860b33df4b229b50d7a8  docs/evidence/cap-sim-closed-loop-09-20261218-013417/alignment/result.json
```
