# CAP-18.03-08-42 — Production Steering Evidence Acquisition 实施报告

日期：2026-12-16  
范围：离线实现与测试；未启动 CARLA 车辆运动，未创建真实 Kernel Session/Permit/HMAC，未修改 Agent-Kernel。未降低 `min_high_command_samples=50`、`min_high_command=0.6`、`min_usable_samples=200`、TTL（1800 s）、转向/速度/间隙/距离等任何既有阈值。

## 1. 实际修改文件

- 新增：`src/vln/carla/steering_calibration.py`
  - 动态校准轨迹资格化（当前实测 pose + 当前场景几何）。
  - 证据样本统计与 provenance 审计/分组。
  - 复用既有 `steering_response_analysis` + `closed_loop_evidence_from_analysis` 构建证据，不重写 analyzer。
- 修改：`scripts/carla_cap07b03_align.py`
  - `_fresh_steering_evidence` 保持原 analyzer/证据契约与 TTL，增加 experiment provenance 过滤、session 隔离和分组统计元数据。
  - 新增 `_execute_qualified_calibration`、`_ensure_steering_evidence_for_entry` 等生产编排函数。
  - 在 Alignment 初始 Entry feasibility 检查前（`main()`）接入条件式 acquisition；在 `_execute_wide_reposition_recovery` 证据门槛前接入单次 acquisition，消除 Reposition 证据死锁。
  - `_drive_alignment_phase` 增加 operator abort 支持（原有制动/停止路径不变）。
- 新增测试：`tests/vln/test_cap18_03_08_42_steering_calibration.py`（29 项，离线）。
- 新增：本报告。

## 2. 生产调用链

1. `scripts/carla_cap08c02_live_parking.py` → `_run_alignment` → `carla_cap07b03_align.main()`。
2. `main()` 在初始 Entry feasibility 检查前探测当前 Session 的新鲜 steering evidence：
   - 已有 `live_eligible` 证据 → 跳过校准。
   - 证据不足（如 CAP-40E 的高命令样本 0）→ 进入动态校准资格化。
3. 资格化通过后才构建现有 `experiment_driver` 请求：`DriverExperiment` → `capture_driver_configuration` → `build_driver_request` → `register_driver_permit` → Host-signed AgentIntent v2 → `parking.move` 单次 Permit → bridge → 现有 Alignment handler（仅 steer override，throttle/brake 与所有安全门不变）。
4. 执行后重新采集 bridge 事务，重新运行原 `steering_response_analysis` analyzer 与原 `closed_loop_evidence_from_analysis` 完整契约；同时要求本次校准 experiment 自身提供 ≥50 个 high-command 样本。任一环节失败保持 SAFE_STOP，不自动重试。
5. `_execute_wide_reposition_recovery` 在进入 staging 搜索/Reposition 前若证据不满足，同样尝试一次上述 acquisition；失败仍返回 `telemetry_evidence_unavailable`，不进入规划/运动。

## 3. 动态轨迹资格化（Task B）

`steering_calibration.qualify_calibration_trajectory` 在实测 pose 上生成有限 forward 候选（总距离 1.8 m、5×3 s、≤0.9 normalize、速度上限取生产 Alignment 0.12 m/s 且 ≤实验上限），并逐候选检查：

- 局部自由空间：生产 `nav01b.safety_check`（ray/floor）注入 `scene_probe`，缺失/异常/未知/blocked 均拒绝。
- 预测 swept footprint：复用 `reposition_maneuvers.RepositionManeuver` + `sample_maneuver` 采样。
- 障碍物/车位边界 clearance：`footprint_clearance` / `footprint_polygon_clearance` / `path_clearance` + footprint 内含检测；保持原 tolerance 值。
- 曲率/转向限制：逐段 arc 曲率 + `turn_metrics` + wheel 角上限。
- 速度/距离/时间预算：1.8 m；单步 ≤3 s；总时长 ≤20 s；speed cap ≤实验/生产限制。
- 车辆停止与 heading 兼容：要求车辆已停稳、forward-only。
- 终点停止走廊：末端沿 heading 延长停止走廊并检查障碍/边界/footprint。
- 证据 deadline 与后续消费余量；deadline 缺失/过期/不足均拒绝。
- 预检理论最大样本数：`theoretical_max_samples=300`（15 s / 0.05），若低于 200 或 high-command 预算不足直接拒绝；执行后用实际可用样本数验收。

## 4. Kernel 授权与生命周期（Task C）

- 每次校准是一个独立 bounded 事务：独立 request_id / intent_id / 单次 Permit / 当前 session_id 与 context_revision；记录 `request_id`、`intent_id`、`capability_id=parking.move`、`target`、round provenance、spec/schedule digest、configuration hash。
- 复用现有 `production_experiment_from_permit`、Host-signed v2、bridge permit 校验、现有 throttle/brake 控制路径与 Alignment handler；不新增第二套授权/控制器。
- 失败闭合：transport timeout、bridge unresolved、`authorization_verified != True`、transaction binding 不一致、`stop_verified != True`、vehicle 未确认停止、碰撞/safety_stop、telemetry unhealthy 全部返回 SAFE_STOP，且不继续 Entry/Reposition。
- operator abort：支持 callable/Event；在 `_drive_alignment_phase` 每 tick 检查，触发后走原制动与停止循环；校准执行前/执行中断均 fail-closed 并验证停止。

## 5. 样本、方向与 provenance（Task D/E）

- 统计显式区分：原始 telemetry、paired、forward-qualified、usable steering-response、high-command、left/right、ordinary samples、experiment samples、按 experiment_id 分组，以及各组 high-command response ratio 统计（p10/median/p90）。
- experiment-tagged 样本必须 `tag_status=COMPLETE`、必备 tags 完整、transaction identity 一致、configuration hash 一致、session 匹配、request/intent 一致；缺失或不一致在进入证据前剔除并记录审计。无效 experimental transaction 整笔样本拒用。
- 既有 analyzer 的 `left_right_difference` 仅为描述性统计，support envelope 使用 pooled qualified forward high-command samples；因此不强制双方向，但只覆盖单方向时明确记录 `ONE_SIDED` 且 `bidirectional_calibration_claimed=false`，完成状态标为 `CALIBRATION_COMPLETE_ONE_SIDED_EVIDENCE_VALID`，不宣称通用双向标定。
- 受控实验样本与普通任务样本在 metadata/accounting 中分组保留；不宣称二者代表同一执行能力。校准完成额外要求 calibration experiment 组 high-command ≥50。

## 6. CAP-40E 重放结果

使用 `artifacts/cap-18-03-08-40e-live-01/run-01/approach/kernel_bridge_transactions.jsonl`（捕获时间 + TTL 内重放）：

- 原始记录 379，paired 379，forward-qualified 373，usable steering-response 373，high-command **0**，max |steer| **0.297285**。
- 仍被拒绝：`ValueError: high-command samples insufficient: 0<50`，不产生证据、不伪造校准结果、不把历史数据拼入当前 Session。

## 7. 生命周期检查（Task F）

检查 CAP-40E `run-01/result.json`：

- `status=SAFE_STOP`；`alignment/result.json` 为 `entry_feasibility_unrecovered: telemetry_evidence_unavailable`。
- live parking 关闭路径：`session_closure.close_succeeded=true`、`state_after_close=DESTROYED`、`close_reason=SAFETY_STOP`；`cleanup.leftover_vln_actors=0`、`settings_restored=true`。未通过 kill 或清 `vln_` actor 掩盖生命周期。
- 新校准复用当前 Session/bridge/host/client，不创建新 Session/Host/bridge；`_fresh_steering_evidence` 仅读取当前 bridge transactions，并拒绝 session 不匹配的样本/事务；bridge unresolved 时拒绝新执行。

## 8. 测试与结论

- 新增测试：29 passed（覆盖 13 项离线验证：跳过/请求校准、无安全空间、footprint/边界/障碍冲突、<50 样本、单方向覆盖、provenance 缺失、TTL 过期、deadline 过期、permit 无效/重复/unresolved/停止未确认、operator abort、分组可追溯、main 生产接线、skip/failure 分支、CAP-40E 重放）。
- 既有回归（均离线执行通过）：
  - Alignment/Recovery/CAP-38/40A/40A-R1/40C/40D + 40B + CAP-30 + CAP-35：155 passed。
  - 其余加载 Alignment 脚本的回归（含 CAP-16/A-02/A-03B、bridge authorization、lifecycle、telemetry、restaging 等）：163 passed。
  - CAP-16 steering experiment/telemetry fail-closed：103 passed。
  - 新增 + normal entry authorization：35 passed。

### 说明与边界

- 在 CAP-40E 的 bay03 实测 staging pose（x≈-4.0002, y≈-17.1467, yaw≈-88.94°）上，车头距 bay 边界仅约 0.223 m；任何 1.8 m forward 高转向轨迹都会在进入许可 clearance 前触碰 bay 边界，因此动态资格化会返回 SAFE_STOP。这是当前场景无安全校准轨迹的正确 fail-closed 结果，不代表能力缺失；在具备安全自由空间的场景/pose 上资格化可通过（离线自由空间用例 300 样本理论/预期）。
- 自动校准沿用既有 Host-signed AgentIntent v2 实验授权路径；若生产 Host 未配置 signer/authorization，校准在执行前/执行中 fail-closed（不退回未签名路径）。
- 未进行真实 CARLA 运行；真实运行需在实现和独立复核通过后另行申请授权。
