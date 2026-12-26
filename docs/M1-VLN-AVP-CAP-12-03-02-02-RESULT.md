# CAP-12-03-02-02 — W7 Full Production Parking Validation Report

任务性质：单次真实 CARLA 0.10.0 完整生产泊车 Episode。  
执行前已获得用户明确授权；未修改生产代码、配置、阈值或历史 evidence。  
本报告只汇总本次新产生的 Episode。

## A. Run Identity

| 项 | 值 |
|---|---|
| Episode ID | `cap12-03-02-02-w7-full-parking-r1` |
| Agent-Kernel Session ID | `cap12-03-02-02-w7-full-parking-r1` |
| Start (UTC) | 2026-11-11T10:20:27.866408Z |
| End (UTC) | 2026-11-11T10:24:52.242512Z |
| Duration | 264.376 s（约 4 分 24 秒） |
| Git branch | `cap-07b-06-final-parking` |
| Git HEAD | `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| Worktree | dirty（592 项；与运行前一致，运行未修改代码/配置） |
| Scenario config | `configs/cap12_02_01_recovery_s4.json` |
| Scenario config raw SHA-256 | `167accdbe84c4650671f466cf2349c00c6db8eb54d5d9212d06245ed2bcd0a6a` |
| Scenario `scenario_config_hash` | `5c98d655f648f378abf8cfe69835dd282e0e7b4bbc01c6df51acbfcf423b54b5` |
| Memory | disabled（`memory.enabled=false`，baseline） |
| Endpoint override | none（`validation_approach_endpoint_override=null`） |
| CARLA | 0.10.0，`Carla/Maps/UndergroundCarPark` |
| Taichu model | ZDTaichu5.0-9B（`http://127.0.0.1:8100/v1/chat/completions`） |
| Kernel host | `/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host`，sha256 `7b128b8a…edb07` |
| Evidence directory | `docs/evidence/vln-avp-cap-12-03-02-02/w7_full_parking_r1/` |

实际执行命令：

```bash
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08c02_live_parking.py \
  --scenario-config configs/cap12_02_01_recovery_s4.json \
  --session-id cap12-03-02-02-w7-full-parking-r1 \
  --output-dir docs/evidence/vln-avp-cap-12-03-02-02/w7_full_parking_r1 \
  --binding-recovery-max-views 3 \
  --binding-recovery-min-vacant 2 \
  --max-new-tokens 4096 \
  --model-timeout 240 \
  --experiment-group baseline
```

退出码：`0`。

Pre-run readiness（运行前只读检查摘要）：

| 项 | 结果 |
|---|---|
| Git | branch/HEAD 同上；工作区 dirty；未执行 reset/clean/stash/checkout/commit/push |
| sibling Agent-Kernel | `git status --short` = 0 项 |
| Scenario | 文件存在；raw SHA-256 `167acc…`；生产 `scenario_config_hash` `5c98…`；spawn `(-4.2,-11.7,6.7,-83°)`；target bay03/park_slot；obstacle bay11；无 endpoint override 字段 |
| CARLA | 0.10.0，`127.0.0.1:2000`，`UndergroundCarPark`；16 actors（15 traffic_light + 1 spectator），0 vehicle/walker/vln_ actor，28 spawn points |
| Taichu | `127.0.0.1:8100`，GET `/v1/models` = 200，model `ZDTaichu5.0-9B` |
| Kernel host | 存在，sha256 `7b128b8a…edb07`，与历史 w7 运行一致 |
| 冲突检查 | 无其他 live_parking/navigate/planner_bridge/kernel_host 进程；无 CARLA 客户端连接 |
| 证据目录 | `docs/evidence/vln-avp-cap-12-03-02-02/w7_full_parking_r1/` 运行前不存在 |
| 车辆运动授权 | 用户明确授权：“对于所有需要授权的命令，都给予授权”；记录于 `authorization.json`（authorized_utc `2026-11-11T10:20:22Z`） |

说明：任务书中的“配置 SHA-256 `5c98…`”对应生产 `ParkingScenario.config_hash`（历史 evidence 的 `scenario_config_hash`）；配置文件的原始字节 SHA-256 为 `167acc…`。两者均已记录在 `authorization.json` 中，场景字段与规范 w7 完全一致。

## B. Overall Result

**`PARKING_COMPLETED`**

判定依据：

- `final.gate.decision = PARKING_COMPLETED`
- `final.gate.parking_completed = true`
- `final.final_parking_verified = true`
- `FinalParkingVerifier` 30/30 checks 全部通过
- `ParkingCompletionGate` 30/30 checks 全部通过
- 全程 0 碰撞
- 最终停车满足位置/航向/边界/障碍物门槛
- Agent-Kernel Session 正常关闭

注意：`verifier.parking_completed=false`，而 `gate.parking_completed=true`。这符合架构约定：FinalParkingVerifier 只给出验证结论，`parking_completed=true` 由 ParkingCompletionGate 写入。

## C. Stage Results

| Stage | Result | Key Evidence | Failure / Stop Reason |
|---|---|---|---|
| Target Binding | PASS | 2 accepted / 0 excluded，`VACANT_SUFFICIENT`，bay03，identity CONFIRMED；critical occlusion 0.032292 / 0.022917 | 无 |
| Target Verification | PASS | attempt 1 默认双视角被遮挡（0.621875 / 0.721875）且未调用模型；attempt 2 几何选择 recovery_377 / recovery_319（0.003125 / 0.00625），`TARGET_CONFIRMED` | 无（生产 recovery 正常介入） |
| Approach | PASS | 1 个真实模型 round、1 个 Kernel 运动段、5.4502 m；实际终点误差 0.0446 m / -1.234°，`goal_reached` | 无 |
| Alignment | PASS | `ALREADY_ALIGNED`；0 次运动；lateral 0.0153 m / heading -1.2341°；initial = final | 无 |
| Entry | PASS | 4 段、4 次 Kernel 运动、12.5690 m；最终 0.0531 m / 3.4567°，boundary 0.052 m，obstacle 0.751 m，footprint inside，0 碰撞 | 无 |
| Pose Refinement | PASS | 2 次 Kernel 运动、3.5952 m；boundary 0.052 → 0.160 m；heading 3.4567 → 2.1512°；center 0.1096 → 0.0591 m | 无 |
| Final Verification | PASS | 30/30；最终 0.0592 m / 2.1512°，boundary 0.160 m，obstacle 0.964 m，0 碰撞，10 个稳定样本 | 无 |
| CompletionGate | PASS | `PARKING_COMPLETED`，`parking_completed=true`，30/30 | 无 |

完整阶段链（`result.json.stage_revisions`，context revision 1→18）：

`TARGET_BINDING → APPROACH → TARGET_VERIFICATION → ALIGNMENT → ENTRY → POSE_REFINEMENT → FINAL_VERIFICATION → COMPLETED`

## D. Geometry and Execution Analysis

### D.1 Approach：预测终点 vs 实际终点

来源：`approach/approach_endpoint_plan.json`、`approach/approach_endpoint_verification.json`、`approach/result.json`。

| 项 | 值 |
|---|---|
| 选中 endpoint | `staging_s0.550_l+0.000`，`(-4.0, -17.19, -90.0°)`，source `alignment_acceptance_envelope` |
| endpoint 规划 | `candidate_count=15`，`feasible_count=4`，`validation_override=false`，`forced=false` |
| 规划理由 | Entry steering 40.121°（margin 4.879°），alignment `ALREADY_ALIGNED`，entry route 8.0816 m |
| 实际终点 | `(-3.985, -17.148, -91.234°)` |
| 位置误差 | `0.0446 m`（dx 0.015 m，dy 0.042 m） |
| 航向误差 | `-1.234°` |
| 验收容差 | 0.1 m / 1.5° → **通过** |
| 运动 | 1 个 Kernel 段，`moved_m=5.450203` |

### D.2 Alignment：预测修正 vs 实际修正

来源：`alignment/result.json`、`alignment/alignment_state_initial.json`、`alignment/alignment_state_final.json`。

| 项 | 值 |
|---|---|
| decision | `ALIGNMENT_COMPLETED` |
| 预测 | `ALREADY_ALIGNED`，`prediction_source=actual_pose_no_alignment_motion` |
| 实际 | initial = final，0 rounds，0 Kernel executions |
| lateral error | 0.0153 m |
| heading error | -1.2341° |
| boundary clearance | 0.239 m |
| obstacle clearance | 1.845 m |

Alignment 没有产生额外运动；Entry 直接从 Approach 实际停止姿态开始。

### D.3 Entry：预测转向 vs 实际转向

来源：`entry/entry_route.json`、`entry/result.json`、`entry/geometry_audit.json`。

- 路线：`bay03-entry-549f54b52af4`，长度 8.1239 m，两段：`ARC_ENTRY` 4.2 m + `FINAL_STRAIGHT` 3.9239 m。
- 预测几何最大 required steer：**40.121°**。
- 生产 steer 上限：**45°**。
- 预测 steering margin：**4.879°**。
- `kinematically_feasible=true`；`min_radius_m=3.56`；`max_turn_deg=2.5`。
- 实际下发转向命令（`command.steer` 归一化值 × 45°）峰值：

| Entry 段 | 实际命令峰值 | 折合角度 |
|---|---:|---:|
| ARC_ENTRY | 0.8171 | 36.770° |
| FINAL_STRAIGHT | 0.8663 | 38.983° |
| TERMINAL_REVERSE_ALIGN | 0.5630 | 25.335° |
| TERMINAL_FORWARD_RETURN | 0.1563 | 7.034° |

实际命令峰值 **38.983° < 45°**，未触发 `required_steer_exceeds_limit`；实际命令峰值相对 45° 上限的余量为 **6.017°**。  
说明：这是 CARLA 控制命令的峰值，不是轮胎转角测量；系统没有独立的转向状态反馈，因此不宣称二者是同一物理量。

Entry 运动与结果：

| 段 | 相位 | moved_m | wall_s | 碰撞 |
|---|---|---:|---:|---:|
| 1 | ARC_ENTRY | 3.9198 | 3.038 | 0 |
| 2 | FINAL_STRAIGHT | 3.8716 | 2.972 | 0 |
| 3 | TERMINAL_REVERSE_ALIGN | 2.4002 | 3.183 | 0 |
| 4 | TERMINAL_FORWARD_RETURN | 2.3774 | 3.740 | 0 |
| 合计 | — | **12.5690** | — | **0** |

Entry 终态：`0.0531 m / 3.4567°`，boundary `0.052 m`，obstacle `0.751 m`，footprint inside bay。

### D.4 Pose Refinement：before / after

来源：`refinement/refinement_initial.json`、`refinement/refinement_final.json`、`refinement/refinement_rounds.json`、`refinement/result.json`。

| 项 | before | after |
|---|---:|---:|
| 真实 bbox boundary clearance | 0.052 m | **0.160 m** |
| 到 bay 中心距离 | 0.1096 m | **0.0591 m** |
| 航向误差 | 3.4567° | **2.1512°** |
| boundary clearance | 0.052 m | **0.160 m** |
| obstacle clearance | null（refinement 初始未测） | **0.964 m**（FinalParkingVerifier 实测） |
| footprint inside bay | true | true |
| 碰撞 | 0 | 0 |

- 2 轮：`TERMINAL_REVERSE_ALIGN` 1.8013 m + `TERMINAL_FORWARD_RETURN` 1.7939 m = **3.5952 m**。
- 2 次 Kernel-authorized motion，全部 `status=completed`。
- `boundary_recovery_gate`：`allowed=true`，`guard_floor_m=0.051`。

### D.5 Final position / heading / clearance

来源：`final/final_verification_result.json`、`final/carla_final_state.json`。

| 项 | 值 | 门槛 |
|---|---:|---|
| 到 bay 中心 | **0.0592 m** | 0.25 m |
| 航向误差 | **2.1512°** | 5.0° |
| boundary clearance | **0.160 m** | ≥ 0.05 m |
| obstacle clearance | **0.964 m** | ≥ 0.2 m |
| footprint inside bay | true | required |
| 速度 | 0.0 m/s | stopped |
| 稳定性 | 10 样本，drift 0.0 m / 0.0° | stable |
| 碰撞 | 0 | required |

## E. Kernel Authorization Audit

### E.1 Session

- 成功 `session.create`：**1 次**（trace `session.create`，accepted=true，state READY，context revision 0）。
- Kernel host stderr 明确记录：`persistent session created session_id=cap12-03-02-02-w7-full-parking-r1`，随后 `persistent session closed`。
- 导航子进程曾发起一次重复 `session.create`，被 Kernel 以 `session-exists` 拒绝；随后改用 `session.get`，`created_by_this_run=false`。**没有创建第二个 Session**。
- Session close：accepted=true，`state_after_close=DESTROYED`，`close_reason=SUCCESS`。
- close 后 `session.get` 返回 `session-closed`，符合预期。

### E.2 Authorized motion

| 阶段 | unique request_id | 次数 | authorized | status | moved_m |
|---|---|---:|---|---|---:|
| Approach | `carla-02-r01-req-84150843` | 1 | true | completed | 5.4502 |
| Entry | `cap07b-04-s01-req-84151376` | 1 | true | completed | 3.9198 |
| Entry | `cap07b-04-s02-req-84151708` | 1 | true | completed | 3.8716 |
| Entry | `cap07b-04-t03-req-84152048` | 1 | true | completed | 2.4002 |
| Entry | `cap07b-04-t04-req-84152422` | 1 | true | completed | 2.3774 |
| Refinement | `cap07b-05-r01-req-84152880` | 1 | true | completed | 1.8013 |
| Refinement | `cap07b-05-r02-req-84153381` | 1 | true | completed | 1.7939 |
| **合计** | — | **7** | **全部 true** | **全部 completed** | **21.6144** |

- Alignment：0 次运动（ALREADY_ALIGNED）。
- Kernel trace：`carla.execution` 7 次、`carla.bridge_request` 7 次，与 7 个 unique request 一致。
- 未发现 `authorized=false`、denied 或未授权运动。
- `single_use_permits=true`；bridge token 未写入证据（`token_recorded=false`）。
- Entry / Refinement authorization 明确 `single_use=true`、`executes_motion=false`、`permits_parking_completed=false`；Alignment authorization 同样 `single_use=true`、`executes_motion=false`，且没有 `permits_parking_completed` 字段。三者均不授予 `parking_completed` 写入权。
- `ParkingCompletionGate` 是唯一写入 `parking_completed=true` 的组件。

### E.3 Collision and cleanup

- 碰撞传感器：`sensor_available=true`，monitoring start frame 84151371，first motion frame 84151376，current frame 84153911；task events 0，verification events 0，`evidence_gap=false`。
- 结构化 cleanup：`destroy_errors=[]`，`leftover_vln_actors=0`。
- 运行后世界：16 actors（15 traffic_light + 1 spectator），**0 vehicle，0 walker，0 vln_ actor**。
- 运行日志末尾出现 6 条 `ERROR: failed to destroy actor ...` 控制台消息（actor 1112/1113/1116/1122/1123/1124）。结构化 cleanup 和运行后世界均无残留；这是进程退出阶段的销毁顺序/重复销毁日志，不影响运动安全或最终状态，但建议后续单独确认清理顺序。

## F. Failure Analysis

本次**没有失败阶段**，不适用“首个失败阶段”分析。

需要记录的非失败观察：

1. **Target Verification attempt 1 被遮挡**：默认双视角 critical occlusion 0.621875 / 0.721875，生产逻辑直接 skip，未调用模型；随后几何选择的 recovery 视图 0.003125 / 0.00625 成功。这是既有生产 recovery 行为，不是新瓶颈。
2. **重复 `session.create` 被拒绝**：导航子进程尝试创建同名 Session，Kernel 返回 `session-exists`，代码自动回退到 `session.get`（`scripts/carla_vln_navigate.py:4791-4810`）。没有产生第二个 Session。trace 中出现一个 `error` 状态 span，属于已处理的预期路径，可作为后续可观测性清理项。
3. **退出阶段 destroy 日志**：见 E.3。无残留 actor、无碰撞、无安全影响。
4. **未出现历史失败模式**：没有 Binding censure，没有 `required_steer_exceeds_limit`（predicted 40.121° < 45°，actual command peak 38.983°），没有 Entry 几何失败，没有 SAFE_STOP。

未修改任何阈值；未发现需要放宽约束才能通过的情况。

## G. Evidence Integrity

| 检查项 | 结果 |
|---|---|
| 原始工件完整性 | 完整；共 79 个文件，约 59 MB |
| Episode 独立性 | 新目录 `docs/evidence/vln-avp-cap-12-03-02-02/w7_full_parking_r1/`，运行前不存在 |
| 是否覆盖历史证据 | 否 |
| 关键文件存在性 | `final.evidence_files` 11/11 全部存在 |
| 预测/实际状态一致性 | Approach 误差 0.0446 m / -1.234°，Entry 终点 0.0531 m / 3.4567°，均在容差内 |
| SAFE_STOP / 失败信息 | 本次无 SAFE_STOP；Target Verification attempt 1 的 skip 证据保留 |
| 是否足够独立评审 | 是；binding 原图、overlay、trace、7 条 Kernel transaction、各阶段 JSON、final 30 项 checks 均保留 |

关键工件 SHA-256：

| 文件 | SHA-256 |
|---|---|
| `result.json` | `cbfe3daac9b628c5c7f92487e03ebd417582dd243d107cf878dea87d70e1dc05` |
| `trace.jsonl` | `6b6e39284a1e915b8d7a4d92a90a44ac5229113be876d6de46579339e7d353cf` |
| `authorization.json` | `711d28aced1724b72ebef17b6f662e734a262b0f54d45edcd5e4da8997b53c82` |
| `final/final_verification_result.json` | `8ee56c9cc108989826d6b839a1425d24ba31f976b920d42a0008914a902ef057` |
| `final/completion_gate_decision.json` | `d4135ab05182f3fdbbf07efb8f9ce06548273d77a537b6093f03fe376864333e` |

关键原始工件索引：

- Binding：`target_binding/binding_attempts.json`、`round_00_v_high_raw_84150786.png`、`round_01_v_high_oblique_raw_84150811.png`
- Target Verification：`target_verification/result.json`、`target_verification/verification.json`
- Approach：`approach/approach_endpoint_plan.json`、`approach/approach_endpoint_verification.json`、`approach/result.json`、`approach/kernel_bridge_transactions.jsonl`
- Alignment：`alignment/result.json`、`alignment/alignment_state_initial.json`、`alignment/alignment_state_final.json`
- Entry：`entry/result.json`、`entry/entry_route.json`、`entry/geometry_audit.json`、`entry/kernel_bridge_transactions.jsonl`
- Refinement：`refinement/result.json`、`refinement/refinement_initial.json`、`refinement/refinement_final.json`、`refinement/kernel_bridge_transactions.jsonl`
- Final：`final/final_verification_result.json`、`final/completion_gate_decision.json`、`final/collision_evidence.json`、`final/obstacle_evidence.json`
- Lifecycle：`trace.jsonl`、`authorization.json`、`entry/kernel_host_stderr.log`、`planner_bridge_stderr.log`、`run.log`

## H. Final Conclusion

1. **规范 w7 场景下是否再次完成完整泊车闭环？**  
   **是。** 本次为第三次在规范 w7 起点、不传 endpoint override 的完整生产泊车（独立 Session），`PARKING_COMPLETED`，30/30 verifier + 30/30 gate，0 碰撞。

2. **本次结果与此前两次 w7 PASS 是否一致？**  
   **一致。** 最终 verifier 测量与此前两次 w7 PASS 逐位相同：`0.0592 m / 2.1512° / boundary 0.160 m / obstacle 0.964 m`。Binding 仍为 2/2 accepted VACANT，critical occlusion 仍为 0.032292 / 0.022917。

3. **是否发现新的能力瓶颈？**  
   **未发现泊车能力瓶颈。** 两项非失败观察：默认 Target Verification 视角在目标附近被遮挡，生产 recovery 正常接管；导航子进程的重复 `session.create` 被 `session-exists` 拒绝后正确回退到 `session.get`，未产生第二个 Session。二者都不是本次泊车的失败原因。

4. **是否有真实证据支持下一阶段 CAP-12-03-03 Multi-Start/Multi-Heading Validation？**  
   **支持“规范 w7 起点已稳定、可以进入起点/朝向变化验证”的判断。** 本次只验证规范 w7，本身不构成多起点证据；下一阶段应使用新的 start pose/heading 配置，并保持相同生产链路。

5. **是否需要 CAP-12-04 针对性开发？**  
   **本次不需要。** 没有失败证据支持 CAP-12-04。可选的非能力性清理项是：减少导航子进程重复 `session.create` 产生的 error span，以及确认退出阶段 CARLA actor 销毁顺序；这两项不影响本次泊车结果，也不应作为放宽任何安全阈值的理由。

---

**报告结束。**  
本报告只基于本次新 Episode 的原始 evidence；未复用历史 Episode 充当本次结果。
