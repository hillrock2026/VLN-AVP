# CAP-SIM-LOOP-13-C1-R4-RUN-05 执行报告

- 日期：2026-12-22
- Session：`cap-sim-loop-13-c1-r4-run-05`
- 运行目录：`artifacts/cap-sim-loop-13-c1-r4-run-05/run-20261222T022302Z`
- 入口：`scripts/carla_cap08c02_live_parking.py`（production_execution，`--stop-after-calibration --post-calibration-reobservation`）
- 运行窗口：2026-12-22T02:24:50Z – 02:36:44Z（约 11 分 54 秒），exit code 3

## 1. Executive Verdict

**SAFE_STOP**

- RUN-03 的 Ground Probe 根因（CARLA `NONE/id 0` 被当作非地面结构而误阻挡）在真实运行中被修复并验证：Staging 446 个 tick、1338 个地面探针全部为 `UNLABELED` 且几何佐证通过，0 次误阻挡。
- Staging 4 个 phase 全部完成，终点误差 0.0671 m / 0.9253°；Calibration 真实执行 8 步、1.617 m、300 条遥测、0 碰撞、停止已验证。
- 失败点不在运动/传感器/几何/Planner/Kernel，而在 **Calibration 执行后的证据资格门**：post-calibration evidence `live_eligible=false`（pooled support envelope 12.757° < 20°，且低于 Entry 需求 40.121°；LEFT/RIGHT 可用样本 134/129 < 每方向 200）。
- 未执行 Entry、未泊车、未做 post-calibration reobservation；Session 安全关闭 DESTROYED，0 collisions，0 guard 事件，0 operator abort。

## 2. 环境状态

| 项目 | 值 |
|---|---|
| CARLA 2000 | `Carla/Maps/UndergroundCarPark`，0.10.0，PID 16644（未重启） |
| CARLA 3000 | 独立实例，未使用 |
| Taichu 8100 | `ZDTaichu5.0-9B`，GET /v1/models 正常（未重启） |
| Kernel host | `cap18-03-08-43-r3a-build/kernel_host`，sha256 `cda0aabaa1…7b76`，与 RUN-03 一致 |
| 运行前场景 | 0 actors，无 Ego，28 spawn points，synchronous_mode=True/0.05 |
| 运行后场景 | 0 actors，`leftover_vln_actors=0`，`settings_restored=true` |

## 3. Git 状态变化

- branch `cap-learn-04-trajectory-to-skill`，HEAD `62864eb7efc9ca3eb457d41a0916817017bab1f5` 前后一致。
- dirty/untracked：运行前 584（493 ?? + 91 M），运行后 584（新增产物位于既有未跟踪 `artifacts/` 目录）。
- 未 reset/clean/stash/restore/commit/push；未修改 `Agent-Kernel`；独立仓 `../Agent-Kernel` 状态仍为空。

## 4. 真实运行 Session

- Session `cap-sim-loop-13-c1-r4-run-05`，新建 request `cap-sim-loop-13-c1-r4-run-05-cal`（target `-4.05, -14.5, -90°`）。
- 结果 `result.json`：`status=SAFE_STOP`，`error="RuntimeError: live calibration terminal did not complete"`，exit 3。
- Session close：`close_succeeded=true`，`state_after_close=DESTROYED`，`close_reason=SAFETY_STOP`。

## 5. Ground Probe 验证

全部统计从 `alignment/calibration_staging.json` 原始逐 tick 记录重新计算：

| 项目 | 结果 |
|---|---|
| Staging ticks | 446 |
| `dynamic_safety.status` | CLEAR 446 / 0 非 CLEAR |
| `ground_probe_mode` | `action_reachable` 446 |
| 地面探针总数 | 1338 |
| `ground_evidence_status` | UNLABELED 1338（无 GROUND / NON_GROUND_STRUCTURE） |
| `ground_evidence_corroborated` | true 1338 / false 0 |
| `probe_reachable` | true 1338 |
| 原始 hit | `hit_actor_id=null`，`hit_label="none"`，hit z=5.8012 |
| Ego 支撑参考平面 | z=5.7908 |
| 几何偏差 | 0.01045 m ≤ 0.02 m；XY 误差约 1e-6 m ≤ 0.05 m |
| MAX_GROUND_Z | 5.8012 < 5.95，通过 |
| 最终分类 | UNLABELED → 几何佐证 → 可行驶地面（CLEAR） |

结论：`NONE/id 0` 不再直接成为 GROUND，也不再被直接判为非地面结构；RUN-03 的 tick-0 误阻挡不再出现。**PASS**。

边界说明：本次真实运行没有出现“UNLABELED 未被佐证”的负例；该 fail-closed 分支仅有 RUN-04 的离线测试证据（17 项通过）。≤2 cm 齐平结构顶部仍可能被几何佐证为地面的已知局限保留。

## 6. action_distance 验证

- 每个 staging tick 的剩余动作距离由 `carla_cap07b03_align.py:5013-5047` 计算并传入动态安全检查。
- 446 个 tick 的 `action_distance_m` 范围：0.0805 – 1.2824 m（随 phase 推进逐 tick 收缩）。
- 各 phase 首/末 tick：

| phase | 方向 | 首 tick action_distance | 末 tick action_distance | 实际位移 |
|---|---|---|---|---|
| 0 | FORWARD | 0.1148 | 0.0842 | 0.0400 m |
| 1 | REVERSE | 1.2075 | 0.0805 | 1.1327 m |
| 2 | REVERSE | 1.2824 | 0.0848 | 1.2846 m |
| 3 | REVERSE | 0.1973 | 0.0809 | 0.2028 m |

- 名义 route-preview 预测距离（如 2.834 / 2.8959 / 2.9578 m）仅作为诊断保留，未用于当前动作阻挡；RUN-03 中 0.1148 m 动作被 3.3 m 外探针阻挡的问题未复现。**PASS**。

## 7. Current Action Safety / Future Route Preview

- Current Action Safety：每个 tick 都执行，446/446 CLEAR；探针偏移被缩放到 `action_distance + stopping_extension` 的可达视界（如 phase 0 为 0.1548 m），并逐 tick 随动量重算。**PASS**。
- Future Route Preview：在 `action_reachable` 模式下，`future_route_preview_diagnostic.evaluated=false`，只保留名义预览距离作为诊断（`reposition_safety.py:1327-1346`）；其设计是“不参与当前动作阻挡，随视界推进在后续 tick 重新评估”。
- 因此“当前动作不被远端预览误阻挡”**已验证**；“Future Route Preview 作为一套独立检查被执行”在本路径中**未被验证（NOT_VERIFIED）**——它是显式诊断而非独立安全门。此为 RUN-04 的设计选择，不是本次运行的失败根因，但与本指令的字面“两套检查独立执行”要求存在差距，需要后续确认。

## 8. Staging 结果

- 计划：`FORWARD_S_CURVE`，path_length 2.8768 m，最小边界余量 0.109 m，最小障碍余量 1.677 m，FEASIBLE。
- 4 个 phase 全部 `completed`、`stop_verified=true`、`collision_count=0`。
- 实际总位移 2.6601 m；终点 `(-4.0495, -14.5671, -89.0746°)`；相对请求 `(-4.05, -14.5, -90°)`：位置误差 0.0671 m，航向误差 0.9253°。
- 4 个 Kernel transaction（p00–p03）全部 authorized / completed / stop_verified。
- 观察：phase 0 实际只走 0.0400 m（计划 0.1148 m），phase 1 从偏离原 cusp 约 0.0748 m 处开始；既有 phase 终止容差接受该结果，最终 staging 终点仍在容差内。未修改任何阈值。

**PASS**（Staging 到达 Start Pose）。

## 9. Calibration 结果

- Kernel transaction `cap07b-03-cal-1946520-req`：authorized、completed、stop_verified；实验 `cap07b-03-cal-cap-sim-loop-13-c1-r4-run-05-1946520`。
- 8 步、除最后一步外每步 38 条样本（共 300 条），sim 15.05 s，实际位移 1.6171 m（travelled 1.7234 m ≤ 1.8 m 预算），`stop_reason=time_limit`。
- 停止确认：fresh CARLA 读取，speed 0.0165 m/s，`stopped=true`，`collision_count=0`。
- 终点 `(-3.9628, -16.1744, ≈-88.4°)`，随后 Session 安全关闭。

Calibration **执行**成功；但执行后的证据资格未通过（见第 10 节），因此整体终端状态为 **SAFE_STOP**。

## 10. LEFT / RIGHT 独立证据

从 `kernel_bridge_transactions.live.jsonl` 原始遥测独立复算每一步的实际航向变化：

| step | steer | 样本 | 实测航向变化 | 实际方向 |
|---|---|---|---|---|
| cal_s0 | +0.70 | 38 | +2.002° | LEFT |
| cal_s1 | −0.70 | 38 | −1.816° | RIGHT |
| cal_s2 | +0.80 | 38 | +2.437° | LEFT |
| cal_s3 | −0.80 | 38 | −2.425° | RIGHT |
| cal_s4 | +0.90 | 38 | +3.240° | LEFT |
| cal_s5 | −0.90 | 38 | −3.128° | RIGHT |
| cal_s6 | +0.85 | 38 | +2.709° | LEFT |
| cal_s7 | −0.85 | 34 | −2.394° | RIGHT |

方向性证据（证据分析器，基于实际运动而非命令符号）：

| 方向 | 可用样本 | 门限 | 独立 maneuver | response p10 | 中位数 | support envelope | 状态 |
|---|---|---|---|---|---|---|---|
| forward_left | 134 | 200 | 4 | 0.8465 | 1.0094 | 34.28° | INSUFFICIENT |
| forward_right | 129 | 200 | 3（cal_s7 因 time_limit 不完整） | 0.7392 | 1.0081 | 29.94° | INSUFFICIENT |
| pooled | 283 | 200 | 7 | **0.3150** | 0.9963 | **12.757°** | INSUFFICIENT |

- LEFT/RIGHT 的**真实方向证据已获得且相互独立**（4 个正向 maneuver + 4 个反向 maneuver，实测航向符号一致；reverse 方向仍为 UNKNOWN，因为反向转向符号未测）。
- 但按现行 live 资格策略（`entry_reachability.py:220,753-757,1613`）：
  - 每方向 200 可用样本：134 / 129 不满足；
  - pooled support envelope 12.757° < 20°；
  - 低于 Entry 需求 40.121°（`steering_calibration.py:1985`）；
  - 每方向 support 34.28° / 29.94° 也低于 40.121°。
- 因此 LEFT/RIGHT 生产可用证据状态为 **NOT_VERIFIED**（有数据、未过资格门），而不是 PASS。

pooled p10（0.315）显著低于两个方向内部的 p10（0.74–0.85），而中位数均约 1.0。数据构成上，低响应样本集中在步间转向符号切换的瞬态；这是待确认的假设，需离线复核后才能决定是“瞬态样本处理”问题还是真实响应不足。

## 11. Post-calibration Reobservation

**NOT_VERIFIED（未执行）**。失败发生在 evidence qualification，早于 `--post-calibration-reobservation` 的终端重观测；运行目录中 `post_alignment_reobservation/` 与 `final/` 为空，无 post-calibration 观测工件。未用旧观测冒充本次结果。

## 12. Collision / Guard / Abort

- Collision：0（Approach 0；Staging 4 phase 均 0；Calibration 0；`collision_events=[]`）。
- Guard：0 事件（trace 中无 guard 事件）。
- Operator Abort：未触发（`abort_requested=false`，FIFO 通道启动检查通过；运行结束后 holder 已清理）。
- 运行后无残留进程（planner bridge returncode 0；我启动的 FIFO holder `sleep infinity` 已 kill）。

## 13. SAFE_STOP 原因

最早失败节点：**Calibration 执行后的证据资格校验**（Alignment terminal 之前）。

- `alignment/result.json`：`status=SAFE_STOP`，`error=steering_calibration_evidence_unavailable:post_calibration_evidence_not_live_eligible, evidence_validity:evidence_support_envelope_insufficient`。
- `steering_calibration.json` 的 `calibration_qualification.reasons`：
  - `calibration_evidence_not_live_eligible`
  - `evidence_validity:evidence_support_envelope_insufficient`
  - `calibration_evidence_structural_failed`
  - `calibration_support_envelope_insufficient:12.7571<20.0000`
  - `calibration_support_envelope_below_target_demand:40.1210>12.7571`
  - `calibration_target_command_demand_unavailable`
- 归类：不是传感器、Ground Probe、几何、Planner、执行反馈或 Kernel 授权问题；是**校准证据的统计资格/覆盖范围**问题。Kernel 6/6 authorized+completed+stop_verified。
- 未做任何无限重试、阈值修改、节点跳过或成功伪造。

## 14. 证据目录

`artifacts/cap-sim-loop-13-c1-r4-run-05/`

- `preparation/calibration_start_pose_request.json`、`preparation/preflight.json`
- `run-20261222T022302Z/result.json`、`run_manifest.json`、`trace.jsonl`、`run_console.log`
- `alignment/result.json`、`calibration_staging.json`（15.6 MB 逐 tick）、`steering_calibration.json`、`kernel_bridge_transactions.jsonl(.live)`、`calibration_reobservation_{pre,post}_staging.json`
- `approach/result.json`、`goal_understanding/`、`target_binding/`、`target_verification/`
- `final/`、`post_alignment_reobservation/`（空，未执行）
- 合计 44 个文件，约 159 MB。

## 15. 尚未解决的问题

1. 现行 8×0.225 m、0.12 m/s 的 schedule 理论最多约 150 样本/方向，**无法达到每方向 200** 的 live 资格门限（结构性问题）。
2. pooled support envelope（p10=0.315 → 12.757°）与方向内 p10（0.74–0.85）明显不一致；需确认是否为步间转向瞬态污染 pooled 统计。
3. Entry 需求 40.121° 高于本次可达到的 p10 support（方向内最高 34.28°），即使通过 20° 门限也仍不覆盖需求。
4. Future Route Preview 在 `action_reachable` 模式下仅诊断、不独立执行；与本指令字面要求存在差距。
5. 反向转向符号仍未测量（reverse_left/right UNKNOWN）。
6. phase 0 提前 0.0748 m 结束（既有容差内），是否影响后续 phase 的几何余量值得离线复核，但不构成本次失败。

## 16. 下一步最小工程任务

不修改 Agent-Kernel；任何阈值/策略变更需用户确认。

1. **离线根因分析（无运动）**：用 `steering_calibration.json` + `kernel_bridge_transactions.live.jsonl` 定位 pooled p10=0.315 的样本来源（是否为每个 step 起始的转向响应瞬态），并复算“排除瞬态后”的 pooled support。
2. **给出二选一的最小修复提案并等待确认**：
   - A. 在既有 1.8 m 距离预算内降低校准速度帽（如 0.12→0.06 m/s），将采样窗口从 15 s 扩到 30 s（约 600 tick，≥200/方向），不削弱安全约束；
   - B. 若确认低响应样本为换向瞬态，调整 pooled support 的样本构成（不改 20°/200 门限本身），并补充“需求 40.121° 覆盖”策略。
3. Future Route Preview 是否需要在 `action_reachable` 模式恢复为一套独立检查，需单独确认设计。
4. 按 RUN-05 之后方向，Calibration 恢复后应把重点转回离线可推进的 Scene Grounding / Occupancy / 候选选择 / 联合规划 / SkillGraph 组合；不以校准测试数量作为进度指标。

---

结论状态说明：本报告只使用 `PASS` / `PASS_WITH_LIMITATIONS` / `BLOCKED` / `SAFE_STOP` / `NOT_VERIFIED`；Calibration 执行成功不等于自主泊车成功，本运行未进入 Entry，也未完成泊车。
