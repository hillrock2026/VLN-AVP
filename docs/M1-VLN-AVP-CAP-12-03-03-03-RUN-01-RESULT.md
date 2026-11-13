# M1-VLN-AVP-CAP-12-03-03-03-RUN-01-RESULT

## 1. Run identity

| 项 | 值 |
|---|---|
| Experiment | `cap12-03-03-03-run-01-mh-w7-090`（MH-W7-090） |
| Scenario | `configs/cap12_w7_yaw90_scenario.json` |
| Scenario id / hash | `cap12_w7_yaw90` / `8c66052f39a35339dcc77398525cdf6390f699e9077cdc788d91d19b16a80284` |
| Spawn | `(-4.2, -11.7, 6.7)` yaw `-90.0°` |
| Target | `bay03` / `park_slot` |
| Obstacle | `bay11`，真实 spawn 的 `vehicle.dodge.charger`（actor `1139`） |
| Memory | OFF（`experiment_group=baseline`） |
| Endpoint override | NONE (`validation_approach_endpoint_override=null`) |
| Agent-Kernel Session | 一个：`cap12-03-03-03-run-01-mh-w7-090` |
| Started / finished (UTC) | `2026-11-11T14:01:56.894774Z` / `2026-11-11T14:08:23.165580Z` |
| Duration | `386.27 s`（6 min 26.27 s） |
| Python exit code | `3` |
| Pipeline result | **`SAFE_STOP`** |
| `parking_completed` | **`false`** |
| `completion_level` | `[]` |
| Evidence directory | `docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01/` |

执行命令（只执行一次，无自动重试）：

```bash
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08c02_live_parking.py \
  --scenario-config configs/cap12_w7_yaw90_scenario.json \
  --session-id cap12-03-03-03-run-01-mh-w7-090 \
  --output-dir docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01 \
  --binding-recovery-max-views 3 \
  --binding-recovery-min-vacant 2 \
  --max-new-tokens 4096 \
  --model-timeout 240 \
  --experiment-group baseline
```

原始 stdout：`docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01/stdout.log`。

---

## 2. Final verdict

**`SAFE_STOP`（PARTIAL：Binding + Approach 通过；post-Approach Target Verification 安全停止；未进入 Alignment / Entry / Refinement / Final Verification，未泊车）。**

这不是生产代码崩溃，也不是模型伪造结果：

- Approach 真实执行并达到选中 endpoint：`0.043 m / 1.054°`，在 `0.1 m / 1.5°` 门内。
- 随后 Target Verification 无法取得两个独立、完整可见的 bay03 观测；生产 gate 返回 `UNVERIFIED`，入口按设计 `SAFE_STOP`。
- 没有 `PARKING_COMPLETED`，没有 `parking_completed=true`，没有 Entry 运动。

---

## 3. Stage results

| Stage | 结果 | 关键证据 |
|---|---|---|
| Goal Understanding | `START_TASK`，确定性 fast path | `goal_understanding/result.json`，`taichu_called=false` |
| Target Binding | **PASS**：bound `bay03/park_slot`，`executable=true` | `target_binding/`；normal 5 视角 + recovery 3 视角；`VACANT_SUFFICIENT`，2 条独立 VACANT |
| Approach | **PASS**：`goal_reached` | `approach/result.json`；1 个模型 round、1 次 Kernel 授权运动、`5.221 s` 执行、`0` collision events |
| Target Verification（post-Approach） | **SAFE_STOP**：`UNVERIFIED` | `target_verification/result.json`；`no_valid_recovery_view`、`fewer_than_two_observations` |
| Alignment | 未执行 | `alignment=null` |
| Entry | 未执行 | `entry=null` |
| Pose Refinement | 未执行 | `refinement=null` |
| Final Verification / CompletionGate | 未执行 | `final=null` |
| Session Closure | `SAFETY_STOP` / `DESTROYED` | `result.json.session_closure` |

---

## 4. Target Binding

`result.target_binding.ok = true`，绑定 `bay03/park_slot`，`executable=true`，最终 reason 为 `unified occupancy evidence: VACANT across 2 independent view(s)`。

| 视角 | 结果 | 说明 |
|---|---|---|
| `v_high` | 未调用模型 | `temporarily_not_visible` |
| `v_high_oblique` | **VACANT / ACCEPTED** | normal 阶段唯一 accepted 的 VACANT |
| `v1` | refused / excluded | 遮挡或 identity 不确定 |
| `v_left` | refused / excluded | 遮挡或 identity 不确定 |
| `v_left2` | refused / excluded | 输出为空/质量不足 |
| `v1_volume` (recovery) | NOT_VISIBLE / excluded | 未调用模型 |
| `v_high_recovery` (recovery) | **VACANT / ACCEPTED** | 第二条独立 VACANT |
| `left_volume` (recovery) | VACANT 但 excluded | `PARTIALLY_VISIBLE` |

最终评估：`VACANT_SUFFICIENT`，`accepted_count=2`，`excluded_count=5`，无跨视角冲突；`identity_status=UNKNOWN`。Binding 允许继续 Approach，但后续 post-Approach Target Verification 才是 Entry 前的身份/占用确认门。

---

## 5. Approach（本次的关键正向结果）

选中 endpoint 与 PREP-01 一致：

| 项 | 值 |
|---|---|
| Endpoint | `staging_s0.550_l+0.000` |
| Endpoint 位姿 | `(-4.0, -17.19, -90.0°)` |
| `forced` / `validation_override` | `false` / `false` |
| Kernel 运动次数 | `1`（request `carla-02-r01-req-85713808`，intent `carla-01e-r1-f85713775-vr1`） |
| 实际停止位姿 | `(-4.0, -17.147, -88.946°)` |
| 位置误差 | `0.043 m` |
| 航向误差 | `1.054°` |
| 终端门 | `0.1 m / 1.5°` → **通过** |
| 模型选择 | `w7 → w8`，`STRAIGHT` |
| 模型 wall time / 执行时间 | `74.556 s` / `5.221 s` |
| Collision events | `0` |

实际停止 pose 的 post-Approach Entry 审计：

| 项 | 值 |
|---|---|
| Entry required steer | `40.121°`（limit `45°`，margin `4.879°`） |
| Entry route length | `8.1246 m` |
| Min obstacle clearance | `0.858 m` |
| Boundary clearance | `0.223 m` |
| Terminal footprint inside bay | `true` |
| Corridor violations | `0` |
| Alignment 预测 | `ALREADY_ALIGNED` |

**重要结论：** 历史同目标 yaw=-90 运行曾出现 `0.552 m / 4.079°` 的终端过冲，本次当前生产 `start_connector` + 最长 `2.25 m` 终端直线在真实 CARLA 中把终端误差收敛到 `0.043 m / 1.054°`。PREP-01 的终端收敛风险没有在本次运行中复现。

---

## 6. 为什么 SAFE_STOP

Target Verification 在 Approach 停止后执行，要求两个独立、完整可见的 bay03 观测；本次没有取得。

### Attempt 1（固定双视角）

| View | 模型调用 | 跳过原因 | critical occlusion |
|---|---|---|---|
| `view_a` | 否 | `target_region_occluded` | `0.621875` |
| `view_b` | 否 | `target_region_occluded` | `0.726042` |

遮挡物包括 bay11 Charger（actor `1139`）和 ego（actor `1138`）。两幅图像的图像质量均 PASS，但目标区域被几何 LOS 判定为遮挡；production 因此不调用模型。

### Attempt 2（recovery 视角选择）

- 候选视角：`432`。
- 选中：`[]`（`NO_VALID_VIEW`）。
- 原因：所有候选均不满足完整可见性；最佳候选 `recovery_377` 的 critical occlusion 仅 `0.003125`，但 `visible_corners=3`，`all_in_frame=false`，边缘裁切 `19.809 px`，reasons 为 `target_not_fully_visible`。
- 其他顶部候选同样为 2–3 个可见角、`target_partially_out_of_frame` 或 `target_not_fully_visible`。

最终 verification：

```text
stage = UNVERIFIED
reasons = ["no_valid_recovery_view", "fewer_than_two_observations"]
identity_verified = false
occupancy_verified = false
evidence_sufficient = false
```

该阶段没有调用 Taichu 模型，也没有车辆运动（两次 attempt 的 `actions=[]`、`stopped=true`）。这是生产可见性 gate 的保守拒绝，不是模型 OCCUPIED 判定，也不是代码异常。

---

## 7. Safety / Kernel / cleanup

| 检查项 | 结果 |
|---|---|
| Agent-Kernel Session 数 | 1 |
| Kernel 授权运动 | 1 次，`authorized=true`，`parking.move`，session id 匹配 |
| Bridge single-use permit | 通过；无重复/越权执行记录 |
| Endpoint override | 无 |
| Memory | OFF |
| `parking_completed=true` 写入 | 无；CompletionGate 未执行 |
| Collision events | Approach `0`；未进入后续运动阶段 |
| Session closure | `close_reason=SAFETY_STOP`，`state_after_close=DESTROYED`，`close_succeeded=true` |
| 世界恢复 | 运行后 `vehicles=0`、`walkers=0`、`vln_ actors=0`、`leftover_vln_actors=0` |
| Planner bridge | `returncode=0`，已停止 |
| 自动重试 | 未发生 |

---

## 8. Evidence index

| 类别 | 路径 |
|---|---|
| 顶层结果 | `docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01/result.json` |
| 原始 stdout | `docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01/stdout.log` |
| Trace | `docs/evidence/vln-avp-cap-12-03-03/mh_w7_090_run_01/trace.jsonl` |
| Binding | `.../target_binding/`（5 normal + 3 recovery；raw/overlay PNG、round JSON、assessment） |
| Approach | `.../approach/`（endpoint plan/check/verification、round 帧、Kernel transactions） |
| Target Verification | `.../target_verification/result.json`、`attempt_01/`、`attempt_02/` |
| Session closure | `result.json.session_closure`、`result.json.session` |

`final/` 目录为空是因为运行在 post-Approach verification 即安全停止，未执行 Final Verification / CompletionGate；这不是证据丢失。

---

## 9. 与 PREP-01 风险的关系

| PREP-01 风险 | 本次实际 |
|---|---|
| 终端容差与 Entry 横向带不匹配 | 未触发；实际停止 `0.043 m / 1.054°`，Entry audit `40.121°` 通过 |
| 1.5° 终端航向门过紧 | 未触发；实际 `1.054°`，通过 |
| yaw=-90 Binding 依赖 recovery | **已复现**；最终 2 条 VACANT 中 1 条来自 `v_high_recovery` |
| 真实终端收敛未验证 | **已验证**；connector + 2.25 m 直线达到 `0.043 m / 1.054°` |
| post-Approach 可见性/身份确认 | **新的实际阻断点**：两个固定视角被遮挡，432 个 recovery 候选均非完整可见，生产 SAFE_STOP |

---

## 10. 结论

本次 RUN-01 成功验证了 yaw=-90 起点下 Approach 的真实终端收敛，但未完成泊车：

- **正向：** Binding 真实通过；Approach 1 次 Kernel 授权运动达到 `0.043 m / 1.054°`；Entry 几何审计在实际停止 pose 仍为可行（`40.121°` / margin `4.879°`）。
- **阻断：** post-Approach Target Verification 无法获得两个独立、完整可见的 bay03 观测；production gate 正确返回 `UNVERIFIED` 并 SAFE_STOP。
- **未发生：** Entry 运动、PARKING_COMPLETED、endpoint override、Memory、自动重试、残留 actor。

后续若要继续，需要单独决定是否调整 post-Approach 可见性/候选视角策略；这属于生产代码或阈值变更，必须另立任务并重新授权，不能通过重跑本次 RUN 或人工放行 gate 达成。
