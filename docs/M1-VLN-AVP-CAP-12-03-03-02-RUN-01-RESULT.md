# M1-VLN-AVP-CAP-12-03-03-02-RUN-01-RESULT

## Run identity

| 项 | 值 |
|---|---|
| Task | `M1-VLN-AVP-CAP-12-03-03-02-RUN-01` |
| Episode / Session | `cap12-03-03-02-ms-long-040-r1` |
| Scenario | `cap12_03_01_start02_longitudinal` |
| Scenario raw SHA-256 | `a6fc1eceb9f6f03a1f9ee3e3566d3480d83d18e4d39c53764f72a8d4f1fb5df2` |
| Production scenario hash | `5b52ac0d23bb9493631306552c5a639d6670bc5efed10b80f4dadfb0b79f54be` |
| Spawn | `(-4.148, -12.097, 6.7)` yaw `-83°` |
| Target | `bay03` / `park_slot` |
| Obstacle | bay11 parked Charger |
| Memory | OFF |
| Experiment group | `baseline` |
| Endpoint override | NONE |
| Agent-Kernel Session | Exactly one |
| Started / finished (UTC) | `2026-11-11T12:22:45.840616Z` / `2026-11-11T12:26:56.490527Z` |
| Total duration | `250.65 s`（4 min 10.65 s；trace `task.e2e` 251.58 s，含清理收尾） |
| Exit code | `0` |
| Evidence directory | `docs/evidence/vln-avp-cap-12-03-03-02/ms-long-040-r1/` |
| Raw stdout | `/tmp/cap12-03-03-02-ms-long-040-r1.log`（未写入证据目录） |

执行命令：

```bash
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/carla_cap08c02_live_parking.py \
  --scenario-config configs/cap12_03_01_start02_longitudinal.json \
  --session-id cap12-03-03-02-ms-long-040-r1 \
  --output-dir docs/evidence/vln-avp-cap-12-03-03-02/ms-long-040-r1 \
  --binding-recovery-max-views 3 \
  --binding-recovery-min-vacant 2 \
  --max-new-tokens 4096 \
  --model-timeout 240 \
  --experiment-group baseline
```

---

## A. 最终裁决

**`PARKING_COMPLETED`**

判定依据：

- `result.json.status = PASS`
- `result.json.parking_completed = true`
- `final.gate.decision = PARKING_COMPLETED`
- `final.gate.parking_completed = true`
- `final.final_parking_verified = true`
- FinalParkingVerifier `30/30`
- ParkingCompletionGate `30/30`
- 全程碰撞传感器事件 `0`
- 7 次 Kernel 授权运动全部 `accepted=true` / `execution_status=completed`
- Session `close_reason=SUCCESS`，`state_after_close=DESTROYED`
- 运行后残留车辆、行人、VLN actor 均为 `0`

---

## B. 阶段结果

| Stage | Status | 关键证据 |
|---|---|---|
| Goal Understanding | `START_TASK` | 确定性解析，`taichu_called=false`，0.117 ms；识别 action=`park`、side=`LEFT`、occupancy=`vacant` |
| Target Binding | PASS，`bound bay03/park_slot` | 2 个 normal 高视角 accepted / 0 excluded；`VACANT_SUFFICIENT`；identity `CONFIRMED`；critical occlusion `0.000000 / 0.006250`；未进入 recovery |
| Target Verification | PASS，`TARGET_CONFIRMED` | attempt 1 两视角被遮挡（critical `0.621875 / 0.722917`）未调用模型；attempt 2 几何选择 `recovery_377 / recovery_319`（`0.003125 / 0.006250`），两次真实模型均 VACANT；无跨视角冲突 |
| Approach | PASS，`goal_reached` | 1 次真实模型 round、1 次 Kernel 运动、`5.0555 m`；终点误差 `0.0405 m / -1.367°`（容差 0.1 m / 1.5°）；模型选择 `w7→w8`，relative `0.438°` STRAIGHT |
| Alignment | PASS，`ALIGNMENT_COMPLETED` | `ALREADY_ALIGNED`，0 次运动；lateral `0.0142 m`，heading `-1.3674°`；Entry 可行性 `40.121°`，margin `4.879°` |
| Entry | PASS，`ENTRY_COMPLETED` | 4 次 Kernel 运动、`12.5662 m`；最终 `0.0531 m / 3.4611°`；boundary `0.052 m`，obstacle `0.751 m`；0 碰撞 |
| Pose Refinement | PASS，`PARKING_POSE_READY` | 2 次 Kernel 运动、`3.5951 m`；boundary `0.052 → 0.161 m`；heading `3.4611 → 2.1491°`；center `0.1096 → 0.0591 m` |
| Final Verification | PASS，`FINAL_PARKING_VERIFIED` | `30/30` checks；10 个稳定样本；position `0.0592 m`；heading `2.1491°`；boundary `0.160 m`；obstacle `0.964 m`；0 碰撞 |
| CompletionGate | PASS，`PARKING_COMPLETED` | `30/30` checks；`parking_completed=true` 由 CompletionGate 写入；failed checks 为空 |

---

## C. 关键量化指标

| 指标 | 结果 |
|---|---|
| Total duration | `250.65 s`（4 min 10.65 s） |
| Taichu calls | `5`（Binding 2、Approach 1、Target Verification 2；Goal Understanding 未调用模型） |
| Prompt / completion tokens | `9,011 / 3,097`（合计 `12,108`） |
| Model generation latency | 合计 `176.85 s`，平均 `35.37 s`，最大 `55.99 s`，最小 `18.67 s`（trace `model.http` 时延，非 GPU kernel profile） |
| Kernel-authorized motions | `7`（Approach 1、Entry 4、Refinement 2） |
| Total authorized distance | `21.2169 m` moved（bridge moved_m 合计：Approach `5.0555` + Entry `12.5662` + Refinement `3.5951`；Entry/Refinement travelled 合计 `16.4524 m`） |
| Approach endpoint error | `0.0405 m` / `-1.367°` |
| Approach heading error | `-1.367°` |
| Predicted vs actual steering | 预测最大 required steer `40.121°`，上限 `45°`；Entry 实际最大归一化命令 `0.8654`（按生产映射 `delta/45°` 约 `38.943°`），未饱和；最大命令出现在 `FINAL_STRAIGHT` |
| Final position error | `0.0592 m` |
| Final heading error | `2.1491°` |
| Boundary clearance | `0.160 m`（config footprint `0.161 m`） |
| Obstacle clearance | `0.964 m` |
| Collision count | `0` |
| FinalVerifier | `30/30` |
| CompletionGate | `30/30` |
| Residual actors | `0` vehicle / `0` walker / `0` `vln_` actor；仅 16 个静态 actor（15 traffic light + 1 spectator） |
| Session close reason | `SUCCESS`，close 后状态 `DESTROYED` |

Taichu 调用明细：

| # | 阶段/视图 | 时延 | prompt | completion |
|---|---|---:|---:|---:|
| 1 | Binding `v_high` | 36.566 s | 1,051 | 656 |
| 2 | Binding `v_high_oblique` | 18.668 s | 1,053 | 322 |
| 3 | Approach round 1 | 55.985 s | 2,543 | 991 |
| 4 | Verification `recovery_377` | 33.855 s | 1,934 | 571 |
| 5 | Verification `recovery_319` | 31.774 s | 2,430 | 557 |

模型时间占完整 Episode 的 `70.55%`（176.85 / 250.65）。

### 关键执行细节

**Target Binding**

- `v_high` 模型输出：`A: 空闲 / Selected: A`。
- `v_high_oblique` 模型输出：`A: 占用 / B: 空闲 / Selected: B`。
- 候选表：`B = bay03 / park_slot / vacant`；`A = bay11 / bay11_slot / occupied`。
- 两个高视角均 `ACCEPTED`，`critical_occluded_ratio = 0.000000 / 0.006250`，`surface_occluded_ratio = 0.038095`；唯一 occluder 为 bay11 Charger。
- `identity_status = CONFIRMED`，`cross_view_conflict = false`，未使用 recovery。

**Target Verification**

- attempt 1：`view_a` `SKIPPED / target_region_occluded`（critical 0.621875）；`view_b` `SKIPPED / target_not_fully_visible`（critical 0.722917）。两次均未调用模型。
- attempt 2：几何选择 `recovery_377`（critical 0.003125）与 `recovery_319`（critical 0.006250），两次真实模型均返回 `A: 空闲`、边界清晰、遮挡无、证据充分；`TARGET_CONFIRMED`。

**Approach**

- 实际起点匹配：`(-4.146, -12.099)`，yaw `-83.007°`，距 w7 `0.403 m`。
- 模型输出：`Target: B1`、`Visible: 是`、`Relative position: LEFT`、`Next direction: STRAIGHT`；依据为左侧柱体 B1 标识。
- 仲裁选择 `w7→w8`：相对真实航向 `0.438°`，reachable to `park_entry`。
- 1 次 Kernel 授权运动，`moved_m = 5.0555`；最终 `(-3.986, -17.152)`，yaw `-91.367°`；终点误差 `0.0405 m / -1.367°`，`terminal_pose_reached=true`。
- 实际停在 `staging_s0.550_l+0.000` 附近：沿路线 standoff `0.588 m`，横向 `0.014 m`。

**Alignment**

- 输入与输出 pose 完全相同：`(-3.9858, -17.1522)`，yaw `-91.3674°`。
- `ALREADY_ALIGNED`，0 轮、0 次 Kernel 运动；lateral `0.0142 m`，heading `-1.3674°`，boundary `0.234 m`，obstacle `1.839 m`。
- Entry 起点可行性重算：required steer `40.121°`，limit `45°`，margin `4.879°`，route `8.1196 m`，min obstacle clearance `0.858 m`。

**Entry**

- 路线 `bay03-entry-fbcb2ad46c6e`，长度 `8.1196 m`；2 个名义段 + 2 个 terminal correction，共 4 次 Kernel 运动。
- 预测最大 required steer `40.121°`，实际最大归一化命令 `0.8654`（约 `38.943°`），低于预测且低于 45° 上限，无 `±0.9` clamp。
- 分阶段实际最大命令：`ARC_ENTRY 0.8177`（约 36.797°）、`FINAL_STRAIGHT 0.8654`（约 38.943°）、`TERMINAL_REVERSE_ALIGN 0.5625`（约 25.312°）、`TERMINAL_FORWARD_RETURN 0.1562`（约 7.029°）。
- 实际命令是生产控制器的归一化 `VehicleControl.steer`，不是 CARLA 物理前轮角的直接测量。
- 最终 `(-9.4861, -21.2487)`，yaw `-176.5389°`；`distance_to_target_m = 0.0531 m`，heading error `3.4611°`；boundary `0.052 m`，obstacle `0.751 m`，footprint inside；碰撞 `0`。

**Pose Refinement**

- 初始：`0.1096 m / 3.4611°`，boundary `0.052 m`。
- `TERMINAL_REVERSE_ALIGN`：`moved_m=1.8012`；`TERMINAL_FORWARD_RETURN`：`moved_m=1.7939`；合计 `3.5951 m`。
- 最终：`0.0591 m / 2.1491°`，boundary `0.161 m`；碰撞 `0`。

**Final Verification / Gate**

- 最终 CARLA pose：`x=-9.4816, y=-21.1962, z=5.7859, yaw=-177.8509°`，速度 `0`。
- `distance_to_center_m = 0.0592 m`，`heading_error_deg = 2.1491°`，lateral `0.0562 m`，longitudinal `-0.0184 m`。
- boundary `0.160 m`，obstacle `0.964 m`，footprint inside bay，stability 10/10 样本稳定。
- Collision sensor 可用，task/verification events 均为 `0`；monitoring 从 frame `85015738` 开始，首次 Entry 运动在 `85015743`。
- CompletionGate `30/30`，`failed_checks=[]`，`parking_completed=true`，decision id `416be3fde3010824ad95822f5532cf993c8523034e0f9e98560defc707929529`。

### 单 Session 与 Kernel 授权

- `session.create` 成功 1 次；Approach 启动时的第二次 `session.create` 返回 `session-exists`，随后回退 `session.get`，属于同 Session attach，不是第二个 Session。
- 所有 `parking.move` 请求的 `response_session_id` 均为 `cap12-03-03-02-ms-long-040-r1`。
- 7 次 `parking.move` 全部 `accepted=true`、`execution_status=completed`；bridge 日志 7 次 `execution authorized` + 7 次 `execution finished`，每次都 `single_use_permit=true`。
- 授权运动：

| # | Stage | request_id | 授权/执行 | moved_m |
|---|---|---|---|---:|
| 1 | Approach | `carla-02-r01-req-85015226` | completed | 5.0555 |
| 2 | Entry | `cap07b-04-s01-req-85015743` | completed | 3.9204 |
| 3 | Entry | `cap07b-04-s02-req-85016075` | completed | 3.8678 |
| 4 | Entry | `cap07b-04-t03-req-85016415` | completed | 2.4010 |
| 5 | Entry | `cap07b-04-t04-req-85016789` | completed | 2.3770 |
| 6 | Refinement | `cap07b-05-r01-req-85017247` | completed | 1.8012 |
| 7 | Refinement | `cap07b-05-r02-req-85017748` | completed | 1.7939 |

- Session 最终 `session.close` 成功；`close_reason=SUCCESS`，`state_after_close=DESTROYED`。关闭后的 `session.get` 失败是预期行为。
- 未发现跨 Session 执行或绕过 Kernel 的车辆运动。

### 清理与残留

- `entry.cleanup.destroy_errors = []`，`leftover_vln_actors = 0`。
- 运行结束后只读检查 CARLA：16 actors（15 traffic light + 1 spectator），0 vehicle、0 walker、0 `vln_` actor。
- `kernel_host`、`taichu_planner_bridge`、`live_parking` 进程均已退出。

---

## D. 与规范 w7 对比

规范 w7 第三次成功基准来自 `cap12-03-02-02-w7-full-parking-r1`（spawn `(-4.2, -11.7)`，同一目标/障碍/入口）。

| 指标 | 规范 w7 基准 | 本场景 MS-LONG-040 | 差异 |
|---|---:|---:|---:|
| Approach 距离 | 5.4502 m | 5.0555 m | `-0.3947 m` |
| Approach endpoint 误差 | 0.0446 m / -1.234° | 0.0405 m / -1.367° | `-0.0041 m` / `-0.133°` |
| Entry 最终 | 0.0531 m / 3.4567° | 0.0531 m / 3.4611° | `0.0000 m` / `+0.0044°` |
| Final position error | 0.0592 m | 0.0592 m | `0.0000 m` |
| Final heading error | 2.1512° | 2.1491° | `-0.0021°` |
| Boundary clearance | 0.160 m | 0.160 m | `0.000 m` |
| Obstacle clearance | 0.964 m | 0.964 m | `0.000 m` |
| Collision | 0 | 0 | `0` |
| Authorized motions | 7 | 7 | `0` |
| FinalVerifier / Gate | 30/30 / 30/30 | 30/30 / 30/30 | 相同 |
| Taichu calls | 5 | 5 | `0` |
| Tokens（prompt/completion） | 9,007 / 3,220 | 9,011 / 3,097 | `+4` / `-123` |
| 模型时延合计 | 187.73 s | 176.85 s | `-10.88 s` |
| 总运行时间 | 264.38 s | 250.65 s | `-13.73 s` |
| Binding critical occlusion | 0.032292 / 0.022917 | 0.000000 / 0.006250 | 更低 |
| Binding accepted / excluded | 2 / 0 | 2 / 0 | 相同 |

分析：

1. **Binding 证据质量**：纵向起点前移 0.4004 m 后，两个高视角仍提供 2 条独立 VACANT 证据，identity `CONFIRMED`，未触发 recovery；critical occlusion 反而低于 w7 基准。模型在第二视角同时正确给出 bay11 occupied，未出现跨车位冲突。Binding 未被本次起点变化削弱。
2. **Approach 路径与终端收敛**：模型仍选择 `w7→w8` STRAIGHT，1 次真实模型 round、1 次 Kernel 段完成。授权距离缩短 `0.3947 m`，与起点沿走廊前移 `0.4004 m` 一致；终点误差 `0.0405 m / -1.367°` 仍显著小于 0.1 m / 1.5° 容差。未出现多轮、redecision 或 recovery。
3. **Alignment / Entry**：Alignment 仍为 `ALREADY_ALIGNED` 零运动；Entry 仍为 4 次运动、同一路线族（长度 `8.1196 m`），最终位置/航向与基准几乎相同。实际最大转向命令 `0.8654`（约 38.943°）低于预测 40.121° 与 45° 上限，未饱和、未触发转向限制。
4. **最终停车质量**：position、boundary、obstacle 与基准完全一致，heading 略优 0.0021°；FinalVerifier 与 CompletionGate 均 30/30，0 碰撞；纵向起点变化未造成可测的质量下降。
5. **模型调用与运行时间**：调用次数保持 5 次，token 总量少 119，模型时延少 10.88 s，总时间少 13.73 s。本次起点变化未增加模型轮次、恢复或总时长。

---

## E. 下一步建议

本次为完整 `PARKING_COMPLETED`，且与规范 w7 基准在最终姿态、边界/障碍余量、verifier/gate 和安全结果上等价。建议：

1. **进入 `CAP-12-03-03-03 Multi-Heading`**，以本 Episode 作为纵向变化基线。
2. 保留本场景作为“起点沿走廊前移 0.40 m”的回归样例；后续 heading 变化场景应单独记录 Binding 视角、Approach endpoint 与 Entry steering。
3. 不因本次 PASS 提前提出架构改造；下一次只验证 heading 维度的最小变化。
4. 继续遵守单次运行、单 Session、真实证据、不自动重试的纪律。

---

## F. 约束合规

- 未修改生产代码、场景配置、安全阈值。
- 未使用 `--validation-approach-endpoint`。
- 未传入 `--memory-enabled`；`result.json.memory.enabled=false`，`experiment_group=baseline`。
- 未人工指定 Approach endpoint；实际使用生产 `plan_approach_endpoint` 选择 `staging_s0.550_l+0.000`。
- 未强制任何 Skill 或阶段 PASS；所有阶段结果由生产代码写入。
- 只执行一次 Episode，退出码 0；失败后未自动重跑。
- 未清理、覆盖或修改历史 Episode 证据。
- 未修改 sibling Agent-Kernel clone；未执行 Git 写操作。
- 运行前复核：HEAD `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7`、branch `cap-07b-06-final-parking`、配置哈希一致、输出目录不存在、CARLA 世界无车辆/行人/VLN 残留、Taichu 为 `ZDTaichu5.0-9B`、无竞争进程。

---

## G. 证据与限制

证据目录内容（59 MB）：

- `result.json`、`trace.jsonl`（164 个 span）
- `goal_understanding/result.json`
- `target_binding/binding.json`、`binding_attempts.json`、两个高视角 raw/overlay PNG
- `approach/result.json`、`approach_endpoint_plan.json`、`approach_endpoint_check.json`、`approach_endpoint_verification.json`、`kernel_bridge_transactions.jsonl`
- `target_verification/result.json`、`verification.json`、attempt 图像
- `alignment/`、`entry/`、`refinement/` 的 result/state/route/authorization/geometry 证据
- `final/` 的 verifier、gate、collision、obstacle、stability、session 证据

已记录的验证限制（来自 FinalVerifier/CompletionGate）：

- 稳定性使用离散 CARLA 样本，不是连续时间证明。
- 障碍证据结合历史静态采样与稀疏 live 32-ray / 2 高度探测，不是完整实时占据模型。
- 边界余量使用声明的 bay polygon，画线不是物理障碍。
- 碰撞监控从传感器挂载开始；挂载前的静止沉降 tick 不覆盖。
- 单执行器、单次 CARLA 仿真；不构成生产安全认证。

本次结果证明：在纵向变化 `0.4004 m` 的真实新起点下，VLN-AVP 能依靠真实 Taichu 认知规划、Agent-Kernel 授权执行和真实环境反馈，独立完成完整泊车。
