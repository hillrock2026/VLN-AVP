# M1-VLN-AVP-CAP-10A-01-REVIEW
# Multi-Scenario Autonomous Parking Capability Benchmark — 独立只读评审

- 评审日期：2026-10-31
- 评审对象：`docs/M1-VLN-AVP-CAP-10A-01-RESULT.md`、`docs/evidence/vln-avp-cap-10a-01/`（142 MB 原始证据）、新增源码与测试
- 评审方式：源码审阅 + 原始证据逐项核验 + 统计独立复算 + 测试复跑（未启动 CARLA/Taichu，未执行车辆实验，未修改任何文件）
- 报告自评：**PARTIAL**（代码 YES / 实验 YES / 能力 PARTIAL，2/4 有效运行成功）

---

## 1. 最终裁决

### **ACCEPTED_WITH_NOTES**

理由：

- **实验真实**：5 个场景均为真实 CARLA 0.10.0 + 真实 ZDTaichu5.0-9B（每次 planner 调用有真实 `chatcmpl-*` response id；模型服务 PID 5699 已连续运行 8 天未重启；CARLA PID 284234 未重启）。无 mock 模型输出、无预设决策、无固定轨迹——S2 的 binding 占用判断在 4 个视图间真实变化且最终误判，恰是真实感知行为而非脚本。
- **Kernel 安全链完整**：每 run 一个独立 Session；全部实际运动 trace `authorized=true`；无 CARLA 直驱；Gate 仅由真实 Verifier 结果产生（S2/S4 的 gate 字段诚实为 null）。
- **统计准确**：所有核心数字（场景数、有效数、成功/失败/安全停止/无效、成功率 2/4、模型调用 6/5/10/5/0、距离 26.150/0/29.428/5.488/0、耗时）均由评审从原始证据独立复算吻合；INVALID_RUN（S5 spawn 失败）被正确排除出能力分母，分类逻辑有原则（spawn 失败发生在 Session/模型活动之前）。
- **结论诚实**：报告自评 PARTIAL，明确"每场景仅一次运行不能声称稳定"、明确未验证不同目标 bay / 最终入位方向 / 动态障碍 / Recovery，无跨场景泛化的过度宣称。
- 备注项见 §3：失败 run 缺少 session.close artifact（P2，报告已自declared）、S2/S5 摘要事后重建（P3，已声明且原始数据完好）等，均不阻断本基线的成立。

---

## 2. 核心证据核查

| # | 报告主张 | 实际证据 | 独立核对结果 | 是否成立 |
|---|---|---|---|---|
| 1 | 使用真实 ZDTaichu5.0-9B | 各 run `model_calls.jsonl` planner 调用均带真实 `chatcmpl-*` id（S1 5 个、S3 6 个、S4 4 个，互不重复）；`model_endpoint=127.0.0.1:8100`，参数 `4096/0.0/true` 五 run 一致 | `ps` 证实服务进程 PID 5699（`vln-zdtaichu` env `server.py`，ELAPSED 8 天）未重启 | ✅ |
| 2 | 真实 CARLA、真实图像与物理状态 | 每 run 目录含真实相机 PNG（binding/approach/verification 各视图，帧号互异）；Verifier `final_transform.source="live CARLA transform"`；帧号随 run 递增（14119254→14155072） | `ps` 证实 CARLA PID 284234（ELAPSED 4 天）未重启；每场景 `load_world` 重置 | ✅ |
| 3 | 真实车辆运动、真实 Skills | trace 坐标链复算：S1 10 段 26.150 m、S3 11 段 29.428 m、S4 1 段 5.488 m、S2/S5 0 段；九阶段产物目录（goal/binding/approach/alignment/entry/refinement/verification/final）齐全 | 与 summary 及报告完全一致 | ✅ |
| 4 | 独立 Verifier/Gate | S1/S3 `verifier.json` 30 项具名检查全 True、`FINAL_PARKING_VERIFIED`；`completion_gate.json` `PARKING_COMPLETED`（decision id 不同）；S2/S4 gate/verifier 诚实为 null | 测量值（center 0.0594、heading 2.1568/2.1566 等）与报告逐位一致 | ✅ |
| 5 | 唯一 Session、无第二 Runtime | 每 run 独立 session id（`cap10a01-<scenario>-r1`）；runner 每 run 新起 kernel_host 子进程 | S1/S3 `session.close=DESTROYED`；S2/S4 无 close artifact（见 P2-1） | ✅（含声明缺口） |
| 6 | Kernel Authorization / single-use permit | S1/S3/S4 全部 trace 记录 `authorized=true`、`status=completed`；`entry_authorization.json` 具真实 authorization_id | 未发现任何绕过；本任务 diff 未触及 AgentIntent/Arbiter/Authorization/Gate | ✅ |
| 7 | 场景具有实质差异 | spawn 逐场景不同：w6(-5.0997,-9.9013,-75°)、w5(-6.2992,-8.501,-50°)、w4(-7.5989,-7.6008,-35°)、w7(-4.1985,-11.7017,-83°)；路线长与结果剖面不同（S3 4 次 binding + 3 轮 approach + 29.428 m vs S1 1+2+26.150 m） | 起点差异真实有效；**目标车位与最终入位方向固定**（bay03 专项），报告已明确声明该边界，未伪装 | ✅（按声明边界） |
| 8 | 无场景间状态污染 | 每 run `world_reset.json`：reset 前/后 `vln_actors=[]`、`clean_after_reset=true`；run 后 `world_after_run.vln_actors=[]`；actor_count 回到 16 | 五个 run 均干净，无遗留 Actor | ✅ |
| 9 | S2 = TARGET_BINDING 真实失败（SAFE_STOP、无运动） | `binding_attempts.json` 原始记录：v1 模型答 A/bay11=vacant、B/bay03=vacant→ambiguous；v_left/v_left2/v_high 三视图 A=vacant、B=occupied→持续绑定 bay11；Binder 目标校验拒绝（bay11≠bay03）→RuntimeError；trace 0 条 | 模型占用判断与视角真实变化且最终错误；误绑定被安全拦截，无运动 | ✅ |
| 10 | S3 = 成功（远端起点） | 4 次 binding（v1 refused→v_left ambiguous→v_left2 ambiguous→v_high bound bay03，该视图 A 即 bay03，无 misbinding）+ 3 轮 approach；Verifier 30/30；session DESTROYED | 模型调用 10 次、437.967 s、29.428 m 复算一致 | ✅ |
| 11 | S4 = ENTRY 真实失败 | `alignment_state_final`：x=-3.8818, y=-17.1807, yaw=-89.0895°（与报告一致）；`entry/result.json` `ENTRY_REJECTED`，error 逐字为 `required_steer_exceeds_limit:56.908`；entry_exit_code=2；Entry 无运动（trace 仅 1 条 approach 记录） | 失败发生在现有 Entry 几何兼容性，非模型输出错误；Alignment 报告完成 | ✅ |
| 12 | S5 = INVALID_RUN（spawn 冲突） | `run.log` line 28：`RuntimeError: spawn failed for vln_ego_01e at (-3.90, -14.00)`；model_calls 0；0.626 s；Session 从未创建业务活动 | 分类原则成立：失败先于 Session/模型，属场景配置错误；排除出分母正确 | ✅ |
| 13 | 统计：5 配置 / 4 有效 / 2 成功 / 50% | summary.json + 逐 run 复算：成功 S1/S3；SAFETY_STOP S2；FAILED S4；INVALID S5；模型调用 6+5+10+5=26；有效 wall 263.973+106.521+437.967+236.833=1045.294 s；成功均值 8.0 次 / 350.97 s | 全部独立复算吻合；无效运行未混入成功样本或能力失败 | ✅ |
| 14 | Runner 不重试、不改结果、无预设 | `cap10a01_benchmark.py` 审阅：每场景 subprocess 运行既有 live driver（`--experiment-group baseline`，Memory disabled）；`_classify` 要求 parking_completed+Verifier 30/30+Gate+0 碰撞+清理才算 SUCCESS；INFRASTRUCTURE_ERROR/INVALID_RUN 排除出分母 | 代码无任何模型答案注入路径；S2 事后修复仅限 runner 后处理（读 binding_path 兜底），run 数据未动 | ✅ |
| 15 | 新增测试 7 项 + 回归 | `test_cap10a01_scenarios.py` 7 项实质断言（4–6 场景、唯一 ID、bay03 边界、节点合法、yaw 一致、hash 稳定/随配置变、拒绝非法 manifest） | 复跑 7 passed；全量 `tests/vln` 复跑 2 failed / 1565 passed / 6 skipped（+7 为新测试；两项失败仍为历史 images 断言，实际 12 vs 期望 4，未掩盖） | ✅ |
| 16 | 未 commit/push、sibling 未动、模型/CARLA 未重启 | git 状态与报告一致（本任务已跟踪修改仅 live 脚本；新增 scenarios/benchmark/config/test 四文件）；sibling clone 0 dirty；PID 5699/284234 存活且未重启 | Kernel host SHA 五 run 一致（`6239ca8d…`，与 CAP-09A-02/03 同一二进制） | ✅ |

---

## 3. 问题分类

### P0（严重安全或真实性问题）

None。

### P1（核心能力主张不成立）

None。

### P2（重要证据或统计缺陷）

1. **失败 run 缺少 session.close artifact**（S2、S4）：`session.json` 为 `{get: null, close: null, get_after_close: null}`——driver 在 binding 失败 / Entry 非零退出路径直接终止 kernel_host 进程，未走 `session.close`。证据位置：`docs/evidence/vln-avp-cap-10a-01/S2_w5_aisle_mid/run_01/session.json`、`S4_w7_short_aisle/run_01/session.json`；报告 §9 已自declared 该缺口。影响：不影响成功样本有效性与统计（S1/S3 正常 DESTROYED；每 run 独立 host 进程，无跨 run 泄漏），但失败路径的 Session 生命周期不完整，应在 CAP-10B 修复（失败时也优雅 close 并留证）。

### P3（非阻塞问题）

1. **S2/S5 摘要事后重建**：summary `postprocess_note` 与 notes 声明 runner 后处理 bug（`target_binding=None`）在 run 结束后修复、summary 重新生成而未重跑场景。佐证：S2 的 `world_after_run` 使用 `sync` 键而其余 run 为 `synchronous_mode`（快照代码版本差异）。原始 run 数据（result.json/run.log/model_calls/trace）完好且与摘要一致，故仅为来源标注问题；建议后续 runner 版本化输出或冻结首次摘要。
2. **每场景仅 1 次运行**：无重复、无统计功效；报告已明确"不能声称稳定"。2/4 只能作为初步基线。
3. **目标车位固定 bay03 / 最终入位方向固定**：`parking_scenarios.py` 硬性校验 `target_bay == "bay03"`（`src/vln/carla/parking_scenarios.py:102-111`）——这是诚实的能力边界声明（Alignment/Entry/Refinement/FinalVerifier 为 bay03 专项几何），但意味着本基线只覆盖"不同起点"维度，不覆盖"不同目标/不同入位方向"维度；报告未夸大，此备注仅防止后续误读为"多目标能力基线"。
4. **S5 的 result.json 内部状态为 `FAIL`，runner 归类 `INVALID_RUN`**：两级状态不一致但均有记录且理由充分（spawn 失败先于能力阶段）；建议后续在 driver 侧直接写 `INVALID_RUN` 以消除双口径。

---

## 4. 能力基线结论

**已验证（单次运行证据）：**

- 起点 w6（参考）与 w4（远端、-35° 初始 heading、最长路线）可完成完整九阶段真实泊车：Kernel 授权运动、0 碰撞、Verifier 30/30、PARKING_COMPLETED、Session 正常关闭、无遗留 Actor。
- w4 远端起点相对 w6 的代价可量化：+4 次模型调用（10 vs 6）、+3 轮 binding/approach 重试、+3.278 m 距离、+174 s wall time——多视角重观察与多轮 approach 仍能收敛。
- 失败被安全拦截：S2 错误绑定（bay11）被 Binder 目标校验拒绝，零运动；S4 Entry 几何不合格在运动前被拒；两例均 0 碰撞、无越权。

**未通过的场景（真实能力边界）：**

- S2（w5，-50° heading）：TARGET_BINDING 阶段模型占用判断持续性错误（4 视图中 3 个把真实占用的 bay11 判空闲、空闲的 bay03 判占用）。
- S4（w7，-83° heading）：ALIGNMENT 完成后 ENTRY 路线生成要求转向 56.908°，超出当前 Entry 几何限制，运动前被拒。
- S5（w8）：场景配置本身无效（spawn 与静态几何冲突），非能力样本。

**失败集中阶段：** TARGET_BINDING 1 例、ENTRY 1 例（+1 例场景初始化无效）。

**当前证据不能支持的主张：**

- 不能声称任何场景"稳定"成功（每场景 1 次）；
- 不能声称跨起点 50% 成功率具有统计意义（n=4）；
- 不能声称不同目标车位、不同最终入位方向、动态障碍、Recovery 闭环能力（未验证，且部分为已知 bay03 专项边界）；
- 不能把 S5 从分母排除解读为"回避失败"——其失败先于任何能力活动，分类有据。

---

## 5. 下一阶段建议（CAP-10B-01）

仅依据本次真实失败与缺口，按优先级：

1. **Target Binding 鲁棒性（对应 S2）**：多起点/多视角下的占用判断与身份一致性——视图序列重观察策略、占用判断的跨视图一致性校验、避免把"无法确定"漂移为"空闲/占用"；修复后以相同 manifest 复跑 S2。
2. **Alignment→Entry 几何兼容（对应 S4）**：统一 Alignment 终止姿态容差与 Entry route 转向限制（56.908° vs 现限制），或在 Entry 拒绝后增加受控 re-staging/重新对齐，而不是直接 FAIL；修复后复跑 S4。
3. **失败路径的 Session 生命周期（对应 P2-1）**：driver 在 binding/entry 失败时优雅执行 `session.close` 并保存 artifact，使失败 run 具备与成功 run 相同的证据完整性。
4. **场景预检（对应 S5/P3-4）**：正式 run 前 spawn 可用性、静态几何、目标可见性、路线可达性预检；driver 统一 `INVALID_RUN` 口径。
5. 上述修复后以相同 manifest 重跑全部场景并增加重复次数，再谈统计显著性与后续（不同目标 bay 的几何扩展、Recovery 闭环）——在此之前不做泛化结论。
