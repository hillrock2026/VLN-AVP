# M1-VLN-CARLA-CAP-06-REVIEW — 连续恢复与 Navigation Recovery Skill 最小原型独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-VLN-CARLA-CAP-06-RESULT.md`（自报 **PASS（P0/P1/P2/P3 范围内）**）与 `docs/evidence/vln-carla-cap-06/`
- 评审方式：只读。未修改任何文件、未运行车辆/模型、未重启服务、未提交推送。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

P0（障碍解除后按新观测与新 clearance 重新评估并成功复用同一边）、P1（同一任务内两次独立恢复资格评估并完成泊车）、P2（`vln.navigation.recovery` Skill 已接入真实运行路径并被真实调用）、P3（timeout/stuck/collision 不进入普通恢复）四项主张均由源码、测试与真实运行证据独立证实。备注项为：P0 运行的脚本状态 `PARTIAL` 来自旧检查器"恢复必须换路线"的遗留假设（本评审已读该检查器源码证实，非导航失败，但状态字段仍显示 PARTIAL）；Skill 的 `need_observation`/`failed` 分支与 P3 仅单元测试覆盖（报告已如实声明）。

---

## 2. 评审对象、HEAD 与范围

- 仓库 `main` @ `2d88614bff8ccef2897b8178bf30a2835166c8b0`，与报告一致；无新提交。
- 实际改动与报告清单一致：新增 `src/vln/navigation/{recovery,__init__}.py`（git 未跟踪）、`tests/vln/test_navigation_recovery_skill.py`；修改 `scripts/carla_vln_navigate.py`、`pyproject.toml`（`packages` 白名单加入 `vln.navigation`，实测确认）、`tests/vln/test_carla_route_recovery.py`。
- **版本锚定**：`environment.json` 记录的 6 个源码哈希（含新增 `navigation/recovery.py` 与 `__init__.py`）经本评审 `sha256` 复算**全部与当前文件一致**——报告运行所用代码即当前代码。
- 三个运行目录（P0/P1/S3）与摘要、分析文件一致，无轮数/位移/候选数/阻塞值矛盾。

---

## 3. P0：障碍解除后的重新评估 — **成立**

**事件链（`P0_unblocked_reevaluation/result.json`，直接验证）：**

1. **真实 actor 与销毁**：锥桶 actor 522 记录于 `obstacles`（含 `removed=true`）；`obstacle_removals` 记录 `removed_round=3`、**`removed_frame=10745865`**、无销毁错误。销毁实现为 `_remove_injected_obstacles`（`carla_vln_navigate.py:485-530`）：真实 `actor.destroy()` + 从 clearance 点集 `_RUN_EXTRA_OBSTACLES` 移除该障碍的点——是真实场景状态变化，非 Python 计数器修改。
2. **时序**：销毁发生在第 3 轮循环开头、该轮观测之前（代码顺序 L3075-3081），证据上 `removed_frame=10745865` **早于** R3 观测帧 `10745888`，且 R2 观测帧为 10745857——三轮帧号严格递增，观测帧确实不同。
3. **clearance 重算、无缓存沿用**：R2 门禁证据（`stage=recovery_gate`）：`w6→w7` **0.002 m blocked=true**、`bypass_r1` 0.582 未阻塞；R3 仲裁阶段重算证据：`w6→w7` **0.858 m blocked=false**（worst 位姿现在指向远处静态点 (-7.0,-19.41) 而非锥桶）、`bypass_r1` 0.793。旧阻塞结论未沿用到下一轮——与 CAP-05 的"每轮重算"设计一致并被本次真实状态变化证实。
4. **同边复用与完整链路**：R3 真实模型请求（token 2756/1135、图像哈希匹配）→ 仲裁候选中 `w7` 不再 blocked → 选中**同一条 `w6→w7`** → 预检通过 → Kernel 执行 4.118 m success；R4 停车弧续接 9.374 m；最终 `(-9.489,-21.218)`、0.083 m / 3.542°、独立判定 **9/9**、0 碰撞、`task_status=goal_reached`、`stop.stage=goal`。
5. **PARTIAL 归因（本评审读检查器源码证实）**：三项 false 检查的计算逻辑位于 `carla_vln_navigate.py:4745-4797`——`recovery_route_changed` 要求每次恢复 `route_changed is True`；`recovery_reached_goal` 要求**最后一次恢复的当轮** `goal_reached is True`；`recovery_selected_edge_unblocked` 按"恢复所选边"在阻塞审计中查证。三者均内嵌"恢复 ⇒ 换路线/恢复轮直达目标"假设；本场景刻意复用解除阻塞后的同一边、目标在再下一轮达成，故三项 false。有意义的检查全部通过：`recovery_used_new_frame=true`、`recovery_executed=true`、`recovery_blocked_edges_recorded=true`；`second_recovery_*` 为 None（不适用）。**无其他未通过条件被遗漏**（检查项清单本评审逐项读取）。结论：PARTIAL 是遗留检查器语义产物，不影响真实任务完成判定（goal_reached + 9/9）。P0 的验收对象——"被阻塞边在新观测与重算 clearance 后重新获得资格并被实际执行成功"——完全达成，且按评审要求不要求切换路线。

---

## 4. P1：连续两次真实恢复并完成泊车 — **成立**

**`P1_two_consecutive_recoveries/result.json`（直接验证）：**

- **同一任务内的两次独立恢复资格评估**：
  - R2（帧 10747800）：预检拒绝 `w6→w7` 0 m；Skill `recover`，计数 **2/1/1**，fresh——`w7` 0.002 m 阻塞（主锥桶 actor 530）、`bypass_r1` 0.582 未阻塞。
  - R3（帧 10747831，与 R2 不同帧）：执行 `w6→bypass_r1` 5.029 m 后被**行驶中注入的第二锥桶**（actor 532，`secondary_mid`）停止；Skill 第二次评估 `recover`，计数 **3/1/2**，fresh——`bypass_r2` 阻塞、`bypass2_east/left` 未阻塞。
- **失败边不重试**：R2 失败边 `w6→w7` 被资格排除，R3 仲裁实际选择 `bypass_r1`（候选中 `w7` 标 blocked）。
- **两次恢复均为真实链路**：每轮独立模型请求（token 各异、`image_sha256_matches_frame=true`）、`frame_changed=true`、状态链接通过、重新仲裁（含当轮 blocked 过滤）、预检、Kernel 授权（jsonl 3 条事务对应 R1/R3/R4 执行段）；`recoveries[]` 2 条。
- **最终**：`(-9.383,-21.282)`、0.118 m / -2.226°、独立判定 **9/9**、0 碰撞；`status=PASS`。报告的 419.448 s 与记录一致（模型 385 s 长生成，报告如实标注仅作记录）。
- 无绕过预检/直接控制 CARLA/绕过 Kernel 的路径——两次执行段均有授权事务。

**区分口径**：这不是"一次恢复后多次执行"，而是两次基于不同真实观测（不同帧、不同障碍状态：一锥桶 → 两锥桶）的独立资格评估，各自触发了新模型轮与执行——满足验收要求。

---

## 5. P2：Navigation Recovery Skill 真实接入 — **成立（已接入真实运行路径）**

**源码（`src/vln/navigation/recovery.py`，直接验证）：**

- 输入 `RecoverySkillInput` 覆盖报告声明的全部字段（目标、观测帧/图像哈希、stop reason、executed/stopped、goal_reached、匹配节点、候选、失败边、证据状态、预算、开关）。
- 输出四状态语义明确且可区分：`recover`（fresh 且策略允许）/ `need_observation`（**证据不可用/未知时策略允许**——明确不是"无障碍"，而是要求新观测刷新）/ `safe_stop`（策略拒绝：全部确认阻塞、无前向边、唯一候选即失败边、预算耗尽、禁用）/ `failed`（内部异常 → 决策置 REFUSED、`new_observation_allowed=False`，不会发起恢复）。
- **无策略分叉**：内部调用既有 `evaluate_recovery_trigger`（CAP-05 策略）并消费既有 `forward_reachable_candidates` 产出的候选——Skill 只做包装与状态映射，不复制规则。
- 职责边界：不规划路线、不控制车辆、不触碰仲裁/预检/Kernel——纯决策层；执行仍走 `parking.move`。Agent-Kernel 未改不构成缺陷（职责边界在源码与运行证据中成立）。

**真实调用路径（直接验证）：**

- `carla_vln_navigate.py:4066-4088`：失败停点的生产路径构造 `RecoverySkillInput`（全部取自真实管线值）调用 `evaluate_navigation_recovery`，`recovery_decision = skill_result.decision` 直接驱动后续恢复流程，`rounds[*].recovery_skill` 记录完整元数据（状态、三计数、证据状态、策略决策）。
- **真实运行佐证**：P0 R2 记录 `recovery_skill={status:recover, 2/1/1, fresh}`；P1 R2/R3 各记录一次（2/1/1 与 3/1/2）；S3 全程无 `recovery_skill` 字段（未触发）。Skill 结果与后续行为（新观测轮、仲裁选择、Kernel 执行）在证据中可逐环关联。
- 关键分支语义核验：`unavailable/unknown → need_observation`（不解释为无障碍，`blocked_count=0` 且元数据如实记录证据状态）；预算耗尽/禁用 → `safe_stop`；异常 → `failed` 且不恢复——均有单测固定（`test_skill_requires_a_new_observation_when_evidence_is_unavailable`、`test_skill_stops_when_budget_is_exhausted`、`test_skill_reports_failed_when_inputs_break_the_pipeline` 等）。

**结论：这是一个被真实导航运行调用并留证的最小 Skill，不是孤立模块。**

---

## 6. P3：timeout / stuck / collision 最小安全行为 — **成立（限定结论）**

- 源码（直接验证）：`route_recovery.py:37-40` 的可恢复集合为 `RECOVERABLE_PRE_MOTION_REASONS={safety_precheck, clearance_preecheck}`、`RECOVERABLE_BLOCKED_STOP_REASONS={obstacle, clearance_margin}`——**timeout/stuck/collision 均不在集合内**；`evaluate_recovery_trigger` 对集合外 stop_reason 显式 REFUSED（"not a recoverable…"），无把未知 reason 当可恢复的默认分支。
- Skill 层映射：refused → `safe_stop`（参数化测试 `test_skill_stops_on_non_recoverable_failures` 覆盖 timeout/stuck/collision 三项）；策略层新增测试断言 collision/timeout REFUSED 且原因含 "recoverable"。
- 报告准确区分了单元测试覆盖与真实端到端覆盖：**未执行真实碰撞/卡死/超时运行**（碰撞具破坏性）——此为限定披露，符合任务要求，不能被描述为已完成端到端验证。

---

## 7. 测试结果核对

本评审独立复跑：

- `tests/vln/test_navigation_recovery_skill.py`：**11 passed**（9 个测试函数、其中非可恢复失败参数化 ×3 = 11 个用例，与报告"11 个用例"一致）。
- 聚焦三文件（skill + route_recovery + route_arbitration）：**62 passed**。
- 全量 `tests/vln -k "not four_repository_images"`：**1 failed, 1132 passed, 3 skipped, 1 deselected**——与报告的 1132 passed **逐字一致**；唯一失败为既有 `images/` 数量断言（12 vs 4，多轮前评审已核实其断言体与目录现状，与本任务改动无代码或数据交集）。
- Skill 测试为行为断言（status、`new_observation_allowed`、三计数、决策状态、元数据），非仅字段检查；mock 仅隔离输入，策略与 Skill 均为真实实现。
- 未发现 CAP-05 既有行为回归（CAP-05 的 5 个测试仍在且通过；全量通过数按 1132 = CAP-05 时代码 +11 skill + 若干恢复测试净增推算自洽）。

---

## 8. 阻塞问题

**未发现。**

## 9. 非阻塞备注

1. **P0 的脚本 `status=PARTIAL` 保留**：三项遗留检查（`recovery_route_changed` 等）不支持"同一边解除阻塞后合法复用"的语义；报告选择不改旧检查器以免影响其他场景语义。本评审证实归因准确，但该状态字段与 `task_status=goal_reached`/9/9 并存，后续读者需依赖报告解释——属遗留口径问题，非本次缺陷。
2. Skill 的 `need_observation` 与 `failed` 分支仅单测触发，真实运行中证据均 fresh、无异常（报告 §8.4 已声明）。
3. P0 是"整轮边界"的可控移除，非行驶中自然消失；验证的是重评估机制而非实时解除检测（报告 §8.1 已声明）。
4. P3 无真实端到端碰撞/卡死/超时运行（已声明，任务不要求）。
5. n=1/场景；同步模式；P1 的 419 s 含异常长生成，仅作记录。
6. 连续恢复后的第三次阻塞（预算 2 用尽即停）未实测，符合设计。

---

## 10. 最终结论（逐问回答）

- **P0 是否成立？** 成立。真实 actor 销毁先于新观测帧（10745865 < 10745888），clearance 由 0.002/blocked 重算为 0.858/unblocked 且无缓存沿用，同一条 `w6→w7` 经完整链路执行成功，独立判定 9/9。`PARTIAL` 经检查器源码证实为遗留"必须换路线"假设的产物，不影响任务完成判定。
- **P1 是否成立？** 成立。同一任务内两次基于不同真实观测与不同障碍状态的独立恢复资格评估（2/1/1 与 3/1/2），失败边未重试，两次均经模型/仲裁/预检/Kernel 完整链路，最终 9/9、0 碰撞。
- **P2 是否真正接入真实运行路径？** 是。生产代码在失败停点真实调用 `evaluate_navigation_recovery` 并以 `recovery_skill` 留证；三个真实运行中 Skill 被实际触发（P0×1、P1×2）且结果与后续行为可逐环关联；策略无分叉、职责边界清晰。
- **P3 的限定安全行为是否成立？** 成立。可恢复集合明确排除 timeout/stuck/collision，策略层与 Skill 层测试固定"拒绝并 safe_stop"；真实端到端未覆盖且已如实披露。
- **CAP-06 是否可以验收通过？** **可以（ACCEPTED_WITH_NOTES）**。四项目标在声明范围内均有充分的源码、测试与真实运行证据；备注项均为已披露的覆盖边界与遗留口径，不动摇核心结论。
