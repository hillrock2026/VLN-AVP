# M1-VLN-CARLA-CAP-06-RESULT — 连续恢复与 Navigation Recovery Skill 最小原型

- 执行日期：2026-10-29/30（UTC run id `2026-10-29T16:…Z`）
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 模型：`ZDTaichu5.0-9B`（真实 HTTP，`enable_thinking=true`）；CARLA 0.10.0 `UndergroundCarPark`
- **最终状态：`PASS`（P0/P1/P2/P3 范围内）**
- 真实运行 3 次；未重启服务、未 commit/push、未改动 sibling `Agent-Kernel`。

> P0 的脚本 `status=PARTIAL` 来自“恢复必须换一条路线”的旧检查（本次是同一被阻边解除后合法复用），不是导航或泊车失败。物理结果与独立泊车判定均为通过，详见 §3。

---

## 1. 实际修改

| 文件 | 修改 |
|---|---|
| `src/vln/navigation/recovery.py`（新增） | `vln.navigation.recovery` 最小 Skill：输入目标、观测、状态、候选/阻塞证据、失败边、预算；输出 `recover / need_observation / safe_stop / failed`；内部调用既有 `evaluate_recovery_trigger`，不规划、不控制车辆。 |
| `src/vln/navigation/__init__.py`（新增） | 导出 Skill。 |
| `scripts/carla_vln_navigate.py` | ① 失败停点改为调用 Skill（`rounds[*].recovery_skill` 留证），不再内联计数；② 新增 `--remove-obstacles-round N`：在第 N 轮开始时销毁已注入的真实障碍物并移除其 clearance 点，用于 P0 的可控真实状态变化。 |
| `pyproject.toml` | 显式包列表加入 `vln.navigation`（此前 `packages` 是白名单）。 |
| 测试 | 新增 `tests/vln/test_navigation_recovery_skill.py`（11 个用例，含 timeout/stuck/collision 参数化）；`test_carla_route_recovery.py` 增加 timeout/stuck/collision 不可恢复测试；`test_carla_route_arbitration.py` 保留 CAP-05 的 blocked 证据测试。 |

**未改**：路线仲裁选择/拒绝规则、安全预检阈值、Kernel 授权、独立泊车判定、停车目标与 U-turn 排除、Prompt、`enable_thinking` 默认值。**Agent-Kernel 未改**：`runtime_host/kernel_host.cpp` 只注册 `test.echo` 与仿真用 `parking.move`，并明确“不定义导航能力”；恢复是决策层 Skill，执行仍走既有 `parking.move`。

### Skill 的实际调用路径（真实运行已验证）

```
失败段（safety_precheck / obstacle）
 → evaluate_navigation_recovery(RecoverySkillInput)      # skill
     → forward_reachable_candidates（既有，含 U-turn/其他停车目标排除）
     → 停点真实 _blocked_candidate_edges
     → evaluate_recovery_trigger（既有策略）
 → recover / need_observation：下一轮新观测 → arbitrate_route → 安全预检
 → Agent-Kernel parking.move → CARLA 状态反馈
```

`blocking_evidence=fresh` 时只把“未被确认阻塞且非失败边”的候选计入资格；`unavailable/unknown` 返回 `need_observation`（继续用新观测+仲裁+预检判定），不宣称安全；无候选或预算耗尽返回 `safe_stop`；Skill 内部异常返回 `failed` 且不发起恢复。

---

## 2. P0：障碍解除后的重新评估（真实 CARLA）

场景：`w4 → bay03`，`segment_nodes=2`。第 2 轮在 `w6→w7` 前注入真实锥桶（actor 522）；**第 3 轮开始前销毁该锥桶**（`--remove-obstacles-round 3`，销毁帧 10745865）。

| 轮 | 观测帧 | Skill / 资格 | 阻塞证据 | 仲裁与执行 |
|---:|---:|---|---|---|
| 1 | 10745764 | — | — | `w4→w5`，2.858 m |
| 2 | 10745857 | **recover**：forward 2 / blocked 1 / eligible 1，fresh | `w7` **blocked，min_clearance 0.002 m**；`bypass_r1` 0.582 m 未阻塞 | 模型 RIGHT，仲裁 `w6→w7`，预检命中锥桶，**0 m** |
| 3 | 10745888 | 新帧；锥桶已销毁 | 同一停点重算：`w7` **0.858 m，blocked=false**（`blocked_edges=[]`） | 模型 RIGHT，仲裁**同一 `w6→w7`**，执行 **4.118 m** |
| 4 | 10745996 | — | — | `w8→park_entry`→`park_slot`，9.374 m |

最终 `(-9.489,-21.218)`、距 bay 中心 0.079 m、航向 3.542°、`parking_verdict` **9/9**、0 碰撞；4 轮、230.132 s。

**结论**：同一被阻边在真实障碍移除后，依据**新观测与重算的 clearance** 重新变为可选并被实际执行；旧阻塞结果没有被当作当前状态，也没有永久锁死路线。

**为什么脚本 `status=PARTIAL`**：`recovery_route_changed`、`recovery_reached_goal`、`recovery_selected_edge_unblocked` 三项检查假设“恢复必须换路线”；本场景刻意复用同一被阻边，故这三项为 false。`task_status=goal_reached`、独立泊车判定 9/9 均通过。该检查产物未修改，以免影响其他场景的语义。

---

## 3. P1：连续两次真实恢复并完成泊车

场景：DEMO-08A 双锥桶（主锥桶封 `w6→w7`；第二锥桶在 `bypass_r1→bypass_r2` 行驶中注入）。

| 轮 | 观测帧 | Skill / 资格 | 执行 |
|---:|---:|---|---|
| 1 | 10747707 | — | `w4→w5`，2.858 m |
| 2 | 10747800 | **recover** 2/1/1，fresh（`w7` 0.002 m 阻塞；`bypass_r1` 0.582 m 未阻塞） | 预检拒绝 `w6→w7`，0 m |
| 3 | 10747831 | **recover** 3/1/2，fresh（`bypass_r2` 被第二锥桶阻塞；`east`/`left` 未阻塞） | `w6→bypass_r1`，5.029 m，运动中第二锥桶停止 |
| 4 | 10748182 | — | 模型 LEFT，`bypass_r1→bypass2_left`，10.561 m |

最终 0.118 m / -2.226°、9/9、0 碰撞；4 轮、419.448 s（模型 385.072 s，本轮生成明显偏长，仅作记录）。两次恢复均有**新帧**（`frame_changed=true`）、新真实请求、重新仲裁/预检/Kernel 授权；失败边未重复盲目尝试（第 2 轮失败边 `w6→w7`，第 3 轮改走 `bypass_r1`）。

## 4. 无障碍对照

3 轮、16.349 m、0.083 m / 3.543°、9/9、0 碰撞、177.547 s；`recovery_skill` 全程未触发。

---

## 5. P3：timeout / stuck / collision 的最小行为

核查结论：现有实现已满足最低要求，本任务**未改生产代码**，只补测试。

| 情形 | 现有行为 | 恢复 |
|---|---|---|
| 段超时 | `stop_reason=timeout`；任务级墙钟上限置 `timed_out` | 不在可恢复集合 → 不自动恢复，安全终止 |
| stuck | `route_control` 判定 `stuck`，段停止 | 不可恢复 |
| collision | 停车/直行段置 `stop_reason=collision`，任务按安全停止退出 | 不可恢复，不盲目恢复 |

新增测试：策略层 `timeout/stuck/collision` 均 refused；Skill 层同映射为 `safe_stop`。**未覆盖**：真实碰撞/卡死/超时的端到端运行（碰撞测试具有破坏性，未执行）。

---

## 6. 测试

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py src/vln/navigation/recovery.py` | 通过 |
| `python3 -m pytest tests/vln/test_navigation_recovery_skill.py tests/vln/test_carla_route_recovery.py tests/vln/test_carla_route_arbitration.py -q` | 全部通过 |
| `python3 -m pytest tests/vln -q -k "not four_repository_images"` | **1132 passed, 3 skipped, 1 deselected** |

既有失败：`tests/vln/test_image_input.py::test_existing_repository_image_summary`（12 vs 4 张图），与本任务无关，未修改。

新增 Skill 测试覆盖：单条未阻塞替代 → `recover`；全部确认阻塞 → `safe_stop`；证据不可用 → `need_observation` 且 blocked 计数为 0；预算耗尽/禁用 → `safe_stop`；失败边不得计为替代；timeout/stuck/collision → `safe_stop`；坏输入 → `failed`（决策为 refused）；非 payload 参数 → `TypeError`。

---

## 7. 结果分类与安全边界

| 场景 | 分类 |
|---|---|
| P0 | **导航成功并完成泊车**（独立判定 9/9）；脚本状态 PARTIAL 仅由旧恢复检查产生 |
| P1 | **导航成功并完成泊车**（PASS） |
| 对照 | **导航成功并完成泊车**（PASS） |
| 安全拒绝 / 预算耗尽 | 本轮未构造（CAP-05 已覆盖）；Skill 的 `safe_stop` 分支由单测覆盖 |

- 未放宽任何阈值；两次恢复仍经仲裁、预检与 Kernel 授权；碰撞 0；无未授权移动。
- 未把“未检测到阻塞”当安全证明：Skill 只排除已确认阻塞，执行前预检仍重新判定。
- 障碍解除是脚本控制器的真实 actor 销毁，清除了对应 clearance 点；不是手工改计数。

---

## 8. 尚存风险与未覆盖

1. **P0 是可控的“整轮边界”移除**，不是行驶中自然消失；验证的是“新观测+重算证据后重新评估”，不是动态障碍瞬间解除的实时检测。
2. **P0 复用同一被阻边**，导致三项旧恢复检查为 false；报告已按证据区分，但脚本状态仍显示 PARTIAL。
3. **样本量**：每场景 1 次；CARLA 同步模式；P1 的 419 s 受长生成影响，不作性能结论。
4. **Skill 的 `failed` 与 `need_observation` 分支只在单测触发**，真实运行未出现证据不可用或 Skill 异常。
5. **P3 未做真实碰撞/stuck/timeout 运行**，只有策略与映射测试；真实超时/卡死下的任务级行为仍属部分覆盖。
6. 恢复仍只覆盖“预检拒绝/受阻停止”；`timeout/stuck/collision` 明确不自动恢复。
7. 未验证连续恢复后的第三次阻塞（预算 2 已用尽即停止，符合设计）。

---

## 9. 交付物

```text
docs/M1-VLN-CARLA-CAP-06-RESULT.md
docs/evidence/vln-carla-cap-06/
├── environment.json             HEAD、服务、最终代码/测试哈希、测试结果、Kernel 能力说明
├── analysis.json                3 次运行的逐轮候选/阻塞证据/Skill 结果/执行/耗时
├── run_summary.txt              人读版逐轮摘要（含 blocked clearance 与 Skill 计数）
├── repro_commands.txt           P0/P1/控制命令、GPU 采样、测试
├── code_change.txt              Skill、障碍移除、包列表、P3 核查
├── sha256sums.txt               证据文件哈希（PNG 除外）
├── P0_unblocked_reevaluation/   同一被阻边解除后重新评估并泊入
├── P1_two_consecutive_recoveries/ 两次连续恢复 + 泊车 PASS
└── S3_no_obstacle_control/      无障碍对照 PASS
```

关键字段：`rounds[*].recovery_skill`（Skill 状态/计数/证据状态/策略）、`rounds[*].recovery_candidates`（逐边 blocked 与 clearance）、`recovery_blocked_edges[].stage=recovery_gate`、`obstacle_removals`、`rounds[*].linkage`、`final_state`、`parking_verdict`、`kernel_bridge_transactions.jsonl`。

**最终状态：`PASS`（P0/P1/P2/P3 范围内）；Skill 已接入真实调用路径，连续恢复与状态变化重新评估均由真实运行支持。**
