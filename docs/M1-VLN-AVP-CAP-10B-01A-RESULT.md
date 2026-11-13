# M1-VLN-AVP-CAP-10B-01A-RESULT
# Target Binding Recovery — Original S2 (w5 aisle mid)

- 执行日期：2026-10-31
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PARTIAL**
  - 代码实现：**完成**（存在 1 项关键证据策略缺口，见 §8）
  - 单元测试：**通过**（新增 14/14）
  - 真实 S2 重跑：**完成**
  - bay03 恢复：**是**（真实绑定 + 完整泊车）
  - 安全拒绝：**未触发**
  - 证据安全性验证：**未通过**
- 未 commit、未 push、未 reset/clean/stash；未修改独立 sibling clone；未重启 Taichu，未修改模型参数、权重或服务配置。

---

## 1. 任务目标与直接结论

任务要求修复 CAP-10A-01 中 S2（`w5` 中段车道，目标 `bay03/park_slot`）的 Target Binding 失败，并在同一个 Agent-Kernel Session 内重新运行真实 S2，报告：

1. 是否成功恢复 `bay03`；
2. 或是否安全拒绝。

本次真实结果：

| 问题 | 结论 |
|---|---|
| 是否恢复 bay03 | **是**。普通四视角绑定仍失败后，target-only 恢复观测绑定到 `bay03/park_slot` |
| 是否完成完整泊车 | **是**。`FINAL_PARKING_VERIFIED` 30/30，`PARKING_COMPLETED` |
| 是否触发安全拒绝 | **否** |
| 是否满足“不得选择性忽略相反证据” | **否**。恢复评估未融合普通绑定中 3 次 `bay03=占用` 的相反判定；关键视角之一视觉退化（见 §8） |
| 总体能力验证 | **PARTIAL** |

本次运行的正确泊车结果本身是真实的；但“基于可信证据完成恢复绑定”这一能力主张**尚不成立**。

---

## 2. Git 与工作区

| 项目 | 值 |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 无 |
| 本任务修改的已跟踪文件 | `scripts/carla_cap08c01_session_parking.py`、`scripts/carla_cap08c02_live_parking.py`、`scripts/carla_vln_bind_target.py`、`src/vln/carla/parking_entities.py`、`src/vln/vlm/binding_prompt.py` |
| 本任务新增源码 | `src/vln/nav/binding_recovery.py`（530 行）、`tests/vln/test_binding_recovery.py`（334 行） |
| 本任务新增证据 | `docs/evidence/vln-avp-cap-10b-01a/` |
| 既有未提交修改 | CAP-09A Memory / Context / Prompt 与 live driver 修改，全部保留 |
| commit / push | 未执行 |

本任务未修改 `Agent-Kernel/`，未修改 `src/vln/nav/` 中既有绑定/导航实现（只新增 `binding_recovery.py`）。

---

## 3. 实现内容

### 3.1 车位身份与占用判定分离

新增 `src/vln/nav/binding_recovery.py`：

- `TargetIdentityObservation`：由地图投影得到的 `parking_bay_id` / `slot_node_id`、临时标签、frame、图像 hash、视角、可见性、投影角点/bbox、方位/距离；`identity_status` 仅 `CONFIRMED/UNKNOWN`，来源固定为 `map_geometry_projection`。
- `TargetOccupancyEvidence`：单视角占用证据，携带 observation id、frame、bay/slot、标签、视角、相机位姿、图像引用/hash、`VISIBLE/PARTIALLY_VISIBLE/OCCLUDED/NOT_VISIBLE`、`vacant/occupied/unknown`、模型原文、质量分。
- `assess_target_occupancy(...)`：
  - 只接受目标 bay/slot 且身份确认的证据；
  - 按图像 hash 与 frame 去重；
  - 超过 `max_frame_age` 的陈旧证据忽略；
  - 非可见证据忽略；
  - 任一新鲜 `OCCUPIED` 即判 `OCCUPIED`，冲突不做多数表决；
  - 全部 `VACANT` 且独立视角数 ≥ `min_views`（默认 2）才判 `VACANT` 且 `sufficient`；
  - 其余为 `UNKNOWN`，并记录 `ignored` 与 `reasons`。
- `build_recovery_binding(...)`：`VACANT/sufficient → BOUND`，`OCCUPIED → REFUSED`，`UNKNOWN → UNVERIFIED`。

### 3.2 目标立体体积投影与观测

修改 `src/vln/carla/parking_entities.py`：

- 新增 `project_bay_volume(...)`（`parking_entities.py:269`）：将车位地面四边形向上拉伸 `height_m=2.2`，投影 8 个角点，返回立体体积线框。

修改 `src/vln/vlm/binding_prompt.py`：

- 新增 `build_target_occupancy_prompt(label, instruction)`（`binding_prompt.py:82`）：只判断单个立体车位；要求依据车身/轮胎/接地处；明确“无法确定不得当作空闲”；严格两行输出 `A: 空闲/占用/无法确定` 与 `Selected: A`。

修改 `scripts/carla_vln_bind_target.py`：

- 新增 `_crop_rgb`、`_draw_volume`、`run_target_occupancy_observation(...)`（`carla_vln_bind_target.py:530`）。
- 每轮采集真实新帧，投影目标立体体积，要求 8 角点全部在画面内，裁剪目标区域，绘制青色线框与标签 `A`，调用真实 ZDTaichu5.0-9B，解析两行结果，写出单次观测 JSON/PNG。
- 纯相机观测，不产生车辆运动。

### 3.3 有界恢复与 Session 集成

修改 `scripts/carla_cap08c02_live_parking.py`：

- `RECOVERY_VIEWS`（`carla_cap08c02_live_parking.py:297`）：`v1_volume`、`overhead_volume`、`left_volume`。
- `_run_binding_recovery(...)`（`carla_cap08c02_live_parking.py:308`）：普通绑定失败后，最多 3 个 target-only 视角；每轮后重新评估，`OCCUPIED` 或 `VACANT/sufficient` 即停止；写 `recovery.json`、`recovery_assessment.json`、`recovery_summary.json`；成功时生成候选并复用既有 `TargetBinding` 类型。
- CLI：`--binding-recovery-max-views`（默认 3）、`--binding-recovery-min-vacant`（默认 2），并校验 `2 <= min <= max <= 3`。
- 恢复是既有 `TARGET_BINDING` 阶段内的有界子步骤；未创建第二个 Session/Mission/task，未绕过 Authorization/Arbiter/Verifier/CompletionGate。

修改 `scripts/carla_cap08c01_session_parking.py`：

- `_context_payload` 在存在时写入 `binding_recovery`（`carla_cap08c01_session_parking.py:210`），使恢复状态进入既有 Session Context revision。

### 3.4 测试

新增 `tests/vln/test_binding_recovery.py`，14 个用例覆盖：

- 两个独立 `VACANT` 视角 → `VACANT`；
- 单视角不足；
- `OCCUPIED` + 冲突不做多数表决；
- 遮挡 / 不可见；
- 重复图像、陈旧帧；
- 身份未知、不同 bay；
- 临时标签变化；
- `BOUND / REFUSED / UNVERIFIED`；
- 候选身份不匹配；
- 提示词。

---

## 4. 原始 S2 失败复现

原始证据：`docs/evidence/vln-avp-cap-10a-01/S2_w5_aisle_mid/run_01/result.json`

| attempt | view | 结果 | bay03 占用判定 |
|---|---|---|---|
| 1 | v1 | ambiguous（A、B 都满足） | vacant |
| 2 | v_left | bound bay11 | occupied |
| 3 | v_left2 | bound bay11 | occupied |
| 4 | v_high | bound bay11 | occupied |

最终错误：

```text
RuntimeError: live target binding did not select bay03/park_slot
```

原始运行状态 `SAFE_STOP`，`parking_completed=false`，未产生运动。

本次新运行在真实 S2 中**逐字复现**了同样的 4 次普通绑定结果，然后进入有界恢复。

---

## 5. 本次真实 S2 运行

- 证据目录：`docs/evidence/vln-avp-cap-10b-01a/S2_recovery/run_01/`
- Session：`cap10b01a-S2-recovery-r1`（唯一 Session）
- 场景：`S2_w5_aisle_mid`（`w5`，目标 `bay03/park_slot`，静止障碍 `bay11`）
- 配置文件：`docs/evidence/vln-avp-cap-10b-01a/S2_recovery/scenario_config.json`

### 5.1 恢复观测

| 轮次 | 视角 | frame | 模型输出 | 判定 | 身份 |
|---|---|---|---|---|---|
| 5 | v1_volume | 14529479 | `A: 空闲 / Selected: A` | VACANT | CONFIRMED |
| 6 | overhead_volume | 14529504 | `A: 空闲 / Selected: A` | VACANT | CONFIRMED |

`recovery_assessment.json`：

```json
{
  "identity_status": "CONFIRMED",
  "occupancy": "VACANT",
  "sufficient": true,
  "independent_view_count": 2,
  "ignored": [],
  "reasons": []
}
```

绑定结果：`bay03 / park_slot`，`status=bound`，`executable=true`，`round_index=4`。

该阶段纯相机观测：恢复帧时间为 14:24:58 / 14:25:23，第一条 Kernel 授权运动事务时间为 14:26:11，发生在绑定之后。

### 5.2 完整泊车结果

| 项目 | 值 |
|---|---|
| FinalParkingVerifier | `FINAL_PARKING_VERIFIED`，30/30 |
| CompletionGate | `PARKING_COMPLETED` |
| 距中心 | 0.0604 m |
| 航向误差 | 2.1404° |
| 横向 / 纵向误差 | 0.0574 m / -0.0186 m |
| 边界净距 | 0.159 m |
| 障碍净距 | 0.964 m |
| 碰撞 | 0（task / verification 均为 0） |
| 末速度 | 0 |
| 运动段 / 总里程 | 10 段 / 27.938 m |
| 墙钟时间 | 382.13 s |
| Session close | `DESTROYED` |
| Context revision | 23（`TARGET_BINDING`=2，`COMPLETED`=23） |
| 残留 VLN actor | 0 |

模型调用 11 次：GOAL_UNDERSTANDING 1、TARGET_BINDING 4、BINDING_RECOVERY 2、APPROACH 2、TARGET_VERIFICATION 2；planner bridge 5 次。

Kernel 执行证据：`execution_trace.jsonl` 共 10 条唯一事务（request_id 去重），全部 `authorized=true`。

---

## 6. 与任务约束的逐项对照

| 约束 | 结论 | 依据 |
|---|---|---|
| 不创建第二个 Session/Mission/task | 满足 | 唯一 session `cap10b01a-S2-recovery-r1` |
| 不绕过 Authorization/Arbiter/Verifier/CompletionGate | 满足 | 10 条事务均授权；Verifier 30/30；Gate `PARKING_COMPLETED` |
| 不伪造模型输出 | 满足 | `model_calls.jsonl` 11 条含原始文本；观测 JSON 保留 prompt/model_text |
| 不无限重试 | 满足 | 恢复预算 3，本次 2 次即停止 |
| 恢复阶段不产生车辆运动 | 满足 | 相机-only；首次运动事务晚于绑定 |
| 不修改模型/服务配置 | 满足 | 未重启或修改 Taichu |
| 不选择性忽略相反证据 | **不满足** | 见 §7 |

---

## 7. 关键证据复核（裁决依据）

### 7.1 跨来源冲突未被融合

同一次 S2 运行中，普通绑定 3 个视角对 `bay03` 的模型判定是 `occupied`：

| attempt | view | bay03 判定 |
|---|---|---|
| 2 | v_left | occupied |
| 3 | v_left2 | occupied |
| 4 | v_high | occupied |

而恢复的 2 个 target-only 视角判定为 `vacant`。

当前 `_run_binding_recovery` 只把恢复观测传给 `assess_target_occupancy`，普通绑定的占用判定仅作为 `normal_binding_attempts` 元数据保存，**没有进入融合**。因此 `recovery_assessment.json` 的 `ignored=[]`、`reasons=[]`，系统实际上没有意识到存在相反证据。

这不是“冲突后判定为 VACANT”，而是“相反证据未进入判定”。按任务约束，这属于选择性忽略相反证据。

### 7.2 决定性的两个视角视觉质量不足

- `recovery_00_v1_volume_volume_14529479.png`：目标立体线框左段与相邻 `bay11` 车辆尾部在图像上重叠；单凭该图无法排除车辆进入目标体积。
- `recovery_01_overhead_volume_volume_14529504.png`：画面近乎全黑，仅有线框和少量地面纹理，缺少周边参照与清晰接地关系。

两图模型均输出 `空闲`。当前 `visibility=VISIBLE` 只由“8 个投影角点在画面内”推导，**没有视觉质量门控**，因此退化画面也会被当作有效证据。第二个视角不应被计为独立、可信的 VACANT 证据。

### 7.3 结果正确 ≠ 证据可信

S2 场景本身 `bay03` 确实是空的：车辆最终停入 `bay03`，footprint 在车位内，零碰撞。因此本次恢复结论在事实上正确。

但同一套逻辑在其他预检中已出现反向错误：对**已占用**的 `bay03`，target-only `overhead` 视角曾返回 `VACANT`；`v1` 返回 `OCCUPIED`。说明 target-only 视角的模型判定并不稳定，不能仅凭“2 个视角一致”就当作安全证据。

结论：本次运行证明了恢复链路可执行、可完成泊车；**没有**证明占用证据融合是安全的。

---

## 8. 测试结果

| 测试 | 结果 | 说明 |
|---|---|---|
| `tests/vln/test_binding_recovery.py` | **14 passed** | 本任务新增 |
| `tests/vln`（全量） | **1572 passed, 13 skipped, 2 failed** | 2 个失败为既有图片数量用例 |
| `tests/integration` | **67 passed, 181 skipped, 1 failed** | 失败用例与本次改动文件无关 |

已知失败（非本任务引入）：

1. `tests/vln/test_image_input.py::test_existing_repository_image_summary`
2. `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两者均断言仓库 `images/*.png` 数量为 4，实际为 12；本任务未修改 `images/` 或相关加载逻辑。

3. `tests/integration/test_vln_nav_09.py::test_a_bad_judgement_never_becomes_an_intent[...AHEAD...RIGHT...]`

期望 `AHEAD + RIGHT` 被 `VisualDecisionValidationError` 拒绝，实际未拒绝；本任务未修改 `src/vln/nav/` 既有校验逻辑，该失败与本任务的绑定恢复改动无直接关系。

本任务未重建 Agent-Kernel；本任务未修改 Kernel 源码。既有 CAP-09A 的 Kernel Memory 改动仍保留在工作区，未 commit。

---

## 9. 已证明 / 未证明

### 已证明

- Target Binding 失败后，存在一个有界、相机-only、单 Session 的恢复路径。
- 真实 ZDTaichu5.0-9B 在 target-only 立体体积视角上能输出可解析的单车位判定。
- 真实 S2 中恢复绑定了 `bay03/park_slot`，并完成 30/30 验证与 `PARKING_COMPLETED`。
- 恢复状态进入既有 Session Context，未创建第二 Session。
- 车辆运动全部由 Kernel 授权；恢复阶段无运动；零碰撞；清理完整。

### 未证明

- 多来源占用证据的一致融合：普通绑定与 target-only 观测冲突时，系统没有保守地转为 `UNKNOWN/REFUSED`。
- target-only 视角的视觉质量：退化画面仍被计为 `VISIBLE` 有效证据。
- 对已占用车位的稳定拒绝：预检中出现过 target-only `overhead` 对占用车位返回 `VACANT`。
- 因此，“恢复绑定在证据上是安全的”**未得到验证**。

---

## 10. 建议的下一步（需单独授权真实运行）

1. **跨来源证据融合**：把普通绑定的目标车位占用判定（带地图身份、frame、bbox 可见性）转换为 `TargetOccupancyEvidence`，与恢复观测一起进入同一评估；任一新鲜 `OCCUPIED` 应导致 `REFUSED/UNKNOWN`，不得被后续 VACANT 覆盖。
2. **视觉质量门控**：在 `run_target_occupancy_observation` 中增加目标区域图像质量检查（亮度/对比度/有效像素比例/线框内纹理），退化画面标为 `NOT_VISIBLE`，不计入独立视角。
3. **冲突显式化**：`ignored/reasons` 必须记录被排除的相反证据及其原因；报告与 Context 中同时保留冲突。
4. 完成上述修改后，再申请一次**新的真实 S2 运行授权**；预期结果可能是安全拒绝（`UNKNOWN/SAFE_STOP`），这符合任务允许的“安全拒绝”结果。

在完成 1–3 之前，不应把本次 `PARKING_COMPLETED` 表述为 Target Binding Recovery 能力已验证。

---

## 11. 证据索引

| 路径 | 内容 |
|---|---|
| `docs/evidence/vln-avp-cap-10a-01/S2_w5_aisle_mid/run_01/` | 原始 S2 失败证据 |
| `docs/evidence/vln-avp-cap-10b-01a/S2_recovery/scenario_config.json` | S2 场景配置 |
| `.../run_01/result.json` | 本次完整运行结果 |
| `.../run_01/run_summary.json` | 执行摘要（`status=PASS` 仅指执行链路） |
| `.../run_01/target_binding/binding_attempts.json` | 普通 4 次 + 恢复 2 次全部尝试 |
| `.../run_01/target_binding/recovery_assessment.json` | target-only 占用评估 |
| `.../run_01/target_binding/recovery_summary.json` | 恢复摘要 |
| `.../run_01/target_binding/recovery_00_v1_volume_volume_14529479.png` | 恢复视角 1（含相邻车辆重叠） |
| `.../run_01/target_binding/recovery_01_overhead_volume_volume_14529504.png` | 恢复视角 2（近乎全黑） |
| `.../run_01/model_calls.jsonl` | 11 次真实模型调用 |
| `.../run_01/execution_trace.jsonl` | 10 条唯一 Kernel 授权事务 |
| `.../run_01/verifier.json` | FinalParkingVerifier 30/30 |
| `.../run_01/completion_gate.json` | `PARKING_COMPLETED` |
| `.../run_01/session_context.json` | 唯一 Session 的最终 Context（含 `binding_recovery=RECOVERED`） |
| `.../run_01/final_state.json` | 最终车辆状态 |
| `.../run_01/session.json` | Session 生命周期（`DESTROYED`） |

---

## 12. 最终裁决

**PARTIAL。**

- 恢复链路已实现并在真实 S2 中执行成功：`bay03` 被绑定，完整泊车完成，30/30，零碰撞，单 Session，Kernel 授权。
- 但绑定决策没有纳入普通绑定中 3 次 `bay03=占用` 的相反证据，且一个决定性视角视觉退化，违反任务“不得选择性忽略相反证据”的约束。
- 因此本次结果只能证明“恢复可执行、泊车可完成”，不能证明“基于可信证据的 Target Binding Recovery 能力已经成立”。
