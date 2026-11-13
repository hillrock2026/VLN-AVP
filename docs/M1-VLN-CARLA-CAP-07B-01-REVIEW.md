# M1-VLN-CARLA-CAP-07B-01-REVIEW — 目标绑定接入真实连续导航接近验证独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-VLN-CARLA-CAP-07B-01-RESULT.md`（自报 **PASS — target approach only**）、`docs/evidence/cap07b-01-w4-4096/`（成功运行）与 `cap07b-01/`、`cap07b-01-w6/`（两次失败尝试）
- 评审方式：只读 + 离线测试复跑。未修改任何文件、未运行车辆、未重启服务。

---

## 1. 最终裁决

**ACCEPTED**

A-J 全部核心验收项均有直接原始证据支持，报告数据与证据逐项一致，失败尝试如实披露且均为正确的 fail-closed 行为，未发现任何阻塞项。备注项均为任务明确不要求的能力边界（见 §6）。

---

## 2. 核心验收表

| 项 | 结论 | 直接证据 | 说明 |
|---|---|---|---|
| A. CAP-07A 绑定制品接入 | **PASS** | 成功运行 `meta.target_binding = {status: bound, bay_id: bay03, slot_node_id: park_slot}`（来源 `docs/evidence/cap07a/A/binding.json`）；`--target-id` 必须等于 bound bay（`carla_vln_navigate.py:5644-5648` parser.error）；非 bound 拒绝门禁原样保留（CAP-07A 评审中已干跑复现 D 案 `invalidated` 被拒，本任务代码未改该路径） | 制品是唯一目标来源；无其他参数/坐标/模型输出替换目标 |
| B. 目标身份稳定 | **PASS** | 三轮 `rounds[*].target_identity` 完全一致：`task_id=cap07b-01, target_id=bay03, bay_id=bay03, slot_node_id=park_slot, approach_node_id=park_entry, binding_status=bound`；`meta.task_id/target_id` 同值 | 无静默换目标；目标节点坐标来自停车图（`route_selection.path=[w4,w5,w6,w7,w8,park_entry]`），非模型坐标 |
| C. 安全接近节点映射 | **PASS** | `target_approach.py:43-57`：`APPROACH_NODE_BY_SLOT={park_slot→park_entry, bay11_slot→bay11_turn}`，取自停车图既有常量；测试 `test_approach_nodes_are_real_graph_predecessors` 断言合法前驱；成功运行 `parking_verdict=None`（arc/verdict 跳过，`approach_only` 守卫 L4317/5083/5093） | 无新建 waypoint；终点在车位外——终态 `y=-17.177` 在 bay03 多边形（y∈[-19.89,-22.39]）北侧，未入位 |
| D. 真实视觉模型参与 | **PASS** | 三轮独立帧 10754191/10754284/10754392；独立 `server_response_id`（3 个不同）；token 1963/1458、2623/908、2587/719；每轮 `image_sha256_matches_frame=true`；三张 PNG 实际存在（1.7-2.0 MB） | 逐字输出的 Evidence 文本逐轮不同（"wall"→"concrete pillar"），是对不同真实帧的真实描述 |
| E. 严格决策验证 | **PASS** | 每轮 parse→verify→arbitration 链完整；三轮仲裁相对角各不相同（-17.169°/-20.479°/-19.151°，真实分类）；两次失败尝试证明 fail-closed：空输出→`VisualDecisionParseError: model response is blank`；`Visible: 否`→`TargetNotVisibleError`，均无仲裁/执行 | 解析器/验证器/仲裁器未改动 |
| F. Kernel 实际执行 | **PASS** | jsonl 三条：`carla-02-r01-r02-r03-req-…` 全部 `authorized=true, handler started/finished, status=completed, reason=executed`；目标 w6/w8/park_entry、选中边 w4→w5 / w6→w7 / w8→park_entry、路线与轮次记录逐条匹配；位移 2.858/4.118/3.686 m 与 post-state 一致 | checks `kernel_host_executed_every_moving_segment`/`kernel_bridge_authorized_every_execution`/`kernel_motion_matches_post_state` 均 true |
| G. 连续运行状态闭环 | **PASS** | R2/R3 `frame_changed=true`、`pre_state_matches_previous_post_state=true`；post→pre 位姿链 (-5.597,-9.639)→(-4.168,-13.501)→(-3.894,-17.177) 逐轮衔接 | — |
| H. 独立接近判定 | **PASS** | `target_approach_verdict.ok=true, reasons=[]`；判定输入为真实 `GoalEvaluation`（终态位姿）+ 绑定身份 + 碰撞计数 + Kernel 状态（`evaluate_target_approach` 源码逐项核验：goal node 必须是 approach node、目标身份一致、碰撞为 0、Kernel completed）；本评审用 park_entry 图坐标复算距离 **0.573 m** 与记录一致；航向误差 5.180°、speed 0、stopped | 不可能仅凭模型声称成功：`ok` 只由真实位姿派生的 goal 评估等硬条件决定 |
| I. 安全与清理 | **PASS** | `collision_events=[]`；`cleanup={destroy_errors:[], leftover_vln_actors:0}`；checks `settings_restored=true`、`cleanup_no_leftovers=true`（48 项检查中非 true 的 12 项全部为 None 不适用，无 false 项） | — |
| J. 范围边界 | **PASS** | 未执行泊车（parking_verdict=None、无 parking arc）、终态在车位外、报告明示 "approach result, not production safety certification"、未宣称泊车成功 | — |

---

## 3. 关键代码核查

- `target_approach.py`：映射表直接引用停车图常量（`UNDERGROUND_CARPARK_PARKING_ENTRY_NODE`/`BAY11_TURN_NODE_ID`），未发明节点；`ApproachVerdict` 的 `ok`/`reasons` 互斥约束（通过则零原因、拒绝则必有原因）；`evaluate_target_approach` 拒绝非 bound 绑定、approach 节点与 slot 映射不符、目标身份漂移（`target_id_changed_without_evidence`）、goal 失败、碰撞、Kernel 未完成——六类拒绝路径与测试一一对应。
- runner：`--target-approach-only` 要求 bound 制品（L2705）、goal 解析到 approach 节点且与显式 `--goal-node` 冲突即拒（L5650-5668）、`--target-id` 缺省取 bound bay 且不等即拒（L5644-5648）、approach 失败 → `TaskStatus.TARGET_APPROACH_NOT_CONFIRMED`（非 PASS，L4399-4425）。AgentIntent 目标坐标来自仲裁选中图节点（既有管线，CAP-02B 起多次评审确认）。
- **无预设动作序列**：三轮 RIGHT 来自模型逐字输出；仲裁相对角各不相同且由真实航向计算；`route_arbitration.py` 本任务未改动；w6 处 `bypass_r1` 因不可达被仲裁排除（单走廊结构的真实属性，见 §6 备注 1）。

## 4. 真实运行证据核查（交叉核对结果）

三轮的帧号/模型逐字输出/token/server_id/仲裁边/执行目标/位移/post-state、jsonl 三条事务、终态 (-3.894,-17.177,-86.352°,0 m/s)、0.573 m/5.180° 接近判定、身份字段、48 项 checks——全部与本评审独立提取一致，报告表格无一处不符。终态复算距离与记录逐位吻合。

## 5. 失败尝试与生成预算调整

- **尝试 1（w4, 1800）**：HTTP 200、completion 1800、`assistant_content` 长度 0、reasoning 6197 字符——原始响应证据支持"预算被推理耗尽"；parser 拒绝空输出；0 Kernel 事务；终态为 w4 出生点。如实披露。
- **尝试 2（w6, 1800）**：setup 失败日志 `setup_failure_missing_start_previous.log` 存在（该次无模型请求无车辆）；重跑模型逐字输出 `Visible: 否 / Identified as: 无法确定`，verifier 抛 `TargetNotVisibleError`（intent_rejected），无仲裁/执行/事务。正确的 fail-closed，非缺陷。
- **4096 为唯一变更**：三次运行的 `meta.model_request` 逐字段对比——`max_new_tokens` 1800/1800/**4096**，`temperature=0.0`、`enable_thinking=true`、`stop=None`、`timeout_s=240` 完全相同；成功运行 prompt tokens 1963 与尝试 1 相同（同一 prompt，仅预算不同）。无未披露的 prompt/权重/温度/服务端/执行逻辑调整；成功来自模型能输出完整答案（parser/verifier/门禁未放宽——失败样本在同一管线下的拒绝行为即为对照）。

## 6. 非阻塞备注

1. **单走廊路线**：三个决策点均只有一条可达 `park_entry` 的边，三轮全 RIGHT——本次证明了真实模型参与连续导航与执行，**未证明多有效分支间的自主路线选择能力**（报告 §4 已如实声明；按任务规则不构成阻塞）。
2. 未执行泊车（bay03 入位属后续任务）；未触发恢复、目标失效、障碍注入——均为本任务验收范围之外的未触发项。
3. STM 中的绑定记录为任务级标识（`task_id`、`task_targets:["B1"]`），完整绑定身份（bay/slot/approach）的逐轮证据在 `meta` 与 `rounds[*].target_identity`——报告"STM records the bound binding"的表述略宽于实际字段，不影响身份稳定性结论。
4. 两次失败尝试消耗了真实模型调用（如实披露并保留证据）。
5. 全量测试两项失败为既有 `images/` 数量断言（4 vs 12），与本任务无代码/数据交集——本评审未发现反证。
6. 非生产安全认证。

## 7. 最终结论

1. **CAP-07B-01 达到验收目标**：CAP-07A bound 制品是唯一目标来源（身份五字段全程恒定），三轮真实 CARLA 图像 + 真实 Taichu 决策经既有严格解析/验证/独立仲裁，三段移动全部经 Kernel 授权完成且状态闭环衔接，车辆停在 `park_entry` 安全接近区（0.573 m / 5.180° / 0 碰撞），独立接近判定通过，未入位、未宣称泊车。
2. **可以正式关闭 CAP-07B-01。**
3. **不存在必须在本任务内修复的阻塞问题。** 未发现身份静默替换、预设动作序列、判定不基于真实状态、任何移动段绕过 Kernel、或报告与证据不一致的情况。
