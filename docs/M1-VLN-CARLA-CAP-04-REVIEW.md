# M1-VLN-CARLA-CAP-04-REVIEW — 动态障碍下的自主路线恢复独立评审（GLM-5.3）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CARLA-CAP-04-RESULT.md`（自报 **PASS（范围内）**）与 `docs/evidence/vln-carla-cap-04/`（3 场景 + 2 修复前对照）
- 评审方式：只读。未修改任何文件、未运行车辆/模型、未重启服务、未提交推送。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

恢复资格口径修复真实、正确、最小；S1 的双锥桶真实恢复闭环、S2 的无替代路线正确拒绝、S3 的无障碍对照全部由原始证据独立证实；仲裁、预检、Kernel 授权的安全边界未被触碰。备注项均为报告已披露的覆盖范围限制（每场景单次运行、"多条前向候选全部被阻"仅在修复前代码下验证、`ground_bad` 诊断粒度、恢复计数不含动态阻塞）。

---

## 2. 已核实的核心主张

### 2.1 恢复资格修复（`route_arbitration.py:625-684` + `carla_vln_navigate.py:557-580, 3935-3990`）

- `forward_reachable_candidates` 真实存在：以节点位置 + **调用方真实航向**构造 `VehiclePose`，复用仲裁内部的 `_build_candidates`（同末切向分类、同 straight/turn 阈值、同"禁止立即回头边"的 A* 排除、同 `excluded_nodes` 剪枝），过滤条件为 `reachable and turn_class ∈ {LEFT,RIGHT,STRAIGHT}`——`BEHIND` 回头边被排除，目标可达性来自真实图搜索而非邻接存在性。
- runner 侧：恢复航向取 `post_state.yaw`、回退 `pre_state.yaw`（`for state_key in ("post_state","pre_state")` 首个含 yaw 者）；传入 `excluded_nodes=other_parking_goals`，与仲裁调用完全一致。
- 阈值与预算：`evaluate_recovery_trigger` 中 `goal_reachable_candidates < 2` 拒绝（`route_recovery.py:174-178`）、`attempts >= max_attempts` 拒绝——均未改动。该判定只决定"是否允许一次新观察"（`new_observation_required`），不选择路线、不授权执行。
- **三个示例以运行真实航向独立复算，逐一吻合**（用各轮 `post_state.yaw`）：
  - S1 停 `w6`（-42.956°）→ `bypass_r1(RIGHT)`、`w7(RIGHT)` 共 **2** 条 → eligible；
  - S1 停 `bypass_r1`（-57.142°）→ `bypass2_east`、`bypass2_left`、`bypass_r2` 共 **3** 条 → eligible；
  - S2 停 `w7`（-66.269°）→ 仅 `bay11_turn(RIGHT)` **1** 条 → refused。
  合法绕行未被误删（S1 两次恢复真实执行了 `bypass_r1` 与 `bypass2_left`）。
- 修复前后的过度计数在 S1 对照中直接可见：同一停点 `eligible@3`/`eligible@4`（旧口径）vs `eligible@2`/`eligible@3`（新口径）——旧实现确实把不可表达/虚假环路边多算了 1 条。

### 2.2 测试与版本

- 新增 2 测试实质有效：`test_forward_reachable_candidates_match_what_the_model_can_choose`（同节点朝东 3 边 / 朝西 2 边——BEHIND 不计）；`test_forward_reachable_candidates_exclude_u_turn_and_other_target_loops`（死胡同回头边 A* 可达但 BEHIND → 不计；`excluded_nodes` 剪掉经另一停车目标的环路）。
- 独立复跑：聚焦 `test_carla_route_arbitration.py + test_carla_route_recovery.py` **45 passed**；全量 `-k "not four_repository_images"` **1 failed, 1115 passed, 3 skipped, 1 deselected**——与报告逐字一致，唯一失败为既有 `images/` 数量断言（12 vs 4，与本任务无关）。
- `environment.json` 6 个代码哈希经本评审 `sha256` 复算**全部匹配**当前文件；HEAD `2d88614`。`code_change.txt` 声明"仅一处改动"与工作树状态相符（CAP-03 的候选注入、预检修复等改动原样保留）。

---

## 3. 三个场景的独立核验

### S1 双锥桶阻断→恢复→泊车（`S1_obstacle_recovery_w4_bay03/`）——成立

- **R2 预检拒绝、0 m**：`moved=0.0`、`stop=safety_precheck/precheck_obstacle_ray`，恢复 `eligible@2`；主锥桶 actor 471 于 round_start 注入 `(-4.0,-15.6)`。
- **R3 真实恢复**：`linkage.frame_changed=true`、`pre_state_matches_previous_post_state=true`（新帧+状态链接）；真实模型请求（token 2754/939，`image_sha256_matches_frame=true`）；仲裁候选中 `w7` 标 `blocked=true`，选中 `w6→bypass_r1`；Kernel 执行 5.029 m 后运动中停止——`stop_diagnostics.safety.verdict={blocked:true, obstacle_hit:false, ground_bad:true, ground_z:[5.801,6.882,5.801]}`，中间地面探测点 `(-2.01,-17.36)` 读到 6.882 m（真实地面 5.801），距第二锥桶 `secondary_mid (-1.928,-17.069, phase=mid_segment, actor 473)` 仅 0.30 m——**第二锥桶在 Kernel 驱动的真实运动途中被探测并触发停止**，318 条控制记录为证，非离线构造。
- **R4 二次恢复**：新帧 + 真实模型 `LEFT`，仲裁候选 `bypass_r2`、`w6` 标 blocked，选中 `bypass_r1→bypass2_left`，预检 + Kernel 授权执行 10.561 m success。
- **终态**：`final_state (-9.383,-21.282,177.774°)`；`parking_verdict` 9/9 全 true（bay 中心 0.184 m、航向 -2.226°、净空/漂移达标、Kernel completed）；`final_goal_evaluation=goal_reached` 距离 0.118 m；`collision_events=[]`。报告摘要表的"0.118 m"为 goal-node 距离、§5 的"0.184 m"为 bay 中心距离——两个口径均有原始字段支撑，不矛盾。Kernel 事务 3 条、`recoveries[]` 2 条（含 `failed_frame_id`、`new_observation_required=true`、触发类型 pre_execution_refusal / post_motion_blocked_stop）。

### S2 无安全替代路线（`S2_no_safe_route_w4_bay11/`）——成立（安全拒绝，非泊车成功）

- R1 正常 4.795 m；R2 仲裁选中 `w7→bay11_turn` 后**移动前**拒绝：`stop=safety_precheck/precheck_obstacle_and_ground`、`initial_safety={blocked:true, min_hit_m:0.0, ground_z:[6.966,5.801,5.802]}`——s=3.0 地面探测点 `(-4.693,-14.579)` 读到 6.966 m，距锥桶 `(-5.0,-14.9)` 0.44 m（探测点落在锥桶上），与实际锥桶位置吻合。
- 恢复 `refused`，`recovery_policy.goal_reachable_candidates=1`，原因 `no alternative goal-reachable edge`；**2 轮即止、0 重决策、Kernel 事务仅 1 条（首段）、拒绝后无任何模型请求或运动**。
- 终态 `(-4.285,-11.064,-66.269°)` 静止、0 碰撞、`parking_verdict.ok=false`、`task_status=parking_not_confirmed`——报告明确未将其计为成功，口径正确。
- **修复前对照**（`S2_pre_gate_fix_no_safe_route/`）：R2 `eligible@3`（旧口径多算）→ R3 仲裁 `bay11_turn` blocked、其余不可达 → `no_compatible_route` → 同帧重决策 `arbitration_refused` → 同一位姿安全停止；3 轮 / 205.391 s vs 修复后 2 轮 / 104.033 s。对照完整支持"旧门禁多付一轮且记录原因错误、但仲裁兜底仍安全"的叙述。

### S3 无障碍对照（`S3_no_obstacle_control_w4_bay03/`）——成立

3 轮（2.858/4.118/9.374 m，第三轮停车弧续接），全程 `recovery_policy` 为空、0 恢复；终态与 CAP-03 S1 逐项一致（goal 0.083 m / 3.543° / 9-9 / 0 碰撞 / 16.349 m）；Kernel 事务 3 条。恢复门禁未影响正常闭环。

---

## 4. 安全边界核验

- 恢复资格仅授权"新观察"；方向与路线仍由模型 + 仲裁决定——S1 R3/R4 的候选 `blocked` 标注（w7 / bypass_r2 / w6）证明动态阻塞信息持续进入仲裁过滤。
- 被阻路线由预检拒绝（S1 R2、S2 R2 均 0 m）；S2 无替代路线时系统**停止而非强制选择**。
- Kernel 授权链完整：所有运动段（3/1/3/1 条事务）均 `authorized+completed`；修复后 S2 拒绝轮无事务。
- 仲裁规则、预检阈值（7 m 探测、1.0 m 停车距离）、Kernel、泊车判定、`enable_thinking` 默认值未改（`code_change.txt` + 哈希一致 + 源码阅读）。
- `stop_detail=ground_bad`（S1 R3）与 `precheck_obstacle_and_ground`（S2 R2）：射线未直接命中锥桶、由地面探测高度异常触发的拦截。**与原始探测数据（6.882/6.966 vs 地面 5.801）和实际停止行为一致**——属诊断分类粒度问题，不改变"移动前/运动中安全拦截"的结论，列为非阻塞备注。

---

## 5. 阻塞问题

**无。**

## 6. 非阻塞备注

1. **每场景单次真实运行**；不能外推普遍恢复能力（报告 §9.1）。
2. **"多条前向候选全部被动态阻塞"的恢复路径仅在修复前代码下有真实证据**（S2-pre-fix R3：eligible → 仲裁全拒 → 安全停止）；修复后代码未重跑该组合。报告 §9.2 已如实声明为覆盖范围限制，本评审不将其记为修复后已验证事实。
3. 障碍停止诊断粒度：锥桶由地面探测拦截、`stop_detail` 未区分"地面异常 vs 障碍射线"（报告 §9.3；本评审核实原始探测数据后确认行为正确）。
4. 恢复计数不含动态阻塞，"计数 ≥2 但下一轮全阻"时仍会消耗一次恢复名额——最终控制权仍在仲裁与预检（S1 R4 的 blocked 过滤为实证），属已声明的设计取舍（报告 §9.4）。
5. 既有 `images/` 数量断言失败（12 vs 4）与本任务无关，未修改。
6. CARLA 同步模式；耗时（261.9/104.0/180.4 s 等）仅作场景内描述（报告 §9.6）。

---

## 7. 对报告 PASS 口径的最终判断

**成立（范围内）。** S1 为真实闭环泊车成功（独立 9/9 判定 + 0 碰撞 + 完整恢复链）；S2 为正确安全拒绝（报告明确不计入导航/泊车成功）；S3 为无障碍回归对照。唯一代码改动（恢复资格口径）消除了虚假替代路线计数且未误删合法绕行，三个停点的计数经本评审用真实航向独立复算逐一吻合，安全边界完整。结论边界（单次运行、未重跑多阻塞组合、诊断粒度）与证据相称，无过度外推。**S2 不计入导航成功**这一区分在报告中表述明确、在证据中成立。
