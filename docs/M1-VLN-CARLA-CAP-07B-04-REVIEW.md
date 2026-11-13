# M1-VLN-CARLA-CAP-07B-04-REVIEW — Bounded Entry Execution 独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-VLN-CARLA-CAP-07B-04-RESULT.md`（自报 **PASS — ENTRY_COMPLETED**）与 `docs/evidence/vln-carla-cap-07b-04/`（+ 四次失败尝试）
- 评审方式：只读 + 独立数值复算 + 离线测试复跑。未修改任何文件、未运行车辆、未重启服务。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心问题——"是否通过 Agent-Kernel 在 CARLA 中真实、受约束地从 Alignment 完成状态驶入 bay03 并可靠产生 ENTRY_COMPLETED"——由原始证据与独立复算肯定回答：四段运动全部经路线预检与 Kernel 单次许可授权执行，最终全车四角入位（独立复算）、0 碰撞，`ENTRY_COMPLETED` 由与控制器分离的验证器基于真实终态产生，且未产生 `PARKING_COMPLETED`。备注为非阻塞的工程裕度与证据格式边界（见 §13）。

## 2. 评审范围与方法

只读检查 `src/vln/parking/entry.py`（测量/验证器/授权）、`src/vln/carla/entry_{scene,route,control,terminal}.py`、`scripts/carla_cap07b04_entry.py`；证据 `result.json`、`entry_state_{initial,final}.json`、`entry_authorization.json`、`entry_route.json`、`entry_rounds.json`、`entry_verification.json`、`geometry_audit.json`、`kernel_bridge_transactions.jsonl`、`entry_stage_history.json`、`terminal_correction_policy.json`、四尝试目录；三个新测试文件 + 全量。**独立复算**：终态 footprint 四角/边界 clearance/距离/航向、三条轨迹（660+804 条 Kernel 逐步记录）的入位状态与障碍 clearance、起点门禁。未扩展至历史任务重验收。

## 3. 真实 CARLA 运行事实

- **起点来自真实状态**：`alignment_pose_gate = {distance 0.0018 m, heading 0.0008°, speed 0, ok}`——恢复位姿 `(-3.9963,-17.1861,-89.5378°)` 对 CAP-07B-03 `ALIGNMENT_COMPLETED` 制品期望位姿 `(-3.9959,-17.1843,-89.5386°)`（completion_id `91415924…`、alignment_authorization_id `9e68ad02…` 均与 07B-03 证据一致）。
- **四段真实 Kernel 执行**（jsonl）：`s01/s02/t03/t04` 全部 `authorized=true, handler started/finished, completed/executed`，逐步控制记录 327/333/368/436 条——真实 VehicleControl 轨迹存在。
- 位移：主路线 3.9175+3.8381 m（沿路线进度 4.175/8.061 m）、终端校正 2.4017+2.3772 m，总计 12.82 m / 预算 15 m；每段 `stop_reason=segment_end/distance_limit/slot_x_reached`，均非障碍或碰撞停止。
- 碰撞 0、`collision_events=[]`；清理 `leftover_vln_actors=0, destroy_errors=[]`、settings 恢复；`model.calls=0`（确定性执行，报告披露）。

## 4. Entry 起点与轨迹几何

- 路线 `bay03-entry-67b9f8aad34f`（hash 记录并绑定授权）：0.55 m connector → 3.56 m 验证弧 → 终端直线至 `(-9.5,-21.3)` 西向——全部来自既有测量常量；分段 4.2/3.8855 m；转向可行性 40.121°/45°。
- 轨迹连续：四段 pre/post 状态链衔接（-17.1861 → 弧中 → (-9.475,-21.5435,-169.26°) → 终端反向 (-7.1133,-21.1062,-175.53°) → 终态 (-9.4864,-21.2488,-176.55°)）；从 Kernel 记录重建的 660+804 个位姿无位置/航向跳变（相邻 tick 厘米级变化）。

## 5. Footprint 独立核验（本评审自算，不用其代码）

- **终态**：以 `(-9.4864,-21.2488,-176.5466°)` 旋转半 2.503×0.94 矩形，本复算四角 `(-11.9282,-22.3379)/(-12.0415,-20.4613)/(-7.0446,-20.1597)/(-6.9313,-22.0363)` 与记录**逐位一致**；**四角全部在 bay03 内**（非仅参考点）；最小边界 clearance **0.0521**（记录 0.052）；距 slot 0.0530；航向误差 3.4534°。
- **过程轨迹**（从 Kernel 逐步记录独立重建）：主路线 660 记录中最小 footprint-bay 距离 **0.0013**（记录 0.0）——**入位弧段车身扫过涂画 bay 边界线**，与报告披露一致（3.56 m 弧入位的几何必然；bay 口涂线不是墙）；该越界由 3.0 m 扫掠 corridor（0 违规）与障碍守卫约束。终端反向段 804 记录中 239 条非完全入位（受界终端定位的反向退出），同样披露。
- **障碍 clearance 独立复算**（29 个静态障碍点）：终态 **0.7511**（记录 0.751）、主轨迹最小 **0.4748**（声明 0.475）、终端轨迹最小 **0.7254**（声明 0.725）——全部吻合。
- 证据性质：**离散采样证明**（每仿真 tick 一条记录，1464 条覆盖 12.8 m/73.4 s 低速轨迹），非连续轨迹证明。

## 6. Entry 授权和权限隔离

- 授权为独立制品：绑定 alignment completion id + alignment authorization id + binding 五字段 + 路线 id/hash + 预算 + 容差；`permits_entry=true` 而 `permits_alignment/parking_arc/parking_completed` 均 false、`executes_motion=false`——阶段决策与运动授权分离，每段运动另有 Kernel 单次许可（jsonl 四条对应）。
- 单次消费（`consumed_at` 记录）、TTL 600 s、可撤销；`verify_entry` 每轮重新检查 `authorization.is_active`（task/bay/slot/approach/route_hash 匹配 + 未过期 + 已消费）。
- `PARKING_COMPLETED` 不可由本阶段产生：`result.parking_completed=false`，无 parking verdict。
- **披露的证据格式缺口确认**：授权 `evidence.terminal_correction_policy=null`——终端校正策略未嵌入授权制品（记录于 result/rounds/独立策略文件，预算覆盖终端两段；runner 已改为未来授权会嵌入）。非运动或验证缺口。

## 7. Agent-Kernel 执行链

四段逐一对应：每段 route plan → 预检（`ok=true, blocked=false`，含真实射线细节）→ Kernel 授权（authorized/completed/executed + 单次许可）→ bridge 执行（逐步记录）→ 真实 post-state → 制动停止（`stopped=true`）→ 独立验证器复测。无授权旁路：1464 条控制记录全部来自四条授权事务内部；无"运动但无授权记录"段。

## 8. 受约束执行与 SAFE_STOP

预算（8 段/4.2 m 段/15 m 总/40 s 段/240 s 总/0.35 m/s）使用 4 段/12.82 m/73.4 s。SAFE_STOP 真实触发制动：四次尝试目录证明（attempt1 corridor SAFE_STOP 于 3.25 m、attempt3/4 SAFE_STOP，全部静止收尾、0 碰撞）。失败安全路径（授权过期/身份不符/route hash 不符/预检阻断/碰撞/预算）在代码与 45 项测试中覆盖；无失败后扩预算或无授权重试迹象（尝试间差异为 corridor 2.0→3.0 m 与相位语义修复，验收阈值未动）。

## 9. 独立 Entry Verifier

`verify_entry`（`entry.py:920+`）与控制器分离，只消费真实测量。六反例逐一核验：①仅参考点入位→`footprint_inside_bay`（全角判定）不满足；②航向超限→`terminal_heading`；③部分越界/clearance 不足→`footprint_inside_bay`/`boundary_clearance`；④碰撞→`no_collision`→SAFE_STOP（先于终态检查，控制器自报无法覆盖）；⑤未停→`stopped_ok`→SAFE_STOP、不稳定→仅 VALID；⑥路线不符→`route_ok`（hash+id+completion/authorization id）→REJECTED。门控顺序：安全失败→SAFE_STOP；非终态→PENDING；终态几何不满足→PENDING；停稳+稳定+全部满足→**COMPLETED**。R3 中间态诚实报告 `SAFE_STOP/route_deviation`（反向刻意偏离前进路线），适用检查为终端包络/障碍/改进——`improvement ok=true` 且披露于 stage history。

## 10. 最终运行结果

`entry_completed=true`、`decision=ENTRY_COMPLETED`、`parking_completed=false`；终态全指标（§5）均在预声明容差内；5 个稳定样本漂移 0；`ENTRY_COMPLETED` 与 `PARKING_COMPLETED` 严格区分，报告未提前宣称泊车完成。

## 11. 测试与 Git 状态

- 新增 Entry 测试独立复跑 **45 passed**（route_control 13 + verification 24 + terminal 8，覆盖六反例/预算/拒绝/终端两相位）。
- 全量（完整 `tests/`）独立复跑 **3 failed, 1415 passed, 165 skipped**——与报告逐字一致；三项失败为既有（两个 `images/` 数量断言 + CAP-02C 解耦后过时的 nav_09 断言），本任务未触碰相关文件。
- Kernel 集成 57/1 未独立复跑（需启动 Host；失败为已知的 Host 摘要 vs bridge 逐步 records 契约预期差异，与 07B-03 相同披露）。
- Git：HEAD `2d88614` 未变、main、无 commit/push；新文件 untracked；`autonomous.py` 修改为 07B-03 阶段的增量读取器（本任务未再改）；历史未提交工作保留。无 Agent-Kernel 源码修改。

## 12. 阻塞问题

**未发现。**

## 13. 非阻塞备注

1. **P2**：终态边界 clearance **0.052 m** 仅高于 0.05 阈值 2.1 mm——按既定判据通过但工程裕度极小（报告已如实标注 marginal；阈值未在运行后修改）。
2. **P2**：入位过程车身扫过 bay 涂线边界（过程最小 ≈0.001 m）与终端反向段部分退出 bay——均已披露，属入位几何必然且受 corridor/障碍守卫约束；安全结论限定为"障碍 clearance ≥0.475 m、无碰撞"，而非"全程位于 bay 内"。
3. **P2**：轨迹安全为离散采样证明（tick 级 1464 条，低速），非连续轨迹证明。
4. **P2**：授权制品未嵌入终端校正策略（`evidence.terminal_correction_policy=null`）——披露的证据格式缺口，策略与预算记录于其他制品。
5. **P2**：Kernel 集成 1 项失败未独立复跑（环境门控）。
6. **P3**：主轨迹审计 663 位姿 vs Kernel 记录 660+边界样本的计数口径、R1 报告表"4.175 m 进度"vs 执行位移 3.9175 m（沿路线进度与轮速位移两个口径）——均有字段支撑，措辞需读者留意。

## 14. 最终结论

**CAP-07B-04 真正完成了 bay03 的受约束 Entry**：从与 CAP-07B-03 完成制品逐位匹配的真实起点出发（门禁 0.0018 m/0.0008°），四段全部经预检与 Agent-Kernel 单次许可的真实运动沿测量路线驶入 bay03；终态由独立验证器基于真实位姿判定——**全车四角入位**（本评审独立复算逐位一致）、距 slot 0.053 m、航向 3.4534°、边界 clearance 0.052 m（贴阈值通过）、障碍 clearance 0.751 m、静止稳定、零碰撞；`ENTRY_COMPLETED` 与 `PARKING_COMPLETED` 严格区分，无越权移动、无授权旁路、无阈值放宽（四次失败尝试如实保留且均安全停止）。备注项不推翻核心主张——**CAP-07B-04 可验收通过（ACCEPTED_WITH_NOTES）**。
