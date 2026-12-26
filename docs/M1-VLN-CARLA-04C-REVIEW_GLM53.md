# M1-VLN-CARLA-04C 独立评审报告（GLM-5.3）

- 日期：2026-10-26
- 评审对象：`M1-VLN-CARLA-04C`（多决策点连续导航与真实路线恢复）
- 实施报告：`docs/M1-VLN-CARLA-04C-RESULT.md`；HEAD `2d88614`（与报告一致，无 commit/push）
- 评审方式：只读静态核验 + 已保存实验材料独立核验 + 安全离线测试复跑。未启动/停止任何服务，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED**

04C 的核心成功主张全部经独立核验成立：多决策场景图为真实 CARLA waypoint 采样图（含第二真实决策点 J2 的双 goal-可达分支）；两次**相互独立**的真实多决策连续导航（各 4 轮真实模型 + 4 次真实 Kernel 执行 + 4 张新帧，64.506 m，`goal_reached` 0.531 m）全链一致；STM 跨轮逐字注入；三类负例 fail-closed 有完整原始证据。**路线恢复维持 PARTIAL**：策略已实现并接入运行器（默认关闭），但没有任何一次真实成功恢复——报告如实、反复披露，未将安全拒绝、同帧重决策触发或图层面替代路线冒充为恢复成功，按本任务裁决标准不构成阻塞。

## 2. 验收矩阵

| 项目 | 报告结论 | 独立核实结果 | 证据/文件 | 评审意见 |
|---|---|---|---|---|
| 多决策场景图 | PASS | **PASS** | `town10_multipoint.py`：5 条新边全部为 1 m 采样折线（本评审重算：规划路径 fork→b_mid→b_goal→j2→c_goal 采样总长 **69.849 m** 与报告精确一致；北向环 j2→n1→loop_n→j2 采样 **277.1 m**；j2→c_goal **16.24 m**）；`directed=True`；`astar('a_mid','c_goal')=None`（A 支对 c_goal 不可达）；`astar('c_goal','fork')=no_path`（单测断言） | 真实采样、方向与距离自洽；环仅图+单测层面验证（报告已声明） |
| 两次真实连续导航 | PASS | **PASS** | run3 帧号 165846/166153/166255/166425，run4 为 168499/168806/168908/169078，响应 ID 各异——**非重复计数**；两运行均 4 轮、总位移 64.506 m（本评审逐段求和一致）、最终 0.531 m/-0.641°/速度 0、road 255 lane -1 s=14.470、34/34 检查 | 两次独立真实运行 |
| 每轮真实模型与 Kernel 闭环 | PASS | **PASS** | 每轮 HTTP 200 + 独立响应 ID；`image_sha256_matches_frame=true`；`execution_route`==当轮仲裁路线；Kernel `completed`+桥事务（4 条/次）；`moved_m` 与前后位姿 hypot 复算一致（26.7126/3.9821/17.5842/16.2272）；轮 2-4 起点==上轮后置**逐位**；road/lane/s 遥测推进 801→18→19→255 | 无预设回放迹象：每轮路线选择来自当帧观察+当轮模型输出+重新仲裁 |
| J2 双合法可达分支 | PASS | **PASS** | run3/run4 第 4 轮运行时仲裁候选 `[('c_goal','STRAIGHT',reachable=True,matches=True),('n1','LEFT',reachable=True,matches=False)]`——两条边均 goal-可达；模型 AHEAD/STRAIGHT 选中 `j2→c_goal` 真实执行 16.227 m | fork 处 A 支 `reachable=False` 同样在运行时候选中呈现（第 1 轮），报告未把 fork 描述为双可达决策点，表述准确 |
| 路线恢复策略实现与接线 | 已实现 | **已实现并接线（默认关闭）** | `route_recovery.py:66` `evaluate_recovery_trigger` 条件与报告一致（enabled/未执行/`safety_precheck`/仍匹配节点/≥2 goal-可达候选/预算未尽/未到 goal）；运行器段失败分支以**真实运行状态**调用（`carla_vln_navigate.py:1878` 附近：`execution.executed`、真实 `stop_reason`、真实 `matched_node_id`、由真实 candidates 计数）；恢复轮要求新观察、保持节点约束、仍走完整验证/仲裁/`execution_route`/Kernel 链；`--recover-after-safety-stop` 默认关闭（两次 A 运行与负例 `meta.route_recovery.enabled=false`） | 策略为纯值对象；触发路径无真实运行演练（仅单测），与 B=PARTIAL 一致 |
| 真实成功路线恢复 | PARTIAL | **PARTIAL（0 次成功恢复）** | J2 冲突负例：重决策真实触发（同帧单次请求）但输出 LEFT/STRAIGHT 自相矛盾 → 冻结验证器 `VisualDecisionValidationError` 拒绝，0 运动/0 事务；阻挡预检（`preflight/blocker_safety.log`）显示两分支同时被挡（共享路口入口）；277 m 环未作为恢复执行路径验证 | 报告 §5.4/§10 准确陈述，未夸大 |
| STM 跨轮注入 | PASS | **PASS** | run3 轮 2-4 `context_before`（1601/2079/2083 B）**逐字**出现在实际 prompt（子串核验）；prompt 含上一轮真实 `moved_m` 与后置道路/坐标；轮 1 无历史块；`task_target` red→blue 切换、旧目标 stale；`software-succeeded` 未被当作物理到达，`goal_reached` 来自 `evaluate_goal`+真实停止速度 | 04B STM 未被本任务修改（mtime 13:51=04B 时刻） |
| 负例 fail-closed | PASS | **PASS** | J2 冲突：`executed=false`、终位==起点、事务 0 字节、`decision_rejected`、距 c_goal 16.237 m；身份负例：raw `red car/无法确定/否` → `TargetNotVisibleError`，0 运动 0 事务；不可达：`negative-unreachable-precheck.txt` 记录 j2→a_goal 前置 A* 拒绝，且诚实标注"setup/planner guard，非车辆级负例，未启动 CARLA 任务" | 三类负例分级准确；恢复逻辑不会把拒绝转为执行（策略仅在 `safety_precheck` 非执行时允许新观察，负例为 decision 层拒绝，不满足恢复条件） |
| `execution_route` 一致性 | PASS | **PASS** | 两运行全部执行轮 `exec_route==仲裁 route_node_ids`、`route_points`==图采样；检查 `execution_route_matches_effective_arbitration` 为 True | 04A-02 机制原样 |
| 专项测试与全量回归 | PASS（有已知失败） | **PASS** | 亲跑专项（multipoint+recovery+fork+redecision+arbitration+selection+stm+visual_loop_inputs）= **122 passed**（与报告一致）；全量亲跑 **977 passed/3 skipped/2 failed**（一致，较 04B 的 967 净增 10 个新测试）；两个失败本评审再次复现，为既有 `images/` 数量断言（12 张 vs 期望 4），相关测试与图片未被本任务触碰 | 新测试实质：J2 双合法分支、fork 红支唯一可达、采样折线、恢复五类触发/拒绝、恢复路线不同且可达 |
| 04B fork-B 回归 | PASS | **PASS** | `carla-04c-regression-goalB-fork/`：PASS/goal_reached，2 轮、30.632 m、0.571 m、34/34 检查——与 04A-02/04B 历史值完全一致 | 默认场景未被改写 |
| 仓库及 Host 边界 | 未提交/未推送 | **一致** | HEAD `2d88614` 未变；本任务文件以 mtime（10-26 15:18–15:35）清晰可辨；`stm.py`/`test_stm.py` 为 04B 修改（13:51）未被本任务触碰；`runtime_host/`、`Agent-Kernel/` 无本任务改动迹象（报告声明一致，未逐项独立验证） | 边界清晰 |

## 3. 发现的问题

**BLOCKER：None。**

**NON-BLOCKING：**

1. 报告散文中的三处数值/方向近似不准：北向环"约 272 m"实际采样 **277.1 m**；`j2→c_goal` "短边 15.0 m"实际采样 **16.24 m**（该轮真实执行位移 16.227 m 与采样一致，故执行数据正确、仅表格近似错）；§5.2 "yaw -90.159°（面向北）"按 y 向上地图约定实为朝南（候选边相对分类 c_goal=RIGHT/n1=STRAIGHT 与 -90° 朝向 + `invert_turn_direction=True` 完全自洽，仅文字标签反了）。三处均为文字层面，图与执行数据本身正确，不影响任何结论。
2. 恢复触发路径没有任何真实运行演练（A 运行与负例均未启用、无 `safety_precheck` 失败轮），仅有单元测试覆盖——这是 B=PARTIAL 的组成部分，已如实披露。

**OBSERVATION：**

1. 样本量小（A 最终代码 2 次、J2/身份/不可达负例各 1 次）；场景限于 Town10HD_Opt J719/J2、当前光照天气、单执行器仿真。
2. `carla-04c-verification.json`（`ok=true, problems=[]`，覆盖 5 个运行）为已保存证据的自洽性复核；运行真实性由本评审独立核验的响应 ID、图像哈希绑定、运动学、轮间位姿衔接与桥事务支撑。
3. J2 冲突负例中重决策 Evidence 亦出现引用路线事实的形态，被一致性验证先行拒绝——与 04B 观察一致。

## 4. 对 `PARTIAL` 的准确性判断

- **路线恢复实现是否存在并接入实际运行器？** 是。`evaluate_recovery_trigger` 以真实运行状态被调用；恢复轮强制新观察并完整重走验证/仲裁/`execution_route`/Kernel 链；默认关闭，不改变既有行为。
- **当前证据是否证明过一次真实成功恢复？** **否。** 0 次：J2 冲突重决策被冻结验证器拒绝（0 运动）；预检阻挡同时挡住两分支；277 m 环仅有图/单测层面合法性。报告从未把触发、eligible、图层面替代路线或安全拒绝计为恢复成功。
- **执行报告对 B 的 `PARTIAL` 判定是否准确？** **准确。** 结论、限制（§10.1-10.3）与统计（9.1/9.2：恢复 0 次）与原始证据一致。

## 5. 最小化结论

1. **04C 的多决策点连续导航可以验收**：两次独立真实运行、四轮真实观察/模型/仲裁/Kernel/状态闭环、J2 真实双可达分支决策、STM 跨轮注入、`execution_route` 一致性与负例 fail-closed 全部经独立核验成立。
2. **路线恢复只能记为 PARTIAL**：策略与接线已实现且默认关闭、安全语义正确，但无一次真实成功恢复；不得由本裁决推定该能力已通过。
3. **不存在必须阻止验收的具体问题**：无 BLOCKER；发现的仅为报告文字层面的三处近似/标签不准与已如实披露的样本/场景限制。
