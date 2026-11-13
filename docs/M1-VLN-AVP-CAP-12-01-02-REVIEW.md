# M1-VLN-AVP-CAP-12-01-02-REVIEW
# Entry Feasibility-Aware Approach Planning — 独立技术评审

- 评审对象：`docs/M1-VLN-AVP-CAP-12-01-02-RESULT.md` 及其声称的实现与证据
- 评审性质：**只读独立评审**。未修改任何文件；未启动/终止 CARLA、Taichu、Kernel 服务；未重跑泊车任务；未创建提交；未改动 `Agent-Kernel/` 与 `pyproject.toml`
- 评审方法：实际读取全部新增/修改源码；独立复算 56.908° 几何（含采样敏感性数值实验）；以生产输入本地复现 evaluator 全部 15 候选并与真实运行证据逐项比对；解析 4 组真实运行证据的 result/trace/执行桥输出；实际重跑专项与全量测试
- 评审日期：2026-11-06（UTC）

---

## 1. Final Verdict

**PARTIAL**

理由（对应 §9 Q1–Q9 的详细论证见后文）：

1. **已交付且正确的部分**：56.908° 根因识别准确（Q1=是）；evaluator 完整复用生产 Entry 几何/转向约束/碰撞校验（Q2=是）；候选生成、硬约束、排序实现正确且全部绑定生产代码（Q4=是）；post-approach 门控用真实 CARLA final_state 正确将不可行姿态转换为安全停止（Q6=是）；专项 15/15 与全量 1868/13/2 精确复现。
2. **未交付的核心部分**：pre-approach planning **不影响 Approach 的实际执行目标**（Q5=否，代码与执行桥输出双重定论）——选中的 Entry-feasible 端点只生成计划文件与验收标准，车辆仍由原导航目标（park_entry + 到达半径）决定停靠。当前实现是 **feasibility-aware candidate selection + post-approach safety gate**，不是 **feasibility-aware approach execution**。
3. **真实车辆泊车能力未改善**（Q7=否）：两次 w7 真实运行均 SAFE_STOP（错过可行锥 0.118 m / -0.072 m），无新实现下的 End-to-End 完成；w6/w4 被上游绑定门控阻断，可行分支在真实 CARLA 中未执行。
4. 报告对以上局限全部如实披露（§7.1 "The planner selects and gates; it does not re-drive"），无夸大；实现本身无 P0/P1 缺陷（Q8）。

与 CAP-11B-01-REAL-01 的裁决逻辑一致：组件正确、门控有效，但 CAP 标题所指的核心能力（面向 Entry 可行性的 Approach 规划真正作用于执行）未实现/未验证 → PARTIAL。

---

## 2. Scope and Repository Integrity

| 声明 | 核实结果 |
|---|---|
| Branch `cap-07b-06-final-parking` | ✅ `git rev-parse --abbrev-ref HEAD` 确认 |
| HEAD `74036d0c1fdb...` | ✅ `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| 未 commit/push/reset/clean/stash | ✅ 评审期间仓库只读；工作树状态与本会话系列开始时一致 |
| `Agent-Kernel/`、`pyproject.toml` 未被本任务修改 | ✅ 二者的 `M` 状态在本系列评审开始前（CAP-11A 时代）即存在，属用户预存改动，非本任务所为 |
| `carla_cap08c02_live_parking.py` 有任务前未提交改动 | ✅ 该文件自 CAP-11A-04 起持续携带未提交改动；本任务在其上叠加约 100 行集成（:2278–2414 区域），归属清晰 |
| 变更范围 | ✅ `entry_scene.py` +31/-9（build/validate 拆分）；新增 `approach_feasibility.py` 692 行、`test_approach_feasibility.py` 373 行、`configs/cap12_w7_yaw90_scenario.json`、证据目录 4 组运行 |

评审范围严格限于 CAP-12-01-02：几何计算、evaluator、集成门控、专项测试、本任务真实运行与 diff。

---

## 3. 56.908° Root Cause Verification

**结论：根因识别准确；数值精确复现；该值是真实几何约束的保守量化，不是离散化伪影。**

### 3.1 独立复算（Python，非转抄）

以报告三点 P1(-3.8818,-17.1807)、P2(-4.0,-17.74)、P3(-4.003388,-17.895285) 独立计算：

| 量 | 报告值 | 独立复算 |
|---|---|---|
| Incoming bearing P1→P2 | -101.933° | -101.933° ✅ |
| Outgoing bearing P2→P3 | -91.250° | -91.250° ✅ |
| Turn | 10.683° | 10.683° ✅ |
| 三点外接圆半径 | 1.955 m | 1.95497 m ✅ |
| required_steer = atan(3.0/1.955) | 56.908° | 56.908° ✅ |

`turn_metrics`（parking_geometry.py:175-230）逐内部顶点计算 bearing 差（`_wrap` 正确处理角度回绕）+ `_circumradius`（标准外接圆公式，共线退化为 inf→需求 0，直线段不产生伪需求）；`route_geometry_audit`（entry_route.py:168-181）以 `kinematically_feasible` 将其转为硬拒绝理由；`validate_entry_route` 抛 `EntryGeometryError`。单位一致（全程度/米，比较前统一 rad）。Wheelbase 3.0 与 45° 上限与 `route_control.WHEELBASE/MAX_STEER_EFF` 值一致。

### 3.2 离散采样敏感性判定（关键问题）

将 junction 两侧采样臂等比缩短（模拟加密采样）后三点外接圆半径与需求角变化：

| 臂长缩放 | 外接圆半径 | 需求转向角 |
|---|---|---|
| 1.00（实际） | 1.955 m | 56.91° |
| 0.50 | 0.978 m | 71.95° |
| 0.25 | 0.489 m | 80.75° |
| 0.10 | 0.196 m | 86.27° |

**加密采样使需求角单调恶化并趋于 90°**（真实折角半径→0）。因此 56.908° 是 0.57 m/0.155 m 采样臂对真实航向不连续点的**保守低估**，绝非采样伪影——`turn_metrics` docstring "conservative, resolution-dependent" 的表述方向正确。不存在"加密采样后伪峰消失"的可能。

### 3.3 根因的几何解释（两点同源）

- 弧在 park_entry 的**真实切线**为 -90.000°（弦 bearing -91.250° + 半步长 1.25°；弦长 0.15533 与 3.56 m 半径 2.5° 步长精确吻合）。
- **历史 S4 位姿**：直线连接段 bearing -101.933°，与切线失配 **11.93°** → 折角 → 56.908°。
- **参考端点**（staging 线上，x=-4.0）：连接段 bearing 恰为 -90.000°，失配 **0.000°**，无折角；限制顶点变为弧内部（圆上三点外接圆=圆半径 3.56 m）→ atan(3/3.56) = **40.121°**。

两个关键数字（56.908 与 40.121）由同一几何模型同时完整解释。根因=横向偏移位姿的直线连接段与固定入泊弧切向失配，属当前路由构造模型的真实约束，量化正确并用作硬约束。

补充发现（P3-1）：S4 位姿 yaw（-89.09°）与连接段 bearing（-101.93°）存在 12.84° 起点失配，但 `turn_metrics` 只审计内部顶点，起点航向失配不可见——本例中 junction 折角主导无影响，属审计盲区。

---

## 4. Entry Feasibility Evaluator

### 4.1 Candidate generation（§5.1）

`generate_approach_endpoints`：standoffs = 参考值 ± `AlignmentTolerances.longitudinal_m` → {0.47, 0.55, 0.63}；laterals = ±{0.15, 0.075, 0}；heading = staging 参考 -π/2。共 15 个，无重复（测试断言 15 唯一 ID）。

- 坐标系核实：`forward=(0,-1)`（南），`left=(1,0)`（东，`AlignmentTarget.left` 由参考航向 +90° 旋转导出）；参考 = park_entry - 0.55·forward = (-4.0,-17.19) ✅。lateral 正=东，与 `AlignmentTarget` 坐标契约（"facing south, left is east"）一致。
- 候选基于**真实 staging 参考**（`bay03_alignment_target` 从停车图 park_entry 与验证弧导出），非虚构几何。
- 候选落在 Alignment 验收包络内（即车辆可能合法交接的区域），评估全部 15 个，无人为剔除——证据中 standoff 0.47 的 5 个候选被**生产规划器本身**拒绝（FORWARD_TO_STAGING no usable displacement），西/东不对称（东侧更宽容）是几何结果非代码偏好。
- 覆盖意义：可行集 4/15（本地复现与证据一致）证明包络内确有 Entry-feasible 选项，候选集规模足够。

### 4.2 Hard constraints（§5.2）

`_alignment_pose_reasons`（approach_feasibility.py:396-420）实际执行：有限位姿、staging 区域（`inside_allowed_region`）、参考点不在湾内、边界间隙 ≥0.10 m、障碍间隙 ≥0.20 m（有障碍点时）、距 entry ≤1.5 m（`APPROACH_AREA_RADIUS_M` 镜像 GoalSpec 容差）、不得位于 park_entry 南侧（standoff<0）。预测位姿以 `predicted_` 前缀二次执行同一组硬约束。Entry 侧经 `build_bay03_entry_route` → `route_geometry_audit` 全量硬门（转向/障碍/走廊/终端足迹/画线边界）。所有约束来自生产阈值，无新发明阈值。footprint 用 `PARKING_FOOTPRINT`（5.006×1.88 Charger，与 AlignmentTarget 契约一致）。

### 4.3 Alignment prediction（§5.3，重点）

1. **与 `plan_alignment_round` 语义一致性**：evaluator 的 `_within_tolerances`（lateral≤0.15 ∧ heading≤2.0 ∧ longitudinal≤0.08）与生产规划器 ALREADY_ALIGNED 判据（alignment_route.py:430-439）**逐字一致**——不会出现 evaluator 判 ALIGNED 而生产运行却动了的分叉。
2. **相位顺序/预算**：仅调用 round_index=1；生产逻辑为 heading>0.6°+北空间→REVERSE_ALIGN，否则 longitudinal>0.03 或 heading>0.6°→FORWARD_TO_STAGING，纯横向超差→REFUSED_NO_PHASE（测试 9 覆盖）。预算 `AlignmentBudget(max_rounds=4)` 与生产 `--max-rounds 4` 一致。
3. **容差-锥失配问题（任务指定核查点）**：数值证实 Entry-feasible 横向区间（s=0.55，heading -90°，0.01 m 步进扫描）为 **[-0.05, +0.07] m（宽 0.12 m，不对称）**，而 AlignmentTolerances.lateral_m=0.15。**evaluator 正确处理该失配**：ALREADY_ALIGNED 分支预测 Entry 起点=实际位姿（不假设可行），随后真实 Entry 审计拒绝——S4（lateral 0.118 > 0.07）与 S6（-0.072 < -0.05）两次真实运行正是如此被正确拒绝。**不存在把 ALREADY_ALIGNED 误当 Entry-feasible 的缺陷**。未发现其他同类失配。
4. **乐观性评估（P2-2）**：CORRECTIVE_PHASE 分支预测"最终=staging 参考"假设闭环收敛且后续轮次成功——round-1 若为 REVERSE_ALIGN 其终点本身不是参考（需 FORWARD_TO_STAGING 回线），且未建模 CARLA 跟踪误差。支持证据：S1/S3 真实收敛残差 0.004/0.012 m（历史证据位姿吻合，见 §6.4）；缓解：Entry 执行时以**真实** post-alignment 位姿重建路由并复验，预测永不直接授权运动。属有界、已披露的乐观。

### 4.4 Entry route reuse（§5.4）

`build_bay03_entry_route` 与 `bay03_entry_route` 共享同一构造体（entry_scene.py:48-136），后者仅追加 `validate_entry_route`；路由哈希等价测试（test 13）同时断言 audit 全等。evaluator 调用 `build_bay03_entry_route(actual_pose=预测位姿, obstacle_points=target.obstacle_points, EntryTolerances(), EntryBudget())`——与生产 Entry 同几何同阈值；预评估与实际 Entry 的差异仅在障碍点来源（静态 probe vs 执行时实测，见 P3-3）与位姿（预测 vs 真实，由 Entry 终裁弥补）。

### 4.5 Candidate ranking（§5.5）

`_rank_key`（:609-627）八层字典序方向全部正确：steer margin 降序、obstacle clearance 降序、alignment 修正升序、heading 修正升序、terminal 边界间隙降序、路由长度升序、approach 距离升序、endpoint_id 字典序稳定并列破除。None→±inf 哨兵仅防御不可达分支（feasible 候选必有 audit）。metrics 先 round(3-4 位) 再排序，精度内并列由 endpoint_id 决定——确定性、可复现（本地复现 15/15 与证据一致即证）。无权重系统（符合任务"不引入不必要权重"要求）。不存在排序选出不可达候选的问题——排序仅作用于已过全部硬约束者，而"能否到达"属执行问题（§5）。

---

## 5. Approach Integration（三种能力的明确区分）

代码位置 `carla_cap08c02_live_parking.py:2278-2414`。按任务要求区分三种能力：

| 能力 | 是否实现 | 证据 |
|---|---|---|
| **Feasibility-aware candidate selection** | ✅ 实现 | :2282 `plan_approach_endpoint`（运动前）；15 候选→4 可行→选中 s0.550_l+0.000（40.121°，margin 4.879°）；`approach_endpoint_plan.json` + 顶层 `approach_endpoint_plan` 字段 |
| **Feasibility-aware Approach execution** | ❌ **未实现** | `approach_plan` **未传入** `_run_approach`（:2309-2320 参数表无它）；argv 仍为 `--target-approach-only --target-id bay03 --targets B1`；执行桥输出：`parking.move` 目标 `{x:-4.0, y:-17.74}`、`target_node_id: park_entry`、路线 `w7→w8→park_entry`、`stop_detail:"arrival"` 距目标 0.571 m |
| **Post-Approach safety gate** | ✅ 实现 | :2335-2373 用 `approach_run["result"]["final_state"]`（真实 CARLA 测量值，非计划值、无过期 Context）→ `evaluate_approach_endpoint` → 不可行→ `approach_run.ok=False` → :2387 `_set_stage("APPROACH", safe_stop)` → :2393 raise → Alignment/Entry（:2394 之后）**不可达** |

门控位置核实：
- **Pre-approach**：`_set_stage(APPROACH, running)` 之后、`_run_approach`（含 planner.plan/parking.move）之前；无可行候选时不调用 `_run_approach` → 零运动授权（该分支本次真实运行未触发，由单元测试 10 + 代码路径覆盖）。
- **Post-approach**：真实证据中 `parking.move` 恰 1 次（Approach 段），门控拒绝后无任何后续运动授权；alignment/entry/refinement/final 目录全空。
- 异常处理：endpoint 评估包 try/except（KeyError/TypeError/ValueError→failure 路径）；其余异常由既有阶段级安全停止机制（CAP-11A-04-F1/R2 已审计）兜底。
- SAFE_STOP 与 Session：stage_revisions 尾条 `APPROACH safe_stop` → 既有 close_reason 分类 → 证据 `close_reason=SAFETY_STOP, close_succeeded=true`，清理零残留。

**对任务核心提问的回答**：Pre-approach planning **没有**真正影响 Approach 的执行目标——它产生计划文件与验收标准，车辆到达后检查偏差。以任务给定的三分法，当前实现=第 1 种（候选选择）+ 第 3 种（事后门控），**不含**第 2 种（可行性感知执行）。称之为 "Entry Feasibility-Aware Approach Planning" 只在"规划/选择"意义上成立；使车辆真正到达可行端点的闭环不存在。报告 §7.1 已如实承认这一点。

---

## 6. Real CARLA Evidence

### 6.1 w7/S4 baseline vs 新实现

| 项 | 核实 |
|---|---|
| Baseline S4：Entry rejected 56.908、FAIL | ✅ `vln-avp-cap-10a-01/S4_w7_short_aisle/run_01` 内两处 `entry route rejected: required_steer_exceeds_limit:56.908`；approach 停靠 (-3.882,-17.181,-89.089°) |
| 新运行确实使用新 evaluator | ✅ plan/check JSON 存在且 15 候选与本地复现逐项一致；顶层错误串含 "approach endpoint is not Entry-feasible" |
| 未执行 Alignment/Entry | ✅ alignment/entry/refinement/final 目录空；trace `parking.move`=1（仅 Approach）；planner.plan 1 次（Approach 导航） |
| SAFE_STOP 位置正确 | ✅ stage_revisions：TARGET_BINDING running → APPROACH running → **APPROACH safe_stop**；status=SAFE_STOP；close_reason=SAFETY_STOP、close_succeeded=true |
| 拒绝原因完整 | ✅ check JSON：ALREADY_ALIGNED、lat 0.118/head 0.911、56.887°（margin -11.887°）、路由 8.1029 m、理由 `entry:required_steer_exceeds_limit:56.887` |
| 无碰撞/残留 | ✅ 执行 verdict 无 obstacle_hit/blocked；`cleanup.destroy_errors=[], leftover_vln_actors=0`（未见独立碰撞计数字段，P3-5） |
| 新旧可比性 | ✅ 同场景/同 spawn；新停靠 (-3.882,-17.181,-89.089°) 与历史停靠**三位小数全同**；moved_m=5.488162716246668 |
| Pre-plan 选择 | ✅ 选中 staging_s0.550_l+0.000（-4.0,-17.19,-90°），预测 40.121°/margin 4.879° |

**差异归因分析**：规划终点 (-4.0,-17.19) 与实际停靠 (-3.882,-17.181) 差 0.118 m 横向——执行桥输出直接给出机制：导航目标为 park_entry，`stop_detail:"arrival"` 于距目标 0.571 m 处停止，停止投影 `cross_track_m: 0.097`（跟踪横向误差）。误差来自**既有路线跟踪与到达语义**，不是端点定义（选中端点未参与执行）。当前实现把历史 "Alignment 0 m → Entry 拒绝 56.908" 的 ENTRY 段失败**提前**为 APPROACH 边界 SAFE_STOP（且 Session 正常关闭，基线则 driver 中止无 close 工件）——失败更早、可追溯、会话卫生，但**泊车结果类别未变**（均未完成）。

### 6.2 第二个 w7 朝向场景（S6/yaw-90°）

✅ 全部声明核实：`configs/cap12_w7_yaw90_scenario.json` 同 w7 spawn (-4.2,-11.7) yaw -90°；binding RECOVERED；moved_m=5.498490065463427；停靠 (-4.072,-17.198,-88.489°)；ALREADY_ALIGNED（head 1.511°<2°）；Entry demand 52.698°（margin -7.698°）；SAFE_STOP 于 APPROACH；无 Alignment/Entry。

判断：两次停靠分别落在可行锥**两侧**（东 +0.118 / 西 -0.072），定量证实既有导航的横向散布（~±0.1 m）大于锥半宽（西 0.05/东 0.07）——在不把端点接入执行的前提下，w7 类场景几乎必然 SAFE_STOP。这**不是**新算法有效的证据，而是其执行缺口的量化证据（报告 §6.2 的表述与之一致）。

### 6.3 w6/w4 上游阻断（不计入本任务成败）

- ✅ S1_w6：binding FAILED，recovery `IDENTITY_UNKNOWN`、accepted 0/8（assessment_summary 核实：identity UNKNOWN/occupancy UNKNOWN/decision IDENTITY_UNKNOWN/raw 8）；kernel 仅 session 能力（无 planner.plan、无 parking.move）→ 零运动。
- ✅ S3_w4：`OCCUPIED_CONFIRMED`（identity CONFIRMED/occupancy OCCUPIED/sufficient true）→ 零运动。
- ✅ 先存性：`docs/evidence/vln-avp-cap-11a/run_01/result.json` 同为 SAFE_STOP "live target binding did not select bay03/park_slot"（改动前即存在）。
- 两组均与本任务 Approach 功能无关，不计成功/失败样本；不要求本任务修改 CAP-10B 门控。

### 6.4 历史 S1/S3 证据（三层次严格区分）

- **历史真实运行成功**：✅ 存在——`vln-avp-cap-10a-01/S1_w6_reference/run_01` 与 `S3_w4_aisle_far/run_01` 均 status=PASS、parking_completed=True、completion_level 含 CARLA_TASK_COMPLETED；approach 停靠 (-3.901,-17.196,-86.554°) / (-3.893,-17.176,-86.552°)，与测试参数化位姿（-3.9008,-17.1958,-86.5541° / -3.8932,-17.1759,-86.5524°）**逐位吻合**（横向 0.0992/0.1068 m、航向误差 3.446/3.448°，即报告的 0.099/0.107/3.45°）。
- **新 evaluator 单元测试接受历史位姿**：✅ 测试 3 断言 CORRECTIVE_PHASE + 预测参考位姿 + 40.121°（本地复现同）。
- **新实现真实 CARLA End-to-End 成功**：❌ **不存在**。三者不可互相替代——报告 §6.5 自己也如此声明，诚实。

---

## 7. Test Assessment

- 专项 `tests/vln/test_approach_feasibility.py`：实跑 **15 passed**（0.45 s）。
  - 质量：全程绑定生产几何（测量 staging target、验证弧、真实 Entry builder、真实 Alignment planner，无几何 mock）。56.908 精确断言（测试 2）；S1/S3 用真实历史位姿参数化并断言 CORRECTIVE_PHASE（测试 3）；碰撞经生产 audit footprint 检查（测试 7 弧上障碍 / 测试 8 近远障碍对照 0.2 m 护栏）；no-feasible 显式拒绝带逐候选理由（测试 10）；排序覆盖第 1/3 层级（测试 11：steer margin 并列后由 alignment 修正破除）；网格界与容差同源（测试 12）；route-hash + audit 全等（测试 13）；非法输入 5 类（测试 14）。
  - 局限（P3 级）：排序第 2/5/6/7 层级无直接测试；"不得位于 park_entry 南侧" 硬约束无直接测试；route-hash 等价仅测参考位姿一站点（S4 位姿路径经测试 2 的 evaluator 间接覆盖）。
- 全量 `tests/vln`：实跑 **1868 passed / 13 skipped / 2 failed**（15.7 s），与报告完全一致。2 个失败为 `test_image_input.py::test_existing_repository_image_summary` 与 `test_server_client.py::test_the_four_repository_images_are_all_loadable`（images/ 12 vs 4 张断言）——先前评审已确认其为预存问题（多余文件日期 2026-10-17，早于本任务），**与本任务无关**。不展开为清理任务。

---

## 8. Findings

**P0：None。**（无安全或核心功能严重错误；门控行为经真实运行验证正确）

**P1：None。**（实现对其声称的范围功能正确；下述 P2-1 为能力缺口而非代码缺陷）

### P2-1 Approach 规划未接入执行——选中端点不影响实际停靠目标
- 位置：`scripts/carla_cap08c02_live_parking.py:2309-2320`（`_run_approach` 调用未携带 `approach_plan`）、`carla_vln_navigate` 侧目标仍为 park_entry。
- 证据：执行桥输出 `parking.move` 目标 `{x:-4.0,y:-17.74}`、`target_node_id:"park_entry"`、路线 `w7→w8→park_entry`；两次真实停靠偏离选中端点 0.118 m/-0.072 m（锥外）→ SAFE_STOP。
- 影响：可行分支（选中→到达→Entry）在真实系统中不可达；w7 类场景近乎必然安全停止；"Entry Feasibility-Aware Approach Planning" 的执行半环缺失。
- 立即修复：非安全必需（门控保证安全）；但为兑现 CAP 目的的最小功能缺口（见 §10）。
- 备注：报告 §7.1 已自我披露，不构成隐瞒。

### P2-2 CORRECTIVE_PHASE 预测的系统性乐观
- 位置：`src/vln/carla/approach_feasibility.py:496-504`（预测=staging 参考）。
- 证据：round-1 REVERSE_ALIGN 终点并非参考（需后续轮次）；S1/S3 收敛残差 0.004/0.012 m 仅两样本；CARLA 跟踪误差未建模。
- 影响：可行候选的 Entry 预测可能偏乐观（参考位姿 40.121°，锥半宽对应横向敏感度 ~142°/m，残差 >0.034 m 即越限）。
- 缓解：Entry 执行时以真实 post-alignment 位姿重建并复验（Entry 终裁），预测不直接授权运动；报告 §7.3 已披露。
- 立即修复：不需要（安全链闭合）；后续若真实运行进入 Alignment 分支需对照预测残差。

### P3（非阻塞备注）
1. **P3-1 起点航向失配未审计**：`turn_metrics` 仅查内部顶点；S4 起点 yaw 与连接段 bearing 失配 12.844° 不可见（本例 junction 折角主导，无实际后果）。`parking_geometry.py:199`。
2. **P3-2 常量重复**：`route_geometry_audit` 硬编码 wheelbase=3.0/max_steer=45°（entry_route.py:174-176），未导入 `route_control` 常量；当前值一致，未来改动有漂移风险。
3. **P3-3 障碍点来源与静默降级**：evaluator 用静态 `geometry_probe.json`（29 点）而非实测障碍；`_load_obstacles`（live_parking:176-184）吞掉一切解析错误静默返回 `()`（空障碍→对齐障碍检查跳过、Entry 审计无障碍）。当前文件有效；Entry 执行时用自身输入复验，安全链不受影响，但预评估保真度依赖该文件。
4. **P3-4 可行区间表述**：实测 s=0.55 锥为横向 **[-0.05,+0.07] m**（不对称，西侧更窄）；报告 "x∈[-4.05,-3.93]" 方向正确但未指出不对称。
5. **P3-5 碰撞声明依据**："0 碰撞" 由执行 verdict 无 obstacle_hit/blocked + 零接触路径支撑，证据中无独立碰撞计数字段。

---

## 9. Verified vs Not Verified

**已证实**：
- 56.908° 根因与计算（精确复算 + 采样敏感性证明为真实折角的保守低估 + 40.121° 同源解释）
- evaluator 复用生产 Entry 几何/转向约束/碰撞校验（route-hash 等价 + 15/15 候选级与真实证据一致 + 本地复现全同）
- ALREADY_ALIGNED 判据与生产 Alignment 规划器逐字一致；纯横向超差正确拒绝
- 容差-锥失配（0.15 vs 0.12 m）被正确识别并拒绝（两次真实运行证明）
- 候选生成/硬约束/排序实现正确、确定性、无虚构阈值
- Pre-approach 门控位于任何运动授权之前（代码路径）；Post-approach 门控位于 Approach 运动后、Alignment/Entry 前，使用真实 final_state，拒绝后下游不可达
- SAFE_STOP/Session 关闭/清理正确（两次真实运行：SAFETY_STOP/DESTROYED/零残留/`parking.move`=1）
- w6/w4 上游阻断属实且先存（cap-11a 同败），零运动，与本任务无关
- 历史 S1/S3 真实完成存在且位姿与测试输入逐位吻合（三层次已区分）
- 测试声明精确复现（15/15；1868/13/2；2 失败预存无关）

**尚未证实**：
- 选中端点被真实执行到达（feasibility-aware execution）
- 新实现下的 End-to-End Parking Completed（任何场景）
- CORRECTIVE_PHASE 预测在新管线真实 Alignment 执行中的保真度（仅历史 S1/S3 类比）
- pre-approach no-feasible 分支的真实 CARLA 行为（仅代码路径+单元测试）

**因上游阻断无法验证**：
- w6/w4 场景下进入 Approach 的全部新功能（CAP-10B unified occupancy gate 拒绝绑定；非本任务责任，不要求顺带修复）

---

## 10. Recommended Next Action

仅限 CAP-12-01-02 范围的最小缺口（P2-1）：**把选中的 Entry-feasible 端点接入 Approach 执行目标**。两条报告已提出、评审认同的等价最小路径（择一即可形成闭环，不需第二控制器）：

1. **在 staging 线上增加经验证的 approach endpoint 节点**，使导航最后一段直接以选中位姿（如 s0.550_l+0.000，含到达半径收紧）为目标——推荐，语义最直，不动既有阶段容差；
2. 或将 **Alignment 的 ALREADY_ALIGNED 横向验收与 Entry 可行区间耦合**（锥内才判 aligned，否则触发矫正相位或在锥外时早停）。

配套验证（一次真实运行即可同时覆盖多个未证实项）：任选可行 w7 类 spawn 重跑——预期链路 选中端点→到达锥内→(ALREADY_ALIGNED 或矫正)→Entry 40.121° 通过→后续阶段；并对照 CORRECTIVE_PHASE 预测残差（P2-2 的实证）。若采用路径 1，建议在专项测试中补排序第 2/5/6/7 层级与"park_entry 南侧"约束的直接用例（P3 级）。

不展开 CAP-12-02 Recovery、CAP-12-03 多场景、CAP-10B 门控或其它项目任务。

---

## 11. 评审声明

- 全程只读；所有论断基于实际读取的源码、实际执行的复算/复现命令与实际解析的原始证据文件。
- 评审环境限制：未做像素级图像目视（本任务证据链为数值/结构化数据，不依赖图像判读）。
- 单执行器、有限场景 CARLA 实验结果不构成生产安全认证；SAFE_STOP 是安全终止而非泊车成功；历史成功实验不替代新实现的成功实验。
