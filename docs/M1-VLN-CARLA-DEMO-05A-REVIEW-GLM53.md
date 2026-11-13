# M1-VLN-CARLA-DEMO-05A-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-CARLA-DEMO-05A-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-05A-RESULT.md`，证据 `docs/evidence/carla-demo-05a/`）
- 评审方式：只读源码/证据核验 + 独立几何复算 + 全量离线测试复跑；未修改文件、未调用模型、未执行车辆实验
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）；既有未提交修改未被覆盖

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

A（不同起点 w6→bay 03）与 B（同起点 w4、显式 yaw 30°→bay 03）的多轮真实模型连续
导航与独立泊车判定均经原始证据与独立复算成立，支持**有限范围**的起点/初始航向
适应性主张；C 的 bay 11 目标参数化（配置、路线、目标隔离、仲裁、独立判定）在真实
运行中实际生效，但最终泊入未完成——三次真实尝试均安全拒绝/安全停止，报告如实记为
PARTIAL 且根因分析获证据支持。无安全边界绕过，无阈值放宽。C 未完成已按其影响
（非阻断遗留，同类问题在 DEMO-04 曾被切向弧修复）计入 notes。

## 2. 评审范围

实施报告、`carla-demo-05a/` 全部 8 个运行目录（A 最终/回归、B、A 两个失败子尝试、
C 三次尝试）的 result.json/Kernel 事务/观察帧、`underground_carpark_parking.py`、
`parking_verdict.py`、`waypoints.py`、`route_arbitration.py`、`route_redecision.py`、
`carla_vln_navigate.py` 相关段落、bay 11 专项测试；全量 `tests/vln` 复跑。

## 3. 核心结论表

| 项 | 证据 | 核验结果 | 裁决 |
|---|---|---|---|
| **A：w6 起点**（`A_start_w6`，run `…T140929Z`） | spawn (-5.099,-9.901) yaw -49.42（自然航向，源自 w5）；2 轮真实响应 id 互异（RIGHT/RIGHT）、2 笔 Kernel completed（3.703+9.450 m）；终态 (-9.488,-21.218,-176.458°) | **独立复算**：四角在 bay03 多边形内、净空 **0.079**、中心距 **0.079**、航向误差 **3.542**——与记录逐值一致；路线随起点真实变化（首轮 `w6→w7`，目标 w8），非标签改动 | **成立** |
| **A 回归**（`A_regression_final`，`…T143302Z`） | 不同帧/响应 id、相同终态与判定值 | 最终代码（含 bay11 节点移动、目标隔离）下 A 仍 PASS；确定性复现 | **成立** |
| **B：显式 yaw 30°**（`B_yaw30`，`…T141135Z`） | `spawn_pose.yaw=30.0`（自然 -17.526°，差 47.5°）；r1 从 30° 收敛（段末 yaw -64.715°）移动 4.861 m；2 轮真实 RIGHT、2 Kernel；终态 (-9.492,-21.219) | 独立复算净空 **0.078**/中心距 **0.079**/航向 **3.54** 一致；初始航向贯穿定位（w4 处 RIGHT 匹配 `w4→w5`）与执行，未被覆盖 | **成立** |
| **C：目标参数化真实生效** | 三次 run 的 `goal_node=bay11_slot`；C3 Kernel 事务 route=`[w7,bay11_turn,bay11_slot]`；三次判定 `target_bay_id=bay11`、`target_node_id=bay11_slot`、`target_identity=true` | 配置（`bay11_turn=(-4.9,-12.64)`、`bay11_slot=(-9.5,-16.14)`、R3.5 弧、bay11 多边形/中心）与源码一致；`slot_node_id` 参数默认 `PARKING_SLOT_NODE_ID`，bay03 调用兼容；执行/预检/判定按 `PARKING_GOAL_SPECS` 同一目标贯通 | **成立（参数化生效 ≠ 泊入成功）** |
| **目标隔离** | `other_parking_goals = PARKING_GOAL_NODES - {goal}`（runner :2536）传入阻塞审计(:3152)/仲裁(:3179)/重决策(:3244→route_redecision:597)；`astar(excluded_nodes=…)` 仅本次搜索生效（waypoints:291 注释明示不改共享图） | 隔离只排除**其他**停车目标，未绕过可达性/安全约束；离线测试覆盖隔离前后选边差异 | **成立** |
| **执行路线一致性** | 全部 Kernel 事务 route 与仲裁 selected/route_node_ids 一致（B r2=`[w7,w8,park_entry,park_slot]`、C3 r2=`[w7,bay11_turn,bay11_slot]`） | 无执行层偏离仲裁 | **成立** |
| **安全机制** | A-w5（LEFT→`no_compatible_route`）、A-fov100（`Visible=否`→intent 拒绝）零位移零 Kernel；C1 同类安全拒绝；C2 `pose_uncertain` 零位移；C3 `off_route` 安全停止；全部 `collision_events=[]`；判定对失败态全部 `ok=false` | 拒绝/停止均由真实检查产生；无硬编码方向、无绕过 | **成立** |
| **测试回归** | 全量 `tests/vln` | 本机复跑 **2 failed, 1074 passed, 3 skipped**（与报告一致）；2 个失败为既有 `images/` 12≠4 断言，与本任务无关；bay11 判定/场景/隔离专项测试在列且通过 | **成立** |

## 4. 证据核查（运行 → 支持的主张）

| 运行/文件 | 支持主张 |
|---|---|
| `A_start_w6`、`A_regression_final`（含 result.json、Kernel JSONL、帧 PNG） | 起点泛化（w4→w6）、最终代码 A 回归、bay03 判定 |
| `B_yaw30` | 显式初始航向 30° 真实使用与起始转向收敛 |
| `A_start_w5`、`A_start_w6_fov100_failed` | 真实模型侧别冲突/可见性失败的安全拒绝（保留） |
| `C_start_w4_bay11_safe_reject`、`C_bay11_yaw30_pose_uncertain`、`C_bay11_yaw30` | bay11 目标真实生效、三次安全拒绝/停止、C 未泊入 |
| `underground_carpark_parking.py:96-…`、`parking_verdict.py:70-78,147-205`、`waypoints.py:281-331`、`route_arbitration.py:355-…`、`route_redecision.py:419,597`、`carla_vln_navigate.py:2536,3152-3244` | bay11 配置、判定参数化与兼容、excluded_nodes 全链传递、短前缀预检（`_parking_precheck_plan` 的 `len<2` 回退与 `s_end=0`）、按目标 bay spec 判定 |

## 5. 关键发现（影响验收的缺陷/限制）

**无阻断性缺陷。** 限制：

1. **C 最终泊入未完成**（已如实记 PARTIAL）：第三次尝试在 bay11 入口前 1.515 m
   `off_route`。根因核实见 §6。报告未将其计为成功，判定 `ok=false` 理由为
   position/heading/footprint/no_unresolved_safety_stop——三者一致。
2. **bay11 多边形为结构推导**（相邻 2.5 m 行），未做 bay03 式独立视觉标定（报告
   §7.4 已披露）；在 C 真正泊入前其判定几何置信度低于 bay03。
3. **报告根因数字为近似**：报告称初始偏差约 50°、边方向约 -116°；本机按图计算
   `w7→bay11_turn` 弦向 **-126.7°**、与停车航向 -66.269° 差 **60.4°**。量级与结论
   （大角度初始偏差 + 低速走廊无法收敛）不变，同 DEMO-04 failed_4（66°/0.855 m
   off_route）同类。
4. 检查设计噪声延续（无障碍/不适用场景下 B/C 专属检查记 failed）。

## 6. C 失败分析

- **事实链**（`C_bay11_yaw30`）：r1 真实 RIGHT 执行 4.795 m 至 w7 (-4.285,-11.064,
  -66.269°)；r2 真实模型首判 STRAIGHT（B1 在前）→ w7 无 STRAIGHT 边 →
  `no_compatible_route` → **一次真实重决策改判 RIGHT**（携带目标隔离）→ 仲裁选
  `[w7,bay11_turn,bay11_slot]` → Kernel 执行 1.515 m → `off_route` 于 (-3.915,
  -12.533,-74.885°)，速度 0、零碰撞。
- **根因支持**：入口边方向与停车航向差约 60°（§5-3），与 DEMO-04 第二绕行修复前
  的"停车后大角度转向→off_route"同构；该解释与控制器 0.6 m/0.8 s 走廊约束一致。
  报告提出的切向引入修复方向合理，但**本次未实施亦未要求实施**。
- **安全停止有效**：`off_route` 由真实跟踪偏差触发；停止后无后续执行；判定如实
  失败。**不能记为泊车成功**：`target_identity=true` 仅证明目标参数化正确使用，
  其余四项判定失败、车辆在车位外。

## 7. 测试结论（证据分级）

- **真实 CARLA 运行证据**：A（两次）、B 的完整导航与泊入；A 两个失败子尝试；C 三次
  尝试的目标切换/隔离/仲裁/判定与安全停止（含 C3 的真实重决策改判）。
- **离线/单元证据**：bay11 几何/R3.5/净空（07A 点集 0.864 m，报告值，未独立复算
  其采样假设但与既有同类计算框架一致）、判定多边形测试、目标隔离前后选边、
  A* `excluded_nodes`、短前缀预检。
- 全量 `tests/vln` 复跑 **1074 passed / 2 failed / 3 skipped** 与报告一致；两个
  失败为既有 images 数量断言，与本任务无关。

## 8. 最小必要整改

**无需返工。** 唯一遗留为 C 的 bay11 入口收敛（切向引入或分支几何调整）——属报告
已界定的后续工作，不阻塞 A/B 与目标参数化主张的验收。

## 9. 范围声明

本评审未覆盖项目整体架构、LTM、SFT、RL、Skill 体系、Autoware/ROS 2 接入或其他
后续任务；未对 bay11 泊入完成度提出本次实施要求；未重启任何服务。

**结论**：DEMO-05A 实际完成了——①A：不同起点（w6）+ 最终代码回归的真实导航与
bay03 泊入；②B：显式 47.5° 初始航向偏置下的真实导航与泊入；③C：bay11 目标
参数化在真实运行中全链生效（指令/路线/隔离/仲裁/判定），三次尝试均安全拒绝或
安全停止；④全部失败证据保留、根因有据。**未完成**：C 的 bay11 最终泊入（PARTIAL，
根因明确、修复方向已界定）。当前实现足以接受为一次**有限范围**的多起点、多朝向
真实模型连续导航验证。裁决 `ACCEPTED_WITH_NOTES`。
