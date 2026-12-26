# M1-VLN-CARLA-CAP-07B-03-REVIEW — Alignment 最小可运行闭环独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-VLN-CARLA-CAP-07B-03-RESULT.md`（自报 **PASS — ALIGNMENT_COMPLETED**）与 `docs/evidence/vln-carla-cap-07b-03/`（+ attempt1）
- 评审方式：只读 + 独立数值复算 + 离线测试复跑。未修改任何文件、未运行车辆、未重启服务。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

五项评审范围（几何与误差计算、阶段授权、两轮真实执行链、独立 Verifier、报告一致性）全部由源码与原始证据支持，其中几何主张经本评审**从 518 个原始位姿独立复算**逐项吻合。备注为非阻塞项：Kernel 集成测试的 1 项失败未在本环境独立复跑（环境门控）、控制器增益来自单次尝试标定、两处轻微文档措辞。

## 2. 评审范围

只读检查：`src/vln/parking/alignment.py`（测量/验证器/授权/阶段机）、`src/vln/carla/alignment_{scene,route,control}.py`、`src/vln/parking/autonomous.py`（增量读取器）、`scripts/carla_cap07b03_align.py`；证据 `result.json`、`alignment_state_{initial,final}.json`、`alignment_rounds.json`、`alignment_authorization.json`、`kernel_bridge_transactions.jsonl`、`geometry_audit.json`、attempt1 目录；测试三文件 + 全量。**未扩展至历史任务重验收与整体架构。**

## 3. 几何正确性 — 成立（独立复算）

**数据来源核实**：bay03 多边形/中心/footprint 来自 `parking_verdict.py::BAY03_POLYGON` 等 07C 校准常量；`alignment_scene.py` 从验证过的弧圆心推导入口切向（非硬抄角度，且有 `-90°` 自校验断言）；staging 目标 `(-4.0,-17.19)` = `park_entry(-4.0,-17.74)` 北移 0.55 m standoff——位于 bay 外（bay 北边界 y=-19.89）；区域盒 `x∈[-4.25,-2.75], y∈[-18.00,-15.60]` 整体在 bay 东北侧。CARLA 实测半 extents `(2.503,0.9405,0.7702)` 与配置 footprint 5.006×1.88 一致。

**误差定义与符号**（`alignment.py:526-592`）：lateral = 位置偏移在 `left`（面向南时 = 东）上的投影、longitudinal = 北向为正、heading 经 `wrap_degrees`——与报告声明一致，无角度/单位错误。

**独立复算**（本评审用原始位姿自写旋转矩形-多边形距离计算，不调用其代码）：

| 位姿 | lateral | heading | long | footprint-bay clearance |
|---|---|---|---|---|
| 初始 (-3.8943,-17.1788,-86.3512°) | +0.1057 | +3.6488 | +0.0112 | 0.153 |
| R1 后 (-4.0015,-15.8799,-89.0547°) | -0.0015 | +0.9453 | +1.3101 | 1.492 |
| 最终 (-3.9959,-17.1843,-89.5386°) | +0.0041 | +0.4614 | +0.0057 | 0.195 |

与报告表格**逐位一致**（含 footprint 四角旋转后的边界距离）。

**轨迹审计独立复算**：`geometry_audit.json` 含 518 个位姿（含初始、每个控制 tick、最终，逐位姿真实 yaw）；本评审对全部 518 个重算旋转矩形四角对 bay 多边形的最小距离：**min=0.1535、max=1.4919**（声明 0.153/1.492）、参考点 y∈[-17.1843,-15.8799] 全部位于 staging line -17.29 北侧、**无任何 footprint 角点进入 bay、参考点从未在 bay 内**——与声明的 `all_north_of_staging_line=true`、`footprint_never_entered_bay=true` 完全一致。采样密度：518 个位姿覆盖 2.61 m 行程（≤0.15 m/s 低速），tick 间距 ~5 mm–5 cm，相对最小余量 0.153 m 而言连续轨迹穿越风险可忽略——但严格说仍是离散采样论证（见非阻塞备注）。

## 4. 阶段授权 — 成立

- **历史契约不变**：CAP-07B-02 制品语义 `permits_entry=true, executes_motion=false` 被作为**前置条件**消费：`authorize_alignment`（`alignment.py:1179+`）校验其 decision=ENTRY_AUTHORIZED、permits/executes 语义自洽、五字段身份与当前 binding 匹配、两个观察哈希与当前证据一致、未超 max_entry_age；alignment 必须运行在**自己的 task id** 下（与验证任务不同）。`autonomous.py` 的修改为纯增量读取器 `entry_authorization_from_metadata`（L892+，缺失/错型/拒绝语义由 dataclass 不变量拒绝，不修复）——历史状态流转与制品格式未改。
- **新授权**（`alignment_authorization.json`）：绑定 `entry_authorization_id=7966359e…`（与 CAP-07B-02 制品一致）与两个观察哈希；`permits_alignment=true, permits_entry=false, permits_parking_arc=false, single_use=true`，TTL 600 s（10:06:25→10:16:25），`consumed_at` 在创建后 0.2 ms——**在启动时一次性消费**。
- **阶段内持续约束**：`is_active`（L1055-1075）对后续每轮检查"未过期 + 未撤销 + permits_alignment + 五字段身份匹配"——撤销/过期/身份漂移都会阻断后续轮次；**每轮另有独立 Kernel 单次执行许可**（rounds 记录 `single_use_permit`），两层授权无脱节。
- 运行结束未签发任何 Entry 执行授权（`entry_execution_authorization_issued=false`）。

## 5. CARLA / Agent-Kernel 执行链 — 成立

两轮均完整走 `route arbitration → geometric preflight → Kernel parking.move → bridge → VehicleControl → real post state`：
- **R1 REVERSE_ALIGN**：route `selected`（显式 plan：相位、起止位姿、heading 目标、速度帽 0.15、1.3 m/25 s 预算）；preflight `ok=true, blocked=false`（含真实前向/路径点射线细节）；Kernel `cap07b-03-r01-req-10755385`（jsonl：authorized=true、handler started/finished、completed/executed、218 条逐步记录）；执行 1.3033 m、`stop_reason=distance_limit`（相位边界而非障碍）、`stopped=true`、sim 10.95 s < 25 s。
- **R2 FORWARD_TO_STAGING**：同构，`cap07b-03-r02-req-10755609`（298 条记录）、1.3044 m、sim 14.95 s。
- 每轮 intent 目标坐标来自 plan 的图节点推导坐标；`_validate_kernel_correlation` 在脚本 L522 真实调用；两轮 pre/post 状态链衔接（-17.1788 → -15.8799 → -17.1843）。AgentIntent 目标非模型输出；**无绕过 Kernel 的控制旁路**（全部 518 个控制位姿来自 bridge 事务内）。

## 6. 控制器修正 — 合理、未放宽验收

- **attempt 1 数据支持 1/6 主张**：R1 heading 3.6488°→2.9169°，1.31 m 反向相位仅修正 **0.73°**；运动学自行车模型在该转角/轮距下预测 ~4.9-5.3°——实测/预测 ≈ 1/7~1/6.7，报告"约 1/6"成立。增益 3→10、clamp ±0.9 体现在代码（`alignment_control.py:140,161`：`steer=clamp(±10.0×heading_rad, ±0.9)`）；clamp 保持转向在物理合理范围；每轮仍受 1.3 m/25 s/速度帽硬预算约束——只提高控制权威，未绕过预算。
- **lateral 检查修改的影响**（`alignment_control.py:213-218`）：`post_phase_lateral_worsened` 仅当"超出预声明容差 0.15 **且**比段始恶化 >2 cm"时触发。**验收阈值未变**——最终 `verify_alignment` 仍强制 |lateral|≤0.15、|heading|≤2.0 等；关键反证：attempt 1 在新规则下 R2 的 lateral 0.0679（<0.15）不再触发段检查，但其 heading 2.5248°>2.0° 仍会使其最终失败——修改没有掩盖真实失败，只是允许主轴校正期间在容差内的小幅横向交换。无积分累积项（纯比例律）；每轮后有真实 post-state 与独立误差复测（rounds 记录 `post_measurement`/`post_verification`）。

## 7. 独立 Verifier — 成立

`verify_alignment`（`alignment.py:660+`）与控制器分离：输入为真实 CARLA 位姿测量 + binding + 身份 + 碰撞计数；逐项检查身份/几何/区域/三误差/边界/障碍/停止/稳定/碰撞，`ALIGNMENT_COMPLETED` 仅在全部满足时产生（`AlignmentResult.__post_init__` 禁止 completed 带原因）。最终证据：`final_verification.stage=ALIGNMENT_COMPLETED`、checks 全 true、5 个稳定样本（max speed 0、drift 0）、collisions 0、`ALIGNMENT_VALID` 与 `COMPLETED` 分离（R1 后为 PENDING、仅 longitudinal 一项未满足）。不使用模型自述——本次 **model calls=0**（CAP-07B-02 双视角制品作为前置被消费，未重新采集，报告已声明继承其限制）。

## 8. 真实运行证据核对

最终测量 `+0.0041 m / +0.4614° / +0.0057 m / clearance 0.195 / obstacle 1.889 / speed 0` 与 `final_measurement` 字段一致并经复算（§3）；总位移 2.6088 m、预算 2/4 轮与 2.61/6.0 m；`kernel_executions=2` 与 jsonl 一致；`cleanup.destroy_errors=[]`、`leftover_vln_actors=0`、settings `restored=true`。

## 9. 测试与历史失败

- 新增三文件独立复跑：**50 passed**（覆盖几何误差/退化几何/身份/容差/授权过期-撤销-单次/Entry-Alignment 权限隔离/路线拒绝/预算/误差恶化/SAFE_STOP/两相位运动——行为断言）。
- 全量（完整 `tests/` 含 integration）独立复跑：**3 failed, 1370 passed, 165 skipped**——与报告逐字一致。三项失败归因核实：①② `images/` 12 vs 4 既有断言；③ `tests/integration/test_vln_nav_09.py` 断言 `AHEAD/RIGHT` 必须被拒——与 CAP-02C 未提交的位置/动作解耦（本会话多次评审确认）冲突的**过时测试**，本任务未触碰 `visual_decision.py`。165 skips 为环境门控（`VLN_KERNEL_HOST_EXE` 等未设）。
- **Kernel 集成 57/1 未独立复跑**（需启动 Host，超出只读范围）：报告解释（Host 摘要不含 bridge 逐步 records，属既有契约预期不匹配，CAP-07B-01 消费同一摘要）与已知代码事实一致；逐步记录完整保留于 jsonl（218/298 条）。记为一致性说明而非已复跑事实。

## 10. 安全边界 — 成立

`entry_executed=false`、`parking_arc_executed=false`、`parking_executed=false`、`entry_execution_authorization_issued=false`、`collision_events=[]`、`model.calls=0`；bay 未进入由**本评审对 518 位姿的独立几何复算**证实（非仅布尔标志）；无未授权运动（两段位移均有授权事务）。Git：HEAD `2d88614` 未变、无 commit/push、历史未提交工作保留。

## 11. 阻塞问题

**未发现。**

## 12. 非阻塞备注

1. **P2**：Kernel 集成测试的 1 项失败未在本环境独立复跑（环境门控）；解释与已知契约一致。
2. **P2**：控制器增益 10 来自单次真实尝试的标定（n=1）；其风险由闭环约束（相位预算、区域/bay/障碍守卫、SAFE_STOP、独立 verifier）界定，单场景成立不外推。
3. **P2**：轨迹安全为离散采样论证（518 tick、间距远小于 0.153 m 最小余量、低速），非连续轨迹证明。
4. **P3**：报告称 `src/vln/parking/autonomous.py` 为"Modified tracked file"——该文件实为 CAP-07B-02 新建的未跟踪文件（整个 `vln/parking/` 目录未跟踪），本任务对其的修改确为增量读取器，但"tracked"措辞不准确。
5. **P3**：`result.json.trajectory_pose_count=519` 与 `geometry_audit.pose_count=518` 差 1（计数口径差异；审计含初始+全部 tick+最终，覆盖完整）。
6. **P2（继承）**：CAP-07B-02 前置制品的双视角同位姿/单目限制随消费带入本次运行（报告已声明）。

## 13. 最终结论

**M1-VLN-CARLA-CAP-07B-03-EXEC 真正实现了安全、受约束、可验证的 bay03 Alignment 闭环：** 目标几何全部来自既有校准数据且误差计算经独立复算逐位正确；阶段授权与 Entry 权限严格隔离（单次消费 + TTL + 每轮独立 Kernel 许可 + 无 Entry 执行授权）；两轮低速运动完整经过路线验证、几何预检、Kernel 授权与真实 bridge 执行（授权事务与位移逐一对应）；`ALIGNMENT_COMPLETED` 由与控制器分离的确定性验证器基于真实终态产生（全部阈值内、5 样本稳定、零碰撞）；全程未入位、未执行泊车弧、未做任何泊车宣称。控制器修正（增益标定 + 段内启发式调整）有 attempt 1 数据支撑且未放宽任何验收阈值。报告的 PASS、安全边界、测试结果（50 新增；全量 3/1370/165）与 Git 状态均与原始证据一致。备注项不推翻核心主张——**CAP-07B-03 可验收通过（ACCEPTED_WITH_NOTES）**。
