# M1-VLN-CARLA-01D-EXEC 独立实施后评审（GLM-5.3）

- 日期：2026-10-25
- 评审对象：`M1-VLN-CARLA-01D-EXEC`（模型决策驱动的路线约束 CARLA 连续导航）
- 实施报告：`docs/M1-VLN-CARLA-01D-RESULT.md`
- 评审方式：只读静态审查 + 现有证据独立核验 + 安全的离线测试复跑。未启动/终止任何 CARLA 或 Taichu 服务，未重跑真实闭环，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

八项原定验收标准（A–H）全部有直接、相互一致的运行证据支持，且关键主张经本评审独立复算确认：两轮真实模型推理驱动了两段经仲裁的真实 CARLA 运动，安全拒绝路径有三次真实尝试佐证，控制层与 01B 逐位兼容，资源恢复经数据化验证。扣减原因仅为三项不阻塞的说明项（见第 10 节），其中最主要的是 `result.json` 的 `meta.agent_kernel` 注记字段系运行后人工修订（已自我披露、测量字段内部自洽，但"未修改测量字段"无法从文件层面完全独立证明）。

## 2. 实际检查的文件与证据范围

源码（逐行）：`src/vln/carla/route_arbitration.py`、`waypoints.py`、`route_control.py`、`round_linkage.py`、`session.py`、`__init__.py`、`scripts/carla_vln_navigate.py`、`run_carla_vln_navigate.sh`、修改后的 `scripts/carla_parking_nav.py`、`runtime_host/kernel_host.cpp`（只读核对 stub）。

既有接口核对：`vln.nav.visual_decision/adapter`、`vln.vlm.nav_prompt/image_path_client/server_client`（均无改动，git 确认唯一已跟踪修改为 01C 遗留的 `pyproject.toml`）。

测试：三个新测试文件全文审读并亲跑；目标回归 7 文件亲跑；01C 时期已复现的 2 个 `images/` 数量失败沿用核验结论。

证据：`docs/evidence/carla-01d/result.json`（两轮全量记录，含 58+73 条逐周期控制记录）、`verification.txt`、`kernel_host_acceptance.json`、两帧 PNG（哈希自算 + 视觉核验）、三次拒绝尝试的 `result.json` 与帧文件、`/tmp/carla01b_regression/` 与 `/tmp/carla01b_obstacle/` 的 01B 回归结果。

独立复算/复跑项：两帧 PNG SHA-256、两轮 prompt 重建哈希、意图航向数值、58/73 条记录的运动学连续性与控制量边界、59 项新测试、368 项目标回归、01B 回归结果文件数值、三次尝试的拒绝链。

未能独立验证项：完整套件 "963 passed, 128 skipped" 总数（按纪律不跑全套件）；真实 HTTP 请求不可重放（以现存请求记录为准）；`result.json` 除注记外未被改动的主张（以内部一致性背书）。

## 3. 八项验收标准逐项结论

| 标准 | 结论 | 直接证据 |
|---|---|---|
| A 真实模型 | **PASS** | 两轮 HTTP 200、不同响应 ID（`chatcmpl-967a2e82...`/`chatcmpl-3803ccb5...`）、真实 usage（461/1189 completion tokens）；请求内图像 SHA == 帧文件 SHA（本评审 `sha256sum` 独立一致）；prompt 哈希 == 重建哈希（本评审用仓库代码 + 记录状态重建两轮 prompt，全部匹配） |
| B 严格决策链 | **PASS** | 复用 01C `generate_and_decide`（既有 parse→verify→to_agent_intent，`nav/`、`vlm/`、`intent/` 零改动）；两轮 `raw_model_output == assistant_content`（复算 True，`reasoning_content` 未进解析器）；attempt_01 证明验证层真实拒绝（目标 B → `TargetNotVisibleError` → 无意图无运动） |
| C 路线仲裁 | **PASS** | 相对转角 = 边方位角 atan2(dy,dx) − 真实航向（CCW 正，与 CARLA yaw 一致，无屏幕左右/坐标符号直选）；实测 w4 候选 w3=-180°(BEHIND)/w5=-17.169°(RIGHT)、w6 候选 w5=173.557°(BEHIND)/w7=-20.479°(RIGHT)；逐边 A* 可达性；BEHIND 永不被横向方向选中 |
| D 真实运动 | **PASS** | 两段仲裁后运动 2.858 m（58 步）与 4.119 m（73 步）；逐周期记录 t 严格 0.05 s 间隔、位移不超运动学包络（最大余量 0.8 mm，零违背，无传送）；post 位姿为 CARLA 真实读取且 round2 pre 与其逐位一致 |
| E 多轮观察 | **PASS** | frame 83→176、SHA `c2a368...`→`ff3804...`（本评审独立一致）、timestamp 3.754→8.404 s；`pre_state_matches_previous_post_state=True`；round2 为全新请求（新响应 ID、新 token 数） |
| F 安全失败 | **PASS** | 三次真实拒绝尝试全部在执行前停止且无运动（targetB→验证拒绝；STRAIGHT→`no_compatible_route`；LEFT→`no_compatible_route`）；执行门 `may_drive` 要求决策成功且仲裁 selected；`apply_control` 仅存在于 `_drive_segment`（PP 输出）与 `brake_to_stop`；失败路径立即制动 + 循环外最终制动；障碍/超时/卡住规则由 22 项单测 + 01B 真实 obstacle 回归支持 |
| G 资源恢复 | **PASS** | `cleanup_session`（destroy 失败继续、扫 `vln_*`、恢复快照）在正常/决策失败/仲裁拒绝/异常路径统一执行；最终运行 `leftover_vln_actors=0`、`settings.restored=True`（before==after 逐字段）；三次失败尝试同样清理恢复 |
| H 证据真实性 | **PASS** | `verification.txt` 29/29 与本评审独立计算一致；真实模型/真实 CARLA/离线测试桩/Host stub 边界在报告与证据中分开记录；`kernel_host_acceptance.json` 的两个意图与 result.json 逐位一致 |

## 4. 路线仲裁正确性结论

实现与报告 §2 描述一致，且**实际运行使用 10° 死区**：`carla_vln_navigate.py` 的 `STRAIGHT_TOLERANCE_DEG=10.0` 显式传入 `arbitrate_route` 并记录于 `meta.straight_tolerance_deg`（报告中 `|Δ|≤10°→STRAIGHT` 的表述与实际运行配置一致）。仲裁的输入校验严格：`AgentIntent` 必须为 `parking.move` 且 `target.x/y` 与真实位姿在 1e-9 内相等、`target.heading` 必须等于 `normalize(pose.heading + DIRECTION_HEADING_DELTA[direction])`——heading 仅用于一致性校验，从不进入转向控制（伪造 intent 的拒绝有专门测试）。位姿定位有 2.0 m 上限、0.5 m 歧义拒绝和 `expected_node_id` 连续轮次约束（不匹配即 `pose_uncertain`，不静默重定位）。候选边按 (|相对转角|, 节点 id) 确定性排序，前两名角差 ≤5° 判 `ambiguous` 拒绝。所有拒绝状态经 `__post_init__` 强制不携带 selected 边。坐标系与正负号经参数化测试（同一世界边随航向 0°/90°/-90°/180° 重分类为 STRAIGHT/RIGHT/LEFT/BEHIND）与真实图弧线测试（10° 死区下 w4/w5/w6 三点均判 RIGHT）双重覆盖。阈值边界（14.9/15.1/149/150.1 等）有参数化测试。**发现的唯一问题是文档性的**：运行脚本自身 docstring 写 "15-degree straight deadband"，与实际常量 10° 不一致（库函数默认值 15° 仅为默认，运行时被覆盖）。

## 5. 严格解析、验证与执行门结论

真实执行顺序确认为：真实观察（每轮新相机、新帧、真实位姿）→ `generate_and_decide`（01C 既有链，零改动）→ `arbitrate_route` → `may_drive(decision==success AND arbitration==selected)` → 共享 01B 控制器 → `brake_to_stop` → 真实后状态。`reasoning_content` 仅存档；两轮 `raw_model_output == assistant_content` 经本评审复算为 True。模型异常/非字符串输出/解析失败/验证拒绝均产生无意图结果并阻断运动（attempt_01 为真实实例）。仲裁拒绝后立即 `brake_to_stop` 且记录 `executed=False`（attempt_02/03 为真实实例）。控制量只来自 `pure_pursuit_command`（界内 clamp 在写入 `VehicleControl` 前生效）；本评审核验 58+73 条记录的 steer∈[-0.874,-0.528]、throttle∈[0,0.55]、brake∈[0,0.285]，全部界内；模型原文不含任何控制值（verification 第 10/20 项）。无绕过 `may_drive` 直达控制器的调用路径（全文件 `apply_control` 仅两处，均在门后或制动）。NAV-12A/B/C 安全语义未动（git + 368 项回归亲跑通过）。

## 6. 两轮真实闭环证据关联结论

链条完整且每一环可独立复核：轮 1 帧 83（SHA `c2a368...`，本评审独立计算一致）→ 真实请求携带该帧（请求内解码 SHA 相等）→ 模型 RIGHT → 仲裁选中 w4→w5（相对 -17.169°）→ 58 步真实运动至 w6（物理连续、停止于 0.561 m、post speed 0）→ 轮 2 pre-state 与轮 1 post-state **逐位相同**（-5.597,-9.639,5.787,-42.956°）→ 新帧 176（SHA `ff3804...`）→ 新请求新响应 → RIGHT → w6→w7（-20.479°）→ 73 步运动至 w8（0.565 m，post speed 0）。两帧经视觉核验：均为停车场弯曲通道、B1 标识在画面右侧，轮 2（FOV 70°）视角不同且 B1 更大更清晰——与模型判断、仲裁几何和记录配置一致。两轮 RIGHT 的一致性仅覆盖本次运行，不构成普遍方向稳定性结论（报告 §8.4 已如实披露）。

## 7. 01B 控制器兼容性与资源恢复结论

共享化重构后行为逐位保持：`waypoints.py` 的节点/边与 01B 原始常量完全相同；`pure_pursuit_command` 的前视/转角/速度/油门刹车公式、`forward_safety_verdict` 的射线规则、`SegmentMonitor` 的五类停止条件及判定顺序均与 01B 原实现一致（本评审逐行比对）。**最有力的证据是重构后的真实回归**：nominal 232 步、最终 (-3.81,-19.20)、误差 0.818 m、航向 -88.716°；obstacle 47 步、停于 x=-16.59——与 01B 原始运行（本评审在 01B 验收时核验过的数值）完全一致（`/tmp/carla01b_regression`、`/tmp/carla01b_obstacle` 结果文件存在且本评审已读取核验）。异常路径上 `_drive_segment` 退出后必然制动并复查速度，`max_steps`/`max_sim_seconds` 双重限界，`cleanup_session` 在 finally 统一执行且 destroy 失败不阻断其余清理与设置恢复（有专门单测）。

## 8. Kernel Host 与 CARLA 真实运动边界结论

`runtime_host/kernel_host.cpp` 的 `RunParkingMoveStub`（S1–S8）确实只做严格校验并原样回显 target，返回 `stub_completed` / `execution_mode=simulation`，无任何 CARLA 适配器。`kernel_host_acceptance.json` 记录的两个意图与最终运行 result.json 的意图逐位一致（含 heading 全精度数值），响应为真实 Host 输出形态（host_kind=kernel、accepted、submission/observation/execution completed、stub 回显 target），并显式标注 `physical_motion_claimed: false`。报告清楚区分了 Host 的 `stub_completed` 与 CARLA 真实运动（两条独立证据链），未接入实时闭环的理由（避免"Host 成功 = 车辆运动"的误导）成立。按原任务约定，Kernel Host 实时接入不是 01D 的强制验收项，此为当前实现边界而非缺陷。

## 9. 新增测试与既有回归的独立核实结果

- **新增 59 项**：本评审亲跑 `59 passed`（仲裁 25 + 控制 22 + 关联 12）。断言实质：覆盖唯一路线选择、同边随航向重分类、阈值边界参数化、方向冲突、不可达、三类位姿不确定、近并列歧义、伪造/不一致 intent 拒绝、安全前置拒绝、真实图 10° 死区弧线、控制量边界参数化、五类停止条件、执行门双条件（四种组合）、失败输出无意图、轮次关联（含同帧/异态标记）、清理（含 destroy 异常继续）。失败类测试断言 `intent is None` 与 `may_drive==False` 等安全后置条件，非仅异常类型。假模型/假世界测试均明确标注为离线桩。
- **目标回归 427**：亲跑 7 个既有文件 `368 passed` + 新增 59 = 427，与报告一致。
- **完整套件 963/128/2**：未独立复现（按纪律不跑全套件）。两个失败沿用 01C 评审中已独立复现的结论：`test_image_input.py::test_existing_repository_image_summary` 与 `test_server_client.py::test_the_four_repository_images_are_all_loadable` 均断言 `images/` 恰有 4 张 PNG 而实际 12 张；01D 未修改这两个测试或 `images/`（git 确认），属独立既有数据漂移，非 01D 回归。
- **01B 真实回归**：nominal 与 obstacle 均有结果文件且数值与 01B 原始运行一致（见第 7 节）。

## 10. 发现的问题

**阻塞验收的实质性问题：无。**

不阻塞验收的说明项：

1. **[说明·证据链]** `docs/evidence/carla-01d/result.json` 的 `meta.agent_kernel` 注记为运行后人工修订（含 `annotation_amended_after_run` 自我披露）。实施者声明仅修订注记、未动测量字段；该主张无法从文件层面完全独立证明，但本评审对全部关键测量字段（帧哈希、prompt 哈希、响应 ID、usage、时间戳、意图数值、运动学连续性、控制量边界）的独立复算全部自洽，与"未动测量字段"一致。建议后续运行直接以正确注记落盘，避免运行后编辑证据文件。
2. **[说明·文档不一致]** `scripts/carla_vln_navigate.py` 模块 docstring 写 "15-degree straight deadband"，与实际常量/运行配置 `STRAIGHT_TOLERANCE_DEG=10.0` 不一致（`route_control.classify_relative_turn` 与 `arbitrate_route` 的 15° 仅为库默认值，运行时被显式覆盖并记录）。运行行为与报告均正确，仅注释滞后，易误导后续维护。最小修正：改 docstring 为 10°（或移除具体数值引用）。
3. **[说明·证据边界]** 完整套件总数（963/128/2）未独立复现（关键子集 59+368 已复现、2 个失败沿用已复现结论）；01B 回归证据位于 `/tmp` 临时路径而非仓库证据目录（文件现存在且已核验，但随系统清理会丢失）。

无法独立核实的声明：完整套件总数；`/health` 所报模型目录缺失风险的运行时细节（记录在案，属既有环境风险）；"消歧说明先在归档帧上验证有效再用于最终运行"的中间验证过程（归档尝试与最终结果与其一致，但中间验证本身无独立记录）。

## 11. 交付裁决

`M1-VLN-CARLA-01D-EXEC` **可接受交付**。原定八项验收标准全部满足：两轮真实模型推理、严格决策链、真实位姿/航向/路点图约束下的路线仲裁、两段经仲裁的真实运动（合计 6.977 m，未声称到达 goal）、第二轮消费执行后新状态与新图像、真实安全拒绝路径、资源恢复、证据真实分层。无必须修正的 01D 内部问题；第 10 节第 2 项（docstring）为建议顺手修正的最小项，第 1 项为后续证据管理纪律建议。本任务范围明确限定为小范围两轮闭环，不据此认定完整停车场导航或模型方向稳定性已达成——报告对此边界的声明与证据一致。
