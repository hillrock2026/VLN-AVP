# M1-VLN-CARLA-01E-EXEC 独立实施后评审（GLM-5.3）

- 日期：2026-10-25
- 评审对象：`M1-VLN-CARLA-01E-EXEC`（多轮连续导航与目标到达）
- 实施报告：`docs/M1-VLN-CARLA-01E-RESULT.md`
- 评审方式：只读静态审查 + 现有证据独立核验 + 安全的离线测试复跑。未启动/终止任何 CARLA/Taichu 服务，未重跑真实闭环，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED**

八项核心验收（A–H）全部通过：三轮真实模型推理驱动的连续导航真实到达目标区域，目标判定经本评审独立复算确认，安全执行门与 01D 已验收实现一致，资源恢复经数据化验证，且 01D 评审遗留的 docstring 死区问题已修正。未发现实质性问题；仅存的三项说明（见第 7 节）均为证据保管或未复现级别，不阻塞交付。

## 2. 实际检查的文件与证据范围

源码（逐行）：`src/vln/carla/goal.py`（新增）、`round_linkage.py`（新增 `TaskStatus`/`resolve_task_status`）、`__init__.py`、`scripts/carla_vln_navigate.py`（多轮扩展）、`run_carla_vln_navigate.sh`；对照确认 `route_arbitration.py`、`route_control.py`、`waypoints.py`、`observation.py` 未改动，`src/vln/nav|vlm|intent` 无任何 tracked 修改（git 确认，唯一 tracked 修改仍为 01C 遗留的 `pyproject.toml`）。

测试：`test_carla_goal.py`（21 项）全文审读；`test_carla_round_linkage.py` 新增 4 项审读；目标回归 11 个测试文件亲跑 **452 passed**（与报告一致）。

证据：`docs/evidence/carla-01e/result.json`（三轮全量，58/73/79 条逐周期记录）、`verification.txt`（55/55）、`kernel_host_acceptance.json`、`short_run/result.json`、三帧 PNG（哈希亲算）、`/tmp/carla01e_01b_nominal|obstacle` 回归结果；确认 `docs/evidence/carla-01d/` 证据完整未覆盖。

独立复算/复跑项：三帧 PNG SHA-256、三轮 prompt 重建哈希、最终目标距离/航向误差（`hypot(-3.853+4, -19.464+20)=0.5558`、`-0.475°`）、三轮运动学连续性与控制量边界、轮间状态逐位一致性、452 项回归、01B 回归结果数值、goal_spec 航向来源（`bearing(w9→goal) = -90°`）。

未独立复现项（`NOT_INDEPENDENTLY_VERIFIED`）：完整套件 "988 passed, 128 skipped, 2 failed" 总数（按纪律不跑全套件；2 个失败沿用 01C/01D 评审中已亲跑复现的 `images/` 数量断言结论，01E 未修改相关测试或目录）；真实 HTTP 请求不可重放（以现存请求记录为准）。

## 3. A–H 验收表

| 项 | 结论 | 直接依据 |
|---|---|---|
| A 目标到达判定 | **PASS** | `GoalSpec` 显式携带位置/距离容差/航向容差/停止速度，构造期拒绝 NaN、非正容差、越界航向容差；`evaluate_goal` 只消费真实后置位姿（段后 `post_state` 或最终 `final_state`）、真实速度与执行停止确认，与规划路径/路点标记无关；距离 `hypot`、航向 `wrap` 差、速度严格小于阈值，边界含闭性（1e-9）有参数化测试；`goal_reached` 需零失败原因且主循环还要求 `segment_success`；失败原因逐条可追溯（正式运行轮 1/2 如实给出 `distance_above_tolerance` 等）；到达值不可携带原因/未到达必须有原因由 `GoalEvaluation` 不变量强制并有测试；判定结果驱动循环终止、`task_status` 与 14 项检查 |
| B 任务状态与优先级 | **PASS** | `resolve_task_status` 优先级 goal > execution_error > decision_rejected > safety_stopped > timeout > max_rounds > running，与报告一致；`goal_reached` 仅由零原因的 `goal_eval.ok` 置位；失败映射完整（模型传输失败→execution_error、解析/验证拒→decision_rejected、仲裁拒→decision_rejected+制动、段失败 timeout→timed_out 否则 safety_stopped、轮尽→max_rounds 经 for-else、异常→execution_error）；轮内目标检查先于墙钟检查，max_rounds/timeout 无法伪装到达；到达即 break，不再发请求或运动（计划 8 轮实际 3 轮）；优先级测试覆盖"全标志同真"等冲突组合 |
| C 多轮关联与真实闭环 | **PASS** | 三轮独立帧 82/175/283（SHA 亲算一致）、三个不同响应 ID、HTTP 200；请求内图像 SHA == PNG 文件 SHA（3/3）；三轮 `raw_model_output == assistant_content`（复算 True，reasoning 未进解析器）；轮 2/3 pre-state 与上一轮 post-state 逐位一致（复算 bitwise True）、`frame_changed=True`；每轮经 may_drive 后才运动，段后 `brake_to_stop` 并读取后置；58/73/79 条记录 dt 恒 0.05、零运动学违背（最大余量 0.8 mm）、控制量界内（steer [-0.874,-0.307]、throttle ≤0.55、brake ≤0.8）；位移 2.858+4.119+5.971=12.948 m 与逐段记录一致；无传送/改写位姿路径；3/3 RIGHT 仅作本次实测结果呈现，报告 §8.1 明示不构成方向稳定性结论 |
| D 仲裁与安全执行门 | **PASS** | 复用 01D 已验收 `arbitrate_route`/`may_drive`/共享 01B 控制器，参数一致（10°/150°/5°/2.0m/0.5m）；模型输出不产生任何控制量；冲突/不可见/无效意图/位姿不确定/不可达均拒绝且制动（本次运行未触发，01D 三次真实拒绝证据保留未动）；段内障碍/卡住/段超时与任务总墙钟（`--max-total-wall-seconds`，循环顶部与轮末双检查）均有效；失败路径不复用上轮决策；目标判定发生在执行与制动之后；NAV-12A/B/C 语义未动（452 回归亲跑通过）；01D 评审的 docstring 15° 已修正为 10° |
| E 真实运行证据 | **PASS** | 见第 5 节逐项核验；`verification.txt` 55/55 与本评审独立计算一致；墙钟 98.272 s、累计运动 12.948 m、最终距离 0.556 m（独立复算 0.5558）均吻合；四层证据（真实模型/真实 CARLA/离线桩/Host stub）分层清楚，Host 记录 `physical_motion_claimed=false` 且报告未把 stub 成功当运动 |
| F 测试与回归 | **PASS** | 亲跑 452 目标回归全过；新增 25 项（goal 21 + linkage 4）断言实质：边界含闭（1.0 在容差→达、1.0001→否）、速度恰在阈值→未停、无效 spec/输入拒绝、GoalEvaluation 不变量、round-3 关联、全标志冲突优先级、未到达绝不被报告为 goal_reached；"未到达不报成功"另由 short_run 真实运行（`task_status=max_rounds`、10.483 m、not_reached 带原因）实证；两个完整套件失败沿用已复现结论且 01E 未触碰；01B nominal（232 步/0.818 m）与 obstacle（47 步/x=-16.59）回归结果文件存在且与历史值一致 |
| G 资源清理 | **PASS** | `cleanup_session` 在 finally 统一执行（成功/决策拒/仲裁拒/异常路径同构）；destroy 失败不阻断其余清理与设置恢复（有单测）；launcher 与 01A–01D 同款安全模式（只杀自己启动、带 rpc-port 匹配的 CARLA；Taichu 只使用）；正式运行与 short_run 均 `leftover_vln_actors=0`、`settings.restored=True`（before==after 逐字段） |
| H 范围与实现纪律 | **PASS** | `nav/`、`vlm/`、`intent/`、`observation.py`、仲裁/控制/路点模块零改动；未实施 Kernel→CARLA 实时适配器；Agent-Kernel 未动；无训练交付；无 commit/push（工作区无 tracked 新提交）；正式证据与 short_run 未到达证据分开保留；`docs/evidence/carla-01d/`（含三次拒绝尝试）完整未覆盖 |

## 4. 目标到达判定的独立复算

- 目标区域定义（result.json `goal_spec`）：`goal (-4,-20)`、距离容差 1.5 m、航向 −90°±30°（来源 `GRAPH.bearing("w9","goal") = atan2(-2,0) = -π/2`，即既定进近方向，语义自洽）、停止速度 <0.25 m/s。
- 最终位姿（`final_state`，第 3 轮制动后真实读取）：`(-3.853,-19.464,5.789)`、yaw −90.475°、speed 0。
- 本评审独立计算：距离 `hypot(0.147, 0.536) = 0.5558 m`（记录 0.556，四舍五入一致）≤ 1.5；航向误差 `−0.475°`（记录一致）≤ 30；速度 0 < 0.25；`stopped=True`。`final_goal_evaluation.reasons=[]`，`status=goal_reached`，与源码 `evaluate_goal` 的判定规则逐项一致。
- 反向证据（防误报设计实际生效）：轮 1 段成功停于 w6 后 `goal_evaluation` 如实返回 `not_reached`（10.483 m，原因 distance+heading），轮 2 同（6.501 m，原因 distance）——中间路点成功未被映射为目标到达；short_run 单轮运行整体给出 `max_rounds` + `not_reached`，证明未到达时不会报告成功。

## 5. 三轮真实闭环证据核验结果

- **帧与哈希**：三个 PNG 的 SHA-256 本评审亲自计算，与 `result.json` 及报告逐字一致（`22d183bf…`、`afcede70…`、`79b0f094…`）；请求内解码图像 SHA 三轮全部等于对应文件 SHA（`image_sha256_matches_frame=True`）。
- **prompt**：本评审用仓库 `build_nav_prompt` + 记录状态 + 既有 target_note 重建三轮完整 prompt，SHA 与请求内 `payload_prompt_sha256` 全部匹配——提示词不含任何方向/路线答案（出现的方向词仅为任务选项枚举）。
- **模型链**：三轮独立响应 ID（`chatcmpl-e908…/008b…/283c…`）、completion tokens 461/495/776；`content` 六字段块单独进入解析器（raw==content 复算三轮 True）；decision success → RIGHT。
- **仲裁**：轮 1 在 w4（匹配距离 0.001 m）选 w4→w5（−17.169° RIGHT）；轮 2 在 w6（0.561 m，expected_node_id=w6 相符）选 w6→w7（−20.479° RIGHT）；轮 3 在 w8（0.565 m，expected w8 相符）选 w8→w9（−19.084° RIGHT，本评审由 w8/w9 坐标独立复算 bearing 差吻合）；各轮反向边均判 BEHIND 不参与。
- **运动与状态**：三轮 pre↔post 链条逐位衔接（复算 bitwise True）；帧号/仿真时间单调（82/175/283；3.739/8.389/13.789 s）；58/73/79 步全部物理连续（零运动学违背）；每轮制动后 speed=0 且 `stopped=True`。
- **交叉印证**：轮 1/2 的起点位姿、步数、位移与 01D 独立运行完全一致（同步模式确定性），进一步提高可信度。
- **视觉佐证**：第 3 轮帧经视觉核验为南侧通道深处新视角、B1 标识在画面右侧，与轮 3 位姿/RIGHT 判断/FOV 70 记录一致。

## 6. 测试实际复跑结果及未复跑项

- 亲跑：`python -m pytest`（goal + linkage + arbitration + control + observation + 六个 NAV 相关文件）→ **452 passed**，与报告的目标回归数一致；两新文件合计 37 项（其中 25 项为本任务新增）全部通过。
- 亲跑（沿用既往会话已复现）：两个完整套件失败为 `images/` 数量断言（期望 4、实际 12），01E 未修改相关测试与目录。
- 未复跑：完整套件 988/128/2 总数（`NOT_INDEPENDENTLY_VERIFIED`）；01B 真实回归未重跑（现有 `/tmp` 结果文件本评审已读取核验，数值与 01B/01D 验收时的历史值一致）。

## 7. 实质性问题与非阻塞说明项

**实质性问题：无。**

非阻塞说明项：

1. **[证据保管]** `/tmp/carla01e_01b_nominal|obstacle` 回归证据位于临时路径（文件现存在且已核验，但随系统清理会丢失）；与 01D 评审同款建议——后续将真实回归结果归档到仓库证据目录。
2. **[未独立复现]** 完整套件总数 988/128/2 未复跑（关键子集 452 已亲跑；两个失败沿用已复现结论）。
3. **[边界说明]** short_run 帧号 54647 表明 Stage B 复用了长驻探测服务的帧计数（报告已如实说明其使用已运行服务）；正式运行为 launcher 自启服务（帧号从低计数），两者边界记录清楚，无问题。

## 8. 最终交付结论

`M1-VLN-CARLA-01E-EXEC` **通过验收（ACCEPTED）**。多轮连续导航与目标到达的全部核心主张均有直接、可复算的运行证据：三轮真实模型决策 → 三段经仲裁的真实运动（12.948 m）→ 真实制动停车于目标区域 0.556 m、航向误差 0.475°、速度 0；未到达路径有真实反向证据（short_run `max_rounds/not_reached` 与轮 1/2 的中间 `not_reached` 评估）；安全门、清理与设置恢复全部保持且经数据化验证；01D 评审遗留的 docstring 问题已修复。结论边界与报告声明一致：这是 `w4→goal` 短路线上的多轮闭环实测，不构成全停车场覆盖、模型方向稳定性或生产安全认证的主张。
