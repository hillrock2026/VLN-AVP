# M1-VLN-CARLA-03A-EXEC 独立实施后评审（GLM-5.3）

- 日期：2026-10-25
- 评审对象：`M1-VLN-CARLA-03A-EXEC`（路口视觉消歧与安全重决策）
- 实施报告：`docs/M1-VLN-CARLA-03A-RESULT.md`；HEAD `2d88614`（与报告一致，无 commit/push）
- 评审方式：只读静态审查（含 `nav_prompt.py` 的 git diff）+ 现有运行证据独立核验 + 安全离线测试复跑。未启动/终止任何共享服务，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED**

03A 真正改善了原先的路口冲突处理，并在不绕过既有安全边界的前提下完成了真实 CARLA 连续导航与最终目标到达。受约束重决策（同帧、一次、静止门槛、完整重验证链）实现正确；主运行 run3 提供了"原始冲突 → 重决策 RIGHT → 仲裁通过 → Kernel 驱动真实运动 → 新帧续航 → goal_reached"的完整证据链，且关键数值经本评审独立复算一致。仅存一项非阻塞标注问题（第 6 节 MINOR-1）。

## 2. 实施范围与实际检查的证据

源码（逐行/diff）：`src/vln/vlm/nav_prompt.py`（git diff，纯增量 55 行）、`src/vln/carla/route_redecision.py`（新增 643 行）、`scripts/carla_vln_navigate.py` 重决策接线段、`src/vln/carla/__init__.py`、`tests/vln/test_carla_route_redecision.py`。git 确认 `src/vln/nav|intent`、控制器、目标判定、`runtime_host/`（03A 未改）零改动；`Agent-Kernel/` 未动。

证据：`carla-03a-run3/`（主运行）、`carla-03a-run2/`（w8 冲突对照 + `check_recompute.json`）、`carla-03a/`（无冲突基线）、`carla-03a-regression-01b-*`、`full_pytest.log`/`targeted_pytest.log`；`docs/evidence/carla-02/` 原始证据确认未覆盖。

独立复算/复跑项：重决策 prompt 哈希三方比对（sha256 亲算）、路线事实几何（w6→w7 方位/相对角从图坐标复算）、三段位移求和（12.947 m）、最终目标距离/航向（0.556 m / -0.475°，与 01E 既有判定公式一致）、run2 重算文件输入与原始字段比对、12 项新测试亲跑、含真实 Kernel Host 的组合回归 385 项亲跑、run3 三帧 SHA 亲算、静止校验零漂移核对、第 2 轮帧视觉核验。

未独立复现项：完整套件 1064/82/2 总数（以证据目录内 `full_pytest.log` 为据，两个失败为 01C 起已三次独立复现的既有 `images/` 数量断言）；报告"定向 320 passed"的具体分组（我的等效组合 385 passed 覆盖其全部关键文件且全过）。

## 3. 核心功能与路线约束核查结果

**A. 改进解决原始问题 — PASS**

- 02 原始证据（既往已核）：w8 模型 `AHEAD/STRAIGHT` → `no_compatible_route` → 未提交 Kernel、车辆停止、目标距离 6.501 m。
- 03A run2：同一 w8 冲突形态，原始 `chatcmpl-c70a24f8…` STRAIGHT → 重决策 `chatcmpl-8bac08cf…` RIGHT → selected w8→w9 → Kernel `carla-02-r03-req-291`（intent `…-f283-redecision`）真实位移 5.971 m → 最终 0.556 m `goal_reached`。
- 03A run3（主运行）：w6 处原始 STRAIGHT 冲突 → 重决策 RIGHT → w6→w7 段 4.119 m → 第 3 轮新帧 289 原始决策 RIGHT → 5.971 m → `goal_reached`。
- 基线 `carla-03a`：三次原始决策均直接 RIGHT，零重决策触发，同样 PASS——正常路径未被改变。

**B. 重决策上下文真实、语义正确 — PASS**

- `build_route_facts` 的输入就是失败仲裁的真实 `candidates`（本评审复算：w6→w7 方位 -63.435°、相对 -20.479° RIGHT 可达；w6→w5 +173.557° BEHIND——与图坐标一致），prompt 无法偏离执行门所用的图。
- prompt 全文（result.json 内保存、哈希三方一致）明确区分：视觉证据 / 路线事实（两处"不是视觉证据、不能单独证明方向"标注）/ 导航判断；补充规则要求 Relative position 必须来自图像、禁止"为了匹配路线而编造视觉证据"、允许写无法确定。无"应选择/推荐"类指令。
- 重决策结果来自真实 Taichu 响应（HTTP 200、独立响应 ID、prompt_tokens 2045 对比原始 1500 与更长上下文一致、raw==content），不是程序依唯一候选边生成。
- 重决策 Evidence（"B1 sign … on the concrete pillar on the right side of the parking lane"）是视觉陈述而非路线事实复述；帧 175 经视觉核验：B1 确在画面右侧、通道向右弯——原始 AHEAD/STRAIGHT 为感知偏差，重决策有真实像素依据。

**C. 同帧重决策与观察有效性 — PASS**

触发条件为 `not may_drive` 且决策 SUCCESS 且 `no_compatible_route`（源码 `carla_vln_navigate.py:1226-1231`）；触发后先 `brake_to_stop` 再读态，`pre_redecision_state` 与观察位姿逐位一致（位移/航向漂移 0.0，速度 0）；`same_frame=true`、`frame_id=175`、请求内图像 SHA == 帧 SHA、`request_count=1`。静止门槛（speed<0.25、位姿 0.05 m、航向 0.5°）不满足即拒绝且不发模型请求（有专门测试，断言 `attempted is False`）。重决策结果重新经过 `generate_and_decide`（parse→verify→to_agent_intent）与 `arbitrate_route`（`expected_node_id`=原匹配节点）。每轮最多一次，无重试循环（测试断言 `call_count == 1`）。

**D. 批准路线与执行目标一致 — PASS（关键安全检查）**

- 执行目标 w8 取自重决策仲裁的 `selected_route_node_ids`（w6→w7→w8→w9→goal），执行段 `route_node_ids` 与该路线**完全相等**、目标节点 ∈ 路线——`execution_target_on_selected_route=true` 之外，本评审直接从原始字段独立核对了这两项。
- "模型批准第一段边 + 沿仲裁结果内的 A* 路线推进 `segment_nodes` 个节点"是 01D/01E 以来已验收的既有语义，非 03A 新增的越权执行；路线其余节点为仲裁结果自带的可到达路径，且每段结束重新观察、重新走完整决策链。
- 原始失败 intent `carla-01e-r2-f175` **不在**桥事务中（事务仅含 `carla-01e-r2-f175-redecision` 等 3 条，全部 completed）；进入 Kernel 的只有通过重决策完整链的 intent。
- 运动仍经 Kernel → 桥（单次许可/token）→ 既有受限控制器完成。

## 4. 真实连续导航和最终到达的证据结论

主运行 run3：4 次真实模型 HTTP 200（3 原始 + 1 重决策，响应 ID 各异）；3 段 Kernel 驱动运动 2.8575+4.1186+5.9712=**12.947 m**（独立求和一致）；帧序列 82→175（同帧重决策）→289（运动后新帧），round3 pre == round2 post；最终位姿 (-3.853,-19.464)、yaw -90.475°、speed 0；`goal_reached` 由 01E 既有 `evaluate_goal` 判定（0.556 m ≤ 1.5、-0.475° ≤ 30°、stopped）——goal_spec 容差未改动，无跳过检查或改写字段。22/22 运行检查通过；清理 `leftover=0`、`settings.restored=true`。五个证据层级（单次决策/仲裁/Kernel 执行/连续导航/目标到达）在报告与 result.json 中分别有独立字段支撑，未互相替代。

run2 的 `PARTIAL` 属实为运行时统计检查缺陷（`all_executed_rounds_arbitrated` 修复前只读原始仲裁）：原始 `result.json` 未被修改；`check_recompute.json` 的输入（各轮原始/重决策仲裁、Kernel intent、位移）与原始记录逐项一致，重算结论 `true`；修复后的 run3 中该检查通过。该统计缺陷不影响安全检查、执行许可、路线约束或到达结论——属报告统计缺陷而非导航执行缺陷，处理方式（保留原始证据 + 独立重算文件）正确。

## 5. 安全失败路径与回归结果

- 12 项新增测试本评审亲跑 **12 passed**，断言实质：仍冲突 → `ARBITRATION_REFUSED` 且 `call_count==1`（无第二次重试）；不可见/无法确定/格式错误/模型异常 → 对应失败状态且无执行；未停车（speed 1.0）→ `NOT_STOPPED`、`attempted=False`；位姿漂移 0.5 m → `OBSERVATION_STALE`、`attempted=False`；非 `no_compatible_route` → `NOT_APPLICABLE`；上下文缺失 → `CONTEXT_UNAVAILABLE`。
- 组合回归（含真实 Kernel Host 集成测试、仲裁/控制/目标/关联/观察/prompt/决策链）：本评审亲跑 **385 passed**。
- 完整套件：证据内 `full_pytest.log` 记录 **1064 passed, 82 skipped, 2 failed**，两个失败为既有 `images/` 数量断言（本次未修改相关测试或目录）。
- 01B 真实 nominal（232 步、(-3.81,-19.20)、0.818 m）与 obstacle（47 步、x=-16.59）回归 PASS，与历史值一致。
- NAV-12A/B/C 边界：`nav_prompt.py` 改动为纯增量可选参数（默认空，历史 prompt 逐字节不变——diff 形状证实）；决策/验证/意图/仲裁/控制器/目标判定语义零改动；重决策输出的原始失败决策永不获得执行许可。

## 6. 发现的问题及严重程度

**BLOCKER：无。MAJOR：无。**

- **MINOR-1（标注歧义）**：`_redecision_history_note` 末段"本轮观察：frame_id={snapshot_frame}"（`carla_vln_navigate.py:811-816`）使用的是**世界快照帧号**（run3 第 2 轮为 183，制动 tick 后的世界帧），而同一 prompt 中 context_note 的"frame_id=175"是**图像帧号**——同名不同义，可能误导模型或审计者以为出现了新帧。缓解因素：同 prompt 明确声明"本请求仍使用同一张图像（frame_id=175）"，且同时给出图像 SHA 与位姿；静止校验用的是真实位姿/速度而非该标注。不影响功能与安全，建议后续统一命名（如 `world_snapshot_frame=`）。**不阻塞验收。**
- **NOTE-1**：报告"定向 320 passed"的分组未能逐文件复现（本评审等效组合 385 passed，覆盖其全部关键文件且全过）。
- **NOTE-2**：模型判断的渲染相关性已如实披露（同一 w8 场景在基线运行直接 RIGHT、在 run2/02 中冲突）；重决策不保证触发、也不保证模型必修正——报告 §12 已如实列出，本次两份冲突运行均成功修正属实测结果。
- **NOTE-3**：run2 的统计检查缺陷（已修复、原始证据保留、`check_recompute.json` 可核）。

## 7. 是否接受 `M1-VLN-CARLA-03A-EXEC`

**接受（ACCEPTED）。** 对核心问题的回答：**是——03A 通过受约束的同帧一次重决策真正改善了原先的路口冲突处理**（02 的 w8/w6 STRAIGHT 冲突在 run2/run3 中被真实模型重判为 RIGHT 并通过原有解析、验证、仲裁与执行门），**并且在不绕过既有安全边界的前提下完成了真实 CARLA 连续导航**（三段 Kernel 驱动共 12.947 m、最终 0.556 m `goal_reached`，原始失败决策零执行许可、零 Kernel 调用、零运动）。路线事实与视觉证据的语义区分在 prompt、模块文档与证据中一致维护；最终目标到达由未改动容差的既有判定逻辑产生。唯一遗留为一项非阻塞的帧号标注歧义（MINOR-1）。

评审到此停止：不实施修复，不规划 03B，不扩展至整体方案。
