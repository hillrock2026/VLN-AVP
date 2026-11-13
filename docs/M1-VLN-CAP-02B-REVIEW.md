# M1-VLN-CAP-02B-REVIEW — 独立实施后评审（GLM-5.3）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CAP-02B-RESULT.md`（自报 `PARTIAL`）及 `docs/evidence/vln-carla-cap-02b/`
- 评审方式：只读。未修改任何代码、测试、配置、证据或文档；未运行新的 CARLA 运动任务；未重启服务；未提交推送。

---

## 1. 最终裁决

**ACCEPTED**（仅就 CAP-02B 的局部修复与报告质量；**端到端 `w6→bay11` 泊车未完成**，这一事实必须保留）。

裁决含义：CAP-01 A 原始 `RIGHT/STRAIGHT` 矛盾的根因定位与最小修复有充分证据支持；`w7` 的路线不兼容与安全拒绝被准确报告；未放宽任何安全机制；报告自报 `PARTIAL` 诚实且与原始证据一致。

---

## 2. 评审范围与证据

**仓库状态**：`main` @ `2d88614bff8ccef2897b8178bf30a2835166c8b0`，与报告声明一致，无新提交。本任务修改的已跟踪文件：`src/vln/vlm/nav_prompt.py`、`tests/vln/test_nav_prompt.py`、`tests/vln/test_visual_decision.py`（git status 核实）；`scripts/carla_vln_navigate.py`、`src/vln/carla/route_redecision.py`、`tests/vln/test_carla_route_redecision.py` 为未跟踪文件，以 `code_change.txt` 记录的 sha256 核对。

**实际检查的材料**：

- 源码：`nav_prompt.py` 全量 git diff 与全文（`_target_direction`/`build_nav_prompt`）；`visual_decision.py` 的 `POSITION_TO_DIRECTION` 与矛盾检查（该文件不在修改列表，相对 HEAD 未变）；`route_redecision.py` 重决策 prompt 构建（L470-530）；`carla_vln_navigate.py` 的 `_prompt_for`（L983-997）与仲裁调用（L3217-3233，含 `excluded_nodes=other_parking_goals`）。
- 测试：两个修改测试文件的完整 diff；`test_carla_route_redecision.py` 的 prompt 断言；`test_nav_prompt.py` 既有字节级金样测试（L265、L386）。
- 运行证据：`A_fixed_w6_bay11/result.json` 逐轮（模型请求/原始输出/解析/仲裁/执行/重决策/Kernel）、`kernel_bridge_transactions.jsonl`、控制台日志、`run_summary.txt`、`repro_commands.txt`、`code_change.txt`；4 个诊断探针 JSON。
- 历史证据：`docs/evidence/vln-carla-cap-01/A_w6_bay11/result.json`（R1 原始失败）。
- 独立验证：六个文件 sha256 复算；探针 prompt 哈希与 CAP-01 A 记录哈希比对；真实停车图上独立复算 w6/w7 三条边方向、可达性（含 `other_parking_goals` 剪枝语义）；独立复跑三组测试。

**未能独立验证项**（均非阻塞，见 §7）：`scripts/`、`route_redecision.py` 等未跟踪文件"除声明外未改"无法用 git diff 直接对比；w7 帧图像的目视确认（图像分析服务调用失败）。

---

## 3. 根因与局部修复

**根因成立——由字节级证据支持，非事后推断。**

1. **原 prompt 语义**：第三步定义 `Relative position` 为"以当前视角看，目标位于画面的左侧、右侧还是前方"；第四步定义 `Next direction` 为"下一步离散导航方向"。二者语义不同，但严格验证器经 `POSITION_TO_DIRECTION`（`LEFT→LEFT`、`RIGHT→RIGHT`、`AHEAD→STRAIGHT`，`visual_decision.py:104,344`）强制两字段对应，`RIGHT/STRAIGHT` 必然被拒（错误串与 CAP-01 A 记录逐字一致）。CAP-01 A 的 R1 原始输出第四步明说"从当前通道直行可接近 B1 区域，因此选择 STRAIGHT"——模型把"接近目标的总体方向"当成了 `Next direction`，语义混淆有原始文本直接支持。
2. **同帧同模型对照实验成立**：`diagnostics/prompt_probe.json` 的 "original" prompt sha256 `5c5d11bc…d986` 与 CAP-01 A R1 记录的 `prompt_sha256` **逐字节一致**（本评审复算哈希确认记录自洽），状态行同为 `x=-5.099, y=-9.901, yaw=-49.420°`；其输出复现 `RIGHT/STRAIGHT` 且推理文本与历史输出逐字吻合。仅增加字段语义说明的变体（prompt 长 1503 vs 1327）输出 `RIGHT/RIGHT`，第四步变为"由于 B1 在右侧，且通道允许右转进入该区域，下一步适合向右转"；加路线事实变体同样 `RIGHT/RIGHT`。"prompt 语义不清是直接原因"由此对照成立。
3. **修复实现**：`clarify_decision_fields` 为可选参数、默认 `False`（`build_nav_prompt` 签名与 `if type(...) is not bool: raise` 校验核实）。默认关闭时 `clarify_block=""`，拼接空串使历史 prompt 字节不变；既有金样测试（"07B's prompt must stay byte-identical"、"Historical 07B/07C/08A/11C prompts must remain byte-identical"）在本任务后仍通过（本评审复跑确认）。新增语义文本为通用规则，未出现 `w6`、`bay11` 或固定方向硬编码。
4. **生产路径**：`_prompt_for`（`carla_vln_navigate.py:994`）与重决策 prompt（`route_redecision.py:508`）均启用 `clarify_decision_fields=True`；重决策测试在真实构建产物 `result.prompt` 上断言含"补充规则（字段语义）"与"当前决策点应执行的下一段可行驶路线方向"，测的是生产构建路径而非孤立函数。
5. **严格解析未动**：`visual_decision.py` 不在修改集；新增回归测试 `test_cap01_a_right_position_straight_direction_is_still_refused` 及参数化矛盾用例（含 `("RIGHT","STRAIGHT")`）确认旧矛盾仍被拒。非布尔参数拒绝有测试覆盖。
6. **语义与契约一致性**（任务要求评估项）：报告所述"position=画面位置、direction=当前决策点下一段路线方向"与 clarify 文本、仲裁的边末切向方向分类定义一致。需要指出：解析层仍强制两字段双射，即运行契约仍等价于"下一段方向须与目标可视方位同类"；clarify 只改变模型行为，未改变该契约。这解释了为何 w7 处"目标在前方、路线需右转"仍无法通过解析层表达——报告已将 w7 列为未解决的另一层问题，此观察不构成对本次修复的否定。

**工作树保护**：`nav_prompt.py` 的 git diff 同时包含既有 `route_context/context_note` 改动（完整存在，含 route_block/route_rule/校验逻辑）与本任务新增的 `clarify_decision_fields` 行，二者共存，未见覆盖或回滚。

---

## 4. 真实闭环核验

Run：`carla-cap02b-A-fixed-w6-bay11-carpark_parking-20261029T015527Z`，meta 核实 `carpark_parking`/`UndergroundCarPark`、起点 `w6`、目标 `bay11_slot`、`segment_nodes_per_round=1`、thinking-off。

**R1（成功段）——证据闭合。**
- 真实模型：`ZDTaichu5.0-9B`、HTTP 200、`image_sha256_matches_frame=True`、独立 server_id、token 1599/215。
- 原始输出 `RIGHT/RIGHT`，解析 `success`；仲裁匹配 `w6`（位姿 `-5.099,-9.901,-49.42°`，与 CAP-01 A 起点、《修复前探针》一致），候选 `w7=RIGHT(-14.02°, 可达)`、`bypass_r1=RIGHT(不可达)`、`w5=BEHIND`，选中 `w6→w7`，`RIGHT at -14.015 deg`——本评审在真实图上独立复算得 `-14.015°`，一致。
- Kernel `parking.move` 授权且 `completed`（`kernel_bridge_transactions.jsonl` 恰 1 条，与 result.json 内嵌记录、控制台一致）；`moved_m=1.4277370206028848` 在执行记录与 Kernel 事务中逐位一致，前后状态 `(-5.099,-9.901)→(-4.687,-11.268)` 与位移量吻合（报告"约 1.428 m"成立）。

**R2（拒绝段）——证据闭合。**
- 真实模型输出 `AHEAD/STRAIGHT`（token 2142/56，独立 server_id），解析通过（内部一致），Evidence 为"前方通道尽头立柱上清晰可见B1标识"。
- 仲裁匹配 `w7`（0.651 m）；候选：`bay11_turn=RIGHT(-114.7°, 可达)`、`w6=BEHIND(不可达)`、`w8=RIGHT(-18.08°, 不可达)` → 无 STRAIGHT 兼容边 → `no_compatible_route`。
- 本评审独立复算（含场景对其他泊车目标的 `excluded_nodes={'park_slot'}` 剪枝）：`w7→bay11_turn` 相对 `-114.698°` RIGHT 可达、`w7→w8` 相对 `-18.079°` 不可达、`w7→w6` BEHIND——与报告三条边事实逐项一致。注：若不加该剪枝，`w8` 可经环路回到 `w7`，本评审已确认运行记录的"不可达"来自场景化的正确剪枝，非数据错误。
- 同帧重决策 `attempted=true`，仍 `AHEAD/STRAIGHT`，`arbitration_refused`；R2 无执行、无 Kernel 事务（jsonl 仅 1 条）。

**终态——与报告一致。** `final_state (-4.687,-11.268,-64.49°,speed 0)` 车辆静止；`final_goal_evaluation: not_reached`，距离 `6.848 m`、航向误差 `115.510°`；`parking_verdict.ok=false`，未通过项为 `position_inside_tolerance/heading_aligned/footprint_inside_bay/no_unresolved_safety_stop/kernel_execution_completed`（与报告列举一致，`safety_stop_reason='parking_phase_not_reached'`）；`collision_events=[]`、`collision_count=0`。**泊车判定明确失败，不能解释为已完成泊车；报告如实报告 `PARTIAL`。**

**w7 探针**：`w7_redecision_probe`（with/without clarify 均 `AHEAD/STRAIGHT`）、`w7_route_constraint_probe` 与 `w7_disambiguation_probe`（base/base+constraint/clarify+constraint 等全部变体输出 `STRAIGHT`）支持"真实模型在当前帧证据下仍未解决目标消歧"这一有限结论。报告正确地未把这些无运动诊断当作闭环证据。

**时间与配置**：轮次时间戳连续（01:55:29→01:55:43），run_id 与目录/meta 无混用；`--rounds 4` 与 CAP-01 A 的 `--rounds 3` 差异已在报告 §4.1 与 `repro_commands.txt` 双处披露，失败发生在第 2 轮（`attempted_rounds=2`），未触及轮次上限，不影响失败层级判断。

---

## 5. 安全链核验

- **严格解析**：未放宽。`RIGHT/STRAIGHT` 仍被拒（新增回归测试 + 复跑通过）；R2 的 `AHEAD/STRAIGHT` 因内部一致而通过解析，失败发生在仲裁层——各层职责正确。
- **路线仲裁**：完整生效。R2 `no_compatible_route` 拒绝，无任何"把 STRAIGHT 改写成 RIGHT"或跳过仲裁的迹象；报告明确拒绝以硬编码方向换取成功。
- **Kernel 授权**：唯一运动段（R1）经 `parking.move` 授权并 `completed`；拒绝轮无授权、无执行事务——拒绝发生在授权之前。
- **安全停止与碰撞**：拒绝后车辆 `speed=0` 保持原位，0 碰撞三处一致（`collision_events`、判定 `collision_count`、`no_collision=true`）。
- **改动范围**：六个文件哈希与 `code_change.txt` 逐字一致；`POSITION_TO_DIRECTION`、AgentIntent v1、仲裁规则、Kernel 授权、安全预检、停车判定、`segment_nodes`/`enable_thinking` 默认值均未见修改（`visual_decision.py` 相对 HEAD 零改动；仲裁模块哈希与 CAP-02A 评审时相同文件状态的因果链一致）。无 commit/push（git log 核实无新提交）。

---

## 6. 测试核验

本评审独立复跑，与报告**逐字一致**：

- `test_nav_prompt.py + test_visual_decision.py + test_carla_route_redecision.py`：**218 passed**
- 六个导航执行/离线回归文件：**183 passed**
- 全量 `tests/vln`：**2 failed, 1102 passed, 3 skipped**

两个失败与 CAP-02A 评审时相同：`test_existing_repository_image_summary` 与 `test_the_four_repository_images_are_all_loadable`，均为对 `images/` 目录 `assert len(images) == 4` 的既有数量断言（当前实际 12 张，含 10 月 17 日加入的 8 张微信图片），与本任务改动（prompt 语义参数）无代码或数据交集。**既有失败，非本次引入，不据此判负；也不将整套测试描述为全绿。**

关键回归行为核验：默认 prompt 字节不变（金样测试）、`RIGHT/STRAIGHT` 仍拒（新回归用例）、重决策 prompt 含字段语义说明（生产构建路径断言）、其他 variant 不受影响、非布尔参数拒绝——全部有测试且通过。

---

## 7. 问题分级

**阻塞项：无。**

非阻塞备注：

1. **诊断探针的元数据不全**：`prompt_probe.json` 等只记录 prompt 文本/sha/输出，未记录 server_response_id、图像哈希与时间戳；"同帧同模型"由 prompt sha 与 CAP-01 A 记录逐字节一致、输出与历史逐字吻合佐证，且真实运行 R1 提供了更强的独立闭环证据。不影响结论。
2. **w7 帧图像未完成独立目视确认**：本评审尝试读取/分析该 PNG，图像分析服务报错（图片输入解析错误）。"多 B1 标识"主张由模型在 R2、重决策与全部探针中一致的观察自述（前方立柱 B1 + 右侧立柱 B1）及 bay11 需右转的路线事实间接支撑。不推翻"w7 属视觉目标歧义"的定性。
3. **未跟踪文件的改动范围依赖哈希声明**：`scripts/carla_vln_navigate.py`、`route_redecision.py` 等无法 git diff 对比历史；本评审以 `code_change.txt` 六文件哈希复算一致 + 运行行为与 CAP-01/02A 链路一致作旁证。与既往任务相同的工作树限制。
4. **契约层观察**：严格解析仍强制 `Relative position` 与 `Next direction` 双射，"画面位置"与"下一段路线方向"在解析层仍被等同；clarify 改变模型行为而未改契约。这正是 w7 残留失败的机理成分之一，报告已将 w7 列为未解决、未以放宽解析换取成功。按任务边界，本评审不就此提出架构改动要求。
5. **覆盖范围**：仅验证 `w6→bay11` 单组合、单次运行；prompt 修复未证明跨场景泛化——报告 §1.2/§6 已如实声明。

**报告准确性核实**：闭环未完成、单场景、无泛化证明、`--rounds 4` 差异、无 commit/push/重启/兄弟仓库改动——均已在报告中如实披露，与原始证据一致。

---

## 8. 结论边界

- **局部修复：验收通过（ACCEPTED）。** CAP-01 A 的 `RIGHT/STRAIGHT` 矛盾根因（prompt 对 `Next direction` 语义说明不足）有同帧同模型的对照实验与字节级 prompt 哈希支撑；最小修复（可选 `clarify_decision_fields`，默认关闭、历史字节不变）在真实 CARLA 首轮得到验证：真实模型输出 `RIGHT/RIGHT` → 严格解析通过 → 仲裁选中 `w6→w7` → Kernel 授权执行 1.428 m。严格解析与全部安全机制未放宽。
- **端到端泊车：未完成（保留事实）。** 第二轮 `w7` 处模型坚持 `AHEAD/STRAIGHT` 而唯一可达 bay11 的边为 `RIGHT`，仲裁拒绝、重决策仍拒、车辆安全停止，`parking_verdict.ok=false`。这是与 w6 字段语义无关的另一层问题（多 B1 目标歧义与路线可行性冲突），报告将其准确区分为"已修复"/"未解决"，`PARTIAL` 自报成立。
- 本评审到 CAP-02B 为止，不涉及后续任务或整体规划。
