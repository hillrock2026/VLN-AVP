# M1-VLN-CARLA-CAP-07B-02-REVIEW — 自主泊车 Skill 目标复核与入位许可独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-VLN-CARLA-CAP-07B-02-RESULT.md`（自报 **PASS — TARGET_VERIFICATION，决策 `ENTRY_AUTHORIZED`**）与 `docs/evidence/vln-carla-cap-07b-02/`（+ 两次此前尝试）
- 评审方式：只读 + 离线测试复跑与哈希复算。未修改任何文件、未运行车辆、未重启服务。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心主张全部由原始证据独立证实：两次真实 CARLA 观察的图像/请求/响应链完整且哈希复算吻合，两个视角存在真实几何差异，两次真实 Taichu 调用经严格闭集解析与确定性验证器，`ENTRY_AUTHORIZED` 的生成条件完整且有防复用/消费前校验，全程无车辆运动。备注为非阻塞的证据边界与两处轻微披露缺口（HTTP 状态字段未记录；run.log 开头两行 destroy ERROR 未在报告中提及）。

---

## 2. 评审范围与方法

只读检查：`src/vln/parking/autonomous.py`（全文关键段）、`src/vln/nav/target_verification.py`、`src/vln/vlm/verification_prompt.py`、`src/vln/vlm/server_client.py`（新增方法）、`scripts/carla_cap07b02_verify_target.py`（数据来源）；证据 `result.json`、`approach_state.json`、`verification.json`、`entry_authorization.json`、两份观察 JSON、4 张 PNG（sha256 复算）、`run.log`、两次尝试目录；测试 `tests/vln/test_autonomous_parking.py` 与全量回归。**未扩展到整体架构与其他任务。**

## 3. 核心验收矩阵

| 评审项 | 结论 | 证据 | 问题等级 |
|---|---|---|---|
| Skill 阶段状态机 | **PASS** | `autonomous.py:53-77` 阶段常量；`verify_target`（L530-693）按序检查 approach 完成→绑定匹配→停车安全→≥2 观察→逐观察拒绝→图像/视角去重→逐项标志，全过才 `TARGET_CONFIRMED`；`authorize_entry`（L727-791）**重新检查** stopped/collision 才发 `ENTRY_AUTHORIZED`，否则降级 `SAFE_STOP`——`TARGET_CONFIRMED` 与 `ENTRY_AUTHORIZED` 确实分离；`UNVERIFIED/REJECTED/SAFE_STOP` 为显式拒绝终态；构造 `EntryAuthorization` 的 `__post_init__` 强制 ENTRY_AUTHORIZED 必须有 target_confirmed+≥2 观察+≥2 不同哈希+三个标志全真——仅改状态字段无法伪造 | — |
| 目标身份连续性 | **PASS** | 五字段（cap07b-02/bay03/park_slot/park_entry + source_task_id=cap07b-01）在 approach_state、两观察 `projection.bay_id=bay03`、verification、authorization、result 中逐处一致；脚本经 `load_binding_artifact`（默认 `docs/evidence/cap07a/A/binding.json`）与 `approach_state_from_result`（cap07b-01-w4-4096）取数，**无硬编码目标**；`ApproachState.matches_binding` 校验绑定，不匹配即 `REJECTED`，无自动换 bay 路径 | — |
| 两次图像真实性 | **PASS** | 4 张 PNG 存在；raw/overlay sha256 本评审复算与记录**逐字节一致**（obs1 raw aee3e810…/overlay 0811378d…；obs2 raw 51cd86bc…/overlay d90211ad…）；两帧号不同（10754695/10754720）、相机 actor 不同（661/662） | — |
| 两个视角独立性 | **PASS（有边界）** | mount (-5,-1,1.6)/pitch -12/yaw -25 vs (-5,-0.2,2.0)/pitch -20/yaw -55；世界位姿差 0.80 m 位置、29.9° yaw、8.1° pitch、0.40 m 高度；**同一 bay03 多边形在两帧投影像素区显著不同**（x∈[394,895] vs [630,1217]）——真实几何差异，非轻微像素变化；两视角均 4 角全可见（`visible_corners=4`） | P2（双视角同一位姿区域，证据强度边界见 §4.1） |
| 图像与请求关联 | **PASS** | `model_response.request_image_sha256` 与**实际 overlay 文件复算哈希**相等（两条均验证）；`request_image_matches_overlay=true`；`request_body_sha256` 各异（7864f469…/ae0bdaf3…）——请求确用对应新图 | — |
| 真实 Taichu 调用 | **PASS（小缺口）** | 两响应 `server_response_id` 互异（chatcmpl-3192…/chatcmpl-e950…）且与报告一致；usage 1084/400 与 1084/604、reasoning 1374/2168 字符——两次独立生成；`finish_reason=stop`；`model_text` 完整保留；`generate_image_with_metadata` 与 `generate_image` 同一单次 POST 路径，无缓存/伪造路径（空输出在 CAP-07B-01 已证 fail-closed，本 parser 同族） | P3（`http_status` 字段未入元数据，成功由响应结构佐证） |
| Parser/Verifier | **PASS** | `verification_prompt` 四字段+Selected 全闭集（空闲/占用/无法确定、清晰/不清晰/无法确定、无/有/无法确定、充分/不足/无法确定）；occupancy/Selected **复用 CAP-07A parser**，boundary/occlusion/evidence 同式严格校验；缺字段/重复/越词表拒绝；规则文本对称（"只有…才写占用" vs "只有…才写空闲"），无诱导必然空闲；明示"无法确定不得当作空闲"；禁止坐标/车位号/JSON——自由文本无法绕过结构化字段 | — |
| 确定性授权逻辑 | **PASS** | §矩阵第一行的 verify 规则 + `authorize_entry` 二次停车/碰撞检查；速度阈值 **0.25 m/s** 代码证实（`approach.speed_mps >= 0.25`）；许可绑定两个观察 SHA；`authorization_id`=身份+决策+观察哈希+时间的 sha256 | — |
| 许可防复用 | **PASS** | `is_usable_by`（task/target/bay/slot/approach 五字段精确匹配）+ `is_current`（binding 状态、approach 阶段、观察哈希不变）；`require_entry_authorization` 抛 `EntryAuthorizationError`——**存在由调用方执行的消费前验证入口**，过期/错绑许可无法被消费；测试覆盖跨 task/bay 复用与证据/绑定/阶段变化后失效 | — |
| CARLA 安全边界 | **PASS（小缺口）** | `motion=null`、`kernel_executions=0`、`collision_events=[]`、终速 0.000、ego 位姿全程 `(-3.8943,-17.1788,-86.3512°)` 不变；approach_gate 0.571 m/5.180° stopped 与报告一致；`settings.before==after, restored=true`；`cleanup.destroy_errors=[], leftover_vln_actors=0`；无未披露运动 | P3（run.log 开头两行 `ERROR: failed to destroy actor 659/660`——连接期对前次尝试残留的清理回显，最终世界干净，报告"no destroy errors"仅指收尾记录，未提及此两行） |
| 新增测试 | **PASS** | `test_autonomous_parking.py` 独立复跑 **30 passed**（22 函数含参数化=30 项）；覆盖报告所列全部拒绝分支与反向条件（同 SHA/同视角签名/不可见/身份与实体不匹配/占用/空输出/解析失败/占用分歧/绑定不匹配/跨任务跨 bay 复用/证据缺失/证据绑定阶段变化/拒绝态不可入下一阶段/词表与装饰）——为行为断言而非常量检查 | — |
| 全量回归失败归因 | **PASS** | 独立复跑 **2 failed, 1253 passed, 3 skipped** 与报告逐字一致；两项失败为 `test_existing_repository_image_summary` 与 `test_the_four_repository_images_are_all_loadable`（`assert len(images)==4` vs 实际 12，多轮前评审已核实），与本任务改动（新增 parking/nav/vlm 模块）无代码/数据交集 | — |

## 4. 四个重点技术判断

### 4.1 双视角证据是否成立？

**成立（在本任务定义内），证据强度边界如下。** 两观察来自同一静止位姿的不同相机 mount/朝向——任务明确允许"调整观察朝向"。独立性由四层证据支撑：① 两 raw/overlay 哈希互异且经实际文件复算；② 相机世界位姿差 0.80 m/29.9°/8.1°（非仅元数据差异——同一 bay03 多边形在两帧的投影像素区域大范围错开，伪造元数据无法产生这种几何一致性）；③ 两次独立模型生成（不同 server id、不同 token/推理长度）；④ 两视角均 4 角全入画。**边界**：两个机位仍位于同一观察区域（距 bay ~10 m、视野重叠），照明/结构遮挡高度相关——"双观察一致"主要抑制随机观察误差，**不能排除两个视角共模的系统性模型误判**；弱于双车位位置勘查。此边界报告 §8 已部分声明（"weaker than a two-position survey"）。

### 4.2 目标身份验证的能力边界是否准确？

**实现正确，报告表述准确。** bay03 身份是**系统关联**：overlay 由绑定制品的 bay03 多边形投影（两观察 `projection.bay_id=bay03, slot_node_id=park_slot`），模型只回答高亮区域 A 的状态；`Selected: A` 在代码中被解释为"选择系统提供的候选"（`entity_bay_id` 取自系统投影而非模型输出），满足 CAP-07B-02 原始要求——**对绑定区域的视觉复核**。报告 §8 明确"模型不命名 bay03，不得描述为模型识别 bay id"——无误称。能力上这证明的是"模型对系统指定区域的视觉判断"，不是模型自主身份识别；两者未被混同。

### 4.3 `ENTRY_AUTHORIZED` 是否被正确生成？

**是。** 两次结果来自两张经验证不同的真实图像（§4.1）；parser/verifier 闭集严格（§矩阵）；确定性条件完整（≥2 观察、双 SHA 不同、双视角签名不同、身份/占用/证据全真、绑定五字段精确匹配、approach 有效、停车 <0.25 m/s、零碰撞、授权前二次复查）。**许可的准确语义**：*在既定契约下（立柱/护栏/挡车器/标线不计为车辆占用；仅单目 RGB，无深度/占用传感器），两个真实视角对绑定区域得出一致的"空闲+边界清晰+无遮挡+证据充分"判断，且车辆静止*——它**不**等于"物理空间绝对无障碍"（高亮区内存在结构性柱体/护栏为已知披露，模型按契约将其排除在占用之外）。许可绑定本任务/本 bay/两个观察哈希，跨任务/跨 bay 复用与证据变化后的消费均被 `require_entry_authorization` 阻断。

### 4.4 本任务是否可以关闭？

**可以。** 原始目标（接收绑定制品与已完成 Approach 状态→两个新近距离真实观察→真实 Taichu 复核→身份/占用/边界/证据验证→双观察一致性→条件全满足才生成任务绑定的 `ENTRY_AUTHORIZED`→不执行任何入位运动）的每一环均有直接证据；未发现绕过路径或数据矛盾。Alignment/Entry/Parking Arc 不属本任务范围，不构成拒绝理由。

## 5. 发现的问题

- **P0（安全/核心正确性）**：无。
- **P1（影响验收）**：无。
- **P2（非阻塞限制/证据边界）**：
  1. 双视角同一位姿区域、视野重叠——共模系统误差不被"一致性"抑制；弱于双位置勘查（报告已声明）。
  2. `ENTRY_AUTHORIZED` 基于单目 RGB 模型判断，无独立占用/深度传感；高亮区内结构性物体按 prompt 契约不计占用——许可以该契约的效力为上限（报告已声明）。
  3. 消费入口 `require_entry_authorization` 存在且被测试，但尚无真实后续阶段（entry）消费它——防复用目前是机制+单测层面。
- **P3（文档/措辞）**：
  1. `model_response` 元数据缺 `http_status` 字段（成功由 server_response_id/usage/finish 佐证，但低于此前各任务的证据标准）。
  2. `run.log` 开头两行 `ERROR: failed to destroy actor 659/660`（连接期清理前次尝试残留的回显；最终 `cleanup.destroy_errors=[]`、世界干净）未在报告中提及，"no destroy errors" 措辞只覆盖收尾记录。

## 6. 任务关闭建议

- **允许关闭 CAP-07B-02。**
- `ENTRY_AUTHORIZED` 的准确含义：见 §4.3——契约内双视角一致的入位**许可**制品（`permits_entry=true, executes_motion=false`），不是泊车执行、不是物理无障碍证明、不是生产安全认证。
- 关闭前**无需修复**任何问题；P3 两项建议在后续任务的证据记录中补齐（不要求本任务返工）。

## 7. 范围声明

本次评审仅针对 `M1-VLN-CARLA-CAP-07B-02-EXEC` 的实现、真实运行与证据，不构成对 VLN-AVP 整体架构、完整自主泊车 Skill、其他 CAP/NAV 任务或未来实施阶段（Alignment/Entry/Parking Arc/Autoware 等）的评审或规划。
