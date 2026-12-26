# M1-VLN-NAV-09 独立实施后复审报告（GLM-5.3）

评审对象：`docs/M1-VLN-NAV-09-RESULT.md` 及交付物（`src/vln/nav/` 四模块、
`pyproject.toml` 一行、三个新测试文件、`docs/M1-VLN-NAV-09-RAW.jsonl`）。

评审方式：只读源码逐行核查；对 RAW 记录做程序化核验（heading 算术、与 08A 记录的
字节一致性）；独立执行报告全部 10 条测试命令；以 grep/结构检查独立验证执行边界与
"无既有方向规则"的证据声明。门控未设，未发送真实模型请求，未触碰保护路径。

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

实施报告自评 `ACCEPTED_WITH_NOTES`；本评审**独立得出同一裁决**，非照单接受。核
心交付（解析→校验→适配三层、失败关闭、AgentIntent v1 不变、执行隔离、真实模型
冒烟）全部经独立核验成立；保留 NOTES 的原因是两项**已如实披露的固有限制**（映射
为模拟约定、身份字符串匹配无法消除 08A 锚定风险）与两条本评审新增的微观备注
（§8 N1/N2），均不阻断。

## 2. 评审范围与实际检查文件

检查：`src/vln/nav/{__init__,errors,visual_decision,adapter}.py`、
`tests/vln/{test_visual_decision,test_nav_adapter}.py`、
`tests/integration/test_vln_nav_09.py`（全文）、`docs/M1-VLN-NAV-09-RAW.jsonl`、
`docs/M1-VLN-NAV-08A-RAW.jsonl`（对照）、`pyproject.toml` diff、
`src/vln/intent/agent_intent.py`（权威验证器，沿用 06A 评审认知）、git status/diff。
未重新审查 08A 及更早里程碑；未触碰 `Agent-Kernel/`。

## 3. 方向映射契约的独立结论 — 与声明完全一致

- **数值/符号/归一化**（`adapter.py:78-84,155-162`）：
  `DIRECTION_HEADING_DELTA = {LEFT:+π/2, RIGHT:−π/2, STRAIGHT:0}`（MappingProxyType
  只读），`target.heading = normalize_heading(pose.heading + delta)`——使用
  `v1` 权威 `normalize_heading`。符号与 v1 冻结约定（CCW 正）自洽：左转加、右转减。
  RAW 实测核验：`normalize(0.25+π/2)=1.8207963267948966` 与 SMOKE-EXIT-LEFT 的
  payload 逐位一致；STRAIGHT 保持 0.25。
- **pose 原样传递**：`Target(x=pose.x, y=pose.y, …)`——无任何位移计算；有专门
  测试（`test_the_target_position_is_the_pose_position_because_none_is_computed`、
  `test_only_the_heading_depends_on_the_direction`）。
- **无默认 pose**：`to_agent_intent(directive, *, pose, intent_id)`——pose 为
  关键字**必填**，无默认值；缺失/类型错误 → `NavigationMappingError`
  （`test_a_missing_or_wrong_pose_is_refused` 参数化覆盖）。
- **模拟约定声明 pervasively**：模块 docstring（"simulation only … never
  evidence that a vehicle moved"）、常量注释、`VehiclePose` 文档、测试
  `test_the_delta_signs_follow_the_frozen_counter_clockwise_heading_convention`
  均明确区分"符号由约定推出、幅值是本层声明"。**无证据支持将其解释为真实运动学
  ——报告亦如此声明，未验证即未声称。**
- **证据基础独立复核**：grep 证实 `src/` 中（nav 包与 prompt 词表之外）无任何
  LEFT/RIGHT/AHEAD→坐标/航向规则；`DIRECTION_HEADING_DELTA` 是仓库中唯一映射。
- **AgentIntent v1 不变**：`src/vln/intent/` 零 diff（git 核实）；适配层只调用
  权威构造器，`intent_id` 违约原样抛出 `AgentIntentValidationError`
  （`test_an_invalid_intent_id_surfaces_as_the_authoritative_v1_error`）。

## 4. 解析、校验、类型边界与失败关闭 — 通过

**Layer 1（`parse_visual_decision`）**：六字段缺一/重复/空值各自拒绝；**重复字段
拒绝而非取首值**——且用 08A 真实的 U-ZONE-C 重复结论块作回归用例；markdown 装饰
与一至四步中文正文容忍度与 prompt 实际输出相符（有"字段标签确实出现在 prompt 中"
的防漂移测试）；非字符串/空白拒绝。字段从行首标签提取，正文中间提及不会误提取；
歧义一律失败关闭。

**Layer 2（`verify_visual_decision`）**：`Visible∈{是,否}`，`否`→
`TargetNotVisibleError`，词表外（如 `no`）→ `VisualDecisionValidationError`（两类
不混淆，有专门测试）；身份整词匹配（`050`≠`D50`、`1316`≠`316` 有参数化用例，
`出口` 可匹配 `出口 EXIT`）；`无法确定`、词表外 position/direction、
position↔direction 矛盾（AHEAD↔STRAIGHT 对应表）全部拒绝；词表从 `nav_prompt`
导入——解析器与 prompt 单一来源，不会漂移。**拒绝不翻译**（`右侧`/`no` 不映射），
与 M1-04B0 "避免第二套语义"一致。

**Layer 3 类型边界**：raw 文本/`VisualNavigationDecision`/任意其它类型传入
`to_agent_intent` 均被 `isinstance` 拒绝（参数化测试覆盖）。伪造的
`NavigationDirective`（普通冻结 dataclass，Python 可直接构造）在 layer 3 仍受
运行时约束：direction 必须在 delta 表内（词表外→`NavigationMappingError`）；
identity/position 对映射结果无语义作用。**"the type is the guarantee"是约定级
而非 Python 绝对保证**，但结合下游运行时检查满足任务要求的"足够运行时验证"
（详见 §8 N1）。

**错误族**：`NavigationDecisionError(AgentIntentError)`——与 `ModelOutputError`
同根，一个 `except AgentIntentError` 仍守护整个意图产出边界
（`test_every_refusal_is_catchable_at_the_intent_boundary` 参数化覆盖全部叶类）。
不存在部分有效结果：每条拒绝路径抛异常、无返回值。

## 5. 执行边界 — 通过

- 结构测试读取四个 nav 模块源码，出现
  `HostClient/run_parking_intent/run_parking_loop/build_request/subprocess` 即失败；
  我以 grep 独立复核：四个模块此类引用为 **0**。
- spy 为真实计数器：成功路径断言**恰好** (builds=1, request_builds=1, sent=1) 且
  payload 相等——非空断言；12 类失败输入（结构/不可见/身份/无法确定/矛盾/模型
  调用失败/无 pose）逐一断言 `assert_untouched()` 全零。构图把执行步骤放在三层
  之后 NAV-10 将使用的位置，"失败在执行前终止"由此可测。
- 三层区分保持：**09 意图从未提交 Host/Kernel**（报告 §12 明确"No"；C4 回归仅证明
  既有 parking.move 路径未坏，不冒充 09 意图被执行）。

## 6. 测试结果：报告记载 vs 本次独立复核

| 命令 | 报告 | 本次独立复核 |
|---|---|---|
| `pytest -q` | 679 passed, 114 skipped | **679 passed, 114 skipped** ✓ |
| `pytest tests/vln -q` | 615 passed | **615 passed** ✓ |
| `pytest tests/integration -q` | 64 passed, 114 skipped | **64 passed, 114 skipped** ✓ |
| kernel_host 回归（`VLN_KERNEL_HOST_EXE=…m1-04b-build/kernel_host`） | 103 passed, 75 skipped | **103 passed, 75 skipped** ✓ |
| `test_visual_decision.py` | 99 passed | **99 passed** ✓ |
| `test_nav_adapter.py` | 53 passed | **53 passed** ✓ |
| `test_vln_nav_09.py` | 23 passed, 4 skipped | **23 passed, 4 skipped** ✓ |
| 真实冒烟（门控） | 4 passed | 未运行（门控未设——按纪律不发送真实请求；以 RAW 只读核验替代） |
| `test_vln_nav_08a.py` | 18 passed, 19 skipped | **18 passed, 19 skipped** ✓ |
| pyflakes | exit 0 | **exit 0** ✓ |

覆盖核对（抽查断言而非只数数量）：缺失/重复/空字段（各 6 参数）、真实重复块回归、
身份不匹配三型（050/无法确定/真实邻居）、锚定声明不为其它目标放行、矛盾方向、
无 pose/错 pose/非法 pose 数值、非法 intent_id→权威 v1 错误、产出被既有
`parse_model_output`/`from_payload` 接受、RIGHT 离线 delta 规则有参数化用例、
全零 target 不可能出现、包注册（pyproject 一行）。**未发现"测试通过但未测真实
行为"的空洞断言。**

## 7. 真实模型证据的独立核查 — 与报告一致

- RAW 4 条记录结构完整（scene_id、target、prompt_sha256、image SHA、
  `wire_image_matches_file`、raw 全文、outcome 含 payload 或拒绝错误类）；3 条
  图像轮 wire-true，文本对照无图像字段（by design）。
- 两条成功的 heading 与 §4 公式逐位一致（§3 已核）；两条拒绝均为
  `TargetNotVisibleError` 且无 payload——与 08A 同场景记录一致。
- **可复现性声明独立证实**：三条图像轮 raw 与 08A RAW 对应记录（U-EXIT-LEFT/
  U-EXIT-AHEAD/N-P07-IMG01）**字节相同**，图像 SHA 相同——同 temperature=0 同
  prompt 的再测量，非新行为。
- 无裁剪/放大/旋转（图像 SHA 与 08A 原图记录一致即证）；无凭据/base64 载荷。
- 样本强度未被夸大：报告明示两条成功"只证明这两个样本的链路运行过"；正样本仅用
  08A 已认证的 upright EXIT 标识；12 轮 08A 离线回放中 5 条产出的意图被明确标注
  **不是** 5 次导航成功（3 条为 08A 拒绝认证的锚定案例），并有专门回归测试
  `test_the_chain_still_admits_the_two_anchored_claims_it_cannot_detect` 把该
  局限钉在测试里。

## 8. 发现的问题清单（按阻断性分级）

**阻断级：无。**

**非阻断微观备注（本评审新增，均不改变任何行为结论）：**

- **N1（文档措辞）** `adapter.py:53-55`："the \*type\* is the guarantee"在
  Python 中是约定级保证——`NavigationDirective` 可被刻意直接构造。实际上下游
  `isinstance` + delta 表查找已提供任务要求的足够运行时验证，且伪造者本可直接调
  用公开的 `AgentIntent`，适配层未增加任何越权面。建议 docstring 措辞降为
  "runtime-checked convention"，非必须。
- **N2（匹配微宽）** `visual_decision.py:217`：`identity_matches` 的后缀断言仅
  拦数字（`(?![0-9])`），`D50A` 会匹配 `D50`。无实测输出落入此缝，非可利用
  缺陷，记录备查。

**已披露的非阻断限制（报告如实声明，本评审确认与代码一致）：**

- 映射为模拟约定，不代表运动学/位移/可行轨迹（§3 已核）；
- 身份字符串相等不能证明模型真的读出身份（08A 锚定风险）；本层无法在带内检测，
  已由专门回归测试钉住；修复属 NAV-10/产品决策（每轮 target-free 二次调用或
  限定已证明可读的标识），不属于 09 范围；
- RIGHT 真实视觉正向、旋转地面编号、真实车辆运动学、Kernel 执行——四项均
  "未验证且未声称"，报告 §8 表与代码/测试一致，**不构成 09 失败条件**；
- 第 4 项声明的区分正确：RIGHT 的**离线映射规则**有单元测试（真实能力**未**验证），
  两者在报告中原话区分（"a unit test for RIGHT is not evidence that the model
  can see RIGHT"）。

## 9. 声明强度逐项核对（任务 §9 的 8 项）

1. 真实模型输出经三层链路转换——**证实**（RAW 4 条 + 12 轮回放回归）；
2. payload 被既有 v1 解析器接受——**证实**（测试 + RAW payload 结构）；
3. 拒绝路径不触执行边界——**证实**（12 类失败 × spy 全零）；
4. RIGHT 离线映射规则有单测——**证实**（参数化 delta 用例）；真实 RIGHT 视觉
   能力——**未验证且未声称**，区分正确；
5-8. RIGHT 真实正向 / 旋转编号 / 运动学 / Kernel 执行——**均未验证且均未声称**，
   与代码和证据一致。

## 10. 变更范围与工作区保护 — 与声明一致

git 足迹：tracked 修改恰 4 个文件——`pyproject.toml`（恰一行加 `"vln.nav"`）+
3 个 06A/07B 期既有未提交改动（未触碰、未误归）；`src/vln/intent|ipc|client`、
`runtime_host/`、`Agent-Kernel/` diff 为空；无 commit/push/add/reset。本评审全程
只读（本报告外零写入），未运行门控真实测试，未覆盖任何证据文件。

## 11. 最终验收建议

**接受 M1-VLN-NAV-09（`ACCEPTED_WITH_NOTES`）。** 三层适配真实、严格、失败关闭，
AgentIntent v1 与执行边界未被触碰，真实模型证据与结论强度精确匹配，未验证项如实
列为未验证。NAV-10 所需的最小接口（三纯函数 + 三值类型 + 必填 pose）已在报告 §9
交接清楚；映射约定的去留与 pose 来源是所有者的下一步决策，不属本次评审范围。

---

**评审纪律声明**：全程只读（仅新建本报告）；未修改生产代码/测试/提示词/历史报告/
RAW 证据；未执行任何破坏性 git 操作；未访问兄弟目录 Agent-Kernel；未启动/停止/
重配置模型服务；未发送真实模型请求（4 条门控冒烟以 RAW 只读核验替代）。
