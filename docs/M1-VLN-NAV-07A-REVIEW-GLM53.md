# M1-VLN-NAV-07A 独立实施后复审报告（GLM-5.3）

评审对象：`docs/M1-VLN-NAV-07A-RESULT.md` 及其对应改动（`src/vln/vlm/nav_prompt.py`、
`src/vln/vlm/__init__.py` 新增导出、`tests/vln/test_nav_prompt.py`、
`tests/integration/test_nav_prompt_experiment.py`）。

评审方式：只读源码与测试核查、独立执行全部声称的测试命令、对照 06A 遗留文件确认
无回归。评审期间 `VLN_ZDTAICHU_IMAGE_SMOKE` 与 `VLN_ZDTAICHU_NAV_EXPERIMENT` 均未
设置（已验证），未向真实模型服务发送任何请求。真实实验输出本身按报告采信，但产出
这些输出的机制（实验代码、分类器、线级验证）已逐行核实。

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

按三个层次分开裁决：

| 层次 | 裁决 | 依据 |
|---|---|---|
| 层次 1：Prompt engineering | **通过** | 模板回显与 `(0,0,0)` 两个 06A 失败模式在全部重建 variant 轮次中 0 出现；修复手段是结构性的（删除可复制 token），不是单纯文字压制 |
| 层次 2：Visual navigation reasoning | **部分通过** | ABSTENTION variant 产生真实的按图差异化的导航判断（正确引用 C/A 立柱字母并正确判定 P07 不可见）；但 STRICT 的 `{}` 与无图对照相同，不构成图像条件化证据；仍存在坐标幻觉与视觉细节误读 |
| 层次 3：Structured executable intent | **未达成（非 07A 阻断项）** | 0/14 重建轮次产出 contract-valid intent——在四张图均无 P07 的前提下，这是诚实结果；根因是 `AgentIntent` v1 无法表达"目标不可见"，属后续契约决策，报告对此定性准确 |

07A 的任务目标是"用最小 prompt / decoding 修改解决模板回显与 `(0,0,0)`"。
该目标已达成；"可靠坐标导航"从未是 07A 的验收条件。

## 2. 07A 原始问题是否解决

### A. Template Echo — `PASS`

- 机制核实：`nav_prompt.py` 三个重建 variant（`_detemplated`/`_abstention`/`_strict`）
  中不存在 `<字符串>`、`<数值>`、任何尖括号 token、任何花括号或采样 JSON 值——字段
  语义全部改为散文描述（`_CONTRACT_RULES`，`nav_prompt.py:113-123`）。这是**结构性
  消除**（模型无从复制），anti-copy 文字规则只是第二道防线。
- 单元测试从反向锁定：`test_nav_prompt.py:41-52` 断言重建 variant 不含 `<`、`>`、
  `{`、`}`、`"x":0`、`(0,0,0)` 等一切可复制标记。
- 实验分类器 `template_echo`（`test_nav_prompt_experiment.py:252-254`，正则加
  `字符串`/`数值` 关键词）在全部重建轮次报告 0 命中；报告引用的逐字输出中确实无
  占位符回显。
- 残余风险已被如实披露：任何被点名的输出串仍可能被回显（试点中的 `空字符串`、
  thinking 模式下的 `(空回答)`）——措辞已规避大部分，但该风险无法仅靠措辞根除。
  两例均失败关闭，无目标编造。

### B. `(0,0,0)` 默认目标 — `PASS`（仅指该失败模式的消除）

- 全部重建轮次（含 detemplated×4、abstention×2、strict×4、thinking×4）中
  `all_zero_target` 0 命中；唯一非零坐标 `(2.1, 4.3, 19)`（detemplated IMG-02）是
  **新的编造**而非成功（见 §5）。
- 必须明确的限定：STRICT 对全零坐标有明文禁令（"不得输出 x、y、heading 全为零的
  坐标"，`nav_prompt.py:168`），其 `(0,0,0)` 消失**部分依赖文字规则压制**；且其
  `{}` 输出与无图对照一致（见 §3），说明 STRICT 是"拒绝作答"而非"更好导航"。
  因此本项 PASS 的准确含义是"原始特定失败模式已消除"，**不**代表模型已能可靠生成
  导航坐标——后者无任何证据，报告 §9 的措辞与此一致。

## 3. 真实图像条件化证据 — `PARTIAL`

分证据源独立判断：

| 证据源 | 是否支持图像条件化 | 分析 |
|---|---|---|
| grounding probe（IMG-01→C，IMG-02→A，无图→A） | 支持 | 延续 06A 已验证结论；IMG-01 的 C 与无图对照 A 不同，答案只能来自像素 |
| ABSTENTION variant 两轮 | **最强正向证据** | 同一指令下两图输出**不同的**视觉证据（IMG-01：C 立柱＋左侧蓝色 EXIT＋直行/交叉箭头＋挡车器；IMG-02：A 立柱＋右侧车位排＋护栏），且均正确完成"核对目标→P07 未出现→无法确定"的判断链。措辞无共享模板，不可能是回显 |
| STRICT 四轮 `{}` | **不支持** | 无图文本对照同样返回 `{}`（报告 §5 B 明确承认）。`{}` 是该 prompt 下模型的"拒答默认值"，不是"看图后判定目标不存在"。报告未将 `{}` 误读为推理成功，定性正确 |
| detemplated 三轮 `{}` | 不支持 | 同上，仅 2 completion tokens，无证据内容 |

结论：**图像条件化的导航判断在 ABSTENTION variant 上成立**（2/2 轮次引用真实
按图差异证据并给出正确的"目标不可见"判断）；STRICT/DETEMPLATED 的 `{}` 只能证明
"不再乱输出"，不能证明"看懂了图"。二者在报告中被正确区分。

## 4. Prompt Variant 结果判断

- **BASELINE**：逐字保留 06A 原文（`nav_prompt.py:92-100`），仅作对照、非默认值，
  单元测试断言其包含原占位符（`test_nav_prompt.py:36-38`）。实验设计正确。
- **DETEMPLATED**：最小修正（同契约形状、去模板、加防复制/防编造规则）。结果
  3/4 拒答、1/4 编造坐标——证明仅去模板不足以获得可靠行为，本身是有价值的
  消融结论。
- **ABSTENTION**：**当前最有价值的 variant**。不输出 JSON（模块 docstring 与单元
  测试均明示它不是契约 prompt），以四步散文给出基于图像的判断；是唯一展示真实
  图像条件化导航推理的 variant。其输出无法通过 `parse_model_output` 是设计使然
  （prose），不是缺陷。
- **STRICT**：最保守形式。消除了回显与全零坐标，但方式接近"规则压制"——无图
  对照同样 `{}`，模型在 prompt 强约束下整体拒答。可作为防编造的兜底，不能当作
  导航能力改善的证据。
- 四 variant 的实验意义（对照—最小修正—判断式—最保守）清晰，非冗余代码。

thinking 消融（4 轮）：记录准确（STRICT+thinking IMG-01 回显 `(空回答)`、IMG-02
空串；ABSTENTION+thinking 两轮均在 512 token 处截断）。仅两点记录性备注：该消融
同时改了 `enable_thinking` 与 `max_new_tokens`（320→512，报告已披露）；thinking
在当前预算下不可用，更大预算属后续实验——不构成 07A 阻断项。

## 5. 幻觉与视觉精度问题 — 存在，但不阻断"prompt 已改善"的判断

1. **坐标幻觉**：detemplated IMG-02 的 `(2.1, 4.3, 19)` 是编造——四张图均无 P07
   标识（06A 经放大裁剪逐图确认），任何针对 P07 的坐标都无依据；`heading=19` 若
   进入契约会 被归一化（`agent_intent.py:102-109`）而非拒绝，报告对此的提示
   （"contract checks syntax, not plausibility"）准确且重要。该值未通过解析
   （```json 围栏），失败关闭。结论：detemplated 不是解决方案，报告判定正确。
2. **视觉细节误读**：ABSTENTION IMG-02 将实际可读的 `D65` 读成 `065/066/067`、将
   蓝色 EXIT 标识说成红色。这属于当前模型视觉精度限制（D→0 形近混淆、颜色误判），
   不是 prompt 代码缺陷——核心判断（存在车位编号但无 P07→无法确定）仍然正确。
   不得据此要求 07A 解决视觉识别精度问题。
3. 判断：prompt 仍有一处轻微措辞张力（`_detemplated` 规则 3 "不得复制本指令中的
   任何文字作为字段值" 与 `_CONTRACT_RULES` "intent_id：字符串常量 p07-visual-nav"
   字面上冲突；实践中无轮次回显该常量），属措辞级备注，不构成严重 prompt 缺陷。

## 6. 自动化测试 — 全部独立复现

解释器 `/home/gaosong/anaconda3/bin/python`（3.13.5，pytest 8.3.4），仓库根目录：

| 命令 | 我的独立结果 | 报告声称 |
|---|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **31 passed** | 31 passed ✓ |
| `pytest tests/vln/test_nav_prompt.py tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **130 passed** | 130 passed ✓ |
| `pytest -q` | **459 passed, 64 skipped** | 459 passed, 64 skipped ✓ |
| `pytest tests/integration/test_taichu_image_smoke.py tests/integration/test_nav_prompt_experiment.py -q`（门控未设） | **24 skipped** | 24 skipped ✓ |

覆盖核查：无占位符（3 variant × 逐 token）、无可复制采样值、anti-copy 规则、
anti-fabrication 规则、visual-evidence 要求、target-visible-before-claim、字面
`intent_id` 且仅出现一次、image-first 消息形状未变、grounding prompt 与 06A 逐字
一致（已 grep 核对）、unknown variant 拒绝、空白参数拒绝、模块不引入模型栈/客户端
层——均有对应断言，无重要缺失。428→459（+31）与 45→64（+19 个门控轮次：矩阵 16
＋ grounding 2 ＋ 文本对照 1）账目吻合。

一处记录性备注：报告 §1/§5 中 "0/6"、"0/12"、"21 requests" 的分母口径松散
（矩阵重建轮次为 14；文本对照测试含 2 次 POST，全量实发 POST 应为 20 而非 19）。
分子为 0 的实质结论与全部逐字输出一致，不受影响，但数字口径宜在后继报告中收紧。

## 7. 代码范围与回归 — `PASS`

- 改动清单核实：新增 `nav_prompt.py`（纯文本模块，无 `vln.ipc`/`vln.client`/
  `AgentIntent` 引用，grep 核实）＋ `__init__.py` 导出 ＋ 2 个测试文件。 tracked
  文件 diff 仅含 06A 已有改动（`server_client.py` 63 行、`test_server_client.py`
  256 行、`__init__.py` 27 行＝06A 的 18 行＋07A 的 9 行导出）。
- `src/vln/intent/` 零 diff——契约、parser、`LoopStopReason` 均未触碰。
- `tests/integration/test_taichu_image_smoke.py` 未被修改（mtime 21:50:53 早于
  07A 文件 22:17:35，06A 的 INSTRUCTION 原样保留作为冻结对照）。
- `server_client.py`/`image_input.py` 与 06A 评审时内容一致（本轮重新核查）。
- `Agent-Kernel/` 无改动；新文件无凭据；无依赖安装；无提交/推送。
- 06A 全部测试仍通过（含于 459 中）；图像消息形状与 grounding prompt 均有显式
  非回归断言。

## 8. 是否存在阻断项 — 无

- 模板回显：结构性消除，测试锁定；
- `(0,0,0)`：失败模式消除（STRICT 部分依赖明文禁令，已如实标注）；
- 幻觉与视觉误读：存在但属模型能力边界，报告已如实披露且未误导性包装；
- AgentIntent v1 无法表达 abstention：07A 明确的已知边界，非本次验收条件；
- thinking 截断：需更大 token 预算的后续实验，非阻断项。

无必须修复的工程问题。两条非阻断备注：(1) 报告中的轮次计数口径松散（§6）；
(2) `_detemplated` 规则 3 与字面 `intent_id` 常量的措辞张力（§5.3）。

## 9. 最终结论

对 §十四 的逐项回答：

- **A. 模板回显消除：PASS**（结构性删除可复制 token，全部重建轮次 0 回显）；
- **B. `(0,0,0)` 默认目标消除：PASS**（仅指该失败模式；不等于可靠坐标生成）；
- **C. 图像条件化导航判断：PARTIAL**（ABSTENTION 2/2 成立；STRICT/DETEMPLATED
  的 `{}` 不算证据；grounding probe 支持基础感知）；
- **D. 明显导航幻觉：仍存在**（detemplated IMG-02 编造坐标；ABSTENTION IMG-02
  细节误读）——非 prompt 代码缺陷；
- **E. 最小范围：PASS**（一个纯文本模块＋导出＋测试，无客户端/契约/Kernel 改动）；
- **F. 回归：PASS**（06A 套件、消息形状、grounding prompt 全部无回归）；
- **G. 裁决：`ACCEPTED_WITH_NOTES`**。

**总括**：DeepSeek 用最小的 prompt/decoding 修改，真实地消除了 06A 的模板回显与
`(0,0,0)` 默认目标两个原始失败模式，并通过 ABSTENTION variant 获得了初步的、真实
的图像条件化导航判断证据（正确指出各图不同的视觉证据并判定 P07 不可见）。同时：
STRICT 的 `{}` 属规则压制而非推理、坐标幻觉在去模板后仍会出现、视觉细节精度有限、
真实可执行的导航意图尚未建立（且在当前图片集与 v1 契约下不可能建立）。这些边界
在实施报告中均被如实陈述，无粉饰。
