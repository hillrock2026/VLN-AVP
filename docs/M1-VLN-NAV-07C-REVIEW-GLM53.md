# M1-VLN-NAV-07C 独立实施后复审报告（GLM-5.3）

评审对象：`docs/M1-VLN-NAV-07C-RESULT.md` 及其对应改动（`src/vln/vlm/nav_prompt.py`
的 `target_kind`/`target_note`、`tests/vln/test_nav_prompt.py` +7 例、新增
`tests/integration/test_vln_nav_07c.py`）。

评审方式：只读源码核查；**独立复现蓝色标识 HSV blob 清单**；对"默认 prompt 与 07B
字节一致"的声称做**程序化逐字节 diff**；独立执行全部五组测试。门控
（`VLN_ZDTAICHU_NAV_07C` 等）均未设置（已验证），评审未发送任何真实请求；真实模型
输出按报告采信，产出机制已逐行核实。

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

核心实验真实成立、GT 全部独立核实、主要结论有据；但存在一项**报告与测试的实事性
不一致**（"byte-for-byte 与 07B 一致"不成立，§7）以及两处因果措辞略强（§4），
均不翻转任何结论，故不阻断验收。

## 2. 07C 任务目标是否完成

完成。07C 的问题——"原生未放大图像上，模型能否识别原生可读目标并给出正确离散
方向"——得到了有证据的回答：**upright 目标可以（2/2，可复核证据，3 次重复稳定），
旋转 180° 的地面车位编号不可以（native 0/2，加旋转提示仍 0/2）**，并把瓶颈从
"猜测"变成了"测量"（梯子实验）。`PARTIAL` 定级准确。

## 3. Native target detection 证据 — 成立

- **输入确为原生图**：6 个场景全部使用 `images/` 原文件，无 crop、无 upscale
  （runner 核实：`_round` 直接 `load_image_part(原图)`；每轮断言线级 SHA-256 与文件
  一致、恰一次 POST）。梯子图是唯一合成输入，且在代码与报告中均明确标注为
  synthetic diagnostic、非停车场景、非主要结果。
- **GT 独立核实**（我的 HSV blob 复现 + 07B 评审已做的像素核查）：
  - NL-01 出口牌：我测 **156×138 px @ x 0-7%**，报告 153×132 @ x 0-7% —— 吻合，
    LEFT 成立；
  - NL-02 出口牌：我测 **88×34 px @ x 51-55%**，报告 89×31 @ x 51-55% —— 吻合，
    AHEAD 成立（模型 Evidence"正前方略偏右"与 51-55% 的像素位置一致）；
  - NB-01 `316`、NB-02 `D50`：07B 评审中已独立确认存在于声称位置；
  - NH-01/NH-02 无 P07：07B 评审已确认（IMG-01 地面无任何编号；IMG-03 仅 D0x）。
- **正向证据是强证据**：文本对照返回默认拒答，故 `Visible: 是` + 具体到颜色/文字/
  位置的 Evidence 不可能出自默认；NL-01 3 次采样 byte-identical。

小注：报告 §1 的 blob 清单中 IMG-02 行（46×52 @ 43-45%）与我的宽 HSV 范围复现
（最大蓝绿 blob 为 x 69-77% 的青色 A 区立柱）不一致——属掩码参数差异，不影响任何
场景选择结论（IMG-02/03 的牌未入选本就是定论），仅记录。

## 4. Rotation hypothesis 证据强度 — 支持为主要瓶颈假说，非完全确立的因果结论

**梯子实验直接证明的事实**（同 prompt、同字形、同尺寸、同画幅的受控对照）：
- 旋转 180° 的 `D50` 在 30/60/120/240 px 全部被误读（050/50/050/050）——单纯放大
  不解决该旋转字形的问题；
- upright 60 px 正确读出 `D50`；
- 梯子 prompt 只要求"读出图中数字"，不含目标名，**无法被名称锚定**——对照干净。

**不能过度推出的结论**（报告措辞需收敛之处）：
- "the blocker is text-orientation invariance"与 §9 表"Text orientation: confirmed"
  略强。理由：(a) **upright 240 px 也被读成 `50`**（丢 D）——即使无旋转也存在读出
  不稳定，说明除方向外还有残余的不稳定因素；(b) 梯子是合成诊断（DejaVu 粗体、
  均匀深色背景，无真实地面的透视/纹理/光照/对比度）；(c) 每格仅 1 次贪心采样；
  (d) 梯子只测了 `D50`（字母+数字），**纯数字的 `316` 未上梯子**。
- 更严谨的表述："当前证据支持：字形方向是旋转地面编号不可读的**决定性瓶颈假说**
  （受控梯子直接支持），且分辨率单独不能解释失败（31 px upright 牌可读、240 px
  rotated 不可读）；但'方向是唯一原因'未确立——upright 大尺寸下仍有丢字现象，
  且合成梯子与真实地面漆条件不完全等同。"报告 §11 的 *Proven/Not proven* 分节
  总体已按此纪律书写，§9 的"confirmed/ruled out"措辞应向 §11 看齐。

**"Resolution ruled out"**：按"字形尺寸单独不能解释失败"理解则成立；作为全面
排除则强于数据。建议采用任务书给出的谨慎措辞。

## 5. Discrete direction 证据 — 两次真实成功，能力"可靠"未证明

- NL-01：LEFT→LEFT；NL-02：AHEAD→STRAIGHT。GT 位置判定正确（§3），Evidence 行
  与像素相符，不是单纯复述目标名（证据含颜色、悬挂位置等图中细节）。
- 但样本仅 2 个（LEFT/AHEAD 各一，**无 RIGHT**），且报告 §10 已如实说明工作区中
  不存在右侧原生可读 upright 目标、不得编造场景。正确结论是"这两次方向判断正确
  且稳定"，不是"离散方向能力已证明可靠"——报告 §11 的表述与此一致。

## 6. 07B → 07C 逻辑 — 成立，含一项归因需降级为假说

- 07B 的 TVF crop "成功"与 07C 梯子的矛盾被正确识别：240 px 旋转 `D50` 在更干净
  的合成条件下仍不可读，则 07B 中 5.26× 放大（≈240 px 量级）下"读出旋转字形"
  的解释变得不可信——**名称锚定（target name anchoring）成为更优解释**。对 TVF-01
  （D50）该推理有梯子直接支撑；对 TVF-02（`316`，纯数字）**无梯子数据**，锚定
  解释较弱。
- 归级判断："best explained by anchoring ... that is now measured, not a guess"——
  **被测量的是梯子不可读性；锚定归因本身仍是推断**（无直接隔离实验，例如对 crop
  询问一个不存在的目标名）。应表述为"有强间接证据支持的假说（对 TVF-01），对
  TVF-02 尚缺梯子数据"。不翻转 07B/07C 任何已记录结论。

## 7. Prompt 修改与泄漏检查 — 最小性成立，但"字节一致"声称不实

- **最小性**：改动仅为 `target_kind`（默认 `"车位编号"`）与 `target_note`（默认
  空、只追加不替换）；其余五步结构、封闭词表、no-coordinate/no-JSON、cannot-
  determine 路径、evidence 要求全部保留；其它 variant 不受影响（有测试）。
  NL-02 的语义修复（模型读到了出口牌却因 prompt 只问"车位编号"而拒绝——报告 §3
  记录了该 measured defect 的原始输出）**必要且最小**。
- **泄漏检查**：`target=出口 / target_kind=目标标识` 是任务定义而非泄漏；prompt
  无位置/方向/颜色/尺寸提示；梯子 prompt 不含答案；`target_note` 仅用于标注为
  supplementary 的旋转提示探针。**无方向/位置 GT 泄漏。**
- **⚠ 实事性问题（本次评审最主要发现）**：报告声称默认参数"reproduces the 07B
  prompt **byte-for-byte** (811 chars, asserted by a unit test)"。我以程序化 diff
  核实：**不一致**——恰有 3 处措辞变化（"这个编号？"→"这个标识？"、"照抄第二步
  给出的编号本身"→"…标识本身"、"确实出现了这个编号"→"…这个标识"）。因"编号"
  与"标识"同为 2 字符，总长仍为 811，单元测试的长度断言无法察觉；且
  `test_the_bay_number_wording_is_still_the_default` 的 docstring 写着"must stay
  byte-identical"，其断言钉住的却是**新**措辞——该测试无法守住它声称的性质。
  后果：07C 的 NB/NH 轮所用 prompt 与 07B 存档轮**并非同字节**（"NB/NH identical
  across the 07B and 07C runs"实为跨近似 prompt 的稳定性）；今日重跑 07B runner
  也将产生新措辞。
  **材料性：低**——承载语义的两个名词位（"本次要找的车位编号是"、"不得凭猜测补出
  车位编号"）未变，NB/NH 答案与 07B 一致，无结论翻转。但报告陈述与事实不符，
  须修正：要么恢复默认路径的 07B 字节，要么把报告与测试改为"语义等价、3 token
  差异"并如实标注跨批 prompt 差异。

## 8. Negative / text-only control — 逻辑成立，未过度包装

- 文本对照返回 `Visible: no` → 默认是拒答，`不可见`本身不构成感知证据——报告
  §7 明确写出；
- NH-01（与 NL-01 同图）：问 `出口`→是/LEFT，问 `P07`→否——证明答案随目标查询
  变化，是该对照组的设计价值，报告使用正确；
- NH 的"correct"计分（§6 表）与 §7 的弱证据声明并存——按报告自己的框架读，NH
  仅支持"无 fabricated positive"，**不足以证明 target-absence perception 可靠**。
  报告未把它包装成后者。

## 9. 稳定性 — 限定范围内成立

- runner 的 `test_repeat_stability` 对 NL-01/NL-02 各再发 2 轮（同图、同 prompt、
  `temperature=0.0`），加矩阵轮共 3 次，报告称 byte-identical——与代码结构一致；
- 请求账目自洽：probe 1 + 首矩阵 15（6 场景+2×2 重复+文本对照+4 点梯子）+ 终版
  17（…+6 点梯子）+ 补充 2 = **35** ✓（本次账目无 07A/07B 的口径松散问题）；
- 结论边界正确：仅证明"固定输入、temp=0 下输出确定"，未外推为普遍能力稳定。
  唯一须修正的是 §7 所述跨批 prompt 差异应披露。

## 10. Hallucination / evidence 口径 — 正确

- `196`（NL-01）与 `P06`/`P08`（NH-01）记为 **unverified** 而非 fabrication——
  符合"仅像素可证伪才称编造"的原则（与 07B 评审意见一致），且报告主动指出
  P06/P08 作为*否认理由*更可疑。我的独立核查（07B）表明 IMG-01 地面没有任何
  可见编号，故这三项**无任何可见标记支撑**，"very likely unsupported"；DeepSeek
  的保守处理可接受，无需改判。
- 全部场景无 confirmed fabrication、无 `(0,0,0)` 类退化输出。

## 11. 测试与代码范围 — 全部复现，无回归

| 命令 | 我的独立结果 | 报告声称 |
|---|---|---|
| `pytest tests/vln/test_nav_prompt.py -q` | **53 passed** | 53 ✓ |
| + `test_image_input.py test_server_client.py -q` | **152 passed** | 152 ✓ |
| `pytest -q` | **481 passed, 91 skipped** | 481+91 ✓ |
| `pytest tests/integration/ -q`（门控未设） | **23 passed, 91 skipped** | 23+91 ✓ |
| `pytest tests/integration/test_vln_nav_07c.py -q --collect-only` | **17 collected** | 17 ✓ |

范围核对：07B runner 未修改（md5 与 07B 评审记录一致）；06A/07A prompt/runner、
`server_client.py`、`image_input.py` 均未改动（md5/mtime）；`src/vln/intent/` 零
diff；`Agent-Kernel/` 无改动；新文件无凭据；`__init__.py` 本次无新增导出。
runner 具备任务书要求的全部要素：full-frame、repeat、text-only、negative、
rotation ladder、rotation-hint probe（标注 supplementary）、wire-image SHA 验证；
scorer 直接 import 07B 的 `_score`，与报告表格口径一致。

## 12. 阻断项 — 无

必须修复（非阻断，07C 范围内）：
1. **§7 的字节一致声称/测试**：三选一——恢复默认路径 07B 字节；或将报告与单元
   测试改为如实描述"3 token 差异、语义等价"；至少在稳定性声明中披露跨批 prompt
   差异。这是本报告认定的唯一实事性错误。

非阻断备注（措辞级）：
2. §9 表 "confirmed / ruled out" 收敛为 §11 的假说强度措辞（upright 240px 丢 D
   现象应纳入讨论；`316` 未上梯子）；
3. 07B crop 重解释（锚定）标注为假说，TVF-02 单独说明缺梯子数据；
4. "Resolution ruled out" 改为"字形尺寸单独不能解释失败"。

## 13. 最终结论（验收问题 A–G）

- **A. native 下可识别至少一个真实原生可读目标？** **是**——NL-01/NL-02（upright
  出口牌，整幅原图、线级验证、证据与像素相符、3 次稳定）。
- **B. 识别后能给出正确离散方向？** **这两次是**（LEFT、AHEAD→STRAIGHT）；
  "能力可靠"未证明（n=2、无 RIGHT）。
- **C. 对车位编号成立？** **否**——native 0/2，加旋转提示仍 0/2；这是 VLN-AVP
  真正需要的能力，尚未建立（报告如实承认）。
- **D. 失败主要归因 180° 旋转？** **证据支持的强假说，非完全确立的因果结论**
  （合成梯子直接支持方向效应；存在 upright 240px 丢 D 的残余不稳定；真实地面漆
  条件未测；n 小）。
- **E. 分辨率不是主要问题？** 按"字形尺寸单独不能解释失败"成立（31 px upright
  可读、240 px rotated 不可读）；"全面排除分辨率因素"强于数据。
- **F. prompt 泄漏/设计缺陷/scorer 错误？** 无方向、位置、颜色、尺寸 GT 泄漏；
  实验设计可控且对照齐全；scorer 无误。唯一缺陷是 §7 的字节一致声称与守卫测试
  失效（非泄漏、非 scorer 错误、不翻转结论）。
- **G. 07C 范围内必须修复的问题？** 仅 §12.1 一项（报告/测试实事性修正）；
  无代码逻辑缺陷。

**一句话回答本次复审服务的工程问题**：我们现在确实知道了——ZDTaichu5.0-9B 在
原生停车场图像上能看懂 upright 的真实目标并给出正确的离散方向（已证实、可重复），
但对本项目实际需要的旋转 180° 地面车位编号仍完全不能读（native 与提示均失败），
且有受控梯子证据表明瓶颈在文字方向而非尺寸；07B 的放大"成功"更可能是目标名
锚定而非真实读字。车位编号路径是否可行，待一个原生 upright 车位编号场景即可判定
（报告 §14 的具体请求是准确的）。

---

**评审纪律声明**：本次评审未修改任何文件（本报告与 /tmp 核查脚本/裁剪除外），未
发送真实模型请求，未开启任何门控，未触碰服务、契约或 Agent-Kernel。
