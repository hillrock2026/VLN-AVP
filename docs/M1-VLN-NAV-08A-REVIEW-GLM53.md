# M1-VLN-NAV-08A 独立实施后复审报告（GLM-5.3）

评审对象：`docs/M1-VLN-NAV-08A-RESULT.md` 及交付物（`nav_prompt.py` 的
`IDENTITY_FIELD`/`require_identity`、`test_nav_prompt.py` +5 例、新增
`tests/integration/test_vln_nav_08a.py`、`docs/M1-VLN-NAV-08A-RAW.jsonl`）。

评审方式：只读核查；**程序化字节 diff** 验证 `require_identity=False` 一致性；
独立复现蓝色 blob 清单结论沿用 07B/07C 评审；对新增 bay-number GT（283/364/
D63/D64、196/C60）做**独立放大裁剪视觉核查**；独立执行全部五组测试。门控未开
（`--collect-only` 仅收集不发送），评审未发送任何真实请求；真实模型输出按 RAW
jsonl 与报告采信，机制已逐行核实。

---

## 1. Final Verdict

**`ACCEPTED_WITH_NOTES`**

（ ACCEPTED 指向 08A 的实施、实验设计、证据链与结论合格；**不**代表 bay-number
识别已解决、NAV-09 已验证或 VLN-AVP 已完成。`DATASET_BLOCKED` 是任务定义允许的
合法结果，且是当前证据下的正确状态。）

## 2. Scope Compliance

- 改动仅 4 个交付物；`src/vln/intent/` 零 diff、`Agent-Kernel/` 无改动、
  `server_client.py`/`image_input.py` md5 与前次评审一致（未动）；07B/07C runner
  md5/mtime 未变（08A import 其 scorer，未修改）。
- 模型输入全部为 `images/` 原图（runner 直接 `load_image_part(原图)`，无
  crop/upscale/rotation 代码路径）；裁剪仅用于 GT 检查（/tmp，非模型输入）。
- 无 commit/push/reset/rebase；RAW 与代码中无凭据、无 base64 载荷（已扫描）。
- `docs/MODEL_OUTPUT_CONTRACT.md`（10-13）与空目录 `docs/decisions/`（10-12）
  均早于 08A，非本次产物。

## 3. Dataset Evidence Review

独立核查结论：

| 声称 | 我的核验 |
|---|---|
| IMG-02 deck：D50/D65 | 07B 评审已确认 ✓ |
| IMG-02 deck：D63/D64 | **本次 4× 独立确认**：近右排堆叠读出 D64/D63/D65，D 前缀逐字符高置信 ✓ |
| IMG-04 deck：316 | 07B 评审已确认 ✓ |
| IMG-04 deck：283 | **本次独立确认**：x≈30-32% 处 "2""8""3" 逐字符高置信，LEFT ✓ |
| IMG-04 deck：364 | **本次独立确认**：~80% 宽度处逐字符高置信 ✓ |
| IMG-01 deck：196/C60 | **部分支持**：左前地面确有一个旋转小标记，但我的 5× 探测读为**两个字符**（"C6"/"09"，首字符 C/0 中置信、次字符 6 高置信、**右侧无第三字符**）。"C60/196" 的第三字符不可证——该条目应降为"存在旋转标记，读数不确定（C6/09）" |
| 无 upright bay number / 无墙挂/悬挂/柱装编号 | 与我跨 07B/07C/08A 的全部独立检查一致：upright 元素仅出口牌与柱面字母，deck 编号皆旋转 ✓ |
| IMG-01 无字母 A（可作 absent 控制） | 与全部既有证据一致（IMG-01 柱面全为 C）✓ |

**"no upright bay number"这一 DATASET_BLOCKED 的核心依据成立**；仅 196/C60 条目
本身是清单里的一个精度瑕疵（不影响任何场景 GT——08A 没有以它为目标的轮次）。

## 4. Real-model Evidence Review

- **原生整幅确认**：每轮断言恰一次 POST + 线级 SHA-256 相等；RAW 19 条记录中
  14 条图像轮全部 `wire_image_matches_file: true`；4 条 repeat 记录各带两个逐样本
  wire 标记且全 true——报告 "22/22" 账目与 RAW 精确吻合（14+4×2）。
- **请求账目自洽**：两次独立 23-POST run（run 1 四次调用的组合、run 2 单次完整
  矩阵）；服务日志计数 142→165→188 与之相容；run 1 的 repeat 缺逐样本 wire 标记
  已在最终 runner 修复并如实披露。
- **重复性**：4 个关键正例各 6 样本（两 run × 3）byte-identical，RAW 中
  `identical: true` 且 `identity_1 == identity_2`；12 轮跨 run byte-identical。
  正确限定为"固定输入、temperature=0 下的确定性"，未外推。
- **prompt 泄漏**：`target_kind` 只命名种类（车位编号/目标标识/立柱分区字母），
  无位置/方向/颜色/尺寸提示；identity 行要求"从画面像素实际辨认"并有反抄写规则
  （"不得直接照抄 Target 行给出的目标名称"）；open-read prompt 不命名任何目标。
  **无方向/位置 GT 泄漏。**

## 5. Identity / Direction Scoring Review

- **identity/direction 分离实现正确**：`_identity_matches` 整词匹配（`050` 不冒充
  `D50`、`1316` 不冒充 `316`，离线测试锁定）；隐藏控制按"未声称目标"通过；
  direction 仅在 identity 正确 **且** well-posed 时计入——"幸运方向不得计分"有
  专门离线测试（`test_direction_accuracy_is_counted_only_over_correct_identities`）。
- **U-ZONE-A/U-ZONE-C 排除方向统计**：字母在多柱重复、方向不适定，标记
  `direction_well_posed: False` 而非静默判负——U-ZONE-C 中模型自述歧义（"左右两侧
  立柱均可见"）与像素事实相符。处理正确。
- **机械统计内部一致**（我重算）：identity 11/12（唯一失分为 B-D50）、target-present
  6/7、hidden 5/5、direction-on-correct-well-posed 4/4、end-to-end 4/5——与报告
  逐项吻合。
- **机械 vs certified 的区分充分**：§7 在机械表之后立即给出裁定表（rotated
  0/3 certified），§5 矩阵以 `*` 标注未认证单元格，且明确"passing unit tests are
  not navigation working"。读者不可能把 11/12 误读为 bay-number 已解决，除非只看
  表头不看正文——正文解释充分。

## 6. Target-free / Anti-anchoring Review

- **设计正确**：open-read 与命名轮同图同模型同 temperature，prompt 不命名目标、
  无法回显；`real_numbers_reproduced` 直接记录真实编号是否被复现（IMG-04 与
  IMG-02 均为空）。
- **裁定级别正确**：B-316/X-283 被判 "not certified as reads" 而非 "proven not
  read"——这是证据支持的准确表述。存在验证任务比生成任务容易的不对称性（§8.8
  也承认"位置可能来自感知、身份来自提示词"的混合解释），报告没有过度推断。
- **"manufactured" 判定**：对 IMG-04（36..85 递增串）与 IMG-02（067..069/066/065
  递减串，含无真实对应的 068/069）成立。一处措辞精度问题（见 §10 N2）：该判定
  对 IMG-02 的 065/066/067 有点强——这些数字恰好贴合真实 D65/D66/D67 家族
  （D→0 形近混淆），"misread"与"manufactured"在此 genuinely ambiguous；但 068/069
  无真实对应，串行模式支持 manufactured，可接受。
- **对 07B crop 成功的追溯否定**（§11.2）：与 07C 评审的锚定假说一致，且现在有
  同帧对照；作为方法论原则（"命名目标的身份答案本身不是读取证据"）表述准确。

## 7. Test / RAW Evidence Review

五组命令全部独立复现：**58** / **18 passed + 19 skipped** / **41 passed + 110
skipped** / **504 passed + 110 skipped** / **37 collected**。账目吻合（481+5+18、
91+19）。18 个离线测试真实覆盖：identity 解析、整词匹配 13 参数例、幸运方向陷阱、
隐藏控制双向断言、well-posed 排除、汇总口径。门控正确（普通 pytest 不触网——
skipped 19 即证）。RAW：19 条、结构齐全（prompt_sha256/image sha/wire flag/raw）、
无敏感信息；关键 case（B-316/X-283 认领、OPEN 两例空复现、text-only 默认拒答）
逐条与报告引用一致。

## 8. Code-scope Review

`require_identity=False` 默认 prompt 与 07C 实际运行文本**字节一致**（811 字符，
程序化 diff 为 True）——**本次声称属实**（07C 评审发现的 3-token 漂移被作为基线
保留，08A 未再引入新漂移；报告措辞 "07B and 07C prompts stay byte-identical" 延续
了 07C 报告的历史含混——相对 07B 仍有那 3 处旧差异，属继承问题而非 08A 新增）。
`require_identity=True` 时 941/934/933 字符与报告吻合；字段恰出现 2 次、六字段
顺序有断言；非 bool 拒绝；其它 variant 不受影响（有测试）。本次新增 5 例单元测试
真实有效——与 07C 那次"守卫测试钉住新文本"的失效不同，这次
`test_the_identity_field_is_absent_unless_it_is_asked_for` 断言的是可证伪的属性
（default==explicit_off 且无 IDENTITY_FIELD）。

## 9. Findings

**CONFIRMED**（测量、可复现）：
1. upright 真实身份上 identity+direction 全对：EXIT×2（153×132 LEFT、89×31
   AHEAD→STRAIGHT）+ 字母×2，6 样本 byte-identical，正证据不可出自默认拒答；
2. 四帧无任何 upright bay number（本次独立复核全部支撑）；
3. rotated deck 数字 target-free 读出为零；B-316/X-283 的字符串正确**不获认证**；
4. 5/5 缺失控制正确拒答（含真编号错帧的 D50 与不存在的 999）；
5. `Identified as` 字段与 07B/07C 默认 prompt 字节隔离（811，本次属实）。

**INFERRED**（有据未证）：
6. identity 字段可能提高命名目标的认领意愿（07B/07C 否认 316 → 08A 认领；D50
   仍否认）——报告标为 Inferred、指出限制可比性、未作因果断言，处理正确；
7. B-316/X-283 的位置正确可能来自感知而身份来自提示词（§8.8，混合解释）。

**UNKNOWN**：
8. 更大的 upright 柱面/墙面编号能否被读（数据中不存在，无法测）；
9. "C6/09"（IMG-01）真实读数与是否存在第三字符。

## 10. Blocking Issues

**无。** 非阻断备注（按重要性）：

- **N1（清单精度）**：§3/§9 的 "196/C60 IMG-01" 条目超出可证范围——独立 5× 核查
  仅见两字符标记（C6/09，首字符中置信）。建议改记"存在一个旋转小标记，读数不
  确定（C6/09）"。不影响 DATASET_BLOCKED 或任何场景。
- **N2（裁定制证范围）**：§8 将 `196`（IMG-01）与字母 `E`（IMG-03）一并归入
  "target-free read shows these runs are manufactured"——open-read 只在 IMG-02/
  IMG-04 运行，对这两项**无同帧对照**，应回落到 07C 的 "unverified" 口径。
- **N3（继承措辞）**："07B and 07C stay byte-identical" 仍隐含 07B==07C；实情是
  与 07C 字节一致、与 07B 有 07C 遗留的 3-token 差异。07C 报告中的原声称失实一节
  未在本报告中更正（属 07C 文档债，非 08A 缺陷）。
- **N4（措辞微调）**：IMG-02 open-read 的 065/066/067 贴合真实 D6x 家族，
  "manufactured"与"misread"并存可能；068/069 无真实对应是 manufactured 的更硬
  证据，可引用之。

## 11. Minimal Required Corrections

无必须修复项。建议（可并入下一次触碰这些文件时）：N1/N2 的两处表述降级；
在 07C 或 08A 文档中一句话澄清 07B↔07C 的 3-token 历史差异（N3）。

## 12. Final Acceptance Statement

**M1-VLN-NAV-08A 通过验收（ACCEPTED_WITH_NOTES）。**

Q1 目标正确理解并严格执行——是。Q2 原生未放大未旋转整幅图——是（逐轮线级
SHA-256）。Q3 upright identity+direction 正证据可信——是（像素可验、可重复、
不可出自默认拒答；n=2 well-posed，LEFT/AHEAD，无 RIGHT——报告如实声明）。
Q4 rotated 两个"成功"无充分证据认证为真实读取——正确，报告主动不予认证。
Q5 target-free 控制足以支持"不予认证"与反锚定结论——是（且未过度推断为
"证明绝对没读"）。Q6 absent 控制有效——是（排除"逢问必是"，未夸大为 OCR 能力）。
Q7 RIGHT upright positive 确实不存在——是（U-ZONE-A/C 适定性正确排除，B-316 为
旋转且被除名，无伪造）。Q8 `DATASET_BLOCKED` 正确——是（任务定义允许；核心
依据"无 upright bay number"经独立复核成立；能力半问已答"是"）。Q9 四类交付物
彼此一致——是（统计重算吻合、RAW 与引文一致、账目精确；仅 N1-N3 表述级出入）。
Q10 阻断问题——无。

08A 用真实模型 + 原生帧 + identity/direction 分离评分 + target-free 对照，可靠地
回答了"已知可读视觉身份形式能否支撑身份识别与离散方向"（能——upright 形式），
并诚实记录了"当前真实数据没有 canonical upright bay identifier、旋转编号的两个
字符串正确不获认证"的事实。其可迁移的结论——**命名目标的身份答案必须经同帧
target-free 对照才能认证**——对后续所有轮次成立。

---

**评审纪律声明**：全程只读（本报告与 /tmp/08a_review 核查裁剪除外）；未发送真实
模型请求（`--collect-only` 仅收集）；未触碰服务、契约、Agent-Kernel 或任何门控。
