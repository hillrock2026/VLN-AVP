# M1-VLN-NAV-13A-2-REVIEW — GLM-5.3 独立实施后评审

评审对象：`docs/M1-VLN-NAV-13A-2-RESULT.md` + `/tmp/vln-nav-13a-2-20261017T184705/`。
评审性质：只读独立复核；不重跑实验、不发请求、不执行 Host。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

四样本真实多场景实验、四次真实 POST、六字段解析与验证、D50 失败分类与全部统计指标均有直接且相互一致的证据。DeepSeek 的 `ACCEPTED_WITH_NOTES` 成立。备注项为非阻断的证据/适用范围限制（§7）。

## 2. 实际执行的只读检查

- 记录基线：HEAD `c25f28e`，`git status` 127 条（6 tracked + 121 untracked = 运行前 120 + 本次 RESULT.md，自洽）；服务实时 `ss` 仍仅 `127.0.0.1:8100`（未发送任何网络请求）。
- **实际重算**（非复制报告值）：10 个证据文件 SHA-256、4 张图像 SHA-256、4 个 prompt SHA-256、两轮输出与全部指标。
- 离线复跑 `parse_visual_decision()` + `verify_visual_decision()`（对 4 份已保存原始文本，与原实验同参数，零网络/零 Host）。
- 读取 `taichu_server/server.log` 第 597 行起的切片并独立计数 POST。
- 核对 `docs/M1-VLN-NAV-08A-RESULT.md` / `-RAW.jsonl` 中的 ground truth 与场景-图像映射。
- 审读 `run_samples.py`（分类逻辑、请求上限、无 Host）。

## 3. 核心验收项逐项结论

### A. 样本与 Ground Truth — 通过

- 4 张图像存在，SHA-256 独立重算与 manifest 逐一吻合（`da9f9293…`/`07e1c631…`/`209fb20d…`/`59dcd92a…`）。
- 08A RAW 中的场景→文件映射与 manifest 完全一致（U-EXIT-LEFT→17931c01、U-EXIT-AHEAD→9a690851、B-D50→7328a804、N-P07-IMG03→7ea84b43），无样本错配。
- GT 依据逐条核实：出口标识 IMG-01 "frame x 0-7% (LEFT)"（08A RESULT:83）；IMG-04 出口 AHEAD（:84,155）；D50 "painted on the deck, frame x 5.7-15.2%, rotated 180 deg"，GT visible/LEFT（08A RAW B-D50 记录 pixel_evidence 原文）；N-P07-IMG03 无 P07（08A RESULT:164）。
- **标签先于模型调用固定有直接证据**：`00_pre_run.txt`（18:48:14）在运行前记录了 manifest SHA `40bf5196…`（与我当前重算一致），且注明 ledger/results/summary 尚不存在；4 次 POST 均在其后。不依赖报告自述。

### B. 真实请求与次数 — 通过

- `post_ledger.jsonl` 恰 4 行（phase `nav13a2`，call_index 0-3）。
- **服务端独立证据**：`00_pre_run` 记录日志基线 596 行；我直接读取当前 `server.log` 第 597 行起切片——**恰好 4 条 POST，各一次**（源端口 43348/33064/46204/32868，与报告及 `05_post_run` 逐字一致），无第 5 条。
- 每请求 `wall_start/wall_end` 严格串行无重叠；耗时 11.312/11.666/13.471/3.720s 与报告一致；usage 四组互不相同且与图像/prompt 规模相称（prompt tokens 2394/2906/2916/2916）。
- 每样本 `image_wire_sha256 == manifest == 文件`、`text_is_prompt=true`、`authorization_header_present=false` ×4；HTTP 200 ×4；`raw_matches_http=true` ×4。200 但无有效输出的情况：无（4/4 均得到可解析输出）。
- 运行前后（`00_pre_run`/`05_post_run`）服务均仅监听回环，LAN 访问被拒；`05_post_run` 记录"any kernel_host process"为空——**未执行 Host**。
- 报告准确区分了 harness ledger 与服务端日志两类证据（§4 同时给出两者）。

### C. 原始输出、解析与验证 — 通过

- 4 份原始输出互不相同，均存在于 `04_raw_outputs.txt`；报告未混淆原始文本与决策对象（逐字段核对一致）。
- **离线复跑结果与记录完全一致**：
  - EXIT-LEFT：`出口/出口 EXIT/是/LEFT/LEFT` → verify **PASS**（"出口 EXIT" 含整词 出口，符合匹配器设计）→ CORRECT。
  - EXIT-AHEAD：`出口/出口/是/AHEAD/STRAIGHT` → **PASS** → CORRECT。
  - BAY-D50：`D50/无法确定/否/无法确定/无法确定` → **TargetNotVisibleError**（解析成功；异常是验证层对"宣称不可见"的正确反应）。
  - ABSENT-P07：`P07/无法确定/否/无法确定/无法确定` → **TargetNotVisibleError**（正确拒绝）。
- 四类情形（正确通过/正确拒绝/漏读/解析失败）在报告 §8 中区分正确；本次解析失败为 0。

### D. 指标与口径 — 通过（独立重算全部吻合）

| 指标 | 报告 | 独立重算 | 口径核对 |
|---|---|---|---|
| POST | 4 | 4（ledger+服务日志+records） | ✓ |
| 成功响应 | 4/4 | 4/4 | ✓ |
| 解析成功 | 4/4 | 4/4 | ✓ |
| verify 无异常 | 2/4=50% | 2/4（EXIT×2） | ✓，且报告正确解释"非程序通过率低" |
| 预期拒绝 | 1/4 | 1（P07） | ✓ 与非预期失败分开 |
| 非预期验证失败 | 1/4 | 1（D50） | ✓ |
| 视觉判断正确 | 3/4=75% | 3（EXIT×2+P07） | ✓ D50 只计一次（分类为 VISUAL_MISMATCH 单条记录） |
| 严格方向 | 2/3=66.7% | 2/3 | ✓ 分母=strict_direction_sample=true 的 3 个正样本，**P07 正确排除** |
| 负样本正确 | 1/1 | 1/1 | ✓ |
| 唯一原始输出/三元组 | 4/3 | 4/3 | ✓ 三元组：LEFT/LEFT、AHEAD/STRAIGHT、否/无法确定/无法确定 |

### E. D50 与 P07 分类 — 成立

- **D50 = 真实漏读**：GT（deck 上 D50，x 5.7-15.2%，旋转 180°，visible/LEFT）有 08A RAW 像素级记录原文支持；模型 Evidence 明确声称"未出现 D50，仅可见 D65/D66/D67"；解析成功排除格式问题；`TargetNotVisibleError` 是该输出的必然验证结果；样本-图像-请求对应关系已逐环核实无误。08A 同一样本同型失败（missed_a_visible_target=true）→ "与历史一致的可复现视觉限制"成立。
- **P07 = 正确拒绝**：GT 无 P07；模型选 否/无法确定/无法确定；`_classify` 对"expected 否 + 决策否 + 双无法确定"返回 CORRECT+EXPECTED_REFUSAL（`run_samples.py:169-171`），未当成程序缺陷。✓

### F. 证据完整性 — 通过

10 个证据文件 + manifest + 4 图像 + 4 prompt 的 SHA-256 全部由我实际重算并与报告/`07_hashes.txt` 吻合；ledger、服务日志、records、summary、01_run.log 六方计数一致；无时间戳或顺序矛盾。请求/响应 body SHA 为 harness 记录值（body 不入证据，属既有安全设计），由图像 wire SHA、prompt SHA（均已重算）与服务日志间接佐证。

## 4. 独立计数汇总

真实 POST **4**；解析成功 **4**；verify 无异常 **2**；预期拒绝 **1**；非预期验证失败 **1**；视觉正确 **3/4**；严格方向正确 **2/3**；Host/Stub 执行 **0**（本任务范围即不含 Host）。

## 5. 关键哈希（均为本次实际计算）

- manifest `40bf51962a8ae85f5b2409ca5851e590f7ea5f577eedbecbb651e392dd8bb724`（= 00_pre_run 运行前记录值）
- 四图像：`da9f9293…420eba`、`07e1c631…14505`、`209fb20d…dabd7`、`59dcd92a…c0f5`
- prompt：`a2803c59…b6d4`（EXIT×2）、`e2bd7caa…de3d`（D50）、`f63d833a…a9b6`（P07）——四个均用 `build_nav_prompt` 现场重建并重算吻合
- 10 个证据文件哈希逐一吻合 `07_hashes.txt`（如 samples_results `4cb03696…`、ledger `7606edef…`）

## 6. 报告声明与证据的不一致

未发现实质不一致。工作区差异 = 运行前（M6/??120）→ 当前（M6/??121，仅新增 RESULT.md），`git diff --stat`（6 文件 +399/−12）与历轮基线一致；"未修改生产代码/测试/配置"与现有证据相符。

## 7. 实质问题与非阻断备注

**无阻断问题。** 非阻断备注：

1. 请求/响应完整 body 未保存（既有设计），body SHA 属"harness 记录 + 间接佐证"，非独立重算。
2. manifest 的 label_basis 中 "hard_sample" 表述与 08A RAW 评分字段 `hard_sample:false` 存在措辞差异——08A RESULT/RAW 对该样本的"旋转 180°、历史上漏读"描述支持"已知困难"的说法，不构成矛盾，仅记录。
3. 单次运行、4 个 CARLA 样本、1 个负样本——报告 §11 已如实限定，不得外推一般化能力或误报率。
4. "标签在模型调用前固定"的直接证据是运行前记录的 manifest 哈希（18:48:14），其内容本身的像素级真值最终溯源于 08A 人工标注——标注的正确性不在本评审可证明范围内（对本次有限实验足够）。

## 8. 评审未覆盖事项

模型对画面内容的描述真实性（视觉感知正确性）无法由文本证据独立证明；采样稳定性（每样本仅 1 次）；真实世界场景；多轮反馈；08A 标注本身的双重独立复核。以上均为报告已声明或任务范围外事项。

## 9. 对原裁决的结论

DeepSeek 的 `ACCEPTED_WITH_NOTES` **成立**。四样本实验可信、D50 失败被正确识别为真实视觉漏读（且有 08A 历史可复现性佐证）、P07 正确拒绝未被误判为缺陷、全部统计分子分母正确、无超范围操作。**无需为本次评审新增整改任务。**

—— 评审至 NAV-13A-2 为止。
