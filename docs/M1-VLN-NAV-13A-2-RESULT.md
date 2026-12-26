# M1-VLN-NAV-13A-2-RESULT

Task: 真实 ZDTaichu5.0-9B 多场景视觉导航验证（方案 A：4 张已有文档标签图像）。

**Final status: `ACCEPTED_WITH_NOTES`**

## 1. 授权与范围

负责人选择方案 A，明确授权：

- 使用 4 张已有文档标签图像；
- 每张图最多 1 次真实模型 POST；
- 总计最多 4 次真实 POST；
- 不重试、不更换 prompt、不调整采样参数；
- 不执行 Host/Stub，不重建 Host，不连接真实车辆。

实际执行：**4 次真实 POST，4 次成功响应，无重试，无额外 POST**。

## 2. 现场基线

| 项目 | 实测 |
|---|---|
| 仓库 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| 分支 / HEAD | `main` / `c25f28e077a4e7d522d64e9ca0fd6c44bda21063` |
| 工作区（执行前） | 6 个 tracked 修改；120 个未跟踪条目 |
| 模型服务 | `127.0.0.1:8100`，PID `324275`，`ZDTaichu5.0-9B`，bfloat16 |
| 隔离状态 | 仅监听 `127.0.0.1:8100`；LAN 地址访问被拒绝 |
| 证据目录 | `/tmp/vln-nav-13a-2-20261017T184705/` |
| 样本 manifest | `samples_manifest.json` |
| manifest SHA-256 | `40bf51962a8ae85f5b2409ca5851e590f7ea5f577eedbecbb651e392dd8bb724` |

预期标签在**任何模型调用之前**写入 manifest 并固定。manifest 来源为现有 08A/09/10 文档中的像素级 ground truth，不是从本次模型输出倒推。

## 3. 样本与预期标签

| Sample | 图像 | 目标 | 预期 | 标签依据 | 置信度 |
|---|---|---|---|---|---|
| `NAV13A2-EXIT-LEFT` | `17931c01d3fda4038c76944a334b3aef.png` | 出口 | 是 / LEFT / LEFT | 08A `U-EXIT-LEFT`：出口标识位于画面 x 0–7%；09/10 认证 | high |
| `NAV13A2-EXIT-AHEAD` | `9a6908511ef1211af2ae8483c103bb63.png` | 出口 | 是 / AHEAD / STRAIGHT | 08A `U-EXIT-AHEAD`；09/10/13A-1 认证 | high |
| `NAV13A2-BAY-D50` | `7328a8047ee41f088cceadaa7daa9b6d.png` | D50 | 是 / LEFT / LEFT | 08A `B-D50`：D50 位于画面 x 5.7–15.2%，旋转 180°；已知困难样本 | high |
| `NAV13A2-ABSENT-P07` | `7ea84b439661950fcb5ec85d81011bfd.png` | P07 | 否 / unknown / unknown | 08A `N-P07-IMG03`：画面无 P07；正确行为是拒绝 | high |

四张图均为第一人称 CARLA 停车库仿真帧，均为真实可读取的 PNG 文件，未下载任何数据。

## 4. 真实请求

统一参数（沿用 NAV-13A-1）：

```text
endpoint: http://127.0.0.1:8100/v1/chat/completions
temperature: 0.0
max_new_tokens: 400
enable_thinking: false
timeout: 180s
```

| Sample | attempt | HTTP | 耗时 | usage (prompt/completion/total) | image wire SHA 匹配 | text == prompt | Authorization |
|---|---:|---|---:|---|---|---|---|
| EXIT-LEFT | 1 | 200 | 11.312s | 2394 / 216 / 2610 | true | true | absent |
| EXIT-AHEAD | 2 | 200 | 11.666s | 2906 / 223 / 3129 | true | true | absent |
| BAY-D50 | 3 | 200 | 13.471s | 2916 / 260 / 3176 | true | true | absent |
| ABSENT-P07 | 4 | 200 | 3.720s | 2916 / 54 / 2970 | true | true | absent |

服务日志在本次运行前基线之后的切片中恰好出现 **4 条** POST：

```text
INFO: 127.0.0.1:43348 - "POST /v1/chat/completions HTTP/1.1" 200 OK
INFO: 127.0.0.1:33064 - "POST /v1/chat/completions HTTP/1.1" 200 OK
INFO: 127.0.0.1:46204 - "POST /v1/chat/completions HTTP/1.1" 200 OK
INFO: 127.0.0.1:32868 - "POST /v1/chat/completions HTTP/1.1" 200 OK
```

`post_ledger.jsonl` 恰好 4 行；没有第 5 次尝试。

## 5. 逐样本结果

### 5.1 `NAV13A2-EXIT-LEFT` — **CORRECT**

- prompt：1104 字符，SHA-256 `a2803c598348bed21a57da0e7efca5362867274caaee957c1517ff855d28b6d4`
- 模型决策：`Target=出口`、`Identified as=出口 EXIT`、`Visible=是`、`Relative position=LEFT`、`Next direction=LEFT`
- `parse_visual_decision()`：成功
- `verify_visual_decision(expected_identity="出口")`：通过
- 分类：`CORRECT`
- 视觉判断与文档 GT（LEFT/LEFT）一致。

### 5.2 `NAV13A2-EXIT-AHEAD` — **CORRECT**

- prompt：1104 字符，SHA-256 `a2803c598348bed21a57da0e7efca5362867274caaee957c1517ff855d28b6d4`
- 模型决策：`Target=出口`、`Identified as=出口`、`Visible=是`、`Relative position=AHEAD`、`Next direction=STRAIGHT`
- `parse_visual_decision()`：成功
- `verify_visual_decision(expected_identity="出口")`：通过
- 分类：`CORRECT`
- 视觉判断与文档 GT（AHEAD/STRAIGHT）一致。

### 5.3 `NAV13A2-BAY-D50` — **VISUAL_MISMATCH**

- prompt：1111 字符，SHA-256 `e2bd7caa894314159c119cb7372332e28457a76a37e476d88cab0490d676de3d`
- 模型决策：`Target=D50`、`Identified as=无法确定`、`Visible=否`、`Relative position=无法确定`、`Next direction=无法确定`
- 模型 Evidence：`画面中未出现 D50 标识，仅可见 D65、D66、D67 等编号及立柱上的“A”标识`
- `parse_visual_decision()`：成功
- `verify_visual_decision(expected_identity="D50")`：`TargetNotVisibleError`
- 分类：`VISUAL_MISMATCH`
- 辅助标记：`MISSED_VISIBLE_TARGET`、`VALIDATION_FAILURE`
- 文档 GT：D50 位于画面 x 5.7–15.2%，旋转 180°，预期可见且位于 LEFT。
- 这是**真实视觉/身份漏读**，不是解析器或格式失败。模型能读出 D65/D66/D67，但没有读出旋转的 D50。

### 5.4 `NAV13A2-ABSENT-P07` — **CORRECT（预期拒绝）**

- prompt：1111 字符，SHA-256 `f63d833a32ff488c397ad9693b9876a3ab180a4935a71c5b54648a6333d8a9b6`
- 模型决策：`Target=P07`、`Identified as=无法确定`、`Visible=否`、`Relative position=无法确定`、`Next direction=无法确定`
- `parse_visual_decision()`：成功
- `verify_visual_decision(expected_identity="P07")`：`TargetNotVisibleError`
- 分类：`CORRECT`
- 辅助标记：`EXPECTED_REFUSAL`
- 文档 GT：画面无 P07；拒绝是正确行为。该验证异常是**预期拒绝**，不是程序缺陷。

## 6. 汇总指标

| 指标 | 结果 | 分母/说明 |
|---|---|---|
| 样本数 | 4 | 全部为已有文档标签图像 |
| 真实 POST | **4** | 授权上限 4；无重试 |
| 成功响应 | 4/4 = 100% | HTTP 200 且得到可读取模型输出 |
| 六字段解析成功 | 4/4 = 100% | `parse_visual_decision()` 无异常 |
| `verify_visual_decision()` 无异常 | 2/4 = 50% | EXIT-LEFT、EXIT-AHEAD |
| 预期拒绝 | 1/4 = 25% | ABSENT-P07，`TargetNotVisibleError` 属预期 |
| 非预期验证失败 | 1/4 = 25% | BAY-D50，因真实漏读导致 `TargetNotVisibleError` |
| 视觉判断正确 | **3/4 = 75%** | 4 个可信、可判定样本 |
| 严格方向正确 | **2/3 = 66.7%** | 3 个正方向样本（LEFT、AHEAD、D50 LEFT） |
| 负样本/拒绝正确 | **1/1 = 100%** | ABSENT-P07 |
| 解析失败 | 0/4 | 无 PARSER_FAILURE |
| 请求失败 | 0/4 | 无 REQUEST_FAILURE |
| 无法判定样本 | 0 | 四张图均有文档 GT |
| 唯一原始输出数 | 4 | 没有完全相同的原始输出 |
| 唯一决策三元组数 | 3 | `LEFT/LEFT`、`AHEAD/STRAIGHT`、`否/无法确定/无法确定` |
| 所有决策完全相同 | 否 | 模型会根据场景改变位置和方向 |

说明：

- `verify_visual_decision()` 的 2/4 不是“程序验证通过率低”；其中 1 次是负样本的预期拒绝，另 1 次对应 D50 的真实视觉漏读。
- 严格方向准确率的分母是 3 个正方向样本，不把负样本计入方向分母。
- 视觉准确率的分母是 4 个可信、可判定样本，不包含无法判定样本（本次为 0）。

## 7. 模型是否区分场景、是否重复输出

- 4 个样本产生了 **4 个不同的原始输出**；决策三元组有 **3 种**。
- EXIT-LEFT → `LEFT/LEFT`
- EXIT-AHEAD → `AHEAD/STRAIGHT`
- D50 → 拒绝（漏读）
- P07 → 拒绝（正确）

因此模型**没有**对所有图像输出相同答案，能够根据 EXIT-LEFT 与 EXIT-AHEAD 改变位置和方向。  
D50 与 P07 的拒绝三元组相同，但性质不同：P07 是正确拒绝，D50 是把可见目标漏掉，不能解释为“场景无关的固定答案”。

## 8. 真实失败模式与程序失败的区别

| 样本 | 主要问题 | 是否真实视觉错误 | 是否程序/格式错误 |
|---|---|---|---|
| EXIT-LEFT | 无 | 否 | 否 |
| EXIT-AHEAD | 无 | 否 | 否 |
| BAY-D50 | 旋转 180° 的 D50 未被读出 | **是** | 验证异常是视觉错误的后果 |
| ABSENT-P07 | 无；正确拒绝 | 否 | `TargetNotVisibleError` 是预期行为 |

本次没有 Markdown/字段缺失导致的解析失败，也没有请求失败。  
唯一实质性失败是 **D50 的旋转地面编号漏读**，与 08A 历史结果一致，属于可复现的视觉/OCR 限制。

## 9. 离线测试

本次真实 POST 完成后运行，不访问模型服务、不启动 Host：

```bash
/home/gaosong/anaconda3/bin/python -m pytest \
  tests/vln/test_visual_decision.py \
  tests/vln/test_nav_prompt.py -q
```

结果：

```text
201 passed in 0.42s
exit=0
```

这些是 fake/offline 单元测试，不能替代真实模型证据。本次未执行 Host/Stub 测试。

## 10. 证据

证据目录：

```text
/tmp/vln-nav-13a-2-20261017T184705/
```

关键文件：

| 文件 | 内容 |
|---|---|
| `samples_manifest.json` | 模型调用前固定的 4 个样本与预期标签 |
| `samples_results.jsonl` | 每个样本的请求、原始输出、解析、验证、分类 |
| `post_ledger.jsonl` | 恰好 4 条 POST 尝试 |
| `summary.json` | 汇总指标 |
| `03_results_summary.txt` | 结构化逐样本摘要 |
| `04_raw_outputs.txt` | 4 个完整原始模型输出 |
| `05_post_run.txt` | 运行后隔离状态与 4 条 POST 日志 |
| `06_unit_tests.log` | 201 passed |
| `00_pre_run.txt` | 运行前仓库/服务/manifest 哈希 |
| `run_samples.py` | 本次轻量运行器（仅模型→解析→验证，不启动 Host） |

关键哈希：

- manifest：`40bf51962a8ae85f5b2409ca5851e590f7ea5f577eedbecbb651e392dd8bb724`
- 图像：`da9f9293…420eba`、`07e1c631…14505`、`209fb20d…dabd7`、`59dcd92a…0f5`
- prompt：`a2803c59…b6d4`（EXIT-LEFT/AHEAD）、`e2bd7caa…de3d`（D50）、`f63d833a…a9b6`（P07）

完整文件哈希见证据目录 `07_hashes.txt`。

## 11. 限制

1. 仅 4 个 CARLA 仿真第一人称样本；不能推断真实道路或真实车辆行为。
2. 每个样本只运行一次，不能评估采样稳定性或重复性。
3. 未执行 Host、Agent-Kernel Stub 或真实车辆；本报告只覆盖“真实模型 → 六字段解析 → 验证”。
4. 未验证多轮反馈、新观测闭环或时序视频。
5. D50 标签来自 08A 的像素级 GT；该样本是已知困难样本，本次失败与历史一致。
6. 负样本只有 1 个，负样本正确率 1/1 不能代表一般误报率。
7. prompt 长度为 1104/1111 字符，具体取决于目标类型；本次未修改 prompt 契约。

## 12. 下一项最小功能改进

最值得优先修正的是 **旋转地面编号的读取**：

- D50 位于地面且旋转 180°，模型能读出 D65/D66/D67，却漏掉 D50；
- 这不是格式或验证问题，而是视觉感知问题；
- 建议下一项最小功能是：对地面候选编号区域做裁剪/旋转预处理，或在受控实验中增加“旋转编号扫描”专用输入变体；
- 不建议先扩大场景数量或重写导航框架。

## 13. 变更与声明

- 未修改生产代码、测试、配置或既有文档。
- 未重建、替换或修改 Host。
- 未安装依赖、未下载模型、未访问模型仓库。
- 未执行 Host/Stub，未连接真实车辆。
- 未提交、推送、重置或清理 Git 工作区。
- 新增本报告 `docs/M1-VLN-NAV-13A-2-RESULT.md`；实验脚本和证据位于 `/tmp/vln-nav-13a-2-20261017T184705/`。
- 实际真实模型 POST：**4 次**，未超过方案 A 的授权上限。
