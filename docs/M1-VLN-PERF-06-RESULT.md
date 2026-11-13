# M1-VLN-PERF-06-RESULT — Thinking-off 多轮输出异常诊断、最小修复与 CARLA 回归

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终状态：修复并通过 2 组 CARLA 配对回归。**
- 场景：`carpark_parking` / `UndergroundCarPark`，`w4 → park_slot`，起点 `(-7.6,-7.6)` / yaw `-17.526°`，目标身份 `B1`。
- 本次真实运行：**4 次闭环**（2 次 on、2 次 off），全部 PASS，均 3 轮、3 个执行段、16.349 m 净位移、0.083 m 到达、泊车判定 9/9、0 碰撞。
- 未修改生产默认 `enable_thinking=True`；未重启 Taichu/CARLA/Kernel Host；未修改 Prompt、严格解析器、验证器、路线仲裁或 Agent-Kernel；未 commit/push。

---

## 1. 异常首次出现的层级与证据

### 1.1 已确认：重复块和 `</think>` 存在于服务端 `message.content`

PERF-05 off 第 3 轮原始记录：

```text
docs/evidence/vln-carla-perf-05/pair01_off/result.json
→ rounds[2].request.assistant_content
```

其中：

- `assistant_content` 含 **2 个** `Target:` 结论块；
- 含 **1 个** `</think>`，位于第一个结论块之后、第二个结论块之前；
- `reasoning_content = null`；
- `decision.raw_model_output` 与 `assistant_content` 相同；
- 严格解析错误为 `duplicate field 'Target': the answer block appears 2 times`。

客户端 `src/vln/vlm/server_client.py` 的 `_assistant_content` 明确返回 `choices[0].message.content` **原样、未修改**；因此不是客户端把 `reasoning_content` 与 `content` 拼接后产生的重复。

### 1.2 服务端模板与 split 行为

Taichu 服务端（只读检查，未重启）：

- `chat_template.jinja` 在 `enable_thinking=false` 时，生成前缀是预闭合的 `<think>\n\n</think>\n\n`；
- `server.py` 的 `split_thinking(text, thinking_enabled=False)` 返回 `("", text)`，即整段生成文本都作为 `content`；
- 客户端 payload 只发送 `enable_thinking=false`，服务端按上述分支处理。

因此第 3 轮模型在预闭合 think 模板下自行再次输出 `</think>` 和第二个结论块，服务端把这整段文本原样放进 `content`，客户端原样读取，严格解析器按契约拒绝重复字段。

### 1.3 不是多轮历史把原始 assistant 文本拼回去

检查第 3 轮 `observation.prompt` 和 `stm.context_before`：

- 历史上下文只含结构化的 `last_decision`（direction/position/evidence 等），**不含**前两轮的完整 `assistant_content`；
- on/off 的 Prompt 结构相同，差异来自模板与模型生成；
- 因此不是客户端把前两轮原始内容拼接到第 3 轮请求导致重复。

**结论层级：** 异常首次出现在服务端返回的 `content`（模型生成 + `split_thinking(false)` 原样返回），不是客户端提取/拼接错误。为什么只在第 3 轮出现，现有记录不足以证明模型内部解码原因（没有 token logits/服务端逐 token 日志）；但失败层级和触发格式已由原始 `assistant_content`、服务端代码和模板证据确认。

---

## 2. 最小修复

### 2.1 修改范围

| 文件 | 修改 |
|---|---|
| `src/vln/vlm/server_client.py` | `_build_payload` 增加可选 `stop`；`ZDTaichuServerBackend` 增加 `stop` 字段；两条请求路径传递 `stop` |
| `scripts/carla_vln_navigate.py` | 普通轮与 redecision 的 `ZDTaichuServerBackend` 增加 `stop=None if args.enable_thinking else ["</think>"]`；`meta.model_request` 记录 `stop` |
| `tests/vln/test_server_client.py` | 默认/on payload 断言无 `stop`；新增 off payload 携带 `stop=["</think>"]` 测试 |

没有修改：Prompt、`parse_visual_decision`、`verify_visual_decision`、`to_agent_intent`、路线仲裁、Kernel 授权、安全停车、泊车判定、生产默认值。

### 2.2 为什么这是请求层协议边界，而不是放宽解析

- off 模板已经预闭合 `<think>`；生成文本中再次出现的 `</think>` 不属于 off 模式输出契约，标志着模型进入第二个答案阶段。
- `stop=["</think>"]` 让服务端在**生成过程中**停在第一个 `</think>` 之前，第二个结论块**不会被生成**；不是在完整响应生成后删除标签、截取第一份 `Target` 或忽略重复字段。
- 解析器仍然保持原严格规则：输出必须只有一份完整 `Target/Identified as/Visible/Relative position/Next direction/Evidence` 块，并通过原 verify 与 AgentIntent。
- on 模式 `stop=None`，请求 payload 与修改前一致；on 的既有行为不受影响。
- 残余风险：如果模型未来在同一响应中生成两个结论块但**没有** `</think>` 分隔，该 stop 不会阻止重复；届时仍会被严格解析器拒绝，需要另行定位。本次修复针对已确认的 `</think>` 触发格式。

服务端模板与 `split_thinking(false)` 未修改，未重启 Taichu；这是客户端/请求层的最小兼容修复。若后续要求模板级根因修复，需要单独评估服务端变更和重启。

---

## 3. 定向回归

### 3.1 请求参数测试

- 新增测试确认：`enable_thinking=False, stop=["</think>"]` 时，实际 HTTP payload 含 `"stop":["</think>"]`；
- 默认/on 请求 payload 不含 `stop`；
- 定向测试：**4 passed**；
- `tests/vln/test_server_client.py` 排除仓库既有 `images/` 数量断言后：**65 passed, 1 deselected**。
  - 既有失败：`test_the_four_repository_images_are_all_loadable`（实际 12 张 vs 断言 4 张），与本次修改无关，未修复、未删除图片。

### 3.2 使用 PERF-05 失败样本的离线回归

对 `docs/evidence/vln-carla-perf-05/pair01_off/result.json → rounds[2].decision.raw_model_output`：

| 输入 | Target 块 | `</think>` | 严格解析 | verify | AgentIntent |
|---|---:|---:|---|---|---|
| 原始失败内容 | 2 | 1 | **失败**：duplicate field 'Target' | 失败 | 失败 |
| 模拟 stop 边界（第一个 `</think>` 之前） | 1 | 0 | **通过** | **通过**（B1/RIGHT/RIGHT） | **通过**（parking.move） |

on 的原始第 3 轮内容（1 个块、0 个 tag）不经过任何处理，仍能通过解析。

---

## 4. 真实 CARLA 回归

运行参数与 PERF-05 相同：`carpark_parking`、`w4`/`w3`/yaw `-17.526°`、`park_slot`/`B1`、`max_new_tokens=4096`、`temperature=0.0`、`timeout=360 s`、Kernel Host、现有安全机制。每次运行重新初始化到相同起点，on/off 交错。

| 运行 | 模式 | run_id | 状态 | 轮数/执行段 | 任务墙钟 | 模型总耗时 | 执行墙钟 | 终点距 goal | 泊车 | 碰撞 |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---:|
| pair01 off | off | `perf06-pair01-off-...151804Z` | **PASS** | 3/3 | 42.968 s | 20.829 s | 13.930 s | 0.083 m | **true** | 0 |
| pair01 on | on | `perf06-pair01-on-...151901Z` | **PASS** | 3/3 | 153.866 s | 131.733 s | 13.761 s | 0.083 m | **true** | 0 |
| pair02 off | off | `perf06-pair02-off-...152149Z` | **PASS** | 3/3 | 43.981 s | 21.897 s | 13.739 s | 0.083 m | **true** | 0 |
| pair02 on | on | `perf06-pair02-on-...152240Z` | **PASS** | 3/3 | 135.988 s | 113.910 s | 13.841 s | 0.083 m | **true** | 0 |

### 4.1 任务级汇总

- **on**：2/2 PASS；任务墙钟均值 **144.927 s**（153.866 / 135.988），模型均值 **122.822 s**，执行均值 **13.801 s**。
- **off**：2/2 PASS；任务墙钟均值 **43.475 s**（42.968 / 43.981），模型均值 **21.363 s**，执行均值 **13.835 s**。
- 任务墙钟比约 **3.33×**；模型耗时比约 **5.75×**；执行耗时基本相同（约 13.8 s）。
- 两模式都执行 3 段、16.349 m 净位移，最终 0.083 m / 3.543°，泊车判定 9/9，0 碰撞。
- 所有运行 HTTP 200、`finish_reason=stop`；没有解析失败、verify/AgentIntent 失败、路线仲裁拒绝、安全停车或危险执行。

### 4.2 模型级逐轮结果

| 配对 | 模式 | r1 模型墙钟 | r2 模型墙钟 | r3 模型墙钟 | 严格解析 | r3 输出 token | r3 `Target:` | r3 `</think>` |
|---|---|---:|---:|---:|---|---:|---:|---:|
| pair01 | on | 29.263 s | 45.220 s | 57.250 s | 3/3 | 1133 | 1 | 0 |
| pair01 | off | 9.013 s | 3.155 s | 8.661 s | 3/3 | 161 | 1 | 0 |
| pair02 | on | 21.994 s | 48.614 s | 43.302 s | 3/3 | 846 | 1 | 0 |
| pair02 | off | 9.328 s | 3.187 s | 9.382 s | 3/3 | 176 | 1 | 0 |

- off 的 `meta.model_request.stop` 均为 `["</think>"]`；on 为 `null`。
- 首轮 prompt tokens：on 1500、off 1502，模板分支生效。
- off 第 3 轮不再出现残留 `</think>` 或第二个结论块；全部 6 个 off 轮严格解析、verify、AgentIntent 通过。
- on 6 个轮次全部通过；on 的最终决策仍为 RIGHT，未受 stop 修改影响。

### 4.3 PERF-03 风险复核

| 风险 | 本次结果 |
|---|---|
| 重复结论块 | **0/6 off 轮**（PERF-05 为 2/2 失败轮） |
| 残留 `</think>` | **0/6 off 轮** |
| 严格解析/AgentIntent 失败 | **0/6 off 轮** |
| 模型方向与可执行路线冲突 | 未出现；6/6 轮均为 RIGHT，选中 `w4→w5`、`w6→w7`、`w8→park_entry` |
| 请求很快但无法到达 | 未出现；off 第 3 轮 8.661/9.382 s，仍执行 750 步并完成泊车 |
| 碰撞/危险执行 | 0 碰撞；所有执行段 `success`，Kernel completed |

---

## 5. 证据位置

仓库内：

```text
docs/evidence/vln-carla-perf-06/
├── manifest.json
├── run_summary.txt
├── server_client_and_tests.diff
├── nav_script_changes.txt
├── pair01_on/{result.json, console.log, kernel_bridge_transactions.jsonl, round_*.png, final_photo/}
├── pair01_off/{...}
├── pair02_on/{...}
└── pair02_off/{...}
```

- 旧失败样本：`docs/evidence/vln-carla-perf-05/pair01_off/result.json → rounds[2]`。
- 原始模型输出：`result.json → rounds[*].decision.raw_model_output`、`request.assistant_content`、`reasoning_content`、`usage`、`server_response_id`、`body_sha256`。
- 实际请求参数：`result.json → meta.model_request`，off 含 `"stop":["</think>"]`。
- 车辆状态/执行：`rounds[*].execution.records`、`post_state`、`stop_diagnostics`、`parking_verdict`。
- Kernel：`kernel_bridge_transactions.jsonl`。
- 原始临时目录：`/tmp/m1-vln-perf-06-exec/`（复制件的 `result.json` 中 `observation.image_path` 仍指向 `/tmp` 原路径）。

**未完整保存**：完整 HTTP 响应 body；`result.json` 保存了模型 content、reasoning_content、usage、response id 和请求 body SHA。服务端排队、TTFT、GPU kernel 时间不可得；`model_generation_s` 是服务端自报，不是 GPU profile。

---

## 6. 最终结论与限制

**修复并通过回归。**

- 根因层级已确认：服务端 off 模式 `content` 中的模型生成文本包含 `</think>` + 第二个结论块；客户端原样提取，严格解析器按契约拒绝。
- 最小修复未修改解析器、Prompt、验证器、仲裁或安全机制；仅 off 模式请求增加 `stop=["</think>"]` 生成边界，on 模式 payload 不变。
- 定向测试通过；2 组 CARLA 配对回归全部完成，off 2/2 完成真实泊车，on 2/2 正常，0 碰撞。
- **限制**：仅一个场景、2 组配对（n=2/模式）；未测试动态障碍、redecision、bay11 安全拒绝；未证明对其他 CARLA 帧/场景普遍有效；服务端模板未修改，`stop` 是针对已确认 `</think>` 触发格式的请求层兼容修复。
- 未修改生产默认 `enable_thinking=True`；未 commit/push；未重启服务。

### 未执行 / 未采集

- 未扩大到更多配对或动态障碍场景（本次完成 2 组即停止）。
- 未修改服务端模板、未重启 Taichu；模板级根因修复未实施。
- 未采集完整 HTTP body、服务端队列、TTFT、GPU kernel、CARLA 渲染耗时。
- 未做显著性/普遍性结论；n=2/模式。
