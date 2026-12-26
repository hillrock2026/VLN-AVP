# M1-VLN-PERF-02-RESULT — 固定输入下的 Thinking 延迟对照实验

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：`PASS_WITH_LIMITATIONS`**
- 范围：只做性能与可用性实验。未重启 Taichu/CARLA/Kernel Host，未启动车辆，未修改生产导航配置、仲裁器、安全验证器或 Kernel 授权规则，未 commit/push。

---

## 1. 结论摘要

1. **thinking 控制真实可用，结论为 `CONFIRMED`。** 请求字段 `enable_thinking` 被服务端 `ChatRequest` 接收，进入 `apply_chat_template`，并改变模板渲染结果与生成行为。运行探测中，同一短输入在 `true/false` 下的 `prompt_tokens` 分别为 15/17，`completion_tokens` 为 45/2，`reasoning_content` 长度为 173/0。
2. **正式实验 12/12 有效，无失败、无超时、无重试。** 另有 4 次预热单独记录、不计入统计。
3. **延迟显著且高度一致地下降。**
   - A 正常帧：`71,194 ms → 17,593 ms`，减少 **53,601 ms（−75.3%）**，约 **4.05×**。
   - B 障碍帧：`94,016 ms → 19,743 ms`，减少 **74,273 ms（−79.0%）**，约 **4.76×**。
4. **completion tokens 同步下降。** A `764 → 178`（−586，−76.7%）；B `1007 → 204`（−803，−79.7%）。两臂生成吞吐都在约 **10.1–10.7 tokens/s**，说明耗时下降主要来自生成 token 数下降，而非服务端变快。
5. **两臂都继续满足现有解析与验证契约。** 12/12 HTTP 200、`parse_visual_decision` 成功、`verify_visual_decision` 成功、`to_agent_intent` 成功；两个固定输入在两种配置下都给出 `RIGHT / RIGHT / B1`，`AgentIntent v1` 目标坐标完全一致。
6. **建议进入一次小规模 CARLA 回归，但不得自动切换生产配置。** 当前证据只覆盖两张固定图像和同一种决策结果，不能证明 thinking 关闭后所有导航/拒绝场景仍正确；生产仍应保持 `enable_thinking=True`，直到获得独立授权和 CARLA 证据。

---

## 2. 阶段 A：实际服务与 thinking 控制

### 2.1 当前运行状态

| 项目 | 结果 |
|---|---|
| 服务健康 | `GET http://127.0.0.1:8100/health` → `status=ok` |
| 模型身份 | `/v1/models` → `ZDTaichu5.0-9B`；健康接口 `model=ZDTaichu5.0-9B` |
| 设备 | `device=cuda:0`，`dtype=torch.bfloat16`，层分布 GPU0/GPU1（16/16 层） |
| 服务进程 | PID 5699，`/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python server.py` |
| 请求接口 | 生产 `ZDTaichuServerBackend` → `POST http://127.0.0.1:8100/v1/chat/completions` |
| 鉴权 | 本地 loopback，请求未带 `Authorization`（`authorization_header_present=false`）；未记录任何令牌 |
| 生产配置 | `max_new_tokens=4096`、`temperature=0.0`、`enable_thinking=True`、`stream=false`、`timeout=360 s` |
| 服务状态 | 实验前后健康正常，模型身份未变；未启动、重启或重配 |

> 注意：运行进程的工作目录 `/home/gaosong/taichu_server` 已被删除（`/proc/5699/cwd -> ...(deleted)`），`/health` 报告的模型路径 `/home/gaosong/models/ZDTaichu5.0-9B` 当前也不存在。可读的静态代码/模板副本分别位于 `/home/gaosong/workspace/taichu_server/server.py` 和 `/home/gaosong/workspace/models/ZDTaichu5.0-9B/`。因此“运行代码与静态副本一致”这一结论由运行探测行为支持，而不是由读取已加载模块支持；这是本任务的限制之一。

### 2.2 请求到模板的代码路径

| 层 | 文件 / 位置 | 事实 |
|---|---|---|
| 生产客户端构造 | `scripts/carla_vln_navigate.py:3100-3106`、`:3255-3263` | 生产导航显式构造 `ZDTaichuServerBackend(..., enable_thinking=True)` |
| 客户端 payload | `src/vln/vlm/server_client.py:158-178` | `enable_thinking` 非 `None` 时写入 JSON body；字段名为 `enable_thinking` |
| 客户端发送 | `src/vln/vlm/server_client.py:350-395` | 文本/图像两条路径都使用同一 `_build_payload`；请求只 POST 一次，无重试 |
| 服务端请求模型 | `/home/gaosong/workspace/taichu_server/server.py:362-374` | `ChatRequest.enable_thinking: Optional[bool] = None` |
| 服务端解析 | 同文件 `:415-425` | `enable_thinking = ENABLE_THINKING_DEFAULT if body.enable_thinking is None else body.enable_thinking`，随后传给 `apply_template` |
| 模板调用 | 同文件 `:180-190` | `processor.apply_chat_template(..., **{"enable_thinking": enable_thinking})`；失败才回退到 `chat_template_kwargs` |
| 模板分支 | `/home/gaosong/workspace/models/ZDTaichu5.0-9B/chat_template.jinja:147-153` | `true` 渲染开放的 `<think>\n`；`false` 渲染预闭合的 `<think>\n\n</think>\n\n` |
| 响应切分 | 同文件 `:228-240`、`:470-487` | `enable_thinking=false` 时 `split_thinking` 返回 `("", text)`，整段文本进入 `content`；`true` 时按 `</think>` 分离出 `reasoning_content` |

**没有发现 thinking 预算/长度控制参数。** `ChatRequest` 只有布尔 `enable_thinking`；`max_tokens` 是总生成上限，不是 thinking 预算。因此本任务验证的是 thinking 开关，不是 thinking budget。

### 2.3 本地模板渲染检查（只读）

在 `vln-zdtaichu` 环境用同一模型目录的 processor 渲染同一条短消息：

| `enable_thinking` | 渲染后 prompt tokens | prompt 尾部 |
|---|---:|---|
| `true` | 15 | `...<|im_start|>assistant\n<think>\n` |
| `false` | 17 | `...<|im_start|>assistant\n<think>\n\n</think>\n\n` |

transformers 版本为 `5.3.0`。两个值产生不同模板输出，差 2 个 token。

### 2.4 运行探测（真实请求）

同一短消息 `请只回复：OK`，`max_tokens=64`、`temperature=0.0`、`stream=false`，只切换 `enable_thinking`：

| 指标 | `false` | `true` |
|---|---:|---:|
| HTTP | 200 | 200 |
| wall time | 413.9 ms | 4,612.5 ms |
| `prompt_tokens` | **17** | **15** |
| `completion_tokens` | **2** | **45** |
| `reasoning_content` chars | **0 / null** | **173** |
| content | `OK` | `OK` |

原始请求/响应：`docs/evidence/vln-perf-02/probe_thinking_false.json`、`probe_thinking_true.json`。

运行探测的 `prompt_tokens` 与本地模板渲染完全一致（17/15），且只有 `true` 产生 reasoning 文本。这排除了“字段只被 pydantic 接受、未进入模板/生成”的可能。

### 2.5 正式数据中的交叉验证

正式图像请求中，两臂的 `input_tokens` 稳定为：

- `current_thinking`（`true`）：**1500**
- `no_thinking`（`false`）：**1502**

差值与模板分支一致，且在 12 个正式样本中逐条成立。这是参数在正式测量路径中实际生效的又一证据。

### 2.6 参数结论

**`CONFIRMED`。** 依据同时包含源码路径与运行证据：

- 源码：客户端写入 → 服务端字段 → `apply_chat_template` → 模板分支 → `split_thinking`。
- 运行：同一请求的 prompt token 数、completion token 数、reasoning 字段和 wall time 均随开关改变。
- 正式数据：每一条 `true` 请求 `input_tokens=1500`，每一条 `false` 请求 `input_tokens=1502`。

---

## 3. 阶段 B：最小受控实验

### 3.1 固定输入

两组输入完全复用 PERF-01，来自 `docs/evidence/carla-demo-08a/two_stops/result.json`：

| 用例 | 图像 | 图像 SHA-256 | Prompt |
|---|---|---|---|
| A 正常 | `round_01_frame_6106572.png` | `601c7d88a04f1dd152ef82778aea57f535dd96de8d3798b0aa893b7ebe54710a` | 08A round 1 生产 Prompt，SHA-256 `143d164e4948cbe68458f1327cae59aecf9bcdc1fa39ee5e72ddbb1730473306` |
| B 障碍 | `round_03_frame_6106696.png` | `4175faab5e74ef50b704fb703a504e9f73592fb225bc8b1a7157a9d7d5262899` | 同上（不使用 B 原生 round-3 历史 Prompt） |

12 个正式样本逐条校验：同一用例的图像 SHA 唯一、Prompt SHA 唯一、`image_sha256_matches_frame=true`、`payload_prompt_sha256 == prompt_sha256`。

### 3.2 两臂定义

| 臂 | `enable_thinking` | 说明 |
|---|---:|---|
| `current_thinking` | `true` | 与生产导航当前配置一致 |
| `no_thinking` | `false` | 只改变该布尔字段 |

实际请求 body 的顶层键为 `messages`、`stream=false`、`max_tokens=4096`、`temperature=0.0`、`enable_thinking`；未指定 `model`。两臂除 `enable_thinking` 外，其余请求参数逐条一致（`non_thinking_params_identical=true`）。

### 3.3 请求规模与顺序

- 预热：每个（用例，臂）组合 1 次，共 **4 次**；全部成功，单独记录，不计入统计。
- 正式：3 个随机化区组，每区组包含 4 个组合各 1 次，共 **12 次**。
- 顺序种子：`20261028`；实际顺序见 `ordering.json`。
- 每个时刻最多 1 个基准请求在途；请求间固定间隔 1 s；无自动重试。
- 实测总窗口 620.0 s，12 次请求 wall time 合计 607.6 s；实测请求间隔均为 1.000–1.001 s。

实测顺序：

```text
round 1: A/no, B/no, B/current, A/current
round 2: B/current, B/no, A/no, A/current
round 3: B/no, A/no, A/current, B/current
```

### 3.4 测量与记录

- 复用生产 `ServerImageModelClient` + `ZDTaichuServerBackend` + `generate_and_decide`。
- 复用现有 `ComponentTimers` 与 `install_request_recorder`；记录生产链路的实际请求 body（图像 base64 以长度和 SHA 标记，不落盘原图 base64）和完整原始响应 JSON。
- `request_wall_ms`：生产 `model.generate` 外层耗时；`http_roundtrip_ms`、`image_prepare_ms`、`request_build_ms` 都是它的子集，不能相加。
- `server_generation_ms`：服务端返回 `generation_time` 的原始值按秒换算；字段单位未文档化，和 PERF-01 一样按量级推断。
- `response_parse_ms`：生产 `total_duration_seconds - model_duration_seconds`，覆盖 `parse_visual_decision + verify_visual_decision + to_agent_intent`。
- GPU：正式测量期间以约 1 Hz 采样；每请求另有 `gpu_before` / `gpu_after`。
- 失败请求保留，不重试；本次没有失败样本。
- 在正式实验前做过一次 4 请求的机制自检（`max_new_tokens=2`），只用于验证脚本记录链路，故意不产生有效决策，已隔离在 `pilot_mechanics.json`，不计入任何统计。

---

## 4. 阶段 C/D：结果

### 4.1 逐请求原始结果（正式样本）

| seq | round | case | arm | wall ms | gen ms | in tok | out tok | content chars | reasoning chars | decision | parse/verify/intent |
|---:|---:|---|---|---:|---:|---:|---:|---:|---:|---|---|
| 5 | 1 | A_normal | no_thinking | 17,786 | 17,620 | 1502 | 178 | 337 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 6 | 1 | B_obstacle | no_thinking | 20,061 | 19,890 | 1502 | 204 | 379 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 7 | 1 | B_obstacle | current_thinking | 94,812 | 94,680 | 1500 | 1007 | 204 | 3541 | RIGHT/RIGHT/B1 | Y/Y/Y |
| 8 | 1 | A_normal | current_thinking | 70,080 | 69,930 | 1500 | 764 | 192 | 2726 | RIGHT/RIGHT/B1 | Y/Y/Y |
| 9 | 2 | B_obstacle | current_thinking | 93,054 | 92,900 | 1500 | 1007 | 204 | 3541 | RIGHT/RIGHT/B1 | Y/Y/Y |
| 10 | 2 | B_obstacle | no_thinking | 19,520 | 19,340 | 1502 | 204 | 379 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 11 | 2 | A_normal | no_thinking | 17,737 | 17,600 | 1502 | 178 | 337 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 12 | 2 | A_normal | current_thinking | 70,906 | 70,770 | 1500 | 764 | 192 | 2726 | RIGHT/RIGHT/B1 | Y/Y/Y |
| 13 | 3 | B_obstacle | no_thinking | 19,647 | 19,530 | 1502 | 204 | 379 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 14 | 3 | A_normal | no_thinking | 17,257 | 17,140 | 1502 | 178 | 337 | n/a | RIGHT/RIGHT/B1 | Y/Y/Y |
| 15 | 3 | A_normal | current_thinking | 72,597 | 72,430 | 1500 | 764 | 192 | 2726 | RIGHT/RIGHT/B1 | Y/Y/Y |
| 16 | 3 | B_obstacle | current_thinking | 94,182 | 94,000 | 1500 | 1007 | 204 | 3541 | RIGHT/RIGHT/B1 | Y/Y/Y |

`n/a` 表示接口未提供独立的 reasoning 字段：`enable_thinking=false` 时服务端把整段生成放入 `content`，`reasoning_content=null`，因此不能用 `reasoning_chars` 表示“推理长度”。`content chars` 此时包含模型自己写出的“第一步…第五步”说明与结论块。

### 4.2 统计（n=3 / 组合）

| 用例 / 臂 | wall 均值 | 中位数 | 最小 | 最大 | 标准差 | out tokens 均值 | tokens/s 均值 | parse/verify/intent |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| A current | 71,194.1 ms | 70,905.7 | 70,080.1 | 72,596.5 | 1,282.8 | 764.0 | 10.734 | 3/3/3 |
| A no | **17,593.4 ms** | 17,736.6 | 17,257.3 | 17,786.2 | 292.1 | **178.0** | 10.119 | 3/3/3 |
| B current | 94,015.9 ms | 94,181.7 | 93,054.5 | 94,811.6 | 890.2 | 1,007.0 | 10.712 | 3/3/3 |
| B no | **19,742.8 ms** | 19,647.1 | 19,519.9 | 20,061.4 | 283.2 | **204.0** | 10.334 | 3/3/3 |

`current_thinking` 的 A/B completion tokens 与 PERF-01 完全相同（764/1007），`assistant_content` SHA 也与 PERF-01 逐条一致；耗时均值仅比 PERF-01 高 0.66%（A）和 0.60%（B），说明当前服务/负载状态与基线可比。

### 4.3 两臂差异

| 用例 | wall 差（no − current） | 相对 current | 加速比 | token 差 | token 相对 current |
|---|---:|---:|---:|---:|---:|
| A_normal | **−53,600.7 ms** | **−75.29%** | **4.05×** | −586 | −76.70% |
| B_obstacle | **−74,273.1 ms** | **−79.00%** | **4.76×** | −803 | −79.74% |

- A 的 3 次 current 为 70.08/70.91/72.60 s，3 次 no 为 17.79/17.74/17.26 s；B 的 current 为 94.81/93.05/94.18 s，no 为 20.06/19.52/19.65 s。
- 两臂的 `server_generation_ms` 占 `request_wall_ms` 的 99.20%–99.83%；客户端图像准备、请求构造、解析合计约 0.05 s，不是差异来源。
- 生成吞吐两臂接近（10.12–10.73 tokens/s），而 wall 与 completion tokens 的下降比例高度一致；这与“thinking 产生了额外 completion tokens，因而增加生成时间”一致。

### 4.4 输出与决策差异

- 同一用例、同一臂的 3 次 `assistant_content` SHA 完全相同；不同臂之间不同。temperature=0 下输出确定。
- 4 个（用例，臂）组合的决策字段全部为 `RIGHT / RIGHT / B1`；`Identified as` 全部为 `B1`；`AgentIntent v1` 目标全部为：

```json
{"x": -7.599, "y": -7.6, "heading": -1.8766827314994226}
```

- 文本形态不同：`current_thinking` 的 `content` 只有最终结论块（A 192 字符、B 204 字符，Evidence 为英文）；`no_thinking` 的 `content` 是中文“第一步…第五步 + 结论块”（A 337 字符、B 379 字符），`reasoning_content` 为 null。
- 这是“同一固定输入下决策未发生变化”，**不等于**“导航决策正确”，也不等于 CARLA 执行成功。

### 4.5 GPU 背景负载

| 观测 | GPU0 | GPU1 |
|---|---:|---:|
| 测量前 idle 3 次采样 | 2 / 3 / 3% | 87 / 83 / 83% |
| 正式测量窗口内（598 采样） | 均值 16.31%，范围 2–49% | 均值 86.72%，范围 74–97% |
| `current_thinking` 请求窗口 | 均值 16.51% | 均值 86.84% |
| `no_thinking` 请求窗口 | 均值 15.92% | 均值 86.78% |
| 显存 | 14,409 MiB（基本不变） | 13,722–13,758 MiB |

两臂的 GPU 利用率几乎相同（GPU1 差 0.06 个百分点，GPU0 差 0.59 个百分点），没有观察到“关闭组跑得更快是因为 GPU 更空闲”的证据。GPU1 在无基准请求时仍高占用，这是与 PERF-01 相同的环境限制；绝对耗时仍是“当前负载”下的值，不是空闲 GPU 的理论下限。

---

## 5. 契约与导航可用性（阶段 C）

### 5.1 分层结果

| 检查 | 结果 |
|---|---|
| HTTP 200 | 12/12 |
| 服务端 `decision_status=success` | 12/12 |
| `parse_visual_decision` 成功 | 12/12 |
| `verify_visual_decision` 成功 | 12/12 |
| `to_agent_intent` / `AgentIntent v1` 构造成功 | 12/12 |
| 请求/响应原始记录完整 | 12/12 |
| 失败、超时、重试 | 0 / 0 / 0 |

必须区分：

1. **结构化格式解析成功**：12/12。`parse_visual_decision` 对 `no_thinking` 输出中的“第一步…”说明不敏感，只要求每个必需字段恰好出现一次；6 个关闭组样本都满足。
2. **`AgentIntent v1` 契约通过**：12/12。`to_agent_intent` 由权威构造函数校验，未绕过、未放宽。
3. **导航决策本身正确**：本任务**未验证**。两个固定输入在两种配置下都给出 `RIGHT`，与同一输入的 current 对照及 PERF-01 已记录的 `RIGHT` 一致，但这只是决策一致性，不是导航正确性证明。
4. **真实 CARLA 执行成功**：本任务**未执行**。

### 5.2 安全边界

- 两组都使用同一个 `generate_and_decide`、同一个 `expected_identity=B1`、同一个严格解析/验证器。
- 没有为关闭 thinking 引入绕过验证器的路径，没有修改或放宽生产契约，没有为了提高成功率而修补 JSON。
- `no_thinking` 的输出虽然包含额外说明文字，但仍必须通过原有“每个字段恰好一次、身份匹配、证据非不确定性、位置/方向一致”的检查；本次全部通过。

---

## 6. 明确回答任务问题

1. **当前服务是否支持可验证的 thinking 开关或 thinking 预算控制？**
   支持布尔 `enable_thinking` 开关；未发现 thinking 预算/长度控制字段。`max_tokens` 是总生成上限，不是 thinking 预算。

2. **该控制是否真正传递至服务端生成逻辑并影响生成行为？**
   是。源码路径成立，运行探测和正式数据均证明：`prompt_tokens` 17/15、`completion_tokens` 2/45、`reasoning_content` 0/173；正式图像请求 `input_tokens` 1502/1500。结论 `CONFIRMED`。

3. **开关前后 wall time、completion tokens、reasoning 相关输出及波动如何变化？**
   - A：71.19 s → 17.59 s（−75.3%，4.05×）；tokens 764 → 178；current reasoning 2,726 字符（3 次完全相同），no 的独立 reasoning 字段不可用。
   - B：94.02 s → 19.74 s（−79.0%，4.76×）；tokens 1,007 → 204；current reasoning 3,541 字符（3 次完全相同），no 的独立 reasoning 字段不可用。
   - 重复测量波动小：wall 标准差 A current 1.28 s / no 0.29 s；B current 0.89 s / no 0.28 s。但 n=3，不做统计显著性宣称。

4. **两组输出是否继续符合现有 `AgentIntent v1` 解析和验证契约？**
   是。12/12 解析、验证、意图构造全部通过；两个固定输入的决策字段和意图目标在两臂间一致。

5. **结果是否足以支持开展独立的 CARLA 导航回归？**
   足以支持一次**小规模、受控、实验性**的 CARLA 回归，但不足以支持切换生产配置。建议覆盖正常泊车、障碍恢复和至少一个安全拒绝场景；若 CARLA 中出现任何解析失败、拒绝行为变化、碰撞或安全停车异常，应保留 thinking 生产配置并停止推广。

---

## 7. 最终裁决与建议

**裁决：`PASS_WITH_LIMITATIONS`。**

- 参数结论、12 个正式样本、原始响应、统计和契约检查均满足本任务验收条件；没有制造或丢弃样本。
- 限制：每个组合 n=3；只有两张固定图像且两臂决策相同；GPU1 背景负载高且非空闲；运行服务的源码目录已删除，代码一致性依赖运行行为；关闭组的 reasoning 长度不可单独获得；所有耗时仅代表当前负载，不是空闲基线或生产 SLA。
- **不建议**在本任务中把实验组自动切换为生产配置。生产导航仍保持 `enable_thinking=True`。
- **建议下一步**：在获得授权后，用 08A 两停场景加一个安全拒绝场景做小规模 CARLA 回归（保持其他参数、Prompt、解析链路不变），重点记录端到端时间、解析失败、拒绝行为、碰撞和安全停车。PERF-03（空闲 GPU 复测）可解释绝对延迟，但优先级低于 CARLA 回归。

---

## 8. 交付物与复算

```text
scripts/benchmarks/benchmark_taichu_thinking.py
docs/evidence/vln-perf-02/
├── thinking_raw.jsonl              # 16 条原始记录（4 warmup + 12 measured），含完整原始响应
├── thinking_summary.json           # 机器可读统计
├── analysis.json                   # 不变量、两臂差异、GPU 对齐、逐请求顺序
├── recompute_check.json            # 从 raw 独立复算并与 summary 对比
├── thinking_control_evidence.json  # 参数源码路径 + 本地模板 + 运行探测证据
├── environment.json                # HEAD、工作区计数、服务、GPU、源码哈希、进程
├── ordering.json                   # 随机化区组与种子
├── gpu_idle_before.json
├── gpu_samples.jsonl               # 1 Hz GPU 采样
├── probe_thinking_true.json        # 运行探测原始请求/响应
├── probe_thinking_false.json
├── pilot_mechanics.json            # 4 请求机制自检说明（不计入统计）
└── run_console.log
docs/M1-VLN-PERF-02-RESULT.md
```

复算命令（只读 raw）：

```bash
/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python - <<'PY'
import json, statistics
rows=[json.loads(l) for l in open('docs/evidence/vln-perf-02/thinking_raw.jsonl')]
for case in ('A_normal','B_obstacle'):
    for arm in ('current_thinking','no_thinking'):
        xs=[r['timing_ms']['request_wall_ms'] for r in rows
            if r['phase']=='measured' and r['case_id']==case and r['arm']==arm]
        ts=[r['output_tokens'] for r in rows
            if r['phase']=='measured' and r['case_id']==case and r['arm']==arm]
        print(case, arm, len(xs), statistics.mean(xs), statistics.median(xs),
              min(xs), max(xs), statistics.stdev(xs), statistics.mean(ts))
PY
```

`recompute_check.json` 的 `all_match=true`：A/B 两臂的 `request_wall_ms`、`output_tokens`、`reasoning_chars` 统计与 `thinking_summary.json` 完全一致。

复现正式实验：

```bash
/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python scripts/benchmarks/benchmark_taichu_thinking.py \
  --blocks 3 --warmups-per-combo 1 --sleep-between-s 1.0 --gpu-interval-s 1.0
```

---

## 9. 实际执行的测试与命令

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/benchmarks/benchmark_taichu_thinking.py` | 通过 |
| `python -m pytest tests/vln/test_server_client.py tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py -q` | **253 passed, 1 failed**；失败为既有 `images/` 数量断言（12 vs 4），按任务要求未修复 |
| `python -m pytest tests/vln/test_observation.py tests/vln/test_carla_observation.py tests/vln/test_nav_prompt.py -q` | **111 passed** |
| 正式实验脚本 | 16/16 HTTP 200；12/12 measured 成功；exit 0 |
| `recompute_check.json` | `all_match=true` |

未执行全量 `tests/vln`：既有 `images/` 数量断言失败与本次任务无关，任务明确要求不修复；定向测试已覆盖本次涉及的客户端、解析、验证、意图和观察链路。

---

## 10. 改动边界、状态与未执行项

- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`，分支 `main`。
- 保留了工作区原有修改和未跟踪文件；未执行 `git reset`、强制 checkout、清理、commit 或 push。
- 新增：`scripts/benchmarks/benchmark_taichu_thinking.py`、`docs/evidence/vln-perf-02/`、`docs/M1-VLN-PERF-02-RESULT.md`。
- 未修改：生产导航 Prompt/配置、`enable_thinking=True`、仲裁器、安全验证器、Kernel 授权规则、`src/vln` 生产代码。
- 未重启 Taichu/CARLA/Kernel Host；未停止其他 GPU 进程；未改变系统配置；未训练/微调/量化/替换模型。
- 未触碰 `/home/gaosong/Agentic_Program/Agent-Kernel`。
- 未执行 CARLA 车辆运动或导航回归；未执行 PERF-03；未把实验组切换为生产配置。

**主要限制再次列出：**

1. 每个组合 n=3，统计只具描述性，不宣称普遍性或显著性。
2. GPU1 背景负载约 83–97%，不是空闲基线；两臂负载可比，但绝对延迟不可外推。
3. 只有两张固定图像，且两臂决策相同；未覆盖目标歧义、身份不匹配、安全拒绝等 thinking 可能更有价值的场景。
4. 运行服务的工作目录和 `/health` 模型路径已删除；模板/服务端源码引用自可读副本，运行一致性由探测行为支撑。
5. `generation_time` 单位未在接口文档中明确，沿用 PERF-01 的量级推断。
6. 关闭组的 reasoning 文本与 content 不可分离，`reasoning_chars` 记为不可用；completion tokens 和 content chars 是可靠观测量。
