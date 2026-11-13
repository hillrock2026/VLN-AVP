# M1-VLN-NAV-11C-PREFLIGHT-REVIEW（GLM-5.3 独立准入评审）

Date: 2026-10-17
Reviewer: GLM-5.3（独立复审实例）
评审对象：`docs/M1-VLN-NAV-11C-PREFLIGHT.md` 及其引用的源码与本机状态。
评审性质：只读准入评审。**本评审未发送任何推理请求、未运行任何测试、未启动/停止/重配置服务、
未读取任何凭据值、未重建或执行 Host、未修改任何既有文件**（本报告除外）。

---

## A. 最终裁决

### `ACCEPTED_WITH_NOTES`

preflight 的核心调查结论与可获得的直接证据**一致且质量高**：入口、门控、素材、Host、
服务状态的每一项可核验声明都经本评审独立证实（含评审时实测 `/health`、模型分片字节数、
端点与 API-key 语义源码）。两阶段执行计划在机制上能够验证真实两轮闭环，停止条件（401、
Host 哈希变化、预算上限）明确。**不存在阻断项，负责人可以据此作出有限授权决定。**

未达 `ACCEPTED_FOR_OWNER_AUTHORIZATION` 的唯一原因：调用预算文字存在**内部不一致**的
非阻断缺口（见 C-1）——报告 §8 的"预期影响"一行写"2 次真实模型推理"，与其自身
"1 单轮 + 2 两轮 = 3 次、总上限 4 次"的预算表述矛盾，且"第一候选场景失败"未说明
失败发生在哪个阶段才触发换图重试、重试在剩余预算内包含什么。该缺口不影响授权决定本身
（硬上限 ≤4 已两次明确表述，且报告本身要求负责人在授权时明确预算），但负责人应在授权
文书中用一句话钉死数字与重试规则，避免执行者按"2 次"理解授权范围。

## B. 证据核验表

| # | 事项 | 状态 | 依据 |
|---|---|---|---|
| 1 | 当前模型客户端与真实请求入口 | `VERIFIED` | `server_client.py`：`_CONFIRMED_PORT = 8100` + `CHAT_COMPLETIONS_PATH = "/v1/chat/completions"`（固定 loopback）；`generate_image` 以 `data:` URI 图像 content part 发送，单次 POST、无重试、无重定向——本评审者在前三次评审中已全文审阅该实现，且 `server_client.py` 等 5 个生产文件当前 SHA-256 与 NAV-11A/11B 已审状态逐字节一致 |
| 2 | 真实模型门控 | `VERIFIED` | `VLN_ZDTAICHU_NAV_09`/`VLN_ZDTAICHU_NAV_10` 分别存在于 `test_vln_nav_09.py`/`test_vln_nav_10.py`（grep 确认）；`VLN_ZDTAICHU_NAV_11C` 全仓不存在、`tests/integration/test_vln_nav_11c.py` 不存在——与"计划新增、尚未执行"一致；本评审 shell 无任何 `VLN_*` 环境变量 |
| 3 | 服务健康状态与认证不确定性 | `VERIFIED`（健康）/ `SUPPORTED_BY_EXISTING_EVIDENCE`（认证） | 本评审实测 `GET /health`（不触发推理）：`status=ok`、`model=ZDTaichu5.0-9B`、`model_path=/home/gaosong/models/ZDTaichu5.0-9B`、`device=cuda:0`、分层 device_map——与报告逐项一致。"服务进程环境含 `API_KEY` 变量"为报告自述：验证需触碰凭据，本评审依约束未做，也未读取值。"当前服务是否仍接受无 Authorization 请求"确属未确认：源码证实未设 `VLN_ZDTAICHU_API_KEY` 时**不发送**该 header（`_optional_api_key` + 143-147/255/325-326 行）；NAV-10 RAW 记录 `authorization_header_present=false` 且成功（历史证据） |
| 4 | 图像及指令复用条件 | `VERIFIED` | 两帧图像 SHA-256 本评审复算与报告一致（`da9f9293...`/`07e1c631...`，与我 NAV-10 评审时的独立计算相同）；prompt 934 字符、SHA-256 `3f2746e6...` 为本评审者在 NAV-10 评审时离线独立复算的结果；报告明确要求原样复用、不得修改提示词 |
| 5 | Host 二进制身份与运行方式 | `VERIFIED` | 当前 SHA-256 = `c1236280...5a754c`（本评审复算，与报告及历次记录一致）；存在、可执行、mtime 2026-10-12 22:50:21；CMakeCache 实测：`CMAKE_HOME_DIRECTORY=.../VLN-AVP/runtime_host`、`Release`、`agent-kernel_SOURCE_DIR=.../VLN-AVP/Agent-Kernel`；报告明确"不重建、哈希变化即停"；测试经 `VLN_KERNEL_HOST_EXE` + 既有 `HostClient` 使用，不绕过 Agent-Kernel |
| 6 | 第一轮单次推理计划 | `VERIFIED`（计划机制） | 已认证图像 + 已认证 prompt → 1 次真实 POST → 原样保存 raw → NAV-09 三层 → 既有 Host 路径；四类失败（格式/认证/模型调用/Host 执行）的区分与"失败不报成功"由未改动的既有代码与 NAV-10/11B 测试保证（生产文件哈希一致） |
| 7 | 第二轮真实 Response 反馈路径 | `VERIFIED`（机制）/ `NOT_VERIFIED`（真实推理，属 NAV-11C） | `VisualLoopModelClient`：`Response` → `CompositeObservationEncoder` → `generate_with_feedback`（图像仍走图像字段）→ 第二轮请求携带第一轮真实 Response 的编码文本——该机制经 NAV-11A/11B 测试直接证明；计划新增 HTTP 请求/响应记录（§8.1），足以区分"像反馈的字符串"与"第一轮实际 Response 编码且实际发送"；真实模型下的成立性尚未执行，属 NAV-11C 目标 |
| 8 | 调用预算及失败停止条件 | `SUPPORTED_BY_EXISTING_EVIDENCE`（存在文字缺口） | 硬上限"总 POST ≤ 4"两次明确；但 §8"预期影响：2 次真实模型推理"与 1+2=3 的分项矛盾，且换图重试的触发阶段与内容未定义（见 C-1） |
| 9 | 证据文件与报告保护措施 | `VERIFIED` | 报告列出受保护的既有未提交/未跟踪内容；`Agent-Kernel/`、`runtime_host/` 无改动（本评审 git status 核对为空）；计划写入新证据文件（`VLN_ZDTAICHU_NAV_11C_OUT`，append 模式）不覆盖历史；评审目标文件 `docs/M1-VLN-NAV-11C-PREFLIGHT-REVIEW_GLM53.md` 写入前确认不存在 |

补充核验：模型目录 `/home/gaosong/models/ZDTaichu5.0-9B` 实测 21 个文件，5 个 safetensors
分片字节数与报告逐项一致（4268658872 / 4265727128 / 4215379968 / 3123658752 / 3715076700）；
`zdtaichu_backend.py` 实测 `MODEL_ID = "TaichuAI/ZDTaichu5.0-9B"`、
`MODEL_REVISION = "bc125a9819a421755f4dcebe498eb81c139b65a3"`。revision 与本地 19 GiB 文件的
对应关系依赖既往资产报告（21/21 PASS），本次（含本评审）未重新全量哈希——按任务约束不升级为
前置任务。报告对"健康 ≠ 推理可用"的区分（§7 未确认栏）诚实准确。

## C. 发现的问题

### C-1（MINOR）：调用预算文字内部不一致与重试语义未定义

- **证据**：报告 §8 第 5 条"若第一候选场景失败，最多再尝试另一个已认证图像；总真实 POST
  不超过 4 次"；同节"预期影响：**2 次**真实模型推理（单轮 + 两轮会更多；实际预算需在授权时
  明确）"；§9 授权请求重复"1 + 2 + 换图、总 ≤4"。
- **矛盾点**：(a) "2 次"与分项 1+2=3 及上限 4 直接矛盾；(b) "第一候选场景失败"未定义是
  单轮阶段失败还是两轮阶段失败触发换图；(c) 若两轮阶段中途失败已耗 3 次，剩余 1 次预算
  不足以完成"换图后的完整单轮+两轮"，重试应包含什么未说明。
- **对授权决定的影响**：不影响——硬上限 4 已无歧义，且报告本身要求负责人授权时明确预算；
  但若不澄清，执行者可能按"2 次"或按"换图=完整重跑"理解授权范围。
- **最小修复**：无需改报告正文；负责人在授权文书中钉死一句即可，例如："真实 POST 总上限
  4 次（硬性，达到即无条件停止）；正常路径 3 次（单轮 1 + 两轮 2）；换图重试仅在剩余预算
  内进行（剩余 ≥1 次时可做一次单轮探针，剩余 ≥2 次时可做完整两轮）；报告 §8'2 次'表述作废。"

### C-2（MINOR，记录性）：服务进程 `API_KEY` 变量为报告自述

- **证据**：报告 §3/§7 自述"只观察了变量名，没有读取值"。验证该声明需读取服务进程环境，
  本评审依约束未做。
- **影响**：无。即使变量存在，客户端行为已由源码固定（未配置 `VLN_ZDTAICHU_API_KEY` 时
  不发送 Authorization），首次 401 的停止规则已明确。
- **要求**：无行动。凭据若需要，由负责人通过环境变量提供；任何角色不得读取/打印服务密钥。

无 `MAJOR` 或 `BLOCKER` 问题。

## D. 授权建议

1. **现在是否可以授权一次真实单轮推理？** 可以。入口、图像、指令、Host、服务健康均已
   证实；认证不确定性已作为受控首次请求风险披露，且 401 → 停止并报告的规则明确。
2. **单轮成功后是否可以继续授权两轮真实闭环？** 可以。机制链（真实 Response → 既有编码器
   → 第二轮请求 → NAV-09 → 真实 Host）已被 NAV-11A/11B 测试在替身后端下证明，生产代码
   未变；真实模型下的成立性正是本轮要验证的内容，计划包含 HTTP 级证据记录。
3. **是否需要先澄清最大真实 POST 次数？** 需要——但澄清方式是负责人在授权时用一句话钉死
   （见 C-1 建议措辞），不要求先修订报告。
4. **如果收到 HTTP 401，应该停止并报告什么，不能自行做什么？** 停止全部后续真实请求并
   向负责人报告：请求端点、无 Authorization 的事实、`VLN_ZDTAICHU_API_KEY` 未设置的现状、
   NAV-10 历史无 Authorization 成功的对照。**不得**自行读取服务进程环境中的 `API_KEY` 值、
   不得猜测/伪造凭据、不得重启或重配置服务、不得改写客户端认证逻辑、不得用剩余预算重试。
   凭据只能由负责人决定是否以 `VLN_ZDTAICHU_API_KEY` 方式提供。
5. **本次评审是否确认真实模型多轮闭环已完成？** **没有。** preflight 与本评审均未发送任何
   推理请求；`tests/integration/test_vln_nav_11c.py` 不存在，无 NAV-11C 执行证据。NAV-11C
   只能在授权后按两阶段计划执行并获得真实证据才算完成。

## E. 最小后续动作

**非阻断性缺口路径**：负责人在授权文书中明确（i）真实 POST 总上限与分项预算（建议采纳
C-1 的钉死语句）、（ii）401 停止规则确认、（iii）是否提供 `VLN_ZDTAICHU_API_KEY`、
（iv）允许 `VLN_ZDTAICHU_NAV_11C=1` 运行新门控测试；随后即可授权 NAV-11C 按报告 §8
计划执行。本评审到此停止，不开始 NAV-11C 实施。

---

### 附：本评审执行过的只读命令

`git branch/rev-parse/status`、`sha256sum`（5 个生产文件、Host 二进制、2 帧图像）、
`grep`（server_client.py 端点/API-key 语义、zdtaichu_backend.py 常量、门控变量全仓检索）、
`ls -l /home/gaosong/models/ZDTaichu5.0-9B/`（21 文件/分片字节）、
`curl -s http://127.0.0.1:8100/health`（GET，不触发推理）、
`grep CMakeCache.txt`（构建来源三项）、`env | grep -c VLN_`（确认评审 shell 无门控变量）。
未执行：任何 pytest、任何推理请求、任何服务/Host/GPU 状态变更、任何文件修改（本报告除外）。
