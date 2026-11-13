# M1-VLN-REAL-MODEL-05B-R4-EXEC — 免 API Key 客户端修复与单次真实推理（结果记录）

- 任务：`M1-VLN-REAL-MODEL-05B-R4-EXEC`
- 时间：2026-10-16（本会话；报告生成时刻 `2026-10-16 16:55 CST`）
- 工作目录：`/home/gaosong/Agentic_Program/VLN-AVP`（分支 `main`，HEAD `a9ef90a`）
- 解释器：`/home/gaosong/anaconda3/bin/python`（Python 3.13.5）
- 本文件为新建（写入前已确认 `docs/M1-VLN-REAL-MODEL-05B-R4-RESULT.md` 不存在；未覆盖任何历史报告）

---

## 1. 最终状态（两个维度分开报告）

| 维度 | 状态 |
|---|---|
| **A. 代码修复与回归测试** | **`CODE_FIX_ACCEPTED`** |
| **B. 真实推理** | **`REAL_INFERENCE_FAILED`**（即任务书 §8 的 `BLOCKED_SERVICE_ERROR` 情形：代码与测试通过，但真实服务请求被服务端拒绝，未获得 assistant 输出） |

- 真实请求尝试次数：**1**（无重试、无备用 endpoint、无第二种认证方式）
- 是否获得真实 assistant 输出：**否**
- `parse_model_output()` 是否执行：**否**（无输出可解析）
- `AgentIntent` 验证结果：**未执行 / 不适用**
- **关键发现**：运行中的服务**确实要求凭据**（HTTP 401 `Invalid API key`），与"本地服务不需要 API Key"的前提**不一致**（证据与推理链见 §7）

**不得**将代码测试通过表述为真实模型推理成功；两者是独立维度。

---

## 2. 修改的文件及具体原因

| 文件 | 原因 |
|---|---|
| `src/vln/vlm/server_client.py` | 按 §4.1 目标行为，把"缺凭据即拒绝发送"改为"缺凭据即不发送 `Authorization` 头"，以支持负责人指定的本地免 Key endpoint；`_required_api_key()`（缺/空即抛 `MissingCredentialError`）替换为 `_optional_api_key() -> Optional[str]`（缺/空返回 `None`）；`_post_once()` 仅在 key 非 `None` 时加入 `Authorization: Bearer ...`；相应更新模块 docstring 的凭据边界条目、`ZDTaichuServerBackend` docstring 与 `API_KEY_ENV` 注释。**不发送占位密钥、字符串 `None`、空 Bearer 或伪造头** |
| `src/vln/vlm/server_client.py` | 删除 `MissingCredentialError`：其唯一抛出点已不存在，保留一个永不抛出的公开异常类会误导调用方（它宣称的"发送前失败关闭"语义已按负责人要求变更）。私有实现名 `_required_api_key` → `_optional_api_key` 为同一处改动 |
| `src/vln/vlm/__init__.py` | 随上条同步公开面：移除 `MissingCredentialError` 的导入与 `__all__` 条目；docstring 中 `server_client` 说明由 "key from the environment" 改为 "optional key from the environment" |
| `tests/vln/test_server_client.py` | 凭据语义变更后的回归测试：删除 2 个"缺凭据必须拒发"的旧断言，新增/改写为下述 6 项新行为的测试（详见 §5）；并同步模块 docstring |
| `docs/M1-VLN-REAL-MODEL-05B-R4-RESULT.md` | 新增本报告 |

**未修改**：`_RefuseRedirects`、`_OPENER`、`_post_once` 的受控请求路径、`_checked_endpoint` 端点白名单、`_build_payload` 请求字段、`_assistant_content`、超时与无重试语义、`src/vln/intent/**`（解析与契约未动）、`taichu_server/**`、`Agent-Kernel/**`、依赖与配置。未执行任何 Git 写操作。

> 说明：`MissingCredentialError` 的移除是本次唯一的公开面变化。仓库内除 `vln/vlm/__init__.py`、`server_client.py` 与该测试文件外，无任何模块引用它（已全仓检索确认）；该包为 `src/` 布局的内部包，无外部使用者。

---

## 3. 免 API Key 的请求行为（实测）

`VLN_ZDTAICHU_API_KEY` 未配置时：

- 客户端**正常构造并发出**请求（不再前置拒绝）；
- 请求头**不含** `Authorization`（`Content-Type: application/json` 仍在）；
- 不发送占位密钥、`None`、空 `Bearer` 或任何伪造认证信息；
- 请求仍走 `_post_once` → `_OPENER` 的同一受控路径（未改回默认 `urllib` opener）；
- 服务端若以 HTTP 401/403 拒绝，客户端**按失败上报**，不视为成功、不换认证方式重试。

实测（loopback 替身，`tests/vln/test_server_client.py`）：`test_no_credential_still_sends_the_request_without_an_auth_header`、`test_blank_credential_is_treated_as_unset`、`test_no_credential_never_becomes_a_placeholder_or_an_empty_bearer`、`test_no_credential_reaches_a_live_server_without_an_auth_header`（真实 socket 上服务端记录到 1 次 POST 且 `authorization is None`）。

## 4. 显式 API Key 的兼容性（实测）

`VLN_ZDTAICHU_API_KEY` 存在且非空时，行为与修复前一致：`Authorization: Bearer <key>` 正常构造，仅在内存中；错误文本不泄漏该值。实测：`test_configured_credential_is_still_sent_as_bearer`、既有 `test_request_uses_the_confirmed_contract_and_returns_raw_content`（密钥为标记串 `test-marker-key-not-a-real-credential`）、`test_errors_never_leak_the_credential_or_the_auth_header`（断言异常 repr/str/args 不含密钥、`Bearer`、`Authorization`）。

## 5. HTTP 重定向防护是否保持：**保持**

- `_RefuseRedirects`（`server_client.py:193`）、`_OPENER`（`:213`）、`_post_once` 请求路径均未改动；未引入自动重试、跨域跳转或备用 endpoint。
- 无凭据请求**同样**经过该受控路径；重定向拒绝与是否配置凭据无关。
- 实测：既有 5 码参数化测试 `test_redirect_fails_the_call_and_never_reaches_the_target`（301/302/303/307/308，断言 origin 恰 1 次、target 0 次）继续通过；新增 `test_redirect_is_refused_without_a_credential_too`（**无凭据 + 307**，即最可能外带方法/头的码）通过，断言 target 零请求。

## 6. 本次实际运行的测试与结果

均为本次实际执行（`PYTHONDONTWRITEBYTECODE=1`、`-p no:cacheprovider`）：

| # | 命令 | 结果 | 退出码 |
|---|---|---|---|
| 1 | `python -m pytest tests/vln/test_server_client.py -q` | **46 passed** | 0 |
| 2 | `python -m pytest tests/vln -q` | **352 passed** | 0 |
| 3 | `python -m py_compile src/vln/vlm/server_client.py src/vln/vlm/__init__.py tests/vln/test_server_client.py` | **OK** | 0 |
| 4 | `python -m pytest -q`（全仓） | **375 passed, 40 skipped** | 0 |

覆盖本次要求的六种情形：

| 要求 | 测试 | 结果 |
|---|---|---|
| 无 API Key：可构造请求且不加 `Authorization` | `test_no_credential_still_sends_the_request_without_an_auth_header`（1 次发送、头为 `None`）、`test_no_credential_reaches_a_live_server_without_an_auth_header` | 通过 |
| 显式 API Key：仍为 Bearer | `test_configured_credential_is_still_sent_as_bearer` | 通过 |
| 空 API Key：视为未配置、不生成空认证头 | `test_blank_credential_is_treated_as_unset` | 通过 |
| 重定向：有无凭据均拒绝 | 既有 5 码参数化测试 + 新增 `test_redirect_is_refused_without_a_credential_too` | 通过 |
| HTTP 失败不被误判为成功 | 新增 `test_auth_failures_are_never_treated_as_success`（401/403 参数化 → `ServerClientError`，且仅透传服务端 `error.message`）+ 既有 401/超时/传输/畸形体测试 | 通过 |
| 不泄漏认证值 | `test_errors_never_leak_the_credential_or_the_auth_header`、`test_no_credential_never_becomes_a_placeholder_or_an_empty_bearer` | 通过 |

数量变化：`test_server_client.py` 41 → **46**（新增 4 项凭据语义测试 − 删除 2 项旧断言 + 新增 3 例 = +5）；`tests/vln` 347 → **352**；全仓 370 → **375 passed**。既有测试未删除断言、未跳过、未放宽契约。

---

## 7. 单次真实推理：实际结果与关键发现

### 7.1 实际执行

以现有 `ZDTaichuServerBackend`（`max_new_tokens=128`、`temperature=0.0`、`enable_thinking=False`）对 `http://127.0.0.1:8100/v1/chat/completions` 发送**一次**文本观测请求（泊车场景 + 要求输出 `contract_version`/`intent_id`/`action`/`target` 的紧凑 JSON）：

```
endpoint: http://127.0.0.1:8100/v1/chat/completions
credential_configured: False
REQUEST_ATTEMPTED=1
CALL_EXCEPTION: vln.vlm.server_client.ServerClientError
CALL_MESSAGE: inference server returned HTTP 401: Invalid API key
elapsed_s=0.01
RAW_OUTPUT: none
```

- 失败层级：**服务端鉴权（HTTP 401，应用层请求已送达服务）**，不是网络/超时/解析问题；
- 异常类型：`ServerClientError`（`ModelCallError` 子类），消息为服务端自报的 `error.message`；
- 是否获得 assistant 输出：**否**；是否执行解析：**否**；
- 未重试、未换 endpoint、未尝试第二种认证方式、未重启服务。

### 7.2 唯一请求的外部佐证

| 证据 | 请求前 | 请求后 |
|---|---|---|
| `server.log` 中 `chat/completions` 记录数（仅计数） | 28 | **29**（+1，恰为一次） |
| `server.log` mtime / size | `14:25:22` / `54580` | `16:54:59` / `54662` |
| 服务进程 | pid 3425359，`0.0.0.0:8100` | **同一 pid，未重启** |

### 7.3 为什么可判定"服务确实要求凭据"（不读取任何凭据值）

1. 服务源码 `taichu_server/server.py:134-141`：`check_auth()` 在**服务自身的** `API_KEY`（`:53 = os.getenv("API_KEY", "")`）为空时**直接返回**（即不鉴权）；仅当其非空且请求头不匹配时才 `raise PermissionError("Invalid API key")`。
2. 本次无 `Authorization` 头的请求收到 `401` + `type=auth_error` + `message="Invalid API key"`（`:409`/`:495` 的错误返回结构）——即**走进并触发了 `check_auth` 的拒绝分支**。
3. 由此可推断：**运行中的该服务进程的 `API_KEY` 非空**，所以它对无凭据请求返回 401。**未**读取该进程的环境（`/proc` 等）或任何密钥来源来验证这一点——上述结论完全来自源码分支 + 实际响应，不依赖任何凭据值。

### 7.4 与任务前提的差异（需负责人裁定）

任务书声明"当前运行的本地 Taichu 模型服务不需要 API Key"，但实际响应表明该服务**需要**。两种可能：① 该服务是以 `API_KEY` 非空启动的（与"免 Key"预期不符）；② 预期的"免 Key"服务并未以 `API_KEY` 空值运行。**本任务未做任何服务侧改动**（禁止重启/重配），也未尝试任何凭据来源。

同时这也说明：**客户端修复本身是正确且必要的**——免 Key 路径已能真正发出请求，401 被如实上报为失败（而不是被当成成功或被绕过），本次失败发生在服务端，不在客户端。

---

## 8. 各层级状态的明确区分

| 层级 | 本次状态 |
|---|---|
| 真实模型推理 | **已尝试 1 次，被服务端 401 拒绝，未获得输出** |
| Mock / Stub 测试 | 通过（46 项客户端测试，全部为离线替身/loopback 替身，**不代表真实服务成功**） |
| 文本输入验证 | **未完成**（请求已发出但被鉴权拒绝，未产生任何推理结果） |
| 真实图像输入验证 | **未执行**（且 `ZDTaichuServerBackend` 显式拒绝内存图像） |
| Agent-Kernel 执行验证 | **未执行**，不在本任务范围 |

不得把这些层级合并为笼统的"集成成功"。

---

## 9. 未解决问题与下一步建议

**阻塞点不在代码**：客户端已具备免 Key 与带 Key 两种行为，回归测试通过；真实链路被**运行中服务的鉴权**挡住。负责人需择一处理（本任务均未执行、也未被授权执行）：

1. **（推荐，改动最小）** 在受控 shell 中提供该服务所用的 Key：`export VLN_ZDTAICHU_API_KEY=...`（**不要**粘贴进聊天、报告或仓库文件），然后在**新任务**内**新的一次**请求中验证链路。注意本任务的一次请求额度已用完，继续验证需新的授权/任务。
2. **（若确应免 Key）** 由负责人以 `API_KEY` 未设置的方式重启本地服务（`check_auth` 会直接返回），随后同样在**新任务**内验证。本任务禁止自行重启或重配服务。

**待负责人决策的文档不一致**：`docs/M1-VLN-REAL-MODEL-05B-R4-*` 的任务前提"本地服务不需要 API Key"应与实际部署对齐（或明确"当前实例以 Key 启动"），避免后续任务重复误判。

**负责人选定路径（本任务未执行）**：注入 Key 后在**新任务**内重验。以下脚本不打印任何凭据、不做重试、只发一次请求，可直接在负责人的受控 shell 中运行（或用 `python -c` 内联）：

```python
# PYTHONPATH=src；使用 /home/gaosong/anaconda3/bin/python
# 负责人在同一 shell 中先 export VLN_ZDTAICHU_API_KEY=...（勿写入文件/聊天/报告）
from vln.intent import parse_model_output
from vln.intent.agent_intent import AgentIntent
from vln.vlm import ZDTaichuServerBackend
from vln.vlm.zdtaichu_client import PreparedObservation

backend = ZDTaichuServerBackend(max_new_tokens=128, temperature=0.0, enable_thinking=False)
raw = backend.generate(                                  # 恰好一次；失败即停止，不重试
    PreparedObservation(text=(
        "A vehicle is in a simulated parking-lot aisle. A space marked P-07 is "
        "visible ahead and slightly to the left. Only a text description is "
        "available; no camera image is provided."
    )),
    ("Plan the next parking intent toward P-07. Output exactly one JSON object "
     'with keys contract_version ("1"), intent_id, action ("parking.move") and '
     'target ({"x": ..., "y": ..., "heading": ...}). No markdown fences, no '
     "explanation."),
)
print("RAW:", repr(raw))                                  # 逐字，不修补
intent = parse_model_output(raw)                          # 既有解析 + 权威校验
print("INTENT:", intent.contract_version, intent.intent_id, intent.action,
      intent.target.x, intent.target.y, intent.target.heading)
print("AUTHORITATIVE:", AgentIntent.from_payload(raw) == intent)
```

若该 shell 能运行脚本，也可由负责人在自己的 shell 中执行并把上面的输出（`RAW`/`INTENT`/`AUTHORITATIVE` 三行，不含密钥）交回，由此侧据实记录状态。**注意**：本任务的一次请求额度已用尽，重验必须在新的任务授权下进行。

**遗留（沿用 R2/R3 记录，未修，超范围）**：① 进程级代理变量经 `getproxies()` 引入 `ProxyHandler` 的潜在凭据外带路径（当前环境无代理变量）；② 服务监听 `0.0.0.0:8100` 而非仅回环（客户端侧仍只允许 `127.0.0.1`）。

**进入真实视觉输入阶段的条件**：尚不具备。需先完成一次 `REAL_INFERENCE_ACCEPTED`（真实文本推理 + 既有解析与 `AgentIntent` 校验通过），再讨论图像输入。

---

## 10. 声明

本次**未**：重启、停止或重配 `taichu_server`；加载/下载/复制任何模型权重；发送超过 1 次真实推理请求（无重试、无备用 endpoint、无第二种认证方式）；读取、输出或记录任何凭据值，也未从 `/proc`、启动脚本、README、日志或命令历史中搜寻密钥（仅读取 `server.py` 的鉴权**逻辑**用于判定）；修改解析器、`AgentIntent` 契约或任何校验规则；放宽 HTTP 重定向防护或端点白名单；执行 Host / Runtime / Capability / 真实车辆控制；执行任何 Git 写操作；修改或推送 `hillrock2026/Agent-Kernel`；扩展到 Agent-Kernel 并发/生命周期治理。

本次写入：`src/vln/vlm/server_client.py`、`src/vln/vlm/__init__.py`、`tests/vln/test_server_client.py`、本报告（外加仓库外一次性脚本 `/tmp/vln-r4-check/one_real_inference.py`）。测试 `__pycache__` 已用 `PYTHONDONTWRITEBYTECODE=1` 规避。既有未提交工作与 `Agent-Kernel/` 未被触碰。
