# M1-VLN-REAL-MODEL-05B-R2-EXEC — 最小安全修复与单次真实推理验收（结果记录）

- 任务：`M1-VLN-REAL-MODEL-05B-R2-EXEC`（修复 `05B-R1` 的 MINOR-1 HTTP 重定向缺口 + 单次真实推理验收）
- 时间：2026-10-16（本会话；报告生成时刻 `2026-10-16 16:08 CST`）
- 工作目录：`/home/gaosong/Agentic_Program/VLN-AVP`
- 解释器：`/home/gaosong/anaconda3/bin/python`（Python 3.13.5）
- 本文件为新建（写入前已确认 `docs/M1-VLN-REAL-MODEL-05B-R2-RESULT.md` 不存在；未覆盖任何历史报告）

---

## 1. 双维度状态（分开报告，不混用）

| 维度 | 状态 |
|---|---|
| **A. 代码修复（重定向防护 + 离线测试）** | **`CODE_FIX_ACCEPTED`** |
| **B. 真实推理验收** | **`BLOCKED_MISSING_CREDENTIAL`** |

**代码修复通过，真实推理仍未发生**：`VLN_ZDTAICHU_API_KEY` 在本执行环境中不存在，依任务书 §6 立即停止真实推理部分，发送 **0** 次请求，未回退任何替代凭据来源，未执行 `parse_model_output`（无真实输出可解析），未放宽任何 schema。

---

## 2. 修改的文件与变更范围

| 文件 | 类型 | 变更范围 |
|---|---|---|
| `src/vln/vlm/server_client.py` | 修改（该文件在工作区为未跟踪新文件，无提交基线） | 新增私有类 `_RefuseRedirects`（`urllib.request.HTTPRedirectHandler` 子类）与模块级 `_OPENER`；`_post_once()` 由 `urlrequest.urlopen(request, timeout=...)` 改为 `_OPENER.open(request, timeout=...)`；模块 docstring 增加「No redirects」边界条目，`_post_once` docstring 同步。**共 4 处编辑，无其他逻辑改动** |
| `tests/vln/test_server_client.py` | 修改（未跟踪新文件） | ① 现有替身 fixture 的替换目标由 `vln.vlm.server_client.urlrequest.urlopen` 改为 `server_client_module._OPENER.open`（客户端已不再调用模块级 `urlopen`，**否则测试会真的打到 127.0.0.1:8100**）；② 新增 loopback 测试替身（`_RecordingHandler` / `_LocalHttpServer` / `loopback_server` fixture / `_backend_at`）；③ 新增 8 个重定向与回归测试函数（含 5 个参数化，共 11 个用例）；④ 模块 docstring 与 import 同步。**既有 30 个用例的断言与函数体未改动** |
| `docs/M1-VLN-REAL-MODEL-05B-R2-RESULT.md` | 新增 | 本文件 |

**未修改**：`src/vln/vlm/__init__.py`（无公开面变化）、`src/vln/vlm/zdtaichu_backend.py`、`zdtaichu_client.py`、`model_client.py`、`src/vln/intent/**`、`src/vln/ipc/**`、`taichu_server/**`（含 `server.py` / `server.log` / `server.pid` / `start.sh`）、`Agent-Kernel/**`、crontab、依赖与配置文件、任何既有报告。未执行 `git add/commit/push/reset/clean`。

变更规模：`server_client.py` 334 行；`test_server_client.py` 595 行。

---

## 3. 重定向防护实现方式

```python
class _RefuseRedirects(urlrequest.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise ServerClientError(
            f"inference server returned HTTP {code} redirect; refusing to "
            "follow it to an unconfirmed endpoint"
        )

_OPENER = urlrequest.build_opener(_RefuseRedirects())
```

- **标准库局部 opener**：`build_opener(…)` 传入 `HTTPRedirectHandler` 的**子类**，CPython 会跳过默认的 `HTTPRedirectHandler`，其余默认 handler 集合完全保留。已实测：默认 opener 的 handler 为 `[UnknownHandler, HTTPHandler, HTTPDefaultErrorHandler, HTTPRedirectHandler, FTPHandler, FileHandler, DataHandler, HTTPSHandler, HTTPErrorProcessor]`；本模块 opener 仅在 `HTTPRedirectHandler` 位置变为 `_RefuseRedirects`。零新依赖。
- **与 `urlopen` 的差异只有重定向一项**：`_OPENER.open()` 与 `urlopen()` 用同一套 handler、同一 `timeout` 参数、同一默认请求头与请求体，因此请求格式、超时、回环端点限制、鉴权头构造、`from None` 异常链裁剪等**全部不变**。
- **失败关闭**：`redirect_request` 直接抛出 `ServerClientError`（`ModelCallError` 子类），异常沿 `HTTPRedirectHandler.http_error_302 → OpenerDirector._call_chain` 传播，**不会**进入 `redirect_request` 之后的 `self.parent.open(new)`，因此不存在第二个请求；`301/302/303/307/308` 五种码全部经该方法（已实测 `HTTPRedirectHandler` 的 `http_error_*` 只有这五个），**包括本会保留 POST 与 Authorization 头的 307/308**。
- **凭据不会外带**：由于不再产生第二个 `Request`，默认 handler「复制非 Content-* 头（含 `Authorization`）」的行为无从发生。
- **保留既有约束**：`_checked_endpoint()` 白名单、`_required_api_key()` 发送前失败关闭、单次尝试无重试、payload 字段、`_MAX_RESPONSE_BYTES` 上限、assistant 原文直通解析器——均未改动。
- **公开 API 未变**：`ZDTaichuServerBackend` 的构造签名、属性、`generate()` 契约与 `vln.vlm.__init__` 导出逐项不变；`_RefuseRedirects` / `_OPENER` 为私有名。

**修复有效性的反证（非空泛验证，未改动仓库任何文件）**：以一次性脚本把 `sc._OPENER` 换回默认 opener（等价于修复前行为），对同一组 loopback 替身重放该场景：

```
UNFIXED (default opener)  : origin=1 target=1 target_auth=['Bearer marker-not-a-credential']
                            outcome=returned '{"contract_version":"1","intent_id":"intent-05b",...}'
FIXED   (module opener)   : origin=1 target=0 target_auth=[]
                            outcome=ServerClientError: inference server returned HTTP 302 redirect;
                            refusing to follow it to an unconfirmed endpoint
```

即：修复前重定向目标**确实收到了请求并带上了 `Authorization: Bearer <key>`**，且其响应体被当作**成功的模型输出**返回（R1 MINOR-1 描述的两种后果同时成立）；修复后目标零请求、调用明确失败。新增测试因此可捕获该回归，而非空泛通过。

---

## 4. 新增测试（8 个函数 / 11 个用例）与实际结果

新增测试位于 `tests/vln/test_server_client.py` 末尾「HTTP redirects: a 3xx is a failed call, never a hop」一节。重定向相关测试使用**新建的 loopback 隔离替身**（`ThreadingHTTPServer` 绑定 `127.0.0.1:0` 临时端口，`daemon_threads`，teardown `shutdown()+server_close()`），**不依赖外网、不占用 8100 端口**；「origin」与「redirect 目标」是两个独立替身，各自记录 method / path / `Authorization`。

| 任务书 §4 要求 | 对应测试 | 实测结果 |
|---|---|---|
| HTTP 3xx 不触发第二个目标请求 | `test_redirect_fails_the_call_and_never_reaches_the_target`（301/302/303/307/308 参数化，5 例：断言 origin 恰 1 次 POST、target 0 次） | 通过 |
| 重定向目标不收到请求或鉴权头 | `test_redirect_target_receives_no_request_and_no_authorization_header`（target 请求日志为空；随后**直接**调用同一 target 替身证明该替身确能记录到 `Bearer <key>`，排除「记录器失灵」的假阳性） | 通过 |
| 3xx 明确视为调用失败而非模型成功输出 | 同上两测试断言 `pytest.raises(ServerClientError)` + 消息含 `HTTP <code>` 与 `redirect`，并断言异常 repr/str/args **不含**标记密钥与 `Bearer` | 通过 |
| 修复实现本身 | `test_opener_replaces_the_following_redirect_handler`（断言 opener 中 `HTTPRedirectHandler` 的唯一实例是 `_RefuseRedirects`）、`test_redirect_handler_refuses_instead_of_offering_a_new_request`（直接调用 `redirect_request` 抛错，不返回新 Request） | 通过 |
| 缺少凭据时仍不发出 HTTP 请求 | 既有 2 例（替身零调用）+ 新增 `test_missing_credential_sends_nothing_to_a_live_server`（对**真实 loopback socket** 断言 server 收到的请求数为 0） | 通过 |
| 现有正常响应行为未被改变 | `test_a_normal_response_still_travels_over_a_real_socket`（200 + 合法 chat JSON → 返回原文逐字相等、path 为 `/v1/chat/completions`） | 通过 |
| 现有错误响应行为未被改变 | `test_an_error_response_still_fails_closed_over_a_real_socket`（401 + `{"error":{"message":"invalid request"}}` → `ServerClientError` 含 `HTTP 401` 且透传服务器 `error.message`）；既有 401/超时/传输错误/畸形体 7 例全部保留 | 通过 |

密钥仍为标记串 `test-marker-key-not-a-real-credential` + 独立环境变量名 `VLN_TEST_ZDTAICHU_KEY`；真实 `VLN_ZDTAICHU_API_KEY` 从未被读取。

---

## 5. 离线测试实际执行结果（命令 / 退出码 / 数量）

均为本次实际运行（`PYTHONDONTWRITEBYTECODE=1`、`-p no:cacheprovider`）：

| # | 命令 | 结果 | 退出码 |
|---|---|---|---|
| 1 | `/home/gaosong/anaconda3/bin/python -m pytest tests/vln/test_server_client.py -q -p no:cacheprovider` | **41 passed in 0.33s** | 0 |
| 2 | `/home/gaosong/anaconda3/bin/python -m pytest tests/vln -q -p no:cacheprovider` | **347 passed in 2.73s** | 0 |
| 3 | `/home/gaosong/anaconda3/bin/python -m py_compile src/vln/vlm/server_client.py tests/vln/test_server_client.py` | **OK（无输出）** | 0 |
| 4 | `/home/gaosong/anaconda3/bin/python -m pytest -q -p no:cacheprovider`（全仓，附加证据） | **370 passed, 40 skipped in 3.41s** | 0 |

**回归判定**：`tests/vln` 修复前基线为 **336 passed**（本次改动前实测），修复后 **347 passed** = 336 + 11 新增，**既有 336 例全部保持通过，无回归、无删除、无弱化**。`test_server_client.py` 由 30 → 41 例；经 `--collect-only` 比对，原 20 个测试函数（30 个用例）名称与函数体逐项保留，唯一改动是替身 fixture 的替换目标（见 §2）。全仓 40 skipped 为 `tests/integration/test_kernel_host.py`（未设置 `VLN_KERNEL_HOST_EXE`，非本次改动引入）。

---

## 6. 凭据检查结果（仅存在/缺失，不含任何可推断值的信息）

在将要执行真实推理的同一环境（本会话 Bash 执行环境）中检查：

```
VLN_ZDTAICHU_API_KEY: undefined
non-blank: no
```

`[ -n "${VAR+x}" ]` 与去空白后的非空判断均为否。**未**读取其值、长度、前缀/后缀或哈希；**未**检查 `/proc/<pid>/environ`、`start.sh`、`README.md` 或任何其他来源；**未**尝试其他变量名、端口、主机或 API；**未**关闭鉴权或发送未认证请求。

---

## 7. 是否发出真实推理请求：**否，0 次**

- **客户端侧**：凭据门在任何 `Request` 对象构造**之前**失败关闭；本轮**从未**调用 `ZDTaichuServerBackend.generate()` 指向真实端点，也未对 `127.0.0.1:8100` 发出任何应用层请求。
- **服务端侧（只读佐证，未读取日志内容）**：`taichu_server/server.log` 的 `stat` 结果 `size=54580 mtime=2026-10-16 14:25:22`，与 `05B-R1` 时点（`14:25:22`）**完全一致、未被本次任务触碰**；其中 `chat/completions` 记录数经计数为 **28 条**，与 R1 基线 **28 条一致，无新增**（只做计数，未输出日志正文）。
- **进程侧**：既有 `taichu_server`（`ss -ltnp` 显示 `python` pid **3425359** 监听 `0.0.0.0:8100`）全程存活、未启停、未重配；未加载第二份模型权重；未创建任何新服务。（该 `ss` 输出为阶段一确认端口占用情况的只读观察。）

因此真实推理状态记为 **`BLOCKED_MISSING_CREDENTIAL`**，**不是** `BLOCKED_SERVER_UNAVAILABLE`，也**不是**任何形式的推理失败或推理通过。

---

## 8. `parse_model_output()` 与 `AgentIntent` 校验结果

**未执行——不适用。** 没有真实 assistant 输出，因此没有调用 `parse_model_output()`（`src/vln/intent/model_output.py:138`）、也没有进入 `AgentIntent.from_payload()` 这一权威校验入口（`src/vln/intent/agent_intent.py`，`parse_model_output` 第 159 行委派）。未用构造文本替代真实输出，未补字段、未修 JSON、未剥离 think 前缀、未放宽 schema。

（离线测试中，**替身**响应的干净 JSON 经既有链得到 `AgentIntent(intent_id="intent-05b", action="parking.move", target.x=1.5)`；含 `<think>` 前缀的**替身**输出被 `ModelOutputParseError` 拒绝——这是客户端代码证据，**不是**真实推理证据，且未因此修改任何字段或另建解析路径。）

---

## 9. 每项结论的可复现证据

| 结论 | 证据 |
|---|---|
| 重定向防护已实现 | `src/vln/vlm/server_client.py` 的 `_RefuseRedirects` + `_OPENER`；`_post_once` 使用 `_OPENER.open` |
| 默认 opener 的重定向 handler 确已被替换 | 运行 `[type(h).__name__ for h in build_opener().handlers]` 与 `_OPENER.handlers` 对比；并由测试 `test_opener_replaces_the_following_redirect_handler` 固化 |
| 3xx 不再产生第二个请求、目标收不到 Authorization | 4 个 loopback 替身测试（含 5 码参数化）；`origin.requests`/`target.requests` 计数断言 |
| 3xx 被当作调用失败 | 同上断言 `ServerClientError` 且消息含 `HTTP <code>`/`redirect` |
| 修复前确实存在凭据外带与「重定向体当模型输出」 | §3 的一次性反证输出（`UNFIXED: target=1, target_auth=['Bearer ...']`；`FIXED: target=0`） |
| 正常/错误响应行为未变 | `test_a_normal_response_still_travels_over_a_real_socket`、`test_an_error_response_still_fails_closed_over_a_real_socket`，以及既有 30 例全绿 |
| 凭据缺失不发请求 | §6 存在性检查输出；`test_missing_credential_sends_nothing_to_a_live_server`（真实 socket 上 server 收 0 请求） |
| 无重试、不自动跟随 | 既有 `test_client_never_retries_after_a_failure` + 新增重定向断言（origin 恰 1 次） |
| 0 次真实请求 | §7 的 server.log `stat` + 记录计数 + 进程存活；客户端凭据门在请求构造前失败 |
| 回归无退化 | §5 的 4 条命令与数量（336 基线 → 347；30 → 41；全仓 370 passed / 40 skipped） |
| 公开 API 未变 | `vln.vlm.__init__` 未改动；`test_backend_satisfies_the_inference_backend_protocol`、`test_default_credential_variable_is_the_owner_injected_name` 等既有断言保持通过 |
| 工作区边界 | 仅 §2 三个文件被写入；`git status` 显示目标文件仍为未跟踪（无提交/无 reset/无 clean）；`Agent-Kernel/` 未触碰 |

---

## 10. 遗留问题与下一步建议

**遗留风险（本次明确未修，均超出 R2 最小修复范围，留给负责人决策）**

1. **进程级代理变量**：`build_opener()` 在 `getproxies()` 非空时会自动加入 `ProxyHandler`。当前环境中**不存在** `http_proxy`/`https_proxy`/`all_proxy`/`no_proxy`，因此本轮无实际路径；但若将来向该进程注入代理变量，回环请求（含 `Authorization`）可能被转发到代理——与重定向同类的凭据外带风险。建议后续以 `build_opener(ProxyHandler({}), _RefuseRedirects())` 显式禁用代理，或加断言固化「回环地址不得经代理」。**未在本轮擅自改动**（任务书 §4.7 要求不引入非必要行为变更）。
2. **服务端监听面**：`ss` 显示 `taichu_server` 监听 `0.0.0.0:8100`（非仅回环）。客户端侧仅允许 `127.0.0.1`，但服务本身在其他接口可达属服务器配置问题，本任务禁止改动服务配置。
3. **`_OPENER` 为模块级可变全局**：与本轮反证脚本一样，运行期替换 `_OPENER` 即可改变传输行为，当前未加保护（未引入不必要抽象）。
4. **无 TLS**：回环明文传输为既有既定形态，属明确不在本任务范围。
5. **重定向拒绝依赖 urllib handler 的异常传播**：已在 Python 3.13.5 上以真实 socket 实测成立；若未来升级 Python，建议重跑本节 4 个 loopback 测试确认。

**唯一最重要的下一步**：由负责人在受控 shell 中注入 `VLN_ZDTAICHU_API_KEY`（**不要**粘贴进聊天、报告或仓库文件），随后按 `docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md` §7 的形态执行**一次**调用（无重试、不加载第二份模型、不重启服务），将返回的 assistant 原文逐字交给 `parse_model_output()` 与 `AgentIntent` 校验入口，并按 `REAL_INFERENCE_ACCEPTED` / `REAL_INFERENCE_FAILED` / `REAL_INFERENCE_OUTPUT_REJECTED` 之一如实记录。当前代码侧已就绪（41 例客户端测试 / 347 例 `tests/vln` / 全仓 370 passed 全绿）。

---

## 11. 声明

本次**未**：发送任何真实推理请求（0 次）、发送未认证或试探请求、重试或跟随重定向；加载/下载/复制任何模型权重；启动、停止、重启或重配置 `taichu_server`；修改服务器鉴权、密钥、启动脚本、crontab 或监听地址；读取 `/proc/<pid>/environ`、`start.sh`、`README.md` 等处的密钥，或读取/输出/写入任何凭据值（含认证头）；安装依赖或联网获取资产（重定向测试仅使用本机 `127.0.0.1` 临时端口）；修改或推送 `hillrock2026/Agent-Kernel`；执行 `git add/commit/push/reset/clean` 等写操作；放宽 JSON / schema / 意图校验；执行 Host / Runtime / Capability / Stub。

本次唯一写入为 §2 的三个文件，外加测试运行可能产生的 `__pycache__`（已用 `PYTHONDONTWRITEBYTECODE=1` 规避）与 §3 反证脚本（位于仓库外 `/tmp/vln-r2-check/mutation_check.py`，非仓库产物）。现有服务保持原状运行。真实推理部分等待负责人注入凭据后另行执行。
