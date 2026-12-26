# M1-VLN-REAL-MODEL-05B-R1-EXEC — 结果记录

- 任务：`M1-VLN-REAL-MODEL-05B-R1-EXEC`（最小 HTTP 调用链 + 单次真实推理 + 一次解析）
- 时间：2026-10-16（本会话）
- 工作目录：`/home/gaosong/Agentic_Program/VLN-AVP`
- **最终状态：`BLOCKED_MISSING_CREDENTIAL`**
- 本文件为新建（写入前已确认不存在；未覆盖任何文件）

---

## 1. 最终状态

`BLOCKED_MISSING_CREDENTIAL` —— 负责人尚未把 API Key 注入本进程环境（`VLN_ZDTAICHU_API_KEY` 不存在/为空）。依据 §5「如果变量不存在或为空：停止执行，不发送请求」，**本次没有发送任何真实推理请求**，未回退到任何其他方式（未改鉴权、未探测、未加载第二份模型）。

已交付的可用部分：**最小 HTTP 客户端实现 + 30 个离线单元测试全部通过**。凭据一旦注入，链路即可执行（见 §7）。

## 2. 修改的文件

| 文件 | 类型 | 说明 |
|---|---|---|
| `src/vln/vlm/server_client.py` | 新增 | 最小服务器客户端 `ZDTaichuServerBackend`（`urllib.request`，无新依赖）。仅允许 `http://127.0.0.1:8100/v1/chat/completions`；密钥仅从 `VLN_ZDTAICHU_API_KEY` 读取；发送前 fail-closed；单次尝试、无重试；错误输出不含密钥/认证头；返回 assistant 内容原样、不修 JSON、不构造 `AgentIntent` |
| `tests/vln/test_server_client.py` | 新增 | 30 个离线单元测试（全部使用替身 `urlopen`，零网络、零真实密钥） |
| `src/vln/vlm/__init__.py` | 修改 | 按现有约定把新客户端加入包公开面（`ZDTaichuServerBackend`、`ServerClientError`、`MissingCredentialError`、`UntrustedEndpointError`、`UnsupportedServerInputError`、`DEFAULT_SERVER_URL`、`API_KEY_ENV`）并补充 docstring |
| `docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md` | 新增 | 本文件 |

**未**修改：`taichu_server/**`（含 `server.py`、`start.sh`、`README.md`、`server.log`）、crontab、模型权重/缓存、`Agent-Kernel/**`、任何既有报告、任何依赖或配置文件。

## 3. 离线测试结果

```
python -m pytest tests/vln/test_server_client.py -q   ->  30 passed
python -m pytest tests/vln -q                         -> 336 passed（含既有 306，无回归）
python -m py_compile src/vln/vlm/server_client.py tests/vln/test_server_client.py  -> OK
```

覆盖点（对应 §8 要求）：

| 要求 | 测试 |
|---|---|
| 凭据缺失时不发送请求 | `test_missing_credential_fails_before_any_request`、`test_blank_credential_also_fails_before_any_request`（断言 `urlopen` **零调用**） |
| 请求 URL 与路径符合既定限制 | `test_endpoint_is_the_confirmed_loopback_route`；`test_other_endpoints_are_refused`（`0.0.0.0`、`localhost`、8101/8000、https、局域网 IP、带路径/查询）→ 构造期即拒绝 |
| 正确构造请求且不使用真实密钥 | `test_request_uses_the_confirmed_contract_and_returns_raw_content`（`stream=False`、`max_tokens=64`、`temperature=0.0`、`enable_thinking=False`、无 `model` 字段、user/content 文本形状）、`test_thinking_and_model_name_are_configurable`；密钥为标记串 `test-marker-key-not-a-real-credential` |
| 成功响应提取原始 assistant 内容 | 同上，返回值与响应 `content` 逐字相等 |
| 401 / 超时 / 错误响应失败关闭 | `test_http_401_fails_closed_with_one_attempt`、`test_timeout_fails_closed_with_one_attempt`、`test_transport_error_fails_closed_with_one_attempt`、`test_malformed_responses_fail_closed`（4 种畸形体） |
| 异常与日志不泄漏认证信息 | `test_errors_never_leak_the_credential_or_the_auth_header`（断言异常 repr/str/args 均不含密钥、`Bearer`、`Authorization`；同时确认请求头**在内存中**确实按 `Bearer <key>` 构造） |
| 不自动重试 | `test_client_never_retries_after_a_failure`（3 次显式调用 → 恰好 3 次发送，客户端自身不额外发送） |
| 真实输出仍交既有解析器、不绕过校验 | `test_a_clean_answer_parses_through_the_existing_chain`（经 `parse_model_output` 得到合法 `AgentIntent`）、`test_raw_output_is_handed_to_the_existing_parser_unchanged`（含 `<think>` 前缀的输出**原样返回**并被 `ModelOutputParseError` 拒绝，证明客户端不做任何修补） |
| 抽象兼容 | `test_backend_satisfies_the_inference_backend_protocol`（`isinstance(..., InferenceBackend)`，可直接接入现有 `ZDTaichuModelClient`） |
| 导入纯净性 | `test_module_import_pulls_in_no_model_stack_or_http_client_at_import` |

## 4. 是否实际发送了一次真实请求

**否。发送次数 = 0。**

- 凭据门检查（只判断存在性/是否为空，**未读取值**）：`VLN_ZDTAICHU_API_KEY present: False, blank: True`；调用方环境中亦无任何 `VLN_*`/`ZDTAICHU*` 变量。
- 服务端佐证：`taichu_server` pid `3425359` 全程存活未受干预；`server.log` mtime 仍为 `14:25:22`（未变），其中 `chat/completions` 记录数 28 条，全部早于本任务，**无新增请求**。
- 本次未加载任何模型（未产生第二份权重/进程），未创建任何服务。

## 5. 是否得到合法 `AgentIntent`

**否——不适用**：没有真实原始输出，因此**未执行** `parse_model_output`。未用构造文本替代，未放宽校验。

（离线测试已用**替身响应**证明该链路本身可用：干净 JSON → `AgentIntent(intent_id="intent-05b", action="parking.move", target.x=1.5)`；含 think 前缀 → `ModelOutputParseError`。这是客户端代码的证据，**不是**真实推理证据。）

## 6. 直接阻碍

```
真实推理需要凭据：taichu_server 的 check_auth 要求 Authorization: Bearer <API_KEY>（server.py:134-141；日志已实证 401）
本进程环境变量 VLN_ZDTAICHU_API_KEY 不存在或为空（已核对，未读取任何值）
任务禁止从 /proc/<pid>/environ、start.sh、README 等处提取密钥，也禁止关闭鉴权或发送未认证请求
⇒ 依 §5 停止，发送 0 次请求
```

现成链路（除凭据外）已确认可用：服务器支持 `ChatRequest.enable_thinking`（`server.py:373,416`）并将其传入 `apply_template` → `processor.apply_chat_template(..., enable_thinking=…)`（`server.py:180-190`），即 `05A-R1` 修复所指的同一渲染层；`enable_thinking=False` 时服务器返回 `split_thinking(text, False) = ("", text)`，即 `choices[0].message.content` **就是模型完整解码文本**，可直接送入 `parse_model_output`。

## 7. 解除阻塞所需（负责人操作，本任务未实施）

**唯一必要动作**：在将要运行脚本的受控 shell 中注入凭据，例如由负责人在该会话内导出 `VLN_ZDTAICHU_API_KEY`（**不要**粘贴到聊天、报告或本仓库任何文件中），然后运行一次下面的调用。本任务**未**执行该动作，也未被授权索取密钥内容。

凭据就绪后的一次性调用形态（仅一次，无重试；不触碰 Host/Runtime/Capability/Stub）：

```python
# 仓库外脚本或 python -c；PYTHONPATH=src；使用 /home/gaosong/anaconda3/bin/python
from vln.vlm import ZDTaichuServerBackend
from vln.vlm.zdtaichu_client import PreparedObservation
from vln.intent import parse_model_output

backend = ZDTaichuServerBackend(          # 默认 http://127.0.0.1:8100/v1/chat/completions
    max_new_tokens=64, temperature=0.0, enable_thinking=False,
)
raw = backend.generate(
    PreparedObservation(text=(
        "A vehicle is in a simulated parking-lot aisle. A space marked P-07 is "
        "visible ahead-left. Only a text description is available; no camera image "
        "is provided."
    )),
    ("Plan the next parking intent toward P-07. Output exactly one JSON object "
     'with keys contract_version ("1"), intent_id, action ("parking.move") and '
     'target ({"x": ..., "y": ..., "heading": ...}). No markdown fences, no '
     "explanation."),
)
print(repr(raw))                          # 逐字记录，不修复
print(parse_model_output(raw))            # 必然走既有校验链；失败即如实记录
```

注意：真实输出的 `target` 数值来自模型自身，**不得**补猜；若解析失败，按 `ModelOutputParseError` / `ModelOutputShapeError` / `ModelOutputValidationError` 记录具体阶段，不得重试同一次推理。

## 8. 声明

本次**未**：发送任何推理请求（0 次）、发送未认证/试探请求、重试；加载或复制任何模型权重；停止/重启/重配置 `taichu_server`；修改服务器鉴权、密钥、启动脚本、crontab 或监听地址；读取 `/proc/<pid>/environ`、`start.sh`、`README.md` 等处的密钥，或读取/输出/写入任何凭据（含认证头）；安装依赖、下载文件或联网获取资产；修改或推送 `hillrock2026/Agent-Kernel`；执行任何破坏性 Git 操作；放宽 JSON/schema/意图校验；执行 Host/Runtime/Capability/Stub。

本次唯一写入为 §2 列出的四个文件（三个新建 + 一处按现有约定的包导出/文档修改），以及测试运行产生的 `__pycache__`/`.pytest_cache`。现有服务保持原状运行。**未**进入 06 阶段，**未**安排额外报告审计，等待负责人注入凭据后决定。
