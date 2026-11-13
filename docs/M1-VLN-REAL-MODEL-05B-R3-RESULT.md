# M1-VLN-REAL-MODEL-05B-R3-EXEC — 单次真实推理与 AgentIntent 验证（结果记录）

- 任务：`M1-VLN-REAL-MODEL-05B-R3-EXEC`
- 时间：2026-10-16（本会话；报告生成时刻 `2026-10-16 16:43 CST`）
- 工作目录：`/home/gaosong/Agentic_Program/VLN-AVP`（分支 `main`，HEAD `a9ef90a`）
- 解释器：`/home/gaosong/anaconda3/bin/python`（Python 3.13.5）
- 本文件为新建（写入前已确认 `docs/M1-VLN-REAL-MODEL-05B-R3-RESULT.md` 不存在；未覆盖任何历史报告）

---

## 1. 最终状态

**`BLOCKED_MISSING_CREDENTIAL`**

- 实际 HTTP 请求尝试次数：**0**
- 真实 assistant 输出：**无**
- 是否调用 `parse_model_output()`：**否**（无真实输出可解析）
- 是否修改代码：**否**
- 后续动作：等待负责人在受控 shell 中安全提供 `VLN_ZDTAICHU_API_KEY` 后重跑本任务

依任务书 §3：凭据缺失 ⇒ 不发送请求、不修改代码绕过凭据要求、不重启服务、不继续反复测试或审计、不使用假密钥或 Mock 冒充真实推理。

---

## 2. 任务目标与执行边界

目标：在 R2 已完成的客户端基础上，执行**一次**真实 ZDTaichu5.0-9B 推理，并把原始 assistant 输出逐字交给既有 `parse_model_output()` 与权威 `AgentIntent` 校验入口。

边界（本次实际遵守）：不重启服务、不加载第二份模型、不重试、不换端点、不改契约、不做架构重构、不做全面审计、不执行 Git 写操作。

---

## 3. 实际使用的 backend、endpoint 与解析入口（本次实测确认，非照抄报告）

以仅导入、零网络、零凭据读取的自检确认（`PYTHONPATH=src python -c ...`）：

| 项 | 实测结果 |
|---|---|
| backend | `vln.vlm.server_client.ZDTaichuServerBackend`（`src/vln/vlm/server_client.py:280`，`generate(self, observation, instruction) -> str` 于 `:313`） |
| endpoint | `http://127.0.0.1:8100/v1/chat/completions`（构造期白名单约束 `127.0.0.1:8100`） |
| 凭据变量名 | `VLN_ZDTAICHU_API_KEY` |
| 请求参数 | `timeout=60.0`、`max_new_tokens=64`、`temperature=0.0`、`enable_thinking=False` |
| 协议兼容 | `isinstance(backend, InferenceBackend)` → `True`（`src/vln/vlm/zdtaichu_client.py:138`） |
| 观测类型 | `PreparedObservation`（`zdtaichu_client.py:67`） |
| 解析入口 | `vln.intent.model_output.parse_model_output(raw_text: str) -> AgentIntent`（`src/vln/intent/model_output.py:138`）；`:159` 委派 `AgentIntent.from_payload(text: str)`（`src/vln/intent/agent_intent.py:224`） |
| 可复用最小合法样例 | `tests/vln/test_server_client.py:47-50` 的 `_VALID_TEXT`（`contract_version="1"` / `action="parking.move"` / `target{x,y,heading}`） |
| R2 重定向防护在位 | `_RefuseRedirects`（`:193`）、`_OPENER`（`:213`）、`_post_once` 使用 `_OPENER.open` |

未做超出本任务所需的仓库遍历。

---

## 4. 凭据可用性状态（不含任何值）

在将要执行真实推理的同一 shell 中检查：

```
VLN_ZDTAICHU_API_KEY: undefined
non-blank: no
```

仅使用 `[ -n "${VAR+x}" ]` 与去空白后的非空判断，**未**输出/记录变量值、长度、前后缀、哈希或其他可推断信息；**未**读取 `/proc/<pid>/environ`、`start.sh`、`README.md` 或服务日志来寻找密钥；**未**尝试其他变量名、端口、主机或 API。

---

## 5. 请求次数与真实输出

- 请求尝试次数：**0**。本轮**未**调用 `ZDTaichuServerBackend.generate()` 指向真实端点，**未**对 `127.0.0.1:8100` 发送任何应用层请求。
- 真实 assistant 输出：**无**。因此 `parse_model_output()` **未执行**，`AgentIntent.from_payload()` **未执行**，`AgentIntent` 校验结果**不适用**（未用构造文本替代，未补字段、未修 JSON、未放宽 schema）。
- 服务端只读佐证（未读取日志正文）：

| 证据 | 本次观测 | 与 R2 时点对比 |
|---|---|---|
| `/home/gaosong/taichu_server/server.log` | `mtime=2026-10-16 14:25:22`，`size=54580` | **完全一致，未被触碰** |
| 该日志中 `chat/completions` 记录数（仅计数） | **28** | 与 R2 记录的 28 一致，**无新增** |
| 服务进程 | `ss -ltnp` 显示 `python` pid **3425359** 监听 `0.0.0.0:8100` | 与 R2 一致，未启停、未重配、未加载第二份模型 |

---

## 6. 各验证层级的明确区分（不合并为笼统“集成成功”）

| 层级 | 本次状态 | 依据 |
|---|---|---|
| 真实模型推理 | **未发生（0 次请求）** | 凭据缺失，发出前失败关闭；server.log 无新增记录 |
| Mock / Stub 测试 | 本次**未新增、未运行**（R2 已有 41 例离线替身测试通过，其证据为代码证据） | R2 记录 |
| 文本输入验证 | **未执行**（无真实请求，故无文本推理结果） | 本次无请求 |
| 真实图像输入验证 | **未执行**（且 `ZDTaichuServerBackend` 对内存图像显式拒绝，服务器需 URL/path/base64） | 源码 `server_client.py:313` 附近逻辑 |
| Agent-Kernel 执行验证 | **未执行**，也不在范围内 | 任务书 §9 |

以上任何一层均**不得**据此声称已完成真实视觉导航或 Agent-Kernel 闭环。

---

## 7. 是否修改代码

**否。** 本任务无代码变更（任务书 §7「本任务默认不需要代码变更」）。未触碰 `src/vln/**`、`tests/**`、`docs/**`（除本报告）、`configs/**`、`taichu_server/**`、`Agent-Kernel/**`。

工作区状态核验：`git diff --stat` 仍为 8 files / 763 insertions / 13 deletions（与 R2 开工时一致，均为负责人既有未提交改动）；未执行 `git add / commit / push / reset / clean`；未丢弃或重格式化任何既有工作。

---

## 8. 离线测试结果（仅报告实际执行的）

- 本次**未重新运行**离线测试套件：无代码变更，且任务书 §7 明确不重复执行 R2 与 GLM-5.3 评审已充分证明的重定向回归测试，也未发现新问题。
- 本次实际执行的唯一校验为 §3 的**导入自检**（零网络、零凭据读取）：确认 backend/endpoint/协议/解析入口与 R2 交付一致，`exit=0`。
- R2 已实测的离线结论（供参考，非本次重新运行）：`tests/vln/test_server_client.py` 41 passed；`tests/vln` 347 passed（基线 336 + 11）；`py_compile` OK；全仓 370 passed / 40 skipped。

**离线测试通过不等于真实模型推理通过；Mock 测试不代表真实服务已被调用。**

---

## 9. 未解决问题与下一步建议

**唯一阻塞项**：`VLN_ZDTAICHU_API_KEY` 未注入到执行环境（R2、R3 两次均为同一原因）。代码侧已就绪（R2 修复 + 离线全绿），凭据就绪即可执行。

**负责人操作（本任务未执行，也未被授权索取密钥内容）**：在将要运行脚本的受控 shell 中注入该变量（**不要**粘贴到聊天、报告或仓库任何文件），然后执行下面这**一次**调用（最多一次，无重试；不触碰 Host/Runtime/Capability/Stub；可放在仓库外的脚本或用 `python -c`）：

```python
# PYTHONPATH=src；使用 /home/gaosong/anaconda3/bin/python
from vln.vlm import ZDTaichuServerBackend
from vln.vlm.zdtaichu_client import PreparedObservation
from vln.intent import parse_model_output
from vln.intent.agent_intent import AgentIntent  # 权威校验入口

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
print(repr(raw))                     # 逐字记录，不修复
intent = parse_model_output(raw)     # 失败即如实记录具体层级
print(type(intent).__name__, intent.action, intent.intent_id)
print(AgentIntent.from_payload(raw))  # 权威校验路径（等价二次确认）
```

说明：`target` 数值必须来自模型自身，不得补猜；解析失败时按 `ModelOutputParseError` / `ModelOutputShapeError` / `ModelOutputValidationError` 记录具体阶段，**不得重试同一次推理**。成功时报告状态为 `REAL_INFERENCE_ACCEPTED`，但该状态**仅**表示「本次真实文本推理 + AgentIntent 解析验证成功」，**不表示**真实视觉导航成功，也**不表示** Agent-Kernel 已完成执行闭环。

**其他遗留（沿用 R2 记录，本次未修，超出范围）**：① 进程级代理变量会经 `getproxies()` 引入 `ProxyHandler`（当前环境无代理变量，无实际路径）；② `taichu_server` 监听 `0.0.0.0:8100` 而非仅回环（客户端侧仍只允许 `127.0.0.1`）。

---

## 10. 声明

本次**未**：发送任何真实推理请求（0 次）、发送未认证/试探请求或重试；重启、停止或重配 `taichu_server`；加载/下载/复制模型权重；读取或输出任何凭据值（含认证头），也未从 `/proc`、启动脚本、README 或日志中搜寻密钥；修改任何代码、测试、契约或配置；放宽 JSON / schema / 意图校验；执行 Host / Runtime / Capability / Stub；执行任何 Git 写操作；修改或推送 `hillrock2026/Agent-Kernel`。

本次唯一写入为本报告文件（外加导入自检可能产生的 `__pycache__`，已用 `PYTHONDONTWRITEBYTECODE=1` 规避）。现有服务保持原状运行。
