# M1-VLN-REAL-MODEL-05B-R2 — GLM-5.3 针对性独立实施后复审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-05B-R2-RESULT.md` 及其两个代码/测试交付物（DeepSeek，`M1-VLN-REAL-MODEL-05B-R2-EXEC`）
- 评审任务：`M1-VLN-REAL-MODEL-05B-R2-REVIEW`（严格限定范围：HTTP 重定向修复、相关离线测试、客户端兼容性、真实推理状态分类）
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16 ~16:30 CST）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-05B-R2-REVIEW_GLM53.md`（写入前已确认不存在，新建；未覆盖任何既有报告）
- 解释器：`/home/gaosong/anaconda3/bin/python`（Python 3.13.5，与被评审执行环境一致）

---

## 1. 两项独立裁决

| 维度 | 裁定 |
|---|---|
| **A. 代码修复与离线验证（重定向防护）** | **`ACCEPTED_WITH_NOTES`** |
| **B. 真实推理验收** | **`BLOCKED_MISSING_CREDENTIAL`** |

**缺陷计数：BLOCKER 0 / MAJOR 0 / MINOR 1 / NOTE 5。**

维度 B 的裁定不是对代码修复的否定：凭据缺失下停止真实推理是任务书规定动作，真实推理与意图解析均**尚未验收**，不得记为 `REAL_INFERENCE_ACCEPTED`，DeepSeek 报告对此的区分是准确的。维度 A 存在一处报告叙述层面的 MINOR 不精确与若干证据边界（见 §6），均不阻断。

---

## 2. 评审范围与只读声明

**范围**：仅 R2 承诺的有限工作——`_RefuseRedirects`/`_OPENER` 重定向防护、`tests/vln/test_server_client.py` 新增测试、`ZDTaichuServerBackend` 兼容性、`tests/vln` 回归、真实推理状态分类。未扩展为 VLN-AVP 整体架构审计、Agent-Kernel 审计、真实视觉导航评审或执行闭环设计评审。

**实际读取**（全文直读）：`src/vln/vlm/server_client.py`（334 行）、`tests/vln/test_server_client.py`（595 行）、`docs/M1-VLN-REAL-MODEL-05B-R2-RESULT.md`、基线 `docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md` 与 `docs/M1-VLN-REAL-MODEL-05B-R1-REVIEW_GLM53.md`；关联面仅读必要片段：`src/vln/vlm/__init__.py`、`src/vln/vlm/model_client.py`（`ModelCallError` 基类）、`src/vln/vlm/zdtaichu_backend.py:193`（`_build_message_parts` 签名）、`src/vln/intent/model_output.py:130-162`（`parse_model_output` 及 `AgentIntent.from_payload` 委派）、`tests/integration/` 四个文件的门控逻辑。另直读本机标准库 `/home/gaosong/anaconda3/lib/python3.13/urllib/request.py` 的 `build_opener`（:539-569）与 `HTTPRedirectHandler`（:615-722）作为行为判据。

**未执行**：任何真实推理请求（含对 `:8100` 的应用层请求）；读取/探测 API Key 值（仅以 `[ -z "${VAR+x}" ]` 检查评审 shell 中 `VLN_ZDTAICHU_API_KEY` 的存在性，结果 undefined，未读取值）；`/proc/<pid>/environ`；服务启停/重配/重载模型；Agent-Kernel Host/Runtime/Capability/Stub 的启动；依赖安装；`git add/commit/push/reset/clean`。对运行中的 `taichu_server`（pid 3425359）仅做两处定位性只读查询：`readlink /proc/3425359/cwd`（发现服务实际位于仓库外 `/home/gaosong/taichu_server/`，非凭据探测）与 `ss -ltnp` 端口观察。

**唯一写入**为本报告。所有测试运行均带 `PYTHONDONTWRITEBYTECODE=1 -p no:cacheprovider`，零仓库写入；语法检查用 `ast.parse` 替代 `py_compile` 以避免产生字节码文件。

---

## 3. A–F 六项核查逐项结论

### A. 重定向防护的实现正确性 — ✅ 成立（独立证实，非仅凭报告）

| 核查点 | 独立证据 | 结论 |
|---|---|---|
| A1 默认重定向 handler 确被替换 | 标准库 `build_opener` 的 skip 逻辑（`request.py:555-564`：传入实例若是默认类的实例或子类即跳过该默认类）；本机实测 `[type(h).__name__ for h in ...handlers]`：默认 opener 含 `HTTPRedirectHandler`，模块 `_OPENER` 在同一位置为 `_RefuseRedirects`，其余 handler 完全一致 | ✅ |
| A2 `redirect_request` 无条件拒绝 | `server_client.py:203-207`：方法体唯一动作是 `raise ServerClientError(...)`，无任何返回 `Request` 的路径 | ✅ |
| A3 五种重定向码均经该方法 | 标准库 `request.py:722`：`http_error_301 = http_error_303 = http_error_307 = http_error_308 = http_error_302`，且 `http_error_302` 调 `redirect_request`（:699）；本机实测 `HTTPRedirectHandler` 的 `http_error_3xx` 方法恰为这五个 | ✅ |
| A4 异常以可识别形式传播、不可能被转为成功 | `ServerClientError` MRO = `ServerClientError → ModelCallError → Exception`（本机实测），不落入 `_post_once` 的 `HTTPError/URLError/TimeoutError/OSError` 任一 except 分支（`server_client.py:235-250`），原样到达调用方，消息含 `HTTP <code>` 与 `redirect` | ✅ |
| A5 307/308 同受防护 | 见 A3；loopback 测试对 301–308 全五码断言 origin 恰 1 次、target 0 次 | ✅（但见 MINOR-1：报告对默认行为下 307/308 的描述不准确） |
| A6 目标不可能收到带 Authorization 的第二个请求 | 反证脚本重放（§4）：默认 opener 下 `target=1, target_auth=['Bearer marker-not-a-credential']`；修复 opener 下 `target=0, target_auth=[]`。与标准库源码一致：`redirect_request` 默认实现仅剔除 `content-length/content-type`（`request.py:647-648`），`Authorization` 被复制 | ✅ |
| A7 既有约束保留 | 源码直读：`_checked_endpoint`（:116-138）、`_required_api_key`（:141-150，先于 Request 构造，`generate` 中 :326）、`_build_payload`（:153-173）、`_MAX_RESPONSE_BYTES` 上限（:93, :234, :252）、单次 `_OPENER.open` 无重试（:233）均未改动 | ✅ |

**一个报告未提但已证实的细节**：本机 Python 3.13.5 的默认 `redirect_request` 对 **POST + 307/308** 会在方法检查处直接抛 `HTTPError`（`request.py:629-631`），即修复前的默认行为对 307/308 本就不会发出第二个请求；真实暴露面是 301/302/303（POST→GET 改写 + 非内容头复制）。这不削弱修复价值（统一拒绝五种码严格更安全），但报告 §3“包括本会保留 POST 与 Authorization 头的 307/308”与模块 docstring 的表述相比有夸大（docstring 本身只声称 301/302/303 改写为 GET，是准确的）。

### B. 新增测试的有效性 — ✅ 成立

1. **原有 30 例实质保留**：当前文件含 R1 报告 §3 与 R1 评审记录的全部 20 个测试函数（8+4 参数化 = 30 例），断言体逐一在位且实质（payload 字段、头构造、零调用断言、逐字返回、泄漏检查等）；唯一功能改动是替身 fixture 目标 `urlrequest.urlopen` → `server_client_module._OPENER.open`（`test_server_client.py:102`），与生产路径 `_OPENER.open(request, timeout=...)`（`server_client.py:233`）精确一致——该改动是**必要**的，否则 30 个旧替身测试将全部假失败/或真的打到 8100。局限：两文件在工作区均为未跟踪新文件，无 git 字节级基线可比对（见 NOTE-3）。
2. **真正走 HTTP 请求路径**：8 个新函数中 6 个经 `_backend_at`（仅覆写 `_endpoint`，`test_server_client.py:194-204`）驱动真实模块 opener 与真实 socket（`ThreadingHTTPServer` 绑定 `127.0.0.1:0`）；仅 2 个是 handler/opener 结构的直接单元测试，作为补充而非替代。
3. **独立记录源/目标请求数**：origin 与 target 是两个独立替身，各自记录 method/path/`Authorization`；参数化测试断言 `[r["method"] for r in origin.requests] == ["POST"]` 且 `target.requests == []`。
4. **能发现 Authorization 外带**：`test_redirect_target_receives_no_request_and_no_authorization_header` 含非空泛性检查——随后直接向 target 替身发一次成功调用并断言其记录到 `Bearer <key>`，排除“记录器失灵”假阳性。
5. **能发现 3xx 体被当成功**：`pytest.raises(ServerClientError)` + 消息含 `HTTP <code>`/`redirect`；反证重放证明未修复代码恰会“返回重定向跟随后的 200 体作为模型输出”，即该断言在未修复代码上必然失败。
6. **覆盖 301/302/303/307/308**：五码参数化。
7. **缺凭据零请求**：`test_missing_credential_sends_nothing_to_a_live_server` 对真实 socket 断言 `origin.requests == []`；另有 2 个既有零调用测试。
8. **正常/错误行为**：`test_a_normal_response_still_travels_over_a_real_socket`（200，逐字相等，path 为 `/v1/chat/completions`）、`test_an_error_response_still_fails_closed_over_a_real_socket`（401，透传 `error.message`）。
9. **清理**：fixture teardown 逐个 `shutdown()+server_close()`，daemon 线程 + `poll_interval=0.01`；`_RecordingHandler._respond` 吞掉客户端提前断连的 `OSError`。未见影响结论的问题。

### C. 反证实验可信度 — ✅ 成立（本评审原样重放，逐字复现）

R2 引用的反证脚本留存于仓库外 `/tmp/vln-r2-check/mutation_check.py`（mtime 2026-10-16 16:07，在 R2 执行窗口内）。本评审**原样重放**（未改一字，仅 loopback、仅标记密钥 `VLN_MUTATION_CHECK_KEY`、不触碰仓库），输出与报告 §3 引用逐字一致：

```
UNFIXED (default opener)  : origin=1 target=1 target_auth=['Bearer marker-not-a-credential'] outcome=returned '{"contract_version":"1","intent_id":"intent-05b",...}'
FIXED   (module opener)   : origin=1 target=0 target_auth=[] outcome=ServerClientError: inference server returned HTTP 302 redirect; ...
```

- 与当前代码路径一致：脚本 import 的就是 `vln.vlm.server_client` 本体，无传输层替身、无环境变量 monkeypatch；仅进程内临时替换 `_OPENER` 模拟修复前行为。
- 原缺陷**确实可复现**而非推测：默认 opener 下重定向目标收到 1 个带 `Authorization` 的请求，且目标返回的 200 体被当作模型输出原样返回——R1 MINOR-1 的两种后果同时成立，且与标准库源码行为（§3.A6）吻合。
- 该实验足以支撑报告中关于“重定向导致未经授权的第二请求与凭据外带”的风险结论。

### D. 既有契约与兼容性 — ✅ 无回归

- `ZDTaichuServerBackend` dataclass 字段、`endpoint` 属性、`generate()` 契约逐项与 R1 一致；`_RefuseRedirects`/`_OPENER` 为模块私有名。
- `vln.vlm/__init__.py` 未被 R2 触碰（mtime 15:49，R1 时段；导出清单与 R1 报告 §2 一致）。
- 请求体字段（`stream=False`/`max_tokens`/`temperature`/`enable_thinking`/可选 `model`）、`Authorization: Bearer` 头构造、`DEFAULT_TIMEOUT_SECONDS=60.0` 未变；assistant 原文直通（`_assistant_content`）未变。
- 凭据检查仍在 Request 构造前（`server_client.py:324-326`）；HTTP 错误/超时/传输异常/畸形体的失败关闭分支未变。
- 无重试、无备用端点、无输出修补、无 schema 放宽（源码全文直读确认）。
- `parse_model_output`（`model_output.py:138`）与 `AgentIntent.from_payload` 委派（:159）行号引用准确，文件未触碰。

### E. 测试结果与回归结论 — ✅ 数值全部闭合

| 项 | R2 报告 | 本评审独立结果 |
|---|---|---|
| 客户端测试 | 41 passed | **41 passed in 0.33s**（复现，退出码 0） |
| `tests/vln` | 347 passed | **347 passed in 2.65s**（复现，退出码 0） |
| 语法检查 | 通过 | `ast.parse` 两文件 OK（以无写入方式等效复核） |
| 全仓 | 370 passed, 40 skipped | **未重跑**（边界原因见 §4“未执行”）；`--collect-only` 全仓 410 例、integration 63 例，算术精确闭合：370 = 347(vln) + 10(stub_host) + 13(kernel_host 非门控参数化)；40 = 36(kernel_host 门控) + 3(vln_loop_e2e) + 1(taichu_smoke) |
| 修改前基线 | 336 passed | 与 R1 报告 §3 及 R1 评审 §3 的 336 一致；336 + 11 = 347 ✓（无法在不回退文件的前提下重跑，见 NOTE-3） |
| 新增用例 | 11 | `/tmp/vln-r2-check/after.txt`（41 条 collect 清单）与当前收集一致：重定向一节恰 11 例（2 结构测试 + 5 码参数化 + 目标零鉴权 + 真实 socket 正常/错误/缺凭据） |

40 个 skip 全部为既有环境门控（`VLN_KERNEL_HOST_EXE` 未设 → kernel_host 36 例 + e2e 3 例跳过；`VLN_ZDTAICHU_SMOKE` 未设 → smoke 1 例跳过；本评审 shell 实测两变量均 unset），**无 R2 新增跳过**。报告把它们全部归于 `test_kernel_host.py` 的表述偏宽（实为 36/40，见 NOTE-1）。报告没有把离线测试成功等同于真实推理成功（§1/§7 的区分明确）。

### F. 真实推理状态分类 — ✅ 准确

- `VLN_ZDTAICHU_API_KEY` 在本评审执行环境中同样 **undefined**（仅存在性检查，未读值），与 R2 §6、R1 §5 相互印证。
- 客户端侧：凭据门在 Request 构造前失败关闭（代码直读）。
- 服务端侧（只读佐证，全部吻合）：`/home/gaosong/taichu_server/server.log` 实测 `size=54580, mtime=2026-10-16 14:25:22`，`chat/completions` 记录 **28** 条——与 R1 时点完全一致、无新增；`ss -ltnp` 显示同一 pid **3425359** 仍在监听 `0.0.0.0:8100`，服务未被触碰。
- 事实区分（依任务书要求逐项落定）：① 客户端代码修复及离线测试**通过**；② 真实模型请求 **0 次**；③ 真实 assistant 输出**未产生**；④ `parse_model_output()` **未执行**（无输入）；⑤ `AgentIntent.from_payload` 校验**未执行**；⑥ 真实推理链路**不可判定为通过**——`BLOCKED_MISSING_CREDENTIAL` 分类正确，未与 `BLOCKED_SERVER_UNAVAILABLE` 混淆。

---

## 4. 实际执行的只读检查与测试命令

均在工作区 `/home/gaosong/Agentic_Program/VLN-AVP`、`PYTHONDONTWRITEBYTECODE=1`、`-p no:cacheprovider` 下执行：

| # | 命令/操作 | 结果 |
|---|---|---|
| 1 | `python -m pytest tests/vln/test_server_client.py -q -p no:cacheprovider` | 41 passed |
| 2 | `python -m pytest tests/vln -q -p no:cacheprovider` | 347 passed |
| 3 | `python -m pytest --collect-only -q -p no:cacheprovider`（全仓 / tests/integration / 各 integration 文件） | 410 / 63 / 49+10+1+3 |
| 4 | `ast.parse` 两交付文件 | OK（零写入的语法复核） |
| 5 | 一次性 Python 片段：`build_opener()` 与 `sc._OPENER` handler 类型对比、`http_error_3xx` 清单、`ServerClientError.__mro__` | 见 §3.A1/A3/A4 |
| 6 | 原样重放 `/tmp/vln-r2-check/mutation_check.py`（R2 留存反证脚本，仓库外、仅 loopback 临时端口、仅标记密钥） | 与报告 §3 输出逐字一致 |
| 7 | `[ -z "${VLN_ZDTAICHU_API_KEY+x}" ]` 存在性检查 | undefined（未读值） |
| 8 | `stat` + `grep -c "chat/completions"` `/home/gaosong/taichu_server/server.log` | 54580 / 14:25:22 / 28 条 |
| 9 | `ss -ltnp | grep 8100`、`readlink /proc/3425359/{cwd,exe}`（仅定位，未读 environ） | 服务存活，实际位置为仓库外 `/home/gaosong/taichu_server` |
| 10 | `git status --porcelain`（相关路径）与 mtime 核对 | `src/vln/vlm/` 整体未跟踪；`server_client.py` 16:06、`test_server_client.py` 16:07、`__init__.py` 15:49（R1 时段，佐证未被 R2 触碰） |

关于第 6 项的边界说明：§3.1.10 禁止“为本次评审创建”临时监听端口；本评审未编写任何新测试，仅**原样重放 R2 会话已留存的离线受控脚本**（属 §4.A 允许的“离线、本地、受控”针对性验证），端口均为 `127.0.0.1` 临时端口且脚本结束即关闭。

**明确未执行的项目**：全仓 `pytest`（会启动 `test_stub_host.py` 的桩宿主子进程，触碰 §3.1.9 的 Stub 启动边界；改以 collect-only + 门控结构分析闭合数值）；修改前 336 基线的重跑（需回退未跟踪文件，被禁止；以 R1 双报告交叉印证）；对 `:8100` 的任何请求；`/tmp/vln-r2-check/mutation_check.py` 之外的任何新脚本。

---

## 5. 缺陷统计

**BLOCKER 0 / MAJOR 0 / MINOR 1 / NOTE 5。**

---

## 6. 缺陷明细（证据与最小建议）

### MINOR-1 报告对默认 opener 在 307/308 下行为的描述不准确

- 级别：MINOR（被评审**报告**的叙述性缺陷；代码与测试无缺陷）
- 位置：`docs/M1-VLN-REAL-MODEL-05B-R2-RESULT.md` §3“包括本会保留 POST 与 Authorization 头的 307/308”
- 证据：本机标准库 `request.py:629-631`——默认 `redirect_request` 对 POST+307/308 直接 `raise HTTPError`（urllib 不支持保留 POST 的跟随），根本不会发出带 Authorization 的第二个请求；实际可被跟随并外带凭据的是 301/302/303。`server_client.py` 自身的 docstring（:30-34）只声称 301/302/303 改写为 GET，是准确的。
- 影响：不影响修复正确性（统一拒绝五种码严格更安全、测试全过）；仅威胁模型叙述有夸大，可能误导后续维护者对修复前风险面的理解。
- 最小建议：后续报告中更正该句为“默认 opener 对 301/302/303 会改写为 GET 并复制 Authorization；对 POST+307/308 抛 HTTPError（同样不会发出第二个请求，但以未受控的传输错误形式）”。无需改代码。

### NOTE-1 “40 skipped 均为 test_kernel_host.py”归属过宽

- 证据：collect-only 各文件 49/10/1/3 + 门控结构（`client` fixture 内 `pytest.skip`，`test_kernel_host.py:47-60`；`test_vln_loop_e2e.py:60`；`test_taichu_smoke.py:58`）。40 = 36(kernel_host) + 3(e2e) + 1(smoke)。
- 影响：数值 40 本身正确、闭合；实质结论（全部既有环境门控、非 R2 新增）成立。仅文件归属表述不精确。
- 建议：后续记录按文件分列。

### NOTE-2 `server.log` 以仓库相对简称引用

- 证据：报告写 `taichu_server/server.log`，实际路径为仓库外 `/home/gaosong/taichu_server/server.log`（`readlink /proc/3425359/cwd` 定位；stat 值 size=54580 / mtime=14:25:22 与报告逐字一致，证明所指为同一文件）。
- 影响：无实质影响；首次核验时会找不到文件（本评审即遇到）。
- 建议：后续引用绝对路径或注明位于仓库外。

### NOTE-3 无法字节级比对“原有 30 例未改动”

- 证据：`src/vln/vlm/` 与 `tests/vln/test_server_client.py` 在 git 中均为未跟踪新文件，无 diff 基线。
- 影响：本评审以 R1 报告 §3 清单 + R1 独立评审记录 + 当前文件直读交叉印证，未发现任何断言弱化或删除（336+11=347 的数量关系亦吻合），但“逐字节未改动”不可证。
- 建议：负责人择机将 R1/R2 交付物纳入版本控制，恢复可审计性。

### NOTE-4 拒绝路径上 3xx 响应对象未显式关闭

- 证据：标准库在 `redirect_request` 返回后才执行 `fp.read(); fp.close()`（`request.py:711-714`）；本实现以异常先行拒绝，跳过该清理，响应对象待 GC 回收。
- 影响：单次调用、回环、`Connection: close` 场景下可忽略（CPython 引用计数会及时回收）；仅当未来把客户端改造为长连接/高频调用时才值得处理。
- 建议：超出 R2 最小范围，留档即可。

### NOTE-5 报告自报的遗留项经抽样核实属实

- `_OPENER` 为模块级可变全局（本评审重放脚本正是利用该点完成反证）；当前环境无 `http_proxy` 等代理变量（默认 opener 的 handler 列表中 ProxyHandler 未绑定任何 scheme 方法），代理外带路径当前不存在。两项均已被 R2 报告 §10.1/§10.3 如实披露并明确留待负责人决策，本评审不要求在本任务内整改（依任务书 §8）。

---

## 7. 对 DeepSeek 报告关键结论的支持/修正/保留

| 报告结论 | 本评审态度 |
|---|---|
| 重定向防护实现方式（替换 handler、单点抛错、opener 复用） | **支持**（标准库源码 + 实测双重证实） |
| 修复前存在“第二请求 + Authorization 外带 + 3xx 体当模型输出” | **支持**（反证脚本原样重放逐字复现） |
| 修复后 origin=1/target=0/明确失败 | **支持**（重放 + 11 例新测试全绿） |
| 既有 30 例保留、无回归、无弱化 | **支持**（41/347 复现；交叉印证；保留 NOTE-3 的可审计性局限） |
| `CODE_FIX_ACCEPTED` | **支持**（本评审裁 `ACCEPTED_WITH_NOTES`，差异仅因 MINOR-1 叙述不精确与证据边界，不构成对修复本身的保留） |
| `BLOCKED_MISSING_CREDENTIAL`、0 次请求、未执行解析/校验 | **支持**（env undefined；server.log mtime/记录数与 R1 完全一致；进程未动） |
| §3 中 307/308 默认保留 POST 的表述 | **修正**（见 MINOR-1） |
| §5 中 40 skipped 的文件归属 | **修正**（见 NOTE-1） |
| §7 中 `taichu_server/server.log` 路径 | **澄清**（见 NOTE-2） |

---

## 8. 最终状态与唯一最重要的下一步

**最终状态**：

- **维度 A：`ACCEPTED_WITH_NOTES`** —— R2 承诺的有限工作（重定向修复、离线测试、兼容性、状态分类）全部完成且证据充分；唯一 MINOR 是报告叙述层面对 307/308 默认行为的夸大，不涉及代码或测试缺陷。
- **维度 B：`BLOCKED_MISSING_CREDENTIAL`** —— 真实推理（请求/输出/解析/校验）均未发生也未验收；本评审未发现与“0 次请求”相矛盾的证据，反而三项独立佐证（环境变量缺失、日志 mtime 与记录数未变、服务进程未动）全部吻合。

**唯一最重要的下一步**：由负责人在受控 shell 中注入 `VLN_ZDTAICHU_API_KEY`（不粘贴进聊天、报告或仓库），按 `docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md` §7 的形态执行**恰好一次**真实调用（无重试、不重启服务、不加载第二份模型），将 assistant 原文逐字交给 `parse_model_output()` 与 `AgentIntent` 权威校验，并按 `REAL_INFERENCE_ACCEPTED` / `REAL_INFERENCE_FAILED` / `REAL_INFERENCE_OUTPUT_REJECTED` 之一如实记录。代码侧已就绪（本评审独立复现 41/347 全绿）。
