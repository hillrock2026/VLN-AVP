# M1-VLN-REAL-MODEL-05B-R1 — GLM-5.3 独立实施后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md` 及其三个代码/测试交付物（DeepSeek，`M1-VLN-REAL-MODEL-05B-R1-EXEC`）
- 评审任务：`M1-VLN-REAL-MODEL-05B-R1-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-05B-R1-REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 两项裁定

| 维度 | 裁定 |
|---|---|
| **A. 05B-R1 客户端实现** | **`ACCEPTED_WITH_NOTES`** |
| **B. 05B 真实推理验收状态** | **`BLOCKED_MISSING_CREDENTIAL`** |

**缺陷计数：BLOCKER 0 / MAJOR 0 / MINOR 1 / NOTE 2。**

真实推理未发生（0 次请求）系凭据缺失下的**规定动作**，不构成实现失败，也不构成推理通过。

---

## 2. 评审范围与只读声明

**实际读取**：`src/vln/vlm/server_client.py`（303 行全文）、`src/vln/vlm/__init__.py`（全文）、`tests/vln/test_server_client.py`（378 行全文）、`docs/M1-VLN-REAL-MODEL-05B-R1-RESULT.md`（全文）；既有接口 `zdtaichu_backend.py`（`_build_message_parts`，05A-R1 评审时已全文直读）、`zdtaichu_client.py`（`InferenceBackend`/`PreparedObservation`）、`model_output.py`；本地 `taichu_server/server.py` 的 `ChatRequest`（:362-373）、`check_auth`（:134-141）、`apply_template`/`gen_kwargs`（:180-190/:318-327）。

**独立运行的离线验证**（`/home/gaosong/anaconda3/bin/python`，`PYTHONDONTWRITEBYTECODE=1` + `-p no:cacheprovider`，零写入）：见 §3。测试经源码确认全部通过 monkeypatch 替身 `urlopen`（`test_server_client.py:87-94`）运行，零网络、零真实密钥（标记串 + 独立测试环境变量名 `VLN_TEST_ZDTAICHU_KEY`）。

**未执行**：任何真实推理请求（含对 `:8100` 的探测）；读取/推断 API Key 实际值（仅以 `[ -n "${VAR+x}" ]` 检查评审 shell 中变量存在性，未读取值）；`/proc/<pid>/environ`；服务启停/配置修改；模型加载；依赖安装；Git 写操作。唯一写入为本报告。

---

## 3. 独立运行的离线测试（命令与结果）

| 命令 | 本评审结果 | 与报告声称对照 |
|---|---|---|
| `python -m pytest tests/vln/test_server_client.py -q` | **30 passed in 0.13s** | ✅ 一致（恰 30 例：3+1+8 参数+…逐项清点吻合） |
| `python -m pytest tests/vln -q` | **336 passed in 2.40s** | ✅ 一致（336 − 30 = 306 既有，无回归；亦解释了此前任务书中"306"的出处） |
| `python -m py_compile src/vln/vlm/server_client.py tests/vln/test_server_client.py` | **OK** | ✅ 一致 |

---

## 4. 关键核实结果（评审任务 §3.2/§4 各项）

### 4.1 请求契约（对本地服务器实际实现核对）✅

客户端载荷字段（`server_client.py:158-168`：`messages`/`stream:False`/`max_tokens`/`temperature`/可选 `enable_thinking`/可选 `model`）与 `taichu_server/server.py` 的 `ChatRequest`（:362-373）**逐字段一致**；`model` 在服务器端有默认值（`MODEL_NAME`），客户端默认省略（不臆造）✅；`temperature=0.0` 经服务器 `gen_kwargs`（:322 `do_sample = bool(temperature and temperature > 0)`）确实产生贪心解码 ✅；`enable_thinking` 流入 `apply_template`（:180-190，即 05A-R1 修复所指同一渲染层）✅；assistant 内容提取路径 `choices[0].message.content`（:231-244）与服务器响应结构一致且逐字返回 ✅。消息结构复用 `_build_message_parts`（与进程内适配器同一校验/形状）✅。

### 4.2 端点限制 ⚠️ 一处理论性缺口（MINOR-1）

构造期白名单（`:111-133`）正确拒绝：非回环主机（`0.0.0.0`/`localhost`/局域网 IP）、其他端口（8101/8000）、其他 scheme（https）、base_url 携带路径/查询/fragment——8 参数测试逐项验证 ✅。**缺口**：`urlopen` 使用默认 opener，**未禁用重定向跟随**——若（且仅若）本地服务器返回 301/302/303，Python 的 `HTTPRedirectHandler` 会将 POST 转 GET 并**保留 Authorization 头**重发到重定向目标。利用前提是回环上的 owner-run 服务器本身恶意/被篡改（无 TLS 但回环流量无远程 MITM 路径），属纵深防御缺口而非现实绕过 → **MINOR**。最小修复：以无重定向的 opener 替代默认行为，或在读取响应后断言 `response.geturl() == self._endpoint`。

### 4.3 凭据保护 ✅

- 环境变量名 `VLN_ZDTAICHU_API_KEY` 与报告一致（`:67`；测试 :128-130 断言）✅
- 缺失/空白均在**任何请求对象构造之前**失败（`:136-145` + `generate` 内顺序 :284-294；两项测试断言 `urlopen` 零调用）✅
- `Bearer` 形式正确且仅在内存构造（`:197`；测试 :309-311 验证头存在同时 :304-307 验证异常 repr/str/args 无密钥/无 `Bearer`/无 `Authorization`）✅
- `from None` 切断异常链使携带头的 Request 对象不进 traceback（`:203-218` 注释明示）✅
- 401 后无匿名重试、无备用端点 ✅（单次尝试由测试 :226-239 固化）
- 结果文件与测试无真实秘密 ✅（本评审全文检查）

### 4.4 原始输出与解析器 ✅

返回值为服务器响应的 assistant 内容**逐字**（无 JSON 修复/字段补齐/围栏剥离/think 裁剪）；客户端不构造 `AgentIntent`、不绕过 `parse_model_output`（测试 :334-355：`<think>` 前缀输出原样返回并被 `ModelOutputParseError` 拒绝；干净 JSON 经既有链解析成功——此为**替身响应**证据，非真实推理证据，报告 §5 已如实区分）✅

### 4.5 接口兼容与导出 ✅

`generate(PreparedObservation, instruction) -> str` 满足 `InferenceBackend`（测试 :330-331 `isinstance` 断言，可直接接入 `ZDTaichuModelClient`）；所有失败均为 `ModelCallError` 子类 → 既有 fail-closed 链适用；`__init__.py` 导出与报告 §2 清单**逐项一致**，无模型栈/网络依赖引入（导入纯净性测试 :358-377 以子进程验证 torch/transformers/vln.client 均未入 `sys.modules`）✅；图像观测被显式拒绝（服务器无法承载内存图像，:285-290）✅；`urllib` 标准库、零新依赖 ✅。

### 4.6 真实推理状态（维度 B）✅ `BLOCKED_MISSING_CREDENTIAL`

- 请求次数 **0**：`server.log` mtime 仍为 14:25:22（未变），其中 `chat/completions` 记录恰 28 条且全部早于本任务（本评审独立复核）；进程 3425359 全程存活未受干预 ✅
- 凭据缺失：`VLN_ZDTAICHU_API_KEY` 在评审 shell 亦未设置（仅存在性检查，未读值；委托方环境为报告自述）✅
- 未加载第二份模型、未改鉴权、未探测、未执行真实输出的 `parse_model_output`（无真实输出存在）✅
- 未回退到进程内 `load_zdtaichu_runtime` 等任何替代路径 ✅

### 4.7 工作区与边界 ✅

15:30 以来仓库内变更恰为：本评审者的 05A-R1 复审报告 + 前置 `05B-RESULT.md` + R1 的三个交付物（`server_client.py`/`test_server_client.py`/`__init__.py` 修改）+ 测试缓存；已跟踪 8 文件 diff（763/13）与 `git reflog`（仅初始 clone）不变；`zdtaichu_backend.py`（15:16，R1 时点）、`zdtaichu_client.py`、`pipeline.py` 等其余源码未动；`Agent-Kernel/` 零变更；`zd_load.log`/模块缓存等历史证据 mtime 未变；`taichu_server/**`（server.py 13:26:05、server.log 14:25:22、server.pid）未触碰。

---

## 5. 缺陷清单

| # | 级别 | 位置 | 问题 | 影响 | 最小修复 |
|---|---|---|---|---|---|
| MINOR-1 | MINOR | `server_client.py:201`（`urlrequest.urlopen` 默认 opener） | 未禁用重定向跟随：本地服务器若返回 301/302/303，urllib 会转 GET 并携带 `Authorization` 头重定向 | 纵深防御缺口；利用前提为回环 owner-run 服务器被篡改，现实风险低 | 使用无重定向 opener 或在响应后断言 `geturl() == endpoint`；并补一条对应测试 |

| # | 级别 | 内容 |
|---|---|---|
| NOTE-1 | NOTE | 无测试固化"不跟随重定向"行为（与 MINOR-1 同源，修复时一并补） |
| NOTE-2 | NOTE | 报告 §4 的"`VLN_ZDTAICHU_API_KEY present: False`"为执行方会话自述；本评审以评审 shell 的存在性检查作旁证（一致），不同会话的环境状态无法逐字回溯 |

---

## 6. 对 DeepSeek 结果记录的事实准确性判断

| 声明 | 裁定 |
|---|---|
| 新增 `server_client.py`（urllib、无新依赖、最小实现） | **确认** |
| 仅允许 `http://127.0.0.1:8100/v1/chat/completions` | **确认**（构造期白名单 + 8 参数拒绝测试） |
| 密钥仅从 `VLN_ZDTAICHU_API_KEY`、缺失/空白在发送前失败关闭 | **确认** |
| 不自动重试、不修改原始内容、不构造/修补 `AgentIntent` | **确认** |
| `__init__.py` 导出修改 | **确认**（与实际 `__all__` 逐项一致，兼容无副作用） |
| 30 个离线测试通过 / `tests/vln` 336 通过 / `py_compile` 成功 | **确认**（本评审独立复现三项全部一致） |
| 真实请求数 0、无真实输出、未执行真实 `parse_model_output` | **确认**（server.log/进程/环境三重佐证） |
| 最终状态 `BLOCKED_MISSING_CREDENTIAL`；未关鉴权/未读密钥/未加载第二份模型/未动 `Agent-Kernel` | **确认**（各边界核验无反证；凭据值从未出现在任何被检材料） |
| §7 凭据就绪后示例未执行 | **确认**（无任何对应运行痕迹；示例本身与客户端接口一致、含逐字记录与既有解析链） |

---

## 7. 未能独立验证的事项

| 项 | 原因 |
|---|---|
| 委托方会话中环境变量的存在性（报告自述） | 会话环境不可回溯；仅评审 shell 旁证一致 |
| 真实服务器的端到端响应行为 | 禁止真实请求（属凭据注入后的受控运行） |
| 服务器侧 `split_thinking` 在 `enable_thinking=False` 下返回完整文本的报告推断 | 基于服务器源码静态核验（:180-190 路由成立），运行时行为待真实请求验证 |

---

## 8. 声明

本次评审未发出任何真实推理请求、未联系推理服务、未读取或推断任何凭据值、未读取 `/proc` 凭据、未启停/修改服务、未加载模型、未安装依赖、未修改任何既有文件、未执行 Git 写操作。唯一写入为本报告（新建，写入前已确认目标路径不存在）。本评审不构成真实推理准入或任何后续阶段授权。

---

*评审结束。*
