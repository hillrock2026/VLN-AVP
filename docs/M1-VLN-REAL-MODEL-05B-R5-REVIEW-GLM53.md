# M1-VLN-REAL-MODEL-05B-R5 — GLM-5.3 独立实施后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-05B-R5-RESULT.md` 及其所声称的全部交付物与执行事实（DeepSeek，`M1-VLN-REAL-MODEL-05B-R5-EXEC`）
- 评审任务：`M1-VLN-REAL-MODEL-05B-R5-REVIEW`（严格限定范围：免 Key 服务配置纠正、一次真实文本推理、既有解析与权威 `AgentIntent` 校验、`0.0.0.0:8100` 免 Key 暴露风险）
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16 ~17:35 CST）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-05B-R5-REVIEW-GLM53.md`（写入前已确认不存在，新建；未覆盖任何既有报告）
- 评审环境：`/home/gaosong/Agentic_Program/VLN-AVP`（HEAD `a9ef90a`，与 R5 执行时一致）；服务端文件位于仓库外 `/home/gaosong/taichu_server/`

---

## 1. 最终裁决

| 维度 | 裁决 |
|---|---|
| **功能验收（配置纠正 + 单次真实文本推理 + 权威解析）** | **通过** |
| **运行安全验收（免 Key × `0.0.0.0` 组合）** | **不通过——需负责人先行处置** |
| **整体裁决** | **`ACCEPTED_WITH_NOTES`** |

**理由（简明）**：R5 的两项核心声称——`SERVICE_CONFIG_CONFIRMED` 与 `REAL_INFERENCE_ACCEPTED`——均获得可独立复核的证据支持：启动脚本的空 `API_KEY` 赋值在控制流上真实生效；服务端日志恰新增 1 条 `127.0.0.1` 的 `200 OK` 推理记录；报告引用的原始输出字符串在本评审中以未修改的既有解析链**离线重放并逐字节复现**了报告所引解析结果。但免 Key 后服务仍监听 `0.0.0.0:8100` 且经 `@reboot` cron 在重启后自动保持该状态，而日志中存在**真实的局域网历史调用者**（`10.64.29.182` 曾成功 POST）——这是未处理、被本次变更显著放大的直接风险。依裁决标准，功能成功不因此抹去，整体记 `ACCEPTED_WITH_NOTES`，监听收敛为负责人**先于常态化运行**的决策项。

---

## 2. 独立核实过的事实与证据（评审者亲自执行/观察）

以下每一项均为本评审亲自执行或直接观察，非转述报告：

| # | 事实 | 证据 |
|---|---|---|
| V1 | R5 报告存在且评审目标文件原不存在 | `docs/` 内恰有 R1–R5 五份 RESULT 与 R1/R2 两份 REVIEW；`M1-VLN-REAL-MODEL-05B-R5-REVIEW-GLM53.md` 写入前不存在 |
| V2 | `start.sh` 当前生效行为：**0** 条非空 `API_KEY` 赋值、**恰 1 条**空赋值且位于第 17 行 | 计数式 `grep -E`（`^\s*export\s+API_KEY=.+` → 0；`^\s*export\s+API_KEY=\s*$` → 17 行） |
| V3 | 备份 `start.sh.r5-backup-20261016-171330` 存在；与当前文件的**结构差异仅一行**——新增的"原值保留"注释行；备份中原生效行恰 1 条且为 `${...}` 展开形式 | 掩码化 diff（对含 `API_KEY` 的行以 `= <MASKED-VALUE>` 遮蔽右侧后比较，**全程未输出任何值**）；形式判定用计数式正则 |
| V4 | 两份脚本 `bash -n` 语法均通过 | 本评审执行 |
| V5 | `export API_KEY=`（第 17 行）位于第 35 行 `nohup python server.py` **之前**，且为无条件空赋值（非 `${VAR:-default}` 形式）——即使调用 shell 有继承值也会被覆盖 | 掩码化全文直读（行 1–38） |
| V6 | `server.py` mtime `13:26`（早于 R5 全程），未被修改；`API_KEY = os.getenv("API_KEY", "")`（:53 区域）、`check_auth()` 空值直接 return / 非空比对 `Authorization`（剥 `Bearer ` 前缀）/ 失配抛 `PermissionError`，两个 completions 端点捕获后返回 401 `auth_error`（:409/:495 区域） | 源码直读 |
| V7 | `HOST` 缺省 `0.0.0.0` 来自**既有配置**：`start.sh:7` `export HOST=${HOST:-0.0.0.0}`（掩码 diff 证明该行未被 R5 改动）+ `server.py:44` + `uvicorn.run(host=HOST)`（:531） | 源码直读 |
| V8 | 服务当前监听 `0.0.0.0:8100`，pid **3910404**，与 `server.pid` 内容一致；`pgrep -af server.py` 恰 1 个服务实例（另一匹配为本评审自身 shell） | `ss -ltnp`、`pgrep` |
| V9 | 模型确已加载于该进程（两卡 12670 + 7146 MiB），单实例 | `nvidia-smi --query-compute-apps` |
| V10 | `server.log`：`chat/completions` 记录共 **30** 条；最后三条依次为 `10.64.29.182 … 200 OK`（历史、重启前）、`127.0.0.1 … 401 Unauthorized`（R4）、`127.0.0.1 … 200 OK`（R5，日志 mtime `17:15:33`）。30 = 28（R2 评审基线）+ 1（R4 401）+ 1（R5 成功） | `stat` + 计数 + 尾部记录直读（uvicorn 访问日志不含认证头，无敏感内容） |
| V11 | R4 留存的一次性脚本 `/tmp/vln-r4-check/one_real_inference.py`（mtime 16:54，R5 未改）：经 `sys.path` 使用 `vln.vlm` 的 `ZDTaichuServerBackend`；**单次** `generate()`、异常即退出无重试；**不设置任何凭据**；只打印 `credential_configured` 布尔、原始输出 `repr`、`PARSE_OK`、`AUTHORITATIVE_OK` | 脚本全文直读 |
| V12 | 客户端 `src/vln/vlm/server_client.py` mtime **16:53**（R4 的变更，早于 R5 的 17:13–17:15 全部动作）：`_optional_api_key()`（:136-149）缺失/空白返回 `None`；`_post_once` 仅在 key 非 `None` 时加 `Authorization`（:225-227）；R2 的 `_RefuseRedirects`/`_OPENER`（:192-212）、`_checked_endpoint` 白名单、单次发送无重试、`generate()` 流程（:317-336）全部在位 | 源码全文直读（两段） |
| V13 | 解析器与契约未被触碰：`model_output.py` mtime 10月13日、`agent_intent.py` mtime 10月12日；`normalize_heading`（agent_intent.py:102-109）把有限弧度包装进 `[-π, π)` 是 `Target.__post_init__` 的既有行为 | `ls -la` + 源码直读 |
| V14 | 报告引用的原始输出字符串经**既有解析链离线重放**（本评审在本地构造同一字符串，不触模型）：输出 `PARSE_OK: AgentIntent 1 parking.move_to_P07 parking.move -1 2 2.4336293856408275`、`AUTHORITATIVE_OK: True`、`heading == 15-4π == True`——与报告 §7.3/§7.4 **逐字节一致** | 本评审执行的离线解析（`json.loads` 对 token 间空白不敏感，故 markdown 呈现的缩进差异不影响结论） |
| V15 | 离线测试复现：`tests/vln/test_server_client.py` **46 passed**、`tests/vln` **352 passed**（与 R4 记录一致，印证 R5"客户端未改、沿用 R4 结论"） | 本评审执行（`PYTHONDONTWRITEBYTECODE=1 -p no:cacheprovider`，零写入） |
| V16 | 无 Git 写操作、既有未提交工作未受触碰：HEAD 仍 `a9ef90a`；已跟踪 8 个修改文件与 R5 前快照完全一致；`src/vln/vlm/`、`Agent-Kernel/` 等仍为未跟踪 | `git status --porcelain` + `git log` |
| V17 | crontab 恰一条：`@reboot sleep 25 && bash /home/gaosong/taichu_server/start.sh >> …/cron.log 2>&1`——机器重启后服务将**自动以免 Key 模式监听 `0.0.0.0`** | `crontab -l` |
| V18 | 局域网历史调用者真实存在：日志第 28 条记录为 `10.64.29.182` 的 `POST /v1/chat/completions 200 OK`（发生在带 Key 时期） | V10 尾部直读 |

**凭据保密声明**：本评审全程未读取、输出、记录任何 `API_KEY` 值；未访问 `/proc/<pid>/environ`（仅 `readlink /proc/3910404/cwd` 之外——本次连这也未做，服务位置由 R5 报告与既有评审记录给出）；所有涉及 `API_KEY` 的文件检查均以掩码/计数方式进行。

---

## 3. 对服务配置纠正的判断（§B 六项）

1. **空 `API_KEY` 免鉴权成立**：`server.py` 的 `check_auth()` 首行 `if not API_KEY: return`（V6），`API_KEY` 为空串时完全跳过校验。
2. **修改真实生效，非表面文本**：空赋值位于 `nohup python server.py` 之前且无条件覆盖继承值（V5）；子进程 `os.getenv("API_KEY","")` 得空串。运行时证实：重启后无 `Authorization` 的请求得到 `200`（V10 第 30 条）。
3. **可恢复性充分**：原行以注释形式原样保留（含原 `${...}` 展开形式，V3），另有时间戳备份；恢复仅需去注释/回拷，两份脚本语法均通过（V4）。
4. **无 Shell 展开/环境继承/控制流陷阱**：`set -u` 下变量已赋值（空）不触发错误；空赋值为普通赋值而非展开（V5）。
5. **R4 401 与启动配置的因果链成立**：R4 的无头请求得到 `401 Invalid API key`（V10 第 29 条 + R4 报告引用的服务端错误结构），结合 `check_auth` 源码可推断当时进程 `API_KEY` 非空；唯一启动来源是 `start.sh`（无 systemd 单元、cron 仅 `@reboot`，V17），其原生效行为 `${...}` 展开（V3）。R5 修正该行后同一客户端同一免 Key 行为即成功——前后对照足以验证纠正有效。**401 值来源的具体路径（调用 shell 环境 vs 展开默认值）无法追溯**，但不影响结论（见 §8 证据缺口）。
6. **结论限定正确**：R5 报告把免 Key 表述为"通过该启动脚本启动时"的属性（§4/§10.3），未声称所有启动方式免 Key——与代码事实一致（手动 `API_KEY=x python server.py` 仍会启用鉴权）。

**判定：`SERVICE_CONFIG_CONFIRMED` 成立。**

## 4. 对真实推理、原始输出与权威解析的判断（§C）

- **请求来自真实服务，非 Mock/Stub**：服务端访问日志在真实端口新增 1 条 `200 OK`（V10）；单实例、模型已加载于 GPU（V8/V9）；日志计数 29→30 与"恰一次"吻合；此后再无 `chat/completions` 记录（mtime 停在 17:15:33，本评审期间未再发出请求）。
- **请求经现有 `ZDTaichuServerBackend` 与指定 endpoint**：一次性脚本直读证实（V11），客户端源码 endpoint 白名单未变（V12）。
- **未配置客户端 Key / 未发送 `Authorization`**：脚本不设置凭据且客户端仅在 key 非 `None` 时加头（V11/V12）；该行为有 R4 测试固化且本评审复跑 46 例全绿（V15）。**边界**：R5 运行时 shell 的环境状态无法事后独立验证（报告称未配置；脚本本会打印 `credential_configured`，但该行未被引用于 R5 报告）——即便当时配置了 key，对已免鉴权的服务结果无影响，仅影响"请求确无认证头"这一定语的证据强度（见 §8）。
- **无隐藏重试/替换输出/Mock**：脚本单次调用、异常即退出（V11）；日志恰 +1；客户端无重试逻辑（V12）。
- **原始输出未经修补**：报告 §7.2 呈现的是多行缩进 JSON 原文；本评审将其**原样**送入未修改的 `parse_model_output` 与 `AgentIntent.from_payload`，结果与报告引用的 `PARSE_OK`/`AUTHORITATIVE_OK` **逐字节一致**（V14）。
- **heading 归一化是既有权威契约**：`normalize_heading` 为 10月12日即存在的 `Target` 构造行为（V13），`15 → 15−4π = 2.4336293856408275` 由契约自动完成，非为迁就本次输出而改。

**判定：`REAL_INFERENCE_ACCEPTED` 在"文本推理 + 既有解析 + 权威校验"范围内成立**；依 R5 报告自身的层级表（§8），它不延伸到真实图像输入与 Agent-Kernel 执行，该限定本评审予以维持。

## 5. 对 `0.0.0.0:8100` 免 Key 暴露风险的独立判断（§D）

1. **是否由本次变更引入/扩大**：监听面 `0.0.0.0` 是服务既有配置（V7），非 R5 引入；但 R5 移除了该暴露面上唯一的访问控制（鉴权），**显著扩大**了既有暴露的实际可达性。
2. **风险是实然的而非理论的**：日志第 28 条证明局域网主机 `10.64.29.182` 曾成功调用推理端点（V18）；免 Key 后同类调用不再需要任何凭据。`@reboot` cron（V17）使该状态跨重启自动持续。
3. **对裁决的影响**：不足以否定功能验收（配置纠正与单次推理的证据独立成立），但足以阻止无条件 `ACCEPTED`——故整体 `ACCEPTED_WITH_NOTES`，且该 NOTE 为**需负责人行动**级别。
4. **建议（本评审未执行任何修复）**：负责人应**先于把免 Key 服务作为常态运行**择一处置——(a) 将监听收敛为回环（`start.sh` 的 `HOST` 缺省改为 `127.0.0.1`，客户端本就只允许回环）；或 (b) 恢复带 Key 模式（用 §3 所述注释/备份恢复）。在此之前，免 Key × `0.0.0.0` 组合应视为临时状态。

## 6. 对任务边界与副作用的判断（§E）

- 修改范围核实：`start.sh`（1 行置空 + 1 行注释 + 备份）、R5 报告、复用的 `/tmp/vln-r4-check/one_real_inference.py`（mtime 仍为 16:54，未被改写）——与报告 §12 一致。
- `server.py`（13:26）、客户端（16:53，R4 所为，非 R5）、`model_output.py`/`agent_intent.py`（10月12/13）均未在 R5 窗口内变动（V6/V12/V13 的 mtime 证据链）。
- 无并行第二实例（V8/V9）；无 Agent-Kernel 相关进程（进程清单仅 `server.py`）。
- 无 Git 写操作、既有未提交工作原样（V16）；未覆盖任何既有报告（V1）。
- 客户端变更的正确归因：R2→R5 之间客户端确有实质变更（免 Key 语义、`MissingCredentialError` 移除、测试 41→46），**全部归属于 R4（16:53）**，R5 窗口（17:13–17:15）内无客户端写入——报告"本任务未修改客户端代码"的表述与事实相符。

## 7. 缺陷与注意事项清单

| 编号 | 级别 | 位置 | 内容 | 最小建议 |
|---|---|---|---|---|
| F-1 | **MAJOR（运行安全，不阻断功能裁决）** | `start.sh`（免 Key）× `HOST=0.0.0.0`（既有）× `@reboot` cron | 局域网未认证可调用推理端点，且有历史局域网调用实证（`10.64.29.182` 200）；状态跨重启自动持续 | 负责人择一：监听收敛为 `127.0.0.1` 或恢复鉴权；在此之前视为临时状态 |
| F-2 | NOTE | R5 报告 §4 计数表 | "API_KEY 出现次数 3"实为**3 行 / 4 次出现**（一行含两次）；关键计数（生效非空 0、生效空 1 且在 :17）准确 | 无需行动；后续计数注明口径 |
| F-3 | NOTE | R5 报告 §7 | R5 实际运行的 stdout（含 `RAW_OUTPUT_REPR` 与 `credential_configured` 行）未落盘为工件，逐字原文仅存在于报告内；本评审以离线重放弥补了"可解析性"一半 | 后续一次性运行建议 `tee` 到 `/tmp` 工件文件 |
| F-4 | NOTE | R5 报告 §5/§6 | GPU 数字、`/health` 响应体、旧进程启动时刻（13:55:29）等为报告单方记录；本评审仅能佐证当前态（GPU 两卡占用、单实例、监听） | 已由 V8–V10 部分佐证，无矛盾迹象 |

**BLOCKER 0 / MAJOR 1 / MINOR 0 / NOTE 3。**

## 8. 证据缺口与无法独立核实的事项（如实标注）

1. **模型原始输出的逐字真实性**：`200 OK` 证明发生了一次成功生成，但"服务端返回的字符串恰为报告 §7.2 所引文本"无法在不发新请求的前提下独立证实（报告 stdout 未落盘，F-3）。本评审完成的是该文本**通过未修改解析链**的等价性验证（V14）——能证明"所引文本与所引解析结果自洽且与现行契约一致"，不能证明"模型确实输出了该文本"。二者共同构成强但不封闭的证据链。
2. **R5 运行 shell 的凭据状态**：无法事后验证当时 `VLN_ZDTAICHU_API_KEY` 确未配置（见 §4；对功能结论无影响，对"确无认证头"的定语是单方陈述）。
3. **旧进程（3425359）的启动时刻与 401 根因中"值来源"的具体路径**：进程已消亡、值不可探查（也不应探查）；因果链靠源码分支 + 前后对照闭合（§3.5）。
4. **全仓 375 passed / 40 skipped**（R4 记录、R5 引用）：本评审未重跑全仓（会启动 integration 桩宿主进程，越出本次评审边界）；已复核的 `46/352` 与 R4 记录一致，全仓数字的算术结构（352+10+13 passed；40 skipped 为既有环境门控）在 R2 评审中已逐项闭合，无矛盾迹象。

## 9. 负责人决策建议（仅限本次任务范围）

1. **（先于一切常态化使用）处置 F-1**：收敛监听或恢复鉴权，二选一；`start.sh` 注释行与备份已提供恢复路径。
2. 若维持免 Key 临时状态：知悉该状态下局域网任意主机可调用模型，并评估 `server.log` 中 `10.64.29.182` 一类历史调用方是否为预期使用方。
3. 后续一次性真实运行落盘 stdout 工件（F-3），使原始输出可被独立审计。

---

## 10. 结论重申

- R5 的 `SERVICE_CONFIG_CONFIRMED` 与 `REAL_INFERENCE_ACCEPTED` 两个状态在各自限定范围内**均获独立证据支持**；"文本推理 → 原始输出 → 既有解析 → 权威 `AgentIntent` 校验"链路首次真实打通。
- 该成功**不**延伸至：真实图像输入、视觉导航、Agent-Kernel 执行闭环、车辆控制——均不在 R5 范围。
- **整体裁决 `ACCEPTED_WITH_NOTES`**：唯一实质性保留是 F-1（免 Key × `0.0.0.0` × 重启持久化 × 局域网历史调用实证），属运行安全事项，需负责人先行决策，不构成对功能结果的否定。
