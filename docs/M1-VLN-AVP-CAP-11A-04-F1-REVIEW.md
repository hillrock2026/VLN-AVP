# M1-VLN-AVP-CAP-11A-04-F1-REVIEW
# Failure-path Session Closure — 独立只读评审报告

- 评审日期：2026-11-04
- 评审性质：独立、只读、证据驱动。未修改任何文件；未启动/终止 CARLA 或用户服务；未触碰 sibling clone `Agent-Kernel`。
- 评审模型：GLM-5.3（所有测试命令实际复跑；CARLA API 用本机安装的 carla-0.10.0 实测）

---

## 1. 最终裁决

### ACCEPTED_WITH_NOTES

核心结论：**Failure-path Session Closure 的主体真实有效**——live parking 的失败/安全停止/异常路径现在都会进入 close（此前为 CAP-11A-04 评审的 P1 缺口），navigate 全路径 close + PARTIAL 降级正确，close 失败不会覆盖原始异常、不会伪造成功、Session 无泄漏路径。

但发现 **3 个 P1**（不阻塞验收、必须跟进修复）：真实 CARLA 的 `is_alive` 修复无效且构成回归并打破一个既有测试；live parking finally 的 `close_reason` 子串分类在真实 SAFETY_STOP 路径上错标为 FAILURE；pre-entry 异常路径因 `host_client.close()` 先于 session close 导致 close 证据必然失真。另有若干 P2 证据语义问题与报告表述不实处。

不构成 REJECTED 的理由：无 Session 泄漏（navigate 顺序正确；live parking pre-entry 缺陷由 kernel host 退出时 `CloseAllPersistentSessions` 兜底）、无"实际未关闭却报成功"、原始任务错误独立保留、生产调用者无兼容性破坏（唯一被破坏的消费者是一个既有测试）。

---

## 2. 评审范围与环境

- Branch: `cap-07b-06-final-parking`（与报告一致）
- HEAD: `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`（与报告一致）
- 工作区状态：536 项未提交修改/未跟踪文件；F1 的 7 个目标文件全部定位（`session_closure.py`、两个测试文件、RESULT.md 为新增；`session.py`、两个脚本为修改）。全部保留原状。
- 检查文件：评审范围 7 文件全部通读；另只读核对了 Kernel API 契约（`runtime_host/kernel_host.cpp` session.close/tombstone/CloseAllPersistentSessions、`carla_cap08c01_session_parking.py:439-485 _session_control`、`src/vln/ipc/envelope.py Response`、`src/vln/client/host_client.py:128-151 close`）、`carla.Actor.is_alive` 真实类型、`destroy_actors` 全部直接调用者。
- 是否运行测试：是。三组命令复跑与报告数字一致（13/16/51 passed）；另跑了全量 `tests/vln`（报告未跑）：**3 failed, 1810 passed, 13 skipped**——其中 1 个失败为本任务引入的回归（见 P1-1），2 个为 CAP-11A-04 评审已确认的既有图片数据失败。

---

## 3. 核心评审结果

### 3.1 Session Closure Helper（`src/vln/session_closure.py`）

**真实执行 close，非仅构造证据。** `close_kernel_session`（:53-105）按序发出 3 个真实 Kernel 请求：`session.get`(before) → `session.close` → `session.get`(after)，全部经 `session_control_fn`（生产包装为 `session01._session_control`，`carla_cap08c02_live_parking.py:143-162`），并把三个原始响应存入 `run_state["session"]`。`host_client=None` 时短路返回 `close_required=False, close_error="host_client_unavailable"`（:49-52）。永不抛异常，错误进 `close_error`（:106-109）——调用方须检查 `close_succeeded` 而非依赖异常，该契约成立。

**Kernel API 契约核对**（kernel_host.cpp:1337-1357）：`session.close` 成功路径返回 `accepted=true` 且 `session_state="DESTROYED"`；对已关闭（tombstone, `g_closed_sessions`）或不存在 Session，`FindPersistentSession`（:1027-1038）返回 `ErrorResponse`（无 `accepted` 字段→Python 侧 `Response.accepted=False`，`envelope.py:383-406`）。

已确认的问题（详见 §4）：

1. `close_succeeded = bool(close_result.get("accepted"))`（:85）**不校验 `session_state=="DESTROYED"`**。当前 Host 实现下 accepted⟺DESTROYED 等价，暂无实际错误；但与 navigate 侧条件（`carla_vln_navigate.py:6914-6916` 要求两者同时成立）不一致，且报告 §11.B "检查 session_state=DESTROYED" 的完成项对 helper 不成立。
2. `state_after_close` 取自 **close 请求响应**（:86-88），不是关闭后查询；关闭后 `session.get` 的结果只写入 `run_state`，不回填 closure。若 close 成功但关闭后 get 意外返回 accepted=true（Session 仍活），closure 仍显示成功——核验结果与结论脱钩。
3. `close_requested`/`close_attempted` 在 ：67-68 **同时置位**，两字段无独立语义；且在 before-get 成功后、close 真正发出前置位——若 close 请求抛传输异常，"requested/attempted=True"但请求可能从未到达 Host。
4. `accepted=False` 时（session-not-found / session-closed tombstone / Host 拒绝）**不提取 `close_error`**（保持 None）——错误详情只存在于 `run_state["session"]["close"]["error"]`，`session_closure` 块本身无法区分"不存在/已关闭/被拒"（评审问题 A4 的答案：不能准确区分）。
5. 幂等性：helper 自身**不读** `_session_closed` 标志（测试注释自认，`test_session_closure.py:337-338`）；真正的防重复是 live parking 调用方的标志位。对 tombstone 的 `session-closed` 错误响应（accepted=False）helper 会记为 `close_succeeded=False` 而非"已关闭"——**"重复 close 返回错误"不能被当前 Python 侧核验为已关闭**。报告 §4.2"Python 侧捕获错误…记录到 evidence"不准确（错误未进 close_error）。

### 3.2 `carla_cap08c02_live_parking.py` — 失败路径关闭

**覆盖面成立（主体目标达成）：**

- `finally`（:2567-2591）条件 `host_client is not None and args.session_id and not _session_closed`：`host_client` 在 session.create 前、try 内赋值（:1921-1929），`run_state` 在 try 前初始化（:1515）——create 之后的任何异常必然落入 finally 并尝试 close；create 之前 host_client 必为 None（无 Session 可漏）。`args.session_id` 为空时 Session 不可能被创建。覆盖逻辑正确。
- 阶段失败（不抛异常，如 A/B 实测的 ENTRY 几何失败、TARGET_VERIFICATION 安全停止）：`run_state["failure"]` 置位（:2212/:2286/:2366 等）、流程正常走到 finally → close 执行 ✓（这正是 CAP-11A-04 缺口的主场景）。
- `_after_entry`（:1778-1794）：`composite` 非 None → COMPLETED（流水线正常终结）→ close_reason=SUCCESS；composite None → failure 置位（:1767-1770）→ FAILURE。三元表达式最后的 `"SUCCESS"` 默认分支（:1784）在这两条路径下不可达（P3 可读性）。
- close 在 planner bridge 停止**之前**（:2583 先于 :2592）✓；`_after_entry` 在 try 内被 entry04.main 调用（:2517），其自身异常也进 except→finally ✓。
- result 装配（:2615-2643）三分支：有 closure → 透传（过滤 `_` 前缀）；`host_client` 存在但 closure 缺失（异常中断在 finally close 之前——实际不可能到达，防御性）→ `close_error="session_close_not_reached"`；无 host_client/session_id → NO_SESSION。所有路径都有 `session_closure` 字段 ✓。
- 状态降级（:2651-2671）：`parking_completed=True` 且 `close_required=True` 且 `close_succeeded=False` → 状态 FAIL、`error="session_close_failed"`，同时保留 `parking_completed=True` 与 completion_level（:2672-2681）——停车事实与生命周期失败均不丢失 ✓（评审问题 B4 通过）。`INVALID_EXPERIMENT_SETUP`/`SAFE_STOP`/`FAIL` 的既有优先级未被新逻辑错误覆盖（INVALID 仍最高；close 降级只作用于成功路径）✓。

**发现的问题：**

- **P1-2（close_reason 分类错误）**：finally 用子串启发式（:2575-2582）`"safety" in failure_text or "safe_stop" in failure_text` 判定 SAFETY_STOP。实测的真实 failure 字符串——`"live target verification failed"`（:2366，A/B 中 2 次 SAFETY_STOP 的来源）与 `"live target binding did not select bay03/park_slot"`（:2212，S3 预检 SAFETY_STOP 的来源）——**均不含这两个子串** → close_reason 记为 `"FAILURE"`，而同一 run 的 `result.status="SAFE_STOP"`（:2660-2661）。报告 §11.B "关闭原因与真实任务终止原因一致"不成立。反向（普通失败含 "safety" 字样被误标 SAFETY_STOP）同样可能。close 本身仍执行、`close_succeeded` 不受影响——属证据语义错误，非生命周期失控。
- **P1-3（pre-entry 异常路径顺序缺陷）**：except 块在 `not entry_started` 时先执行 `host_client.close()`（:2549-2551）。`HostClient.close()`（host_client.py:128-143）关闭 stdin 并回收 kernel host 子进程；kernel host 在 stdin EOF 时调用 `CloseAllPersistentSessions()` 后退出（kernel_host.cpp:2409-2411）。随后 finally 用这个已关闭的 client 尝试 close（:2583）→ 必然传输异常 → `close_succeeded=False`、`close_error` 为传输错误、`state_after_close=UNKNOWN`。**Session 实际已被 host 退出兜底销毁（无泄漏），但证据恒报 close 失败**——`_after_entry` 之外的异常终止路径（如 `session.create failed` :1944-1948、INVALID_EXPERIMENT_SETUP :2115 的 raise）全部受影响。报告 §3.1 将"Session create 失败 → finally ✓"表述为已覆盖，实测该路径 close 不可能成功。
- `_session_closed=True` 在 close 失败时也置位（:1793-1794, :2590-2591）→ 不重试、无补充核验。有 `close_succeeded=False` 证据 + 成功路径状态降级兜底，属可见的单一尝试策略，但报告 §12 "幂等双重保障"言过其实（标志位防重复 ≠ 关闭幂等，tombstone 错误也未被核验为"已关闭"）。

### 3.3 `carla_vln_navigate.py` — 既有 finally 路径的证据补充

- **keep_runtime 语义正确**（评审问题 C1/C2）：`keep_runtime=True`（live parking 父进程以 runtime 传入）→ 走 elif 分支（:6927-6937）`close_required=False, close_reason="SKIPPED", close_error="keep_runtime_active"`——正确表达"有意保留，由父进程负责关闭"，且父进程（live parking）确实拥有并最终关闭该 Session ✓。
- **close_succeeded 条件正确**（:6914-6916）：`accepted AND session_state=="DESTROYED"`——与实测 Kernel 契约（close 成功必返 DESTROYED）一致，不会把 accepted 误当销毁 ✓。
- **PARTIAL 降级正确**（:6949-6958）：PASS + close_required + !close_succeeded → `status="PARTIAL", exit_code=EXIT_PARTIAL, session_closure_error`，原始 error 不动 ✓。close 失败确实阻止完整 PASS（C9 通过）。
- **顺序正确**：close（:6830-6893）先于 `host_client.close()`（:6959-6961）——与 live parking 的 P1-3 形成对照 ✓。
- `close_error` 提取（:6917-6921）比 helper 完整：finalize_error > accepted→None > `close_data.error.message` > `"close_not_attempted"` ✓。
- `task_status→close_reason` 映射（:6896-6908）经 `TaskStatus` 枚举（`round_linkage.py:27-51`）核对：GOAL_REACHED→SUCCESS、EXECUTION_ERROR→EXCEPTION、SAFETY_STOPPED→SAFETY_STOP、五个拒绝/超时状态→FAILURE，成员全部存在、映射准确 ✓。
- 问题（P2）：①`close_requested/attempted=True` 在 close 请求实际发出前就置位（:6911-6913）——若 before-get 抛异常，close 从未发出，证据仍称 attempted=True；②`state_after_close` 读 `get_after_close` 的 `session_state`（:6923-6925），但 `get_after_close` 字典（:6880-6889）**根本没有存 session_state 字段** → 该字段恒为 "UNKNOWN"（成功 close 也不显示 DESTROYED），与 helper 侧语义不一致；③独立运行时 `host_session_id` 在 session.create 之前赋值（:4372）→ create 失败的异常路径误报 `close_required=True`（对从未创建的 Session 发 close，得到 session-not-found；应为 NO_SESSION/NOT_CREATED 口径）。

### 3.4 CARLA Actor Cleanup（`src/vln/carla/session.py`）

**P1-1（is_alive 修复对真实 CARLA 无效且是回归）——本评审最硬的代码级发现：**

- 本机安装的 carla-0.10.0 实测：`carla.Actor.is_alive` 是 **property**（`isinstance(..., property)==True`，`callable(...)==False`），实例上取值为 bool。**不是方法。**
- 新代码（session.py:75-79）`is_alive_fn = getattr(actor,"is_alive",None); if callable(is_alive_fn): alive=is_alive_fn(); else: alive=True`：对 property-bool，`callable` 恒 False → **恒走 `alive=True`，忽略 `is_alive=False`**——真实 CARLA 的死 actor 永远不被跳过，函数 docstring "An actor that is already dead is skipped"（:64）对真实 API 失效。
- git diff 显示原代码 `if getattr(actor, "is_alive", True):` 对 property-bool **本来是正确的**（False → 跳过）。报告 §1.2 把原缺陷定性为"返回方法对象（truthy）"——该定性只适用于方法式对象，与真实 CARLA API 相反；§7.4 "正确调用 is_alive() 方法"的修复声明对真实 API 不成立。
- **测试实证回归**：既有测试 `tests/vln/test_carla_observation.py::test_destroy_actors_skips_dead_and_reports_failures`（:400-417，FakeActor 用 bool 型 is_alive，与真实 API 同形）现已失败——`dead.destroyed` 应为 False 实为 True。全量套件从 CAP-11A-04 评审时的 2 个既有失败变为 3 个，新增失败即本改动造成。该测试还含 `"cannot destroy failing" in errors[0]` 的字符串断言，同样被 dict 返回类型破坏。
- 后果方向保守（对死 actor 多调一次 destroy、可能多记错误，不会漏记失败、不会残留 actor）；且 `cap10a01_benchmark.py:437` 的 `cleanup_ok` 只看 `leftover_vln_actors`，假 destroy_errors 不会翻转 SUCCESS 分类。但 destroy 证据准确性受损，且报告 §9.3"如果有脚本检查 isinstance(error, str)，需要更新"的提醒恰好在仓内应验而未被处理。

**destroy 错误分类（D2）**：RuntimeError 消息含 `"already destroyed"/"does not exist"` → 跳过不记（:82-85）；其余异常结构化记录（actor_id/actor_type/operation/error_type/message，:86-100）。单 actor 失败不阻断其他 actor ✓；`actor_id` 在 try 外预取 ✓。两点保留：①真实 CARLA 对"销毁已死 actor"的异常消息**未验证**是否包含这两个子串（A/B 证据中只有服务端日志 `failed to destroy actor ... std::exception`，无 Python 异常样本）——不匹配时会保守地记为错误，方向安全；②`destroy()` 以返回值（如 False）而非抛异常表达失败时被当成功——真实 CARLA destroy 抛异常，属理论缺口（P3）。

**二次 cleanup 与残留（D3）**：`cleanup_session`（:114-141）初毁→`leftover_actors` 扫尾→二次 destroy→tick→restore→final 扫尾。同一 actor 两次失败产生**两条同 actor_id 的错误**（可辨识身份、无尝试序号——round_linkage 测试 :383-408 明确断言并注释了这一语义，报告 §7.2 如实展示，可接受，P3 建议加 attempt 序号）。`leftover_vln_actors=len(final_leftovers)` 与 `leftover_actor_ids` 同源一致 ✓，仅计 `vln_` 前缀 ✓。`world.tick()` 失败静默（:127-130，无记录，P3；最终残留判定来自服务端 get_actors 查询，不受 tick 缓存影响）。`restore_settings` 失败会传播出 `cleanup_session`——live parking 调用点有 try/except（:2563-2566）✓。

**调用者兼容性（D4）**：直接调用者逐一核查——`carla_vln_observe.py:379`（丢弃返回值）、`:501/:505/:512`（extend + JSON 序列化，无字符串操作）；`carla_cap08c02_live_parking.py:2560`、`carla_cap07b02:746`、`carla_cap07b03:1380`、`carla_cap07b04:2310-2327`（透传/真值判断/序列化）；geo01/real02/cap07b04 自建字符串列表不走本函数。**生产代码无兼容性破坏；唯一被破坏的消费者是既有测试 test_carla_observation.py**（语义 + 字符串断言双重破坏）。

### 3.5 测试覆盖与真实性

实际复跑三组命令，数字与报告 §8.3 完全一致：

```
test_session_closure.py -v            → 13 passed
test_carla_round_linkage.py -v        → 16 passed
-k "session or cleanup or carla_round" → 51 passed, 1775 deselected
全量 tests/vln（报告未跑）            → 3 failed, 1810 passed, 13 skipped
                                        （1 个新失败 = P1-1 回归；2 个既有图片失败）
```

逐项核查（对应评审问题 E1-E14）：

- E2/E3（幂等测试）：**`test_session_closure_idempotent_via_flag`（test_session_closure.py:306-339）不测幂等**——helper 不读 `_session_closed`（测试注释自认）；FakeHostClient 对重复 `session.close` 返回 `accepted=True, DESTROYED`（:76-77），并非报告 §4.3 所称"Kernel host 返回错误"；断言仅 `close_succeeded is True`。生产侧标志位逻辑、finally/_after_entry 互斥、tombstone `session-closed` 错误处理**均无测试**。
- E4/E5/E6/E7/E8/E9：**13 项测试全部是 helper 的隔离测试**（FakeHostClient + 直传 session_control_fn），没有一个加载 `carla_cap08c02_live_parking.py` 或 `carla_vln_navigate.py`——finally 覆盖条件、SAFETY_STOP 子串分类、`_after_entry` 三元、close 失败后 finally 行为、navigate 的 PARTIAL/exit code、原始异常不被覆盖、`keep_runtime` 语义，全部未测。对比 CAP-11A-04 的 recovery 测试（真实加载生产脚本执行 helper），本组测试明显更弱。四条"路径"测试（success/failure/safety_stop/exception）实为同一场景仅换 label，只证明 label 透传。
- E10（两种 is_alive 形式）：**否**。`test_carla_actor_is_alive_method_called`（:457-480）只用方法式；round_linkage 的 FakeActor 与 test_session_closure 的 FakeActor 均为 bool 型但恒为 True；bool=False（真实 CARLA property 形态、死 actor 跳过）唯一覆盖者恰是被打破的 test_carla_observation 测试。
- E11（destroy 返回 False）：未覆盖。E12（is_alive() 抛异常）：未覆盖（代码有 except 兜底，但 operation 标签会误标为 "destroy"）。E13（重复 destroy 与最终残留）：round_linkage `test_cleanup_helper_continues_after_one_destroy_exception...`（:383-408）覆盖，语义（2 条错误、同 actor、leftover=1、settings 恢复）与代码一致 ✓。
- E14（只查字段存在）：`test_session_closure_evidence_fields_complete`（:370-412）只查键存在不查语义——正是该测试无法发现 P2 语义问题（requested/attempted 恒等、state_after_close 来源）的原因。

### 3.6 实施报告准确性

| 报告声明 | 核查结果 |
|---|---|
| §1.1 失败路径无 close 的调用链分析 | 与代码一致 ✓ |
| §1.2/§7.4 is_alive"方法对象 truthy"缺陷与修复 | **与真实 API 相反**（carla 0.10 中 is_alive 是 property）；修复对真实 CARLA 无效且是回归（P1-1） |
| §2.2-§2.4 代码摘录与行号 | 与实际代码一致（行号小幅漂移）✓ |
| §3.1 覆盖表 "Session create 失败 → finally ✓" | close 会尝试但**必然失败**（P1-3 顺序缺陷）；"Host client 不可用"行的兜底口径大致成立 |
| §4.2 "Kernel Host 幂等 + Python 记录到 evidence" | tombstone 存在（kernel_host.cpp:1354/:1027-1031）✓；但错误**未记入 close_error**，且未被核验为"已关闭" |
| §4.3 幂等测试描述 | 与测试实际内容不符（fake 返回成功而非错误；不测标志位） |
| §5/§6 close 失败降级、证据示例 | 与代码一致 ✓（示例 6.4 的 close_reason="SUCCESS"+close 失败组合在 live parking 会出现，navigate 为 PARTIAL——两脚本口径不同但各自如实） |
| §7.2 destroy_errors/leftover_actor_ids | 与代码一致 ✓ |
| §8.3 "无测试失败或跳过" | 仅对三条挑选命令成立；**未跑全量**，全量存在本任务引入的回归失败——有误导性 |
| §9.3 兼容性（"如果有脚本检查 isinstance(error,str) 需要更新"） | 恰存在这样的消费者（test_carla_observation.py）未被更新 |
| §11.B "关闭原因与真实任务终止原因一致" | **不成立**（P1-2：真实 SAFETY_STOP 字符串被错标 FAILURE） |
| §11.B "检查 session_state=DESTROYED" | 对 navigate 成立，对 helper 不成立 |
| §9.1 未做真实 CARLA 验证的披露 | 诚实、明确 ✓（未把单测宣称为真实生命周期验证） |
| §12 "实现所有 P0/P1 目标 / 幂等双重保障" | 主体成立；"双重保障"与"全部完成"表述过强 |

---

## 4. 问题清单

**P0：无。**

### P1（均已由代码或测试确认；不阻塞验收，必须跟进修复）

| # | 问题 | 位置 | 实际行为 | 为什么构成问题 | 最小修复 |
|---|---|---|---|---|---|
| P1-1 | is_alive 修复对真实 CARLA（property→bool）失效且回归，打破既有测试 | `src/vln/carla/session.py:75-79`；`tests/vln/test_carla_observation.py:400-417` | `callable()` 分支对 property-bool 恒 False → 恒 `alive=True`，死 actor 不再跳过；既有测试断言 `dead.destroyed is False` 失败（全量 3 failed，新增 1 个），其字符串断言同时被 dict 返回类型破坏 | docstring 的"skip dead"对真实 API 失效；destroy 证据可能含假错误；报告的修复声明与兼容性结论不实；测试套件带红 | `raw=getattr(actor,"is_alive",None); alive = bool(raw() if callable(raw) else raw) if raw is not None else True`；同步把 test_carla_observation 的字符串断言改为 dict 断言 |
| P1-2 | finally 的 close_reason 子串分类在真实 SAFETY_STOP 路径错标 FAILURE | `carla_cap08c02_live_parking.py:2575-2582`（对照 :2212/:2286/:2366 与 :2660-2661） | `"live target verification failed"`、`"live target binding did not select bay03/park_slot"` 均不含 `safety/safe_stop` → close_reason="FAILURE"，同 run 的 status="SAFE_STOP" | closure 证据与真实终止原因不一致（报告 §11.B 声明不被支持）；A/B 实测中的全部 SAFETY_STOP 样本都会被错标 | 分类改用与 result.status 同一判定（failure 存在 + 异常与否 + 显式安全停止标志），不做消息子串匹配 |
| P1-3 | pre-entry 异常路径：`host_client.close()` 先于 finally 的 session close，close 证据必然失真 | `carla_cap08c02_live_parking.py:2549-2551` → `:2567-2591`；`host_client.py:128-143`；`kernel_host.cpp:2409-2411` | except（not entry_started）先关 host 子进程；finally 再 close → 必然传输异常 → `close_succeeded=False`+transport error，而 Session 实际已被 host 退出时 `CloseAllPersistentSessions` 兜底销毁 | 核心交付路径（早期异常）的 close 证据恒报失败；state=UNKNOWN；误导后续统计与审计 | 把 session close 移到 `host_client.close()` 之前（或 except 中不提前关闭 host_client，统一交由 finally） |

### P2

| # | 问题 | 位置 | 说明 |
|---|---|---|---|
| P2-1 | helper `close_succeeded` 不校验 DESTROYED，与 navigate 条件不一致 | `session_closure.py:85` vs `carla_vln_navigate.py:6914-6916` | 当前 Host 下等价；语义强度不同，报告 §11.B 对 helper 不成立 |
| P2-2 | helper `accepted=False` 时不提取 `close_error` | `session_closure.py:85-88` | session-not-found / session-closed / 拒绝无法从 closure 块区分（仅 run_state.session.close.error 有） |
| P2-3 | `close_requested`/`close_attempted` 恒同值，navigate 在 close 未发出时也置 True | `session_closure.py:67-68`；`navigate:6911-6913` | 两字段无独立语义；before-get 抛异常时"attempted=True"不实 |
| P2-4 | `state_after_close` 两脚本语义不一致，navigate 恒 UNKNOWN | `session_closure.py:86-88`（取 close 响应）；`navigate:6880-6889,6923-6925`（get_after_close 未存 session_state） | 同名字段两种含义；navigate 成功 close 也不显示 DESTROYED；关闭后核验结果不回填结论 |
| P2-5 | navigate 独立运行 create 失败误报 `close_required=True` | `navigate:4371-4372` | host_session_id 在 create 前赋值；应对未创建 Session 记 NO_SESSION/NOT_CREATED |
| P2-6 | close 失败仍置 `_session_closed=True`，无重试/补充核验 | `live parking:1793-1794, 2590-2591` | 单一尝试策略；有证据与成功路径降级兜底，可见不静默；报告"幂等双重保障"表述过强 |
| P2-7 | 测试不能支持报告的关键声明 | `test_session_closure.py:306-339` 等 | 幂等测试不测幂等；13 项均为 helper 隔离测试；finally/_after_entry/分类/navigate PARTIAL/keep_runtime 均无测试（E2-E9 缺口） |
| P2-8 | 报告表述不实/误导三处 | RESULT.md §4.3、§8.3、§9.3、§11.B | 幂等测试描述与实际不符；"无测试失败"未跑全量；兼容性结论与被破坏测试矛盾；close_reason 一致性声明不成立 |

### P3

1. `_after_entry` success_reason 三元最终 `"SUCCESS"` 默认不可达但易误读（`live parking:1779-1785`）。
2. `destroy()` 以返回值表达失败被当成功；`is_alive()` 抛异常时 operation 误标 "destroy"（`session.py:74-100`）。
3. `cleanup_session` 的 `world.tick()` 失败静默无记录（`session.py:127-130`）；同一 actor 二次失败的两条错误无 attempt 序号（有 actor_id 可辨）。
4. 测试 FakeHostClient.close() 写 `self._closed = False`（笔误，未使用，`test_session_closure.py:87-88`）。

---

## 5. 阻塞项

**无 P0，无阻塞验收项。** 核心行为经代码核查成立：主要失败路径（阶段失败、entry 后异常、成功路径）Session 均被真实关闭或由 host 退出兜底；close 失败不覆盖原始错误、不伪造成功、成功任务降级为 FAIL/PARTIAL。

**验收后必须立即修复（下次实验/集成前）：** P1-1（恢复测试套件绿色，一行修复）、P1-2（close_reason 分类）、P1-3（关闭顺序）。P1-1 建议当日修复——当前仓库全量测试带一个本任务引入的红灯。

## 6. 非阻塞备注

- 真实 CARLA 运行验证缺失已在报告中如实披露（§9.1）；本评审同样确认 `state_after_close`/`close_reason` 的真实运行表现未经 CARLA 验证——P1-2/P1-3/P1-4 的运行时面尚未观测，属"已由代码确认的问题 + 尚未验证的运行时风险"并存，不应在修复前宣称生命周期已被真实运行验证。
- "标志位防重复调用"与"关闭操作幂等"是两回事：前者已实现，后者（对 `session-closed` tombstone 错误的核验）未实现亦未测试。
- 本评审未发现 P0；未将范围外的既有问题（如 kernel host 进程停止无 trace）列为本次阻塞项。

## 7. 最终结论

**CAP-11A-04-F1 达到验收要求，裁决 ACCEPTED_WITH_NOTES。**

- 达成：失败/安全停止/异常路径的 Kernel Session close 从无到有（live parking finally），成功路径与 evidence 结构化（两脚本），close 失败不掩盖原始错误且降级任务状态（FAIL/PARTIAL），CARLA destroy 错误结构化并带 actor_id，leftover_actor_ids 补齐，生产调用者兼容。
- 代价（notes）：close_reason 分类错误（P1-2）、pre-entry 异常证据失真（P1-3）、is_alive 真实 API 回归 + 既有测试打破（P1-1），以及 helper/navigate 两套 closure 字段语义不一致（P2-1..P2-5）与测试/报告层面的三处不实（P2-7/P2-8）。
- 上述 P1 均为一至数行的最小修复，不影响本任务核心结论的成立；但**在 P1-1..P1-3 修复并复跑全量测试转绿之前，不应基于 `session_closure` 证据开展新的实验结论统计**。
