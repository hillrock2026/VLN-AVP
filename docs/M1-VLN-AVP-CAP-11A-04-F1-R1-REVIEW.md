# CAP-11A-04-F1-R1 — Independent Review

- 评审日期：2026-11-05
- 评审性质：独立、只读、证据驱动。未修改任何文件；未执行 commit/push/reset/clean/stash；未启动 CARLA；未触碰 `Agent-Kernel/`。
- 评审模型：GLM-5.3（相关测试与全量测试均实际复跑）

---

## 1. 最终裁决

裁决：**PARTIAL**

主要理由：三个 P1 中 **P1-1（is_alive 兼容）与 P1-3（关闭顺序）已正确修复**，F1 引入的测试回归已消除（全量从 3 failed 恢复到 2 failed，均为既有图片数据失败）。但 **P1-2（close_reason 分类）未修复**：新分类逻辑存在优先级倒置（`result["error"]` 短路使所有真实安全停止路径仍被标为 EXCEPTION）与数据源错误（`stage_results` 从不包含 `safe_stop/blocked`，该状态实际写在 `run_state["revisions"]`），SAFETY_STOP 分支在生产中不可达；其 10 个"新增测试"测试的是文件内自建的分类逻辑副本加虚构数据形态，与生产代码零绑定。判定原则中"至少一个 P1 仍未完全解决"成立。

---

## 2. P1-1：Actor.is_alive

- **实际修改**（`src/vln/carla/session.py:74-114`）：三路判断——属性读取本身包 try（property getter 抛错 → `operation="check_alive"` 结构化错误并跳过）；`raw_alive is None`（属性缺失）→ 假设存活；`callable` → 调用（调用抛错同样记录并跳过）；其余值 → `bool(raw_alive)` 直接读取。
- **方法式兼容** ✓：`callable` 分支调用并取 bool（`test_destroy_actors_handles_is_alive_method_true/false`）。
- **property-bool 兼容** ✓：`bool(raw_alive)` 直接读值——与真实 carla-0.10.0 的 `carla.Actor.is_alive`（property，本机安装包实测）形态匹配（`test_destroy_actors_handles_is_alive_property_true/false`）。
- **死亡 Actor 跳过** ✓：`is_alive=False` → `alive=False` → 不调 destroy、不记错误。既有测试 `test_destroy_actors_skips_dead_and_reports_failures`（`dead.destroyed is False`）恢复通过——该断言被保留，未削弱。
- **异常处理** ✓：check 阶段任何异常 → `check_alive` 错误（含 actor_id/type/error_type/message）并跳过该 actor；该 actor 随后必然出现在 `cleanup_session` 的 final leftovers（`leftover_actor_ids`）中——**不可确认的状态不会被伪装成已销毁**，而是"跳过+留痕+最终计入残留"。destroy 失败记录 `operation="destroy"` 错误且不阻断其他 actor。
- **"None→假设存活"评估**：接受。理由：反方向（假设死亡→跳过 destroy）可能静默泄漏存活 actor；假设存活的最坏后果是对已死 actor 多调一次 destroy（由消息分类或错误记录兜底，方向保守），且 cleanup 的二次扫尾与 final_leftovers 保证可见性。风险仅是可能多记一条错误记录，符合清理完备性优先的取舍。
- **测试证据**：8 项 is_alive 测试（method/property 各 true/false、missing、method 抛错、property 抛错）全部通过，且**导入真实生产函数**（`from vln.carla.session import destroy_actors`）——与本报告 §3/§4 的副本测试形成对照。
- **剩余问题**：无阻塞项。`bool(raw_alive)` 对实现 `__bool__` 会抛错的奇异对象仍走 check_alive 记录（可接受）；"already destroyed/does not exist" 消息子串与真实 CARLA 异常文本的匹配仍未经真实运行验证（既有状态，未变化）。

## 3. P1-2：close_reason 分类

**判定：未修复（NOT FIXED）。** 生产代码路径追踪结果：

- **实际状态来源**：finally（`carla_cap08c02_live_parking.py:2575-2588`）分类顺序为 `result["error"]存在→EXCEPTION` → `COMPLETED且parking_completed→SUCCESS` → `stage_results[current_stage]["status"]∈{safe_stop,blocked}→SAFETY_STOP` → 其余 FAILURE；`_after_entry` 内（1778-1792）同构。
- **SAFE_STOP 分类失效——缺陷一（优先级倒置）**：真实安全停止路径全部以 `raise RuntimeError(run_state["failure"])` 终止（TARGET_VERIFICATION：2375-2380；TARGET_BINDING：2219-2233；GOAL_UNDERSTANDING blocked：2136-2142/2166-2172；entry 授权未下发：2390-2399）。raise 被 except（2547-2548）捕获后 `result["error"]` 必然置位，finally 分类第一条即短路返回 **EXCEPTION**，永远到不了 stage_status 检查。这些路径的 `result["status"]` 为 SAFE_STOP（2673-2674，`run_state["failure"]` 已置位）——**status=SAFE_STOP 与 close_reason=EXCEPTION 不一致，P1-2 要消除的错配依旧存在**（F1 时错标为 FAILURE，R1 后错标为 EXCEPTION，同类缺陷换了标签）。
- **SAFE_STOP 分类失效——缺陷二（数据源错误）**：`safe_stop`/`blocked` 状态通过 `_set_stage`（1529-1556）只写入 `state["current_stage"]` 与 `run_state["revisions"]`，**从不写入 `state["stage_results"][*]`**。全部 16 处 `stage_results` 赋值中 15 处无 `status` 键；唯一带 `status` 的 POSE_REFINEMENT 条目（1652-1657）取自 refinement outcome，词表为 PASS/PARTIAL（`carla_cap07b05_refine.py:540/775`）。因此 `stage_result.get("status")` 在生产中恒为 None（或 PASS/PARTIAL），**SAFETY_STOP 分支（2583-2584 与 1787-1788）在生产中不可达**。正确数据源应是 `run_state["revisions"][-1]["status"]`。
- **非抛出失败路径同样错配**：如 `"Entry did not complete"`（1592-1604，早退不抛出）→ finally 分类 stage_status=None → **FAILURE**，而 result.status=SAFE_STOP。
- **SUCCESS 分类** ✓（唯一真正修复的部分）：两处均要求 `current_stage=="COMPLETED"` 且 `completion_gate.parking_completed is True`（1779-1781、2577）。
- **FAILURE/EXCEPTION 分类**：普通失败不含 error 时→FAILURE（无独立证据表明会被误标 EXCEPTION，因 EXCEPTION 仅在 result.error 存在时触发）；未处理异常→EXCEPTION ✓。但"安全停止"与"异常"的边界正是本 P1 的核心，当前恰好在此失效。
- **pre-entry 边界**：无 last_stage/stage_results 为空时 `stage_result={}` → status=None → FAILURE（不崩溃，但分类仍依赖上述失效链条）。
- **测试证据**：`tests/vln/test_live_parking_close_reason.py` 的 10 项测试**不加载生产脚本**——`_determine_close_reason`（32-53 行）是测试文件内自建的逻辑副本（docstring 自述"Replicate"），喂入的 `_make_state()` 构造了 `stage_results[stage]={"status": ...}` 这一**生产从不产生的数据形态**，且 `result={}` 回避了真实路径的 raise→result.error。10 项全部通过，但验证的是副本+虚构输入：若生产分类错误（当前正是），这些测试照样通过。**P1-2 的测试声明（"新增 10 个 close_reason 分类测试"）不构成任何生产行为证据。**
- **剩余问题（即未修复项）**：需要最小修复——(a) 分类顺序中将 stage 终止状态检查置于 `result["error"]` 之前（或对 raise 型安全停止显式打标）；(b) 数据源改用 `run_state["revisions"][-1]["status"]`（该处确实记录了 safe_stop/blocked）或让失败站点向 `stage_results` 写入 status；(c) 测试改为加载生产模块驱动真实 finally（参照 P1-1 测试对真实函数的导入方式）。

## 4. P1-3：Session / HostClient 关闭顺序

**判定：已修复（代码层面）。**

- **实际执行顺序**（2569-2612）：except（2547-2568）已**不再** `host_client.close()`（仅保留 `bridge.close()` 与 pre-entry 的 `cleanup_session`，且各自包 try）；finally 顺序为：① Session close（2570-2597，经 helper，client 存活）→ ② `host_client.close()`（2598-2604，包 try，失败记入 `kernel_cleanup.host_close_error`）→ ③ planner bridge 停止（2605-2607）→ ④ 环境变量恢复（2608-2612）。
- **显式 close 而非依赖 EOF 兜底** ✓：Session close 是经未关闭的 HostClient 发出的真实 `session.get/session.close/session.get` 序列；`CloseAllPersistentSessions` 仅作为 host 退出的最后兜底而不再是 pre-entry 路径的实际关闭手段。
- **Session close 失败后 HostClient.close 仍执行** ✓：helper 永不抛异常（`session_closure.py:106-109`），②必然到达。
- **原始异常保留** ✓：finally 不触碰 `result["error"]`（该字段只在 except 与收尾 2682 赋值）；close 失败证据在 `session_closure.close_error`/状态降级（2664-2671）中独立记录。
- **HostClient.close 失败处理** ✓：包 try，错误进 `kernel_cleanup.host_close_error`，不传播、不掩盖。
- **bridge.close/cleanup_session 顺序影响**：CARLA 清理（except 内）与 Kernel session close（finally 内）相互独立，后者只依赖 host_client 存活——顺序无冲突。
- **各退出路径覆盖**：pre-entry 异常（client 存活→显式 close ✓）、raise 型阶段失败（同 ✓）、非抛出失败/SAFE_STOP（无异常→finally close ✓）、成功路径（`_after_entry` 内已 close，flag 置位，finally 跳过 close 仍执行 host_client.close ✓）。
- **测试证据**：`test_pre_entry_close_order.py` 6 项全部通过，但**均未加载生产脚本**——"顺序"由测试自身语句排布（先调 helper 再调 `host_client.close()`），`test_host_client_close_failure_does_not_mask_original_exception` 验证的是测试内嵌的 try/except 复写，`test_no_session_created_skips_session_close` 实为空转断言。**对生产 except/finally 的重排序无回归保护**（例如把 `host_client.close()` 加回 except，6 项测试仍全过）。生产代码本身经我逐行核查正确。
- **剩余问题**：① 测试与生产脱节（见上，非阻塞但削弱可信度）；② finally 中 `_stop_planner_bridge`（2605-2607）未包 try——若其抛出将跳过环境恢复并使原始异常被替换（该函数内部基本自守，`carla_cap08b01_planner_navigation.py:312-330`，且此为 F1 之前即存在的结构，非本次引入，P3 级）。

## 5. 回归测试核查

- **新增测试数量**：`test_carla_observation.py` is_alive 相关 8 项（真实导入生产函数，质量好）；`test_live_parking_close_reason.py` 10 项（副本测试，无生产绑定）；`test_pre_entry_close_order.py` 6 项（顺序为测试自排，无生产绑定）。三文件合计 51 项，实跑 51 passed。
- **"64 passed"口径**：51 + `test_session_closure.py` 13 = 64，可复现（13 项亦通过），但报告未说明该口径的组成；其中 16 项（P1-2/P1-3 的 10+6）对生产行为零约束，**"相关测试 64 通过"的可信度仅覆盖 P1-1 与 F1 的 helper 行为**。
- **全量测试**：实跑 `tests/vln` → **2 failed, 1834 passed, 13 skipped**，与报告一致；F1 引入的回归 `test_destroy_actors_skips_dead_and_reports_failures` 已消失。
- **两个失败**：`test_image_input.py::test_existing_repository_image_summary` 与 `test_server_client.py::test_the_four_repository_images_are_all_loadable`——与前两次评审结论一致，为既有图片数据漂移（`images/` 12 张 vs 期望 4 张，多出的 8 张 mtime 2026-10-17），与本次修改无关。
- **是否通过削弱断言换通过**：P1-1 的原断言 `dead.destroyed is False` 被保留；唯一改动是把 `"...failing" in errors[0]`（字符串包含）合法地适配为 `in errors[0]["message"]`（dict 字段包含），语义等价，不属于降低条件。P1-2 测试不属于削弱——它们从一开始就未连接生产。
- **未发现本次修改导致的新测试失败**。

## 6. Git Diff 核查

- branch：`cap-07b-06-final-parking`；HEAD：`74036d0c1fdbff5224d4ccabf538b5c47fffe0c7`（新提交，`9cd14ce` 的线性后代；该提交将此前未提交的 F1 与本次 R1 一并入库，5 个文件）。
- 修改文件：`scripts/carla_cap08c02_live_parking.py`、`src/vln/carla/session.py`、`tests/vln/test_carla_observation.py`（修改）、`tests/vln/test_live_parking_close_reason.py`、`tests/vln/test_pre_entry_close_order.py`（新增）。工作区仍有 534 项其他未提交修改，与本任务文件无交叠（用户既有状态，保留原状）。
- 范围核查：未触碰 FinalParkingVerifier/ParkingCompletionGate 判定条件（diff 中相关行均为结果装配的读取侧）；未触碰 Kernel Authorization 执行链；未引入额外 Session 状态管理机制（仍为 `_session_closed` 标志 + helper）；无 pyproject/依赖变更；`git diff --check` 未见异常。
- 无未经说明的用户工作区修改被覆盖。

## 7. 问题清单

| # | 严重程度 | 位置 | 问题 | 复现路径 | 实际影响 |
|---|---|---|---|---|---|
| 1 | **P1（未修复的原始 P1-2）** | `carla_cap08c02_live_parking.py:2575-2588`（对照 1778-1792） | `result["error"]` 优先短路：所有 raise 型安全停止路径（2380/2233/2142/2172/2399）close_reason 恒为 EXCEPTION，与 result.status=SAFE_STOP 不一致 | 任一 TARGET_VERIFICATION/TARGET_BINDING/GOAL_UNDERSTANDING blocked/entry 授权失败的真实运行 | session_closure.close_reason 与真实终止原因不一致——正是 F1-R1 要修的缺陷，换标签后依旧存在 |
| 2 | **P1（同一缺陷的第二面）** | 同上 2580-2584；数据源对照 `_set_stage` 1529-1556 与 16 处 `stage_results` 赋值 | `safe_stop/blocked` 只写入 `run_state["revisions"]`，`stage_results[*]["status"]` 生产恒缺失/词表不符（仅 POSE_REFINEMENT 有 status，值为 PASS/PARTIAL）→ SAFETY_STOP 分支不可达 | 非抛出失败（如 1592-1604 "Entry did not complete"）→ close_reason=FAILURE vs status=SAFE_STOP | 同上；修复应改读 `run_state["revisions"][-1]["status"]` 或让失败站点写入 stage_results.status |
| 3 | **P1（测试有效性）** | `tests/vln/test_live_parking_close_reason.py:17-53` | 分类逻辑为测试内副本 + `_make_state` 构造生产不存在的 `stage_results[...]["status"]` + `result={}` 回避 raise 事实；10 项全过但零生产绑定 | 修改生产分类为任意值，10 项测试仍通过 | P1-2 的"测试通过"声明不构成行为证据，掩盖了问题 1/2 |
| 4 | P2 | `tests/vln/test_pre_entry_close_order.py`（全文） | 6 项顺序测试均未加载生产 except/finally；顺序由测试语句排布；"不掩盖异常"测试验证内嵌复写 | 将 `host_client.close()` 加回 except 块，6 项测试仍全过 | P1-3 生产修复无回归保护（生产代码本身经核查正确） |
| 5 | P3 | `carla_cap08c02_live_parking.py:2605-2607` | finally 中 `_stop_planner_bridge` 未包 try，理论上传出异常会替换原始异常并跳过 env 恢复（函数内部基本自守；F1 之前即存在，非本次引入） | `_stop_planner_bridge` 抛出（如 `state["process"]` 缺失） | 理论性残留，非本次回归 |

## 8. 最终结论

1. **三个 P1 是否全部修复？否。** P1-1 修复（代码+真实测试）；P1-3 修复（代码经核查正确，测试无保护力）；**P1-2 未修复**（生产路径下 SAFETY_STOP 分类不可达且被 EXCEPTION 短路，status 与 close_reason 的不一致持续存在，仅 SUCCESS 判定得到真实改进）。
2. **是否可以关闭 CAP-11A-04-F1-R1？不可以。** 需先完成 P1-2 的最小修复：分类顺序调整（stage 终止状态先于 `result["error"]`）+ 数据源改用 `run_state["revisions"][-1]["status"]`（或失败站点补写 `stage_results.status`），并把 close_reason 测试改为加载生产模块驱动真实分类函数（可参照 P1-1 测试的导入方式，或提取分类逻辑为可导入的生产函数后测试真实函数）。
3. **是否存在必须先修复的阻塞问题？** 是——问题清单 #1/#2/#3（同属 P1-2）。#4/#5 为非阻塞跟进项。
4. **验证边界**：本次仅代码审读 + 只读测试执行。P1-1/P1-3 的生产代码修复、F1 回归的消除经真实测试套件验证；**一切均未经真实 CARLA/Kernel Host 运行验证**；真实 CARLA destroy 异常消息与子串分类的匹配、"假设存活"策略在真实 API 上的表现、close_reason 在真实运行中的取值，均属未验证的运行时事项。

**本次评审不包含真实 CARLA 生命周期验证。**
