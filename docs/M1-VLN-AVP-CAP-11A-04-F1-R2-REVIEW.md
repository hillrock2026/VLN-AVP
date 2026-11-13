# CAP-11A-04-F1-R2-REVIEW

- 评审日期：2026-11-05
- 评审性质：独立、只读、证据驱动。未修改任何文件；未 commit/push；未启动 CARLA/Kernel Host；未触碰 sibling Agent-Kernel clone。
- 评审模型：GLM-5.3（相关测试与全量测试均实际复跑；生产终止路径逐一追踪）

---

### 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心结论：F1 遗留的 P1-2 在行为层面**已解决**——R1 的两个根因（`result["error"]` 短路导致 raise 型 SAFE_STOP 被标 EXCEPTION；查询生产从不写入的 `stage_results[*]["status"]`）都被消除：新生产函数 `determine_session_close_reason()` 从真实数据源 `run_state["revisions"][-1]["status"]` 读取终止状态，且 SAFETY_STOP 判定先于 error 检查；全部 7 条 SAFE_STOP 生产路径（6 raise 型 + 1 return 型）经逐一追踪均正确映射；测试真实绑定生产函数（16 项，含 raise 型 SAFE_STOP 与 `result["error"]` 共存的关键用例），对生产逻辑的错误修改必然失败。

两条非阻塞备注：(a) **报告声称"`_after_entry` 不再独立生成 close_reason、通过 return 进入主流程 finally"与代码不符**——git diff 证明 `_after_entry`（1778-1801）本轮完全未被改动，旧内联分类（含 R1 已证明不可达的 `stage_results` 查找）仍在并仍在 post-entry 路径上自行关闭 Session；经核查其全部可达输入下产出与生产函数**恰好一致**（SUCCESS 或 FAILURE），故当前无误分类，但形成双实现隐患且不受测试保护。(b) POSE_REFINEMENT / FINAL_VERIFICATION 两处 `status="failed"` 的阶段失败：close_reason=FAILURE 而 result.status=SAFE_STOP——这是既有 status 规则（任何 `run_state["failure"]`→SAFE_STOP）与分类器的语义差，分类器的 FAILURE 更准确，属范围外遗留。

---

### 2. 生产分类逻辑

`src/vln/session_closure.py:14-56` `determine_session_close_reason(result, state, run_state)`：

- **确为生产代码**：被 `carla_cap08c02_live_parking.py:2575` 在主流程 finally 直接调用（import 见 :76）；非测试副本。
- **输入与调用点一致**：finally 传入真实的 `result`（收尾装配中的 dict）、`state`（含 current_stage/completion_gate）、`run_state`（含 revisions/failure），三者均在该函数前初始化（:1489-1526）。
- **健壮性**：`run_state.get("revisions") or []`、`isinstance(last_revision, dict)`、`state.get("completion_gate") or {}` 全部空值安全；空 revisions/缺 status → None → 落入 EXCEPTION/FAILURE，无崩溃路径。
- **不再依赖虚构数据**：只读 `revisions[-1].status`、`completion_gate.parking_completed`、`result.error`、`run_state.failure`——四者均为生产真实写入的字段。无字符串猜测、无阶段名匹配。

逐类评估（结合生产状态如何生成）：

| 类别 | 判定 | 生产路径证据 | 结论 |
|---|---|---|---|
| SUCCESS | `COMPLETED` 且 `completion_gate.parking_completed is True`（:42-48） | gate 判定在 `_after_entry` 内 `_composite_completion_decision` 后写入 state（:1739,1747-1766），不可逆物理事实 | ✓ 要求任务完成+gate 确认，`parking_completed=False` 时不得 SUCCESS（测试 :166-180 覆盖） |
| SAFETY_STOP | `revisions[-1].status ∈ {safe_stop, blocked}`（:50-51），**先于 error 检查** | safe_stop 站点：ENTRY(:1600)/APPROACH(:2300)/TARGET_VERIFICATION(:2380)/entry 授权(:2394)/ALIGNMENT(:2464)；blocked 站点：GOAL_UNDERSTANDING(:2138,:2168)/TARGET_BINDING(:2231)。全部紧跟 `raise` 或 `return`（见 §3） | ✓ raise 型 SAFE_STOP 与 `result["error"]` 共存时正确判 SAFETY_STOP（R1 缺陷一的根因消除） |
| EXCEPTION | `result["error"]` 存在**且** `run_state["failure"]` 为空（:53-54） | 真实用例：`session.create failed`（:1944-1948 raise，无 failure）、sub-script 未预期异常、refinement 内部抛错（revisions[-1]=running） | ✓ 普通异常保留为 EXCEPTION，不被吞掉也不被误转 |
| FAILURE | 默认（:56） | 带 failure 的非安全停止：INVALID_EXPERIMENT_SETUP（:2121-2126，无 terminal revision）、refinement failed(:1668)、final verification failed(:1773) | ✓ |
| pre-entry | 空 revisions + error + 无 failure → EXCEPTION | create 失败、CARLA 连接失败等 | ✓（测试 :183-190 覆盖） |

`run_state["failure"]` 语义核对（P0-4）：它既记录安全停止也记录普通失败/INVALID 设置失败——新逻辑不把它当 SAFETY_STOP 依据（只用作排除 EXCEPTION），SAFETY_STOP 仅由 revision status 决定，普通 RuntimeError（无 safe_stop revision）不会被误判为 SAFETY_STOP。✓

### 3. revision 与最终状态一致性

- **唯一写入者**：`run_state["revisions"]` 仅由 `_set_stage`（:1548-1556）append（全文件 grep 确认，无其他 appender；sub-script 各自维护独立状态，不写此列表）。
- **终止性**：全部 8 个 safe_stop/blocked `_set_stage` 站点均**立即** `raise RuntimeError(run_state["failure"])` 或 `return`（1600→return 1604；2138→raise 2142；2168→raise 2172；2231→raise 2233；2300→raise 2304；2380→raise 2380；2394→raise 2399；2464→raise 2468）。raise 路径的 except/finally 不再调用 `_set_stage`；return 路径（Entry did not complete）之后的主流程（entry span、result 读取、收尾）也不调用。**因此 revisions[-1] 在所有终止路径上就是最终终止 revision**——这是本实现成立的实测依据，而非假设。
- **历史 safe_stop 后成功**：生产中不存在"safe_stop revision 后继续追加 revision"的流程（上述终止性保证）；SUCCESS 优先级最高为防御性设计，测试 :221-237 以三段 revision 序列验证其不受历史 safe_stop 锁定。
- **无 status 的 revision / 空列表**：`_set_stage` 恒写 status；函数对缺失仍安全（:36-40），测试 :193-218 覆盖。
- **写 failure 而不写 terminal revision 的路径**：INVALID_EXPERIMENT_SETUP 两处（:2121-2126 等，无 `_set_stage`）→ 判 FAILURE（非 SAFE_STOP、非 EXCEPTION）——合理，此类是可预期的设置失败。
- **状态来源歧义的最小修正建议**：无需修正数据源本身；遗留问题仅在 `_after_entry` 的第二套实现（§4）。

### 4. 两个生产调用路径

- **主流程 finally**（:2569-2584）：统一调用 `determine_session_close_reason`（:2575），R1 的 14 行内联分类已删除（git diff 确认仅此一个 hunk）。close → `host_client.close()`（包 try）→ bridge 停止 → env 恢复，顺序保持 R1 修复后的正确形态。
- **`_after_entry`（:1778-1801）：未被统一**。git diff HEAD 证明本轮对该函数**零改动**——旧内联分类（`stage_results[...]["status"]` 查找，其 SAFETY_STOP 分支自 R1 起即不可达）仍在，并在 entry 完成、refinement+final verification 走完的路径上**仍会自行关闭 Session 并置 `_session_closed`**。报告"`_after_entry` 不再独立生成 close_reason，通过 return 进入主流程 finally"**与代码不符**。
  - 现实影响评估：该块仅在 post-entry 深路径执行，其可达输入仅三种——COMPLETED+gate True→SUCCESS（与生产函数一致）；COMPLETED+gate False→FAILURE（一致，revisions[-1]=completed，fn 同样 FAILURE）；composite None→FAILURE（一致，revisions[-1]=failed）。**当前无误分类**。
  - 无重复关闭：`_session_closed` 标志先由 `_after_entry` 置位则 finally 跳过 close（但仍执行 host_client.close）✓；`_after_entry` 内 close 前的异常（如 refinement 抛错）→ except → finally 用生产函数分类 ✓；close 后的异常 → 标志已置，close_reason 保留 ✓。
  - 隐患：双分类实现并存——本轮任务要清除的正是"第二套手写分类器"这一类缺陷源头；未来修改生产函数不会同步到这份陈旧副本（其 SAFETY_STOP 分支本身即死代码）。最小修正：删除 :1778-1801 的内联分类，让这些路径落入主流程 finally（即真正实施报告所声称的行为）；或至少将该块改为调用生产函数。
- 无路径遗漏 close_reason：所有终止路径（含 `_after_entry` 早退、raise、正常完成）最终都有 close（`_after_entry` 块或 finally 之一），result 装配的三分支兜底（:2628-2656）不变。

### 5. 测试有效性与实际测试结果

- **真实绑定**：`tests/vln/test_live_parking_close_reason.py:20` 直接 `from vln.session_closure import determine_session_close_reason`；R1 的测试内副本 `_determine_close_reason` 已删除（278 行重写，195 insertions/83 deletions）。
- **数据形态**：revisions 条目使用 `_set_stage` 写入的真实结构（stage/status/context_revision/turn/request_id，:23-42 对照 :1548-1556）✓；不再构造生产不存在的 `stage_results[...]["status"]`。
- **场景覆盖**（16 项）：raise 型 SAFE_STOP 与 `result["error"]` 共存（:58-73，R1 关键缺陷用例）✓、binding/goal/approach/entry 各安全停止 ✓、非 raise 型 SAFE_STOP ✓、普通异常→EXCEPTION ✓、普通 FAILURE ✓、gate 成功→SUCCESS ✓、COMPLETED 但 gate False 不得 SUCCESS ✓、pre-entry 异常 ✓、空 revisions ✓、revision 缺 status ✓、历史 safe_stop 后成功 ✓、failure+非安全 revision→FAILURE ✓。
- **突变敏感性**：删除生产函数的 SAFETY_STOP 分支或改为 FAILURE → 7 项断言必然失败；破坏 EXCEPTION 条件 → 2 项失败；破坏 SUCCESS 优先 → 2 项失败。测试能够约束生产逻辑 ✓。未覆盖点：finally 调用点的接线（以纯函数提取而言可接受）与 `_after_entry` 陈旧块（§4，无测试保护——但该块行为当前正确）。
- **实际复跑结果**（与报告一致）：
  - 四文件相关测试：**70 passed**（16+13+35+6）；
  - 全量 `pytest tests/vln -q`：**2 failed, 1840 passed, 13 skipped**（较 R1 的 1834 +6，恰为 close_reason 文件 10→16 项）。
- **两个失败**：`test_image_input.py::test_existing_repository_image_summary`、`test_server_client.py::test_the_four_repository_images_are_all_loadable`——与前三次评审证据一致：`images/` 目录 12 张 vs 期望 4 张，多出的 8 张 mtime 2026-10-17（早于 F1/R1/R2 全部工作）；本轮 diff 不触及这两个测试文件与图片目录。既有性质确认，与本任务无关。

### 6. Git Diff 与范围

- Branch `cap-07b-06-final-parking`、HEAD `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7`（与报告一致，未提交本轮改动）。`git diff --check` 干净。
- 本轮实际改动（对照 HEAD）：`scripts/carla_cap08c02_live_parking.py` **仅 2 个 hunk**（:76 import；:2572-2584 finally 内联→生产函数调用）；`tests/vln/test_live_parking_close_reason.py` 重写；`src/vln/session_closure.py`（untracked，F1 创建）新增 `determine_session_close_reason`（:14-56），`close_kernel_session` 逐行比对与 R1 版本相同（未动）。
- 工作区其余 30 文件/5000+ 行差异为用户自 CAP-11A-04 时代延续的既有未提交修改，非本轮产物，未被覆盖或整理。
- 未触碰 Verifier/Gate 判定、Kernel 授权、pyproject 依赖（本轮 hunk 内无相关内容）。

### 7. 问题清单

| # | 严重程度 | 位置 | 问题 | 影响 | 阻塞与否 |
|---|---|---|---|---|---|
| 1 | P2（报告准确性 + 双实现隐患） | `carla_cap08c02_live_parking.py:1778-1801`；报告 §2 声明 2 | `_after_entry` 仍保留并执行旧内联分类与独立 close，与报告"不再独立分类、通过 return 进入 finally"不符；其 SAFETY_STOP 分支为 R1 起的死代码 | 当前所有可达输入下与生产函数产出一致，无现实误分类；但形成不受测试保护的第二套分类器，后续修改生产函数不会同步到此副本 | 非阻塞；建议立即以最小改动删除该块（让 post-entry 路径落入 finally）或改调生产函数，并同步修正报告表述 |
| 2 | P2（范围外语义遗留，如实记录） | status 规则（:2664-2674 `run_state["failure"]`→SAFE_STOP）对照 revision failed 站点 :1668/:1773 | refinement/final-verification 阶段失败：close_reason=FAILURE（准确）而 result.status=SAFE_STOP（过宽的既有 status 规则） | 分类器侧无误；status 与 reason 的词表差为 F1 之前即存在的行为，超出本任务边界 | 非阻塞、范围外；不在本任务修复要求内 |
| 3 | P3（设计取舍，已评估可接受） | `determine_session_close_reason` :47-48 | gate 成功后（parking_completed 不可逆）若收尾抛出未预期异常（如 entry result.json 解析），close_reason 仍为 SUCCESS，status 为 PASS，异常仅存于 result.error/traceback | 任务物理事实已完成，异常属报告侧且未丢失；反向降级反而会误述已完成任务。可接受的设计，需知晓 | 非阻塞 |

无 P0/P1。

### 8. 最终结论

1. **F1-R2 是否完成？** 核心目标（close_reason 生产分类正确 + 测试直接绑定生产函数）**完成**：生产函数正确且被 finally 真实调用；R1 的两个根因（EXCEPTION 短路、虚构数据源）均消除；16 项测试真实约束生产逻辑。附带声明"`_after_entry` 统一"未实施（问题 #1），但该路径当前无错误行为。
2. **F1 遗留 P1-2 是否解决？** **是**。7 条真实 SAFE_STOP 路径（TARGET_VERIFICATION/TARGET_BINDING/GOAL_UNDERSTANDING×2/entry 授权/APPROACH/ALIGNMENT 的 raise 型，与 ENTRY 未完成的 return 型）全部正确判为 SAFETY_STOP；真实未预期异常保留 EXCEPTION；SUCCESS 要求 COMPLETED+gate。R1 评审的"status=SAFE_STOP 而 close_reason=EXCEPTION"错配不再存在于任何生产路径。
3. **是否可以关闭 CAP-11A-04-F1-R2？** **可以关闭**（ACCEPTED_WITH_NOTES）。建议关闭前或紧随其后完成一项一行级清理：删除 `_after_entry` 的陈旧内联分类块（:1778-1801），实现报告原本声称的统一——这是唯一遗留的实质改进点，非阻塞。
4. **验证边界**：本次为代码级审读 + 只读单元测试复跑（70 相关通过、全量 1840 通过/2 既有失败/13 跳过，均与报告一致）。分类逻辑在真实 CARLA/Kernel Host 运行中的实际取值未经运行验证。

**本次评审不包含真实 CARLA/Kernel Host 生命周期验证，代码级验证不等于真实泊车运行验证。**
