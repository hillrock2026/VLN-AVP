# CAP-08A-01-REVIEW — Persistent Robotic Agent Runtime 与真实 CARLA 多轮执行闭环（独立评审，GLM-5.3）

Date: 2026-10-31
Mode: read-only review. 未修改任何源码、测试、配置、运行证据或 Git 状态；本文件是本次评审新增的唯一文件。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

CAP-08A-01 的四个核心目标（P0 当前源码构建与真实执行链、P1 Kernel Persistent
Session、P2 Kernel Context Runtime Integration、P3 同一 Session 下 ≥2 轮真实
CARLA 执行闭环）**全部由源码与真实运行证据支持，无实质性缺陷**。NOTES 为少量
非阻塞事项：一个陈旧的 Host+Bridge 测试断言（`records`，历史遗留、与本任务无关、
报告已如实披露）、Kernel C++ 9/9 测试只能以归档 ctest 输出为据（测试构建目录未
保留，评审者无法独立复跑）、以及若干报告已声明的实现边界（Context 更新与执行
非原子、无并发/Exactly-once、Session 不跨 Host 重启等）。

## 2. 评审方式与限制

实际独立检查了：

- Git 基线（branch/HEAD/status 计数/24 个已跟踪修改/Agent-Kernel 恰为 5 个文件的
  修改/sibling clone 干净且 HEAD 不变）；
- 新 Host 二进制（存在、size 594,952、SHA-256 `68e7f8d5…` 逐位命中）；
- 构建溯源（CMakeCache、build.ninja、ninja_log、host_binary.json、二进制内 6 个
  本任务新增独特字符串与当前源码双侧命中、源码 mtime 均早于构建时间）；
- Kernel 源码 diff 全读（runtime.h/runtime.cpp 的 Run/RunWorkflow/RunImpl、
  adapter 持久模式构造与 Submit、authority 工厂）；
- kernel_host.cpp 持久路径全读（g_sessions、Context 创建/读取/更新、
  revision 门、失败路径、控制面 session.create/get/close、one-shot 分发保持）；
- entry04 diff（会话线程化为可选字段，None 时行为不变）与 CAP-08A-01 runner；
- 四轮证据交叉核验（rounds.json、session_control.json、entry/ 的
  kernel_bridge_transactions.jsonl 与 result.json、kernel_host_stderr.log、
  read_only_preflight.json、carla_after.json）；
- 测试复跑：persistent-session 5/5（新 Host）、host+bridge+persistent 合并
  13 passed + 1 failed、全量 3 failed / 1511 passed / 173 skipped，均与报告一致。

未能独立验证（标注）：

- Kernel C++ 测试 9/9：测试构建目录已不存在，仅以
  `docs/evidence/cap-08a-01/test_output.txt` 中 ctest 输出
  （`100% tests passed, 0 tests failed out of 9`）为据；
- 协议 32 与 CAP-07B targeted 104 两组数字未逐项复跑（归档输出存在且与
  相关文件规模相符，全量套件复跑覆盖了其中大部分）；
- "运行过程中未做其他修改"属过程性主张，终态（status 274→275、
  24 修改清单与 git_state.txt 一致）与之相容但无法从终态完全证明。

## 3. Git / Build / Binary 基线核验

| 项 | 报告值 | 实测 | 一致 |
|---|---|---|---|
| Branch / HEAD | `cap-07b-06-final-parking` / `8bf61b1f…` | 相同 | ✓ |
| status entries | 274（含报告 275） | 275（报告 +1） | ✓ |
| 已跟踪修改 | 24（含 5 个 Agent-Kernel 文件） | 24，Agent-Kernel 恰为报告所列 5 文件 | ✓ |
| sibling clone | 干净 `dcd1341d…`，未用 | 干净，HEAD 相同 | ✓ |
| 新 Host SHA-256 | `68e7f8d5…` | 逐位命中 | ✓ |
| CMake source | `VLN-AVP/runtime_host` | CMakeCache 相同 | ✓ |
| Kernel source | 内嵌 `VLN-AVP/Agent-Kernel` | CMakeCache 相同，未用 sibling | ✓ |
| Context target 链接 | `agent_kernel_context` | CMakeLists:70 + build.ninja 78 处 | ✓ |
| 二进制↔当前源码 | 由当前工作树构建 | 6 个独特新增字符串双侧命中；源码 mtime(11:50–11:59:06) < 构建(11:59:21) | ✓ |

结论：CAP-08A-00 指出的"二进制与提交源码不一致"风险在本阶段被正确解决——
构建配置、构建日志、二进制哈希均已归档，且二进制内容与当前工作树源码可对应。

## 4. P0 真实执行链核验 — PASS

- Host 分发保持：`ExecuteViaKernel` 无 session_id 时走原 one-shot 路径；控制面
  capability（session.create/get/close）单独分发（kernel_host.cpp:1503-1646）。
- 持久路径执行链：新 Runtime → RegisterCapability（bridge 配置时
  `parking.move → vln.parking.carla`）→ `IssueRuntimeExecutionAuthority(*runtime,
  *session, true)` → Submit → Observe → GetInvocationResult → Stop
  （kernel_host.cpp:1292-1342），即 Kernel Host → Runtime → Resolver/Executor →
  Provider → Bridge → CARLA 全链真实。
- 真实运行证据：`entry/kernel_bridge_transactions.jsonl` 4 笔交易全部
  `authorized=true, status=completed`，pre/post 为真实 CARLA 状态；
  `entry/result.json` 的 `agent_kernel.host_exe` 即新二进制路径、
  `capability_provider=vln.parking.carla`、`single_use_permits=true`。
- 安全机制未移除：bridge 的 token/单次 permit/payload 匹配/单执行锁未变；
  entry04 diff 仅新增可选 session 字段与响应记录（57 行），路由仲裁、预检、
  相关性校验链路原样；无效 bridge 配置仍 fail-closed exit 3。
- 未发现 Stub/Mock 路径参与真实运行（bridge endpoint 127.0.0.1:34751，
  provider 为 carla）。

## 5. P1 Kernel Persistent Session 核验 — PASS

源码（Kernel 侧）：

- `Runtime::Run(session)` → `RunImpl(session, nullptr, true)`：原 one-shot
  语义逐字保持（runtime.cpp:67-69）。
- `Runtime::RunWorkflow(session, workflow_id, keep_session_active)` →
  `RunImpl(session, &workflow_id, !keep_session_active)`（:71-75）。
- `RunImpl`：要求 Runtime `kCreated`、Session `kReady`、目标 Workflow 属于该
  Session；`shutdown_session` 同时守卫 `kSessionStarted` 事件与
  `session.Shutdown()`/`kSessionCompleted`（:135-139, :292-301）——持久运行后
  Session 保持 READY，注释明确"由 owner 显式关闭"。
- Adapter 持久模式：构造器持有非拥有 Session 指针；Submit 在该 Session 中新建
  一个 Workflow+Task 并只运行该 Workflow（adapter.cpp diff）；one-shot 分支
  原样。新 authority 工厂仍从 authority 模块内构造 adapter，未开旁路。

源码（Host 侧）：

- `g_sessions` 持有 `unique_ptr<ak::Session>`（SessionBuilder
  `WithMaxWorkflows(4096)` → Initialize → Activate）与
  `unique_ptr<ak::context::Context>`（kernel_host.cpp:998-1061）。
- 每轮新 Runtime + 在同一 Session 中新 Workflow/Task（:1289-1342）。

运行证据（session_control.json / rounds.json）：

- 4 轮 session_id 全部 `cap08a-01-s1-1793419288`；task 1001-1004、
  workflow 2001-2004 互异；每轮 `session_state=READY`。
- `session.get`：READY、workflow_count=4、task_count=4、revision=4、turn=4，
  4 个 Workflow 均 COMPLETED、各 1 Task。
- `session.close` → DESTROYED；close 后 `session.get` 与 parking.move 均被
  `session-closed` 拒绝。
- 两 Session 隔离与 revision 门由集成测试覆盖（见 §8）。

不构成 Persistent Session 的四种情形（新 Session/仅 ID 复用/VLN-AVP 自持
Mission/无对象关联）均不存在的证据：Host 持有的是真实 `ak::Session` 对象，
Session 内 Workflow 计数与状态由 Kernel Session API 枚举返回。

## 6. P2 Kernel Context Runtime Integration 核验 — PASS

- 每个 Session 一个真实 `ak::context::Context`，`vln.mission` 类目 Context
  Object 经 Creation 服务 Create/Initialize/Activate（:1020-1047）。
- 执行前读取：`Access().InspectObject`（:1063-1074），`context_before` 来自
  Kernel Context，非 runner 缓存（runner 只记录 Host 响应字段）。
- revision 门：`expected_context_revision` 不匹配 → `context-revision-mismatch`
  错误、`context_updated=false`，位置在 RegisterCapability/Submit 之前
  （:1274-1287）——**先于任何 Provider/Bridge/CARLA 调用**；测试
  `assert len(state.calls) == calls_before` 证明 handler 未被调用。
- 执行后更新：`Update().BeginUpdate/ApplyUpdate/CompleteUpdate`（:1076-1098），
  成功后才 `++revision`；内容含 turn/revision、task/workflow id、
  status（completed/rejected/failed）、domain、解析后的 bridge 输出与
  vehicle pre/post/moved/stop_reason、`real_carla_execution`、错误信息。
- 失败不记成功：authorization 拒绝 / Provider 失败 / Bridge 不可用三场景由
  集成测试断言 `context_after.real_carla_execution is False`、status=failed、
  handler 调用数不变；Context 服务更新失败 → `context_updated=false` 且响应
  observation 置 failure（:1462-1470）。
- 跨轮消费：rounds.json 中 round-2 `context_before` 与 round-1 `context_after`
  **字典级完全相等**（含 vehicle post-state `(-5.7311,-20.6985)`）；集成测试
  同样断言 `second.context_before.vehicle.post_state.x ==
  first.context_after.vehicle.post_state.x`。

架构边界（如实）：Context 读写位于 Kernel Host composition 层（使用真实 Kernel
Context 服务），Runtime/Executor 内部不直接读写 Context。按本任务验收口径
（Session 绑定 + 执行前读取 + 执行后反馈更新 + 下一轮读取），最小集成成立；
更深层注入属未实现边界，报告 §4.3/§9.2 已明确声明，未夸大。

## 7. P3 真实 CARLA 多轮闭环核验 — PASS

对全部四轮做了交叉核验（rounds.json × bridge transactions × entry 证据）：

| Round | Request | Task/Wf | Rev | pre → post（CARLA 实测） | moved | 与上轮 post 间隙 |
|---|---|---|---:|---|---:|---:|
| 1 | cap07b-04-s01-req-10772724 | 1001/2001 | 1 | (-3.9963,-17.1861)→(-5.7311,-20.6985) | 3.9175 | — |
| 2 | cap07b-04-s02-req-10773057 | 1002/2002 | 2 | (-5.7311,-20.6986)→(-9.475,-21.5435) | 3.8381 | 0.0001 m |
| 3 | cap07b-04-t03-req-10773396 | 1003/2003 | 3 | (-9.475,-21.5435)→(-7.1134,-21.1062) | 2.4017 | 0.0000 m |
| 4 | cap07b-04-t04-req-10773770 | 1004/2004 | 4 | (-7.1133,-21.1062)→(-9.4862,-21.2488) | 2.3772 | 0.0001 m |

- 每轮 pre/post 与对应 bridge 交易的 `pre_state/post_state/moved_m` **逐位一致**；
  位置真实变化（非仿真器本地状态冒充）。
- 帧号连续性：CAP-07B-06 终帧 10772665 → 本轮首请求帧 10772724，同一 CARLA
  服务器进程、未重启；read_only_preflight（0 actor）与 carla_after
  （0 actor/0 vehicle/0 vln、host_process_present=false、sync 0.05）证明运行前
  世界干净、运行后清理彻底——本阶段补上了 CAP-07B-06 评审指出的"运行后复查
  未归档"缺口。
- Entry 终态 (-9.4864,-21.2488,-176.5466°) 与历史确定性 Entry 链一致；
  `ENTRY_COMPLETED`、`parking_completed=false`、无 PARKING_COMPLETED 产物——
  报告未把 Entry 完成夸大为停车完成。
- Taichu：全程无模型调用（确定性 Entry 路由/控制器），报告如实声明，属任务
  边界而非缺陷（CAP-08B 范畴）。

## 8. P4 测试与故障处理核验 — PASS（1 个历史遗留失败）

我复跑的结果：

| 测试组 | 报告 | 我的复跑 |
|---|---|---|
| persistent-session（新 Host，fake bridge） | 5/5 | **5/5**（5 个用例名与报告覆盖清单一致） |
| host+bridge+persistent 合并 | 13 passed + 1 failed | **13 passed + 1 failed**（同一 `records` 陈旧断言，tests/integration/test_carla_kernel_execution.py:146；其前断言 carla_completed/moved_m/stopped 均通过方能到达该行） |
| 全量 | 1511/3/173 | **1511 passed, 3 failed, 173 skipped**（3 个失败与基线相同：NAV-09 + 两个 images 计数断言；173 skips 含未设 VLN_KERNEL_HOST_EXE 时跳过的 5 个 persistent 测试） |
| Kernel C++ | 9/9 | **未能独立复跑**（构建目录未保留）；以 test_output.txt 的 ctest 输出为据 |
| 协议 32 / CAP-07B targeted 104 | — | 未单独复跑，归档输出在案 |

关键安全断言核验（测试源码逐条确认）：

- revision 不匹配 → `context-revision-mismatch` 且 handler 调用数不变（先拒后动）；
- 授权拒绝（无 permit）→ execution failed、context 记 failed、
  `real_carla_execution=false`、handler 未被调用；
- Provider 失败 / Bridge 不可用 → 不记成功；
- 两 Session 隔离（S2 看不到 S1 的 vehicle/turn）；
- session.get/close/close 后拒绝（控制面 + parking.move 双路径）。

`records` 失败定性正确：bridge 有意向 Host 只转发 validation summary
（kernel_bridge.py:410-433 注释），该断言早于本任务存在且对新旧二进制同样
失败，与 CAP-08A-01 改动无因果关系；不得表述为全部通过。

## 9. Q1–Q6 明确回答

**Q1 Kernel Persistent Session 是否真实成立？** 成立。Host 持有真实
`ak::Session` 对象（非 ID 复用、非 VLN-AVP 侧状态），4 个真实 Workflow/Task
经 Kernel API 加入同一 Session 并逐个执行，Session 全程 READY，`session.get`
枚举的 workflow/task 状态来自 Kernel Session 本体，close 走 Shutdown/Destroy
且其后请求被拒。源码（runtime.cpp RunImpl 守卫、adapter 持久分支、
kernel_host.cpp g_sessions）与运行证据（rounds/session_control/transactions）
双重支持。

**Q2 每轮新 Runtime 是否违反 Persistent Session？** 不违反。任务要求的是
Persistent Session，不是 Persistent Runtime；报告如实区分。实现上每个新
Runtime 只执行本轮新 Workflow（`only_workflow`），不复跑历史 Workflow；
`invocationResults_` 按 Run 清空且 Host 在每次 Run 后立即取结果；Session 的
Workflow 生命周期由恰好一个 Runtime 推进，未发现跨 Runtime 状态污染。
Runtime 一次性 + Session 持久是自洽的组合。

**Q3 Context Runtime Integration 是否成立？** 成立（本阶段口径）。Host
composition 层使用真实 Kernel Context 服务完成 Session 绑定、执行前
InspectObject 读取、revision 先验门（先于任何执行）、执行后
Begin/Apply/Complete 更新（内容为真实 bridge 返回的 CARLA pre/post），且
round-2 逐字段消费 round-1 反馈。Runtime/Executor 内部注入属未实现边界，
报告未夸大；按所有者确认的架构决定（Kernel 提供通用机制、VLN-AVP 提供领域
内容为 `vln.mission` Context Object），该分层合规。

**Q4 真实 CARLA 多轮闭环是否成立？** 成立。Session/Task/Workflow/Context
revision/Bridge transaction/CARLA 车辆状态六者可完整关联（§7 表格逐轮对上），
四轮全部 `authorized=true→completed`，车辆状态链间隙 ≤0.1 mm，位移 3.92/
3.84/2.40/2.38 m 为真实运动。

**Q5 是否存在推翻 PASS 的关键缺陷？** 未发现。安全性（token/单次 permit/
授权/预检/SAFE_STOP/timeout/fail-closed）未被触碰；revision 门先于执行；
失败不记成功；无旁路路径（新 authority 工厂仍在 authority 模块内签发）。

**Q6 报告范围表达是否准确？** 准确。Entry≠parking completed（false，无
artifact）；无 Taichu（明示）；Session 不跨 Host 重启（in-memory，明示）；
Context 未进 Runtime/Executor 内部（明示）；无并发/Exactly-once/自动重试/
崩溃事务恢复、Context 更新与执行非原子（§9.2 逐条声明）。以上均属本任务
非阻塞边界。唯一补充建议：报告可加一句说明"执行失败的轮次也会消耗一个
turn 并递增 revision（记录为 failed）"——这是合理设计且测试已覆盖，但读者
容易误读"revision 只在成功时递增"（报告原文指 Context 服务更新成功，非执行
成功），措辞可更精确。

## 10. 阻塞问题与非阻塞备注

**阻塞问题：无。**

非阻塞备注：

1. [历史遗留] `test_carla_kernel_execution.py:146` 的 `records` 陈旧断言仍
   失败（新旧二进制同样失败，与本次改动无关）；建议在 CI 门禁前修正测试或
   契约。
2. [验证限制] Kernel C++ 9/9 无保留的测试构建目录，评审只能采信归档 ctest
   输出；建议后续保留 kernel-tests 构建目录或记录其路径。
3. [设计说明] 失败轮次消耗 turn/revision（诚实记录为 failed）——正确但建议
   在报告/文档中显式说明语义。
4. [实现观察] 新 Workflow 识别取 `workflows_after.back()`，依赖枚举顺序；在
   当前单线程顺序 Host 下正确，若未来并发需重做（属已声明的无并发边界）。
5. [实现观察] `g_closed_sessions` 永不清理（内存影响可忽略）。

## 11. 最终验收矩阵

| 验收项 | 结果 | 关键依据 |
|---|---|---|
| P0 当前源码构建 + 真实执行链 | **PASS** | CMakeCache/ninja_log/host_binary.json + 二进制字符串与源码双侧命中 + entry 证据 4 笔授权交易（新二进制、carla provider、单次 permit） |
| P1 Kernel Persistent Session | **PASS** | RunImpl shutdown 守卫 + adapter 持久分支 + Host g_sessions；4 轮同 Session/异 Task/Wf、READY、get/close/拒绝、双 Session 隔离 |
| P2 Context Runtime Integration | **PASS** | 真实 Context 服务三段更新 + InspectObject 前读 + revision 先验门（先于执行）+ r2 逐字段消费 r1 + 失败不记成功（测试断言 handler 未调用） |
| P3 真实多轮 CARLA 闭环 | **PASS** | 4 轮六元组关联、状态链 ≤0.1 mm、位移真实、ENTRY_COMPLETED、parking_completed=false、清理归档 |
| P4 测试 | **PASS（1 历史遗留失败）** | 复跑 5/5、13+1、1511/3/173 与报告一致；失败定性正确 |
| 报告准确性 | **PASS** | 范围、边界、未实现项逐条与实际一致；无夸大 |

**结论：CAP-08A-01 核心目标真实达成，裁决 ACCEPTED_WITH_NOTES。**
Persistent Session、Context Runtime Integration（Host composition 层最小集成）
与同一 Kernel Session 下四轮真实 CARLA 执行闭环均有可复现的源码与原始证据
支撑；`parking_completed=false` 如实保持；CAP-08B 可在此基线上推进。
