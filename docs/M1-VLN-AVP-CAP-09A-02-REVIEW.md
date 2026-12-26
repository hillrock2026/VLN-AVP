# M1-VLN-AVP-CAP-09A-02-REVIEW
# Cross-Session Parking Experience Retrieval & Context Injection 独立评审

- 评审日期：2026-10-31
- 评审对象：`docs/M1-VLN-AVP-CAP-09A-02-RESULT.md`（DeepSeek 实施报告）
- 评审方式：只读代码审阅 + 测试复跑 + 独立端到端复现
- 最终裁决：**ACCEPTED_WITH_NOTES**

---

## 1. 评审范围与方法

本次评审只针对 CAP-09A-02 声明的能力链路：

```text
Persistent SQLite Memory
  -> Provider metadata 枚举
  -> MemoryService RestoreEntry + Retrieve（新进程）
  -> ParkingSceneQuery 匹配/过滤/排序
  -> 既有 session.context.update 注入
  -> planner.plan 读取同一 Context
  -> taichu_planner_bridge select_context + compose_prompt
  -> 最终 Taichu Planning Input
```

评审方法：

1. 逐行阅读新增/修改的实现（Python 与 C++ 两侧）。
2. 逐行阅读 30 项新增单元测试与 8 项新增集成测试。
3. 复跑报告中的全部测试命令并对数。
4. 在 CAP-09A-01 证据数据库的**副本**上独立复现检索、匹配、注入与最终 Prompt（不触碰原证据库）。
5. 核验 Git 状态、sibling clone、模型配置与 CARLA 执行边界。

未重新评审 CAP-09A-01 全部实现、未审计 Agent-Kernel 整体、未讨论 Autoware / 模型微调 / 向量数据库 / CAP-09A-03 实验设计。

---

## 2. Git / Worktree 核验

| 核验项 | 结果 |
|---|---|
| Branch | `cap-07b-06-final-parking`，与报告一致 |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`，与报告一致 |
| CAP-09A-01 既有修改 | 全部保留（`memory_services.hpp/.cpp`、`memory_provider_sqlite.*`、两个 CMakeLists、`pyproject.toml` 的 `vln.memory` 包注册） |
| CAP-09A-02 修改的已跟踪文件 | 与报告 §2.2 完全一致：`runtime_host/kernel_host.cpp`（+64 行）、`scripts/carla_cap08c01_session_parking.py`（+16 行）、`src/vln/vlm/context_prompt.py`（+326 行）、`memory_provider_sqlite.hpp/.cpp`（09A-01 新文件继续编辑） |
| CAP-09A-02 新增文件 | 与报告 §2.3 一致：`src/vln/memory/experience_retrieval.py`、`experience_context.py`、`agent_kernel_memory.py` 扩展、`memory_host/memory_host.cpp`、4 个测试文件 |
| 未报告的修改 | 未发现。`configs/` 无改动；`src/vln/vlm/server_client.py` 等模型客户端文件未修改 |
| sibling clone `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` | 干净（`git status --porcelain` 0 项），未被修改 |
| 模型配置 / CARLA 车辆执行 | 无改动。carla 脚本 diff 仅涉及 Context payload 传递与相等性检查容忍（`_context_payload` / `_write_context_state`），控制器、执行、清理逻辑未动 |
| commit / push | 无，与声明一致 |

工作区其余大量未跟踪文件（docs 报告、历史 scripts、images/ 等）为既有状态，符合"不清理工作区"约定。

---

## 3. Memory Retrieval 核验（核心评审一）

### 3.1 ListObjects 与 memory_host list

- `SQLiteMemoryProvider::ListObjects`（`Agent-Kernel/src/memory/memory_provider_sqlite.cpp:637`）执行的 SQL 为 `SELECT object_id, metadata FROM memory_objects ORDER BY object_id`——**只读、只取 id 与 metadata，不含 content**。
- 损坏行（id 非法 / metadata blob 缺失 / metadata 反序列化失败）跳过并计入 `skipped`，不会中断枚举。
- 该方法是 Provider 专属 API，未加入 `IMemoryProvider` 接口；`Store/Load/Remove` 代码路径未改动。
- `memory_host.cpp::HandleList`（`memory_host/memory_host.cpp:333`）只透传 `object_id + metadata + skipped_count`，不返回 content。
- 注意点（非缺陷）：`ListObjects` 不校验 content 完整性哈希；content 完整性由后续 `LoadObject`（RestoreEntry 路径）校验。集成测试 `test_retrieval_excludes_a_corrupted_memory_object` 证明损坏 content 的对象在恢复读取时被排除。分层正确：**枚举只是候选索引，永不直接成为经验**。
- "Object 不存在但 Metadata 有效"的情况不存在：枚举直接来自 `memory_objects` 行本身；对象被删则行被删（`kDeleteSql`）。

### 3.2 MemoryService 恢复读取

- `memory_host.cpp::HandleRetrieve`（line 467）真实执行：`CreateDomain → MemoryService::RestoreEntry(entry_id, domain_id, object_id) → MemoryService::Retrieve(entry_id) → GetEntryMetadata(entry_id)`，并在响应中携带 `metadata_matches_entry`。
- Python 侧 `AgentKernelMemoryClient.retrieve_experience()`（`src/vln/memory/agent_kernel_memory.py:401`）在客户端再校验：
  - `metadata_matches_entry is True`（Entry/Object metadata 一致）；
  - content 严格反序列化为当前 `ParkingExperience` schema（不兼容即抛错）；
  - `expected_experience_id` 与内容中经验 ID 一致；
  - stored metadata 与内容派生 metadata 全等。
  任何一项失败 → `MemoryHostError` → 该候选进入 `diagnostics.excluded`，原因 `retrieval_or_content_invalid`。
- Provider 枚举结果**没有**被当作 MemoryService 结果使用；`list_stored_experiences()` 仅产出候选描述符，并额外校验 `classification == "vln.parking.experience"`、label 为 `pexp-*`、确定性 object_id 与 label 一致。

### 3.3 新进程 / 新实例证据

每次操作都是一次新的 `subprocess.run` 调起 `memory_host` 进程，响应中的 `pid` 来自该进程真实的 `getpid()`（`memory_host.cpp:87,619`）。评审独立复现（真实证据库副本）：

```text
index_pid:      2495085
retrieval_pids: [2495086]
```

索引与内容读取确为不同进程；报告中的 `2385020 / 2385021` 机制成立，非伪造值。集成测试 `test_real_memory_retrieval_filters_unverified_records` 亦断言 3 个 retrieval PID 互不相同且都不等于 index PID。

### 3.4 状态过滤

`retrieve_parking_experiences()`（`src/vln/memory/experience_retrieval.py:670-697`）在 MemoryService 恢复读取之后逐一检查：

- `experience_status == verified`（Candidate / Invalidated 被排除）；
- `verification.verification_status == verified`；
- `validity_status == valid`。

排除原因逐条写入 `diagnostics.excluded`。单元与集成测试均覆盖 Candidate、Invalidated、损坏 Object、Metadata/Content 不一致、Schema 999 五类排除。**结论不是依据报告自述，而是依据代码与复跑的测试。**

---

## 4. Scene Matching 核验（核心评审二）

### 4.1 匹配等级实现与语义

`match_parking_scene()`（`experience_retrieval.py:336-509`）：

| 等级 | 实现语义 | 与声明一致性 |
|---|---|---|
| `exact` | map+target 双方已知且一致；所有 critical 字段均已知且无冲突；无非关键冲突；至少一个 map/target 之外的匹配字段 | 一致（略严于宽松解读，见 P3-2） |
| `strong` | map+target 已知且一致、无 critical 冲突，但存在 critical 未知（如 parking_type）或非关键环境差异 | 一致 |
| `partial` | 仅 map 或 target 之一匹配；或全部障碍物字段未知；或无可比字段 | 一致；`decision_eligible` 仅 exact/strong，partial 默认不注入 |
| `incompatible` | 任何已知 critical 字段冲突（map/target/parking_type/五项障碍物字段） | 一致 |

### 4.2 Unknown 语义

- `_compare_field`：任一侧为 `None` → 记入 `unknown_fields`、返回 `None`、**不得分**。Unknown 永不产生正向匹配证据。
- 障碍物存在性只从真实值推导：`parked_obstacle_present` 需要 actor/role 真实存在（缺失即 unknown，绝不解释为"无障碍"）；`static_obstacle_present` 由点云数 `>0` 推导（缺失即 unknown）；碰撞按零/非零分类。
- 全部障碍物字段未知 → 强制降为 `partial`（`experience_retrieval.py:464-467` 注释明确"未知障碍物条件不是空场景的证据"）。
- `parking_type=None` 保持 unknown，不推断平行/垂直；当前场景信息不足不会提升等级。
- 单元测试 `test_parking_type_unknown_is_never_a_match`、`test_obstacle_condition_unknown_is_never_a_match`、`test_all_unknown_scene_is_partial_and_matches_nothing` 逐项验证。

### 4.3 排序

`_sort_key = (level rank, -score, experience_id)`——确定、可重复；经验 confidence 与时间新旧**不参与**排序（`test_high_confidence_experience_does_not_override_scene_mismatch` 同时确认场景冲突时 confidence 无法翻案）。3 条注入上限由 `DEFAULT_INJECTION_LIMIT=3` + `test_decision_injection_is_capped_at_three_most_relevant` 验证。

### 4.4 真实经验匹配结果

评审在真实证据库副本上独立复现：

```text
experience_id = pexp-dff27c6dec48017415005e0b
match_level   = strong
match_score   = 100.0
unknown_fields = ['parking_type']
conflicting_fields = []
```

与报告 §4.4 完全一致。`parking_type` 真实数据缺失，保持 unknown，因此是 strong 而非 exact——符合规则。Prompt 渲染的是 `match_level=strong`（权威语义），并显式列出 unknown 字段。

备注（P3-1）：`match_score` 是加权分封顶 100（map40+target30+障碍25+环境9=104→100），strong 等级也可能显示 100.0，单独看分数易被误读为"完全匹配"。等级字段是主语义且已渲染，不构成功能缺陷。

---

## 5. Session Context Injection 核验（核心评审三）

### 5.1 单一 Session 原则

`inject_historical_experience()`（`src/vln/memory/experience_context.py:242`）：

1. `session.get` 读取当前任务 Session；
2. 仅当返回 `session-not-found` 且 `create_session=True` 时，用**同一个 session_id** 调用既有 `session.create`——创建的是当前任务 Session 本身，不是第二个任务 Session；
3. 无 decision 匹配时在触碰 Session 之前提前返回（`host.requests == []` 有测试断言）。

未引入 Mission、第二状态机、独立 Context Manager 或独立 Memory Runtime；`memory_host` 是单请求进程适配器（其头文件 NON-responsibilities 明确声明）。

### 5.2 Revision guard 与结果校验

- `expected_context_revision=before` 随 `session.context.update` 发送；kernel 侧（`runtime_host/kernel_host.cpp:1765-1771`）在 revision 不匹配时拒绝。
- Python 侧依次校验：`accepted` + `observation_status=="success"` + `context_updated is True` + `after > before`；任一不满足 → `injected=False` 带明确 error，**不伪造成功**。
- 读回更新后 Context：逐字段断言 `historical_experience == 注入块`，且**原有 parking 字段（current_stage / completed_stages / target 等）逐项不变**（`experience_context.py:443-455`）。

评审独立复现 revision 序列：注入 0→1，第一次 planner.plan 1→2，第二次 2→3，与报告一致。

### 5.3 Kernel 侧兼容性（diff 核验）

- `HandleSessionContextUpdate`：接受 `kind=stage_transition|experience_retrieval`；`historical_experience` 必须为 object，`experience_retrieval` 必须携带它；**普通 stage 更新未显式提供经验块时保留已有块**（kernel_host.cpp diff，"Parking updates replace the current snapshot, but a previously injected historical experience is preserved"）。
- `HandlePlannerPlan`：从持久 Session Context 取出已有 `historical_experience` 并保留进 planning domain——请求自带 domain 不能静默删除经验块。
- carla 脚本 `_write_context_state` 的相等性检查容忍 Kernel 保留的块；`_context_payload` 在 state 含块时随 payload 传递。均为 Context 兼容逻辑，未触及 CARLA 执行。

覆盖缺口（P3-3）：**"注入之后再做 stage_transition 且经验块保留"** 这一具体场景没有直接测试（现有测试是先写 stage 再注入，以及 planner.plan 两次保留）；carla 脚本容忍分支同样未被测试走到。实现代码已审阅成立、planner 等价路径已测，列为后续补测项。

### 5.4 经验摘要边界

- 默认最多 3 条；单条 strategy/execution 摘要 320 字符截断；整块 JSON 超 4000 字符时丢弃末尾条目（`build_historical_experience_context`）。
- 完整 Experience/Verifier payload 不进入 Prompt：进入 Context/Prompt 的是 `to_context_summary()` 的精简视图（id、来源 session、等级、字段、两条摘要、verifier hash、gate decision id、`historical_reference_only`）。
- Prompt 侧再次独立限额：`MAX_HISTORICAL_EXPERIENCES=3`、`MAX_HISTORICAL_CHARS=1800`。

---

## 6. Planner / Final Planning Input 核验（核心评审四）

### 6.1 Context 真正进入 Planner

- `HandlePlannerPlan`（kernel_host.cpp:1390-1501）通过 `ReadPersistentContext` 读取**持久 Session Context**，校验 `expected_context_revision`，并把 `goal["context"]`（完整 Context）与 `goal["domain"]`（含保留的经验块）放入 `PlanningRequest`——不是请求里的过期副本。
- 集成测试与评审复现均确认第二次 `planner.plan` 仍从同一 Context 读到经验。

### 6.2 Prompt 渲染（独立复现）

评审使用**真实 `taichu_planner_bridge.py` 模块**（测试 harness 经 `spec_from_file_location` 加载真实脚本，仅以 `_FakeBackend` 替换模型服务）+ 真实 `kernel_host` + 真实证据库副本，独立复现最终 Planning Input：

```text
injected: True, revision 0 -> 1 -> 2 -> 3
image_is_current: True（backend 收到的是当前图像路径）
prompt 内含：experience_id / source_session=cap08c-02-s1 /
  verifier hash / gate decision id / match_level=strong /
  当前指令 "CURRENT VISUAL TASK: park in the empty bay" /
  全部 7 条历史使用规则（含 "Historical verified experience is
  reference information only"、"当前相机观察和当前车辆状态优先"、
  "历史经验从不授权车辆运动；所有运动仍需现有规划、仲裁、
  Kernel Authorization 和执行链路"）
second planner.plan 后经验仍在 prompt 与 Context 中
```

`select_context()` 对经验块的校验是 fail-closed：schema_version 必须 1、source 必须 `agent_kernel_memory`、`retrieval_status != "matched"` 时**不渲染**（ informational 块不改变原 Prompt）、每条经验 `match_level` 必须 exact/strong、verification 必须 verified 且 verifier hash 与 gate decision id 非空、applicability 必须 `historical_reference_only`——非法块抛 `ContextPromptError`，bridge 返回 `status=failed`，不使用不可信经验。对应测试：`test_partial_match_cannot_be_rendered_as_decision_context`、`test_missing_verification_source_fails_closed`、`test_unsupported_historical_schema_fails_closed`、`test_historical_block_cannot_claim_current_applicability`。

### 6.3 当前视觉保留

`compose_prompt` 把历史块**追加**在当前指令之后；当前 image path 独立经 `backend.generate_image_with_metadata(image_path, prompt)` 传入。无经验 Session 的 Prompt 与原行为完全一致（`test_prompt_without_historical_experience_is_unchanged`、集成 plain-session 对照）。历史经验没有替换实时视觉，也没有覆盖当前目标。

### 6.4 Fake Backend 证据边界（评审认定）

可以认定：Context 传递、Prompt 构造、最终 Planning Input 内容、图像与指令保留、规则存在、后续调用仍读取经验——以上均经真实代码路径验证。

不可认定（报告也未声称）：Taichu 已理解/利用历史经验、决策已改变、泊车表现已改善。报告 §6.4 表述准确，未越界。

---

## 7. Failure Degradation 核验（核心评审五）

逐项核对报告 §7 表格与代码/测试：

| 场景 | 代码依据 | 测试依据 | 结论 |
|---|---|---|---|
| Memory host 不可用 | `available` 检查 → `memory_unavailable` 返回值，不抛出 | 单元 + `test_orchestrator_retrieves_then_injects` | 成立 |
| SQLite 不存在 | `db_path.is_file()` 前置检查；`list` 对缺失库返回空索引且**不创建** | `test_retrieval_degrades_without_memory_or_database` | 成立 |
| 无历史经验 | `no_experience` | 同上 | 成立 |
| 只有 Candidate / Invalidated | 状态过滤 + `excluded` 诊断 | 单元 + 集成 | 成立 |
| Schema 不兼容 | `from_dict` 严格反序列化失败 → 排除 | `test_retrieval_excludes_an_unsupported_experience_schema` | 成立 |
| Object 损坏 | RestoreEntry/LoadObject 完整性校验失败 → 排除 | `test_retrieval_excludes_a_corrupted_memory_object` | 成立 |
| Metadata 不一致 | 客户端双重一致性校验 → 排除 | `test_retrieval_excludes_a_metadata_content_mismatch` | 成立 |
| 场景字段不足 | 只按已知字段比较；全障碍物未知 → partial 不注入 | 多项匹配测试 | 成立 |
| 无 exact/strong | `no_match`，不触碰 Session | `test_no_match_does_not_change_the_session_context`（revision 保持 0） | 成立 |
| Context 更新失败 | `injected=False` + error，无伪造 | `test_context_update_failure_is_not_reported_as_success` | 成立 |
| Session 已关闭 | 注入返回 error，不创建替代 Session | `test_closed_session_injection_is_not_reported_as_success` | 成立 |
| Prompt 经验块非法 | `ContextPromptError` fail closed | 4 项 prompt 测试 | 成立 |

异常处理范围适当：`inject` 对 host 传输层用宽 `except Exception` 但**转为显式失败结果**而非吞掉；`retrieve` 对每候选的 host 错误逐条记入 excluded；未见"注入失败却报成功"或"非法经验进入 Prompt"的路径。唯一注意点：fail-closed 意味着已注入块若后续被外部篡改，该次 planning 请求会整体失败——这是设计声明的行为（拒绝不可信数据），且注入路径本身已校验，属可接受。

---

## 8. Tests / Evidence 核验（全部复跑）

| 套件 | 报告 | 评审复跑 | 一致 |
|---|---|---|---|
| 4 个单元测试文件 | 40 passed | **40 passed** (0.26s) | ✅ |
| 4 个集成测试文件（真实 kernel_host + memory_host） | 66 passed | **66 passed** (7.45s) | ✅ |
| 全量 `tests/vln`（带 memory host） | 2 failed / 1558 passed / 6 skipped | **2 failed / 1558 passed / 6 skipped** (13.25s) | ✅ |
| Agent-Kernel ctest | 37/37 | **37/37** | ✅ |
| MemoryTest | 78 passed | **78 passed** | ✅ |
| MemorySQLiteTest（含 ListObjects 2 项新测试） | 14 passed | **14 passed** | ✅ |

新增测试数量核对：`test_experience_retrieval.py` 17、`test_historical_experience_prompt.py` 8、`test_experience_context.py` 5（合计 30 单元）、`test_cap09a02_memory_experience.py` 8——与报告一致。

集成测试真实性：fixture 经真实 `memory_host` retain 三条经验（verified/candidate/invalidated）到 tmp SQLite；检索走真实进程；kernel 测试经真实编译 `kernel_host`；最终 Prompt 测试经真实 `taichu_planner_bridge.py` 服务器代码（`module._Server`/`_Handler`/`process_request` 全部真实），fake 仅替代 `ZDTaichuServerBackend` 记录 `(image_path, prompt)`。

两项回归失败核验：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两点均断言 `images/*.png` 数量为 4，实际目录 12 个文件、`git ls-files images` 为 0（未跟踪）；CAP-09A-01 结果报告（§472-486）已记录同样两项失败在先，构成基线证据。本任务未修改这两个测试文件或任何图片。失败原因与 CAP-09A-02 改动无交集（Context/Prompt/Memory 链路），无被掩盖的其他失败。按任务要求不要求修改。

C++ `LD_PRELOAD` workaround：评审复跑同样需要预载系统 libstdc++（本机 conda GTest 的 GLIBCXX loader 问题），属运行环境问题，不作为功能缺陷。

---

## 9. 验收标准逐项结果

| # | 验收项 | 结果 | 依据 |
|---|---|---|---|
| 1 | 从现有 SQLite Memory 检索 CAP-08C-02 verified 经验 | **PASS** | 评审在真实证据库副本独立复现；集成测试 |
| 2 | 枚举只给 metadata，内容经 MemoryService 恢复读取 | **PASS** | `kSelectObjectInfoSql` 只取 id+metadata；HandleRetrieve 走 RestoreEntry+Retrieve |
| 3 | 新进程、新 Memory 实例读取真实成立 | **PASS** | PID 机制（subprocess + getpid）核实；复现 index 2495085 / retrieval 2495086 |
| 4 | Candidate/Invalidated/损坏/Schema/Metadata 不一致被排除 | **PASS** | 过滤代码 + 5 类排除测试复跑通过 |
| 5 | 场景匹配等级定义与实现一致 | **PASS** | §4.1 逐级核对（exact 实现更严格，方向安全） |
| 6 | Unknown 不产生虚假匹配 | **PASS** | `_compare_field` None→unknown 不得分；全障碍物未知→partial；测试覆盖 |
| 7 | 排序确定、可解释 | **PASS** | (level, -score, id)；confidence/时间不参与 |
| 8 | 默认最多注入 3 条 | **PASS** | `MAX_INJECTED_EXPERIENCES=3` + 块级 4000 字符上限 + 测试 |
| 9 | 使用现有 Agent-Kernel Session Context API | **PASS** | 仅 session.get/create/context.update；无第二生命周期 |
| 10 | Context revision guard 正确 | **PASS** | expected revision + accepted/observation/updated/revision-advance 五重校验（P3-4 备注） |
| 11 | 不覆盖已有 parking 任务状态 | **PASS** | 逐字段保留校验 + 集成测试断言 current_stage/completed_stages/target 不变 |
| 12 | 后续 stage_transition / planner.plan 保留经验块 | **PARTIAL** | planner.plan 两次保留已测并复现；stage_transition-在注入后的保留已实现（kernel diff）但无直接测试（P3-3） |
| 13 | Planner 真正读取当前 Session Context | **PASS** | ReadPersistentContext + revision guard + goal 携带 context/domain；复现 |
| 14 | 最终 Planning Input 包含经验摘要 | **PASS** | 独立复现：id/来源/策略/结果/verifier/gate 全部在 prompt 中 |
| 15 | 当前图像和当前指令仍然存在 | **PASS** | 复现 `image_is_current=True` 且当前指令在 prompt 前缀 |
| 16 | Prompt 包含历史参考和实时视觉优先规则 | **PASS** | 7 条规则逐条断言（单元测试 + 评审复现） |
| 17 | 历史经验不获得车辆运动授权 | **PASS** | 规则 6 明示；授权/仲裁/执行代码零改动（git 核验） |
| 18 | 检索和注入失败不阻断原流程 | **PASS** | 降级状态返回值；no_match 不触碰 Session；测试覆盖 |
| 19 | 新增单元和集成测试有实际覆盖 | **PASS** | 30+8 项逐行审阅，断言实质（非空跑）；全部复跑通过 |
| 20 | 没有引入第二任务生命周期或独立 Memory Runtime | **PASS** | 代码审阅 + 报告 §9 边界与实际一致 |
| 21 | 没有修改模型配置或车辆执行授权边界 | **PASS** | git status/diff 核验；configs 无改动 |

---

## 10. 问题分级

### P0

无。

### P1

无。

### P2

无。

### P3（非阻塞备注）

1. **score 与 level 的表达歧义**：加权分在 strong 等级即可封顶 100.0（真实经验 104→100），单独引用 `match_score=100.0` 易被误读为"完全匹配"。等级是权威语义且 Prompt 渲染 `match_level=strong` 与 unknown 字段，功能无影响；建议后续文档/调用方以 level 为准。
2. **exact 判定比语义表的宽松解读更严格**：任一 critical 字段未知（不只是冲突）即降为 strong。方向保守安全，与报告自述一致，仅提示与评审任务书表格措辞的细微差异。
3. **测试覆盖缺口**：注入之后的 `stage_transition` 更新保留经验块（kernel_host.cpp 已实现）以及 carla `_write_context_state` 容忍分支，均无直接测试；当前证据是 planner.plan 等价路径 + 代码审阅。建议在 CAP-09A-03 前补一条集成断言。
4. **revision guard 的退化路径**：若 `session.get` 响应缺失 `context_revision`（before=None），`expected_context_revision` 为 None、guard 缺席；现有 kernel_host 总是返回 revision，属防御性备注。
5. **`memory_host list` 为 O(N) 全量 metadata 扫描**：小规模经验集可接受，报告已声明；后续如需可加受控索引。
6. **C++ 测试需 `LD_PRELOAD` 系统 libstdc++**：本机 conda GTest loader 环境问题，非代码缺陷。
7. **范围边界（如实记录，不影响验收）**：真实 CARLA Session 尚未自动调用 `retrieve_and_inject_experience()`（grep 核验无生产调用方）；本阶段未证明真实 CARLA 已使用历史经验，也未证明 Memory 改善真实泊车表现——报告 §11 的边界声明与实际一致，未越界声称。

---

## 11. 最终裁决

### **ACCEPTED_WITH_NOTES**

CAP-09A-02 声明的四项核心能力——持久 Memory 检索、场景匹配、既有 Session Context 注入、最终 Taichu Planning Input 包含受约束的历史参考——**全部经独立代码审阅、测试复跑与端到端复现成立**：

- 检索链路真实：Provider 只枚举 metadata，内容经 MemoryService `RestoreEntry + Retrieve`，跨进程成立（PID 机制核实并复现）；
- 过滤真实：Candidate / Invalidated / 损坏 / Schema 不兼容 / Metadata 不一致五类均被排除（测试复跑通过）；
- 匹配语义正确：Unknown 不产生正向证据，全障碍物未知降为 partial，排序确定，真实经验为 strong 且 parking_type 保持 unknown；
- 注入安全：单一任务 Session、revision guard、逐字段保留校验、失败显式降级；
- 端点成立：planner.plan 读取持久 Context，最终 Prompt 含经验摘要与全部约束规则，当前图像与当前指令保留，第二次规划后经验仍在。

所有备注（§10 P3）均为表达问题、防御性细节、辅助路径测试缺口或已声明的范围限制，不阻断本阶段验收，也不构成立即修复义务。

**本裁决不扩展解释为**：Taichu 已利用历史经验、真实 CARLA 泊车已因 Memory 获益、或 CAP-09A-03 的任何前置结论。实时入口自动调用与真实 A/B 属于下一阶段范围。
