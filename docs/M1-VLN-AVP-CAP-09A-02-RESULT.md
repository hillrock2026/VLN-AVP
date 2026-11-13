# M1-VLN-AVP-CAP-09A-02-RESULT
# Cross-Session Parking Experience Retrieval & Context Injection

- 执行日期：2026-10-31
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PASS**
- 本阶段未启动 CARLA、未调用真实 Taichu 推理、未修改模型配置；Planner 输入验证使用真实的 `scripts/taichu_planner_bridge.py` 代码路径和确定性 fake backend。
- 未 commit、未 push；未修改 sibling clone `/home/gaosong/workspace/Agentic_Program/Agent-Kernel`。

---

## 1. 最终结果

完成了从持久化经验到最终 Taichu Planning Input 的完整链路：

```text
CAP-08C-02 verified experience
  -> Agent-Kernel SQLite Memory (CAP-09A-01)
  -> Provider metadata enumeration (metadata only)
  -> MemoryService RestoreEntry + Retrieve (new process)
  -> ParkingSceneQuery + explainable matching
  -> verified / valid filter
  -> existing session.create / session.get / session.context.update
  -> Context revision increment
  -> planner.plan reads the same Context
  -> scripts/taichu_planner_bridge.py select_context + compose_prompt
  -> final Planning Input contains the experience summary
```

关键结论：

1. 从已有 CAP-09A-01 SQLite 数据库中检索到了真实 CAP-08C-02 经验。
2. 枚举只返回 Provider 元数据；每条候选经验都通过正常 MemoryService `RestoreEntry` + `Retrieve` 恢复读取。
3. 新进程的 index 与 retrieve PID 不同，证明不是进程内缓存。
4. Candidate、Invalidated、损坏 Object、Schema 不兼容、Metadata/Content 不一致均被排除。
5. 场景匹配有明确的 exact / strong / partial / incompatible 语义；Unknown 不产生虚假匹配。
6. 经验通过既有 `session.context.update` 注入 `domain.parking.historical_experience`，Context revision 正确推进，已有 parking 字段保留。
7. Planner/prompt bridge 实际读取 Context；最终发送给模型的 Planning Input 含经验 ID、来源 Session、Verifier hash、Gate decision id、历史参考限制和实时视觉指令。
8. 检索/注入失败只返回明确降级结果，不阻断 Session、视觉决策、AgentIntent、Arbiter、Kernel Authorization 或 CompletionGate。

---

## 2. Git 与工作区

### 2.1 基线

| 项目 | 值 |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 无 |
| 既有未提交修改 | CAP-09A-01 的 Memory/Provider/SQLite 修改仍在工作区，已完整保留 |
| 数据库 | 仓库内无运行数据库 |
| 构建产物 | 全部在仓库外：`/home/gaosong/workspace/Agentic_Program/m1-*` |

### 2.2 CAP-09A-02 修改的已跟踪文件

| 文件 | 改动 |
|---|---|
| `runtime_host/kernel_host.cpp` | `session.context.update` 接受 `historical_experience` 与 `experience_retrieval`；普通 stage 更新保留已有经验块；`planner.plan` 继承 Context 中的经验块 |
| `scripts/carla_cap08c01_session_parking.py` | `_context_payload` 携带 state 中的历史经验；`_write_context_state` 的相等性检查容忍 Kernel 保留的经验块（非 CARLA 执行逻辑） |
| `src/vln/vlm/context_prompt.py` | 解析、校验、限额并渲染 `domain.parking.historical_experience`；支持 `experience_retrieval` history 条目 |
| `Agent-Kernel/include/agent_kernel/memory/memory_provider_sqlite.hpp` | 增加 `SQLiteMemoryObjectInfo` 与 `ListObjects` 元数据枚举 |
| `Agent-Kernel/src/memory/memory_provider_sqlite.cpp` | 实现 `ListObjects`，跳过损坏 metadata 并计数 |
| `Agent-Kernel/tests/memory/memory_provider_sqlite_test.cpp` | 增加枚举及损坏 metadata 测试 |

### 2.3 CAP-09A-02 新增文件

| 文件 | 作用 |
|---|---|
| `src/vln/memory/experience_retrieval.py` | `ParkingSceneQuery`、匹配分级、过滤、排序、`ExperienceRetrieval` |
| `src/vln/memory/experience_context.py` | Context block 构建、`session.context.update` 注入、revision 校验、失败降级 |
| `src/vln/memory/__init__.py` | 导出更新 |
| `src/vln/memory/agent_kernel_memory.py` | 元数据枚举客户端、Metadata/Experience 一致性校验、PID 诊断 |
| `src/vln/memory/parking_experience.py` | 公开 `scene_context_from_result()`，供当前场景查询复用 |
| `memory_host/memory_host.cpp` | 新增 `list` 命令（只返回 object_id + metadata，不返回 content） |
| `tests/vln/test_experience_retrieval.py` | 匹配、过滤、排序、三条注入上限测试 |
| `tests/vln/test_historical_experience_prompt.py` | Prompt 渲染、规则、非法块拒绝测试 |
| `tests/vln/test_experience_context.py` | Context block、失败注入、无匹配不触碰 Session 测试 |
| `tests/integration/test_cap09a02_memory_experience.py` | 真实 `kernel_host` + 真实 `memory_host` + fake planner bridge 的端到端测试 |

---

## 3. 实际检索路径

### 3.1 Provider 枚举，而不是直接用 SQLite 结果

`memory_host list`：

- 打开 SQLite Provider；
- 调用新增的 `SQLiteMemoryProvider::ListObjects()`；
- 只返回 `object_id` 与 `MemoryMetadata`，**不返回 content**；
- metadata 损坏的行跳过并计数。

Python `AgentKernelMemoryClient.list_stored_experiences()` 只把它当作候选索引：

- 检查 `classification == "vln.parking.experience"`；
- 检查 metadata label 是 `pexp-*`；
- 用确定性 ID 规则验证 `object_id` 与 experience label 一致；
- 其他对象记录到 `ignored` 诊断。

### 3.2 每条候选经验都走 MemoryService

对每个候选：

```text
AgentKernelMemoryClient.retrieve_experience()
  -> memory_host retrieve
  -> Memory::InitializeLifecycle / CompleteInitialization / MarkReady / MarkAvailable
  -> MemoryService::RestoreEntry(entry_id, domain_id, object_id)
  -> MemoryService::Retrieve(entry_id)
  -> GetEntryMetadata(entry_id)
```

`RestoreEntry` 从 Provider 加载 Object，不写回；`Retrieve` 再通过 Provider 读取。每次 retrieve 是新 `memory_host` 进程、新 Memory 实例。

真实证据：

```text
retrieval.index_pid: 2385020
retrieval.retrieval_pids: [2385021]
```

索引和内容读取不是同一进程；`memory_host` 不存在跨请求缓存。

### 3.3 过滤

决策候选必须同时满足：

- `experience_status == "verified"`
- `verification.verification_status == "verified"`
- `validity_status == "valid"`
- content 可严格反序列化为当前 `ParkingExperience` schema
- Provider integrity 校验通过
- stored Metadata 与 Experience 内容派生 Metadata 一致
- `expected_experience_id` 与内容中的经验 ID 一致
- Entry metadata 与 Object metadata 一致

其余记录进入 `diagnostics.excluded`，原因明确，不进入匹配/Context。

已在测试中覆盖：

- Candidate（`experience_status=candidate`）
- Invalidated（`experience_status=invalidated`）
- Provider content 损坏（integrity 失败）
- Metadata/Content 不一致
- Schema 999 不兼容

---

## 4. 场景匹配策略

### 4.1 当前场景查询

`ParkingSceneQuery` 复用经验构建器的真实场景事实，不复制第二套场景 schema：

- `from_parking_result(result)`：从同一份 CAP-08C-02 风格结果提取；
- `from_scene_context(scene)`：从经验场景转换；
- 字段：`map_name`、`target_type`、`parking_type`、`obstacle_condition`、`environment_features`。

`None` 严格表示未知，不是通配符，也不是“无障碍/无车位类型”。

### 4.2 匹配等级

| 等级 | 语义 |
|---|---|
| `exact` | map + target 已知且一致；所有 available critical 字段一致；无环境冲突；至少一个额外字段匹配 |
| `strong` | map + target 已知且一致；无 critical 冲突；部分字段未知或存在非关键环境差异 |
| `partial` | 仅 map 或 target 匹配，或全部障碍物条件未知；默认不注入决策 Context |
| `incompatible` | map/target/parking_type/可靠障碍物条件存在已知冲突 |

障碍物比较只使用双方都明确提供的可靠量：

- `parked_obstacle_present`（由 actor/role 是否为真实值推导）
- `static_obstacle_present`（由真实点云数量是否为 0 推导）
- `recovery_used`
- `collision_event_count`（按零/非零分类）
- `collision_evidence_gap`

如果所有障碍物字段都未知，匹配降为 `partial`，不把“未知障碍物条件”解释为无障碍。

环境字段 `bay_id` / `slot_node_id` / `approach_node_id` 参与解释和 exact 判定，但不同值属于非关键差异，不单独造成 incompatible；Prompt 明确要求重新评估当前几何，不把历史 bay 标签当作当前事实。

### 4.3 排序与上限

排序键：

```text
(match_level rank, -match_score, experience_id)
```

- 不使用经验 confidence；
- 不使用“最新时间”；
- 同等级同分按 experience ID 稳定排序；
- `limit` 默认 3，注入最多 3 条；
- 每条 strategy/execution 摘要上限 320 字符；Prompt 历史块上限 1800 字符。

### 4.4 真实匹配结果

CAP-08C-02 经验对当前 CAP-08C-02 场景：

```text
experience_id = pexp-dff27c6dec48017415005e0b
match_level = strong
match_score = 100.0
matched_fields = map_name, target_type, parked_obstacle_present,
  static_obstacle_present, recovery_used, collision_event_count,
  collision_evidence_gap, bay_id, slot_node_id, approach_node_id
unknown_fields = parking_type
conflicting_fields = []
```

`parking_type` 的真实数据不可用，按“不凭空补全”原则保持 unknown；因此是 strong 而不是 exact。exact 路径由测试中的已知 parking_type 场景覆盖。

---

## 5. Context 注入实际路径

### 5.1 使用现有 Session / Context API

`inject_historical_experience()`：

1. `session.get` 读取当前 Context 与 revision；
2. 若 Session 不存在，使用现有 `session.create` 创建**同一个任务 Session**（不创建 Mission/第二 Session）；
3. 取当前 `domain.parking` 快照；
4. 通过现有 `session.context.update` 发送：

```json
{
  "parking": "<当前 parking 字段原样>",
  "historical_experience": "<限额后的历史经验块>",
  "kind": "experience_retrieval",
  "status": "historical_experience_injected"
}
```

5. 使用 `expected_context_revision` 做 revision guard；
6. 校验 response accepted、observation success、`context_updated=true`；
7. 校验 revision 增加；
8. 读取返回 Context，逐字段校验经验块存在，并校验原有 parking 字段未改变。

### 5.2 Context 结构

```json
{
  "domain": {
    "parking": {
      "current_stage": "GOAL_UNDERSTANDING",
      "completed_stages": ["..."],
      "target": {"bay_id": "bay03", "slot_node_id": "park_slot"},
      "historical_experience": {
        "schema_version": 1,
        "source": "agent_kernel_memory",
        "retrieval_status": "matched",
        "retrieved_at": "...",
        "scene_query": {
          "map_name": "Carla/Maps/UndergroundCarPark",
          "target_type": "parking_bay",
          "parking_type": null
        },
        "experiences": [
          {
            "experience_id": "pexp-dff27c6dec48017415005e0b",
            "source_session_id": "cap08c-02-s1",
            "match_level": "strong",
            "matched_fields": ["map_name", "target_type"],
            "strategy_summary": "Session stage chain: ...",
            "execution_result": "task=PARKING_COMPLETED; ...",
            "verification": {
              "status": "verified",
              "verifier_hash": "dad0d9cc...",
              "gate_decision_id": "914b446a..."
            },
            "applicability": "historical_reference_only"
          }
        ],
        "limits": {"max_experiences": 3, "max_summary_chars": 320},
        "applicability": "historical_reference_only"
      }
    }
  }
}
```

### 5.3 Kernel 侧兼容性

- `session.context.update` 新增可选 `historical_experience` 和 `kind=experience_retrieval`；普通 `stage_transition` 行为保持。
- Parking 更新仍然替换当前快照，但如果更新没有显式提供 `historical_experience`，Kernel 保留已有块；因此后续 stage transition 不会擦除经验。
- `planner.plan` 在写回 Context 时，把 Context 中已有的历史块保留到新的 domain；请求自带的 domain 不能静默删除它。
- `scripts/carla_cap08c01_session_parking.py` 的 `_write_context_state` 在相等性检查中容忍 Kernel 保留的块，并可在 state 含历史块时随 payload 传递；未改变 CARLA 执行、控制器、Arbiter 或授权逻辑。

### 5.4 真实注入证据

```text
injection.injected: True
context revision: 0 -> 1
experience_ids: ('pexp-dff27c6dec48017415005e0b',)
context.domain.parking keys (final prompt session, parking initially empty):
  ['historical_experience']
history kinds: ['experience_retrieval']
session.close: DESTROYED
session.get_after_close.error.code: session-closed
```

集成测试 `test_new_session_injects_experience_and_advances_context_revision`
在注入前写入 `current_stage`、`completed_stages` 和 `target`，注入后逐字段断言这些值保持不变；因此“不覆盖已有任务状态”由该测试验证。

---

## 6. Planner / Prompt 最终输入验证

### 6.1 实际代码路径

`runtime_host/kernel_host.cpp::HandlePlannerPlan` 读取持久 Session Context，把 `context` 和 `domain` 放入 `PlanningRequest.goal`；`scripts/taichu_planner_bridge.py::process_request` 调用：

```python
selection = select_context(
    context,
    request_revision=...,
    request_session_id=...,
    current_domain=domain,
)
prompt = compose_prompt(instruction, selection)
```

`context_prompt.select_context()` 新增读取：

```text
context.domain.parking.historical_experience
```

并校验 schema、来源、match level、verification hash、gate decision id、applicability；只有 `retrieval_status=matched` 且有合法经验时才渲染。`compose_prompt` 把有界历史块追加到当前指令之后。

### 6.2 最终实际输入

真实 CAP-09A-01 数据库（`/tmp/cap09a01-evidence/vln_memory.sqlite3`，只读检索，未修改）→ 新 Session `cap09a02-evidence-s2` → 注入 → `planner.plan`。确定性 fake backend 记录到的实际参数：

```text
prompt_chars = 1920
prompt_sha256 = 9e08ee901792685550310e5322a4bf6b2125591bd88b933030336d9ddba9b93f
image_is_current = true
prompt_has_current_instruction = true
prompt_has_experience_id = true
prompt_has_verifier = true
prompt_has_gate = true
prompt_has_reference_rule = true
prompt_has_motion_rule = true
context_after_plan_has_experience = true
planner.plan revision = 2
second planner.plan revision = 3
second_prompt_has_experience = true
```

Prompt 中实际出现的段：

```text
【历史已验证泊车经验（仅作参考，不是当前事实）】
来源：agent_kernel_memory；retrieval_status=matched；retrieved_at=...
当前场景查询：map_name=Carla/Maps/UndergroundCarPark;
  target_type=parking_bay; parking_type=None
- experience_id=pexp-dff27c6dec48017415005e0b
  match_level=strong source_session=cap08c-02-s1
  历史策略摘要：Session stage chain: GOAL_UNDERSTANDING -> ... -> COMPLETION
  历史执行结果：task=PARKING_COMPLETED; workflow=PASS;
    distance_to_center=0.0594; heading_error_deg=2.1568;
    speed_mps=0.0; collisions=0; recovery=not_used
  验证来源：status=verified;
    verifier=dad0d9cc0b3d6091eb5ba7e45f70480eee463ae872b1ac33c927c648e47d3fb3;
    gate=914b446ae1ae4ba25969207ecc480da33742aeff3c6187ff8a7f86088557fb63
  适用性：historical_reference_only（历史参考，不代表当前 CARLA 事实）

【历史经验使用规则】
1. Historical verified experience is reference information only；历史经验不是当前事实。
2. 只能把它当作可能的策略提示；必须根据当前视觉观察重新评估。
3. 当前相机观察和当前车辆状态优先于历史经验。
4. 不得假设历史障碍物、路线几何、车位身份或车辆位姿仍然存在。
5. 历史经验与当前观察冲突时，忽略历史经验。
6. 历史经验从不授权车辆运动；所有运动仍需现有规划、仲裁、
   Kernel Authorization 和执行链路。
7. 不得把历史经验当作跨场景普适策略，也不得据此跳过目标身份、
   可见性、障碍物和安全验证。
```

同时，`backend.calls[0]["image_path"]` 是当前图像路径，`instruction` 前缀仍包含当前任务指令 `CURRENT VISUAL TASK: park in the empty bay`。因此不是用历史经验替换实时观察，而是在实时输入上增加历史参考块。

### 6.3 无经验时保持原行为

另一 Session 不注入经验，同一 fake bridge 捕获的 Prompt 不含 `【历史已验证泊车经验`，也不含经验 ID；当前指令正常。已有 `tests/vln/test_context_prompt.py` 回归全部通过。

### 6.4 模型边界

本阶段没有调用真实 Taichu。Fake backend 只接收并记录真实的 prompt；`scripts/taichu_planner_bridge.py` 的 token、输入校验、`select_context`、`compose_prompt`、`process_request` 代码路径均是真实的。未修改模型 endpoint、权重、temperature 或 enable_thinking。

---

## 7. 失败安全降级

| 情况 | 实际行为 | 结果 |
|---|---|---|
| Memory host 不存在 | `retrieval_status=memory_unavailable`，不注入 | Session/原流程继续 |
| SQLite 数据库不存在 | `retrieval_status=no_experience`，不创建数据库，不注入 | Session/原流程继续 |
| 数据库存在但无经验 | `no_experience` | 不注入 |
| Host 启动/读取失败 | `memory_unavailable`，诊断含原因 | 不注入 |
| 只有 Candidate / Invalidated | 记录在 `diagnostics.excluded`，不进入匹配 | 不注入 |
| Schema 不兼容 | 反序列化失败，记录排除原因 | 不注入 |
| Object/Provider 损坏 | `retrieve_experience` 失败，记录排除原因 | 不注入 |
| Metadata 与 Content 不一致 | 客户端一致性检查失败，记录排除原因 | 不注入 |
| 当前场景只有部分字段 | 只按已知字段匹配，未知不计分 | partial，不注入 |
| 没有 exact/strong | `retrieval_status=no_match` | 不写 Context |
| Context 更新失败 | `ExperienceInjectionResult.injected=False`，带 error | 不伪造成功 |
| Prompt 中经验块非法 | `ContextPromptError`，fail closed | 不使用不可信经验 |
| Session 已关闭 | 注入返回 error，不创建替代 Session | 不伪造成功 |

检索/注入从不改变任务目标、车辆状态、CompletionGate 或执行授权；没有匹配时甚至不会创建新 Session。

---

## 8. 测试结果

### 8.1 新增单元测试

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
python3 -m pytest \
  tests/vln/test_experience_retrieval.py \
  tests/vln/test_historical_experience_prompt.py \
  tests/vln/test_experience_context.py \
  tests/vln/test_context_prompt.py -q
```

结果：

```text
40 passed
```

CAP-09A-02 新增部分：

| 文件 | 数量 |
|---|---|
| `test_experience_retrieval.py` | 17 |
| `test_historical_experience_prompt.py` | 8 |
| `test_experience_context.py` | 5 |
| 合计 | 30 |

覆盖：exact/strong/partial/incompatible、map/target/parking/obstacle 冲突、Unknown 语义、排序、3 条注入上限、Candidate/Invalidated/损坏/Schema/Metadata 不一致排除、无匹配不触碰 Session、Context revision 失败、Prompt 规则与非法块拒绝。

### 8.2 集成测试

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a02-kernel-host-build/kernel_host \
VLN_MEMORY_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host \
python3 -m pytest \
  tests/integration/test_cap09a02_memory_experience.py \
  tests/integration/test_kernel_host.py \
  tests/integration/test_kernel_host_planner.py \
  tests/integration/test_carla_kernel_persistent_session.py -q
```

结果：

```text
66 passed
```

其中 CAP-09A-02 新文件 `test_cap09a02_memory_experience.py` 为 **8 passed**，覆盖：

- 真实 SQLite/MemoryService 检索与 Candidate/Invalidated 过滤；
- 损坏 Object 排除；
- Metadata/Content 不一致排除；
- Schema 999 排除；
- 新 Session 注入 + revision 0→1 + 原字段保留；
- no_match 不改 Context、不创建第二个 Session；
- closed Session 注入失败；
- 真实 `kernel_host` + 真实 prompt bridge 代码的最终 Prompt 含经验摘要、verifier、gate、规则、当前图像和当前指令，并在第二次 planning 后保留。

### 8.3 回归

全量 `tests/vln`（带 memory host）：

```text
2 failed, 1558 passed, 6 skipped in 13.71s
```

两项失败仍是 CAP-09A-01 已记录的历史问题，与本阶段无关，未修改：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两者断言 `images/*.png` 数量为 4，实际 12；`images/` 未被 Git 跟踪，基线同样失败。

Agent-Kernel：

```text
37/37 ctest passed
MemoryTest: 78 passed
MemorySQLiteTest: 14 passed
MemoryBoundaryCheck: passed
```

C++ 测试仍使用系统 `libstdc++` 预加载规避本机 conda GTest 的 `GLIBCXX_3.4.30` loader 问题；这是环境问题，不是代码失败。

---

## 9. 架构边界

| 项目 | 结论 |
|---|---|
| 是否新增 Session？ | 否。使用既有 `session.create` / `session.get` / `session.context.update`；一个任务仍只有一个 Agent-Kernel Session。 |
| 是否新增 Mission/第二任务状态机？ | 否。 |
| 是否新增独立 Memory Runtime？ | 否。`memory_host` 是单请求进程适配器；检索/读取仍由 Agent-Kernel Memory + SQLite Provider 完成。 |
| 是否修改 `IMemoryProvider`？ | 否。新增的是 Provider 专属只读 `ListObjects`，不属于通用 Provider 接口。 |
| 是否把 SQLite 查询当成 MemoryService 结果？ | 否。`list` 只返回 object_id/metadata；content 必须经 `RestoreEntry` + `Retrieve`。 |
| 是否改变 AgentIntent / Arbiter / Authorization / CompletionGate？ | 否。未修改执行授权、路线仲裁、安全门或完成门。 |
| 是否修改 CARLA 执行链路？ | 否。`scripts/carla_cap08c01_session_parking.py` 只增加 Context payload/相等性兼容；未改控制器、车辆执行或清理逻辑。 |
| 是否修改模型配置？ | 否。无 endpoint、权重、temperature、enable_thinking 改动。 |
| Prompt 是否向后兼容？ | 是。没有 `historical_experience` 或 `retrieval_status != matched` 时，原 Prompt 行为不变。 |
| 经验是否拥有运动授权？ | 否。经验只进入 Context/Prompt；车辆运动仍必须走既有 planning、arbitration、Kernel authorization 和执行路径。 |

---

## 10. 验收标准逐项

| # | 标准 | 结果 | 证据 |
|---|---|---|---|
| 1 | 从 SQLite Memory 检索 CAP-08C-02 经验 | PASS | 真实 DB 检索 + 集成测试 |
| 2 | 走真实 MemoryService 路径 | PASS | `list` metadata → `RestoreEntry` → `Retrieve` |
| 3 | 新进程/新 Memory 实例恢复读取 | PASS | index PID 2385020 / retrieval PID 2385021 |
| 4 | Candidate/Invalidated/损坏记录不进入 Context | PASS | 过滤与排除测试 |
| 5 | 场景匹配可解释、可重复 | PASS | levels/score/fields/reason + 稳定排序 |
| 6 | Unknown 不产生虚假匹配 | PASS | unknown 测试；全部障碍物未知 → partial |
| 7 | 多条经验排序 | PASS | 4 条经验排序与 3 条上限测试 |
| 8 | 默认最多注入 3 条 | PASS | `MAX_INJECTED_EXPERIENCES=3` + 测试 |
| 9 | 使用现有 Session Context API | PASS | `session.context.update` / `session.get` |
| 10 | Context revision 正确推进 | PASS | 0→1；planner 1→2；second 2→3 |
| 11 | 不覆盖已有任务状态 | PASS | parking current_stage/completed_stages/target 保留 |
| 12 | Planner/Prompt Builder 真正读取经验 | PASS | 真实 `taichu_planner_bridge.py` 代码路径 + final prompt |
| 13 | Planning Input 同时保留视觉与历史 | PASS | 当前 image path + 当前指令 + 历史块 |
| 14 | 历史经验不具备运动授权 | PASS | 仅 Context/Prompt；授权链路未改；Prompt 明示 |
| 15 | 检索失败不阻断原泊车流程 | PASS | 降级结果、无匹配不写 Context、不改 Session 任务状态 |
| 16 | AgentIntent/Arbiter/Authorization/Gate 不被绕过 | PASS | 无相关代码改动；58 项 kernel host 回归通过 |
| 17 | 新增测试通过 | PASS | 30 unit + 8 integration |
| 18 | 相关回归通过 | PASS | 1558 passed, 6 skipped；2 项历史 images 失败另列 |
| 19 | 无第二 Session/Mission/Memory Runtime | PASS | 复用既有 Session；memory_host 仅为适配器 |
| 20 | 未修改 CARLA 执行链路或模型配置 | PASS | 仅 Context/Prompt/Memory 适配 |

---

## 11. 未完成项与限制

1. **CAP-09A-03 未实现**：没有两个独立 Session 的真实 CARLA A/B 对照；本阶段只证明“检索 → Context → Planner 输入”链路。
2. **未接真实模型推理**：最终 Prompt 由真实 planner bridge 代码路径构造，但 backend 是确定性 fake；没有声称模型决策变化。
3. **实时 CARLA 驱动未自动调用准备函数**：`retrieve_and_inject_experience()` 已提供并验证；下一步需在真实 Session 开始时从当前绑定/地图构造 `ParkingSceneQuery` 并调用它。本阶段不启动 CARLA，故未执行该入口。
4. **匹配是结构化匹配**：没有 embedding、向量数据库或语义搜索；`parking_type` 缺失时真实经验为 `strong` 而非 `exact`，且不推断平行/垂直。
5. **环境字段差异非关键**：bay/slot/approach 不同不会单独判为 incompatible；Prompt 明确要求重新评估当前几何。若后续需要更严格的车位几何适配，可在 09A-03 数据上调整。
6. **Provider 枚举是 O(N)**：`memory_host list` 读取所有对象 metadata；小规模经验集可接受，后续如需要可增加受控索引，但本阶段不引入。
7. **本机构建需要外部 prefix**：SQLite/GTest/nlohmann 来自本机 conda 路径；C++ 测试需 `LD_PRELOAD` 系统 libstdc++ 规避 loader 问题。
8. **历史 images 断言仍失败**：与本任务无关，按任务要求未修改。

---

## 12. 是否满足进入 CAP-09A-03 的条件

**满足。**

已经具备：

- 持久化经验检索；
- 新进程/新 Memory 实例恢复；
- Candidate/Invalidated/损坏记录隔离；
- 可解释场景匹配与稳定排序；
- 既有 Session Context 注入；
- revision guard 与失败降级；
- Planner/Prompt 真正读取，并保留当前视觉输入；
- 无运动授权副作用、无第二生命周期、无授权链路改动。

进入 CAP-09A-03 时建议：

1. 在真实 CARLA Session 开始时调用 `retrieve_and_inject_experience()`，用当前地图、目标类型和真实障碍物条件构造 `ParkingSceneQuery`。
2. 运行两个独立 Session：Baseline（不注入）与 Memory-assisted（注入），使用相同起点/目标/模型参数。
3. 对比真实 Taichu 决策、Kernel 执行、最终泊车结果和效率；继续把 Candidate/Invalidated 排除在决策 Context 之外。
4. 不把一次真实运行的成功扩展为跨场景普适结论；经验只作为历史参考。
