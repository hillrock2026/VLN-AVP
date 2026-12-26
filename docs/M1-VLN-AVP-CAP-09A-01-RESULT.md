# M1-VLN-AVP-CAP-09A-01-RESULT
# Agent-Kernel Persistent Memory & Verified Parking Experience

- 执行日期：2026-10-31
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PASS**（`tests/vln` 中两项历史 `images` 数量断言仍失败，与本任务无关，单独列明）
- 未 commit、未 push；未修改 sibling clone `/home/gaosong/workspace/Agentic_Program/Agent-Kernel`；未修改 Taichu 服务、CARLA 或模型参数。

---

## 1. 最终结果

**PASS。**

本阶段完成的能力是：

1. Agent-Kernel Memory 新增 SQLite 持久化 Provider（`SQLiteMemoryProvider`），仅实现既有 `IMemoryProvider` 的 `StoreObject / LoadObject / RemoveObject`。
2. 补足 Memory 自身的恢复缺口：新增 `MemoryService::RestoreEntry()`，在新的 Memory 生命周期中从持久化 Provider 重新注册 Entry/Object，不重复写入。
3. VLN-AVP 新增泊车领域经验 `ParkingExperience`，从真实的 CAP-08C-02 `result.json` 构建，区分 `candidate` / `verified` / `invalidated`。
4. 只有 FinalParkingVerifier、ParkingCompletionGate、真实 CARLA 最终状态、Session 销毁证据同时成立时才允许 `verified`；模型文本不参与验证。
5. 经验通过真实 Agent-Kernel `MemoryService::Retain()` 写入 SQLite，并在独立进程销毁后由新的 Memory 实例读取。
6. 新增 Provider、Experience、跨进程集成测试；相关回归通过。

本任务没有实现 CAP-09A-02 的跨 Session 检索、相似度、Top-K 或新 Session Context Hydration。

---

## 2. Git 信息

### 2.1 基线

| 项目 | 值 |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 无 |
| unstaged（已跟踪文件） | 无 |
| untracked | 任务开始时 423 项，主要是既有 `docs/` 报告、`scripts/`、`images/` 等；全部保留 |
| 数据库文件 | 仓库内无运行数据库；默认路径为 `data/memory/`（已被 `.gitignore` 的 `data/` 覆盖） |

### 2.2 修改的已跟踪文件

| 文件 | 改动 |
|---|---|
| `Agent-Kernel/include/agent_kernel/memory/memory_services.hpp` | 新增 `RestoreEntry` 声明 |
| `Agent-Kernel/src/memory/memory_services.cpp` | 实现 `RestoreEntry` |
| `Agent-Kernel/src/memory/CMakeLists.txt` | 新增可选 `agent_kernel_memory_sqlite` target |
| `Agent-Kernel/tests/memory/CMakeLists.txt` | 新增 SQLite 测试 target；Memory 测试加入 recovery 用例 |
| `pyproject.toml` | packages 增加 `vln.memory` |

### 2.3 新增文件

| 文件 | 作用 |
|---|---|
| `Agent-Kernel/include/agent_kernel/memory/memory_provider_sqlite.hpp` | SQLite Provider 公开声明（头文件不引入 SQLite 头） |
| `Agent-Kernel/src/memory/memory_provider_sqlite.cpp` | SQLite Provider 实现、Metadata 编码、完整性校验 |
| `Agent-Kernel/tests/memory/memory_provider_sqlite_test.cpp` | Provider 持久化/错误/完整性测试 |
| `Agent-Kernel/tests/memory/memory_recovery_test.cpp` | `RestoreEntry` 恢复测试 |
| `memory_host/CMakeLists.txt` | 进程适配器构建 |
| `memory_host/memory_host.cpp` | 单请求 JSON 进程，调用真实 MemoryService |
| `src/vln/memory/__init__.py` | 领域包导出 |
| `src/vln/memory/parking_experience.py` | `ParkingExperience`、证据校验、candidate/verified |
| `src/vln/memory/agent_kernel_memory.py` | Python 客户端、确定性 Memory ID、Metadata 映射 |
| `tests/fixtures/vln-avp-cap-08c-02-experience.json` | 从真实结果按字段复制的小型 fixture（未改值） |
| `tests/vln/test_parking_experience.py` | Experience 与非法晋升测试 |
| `tests/vln/test_agent_kernel_memory.py` | 客户端/ID/默认路径单元测试 |
| `tests/vln/test_memory_integration.py` | 跨进程持久化集成测试 |

---

## 3. 源码调查

### 3.1 Agent-Kernel Memory 的真实状态

核对的是仓库内嵌快照 `Agent-Kernel/`（C++20），不是 sibling clone。

| 问题 | 实际结论 |
|---|---|
| 是否已有持久化 Provider？ | **没有**。`memory_provider.hpp` 只有 `InProcessMemoryProvider`，数据在 `std::unordered_map` 中，进程结束即丢失。 |
| `IMemoryProvider` 接口 | `StoreObject(MemoryObjectId, std::string_view, const MemoryMetadata&)`、`LoadObject(MemoryObjectId, std::string&, MemoryMetadata&)`、`RemoveObject(MemoryObjectId)`、`TechnologyName()`。没有 entry/domain 组织信息。 |
| MemoryService | `Retain` 先调用 Provider `StoreObject`，成功后才在 MemoryStore 注册 Object/Entry；`Retrieve` 先查 MemoryStore 的 Entry，再经 Provider `LoadObject`。 |
| Provider 生命周期/所有权 | `Memory` 持有 `std::shared_ptr<IMemoryProvider>`；Provider 不拥有 Memory 生命周期，不修改 operational state。 |
| Domain/Object/Entry/Metadata | `MemoryStore` 用 `OwnerScopedRegistry` 保存在内存中；`MemoryMetadata` 含 `KernelMetadata core`、`version`、`classification`、`retention_policy`、`annotations`。 |
| 是否已有 SQLite 或其他持久化依赖？ | 没有。`agent_kernel_memory` 的依赖被边界测试限制为仅 `agent_kernel_foundation`。 |
| 是否有 Memory 初始化/关闭/恢复？ | 有生命周期（Registered → Initializing → Active → … → Disposed）和 operational state；**没有恢复机制**。新 Memory 的 MemoryStore 为空，即使 Provider 有数据，`Retrieve(entry_id)` 也会因 Entry 不在 MemoryStore 而失败；`LookupObject` 还会触发 “object consistency violation”。 |
| 是否已有 Memory 与 Python 的桥？ | 没有。`runtime_host/kernel_host.cpp` 只使用 Runtime/Context，不构造 Memory；`src/vln/carla/kernel_bridge.py` 只做 `parking.move` 执行授权桥。 |

关键源码位置：

- `Agent-Kernel/include/agent_kernel/memory/memory_provider.hpp:56`：`IMemoryProvider`。
- `Agent-Kernel/include/agent_kernel/memory/memory_provider.hpp:82`：`InProcessMemoryProvider`。
- `Agent-Kernel/src/memory/memory_services.cpp:120`：`Retain`。
- `Agent-Kernel/src/memory/memory_services.cpp:161`：`Retrieve`。
- `Agent-Kernel/include/agent_kernel/memory/memory_store.hpp:29`：仅内存 Registry。
- `Agent-Kernel/include/agent_kernel/memory/memory.hpp:45`：Memory 根对象。
- `Agent-Kernel/tests/memory/check_memory_boundaries.cmake`：`agent_kernel_memory` 只能链接 Foundation。

### 3.2 VLN-AVP 侧的真实结果与证据链

| 问题 | 实际结论 |
|---|---|
| CAP-08C-02 结果在哪里产生？ | `scripts/carla_cap08c02_live_parking.py` 把九个阶段的结果写入 `docs/evidence/vln-avp-cap-08c-02/result.json`（本次核对文件约 13.6 MB）。 |
| 哪个对象能证明泊车成功？ | `final.verifier`（FinalParkingVerifier，`FINAL_PARKING_VERIFIED`，30/30 checks，`result_sha256`）与 `final.gate`（ParkingCompletionGate，`PARKING_COMPLETED`，`decision_id`、`verifier_result_sha256`）。 |
| 真实车辆证据 | `final.carla_state`：actor 804、`actor_alive=true`、`speed_mps=0.0`、真实 transform/frame。 |
| Session 生命周期证据 | `session.get`（accepted、session id、revision 23）、`session.close.session_state=DESTROYED`、`session.get_after_close.error.code=session-closed`。 |
| 可复用序列化结构？ | `FinalParkingResult.payload()` 与 `CompletionDecision.to_metadata()` 已提供稳定有序字段；`result.json` 已有 `final.verifier` / `final.gate` / `final.carla_state` / `final.evidence_files`。 |
| 现有 `planning_ltm` 能否直接复用？ | 不能作为 Agent-Kernel Memory。`src/vln/planning_ltm/ltm.py` 是离线 planner 原型的 JSON LTM，不是 Kernel 的 `IMemoryProvider`/`MemoryService`；`src/vln/stm.py` 是应用内短期记忆。复用它会产生第二套 Memory 语义。 |
| 当前 Memory 写入链路 | 不存在。VLN-AVP 的 Python 侧没有 Agent-Kernel Memory 客户端。 |

### 3.3 缺口与实现路径

实际缺口有三层：

1. **Provider 缺口**：只有 `InProcessMemoryProvider`，没有跨进程存储。
2. **Memory 恢复缺口**：Provider 有数据也无法重建 Memory 自己的 Domain/Entry 组织。
3. **VLN-AVP 接入缺口**：Python 无法调用 C++ Agent-Kernel Memory。

采用的最小路径：

- **B**：通过既有 `IMemoryProvider` 接口新增 `SQLiteMemoryProvider`。
- **C**：只补足 Memory 恢复所需的 `RestoreEntry`，不改变 `IMemoryProvider`、不引入 MemoryManager/第二生命周期。
- 新增一个很小的 `memory_host` 进程适配器（单请求、单 Memory 实例），让 Python 通过真实 `MemoryService` 写入/读取。它不是 Memory Runtime，也不拥有任务生命周期。
- VLN-AVP 侧只新增领域包 `vln.memory`，不复制 Kernel Memory 实现。

---

## 4. 实现内容

### 4.1 Agent-Kernel：SQLite Provider

`SQLiteMemoryProvider`：

- 仅实现 `IMemoryProvider`，`TechnologyName()` 返回 `"sqlite"`。
- 表结构：

```sql
CREATE TABLE IF NOT EXISTS memory_objects (
  object_id INTEGER PRIMARY KEY,
  content BLOB NOT NULL,
  metadata BLOB NOT NULL,
  integrity TEXT NOT NULL,
  updated_utc TEXT NOT NULL
);
PRAGMA user_version = 1;
```

- `object_id` 是架构 `MemoryObjectId`，不暴露 SQLite `rowid`。
- Content 与 Metadata 同一行写入，单条 `INSERT OR REPLACE` 原子完成。
- `MemoryMetadata` 使用版本化、长度前缀编码，完整保留 `core.name/label/description/tags/creationTime`、`version`、`classification`、`retention_policy`、`annotations`。
- `integrity` 是 content + metadata 的 FNV-1a 64 校验（非密码学签名），读取时重算，篡改会返回 `kFailure`。
- `StoreObject` 对同一 ID 是明确的“最后写入覆盖”（与 InProcess 一致）；VLN-AVP 适配层在其之上拒绝“同 ID 不同内容”的写入。
- 打开失败、schema 版本不支持、数据库损坏都返回失败，不伪造成功；析构关闭连接。
- 独立的 CMake target `agent_kernel_memory_sqlite`，`agent_kernel_memory` 仍只链接 `agent_kernel_foundation`；边界检查通过。

### 4.2 Agent-Kernel：Memory 恢复

`MemoryService::RestoreEntry(entry_id, domain_id, object_id)`：

- 仅允许 Active lifecycle / 可用 operational state。
- 校验 Domain 已在当前 Memory 注册。
- 从 Provider `LoadObject` 读取 content/metadata；不存在返回 `kInvalid`，Provider 失败走原有 `HandleProviderFailure`。
- 将 Object 与 Entry 注册进当前 MemoryStore，**不写回 Provider**；Entry metadata 等于 Provider 返回的 Object metadata，与 `Retain` 语义一致。
- 重复 Entry/Object 返回 `kConflict`。
- 没有新增 Provider 接口、没有新增生命周期、没有恢复后台线程。

### 4.3 `memory_host` 进程适配器

- 一次 stdin JSON → 一次 Memory 操作 → stdout JSON → 退出。
- 命令：`check`、`retain`、`retrieve`、`remove_object`。
- 每次调用创建一个真实 `Memory` + `SQLiteMemoryProvider`，驱动生命周期后销毁。
- `retain`：`CreateDomain` → `Retain`；写前检查同 Object ID 是否已有不同内容，避免覆盖。
- `retrieve`：`CreateDomain` → `RestoreEntry` → `Retrieve` → `GetEntryMetadata`。
- 不创建 Runtime、Session、Task、Workflow 或 Mission；不控制车辆。
- Python 侧通过子进程调用，因此 retain/retrieve 天然处于不同进程，PID 不同。

### 4.4 VLN-AVP：ParkingExperience

`src/vln/memory/parking_experience.py`：

- `schema_version=1`，`schema` 为 `vln.parking.experience`。
- 字段覆盖：
  - 身份/来源：`experience_id`、`source_session_id`、`source_workflow_id`、`source_skill_id`、`created_at`、`source_evidence_refs`；
  - 场景：`map_name`、`parking_type`、`target_type`、`obstacle_condition`、`environment_features`；
  - 执行：`skill_name`、`skill_outcome`、`workflow_outcome`、`task_outcome`、`observation_summary`、`strategy_summary`、`execution_result`；
  - 验证：`verification_status`、`verifier_result`、`completion_gate_result`、`collision_count`、`verification_evidence_refs`；
  - 有效性：`confidence`、`experience_status`、`validity_status`、`invalidation_reason`。
- `skill_outcome` 来自 FinalParkingVerifier；`workflow_outcome` 来自本次运行状态；`task_outcome` 来自 ParkingCompletionGate，三者不混用。
- `parking_type` 没有可靠分类来源时写 `null`，不猜测。
- `recovery` 只记录真实 `parking_state.recovery_state`；未触发时 `outcome="not_used"`，不会出现“recovery success”。
- `experience_id` 由 Session + verifier hash + gate decision id + 完成时间确定，重放同一结果得到同一 ID；不同结果不会碰撞。
- `invalidate_experience()` 只改变有效性状态和 confidence，不改写原始证据。

### 4.5 Verified 判定条件

`verified` 需要同时满足（实现见 `_verify_evidence`）：

1. `session_id` 存在；`session.get` accepted 且 id 一致。
2. `session.close.session_state == "DESTROYED"`，且 `get_after_close.error.code == "session-closed"`。
3. `result.status == "PASS"` 且 `parking_completed is True`。
4. Verifier：`FINAL_PARKING_VERIFIED`、`verification_passed=True`、`parking_completed=False`、producer/version 正确、`failed_checks=[]`、`reasons=[]`、checks 字段集完整且全部为 `True`、`result_sha256` 重算一致。
5. Verifier measurement/stability/collision 均在预声明容差内；`footprint_inside_bay=True`；稳定性样本足够；碰撞传感器可用、证据无 gap、事件数为 0。
6. Gate：`PARKING_COMPLETED`、`parking_completed=True`、`failed_checks=[]`、`reasons=[]`、`verifier_result_sha256` 等于 Verifier hash、`decision_id` 与 `task_state.gate_decision_id` 一致、`source="parking_completion_gate"`、版本正确。
7. Verifier 与 Gate 的 task/bay/slot/actor identity 一致，checks 一致，verification frame 一致。
8. 真实 CARLA 状态：actor alive、actor id 与 Gate/Verifier 一致、速度在停止阈值内、transform/frame 存在。
9. `final.evidence_files` 非空且为真实文件名。
10. 不允许仅凭字符串 `PARKING_COMPLETED` 或模型文本判定；模型文本完全不参与。

否则为 `candidate`，并在 `execution_result.verification_failures` 中保留未通过原因。

---

## 5. 持久化证据

### 5.1 真实结果 → verified 经验

使用真实文件 `docs/evidence/vln-avp-cap-08c-02/result.json`（未复制、未修改）：

```text
experience_status = verified
verification_status = verified
experience_id = pexp-dff27c6dec48017415005e0b
source_session_id = cap08c-02-s1
source_workflow_id = 2010
skill/workflow/task = FINAL_PARKING_VERIFIED / PASS / PARKING_COMPLETED
verifier_sha256 = dad0d9cc0b3d6091eb5ba7e45f70480eee463ae872b1ac33c927c648e47d3fb3
gate_decision_id = 914b446ae1ae4ba25969207ecc480da33742aeff3c6187ff8a7f86088557fb63
collision_count = 0
recovery = {'used': False, 'attempts': 1, 'max_attempts': 2, 'outcome': 'not_used'}
memory_ids = ExperienceMemoryIds(domain_id=2594379975630098267,
  entry_id=2709683760989682157, object_id=1453661719076794716)
```

### 5.2 首次写入 → 进程销毁 → 新实例读取

命令使用编译在仓库外的 host：

```bash
VLN_MEMORY_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host \
  python3 - <<'PY'
# build_parking_experience(real result) -> retain -> 新 client (新进程) -> retrieve
PY
```

实际输出：

```text
write.status = retained
write.pid = 2271587
write.already_present = False
retrieve.pid = 2271593
content_exact_match = True
metadata_exact_match = True
entry_metadata_matches_object = True
experience_exact_match = True
stored_status = verified verified
db_bytes = 20480
```

两个 PID 不同，证明写入与读取不在同一进程；读取内容、Object metadata、Entry metadata、完整 Experience 与写入前逐字段一致。

### 5.3 SQLite 落盘内容

```text
user_version = 1
table columns = ['object_id', 'content', 'metadata', 'integrity', 'updated_utc']
rows = [(1453661719076794716, 'blob', 14099, 381, '7434bff28fa8ddd3',
         '2026-10-31T09:56:00.281Z')]
content prefix = b'{"confidence":0.9,"created_at":"2026-10-31T07:29:30.589267+00:00","execution":{"'
```

`check` 命令（新进程）输出：

```json
{"ok":true,"status":"ok","technology":"sqlite","object_count":1,
 "command":"check","pid":2272941}
```

### 5.4 Provider 层测试

`memory_provider_sqlite_test` 12/12 通过，覆盖：

- 新数据库/新 schema 初始化。
- Store/Load round trip，content 与 Metadata（含 `creationTime`、tags、annotations）一致。
- 不同 Object ID 隔离。
- 重复写入的明确 last-write-wins 语义。
- Remove 与 remove-not-found。
- Provider/Memory 销毁后重新 Open 并读取。
- 无效 ID（0）。
- 数据库不存在、目录不可用。
- 数据库损坏（非 SQLite 文件）。
- 写入失败（外部删除表）。
- 行被篡改时 integrity 校验失败。
- 空 content round trip。

`memory_recovery_test` 等 Memory 测试共 78 项通过，包括：

- 新 Memory 从 Provider 恢复 Entry/Object 并 `Retrieve`。
- `RestoreEntry` 不写回 Provider。
- 缺失 Object、未知 Domain、重复注册、非 Active Memory 的拒绝。

---

## 6. Experience 证据

### 6.1 Verified 实例

真实 CAP-08C-02 结果生成的核心字段：

```json
{
  "experience_status": "verified",
  "verification_status": "verified",
  "confidence": 0.9,
  "source_session_id": "cap08c-02-s1",
  "source_workflow_id": "2010",
  "execution": {
    "skill_name": "vln.parking.final_verification",
    "skill_outcome": "FINAL_PARKING_VERIFIED",
    "workflow_outcome": "PASS",
    "task_outcome": "PARKING_COMPLETED"
  },
  "scene": {
    "map_name": "Carla/Maps/UndergroundCarPark",
    "parking_type": null,
    "target_type": "parking_bay",
    "obstacle_condition": {
      "parked_obstacle_actor_id": 805,
      "static_obstacle_point_count": 29,
      "recovery_used": false,
      "collision_event_count": 0
    }
  },
  "verification": {
    "collision_count": 0,
    "verifier_result.result_sha256": "dad0d9cc…d3fb3",
    "completion_gate_result.decision_id": "914b446a…57fb63"
  }
}
```

`source_evidence_refs` 共 19 条，包含 Session、Session destroy、context revision、真实结果文件、Verifier hash、Gate decision id、Kernel host hash、Git HEAD，以及 `final.evidence_files` 中的 11 个证据文件名。

Memory metadata：

```json
{
  "core": {
    "name": "vln.parking.experience",
    "label": "pexp-dff27c6dec48017415005e0b",
    "description": "verified parking experience from session cap08c-02-s1",
    "tags": ["vln", "parking", "verified", "bay:bay03"],
    "creation_time_us": 1793431770589267
  },
  "version": 1,
  "classification": "vln.parking.experience",
  "retention_policy": "parking-experience-v1",
  "annotations": ["session:cap08c-02-s1", "status:verified",
                  "verification:verified", "bay:bay03"]
}
```

### 6.2 Candidate 与非法晋升拦截

同一 fixture 删除 `final`（保留模型叙述与 `status=PASS`）后：

```text
status = candidate
verification = missing
confidence = 0.35
skill/workflow/task = None / PASS / None
verifier = None
gate = None
failures = ['final_parking_verified_false', 'final_parking_completed_false',
            'final_parking_verifier_missing', 'parking_completion_gate_missing',
            'final_carla_state_missing', 'final_evidence_files_missing']
```

已覆盖的拦截测试：

| 测试 | 结果 |
|---|---|
| 缺少 FinalParkingVerifier | candidate / `not_verified` / 不生成 verifier 字段 |
| Gate 未 `PARKING_COMPLETED` | candidate / `failed` / `task_outcome=NOT_COMPLETED` |
| Verifier payload 被篡改（hash 不变） | candidate，`final_parking_verifier_integrity_failed` |
| Gate 引用错误 verifier hash | candidate，`completion_gate_verifier_hash_mismatch` |
| 仅模型自报成功 | candidate / `missing`，不存在 Gate/Task 成功 |
| Skill 成功但 Gate 缺失 | `skill_outcome=FINAL_PARKING_VERIFIED`，`task_outcome=None`，candidate |
| Recovery 未触发 / 未验证 | `used=false` 或 `used_unverified`，绝不出现 recovery success |
| 缺少 source session | `ExperienceEvidenceError` |
| Schema version 不匹配 / 未知字段 | `ExperienceSchemaError` |

### 6.3 追溯性

- 原始证据仍在既有 `docs/evidence/vln-avp-cap-08c-02/` 中，Memory 不复制图像/日志。
- Experience 保存 verifier hash、gate decision id、session id、context revision、Kernel host hash、Git HEAD 和证据文件名。
- `source_workflow_id` 取本次 Session 最后一个 COMPLETED workflow（`2010`）。

---

## 7. 测试结果

### 7.1 C++ / Agent-Kernel

构建目录在仓库外：`/home/gaosong/workspace/Agentic_Program/m1-cap09a01-kernel-build`。

```bash
cd /home/gaosong/workspace/Agentic_Program
cmake -S VLN-AVP/Agent-Kernel -B m1-cap09a01-kernel-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DAK_BUILD_TESTS=ON \
  -DAK_BUILD_EXAMPLES=OFF -DAK_BUILD_PROTOTYPE=OFF \
  -DAK_BUILD_SQLITE_MEMORY_PROVIDER=ON \
  -DCMAKE_PREFIX_PATH=/home/gaosong/anaconda3
cmake --build m1-cap09a01-kernel-build -j4
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 \
  ctest --test-dir m1-cap09a01-kernel-build --output-on-failure
```

结果：

```text
100% tests passed, 0 tests failed out of 37
```

其中 Memory 相关：

```text
MemoryTest         : 78 tests passed
MemorySQLiteTest   : 12 tests passed
MemoryBoundaryCheck: passed
```

说明：ctest 直接运行时有 3 个与本任务无关的测试（`ToolTest`、`AgentToolTest`、`FirstWorkingAgentTest`）因 conda GTest 的 RPATH 选中了缺少 `GLIBCXX_3.4.30` 的 conda `libstdc++` 而启动失败；使用系统 `libstdc++` 预加载后 3 项分别 89/89、15/15、13/13 通过，最终 37/37。此问题是本机库加载环境，不是代码改动。

### 7.2 Python 新测试

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
VLN_MEMORY_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host \
  python3 -m pytest \
  tests/vln/test_parking_experience.py \
  tests/vln/test_agent_kernel_memory.py \
  tests/vln/test_memory_integration.py -q
```

结果：

```text
31 passed in 0.33s
```

构成：

| 文件 | 数量 |
|---|---|
| `test_parking_experience.py` | 15 |
| `test_agent_kernel_memory.py` | 9 |
| `test_memory_integration.py` | 7 |

集成测试使用真实 `memory_host`，7/7 通过；未设置 `VLN_MEMORY_HOST_EXE` 时这 7 项为 **skip**，不视为 PASS，本报告的结果是带 host 的实际运行。

### 7.3 回归

```bash
VLN_MEMORY_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host \
  python3 -m pytest tests/vln -q
```

结果：

```text
2 failed, 1528 passed, 6 skipped in 13.21s
```

未设置 host 时：

```text
2 failed, 1521 passed, 13 skipped in 13.34s
```

两项失败是任务说明中已注明的历史问题，与 CAP-09A-01 无关，未修改：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两者都断言 `images/*.png` 数量为 4，实际为 12。`images/` 在 Git 中未被跟踪（`git ls-files images` 为 0 项），该断言在基线上同样会失败；本任务没有新增、删除或修改任何图片。

---

## 8. 架构影响

| 项目 | 结论 |
|---|---|
| 是否修改 Agent-Kernel 通用接口？ | **未修改 `IMemoryProvider`**；只新增 `SQLiteMemoryProvider` 作为实现，并新增 Memory-owned 的 `RestoreEntry` 恢复操作。 |
| 是否只新增 Provider？ | Provider 之外还补了 Memory 恢复入口；否则新 Memory 无法按 Entry 读取 Provider 数据。 |
| 是否新增 VLN-AVP 领域适配？ | 是，`vln.memory` 只承载停车领域经验与客户端，不复制 Kernel Memory。 |
| 是否保持一个 Agent-Kernel Session？ | 是。未新增 Session、Task、Workflow、Mission 或第二任务状态机；`memory_host` 只构造 Memory，不创建 Runtime/Session。 |
| 是否保持 Authorization 边界？ | 是。未修改 `kernel_host`、`kernel_bridge`、`parking.move` 授权链路、单次执行 permit 或 CompletionGate。 |
| 是否破坏 CAP-08C-02 执行/安全链路？ | 否。未修改任何 parking/session 执行代码；回归 1528 通过，仅历史 images 断言失败。 |
| Memory 边界 | `agent_kernel_memory` 仍只链接 `agent_kernel_foundation`；`MemoryBoundaryCheck` 通过；SQLite 在独立 target。 |
| 进程模型 | `memory_host` 是进程适配器，不是 Memory Runtime；一次调用一个 Memory 实例，用于跨进程持久化证据。 |

---

## 9. 遗留问题

1. **CAP-09A-02 未实现**：没有跨 Session 检索、场景相似度、Top-K、候选经验筛选或新 Session Context Hydration；没有把经验注入 Taichu Prompt。
2. **CAP-09A-03 未实现**：没有两个独立 Session 的真实 CARLA A/B 对照，也没有证明 Memory 对泊车决策的实际影响。
3. **实时驱动未自动写入**：经验写入通过显式 `build_parking_experience()` + `AgentKernelMemoryClient` 完成；没有在 `carla_cap08c02_live_parking.py` 结束后自动调用。持久化与验证语义不受影响，但自动挂钩是后续工作。
4. **恢复的组织信息由调用方提供**：Provider 只持久化 Object content/metadata；`RestoreEntry` 需要调用方给出 domain/entry/object 身份。没有实现 Provider catalog 自动枚举；这是为了避免让 Provider 拥有 Memory 组织语义。
5. **`parking_type` 为 null**：当前运行没有可靠的平行/垂直车位分类来源，按“不得凭空补全”原则保留 null。
6. **integrity 使用 FNV-1a 64**：能检测意外损坏/篡改，但不是密码学签名；生产级防篡改需后续引入签名或哈希链。
7. **集成测试依赖编译产物**：`memory_host` 在仓库外构建，未设置 `VLN_MEMORY_HOST_EXE` 时集成测试 skip；本次已实际构建并运行，skip 不计入 PASS。
8. **本机 C++ 测试需预加载系统 libstdc++**：原因见 7.1，与代码无关。

---

## 10. 下一步建议（仅 CAP-09A-02）

1. 为 SQLite 增加只读经验索引（按 `map`、`bay_id`、`target_type`、`obstacle_condition`、`experience_status` 查询），不引入向量数据库。
2. 在新 Session 开始前提供 `retrieve_experiences(scene_query)`，只返回 `verified` 且 `valid` 的经验；`candidate` 默认不进入决策上下文。
3. 在 `context_prompt` / planning 输入中注入紧凑的“历史已验证经验摘要”（场景、策略、结果、证据引用），不注入完整 verifier payload。
4. 明确检索失败/无匹配时继续原流程，不阻断泊车，也不把旧经验当作当前场景事实。
5. 完成上述后再进入 CAP-09A-03 的双 Session 真实 CARLA 对照。
