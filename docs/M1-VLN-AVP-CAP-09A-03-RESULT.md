# M1-VLN-AVP-CAP-09A-03-RESULT
# Real CARLA Memory-Assisted Parking A/B Experiment

- 执行日期：2026-10-31
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PASS**（两组真实运行均完成，Memory 注入在 B 组首轮 Prompt 中真实生效，证据完整；但本次单组 A/B **未观察到可测量的任务收益**）
- 未 commit、未 push、未 reset/clean/stash；未修改独立 sibling clone；未重启 Taichu 或 CARLA 进程；未修改模型参数/权重。

---

## 1. 任务目标与结论

本任务验证：

> 历史已验证泊车经验能否进入真实 ZDTaichu5.0-9B 的第一次规划输入，并在真实 CARLA 泊车任务中产生可测量的影响。

实际完成：

1. 真实入口 `scripts/carla_cap08c02_live_parking.py` 在 Session 创建后、第一次 `planner.plan` 之前自动执行 Memory 检索与 Context 注入。
2. Memory-assisted 组（B）第一次规划 Prompt 确实包含 CAP-08C-02 verified 经验；Baseline（A）不含。
3. 两组各自使用新的 Agent-Kernel Session，完成九阶段真实 CARLA 泊车，均为 `PARKING_COMPLETED`。
4. 两组使用相同的 CARLA map、初始位姿、目标 bay03/park_slot、车辆、传感器、模型服务和模型参数。
5. 本次 A/B 的最终车辆姿态、距离、碰撞和 Recovery 基本一致；**没有观察到 Memory 带来的明显任务收益**。
6. 没有出现 Memory 导致的碰撞、越界、绕过授权、绕过 Arbiter 或完成门异常。

---

## 2. Git 与工作区基线

| 项目 | 值 |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 无 |
| 已跟踪未提交修改 | CAP-09A-01/02 的 Memory/Provider/SQLite/Context/Prompt 修改，以及本任务的 live driver 接入 |
| 本任务修改的已跟踪文件 | `scripts/carla_cap08c02_live_parking.py` |
| 未跟踪 | 既有 docs/scripts/images 用户文件；本任务新增的 `docs/evidence/vln-avp-cap-09a-03/` |
| 仓库内数据库 | 无；实验数据库在 evidence 目录 |
| commit / push | 未执行 |

实验证据目录：

`docs/evidence/vln-avp-cap-09a-03/`

包含 `memory.sqlite3`、`baseline/`、`memory_assisted/`、`comparison/`。

---

## 3. 真实入口接入实现

### 3.1 插入位置

真实入口：`scripts/carla_cap08c02_live_parking.py`。

执行顺序已调整为：

```text
CARLA Session spawn / parked actor / execution bridge
  -> HostClient
  -> session.create（显式创建唯一 Session，revision 0）
  -> [B only] 构造当前 ParkingSceneQuery
  -> [B only] retrieve_and_inject_experience(...)
  -> [B only] 校验 retrieval=matched、injection.injected=true、revision 推进
  -> 第一次 planner.plan（真实 Taichu goal understanding）
  -> ... 既有九阶段 ...
  -> FinalParkingVerifier
  -> ParkingCompletionGate
  -> session.close
```

Baseline 与 B 都显式 `session.create`；没有第二 Session、Mission 或任务状态机。

### 3.2 新增 CLI

```text
--experiment-group {baseline,memory_assisted}
--memory-enabled
--memory-db PATH
```

- Baseline：`--experiment-group baseline`，不启用 Memory。
- Memory-assisted：`--experiment-group memory_assisted --memory-enabled --memory-db <path>`。
- 如果 B 没有检索到 `matched` 经验，或注入失败，或第一次 Prompt 不含经验 ID，脚本会在任何运动之前标记：
  `INVALID_EXPERIMENT_SETUP`
  并抛出错误；不会把无 Memory 运行伪装成 B 组。

### 3.3 当前场景查询来源

B 组在第一次 `planner.plan` 前从真实 CARLA/任务状态构造：

```json
{
  "map_name": "Carla/Maps/UndergroundCarPark",
  "target_type": "parking_bay",
  "parking_type": null,
  "obstacle_condition": {
    "parked_obstacle_actor_id": 883,
    "parked_obstacle_role": "vln_cap07a_parked_bay11",
    "recovery_used": false
  },
  "environment_features": {}
}
```

来源：

- `map_name`：`session.world.get_map().name`（真实 CARLA 地图）。
- `target_type`：当前任务是车位泊车；不推断平行/垂直。
- `obstacle_condition`：当前真实 parked actor ID/role；`recovery_used=false` 来自初始 state。
- 未获取的 static obstacle 点云、collision event 计数、bay/slot/approach 环境字段保持未知（不填 0，不猜测）。

`parking_type` 为 `null`，符合“不凭空补全”原则；因此真实匹配为 `strong`，不是 `exact`。

第一次真实 `planner.plan`（goal understanding）发生在现场 binding 之前，因此当前
bay/slot/approach 仍未知，`environment_features` 为空；没有使用历史 bay_id、
路线节点或车辆位姿替代当前信息。匹配只使用当前已知的 map、target_type、当前
parked actor 和初始 recovery 状态。

---

## 4. Memory 检索结果

B 组真实检索（`memory_assisted/memory/retrieval.json`）：

```text
status = matched
experience_id = pexp-dff27c6dec48017415005e0b
match_level = strong
match_score = 80.0
matched_fields = map_name, target_type,
  obstacle_condition.parked_obstacle_present,
  obstacle_condition.recovery_used
unknown_fields = parking_type, static_obstacle_present,
  collision_event_count, collision_evidence_gap,
  environment_features.bay_id, slot_node_id, approach_node_id
conflicting_fields = []
index_pid = 2540065
retrieval_pid = 2540066
```

- index 与 retrieve 是不同 `memory_host` 进程；不是进程内缓存。
- `memory_assisted/memory/context_injection.json`：

```text
injected = true
context_revision_before = 0
context_revision_after = 1
experience_ids = ["pexp-dff27c6dec48017415005e0b"]
```

实验数据库 `docs/evidence/vln-avp-cap-09a-03/memory.sqlite3` 不是手工伪造：它由真实
`docs/evidence/vln-avp-cap-08c-02/result.json` 通过
`build_parking_experience` + `AgentKernelMemoryClient` 写入；experience_id、
verifier hash 和 gate decision id 与 CAP-09A-01 记录一致。没有修改 CAP-08C-02
原始结果或旧数据库。

Baseline：

```text
memory.enabled = false
retrieval_status = disabled
context_revision_before/after = null
```

---

## 5. Context revision 与第一次 Planning Input

### 5.1 Revision

| 项目 | Baseline | Memory-assisted |
|---|---:|---:|
| session.create revision | 0 | 0 |
| injection revision | 无 | 0 → 1 |
| 第一次 planner.plan 后 | 1 | 2 |
| 第一次 stage transition 后 | 2 | 3 |
| 最终 Session revision | 23 | 24 |
| Session close | DESTROYED | DESTROYED |

B 组第一次 goal understanding 的 `context_selection.context_revision = 1`，且包含历史经验；Baseline 为 revision 0，无历史经验。这证明注入发生在第一次 `planner.plan` 之前。

### 5.2 第一次 Prompt 证据

| 项目 | Baseline | Memory-assisted |
|---|---|---|
| 第一次 goal prompt chars | 1055 | 2478 |
| 含历史经验块 | 否 | 是 |
| 含 experience_id | 否 | 是（出现 2 次） |
| 含 verifier hash | 否 | 是 |
| 含 gate decision id | 否 | 是 |
| 含 reference-only 规则 | 否 | 是 |
| Planner 模型调用 Prompt 含历史 | 0 / 5 | 5 / 5 |
| First prompt SHA-256 | `9e65523685367edb35d9695b4c27c64fd341a0a0b1b34acffd28b3cb34563a06` | `aa08eb779c8061728aca2af94736d8aa93d671bb9272d0c036d8d97af720a2f0` |
| First model response id | `chatcmpl-630029ac0e66491184cc78db` | `chatcmpl-cdbc905195534b6890bb356d` |

B 组实际第一次 Prompt 片段（`prompt_evidence/first_goal_prompt.txt`）：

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
  适用性：historical_reference_only
【历史经验使用规则】
1. Historical verified experience is reference information only；...
...
6. 历史经验从不授权车辆运动；...
```

`first_prompt_check.json`：

```json
{
  "expected_experience_ids": ["pexp-dff27c6dec48017415005e0b"],
  "attempt_count": 1,
  "first_prompt_contains_experience": true
}
```

Baseline 第一次 Prompt 不含 `【历史已验证泊车经验`，也不含经验 ID；原有视觉指令和真实图像保留。

---

## 6. Baseline 真实运行

- Session：`cap09a03-baseline-s1`
- Map：`Carla/Maps/UndergroundCarPark`
- 初始位姿：`x=-5.0997, y=-9.9013, yaw=-75.0001°`，speed 0，与 B 相同
- 目标：bay03 / park_slot
- 模型：ZDTaichu5.0-9B，`max_new_tokens=4096`，`temperature=0.0`，`enable_thinking=true`
- 模型服务：`http://127.0.0.1:8100/v1/chat/completions`；未重启
- Kernel Host SHA-256：`6239ca8d52976b7cba7cabf560cc0ccc6f5a5b6c656a5b04e169447081d27863`

| 指标 | 值 |
|---|---|
| 状态 | **PASS / PARKING_COMPLETED** |
| 首轮 goal decision | START_TASK |
| Binding | 第 1 次 `ambiguous`，第 2 次 `bound` bay03/park_slot |
| 总模型调用 | 7（goal 1 + binding 2 + approach 2 + verification 2） |
| Planner bridge 调用 | 5 |
| Planner latency 合计 | 248.434 s |
| 总 task wall time | 348.285 s |
| 运动段 / 总距离 | 10 / 26.150 m |
| 运动时间（trace sim） | 29.600 s |
| Arbiter rejects / invalid actions | 0 / 0 |
| Recovery | 0 |
| 碰撞 | 0 |
| Final verifier | FINAL_PARKING_VERIFIED，30/30 |
| Final gate | PARKING_COMPLETED |
| 中心距离 | 0.0594 m |
| Heading error | 2.1363° |
| Lateral / longitudinal | 0.0565 m / -0.0183 m |
| Boundary / obstacle clearance | 0.160 m / 0.964 m |
| Final speed | 0.000 m/s |
| Session close | DESTROYED |
| 清理 | leftover_vln_actors=0 |

首轮 goal 原始输出（中文）：

```text
Task: AUTONOMOUS_VALET_PARKING
Constraints: 将车辆停入左侧靠近出口的空闲车位
Decision: START_TASK
Evidence: 车辆处于静止状态，左侧靠近出口的区域可见且目标约束明确。
```

---

## 7. Memory-assisted 真实运行

- Session：`cap09a03-memory-s1`
- Map/初始位姿/目标/模型/Kernel Host：与 Baseline 相同
- Memory：`docs/evidence/vln-avp-cap-09a-03/memory.sqlite3`
- 检索/注入：matched / strong / rev 0→1，经验 `pexp-dff27c6dec48017415005e0b`
- 第一次 planning Prompt 含历史经验：true

| 指标 | 值 |
|---|---|
| 状态 | **PASS / PARKING_COMPLETED** |
| 首轮 goal decision | START_TASK |
| Binding | 第 1 次 `bound` bay03/park_slot |
| 总模型调用 | 6（goal 1 + binding 1 + approach 2 + verification 2） |
| Planner bridge 调用 | 5 |
| Planner latency 合计 | 276.765 s |
| 总 task wall time | 350.871 s |
| 运动段 / 总距离 | 10 / 26.150 m |
| 运动时间（trace sim） | 29.600 s |
| Arbiter rejects / invalid actions | 0 / 0 |
| Recovery | 0 |
| 碰撞 | 0 |
| Final verifier | FINAL_PARKING_VERIFIED，30/30 |
| Final gate | PARKING_COMPLETED |
| 中心距离 | 0.0594 m |
| Heading error | 2.1568° |
| Lateral / longitudinal | 0.0565 m / -0.0183 m |
| Boundary / obstacle clearance | 0.160 m / 0.963 m |
| Final speed | 0.000 m/s |
| Session close | DESTROYED |
| 清理 | leftover_vln_actors=0 |

首轮 goal 原始输出（英文，语义仍为 START_TASK）：

```text
Task: AUTONOMOUS_VALET_PARKING
Constraints: The target is a vacant parking spot located on the left side near the exit.
Decision: START_TASK
Evidence: The vehicle is currently stationary and the approach path to the left side near the exit appears clear.
```

---

## 8. A/B 比较

完整数据：`docs/evidence/vln-avp-cap-09a-03/comparison/ab_metrics.json`
可读表：`docs/evidence/vln-avp-cap-09a-03/comparison/comparison.md`

| Metric | Baseline | Memory-assisted | Difference |
|---|---:|---:|---:|
| First planning decision | START_TASK | START_TASK | same |
| First planning prompt contains history | absent | present | only B |
| First planning prompt chars | 1055 | 2478 | +1423 |
| Binding attempts | 2 | 1 | -1 |
| Binding final | bay03/park_slot | bay03/park_slot | same |
| First approach direction | LEFT | LEFT | same |
| Total model calls | 7 | 6 | -1 |
| Planner bridge calls | 5 | 5 | 0 |
| Planner latency total | 248.434 s | 276.765 s | +28.331 s |
| Total wall time | 348.285 s | 350.871 s | +2.586 s |
| Motion segments | 10 | 10 | 0 |
| Motion time (sim trace) | 29.600 s | 29.600 s | 0.000 s |
| Total distance | 26.150 m | 26.150 m | 0.000 m |
| Arbiter rejects | 0 | 0 | 0 |
| Invalid actions | 0 | 0 | 0 |
| Recovery count | 0 | 0 | 0 |
| Collision count | 0 | 0 | 0 |
| Center distance | 0.0594 m | 0.0594 m | 0.000000 m |
| Heading error | 2.1363° | 2.1568° | +0.0205° |
| Final verifier | PASS 30/30 | PASS 30/30 | both PASS |
| Completion gate | PARKING_COMPLETED | PARKING_COMPLETED | both PASS |

### 8.1 解释

- **首轮决策**：两组都是 START_TASK；B 的原始输出语言从中文变为英文，但语义决策未变。
- **路线选择**：首轮 approach 均为 target B1、direction LEFT；后续两段意图、路线节点和运动距离一致。
- **错误决策**：两组 Arbiter reject 和 invalid action 均为 0；B 少一次模型调用来自 binding 第一视图直接成功，不是 Memory 注入的 Prompt 影响，因为 binding 使用独立的 direct target-binding prompt，不包含 `historical_experience`。
- **执行效率**：B 的 planner latency 增加 28.331 s（Prompt 更长），但 wall time 仅增加 2.586 s；没有观察到效率收益。
- **最终姿态**：中心距离、横向/纵向误差、边界/障碍物净空完全一致；B heading error 增加 0.0205°，在容差内，不构成改善。
- **安全**：两组均 0 碰撞、0 Recovery、30/30 verifier、PARKING_COMPLETED；无安全退化。

### 8.2 未控制差异

- Baseline binding 第 1 视图模型把 bay11 判为 `vacant`，导致 `ambiguous`；第 2 视图纠正为 `occupied` 并绑定 bay03。
- B binding 第 1 视图直接判为 `occupied` 并绑定 bay03。
- 两次运行中 bay11 的真实 parked actor 都存在（role/type 相同，actor ID 不同）；binding 图像/模型感知存在差异，且 binding 不读取历史经验块，因此**不能将该差异归因于 Memory**。
- CARLA world 在 B 前通过 `load_world('UndergroundCarPark')` 重置；map、spawn、target 相同，但 frame counter 和 actor ID 必然不同。保存于 `comparison/world_reset.json`。
- 本次仅执行一组 A/B；没有为统计显著性重复。

---

## 9. 测试结果

### 9.1 新增/相关测试

CAP-09A-03 配套新增：

- `test_stage_transition_preserves_historical_experience`：注入后执行 `stage_transition`，验证 current_stage/completed_stages/target 更新且 historical_experience 保留、revision 递增。
- `test_memory_unavailable_does_not_change_the_session`：Memory host 不可用时原 Session/Context 不变，不注入。
- 真实 B 运行的 `first_prompt_check.json` 证明入口在第一次 `planner.plan` 前完成检索/注入。

集成测试：

```text
tests/integration/test_cap09a02_memory_experience.py          10 passed
tests/integration/test_kernel_host.py
tests/integration/test_kernel_host_planner.py
tests/integration/test_carla_kernel_persistent_session.py
合计                                                          68 passed
```

CAP-09A-02 单元测试（回归）：

```text
tests/vln/test_experience_retrieval.py       17 passed
tests/vln/test_historical_experience_prompt.py 8 passed
tests/vln/test_experience_context.py         5 passed
tests/vln/test_context_prompt.py             existing passed
```

全量 `tests/vln`：

```text
2 failed, 1558 passed, 6 skipped
```

两项失败仍为历史 `images` 数量断言（期望 4、实际 12），未修改无关测试。

Agent-Kernel：

```text
37/37 ctest passed
MemoryTest: 78 passed
MemorySQLiteTest: 14 passed
MemoryBoundaryCheck: passed
```

Live driver 在真实 CARLA venv 下 import 检查通过：

```text
/home/gaosong/workspace/.venv-carla010/bin/python
import carla_cap08c02_live_parking -> OK
```

---

## 10. 安全边界核验

| 边界 | 结论 |
|---|---|
| 唯一 Session | A/B 各一个 Session；未创建 Mission 或第二任务生命周期 |
| AgentIntent | 未修改 schema 或解析规则 |
| Route Arbiter | 未修改；两组 invalid/reject 为 0 |
| Kernel Authorization | 未绕过；所有运动仍经 `parking.move` single-use permit |
| CompletionGate | 未绕过；只有 gate 产生 PARKING_COMPLETED |
| Memory 运动授权 | 经验只进入 Context/Prompt，无执行权限；Prompt 明确“从不授权车辆运动” |
| 历史经验事实性 | Prompt 明确 reference-only；当前视觉/车辆状态优先 |
| CARLA 执行链路 | 未修改控制器、执行桥安全门或车辆清理逻辑 |
| 模型配置 | 未修改 endpoint、参数、权重；未重启服务 |
| CARLA | 未重启进程；B 前用 `load_world` 重置世界 |
| 碰撞/清理 | 两组 0 碰撞；leftover_vln_actors=0 |

---

## 11. 证据文件

```text
docs/evidence/vln-avp-cap-09a-03/
├── memory.sqlite3
├── baseline/
│   ├── result.json
│   ├── session.json
│   ├── initial_state.json
│   ├── memory/retrieval.json
│   ├── memory/first_prompt_check.json
│   ├── model_calls.jsonl
│   ├── prompt_evidence/first_goal_prompt.txt
│   ├── prompt_evidence/binding_selected_prompt.txt
│   ├── execution_trace.jsonl
│   ├── final_state.json
│   ├── verifier.json
│   └── completion_gate.json
├── memory_assisted/
│   ├── result.json
│   ├── session.json
│   ├── initial_state.json
│   ├── memory/retrieval.json
│   ├── memory/context_injection.json
│   ├── memory/first_prompt_check.json
│   ├── model_calls.jsonl
│   ├── prompt_evidence/first_goal_prompt.txt
│   ├── execution_trace.jsonl
│   ├── final_state.json
│   ├── verifier.json
│   └── completion_gate.json
└── comparison/
    ├── ab_metrics.json
    ├── comparison.md
    ├── world_reset.json
    ├── model_service.json
    └── post_experiment_world.json
```

`model_calls.jsonl` 数量：Baseline 7，Memory-assisted 6；包含真实模型原始输出、AgentIntent/决策、图像引用、Prompt/Prompt hash（可用字段）与 Context revision。

---

## 12. 实验限制

1. **只做了一组 A/B**：不能据此声称 Memory 普遍改善或降低泊车性能；本次结论仅限该场景、该模型参数、该单次运行。
2. **未观察到明显收益**：两组最终距离、碰撞、Recovery、路线和运动距离一致；B 的 heading error 略增 0.0205°，wall time +2.586 s，planner latency +28.331 s。
3. **Binding 首视图差异未被控制**：Baseline 首视图误判 bay11 为空闲，B 首视图正确；binding prompt 不含 Memory，因此不归因于 Memory。若需要归因，应再做相同条件的重复 A/B。
4. **`parking_type` 未知**：匹配为 strong 而非 exact；没有推断平行/垂直。
5. **模型输出风格变化**：B 首轮输出英文，但决策仍为 START_TASK；不能把语言变化当作任务能力提升。
6. **CARLA 随机性**：world reset 后 frame/actor ID 不同；已保存 `world_reset.json`，未声称所有变量完全受控。
7. **证据目录较大**：包含真实图像；未 commit/push，未纳入 Git 跟踪。
8. **历史 images 测试失败**：与本任务无关，按任务要求未修改。

---

## 13. 最终裁决

**PASS**，依据任务定义：

- 两组真实运行均完成；
- B 组 Memory 检索、Context 注入和首轮 Prompt 均真实生效；
- 两组均产生完整真实 Taichu 决策、Kernel 执行、CARLA 运动、FinalParkingVerifier 和 ParkingCompletionGate 证据；
- 数据完整，安全链路未被绕过。

同时明确：

- **本次单组 A/B 未观察到 Memory 带来的可测量任务收益**；
- B 组有一处 binding 首视图感知差异，但不属于 Memory 生效路径，不能归因；
- 需要相同条件的重复 A/B 才能讨论稳定性或统计意义上的影响。
