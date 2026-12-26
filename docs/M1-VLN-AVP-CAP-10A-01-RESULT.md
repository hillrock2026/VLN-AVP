# M1-VLN-AVP-CAP-10A-01-RESULT
# Multi-Scenario Autonomous Parking Capability Benchmark

- 执行日期：2026-10-31
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 最终裁决：**PARTIAL**
  - 代码实现完成：**YES**
  - 实验执行完成：**YES**（4 个有效场景 + 1 个无效场景已记录）
  - 能力验证通过：**PARTIAL**（2/4 有效运行完成完整泊车）
- 未 commit、未 push、未 reset/clean/stash；未修改独立 sibling clone；未重启 Taichu 或 CARLA 进程；未修改模型参数/权重。

---

## 1. 任务目标与结论

本任务建立并执行多场景真实自主泊车能力基线，使用：

- 真实 ZDTaichu5.0-9B（`127.0.0.1:8100`）；
- 唯一 Agent-Kernel Session；
- 现有九阶段 Parking Skills；
- 真实 CARLA 0.10.0；
- FinalParkingVerifier 和 ParkingCompletionGate。

本次实际结果：

| 场景 | 状态 | 结果 |
|---|---|---|
| S1 w6 reference | SUCCESS | PARKING_COMPLETED |
| S2 w5 aisle mid | SAFETY_STOP | TARGET_BINDING 失败，无运动 |
| S3 w4 aisle far | SUCCESS | PARKING_COMPLETED |
| S4 w7 short aisle | FAILED | ENTRY 路线几何失败，无 Entry 运动 |
| S5 w8 near entry | INVALID_RUN | spawn 与静态几何冲突，排除出能力分母 |

**有效运行成功率：2 / 4 = 50%。**

配置场景 5 个，其中 4 个形成有效能力样本；S5 是场景初始化错误，不冒充能力失败或成功。

---

## 2. Git 与工作区

| 项目 | 值 |
|---|---|
| Branch | `cap-07b-06-final-parking` |
| HEAD | `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e` |
| staged | 无 |
| 已跟踪未提交修改 | CAP-09A-01/02/03 的既有 Memory/Context/Prompt/live driver 修改，全部保留 |
| 本任务修改的已跟踪文件 | `scripts/carla_cap08c02_live_parking.py` |
| 本任务新增源码 | `src/vln/carla/parking_scenarios.py`、`scripts/cap10a01_benchmark.py`、`configs/cap10a01_scenarios.json`、`tests/vln/test_cap10a01_scenarios.py` |
| 未跟踪 | 既有用户 docs/scripts/images；本任务 `docs/evidence/vln-avp-cap-10a-01/` |
| commit / push | 未执行 |

Taichu 进程仍为启动前的 PID 5699；CARLA 进程仍为 PID 284234。未重启。

---

## 3. 实现内容

### 3.1 数据化场景定义

新增 `src/vln/carla/parking_scenarios.py`：

- `ParkingScenario` 数据类；
- manifest schema `vln.cap10a01.scenarios.v1`；
- 4–6 个场景校验；
- `scenario_config_hash`；
- 明确限制：当前完整九阶段 Pipeline 的 Alignment / Entry / Refinement / Final Verification 使用 bay03 专项几何，因此场景只改变 start、spawn、初始 heading、路线长度和 bay11 障碍条件，不伪造 bay 专项能力。

新增 `configs/cap10a01_scenarios.json`，共 5 个配置场景。

### 3.2 真实入口参数化

修改 `scripts/carla_cap08c02_live_parking.py`：

- 新增 `--scenario-config`；
- 从场景配置读取 start node / previous node / start yaw / spawn pose；
- 将 `_run_approach` 的 `--start-node`、`--start-previous-node`、`--start-yaw-deg` 改为场景参数；
- parked bay11 由场景配置决定；
- result 记录 `scenario_id`、`scenario_config`、`scenario_config_hash`、`start_node`；
- spawn 证据标签动态生成（如 `SPAWN_W4_WITH_BAY11`）；
- 未改变 AgentIntent、Arbiter、Authorization 或 CompletionGate。

### 3.3 多场景 Runner

新增 `scripts/cap10a01_benchmark.py`：

- 从 manifest 读取场景；
- 每个场景 `load_world('UndergroundCarPark')` 重置 CARLA；
- 检查 map、vln actor 清空；
- 以独立子进程运行现有 live parking 入口；
- 每次使用全新 Session ID；
- 不重试、不预设模型响应、不修改场景结果；
- 保存每轮 `result.json`、Session、初始状态、模型调用、执行 trace、Verifier、Gate、residual world；
- 生成 `summary.json`。

---

## 4. 场景设计

所有场景目标固定为 bay03/park_slot；bay11 由真实 parked vehicle 占据，使 bay03 成为唯一空闲目标。

| ID | 起始节点 | Spawn (x,y,yaw°) | 预期路线 | 场景差异 |
|---|---|---|---|---|
| S1_w6_reference | w6 | -5.1, -9.9, -75 | w6→w7→w8→park_entry | 已接受参考起点 |
| S2_w5_aisle_mid | w5 | -6.3, -8.5, -50 | w5→w6→w7→w8→park_entry | 中段起点、不同初始 heading |
| S3_w4_aisle_far | w4 | -7.6, -7.6, -35 | w4→w5→w6→w7→w8→park_entry | 远端起点、最长路线 |
| S4_w7_short_aisle | w7 | -4.2, -11.7, -83 | w7→w8→park_entry | 短路线、更南向 heading |
| S5_w8_near_entry | w8 | -3.9, -14.0, -90 | w8→park_entry | 近入口起点（spawn 与静态几何冲突） |

固定条件：

- Map：`Carla/Maps/UndergroundCarPark`
- 目标：bay03 / park_slot
- 障碍：bay11 真实 parked vehicle
- 模型：ZDTaichu5.0-9B，max_new_tokens=4096，temperature=0.0，enable_thinking=true
- Kernel Host SHA-256：`6239ca8d52976b7cba7cabf560cc0ccc6f5a5b6c656a5b04e169447081d27863`
- Memory：baseline 关闭（记录为 disabled）

未包含不同目标车位和不同最终入位方向：当前 Alignment/Entry/Refinement/Final Verifier 使用 bay03 专项几何，强行改变目标会绕过现有能力边界。该限制明确记录，不将未支持的场景伪装成基线成功。

---

## 5. 执行结果

### 5.1 S1 w6 reference — SUCCESS

- Session：`cap10a01-S1_w6_reference-r1`
- 状态：PASS / PARKING_COMPLETED
- Session close：DESTROYED
- Context revision：23
- 模型调用：6（planner 5 + binding 1）
- Wall time：263.973 s
- 运动距离：26.150 m
- Verifier：30/30，`FINAL_PARKING_VERIFIED`
- Gate：`PARKING_COMPLETED`
- 中心距离：0.0594 m；heading error：2.1568°
- Lateral / longitudinal：0.0565 m / -0.0183 m
- Boundary / obstacle clearance：0.160 m / 0.963 m
- Collision：0；Recovery：0
- Cleanup：leftover_vln_actors=0

### 5.2 S2 w5 aisle mid — SAFETY_STOP

- Session：`cap10a01-S2_w5_aisle_mid-r1`
- 状态：SAFE_STOP；未发生车辆运动
- 最后成功阶段：GOAL_UNDERSTANDING
- 首个失败阶段：TARGET_BINDING
- 模型调用：5（goal 1 + binding 4；planner bridge 1）
- Wall time：106.521 s
- Binding 结果：

```text
attempt 1 v1:      A: 空闲 / B: 空闲 -> ambiguous
attempt 2 v_left:  A: 空闲 / B: 占用 -> bound bay11
attempt 3 v_left2: A: 空闲 / B: 占用 -> bound bay11
attempt 4 v_high:  A: 空闲 / B: 占用 -> bound bay11
```

实际场景中 bay11 由真实 parked vehicle 占据、bay03 空闲；模型在后续视图把 bay03 误判为占用、bay11 误判为空闲，并选择 bay11。Binder 的目标是 bay03/park_slot，因此拒绝，未执行任何 motion。

- CARLA cleanup：0 leftover
- Session close：无 artifact（driver 在 binding 失败路径抛出后终止 host 进程）

### 5.3 S3 w4 aisle far — SUCCESS

- Session：`cap10a01-S3_w4_aisle_far-r1`
- 状态：PASS / PARKING_COMPLETED
- Session close：DESTROYED
- Context revision：25
- 模型调用：10（goal 1 + binding 4 + approach 3 + verification 2；planner bridge 6）
- Wall time：437.967 s
- 运动距离：29.428 m
- Verifier：30/30
- Gate：PARKING_COMPLETED
- 中心距离：0.0594 m；heading error：2.1566°
- Lateral / longitudinal：0.0565 m / -0.0184 m
- Boundary / obstacle clearance：0.160 m / 0.963 m
- Collision：0；Recovery：0
- Cleanup：0

从 w4 起点需要 4 次 binding 视图和 3 轮 approach，但仍完成完整泊车；比 S1 多 4 次模型调用、约 174 s wall time、3.278 m 距离。

### 5.4 S4 w7 short aisle — FAILED

- Session：`cap10a01-S4_w7_short_aisle-r1`
- 状态：FAIL
- 最后成功阶段：ALIGNMENT
- 首个失败阶段：ENTRY
- 模型调用：5（goal 1 + binding 1 + approach 1 + verification 2；planner bridge 4）
- Wall time：236.833 s
- 运动距离：5.488 m（approach + alignment；Entry 未运动）
- Entry exit code：2
- Entry 状态：`ENTRY_REJECTED`
- 失败原因：

```text
entry route geometry failed: EntryGeometryError:
entry route rejected: required_steer_exceeds_limit:56.908
```

- Alignment final pose：`x=-3.8818, y=-17.1807, yaw=-89.0895°`
- S1/S3 的 alignment final pose 分别约为 `x=-3.9961, y=-17.1952, yaw=-89.5553°` 和 `x=-3.9884, y=-17.1729, yaw=-89.5573°`；S4 的最终 pose 与现有 Entry route 几何不兼容，Entry 在运动前被拒绝。
- Collision：0；CARLA cleanup：0
- Session close：无 artifact（driver 在 Entry 退出码非零后终止，未走到 session.close）

### 5.5 S5 w8 near entry — INVALID_RUN

- 状态：INVALID_RUN
- 原因：`spawn failed for vln_ego_01e at (-3.90, -14.00)`
- 模型调用：0；wall time：0.626 s
- 这是场景配置/静态几何冲突，不是模型能力失败；排除出能力分母。
- 未发生任何车辆运动；CARLA cleanup：0。

---

## 6. 统计汇总

```text
配置场景：5
有效运行：4（S1, S2, S3, S4）
成功：2（S1, S3）
失败：1（S4）
安全停止：1（S2）
部分完成：0
无效运行：1（S5，排除）
基础设施错误：0
成功率：2 / 4 = 50.0%
```

总模型调用：26（有效 4 场景）；有效 wall time 合计 1045.294 s。
成功运行平均：8.0 模型调用，350.97 s。
失败阶段计数：TARGET_BINDING 1；ENTRY 1。

模型调用与耗时：

| 场景 | 状态 | 模型调用 | Planner bridge 调用 | Wall time | 运动距离 |
|---|---|---:|---:|---:|---:|
| S1 w6 | SUCCESS | 6 | 5 | 263.973 s | 26.150 m |
| S2 w5 | SAFETY_STOP | 5 | 1 | 106.521 s | 0 |
| S3 w4 | SUCCESS | 10 | 6 | 437.967 s | 29.428 m |
| S4 w7 | FAILED | 5 | 4 | 236.833 s | 5.488 m |
| S5 w8 | INVALID_RUN | 0 | 0 | 0.626 s | 0 |

---

## 7. 失败分析

### 7.1 S2：Target Binding 的视角/占用判断失败

- 起点 w5、yaw -50°；初始相机视图在第一轮就给出 ambiguous（bay03/bay11 均判为空闲）。
- 后续三个视图持续把 bay03 判为占用、bay11 判为空闲；模型选择 bay11。
- 实际场景中 bay11 被真实车辆占据；这是模型占用判断和视角选择问题，不是物理场景变化。
- Binder 只接受 bay03/park_slot，未进入 Approach；无 motion、无碰撞。
- CAP-10B 应优先解决：不同起点下的目标绑定鲁棒性、视图重观察策略、占用判断与身份一致性。

### 7.2 S4：Entry 路线几何在 Alignment 后失败

- 起点 w7、yaw -83°；binding 一次成功，approach 一轮到达。
- Alignment 报告 `ALIGNMENT_COMPLETED`。
- Entry 使用实际 alignment pose 生成路线时，要求转向 56.908°，超过现有 Entry route 的转向限制；Entry 在 motion 前拒绝。
- 这不是模型输出错误；模型决策和实际状态被正确执行到 Alignment，失败发生在现有 Entry 几何兼容性。
- CAP-10B 应优先解决：Alignment 终止姿态与 Entry route 的连接几何、转向限制或对齐目标选择。

### 7.3 S5：场景 spawn 配置无效

- w8 精确 spawn 点与静态几何/车辆占据冲突；CARLA 拒绝 spawn。
- 该场景被标记 INVALID_RUN，排除出成功率和能力分母；不覆盖或删除。
- CAP-10B/场景工具应增加 spawn 预检和替代偏移选择，避免无效配置。

### 7.4 未出现的失败

- 未出现 Verifier 或 CompletionGate 误判。
- 未出现碰撞、越界、未授权运动。
- S1/S3 的 FinalParkingVerifier 均为 30/30，CompletionGate 均为 PARKING_COMPLETED。

---

## 8. 测试结果

### 8.1 新增测试

```bash
python3 -m pytest tests/vln/test_cap10a01_scenarios.py -q
```

结果：`7 passed`。

覆盖：

- manifest 4–6 场景；
- 唯一 ID；
- bay03/park_slot 当前支持边界；
- start node 合法；
- spawn/heading 一致；
- hash 稳定且随配置变化；
- 拒绝 unsupported target bay；
- 拒绝少于 4 个场景；
- 拒绝重复 ID；
- 拒绝未知字段。

### 8.2 全量回归

```bash
VLN_MEMORY_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-cap09a01-host-build/memory_host \
python3 -m pytest tests/vln -q
```

结果：

```text
2 failed, 1565 passed, 6 skipped
```

两项失败仍是既有的 `images` 数量断言（期望 4、实际 12），与本任务无关，未修改。

相关 Kernel/Session/Planner 集成：

```text
tests/integration/test_cap09a02_memory_experience.py
tests/integration/test_kernel_host.py
tests/integration/test_kernel_host_planner.py
tests/integration/test_carla_kernel_persistent_session.py
合计 68 passed
```

Agent-Kernel：

```text
37/37 ctest passed
MemoryTest: 78 passed
MemorySQLiteTest: 14 passed
MemoryBoundaryCheck: passed
```

Live driver 和 runner 在 CARLA venv 下 import 通过：

```text
/home/gaosong/workspace/.venv-carla010/bin/python
import carla_cap08c02_live_parking -> OK
import cap10a01_benchmark -> OK
```

真实实验本身不是 fake backend 测试；上述 fake/fixture 测试只验证入口、配置和回归路径。

---

## 9. 安全边界核验

| 边界 | 结论 |
|---|---|
| 唯一 Agent-Kernel Session | 每个有效 run 独立 Session；未创建 Mission/第二状态机 |
| AgentIntent | 未修改 schema 或解析 |
| Route Arbiter | 未绕过；S1/S3 正常；S2/S4 没有越权运动 |
| Kernel Authorization | 所有实际运动均经 Kernel authorization 和 single-use bridge permits |
| CARLA 直接运动 | 未使用 CARLA API 直接驱动车辆；CARLA API 仅用于场景准备、状态/图像读取和 reset |
| FinalParkingVerifier | 未修改；S1/S3 30/30 |
| ParkingCompletionGate | 未修改；仅 S1/S3 产生 PARKING_COMPLETED |
| 模型/服务 | 未重启、未改参数/权重/endpoint；进程 PID 5699 保持 |
| CARLA | 未重启；每场景 `load_world` reset；进程 PID 284234 保持 |
| 碰撞/清理 | S1–S5 均 0 碰撞；所有 run leftover_vln_actors=0 |
| 失败 Session 关闭 | S2/S4 在 driver 早期失败路径终止 host 进程，未产生 session.close artifact；未创建第二 Session；S5 未创建 Session。该缺口被记录，不作为成功证据 |

---

## 10. 证据目录

```text
docs/evidence/vln-avp-cap-10a-01/
├── scenario_manifest.json
├── summary.json
├── run_s1.log
├── run_s2_s5.log
├── run_s3_s5.log
├── S1_w6_reference/run_01/
│   ├── scenario_config.json
│   ├── world_reset.json
│   ├── run.log
│   ├── result.json
│   ├── session.json
│   ├── initial_state.json
│   ├── model_calls.jsonl
│   ├── execution_trace.jsonl
│   ├── final_state.json
│   ├── verifier.json
│   ├── completion_gate.json
│   └── run_summary.json
├── S2_w5_aisle_mid/run_01/ ...（同上，含 binding 图像和 SAFE_STOP 证据）
├── S3_w4_aisle_far/run_01/ ...
├── S4_w7_short_aisle/run_01/ ...（含 ENTRY_REJECTED 证据）
└── S5_w8_near_entry/run_01/ ...（含 spawn 失败证据）
```

每个 `result.json` 包含原始模型输出、prompt、Context revision、Kernel bridge transactions、最终 CARLA 状态；`model_calls.jsonl` 为按阶段提取的调用摘要。大图像和完整轨迹保留在 run 目录中。

---

## 11. 报告问题逐项回答

### 11.1 本次实际建立了多少个有效场景？

**4 个有效场景**：S1、S2、S3、S4。

S5 是配置 spawn 无效，标记 INVALID_RUN，不进入能力分母。

### 11.2 每个场景完成了多少次有效运行？

每个有效场景 **1 次**；本任务没有为统计显著性做重复运行。

### 11.3 完整泊车成功率是多少？

- 有效运行：4
- 成功：2
- **成功率：2 / 4 = 50%**

不把 S5 的无效 spawn 计入分母；也不把它计为模型失败。

### 11.4 哪些场景能够稳定完成？

S1（w6）和 S3（w4）在本次各一次运行中完成。由于每个场景只有一次运行，**不能声称稳定**；只能说是单次成功。

### 11.5 哪些场景出现失败？

- S2：TARGET_BINDING 失败，SAFE_STOP，无运动。
- S4：ENTRY 几何失败，FAILED，无 Entry 运动。
- S5：spawn 初始化失败，INVALID_RUN，无运动。

### 11.6 失败集中在哪些阶段？

- TARGET_BINDING：1
- ENTRY：1
- 场景 spawn：1 个无效配置（非能力阶段）

Alignment、Target Verification、Final Verification、Completion Gate 未观察到完成失败（S1/S3 均通过）。

### 11.7 模型调用次数和耗时如何变化？

- S1：6 次 / 263.973 s
- S2：5 次 / 106.521 s（无运动）
- S3：10 次 / 437.967 s（4 binding + 3 approach）
- S4：5 次 / 236.833 s
- S5：0 次 / 0.626 s（无效）

成功运行平均 8 次模型调用 / 350.97 s。

### 11.8 不同起点、目标和接近方向的影响？

- 起点 w6：参考短路径，1 次 binding、2 轮 approach，成功。
- 起点 w4：更长路径，4 次 binding、3 轮 approach，仍成功，但调用和耗时明显增加。
- 起点 w5：不同初始 heading 导致目标占用判断错误，binding 失败。
- 起点 w7：binding/approach 成功、Alignment 完成，但 Alignment 终止姿态与 Entry route 不兼容，Entry 失败。
- 起点 w8：精确 spawn 与静态几何冲突，无效。
- 目标车位固定为 bay03；不同目标 bay 未验证，因为当前完整 pipeline 是 bay03 专项。
- 最终入位方向固定；不同最终 approach direction 未验证。

### 11.9 现有 Skills 的主要能力边界？

1. Target Binding 对起点视角和占用判断敏感（w5 失败）。
2. Entry route 对 Alignment 终止姿态的连接几何和转向限制较窄（w7 required steer 56.908°）。
3. 近入口精确 spawn 可能被静态几何拒绝。
4. Alignment/Entry/Refinement/Final Verifier 目前是 bay03 专项，不能直接用于任意目标 bay。
5. 本次未覆盖动态障碍、Route Recovery、Parking Recovery 的真实失败恢复闭环。

### 11.10 CAP-10B-01 应优先解决哪些真实失败问题？

1. **Target Binding 鲁棒性**：多起点、多视角、占用误判下的重新观察和身份一致性。
2. **Alignment→Entry 几何兼容性**：把 Alignment 终止姿态/目标与 Entry route 的转向限制统一；必要时在 Entry 前安全调整 staging。
3. **Spawn/场景预检**：在正式 run 前验证 spawn、静态几何、目标可见性和路线可达性，拒绝无效场景。
4. **失败后的安全 Recovery**：binding 失败、Entry 几何失败、目标不可达时的受控重观察/重规划/安全停止。
5. 之后再评估不同目标 bay 的 Alignment/Entry/Refinement/Final 几何扩展。

### 11.11 无效运行如何统计？

S5 标记 INVALID_RUN，排除出成功率分母；其证据保留。S2/S4 是真实能力失败，计入有效分母。没有删除失败数据，也没有通过调整阈值、绕过 Arbiter 或人工移动车辆来制造成功。

---

## 12. 代码完成 / 实验完成 / 能力验证

| 维度 | 结论 |
|---|---|
| 代码实现完成 | YES：场景模型、manifest、多场景 runner、live driver 参数化、测试 |
| 实验执行完成 | YES：S1–S5 均已执行；S1–S4 为有效样本，S5 为无效配置 |
| 能力验证通过 | **PARTIAL**：2/4 完整泊车成功；S2 binding、S4 Entry 是真实能力边界；目标 bay 和最终 approach 方向未验证 |

因此最终裁决为 **PARTIAL**，不把 2/4 的单次成功率包装成全面能力通过。

---

## 13. 下一项建议

**CAP-10B-01 Recovery / Binding-Entry Robustness**，优先顺序：

1. 针对 w5 场景的目标占用误判，实现真实的多视角重观察与安全恢复。
2. 针对 w7 场景的 Entry 路线转向失败，修复 Alignment→Entry 的几何兼容或安全重新对齐。
3. 增加场景 spawn/几何/目标可见性预检，避免 S5 类无效运行。
4. 修复后以相同 manifest 重跑 S2/S4，再扩大场景数量和重复次数；在此之前不做统计显著性声明，也不急于 SFT/LoRA。
