# M1-VLN-CARLA-02-EXEC 独立实施后评审（GLM-5.3）

- 日期：2026-10-25
- 评审对象：`M1-VLN-CARLA-02-EXEC`（Agent-Kernel 真实执行集成）
- 实施报告：`docs/M1-VLN-CARLA-02-RESULT.md`；仓库 HEAD `2d88614`（与报告一致，无 commit/push）
- 评审方式：只读静态审查（含 `runtime_host/kernel_host.cpp` 的完整 git diff）+ 现有运行证据独立核验 + 安全离线测试复跑（桥单测、真实 C++ Host 集成测试、相关回归）。未启动/终止任何共享服务，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**（执行集成维度）

Kernel 真实承载 CARLA 执行、授权路径正确、Host/桥/车辆状态关联充分、四类安全失败路径中三类有真实运行证据、第四类（执行异常）有真实 Host/桥注入测试 + 源码路径支持——本次集成的核心验收全部成立。**任务级导航未完成**（最终目标距离 6.501 m > 1.5 m 容差，模型在 w8 选择 STRAIGHT 被仲裁正确拒绝）作为事实保留：这是模型感知问题，不是集成缺陷，报告自评 `PARTIAL` 对"任务整体"而言是诚实的；就"Kernel 执行集成是否可信"这一评审对象，结论为可接受，附三项不阻塞说明（第 9 节）。

## 2. 核心执行链路核实结果（评审项 A）

**PASS** —— 调用链真实存在且不可在运动前伪造成功：

- `main → HandleRequestLine → ExecuteViaKernel`（`kernel_host.cpp`，diff 逐行核实）：`IssueRuntimeExecutionAuthority(*runtime)` 仍是唯一授权入口，`Port().Submit/Observe → Runtime::Run → 已注册 invoker → runtime->GetInvocationResult` 未被改动。
- `RegisterCapability("parking.move", bridge ? "vln.parking.carla" : "vln.parking.stub", invoker)`：桥接分支真实切换 **invoker 本体**（捕获 request_id 与 bridge 配置），不是只改 provider 名。
- CARLA invoker（`RunParkingMoveCarla`）同步阻塞调用桥（TCP、双超时、响应大小上限），并对返回值做严格校验：request_id/intent_id/target 深匹配、`execution_mode=="carla"`、`status=="completed"`、有限 pre/post 状态、`stopped==true`、非空 stop_reason——任一不满足即抛错 → Kernel `kFailed`。**成功输出只能在 CARLA 控制器完成并确认停止之后产生**；`moved_m` 由 C++ 从 pre/post 重算，明确不信任桥的自报值（源码注释）。
- Python 侧（`kernel_bridge.py` + `carla_vln_navigate.py`）：桥 handler 就是既有 `_drive_segment`（共享 01B 控制器、安全门、SegmentMonitor、`brake_to_stop`），handler 异常时先 `_brake_and_state` 制动并读取真实状态再返回 `failed`（`brake_error` 如实记录，不声称已停止）。
- **无旁路**：主循环为显式分支 `if kernel_exe: _execute_segment_via_kernel(...) else: _drive_segment(...)`（`carla_vln_navigate.py:1169-1184`）；kernel 模式下 `_drive_segment` 仅经桥 handler 可达（全文件唯一 `apply_control` 在 `_drive_segment` 内部）。direct 分支只在未配置 `--kernel-host` 时存在，且 `meta.execution_mode` 如实区分。
- stub/桥接模式区分明确：provider id、`output_version`（1/2）、`status`（stub_completed/carla_completed）、`execution_mode`（simulation/carla）四重可辨；桥被显式配置但参数无效时 Host **启动即失败退出（exit 3），拒绝静默回退 stub**（有集成测试 `test_invalid_bridge_configuration_fails_closed_at_startup`）。
- 运行证据（`docs/evidence/carla-02/`）：两轮 `host_kind=kernel`、`execution_status=completed`、桥事务 `authorized/started/finished/completed`；`run.log` 含桥的 `execution authorized/finished` 痕迹（moved 2.858/4.119，与事务一致）。

## 3. 能力注册、授权与桥接许可核实结果（评审项 B）

**PASS**

- 注册分支指向真实 CARLA invoker（见上）；Host 授权工厂（`IssueRuntimeExecutionAuthority`）是本次执行的唯一入口，源码无直接构造 `RuntimePublicApiAdapter` 的路径。
- 桥的校验顺序（`kernel_bridge.py:_handle_line`）：尺寸 → JSON → **token（`hmac.compare_digest`）** → 协议/字段 → 单次许可消费 → 执行互斥 → handler。**token 失败发生在 handler 之前**，由真实运行证实（auth-fail 事务 `authorized=false, handler_started=false`）。
- 单次执行许可：`register_permit`（同 id 重复注册拒绝）→ `_consume_permit` 在锁内原子 pop → intent_id/target/payload 三重匹配（payload 与许可注册值深比较）→ 同 id 重放得到 `no_execution_permit`（有专门单测）。许可只在仲裁通过 + 执行前安全门通过后注册（`_execute_segment_via_kernel` 顺序：safety_check → blocked 即不注册 → permit → request）。
- 单执行互斥 `_executing` 在 finally 释放；报告未把它夸大为取消/并发管理能力。
- 失败路径不会在拒绝后调用 handler（authorized=False 即 raise）。
- Kernel 授权与桥许可的边界在源码注释、README 与报告中一致区分：桥许可是 Kernel 授权之外的额外前置条件，不是替代授权；Kernel 基线无 per-caller grant 模型的事实被如实记录，本次未发明也未删除任何授权检查。

## 4. 真实运动与后置状态关联核实结果（评审项 C）

**PASS** —— 本评审独立复算全部吻合：

- 两轮 Kernel 请求 `carla-02-r01-req-84`/`carla-02-r02-req-177`，intent_id、target 与桥事务逐字段一致；`kernel_bridge_transactions.jsonl` 原始记录（2 条）与 result.json 一致。
- **Kernel 请求 target 是仲裁路段目标节点坐标**：轮 1 `(-5.1,-9.9)`=w6、轮 2 `(-3.9,-14.0)`=w8，heading=指向该节点的方位角——不是模型方向编码（`to_agent_intent` 的方向意图只用于验证链，不进入执行请求；该语义边界在代码与报告中均明确维护）。
- `moved_m` 三方一致：桥计算（2.8575/4.1186）、C++ 重算、runner `_validate_kernel_correlation` 以 `abs_tol=1e-9` 比对 Kernel 与桥的 pre/post/moved；本评审再独立复算 58/73 条逐周期记录（dt 恒 0.05、零运动学违背、控制量界内）。
- 轮 2 pre 与轮 1 post 逐位一致；三帧 82/175/283 SHA 互异且与 PNG 文件哈希一致（本评审 `sha256sum` 亲算，与报告前缀吻合）。
- 三个位移数值正确区分：**逐段和 6.976 m**（=2.8575+4.1186，独立求和一致）、**起终直线距离 6.827 m**（弯道行程所致不同）、**最终到目标 6.501 m**（>`goal_evaluation.distance_m=6.501`，`not_reached` 原因 `distance_above_tolerance`）。
- "Kernel completed / 段成功 / 目标到达"三语义分开记录（`kernel.response.execution_status`、`segment_success`、`goal_evaluation.status` 三个独立字段；最终 `task_status=decision_rejected`、`status=PARTIAL` 未伪装成功）。
- 执行失败不可能报成功：C++ 侧校验抛错 → `capability-invocation-failed`；Python 侧 `validation_error` → 制动 + `segment_success=False`；桥缺失 vehicle 证据 → 拒绝。

## 5. 四类安全失败路径的证据等级（评审项 D）

| 路径 | 证据等级 | 依据 |
|---|---|---|
| D1 授权失败 | **真实运行验证** | `carla-02-safety-auth-fail/`：真实模型调用后提交 Kernel，桥以 `token mismatch` 拒绝（事务 `authorized=false, handler_started=false`），Kernel `execution_status=failed`（`capability-invocation-failed`），`moved_m=0.0`，最终位置与 spawn 完全相同，`task=FAIL/execution_error`，清理正常。本评审核读原始 JSON 确认 |
| D2 意图拒绝 | **真实运行验证** | `carla-02-safety-intent-reject/`：真实模型返回 B9 不可见 → `TargetNotVisibleError` → `decision.status=intent_rejected`；`execution=None`、轮内无 kernel 字段、**事务文件 0 字节**（桥从未收到请求）；位置==spawn、speed 0；清理正常。车辆本处静止态；制动路径在源码（决策失败分支后统一最终制动） |
| D3 路线仲裁拒绝 | **真实运行验证** | 主运行轮 3：模型 `STRAIGHT`（raw 输出在案），w8 唯一前进边 w8→w9 相对 -19.084° 为 RIGHT（与 01E 独立数据一致），仲裁 `no_compatible_route`；`kernel.called=None`、事务文件无第 3 条记录、`executed=False`、车辆停在 (-4.166,-13.501)。run2–6 同类拒绝（run3 在 w6） |
| D4 执行异常 | **受控测试 + 源码路径**（未做真实 CARLA 故障注入） | 集成测试 `test_handler_exception_is_correlated_and_fails_the_kernel_execution` 等（真实 C++ Host + 桥，本评审亲跑 9 passed）：handler 抛错 → Kernel failed、事务 `handler_finished=false` 且异常与 request_id 关联。runner 控制器异常路径由源码证实（handler try/except → `_brake_and_state` → `status=failed`；制动失败记 `brake_error`，`stopped` 只由真实速度判定）。报告 §7.4 明确区分了三层证据，未把受控测试夸大为真实车辆异常运行 |

## 6. 既有安全门与关键回归（评审项 E、F）

**PASS**

- `git status` 确认 `src/vln/nav|vlm|intent`、`observation.py`、仲裁/控制/路点模块零改动；决策链（parse→verify→to_agent_intent）原样复用，主运行三轮均经此链。
- 仲裁先于一切执行；Kernel 执行目标为仲裁批准的路段节点（见第 4 节）；模型无任何控制量进入执行（records 全部来自共享 PP，界内）。
- 运动后制动 + 后置读取；最终目标判定为 01E 既有 `evaluate_goal`（`not_reached` 如实返回）。
- 亲跑测试：桥单测 **9 passed**；真实 Host 集成测试 **9 passed**（`VLN_KERNEL_HOST_EXE` 指向已存在、与源码同分钟构建的二进制）；`test_kernel_host.py + test_nav19_host_execution.py + 集成` 共 **60 passed**；452 项 CARLA/决策链回归再次全过。
- 01B 真实回归（仓库内证据目录）：nominal PASS（232 步，(-3.81,-19.20)，0.818 m）、obstacle PASS（47 步，x=-16.59）——与 01B/01D/01E 历史值一致。
- 完整套件：证据内 `full_pytest.log` 记录 `2 failed, 1052 passed, 82 skipped`，两个失败为既有 `images/` 数量断言（01C 评审起已三次独立复现，本次未触碰）；报告数值与日志一致。
- 报告"Kernel Host + NAV-19 相关 69 passed"的口径 = 51（两个旧文件，env 使 38 个 skip 转 pass）+ 9 桥单测 + 9 集成测试，各子集本评审均已亲跑通过，仅分组表述略松。

## 7. 最终目标未到达的独立判断

报告解释与原始证据相符：第 3 轮模型输出 `Next direction: STRAIGHT`（raw 在案）；w8 处唯一可达前进边 w8→w9 相对航向 -19.084°（本评审由图坐标复算），反向边 BEHIND——STRAIGHT 与可行路线冲突，仲裁按既有 10° 死区规则正确拒绝；车辆未提交 Kernel 请求、未运动、保持停止。第 3 轮帧图像经视觉核验：画面中央与右侧各有一个 B1 标识、通道向右弯——"模型把中央 B1 误判为直行目标"的画面解释成立。run2–6 五次重跑（含 FOV 与消歧提示变体）同样在 w6/w8 被拒，方向不稳定是真实的模型感知问题。**未到达不构成集成失败**：没有任何绕过仲裁制造到达的行为；`goal_reached` 检查如实为 False、`status=PARTIAL`。

## 8. 发现的问题及严重程度

**BLOCKER：无。MAJOR：无。**

- **MINOR-1（证据出处）**：`docs/evidence/carla-02/full_pytest.log` 中测试路径前缀为 `/home/gaosong/Agentic_Program/VLN-AVP`，该路径当前不存在（疑似经已删除的符号链接运行）。日志的失败用例与行号、计数（1052/82/2）与当前仓库状态及本评审复跑子集自洽，判定为同一仓库的别名路径运行；但该日志的原始工作目录无法在当前文件系统复核。
- **NOTE-1（已披露限制）**：真实 CARLA 控制器的故障注入未实施（D4 第三层）；受控测试 + 源码路径支持本范围结论，报告已如实区分，未夸大。
- **NOTE-2（任务级）**：最终目标未到达（6.501 m > 1.5 m），根因为模型在 w6/w8 的方向判断不稳定；属模型感知问题，非本次集成代码缺陷。后续最小工作是单独处理该决策点的感知/提示实验或改用另一条已验证短路线（须保持不绕过仲裁与安全门），不属于本次评审范围。

## 9. 最终交付结论与最小补充项

`M1-VLN-CARLA-02-EXEC` 的**执行集成验收通过（ACCEPTED_WITH_NOTES）**：Agent-Kernel Runtime Host 通过真实能力注册与授权路径驱动了既有 CARLA 受限控制器（两段共 6.976 m 的真实运动、每段由 Kernel 请求触发并在确认停止后返回），执行结果与车辆真实运动、后置状态、四类失败路径正确关联，证据充分且经独立复算。任务级"到达最终目标"未完成，作为事实保留（报告自评 PARTIAL 对整体任务是恰当的）。

若需消除遗留说明，最小补充项（非阻塞）：
1. 对真实 CARLA 控制器做一次受控故障注入运行（例如令 `_drive_segment` 抛错的包装 handler），验证"异常 → 制动 → `status=failed` → 事务关联"在真实车辆上的完整行为；
2. 后续套件运行直接以当前仓库路径执行（或在证据中保留运行目录的符号链接说明），使 `full_pytest.log` 的出处可复核。

评审到此停止：不实施修复，不规划 M1-VLN-CARLA-03。
