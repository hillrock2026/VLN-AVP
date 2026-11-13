# M1-VLN-NAV-17-PLANNER-BRIDGE-RESULT

## 1. 结论

已实现可运行的 NAV-17 桥接原型：

```
已验证 NavigationDirective + 调用方 VehiclePose
    -> NavigationConstraint（方向为硬约束，来源显式标记）
    -> NAV-16 plan(extra_hard_constraint=...)
    -> 候选可行性 / 拒绝原因 / 代价 / 选择结果
```

桥接层将方向约束传入 NAV-16 的硬约束阶段，**早于**代价计算和 LTM 调整。测试证明：

- `LEFT` / `STRAIGHT` 会实际改变候选可行性或最终选择；
- 无候选满足方向约束时返回 `constraint-conflict`，不选择违规路线；
- 多条满足约束的路线仍由 NAV-16 按既有代价规则排序；
- LTM 偏好无法让违反硬约束的路线重新进入可选集合；
- `AgentIntent v1` 无法单独推导方向，桥接明确返回 `insufficient`，不猜测。

本任务未运行真实模型推理，未接入生产执行链，未控制真实车辆，未验证真实泊车或物理到达。

## 2. 实际修改文件

| 文件 | 修改 |
|---|---|
| `src/vln/nav/planner_bridge.py` | 新增 NAV-17 桥接模块 |
| `src/vln/nav/errors.py` | 新增 `NavigationConstraintError` |
| `src/vln/nav/__init__.py` | 导出桥接类型与函数 |
| `src/vln/planning_ltm/models.py` | `ViolationCode` 增加 `navigation-direction-mismatch` |
| `src/vln/planning_ltm/selector.py` | `plan()` 增加可选 `extra_hard_constraint` 挂接点 |
| `tests/vln/test_planner_bridge.py` | 新增 T1–T7 测试 |
| `docs/M1-VLN-NAV-17-PLANNER-BRIDGE-RESULT.md` | 本报告 |

说明：

- `src/vln/nav/` 在当前工作区中本来就是未跟踪目录；本次只在其既有文件上做增量编辑，保留了原有实现与未提交工作。
- `pyproject.toml` 中 NAV-16 已加入的 `vln.planning_ltm` 打包项保持不动；NAV-17 未新增子包。
- 未修改 `Agent-Kernel/`、Runtime Host、IPC、AgentIntent schema、视觉循环、STM、模型提示词或生产导航执行链。
- 未提交 Git，未推送。

## 3. 上游契约核实结果

### 3.1 NAV-15 / 视觉导航决策

实际代码：

- `src/vln/nav/visual_decision.py`
  - `parse_visual_decision` 只做结构解析；
  - `verify_visual_decision` 返回 `NavigationDirective`，其字段为 `direction`、`position`、`identified_as`、`evidence`；
  - `direction` 的批准值是 `LEFT` / `RIGHT` / `STRAIGHT`。
- `src/vln/nav/adapter.py`
  - `DIRECTION_HEADING_DELTA`：`LEFT=+pi/2`、`RIGHT=-pi/2`、`STRAIGHT=0`；
  - `to_agent_intent` 使用调用方 `VehiclePose.heading` 做确定性转换。
- `src/vln/intent/agent_intent.py`
  - `AgentIntent v1` 字段严格为 `contract_version`、`intent_id`、`action`、`target{x,y,heading}`；
  - **没有** `direction`、`turn`、`landmark` 字段。

因此：

- 桥接方向输入取自 `NavigationDirective`，不虚构 `AgentIntent` 字段；
- `AgentIntent` 单独输入时明确返回 `insufficient`；
- `VehiclePose` 由调用方提供，桥接层不声称具备真实定位。

### 3.2 NAV-16 规划 API

实际复用的 NAV-16 API：

- `generate_candidates`：Yen k-shortest 候选生成；
- `check_hard_constraints`：场景硬约束；
- `compute_route_cost`：长度、转向、风险、LTM 代价；
- `plan`：base/LTM 选择、拒绝原因、LTM 关联、确定性排序；
- `PlanningResult` / `SelectionResult` / `CandidateEvaluation`：既有可追踪结果类型；
- `LongTermMemoryStore`：既有 LTM 持久化。

NAV-17 没有复制路线搜索、成本计算或选择排序。

## 4. 桥接契约

### 4.1 输入类型

`NavigationConstraint`：

| 字段 | 含义 |
|---|---|
| `direction` | `LEFT` / `RIGHT` / `STRAIGHT`，其他值明确拒绝 |
| `reference_heading` | 调用方参考航向（弧度），来自 `VehiclePose.heading` 或显式合成输入 |
| `tolerance_rad` | 允许角差，默认 45°；必须在 `(0, pi/2)` 内 |
| `source` | `verified-directive` 或 `synthetic-offline` |
| `identified_as` / `evidence` | 上游 directive 的身份与证据文本，可为空 |
| `HARD` | 固定为 `True`；方向在本契约中是硬约束 |

来源工厂：

- `constraint_from_directive(directive, pose=...)`
  - 只接受 `NavigationDirective`；
  - 使用 `pose.heading + DIRECTION_HEADING_DELTA[direction]`；
  - 标记 `source="verified-directive"`。
- `synthetic_navigation_constraint(direction, ...)`
  - 只用于离线测试/演示；
  - 强制标记 `source="synthetic-offline"`。

`constraint_from_agent_intent(intent, ...)`：

- 输入不是 `AgentIntent`：`invalid`；
- 输入是 `AgentIntent v1`：`insufficient`，原因是 v1 没有方向字段，不能在不虚构数据的情况下推导方向。

三种来源在测试中明确区分：

1. 真实模型已输出并通过校验的字段：`NavigationDirective.direction/position/identified_as/evidence`；
2. 桥接层确定性转换：参考航向 + `DIRECTION_HEADING_DELTA`；
3. 仅供离线测试的合成约束：`source="synthetic-offline"`。

本任务没有进行真实模型调用；测试中的 `verified-directive` 来自冻结文本经真实解析/校验器处理，不代表实时模型输出。

### 4.2 硬约束语义

候选路线满足方向约束，当且仅当：

```
abs(angle_diff(first_segment_heading, reference_heading + delta[direction]))
    <= tolerance_rad
```

- 首段航向由拓扑起点/第二个节点的坐标计算；
- 违约产生 `ViolationCode.NAVIGATION_DIRECTION_MISMATCH`；
- 违约候选保留在结果中，`cost=None`，并带明确拒绝原因；
- 方向是硬约束；本版本**没有**软方向模式。

### 4.3 失败行为

| 情况 | 行为 |
|---|---|
| 缺少约束 / 传入 `None` | `NavigationConstraintError` |
| 非 `NavigationConstraint` 类型 | `NavigationConstraintError` |
| 不支持的方向 | `NavigationConstraintError` |
| 非法航向/容差/来源 | `NavigationConstraintError` |
| 非 `NavigationDirective` 输入 | `NavigationConstraintError` |
| 缺少 `VehiclePose` | `NavigationConstraintError` |
| `AgentIntent` 单独输入 | `ConstraintBuildResult(status="insufficient")` |
| 无候选满足方向 | `NavigationPlanningStatus.CONSTRAINT_CONFLICT`，不选择任何路线 |
| 有满足方向但均被场景约束拒绝 | `NO_FEASIBLE_ROUTE`，不选择任何路线 |
| 无候选路线 | `NO_CANDIDATES`，不伪造路线 |

所有失败路径都不会回退到违反约束的路线，也不会把规划成功描述成车辆已执行。

## 5. 关键设计决定

### 5.1 在 NAV-16 中增加一个最小挂接点

`planning_ltm.selector.plan` 新增可选参数：

```python
extra_hard_constraint: Callable[
    [ParkingScene, RouteCandidate],
    tuple[ConstraintViolation, ...],
] | None = None
```

执行顺序：

```
场景硬约束 + extra_hard_constraint
    -> 若有违规：不可行，cost=None，不做 LTM
    -> 若可行：基础代价 -> LTM 调整 -> 选择
```

默认 `None`，NAV-16 原有调用行为不变；所有既有 NAV-16 测试通过。

### 5.2 硬约束、软偏好与 LTM 的优先级

1. **场景硬约束**：blocked node/edge、目标、拓扑、区域、长度、转向等；
2. **导航方向硬约束**：桥接传入的 `NavigationConstraint`；
3. **NAV-16 基础代价**：可行候选之间的确定性排序；
4. **LTM 调整**：仅作用于已通过全部硬约束的可行候选。

因此：

- LTM 不能覆盖场景障碍；
- LTM 不能覆盖导航方向；
- 过期/低置信度记录仍按 NAV-16 规则忽略；
- 多条满足方向约束的路线仍由 NAV-16 选择，不由桥接层重新排序。

### 5.3 结果可追踪性

`NavigationPlanningResult` 包含：

- 使用的 `NavigationConstraint` 及其来源；
- `status`：`selected` / `constraint-conflict` / `no-feasible-route` / `no-candidates`；
- `constraint_conflict` 布尔值；
- `satisfying_candidate_ids` / `violating_candidate_ids`；
- 选中候选及是否满足约束；
- 完整嵌入的 NAV-16 `PlanningResult`：所有候选、可行性、拒绝原因、代价、LTM 证据、场景证据。

## 6. 新增测试与逐项结果

测试文件：`tests/vln/test_planner_bridge.py`

命令：

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q tests/vln/test_planner_bridge.py
```

结果：**10 passed，exit 0**。

| 测试 | 覆盖 | 结果 |
|---|---|---|
| T1 `test_t1_left_constraint_rejects_straight_route_and_selects_left_route` | LEFT 硬约束；直行路线因 `navigation-direction-mismatch` 被拒；选择左转路线 | PASS |
| T2 `test_t2_straight_constraint_filters_out_the_cheaper_north_route` | base 选择较便宜北向路线；STRAIGHT 硬约束拒绝北向并改选直行路线 | PASS |
| T3 `test_t3_no_route_satisfies_right_constraint_and_no_fallback_is_selected` | 无候选满足 RIGHT；`constraint-conflict`；不选择违规回退路线 | PASS |
| T4 `test_t4_multiple_satisfying_routes_are_still_ranked_by_nav16_cost` | 两条路线均满足 LEFT；NAV-16 按 32.0 vs 34.0 选择，不由桥接重排 | PASS |
| T5 `test_t5_ltm_cannot_resurrect_a_route_violating_the_hard_constraint` | LTM 强偏好北向；STRAIGHT 仍拒绝北向；LTM 应用为空，忽略原因含 `candidate-infeasible` | PASS |
| T6 `test_t6_invalid_constraint_inputs_fail_explicitly` | 非法方向、NaN 航向、未标记来源、非法容差、非 directive、非 pose、缺失/错误类型约束 | PASS |
| T6 `test_t6_agent_intent_is_explicitly_insufficient_for_a_direction_constraint` | 实际 `AgentIntent v1` 无方向字段；返回 `insufficient`；错误类型返回 `invalid` | PASS |
| T7 `test_t7_same_input_and_ltm_state_replay_identically` | 相同场景/约束/LTM/时间重复运行，`to_dict()` 完全一致 | PASS |
| T7 `test_t7_verified_directive_and_synthetic_constraint_keep_distinct_provenance` | `verified-directive` 与 `synthetic-offline` 来源明确区分 | PASS |
| T7 `test_pose_heading_makes_direction_relative` | 参考航向变化会改变方向约束对应的首段航向 | PASS |

行为摘要（实际运行）：

```text
base: cand-NAV17-SUMMARY-02 [('S>A>A2>M>T', 35.0), ('S>B>M>T', 34.0)]
LEFT:    selected cand-...-02；S>A>A2>M>T 因 navigation-direction-mismatch 被拒
STRAIGHT: selected cand-...-01；S>B>M>T 因 navigation-direction-mismatch 被拒
RIGHT:   constraint-conflict；selected=None
LTM + STRAIGHT: selected cand-...-01；北向记忆 ltm_applications 为空，
                忽略原因包含 route-mismatch 与 candidate-infeasible
```

## 7. 回归结果

### NAV-17 + NAV-16

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q \
  tests/vln/test_planner_bridge.py \
  tests/vln/test_planning_ltm_planner.py \
  tests/vln/test_planning_ltm_ltm.py \
  tests/integration/test_planning_ltm_offline.py
```

结果：**36 passed，exit 0**。

### NAV-15 相关契约/解析/STM 回归

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q \
  tests/vln/test_visual_decision.py \
  tests/vln/test_nav_adapter.py \
  tests/vln/test_stm.py \
  tests/vln/test_visual_loop_inputs.py \
  tests/integration/test_vln_nav_15.py
```

结果：**238 passed, 1 skipped，exit 0**。

跳过项为 NAV-15 opt-in 真实模型测试（`VLN_NAV15_REAL` 未设置）；本任务未启动模型服务。

### 完整测试套件

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q
```

实际结果：

```text
2 failed, 851 passed, 123 skipped in 4.15s
exit status 1
```

失败项：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

当前实际原因：两个测试期望 `images/` 中有 4 张 PNG，而当前工作区实际有 12 张未跟踪 PNG。本次未修改 `images/`、这两个测试或任何无关文件。

## 8. 已知限制

- 方向语义是“首段拓扑航向与 `reference_heading + DIRECTION_HEADING_DELTA` 在容差内一致”的声明性桥接约定；不是完整转向指令解析，也不是车辆动力学。
- 参考航向由调用方 `VehiclePose` 提供；NAV-15 中的 pose 是测试/仿真约定。桥接层不做定位，不声称 pose 真实。
- 拓扑是离散合成图；没有连续几何、曲率、最小转弯半径、车身碰撞 footprint、动态障碍或时变交通。
- 方向约束目前只有硬约束模式；没有软方向偏好模式。
- `LEFT` / `RIGHT` / `STRAIGHT` 之外的模型方向值不会被桥接层翻译或猜测。
- `AgentIntent v1` 无法单独驱动方向约束；必须使用已验证 `NavigationDirective`（或显式合成约束）。
- 未接入生产导航执行链、Host、Kernel 或车辆控制器；未验证真实视觉导航、真实轨迹安全或真实泊车。
- 未做真实模型调用；所有方向测试均使用合成约束或冻结离线文本。

## 9. 最终状态

**已实现**

- `NavigationConstraint` 桥接契约与来源标记。
- 已验证 directive -> 硬方向约束的确定性转换。
- `AgentIntent` 不足以推导方向的显式失败结果。
- `plan_with_navigation_constraint` 复用 NAV-16 规划与选择。
- 方向硬约束、场景硬约束、基础代价、LTM 的明确优先级。
- 冲突、无可行路线、无候选、无效输入的显式状态与异常。

**已测试**

- T1–T7：10 项测试全部通过。
- NAV-17 + NAV-16：36 passed。
- NAV-15 相关契约/解析/STM：238 passed，1 skipped。
- 完整套件：851 passed，123 skipped，2 个既有图片数量失败。

**未实现 / 未集成**

- 生产导航执行链接入。
- 真实 Host/Kernel 授权执行。
- 真实车辆控制。
- 运动学、碰撞、动态避障。
- 软方向偏好模式。
- 真实定位来源。

**未验证**

- 真实视觉导航。
- 真实车辆轨迹安全。
- 真实泊车或物理到达。
- 合成拓扑之外的场景与方向语义。
