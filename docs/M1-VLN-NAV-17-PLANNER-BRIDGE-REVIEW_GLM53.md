# M1-VLN-NAV-17-PLANNER-BRIDGE-REVIEW — GLM-5.3 独立实施后评审

评审对象：`NAV-17-PLANNER-BRIDGE`（DeepSeek 实施，报告 `docs/M1-VLN-NAV-17-PLANNER-BRIDGE-RESULT.md`）。

评审方式：只读源码核验（桥接模块全文、NAV-16 挂接点改动、上游契约、10 项测试全文）+ 独立测试执行（四组命令全部复现）+ 场景几何/代价手工对账。未修改任何生产代码、测试、图片、配置或文档；未执行 Git 写操作；未运行模型/Host/车辆。本评审报告是本次评审唯一新建文件。

## 1. 最终裁决

**`ACCEPTED`**

依据：五个评审问题全部有直接源码与独立复现测试证据——方向约束经 `plan(extra_hard_constraint=constraint.violations)` 真实进入 NAV-16 硬约束阶段且先于代价与 LTM（selector.py:234-254 结构性保证）；四种失败状态清晰且失败关闭；桥接只做分类不做重排；`extra_hard_constraint=None` 默认保持 NAV-16 原行为（全部既有 NAV-16 测试在合并运行中通过）；10 项桥接测试驱动真实实现、断言实质行为，四组测试数字与报告逐一吻合。未发现实质性阻断缺陷。两条 NOTE 级观察见第 4 节。

## 2. 实际检查的文件与测试命令

源码：`src/vln/nav/planner_bridge.py`（全文 565 行）、`src/vln/nav/errors.py`、`src/vln/nav/__init__.py`、`src/vln/planning_ltm/models.py`、`src/vln/planning_ltm/selector.py`；局部只读核对 `src/vln/nav/visual_decision.py`、`src/vln/nav/adapter.py`（`DIRECTION_HEADING_DELTA`、`VehiclePose`）、`src/vln/intent/agent_intent.py`（v1 字段、`normalize_heading`）；测试 `tests/vln/test_planner_bridge.py`（全文）。

工作区：HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`；任务窗口（2026-10-18 00:02–00:04）实际修改的文件与报告清单完全一致（`planner_bridge.py`、`nav/errors.py`、`nav/__init__.py`、`planning_ltm/models.py`、`planning_ltm/selector.py`、测试、报告）；`adapter.py`、`visual_decision.py`、planning_ltm 其余文件、`pyproject.toml` 均在窗口外未被触碰。

## 3. 七组验收点逐项结论

### A. 桥接契约与来源真实性 — 通过

- `NavigationDirective` 来自真实 `verify_visual_decision`（`visual_decision.py`），字段 `direction/position/identified_as/evidence` 与报告一致；批准方向 `LEFT/RIGHT/STRAIGHT`。
- `constraint_from_directive` 只接受 `NavigationDirective` + `VehiclePose`（planner_bridge.py:314-323，类型不符即 `NavigationConstraintError`）；pose 由调用方提供，桥接不做定位。
- `source` 为封闭枚举 `{verified-directive, synthetic-offline}`，构造期校验，未标记来源被拒（测试 T6 "manual-unmarked" 用例）。
- `constraint_from_agent_intent`：非 `AgentIntent` → `invalid`；真实 `AgentIntent v1` → `insufficient`（planner_bridge.py:359-392）；测试实际断言 `intent.to_object()` 字段集恰为 `{contract_version, intent_id, action, target}`，证实 v1 无方向字段、不猜测。
- 无将离线合成约束冒充实时模型输出的情况：测试 docstring 与报告均显式声明 `verified-directive` 测试样本来自冻结文本经真实解析/校验器，非实时模型。
- NOTE-1（见第 4 节）：`NavigationConstraint` 数据类可直接以 `source="verified-directive"` 构造而无需出示 directive——来源是封闭枚举标签 + 工厂约定，不是能力级凭证；在本离线任务契约内可接受。

### B. 方向硬约束数学与语义 — 通过

- 目标航向 `required_heading = normalize_heading(reference_heading + DIRECTION_HEADING_DELTA[direction])`（planner_bridge.py:172-176）；`DIRECTION_HEADING_DELTA` 与 NAV-15 适配器同一字典：`LEFT=+π/2、RIGHT=-π/2、STRAIGHT=0`（adapter.py:78-84）。
- 首段航向 = 前两个拓扑节点 `atan2`（planner_bridge.py:182-196）；角差 `abs((a-b+π) % 2π - π)` 归一到 `[0,π]`（:125-126），跨 ±π 边界正确。
- `satisfies`：`angular_error <= tolerance_rad + 1e-12`（:203-204）——闭区间含微小浮点余量，与报告 `<=` 语义一致。
- `tolerance_rad` 闭区间外校验：`(0, π/2)` 开区间，`≤0` 或 `≥π/2` 拒绝（:161-164）；测试 T6 断言 `π/2` 本身被拒。默认 45°（`DEFAULT_TOLERANCE_DEG`）。
- NaN/无穷经 `_require_finite` 拒绝；`reference_heading` 构造期归一（`normalize_heading` → `[-π,π)`，agent_intent.py:102-109）。
- 相对性测试 `test_pose_heading_makes_direction_relative`：pose 航向 −90° 时 LEFT 指向正东，东向路线满足、北向被拒——公式真实生效而非恒定绝对方向。

### C. 硬约束执行顺序 — 通过

selector.py:234-254：每候选先 `check_hard_constraints`（场景），再 `extra_hard_constraint(scene, candidate)`（含返回类型校验），合并后 `if violations: CandidateEvaluation(violations, cost=None); continue`——**代价计算（:256）与 LTM（:257-262）位于 `continue` 之后，对任何违规候选（含方向违规）结构性跳过**。`CandidateEvaluation` 构造不变量强制违规者 `cost=None`（models.py:696-704）；`_choose` 只在可行集合中取 min。T1/T2 断言违规候选 `feasible is False`、`cost is None`、违规码 `navigation-direction-mismatch` 在拒绝原因中。不存在"返回违规信息仍被成本/LTM 选中"的路径。

### D. 无路可走时的失败关闭 — 通过

`plan_with_navigation_constraint`（planner_bridge.py:468-564）四态分类互斥且与嵌套结果一致：无候选 → `NO_CANDIDATES`；有候选但无满足方向者 → `CONSTRAINT_CONFLICT`（`constraint_conflict=True`）；满足方向但均被场景约束拒绝（选中为 None）→ `NO_FEASIBLE_ROUTE`；否则 `SELECTED`。`NavigationPlanningResult` 构造期不变量（:407-436）双向校验：选中者必须 ∈ satisfying 否则抛错、`constraint_conflict` 必须匹配状态。T3 独立验证冲突态：`selected=None`、嵌套 planning 全部不可行且 `cost=None`。无放宽、无回退、无伪造。

### E. LTM 与成本排序 — 通过

- LTM 应用点在选择器 `continue` 之后，只触达通过全部硬约束（场景+方向）的候选（C 项证据同源）。
- T5：对北向路线的 `PREFER` 置信度 1.0 记忆，在无方向约束时保持北向选择；加 STRAIGHT 约束后北向不可行、`ltm_applications == ()`、忽略原因含 `candidate-infeasible`、applied_memories 中无该候选——LTM 无法复活违规路线。
- T4：两条均满足 LEFT 的路线由 NAV-16 按 32.0 vs 34.0 排序，桥接结果与 base 选择相同——桥接未复制/替代搜索、成本或排序（`plan_with_navigation_constraint` 只调用 `plan(...)` 并分类，planner_bridge.py:499-507）。

### F. NAV-16 向后兼容性 — 通过

- `extra_hard_constraint` 默认 `None`（selector.py:187-190）；为 `None` 时逐候选循环与原实现逐行相同（:236 的 guard 跳过），非 callable 或返回非 tuple/非 `ConstraintViolation` 时显式 `PlanningValidationError`（:206-207, 238-246）。
- `ViolationCode.NAVIGATION_DIRECTION_MISMATCH = "navigation-direction-mismatch"` 为纯新增常量并加入 `ALL`（models.py:589, 604），序列化方式不变。
- 证据：NAV-17+NAV-16 合并 36 passed（含 NAV-16 全部 26 项原测试与离线集成测试），NAV-16 演示确定性不受影响。

### G. 测试充分性与结果真实性 — 通过

10 项测试全部驱动真实桥接与真实 NAV-16 `plan()`（无 planner mock；替身仅限 tmp_path 文件系统）。逐项核对报告表格：T1 LEFT 拒直行选左转、T2 STRAIGHT 改变选择（相对 base）、T3 RIGHT 冲突无回退、T4 多满足路线按 NAV-16 成本、T5 LTM 不复活、T6 八类非法输入逐一 `pytest.raises` + AgentIntent `insufficient`/`invalid`、T7 确定性（`to_dict()` 全等重放，含 LTM）+ 来源区分 + pose 相对性——与报告声称一一对应。场景几何与代价经手工复核：东线 30+2(转向)+3(风险)=35.0、北线 30+4=34.0、多满足场景 32.0/34.0，与报告行为摘要一致。未发现缺失会阻断验收的边界测试；恰好容差边界的直接用例未单列（语义已由代码 `<=+1e-12` 与开区间校验明确，π/2 越界已测）。

## 4. 已发现的阻断问题或非阻断事项

**阻断问题：无。**

- **NOTE-1**（非阻断）：来源标签是封闭枚举 + 工厂约定（`constraint_from_directive`/`synthetic_navigation_constraint`），直接构造 `NavigationConstraint(source="verified-directive")` 无需出示 directive。在"离线原型、来源显式标记"的本任务契约内可接受；若未来接入真实链路需更强来源保证，属后续任务。
- **NOTE-2**（非阻断）：`constraint_from_agent_intent` 接受但未使用 `pose` 参数（planner_bridge.py:360），纯外观性问题。

## 5. 独立运行的测试结果与未运行的测试

| 命令 | 退出码 | 结果 | 与报告比对 |
|---|---|---|---|
| `python -m pytest -q tests/vln/test_planner_bridge.py` | 0 | **10 passed** | 一致 |
| `python -m pytest -q tests/vln/test_planner_bridge.py tests/vln/test_planning_ltm_planner.py tests/vln/test_planning_ltm_ltm.py tests/integration/test_planning_ltm_offline.py` | 0 | **36 passed** | 一致 |
| `python -m pytest -q tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py tests/vln/test_stm.py tests/vln/test_visual_loop_inputs.py tests/integration/test_vln_nav_15.py` | 0 | **238 passed, 1 skipped**（跳过为 NAV-15 真实模型 opt-in 项，未计为通过） | 一致 |
| `python -m pytest -q`（全量） | 1 | **2 failed, 851 passed, 123 skipped** | 一致 |

（环境：`python` 即系统 Python 3.13 + pytest，等效于报告指定的 anaconda 解释器路径；均为离线确定性测试。）

## 6. 完整套件两项失败的证据判断

两项失败独立复现：`tests/vln/test_image_input.py::test_existing_repository_image_summary` 与 `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`，实际断言 `assert len(images) == 4`（test_server_client.py:923），当前 `images/*.png` 独立清点为 12 张。归因**既有、与 NAV-17 无关**，依据：(a) 本评审系列在 NAV-17 之前的 STM-01、NAV-14、NAV-16 评审中已独立观察到完全相同的两处失败（当时 planning_ltm/NAV-17 尚不存在）；(b) 本次任务窗口修改的 7 个文件均不涉及 `images/` 或上述两个测试；(c) mtime 证实任务未触碰 `images/`。记录为已知工作区级问题，不构成 NAV-17 失败，也不要求本次修复。

## 7. 范围声明

本次评审仅针对 NAV-17-PLANNER-BRIDGE 的桥接契约、方向硬约束语义、失败关闭、LTM 优先级、NAV-16 兼容性与测试充分性；对上游模块仅做直接相关的局部只读核实。未扩展到 VLN-AVP 整体架构、NAV-18/后续任务、真实模型推理、生产执行链、Agent-Kernel、车辆控制/运动学/避障或真实泊车验证；未要求实施任何 NAV-17 范围外的功能。
