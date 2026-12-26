# M1-VLN-NAV-18-RESULT — 视觉决策到路线规划离线闭环

## 1. 结论

已新增可运行的离线端到端入口：

```
VisualDecisionInput（冻结回放或合成决策文本）
  -> parse_visual_decision
  -> verify_visual_decision            -> NavigationDirective
  -> constraint_from_directive(+pose)  -> NavigationConstraint
  -> plan_with_navigation_constraint   -> NAV-16 候选/约束/代价/选择
  -> OfflineEndToEndResult（可追溯 JSON）
```

LEFT、STRAIGHT、方向冲突、无效决策四类场景均已通过真实模块调用验证。规划成功仅表示选出符合约束的路线，**未执行路线，未控制车辆，未验证物理到达**。

## 2. 新增/修改文件

| 文件 | 用途 |
|---|---|
| `src/vln/nav/offline_e2e.py` | NAV-18 端到端入口、来源模型、冻结回放、合成拓扑、CLI |
| `tests/vln/test_offline_e2e.py` | 12 项端到端测试 |
| `docs/M1-VLN-NAV-18-RESULT.md` | 本结果记录 |

未修改 `AgentIntent v1`、NAV-15 推理流程、NAV-16 路线算法、NAV-17 桥接契约、生产导航链、Host/Kernel 或 `Agent-Kernel/`。未提交或推送 Git。

## 3. 运行方式

```bash
cd /home/gaosong/Agentic_Program/VLN-AVP
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m vln.nav.offline_e2e
```

可选：

```bash
... -m vln.nav.offline_e2e --case left
... -m vln.nav.offline_e2e --case straight
... -m vln.nav.offline_e2e --case conflict
... -m vln.nav.offline_e2e --case invalid
```

默认 `--case all`，输出确定性 JSON。两次运行的 27844 字节输出逐字节一致。

## 4. 数据来源

| 来源 | 使用方式 |
|---|---|
| `frozen-replay` | 直接复用 `docs/M1-VLN-NAV-15-RAW.jsonl` 中 round 0（LEFT）与 round 1（STRAIGHT）的真实模型原始文本；`source_ref` 标明 round，`model=ZDTaichu5.0-9B`。本次**没有**重新运行模型。 |
| `synthetic` | 合成拓扑（两条路线/仅直行路线）和 malformed 决策文本；`source="synthetic"`。 |
| `live-model` | 枚举中保留，但本任务未使用。 |

`VisualDecisionInput.source` 表示输入文本的真实来源。NAV-17 的 `constraint.source="verified-directive"` 表示它消费了验证器产出的类型；端到端结果同时保留输入来源，因此合成决策不会被描述成真实模型识别。

测试会在 NAV-15 RAW 文件存在时，逐字断言冻结回放文本与其一致；文件缺失时跳过该项。

## 5. 场景验证结果

| 场景 | 输入 | 规划结果 |
|---|---|---|
| LEFT | 冻结 NAV-15 round 0 | LEFT 约束（required +90°）；东向直行路线因 `navigation-direction-mismatch` 被拒；选择北向左转路线，cost 34.0 |
| STRAIGHT | 冻结 NAV-15 round 1 | STRAIGHT 约束（required 0°）；北向路线被拒；选择东向直行路线，cost 35.0。无约束 base 会选择北向 34.0，因此选择确实被视觉决策改变 |
| 冲突 | 冻结 LEFT + 仅直行拓扑 | `constraint-conflict`；`selected_candidate_id=None`；唯一候选因方向不符被拒；无违规回退 |
| 无效输入 | 合成 malformed 文本 | `decision-invalid`；`VisualDecisionParseError`；未建立约束、未进入规划 |

验证失败（如 `Visible: 否`）同样返回 `decision-invalid`，保留解析出的决策但 `directive=None`、`planning=None`。

LTM 场景：记忆强偏好北向路线时，STRAIGHT 约束仍选择东向；北向路线 `ltm_applications=()`，记忆被标记 `candidate-infeasible`。显式 `VehiclePose.heading` 也会改变相对方向结果，未假定航向恒为零。

结果中固定包含：

```json
{
  "planning_only": true,
  "executed": false,
  "physical_arrival": "not-evaluated"
}
```

## 6. 测试结果

```bash
pytest -q tests/vln/test_offline_e2e.py
# 12 passed, exit 0

pytest -q tests/vln/test_offline_e2e.py tests/vln/test_planner_bridge.py \
  tests/vln/test_planning_ltm_planner.py tests/vln/test_planning_ltm_ltm.py \
  tests/integration/test_planning_ltm_offline.py
# 48 passed, exit 0

pytest -q tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py \
  tests/vln/test_stm.py tests/vln/test_visual_loop_inputs.py \
  tests/integration/test_vln_nav_15.py
# 238 passed, 1 skipped, exit 0

pytest -q
# 2 failed, 863 passed, 123 skipped, exit 1
```

完整套件的 2 个失败仍为既有图片数量断言：测试期望 `images/` 有 4 张 PNG，实际有 12 张未跟踪 PNG。本次未修改图片或相关测试。

NAV-15 opt-in 真实模型测试因 `VLN_NAV15_REAL` 未设置而跳过；本任务未启动模型服务。

## 7. 已知限制与下一步

- 本次使用冻结回放，不是新一次真实模型推理。
- `VehiclePose` 为显式传入的合成参考位姿，不代表真实定位。
- 方向约束沿用 NAV-17 的首段航向约定，不是完整车辆动力学或连续轨迹规划。
- 未接入生产 Host/IPC/Agent-Kernel 执行链，未执行路线，未控制车辆。
- 下一步（独立任务）：接入真实定位/感知来源、真实执行反馈和物理到达确认；在此之前不得把本规划结果解释为实际泊车。
