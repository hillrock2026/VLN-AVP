# M1-VLN-NAV-19-RESULT — 规划结果到授权执行的最小闭环

## 1. 结论

已实现并验证：

```
NAV-18 选中路线
  -> 下一拓扑节点 + 显式 VehiclePose
  -> AgentIntent v1
  -> build_request
  -> 真实 HostClient -> kernel_host -> Agent-Kernel Runtime
  -> parking.move simulation stub
  -> 真实 Response
  -> ResponseFeedbackEncoder 反馈文本
```

真实 Host/Agent-Kernel 路径已用现有二进制执行成功。`stub_completed` 仅代表仿真执行完成，**不代表车辆移动、到达或泊车**。

## 2. 新增/修改文件

| 文件 | 用途 |
|---|---|
| `src/vln/nav/route_execution.py` | 路线→AgentIntent 薄适配、Host 执行、反馈编码、CLI |
| `src/vln/nav/errors.py` | 新增 `RouteIntentMappingError` |
| `src/vln/nav/__init__.py` | 导出新增错误类型 |
| `tests/vln/test_route_execution.py` | 16 项转换/失败边界/执行分类测试 |
| `tests/integration/test_nav19_host_execution.py` | 2 项真实 kernel_host 集成测试 |
| `docs/M1-VLN-NAV-19-RESULT.md` | 本记录 |

未修改 AgentIntent v1 契约、NAV-15/16/17/18 主逻辑、生产 Host/Kernel、Runtime Host 二进制或 `Agent-Kernel/`。未提交或推送 Git。

## 3. 目标坐标映射规则

- 目标来自 **NAV-18 实际选中的候选路线**：取 `candidate.node_ids[1]`，即起点后的第一个下一节点。
- `target.x/y` 直接取该拓扑节点的显式 `x/y`：
  - 坐标系标记为 `synthetic-topology-local`；
  - 来源标记为 `synthetic-simulation`；
  - 不把节点 ID 当坐标，也不宣称真实定位。
- `target.heading = atan2(next.y - pose.y, next.x - pose.x)`，即从显式 `VehiclePose` 位置指向下一节点的绝对方位角。
- 同时记录 `turn_delta_rad = normalize(target.heading - pose.heading)`，显式使用调用方航向。
- 若位姿与下一节点重合、目标节点缺失、场景/路线不匹配或规划未选中路线，映射失败关闭，不生成意图、不调用 Host。

实际映射示例：

| 方向 | 选中路线 | 下一节点 | 目标 |
|---|---|---|---|
| STRAIGHT | `S>A>A2>M>T` | `A` | `x=5.0, y=0.0, heading=0.0` |
| LEFT | `S>B>M>T` | `B` | `x=0.0, y=10.0, heading=1.5707963...` |

## 4. AgentIntent 与 Host 调用路径

```python
Target(x=next.x, y=next.y, heading=bearing)
  -> AgentIntent(intent_id=..., target=...)
  -> vln.client.build_request(intent, request_id=...)
  -> HostClient.send(request)
```

- `AgentIntent v1` 由其权威构造函数校验，未增加字段。
- 未把 `NavigationDirective.direction` 直接当作最终目标航向。
- 未从 `AgentIntent v1` 反推方向。
- 未绕过 Agent-Kernel 直接调用 stub。
- 未自动重试不确定请求。

## 5. 真实 Host 执行结果

- 二进制：`/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`
- SHA-256：`c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`
- 未重建、未替换该二进制。

真实集成测试结果：**2 passed**。

成功场景（STRAIGHT）：

- 请求：`capability_id=parking.move`，`request_id=nav19-real-req-straight`
- Response：`host_kind=kernel`、`accepted=true`、`submission_status=completed`、`observation_status=success`、`execution_status=completed`、`ok=true`
- Stub 输出：`status=stub_completed`、`execution_mode=simulation`、`action=parking.move`、目标回显 `(5.0, 0.0, 0.0)`
- 反馈：`ResponseFeedbackEncoder` 成功编码真实 Response，包含 `request_id`、`host_kind`、`ok`、`output`，`truncated={}`

失败场景（真实 Host 拒绝未注册 `parking.stop`）：

- `status=execution-failed`
- `submission_status=failed`、`observation_status=failure`、`error.code=capability-not-found`
- 反馈仍成功编码，但 `ok=false`，未伪装成功。

## 6. 运行入口

```bash
cd /home/gaosong/Agentic_Program/VLN-AVP
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m vln.nav.route_execution --case straight
```

可选 `--case left|straight|conflict|invalid`，以及 `--pose-x/--pose-y/--pose-heading`、`--intent-id`、`--request-id`。

实际退出码：

- `straight`、`left`：0（真实 Host 仿真成功且反馈编码成功）
- `conflict`、`invalid`：1（`planning-failed`，未调用 Host）

输出 JSON 中 `stages` 明确区分：

```json
{
  "nav18_planning_status": "selected",
  "intent_mapping": true,
  "request_built": true,
  "host_called": true,
  "host_response_received": true,
  "host_response_ok": true,
  "stub_simulated_completed": true,
  "feedback_encoded": true,
  "physical_arrival": "unknown"
}
```

`ok` 仅在真实 Kernel Host 返回仿真完成且反馈编码成功时为 `true`。

## 7. 测试结果

```bash
pytest -q tests/vln/test_route_execution.py
# 16 passed, exit 0

VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
pytest -q tests/integration/test_nav19_host_execution.py
# 2 passed, exit 0

pytest -q tests/vln/test_route_execution.py tests/vln/test_offline_e2e.py \
  tests/vln/test_planner_bridge.py tests/vln/test_planning_ltm_planner.py \
  tests/vln/test_planning_ltm_ltm.py tests/integration/test_planning_ltm_offline.py
# 64 passed, exit 0

pytest -q tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py \
  tests/vln/test_stm.py tests/vln/test_visual_loop_inputs.py \
  tests/integration/test_vln_nav_15.py
# 238 passed, 1 skipped, exit 0

pytest -q
# 2 failed, 879 passed, 125 skipped, exit 1
```

完整套件的 2 个失败仍为既有图片数量断言（期望 4 张 PNG，工作区实际 12 张未跟踪 PNG），未修改图片或相关测试。完整套件未设置 `VLN_KERNEL_HOST_EXE`，因此 2 个 NAV-19 真实 Host 测试被跳过；它们已单独在设置环境变量后通过。

## 8. 失败边界覆盖

- 无可行路线 / 无效视觉决策：`planning-failed`，无 AgentIntent、无 Host 调用。
- 映射失败（位姿与下一节点重合等）：`mapping-failed`，无 Host 调用。
- 请求构造失败：`request-failed`，无 Host 调用。
- Host 不可用：`host-unavailable`，无“执行成功”声明。
- 不确定 IPC 结果：`execution-uncertain`，不重试。
- Host 失败响应：`execution-failed`，反馈仍编码，`ok=false`。
- 反馈编码失败：执行状态保留，但 `feedback_encoded=false`、`ok=false`。
- 成功响应目标回显不匹配：`execution-uncertain`，不声明成功。

## 9. 限制与未验证

- 目标坐标和 `VehiclePose` 都是合成仿真数据，不是真实定位。
- `parking.move` 仍是 simulation stub；未发生真实车辆运动、到达或泊车。
- 本次输入是 NAV-15 冻结回放 + 合成拓扑，不是新的真实模型推理。
- Host 二进制是本机既有构建，测试通过环境变量启用；未重建或替换。
- 未接入生产 IPC/授权链以外的编排，未修改 Agent-Kernel 并发/生命周期。
- 未验证真实泊车、真实轨迹安全或物理到达。
