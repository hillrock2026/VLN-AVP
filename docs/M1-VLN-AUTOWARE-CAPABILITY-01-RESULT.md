# M1-VLN-AUTOWARE-CAPABILITY-01-RESULT

- 执行日期：2026-10-27
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 结论：**最小 Autoware capability 契约、Adapter、Mock 和真实 Kernel Host 集成测试完成。**
- 边界：**没有安装 Autoware/ROS 2，没有连接 CARLA，没有车辆运动，没有真实轨迹跟踪。**

---

## 1. 实际修改

| 文件 | 修改原因 |
|---|---|
| `runtime_host/autoware_adapter.h`（新增） | 定义 `autoware.follow_trajectory` 的请求/结果结构、抽象 backend、Adapter 边界 |
| `runtime_host/autoware_adapter.cpp`（新增） | 契约校验、结构化错误、状态历史、mock backend、异常/超时处理 |
| `runtime_host/kernel_host.cpp` | 在现有 Runtime 上注册 `autoware.follow_trajectory`；不改变既有授权/提交/观察路径 |
| `runtime_host/CMakeLists.txt` | 将 `autoware_adapter.cpp` 编入现有 `kernel_host` target |
| `tests/integration/test_autoware_capability.py`（新增） | 通过真实 Kernel Host 的契约、授权入口、失败/超时/停止/重复请求测试 |

**未修改** `Agent-Kernel/`、独立 sibling clone、`pyproject.toml` 或 CARLA/Taichu 配置。工作区中原有的 `runtime_host/README.md`、`kernel_host.cpp`、`pyproject.toml`、`src/vln/stm.py`、`src/vln/vlm/nav_prompt.py`、`tests/vln/test_stm.py` 修改均保留；本任务未回滚或清理它们。

---

## 2. Capability 与调用入口

- **能力名：** `autoware.follow_trajectory`
- **Provider 标签：** `vln.autoware.mock`
- **注册位置：** `runtime_host/kernel_host.cpp` 的 `ExecuteViaKernel()`，与 `test.echo`、`parking.move` 使用同一个 `ak::runtime::Runtime`。
- **调用链：**

```text
HostClient / IPC v1
  -> kernel_host ValidateRequest
  -> IssueRuntimeExecutionAuthority(Runtime&)
  -> Port().Submit / Observe
  -> Runtime::Run
  -> registered autoware.follow_trajectory invoker
  -> AutowareFollowTrajectoryAdapter
  -> MockFollowTrajectoryBackend
  -> structured output JSON
```

没有新的 registry、权限系统、事件总线或后台任务系统。

---

## 3. 请求契约

顶层字段（缺失/未知字段 fail-closed）：

```json
{
  "contract_version": "1",
  "task_id": "task-aw-1",
  "operation": "execute",
  "trajectory": {
    "frame_id": "map",
    "points": [
      {
        "x": 0.0,
        "y": 0.0,
        "heading_rad": 0.0,
        "speed_mps": 0.5,
        "timestamp_s": 0.0
      },
      {
        "x": 1.0,
        "y": 0.0,
        "heading_rad": 0.0,
        "speed_mps": 0.5,
        "timestamp_s": 1.0
      }
    ]
  },
  "vehicle_state": {
    "frame_id": "map",
    "x": 0.0,
    "y": 0.0,
    "heading_rad": 0.0,
    "speed_mps": 0.0
  },
  "timeout_s": 5.0,
  "mock_mode": "complete"
}
```

- 单位：位置米、航向弧度 `[-pi, pi]`、速度 m/s、时间秒。
- 时间：每点 `timestamp_s` 非负且严格递增；轨迹时长不得超过 `timeout_s`。
- 轨迹点：最少 2 点、最多 **256 点**；`speed_mps` 在 `[0, 30]`。
- `trajectory.frame_id` 必须与 `vehicle_state.frame_id` 一致。
- `timeout_s` 在 `(0, 30]`。
- `mock_mode` 可选：`complete`、`fail`、`timeout`、`exception`；仅用于 mock 后端。
- `operation` 只支持 `execute`；`stop`/`cancel` 返回明确的 `unsupported_operation`，不伪造停止成功。
- 不信任 payload 中自行声明的身份/权限；额外字段（例如 `authorized`）被 `unknown_field` 拒绝。

---

## 4. 响应契约

Adapter 返回紧凑 JSON，字段稳定：

```json
{
  "output_version": "1",
  "state": "completed",
  "accepted": true,
  "task_id": "task-aw-1",
  "request_id": "aw-valid-1",
  "reason_code": "mock_completed",
  "diagnostics": "mock backend completed; no real Autoware/ROS 2/vehicle/CARLA execution",
  "state_history": ["accepted", "running", "completed"],
  "backend_called": true,
  "execution_mode": "mock",
  "mock": true,
  "execution": {
    "mock": true,
    "points_executed": 2,
    "trajectory_duration_s": 1.0,
    "tracking_error_m": 0.0
  }
}
```

- `state` 终态：`rejected` / `completed` / `failed`；`accepted` 与 `running` 在 `state_history` 中。
- `accepted=true` 只表示请求通过 Adapter 校验并进入后端，不代表车辆运动。
- `state="completed"` 只由 mock backend 的 `complete` 模式产生；`mock=true`、`execution_mode="mock"` 和 diagnostics 明确标记为模拟。
- 后端失败、超时、异常返回 `state="failed"`，并带稳定 `reason_code`；不会伪装成 `completed`。
- `stop`/`cancel` 返回 `state="rejected"`、`reason_code="unsupported_operation"`、`backend_called=false`。
- **Kernel Host 的 `execution_status` 是 Kernel invocation 状态，不是 Autoware 执行状态。** 对拒绝/后端失败，Host 仍可能显示 `execution_status="completed"`，因为 capability invoker 正常返回了结构化结果；真实 Autoware/任务状态必须读取 `output["state"]`。本报告和测试对此作了明确区分。

---

## 5. 现有 Kernel 机制复用

| 机制 | 复用方式 |
|---|---|
| Capability 注册 | `Runtime::RegisterCapability`，与既有 `test.echo`/`parking.move` 相同 |
| 授权 | Host 仍通过 `IssueRuntimeExecutionAuthority` 获取 port |
| 提交/观察 | `Port().Submit` / `Port().Observe` |
| 执行 | `Runtime::Run` → registered invoker |
| 结果 | Host 从 `Runtime::GetInvocationResult` 读取 `ExecutionResult` 并映射 `execution_status` |
| 错误 | 现有 IPC envelope/error 码；Adapter 的结构化拒绝在 `output.state` 中 |
| 执行生命周期 | 同步 invoker；无新增异步任务系统 |

没有 `Agent-Kernel` 源码改动；没有第二套 registry/权限系统。

---

## 6. Mock / Adapter 实现

- `FollowTrajectoryAdapter`：解析 JSON、校验契约、构造 `FollowTrajectoryRequest`、调用 `FollowTrajectoryBackend`、转换结果为稳定 JSON。
- `MockFollowTrajectoryBackend`：
  - `complete`：`completed` + `mock_completed`，`points_executed`、`trajectory_duration_s`、`tracking_error_m=0.0`；
  - `fail`：`failed` + `mock_backend_failed`；
  - `timeout`：`failed` + `timeout`，携带 `timeout_s`；
  - `exception`：抛出模拟异常，Adapter 转为 `failed` + `backend_exception`。
- 所有结果都有 `mock=true` / `execution_mode="mock"`；不冒充真实 Autoware。

---

## 7. 实际测试命令与结果

### 构建

```bash
cmake -S runtime_host \
  -B /home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build \
  -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DAGENT_KERNEL_SOURCE_DIR=/home/gaosong/workspace/Agentic_Program/VLN-AVP/Agent-Kernel \
  -DNLOHMANN_JSON_INCLUDE_DIR=/home/gaosong/anaconda3/include
cmake --build /home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build \
  --target kernel_host -j 4
```

构建成功；宿主二进制：

```text
/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host
```

### 新 Autoware integration tests

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host \
python -m pytest -q tests/integration/test_autoware_capability.py
```

结果：

```text
28 passed
```

覆盖：合法请求、契约版本、缺失字段、未知字段、空/单点轨迹、257 点上限、非单调时间、非法/过大速度、非法航向、非有限值、frame mismatch、timeout 范围、轨迹超时、mock fail/timeout/exception、stop/cancel、未知 capability、空 payload、重复 request_id。

### 原有 Host 回归

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host \
python -m pytest -q tests/integration/test_autoware_capability.py tests/integration/test_kernel_host.py
```

结果：

```text
77 passed
```

### 全 integration

```bash
VLN_KERNEL_HOST_EXE=/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host \
python -m pytest -q tests/integration
```

结果：

```text
151 passed, 79 skipped
```

### 全 tests/vln

```text
1045 passed, 3 skipped, 2 failed
```

2 个失败是仓库既有 `images/` 数量断言（实际 12，期望 4），与本任务无关。

---

## 8. 关键失败/边界证据

- **非法输入**：`state="rejected"`、`accepted=false`、`backend_called=false`、`state_history=["rejected"]`；不调用 backend。
- **backend fail**：`state="failed"`、`reason_code="mock_backend_failed"`、`accepted=true`、`backend_called=true`；Host invocation 仍为 `execution_status="completed"`，但 `output.state != completed`。
- **backend timeout**：`state="failed"`、`reason_code="timeout"`、`execution.timeout_s`；不是完成。
- **backend exception**：`state="failed"`、`reason_code="backend_exception"`；不是完成。
- **stop/cancel**：`state="rejected"`、`reason_code="unsupported_operation"`、`backend_called=false`；不声称停止成功。
- **未知 capability / 空 payload**：Host 在执行前拒绝（`capability-not-found` / `invalid-field`），不进入 Adapter。
- **重复 request_id**：当前 Host 没有幂等存储；两次相同 request_id 均进入 Adapter 并执行 mock。测试明确记录该边界，没有虚构 exactly-once。
- **授权**：IPC v1 没有外部 per-caller token/role/expiry 机制；Host 是唯一入口，Adapter 不能绕过 `IssueRuntimeExecutionAuthority` 被调用。没有新增第二套权限系统。payload 中伪造 `authorized` 字段会被 `unknown_field` 拒绝。

---

## 9. 未解决限制与风险

1. **没有真实 Autoware/ROS 2 后端**：当前只有 mock；未验证任何 ROS 2 topic/service/action、车辆接口、轨迹跟踪或时间同步。
2. **同步调用**：Host 的 invoker 是同步的；没有外部 running 状态、取消、停止或异步任务查询。`stop`/`cancel` 明确不支持。
3. **超时是 mock 语义**：Adapter 校验 `timeout_s` 并在 mock `timeout` 模式返回失败；Host 本身没有 wall-clock 执行超时。
4. **Host execution_status 与 Autoware state 不同**：Host 的 `execution_status` 表示 Kernel invocation 结果；Autoware/mock 终态在 `output.state`。消费方必须读取 output。
5. **点数量上限 256**：受现有 IPC 64 KiB 请求行限制；1000 点轨迹会在 envelope 层被拒绝。这是当前接口约束。
6. **无幂等/去重**：重复 request_id 会重复执行；无 exactly-once 保证。
7. **无 per-caller 授权/过期/重放保护**：现有 Host 只在进程内使用 Runtime 授权工厂；没有外部调用者身份或 token 机制。
8. **契约尚未与真实 Autoware 版本对齐**：未编造 ROS 2 消息类型；真实后端需要单独定义传输和消息映射。

---

## 10. 最终 Git 状态

- 本任务新增：
  - `runtime_host/autoware_adapter.h`
  - `runtime_host/autoware_adapter.cpp`
  - `tests/integration/test_autoware_capability.py`
  - `docs/M1-VLN-AUTOWARE-CAPABILITY-01-RESULT.md`
- 本任务修改：
  - `runtime_host/kernel_host.cpp`（注册新 capability）
  - `runtime_host/CMakeLists.txt`（编入新源文件）
- 未修改 `Agent-Kernel/`、独立 sibling clone、CARLA/Taichu 服务或 `pyproject.toml`。
- 未 commit / push。
- 工作区原有的其他修改与未跟踪文件均保留。

**最终结论：** 最小 capability 接入、Adapter 契约、mock 后端和真实 Kernel Host 授权/调用/结果路径已验证；真实 Autoware、ROS 2、CARLA 联调与车辆运动**未验证**。
