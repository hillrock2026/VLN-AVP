# M1-VLN-AUTOWARE-CAPABILITY-01-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-AUTOWARE-CAPABILITY-01-EXEC` 实施结果
- 评审方式：只读源码检查 + Git 状态/mtime 核验 + 离线安全复跑集成测试
- 实施报告：`docs/M1-VLN-AUTOWARE-CAPABILITY-01-RESULT.md`

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

最小 Autoware capability 接入基础成立：`autoware.follow_trajectory` 注册在既有
Agent-Kernel Runtime 上，经既有授权工厂与 Submit/Observe 路径调用；契约 fail-closed
校验、结构化失败语义、mock 明确标记均经源码确认并通过真实 Kernel Host 二进制的
集成测试复现。报告中全部关键主张与实际证据一致，无发现伪装成功、绕过授权或
第二套权限/注册基础设施。非阻塞限制见 §6。

## 2. 实际核验的 HEAD、文件与证据来源

- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（main，与报告一致）。
- 本任务文件（mtime 集中于 2026-10-27 10:01–10:03）：
  - `runtime_host/autoware_adapter.h`（92 行，新增）
  - `runtime_host/autoware_adapter.cpp`（466 行，新增）
  - `runtime_host/kernel_host.cpp`（注册新 capability）
  - `runtime_host/CMakeLists.txt`（diff 仅一行：将 `autoware_adapter.cpp` 编入
    `kernel_host` target，已核对 git diff）
  - `tests/integration/test_autoware_capability.py`（392 行，新增）
- 构建产物：`/home/gaosong/workspace/Agentic_Program/m1-autoware-capability-01-build/kernel_host`
  存在（10-27 10:03，474 KB），构建目录在仓库外。
- `Agent-Kernel/`：`find Agent-Kernel -newermt 2026-10-27` 无任何文件改动，
  未被本任务修改。`pyproject.toml` mtime 为 10-25，未被本任务触碰。
- 测试复现（本机只读执行，通过 stdin/stdout 管道拉起短生命周期 Host 子进程，
  不触碰 CARLA/Taichu/常驻 Kernel Host 服务，不产生车辆运动）：
  - `tests/integration/test_autoware_capability.py`：**28 passed**（0.13 s）
  - `+ tests/integration/test_kernel_host.py`：**77 passed**（0.32 s）
  - 全 `tests/integration`：**151 passed, 79 skipped**（5.72 s）
  - 全 `tests/vln`：**2 failed, 1045 passed, 3 skipped**（9.45 s）；2 个失败仍是
    既有 `images/` 数量断言（实际 12 张、期望 4 张：
    `test_image_input.py::test_existing_repository_image_summary`、
    `test_server_client.py::test_the_four_repository_images_are_all_loadable`），
    与本任务无关。
  - 四组数字与实施报告 §7 逐项一致，**全部独立复现**。

**工作区时间线说明（评审发现，不影响裁决）**：05B 评审（10-26 约 21:30）之后、
本任务（10-27 10:01）之前，存在另一个中间任务 `M1-VLN-CARLA-DEMO-01`
（10-26 21:52 – 10-27 00:19，见 `docs/M1-VLN-CARLA-DEMO-01-RESULT.md`），修改了
`src/vln/carla/*` 并使 `tests/vln` 通过数从 989 增至 1045。这些改动不属于
AUTOWARE-CAPABILITY-01；本任务报告 §1 对自身文件范围与"保留原有工作区修改"的
陈述与 mtime 证据相符，无隐瞒。

## 3. 核心成功主张逐项结论

| 主张 | 结论 | 证据 |
|---|---|---|
| 复用既有 Kernel 注册/授权/提交/观察路径 | **源码确认** | `runtime_host/kernel_host.cpp:856-899`：`autoware.follow_trajectory` 与 `test.echo`、`parking.move` 注册在同一个一次性 `ak::runtime::Runtime` 上；`kernel_host.cpp:903-913` 经 `IssueRuntimeExecutionAuthority` → `Port().Submit/Observe` 调用。无新增 registry、权限系统、事件总线或后台任务机制（`autoware_adapter.cpp:4-12` 亦声明且实现吻合）。 |
| 无重复权限/注册系统、无测试专用旁路 | **源码确认** | Adapter 无 IPC 入口、无 main；`RunFollowTrajectory` 仅由注册的 invoker lambda 调用（`kernel_host.cpp:887-899`）。全部测试经 `HostClient` 真实 NDJSON 入口，无直接调用 Adapter 的测试。 |
| 契约 fail-closed 校验 | **源码确认 + 集成测试复现** | `autoware_adapter.cpp:153-310`：未知/缺失顶层字段拒绝（`HasOnlyKeys`/`HasOnlyKeys`+显式 missing 检查，:159-174）；`contract_version` 必须为字符串 `"1"`；每层对象精确键集（:105, :215, :252）；数值必须有限（`is_number`+`isfinite`，:47-49，字符串/布尔被拒）；heading ∈ [-π,π]、speed ∈ [0,30]；点数 2–256；timestamp 非负且严格递增且逐点 ≤ `timeout_s`；`timeout_s ∈ (0,30]`；trajectory 与 vehicle_state 的 `frame_id` 必须一致。16 个参数化拒绝用例 + 畸形 JSON + 缺字段用例全部通过且断言 `backend_called=false`。 |
| 失败不被伪装为成功 | **源码确认 + 集成测试复现** | mock `fail`/`timeout`/`exception` 均 `state="failed"`（`autoware_adapter.cpp:368-390, 438-455`）；异常被捕获并转为 `failed/backend_exception`；测试 `test_backend_non_success_is_not_reported_as_autoware_completed` 显式断言 `execution_status=="completed"`（Kernel invocation）与 `output["state"]=="failed"`（Autoware 侧）并存且区分。 |
| `accepted` ≠ 已执行 | **源码确认** | `accepted=true` 仅表示通过校验进入后端；终态在 `state`，过程在 `state_history`；拒绝时 `state_history=["rejected"]`、`backend_called=false`。 |
| stop/cancel 不伪造成功 | **源码确认 + 集成测试复现** | `operation != "execute"` → `rejected/unsupported_operation`、`backend_called=false`（`autoware_adapter.cpp:196-203`；测试 :327-340）。这是诚实的"能力不支持"声明，而非虚假停止确认。 |
| mock 结果明确标记 | **源码确认 + 集成测试复现** | 所有输出恒含 `mock=true`、`execution_mode="mock"`，diagnostics 注明 "no real Autoware/ROS 2/vehicle/CARLA execution"（`autoware_adapter.cpp:341-353`）。 |
| Host `execution_status` 与 Autoware 状态区分 | **源码确认 + 集成测试复现** | `kernel_host.cpp:824-838, 917-922` 的 `execution_status` 是 Kernel invocation 状态；报告 §4 明确要求消费方读 `output["state"]`，测试断言了二者差异。 |
| 未知 capability / 空 payload 在 Adapter 前拒绝 | **集成测试复现** | `CAPABILITY_NOT_FOUND`（Runtime Submit 阶段，映射于 `kernel_host.cpp:840-853`）与 `INVALID_FIELD`（`kernel_host.cpp:802-815` payload 非空校验）。 |
| 重复 request_id 边界如实记录 | **集成测试复现** | `test_duplicate_request_id_is_not_deduplicated`：两次同 id 均执行，未虚构 exactly-once；与一次性 Runtime 的实际语义一致。 |
| 未虚构 ROS 2 消息/topic/service | **源码确认** | 契约与代码中不引用任何 ROS 2 topic、service、action 或消息类型；后端是纯 C++ 抽象接口 `FollowTrajectoryBackend`（`autoware_adapter.h:67-72`），为真实后端留出边界。 |
| 报告限制条款与代码相符 | **确认** | §9 各条（无真实后端、同步调用、mock 超时语义、status 区分、64 KiB 行限制、无幂等、无 per-caller 授权、契约未对齐真实 Autoware）均与源码一致；64 KiB 行限制确在 `kernel_host.cpp:971` 与 `src/vln/ipc/envelope.py:37`。 |

## 4. 关键源码位置与测试证据索引

- 注册与授权路径：`runtime_host/kernel_host.cpp:856-923`
- 契约校验：`runtime_host/autoware_adapter.cpp:100-310`
- 状态机与 mock 后端：`runtime_host/autoware_adapter.cpp:360-457`
- 输出构造（mock 标记）：`runtime_host/autoware_adapter.cpp:324-358`
- 构建：`runtime_host/CMakeLists.txt:64`
- 集成测试（真实 Host 入口 → Adapter → mock 全链路）：
  `tests/integration/test_autoware_capability.py`（28 用例，已复现通过）

证据等级说明：以上为**源码确认**与**集成测试通过（真实二进制、真实授权路径、
mock 后端）**、**Mock 验证通过**的组合。本评审未运行任何需要 CARLA/Taichu/真实
ROS 2 的测试（79 skipped 中包含此类环境依赖用例，跳过行为正常）。

## 5. 授权、超时、取消与错误处理评估

- **授权**：IPC v1 下 Host 是唯一入口；capability 仅经
  `IssueRuntimeExecutionAuthority` 签发的 port 可达；payload 内伪造 `authorized`
  字段被 `unknown_field` 拒绝（测试覆盖）。无外部 per-caller token/过期/重放
  机制——这是**继承的既有架构边界**（报告 §9.7 已披露），本任务未扩大也未被
  要求解决。
- **超时**：`timeout_s` 是契约参数 + mock 语义（校验轨迹时长并驱动 mock timeout
  模式）；Host/Adapter 层无 wall-clock 执行超时，同步 invoker 若遇真实挂起后端
  将阻塞。报告 §9.3 已如实披露；接入真实后端前必须补上。
- **取消/停止**：`stop`/`cancel` 显式 `unsupported_operation`，不修改状态、不
  假装已停止。符合"不支持就明说"的安全降级要求。
- **错误处理**：后端异常被捕获为结构化 `failed/backend_exception`；未知异常
  亦有 catch-all（`autoware_adapter.cpp:447-455`）；非法输入不触后端
  （`backend_called=false` 有测试断言）。未发现把后端失败转换为成功的路径。
- **并发/重复**：Adapter 无跨调用共享状态，每次 invocation 独立构造
  （`RunFollowTrajectory`）；一次性 Runtime 使重复 request_id 天然重复执行，
  已作为边界披露并测试。

## 6. 必须修复的问题与非阻塞事项

**必须修复：无。**

非阻塞事项（建议随验收记录留痕，前三项应在真实后端接入前解决）：

1. **`vehicle_state` 为调用方自报**：Adapter 仅校验其形状/范围/坐标系一致，
   mock 后端不使用它。报告 §9 未显式列出"自报车辆状态未经可信来源交叉核验"
   这一点（仅隐含在 §9.1）。接入真实后端时必须改为可信状态源或交叉校验，
   否则不一致的规划可能被接受。
2. **无 wall-clock 执行超时**（报告 §9.3）：真实后端挂起会阻塞同步 invocation。
3. **无幂等/去重**（报告 §9.6）：重复 request_id 会重复执行；真实后端接入前
   需评估重复轨迹提交的后果。
4. **次要**：`x/y` 无空间包络约束、`frame_id` 为任意非空字符串（无枚举）——
   最小契约下可接受，与 ROS 2 TF 对齐时需收紧定义；超大轨迹在 envelope 层
   被拒（64 KiB 行限制）这一行为没有专门测试用例（既有 host 行限制测试覆盖
   一般情况）。

## 7. 报告真实性与证据完整性判断

- 报告 §1/§10 的文件清单、§7 的四组测试数字、§3/§4/§8 的行为描述与实际
  源码和本机复现**全部一致**，未发现夸大或虚构。
- 报告对"mock ≠ 真实 Autoware"、"Host execution_status ≠ Autoware 状态"、
  "无幂等"、"无外部授权"等边界的披露诚实且与代码吻合。
- 工作区中存在中间任务（CARLA-DEMO-01）的交叉未提交改动，本任务报告对自身
  范围的界定经 mtime 与内容核对无误。

## 8. 未验证声明

以下内容**未被本任务验证，也不能从本评审或 mock 测试推断**：

- 真实 Autoware / ROS 2 的任何 topic、service、action、消息映射或时间同步；
- 真实轨迹跟踪、车辆运动或 CARLA 联调；
- 生产部署安全性（单执行器小样本 mock 集成不构成任何安全认证）。

**结论：接受 `M1-VLN-AUTOWARE-CAPABILITY-01`（ACCEPTED_WITH_NOTES）。**
