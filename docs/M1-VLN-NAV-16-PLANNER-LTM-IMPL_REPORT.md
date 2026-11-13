# NAV-16-PLANNER-LTM-IMPL 实施结果说明

## 1. 结论

在仓库内新增了完全独立的离线原型 `src/vln/planning_ltm/`，验证了：

```
合成场景 -> 确定性候选路线 -> 硬约束检查 -> 可解释代价
        -> base / LTM 两种选择 -> 可追溯决策
        -> 模拟执行 -> LTM 持久化更新
```

本原型只使用合成拓扑、合成记忆和模拟执行器；**不调用**真实模型、Host、Kernel、车辆控制器或真实图像，也**未接入**现有 VLN-AVP 导航执行链。

## 2. 工作区保护与实施边界

开工前只读检查结果：

- 分支 `main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063`。
- 工作区已有 138 项未提交/未跟踪内容，包括既有修改、RAW 记录、实验报告和 `images/`。
- `src/vln/` 中不存在规划、拓扑或长期记忆模块。
- 测试解释器为 `/home/gaosong/anaconda3/bin/python`（Python 3.13.5 + pytest）。
- 未对 `Agent-Kernel/` 执行任何写操作。

本次改动范围：

- 新增 `src/vln/planning_ltm/`。
- 新增 3 个测试文件。
- 仅修改 `pyproject.toml` 的 `packages` 列表，加入 `vln.planning_ltm`（保留了既有的 `vln.nav`）。
- 未修改生产导航链、STM、视觉循环、模型提示词、AgentIntent、Host 或 Kernel。
- 未新增第三方依赖，未安装依赖，未提交或推送 Git。

## 3. 新增文件及用途

| 文件 | 用途 |
|---|---|
| `src/vln/planning_ltm/__init__.py` | 独立子包入口与公共 API 导出 |
| `src/vln/planning_ltm/__main__.py` | 支持 `python -m vln.planning_ltm` |
| `src/vln/planning_ltm/errors.py` | 显式错误层级（校验、存储损坏、格式不兼容等） |
| `src/vln/planning_ltm/models.py` | 拓扑、场景、候选、违规、代价、评估、选择结果、执行结果 |
| `src/vln/planning_ltm/storage.py` | 临时文件 + fsync + `os.replace` 的原子 JSON 写入 |
| `src/vln/planning_ltm/topology_store.py` | 拓扑 JSON 持久化与读取/查询 |
| `src/vln/planning_ltm/generation.py` | Yen k-最短无环路径候选生成 |
| `src/vln/planning_ltm/constraints.py` | 独立硬约束检查器，保留全部拒绝原因 |
| `src/vln/planning_ltm/costs.py` | 长度/转向/风险/LTM 的可解释代价 |
| `src/vln/planning_ltm/ltm.py` | LTM 记录模型、稳定 ID、有效期、置信度、原子存储 |
| `src/vln/planning_ltm/selector.py` | `base` / `ltm` 两种决策模式与淘汰解释 |
| `src/vln/planning_ltm/execution.py` | 模拟执行器与执行经验写入 |
| `src/vln/planning_ltm/scenarios.py` | 三个可人工核验的合成场景与历史种子 |
| `src/vln/planning_ltm/demo.py` | 确定性离线演示入口 |
| `tests/vln/test_planning_ltm_planner.py` | 候选、约束、代价、拓扑存储单元测试 |
| `tests/vln/test_planning_ltm_ltm.py` | LTM 持久化、过期/置信度、选择、模拟执行测试 |
| `tests/integration/test_planning_ltm_offline.py` | 完整离线数据流与 CLI 输出集成测试 |

## 4. 数据模型与算法概要

### 4.1 拓扑与场景

- `TopologyNode` / `TopologyEdge` / `ParkingTopology`：显式无向图，坐标单位为米；拒绝重复 ID、平行边、自环和零长度边。
- `Bounds`：可选轴对齐允许区域。
- `ParkingScene`：起点、目标节点、`target_id`、当前 blocked nodes/edges、可选 `allowed_bounds`、`max_length_m`、`max_turn_count`。

### 4.2 候选路线

`RouteCandidate` 包含：

- `candidate_id`
- `target_id`
- `node_ids`（有序路径点）
- `edge_ids`
- `length_m`
- 派生 `route_key`（如 `S1>B1>B2>P1`）

生成算法为 **Yen k-最短无环路径**，搜索权重为几何边长；堆排序键为 `(距离, 路径元组)`，无随机性，同一输入逐字节可复现。

生成阶段故意**不**过滤场景当前障碍，使障碍路线进入候选集，再由约束检查器显式拒绝。若拓扑只能产生少于请求数量的路线，`CandidateSet.sufficient=False` 并给出 `insufficient_reason`，不会伪造替代路线。

### 4.3 硬约束

`check_hard_constraints` 覆盖：

- 起点匹配；
- 目标 `target_id` 匹配；
- 终点必须是任务目标节点；
- 每个路径点在拓扑中存在；
- 每段路径存在拓扑边且声明的 `edge_id` 一致；
- 不经过 blocked node / blocked edge；
- 路径点位于可选允许区域内；
- 声明长度与拓扑长度一致；
- 可选最大长度、最大转向次数。

转向次数定义为相邻路段航向变化超过 **30°** 的次数。

不可行候选保留在 `CandidateEvaluation.violations` 中，`cost=None`，并保留 `rejection_reason`。LTM 只在可行候选上计算调整，因此无法让违规路线重新可选。

### 4.4 代价

代价方向统一为**越低越好**：

```
total = length_m * 1.0
      + turn_count * 2.0
      + risk_sum * 1.0
      + ltm_adjustment
```

- 长度单位：米，权重 1.0。
- 每次转向权重 2.0。
- 边风险 `risk ∈ [0,1]`，权重 1.0；合成场景当前全为 0。
- LTM 调整单独记录为 `ltm_component`，`base_total = total - ltm_component`。
- `SelectionResult` 记录所有候选、代价组成、可行性、拒绝原因、最终选择理由、当前场景证据与被使用的记忆 ID。

### 4.5 LTM 记录与存储

`MemoryRecord` 字段包括：

- 稳定 ID（`mem-0001` 起，`next_sequence` 持久化）；
- 类型：`confirmed_fact` / `historical_observation` / `execution_experience`；
- 来源、创建/更新时间、置信度 `[0,1]`、证据等级；
- 关联：`scene_id`、`target_id`、`route_key`、`node_ids`、`edge_ids`；
- 有效期 `valid_until`、失效原因 `invalidated_reason`；
- 执行关联：`execution_id`、`execution_mode`、`outcome`、`physical_arrival`。

规则：

- 置信度 `< 0.35` 的记录在决策中被忽略。
- 过期或已失效记录被忽略，并记录忽略原因。
- 关联到具体路线的记录只作用于该 `route_key`；无路线关联时可按场景/目标作为通配记录。
- 写文件采用同目录临时文件 + `fsync` + `os.replace`，避免半写入。
- 损坏 JSON 抛 `StoreCorruptionError`；schema 不兼容抛 `StoreFormatError`；不会静默清空或重建。

### 4.6 LTM 调整与选择规则

- 偏好：`-10.0 * confidence`。
- 规避/失败：`+20.0 * confidence`。
- 调整总和限制在 `[-30.0, +60.0]`，防止历史无界支配。
- 硬约束先执行；不可行候选没有代价，也不应用任何记忆。
- `base` 模式完全忽略 LTM。
- `ltm` 模式在没有相关活跃记忆时退化为 base 选择。
- 选择结果明确输出 `ltm_changed_selection` 及原因。

### 4.7 执行与物理到达

- `ExecutionMode`: `simulated` / `real`。
- `ExecutionOutcome`: `simulated-success` / `simulated-failure` / `real-success` / `real-failure`。
- `PhysicalArrival`: `unknown` / `confirmed` / `not-confirmed`。
- **模拟执行结果的 `physical_arrival` 构造时强制为 `unknown`**；模拟成功只写入 `simulated-success` 的执行经验，不生成“真实到达/泊车完成”事实。
- 执行经验必须绑定 `execution_id`、具体 `candidate_id` 和 `route_key`，失败不会被记录为成功进展。

## 5. 三个合成场景

| 场景 | 拓扑与当前证据 | 候选 | 预期 |
|---|---|---|---|
| `SYN-OBSTACLE-01` | 三个方向到 `P1`；当前 block `A2` | `S1>A1>A2>P1`、`S1>B1>B2>P1`、`S1>C1>C2>C3>P1` | 最短路线因 `A2` 被拒；选择第二条 |
| `SYN-HISTORY-02` | 三条可行路线到 `P2`：直达 30 m，两条平行通道各 38 m | `S2>X1>P2`、`S2>Y1>Y2>Y3>P2`、`S2>Z1>Z2>Z3>P2` | base 选直达；历史模拟失败使 LTM 改选 `Y` 通道 |
| `SYN-CONFLICT-03` | 与场景 1 相同拓扑，当前 block `A2`；含旧成功、过期偏好、低置信度记录 | 三条路线 | 当前障碍优先；旧成功/过期/低置信度均不能覆盖 |

场景 2 中两条平行通道基础代价同为 42.0，使用 `route_key` 字典序稳定打破平局，选择 `Y` 通道。

## 6. 一次完整 A/B 对照结果

运行命令：

```bash
cd /home/gaosong/Agentic_Program/VLN-AVP
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m vln.planning_ltm
```

退出状态 0；输出为确定性 JSON。两次运行输出完全一致（37075 字符，SHA-256 前缀 `3123bcce22277b63`）。

### 场景 1：`SYN-OBSTACLE-01`，目标 `P1`

| 候选 | 路线 | 可行性 | 代价 | 结果 |
|---|---|---|---|---|
| `...-01` | `S1>A1>A2>P1` | infeasible | — | 拒绝：`route passes through blocked node 'A2'` |
| `...-02` | `S1>B1>B2>P1` | feasible | 长度 44.142 + 转向 4.000 = **48.142** | base 与 LTM 均选择 |
| `...-03` | `S1>C1>C2>C3>P1` | feasible | 长度 62.361 + 转向 4.000 = **66.361** | 未选 |

- base 选择：`cand-SYN-OBSTACLE-01-02`
- LTM 选择：`cand-SYN-OBSTACLE-01-02`
- LTM 是否改变：否
- 原因：无相关活跃记忆，合理退化为基础选择
- 模拟执行：`simulated-success`，`physical_arrival=unknown`
- 记忆更新：`mem-0005`，`execution_experience`

### 场景 2：`SYN-HISTORY-02`，目标 `P2`

| 候选 | 路线 | 基础代价 | LTM 代价 |
|---|---|---|---|
| `...-01` | `S2>X1>P2` | **30.000** | 48.000（`mem-0001` 失败规避 `+18.0`） |
| `...-02` | `S2>Y1>Y2>Y3>P2` | 42.000 | **42.000** |
| `...-03` | `S2>Z1>Z2>Z3>P2` | 42.000 | 42.000 |

- base 选择：`cand-SYN-HISTORY-02-01`
- LTM 选择：`cand-SYN-HISTORY-02-02`
- LTM 是否改变：**是**
- 原因：`mem-0001` 是场景 2 直达路线的模拟失败经验（confidence 0.9，effect `avoid`），使直达路线总代价从 30.000 升至 48.000；平行通道保持 42.000。
- 模拟执行：`simulated-success`，`physical_arrival=unknown`
- 记忆更新：`mem-0006`

### 场景 3：`SYN-CONFLICT-03`，目标 `P1`

| 候选 | 路线 | 可行性 | 代价 | 结果 |
|---|---|---|---|---|
| `...-01` | `S1>A1>A2>P1` | infeasible | — | 当前证据拒绝 `A2`；历史成功 `mem-0002` 被标记 `candidate-infeasible`，不应用 |
| `...-02` | `S1>B1>B2>P1` | feasible | **48.142** | base 与 LTM 均选择 |
| `...-03` | `S1>C1>C2>C3>P1` | feasible | 66.361 | 未选 |

- base 选择：`cand-SYN-CONFLICT-03-02`
- LTM 选择：`cand-SYN-CONFLICT-03-02`
- LTM 是否改变：否
- `mem-0003`（高置信度过期历史观察）被忽略：`expired`
- `mem-0004`（confidence 0.2）被忽略：`confidence-below-threshold`
- `mem-0002`（旧模拟成功）关联的路线当前不可行：`candidate-infeasible`
- 模拟执行：`simulated-success`，`physical_arrival=unknown`
- 记忆更新：`mem-0007`

### 持久化摘要

重新加载 LTM 文件后：

- 记录总数：7
- 种子记录：`mem-0001` 至 `mem-0004`
- 执行经验：`mem-0001`、`mem-0002`、`mem-0005`、`mem-0006`、`mem-0007`
- 模拟执行结果：`simulated-failure`、`simulated-success`
- 所有模拟执行记录的 `physical_arrival`：`unknown`

## 7. 实际运行命令与测试结果

### 7.1 新增测试

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q \
  tests/vln/test_planning_ltm_planner.py \
  tests/vln/test_planning_ltm_ltm.py \
  tests/integration/test_planning_ltm_offline.py
```

实际结果：

```
26 passed in 0.09s
exit status 0
```

覆盖行为包括：

- 同一场景生成三条不同且确定性的候选；
- 障碍路线被拒绝并保留原因；
- 目标不匹配、错误终点、断连、边序列错误被拒绝；
- 无可行候选时返回明确无解；
- 候选不足时明确报告，不伪造；
- 长度、转向、允许区域约束；
- 代价组成与确定性复现；
- 拓扑与 LTM 跨实例持久化；
- 历史经验改变选择；
- 过期、低置信度、失效记录被忽略；
- 当前障碍不能被 LTM 覆盖；
- 执行失败记录为 `simulated-failure` 且 effect 为 `avoid`；
- 模拟成功不产生物理到达事实；
- LTM 文件损坏/schema 不兼容时显式报错且文件内容不变；
- 离线完整数据流与 CLI JSON 输出。

### 7.2 全量回归

```bash
/home/gaosong/anaconda3/bin/python -m pytest -q
```

实际结果：

```
2 failed, 841 passed, 123 skipped in 4.11s
exit status 1
```

两个失败均为**既有测试与环境数据不一致**，与本次新增模块无关：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

失败原因：两个测试硬编码期望 `images/` 中有 4 张 PNG，而当前工作区实际有 12 张（`images/` 为未跟踪目录，Git 跟踪数量为 0）。本次未修改 `images/`、这两个测试或任何无关文件。

### 7.3 演示入口

```bash
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m vln.planning_ltm
```

- 退出状态 0。
- 输出包含场景 ID、目标、当前场景证据、候选列表、可行性与拒绝原因、代价分解、base/LTM 选择、LTM 影响原因、模拟执行结果、记忆更新和重新加载摘要。
- 两次运行输出逐字节一致。

若已执行 `pip install -e .`，也可直接使用：

```bash
python -m vln.planning_ltm
```

## 8. 已知局限与未来接入适配点

### 已知局限

- 拓扑是离散图，不是连续几何轨迹；没有路径曲率、最小转弯半径或车辆运动学可行性。
- 没有车身/碰撞 footprint、动态障碍、时变交通或真实定位。
- 生成算法只按边长搜索；转向只影响评估代价，不影响候选生成。
- 执行器是固定的成功/失败模拟器，不模拟运动、速度或轨迹。
- LTM 是单进程 JSON 文件，没有跨进程锁、并发写、压缩、淘汰或隐私策略；schema 不兼容时只报错，不做迁移。
- LTM 调整是手工设定的启发式，不是学习得到的策略。
- 平局使用 `route_key`/`candidate_id` 字典序，属于确定性约定而非物理最优。
- 尚未验证真实视觉导航、真实车辆轨迹安全或真实泊车。

### 未来接入系统需要适配

- 用真实地图/感知结果替换合成拓扑，并为 blocked node/edge、允许区域和限制作来源与时间戳标注。
- 将当前场景证据接入现有 observation/STM 链时，保持“当前证据优先于历史”的判定顺序。
- 用真实执行反馈替换 `SimulatedExecutor`；真实成功与物理到达仍需独立确认，禁止由软件成功推导。
- 为运动学、车身碰撞、动态避障扩展约束层，并明确其未实现状态。
- 若需要多进程/多实例，增加文件锁、事务/版本号、schema 迁移和内存淘汰。
- 将选中的候选路线转换为现有导航链接口时，需要单独的适配层与安全边界；本任务未做此接入。
- 对 LTM 的写入来源、证据等级和失效规则建立与真实系统一致的审计策略。

## 9. 最终状态

**已实现**

- 独立 `vln.planning_ltm` 子包。
- 确定性多候选路线生成。
- 硬约束检查与拒绝原因保留。
- 可解释的路线代价与 base/LTM 两种选择。
- JSON 拓扑与 LTM 持久化、稳定 ID、有效期、置信度、执行经验关联。
- 模拟执行与 LTM 更新，明确区分模拟成功和物理到达。
- 三个合成场景、离线演示入口、单元与离线集成测试。

**已测试**

- 新增 26 项测试全部通过（exit 0）。
- 演示入口 exit 0，输出确定性可复现。
- 全量回归：841 passed、123 skipped；2 个既有图片数量断言失败，已单独说明，未修改相关文件。

**未实现**

- 车辆运动学、车身碰撞、动态避障。
- 真实地图、真实感知、真实定位。
- 真实模型推理、Host/Kernel/车辆控制接入。
- 多进程并发访问 LTM、schema 迁移、记忆淘汰与隐私策略。
- 生产导航链集成。

**尚未验证**

- 真实视觉导航。
- 真实车辆轨迹安全。
- 真实泊车或物理到达。
- 合成场景之外的拓扑、约束和 LTM 行为。

本原型只证明离线合成数据流可运行、可测试、可追溯；不能作为生产安全认证。
