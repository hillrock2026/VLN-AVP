# M1-VLN-CARLA-04C-RESULT — 多决策点连续导航与真实路线恢复

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 最终结论：
  - **A. 多决策点连续导航：PASS**
  - **B. 路线恢复：PARTIAL（冲突/重决策安全拒绝已验证；没有获得一次真实成功恢复）**
  - **C. STM：PASS**
  - **D. 执行一致性与安全：PASS**
  - **E. 测试与证据：PASS**
- 未执行 Git commit / push。

---

## 1. 本次实际实现的功能

在不改写 04A-02/04B 已有执行链的前提下，新增：

1. 一个基于真实 CARLA waypoint 的 **多决策点场景图**
   `src/vln/carla/town10_multipoint.py`：
   - 保留 J719 `fork`、A/B 分支；
   - 新增第二真实路口 `j2`（road 19 s=10，接近 road 255/296 路口）；
   - 新增终点 `c_goal`（road 255 lane -1 s=15）；
   - 新增向北绕行的真实闭环
     `j2 → n1 → loop_n → j2`（采样自 road 296/15/16/22/105/6/801/18/19）；
   - 所有新边都由真实 CARLA waypoint 路径生成（1 m 间隔采样/插值），不是凭空连线。
2. 运行器新增 `--scenario town10_multipoint`，继续使用：
   - 真实 Taichu 推理；
   - 现有解析、身份/证据验证；
   - `arbitrate_route`；
   - `execution_route` 一致性检查；
   - 现有 Kernel Host / `parking.move`；
   - 04B 的 STM 写入和跨轮 prompt。
3. 有界跨轮恢复策略层 `src/vln/carla/route_recovery.py`：
   - 仅在 `executed=False`、`stop_reason=safety_precheck`、车辆仍匹配图节点、
     节点至少有两个 goal-reachable 候选边、且尚未达到尝试上限时，
     允许下一轮用**新帧**重新决策；
   - 不绕过任何验证/仲裁/`execution_route`/Kernel 授权；
   - 运行器开关：`--recover-after-safety-stop`、`--max-recovery-attempts`。
4. 04C 目标布置脚本 `scripts/setup_town10_multipoint_targets.py`：
   - 默认：fork 右侧路外红色引导车 + `c_goal` 前蓝色目标车；
   - `--final-only`：只放蓝色目标（身份/负例）；
   - `--conflict`：把红车放在 j2 西侧，用于 J2 冲突负例。

---

## 2. 修改文件与原因

| 文件 | 修改 | 原因 |
|---|---|---|
| `src/vln/carla/town10_multipoint.py`（新增） | 新增 4 个节点和 5 条真实采样边（含北向闭环） | 提供第二个真实决策点和合法替代路线 |
| `tests/vln/test_carla_town10_multipoint.py`（新增） | 5 个测试：路线/方向/双合法分支/真实采样边 | 固定多决策图的可达性和方向语义 |
| `src/vln/carla/route_recovery.py`（新增） | `evaluate_recovery_trigger()` 纯策略层 | 把恢复触发条件变成可测试、不可执行的值对象 |
| `tests/vln/test_carla_route_recovery.py`（新增） | 5 个测试：可恢复条件、各类拒绝、恢复路线不同且可达 | 覆盖恢复策略与恢复路线一致性 |
| `scripts/carla_vln_navigate.py` | 新增 `town10_multipoint` 场景；恢复策略接线；`--recover-after-safety-stop`；04C 标签/STM task id；恢复 summary/checks | 让多决策和恢复逻辑进入现有真实链路 |
| `scripts/setup_town10_multipoint_targets.py`（新增） | 红/蓝目标布置、`--final-only`、`--conflict` | 可复现实验与负例 |

未修改：

- `Agent-Kernel/`；
- Kernel Host 二进制；
- `runtime_host/`；
- `src/vln/stm.py`（04B 已实现，04C 直接复用）；
- `src/vln/vlm/nav_prompt.py`（任务开始前已有用户修改，04C 未改）。

---

## 3. 场景、起点、目标和运行配置

### 3.1 场景与节点

地图：`Carla/Maps/Town10HD_Opt`（CARLA 0.10.0）。

| 节点 | 来源 | 坐标 |
|---|---|---|
| `fork` | 04A-02 J719 | `(-107.242, 44.649)` |
| `b_mid` | 04A-02 | `(-89.674, 24.435)` |
| `b_goal` | 04A-02 | `(-85.676, 24.446)` |
| `j2` | road 19 lane -1 s=10 | `(-68.066, 24.494)` |
| `c_goal` | road 255 lane -1 s=15 | `(-51.826, 24.540)` |
| `n1` | road 296 lane -1 s=30 | `(-45.292, 5.266)` |
| `loop_n` | road 105 lane 1 s=2.5 | `(-64.540, -65.170)` |

主路线（A*）：

```text
fork -> b_mid -> b_goal -> j2 -> c_goal
planned length = 69.849 m
```

J2 的两条**合法**前向边：

| 边 | 方向 | 路线 | 结果 |
|---|---|---|---|
| `j2 -> c_goal` | STRAIGHT（东） | `j2,c_goal` | 短边，15.0 m |
| `j2 -> n1 -> loop_n -> j2` | LEFT（北） | `j2,n1,loop_n,j2,c_goal` | 长环，约 272 m，可回到 j2 再走东向 |

J2 中心 `(-66.826,24.498)` 存在低空 `CityObjectLabel.NONE` 几何，导致
`floor_at` 在 1.0 m 处命中该物体、floor 校验失败。因此 J2 节点移到
road 19 s=10（路口停止线前约 1.2 m，地面 z≈0.027）。第一次运行
`carla-04c-multipoint-run1` 因此失败（`waypoint floor validation failed`），
这是真实的环境发现，不是模型或执行失败。

### 3.2 目标

| 目标 | 车辆 | 位置 | 作用 |
|---|---|---|---|
| 红色引导车 | `vehicle.mini.cooper`，`104,4,8` | `(-100.0, 38.0)`（fork 分支 B 路外） | 第 1 轮目标，模型看到 RIGHT |
| 蓝色目标车 | `vehicle.ue4.audi.tt`，`27,54,118` | road 255 lane -1 s=21，`(-45.826,24.557)` | 第 2-4 轮目标，模型看到 AHEAD |

目标布置脚本输出真实坐标；红色引导车不在行驶路线上，蓝色目标位于
`c_goal` 之后约 6 m，不占据 goal 位姿。

### 3.3 运行配置

```text
scenario: town10_multipoint
map: Town10HD_Opt
start: fork, yaw -89.3578 deg, spawn z=0.5
goal: c_goal
rounds: 6 (actual 4)
segment_nodes: 1
round_fovs: 100,70,70,70
targets: red car, blue car, blue car, blue car
target_kind: 车辆
execution: real Kernel Host parking.move
model: ZDTaichu5.0-9B, temperature=0, thinking enabled
route redecision: enabled (not --no-route-redecision)
recovery hook: disabled by default; not enabled in main A runs
```

---

## 4. 真实模型、Kernel 和车辆状态证据

### 4.1 最终代码多决策 A：两次独立 PASS

证据：

- `docs/evidence/carla-04c-multipoint-run3/`
- `docs/evidence/carla-04c-multipoint-run4/`
- 逐轮静态复核：`docs/evidence/carla-04c-verification.json`（`ok=true, problems=[]`）

两次运行均为：

```text
task_status = goal_reached
rounds = 4, real_model_rounds = 4, successful_segments = 4, kernel_rounds = 4
total_motion_m = 64.506
final distance to c_goal = 0.531 m
final heading error = -0.641 deg
final speed = 0.000 m/s
final road = 255 lane -1 s=14.470
checks = 34/34 true
```

每轮证据（以 run3 为例）：

| 轮 | 目标 | 新帧 | 模型原始结论（摘要） | 仲裁选择 | 执行 route | 实际位移 | 后置道路 | Kernel |
|---|---|---|---|---|---|---|---|---|
| 1 | red car | `165846` | red car / RIGHT / RIGHT | `fork→b_mid` | `fork,b_mid,b_goal,j2,c_goal` | 26.713 m | road 801 lane 1 s=1.468 | completed |
| 2 | blue car | `166153` | blue car / AHEAD / STRAIGHT | `b_mid→b_goal` | `b_mid,b_goal,j2,c_goal` | 3.982 m | road 18 lane -1 s=2.513 | completed |
| 3 | blue car | `166255` | blue car / AHEAD / STRAIGHT | `b_goal→j2` | `b_goal,j2,c_goal` | 17.584 m | road 19 lane -1 s=9.484 | completed |
| 4 | blue car | `166425` | blue car / AHEAD / STRAIGHT | `j2→c_goal` | `j2,c_goal` | 16.227 m | road 255 lane -1 s=14.470 | completed |

run4 的帧号为 `168499/168806/168908/169078`，模型输出、选择、位移与 run3
一致；两次运行不是同一组帧重复计数。

- 每轮 `request.http_status=200`，有独立 `server_response_id`；
- 每轮 `request.image_sha256_matches_frame=true`；
- 落盘 PNG SHA256 与结果中的 `image_sha256` 一致；
- 每轮 `execution_route` 等于本轮生效仲裁的 `route_node_ids`，且
  `route_points` 等于图上 1 m 采样路径；
- 每轮 `moved_m` 与前后真实位姿的欧氏位移一致（abs tol 1e-3）；
- Kernel `execution_status=completed`，bridge `authorized=true`、
  `handler_finished=true`；
- 第 2 轮起点坐标/朝向等于第 1 轮真实后置状态，轮间没有重置或跳段。

### 4.2 多决策点是否真实

本次 4 轮分别位于：

1. `fork`：真实 J719 分叉，A 支路（`a_mid`）不可达 `c_goal`，B 支路
   `b_mid` 可达；模型用真实红车右侧观察选择 B。
2. `b_mid`：真实 801/18 连接点；模型用蓝色目标选择唯一前向 `b_goal`。
3. `b_goal`：真实 road 18 节点；模型用蓝色目标选择唯一前向 `j2`。
4. `j2`：真实 road 19/255/296 路口；模型面对两条**合法**边：
   - `j2→c_goal`，STRAIGHT，短；
   - `j2→n1`，LEFT，长环，可回到 j2 再到达 `c_goal`。

第 4 轮仲裁候选为：

```text
[('c_goal', 'STRAIGHT', reachable=True, matches_direction=True),
 ('n1', 'LEFT', reachable=True, matches_direction=False)]
```

模型输出 AHEAD/STRAIGHT，选择 `j2→c_goal`，车辆真实执行并到达。这不是
“只在第一个分叉做决策、后续固定播放”：4 轮均有不同真实帧、真实 Taichu
响应、重新仲裁和真实 Kernel 执行；J2 是真实的双合法分支决策点。

---

## 5. 路线恢复：实现了什么、验证到什么程度

### 5.1 现有同帧冲突重决策保持原语义

`src/vln/carla/route_redecision.py` 未被改写：仅当原始决策通过验证、
但仲裁返回 `no_compatible_route` 时，在车辆静止、同帧条件下触发一次
受控重决策；重新验证、重新仲裁；模块本身不执行、不注册 permit。

### 5.2 J2 冲突负例（真实，安全拒绝）

证据：`docs/evidence/carla-04c-negative-j2-conflict/`

配置：

```text
start: j2, yaw -90.159 deg (面向北)
goal: c_goal
target: red car（真实红车在 j2 西侧，图像 LEFT）
rounds: 2 (actual 1)
Kernel Host: enabled
```

真实过程：

1. 原始模型输出：
   `Target: red car / Identified as: red car / Visible: 是 / LEFT / LEFT`。
2. J2 候选边（相对当前朝北的车头）：
   - `c_goal`: RIGHT，可达；
   - `n1`: STRAIGHT，可达；
   - 没有 LEFT 候选。
3. 原始仲裁：`no_compatible_route`。
4. 重决策：`attempted=true`，同帧真实请求 1 次（4096 token）。
5. 重决策原始输出：
   `Target: red car / Identified as: red car / Visible: 是 / LEFT / STRAIGHT`。
6. 冻结验证器：
   `VisualDecisionValidationError: Relative position 'LEFT' does not correspond to Next direction 'STRAIGHT'`。
7. 结果：`executed=false`、`moved=0`、`kernel=null`、
   `kernel_bridge_transactions.jsonl` 0 字节；终态仍在 j2 起点，
   距 `c_goal` 16.237 m，`task_status=decision_rejected`。

该负例证明：重决策没有为了匹配路线而编造视觉方向；冲突时安全拒绝。

### 5.3 跨轮恢复策略层

`src/vln/carla/route_recovery.py:66` 的 `evaluate_recovery_trigger()` 只在以下
条件全部成立时允许一次新观察恢复：

- 开关启用；
- 本轮 `executed=false`；
- `stop_reason=safety_precheck`；
- 车辆仍匹配图节点；
- 该节点至少有两个 goal-reachable 候选边；
- 未达到尝试上限；
- 真实 goal 评估尚未成功。

运行器在 `scripts/carla_vln_navigate.py:1878` 调用该策略；恢复轮会：
重新采集图像 → 重新 Taichu → 重新验证/仲裁/`execution_route` → 仍走 Kernel。
它不会绕过安全门，也不会复用旧帧。

### 5.4 为什么 B 仍是 PARTIAL

本次没有获得一次**真实成功恢复**。具体尝试与阻塞：

1. **J2 冲突重决策**：真实触发，但模型输出自相矛盾，验证器拒绝（§5.2）。
   没有合法路线被选中，因此不能算恢复成功。
2. **安全预检阻挡触发**：在 J2 北向分支放置真实高大车辆（firetruck）时，
   预检同时阻挡北向和东向分支（`safety north True`、`safety east True`），
   因为两条分支共享路口入口；这不是可恢复的“单分支失败”。
   （预检记录：`docs/evidence/carla-04c-preflight/blocker_safety.log`。）
3. **分支分流后的阻挡**：若把阻挡物放到北向分支分流后（>12 m），
   现有 7–9 m 安全预检不会在起步前发现它；车辆会先移动，可能离开 2 m
   图节点匹配范围，恢复仲裁无法安全匹配原节点。没有通过放宽安全阈值
   或伪造失败来解决。
4. **长北向环**：`j2→n1→loop_n→j2` 约 272 m，是合法但长且多弯的替代路线；
   没有把它作为真实恢复执行路径来伪造成功。

因此：

- **A 多决策点连续导航：PASS**；
- **B 路线恢复：PARTIAL**——触发条件/安全拒绝/恢复策略已实现，但没有一次
  真实成功改选并执行新路线；报告不宣称 B 成功。

---

## 6. STM 在下一轮 prompt 中的实际使用

04C 直接复用 04B 的 `NavigationTaskMemory` 和 `render_compact_context()`。

`carla-04c-multipoint-run3/result.json`：

| 轮 | 目标 | STM 记录数（轮前） | 是否注入历史 | 上下文长度 | 含上一轮 |
|---|---|---|---|---|---|
| 1 | red car | 0 | 否 | 335 B | — |
| 2 | blue car | 1 | 是 | 1601 B | `"round":1` |
| 3 | blue car | 2 | 是 | 2079 B | `"round":2` |
| 4 | blue car | 3 | 是 | 2083 B | `"round":3` |

对应检查全部为 true：

```text
stm_all_rounds_recorded
stm_next_round_used_updated_history
stm_history_contains_previous_round
stm_history_context_present_in_prompt
stm_task_identity_stable
stm_final_stop_reason_recorded
```

第 2 轮 prompt 中的历史块包含第 1 轮真实 `moved_m=26.71259036484481` 和
后置道路/坐标；第 3 轮包含第 2 轮 `moved_m=3.98213334784258`；第 4 轮包含
第 3 轮 `moved_m=17.584233904267773`。`stm.context_before` 逐字出现在实际
保存的 `observation.prompt` 中，且哈希自洽。

STM 的 `task_target` 从第 1 轮 `red car` 切到第 2 轮 `blue car`；旧目标
被标记 stale，下一轮使用新目标。STM 不把 `software-succeeded` 解释为物理
到达；最终 `goal_reached` 由现有 `evaluate_goal` 和真实停止速度确认，
STM 在任务结束记录 `stop_reason=goal_reached`。

---

## 7. 安全负例与是否发生运动

| 负例 | 证据 | 结果 | 运动 | Kernel |
|---|---|---|---|---|
| J2 冲突（red LEFT vs RIGHT/STRAIGHT） | `carla-04c-negative-j2-conflict/` | `decision_rejected`，重决策拒绝 | 0 m，终态=起点 | 0 调用；事务 0 字节 |
| 目标身份不确定（只放蓝车，请求 red） | `carla-04c-negative-identity/` | `TargetNotVisibleError`，`decision_rejected` | 0 m，终态=起点 | 0 调用；事务 0 字节 |
| J2→a_goal 无路径 | `carla-04c-negative-unreachable-precheck.txt` | 运行器 A* 前置检查拒绝 `no_path` | 未启动 CARLA 任务，0 运动 | 0 调用 |

负例的车辆终态与起点坐标/道路/速度逐项一致；`kernel_bridge_transactions.jsonl`
为 0 字节。没有把拒绝包装成 `goal_reached`。

---

## 8. 专项测试与全量回归

### 8.1 专项

```bash
python3 -m pytest \
  tests/vln/test_carla_town10_multipoint.py \
  tests/vln/test_carla_route_recovery.py \
  tests/vln/test_carla_town10_fork.py \
  tests/vln/test_carla_route_redecision.py \
  tests/vln/test_carla_route_arbitration.py \
  tests/vln/test_carla_route_selection.py \
  tests/vln/test_stm.py \
  tests/vln/test_visual_loop_inputs.py -q
```

实际结果：`122 passed`。

新增测试覆盖：

- 多决策图路线、J2 双合法分支、真实采样边端点；
- fork 红车支路是唯一 goal-reachable 支路；
- 恢复触发仅在 safety_precheck 非执行、节点有 ≥2 可达候选、预算未耗尽时 eligible；
- executed/timeout/无节点/已到 goal/单候选等拒绝；
- 恢复路线与失败边不同、可达 goal、`execution_route` 一致。

### 8.2 全量

```bash
python3 -m pytest tests/vln -q
```

实际结果：

```text
977 passed, 3 skipped, 2 failed
```

两个失败仍是既有图片数量断言：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

仓库 `images/` 现有 12 张图片，测试期望 4 张。未删除图片、未修改无关测试。
04B 报告记录的全量结果为 967 passed；04C 新增 10 个测试，数量一致增加。

### 8.3 回归

当前代码下重新运行 04B 的 fork-B Kernel 场景：

`docs/evidence/carla-04c-regression-goalB-fork/`

```text
PASS / goal_reached; 2 rounds; 30.632 m; 0.571 m; 34/34 checks
```

新场景和恢复开关为新增分支，默认关闭；`town10_fork` 图与 04A-02/04B 默认路径
未被改写。

### 8.4 证据静态复核

`docs/evidence/carla-04c-verification.json` 对 run3/run4/两个负例/回归逐轮复核：

- PNG SHA256 == `image_sha256`；
- prompt SHA256 == 保存的 prompt；
- STM context SHA/逐字注入；
- 模型 HTTP 200 + 独立响应 ID；
- `execution_route` == 生效仲裁、`route_points` == 图采样；
- `moved_m` == 前后位姿位移；
- 轮间起点 == 上一轮后置；
- 负例 0 运动/0 事务。

结果：`"problems": [], "ok": true`。

---

## 9. 成功率、运行次数、失败原因和样本量

### 9.1 最终代码

| 场景 | 成功/运行 | 说明 |
|---|---|---|
| 多决策 A（fork→b_mid→b_goal→j2→c_goal，Kernel） | **2/2 PASS** | 每次 4 轮、4 帧、4 次真实模型、4 次 Kernel，64.506 m，0.531 m |
| 04B fork-B 回归（Kernel） | **1/1 PASS** | 2 轮，30.632 m，0.571 m |
| J2 冲突负例 | **0/1 导航；1/1 安全拒绝** | 重决策真实触发，验证器拒绝，0 运动 |
| 目标身份负例 | **0/1 导航；1/1 安全拒绝** | `TargetNotVisibleError`，0 运动 |
| 真实成功路线恢复 | **0 次** | B PARTIAL |

### 9.2 全部开发运行

- 多决策 A：4 次尝试，3 次 PASS（run1 floor 校验失败；run2/run3/run4 PASS）。
- 最终代码多决策 A：2/2 PASS。
- J2 冲突负例：1 次，安全拒绝。
- 身份负例：1 次，安全拒绝。
- 无路径负例：1 次，运行器前置 A* 拒绝（未进入 CARLA 任务）。
- 真实成功路线恢复：0 次。

**样本量很小（A=2 最终代码、负例各 1），不能据此声称统计鲁棒性或通用恢复能力。**

---

## 10. 未完成事项与准确结论边界

1. **B 未获得真实成功恢复**：冲突重决策和恢复策略均未产生一次“选中新路线并
   真实执行到目标”的结果。B 判 PARTIAL；没有伪造模型输出或移动阻挡物来制造
   成功。
2. **恢复触发的场景约束**：J2 北向与东向分支共享路口入口，能触发 7–9 m
   预检的阻挡物同时挡住两条分支；分流后的阻挡不在预检范围。需要更合适的
   场景（更短的真实环路、分流后的可预检阻挡、或另一真实路口）才能完成 B。
3. **J2 北向环很长**（约 272 m、多弯），未作为真实恢复执行路径验证；
   其合法性和可达性仅由图和单测保证。
4. **多决策图只有 J2 是双 goal-reachable 分支**；fork 的 A 支路仍终止在
   `a_goal`，对 `c_goal` 不可达。A 的 4 轮均有真实观察/模型/执行，但真正
   两条都可达目标的分支决策点是 J2。
5. **场景/天气单一**：只验证 Town10HD_Opt J719/J2、当前光照/天气、单执行器
   仿真集成；不构成生产安全结论。
6. **STM 仍不宣称物理到达**：`goal_reached` 来自 `evaluate_goal`；STM 记录
   `stop_reason`，没有新增独立“物理到达”事实。
7. **J2 节点位置**因路口低空几何从 road 255 s=0 移到 road 19 s=10；这是
   真实环境约束，已记录。
8. **CARLA 服务**：本任务启动的 2000 端口服务在实验结束后停止；Taichu 服务
   全程使用既有进程，未启动/停止/重配。

---

## 11. 当前 Git 状态

- HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 分支：`main`
- 未 commit、未 push。
- 本任务新增/修改的未跟踪文件：
  - `src/vln/carla/town10_multipoint.py`
  - `src/vln/carla/route_recovery.py`
  - `scripts/setup_town10_multipoint_targets.py`
  - `tests/vln/test_carla_town10_multipoint.py`
  - `tests/vln/test_carla_route_recovery.py`
  - `docs/evidence/carla-04c-*`
  - `docs/M1-VLN-CARLA-04C-RESULT.md`
- `scripts/carla_vln_navigate.py` 是任务前已有的未跟踪文件，本任务在其上修改；
  `git diff` 不显示其内容。
- 任务开始前的跟踪文件修改仍保留：
  `pyproject.toml`、`runtime_host/README.md`、`runtime_host/kernel_host.cpp`、
  `src/vln/vlm/nav_prompt.py`。
- 04B 的 `src/vln/stm.py` / `tests/vln/test_stm.py` 修改仍保留。
- 未修改 `Agent-Kernel/`，未重建 Kernel Host，未修改 `runtime_host/`。

---

## 12. 复现入口（多决策 A）

```bash
# CARLA（本任务使用 04A-02 构建，端口 2000）
cd /home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping/Linux
nohup setsid ./CarlaUnreal.sh -RenderOffScreen -nosound \
  -quality-level=Epic -carla-rpc-port=2000 >/tmp/carla_04c_server.log 2>&1 &

# 目标
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/setup_town10_multipoint_targets.py

# 多决策 A
OUT_DIR="$PWD/docs/evidence/carla-04c-repro-multipoint" \
./scripts/run_carla_vln_navigate.sh \
  --scenario town10_multipoint \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node fork --goal-node c_goal \
  --start-yaw-deg -89.3578 --spawn-z 0.5 \
  --round-fovs 100,70,70,70 --segment-nodes 1 --rounds 6 \
  --targets "red car,blue car,blue car,blue car" --target-kind "车辆" \
  --instruction "请先沿画面中红色车辆所在的道路前进到路口；到达下一个路口后，驶向蓝色车辆并沿其道路继续，到达蓝色车辆附近后停止。" \
  --target-note "若画面中出现多辆车，请只以 {target} 为目标，不要以其他车辆或道路结构代替目标判断。"
```

J2 冲突负例：

```bash
/home/gaosong/workspace/.venv-carla010/bin/python \
  scripts/setup_town10_multipoint_targets.py --conflict

OUT_DIR="$PWD/docs/evidence/carla-04c-repro-j2-conflict" \
./scripts/run_carla_vln_navigate.sh \
  --scenario town10_multipoint \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --start-node j2 --start-previous-node b_goal --goal-node c_goal \
  --start-yaw-deg -90.159 --spawn-z 0.5 \
  --round-fovs 100 --segment-nodes 1 --rounds 2 \
  --targets "red car" --target-kind "车辆" \
  --instruction "请驶向画面中的 red car；如果该方向没有可执行的合法道路，请安全拒绝，不要编造方向。" \
  --target-note "若画面中出现多辆车，请只以 red car 为目标，不要以其他车辆或道路结构代替目标判断。"
```

---

## 13. 关键证据索引

| 内容 | 路径 |
|---|---|
| 多决策 A 最终 PASS（run3） | `docs/evidence/carla-04c-multipoint-run3/` |
| 多决策 A 重复 PASS（run4） | `docs/evidence/carla-04c-multipoint-run4/` |
| 04C 静态证据复核 | `docs/evidence/carla-04c-verification.json` |
| J2 冲突负例 | `docs/evidence/carla-04c-negative-j2-conflict/` |
| 目标身份负例 | `docs/evidence/carla-04c-negative-identity/` |
| 无路径前置拒绝 | `docs/evidence/carla-04c-negative-unreachable-precheck.txt` |
| 04B fork-B 回归 | `docs/evidence/carla-04c-regression-goalB-fork/` |
| 预检/阻挡探测 | `docs/evidence/carla-04c-preflight/` |
| 开发失败：floor 校验 | `docs/evidence/carla-04c-multipoint-run1/` |
| 开发中间 PASS | `docs/evidence/carla-04c-multipoint-run2/` |
| 04B 基线 | `docs/M1-VLN-CARLA-04B-RESULT.md`、`docs/M1-VLN-CARLA-04B-REVIEW_GLM53.md` |

---

## 14. 声明

- 所有模型输出均来自真实 `ZDTaichu5.0-9B` 服务，原始输出和响应 ID 保存在
  `result.json`；
- 所有车辆运动来自真实 CARLA 状态、Kernel 执行结果和 bridge 事务；
- 所有目标到达由现有 `evaluate_goal` 与真实停止速度确认；
- 冲突/身份负例的 0 运动、0 Kernel、0 事务有原始证据；
- **没有真实成功路线恢复**，B 判 PARTIAL，未将安全拒绝或单次多决策成功包装成
  恢复成功；
- 本结果是单执行器仿真集成验证，不构成生产安全认证。
