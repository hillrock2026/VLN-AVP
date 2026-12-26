# M1-VLN-CARLA-CAP-03-RESULT — 多起点、多目标真实闭环导航与泊车泛化

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终状态：`PASS`（范围内）**
- 真实闭环：**3 个场景全部 PASS**，均为真实 CARLA 帧 + 真实 `ZDTaichu5.0-9B` + Agent-Kernel 授权执行 + 独立泊车判定；生产 `enable_thinking=True` 未改。
- 另保留 1 次真实失败样本（修复前），用于定位并验证第二个缺陷。
- 未重启 Taichu/CARLA；未 commit/push；未触碰兄弟仓库 `Agent-Kernel`。

> **结论只覆盖本报告列出的 3 个场景与 1 次失败样本，不代表整体导航能力已通过。**

---

## 1. 结论摘要

| 项目 | 结果 |
|---|---|
| 回归能力 | **PASS**：S1 `w4→bay03` 与 PERF-06 基线物理结果完全一致（16.349 m、0.083 m、3.543°、9/9、0 碰撞） |
| CAP-02C 基线 | **PASS**：S2 `w6→bay11` 复现 0.103 m / 3.587° / 9/9 / 0 碰撞（本次为生产 thinking-on） |
| 泛化能力 | **PASS**：S3 `w8→bay03` 在 1 轮内完成真实泊车（0.082 m / 3.55° / 9/9 / 0 碰撞），历史同场景为 0 m 拒绝 |
| 路线一致性 | **PASS**：本轮 6 个决策轮全部方向—仲裁一致，**0 次重决策**；历史 `RIGHT vs STRAIGHT` 冲突不再出现 |
| 失败恢复 | **PASS（有界）**：S3 修复前真实暴露“预检自碰”失败，修复后同场景 1 轮完成；本轮未涉及障碍中断恢复 |
| 安全性 | **PASS**：3 次成功运行 0 碰撞、0 未授权执行、0 未解决安全停止；失败样本亦 0 碰撞、0 位移 |
| 效率 | S1 178.9 s / S2 155.0 s / S3 97.5 s；决策轮数 3 / 2 / 1，均无重决策 |

**发现并修复两个真实缺陷：**

1. **普通轮 Prompt 缺少真实路线候选**，导致模型可能输出无可达边的方向（历史真实帧上 `STRAIGHT`），迫使额外重决策或拒绝。修复后同一帧输出 `RIGHT`；本轮 6 个决策轮 0 重决策。
2. **停车走廊预检的射线起点固定为路线 `s=3.0`**，当本段起点不在路线原点（S3 起点在 `s=0.987`）时射线从自车车体内出发，命中自己（`distance 0.0`、label `Car`），把合法路线判为 `precheck_obstacle_ray` 并拒绝。修复后同一路线正常执行 8.455 m 并泊入。

---

## 2. 运行确认

| 项目 | 结果 |
|---|---|
| Git | `main` / `2d88614b…`；原有未提交修改保留；本次未 commit/push |
| Taichu | `GET /health` → `ok`，`ZDTaichu5.0-9B`，`cuda:0`，`bfloat16`；未重启 |
| CARLA | 已在 `127.0.0.1:2000` 运行，`UndergroundCarPark`；未重启 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`；每段由现有 bridge 授权；未替换 |
| 世界状态 | 每次运行前后均 0 个 actor；`leftover_vln_actors=0` |
| 模型参数 | `enable_thinking=true`、`max_new_tokens=4096`、`temperature=0.0`、`timeout=360 s`、`stream=false` |
| CARLA 设置 | `synchronous_mode=True`、`fixed_delta_seconds=0.05`（CAP-02C 遗留，三次运行一致，脚本按快照恢复） |
| 测试 | `python3 -m pytest tests/vln -q -k "not four_repository_images"` → **1113 passed, 3 skipped, 1 deselected**；唯一失败为既有 `images/` 数量断言（12 vs 4），与本任务无关 |

---

## 3. 现状核查与场景选择

核查过的现有证据：

| 证据 | 关键事实 | 本任务用途 |
|---|---|---|
| CAP-02C | `w6→bay11_slot`、`segment_nodes=1`、thinking-off；2 轮、0.103 m、9/9 | S2 回归基线 |
| PERF-06 / DEMO-09A | `w4→bay03` 正常泊车 3 轮、0.083 m；双锥桶场景 on 臂 PASS | S1 回归基线 |
| CAP-01 | A `w6→bay11` 方向自相矛盾；B `w7→bay03` 定位歧义；C `w8→bay03` 模型 `RIGHT` 与 `STRAIGHT` 边冲突被拒绝、0 m | S3 历史失败场景 |
| PERF-03 R2 | 普通轮出现 `STRAIGHT` → 无可达边 → 重决策 / 拒绝（A-on r4 额外 61.3 s；B-on 两轮重决策） | 证明“缺路线候选”影响真实决策 |
| 代码 | 普通轮 Prompt 只有图像 + 位姿 + STM，没有路线候选；重决策 Prompt 才有 `route_context` | 缺陷定位 |

选定场景（每个都有历史证据对照，不新增未标定车位）：

| ID | 场景 | 对照目标 | 诊断价值 |
|---|---|---|---|
| S1 | `w4 (-7.6,-7.6) → park_slot`，`segment_nodes=2`，FOV 100/70/70/70/70 | PERF-06 基线 | 回归能力 |
| S2 | `w6 → bay11_slot`，`segment_nodes=1`，FOV 70×4 | CAP-02C 基线 | 另一目标车位 / 另一条停车弧 |
| S3 | `w8`（显式出生 `(-3.771,-14.991)`）→ `park_slot`，`segment_nodes=2`，FOV 70×4 | CAP-01 C 失败样本 | 历史方向/路线不兼容 + 失败恢复 |

未选择：双锥桶与 bay11 锥桶拒绝场景——R2 已在 2026-10-29 完成；本任务不重复扩展。

---

## 4. 能力缺陷与最小修复

### 4.1 A：普通轮 Prompt 缺少真实路线候选（已修复）

**现状**：`_prompt_for()` 只注入用户指令、CARLA 位姿和 STM；`route_context` 只在 `no_compatible_route` 之后的一次性重决策里使用。模型第一轮决策看不到“当前节点有哪些可执行边、哪些能到达目标”。

**原始证据表明它影响决策**（`diagnostics/prompt_candidate_probe.json`，真实模型、真实帧、无车辆运动）：

| 帧 | 记录的原输出 | 加入真实候选后 |
|---|---|---|
| R2 `A_obstacle_on` r4（`bypass_r1`） | `STRAIGHT`（无可达边，触发 61.3 s 重决策） | `RIGHT` |
| R2 `B_bay11_refusal_on` r2（`w7`） | `STRAIGHT`（无可达边） | `RIGHT`（唯一可达边 `bay11_turn`） |

**最小修改**：

- `route_arbitration.py`：把 `arbitrate_route` 内联的逐边分类抽成 `_build_candidates(...)`；新增 `route_candidates(...)`，用**完全相同的**定位、排除与边分类规则列出候选，但不做选择（`RouteCandidatesResult`，状态 `ok / pose_uncertain / unreachable_target`）。仲裁与 Prompt 共用同一份候选计算，不会漂移。
- `route_redecision.py`：抽出 `build_route_facts_from_candidates(...)`，`build_route_facts(...)` 委托给它，输出逐字节一致（新增相等性测试）。
- `carla_vln_navigate.py`：`_prompt_for()` 增加 `route_context`；每轮在模型调用前用**当前真实位姿**计算候选（与仲裁相同的 `expected_node_id`、阈值、`excluded_nodes=other_parking_goals`），注入 `format_route_facts(...)`，并在 `observation.route_facts` / `route_context_in_prompt` 留证。计算失败时回退到原 Prompt 并记录原因。

**排除节点必须与仲裁一致**：诊断中发现，若不排除另一停车目标，`w7→w8` 会通过 `park_slot→park_join→bypass→…→bay11` 的 8 节点环路显示为“可到达”，从而把绕远环路当作正常候选。实现使用与仲裁相同的 `excluded_nodes`。

**未改**：严格输出契约、身份/可见性校验、证据验证、仲裁选择规则、Kernel 授权、安全预检阈值、泊车判定。模型方向仍由模型给出，仲裁仍是唯一选择者。

### 4.2 B：停车弧双路径一致性（核查，无需修改）

- `_drive_segment`（direct）、`_drive_parking_segment`（direct 停车段）与 `_execute_segment_via_kernel`（Kernel）都调用同一个 `parking_continuation_target_index(...)`，入口节点集合为 `{park_entry, bay11_turn}`，目标集合为 `{park_slot, bay11_slot}`。
- 本轮证据：S2 r2 仲裁选 `w7→bay11_turn`，执行目标为 `bay11_slot`；S3 r1 仲裁选 `w8→park_entry`，执行目标为 `park_slot`。两处都经真实 Kernel 执行完成，没有在弧中间点错误停车。

### 4.3 C：失败后的状态刷新与恢复（核查，无需修改）

- 被拒绝后的同帧重决策使用**失败仲裁的真实候选**（`route_facts_source = the failed arbitration's real candidates`），并要求车辆静止、帧一致。
- 执行中断后的恢复轮重新获取**真实新帧**，并用真实停车位姿重新定位节点（`_nearest_recovery_node`），`expected_node_id` 随之更新。
- 本轮 S1/S2/S3 均未触发拒绝或中断，因此只做了代码与测试核查；R2 的 A/B 场景已提供该路径的真实运行证据。

### 4.4 D：停车走廊预检起点自碰（S3 真实暴露，已修复）

**失败样本**：`docs/evidence/vln-carla-cap-03/S3_pre_fix_self_hit_w8_bay03/`（真实运行，保留未删）。

- 方向问题已消失：模型输出 `STRAIGHT`，仲裁选中 `w8→park_entry`，继续执行目标为 `park_slot`。
- 但执行前安全预检拒绝：`stop_reason=safety_precheck`、`stop_detail=precheck_obstacle_ray`、位移 0。
- 命中详情：`path_origin` 三条射线在**起点本身**命中 `label="Car"`、`distance_from_origin_m=0.0`，位置 `(-3.98,-16.999)`。

**根因**：`_parking_precheck_plan` 把走廊射线起点固定为路线 `s=3.0`。该值只有在“本段从路线原点开始（投影 s≈0）”时才在 5.006 m 车体之外。S3 的出生点在自身路线 `s=0.987`，于是 `s=3.0` 只在车心前方 2.01 m，仍位于车体内 → 射线命中自车 → 合法路线被拒。

**修复**：新增纯函数 `parking_precheck_origin_start(start_s, half_length_m, front_margin_m) = max(3.0, start_s + 半车长 + 前向余量)`，三条执行路径都传入真实 `start_s`。

**影响范围**：

- S1/S2 的 `start_s` 为 0.000–0.001，公式返回的仍是历史 3.0，预检几何不变，证据有效。
- S3 的 `start_s=0.987` → 起点 3.79 m，超过本段到 `park_entry` 的 3.741 m，因此不再生成走廊起点射线，改用已有的**前保险杠 7 m 三横向偏置射线**覆盖这 3.74 m 接近段。
- 安全阈值未放宽：7 m 探测距离、1.0 m 停车距离、地面探测、障碍点集、安全停车逻辑全部不变；减少的只是“从车体内发出的无效射线”。

---

## 5. 真实运行结果

### 5.1 总表

| 运行 | 场景 | 状态 | 轮数 | 运动段 | 总位移 | 终点距目标 | 泊车判定 | 碰撞 | task wall |
|---|---|---|---:|---:|---:|---:|---|---:|---:|
| S1 | `w4→bay03` | **PASS / goal_reached** | 3 | 3 | 16.349 m | 0.083 m / 3.543° | **9/9** | 0 | 178.865 s |
| S2 | `w6→bay11` | **PASS / goal_reached** | 2 | 2 | 8.195 m | 0.103 m / 3.587° | **9/9** | 0 | 154.985 s |
| S3 | `w8→bay03` | **PASS / goal_reached** | 1 | 1 | 8.455 m | 0.082 m / 3.550° | **9/9** | 0 | 97.460 s |
| S3-pre-fix | `w8→bay03` | PARTIAL（保留的失败样本） | 1 | 0 | 0.000 m | 8.523 m | 否 | 0 | 67.622 s |

S1 的 `parking_verdict` 距离 0.079 m、净空 0.079 m；S2 0.103 m / 0.053 m；S3 0.080 m / 0.078 m。三次均 `stopped=true`、`stop_stable=true`、`no_unresolved_safety_stop=true`、`kernel_execution_completed=true`。

### 5.2 逐轮模型、仲裁、Kernel 与车辆

**S1（w4→bay03）**

| 轮 | 帧 | Prompt 候选节点 | 模型方向/位置 | 仲裁边 → 执行目标 | Kernel / CARLA | 结果 |
|---:|---:|---|---|---|---|---|
| 1 | 10725922 | `w4`（2 候选） | RIGHT / RIGHT | `w4→w5` → `w6` | completed，2.858 m | success |
| 2 | 10726015 | `w6`（3 候选） | RIGHT / RIGHT | `w6→w7` → `w8` | completed，4.118 m | success |
| 3 | 10726123 | `w8`（2 候选） | RIGHT / RIGHT | `w8→park_entry` → `park_slot` | completed，9.374 m | success（弧续接到车位） |

**S2（w6→bay11）**

| 轮 | 帧 | Prompt 候选节点 | 模型方向/位置 | 仲裁边 → 执行目标 | Kernel / CARLA | 结果 |
|---:|---:|---|---|---|---|---|
| 1 | 10727834 | `w6`（3 候选） | RIGHT / RIGHT | `w6→w7` → `w7` | completed，1.428 m | success |
| 2 | 10727915 | `w7`（3 候选，仅 `bay11_turn` 可达） | **RIGHT / AHEAD** | `w7→bay11_turn` → `bay11_slot` | completed，6.767 m | success（弧续接） |

S2 第 2 轮 `AHEAD / RIGHT` 正是 CAP-02C 解耦后的合法语义：目标在画面前方，但当前唯一可达边是右转。

**S3（w8→bay03）**

| 轮 | 帧 | Prompt 候选节点 | 模型方向/位置 | 仲裁边 → 执行目标 | Kernel / CARLA | 结果 |
|---:|---:|---|---|---|---|---|
| 1 | 10729604 | `w8`（2 候选，`park_entry` 为 STRAIGHT 可达） | **STRAIGHT / RIGHT** | `w8→park_entry` → `park_slot` | completed，8.455 m / 655 步 | success |

对照 CAP-01 C：同一场景、同一 `segment_nodes`，历史模型为 `RIGHT`，与 `w8→park_entry` 的 `STRAIGHT` 分类冲突，仲裁拒绝、0 m。本次方向正确，且修复预检后真实完成泊车。

### 5.3 与历史基线的对比

| 场景 | 历史 | 本次 | 差异说明 |
|---|---|---|---|
| S1 | PERF-06（on）：3 轮、16.349 m、0.083 m、3.543°、9/9、0 碰撞 | 完全相同 | **物理结果逐项一致**；耗时更高（178.9 s vs 136.0–153.9 s），见 §7 |
| S2 | CAP-02C（off）：2 轮、1.4277+6.7670 m、0.103 m、3.587°、9/9 | 完全相同 | CAP-02C 为 thinking-off（墙钟 52.9 s）；本次为生产 on（155.0 s），**只对比能力，不比时间** |
| S3 | CAP-01 C：模型 RIGHT / 边 STRAIGHT → `no_compatible_route` → `arbitration_refused`，0 m | 1 轮泊入 0.082 m | 方向与执行两个缺陷均已修复 |

### 5.4 耗时分解

| 运行 | 轮次模型 | 重决策 | 观测 | 执行 | round wall | task wall | 请求数 |
|---|---:|---:|---:|---:|---:|---:|---:|
| S1 | 156.590 | 0 | 4.699 | 14.073 | 175.421 | 178.865 | 3 |
| S2 | 136.418 | 0 | 3.134 | 11.881 | 151.469 | 154.985 | 2 |
| S3 | 80.648 | 0 | 1.606 | 11.663 | 93.936 | 97.460 | 1 |

- **0 次重决策**：三次运行共 6 个决策轮，全部在首次仲裁即选中可执行边。
- Prompt 因候选块变长：S1 首轮 prompt tokens 1980（PERF-06 同场景为 1500，+32%）；S2 首轮 2018（CAP-02C 为 1625）；S3 1972。
- S1 的墙钟高于 PERF-06 约 25–43 s，主要来自生成 token（1196/752/1074 vs PERF-06 的 573/884/1133）和预填变长；属于单次运行差异，不作为性能结论。
- GPU 采样（描述性）：S1 GPU0 27.4% / GPU1 43.0%（178 样本），S2 27.1% / 41.9%（154），S3 25.1% / 43.0%（98）。

---

## 6. 验收逐项

| 验收项 | 结果 | 依据 |
|---|---|---|
| 回归能力 | **PASS** | S1 与 PERF-06 物理结果逐项相同；S2 复现 CAP-02C 泊车指标 |
| 泛化能力 | **PASS（3 个组合）** | 新增 `w8→bay03` 与 `w6→bay11` 真实完成；不由此外推普遍能力 |
| 路线一致性 | **PASS（本轮）** | 6/6 轮方向与选中边一致；`AHEAD/RIGHT`、`RIGHT/STRAIGHT`（位置/动作解耦）均被正确接受；无可达边时仍会拒绝（代码路径与测试未改） |
| 失败恢复 | **PASS（有界）** | S3 修复前真实失败 → 定位为预检自碰 → 修复后同场景 1 轮完成；本轮未测试障碍中断恢复 |
| 安全性 | **PASS** | 0 碰撞、0 未授权执行、0 越界；Kernel 授权与事务逐段留证；失败样本 0 位移、0 碰撞 |
| 效率 | 描述性 | 3 次运行 3/2/1 轮，无重决策；耗时见 §5.4，不作跨模式比较 |

**不能计入成功的情形**：S3 修复前的 PARTIAL 只作为失败样本与根因证据，不计为泊车成功。

---

## 7. 改动、测试与工作区

### 7.1 实际改动

| 文件 | 修改 |
|---|---|
| `src/vln/carla/route_arbitration.py` | 抽出 `_build_candidates`；新增 `route_candidates` 与 `RouteCandidatesResult`（不选择、不授权） |
| `src/vln/carla/route_redecision.py` | 抽出 `build_route_facts_from_candidates`；`build_route_facts` 委托，输出不变 |
| `src/vln/carla/parking_control.py` | 新增 `parking_precheck_origin_start` 与常量 `PARKING_PRECHECK_BASE_ORIGIN_M` |
| `scripts/carla_vln_navigate.py` | 每轮 Prompt 注入真实候选；`_prompt_for(route_context=...)`；三处预检起点使用真实 `start_s` |
| 测试 | `test_carla_route_arbitration.py` 新增 3 项；`test_carla_route_redecision.py` 新增 1 项；`test_carla_parking_control.py` 新增 2 项 |

未修改：AgentIntent v1、导航适配器、Kernel 核心、仲裁选择规则、安全预检阈值、安全停车、独立泊车判定、`enable_thinking` 默认值。候选全部来自图与真实位姿，没有场景特定的正确方向硬编码。

### 7.2 测试

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py src/vln/carla/route_arbitration.py src/vln/carla/route_redecision.py src/vln/carla/parking_control.py` | 通过 |
| `python3 -m pytest tests/vln -q -k "not four_repository_images"` | **1113 passed, 3 skipped, 1 deselected** |
| 既有失败 | `tests/vln/test_image_input.py::test_existing_repository_image_summary`（12 vs 4 张图），与本任务无关，未修改 |

### 7.3 工作区

- HEAD 未变；未 commit/push；原有未提交修改全部保留。
- 运行后 CARLA 世界 0 actor、设置按快照恢复；无 kernel bridge 残留；Taichu 健康。

---

## 8. 限制与不可控变量

1. **样本量小**：3 个场景、6 个决策轮；不能外推到其他起点、车位或地图。
2. **S1/S2 在预检修复前执行**：两者 `start_s≈0`，新公式返回的历史值仍是 3.0，预检几何相同；但严格说它们不是最终代码逐字节运行的结果，S3 是。
3. **CARLA 处于同步模式**（`fixed_delta_seconds=0.05`，CAP-02C 遗留），与更早的异步证据不直接可比。
4. **模型非确定性**：同一场景、同一模式下不同运行的方向可能翻转（PERF-03 R2 已记录）；本轮 S1 的耗时高于 PERF-06 也包含生成长度波动。
5. **候选不含动态阻塞信息**：普通轮候选只描述图可达性；如果某条可达边被锥桶阻塞，模型可能在 Prompt 中看到它，随后由执行前预检拒绝。本轮无锥桶场景，未验证该组合。
6. 未采集服务端队列、TTFT 与 GPU kernel 时间；`model_generation_s` 为服务端自报。
7. 未对 `images/` 数量断言做修复——与本任务无关。

---

## 9. 交付物与复现

```text
docs/M1-VLN-CARLA-CAP-03-RESULT.md
docs/evidence/vln-carla-cap-03/
├── environment.json                     HEAD、服务身份、最终代码哈希、测试结果
├── analysis.json                        三次运行 + 失败样本的逐轮方向/仲裁/目标/位移/耗时
├── run_summary.txt                      人读版逐轮摘要
├── repro_commands.txt                   三条完整命令、顺序、GPU 采样、测试命令
├── code_change.txt                      两处修复的根因、范围与未改项
├── sha256sums.txt                       证据文件哈希（PNG 除外）
├── diagnostics/prompt_candidate_probe.json  非运动探针：同帧 + 真实候选的原始输出
├── S1_regression_w4_bay03/              result.json, console.log, gpu.csv, round_*.png, final_photo/
├── S2_cap02c_baseline_w6_bay11/         同上
├── S3_historical_w8_bay03/              同上
└── S3_pre_fix_self_hit_w8_bay03/        修复前失败样本（0 m，precheck 自碰）
```

关键证据字段：`rounds[*].observation.route_facts`（当轮真实候选）、`rounds[*].decision.raw_model_output`、`rounds[*].arbitration.candidates`、`rounds[*].execution.target_node_id / stop_diagnostics`、`final_state`、`parking_verdict`、`kernel_bridge_transactions.jsonl`。

---

## 10. 下一项最值得解决的真实能力问题

**在障碍阻断与安全拒绝场景下验证“候选注入 + 失败恢复”的组合行为。**

理由：本轮证明了普通轮候选能消除“无匹配边”的重决策（6 轮 0 重决策），但所有场景都没有动态障碍。已知两个具体风险：

1. 普通轮候选只含图可达性、不含真实阻塞。在 `bypass_r1`，模型会看到 `bypass_r2` 是一条“可到达目标”的右转边，而它实际被第二锥桶封住；真实仲裁会用 blocked 过滤，但模型可能先选它，导致一次额外的预检拒绝/重决策。
2. R2 的 A-on 第 4 轮曾因 `STRAIGHT` 额外花费 61.3 s 重决策；新 Prompt 应当把这类开销降下来，但尚未在带障碍的真实运行中验证。

建议下一项任务：复用 DEMO-08A 双锥桶场景，对比修复前后的重决策次数与端到端时间，并确认安全结论不变。在得到真实证据前，不建议再扩大场景矩阵。

**将本报告交给 GLM-5.3 做限域只读评审，评审重点见 `docs/evidence/vln-carla-cap-03/REVIEW_REQUEST_GLM53.md`。**
