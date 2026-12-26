# M1-VLN-CAP-02A-RESULT — 决策点调度与执行分段解耦

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- 结论：**PASS**。根因是定位匹配把图中孤立、无任何边的 `w9` 当作 `park_entry` 的竞争节点；`segment_nodes=1` 只是让车辆在 `park_entry` 停下来重新定位，从而暴露该缺陷。修复后原 B 配置（`segment_nodes=1`）真实闭环泊车成功，B2 对照未退化，0 碰撞，严格解析/路线仲裁/Kernel 授权/安全停车/独立泊车判定均未改动。

---

## 1. 根因

### 1.1 已证实事实

1. `scripts/carla_vln_navigate.py` 的 `_drive_segment` / `_execute_segment_via_kernel` 用
   `target_index = min(args.segment_nodes, len(route_node_ids) - 1)`（`scripts/carla_vln_navigate.py:1780`、`:2202`）
   选择本次执行停止并重新观察的节点。因此 `segment_nodes` 同时控制单次运动长度和下一次 VLM 决策时机。
2. CAP-01 B（`segment_nodes=1`）的三轮边界：
   - R1：`w7` 出发，选中 `w7→w8`，执行到 `w8`；
   - R2：`w8` 出发，选中 `w8→park_entry`，执行到 `park_entry`；
   - R3：在 `park_entry` 附近重新定位并决策。
3. CAP-01 B2（`segment_nodes=3`）在第一轮就从 `w7` 一次执行到 `park_slot`，没有在 `park_entry` 重新定位。
4. B 第三轮真实位姿为 `(-3.966, -17.179)`、航向 `-91.451°`：
   - 距 `park_entry` `0.562 m`；
   - 距孤立节点 `w9` `0.822 m`；
   - 距离差 `0.261 m`，小于 `_locate_node` 的 `ambiguity_margin_m=0.5`；
   - `_locate_node` 返回 `the real pose is equally close to 'park_entry' and ['w9']`，状态 `pose_uncertain`。
5. 停车图 `underground_carpark_parking_graph()` 为替换 `w8→w9→goal` 泊车入口，移除了 `w8→w9` 与 `w9→goal` 两条边，但保留了 `w9` 节点。`w9` 在停车图中的 `neighbours` 为空，是度数为 0 的孤立节点，无法参与任何路线。
6. 原 `_locate_node`（`src/vln/carla/route_arbitration.py:300`）对所有 `graph.nodes` 计算距离，没有排除孤立节点，因此 `w9` 成为 `park_entry` 的竞争节点。
7. 仲裁使用边的**末切向** `edge_end_bearing`。`park_entry→park_slot` 的末切向为 `180°`，相对 B 第三轮航向 `-91.451°` 为 `-88.549°`，分类为 `RIGHT`；模型的 `RIGHT` 与本边方向一致。

> CAP-01 报告更正：CAP-01 的 B 节曾按边首切向（`+0.201°`）推断泊车弧为 `STRAIGHT`，那不是仲裁实际使用的分类路径。实际使用末切向，分类为 `RIGHT`。CAP-01 的最终状态（B 失败、B2 成功）不变，但“即使定位成功也会方向冲突”的推断不正确。本任务已用修复后的真实运行确认。

### 1.2 因果链与仍未确定的推断

- **因果链（已由代码与真实运行确认）**：`segment_nodes=1` 把 `park_entry` 变成重新决策点 → 该点真实位姿与孤立 `w9` 落入定位歧义窗口 → `_locate_node` 返回 `pose_uncertain` → 无仲裁/无执行/安全停止。仅修复定位池后，同一 `segment_nodes=1` 配置在 R3 成功定位到 `park_entry`，选中 `park_entry→park_slot`，完成泊车。
- **不是根因**：`segment_nodes` 的语义本身不是错误；它按设计改变执行边界和决策时机。B2 的成功原因是跳过了 `park_entry` 重新定位，而不是修复了定位缺陷。把默认值改成 3 会掩盖缺陷，且会无必要地跳过本可验证的泊车入口决策，因此本任务没有这样做。
- **仍未确定**：该修复只验证了 `w7→bay03` 的 `park_entry` 位姿；其他起点/目标、其他孤立节点、其他定位歧义场景没有在本轮验证。

---

## 2. 改动

| 文件 | 改动 | 解决的问题 |
|---|---|---|
| `src/vln/carla/route_arbitration.py` | 新增 `_has_any_edge(graph, node_id)`；`_locate_node` 只把“至少有一条出边或入边”的节点纳入定位距离计算；若 `expected_node_id` 存在则始终保留；若无任何可路由节点则回退到全部节点 | 停车图中孤立的 `w9` 不再与 `park_entry` 竞争；真实可路由节点的歧义检查保持不变 |
| `tests/vln/test_carla_route_arbitration.py` | 新增 2 个测试：孤立节点不制造定位歧义；真实 B 第三轮位姿忽略 `w9` 并选中 `park_entry→park_slot` | 固定本次根因和修复后的真实行为 |

未改动：`scripts/carla_vln_navigate.py`、`segment_nodes` 默认值、模型请求参数、严格解析、目标身份校验、方向分类阈值、候选匹配、Kernel 授权、安全预检、安全停车、独立泊车判定。

---

## 3. 验证

### 3.1 自动化测试

```text
python -m pytest -q tests/vln/test_carla_route_arbitration.py
31 passed

python -m pytest -q tests/vln/test_carla_carpark_parking_scene.py \
  tests/vln/test_carla_demo06a_scenarios.py \
  tests/vln/test_carla_route_selection.py \
  tests/vln/test_carla_bay11_entry.py
34 passed

python -m pytest -q tests/vln
2 failed, 1097 passed, 3 skipped
```

全量 `tests/vln` 的 2 个失败是既有、与本任务无关的 `images/` 数量断言（实际 12 张、旧断言 4 张）：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

相关既有测试全部通过；既有的“两个真实可路由节点等距”测试仍返回 `pose_uncertain`，说明修复没有放宽真正的定位歧义。

### 3.2 真实 CARLA 回归

服务状态：CARLA `127.0.0.1:2000`、Taichu `127.0.0.1:8100`、Kernel Host `m1-vln-carla-02-build/kernel_host` 均在运行；本任务未重启/重建。模型模式为 thinking-off（`enable_thinking=false`、`stop=["</think>"]`、`max_new_tokens=4096`、`temperature=0`、`timeout=360`）。

#### B：原配置 `segment_nodes=1`（修复后）

- run_id：`carla-cap02a-B-fixed-w7-bay03-carpark_parking-20261029T003909Z`
- 起点/目标：`w7 → park_slot`（bay03），派生航向 `-63.435°`
- 状态：**PASS / goal_reached**
- 3 轮、3 段、总运动 `12.332 m`
- 最终：距目标 `0.082 m`、航向误差 `3.552°`、bay 中心距离 `0.080 m`、线边界净空 `0.078 m`
- 0 碰撞；泊车判定 9/9 通过；Kernel 3 次事务均 `completed`
- 关键第三轮：

```text
model: RIGHT
matched_node_id: park_entry
selected_edge: park_entry -> park_slot
turn_class: RIGHT at -88.549 deg relative
execution: 6.840 m, target park_slot, Kernel completed
```

- 时间：任务墙钟 `66.337 s`，模型 `33.297 s`，执行 `24.421 s`
- 请求：HTTP 200，`ZDTaichu5.0-9B`；三轮 token `1503/200`、`2044/203`、`2171/212`
- 最终照片：`B_fixed_w7_bay03_final_photo/final_parking_10714815.png`

#### B2：对照 `segment_nodes=3`（未退化）

- run_id：`carla-cap02a-B2-regression-w7-bay03-carpark_parking-20261029T004031Z`
- 状态：**PASS / goal_reached**
- 1 轮、1 段、`10.888 m`
- 最终：`0.082 m` / `3.534°` / bay 中心 `0.080 m` / 边界净空 `0.079 m`
- 0 碰撞；泊车判定 9/9 通过；Kernel `completed`
- 时间：墙钟 `43.418 s`，模型 `11.416 s`，执行 `26.939 s`
- 与 CAP-01 B2 的终态指标一致（CAP-01 B2：`0.082 m / 3.534° / 0.079 m / 0 碰撞`）。

### 3.3 B 修复前后对照

| 项目 | CAP-01 B（修复前） | CAP-02A B（修复后） |
|---|---|---|
| 配置 | `segment_nodes=1` | `segment_nodes=1`（未改） |
| 第 1/2 轮 | 2 段真实执行，5.491 m | 2 段真实执行，5.491 m |
| 第 3 轮定位 | `pose_uncertain`（`park_entry` vs 孤立 `w9`） | 匹配 `park_entry` |
| 第 3 轮仲裁 | 无候选、无执行 | 选中 `park_entry→park_slot`（RIGHT -88.549°） |
| 第 3 轮执行 | 无 | 6.840 m，Kernel completed |
| 最终 | PARTIAL，距目标 6.900 m，0 碰撞 | PASS，距目标 0.082 m，0 碰撞 |
| 泊车判定 | 未通过 | 9/9 通过 |

---

## 4. 安全确认

- 未放宽任何安全阈值；未修改解析器、目标身份校验、方向分类阈值、候选匹配规则、安全预检、Kernel 授权或独立泊车判定。
- 修复只改变“哪些图节点参与定位距离计算”：排除没有任何边的孤立节点，保留期望节点；有真实边的节点之间等距时仍返回 `pose_uncertain`（既有测试通过）。
- 4 次真实运动段（B 的 3 段 + B2 的 1 段）全部经 Kernel `parking.move` 授权并 `completed`；0 碰撞。
- 未重启 CARLA/Taichu/Kernel Host；未 commit/push；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 5. 证据与复现

- 证据目录：`docs/evidence/vln-carla-cap-02a/`
  - `B_fixed_w7_bay03/result.json`、3 张轮次真实图像、`kernel_bridge_transactions.jsonl`
  - `B2_regression_w7_bay03/result.json`、轮次图像、Kernel 事务
  - 两个 run 的最终照片、控制台日志
  - `run_summary.txt`、`repro_commands.txt`、`code_change.txt`
- 源码哈希：
  - `src/vln/carla/route_arbitration.py`：`71be9ac619c114719c610677df33b731447bded5f86f34a4b6c9722de7a0041b`
  - `tests/vln/test_carla_route_arbitration.py`：`b9ea40add53b694d039c3d6081de026a195012e171884d8fc82c809fc0074444`
  - `scripts/carla_vln_navigate.py`：`0059cefc15ec431d6740fec5a3ce3e950afcf4e3c57ec4b1065d941f708be34b`（与 PERF-06 记录一致，未改动）
- 复现命令见 `docs/evidence/vln-carla-cap-02a/repro_commands.txt`；关键参数：`--scenario carpark_parking --start-node w7 --start-previous-node w6 --goal-node park_slot --segment-nodes 1|3 --no-enable-thinking --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`。

---

## 6. 结论

**PASS。**

判定依据：

1. 已定位并修复代码级根因：`_locate_node` 将停车图中孤立的 `w9` 纳入定位竞争，导致 `park_entry` 处 `pose_uncertain`。
2. 原 B 场景在未改变 `segment_nodes=1`、模型参数、目标判定和安全条件的情况下，完成真实闭环泊车；最终 `0.082 m / 3.552° / 0 碰撞 / 泊车判定 9/9`。
3. 原 B2 对照仍成功，终态与 CAP-01 一致，未退化。
4. 相关自动化测试通过；全量测试仅有 2 个既有图片数量断言失败。
5. 没有绕过严格解析、路线仲裁、Kernel 授权、定位检查或安全停车。

限制：本轮只验证 `w7→bay03`；未重复运行修复后的 B 以排除模型随机性，也未覆盖其他起点/目标或其他孤立节点场景。CAP-01 的 A（模型输出自相矛盾）和 C（起点航向—路线方向冲突）仍未在本任务中修复。该修复不改变 `segment_nodes` 默认值，也不把 B2 配置当作通用方案。
