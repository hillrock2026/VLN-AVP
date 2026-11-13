# PR: fix(carla): exclude isolated graph nodes from pose localization

## Summary

修复 CAP-01 B 在 `park_entry` 附近出现的 `pose_uncertain`：定位匹配把停车图中孤立、无任何边的 `w9` 当作 `park_entry` 的竞争节点，导致本可执行的泊车弧决策被安全拒绝。

修复后，原 B 配置（`segment_nodes=1`）完成真实闭环泊车；B2 对照（`segment_nodes=3`）保持成功且指标未退化。未修改严格解析、方向分类阈值、路线仲裁契约、Kernel 授权、安全停车或独立泊车判定。

> 范围说明：本 PR 描述只覆盖 CAP-02A 的逻辑改动、测试和文档/证据。工作区中已存在的 `runtime_host/*`、`src/vln/stm.py`、`src/vln/vlm/*`、`tests/vln/test_stm.py`、`tests/vln/test_server_client.py` 等未提交修改不属于本 PR；当前未 commit/push。

## Problem

CAP-01 B 使用 `w7 → bay03`、`segment_nodes=1`，前两轮真实执行正常：

- R1：`w7 → w8`
- R2：`w8 → park_entry`
- R3：在 `park_entry` 附近重新定位时返回 `pose_uncertain`，车辆安全停止，未完成泊车。

R3 真实位姿距 `park_entry` 0.562 m、距孤立节点 `w9` 0.822 m，距离差 0.261 m，小于既有 0.5 m 定位歧义阈值。

## Root cause

`src/vln/carla/route_arbitration.py::_locate_node` 对 `graph.nodes` 中所有节点计算距离。停车图 `underground_carpark_parking_graph()` 为替换 `w8→w9→goal` 泊车入口，移除了 `w8→w9` 与 `w9→goal` 两条边，但保留了 `w9` 节点；`w9` 因此成为度数为 0、无法参与任何路线的孤立节点，却仍参与定位竞争。

`segment_nodes=1` 只是把车辆停在 `park_entry` 并触发重新定位，从而暴露该缺陷；`segment_nodes=3` 一次执行覆盖到 `park_slot`，不会在该点重新定位。把默认值改成 3 会掩盖缺陷，本 PR 未这样做。

补充：仲裁使用边的末切向 `edge_end_bearing`，`park_entry→park_slot` 的末切向为 180°，相对 B 第三轮航向为 -88.549°，分类为 `RIGHT`，与模型输出一致。CAP-01 报告曾按首切向推断为 `STRAIGHT`，本 PR 同时更正该说明；CAP-01 的原始运行状态不变。

## Changes

| 文件 | 改动 |
|---|---|
| `src/vln/carla/route_arbitration.py` | 新增 `_has_any_edge()`；`_locate_node()` 只将至少有一条出边或入边的节点纳入定位距离计算；显式 `expected_node_id` 始终保留；若没有任何可路由节点则回退到全部节点 |
| `tests/vln/test_carla_route_arbitration.py` | 新增 2 个测试：孤立节点不制造定位歧义；真实 B 第三轮位姿忽略 `w9` 并选中 `park_entry→park_slot` |
| `docs/M1-VLN-CAP-02A-RESULT.md` | CAP-02A 实施结果与证据索引 |
| `docs/M1-VLN-CAP-01-RESULT.md` | 更正 CAP-01 中关于泊车弧切向的方向推断 |
| `docs/evidence/vln-carla-cap-02a/` | B/B2 真实运行结果、轮次图像、最终照片、Kernel 事务、日志、复现命令与源码哈希 |

未改动：

- `scripts/carla_vln_navigate.py`
- `segment_nodes` 默认值
- 模型请求参数与生产默认 `enable_thinking=True`
- 严格解析、目标身份校验、方向分类阈值
- 路线候选匹配、Kernel 授权、安全预检、安全停车、独立泊车判定

## Verification

### Offline tests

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

2 个失败均为既有、与本改动无关的 `images/` 数量断言（实际 12 张、旧断言 4 张）：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

真正的定位歧义仍被拒绝：两个有真实边的节点等距时仍返回 `pose_uncertain`。

### Real CARLA regression

服务未重启：CARLA `127.0.0.1:2000`、Taichu `127.0.0.1:8100`、Kernel Host `m1-vln-carla-02-build/kernel_host`。模型模式为 thinking-off（`enable_thinking=false`、`stop=["</think>"]`、`max_new_tokens=4096`、`temperature=0`）。

| 运行 | 配置 | 结果 | 关键指标 |
|---|---|---|---|
| B fixed | `w7 → park_slot`，`segment_nodes=1` | **PASS / goal_reached** | 3 轮/3 段；0.082 m / 3.552° / 边界 0.078 m / 0 碰撞 / 泊车判定 9/9 |
| B2 regression | `w7 → park_slot`，`segment_nodes=3` | **PASS / goal_reached** | 1 轮/1 段；0.082 m / 3.534° / 边界 0.079 m / 0 碰撞 / 泊车判定 9/9 |

B fixed 第三轮关键记录：

```text
model: RIGHT
matched_node_id: park_entry
selected_edge: park_entry -> park_slot
turn_class: RIGHT at -88.549 deg relative
execution: 6.840 m, target park_slot, Kernel completed
```

B2 终态与 CAP-01 B2 一致，未退化。

## Safety

- 未放宽任何安全阈值。
- 未修改解析器、目标身份校验、方向分类阈值、候选匹配、Kernel 授权、安全预检或独立泊车判定。
- 只改变“哪些图节点参与定位距离计算”：排除没有任何边的孤立节点，保留期望节点。
- 4 个真实运动段（B 三次 + B2 一次）全部经 Kernel `parking.move` 授权并 `completed`，0 碰撞。
- 未重启 CARLA/Taichu/Kernel Host；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

## Limitations

- 本轮只回归 `w7 → bay03`；未重复运行修复后的 B 以排除模型随机性。
- 未覆盖其他起点/目标或其他孤立节点场景。
- CAP-01 的 A（模型输出自相矛盾）和 C（起点航向—路线方向冲突）仍未在本 PR 中修复。
- 本 PR 不把 B2 的 `segment_nodes=3` 作为通用方案。

## Evidence

- 实施报告：`docs/M1-VLN-CAP-02A-RESULT.md`
- 证据目录：`docs/evidence/vln-carla-cap-02a/`
  - `B_fixed_w7_bay03/result.json`、3 张轮次图像、`kernel_bridge_transactions.jsonl`
  - `B2_regression_w7_bay03/result.json`、轮次图像、Kernel 事务
  - 两个 run 的最终照片与控制台日志
  - `run_summary.txt`、`repro_commands.txt`、`code_change.txt`
- Run IDs：
  - B fixed：`carla-cap02a-B-fixed-w7-bay03-carpark_parking-20261029T003909Z`
  - B2 regression：`carla-cap02a-B2-regression-w7-bay03-carpark_parking-20261029T004031Z`

## Checklist

- [x] 根因有代码级证据
- [x] 修复范围最小，仅影响定位节点池
- [x] 新增针对性测试
- [x] 相关既有回归通过
- [x] 原 B 配置真实闭环泊车成功
- [x] B2 成功对照未退化
- [x] 0 碰撞，独立泊车判定通过
- [x] 未绕过解析/仲裁/授权/定位/停车检查
- [ ] 重复运行修复后的 B（未执行）
- [ ] CAP-01 A/C（不在本 PR 范围）
