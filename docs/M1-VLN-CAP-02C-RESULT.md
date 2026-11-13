# M1-VLN-CAP-02C-RESULT — 路线约束下的视觉目标关联与真实闭环泊车

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终状态：PASS。** 真实 Taichu + CARLA 完成 `w6 → bay11_slot` 闭环泊车：最终距目标 `0.103 m`、航向误差 `3.587°`、bay11 中心距离 `0.103 m`、边界净空 `0.053 m`、0 碰撞；独立泊车判定 9/9 通过；两段运动均经严格验证、路线仲裁、安全预检和 Kernel 授权。

---

## 1. 实际工作树与服务

- 分支 `main`，HEAD `2d88614bff8ccef2897b8178bf30a2835166c8b0`。
- 工作树保留了 CAP-02B 及更早的未提交修改；本任务未回滚、清理或覆盖已有文件。
- CARLA `127.0.0.1:2000`、Taichu `127.0.0.1:8100`、Kernel Host
  `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`
  均在运行；未重启/重建。
- 模型：`ZDTaichu5.0-9B`；thinking-off（`enable_thinking=false`、`stop=["</think>"]`、`max_new_tokens=4096`、`temperature=0`、`timeout=360`）。
- 未提交、未推送 Git；未修改独立兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 2. w7 目标关联问题的根因

### 2.1 已证实事实

1. CAP-02B 的 `w7` 真实帧中存在多个 B1 标识；模型看到前方立柱上的 B1，输出 `Relative position=AHEAD`、`Next direction=STRAIGHT`。
2. 该决策点的真实路线候选（排除其他停车目标后）只有 `w7→bay11_turn` 可到达 `bay11_slot`，其动作是 `RIGHT`；`w7→w8` 和 `w7→w6` 均不可到达 bay11。
3. CAP-02B 的视觉验证器强制 `AHEAD→STRAIGHT`、`RIGHT→RIGHT` 等位置/动作对应关系；它把“目标视觉位置”与“下一段路线动作”当成同一语义轴。
4. 真实模型诊断（无车辆运动，w7 原始帧）证明模型可以表达“目标在前方、动作右转”：

| prompt 语义 | 真实模型输出 | 验证结果 |
|---|---|---|
| CAP-02B 字段说明 | `AHEAD / STRAIGHT` | 旧验证器接受，但路线仲裁拒绝 |
| 位置/动作独立 + 唯一可达 RIGHT | `AHEAD / RIGHT` | 旧验证器错误拒绝；新契约应接受 |
| 位置/动作独立 + RIGHT + 多目标关联 | `RIGHT / RIGHT` | 可通过 |

5. 因此第一层根因是**视觉位置与路线动作的语义等同**，不是模型看不到目标，也不是路线图错误。目标可以位于画面前方，而当前分支要求右转。

### 2.2 实现后的第二层问题

仅解耦语义后，CAP-02C 第一次真实运行在 `w7` 重决策输出 `AHEAD/RIGHT`，仲裁正确选中 `w7→bay11_turn`，Kernel 执行 2.376 m；但 `bay11_turn` 是停车弧的中间点，`segment_nodes=1` 让普通路段控制器在此停车，普通前向安全门在急转弧上触发 `obstacle`，车辆安全停止。该失败不是方向错误，也不是目标关联错误，而是**把停车弧中间点当成了普通路段决策/执行边界**。

---

## 3. 生产决策链修复

### 3.1 视觉位置与路线动作解耦

`src/vln/nav/visual_decision.py`：

- 删除 `POSITION_TO_DIRECTION` 强制映射和位置/动作相等检查。
- `Relative position` 与 `Next direction` 分别做闭集词表、身份、可见性和证据校验。
- 路线动作的可执行性由 `arbitrate_route` 对真实可达候选验证；不兼容动作仍拒绝。
- 删除了 `POSITION_TO_DIRECTION` 的导出与相关旧测试，保留真正的非法词表、未知值、身份不匹配、证据不足、重复/缺失字段等拒绝。

`src/vln/vlm/nav_prompt.py`：

- 字段说明明确允许 `Relative position: AHEAD` + `Next direction: RIGHT`；
- `Next direction` 必须是当前决策点实际执行的路线动作；
- 带 `route_context` 时要求动作属于可达目标的候选方向，并说明多个同名标识时应选择与可达分支关联的标识；无法确定时写“无法确定”。

### 3.2 停车弧中间点的执行继续

`src/vln/carla/parking_control.py` 新增
`parking_continuation_target_index()`；`scripts/carla_vln_navigate.py`
在 Kernel 和直接执行路径中使用它：

- 当请求的分段边界落在 `park_entry` 或 `bay11_turn`，且已仲裁路线终点是停车目标时，本段执行目标继续到停车目标；
- 不改变 `segment_nodes` 默认值；
- 不改变模型已选择的动作，不覆盖仲裁结果，不绕过安全预检；
- 只避免普通路段控制器把停车弧中间点当作新的普通路段决策/停止点。

这是本任务完成真实泊车所需的第二项最小执行修复，与目标关联契约修复分开记录。

### 3.3 未改动

- `AgentIntent v1`、导航 adapter、路线仲裁候选/可达性计算、Kernel 授权、安全预检、安全停车、独立泊车判定。
- 生产 `enable_thinking=True` 默认值、`segment_nodes` 默认值、地图与目标定义。
- 没有硬编码 `w7→RIGHT`、`bay11→RIGHT` 或任何单场景方向。
- 没有在模型输出与路线不匹配时自动覆盖动作；第一次失败的 `STRAIGHT` 仍被拒绝。

---

## 4. 修改文件与测试

| 文件 | 改动 |
|---|---|
| `src/vln/nav/visual_decision.py` | 位置/动作解耦；移除 `POSITION_TO_DIRECTION` 强制映射 |
| `src/vln/nav/errors.py` | 更新验证错误文档 |
| `src/vln/nav/__init__.py` | 移除旧映射导出 |
| `src/vln/vlm/nav_prompt.py` | 字段独立、可达候选约束、多目标关联、`AHEAD + RIGHT` 示例 |
| `src/vln/carla/parking_control.py` | `parking_continuation_target_index()` |
| `scripts/carla_vln_navigate.py` | 停车入口/转向点继续到停车目标 |
| `tests/vln/test_visual_decision.py` | 位置/动作独立正例；非法词表/未知/身份/证据仍拒绝 |
| `tests/vln/test_nav_execution.py` | 移除旧的 `AHEAD/RIGHT` 拒绝期望 |
| `tests/vln/test_carla_route_arbitration.py` | w7 `AHEAD/RIGHT` 选中 bay11 分支；`AHEAD/STRAIGHT` 被拒绝 |
| `tests/vln/test_carla_parking_control.py` | 停车弧继续目标测试 |
| `tests/vln/test_nav_prompt.py` | 新 prompt 语义测试 |
| `tests/vln/test_carla_route_redecision.py` | 重决策 prompt 同契约断言 |

---

## 5. 自动化测试

```text
python -m pytest -q tests/vln/test_visual_decision.py \
  tests/vln/test_nav_prompt.py \
  tests/vln/test_carla_route_arbitration.py \
  tests/vln/test_carla_route_redecision.py \
  tests/vln/test_carla_parking_control.py
273 passed

python -m pytest -q tests/vln
2 failed, 1107 passed, 3 skipped
```

2 个失败仍是既有、与本任务无关的 `images/` 数量断言（实际 12 张、旧断言 4 张）：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

关键回归：

- 视觉位置与路线动作可以不同；`AHEAD/RIGHT` 通过视觉验证。
- w7 `AHEAD/RIGHT` 被路线仲裁选中 `w7→bay11_turn`。
- w7 `AHEAD/STRAIGHT` 在只有 RIGHT 可达 bay11 时仍被拒绝，不进入 Kernel。
- 非法词表、未知、身份不匹配、证据不足等旧严格拒绝仍通过。
- 停车弧继续规则只在“请求边界为停车入口/转向点且路线终点为停车目标”时触发。

---

## 6. 真实模型运行配置与逐轮决策

### 6.1 首次 CAP-02C 运行（保留的中间失败）

- run_id：`carla-cap02c-A-w6-bay11-carpark_parking-20261029T023842Z`
- 状态：`PARTIAL`，2 轮/1 段，总运动 3.804 m，最终距目标 5.129 m，0 碰撞。
- R1：`RIGHT/RIGHT`，选中 `w6→w7`，Kernel completed，1.428 m。
- R2：主决策 `AHEAD/STRAIGHT` → `no_compatible_route`；同帧重决策 `AHEAD/RIGHT` → 选中 `w7→bay11_turn`；普通路段执行在 `bay11_turn` 弧上因 `obstacle` 安全停止，2.376 m。
- 该失败证明方向/目标关联修复已生效，但暴露停车弧中间点执行边界问题；未覆盖、未重试。

### 6.2 最终 PASS 运行

- run_id：`carla-cap02c-A-cont-w6-bay11-carpark_parking-20261029T024235Z`
- 配置：`carpark_parking`，`w6 → bay11_slot`，`segment_nodes=1`，`rounds=3`，FOV 70，thinking-off，4096 token。
- R1 真实模型：`RIGHT/RIGHT`；仲裁选中 `w6→w7`（-14.015° RIGHT，可达 bay11）；Kernel completed；1.428 m；后状态 `(-4.687,-11.268)`，yaw `-64.490°`。
- R2 真实模型：`RIGHT/RIGHT`；仲裁选中 `w7→bay11_turn`（-114.698° RIGHT，可达 `bay11_slot`）；执行目标按停车弧继续规则延伸到 `bay11_slot`；`parking_phase=true`；Kernel completed；6.767 m；后状态 `(-9.487,-16.038)`，yaw `-176.413°`。
- 两轮均有真实请求：HTTP 200、`ZDTaichu5.0-9B`、`finish_reason=stop`；token `1625/225`、`2170/222`。
- 无重决策（主决策直接选中 RIGHT）；无 recovery；无硬编码方向。

---

## 7. 路线候选、可达性与仲裁

w7 实际候选（生产 `excluded_nodes` 排除其他停车目标后）：

```text
w7→bay11_turn: RIGHT, -114.698°, reachable to bay11_slot
w7→w8:        RIGHT,  -18.079°, not reachable to bay11_slot
w7→w6:        BEHIND, -178.945°, not reachable
```

- 模型 R2 输出 `RIGHT`，与唯一可达候选一致；仲裁 `selected`。
- 如果模型输出 `STRAIGHT`，仲裁仍返回 `no_compatible_route`，不会进入 Kernel（测试已固定）。
- 重决策使用同一目标身份、字段语义、候选事实和验证器；首次运行的重决策输出 `AHEAD/RIGHT` 并正确选中 bay11 分支。

---

## 8. Kernel 事务与实际车辆后状态

- 最终运行 2 个 Kernel `parking.move` 事务，均 `authorized=true`、`status=completed`。
- R1 后状态：`(-4.687,-11.268)`，yaw `-64.490°`，速度 0。
- R2 后状态：`(-9.487,-16.038)`，yaw `-176.413°`，速度 0。
- 总运动：8.195 m；总墙钟 52.900 s，模型 23.827 s，执行 22.839 s。
- 0 碰撞；`parking_stable_stop` 稳定，位置漂移 0.000 m。

---

## 9. 最终泊车判定与运行时间

| 指标 | 结果 |
|---|---|
| 目标 | `bay11_slot` / bay11 |
| 最终位置 | `(-9.487, -16.038)` |
| 距目标 | 0.103 m（容差 0.25 m） |
| 航向误差 | 3.587°（容差 5°） |
| bay 中心距离 | 0.103 m |
| 车体完整入位 | 是 |
| 线边界净空 | 0.053 m（阈值 0.05 m） |
| 稳定停止 | 是，漂移 0.000 m |
| 碰撞 | 0 |
| Kernel 完成 | 是 |
| 独立泊车判定 | **9/9 通过** |

最终照片 `final_parking_10718757.png` 由现有静态 helper 相机生成（画面显示 03 号位），不作为 bay11 判定依据；bay11 判定来自 `final_state` 与 `parking_verdict`。

---

## 10. 证据与复现

- 报告：`docs/M1-VLN-CAP-02C-RESULT.md`
- 证据：`docs/evidence/vln-carla-cap-02c/`
  - `A_cont_w6_bay11/result.json`、2 张轮次真实图像、`kernel_bridge_transactions.jsonl`
  - `A_w6_bay11/`：保留的首次中间失败
  - 控制台日志、最终照片、`run_summary.txt`、`repro_commands.txt`、`code_change.txt`
  - `diagnostics/w6_field_semantics_probe.json`、`diagnostics/w7_independence_probe.json`（真实模型、无车辆运动，仅用于根因定位）
- 复现命令见 `repro_commands.txt`；源码哈希见 `code_change.txt`。

---

## 11. 最终状态与未解决问题

**PASS。**

已满足：

- 真实 Taichu 在 w6 和 w7 完成了目标关联与路线动作选择；
- w6→w7 与现有基线相容；
- w7 选中唯一可达 bay11 的 RIGHT 分支；
- 执行经严格验证、路线仲裁、安全预检、Kernel 授权；
- 最终独立泊车判定 9/9 通过，0 碰撞；
- 原始证据可重建两轮请求、仲裁、Kernel 事务和后状态。

仍未解决/未验证：

- 主决策 prompt 未预先注入路线候选列表；候选事实在重决策 prompt 和仲裁中使用。本轮真实主决策已选中可达分支，不需要预注入，但该路径在其他场景下的充分性尚未验证。
- 停车弧继续规则影响所有停车入口/转向点；本轮只验证 bay11，未重新运行 CAP-02A B/B2 或其他停车场景。
- 只验证 `w6→bay11` 单场景；未扩展多场景矩阵，未修复 CAP-01 C。
- 未提交、未推送 Git。
