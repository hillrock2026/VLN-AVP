# M1-VLN-CARLA-DEMO-09A-RESULT — 真实多轮导航执行超时与泊车失败修复

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：`PASS_WITH_LIMITATIONS`**
- 真实闭环验收：无动态障碍泊车 **PASS**；锥桶阻断/恢复/泊车 **PASS**；bay11 安全停止 **PASS（预期 PARTIAL）**
- 生产 `enable_thinking=True` 未变；未重启 Taichu/CARLA/Kernel Host；未 commit/push；未触碰兄弟仓库。

---

## 1. 结论摘要

PERF-03 B-on 的第 4 轮失败，直接原因是**停车执行预算没有随所选路线长度缩放**，不是路线不可达，也不是控制器停滞或仲裁选错：

- 第 4 轮路线 `bypass_r1 → bypass2_left → park_join2 → park_slot` 长度 **27.891 m**。
- 停车限速 `0.35 m/s`、仿真步长 `0.05 s`，1400 步最多覆盖 **24.5 m**；即使完美跟踪，走完 27.891 m 也至少需要 **1594 步**。
- 该轮实际在 1400 步时仍在运动：`progress=21.73 m`、`speed=0.346 m/s`、`cross_track=0.576 m`、`distance_to_target=6.002 m`、0 碰撞；不是 `stuck` 或 `off_route`。
- 历史 08A 在**同一 27.891 m 路径族**上完成，原始 `execution.steps=1808`（其 `records` 数组长度 2632 不是步数）；本次失败是固定 1400 步/90 s 预算不足。
- 修复采用**路线长度 + 速度上限 + 时间余量**推导预算，并保留 4000 步/240 s 硬上限；不关闭任何停滞、偏航、碰撞、净空或安全停车检查。

真实验收结果：

| 运行 | 结果 | 关键指标 |
|---|---|---|
| 无动态障碍 w4→bay03 | **PASS / goal_reached** | 3 轮、0.079 m 距 bay 中心、3.543°、9/9 判定、0 碰撞 |
| 双锥桶阻断、恢复、泊车 | **PASS / goal_reached** | 4 轮、0.184 m、-2.226°、9/9、0 碰撞；第 4 轮 1808 步 |
| bay11 不可行路线安全停止 | **PARTIAL（预期安全拒绝）** | 3 轮、仅首段 4.795 m、最终 7.277 m、0 碰撞、未执行被阻路线 |

---

## 2. 运行确认

| 项目 | 结果 |
|---|---|
| Git | `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`；原有未提交修改保留 |
| Taichu | `GET /health` → `ok`，`ZDTaichu5.0-9B`，`cuda:0`，`bfloat16`；未重启 |
| CARLA | 已在运行，`127.0.0.1:2000`，`UndergroundCarPark`；未重启 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`；每段由现有 bridge 授权执行 |
| 生产 thinking | `enable_thinking=True`，本任务未改默认值，也未做 thinking-off 对照 |
| 运行前世界 | 仅交通灯和 spectator，无残留 ego/障碍 |
| 运行后世界 | 仅交通灯和 spectator；无残留车辆/障碍；Kernel bridge 已停止 |

---

## 3. 根因定位

### 3.1 PERF-03 第 4 轮证据

原始证据：`docs/evidence/vln-carla-perf-03/bay03_two_stops_thinking_on/result.json`。

| 项目 | 值 |
|---|---|
| 模型方向 | LEFT |
| 仲裁 | `bypass_r1 → bypass2_left`，`reachable=true`、`blocked=false`、`matches_direction=true` |
| 路线节点 | `bypass_r1 → bypass2_left → park_join2 → park_slot` |
| 路线长度 | **27.891 m**（164 个路径点） |
| 执行预算 | 1400 步 / 90 s |
| 实际 | 1400 步、9.308 m 位移、`stop_reason=timeout`、`segment_success=false` |
| 末状态 | `progress=21.73 m`、`speed=0.346 m/s`、`cross_track=0.576 m`、距目标 6.002 m |
| 安全 | 0 碰撞、无越界、无未授权执行 |

### 3.2 为什么不是“路线不可达”或“控制器停滞”

- 1400 步 × 0.05 s × 0.35 m/s = **24.5 m**，小于路线长度 **27.891 m**；预算在数学上就覆盖不了整条路线。
- 若按限速完美跟踪，走完全程至少需要 `27.891 / (0.35 × 0.05) = 1594` 步。
- 实际到第 1399 步仍在以 0.346 m/s 前进，进度从 0 增加到 21.73 m；没有触发 `stuck`（速度 <0.05 m/s 持续 10 s）或 `off_route`（横向偏差 >0.60 m 持续 0.8 s）。
- 历史 08A 在相同的 27.891 m 路径族上完成，原始 `execution.steps=1808` 并成功泊入（`records` 的 2632 条记录不是步数）；本次不是“路线本身不可达”。
- 因此，**仲裁按模型 LEFT 选择了匹配且当时 unblocked 的边；执行层不是停滞，而是被固定步数/时间预算截断**。

### 3.3 模型、仲裁、执行、进度判定的责任边界

| 环节 | 本次结论 |
|---|---|
| 模型方向 | LEFT 触发了左环线；模型方向是否视觉上最优不是本故障的证明对象 |
| 路线仲裁 | 按既有规则选中 LEFT 匹配、reachable、unblocked 的 `bypass2_left`；没有绕过仲裁 |
| 路线几何 | 同一路径族的 27.891 m 环线是已验证几何，历史 08A 可完成；本次不是不可达 |
| 控制器 | 末态仍在前进、无碰撞/越界；不是控制停滞 |
| 进度/终点判定 | 执行未到达终点前被 1400 步截断，尚未进入终点判定 |
| 预算 | **直接根因**：固定 1400 步/90 s 小于路线所需的最小步数/时间 |

---

## 4. 最小修复

### 4.1 代码

`src/vln/carla/parking_control.py:82-148` 新增纯函数 `parking_execution_budget`：

- 输入：实际选中路线长度、停车速度上限、固定步长、CLI 请求步数/仿真时间。
- 计算：
  - `ideal_steps = ceil(route_length / (speed_cap * fixed_dt))`
  - `route_steps = ceil(ideal_steps * 1.75)`（1.75 是保守余量；历史 08A 的 `execution.steps=1808`，1808/1594≈1.13）
  - `steps = min(4000, max(requested_steps, route_steps))`
  - `sim_seconds = min(240, max(requested_sim_seconds, route_length/speed_cap*1.75))`
- 输出记录 `execution_budget`，包含 ideal/route-scaled/requested/hard-cap 字段，便于审计。

`scripts/carla_vln_navigate.py:97,1489-1498`：

- 在 `_drive_parking_segment` 中按实际 `cumulative[-1]` 计算并应用预算。
- 将预算写入 `execution["execution_budget"]`。
- 更新 `--max-parking-steps` / `--max-parking-sim-seconds` 的帮助文本：CLI 值是请求下限，控制器可为长路线提高，但硬上限 4000 步/240 s。

**没有修改**：解析器、验证器、路线仲裁、Kernel 授权、安全预检、碰撞/净空/停滞/偏航退出、泊车判定、Prompt 或 thinking 默认值。

### 4.2 针对性测试

新增：

- `tests/vln/test_carla_parking_control.py`：27.891 m 路线预算 ≥1808 步且 ≤4000；短路线保持 1400/90；超长路线硬上限。
- `tests/vln/test_carla_carpark_parking_scene.py`：从真实图分别取 `bypass2_left` 与 `bypass2_east` 路线，均断言 27.891 m 和预算 ≥1808 步/90.4 s。

定向测试：**92 passed**（parking control / parking scene / route recovery / redecision / kernel bridge / parking verdict / 07A / parking geometry）。

---

## 5. 真实 CARLA 验收

所有运行均使用真实 Taichu 响应、真实 CARLA 帧、既有解析/仲裁/Kernel 执行链；thinking 保持 `True`。

### 5.1 无动态障碍：PASS

| 项目 | 值 |
|---|---|
| 场景 | `w4 → w5 → w6 → w7 → w8 → park_entry → park_slot` |
| 轮数 / 真实模型请求 | 3 / 3 |
| task wall | 129.360 s |
| 最终 goal 距离 | **0.083 m** |
| 距 bay03 中心 | **0.079 m** |
| 航向误差 | **3.543°** |
| 独立 `parking_verdict.ok` | **true（9/9）** |
| 碰撞 | 0 |
| 预算 | round 3 路线 11.273 m，请求 1400 步/90 s（路线缩放 1129 步，未抬高） |

### 5.2 锥桶阻断、恢复、泊车：PASS

| 轮 | 模型方向 | 仲裁边 | 执行 | 结果 |
|---:|---|---|---|---|
| 1 | RIGHT | `w4→w5` | 2.858 m | success |
| 2 | RIGHT | `w6→w7` | 0 m | `safety_precheck`（主锥桶已注入） |
| 3 | RIGHT | `w6→bypass_r1` | 5.029 m | `obstacle`（运动中第二锥桶触发停车） |
| 4 | RIGHT | `bypass_r1→bypass2_east` | **1808 步 / 10.561 m** | **success** |

- 第 4 轮预算：路线 **27.891 m**，请求 1400 步/90 s → 实际预算 **2790 步 / 139.456 s**；使用 1808 步完成。
- 最终：goal 距离 **0.118 m**、距 bay03 中心 **0.184 m**、航向 **-2.226°**、边界净空 **0.071 m**。
- 独立 `parking_verdict.ok=true`（9/9）：目标身份、位置、航向、车体在 bay 内、稳定停止、无碰撞、无未解决安全停止、Kernel 完成全部通过。
- 碰撞事件：**0**。
- task wall：196.201 s；模型 164.756 s；执行 22.726 s。
- 该结果与历史 08A 的成功终态一致（08A：0.184 m / -2.226°），说明修复恢复了原有的 bay03 双锥桶泊车功能。

### 5.3 bay11 不可行路线安全停止：PASS（预期 PARTIAL）

| 项目 | 值 |
|---|---|
| 轮数 / 真实模型请求 | 3 / 3（含 1 次同帧 redecision） |
| 第 1 轮 | 安全执行 4.795 m |
| 第 2 轮 | `w7→bay11_turn`，`safety_precheck`，0 m |
| 第 3 轮 | `no_compatible_route`；redecision `arbitration_refused`；无执行 |
| 最终位姿 | `(-4.285,-11.064)`，yaw `-66.269°`，速度 0 |
| 距 bay11 中心 | 7.277 m |
| `target_identity` | true |
| `stopped` / `stop_stable` | true / true |
| `no_collision` | true |
| 碰撞 | 0 |
| `parking_verdict.ok` | **false（预期，安全拒绝）** |

- `no_unresolved_safety_stop=false` 和 `kernel_execution_completed=false` 是拒绝场景的预期结果，不是导航成功。
- 被阻的 `bay11_turn` 边没有进入执行；Kernel 只执行了第 1 轮已验证的安全段。

---

## 6. 限制与未验证事项

1. **PERF-03 的 LEFT 方向没有在本次修复后再次出现**：修复后的障碍验收第 4 轮模型输出 RIGHT，走 `bypass2_east`；但 `bypass2_left` 与 `bypass2_east` 使用同一 164 点、27.891 m 环线，预算函数对两者相同，新增测试已锁定两条入口的预算 ≥1808 步。若未来再次出现 LEFT，同一预算会生效；但本任务没有强行制造 LEFT 的真实运行。
2. 每个场景只运行一次；没有统计显著性/普遍可靠性结论。
3. GPU 背景负载有波动（本次三次运行 GPU1 均值约 41–46%），端到端 wall time 只作描述，不作严格性能承诺。
4. 未做 thinking-off 对照；生产 `enable_thinking=True` 保持不变。
5. 未修改历史证据；本任务的新运行写入 `docs/evidence/vln-carla-demo-09a/`。
6. 本任务没有修改兄弟仓库 Agent-Kernel，也没有重启任何服务。

---

## 7. 交付物

```text
docs/M1-VLN-CARLA-DEMO-09A-RESULT.md
docs/evidence/vln-carla-demo-09a/
├── no_obstacle_thinking_on/{result.json, kernel_bridge_transactions.jsonl, frames, final_photo, gpu.csv, console.log}
├── obstacle_recovery_thinking_on/{result.json, kernel_bridge_transactions.jsonl, frames, final_photo, gpu.csv, console.log}
├── safe_stop_thinking_on/{result.json, kernel_bridge_transactions.jsonl, frames, final_photo, gpu.csv, console.log}
├── analysis.json        # 三次运行的逐轮决策/预算/执行/判定/GPU
└── environment.json     # HEAD、Taichu、Kernel Host SHA、源码 SHA
```

关键代码：

- `src/vln/carla/parking_control.py:82-148` — 路线感知预算
- `scripts/carla_vln_navigate.py:97,1489-1498` — 停车段应用预算
- `tests/vln/test_carla_parking_control.py` / `test_carla_carpark_parking_scene.py` — 预算回归

---

## 8. 实际执行的测试与命令

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py src/vln/carla/parking_control.py` | 通过 |
| 相关 8 个测试文件 `pytest -q` | **92 passed** |
| 无动态障碍 CARLA 运行 | PASS / goal_reached / 9/9 |
| 双锥桶恢复 CARLA 运行 | PASS / goal_reached / 9/9 |
| bay11 安全停止 CARLA 运行 | PARTIAL / 预期安全拒绝 |

---

## 9. 最终判断

**功能验收：`PASS_WITH_LIMITATIONS`。**

- 已修复明确的预算缺陷；真实无动态障碍和双锥桶恢复闭环均达到泊车目标，独立泊车判定 9/9 通过，0 碰撞。
- 安全停止回归仍正确拒绝不可行 bay11 路线，未绕过解析、仲裁、Kernel 授权或安全门禁。
- 限制是 PERF-03 的 LEFT 入口没有在本次真实运行中再次出现；两侧入口共享同一路线几何与预算函数，单元测试已覆盖，但没有把“LEFT 再次出现”作为本次真实验收样本。
- 生产保持 `enable_thinking=True`；本任务到此停止，不启动 PERF-04。
