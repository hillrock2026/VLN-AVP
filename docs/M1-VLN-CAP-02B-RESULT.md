# M1-VLN-CAP-02B-RESULT — 真实模型决策一致性修复与闭环泊车

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
> **CAP-02C 后续（2026-10-29）**：w7 的 `AHEAD/STRAIGHT` 与唯一可达 `RIGHT` 冲突已通过“视觉位置/路线动作独立 + 停车弧继续执行”解决；`w6→bay11_slot` 已完成真实闭环泊车，独立泊车判定 9/9、0 碰撞。详见 `docs/M1-VLN-CAP-02C-RESULT.md`。

- **最终状态：PARTIAL。** 已定位并修复 CAP-01 A 原始 `RIGHT/STRAIGHT` 矛盾的 prompt 语义根因；真实运行首轮现在输出 `RIGHT/RIGHT`，严格解析通过并完成 1 段 Kernel 执行。但随后在 `w7` 出现新的视觉目标歧义：模型坚持 `AHEAD/STRAIGHT`，而唯一可达 bay11 的边是 `RIGHT`；重决策仍为 `STRAIGHT`，系统安全停止，未完成泊车。未放宽解析、仲裁、授权或安全阈值。

---

## 1. 根因

### 1.1 已证实事实

1. `Relative position` 在 prompt 第三步定义为“目标在当前画面中的位置”；`Next direction` 在第四步定义为“下一步离散导航方向”。两者不是同一个字段，但解析器 `verify_visual_decision` 通过 `POSITION_TO_DIRECTION` 强制要求
   `LEFT→LEFT`、`RIGHT→RIGHT`、`AHEAD→STRAIGHT`。
2. CAP-01 A 的真实输出为：

```text
Relative position: RIGHT
Next direction: STRAIGHT
```

模型在第四步解释为“从当前通道直行可接近 B1 区域，因此选择 STRAIGHT”；它把 `Next direction` 理解成了“接近目标的总体方向”，而不是“当前决策点应执行的下一段路线转向”。

3. 严格解析器因此拒绝：
   `VisualDecisionValidationError: the answer contradicts itself: Relative position 'RIGHT' does not correspond to Next direction 'STRAIGHT'`。

4. 用同一张 CAP-01 A 原始帧和同一真实模型做 prompt 诊断（无车辆运动）：

| prompt | 真实模型输出 | 解析结果 |
|---|---|---|
| CAP-01 A 原始 prompt | `RIGHT / STRAIGHT` | 严格解析拒绝（复现历史失败） |
| 增加字段语义说明 | `RIGHT / RIGHT` | 通过解析与验证 |
| 增加路线事实 | `RIGHT / RIGHT` | 通过解析与验证 |

5. 增加字段语义说明后，真实 CARLA 首轮输出 `RIGHT/RIGHT`，仲裁选中 `w6→w7`（-14.015° RIGHT），Kernel `parking.move` completed，车辆移动 1.428 m。原始 `w6` 矛盾已被真实闭环验证消除。

6. 在第二轮 `w7`，真实模型输出 `AHEAD/STRAIGHT`，理由是“前方通道尽头立柱上清晰可见 B1”；但该决策点的路线事实为：

```text
w7→bay11_turn: RIGHT, -114.698°, reachable to bay11
w7→w8: RIGHT, -18.079°, not reachable to bay11
w7→w6: BEHIND
```

`STRAIGHT` 没有可达边，仲裁返回 `no_compatible_route`。一次同帧重决策仍输出 `AHEAD/STRAIGHT`，`arbitration_refused`，未执行、0 碰撞。

7. `w7` 的真实帧中存在多个 B1 标识；模型选择的是前方立柱上的 B1，而不是右转分支内与 bay11 对应的目标。使用“方向必须可达”“多目标优先选择可达分支”等诊断性 prompt 约束后，真实模型仍输出 `STRAIGHT`（见 `diagnostics/w7_route_constraint_probe.json`、`w7_disambiguation_probe.json`）。

### 1.2 判断

- **原始失败的根因**：prompt 对 `Next direction` 的语义说明不足，模型把“目标大致方位/接近方向”当成“当前决策点的下一段可执行路线方向”。不是图像不足、不是解析器把非法组合误判为矛盾；解析器的严格一致性规则保持不变。
- **当前阻塞**：不是同一个 parser 矛盾，而是 `w7` 的多 B1 目标歧义与路线冲突。模型能给出内部一致（`AHEAD/STRAIGHT`）的视觉判断，但该方向没有可达 bay11 的边。系统正确拒绝执行。
- **未证明**：该 prompt 修复能否泛化到其他起点/目标或其他多标识场景；本轮只验证 `w6→bay11`。

---

## 2. 最小修复

### 2.1 代码

| 文件 | 改动 |
|---|---|
| `src/vln/vlm/nav_prompt.py` | 新增可选参数 `clarify_decision_fields`（默认 `False`，历史 prompt 字节不变）；启用时在结论块前加入字段语义规则，明确 `Relative position` 是画面位置、`Next direction` 是当前决策点的下一段可行驶路线方向 |
| `scripts/carla_vln_navigate.py` | `_prompt_for` 启用 `clarify_decision_fields=True` |
| `src/vln/carla/route_redecision.py` | 重决策 prompt 同样启用该字段说明 |
| `tests/vln/test_nav_prompt.py` | 新增 3 个测试：默认不出现、启用后出现、非 bool 拒绝、其他 variant 不受影响 |
| `tests/vln/test_visual_decision.py` | 加入 CAP-01 A 的 `RIGHT/STRAIGHT` 回归用例；旧矛盾仍被严格拒绝 |
| `tests/vln/test_carla_route_redecision.py` | 断言重决策 prompt 包含字段语义说明 |

说明：`src/vln/vlm/nav_prompt.py` 在当前工作树中已有与本任务无关的未提交 `route_context/context_note` 改动；本任务只新增 `clarify_decision_fields` 相关行，未覆盖或回滚已有改动。

### 2.2 未改动

- 未修改 `POSITION_TO_DIRECTION` 或任何严格解析规则。
- 未修改 `AgentIntent v1`、导航 adapter、路线仲裁、Kernel 授权、安全预检、安全停车、独立泊车判定。
- 未修改 `segment_nodes` 默认值、`enable_thinking` 默认值、目标定义或地图。
- 没有自动把 `STRAIGHT` 改成 `RIGHT`，也没有跳过模型或路线仲裁。

---

## 3. 自动化测试

```text
python -m pytest -q tests/vln/test_nav_prompt.py \
  tests/vln/test_visual_decision.py \
  tests/vln/test_carla_route_redecision.py
218 passed

python -m pytest -q tests/vln/test_nav_execution.py \
  tests/vln/test_offline_e2e.py tests/vln/test_nav_adapter.py \
  tests/vln/test_planner_bridge.py tests/vln/test_carla_observation.py \
  tests/vln/test_visual_loop_inputs.py
183 passed

python -m pytest -q tests/vln
2 failed, 1102 passed, 3 skipped
```

2 个失败均为既有、与本任务无关的 `images/` 数量断言（实际 12 张、旧断言 4 张）：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

关键回归：

- CAP-01 A 的 `RIGHT/STRAIGHT` 仍被严格解析拒绝；
- 合法且一致的 `RIGHT/RIGHT` 仍通过；
- 重决策 prompt 确实带上了字段语义说明；
- 默认 prompt 的历史字节保持不变。

---

## 4. 真实 CARLA 闭环结果

### 4.1 配置

- 场景：`carpark_parking`，`UndergroundCarPark`
- 起点/目标：`w6 → bay11_slot`
- `segment_nodes=1`，FOV `70`，thinking-off，`max_new_tokens=4096`，`timeout=360`
- CARLA `127.0.0.1:2000`、Taichu `127.0.0.1:8100`、Kernel Host `m1-vln-carla-02-build/kernel_host` 均未重启
- run_id：`carla-cap02b-A-fixed-w6-bay11-carpark_parking-20261029T015527Z`
- 说明：本次命令使用 `--rounds 4`（CAP-01 A 原配置为 3）；失败发生在第 2 轮，未触及轮次上限，不影响失败层级判断。

### 4.2 实际过程

| 轮次 | 模型输出 | 仲裁 | 执行 | 后状态 |
|---|---|---|---|---|
| 1 | `RIGHT/RIGHT` | 选中 `w6→w7`，RIGHT -14.015° | Kernel completed，1.428 m | `(-4.687,-11.268)`，yaw -64.490° |
| 2 | `AHEAD/STRAIGHT` | `no_compatible_route`（唯一可达边 RIGHT） | 未执行 | 保持原位 |
| 2 重决策 | `AHEAD/STRAIGHT` | `arbitration_refused` | 未执行 | 保持原位 |

- 最终：`task_status=parking_not_confirmed`，距 bay11 目标 `6.848 m`，航向误差 `115.510°`，0 碰撞。
- 泊车判定：`ok=false`（位置/航向/完整车体/未解决安全停止/Kernel 完成项不满足）。
- 时间：任务墙钟 `26.643 s`，模型累计 `15.084 s`，执行 `1.151 s`。
- 证据：`docs/evidence/vln-carla-cap-02b/A_fixed_w6_bay11/result.json`、两张轮次真实图像、`kernel_bridge_transactions.jsonl`、控制台日志、最终照片；摘要/复现/改动见同目录 `run_summary.txt`、`repro_commands.txt`、`code_change.txt`。

### 4.3 诊断证据

真实模型、无车辆运动的 prompt 诊断保存在：

```text
docs/evidence/vln-carla-cap-02b/diagnostics/prompt_probe.json
docs/evidence/vln-carla-cap-02b/diagnostics/w7_redecision_probe.json
docs/evidence/vln-carla-cap-02b/diagnostics/w7_route_constraint_probe.json
docs/evidence/vln-carla-cap-02b/diagnostics/w7_disambiguation_probe.json
```

这些诊断只用于定位失败层级，不作为闭环成功证据。

---

## 5. 安全链

- 严格解析未被放宽；CAP-01 A 的 `RIGHT/STRAIGHT` 旧案例仍被拒绝。
- 路线仲裁完整：`w7` 的 `STRAIGHT` 没有可达边，系统拒绝执行，未授权 Kernel。
- 第一段真实运动由 Kernel `parking.move` 授权并 `completed`；重决策/拒绝轮没有 Kernel 事务。
- 0 碰撞；车辆在拒绝后保持停止。
- 未重启服务；未 commit/push；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 6. 限制

1. **闭环未完成**：`w7` 多 B1 目标歧义导致 `AHEAD/STRAIGHT` 与唯一可达 `RIGHT` 分支冲突；真实模型在重决策和两种诊断性约束下仍坚持 `STRAIGHT`。
2. **目标消歧未解决**：本轮没有用硬编码方向、路线覆盖或目标特例来强制 `RIGHT`；因此没有完成 bay11 泊车。
3. **单场景**：只验证 `w6→bay11`，未重复运行，未覆盖其他起点/目标。
4. **prompt 修复的边界**：字段语义说明解决了原始 `w6` 矛盾，但不能替代多目标视觉消歧或路线可行性判断。
5. CAP-01 C（起点航向与路线方向冲突）不在本任务范围，仍未修复。

---

## 7. 最终状态

**PARTIAL。**

已完成：

- 查明并修复 CAP-01 A 原始矛盾的真实根因（prompt 字段语义不清）；
- 严格解析保持不变；
- 真实模型在首轮输出 `RIGHT/RIGHT`，通过验证、仲裁和 Kernel 执行；
- 新增针对性测试和相关回归通过；
- 安全停止、0 碰撞、无授权绕过。

未完成：

- `w6→bay11` 的真实闭环泊车；
- `w7` 多 B1 目标歧义与路线冲突的解决；
- 该修复在其他起点/目标上的泛化验证。
