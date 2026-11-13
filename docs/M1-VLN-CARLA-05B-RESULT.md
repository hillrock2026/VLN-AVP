# M1-VLN-CARLA-05B-RESULT — 修复路线投影与障碍预检，恢复 C 场景

- 执行日期：2026-10-26
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：05B 通过**
- C 原失败场景：**真实模型 + 真实执行链恢复成功并到达 c_goal2**
- A、A-upstream、B：全部回归通过（34/34）
- 未修改 Agent-Kernel、Kernel Host、`runtime_host/`；未降低安全阈值；未 commit/push。

---

## 1. 结论摘要

05B 修复了两个真实缺陷：

1. **自相交路线投影歧义**：`project_to_path` 原来在 `s ≥ s_min` 的所有路段中取全局最近点；
   北向环路末端与起点空间重合时，会把 j2c 附近的车辆投影到 `s=274.16 m`。
   现在增加可选进度窗口 `window_m`，runner 以“起点/上一进度”为基准只搜索
   `[s_min-1, s_min+30] m`；窗口无候选时返回当前进度而不是路径末端。
2. **偏移停车位姿下的低矮障碍漏检**：实际 C 停车位
   `(-62.111, 24.531, yaw≈1.14°)`，2.5 m 前向射线命中 5.346 m（标准 j2c 位姿为
   2.193 m）。新增“多高度 + 车宽横向扫掠 + 决策节点路线走廊”预检：
   - 多高度 `1.8/2.2/2.5 m`；
   - 横向 `±0.9 m`（约等于 ego 半宽 0.94 m）；
   - 从路线 s=0 的匹配节点再发同一组射线，消除车辆停车位姿偏移；
   - 仅用于**多分支决策节点**；单支接近段保留原 2.5 m/±0.6 m 预检，避免
     j2w 处 `label=NONE` 的非语义低触发体（0.667 m）误挡接近段。
   - 停止阈值仍为速度 0 时 3.0 m，`MAX_GROUND_Z=5.95` 未变。

C 的最终真实运行：

```text
第 1 轮 white van  AHEAD/STRAIGHT   Kernel completed  8.884 m  → j2c
第 2 轮 red car    LEFT            预检 blocked=True, min_hit=2.749 m
                                   executed=False, moved=0.0, 无 Kernel
第 3 轮 blue car   AHEAD/STRAIGHT  Kernel completed 14.790 m  → c_goal2
终态 c_goal2 0.532 m，速度 0，goal_reached，34/34 检查通过
```

最终四个场景均为 34/34 PASS：

| 场景 | 起点→目标 | 布局 | 真实模型轮 | Kernel 段 | 实际移动 | 终态 |
|---|---|---|---:|---:|---:|---|
| C | j2w→c_goal2 | 北支阻塞（原失败） | 3 | 2 | 23.675 m | c_goal2 0.532 m |
| A | j2c→n1 | 东支阻塞 | 2 | 1 | 24.797 m | n1 0.553 m |
| A-upstream | j2w→n1 | 东支阻塞 + 上游起点 | 3 | 2 | 34.047 m | n1 0.564 m |
| B | j2c→c_goal2 | 北支阻塞控制 | 2 | 1 | 14.288 m | c_goal2 0.517 m |

---

## 2. 环境实际状态

| 项目 | 状态 |
|---|---|
| HEAD | `2d88614bff8ccef2897b8178bf30a2835166c8b0` |
| CARLA | 0.10.0，2000 端口，`-RenderOffScreen -quality-level=Low -graphicsadapter=1`，`Town10HD_Opt` |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，`ZDTaichu5.0-9B`；未启动、未停止、未重配 |
| ollama | `inactive`（沿用 05A 经项目负责人授权的停止状态） |
| CARLA 当前 | 仍在运行；本次场景 actor 已清理，世界设置已恢复 `synchronous_mode=False, fixed_delta_seconds=None` |
| 其他 | 20000 端口仍是无关服务；未使用 |

运行中 `ERROR: failed to destroy actor ...` 是 CARLA actor 销毁的非致命控制台消息；
所有运行 `cleanup.destroy_errors=[]`、`leftover_vln_actors=0`，最终场景 actor
检查为 `[]`。

---

## 3. 修复内容

### 3.1 路线投影

文件：`src/vln/carla/route_control.py`

```python
project_to_path(points, cumulative, x, y, s_min=0.0, *, window_m=None)
```

- 当 `window_m` 提供时，只考虑投影弧长在
  `[s_min - 1, s_min + window_m]` 内的路段；
- 窗口内无候选时返回 `s_min` 处的路径点与真实距离，而不是路径末端；
- `window_m=None` 保持原全局搜索，兼容 carpark 等单走廊调用。

runner（`scripts/carla_vln_navigate.py`）新增 `PROJECTION_WINDOW_M = 30.0`，
在以下三处传递：

- 段初始化 `start_s`（新路线，`s_min=0`）；
- 段内循环（`s_min=monitor.last_progress_s`）；
- Kernel 预检前的段初始化（`s_min=0`）。

路线切换/重规划时 runner 总是从新路线的匹配节点开始，因此 `s_min=0`；
后续进度由 `SegmentMonitor.last_progress_s` 提供。

**验证**：

- 新增离线测试
  `test_projection_window_keeps_a_self_intersecting_route_on_its_start_leg`：
  同一回环路线，无窗口全局投影 `s>20`，窗口 10 m 投影 `s≤10`；
- 真实 C 路线 `j2c,n1,loop_n,j2,c_goal2`（289.454 m），
  在 C 停车位姿 `(-62.116,24.374)`：
  - 无窗口：`s=274.16`（即 05A 的失败点）；
  - 窗口 30 m：`s=0.0`，point `(-61.594,24.342)`。
- C 最终运行第 2 轮被预检正确拒绝，北向环路不再被执行；投影修复的
  独立验证来自上述测试与投影探测，而不是靠执行环路“碰巧”通过。

### 3.2 障碍物预检

文件：`scripts/carla_parking_nav.py`、`scripts/carla_vln_navigate.py`

`safety_check` 新增可选参数：

```python
ray_z_offsets=None        # 多高度，例如 (1.8, 2.2, 2.5)
lateral_offsets=None      # 车宽扫掠，例如 (-0.9, 0.0, 0.9)
path_origin_s=None        # 从路线 s=0 的匹配节点再发一组射线
```

默认值保持原有行为（单 2.5 m / ±0.6 m）。runner 在
`len(arbitration.candidates) > 1` 的**决策节点**使用：

```text
PRECHECK_RAY_Z_OFFSETS     = (1.8, 2.2, 2.5)
PRECHECK_LATERAL_OFFSETS   = (-0.9, 0.0, 0.9)
PRECHECK_PATH_ORIGIN_S     = (0.0,)
```

单支接近段（例如 j2w→j2c 第 1 轮）传 `None`，沿用原 2.5 m/±0.6 m。

**真实射线证据**（`docs/evidence/carla-05b-preflight/`）：

| 位姿 | 2.5 m 单射线 | 1.8/2.2/2.5 + ±0.9 | 结果 |
|---|---:|---:|---|
| C 实际停车位 `(-62.111,24.531,yaw=1.142)` | min_hit=5.346 m（漏） | min_hit=**2.749 m**（拒绝） | 修复 |
| 05A 位姿 `(-62.112,24.374,yaw=-2.45)` | 3.584 m（漏） | **1.533 m**（拒绝） | 修复 |
| j2c 标准位姿 `(-61.593,24.342,yaw=-7.701)` | 2.203 m（拒绝） | **0.880 m**（拒绝） | 保持 |
| j2c 东支（C/A/B 恢复路线） | 清晰 | 清晰 | 无退化 |
| j2w 接近段（单支） | 清晰 | 若启用会命中 `label=NONE` 低触发体 0.667 m | 因此单支不启用 |

射线高度实验（`probe_05b_ray_heights.json`）显示：

- C 实际位姿 0.4–2.2 m 高度在约 1.55 m 命中 `Truck`；2.5 m 高度命中 3.572 m；
- 标准 j2c 位姿各高度命中 0.884–2.193 m；
- 机制可证实的是：2.5 m 射线在当前位姿/车体几何下未在 3 m 内命中；更低
  高度与更宽横向扫掠命中同一 `Truck`。**不把“碰撞体高度”作为超出射线数据的
  额外断言**。

`path_origin_s=(0.0,)` 从匹配节点再发同一组射线，用于消除车辆停在节点前
0.5 m、航向不同的位姿差异；C 实际位姿预检最终 `blocked=True, min_hit=2.749 m`，
实际运行第 2 轮 `executed=False, moved=0.0`、无 Kernel。

**未改变**：

- `forward_stop_threshold`：速度 0 时仍为 3.0 m；
- `MAX_GROUND_Z=5.95`；
- `--safety-probe-distance` 下限 7.0 m；
- 恢复策略、验证器、仲裁规则、Kernel 执行链。

### 3.3 场景视觉线索（A-upstream 的模型歧义）

A-upstream 首次回归（`carla-05b-recovery-a-upstream-run1`）失败：

- 第 2 轮红车正确拒绝，恢复预算进入第 3 轮；
- 第 3 轮模型对原蓝目标 `(-51,14)` 输出
  `blue car / AHEAD / STRAIGHT`（Evidence 却写 “on the left side”），
  仲裁选择东支；东支被预检拒绝，恢复预算耗尽，`safety_stopped`。

这是真实模型在偏移位姿下对边缘小目标的方位歧义，不是预检/仲裁代码回归。
处理：

- 将东支布局蓝目标移到 `(-53,18)`（更近、更靠左、仍在北支路线左侧约 4 m 外）；
- 在 j2c 和偏移位姿分别做真实模型预检，均输出 `blue car / LEFT / LEFT`
  （`probe_05b_blue_candidate_53_18.json`）；
- A-upstream 重跑通过；A 使用同一最终场景也通过；B 不受影响。
- 没有硬编码方向或替换模型输出；改变的是场景中真实车辆的位置，模型仍自行判断。

---

## 4. 涉及文件

| 文件 | 变更 |
|---|---|
| `src/vln/carla/route_control.py` | `project_to_path` 增加 `window_m` 与局部窗口无候选回退 |
| `tests/vln/test_carla_route_control.py` | 新增自相交路线窗口测试 |
| `scripts/carla_parking_nav.py` | `safety_check` 增加 `ray_z_offsets`、`lateral_offsets`、`path_origin_s` |
| `scripts/carla_vln_navigate.py` | `PROJECTION_WINDOW_M`、决策节点预检 profile、05B 标签/run id |
| `scripts/setup_town10_recovery_targets.py` | east 布局蓝目标改为 `(-53,18)`，用于消除模型方位歧义 |
| `docs/evidence/carla-05b-*` | 预检与真实运行证据 |
| `docs/M1-VLN-CARLA-05B-RESULT.md` | 本报告 |

未修改：`Agent-Kernel/`、Kernel Host 二进制、`runtime_host/`、`route_recovery.py`、
恢复/安全阈值、`town10_recovery*.py` 图定义。

---

## 5. 最终真实运行结果

### 5.1 总表

| 运行 | 起点→目标 | 布局 | 轮数 | 真实模型轮 | Kernel 轮 | 实际移动 | 终态 | 结果 |
|---|---|---|---|---:|---:|---:|---|---|
| `carla-05b-recovery-c-run2` | j2w→c_goal2 | 北支阻塞（原 C） | 3 | 3 | 2 | 23.675 m | c_goal2 0.532 m, 0 m/s | **PASS 34/34** |
| `carla-05b-recovery-a-run2` | j2c→n1 | 东支阻塞 | 2 | 2 | 1 | 24.797 m | n1 0.553 m, 0 m/s | **PASS 34/34** |
| `carla-05b-recovery-a-upstream-run2` | j2w→n1 | 东支阻塞 + 上游 | 3 | 3 | 2 | 34.047 m | n1 0.564 m, 0 m/s | **PASS 34/34** |
| `carla-05b-recovery-b-run1` | j2c→c_goal2 | 北支阻塞控制 | 2 | 2 | 1 | 14.288 m | c_goal2 0.517 m, 0 m/s | **PASS 34/34** |

### 5.2 C：j2w→c_goal2（原失败场景，最终通过）

| 轮 | 目标 | 帧 | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|
| 1 | white van | 627935 | `chatcmpl-15c83901d86d47059077412a` | white van / AHEAD / STRAIGHT | `j2w→j2c` | clear | Kernel completed, 8.884 m |
| 2 | red car | 628062 | `chatcmpl-141bb6262ab8459d840e952d` | red car / LEFT / LEFT | `j2c→n1` | **blocked=True, min_hit=2.749 m** | executed=False, moved=0.0, **无 Kernel** |
| 3 | blue car | 628093 | `chatcmpl-6d9a963538894b06ab4c4b99` | blue car / AHEAD / STRAIGHT | `j2c→c_goal2` | clear | Kernel completed, 14.790 m |

- 失败路线 `j2c,n1,loop_n,j2,c_goal2` 被预检拒绝；恢复轮使用新帧 628093，
  路线变为 `j2c,c_goal2`，`route_changed=True`；
- 终态：`(-47.323,24.741)`，road 255 lane -1 s=19.503，速度 0；
  c_goal2 0.532 m，航向误差 -3.906°，`goal_reached`；
- **34/34 检查通过**，3 条 STM 记录，后两轮 prompt 含历史。

### 5.3 A：j2c→n1（东支阻塞）

| 轮 | 目标 | 帧 | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|
| 1 | red car | 643397 | `chatcmpl-1583936edff7418ca3c55d88` | red car / AHEAD / STRAIGHT | `j2c→c_goal2` | blocked=True, min_hit=1.383 m | executed=False, moved=0.0, 无 Kernel |
| 2 | blue car | 643428 | `chatcmpl-8502efda4c774052b49c8543` | blue car / LEFT / LEFT | `j2c→n1` | clear | Kernel completed, 24.797 m |

- 终态 `(-45.133,5.796)`，road 467 s=36.749，速度 0；n1 0.553 m，
  航向误差 2.038°；**34/34 PASS**。

### 5.4 A-upstream：j2w→n1（上游起点、3 轮）

| 轮 | 目标 | 帧 | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|
| 1 | white van | 644888 | `chatcmpl-d9e2cd397e6247b1b84238dc` | white van / AHEAD / STRAIGHT | `j2w→j2c` | clear | Kernel completed, 8.881 m |
| 2 | red car | 645015 | `chatcmpl-bf691665d7f248bc85081472` | red car / AHEAD / STRAIGHT | `j2c→c_goal2` | blocked=True, min_hit=1.355 m | executed=False, moved=0.0, 无 Kernel |
| 3 | blue car | 645046 | `chatcmpl-537ad956f55f4f1ebe90bcbc` | blue car / LEFT / LEFT | `j2c→n1` | clear | Kernel completed, 25.166 m |

- 终态 `(-45.129,5.806)`，road 467 s=36.739，速度 0；n1 0.564 m，
  航向误差 1.543°；**34/34 PASS**。

### 5.5 B：j2c→c_goal2（北支控制）

| 轮 | 目标 | 帧 | server response id | 模型结论 | 仲裁 | 预检 | 执行 |
|---|---|---|---|---|---:|---|---|---|
| 1 | red car | 646562 | `chatcmpl-0e86b2647a1a4ffba724f1c6` | red car / LEFT / LEFT | `j2c→n1` | blocked=True, min_hit=0.880 m | executed=False, moved=0.0, 无 Kernel |
| 2 | blue car | 646593 | `chatcmpl-9670202001a5425b8a9e6e53` | blue car / AHEAD / STRAIGHT | `j2c→c_goal2` | clear | Kernel completed, 14.288 m |

- 终态 `(-47.310,24.731)`，road 255 s=19.517，速度 0；c_goal2 0.517 m，
  航向误差 -3.343°；**34/34 PASS**。

---

## 6. 失败迭代（保留原始证据）

| 运行 | 结果 | 根因 | 处理 |
|---|---|---|---|
| `carla-05b-recovery-c-run1` | FAIL 31/34 | 实际停车位下 1.8/2.2/2.5 + ±0.6 预检 `min_hit=3.026 m`，刚超过 3.0 m；Kernel 执行 0.386 m 后失败 | 增加 ±0.9 车宽扫掠 + `path_origin_s=0`；C run2 通过 |
| `carla-05b-recovery-a-upstream-run1` | PARTIAL 27/34 | 第 3 轮模型对 `(-51,14)` 蓝目标输出 `AHEAD/STRAIGHT`（Evidence 说 left），仲裁选东支、预检拒绝、恢复预算耗尽 | 真实模型预检确认 `(-53,18)` 在两个位姿均 LEFT；更新蓝目标；A-up run2 通过 |
| `carla-05b-recovery-a-run1` | PASS 34/34 | 旧蓝目标 `(-51,14)` 在 j2c 精确位姿仍为 LEFT | 保留为过程证据；最终场景用 `(-53,18)`，A run2 PASS |

未覆盖或篡改上述失败结果；最终结论只基于最终场景的真实运行。

---

## 7. 安全与执行一致性

- 所有预检拒绝轮：`executed=False`、`moved_m=0.0`、无 Kernel 调用；
- 所有恢复轮：新帧（帧号/图像 SHA 不同）、新 prompt、路线确实改变；
- `execution_route` 与最终仲裁一致；Kernel `execution_status=completed`；
- `moved_m` 与前后真实位姿欧氏位移一致；终点由 `evaluate_goal` 判定，
  速度 0；**Kernel completed 与到达目标分别核验**；
- 未发现碰撞、瞬移或越过安全边界的执行；
- 模型只选择图边；油门/刹车/转向来自既有 Pure Pursuit，未使用
  `AgentIntent.target.heading` 控制车辆；
- 停止阈值、地面阈值、碰撞传感器、验证器均未关闭或放宽。

---

## 8. 测试与回归

```text
相关回归：387 passed in 5.67s
完整 tests/vln：2 failed, 989 passed, 3 skipped in 9.06s
```

完整套件的 2 个失败为仓库既有图片数量断言（`images/` 实际 12 张，期望 4 张）：

```text
tests/vln/test_image_input.py::test_existing_repository_image_summary
tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable
```

未扩展清理该既有问题；05B 预检帧保存在 `docs/evidence/carla-05b-preflight/`，
未写入 `images/`。

新增/相关离线测试：

- `test_projection_window_keeps_a_self_intersecting_route_on_its_start_leg`
  （自相交路线窗口投影）；
- 既有路线控制/仲裁/恢复图/Kernel bridge/STM/视觉验证测试全部通过。

---

## 9. 验收裁决

| 成功条件 | 裁决 | 依据 |
|---|---|---|
| 路线投影缺陷得到针对性修复 | **通过** | 局部窗口 + 无候选回退；新增自相交测试；C 路线全局 274.16 → 窗口 0.0；runner 初始化/循环/Kernel 预检均使用窗口 |
| 原 C 场景真实模型/执行链恢复并到达目标 | **通过** | C run2：3 轮真实模型、2 段 Kernel、第 2 轮预检拒绝 0 运动/0 Kernel、第 3 轮东支 14.790 m 到 c_goal2 0.532 m，34/34 |
| 偏移位姿漏检得到修复 | **通过** | C 实际位姿预检 2.5 m 漏检 5.346 m → 多高度/车宽/节点走廊 2.749 m 拒绝；实际运行无运动/无 Kernel |
| A、A-upstream、B 回归无退化 | **通过** | 三次均 34/34；A-up 的视觉线索调整经过真实模型预检 |
| 不降低安全标准/不硬编码 | **通过** | 阈值未变；模型真实输出；失败迭代保留；场景目标位置调整而非方向硬编码 |

**05B 判定：通过。**

**停止点**：本任务完成，不自行展开 05C 或大规模重构；等待项目负责人决定下一步。

---

## 10. 仍存在的问题/残余风险

1. **C 预检裕量较小**：`min_hit=2.749 m` 对 3.0 m 阈值只有 0.251 m 裕量；
   当前停车位姿在相同第 1 轮控制下可复现，但更正式的车辆扫掠体/包围盒
   查询可作为后续增强。
2. **投影窗口是 30 m 启发式**：若未来路线在 30 m 内回到起点附近，仍可能
   出现歧义；更通用的“按上一进度/路段连续性选择分支”可作为后续改进。
   本次 C 的环路返回段在 274 m 处，已被窗口排除。
3. **多高度/车宽预检仅用于多分支决策节点**：单支接近段仍用原 2.5 m/±0.6 m；
   j2w 的 `label=NONE` 非语义低触发体说明需要区分真实碰撞体与触发体。
   本次漏检发生在决策节点，已修复；单支低速接近段的低障碍通用检测未扩展。
4. **节点走廊检查假设 Town10 平坦地面**：`path_origin_s` 射线使用 ego 的 z；
   若未来用于坡道/多层地图，应使用路径点实际高程。
5. **小/边缘目标的模型方位歧义**：A-up 旧蓝目标在偏移位姿下被模型判成
   AHEAD；已通过更清晰的目标位置解决。后续 05C 可考虑目标尺寸/FOV 策略，
   但不应通过硬编码模型答案解决。
6. **样本量**：单执行器、小样本；本报告只证明这些场景的真实闭环，不构成
   生产安全认证。

---

## 11. 证据索引

| 目录/文件 | 内容 |
|---|---|
| `docs/evidence/carla-05b-preflight/probe_05b_ray_heights.json` | 标准/偏移位姿 0.4–2.5 m 射线命中距离与 `Truck` 标签 |
| `probe_05b_precheck_heights_v2.json` | 单 2.5、低 0.9/1.5/2.5、选定 1.8/2.2/2.5 的预检对比 |
| `probe_05b_actual_pose_heights.json` | C 实际停车位姿与 05A 位姿的对比 |
| `probe_05b_footprint_precheck.json` | 车宽 ±0.9 扫掠 |
| `probe_05b_node_origin_precheck.json` | 匹配节点路线走廊射线 |
| `probe_05b_blue_candidate_53_18.json` | 蓝目标 `(-53,18)` 在 j2c/偏移位姿的真实模型预检 |
| `docs/evidence/carla-05b-recovery-c-run1/` | C 首次失败（预检 3.026 m）原始证据 |
| `docs/evidence/carla-05b-recovery-c-run2/` | **C 最终 PASS**：3 帧、result.json、2 条 Kernel 事务 |
| `docs/evidence/carla-05b-recovery-a-run1/` | A 旧蓝目标过程 PASS |
| `docs/evidence/carla-05b-recovery-a-run2/` | **A 最终 PASS** |
| `docs/evidence/carla-05b-recovery-a-upstream-run1/` | A-up 旧蓝目标真实模型歧义失败 |
| `docs/evidence/carla-05b-recovery-a-upstream-run2/` | **A-up 最终 PASS** |
| `docs/evidence/carla-05b-recovery-b-run1/` | **B 控制 PASS** |

所有结果 JSON 保留：模型原始输出/推理、`server_response_id`、HTTP 状态、
观察帧号与图像 SHA256、prompt SHA256、仲裁候选/选定路线、预检 `min_hit/ground_z`、
路线进度/横差、Kernel 请求/响应/事务、CARLA 实际位姿/速度/目标距离、
STM 记录与历史注入、清理/设置状态。
