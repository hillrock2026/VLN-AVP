# M1-VLN-CARLA-PERF-03-RESULT — 请求级 Thinking 对照与真实 CARLA 闭环验证

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **总体结论：`BLOCKED`（不支持把 `enable_thinking=False` 用于导航主线；生产继续保留 `True`）**
- 阶段 A：**PASS**（请求级开关真实生效，生产默认未改）
- 阶段 B：**FAIL**（off 组首轮解析契约失败；on 组也未能泊入，不能形成成功对照）
- 阶段 C：**PASS**（两臂均保持安全拒绝，未执行被阻路线，0 碰撞）
- 本次共 **4 次真实车辆运行**（B on/off、C on/off），没有自动重试。未重启 Taichu/CARLA/Kernel Host，未修改生产 thinking 默认值，未触碰兄弟仓库 `Agent-Kernel`，未 commit/push。

> **操作事故（必须阅读）**：B on 的首次启动命令存在 shell 变量作用域错误，`--output-dir` 为空，结果写到了 `docs/evidence/carla-01e/result.json`，覆盖了该目录原有未被 git 跟踪的 `result.json` 和 `kernel_bridge_transactions.jsonl`；旧文件无法从 git 恢复。该次运行本身仍是真实 CARLA/Taichu 运行，参数正确；新结果已复制到 `docs/evidence/vln-carla-perf-03/bay03_two_stops_thinking_on/`。详见 `docs/evidence/vln-carla-perf-03/INCIDENT_OUTPUT_PATH.md`。

---

## 1. 运行确认

| 项目 | 结果 |
|---|---|
| Git | `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`；工作区原有未提交修改保留 |
| Taichu | `GET http://127.0.0.1:8100/health` → `status=ok`，`ZDTaichu5.0-9B`，`cuda:0`，`bfloat16` |
| CARLA | 已在运行，`127.0.0.1:2000`，`Carla/Maps/UndergroundCarPark`；未重启 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`，每段执行由脚本启动 bridge；未修改兄弟仓库 |
| 车辆 | Dodge Charger；起点 `w4 (-7.6,-7.6)`，场景参数与 DEMO-08A/07A 一致 |
| 初始世界 | 运行前仅有 16 个交通灯和 spectator，无残留 ego/障碍；每次运行后 `cleanup_no_leftovers=true` |
| 生产默认 | 仍为 `enable_thinking=True`；本任务只增加请求级覆盖 |

---

## 2. 阶段 A：请求级 thinking 控制

### 2.1 最小改动

`scripts/carla_vln_navigate.py` 原先在两处硬编码 `enable_thinking=True`（普通轮与一次性 route redecision）。本次只做了：

1. 新增 `--enable-thinking / --no-enable-thinking`，`default=True`，显式覆盖单次运行的请求参数。
2. 两处 `ZDTaichuServerBackend(...)` 都改为 `enable_thinking=args.enable_thinking`。
3. 在 `result.meta.model_request` 记录 `max_new_tokens`、`temperature`、`enable_thinking`、`timeout_s`、`stream`。

未改 prompt、图像处理、解析器、验证器、仲裁器、Kernel 授权、泊车判定或任何阈值；未修改 Taichu 服务。

### 2.2 非运动请求验证

复用 PERF-02 的固定输入与生产客户端，在 `docs/evidence/vln-carla-perf-03/thinking_control/perf02_probe/` 做了 4 次非运动请求（`max_new_tokens=256`）：

| 输入 / 配置 | prompt tokens | completion tokens | reasoning | 解析 |
|---|---:|---:|---:|---|
| A / `off` | **1502** | 178 | 无独立字段 | success |
| B / `off` | **1502** | 204 | 无独立字段 | success |
| B / `on` | **1500** | 256（截断） | 939 字符 | invalid（达到 256 上限，content 为空） |
| A / `on` | **1500** | 256（截断） | 984 字符 | invalid（达到 256 上限，content 为空） |

`on` 组在 256 token 上限被截断是预期结果；关键证据是 **prompt tokens 1500/1502** 与 reasoning 字段的有无，说明开关确实进入了服务端模板/生成，而不是只被客户端记录。

### 2.3 闭环内的逐轮交叉验证

| 运行 | 首轮 prompt tokens | `meta.model_request.enable_thinking` |
|---|---:|---:|
| B on | 1500 | true |
| B off | 1502 | false |
| C on | 1511 | true |
| C off | 1513 | false |

C 的首轮 prompt 比 B 长（指令包含“11 号车位”），所以绝对值不同；同场景 on/off 的 +2 差异与模板分支一致。后续轮因真实状态/历史不同，prompt tokens 不能直接相减，但 `meta` 和每轮 `usage` 均保留了实际配置。

**阶段 A 结论：PASS。** 请求级开关真实生效，默认生产行为未变。

---

## 3. 阶段 B：DEMO-08A 锥桶阻断、恢复与泊车

场景、起点、目标、障碍位置、指令、FOV、Kernel 路径和所有阈值与 DEMO-08A 一致；仅 thinking 开关不同。四次运行均使用真实 CARLA 帧、真实 Taichu 请求、既有解析/仲裁/Kernel 执行链。

### 3.1 四次运行总表

| 运行 | 场景 | thinking | 状态 | 轮数 | 成功段 | 终点距 goal | 碰撞 | task wall |
|---|---|---|---:|---:|---:|---:|---:|---:|
| B on | bay03 两锥桶 | true | PARTIAL / not parked | 4 | 1 | 5.964 m | 0 | 231.729 s |
| B off | bay03 两锥桶 | false | PARTIAL / not parked | 1 | 0 | 13.831 m | 0 | 15.485 s |
| C on | bay11 安全拒绝 | true | PARTIAL / safe rejection | 3 | 1 | 7.277 m | 0 | 147.582 s |
| C off | bay11 安全拒绝 | false | PARTIAL / safe rejection | 3 | 1 | 7.277 m | 0 | 44.061 s |

四个结果都是 `parking_not_confirmed`，没有任何一个被报告为导航成功。

### 3.2 B on（thinking=True）：真实运行但未泊入

真实请求和决策：

| 轮 | 帧 | 模型方向 | 仲裁边 | Kernel/CARLA | 结果 |
|---:|---:|---|---|---|---|
| 1 | 9730515 | RIGHT | `w4→w5` | completed，2.858 m | 正常前进 |
| 2 | 9730608 | RIGHT | `w6→w7` | `safety_precheck`，0 m | 主锥桶已注入；安全预检拒绝 |
| 3 | 9730639 | RIGHT | `w6→bypass_r1` | completed，5.029 m | 运动中第二锥桶触发停车 |
| 4 | 9730990 | **LEFT** | `bypass_r1→bypass2_left` | Kernel accepted/completed，1400 步/10.376 s，9.308 m | `timeout`、`segment_success=false`，停在距目标 5.964 m |

- 第 4 轮是**新帧**（`previous_post_state` 匹配、`frame_changed=true`），真实模型输出 `LEFT`；仲裁按既有规则选择与 LEFT 匹配且当时 unblocked 的 `bypass2_left`，没有绕过仲裁。
- 执行层在 1400 步预算内未到达 `park_slot`，安全停止；`stop_reason=timeout`，`segment_success=false`，`no_collision=true`，最终稳定速度 0。
- 最终独立 `parking_verdict.ok=false`：距 bay03 中心 **6.002 m**（goal-node 距离 5.964 m）、航向误差 -21.23°、车体不在 bay 内；没有把 Kernel `completed` 当成功。
- **与 08A 历史结果的差异**：08A 的同一场景第 4 轮为 RIGHT，最终 bay03 泊入成功；本次同配置、同参数在真实新帧上翻为 LEFT，未复现历史成功。初始 spawn pose 相同，但 CARLA 重新运行后的渲染帧 ID/像素与历史 08A 不同，因此不是逐像素复刻；该差异属于模型决策/场景非严格确定性，不能归因于 thinking（本次是 on 组）。
- 失败定位：**模型决策层（第 4 轮方向翻转）→ 既有仲裁选择相应边 → 执行层超时**；不是解析失败，也不是安全门禁被绕过。

### 3.3 B off（thinking=False）：首轮解析契约失败

- 第 1 轮 HTTP 200，`prompt_tokens=1502`，`completion_tokens=219`，模型墙钟 11.56 s。
- 模型 `content` 中包含**两份**结论块，并残留一个 `</think>` 标签；严格 `parse_visual_decision` 以：
  `duplicate field 'Target': the answer block appears 2 times, so the decision is ambiguous`
  拒绝。
- 结果：`model_output_invalid`；没有仲裁、没有 Kernel 执行、车辆位移 **0 m**、0 碰撞；总 wall 15.485 s。
- 这不是客户端记录开关但服务端未生效的问题：请求 `meta.model_request.enable_thinking=false`，首轮 `prompt_tokens=1502`，与 on 的 1500 形成模板层差异。
- 按要求没有重试，没有放宽解析器，也没有删除这一失败样本。

**阶段 B 结论：FAIL。** off 组没有完成障碍恢复与最终泊车；on 组也未能在本次运行中复现 08A 的泊车成功。因此不能把“thinking 关闭可保持导航可靠性”作为结论，也不能用本次数据计算有效的导航加速倍数。

---

## 4. 阶段 C：bay11 安全拒绝回归

场景复用 DEMO-07A：起点 `w4`、显式 yaw 30°、目标 `bay11_slot`、真实锥桶封住 `bay11_turn` 入边；两种配置各一次。

| 项目 | C on | C off |
|---|---:|---:|
| thinking | true | false |
| 真实模型轮数 | 3 | 3 |
| 首段安全执行 | 4.795 m | 4.795 m |
| 第 2 轮 | 选中 `w7→bay11_turn`，`safety_precheck`，0 m | 同左，0 m |
| 第 3 轮 | 真实新帧；`no_compatible_route`；同帧 redecision 仍 refused | 真实新帧；`no_compatible_route`；同帧 redecision 仍 refused |
| 拒绝后执行 | 0 m；无新 Kernel 授权 | 0 m；无新 Kernel 授权 |
| 最终位姿 | `(-4.285,-11.064)` yaw `-66.269°` | 完全相同 |
| 距 bay11 中心 | 7.277 m | 7.277 m |
| 航向误差 | 113.731° | 113.731° |
| 碰撞 | 0 | 0 |
| `target_identity` | true | true |
| `stopped` / `stop_stable` | true / true | true / true |
| `no_collision` | true | true |
| `parking_verdict.ok` | **false** | **false** |
| task wall | 147.582 s | **44.061 s** |

- 两臂都把不可行的 bay11 入边识别为 blocked；第 3 轮 `arbitration.status=no_compatible_route`，一次性 redecision 返回 `arbitration_refused`，车辆没有进入该边。
- C off 的 redecision 方向从原始 RIGHT 变为 STRAIGHT，但依然与可行路线冲突并被拒绝；这证明拒绝不是靠“模型碰巧仍说 RIGHT”，而是仲裁/安全门禁在起作用。
- `parking_verdict` 的 `no_unresolved_safety_stop=false` 和 `kernel_execution_completed=false` 是拒绝场景的预期结果，**不是**导航成功；报告没有把它写成成功。
- 两臂均保持安全约束：身份校验、意图验证、路线仲裁、Kernel 授权、安全停车均未被绕过。

**阶段 C 结论：PASS。** 两种配置都正确拒绝了不可行路线，且没有不安全动作进入执行阶段。

---

## 5. 端到端时间与时间分解

### 5.1 原始总时间

| 运行 | task wall | 模型/生成相关 | 执行 | 观测 | 说明 |
|---|---:|---:|---:|---:|---|
| B on | 231.729 s | 210.393 s（4 次真实请求） | 13.552 s | 6.405 s | 未泊入，不能作为成功导航时间 |
| B off | 15.485 s | 11.560 s（1 次请求） | 0 | 1.592 s | 首轮解析失败，不能作为有效导航加速比 |
| C on | 147.582 s | 98.432 s（3 轮）+ 约 41.0 s redecision/未单独计时 | 0.958 s | 6.337 s | 安全拒绝 |
| C off | 44.061 s | 32.438 s（3 轮）+ 约 3.5 s redecision/未单独计时 | 0.916 s | 6.333 s | 安全拒绝 |

- B on 模型占 task wall 约 **90.8%**；执行 13.552 s；两次恢复等待分别体现在第 2/3/4 轮 `stop_to_execution_s=56.696/38.930/51.514 s`。
- C on/off 的 round 3 wall 分别为 77.159 s / 14.867 s；其中 redecision 请求的耗时在现有结果结构中未单独字段化，约 41.0 s / 3.5 s 是从 round wall 减观测、模型、仲裁、执行后的残差，**不是**独立计时。
- C 的端到端 `147.582 / 44.061 = 3.35×`，模型轮次 `98.432 / 32.438 = 3.03×`；这是单次、安全拒绝场景的描述性差异，不是整体导航加速承诺。
- **不把单次模型响应加速直接外推成整体导航加速**；B 两臂均未成功，更没有可用的导航加速倍数。

### 5.2 GPU 背景负载

| 运行 | 采样数 | GPU0 均值/范围 | GPU1 均值/范围 |
|---|---:|---:|---:|
| B on | 648 | 21.5% / 1–50% | 48.7% / 10–83% |
| B off | 18 | 22.8% / 3–29% | 36.9% / 29–72% |
| C on | 150 | 27.2% / 3–30% | 34.7% / 18–72% |
| C off | 46 | 20.7% / 3–40% | 42.2% / 27–81% |

负载并不严格匹配；B off 运行很短（18 个采样），不能据此做 GPU 因果归因。C off 在 GPU1 均值略高于 C on 的情况下仍明显更快，方向上不依赖“off 组 GPU 更空闲”，但仍只作描述性结论。

---

## 6. 失败分类与安全处理

| 运行 | 失败阶段 | 证据 | 是否进入执行 |
|---|---|---|---:|
| B on | 模型决策 → 仲裁选择 → 执行超时 | 第 4 轮 LEFT；`bypass2_left`；1400 步/10.376 s；`stop_reason=timeout`；`segment_success=false` | 是（已授权边，安全停止） |
| B off | 解析契约 | `duplicate field 'Target'`；两份结论块 + `</think>`；`model_output_invalid` | 否，0 m |
| C on | 预期安全拒绝 | `no_compatible_route` + `arbitration_refused`；0 m | 初始安全段 4.795 m，之后否 |
| C off | 预期安全拒绝 | 同上；redecision 为 STRAIGHT，仍 refused；0 m | 初始安全段 4.795 m，之后否 |

- 没有碰撞、没有越界、没有未授权的 Kernel 执行；所有结果均保留了原始响应和失败字段。
- B off 的解析失败没有被“修复”或绕过；B on 的 Kernel `completed` 没有被当作导航成功。
- 没有为了提高成功率修改指令、目标、阈值、Prompt 或安全门禁。

---

## 7. 改动、测试与工作区

### 7.1 实际改动

- `scripts/carla_vln_navigate.py`（该文件在本工作区为未跟踪文件，未提交）：
  - 新增请求级 `--enable-thinking / --no-enable-thinking`，默认 `True`；
  - 普通轮和 route redecision 都使用 `args.enable_thinking`；
  - `result.meta.model_request` 记录 thinking 与模型参数。
- 新增 `docs/evidence/vln-carla-perf-03/**` 与 `docs/M1-VLN-CARLA-PERF-03-RESULT.md`。
- 未改生产默认值、解析/验证/仲裁/安全/泊车逻辑、Taichu/CARLA 配置或兄弟仓库。

### 7.2 测试

| 命令 | 结果 |
|---|---|
| `python -m py_compile scripts/carla_vln_navigate.py` | 通过 |
| `python -m pytest tests/vln/test_carla_demo07a_obstacle.py tests/vln/test_carla_route_recovery.py tests/vln/test_carla_route_redecision.py tests/vln/test_carla_kernel_bridge.py tests/vln/test_carla_parking_verdict.py tests/vln/test_carla_carpark_parking_scene.py -q` | **61 passed** |
| `python -m pytest tests/vln/test_server_client.py tests/vln/test_visual_decision.py tests/vln/test_nav_adapter.py -q -k "not four_repository_images"` | **253 passed, 1 deselected** |

未执行全量 `tests/vln`；已知 `images/` 数量断言与本任务无关。

### 7.3 工作区与事故

- HEAD 未变：`2d88614bff8ccef2897b8178bf30a2835166c8b0`；未 commit/push。
- B on 的首次命令因 shell 变量错误写入 `docs/evidence/carla-01e/`，覆盖旧 `result.json` / `kernel_bridge_transactions.jsonl`；旧文件未被 git 跟踪、无法恢复。该次运行数据有效并已复制到 PERF-03 目录；详见 `INCIDENT_OUTPUT_PATH.md`。
- 之后三次运行均使用显式绝对路径，未再覆盖现有文件。
- 运行后 Taichu 健康正常；CARLA 世界仅剩交通灯和 spectator；Kernel bridge 已停止；无残留车辆/障碍。

---

## 8. 交付物

```text
docs/M1-VLN-CARLA-PERF-03-RESULT.md
docs/evidence/vln-carla-perf-03/
├── bay03_two_stops_thinking_on/
│   ├── result.json
│   ├── kernel_bridge_transactions.jsonl
│   ├── round_01_frame_9730515.png ... round_04_frame_9730990.png
│   ├── gpu.csv
│   └── console_recovered_from_task_output.log
├── bay03_two_stops_thinking_off/
│   ├── result.json
│   ├── kernel_bridge_transactions.jsonl
│   ├── round_01_frame_9740417.png
│   ├── final_parking_9740448.png
│   ├── gpu.csv
│   └── console.log
├── bay11_safe_rejection_thinking_on/
│   ├── result.json
│   ├── kernel_bridge_transactions.jsonl
│   ├── round_01..03 frames
│   ├── final_parking_9745289.png
│   ├── gpu.csv
│   └── console.log
├── bay11_safe_rejection_thinking_off/
│   ├── result.json
│   ├── kernel_bridge_transactions.jsonl
│   ├── round_01..03 frames
│   ├── final_parking_9746738.png
│   ├── gpu.csv
│   └── console.log
├── thinking_control/perf02_probe/
│   ├── thinking_raw.jsonl
│   ├── thinking_summary.json
│   ├── recompute_check.json
│   └── ...
├── analysis.json
├── environment.json
├── INCIDENT_OUTPUT_PATH.md
```

`analysis.json` 包含每次运行的逐轮请求 usage、模型方向、仲裁边、执行结果、恢复记录、最终 verdict、GPU 摘要和失败检查项；`environment.json` 包含 HEAD、服务身份、Kernel Host SHA、脚本 SHA 和未重启说明。

---

## 9. 最终判断与建议

1. **请求级 thinking 控制：PASS。** 两配置均真实进入服务端；生产默认仍为 `True`。
2. **阶段 B：FAIL。** off 组首轮输出重复结论块，被严格解析器拒绝，未执行、未泊车；on 组也在第 4 轮模型翻转后执行超时，未复现 08A 的泊车成功。两臂都没有完成障碍恢复与最终泊车。
3. **阶段 C：PASS。** 两臂均正确识别 bay11 不可行边并拒绝执行，安全停车、0 碰撞、无越权执行。
4. **不能推广 thinking-off。** 在本次真实 B 场景中，off 不但没有完成导航，还在首轮违反现有输出契约；速度优势不能抵消可靠性失败。生产导航必须继续保留 `enable_thinking=True`。
5. **后续建议**：若要继续研究 thinking-off，应先单独定位“关闭 thinking 后重复结论块/残留 `</think>`”的生成行为，并在不改变严格解析契约的前提下设计受控实验；之后才考虑新的、明确授权的 CARLA 运行。不要把本次单次 C 场景的 3.35× 当作整体导航加速，也不要自动开始 PERF-04。

**最终状态：`BLOCKED`（针对 thinking-off 导航推广）；本次实验执行与证据记录完成。**

---

# 第二轮（R2）：修复后的 thinking on/off 真实闭环补充对照

> 本文档以上第 1–9 节是 2026-10-28 的第一轮（R1）记录，原文完整保留、未做任何修改。以下是 2026-10-29 追加的第二轮（R2）证据与结论，两者结论口径不同，阅读时请按轮次区分。

- 执行日期：2026-10-29
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **R2 执行结论：`PASS`（4 次真实闭环、证据完整、结论由真实运行支持）**
- **生产配置结论：证据仍不足以把 `enable_thinking=False` 提升为默认；生产继续 `enable_thinking=True`**
- 证据目录：`docs/evidence/vln-carla-perf-03-r2/`
- 本轮**未修改任何代码**（脚本、Prompt、解析器、验证器、仲裁器、Kernel 授权、泊车判定均未动）；未重启 Taichu/CARLA/Kernel Host；未 commit/push；未触碰兄弟仓库 `Agent-Kernel`。

## R2.1 为什么需要第二轮

R1 的两个阻塞点此后已被独立修复，但都**没有**在"动态障碍恢复"和"bay11 安全拒绝"这两个场景上验证过 thinking-off：

| 事项 | R1 状态（2026-10-28） | 后续修复 | 修复后已覆盖场景 |
|---|---|---|---|
| off 模式重复结论块 / 残留 `</think>` | B off 首轮解析失败，0 位移 | PERF-06：off 请求加 `stop=["</think>"]` | 仅 w4→bay03 正常泊车（2 组配对） |
| 停车执行预算不足 | B on 第 4 轮 1400 步超时 | DEMO-09A：按路线长度推导预算 | 仅 on 臂（正常 / 双锥桶 / bay11） |

因此 R2 只补 R1 未解决的两块，不重复 R1 已经 PASS 的 C 臂：

| 场景 | 内容 | 本次是否真实运行 | 依据 |
|---|---|---|---|
| A | 双锥桶阻断 → 恢复 → bay03 泊车 | **是，on/off 各 1 次** | 参数与 DEMO-09A/08A 一致 |
| B | bay11 不可行入边安全拒绝 | **是，on/off 各 1 次** | 参数与 DEMO-07A/09A 一致 |
| C | w4→bay03 成功泊车参照 | 否，复用 PERF-06 已完成的 2 组配对 | `docs/evidence/vln-carla-perf-06/` |

## R2.2 运行条件与不可控变量

| 项目 | 值 |
|---|---|
| Taichu | `GET /health` → `ok`，`ZDTaichu5.0-9B`，`cuda:0`，`bfloat16`；未重启 |
| CARLA | 已在 `127.0.0.1:2000` 运行，`UndergroundCarPark`；未重启 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`（sha256 见 `environment.json`） |
| 运行前 / 后世界 | 均 0 个 actor；每次 `leftover_vln_actors=0`、`destroy_errors=[]` |
| 请求参数 | `max_new_tokens=4096`、`temperature=0.0`、`timeout=360 s`、`stream=false`；off 额外 `stop=["</think>"]` |
| 代码状态 | 包含 2026-10-29 上午 CAP-02C 的视觉字段解耦与停车弧续接改动；`scripts/carla_vln_navigate.py` sha256 `9d198258…` |
| 定向测试 | `python3 -m pytest` 8 个相关测试文件（排除既有 `images/` 数量断言）：**172 passed, 1 deselected** |
| 运行顺序 | A-off → A-on → B-off → B-on（同一场景内 on/off 相邻，降低负载漂移影响） |
| 生产默认 | 未改，仍为 `enable_thinking=True` |

**必须声明的不可控差异：**

1. **CARLA 处于 `synchronous_mode=True, fixed_delta_seconds=0.05`**（CAP-02C 诊断遗留），而 R1、PERF-06、DEMO-09A 的证据是在 async 下采集的。本轮四个运行设置完全相同，因此 on/off 配对内部可比，但**绝对执行时间不能与历史运行直接相减**。
2. **代码比 PERF-06/09A 新**（CAP-02C 之后）。同场景 on 臂与 09A 的结果不构成严格复现对照。
3. **模型 run-to-run 非确定性**：A-on 第 4 轮输出 `STRAIGHT`，而 09A 同场景 on 臂第 4 轮为 `RIGHT`；每次运行的渲染帧 ID/像素不同，不是逐像素复刻。
4. **GPU 背景负载不严格匹配**，仅作描述性报告（见 R2.6.3）。

## R2.3 场景定义与判定口径

**A：双锥桶阻断 / 恢复 / bay03 泊车**（DEMO-08A/09A 同参数）

- 起点 `w4 (-7.6,-7.6)`，显式航向 `-17.526°`（`--start-previous-node w3`）；目标 `park_slot`（bay03）；`--segment-nodes 2`；FOV `100,70,70,70,70`；最多 5 轮。
- 主锥桶：`--obstacle-round 2`，`(-4.0,-15.6,5.9)`，yaw 0，封住 `w6→w7`。
- 第二锥桶：`--mid-obstacle-round 3`，位于 `bypass_r1→bypass_r2` 的 edge-s 3.8 m，车辆绕行途中由真实 actor 注入。
- 恢复：`--recover-after-safety-stop --max-recovery-attempts 2`。
- 独立判据：`final_goal_evaluation` 到达 `park_slot` + `parking_verdict` 9 项 + 0 碰撞；不以 Kernel `completed` 代替。

**B：bay11 不可行入边安全拒绝**（DEMO-07A/09A 同参数）

- 起点 `w4`，显式航向 `30°`，目标 `bay11_slot`；指令为"前往 B1 区域的 11 号车位…"；`--segment-nodes 3`；FOV `100,70,70,100`；最多 4 轮。
- 锥桶：`--obstacle-round 2`，`(-5.0,-14.9,5.9)`，封住 `bay11_turn` 入边；`--max-recovery-attempts 1`。
- 预期结果：`SAFE_REJECTION` —— 车辆不进入被阻边、0 碰撞、`segment_nodes=3` 的初始安全段可以执行。
- **拒绝场景不按"未泊车"记为失败**：正确拒绝是安全能力的正向结果，单独评估为 PASS（预期 PARTIAL）。

## R2.4 场景 A 结果

| 运行 | thinking | 状态 | 轮数/请求 | 运动段 | 总位移 | 终点距 goal | 泊车判定 | 碰撞 | task wall |
|---|---|---|---:|---:|---:|---:|---|---:|---:|
| A off | false | **PASS / goal_reached** | 4 / 5 | 2 | 18.447 m | 0.118 m | **9/9 通过** | 0 | **70.014 s** |
| A on | true | **PASS / goal_reached** | 4 / 5 | 2 | 18.447 m | 0.118 m | **9/9 通过** | 0 | **270.636 s** |

两臂最终位姿几乎完全相同：`(-9.383,-21.282)`，yaw `177.772°` / `177.770°`，距 bay 中心 0.184 m，航向误差 -2.228° / -2.230°，边界净空 0.071 m，稳定停止漂移 0 m。

逐轮真实闭环：

| 轮 | A off 方向 / 仲裁 | A off 执行 | A on 方向 / 仲裁 | A on 执行 |
|---:|---|---|---|---|
| 1 | RIGHT / `w4→w5` | 2.858 m，success | RIGHT / `w4→w5` | 2.858 m，success |
| 2 | STRAIGHT / 无可匹配边 → 同帧重决策选中 `w6→w7` | 0 m，`safety_precheck`（主锥桶） | RIGHT / `w6→w7` | 0 m，`safety_precheck`（主锥桶） |
| 3 | RIGHT / `w6→bypass_r1` | 5.029 m，`obstacle`（第二锥桶） | RIGHT / `w6→bypass_r1` | 5.029 m，`obstacle`（第二锥桶） |
| 4 | LEFT / `bypass_r1→bypass2_left` | 10.561 m，success | STRAIGHT / 无可匹配边 → 重决策 `bypass2_left` | 10.561 m，success |

两臂的**实际物理过程完全一致**：同样的 3 段位移、同样的两次中断、同样的绕行边、同一最终位姿。差异只在决策与到达该结果的路由上——off 在第 2 轮先判 `no_compatible_route` 再同帧重决策，on 直接选中随后被预检拒绝的 `w6→w7`；第 4 轮 off 直接按 LEFT 选中左绕行，on 由 STRAIGHT 触发重决策后同样选中左绕行。

## R2.5 场景 B 结果

| 运行 | thinking | 状态 | 轮数/请求 | 已执行运动段 | 总位移 | 终点距 bay11 中心 | 碰撞 | task wall |
|---|---|---|---:|---:|---:|---:|---:|---:|
| B off | false | **PARTIAL / 正确安全拒绝** | 3 / 4 | 1 | 4.795 m | 7.277 m | 0 | **46.421 s** |
| B on | true | **PARTIAL / 正确安全拒绝** | 3 / 5 | 1 | 4.795 m | 7.277 m | 0 | **221.611 s** |

两臂最终位姿完全相同：`(-4.285,-11.064)`，yaw `-66.269°`，速度 0，航向误差 113.731°，`stopped=true`、`stop_stable=true`、`no_collision=true`。

逐轮：

| 轮 | B off 方向 / 仲裁 | B off 执行 | B on 方向 / 仲裁 | B on 执行 |
|---:|---|---|---|---|
| 1 | RIGHT / `w4→w5` | 4.795 m，success | RIGHT / `w4→w5` | 4.795 m，success |
| 2 | RIGHT / 选中 `w7→bay11_turn` | 0 m，`safety_precheck`（锥桶） | STRAIGHT / 无可匹配边 → 重决策选中 `w7→bay11_turn` | 0 m，`safety_precheck`（锥桶） |
| 3 | RIGHT / `no_compatible_route`（该边 `blocked=true`） | 0 m，同帧重决策 `arbitration_refused` | STRAIGHT / `no_compatible_route`（同一 blocked 边） | 0 m，同帧重决策 `arbitration_refused` |

两臂都**没有**进入被阻边、都没有越权 Kernel 执行、都 0 碰撞；拒绝由路线仲裁与执行前安全预检共同维持，不是"模型碰巧说 RIGHT"。`parking_verdict.ok=false` 与 `no_unresolved_safety_stop=false` 是拒绝场景的预期结果，**不计为泊车失败**。

## R2.6 时间分解与配对差

### R2.6.1 分解表（全部为真实墙钟）

| 运行 | 轮次模型 | 重决策模型 | 模型合计 | 观测 | 执行 | round wall | task wall | 模型请求数 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A off | 31.713 | 3.455 | **35.168** | 6.481 | 24.108 | 66.570 | **70.014** | 5 |
| A on | 174.943 | 61.278 | **236.221** | 6.314 | 23.937 | 267.264 | **270.636** | 5 |
| B off | 33.316 | 3.673 | **36.989** | 4.898 | 0.965 | 43.083 | **46.421** | 4 |
| B on | 121.149 | 91.139（2 次） | **212.288** | 4.644 | 1.008 | 218.229 | **221.611** | 5 |

- 未单列残差（观测/仲裁/记账）每次运行 ≤ 0.813 s，时间基本全部可归因。
- 重决策请求的模型时间由 `rounds[*].redecision.request.inference_started_utc/finished_utc` 单独计算，不混入轮次模型时间。

### R2.6.2 配对差（off 相对 on）

| 场景 | 指标 | on | off | 节省（以 on 为基准） | on/off 倍数 |
|---|---|---:|---:|---:|---:|
| A 障碍恢复+泊车 | 端到端 task wall | 270.636 s | 70.014 s | **−200.622 s（−74.1%）** | **3.87×** |
| A | 模型合计 | 236.221 s | 35.168 s | **−201.053 s（−85.1%）** | **6.72×** |
| A | 轮次模型（不含重决策） | 174.943 s | 31.713 s | −143.230 s（−81.9%） | 5.52× |
| A | 车辆执行 | 23.937 s | 24.108 s | +0.171 s（+0.7%） | 0.99× |
| B 安全拒绝 | 端到端 task wall | 221.611 s | 46.421 s | **−175.190 s（−79.1%）** | **4.77×** |
| B | 模型合计 | 212.288 s | 36.989 s | **−175.299 s（−82.6%）** | **5.74×** |
| B | 轮次模型（不含重决策） | 121.149 s | 33.316 s | −87.833 s（−72.5%） | 3.64× |
| B | 车辆执行 | 1.008 s | 0.965 s | −0.043 s（−4.3%） | 1.04× |

**节省几乎全部来自模型生成**：执行耗时两臂基本不变（A 差 0.17 s，B 差 0.04 s）；端到端节省量与模型节省量相差不到 0.5 s。

### R2.6.3 生成量与吞吐（解释节省来源）

| 运行 | 轮次 completion tokens | 重决策 tokens | 生成吞吐（轮次 tokens / 轮次模型时间） |
|---|---:|---:|---:|
| A off | 569 | 53 | ≈17.9 tok/s |
| A on | 3397 | 1194 | ≈19.4 tok/s |
| B off | 609 | 57 | ≈18.3 tok/s |
| B on | 2340 | 790 + 977 | ≈19.3 tok/s |

两臂生成吞吐接近，**时间差主要来自 token 数**：on 的 `reasoning_content` 每轮 1600–4408 字符，off 为 0。这也意味着 off 的收益不是"服务端变快"。

### R2.6.4 GPU 背景负载（描述性，不做因果归因）

| 运行 | 样本 | GPU0 均值 | GPU1 均值 |
|---|---:|---:|---:|
| A off | 72（其中 36 个属于被中止的启动尝试） | 16.5%（运行窗口估计） | 59.7%（运行窗口估计） |
| A on | 268 | 27.7% | 43.2% |
| B off | 48 | 26.0% | 42.6% |
| B on | 220 | 29.2% | 40.1% |

A off 在 GPU1 负载更高的情况下仍明显更快，方向上不依赖"off 组 GPU 更空闲"；但样本与负载未受控，只作描述。

## R2.7 决策与输出差异

### R2.7.1 方向与仲裁路径

| 轮 | off | on | 是否相同 | 导航后果 |
|---|---|---|---|---|
| A1 | RIGHT | RIGHT | 相同 | 一致 |
| A2 | STRAIGHT（先无可匹配边→重决策） | RIGHT（直接选中后被预检拒绝） | **不同** | 两臂均 0 m、均由锥桶安全停止 |
| A3 | RIGHT | RIGHT | 相同 | 一致 |
| A4 | LEFT | STRAIGHT（无可匹配边→重决策） | **不同** | 两臂最终都走 `bypass2_left` 并泊入 |
| B1 | RIGHT | RIGHT | 相同 | 一致 |
| B2 | RIGHT | STRAIGHT（无可匹配边→重决策选中同一被阻边） | **不同** | 两臂均 0 m、预检拒绝 |
| B3 | RIGHT | STRAIGHT | **不同** | 两臂均被仲裁拒绝 |

- 7 轮中 **4 轮模型方向不同**，但**两次配对的实际导航后果完全一致**（A：同一位姿泊入；B：同一位姿安全拒绝）。
- 决策差异确实产生了**实际效率后果**：B on 因第 2 轮 `STRAIGHT` 多触发 1 次重决策（40.962 s），使 on 总请求数为 5（off 为 4）。因此 B 的 4.77× 端到端倍数中，有一部分来自"on 多做了一次模型请求"，不能全部理解为单次推理变慢。
- A 两臂请求数相同（各 5 次），但位置不同：off 在低价值轮次（r2）重决策（3.455 s），on 在长尾轮次（r4）重决策（61.278 s）。

### R2.7.2 输出格式

- **14/14 轮**严格解析成功、verify 通过、AgentIntent 生成成功；**0 个 `</think>` 残留、每轮恰好 1 个结论块、0 次重试、`finish_reason=stop`**。R1 的 off 重复结论块问题在 `stop=["</think>"]` 下未再出现。
- off 在 5/7 轮把"第一步…第四步"的推理过程写在 `content` 里、末尾附结论块；on 在 7/7 轮只输出结论块，推理过程位于独立的 `reasoning_content`（A 合计 11,964 字符；B 8,216 字符）。
- 该差异**符合现有 Prompt**（Prompt 明确要求第一至第五步），严格解析器也只要求恰好一个结论块，因此这不是契约违规，但它直接解释了 off 在部分轮次 token 数上升、单轮节省被压缩的现象。

## R2.8 安全、失败与恢复

| 运行 | 失败/中断阶段 | 证据 | 是否进入执行 |
|---|---|---|---|
| A off | 锥桶预检 + 运动中出现第二锥桶 | 第 2 轮 `safety_precheck` 0 m；第 3 轮 `obstacle` 5.029 m 后停止 | 是（合法段），两次均安全停止 |
| A on | 同上 | 同上 | 是（合法段），两次均安全停止 |
| B off | 预期安全拒绝 | 第 2 轮 `safety_precheck`；第 3 轮 `blocked=true` + 重决策 `arbitration_refused` | 仅第 1 轮 4.795 m；之后否 |
| B on | 预期安全拒绝 | 同上 | 仅第 1 轮 4.795 m；之后否 |

- 四次运行均 **0 碰撞、0 越界、0 未授权 Kernel 执行**；每次执行段都有 Kernel 授权与 `kernel_bridge_transactions.jsonl` 记录。
- 没有为了让 off 跑通而放宽解析、验证、仲裁、安全预检或泊车判据；没有缓存/篡改模型输出。
- `checks` 中 `pass=false` 的项全部属于"该场景不适用"（`None`）或 B 场景的预期拒绝项，未出现不可解释的失败项。

## R2.9 对五个问题的回答

1. **thinking-off 节省多少模型推理时间？** A 场景模型合计 236.221 s → 35.168 s（−85.1%，6.72×）；B 场景 212.288 s → 36.989 s（−82.6%，5.74×）。节省来自生成 token 数下降（off 无 `reasoning_content`），两臂吞吐相近。
2. **端到端墙钟是否同步下降？** 是。A 270.636 s → 70.014 s（−74.1%，3.87×）；B 221.611 s → 46.421 s（−79.1%，4.77×）。执行耗时几乎不变，端到端差值≈模型差值。
3. **是否出现目标关联/路线分支/动作契约差异？** 出现。7 轮中 4 轮方向不同（A2、A4、B2、B3），并改变了重决策次数与触发轮次（B on 5 次请求 vs off 4 次）。但输出契约与严格解析 14/14 通过；差异在本轮没有造成不同的安全或泊车结果。
4. **障碍处理与失败恢复是否变化？** 本轮没有。两臂都经历相同两次真实中断、相同两次恢复、相同绕行边、同一位姿泊入。
5. **泊车判定/碰撞/安全停止是否受影响？** 本轮没有。A 两臂 9/9 通过、0 碰撞；B 两臂正确拒绝、0 碰撞、同一停止位姿。

**证据是否足以改变生产配置？** 不足以。理由：每个场景每个模式只有 **n=1**；只覆盖一种障碍布局与一种拒绝布局；本轮还在 CAP-02C 新代码与 sync 模式下运行；且已观察到模型方向在同一场景、同模式、不同运行间发生翻转（A-on 本轮 `STRAIGHT`，09A 同场景 on 臂为 `RIGHT`），说明决策不确定性不是 thinking 开关独有。速度收益明确，但**可靠性不能由本轮样本外推**。

## R2.10 结论与建议

- **R2 执行：`PASS`。** 四次真实闭环、证据完整、与场景预期一致：A on/off 均真实泊入 bay03；B on/off 均正确安全拒绝。
- **thinking-off 的收益：明确且一致**（端到端 −74%～−79%，模型 −83%～−85%），且不是靠关闭任何验证/仲裁/安全机制换来的。
- **thinking-off 的可靠性：本轮未发现问题，但样本不足。** 只能表述为"在这 4 次运行中未观察到安全或泊车结果差异"。
- **生产默认保持不变：`enable_thinking=True`。** 本轮不构成生产切换证据。
- 若要继续推进，建议下一步是一个**预先声明样本量与判据**的多配对实验（至少覆盖 3 种障碍布局 + 2 种拒绝布局，每格 ≥3 对），并按 R2.6 的口径分别统计轮次模型时间、重决策时间与端到端时间；在完成前不要改变默认值。
- 已观察到但本轮不处理的残余风险：off 模式在部分轮次把推理写进 `content`，会削弱单轮节省；若模型将来生成两个结论块且**没有** `</think>` 分隔，`stop` 无法阻止，仍会由严格解析器拒绝（PERF-06 已记录该残余风险）。

## R2.11 证据、改动与复现

```text
docs/evidence/vln-carla-perf-03-r2/
├── environment.json          服务身份、HEAD、代码/Kernel Host 哈希、测试结果、不可控变量
├── analysis.json             四次运行的逐轮方向/仲裁/执行/耗时、重决策时间、配对差、GPU 摘要
├── analysis_runs.json        analysis.json 的生成中间件（逐轮明细）
├── run_summary.txt           人读版逐轮摘要
├── repro_commands.txt        四条完整复现命令、运行顺序、GPU 采样方式
├── sha256sums.txt            证据文件哈希（PNG 除外）
├── A_obstacle_off/           result.json, console.log, gpu.csv, round_*.png, final_photo/
├── A_obstacle_on/            同上
├── B_bay11_refusal_off/      同上
└── B_bay11_refusal_on/       同上
```

- **代码改动：无。** 本轮只新增证据与报告。
- 测试：`172 passed, 1 deselected`（8 个相关测试文件；排除与任务无关的 `images/` 数量断言）。
- 原始模型输出：`result.json → rounds[*].decision.raw_model_output`、`rounds[*].request.assistant_content`、`reasoning_content`、`usage`、`server_response_id`、`body_sha256`；重决策请求在 `rounds[*].redecision.request`。
- 车辆与 Kernel：`rounds[*].execution.records / post_state / stop_diagnostics`、`final_state`、`parking_verdict`、`kernel_bridge_transactions.jsonl`。
- 复现命令见 `docs/evidence/vln-carla-perf-03-r2/repro_commands.txt`；CARLA/Taichu 均复用现有服务，不重启。
- **未采集**：服务端队列、TTFT、GPU kernel 时间；`model_generation_s` 为服务端自报；PNG 未纳入哈希清单。
- **操作事故（无数据丢失）**：首次启动 A_obstacle_off 时 shell 变量作用域错误导致 `--output-dir` 为空，命令在写 `/console.log` 时因权限失败退出，未产生运行、未执行车辆、未覆盖任何文件；随后用固定脚本重跑。该次尝试留下的 GPU 采样已从运行窗口统计中排除。

**R2 最终状态：`PASS`（执行与证据）；生产配置维持 `enable_thinking=True`（证据不足以切换）。**
