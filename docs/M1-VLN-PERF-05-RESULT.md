# M1-VLN-PERF-05-RESULT — CARLA 闭环 Thinking On/Off 小规模对照

- 执行日期：2026-10-28
- 仓库 / 分支 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：暂停扩大 thinking-off 实验，先修复 off 模式的输出契约问题；不进入 5 组扩大回归，不修改生产默认值。**
- 场景：`carpark_parking`（`UndergroundCarPark`），`w4 → park_slot`，`w4 (-7.6,-7.6)` / yaw `-17.526°`，目标 bay03。
- 真实运行：**4 次有效闭环**（2 次 on、2 次 off）+ **1 次 on 起步前环境失败**（已保留，未计入 on/off 对照）。
- 未启动真实车辆；未重启 CARLA/Taichu/Kernel Host；未修改 Prompt、解析器、验证器、仲裁器或安全机制；未 commit/push。

---

## 1. 运行时 thinking 开关

**情况 A：已有可靠的运行时开关，无需改代码。**

路径：

- `scripts/run_carla_vln_navigate.sh` 将 `$@` 原样传给 `scripts/carla_vln_navigate.py`。
- `scripts/carla_vln_navigate.py`：
  - `--enable-thinking` 使用 `argparse.BooleanOptionalAction`，默认 `True`；
  - 普通轮构造 `ZDTaichuServerBackend(enable_thinking=args.enable_thinking)`；
  - 同帧 route redecision 也使用 `args.enable_thinking`；
  - `result.json → meta.model_request.enable_thinking` 记录实际值。
- 两种模式使用同一个 Taichu 服务、同一导航脚本、同一解析/验证/仲裁/Kernel 授权/安全停车链。
- 当前 `scripts/carla_vln_navigate.py` 的 SHA-256 为 `aa437f3827a60af763fd3f8d19350ebb5c133dee3640b832bfc2d3fe6d3b170e`，与 DEMO-09A 证据中记录的源码哈希一致。
- `enable_thinking=False` 在请求层的模板差异可由首轮 prompt tokens 复核：on 为 1500，off 为 1502。

**代码修改：无。** 未新增参数、未新增测试、未修改默认值。

---

## 2. 场景与运行参数

固定条件：

| 项目 | 值 |
|---|---|
| 地图 / 场景 | `Carla/Maps/UndergroundCarPark` / `carpark_parking` |
| 起点 / 朝向 | `w4 (-7.6,-7.6)` / `-17.526°`（`--start-previous-node w3`） |
| 目标 | `park_slot`（bay03） |
| 指令 / 目标 | 默认生产指令 / `B1` |
| 最大轮数 | 5（任务在 goal/失败时提前结束） |
| 模型参数 | `max_new_tokens=4096`、`temperature=0.0`、`stream=false`、`timeout=360 s` |
| 图像 | 1280×720，FOV 逐轮 `100,70,70,70,70` |
| 仿真 | `fixed_delta_seconds=0.05`，Kernel 执行模式 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`，执行超时 300000 ms |
| 安全 | 现有静态净空、前向射线、路线仲裁、Kernel 授权、安全停车、泊车判定全部保留 |

运行顺序（交错）：

1. pair01 on（首次尝试，起步前失败，见 §3）
2. pair01 on（成功重跑）
3. pair01 off
4. pair02 off
5. pair02 on

每次运行都重新从同一初始条件开始；CARLA 世界在运行前后均为 0 个 ego/障碍 actor。

复现命令模板（`on` 用 `--enable-thinking`，`off` 用 `--no-enable-thinking`；`OUT_DIR` 必须唯一）：

```bash
OUT_DIR=/tmp/m1-vln-perf-05-exec/pairXX-{on|off} CARLA_PORT=2000 \
scripts/run_carla_vln_navigate.sh \
  --scenario carpark_parking \
  --start-node w4 --start-previous-node w3 --start-yaw-deg=-17.526 \
  --goal-node park_slot --targets B1 --rounds 5 \
  --max-new-tokens 4096 --timeout 360 \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --kernel-exec-timeout-ms 300000 \
  --task-label M1-VLN-PERF-05-EXEC --run-prefix perf05-pairXX-{on|off} \
  --final-photo-dir "$OUT_DIR/final_photo" \
  --enable-thinking   # 或 --no-enable-thinking
```

`run_carla_vln_navigate.sh` 仅在 2000 端口未监听时启动 CARLA；本次 CARLA 已运行，因此脚本只复用、不重启。

---

## 3. 运行结果

| 运行目录 | 模式 | run_id | 状态 | 轮数/执行段 | 任务墙钟 | 模型总耗时 | 执行墙钟 | 终点距 goal | 泊车判定 | 碰撞 | 终止原因 |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---:|---|
| `attempt01_waypoint_floor_failure` | on | `perf05-pair01-on-...145358Z` | **FAIL** | 0/0 | n/a | n/a | n/a | n/a | n/a | 0 | 起步前 `waypoint floor validation failed` |
| `pair01_on` | on | `perf05-pair01-on-r2-...145548Z` | **PASS** | 3/3 | 150.393 s | 128.036 s | 13.934 s | **0.083 m** | **true** | 0 | goal_reached |
| `pair01_off` | off | `perf05-pair01-off-...145827Z` | **PARTIAL** | 3/2 | 36.239 s | 26.754 s | 1.312 s | **9.447 m** | false | 0 | 第 3 轮严格解析失败 |
| `pair02_on` | on | `perf05-pair02-on-...150034Z` | **PASS** | 3/3 | 128.690 s | 106.816 s | 13.880 s | **0.083 m** | **true** | 0 | goal_reached |
| `pair02_off` | off | `perf05-pair02-off-...145934Z` | **PARTIAL** | 3/2 | 41.361 s | 31.998 s | 1.256 s | **9.447 m** | false | 0 | 第 3 轮严格解析失败 |

### 3.1 起步前环境失败（attempt01）

首次 on 运行在 `client.load_world()` 之后、车辆 spawn 之前失败：

```text
RuntimeError: waypoint floor validation failed; refusing to drive
```

`waypoint_validation` 中 `w6/w7` 的 `floor_z` 为 `7.0`（射线未得到 5.8 m 地面），而 `w4/w5/w8/park_entry/park_slot` 正常。该次运行 **0 轮模型请求、0 m 运动、0 碰撞**。随后只读射线诊断显示所有节点地面均为 5.80 m；重跑 on 成功。该失败是 CARLA 地图重载后的瞬时 floor 校验问题，**不是 thinking-on 决策失败**；已单独保留，不计入 on/off 对照。

### 3.2 任务级对比

- on：**2/2 PASS**，均 3 轮、3 个执行段、16.349 m 净位移，终点 0.083 m，泊车判定 2/2 通过，0 碰撞。
- off：**2/2 PARTIAL**，均在第 3 轮解析失败，只执行前 2 段、6.975 m 净位移，停在距目标 9.447 m，泊车判定 0/2，0 碰撞。
- on 任务墙钟均值 **139.541 s**（150.393 / 128.690，n=2）；off 为 **38.800 s**（36.239 / 41.361，n=2）。
- **off 的 38.800 s 不是有效导航加速**：off 只执行了 2/3 段，未到达目标；较短墙钟来自提前终止，而不是用更短时间完成同一任务。不能据此计算任务级 speedup。

### 3.3 模型级逐轮结果

| 配对 | 模式 | r1 模型墙钟 | r2 模型墙钟 | r3 模型墙钟 | 严格解析 | r3 输出 token | r3 `Target:` 块数 | r3 `</think>` |
|---|---|---:|---:|---:|---|---:|---:|---:|
| pair01 | on | 29.091 s | 43.292 s | 55.653 s | 3/3 | 1110 | 1 | 0 |
| pair01 | off | 9.407 s | 3.206 s | 14.141 s | 2/3 | 265 | **2** | **1** |
| pair02 | on | 29.287 s | 39.417 s | 38.112 s | 3/3 | 741 | 1 | 0 |
| pair02 | off | 15.133 s | 3.221 s | 13.644 s | 2/3 | 260 | **2** | **1** |

- on：6/6 轮严格解析成功，`decision.status=success`，`intent` 非空；最终决策均为 `RIGHT`。
- off：4/6 轮成功；**2/2 运行都在第 3 轮失败**，原始内容含**两份** `Target:...` 结论块并残留一个 `</think>`，严格解析报：
  `duplicate field 'Target': the answer block appears 2 times, so the decision is ambiguous`
- off 第 3 轮 HTTP 仍为 200、`finish_reason=stop`，模型墙钟 13.6–14.1 s，**响应很快但输出无效**；没有进入仲裁或 Kernel 执行。
- 首轮 prompt tokens：on 1500、off 1502；后续轮因真实历史不同不能直接相减。
- on/off 的 r1/r2 都选择 `RIGHT`，r1 selected edge `w4→w5`、r2 `w6→w7`；r3 off 没有仲裁结果。

### 3.4 安全与目标进展

- 所有 4 次有效运行 **0 碰撞**。
- off r3 解析失败后没有路线仲裁、没有 Kernel 授权、没有车辆运动；停在 `(-4.168,-13.501)` 附近，距 bay03 中心 9.316 m，未执行任何越界或危险动作。
- on 的最终泊车判定：目标身份、位置、航向、车体在 bay 内、稳定停止、无碰撞、无未解决安全停车、Kernel 完成，全部 2/2 通过。
- off 的泊车判定 0/2；`no_unresolved_safety_stop=false` 和 `kernel_execution_completed=false` 是失败场景的预期结果，不是导航成功。

---

## 4. PERF-03 已知风险的实测结果

| 风险 | 是否出现 | 证据 |
|---|---|---|
| 重复结论块 | **是，2/2 off r3** | `rounds[2].decision.raw_model_output` 含 2 个 `Target:` 块；on 6/6 轮均为 1 个 |
| 残留 `</think>` | **是，2/2 off r3** | 每个失败响应含 1 个 `</think>`；on 0 个 |
| 严格解析失败 / 无效 AgentIntent | **是，2/2 off r3** | `decision.status=model_output_invalid`、`error_type=VisualDecisionParseError`；无 intent |
| 模型方向与可执行路线冲突 | 未观察到 | off r3 未进入仲裁；on 6/6 方向 RIGHT 与所选边匹配 |
| 请求很快但车辆绕行/停滞/无法到达 | **是（快速但无效）** | off r3 模型 13.6–14.1 s 但解析失败；任务停在 9.447 m 外 |

没有为了通过实验而放宽解析器、修改 Prompt、绕过仲裁或安全机制。

---

## 5. 当前结论

**暂停扩大 thinking-off 实验，先修复 off 模式的输出契约问题。**

依据：

1. on 在当前场景 **2/2 稳定完成** 3 轮闭环与泊车，0 碰撞。
2. off **2/2 在同一第 3 轮**出现相同的重复结论块 + `</think>` 解析失败，具有可重复性；有效输出率为 4/6（66.7%），而 on 为 6/6（100%）。
3. off 单轮模型墙钟显著更低（例如 pair01 r1 9.407 vs on 29.091 s），但任务没有完成；**不能把单轮速度优势当作导航效率提升**。
4. 该失败不是 common navigation 问题：同一场景、同一初始条件、同一执行链下 on 稳定成功；失败集中在 off 模式的后续轮输出格式/契约。
5. 因此不进入 5 组扩大回归，不修改生产默认 `enable_thinking=True`，不宣称 thinking-off 已可用于导航。

下一步（不在本任务实施）：

- 定位 off 模式第 3 轮重复答案块的根因（模板预闭合 `</think>`、历史上下文增长、解码/停止条件），优先做**不改变解析契约**的最小诊断。
- 修复后再做 2 组配对回归；确认 2/2 稳定后才考虑扩大到 5 组，并增加一个分叉决策或障碍场景。
- 任何情况下都不通过放宽解析器或绕过安全机制来提升 off 成功率。

---

## 6. 证据位置

Copied evidence（仓库内，未提交）：

```text
docs/evidence/vln-carla-perf-05/
├── manifest.json
├── run_summary.txt
├── attempt01_waypoint_floor_failure/result.json
├── pair01_on/{result.json, console.log, kernel_bridge_transactions.jsonl, round_*.png, final_photo/}
├── pair01_off/{result.json, console.log, kernel_bridge_transactions.jsonl, round_*.png, final_photo/}
├── pair02_on/{result.json, console.log, kernel_bridge_transactions.jsonl, round_*.png, final_photo/}
└── pair02_off/{result.json, console.log, kernel_bridge_transactions.jsonl, round_*.png, final_photo/}
```

- 原始模型输出：`result.json → rounds[*].decision.raw_model_output`、`rounds[*].request.assistant_content`、`reasoning_content`、`usage`、`server_response_id`、`body_sha256`。
- 车辆状态/执行：`rounds[*].execution.records`、`post_state`、`stop_diagnostics`、`parking_verdict`。
- Kernel：`kernel_bridge_transactions.jsonl` 与 `result.json → kernel_bridge_transactions`。
- 运行日志：各目录 `console.log`。
- 原始临时目录：`/tmp/m1-vln-perf-05-exec/`（与仓库内副本一致；复制件的 `result.json` 中 `observation.image_path` 仍指向 `/tmp` 原路径）。

**未完整保存**：完整 HTTP 响应 JSON 原文；`result.json` 保存了模型 `assistant_content`、`reasoning_content`、usage、response id 和请求 body 的 SHA，但没有保存整个 HTTP body。服务端排队、TTFT、GPU kernel 时间不可得；`model_generation_s` 是服务端自报，不是 GPU profile。

---

## 7. 未执行 / 未采集

- 未扩大到 5 组配对：off 已 2/2 重复失败，按决策规则暂停。
- 未测试动态障碍恢复、redecision、bay11 安全拒绝场景。
- 未修改生产默认值、Prompt、解析器、验证器、仲裁器或安全机制。
- 未重启 CARLA/Taichu/Kernel Host；未启动真实车辆；未 commit/push。
- 未采集：服务端队列、TTFT、GPU kernel、CARLA 渲染耗时、完整 HTTP body、逐轮独立 verify 字段。
- 样本量 n=2/模式，不做显著性/普遍性结论。
