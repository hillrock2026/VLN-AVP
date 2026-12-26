# M1-VLN-AVP-CAP-11A-RESULT
# End-to-End Runtime Performance Profiling

- 执行日期：2026-11-01
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 模型：`ZDTaichu5.0-9B`（`127.0.0.1:8100`，未重启、未修改权重/温度/thinking）
- 仿真：CARLA 0.10.0，`UndergroundCarPark`
- 最终裁决：**PARTIAL（完成测量，暴露一个阻塞性绑定回归）**

本任务的核心测量目标已完成：建立了统一 JSONL Trace、monotonic 计时、跨进程关联、GPU 采样与可复算汇总；完成了 6 次真实 CARLA 基线实验（5 次完整泊车）和 1 次当前工作区真实运行；真实数据表明 **Taichu 生成耗时占端到端约 83%**，CARLA 运动约 9.5%，视觉预处理约 6.7–12.7%，Kernel/Context/Memory 合计 <0.2%。

同时发现一个**不是性能优化问题、而是可用性/安全证据门控回归**：当前工作区未提交的 CAP-10B 绑定证据门控拒绝了 CAP-08C-02 的 S1 场景。同一场景、同一模型在已提交基线 9cd14ce 上 1 次模型调用即可绑定并完成泊车；当前工作区需要 6 次绑定模型调用 + 8 次图像采集后安全拒绝，无车辆运动。CAP-11B 必须先处理该阻塞，再讨论性能优化。

未 commit、未 push、未 reset/clean/stash；未修改独立 sibling clone
`/home/gaosong/workspace/Agentic_Program/Agent-Kernel`；未重启 Taichu/CARLA 进程。

---

## 1. 数据集与配置

### 1.1 从 CAP-08C-02 恢复的参考场景

| 项目 | 值 |
|---|---|
| 场景 | CAP-08C-02 reference `S1_w6_reference` |
| 指令 | `请将车辆停入左侧靠近出口的空闲车位` |
| 起点 | `w6`，spawn `(-5.1, -9.9, 6.7)`，yaw `-75°` |
| 目标 | `bay03 / park_slot` |
| 占用障碍 | bay11 停放车辆 `vln_cap07a_parked_bay11` |
| 模型参数 | `max_new_tokens=4096`，`temperature=0.0`，`enable_thinking=true` |
| Kernel 二进制 | `m1-cap08b02-build/kernel_host`（与 CAP-08C-02 相同，SHA-256 见 `environment.json`） |
| CARLA | 0.10.0，`UndergroundCarPark`，同步模式由驱动设置/恢复 |
| 内存组 | `baseline`（memory disabled，与 CAP-08C-02 一致） |

### 1.2 两个真实代码状态

| 数据集 | 代码状态 | 说明 |
|---|---|---|
| `run_01/`（当前工作区） | HEAD 9cd14ce + 现有未提交工作（含 CAP-10B 绑定门控）+ 本次 instrumentation | 真实运行，`TARGET_BINDING` 安全拒绝，无运动 |
| `baseline/run_01..06` | 已提交 9cd14ce（`git archive` 到 `/tmp/vln-avp-cap11a-head`）+ 运行时 shim | 同一场景/模型/Kernel 二进制；CAP-10A S1 成功版本 |

基线没有修改任何源文件；shim 只做运行时观测（monkeypatch），不改变模型输入、路由、授权或安全门控。shim 与 sitecustomize 已归档在
`docs/evidence/vln-avp-cap-11a/tools/`，provenance 见
`docs/evidence/vln-avp-cap-11a/tools/baseline_shim_provenance.json`。

> 注意：当前工作区（含 CAP-10B 未提交改动）无法完成 CAP-08C-02 S1，
> 因此完整泊车性能分解使用已提交基线 9cd14ce。两个数据集不能混为同一个
> 代码状态；报告中的“当前工作区”与“baseline”均明确标注。

### 1.3 实验次数

| 数据集 | 计划 | 实际 | 结果 |
|---|---|---|---|
| 当前工作区 | 1（取证） | 1 | `SAFETY_STOP` at TARGET_BINDING，0 m |
| baseline | 6（5 次建议 + run 05 真实失败后追加 1 次） | 6 | 5 `SUCCESS`（`PARKING_COMPLETED`），1 `SAFETY_STOP`（approach） |
| Memory 辅助 | 5 | 5 | 5/5 注入成功 |
| GPU 采样 | 随每次运行 | 每次 1 s 间隔 | 原始 JSONL |

失败/无效实验均保留：
`baseline/run_05`（真实模型输出失败）、
`baseline/invalid_01_relative_path`（harness 相对路径配置错误，非能力结果）、
`memory/attempt_invalid_old_host`（旧 Kernel host 不支持 `experience_retrieval` kind，非 Memory 能力结果）。

---

## 2. Instrumentation 实现

### 2.1 统一 Trace

新增 `src/vln/observability/trace.py`，每个 span 一条 JSONL：

```json
{
  "schema": "vln.trace.span.v1",
  "producer": "live_parking | planner_bridge | head_baseline | memory_benchmark",
  "session_id": "...",
  "trace_id": "...",
  "span_id": "...",
  "parent_span_id": "...",
  "event_name": "model.http",
  "start_time": "...",
  "end_time": "...",
  "start_monotonic_ns": 0,
  "end_monotonic_ns": 0,
  "duration_ms": 0.0,
  "status": "ok | error | cancelled | incomplete",
  "metadata": {}
}
```

- 所有耗时来自 `time.monotonic_ns()`；墙钟只用于展示与跨进程排序。
- 线程本地父子栈；跨进程通过 `VLN_TRACE_PATH / VLN_TRACE_ID / VLN_TRACE_SESSION_ID`
  显式传递。无法可靠获得父级时 `parent_span_id=null`，用
  `request_id` / `planner_request_id` / `session_id` 关联，不伪造父子关系。
- 写入失败、目录不可写、进程异常退出均降级为 no-op 或 `status=incomplete`，
  不会破坏原有安全执行链。
- 同一 JSONL 文件由主进程与 planner bridge 进程以 `O_APPEND + flock` 追加。

### 2.2 计时点

| 模块 | Span / 指标 |
|---|---|
| Session | `session.lifecycle`、`session.create/get/close`、Kernel 请求往返 |
| Workflow/Skill | `stage.GOAL_UNDERSTANDING`、`TARGET_BINDING`、`APPROACH`、`TARGET_VERIFICATION`、`ALIGNMENT`、`ENTRY`、`POSE_REFINEMENT`、`FINAL_VERIFICATION`、`COMPLETION` |
| Kernel | `kernel.request`（request_id、capability、context revision、accepted/status） |
| Planner | `planner.exchange`、`planner.bridge_request`、`planner.context_select`、`planner.prompt_compose`、`planner.model_call` |
| HTTP/Taichu | `model.http` + `client_timing_ms`（image_prepare / message_build / payload_build / http_roundtrip / response_parse） |
| Context | `context.build`、`context.update`、`context.verify`，payload chars/bytes、revision |
| Memory | `memory.host_call`、`memory.index`、`memory.retrieve_and_filter`、`memory.rank`、`memory.build_context`、`memory.inject` |
| Vision | `vision.capture`、`vision.frame_convert`、`vision.png_write`、`vision.sha256`、`vision.candidate_quality`、`vision.overlay`、`vision.roi_analysis`、`vision.roi_overlay` |
| CARLA | `carla.session_setup`、`carla.bridge_request`、`carla.execution`（授权/处理/响应 timing）、`carla.measure`、`carla.cleanup` |
| Verification | `verification.collision_sensor`、`stability`、`obstacle_probe`、`final_verifier`、`completion_gate` |
| GPU | 独立 `sample_gpu.py`：util/memory/power/temp/process，1 s 间隔，采样成本约 73 ms/次 |

### 2.3 修改文件

新增：

- `src/vln/observability/{__init__,trace}.py`
- `tests/vln/test_observability_trace.py`
- `tests/vln/test_cap11a_summarizer.py`
- `scripts/cap11a01_profile.py`
- `scripts/benchmarks/{sample_gpu,summarize_cap11a,benchmark_memory_cap11a}.py`
- `docs/evidence/vln-avp-cap-11a/`

修改（仅观测，不改变决策/安全逻辑）：

- `pyproject.toml`（加入 `vln.observability` 包）
- `src/vln/client/host_client.py`（`kernel.request` span）
- `src/vln/vlm/{server_client,host_planner_client}.py`（HTTP 阶段计时、usage、`model.http`、`planner.exchange`）
- `src/vln/carla/kernel_bridge.py`（bridge/execution monotonic timing + span）
- `src/vln/memory/{agent_kernel_memory,experience_retrieval,experience_context}.py`
- `scripts/taichu_planner_bridge.py`（bridge 阶段 + 模型 span）
- `scripts/carla_vln_bind_target.py`、`scripts/carla_vln_navigate.py`（视觉采集/编码/标注）
- `scripts/carla_cap08c01_session_parking.py`（Context/视觉）
- `scripts/carla_cap08c02_live_parking.py`（Trace 根、生命周期、阶段）
- `scripts/carla_cap07b04_entry.py`、`scripts/carla_cap07b05_refine.py`、`scripts/carla_cap07b06_final_verify.py`（清理、测量、验证）

**没有修改任何 C++ Kernel 源码**；Kernel 调度开销由 `kernel.request` 减去已关联的
模型/CARLA 子项推导，host 内部 authorization/dispatch 细粒度标记为 unavailable。

---

## 3. 测试

| 测试 | 结果 |
|---|---|
| `tests/vln` 全量（排除 2 个既有 `images/` 文件计数断言） | **1642 passed, 13 skipped, 2 deselected** |
| 新增 trace 单元测试 | 15 passed |
| 新增 summarizer 测试 | 1 passed |
| CARLA bridge（含 timing/span） | 13 passed |
| Planner bridge（含 trace） | 15 passed |
| Server client（含 timing/usage） | 66 passed + 1 既有 `images/` 计数失败 |
| Integration | 67 passed, 181 skipped, 1 既有失败 |

既有失败说明：

- `images/` 目录文件数为 12，而两个旧测试期望 4；与 CAP-08C-02 记录一致，
  与本次 instrumentation 无关。
- `tests/integration/test_vln_nav_09.py` 的 visual decision 断言失败；该测试
  依赖的 `src/vln/nav/visual_decision.py` 未被本次修改，属既有工作区状态。

---

## 4. 真实实验结果

### 4.1 当前工作区（含 CAP-10B 未提交门控）

| 项目 | 值 |
|---|---|
| 结果 | `SAFETY_STOP` at `TARGET_BINDING` |
| 墙钟 | **163.36 s** |
| 车辆运动 | **0 m**（无 Kernel `parking.move`） |
| 模型调用 | 7 次（goal 1 + binding 6） |
| 图像输入 | 8 张，8.98 MB |
| Token | prompt 6,488 / completion 2,728 |
| 绑定视图 | 4 个普通视图 + 3 个 recovery 视图，全部被排除 |
| 结论 | 模型在共享首视图给出 `A: 占用 / B: 空闲 / Selected: B`，与 baseline 完全一致；差异来自 CAP-10B 的几何遮挡/证据门控 |

关键证据：普通视图 critical 遮挡比例 0.5125 / 0.4750 / 0.4781 / 0.2604，
全部超过接受阈值，`exclusion_reasons` 为 `TARGET_REGION_OCCLUDED` /
`CRITICAL_REGION_PARTIALLY_OCCLUDED`；最终
`decision_code=IDENTITY_UNKNOWN`，无绑定、无运动。

这是**安全证据门控回归**，不是模型误判，也不是性能瓶颈；但它使当前工作区
无法复现 CAP-08C-02 完整任务。CAP-11A 没有放宽该门控。

### 4.2 已提交基线 9cd14ce（完整泊车）

| Run | 结果 | 墙钟 (s) | 模型调用 | 距离 (m) | 最终中心距 (m) | 航向误差 (°) | 碰撞 | 清理 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 01 | SUCCESS | 205.2 | 6 | 26.15 | 0.0594 | 2.1568 | 0 | 0 leftovers |
| 02 | SUCCESS | 220.6 | 6 | 26.15 | 0.0594 | 2.1568 | 0 | 0 |
| 03 | SUCCESS | 361.1 | 6 | 26.15 | 0.0594 | 2.1568 | 0 | 0 |
| 04 | SUCCESS | 257.6 | 7 | 26.15 | 0.0594 | 2.1363 | 0 | 0 |
| 05 | SAFETY_STOP | 315.5 | 4 | 3.712 | — | — | 0 | 0 |
| 06 | SUCCESS | 306.8 | 6 | 26.15 | 0.0594 | 2.1568 | 0 | 0 |

- 5/6 次完整泊车；全部 `FinalParkingVerifier 30/30`、
  `ParkingCompletionGate PARKING_COMPLETED`、0 碰撞、0 leftover。
- 失败 run 05：approach 第 3 次模型调用耗时 **208.1 s**，
  `completion_tokens=4096`（等于 `max_new_tokens`），assistant 内容为空
  （`assistant_chars=0`，`finish_reason` 报告 `stop`）；approach 未到达
  `park_entry`，安全停止。不是车辆/控制器失败，也不是被删除的样本。
- 墙钟 p50 **257.3 s**，p95 **360.8 s**（n=5，nearest-rank；p95 即最大值）。
- 模型调用 p50 **28.4 s**，p95 **70.1 s**，max **101.0 s**（成功样本；
  n=31）。全部 35 次调用 p50 28.6 s，p95 101.0 s，max 208.1 s。
- 每次成功运行：6 次模型调用（1 goal + 1 binding + 2 approach + 2 verification；
  run 04 为 2 次 binding），输入图像 p50 6 张 / 10.35 MB，
  prompt 12,515 tokens，completion 4,150 tokens。

---

## 5. 时间分解（baseline 成功样本，n=5）

### 5.1 互斥分解（p50 占比）

| 组成部分 | p50 耗时 | p50 占比 | 说明 |
|---|---:|---:|---|
| Taichu HTTP / 模型生成 | 213.3 s | **82.9%** | 模型调用总时长 |
| CARLA 执行 | 24.4 s | **9.5%** | 10 次 `parking.move` 处理 |
| 阶段残余（视觉/仲裁/测量等） | 15.6 s | **6.7%** | 未被子 span 覆盖；baseline shim 未拆分视觉 |
| Kernel 调度开销 | 0.239 s | **0.10%** | 30 次请求，总往返减模型/CARLA |
| CARLA 测量/校验 | 0.22 s | 0.09% | `carla.measure` |
| Setup/cleanup | ~1.9 s | 0.79% | 会话建立、清理 |
| Context | ~2 ms | ~0.0% | 8 次 context update |
| Session | ~7 ms | ~0.0% | create/get/close |
| 其他/未观测 | 少量 | — | 见 unavailable |

> 总计约 100%。模型与 CARLA 不重叠：baseline 是严格串行链路。

### 5.2 阶段 inclusive / model / CARLA / 残余（p50）

| 阶段 | inclusive | model | CARLA | 残余 | 说明 |
|---|---:|---:|---:|---:|---|
| GOAL_UNDERSTANDING | 19.63 s | 17.90 s | 0 | 1.75 s | 1 张图 + 1 次模型 |
| TARGET_BINDING | 29.48 s | 27.44 s | 0 | 2.10 s | 1–2 次模型 |
| APPROACH | 116.48 s | 111.61 s | 1.28 s | 3.59 s | 2 个模型轮次 |
| TARGET_VERIFICATION | 58.08 s | 54.35 s | 0 | 3.67 s | 2 个验证视图 |
| ALIGNMENT | 5.03 s | 0 | 4.12 s | 0.92 s | 2 次执行 |
| ENTRY | 23.04 s | 0 | 11.36 s | 2.40 s | 4 次执行；含嵌套阶段 |
| POSE_REFINEMENT | 8.80 s | 0 | 7.71 s | 1.03 s | 2 次执行 |
| FINAL_VERIFICATION | 0.123 s | 0 | 0 | 0.123 s | verifier + gate |
| COMPLETION | 含在 FINAL | — | — | — | 复合决策 |

`stage.ENTRY` 的外层 shim 包住了 `entry04.main`（包括 refinement/final
回调），因此上表 ENTRY inclusive 含嵌套阶段；互斥分解使用 own time，
不会重复计算。

### 5.3 视觉预处理（当前工作区真实测量，n=1）

baseline shim 没有拆视觉内部；以下来自当前工作区 run 的 8 次采集：

| 项目 | 总耗时 | 说明 |
|---|---:|---|
| `vision.capture` own | 8.57 s | 相机 spawn + 25 ticks + fresh-frame 等待（CARLA 渲染） |
| `vision.frame_convert` | 2.17 s | 1280×720 BGRA→RGB |
| `vision.png_write` | 2.61 s | zlib level 9 PNG |
| `vision.candidate_quality` | 4.65 s | 4 个候选视图 |
| `vision.overlay` | 2.50 s | 标注 + PNG |
| `vision.roi_analysis` / `roi_overlay` | 0.30 s | recovery 视图 |
| **视觉合计（own）** | **20.80 s** | 163.36 s 的 **12.7%** |

模型侧图像准备很便宜：7 次调用
`image_prepare=48 ms`、`payload_build=200 ms`、`http_roundtrip=140.7 s`。
因此“图像编码占多少”要分两层：
- 送入模型的 base64/JSON 编码 ≈ 0.25 s（0.15%）；
- CARLA 采集、BGRA 转换、PNG 落盘、质量分析 ≈ 20.8 s（12.7%）。

### 5.4 CARLA

成功样本（每个 run）：

- 10 次 Kernel 授权执行；移动 26.15 m；CARLA handler 24.4 s；
  运动墙钟 23.14 s；仿真时间 149.3 s（同步固定步长下仿真时间 > 墙钟）。
- 入口/对齐/精修均为确定性控制器；最终位姿高度可复现
  （5 次成功中 4 次中心距 0.0594 m、航向 2.1568°，1 次 2.1363°）。
- 0 碰撞、0 安全停止、0 leftover actors。

### 5.5 Session 生命周期

- 成功运行：`session.create` 约 2–4 ms；Context 从 revision 0 增长到 23；
  `session.close` → `DESTROYED`；Session 生命周期覆盖整个任务
  （p50 约 257 s / p95 约 361 s）。
- 失败路径（当前工作区 TARGET_BINDING 拒绝、baseline run 05 approach 失败）：
  驱动在进入 Entry 前抛错，记录中 `session.close` 为空；Host 进程终止时
  内存中的 Session 随之销毁。没有持久状态泄漏，但缺少显式 `DESTROYED`
  审计记录。建议 CAP-11B 为早期失败路径补一次显式 `session.close`
  （失败原因保留，不改变安全决策）。

### 5.6 Context / Memory / Kernel / Verification

- Context：8 次阶段更新，快照 592 → 1,667 chars；单次 `session.context.update`
  0.8–14 ms；当前工作区失败路径因把完整绑定证据写入 Context，
  单次快照达到 13,060 bytes（10.1 ms），仍是低占比，但应避免在正常路径
  重复写入大证据块。
- Memory（辅助、真实 Memory host + Kernel host，n=5）：
  - 索引 `memory.index` p50 3.75 ms；
  - 候选读取/过滤 `memory.retrieve_and_filter` p50 4.97 ms（1 个候选）；
  - 排序 0.02 ms；构造注入块 0.08 ms；`session.context.update` 注入 0.65 ms；
  - 端到端 Memory 准备 p50 14.9 ms，5/5 注入成功；
  - 相对 257 s 任务 ≈ 0.006%，不是瓶颈。
- Kernel：30 次请求，调度开销 p50 239 ms/run（0.1%）；CARLA bridge
  authorization/validation 约 75 ms/run。Kernel 不是瓶颈。
- Verification：FinalParkingVerifier + CompletionGate 约 123 ms；逐检查项
  计时不可得（当前 verifier 未暴露分项计时）。

---

## 6. 模型调用深入分析（关键）

对 baseline 35 次真实调用（含失败 run 05）做逐调用统计：

| 指标 | 值 |
|---|---|
| 每次调用耗时 p50 / p95 / max（成功样本 n=31） | 28.4 s / 70.1 s / 101.0 s |
| completion tokens p50 / p95（成功样本） | 4,150 / 6,245（每 run 总和） |
| 单调用 completion tokens 范围 | 117 – 4,096 |
| **decode 速率（completion_tokens / HTTP 时长）** | **均值 19.20 tok/s；min 18.26，max 19.77** |
| completion tokens 与 HTTP 时长相关系数 | **0.9996**（n=35 有效调用） |
| 线性拟合（35 次调用） | `duration_s ≈ 0.208 + 0.05060 × completion_tokens + 0.000374 × prompt_tokens`，R²=0.99934 |
| 估计 decode | ≈ 50.6 ms/token（≈ 19.8 tok/s） |
| 估计 prefill | ≈ 0.37 ms/prompt token（3k prompt ≈ 1.1 s） |
| TTFT / 服务端排队 / prefill / decode 分项 | **unavailable**（非流式 + `/metrics` 404） |

结论：

1. 模型延迟几乎完全由**输出 token 数**决定；decode 速率非常稳定。
2. prompt 长度影响很小（每 1k prompt token ≈ 0.34 s），不是主因。
3. 失败 run 05 的 208 s 调用是 `completion_tokens=4096` 的 thinking
   消耗完整个预算，assistant 最终内容为空；这是生成预算/停止策略问题，
   不是网络或 GPU 饱和。
4. 端到端墙钟方差（205–361 s）主要来自单次模型输出长度差异；
   CARLA/控制器/最终位姿高度稳定。

> 以上 decode/prefill 数值是**基于真实 HTTP 时长与真实 usage 的统计估计**，
> 不是服务端阶段计时；不能把它当作服务端 TTFT/prefill/decode 的实测值。

---

## 7. GPU 与服务监控

真实采样（5 次成功运行，1 s 间隔，每次 206–362 个样本）：

| 指标 | GPU0 | GPU1 |
|---|---:|---:|
| 平均/中位利用率 | 25.8% / 26% | 23.6% / 21% |
| 峰值利用率（各 run 最大值的中位） | 77% | 76% |
| 显存使用 | 15.1 GB / 24.5 GB | 15.4 GB / 24.5 GB |
| 功耗 p50 / max | 103.5 W / 157 W | 87 W / 157 W |
| 温度 max | 57 °C | 54 °C |
| 采样成本 | 73 ms/样本 | — |

- Taichu 进程跨两张 GPU（vision/前 16 层在 GPU0，后 16 层在 GPU1）；
  CARLA 在 GPU1。
- 推理期间 GPU 峰值约 75–88%，平均仅 21–27%；功耗远低于 450 W 上限。
  GPU 没有被持续打满，瓶颈更像 batch=1 的串行 decode 与跨 GPU 通信，
  而不是算力饱和或显存压力。
- 采样器是独立进程，1 s 间隔，单次约 73 ms（约一个核心的 7%），不进入
  CARLA/模型主循环；它仍是本次测量的一个轻微外部负载，已记录原始采样成本。
- 服务端 `/v1/models` 可用，`/metrics` 返回 **404**；没有请求并发/排队字段。
  因此并发数/队列长度标记为 unavailable，不做推测。

---

## 8. 瓶颈排名

| 排名 | 瓶颈 | 数据依据 | 预计收益 | 复杂度 | 安全风险 | 验证方法 |
|---:|---|---|---|---|---|---|
| 1 | **模型输出 token / 生成耗时** | 82.9% 墙钟；19.20 tok/s；时长与 completion tokens 相关 0.9996；4096-token thinking 可产生空答案并耗时 208 s | 高：输出减半大致可省 40% 墙钟 | 中（生成预算/停止策略） | **高**：可能截断必要推理或答案 | 固定场景 A/B；必须同时验证解析、verifier 30/30、gate、安全拒绝，不能只看延迟 |
| 2 | **CARLA 运动执行** | 9.5%（24.4 s）；26.15 m；10 次执行；仿真 149.3 s | 中：最多约 9% | 中（速度/路线） | 高（碰撞/停车精度） | 真实 CARLA 重复运行，碰撞=0、30/30、边界/障碍间隙 |
| 3 | **视觉采集与预处理** | 6.7–12.7%；PNG 2.61 s、BGRA 2.17 s、质量分析 4.65 s、采集等待 8.57 s | 中低：约 3–8% | 低–中（编码器/避免重复落盘） | 低（若输出图像/质量指标等价） | 图像 SHA、质量分数、模型答案与最终位姿对比 |
| 4 | **绑定证据门控回归（可用性阻塞）** | 当前工作区 7 次模型调用 + 8 次采集后拒绝；baseline 1 次调用成功；模型答案相同 | 不是延迟收益；恢复可完成任务 | 中（安全证据/视角） | **高**：放宽遮挡阈值可能引入漏检 | 保持/增强安全证据，增加安全的更高视角或验证阈值；S1/S2 对照，禁止降标准 |
| 5 | Kernel / Context / Session / Memory | 合计 <0.2% | 可忽略 | — | — | 不建议在 CAP-11B 优化 |
| 6 | 模型与 CARLA 串行 | 0 重叠；理论上可隐藏约 9.5% | 最多约 9% | 高（并发/授权/安全） | 高 | 需要单独的并发安全论证；CAP-11A 不建议 |

**最重要的结论**：CAP-11B 的第一优先级不是“优化 Kernel”或“优化 Context”，
而是 (a) 修复 CAP-10B 绑定门控对已接受场景的阻塞，(b) 在有安全验证的前提下
研究生成输出预算。二者都必须以完整泊车成功率和安全门控为约束。

---

## 9. 无法获取的指标

| 指标 | 状态 | 原因 / 下一步 |
|---|---|---|
| TTFT、服务端 prefill、decode 分项 | **unavailable** | 非流式 OpenAI 接口；无 `/metrics`。本次只给统计估计。下一步需模型服务提供 streaming 或阶段指标（需单独授权，不能重启/改动当前服务） |
| 请求排队/并发 | **unavailable** | `/metrics` 404，接口无字段 |
| Kernel authorization/dispatch 子阶段 | **unavailable** | C++ host 的 stderr 日志无时间戳；只有请求往返。下一步可在 host 增加 steady_clock 阶段日志（需确认必要性） |
| Context 在 Kernel 内部的注入/序列化 | **部分可得** | 只能测 `session.context.update` 往返与 payload 大小；内部阶段不可见 |
| FinalParkingVerifier 逐检查项耗时 | **unavailable** | 只测整体 123 ms；分项需 verifier 计时钩子 |
| Memory 在 baseline 泊车中的耗时 | **0 / disabled** | CAP-08C 配置为 baseline；另做真实 Memory 辅助基准（14.9 ms） |
| baseline 的视觉内部拆分 | **部分** | baseline shim 未拆视觉；当前工作区 run 提供了真实拆分（20.8 s） |
| CARLA 渲染/tick 内部拆分 | **unavailable** | 只测采集墙钟/仿真时间，无渲染器计时 |
| GPU 按进程利用率 | **部分** | nvidia-smi 提供进程显存，不提供逐进程利用率 |

---

## 10. CAP-11B / CAP-11C 优先级

1. **CAP-11B-01（阻塞）**：恢复 CAP-08C-02 S1 的可完成性。
   - 不降低安全标准；在不放宽遮挡阈值的前提下，评估更高/更侧向的
     安全观察视角或更完整的证据采集。
   - 验收：真实 S1 至少 5 次；模型答案、identity、occupancy、verifier、
     gate、碰撞、cleanup 全部记录；不允许伪造或跳过绑定。
2. **CAP-11B-02（最高延迟收益）**：模型输出预算/thinking 停止策略 A/B。
   - 数据依据：19.20 tok/s、82.9% 占比、4096-token 空答案失败。
   - 约束：不改变模型权重；任何生成参数变更必须单独授权并验证
     解析、安全拒绝、verifier 30/30、gate。
3. **CAP-11B-03（低风险）**：视觉热路径。
   - PNG 编码级别/编码器、BGRA→RGB、避免 raw+overlay 重复落盘、
     质量分析采样步长；必须保持图像/质量指标等价。
4. **CAP-11B-04（生命周期审计，低风险）**：早期失败路径显式
   `session.close`，确保每次运行都有 `DESTROYED` 记录；不影响性能与安全决策。
5. **CAP-11C-01**：CARLA 运动速度/路线与（如安全论证允许）模型-CARLA
   重叠；预计收益 ≤9%，安全风险高，优先级低于前两项。
6. **不建议**：Kernel/Context/Session/Memory 微优化（合计 <0.2%）。

---

## 11. 证据索引

根目录：`docs/evidence/vln-avp-cap-11a/`

| 路径 | 内容 |
|---|---|
| `run_01/` | 当前工作区真实运行：trace、result、binding 失败证据、GPU |
| `current-worktree-analysis/` | 当前工作区 `analysis.json`、`summary.csv`、`trace_all.jsonl` |
| `baseline/run_01..06/` | 6 次 baseline 真实运行：trace、result、rounds、GPU、日志 |
| `baseline/invalid_01_relative_path/` | 第一次 baseline 的 harness 相对路径配置错误（保留） |
| `baseline-analysis/` | 6 次汇总：`analysis.json`、`summary.csv`、`trace_all.jsonl` |
| `memory/` | 5 次真实 Memory 检索/注入：trace、samples、summary |
| `memory/attempt_invalid_old_host/` | 旧 Kernel host 不支持 `experience_retrieval` 的失败取证（保留） |
| `tests/` | 全量/定向/integration 测试原始输出 |
| `tools/` | baseline shim、sitecustomize、provenance |
| `environment.json`、`environment_gpu.jsonl` | 环境、GPU、服务探测 |
| `campaign_summary.json`、`baseline/campaign_summary.json` | 实验清单与分类 |

关键复现命令：

```bash
# 当前工作区（会被 CAP-10B 门控拒绝）
/home/gaosong/workspace/.venv-carla010/bin/python scripts/cap11a01_profile.py \
  --repeats 1 --start-index 1

# 已提交基线 9cd14ce（运行时 shim；不修改 HEAD 源文件）
/home/gaosong/workspace/.venv-carla010/bin/python scripts/cap11a01_profile.py \
  --repeats 6 --start-index 1 --head-compat \
  --live-driver /tmp/vln-avp-cap11a-head/scripts/carla_cap08c02_live_parking.py \
  --shim /tmp/vln-avp-cap11a-head/scripts/cap11a_head_shim.py \
  --output-root docs/evidence/vln-avp-cap-11a/baseline

# 汇总
python3 scripts/benchmarks/summarize_cap11a.py \
  --campaign docs/evidence/vln-avp-cap-11a/baseline/campaign_summary.json \
  --output-dir docs/evidence/vln-avp-cap-11a/baseline-analysis

# Memory 辅助基准
python3 scripts/benchmarks/benchmark_memory_cap11a.py --repeats 5 \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-cap09a02-kernel-host-build/kernel_host
```

---

## 12. Git 与边界

- 分支 `cap-07b-06-final-parking`，HEAD `9cd14ce6...`；未 commit、未 push、
  未 reset/clean/stash。
- 未修改 `/home/gaosong/workspace/Agentic_Program/Agent-Kernel`。
- 未重启 Taichu（PID 5699，运行中）或 CARLA（PID 284234）。
- 未修改模型权重、temperature、enable_thinking 或服务配置。
- 所有车辆运动仍通过现有 Kernel Session、Authorization 和 CARLA execution
  bridge；没有第二套任务生命周期。
- baseline 完整任务数据来自已提交 9cd14ce + 运行时观测 shim；当前工作区
  数据单独标注，二者不混用。
- 当前工作区的 Entry / Refinement / Final Verification 新增 span 没有在
  “真实成功泊车”中执行：当前树在绑定阶段被拒绝，完整泊车使用 baseline
  shim（HEAD 源码 + 运行时观测）。这些当前树代码路径已通过导入/语法检查，
  但未在真实车辆运动上验证；baseline 的对应阶段由 shim wrapper 覆盖。
- 单执行器、CARLA 仿真、真实模型输出，仍不是生产安全认证。
