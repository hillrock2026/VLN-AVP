# M1-VLN-AVP-CAP-11A — 真实运行轨迹与瓶颈

本文只汇总已有真实运行证据，不重新跑实验、不改变任何阈值或生成参数。

数据源：

- `docs/evidence/vln-avp-cap-11a/baseline/run_01/trace.jsonl`
  — 已提交基线 9cd14ce，S1 reference，完整 `PARKING_COMPLETED`（205.2 s）。
- `docs/evidence/vln-avp-cap-10b-02/session_s4/trace.jsonl`
  — 当前 CAP-10B-02 代码，Session 管理的 S4/w7 运行；Binding/Approach/
  Verification/Alignment 成功，Entry 因路线几何被拒绝（无 Entry 运动）。
- 可读时间轴：`docs/evidence/vln-avp-cap-11a/trajectory/trajectory.html`
- 原始轨迹 CSV：`trajectory/trajectory_baseline_run01.csv`、
  `trajectory/trajectory_session_s4_current.csv`、`trajectory_all.csv`

---

## 1. 先看结论

| 问题 | 真实数据结论 |
|---|---|
| 一次完整泊车多长？ | 基线 run_01 **204.90 s**；成功样本 p50 257.3 s，p95 360.8 s（n=5） |
| 模型调用占多少？ | **162.16 s / 79.1%**（完整泊车）；当前 S4 阶段运行 **187.23 s / 92.1%**（Entry 未运动） |
| CARLA 运动占多少？ | 完整泊车 **24.71 s / 12.1%**，10 次授权执行，26.15 m |
| Kernel/Context/Memory 占多少？ | 合计 **<0.3 s / <0.2%**，不是瓶颈 |
| 视觉预处理占多少？ | 当前 S4 Binding 阶段 **6.33 s**（2 次高视角采集）；完整任务的阶段残余约 7.7%，其中包含视觉 |
| 最大瓶颈 | **模型输出 token 数**：decode 约 19 tok/s，单次调用 11–79 s，随 completion tokens 近线性增长 |
| 次瓶颈 | **CARLA 运动**（完整任务约 12%）与 **Binding 视觉采集**（约 6 s/次绑定） |
| 不建议先优化 | Kernel / Context / Session / Memory |

**一句话：Agent/Kernel 调度几乎不耗时；时间几乎都花在“模型生成了多少 token”上。**

---

## 2. 完整泊车轨迹（baseline run_01，204.90 s）

### 2.1 阶段时间线

| 开始 | 阶段 | inclusive | 模型 | CARLA | 残余 | 说明 |
|---:|---|---:|---:|---:|---:|---|
| 0.62 s | GOAL_UNDERSTANDING | 19.63 s | 17.90 s | 0 | 1.73 s | 1 张图 + 1 次模型 |
| 20.25 s | TARGET_BINDING | 20.76 s | 18.64 s | 0 | 2.12 s | 1 张图 + 1 次模型 |
| 41.01 s | APPROACH | 83.07 s | 78.13 s | 1.27 s | 3.67 s | 2 个模型轮次 + 2 次执行 |
| 124.09 s | TARGET_VERIFICATION | 51.24 s | 47.49 s | 0 | 3.75 s | 2 个验证视角 |
| 175.33 s | ALIGNMENT | 5.12 s | 0 | 4.17 s | 0.95 s | 2 次执行 |
| 180.46 s | ENTRY（外层） | 23.04 s | 0 | 11.30 s（Entry 自身） | 2.79 s | 4 次 Entry 执行 + 嵌套阶段 |
| 194.01 s | POSE_REFINEMENT（嵌套） | 8.83 s | 0 | 7.75 s | 1.08 s | 2 次精修执行 |
| 202.85 s | FINAL_VERIFICATION（嵌套） | 0.12 s | 0 | 0 | 0.12 s | verifier + gate |

> `ENTRY` 外层包含嵌套的 `POSE_REFINEMENT`/`FINAL_VERIFICATION`，不要直接相加；
> 上表已把 Entry 自身 CARLA 与嵌套阶段分开说明。总时间约 204.9 s。

### 2.2 模型调用（6 次，合计 162.16 s）

| # | 阶段 | 时长 | prompt tokens | completion tokens | 估算 decode | 图像 |
|---:|---|---:|---:|---:|---:|---:|
| 1 | GOAL_UNDERSTANDING | 17.90 s | 1,306 | 344 | 19.22 tok/s | 1.59 MB |
| 2 | TARGET_BINDING | 18.64 s | 1,053 | 358 | 19.20 tok/s | 1.69 MB |
| 3 | APPROACH round 1 | 54.49 s | 2,437 | 1,057 | 19.40 tok/s | 1.74 MB |
| 4 | APPROACH round 2 | 23.64 s | 3,255 | 446 | 18.87 tok/s | 1.73 MB |
| 5 | TARGET_VERIFICATION A | 21.71 s | 2,219 | 413 | 19.02 tok/s | 1.72 MB |
| 6 | TARGET_VERIFICATION B | 25.78 s | 2,279 | 495 | 19.20 tok/s | 1.81 MB |

- 合计 prompt **12,549**、completion **3,113** tokens。
- 6 次调用中，**Approach round 1（54.49 s）** 和两次 Verification（21.7/25.8 s）
  是最大的单项；它们分别生成 1,057 / 413 / 495 tokens。
- decode 约 **19 tok/s**；调用时长与 completion tokens 基本线性相关。

### 2.3 CARLA 执行（10 次，24.71 s）

| 阶段 | 执行次数 | 移动距离 | 执行时长 |
|---|---:|---:|---:|
| Approach | 2 | 7.42 m | 1.27 s |
| Alignment | 2 | 2.61 m | 4.17 s |
| Entry | 4 | 12.52 m | 11.30 s |
| Pose refinement | 2 | 3.60 m | 7.75 s |
| 合计 | 10 | 26.15 m | 24.71 s |

CARLA 的 10 次执行均由 Kernel `parking.move` 授权；单次墙钟 0.62–3.89 s，
总运动墙钟约 23.1 s，仿真时间 149.3 s。CARLA 与模型**没有重叠**。

---

## 3. 当前代码 Session 轨迹（S4/w7，203.38 s 到 Entry 拒绝）

该运行使用当前 CAP-10B-02 代码与修复后的绑定视角；Entry 因既有路线几何
`required_steer_exceeds_limit` 被拒绝，因此没有 Entry 运动，适合观察
“绑定 + Approach + Verification + Alignment”的 skill 时间。

| 开始 | 阶段 | inclusive | 模型 | CARLA | 残余 | 说明 |
|---:|---|---:|---:|---:|---:|---|
| 0.65 s | GOAL_UNDERSTANDING | 28.07 s | 26.41 s | 0 | 1.66 s | 1 次调用 |
| 28.72 s | TARGET_BINDING | 35.96 s | 29.63 s | 0 | 6.33 s | 2 个高视角 + capture/convert/PNG/quality/overlay + 绑定逻辑 |
| 64.69 s | APPROACH | 81.08 s | 78.50 s | 0.81 s | 1.77 s | 1 次规划 + 1 次授权执行（5.49 m） |
| 145.77 s | TARGET_VERIFICATION | 56.46 s | 52.70 s | 0 | 3.76 s | 2 个验证视角 |
| 202.24 s | ALIGNMENT | 0.27 s | 0 | 0 | 0.27 s | 已完成 |
| 202.52 s | ENTRY | 0.37 s | 0 | 0 | 0.37 s | 路线几何拒绝，无运动 |

模型调用 6 次，合计 **187.23 s / 92.1%**；CARLA 0.81 s；Binding 视觉
6.33 s（2 次 capture/convert/PNG/quality/overlay）；Kernel/Context 约毫秒级。

> 该运行不是完整泊车：Entry 被拒绝。它只用于展示当前代码的 skill 时间构成，
> 不作为 PARKING_COMPLETED 证据。

---

## 4. 模型调用是瓶颈的直接证据

跨 **35 次真实模型调用**（6 次 baseline 运行：5 次完整泊车 + 1 次 Approach 失败）：

- 单次模型耗时 p50 **28.4 s**，p95 **70.1 s**，max **101.0 s**（成功样本）；
- completion tokens 与 HTTP 时长相关性 **0.9996**；
- 线性拟合：`duration_s ≈ 0.21 + 0.0506 × completion_tokens + 0.00037 × prompt_tokens`，R²=0.9993；
- 即 decode ≈ **50.6 ms/token（约 19.8 tok/s）**，prompt 影响很小；
- 4096-token thinking 曾完整消耗预算并返回空答案，单次 **208 s**，直接导致一次运行
  Approach 失败（CAP-11A run_05）。

因此：
- 不是 GPU 算力饱和：GPU 平均利用率仅 21–26%，峰值 76–77%，功耗约 87–104 W；
- 不是 Kernel 调度：Kernel 30 次请求总开销约 0.24 s；
- 不是 Context/Memory：Context 单次 <15 ms，Memory 辅助基准 15 ms；
- 主要变量是 **模型生成了多少输出 token**，其次是 CARLA 运动与视觉采集。

---

## 5. 瓶颈排名

| 排名 | 项目 | 真实占比/数据 | 说明 |
|---:|---|---|---|
| 1 | 模型输出 token / decode | 完整任务 79.1%，当前 S4 阶段 92.1%；约 19 tok/s | 单次 11–79 s；completion token 主导 |
| 2 | CARLA 运动执行 | 完整任务 12.1%（24.71 s；26.15 m） | 随 Entry/Refinement 距离增加；与模型串行 |
| 3 | Binding 阶段残余（视觉/capture/quality/overlay） | S4 Binding 6.33 s；完整任务阶段残余约 7.7% | 2 次高视角 capture + convert + PNG + quality + overlay + 绑定逻辑 |
| 4 | Kernel / Context / Session / Memory | 合计 <0.3 s / <0.2% | 不需要优先优化 |
| 5 | 模型-CARLA 串行重叠 | 0 重叠；理论上最多隐藏约 12% | 安全/授权复杂，不建议先做 |

---

## 6. 读法说明

- 所有时间来自 `time.monotonic_ns()` 的 JSONL span；CSV 中 `start_ms` 是相对
  该 run 根 span 的偏移，`duration_ms` 是真实 span 时长。
- `model.http` 包含 HTTP 总时长，不是纯 decode；decode tok/s 是
  `completion_tokens / 时长` 的**派生估计**，不是服务端分项计时。
- 完整 baseline run_01 使用 9cd14ce 的运行时观测 shim；当前 S4 的 skill 轨迹
  使用 CAP-10B-02 代码。两者不能混为同一代码状态的统计。
- 打开 `trajectory.html` 可以看到按时间排列的条形图；CSV 可用于自行复算。
