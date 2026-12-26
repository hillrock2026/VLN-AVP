# M1-VLN-AVP-CAP-11A-REVIEW（独立评审）

- 评审人：GLM-5.3（独立评审角色，非实施者）
- 评审日期：2026-11-01
- 评审对象：`docs/M1-VLN-AVP-CAP-11A-RESULT.md`（执行者自评：**PARTIAL——完成测量，暴露一个阻塞性绑定回归**）
- 评审对象任务：End-to-End Runtime Performance Profiling（统一 Trace、计时、Token/GPU 指标、真实 CARLA 基线、瓶颈排名）
- 评审方式：只读。逐行核对 `src/vln/observability/trace.py`、关键插桩点（server_client/kernel_bridge/shim）；**独立复算**全部头条统计（从 `trace_all.jsonl` 原始 span 重算墙钟/模型/CARLA 分解、重叠区间、逐调用分位数、解码速率、相关系数、回归系数与 R²、token 中位数、GPU 峰值、视觉 own-time、client_timing）；核验 6+1 次真实运行结果（verifier/gate/位姿/碰撞）、失败样本保留、shim 观测性与 provenance、Memory 基准；复跑新增测试并核对存档全量日志。未修改任何文件，未运行 CARLA/Taichu，未改变 Git 状态。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES。**

性能画像任务本身的交付**完整且可信**：统一 Trace 实现正确（monotonic、跨进程显式关联、fail-safe、异常/提前退出在案）；模型/CARLA/视觉/Kernel/Context/Memory 的计时互斥分解经评审人独立复算全部成立；全部关键统计（解码速率 19.20 tok/s、相关系数 0.9996、回归系数与 R²=0.99934、分位数、token 中位数、GPU 峰值、视觉占比）**从原始数据逐位复现**；不可得指标（TTFT/服务端 prefill-decode/排队）被诚实标记为 unavailable 而非冒充实测。报告自评 PARTIAL 的原因是它同时如实暴露了一个**不属于本任务交付缺陷**的阻塞（CAP-10B 绑定门控回归使当前工作区无法完成 S1）——该回归的证据经评审核实为真，且被正确地排除在"性能问题"之外。就 CAP-11A 的验收范围（建立测量能力并给出可信画像）而言，任务达标；遗留项均为非阻塞口径/文档问题。

## 2. 已成立的性能测量能力

| 能力 | 独立验证结论 |
|---|---|
| 统一 JSONL Trace | `trace.py` 全文审查：`time.monotonic_ns` 计时（墙钟仅展示/排序）；线程本地父子栈（并发请求不会误认父级）；跨进程经 `VLN_TRACE_*` 环境变量显式传递，父级不可知时 `parent_span_id=null` + request_id 关联键，**不伪造父子**；`O_APPEND+flock` 追加；目录/磁盘/编码失败全部降级为 no-op/计数器，不侵入任务 |
| Trace 完整性 | baseline 544 spans：6 个 Session 各自独立 trace_id/session_id，**无跨 Session 串线**；`session.close`（DESTROYED）在 5 次成功运行均在案；run_05 失败路径 `stage.APPROACH`/`task.e2e` 记录 `status=error`——异常与提前退出正确落档；`end<start` 违例 0 |
| 计时正确性 | model.http 与 carla.execution 区间重叠独立测得 **0.000s ×5 运行**（串行主张成立，无并行误标）；own-time 树消除父子重复累加——评审人以 `vision.capture` 复核：gross 13.35s − 子 span 覆盖 4.78s = own **8.58s**，与报告 8.57s 一致（嵌套子项 frame_convert/png_write 被正确扣除，不重复计） |
| Token 指标 | 35/35 调用 `usage_source=server_response_usage`——**exact，来自服务端响应**，非估算；prompt/completion 逐调用保留 |
| GPU 监控 | 每 run 独立 JSONL（206–362 样本），间隔精确 **1.00s**，单样本成本 **73ms**；含两卡利用率/显存/功耗/温度、compute_apps、Taichu PID 5699、驱动版本；`request_concurrency/queue` 字段带 `unavailable_reason`（/metrics 404 诚实处理）；`ts_monotonic_ns` 与模型 span 同钟域可关联 |
| 真实实验 | baseline 5/6 完整泊车：30/30 checks、PARKING_COMPLETED、中心距 0.0594m×4 + 2.1363°、碰撞 0、leftover 0；run_05 真实失败保留（208.1s 调用、completion=4096=max_new_tokens、finish=stop、assistant_chars=0——逐字段核实）；`invalid_01_relative_path` 与 `memory/attempt_invalid_old_host` 失败取证均在档 |
| 授权链 | baseline 与当前工作区运行均走既有 Kernel Session/Authorization/CARLA bridge（kernel.request spans 在案）；shim 为运行时 monkeypatch 包装（调用原函数、原样返回、usage 取自原响应），provenance 记录 shim/sitecustomize SHA 与 `git archive 9cd14ce` 来源——**观测 only，无第二套生命周期** |

## 3. 关键数据可信度（独立复算 vs 报告）

| 指标 | 报告 | 评审人复算 | 结论 |
|---|---|---|---|
| 模型 share p50 | 82.9% | 83.2%（median-of-shares）/82.9%（ratio-of-medians 213.3/257.3） | ✓（口径见 §4） |
| CARLA p50 | 24.4s / 9.5% | 24.4s / 9.49% | ✓ 精确 |
| 模型∩CARLA 重叠 | 0（串行） | 0.000s ×5 | ✓ |
| 单调用 p50/p95/max（成功 n=31） | 28.4/70.1/101.0 s | 28.4/70.1/101.0 | ✓ 精确 |
| 全部 35 调用 p50/p95/max | 28.6/101.0/208.1 | 28.6/101.0/208.1 | ✓ 精确 |
| 解码速率 | 均值 19.20 / min 18.26 / max 19.77 tok/s | **逐位一致** | ✓ 精确 |
| completion↔时长相关 | 0.9996 (n=35) | 0.9996 | ✓ 精确 |
| 线性拟合 | 0.208+0.05060·comp+0.000374·prompt，R²=0.99934 | **系数与 R² 逐位一致** | ✓ 精确 |
| 每成功 run token p50 | prompt 12,515 / completion 4,150 | 12,515 / 4,150 | ✓ 精确 |
| GPU 峰值（各 run 最大值中位） | 77% / 76% | 77% / 76% | ✓ 精确 |
| 采样间隔/成本 | 1s / 73ms | 1.00s / 73ms | ✓ 精确 |
| 视觉 own 合计（当前树 n=1） | 20.80s = 12.7% | 20.79s = 12.7%（capture own 8.58 复核） | ✓ |
| 模型侧编码 | image_prepare 48ms / payload 200ms / http 140.7s | 48.4 / 199.7 / 140738.5ms | ✓ 精确 |
| 绑定回归 | 当前树 6 调用+8 采集拒绝；baseline 1 调用绑定；模型原文相同 | baseline round_00 `A: 占用\nB: 空闲\nSelected: B` bound bay03；当前树同原文但 4 视角 critical 0.5125/0.4750/0.4781/0.2604 全排除，decision=IDENTITY_UNKNOWN | ✓ 回归证据真实 |
| 墙钟 p50/p95（成功） | 257.3 / 360.8 s | 256.4 / 359.8（result.json）/ 257.3/360.8（task.e2e span） | ✓（口径见 §4） |

**瓶颈排名逐项数据支撑**：① 模型输出 token/生成（82.9% + r=0.9996 + 19.20 tok/s + run_05 空答案实例）——成立；② CARLA 执行（24.4s/9.5%、26.15m、10 次执行）——成立；③ 视觉（当前树实测 12.7%，baseline 残余上界 6.7%，两层分开陈述）——成立；④ 绑定门控回归（非延迟项，对照证据真实）——成立；⑤ Kernel/Context/Session/Memory 合计 <0.2%（kernel.request 30 次 ~239ms、context.update 0.8–14ms、memory 端到端 ~13–16ms 独立复算量级吻合）——成立；⑥ 模型-CARLA 串行 0 重叠（复算证实，"理论可隐藏 9.5%"表述克制）——成立。**无单点实验或主观断言支撑的排名**（5 次成功样本 + 35 次调用 + 逐调用分布）。

## 4. 统计口径问题（均非阻塞）

1. **墙钟锚点未声明**：报告 §4.2 的墙钟（205.2/220.6/361.1/257.6/306.8）与 `task.e2e` span（204.9/220.3/360.8/257.3/306.6）差 ~0.3s，与 result.json started/finished（203.9…）差 ~1.3s。三组锚点结论一致（p50/p95 排序相同），但报告应注明取自哪一个。
2. **82.9% 为比值中位数**（213.3/257.3），share 中位数为 83.2%——两种口径结论一致，报告中未说明取法。
3. **Memory "p50 14.9 ms" 溯源不清**：`summary.json` wall_ms p50=13.02，trace `benchmark_repeat` 中位=15.36（五值 17.1/14.9/13.4/15.8/13.9）；14.9 恰为第 2 次值。量级与结论（≈0.006%，非瓶颈）不受影响。
4. **"2 deselected"**：全量 vln 日志为 `1642 passed, 13 skipped, 2 deselected`——两个既有 `images/` 计数失败被显式剔除而非跑出并报告为 failed。报告 §3 已如实披露并给出理由（与此前多轮评审归因一致），但该呈现方式把"2 failed"改写为"deselected"，建议未来保留原样运行并在文字中归因。
5. **12 条 `kernel.request` error span 未解释**：均为被拒绝请求（accepted=false，如 close 后 get 拒绝），属正常流，但报告未说明，读者需自行排查。

## 5. 影响瓶颈排名的缺陷

**未发现。** 所有进入排名的数字均可从原始 trace/GPU/result 独立复算；未发现 HTTP 时间冒充纯推理时间（报告明确标注 decode/prefill 为统计估计而非服务端实测）、CARLA 等待混入模型时间（区间重叠=0）、Context/Memory 重复计算（own-time 树 + 复核）、父子重复累加（capture own 复核）或并行误标（串行实测证实）。

## 6. 非阻塞建议

- 报告补注墙钟锚点与占比口径（§4-1/2）；修正 Memory p50 数值来源（§4-3）。
- `vision.capture` 表格可加 gross（13.35s）对照 own（8.57s），便于他人复算。
- 当前工作树的 Entry/Refinement/Final Verification span 未在真实成功泊车中执行（报告 §12 已披露）——CAP-11B 修复回归后，这两个数据集的阶段覆盖应合并复测一次。
- 视觉 12.7% 来自"绑定即拒绝"的短运行（n=1，8 次采集）；成功路径的采集次数/图像数不同，占比会低于 12.7%，报告已以 6.7–12.7% 区间表达，后续可补成功路径实测。
- Kernel host 内部 authorization/dispatch 不可得（unavailable 已标注）；若 CAP-11B 需要更细粒度，按报告建议在 C++ host 加 steady_clock 日志（需另行评估必要性）。

## 7. 是否可以据此进入 CAP-11B / CAP-11C

**可以进入 CAP-11B**，且其第一优先级应如报告 §10 所排：先修复 CAP-10B 绑定门控对 S1 的阻塞（评审已证实回归真实：同一模型答案下 baseline 1 次调用绑定、当前树 6 次调用+8 采集后被安全拒绝；修复不得放宽安全标准），再做生成输出预算/thinking 停止策略 A/B（数据支撑最充分的延迟项：82.9%、19.20 tok/s、r=0.9996、4096-token 空答案实例）。**CAP-11C（CARLA 速度/模型-CARLA 重叠）**数据基础成立（9.5%、0 重叠实测），但其高安全风险属性要求单独的安全论证，报告将其排后是正确的。Kernel/Context/Session/Memory 微优化不做的结论（<0.2%）有完整数据支撑。

---

### 附：评审边界声明

本评审未对 CAP-10B 绑定门控回归本身做修复建议评审（属 CAP-11B-01 范围）；未审计无关历史功能；全程只读（未修改源码/测试/配置/证据/Git，未运行 CARLA/Taichu，未改变服务状态）。所有复算使用独立脚本在内存中完成，未在仓库留下文件。

—— GLM-5.3 独立评审，2026-11-01
