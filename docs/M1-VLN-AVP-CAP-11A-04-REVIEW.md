# M1-VLN-AVP-CAP-11A-04-REVIEW
# Continuation Integration & STM Recovery Fix — 独立只读评审报告

- 评审日期：2026-11-03
- 评审性质：独立、只读、证据驱动。未修改任何源码、测试、配置或证据；未执行 CARLA 实验；未改动 `Agent-Kernel/` 工作树。
- 评审模型：GLM-5.3（独立复算全部关键数字，未采信报告汇总值）

---

## 1. 最终裁决

### ACCEPTED_WITH_NOTES

核心工程修复（Continuation 生产整合、STM Recovery 双写修复、Model HTTP 统计修复）全部在源码与自动化测试层面成立；5+5 A/B 实验记录真实、完整、交错执行、无选择性删除；Kernel 授权链完整；报告结论与原始证据一致，未发现夸大。

存在但不阻塞验收的缺口：Session close 记录在全部 10 个 run 中缺失（既有行为，已在报告中披露）、optimized 臂命令携带错误的 `--experiment-group baseline` 标签（硬编码，纯元数据影响）、campaign_summary 聚合逻辑未固化为入库脚本、S4 场景不具备测量 Continuation 性能收益的实验条件（报告已如实承认）。

---

## 2. 评审范围与实际检查对象

### 2.1 工作区状态（评审开始时实测）

```
branch: cap-07b-06-final-parking
HEAD:   9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e
worktree: 大量未提交修改（按约定保留原状，未做任何改动）
```

与 CAP-11A-04 各 run 内嵌 git 快照一致（见 §7.2），确认评审对象与实验对象是同一份工作树。

### 2.2 实际检查对象

| 类别 | 对象 |
|---|---|
| 生产源码 | `src/vln/carla/route_arbitration.py`、`src/vln/stm.py`、`src/vln/observability/model_calls.py`、`src/vln/vlm/server_client.py`、`src/vln/vlm/host_planner_client.py`、`scripts/carla_vln_navigate.py`、`scripts/carla_cap08c02_live_parking.py`、`scripts/cap10a01_benchmark.py`、`scripts/taichu_planner_bridge.py` |
| 测试 | `tests/vln/test_route_continuation.py`、`test_stm.py`、`test_carla_recovery_stm_events.py`、`test_model_calls_accounting.py`、`test_carla_route_arbitration.py` 及全量 `tests/vln`（实际执行） |
| 证据 | `docs/evidence/vln-avp-cap-11a-04/` 下 campaign_s4 全部 10 个 run 的 trace.jsonl、model_calls.jsonl、run_summary.json、result.json、session.json、verifier.json、completion_gate.json、execution_trace.jsonl、approach/kernel_bridge_transactions.jsonl、run.log；campaign_summary.json；预检样本（campaign/baseline/run_1 S3、preflight_s2_baseline、smoke_optimized_s4） |
| 对照 | CAP-11A-03 证据目录的 session close 行为 |

`git status` 中用户未提交修改全部保留原状。未执行 commit/push。

---

## 3. Continuation 整合核查

### 3.1 实现是真实整合，不是开关空壳

- 算法主体：`decision_point_aware_target_index`（`src/vln/carla/route_arbitration.py:900-1195`）。逐个中间节点检查：边 clearance 状态、`age_frames` 时效（`route_arbitration.py:936-944`，超过 `max_clearance_age_frames=2` 判为 stale→UNKNOWN 停止）、以真实到达航向调用 `route_candidates` 的前向可达候选（`:1067-1077`）、路线边必须是唯一有效前向边（`:1143-1158`，多于一个即 `DECISION_POINT` 停止）、候选路线后缀必须与已批准路线一致（`:1170-1183`）。停止条件齐全：GOAL / DECISION_POINT / BLOCKED / UNKNOWN / ROUTE_MISMATCH / LOCALIZATION_UNCERTAIN / UNREACHABLE / GRAPH_MISMATCH / EVIDENCE_UNAVAILABLE。
- 臂选择：`approach_continuation_target_index`（`route_arbitration.py:1198-1250`）。baseline 直接返回固定预算（`:1230-1238`），**不触碰 clearance、不检查候选**；optimized 委托上述完整算法。
- 生产调用点：`scripts/carla_vln_navigate.py:5329-5399`。仅在 `approach_continuation_enabled(args.approach_continuation) and approach_only and len(route)>=2` 时进入；采集 fresh clearance 证据（`:5338-5351`）；结果写入 `round_result["decision_point_continuation"]`（`:5371`）；首边 BLOCKED/UNKNOWN 时走 `clearance_preexecution_stop`（`:5374-5386`）；延长预算记录 `decision_point_segment_override`（`:5387-5399`）。
- 顶层入口：`scripts/carla_cap08c02_live_parking.py:1182,1208`（`--approach-continuation` 传入 nav01e）；CLI 定义 `carla_vln_navigate.py:7182-7184`，默认 baseline。

### 3.2 安全门控未被绕过

- 预执行安全停止 `_clearance_preexecution_execution`（`carla_vln_navigate.py:546-612`）：`executed=False`、`kernel=None`、`authorization="not requested; no motion was commanded"`、`stop_reason="clearance_preecheck"`——不发车辆控制、不请求 Kernel 许可。
- Continuation 只改 `args.segment_nodes`（停止索引），车辆运动仍走 `_execute_segment_via_kernel`（`carla_vln_navigate.py:5423-5436`）。`ApproachContinuationMode` 文档明确该模式只选停止索引、从不授权运动（`route_arbitration.py:73-84`）。
- 真实运行证据：10/10 run 的 `approach/kernel_bridge_transactions.jsonl` 各恰有 1 条 `authorized:true, status:completed` 记录（目标 park_entry，target_index=2），`run.log` 各含 1 行 `carla-bridge: execution authorized` 与 1 行 `execution finished ... moved_m=5.488`。无未授权运动。

### 3.3 Baseline 行为可复现、两臂差异严格受限

原始证据（`approach/result.json`）：

- baseline 5 个 run：无 `decision_point_continuation` 块、无 `route_clearance` 块——baseline 完全不进入 continuation 路径，与整合前行为一致。
- optimized 5 个 run：`rounds[0].decision_point_continuation` 均为 `stop_reason="goal", target_node_id="park_entry", target_index=2`，均无 `decision_point_segment_override`；`meta.approach_continuation = {mode: optimized, enabled: true}`。
- 两臂命令除 `--approach-continuation`、`--output-dir`、`--session-id`、`--scenario-config` 外逐 token 相同；10 个 run 的 `scenario_config_hash` 全部相同（`aa6099953...`）；两臂 APPROACH 阶段 prompt tokens 全部为 2346（模型输入无差异）。

### 3.4 三件事的明确区分

1. **Continuation 已整合**：成立（§3.1-3.3 源码 + 证据）。
2. **Continuation 在 S4 真正触发并产生执行差异**：部分成立——optimized 臂真实执行了节点检查循环并记录 `stop_reason=goal`，但 S4 路线只有 `w7→w8→park_entry` 三个节点，baseline fallback 预算（`parking_continuation_target_index`，`src/vln/carla/parking_control.py:132-161`）本已到达 park_entry，因此 **无 segment override、无调用/轮数/距离/授权段差异**（两臂均 1 调用、1 轮、5.488m、1 授权段）。
3. **Continuation 在 S4 带来可测量收益**：不成立。两臂 Approach p50（74.730s vs 69.298s）与全任务 p50（200.877s vs 191.745s）差异无因果通路：continuation 在模型调用之后运行、不改模型输入，且本场景未改变任何执行参数；差异幅度与 completion tokens 波动（895-1408）同量级。**不得将该时延差异归因于 Continuation——报告这一结论正确。**

结论：`CONTINUATION_INTEGRATION_CODE_AND_TEST_VALIDATED`；S4 上无执行路径差异，性能效果 `NOT_VERIFIED`（实验条件不足，非交付缺陷）。

---

## 4. STM Recovery 双写修复核查

### 4.1 Round Record / Round Event 数据结构正确分离

- `RoundEvent`（`src/vln/stm.py:176-213`）：携带 `event_index`（任务内独立严格递增）、`round_index`（归属轮次）、`event_type`、`source`、`payload`；`event_id = task:rN:eM`。文档明确"round event 不是第二个正式轮次"。
- `record_round_event`（`stm.py:616-662`）：只 append 到 `_events`（FIFO 上限 64），**从不调用 `_append_record`**。
- 严格递增约束原样保留：`_append_record`（`stm.py:1015-1023`）仍拒绝 `round_index <= last`。未发现任何捕获并忽略该 ValueError 的代码；未放宽约束。

### 4.2 Recovery 写入路径

- `_attempt_visual_recovery`（`carla_vln_navigate.py:1608+`）全部通过 `_record_recovery_stm_event`（`:1568-1605`）写 6 类事件：`visual_recovery_rejected`（`:1759`）、`visual_recovery_observation`（`:1812`）、`visual_recovery_model_result`（`:2008`）、`visual_recovery_refused`（`:1702/:2044/:2059`）、`visual_recovery_succeeded`（`:2075`）、`visual_recovery_finished`（`:2144`）。
- 写失败不上抛（telemetry 不打断安全路径）但**不吞掉**：失败以 `stm_write_error` 记入 collected 列表（`:1593-1601`），保留在结果证据中。
- 正式 Round Record 每轮恰写一次：`_record_stm_round`（`:2226-2287`，调用 `record_carla_round`），在 recovery 与执行/拒绝结果已知之后由 `:5529`（执行路径）及 `:4536/:4732/:4875`（拒绝/不确定路径）各调用一次。
- 下一轮严格递增：轮循环使用 `task_memory.next_round_index`（`stm.py:339-340`）。
- 下游可读：`events_for_round`（`stm.py:322-327`）；`_record_stm_round` 将本轮事件按 `event_id` 去重合并进 `round_result["stm"]["events"]`（`:2266-2277`）；`render_compact_context` 包含 events（测试断言，`tests/vln/test_stm.py:662+`）。

### 4.3 数据保留与兼容

- Recovery 原始观察（frame/state/image sha/size）、被拒判定（status/error_type/error_message/decision）、请求摘要（`_stm_request_summary`，`:1540-1565`，保留身份字段不保留全 prompt）均在事件 payload 中。
- 真实运行确认：10/10 run 的 `approach/result.json` `stm.records` 各有 1 条正式记录（round 1，outcome=software-succeeded）。campaign_summary 中 `stm_events: 0` 计的是 recovery 事件数（本次确为 0），**不是** STM 未写入。

### 4.4 验证状态（明确区分）

- `STM_RECOVERY_CODE_AND_TEST_VALIDATED`：**成立**。窄范围测试真实且针对性强：`tests/vln/test_carla_recovery_stm_events.py`（5 项：事件非轮次、CAP-11A-03 p5 历史序列复现并通过、写失败暴露、源级断言 `_attempt_visual_recovery` 无第二次轮记录写、请求摘要）；`tests/vln/test_stm.py`（24 项，含 `:484` 严格递增拒绝、`:662` 事件与记录共享 round_index、`:719` 事件后下一轮仍严格递增）。全部通过（实测）。
- `STM_RECOVERY_REAL_CARLA_RUNTIME_VALIDATED`：**不成立**。本次 5+5 无 Visual Recovery 触发（`recovery_used=false`、recovery 事件 0）。不能把 0 事件解释为运行时已验证。

---

## 5. Model HTTP 调用统计修复核查

### 5.1 事件生成与统计出口

- 真实 POST 每次产生一个 `model.http` span：`server_client.py:392-440`（text）与 `:469+`（image）。**异常路径同样落 span**：HTTP/超时失败时 `item.set(error=...)` 后 re-raise（`:413-419`），span 保留 error 元数据——失败/被拒调用不漏计。
- bridge 进程路径：`taichu_planner_bridge.py:213-235` 将 `backend.generate_image_with_metadata` 包在 `planner.model_call` span 中，底层 `ZDTaichuServerBackend` 发出的 `model.http` span 落入同一 trace（实测 10 run 的 model.http span producer 分布：`live_parking` 2 + `planner_bridge` 3，与阶段分布 TARGET_BINDING:2 / APPROACH:1 / TARGET_VERIFICATION:2 精确对应）。
- 统计唯一出口：`src/vln/observability/model_calls.py` —— 只从 trace 的 `model.http` span 生成行（`:92-174`），按 `span_id` 与 `server_response_id` 去重（`:110-115`），evidence 行仅做 enrich、不增行（`:96-101`）；失败显式计数（`:177-185`, `failures=requests-successes`）。
- 消费端一致：`cap10a01_benchmark.py:249-259`（trace 存在→`model_calls_source="trace.model.http"`，缺失→显式标注 `evidence_fallback_no_trace`）；`run_summary.metrics.model_calls = model_stats["requests"]`（`:287-294`）；`model_calls.jsonl` 由同一 rows 写出（`:484`）。未发现第二统计出口。

### 5.2 独立复算（不采信报告数字）

对 10 个 run 逐一复算 `trace.jsonl 中 event_name==model.http 的去重 span 数`、`model_calls.jsonl 行数`、`run_summary.metrics.model_calls`：

| run | trace | jsonl | summary | http_failures | 阶段分布 |
|---|---:|---:|---:|---:|---|
| baseline 1-5 | 5 | 5 | 5 | 0 | BIND 2 / APPROACH 1 / VERIFY 2 |
| optimized 1-5 | 5 | 5 | 5 | 0 | BIND 2 / APPROACH 1 / VERIFY 2 |

全部满足 `trace = jsonl = summary = 5`，`model_calls_source=trace.model.http`，重复 span_id=0、重复 server_response_id=0。campaign_summary 与之一致。

### 5.3 边界路径

- 被拒响应计数、recovery 前后调用计数、超时/HTTP 异常计数、重复 span/evidence 不双计、trace 缺失时的显式 fallback 标注——均由 `tests/vln/test_model_calls_accounting.py`（11 项，实测通过）覆盖，其中 `test_run_summary_uses_trace_count_not_the_round_count` 直接回归 CAP-11A-03 的 `model_calls=1 vs 实际 2` 缺陷。
- 本 campaign 真实运行中 5/5 调用全部成功（两个 binding 调用均为成功，系双视角绑定协议而非拒绝重试），因此**拒绝路径的修复只被测试证明、未被本次真实运行再次触发**——与 §4.4 同理，如实标注。
- 统计修复不影响执行/安全/生命周期：全部为只读 trace 派生（模块无 CARLA/控制导入）。

---

## 6. 自动化测试核查（实际执行）

命令与结果（本机 anaconda python + `PYTHONPATH=src`，pytest 8.3.4）：

```
PYTHONPATH=src python -m pytest \
  tests/vln/test_route_continuation.py tests/vln/test_stm.py \
  tests/vln/test_carla_recovery_stm_events.py tests/vln/test_model_calls_accounting.py -q
→ 63 passed          # 23 + 24 + 5 + 11，即报告所称“63 项相关测试”的确切组成

PYTHONPATH=src python -m pytest tests/vln -q
→ 2 failed, 1798 passed, 13 skipped in 16.67s
```

- 63 项相关测试覆盖：Continuation baseline 固定预算 / optimized 延伸到已验证目标 / 决策点停止 / 阻塞、stale、unknown clearance 停止 / 首边阻塞零运动 / 定位不确定停止 / 路线后缀不一致停止（`test_route_continuation.py:93-486`）；STM 轮账本、严格递增拒绝、事件-记录共享轮次、事件后递增（§4.4）。
- 2 个失败为**既有失败**，与本次改动无关：`test_image_input.py::test_existing_repository_image_summary` 与 `test_server_client.py::test_the_four_repository_images_are_all_loadable`，断言 `images/` 恰有 4 张图，实际 12 张；多出的 8 张微信截图 mtime 为 **2026-10-17 17:03**，早于本次交付（11-03）；git diff 显示这两个失败测试本身未被修改。
- 测试为真实逻辑测试而非空壳 mock：recovery 事件测试直接加载生产脚本 `carla_vln_navigate.py` 执行真实 helper；统计测试加载 `cap10a01_benchmark.py` 执行真实 `_metrics`/`_write_run_evidence`。
- 报告未提及 13 skipped（数量小，属标注不完整，非错误）。

---

## 7. 5+5 CARLA A/B 原始证据核查

### 7.1 交错执行与条件一致性（成立）

按 trace.jsonl 最早 start_time 排出的权威时间线（UTC）：

```
smoke_optimized_s4  13:35:22   （optimized 冒烟，不计入）
campaign S3 预检    13:50:41   （S3_w4_aisle_far，SAFETY_STOP@binding，不计入）
baseline run_1      13:55:17
preflight S2 预检   13:58:56   （S2_w5_aisle_mid，SAFETY_STOP，不计入）
optimized run_1     14:07:04
baseline run_2      14:10:26
optimized run_2     14:14:14
baseline run_3      14:17:47
optimized run_3     14:21:29
baseline run_4      14:24:41
optimized run_4     14:28:09
baseline run_5      14:30:58
optimized run_5     14:34:09
```

正式 5+5 严格 b/o 交替，无重叠；预检样本独立存放、未混入统计（campaign_summary 的 n=5+5 与目录一致）。

- **live binding 真实运行**：10/10 run 的 trace 含真实 `model.http` POST（server_response_id、usage、finish_reason 齐全），approach 走 `planner.exchange`→Kernel `planner.plan` 链。
- **源码未在 A/B 期间修改**：26 个含 git 块的 result 文件 status_short 签名完全一致（head=9cd14ce6、worktree_clean=false、531 项）；关键源文件 mtime（本地 21:25-21:34）全部早于正式 A/B 窗口开始（本地 21:55:16）。注意 git 快照只含路径列表不含内容哈希，mtime 是辅助证据；两者结合支持"期间未修改"。
- **模型参数/场景一致**：scenario_config_hash 唯一；prompt tokens 2346 唯一；命令除预期 flag 外逐 token 相同。

### 7.2 结果与失败真实性（成立，样本完整）

- Baseline 5×FAILED：全部 ENTRY 阶段 `EntryGeometryError: entry route rejected: required_steer_exceeds_limit:56.908`；entry evidence `entry_completed=false, kernel_executions=0`——几何门在运动前拒绝，两臂同值（确定性条件，与 Continuation 无关）。
- Optimized 3×FAILED（同上几何失败）+ 2×SAFETY_STOP：以 optimized run_2 为例，`verification.attempts[0]` 内 view_a 模型输出 `A: 空闲 … CONTINUE_CURRENT_STAGE`、view_b 输出 `A: 占用 … PROPOSE_SAFE_STOP`；verification skill `reasons=["target_occupied:attempt01_02_view_b"]`、`stage_history=[APPROACH_COMPLETED, VERIFYING_TARGET, REJECTED]`、`stopped=true`，最终 `RuntimeError: live target verification failed`→SAFE_STOP。这是安全门控正常工作（跨视角冲突→拒绝→停止），**未放宽任何门控**。
- 碰撞：approach `collision_events=[]`；campaign 口径"记录碰撞事件 0"准确。注意 verifier 未运行，故这是"无记录碰撞事件"，不是 verifier 认证的零碰撞——报告措辞（"记录碰撞事件"）与证据相符。
- 两臂均未到 FinalParkingVerifier / ParkingCompletionGate：`verifier.json`、`completion_gate.json` 均为 null。**泊车成功率结论不能得出，报告未越界声称。**

### 7.3 p50 复算（独立重算全部通过）

baseline Approach round wall p50=74.730、optimized 69.298；全任务 p50 200.877 / 191.745；completion tokens p50 1288 / 1221；model wall p50 72.641 / 67.255——与 5 样本最近秩中位数逐一吻合。optimized 时延略低**不可归因于 Continuation**（§3.4）。

---

## 8. Session 生命周期与证据完整性

1. **原始证据中无 Session close/destroy 记录**：10/10 run 的 `session.json`（get/close/get_after_close）全为 null；trace 中有 `session.create`（accepted, READY）与 12 条 kernel.request，但**无 `session.close` 请求**；`session.lifecycle` span `close_state=null`。
2. **根因是采集路径结构性缺失而非文件丢失**：close 代码块位于 FINAL_VERIFICATION 阶段完成流程内（`carla_cap08c02_live_parking.py:1755-1805`），不在 `finally` 兜底；本次全部 run 在 ENTRY/TARGET_VERIFICATION 即止，close 从未执行。runner 的 `finally`（`:2578-2586`）只停 planner bridge。
3. **既有行为，非本次回归**：CAP-11A-03 中 SUCCESS run 的 close=DESTROYED，而其唯一 SAFETY_STOP run（optimized run_05）同样 close=None——失败/停止路径不关 Session 是整合前即存在的结构属性。
4. **资源残留**：每 run `metrics.cleanup={destroy_errors:[], leftover_vln_actors:0}`（VLN actor 清理干净）；但每个 run.log 含 4 行 `ERROR: failed to destroy actor ...`（CARLA 侧非 VLN actor 销毁失败），未进入结构化 cleanup 证据。kernel host 进程停止无 trace 记录（无 `kernel.host.stop` span），Session 是否随进程终止**无法从现有证据确认**。
5. **对验收的影响**：不推翻本次三项工程修复与 A/B 统计结论，但构成证据缺口（P1，列 §9）。不得推断 Session 已正常关闭——报告"Session close: 未记录"的披露是诚实的。

---

## 9. 发现的问题

| 级别 | 问题 | 证据 | 影响 |
|---|---|---|---|
| P1 | Session close 只在 FINAL_VERIFICATION 后执行，失败/安全停止路径 10/10 Session 无 close 记录；kernel host 停止无 trace | `carla_cap08c02_live_parking.py:1755-1805`（阶段门控）、`:2578-2586`（finally 无 close）；10×session.json=null | 证据完整性缺口；既有行为；不阻塞本次验收，须在后续 CAP 修正 |
| P2 | `--experiment-group baseline` 被 runner 硬编码，optimized 5 个 run 的 trace 元数据 `group=baseline` | `cap10a01_benchmark.py:531`；optimized run_1 命令 | 纯标签错误（该 flag 只做 memory 一致性校验与标注，两臂 memory 均禁用，无行为影响） |
| P2 | campaign_summary 聚合逻辑（schema `vln.cap11a04.ab_summary.v1`）未固化为入库脚本，不可直接复跑 | scripts/、src/ 中 grep 无该 schema | 可复现性弱化；本评审已独立复算全部字段并吻合，故仅记档 |
| P2 | run.log 的 4 行/runner CARLA `failed to destroy actor` 错误未反映到结构化 cleanup 证据（`destroy_errors=[]`） | 10×run.log vs metrics.cleanup | 非运动安全问题；证据对齐缺口 |
| P2 | campaign_summary 的 `stm_events` 字段名易误读（实为 recovery 事件计数；正式 STM 记录每 run 恰 1 条存在于 approach/result.json） | campaign_summary.json vs approach/result.json `stm.records` | 命名歧义，无数据错误 |

无 P0。

---

## 10. 已经成立的结论

1. **Continuation 生产整合正确**：完整算法（非开关空壳）、baseline 臂行为与整合前一致（证据级确认）、运动仍全部经 Kernel 授权（10/10 各 1 条 completed 授权交易）、预执行停止路径零运动零许可。
2. **STM Recovery 双写修复在代码与测试层面成立**（`STM_RECOVERY_CODE_AND_TEST_VALIDATED`）：Round Record/Round Event 正确分离、严格递增保留、recovery 证据完整保留并可下游读取、历史 p5 序列回归通过。
3. **Model HTTP 统计修复成立**：trace 单一事实源、失败/拒绝/超时不漏计、去重防双计；10/10 run 四层证据（trace/model_calls.jsonl/run_summary/campaign_summary）独立复算一致（5=5=5=5，failures=0）。
4. **测试声明属实**：63/63 相关测试（=route_continuation 23 + stm 24 + recovery_events 5 + model_calls 11）与 tests/vln 1798 通过、2 个既有图片数据失败，全部实测复现。
5. **A/B 实验记录真实完整**：严格交错、同源码/同配置/同模型参数、live binding 真实调用、样本无删改、失败与安全停止均可在原始 trace 中复核、Kernel 授权链完整、无碰撞事件记录。
6. **报告边界声明诚实**：未声称 Continuation 性能收益，未声称泊车成功率改善，如实披露 Session close 未记录与 S4 不具区分度。

## 11. 尚未被证明的结论

1. Continuation 在 S4（或任何场景）的性能收益——本次两臂无执行路径差异，S4 路线过短，`NOT_VERIFIED`。
2. Recovery Event 的真实 CARLA 运行时写入（本次 0 触发）——`STM_RECOVERY_REAL_CARLA_RUNTIME_VALIDATED` 不成立。
3. 被拒/超时调用的真实运行计数行为（仅测试证明；本次真实运行 0 失败 0 拒绝）。
4. 泊车成功率或 Optimized 泊车能力优于 Baseline——两臂 0 SUCCESS，均未达 Verifier/Gate。
5. 对其他场景/路线的泛化。
6. 每次运行 Session 的最终状态（含 kernel host 进程终止）——证据缺口。

## 12. 最小必要的修正建议（限定范围）

1. **Session close 兜底**：在 live runner 的 `finally` 路径对已创建 Session 补一次 `session.close`（幂等）并记录 close/get_after_close，使失败/安全停止路径同样留痕（对应 P1）。
2. **修正 `--experiment-group` 透传**：`cap10a01_benchmark.py:531` 改为传递真实臂标签（对应 P2 标签错误）。
3. **固化 campaign 聚合脚本**：将 `vln.cap11a04.ab_summary.v1` 的聚合逻辑入库（scripts/），使 campaign_summary 可一键复算（对应 P2）。
4. **cleanup 证据对齐**：把 CARLA 侧 destroy 失败行纳入结构化 `cleanup` 字段（对应 P2）。

以上建议均不要求改动本次已验收的修复语义，不涉及架构调整。

---

## 附：本评审实际执行的命令清单（要点）

- `git branch --show-current && git rev-parse HEAD && git status --short && git diff --stat`
- 10 run 交叉复算：trace `model.http` 去重计数 × model_calls.jsonl 行数 × run_summary.metrics × campaign_summary（Python 脚本，结果见 §5.2 表）
- 时间线：各样本 trace.jsonl 最早 `start_time`（§7.1）
- 一致性：10×command 逐 token diff、scenario_config_hash 集合、26 个 result 内嵌 git 块 status_short SHA256 签名
- 测试：`PYTHONPATH=src pytest tests/vln/test_route_continuation.py tests/vln/test_stm.py tests/vln/test_carla_recovery_stm_events.py tests/vln/test_model_calls_accounting.py -q`（63 passed）；`PYTHONPATH=src pytest tests/vln -q`（2 failed, 1798 passed, 13 skipped）
