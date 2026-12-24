# CAP-18.03-08-39-D2 GLM-5.3 独立审计报告
## Evidence-Budget-Aware Staging Search & Joint Selection Repair

- 审计执行（UTC+8）：2026-12-16
- 审计者：GLM-5.3（D1 根因调查同一审计者）
- 性质：独立只读审计。未修改任何文件，未启动/重启 CARLA/Taichu/Kernel，未创建 Session/Permit/HMAC，未调用 parking.move，未执行真实运动。

---

## A. Executive Verdict

**最终裁决：ACCEPTED_WITH_NOTES**

- **P0：0　P1：0　P2：0　P3：4**（见 §I）。
- 一句话：D2 真实完成了 WP1–WP6 全部六项工作——性能数字经我从原始记录独立复算精确吻合、deadline fail-closed 行为经我直接调用生产函数独立验证、缓存 key 完整性与 `route.source` 排除经源码级证实、五变体 replay 输入由断言强制锚定 D1 原始工件——**但其收益仅由离线 replay 支持，对真实 CARLA 执行链的效果 NOT_VERIFIED**（D2 报告自身如实披露，本审计确认该披露准确）。

## B. Evidence Inventory

实际读取：

- **CAP-39 原始工件**：`run-01/alignment/entry_recovery.json`（evidence 生命周期/搜索/joint 全量）、`alignment/result.json`、`alignment/kernel_bridge_transactions.jsonl`（3 笔）、`alignment/kernel_bridge_transactions.live.jsonl`（3 笔，replay 输入）、`alignment/entry_feasibility.json`、`alignment_rounds.json`、`alignment_authorization.json`、`run-01/result.json`、`PARTIAL_RUN_README.txt`。
- **D2 replay 工件**：5 变体 `result.json` 全量、4 份 `performance_records.jsonl`（各 7931 条逐条重算）、`robust_scenario_coverage.json`、`cache_audit.json`、`evidence_deadline_trace.json`（经 result 内嵌 trace）、目录清单。
- **源码**：`evidence_deadline.py`（全文 408 行）、`deterministic_cache.py`（全文 180 行）、`performance_instrumentation.py`（traced_operation/performance_scope）、`entry_route.py`（cache key + route_geometry_audit + uncached audit）、`entry_maneuvers.py`（staging search deadline 路径、qualify、selector 循环）、`joint_staging_feasibility.py`（3 处 scope/异常转换）、`carla_cap07b03_align.py`（deadline 构建 :4041-4063、传播点 :4059/:4232/:4433、is_active :5431/:6244）、`cap18_03_08_39_d2_replay.py`（输入重建/断言/逻辑时钟）。
- **测试**：`test_cap18_03_08_39_d2_evidence_budget.py`（19 项全读+独立运行）；批次日志 `batch1..batch4`、`d2_new_tests_final.log` 尾部核对；本人独立运行 19+150+37 项。
- **Git/diff**：`git_diff_stat_final.txt`（34 行全量 stat）、`d2_touched_files_worktree_diff.patch`（4 tracked 文件 worktree diff）、`agent_kernel_state_final.txt`、live git 状态。
- **缺失/不存在**：baseline 变体无 `performance_records.jsonl`（baseline 设计为无 instrumentation——如实，不算缺失）；未发现其他缺失。

## C. CAP-39 Original Run Reconstruction（独立重建）

与 D1 调查一致并复核（关键锚点）：02:52:28/02:52:30 approach telemetry received → 02:54:47.849 alignment start → 02:54:48.113 authorization 签发（30min，expires 03:24:48.113）→ alignment round 43 ticks wall 0.949s → **02:57:46.427 evidence captured_at**（43 合格 FORWARD 样本 received_utc）→ 03:00:44.6 recovery entry（age 178.191）→ staging search ~1132.9s（105/20/10，SELECTED R5.110）→ ~03:19:37 joint entry（age 1311.074）→ nominal 176.124s + compensated 239.33s → 03:24:48 authorization 过期 → 03:27:46 evidence deadline → ~03:28:39 exit（age 1852.521，EVIDENCE_INSUFFICIENT）→ reobservation 418 样本 0 合格（stale 1853/2168/2170s）→ 03:28:39.68 SAFE_STOP + revoke。

独立验证补充（本轮新增）：`kernel_bridge_transactions.live.jsonl` 存在且含同 3 笔事务——replay 输入来源真实。D1 根因六项：staging search 主耗时 CONFIRMED、joint evaluation 主要成本 CONFIRMED（415.5/541.4s）、evidence expiry 触发 CONFIRMED、reobservation 仅重分析旧 telemetry CONFIRMED、无新 steering telemetry CONFIRMED（事务级批接收，期间无运动）、authorization 规划期间过期 CONFIRMED。

## D. WP1–WP6 Independent Findings

- **WP1 instrumentation：PASS**。7931 记录 ×4 变体逐条验证：0 条无效计时；op 计数与声明逐一吻合（route_geometry_audit 7080/2162 hits、tracking_preview 471/69、generate_entry_candidates 177、screen 105、selector 36、qualification 35、joint_endpoint 14、restaging_plan 2、endpoint_gen 2、9 个单例）；schema 含全部声明字段；`traced_operation` 以 `except BaseException` 记录 EXCEPTION+failure_reason；stage 总耗时来自 result.json phase 计时器（monotonic 包络），**非 span 求和——无嵌套重复计入**；开销实测 2.83%（声明 1–3% 内）。局限：覆盖粒度为声明操作点，selector 内部更深子步骤未逐点插桩（可接受）。
- **WP2 deadline propagation：PASS**。合并语义（min deadline/any-expired/missing→ineligible/`now>deadline` 严格边界）与既有 validity `age>max` 一致；三源（validity/evidence/phase window）同源于本轮证据，earliest-wins 为保守方向；传播点经 grep 逐点核实（entry_route audit 前/中/后、entry_maneuvers select/candidates 多点、joint 三处 scope+异常转换、align 三处入口传参）；双层防御（内部 raise→外层 abort→`EVIDENCE_INSUFFICIENT, selected=None, candidates=[]`）。**独立行为验证**（非测试断言）：直接调用生产 `find_executable_entry_staging_pose` 传入已过期显式 deadline → `EVIDENCE_INSUFFICIENT / selected=None / poses_checked=0 / termination=evidence_expired_during_staging_search / selector 实调 0 次` ✓。
- **WP3 deterministic cache：PASS**。key 覆盖审计：`route_cache_key_payload` 含 algorithm 标签+route_hash（=sha256(points+segments+target+bay/slot/approach ids，覆盖几何)）+length+start/target pose+heading+footprint+bay_polygon+obstacle_points+全部 tolerances；**`route.source` 排除正确**——`_route_geometry_audit_uncached` 源码 0 处使用 `.source`（audit 消费 points/cumulative/length/target_heading/obstacles/footprint/bay_polygon，全部在 key 内）。deepcopy 存取双侧、异常不缓存、episode/version 隔离、`cache_disabled` 置 None 真绕过、eviction 仅影响重算。**freshness 隔离**：不缓存 validity/authorization/decision；`raise_if_active_deadline_expired("..._start")` 位于 cache lookup **之前**（entry_route.py:238），命中结果仍过 deadline gate——测试 `test_cached_route_audit_is_rejected_after_deadline_expiry` + 我对代码路径的独立核实 ✓。复算：hits 2231（2162+69）、saved_ms 276,578.480（报告 276,578.474，6µs 级聚合舍入）——**由真实记录支持**；cache_disabled_control 7931 记录同构 0 hits，证明缓存不改变调用结构。
- **WP4 authorization audit：PASS**。行号声明抽查（authorize_alignment alignment.py:1304 ✓、生产 ttl_s=1800 四处 ✓、align 默认 600 ✓、max_age 1800 entry_reachability:172 ✓、is_active :5431/:6244 ✓、失败/异常 revoke 双路径 ✓）；AlignmentAuthorization vs Agent-Kernel Permit/Session/Context Revision 区分正确（scope ALIGNMENT、permits_entry=False、single-use、与 Kernel single-use Permit 双重门控）。D1 事实（03:24:48 过期早于 03:28:39 结束）确认。
- **WP5 tests：PASS**。19/19 独立复跑通过；测试驱动真实生产函数（真实 staging search、真实缓存、真实 deadline、真实 main 路径）；关键拒绝路径（缓存命中后过期拒绝、joint 带缓存过期拒绝、robust 需全部 endpoint scenarios、异常不缓存并传播、recorder-only 不强制 deadline）均有断言。批次日志 batch2/3/4 = 261/26/128 与声明一致，且本人独立抽查 37+150 项相关回归全过。注意：日志文件未嵌入解释器版本头（环境以 D2 报告文字 + replay 结果 schema 佐证）。
- **WP6 offline replay：PASS（边界如实）**。输入真实性由**断言强制**：replay 从 `kernel_bridge_transactions.live.jsonl` 用生产分析器重建 evidence，并 `assert` captured_at/sample_count/high_command/support_envelope 与 D1 记录逐项一致 + current_pose 断言——非报告复制、非手工构造；锚点取自 D1 工件字段 `phase_qualification.now_utc`。逻辑时钟 = 锚点 + 实测 replay 耗时（确定性且与原始事件时间关系正确：锚点为真实 D1 时刻）。五变体中间状态逐一吻合（105/20/10、dispositions 9/10/1/85、endpoint_selector_calls 14、joint_evaluations 2、production_route_hash 一致）——非仅比较最终字符串。**性能独立复算**：1273.089 vs 1542.476 → 节省 269.387s=17.465% 精确；vs deadline_aware 283.331s=18.204% ✓。**Robust integrity**：nominal NOMINAL_ONLY（6/8 evaluated，2 fail-fast）≠ compensated ROBUST_EXECUTABLE（8/8）；`nominal_only_upgraded_to_robust=false`、scenario_reduction=false、compensated_deleted=false；D1 recorded 8th endpoint 过期被拒（`production_selector_not_selected:INFEASIBLE`，本人从 D1 工件直接读取）vs 新鲜重放 8/8 通过——差异由证据状态解释，非逻辑改动。

## E. Performance Recalculation（独立复算表）

| Variant | Builder | Staging | Joint | Total（result.json `elapsed_s`） | Exit age | Exit remaining |
|---|---:|---:|---:|---:|---:|---:|
| baseline | 28.317 | 964.927 | 549.227 | **1542.476** | 1720.657 | 79.343 |
| instrumentation | 29.214 | 993.618 | 563.225 | **1586.063** | 1764.244 | 35.756 |
| deadline_aware | 28.647 | 972.567 | 555.201 | **1556.420** | 1734.601 | 65.399 |
| cache_enabled | 25.656 | 796.252 | 451.119 | **1273.089** | 1451.214 | **348.786** |
| cache_disabled_control | 27.848 | 957.998 | 551.317 | **1537.169** | 1715.349 | 84.651 |

- 节省 = 1542.476−1273.089 = **269.387s（17.465%）** ✓；vs deadline_aware 283.331s（18.204%）✓。
- saved_ms 从 cache_enabled 记录逐条求和 = **276,578.480ms**（报告 276,578.474）；hit_ms 622.725 单列未混入 ✓——无父子 span 重复累计（saved_ms 只在 hit 记录的 metadata 中计入一次）。
- instrumentation 开销 = +43.587s = **+2.83%**（声明 1–3% 内）。
- cache_enabled vs cache_disabled_control：1273.089 vs 1537.169（−264.080s）——同代码同输入仅开关 cache，控制组设计消除实现差异混淆 ✓。五变体并行运行的 CPU contention 风险：各变体串行/独立目录运行（wall start 互错），且 control 与 deadline_aware/baseline 量级一致—— contention 影响不改变结论方向。
- **D1 投影审计**：D1 消耗 1674.336s 与窗口 1621.809s（=1800−178.191，自 recovery entry 起）**同一时间基准**（均为 recovery-entry→selection-exit 区间）→ 投影 1404.949s、余量 216.86s 的比较成立；但属投影而非证明（replay 主机较 D1 快 ~132s，baseline replay 1542.5s 未复现 D1 的 expiry——D2 已如实披露）。

## F. Cache Correctness

- key 覆盖：algorithm/version/episode_id/route_hash/length/start+target pose/heading/footprint/bay_polygon/obstacle_points/10 项 tolerances——独立列出 audit 实际消费的输入并逐项比对，无缺漏；`route.source` 不参与 key **且不参与计算**（源码级验证）。
- 命中证据：2162+69 次命中记录含 saved_ms（原始 compute_ms），cache_disabled_control 同点 0 命中。
- freshness 隔离：缓存对象仅 route_geometry_audit dict 与 tracking_preview 结果；无 validity/authorization/permit/selector 决策命名空间；命中路径仍执行 `raise_if_active_deadline_expired`（lookup 前+后）；外层 robust gate 与 exit freshness 检查不变。
- 副作用：deepcopy 双侧无共享污染；exception 不缓存；eviction 仅触发重算；单线程假设成立（contextvar 线程局部——见 P3-3）。

## G. Robust Evaluation Integrity

- nominal：NOMINAL_ONLY，6/8 endpoints evaluated（2 fail-fast 短路——与 D1 recorded 一致：fail_fast 语义"首次失败即拒，但已接受的候选仍评估全部场景"）。
- compensated：8/8 evaluated，全部通过 → ROBUST_EXECUTABLE（replay）；D1 真实运行同 compensated 的 8th endpoint 在证据过期后被 selector 拒（`production_selector_not_selected:INFEASIBLE`，D1 工件直接读取）→ NOMINAL_ONLY。差异由证据状态解释：**过期不是 NOMINAL_ONLY 的唯一决定因素，selector 在过期下拒绝 endpoint 是 fail-closed 的一部分**。
- scenario 数量 4、无缩减；endpoint_selector_calls=14 与 D1 一致；`NOMINAL_ONLY != ROBUST_PASS` 语义保持（测试 + coverage artifact 双证）。

## H. Safety and Git Audit

| 检查 | 结果 |
|---|---|
| Agent-Kernel（独立 checkout） | main@dcd1341、dirty=0 ✓（本轮实测） |
| Agent-Kernel/VLN-AVP 内 Kernel 头文件 | mtime 2026-12-03，历史 dirty 未变 ✓ |
| evidence TTL 1800s | 未改（entry_reachability:172 + 测试固定）✓ |
| authorization TTL | 未改（生产 1800/默认 600）✓ |
| clearance 0.20m | 未改 ✓ |
| endpoint scenarios | 4 个，未缩减 ✓ |
| compensated evaluation | 保留 ✓ |
| NOMINAL_ONLY 升级 | 无 ✓ |
| selector 顺序/候选生成/robust 语义 | 五变体+D1 中间状态逐一一致（经验性等同）✓ |
| 历史 telemetry 冒充 fresh | 无（replay 显式 historical 标记；未写 live 目录）✓ |
| Session/Permit/真实运动 | 无 ✓ |
| git | branch/HEAD 未变；tracked-modified 33（32+entry_route.py 进入 tracked-modified——D2 修改）；untracked 保留；无 commit/push/reset ✓ |
| 408 条 final status vs 本轮 399+新增 | 增量来自 D2 新文件与其后本审计前状态，无清理行为 ✓ |

## I. Findings

- **P3-1**：`git_diff_stat_final.txt` 为全量 34 文件 stat（含历史 Agent-Kernel 条目），与报告 §G.2"仅 2 个 CAP-38 相关 tracked 文件"表述并存易误读（同 CAP-38 情形）。影响：文档。不需阻塞。
- **P3-2**：`cache_audit.json` 顶层统计字段为 null（数据嵌在 by_namespace/内部结构），直接读取顶层会得到空值。影响：可观测性。
- **P3-3**：deadline/cache 均为 contextvar（线程局部）——若未来将 staging/joint 计算移入线程池，强制会静默失效。当前全串行 ✓；建议在模块 docstring 记录该边界。
- **P3-4**：未传显式 `evidence_deadline` 时 staging/joint 无内部强制（自动推导已按初次回归修复移除）——依赖外层未改动的 `evaluate_steering_evidence_validity` live gate 兜底。生产入口 :4041-4063 仅在有真实 captured_at 时构建 deadline ✓ 语义自洽，但"单层 vs 双层"依赖关系应文档化。
- 无 P0/P1/P2。

## J. Final Acceptance Matrix

| 任务 | 结果 | 独立证据 | 未完成或风险 |
|---|---|---|---|
| WP1 instrumentation | **PASS** | 4×7931 记录逐条重算；op 计数/字段/开销吻合 | 覆盖粒度为声明操作点 |
| WP2 deadline propagation | **PASS** | 源码逐点 + 独立行为验证（EVIDENCE_INSUFFICIENT/0 selector calls） | contextvar 线程边界（P3-3） |
| WP3 deterministic cache | **PASS** | key 源码级审计 + 2231 hits/saved 276,578.480ms 复算 + source 排除验证 | 死区/估计性见 K |
| WP4 authorization audit | **PASS** | 行号抽查 + D1 原始记录比对 | — |
| WP5 tests | **PASS** | 19/19 独立复跑 + 37/150/221 独立回归 + 批次日志核对 | 日志无解释器版本头 |
| WP6 offline replay | **PASS** | 五变体 result/records 复算精确吻合；输入断言强制 | replay 未复现 D1 expiry（主机差 132s） |
| Safety audit | **PASS** | patch 扫描 + 常量核对 + coverage artifact | — |
| Git integrity | **PASS** | branch/HEAD/Agent-Kernel/工件 sha 抽查 | 报告 stat 表述（P3-1） |

真实执行效果：**NOT_VERIFIED**（无新真实运行——按任务边界）。

## K. Limitations

1. 本次及 D2 均**无真实 CARLA 车辆运动**：`NOT_RUN`。
2. 仅由离线 replay 支持的结论：269.387s 节省、exit 余量 79.3→348.8s、五变体逻辑等价、robust R5.028 选择。
3. 仍未验证的生产行为：cache/deadline 在真实 CARLA RPC 时延分布下的端到端效果；真实 run 中 compensated 8/8 endpoint 是否通过（D1 曾因过期拒绝）；真实授权窗口内的完整 Restaging→Reobservation→Entry 链。
4. 单元测试、源码检查与离线 replay 均不构成真实执行验证；1674.3−269.4=1404.9s 是**投影**，其成立依赖真实主机耗时比例接近 replay 比例。

## L. Final Verdict

**ACCEPTED_WITH_NOTES。** 理由：六个 WP 全部完成且关键正确性经独立手段验证（原始记录复算、源码级 key 审计、生产函数直接调用的行为验证、五变体中间状态比对）；无 P0–P2；安全约束与仓库完整性完好；D2 对自身限制（无真实运行、replay 主机差 132s、投影非证明）的披露经查准确。四项 P3 均为文档/可观测性/边界说明，不阻塞验收。**本审计不授权任何真实车辆运动；下一次真实运行的效果验证仍是未闭合项。**
