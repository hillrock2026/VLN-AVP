# CAP-18.03-08-40A GLM-5.3 独立只读审计报告
## Production Deterministic Cache Activation & Runtime Readiness

- 审计执行（UTC+8）：2026-12-16
- 审计者：GLM-5.3（D1/D2/CAP-31/32/34/36/38 同一审计者）
- 性质：独立只读审计。未修改任何文件/工件，未运行 CARLA/车辆运动，未创建 Session/Permit/HMAC，未做任何 Git 写操作。

---

## A. Verdict Summary

| 项目 | 结论 |
|---|---|
| **Overall Verdict** | **PARTIALLY_ACCEPTED** |
| P0 / P1 / P2 / P3 | **0 / 1 / 0 / 4** |
| Production Cache 是否真实激活 | **是（已确认）**——`_execute_wide_reposition_recovery` 在生产入口内建立 episode-scoped `deterministic_cache_scope`（carla_cap07b03_align.py:4185），真实 `route_geometry_audit`/`_tracking_preview` 在该 scope 内产生可观测 hit（测试 2/10 + cache_stats 持久化验证） |
| CAP-40A 全部任务是否完成 | **否**——缓存激活/隔离/生命周期/回归（WP1/3/4/5）完成且验证；**WP2.3 authorization 闸门在真实生产路径无效（P1）**，生产调用方传入 dict，`_authorization_inactive()` 对 dict 返回 False → 两道闸门静默跳过 |

## B. WP1 — Production Cache Scope

- **生产入口真实接入（VERIFIED）**：`scripts/carla_cap08c02_live_parking.py:1666` `_run_entry_restaging` → :1671 调用 `align03._execute_wide_reposition_recovery`（唯一生产调用点）；cache scope 建立于 **align:4185** `with _recovery_cache_scope():`（定义 :4085-4115），在生产编排函数内、非 replay/测试专属。
- **Scope 覆盖（VERIFIED，含精确边界）**：scope 主体 :4186–~4513，内含 production route builder（:4205 `builder(...)`）、staging search（:4246 `find_executable_entry_staging_pose`）、robust staging selection（:4472 `select_robust_staging`，含 nested route qualification/compensated/robust endpoint 评估）与 selection metadata 持久化（:4316）。:4514 起为函数级后处理（robust plan 物化、lateral correction、post-reposition alignment）——**不在 scope 内**，且该段代码不调用被缓存命名空间（route_geometry_audit/_tracking_preview 仅在 entry_route/entry_maneuvers 搜索/评估路径）。
- **Execution 边界（VERIFIED，与报告一致）**：`execute_reposition_plan`（:5073）在 scope 退出后的独立 `try:`（:5072）内；scope 退出后 contextvar 经 token reset 清空，执行期/execution-time replan（`_search_alternative_staging` :4721）运行于 `current_cache()=None` → 无缓存复用、无缓存泄漏 ✓。
- **Episode 隔离（VERIFIED）**：`cache_episode_id = f"{SESSION_ID or TASK_ID}:{TASK_ID}:entry-recovery:{out_dir}"`（:4080-4082）；生产 SESSION_ID 由管线注入非空；`out_dir` 每 run 唯一；缓存 key 再含 episode_id（deterministic_cache.py:78-85）；测试 5 断言双 episode 不同 cache 对象/id 且互不共享条目。
- **生命周期清理（VERIFIED）**：`_recovery_cache_scope` finally 中无条件恢复 contextvar（token reset 于 `deterministic_cache_scope`）并持久化 `record["deterministic_cache"]` + `reposition_cache_stats.json`；文件写入异常被捕获（不掩盖原异常——record 更新在 try 之外）；测试 1（正常）、8（异常）、9（disabled）分别验证。嵌套 scope token reset 正确（D2 已验）。
- **Scope 内 cache 对象一致性（VERIFIED）**：测试 1 断言 builder/staging/selection 三处 `current_cache()` 为同一对象、同一 episode id。

## C. WP2 — Safety Integrity

- **Cache key（VERIFIED）**：route audit key = algorithm 标签+route_hash（=sha256(points+segments+target+ids)）+length+start/target pose+heading+footprint+bay_polygon+obstacle_points+全部 tolerances（entry_route.py:178-225）；tracking preview key = route payload+start_pose+tolerances.to_metadata+budget.to_metadata（entry_maneuvers.py:4173-4194）。`route.source` 排除正确：audit 源码 0 处使用 `.source`（D2 已证，本轮复核）。测试 3/4 以真实生产缓存验证 obstacle/tolerance 变化 → miss（且 obstacle 变化时 route_hash 不变仍 miss——证明 key 独立包含 obstacles，非测试构造 key）。
- **Deadline（VERIFIED）**：`route_geometry_audit` 在 cache lookup **之前** `raise_if_active_deadline_expired("..._start")`（entry_route.py:238）、compute 前后（:242/:244）与返回前（:257）各检一次；`_tracking_preview` 同构（:4213/:4217）；测试 6 以真实 deadline+真实 audit 验证过期后 hit 不增长、抛 `EvidenceDeadlineExpired`；D2 deadline 传播未回退（25 项聚焦回归含 D2 过期测试 PASSED）。
- **Authorization（**FAILED——P1，见 §G Finding-1**）**：`_authorization_inactive()`（:4117-4132）对**无 callable `is_active` 的 dict/None 返回 False（视为 active）**。生产唯一调用链传 dict：live main :5065 `"authorization": alignment_run["authorization"]` ← `_run_alignment` :3071-3079 `auth = json.loads(alignment_authorization.json)` → `_run_entry_restaging`(:1576) → `_execute_wide_reposition_recovery`(:1671)，**中途无 `from_metadata` 转换**（live_parking 全文无该函数）。因此 `pre_planning`(:4172)/`pre_execution`(:5059) 两道闸门在真实生产路径**永不触发**：expired/revoked/identity-drift 不会在此层阻止 planning/execution。测试 7 传入真实对象 → 通过 → 掩盖生产差异。`source_change_inventory.md` 声称 "production AlignmentAuthorization object is checked" 与实际不符。无授权对象/许可被缓存 ✓。
- **动态检查与 robust endpoint（VERIFIED）**：`_drive_reposition_phase` 逐 tick 动态安全（CAP-31/32，本轮未变）；`select_robust_staging` 在 scope 内每评估仍重建 candidate/qualification、endpoint scenarios 4 个全跑（D2 coverage artifact + 本轮 joint_staging_feasibility mtime=D2 未改）；nominal 缓存结果不替代 compensated 评估（评估内未使用缓存命名空间）。
- **阈值完整性（VERIFIED）**：CAP-40A 窗口（12-16 14:18）仅触碰 align+新测试文件；TTL 1800（entry_reachability:172）、clearance 0.20（entry.py:221）、MAX_STEER 45°（route_control:59）、hull margin 0.03（reposition_safety:102，CAP-38 后未变）、endpoint scenarios 4（joint_staging_feasibility，D2 后未变）全部保持。

## D. WP3 — Production Integration Tests

10/10 独立复跑通过（1.13s，与日志 1.14s 一致；`tests/cap40a_new_tests.log` EXIT=0）。逐项：

1. cache context 建立——**真实生产入口**；builder/staging/selection 三点同 cache 同 id；stats 落盘 ✓（orchestration 级）。
2. cache hit——builder_stub 内调用**真实** `bay03_entry_route`+`route_geometry_audit`+真实 `_tracking_preview`，产生真 hit/miss ✓（planner 主体被 stub——覆盖边界见 §I-3）。
3/4. obstacle/tolerance 变化 → 真实 key miss ✓（key 敏感性经生产缓存验证）。
5. episode 隔离 ✓。
6. 过期后 cache hit 拒绝——真实 deadline scope+真实 audit ✓。
7. 过期 authorization 阻断——**真实对象**经 `alignment_authorization_from_metadata` 构造，pre_planning 触发、builder/staging/selection/execution 全部未调 ✓；**但生产传 dict → 闸门跳过（P1）**。
8. 异常清理 ✓（stats 在异常退出仍持久化）。
9. disabled 行为保持 ✓（result 与 test 1 相同；records 全 cache_hit=False）。
10. instrumentation 区分 hit 与 computed ✓。**语义说明（P3-4）**：record 层面"无 active cache"与"active miss"均表现为 `cache_hit=False/result=computed`，区分依赖 episode 级 `deterministic_cache_enabled` 标志。

测试覆盖层级结论：orchestration-scope/lifecycle/auth-gate（对象路径）= 本文件验证；planner 内部缓存行为 = D2 replay + 本文件函数级验证；**生产 dict 路径 auth gate = 未验证（实际无效）**。

## E. WP4 — Targeted Regression

- `cap40a_new_tests.log`：10 passed EXIT=0 ✓（本人复跑一致）。
- `targeted_regression.log`：122 passed in 20.18s EXIT=0 ✓；**本人独立复现：同文件集 122 passed in 20.22s**（40A production cache + D2 evidence budget + CAP-35 + CAP-08 + CAP-30 + CAP-38 cap37 closure + CAP-18 lifecycle order）——40A 新测试含于其中，无重复计数。
- "25 passed, 4 deselected"：本人以 `-k "deadline or cache or episode"` 复现得 24 passed, 5 deselected（同一两文件、同方向）——**确切 -k 表达式未记录**（P3）；文件尾部可见 D2 deadline/cache 两项 PASSED ✓。
- CAP-39-D2 完整 replay 未重跑（按要求豁免）；D2 历史 17–18% 数据仅作历史引用，40A 未声称生产实测收益 ✓（生产实测证据=集成测试的 hit/miss 记录）。
- 本人另跑相关回归：150 项（CAP-35/37/31/22/29/30/23/24）全部通过。

## F. WP5 — Git / Agent-Kernel / Artifacts

- branch/HEAD 与报告一致（cap-learn-04-trajectory-to-skill @ 62864eb）；tracked-modified 33（32+entry_route.py 于 D2 进入）；独立 Agent-Kernel `main@dcd1341` dirty=0 ✓（本轮实测）；嵌套 `Agent-Kernel/` mtime 2026-12-03 未变 ✓。
- CAP-40A 实际改动（mtime 14:18 窗口）= align + 新测试文件，与 `source_change_inventory.md` 一致（inventory 共 2 项）✓；无额外源码修改；无清理/覆盖；无 commit/push。
- 14 项工件全部存在；抽查 `source_change_inventory.md`、`safety_regression_report.md`、`test_command_output_records.txt` 与实测一致——**除 inventory 的 "production AlignmentAuthorization object is checked" 声明与生产 dict 事实不符（Finding-1）**。

## G. Findings

| ID | Severity | 位置 | 事实 | 违反 | 影响 | 最小修复 |
|---|---|---|---|---|---|---|
| Finding-1 | **P1** | carla_cap07b03_align.py:4117-4132（`_authorization_inactive`）; carla_cap08c02_live_parking.py:3071-3079/:5065/:1576/:1671 | 生产唯一调用链传 `json.loads` 的 authorization **dict**；`_authorization_inactive` 对 dict 返回 False → `pre_planning`(:4172)/`pre_execution`(:5059) 闸门在生产路径永不触发 | CAP-40A WP2.3 验收项"expired/revoked/identity drift 阻止 planning/execution"在生产路径未实现；inventory 声明"production AlignmentAuthorization object is checked"不成立 | restage planning/execution 在本层不被 revoked/expired 授权阻止（Kernel permit 仍单独门控运动，故非 P0）；测试 7 用对象掩盖差异 | 在 `_run_entry_restaging` 将 `authorization_metadata` 经生产 `alignment_authorization_from_metadata` 转为对象后再传入（单调用点修复）；并增加"dict 输入也被拦截/转换"的生产路径测试 |
| Finding-2 | P3 | align:4080-4082 | episode_id 含 `out_dir` 绝对路径——episode 稳定唯一 ✓，但重启/移动工件目录会使同一逻辑 episode 产生不同 id（缓存本就 episode 内有效，无功能影响） | 文档性 | 无 | 可选：记录该语义 |
| Finding-3 | P3 | entry_maneuvers.py record 层 | "无 active cache"与"active miss"在 JSONL 中同为 `cache_hit=False/result=computed`；区分依赖 episode 级 enabled 标志 | 审计要求"能区分或明确说明语义"——此处为明确说明 | 可观测性 | 可选：record 增加 `cache_active` 字段 |
| Finding-4 | P3 | test_command_output_records.txt | "25 passed, 4 deselected" 的确切 pytest -k 表达式未记录（本人复现 24/5，方向一致） | 可追溯性 | 低 | 记录完整命令行 |
| Finding-5 | P3（范围外标注） | align:4721 `_search_alternative_staging` | execution-time replan 搜索未传 evidence_deadline（D2 既有边界，40A 未改动；replan 亦在 cache scope 外） | 非 40A 引入 | replan 规划不受 deadline 强制（既有行为） | 属后续 CAP 决策，不属 40A 修复范围 |

## H. Acceptance Matrix

| 原任务书要求 | 独立证据 | 状态 |
|---|---|---|
| 生产编排函数建立 episode cache scope | align:4185/:4085-4115 + 测试 1 | **VERIFIED** |
| Scope 覆盖 builder/screening/qualification/selection/robust evaluation/compensated | :4205/:4246/:4472（select_robust_staging 内含）+ 测试 1/2 | **VERIFIED** |
| Scope 退出早于执行、无泄漏 | :4514 退出 vs :5073 执行；测试 9 + contextvar reset | **VERIFIED** |
| Episode 隔离与 key 完整 | :4080 + deterministic_cache.py:78-85 + 测试 3/4/5 | **VERIFIED** |
| 生命周期清理（正常/早退/异常/disabled） | :4085-4115 + 测试 1/8/9 | **VERIFIED** |
| 只缓存纯确定性计算（route audit/preview） | entry_route.py:228-262 + entry_maneuvers.py:4197-4240 | **VERIFIED** |
| Cache HIT 不绕过 deadline | :238/:257、:4213/:4217 + 测试 6 | **VERIFIED** |
| Authorization 在 planning/execution 前验证且 expired/revoked/identity-drift 阻止 | :4117-4132/:4172/:5059 + 测试 7——**仅对象路径有效；生产 dict 路径无效** | **FAILED（P1）** |
| 动态检查/robust endpoint 不被缓存替代 | joint_staging_feasibility 未改（mtime=D2）+ coverage artifact + 测试 | **VERIFIED** |
| 阈值完整（TTL/clearance/steer/hull/scenarios） | 常量位置核对 + 文件 mtime | **VERIFIED** |
| 10 项生产集成测试 | 独立复跑 10/10 | **VERIFIED** |
| 25/122 回归 | 独立复现 24/5 与 122/20.22s | **VERIFIED**（-k 表达式未记录 P3） |
| 工件/工作区/Agent-Kernel 保护 | 实测 + sha 抽查 | **VERIFIED** |

## I. Final Decision

1. **DeepSeek 是否完成全部强制任务：否。** 缓存激活（核心）及其安全隔离、生命周期、测试、回归、工件保护已完成并验证；但 WP2.3 的 authorization 闸门在真实生产路径因 dict 传参而无效，"expired/revoked/identity drift 阻止 planning/execution"未在生产实现。
2. **不能关闭 CAP-40A。**
3. **必须解决的最小问题（仅此 CAP）**：Finding-1——在 `_run_entry_restaging` 将 authorization metadata 经生产 `alignment_authorization_from_metadata` 转为真实对象后传入 `_execute_wide_reposition_recovery`（或等价的单点修复），并补一条"dict 输入亦被拦截/转换"的生产路径测试。修复后只需重跑 10 项集成测试与 122 项目标回归即可复验。
4. **不属本次范围**：CAP-40B 真实运行方案、Reobservation/Entry/CompletionGate 链、CAP-39-D2 全量复审、replan deadline 传播（Finding-5，D2 既有边界）、架构级授权协议演进。

**证据分层声明**：本审计区分了"源码已实现（authorization gate 源码存在）/ 生产调用链已接入（cache 是、authorization 否）/ 测试已验证（对象路径是、dict 路径否）/ 真实执行验证（无——NOT_RUN，不作为失败项）"。Performance/行为结论全部标注其证据层次。
