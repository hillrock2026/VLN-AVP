# M1-VLN-AVP-CAP-09A-03-REVIEW
# Real CARLA Memory-Assisted Parking A/B Experiment — 独立只读评审

- 评审日期：2026-10-31
- 评审对象：`docs/M1-VLN-AVP-CAP-09A-03-RESULT.md` 及 `docs/evidence/vln-avp-cap-09a-03/`
- 评审方式：源码审阅 + 原始证据逐项核验 + 关键数值独立复算 + 相关测试复跑（未启动 CARLA / Taichu，未执行任何车辆运动）

---

## 1. 最终裁决

### **ACCEPTED_WITH_NOTES**

理由：

- **工程接入成立**：真实入口 `scripts/carla_cap08c02_live_parking.py` 在 `session.create` 之后、第一次 `planner.plan` 之前自动完成 Memory 检索与 Context 注入；执行顺序由代码、Context revision 演进和运行时首轮 Prompt 检查三方证据共同证实。
- **Memory 真实生效**：B 组第一次真实 ZDTaichu5.0-9B Planning Input 包含 CAP-08C-02 verified 经验（Prompt SHA-256 独立复算一致），Baseline 不含。
- **A/B 实验真实且可比**：两组各用一个独立 Agent-Kernel Session，初始位姿/地图/目标/车辆/模型服务/参数/Kernel 二进制完全一致，B 前 `load_world` 重置且无 A 组遗留 Actor；全部实际车辆运动经 Kernel 授权（26/26 trace `authorized=true`）。
- **结论严谨**：FinalParkingVerifier（30/30 具名检查）与 ParkingCompletionGate 证据成立；所有 A/B 数字可从原始证据独立复算；报告明确承认**未观察到可测量的任务收益**，未夸大。
- 备注项均为证据表达/归档细节（见 §4），不影响本任务核心验收，也不阻断 CAP-09A-03 关闭。

---

## 2. 核心主张独立核验

| Claim | Result | Evidence | Notes |
|---|---|---|---|
| 真实 Session 自动检索 Memory | **PASS** | 脚本 diff：`session.create` → 构造 `ParkingSceneQuery` → `retrieve_and_inject_experience(create_session=False)`；B 运行日志 `memory` 记录；`memory/retrieval.json`（index_pid 2540065 ≠ retrieval_pid 2540066） | 复用当前任务 Session，无第二 Session；检索走 CAP-09A-02 的 MemoryService/Provider 路径，脚本无任何 sqlite 直读 |
| Context 注入发生在首轮 Planning 前 | **PASS** | B 注入 revision 0→1；B 首次 `context_selection.context_revision=1` 且含 `historical_experience`；A 首次为 revision 0 无历史 | 运行时 `first_prompt_check` + `INVALID_EXPERIMENT_SETUP` 守卫在任何车辆运动前拒绝无 Memory 的 B 组运行 |
| B 组首轮真实 Prompt 含历史经验 | **PASS** | `sha256sum` 独立复算 = `aa08eb77…0a2f0`；2478 字符；experience_id 出现 2 次；verifier hash、gate id、7 条 reference-only 规则均在 | 当前指令与当前图像保留（bridge 调用记录 `image_path` 为本轮图像） |
| Baseline 无历史经验 | **PASS** | `sha256sum` 独立复算 = `9e655236…3a06`；1055 字符；无历史块/经验 ID/verifier/gate；5 次 planner 调用 Prompt 含历史 0/5 | 无间接注入通道（A 组 Memory 路径整体未执行，`retrieval.json` 为 disabled 记录） |
| Memory DB 数据真实 | **PASS** | `PRAGMA integrity_check=ok`；存储 content 与从真实 `cap-08c-02/result.json` 经 `build_parking_experience` 重建的结果**逐字节一致**（含 result_path）；object_id 与确定性身份一致；verified+valid；verifier hash/gate id 与 CAP-08C-02 记录一致；评审在副本上经真实 MemoryService RestoreEntry+Retrieve 复现读取（新进程 PID 2602746） | DB 由真实写入路径构造，非手工伪造 |
| A/B 初始条件可比 | **PASS** | `initial_state.json` 逐字段比对：map/目标 bay03+park_slot/位姿 x=-5.0997, y=-9.9013, yaw=-75.0001°/speed 0/车型/传感器/`model_endpoint=127.0.0.1:8100`/`max_new_tokens=4096, temperature=0.0, enable_thinking=true`/Kernel host SHA `6239ca8d…7863` 全部相同 | 已声明差异：frame counter、actor ID（ego 853/882、parked 854/883）、本地 bridge 临时端口（34067/34099，非模型服务）；`world_reset.json` 证实 B 前 `load_world` 重置、前后 `vln_actors=[]`（无 A 组遗留） |
| 真实 Taichu 调用 | **PASS** | 每次调用有真实 `chatcmpl-*` response id（A 7 个 / B 6 个，互不重复）；`model_service.json` 健康证据：ZDTaichu5.0-9B、cuda:0、真实权重路径 | 模型参数两组一致且未被修改 |
| Kernel Authorization 完整 | **PASS** | `execution_trace.jsonl` 两组各 26 条全部 `authorized=true`、`status=completed`；`entry_authorization.json` 含真实 authorization_id 与许可结构；本任务 diff 未触及控制器/执行桥/授权代码（`src/vln`、bridge 文件 mtime 均为 CAP-09A-02 时段，仅 live 脚本 20:02 修改） | 无 single-use permit 旁路迹象 |
| CARLA 执行真实 | **PASS** | 坐标链式去重后每组恰好 **10 段连续运动、总 26.150 m**（(-5.1,-9.9)→(-9.48,-21.20)），两组逐段一致；sim 运动时间 29.6 s；各阶段帧号/Actor 独立 | trace 聚合文件存在跨阶段重复记录，见 P3-1 |
| FinalParkingVerifier 成立 | **PASS** | 两组 `checks` 均为 30 项**具名**检查（task_identity/bay_identity/slot_identity/vehicle_identity/artifact hash 等）全部 True；`final_transform.source="live CARLA transform"`、每组独立 frame 与 vehicle_actor_id；中心距 0.0594/0.0594 m、heading 2.1363°/2.1568°、lateral 0.0565、longitudinal -0.0183、boundary 0.160、obstacle 0.964/0.963、speed 0 | 非只读汇总字段，评审逐项核对 |
| CompletionGate 成立 | **PASS** | 两组 `PARKING_COMPLETED`，decision id 不同（`eda4029b…`/`eda53e8c…`）；`session.close` 均 DESTROYED；`post_experiment_world.json` `vln_actors=[]` | Gate 基于真实 Verifier 结果 |
| A/B 指标可复算 | **PASS** | 模型调用 7/6（goal 1+binding 2/1+approach 2+verification 2）、planner bridge 5/5；latency 从 `planner_bridge_stderr.log` 精确复算 248.434 s / 276.765 s；wall 348.285/350.871 s；距离 26.150/26.150 m；全部与报告一致 | 统计口径真实时间一致，运动时间明确标注为 trace sim 时间 |
| 未夸大 Memory 收益 | **PASS** | 报告结论"工程接入和真实实验成功，但单组 A/B 未观察到可测量的任务收益"与证据相符：距离/误差/碰撞/Recovery 一致，latency +28.331 s、wall +2.586 s、heading +0.0205°；binding -1 次调用明确不归因于 Memory；单次实验限制已声明 | 工程成功与任务收益区分正确 |

### 接入实现补充核验（§4 评审项）

- **CLI 防错**：`baseline + --memory-enabled` 报错退出；`memory_assisted` 必须带 `--memory-enabled`；`--memory-enabled` 必须带 `--memory-db`（脚本 `main()` 起始处，diff 可见）。不存在参数组合导致 A 组误注入或 B 组未启用。
- **Session 位置**：`session.create` 显式创建唯一任务 Session（`cap09a03-baseline-s1` / `cap09a03-memory-s1`），注入以 `create_session=False` 复用该 Session；无第二 Session/Mission/旁路 Context。
- **失败降级**：B 组若检索非 `matched`、注入失败或首轮 Prompt 不含经验 ID，在任何运动前置 `INVALID_EXPERIMENT_SETUP` 并抛错（diff + `test_memory_unavailable_does_not_change_the_session`）。
- **场景查询真实性**：`map_name` 来自 `session.world.get_map().name`（真实 CARLA 地图）；`target_type="parking_bay"` 为任务定义；parked actor 883/`vln_cap07a_parked_bay11` 为本次真实 Actor（`initial_state.json` 一致）；`recovery_used=false` 为初始状态；未获取字段（static 点云、collision 计数、bay/slot/approach、parking_type）全部保持 `None`/不填——未知未被误转为 False，未使用历史环境字段或位姿。匹配 strong/80.0（40+30+5+5）与规则一致：`parked_obstacle_present` 由双方真实 actor 存在性推导（双方均 True，按"存在性"而非"同一 Actor"比较，符合 CAP-09A-02 匹配设计）。
- **经验块全程保留**：B 组 `session.get`/`session.close` 时的 Context（`result.json` 内嵌）仍含 `domain.parking.historical_experience`，且 B 组后续 4 次 planner Prompt 全部含历史块（5/5）——stage_transition 与 planner.plan 保留逻辑在真实运行中成立。

### Binding 差异解释核验（§9 评审项）

原始证据证实报告解释：两组 `binding_selected_prompt.txt` **逐字节相同**（446 字符纯图像占用判断 prompt，无历史块、无 Context 依赖、binding 调用无 planner revision）；Baseline 第 1 视图模型将 bay11 判为 `vacant` → `ambiguous`（候选 B、A），第 2 视图纠正；B 第 1 视图直接判 `occupied` → 绑定 bay03。binding prompt 不读取注入经验，两组图像帧不同，该差异**不能归因于 Memory**——报告表述正确。B 组少一次模型调用（7→6）即来源于此，两组 planner bridge 调用均为 5。

---

## 3. 关键数据独立复算

| 数据 | Baseline | Memory-assisted | 复算方式 |
|---|---:|---:|---|
| experience_id / match | — | `pexp-dff27c6dec48017415005e0b` / strong / 80.0 | retrieval.json + 权重复算（40+30+5+5） |
| 注入 revision | — | 0 → 1 | context_injection.json |
| 首轮 plan 所用 context_revision | 0 | 1 | goal_understanding result `context_selection.context_revision` |
| 最终 Session revision / close | 23 / DESTROYED | 24 / DESTROYED | result.json + session.json |
| 首轮 Prompt SHA-256 | `9e65523685367edb…34563a06` | `aa08eb779c806172…f720a2f0` | `sha256sum` 独立计算，与报告及 model_calls 记录三方一致 |
| 首轮 Prompt 字符数 | 1055 | 2478 | Python `len()` 复算（UTF-8 文件 2151/4230 字节） |
| 模型调用 / planner bridge | 7 / 5 | 6 / 5 | model_calls.jsonl + prompts.jsonl 逐条计数 |
| planner latency 合计 | 248.434 s | 276.765 s | bridge 日志 `latency_ms` 逐条求和（5+5 条） |
| wall time | 348.285 s | 350.871 s | started/finished_utc 差 |
| 运动段 / 总距离 | 10 / 26.150 m | 10 / 26.150 m | trace 坐标链式去重（26 条记录去重后恰 10 段连续链） |
| 中心距离 / heading | 0.0594 m / 2.1363° | 0.0594 m / 2.1568° | verifier.json measurement |
| Final verifier | 30/30 PASS | 30/30 PASS | checks 逐项计数（30 项具名全 True） |
| CompletionGate | PARKING_COMPLETED | PARKING_COMPLETED | completion_gate.json |
| A/B 差异 | binding -1 次、latency +28.331 s、wall +2.586 s、heading +0.0205°、其余为 0 | | 与 ab_metrics `differences` 一致 |

Git/工作区核验：branch `cap-07b-06-final-parking` / HEAD `9cd14ce…` 与报告一致；本任务对已跟踪文件仅修改 `scripts/carla_cap08c02_live_parking.py`（+159 行），CAP-09A-01/02 修改全部保留；sibling clone 干净（0 项）；未 commit/push；未修改模型配置。Kernel host 二进制 SHA 与 `m1-cap09a02-kernel-host-build/kernel_host` 实测一致（两组同一二进制）。

测试复跑：集成 4 文件 **68 passed**（含 `test_cap09a02_memory_experience.py` 10 项，新增 `test_stage_transition_preserves_historical_experience`——注入后 stage_transition 更新且经验块保留、revision 递增，与 `test_memory_unavailable_does_not_change_the_session`——Memory host 不可用时 Session/Context 完全不变——均为实质断言，非 mock 空转）；单元 **40 passed**；全量 `tests/vln` **2 failed / 1558 passed / 6 skipped**，两项失败仍为历史 images 数量断言（实际 12 vs 期望 4，目录未被 Git 跟踪，CAP-09A-01 起已记录，与本任务无交集）。

---

## 4. 问题清单

### P0（安全或真实性阻断）

None。

### P1（核心功能或实验结论阻断）

None。

### P2（重要但不阻断）

None。

### P3（非阻塞改进建议）

1. **`execution_trace.jsonl` 跨阶段重复记录**：26 条记录中，同一物理运动在后续阶段的 stage 交易日志里重复出现（approach/alignment/entry/refinement 段坐标重叠）。直接对文件求和会得到 69.75 m（重复计数）；报告头条数字 10 段 / 26.150 m 经坐标级去重验证**正确**。另 `ab_metrics.json` 中次要字段 `motion_segments_from_trace=8` 与 10 不一致（另一种去重口径）。建议在证据文件或报告中注明去重口径，并修正该次级字段，避免后续误读。
2. **Baseline `first_prompt_check.json` 的来源**：脚本仅在 memory-enabled 路径写该文件（`carla_cap08c02_live_parking.py:1053`），baseline 版本（含 `memory_enabled`/`first_prompt_chars` 额外字段）应为实验后分析工具产物。其内容经独立核验正确（无历史块、1055 字符），但建议标注生成来源以区分运行时检查与事后分析。
3. **`recovery_attempts=1` 的表述**：两组对称存在 `recovery_attempts=1` 且 `recovery_used=false`（恢复检查窗口计数，未实际执行恢复；approach 阶段 `recovery_attempts=0`）。报告表格 "Recovery 0/0" 指"未使用恢复"，语义成立且两组对称，建议脚注澄清 attempts 与 used 的区别。
4. **首轮输出语言变化（中文→英文）**：报告已正确说明为风格变化、决策语义不变（两组均 START_TASK）。此点仅为存档强调：语言差异本身不是能力证据。

---

## 5. 实验结论

1. **Memory 是否真实进入第一次 Taichu 决策？**
   **是。** 证据链完整且三方互证：注入 revision 0→1 → B 首次 planner 调用读取 revision 1 的 Context（`context_selection.context_revision=1` 含 `historical_experience`）→ 最终 Prompt（SHA-256 独立复算一致）包含经验 ID、来源 Session、策略/执行摘要、verifier hash、gate decision id 与全部 reference-only 约束；且 B 组 5 次 planner 调用的 Prompt 全部含历史块，经验块一直保留到 `session.close`。

2. **是否观察到 Memory 带来的可测量任务收益？**
   **否。** 两组运动链逐段一致（10 段 / 26.150 m / sim 29.6 s）、最终误差一致（中心距、横向、纵向、边界净空完全相同；heading 差 0.0205° 在容差内）、安全指标一致（0 碰撞、0 Arbiter reject、0 invalid action、30/30 verifier、PARKING_COMPLETED）。B 组 planner latency +28.331 s（Prompt 更长的代价）、wall time +2.586 s。少一次模型调用来自 binding 首视图感知差异，binding prompt 不含历史经验，不能归因于 Memory。

3. **当前实验能支持什么结论？**
   - 工程接入闭环成立：真实 CARLA Session 自动检索 → Context 注入 → 首轮真实 Taichu Planning Input 使用经验 → 完整九阶段泊车 → Verifier/Gate 通过，全程无授权旁路、无安全退化。
   - 在本场景、本模型参数、单次运行条件下，注入历史参考经验未产生可测量的任务收益，也未产生退化。

4. **当前实验不能支持什么结论？**
   - 不能证明 Memory 普遍改善或损害自主泊车能力（单次 A/B，无统计功效）；
   - 不能对任何单次差异（含 binding -1 次调用、heading +0.0205°、输出语言变化）作 Memory 因果归因；
   - 不能证明 Taichu "理解"或"利用"了历史经验（仅证明经验进入了输入）；
   - 不能推广到其他地图、目标、障碍物条件或经验集合。

---

## 6. 后续处理

裁决为 **ACCEPTED_WITH_NOTES**，**CAP-09A-03 可以关闭**。

P3 项均为证据表达与归档细节，不阻断验收，也不阻断后续使用；如需处理，仅限最小修正：

1. 在 `comparison/ab_metrics.json` 或报告中注明运动段/距离的去重口径，并修正 `motion_segments_from_trace` 次级字段的不一致计数。
2. 标注 baseline `first_prompt_check.json` 的生成来源（实验后分析工具），与 B 组运行时检查区分。
3. （可选）在结果表中为 `recovery_attempts` 与 `recovery_used` 增加一句口径说明。

无需重新运行实验，无需修改源码，无需补充与本任务无关的文档。
