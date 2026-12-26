# M1-VLN-NAV-16-PLANNER-LTM-REVIEW — GLM-5.3 独立实施后评审

评审对象：`NAV-16-PLANNER-LTM-IMPL — 离线候选轨迹规划与长期记忆原型`（DeepSeek 实施，报告 `docs/M1-VLN-NAV-16-PLANNER-LTM-IMPL_REPORT.md`）。

评审方式：只读源码核验（通读 `src/vln/planning_ltm/` 全部 13 个文件与 3 个测试文件）+ 独立离线测试执行 + CLI 独立复现与逐字节对比。未修改任何生产代码、测试、配置或报告；未执行 Git 写操作；未运行 Host/Kernel、未调用真实模型。演示与测试均使用临时目录，无工作区副作用。本评审报告是本次评审唯一新建文件。

## 1. 最终裁决

**`ACCEPTED`**

依据：NAV-16 的全部核心验收项——独立确定性候选生成（真实 Yen k-最短无环路径实现）、十二项硬约束全部落实且由结构保证 LTM 无法复活被拒候选、公式一致的代价模型与稳定平局规则、完整的 LTM 数据模型/原子持久化/失效规则、模拟执行与物理到达的强制隔离、三个合成场景的 A/B 对照数值与报告逐项吻合——均有直接源码证据与独立复现的测试证据（26/26 通过；演示两次运行逐字节一致，默认缩进输出 37075 字节、SHA-256 前缀 `3123bcce22277b63`，与报告声称完全相同）。未发现影响验收的实质性缺陷。两条 MINOR 与三条 NOTE 见第 8 节，均不阻断。

## 2. 评审范围与边界

仅评审 NAV-16-PLANNER-LTM-IMPL。未评审 VLN-AVP 整体架构、未规划 NAV-17+ 或后续里程碑、未要求接入 ZDTaichu/真实图像/Host/Kernel/STM/现有导航链、未要求车辆运动学/碰撞/动态避障/多进程锁/schema 迁移（报告已列为局限）、未处理既有图片数量测试失败。

## 3. 评审对象与工作区基线

- HEAD：`c25f28e077a4e7d522d64e9ca0fd6c44bda21063`（分支 `main`，与 STM-00/01、NAV-14 各基线一致，无新提交）。
- 已跟踪修改仍为既有 6 文件；本任务窗口（23:34–23:37）实际写入：`src/vln/planning_ltm/` 13 个文件、3 个测试文件、报告、`pyproject.toml`（mtime 23:36）。
- 生产链文件未被触碰：`nav_execution.py`（13:16）、`pipeline.py`（16:41）、`stm.py`（20:13）、`visual_loop.py`（20:46）、`Agent-Kernel/`、`runtime_host/` 均早于任务窗口。
- `git diff pyproject.toml` 为单一 hunk：packages 列表加入 `vln.planning_ltm`（本任务必要变更，已确认）；同 hunk 亦含 `vln.nav`——该文件本就在任务前的 6 个已修改文件之列，"vln.nav 系此前加入"的归因无法从 git diff 单独分解（无任务前快照），但与本评审系列早前记录的基线一致，不构成缺陷（详见 MINOR-2）。

## 4. 证据方法

- **源码证据**：通读全部新增源码（models 885 行、generation 152 行、constraints 163 行、costs 92 行、ltm 558 行、selector 371 行、execution 126 行、scenarios 259 行、demo 181 行、storage 63 行、topology_store 71 行、errors 61 行、入口 2 个），关键行为逐行核对。
- **测试证据**：独立执行 3 个测试文件（26 passed，退出码 0）；独立执行全量回归（2 failed, 841 passed, 123 skipped，退出码 1）。
- **CLI 复现**：独立运行演示 3 次（两次 `--indent 0` 逐字节相同 23597 字节；一次默认缩进 37075 字节、SHA 前缀 `3123bcce22277b63`，与报告一致）。
- **报告自述**：仅用于对账，所有采纳的结论均有上述独立证据支持。

## 5. 验收矩阵（A–J）

| 项 | 结论 | 关键证据 |
|---|---|---|
| A 模块隔离与任务边界 | **通过** | `grep` 证实包内零生产链导入（无 vln.ipc/client/intent/vlm/nav/stm/visual_loop 引用）；仅合成拓扑+合成记忆+`SimulatedExecutor`；生产文件 mtime 均在任务窗口前；pyproject 仅 packages 一行变更（见 MINOR-2） |
| B 拓扑与候选生成 | **通过** | 拓扑拒绝重复 ID/平行边/自环/零长边（models.py:210-265）；generation.py:55-101 为真实 Yen 实现（Dijkstra `(distance, path)` 确定性堆序 + spur/root + `removed_nodes=root[:-1]` 保证无环 + 去重），搜索权重为几何边长；候选不足如实 `sufficient=False`（models.py:548-560）；`candidate_id/node_ids/edge_ids/length_m/route_key` 由生成器从拓扑派生且被约束器独立复核（见第 6 节） |
| C 硬约束与失败关闭 | **通过** | constraints.py 实现 12 项检查（与 ViolationCode 12 个码一一对应），全部违规保留（列表无早退）；不可行候选 `cost=None`（CandidateEvaluation 构造不变量强制，models.py:696-704）；无可行候选返回显式无解（selector.py:296-303，`_choose` 只在 feasible 中取 min）；LTM 仅作用于可行候选（selector.py:222-237 先约束后代价），结构上无法复活被拒候选 |
| D 代价与可追溯性 | **通过** | costs.py:62-65 `total = length*1.0 + turn*2.0 + risk*1.0 + ltm`；`base_total = total - ltm_component`（models.py:637-639）；risk∈[0,1] 在 TopologyEdge 构造时验证（models.py:171-173）；平局键 `(cost, route_key, candidate_id)` 确定性（selector.py:142-154）；`ltm_changed_selection` 由 base/ltm 实际选择比较得出（selector.py:285）；SelectionResult 含全部可追溯字段 |
| E LTM 数据模型与持久化 | **通过** | MemoryRecord 含报告全部字段且构造期校验（confidence∈[0,1]、时间戳时区、route_key/node_ids 一致、simulated 不得声称 physical_arrival、execution_experience 必填关联，ltm.py:123-208）；<0.35 忽略（selector.py:51,73-77）；过期/失效忽略并留原因（ltm.py:210-222）；原子写 = 同目录 mkstemp + fsync + `os.replace` + finally 清理（storage.py:22-48）；损坏 JSON→`StoreCorruptionError`、schema 不符→`StoreFormatError`，均不改文件（测试断言原文不变）；`next_sequence ≤ max(id)` 拒绝加载防 ID 复用（ltm.py:390-394）；add/update 失败回滚（ltm.py:517-522, 552-556）；重新实例化恢复记录与序列（测试跨实例断言）；无任何物理删除路径——"忽略使用"与"物理删除"天然区分 |
| F LTM 调整规则 | **通过** | prefer `-10.0*confidence`、avoid `+20.0*confidence`（selector.py:83-88）；累计截断 `[-30,+60]`（:91-96）；base 模式 `records=()` 完全忽略（:204-206）；无相关记忆退化为 base（测试 + 演示场景 1 原文 "degraded to base"）；场景/目标/路线匹配含 node_ids 子集规则（ltm.py:224-240）；当前硬约束优先由**执行顺序**结构性保证：约束检查先于任何 LTM 应用（selector.py:222-229 `continue`），不可行候选无代价可调，`_choose` 只看可行集合——非合成场景巧合 |
| G 模拟执行与物理到达 | **通过** | `ExecutionResult` 构造期强制 simulated→`physical_arrival=unknown`（models.py:857-863），`MemoryRecord` 同规则（ltm.py:184-189），双重防线且测试用 `replace(..., confirmed)` 断言两处均抛错；执行经验绑定 execution_id/candidate_id/route_key（execution.py:108-124）；失败→effect=avoid、成功→prefer；statement 明示"不是真实到达证据" |
| H 三场景 A/B 对照 | **通过** | 独立运行输出与报告 §6 逐项一致：场景 1 A2 被拒、B 48.142（44.142+4.000）、C 66.361、双模式选 02；场景 2 base=01(30.000)、LTM=02(42.000)、changed=True、mem-0001 +18.0 使 01 升至 48.000、Y/Z 平局 42.000 以 route_key 字典序选 Y；场景 3 mem-0002→`candidate-infeasible`、mem-0003→`expired`、mem-0004→`confidence-below-threshold: 0.20 < 0.35`、选 02；持久化 7 条、执行记忆 {0001,0002,0005,0006,0007}、全部 physical_arrival=unknown。长度/转向数字经手工几何复核（B 线 10+20+√200、两次 >30° 转向） |
| I 测试质量与报告真实性 | **通过** | 26 项测试实际存在（13+11+2）且独立执行全过；断言针对真实行为（确定性重复比较 `to_dict()` 全等、保留-不删除、双实例持久化、损坏/schema 文件原文不变、场景级 A/B 数值、CLI JSON 可解析与关键字段），无过度 mock（测试直接驱动真实实现，替身仅限文件系统 tmp_path）；候选不足/无可行/当前障碍/过期/低置信/损坏/不兼容/模拟到达语义均有直接测试 |
| J 全量回归失败限定判断 | **通过** | 独立复现 `2 failed, 841 passed, 123 skipped`（退出码 1）；两失败即既有 `assert len(images) == 4`（实际 12 张，独立清点于前次评审已做）；两测试与 `images/` 均在本次变更之外（planning_ltm 无任何 images/引用、生产链零改动）；且本评审系列在 planning_ltm 存在之前的 STM-01/NAV-14 评审中已独立观察到完全相同的两处失败——归因"既有"由本评审者自身的历史运行证据支持，非仅采信报告自述 |

## 6. 关键实现核查（补充细节）

- **候选一致性闭环**（验收项 B 重点）：`generate_candidates` 从拓扑查询派生 `edge_ids`（generation.py:128-135）并以 `topology.route_length` 计算 `length_m`（:142）；`check_hard_constraints` 随后独立复核每段边存在性、声明 edge_id 与拓扑 edge_id 一致（constraints.py:74-95）与声明长度 vs 拓扑长度（:128-138，容差 1e-6）——任何不一致会以 `DISCONNECTED_ROUTE`/`EDGE_SEQUENCE_MISMATCH`/`LENGTH_MISMATCH` 显式暴露，不存在"不一致而未被发现"的通路。
- **转向计数**：相邻路段 `atan2` 航向差经 `(-π, π]` 归一后严格 `> 30°` 计一次（models.py:330-345，阈值 `math.radians(30.0)`）；边界明确（恰好 30° 不计）；测试覆盖 >30° 场景与 max_turn_count 拒绝，未测恰好 30° 的等值边界（MINOR-1）。
- **平局**：场景 2 的 Y/Z 通道 base 同为 42.000，`min` 按 `(total, route_key, candidate_id)` 取 `S2>Y1>...`——报告所述字典序约定与实现一致，且集成测试固定了该选择。

## 7. 测试证据（实际执行）

| 命令 | 退出码 | 结果 |
|---|---|---|
| `PYTHONPATH=src python -m pytest -q tests/vln/test_planning_ltm_planner.py tests/vln/test_planning_ltm_ltm.py tests/integration/test_planning_ltm_offline.py` | 0 | **26 passed**（0.09s） |
| `PYTHONPATH=src python -m vln.planning_ltm --indent 0`（×2） | 0 / 0 | 输出逐字节相同（23597 字节，SHA 前缀 `9b18da3f17a88a50`） |
| `PYTHONPATH=src python -m vln.planning_ltm`（默认缩进） | 0 | 37075 字节，SHA-256 前缀 `3123bcce22277b63`——与报告 §6 声称一致 |
| `python -m pytest -q`（全量） | 1 | **2 failed, 841 passed, 123 skipped**（4.18s）——与报告 §7.2 一致 |

## 8. 缺陷清单

**BLOCKER：无。MAJOR：无。**

- **MINOR-1**（不阻断）：转向阈值"恰好 30°"的等值边界无直接测试；代码语义明确（严格 `>`），现有测试覆盖超阈值与上限拒绝场景。
- **MINOR-2**（不阻断）：`pyproject.toml` 相对 HEAD 的 diff 同时含 `vln.nav` 与 `vln.planning_ltm`，"vln.nav 为任务前既有"无法从当前 git 证据单独分解（无任务前快照）；任务相关部分（新增 `vln.planning_ltm`，无其他行变更）已确认，且该文件本就在任务前的 6 个已修改文件基线内。
- **NOTE-1**：ltm 模式下，一条同时匹配某可行候选与某不可行候选的记忆会同时出现在 `applied_memories` 与 `ignored_memories`（后者 reason=`candidate-infeasible`）——语义是"该记忆另有其匹配的候选不可行"，可追溯、无正确性影响。
- **NOTE-2**：`update()` 只能设置而非清除 `valid_until`/`invalidated_reason`（记录一经失效无法经 update 复活）；与报告承诺无冲突，属设计边界。
- **NOTE-3**：全量回归的两项图片数量失败为既有基线问题（归因已由本评审者历史运行独立验证），按指令不纳入本任务。

## 9. 报告一致性核查

| 报告声明 | 核验结果 |
|---|---|
| 文件清单（13 源文件 + 3 测试 + 报告 + pyproject） | 与实际一致 |
| Yen k-最短无环路径、按边长、确定性堆序 | 源码证实（generation.py 全文），非简化实现 |
| 12 项硬约束、全违规保留、cost=None、LTM 无法复活 | 源码证实 |
| 代价公式、权重、base_total 关系、平局规则 | 源码证实；场景数字手工几何复核一致 |
| MemoryRecord 字段、[0,1] 置信度、0.35 阈值、±调整与截断 | 源码证实（selector.py:51-96） |
| 原子写（临时文件+fsync+os.replace）、损坏/不兼容显式报错且不重置 | 源码 + 测试证实（文件原文不变断言） |
| 模拟 physical_arrival 强制 unknown、不可经参数伪造 | 源码双重防线 + 测试 `pytest.raises` 证实 |
| 三场景全部数值、选择、忽略原因、mem-0005/6/7、持久化 7 条 | CLI 独立复现逐项一致 |
| 26 passed / 全量 2+841+123 / 演示 exit 0 两次一致 / 37075 字符 SHA 前缀 | 全部独立复现，含哈希逐字节吻合 |
| "保留既有 vln.nav" | 部分证实（见 MINOR-2，归因无法独立分解但与基线一致） |
| 局限声明（运动学/并发/迁移等未实现） | 与源码一致，如实 |

## 10. 最终结论与后续动作

**未发现阻断 NAV-16 验收的实质性缺陷。** 独立、确定性、可追溯、带硬约束保护与持久化 LTM 的离线候选路线规划原型成立，实现、测试与报告三者一致。完成验收无需任何额外动作；MINOR/NOTE 事项均可在后续任务中顺手处理，不构成本任务的验收条件。

结论来源说明：A–F、G 的判定以源码证据为主、测试为辅；H 以独立 CLI 复现 + 手工几何复核为证；I/J 以独立测试执行与本评审者历史运行记录为证；仅 MINOR-2 的归因部分含有无法进一步分解的推断（已如实标注）。
