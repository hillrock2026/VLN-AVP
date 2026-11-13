# M1-VLN-CARLA-CAP-03-REVIEW — 多起点、多目标真实闭环泛化独立评审（GLM-5.3）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CARLA-CAP-03-RESULT.md`（自报 **PASS（范围内）**）与 `docs/evidence/vln-carla-cap-03/`
- 评审方式：只读。未修改任何文件、未运行车辆、未重启服务、未提交推送。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

两项修复（普通轮路线候选注入、停车预检起点自碰）由源码、测试与真实运行证据共同证实；三个真实闭环场景（S1/S2/S3）的独立泊车判定、Kernel 授权链与终态指标全部独立复核通过；失败样本如实保留且未被计为成功；报告的范围限定准确、无过度外推。备注项为证据边界类限制（见 §4），其中 S1/S2 运行于预检修复前代码属报告已声明的固有限制。

---

## 2. 核心修复核查

### 2.1 普通轮路线候选注入 — 成立

**源码一致性（`src/vln/carla/route_arbitration.py`）：**
- `_build_candidates(...)`（L418-514）从 `arbitrate_route` 原样抽出（同样的末切向分类、U-turn 排除 A*、blocked/pruned 处理）；`arbitrate_route`（L764）与 `route_candidates`（L510）共用它，分类逻辑不可能漂移。
- `route_candidates(...)` 走与仲裁相同的 `_locate_node`（含 `expected_node_id`、2.0 m 上限、0.5 m 歧义阈值）、相同的 `excluded_nodes/blocked_edges` 解析；`direction=None` 时任何候选都不标 `matches_direction`，元数据中无 `selected` 字段——**只列出不选择**。非成功状态（`pose_uncertain`/`unreachable_target`）返回空候选的显式类型结果，不伪造事实。

**Prompt 路径（`scripts/carla_vln_navigate.py:3114-3163`）：**
- 每轮在模型调用前用当前真实位姿调用 `route_candidates`，参数与仲裁调用逐项一致（`expected_node_id`、`MAX_NODE_DISTANCE_M`、`STRAIGHT/TURN_TOLERANCE`、`INVERT`、**`excluded_nodes=other_parking_goals`**——这正是避免 `w7→w8` 经 `park_slot→park_join→bypass→…` 八节点环路被误列为可达的关键，本评审在 CAP-02B 评审中已独立复算过该环路仅在无剪枝时存在）。
- 结果经 `build_route_facts_from_candidates` + `format_route_facts` 注入 `_prompt_for(route_context=...)`；计算失败时回退原 Prompt 并把错误记录进 `observation.route_facts`——回退行为有留证。

**契约保持（`route_redecision.py:225-330`）：** `build_route_facts` 委托 `build_route_facts_from_candidates`，新增相等性测试 `test_facts_from_candidates_match_the_failed_arbitration_facts` 断言 `direct == rebuilt`。

**运行证据：**
- 7 个决策轮（S1×3、S2×2、S3×1、pre-fix×1）全部 `route_context_in_prompt=true`；S2 R2 的实际 Prompt 文本含"路线事实"与 `bay11_turn` 节点名，`route_context_sha256` 留证；首轮 prompt tokens 1980/2018/1972（无候选历史基线约 1500–1625），候选块确实进入了请求。
- 候选与仲裁逐轮一致：S2 R2 facts 与 `arbitration.candidates` 均为 `bay11_turn RIGHT 可达 / w6 BEHIND / w8 RIGHT 不可达`；S3 R1 `park_entry STRAIGHT 可达` 为唯一 forward candidate。
- 探针 `diagnostics/prompt_candidate_probe.json`（真实模型、`no_vehicle_motion=true`）：两个历史 STRAIGHT 帧加入真实候选后分别输出 `RIGHT/RIGHT`（bypass_r1）与 `AHEAD/RIGHT`（w7，视觉位置保留、路线动作纠正）——与报告 §4.1 表一致。
- 6 个成功决策轮 `redecision_attempted=0`，全部首轮仲裁选中可执行边；S2 R2 的 `RIGHT/AHEAD` 与 S3 R1 的 `STRAIGHT/RIGHT` 表明位置/动作解耦（CAP-02C 契约）在新 Prompt 下仍分别表达，未被合并。

### 2.2 停车预检起点自碰修复 — 成立

**根因证据（`S3_pre_fix_self_hit_w8_bay03/result.json`）：** `stop_reason=safety_precheck`、`stop_detail=precheck_obstacle_ray`、`moved_m=0.0`、`segment_success=false`、Kernel 事务 0 条；命中记录含 `"origin_s": 3.0`、`label="Car"`、`distance_from_origin_m: 0.0`、位置 `(-3.98,-16.999)`——出生点 `(-3.771,-14.991)` 前方约 2.01 m 处的路线点落在 5.006 m 车体内，固定 s=3.0 的走廊射线从车体内发出命中自车。方向问题在该样本中已消失（模型 `STRAIGHT`、仲裁选中 `w8→park_entry`），失败纯因预检。

**修复（`parking_control.py:96-129` + `scripts/carla_vln_navigate.py:308`）：**
- `parking_precheck_origin_start = max(3.0, start_s + half_length + front_margin)`，输入全部校验。本评审独立复算：S3 `start_s=0.987`（修复后运行 `initial_safety_details.path_point_at_s.s=0.987` 实测一致）+ 半车长 2.503 + 前余量 0.3 = **3.79 m**；`w8→park_entry` 前缀长 `hypot(0.1, 3.74) = 3.741 m`——3.79 > 3.741，起点越界 → `origins` 为空 → 修复后 S3 运行 `path_origin_s=[]`（实测确认），走廊起点射线不再生成。
- carpark 场景 `PRECHECK_PATH_ORIGIN_S=None`（L688-694 仅为 town10 场景设值），故空列表不会被默认射线回填；接近段仍由标准前向安全探测覆盖（`safety_check` 的 bumper 射线、7 m 探测、地面探测均未变）。
- `_parking_precheck_plan` 在**三处**被调用（L1435 停车段、L1850 普通段、L2257 Kernel 路径），全部传入真实 `start_s`——报告"三条执行路径"表述准确。
- 阈值未放宽：`PARKING_STOP_DISTANCE_M`（停车目标段 1.0 m）、`args.safety_probe_distance`（7 m）、`FLOOR_PROBE_Z`、障碍点集、安全停车逻辑均未出现在改动中。
- 测试：`test_parking_precheck_origin_never_starts_inside_the_ego`（start=0 保持历史 3.0；start=0.987 → 3.79 且超出车体）、`test_parking_precheck_origin_rejects_invalid_inputs`（负 start_s、非正 half_length、负 margin 拒绝）。

**安全边界说明（按评审要求）**：本修复删除的是"从车体内发出的无效自碰射线"，S1/S2 几何下公式仍返回 3.0（预检几何逐字节不变）；S3 几何下改为无走廊起点射线、依赖标准前向探测覆盖 3.74 m 接近段。该等价性由源码结构 + 单元测试 + S3 一次真实运行（0 碰撞、正常泊入）支持，**不构成对所有起点几何的走廊覆盖等价证明**——作为证据边界记录，不阻塞。

---

## 3. 真实闭环核查

| 项 | S1 w4→bay03 | S2 w6→bay11 | S3 w8→bay03 | S3-pre-fix |
|---|---|---|---|---|
| run_id | `…T044110Z` | `…T044429Z` | `…T045302Z` | `…T044816Z` |
| thinking | true（生产默认） | true | true | true |
| 轮/段 | 3/3（2.858+4.118+9.374=16.349 m） | 2/2（1.428+6.767=8.195 m） | 1/1（8.455 m） | 1/0（0 m） |
| 模型方向/位置 | RIGHT/RIGHT ×3 | RIGHT/RIGHT；R2 **RIGHT/AHEAD** | **STRAIGHT/RIGHT** | STRAIGHT/AHEAD |
| 仲裁→执行目标 | w4→w5(→w6)、w6→w7(→w8)、w8→park_entry(→park_slot) | w6→w7(→w7)、w7→bay11_turn(→bay11_slot 弧续接) | w8→park_entry(→park_slot 弧续接) | 选中 w8→park_entry 后被预检拒绝 |
| Kernel 事务 | 3 条全 completed | 2 条全 completed | 1 条 completed | **0 条** |
| 终态 | (-9.489,-21.218,-176.457°) | (-9.487,-16.038,-176.413°) | (-9.488,-21.219,-176.450°) | (-3.770,-14.991, 原地) |
| 判定 | **9/9 true**（0.079 m/-3.543°/净空 0.079） | **9/9 true**（0.103/3.587/0.053） | **9/9 true**（0.080/3.550/0.078） | ok=false（8.523 m，预期） |
| 碰撞 | 0 | 0 | 0 | 0 |
| wall | 178.865 s | 154.985 s | 97.460 s | 67.622 s |

- 每轮均为真实模型请求（HTTP 200、`image_sha256_matches_frame=true`、独立 token 计数）；`collision_events=[]`。
- **S1 与 PERF-06 基线对照成立**：`pair01_on/pair02_on` 原始证据均为 16.349 m / 0.083 m / 3.543° / verdict true，与 S1 逐项相同。
- **S2 与 CAP-02C 基线对照成立**：终态位姿、0.103 m / 3.587° / 净空 0.053 m / 9-9 与 CAP-02C 逐项一致（本次为生产 thinking-on，只比能力不比时间，报告已声明）。
- **S3 对照 CAP-01 C**：历史 `RIGHT` vs 边 `STRAIGHT` 冲突拒绝、0 m；本次模型 `STRAIGHT` 与唯一可达边一致，修复预检后 1 轮真实泊入。位置/动作字段（`STRAIGHT/RIGHT`——方向 STRAIGHT、位置 RIGHT）为 CAP-02C 解耦契约的又一次真实表达。
- **pre-fix 样本被正确记为 PARTIAL**，未产生运动、无 Kernel 授权，仅作失败与根因证据。
- Kernel `completed` 未被当作到达目标：成功判定来自 `final_state` + `final_goal_evaluation=goal_reached` + 9 项独立判定（本评审逐项读取）。

---

## 4. 阻断项与非阻塞备注

**阻断项：无。**

非阻塞备注：

1. **S1/S2 运行于预检修复前代码**（时间线 04:41/04:44 → pre-fix 04:48 → 修复 → S3 04:53）。两者 `start_s≈0`，新公式返回历史 3.0，预检几何不变，其泊车与候选注入结论有效；但它们不是最终源码的逐字节回归——报告 §8.2 已如实声明。`environment.json` 记录的是最终代码哈希（6 文件经本评审 `sha256` 复核全部匹配），对应关系以声明为准。
2. **预检修复仅在一个真实几何（S3）验证**；"删除无效自碰射线不降低走廊覆盖"的等价论证依赖标准前向探测，属结构论证 + 单测 + 单场景实测，未做多起点矩阵验证。
3. **候选只含图可达性、不含动态阻塞**：带障碍场景中模型可能选择 Prompt 中"可达"但实际被锥桶封住的边，随后由仲裁 blocked 过滤或执行前预检拒绝——该组合本轮未测试，报告 §8.5 与 §10 已声明。
4. 样本量：3 场景、6 决策轮，全部无障碍、单一地图；6/6 首轮一致不构成模型路线决策稳定性的普适证明。
5. S2 边界净空 0.053 m（阈值 0.05，裕度 3 mm）——与 CAP-02C 相同的贴近阈值通过，工程裕度有限（沿用前次评审备注口径）。
6. CARLA 同步模式（CAP-02C 遗留），墙钟与历史异步证据不可直接相减——报告已声明且耗时仅作描述。

---

## 5. 结论边界

**本次评审确认了：**
- 普通轮 Prompt 注入与仲裁同源的真实路线候选（同定位、同排除、同分类、失败回退留证），并使历史 `STRAIGHT`-无可达边问题在探针与真实运行中消失（6 轮 0 重决策）。
- 停车走廊预检起点自碰缺陷的根因（固定 s=3.0 射线从车体内发出）与最小修复（起点跟随真实投影并保持历史下限 3.0），阈值与安全链未放宽。
- 三个真实闭环（w4→bay03、w6→bay11、w8→bay03）通过独立 9/9 泊车判定、0 碰撞、完整 Kernel 授权链；其中两个与历史基线物理结果逐项一致，一个为历史失败场景的真实转化。
- 执行链完整性：严格解析/验证未动，仲裁仍是唯一选择者，候选生成不触发授权，失败样本 0 运动 0 事务。

**尚未在本任务中验证：** 障碍阻断/安全拒绝场景下的候选注入与失败恢复组合行为；候选含动态阻塞信息的表达；其他起点/车位/地图的泛化；S1/S2 场景在最终代码上的重跑。这些均不改变上述已确认结论的范围。

三个场景的成功不概括为整体 VLN-AVP 完成或普遍导航能力；报告自身的"PASS（范围内）"口径与证据相符。

## 6. 下一阶段提示

本任务结果直接指向的下一项真实功能验证：在 DEMO-08A 双锥桶阻断场景下实测"候选注入 + 预检拒绝/失败恢复"的组合（Prompt 中可达但被阻塞的边会如何影响模型选择与重决策次数），并以安全结论不变为判据——这与报告 §10 的建议一致，此处仅确认其方向，不展开方案。
