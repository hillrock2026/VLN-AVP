# M1-VLN-CAP-02A-REVIEW — 独立评审报告（GLM-5.3）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CAP-02A-RESULT.md` 及证据目录 `docs/evidence/vln-carla-cap-02a/`
- 评审方式：只读。未修改任何代码、测试、报告或既有证据；未运行新的 CARLA 运动任务；未重启服务；未提交推送。
- 仓库核实：`main` @ `2d88614bff8ccef2897b8178bf30a2835166c8b0`，与报告声明一致。

---

## 1. 最终裁决

**ACCEPTED**

根因（停车图中零度孤立节点 `w9` 被 `_locate_node` 纳入定位距离竞争，导致 `park_entry` 处误判 `pose_uncertain`）、修复（定位池只纳入至少有一条入边或出边的节点）、真实闭环（原 `segment_nodes=1` 配置三轮真实执行完成泊车、独立判定 9/9）、回归（B2 未退化）四层结论均由源码、测试断言、历史运行与本次运行原始证据独立证实，未发现安全链绕过。

---

## 2. 评审范围与实际检查材料

**实际读取并逐行核查的源码：**

- `src/vln/carla/route_arbitration.py`（全文；重点 `_has_any_edge` L289-297、`_locate_node` L300-362、候选分类 L505-566）
- `src/vln/carla/waypoints.py`（`RouteGraph` 构造：无向图、邻接表对每个节点初始化空表；基础图节点/边表；`neighbours`/`predecessors` 实现）
- `src/vln/carla/underground_carpark_parking.py`（全文；`UNDERGROUND_CARPARK_PARKING_EDGES` L358-380 的边过滤与新增边）
- `src/vln/carla/route_control.py`（`classify_relative_turn`）
- `scripts/carla_vln_navigate.py`（分段目标选择 `target_index = min(args.segment_nodes, ...)` 两处、仲裁调用参数、`expected_node_id` 传递 L3727、常量 `STRAIGHT_TOLERANCE_DEG=10.0`/`TURN_LIMIT_DEG=150.0`/`EDGE_AMBIGUITY_DEG=5.0`/`MAX_NODE_DISTANCE_M=2.0`）

**实际读取的测试：**

- `tests/vln/test_carla_route_arbitration.py`（全文，含 2 个新增测试与既有歧义/期望节点测试）
- `tests/vln/test_image_input.py`、`tests/vln/test_server_client.py`（仅两个失败测试的断言体）

**实际读取的运行证据：**

- `docs/evidence/vln-carla-cap-02a/B_fixed_w7_bay03/result.json`（三轮逐轮：观测帧哈希、模型请求/原始输出、仲裁元数据、执行、Kernel 记录；以及 final_state、parking_verdict、collision_events、kernel_bridge_transactions、settings）
- `docs/evidence/vln-carla-cap-02a/B2_regression_w7_bay03/result.json`（同上）
- 两个 run 的 `kernel_bridge_transactions.jsonl`、控制台日志、`run_summary.txt`、`code_change.txt`、`repro_commands.txt`
- 历史证据：`docs/evidence/vln-carla-cap-01/B_w7_bay03/result.json`、`B2_w7_bay03/result.json`、`docs/M1-VLN-CAP-01-RESULT.md`（更正段）

**独立执行的验证（不改任何文件）：**

- `sha256sum` 三个文件，与报告声明逐字一致。
- 在真实停车图上用仓库自身代码复算：`w9`/`goal`/`isolated` 的邻接与 `_has_any_edge` 结果；修复前（全节点池）/修复后（可路由池）对 CAP-01 B 第三轮位姿的定位结果；`park_entry→park_slot` 的首/末切向与相对角。
- 复跑测试：`test_carla_route_arbitration.py` 31 passed；四个停车相关文件 34 passed；全量 `tests/vln` 2 failed, 1097 passed, 3 skipped（两个失败与报告完全相同）。

**无法独立验证的材料（均不阻塞，见 §8）：**

- `scripts/carla_vln_navigate.py` "与 PERF-06 记录一致"的交叉引用：`docs/M1-VLN-PERF-06-RESULT.md` 中未找到该哈希记录，该交叉引用本身不可核；但本任务范围内的"未被本次修改"主张有行为证据佐证（见 §6）。
- `src/vln/carla/` 整个目录在 git 中为未跟踪文件，无法用 git diff 直接对比修复前后版本；修复前行为通过 CAP-01 原始运行记录与本评审的数值复算重建，已足以闭合。
- 车载视频帧（`*_video/`）未逐帧目视核验；`result.json` 中的帧哈希链、逐轮图像文件与控制台日志已构成充分证据。

---

## 3. 根因核查

**结论：根因成立，因果链每一环节均有证据。**

1. **`w9` 在停车图中无任何入边或出边（不只是无出边）——已证实。**
   停车图边表 `underground_carpark_parking.py:358-365` 从基础边中显式剔除 `("w8","w9")` 与 `("w9","goal")`，新增边均不含 `w9`；节点表直接继承基础图全部节点（`_NODES = dict(UNDERGROUND_CARPARK_NODES)`）。`RouteGraph.__init__` 对每个节点初始化空邻接表（`waypoints.py:115`），故 `w9` 邻接恒空。本评审在真实图上实际调用：`neighbours('w9')=()` 且 `predecessors('w9')=()`（图为无向，二者一致），`_has_any_edge=False`。附带核实：基础图本就存在的 `isolated` 节点以及仅有 `w9→goal` 一条边的 `goal` 节点，在停车图中同为零度节点。

2. **CAP-01 B 第三轮的失败记录与该根因逐字吻合——已证实。**
   `docs/evidence/vln-carla-cap-01/B_w7_bay03/result.json` 第 3 轮：模型方向 `RIGHT`，仲裁 `pose_uncertain`，原因字符串为 `the real pose is equally close to 'park_entry' and ['w9']; the graph node cannot be identified`，位姿 `(-3.966, -17.179, -91.451°)`。这正是 `_locate_node` 竞争者分支（L348-361）的输出格式。

3. **数值独立复算——已证实。**
   以记录位姿在真实停车图上复算：距 `park_entry` 0.562 m、距 `w9` 0.822 m，二者均 < 2.0 m 匹配上限，差 0.260 m ≤ 0.5 m 歧义阈值。按修复前语义（全节点池）复现出"最近者 `park_entry`、竞争者 `['w9']` → pose_uncertain"；按修复后语义（可路由池）竞争者为空 → 匹配 `park_entry`（0.562 m）。报告写"差值 0.261 m"，本评审按保留 3 位的记录位姿算得 0.260 m，属记录位姿舍入噪声，不构成实质差异。

4. **因果隔离——已证实。**
   CAP-01 B 与 CAP-02A B 的第 1/2 轮位姿（`-4.198,-11.701,-63.442°` / `-3.986,-13.399,-76.748°`）、选中边、运动量（1.7111832163739789 m / 3.7800529096826136 m）逐位一致；第 3 轮位姿逐位一致。两次运行之间唯一受控差异是 `_locate_node` 的定位池，第 3 轮结果从 `pose_uncertain` 变为匹配 `park_entry` 并选中 `park_entry→park_slot`。`segment_nodes=1` 的作用（`target_index = min(args.segment_nodes, len(route_node_ids)-1)`）使第 2 段停在 `park_entry` 并触发第三轮重定位，与两份运行记录的轮次边界一致——它是暴露条件，不是缺陷本身，报告的定性正确。

5. **CAP-01 方向分类更正——准确，且不影响根因结论。**
   仲裁实际使用 `edge_end_bearing`（`route_arbitration.py:509`）。本评审复算：`park_entry→park_slot` 末切向 180.0°，相对第三轮航向 -91.451° 为 -88.549° → `RIGHT`（负角且 |角|>15°、≤150°）；首切向 -91.25°，相对 +0.201°，若按首切向才是 `STRAIGHT`。CAP-01 报告的更正段与代码和数值一致。更正不改变根因：在仲裁流水线中 `_locate_node` 先于任何方向分类执行，CAP-01 B 的首个失败点就是定位。

---

## 4. 修复核查

**结论：修复正确、最小，且未削弱任何既有保护。**

1. **孤立节点退出常规定位竞争——已证实。** `routable` 池只含 `_has_any_edge` 为真的节点；`_has_any_edge` 要求有出边**或**入边（有向图下仅有入边的节点仍保留，供 route/unreachable 诊断使用）。距离计算、最近者选取、匹配上限、竞争者扫描的代码逻辑本身未变，仅池的成员变了。

2. **`expected_node_id` 保留语义无矛盾——已证实。** 期望节点若存在于图则无条件加回池（L316-319），保证"最近者非期望节点"与"期望节点不在图中"两类诊断不变；`test_unexpected_node_after_a_segment_is_refused` 仍通过（本评审独立复跑）。若期望节点本身孤立且位姿确实在其上，会匹配成功后由 A* 给出 `unreachable_target`，诊断路径合理，无逻辑矛盾。

3. **"无可路由节点时回退全部节点"无实际危害——已证实（无可复现阻塞缺陷）。** 该回退仅在整张图所有节点都无边时触发；这样的图本就无法路由（A* 必然拒绝），回退只是保留纯定位诊断的旧语义。真实停车图有 22 个节点、19 个可路由节点，永远不触发。

4. **真实可路由节点间的歧义保护完整保留——已证实。** 竞争者判定仍为"同池内、距离差 ≤ ambiguity_margin_m 且都在匹配上限内"，池中所有节点都有真实边。既有测试 `test_pose_equally_close_to_two_nodes_is_refused`（两个均有边的节点等距 → 拒绝）通过；本评审复跑确认。边的歧义保护（`edge_ambiguity_tolerance_deg`）与方向分类阈值未改动。

5. **新测试验证的是行为而非辅助函数——已证实。**
   - `test_isolated_node_does_not_create_pose_ambiguity`：在 `arbitrate_route` 端到端层面断言孤立节点不再制造 `pose_uncertain`（修复前该图会因孤立节点竞争而拒绝）。
   - `test_real_park_entry_pose_ignores_isolated_w9_and_selects_the_parking_arc`：用**真实停车图 + CAP-01 B 第三轮真实位姿 + 期望节点 park_entry + 运行器同款参数（10° 死区、2.0 m 上限）**断言匹配 `park_entry`、选中 `park_entry→park_slot`、`park_slot=RIGHT`、`w8=BEHIND`——与真实运行的候选分类（-88.55°/179.92°）一致。

6. **改动最小性——已证实。** 变更仅 `_has_any_edge` 新增与 `_locate_node` 的池构造；`code_change.txt` 所载片段与当前源码一致。候选枚举、方向分类、边歧义、可达性、拒绝状态机均未触碰。未采用"从图中删除 `w9`"的替代方案，避免改动共享基础图，判断合理。

---

## 5. 真实 CARLA 证据核查

### B（`carla-cap02a-B-fixed-w7-bay03-carpark_parking-20261029T003909Z`，`segment_nodes_per_round=1` 于 meta 核实）

**真实模型——证实。** 三轮均为真实 `ZDTaichu5.0-9B` 请求：`http_status=200`，`model_health` 显示本地 `cuda:0` 上的真实模型路径；每轮有独立 `server_response_id`、约 2.3-2.4 MB 的多模态请求体（`content_part_types=['image_url','text']`）、`image_sha256_matches_frame=True`、10.6-11.4 s 真实时延与起止时间戳；三轮 prompt/completion token `1503/200`、`2044/203`、`2171/212` 与报告一致；三轮原始输出文本互不相同且均按五步模板给出结论块。无 mock/缓存特征。

**定位→仲裁→执行链——闭合。**
- R1：匹配 `w7`（0.002 m），模型 RIGHT，选中 `w7→w8`（RIGHT -19.127°），执行 1.711 m，Kernel `parking.move` 授权+completed。
- R2：匹配 `w8`（0.607 m），`expected_node_id='w8'`（来自 R1 执行目标，linkage 记录核实），选中 `w8→park_entry`（RIGHT -14.784°），执行 3.780 m，Kernel completed。
- R3：位姿 `(-3.966,-17.179,-91.451°)`（与 CAP-01 B R3 逐位一致），`expected_node_id='park_entry'`，匹配 `park_entry`（0.562 m），模型 RIGHT，候选 `park_slot=RIGHT(-88.55°)`、`w8=BEHIND(179.92°)`，选中 `park_entry→park_slot`，执行 6.840 m 至 `park_slot`，Kernel completed。

**B 确实从 `park_entry` 真实行驶到 `park_slot`——证实。** 第三段是真实运动段（`moved_m=6.840`、Kernel 事务、控制台 `carla-bridge` 行三重一致），不是仅输出 `goal_reached`；`stop.reason='goal_reached'` 在执行完成之后。

**独立泊车判定——证实，9/9。** 判定基于最终真实状态 `final_state (-9.486,-21.219,-176.448°, speed 0)`，9 项检查（target_identity、position_inside_tolerance、heading_aligned、footprint_inside_bay、stopped、stop_stable、no_collision、no_unresolved_safety_stop、kernel_execution_completed）全部为真；测量值：bay 中心距离 0.080 m（容差 0.25）、航向误差 3.552°（容差 5°）、线边界净空 0.078 m（容差 0.05）、四角足迹点在 bay 多边形内、稳定漂移 0。

**0 碰撞——有运行证据。** `collision_events=[]`、判定 `collision_count=0` 与 `no_collision=true` 三处一致。

**终态与报告数字一致**：距目标 0.082 m、3 轮 3 段、总运动 12.332 m、墙钟 66.337 s、模型 33.297 s、执行 24.421 s。时间线无冲突（run 内三轮推理时间 00:39:13/26/40 递增）。

### B2（`carla-cap02a-B2-regression-w7-bay03-carpark_parking-20261029T004031Z`，`segment_nodes_per_round=3`）

1 轮：真实模型 RIGHT（`1503/216` token，独立 server_id），匹配 `w7`，选中 `w7→w8` 一次执行 10.888 m 直达 `park_slot`（`target_index=min(3, 3)=3`），Kernel completed，判定 9/9，终态 0.082 m / 3.534° / 净空 0.079 m / 0 碰撞。与 CAP-01 B2 原始 `result.json`（0.080 m / 3.534° / 0.079 m / 0 碰撞 / 10.888 m / 判定通过）一致——**回归未退化**。运行时间线在 B 之后 1 分钟，run_id 与目录、meta 无混用。

---

## 6. 安全与改动范围

- **哈希核实**：`route_arbitration.py`=`71be9ac6…0041b`、`test_carla_route_arbitration.py`=`b9ea40ad…4444`、`scripts/carla_vln_navigate.py`=`0059cefc…e34b`，与报告及 `run_summary.txt` 声明逐字一致（本评审现场 `sha256sum` 复算）。
- **停车图未被改动**：当前源码中 `w9` 仍在停车图节点表内（修复在定位器一侧，不在图一侧），与报告叙述一致；否则将构成未披露改动。
- **未发现绕过迹象**：4 次运动段全部经 Kernel `parking.move`（`authorized=true`、`status=completed`，`result.json` 内嵌记录、独立 `kernel_bridge_transactions.jsonl`、控制台日志三处交叉一致，授权链描述 `IssueRuntimeExecutionAuthority -> Port().Submit/Observe -> Runtime::Run`）；严格解析链未动（三轮模型输出均经完整五步解析产出结构化 decision）；目标身份校验在判定中独立为 `target_identity` 检查；方向分类阈值（10°/150°/5°/2.0 m/0.5 m）在源码中未变；未修改 `segment_nodes` 默认值，B 运行仍用 `1`。
- **行为佐证 runner 未变**：CAP-02A B 与 CAP-01 B 的 R1/R2 位姿与运动量逐位一致，说明执行路径行为与修复前完全相同，支持"脚本未被本任务修改"的主张。
- **无未披露的相关源码改动迹象**：修复的因果解释（定位池）与全部观测到的行为差异吻合，无需要额外改动才能解释的现象。

---

## 7. 测试结果

本评审独立复跑，结果与报告**逐字一致**：

- `tests/vln/test_carla_route_arbitration.py`：**31 passed**。
- 四个停车相关文件：**34 passed**。
- 全量 `tests/vln`：**2 failed, 1097 passed, 3 skipped**。

两个失败（`test_existing_repository_image_summary`、`test_the_four_repository_images_are_all_loadable`）的断言体均为 `assert len(images) == 4`，作用于仓库 `images/` 目录；该目录现含 12 张 PNG（其中 8 张文件名标注 2026-10-17，早于本任务）。这是仓库图片增加后未更新的既有数量断言，与 `route_arbitration.py`、停车图、导航链路无任何代码或数据交集。**无关性判断有充分依据，属非阻塞既有问题。**

---

## 8. 阻塞问题与非阻塞备注

**阻塞问题：无。**

非阻塞备注（均不推翻核心结论）：

1. **PERF-06 哈希交叉引用不可核验**：`docs/M1-VLN-PERF-06-RESULT.md` 中未找到 `scripts/carla_vln_navigate.py` 的哈希记录，"与 PERF-06 记录一致"无法直接对账。影响：极小——本任务关键的"脚本未被修改"主张另有行为证据（R1/R2 与 CAP-01 逐位一致）与本次记录的哈希支撑。
2. **修复同时将 `goal` 与 `isolated` 排除出定位池**：二者在停车图中同为零度节点（`goal` 因唯一边 `w9→goal` 被移除而孤立；`isolated` 为基础图固有孤立节点）。报告措辞（"至少有一条出边或入边"）在规则上已涵盖，但未点名。行为一致且无不良影响（停车场景目标为 `park_slot`，从不定位到这两个节点），仅作记录。
3. **距离差 0.260 m vs 报告 0.261 m**：记录位姿保留 3 位小数导致的舍入差异，非实质矛盾。
4. **修复后 B 仅单次运行**：未重复运行以排除模型随机性（`temperature=0` 降低但不消除该风险）；报告已如实声明为限制。
5. **覆盖范围仅 `w7→bay03`**：其他起点/目标、其他孤立节点或歧义组合、bay11 等路径未在真实运行中验证；报告已声明。
6. **CAP-01 A/C 不属本任务**：A（模型输出自相矛盾）与 C（起点航向—路线方向冲突）仍为未修复的独立问题，本评审未据此影响裁决。

---

## 9. 验收结论

**任务完成，裁决 `ACCEPTED`。**

- **根因确认**：孤立 `w9`（零入边零出边）导致 `park_entry` 定位歧义——由图构造代码、`_has_any_edge` 实测结果、CAP-01 B 第三轮原始拒绝字符串与本评审数值复算共同证实。
- **代码修复正确性**：以最小改动（定位池过滤 + 期望节点保留 + 全空回退）排除孤立节点，同时完整保留可路由节点间的 0.5 m 歧义保护、期望节点诊断与所有安全阈值——由源码审查、既有与新增测试及独立复跑证实。
- **真实闭环成功**：原 `segment_nodes=1` 配置下，B 三轮真实模型请求、真实定位、真实仲裁、三次 Kernel 授权执行、独立 9/9 泊车判定形成闭合证据链，终态 0.082 m / 3.552° / 0 碰撞。
- **回归稳定性**：B2 终态指标与 CAP-01 B2 一致，未退化。
- **安全完整性**：未发现任何对严格解析、路线仲裁、Kernel 授权、安全预检、安全停车或独立判定的绕过。

覆盖范围限制（单路线、单次运行、未泛化）已被准确记录，不构成对已充分证实的窄范围根因修复的否定。
