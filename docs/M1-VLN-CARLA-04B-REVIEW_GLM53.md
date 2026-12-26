# M1-VLN-CARLA-04B 独立评审报告（GLM-5.3）

- 日期：2026-10-26
- 评审对象：`M1-VLN-CARLA-04B`（真实连续导航与路线重决策验证）
- 实施报告：`docs/M1-VLN-CARLA-04B-RESULT.md`；HEAD `2d88614`（与报告一致，无 commit/push）
- 评审方式：只读静态核验（含 `src/vln/stm.py`、`tests/vln/test_stm.py` 两个已跟踪文件的 git diff）+ 已保存实验材料独立核验 + 安全离线测试复跑。未启动/停止任何服务，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED**

04B 的主要已声明交付全部由证据支持：远起点 A（`approach`，距分叉 26 m）三次**相互独立**的真实多轮连续导航（各 3 轮真实 Taichu 推理 + 3 次真实 Kernel 执行 + 3 张新帧，44.183 m，`goal_reached`）；每轮新观察→模型→仲裁→`execution_route`→Kernel→真实后置状态的闭环逐项一致；STM 真实写入、读取并**逐字参与下一轮 prompt**（含上一轮真实位移与后置状态，哈希三方吻合）；路线重决策机制启用并真实触发（同帧单次真实请求），其输出经冻结验证器安全拒绝、零运动零 Kernel。**"重决策改选路线"（C3）未完成**——所有 6 次真实尝试 `selected=0`，报告如实、反复披露且未冒充成功，按本任务裁决标准这不阻塞验收，C3 判 PARTIAL。

## 2. 评审范围与方法

实际检查：报告全文；`src/vln/stm.py` git diff（+230 行：`record_carla_round`、`render_compact_context`、`render_context` 截断优先级调整）；`tests/vln/test_stm.py` diff（+205 行，6 个新测试）；`scripts/carla_vln_navigate.py` STM/重决策接线（`NavigationTaskMemory` 每任务创建 `:1159`、轮前 `render_compact_context :1390`、`_prompt_for(history_context=) :309-323`、`_record_stm_round :383-429`）；`town10_fork.py`（`approach` 节点 + 采样边）；7 个最终运行目录的全部 `result.json` 与事务文件；`carla-04b-verification.json`；preflight 目录（6 帧 + `probe_visibility.json`）；19 个运行目录的重决策统计汇总；测试亲跑（专项 112、全量 967/3/2、两个失败单独复现）。

独立复算项：三段位移 hypot 复算、轮间位姿逐位比对、STM `context_before` 逐字子串存在于 prompt、`context_before_sha256`/`prompt_sha256` 哈希亲算、prompt 中上一轮 `moved_m=25.485684…` 与后置坐标存在性、19 个运行的重决策计数求和、三个 A 终局的帧号互异性（167482/174030/189930 系列，确认非重复计数）、fork 图原 5 节点 4 边与默认起点未变。

## 3. 验收矩阵

| 项 | 结论 | 关键证据 |
|---|---|---|
| A 远起点 A 真实多轮连续导航 | **PASS** | 三个独立运行（帧号序列互异）各 3 轮全部 `PASS/goal_reached`：`approach→fork`（25.486 m）→`fork→a_mid`（10.751 m）→`a_mid→a_goal`（7.946 m）=44.183 m；最终 0.565 m/-0.046°/speed 0；road/lane/s 遥测推进 road5 s=79.981→s=105.467→road736 s=9.488→s=17.435；30/30 检查通过 |
| B 新帧/真实模型/执行反馈闭环 | **PASS** | 三帧 SHA 互异且请求内图像 SHA==文件 SHA；三轮 HTTP 200 独立响应 ID（`chatcmpl-fafa1ab/7ddca25/3b74f93`）；raw==assistant_content；轮 2/3 pre==上轮 post **逐位**；`moved_m` 与 hypot 复算差 <1e-3；`exec_route==arbitration.route` 逐轮成立 |
| C1 重决策启用并按预期触发 | **PASS** | 两个负例 `meta.intersection_redecision.enabled=true`（未传 `--no-route-redecision`，`max_attempts_per_round=1`、4096 token 记录在案）；触发条件为决策成功 + `no_compatible_route`（原始 raw 成功、仲裁拒绝后才 `attempted=true`）；同帧单次真实请求（`request_count=1`、独立响应 ID、`same_frame=true`、静止校验） |
| C2 重决策经原有验证器、拒绝安全 | **PASS** | 两例重决策原始输出均 `Identified as: 无法确定` → 冻结验证器 `TargetIdentityMismatchError` 拒绝；`executed=false`、事务文件 0 字节、起点==终点坐标、`decision_rejected` 终态、最终距离 51.11/18.746 m 如实记录 |
| C3 重决策成功改选路线并改变运动 | **PARTIAL** | 最终代码 2 次尝试、全部开发运行累计 6 次尝试（本评审对 19 个目录逐一求和核实）**全部 `selected=0`**；成功导航运行 0 次触发。改选路径在代码与 03A 单测中存在，但真实改选从未发生——报告 §1.4/§10.1 如实标记"未完全验证"，未冒充成功 |
| D STM 写入/读取/参与下一轮输入 | **PASS** | `record_carla_round` 每轮写入（round_index/task_target/outcome=`software-succeeded`/execution 摘要）；轮 2/3 `context_before`（1640/2086 字节）**逐字出现于实际发送 prompt**（子串核验）且含上一轮 `moved_m=25.485684…` 与后置坐标；哈希三方吻合；轮 1 无历史块；历史块显式标注"不是当前图像证据，也不能证明已经到达"、`physical_arrival:"unknown"`；6 项 stm 检查 + 6 个新单测（递增/身份隔离/目标切换 stale/拒绝显式/截断保近/有界）通过 |
| E 错误目标与远起点 B 安全拒绝 | **PASS** | 两负例零运动（pre==post、速度 0）、0 Kernel、0 事务；报告明确区分"B 远起点导航未完成"与"安全拒绝成功"，未把拒绝包装为导航成功 |
| F `execution_route` 一致性 | **PASS** | 所有执行轮 `exec_route==arbitration.route_node_ids`、目标节点在所选路线；新增检查 `execution_route_matches_effective_arbitration` 全部为 True；`_drive_segment:325`/`_execute_segment_via_kernel:631` 双路径均经 `execution_route`（04A-02 机制原样） |
| G 专项测试/全量回归/失败归因 | **PASS** | 亲跑专项（town10_fork+redecision+arbitration+selection+stm+visual_loop_inputs）=**112 passed**（与报告一致）；全量 `tests/vln` 亲跑 **967 passed/3 skipped/2 failed**（一致）；两个失败本评审单独复现，确为 `test_existing_repository_image_summary` 与 `test_the_four_repository_images_are_all_loadable` 的 `images/` 数量断言（现仍 12 张图、两测试文件未被本任务修改——git 确认本任务 tracked 修改仅 `stm.py`/`test_stm.py`） |
| H 04A-02 能力未破坏 | **PASS** | B fork Kernel 回归（2 轮 30.632 m/0.571 m）与 **Direct 回归**（`kernel_rounds=0`、结果一致）均 PASS——数值与 04A-02 完全一致；`town10_fork` 仅新增 `approach` 节点与 `approach→fork` 边，原 5 节点/4 边与默认起点 `fork` 未变；`execution_route` 机制未动 |
| I 统计/限制/结论如实 | **PASS** | 3/3（独立帧号非重复计数）、重决策 6 试 0 中（逐目录求和吻合）、开发失败样本（run1 STM 截断、run4 身份拒绝、B-far 5 试 0 成、final/final2 仲裁前自相矛盾拒绝）全部留档且与 §5.4/§9 一致；C3 未完成、B 远起点未完成、样本量小、2.5 m 射线边界、Direct 仅 B 回归、中文目标限制均如实披露 |

## 4. 关键证据核验结果（仅列影响验收项）

1. **三个 A 终局非重复计数**：帧号序列 167482/174030/189930 起始互异，各自独立产生相同确定性结果（44.183 m/0.565 m），3/3 统计成立。
2. **STM 参与下一轮模型输入为直接证据级**：轮 2/3 的 `observation.prompt`（实际发送全文，`prompt_sha256` 与请求内 `payload_prompt_sha256` 一致）中逐字包含 `stm.context_before`，且其中上一轮 `moved_m`、后置位姿均为上一轮真实记录值（非当前轮复制）；`context_before_sha256` 亲算吻合。
3. **重决策计数**：19 个目录逐一读取 `redecision_attempted` 求和 = 6、`selected` 全 0；触发分布（B-far 3、negative 3；成功运行 0）与报告 §9.2/§9.3 完全一致。
4. **`stm.py`/`test_stm.py` 为本任务仅有的 tracked 修改**：git diff 分别 +230/+205 行，与报告 §3/§11 一致；其余 4 个 tracked 修改为任务前既有。
5. **verification.json**（`ok:true, problems:[]`）覆盖报告所列全部 7 个最终运行，逐轮字段含 `image_file_matches/prompt_sha256_matches/stm_context_sha256_matches/stm_context_in_prompt/request_image_sha256_matches_frame/raw_model_output/route_node_ids` 等，与报告 §8.3 声明一致。

## 5. 阻塞问题

无。

## 6. 非阻塞观察

1. **证据边界**：`carla-04b-verification.json` 是对**已保存证据的自洽性复核**（哈希与关系），不能单独证明底层运行真实性；真实性由本评审独立核验的响应 ID、请求-图像哈希绑定、桥事务、运动学连续性与轮间位姿衔接支撑。报告未把它表述为真实性证明，边界正确。
2. **重决策 token 预算**：重决策模型使用 `max(4096, …)`（预检发现 1800 在长 route-facts prompt 下返回空输出），已在 `meta.intersection_redecision.max_new_tokens` 记录；普通轮仍 1800。合理的工程披露。
3. **goalB-far 重决策 Evidence 引用路线事实**（"路线事实允许直行"）——正是 03A 识别的"路线事实渗入证据"行为形态；本例被身份验证先行拒绝，未影响结论，但佐证了"带重决策运行单独报告"的既有纪律。
4. `result.json` 体积大（保存全 prompt/路线点/STM 快照/事务）为已声明的可审计性代价。

## 7. 报告声明与实际证据的差异

未发现实质差异。所有可静态复核的声明（运行数量、轮数、位移、距离、检查计数、测试数、重决策统计、失败样本、文件修改范围）均与原始材料一致。未能独立复核项：CARLA/Taichu/Kernel 服务运行时状态（时点性，以已保存记录为准）；preflight 的 6 个采样点的模型原始输出细节（目录与 JSON 存在，未逐条复算，不影响验收项）。

## 8. 独立复核限制

静态核验 + 已保存实验记录核验 + 离线测试复跑；未重新连接 CARLA/Taichu/Kernel（按纪律）。运行真实性判断建立在：逐轮请求-图像哈希绑定、独立响应 ID、`raw==assistant_content`、运动学连续、轮间位姿逐位衔接、桥事务内容、确定性重复运行一致性——这些均经本评审独立计算。

## 9. 最终结论与适用边界

**接受 `M1-VLN-CARLA-04B`（ACCEPTED）。** 远起点 A 连续导航、逐轮真实闭环、STM 跨轮参与、执行路线一致性、安全负例与回归全部成立且经独立核验；重决策"改选路线"（C3）如报告所载为 **PARTIAL/未观察到**——机制启用、触发与安全拒绝已验证，但没有任何一次成功改选，该子项不因本裁决而视为通过。结论边界：样本量小（A=3、B fork=1、负例各 1），仅覆盖 Town10HD_Opt J719 当前光照/天气与单执行器仿真集成，不构成统计鲁棒性或生产安全结论；B 远起点导航未完成（已如实披露）。
