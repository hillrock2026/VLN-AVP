# M1-VLN-CARLA-04D 独立评审报告（GLM-5.3）

- 日期：2026-10-26
- 评审对象：`M1-VLN-CARLA-04D`（真实动态障碍下的安全路线恢复）
- 实施报告：`docs/M1-VLN-CARLA-04D-RESULT.md`；HEAD `2d88614`（与报告一致，无 commit/push）
- 评审方式：只读静态核验 + 已保存实验材料独立核验 + 安全离线测试复跑。未启动/停止任何服务，未修改任何文件（本评审报告除外）。

## 1. 评审时状态与核验范围

HEAD `2d88614`、`main` 与报告一致；tracked 修改为 6 个既有文件（4 个任务前遗留 + 04B 的 `stm.py`/`test_stm.py`），04D 未新增 tracked 修改。04D 文件以 mtime（10-26 16:31–17:35）划界：`town10_recovery.py`、`setup_town10_recovery_targets.py`、`test_carla_recovery_scene.py`（新增），`carla_vln_navigate.py`、`carla_parking_nav.py`（修改）；`route_recovery.py`（04C 15:31）、`town10_multipoint.py`（04C 15:18）、`stm.py`（04B 13:51）未被 04D 触碰，与报告声明一致。核验范围：run9/run8 原始证据、`scene.json`、`carla-04d-verification.json`、preflight 探针、9 个运行目录的失败样本、检查器源码、专项与全量测试。

## 2. 最终裁决

**ACCEPTED**

04D 声称的**首次真实成功路线恢复**经独立核验完整成立：真实停靠 Sprinter 位于北向路线物理路径上，首轮安全预检以 `min_hit=2.193 m < 3.0 m` 拒绝执行（0 运动、0 Kernel、前后位姿完全一致）；恢复策略按既有规则判 eligible（1/1、双可达候选）；恢复轮采集**新帧**并获独立真实 Taichu 响应（蓝色目标 AHEAD/STRAIGHT），经全部既有验证后仲裁选出**不同的合法东向路线** `j2c→c_goal2`；`execution_route` 与生效仲裁一致，既有 Kernel Host 真实执行，车辆物理连续行驶 14.288 m（137 条记录零运动学违背）进入 road 255 lane -1 s=19.517，最终 0.517 m、速度 0、`goal_reached`；STM 如实记录失败与恢复且失败历史逐字进入恢复轮 prompt。run8 的 PARTIAL 确认为检查字段接线缺陷（核心链当时已真实成功），run9 独立满足全部验收条件。发现的均为非阻塞说明项（第 8 节）。

## 3. 核心恢复闭环逐项证据矩阵

| # | 报告主张 | 判定 | 独立证据 |
|---|---|---|---|
| 1 | j2c 处红目标 LEFT | **VERIFIED** | run9 r1 raw 输出（`chatcmpl-7f65544d…`，HTTP 200，图像哈希==落盘 PNG 亲算） |
| 2 | 仲裁选 `j2c→n1` | **VERIFIED** | r1 候选 `[(c_goal2,STRAIGHT,可达,不匹配),(n1,LEFT,可达,匹配)]`——两条边均 goal-可达，方向由真实模型输出匹配 |
| 3 | 预检 blocked，min_hit 2.193<3.0 | **VERIFIED** | `execution.initial_safety={blocked:true,min_hit_m:2.193}`；`forward_stop_threshold(0)=3.0`（源码复算）；障碍车（scene.json：Sprinter @(-55.202,22.799)，bbox 半宽 0.994）恰位于 `j2c→n1` 采样路径点 (-56.3,22.8)/(-55.3,22.3) 之上 |
| 4 | 首次拒绝 0 运动 0 Kernel | **VERIFIED** | `executed=false/stop=safety_precheck/moved=0.0/kernel 未调用`；pre==post 完全一致（坐标/朝向/速度/road 296 s=5.0）；事务文件仅含 r2 一条请求 |
| 5 | 恢复 eligible 1/1 | **VERIFIED** | `recovery_policy: eligible, attempt 1/1, matched=j2c, candidates=2`（复用 04C 未改的策略，条件与源码一致） |
| 6 | 新帧 129777≠129746 | **VERIFIED** | 两 PNG SHA-256 亲算互异且与记录一致；`image_sha256_matches_frame=true` 两轮均真 |
| 7 | 恢复轮独立真实响应 | **VERIFIED** | r2 独立响应 ID（`chatcmpl-5dc676c6…`）、独立 raw（blue/AHEAD/STRAIGHT）；prompt SHA 三方一致 |
| 8 | 全部既有验证通过 | **VERIFIED** | `decision.status=success`（身份/可见性/证据/方向一致性均经冻结链）；无覆盖路径 |
| 9 | 仲裁选不同合法路线 | **VERIFIED** | r2 候选中 STRAIGHT 匹配 → `j2c→c_goal2`；与失败边 `j2c→n1` 不同（`route_changed=true`）；两条路线均可达 `c_goal2`（A* 亲验：`j2c→c_goal2` 直达 14.876 m；`j2c→n1→loop_n→j2→c_goal2` 可达） |
| 10 | `execution_route` 一致 | **VERIFIED** | `selected_edge/route_node_ids/model_selected_edge/execution.route_node_ids/target_node_id` 全部 `['j2c','c_goal2']`；检查 true |
| 11 | Kernel 真实执行 | **VERIFIED** | 事务 `carla-02-r02-req-129779`：authorized/started/finished/completed，`moved_m=14.2883` |
| 12 | CARLA 真实运动 | **VERIFIED** | hypot 复算==记录；137 条控制记录**零运动学违背**（最大余量 1 mm，无瞬移）；post=(-47.310,24.731) road 255 lane -1 s=19.517；行驶 y 范围 24.34–24.92（车道内），max cross_track 0.361 m |
| 13 | STM 失败历史注入 | **VERIFIED** | r1 outcome=`failed-before-execution`、r2=`software-succeeded`；r2 `context_before`（1679 B）**逐字**出现于实际 prompt；prompt 含 `safety_precheck`/`j2c`/`red car`/`blue car`/`failed-before-execution` |
| 14 | 34/34 检查 | **VERIFIED** | 全部通过；含 5 个新恢复检查（new_frame/route_changed/executed/reached_goal 等），读取 `result["recoveries"]` 的真实执行回填字段（`carla_vln_navigate.py:1801-1818/1860-1870`），非自声明 PASS |

最终到达：`goal_reached`，0.517 m、-3.343°、速度 0、stopped（`evaluate_goal` 字段）；清理 `leftover=0`、设置恢复。

## 4. 首次安全拒绝的独立核验结果

**VERIFIED。** 拒绝源为执行前安全预检（`initial_safety`），非模型拒绝/验证失败/无路径（r1 决策 `success`、仲裁 `selected`、A* 有路）；`min_hit=2.193` 与阈值 3.0（速度 0）比较正确；障碍车真实存在且几何上正压在北向路径上；前后位姿、道路、速度逐项相同证明零运动；事务文件无首轮请求。

## 5. 新图像与真实 Taichu 恢复响应

**VERIFIED。** 帧 129746/129777 文件哈希亲算互异；两轮请求各自绑定当轮图像哈希；响应 ID、completion 内容独立；无同帧复用或响应复制。

## 6. 路线仲裁、`execution_route` 与真实道路段一致性

**VERIFIED。** 失败路线 `j2c→n1→loop_n→j2→c_goal2`（图可达，未执行）；恢复路线 `j2c→c_goal2`（执行，采样长 14.876 m）；两者不同且同达目标。执行器使用仲裁结果（`execution_route` 函数输出），无"检查一条、执行另一条"路径（`_drive_segment`/`_execute_segment_via_kernel` 均只经 `execution_route`）。实际落点 road 255 s=19.517 与 `c_goal2`（s=20）一致。

## 7. Kernel 事务、位移与目标状态；STM；检查器可信度

- Kernel：单事务 completed，桥 authorized/started/finished；moved 与位姿差一致；车辆遥测支持位移。**VERIFIED。**
- STM：见矩阵 #13；task identity 稳定、轮次递增、终态 `goal_reached` 记录。**VERIFIED。**
- `carla-04d-verification.json`：run9 单运行深度复核（`ok=true, problems=[]`），逐轮含图像/请求绑定、哈希、路线、位移、终判；运行真实性由本评审对 result.json+文件的独立计算背书。**可信**（格式差异见说明 1）。
- 测试：亲跑专项 **125 passed**（与报告一致，含 3 个新恢复场景测试：双合法路线、蓝 STRAIGHT/红 LEFT 选择不同边、真实采样折线+有向）；全量亲跑 **980 passed/3 skipped/2 failed**（较 04C 977 净增 3，一致）；两个失败再次复现为既有 `images/` 数量断言（12 张 vs 期望 4），相关测试/图片未被 04D 触碰。**VERIFIED。**

## 8. 04D 代码变更安全边界

- `town10_recovery.py`：新边均为采样/车道内折线，`directed=True`，A 支对 c_goal2 仍不可达（A* 亲验），无虚假可达。东向边为**车道内横向偏移**（y 24.34→25.0→24.55，lane -1 范围内）绕开停靠车——已在报告 §3.2/§15.2 披露为场景特定几何；车辆实际物理驶过（零运动学违背、max cross_track 0.361 m）且逐周期安全检查与碰撞传感器保持，不构成绕过。
- `carla_parking_nav.py`：`safety_check` 新增 `min_probe_distance_m=7.0` 默认，校验强制 `>=7.0`（只能更保守）；`--safety-probe-distance` 默认 7.0、范围 [7,30]，04D 用 14 仅扩大预检前视；停车阈值公式不变（v=0 → 3.0 m）。其他场景默认行为不变（默认参数未改）。
- `setup_town10_recovery_targets.py`：清理仅按自身角色前缀（`04d_blocker`/`town10_04c_*`），scene.json 记录移除清单；可重复执行。
- 恢复失败/无替代/验证失败/超限的安全终止：策略层拒绝路径有单测；run4/6/7 真实失败样本（身份不确定/非法枚举/空输出）全部 0 运动留档。

## 9. 发现的问题

**BLOCKER：None。MAJOR：None。**

**NON-BLOCKING：**

1. `carla-04d-verification.json` 为 run9 单运行格式（顶层 `run` 键），与 04B/04C 的多运行 `runs` 结构不同；其逐轮记录中 `blocked/min_hit_m` 等键在我方投影下为 None（这些值实际位于 result.json 的 `initial_safety`，本评审已直接核验）。属复核文件格式差异，不影响结论。
2. 东向恢复边是为绕开该特定停靠车而调校的车道内偏移（run5 净空不足→加宽→run8/9 成功）——实验设计已被任务边界允许且如实披露，但恢复能力的普适性受此限制（报告 §15.2.2/§15.3.2 自认）。
3. 报告将 `j2c→n1` 称"北向路线"：从 j2c 出发该环路初始方向沿 road 296 向东南（"北环"为 04C 地图级旧称）；方向分类（LEFT/STRAIGHT，经末端切向+翻转）几何正确，仅文字标签沿袭。

**OBSERVATION：** 样本量小（完整 PASS 1 次 + run8 核心成功；run4/6/7 模型失败如实留档）；仅静止 Sprinter 障碍、单一场景/天气；14 m 预检为场景配置。

## 10. run8 修复验证

**VERIFIED。** run8 与 run9 核心链相同（r1 `safety_precheck` 零运动、r2 选 `j2c→c_goal2` 执行 14.316 m、`goal_reached`），run8 的 PARTIAL 恰由 `recovery_used_new_frame/recovery_route_changed/recovery_executed` 三项检查失败造成——而 run8 的轮数据中恢复回填字段（`route_changed=true, executed=true`）实际存在，证明是**检查读取的接线缺陷**而非链路失败。修复为把真实执行结果回填到 `result["recoveries"]` 条目（`carla_vln_navigate.py:1801-1818/1860-1870`），检查语义未变、未降低要求；run9 以修复后逻辑独立完整通过（34/34），非仅改标签。run8 原始结果未修改。

## 11. 结论

**`M1-VLN-CARLA-04D` 可以接受（ACCEPTED）。** 真实动态障碍下的安全路线恢复——安全预检拒绝、零运动零 Kernel、恢复新观察、真实模型改选、不同合法路线、Kernel 真实执行、CARLA 真实遥测到达目标、STM 失败历史注入——全链条经独立核验成立；这是 04B/04C 两次 PARTIAL 之后**首次真实成功的路线恢复**。边界：单执行器仿真验证、场景特定几何与有限样本，不构成统计鲁棒性或生产安全结论（报告已如实披露）。
