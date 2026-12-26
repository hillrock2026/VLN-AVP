# M1-VLN-CARLA-04A-01 独立评审报告（GLM-5.3）

- 日期：2026-10-25
- 评审对象：`docs/M1-VLN-CARLA-04A-01-RESULT.md`（现有分叉场景探测与最小地图路线判定）
- 评审方式：只读核验报告引用的静态文件、CARLA 源码、客户端绑定与 VLN-AVP 源码，并对 Town10HD_Opt 分叉拓扑与几何做独立复算。未启动/终止任何服务，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED**

报告的全部核心技术主张经本评审独立核验成立：UndergroundCarPark 无可复用分叉（xodr 文件级证据）、OpenDRIVE standalone 能力与阻断（源码+资产级证据）、`Town10HD_Opt` junction 719 推荐的拓扑与几何（本评审按 CARLA 实际 successor 规则独立复算，**13 个 lane 级分叉与 J719 两分支结构逐项复现**）、以及现有接口复用分析（含一个定位准确、确实存在的 `route_points` 分支缺陷）。静态证据与运行时未验证事项的边界划分严格（§10 列出 8 项未确认），推荐被正确定位为"待运行时验证的候选"而非已验收场景。仅存一处措辞精度问题（见 §3 MINOR-1），不影响结论。

## 2. 核心结论核验

| 项 | 结论 | 独立核验依据 |
|---|---|---|
| A. UndergroundCarPark 无可复用分叉 | **通过** | 本评审亲自 `grep`/`md5sum` staged xodr：33 行、1 road、0 junction、0 connection，md5 `d4085390…` 与 `prebuilt_carpark_assets` 副本一致；`get_topology()=0` 被如实标注为历史报告证据（本人在 01A 评审时已核验 `result.json meta.topology_edges=0`）；四层级区分表正确（视觉分叉明确标 `[未验证]`，未声称视觉上无分叉）；`waypoints.py:194-225` 单链属实 |
| B. OpenDRIVE standalone 能力分析 | **通过** | 本评审在 venv 中亲自验证：`generate_opendrive_world` 存在且签名一致；`OpendriveGenerationParameters` 恰有 7 个属性（`vertex_width_resolution`/`simplification_percentage` 确未绑定）；`hasattr(carla,'generate_traffic_lights')==False`。源码逐行核对：`Simulator.cpp:116-124`（`custom_opendrive_map="OpenDriveMap"` → `CopyOpenDriveToServer` → `LoadEpisode`）、`CarlaEpisode.cpp` 写 `Nav/OpenDriveMap.obj` 与 `OpenDrive/OpenDriveMap.xodr`、`MapBuilder.cpp GetJunctionLanes`（确实用 connecting road 的 road/lane 级 link 匹配、不读 junction `laneLink`）。fork 包内 `find -iname 'OpenDriveMap*'` 无结果、另一安装含全部三个资产——"预计失败"被正确表述为文件级证据而非运行结果 |
| C. `Town10HD_Opt` / J719 推荐 | **通过** | 本评审独立实现 CARLA successor 规则解析 xodr：**roads=108 / junctions=9 / connections=85、lane 级分叉恰为 13 个**，与报告逐项一致；J719：road 5（pred=junction 468, succ=junction 719，末段 31.9 m 直线 heading 89.4°）lane -1 → **(736,-1) 与 (795,-1)**；736（pred=road 5/end, succ=road 6, 长 46.15 m, 直线）、795（pred=road 5, succ=road 18, 长 35.0 m, 直行+右弯, 弧半径 16.8/13.7 m）、18→19 均复现；两条 connecting road 起点 lane -1 的 lane 级 predecessor=-1 满足 `GetJunctionLanes` 匹配条件。分支方位：A 弦方位 89.4°（相对 +0.0° STRAIGHT）、B 弦方位 46.2°（相对 -43.2° RIGHT）——与报告 89°/46°、0°/-43° **精确一致**（本评审先按末端切向算得 -0.2°，复核确认报告数值为 fork→分支末端弦方位，即仲裁边方位实际使用的量，方法论正确）。`Town10HD_Opt.umap/uexp/xodr/Nav/TM` 资产在 fork 包内亲验存在；运行时加载/`waypoint.next()`/可行驶性在 §10.3-10.4 明确列为未验证 |
| D. VLN-AVP 接口复用与分支风险 | **通过** | `RouteGraph` 邻接表通用、A* 无单链假设、`arbitrate_route` 遍历全部出边（本人在 01D/03A 评审中已核验）。**§5.6 缺陷为真且定位准确**（本评审亲验源码）：`route_arbitration.py` 的 `route_points` 来自 `root_route=astar(matched,goal)`；`carla_vln_navigate.py:275-278`（direct 路径）与 `:568-571`（Kernel 路径）都用 `arbitration.route_points` 驱动、而目标节点取自 `selected_route_node_ids`——分支图上二者可分叉（"模型选左、控制器走 A* 右支"），定为实施前必修缺陷正确；当前单链上二者恒一致，解释了 01D–03B 未受影响。地面/探测参数化清单（`5.80` 硬编码、`floor_at` 7.0→4.8 探测窗、`MAX_GROUND_Z=5.95`、spawn z=6.7）逐项与源码相符（既往评审已多次核验）。§6.2 的捷径风险（重决策 prompt 泄露可达性——03A 评审时已确认 prompt 含"可到达目标/不可到达目标"标签；双分支同目标假阳性等）均有据 |
| E. 任务范围与未修改声明 | **通过（声明一致）** | 4 个已跟踪修改与本任务前状态完全相同（pyproject/README/kernel_host/nav_prompt）；全部 `src/vln/carla`、`scripts` 源文件 mtime 早于报告（23:08），无任何源文件晚于报告；`git status` 当前 146 项 = 报告时点 145 + 本报告自身，自洽。未启动服务/未调世界 API/未重建 Host 的声明与"全部运行时项列入 §10 未确认"的内部结构一致。端口/进程状态（2000 空闲、20000 非 CARLA）为时点性观察，无法回溯独立验证——标记为报告声明，不构成矛盾 |

## 3. 发现的问题

**未发现影响本任务验收的实质问题（无 BLOCKER/MAJOR）。**

- **MINOR-1（措辞精度）**：报告 §7 A′ 称"从 fork 点看……B 的末端方位约 46°"。"46.2°"实为 **fork 点到分支末端的弦方位角**（本评审精确复现），这是路线仲裁计算边方位时实际使用的正确量；但"末端方位"一词通常指末段切向方位（实际约 -0.2°，即接近正东）。数字正确、用途正确、仅措辞易被误读为切向角。对结论无影响：无论按弦角（0° vs -43°）还是切向角（0° vs -89.6°），两分支分类均为 STRAIGHT vs RIGHT，可区分性结论不变。**不阻塞。**
- **NOTE-1**：`[命令]` 标记的输出（如端口状态、`pgrep`）为执行时点快照，本评审无法回溯复现；但所有影响结论的命令输出（xodr 计数、md5、资产存在性、API 签名、13 分叉复算）均已由本评审独立重做并一致。

## 4. 对推荐方案的评审意见

- **`Town10HD_Opt` 是否当前最合理的候选？** 是。在"不改地图、不 recook、不替换世界、保留 CARLA 0.10.0 与现有 Kernel/控制器"的约束下，它是唯一同时满足以下条件的已验证选项：真实拓扑分叉存在（本评审独立复算）、地图资产齐备（亲验）、接近段与分支几何满足指令可区分性（弦角差 43°）、且接入工作量集中于项目侧（新图数据 + 参数化 + 一个已定位的必修缺陷）。备选方案 B（OpenDRIVE 生成）多出缺失 `OpenDriveMap.umap` 的资产阻断与 xodr 兼容性风险（`GetJunctionLanes` 的 CARLA 特有约定已由源码核实），方案 C（UE5 转换）成本最高——比较依据充分。
- **现有证据能支持的结论**：J719 处存在满足 CARLA 实际 successor 构建规则的两分支 lane 级分叉；分支几何/长度/连接关系/资产存在性；A′ 为最低成本候选；现有接口的复用边界与必修项（§5.6）。
- **必须保持"运行时未验证"的结论**：`Town10HD_Opt` 在该自定义包中能否实际加载；运行时 `get_topology()`/`waypoint.next()` 是否呈现 J719 分叉；分支车道实际可行驶性（转弯、碰撞、地面探测、安全射线）；OpenDRIVE 生成的实际表现。报告 §10 已如实列出，本评审确认这些未被越级表述。

## 5. 验收结论

**`M1-VLN-CARLA-04A-01` 通过验收（ACCEPTED）。** 探测任务以严格的证据分级完成，核心结论全部经独立复算成立，推荐方案有充分、可追溯的技术依据，未修改声明与仓库状态一致。本次验收**仅代表探测报告与方案判断通过**：分叉场景尚未建立，`Town10HD_Opt` 的运行时加载与车辆实际分叉行驶未验证，真实分叉导航尚未实施——这些是下一任务（04A-02，报告中已给出最小范围）的前置门，不属于本次验收范围。
