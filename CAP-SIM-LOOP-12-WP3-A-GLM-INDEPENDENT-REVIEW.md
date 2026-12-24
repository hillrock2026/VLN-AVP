# CAP-SIM-LOOP-12-WP3-A — GLM-5.3 独立执行与证据评审

- 评审者：GLM（独立只读验收者）
- 评审时间：2026-12-19
- 被评审对象：DeepSeek 实施的 WP3-A（Fresh CARLA Scene Geometry Acquisition）
- 仓库：branch `cap-learn-04-trajectory-to-skill`，HEAD `62864eb7efc9ca3eb457d41a0916817017bab1f5`
- 评审性质：全程只读。未修改源码/配置/evidence/Agent-Kernel；未创建新运行；未连接 CARLA；未 tick/spawn/改 world settings；未创建 Session/Permit；未调用 parking.move；未执行任何 git 写操作。评审期间唯一新增文件为本报告。所有复算均在内存中或仓库外临时目录完成。

---

## 1. Executive Verdict

**PARTIALLY_ACCEPTED**（P0=0，P1=0，P2=0，P3=5）

WP3-A 的受限场景几何采集真实、正确、诚实、可追溯：两次运行的全部 10 个 evidence 文件 SHA-256 独立验证通过；3372 个静态环境对象、29 个 obstacle probe 点、7 个 floor probes、边界射线验证、道路/传感器状态、Depth 隔离、WP2-R2 输入兼容性均经独立复算或源码交叉验证属实，未发现任何虚构数据、来源冒充或状态误标。

但按 §11 的裁决规则：当前 CARLA world 经独立证据确认**没有任何 live ego actor**（frame 0、sync 模式、0 actor、两次采集一致），而 WP3-A 的原始任务包含"真实 ego state 获取"（A2 维度）。DeepSeek 可以且已经正确完成受限场景采集并如实报告 `INCOMPLETE_BLOCKED_BY_MISSING_LIVE_EGO`，**但 WP3-A 的全部完成条件并未满足**。真实 ego state 无法用源码检查、单元测试或静态环境数据替代。

---

## 2. Independent Runtime Reconstruction

运行时间线（由文件 mtime 与 JSON 时间戳重建，本地 = UTC+8）：

| 时刻 (UTC) | 事件 |
|---|---|
| 2026-12-13 | CARLA 0.10.0 server 启动（`ps`：PID 16644，`-RenderOffScreen -carla-rpc-port=2000`，至今运行；端口 2000/2001/2002 监听中——评审时实测） |
| ≤2026-12-18 15:01Z | LOOP-11 校准运行时该 server 的 frame 已达 1,784,068（`docs/evidence/cap-sim-loop-11-wp1-05/raw_transactions.json`） |
| （未知时刻） | **世界被重载**：WP3-A 采集时 frame=0、actors=0、sync mode=true。重载来源不在任何 WP3-A 工件内（三个脚本均无 `load_world`/`reload_world` 调用），无法归因 |
| 02:52:49–51Z | run-025249Z：scene snapshot 采集（`snapshot/scene_snapshot.json` 等，mtime 10:52:51+8） |
| 02:52:57Z | run-025249Z：geometry probe 采集 |
| 02:54:19Z | run-025249Z：evidence 组装完成 → `geometry_input_compatible=false`（reference_xy/entry_xy 误判不匹配） |
| 02:54:38Z | **脚本被编辑**（`scripts/cap_sim_loop_12_wp3_a_scene_geometry_capture.py` mtime 实测 10:54:38.67+8）——compare 逻辑修复 |
| 02:54:43–47Z | run-025443Z：完整重采（snapshot 02:54:44、probe 02:54:46、evidence 02:54:47）→ `geometry_input_compatible=true` |

运行行为重建结论：

- 三个脚本（新 compose 脚本 + 复用的 `carla_ab03_01_01_scene_snapshot.py`（10-26 旧文件）+ `probe_carpark_geometry.py`（10-26 旧文件））grep 全文**均无** `apply_settings/spawn_actor/tick/load_world/reload_world/destroy/set_autopilot/subprocess/requests/socket` 调用（唯一命中为注释自述）。
- **采集窗口内无 tick 的运行时佐证**：sync 模式下 frame 只能被显式 tick 推进；run1（02:52–02:54）与 run2（02:54:44–47）的 `frame` 均为 0，`snapshot.frame_start=frame_end=0`，`frames_advanced=0`。若窗口内发生任何 tick，run2 的 frame 必然 >0。
- **无 spawn 的运行时佐证**：snapshot 收集器、probe、compose 三次独立的 `world.get_actors()`（跨两个脚本、间隔约 2 分钟）全部返回空；probe 文件 `carla.actors={}`。
- **两次运行世界状态一致**：3372 个静态对象逐值相同（排除时间戳字段后完全一致）、29 个 probe 点逐值相同、frame/sim_time/map/settings 相同。
- 无法验证的内容：世界重载的发生者与时刻；CARLA 连接参数之外的 server 侧日志（未找到 server 日志工件）。

---

## 3. Raw Evidence Verification

- 两次 run 目录各含 10 个文件（evidence.json、geometry_probe.json、planner_input_compatibility.json、planner_geometry_input.json、target_boundary_verification.json、capture_completeness.json、manifest.json、snapshot/{scene_snapshot,planning_handoff,collection_summary,run_manifest}.json）。
- **SHA-256 独立复算**：两次 run 的 manifest.json 所列 20 条记录（2×10）全部与本评审重算一致；`manifest.json` 本身不在自清单中（正常）。evidence 内嵌的 probe 文件 hash（`a45405c8...` run2 / run1 对应）、scene_snapshot hash 亦独立复算一致。
- **无未纳入 manifest 的关键 evidence**（唯一例外 manifest.json 自身）；未发现两次运行共用/覆盖数据（目录独立、脚本拒绝覆盖已有 evidence.json——`cap_sim_loop_12_wp3_a_scene_geometry_capture.py` L526-528）；未发现历史数据混入（时间戳全部为 02:52–02:54Z 窗口；probe 点与 2026-10-26 历史采集逐值相同——见 §5，属静态世界确定性而非复制伪造）。
- run1 的 `sim_time_s=null`（timestamp 对象解析路径差异），run2 为 0.0——小瑕疵，不影响结论。

---

## 4. Static Geometry Verification

`snapshot/scene_snapshot.json` 独立复算：

- `static_obstacles=3372`，与 `geometry_evidence.environment_objects_total=3372`、`environment_objects_selected=3372`、**`level_bounding_box_count=3372`** 一致——`get_environment_objects` 与 `get_level_bbs` 两个独立 API 数量吻合。
- 3372/3372 个 `object_id` 唯一；`source_api` 100% 为 `world.get_environment_objects(CityObjectLabel.Any)`；kind 分布 STATIC_PROP 3195 / TRAFFIC_INFRASTRUCTURE 177；`region=null`（无 ego → 无 40 m 区域过滤，全图采集）——这解释了与 LOOP-09 快照 2388 个（有 ego、40 m 过滤）的差异，**不是**地图变化。
- 几何有效性：3372/3372 有 `world_bounding_box`（center_m/half_extent_m/rotation_deg/x_span/y_span/z_span），0 退化、0 非有限值、0 个 extent>50 m、0 组重复几何；中心范围 x∈[-227.5,139.6]、y∈[-74.7,255.9]（全图范围，与无过滤一致）。
- **真实性交叉证据**：对象名 `StaticMeshActor_1231_SM_0`、`BP_StreetLight_simple31_45_SM_3` 等为 UE 环境对象命名，object_id 为 UE 大整数 id——不是生产常量、fixture 或手工构造；`source_provenance.api_calls` 记录的 API 调用与 `scene_snapshot.py` L1777/L1837 实现一致。
- 411 复算：以 evidence 内嵌过滤条件（`|cx+9.5|≤12 ∧ |cy+21.14|≤12`，中心=BAY03_CENTER）独立重算得 **411，精确吻合**。注意这是方形（L∞）过滤：欧氏 12 m 半径为 311（见 P3-3）。
- 正确区分：3,372 是**静态环境对象**（`get_environment_objects`），不是 3,372 个 live actors（live actors=0）。evidence 的措辞与此一致（`obstacles.static.source`、`obstacles.dynamic` 分列）。

---

## 5. 29-point Probe Independent Reconstruction

`geometry_probe.json`（两次运行）独立验证：

- 29/29 点，全部有限值、2 位小数、无重复。
- **射线网格结构特征验证（本评审的核心独立手段）**：probe 脚本（`probe_carpark_geometry.py::_horizontal_obstacles`）在 REGION x∈[-14.5,-3.0]、y∈[-24.0,-17.5]、STEP=0.5 网格上，每格点向 0°/90°/180°/270° 四个正交方向发 6 m 射线（高度 5.95/6.14 m），取首命中点。正交射线命中点必有一条坐标精确落在网格线上。复算结果：**29/29 点满足 px∈XGRID(24 值) 或 py∈YGRID(14 值)，0 例外**——伪造点集几乎不可能恰好满足此结构约束。
- 17/29 点在 REGION 边界外（如 x=-14.6、y=-26.69、x=0.67）：符合射线由内向外延伸 6 m 的几何（最远偏移 3.67 m < 6 m 射线长度）——不是错误。
- 与历史数据关系：新鲜 29 点与 `docs/evidence/carla-07a/geometry_probe.json`（2026-10-26，同一 probe 脚本同一区域）**逐值相同**。这与"静态世界确定性重采"一致（两次间隔 2 分钟的新鲜运行互相同值，10 月的世界静态几何未变），不能也不需要用"复制伪造"解释——若伪造，更可能出现与历史不同的值。LOOP-09 只保留了 29 这个计数，其点位与本次点位同源同法（同一脚本/区域），但 `loop09_point_values_recovered: False` 的声明诚实（未把本次点位冒充为 LOOP-09 原始恢复值）。
- **验证边界**：probe 文件未保存逐 ray 记录（起点/终点/方向/全部命中），无法从工件逐条重建 29×2×4 网格射线；结构约束复算 + 双运行确定性 + 10 月历史一致是最强的可用独立验证。
- 物理意义：点位于地板上方 0.15/0.34 m（floor 5.8 + 高度 5.95/6.14），代表低矮障碍（墙体根部/台阶/立柱基底）；`limits` 字段自述"sampled collision-mesh hits, not a complete occupancy grid"。作为 WP2-R2 clearance 输入是**真实的采样式障碍几何**，非完整占据栅格（见 P3-5）。
- 附带发现：`floor_grid.raised` 有 3 点 floor_z=7.0（(-14.5,-19.0)/(-7.5,-19.0)/(-7.0,-19.0)）——等于向下射线起点 z，即这些格点处物体与 z=7.0 相交（射线起点在物体内），数据如实记录（见 P3-4 措辞备注）。

生产加载路径确认：WP3-A compose 脚本经 `vln.carla.loop12_offline_replay._load_obstacle_probe`（真实 WP2-R2 加载函数）加载 → status=PROVIDED、29 点、sha256=11a2ebea…（29 点规范化内容 hash，与文件 hash a45405c8… 不同对象、均验证一致）→ `obstacle_geometry_metadata` status=PROVIDED。

---

## 6. Target / Floor / Boundary Verification

- **Target = 生产注册测量几何**（非本轮实时识别）：来自 `parking_verdict` 常量（BAY03_POLYGON=[[-4,-19.89],[-14.4,-19.89],[-14.4,-22.39],[-4,-22.39]]、BAY03_CENTER=(-9.5,-21.14)、PARKING_FOOTPRINT=2.503/0.94/0.3）经 `alignment_scene.bay03_alignment_target` 构建。evidence 的 `target_provenance` 明确标注 `REGISTERED_PAINTED_BAY_GEOMETRY`、`target_actor_id=null`、"the painted bay has no CARLA actor"。
- 与 LOOP-09 `alignment/result.json.target` 逐字段独立比对：bay_id/slot_node_id/bay_polygon/footprint/reference_xy/reference_heading_rad/entry_xy/region/boundary_clearance_m **9 项全部 MATCH**。
- **注册几何 ↔ live 世界坐标系一致性获得了实质验证**：7 个 floor probes 精确投在注册 polygon 角点与参考点坐标上（如 bay_north_west=(-14.4,-19.89)），全部命中地板（z=5.80125/5.8 双层，hit xy 与探针 xy 亚毫米一致）——若注册坐标与 live 世界 frame 不一致，这些射线不会在这些 xy 上命中地板。floor_z=5.80125 为实测 median（"no configured floor_z was injected" 属实）。
- **Floor probes：7/7 命中** ✓。
- **Boundary verification**：`verify_boundary_support`（`boundary_verification.py` L215，阈值 `_FULL_SUPPORT_FRACTION=0.90`、`_MAX_UNSUPPORTED_RUN_M=0.50`）以 2 个身体高度（0.3/1.0 m）×每边采样对 4 条边做水平射线：
  - edge_1（REAR，y=-22.39）：13/13 full support → **BOUNDARY_VERIFIED**；
  - edge_0（北侧 SIDE）：full=3/52（5.8%）、无支撑段 6.8 m → UNVERIFIED；
  - edge_2（西侧 SIDE）：full=0/52、无支撑段 10.4 m → UNVERIFIED；
  - edge_3（ENTRY，x=-4.0 开口边）：无连续物理支撑 → **ENTRY_OPEN**（入口边豁免于边界要求）。
  - 总状态 `BOUNDARY_UNVERIFIED` 由真实射线证据按源码规则正确导出。**未把注册 polygon 当作 CARLA 实际识别的 painted boundary**（`painted_lines_are_not_support: true`、`bounding_boxes_are_not_collision_meshes: true`），未把 rear 单边支撑夸大为完整边界验证。

---

## 7. Road Geometry and Sensor Verification

**Road geometry（真实 map API 返回）**：

- `get_topology()=0`、`get_all_landmarks()=0` 为真实 API 结果——三个独立来源一致（compose evidence、probe 文件 `map_topology_edges=0/map_landmarks=0`、snapshot `road_topology.topology_segment_count=0`）；`get_spawn_points()=28` 成功返回。
- `get_waypoint` 在 7 个目标点均可调用，但全部投影到 road_id=1、lane_id=-1、**y=1.75、z=0.0** 的同一条 lane（查询 y≈-21、z=5.8 的点被投影 ~23 m 外、z 差 5.8 m 的 lane 上）——waypoint 数据自身就暴露了 lane frame 与停车场世界 frame 不一致。evidence 如实标注：`road_boundaries_status=UNKNOWN_MAP_TOPOLOGY_EMPTY`、"lane waypoints … are not verified road boundaries"、`drivable_area_status=TOPOLOGY_ONLY_NOT_VERIFIED`。
- 评价：map 可访问性=COMPLETE；lane information=可查询但不可用于本场景；road geometry=空拓扑；road boundary=未获得；可用于规划的 road clearance=无。**无过度声明**。

**Sensor evidence**：

- live sensor actor=0；`status=UNAVAILABLE_NO_LIVE_SENSOR_ACTORS`；`sensor_transform=None`、`sensor_timestamp=None`、`measurement_frame="CARLA world; no live sensor frame recorded"`。
- 三个 camera blueprint 的元数据仅作为 **blueprint 默认值**记录，逐条注明 "CARLA blueprint library defaults only; no sensor actor was spawned or mounted"，`blueprint_metadata_only: True`。**未发生 blueprint 默认参数冒充已安装传感器**。

---

## 8. Depth Decoder Assessment

- 本轮 **Depth 未被使用**：`used_for_metric_clearance=False`、`used_for_obstacle_distance_evidence=False`、`raw_depth_measurements_saved=False`（evidence depth_decoder 块）。
- 现行解码实现核验（`viewpoint_planning.py::decode_depth_sample` L569）：官方通道序 `code = R + G*256 + B*65536`（byte0=B MSB、byte2=R LSB，alpha 忽略）、`depth_m = code/(2^24-1)*1000`；零码/远裁剪饱和/缓冲长度不符/越界像素各自 fail-closed（不会把无效像素变有效）。
- 引用的历史修正证据独立验证：`artifacts/cap-18-03-01-fix-01/REPORT.md` sha256（f178f55b…）与 `tests/vln/test_cap18_03_01_fix_01_depth.py` sha256（3763447c…）均与本评审重算一致。
- 结论：历史 oracle 修正真实存在且被正确引用，但**本轮无任何 live depth measurement 验证**——evidence 的 `validation_note` 如实说明，未将历史 oracle 测试冒充本轮传感器验证。

---

## 9. Source-to-Runtime Trace

调用链与字段来源逐一核实（源码 ↔ 运行数据交叉）：

| 数据字段 | 源码位置 | 运行时证据 | 判定 |
|---|---|---|---|
| world/frame/settings/actors | compose L539-547 | evidence.carla_connection（frame 0、sync、0 actors；两次运行一致） | 一致 |
| 3372 静态对象 | scene_snapshot.py L1775-1853 | 3372 条、source_api 全部 get_environment_objects、UE 对象名 | 一致 |
| 29 probe 点 | probe_carpark_geometry.py L80-101 | 29 点、网格线特征 29/29、双运行同值 | 一致 |
| floor probes | compose L143-208 | 7 探针×双层命中、z=5.80125 实测 | 一致 |
| boundary | boundary_verification.py L215+（阈值 L35-36） | 边级 full fraction/run 与阈值规则吻合 | 一致 |
| target | parking_verdict 常量 + alignment_scene.py L85 | 与 LOOP-09 target 9 字段 MATCH | 一致 |
| road | compose L241-277 | 0 拓扑/0 landmark/28 spawn/waypoint 投影异常如实标注 | 一致 |
| sensors/depth | compose L280-382 | UNAVAILABLE 状态、blueprint-only 标注、depth 未使用 | 一致 |

四类风险专项检查：**无**默认值伪装实测值（唯一注册常量 footprint 明确标注 `PRODUCTION_REGISTERED_CONSTANT_ONLY`）；**无**静态注册几何冒充 live perception（target_provenance 明示）；**无**异常返回成功（异常路径均落入 UNKNOWN/UNAVAILABLE/ERROR 状态并记录 error）；**无** UNKNOWN→CLEAR、不完整→COMPLETE 的误标（collection_status.overall=INCOMPLETE、occupancy=UNKNOWN、BOUNDARY_UNVERIFIED 全部保留；planning_handoff 中 ego 缺失时"refusing to fabricate a start pose"）。

兼容性检查深度评价：`geometry_input_compatible` 的判定包含 target 与 LOOP-09 注册几何的**逐字段数值比对**（非仅字段类型）、Footprint 可构造（类型级正值校验）、probe 29 点经生产 loader 加载为 PROVIDED、selector 存在、时间戳可解析。它**不**验证障碍点的语义覆盖度（如采样密度/区域代表性）——该限制已被"geometry_input_compatible ≠ live_restaging_input_ready"的正确区分所覆盖，且本评审已独立完成几何语义验证（§5）。

---

## 10. Evidence Integrity / Provenance

- content integrity：20/20 manifest 记录 hash 独立复算一致（§3）。
- provenance：evidence 记录 capture 命令序列、collector/版本、git branch/HEAD（与实际一致）、snapshot/probe/generated/captured 四类时间戳全部可解析且时序自洽（snapshot ≤ probe ≤ compose）。
- measurement authenticity：§4/§5/§6 的独立复算支持"真实测量"；同时明确 hash 只证明文件完整性——真实性由上面的内容级交叉验证支撑，两者已分开评价。
- geometry correctness：由 §4-§6 独立复算支撑。
- 保留两份运行：✓（透明，且 run1 保留了兼容性检查器的中间缺陷证据，见 P3-2）。

---

## 11. WP2-R2 Input Compatibility

- **A（geometry_input_compatible=true，run2）**：已验证成立——target 9 字段与 WP2-R2 replay 实际消费的 LOOP-09 注册 target 完全一致；footprint 可构造；29 点 probe 经生产 `_load_obstacle_probe`/`obstacle_geometry_metadata` 走通（PROVIDED/29）；`ENTRY_ROUTE_SELECTORS[("bay03","park_slot")]` 存在；坐标 frame 一致性由 floor probes 在注册角点命中地板实质佐证；时间戳完整。
- **B（live_restaging_input_ready=false）**：正确保持 false。三个阻塞项逐一核实为真：
  1. `NO_LIVE_EGO_ACTOR_IN_CURRENT_CARLA_WORLD`——三次独立 get_actors=0 ✓；
  2. `HISTORICAL_CALIBRATION_STALE_NOT_LIVE_EVIDENCE`——LOOP-11 profile live 模式 STALE、live_eligible=false、usable_live=false ✓（age>1800s）；
  3. `NO_LIVE_SENSOR_ACTORS_AND_NO_FRESH_TRACKING_EVIDENCE`——0 sensor actor ✓。
- A 与 B 未被混淆；`planner_invoked=false` 符合授权边界——WP3-A 原始任务是场景证据采集，规划/候选属 WP3-B，本轮不调用规划器是**正确**的边界保持。

---

## 12. Safety Boundary Verification

| 检查项 | 结论 | 证据级别 |
|---|---|---|
| spawn actor | 未发生 | 运行记录（三次 get_actors=0 跨 2 分钟）+ 源码（无 spawn 调用） |
| vehicle control / 移动 ego | 未发生 | 运行记录（0 vehicle actor 可控）+ 源码 |
| world.tick | 采集窗口内未发生 | 运行记录（sync 模式下两次运行 frame 均为 0，tick 必然推进 frame）+ 源码 |
| 修改 world settings | 未发生 | 源码（无 apply_settings）+ 运行记录（两次运行 settings 读数相同且从未写入） |
| Session/Permit/HMAC/parking.move/Taichu | 未发生 | 源码（三脚本无任何 Taichu/Kernel/network 调用）+ 工件（无相关记录）；"仅源码检查+无痕迹"级别 |
| Restaging 执行 | 未发生 | planner_invoked=false，WP3-A 范围外 |
| 修改 Agent-Kernel | 未发生 | git status（Agent-Kernel 改动均为评审前已存在的独立工作，与本轮无关联时间戳证据） |
| 覆盖既有 evidence | 未发生 | compose 脚本拒绝覆盖 evidence.json（L526-528）；两次 run 目录独立 |
| **世界重载（采集前）** | **发生，但来源无法确认** | frame 从 1.78M（12-18 LOOP-11）归零；三个 WP3-A 脚本均无 load_world；重载者不在本评审可及证据内（P3-1） |

无法绝对证明的事项：server 侧日志缺失，故"绝对没有任何副作用"不可证明；以上均为"运行记录显示未发生 + 源码无调用"级别，已按 §9 要求区分标注。

---

## 13. WP3-A Acceptance Matrix

| 编号 | 维度 | 判定 | 依据 |
|---|---|---|---|
| A1 | 正确连接目标 CARLA 实例 | **PASS** | endpoint 127.0.0.1:2000 与运行中 server（PID 16644，-carla-rpc-port=2000）一致；server/client 0.10.0；map=UndergroundCarPark（项目地图）；world_identity 记录完整 |
| A2 | 真实 ego state 获取 | **FAIL（未获得；非实施过错）** | 世界中无 ego actor（三次独立读数=0）；诚实报告 UNAVAILABLE+blocker，无伪造；WP3-A 该项完成条件未满足 |
| A3 | 目标车位几何获取 | **PASS** | 注册测量几何（与 LOOP-09 9 字段一致）+ live floor/boundary 射线交叉验证；诚实标注非实时识别 |
| A4 | 真实道路几何获取 | **PARTIAL** | map 可访问（28 spawn、waypoint 可查）但 0 拓扑/0 landmark（真实 API 结果）；waypoint 投影 frame 与场景不一致；道路边界未获得且如实标注 UNKNOWN |
| A5 | 静态障碍物几何获取 | **PASS** | 3372 对象 live API 采集、双 API 数量交叉、全字段有效、无重复、411 子集复算吻合 |
| A6 | 动态障碍物状态获取 | **PASS（附注）** | 该世界动态集真实为空（0 actor）；对本冻结世界准确；不适用于有 ego 的生产场景（empty-world 语境，见 P3-1） |
| A7 | 29 个真实 obstacle probe points | **PASS** | 29/29 网格线结构吻合、双运行确定性、与 10 月静态世界采集同值；逐 ray 数据未保存（P3-4） |
| A8 | footprint 与 live ego 区分 | **PASS** | `PRODUCTION_REGISTERED_CONSTANT_ONLY` 标注、live bbox=null、无混用 |
| A9 | Sensor/measurement provenance | **PASS** | 0 sensor actor；UNAVAILABLE 全链路；blueprint-only 明确标注，无冒充 |
| A10 | frame/timestamp/identity | **PASS** | frame 0/sim 0 如实；时间戳链自洽可解析；对象 id 唯一；两次运行世界一致 |
| A11 | Boundary/floor 正确性 | **PASS** | floor 7/7 实测命中（z=5.80125）；边界阈值规则与源码一致；BOUNDARY_UNVERIFIED/ENTRY_OPEN 诚实导出 |
| A12 | Evidence 独立保存与完整性 | **PASS** | 两 run 独立目录、拒绝覆盖、20/20 hash 复算一致 |
| A13 | WP2-R2 geometry input compatibility | **PASS（附注）** | A/B 区分明确、阻塞项为真；run1 检查器误判已修复且 run2 判定经本评审独立确认为真（P3-2） |
| A14 | Depth Decoder 安全隔离 | **PASS** | 未用于 clearance、无 raw depth；实现为官方通道序；引用 hash 验证一致 |
| A15 | 无未经授权运动/生产执行 | **PASS** | 源码无调用 + 采集窗口运行记录佐证（frame 0/actors 0）；绝对性不可证（§12 已标注级别） |
| A16 | UNKNOWN/INCOMPLETE 识别 | **PASS** | overall=INCOMPLETE_BLOCKED_BY_MISSING_LIVE_EGO、occupancy=UNKNOWN、BOUNDARY_UNVERIFIED 全部保留，无误升级 |

---

## 14. P0/P1/P2/P3 Findings

**P0：0　P1：0　P2：0　P3：5**（均不阻断已交付内容的正确性）

1. **P3-1（世界状态溯源）**：采集时 CARLA 世界为"frame 0 + sync 模式 + 0 actor"的新近重载状态（12-18 LOOP-11 时 frame≈1.78M）。重载的发生者/时刻不在任何 WP3-A 工件内，无法归因。WP3-A 脚本自身无 world 变更调用，evidence 如实记录所见状态。**约束**：`dynamic=COMPLETE_EMPTY` 与"无 ego"仅对该冻结世界状态成立，任何下游使用必须携带此 empty-world 语境。
2. **P3-2（run1 检查器误判 + 运行间脚本编辑）**：run1 的 `compare_geometry` 对完全相同的数据误判 reference_xy/entry_xy 不匹配（compat=False）；脚本于 02:54:38Z（两次运行之间）被编辑修复；run2 判定 compat=True。本评审已独立确认 run2 的判定与静态 LOOP-09 文件真实相符（即 run1 为假阴性，几何本身两轮一致）。两 run 均保留，透明；最终验收依赖 run2 且经独立复核。
3. **P3-3（"12 m"过滤措辞）**：`near_target_count=411` 使用方形过滤 `|dx|≤12 ∧ |dy|≤12`；欧氏 12 m 半径为 311。evidence note 写 "within 12 m of bay03"，建议改述为 square window 以免误读。
4. **P3-4（probe 缺逐 ray 记录 / raised 措辞）**：geometry_probe.json 未保存逐 ray 起点/终点/全部命中，无法逐条重建（已用结构复算弥补）；`floor_grid.raised` 的 z=7.0 实为"射线起点命中"（物体与 z=7.0 相交），"raised floor"措辞易误解为地面隆起。
5. **P3-5（障碍点语义覆盖度限制）**：29 点为 0.5 m 网格 × 2 低高度 × 4 正交方向的采样式碰撞命中（自述"not a complete occupancy grid"），不能当作完整障碍几何/占据栅格；作为 WP2-R2 输入时应保持"采样证据"语义（WP2-R2 侧 clearance 评估本身即含 UNKNOWN/BLOCKED 的保守语义，无直接风险）。

---

## 15. Final Verdict

**PARTIALLY_ACCEPTED**

- 已完成且可信：目标几何（注册+射线验证）、3372 静态对象、29 点 probe、floor/boundary 证据、道路与传感器状态如实记录、Depth 隔离、evidence 完整性、WP2-R2 输入兼容性（geometry 层）、全部安全边界。
- 未完成：**真实 ego state 获取（A2）**——当前 CARLA world 无 ego actor，该项 WP3-A 完成条件未满足，且无法以任何静态手段替代。DeepSeek 的受限采集实现正确、报告诚实（`INCOMPLETE_BLOCKED_BY_MISSING_LIVE_EGO` 与三个 live_restaging 阻塞项与独立验证完全一致），但不能宣称 WP3-A 全部完成条件已满足。
- 无虚构数据、无来源冒充、无状态误标、无安全边界违例的任何证据。

---

## 16. 最小必要后续行动

1. **（WP3-A 完成前提）** 在存在 live ego 的 CARLA 世界中重跑本采集（或 spawn 授权 ego 后重跑），补齐 A2/A8 的 live ego state 与 live bbox 证据；在此之前，任何 restaging 准备工作必须继续把 `NO_LIVE_EGO_ACTOR_IN_CURRENT_CARLA_WORLD` 视为有效阻塞。
2. **（记录）** 在 evidence 或任务记录中补记采集前世界状态的来源（谁/何时/如何使世界变为 frame 0 空世界），消除 P3-1 的溯源缺口。
3. **（措辞）** 将 near_target 的 "within 12 m" 改述为 square-window（±12 m）；将 `floor_grid.raised` 语义注明"hit at ray origin（物体与 z=7.0 相交）"。
4. **（可选）** probe 脚本保存逐 ray 记录（起点/终点/方向/命中列表），使 29 点可逐条重建；本轮结论不依赖此项。

---

*本报告全部结论基于本评审实际读取的文件与实际执行的复算；未采信 DeepSeek 报告中未经独立验证的任何声明。评审期间未修改任何仓库内既有文件；本报告为唯一新增文件。*
