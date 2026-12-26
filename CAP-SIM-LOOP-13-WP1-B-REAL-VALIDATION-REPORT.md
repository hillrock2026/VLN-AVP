# CAP-SIM-LOOP-13-WP1-B — Real CARLA Occupancy & Boundary Post-Fix Validation

- 任务：CAP-SIM-LOOP-13-WP1-B（WP1-A 三项修复的真实 CARLA 传感器/运行时验证）
- 运行 ID：`cap-sim-loop-13-wp1-b-20261219T092600Z`
- 运行目录：`artifacts/cap-sim-loop-13-wp1-b/run-20261219T092600Z/`
- 仓库 / 分支 / HEAD：`VLN-AVP` / `cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5`
- 运行前既有改动全部保留；未 reset/clean/stash/restore/commit/push；未修改 `Agent-Kernel/`；未修改任何已有跟踪源码与阈值。
- 本人仅新增只读验证包装器 `scripts/cap_sim_loop_13_wp1_b_real_validation.py`（未跟踪文件），复用原生产脚本与生产函数。
- 结论：**PASS_WITH_NOTES**（真实 CARLA 感知链验证成功；Forward/Reverse 证据按既有 freshness 策略保持 STALE，因此 WP2-R2 仍为 `SAFE_STOP`，属预期阻断，不代表泊车就绪）。

---

## 1. 运行与证据路径

- 实际运行入口：原生产脚本 `scripts/cap130102_graph_parking.py --live-planning --live-integration-only`，由包装器挂接原始 `cast_ray_query` 记录后执行；原脚本未被修改。
- 运行模式：`--live-integration-only` 在进入任何 Agent-Kernel 会话前返回（`result.json.session = {}`，`kernel_session_created=false`，`kernel_authorization=ABSENT_BY_DESIGN`，`motion_allowed=false`，`parking_completed=false`）。
- 原始/关键产物均保留在运行目录：
  - `result.json`、`run_provenance.json`、`validation_summary.json`、`service_state_verified.json`、`run_stdout.log`、`run_stderr.log`
  - `live_scene_snapshot.json`（真实 CARLA 场景快照：ego/actor/静态对象/包围盒/坐标框架）
  - `live_vision_capture.json` + `live_vision/live_task_vision_goal_{a,b}_raw_*.png`（2 张真实 RGB）
  - `target_binding/live_grounding/` 与 `target_binding/targeted_observation/`（真实绑定/定向观测帧与 JSON）
  - `graph/live_occupancy.json`、`graph/live_occupancy_after_reobserve.json`
  - `graph/raw_capture_00_queries.json`（主采集 7959 条真实 ray 查询）、`graph/raw_capture_00_cells.json`（1850 个原始 cell 记录）
  - `graph/raw_capture_01_queries.json`、`graph/raw_capture_01_cells.json`（reobserve 采集）、`graph/raw_capture_index.json`
  - `graph/live_boundary_evidence.json`（实时边界验证逐边/逐 probe 证据）
  - `graph/live_scene_geometry_input.json`、`graph/live_wp2_r2_result.json`、`graph/wp2_skill_graph_evidence.json`
  - `graph/live_scene_geometry_model.json`、`graph/live_scene_constraints.json`、`graph/live_runtime_state*.json`、`graph/live_grounding*.json`

> 证据层级区分：`registration/descriptor`（注册多边形、paint 语义）与派生计算（网格、语义、边界汇总）均与真实 `CARLA world.cast_ray` / `sensor.camera.rgb` 测量分开记录；所有 cast_ray 原始 query 记录（origin/endpoint/hits/label/attribution/error）保存在 `raw_capture_*_queries.json`。

---

## 2. A. Occupancy 验证（真实 `world.cast_ray`）

### 2.1 网格与坐标覆盖

- 实际网格：**37 × 50 = 1850 cells**（主采集 `raw_capture_00` 与 reobserve `raw_capture_01` 一致）。
- Grid origin：`(-15.2, -24.7)` m；resolution：`0.4` m。
- 请求边界：`[-15.2, -0.8, -24.7, -4.8]`；实际 coverage bounds：`[-15.4, -0.6, -24.9, -4.9]`。
- `ix` 范围 `0..36`，`iy` 范围 `0..49`；全网格坐标映射检查 `x = origin_x + ix*0.4, y = origin_y + iy*0.4` 共 0 个不一致。
- 东侧请求边界列 `ix=36`（cell center `x=-0.8`）实际存在，共 50 cells，全部 `KNOWN_CLEAR_AT_TESTED_QUERY`；修复前（`run-20261219T075926Z-live-integration-final`）为 36×50，缺失该列。
- 真实数据来源：`graph/raw_capture_00_cells.json` / `raw_capture_index.json` / `live_occupancy.json`。

### 2.2 五个历史 cell：`x4_y7` .. `x4_y11`

运行前缀 `P = cap13-01-02-live-occupancy-1797672367_`，完整 query ID 为 `P + 后缀`（完整 ID/记录见 `validation_summary.json` 与 `raw_capture_00_queries.json`）。

共同几何事实：
- 原水平 x 轴 query 在高度 `5.91` 与 `6.406667` 时，origin 位于墙体 `StaticMeshActor_995_SM_0`（object_id `16101461990608346881`，world bbox `x[-15.0,-14.6], y[-26.9,-18.9], z[5.769646,6.430354]`）内部：`origin_inside_geometry=true`，origin 处 2 个 `at_query_origin=true` 命中，attribution `UNIQUE`。
- 反向 query（purpose `horizontal_cross_section_reverse_origin_retry`）从 `x=-12.4` 反向射向 `x=-14.8`：`origin_inside_geometry=false`，实际命中墙体 `x≈-14.599 / -14.603`（仍为 `16101461990608346881`，`UNIQUE`，`at_query_origin=false`）。命中的墙体在 cell 方格 `x[-13.8,-13.4]` 之外，因此 `cell_obstacle_hit_count=0`；反向 query 自身 `classification=KNOWN_OBSTACLE` 表示射线沿途命中墙，不表示 cell 内障碍。
- 高度 `6.90`、`7.40` 的 x 轴 query 及所有 y 轴高 query origin 不在几何体内且 0 hit；vertical/ground 也分别为 clear/VALID。
- 最终分类全部为 `KNOWN_CLEAR_AT_TESTED_QUERY`，cause `None`（由实际反向与其余实测支持，不是伪造/估计）。

| cell (center) | height | original query ID | reverse query ID | original origin→endpoint | reverse origin→endpoint | reverse cast_ray hits / attribution | final |
|---|---|---|---|---|---|---|---|
| `x4_y7` (-13.6,-21.9) | 5.91 | `P+hx_5.91_x4_y7` | `P+hx_5.91_x4_y7_rev` | (-14.8,-21.9,5.91)→(-12.4,-21.9,5.91), inside=true | (-12.4,-21.9,5.91)→(-14.8,-21.9,5.91), inside=false | (-14.59875,-21.9,5.91) & (-14.599999,…), wall `16101461990608346881`, UNIQUE | CLEAR |
| `x4_y7` | 6.406667 | `P+hx_6.41_x4_y7` | `P+hx_6.41_x4_y7_rev` | (-14.8,-21.9,6.406667)→(-12.4,-21.9,6.406667), inside=true | (-12.4,-21.9,6.406667)→(-14.8,-21.9,6.406667), inside=false | (-14.599999,…) & (-14.605199,…), wall, UNIQUE | CLEAR |
| `x4_y8` (-13.6,-21.5) | 5.91 | `P+hx_5.91_x4_y8` | `P+hx_5.91_x4_y8_rev` | (-14.8,-21.5,5.91)→(-12.4,-21.5,5.91), inside=true | (-12.4,-21.5,5.91)→(-14.8,-21.5,5.91), inside=false | (-14.59875,-21.5,5.91) & (-14.599999,…), wall, UNIQUE | CLEAR |
| `x4_y8` | 6.406667 | `P+hx_6.41_x4_y8` | `P+hx_6.41_x4_y8_rev` | (-14.8,-21.5,6.406667)→(-12.4,-21.5,6.406667), inside=true | (-12.4,-21.5,6.406667)→(-14.8,-21.5,6.406667), inside=false | (-14.599999,…) & (-14.605199,…), wall, UNIQUE | CLEAR |
| `x4_y9` (-13.6,-21.1) | 5.91 | `P+hx_5.91_x4_y9` | `P+hx_5.91_x4_y9_rev` | (-14.8,-21.1,5.91)→(-12.4,-21.1,5.91), inside=true | (-12.4,-21.1,5.91)→(-14.8,-21.1,5.91), inside=false | (-14.59875,-21.1,5.91) & (-14.599999,…), wall, UNIQUE | CLEAR |
| `x4_y9` | 6.406667 | `P+hx_6.41_x4_y9` | `P+hx_6.41_x4_y9_rev` | (-14.8,-21.1,6.406667)→(-12.4,-21.1,6.406667), inside=true | (-12.4,-21.1,6.406667)→(-14.8,-21.1,6.406667), inside=false | (-14.599999,…) & (-14.605199,…), wall, UNIQUE | CLEAR |
| `x4_y10` (-13.6,-20.7) | 5.91 | `P+hx_5.91_x4_y10` | `P+hx_5.91_x4_y10_rev` | (-14.8,-20.7,5.91)→(-12.4,-20.7,5.91), inside=true | (-12.4,-20.7,5.91)→(-14.8,-20.7,5.91), inside=false | (-14.59875,-20.699999,5.91) & (-14.599999,…), wall, UNIQUE | CLEAR |
| `x4_y10` | 6.406667 | `P+hx_6.41_x4_y10` | `P+hx_6.41_x4_y10_rev` | (-14.8,-20.7,6.406667)→(-12.4,-20.7,6.406667), inside=true | (-12.4,-20.7,6.406667)→(-14.8,-20.7,6.406667), inside=false | (-14.599999,…) & (-14.605199,…), wall, UNIQUE | CLEAR |
| `x4_y11` (-13.6,-20.3) | 5.91 | `P+hx_5.91_x4_y11` | `P+hx_5.91_x4_y11_rev` | (-14.8,-20.3,5.91)→(-12.4,-20.3,5.91), inside=true | (-12.4,-20.3,5.91)→(-14.8,-20.3,5.91), inside=false | (-14.59875,-20.299999,5.91) & (-14.599999,…), wall, UNIQUE | CLEAR |
| `x4_y11` | 6.406667 | `P+hx_6.41_x4_y11` | `P+hx_6.41_x4_y11_rev` | (-14.8,-20.3,6.406667)→(-12.4,-20.3,6.406667), inside=true | (-12.4,-20.3,6.406667)→(-14.8,-20.3,6.406667), inside=false | (-14.599999,…) & (-14.605199,…), wall, UNIQUE | CLEAR |

### 2.3 未解决 AABB 重叠 cell：`x5_y7`、`x5_y12`

- `x5_y7`（center (-13.2,-21.9)）：最终 `UNKNOWN`，cause `HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE`；horizontal 8 条 query 全部 `KNOWN_CLEAR_AT_TESTED_QUERY`（0 hit）。触发原因：targeted 已确认对象 `StaticMeshActor_996_SM_0`（id `8507081312699341940`，bbox `x[-13.23781,-13.02219], y[-21.883588,-20.075675], z[5.8,5.905481]`）的 AABB 与 cell 方格 `x[-13.4,-13.0], y[-22.1,-21.7]` 重叠。
- `x5_y12`（center (-13.2,-19.9)）：最终 `UNKNOWN`，同一 cause；horizontal 8 条 query 全部 clear，AABB 与 cell 方格 `x[-13.4,-13.0], y[-20.1,-19.7]` 重叠。
- 两个 cell 的 `bbox_overlap_confirmed_object_ids` 均为 `['8507081312699341940']`；保守规则未放宽，保持 UNKNOWN。

### 2.4 反向射线机制与 Occupancy 前后对比

- 主采集真实 query 总数 7959；反向重试 query **271** 条（`horizontal_cross_section_reverse_origin_retry`），覆盖 94 个 cell；反向 query error 0。
- 其中 64 条反向 query 自身仍 `origin_inside_geometry=true`，按现有逻辑不替换原 query、保持 fail-closed UNKNOWN。
- 全量核对：所有由 `UNKNOWN` 变为 `KNOWN_CLEAR_AT_TESTED_QUERY` 的 30 个 cell 均有真实有效测量支持（不存在“缺少有效测量却被清空”的 cell；不存在 final CLEAR 且仍有 `origin_inside_geometry` 水平记录的 cell）。
- 修复前基线（WP3-B 运行 `artifacts/cap-sim-loop-12-wp3-b-phase2-r2/run-20261219T075926Z-live-integration-final/graph/live_occupancy.json`）：
  - 36×50（1800 cells），ego exclusion 后：CLEAR 1429 / OBSTACLE 121 / UNKNOWN 250。
- 本次运行（37×50，1850 cells，ego exclusion 后）：CLEAR 1509 / OBSTACLE 123 / UNKNOWN 218；ego exclusion 前原始：CLEAR 1461 / OBSTACLE 123 / UNKNOWN 266（48 个 ego footprint cells 按既有规则标记 `EGO_FOOTPRINT_EXCLUDED`）。
- 对既有 1800 个 cell 的一致对比：`UNKNOWN→CLEAR` 30 个（含 `x4_y7..x4_y11`），`UNKNOWN→KNOWN_OBSTACLE` 2 个（`x2_y34`、`x3_y34`，反向射线实测）；新增东侧 `ix=36` 50 个 cell 全部 CLEAR。其余既有 cell 状态未变。
- 更新后完整 UNKNOWN 分布（218）：

| cause | count |
|---|---:|
| `HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED` | 91 |
| `DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE` | 84 |
| `HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE` | 14 |
| `QUERY_ORIGIN_INSIDE_GEOMETRY` | 13 |
| `GROUND_EVIDENCE_INVALID:UNATTRIBUTED_GROUND_HIT` | 13 |
| `GROUND_EVIDENCE_INVALID:QUERY_ORIGIN_INSIDE_GEOMETRY` | 3 |

> 说明：未声称 250 个 UNKNOWN 应全部消失；本次仍有 218 个 UNKNOWN（另有 48 个 ego-excluded cell 的重复 evidence 记录保留在原始 `cell_evidence` 列表中，按 cell 去重后统计）。逐 cell 列表与原因见 `live_occupancy.json`、`raw_capture_00_cells.json`、`validation_summary.json`。

---

## 3. B. Live Boundary 验证

文件：`graph/live_boundary_evidence.json`（真实传感器 layer：`CARLA world.cast_ray`；注册层：descriptor polygon/paint 语义）。

- 注册 polygon：`[[-4.0,-19.89], [-14.4,-19.89], [-14.4,-22.39], [-4.0,-22.39]]`
- 注册 entry：`[-4.0,-17.74]`；选中的 entrance edge：`edge_3`（`entry_edge_index=3`，edge midpoint `[-4.0,-21.14]`），`entry_status=ENTRY_OPEN`
- 测量条件：`floor_z=5.8`，probe_distance=1.5 m，heights=[0.3,1.0] m，frame=1785965，timestamp=`2026-12-19T09:29:09.014935+00:00`，真实 world.cast_ray 横向 probes

| edge | role | segment | len (m) | samples | probes | full support | ratio | max unsupported run (m) | query failures | edge status | semantics |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| `edge_0` | SIDE | (-4,-19.89)→(-14.4,-19.89) | 10.4 | 52 | 104 | 5 | 0.096154 | 6.6 | 0 | `BOUNDARY_UNVERIFIED` | `MARKED_BOUNDARY` / `MARKED_NOT_COLLISION` |
| `edge_1` | REAR | (-14.4,-19.89)→(-14.4,-22.39) | 2.5 | 13 | 26 | 13 | 1.000000 | 0.0 | 0 | `BOUNDARY_VERIFIED` | `PHYSICAL_BOUNDARY` / `PHYSICAL_SUPPORT_VERIFIED`（source: CARLA world.cast_ray） |
| `edge_2` | SIDE | (-14.4,-22.39)→(-4,-22.39) | 10.4 | 52 | 104 | 0 | 0.000000 | 10.4 | 0 | `BOUNDARY_UNVERIFIED` | `MARKED_BOUNDARY` / `MARKED_NOT_COLLISION` |
| `edge_3` | ENTRY | (-4,-22.39)→(-4,-19.89) | 2.5 | 13 | 26 | 0 | 0.000000 | 2.5 | 0 | `ENTRY_OPEN` | `OPEN_BOUNDARY` / `ENTRY_OPEN_WITH_MEASURED_ENTRY` |

- 整体：`boundary_verification.status = BOUNDARY_UNVERIFIED`，`verified=false`，`entry_status=ENTRY_OPEN`；reasons：`edge_0:NO_COMPLETE_PHYSICAL_SUPPORT:full=0.096`、`edge_0:UNSUPPORTED_BOUNDARY_RUN:6.600m`、`edge_2:NO_COMPLETE_PHYSICAL_SUPPORT:full=0.000`、`edge_2:UNSUPPORTED_BOUNDARY_RUN:10.400m`。
- 语义与证据规则核对：
  - `descriptor_boundary_verified=true`（legacy descriptor）**没有**被当作 live evidence；最终仍为 `BOUNDARY_UNVERIFIED`，原因为 live 验证未通过。
  - `MARKED_BOUNDARY`（`edge_0`、`edge_2`）未升级为 `PHYSICAL_BOUNDARY`；仅 `edge_1` 因真实 `world.cast_ray` 物理支撑为 `PHYSICAL_BOUNDARY`。
  - 每条语义记录均带 `evidence_refs`（descriptor + `boundary_verification:edge_X`）、`source_kind`、`frame`、`observation_id`、`timestamp_utc`。
  - 缺失证据分支保持 `UNVERIFIED`（本次 floor_z 可用，走实际验证分支）。
  - 总体验证仍需 live 物理支撑与 descriptor flag 同时满足（本次 live 未通过，故 fail-closed）。

---

## 4. C. WP2-R2 集成结果

- 输入：`graph/live_scene_geometry_input.json`（由 reobserve 真实采集生成，frame 1785965）
  - `adapter_status = READY_FOR_WP2_R2_LIVE_PLANNING`
  - occupancy（真实 ray 网格来源）：`OCCUPIED`；`KNOWN_CLEAR_AT_TESTED_QUERY=1509, KNOWN_OBSTACLE=123, UNKNOWN=218`
  - `obstacle_point_count=217`（由 KNOWN_OBSTACLE cell 角点采样得到，明确不是完整 occupancy grid）
  - `boundary_status = BOUNDARY_UNVERIFIED`，`boundary_verified=false`，并附带完整 `live_boundary_evidence`（含逐边证据）
  - live ego：`actor_id=484, frame_id=1785965, x=-4.200021, y=-11.70131, z=5.784849, yaw_deg=-90.000114`
- `graph/live_wp2_r2_result.json`：
  - `status = UNKNOWN`，`decision = SAFE_STOP`，`termination_reason = evidence_not_live_eligible`
  - `planner_invoked = true`，`discovery_entrypoint = vln.carla.forward_staging_discovery.discover_forward_staging_pose`
  - `candidate_count = 0`，`evaluated_candidate_count = 0`，`execution_ready = false`，`kernel_authorization = ABSENT_BY_DESIGN`
  - Forward evidence：`valid=false`，reason `evidence_expired`（age `1484822.79 s > max_age_s 1800.0`）
  - Reverse profile：`qualification_status=REVERSE_QUALIFIED`，`freshness_status=STALE`，`live_eligible=false`，`profile_passed_to_discovery=false`，reasons `reverse_evidence_stale:66582.3s>1800.0s`, `reverse_profile_not_live_qualified`
  - 未修改 freshness 要求或 steering 阈值；因既有 freshness gate 阻断，candidate evaluation 未触发（0 个候选）。
- 输入 digest（实际字段，未虚构单一字段）：
  - `occupancy_grid_sha256 = f4676c6f9b1a786a18f6758315ba3855bcfee6d547b94794ee5ffd83033f0a74`
  - `grid_sha256 = f4676c6f9b1a786a18f6758315ba3855bcfee6d547b94794ee5ffd83033f0a74`
  - `obstacle_geometry_sha256 = 367df2f369b15e8ca1603c14ef7994f15d0701cefed33d2d676ed5896663de85`
  - `scene_id/scene_revision = Carla/Maps/UndergroundCarPark:ab03-scene-20261219T092605Z-f1785715`
  - 注：结果文件中没有名为 `planner_input_digest` 的单一字段；以上为现有接口实际输出的 digest 字段，`input_lineage` 中记录 pose/obstacle/target lineage。
- 更新后的几何（37×50、218 UNKNOWN、边界状态 `BOUNDARY_UNVERIFIED`）已实际传递到 WP2-R2 输入并在其结果 `live_scene_input` / `input_lineage` 中一致回显；成功感知不等于泊车就绪。

---

## 5. 真实测量与派生信息标注

- **真实 CARLA 测量**：`world.cast_ray` 全部 occupancy 查询（主采集 7959 条 query 记录含 origin/endpoint/hits/label/attribution）、边界逐 probe cast_ray、`live_scene_snapshot.json` 的 actor/静态对象世界包围盒、2 张真实 ego RGB 帧、2 张真实 targeted observation 帧、ego/parked actor transform。
- **注册/描述符几何**：bay03 polygon、entry_xy、paint 语义描述、target profile；不是测量结果。
- **派生计算**：37×50 网格由 polygon + margin/resolution 生成；`obstacle_point_count=217` 由 KNOWN_OBSTACLE 网格角点派生；边界 support 比例、max unsupported run、语义分类均由真实 probes 计算；UNKNOWN 分布由去重 cell 状态统计。

相关 actor/对象：
- ego actor `484`（真实车辆，静止）final pose 与初始 pose 差约 `2e-5 m`，speed 0；
- parked obstacle actor `485` `vehicle.dodge.charger`（`bay11`），world location `[-9.50131,-16.139978,5.784849]`；
- 墙体 `StaticMeshActor_995_SM_0` id `16101461990608346881`（导致原水平 ray origin inside）；
- 静态对象 `StaticMeshActor_996_SM_0` id `8507081312699341940`（导致 `x5_y7`/`x5_y12` AABB 重叠 UNKNOWN）。

---

## 6. Service 与 Actor 清理状态

- 运行前（`service_state_pre.json` 的时间/场景字段 + `service_state_verified.json`）：
  - CARLA 监听 `127.0.0.1:2000`，map `Carla/Maps/UndergroundCarPark`，frame 0，actors 0，synchronous 模式；PID `16644`（进程自 Dec 13 运行，未重启）
  - Taichu `127.0.0.1:8100/health` 正常，model `ZDTaichu5.0-9B`；PID `17261`（未重启）
  - Kernel host binary 存在（`/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host`），但无 `kernel_host` 进程；端口 8080 是 open-webui，不是 Kernel。
- 运行后：
  - CARLA 仍为同 map/frame 0/actors **0**，WorldSettings 与运行前相同；CARLA PID 16644、Taichu PID 17261 不变；无 `kernel_host` 运行。
  - `result.json.cleanup = {destroy_errors: [], leftover_vln_actors: 0}`；实际读取 `world.get_actors()` 为 0。
- 备注：`run_stderr.log` 有三条 CARLA 客户端 teardown 错误日志：`failed to destroy actor 497`（targeted observation 临时 bind camera）、`484`（ego）、`485`（parked obstacle）；但 Python cleanup 报告无 destroy error、leftover=0，且运行后独立只读检查世界 actors=0。该 stderr 现象如实记录为偏差/备注，不隐瞒。
- `run_mode = production_execution`（脚本默认值）：包装器未传 `--run-mode development_planning`，运行内启动了一个临时 planner bridge（`127.0.0.1:56047`）并在 finally 正常停止；`--live-integration-only` 在进入 Kernel 之前返回，未创建 Kernel Session/Permit/HMAC、未调用 `parking.move`、未授权/执行车辆运动（`result.session={}`）。

---

## 7. 验证准则对照

| # | 准则 | 结果 | 依据 |
|---:|---|---|---|
| 1 | 实际 37×50 网格与正确空间覆盖 | PASS | nx=37, ny=50, origin(-15.2,-24.7), res 0.4, coverage [-15.4,-0.6,-24.9,-4.9], east col ix=36 present |
| 2 | 真实 CARLA 中反向射线正确执行 | PASS | 271 reverse queries, 0 error, 94 cells, 64 still-origin-inside fail-closed |
| 3 | 每个恢复 cell 有实际测量支持 | PASS | 30 recovered cells verified; no cleared cell retains origin-inside record; historical 5 all have real reverse hits |
| 4 | 未解决重叠保持 UNKNOWN | PASS | x5_y7, x5_y12 + 14 total CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE remain UNKNOWN |
| 5 | live boundary 替代 legacy-only 状态 | PASS | descriptor true → effective BOUNDARY_UNVERIFIED; live_boundary_evidence.json written |
| 6 | 逐边语义可追溯证据 | PASS | 4 edges with probes/refs/source_kind/frame/timestamp; edge_1 PHYSICAL, sides MARKED, entry OPEN |
| 7 | 更新几何进入 WP2-R2 | PASS | wp2 result live_scene_input has 37×50 counts/218 unknown/BOUNDARY_UNVERIFIED/digests |
| 8 | 未修改安全/occupancy/boundary 阈值 | PASS | 无既有跟踪文件改动；仅新增验证 wrapper |
| 9 | 无车辆运动、无 Kernel 授权 | PASS (with note) | 无 session/permit/HMAC/parking.move; ego pose 不变; 但默认 run mode 启动并停止了临时 planner bridge（非 Kernel） |
| 10 | 临时 Actor 清理 | PASS (with note) | cleanup leftover 0；post world actors 0；stderr 有 3 条 teardown destroy error 日志 |

---

## 8. 偏差与备注

1. 运行未显式指定 `--run-mode development_planning`，采用脚本默认 `production_execution`；`--live-integration-only` 仍按设计在 Kernel 前退出，但启动了临时 planner bridge（已停止）。未创建 Kernel Session/Permit/HMAC，未授权或执行运动。
2. 临时 Taichu planner bridge 仅用于本轮 live 推理路径，不属于既有 CARLA/Taichu 服务重启；既有服务 PID 未变化。
3. reobserve capture（`raw_capture_01`）与主 capture（`raw_capture_00`）的 1850 cell 状态完全一致；`live_scene_geometry_input` 使用 reobserve 采集（frame 1785965）。
4. 3 条 teardown actor destroy stderr 日志与最终 0 actor 状态并存，已如实记录。
5. `x2_y34`/`x3_y34` 由 UNKNOWN 变为 KNOWN_OBSTACLE（反向射线实测支持），属于本轮真实 Occupancy 状态变化之一。
6. 本轮是只读感知/几何集成验证；Forward/Reverse 证据 STALE 导致 WP2-R2 `SAFE_STOP` 为预期行为，不代表泊车能力变化。
