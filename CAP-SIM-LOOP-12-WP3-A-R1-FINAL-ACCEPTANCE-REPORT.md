# CAP-SIM-LOOP-12-WP3-A-R1 — Live Ego 场景恢复最终验收报告

- 任务：CAP-SIM-LOOP-12-WP3-A-R1（Live Ego Scene Recovery & Evidence Completion）
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-learn-04-trajectory-to-skill` / `62864eb7efc9ca3eb457d41a0916817017bab1f5`
- 最终有效运行：`artifacts/cap-sim-loop-12-wp3-a/run-20261219T044556Z-live-ego/`
- 报告性质：实施完成与最终验收报告。全部数值/哈希来自实际执行命令与已归档文件；本报告不冒充独立评审，独立验证仍需另行进行。
- 生成时间（UTC）：2026-12-19

---

## 1. 最终结论摘要

**结论：PASS_WITH_NOTES**

WP3-A 原先唯一核心缺口（CARLA 当前 world 无 live ego actor）已按用户明确授权恢复并完成真实证据采集，采用清理方式 A（销毁本次创建的全部 actor 并精确恢复原 WorldSettings）。

| 维度 | 结果 |
|---|---|
| 场景恢复执行 | 成功（静止 ego spawn + 4 路真实 RGB 传感器采集，无驱动位移） |
| live ego state / bbox / footprint | 已取得（`ACTOR 436`，live 读取，非常量替代） |
| sensor measurements | 4 路真实 `sensor.camera.rgb` 帧，PNG/尺寸/帧号/时间戳/hash 已验证 |
| 29 点障碍探针 | 原始 35 点，其中 6 个为 live ego 自命中已隔离；剩余 29 点与历史基线逐值一致 |
| WP2-R2 几何输入兼容性 | `geometry_input_compatible = true` |
| WP3-A completion criteria | 1–11 全部 `true` |
| 完成状态 | `COMPLETE_WITH_SNAPSHOT_PARTIAL_CARLA_SPECTATOR` |
| 仍存在 blocker | `HISTORICAL_LOOP11_CALIBRATION_IS_NOT_FRESH_LIVE_EVIDENCE` |
| `live_restaging_input_ready` | `false` |
| 清理方式 A | 成功：`leftover_vln_actor_count=0`，settings 恢复一致，非内建 actor 为 0 |

保留项（不阻断 WP3-A 证据补齐，但阻断 live restaging）：

1. LOOP-11-05 reverse calibration 为 `REVERSE_QUALIFIED` 但已 `STALE`（age ≈ 49482.8 s > TTL 1800 s），本轮按边界未重做校准。
2. `target_boundary = BOUNDARY_UNVERIFIED`（仅 REAR 边 `BOUNDARY_VERIFIED`，两条 SIDE 未验证，ENTRY_OPEN）。
3. 道路拓扑为空（`topology_segment_count=0`，`landmark_count=0`），保持 `PARTIAL/UNKNOWN` 语义。
4. CARLA 内置 `spectator` actor 的 bbox 为负导致 scene snapshot `overall=PARTIAL`；该错误被保留并单独标注，不冒充 COMPLETE。
5. 新探针的 6 个 live ego 自命中点通过 live ego bbox 包络（±0.05 m）分类排除；原始 35 点完整保留在同一 `geometry_probe.json` 中，可复核。

---

## 2. 授权与边界执行情况

- 用户授权原话：`授权执行场景恢复，清理方式A`
- 授权记录：`scene_recovery.json.authorization`
- 已执行：spawn 1 台静止 ego、spawn 碰撞传感器、40 个自由 tick + 10 个仅 `brake=1.0` tick、4 路相机采集（含 tick）、既有只读采集与 WP3-A compose、清理方式 A。

严格未执行：

- 未修改 `Agent-Kernel/`
- 未创建生产 Session / Permit / HMAC
- 未调用 `parking.move`
- 未调用 Taichu
- 未执行 Restaging / Entry
- 未重做 LOOP-11 Reverse Calibration
- 未修改 WP2-R2 已验收规划算法
- 未执行车辆驱动控制（`commanded_vehicle_motion=false`，仅静止制动）
- 未执行 `git reset/clean/stash/restore`、未 commit、未 push
- 未删除或覆盖任何历史 evidence（历史两个 readonly run 哈希复核未变）

---

## 3. 执行时间线与运行目录

| 运行目录 | 结果 | 说明 |
|---|---|---|
| `run-20261219T044258Z-live-ego` | FAILED（已清理） | snapshot 前校验误把首次 tick 后出现的 15 个 `traffic.traffic_light` + 1 个 `spectator` 当成意外 actor；中止前未写 snapshot |
| `run-20261219T044358Z-live-ego` | FAILED（已清理） | 以 subprocess 方式连接 CARLA 的 snapshot 脚本看到了独立的 frame-0 空 world（ego 缺失，rc=2） |
| `run-20261219T044444Z-live-ego` | 采集成功但被替代（已清理） | 成功取得 live ego/sensor/snapshot；探针原始 35 点未做 ego 自命中过滤，因此重跑修正 |
| `run-20261219T044556Z-live-ego` | **最终有效运行** | 修正后完整采集；29 点静态障碍；全部哈希校验通过 |

上述 4 次运行均执行了清理方式 A：

- `leftover_vln_actor_count = 0`
- `settings_match_initial = true`
- 第 2–4 次 `non_builtin_actors_match_initial = true`

最终运行后独立只读复查 CARLA：

```json
{
  "map": "Carla/Maps/UndergroundCarPark",
  "frame": 0,
  "actors": 0,
  "settings": {"sync": true, "dt": 0.05, "no_render": false}
}
```

---

## 4. 场景恢复执行细节（最终运行）

### 4.1 Spawn 前只读 clearance 预检

来源：`scene_recovery.json.pre_spawn_check`，调用生产
`vln.carla.reverse_calibration_execution.analyze_static_test_area`：

- spawn 位姿：`x=-4.2, y=-11.7, z=6.7, yaw=-90.0`
- 位姿来源：`configs/cap12_w7_yaw90_scenario.json` +
  `configs/cap15_05_06_01a_w7_bay03_intent_consistent.json` +
  LOOP-11 `DEFAULT_SPAWN`
- `swept_area_clear = true`
- `obstacle_clear = true`
- `boundary_clear = true`
- `dynamic_clear = true`
- `floor_supported = true`，`floor_hits/floor_samples = 253/253`，`floor_z = 5.8`
- `min_body_band_clearance_m = 1.372382`
- 读取的预检快照：3372 个静态环境对象、0 动态对象

### 4.2 Ego spawn 与 settle

- 入口：`scripts/carla_parking_nav.py::Session.spawn_vehicle`（LOOP-11 同一路径）
- blueprint / role：`vehicle.dodge.charger` / `vln_loop12_wp3a_ego`
- actor id：`436`
- spawn pose（首 tick 后读取）：`(-4.2, -11.7, 6.685711)`, yaw `-90.0`
- settle 流程：40 个自由 tick + 10 个 `VehicleControl(throttle=0, brake=1.0, steer=0, reverse=False)` tick
- settle 后位姿：`(-4.200021, -11.701310, 5.784849)`，`pitch=0.205444°`, `yaw=-90.000114°`, `roll=0.003557°`
- 相对请求位姿：水平 `0.00131 m`，yaw `-0.000114°`，垂直落位 `-0.915151 m`（重力落位）
- 总水平位移/漂移：后传感器采集阶段 `drift_from_settled_m = 0.0`
- 碰撞传感器 `sensor.other.collision`（role `vln_loop12_wp3a_collision`）：碰撞事件 `0`

---

## 5. Live Ego Evidence

来源：`evidence.json.ego` 与 `snapshot/scene_snapshot.json.ego_state`

| 字段 | 值 |
|---|---|
| `available` | `true` |
| `actor_id` | `436` |
| `role_name` | `vln_loop12_wp3a_ego` |
| `type_id` | `vehicle.dodge.charger` |
| `world_location_m` | `[-4.200021, -11.701310, 5.784849]` |
| `world_rotation_deg` | `[pitch 0.205444, yaw -90.000114, roll 0.003557]` |
| `linear_velocity_mps` | `[0.0, 0.0, 0.0]` |
| `angular_velocity_deg_s` | `[0.0, 0.0, 0.0]` |
| `acceleration_mps2` | `[0.0, 0.0, 0.0]` |
| `speed_mps` | `0.0` |
| `bounding_box_status` | `COMPLETE` |
| `bounding_box.center_m` | `[-4.200069, -11.697807, 6.547650]` |
| `bounding_box.half_extent_m` | `[2.503022, 0.940476, 0.770157]` |
| `bounding_box.x_span_m` | `[-5.140597, -3.259540]` |
| `bounding_box.y_span_m` | `[-14.203576, -9.192038]` |
| `bounding_box.z_span_m` | `[5.768465, 7.326835]` |
| `dimensions_m` | `length 5.006043, width 1.880952, height 1.540314` |
| `ground_footprint_xy_m` | 6 点多边形（见 `evidence.json`） |
| `frame` | `1784429`（snapshot 采集时刻） |
| `errors` | `[]` |

与生产注册 footprint（5.006 m × 1.88 m，half extent 2.503 / 0.94）
一致；live bbox 与注册常量分别记录，未互相冒充。

---

## 6. Sensor Evidence

来源：`sensor_evidence.json` 与 `evidence.json.sensors`

### 6.1 Sensor actors（4 路 `sensor.camera.rgb`，parent=436）

| sensor id | role_name | 相对 ego 安装位姿 | 尺寸 / fov |
|---:|---|---|---|
| 438 | `vln_loop12_wp3a_front` | `(0.1, 0.0, 1.55)`, pitch `-8°`, yaw `0°` | 960×540, fov 100 |
| 439 | `vln_loop12_wp3a_front_left` | `(0.1, 0.0, 1.55)`, pitch `-8°`, yaw `-32°` | 960×540, fov 100 |
| 440 | `vln_loop12_wp3a_front_right` | `(0.1, 0.0, 1.55)`, pitch `-8°`, yaw `32°` | 960×540, fov 100 |
| 441 | `vln_loop12_wp3a_high_oblique` | `(-0.6, 0.0, 2.35)`, pitch `-24°`, yaw `0°` | 960×540, fov 100 |

挂载规范复用 `scripts/cap15_auto_skill_demo01a_scene_bootstrap.py::VIEW_SPECS`；
`evidence.json.sensors.status = ARCHIVED_LIVE_SENSOR_EVIDENCE_AVAILABLE`，
4/4 测量文件 `file_verified = true`，`sensor_measurement_errors = []`。

### 6.2 Real measurements

| view | 文件 | PNG sha256 (file) | frame_id | sim_frame | timestamp_s | 校验 |
|---|---|---|---|---|---|---|
| front | `observation_views/front.png` | `b2c49a95a8c455a8ea92ddedb4e472d2cf3e4e8699f9375eb483e317715bbdc3` | 1784486 | 1784488 | 16680.671448 | 960×540, PASS |
| front_left | `observation_views/front_left.png` | `bc8b85fc5a3a617ae68bb4a2761f9de47c3a64b640e80b11150b3882c9e8479d` | 1784491 | 1784493 | 16680.921448 | 960×540, PASS |
| front_right | `observation_views/front_right.png` | `f68784a78548ace910121874e8da4b4181ca31fc6208d4f406a39711c0d0f3cb` | 1784496 | 1784498 | 16681.171448 | 960×540, PASS |
| high_oblique | `observation_views/high_oblique.png` | `2fa2aadb396906d444d305722b93e0d4e5cfd8610a8cecb6c8dc280d4cd9bc79` | 1784501 | 1784503 | 16681.421448 | 960×540, PASS |

每帧同时记录真实 `camera_world_transform`、`relative_transform`、传感器
actor id / role、RGB sha256、PNG 字节数与 bytes sha256。`depth` 未 spawn、
未用于任何 metric clearance（`depth_used_for_metric_clearance=false`）。

---

## 7. 几何证据与自命中隔离

### 7.1 障碍探针

来源：`geometry_probe.json`（in-process `probe_carpark_geometry` 函数，在持有
live ego 的同一 world 上执行）与 `evidence.json.obstacles.probe_points`

- 原始探针点：35（`raw_obstacle_point_count = 35`）
- live ego 自命中：6 点（`live_ego_self_hit_count = 6`）
  - `(-5.0,-13.9), (-4.5,-14.2), (-4.5,-14.1), (-4.0,-14.2), (-4.0,-14.1), (-3.5,-14.0)`
  - 判定：落在 live ego world bbox XY 包络 `x∈[-5.140597,-3.259540]`、
    `y∈[-14.203576,-9.192038]` 外扩 0.05 m 内，为 live ego 车身自命中
- 静态环境障碍点：**29**（`obstacle_point_count = 29`）
- 与基线 29 点（`run-20261219T025443Z-readonly/geometry_probe.json`）逐值一致
- 过滤后障碍几何 canonical sha256：
  `11a2ebeaa75c721a870604534d6523e3001c303b2e892f0cbb6136967072f1fa`
- 原始 35 点保留在 `geometry_probe.json`，未被篡改；分类规则和点表记录在
  `evidence.json.obstacles.probe_points.live_ego_self_hit_filter`

### 7.2 目标、地板、边界

- 目标：`bay03 / park_slot`；`bay_polygon`、`footprint`、`reference_xy`、
  `reference_heading_rad`、`entry_xy`、`region`、`tolerances` 与 LOOP-09 注册
  目标逐字段匹配（9/9）
- 目标障碍点数：29
- 实测地板：`measured_floor_z_m = 5.80125`（7 探针命中）
- 边界（真实射线）：`BOUNDARY_UNVERIFIED`
  - REAR：`BOUNDARY_VERIFIED`（full fraction 1.0）
  - SIDE（2 条）：`BOUNDARY_UNVERIFIED`（full fraction 0.057692 / 0.0）
  - ENTRY：`ENTRY_OPEN`

### 7.3 静态/动态场景

- 静态 `static_obstacles`：3387 条 = 3372 个 live 环境对象 + 15 个 CARLA
  `traffic.traffic_light` actor
- 动态：`non_spectator_dynamic_obstacle_count = 0`；
  `spectator_dynamic_obstacle_count = 1`（CARLA 内置 spectator，bbox 为负，
  geometry UNKNOWN，保留为 UNKNOWN 状态）
- 道路拓扑：0 段 / 0 landmark / 28 spawn points，保持 PARTIAL/UNKNOWN

### 7.4 Snapshot 状态说明

`snapshot/collection_status`：

- `overall = PARTIAL`
- `sections`: ego COMPLETE、actors PARTIAL、static_objects COMPLETE、
  road_topology COMPLETE、geometry PARTIAL、occupancy UNKNOWN
- 唯一 error：`actor actor:1 geometry UNKNOWN: bounding_box: ValueError: bounding-box extent is negative`
  （CARLA 内置 `spectator`，非场景障碍；生产 `analyze_static_test_area` 同样
  显式排除此类 spectator）
- **未将 PARTIAL 改写为 COMPLETE**；`capture_completeness.warnings` 保留说明
  `SCENE_SNAPSHOT_COLLECTION_OVERALL=PARTIAL: only CARLA internal spectator actor geometry is UNKNOWN (non-scene actor)`

---

## 8. WP2-R2 兼容性与 WP3-A 完成度

来源：`evidence.json.wp2_r2_input_compatibility`、`planner_geometry_input.json`、
`capture_completeness.json`

| 字段 | 值 |
|---|---|
| `geometry_input_compatible` | `true` |
| `live_ego_input_available` | `true` |
| `sensor_measurement_evidence_available` | `true` |
| `planner_geometry_compatible` | `true` |
| `live_restaging_input_ready` | `false` |
| `live_restaging_blockers` | `["HISTORICAL_CALIBRATION_STALE_NOT_LIVE_EVIDENCE"]` |
| calibration status | `REVERSE_QUALIFIED` / `STALE` / `live_eligible=false`（age≈49482.8s > 1800s） |

`planner_geometry_input.json`：

- 含 `target`、`obstacle_probe`（raw 35，排除 live ego 自命中 6，有效 29，
  `obstacle_points_source = ...:live_ego_self_hits_excluded`）
- 含非空 `live_ego_state`（actor 436 完整 transform/velocity/bbox/footprint）
- `frame_id = 1784507`

`capture_completeness.json`：

- `overall_status = COMPLETE_WITH_SNAPSHOT_PARTIAL_CARLA_SPECTATOR`
- `blockers = ["HISTORICAL_LOOP11_CALIBRATION_IS_NOT_FRESH_LIVE_EVIDENCE"]`
- `completion_criteria`：`1_real_ego_state=true`、`2_target_geometry=true`、
  `3_road_geometry=true`、`4_obstacle_geometry=true`、
  `5_obstacle_probe_points=true`、
  `6_loop09_29_point_geometry_resolved_by_fresh_probe=true`、
  `7_coordinate_frames=true`、`8_timestamps_and_identity=true`、
  `9_independent_non_overwriting_evidence=true`、
  `10_wp2_r2_input_compatibility_checked=true`、
  `11_no_vehicle_motion_or_production_authorization=true`

---

## 9. 证据完整性与清理验证

### 9.1 关键文件哈希（最终运行）

| 文件 | 字节 | sha256 |
|---|---:|---|
| `evidence.json` | 613641 | `4fb24aec6b46092ac939b7eb486f3d4c996cbabe9f9c1b57b41fb501e1fe5965` |
| `capture_completeness.json` | 1879 | `a43a7242cca1ffb6654545df0a7a00a163f7b1e63fdefe337428c2c7c6a42930` |
| `planner_input_compatibility.json` | 4493 | `7827e7463110688240a5733b263ef53681ab42f63eea05967096c0a9c84f518d` |
| `planner_geometry_input.json` | 5332 | `5f85da177bdb8c7a10a27716d455bdde6cde059680168a5d04f76b3a10734a96` |
| `geometry_probe.json` | 17523 | `472cee64744e75e27aa4ba6829ad81030fed57d07f22c5cd0456259cff946012` |
| `scene_recovery.json` | 10540 | `6d705b3979976f89af5b103208ab9034071aae7dc937c8549543f16fc7ed1adc` |
| `sensor_evidence.json` | 12583 | `09efe24e89074f7a2f3f18c3665251be9e45c0bb7748ba637e1b7a3d7791fa98` |
| `vehicle_configuration.json` | 5734 | `4f771d24548f8cf7433c3c348e1203e8d9dfae7593326f9f94d2776703b4fefb` |
| `cleanup_result.json` | 2600 | `77532dfeda429fe11bb79fb5e554978c90913fff6f99ec6db7ebfff7383b0fb9` |
| `manifest.json` | 2590 | `c7aa8949313be2978ce49598c561b402266f28336c3af4506e7a432d9521f44f` |
| `recovery_manifest.json` | 2838 | `39e022220d23c6a68e491e13166775f7253099f4502b5dac50ea79e1523c0ca5` |
| `snapshot/scene_snapshot.json` | 4441542 | `c7760e74b1e14229125c725d2a31e5d9c0b531486f851144a747f7111b4aa787` |
| `snapshot/collection_summary.json` | 3599 | `637d316cef7aa36fa7816b6fdb9ccadb0bce4e32d79b644015773aaac66555d6` |
| `snapshot/planning_handoff.json` | 2196803 | `7cc24928f40e9f6285b0b2fd54b0ddc890f0956455fdb5808565ac0decdd6c98` |
| `snapshot/run_manifest.json` | 548 | `bd1c941e2fff62d4a47cdebd715b6178bae8120d0fa1b4aa728fc7f368dc48d5` |
| `target_boundary_verification.json` | 98374 | `d5edbc0425cb7ff6a125ae574761fb450b1b232a8bd972975d402000fb3019e1` |

### 9.2 哈希校验结果

- `manifest.json`：17 项全部匹配（sha256 + bytes）
- `recovery_manifest.json`：19 项全部匹配（sha256 + bytes）
- 4 个 PNG：960×540 头部校验通过，`file_sha256` 与 `sensor_evidence.json` 一致
- 历史基线 run `run-20261219T025249Z-readonly`、`run-20261219T025443Z-readonly`：
  manifest 全部哈希复核未变
- 汇总哈希校验：`recovery_manifest.json` 覆盖 snapshot、sensor、recovery、
  cleanup、WP3-A manifest 等全部最终文件

### 9.3 清理方式 A 复核

来源：`cleanup_result.json`

- `success = true`，`errors = []`
- `destroy_errors = []`
- `spawned_actor_ids = [436]`（ego；传感器/碰撞传感器已先行停止并销毁）
- `leftover_vln_actor_count = 0`
- `settings_match_initial = true`
- `non_builtin_actors_match_initial = true`
- 剩余 16 个 actor 均为 CARLA 内建：15 个 `traffic.traffic_light` + 1 个
  `spectator`（非本次创建）
- 最终运行后独立只读连接看到 `frame=0, actors=0`，与原世界一致

---

## 10. 代码变更

| 文件 | 状态 | 说明 |
|---|---|---|
| `scripts/cap_sim_loop_12_wp3_a_r1_scene_recovery.py` | 新增（未提交） | 授权门控的一次性场景恢复与证据编排：预检、ego/collision/4 RGB 相机挂载、settle、in-process snapshot/probe/compose、清理方式 A、最终 manifest |
| `scripts/cap_sim_loop_12_wp3_a_scene_geometry_capture.py` | 修改（此前未跟踪） | 条件化 live ego/bbox/footprint、sensor archive 哈希校验、动态 spectator 保留、snapshot PARTIAL 说明、live ego 自命中过滤（raw 35 → static 29）、WP2-R2 适配器 live ego 输出与动态 blockers |

未修改 `src/vln/**`、未修改 `Agent-Kernel/**`、未修改 WP2-R2 规划算法。

---

## 11. WP3-B 开始条件评估

- **几何/live ego/sensor 输入**：已具备且可追溯；`geometry_input_compatible=true`，
  `live_ego_input_available=true`，`sensor_measurement_evidence_available=true`。
- **真实 live restaging**：不具备开始条件：
  - `live_restaging_input_ready=false`
  - blocker：`HISTORICAL_CALIBRATION_STALE_NOT_LIVE_EVIDENCE`
  - 另有 `BOUNDARY_UNVERIFIED` 与道路拓扑空的事实保留
- 若 WP3-B 是 live restaging 执行，必须先决策是否刷新反向校准（本轮按边界未做）；
  若 WP3-B 是基于当前场景输入的规划/验证准备，则现阶段输入已满足其几何与
  live state 前置条件。

---

## 12. 最终判定

| 项目 | 判定 |
|---|---|
| 场景恢复（live ego） | PASS |
| live ego state / bbox / footprint | PASS |
| sensor actor + 真实测量 + transforms | PASS |
| 目标/障碍几何与坐标系 | PASS（29 点静态与基线逐值一致） |
| 证据完整性 | PASS（manifest + recovery_manifest 全哈希通过） |
| 清理方式 A | PASS（0 leftover，settings 恢复，非内建 actor=0） |
| WP3-A 完成条件 1–11 | 11/11 true |
| WP3-A overall | `COMPLETE_WITH_SNAPSHOT_PARTIAL_CARLA_SPECTATOR` |
| 遗留 blocker | 历史 LOOP-11 校准 STALE；边界 UNVERIFIED；道路拓扑空；spectator snapshot PARTIAL（非场景 actor） |

**最终结论：CAP-SIM-LOOP-12-WP3-A-R1 场景恢复与 live ego 证据补齐完成，建议验收为 PASS_WITH_NOTES；保留项需在 WP3-B/后续任务中显式携带，不得将 `live_restaging_input_ready` 误判为 true。**
