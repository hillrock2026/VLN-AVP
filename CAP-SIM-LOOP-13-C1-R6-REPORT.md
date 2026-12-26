# CAP-SIM-LOOP-13-C1-R6 执行报告（简洁版）

- 日期：2026-12-22
- 结论：**BLOCKED（开放目标边界证据）**；真实车辆未运动，未创建 Kernel 会话，未进入 Approach/泊车。
- 环境：CARLA 2000（0 actors，settings 已恢复 sync=True/0.05）、《UndergroundCarPark》；Taichu 8100、Kernel 20000 未重启；Git HEAD `62864eb` 不变；Agent-Kernel 未修改。

## 1. 修复了哪个实际阻塞

| 修复 | 文件 | 说明 |
|---|---|---|
| 场景派生区域生产资格（caller 证据门） | `src/vln/carla/live_bay_geometry.py` | `promote_directional_region`：仅在 region `FEASIBLE_CANDIDATE`、无 blockers/unverified、selected region 无 unknown/outside、occupancy 已测且 center/staging 非空时提升 `production_ready`；通用 CAP-15 适配器不再永远 `production_ready=False` |
| 路由绑定的同一规则统一 | `src/vln/carla/scene_route_discovery.py` | `_promote_region` 委托共享 helper，避免两条路径口径分叉 |
| 发现保存 `Path` 未导入 | `src/vln/carla/parking_target_discovery.py` | `ParkingTargetInventory.save()` 真实 NameError 修复（+1 import） |
| 同一快照内发现 + 新鲜度 | `scripts/cap18_03_02_02_route_discovery.py` | `--discover-targets`（在本次 capture 的 model+occupancy 上发现）、`--roi-polygon`、`--static-region-radius-m`、`--inventory/--ego-pose`、brake-hold 静止；发现 occupancy 的 scene id 绑定到 model 的 discovery identity，不放松身份/新鲜度检查 |
| 定向测试 | `tests/vln/test_cap18_03_06_r6_region_promotion.py` | 7 项：证据齐全才提升；UNRESOLVED/blockers/unverified/未测占用/空几何均拒绝；search 诊断不阻断 |

未修改：Agent-Kernel、任何 clearance/heading/steering/sample 阈值、CompletionGate。

## 2. 修复后真实 CARLA 是否复现原问题

- 原 phase3 现象（`live_geometry_not_production_eligible`、`directional_region_status:UNRESOLVED`、0 candidates/eligibility）在 live 路径中**未再作为 0 候选出现**：当前 live route 对真实发现目标 `target:2d3122ee…` 达到 **BOUND**、`validation_ok=true`，生成了 **39** 个 joint candidates，其中 **19** 个几何链 OK。
- 真实复现并前移的新最早阻塞：**边界证据**。REAR 边 `full_support=0.857`、`max_unsupported_run=0.3829 m`，`boundary_verified=false` → slot `MEASURED_UNVERIFIED_BOUNDARY` → Entry geometry `derived_from_measured_geometry_estimated_boundary` → directional region `UNRESOLVED` → 19 个候选 `PENDING_BOUNDARY_VERIFICATION`，0 execution-ready。
- 连接器层面仍有 16 `INFEASIBLE_KNOWN_OBSTACLE`、4 `OUTSIDE_GRID`（真实 known cell / 覆盖不足，未放宽）。

## 3. 车辆实际执行到哪个阶段

仅完成：真实场景重建（33 个真实碰撞道具）、静止 ego 观测、场景几何重建、目标发现、目标绑定、Entry 联合规划与 connector 评估。
**未执行** Approach / Alignment / Restaging / Entry / Refinement；无 Kernel session、无 permit、无 `parking.move`。

## 4. 最早失败原因（可复现）

目标：`target:2d3122ee64c5c61690ece8d8`（真实发现，center (1.02,-21.5)，6.006×2.68 m，open back）。
1. 构造后墙（3 台 vending machine）在 y 方向的物理跨度短于 6.006 m 车位的 REAR 漆线跨度；最南端缺 0.38 m 支撑（0.857<1.0）。
2. 因此 boundary verification 失败，slot/entry/directional 全部降级为未验证，候选停在 `PENDING_BOUNDARY_VERIFICATION`。
3. 同时，phase1 的 5.406 m 车位（081b，历史已验证）在当前“ego 在车道内 (y=-21)”的发现中**不出现**：同为同一对象集，scene-02（ego y=-17）产出 `cand:…l541x238`，route-10/11（ego y=-21）产出 `cand:…l601x268`，候选分割（215 vs 163 candidates）表现出 ego 相关性/非确定性。

## 5. 下一步最小修复

优先级 1（代码，推荐）：修复候选/区域分割对 ego/对象顺序的依赖，使同一静态场景在不同观测位姿下生成一致的实测车位（5.406 vs 6.006）。验证方式：对 scene-02 与 route 快照的同一对象集（已确认目标区对象 id/尺寸一致）复算候选，要求一致；随后立即重跑 route 规划，期望 5.406 车位 REAR 全支撑→BOUND production_ready→candidate `execution_ready`。
优先级 2（执行桥）：`MEASURED_TARGET_GEOMETRY` 目前只有 bay03；需从 live 场景绑定注入 measured target descriptor（`load_descriptor_from_measured_json`）并给 live runner 一个 scene-target 场景配置，且只有几何/占用/方向/路线/Entry 全部通过生产门后才允许 Kernel 执行。
优先级 3（测试床，仅在 1 无法短期修复时）：为 6.006 车位补齐 REAR 物理支撑（增加真实道具），但这只是让测试床匹配漆线，不改变系统能力。

## 6. 是否由 ParkingCompletionGate 确认泊车完成

**否。** 未进入执行链，`parking_completed=false`。

## 证据

- 真实重建与发现：`artifacts/cap-sim-loop-13-c1-r6/scene-02/`（33 props、9 VALID/3 CLEAR、081b VALID+CLEAR、boundary verified）。
- 真实 route 运行（本轮最终）：`route-10/`、`route-11/`（summary、occupancy、discovered_target_inventory、route_discovery、REPORT）。
- 失败尝试（保留原始原因）：`route-02/03/04`（静止门）、`route-05/06`（ROI/旧 inventory 旧快照 `TARGET_NOT_IN_CURRENT_SCENE`）、`route-07/08/09`（Path bug、scene identity）。
- 定向测试：7 passed；改动模块 `py_compile` 通过。

## Calibration 并行任务

本轮未推进 RUN-05 calibration 口径修复（时间用于开放场景真实运行），未修改任何资格门限；R5 结论与证据保持不变。
