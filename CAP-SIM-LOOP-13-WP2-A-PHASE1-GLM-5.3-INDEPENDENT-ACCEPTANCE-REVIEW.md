# CAP-SIM-LOOP-13-WP2-A-PHASE1 — GLM-5.3 Independent Runtime Evidence & Implementation Acceptance Review

- 评审人：GLM-5.3（独立技术验收者）
- 评审日期：2026-12-19
- 被评审任务：CAP-SIM-LOOP-13-WP2-A-PHASE1 — Dynamic Actor Identity → World Geometry → Occupancy Cell → WP2-R2 Evidence Integration（实施者：DeepSeek）
- 评审运行：`cap13-01-02-cap-sim-loop-13-wp2-a-phase1-20261219T103601Z`
- 运行目录：`artifacts/cap-sim-loop-13-wp2-a-phase1/run-20261219T103601Z/`
- 评审方式：完全只读。未修改任何仓库文件，未连接/启停 CARLA 或 Taichu，未执行任何车辆运动。

---

## 1. Executive Verdict

**最终裁决：ACCEPTED_WITH_NOTES。**

DeepSeek 声称的 PHASE1 五项工作（WP2A-01 ~ WP2A-05）全部被真实 CARLA 运行原始工件独立证实：

1. 两个 133,415,537 字节的完整 hit 证据文件真实存在，文件 SHA-256 与 evidence digest 均由本评审**独立重算并逐位匹配**；
2. 400,495 个 hit 的 validity/actor/frame/rig 统计与报告完全一致，object_idx → Actor ID 映射经抽样与全量空间交叉验证可信；
3. hit → cell 归属由本评审从原始 hit 坐标**独立重算**，与 occupancy 记录、WP2 attribution 记录三方完全一致（80 ego-only + 78 non-ego-only + 0 mixed；84 历史区域 = 78 NON_EGO + 6 UNATTRIBUTED，6 个 cell 身份逐一对应）；
4. reobserve **确实重新执行了 Probe**（hit frame 1786396–1786460，与主 Probe 1786080–1786144 完全不同，文件哈希不同），旧证据未参与最终 cell classification；
5. WP2 输入真实携带动态 Actor 证据且 digest `1ae9253e…` 独立复算匹配；planner 未消费的状态被诚实标记为 `EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED`；
6. 84/84 历史 UNKNOWN cell 保持 UNKNOWN，无任何不安全升级；
7. SAFE_STOP 由 `evidence_not_live_eligible`（Forward/Reverse 证据 STALE）触发，与动态证据无关，数据一致。

未发现 P0/P1/P2 问题。存在 4 项 P3 级备注（见 §15），不阻止本阶段验收。

---

## 2. Review Scope and Read-only Confirmation

只读确认（评审开始时实测）：

| 项 | 实测值 |
|---|---|
| branch | `cap-learn-04-trajectory-to-skill` |
| HEAD | `62864eb7efc9ca3eb457d41a0916817017bab1f5`（与 PHASE0 基线相同，未前进） |
| tracked modified | 77（PHASE0 时为 75，+2 与本阶段改动吻合） |
| untracked | 452 |
| result.json `git_head` | `62864eb7efc9…`（与 HEAD 一致） |

本阶段声称的 7 个文件的实际 git 状态：

```
M  scripts/cap130102_graph_parking.py
M  src/vln/carla/dynamic_hit_attribution.py
M  src/vln/carla/live_planning.py
M  src/vln/carla/north_w6_required_region_capture.py
M  src/vln/carla/scene_snapshot.py
?? src/vln/carla/wp2_live_integration.py            （整个文件未被 git 跟踪，历史不可 diff）
?? tests/vln/test_cap_sim_loop_13_wp2a_phase1_dynamic_identity.py （新文件）
```

diff --stat（相对 HEAD，含历史累积改动）：script +2983 行、dynamic_hit_attribution +586、live_planning +1139、north_w6_required_region_capture +234、scene_snapshot +62。Agent-Kernel 未被触碰。工作树包含大量历史改动，与本阶段相关的只有上述文件；未将其他 dirty 文件归因于本阶段。

---

## 3. Runtime Artifact Inventory

运行目录实测（字节）：

| 工件 | 大小 | SHA-256（独立重算） | 报告声称 | 一致 |
|---|---|---|---|---|
| `live_dynamic_identity_probe.json` | 133,415,537 | `f4e024647b83a338b018b207fc0d074bf2c769ab930a6e8c6c6d96f32c88a703` | `f4e024647b83a338…` | ✓ |
| `live_dynamic_identity_probe_reobserve.json` | 133,415,537 | `e79a8baa7c54d239447401a74906f26c6619c56e7f936bfcdd02ef9a6275d4de` | `e79a8baa7c54d239…` | ✓ |
| `live_dynamic_identity_probe_summary.json` | 20,816 | `9a52c0165d78b266414597508e214b2a15b521f502b9187be091b8f004dc4d65` | 同 | ✓ |
| `live_dynamic_identity_probe_reobserve_summary.json` | 20,826 | `318027a111dd3267b2e3a990d4752ed7a220533e2812bdf4b6681332348cd86c` | 同 | ✓ |
| `live_scene_snapshot.json` | 3,109,930 | — | — | — |
| `live_occupancy.json` / `live_occupancy_after_reobserve.json` | 2,764,100 / 2,885,010 | — | — | — |
| `live_scene_geometry_input.json` | 9,960,772 | — | — | — |
| `live_wp2_r2_result.json` | 27,916 | — | — | — |
| `result.json` | 3,094,241 | — | — | — |

**缺失工件（P3-1）**：本运行目录**不存在** `raw_capture_00_cells.json`、`raw_capture_01_cells.json`、`raw_capture_00/01_queries.json`、`raw_capture_index.json`（WP1-B 运行有），也不存在 `service_state_pre/post/verified.json`。全目录 `find` 确认无 cells/queries/capture_index 文件。因此 per-cell 静态射线原始记录本次无法独立复查，本评审改用 `live_occupancy.json` 的 `cell_evidence`（1898 条记录）进行 cell 级重建——足以完成本阶段验收，但静态射线的逐 query 原始记录不可复算这一点被如实记录。

顶层与 `graph/` 下的 `live_scene_geometry_input.json`、`live_wp2_r2_result.json` 内容差异仅为顶层副本末尾附加的 `run_provenance` 块（JSON 结构级 diff 确认仅此一键），无实质分歧。

`run_stderr.log` 全文：2 条 `cannot parse georeference` 警告 + 2 条 `failed to destroy actor 498/499 : std::exception`（出现在 `planner bridge stopped` 之后，即进程退出阶段）。`run_stdout.log`：`LIVE_INTEGRATION_SAFE_STOP`。

---

## 4. Independent Runtime Reconstruction

### 4.1 Actor registry

`live_scene_snapshot.json`（snapshot_id `ab03-scene-20261219T103612Z-f1786145`，frame_start == frame_end == 1786145）：18 个 actor = spectator + 16 traffic light + **499**（`vehicle.dodge.charger`，role `vln_cap07a_parked_bay11`）。**历史 Actor 485 确不存在**。Ego 记录在 `ego_state`：**actor_id 498**，`vehicle.dodge.charger`，role `vln_ego_01e`。报告声称的身份与实际一致。

### 4.2 Frame 时间线（全部由本评审从原始 JSON 独立读取/重算）

| 事件 | frame 区间 | 来源 |
|---|---|---|
| vision capture | 1786052 / 1786077（PNG 文件名） | live_vision |
| 主 Probe | **1786079 → 1786145**（evidence `frame_before/after`） | live_dynamic_identity_probe.json |
| 主 Probe hits | **1786080–1786144**，44 个不同 frame，0 缺失，0 越界 | 独立遍历 400,495 hits |
| scene snapshot | 1786145 | live_scene_snapshot.json |
| 主 occupancy capture | **1786145 == 1786145**（frame_gap=0） | live_occupancy.json |
| reobserve Probe | **1786395 → 1786461**，hits **1786396–1786460**，0 缺失，0 越界 | live_dynamic_identity_probe_reobserve.json |
| reobserve capture | **1786461 == 1786461**（frame_gap=0） | live_occupancy_after_reobserve.json |
| 最终 WP2 输入 | 引用 reobserve 证据（1786395–1786461 / capture 1786461） | live_scene_geometry_input.json |

所有数字与报告 §3 一致。Probe 与 snapshot、capture 共享同一 frame（1786145）；reobserve 同样（1786461）。

### 4.3 reobserve 是否重新执行 Probe —— 是

三重独立证据：(a) reobserve 文件 SHA-256 与主文件不同；(b) reobserve 的 hits frame 分布（1786396–1786460）与主文件（1786080–1786144）完全不同；(c) `live_occupancy_after_reobserve.json` 的 `dynamic_identity_probe_evidence_ref` 指向 reobserve 文件路径 + digest `1fbb43c3…`。源码上 `scripts/cap130102_graph_parking.py:4123-4181` 在 reobserve 时调用 `probe_live_dynamic_identities(...)` 全新执行，`identity_probe = reobserve_probe` 直接替换旧对象，且 `frame_provenance` 无效时以退出码 3 终止（4170-4180）。

### 4.4 证据层次区分（按 charter §1.1 要求）

本评审严格区分了：原始 sensor 数据（400,495 条 semantic-lidar hit 记录）、Probe identity evidence（`DynamicIdentityEvidence`，含 rig/frame provenance）、Actor geometry evidence（`dynamic_actor_geometry` 2 条 ActorRecord，frame 1786145）、AABB overlap（168 cell 的几何判定，`aabb_overlap.status=ACTOR_AABB_OVERLAP_CONFIRMED`，明确 note "is not a measured surface hit"）、Semantic hit attribution（per-cell `dynamic_hit_attribution` 分类）、Cell classification（`final_status`/`final_cause`）、Final occupancy（1509/123/218）、WP2 evidence receipt（`input_lineage.dynamic_actor_attribution`）、Planner consumption（`planner_consumed=false`）。以下各节逐层验证。

---

## 5. Probe Frame Freshness Verification（WP2A-01）

### 5.1 实现进入生产调用路径（源码验证）

- `ProbeFrameProvenance`：`dynamic_hit_attribution.py:369-468`。
- `bind_capture_frame()`：`dynamic_hit_attribution.py:655-758`——capture 窗口不稳定（`CAPTURE_FRAME_WINDOW_UNSTABLE`）、probe 晚于 capture（`PROBE_AFTER_CAPTURE_FRAME`）、gap>max（`PROBE_CAPTURE_FRAME_GAP`）、hit/rig frame 缺失或越界（`HIT_FRAME_MISSING`/`HIT_FRAME_OUT_OF_PROBE_RANGE`/`RIG_FRAME_*`）任一命中即置 INVALID；docstring 明确 "``same_geometry`` alone never establishes freshness"。
- 主路径：`scripts/cap130102_graph_parking.py:3219-3232`（probe）→ 3252-3256（bind）→ 3260-3276（写文件，序列化失败抛 `DynamicIdentityEvidenceSerializationError`/`RuntimeError` 并以 exit 3 终止）→ 3282-3296（provenance 无效 → `LIVE_DYNAMIC_IDENTITY_PROVENANCE_INVALID` exit 3）→ 3316-3318（capture）→ 3321-3330（capture 后 digest 交叉校验，不匹配则 `LIVE_DYNAMIC_IDENTITY_PROBE_CAPTURE_FRAME_MISMATCH` 终止）。
- `capture_live_occupancy` 内部重绑（`live_planning.py:796-821`）：先绑定实际 `frame_before`；capture 后若 frame 推进，则用**不稳定窗口**重绑（自动 INVALID）并**重新 capture**——即"capture 前后 frame 变化时重新绑定为 INVALID 并重采"已实现。
- `classify_cell` 消费 provenance（`dynamic_hit_attribution.py:769-802`）：`PROBE_FRAME_PROVENANCE_INVALID` → rig_valid=False → fail-closed；并新增 `ACTOR_IDENTITY_MISMATCH`/`ACTOR_TYPE_MISMATCH`/`ACTOR_GEOMETRY_MISSING`/`HIT_ACTOR_IDENTITY_UNRESOLVED` 逐 hit 身份校验（857-877）。

### 5.2 原始数据核实（独立重算）

主 Probe：`probe_frame_before=1786079, probe_frame_after=1786145`；capture `1786145==1786145`；frame_gap=0；rig 22/22 有效且 frames 全部在区间内；hit 0 缺失、0 越界（本评审逐条遍历验证）。reobserve 同构：`1786395→1786461`，capture `1786461==1786461`，gap 0。

### 5.3 Frame 规则逻辑边界判断（charter §3E）

- **Probe 跨 tick**：hits 分布于 44 个不同 frame（1786080–1786144，对应 65 个 tick 中有返回的 44 个），每个 hit 携带自身 frame，rig 记录 `frames` 列表（如 `[1786143,1786144]`），逐 tick 严格递增校验在 rig 采集层执行（`_measure_rig`：`len(frames)==ticks` 且逐帧递增，否则 rig 无效）。
- **hit 与 rig 的时间关联**：hit.frame 与其 rig_id 的 frames 区间一致性在 `bind_capture_frame` 中以区间检查覆盖（全部落在 probe 区间）。
- **是否把 Probe 期间历史 hit 当成 capture 瞬间状态**：规则本身不声称逐 hit 等于 capture 瞬间；`temporal_rule` 明确声明"hit/rig frame 落于 probe 区间"。其正确性依赖**静态场景契约**（ego braked + parked actor）：本次运行中 ego 与 499 在主 Probe（10:36:06）、snapshot（10:36:12）、capture（10:36:13）、reobserve Probe（10:39:59，4 分钟后）四个时点的 world AABB **逐位一致**，velocity 全 0，actor 身份/类型一致——静态契约在数据上成立。若 Actor 在 Probe 期间移动/消失/重建：classify_cell 的 `ACTOR_IDENTITY_MISMATCH`/`ACTOR_TYPE_MISMATCH`/`ACTOR_GEOMETRY_CHANGED`（对 capture 时 live box 与 probe 时 box 逐 span 对比，1e-6 容差）以及 `_probe_dynamic_actor_identities` 的 ego pose before/after 校验构成 fail-closed。
- **capture before==after 是否足以证明 capture 期间无变化**：单靠它不足；但配合(a) probe_frame_after==capture_frame 的零 gap 绑定、(b) capture 时重建的 live_actor_boxes 几何/身份/类型三方比对、(c) 不稳定窗口重绑+重采，构成对该场景足够的保障。
- **旧证据是否仍可能被复用**：在当前工作树源码中未发现复用路径——reobserve 处 `identity_probe` 被整体替换；PHASE0 时代的 `identity_probe_evidence=identity_probe`（旧对象）复用模式已被消除。测试 `test_06_reobserve_does_not_reuse_stale_probe_evidence` 覆盖此点。

**结论（B 维度）**：ACCEPTED。绑定规则是严格等式 + 区间检查，其对"Probe 期间 Actor 变化"的覆盖依赖静态场景契约与几何/身份复核，本运行数据下成立；规则声明与实际行为一致，无逻辑错误。

---

## 6. Actor Identity and Geometry Verification（WP2A-02）

`live_scene_snapshot.json` + `live_occupancy.json.dynamic_actor_geometry` 独立读取：

| 字段 | Actor 498（ego） | Actor 499（parked） |
|---|---|---|
| type_id | `vehicle.dodge.charger` | `vehicle.dodge.charger` |
| role_name | `vln_ego_01e` | `vln_cap07a_parked_bay11` |
| kind / identity_status | VEHICLE / COMPLETE | VEHICLE / COMPLETE |
| world transform | loc (-4.200021,-11.701310,5.784849)，rot (0.205,-90.000,0.004) | loc (-9.501310,-16.139978,5.784849)，rot (0.205,179.9999,0.004) |
| world OBB center/half | (-4.200069,-11.697807,6.54765) / (2.503022,0.940476,0.770157) | (-9.497807,-16.139931,6.54765) / 同 |
| AABB x/y/z | [-5.1406,-3.2595] / [-14.2036,-9.1920] / [5.7685,7.3268] | **[-12.003576,-6.992038] / [-17.080459,-15.199403] / [5.768465,7.326835]** |
| footprint | 6 顶点 | 6 顶点（与历史 485 footprint 逐位一致） |
| vel / ang / speed | [0,0,0] / [0,0,0] / 0.0 | [0,0,0] / [0,0,0] / 0.0 |
| frame / captured_at | 1786145 / 10:36:12.541 | 1786145 / 10:36:12.541 |
| errors | [] | [] |

- Probe `actor_boxes`（498/499）与 snapshot/geometry records **一致**（同一 frame 1786145，spans 逐位相同）。
- local→world 变换复核：499 local bbox center (-0.006238,0,0.762784) 经 yaw≈180°+pitch 0.205° 旋转后加 transform location 得 world center x ≈ -9.50131+0.006238−0.002733 = -9.497805，与记录值 -9.497807 吻合（1e-6 量级舍入）——变换正确。
- OBB（center+half_extent+rotation）与 AABB（x/y/z_span）在记录中是**分开的字段**，`aabb_overlap_note` 亦明确区分。
- `geometry_complete=true` 且 `errors=[]`、`identity_complete=true` 属实。
- velocity=0 为采样时刻读数；跨 4 分钟的两个 Probe 与 snapshot 均读得同一位置/零速，支持"本次运行期间静止"，仍不外推为永久静态。

**结论（C 维度）**：ACCEPTED。

---

## 7. Semantic LiDAR Hit Verification（WP2A-03 数据面）

从 133,415,537 字节主文件全量解析 400,495 hits（非 summary）：

| 统计项 | 独立重算 | 报告 | 一致 |
|---|---|---|---|
| 总 hits | 400,495 | 400,495 | ✓ |
| VALID_ACTOR | 80,210 | 80,210 | ✓ |
| — Actor 498 | 38,643 | 38,643 | ✓ |
| — Actor 499 | 41,567 | 41,567 | ✓ |
| ENVIRONMENT | 320,285 | 320,285 | ✓ |
| INVALID | 0 | 0 | ✓ |
| unattributed（VALID_ACTOR 但无 id） | 0 | 0 | ✓ |
| 缺失 frame | 0 | 0 | ✓ |
| 有效 rigs | 22/22 | 22/22 | ✓ |
| frame 范围 | 1786080–1786144（44 个不同 frame） | — | — |

身份映射独立抽样与全量交叉验证：

- 全部 ENVIRONMENT hits 的 object_idx=0；全部 VALID_ACTOR hits 的 object_idx ∈ {498,499} 且 == actor_id，object_tag=14（Car）。
- 随机抽样 10 条（跨 actor/rig/frame）：hit 坐标均落在所声称 actor 的 AABB 内；不同 rig 观测到对方 actor 表面（如 rig `499:vertical:2` 命中 498 表面，坐标 (-4.883,-13.446) 在 498 AABB 内）——物理上合理（fan range 12 m，两车相距约 5 m）。
- 全量检查：80,210 条 VALID_ACTOR 中仅 1,591 条（1.98%）位于所声称 actor 的 XY-AABB 之外，**最大超出距离 1.52 cm、中位 4.9 mm**——与车辆视觉 mesh（后视镜等）略超出 collision box 的预期一致，且身份来自 object_idx（CARLA 语义真值），AABB 仅用于几何复核，不影响归属正确性。
- 前 200,000 hits 无完全重复记录；坐标范围合理（x -16.75..14.61，y -29.58..6.82，z 5.80..9.00，地下停车场 floor≈5.8 m）。
- `_resolve_identity`（`dynamic_hit_attribution.py:1150-1160` 附近）：idx 0→ENVIRONMENT；越界或不在 live actor 列表→INVALID；命中→`(str(idx), VALID_ACTOR)`。live actor 列表为权威存活源，杜绝 stale handle。

---

## 8. Actor-to-Cell Attribution Independent Recalculation（WP2A-04）

### 8.1 网格参数核实

`live_occupancy.json.spec` 与 WP1-B 一致：bounds_m [-15.2,-0.8,-24.7,-4.8]、resolution 0.4、37×50=1850 cells；由 cell 记录 `boundary_xy_m` 证实 **cell 中心 = origin + ix·step**（如 cell(8,19) center (-12.0,-17.1)，boundary ±0.2）。

### 8.2 独立 hit→cell 重算（从原始 hit 坐标，不经任何 summary）

以 ix=round((x+15.2)/0.4), iy=round((y+24.7)/0.4)（等价于 classify_cell 的 |hx−cx|≤half 判定）将 80,210 条 VALID_ACTOR hits 映射入网格：

| 类别 | 独立重算 | occupancy 记录 | 报告 |
|---|---|---|---|
| 含 actor hit 的 cells | **158** | 158（`semantic_hit_attributed_cell_count`） | 158 |
| 仅 ego(498) hits | **80** | EGO_HIT_CONFIRMED 80 | 80 |
| 仅 non-ego(499) hits | **78** | NON_EGO_HIT_CONFIRMED 78 | 78 |
| 混合（两者皆有） | **0** | 0 | — |
| 含 499 hits 但在 84 区域外 | **0** | — | — |

### 8.3 AABB 几何独立复算

按 capture 代码条件（`north_w6_required_region_capture.py` 的 AABB×cell-square 含边界接触 + z-band 5.9–7.4）：

- Actor 499（x[-12.0036,-6.9920], y[-17.0805,-15.1994]）→ **恰好 ix=8..21 × iy=19..24 = 84 cells**（与 PHASE0 复算的几何完全相同——499 与历史 485 物理同位）。
- Actor 498（x[-5.1406,-3.2595], y[-14.2036,-9.1920]）→ 84 cells（两区域不相交）。
- 合计 **168 AABB overlap cells** ✓（1682+168=1850 ✓）。

### 8.4 84 个历史 UNKNOWN cell 逐一复核

occupancy `cell_evidence`（84-region 84 条记录）：

- 84/84 overlap ids = ('499',)，ego=False；
- **78 个 `NON_EGO_HIT_CONFIRMED`** + **6 个 `UNATTRIBUTED_HIT`**；
- 6 个 UNATTRIBUTED cell = `(8,19),(8,24),(21,19),(21,20),(21,23),(21,24)` —— 与本评审独立 hit 直方图中"84 区域内无 499 actor hits"的 6 个 cell **逐一相等**；
- WP2 attribution 记录交叉验证：这 6 个 cell 的 `hit_evidence_ref.hit_indices` 指向 reobserve probe 的纯 ENVIRONMENT hits（x8_y19: 341 条全 ENVIRONMENT；x21_y19: 382 条全 ENVIRONMENT）——即 probe 在这些 cell 内只看到环境、无 actor 命中，静态 body hit 保持未归属 → `classify_cell_dynamic_attribution` 的 `NON_EGO_OVERLAP_WITHOUT_RESOLVED_HIT` 分支 → UNATTRIBUTED_HIT（保守 UNKNOWN）。语义完全正确：**AABB overlap 未被伪造成 semantic hit**（charter §6F 的核心红线）；
- 84/84 `final_occupancy_status = UNKNOWN`（主 capture 与 reobserve capture 一致）。

### 8.5 hit_indices 唯一性

168 个 cell 的 `hit_evidence_ref.hit_indices` 合计 189,074 个索引引用，**去重后仍为 189,074，零重复归属**；最大索引 395,397 < 400,495（在范围内）。

### 8.6 分类严格区分（charter §6F 的 11 类）

`identity_evidence_state_counts`（reobserve occupancy）：SEMANTIC_HIT_ATTRIBUTED_TO_EGO 80 / SEMANTIC_HIT_ATTRIBUTED_TO_NON_EGO 78 / ACTOR_AABB_OVERLAP_CONFIRMED_NO_SEMANTIC_BODY_HIT 4 / UNATTRIBUTED_HIT 6 / NO_ACTOR_OVERLAP 1682。AABB overlap 作为独立 block（`aabb_overlap.status`）记录，附 note "is not a measured surface hit"。identity mismatch/geometry mismatch/invalid 类本运行计 0（机制存在，见 §5.1 与测试 test_07/test_07b）。无混用。

---

## 9. UNKNOWN Preservation and Occupancy Safety

从原始 cell 数据独立确认（不依赖 `unknown_preserved` 布尔值）：

- 84/84 保持 UNKNOWN（cause `DYNAMIC_HIT_NON_EGO_HIT_CONFIRMED` ×78、`DYNAMIC_HIT_UNATTRIBUTED_HIT` ×6）——**零升级**到 CLEAR 或 KNOWN_OBSTACLE；
- ego 区域 48 个 BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC cell 保持 UNKNOWN；36 个 ego-only cell 中 32 个经 `EGO_HIT_CONFIRMED`+环境证据落 CLEAR、4 个 `NO_BODY_BAND_HIT`（cell (25,26),(25,39),(30,26),(30,39)，ego AABB 角、无 actor hit）经 ego-self-only 通路落 CLEAR——该 4 个 cell 的 CLEAR 来自环境垂直射线证据 + ego-self 排除规则（`combine_cell_status` 原语义未被绕过），且 probe 数据支持"无 body-band hit"；
- 最终 occupancy 1509/123/218 与 WP1-B 完全一致（unknown_cell_count=218 保持）；
- `combine_cell_status` 动态分支（`north_w6_required_region_capture.py:1292-1320`）：非 ego attribution ≠ EGO_CONFIRMED 一律 UNKNOWN（`DYNAMIC_HIT_*`）——混合/invalid/unattributed 均不可能产生 CLEAR；
- WP2 输入中 `unknown_preserved: true`、`remaining_unknown_cell_count: 218` 与原始数据一致。

---

## 10. Evidence Persistence and Digest Verification（WP2A-03）

digest 规则（源码 `dynamic_hit_attribution.py:178-194, 1040-1048`）：`evidence_digest = SHA-256(canonical_json(payload))`，canonical = `json.dumps(sort_keys=True, separators=(",",":"), ensure_ascii=False, allow_nan=False)`，**排除 digest 字段本身**，payload 为 `to_metadata(include_hits=True)`（含全部 hits/rigs/actor_boxes/frame_provenance）。`verify_identity_evidence_digest`（1050-1064）按同规则复算。

独立复算结果：

| 项 | 记录值 | 独立重算 | 匹配 |
|---|---|---|---|
| 主文件 file SHA-256 | `f4e024647b83a338…`（sha256sum 实算） | 同 | ✓ |
| 主 evidence digest | `d3f0458d49a4c7b86ef6820ff5ef6ce9bf07edcb7ea27fc9e34b8685f611f96e` | 同（canonical 重算） | ✓ |
| reobserve file SHA-256 | `e79a8baa7c54d239…` | 同 | ✓ |
| reobserve evidence digest | `1fbb43c3f732a5d0bf41a1b9e8424d4c7b0501de900ed3d86bf9f029af3c9ed0` | 同 | ✓ |
| 主 summary SHA-256 | `9a52c016…` | 同 | ✓ |
| reobserve summary SHA-256 | `318027a1…` | 同 | ✓ |

- digest 覆盖范围核实：payload 含 actor identity/geometry（actor_boxes）、rig evidence（22 rig 含 frames/origin/config）、全部 400,495 hits（world_xyz、object_idx、object_tag、actor_id、validity、cos_inc_angle、**frame、rig_id**）、invalid/unattributed 统计、frame provenance——即 charter §5D 所列全部内容都在被摘要的 payload 内，**不是只保护 summary**。
- 序列化失败 fail-closed：`_write_live_identity_probe_evidence`（script:379-440+）对 to_metadata/JSON 编码/文件写入三段分别 try/except 并抛 RuntimeError；调用处捕获后置 `LIVE_DYNAMIC_IDENTITY_EVIDENCE_WRITE_FAILED` 并 exit 3（script:4152-4175 等）。
- 两个 probe 文件字节数相同（133,415,537）但 SHA-256 不同——同规模确定性场景下 hit 数相同的自然结果，非拷贝。

---

## 11. WP2-R2 Input Integration and Lineage（WP2A-05）

`live_scene_geometry_input.json`（graph/ 版本，planner 实际消费的）新增字段实测：

- `dynamic_actor_identity.actor_geometry`：2 条完整 ActorRecord，**frame 1786461**（reobserve capture frame），captured 10:39:59.362 —— 即最终 WP2 输入使用 **reobserved capture 的几何**；
- `dynamic_actor_to_cell_attribution`：168 cell 记录，每条含 cell_id/ix/iy/center/boundary、actor_geometry_refs（`actor:499`）、actor_types、`aabb_overlap`（独立 block + note）、hit_evidence_ref（指向 reobserve 文件 digest + hit_indices）、cause_before、final_cause/final_status；块级含 frame_provenance（1786395→1786461 / capture 1786461）、evidence_digest `1fbb43c3…`、`evidence_reference.path` 指向 `live_dynamic_identity_probe_reobserve.json`；
- `dynamic_attribution_evidence_digest` = 块 digest：**`1ae9253e70e474af8fc1d3b110510e61a125de08bf22974a0b78dcf81efa7312`，本评审按 wp2_live_integration.py:110-135 的同规则（canonical JSON、排除 digest 键）独立重算并匹配**；
- source_paths 引用 graph/ 下的 occupancy/runtime_state/constraints（路径存在）。

`live_wp2_r2_result.json` 实测：`dynamic_attribution_evidence` 携带同一 reobserve 引用（digest `1fbb43c3…` + file_sha256 `e79a8baa…`）；`input_lineage.dynamic_actor_attribution` = `{received: true, digest_verified: true, planner_consumed: false, consumption_status: EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED, role: DYNAMIC_ACTOR_IDENTITY_EVIDENCE_VISIBLE, status: RECEIVED_DIGEST_VERIFIED, evidence_digest: 1ae9253e…}`。receipt 的 digest_verified 由 `wp2_live_integration.py:110-140` 在接收端独立重算，规则与本评审复算一致。input lineage 未在中间阶段重新生成不一致内容（graph/ 与顶层副本仅差 run_provenance 注解块）。

**WP2 既有语义未被改变**（charter §7F）：与 WP1-B 的 `live_scene_geometry_input.json` 结构化对比——仅新增 3 个键（dynamic_actor_identity / dynamic_actor_to_cell_attribution / dynamic_attribution_evidence_digest），`obstacle_points` **逐字节一致**（obstacle_point_count 217→217）、`grid_status_counts` 一致（1509/123/218）、unknown_cell_count 218→218、adapter_status/reasons/unknown_fields 一致；`non_claims` 仅新增两条诚实声明（"planner does not consume it" / "AABB overlap … never upgrades UNKNOWN"）。无门槛被调整。

---

## 12. Planner Decision and SAFE_STOP Verification

`live_wp2_r2_result.json` 实测：

- `planner_invoked: true`；`planner_bridge_stderr.log`："planner bridge ready at 127.0.0.1:54809" / "planner bridge stopped" —— planner 真实被调用；
- `decision: SAFE_STOP`，`termination_reason: evidence_not_live_eligible`；
- `candidate_count: 0`，`evaluated_candidate_count: 0` —— 无候选被评估；
- Forward evidence：`valid: false`，`live_eligible: false`，`age_s: 1489122.484`（≈1,489,122 s，max_age 1800 s）→ evidence_expired ✓；
- Reverse：`qualification_status: REVERSE_QUALIFIED`、`freshness_status: STALE`、`live_eligible: false`、`production_fresh: false`、`profile_passed_to_discovery: false`、`age_s: 70882.043` ✓；
- 动态 Actor 证据仅被接收（`RECEIVED_DIGEST_VERIFIED`），`planner_consumed=false`，候选数为 0 —— 动态证据未参与任何候选选择，无隐藏的其它 SAFE_STOP 原因（termination_reason 单一且与 freshness 数据自洽）。

SAFE_STOP 是既有 production freshness gate 的结果，与 PHASE1 实现无关，也不构成 PHASE1 失败。

---

## 13. CARLA Cleanup and Teardown Analysis

工件实测：

- `result.json.cleanup`：`destroy_errors: []`，`leftover_vln_actors: 0`；
- `run_provenance.json`：`kernel_session_created: false`、`motion_allowed: false`、`kernel_authorization: ABSENT_BY_DESIGN`；`session: {}`；无 Permit/HMAC 生成痕迹；`parking_completed: false`；
- ego 静止：ego_state/geometry records/两份 capture 的 ego_recheck 均 available 且 vel=[0,0,0]、errors=[]；
- 22/22 rig 在证据文件中 `valid: true`，rig 生命周期为 spawn→listen→tick→stop→destroy→验证（`_measure_rig`），全部 rig frames 完整；
- PID：本次运行目录**无** service_state 工件（P3-1）。本评审以只读 `ps` 验证当前 CARLA PID **16644**（uptime 6 天 02:41）与 Taichu PID **17261** 正在运行，与报告及 PHASE0 运行工件（09:26/09:34 UTC 记录的同 PID）一致，支持"未重启"结论。

**Teardown stderr 判断**：`ERROR: failed to destroy actor 498 : std::exception` / `actor 499` 两条出现在 planner bridge stopped **之后**（进程退出阶段）。Actor 498/499 是 ego（vln_ego_01e）与场景泊车车（vln_cap07a_parked_bay11），为任务场景 Actor，**不是本任务 spawn 的 probe sensor**（probe 的 22 个 rig 传感器全部干净销毁，`destroy_errors=[]`）。最可能来源是 CARLA Python client 在断开/解释器 GC 阶段对持有的场景 Actor wrapper 触发的 destroy 尝试（对 client teardown 期连接状态的已知非致命噪声）。是否造成真实服务器侧泄漏（498/499 残留）**无法从本运行工件判定**（NOT_VERIFIED）：若为 double-destroy 则无泄漏；跨运行 id 递增（PHASE0 见 484/485 → PHASE1 见 498/499）表明此前运行的场景 Actor 被清理并重建，间接支持无累积泄漏，但确证需要下一次运行的 snapshot actor 列表（P3-3）。"最终 CARLA world actors=[]" 的字面说法**无工件支撑**（result.json 无此字段；语义上若指"本任务产生的残留=0"则与 leftover_vln_actors=0 一致）。

---

## 14. Source and Test Review

7 个文件均进入真实生产调用路径（无"仅存在于测试"的新增类）：

1. `dynamic_hit_attribution.py`：ProbeFrameProvenance/bind_capture_frame/classify_cell 加固/hit frame+rig_id/canonical digest/verify_identity_evidence_digest/hit_summary（§5.1 已列行号）。
2. `north_w6_required_region_capture.py`：per-cell attribution 生成、`dynamic_attribution_summary`、AABB/semantic 分离、aabb_overlap_note。
3. `live_planning.py`：capture_live_occupancy 的 identity_probe_evidence_ref 参数、capture 内重绑+不稳定重采（796-821）、build_live_scene_geometry_input 新增三块（1975-1977）。
4. `wp2_live_integration.py`：接收端 receipt（received/digest_verified 重算）、lineage 写入、EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED。
5. `scene_snapshot.py`：`collect_live_actor_records`（2015-2075）复用 `_collect_actor`（1658），只读、无 spawn/tick，与 snapshot schema 对齐。
6. `scripts/cap130102_graph_parking.py`：主 probe（3219-3330）、序列化失败 exit 3、reobserve 全新 probe+bind+写文件+provenance 校验+digest 交叉校验（4109-4230）。
7. 测试 `tests/vln/test_cap_sim_loop_13_wp2a_phase1_dynamic_identity.py`：**17 个用例本评审实跑全部通过（0.71s）**，负面覆盖确认：frame mismatch（test_05）、unstable window（test_05b）、reobserve 旧证据复用（test_06）、fresh probe 绑定（test_06b）、invalid rig（test_07）、identity/type mismatch（test_07b）、AABB 不伪造 semantic hit（test_04）、unattributed 保持 UNKNOWN（test_08）、non-ego/mixed 不升级（test_09）、WP2 传播+digest（test_10/10b）、序列化缺失检测（test_02b/12）。

回归：`test_cap15_06_03_06_dynamic_hit_attribution.py` 39/39 通过（本评审实跑）。报告声称的 "110 passed"/"38 passed" **无法对应到具体测试文件**（仓库无单文件恰为 38/110 个用例；可能为参数化展开或组合命令，P3-2，不阻塞——关键回归由本评审直接实跑覆盖）。

---

## 15. Findings by Severity

**P0/P1/P2：无。**

| ID | 级别 | 发现 | 影响 | 是否阻塞 |
|---|---|---|---|---|
| P3-1 | P3 | 本运行缺 `raw_capture_*_cells/queries/index.json` 与 `service_state_*.json`（WP1-B 有） | per-cell 静态射线原始记录与运行前后服务快照不可独立复算；以 cell_evidence 与当前 ps 检查替代 | 否 |
| P3-2 | P3 | 报告测试数字 "110 passed"/"38 passed" 无法定位到具体文件/命令 | 可追溯性弱化；关键测试已由本评审直接实跑（17+39 全过） | 否 |
| P3-3 | P3 | "最终 CARLA world actors=[]" 无工件字段支撑；teardown 对 498/499 的 destroy 失败后服务器侧世界状态不可判定（double-destroy 无泄漏 vs 残留泄漏） | 需下一次运行 snapshot 的 actor id 列表即可确证；probe 资源无泄漏证据充分（22 rig 干净销毁） | 否 |
| P3-4 | P3 | 观察（非缺陷）：cell attribution 使用 probe 65-tick 窗口内的 hits 作为 capture 时刻几何证据，其有效性依赖静态场景契约 | 本次运行契约成立（4 时点几何逐位一致）；规则已由 temporal_rule 显式声明；若未来 Actor 可动，需要 per-hit 与 capture 的更强绑定 | 否 |

无阻塞性问题。

---

## 16. Acceptance Matrix

| 维度 | Verdict | 关键独立证据 | 源码位置 | 阻塞 |
|---|---|---|---|---|
| A 工件完整性与可复算性 | ACCEPTED_WITH_NOTES | 全部 probe/occupancy/WP2/result 工件存在且可复算；缺 raw_capture/service_state（P3-1） | — | 否 |
| B Frame freshness/reobserve | ACCEPTED | 1786079→1786145/1786145==1786145；reobserve 1786395→1786461/1786461==1786461，hits frame 不同证明真实重跑；gap=0；0 缺失/越界 | dynamic_hit_attribution.py:369,655,769-802；script:3219-3330,4123-4230；live_planning.py:796-821 | 否 |
| C Actor identity/geometry | ACCEPTED | 498=ego/499=.role vln_cap07a_parked_bay11；485 不存在；OBB/AABB/footprint/frame 完整；local→world 数值复核吻合 | scene_snapshot.py:1658,2015 | 否 |
| D Semantic hit ↔ Actor 映射 | ACCEPTED | 全量 object_idx==actor_id；抽样空间在 AABB 内；1.98% 超出 ≤1.5cm（mesh 差异）；无重复；digest 覆盖全部 hits | dynamic_hit_attribution.py:1150-1160 | 否 |
| E Actor-to-Cell attribution | ACCEPTED | 独立 hit→cell 重算 80/78/0 与 occupancy、WP2 记录三方一致；84=78+6 逐一对应；hit_indices 零重复 | north_w6_required_region_capture.py（attribution 生成）；dynamic_hit_attribution.py:815-880 | 否 |
| F UNKNOWN 保守语义 | ACCEPTED | 84/84 保持 UNKNOWN；48 BODY_HIT 保持 UNKNOWN；1509/123/218；combine_cell_status 未绕过 | north_w6_required_region_capture.py:1292-1320 | 否 |
| G Persistence/digest | ACCEPTED | 133MB 全量文件存在；file SHA-256 与 evidence digest 全部独立重算匹配；digest 覆盖 hits 原始内容；序列化失败 exit 3 | dynamic_hit_attribution.py:178-194,1040-1064；script:379-440 | 否 |
| H WP2 integration/lineage | ACCEPTED | WP2 输入三新键；引用 reobserve 证据；digest 1ae9253e… 独立复算匹配；receipt 规则一致；既有语义零改变（obstacle_points 逐字节同） | live_planning.py:1975-1977；wp2_live_integration.py:100-140,650,1356 | 否 |
| I Planner consumption 诚实性 | ACCEPTED | planner_consumed=false、EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED、非声明两条诚实标注 | wp2_live_integration.py:1356；live_planning.py（non_claims） | 否 |
| J SAFE_STOP 原因 | ACCEPTED | planner_invoked=true；candidates 0/0；forward age 1,489,122.484s（max 1800）；reverse STALE 70,882.043s；termination=evidence_not_live_eligible | — | 否 |
| K 清理/ego 安全 | ACCEPTED_WITH_NOTES | destroy_errors=[]、leftover=0、session={}、motion=false、ego 全程零速+recheck available；PID 16644/17261 当前实测存活；无 service_state 工件（P3-1） | — | 否 |
| L Teardown stderr | ACCEPTED_WITH_NOTES | 2 条 destroy 失败为场景 Actor（非 probe 资源），进程退出期 client 噪声；是否服务器侧残留 NOT_VERIFIED（P3-3） | — | 否 |
| M 源码与测试 | ACCEPTED_WITH_NOTES | 7 文件全部进入生产路径；17/17 phase1 + 39/39 回归实跑通过，负面覆盖充分；110/38 数字不可追溯（P3-2） | — | 否 |

---

## 17. Final Verdict

**ACCEPTED_WITH_NOTES**

依据 charter 定义：核心功能（真实 Probe hit 证据、frame 绑定、身份映射、cell attribution、UNKNOWN 保守、digest、WP2 传播、诚实消费状态）全部由真实 CARLA 原始工件独立证明且复算一致，无 P0/P1/P2 问题；存在 4 项 P3 备注与 2 个 NOT_VERIFIED 子项（世界终态、110/38 测试数字溯源），均不影响本阶段完成。

证据链结论（charter §13）：

**真实 CARLA 动态 Actor 身份（498/499）→ 真实 Semantic LiDAR hit（400,495 条，object_idx 解析）→ Actor world geometry（frame 1786145/1786461 完整记录）→ Occupancy cell attribution（168 AABB / 158 semantic / 78 NON_EGO+6 UNATTRIBUTED）→ UNKNOWN 保守处理（84/84 保持 UNKNOWN）→ WP2-R2 evidence input（digest 1ae9253e… 复算匹配，received+digest_verified）**

该证据链真实存在、数据正确、跨 frame 绑定有效（零 gap + 区间校验 + 身份/几何三方比对 + reobserve 重跑）、摘要与 digest 一致（全部独立重算），planner 诚实报告未消费。

### 未验证/遗留事项（不阻塞）

1. CARLA 服务器侧最终世界状态（P3-3）——建议下一次运行后核对 snapshot actor 列表。
2. "110 passed"/"38 passed" 的确切测试命令（P3-2）。
3. 本运行的 per-cell 静态射线原始记录（P3-1）——若后续需要恢复该工件，建议恢复 raw_capture 落盘。
4. Actor 可动场景下的 frame 绑定强度（P3-4）——静态契约外的场景属后续阶段工作。

— GLM-5.3 独立验收评审，2026-12-19
