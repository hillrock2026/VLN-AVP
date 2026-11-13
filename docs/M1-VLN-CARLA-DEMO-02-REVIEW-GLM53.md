# M1-VLN-CARLA-DEMO-02-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-CARLA-DEMO-02-EXEC` 实施结果（报告 `docs/M1-VLN-CARLA-DEMO-02-RESULT.md`）
- 评审方式：只读源码/证据核验 + 独立几何复算 + 定向离线测试复跑；未触碰任何常驻服务、未执行车辆运动

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

`PASS` 声明成立：run4/run5/run6 是三次真实的独立闭环运行（真实 Taichu HTTP 推理 →
路线仲裁 → 授权 Kernel `parking.move` → 真实 CARLA 车辆运动），最终泊车判定独立、
正确且与车辆真实末状态一致；1.0 m 泊车停止距离仅限泊车段且未削弱其他安全机制。
Notes 为已披露的车位标定不确定性与少量记录性瑕疵，不阻塞验收。

## 2. 实际 HEAD、工作区与文件一致性

- HEAD `2d88614bff8ccef2897b8178bf30a2835166c8b0`（main）与报告一致；未 commit/push。
- 本任务文件 mtime 集中于 2026-10-27 10:48–11:34（`parking_verdict.py`、
  `underground_carpark_parking.py`、`parking_control.py`、`parking_geometry.py`、
  `round_linkage.py`、`kernel_bridge.py`、三个 runner 脚本、三个测试文件、视频脚本）。
- `Agent-Kernel/` 今日零文件改动（`find -newermt 2026-10-27` 为空）；
  `runtime_host/*` mtime 为 10:01–10:03（前序 AUTOWARE 任务），本任务未触碰；
  Kernel Host 二进制 `m1-vln-carla-02-build/kernel_host` mtime 10-25 20:15，**未被重建**，
  与报告一致。既有未提交修改均保留。
- 报告列出的源码、测试、6 个 run 目录、视频、照片全部存在。

## 3. run4–run6 证据核验摘要

| 核验项 | 结论 | 证据 |
|---|---|---|
| 不同 run_id | ✓ | `20261027T032333Z / T032636Z / T032921Z`，间隔约 3 min |
| 9 个观察帧 SHA256 互异 | ✓ | 实测 9 个 PNG SHA 前缀互不相同；帧号 5856xxx/5865xxx/5868xxx 区间不重叠 |
| 9 个 Taichu 响应互异且真实 | ✓ | 每轮 `request.server_response_id` 互异、`http_status=200`、带 usage/reasoning（run4 r1 usage 1924 tokens，端点 `127.0.0.1:8100`，模型 `ZDTaichu5.0-9B`） |
| Kernel 事务真实独立 | ✓ | 每运行 3 笀 `authorized=true, status=completed`，request_id 含各自帧号，`received_utc` 相隔约 3 min；r3 各含 1582 条逐步控制记录 |
| 逐轮位姿衔接 | ✓ | 每轮 pre_state = 上轮 post_state；37/37 检查含 `all_rounds_link_previous_post_state` |
| 相同结果的定性 | ✓ | 三运行 `moved_m` 逐位相同，但 r3 起始仿真时钟 run4=45543.7 s、run6=45790.1 s（相差 246 s），逐步位姿/油门/转向一致——**同一存活 CARLA 服务器上的确定性同步复现，不是文件复制** |
| 失败迭代保留 | ✓ | run1（换挡失败）、run2（步数截断）、run3（1.26 MB 桥接超限）完整保留 PARTIAL 证据与失败 checks |

模型调用次数/Kernel 执行次数逐笔核对：每运行 3 次 Taichu + 3 次 Kernel，与汇总表一致。

## 4. 真实 Taichu → Kernel Host → CARLA 闭环

- Taichu：三轮真实 HTTP 200 响应（`run{4,5,6}/result.json → rounds[].request`），模型原始输出 `B1/RIGHT/RIGHT`，第 3 轮完整五字段输出在案。
- 仲裁：第 3 轮候选中 `w8→park_entry` 为唯一 RIGHT 匹配（`run*/result.json → arbitration`，cand=2，w7 为 BEHIND），执行路线 `[w8, park_entry, park_slot]` 与仲裁一致（检查 `execution_route_matches_effective_arbitration` 通过）。
- Kernel：`kernel_bridge_transactions.jsonl` 每笔含 permit 授权、完整控制记录（r3 1582 条含倒车回正/前进到位两阶段记录）、前后位姿、moved_m。车辆位移 16.345 m 与逐轮位姿变化一致（2.858+4.118+9.370）。
- CARLA 运动：机载视频帧 434 张/运行、控制台日志、最终照片（run6 SHA `7fba3cab…` 与报告一致）佐证。

## 5. 最终泊车判定（独立复算）

`src/vln/carla/parking_verdict.py:126-220` + `parking_geometry.py:439-486` 实现核验，
并用**独立实现**（不导入项目模块）以末状态 (-9.484,-21.217,-176.45°) 复算：

| 项 | 报告 | 独立复算 | 判定 |
|---|---|---|---|
| 四角坐标 | (-11.924,-22.310) 等 | 完全一致 | ✓（5.006×1.88 m 真实 footprint 旋转） |
| 四角在多边形内 | 是 | 是 | ✓ |
| 最小边界净空 | 0.08 m | **0.080 m**（边 0/3 对南线 y=-22.39） | ✓ > 0.05 m 阈值 |
| 距 bay 中心 | 0.079 m | 0.079 m | ✓（相对预定中心 (-9.5,-21.14)） |
| 航向误差 | 3.55° | 3.55° | ✓（跨 ±π 归一化正确） |

- 判定为 9 项独立必要条件（目标身份/位置/航向/footprint/停稳/稳定/无碰撞/无未解决安全停止/**Kernel completed**），任一失败 `ok=false` 并列明原因（`parking_verdict.py:181-195`）。
- 输入来源可信：末状态为真实 CARLA 读数；速度/漂移来自 20 tick 连续采样（`carla_vln_navigate.py:748-775`，max_speed=0、drift=0）；碰撞来自真实 `sensor.other.collision`（`:2397-2429`，事件列表为空）；Kernel 状态来自 Host 响应。
- **run3 为活体反例**：几何全部达标但 Kernel 失败 → `ok=false`（reasons 含 `kernel_execution_completed`），证明判定不被"车辆看似到位"欺骗。
- 测试覆盖每个失败路径、±π 回绕、南线越线、5° 通过/6° 拒绝（`test_carla_parking_verdict.py`，已复跑通过）。
- **0.08 m 净空评估**：计算正确（边缘对边缘距离，非中心距离）；多边形为 07C 视觉标定的保守值（2.5 m 宽，标定不确定度 ±0.15 m），报告 §9.1 已如实披露该净空处于标定不确定度内。此为已知局限，不构成对现实停车安全的声明，亦不应据此放宽或否决。

## 6. 路线、控制器、安全距离与 Kernel bridge 修改

- **路线（D1）**：用真实图模块复算——A* 唯一路线 `w4→w5→w6→w7→w8→park_entry→park_slot` 全长 **19.03 m**（报告一致）；入位弧最大需求转角 **40.12°**（<45° 可行）、R=3.56 m；对 07A 实测障碍点的离线 footprint 净空 **0.858 m**（`underground_carpark_parking.py` + `parking_geometry.evaluate_path` 复算）。`w8→w9`、`w9→goal` 死端边在泊车场景确实移除（`underground_carpark_parking.py:69-80`，w8 邻接仅 park_entry/w7），旧 `goal→park_slot` 63.36° 不可行弦已删除。
- **控制器（D2）**：`parking_track_command`（`parking_control.py:216-288`）= 曲率前馈 + 有符号横向误差（左为正）+ 航向阻尼，符号约定经解析推导并与真实运行数据交叉验证（r3 首步 steer=+0.388 恰为车辆偏路线右侧 0.26 m 的左向纠偏，量级与 `-cross_gain·signed_lateral` 一致）；默认前馈增益 0.2→0.0 有 07B 实测依据（注释 `parking_control.py:58-62`）；`path_curvature_at_s` 起点短后向窗口改前向窗口（`parking_geometry.py:236-248`）。控制沿仲裁路线点运行，无硬编码终点；测试覆盖纠偏方向、起点曲率、±π 回绕（复跑通过）。
- **安全距离（D3）**：`stop_distance_m=1.0` 仅出现于 runner :840/:930（末端对齐两阶段）与 :1191（泊车段循环）及标定脚本 `carla_parking_dock.py:542`；行驶段 `_drive_segment` 的两处 safety_check 与 Kernel 预检**均未传该参数**，默认 `3.0+speed` 保持（`carla_parking_nav.py:388,419-421`）。物理一致性：末态前保险杠距西墙 ≈2.42 m > 1.0 m，不矛盾；泊车段逐 tick 保留前后向射线（reverse 阶段射线从后保险杠反向发出，`carla_parking_nav.py:409-417`）、地面探针、07A 障碍 0.2 m footprint 净空、碰撞传感器、0.35 m/s 限速（r3 记录含每步 `safety_min_hit_m/static_clearance_m/collision_count` 字段）。该修改解决"距墙 2.6 m 而行驶阈值 3.0 m 必然提前停"的冲突，未允许穿越障碍。
- **Kernel bridge（E）**：`kernel_bridge.py:395-448`——事务对象保留完整车辆结果（JSONL 1582 条记录实证），Host 响应仅返回摘要（status/pre/post/stopped/stop_reason/moved_m + 8 个验证键）；摘要与事务经 request_id/intent_id 关联；异常路径 status=rejected 并记录；`completed` 必须同时 `stopped=true`（:390-393）。失败不会被摘要截断掩盖：run3 中超限响应 → Host `capability-invocation-failed` → 判定 `kernel_execution_completed=false` → PARTIAL，链路实证。
- **末端倒车回正/前进到位**：`carla_vln_navigate.py:778-1028` 两个有界阶段（≤400/700 步、行进 ≤2.4/3.2 m、超时 30/40 s），每步全安全门，位于**同一 Kernel 调用内**、属于仲裁路线 `park_entry→park_slot` 的执行细节；无绕过仲裁行为。

## 7. 测试复现情况

| 项 | 报告 | 本机复现 |
|---|---|---|
| 场景/控制/几何/判定 4 文件 | 45 passed | **45 passed** ✓ |
| Kernel bridge | 10 passed | **10 passed** ✓ |
| 全 `tests/vln` | 1061/2/3 | **2 failed, 1061 passed, 3 skipped** ✓（2 失败仍为既有 `images/` 12≠4 数量断言，与本任务无关） |
| 全 `tests/integration` | 68/162/0 | **68 passed, 162 skipped, 0 failed** ✓（未设 `VLN_KERNEL_HOST_EXE` 时；今日早间设该变量时为 151/79/0，两种环境均 0 失败） |
| "停车+仲裁+控制+轮次联动+bridge 125 passed" | 125 | **未精确复现**：文件子集未指明，我用 8 个相关文件得 105 passed（全过）；非实质差异 |

## 8. 必须修复的问题与非阻塞事项

**必须修复：无。**

非阻塞事项：
1. **车位边界标定不确定度**（已披露）：多边形为 07C 视觉估计（2.5 m 保守宽、±0.15 m），最终 0.08 m 净空处于该不确定度内；结论限于 CARLA 保守多边形判定，不得外推为现实停车安全认证。
2. **记录性数字不一致**：`underground_carpark_parking.py` 模块 docstring 写 park_entry y=-17.54、直线 1.76 m，常量实为 -17.74，报告写 1.94 m；实际几何由 `build_forward_right_arc` 与图定义生成（已直接复算验证），docstring/报告数字仅为描述性出入，建议后续修正文字。
3. **三运行结果逐位相同**系确定性同步仿真 + 同一几何控制律所致（已用仿真时钟差 246 s 排除复制），报告已如实解释；其证明力为"该场景可复现"，非统计稳健性。

## 9. 明确未验证的范围

- 真实 Autoware/ROS 2、倒车入库、入口/坡道、真实道路与真实车辆（报告已披露为范围限制）；
- 高分辨率运动相机 RenderThread 稳定性（DEMO-01 遗留，本次未复现亦未声称修复）；
- 1.0 m 泊车停止距离对其他地图/车辆的普适性；
- 任何生产安全认证。

## 10. 结论

**接受 DEMO-02 的 `PASS` 声明（ACCEPTED_WITH_NOTES）**，适用边界：在 CARLA
UndergroundCarPark B1 场景中，由真实 Taichu 三轮决策、现有仲裁与 Kernel 执行链、
确定性低速底层控制完成的 nose-in 前进入位；三次验收运行的证据真实、独立、可追溯，
最终判定与车辆真实几何一致，安全机制未被削弱。
