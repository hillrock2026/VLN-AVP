# M1-VLN-CARLA-DEMO-04-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-CARLA-DEMO-04-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-04-RESULT.md`，证据 `docs/evidence/carla-demo-04/`）
- 评审方式：只读源码/证据核验 + 离线几何与仲裁独立复算 + 定向/全量测试复跑；未修改文件、未触碰服务、未恢复 CARLA 世界、未执行车辆运行
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）

---

## 1. 最终裁决：`PARTIAL`

按本任务裁决标准：基线与第一次中断/恢复链已获真实运行证明；第二次真实中断、新观察、
真实模型再决策与基于真实净空的仲裁均已证明；**第二次恢复的执行未完成**（两次真实
尝试分别因重决策缺阻塞过滤与初始航向不收敛而安全停止）；最终第二绕行代码仅有
静态/测试/离线几何支持，**无真实 CARLA 运行证据**；C 无安全路线实验未执行。实施
报告自报 `BLOCKED`，但其证据足以确认部分功能成立，故功能验收裁决取 `PARTIAL`
（环境阻断不误判为代码缺陷，端到端未验证也不夸大为成功）。

## 2. 核心主张核验表

| 主张 | 证据位置 | 核验结果 | 裁决 |
|---|---|---|---|
| 1. 基线泊车通过 | `baseline/result.json`：3 轮真实响应 id 互异（全 RIGHT）、3 笔 Kernel completed（2.858/4.118/9.374 m）；终态 (-9.489,-21.218,-176.452°)；`parking_verdict.ok=true`（0.079 m/3.548°/净空 0.079） | 判定独立成立；36/46 检查中 10 个失败均为 B/C 专属不适用项（见 N1）；基线在第二绕行定型前运行（报告已披露，基线路由不使用第二绕行节点） | **成立** |
| 2. 第一次障碍恢复通过 | `continuous_failed_2/_4` 前 3 轮：r2 主锥桶（actor 472/493，注入于仲裁后预检前）→ `safety_precheck` 零移动零 Kernel；r3 新帧真实 RIGHT → 恢复 `eligible` → 真实净空审计 → 仲裁选 `w6→bypass_r1` → Kernel 事务 authorized/completed，实际执行 5.029 m | 链路每一环有原始证据；第一次绕行**执行真实开始**，其未走完是第二次障碍按设计中断的结果（完整绕行→入位已在 DEMO-03 recovery3 证明） | **成立**（附上述语义界定） |
| 3a. 第二次中断真实发生 | `obstacles[secondary_mid]`：`static.prop.trafficwarning` actor 476/497，`phase=mid_segment`，Kernel 驱动运动中注入（frame 8545283/8624912）；r3 Kernel 事务 `stop_reason=obstacle`、`segment_success=False`、moved 5.029 m；停于 (-2.307,-13.442,-57.142°)、速度 0 | 中途注入记录在 Kernel 执行段内（`execution.mid_segment_obstacles`），停止由真实安全门触发并保留 Kernel 证据 | **成立** |
| 3b. 新观察 + 真实 Taichu 再决策 | r4 新帧 8545314/8624943（`frame_changed=true`、SHA 互异）、`http://127.0.0.1:8100` HTTP 200、真实 response id；failed_2 输出 RIGHT、failed_4 输出 LEFT | 两次运行第 4 轮模型方向不同，证明非回放 | **成立** |
| 3c. 路线仲裁真实发生 | r4 `arbitration`：failed_2 `no_compatible_route`（当时新入口仅 LEFT 类）；failed_4 选中 `bypass_r1→bypass2_left`；候选中 `bypass_r2`/`w6` 均被真实净空标 blocked；恢复记录 `post_motion_blocked_stop`、`attempt=2/max=2`、node `bypass_r1`（匹配距离 0.133 m） | 阻塞边来自真实 `path_clearance` 审计；`recoveries` 两条（pre_execution + post_motion）与报告一致 | **成立** |
| 3d. 第二次恢复实际执行成功 | failed_2：重决策（当时未传 blocked_edges）选中被阻塞旧边 → 执行预检再次停止（moved 0、无 Kernel）；failed_4：执行 0.855 m 后 `off_route`（(-1.598,-13.92,-46.193°)）→ 安全停止 | 两次均 PARTIAL、`parking_verdict.ok=false`、失败检查如实记录（`second_recovery_used_a_new_route` 等） | **不成立**（如实披露） |
| 4. 代码修复在静态/测试层面成立 | 见 §4 | 四项修复均有直接代码+测试证据；两项离线数值未精确复现（见 N2） | **大体成立** |
| 5. 最终连续恢复尚未证明 | 最终代码无任何真实运行；`continuous_failed_5` 因世界异常在起点拒绝行驶（`waypoint_validation`：w5/w6/w7 floor_z=7.0/7.0/6.635 无效 vs 其余 5.801） | 报告对"已完成真实中断/再决策 vs 未完成第二次恢复执行 vs 未执行 C"的区分与证据一致 | **成立**（即该限制确实存在） |
| 6. 安全边界未被绕过 | failed_2 r4：被阻塞旧边被重决策选中后**仍被执行预检拦截**（0 位移、无 Kernel）——安全门在重决策缺陷存在时依然有效；全部 Kernel 事务 route 与仲裁选择一致；泊车判定阈值未变（DEMO-02 数值）；所有中断/失败状态速度 0、碰撞 0 | 未发现绕过 | **成立** |

## 3. 真实运行与静态验证的区分

**已由真实 CARLA 运行证明**：基线端到端泊车（DEMO-04 运行器）；第一次障碍的预检
阻塞、新观察、真实再决策、仲裁选绕行与 Kernel 绕行执行；第二次障碍的运动途中真实
注入与安全停止；post-motion 恢复触发、第二次新观察/模型/仲裁；两次第二次恢复尝试
的安全失败（含"重决策曾选阻塞边被预检拦停"与"66° 初始航向差导致 off_route"两个
根因的真实暴露）。

**仅有代码/测试/离线几何支持**：最终第二绕行（以实测 -57.142° 为起点的 R3.5 切向
弧 + 东/南环线 + park_join2 汇入）与双入口机制。本机离线复算确认：双入口仲裁在
实测停车姿下 LEFT→`bypass2_left`、RIGHT→`bypass2_east`，旧边（bypass_r1→bypass_r2、
bypass_r1→w6）按锥桶点位标记 blocked——与报告 §2 离线结果一致；`turn_metrics`
在图实际点集上 min_radius=3.5 m ≥ 3.0 可行（报告 3.1 未精确复现，可行性结论相同）；
保守点集净空 0.481 m（报告 0.59，差异源于第二锥桶点位/点集假设，两者均 >0.2 m，
结论相同）。**低速跟踪器能否沿该几何收敛仍未被真实运行检验**——failed_4 的
off_route 根因正是初始航向收敛，切向弧设计在静态层面回应了它，但这是设计推断，
不是运行证明。

## 4. 已确认的修复（有直接证据）

1. **post-motion 恢复触发**（`route_recovery.py:85-189`）：`executed=True` 且
   `stopped=True` 且 `stop_reason ∈ {obstacle, clearance_margin}` →
   `post_motion_blocked_stop`；保留预执行拒绝族；预算/节点/≥2 可达边前置条件不变。
   运行证据：failed_2/_4 的 `recoveries[1]`。测试：`test_post_motion_*` 4 项。
2. **重决策 blocked_edges 透传**（`route_redecision.py:595`）：修复 failed_2 根因；
   测试覆盖（47 项中含重决策回归）。
3. **候选 A* 排除立即回退边**（`route_arbitration.py:490-497` + `waypoints.py:280-331`，
   双向排除）：修复"经被绕过边回退的虚假可达性"；测试
   `test_astar_can_exclude_an_immediate_backtrack_edge`。
4. **bbox 世界角点修复**（`carla_vln_navigate.py:366-395`）：用请求位姿变换角点而非
   刚生成 actor 的 `get_transform()`。**运行证据直接对比**：failed_2 primary 锥桶
   `world_corners` 为局部坐标（[-0.478,-0.478]…），failed_4 已是世界坐标
   （[-4.478,-16.078]…）；failed_2 的 `mid_obstacle_was_ahead_of_the_moving_vehicle`
   检查失败即该 bug 的另一表现，failed_4 通过。
5. **Kernel 合法停止返回 completed + 独立 segment_success**（tx 证据：r3
   `status=completed, stop_reason=obstacle, segment_success=False`）：保持 Kernel
   证据链的同时不伪造段成功；泊车判定仍要求 kernel completed 且拒绝时如实失败
   （failed_2 verdict reasons 含 `kernel_execution_completed`）。
6. **第二绕行 + 双入口几何**（`underground_carpark_parking.py:164-256`）：切向弧
   中心置于航向左侧 R3.5、38°（-57.142°→-19.1° 复算一致）；双入口共享路径、
   仅末端切线不同；park_join2 取 DEMO-02 弧 s=6.0；离线仲裁/几何复算通过。

测试复现：定向（route_recovery+scene+arbitration）**47 passed**；全量 `tests/vln`
**2 failed, 1071 passed, 3 skipped**——与报告逐字一致；2 个失败仍为既有 `images/`
12≠4 数量断言（文件时间戳 10-16/17，本任务不写入该目录），**与本任务无关**。

## 5. 未完成事项

- **第二次恢复的端到端执行**（最终代码）无真实运行证据——需 CARLA 世界恢复后按
  报告 §6 的 B 命令重跑并满足其不降低的验收口径（两次真实中断、两次新观察/模型/
  仲裁、第二次恢复真实执行到 bay 03、`parking_verdict.ok=true`、0 碰撞）。
- **C 无安全路线实验未执行**（`--extra-obstacle-round` 机制已实现但未运行）。
- 最终代码下的 A 基线复跑（与 B/C 一并）。

## 6. 阻断问题

**无与既有序列直接相关的功能/安全缺陷。** 唯一阻断验收进展的是 CARLA 世界异常
（外部环境）：`continuous_failed_5` 的 `waypoint_validation` 证明 w5/w6/w7 地面探针
读数异常（7.0/7.0/6.635）而地图名正确——与"世界半损坏"一致；运行前校验正确拒绝
行驶（安全行为）。最小必要动作即报告 §5/§6：获授权后重载/重启 CARLA 世界并执行
B/C 真实运行。（报告声称的 `frame=0/actors=0` 无持久化工件，**未独立验证**，但与
上述证据相容。）

## 7. 非阻塞备注

1. **N1 检查设计噪声**：无障碍/无第二次中断运行中，B/C 专属检查记为 failed 而非
   N/A（baseline 36/46、failed 系列），延续 DEMO-03 已记录的问题。
2. **N2 离线数值未精确复现**：报告 min_radius 3.1（本机图点集 3.5）、保守净空 0.59
   （本机 0.481）、停车位姿预检 min_hit=3.51 m/地面 5.80 m（无持久化工件，未独立
   验证）。三者均为可行性/裕量描述，定性结论（≥3.0、>0.2 m、预检未阻塞）成立。
3. **N3 双入口解决范围**：双入口解决方向分类与航向匹配的"选择"问题；初始航向
   收敛由切向弧几何回应——两者共同构成修复，但均待真实运行检验。
4. **N4** failed_3（模型侧别判 LEFT 导致 w4 处 `no_compatible_route`）如实保留，
   说明 B1 双侧标识下的模型侧别不稳定性——与双入口设计动机一致。

## 8. 最终结论

DEMO-04 当前达到的功能边界：**真实连续两次障碍中断、两次安全停止、两次新观察与
真实模型再决策、基于真实净空的安全仲裁，以及第一次恢复的 Kernel 真实绕行执行，
均已在真实 CARLA 运行中成立；第二次恢复的执行收敛问题已被定位并给出有静态/测试/
离线几何支持的修复（第二绕行切向弧 + 双入口 + 三项链路修复），但该修复尚未经真实
车辆运行验证；C 实验未执行。** 裁决 `PARTIAL`：不因环境阻断误判代码缺陷，也不把
离线可行等同于真实成功；B/C 的最终验收需在 CARLA 世界恢复后完成。
