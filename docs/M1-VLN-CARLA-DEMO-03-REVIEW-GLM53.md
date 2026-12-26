# M1-VLN-CARLA-DEMO-03-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-CARLA-DEMO-03-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-03-RESULT.md`，证据 `docs/evidence/carla-demo-03/`）
- 评审方式：只读源码/证据核验 + 离线仲裁与几何独立复算 + 定向测试复跑；未修改文件、未触碰服务、未执行车辆运行
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）；`Agent-Kernel/` 今日无改动；runtime_host 未被本任务触碰

---

## 1. 总体裁决：`ACCEPTED_WITH_NOTES`

三项实验主张均成立：真实障碍触发安全停止、新观察后真实 Taichu 重决策、经真实净空
过滤的东侧绕行由 Kernel 真实执行并完成 bay 03 泊入；无安全路线时正确安全拒绝。
未发现阻断性缺陷。Notes 为一处报告数值笔误与 baseline3 时间顺序的有限残余缺口（均已界定）。

## 2. 分项裁决

| 实验 | 裁决 | 一句话依据 |
|---|---|---|
| A 无障碍基线（baseline3） | **成立（PASS）** | 3 轮真实模型 + 3 次 Kernel completed、正常路线、独立判定 ok（0.079 m / 3.55° / 0.08 m）；时间顺序缺口见 §5-N2 |
| B 真实障碍中断与恢复（recovery3） | **成立（PASS）** | 8 个环节全部有原始证据并经独立复算/离线复现（§3） |
| C 无安全路线（no_safe_route） | **成立（预期安全拒绝，PARTIAL）** | 双真实锥桶、`no_compatible_route`、无被阻塞路线执行、车辆安全停止、清理干净 |

## 3. 核心主张核验表（B：recovery3 为主目标）

| # | 主张 | 证据文件/字段 | 核验结果 | 裁决 |
|---|---|---|---|---|
| B1 | 真实锥桶 actor 存在 | `recovery3/result.json → obstacles/obstacle_injection`：`static.prop.trafficcone01`，actor id 402，(-4.0,-15.6,5.9)，`spawned=true`，injected_frame 7014819 | `_spawn_demo_obstacle`（`carla_vln_navigate.py:308-350`）为真实 `world.try_spawn_actor`；锥桶坐标进入 `_RUN_EXTRA_OBSTACLES` 参与全部净空检查（`:225-226`） | 成立 |
| B2 | 注入时序在模型/仲裁后、预检前 | `obstacle_injection` 记录了第 2 轮已完成的 `selected_edge=[w6,w7]` 与观察帧 7014817；注入帧 7014819 = 恢复记录 `pre_state.snapshot_frame` 7014819 | 代码位置 `carla_vln_navigate.py:3096-3150` 位于当轮仲裁之后、`_execute_segment_via_kernel`（:3182）之前；帧号链 7014817（观察）→ 7014819（注入=预检）证明障碍在执行前真实出现 | 成立 |
| B3 | 安全停止真实发生 | `rounds[1].execution`：`initial_safety.blocked=true, min_hit_m=0.0`；`executed=False`、`moved_m=0.0`、`kernel.called=False`、pre==post (-5.597,-9.639) | 全路线走廊预检 `_parking_precheck_plan`（:229-264）从 s=3.0 起沿线发 `path_origin_s` 射线（起点 3.0 m 避免命中自车，`baseline` 失败迭代为该修复的实证）；Kernel 事务仅 2 笔（r1/r3），第 2 轮确无 Kernel 调用 | 成立 |
| B4 | 恢复使用新观察 + 真实 Taichu 再决策 | r3 frame **7014848** ≠ 失败帧 7014817；`request.url=127.0.0.1:8100/v1/chat/completions`、HTTP 200、`response_model=ZDTaichu5.0-9B`、`server_response_id=chatcmpl-f1244038194740f8a9d53daf`；原始输出 `RIGHT/RIGHT`；恢复提示词含"不要重复被安全预检拒绝的直行路线" | 三轮 response_id 互异；新帧 SHA 关联（`recovery.failed_image_sha256` ≠ r3 帧）；静态探针 `probe/model_at_w6_obstacle.json`（真实锥桶 352 + 真实请求 chatcmpl-cf80131…）独立佐证模型在 w6 障碍场景输出 RIGHT | 成立 |
| B5 | 阻塞过滤真实生效 | `recovery_blocked_edges`：w6→bypass_r1 **0.793 m**（未阻塞，worst 障碍 (-7.0,-19.41)）、w6→w5 **0.012 m**、w6→w7 **0.012 m**（均阻塞于锥桶 (-4.0,-15.6)） | `_blocked_candidate_edges`（:267-305）对每个出边做真实 `path_clearance`（0.1 m 采样，0.2 m 阈值）；本机离线复算同数据得 0.793/0.012/0.002 一致；仲裁侧 `route_arbitration.py:491-492` 将 blocked 边排除出 `matches_direction`（非仅诊断），`compatible` 集合不含阻塞边 | 成立（报告数值笔误见 N1） |
| B6 | 选边由真实状态决定、无硬编码 | 离线复现（最终图、w6 位姿、RIGHT）：无阻塞 → 选 `w6→w7`（末端切线 -20.5° 优于绕行 -36.5°，差 16°>5° 无歧义）；w7/w5 阻塞 → 选 `w6→bypass_r1` 且路线为 `[w6,bypass_r1,bypass_r2,park_join,park_slot]`；三边全阻塞 → `no_compatible_route`（reason 字符串逐字一致） | 与 recovery3 r2/r3、no_safe_route r3 的实际仲裁输出完全一致；`blocked_edges` 双向加入集合（:384）防反向绕过 | 成立 |
| B7 | 恢复路线真实执行 | Kernel 事务 `carla-02-r03-req-7014850`：`authorized=true, status=completed`，route=`[w6,bypass_r1,bypass_r2,park_join,park_slot]`，moved **12.228 m**；`recovery_segment_override` 扩展段节点使整条绕行路线单次 Kernel 调用执行（:3152-3168） | 位姿链 (-5.597,-9.639)→(-9.482,-21.233)；锥桶未被移除（末态净空检查仍含 30 个障碍、worst (-7.0,-19.41)，锥桶 (-4.0,-15.6) 在集）；机载视频/最终照片（frame 7016883）佐证 | 成立 |
| B8 | 最终泊车有效 | `parking_verdict.ok=true`，九项全过；(-9.482,-21.233,-176.813°)、中心距 0.095 m、航向 3.187°、净空 0.079 m、20 tick 稳定（max_speed 0/drift 0）、碰撞 0、Kernel completed | **独立复算**（自写几何代码）：四角 (-11.929,-22.311)… 与记录逐位一致、净空 **0.079**、中心距 **0.095**、航向 **3.187** 全中；判定阈值与 DEMO-02 完全一致（`parking_verdict.py:65-75`：0.25 m/5°/0.05 m/s/0.02 m/0.05 m，未放宽） | 成立 |

## 4. A / C 补充核验

**A（baseline3）**：run_id `…T054429Z`；3 轮真实响应 id 互异、3 笔 Kernel completed
（位移 2.858/4.118/9.370 m，总计 16.345 m）；路线 `w4→…→park_entry→park_slot`；
判定 ok（0.079/3.55/0.08，与 DEMO-02 相同）；37/40 检查通过，3 个失败项
（`obstacle_injection_real_actor` 等）为障碍实验专属检查在无障碍基线下的不适用项（见 N3）。
时间顺序：baseline3（05:44）早于 recovery3（05:58）前的最终调优（park_join 汇入、
成功距离 0.12 m）。影响评估：① 判定阈值未变（代码核实）；② `PARKING_SUCCESS_DISTANCE_M=0.12`
（`carla_vln_navigate.py:188`）只是入位循环的跳出触发（更严而非更宽），非判定阈值；
③ recovery3 已在最终代码下覆盖车位弧后缀 + 最终对齐 + 判定；④ 离线复现证明最终图下
无障碍 w6+RIGHT 仍选 w6→w7（正常路线选择未被绕行边改变）。残余缺口：正常走廊
（w6→w7→w8→park_entry）全程驾驶未在最终代码下重跑——已披露、影响有界。

**C（no_safe_route）**：双真实锥桶（actor 412 @(-4.0,-15.6) 正常路线、413 @(-3.47,-19.24)
绕行段）；r2 预检阻塞（executed=False、无 Kernel）；r3 新帧 7022101 真实模型 RIGHT →
仲裁 `no_compatible_route`（"no reachable unblocked edge from 'w6' has turn class RIGHT"），
无 selected、无执行、无 Kernel；车辆 (-5.597,-9.639) 速度 0、碰撞 0；
`cleanup.leftover_vln_actors=0`、设置恢复。`--no-route-redecision` 与安全拒绝目的相符：
r3 仅发出本轮一次观察请求，未发起第二次重决策请求（redecision 未触发），报告已披露该限制。
**安全拒绝为预期行为，裁决为成立。**

## 5. 阻断性问题与非阻塞事项

**阻断性问题：无。**

非阻塞事项：

- **N1 报告数值笔误**：§3.1/§3.3 称东侧绕行净空 "1.012 m"。可验证数值为：运行内恢复过滤
  **0.793 m**（对全部 29+1 障碍，与 `recovery_blocked_edges` 及本机复算一致）与离线
  仅锥桶 **1.131 m**（`path_clearance` 复算一致，报告 §2 的 1.131 正确）。"1.012"
  未出现在任何已核验证据中；定性结论（绕行可通行 >0.2 m、正常边阻塞 ≈0.01 m）不受影响。
- **N2 baseline3 时间顺序残余缺口**：正常走廊全程未在最终代码下重跑（报告已披露）；
  经 ①阈值未变 ②recovery3 覆盖入位后缀/对齐/判定 ③离线仲裁复现三点缓解，风险有界。
- **N3 基线检查噪声**：无障碍基线中 3 个障碍实验专属检查记为 failed 而非 N/A，
  使 baseline3 显示 37/40；建议后续将这些检查在无障碍模式下跳过（记录性，不影响裁决）。
- **N4 已披露限制复认**：障碍注入为固定参数实验 CLI hook；绕行使用 B1 开放 bay-15
  区域非标线车道；320×180/5fps 低分辨率相机（RenderThread 稳定性未复验）；仅 CARLA 仿真。

## 6. 历史测试失败相关性

两个失败 `test_image_input.py::test_existing_repository_image_summary`、
`test_server_client.py::test_the_four_repository_images_are_all_loadable` 仍为
`images/` 实际 12 张 vs 期望 4 张的数量断言（本机复跑断言输出 `assert 12 == 4` 实证）。
`images/` 文件时间戳为 10-16/17，DEMO-03 代码与证据不写入该目录——**与本次改动无关**，
为既有历史问题，非阻断。

## 7. 测试复现情况

| 项 | 报告 | 本机复现 |
|---|---|---|
| 停车场景/仲裁（scene+arbitration） | 35 passed | **35 passed** ✓ |
| 定向 7 文件（scene/control/verdict/geometry/arbitration/bridge/recovery） | 92 passed | **92 passed** ✓ |
| 完整 `tests/vln` | 1064/2/3 | **2 failed, 1064 passed, 3 skipped** ✓ |
| `tests/integration` | 68/162/0 | **68 passed, 162 skipped, 0 failed** ✓ |

新增测试内容核验：`test_carla_carpark_parking_scene.py` 含绕行几何/R/净空、正常边
阻塞→绕行被选、两边阻塞→拒绝等用例；本机离线仲裁复现（§3-B6）独立重现了三种选边
行为，与测试意图一致。单元/几何测试不等于真实闭环——真实闭环证据见 §3 各行。

## 8. 未能独立验证的主张

- 报告 §3.1 的 "1.012 m" 数值来源（无对应证据文件；N1）。
- Taichu 进程 PID 5699 的宿主细节（报告自述环境信息，非本任务行为主张，无需核验）。
- 高分辨率相机 RenderThread 稳定性（报告明确未重新验证，未声称修复）。

## 9. 结论

**接受 `M1-VLN-CARLA-DEMO-03`（ACCEPTED_WITH_NOTES）**。主目标（真实障碍中断 →
安全停止 → 新观察 → 真实 Taichu 重决策 → 真实净空过滤绕行 → Kernel 执行 → bay 03
泊入 → 独立判定通过）的每一环均有可追溯原始证据并经独立复算/离线复现佐证；
无安全路线场景按设计安全拒绝并如实裁决 PARTIAL；DEMO-02 泊车判定阈值未被放宽。
适用边界：CARLA 仿真、实验 CLI 障碍注入、B1 开放区域绕行、低分辨率相机配置。
