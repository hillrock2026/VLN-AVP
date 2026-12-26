# M1-VLN-CARLA-DEMO-08A-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-28
- 评审对象：`M1-VLN-CARLA-DEMO-08A-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-08A-EXEC-RESULT.md`，证据 `docs/evidence/carla-demo-08a/`）
- 评审方式：只读源码/证据核验 + 独立终态几何复算 + 延迟账本交叉核对 + 定向/全量测试复跑；未修改文件、未调用模型、未执行车辆实验
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

端到端主张完整成立：两次真实 CARLA 障碍中断（含一次运动途中中断）、两次障碍后的
**新观测帧**与真实 Taichu 重决策、基于真实净空审计的仲裁换路、Kernel 授权执行、
bay03 实际泊入与独立判定 9/9 通过——每一环均有原始证据，终态几何经本机独立复算
逐值吻合，延迟账本口径清晰且内部一致。本任务改动确认为纯时序插桩。Notes 为继承的
bay03 标定不确定度、无法逐行比对的 diff（以代码审查+测试+行为一致性替代）、以及
一处转向短时触及限幅的观察——均不影响结论。

## 2. 实际检查的文件与证据

`two_stops/result.json`（4 轮全部字段）、`latency_ledger.jsonl`（4 行）、
`kernel_bridge_transactions.jsonl`（3 笔）、障碍 actor 记录、
`two_stops_final_photo/final_parking_6109713.png`、`recovery/result.json`、
`carla_vln_navigate.py` timing 插桩代码（:2983/:3579/:4149 等）、07A/07B 测试
（mtime 未变）、定向 9 文件 + 全量 `tests/vln` 复跑。

## 3. 第一次障碍中断：**已证实**

- 真实 actor：锥桶 205（`static.prop.trafficcone01`，(-4.0,-15.6,5.9)，`spawned=true`，
  注入帧 **6106667**，bbox 世界角点正确）。
- **帧时序关键点核实**：r2 观察帧 **6106665 < 6106667**（模型看到的是障碍前图像，
  报告如实未将其计为障碍后决策）；注入记录含 r2 仲裁结果（注入在仲裁后、预检前）。
- r2：仲裁选 `w6→w7`（正常路线 `w4→…→park_entry→park_slot`），执行预检
  `safety_precheck` → `executed=false`、位移 **0.0 m**、无 Kernel（仅 r1/r3/r4 三笔
  事务）、车辆 (-5.597,-9.639) 速度 0。
- r3：**新帧 6106696**（> 注入帧，SHA 互异），真实 RIGHT
  （`chatcmpl-7151a1676d…`，613 tokens）；净空审计 `w6→w7` **0.002 m blocked**、
  `w6→bypass_r1` 0.582 m 可通行；仲裁选 `w6→bypass_r1`；Kernel tx
  route=`[w6,bypass_r1,bypass_r2,park_join,park_slot]` 与仲裁一致，真实执行 5.029 m。

## 4. 第二次障碍中断及重新观测：**已证实**

- 真实 actor：锥桶 207（(-1.928,-17.069,5.9)，`phase=mid_segment`，注入帧
  **6107016**，恰为旧绕行边 edge-s=3.8 的标定点）——在 r3 Kernel 驱动运动中注入。
- r3 Kernel 事务 `stop_reason=obstacle`、`segment_success=False`（合法停止与段失败
  正确分离），车辆停于 (-2.307,-13.442,-57.142°) 速度 0；`collision_events=[]`。
- r4：**新帧 6107047**（> 注入帧，四个观察帧 SHA 全部互异），**新请求/新响应**
  `chatcmpl-d1482e6314…`（1112 tokens）——非 r3 响应或意图复用；恢复记录
  `post_motion_blocked_stop`、node `bypass_r1`（匹配距离 0.133 m）。

## 5. 新路线选择、安全检查和实际执行：**已证实**

- r4 净空审计（真实 `path_clearance`）：`bypass_r1→bypass_r2` **0.001 m blocked**、
  `bypass_r1→w6` **0.002 m blocked**、`bypass_r1→bypass2_east` **0.485 m unblocked**
  ——三值与报告一致；被阻塞边在仲裁候选中 `matches=False`（既有机制）。
- 仲裁选 `bypass_r1→bypass2_east`；Kernel tx r4
  route=`[bypass_r1,bypass2_east,park_join2,park_slot]` **逐点=仲裁路线**，completed，
  真实位移 10.561 m 到达 park_slot；总位移 18.447=2.858+0+5.029+10.561 自洽。
- 路线由既有 A*/仲裁产生（机制与 DEMO-04B 同源，模型 4 轮真实 RIGHT + 审计数据
  共同决定，无硬编码迹象）。
- **全路线安全非仅看 0.485**：r4 全程 2632 条逐步记录——min 静态净空 **0.381 m**
  （>0.2）、min 前向射线 **1.327 m**、每步碰撞计数 0；off_route 未触发。

## 6. 最终泊车判定

**独立复算确认**（本机几何复算，bay03 多边形）：终态 (-9.383,-21.282,177.774°)
四角均在多边形内、最小边界净空 **0.071**（>0.05）、中心距 **0.184**（<0.25）、
航向误差 **-2.226**（<5°）——与记录逐值一致。**读取并确认记录一致**：稳定停止
20 采样 max_speed 0 / drift 0（`parking_stable_stop`）、`collision_events=[]`、
`target_bay_id=bay03`、`parking_verdict.ok=true` 9/9、最终照片帧 6109713 存在。
判定由独立终态逻辑产生（r3 的 Kernel completed 未阻止其 `segment_success=False`
与判定失败路径，机制既往已验证）。**未能复核**：无（各指标均可复算或对账）。

## 7. 延迟账本

- 账本 4 行与 `result.json → rounds[*].timing` 及报告表格**逐值一致**；模型 wall 合计
  38.474+43.232+31.182+55.583 = **168.471** 与 totals 精确相等；轮 wall 合计 198.646
  vs 任务 wall 200.928（差 2.28 s 为轮外启动/收尾，口径自洽）。
- 口径区分清楚：`model_wall_s`（客户端墙钟）= `model_generation_s`（服务端生成时长）
  + HTTP/客户端开销（0.13–0.17 s/轮），三字段分列。
- `stop_to_execution_s` 代码定义（:3586-3596）= 上一轮执行结束 → 本轮已授权执行
  开始，**包含**新观测+模型+仲裁+安全审计——报告解释准确，未冒充纯推理耗时
  （r4：57.784 中模型 55.583，如实拆分）。
- Kernel `transport_seconds`（0.580/2.558/19.998，账本 `kernel_transport_s` 一致）
  报告明确为"请求→响应总时长，无法拆分授权与行驶"，未称为纯运动时间；
  `not_separately_measured` 如实列出 GPU 时间/渲染占比/授权内部拆分三项未知。

## 8. 阻断问题与非阻塞 Notes

**阻断问题：无。** 未发现跳过安全检查、改阈值、强制选路、复用过期意图或绕过 Kernel。

Notes（非阻断）：
1. bay03 边界仍为视觉标定（±0.15 m 不确定度），0.071 m 净空处于该不确定度内
   （继承的已知限制，结论限于保守多边形定义）。
2. Runner 差异无法逐行比对（未跟踪文件、无基线快照）；以插桩代码审查（纯
   monotonic 计时写入，无决策分支）+ 全量测试 1090 通过 + 与既往已验证机制的
   行为一致性替代确认；`max_total_wall_seconds` 守卫经查为 06A 既有（D2 命令已用）。
3. r4 途中 |steer| 曾触及 0.9 限幅（在未改变的限幅内收敛，off_route 未触发）——
   记录性观察，非违规。
4. 单次主运行（另附单障碍 recovery 运行 PASS，其数值 151.178/128.145/15.937 与
   报告一致）；模型 4 轮均 RIGHT，侧别翻转路径未在本运行中行使（既往任务已验证
   拒绝路径）。
5. 07A/07B 测试与结论未被触碰（mtime 未变；bay11 SAFE_REJECTION 保持；全量通过）。

## 8bis. 测试

定向 9 文件（recovery/arbitration/redecision/scene/verdict/bay11 entry/07A/07B/
bridge）本机 **96 passed**，与报告一致；全量 `tests/vln` 本机 **2 failed, 1090
passed, 3 skipped** 精确复现（2 失败仍为既有 `images/` 12≠4 断言，与本任务无关）。

## 9. 最终验收意见

**DEMO-08A 可以验收（`ACCEPTED_WITH_NOTES`）。** 真实障碍中断（两次，含运动途中）、
障碍后新观测与真实 Taichu 重决策、安全约束下的路线切换（真实净空审计驱动的
`bypass2_east`）、Kernel 授权执行与 bay03 实际泊入形成完整、相互印证且可独立复算
的证据链；独立泊车判定 9/9 通过且终态几何经独立复核；本任务的时序改动为纯记录性
插桩，未触及任何决策、安全或判定逻辑；延迟账本口径诚实、内部一致。
