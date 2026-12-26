# M1-VLN-CARLA-DEMO-07A-REVIEW（GLM-5.3 独立评审，第二份）

- 评审日期：2026-10-28
- 评审对象：`M1-VLN-CARLA-DEMO-07A-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-07A-RESULT.md`，证据 `docs/evidence/carla-demo-07a/`）
- 评审方式：只读源码/证据核验 + 独立几何/拓扑复算 + 定向与全量离线测试复跑；未修改文件、未调用模型、未执行车辆实验
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）
- **文件说明**：`docs/M1-VLN-CARLA-DEMO-07A-REVIEW-GLM53.md` 是交付物尚不存在时的一次
  更早评审（裁决 INCONCLUSIVE，附注不追溯修改），本文件不覆盖它；本评审针对**现已存在**
  的交付物独立作出。

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

07A 报告主张的闭环类型是 **SAFE_REJECTION**（真实障碍中断 → 新观察 → 真实 Taichu
再决策 → 仲裁因唯一入口被真实净空阻塞而拒绝 → 零位移安全停止；**未泊入**），该主张
的每一环均有原始证据支持并经独立复算/复现；拓扑唯一性（bay11 仅有一条标定入口）经
图上独立验证成立，SAFE_REJECTION 是结构上必然且诚实的结果；独立泊车判定如实失败，
未以 Kernel completed 或模型方向替代成功；无生产代码改动（mtime 证明仅新增测试），
无安全阈值变化。限制：bay11 缺少第二标定路线使"障碍后恢复**执行**"在本任务中不可能
发生（报告如实披露并界定最小后续），这是能力缺口而非本任务缺陷。

## 2. 核心验收主张及证据

| 主张 | 证据 | 核验结果 | 裁决 |
|---|---|---|---|
| **真实模型闭环（A）** | 3 轮真实 HTTP 200 响应 id 互异（`chatcmpl-7890e8c7…/eb00321e3…/59a40608f884…`，usage 409/848/481）；r3 为**新帧 5199799**（`frame_changed=true`、`pre_state_matches_previous_post_state=true`、图像 SHA 绑定）；r3 另有一次**真实同帧重决策**（`chatcmpl-9a9007e2…`，806 tokens，输出 RIGHT） | 障碍后确有新的真实图像并实际参与两次模型决策；无 mock/缓存/固定输出迹象 | **已证实** |
| **路线与执行一致性（B）** | r1：RIGHT→`w4→w5`，Kernel tx（唯一一笔）route=`[w4..bay11_slot]`、moved 4.795 m、与仲裁一致；r2：RIGHT→仲裁选 `w7→bay11_turn` 但锥桶注入后预检 `safety_precheck` 拦截（`executed=false`、moved 0.0、**无 Kernel 调用**）；r3：`no_compatible_route` + 重决策 `arbitration_refused` → 无执行（`stop=arbitration_refused`） | 被拒绝意图均未进入运动执行；无预设恢复动作、无强制改道、无过期意图复用；轨迹（总位移 4.795 m = 仅 r1）与事务一致 | **已证实** |
| **障碍中断与恢复（C）** | 真实锥桶 actor 185（`static.prop.trafficcone01`，(-5.0,-14.9,5.9)，bbox 世界角点正确），注入帧 5199770 在 r2 观察（5199768）之后、预检之前；运行内净空审计：`w7→bay11_turn` 对锥桶 **0.003 m**（<0.2 m）blocked——本机独立复算锥桶角点 vs 入口路径同为 **0.003 m** | 障碍真实位于唯一入口路线上并触发安全停止；恢复依赖新观察+真实模型；恢复"无可行路线时正确拒绝"成立 | **已证实** |
| **拓扑唯一性（SAFE_REJECTION 依据）** | 本机图上复算：`bay11_slot` 唯一前驱为 `bay11_turn`，`bay11_turn` 的图入口为 `w7`；从 w7/w6/bypass_r1/bypass2_left/park_join2 出发的全部 A* 均经 `w7→bay11_turn`；排除该边后 `astar(w7→bay11_slot)=None`。bay03 绕行汇入 `park_join2`→bay03 弧，不构成 bay11 的净空验证路径 | 封锁唯一入口后 bay11 确实不可达；不加未标定绕行时 SAFE_REJECTION 是唯一正确结果；报告"没有强行制造成功"属实 | **已证实** |
| **bay11 独立判定（D）** | `parking_verdict.ok=false`：`target_identity=true`（bay11_slot/bay11）、距离 7.277 m、航向 113.731°、车体不在多边形内、`no_unresolved_safety_stop=false`、`kernel_execution_completed=false`；`collision_events=[]`；终态速度 0 | 判定未被安全停止或两次真实 RIGHT 误导；Kernel completed 未替代泊车成功（r1 Kernel completed 但判定如实失败）；无阈值放宽（共享源码零改动，mtime 证明） | **已证实** |
| **改动范围与测试（E）** | 仅新增 `tests/vln/test_carla_demo07a_obstacle.py`（10-28 08:48；3 项：锥桶封唯一入口/无路径/仲裁拒绝——本机 **3 passed**）；生产代码未改（全部源码 mtime 早于本任务）；全量本机复跑 `tests/vln` **2 failed, 1087 passed, 3 skipped**（=1084+3）+ integration 68/162 → 合计 **1155/2/165** 与报告一致；2 个失败为既有 images 断言 | 报告与实际改动、测试完全一致 | **已证实** |

## 3. 阻断问题

**无。** 未发现绕过路线仲裁、安全验证、Kernel 授权或独立终态判定的任何路径。最具说服
力的反证：第 3 轮**两次真实模型输出 RIGHT**（本轮 + 同帧重决策）均未能产生执行——
唯一 RIGHT 边被真实净空审计标记 blocked，系统宁可拒绝也不执行。

## 4. 不影响验收的限制（Notes）

1. **能力缺口（非本任务缺陷）**：bay11 无第二条经标定/净空验证的路线，故"障碍后
   **执行**恢复动作至泊入"在本任务中结构性不可能；报告将其界定为后续需设计并标定
   bay11 绕行（不得直接连接 bay03 绕行）——该判断与拓扑复算一致。
2. 本场景为单次真实运行；bay11 多边形仍为保守标定（不影响本任务，因为终态远在
   车位外，判定结论对几何不敏感）。
3. 既有 2 个图片数量断言失败保持不变（与本任务无关）。

## 5. 最终判断

- **真实模型驱动的障碍恢复闭环**：成立——但其闭环终点是**安全拒绝**而非泊入：真实
  障碍（0.003 m 净空）中断唯一入口 → 预检零位移拦截 → 新帧 + 两次真实 Taichu RIGHT →
  仲裁因 blocked 边拒绝 → 无执行、零碰撞、车辆安全停于 w7。
- **bay11 泊车成功主张**：报告**未主张**成功，且判定如实失败（ok=false，五项理由）；
  本评审确认其无任何把安全停止伪装为成功的路径。
- **对三个评审问题的回答**：① 有可信真实运行证据证明障碍中断、重新观察、真实模型
  再决策与仲裁拒绝（含一次真实重决策）；系统经 Agent-Kernel 仅执行了障碍前的第 1 段。
  ② 报告不主张成功泊入，独立判定诚实失败。 ③ 无任何绕过。裁决
  **`ACCEPTED_WITH_NOTES`**——已交付的证据完整支撑其声明的主张；唯一遗留（bay11
  绕行缺失导致的无法恢复执行）已被如实披露、定界为后续工作。
