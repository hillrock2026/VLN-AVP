# M1-VLN-CARLA-DEMO-04B-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-27
- 评审对象：`M1-VLN-CARLA-DEMO-04B-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-04B-RESULT.md`，证据 `docs/evidence/carla-demo-04b/`；对照 DEMO-04 PARTIAL 评审）
- 评审方式：只读源码/证据核验 + 独立几何复算 + 定向/全量测试复跑；未修改文件、未触碰服务、未执行车辆实验
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）；`parking_verdict.py` mtime 10-27 10:48（未被本任务修改）

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

上一阶段 PARTIAL 的关键缺口——第二次障碍后的真实恢复执行与最终泊车——已在最终代码上
以真实 CARLA 运行闭环：B 四轮真实模型/三次 Kernel 执行/两次真实中断/阻塞边贯穿/
第二绕行真实执行 10.564 m 至 bay 03 并通过 9/9 独立泊车判定（终态几何逐值经本机
独立复算确认）；C 的无安全路线安全拒绝真实成立（PARTIAL 为预期状态）；A 基线在
最终代码上回归通过。未发现任何安全边界绕过或阈值放宽。Notes 为标定不确定度、
报告数值笔误与检查设计噪声，均不影响验收结论。

## 2. A/B/C 核验结果

| 目标 | 原始证据 | 独立核验结果 | 裁决 |
|---|---|---|---|
| **A 基线回归**（`baseline_final`，run `…T131051Z`） | 3 轮真实响应 id 互异（全 RIGHT，usage 各异）、3 笔 Kernel completed（2.858/4.118/9.370 m）；终态 (-9.484,-21.217,-176.450°)；`parking_verdict.ok=true`（0.079/3.550/0.080） | 与 DEMO-02/04 基线数值一致；36/46 检查中 10 个失败均为 B/C 专属不适用项（延续已知检查设计噪声）；基线不经过第二绕行节点，**未**将其计为第二绕行证据 | **成立** |
| **B1 第一次中断与恢复**（`continuous`，run `…T130207Z`） | r2 主锥桶 actor 49（世界角点正确）注入帧 33637（观察 33635 之后）→ `safety_precheck` 0 位移 0 Kernel；r3 新帧 33666 真实 RIGHT；净空审计 `w6→w7` 0.002 m blocked、`w6→bypass_r1` 0.582 m 可通行；仲裁选 `w6→bypass_r1`；Kernel tx r03 completed | 与 DEMO-03 已验证链同构，全部字段对齐 | **成立** |
| **B2 第二次运动中障碍** | `secondary_mid` 锥桶 actor 53 于 (-1.928,-17.069)（=旧绕行边 edge-s=3.8，与离线计算点一致）注入帧 33986（Kernel 驱动 r3 运动中，记录在 `execution.mid_segment_obstacles`）；tx r03：`status=completed, stop_reason=obstacle, segment_success=False`，moved **5.029 m**，停于 (-2.307,-13.442,-57.142°) 速度 0 | 停止由真实安全门产生；`completed`（Kernel invocation）与 `segment_success=False`（段失败）正确分离；`collision_events=[]` | **成立** |
| **B3 第二次新观察与真实决策** | r4 新帧 34017（与 33666 互异）；`http://127.0.0.1:8100` HTTP 200、`ZDTaichu5.0-9B`、`chatcmpl-2392bc14030d4`、finish=stop、usage 883 tokens、原始输出 RIGHT | 输出真实且被解析为 RIGHT，实际影响选边（bypass2_east 为 RIGHT 类入口） | **成立** |
| **B4 阻塞审计、仲裁与第二次恢复** | round-4 净空审计：`bypass_r2` 0.001 / `w6` 0.002 blocked，`bypass2_east`/`bypass2_left` 0.485 可通行；恢复起点 = 最近节点 `bypass_r1`（匹配距离 0.133 m，实测停车姿 -57.142°）；仲裁选 `bypass_r1→bypass2_east`；Kernel tx r04 route=`[bypass_r1,bypass2_east,park_join2,park_slot]` **与仲裁一致**，completed，moved **10.564 m**（与位姿弦长独立复算一致）；无 `off_route`、未重复被阻塞边 | 恢复证据回填（本任务修复）在 `result["recoveries"]` 两条记录（after_round=2/3）中逐字段与 `rounds[i].recovery` 及事务一致：obs 帧 33666/34017、selected/route_changed/executed/moved/kernel 状态/goal_reached 全部为真实执行值 | **成立** |
| **B5 最终独立泊车判定** | 终态 (-9.384,-21.285,177.778°)；9/9 通过 | **独立复算**：四角 (-11.922,-22.127)… 与记录逐位一致、均在多边形内；最小净空 **0.069**（>0.05 阈值）；中心距 **0.186**（<0.25）；航向误差 **-2.222**（<5°）；20 tick 稳定 max_speed 0/drift 0；碰撞 0；阈值未改（`parking_verdict.py:65-75` 未变） | **成立** |
| **C 无安全路线安全拒绝**（`no_safe_route`，run `…T130634Z`） | 第三锥桶 actor 67 (3.8,-17.4) 注入帧 44856（r4 观察 44879 之前）；净空审计 `bypass2_east/left` 0.003、`bypass_r2` 0.001、`w6` 0.002 全 blocked；r4 新帧真实 Taichu 输出 **LEFT**；仲裁 `no_compatible_route`（LEFT 类边 `bypass2_left` 亦 blocked）；`executed=False`、无 Kernel；车辆保持 (-2.307,-13.442,-57.142°) 速度 0；碰撞 0；`parking_verdict.ok=false` 如实 | `no_safe_route_refused_without_motion=true`（通过）；`--no-route-redecision` 仅禁用重决策（元数据 `enabled: not args.no_route_redecision`），预检/仲裁/阻塞过滤未关闭；PARTIAL 为预期安全拒绝 | **成立（目标为安全拒绝，通过）** |
| **D 最小运行确认** | `minimal_confirm/confirm.json`：server 0.10.0、`UndergroundCarPark`、28 spawn、16 actors、全节点地面 5.801–5.802 m（对照 DEMO-04 failed_5 的 7.0/6.635 异常）、ego 真实落位、相机帧 8365（1280×720） | 世界恢复有据；B/C/A 帧号区间互斥且时序正确（B 33542–34017 → C 44404–44879 → A 55709–55910），无证据混淆 | **成立** |

## 3. B 的关键闭环（对上一阶段缺口的直接回答）

- **两次障碍中断**：✓ 真实（主锥桶预检阻塞 + 运动中锥桶 obstacle 停止，均有 actor/帧号/安全记录）。
- **两次新观察与真实 Taichu 决策**：✓ 新帧 33666/34017 互异、真实 HTTP 响应 id、RIGHT 输出实际参与选边。
- **阻塞边正确传播**：✓ 两次审计数据完整；重决策/仲裁均排除 blocked 边（r4 未重复 `bypass_r1→bypass_r2`）。
- **第二次新路线真实执行**：✓ Kernel 事务路线=仲裁路线=`[bypass_r1,bypass2_east,park_join2,park_slot]`，10.564 m 真实位移、无 off_route。
- **最终独立泊车成功**：✓ 9/9 判定通过，终态几何全部独立复算吻合。

## 4. 安全边界

未发现任何绕过或弱化：预检在两次中断中均真实拦截/停止；仲裁与重决策排除阻塞边；Kernel
事务授权且路线与仲裁一致；碰撞传感器全程为空；泊车判定阈值未修改
（0.25 m/5°/0.05 m/0.02 m/0.05 m 维持）；Kernel `completed` 仅作执行证据之一，独立
判定仍拒绝失败态（C 的 `ok=false`、中间失败的如实记录佐证）。恢复证据回填写入的是
真实执行字段（`carla_vln_navigate.py:3573-3590`），无法把未执行标记为成功——
`continuous_failed_checks` 恰是该缺陷的反向证明（真实泊入被误判 PARTIAL，修复方向
是补全证据而非掩盖失败）。

## 5. 直接相关的代码与测试

- **恢复证据回填**（`carla_vln_navigate.py:3573-3590`）：按 `after_round` 匹配回填
  真实字段；前后对照运行（`continuous_failed_checks` 的 recoveries 全 None vs
  `continuous` 的完整记录）直接证明修复。
- **生成预算**：`--max-new-tokens` 默认仍 1800（argparse 未改）；重决策客户端以
  `max(4096, args.max_new_tokens)` 为下限（`:3177`，附 1800 空输出注释）。这是生成
  预算而非安全阈值；解析器仍拒绝无效输出——`continuous_failed_token_budget` 中
  completion=1800/正文空 → `model_output_invalid VisualDecisionParseError` 的真实
  记录证明失败路径诚实。
- **测试复现**：定向（route_recovery+scene+arbitration）**47 passed**；全量
  `tests/vln` **2 failed, 1071 passed, 3 skipped**，与报告逐字一致；2 个失败仍为
  既有 `images/` 12≠4 数量断言，与本任务无关。
- 报告数值笔误（非阻断）：§4.1 "双入口 0.95 m"——实际 round-4 审计为 **0.485 m**
  （两者均远高于 0.2 m 阈值，结论不变）；其余数值（0.582/0.002/5.029/10.564/
  判定五项）全部与原始证据一致。

## 6. 未解决问题

**本任务核心验收项无未解决问题。** 已知限制（均非阻断）：

1. bay 03 边界仍为视觉标定（±0.15 m 不确定度）；B 的 0.069 m 净空在该不确定度内
   ——对保守多边形的几何判定成立，不构成现实停车安全声明（沿用历次评审口径）。
2. B1 侧别判定可能翻转（B 第 4 轮 RIGHT、C 第 4 轮 LEFT）；双入口覆盖两种方向，
   w4 首轮翻转时系统安全拒绝（历史 failed_3）。
3. 恢复轮需 4096 token/360 s 生成预算，默认 1800 会空输出（已披露）。
4. 无障碍/不适用场景下 B/C 专属检查记 failed 而非 N/A 的检查设计噪声（延续既有）。

## 7. 结论

**是。** DEMO-04B 已把上一阶段 PARTIAL 的关键缺口转化为最终代码上的真实 CARLA
运行证据：第二次障碍中断后的真实恢复沿 `bypass_r1→bypass2_east→park_join2→
park_slot` 执行 10.564 m 并完成 bay 03 泊入，独立判定 9/9 通过（终态几何逐值经
独立复算确认）；C 的安全拒绝与 A 的基线回归同样在恢复后的世界上真实成立。
裁决 `ACCEPTED_WITH_NOTES`（notes 为上述已知限制与一处报告数值笔误）。
