# M1-VLN-CARLA-DEMO-06A-REVIEW（GLM-5.3 独立评审）

- 评审日期：2026-10-28
- 评审对象：`M1-VLN-CARLA-DEMO-06A-EXEC`（报告 `docs/M1-VLN-CARLA-DEMO-06A-RESULT.md`，证据 `docs/evidence/carla-demo-06a/`）
- 评审方式：只读源码/证据核验 + 独立几何复算 + 定向与全量离线测试复跑；未修改文件、未调用模型、未执行车辆实验
- 实际 HEAD：`2d88614bff8ccef2897b8178bf30a2835166c8b0`（与报告一致）

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

四个可行场景（A/B/C/D→D2）全部有真实 Taichu + 路线仲裁 + Agent-Kernel + CARLA 的
闭环泊入证据，终态独立判定经复算成立，覆盖 2 个目标车位 × 多起点/多航向；D 的
模型空输出失败被正确拒绝并保留、D2 为独立新运行；E 在任何模型/执行之前 spawn 失败。
共享源码未修改（mtime 证明仅新增测试文件），安全阈值无变化，全程零碰撞。Notes 为
单次运行证据、bay11 余量小且多边形未独立标定、模型输出稳定性未证明（报告已如实声明）。

## 2. 核心结论表

| 项目 | 核验结果 | 证据依据 | 裁决 |
|---|---|---|---|
| **A**（w6/-49.42°→bay03，run `…T154620Z`） | 新运行（帧 1179xxx，异于 05A/05B）；2 轮真实 RIGHT（usage 488/1180）、2 Kernel；终态 (-9.488,-21.218,-176.458°)，判定 0.079/3.542/0.079；`collision_events=[]` | `A_bay03_w6/result.json` + Kernel JSONL；终态几何与 05A/05B 复算基线一致 | **成立** |
| **B**（w4/30°→bay03，`…T154825Z`） | spawn yaw=30.0 实录；2 轮真实 RIGHT、2 Kernel（4.861+11.418 m）；判定 0.079/3.540/0.078；0 碰撞 | `B_bay03_w4_yaw30/result.json` | **成立** |
| **C**（w4/30°→bay11，`…T155019Z`） | 2 轮真实 RIGHT；r2 仲裁 `w7→bay11_turn`、Kernel 7.195 m；判定 bay=bay11 0.103/3.598/0.053；0 碰撞 | `C_bay11_w4_yaw30/result.json`；与 05B bay11 运行同构但为独立新帧/响应 id | **成立** |
| **D2**（w4/0°→bay11，`…T155810Z`） | r1 真实模型 **LEFT**（真实侧别翻转）→ w4 无 LEFT 可行边 → `no_compatible_route` → **同帧重决策输出 RIGHT**（`redecision.outcome.directive.direction=RIGHT`）→ 选 `w4→w5` 执行 4.817 m；r2 RIGHT → `w7→bay11_turn` 6.496 m；终态 (-9.484,-16.037,-176.416°) **独立复算**：四角在 bay11 多边形内、净空 0.052>0.05、中心距 0.104<0.25、航向 3.584<5°；0 碰撞 | `D2_…/result.json` + 2 笔 Kernel 事务 | **成立** |
| **D 失败处理**（`…T155232Z`） | r1 正常（RIGHT，4.817 m）；r2 `finish_reason=stop`、**completion_tokens=4096（耗尽）**、`assistant_content=""`（reasoning 反复比较左右 B1 标识未产出结论块）→ `VisualDecisionParseError: model response is blank`；**无 Kernel 调用、无执行、车辆静止、0 碰撞**；判定如实 `ok=false`；原 run 独立目录保留未被覆盖 | `D_…/result.json`（r2 request 原始字段 + 仅 1 笔 Kernel 事务） | **成立** |
| **E 无效场景**（`…T155744Z`） | `error: spawn failed for vln_ego_01e at (-5.10,-9.90)`；无 rounds/无模型/无 Kernel/无碰撞——失败发生在一切执行之前；同节点 w6 在派生航向下有效（A 成功） | `E_…/result.json`；"静态几何冲突"归因合理但 CARLA 未返回原因（见 §4） | **成立（分类合理）** |
| **多起点多目标泛化** | bay03：w6/派生航向 + w4/30° 均成功；bay11：30° + 0° 均成功；两目标各用自身 spec（判定 `target_bay_id` 分别为 bay03/bay11 且 `target_identity=true`）；起点/yaw 真实生效（spawn 位姿实录）；D2 首轮 LEFT 证明方向由真实模型+重决策产生、无硬编码 | 场景矩阵 × 六份 result.json | **成立（限于已声明矩阵）** |
| **安全边界** | 六次运行 `collision_events` 全空或不存在；D 空输出在执行前拒绝；E 在运动前失败；共享源码 mtime 均早于本任务（runner 22:20 / verdict 22:15 / arbitration 22:17 / parking 模块 23:15，均为 05A/05B 时刻）→ 阈值与逻辑零改动；判定仍含九项必要条件 | mtime + 源码 + 运行记录；bay11 画线净空 0.052–0.053 m（终态对多边形）与静态净空（驾驶期 07A 障碍）为不同几何量，未混用 | **成立** |
| **测试与改动范围** | 仅新增 `tests/vln/test_carla_demo06a_scenarios.py`（mtime 10-28 00:01；3 函数参数化共 **7 passed** 本机复现）；全量：`tests/vln` **2 failed, 1084 passed, 3 skipped**（=1077+7 新增）+ `tests/integration` 68/162 → 合计 **1152/2/165** 与报告逐数一致；2 失败仍为既有 images 断言 | 本机复跑两目录 + 测试文件检查 | **成立** |

## 3. 关键证据核验

| 证据 | 支持主张 |
|---|---|
| 四份成功 `result.json`（rounds/request/redecision/arbitration/execution/parking_verdict）+ Kernel JSONL | A/B/C/D2 真实闭环、路线=仲裁、独立判定、零碰撞、均为新运行（帧/响应 id 互异且异于 05A/05B） |
| `D_…/result.json` r2 request（4096/空正文/ParseError）+ 仅 1 笔 Kernel 事务 | 模型输出失败在执行前被拒、失败证据保留 |
| `D2_…/result.json` r1 redecision（LEFT→RIGHT） | 方向非硬编码；重试为独立新 run |
| `E_…/result.json` error 字段 + 空 rounds | spawn 失败先于一切执行 |
| 文件 mtime（共享源码均早于 06A） | "未修改共享源码"主张成立 |
| 本机复跑（新测试 7 passed；vln 1084/2/3 + integration 68/162） | 测试数字内部一致 |

## 4. 未能独立核实的项目

- **E 的"静态几何冲突"具体原因**：CARLA 的 spawn 失败消息不含原因字段；失败本身、
  发生时机（先于模型/执行）与位置确证，"yaw 0 时车体与静态几何冲突"为合理归因
  （同位姿派生航向下有效），但无直接证据——按"证据部分支持"记录，不作为已确认事实。
- 模型输出稳定性：8192 token 复测成功仅为一次运行配置有效，报告已声明不作为稳定性
  证明（本评审同样不将其当作稳定性证据）。

## 5. 最终验收问题的直接回答

1. **四个 `PARKING_SUCCESS` 是否都有充分真实闭环证据？** 是——A/B/C/D2 均为独立新
   运行，含真实 HTTP 模型响应（id/usage/图像帧绑定）、真实仲裁（含 D2 的 LEFT→重决策
   RIGHT）、Kernel 事务路线与仲裁一致、独立判定通过且 D2 终态经本机几何复算吻合；
   全部零碰撞。
2. **多起点、多目标泛化是否成立？** 在已声明矩阵内成立：bay03 两个起点/航向、bay11
   两个航向、两目标各自 spec/判定几何贯通。仅有两个已标定目标不构成缺陷（报告未虚构
   第三目标，处理正确）。
3. **D/D2 失败与重试是否处理正确？** 是——D 的空输出被 `VisualDecisionParseError`
   拒绝、未执行、未复用上轮动作、证据保留并计入统计（NAVIGATION_FAILURE）；D2 为新
   run ID 独立复测成功。统计口径两说并存且清晰：**最终场景成功率 4/4（D2 为 D 的
   重试后最终结果）**；**首次尝试 3/4 成功 + 1 次模型输出失败后复测成功**——报告
   未混淆二者。
4. **E 是否有充分证据归类 `SCENE_INVALID`？** 分类合理：失败确证发生在 spawn 阶段
   （先于模型/仲裁/运动、零碰撞），且不计入分母的处理与"无效出生位姿"定义一致；
   仅"静态几何冲突"的物理归因未获直接证据（§4）。
5. **是否发现安全阈值放宽、绕过检查或错误泊车判定？** 否——共享源码零改动（mtime
   证明）、D 在执行前拒绝、E 在运动前失败、判定九项必要条件完整、Kernel completed
   未被单独当作成功（D 的 verdict 在 Kernel 已完成 r1 的情况下仍如实失败）。
6. **DEMO-06A 是否可以验收？** 可以，裁决 `ACCEPTED_WITH_NOTES`。
7. **是否存在阻碍本任务验收的具体问题？** 无。非阻断限制：单次运行证据（每格一次）；
   bay11 画线余量 0.052–0.053 m 且多边形未独立标定；w4/0° 位姿下模型 4096-token
   空输出风险（8192 复测成功≠稳定性证明）；bay11 障碍恢复未重测——均已在报告中
   如实披露。
