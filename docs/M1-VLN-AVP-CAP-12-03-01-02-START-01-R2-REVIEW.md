# M1-VLN-AVP-CAP-12-03-01-02-START-01-R2-REVIEW
# START-01-R2 真实 CARLA 运行结果独立评审

评审时间:2026-11-10。Branch `cap-07b-06-final-parking`,HEAD `74036d0c`。
只读评审:未修改任何源码/测试/配置/evidence,未执行 Git 写操作,未启动/停止/重启任何服务,未创建 Session,未发送 Intent,未执行车辆运动。执行了 evidence 读取、生产函数只读复算、离线 pytest、一次只读 CARLA 客户端查询(仅 get_world/get_actors)。

---

## 1. Final Verdict

## PARTIALLY_ACCEPTED

**成立的结论**(全部经独立复算):

- R2 是真实 CARLA 0.10.0 / UndergroundCarPark 运行,证据链完整自洽(§2)。
- Connector 真实进入生产执行路径:`route_points[0]` 逐字节等于实测 pre_state,407 步控制记录沿 5.6367m 计划路线推进,同一 `route_points` 供 projection/safety_check/SegmentMonitor/Pure Pursuit 使用。
- 报告的 connector 几何数值(lead-in 2.0、cross 0.7028、minR 3.661、steer 39.336°、clearance 1.87、deviation 0.7028≤1.0)全部复算吻合。
- R1/R2 对照(同一定义、同一坐标系)成立:connector 把 lead-in 横向误差从 0.248m 降到 0.066m,终端位置误差从 0.5508m 降到 0.1071m,航向误差从 −8.158° 改善到 −2.026°,越界从 0.545m 降到 0.107m。
- 失败层定位正确:不是几何、不是转向饱和、不是监控误判——是终端低速航向收敛不足 + 越过终点后目标在后的死区,由 overshoot 门有界制动。
- 安全闭环正确:双条件拒发 STOP_SUCCESS(位置达标 14 步内航向均 >1.5°)、`terminal_overshoot`→SAFE_STOP、下游阶段全部未执行、`parking_completed=false`、Session DESTROYED、零碰撞、零残留 actor。

**不成立的结论**(与原始证据矛盾):

- **"真实 Taichu 推理一次,耗时 86.765s" 不准确。** `planner_bridge_stderr.log` 记录 **3 次**模型调用:44.77s(raw 109 字符)、77.93s(raw 101)、86.74s(raw 172)。86.765s 只是**被接受的最后一次**(`planner.model_duration_seconds=86.765`,`raw_output_chars=172` 与第 3 次调用 raw_chars=172 匹配);前两次对应 `visual_recovery.attempt_count=2`(target_not_visible ×2)。总模型耗时约 209.4s。R1 实际也有 2 次调用(76.7s + 54.1s)。
- **"lead-in=2.0m、fraction=0.40 是唯一满足 3.3m 最小半径约束的候选" 不成立。** 全空间穷举(生产 `_connector_candidate` + `_audit_terminal_path`,R2 实测 pose):主半径门(≥3.3m)下共 **8 组**可行——(1.5, 0.35/0.40/0.45/0.50)、(1.75, 0.35/0.40/0.45)、(2.0, 0.40/0.45)。选择 (2.0, 0.40) 是"最长 lead-in 优先、同长取更大半径"策略的正确结果(2.0 下 3.661 > 3.429),但"唯一"说法错误。且更短的候选摆动更小:(1.5, 0.35) 切向摆动 12.6° vs 当前 15.5°。"2.25m 在主门不可行"属实(最好 3.255m < 3.3);注意 (2.25, 0.45)=3.054m 在 3.0m fallback 层其实可行,只是搜索先在 3.3 层命中即返回。

**无法完全验证/定位的项:**

- 3 条 `ERROR: failed to destroy actor 1060/1056/1057 : std::exception` 的**打印源不在本仓库任何 Python 代码中**(全仓库精确串搜索无命中;结构化 `destroy_actors` 收集 dict 不打印)。结果已旁证:结构化 cleanup `destroy_errors=[]`、`leftover_vln_actors=0`,且当前只读查询 CARLA 世界 0 车辆、0 传感器、无 id≥1000 的 actor。归类为**stderr 可观测性不一致**(来源在仓库外,可能为桥接子进程/客户端库),非真实销毁失败。

---

## 2. Evidence Integrity

检查的文件与关键证据位置:

| 文件 | 关键内容 | 核对结果 |
|---|---|---|
| `start01_lateral_r2/result.json` (6.7MB) | 顶层状态、407 步 records、cleanup、session_closure | 全部提取复算 |
| `start01_lateral_r2/scenario_config.json` | 配置副本 | 与 configs 当前文件一致 |
| `start01_lateral_r2/run.log` | bridge 授权/完成、destroy 错误行、SAFE_STOP 摘要 | 读取 |
| `start01_lateral_r2/planner_bridge_stderr.log` | 3 次模型调用延迟 | 读取(推翻"一次推理") |
| `start01_lateral_r2/trace.jsonl` (88 spans) | span 结构(session_id 一致) | 抽查 |
| `approach/result.json` | PARTIAL / TERMINAL_POSE_NOT_REACHED | 一致 |
| `approach/approach_endpoint_plan.json` | 正常 planner 输出(非 forced) | `forced=false`、无 override |
| `approach/kernel_bridge_transactions.jsonl` | **恰 1 条**事务 | authorized=true→completed,moved 5.709 |
| R1 同名文件 | 对照复算 | 未被修改(mtime 19:13,早于 R2) |

事实核对:Session `cap12-03-01-start01-lateral-r2` 贯穿 goal/binding/approach;`scenario_config_hash=66b4818c…fb14` 与 R1 相同且独立重算一致;实际 spawn/pre_state `(-3.503, -11.61, -82.993°)` 与 R1 相同;kernel_host SHA `7b128b8a…` 与 R1 逐字节一致;`validation_approach_endpoint_override=None`;运行窗口 15:47:25Z–15:52:11Z 与文件 mtime(23:47–23:52 本地)吻合。真实运行判定:CARLA 帧号 65771211→65771694 连续推进、407 步实时控制记录含逐步变动的物理量——非离线模拟可伪造的结构。

NOT_VERIFIED:无(Taichu 服务内部日志、Kernel host 内部日志未读,但其行为经 bridge 事务与 session 状态间接证实)。

---

## 3. Connector Implementation Review

- **起点真实**:`route_points[0]=(-3.503,-11.61)` 与 `_state_metadata` 实测 pre_state 相等;起点切向 −83.74°≈实测 yaw −82.99°(Bezier 起点切向精确等于 start yaw,离散首段差来自采样)。
- **几何正确**:三次 Bézier fraction=0.40,join (-4.0,-15.19),终点 (-4.0,-17.19),末端切向 −90.000°(C1 于直线)。曲率峰值在 s≈1.8m;切向摆动 −83.7°→−105.5°(vertex 21)→−90°。
- **审计真实且全路径**:`evaluate_path` 覆盖 connector+lead-in+终点直线(上轮评审注入实验证明中段障碍可拒绝);`minR=3.661/steer=39.336°/clearance=1.87/deviation=0.7028` 与离线复算逐位一致。
- **同一路线贯穿执行**:records 的 `progress_m` 最大 5.637 = 计划 route_length 5.6367;`lookahead_m` 全程为 parking 参数(1.2–2.5,基 1.5)。
- **overshoot 谓词正确**:`longitudinal_m > 0.10` 只在路径末端成立;connector 阶段任意中间点纵向为负,不会误触发(上轮已穷举验证;本次 407 步记录中触发点在 +0.10 之后)。
- **双条件保持**:monitor `arrival_radius=0.05`+`heading 1.5°`;R2 中位置≤0.05m 连续 14 步(heading −2.184°..−2.027°)均未发 STOP_SUCCESS——门限未被放宽,失败未被掩盖。
- **一个真实的行为特性(非缺陷但塑造了失败形态)**:车辆越过 endpoint 后 lookahead 目标被 clamp 在车后方,`alpha≈−180°`、`steer≈0`,而油门仍 0.12,车辆以 ~0.14 m/s 无修正爬行约 7cm,直到 `terminal_endpoint_passed` 在 +0.10m 触发制动。死区有界(设计如此),但说明"位置达标、航向未达标"时控制器没有任何"就地修正/提前停止"策略——这正是方向 A 要回答的空间。

---

## 4. R1 vs R2 Quantitative Comparison

独立复算(同一 endpoint 局部系、同一 `terminal_pose_errors` 定义;R1 用其 466 步 records,R2 用其 407 步):

| 指标 | R1(复算) | R2(复算) | 报告值一致性 |
|---|---:|---:|---|
| spawn/pre_state | (-3.503,-11.61,-82.993°) | 同 | ✓ |
| connector | 无 | used=true, L=2.0, f=0.40 | ✓ |
| lead-in 起点横向 | **+0.248m** | **+0.066m** | ✓(报告 0.252/0.066) |
| lead-in 起点航向误差 | −3.225° | −4.350° | ✓ |
| 1.0m 前 横向/航向 | — | +0.017 / −3.553° | ✓(采样点差 ≤0.03m) |
| 0.5m 前 | — | +0.001 / −2.998° | ✓ |
| 最近点 | pos 0.0014,head **−8.099°** | pos 0.0020,head **−2.028°** (step 393) | ✓ |
| 最终 | 0.5508m / −8.158° | 0.1071m / −2.026° | ✓ |
| 纵向越界 | +0.545m | +0.107m | ✓ |
| 直线段航向演化 | **−3.2° → −8.2°(恶化 4.9°)** | **−4.35° → −2.03°(收敛 2.32°,1.14°/m)** | 报告未给 R1 演化 |
| max cross-track | 0.7030m(即起点偏移,从未收敛) | **0.164m** | 报告 0.164 ✓ |
| max \|steer\| | 0.900(**饱和**) | 0.833(**零 tick ≥0.89**) | ✓("非饱和"成立) |
| yaw−切向 最大差 | — | 11.44° @ s≈1.82m | 报告 11.09°(其口径或不含 lead-in 边界;同量级) |
| 结束 | stuck | terminal_overshoot | ✓ |
| moved | — | 5.709m | ✓ |

R1 直线段航向恶化源于 0.25m 横向需在 1.5m 内切掉(跟踪牺牲航向);R2 横向已小,直线段用于收敛航向——两者机制不同,直接可比性成立(同定义、同坐标系)。

---

## 5. Terminal Failure Root Cause

分层(附置信度):

1. **几何层:不是原因(高置信)**。39.34°<45°、clearance 1.87m、deviation 0.703≤1.0;路径被完整执行。
2. **跟踪层:次级因素(高置信)**。横向跟踪优秀(0.164m);但车辆以 ~0.49m/s 穿越 3.7m 半径曲率,yaw 滞后路径切向最大 11.44°,带着 −4.35° 进入直线——这是**跟踪动力学滞后**,不是曲线几何错误(曲线末端切向精确 −90°)。报告"切向摆动是主要来源"的表述应精确为:**穿越速度下的 yaw 跟踪滞后**;切向摆动幅度(15.5°)只是该滞后的诱因之一。
3. **终端控制层:主因(高置信)**。2.0m 直线、~0.15m/s、parking lookahead 1.53m 下,航向收敛率仅 1.14°/m(且在接近终点时因目标 clamp、alpha 增大到 4.9°、steer 升至 0.41 而加速到 ~1.8°/m)。最近点缺口仅 **0.53°**(2.028 vs 1.5);车辆"差 0.1–0.2m 跑道"完成收敛。越过终点后 alpha≈180°、steer≈0、油门 0.12 的死区爬行 +0.03→+0.107m,由 overshoot 门制动。
4. **监控/制动层:行为正确(高置信)**。双条件拒成功、overshoot 有界制动、失败如实分类与传播。无掩盖、无误判。

结论:**R2 失败 = 跟踪滞后带入 −4.35° 入口误差(次要)+ 终端低速航向收敛能力不足(主因)**;证据足以区分这两层(407 步含 steer/alpha/lookahead/v 的完整曲线),不足以不经离线复现就断言某个具体修复参数必然收敛 0.53°。

---

## 6. Safety and Session Closure

- Approach 失败 → `stop_reason=terminal_overshoot` → `TERMINAL_POSE_NOT_REACHED`,`segment_success=false`,run 状态 SAFE_STOP ✓。
- 下游未执行:`stage_results` 仅 GOAL_UNDERSTANDING/TARGET_BINDING/APPROACH;alignment/entry/refinement/final 目录为空壳,`final.verifier/gate=null` ✓。
- `parking_completed=false`,`completion_level=[]` ✓;未伪造成功。
- Kernel:恰 1 条 bridge 事务(authorized→handler finished→completed),无第二次运动授权;Session `close_succeeded=true, state_after_close=DESTROYED, close_reason=SAFETY_STOP` ✓。
- 无碰撞(全 evidence 无 collision 事件);当前 CARLA 世界 0 车辆/0 传感器/0 vln actor ✓。
- teardown 3 条 destroy 错误行:打印源不在仓库(未定位);结构化 cleanup 与世界终态证明 actor 已清除——**可观测性不一致,而非掩盖销毁失败**。不升级为独立任务,建议后续把该 stderr 归属到具体子进程并纳入结构化记录(可选)。

---

## 7. Minimal Engineering Recommendation

**建议方向 A(终端航向收敛),且必须先做一个有限的离线对照实验。**

依据:
- 缺口仅 0.53°,且实测收敛在接近终点时**正在加速**(alpha 2.0°→4.9°,steer 0.17→0.41,距饱和 0.9 余量充足)——增加终端段控制权威的边际收益有直接数据支撑。
- 方向 B 的杠杆经穷举证明有限:更长 lead-in(≥2.5m)几何不可行(minR<3.0、steer>45°);同族更短候选(如 1.5/0.35,摆动 12.6°)以牺牲收敛跑道为代价(1.5m×1.14°/m=1.7°<所需 ~2.5°);换曲线族(单调曲率/五次)改动面大且引入新审计问题。B 的真实收益来源("降低入口 −4.35°")更便宜地来自**降低 join 速度**——这本身是 A 类速度日程参数。
- A 的两个最小实现(均为既有机制的参数化,不新增控制器):
  - **A-lookahead**:仅在 `start_connector_used` 的 terminal 段把 `lookahead_min` 从 1.2 降到 0.8–1.0(粗算 alpha=4.5° 时 steer ≈0.6–0.67,仍远离 0.9;0.6 则逼近 0.84,不建议首试);
  - **A-slowdown**:terminal 段 `goal_slowdown_distance_m` 从 1.5 提到 ≥2.5(覆盖 connector 末端),以更低速度过曲率、降低入口滞后。

**前置离线对照实验(必做,因为本次评审自建的运动学重放未能对 R2 标定成功,已弃用,不作为依据)**:构建以 R2 407 步 records 为真值的重放校验(先逐位复现 R2 的 heading/steer/速度曲线,标定有效 yaw 响应因子),再在重放中对比:现状 / A-lookahead(0.8、1.0)/ A-slowdown(2.5m)/ A 组合 / (对照)B(1.75,0.35)。各自测量 §9 指标。重放不达标者不得进入 R3。

风险与守恒:A 变体只改 terminal 段参数,不触碰 45°/clearance/deviation/双条件门限;lookahead 缩短的已知风险是低速航向振荡与横向偏差,须在重放中同时检查 cross-track 与 steer 饱和 tick。

---

## 8. Required Changes and Non-Changes

**必须修改的代码:无**(本次运行无安全缺陷;失败是能力不足而非错误)。

**可选(按优先级):**
1. 方向 A 的 terminal 段参数化 + 离线重放校验工具(§7)。
2. 修正运行报告的模型调用计数(3 次而非 1 次)——文档准确性。
3. 归属并结构化那条 stderr destroy 打印(可观测性)。
4. (远期备选)connector 末端曲线族重设计——仅在 A 的重放与 R3 仍不达标时启动。

**明确不应修改:**
- STOP_SUCCESS 双条件(0.05m/1.5°)、terminal 容差(0.10m/1.5°)、45° steer 上限、0.2m connector clearance、1.0m deviation、3.3/3.0m 半径门、overshoot 0.10m 检测;
- overshoot→SAFE_STOP 语义与失败传播链;
- FinalParkingVerifier/ParkingCompletionGate 及全部下游门限;
- 不将本次 SAFE_STOP 改判为任何形式的成功。

---

## 9. Verification Criteria(下一次离线验证)

沿用现有硬门限(不得新造):min radius ≥3.3m(主)/3.0m(fallback)、steer ≤45°、clearance ≥0.2m、deviation ≤1.0m、terminal 双条件 0.10m/1.5°、monitor 0.05m/1.5°、overshoot >0.10m 制动、SAFE_STOP 传播。

新增量化指标(对照 R2 实测基线):

| 指标 | R2 实测 | 重放通过标准 |
|---|---:|---|
| join(lead-in 起点)航向误差 | −4.35° | 目标 ≤ −2.5°(slowdown 变体)/不劣于 −4.5°(其余) |
| 终端航向收敛率(直线段) | 1.14°/m | 在 pos≤0.05m 窗口内收敛至 ≤1.5° |
| 最近点航向误差 | −2.028° | ≤1.5°(即 STOP_SUCCESS 可达) |
| 最近点位置误差 | 0.002m | ≤0.05m(维持) |
| 停止后纵向越界 | +0.107m | ≤0.10m 且触发前无死区爬行 >0.10m |
| max cross-track | 0.164m | ≤0.25m(不因缩短 lookahead 恶化) |
| steer 饱和 tick(≥0.89) | 0 | 保持 0 |
| 双条件 STOP_SUCCESS | 未触发 | 重放中出现触发点 |
| SAFE_STOP 路径 | 有效 | 失败注入时仍 SAFE_STOP(回归) |

重放工具的自验收标准:对 R2 原参数重放,join 航向、最近点航向、最终位置三项与实测误差 ≤15%(否则标定不成立,不得用于选型)。

---

## 10. Final Conclusion

1. **R2 真实执行,证据充分**(帧号推进、407 步实时控制记录、唯一 Kernel 事务、Session 生命周期、独立世界终态核查)。
2. **Connector 真实进入生产执行路径**(route_points[0]=实测 pose;projection/safety/monitor/控制同一路线;执行里程=计划里程)。
3. **Connector 显著改善了 R1 的问题**:lead-in 横向 0.248→0.066m,终端位置 0.5508→0.1071m,航向 −8.158→−2.026°,越界 0.545→0.107m,并由无界 stuck 变为有界受控失败。
4. **R2 仍失败的原因**:以 0.49m/s 过曲率带入 −4.35° 入口航向滞后(次要),终端 2.0m 直线上低速航向收敛率不足(1.14°/m),最近点差 0.53° 未达 1.5°;越过后目标在后的死区由 overshoot 门正确制动——失败层在**终端控制**,不在几何、安全或监控。
5. **最小且有证据的下一步**:方向 A(terminal 段 lookahead_min 0.8–1.0 与/或 goal_slowdown ≥2.5m),实施前先做以 R2 records 为真值的离线重放对照(含 B 变体对照)。
6. **无需修复既有代码**;需要一个有限的离线对照实验来在 A 的参数变体间选择并验证,再进入 R3 真实运行(届时仍需用户单独授权)。
