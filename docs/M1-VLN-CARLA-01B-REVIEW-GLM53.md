# M1-VLN-CARLA-01B-EXEC 独立实施后评审（GLM-5.3）

- 日期：2026-10-24
- 评审对象：`M1-VLN-CARLA-01B-EXEC`（地下停车场连续路径规划与跟踪）
- 实施报告：`docs/M1-VLN-CARLA-01B-RESULT.md`
- 评审方式：只读检查源码、结果 JSON、轨迹图与截图、仓库变更；未启动或终止任何 CARLA 服务端，未运行任何驾驶脚本，未修改任何文件（本评审报告除外）。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

核心结论成立：车辆在真实 CARLA 0.10.0 `UndergroundCarPark` 地图上，从 (-20,-7) 出发连续行驶 232 个控制周期（严格 0.05 s 步长），完成直行与约 90° 右转，停在目标 (-4,-20) 附近 0.818 m 处，`stop_reason=success`。A* 规划、Pure Pursuit 跟踪、射线安全停止、超时终止、Actor 清理与 World Settings 恢复均有真实运行证据且与源码、报告三方一致。扣减原因仅为有限的覆盖缺口与非阻塞小问题（见第 7 节），无需重做任务。

## 2. 实际检查文件清单

- `scripts/carla_parking_nav.py`（789 行，逐行审查）
- `scripts/run_carla_parking_nav.sh`（65 行，逐行审查）
- `scripts/carla_parking_smoke.py`（设置恢复修改段，确认已改为快照恢复）
- `docs/M1-VLN-CARLA-01B-RESULT.md`
- `docs/evidence/carla-01b/result.json`（149 KB，含 232 条逐周期记录，逐项核验）
- `docs/evidence/carla-01b/check_paths.json`
- `docs/evidence/carla-01b/obstacle/result.json`（47 条记录）
- `docs/evidence/carla-01b/timeout/result.json`（80 条记录）
- `docs/evidence/carla-01b/repeat/result.json`（2×232 条记录）
- 截图/轨迹图：`run1_01_start.png`、`run1_02_turn.png`、`run1_03_stop.png`、`run1_trajectory.png`、`obstacle/run1_trajectory.png`、`timeout/run1_trajectory.png`、`repeat/run1|run2_trajectory.png`（经视觉模型核验）
- `git status --porcelain`（确认无已跟踪文件修改）

证据分级：**[源码]** 源码直接确认；**[运行]** 现有运行数据支持；**[截图]** 截图辅助支持；**[报告]** 仅报告陈述、未独立核实。

## 3. 核心验收项逐项结论

| 验收项 | 结论 | 证据级别 | 依据 |
|---|---|---|---|
| 可达目标得到合法有序路径 | 通过 | 源码+运行 | `astar` 实现正确（欧氏边权+欧氏启发式，可采纳）；`check_paths.json` 5/5：可达路径为 11 节点有序链、相邻边全部存在于 `EDGES` |
| 不可达/非法输入明确失败 | 通过 | 源码+运行 | `isolated`→`no_path`、`invalid_start`、`invalid_target` 均实测；失败分支在进入驾驶循环前返回，不生成虚构路线 |
| 真实连续完成直行+转弯+到达 | 通过 | 运行 | 232 条记录 t 严格等间隔 0.05 s；每步位移均不超运动学包络（max(dist−v·dt)=0.001 m，无传送）；x: −20.00→−3.80、y: −7.00→−18.77 连续推进 |
| 到达判定基于真实位姿 | 通过 | 源码+运行 | `dist_goal<1.2` 用运行时位置计算；成功还要求制动后最终误差 ≤2.0 m（实测 0.818 m）；航向变化 −88.716° 由首末真实 yaw 计算 |
| 前方障碍安全停止 | 通过 | 源码+运行 | 障碍场景实测：射线命中距离 5.78→5.55 m 逼近阈值 3.0+v 后触发，`stop_reason=obstacle`，停于 x=−16.586（车头距障碍面约 4.8 m），终速 0；不依赖 collision sensor |
| 卡住/超时终止 | 超时通过；stuck 源码已实现、运行证据不足 | 源码+运行 | 超时场景实测：`--max-sim-seconds 4`，80 步、t 达 6.45 s（起点+4.0 s）后 `timeout` 并真实制动至 0；`stuck` 分支（3 s 后 v<0.5 且 5 s 进度<0.2 m）无专门场景，按实标记未实测 |
| Actor 清理 | 通过 | 源码+运行 | 4 份 result.json 的 `cleanup_after.leftover_actors` 与每 run `leftover_actors` 均为 0；`destroy_leftovers` 只清理 `vln_*` role actor，不触碰无关 actor |
| World Settings 恢复 | 通过 | 源码+运行 | 运行前快照 6 字段，`finally` 中恢复；4 份 JSON 中 `settings.before == settings.after` 均为 True（数据化验证） |
| 连续重复运行 | 通过 | 运行 | repeat：2 次均 `success`，232 步、误差 0.818 m、每次运行后 leftover 0 |
| 01A smoke.py 恢复逻辑修改 | 通过 | 源码 | `Runner.close()` 已改为恢复 `original_settings` 快照，不再无条件切回异步（消除了 01A 评审注记） |

## 4. 名义路线真实运行证据核对

报告主张 vs `result.json` 原始数据（全部 **[运行]** 一致）：

| 主张 | result.json | 一致性 |
|---|---|---|
| 地图/版本 | `map_loaded: Carla/Maps/UndergroundCarPark`，`server_version: 0.10.0` | 一致 |
| 起点/目标 | start_pose (-19.999,-7.001)、goal (-4,-20) | 一致 |
| 路径 | start→w1→…→w9→goal（11 节点），长度 26.251 m | 一致 |
| 232 步 × 0.05 s | 232 条记录，t=3.126→14.676，相邻差全部恰为 0.05 | 一致；11.6 s 为控制环仿真时间，`sim_seconds=12.2` 含制动段，两者区分正确 |
| 最终位置/误差 | final (-3.814,-19.203)，goal_error 0.818 m（hypot(0.186,0.797) 复算吻合） | 一致 |
| 航向变化 | yaw 0.006→−88.71，变化 −88.716° | 一致 |
| 停止原因/终态 | `success`；final speed 0.0；制动 1.0 | 前两项一致；"制动 1.0"由源码 `brake_to_stop` 支持，final_pose 未记录 control 字段 **[源码]** |
| 遗留 Actor 0、设置恢复 | 两项检查均 True 且为真实读数 | 一致 |

数据内部自洽性核验 **[运行]**：速度曲线 0→峰值 3.68→刹车段后归零；`progress_m` 单调（0→25.02）；`cross_track` 最大 0.45 m（未触发 2.5 m 偏航阈值，也未误触发任何安全停止）；`ground_z` 采样 212 组全部为 5.80±0.002 m（真实地板，非硬编码——不同采样点出现 5.800/5.801/5.802 三个值）；前向射线 226/232 步无命中、最近命中 6.75 m（远端墙体，未超 3.0+v 阈值，无误停）；转弯窗口记录显示 yaw 平滑从 −8.1° 旋到 −19.9°、steer −0.54→−0.63，与 01A 标定的转向特性吻合。11 个路点地板射线验证全部通过（`waypoint_validation` 逐点记录 `floor_z`），失败时会以 `invalid_route_geometry` 拒驶 **[源码+运行]**。

轨迹图 **[截图]**：L 形规划路线、绿色实际轨迹全程跟随至目标附近、转弯处略偏内侧（与报告"约 1 m 内偏"披露一致）、黑点（最终停车）紧邻红点（目标）。转弯截图可见前轮转角；停车截图显示车辆停在南侧通道。与数据吻合。

## 5. 安全停止、超时与失败分支评估

- **前向射线** **[源码]**：从车头保险杠外 0.30 m（`bounding_box.extent.x`+FRONT_MARGIN，真实读取车长）、z=loc.z+0.35 处发出；方向取路径切线 `point_at_s(s)→point_at_s(s+1)`（避免终点附近射线指向后方的缺陷，源码有注释说明）；横向偏移 −0.6/0/+0.6，探测 `max(7.0, 3.0+v+2.0)`，阈值 `3.0+v`（上限 8）。与报告参数逐项一致。`cast_ray` 取 `hits[0]`（首命中即最近）；无命中返回 None 不阻断。
- **地面探测** **[源码]**：在路径 s+3/4/5 m 处（越过自车足迹，注释说明防打到自己车顶）从 z=7.6 下射 2.2 m；`z>5.95`（路缘）或无命中（空洞）判险；越过路径终点自动跳过防误报。覆盖 01A 发现的"路缘阻挡不触发碰撞事件"问题。
- **触发后行为** **[源码+运行]**：break 退出循环后 `brake_to_stop`（brake=1.0，tick 至速度<0.2），障碍场景终速实测 0。安全检查在每个控制周期先于控制输出执行，与 success/off_route/stuck/timeout 分支互斥有序，无绕过路径。
- **障碍场景** **[运行]**：障碍车真实生成于 (-8,-7) yaw 90°横置；step 32 首次命中（6.96 m），随后命中距离随接近递减至 5.55 m、阈值 3.0+2.38=5.38 m，下一周期触发；最终停于 x=−16.586，progress 3.414 m，与报告 −16.59/3.41 一致。停止距离偏保守（车头距障碍约 4.8 m）已在报告 §8.6 披露。
- **超时场景** **[运行]**：80 步、记录 t 至 6.45 s（≈起点 2.45 s + 4.0 s 上限）、`timeout`、真实制动至 0、final (-10.792,-7.021)、progress 9.208，与报告一致。`--max-steps`（默认 3600）同样在 `while` 条件中限界 **[源码]**。
- **失败分支** **[源码]**：`invalid_route_geometry` 在 Session 建立后、驾驶前返回（`finally` 仍恢复设置）；规划失败分支不创建 Session；异常穿透时 `finally` 写 result.json 且退出码保持 1（exit_code 初始为 1，无吞异常转 PASS 路径）。
- **stuck / off_route** **[源码，运行证据不足]**：实现基于真实速度与路径进度（3 s 后 v<0.5 且 5 s 进度增量<0.2 m；横向误差>2.5 m 持续 1 s），逻辑合理，但本轮未构造专门场景实测。报告对 stuck 已如实披露；off_route 同样未实测（名义运行 cross_track 峰值 0.45 m 从未接近阈值）。

## 6. Actor 清理与 World Settings 恢复评估

- 快照与恢复 **[源码]**：`Session.__init__` 在修改前保存 `synchronous_mode/no_rendering_mode/fixed_delta_seconds/substepping/max_substeps/max_substep_delta_time` 六字段；`close()` 取当前设置逐字段写回快照值再应用；正常与异常路径均经 `finally` 调用。
- 数据化验证 **[运行]**：四份 result.json 中 `settings.before==settings.after` 全部 True（含 obstacle/timeout/repeat）。报告 §5.3 另称做过"预设 sync=0.1 再运行后仍保持"的外部验证，该实验无证据文件，属 **[报告]** 自述；已有的 before/after 数据检查已足以支撑恢复结论。
- Actor 范围 **[源码]**：`self.actors` 注册所有自建 actor（ego、障碍车、相机）并在每 run 与 close 时销毁；`destroy_leftovers` 仅匹配 `role_name` 以 `vln_` 开头的 actor，不清理无关 actor；每 run 结束与脚本结束时 `leftover_count()` 实测为 0 **[运行]**。
- 一键脚本 **[源码]**：与 01A 相同的安全生命周期——端口占用时复用已有服务端（`STARTED` 不置位则 cleanup 不动作）；自行启动时 `pkill` 模式串要求命令行含 `-carla-rpc-port=$PORT`，只匹配自身启动的进程；TERM 后等待 30 s 才 KILL；python 退出码正确透传。
- 01A 修改 **[源码]**：`carla_parking_smoke.py` 的 `close()` 已恢复运行前快照，与本任务报告 §9 变更清单一致；`git status` 确认无已跟踪文件被修改，新增仅为 `scripts/`、`docs/evidence/carla-01b/` 与报告文档。

## 7. 问题清单及严重程度

| # | 问题 | 严重程度 | 影响 |
|---|---|---|---|
| 1 | `stuck` 与 `off_route` 分支源码已实现但无专门运行场景（名义运行中两者从未被触发；报告仅披露了 stuck） | 轻微（覆盖缺口） | 不影响已实测分支的可信度；建议 01C 前各补一个最小场景 |
| 2 | 相机蓝图未设置 `role_name`（`CAM_ROLE` 常量定义后未使用）：正常/异常退出由 `self.actors` 兜底销毁，但进程被硬杀后 `destroy_leftovers` 的 `vln_*` 扫描发现不了残留相机 | 轻微 | 现有四份证据均无残留；一行修复（给 cam_bp 设置 role_name） |
| 3 | 报告两处主张无独立证据：§5.3 "外部预设 sync=0.1 验证恢复"实验无证据文件；§5.1 "制动 1.0" 终态未记录在 final_pose（由源码 `brake_to_stop` 支持） | 极轻 | 前者已有等效数据检查（before==after）支撑结论；后者可在 state_of 中补记 control 字段 |
| 4 | 重复运行两轮数值完全相同（232 步/0.818 m/−88.716°），为同步模式确定性结果，属合理；但重复性证据形态仅覆盖"同进程顺序重跑" | 极轻 | 非缺陷，仅提示证据边界 |
| 5 | 名义场景 226/232 步前向射线无命中（最近命中 6.75 m）：行为正确、未误停，仅说明该场景障碍稀疏，安全射线的主证据来自 obstacle 场景 | 说明项 | 无需处理 |

未发现：硬编码成功、伪造结果、传送/重置车辆获取成功、核心数值与证据矛盾、清理或恢复造假、一键脚本危及无关进程等问题。

## 8. 简短交接结论

`M1-VLN-CARLA-01B-EXEC` 通过验收。规划→跟踪→到达的闭环有逐周期真实数据支撑且物理自洽，障碍停止与超时终止均有实测证据，清理与设置恢复经数据化验证。交接建议（均为顺手级，不构成返工）：

1. 给相机蓝图补设 `role_name="vln_cam"`，使硬杀进程后的残留扫描可覆盖相机。
2. 后续任一 CARLA 任务中顺手各补一个 `stuck` 与 `off_route` 最小触发场景，把这两个分支从"源码已实现"升级为"实测通过"。
3. 在 `state_of` 中记录 throttle/brake/steer 终态，使"制动 1.0"一类终态主张可直接由数据复核。
