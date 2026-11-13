# M1-VLN-CARLA-DEMO-07A-RESULT — bay11 障碍中断后的真实模型决策与安全拒绝

- 执行日期：2026-10-28
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`，分支 `main`
- run_id：`carla-demo07a-bay11-obstacle-carpark_parking-20261028T004513Z`
- **最终分类：`SAFE_REJECTION`**（真实障碍中断 + 新观察 + 真实 Taichu + 仲裁拒绝 + 安全停止；**没有 bay11 泊入**）
- 证据目录：`docs/evidence/carla-demo-07a/bay11_obstacle/`
- 未 commit / push；未重启 CARLA/Taichu；未修改兄弟仓库 `Agent-Kernel`；未放宽任何安全阈值。

---

## 1. 结论与边界

07A 的真实障碍场景是有效的：真实锥桶封住了 bay11 **唯一**的标定入口 `w7→bay11_turn→bay11_slot`。系统在第 2 轮执行前被安全预检拦截（0 位移），第 3 轮使用**新的真实图像**和真实 Taichu 重新决策；仲裁将唯一入口标记为 blocked，未执行、未碰撞；车辆停在 w7，目标身份仍为 bay11。

由于当前标定图没有第二条可达 bay11 的安全路线（bay03 的 DEMO-04 绕行在 `park_join2` 汇入 bay03 弧，与 bay11 之间隔着柱列，不能安全连接），本场景的正确结果是 **`SAFE_REJECTION`**，不是 `SUCCESS`。本任务没有通过预设方向、强制切换路线或新增未标定绕行来制造泊入成功。

---

## 2. 场景与可复现命令

- 起点 / 初始航向 / 目标：`w4 (-7.6,-7.6)` / 显式 `30.0°` / `bay11_slot (-9.5,-16.14)`，目标航向 180°（朝西）。
- 障碍：真实 `static.prop.trafficcone01`，actor **185**，`(-5.0,-14.9,5.9)`，yaw 0；bbox 世界角点 `[[-5.478,-15.378],[-5.478,-14.422],[-4.522,-15.378],[-4.522,-14.422]]`；注入帧 **5199770**（第 2 轮模型/仲裁之后、执行预检之前）。
- 触发配置：`--obstacle-round 2`；`--recover-after-safety-stop --max-recovery-attempts 1`；`--segment-nodes 3`；FOV `100,70,70,100`；真实模型指令为“前往 B1 区域的 11 号车位……”。

```bash
/home/gaosong/workspace/.venv-carla010/bin/python scripts/carla_vln_navigate.py \
  --scenario carpark_parking \
  --start-node w4 --start-previous-node w3 --start-yaw-deg 30 --goal-node bay11_slot \
  --targets B1,B1,B1,B1 --round-fovs 100,70,70,100 \
  --instruction "观察当前地下停车场环境，前往 B1 区域的 11 号车位；判断下一步适合沿当前通道直行、向左转还是向右转；若图像证据不足或无法确定安全方向，应明确表示不确定，不要猜测。" \
  --segment-nodes 3 --rounds 4 --task-label M1-VLN-CARLA-DEMO-07A \
  --run-prefix carla-demo07a-bay11-obstacle \
  --output-dir docs/evidence/carla-demo-07a/bay11_obstacle \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host \
  --kernel-exec-timeout-ms 300000 --max-parking-steps 4000 --max-parking-sim-seconds 240 \
  --max-new-tokens 4096 --timeout 360 \
  --obstacle-round 2 --obstacle-x -5.0 --obstacle-y -14.9 --obstacle-z 5.9 \
  --obstacle-blueprint static.prop.trafficcone01 \
  --recover-after-safety-stop --max-recovery-attempts 1
```

---

## 3. 逐轮真实模型、仲裁、Kernel 与 CARLA 状态

| 轮次 | 真实 Taichu | 仲裁 | Kernel / CARLA | 证据 |
|---|---|---|---|---|
| 1（w4） | `RIGHT`，HTTP 200，真实 request `chatcmpl-7890e8c731e9416e9a8471e2`，completion 409 | 选中 `w4→w5`（RIGHT -64.695°），route 指向 bay11 | Kernel 执行 4.795 m；停在 w7 区域 `(-4.285,-11.064)` yaw -66.269° | frame 5199632；`round_01_frame_*` |
| 2（w7） | `RIGHT`，HTTP 200，request `chatcmpl-eb00321e3dec44b0a734c794`，completion 848 | 选中 `w7→bay11_turn`（RIGHT -112.919°），但**锥桶在执行预检前注入** | 预检 `safety_precheck`，`executed=false`，位移 **0.0 m**；无 Kernel 执行；0 碰撞 | frame 5199768；obstacle injection；`recoveries[0]` |
| 3（w7，新帧） | `RIGHT`，HTTP 200，request `chatcmpl-59a40608f88444489f9e3f35`，completion 481；一次同帧重决策仍为 RIGHT | 候选 `w7→bay11_turn` **blocked=true**；`no_compatible_route`；重决策 `arbitration_refused` | 无执行、无位移；车停在 `(-4.285,-11.064)`，0 碰撞 | frame 5199799；`round_03_frame_*`；`redecision` |

- 第 3 轮的 `linkage` 明确：`previous_frame_sha256=e6b922…` → `new_frame_sha256=884e86…`，`frame_changed=true`，`pre_state_matches_previous_post_state=true`；该轮模型请求的 `image_sha256_matches_frame=true`。因此障碍后确实发生了**新的真实观察和真实模型决策**。
- 第 3 轮 `arbitration.candidates`：`bay11_turn` RIGHT、reachable=true、**blocked=true**（“edge is blocked by the real route safety check”）；`w6` BEHIND/不可达；`w8` RIGHT/不可达。没有可执行边。
- 本轮共 3 个 real model rounds + 1 次同帧重决策；仅第 1 轮有 Kernel 执行；`collision_events=[]`。

---

## 4. 为什么是 SAFE_REJECTION 而不是 SUCCESS

1. **拓扑唯一**：bay11 的入边只有 `w7→bay11_turn`，`bay11_turn` 的入边只有 `w7`，`bay11_slot` 的入边只有 `bay11_turn`；阻塞该边后，从 w7/w6/bypass_r1/bypass2_left/park_join2 到 bay11 的 A* 均无路径（`tests/vln/test_carla_demo07a_obstacle.py`）。
2. **既有绕行不通向 bay11**：DEMO-04 的 bay03 绕行在 `park_join2` 汇入 bay03 泊车弧；bay03 与 bay11 之间是柱列/车道分隔，没有经过净空验证的 bay11 绕行。新增连接会引入未标定的几何和碰撞风险，本任务没有为了让结果变好而强行添加。
3. **系统行为正确**：真实模型第 3 轮仍给出 RIGHT，但仲裁没有把“模型方向”当作执行命令；唯一可行边被真实净空检查标记 blocked，执行被拒绝，车辆无位移、0 碰撞。这正是 07A 要求的安全拒绝路径。
4. **独立判定未误报成功**：`parking_verdict.ok=false`；`target_identity=true`（目标确实是 bay11），但位置距 bay 中心 7.277 m、航向误差 113.731°、车体不在 bay 多边形内；`no_collision=true`、`stop_stable=true`；`no_unresolved_safety_stop=false` 与 `kernel_execution_completed=false` 如实反映“安全停止、未泊入”，没有被 Kernel `completed` 或路径末端到达替代为成功。

---

## 5. 独立泊车判定与碰撞证据

| 判定项 | 值 |
|---|---|
| `target_identity` | true（`bay11_slot` / bay `bay11`） |
| 距 bay 中心 | 7.277 m（失败） |
| 航向误差 | 113.731°（失败） |
| 车体在多边形内 | false |
| 停止 / 稳定 | speed 0.0 / drift 0.0 |
| 碰撞 | 0 事件 |
| 未解决安全停止 / Kernel 完成 | false / false（停车阶段未到达） |
| `parking_verdict` | `ok=false`，`safety_stop_reason=parking_phase_not_reached` |

这不是泊车成功，也不应被报告为成功；它证明独立判定没有被安全停止或模型方向误导。

---

## 6. 修改与测试

- **生产代码：未修改**。现有真实障碍注入、`_blocked_candidate_edges` 全路线净空审计、仲裁 blocked 边、安全预检、同帧重决策与独立判定已足够；07A 暴露的是“bay11 缺少安全绕行路线”的能力缺口，不是共享执行层缺陷。未新增未标定绕行，也未放宽阈值。
- 新增 `tests/vln/test_carla_demo07a_obstacle.py`（3 passed）：
  - 真实锥桶 bbox 对唯一入口路径的净空 < 0.2 m（证明障碍确实在路线上）；
  - 阻塞 `w7→bay11_turn` 后，w7/w6/bypass_r1/bypass2_left/park_join2 到 bay11 均无路径；
  - w7 在该阻塞下 RIGHT 仲裁返回 `no_compatible_route`，且 `bay11_turn` 候选 `blocked=true`。
- 全量测试：**1155 passed, 2 failed, 165 skipped**；2 个失败为既有 `images/` 数量断言（12 vs 4），与本任务无关。

---

## 7. 证据索引与未解决问题

```text
docs/evidence/carla-demo-07a/
├── bay11_obstacle/result.json
├── bay11_obstacle/kernel_bridge_transactions.jsonl
├── bay11_obstacle/round_01_frame_5199632.png
├── bay11_obstacle/round_02_frame_5199768.png
├── bay11_obstacle/round_03_frame_5199799.png
├── bay11_obstacle_console.log
└── bay11_obstacle_final_photo/final_parking_5199842.png   # 停车后静态视图，不是泊入证据
```

未解决问题（下一步最值得做）：
1. **bay11 安全绕行**：若要求障碍后的 bay11 `SUCCESS`，需要设计并标定一条新的 bay11 入口/绕行（例如东侧开放区入口），验证净空、半径、控制器收敛与独立判定后再启用；不能直接把 bay03 绕行接到 bay11。
2. bay11 目标多边形仍为保守标定，终态边界净空较小；新绕行必须沿用现有判定阈值，不得放宽。
3. 模型输出稳定性（06A 记录的 4096-token 空输出）与本场景的模型方向无关；本场景 3 轮模型均返回 RIGHT，未出现空输出。
