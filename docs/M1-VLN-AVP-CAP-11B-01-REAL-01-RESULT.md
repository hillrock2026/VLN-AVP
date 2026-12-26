# M1-VLN-AVP-CAP-11B-01-REAL-01 结果报告

## A. 运行环境

| 项目 | 值 |
|---|---|
| Git branch | `cap-07b-06-final-parking` |
| Git HEAD | `74036d0c1fdbff5224d4ccabf538b5c47fffe0c7` |
| 运行入口 | `scripts/carla_cap08c02_live_parking.py` |
| Python | `/home/gaosong/workspace/.venv-carla010/bin/python` (3.10) |
| CARLA | 127.0.0.1:2000，`Carla/Maps/UndergroundCarPark`，运行前 async、0 vehicle、0 `vln_` actor |
| Taichu | 127.0.0.1:8100，`/health` ok，`ZDTaichu5.0-9B` |
| Kernel Host | 运行前未运行；由驱动启动 `.../m1-cap08b02-build/kernel_host`，退出码 0 |
| Planner Bridge | 驱动启动于 `127.0.0.1:53555`，ready 后停止，退出码 0 |
| 输出目录 | `docs/evidence/vln-avp-cap-11b-01-real-01/`（新建，未覆盖历史证据） |
| 实验配置 | baseline，Memory 关闭，Thinking-on，`max_new_tokens=4096`，temperature 0，场景 `cap08c02_reference_w6`（w6，bay03，bay11 障碍） |

GPU 基线（gpu_before.csv）：

| GPU | 显存 | 利用率 | 温度 | 功率 |
|---|---|---|---|---|
| 0 | 20809 / 24564 MiB | 71% | 55 C | 144.15 W |
| 1 | 20361 / 24564 MiB | 11% | 47 C | 53.60 W |

运行期间采样（gpu_during.csv，73 次/卡，5 秒间隔）：

| GPU | 显存峰值 | 利用率峰值 | 温度峰值 | 功率峰值 |
|---|---|---|---|---|
| 0 | 22207 MiB | 76% | 57 C | 146.74 W |
| 1 | 20389 MiB | 58% | 52 C | 103.79 W |

GPU1 的 Ollama 背景占用未被停止或调整。

## B. 实际运行结果

- Session ID：`cap11b01-real01-s1-1793887542`
- 起止：`2026-11-05T14:05:43.246Z` → `2026-11-05T14:09:59.687Z`（约 256.4 s / 4m16s）
- 实际到达阶段：`GOAL_UNDERSTANDING`（通过，deterministic，未调用 Taichu）→ `TARGET_BINDING`（blocked）
- Planner（Agent-Kernel planner.plan → planner bridge）调用次数：**0**
- 直接模型调用次数：**8**（绑定 5 视角 + 恢复 3 视角，全部 HTTP 200）
- Kernel Authorization 次数：**0**（无运动请求；仅 session create / context.update / get / close）
- 行驶距离：**0 m**
- 碰撞：**0**（未发生运动）
- 安全终态：`SAFE_STOP`
- 最终泊车验证：FinalParkingVerifier / CompletionGate 均未执行（`final.verifier=null, final.gate=null`）
- Session close：`close_reason=SAFETY_STOP`，`close_succeeded=true`，`state_after_close=DESTROYED`
- 清理：`cleanup.destroy_errors=[]`，`leftover_vln_actors=0`；运行后 CARLA 已恢复 async，0 vehicle，0 `vln_` actor

终止原因：

```
RuntimeError: live target binding did not select bay03/park_slot
decision_code = NO_ACCEPTED_EVIDENCE
identity_status = CONFIRMED (bay03 / park_slot)
```

## C. APPROACH Projection

**状态：NOT_VERIFIED（未触达）**

本次运行在 TARGET_BINDING 终止，未进入 APPROACH。证据：

- `trace.jsonl` 中无任何 `planner.context_select` / `planner.prompt_compose` / `planner.model_call`；
- planner bridge 仅启动与停止（`planner_bridge_stderr.log` 只有 ready/stopped 两行）；
- `result.approach = null`，`stage_revisions` 只有 TARGET_BINDING 两条。

因此无法提供 APPROACH 的实际 Planner 请求、Context Selection 或 Prompt 片段。

## D. TARGET_VERIFICATION Projection

**状态：NOT_VERIFIED（未触达）**

未到达 TARGET_VERIFICATION，`result.verification = null`，无视角请求、无 `prior_views`、无跨视角冲突。

本次到达的是 TARGET_BINDING（直接模型路径，不经过 planner bridge，也不经过 CAP-11B-01 投影）。绑定证据（8 视角）：

| view | occupancy | visibility | acceptance | exclusion_reasons | model_text |
|---|---|---|---|---|---|
| v_high | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 占用 B: 空闲 Selected: B` |
| v_high_oblique | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 占用 B: 空闲 Selected: B` |
| v1 | vacant | OCCLUDED | EXCLUDED | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE | `A: 占用 B: 空闲 Selected: B` |
| v_left | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 占用 B: 空闲 Selected: B` |
| v_left2 | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 占用 B: 空闲 Selected: B` |
| v1_volume | vacant | OCCLUDED | EXCLUDED | TARGET_REGION_OCCLUDED, TARGET_NOT_VISIBLE | `A: 空闲 Selected: A` |
| v_high_recovery | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 空闲 Selected: A` |
| left_volume | vacant | PARTIALLY_VISIBLE | EXCLUDED | CRITICAL_REGION_PARTIALLY_OCCLUDED | `A: 空闲 Selected: A` |

统一占据评估结果：`accepted_count=0`，`excluded_count=8`，`occupancy=UNKNOWN`，`identity_status=CONFIRMED`，`decision_code=NO_ACCEPTED_EVIDENCE`，`cross_view_conflict=false`。

结论：安全停止由现有 CAP-10B 几何可见性/遮挡门控触发（目标湾部分遮挡），与 CAP-11B-01 的 Skill-aware 投影无关；本次运行没有 Planner 请求，因此投影代码未被真实执行。

## E. Token / Latency

Token 全部来自 Taichu 服务端真实 `usage`（非估算）：

| 调用 | 用途 | prompt_tokens | completion_tokens | total_tokens | HTTP 耗时 (s) |
|---|---|---|---|---|---|
| 1 | binding v_high | 1053 | 381 | 1434 | 25.97 |
| 2 | binding v_high_oblique | 1053 | 318 | 1371 | 23.41 |
| 3 | binding v1 | 1053 | 640 | 1693 | 46.16 |
| 4 | binding v_left | 1053 | 228 | 1281 | 17.13 |
| 5 | binding v_left2 | 1053 | 230 | 1283 | 16.59 |
| 6 | recovery v1_volume | 485 | 526 | 1011 | 38.23 |
| 7 | recovery v_high_recovery | 485 | 497 | 982 | 33.49 |
| 8 | recovery left_volume | 485 | 470 | 955 | 31.82 |
| **合计** | | **6720** | **3290** | **10010** | **232.8** |

| 计时 | 值 | 来源 |
|---|---|---|
| 模型 HTTP 调用总耗时 | 232.8 s | trace `model.http` |
| 单次模型调用均值 | 29.1 s | trace `model.http` |
| `stage.TARGET_BINDING` | 255.26 s | trace stage span |
| `task.e2e` | 256.57 s | trace |
| Context selection / Prompt compose / Planner model call | 无（未发生 planner 请求） | trace 无对应 span |
| Bridge latency | 无（bridge 未被请求） | trace / result |

说明：8 次调用均为 live_parking 进程直接 POST `127.0.0.1:8100/v1/chat/completions`（绑定路径），与 planner bridge 无关；未把不同计时区间相加。

## F. 技术结论

1. **APPROACH Projection：NOT_VERIFIED** — 未到达 APPROACH，无 Planner 请求。
2. **TARGET_VERIFICATION Projection：NOT_VERIFIED** — 未到达目标验证，无 prior_views。
3. **Evidence conflict presentation：NOT_TRIGGERED** — 未进入多视角验证阶段；绑定的 8 视角无跨视角冲突（`cross_view_conflict=false`）。
4. **Real Taichu execution：VERIFIED（限定于绑定路径）** — 8/8 HTTP 200，服务端 usage 完整、可关联到具体请求；但未经过 planner bridge。
5. **Kernel authorization：NOT_TRIGGERED** — 全程无运动请求，无授权记录；Session 生命周期（create/context.update/get/close）正常完成，close 成功。
6. **CARLA parking behavior：SAFE_STOP** — TARGET_BINDING 被 CAP-10B 几何遮挡门控安全拒绝；0 运动、0 碰撞、无残留 actor、设置已恢复。
7. **Overall：PARTIAL** — 真实运行、真实模型、真实 Kernel Session 与安全终态均成立；但 CAP-11B-01 的两个核心投影在本次运行中未被真实执行，无法宣称验证通过。

## 证据一致性

- `result.json`（2.4 MB）、`trace.jsonl`（62 KB）、逐视角图像与 JSON 均在 `docs/evidence/vln-avp-cap-11b-01-real-01/`。
- trace 只有 `live_parking` 一个 producer（89 条事件），与“bridge 未被请求”一致，无跨进程写入冲突。
- trace 的 `model.http` 8 条与 result 中 8 个绑定视角一一对应；usage、server 响应字节、图像哈希与 CARLA 视角记录可关联。
- 运行后 CARLA 复查：地图正确、async 恢复、0 vehicle、0 `vln_` actor，与 `cleanup.leftover_vln_actors=0` 一致。
- 控制台出现 3 条 `failed to destroy actor 769/770/778`（C++ carla-bridge 的销毁提示），但最终清理结果为 0 残留，属于非阻塞观察项。

## 未决事项

- CAP-11B-01 的真实投影验证仍待完成：需要一个能在现有 CAP-10B 门控下通过 TARGET_BINDING 的合法场景（或专门的 APPROACH/TV 验证入口）。本次未改变场景、未降低任何安全阈值、未重跑。
- 交叉 recovery attempt 的 prior_views 注入仍不在 CAP-11B-01 范围内（与预检一致）。

本次为单次代表性真实运行结果，不构成多场景泛化结论。
