# M1-VLN-CARLA-03A-EXEC 结果报告：路口视觉消歧与安全重决策

- 日期：2026-10-25
- **结论：`PASS`**
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`main` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`（起始与结束相同）
- 未提交、未推送、未修改 `Agent-Kernel/`；本任务未修改或重建 `runtime_host/` 的 Host 二进制。

## 1. 证据等级（互不替代）

| 证据等级 | 本次结果 |
|---|---|
| 单元测试 | 新增 12 项全部通过 |
| 离线集成测试 | 定向 320 项通过 |
| 真实 Taichu 推理 | 主运行 3 次原始决策 + 1 次重决策，全部 HTTP 200 |
| 真实 CARLA 运动 | 主运行 3 段，累计 12.947 m |
| 多轮连续导航 | 3 轮，3 张不同图像；第 2 轮重决策使用同帧 175，第 3 轮使用新帧 289 |
| 最终目标到达 | `goal_reached`，距离 0.556 m，航向误差 -0.475°，速度 0 |

## 2. 失败原因与基线

`M1-VLN-CARLA-02` 的原始证据保留在 `docs/evidence/carla-02/`，未被覆盖：

- 第 3 轮帧 `round_03_frame_000283.png`，真实位姿 `(-4.166, -13.501)`，yaw `-72.348°`。
- 原始模型输出：`Relative position: AHEAD`、`Next direction: STRAIGHT`，Evidence 指向画面中央/远处的 B1。
- 实际可行边只有 w8→w9（RIGHT，相对航向约 -19.084°）；w8→w7 为 BEHIND（约 +169.779°）。
- 仲裁返回 `no_compatible_route`，未提交 Kernel 请求，车辆保持停止，最终目标距离 6.501 m。

根因不是执行链，而是**视觉方向与路线几何冲突时，系统没有第二次受约束的判断机会**。

## 3. 功能改动

| 文件 | 改动 |
|---|---|
| `src/vln/vlm/nav_prompt.py` | `Variant.TARGET_DIRECTION` 新增可选的 `route_context` / `context_note`：路线事实块、视觉证据/路线事实/导航判断的明确区分、冲突时写 `无法确定` 的规则。为空时历史 prompt 逐字节不变。 |
| `src/vln/carla/route_redecision.py`（新增） | 从失败仲裁的真实候选边生成路线事实；检查车辆是否停止且未移动；使用同一帧发起**最多一次**重决策；重新走解析、验证、仲裁；不注册执行许可、不提交 Kernel、不移动车辆。 |
| `src/vln/carla/__init__.py` | 导出重决策类型与函数。 |
| `scripts/carla_vln_navigate.py` | 仅在 `no_compatible_route` 时触发一次重决策；先制动并读取真实状态；原始/重决策证据分别保存；只有重决策通过完整链才继续 Kernel 执行；新增 `--no-route-redecision` 和统计/验收检查。 |
| `tests/vln/test_carla_route_redecision.py`（新增） | 12 项：候选上下文、prompt 区分、单次请求、冲突仍拒绝、未知/不可见/格式错误/模型异常、未停车/观察过期/上下文缺失。 |
| `docs/M1-VLN-CARLA-03A-RESULT.md` | 本报告。 |

未修改：`Agent-Kernel/`、`runtime_host/`、`src/vln/nav/` 核心契约、`src/vln/intent/`、`AgentIntent` 与 Kernel 请求语义、目标判定容差、地图事实、01B 控制器。

## 4. 路口上下文与重决策规则

### 4.1 提供给模型的信息

重决策 prompt 在原有“图像 + 目标 + 位姿 + 上一轮执行/状态反馈”之外，增加：

```
【路线事实】以下由地图和当前真实位姿计算，不是从图像中看到的视觉证据，
也不能单独证明 B1 位于哪个方向。
当前位姿匹配路点：w6（距该路点 ... m）。
从 w6 出发的边：
- w6->w7：右转（RIGHT），相对车头 -20.5°，可到达目标，属于向前候选。
- w6->w5：后方（不属前进方向），相对车头 +173.6°，可到达目标，不构成向前候选。
可向前行驶且可到达目标的候选边：w6->w7（右转（RIGHT））。
这些事实只说明几何上哪些边可行；目标是否可见、位于画面哪一侧，仍须由图像证据判断。
```

同时提供：

- 本轮原始判断（Relative position / Next direction / Evidence）；
- 原仲裁失败原因；
- 上一轮最终决策、实际执行结果、Kernel 状态、后置真实位姿；
- 明确的“同帧重新判断，不是新的视觉观察”说明。

prompt 明确区分三类信息：**视觉证据**（图像中可见的标识/通道）、**路线事实**（地图与位姿计算的候选边）、**导航判断**（模型选择）。没有“应选择”“推荐”“唯一正确”等指令。

### 4.2 触发与执行顺序

```
原始模型决策
  -> parse / verify / to_agent_intent
  -> arbitrate_route
  -> 若 no_compatible_route:
       记录原始决策/仲裁
       brake_to_stop，读取真实状态
       校验 speed < 0.25 且位姿未变化（0.05 m / 0.5°）
       构造路线事实 + 同帧重决策 prompt
       真实 Taichu 最多一次额外请求
       parse / verify / to_agent_intent
       arbitrate_route（expected_node_id = 原匹配节点）
       若 selected:
           仅此时才进入既有执行门
           预执行安全检查 -> 注册单次 Kernel 执行许可 -> Kernel -> CARLA 控制器
       否则:
           制动并停止，不再重试
```

原始失败决策不会产生 Kernel 许可或运动；重决策失败也不会。

## 5. 真实运行结果

### 5.1 主运行（干净 PASS）

`docs/evidence/carla-03a-run3/result.json`

- 3 轮真实 Taichu 决策 + 1 次真实重决策，全部 HTTP 200。
- 3 段真实 Kernel 驱动 CARLA 运动，累计 **12.947 m**。
- 帧序列：82 → 175（重决策同帧）→ 289（运动后新帧）。
- 最终位姿 `(-3.853, -19.464, 5.789)`，yaw `-90.475°`，speed `0`。
- 最终目标：**0.556 m ≤ 1.5 m**；航向误差 **-0.475° ≤ 30°**；speed `0 < 0.25 m/s`；`stopped=true`；`goal_reached`。
- 22/22 运行检查为 True，包括原始/重决策证据保留、同帧静止、单次请求、失败不执行、重决策目标在批准路线内。

| 轮次 | 图像帧 | 原始模型判断 | 原始仲裁 | 重决策 | Kernel 请求 / intent | 实际位移 |
|---|---|---|---|---|---|---|
| 1 | 82 | RIGHT / RIGHT | selected w4→w5 | 未触发 | `carla-02-r01-req-84` / `carla-01e-r1-f82` | 2.858 m |
| 2 | 175 | AHEAD / STRAIGHT | **no_compatible_route**（w6 无 STRAIGHT 可行边） | **RIGHT / RIGHT**，selected w6→w7 | `carla-02-r02-req-183` / `carla-01e-r2-f175-redecision` | 4.119 m |
| 3 | 289 | RIGHT / RIGHT | selected w8→w9 | 未触发 | `carla-02-r03-req-291` / `carla-01e-r3-f289` | 5.971 m |

第 2 轮重决策细节：

- 原始模型响应：`chatcmpl-787ad2b6d1bf410fb104fe36`，`AHEAD / STRAIGHT`。
- 路线事实：w6→w7 RIGHT -20.479°（唯一向前候选）；w6→w5 BEHIND +173.557°。
- 重决策响应：`chatcmpl-be617457a0f34bcda378d0c9`，`RIGHT / RIGHT`，Evidence 为“B1 sign ... right side of the parking lane”。
- 同帧证据：`frame_id=175`、请求内图像 SHA 与帧 SHA 一致、`same_frame=true`、`vehicle_stationary=true`、`request_count=1`。
- prompt SHA-256 与 HTTP payload 的 `payload_prompt_sha256` 一致：`d3b2ec93...e334`。
- 重决策仲裁：selected w6→w7；执行目标 w8 属于批准路线 `w6→w7→w8→w9→goal`（`execution_target_on_selected_route=true`）。
- 原始失败 intent `carla-01e-r2-f175` **没有**出现在桥事务中；只有重决策 intent 进入了 Kernel。

### 5.2 原 w8 冲突的对照运行

`docs/evidence/carla-03a-run2/result.json`（原始文件未改动）

- 第 3 轮帧 283，原始模型 `chatcmpl-c70a24f861cc4f91b761a5a2` 输出 `AHEAD / STRAIGHT`，仲裁 `no_compatible_route`（w8）。
- 路线事实：w8→w9 RIGHT -19.084°（唯一向前候选）；w8→w7 BEHIND +169.779°。
- 重决策 `chatcmpl-8bac08cfb4344ed39de77641` 输出 `RIGHT / RIGHT`，仲裁 selected w8→w9。
- Kernel `carla-02-r03-req-291` / intent `carla-01e-r3-f283-redecision`，实际位移 5.971 m；最终 0.556 m，`goal_reached`。
- 该次运行的 `status` 字段为 `PARTIAL`，原因是当时 `all_executed_rounds_arbitrated` 检查只读取原始仲裁，未识别“原始失败 + 重决策 selected”。该检查已在随后修正；不修改原始 `result.json`，重新计算的结果保存在 `docs/evidence/carla-03a-run2/check_recompute.json`（`recomputed_all_executed_rounds_arbitrated=true`）。清理证据与功能结论不受影响。

### 5.3 无需重决策的对照运行

`docs/evidence/carla-03a/result.json`：3 轮原始模型均直接给出 RIGHT，3 段运动、12.947 m、目标 0.556 m、`PASS / goal_reached`。说明新增逻辑不改变正常路径。

## 6. 改进前后对比

| 场景 | 改进前（02） | 改进后（03A） |
|---|---|---|
| w8 原始判断 | `AHEAD / STRAIGHT` | `AHEAD / STRAIGHT`（同一冲突仍会被识别） |
| 路线事实 | 仅内部仲裁可见 | 以“非视觉证据”标签明确提供给模型 |
| 重决策 | 无 | 同帧一次，`RIGHT / RIGHT`，视觉证据为右侧 B1 |
| 仲裁 | `no_compatible_route` | 重决策后 `selected w8→w9` |
| Kernel | 未提交 | `...-redecision`，执行 5.971 m |
| 最终目标 | 6.501 m，未到达 | **0.556 m，`goal_reached`** |
| 车辆 | 停止 | 停止、清理、设置恢复 |

## 7. 安全失败验证

| 路径 | 证据 | 结果 |
|---|---|---|
| 原始失败决策 | 主运行第 2 轮；桥事务中无原始 intent | 未提交 Kernel、无运动 |
| 重决策仍冲突 | 单元测试 `test_redecision_still_conflicting_is_refused_without_a_second_retry` | `ARBITRATION_REFUSED`，无执行 |
| 重决策目标不可见 | 单元测试 `test_invisible_target_is_fail_closed` | `INTENT_REJECTED`，无执行 |
| 证据不足/无法确定 | 单元测试 `test_unknown_direction_is_fail_closed` | `INTENT_REJECTED`，无执行 |
| 模型格式错误 | 单元测试 `test_invalid_model_output_is_fail_closed` | `MODEL_OUTPUT_INVALID`，无执行 |
| 模型异常/不可用 | 单元测试 `test_model_exception_is_fail_closed` | `MODEL_REQUEST_FAILED`，无执行 |
| 车辆未停止 | 单元测试 `test_moving_vehicle_is_not_treated_as_stationary` | `NOT_STOPPED`，未发模型请求 |
| 观察过期/车辆移动 | 单元测试 `test_pose_change_requires_a_new_frame` | `OBSERVATION_STALE`，未发模型请求 |
| 无匹配节点/无候选 | 单元测试 `test_missing_matched_node_is_context_unavailable` | `CONTEXT_UNAVAILABLE`，未发模型请求 |
| 非冲突仲裁 | 单元测试 `test_other_arbitration_status_is_not_applicable` | `NOT_APPLICABLE`，未发模型请求 |

重决策每次最多一个 HTTP 请求（主运行 `request_count=1`）；失败后没有重试循环。

## 8. 测试与回归（本次实际执行）

| 范围 | 结果 |
|---|---|
| 新增重决策单元测试 | **12 passed** |
| 定向 03A + Kernel 回归（redecision、nav_prompt、visual_decision、arbitration、control、Kernel 集成） | **320 passed** |
| 完整套件（`VLN_KERNEL_HOST_EXE` 已设置） | **1064 passed, 82 skipped, 2 failed** |
| 01B 真实 nominal | **PASS**，232 步，最终 `(-3.81,-19.20)`，误差 0.82 m |
| 01B 真实 obstacle | **PASS**，47 步，`stop_reason=obstacle` |

完整套件的 2 个失败仍是既有 `images/` 数量断言（期望 4，实际 12），本次未修改 `images/` 或这两个测试，不是本次引入。

## 9. 资源清理

- 主运行 `carla-03a-run3`：`leftover_vln_actors=0`、`destroy_errors=[]`、WorldSettings `restored=true`。
- run1/run2 同样清理；CARLA 服务由 launcher 启动并停止；最终端口 2000 关闭，无遗留 `CarlaUnreal` 进程。
- `failed to destroy actor 17` 为 CARLA `DestroyActor` 对陈旧句柄的客户端日志（返回 false），清理后的权威检查为 0 残留。
- 桥 token 未写入日志或证据（仅记录 endpoint 与 `token_recorded=false`）。

## 10. 复现命令

```bash
CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-03a-run3" \
  ./scripts/run_carla_vln_navigate.sh \
  --kernel-host /home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host
```

环境：CARLA 0.10.0，`Carla/Maps/UndergroundCarPark`；Taichu `127.0.0.1:8100`；Kernel Host 为 02 阶段已构建的现有二进制（本任务未重建）。

## 11. 证据路径

- 主运行（干净 PASS）：`docs/evidence/carla-03a-run3/`
  - `result.json`、`kernel_bridge_transactions.jsonl`、`run.log`
  - 帧：`round_01_frame_000082.png`、`round_02_frame_000175.png`、`round_03_frame_000289.png`
- 原 w8 冲突对照：`docs/evidence/carla-03a-run2/`（含 `check_recompute.json`）
- 无冲突对照：`docs/evidence/carla-03a/`
- 01B 回归：`docs/evidence/carla-03a-regression-01b-nominal/`、`...-obstacle/`
- 测试日志：`docs/evidence/carla-03a/full_pytest.log`、`targeted_pytest.log`

## 12. 剩余问题与限制

1. **模型判断仍具有渲染相关性**：同一 w8 场景在不同 CARLA 渲染下可能直接给 RIGHT（run1）或 STRAIGHT（run2/02）；重决策只在原始冲突时触发，不能保证每次都出现冲突，也不能保证模型每次都修正。
2. **重决策只有一次**：若模型仍给出 `AHEAD/STRAIGHT`、`无法确定` 或其他不一致结果，系统按既有规则停止，不再尝试。
3. **同帧重决策不提供新像素**：它只增加路线事实与历史上下文；报告中明确记录 `same_frame=true`，不把它描述为新的视觉观察。若车辆移动或位姿变化超限，直接拒绝重决策并要求新帧。
4. **路线事实不是视觉证据**：prompt 明确标注候选边的几何含义，但模型仍需给出图像证据；若模型把路线事实原样写进 Evidence，仍属于可审计的模型行为，系统没有用规划器方向替代模型判断。
5. **run2 的原始状态字段**：`carla-03a-run2/result.json` 保持 `PARTIAL` 原样，因为运行时的检查有统计缺陷；功能结果 `goal_reached` 与修正后的检查见 `check_recompute.json`。干净 PASS 以 run3 为准。
6. 本结果不是生产安全认证，不覆盖全停车场、动态避障、倒车或多层场景。
