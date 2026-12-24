# CAP-SIM-LOOP-12-RCA-01-B — GLM-5.3 Independent Root Cause Investigation

- 调查对象：LOOP-11-WP1-05 真实 Reverse response 能否解决 LOOP-09 的 Restaging failure。
- 方法：全程只读。独立解析原始 evidence、用生产源码模块离线复算、自建几何/统计探针；不依赖 DeepSeek（RCA-01-A）的结论，其材料索引仅用作文件导航。
- 本调查未修改任何源码/测试/配置/Agent-Kernel，未执行车辆运动，未启动/停止 CARLA，未重跑校准，未放宽任何阈值。
- 本报告唯一新增文件：本文件。调查期间产生的中间计算均为 /tmp 临时脚本，未写入仓库。
- 仓库基线：branch `cap-learn-04-trajectory-to-skill`，HEAD `62864eb`（与两次运行 `run_meta.git_head` 一致；`forward_staging_discovery.py` 等为 untracked 工作区版本）。

---

## 1. Executive verdict

**LOOP-11-05 只建立了 Reverse Calibration qualification，没有使能生产 Restaging。**

三层相互独立的事实链（每条均有原始证据与源码行号）：

1. **集成不存在（H1）**：R2 qualification 产物在生产代码中没有任何消费路径——无 loader、无 import、`discover_forward_staging_pose` 调用签名没有 reverse 参数、传给候选评估器的 telemetry 硬编码 `reverse_support_status="UNMEASURED_BY_RECORDER_CONTRACT"` / `reverse_support_envelope_deg=None`（`src/vln/carla/forward_staging_discovery.py:466-478`，亲自读取）。评估器对含 reverse 弯段的候选一律以 `reverse_steering_unmeasured:{deg}` 拒绝（`src/vln/carla/reposition_maneuvers.py:1871-1883`），且该拒绝路径下**几何/clearance 检查被短路跳过**（`geometry_required` 门，`reposition_maneuvers.py:1744-1753`）。
2. **时间不可逆（H1 支撑）**：LOOP-09 全部事件发生于 2026-12-18 01:34–01:53 UTC；LOOP-11-05 校准发生于同日 15:01:16–15:01:20 UTC（`run_meta.json`）。LOOP-09 不可能消费 LOOP-11 的结果。
3. **覆盖不足（H3）**：75 个真实样本只覆盖 2 个 steering 工作点（cmd ±0.6、±0.9，单速 0.110–0.141 m/s，每段 0.10–0.14 m）。中间 command 区间（等效 bins 0.05–0.50）完全未测；无 command→curvature 响应模型（全仓无拟合代码）；qualification envelope 明示 `MEASURED_SUBSET_ONLY` / `extrapolation_allowed=false`。该数据**不足以**为任意 reverse 轨迹预测提供响应模型。

同时确认 LOOP-09 的失败是**结构性的 forward-only 失败**：Alignment 终态使全部 105 个网格 staging 位姿位于车辆后方（我独立复算 longitudinal ∈ [−3.06, −0.05]），forward-only 词汇+15 m 预算内无解（我逐位姿用生产推导函数验证为空），2 个前向位姿自身越界（boundary=0.0）。selector_invocations=0 是上游筛选的正确结果，不是 selector 或 evaluator 的故障。

**即使完成集成接线，Restaging 仍被以下独立问题阻塞**：无 reverse tracking preview（生产 preview 模型是 forward-only）；reverse 候选的 swept-hull clearance 从未被任何一方计算（评估器短路 + 运行时障碍点集未保存，我的独立重算因快照障碍为天花板悬挂物 z=5.8–9.2 m 而无效，如实标记 UNKNOWN）；Entry 生成器在该终态只产出 FORWARD 候选（116/116）；restaging endpoint→Entry start compatibility 从未被评估（H6 UNKNOWN）。

---

## 2. Evidence integrity

- 8 个关键文件 sha256 与 RCA-01-A 附录逐一相符（本次独立重算）：`raw_records.json` 5429b625…、`raw_transactions.json` 91be0311…、`reverse_evidence.json` fc3d113b…、`reverse_analysis.json` b507ec60…、`reverse_qualification.json` 8655a6c1…、LOOP-09 `forward_staging_discovery.json` ba1591b1…、`entry_feasibility.json` 431097f6…、`result.json` 60b7a09f…。**全部一致。**
- `reproduced_analysis/reverse_qualification.json` 与顶层 diff 仅 1 处：`metadata.evaluated_at_utc`（28 μs 时钟差）。离线可复现性成立。
- 运行元数据：`run_meta.json` 记录 `run_id=cap-sim-loop-11-05`、git_head、 UndergroundCarPark 地图、spawn (−4.2, −11.7, 6.7, yaw −90°)、`explicit_user_authorization=true`；5 个 transaction `status=completed`、`stop_reason=distance_limit`、`stopped=true`、0 collision、0 guard event（`raw_transactions.json` 逐项核对）。
- 证据完整性例外项：见 §11（运行时 29 点障碍探针集、107 位姿 forward 推导中间日志、116 Entry 候选 route 点序列未保存）。

---

## 3. Reverse calibration independent recalculation（Task A）

方法：**不使用** `reverse_evidence.json`，从 `raw_transactions.json` 直接调用生产模块 `vln.carla.reverse_calibration.reverse_evidence_from_transactions` 重新提取 75 个样本，再调用 `reverse_qualification.evaluate_reverse_qualification` 与 `reverse_response_analysis.analyze_reverse_evidence` 复算（评估时刻 NOW=15:05 UTC）。

### 3.1 有效性（独立复现）

| 项目 | 我的复算 | shipped evidence | 一致 |
|---|---|---|---|
| 提取审计 | input=75, valid=75, invalid=0, insufficient=0, dup=0, disorder=0, mixed=0 | 同 | ✓ |
| validity/direction/maneuver_id/provenance/steer/yaw/curvature 逐样本字段 | **0 不匹配**（75×7 字段逐一对比） | — | ✓ |
| qualification | `REVERSE_QUALIFIED`, reasons=(), flags 全 False | 同 | ✓ |
| envelope | `MEASURED_SUBSET_ONLY`; observed bins [0.50–0.70, 0.70–0.90]; unmeasured [0.05–0.15, 0.15–0.30, 0.30–0.50] | 同 | ✓ |
| freshness | 全 FRESH，age 0.054–1.044 s（TTL 1800 s） | 同 | ✓ |
| 样本速度 | 0.110–0.141 m/s（协议 cap 0.15） | 同 | ✓ |

### 3.2 每机动响应统计（我的复算，75 样本）

| 机动 | cmd | n | mean Δyaw/tick (deg) | sd Δyaw | mean curv (1/m) | Σsigned lon (m) | max tracking |
|---|---|---:|---:|---:|---:|---:|---:|
| rev_straight_00 | 0.0 | 10 | +0.000001 | 0.000004 | −0.000002 | −0.06265 | 0.0 |
| rev_left_06 | +0.6 | 16 | −0.044763 | 0.005685 | +0.125714 | −0.09909 | 0.0 |
| rev_right_06 | −0.6 | 15 | +0.046032 | 0.002610 | −0.128420 | −0.09383 | 0.0 |
| rev_left_09 | +0.9 | 17 | −0.106671 | 0.029687 | +0.324914 | −0.09750 | 0.0 |
| rev_right_09 | −0.9 | 17 | +0.106632 | 0.029660 | −0.325077 | −0.09743 | 0.0 |

- 方向：LEFT 33 条 yaw 全 NEGATIVE、curv 全正（reverse 分子分母同负）；RIGHT 32 条全 POSITIVE、curv 全负。左右对称性好（|mean curv| 差 <2%）。
- 真实 maneuver_id（如 `cap-sim-loop-11-05:rev_left_06`），`maneuver_id_synthesized=False`——真实身份，非 request_id fallback。
- 位移口径：`moved_m` 之和 0.083189+0.136538+0.136340+0.134223+0.134002 = **0.624291 m**（完整 motion 口径，与"0.6243 m"声明一致）；75 条稳态样本路径和为 0.477 m（不含 transient settling ticks，`raw_ticks` 16/25/25/23/23 → included 10/16/15/17/17）。
- 侧/聚合：LEFT curv CV 0.526、relCI95 0.180；RIGHT 0.512、0.178（policy 上限 1.5/1.0，全过）。

### 3.3 该 qualification 到底证明了什么

1. **证明了**：在 UndergroundCarPark、空测试区、≤0.15 m/s、单段 ≤0.15 m 的受控条件下，CARLA 车辆 reverse 响应方向被真实测量（左侧命令→负 yaw、右侧命令→正 yaw），±0.6/±0.9 两档符号一致率 100%，左右对称，跟踪误差 0，配对/新鲜度/来源完整，5 个独立 motion 有真实身份。
2. **没有证明**：
   - **响应模型**：全仓 grep 无 fit/regression/polyfit（`reverse_response_analysis.py` 仅描述性统计，L1-10 明示不复用 forward 符号模型）。生产评估器需要的 `required_steer_deg`（运动学车轮角域）与校准产出的 normalized command 域之间**没有经验证的换算**。`reverse_calibration_execution.py:107-116` 自述 cmd 0.9 存在 ~29° slip angle——运动学等效换算（我的分析构造：cmd 0.6 → 20.86°、cmd 0.9 → 44.27°）**未经真实验证**，只能作为待验证假设。
   - **中间区间**：cmd 0.05–0.50（等效 bins 0.05–0.50）零样本。若候选需要中等曲率（半径约 8–60 m），处于未测量区。
   - **非线性与离散度**：|curv| 0.6→0.9 为 2.56×（command 仅 1.5×），0.9 档 within-motion sdYaw 0.0297° 比 0.6 档大 5–11 倍——中间档内插不可靠。
   - **轨迹级能力**：单段 ≤0.14 m、单速、恒转向，无弯道跟踪/变速/cusp 动态证据。
3. **经真实测量的工作点**：cmd ±0.6（R≈7.9 m）与 ±0.9（R≈3.08 m），0.0（直行）。
4. **需要外推的工作点**：其他任意 command/半径/速度组合——按 envelope 声明（`extrapolation_allowed=false`）**不允许**用于生产预测。

---

## 4. Production integration call graph（Task B）

以下为我本人的 import-graph 与源码逐行核查（非转引）：

```
reverse_qualification.evaluate_reverse_qualification   (reverse_qualification.py:751)
  ↑ 仅被调用于:
    - reverse_calibration_execution.py:1407   (校准分析管线自身)
    - scripts/cap_sim_loop_11_wp1_reverse_calibration.py (校准执行脚本)
    - tests/vln/test_cap_sim_loop_{10,11}_wp1_*.py        (测试)
  ✗ src/vln/{carla,parking,skills}/ 任何生产 staging/entry/parking 模块无 import
  ✗ 无任何 reverse_qualification.json / reverse_evidence.json loader（grep 证实）

scripts/carla_cap07b03_align.py:6683  discover_forward_staging_pose(          ← 唯一生产调用方
    closed_loop_evidence=evidence,          # forward ClosedLoopEvidence
    evidence_validity=entry_validity,       # forward 有效性
    ... )                                   # ★ 签名中不存在任何 reverse 参数
  ↓ forward_staging_discovery.py:466-478 构造 telemetry:
      "forward_support_status":  MEASURED_AND_SUPPORTED / UNMEASURED
      "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT"   ← 硬编码
      "reverse_support_envelope_deg": None                          ← 硬编码
  ↓ （若到达）reposition_maneuvers.plan_reposition → _evaluate_candidate:1620
      reverse_status = _direction_support_status(reverse_steer, None,
                                                "UNMEASURED_BY_RECORDER_CONTRACT", ok)
                   → "UNMEASURED"                    (reposition_maneuvers.py:1574-1617)
      → reasons += "reverse_steering_unmeasured:{deg}deg"   (1871-1883)
      → feasible=False, reason_code=REASON_EVIDENCE_STALE
      ★ geometry_required=False → path_clearance/footprint 检查被短路 (1744-1753)

parking/entry_recovery.py:
  _reverse_preview  L827-859   纯运动学 P-控制预览，steer 限幅 ±0.9（command 域），
                                不查询任何 steering evidence
  plan_reverse_phase L908-948  speed_cap_mps=budget.reverse_speed_cap_mps（授权预算已含 0.15）
  ★ 是 reverse 规划的天然消费者，但当前不消费 qualification/envelope
```

**逐问回答**：
- 是否有实际源码？——校准/分析/qualification 源码完整；生产端 evaluator 的 reverse 支持挂点存在（`_direction_support_status`、`reverse_steering_unmeasured` 拒绝原因、`reverse_support_envelope_deg` 字段），说明接口**预留**了。
- 是否存在真实调用关系？——不存在。校准→生产的边为空；生产→reverse evidence 的边为空。
- 输入是否真实？——LOOP-11-05 的输入是真实运动；但它从未进入生产链。
- profile provenance/freshness/validity 保留？——在不存在的集成中无从谈起；反向：生产链的 forward evidence 链完整。
- 是否真正参与轨迹计算？——否。`reverse_support_envelope_deg=None` 使含 reverse 弯段的 maneuver 在几何检查**之前**被拒。
- 是否只停留在测试/诊断模块？——是（校准脚本、分析 JSON、测试）。

**H1 判定：REFUTED**（"R2 qualification 已进入生产 staging evaluator"这一命题被驳倒；等价表述：**calibration→planner 集成缺口 CONFIRMED**）。

---

## 5. LOOP-09 earliest failure timeline（Task C）

从原始 JSON 独立重建（时间 UTC，2026-12-18）：

| 序 | 事件 | 证据 |
|---|---|---|
| 1 | 01:34:18 run 开始；01:40 两段 approach（3.149 m + 2.203 m）→ 停 (−4.034, −17.049) | `result.json`; `simulation_motion_transactions.json` |
| 2 | 01:43:59 target verification ENTRY_AUTHORIZED；Alignment 启动 | `target_verification/entry_authorization.json` |
| 3 | **（最早失败记录，round 前）** `entry_start_feasibility_initial` = false：116 候选 0 execution-ready，preview_obstacle_clearance 0.061/0.059<0.2 等 14 条 reasons | `alignment/result.json.entry_start_feasibility_initial`（亲读） |
| 4 | 01:47:03.795 Alignment round 1 完成：前进 0.1861 m（plan 0.15），stop=overshoot（容差内），终态 (−4.0343, −17.2351, −88.959°)，boundary 0.135 m，obstacle 1.867 m；`ALIGNMENT_COMPLETED` | `result.json.rounds[0]`; `alignment_state_final.json` |
| 5 | round 后 entry feasibility 仍 false：116 候选 115 INFEASIBLE + 1 UNKNOWN；PRODUCTION_ROUTE required 40.121° > forward upper 37.2058°；7 条 preview clearance 0.0–0.11<0.2 | `alignment/entry_feasibility.json`（亲读） |
| 6 | 01:50:07.006–01:50:33.817 `production_route_builder`（result=selected）内 `entry_route_selector` 1 次（26.7 s，result=UNKNOWN, failure `entry_recovery_no_execution_ready_candidate`）；含 generate_entry_candidates×2、tracking_preview×17、route_geometry_audit×136 | `reposition_performance.jsonl`（157 条，逐条核对于 by_operation：136/2/17/1/1） |
| 7 | 01:50:33.818–01:50:42.414 `discover_forward_staging_pose`：107 poses 全枚举，**selector_invocations=0**，executable=0，`NO_FORWARD_FEASIBLE_STAGING`；evidence age 210.0→218.6 s < 1800 s（live_eligible=True，未过期） | `forward_staging_discovery.json`（亲读） |
| 8 | recovery 返回 ok=false, executed=false, attempts=[]，reason=`no_forward_feasible_staging`；01:53:43 SAFE_STOP；01:53:44 全程结束，parking_completed=false | `reposition.json`（亲读）; `result.json` |

**selector_invocations=0 的直接原因**（源码 `forward_staging_discovery.py`，行号亲读）：selector 循环（L864-883）只遍历 `READY_FOR_SELECTOR` 集合（L801-805）；达到该状态需先过 位姿点 clearance（L544-570）→ forward-only 推导非空（L573-597）→ plan_reposition ok（L622-706）→ cheap Entry screen（L710-797）。本次 105 个网格位姿在"推导为空"即终止（99 REVERSE_UNMEASURED + 6 REVERSE_REQUIRED），2 个 forward_straight 在"位姿 boundary clearance 0.0<0.1"终止 → `selector_records=[]` → 循环体零次进入。**这是筛选结果**：预算 0/20、107/107 枚举无截断、evidence 未过期。

**独立几何复现**（用生产源码，非复述）：
- 以终态为 current，对全部 107 位姿调用 `derive_forward_only_reposition_maneuvers(max_path_length_m=15.0)`：**105 个返回空**（前向词汇+预算内无解）、2 个 forward_straight **实际返回 5/8 条机动**——但这两个位姿自身 boundary clearance=0.0<0.1，在推导之前即被位姿检查拒绝。即：2 个前向位姿的阻断是**位姿越界**，不是连接不可达。
- 连接几何（107 位姿，我逐个计算）：longitudinal ∈ [−3.062, +0.500]，lateral ∈ [−0.965, +1.090]，Δheading ∈ [−4.04°, +1.96°]；105 个网格位姿纵向全部 < 0（后方）。
- 用 `_no_forward_classification` 源码公式（`lateral = abs(dx*left + dy*left)`，`forward_staging_discovery.py:245-269` 亲读）复算分类：**99/6/2 精确复现**（我初版复算因 lateral 符号约定出现 45 个差异，修正为 abs 后完全一致——以源码为准）。
- **需要区分的两个 selector**：`reposition_performance.jsonl` 里 01:50:07–01:50:33 的 1 次 `entry_route_selector` 是"当前位姿 production route 构建 + 116 Entry 候选评估"，与 `forward_staging_discovery.selector_invocations`（pose→selector 计数）是不同概念，不可混用。

**H2 判定：CONFIRMED**（scoped：forward_staging_discovery 的 pose→selector 计数确为 0；原因链如上；非预算耗尽/非 TTL/非提前终止）。

---

## 6. Forward / Reverse candidate comparison（Task D）

坐标系与单位：CARLA 世界平面 (x, y) 米、yaw 度；`required_steer_deg` 为运动学前轮等效角（wheelbase 3.0 m，max 45°，`route_control.py:58-59`）；半径词汇 = 3.0 m × factors {1.10…2.50} → 3.3–7.5 m；预算 15 m；clearance 阈值 obstacle 0.2 m / boundary 0.1 m（`alignment_authorization.target_definition.tolerances`）。障碍点：运行时探针集 29 点**未保存**（见 §11）。

### 6.1 Forward staging candidates（保留评估，不预设 reverse 优先）

| 项目 | 结果 | 来源 |
|---|---|---|
| 105 reference_grid 位姿连接 | forward-only 推导**全部为空**（我逐位姿复算） | 生产 `derive_forward_only_reposition_maneuvers` |
| 2 forward_straight 位姿 (−4.0298,−17.4851)/(−4.0252,−17.735) | 推导得 5/8 条前向机动，但位姿 boundary=0.0<0.1 → 先被拒 | 我复算 + `pose_dispositions[].pose_clearances` |
| 结论 | **forward 结构性 0 可执行**（几何+域边界双重） | — |

### 6.2 Reverse staging candidates（生产 Reeds-Shepp 全词汇，含 reverse/cusp）

对代表性子集（14 位姿：6 个 REVERSE_REQUIRED + 8 个关键 REVERSE_UNMEASURED）调用生产 `derive_reposition_maneuvers`（15 m 预算，max_candidates=640）：

| 目标位姿 | 可行拓扑数 | 最短路径 | 最短路径需求 | 最小转向需求 | 方向序列 |
|---|---:|---:|---|---|---|
| (−4.0,−17.19,−90) [直退] | 447 | 1.317 m | R3.3, 42.27° | 21.80° @ R7.5 | RRF / FRRR |
| (−4.3,−17.19,−90) | 392 | 3.677 m | R3.3, 42.27° | 21.80° @ R7.5 | RRF / FFR |
| (−4.6,−17.19,−90) | 338 | 5.366 m | R3.3, 42.27° | 21.80° @ R7.5 | RRF / FFR |
| (−5.0,−17.19,−90) [abeam] | 279 | 6.986 m | R3.3, 42.27° | 21.80° @ R7.5 | RRF / FFR |
| (−4.3,−15.19,−90) | 640 | 2.065 m | R3.3, 42.27° | 21.80° @ R7.5 | RRR / FRRR |
| （其余 9 个子集位姿） | 147–640 | 0.98–12.56 m | 同上两族 | 21.80–26.57° | 混合 |

（完整逐条输出在我的复算记录中；抽样运行时间所限未对全部 107 位姿求全词汇——105/107 的 forward 空集已全量验证。）

### 6.3 逐项独立计算（12 项要求）

1. **Geometric path**：✓（生产 RS 词汇，逐位姿点列）。2. **Curvature profile**：词汇半径 3.3–7.5 m；实测响应等效 R 7.96 m（cmd 0.6）/3.08 m（cmd 0.9）。3. **Required steering**：21.80°（R7.5）/42.27°（R3.3）等，逐候选输出。4. **Steering reserve**：R3.3 需求 42.27°/45°（余量 5.5%）；实测等效包络 cmd 0.9 → 44.27°（运动学等效）名义覆盖，但该换算未经验证（slip ~29°）。5. **Tracking preview**：**UNKNOWN**——生产 `_tracking_preview_uncached`（`entry_maneuvers.py:4759-4917`，亲读）是 forward 模型（yaw += tan(steer)/WHEELBASE×dt，沿正向积分），无 reverse 实现；`entry_recovery._reverse_preview` 是无 evidence 的几何预览。6. **Tracking error**：UNKNOWN（同上，无 reverse 闭环模型；校准内 tick 级 readback 偏差=0 只覆盖直行小弧）。7. **Swept-hull clearance**：**UNKNOWN / NOT EVALUATED**——运行时从未计算（`geometry_required` 短路，`reposition_maneuvers.py:1744-1753`）；我的独立重算**作废**：`live_scene_snapshot.static_obstacles` 区域内 52 点全部为 z=5.8–9.2 m 的 STATIC_PROP（天花板悬挂物），不能作地面障碍；运行时 29 点探针集未保存于任何 evidence 文件。8. **Obstacle intersection**：同 7，UNKNOWN。9. **Speed feasibility**：校准速度带 0.110–0.141 m/s 与授权预算 `reverse_speed_cap_mps=0.15` 一致（`alignment_authorization.json` 亲读）——名义可行，无真实 reverse 速度执行证据。10. **Distance budget**：alignment 剩余 5.8139 m；至 (−4.0/−4.3) 位姿最短 0.98–3.68 m 可容纳，至 (−4.6/−5.0) 需 5.37–6.99 m 部分超出（新 phase 预算口径另计，标记 PARTIAL）。11. **Motion segment budget**：候选含 2–4 段、1–2 次换挡（gear_transitions）；restage lifecycle 的 phase 预算约束（`entry_restaging.py` 常量）未对 reverse 序列验证过。12. **Endpoint pose**：词汇推导端点即目标位姿（端点容差 5e-3，`_accept_maneuver`）——但真实执行 endpoint 未知（未执行）。

**方向对比结论**：forward 在该终态被几何与域边界结构性排除；reverse 存在大量几何拓扑（每位姿数百条），但其**可执行性**被三重 UNKNOWN（tracking preview、swept clearance、响应换算）覆盖。不能断言 reverse 候选几何上更优，只能断言 forward 无解、reverse 未被评估。

---

## 7. H1–H6 verdict matrix

| # | 假设 | 判定 | 关键证据（自采） | 反证/边界 |
|---|---|---|---|---|
| H1 | R2 qualification 已进入生产 staging evaluator | **REFUTED**（集成缺口 CONFIRMED） | 无 loader/import（grep）；`discover_forward_staging_pose` 签名无 reverse 参数（亲读 448-478、脚本 6683-6700）；telemetry 硬编码 UNMEASURED（473-474）；时间差 13.2 h | evaluator 已预留 reverse 挂点（字段+拒绝原因），说明是"未接线"而非"不可能" |
| H2 | selector_invocations=0 | **CONFIRMED**（scoped） | evidence 亲读（0/20、107/107 uninvoked）；我用生产推导函数逐位姿复现 105 空 + 2 越界；99/6/2 公式级复现 | 需与 production_route_builder 的 1 次 entry_route_selector 区分 |
| H3 | 真实 reverse response 足以支持候选轨迹 | **PARTIALLY_CONFIRMED** | 75/75 真实样本、两工作点符号一致率 100%、对称、CV/CI 达标；R≈3.08/7.96 m 与词汇半径名义匹配 | 仅 2 工作点+单速+0.1 m 级段；0.05–0.50 bins 零测量；无响应模型；换算未验证；extrapolation_allowed=false |
| H4 | 真实 geometry/swept-hull 阻塞 | **PARTIALLY_CONFIRMED**（scoped） | 2 位姿 boundary=0.0（复算一致）；Entry preview clearance 0.0–0.11<0.2（evidence 亲读）；105 位姿点 clearance 通过 | reverse 路径 swept clearance **从未被计算**（运行时短路）；我的独立重算因障碍集不可恢复而作废 → 该子项 UNKNOWN，不得判"被阻塞" |
| H5 | steering/tracking/speed/distance/budget 阻塞 | **CONFIRMED**（scoped：Entry 链） | required 40.121°>37.2058°；89×exceeds_observed_response、85×exceeds_clamp、62×physical_limit、25×start_heading_error、preview wall penetration 0.44–0.74 m（evidence 亲读） | 99/6 是几何兜底分类非 steering 数值判定；budget/selector/TTL/speed 全部未耗尽；reverse 从未进入数值判定（`reverse_steering_unmeasured` 是占位拒绝） |
| H6 | restaging endpoint 满足 Entry start compatibility | **UNKNOWN** | 无 endpoint 被选中/执行（attempts=[]、selected=null，亲读）；107 位姿从未进入 `_start_compatibility`（要求 0.05 m/5°，`entry_maneuvers.py:1069-1097` 亲读）；116/116 Entry 候选 directions=['FORWARD'] | Alignment `final_verification=ALIGNMENT_COMPLETED` ≠ Entry start compatibility，不得混用 |

---

## 8. Direct trigger

`discover_forward_staging_pose` 对全部 107 个 forward-only staging 位姿无任何可执行候选（`executable_pose_count=0`, `candidates=[]`, `status=NO_FORWARD_FEASIBLE_STAGING`）→ `scripts/carla_cap07b03_align.py:6758-6848` 写入 `reason="no_forward_feasible_staging"` 并提前 return ok=false → recovery `executed=false, attempts=[]` → Alignment `stop_reason="entry_feasibility_unrecovered: no_forward_feasible_staging; …"` → `PARTIAL/SAFE_STOP` → `task_outcome=SAFE_STOP, parking_completed=false`。

**直接原因不是**：selector 预算（0/20）、evidence 过期（218.6/1800 s，live_eligible）、碰撞（0）、车辆运动失败（round 完成）、Entry 执行失败（未执行）、reverse qualification 缺失（当时不存在，且无消费路径）。

---

## 9. Upstream root cause

按层次拆分（不合并为模糊的 "planner failure"）：

- **U1（策略/配置层——最早结构性缺陷）**：LOOP-09 recovery 以 `forward_only_staging=bool(simulation_motion)=True` 运行（`carla_cap07b03_align.py:9747`），discovery 工具本身固定 forward-only，且 `reverse_support_status` 在 discovery/align 两处硬编码 UNMEASURED（`forward_staging_discovery.py:474`、脚本 7041/7549）。在 staging 网格仅能倒车抵达的几何下，该配置**按构造**排除了全部可行连接方向。
- **U2（几何层——与 U1 叠加的现实约束）**：Alignment 终态 (−4.0343, −17.2351) 位于网格东端、边界余量仅 0.135 m（round 1 overshoot 0.0361 m 在容差内但消耗了余量）。105 个网格位姿全部位于车辆后方（我复算 longitudinal 全负），forward 词汇（rmin 3.3 m）+15 m 预算内无前向解（S-curve 需 ≥3.4 m 越冲、Dubins 环路 ≥20.7 m）；2 个前向直行位姿自身越界。
- **U3（集成层——独立于 U1/U2 的缺陷）**：reverse 能力测量后（LOOP-11-05），生产代码仍无消费路径（H1）。即使将 U1 配置改为双向搜索，现有代码会立刻以 `reverse_steering_unmeasured` 拒绝所有含弯 reverse 候选——因为没有任何代码把 LOOP-11 的 qualification envelope 转换为 `reverse_support_envelope_deg`。
- **U4（覆盖层——独立于 U3 的数据缺陷）**：即使完成 U3 接线，0.05–0.50 command 区间零测量、无响应模型、换算未经验证（H3），多数 reverse 候选的需求仍落在 envelope 语义无法支持的区间。

---

## 10. Secondary failures / independent blockers

**Secondary（由上游引起）**：
- 116 Entry 候选中唯一 UNKNOWN（`ARC_ADAPTIVE_SOLVED_R3.992`，`required_steer_inside_evidence_gap: 31.992<36.925≤37.206`）——forward evidence 包络缺口。
- 25× `entry_route_start_heading_error>5°`、21× `route_length_exceeds_budget`、32× `trajectory_sampling_coarse`（evidence reason 计数，亲读）。
- `forward_plan_reasons=[]` 不可区分"未尝试/尝试无解"（可追溯性缺陷，RCA-09-R3/R4 已提）。

**Independent blockers（即使修复 U1–U3 仍各自阻塞）**：
- **B1** reverse 弯段候选在 evaluator 的 `reverse_steering_unmeasured` 硬拒绝（需 envelope 注入+换算契约）。
- **B2** 无 reverse tracking preview（`_tracking_preview_uncached` forward-only，`entry_maneuvers.py:4871-4873`）。
- **B3** 无 command→curvature 响应模型供任意候选预测（H3）。
- **B4** 0.05–0.50 command bins 零测量；非 R7.5/R3.3 半径、非单速工况无数据。
- **B5** Entry 生成器在该终态仅产 FORWARD 候选（116/116 `directions=['FORWARD']`, `gear_transitions=0`，亲读）——restaging endpoint 之后的 Entry 可行性本身未证。
- **B6** reverse 候选 swept-hull clearance 无任何评估（流程短路 + 障碍集未保存）。
- **B7** 距离预算：至深位姿（−5.0 列）reverse 最短 6.99 m > alignment 剩余 5.81 m（新 phase 预算口径未定义 reverse 场景）。

---

## 11. Missing evidence

1. **运行时 29 点障碍探针集**（`target.obstacle_points`）未保存于任何 evidence JSON。我尝试的替代来源全部失效：`live_scene_snapshot.static_obstacles` 区域内 52 点全部为 z=5.8–9.2 m 天花板 STATIC_PROP（不能作地面障碍）；`entry_feasibility.tracking_preview.worst_obstacle_pose` 只能恢复 15 个"某候选最差点"（y≈−21.1…−21.36）。**因此 reverse 候选的独立 swept-clearance 复算不可靠，本报告将其判为 UNKNOWN，而不是采信我作废的"0 候选通过"中间结果。**
2. 107 位姿 forward-only 推导的逐词汇尝试日志（`forward_plan_reasons=[]`）。
3. 116 Entry 候选的完整 route 点序列（无法逐点复算 preview 值）。
4. 01:47:03→01:50:07 与 01:50:42→01:53:43 的 wall-clock 细粒度事件。
5. qualification→motion ledger 的连接（`motion_ledger_available=false`，ledger 在 qualification 之后生成，`reverse_calibration_execution.py:1406-1415`——我采纳前独立读了该行号区间；R2 qualification 未使用 ledger）。
6. 任何 post-LOOP-11 的 restaging/entry 重运行证据（不存在）。
7. 历史 GLM LOOP-09 报告的 family 计数（"84 网格+21 直行"）与 raw evidence（105+2）不符——本报告一律以 raw `forward_staging_discovery.json` 为准。

---

## 12. Minimal repair proposal

**必须修改（最小集合）**：
1. **集成契约（新增小模块）**：`reverse qualification envelope → evaluator reverse telemetry` 的显式转换 + loader。以 `reverse_qualification.json`（或进程内 `ReverseQualification`）为唯一输入，输出 `reverse_support_status="MEASURED_AND_SUPPORTED"` 与 `reverse_support_envelope_deg`（换算需显式定义并经测试；建议先只支持"仅当候选需求恰落在实测工作点覆盖内"的保守语义，未覆盖→保持 UNMEASURED/fail-closed）。替代 `forward_staging_discovery.py:473-474` 与 `carla_cap07b03_align.py:7041/7549` 的硬编码。
2. **双向 staging 搜索**：`discover_forward_staging_pose` 增加 reverse 词充分性开关或并列的 reverse discovery，使 99 个 REVERSE_UNMEASURED 位姿能进入 plan_reposition/evaluator/selector（复用现有管线）。
3. **reverse tracking preview**：为 `_tracking_preview` 增加 reverse 方向积分分支（用实测 cmd→curv 的保守映射），保持现有 cross-track/wall/obstacle 判据不变。

**可以复用（不应重写）**：`derive_reposition_maneuvers`（全词汇已验证）、`plan_reposition`/`_evaluate_candidate` 骨架（reverse 支持挂点已存在）、`path_clearance`/`footprint_*` 工具、`select_entry_route`/`qualify_production_entry_route`、restage lifecycle（`entry_recovery.plan_reverse_phase` 已用 `reverse_speed_cap_mps`）、R2 校准/分析/qualification 三模块、motion ledger。

**不应修改**：Agent-Kernel（唯一生产执行授权）、`parking.move`、生产授权/Session/Permit 链、forward 证据链、全部安全阈值（0.2/0.1 m clearance、45°/0.9 clamp、15 m/6.0 m 预算、TTL 1800 s、STEER bins 定义）、`execution_ready` 硬编码 False。

**需要新增的测试**：
1. 集成转换契约单测（envelope→telemetry；缺失/冲突/过期 qualification → fail-closed UNMEASURED）。
2. 双向 discovery 端到端离线测试（用 LOOP-09 终态与保存几何：reverse 候选应到达 selector；forward 稀缺场景仍 SAFE_STOP）。
3. evaluator 拒绝路径翻转测试（注入 envelope 后 `reverse_steering_unmeasured` 消失、clearance 检查真实执行）。
4. reverse tracking preview 与 forward 模型的一致性/退化测试。
5. 未覆盖 steering 区间请求 → 拒绝（外推禁令的回归测试）。

**离线验证要求**：以 LOOP-09 保存终态/几何做 discovery+evaluator 全链重放（`reproduced_analysis` 模式），输出候选生成/评估/排序审计；零 motion、零 CARLA。

---

## 13. Offline acceptance criteria（修复验收的最低离线门槛）

1. 在 LOOP-09 终态重放中：≥1 个 staging 位姿产生 reverse 候选且通过全部现有 evaluator 门（支持、clearance、preview、预算）——或明确列出每个失败位姿的具体拒绝原因链。
2. 缺失/过期/冲突 reverse qualification 注入时全链 fail-closed（状态与 reasons 可断言）。
3. 未测量 steering 区间候选被拒且有专属 reason（无外推）。
4. `execution_ready/reverse_execution_ready/staging_execution_ready` 在所有成功分支仍为 False（硬编码不被绕过）。
5. Forward 语义回归：forward-only 配置行为与 LOOP-09 完全一致（不放宽）。
6. 全部现有 WP1/WP1-R2/loop09 测试不回归。

---

## 14. Remaining risks

1. **响应换算风险**：cmd→等效车轮角的任何映射未经真实验证（slip ~29°@0.9）；首条真实 reverse 执行必须按未验证假设处理并全程 guard。
2. **测量域外风险**：0.05–0.50 bins、变速度、长弧、cusp 动态均无数据；中间档内插非线性（2.56×）。
3. **Entry 侧风险**：即使 restaging 成功，Entry 在新 endpoint 的可行性（116 候选全 FORWARD 生成器、start 0.05 m/5° 约束、preview 净空）完全未验证（H6 UNKNOWN）。
4. **障碍数据风险**：运行时探针集不可复现，swept-clearance 判定依赖未保存的 29 点集；建议后续把探针集持久化进 evidence。
5. **工作区风险**：关键文件（`forward_staging_discovery.py`、reverse 模块等）untracked，HEAD 不含这些修改；行号与内容随未提交工作区漂移。
6. **本调查的边界**：全词汇推导未对全部 107 位姿求完（计算时间限制），但 forward 空集为 107/107 全量验证；clearance 复算已作废并如实降级为 UNKNOWN——**本报告不存在被无效计算支撑的结论**。

---

## 最终回答

**Does LOOP-11-05 genuinely enable production Restaging, or has it only established Reverse Calibration qualification?**

**它只建立了 Reverse Calibration qualification。** 生产 Restaging 的使能被四个相互独立的事实阻断：(1) 校准结果到生产 planner 的集成不存在（H1，源码级证实）；(2) 真实测量仅覆盖 2 个 steering 工作点/单速/短段，无响应模型与换算契约（H3 PARTIALLY_CONFIRMED）；(3) reverse 轨迹的 tracking preview 与 swept-hull clearance 从未被任何一方计算（B2/B6，UNKNOWN）；(4) Entry 侧兼容性从未被评估且当前 Entry 生成器只产 FORWARD 候选（H6 UNKNOWN，B5）。LOOP-09 的失败本身是 forward-only 配置（U1）叠加 Alignment 终态几何（U2）的结构性结果，与 reverse 校准无关。**将 UNKNOWN 判为 PASS 的任何表述都被本调查拒绝。**

——调查结束（只读；未修改任何文件、未执行任何运动；本报告为唯一新增文件）。
