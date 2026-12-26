# CAP-SIM-LOOP-13-WP4-A6-C0 — GLM-5.3 只读验收材料

- 任务：CAP-SIM-LOOP-13-WP4-A6-C0 — Production Reposition Runtime Readiness & Minimal Fix
- 基线：branch `cap-learn-04-trajectory-to-skill`，HEAD `62864eb7efc9ca3eb457d41a0916817017bab1f5`
- 评审方式：只读。本阶段未运行 CARLA 车辆运动，未创建 Session/Ego，未调用 Kernel `parking.move`，未重启任何服务，未修改 `Agent-Kernel/`，未 commit/push。

## 1. 修改文件

| 文件 | 状态 | 必要性 |
|---|---|---|
| `src/vln/carla/production_reposition.py` | 既有未跟踪文件（本次修改） | P2-2：start speed 缺失/非法/未停止 fail-closed；生产模式强制动态约束 |
| `scripts/carla_cap07b03_align.py` | 既有 modified 文件（本次修改） | 生产舞台复用统一 start-speed 校验；持久化 preflight / occupancy / alignment handoff；失败态 JSON 安全记录 |
| `tests/vln/test_cap_sim_loop_13_wp4a6b_production_reposition.py` | 既有未跟踪文件（本次仅改 1 个离线用例） | 历史 run14 离线几何复算改用显式离线 clear dynamic fixture（生产已禁止 `require_dynamic_constraint=False`） |
| `tests/vln/test_cap_sim_loop_13_wp4a6c0_reposition_readiness.py` | 新增未跟踪文件 | 本次 C0 针对性安全/持久化/调用链测试 |

未修改 `Agent-Kernel/`、历史运行工件、其他用户 dirty/untracked 文件。

## 2. P2-2 修复

`src/vln/carla/production_reposition.py`：

- 新增 `_resolve_start_speed` / `check_production_start_speed`（L135–L211）：
  - 字段缺失或 `None` → `START_SPEED_MISSING`
  - 非数值/字符串/bool/NaN/Inf/负数 → `START_SPEED_INVALID`
  - `speed >= tolerances.stop_speed_mps`（沿用原阈值，未修改）→ `START_VEHICLE_NOT_STOPPED`（原因保留 `start_not_stopped` 子串）
  - 不再把缺失 speed 解释为 0
- `plan_production_reposition`（L594–L624）先执行该检查并立即 `_refuse`；拒绝元数据仍保留真实 pose（`start.x/y/yaw_rad`）与 `start.speed_mps=None`、`start.speed_evidence`。
- 生产调用链 `_run_production_reposition_after_calibration`（`scripts/carla_cap07b03_align.py:9609`）复用同一函数；真实速度来源为 `_measure` → `_state`（CARLA `ego.get_velocity()` 合成，`scripts/carla_cap07b03_align.py:464-478`）。失败记录写 `production_reposition.json`，NaN/Inf 以 `"nan"/"inf"` 字符串安全保留，不伪造为成功值。

## 3. 生产调用链（源码位置）

`scripts/carla_cap07b03_align.py:_run_production_reposition_after_calibration`（L9503 起）：

1. 真实 post-calibration 读取/停止检查：`_measure` L9597；`check_production_start_speed` L9609（另校验 `stability.stable`）
2. Steering Evidence 有效性/新鲜度：`evaluate_steering_evidence_validity(..., mode=EVIDENCE_MODE_LIVE)` L9623
3. Staging Entry feasibility / budget：`_evaluate_entry_feasibility_live` L9647
4. 场景/动态约束：`production_reposition_target` + `cal_start.build_calibration_dynamic_constraint` L9692
5. 规划：`plan_production_reposition(..., require_dynamic_constraint=True)` L9721；`production_reposition.py:625` 拒绝任何非 `True`；`:657` 缺失约束拒绝
6. Preflight：`_reposition_preflight` L9754；持久化 `production_reposition_preflight.json` L9763
7. 既有 Kernel 执行链：`execute_reposition_plan` L9789（每 phase 单次 Permit / HMAC / `parking.move`，`max_replans=0`）
8. 停止/真实终态读取：`_measure` L9857（brake + 稳定样本）
9. 重新观测：`_capture_calibration_scene_observation(..., phase="post_reposition")` L9889
10. 真实终态一致性/动态变化/Evidence 复验：L9990 起；`verify_alignment` L10047；`_evaluate_entry_feasibility_live` L10066
11. Alignment handoff：`alignment_handoff.json` L10123，使用真实 `post_state`（非规划预测值）

不会重新执行 Approach / 创建 Ego / 创建新 Kernel Session；复用 `target`、既有 planner/preflight/executor。`verify_calibration_pose_handoff` 继续由既有 gate 检查 `post_reposition_state == initial_state`。
历史离线候选 `REVERSE_CUSP_FORWARD_L1.00_RSL_r4.50` 未被硬编码或复用；每次运行实时重规划，离线结果缺少动态 Actor footprint，不能被本次生产决策复用。

## 4. 持久化工件与时机

| 工件 | 时机 | 内容 |
|---|---|---|
| `production_reposition_plan.json` | plan 返回后（成功/拒绝均写） | start/goal/speed evidence、全部候选及拒绝原因、dynamic check、evidence 有效性、selected、constraints/budget |
| `production_reposition_preflight.json`（本次新增） | 每 phase preflight 后、执行前 | phases + preflights（失败时仍写） |
| `production_reposition_execution.json` | `execute_reposition_plan` 返回后（成功/失败均写） | attempts（phase maneuver/request_id/intent_id/output、Kernel 关联 transaction、command/feedback/records、stop confirmation、collision_count）失败原因/class；无 token/HMAC |
| `production_reposition_post_reobservation.json`（既有） | post-reposition 采集后 | 场景/障碍/occupancy 摘要 |
| `production_reposition_post_occupancy.json`（本次新增） | post-reposition 采集/动态变化比较后 | occupancy 状态/frame/errors、完整 dynamic actor geometry、dynamic_change |
| `production_reposition.json` | 任意返回路径（`_finish`） | 聚合记录、原始失败原因、post_state/measurement、verification、entry feasibility |
| `alignment_handoff.json`（本次新增） | 成功且 staging/Entry feasibility 复验后 | 真实终态 state、measurement、verification、entry feasibility |

执行失败时仍读取真实 post-attempt state 并写入记录；不会写 `alignment_handoff.json`。

## 5. 测试（实际执行结果）

命令（离线，使用 `/home/gaosong/anaconda3/bin/python`）：

```bash
python -m pytest tests/vln/test_cap_sim_loop_13_wp4a6c0_reposition_readiness.py -q
# 30 passed in 20.13s

python -m pytest \
  tests/vln/test_cap_sim_loop_13_wp4a6b_production_reposition.py \
  tests/vln/test_cap_sim_loop_13_wp4a6a_production_continuity.py \
  tests/vln/test_cap_sim_loop_13_wp4a_calibration_start_pose.py \
  tests/vln/test_cap_sim_loop_13_wp4a_forward_evidence_consumption.py \
  tests/vln/test_cap_sim_loop_13_wp4a3_entry_recovery_preservation.py \
  tests/vln/test_cap_sim_loop_13_wp4a3_evidence_aware_alignment.py \
  tests/vln/test_cap18_03_08_05_reposition.py -q
# 99 passed in 403.20s (0:06:43)
```

合计 129 passed，0 failed，0 skipped。

覆盖：speed 缺失/None/NaN/Inf/字符串/bool/负数/达到或超过阈值均拒绝；有效停止速度可进入规划；生产 stage 在 speed 失败时不进入 planner/preflight/Kernel；缺失/UNKNOWN dynamic actor 拒绝；`require_dynamic_constraint=False` 被拒绝且源码 AST 检查生产调用恒为 True；Evidence 过期/缺失/无 support envelope/需求超包络/策略最小包络不足拒绝；plan/preflight/execution/occupancy/post-state/handoff 持久化；执行失败保留失败记录与真实状态；post-reposition 真实终态不被预测值替代。

## 6. 建议 GLM 验证重点（只读）

1. `production_reposition.py` L135–L211、L594–L627、L650–L663：P2-2 是否真正 fail-closed，阈值是否未放宽，reason 是否可区分 `START_SPEED_MISSING` / `START_SPEED_INVALID` / `START_VEHICLE_NOT_STOPPED`。
2. `scripts/carla_cap07b03_align.py` L9597–L9626、L9721–L9789：生产 start speed 来源为真实 `_state`，dynamic constraint 从新鲜 observation 构建且强制 `True`。
3. `execute_reposition_plan` 与 `_reposition_preflight` 调用链是否仍为既有 Permit/HMAC/`parking.move` 路径；是否无新 Session/Ego/Approach。
4. 持久化工件是否足以支持真实运行 RCA（尤其是失败态与动态 actor/occupancy 证据）。
5. 测试文件覆盖是否与上述安全条件一致；是否存在阻止一次受控真实运行的 P0/P1 问题。

可选只读复核命令（不写缓存、无 CARLA/Kernel）：

```bash
/home/gaosong/anaconda3/bin/python -m pytest -p no:cacheprovider \
  tests/vln/test_cap_sim_loop_13_wp4a6b_production_reposition.py \
  tests/vln/test_cap_sim_loop_13_wp4a6c0_reposition_readiness.py -q
```
