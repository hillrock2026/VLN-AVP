# CAP-18.03-08-38 GLM-5.3 独立只读评审
## Dynamic Safety Geometry & Alignment Stop-Record Integration Closure

- 评审执行（UTC+8）：2026-12-16
- 评审者：GLM-5.3（CAP-31/32/34/36 独立评审、CAP-37 执行负责人，同一评审者）
- 性质：只读评审。未修改源码、未启动 CARLA/车辆运动、未重启服务、未修改 Agent-Kernel、不授权第二次真实运行。

---

## 1. 各 WP 裁决

| WP | 裁决 |
|---|---|
| WP1 stop-record lifecycle | **PASS**（无 P0/P1/P2） |
| WP2 dynamic safety geometry | **PARTIAL — conditionally conservative**（数学正确、相对实测 bbox 精确保守；0.03m margin 非已证上界；UNKNOWN 如实保留） |
| WP3 regression quality | **PASS**（41/41 通过，驱动真实生产代码；全部为离线验证） |
| WP4 git provenance | **PASS**（供给 diff = 全量 32 tracked 文件工作树 diff；Agent-Kernel 条目为 12-03 历史 dirty；CAP-38 改动可完全隔离） |
| **Overall** | **ACCEPTED_WITH_NOTES** |

**对中心问题的回答**：CAP-38 真实恢复了 stop-record 集成的生产安全性（WP1 有完整代码与测试证据），并且新的 bbox 探针起点在数学上是精确的旋转盒投影、对 CAP-37 观测到的自命中形成有效规避。但 **bbox+3cm 包络并未被证明覆盖真实 PhysX collision hull**——margin 是基于单次观测（最小越界 1.39cm）的经验估计，碰撞壳精确几何为 UNKNOWN。设计的关键安全属性在于：**若包络欠覆盖，后果是 ray 起点再次落入壳内 → hit==origin → BLOCKED → SAFE_STOP（fail-safe），绝不产生虚假 CLEAR**。因此 CAP-38 是"以 fail-safe 方式恢复就绪并保留全部 UNKNOWN"，而不是"证明了碰撞壳覆盖"。UNKNOWN 状态未被抹除：ACTOR_ID_UNKNOWN、碰撞壳精确范围 UNKNOWN、修复后真实运行行为 NOT_VERIFIED。

---

## 2. WP1 — Stop-record lifecycle：PASS

独立核验（源码位置为当前实际行号）：

- **`_execution_record_trace_pose`**（carla_cap07b03_align.py:378-419）：`record_kind=="dynamic_safety_stop"` 严格读取嵌套 `pose`（yaw_deg 或 yaw_rad 回退）；其余记录读 flat `x/y/yaw_deg`。`_execution_record_pose_number`（:372-375）以 `type(value) not in (int, float)` 拒绝 bool、以 `isfinite` 拒绝 NaN/inf；malformed 一律 `ValueError("execution_record_malformed:...")`——**不制造零位姿、不改写原记录**。
- **5 处 consumer 全部改造**（:1501 `_execute_restage_phase`、:2711 `execute_reposition_plan`、:3443 `_run_post_reposition_alignment._on_phase`、:3779 `_run_lateral_correction`、:6263 alignment main）——逐一读取上下文确认。
- **BLOCKED verdict 存活**：main 循环 `stop_records` 原样入 `round_record["dynamic_safety_stop_records"]`（:6254-6261）；`safety_stop is True` 分支（:6291-6296）`stop_reason="phase_safety_stop:"+原值` 后 break；结果 `status/decision=SAFE_STOP`（:6608-6619）、`error=stop_reason` 原始原因（:6621-6632）。
- **无额外 apply_control / Permit**：safety_stop 分支先于一切 continuation 逻辑；测试断言仅 1 次 kernel 调用。
- **授权吊销**：失败路径（:6635-6645）与异常路径（:6699-6707）均 `revoke_alignment_authorization`。
- **预算记账**：`budget.record_round(moved)` 在 break 前（:6284）——被阻断 phase 的实际位移（含制动）诚实入账，rounds_used/rounds 记录保留。
- **transaction 终态不被混淆**：round_record 保留 `kernel.transaction.status="completed"` 与 `execution.safety_stop=True` 并列（测试 :614 明确断言二者同时存在）——completed transaction ≠ parking success。
- **回调异常不静默续行**：`run_restage_phase_loop` 的 `on_phase` 调用无 try/except 包裹——malformed ValueError 直接传播中止循环（test_on_phase_malformed 以 `pytest.raises` 验证）。

## 3. WP2 — Dynamic Safety Geometry：PARTIAL（conditionally conservative）

### 3.1 独立复算（全部自原始工件与生产代码重算）

- **CAP-37 命中=origin 独立证实**：以 run-01 pose（-4.0344, -17.049, yaw −88.8152°）重建旧 footprint-based origins——radial_02 计算值 (-3.0991, -16.1137) 与记录 hit 距离 **1.1e-05 m**；radial_14 (-3.0602, -18.0232) 距离 **2e-06 m**。PhysX 在射线起点（贴合碰撞壳）返回 t≈0 命中——自命中几何上成立（actor ID 仍 UNKNOWN，CAP-38 如实标注）。
- **真实 bbox**（run-01 alignment/result.json）：charger extent (2.503, 0.9405, 0.7702)；包络输入采用 cap-18-03-06 scene_snapshot 的 location (−0.0036, 0, 0.763) 与 rotation (0.20141°, −0.000146°, 0.003514°)。
- **旋转组合数学正确**：`parse_ego_collision_envelope`（reposition_safety.py:403-466）的矩阵即 UE4 yaw-pitch-roll 旋转矩阵，行向量为旋转后基向量在父坐标系的分量——`half_x = Σ|M[0][j]|·padded_j` 的行投影正确。交叉验证：单位旋转 → extent 原值；90° yaw → x/y 互换；30° yaw + 非对称 bbox location（x=−0.10）→ **全部 48 条 radial origin 精确等于包络出口 + 0.02**（误差 <1e-9）。
- **实际包络边界（含非零 bbox location）**：`[−2.5394, 2.5322, −0.9706, +0.9706]`——非对称（x 因 location 偏移），实现正确；报告 §C.3 的 "±2.5358" 为对称化简写（P3 文档精度，metadata 本身精确）。
- **新 origin 复算**：radial_02 local (−0.9451, **+0.9850**)、radial_14 (+1.0260, +0.9844)——与报告逐位一致；距 CAP-37 命中点 4.23/4.42 cm（报告 0.0423/0.0441）。
- **corridor 前/后 origin**：forward 用 `envelope.local_x_max+0.02`（+2.5522）、reverse 用 `−local_x_min+0.02`（−2.5594）——非对称边界正确分侧使用。
- **UNKNOWN fail-closed**：`ego_geometry=None` 或畸形 → UNKNOWN `invalid_safety_inputs`、**0 次 ray 调用**（独立实验证实）；包络解析异常（origin 不含 actor 原点、非有限等）同路径。
- **障碍检测保持**（新 origin 下）：corridor 中心 0.3m 外障碍 → BLOCKED `stop_distance_violation`；侧向 radial 0.1m 外 → BLOCKED `swept_footprint_clearance_violation`；远障碍 → CLEAR（正确）；地面洞 → BLOCKED `ground_missing`；离线束 hit → ERROR `ray_hit_off_beam`（评审实验意外再次证实该校验 fail-closed）。
- **clearance 判定未改**：仍用 `target.footprint`（0.94）与 0.20 m 阈值；包络**仅用于 origin 放置**。
- **margin 锁定**：`check_reposition_dynamic_safety` 不暴露 margin 参数；两个生产调用点（:828、:2987）只传 `ego_geometry` → 默认 0.03。

### 3.2 保守性判定：**conditionally conservative**

- 数学上相对**实测 bbox** 精确保守（旋转投影无近似误差）。
- `+0.03 m` margin 是**经验估计而非已证上界**：证据仅为一个方位（45° 对角）的最小越界 1.39 cm；碰撞 hull 来自 PhysicsAsset（CAP-38 对 BoundingBoxCalculator.cpp 的只读考证与 CARLA 已知架构一致：`actor.bounding_box` 是视觉 mesh bbox，非碰撞体）；悬挂/载荷可改变壳位。若真实壳某方向超出 bbox+3cm → 起点再度入壳 → hit==origin → BLOCKED → SAFE_STOP：**错误 margin 的失效方向是可用性（再次安全停），不是安全放行**。
- 附带权衡（评审指出，报告未明示）：origin 外移使射线**死区**从旧 footprint+2cm 壳（侧向 ~0.954）扩大到包络+2cm 壳（侧向 ~0.99）——壳内 ~5cm 环带对 ray 不可见，只能依赖静态 perception obstacle_points（每 tick 静态 clearance 检查仍在）与 collision sensor 兜底；生产速度 0.12–0.15 m/s 下暴露有界。此为 origin-based 探测的固有属性，非新风险逻辑。

## 4. WP3 — Regression quality：PASS

- `test_cap18_03_08_38_cap37_closure.py`：15 函数 → **41 项全部通过**（0.64s，独立复跑）。
- 质量确认：alignment `main()` 测试以 fake runtime/bridge/session 驱动**真实主循环**（非 mock 返回值断言），断言 exit 3、SAFE_STOP、原始 BLOCKED reason 逐字保留、仅 1 次 round、`dynamic_safety_stop_records` 原样保留、budget 0.0/rounds 1、authorization revoked；`_on_phase` 测试驱动真实 `_run_post_reposition_alignment` + `run_restage_phase_loop`；几何测试覆盖 bbox padding、非零 location+rotation、malformed 抛错、12 组 yaw×reverse 的 origin-in-envelope 断言、CAP-37 自命中 extent 回归（新 origin 距实测命中 >4cm）、live geometry + 真实障碍并检、UNKNOWN 0-ray、driver 缺 geometry 不 apply。
- 范围界定：全部为离线验证；新 origin 的真实 CARLA 行为 NOT_VERIFIED（与禁第二次运行约束一致）。
- 本评审独立回归：CAP-38 核心集 142 passed + alignment/restaging/budget 回归 79 passed（共 221，0 failed）。

## 5. WP4 — Git provenance：PASS

- 供给文件 `cap18_03_08_38_git_diff.txt`（6262 行）= **对 HEAD 62864eb 的全量工作树 diff**（32 个 tracked 文件），含 Agent-Kernel/ 头文件、runtime_host、alignment_route（CAP-30 期 +998 行）等**历史改动**——不是 CAP-38 专属 diff。
- Agent-Kernel 条目为**历史 pre-existing dirty**：mtime 2026-12-03 23:37-38（早于 CAP-38 窗口 12 天）；独立 checkout `/home/gaosong/workspace/Agentic_Program/Agent-Kernel` `main@dcd1341` **0 dirty**。
- CAP-38 实际改动（mtime 窗口 22:47–22:51）完全可隔离：`carla_cap07b03_align.py`（tracked）、`src/vln/carla/reposition_safety.py`（untracked，1343→1568 行，含 21 处 envelope 引用）、`test_cap18_03_08_38_cap37_closure.py`（新增）、`test_cap18_03_08_31/32` 与 telemetry fixture（helper 增量）、报告。
- "git diff --stat 仅 2 个 tracked 文件"的说法指 **CAP-38 相关** tracked 文件（align + telemetry fixture）；其余 30 个 tracked-modified 为历史。G.2 已解释 untracked 情况——表述略歧义，非失实。
- CAP-37 工件完整性：`CAP-37_Execution_Report.md` sha256 前缀 `19e2961b`、`run-01/dynamic_safety_stop.json` `7c84bea5`——与报告声明一致，未被改动。
- 本评审全程零工作树改动。

## 6. Findings

**P0/P1/P2：无。**

- **P3-1 死区扩大未明示**：包络+2cm origin 使侧向 ~5cm 环带对 ray 不可见（§3.2）；依赖静态 obstacle_points 与 collision sensor 兜底。建议在 `uncovered_regions_note` 与运行验收点中显式记录。
- **P3-2 报告包络数值对称化简**："±2.5358" 实际为非对称 [−2.5394, 2.5322]（location 偏移所致）；实现正确，仅文档数字不精确。
- **P3-3 坡道场景 2D 近似未量化**：包络为 actor-local XY；世界水平射线在 pitch≠0 时与 actor XY 平面有偏差。本场景车库近平（pitch≈0.2°）可忽略；若未来有坡道场景需重审。
- **P3-4 margin 可由直接调用 `build_safety_probe_plan` 的测试代码调小**（生产路径已锁定默认值）——保持现状即可，建议不要在生产 check 函数上暴露 margin 参数（当前已如此）。

## 7. Evidence gaps（不可离线闭合）

1. 真实 PhysX collision hull 是否完全落在 bbox+0.03 包络内（UNKNOWN）。
2. CAP-37 命中是否确为 ego（actor-ID UNKNOWN——几何+场景排除为强证据，非直接证据）。
3. 新 origin 在真实运动首 tick 的行为（CLEAR 期望 / 若欠覆盖则 BLOCKED）。
4. 加载场景、多实体交会下的探针行为。

## 8. Minimum necessary follow-up actions

1. 授权第二次受控运行时，验收点采用 CAP-38 §F.2（本评审确认其充分）：无 hit==origin、78/78 完整、若再现 origin 命中则以 BLOCKED SAFE_STOP 结束并保留 `dynamic_safety_stop_records`，不得重试/放宽。
2. 若需将 margin 从估计转为测量：在下一次授权的只读/受控阶段，用真实 ray_observations（多方位 origin-邻近命中）反推碰撞壳界，或经授权做 CARLA 侧只读碰撞几何导出；在此之前**不得调整 `DEFAULT_EGO_HULL_MARGIN_M`**。
3. CAP37-1 修复随本次源码生效，无需再改；第二次运行验收时按 CAP-37 报告 §G 采集 stop 生命周期字段。

本评审到此结束；未修改任何源码，未授权任何真实运行。
