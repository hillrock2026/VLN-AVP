# CAP-18.03-08-32 GLM-5.3 独立评审报告
## Dynamic Safety Corridor Sampling Closure（对 CAP-31 基线的增量评审）

- 评审执行（UTC+8）：2026-12-15
- 评审者：GLM-5.3（独立验收；同时是 CAP-31 独立评审报告的作者，CAP-31 P2-1 即本轮修正对象）
- 基线：CAP-31 实施 + `CAP-18.03-08-31_GLM_Independent_Review.md`（本日 19:51）
- 评审性质：只读。未启动 CARLA、未执行车辆运动、未创建 Session/Permit/HMAC、未调用 `parking.move`、未修改任何源码。

---

## 1. Final Verdict

| 评审要求项 | 判定 |
|---|---|
| OFFLINE_IMPLEMENTATION_VERIFIED | **PASS** |
| SAMPLING_COVERAGE_VERIFIED | **PARTIAL**（盲带减半已证实；未消除，残余 0.235 m 盲带与径向楔形盲区仍在） |
| DEADLINE_FAIL_CLOSED_VERIFIED | **PASS** |
| REAL_CARLA_RPC_LATENCY | **NOT_VERIFIED** |
| REAL_RAYCAST_SELF_HIT | **NOT_VERIFIED**（几何上 origin 距真实 hull 最近 1.04 cm，行为未实测） |
| READY_FOR_READ_ONLY_CARLA_VALIDATION | **YES**（附注：P3-1 文档数值应更正；残余盲带为已披露设计属性） |

**总裁决：ACCEPTED_WITH_NOTES。** CAP-32 严格限定在 CAP-31 评审 P2-1 的修正范围内，实现正确、fail-closed 语义完整、无回归；但采样覆盖是"减半"而非"消除"，且 0.9405 m 数值声明错误再次出现（本次写入了代码注释、报告和测试容差断言），必须如实记录。

---

## 2. 实际修改范围（独立核验）

CAP-32 时间窗（12-15 19:55–19:58）内触碰的文件仅：

| 文件 | 改动 |
|---|---|
| `src/vln/carla/reposition_safety.py` | 净增 29 行，全部定位为：(a) `DEFAULT_CORRIDOR_LATERAL_FRACTIONS` 5→9 分数（:98-111，+12 行）；(b) `_plan_metadata` 增加 `total_observation_count`/`expected_probe_rpc_calls`（:606-607，+2）；(c) 采集循环 `probe_rpc_calls` 计数（:1147/:1166/:1241，+3）；(d) 采集后 deadline 复查（:1295-1296，+2）；(e) metadata 三键（:1326-1328，+3）；(f) 最终超时→ERROR 转换守卫（:1336-1342，+7）。`evaluate_dynamic_safety` 判定逻辑体逐行核实**未改动**（全部 reason code 与行移一致）。 |
| `tests/vln/test_cap18_03_08_31_restaging_dynamic_safety.py` | 仅同长度替换适配：63→75、center beam `corridor_02`→`corridor_04`、oblique ray `corridor_01/03`→`corridor_02/06`（±0.5 物理位置不变）、`ray_calls 63*2→75*2`；行数 1440→1440，34 项测试函数全部保留，`test_existing_safety_thresholds_are_unchanged` 原样通过。 |
| `tests/vln/test_cap18_03_08_32_dynamic_safety_sampling.py` | 新增，20 项测试。 |
| `artifacts/cap-18-03-08-32/dynamic_safety_sampling_report.md` | DeepSeek 报告。 |

**未触碰**（独立核验）：`scripts/carla_cap07b03_align.py`（mtime 仍为 CAP-31 的 18:23，动态检查集成点原样）；`Agent-Kernel/**` 与 `runtime_host/**`（mtime 2026-12-03）；被跟踪文件的修改列表与 CAP-31 评审时逐项一致（全部为先前 dirty 状态）；`git log` HEAD 仍为 62864eb，无新提交。无无关文件修改。

---

## 3. 评审问项逐项核验

### 3.1 九条 corridor 位置与 0.94 vs 0.9405（重点项）

用生产 `PARKING_FOOTPRINT` 直接复算（`src/vln/carla/parking_verdict.py:80`）：

- **生产 half_width = 0.94**（不是 0.9405）。实际 corridor 偏移 = fraction × 0.94 = **±0.94 / ±0.705 / ±0.47 / ±0.235 / 0 m，间距 0.235 m**。
- 代码注释（reposition_safety.py:99-100）、DeepSeek 报告 §2（"half_width=0.9405 m"、"-0.9405…+0.9405"）、以及 CAP-32 测试 `test_corridor_sampling_...` 中的硬编码元组 `(-0.9405, -0.705375, ..., +0.9405)` 均为 **0.9405 族数值——与生产实际不符**。测试该断言以 `abs=1e-3` 容差通过（0.0005 < 1e-3），**容差掩盖了偏差**；同一测试内相邻断言（按 `plan.footprint_half_width_m` 精确比较，abs=1e-6）验证的才是真实 0.94 布局。
- 0.9405 是 charger 真实 bbox 半宽（测试 fixture 与真实几何数据），生产 footprint 有意取 0.94（窄 0.5 mm）。**安全影响可忽略**（0.2 m clearance 主导；最外 ray origin 仍在外侧 2 cm，距真实 hull 最小距离 1.04 cm，与 CAP-31 复算一致）。
- 归类：**P3-1 文档/声明精度问题**（CAP-31 P3-1 的延续，本轮未更正反而写入代码注释）。

### 3.2 前后横向采样几何与盲带缩减（forward / reverse / curved）

用生产 `build_safety_probe_plan` + `evaluate_dynamic_safety` 独立复算（0.1 m 半径细杆置于 leading 前方 0.5 m）：

| 横向位置 | 旧 5-ray | 新 9-ray |
|---|---|---|
| ±0.235 / ±0.705（旧盲带中心），forward | 不被任何 beam 携带（漏检） | **BLOCKED**（corridor 命中） |
| ±0.235 / +0.705，reverse | 不被任何 beam 携带（漏检） | **BLOCKED** |
| +0.235，curved（steer=0.5） | — | **BLOCKED** |
| ±0.1175 / ±0.3525 / ±0.5875 / ±0.8225（**新**盲带中心），forward 与 curved | 不可见 | **仍不可见（残余盲带）** |
| 左转 sweep 外凸角点（方位角 24.2°，介于径向 22.5° 射线之间） | — | 不可见（径向楔形盲区，CAP-31 已披露，本轮范围外、未回归） |

结论：**盲带宽度由 0.47 m 减半至 0.235 m**（横向尺度 ≥ 0.235 m 的障碍物必然被至少一条 corridor ray 命中——CAP-32 测试以 r=0.13 m > 0.235/2 的障碍物在 56 个子用例中验证了这一点）；横向尺度 < 0.235 m 且中心位于新中带的细障碍物仍会漏检至碰撞传感器接触。DeepSeek 声明的是"间距减半"（属实），未声称消除——判定 **SAMPLING_COVERAGE_VERIFIED = PARTIAL**。

### 3.3 78 个观测 ID、RPC 记账、重复与缺失

- 独立枚举：48 radial（`radial_00..15_h0..2`）+ 27 corridor（`corridor_00..08_h0..2`）+ 3 ground（`ground_00..02`）= **78 个 ID，全部唯一**；corridor ID↔偏移映射逐一核实（corridor_03 = −0.235 等）。
- RPC 记账：`probe_rpc_calls` 在每次实际调用前自增（:1166/:1241）；deadline 跳过的观测不计数、不调用。测试 7 断言 `probe_rpc_calls == session 实际调用次数` 且超时场景 `< 78` ✓。每 tick 生产 RPC 数 = 66 → **78**（顺序执行，不批量）。
- 重复观测（同 ID 两条）→ ERROR `duplicate_ray_observation`（测试 5 + 既有 evaluator 逻辑）✓；缺失 → UNKNOWN `observation_missing` ✓；ERROR/stale/off-beam 语义不变 ✓。
- **对齐航向的重复射线段**：yaw 恰与径向 0° 对齐时 `radial_00_h{0,1,2}` 与 `corridor_04_h{0,1,2}` 线段完全相同 → 最多 3 次重复 cast。独立复算证实恰为 3，DeepSeek 报告如实披露且未去重（保号/保账目的下合理）——P3-2 备案。

### 3.4 超时与 deadline

四层机制全部独立核验：

1. 全局 deadline = `started + probe_timeout_s`（:1146），共享于 ray 与 ground 两个循环。
2. 循环头预检：越限即对剩余全部观测标 ERROR `probe_timeout`，不再调用 RPC（测试 7 断言实际调用数 < 78）。
3. 单次调用后检查：`captured − call_started > timeout or captured > deadline`（:1179/:1254）。
4. **采集后复查（新增）**：`finished > deadline → timed_out=True`（:1295-1296）；最终守卫 `if timed_out and result.status != SAFETY_ERROR: → ERROR`（:1336-1342）。

### 3.5 超时/不完整观测不可产生 CLEAR

- 结构性证明：`timed_out=True` 必然伴随至少一个 `status="ERROR"` 观测 → evaluator 的 errors 非空 → `ERROR > UNKNOWN > BLOCKED > CLEAR` 优先级下结果必为 ERROR；即便出现例外路径，:1336 最终守卫强制转换。
- **独立受控时钟实验**（本评审自建，非复用测试）：
  - 构造全部 78 个观测有效（would-be CLEAR）但 `finished` 越限 → 实际返回 **ERROR `raycast_error`，`timed_out=True`** ✓；
  - 构造障碍物在环（would-be BLOCKED）+ deadline 越限 → 返回 **ERROR**（超时压倒 would-be BLOCKED，验证 ERROR 优先级）✓。
- 判定 **DEADLINE_FAIL_CLOSED_VERIFIED = PASS**。

### 3.6 CAP-31 基线保持

- 执行顺序：`command.done → 动态检查 → apply_control` 的集成点在 `carla_cap07b03_align.py`（mtime 未变，diff hunk 与 CAP-31 评审一致）——原样。
- 停止生命周期 / Kernel 权：本轮零改动（§2），CAP-31 评审结论继续成立；CAP-32 测试 9/10 在 75-ray 记账下重新验证了"逐 tick 检查、BLOCKED 后不 apply、无下一 permit"。
- 阈值：`test_existing_safety_thresholds_are_unchanged` 原样通过（45°、0.20、0.50、0.05、15.0、1800 s、1.0、0.35、7.0）；`probe_timeout_s=1.0`、`max_observation_age_s=1.5`、sweep step、ray heights 均未变。

### 3.7 测试复跑（本评审独立执行）

| 套件 | 结果 |
|---|---|
| `test_cap18_03_08_32_dynamic_safety_sampling.py` | **20 passed**（0.65 s）——与声明一致 |
| `test_cap18_03_08_31_restaging_dynamic_safety.py` | **34 passed**（0.74 s） |
| executor/回归集（telemetry+cap30/24/23/08/28/29） | **85 passed**（28.1 s） |
| restage lifecycle + entry aware | **28 passed**（8.5 s） |

20 项 CAP-32 测试均驱动生产几何/判定/采集函数（或真实 driver+fake session），非纯 mock 返回值；盲带测试同时以旧布局复现 CAP-31 P2-1（`valid_hit_count == 0` 且 CLEAR）并以新布局验证 BLOCKED——前/后对照有效。

---

## 4. Findings

- **P3-1（文档精度，复发）**：0.9405 族数值再次写入代码注释（reposition_safety.py:98-100）、DeepSeek 报告 §2/§3、以及测试的 `abs=1e-3` 容差断言（test_cap18_03_08_32:154-167）；生产实际为 half_width=0.94 → 偏移 ±0.94/±0.705/±0.47/±0.235/0。安全无影响；建议将注释/报告数值更正为 0.94 族，并将该测试断言改为精确 0.94 元组（相邻断言已是精确的，本条仅消除误导）。
- **P3-2（备案，已披露）**：对齐航向下最多 3 次重复 cast（radial_00_h* ≡ corridor_04_h*）；不去重合理，实际浪费 ≤3 RPC。
- **P3-3（固有属性，已披露）**：残余 0.235 m 中带盲区与 22.5° 径向楔形盲区仍在——细障碍物（横向尺度 < 0.235 m）在新中带内仍漏检至碰撞传感器接触。属有限采样设计属性，非本轮缺陷；若未来要求进一步缩减，需再次加密（如 17 分数/间距 0.1175 m，RPC +18）或逐 tick 偏置。
- **P3-4（离线限制，非缺陷）**：真实 RPC 时延、自命中、真实动态实体行为 NOT_VERIFIED（见 §5）。

未发现 P0/P1/P2。

---

## 5. NOT_VERIFIED 项

1. **REAL_CARLA_RPC_LATENCY**：78 次顺序 `world.cast_ray` RPC 在真实 CARLA host 上能否稳定落于 1.0 s deadline 内未实测（离线仅证明：平均 ≤ ~12.8 ms/次可满足；> ~13 ms 将触发 fail-closed ERROR，方向安全但会阻断 Restaging）。
2. **REAL_RAYCAST_SELF_HIT**：ray origin 距真实 hull 最近 1.04 cm 时的真实自命中行为未实测（若发生则每 tick BLOCKED，fail-safe 但瘫痪执行）。
3. 真实 `cast_ray` 返回类型/命中语义、真实动态实体交会、`brake_to_stop` 后实际静止与 handler/Host/Bridge 终态——均无本轮证据（与 CAP-31 评审 §6 相同，状态不变）。

---

## 6. 结论

CAP-32 以最小增量（+29 行生产代码、+12 ray）正确闭合了 CAP-31 评审 P2-1 的主要缺口：corridor 采样间距减半（0.47→0.235 m，实测 0.94 系坐标），RPC 记账与 78 观测 ID 完整一致，deadline fail-closed 由三层机制加一层采集后守卫构成，且本评审用受控时钟独立证实"超时/不完整观测在任何优先级组合下都不可能产生 CLEAR"。CAP-31 的执行顺序、停止生命周期、Kernel 授权与全部既有阈值保持原样，四个测试套件共 167 项全部通过。

**READY_FOR_READ_ONLY_CARLA_VALIDATION = YES**：建议的只读 CARLA 观测验证应采集——每 tick 78 RPC 的实际时延分布与 1.0 s deadline 裕度、ray origin 邻域自命中行为、真实命中点落在 beam 线段的偏差分布（0.05 m 一致性容差的实测校准）。该验证仍不得执行车辆运动；真实运动授权需在此之后另行评估。
