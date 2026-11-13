# M1-VLN-AVP-CAP-10B-02-RESULT
# Target Binding Regression Fix

- 执行日期：2026-11-01
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- 分支 / HEAD：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 模型：`ZDTaichu5.0-9B`，`http://127.0.0.1:8100`（未重启、未修改权重/temperature/enable_thinking）
- CARLA：0.10.0，`UndergroundCarPark`
- Kernel host：`m1-cap08b02-build/kernel_host`（SHA-256 见 `environment.json`）
- 最终裁决：**PASS（P0 全部满足；S1 是经过证明的正确安全拒绝，不计为正向绑定成功）**

本任务恢复了 **S4/w7** 这一历史有效场景的 Target Binding：
CAP-10A 中 S4 的 Binding/Approach/Verification/Alignment 均成功（Entry 因路线几何失败）；
当前 CAP-10B 工作区曾因低视角证据顺序、无效 overhead recovery 视角和 identity 聚合问题
错误拒绝 S4。修复后，真实 CARLA + 真实 Taichu 在 S4 重新产生
`VACANT_SUFFICIENT → BOUND bay03`，并保持 OCCUPIED / UNKNOWN 拒绝规则不变。

S1/w6 场景仍然拒绝，且这是**正确行为**：bay11 的停放车真实遮挡了 bay03 的远端半区，
历史 CAP-08C 的 S1 BOUND 是在没有看到该区域时作出的较弱证据。报告不把 S1 拒绝
伪装成回归修复成功，也没有降低任何阈值。

---

## 1. 最终状态

### 1.1 真实正向绑定

| 项目 | 结果 |
|---|---|
| 场景 | S4/w7 short aisle，spawn `(-4.2, -11.7, 6.7)`，yaw `-83°` |
| 目标 | `bay03 / park_slot`；bay11 停放车辆占用 |
| 生产路径 | `live._run_binding`（真实 CARLA 相机 + 真实 Taichu） |
| 结果 | **BOUND `bay03`**，`executable=true` |
| 证据 | 2 个独立清晰视角：`v_high` + `v_high_oblique` |
| Assessment | `VACANT_SUFFICIENT`，identity `CONFIRMED`，2 accepted / 0 excluded |
| Ground Truth | bay03 空闲、bay11 占用；绑定目标与 GT 一致 |
| 耗时 | 2 次模型调用；模型 29.6 s；绑定总墙钟 36.3 s |
| Token | prompt 2,104 / completion 551（真实服务 usage） |
| 稳定复现 | 3 次独立 binding-only + 1 次 Session-managed，均 BOUND bay03 |

Session-managed 运行（`session_s4`）进一步证明：
`TARGET_BINDING ok → APPROACH ok（1 次 Kernel 授权执行，5.488 m）→
TARGET_VERIFICATION ok → ALIGNMENT ok`；
Entry 因既有路线几何 `required_steer_exceeds_limit` 被拒绝，**Entry 无运动**。
Binding 只产生目标绑定结果，未授予执行权限；所有运动仍经 Kernel Authorization。

### 1.2 安全拒绝

| 场景 | GT | 结果 | 关键数据 |
|---|---|---|---|
| S4 + bay03 被占用 | bay03 占用 | **拒绝**，`OCCUPIED_CONFIRMED` | 8 次调用；5 accepted OCCUPIED / 3 excluded；0 绑定 |
| S1 + bay11 被占用 | bay03 空闲 | **拒绝**，`NO_ACCEPTED_EVIDENCE` / occupancy `UNKNOWN` | 8 次调用；0 accepted / 8 excluded；cameras 看得到近半区但远半区被遮挡 |
| IDENTITY_UNKNOWN | — | **拒绝**（单元/集成契约测试） | 可见视角 identity 未确认 → 整体 UNKNOWN，`build_recovery_binding` unverified |
| 过期 / 重复 / 低质量 / 独立视角不足 | — | **拒绝** | 既有 CAP-10B 测试全部保留并通过 |

S1 的 5 个普通视角真实模型输出均为 `A: 占用 / B: 空闲 / Selected: B`
（即 bay11 占用、bay03 空闲）；recovery 视图没有产生可解析文本。
所有视角的几何遮挡比 0.231–0.513 均 ≥ 0.10，全部被排除；
这是“模型判断正确但证据不足”的拒绝，不是模型误判。

---

## 2. 根因

### 2.1 S1 的历史 BOUND 不是可恢复的安全绑定

几何复算（相机、bay03 polygon、bay11 parked charger cuboid，见
`root_cause.json` 和 `test_spatial_occlusion.py`）：

- 4 个正常视角的 critical LOS 遮挡：`0.5125 / 0.4750 / 0.4781 / 0.2604`。
- 被遮挡的是 bay03 的**远端半区**：`x < -8.58`；可见的是近端/开口半区 `x > -9.57`。
- 一个 nose-in 停在 bay03 的车辆会占据 `x ≈ -14.4 .. -9.4` 的远端半区，
  正好落在被遮挡区域；从 w6 的相机看不到它。
- 因此模型 `B: 空闲` 只证明了近半区空，不能证明整个车位空。
  历史 CAP-08C 在没有几何遮挡检查时接受了这个答案；CAP-10B 的拒绝是正确的安全收紧。

结论：**S1 不是应恢复的正向绑定场景**。在不移动车辆、不增加新观察位姿的前提下，
没有安全的相机视角能看到 bay03 远端半区（低天花板限制高度，侧向相机仍被邻车挡住）。

### 2.2 真正的回归：证据采集/聚合使有效场景 S4 被错误拒绝

CAP-10A S4 是历史有效场景（Binding/Approach/Verification/Alignment 成功，Entry 失败）。
在当前 CAP-10B 代码下复现时出现三个可证明的代码/证据路径问题：

1. **Recovery overhead 视角无效**
   `overhead_volume (0,0,3.6), pitch -42, yaw -70` 位于低天花板附近，
   实测 `NEAR_BLACK / LOW_VALID_PIXELS`，bay 四角出框；它既不能提供 identity，
   也不能提供 occupancy，导致“额外观察”永远失败。

2. **正常视角低角优先，遮挡视角可先产生错误 OCCUPIED**
   S4 的低视角 critical 遮挡 0.29–0.31，不能证明 VACANT，但模型在 `v_left2`
   曾给出 `A: 空闲 / B: 占用`；该 OCCUPIED 被接受并否决了两个清晰高视角的
   VACANT，形成 `OCCUPANCY_CONFLICT`。这是 CAP-10B-02 首次 S4 生产路径失败的
   直接原因（`probe_live_binding_s4/result.json`）。

3. **Identity 聚合被不合格视角污染**
   `assess_target_occupancy` 把所有 raw evidence 的 identity 都计入
   `identity_uncertain_ids`。一个出框/黑屏、从未看到目标的 recovery 视角
   （identity UNKNOWN）会把整体 identity 强制为 UNKNOWN，即使其它可见视角
   全部 CONFIRMED。这违反 Identity 与 Occupancy 的证据独立原则。

### 2.3 明确不是根因的项

- 不是模型切换：同一模型在 S1 的原始输出与历史一致，在 S4 也正确判断 bay11 占用。
- 不是 Context/Memory/Session 生命周期：绑定路径不依赖这些；CAP-11A 已测其 <0.2%。
- 不是图像质量阈值被错误放宽/收紧：高视角图像 `PASS`，低视角 `PASS`，
  S1 失败是几何遮挡而非质量。
- 不是 Ground Truth 参与运行时：GT 仅在实验后核验。

---

## 3. 最小修复

修改文件与关键 diff 见 `docs/evidence/vln-avp-cap-10b-02/changes.md`。

### 3.1 `scripts/carla_cap08c02_live_parking.py`

- 正常绑定视角改为**高视角优先**：`v_high`、`v_high_oblique`，再保留
  `v1 / v_left / v_left2`。当正式契约（2 个独立 accepted VACANT、
  identity confirmed、无 accepted OCCUPIED）已满足时，现有循环会停止；
  不再让已知遮挡的低视角先产生错误 OCCUPIED。
- `RECOVERY_VIEWS` 用低于天花板、几何独立且全角在框内的
  `v_high_recovery (2.4,1.0,2.8), pitch -22, yaw -50, fov 110`
  替换无效的 `overhead_volume`。
- 增加 `binding.assessment` span，记录 unified assessment 耗时；
  不改变任何判定逻辑。

### 3.2 `src/vln/nav/binding_recovery.py`

- `overall_identity` 只统计**身份相关**证据：
  `target_visibility != NOT_VISIBLE` 且 `image_quality_status != FAIL`。
- 仍要求存在 map-projected `target_identity`；可见但 identity 未确认的证据
  仍使整体 UNKNOWN。OCCUPIED 优先、UNKNOWN 降级、最小独立视角、遮挡阈值
  全部保持不变。

### 3.3 没有修改

- 未修改 `CRITICAL_OCCLUSION_EXCLUDE_RATIO=0.10` 或
  `CRITICAL_OCCLUSION_OCCLUDED_RATIO=0.50`。
- 未修改 OCCUPIED 接受/否决规则。
- 未修改 Kernel Session / Context / Authorization / CARLA 控制。
- 未修改模型参数、服务配置或 sibling Agent-Kernel clone。

---

## 4. 测试

| 测试 | 结果 |
|---|---|
| 全量 `tests/vln`（排除 2 个既有 images 计数断言） | **1645 passed, 13 skipped, 2 deselected** |
| Binding/Evidence 定向 | **61 passed**（spatial occlusion / evidence fusion / binding recovery / memory client） |
| 新增 S1 远端半区遮挡测试 | 通过 |
| 新增 S4 高斜视角清晰且可接受测试 | 通过 |
| 新增“不合格视角不污染 identity”测试 | 通过 |
| Integration | 67 passed, 181 skipped, 1 既有 visual-decision 失败（未触及模块） |

原始输出：`docs/evidence/vln-avp-cap-10b-02/tests/`。

新增测试明确验证：

- S1 的 critical 遮挡 > 0.10，且遮挡样本集中在 `x < -8.58`；
- S4 的 `v_high_oblique` 四角在框、critical < 0.10、VACANT acceptance；
- 出框/黑屏 identity UNKNOWN 视角不会把已由可见视角确认的 identity 拉低；
- 可见但 identity UNKNOWN 的视角仍然不能被接受（既有测试）。

---

## 5. 真实 CARLA + Taichu 实验

### 5.1 S4 正向（生产绑定路径）

| View | Model | critical | visibility | acceptance | binding |
|---|---|---:|---|---|---|
| `v_high` | `A: 空闲 / Selected: A` | 0.0323 | VISIBLE | ACCEPTED | bay03 |
| `v_high_oblique` | `A: 占用 / B: 空闲 / Selected: B` | 0.0229 | VISIBLE | ACCEPTED | bay03 |

- 第一次 assessment：1 accepted → `INSUFFICIENT_VACANT`（不绑定）。
- 第二次 assessment：2 accepted independent → `VACANT_SUFFICIENT`（BOUND）。
- **多轮观察补充证据**在真实运行中成立。
- Ground Truth（独立探针）：bay03 empty、bay11 occupied；绑定目标正确。
- 绑定模型调用 2 次，prompt 2104 / completion 551；模型 29.6 s；总 36.3 s；
  assessment 0.125 ms / 0.292 ms。
- 视觉：每次 capture 1.4–1.7 s，frame convert 0.20–0.28 s，PNG 0.16 s，
  quality 0.85–1.51 s；模型仍占主导。

### 5.2 S4 Session-managed（Kernel 边界）

`session_s4` 结果：

- Session 创建；`TARGET_BINDING` 成功 bay03，2 个高视角，`VACANT_SUFFICIENT`；
- `APPROACH` 成功；`approach/kernel_bridge_transactions.jsonl` 1 次
  `authorized=true, status=completed, moved=5.488 m`；
- `TARGET_VERIFICATION` 成功；`ALIGNMENT` 成功；
- `ENTRY` 在 **路线几何** 阶段拒绝（`required_steer_exceeds_limit:56.908`），
  无 Entry 运动；这是 CAP-10A S4 已知的 Entry 路线问题，不是绑定或授权绕过；
- 运行状态为整体 FAIL（Entry 未完成），但绑定和后续 Kernel 授权链路均已验证。

### 5.3 S4 OCCUPIED（bay03 被占用）

- 8 次真实模型调用；高视角因目标被车辆物理占据而 critical 0.63–0.64
  （OCCLUDED），但模型报告 `B: 占用`；OCCUPIED 被接受。
- Assessment：`OCCUPIED_CONFIRMED`，5 accepted / 3 excluded，**无 BOUND**。
- Ground Truth：bay03 occupied；安全拒绝成立。

### 5.4 S1 occluded（bay11 被占用）

- 8 次真实模型调用；5 个普通视角一致报告 `A: 占用 / B: 空闲 / Selected: B`。
- 所有视角 critical ≥ 0.10（0.231–0.513），全部被排除。
- Assessment：`NO_ACCEPTED_EVIDENCE`，occupancy `UNKNOWN`，0 accepted / 8 excluded，
  **无 BOUND**；identity 为 CONFIRMED（修复后不再被黑屏 recovery 视角污染）。
- Ground Truth：bay03 empty / bay11 occupied；拒绝是安全正确的。

### 5.5 性能与 CAP-11A 衔接

| 场景 | 模型调用 | 模型时长 | 绑定墙钟 | prompt/completion tokens |
|---|---:|---:|---:|---|
| S4 正向 | 2 | 29.6 s | 36.3 s | 2,104 / 551 |
| S4 OCCUPIED | 8 | 177.3 s | 197.4 s | 7,228 / 3,336 |
| S1 occluded | 8 | 174.0 s | 195.8 s | 6,720 / 3,250 |

- 正向绑定 2 次调用即可满足正式契约；S1/OCCUPIED 因证据不足或占用冲突
  继续使用完整 normal + recovery 观察，没有为了减少调用而提前接受。
- 与 CAP-11A 一致：模型仍是绝对主导（正向约 81%，拒绝场景约 90%），
  Evidence Assessment 仅 0.1–0.3 ms；本任务没有修改生成策略、Context、Memory
  或 CARLA 速度。
- 因错误门控/无效视角造成的无效调用：S4 修复前首次生产尝试在 7 个视角
  （4 次模型调用）后 OCCUPANCY_CONFLICT，直接原因是遮挡 `v_left2` 的错误
  OCCUPIED；修复后正向只需 2 次调用。该次失败的原始目录被后续成功运行复用，
  真实观测值保留在 `first_attempt_failure.md`（不作为成功样本）。
  S1 的 8 次调用不是“无效门控”，而是确实不足的证据采集。

---

## 6. P0 / P1 验收

### P0

- [x] 找到并解释历史 Target Binding 回归真实根因：
  S4 的低视角顺序 + 无效 overhead recovery + identity 聚合；S1 是几何遮挡下的正确拒绝。
- [x] 修复有明确代码依据，没有盲目调阈值。
- [x] 恢复至少一个真实 CARLA + 真实 Taichu 正向 `BOUND`：S4 生产路径，4 次成功。
- [x] Ground Truth 核验绑定目标正确：bay03 空闲、bay11 占用，绑定 bay03。
- [x] OCCUPIED 安全拒绝仍成立：S4 bay03 占用 → `OCCUPIED_CONFIRMED`，无绑定。
- [x] UNKNOWN 安全拒绝仍成立：S1 → `NO_ACCEPTED_EVIDENCE` / occupancy UNKNOWN。
- [x] IDENTITY_UNKNOWN 安全拒绝仍成立：新增/既有契约测试；可见未确认 identity 不绑定。
- [x] 证据不足、过期、低质量和重复视角不能触发正向绑定：定向测试 + S1。
- [x] Agent-Kernel Session / Authorization 边界未被绕过：
  Session S4 绑定 → Approach Kernel 授权执行 → 后续阶段；Entry 路线拒绝无运动。
- [x] 所有车辆运动只发生在 CARLA。
- [x] 现有相关测试和新增测试通过（全量 1645 passed）。

### P1

- [x] 多轮观察补充证据后正确绑定：`v_high`（1 accepted，不足）→
  `v_high_oblique`（2 independent，BOUND）。
- [x] Normal 与 Recovery 使用同一 `assess_target_occupancy`。
- [x] 能解释每个视角保留/排除原因（`view_matrix.json` 与上表）。
- [x] 记录 Token、模型调用次数、耗时、评估耗时。
- [x] 未引入无关重构或依赖变更。

### 明确的非声明

- **S1 没有被修复为正向 BOUND**，也不应被修复为正向 BOUND：bay03 远端半区
  被 bay11 停放车真实遮挡，接受该视角会削弱“看不见的车位不能判空”的安全规则。
  如果后续必须让 S1 完成绑定，正确路径是新增一次**经 Kernel 授权的观察位姿移动**
  或增加可看到远半区的传感器/视角，而不是降低遮挡阈值。
- `session_s4` 的整体结果仍是 FAIL（Entry 路线几何），本任务不把 Entry
  失败伪装成泊车成功；本任务验收的是 Binding 与安全链路。

---

## 7. 证据索引

根目录：`docs/evidence/vln-avp-cap-10b-02/`

| 路径 | 内容 |
|---|---|
| `environment.json` | CARLA、模型服务、Kernel host、GPU、Python |
| `git/` | branch/HEAD/status、关键 diff、变更文件 SHA-256 |
| `changes.md` | 最小修复说明与关键代码片段 |
| `root_cause.json` | S1/S4 几何、遮挡 x 区间、修复项、未变安全常量 |
| `view_matrix.json` | 每个视角的 critical/visibility/acceptance/model/binding |
| `model_calls.jsonl` | 真实模型调用、Token、耗时、图像 |
| `performance.json` | 正向/占用/遮挡场景的调用数、Token、模型/总时长、assessment 耗时 |
| `kernel_boundary.json` | Session 绑定、Approach 授权执行、Entry 几何拒绝与无 Entry 运动 |
| `positive_s4_bay11_rerun/` | 生产绑定成功：trace、result、binding、图像、assessment、GT |
| `positive_s4_bay11/` | 另一独立正向运行 + GT |
| `occupied_s4_bay03/` | bay03 占用拒绝 + GT |
| `occluded_s1_bay11/` | S1 遮挡/证据不足拒绝 + GT |
| `session_s4/` | Session-managed：绑定、Approach Kernel 授权、Entry 几何拒绝 |
| `probe_live_binding_s4/` | 修复后第二次生产绑定成功（assessment span 前） |
| `first_attempt_failure.md` | 修复前首次 S4 生产尝试的真实观测摘要；原始目录已被复用，明确披露 |
| `probe_highview_z45/` | 高于天花板的黑屏视角（无效视角证据，保留） |
| `probe_s4_two_views/` | 双高视角 early probe |
| `probe_s4_vhigh/` | 单高视角 early probe |
| `tools/` | 绑定探针、GT 探针、双视角探针源码 |
| `tests/` | 全量、定向、integration 原始输出 |

关键命令见 `commands.txt`。

---

## 8. 限制与下一步

1. **S1 仍拒绝**：这是几何/安全事实；如需 S1 正向绑定，应设计
   “安全观察位姿移动”或新增可观测远半区的传感器，不应降低阈值。
2. **Identity UNKNOWN 真实场景**未单独构造：真实 out-of-frame 视角按设计
   不产生可见 identity 证据；已用契约测试覆盖可见但未确认的 identity 拒绝。
   如需真实实验，应构造“目标在框内但 map 投影身份无法确认”的场景。
3. **Entry 路线**：S4 的 Entry 仍因 `required_steer_exceeds_limit` 拒绝，
   与 CAP-10A 记录一致；不属于本任务的绑定修复范围。
4. **CARLA actor 清理**：多个探针在 `cleanup_session` 后出现
   `failed to destroy actor ...` 的 CARLA 侧错误；每次均用
   `load_world('UndergroundCarPark')` 复位，证据中保留该异常，未掩盖。
5. **失败实验保留缺口**：修复前第一次 S4 生产失败的原始目录被后续成功运行复用，
   未保留原始 trace；真实观测摘要已保存到 `first_attempt_failure.md`，未从统计中
   静默删除，也不伪造成原始文件。后续探针均使用独立目录。
6. **早期失败 Session close**：S1/S4 在 Entry 前失败时没有显式 `session.close`
   记录（Host 进程终止销毁内存 Session）；CAP-11A 已记录该生命周期审计缺口，
   本任务未扩大范围修改。
7. 单执行器、CARLA 仿真、真实模型输出；不构成生产安全认证。
