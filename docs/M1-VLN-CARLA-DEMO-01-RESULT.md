# M1-VLN-CARLA-DEMO-01-RESULT — B1 自主泊车演示

- 执行日期：2026-10-26
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`
- **最终裁决：PARTIAL_DEMO（非 FULL_DEMO_PASS）**
- 视频：`docs/evidence/carla-demo-01/vln_avp_parking_demo.mp4`
  - 144.56 s，1920×720，MPEG-4 MP4，1.3 MB
  - 由 8 张真实静帧 + 真实推理时长组成：标题、3 个 Taichu 观察帧、3 个验证决策帧、最终静态停车照片
  - **静态决策回放，不是连续行驶视频**
- 未 commit / push；Agent-Kernel 上游仓库与 Kernel Host 未修改。

---

## 1. 实际完成了什么

- 地图：`Carla/Maps/UndergroundCarPark`（真实 B1 地下停车场，Epic 观察帧/Medium 最终运行）。
- 场景：沿用 01E 已验证车廊 `w4→w5→w6→w7→w8→w9→goal`，新增一条真实短边
  `goal→park_slot` 进入西侧空车位 **03**（`park_slot=(-9.5,-21.1)`，朝西）。
- 真实最终运行：`carla-demo-01-carpark_parking-20261026T144808Z`
  （`task=M1-VLN-CARLA-DEMO-01`，`start=w4`，`goal=park_slot`）。
- **真实 Taichu 多轮决策**：3 轮，全部 HTTP 200、`server_response_id` 唯一、每轮新帧；
  模型均识别 `B1 / 是 / RIGHT / RIGHT`。
- **Agent-Kernel 执行**：
  - 第 1 段 `w4→w5`：Kernel completed，实际移动 2.858 m；
  - 第 2 段 `w6→w7`：Kernel completed，实际移动 4.119 m；
  - 第 3 段 `w8→w9`：Kernel **failed**（`capability-invocation-failed`），
    实际移动 5.248 m 后停在 `(-4.337,-18.746)`，距 `park_slot` **5.674 m**。
- **最终没有停入车位**：静态最终照片显示车辆仍在车道内，**bay 03 为空**。
- 01E 的既有真实运行仍可作为 B1 内导航证据：3 轮真实模型/Kernel，到达 `goal`
  0.556 m；但它只到车道目标区域，不包含停车动作。

---

## 2. 真实运行证据

| 轮 | 目标 | 观察帧 | server response id | 模型 | 选定边 | Kernel | 移动 | 结果 |
|---|---|---|---|---|---|---|---|---:|---|
| 1 | B1 | 23296 | `chatcmpl-0f70338d57fb46c8a9ab3e49` | B1 / RIGHT / RIGHT | `w4→w5` | completed | 2.858 m | 到 w6 |
| 2 | B1 | 23389 | `chatcmpl-e133be66a40a40259ad25e57` | B1 / RIGHT / RIGHT | `w6→w7` | completed | 4.119 m | 到 w8 |
| 3 | B1 | 23497 | `chatcmpl-59dc211be67f48b7aa74d382` | B1 / RIGHT / RIGHT | `w8→w9` | **failed** | 5.248 m | 停在 bay 03 前 |

第 3 轮细节：

```text
route: w8 -> w9 -> goal -> park_slot
initial_safety: blocked=False, min_hit=None, ground=[5.801,5.801,5.801]
Kernel: capability-invocation-failed:parking.move
final pose: (-4.337, -18.746, z=5.788), yaw=-100.752°, speed=0
goal park_slot: not_reached, distance=5.674 m, heading_error=79.248°
task_status=execution_error
```

最终静态照片：`docs/evidence/carla-demo-01/final_photo/final_parking_23612.png`
（真实 CARLA 相机；车辆在画面左下，**03 号车位为空**）。

运行结果：`docs/evidence/carla-demo-01/run5/result.json`
（含每轮 prompt、图像 SHA、模型输出/推理、仲裁候选、预检、Kernel 事务、CARLA 遥测、STM）。

---

## 3. 视频内容与真实性边界

视频包含：

1. 标题卡：明确写出 `PARTIAL_DEMO`、无入口/坡道、连续运动视频不可用、停车未完成。
2. 3 个 Taichu 观察帧：**右侧就是实际送入 ZDTaichu5.0-9B 的 1280×720 图像**。
3. 每轮真实的 server generation time 作为推理等待；等待期间画面明确标为
   “Taichu inference”，不是运动帧。
4. 每轮验证后的决策、路线、预检、Kernel 状态、实际移动、目标距离。
5. 最终静态停车照片与 `FINAL STOP / goal_reached=False / distance=5.674 m`。

视频元数据：`docs/evidence/carla-demo-01/vln_avp_parking_demo.json`；
静帧：`docs/evidence/carla-demo-01/video_stills/`。

**没有伪造**：

- 没有用普通城市道路冒充地下停车场；
- 没有用模拟模型响应替代 Taichu；
- 没有硬编码方向；
- 没有把 `Kernel completed` 当作到达；
- 没有把静态回放说成连续行驶；
- 没有宣称停入车位。

---

## 4. 失败与限制

### 4.1 连续运动相机不可用（环境）

在 B1 停车场中，任何“车辆运动期间活动的 CARLA RGB 相机”都会触发 RenderThread 崩溃：

```text
GameThread timed out waiting for RenderThread after 60.00 secs
Signal 11 caught. Segmentation fault (core dumped)
```

已尝试（全部真实、全部保留证据）：

| 尝试 | 画质 | 相机 | 结果 |
|---|---|---|---|
| 双相机 | Epic | 1280×720 ×2 @20 Hz | RenderThread 崩溃 |
| 单跟随 | Epic | 960×540 @20 Hz | RenderThread 崩溃 |
| 每轮执行相机 | Epic | 1280×720 @20 Hz | RenderThread 崩溃 |
| 每轮执行相机 | Epic | 640×360 @10 Hz | RenderThread 崩溃 |
| 短程运动预检 | Medium | 640×360 @10 Hz | 第 9 帧后 RenderThread 崩溃 |

静态相机（每轮观察、最终照片）稳定；01E 的静止观察相机也稳定。
证据目录：`docs/evidence/carla-demo-01/run*`、`video_frames*`、
`docs/evidence/carla-demo-01-medium-preflight/`。

### 4.2 停车未完成（功能）

- Bay 02 的前进入位路径被立柱/挡板地面探针拒绝（`ground_z=6.801`）；
- Bay 03 的前进入位预检 clear（`probe_demo_parking.json`），但实际第 3 段
  在到达 `goal`/停车边缘前被安全/控制器停止，Kernel 返回失败；车辆距车位
  5.674 m，车位为空。
- 当前系统没有专用泊车控制器、倒车入库或车位精确对齐；本轮只尝试了
  现有 Pure Pursuit 的前进入位。
- 最小修复建议：把停车边与立柱/车位边界留出明确几何余量；为最后
  5–6 m 增加低速泊车段或专用泊车控制；将 `goal` 与 `park_slot` 分成
  两个可验证的执行段。未在本次任务中实施，避免扩大范围。

### 4.3 入口/坡道

- 当前停车场图从 B1 层 `w4` 开始，**没有已验证的入口/坡道路线**；
- 视频明确标注这一点，起点为 B1 车位层，不是“驶入停车场”。

### 4.4 倒车

- 未实现倒车入库；仅有前进入位尝试，且未完成。

---

## 5. 代码与测试

| 文件 | 变更 |
|---|---|
| `src/vln/carla/underground_carpark_parking.py`（新增） | 01E 车廊 + 真实 bay 03 `goal→park_slot` 边 |
| `tests/vln/test_carla_carpark_parking_scene.py`（新增） | 3 个离线测试：路线、B1 RIGHT 选择、真实短边 |
| `scripts/carla_vln_navigate.py` | `carpark_parking` 场景、`--final-photo-dir`、`--task-label`/`--run-prefix`、执行期可选录像、静态最终照片 |
| `scripts/carla_video_recorder.py`（新增） | 执行期真实车载相机（用于失败的运动录像尝试） |
| `scripts/make_demo_video.py` / `make_demo_replay.py` / `make_demo_replay_stills.py` | 真实帧视频合成；最终采用 still-concat 静态决策回放 |
| `docs/M1-VLN-CARLA-DEMO-01-RESULT.md` | 本报告 |

测试：

```text
相关离线测试：58 passed（含 3 个新增停车场景测试）
完整 tests/vln：996 passed, 2 failed, 3 skipped
```

2 个失败为仓库既有图片数量断言（`images/` 12 vs 4），未扩展清理。

---

## 6. 环境

| 项目 | 状态 |
|---|---|
| CARLA | 0.10.0，Medium，2000 端口，`UndergroundCarPark`；服务于最终静态运行后仍在运行 |
| Taichu | `http://127.0.0.1:8100/v1/chat/completions`，`ZDTaichu5.0-9B`；未启动/停止/重配 |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`；未替换 |
| ollama | inactive（沿用批准状态） |
| 证据 | 失败尝试与最终静态运行均保留；最终场景无 `vln_` 遗留 actor，设置恢复 |

---

## 7. 验收回答

| 问题 | 回答 |
|---|---|
| 视频保存路径 | `docs/evidence/carla-demo-01/vln_avp_parking_demo.mp4` |
| 是否真实驶入地下停车场 | **否**：路线从 B1 层 w4 开始；无已验证入口/坡道 |
| 是否使用真实 Taichu 多轮决策 | **是**：最终 run5 3 轮，每轮新帧、HTTP 200、唯一 response id、模型 B1/RIGHT；01E 另有 3 轮 |
| 是否经过 Agent-Kernel 执行链 | **是**：第 1/2 段 completed；第 3 段 failed；事务与遥测保留 |
| 是否真正停入目标车位 | **否**：停在车道上，距 bay 03 5.674 m；bay 03 最终为空 |
| 哪些镜头是实际运行画面 | 3 个 Taichu 观察静帧、3 个决策状态、最终静态停车照片均为 run5 真实 CARLA 帧；标题/状态为基于真实记录的叠加 |
| 尚未实现的能力 | 连续运动相机视频（CARLA RenderThread 崩溃）、入口/坡道、完成的泊车/车位对齐、倒车入库 |

**裁决：PARTIAL_DEMO。** 真实模型/Kernel/车场导航与静态证据成立；连续视频、
入口/坡道和最终泊车未完成，不能标记 `FULL_DEMO_PASS`。

**下一步最小建议**：先解决 B1 停车场连续相机渲染（换稳定渲染后端/地图或
外部录屏）；再为最后 5–6 m 增加独立低速泊车段与几何余量；最后补入口/坡道
路线和倒车能力。未在本次任务中继续扩大实现。
