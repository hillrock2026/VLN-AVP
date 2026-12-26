# M1-VLN-CARLA-01C-EXEC 结果报告：真实视觉观察与 Taichu 导航决策

- 日期：2026-10-24
- 结论：**真实 CARLA 相机帧 → 真实 ZDTaichu5.0-9B 请求 → 既有严格解析/验证 → 合法 AgentIntent v1** 已打通。
- 本轮模型输出为 `Next direction: RIGHT`，意图验证器接受；**未执行该意图**，车辆没有因模型输出产生任何油门、制动或转向。
- 第一次真实运行因服务端未分离思考段而被既有解析器正确拒绝；该失败证据保留。第二次使用服务端支持的思考分离配置后得到合法结论块。

## 1. 结论摘要

| 检查 | 实际结果 |
|---|---|
| CARLA 真实相机帧 | `frame_id=83`，`sim_frame=85`，1280×720，`z=5.790`，速度 0 |
| 帧来源 | `carla.sensor.camera.rgb`，本轮新生成的自车相机 |
| 图像进入真实请求 | POST body 2,064,664 字节；请求内 image 的 SHA-256 与帧文件一致 |
| 模型服务 | `127.0.0.1:8100`，`ZDTaichu5.0-9B`，cuda:0，bfloat16，HTTP 200 |
| 模型响应 | `chatcmpl-7f3525f67a554008a96f833c`，`finish_reason=stop`，381 completion tokens |
| 原始输出 | 六字段结论块，`Target/Identified as=B1`、`Visible=是`、`Position=RIGHT`、`Direction=RIGHT` |
| 严格解析 | `parse_visual_decision` 通过 |
| 意图验证 | `verify_visual_decision` 通过（身份 B1 匹配，位置/方向一致） |
| AgentIntent v1 | `parking.move`，目标为真实车辆位姿，heading 左转/右转约定见下文 |
| 车辆执行 | **未执行**；无 `VehicleControl`，无 Host/Kernel 请求 |
| Actor 清理 | 遗留 `vln_*` Actor = 0 |
| World Settings | `before == after` |
| CARLA 服务端 | 由 launcher 启动并在结束后关闭，2000 端口已关闭 |

原始输出中的目标身份是 `B1`，见 §4。

## 2. 新增/修改文件

新增：

| 文件 | 作用 |
|---|---|
| `src/vln/carla/__init__.py` | CARLA 适配层公开接口 |
| `src/vln/carla/observation.py` | BGRA→RGB、PNG 写出、`CameraFrame`、`CarlaVisualObservation`、真实模型调用 + 既有 NAV-09 决策链 |
| `src/vln/carla/session.py` | World Settings 快照恢复、Actor 清理、`vln_*` 残留检查 |
| `scripts/carla_vln_observe.py` | 真实运行入口：CARLA 相机采集、真实模型请求、解析/验证/意图映射、证据写入、清理 |
| `scripts/run_carla_vln_observe.sh` | 按需启动/关闭 CARLA；Taichu 服务只使用，不管理 |
| `tests/vln/test_carla_observation.py` | 28 个纯 Python 测试 |
| `docs/evidence/carla-01c/` | 真实帧、两次运行结果 |

修改：

| 文件 | 改动 |
|---|---|
| `pyproject.toml` | 包列表加入 `vln.carla` |

未修改：

- `src/vln/observation.py`、`src/vln/nav/`、`src/vln/vlm/`、`src/vln/intent/`、NAV-12A/B/C 安全语义。
- `Agent-Kernel/`、独立上游仓库、CARLA 地图资产、Taichu 服务端配置。

## 3. 复用关系

本任务没有新造模型客户端、观察契约或第二套意图契约：

```
CARLA sensor.camera.rgb
  -> vln.carla.CameraFrame (BGRA->RGB, frame metadata)
  -> vln.carla.CarlaVisualObservation (image path + real pose + instruction/prompt)
  -> vln.vlm.image_path_client.ServerImageModelClient
       -> vln.vlm.server_client.ZDTaichuServerBackend.generate_image
            -> real POST /v1/chat/completions (data: URI image)
  -> vln.nav.parse_visual_decision
  -> vln.nav.verify_visual_decision
  -> vln.nav.to_agent_intent
```

`AgentIntent` 只作为值返回，不构造 IPC Request，不调用 `HostClient`，不进入 Agent-Kernel。
意图的 `target.x/target.y` 是真实车辆位姿；`target.heading` 采用既有
`to_agent_intent` 的方向→航向约定（RIGHT = `-π/2`，LEFT = `+π/2`，STRAIGHT = 0）。
这是既有仿真约定，不是车辆运动学，也不是驾驶指令。

## 4. 真实运行证据

### 4.1 第二次运行（成功）

命令：

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
CARLA_QUALITY=Epic OUT_DIR="$PWD/docs/evidence/carla-01c" \
  ./scripts/run_carla_vln_observe.sh
```

采集：

| 字段 | 值 |
|---|---|
| CARLA | 0.10.0，`Carla/Maps/UndergroundCarPark` |
| frame_id | 83 |
| sim_frame | 85（图像比世界快照晚 2 帧） |
| timestamp | 3.978906711025047 s |
| 尺寸 | 1280×720 |
| 图像文件 | `docs/evidence/carla-01c/frame_000083.png` |
| 图像 SHA-256 | `6d6bf967523b7f78ccea1285b770fa1314d16bcbed12a86a71060f60088150f2` |
| 车辆位姿 | `x=-19.999, y=-7.001, z=5.790, yaw=0.006°, speed=0` |

请求：

| 字段 | 值 |
|---|---|
| 端点 | `http://127.0.0.1:8100/v1/chat/completions` |
| content parts | `["image_url", "text"]` |
| HTTP 状态 | 200 |
| body 大小 / SHA-256 | 2,064,664 字节 / `a1f9f0a7...eecc0` |
| 请求内 image SHA-256 | `6d6bf967...50f2` |
| 与帧文件 SHA 一致 | **是** |
| 服务端响应 ID | `chatcmpl-7f3525f67a554008a96f833c` |
| 模型 | ZDTaichu5.0-9B |
| usage | prompt 1473 / completion 381 / total 1854 |
| generation_time | 19.27 s |
| finish_reason | stop |
| prompt SHA 一致 | 请求内 text part 的 SHA-256 == Observation prompt 的 SHA-256（已比对） |

模型 `content`（即进入解析器的原始文本）：

```text
Target: B1
Identified as: B1
Visible: 是
Relative position: RIGHT
Next direction: RIGHT
Evidence: The "B1" sign is clearly visible on the right wall.
```

服务端同时返回了 `reasoning_content`（完整的思考过程，包含对 B1 的观察和第二步核对）。
`result.json` 的 `request.reasoning_content` 保存了该字段；解析器只消费 `content`，没有把
reasoning 当作答案。

解析/验证/意图：

| 阶段 | 结果 |
|---|---|
| `parse_visual_decision` | 通过；六字段齐全且各出现一次 |
| `verify_visual_decision` | 通过；`Visible=是`、身份 `B1` 匹配、`RIGHT` 与 `RIGHT` 一致、Evidence 非“无法确定” |
| `to_agent_intent` | 通过；`parking.move` |
| intent payload | `{"contract_version":"1","intent_id":"carla-01c-intent-83","action":"parking.move","target":{"x":-19.999,"y":-7.001,"heading":-1.5707003267948965}}` |

清理与恢复：

- `cleanup.leftover_vln_actors = 0`，`destroy_errors = []`。
- `settings.before == settings.after`：`synchronous_mode=False`、`fixed_delta_seconds=None`，
  以及 `no_rendering_mode/substepping/max_substeps/max_substep_delta_time` 均原样恢复。
- launcher 在结束后关闭了自己启动的 CARLA 服务端，2000 端口已关闭。

### 4.2 第一次运行（真实失败路径，保留）

同一 CARLA 相机、同一提示词目标 B1、同一解析器，第一次请求返回 HTTP 200，但
`ZDTaichuServerBackend(enable_thinking=False)` 时服务端把**整段生成内容**（包含思考段、
`</think>`、以及思考段内和最终答案中各一份结论块）作为 `content` 返回。既有
`parse_visual_decision` 按“字段重复即歧义”正确拒绝：

```text
VisualDecisionParseError:
duplicate field 'Target': the answer block appears 2 times, so the decision is ambiguous
```

该次运行状态为 `model_output_invalid`，没有产生 AgentIntent，没有被包装成成功。
失败路径同样执行了清理：`cleanup.leftover_vln_actors = 0`，
`settings.before == settings.after`，`destroy_errors = []`。证据保留在：

- `docs/evidence/carla-01c/attempt1_unseparated_thinking/result.json`
- `docs/evidence/carla-01c/attempt1_unseparated_thinking/frame_000083.png`

**为什么第二次改为 `enable_thinking=True`：** 查看了正在运行的 Taichu 服务端源码
(`server.py` 的 `split_thinking`)：`enable_thinking=False` 时服务端不分离思考段，直接返回
整段文本；`enable_thinking=True` 时按 `</think>` 分离，`content` 只含最终答案，
`reasoning_content` 单独返回。第二次没有修改解析器、没有删字段、没有改提示词去迎合答案，
只是使用了服务端已有的思考分离能力；第一次失败仍作为证据保留。

## 5. 测试

### 5.1 新增测试

`tests/vln/test_carla_observation.py`：**28 passed**。覆盖：

- BGRA→RGB 的通道顺序、alpha 丢弃、尺寸/通道正确性；
- 空 buffer、错误长度、零/负/非整数尺寸被拒绝；
- 帧 ID、sim_frame、帧差、RGB SHA-256 元数据；
- PNG 写出的像素级回读；
- `CarlaVisualObservation` 的图像路径/指令/位姿/提示词映射；
- 合法结论块 → 合法 intent；
- 身份不匹配、目标不可见、证据不足、词表外方向 → 拒绝且无 intent；
- 缺字段、JSON 代替结论块、重复结论块（第一次真实失败形态）→ `model_output_invalid`；
- 模型异常/非字符串输出 → `model_request_failed`，无 intent；
- World Settings 快照恢复、Actor 清理、`vln_*` 残留过滤。

### 5.2 既有回归

NAV-12A/B/C 及直接相关测试：

```text
tests/vln/test_visual_decision.py
tests/vln/test_nav_prompt.py
tests/vln/test_nav_adapter.py
tests/vln/test_observation.py
tests/vln/test_visual_loop_inputs.py
tests/vln/test_pipeline.py
-> 340 passed
```

完整测试套件：

```text
904 passed, 128 skipped, 2 failed
```

两个失败均为**与 01C 无关的既有数据漂移**：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

它们断言 `images/` 中恰好有 4 个 PNG；当前 `images/` 有 12 个 PNG（整个 `images/`
目录为未跟踪文件，包含用户新增图片）。01C 未修改 `images/`、未修改这两个测试，也没有
删除用户图片。NAV-12A/B/C 相关测试全部通过。

## 6. 验收对照

| 验收项 | 状态 | 证据 |
|---|---|---|
| 真实 CARLA 相机帧，可追溯 frame ID | PASS | frame 83 / sim_frame 85 / PNG |
| 证明图像内容进入模型请求 | PASS | 请求内 image SHA-256 == 帧文件 SHA-256 |
| 收到真实模型响应并保存原始输出 | PASS | HTTP 200、`chatcmpl-...`、`content`/`reasoning_content` |
| 输出经过既有解析器与验证器 | PASS | `parse_visual_decision` + `verify_visual_decision` → AgentIntent |
| 能区分采集/请求/输出/验证失败 | PASS | 状态常量 + 第一次真实失败证据 |
| Actor 清理与 World Settings 恢复 | PASS | 0 遗留；before == after |
| NAV-12A/B/C 及相关回归 | PASS | 340 passed；完整套件 904 passed，2 个既有图片数量断言失败 |
| 不执行模型意图 | PASS | 无 `VehicleControl`、无 Host/Kernel 请求 |

## 7. 未解决问题与风险

1. **模型服务模型目录缺失**：`/health` 报告 `model_path=/home/gaosong/models/ZDTaichu5.0-9B`，
   但该目录当前不存在；服务端进程（PID 5699）已加载权重并在运行，cwd 指向已删除的
   `/home/gaosong/taichu_server`。本轮真实请求成功，但**服务重启可能无法加载模型**。
   进入 01D 前应确认模型目录与服务启动方式。
2. **单帧、单次决策**：本轮只验证一帧图像和一次真实推理；没有多帧闭环、历史反馈或
   连续重规划。
3. **意图未执行**：B1 是画面右侧的区域标识；模型输出的 RIGHT 是相对视觉判断，不是
   经 01B 路点图/安全层验证的可行驶方向。车辆没有因该意图移动。
4. **服务端 thinking 语义依赖**：当前服务端在 `enable_thinking=False` 时不分离思考段；
   01C 脚本显式使用 `enable_thinking=True`。该行为属于服务端实现，重启或升级后需复核。
5. **完整套件 2 个既有失败**：`images/` 数量为 12 而测试硬编码 4；不是 01C 引入，但
   会干扰“全绿”判断，建议由用户决定是否更新测试或整理图片目录。
6. **模型身份检查只覆盖 ASCII 目标**：目标 B1 匹配成功；若改用“出口”等中文目标，
   需要按既有 `identity_matches` 的整词规则验证表述（EXIT/出口 不等价）。

## 8. 是否可以进入 01D

**建议：可以进入 01D 的准备阶段，但不应直接把模型方向当作驾驶命令。** 本轮已经证明：

- 真实 CARLA 帧确实进入了真实模型请求（请求内图像 SHA 匹配帧文件）；
- 模型确实返回了可解析的结论块；
- 既有严格解析器/验证器确实接受或拒绝，并产生合法 AgentIntent；
- 失败路径（思考段重复字段）被正确拒绝，没有被包装成成功。

01D 应把已验证的 `AgentIntent` 接到 01B 的路点图/安全层，并至少处理：

1. 模型方向约束与 01B 可行驶路点图的冲突（不是所有视觉方向都可行驶）；
2. 单帧决策的时序、重试/不确定性和安全停车；
3. 模型服务重启与模型目录缺失风险；
4. 继续保持解析器/验证器不绕过、不降低 NAV-12A/B/C 断言。

本任务到此暂停，未实现车辆执行闭环，未自动开始 01D。
