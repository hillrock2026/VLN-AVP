# M1-VLN-NAV-15-RESULT — 真实模型多轮视觉导航验证

## 1. 实际修改文件及原因

- 新增 `tests/integration/test_vln_nav_15.py`
  - 可重复的真实两轮实验 runner。
  - 默认跳过；仅当 `VLN_NAV15_REAL=1` 且 `VLN_KERNEL_HOST_EXE` 指向现有 Host 时执行。
  - 使用现有 `run_visual_parking_loop`、`VisualLoopModelClient`、`NavigationTaskMemory`、`ServerImageModelClient`、`ZDTaichuServerBackend` 和 `HostClient`。
  - 在断言前写出 RAW JSONL；失败时仍保留证据。
- 新增 `docs/M1-VLN-NAV-15-RAW.jsonl`：真实两轮推理与执行记录。
- 新增本报告。

未修改生产代码、Agent-Kernel、Runtime Host、IPC 协议、能力注册或授权逻辑。未启动/停止模型服务，未下载模型、未安装依赖、未重建 Host。

## 2. 真实模型环境与身份

运行前只读检查：

- `GET http://127.0.0.1:8100/health` → `status=ok`
- `model=ZDTaichu5.0-9B`
- `model_path=/home/gaosong/models/ZDTaichu5.0-9B`
- `device=cuda:0`, `dtype=torch.bfloat16`
- `GET /v1/models` → `id=ZDTaichu5.0-9B`, `owned_by=gaosong`
- 服务进程 PID `324275`，运行中；本任务未启动、停止或重配服务
- `VLN_ZDTAICHU_API_KEY` 未设置；客户端不发送 `Authorization` 头
- 模型 revision：服务未暴露 revision；RAW 中记为 `null`，并标注来源为 `/health` / `/v1/models` 未提供

实际调用：

- Endpoint: `http://127.0.0.1:8100/v1/chat/completions`
- Client: `ZDTaichuServerBackend.generate_image`，图像以 `data:` URI 发送
- `temperature=0.0`, `enable_thinking=False`, `max_new_tokens=400`, `timeout=180.0`
- 服务日志中的 `POST /v1/chat/completions` 计数：**203 → 205**，正好新增 2 次真实推理请求

Host：

- `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`
- 367160 bytes, SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`
- 未重建；执行仍为 `parking.move` simulation stub

## 3. 实验图像及选择依据

| 轮次 | 图像 | 尺寸 | SHA-256（文件） | 选择依据 |
|---|---|---|---|---|
| 0 | `images/17931c01d3fda4038c76944a334b3aef.png` (IMG-01) | 2151x1242 | `da9f92932ae401ae16dda1e262379cf34bc324cf13da5e5d15aac5f123420eba` | 左侧上方有清晰的蓝色 `出口 EXIT` 标识；前序 08A 已人工核验，方向为 LEFT |
| 1 | `images/9a6908511ef1211af2ae8483c103bb63.png` (IMG-04) | 2098x1183 | `07e1c631aa9a6a5f2c070b32fc096a2023b0b5034fd64dd167414b6ebed14505` | 正前方远处有 `出口` 指示牌；前序 08A 已人工核验，方向为 AHEAD |

两图均有可人工确认的出口标识，但位置不同，适合检验模型是否依据新图像重新判断，而不是机械重复上一轮结论。

指令使用 08A 已核验的 `Variant.TARGET_DIRECTION` 六字段提示（`target=出口`, `target_kind=目标标识`, `require_identity=True`, `require_evidence=False`），长度 934 字符，SHA-256 `3f2746e607cd9595ed95fc77f2b30a45b5dea20a9c85bf5591c8709e503949cd`。两轮使用完全相同的指令。

## 4. 每轮实际输入与模型输出

### Round 0 — 图像 A

- 实际图像：`17931c...png`（IMG-01），尺寸 2151x1242
- 模型输入：仅当前指令 + 图像 A；`input_has_feedback=False`, `input_has_stm=False`
- 模型原始输出（结论块摘要）：

```text
Target: 出口
Identified as: 出口 EXIT
Visible: 是
Relative position: LEFT
Next direction: LEFT
Evidence: 左侧上方蓝色指示牌上清晰显示“出口 EXIT”字样。
```

- 严格解析/验证：成功
- `NavigationDirective`: direction `LEFT`, position `LEFT`
- `intent_id`: `nav15-real-intent-0`
- `request_id`: `nav15-real-req-0`
- Host/Kernel Response: `host_kind=kernel`, `accepted=true`, `submission_status=completed`, `observation_status=success`, `execution_status=completed`
- Stub output: `status=stub_completed`, `execution_mode=simulation`；heading `1.8207963267948966`
- 实际耗时：10.899 s

### Round 1 — 图像 B

- 实际图像：`9a690851...png`（IMG-04），尺寸 2098x1183
- 模型输入长度：3140 字符
- `input_has_feedback=True`, `input_has_stm=True`
  - 反馈段包含 Round 0 的真实 Response：`request_id=nav15-real-req-0`, `host_kind=kernel`, `ok=true`, `output.status=stub_completed`
  - STM 段由同一个 `NavigationTaskMemory`（`task_id=nav15-real-two-round-20261017`）生成，长度 1684 字符
- 模型原始输出（结论块原文）：

```text
Target: 出口
Identified as: 出口
Visible: 是
Relative position: AHEAD
Next direction: STRAIGHT
Evidence: 画面正前方远处悬挂的蓝色指示牌上清晰显示“出口”字样
```

- 严格解析/验证：成功
- `NavigationDirective`: direction `STRAIGHT`, position `AHEAD`
- `intent_id`: `nav15-real-intent-1`
- `request_id`: `nav15-real-req-1`
- Host/Kernel Response: `host_kind=kernel`, `accepted=true`, `submission_status=completed`, `observation_status=success`, `execution_status=completed`
- Stub output: `status=stub_completed`, `execution_mode=simulation`；heading `0.25`
- 实际耗时：3.585 s

## 5. 多轮输入与记忆一致性

- 两轮 `task_id` 均为 `nav15-real-two-round-20261017`。
- `round_index` 为 `0, 1`，同一任务连续。
- 第 2 轮实际发送给模型的内容同时包含：
  - 图像 B（`9a690851...png`）；
  - Round 0 的真实 `Response` 反馈（含 `nav15-real-req-0` 和 `stub_completed`）；
  - STM 导航记忆上下文（`STM_SECTION_HEADER` 之后）。
- STM 在新图像后更新了事实：Round 0 的 `target_identity=出口 EXIT`、`navigation_direction=LEFT`、`subgoal=LEFT toward 出口 EXIT` 被标记为 `stale`；Round 1 的 `target_identity=出口`、`navigation_direction=STRAIGHT`、`subgoal=STRAIGHT toward 出口` 成为新事实。这符合“新观测优先、旧信息保留为过期”的语义。
- `physical_arrival` 固定为 `"unknown"`；没有生成 `arrived` / `parked` 事实。
- 两轮均通过既有 `parse_visual_decision`、`verify_visual_decision`、`to_agent_intent` 和 `HostClient` → `kernel_host` 路径；模型没有直接控制执行器。

## 6. 测试命令与结果

### 真实实验

```bash
VLN_NAV15_REAL=1 \
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
PYTHONPATH=src /home/gaosong/anaconda3/bin/python \
  -m pytest tests/integration/test_vln_nav_15.py -q -s
```

结果：`1 passed in 14.63s`，退出码 `0`。
RAW：`docs/M1-VLN-NAV-15-RAW.jsonl`。

### 默认跳过行为

```bash
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m pytest tests/integration/test_vln_nav_15.py -q
```

结果：`1 skipped`，退出码 `0`（未设置 `VLN_NAV15_REAL=1`）。

### 必需离线回归

```bash
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m pytest \
  tests/vln/test_visual_loop_inputs.py tests/vln/test_stm.py -q
```

结果：`49 passed`，退出码 `0`。

### 全量离线单测

```bash
PYTHONPATH=src /home/gaosong/anaconda3/bin/python -m pytest tests/vln -q
```

结果：`749 passed, 2 failed`，退出码 `1`。两个失败仍是既有的图片数量断言：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

原因：当前 `images/` 有 12 张 PNG，而测试期望 4 张。未修改图片或无关断言。

## 7. 已知限制与未验证内容

- 模型 revision 未由服务暴露，RAW 中为 `null`；模型身份由 `/health`、`/v1/models`、`model_path` 和实际输出确认。
- `parking.move` 仍是 simulation stub；`stub_completed` 只代表仿真执行完成，不代表真实车辆移动、到达或泊车成功。
- 本实验使用两轮和两张图像；没有验证更多轮次、更多场景或闭环物理到达。
- 未验证真实车辆、CARLA 实时控制或真实物理执行器。
- 全量离线测试中的 2 个失败与本任务无关，未修复以避免修改用户图片/测试。
- 真实模型输出具有随机性以外的服务/硬件依赖；本次为 temperature 0、单次两轮运行，未做重复采样统计。

## 8. 最终状态

`ACCEPTED`

依据：已实际执行真实 `ZDTaichu5.0-9B` 两轮推理（服务请求计数 203→205），第 1 轮使用图像 A，第 2 轮使用图像 B；第 2 轮实际模型输入同时包含 Round 0 的真实 `Response` 反馈与同一任务级 STM 上下文；两轮模型输出均通过严格解析、意图校验，并通过既有 Host/Kernel 授权路径返回真实 `Response`。`stub_completed` 未被解释为真实到达或泊车成功。
