# M1-VLN-NAV-14-RESULT — 逐轮视觉观测输入与离线调用链验证

## 1. 实际修改文件及目的

- `src/vln/visual_loop.py`
  - 新增 `MissingRoundObservationError`。
  - `VisualLoopModelClient` 新增可选 `image_paths`、`reset_observations()`、`_round_image()`。
  - `run_visual_parking_loop` 新增可选 `image_paths`；`image_path` 改为可选。
  - 每轮模型调用按顺序消费一个图像路径；缺失时抛出明确异常，不复用上一张图。
- `tests/vln/test_visual_loop_inputs.py`
  - 新增逐轮 A/B/C 图像测试、缺图拒绝测试、单图兼容测试、`NavigationExecutionError` 的 STM 回归测试。
  - 更新 STM 跨轮测试，使其同时在第二轮断言图像 B、真实 Response 反馈和 STM 上下文。
- 新增 `docs/M1-VLN-NAV-14-RESULT.md`。

本任务未修改 `src/vln/stm.py`、`src/vln/vlm/image_path_client.py`、Agent-Kernel、Runtime Host、IPC 协议、能力注册或授权逻辑；这些是 STM-01 已有的实现。

## 2. 新增逐轮观测接口与兼容策略

### 接口

```python
run_visual_parking_loop(
    *,
    model=...,
    image_path="frame-a.png",                 # 仍可单独使用
    image_paths=["frame-a.png", "frame-b.png", "frame-c.png"],  # 可选
    ...
)
```

`VisualLoopModelClient` 也可直接持有：

```python
VisualLoopModelClient(
    image_path="frame-a.png",
    image_paths=["frame-a.png", "frame-b.png"],
    ...
)
```

### 行为

- 提供 `image_paths` 时：
  - 第 0 轮使用 `image_paths[0]`；
  - 第 1 轮使用 `image_paths[1]`；
  - 以此类推。每轮只消费一个条目。
  - 如果该轮没有条目，抛出 `MissingRoundObservationError`（`ModelCallError` 子类），不会退回上一张图。
- 不提供 `image_paths` 时：
  - 完全保留旧行为：第 0 轮使用 `image_path`，后续反馈轮继续使用 `image_path`。
- 同时提供 `image_path` 与 `image_paths` 时，要求 `image_path == image_paths[0]`；`VisualLoopModelClient.image_path` 也必须与循环入口一致，否则明确拒绝。
- 每次进入 `run_visual_parking_loop` 时会重置模型的逐轮图像游标，避免上一次循环的轮次状态污染本次任务。

源码锚点：

- `src/vln/visual_loop.py:61-68`：`MissingRoundObservationError`
- `src/vln/visual_loop.py:72-103`：`VisualLoopModelClient` 字段（`image_paths`）
- `src/vln/visual_loop.py:105-138`：`reset_observations` / `_round_image`
- `src/vln/visual_loop.py:140-163`：每轮 `generate` 使用 `_round_image(...)`
- `src/vln/visual_loop.py:166-248`：循环入口的序列解析、校验与重置

## 3. 核心调用链证据

```text
run_visual_parking_loop(image_paths=[A, B, C], memory=memory)
  -> 校验并设置 model.image_paths = (A, B, C)
     model.reset_observations()                          visual_loop.py:208-239
  -> run_parking_loop(...)                               pipeline.py:154-261
     -> model.generate(observation, instruction)         pipeline.py:217
        -> VisualLoopModelClient.generate(...)           visual_loop.py:140-163
           -> _round_image(...)                          visual_loop.py:110-138
              round 0 -> A
              round 1 -> B
              round 2 -> C
           -> Response 反馈轮：
              CompositeObservationEncoder 编码真实 Response
              stm.render_context()                       visual_loop.py:154-161
              image_client.generate_with_feedback(...)   image_path_client.py:94-141
                 -> instruction
                 -> FEEDBACK_SECTION_HEADER + 真实 Response
                 -> STM_SECTION_HEADER + STM 上下文
     -> round_executor                               visual_loop.py:266+
        -> execute_visual_decision(...)              nav_execution.py:243-281
           -> parse/verify/to_agent_intent
           -> build_request -> HostClient.send
           -> 既有 Agent-Kernel 授权执行路径
     -> 下一轮 observation = 上一轮真实 Response   pipeline.py:258-259
     -> memory.record_execution(...)                 stm.py:240-278
```

关键点：

- 图像 A/B 是在实际后端调用边界 `ServerImageModelClient.generate*` 的参数中出现的，不是只记录了“回调被调用”。
- 第 2 轮文本同时包含真实上一轮 Response 的反馈和独立 STM 段；STM 段位于反馈段之后，不替代真实 Response。
- 执行仍走 `execute_visual_decision` → `HostClient` → 既有 Host/Kernel 路径，没有直接调用执行器。
- `parking.move` 仍是 Stub；`stub_completed` 不等于真实车辆到达或泊车完成。

## 4. 测试命令、实际结果、失败与跳过

### 本次新增/相关测试

```bash
PYTHONPATH=src python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_stm.py -q
```

结果：`49 passed`，退出码 `0`。

关键测试：

- `tests/vln/test_visual_loop_inputs.py:1194`
  `test_each_round_sends_its_own_image_to_the_model`
  - 断言后端实际收到 `[A, B, C]`，第 2 轮不是 A。
- `tests/vln/test_visual_loop_inputs.py:971`
  `test_stm_context_reaches_the_next_model_input_and_rounds_are_linked`
  - 第 1 轮 A、第 2 轮 B；
  - 第 2 轮实际文本包含真实 Response 反馈和 STM 上下文；
  - `model.stm is memory`，任务级记忆对象跨轮保持一致；
  - 账本中的 `task_id`、`round_index`、`intent_id`、`request_id`、`response` 可关联。
- `tests/vln/test_visual_loop_inputs.py:1227`
  `test_missing_round_observation_is_refused_not_reused`
  - 只提供 A 时，第 2 轮在调用后端前抛出 `MissingRoundObservationError`，没有复用 A。
- `tests/vln/test_visual_loop_inputs.py:1257`
  `test_single_image_path_is_still_reused_without_a_per_round_sequence`
  - 未提供 `image_paths` 时，所有轮仍使用旧单图路径。
- `tests/vln/test_visual_loop_inputs.py:1283`
  `test_navigation_execution_error_keeps_the_real_response_as_uncertain`
  - 输出契约错误时保留真实 `request_id` / `Response` 并记录为 `uncertain`，不标记成功。

### 现有回归

```bash
PYTHONPATH=src python -m pytest tests/vln -q -k "not existing_repository_image_summary and not the_four_repository_images_are_all_loadable"
```

结果：`749 passed, 2 deselected`，退出码 `0`。

```bash
PYTHONPATH=src python -m pytest tests/vln -q
```

结果：`749 passed, 2 failed`，退出码 `1`。失败项均为既有图片数量断言：

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

两者断言 `images/*.png` 为 4 张，当前工作区实际为 12 张；未修改图片或无关测试。

### 集成测试

```bash
PYTHONPATH=src python -m pytest tests/integration/test_vln_nav_11a.py tests/integration/test_vln_nav_11c.py tests/integration/test_vln_loop_e2e.py -q
```

结果：`6 skipped`，退出码 `0`。原因：`VLN_KERNEL_HOST_EXE` 未设置，且本任务未重建/启动 Runtime Host；这些跳过不算通过。

## 5. 已知限制及尚未验证内容

- 本轮只验证了离线 Fake 图像后端和 Fake Host；未验证真实 ZDTaichu 服务、真实图像传输、真实 Host/Kernel 执行。
- `parking.move` 仍是仿真 Stub，`stub_completed` 只表示仿真执行完成；STM 仍固定记录 `physical_arrival: "unknown"`。
- 逐轮图像游标按模型调用顺序消费，适用于当前单线程、每轮一次模型调用的循环；未支持同一模型实例的并发调用。
- 逐轮图像接口要求 `VisualLoopModelClient`；通用 `ModelClient` 不提供逐轮图像注入。
- `image_paths` 不足时会在该轮模型调用前失败；测试已证明不会复用上一张图。
- 未修改 `src/vln/app.py` 的模拟默认循环；逐轮图像通过视觉导航循环的显式参数启用。

## 6. 最终状态

`ACCEPTED_WITH_NOTES`

依据：核心验收目标均已在离线模型输入边界验证通过——第 1 轮图像 A、第 2 轮图像 B、第 2 轮同时包含真实 Response 反馈与 STM 上下文、单图旧接口兼容、缺图明确拒绝、严格校验与既有执行路径保持不变。备注为：未验证真实模型/Host 路径；全量离线套件中的 2 个失败是工作区图片数量差异导致的既有非本任务问题；逐轮图像要求 `VisualLoopModelClient` 且按调用顺序消费。
