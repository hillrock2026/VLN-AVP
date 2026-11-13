# M1-VLN-PERF-01-RESULT — 真实 Taichu 推理延迟基线

- 执行日期：2026-10-28
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614`，分支 `main`
- **最终状态：`PASS`（当前负载状态下的基线；不是空闲/最佳状态基线）**
- 本任务只做测量：未启动/重启 CARLA 或 Taichu，未执行车辆运动，未修改导航/仲裁/安全/泊车逻辑，未 commit/push。

---

## 1. 真实服务确认

| 项目 | 结果 |
|---|---|
| Taichu 健康 | `GET http://127.0.0.1:8100/health` → `{"status":"ok"}` |
| 模型身份 | `/v1/models` → `ZDTaichu5.0-9B`；健康接口 `model=ZDTaichu5.0-9B` |
| 模型路径 | `/home/gaosong/models/ZDTaichu5.0-9B` |
| 设备 | `device=cuda:0`，层分布 GPU0/GPU1；`dtype=torch.bfloat16` |
| 请求接口 | 生产客户端 `ZDTaichuServerBackend` + `ServerImageModelClient`；`POST http://127.0.0.1:8100/v1/chat/completions`，OpenAI-compatible chat/completions |
| 鉴权 | 本地 loopback，请求 `authorization_header_present=false`；未记录任何令牌 |
| 请求参数 | `max_new_tokens=4096`、`temperature=0.0`、`enable_thinking=true`、`stream=false`、`timeout=360 s`；请求未指定 `model`，由服务默认模型响应 |
| 运行方式 | 顺序、单请求；无重试；未启动 CARLA 车辆导航 |

注意：健康接口显示模型层跨 GPU0/GPU1。测量期间 GPU1 在**没有基准请求在途时**仍持续约 76–90% 利用率（见第 7 节），因此本报告是“当前负载状态”的基线，不是空闲状态下的理论下限。

---

## 2. 固定输入

两组输入都来自 `docs/evidence/carla-demo-08a/two_stops/`；图像为 1280×720 RGB PNG。

| 用例 | 图像 | SHA-256 | 尺寸/字节 | 选择原因 |
|---|---|---|---|---|
| A 正常 | `round_01_frame_6106572.png` | `601c7d88…4710a` | 1280×720 / 2,042,732 | 08A round 1 正常启动帧，无注入障碍 |
| B 障碍 | `round_03_frame_6106696.png` | `4175faab…2899` | 1280×720 / 1,892,794 | 08A round 3 主锥桶注入后的真实帧，画面中可见锥桶 |

完整 SHA-256（表中为缩写，raw 保留全值）：

```text
A 601c7d88a04f1dd152ef82778aea57f535dd96de8d3798b0aa893b7ebe54710a
B 4175faab5e74ef50b704fb703a504e9f73592fb225bc8b1a7157a9d7d5262899
prompt 143d164e4948cbe68458f1327cae59aecf9bcdc1fa39ee5e72ddbb1730473306
```

- 两组使用**同一份生产 Prompt**：08A `two_stops` round 1 的 `observation.prompt`，SHA-256 `143d164e…3306`，长度 1310 字符。它包含生产导航指令、固定车辆状态（w4）、目标 B1 和完整 TARGET_DIRECTION 模板；未缩短、未改写。
- B 的原生 round-3 Prompt（含历史/恢复提示）SHA-256 为 `8e5dd937…2aa8d`；为了让 A/B 的 Prompt 和上下文完全一致，本次**没有使用** B 原生 Prompt，raw 记录中保留 `native_prompt_sha256`、`native_prompt_used=false`。这是延迟基线，不是方向正确率测试。
- B 图像是 round 3 帧，但观测 pose 使用与 Prompt 一致的 round-1 pose；模型看到的文本上下文固定为 w4。该差异已在 raw 记录中保留。
- 两次图像和 Prompt 在 3 次正式测量中完全一致；raw 记录逐条验证 `image_sha256_matches_frame=true`。

---

## 3. 测量方法

- 每用例：1 次预热（不计入统计）+ 3 次正式测量；共 **8 次真实请求**。
- 顺序执行，间隔 1 s；无并发基准请求，无自动重试，无 Prompt 动态修改。
- 使用 `time.perf_counter`；客户端组件计时通过包装生产 `vln.vlm.server_client` 的实际函数（`load_image_part`、`build_image_messages`、`_build_payload`、`_post_once`、`_assistant_content`）获得，调用后立即恢复，未改生产代码。
- **重叠口径**：`http_roundtrip_ms`、`image_prepare_ms`、`request_build_ms` 都是 `request_wall_ms` 的子集，不能相加；`server_generation_ms` 是 HTTP 往返内的服务端生成部分。
- `response_parse_ms` = 生产 `total_duration_seconds - model_duration_seconds`，覆盖 `parse_visual_decision + verify_visual_decision + to_agent_intent`。
- `end_to_end_ms` = 外层 `perf_counter`，围绕 `generate_and_decide`；与 `production_total_ms` 的差 <1 ms。
- `time_to_first_token_ms`：请求是**非流式**，不可测，记录为 `null`，未编造。
- `server_generation_ms`：响应字段 `generation_time` 原始值保留；其数量级与请求 wall 一致，按秒换算为 ms 记录，字段单位在服务端未文档化，报告中标记为“服务端报告、单位由量级推断”。

原始脚本：`scripts/benchmarks/benchmark_taichu_latency.py`。

---

## 4. 基线结果

单位 ms；正式样本 n=3。P95 在 n=3 时等于最大值，解释价值有限。

### A 正常帧

| 指标 | 均值 | 中位数 | 最小 | 最大 | 样本标准差 |
|---|---:|---:|---:|---:|---:|
| `end_to_end_ms` | 70726.226 | 70725.295 | 70313.726 | 71139.657 | 412.966 |
| `request_wall_ms` | **70725.695** | 70724.728 | 70313.377 | 71138.979 | 412.802 |
| `http_roundtrip_ms` | 70673.814 | 70682.492 | 70255.626 | 71083.325 | 413.918 |
| `server_generation_ms` | 70566.667 | 70590.000 | 70130.000 | 70980.000 | 425.480 |
| `image_prepare_ms` | 17.366 | 19.332 | 13.341 | 19.424 | 3.486 |
| `request_build_ms` | 34.432 | 36.244 | 28.811 | 38.242 | 4.970 |
| `response_parse_ms` | 0.468 | 0.502 | 0.290 | 0.613 | 0.164 |

- `input_tokens=1500`、`output_tokens=764`、`output_chars=192`、`reasoning_chars=2726`（三次完全相同）。
- 3 次 `assistant_content` 与 `reasoning_content` 的 SHA-256 各自完全相同；temperature=0 下输出确定。

### B 障碍帧

| 指标 | 均值 | 中位数 | 最小 | 最大 | 样本标准差 |
|---|---:|---:|---:|---:|---:|
| `end_to_end_ms` | 93455.653 | 93056.147 | 93027.658 | 94283.154 | 716.778 |
| `request_wall_ms` | **93455.257** | 93055.798 | 93027.280 | 94282.692 | 716.722 |
| `http_roundtrip_ms` | 93401.178 | 93004.159 | 92974.867 | 94224.507 | 713.175 |
| `server_generation_ms` | 93280.000 | 92870.000 | 92840.000 | 94130.000 | 736.274 |
| `image_prepare_ms` | 18.296 | 17.325 | 16.977 | 20.586 | 1.991 |
| `request_build_ms` | 35.704 | 35.010 | 34.590 | 37.511 | 1.579 |
| `response_parse_ms` | 0.341 | 0.325 | 0.295 | 0.404 | 0.056 |

- `input_tokens=1500`、`output_tokens=1007`、`output_chars=204`、`reasoning_chars=3541`（三次完全相同）。
- 3 次内容/推理 SHA-256 也各自相同。

### A/B 对照

- B 的 `request_wall` 均值比 A 高 **22,729.562 ms**（约 22.7 s）。
- 完成 token 均值 A 764、B 1007，差 **243**；两组的服务端生成吞吐都约 **10.8 completion tokens/s**（A 10.76–10.89，B 10.70–10.84）。
- 最终答案文本只有 192/204 字符，但 reasoning 文本为 2726/3541 字符；`completion_tokens` 包含 thinking/reasoning tokens。
- 输入 token 两组都是 1500；图像不同没有改变输入 token 数，改变的是输出/推理长度。
- 这是 n=3 的描述性差异，不据此单独宣称“图像内容导致 22.7 s 延迟”的因果关系。

---

## 5. 延迟分解

以均值计：

| 组成 | A | B | 解释 |
|---|---:|---:|---|
| 服务端 `generation` | 70,566.7 ms (99.78%) | 93,280.0 ms (99.81%) | 服务端报告；占主导 |
| HTTP 往返 | 70,673.8 ms (99.93%) | 93,401.2 ms (99.94%) | 包含 generation；**子集，不可再加** |
| HTTP 传输 + JSON/响应读取（HTTP − generation） | 约 107 ms | 约 121 ms | 网络本地 loopback、响应体读取 |
| 客户端图像读取/校验/base64 | 17.4 ms | 18.3 ms | `load_image_part` |
| 请求构造（消息 + payload） | 34.4 ms | 35.7 ms | `build_image_messages` + `_build_payload` |
| 响应解析/意图 | 0.47 ms | 0.34 ms | production parse/verify/to_agent_intent |
| 客户端其他/未归因 | 0.08 ms | 0.08 ms | 生产 wrapper 外层开销 |
| 观测构造（PIL 读帧，计时外） | 未计入 | 未计入 | 本地 replay 准备，不属于模型请求 |

结论：**客户端图像处理、请求构造、HTTP 包装和解析合计约 0.05 s（<0.1%）**；端到端耗时几乎全部是服务端生成。`http_roundtrip` 与 `request_wall` 高度重叠，报告未重复相加。

---

## 6. 事实、可能解释与下一步实验

### 观测事实（原始数据直接支持）

1. 8/8 请求 HTTP 200、`decision_status=success`、`parse_success=true`、`intent_success=true`；无失败、无重试。
2. A 的正式请求均值 70.73 s（70.31–71.14），B 为 93.46 s（93.03–94.28）；样本内波动分别约 0.6% 和 0.8%。
3. 服务端生成占请求 wall 的 **99.78%/99.81%**；图像准备 + 请求构造 + 解析合计约 **0.05 s**。
4. 完成 token 数与耗时一致：两组约 **10.8 token/s**；B 比 A 多 243 tokens，耗时多 22.7 s。最终答案只有约 200 字符，reasoning 为 2700–3500 字符。
5. 相同 A 输入（同一图像、同一 Prompt、同一参数、同样 764 completion tokens、完全相同的输出/推理文本）在 08A 运行中 generation 为 **38.33 s**，本次为 **70.57 s**；当前 GPU1 在无基准请求时仍为 76–90% 利用率，GPU0 约 5–34%；可见进程只有 Taichu 和 CARLA，测量后未观察到其他到 8100 的 TCP 客户端。
6. 服务健康在测量前后均正常，模型身份未变。

### 可能解释（尚未验证，不作为结论）

- **主瓶颈是生成阶段/thinking 长度**：B 的 completion tokens 更多，耗时按约 10.8 tokens/s 增加；客户端和 HTTP 不是主因。证据强度：强（token 数与耗时在两组、三次重复中高度一致），但仍是相关性，不是 GPU profile 因果。
- **当前服务/GPU 处于非空闲状态**：相同 A 请求的 generation 从 38.33 s 变为 70.57 s，而输入/输出完全一致；GPU1 在没有基准请求时仍高占用。可能来自服务后台活动、其他未观测负载或 GPU 竞争；证据强度：中等（时间序列和 GPU 观测支持，但没有服务内部队列/进程线程证据）。
- **图像内容影响推理长度，而非图像编码**：A/B 输入 token 相同，客户端图像耗时可忽略；B 的 reasoning/completion 更长。证据强度：中等（n=3，且只比较两张图）。

### 下一步最小实验（按优先级）

1. **空闲/受控负载复测**：在确认 GPU1 空闲（或记录 GPU 利用率、服务日志、并发连接）后，用完全相同的 8 请求重跑；对比同一 A 的 generation 是否回到约 38 s。这是区分“当前负载”与“模型固有速度”的最小实验。
2. **thinking 开关对照**：同一 A/B 输入，固定 `max_new_tokens`，只切换 `enable_thinking=False`（或受限 thinking 预算），记录 completion tokens、reasoning chars、wall 和吞吐。它直接验证“thinking tokens 是主延迟来源”的假设；不要在本次结果上直接做 Prompt 重写。
3. **输入侧分解（仅在上两项之后）**：如需量化视觉编码/服务端图像预处理，可做同 Prompt 的文本-only 与图像请求对照，或改变图像分辨率并记录 input tokens；当前 `usage` 只给总 prompt tokens，无法拆分图像与文本。
4. 不以本次 n=3 的 B 单次 94.28 s 作为性能承诺；P95 在 n=3 时无稳定解释力。

---

## 7. 环境干扰与限制

- **GPU 背景负载**：测量前 3 次 idle 采样 GPU1 为 77%/77%/77%，GPU0 为 33–34%；请求前采样 GPU1 为 76–90%。没有基准请求在途时 GPU1 仍高占用。可见 compute app 只有 Taichu（PID 5699）与 CARLA（PID 284234）；没有观察到其他到 8100 的 TCP 客户端。该高占用可能影响吞吐，但本次没有服务内部队列/线程证据，不能断言原因。
- 没有中断或重启 Taichu/CARLA；没有启动车辆运动；CARLA 世界未改。CARLA 进程仍在 GPU0 占用约 5 GB，可能对跨 GPU 层分布的 Taichu 产生竞争，但本次未做隔离实验。
- `generation_time` 的服务端单位未在接口文档中明确；原始值保留，ms 值按数量级推断，若服务端语义变化需重新校准。
- 服务端图像解码/预处理、GPU kernel、排队时间、首 token 时间未暴露；未估算填充。
- 本任务未改生产代码；基准脚本仅调用生产客户端和解析器。
- 外层 shell 的 `tee` 在输出目录创建前打开文件失败，导致该命令行退出码为 1；benchmark 本身写完了 8 条 raw 和 summary，console 输出已从任务输出恢复为 `run_console.log`。模型请求本身 8/8 成功。

---

## 8. 交付物与复算

```text
scripts/benchmarks/benchmark_taichu_latency.py
docs/evidence/vln-perf-01/
├── latency_raw.jsonl          # 8 条原始记录（2 warmup + 6 measured）
├── latency_summary.json       # 机器可读统计
├── recompute_check.json       # 从 raw 独立复算并与 summary 对比
├── run_console.log            # 逐请求控制台输出
└── ...
docs/M1-VLN-PERF-01-RESULT.md
```

- `recompute_check.json` 显示 `all_match=true`：A/B 的 count/mean/median/min/max/stdev 与 `latency_summary.json` 完全一致；三份 measured 输出/推理 SHA 各自唯一。
- 复算命令（只读 raw）：

```bash
python - <<'PY'
import json, statistics
rows=[json.loads(l) for l in open('docs/evidence/vln-perf-01/latency_raw.jsonl')]
for cid in ('A_normal','B_obstacle'):
    xs=[r['timing_ms']['request_wall_ms'] for r in rows
        if r['case_id']==cid and r['phase']=='measured']
    print(cid, len(xs), statistics.mean(xs), statistics.median(xs),
          min(xs), max(xs), statistics.stdev(xs))
PY
```

- 定向检查：`python -m py_compile scripts/benchmarks/benchmark_taichu_latency.py` 通过；全量 `tests/vln`：**1090 passed, 2 failed, 3 skipped**。2 个失败仍是既有 `images/` 数量断言（12 vs 4），未修复、未删除图片。
- 未修改生产导航/仲裁/安全/停车逻辑；未修改 Agent-Kernel；未 commit/push。
