# M1-VLN-AVP-CAP-11A-POST-02-RESULT
# Taichu Serving Backend A/B — Transformers vs Official vLLM

**结果等级：`PARTIAL`**

**最终选择：保留当前 Transformers 服务，暂不迁移 vLLM。**

**一句话结论：** A 组（当前 Transformers）已在六个真实 VLN-AVP Skill 请求上重新建立基线，输出与历史完全一致；B 组（Taichu 官方 vLLM）在授权维护窗口内无法启动——官方镜像要求 CUDA 13.0，当前驱动 575.64.03 仅支持 CUDA 12.9，容器在模型加载前即被拒绝。没有产生任何 vLLM 运行时性能或兼容性数据（仅有静态差异分析），因此不存在支持迁移的实验依据。8100 已恢复并验证。

---

## 1. 最终必须回答的 16 个问题

| # | 问题 | 直接回答 | 依据 |
|---|---|---|---|
| 1 | 当前 Transformers 的实际基线是多少？ | 六个真实请求合计 **272.42 s**（非流式 HTTP）；TTFT 0.696–1.278 s；Completion 3,113 tokens；派生 Decode 约 **11.4–11.6 tok/s**。 | `baseline/analysis.json`, `baseline/decode_derivation.json` |
| 2 | Taichu 官方 vLLM 是否能在现有机器上运行？ | **不能（按官方 Docker 镜像）**。镜像 `NVIDIA_REQUIRE_CUDA=cuda>=13.0`、`CUDA_VERSION=13.0.2`；宿主驱动 575.64.03 / CUDA 12.9，`nvidia-container-cli` 直接拒绝。仅做一次容器级 `NVIDIA_DISABLE_REQUIRE=1` 诊断，仍在 `cudaGetDeviceCount()` 报 Error 804。 | `vllm/image.json`, `vllm/container_requirement_error.log`, `vllm/cuda_forward_compat_error.md` |
| 3 | 单 GPU TP=1 是否可行？ | **未证实**。硬件架构本身在镜像支持列表内（RTX 4090 = sm_89，`TORCH_CUDA_ARCH_LIST` 含 8.9），权重 18.26 GiB，单卡 24 GB 显存预算上“可能装得下”，但 vLLM 从未完成模型加载，不能宣称可行。 | `vllm/image.json`, `model_files.json` |
| 4 | TP=2 是否受支持、是否有收益？ | **未验证，收益未知**。官方示例只给 TP=1；本任务未完成 `v0.26.0-zdtaichu` 源码级 TP=2 核验（clone 超时）。GPU0/GPU1 为 `NODE` 拓扑、无 NVLink，且 GPU1 同时承载 CARLA。 | `vllm/image.json`（topology）, `tools/maintenance_plan.md` |
| 5 | 单卡和双卡的显存余量如何？ | 基线运行中：GPU0 15,146/24,564 MiB（余 ~9.2 GiB），GPU1 13,841–13,974 MiB（余 ~10.3 GiB，其中 CARLA 4.8 GB）。恢复后空闲：GPU0 13,359 MiB，GPU1 13,226 MiB（含 CARLA）。TP=1 需停止 8100 后把 18.26 GiB 权重放到单卡，预算偏紧；TP=2 每卡约 9.1 GiB 权重，显存更宽松。两者均未实测。 | `baseline/gpu_summary.json`, `environment/current.json`, `environment/service.json` |
| 6 | Prompt 和 Chat Template 是否兼容？ | **未验证**。A 组使用本地 `chat_template.jinja` + `processor.apply_chat_template(enable_thinking=...)`；vLLM 的模板/token 序列未产生，无法比较。静态差异见第 5 节。 | `compatibility.json` |
| 7 | 多模态图像输入是否正确？ | **vLLM：NOT TESTED**。A 组 6/6 为真实 CARLA 1280×720 PNG，图像经 data URI 送入并成功产生历史一致输出。 | `workloads.json`, `baseline/samples.jsonl` |
| 8 | Thinking 和 Stop Condition 是否兼容？ | **vLLM：NOT TESTED**。A 组 6/6 `enable_thinking=true`，均产生 reasoning 内容、`finish_reason=stop`，服务端 `<think>` 拆分正常。vLLM reasoning parser / stop / EOS 未验证。 | `baseline/samples.jsonl`, `compatibility.json` |
| 9 | TTFT 改善多少？ | **无法测量**（B 未运行）。A 组 TTFT：0.738 / 0.696 / 1.051 / 1.278 / 0.998 / 0.970 s。 | `baseline/analysis.json` |
| 10 | Prefill 改善多少？ | **UNAVAILABLE**。当前 8100 不暴露 prefill/decode 分段计时，`/metrics` 为 404；TTFT 同时包含视觉编码、prefill、首 token 与流式开销，无法拆分。 | `baseline/gpu_samples.jsonl`（server_probe）, `baseline/decode_derivation.json` |
| 11 | Decode tok/s 改善多少？ | **无法测量**。A 组只能给派生值：`completion/(stream_total−TTFT)` = **11.37–11.58 tok/s**；`completion/(nonstream−TTFT)` = 11.52–11.83。两者都不是纯 Decode 计时。 | `baseline/decode_derivation.json` |
| 12 | 完整请求时间改善多少？ | **无法测量**。A 组六请求合计 272.42 s；历史 CAP-11A 为 162.16 s，当前/历史 1.665–1.692×，但当前 GPU1 负载显著更高（见第 3 节），不能归因于框架。 | `baseline/analysis.json`, `baseline/gpu_summary.json` |
| 13 | Binding / Approach / Verification 是否保持原有决策行为？ | **A 组：是**。六个输出与历史逐字符一致：Binding 解析为 A=occupied / B=vacant / Selected=B；两次 Verification 均为 `CONTINUE_CURRENT_STAGE` + A 空闲。**B 组：无数据**。 | `baseline/analysis.json` |
| 14 | 是否值得把 vLLM 作为正式 VLN-AVP Backend？ | **当前不值得，也没有依据**。没有成功请求、没有性能数字、没有兼容性结论。 | 全部 B 组证据 |
| 15 | 是否需要进一步开展真实 CARLA 完整泊车 A/B？ | **现在不需要**。必须先让 vLLM 真正跑起来并完成请求级 A/B 与输出一致性；否则 POST-03 只会重复本任务的阻塞。 | 第 7 节 |
| 16 | 当前还有哪些结论无法确定？ | vLLM 在 4090 上的实际加载/显存/KV 预算；TP=2 支持性与收益；图像 token 展开、M-RoPE、Chat Template/token 序列是否一致；Thinking/Stop/EOS 行为；vLLM 下的真实延迟与安全决策；当前 1.67× 历史差异中 GPU1 争用的具体占比；恢复后服务与被停止进程的字节级一致性；本地模型文件与历史 revision `bc125a…` 的对应关系。 | 第 3、5、8 节 |

---

## 2. A 组：当前 Transformers 真实基线

### 2.1 测量条件

- 服务：原始 8100 进程 **PID 5699**（维护窗口前测量），health `ok`。
- 模型：`/home/gaosong/workspace/models/ZDTaichu5.0-9B`，21 个文件，18.26 GiB，逐文件 SHA-256 已保存。本地目录没有 `.git`，无法绑定到历史 revision `bc125a9819a421755f4dcebe498eb81c139b65a3`；核验时模型仓库 HEAD 为 `10dad43419ebb2555c672553763e9b292f8c1d40`。本报告结果只对当前本地文件副本成立。
- 运行环境：Python 3.13.16 / PyTorch 2.10.0+cu129 / Transformers 5.3.0 / Accelerate 1.15.0 / CUDA 12.9 / 驱动 575.64.03。
- device_map：hybrid；GPU0 = vision + mlp1 + embedding + norm + lm_head + layers 0–15；GPU1 = layers 16–31；BF16。
- 请求：CAP-11A `baseline/run_01` 保存的原始 Prompt、原始图像、原始 `max_tokens` / `temperature=0.0` / `enable_thinking=true`，逐条回放。
- 每个 workload 正式测量 **1 次**（先非流式、后流式，同一进程内连续执行）；未做 3 组配对，因此不给 p50/p95 作为稳定统计。
- 图像：6/6 为真实 CARLA 1280×720 PNG（1.59–1.81 MB），SHA-256 记录在 `workloads.json`。

### 2.2 逐请求结果

| Workload | Prompt tok | Completion tok | 非流式 HTTP | 服务端生成 | 流式总时长 | TTFT | 派生 Decode* | 输出 chars |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| GOAL_UNDERSTANDING | 1,306 | 344 | 29.812 s | 29.65 s | 30.782 s | 0.738 s | 11.45 | 135 |
| TARGET_BINDING | 1,053 | 358 | 31.346 s | 31.19 s | 31.604 s | 0.696 s | 11.58 | 23 |
| APPROACH round 1 | 2,437 | 1,057 | 91.611 s | 91.48 s | 94.000 s | 1.051 s | 11.37 | 214 |
| APPROACH round 2 | 3,255 | 446 | 40.004 s | 39.85 s | 40.214 s | 1.278 s | 11.45 | 215 |
| TARGET_VERIFICATION A | 2,219 | 413 | 36.492 s | 36.36 s | 36.968 s | 0.998 s | 11.48 | 70 |
| TARGET_VERIFICATION B | 2,279 | 495 | 43.152 s | 43.02 s | 44.125 s | 0.970 s | 11.47 | 70 |
| **合计** | **12,549** | **3,113** | **272.417 s** | **271.55 s** | — | — | — | — |

\* 派生 Decode = `completion_tokens / (stream_total − TTFT)`，只是近似值；服务端没有纯 Decode 计时。另一种定义 `completion/(nonstream−TTFT)` 为 11.52–11.83 tok/s。流式 chunk 数为 258–745，token/chunk 比约 1.4，chunk 间隔不能当作单 token 延迟（中位 90.2 ms，p95 265.3 ms）。

### 2.3 输出一致性

六个输出与 CAP-11A 历史保存输出**逐字符完全一致**：

- Binding：`A: 占用 / B: 空闲 / Selected: B`，解析为 `A=occupied, B=vacant, selected=B`。
- Verification A/B：`CONTINUE_CURRENT_STAGE / A: 空闲 / 边界: 清晰 / 遮挡: 无 / 证据: 充分 / Selected: A`。
- Goal / Approach：Task、Target、Relative position、Next direction、Evidence 字段全部一致。
- 全部 `finish_reason=stop`，无空输出、无截断、无解析异常。

### 2.4 GPU 采样（586 个 1 s 样本）

| 指标 | GPU0 | GPU1 |
|---|---:|---:|
| 平均利用率 | 14.42% | 79.77% |
| 利用率范围 | 0–77% | 61–98% |
| 显存 | 15,146 MiB 恒定 | 13,841–13,974 MiB |
| 平均功耗 / 峰值 | 83.8 W / 168.1 W | 155.7 W / 208.8 W |
| 平均温度 / 峰值 | 50.8 °C / 56 °C | 56.3 °C / 61 °C |

同期 GPU1 上有 CARLA（PID 284234，4,843 MiB）。历史 CAP-11A `run_01` 的 GPU1 平均利用率仅 **27.3%**，本次为 **79.8%**；这是当前延迟比历史慢 1.665–1.692× 的主要已测混杂因素，但具体贡献比例**未做隔离实验，不能定量归因**。

GPU0 平均利用率偏低并不等于 GPU0 空闲：两层模型串行执行，1 Hz 瞬时采样会低估短时忙等；应以 HTTP 墙钟和 token 数判断瓶颈，而不是单看利用率。

---

## 3. B 组：官方 vLLM 部署结果

### 3.1 已核验的版本与镜像

| 项 | 值 |
|---|---|
| 镜像 | `registry-dx.wair.ac.cn/taichu-public/vllm-openai:v0.26.0.zdtaichu_5_0` |
| Repo digest | `sha256:6b1dd2c1bd2574de522d6e51430710871eaf8e571d06f1c0add5ab4a1d99f6d9` |
| Image ID | `sha256:59caab65ba22f2e119de2def4df190c47f4e715820aba96a4691abcdbe071912` |
| 大小 | 19,003,579,538 bytes（19 GB） |
| 分支 | `v0.26.0-zdtaichu`，commit `0db66c966e63fef727e86cb47e32bd50707e75b7` |
| 镜像构建 commit | `ffd46bfab2128bb84146050e98b51a617c6575ab` |
| 模型仓库 HEAD | `10dad43419ebb2555c672553763e9b292f8c1d40` |
| 镜像 CUDA | `CUDA_VERSION=13.0.2`，`NVIDIA_REQUIRE_CUDA=cuda>=13.0` |
| 宿主 | 驱动 575.64.03，CUDA 12.9，Docker 28.4.0，nvidia runtime 存在 |
| 拓扑 | GPU0↔GPU1 = `NODE`，无 NVLink |

**重要差异：** 任务说明中的官方环境要求写的是 CUDA ≥ 12.9 / Driver ≥ 575.51.03，但实际拉取的镜像元数据要求 **CUDA ≥ 13.0**。这不是宿主配置“差一点”，而是镜像与驱动大版本不匹配。

### 3.2 阻塞过程

1. 在用户明确授权 TP=1 维护窗口后，先完成 A 组基线，再停止 8100（原 PID 5699），确认端口关闭。
2. 按 `tools/vllm_start.sh` 启动 TP=1（GPU0、BF16、`max-model-len 8192`、`max-num-seqs 1`、`gpu-memory-utilization 0.92`、`--mamba-ssm-cache-dtype float32`、`--gdn-prefill-backend triton`、`--generation-config vllm`）。
3. 容器在进程创建阶段被 `nvidia-container-cli` 拒绝：

   ```text
   nvidia-container-cli: requirement error: unsatisfied condition: cuda>=13.0,
   please update your driver to a newer version, or use an earlier cuda container
   ```

4. 仅做一次诊断性重试：`NVIDIA_DISABLE_REQUIRE=1`（不改宿主驱动/镜像）。API 进程启动，但引擎在模型加载前失败：

   ```text
   RuntimeError: Unexpected error from cudaGetDeviceCount().
   Error 804: forward compatibility was attempted on non supported HW
   ```

5. 容器被移除；未执行任何 vLLM 请求，未加载模型，未产生 B 组样本。
6. 未尝试 TP=2：TP=1 已在驱动层阻塞，且 GPU1 同时被 CARLA 占用。

### 3.3 8100 恢复

| 项 | 恢复结果 |
|---|---|
| PID | **915485** |
| cwd | `/home/gaosong/workspace/taichu_server` |
| 模型 | `/home/gaosong/workspace/models/ZDTaichu5.0-9B` |
| health | `ok`，device `cuda:0`，dtype `torch.bfloat16`，hybrid device_map |
| Binding 复放 | 35.727 s；usage 1053/358；输出 `A: 占用 / B: 空闲 / Selected: B` |
| 端口 | `0.0.0.0:8100` 正在监听 |

恢复后 Binding 比基线 31.346 s 慢约 14%，单次样本不足以判断原因（冷启动/显存状态/GPU1 负载）。输出与 usage 完全一致；**但原 cwd 与原 `MODEL_PATH` 已被删除，恢复使用的是 workspace 副本，无法证明与原进程字节级一致。**

### 3.4 显存预算（估算，不是实测）

- 权重：18.26 GiB（19.61 GB 十进制）。
- TP=1：停止 8100 后 GPU0 约 24 GB 可用；权重 + CUDA context/activation + 8192 token 的 KV/混合状态，预算**偏紧但理论上可能**；`gpu-memory-utilization=0.92` 只有约 22.6 GB 上限。未实测，不能下结论。
- TP=2：每卡约 9.13 GiB 权重，显存明显更宽松；但 4090 无 NVLink、走 PCIe `NODE`，TP 通信开销未知；GPU1 目前还有 CARLA 4.8 GB。**NOT TESTED。**

---

## 4. 为什么没有性能对比表

任务要求的核心比较表：

| 指标 | Transformers | vLLM TP=1 | vLLM TP=2 |
|---|---:|---:|---:|
| Binding TTFT | 0.696 s | NOT TESTED | NOT TESTED |
| Binding total | 31.346 s | NOT TESTED | NOT TESTED |
| Binding parse success | 是 | NOT TESTED | NOT TESTED |
| Approach TTFT | 1.051 / 1.278 s | NOT TESTED | NOT TESTED |
| Approach decode tok/s | ~11.4（派生） | NOT TESTED | NOT TESTED |
| Approach total | 91.611 / 40.004 s | NOT TESTED | NOT TESTED |
| Verification total | 36.492 / 43.152 s | NOT TESTED | NOT TESTED |
| Prompt tokens | 12,549（合计） | NOT TESTED | NOT TESTED |
| Completion tokens | 3,113（合计） | NOT TESTED | NOT TESTED |
| Peak GPU0 memory | 15,146 MiB | NOT TESTED | NOT TESTED |
| Peak GPU1 memory | 13,974 MiB | NOT TESTED | NOT TESTED |
| GPU utilization | 14.42% / 79.77% | NOT TESTED | NOT TESTED |
| Timeout / Error | 0 / 0 | NOT TESTED | NOT TESTED |

不存在 B 组数字，不能补造，也不能用 CPU、其他模型或理论值代替。

---

## 5. API / Prompt / Thinking 兼容性：静态检查（未在 vLLM 实测）

| 项 | 当前 Transformers | vLLM 预期/风险 | 状态 |
|---|---|---|---|
| Endpoint | `src/vln/vlm/server_client.py` 的 `_checked_endpoint` 硬编码 `127.0.0.1:8100` | 18050 会被当前客户端拒绝，需要最小配置/适配 | 未修改 |
| Base URL | `/v1/chat/completions` | 兼容 | 静态一致 |
| Thinking 开关 | 顶层 `enable_thinking`，服务端直接传给 `apply_chat_template` | vLLM OpenAI 通常走 `chat_template_kwargs`；映射未验证 | 差异风险 |
| Prompt 模板 | 本地 `chat_template.jinja` + processor | vLLM 使用自身 tokenizer/模板；token 序列未比较 | 未验证 |
| 图像 | `data:image/png;base64,...` | vLLM 多模态 data URI 支持未验证 | 未验证 |
| M-RoPE / 视觉 token | 自定义 `get_rope_index` + image grid | vLLM 分支适配未实测 | 未验证 |
| Thinking 解析 | 服务端 `<think>`/`</think>` 拆分 | vLLM reasoning parser 未测试 | 未验证 |
| Stop / EOS | 服务端 EOS + stop strings | vLLM stop/EOS/`generation-config vllm` 未验证 | 未验证 |
| 模型名 | 默认 `ZDTaichu5.0-9B` | vLLM 计划 served name `zdtaichu`，客户端需配置 | 未适配 |
| Usage / finish_reason | OpenAI 字段 | vLLM 兼容性未实测 | 未验证 |

**未实现 Backend Adapter 的原因：** B 组从未成功加载模型，任何 endpoint/参数适配都无法被验证；在无真实请求的情况下改生产客户端只会扩大风险，且不符合“不为抽象而重构”的要求。兼容性差异已完整记录，待 B 组可运行后再做最小适配和回归。

---

## 6. 安全与边界

- 未修改模型权重、dtype、temperature、`enable_thinking` 或生成预算。
- 未修改 Target Binding / Evidence Assessment 阈值、OCCUPIED 优先、UNKNOWN/IDENTITY_UNKNOWN 拒绝、独立视角或图像质量门控。
- 未新增 Session，未绕过 Agent-Kernel Authorization，未执行车辆运动。
- 全部请求为离线回放，未进入 CARLA 车辆控制链路。
- 未 commit / push / reset / clean / stash；未修改 sibling `Agent-Kernel` 检出。
- 维护窗口仅执行一次，已按授权恢复 8100；无 vLLM 容器或进程残留。

当前 Git：branch `cap-07b-06-final-parking`，HEAD `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`。POST-02 未修改任何已跟踪文件；新增内容均为未跟踪的 benchmark/evidence 文件。`git/status_end.txt` 中 24 个已跟踪修改为任务开始前既有工作区状态。

---

## 7. 验收状态

### P0

| 项 | 状态 |
|---|---|
| 重新确认当前 Transformers 服务状态 | 完成 |
| 重新测量当前真实基线 | 完成（每 workload 1 次） |
| 确认官方 vLLM 版本/镜像/commit | 完成 |
| 记录模型权重来源与 SHA-256 | 完成（21 文件，18.26 GiB） |
| 确认 GPU 资源与显存预算 | 完成（实测 + 估算分离） |
| 至少一个真实多模态 vLLM 请求，或记录阻塞 | **阻塞已完整记录**；无成功请求 |
| Binding/Verification 真实 Skill 兼容性 | A 组完成；B 组未完成 |
| 同 Prompt/图像/生成配置对比 | A 组完成；B 组无 |
| TTFT 与完整请求时间 | A 组完成；B 组无 |
| Decode 速度或明确不可得 | A 组派生值；B 组无；prefill/decode 拆分明确 `UNAVAILABLE` |
| 输出解析与关键决策 | A 组 6/6 一致；B 组无 |
| 保留回退能力 | 完成（8100 已恢复并验证） |
| Kernel Session / Authorization 边界 | 未改变 |
| 模型权重与安全规则 | 未改变 |
| 未执行真实车辆控制 | 满足 |

### P1

| 项 | 状态 |
|---|---|
| Binding / Approach / Verification 配对测试 | A 侧完成，B 侧未完成 |
| 每类至少 3 组配对样本 | 未完成（A 为 1 组） |
| TP=1 实验 | 未完成（驱动阻塞） |
| TP=2 实验 | 未完成（未验证支持性） |
| Thinking/Stop/Template 兼容性 | 未完成（B 未运行） |
| 最小 Backend 配置切换 | 未实现（无可用 B 后端，无法验证） |
| 回归测试 | 未新增适配代码，无需回归；现有 8100 未改动 |
| 下一阶段可复用入口 | 部分完成：`scripts/benchmarks/bench_taichu_backend.py`、启动/回退脚本、真实 workload 清单 |

**等级判定：`PARTIAL`** —— 基线、部署准备、模型校验、恢复能力和 A 组真实请求验证完成；GPU A/B、B 组兼容性和输出一致性未完成。

---

## 8. 明确选择与后续

### 选择：保留 Transformers

理由：

1. vLLM 在当前环境无法启动，没有任何性能或质量数据；
2. 当前 Transformers 在六个真实请求上输出与历史完全一致，A 组基线可用；
3. 迁移成本（驱动/镜像、模板适配、Thinking/Stop 解析、Endpoint 适配）尚未被任何收益证明；
4. 在真实泊车任务中，安全决策一致性优先于理论 tok/s。

### 重新评估的前置条件（任选其一）

- 将驱动升级到支持 CUDA 13.0 的版本（580 系列或更新，具体以 NVIDIA 兼容表为准），然后重跑本任务的 TP=1；
- 或从 `v0.26.0-zdtaichu` 源码在 CUDA 12.9 环境构建隔离镜像/环境，再重跑 TP=1。

### 重跑时必须补齐

1. 先用同一六条真实请求做 TP=1 请求级 A/B，重复 ≥3 次，交替顺序；
2. 比较 Prompt token 序列、Chat Template、图像 token、Thinking/Stop/EOS；
3. 确认 Binding 的 OCCUPIED/UNKNOWN/IDENTITY_UNKNOWN 安全语义不变；
4. 确认 TTFT、总时长、派生 Decode 有可重复改善，且无 OOM/timeout；
5. 只有在请求级 A/B 与输出一致性通过后，才进入 `POST-03` 的真实 CARLA 完整泊车 A/B。

### 当前服务状态

- 8100：PID **915485**，health `ok`，模型 `/home/gaosong/workspace/models/ZDTaichu5.0-9B`；
- vLLM：无容器、无进程；官方镜像仍保留在磁盘；
- 未执行 commit / push / reset / clean / stash。

---

## 9. 证据

完整索引：`docs/evidence/vln-avp-cap-11a-post-02/INDEX.md`

关键文件：

- `baseline/analysis.json` — 六请求 A 组结果与历史对比
- `baseline/decode_derivation.json` — 三种派生速率定义
- `baseline/gpu_summary.json` — GPU 利用率/显存/功耗/温度与历史对比
- `restore_check/analysis.json` — 8100 恢复验证
- `vllm/image.json` — 镜像/commit/驱动/拓扑与阻塞原因
- `vllm/container_requirement_error.log` — CUDA 13.0 拒绝原文
- `vllm/cuda_forward_compat_error.md` — Error 804 观察记录
- `vllm/attempt_sequence.md` — 维护窗口完整顺序与回退限制
- `environment/service.json` — 停止前/恢复后服务状态
- `environment/current.json` — 当前版本、GPU、Docker、磁盘状态
- `compatibility.json` — 静态兼容性差异
- `model_files.json` — 21 个模型文件 SHA-256
- `git/` — branch/HEAD/最终状态
