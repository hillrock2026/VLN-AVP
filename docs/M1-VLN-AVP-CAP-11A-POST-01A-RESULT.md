# M1-VLN-AVP-CAP-11A-POST-01A-RESULT
# ZDTaichu5.0-9B Decode Cache Verification

- 执行日期：2026-11-01/02
- 仓库：`/home/gaosong/workspace/Agentic_Program/VLN-AVP`
- Git：`cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- 服务：`127.0.0.1:8100`，PID 5699，未重启、未修改服务代码/配置
- 模型：`ZDTaichu5.0-9B`；本地文件 `/home/gaosong/workspace/models/ZDTaichu5.0-9B`
- 最终裁决：**PARTIAL**

**核心结论：当前 8100 服务在真实运行时已经使用 Decode Cache；没有发现“Cache 未启用”导致的额外收益。**
但服务没有请求级 `use_cache` 开关，且不允许重启/启动第二个 GPU 实例，因此**没有完成 8100 GPU 服务自身的 ON/OFF 对照**；服务内部 Cache 对象也无法在不侵入运行进程的情况下直接读取。该缺口明确标记为 UNAVAILABLE，没有用 CPU 数据冒充 GPU 服务性能。

---

## 0. 直接回答 12 个问题

1. **当前 8100 服务是否启用了 Decode Cache？**
   **是，实际运行时有效使用。** 真实模型 CPU 探针在所有 forward 中观察到
   `use_cache=True`、`Qwen3_5DynamicCache` 创建并在 decode 步复用；
   8100 服务使用相同的 `model.generate()` 路径，流式请求的逐 token 行为与 Cache ON 一致。
   但无法在不 attach/修改运行进程的情况下直接读取 8100 服务内的 Cache 对象。

2. **实际生效的 `use_cache` 是什么？**
   静态配置：`generation_config.use_cache = None`（文件没有该字段），
   `llm_config.use_cache = false`，顶层 `config.use_cache` 缺失。
   **实际 forward：`use_cache=True`**（CPU 实际模型逐 forward 观测）。
   静态值与实际运行时值不一致，这是配置表达上的隐患，但当前没有关闭 Cache。

3. **Cache 对象是什么类型？**
   `Qwen3_5DynamicCache`（Transformers `DynamicCache` 的别名）。
   该模型是 Qwen3.5 hybrid：24 个 linear-attention 层 + 8 个 full-attention 层；
   Cache 同时保存 full-attention 的 KV 和 linear 层的 `conv_states` /
   `recurrent_states`，不是单一传统 KV 结构。

4. **Cache 是否在 Decode Step 持续复用？**
   **是。** CPU 实际模型观测：
   prefill 输入 `[1, 7]`，输出 cache seq len 7；
   后续 decode 输入都是 `[1, 1]`，cache 输入/输出 seq len 依次为 8、9、10。
   每次 decode 只处理新 token，没有重复输入完整历史。

5. **后续 Decode 是否增量处理新 Token？**
   **是。** 缓存模式下 `input_ids` 长度为 1；非缓存对照下变为 7→8→9→10。

6. **是否存在每个 Decode Step 重复处理完整历史？**
   **缓存 ON 时不存在。** CPU `use_cache=False` 对照显示输入长度随步数增长，
   且每步 forward 明显更慢；这证明缓存 ON 的增量路径不是假象。

7. **Cache ON 相对 OFF，Prefill、Decode 和整体 HTTP 变化多少？**
   - **8100 GPU 服务：UNAVAILABLE。** 服务没有请求级开关，不能安全重启，
     也不能启动第二个完整 GPU 实例（见 §3.3）。
   - **实际模型 CPU 功能对照：** 4 个输出 token，`use_cache=True` 总 2.889 s，
     `use_cache=False` 总 7.892 s（约 2.7×）；decode forward 约 0.37–0.39 s vs
     1.59–2.32 s（约 4–5×）。这是 CPU 功能数据，**不是 GPU 服务性能**。
   - 服务流式真实请求：首 chunk（prefill+vision）0.71–0.81 s（图像）/
     0.47–0.50 s（纯文本）；后续 chunk 间隔约 124–138 ms，没有随历史线性增长。

8. **Cache ON 增加多少 GPU 显存？**
   **UNAVAILABLE。** 服务无法在 ON/OFF 间切换；缓存约几 MB 到几十 MB，
   低于 nvidia-smi 采样噪声。记录了服务 GPU 基线：GPU0 15.1 GB used /
   8.9 GB free，GPU1 13.8 GB used / 10.2 GB free。

9. **是否对输出内容和决策完整性产生影响？**
   真实服务短请求（图像和纯文本各 2 次）输出均为
   `A: 占用 / B: 空闲 / Selected: B`，与已保存的 CAP-11A 原始模型输出完全一致；
   `parse_binding_decision` 解析为 A occupied / B vacant / Selected B。
   CPU `use_cache` true/false/none 的 4-token 输出前缀一致。
   但 CPU 多模态 ON/OFF 探针因本地模型副本的 processor/`mm_token_type_ids`
   长度不一致（1056 vs 1055）失败，未完成多模态 CPU 输出对照（见 §3.4）。

10. **是否需要修复当前模型服务代码？**
    **不需要为“启用 Cache”修复。** 当前运行时已经有效使用 Cache。
    可选的维护性改进是显式设置 `use_cache=True`（`generation_config` 或
    `_do_generate`），避免依赖隐式默认；本任务未实施，因为需要重启服务且
    没有证据表明当前 Cache 失效。

11. **实际能够节省多少时间？**
    当前服务已经 Cache ON，**额外启用节省 0**。
    “关闭 Cache 会让 8100 GPU 慢多少”未测量；CPU 功能对照显示关闭会明显变慢，
    但不能换算成 GPU 端到端收益。

12. **哪些结论已实测，哪些没有证据？**
    - 实测：服务进程/配置/调用链；真实流式首 chunk 与后续间隔；
      实际模型 CPU 的 `Qwen3_5DynamicCache`、seq len 增长、decode 输入长度；
      CPU ON/OFF；输出与历史结果一致性。
    - 无证据：8100 服务内部 Cache 对象（未 attach）；8100 GPU ON/OFF 性能；
      GPU Cache 显存增量；服务加载权重与本地副本的字节级一致性。

---

## 1. 服务与加载配置（Phase A）

### 1.1 8100 服务

| 项目 | 值 |
|---|---|
| PID | 5699 |
| executable | `/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python3.13` |
| cmdline | `.../python server.py` |
| cwd | `/home/gaosong/taichu_server (deleted)` |
| env | `MODEL_NAME=ZDTaichu5.0-9B`，`MODEL_PATH=/home/gaosong/models/ZDTaichu5.0-9B`（当前路径已不存在），`DEVICE_MAP=hybrid`，`DTYPE=bfloat16`，`MAX_NEW_TOKENS=1024`，`ENABLE_THINKING=1` |
| 版本 | Python 3.13.16；PyTorch 2.10.0+cu129；Transformers 5.3.0 |
| device_map | vision_model/mlp1/embed/norm/lm_head + layers 0–15 → GPU0；layers 16–31 → GPU1 |
| dtype | `torch.bfloat16` |
| 健康 | `/health` 200；`/v1/models` 200；`/metrics` 404 |
| GPU | GPU0 15.1 GB used / 8.9 GB free；GPU1 13.8 GB used / 10.2 GB free |

服务加载路径现已被移动/删除；本地可用副本是
`/home/gaosong/workspace/models/ZDTaichu5.0-9B`。**无法从运行进程直接证明
加载权重与本地副本字节一致**，报告中不把二者混为同一事实。
模型 revision `bc125a9819a421755f4dcebe498eb81c139b65a3` 来自任务输入；
本地模型目录没有 `.git`，无法独立校验 revision。

### 1.2 真实调用链

```text
POST /v1/chat/completions
  server.py:405 chat_completions
  -> to_openai_messages() / apply_template() / build_inputs()
  -> _do_generate(inputs, gkw, stops, streamer)
     -> model.generate(**inputs, **gkw, stopping_criteria=..., streamer=...)
        -> GenerationMixin.generate
           -> _prepare_cache_for_generation()
           -> prepare_inputs_for_generation()
           -> model.forward()
              -> language_model (Qwen3_5ForCausalLM)
                 -> Qwen3_5TextModel.forward
                    -> Qwen3_5DynamicCache
  -> tokenizer.decode / split_thinking / JSON response
```

关键文件/位置：

- `/home/gaosong/workspace/taichu_server/server.py`
  - `gen_kwargs`（318–328）：只设置 `max_new_tokens/do_sample/eos/pad/repetition_penalty`，
    **没有 `use_cache`**。
  - `_do_generate`（331–335）：`model.generate(**inputs, **gkw, ...)`，
    **没有显式 `use_cache`**。
  - `ChatRequest`（362–373）：没有 `use_cache` 字段；客户端不能请求级切换。
- `/home/gaosong/workspace/models/ZDTaichu5.0-9B/modeling.py`
  - 49–50：`Qwen3_5DynamicCache` 由 `Qwen3_5TextModel` 在 `use_cache=True` 时创建。
  - 988–1036：`prepare_inputs_for_generation`；非首次迭代且 `use_cache` 为真时
    清除 `pixel_values` / `pixel_values_videos`。
  - 826–982：`forward` 将 `past_key_values`/`use_cache` 传给语言模型。
- Transformers 5.3 `GenerationMixin._prepare_cache_for_generation`：
  `generation_config.use_cache is False` 才跳过；`None` 时会创建
  `DynamicCache` 并传入 `generate`。

### 1.3 静态配置 vs 实际运行

| 层级 | 值 | 证据 |
|---|---|---|
| `generation_config.json` | **没有 `use_cache` 字段** | `config_excerpt.json` |
| `GenerationConfig.from_pretrained` | `use_cache=None` | 静态探测 |
| `GenerationConfig.from_model_config` | `use_cache=False` | 静态探测（来自 text config） |
| `llm_config.use_cache` | `False` | `config.json` |
| 顶层 `config.use_cache` | `<missing>` | `AutoConfig` |
| **实际 forward** | **`use_cache=True`** | CPU 实际模型逐 forward 观测 |

> 不能仅凭 `use_cache=false` 配置文件宣称 Cache 关闭；实际运行时确实开启。
> 反过来，也不能仅凭配置文件缺失就宣称 Cache 一定开启；本任务用实际 forward
> 和真实服务流式行为验证。

---

## 2. 运行时 Cache 验证（Phase B）

### 2.1 实际模型 CPU 功能探针（不是 GPU 性能）

背景：GPU0/1 剩余 8.9/10.2 GB，模型权重约 19.6 GB；第二个完整 GPU 实例不安全。
CPU 探针使用同一模型文件、`device_map="cpu"`、`CUDA_VISIBLE_DEVICES=""`，
不占 GPU、不重启服务；RAM 227 GB 可用，实测 RSS 约 16.5 GB。
**仅用于功能验证，不作为 GPU 性能数据。**

`cpu_probe.json` 关键结果：

| case | 输出 | first forward | decode forwards | cache |
|---|---|---:|---|---|
| `none`（当前配置等价） | 4 tokens | input `[1,7]` | input `[1,1]` ×3 | `Qwen3_5DynamicCache` seq 7→8→9→10 |
| `true` | 4 tokens（同上） | input `[1,7]` | input `[1,1]` ×3 | 同上 |
| `false` | 4 tokens（同上） | input `[1,7]` | input `[1,8]`、`[1,9]`、`[1,10]` | **无 cache** |

- `none` 和 `true` 的每个 forward `use_cache_arg=True`；
  首次 forward 创建 `Qwen3_5DynamicCache`，后续 decode 只输入 1 个 token，
  cache seq len 持续增长。
- `false` 没有 cache，输入长度随步数增长，证明“无 cache 时会重复处理历史”。
- CPU 总时长：`true` 2.889 s，`false` 7.892 s（4 tokens；约 2.7×）；
  decode forward：`true` 约 0.37–0.39 s，`false` 约 1.59–2.32 s（约 4–5×）。
  **这是 CPU 功能对照，不是 8100 GPU 服务性能。**
- 三个 case 的 4-token 输出前缀相同：`\n\nThe user wants`（max_new_tokens=4 截断，
  不构成完整决策）。

### 2.2 真实 8100 服务流式行为

保存的真实多模态请求：CAP-11A `round_00_v1` 的 overlay 图像 + 原始 prompt
（`prompt_chars=446`），`temperature=0`、`enable_thinking=false`（诊断设置，
生产 VLN-AVP 使用 thinking=true）、`max_tokens=128`、`stream=true`。

| 请求 | chunks | first chunk | mean interval | first half | second half | 输出 |
|---|---:|---:|---:|---:|---:|---|
| image #1 | 9 | 806.8 ms | 135.9 ms | 140.7 | 131.2 | `A: 占用/B: 空闲/Selected: B` |
| text #1 | 9 | 469.3 ms | 123.8 ms | 138.8 | 108.8 | 同上 |
| image #2 | 9 | 735.5 ms | 128.9 ms | 139.8 | 117.9 | 同上 |
| text #2 | 9 | 499.3 ms | 127.0 ms | 140.7 | 113.4 | 同上 |
| image long | 90 | 714.7 ms | 130.5 ms | 123.3 | 137.9 | 图像描述（诊断 prompt） |
| text long | 46 | 332.4 ms | 261.5 ms | 248.8 | 274.7 | 数字序列（诊断 prompt） |

- 图像首 chunk 比文本慢约 0.27 s：这是首次视觉编码/prefill 的真实差异。
- 后续 chunk 间隔没有随历史长度线性增长；长图像请求前后半段仅
  123.3→137.9 ms（约 +12%），长文本 248.8→274.7 ms（约 +10%）。
  这与“每个 decode step 重新处理完整历史”不一致，和 Cache ON 一致。
- 局限：chunk 不等于严格 token（`TextIteratorStreamer` 可能合并 token）；
  计时包含 SSE/JSON/网络开销，因此只作为**运行时行为证据**，不是纯 decode 计时。
- 输出解析：4 个短请求均与已保存的 `round_00_v1` 原文完全一致，
  解析为 A occupied / B vacant / Selected B。

### 2.3 服务内 Cache 对象

**UNAVAILABLE（直接读取）**：不修改/attach 运行进程时无法读取其
`past_key_values` 对象。实际模型 CPU 探针显示 `Qwen3_5DynamicCache` 的创建与复用；
8100 服务使用同一 `model.generate` 路径，流式行为与 Cache ON 一致。
报告不把 CPU 对象冒充成 8100 进程内的直接观测。

---

## 3. A/B 实验（Phase C）

### 3.1 实际模型 CPU A/B

| 指标 | `use_cache=True` | `use_cache=False` | 变化 |
|---|---:|---:|---:|
| 输出 tokens | 4 | 4 | 相同前缀 |
| 总生成时间（CPU） | 2.889 s | 7.892 s | OFF 约 2.7× |
| decode forward 1 | 0.391 s | 1.592 s | OFF 约 4.1× |
| decode forward 2 | 0.372 s | 2.193 s | OFF 约 5.9× |
| decode forward 3 | 0.371 s | 2.324 s | OFF 约 6.3× |
| cache 对象 | `Qwen3_5DynamicCache` | 无 | — |
| decode 输入长度 | 1 | 8/9/10 | — |

### 3.2 8100 GPU 服务 A/B

**UNAVAILABLE**，原因：

1. `ChatRequest` 没有 `use_cache` 字段；服务 `_do_generate` 也没有请求级开关；
   不能把任意客户端可控的 Cache 开关暴露到 API。
2. 任务约束不允许擅自重启正在使用的 8100 服务；重启会中断当前服务。
3. GPU0/1 空闲 8.9/10.2 GB，完整模型权重约 19.6 GB；
   第二个完整 GPU 实例无法安全容纳，未启动。
4. 因此没有服务级 GPU ON/OFF 性能数据；CPU A/B 已明确标注为非 GPU。

### 3.3 显存

- 服务 GPU 基线：GPU0 15.1 GB used / 8.9 GB free；GPU1 13.8 GB used / 10.2 GB free。
- Cache ON/OFF 的 GPU 显存差：**UNAVAILABLE**（无服务级切换；Cache 约几 MB 到
  几十 MB，低于采样噪声）。
- CPU 探针不占 GPU，实测 RSS 约 16.5 GB，未影响服务 GPU。

### 3.4 多模态 CPU 探针失败（保留）

使用本地模型副本对真实图像做 `use_cache=True/False` 时，
`processor` 生成 `attention_mask` 长度 1056，而 `mm_token_type_ids` 为 1055，
触发 `get_rope_index` 的 `IndexError`。服务自身多模态请求正常，说明这是
**本地副本/processor 输入路径的限制**，不是 8100 服务故障。该失败保留在
`cpu/cpu_multimodal_error.log`，没有伪造多模态 CPU 结果。

---

## 4. 输出一致性与安全

### 4.1 真实服务输出

- 4 个短请求（image/text 各 2）输出原文：
  `A: 占用\nB: 空闲\nSelected: B`
- 与已保存的 CAP-11A `round_00_v1` 原始输出**逐字符一致**。
- `parse_binding_decision` 解析：A=occupied，B=vacant，Selected=B。
- 图像与纯文本在诊断设置下给出相同决策；没有出现 OCCUPIED→VACANT 或
  UNKNOWN→VACANT 的变化。

### 4.2 安全边界

- 本任务没有运行 CARLA、没有 Kernel 请求、没有车辆运动、没有授权动作。
- 模型输出只用于诊断；即使解析失败也不会触发执行。
- 未修改 Agent-Kernel Session/Authorization，未修改服务 API，未修改模型权重、
  dtype、temperature、enable_thinking 或 vLLM/依赖。

### 4.3 输出边界

CPU `use_cache` true/false 只比较了 4-token 截断前缀，不能代表完整决策一致；
真实服务短请求的输出一致性更强，但只有 2 个输入、2 次重复。

---

## 5. 结论与建议

### 5.1 当前配置

- **保持当前服务配置。** 实际运行时已经在使用 Decode Cache；
  不需要为了 Cache 重新启动服务。
- 静态配置 `generation_config.use_cache=None` / `llm_config.use_cache=false`
  与实际 forward `use_cache=True` 不一致，建议在未来的授权维护窗口显式设置
  `use_cache=true` 或 `_do_generate(..., use_cache=True)`，仅为可读性和防止
  Transformers 版本变化导致隐式行为改变；本任务**未实施**。

### 5.2 实际收益

- 当前服务：**额外启用缓存收益 0**（已经开启）。
- 关闭缓存的 GPU 代价：**未测量**。CPU 实际模型显示关闭后明显变慢
  （4-token 总时长 2.7×，decode forward 4–6×），但不能作为 GPU 数字。
- 端到端 19 tok/s / 79.1% 模型占比的结论仍来自 CAP-11A；本任务没有改变生成策略。

### 5.3 后续

1. 若必须得到 8100 GPU 的严格 ON/OFF，需要一次经授权的服务维护窗口：
   在 `server.py` 内增加**仅本机诊断**的受控开关，或临时重启一个带
   `use_cache=False` 的受控实例；不得把客户端可控开关暴露到公网 API。
2. 多模态 CPU 对照可在修复本地 processor/`mm_token_type_ids` 长度问题后重跑；
   当前不作为结论依据。
3. 本任务不涉及跨请求 Prefix Cache；单次 `generate` 内 Cache ON 不代表
   GOAL/BINDING/APPROACH 请求之间命中前缀缓存。

---

## 6. P0 / P1 验收与等级

### P0

- [x] 检查 Git 和运行环境。
- [x] 找到 8100 服务的真实模型加载和生成调用链。
- [x] 确认实际生效的 `use_cache`：运行时 True（CPU 实际模型逐 forward）；
      静态配置 None/False 已分别记录。
- [x] 确认真实 Cache 对象/架构缓存状态：`Qwen3_5DynamicCache`；
      8100 进程内直接对象读取为 UNAVAILABLE。
- [x] 确认 Cache 在同一次生成多个 decode step 中复用：
      cache seq len 7→8→9→10，decode 输入长度 1。
- [x] 确认不存在每步重复处理完整历史：cache ON 输入 1；OFF 对照输入 7→8→9→10。
- [x] 真实多模态请求的 Cache ON/OFF：**服务端 UNAVAILABLE**，原因已明确；
      实际模型 CPU 文本 ON/OFF 已完成；多模态 CPU 因本地 processor 长度错误失败并保留。
- [x] 输出 Cache ON/OFF 的真实性能测量：CPU 实际模型实测；GPU 服务未测，未冒充。
- [x] 检查输出完整性与关键决策一致性：服务短请求逐字符匹配历史；解析一致。
- [x] 检查显存与稳定性：GPU 基线记录；Cache 显存差 UNAVAILABLE；
      CPU 探针未影响服务；服务未重启。
- [x] 未破坏模型服务 API。
- [x] 未改变 Agent-Kernel Session/Authorization 边界。

### P1

- [x] 短/中/长真实服务流式请求：短真实 binding、长诊断图像/文本。
- [ ] 每类多组严格 ON/OFF 配对：服务端受限，未完成。
- [x] 初步拆分首 chunk（prefill/vision）与后续 chunk（decode）；chunk≠token 的限制已说明。
- [ ] Cache GPU 显存影响：UNAVAILABLE。
- [x] 根因分析：运行时 Cache 已开启，无需修复。
- [ ] 新增回归测试：本任务没有修改服务/仓库代码，未新增测试；避免无关改动。
- [x] 为后续 Prefix Cache 研究提供现状：当前只验证 intra-request，不涉及跨请求。

### 最终等级

**PARTIAL**。

Cache 状态和实际运行时复用已经得到明确验证，核心答案是“当前服务已启用，
无需修复”；但 8100 GPU 服务自身的严格 ON/OFF 与进程内 Cache 对象读取受
接口/资源限制未完成，多模态 CPU 对照也因本地 processor 长度错误失败。
不使用 CPU 数字代替 GPU 服务性能，也不把“配置文件看起来是 false/None”
误报为 Cache 关闭。

---

## 7. 证据索引

根目录：`docs/evidence/vln-avp-cap-11a-post-01a/`

| 路径 | 内容 |
|---|---|
| `environment/service.json` | PID、exe、cwd、env、health/models/metrics、GPU、版本 |
| `static/model_file_hashes.json` | 本地模型 config/code 文件 SHA-256、大小、mtime |
| `static/config_excerpt.json` | generation_config、llm_config.use_cache、顶层 use_cache |
| `static/server_generate_snippet.txt` | `_do_generate` 生成调用片段 |
| `static/modeling_cache_snippet.txt` | 自定义 Cache / prepare_inputs 片段 |
| `cpu/cpu_probe.json` | 实际模型 CPU 的 none/true/false forward/cache 证据 |
| `cpu/cpu_multimodal_error.log` | 多模态 CPU 探针失败原始错误 |
| `stream/stream_samples.jsonl` | 4 个真实服务短请求的逐 chunk 时间与输出 |
| `stream/long_samples.jsonl` | 真实图像/文本长输出的逐 chunk 时间 |
| `stream/stream_summary.json` | 流式汇总 |
| `output_consistency.json` | 服务输出与历史原文/解析一致性 |
| `git/` | branch/HEAD/status；本任务未 commit/push |

复现命令：

```bash
# 真实服务流式行为（不重启、不切换 cache）
/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python \
  docs/evidence/vln-avp-cap-11a-post-01a/tools/probe_stream_cache.py

# 实际模型 CPU 功能探针（不使用 GPU）
CUDA_VISIBLE_DEVICES="" /home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python \
  docs/evidence/vln-avp-cap-11a-post-01a/tools/cpu_cache_probe.py
```
