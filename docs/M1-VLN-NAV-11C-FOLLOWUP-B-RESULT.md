# M1-VLN-NAV-11C-FOLLOWUP-B-RESULT

Task: 使用 EXIT-AHEAD 已认证图像，执行一次受控的真实 ZDTaichu 两轮导航闭环实验。

**Final status: `TWO_ROUND_LOOP_COMPLETED`**

## 1. 授权与预算

- 负责人已明确授权：最多 **2 次**真实 ZDTaichu POST；第一轮成功后才允许第二轮；
  任一轮失败立即停止，不追加请求。
- 实际 POST：**2 次**。
- POST 账本：
  ```json
  {"attempt":1,"phase":"closed_loop","call_index":0}
  {"attempt":2,"phase":"closed_loop","call_index":1}
  ```
- 没有单轮探针，没有第三次请求，没有失败重试。

## 2. 执行前核验

| 项目 | 结果 |
|---|---|
| 工作区 | `/home/gaosong/Agentic_Program/VLN-AVP`，`main`，HEAD `c25f28e077a4e7d522d64e9ca0fd6c44bda21063` |
| 图像 | `images/9a6908511ef1211af2ae8483c103bb63.png`；SHA-256 `07e1c631aa9a6a5f2c070b32fc096a2023b0b5034fd64dd167414b6ebed14505` |
| 提示词 | `build_nav_prompt(Variant.TARGET_DIRECTION, target="出口", target_kind="目标标识", require_identity=True)`；934 字符；SHA-256 `3f2746e607cd9595ed95fc77f2b30a45b5dea20a9c85bf5591c8709e503949cd` |
| Host | `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`；SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c` |
| 服务健康 | `/health` 返回 `status=ok`、`model=ZDTaichu5.0-9B`、`device=cuda:0`、`dtype=torch.bfloat16` |
| 真实模型门控 | 运行命令中显式设置 `VLN_ZDTAICHU_NAV_11C=1`；未启用 NAV-09/NAV-10 旧门控 |

执行命令：

```bash
VLN_ZDTAICHU_NAV_11C=1 \
VLN_ZDTAICHU_NAV_11C_PHASE=closed_loop \
VLN_ZDTAICHU_NAV_11C_SCENE=exit_ahead \
VLN_ZDTAICHU_NAV_11C_OUT=/tmp/vln-m1-nav-11c-followup-b-20261017T145906/evidence.jsonl \
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
python -m pytest tests/integration/test_vln_nav_11c.py -q -s
```

测试结果：**1 passed**，14.86 秒，exit 0。

## 3. 第一轮：真实模型、NAV-09、Host

- 真实 POST #1；图像 wire SHA 与 EXIT-AHEAD 文件一致；`authorization_header_present=false`。
- 请求文本等于固定 prompt（`text_is_prompt=true`），不含历史反馈段。
- 原始模型输出：343 字符，SHA-256
  `75a265d7e357a743d3e05275e41aa0f649ad86e531c9f1aaf6e7c716d0674a37`。
- NAV-09 结果：
  - `Target: 出口`
  - `Identified as: 出口`
  - `Visible: 是`
  - `Relative position: AHEAD`
  - `Next direction: STRAIGHT`
  - 解析、身份匹配、验证均通过。
- `AgentIntent`：
  - `intent_id=nav11c-intent-0`
  - `target={"x":12.5,"y":-4.0,"heading":0.25}`
- 真实 Host Response：
  - `request_id=nav11c-req-0`
  - `host_kind=kernel`
  - `accepted=true`
  - `submission_status=completed`
  - `observation_status=success`
  - `execution_status=completed`
  - `ok=true`
  - Stub `status=stub_completed`、`execution_mode=simulation`
  - Stub `intent_id=nav11c-intent-0`，target 与 intent 一致
- 关联：`request_id_matches=true`、`stub_intent_id_matches=true`、
  `stub_target_matches=true`。

第一轮成功，满足进入第二轮的条件。

## 4. 第二轮：真实反馈驱动的模型与 Host

- 真实 POST #2；图像仍为 EXIT-AHEAD，wire SHA 与文件一致。
- 请求文本以原 prompt 开头，包含 `FEEDBACK_SECTION_HEADER`，反馈位于当前指令之后。
- 第一轮真实 Response 经 `ResponseFeedbackEncoder` 编码后的反馈文本，与第二轮请求中
  实际包含的反馈**逐字相等**：
  - `feedback_matches_round_2_request=true`
  - 反馈包含 `request_id=nav11c-req-0`、`host_kind=kernel`、`ok=true` 和第一轮
    Stub output。
- 第二轮原始模型输出：138 字符，SHA-256
  `92493da85a5059102e69239795609efd7eb42734b35dabdfa40171ffa933574d`：
  ```text
  Target: 出口
  Identified as: 出口
  Visible: 是
  Relative position: AHEAD
  Next direction: STRAIGHT
  Evidence: 在画面远处正前方通道上方悬挂着蓝色圆形标识，上面清晰可见“出口”字样及箭头。
  ```
- NAV-09 结果：解析、身份匹配、方向/位置一致性均通过。
- 第二轮 `AgentIntent`：
  - `intent_id=nav11c-intent-1`
  - `target={"x":12.5,"y":-4.0,"heading":0.25}`
- 第二轮真实 Host Response：
  - `request_id=nav11c-req-1`
  - `host_kind=kernel`
  - `accepted=true`
  - `submission_status=completed`
  - `observation_status=success`
  - `execution_status=completed`
  - `ok=true`
  - Stub `status=stub_completed`、`execution_mode=simulation`
  - Stub `intent_id=nav11c-intent-1`，target 与 intent 一致
- 关联：`request_id_matches=true`、`stub_intent_id_matches=true`、
  `stub_target_matches=true`。

## 5. 控制流结果

- 两轮均真实调用模型：`model_calls=2`。
- 两轮均进入真实 Host：`host_builds=2`。
- `stop_reason=max-rounds`：`max_rounds=2` 正常耗尽，是预期停止，不是失败。
- 没有第三轮模型调用，没有第三次 Host 请求，没有重试。

## 6. 证据文件

证据目录：

`/tmp/vln-m1-nav-11c-followup-b-20261017T145906/`

- `00_baseline.txt`：工作区、图像、Host、prompt、health、门控状态
- `01_closed_loop.log`：真实两轮测试输出与退出码
- `evidence.jsonl`：两轮请求文本、wire 图像哈希、原始模型输出、NAV-09 结果、
  AgentIntent、request/response、反馈匹配
- `post_ledger.jsonl`：2 条真实 POST 记录
- 耐久原始证据副本：`docs/M1-VLN-NAV-11C-FOLLOWUP-B-RAW.jsonl`

证据只记录 `authorization_header_present` 布尔值，没有记录 Authorization 值、API key
或完整 base64 图像；图像通过文件 SHA 与 wire SHA 关联。

## 7. 真实性与边界

| 层级 | 本次结果 |
|---|---|
| 真实 ZDTaichu 推理 | **是**，2 次真实 POST |
| 真实图像输入 | **是**，两次 wire image 均与 EXIT-AHEAD 文件一致 |
| NAV-09 | **是**，两轮均使用生产解析/验证/身份匹配 |
| 真实 Host / Agent-Kernel | **是**，两轮均 `host_kind=kernel`、`execution_status=completed` |
| `parking.move` Stub | **是**，两轮 `stub_completed` |
| 真实车辆运动 | **否**，Stub 只回显 target；本实验不证明车辆移动或真实泊车 |
| 一般模型可靠性 | **未证明**，只有一个 EXIT-AHEAD 两轮样本 |

- 未修改提示词、NAV-09、AgentIntent、IPC、Host 或 Stub 契约。
- 未修改生产代码；复用了既有 NAV-11C 门控测试。
- 未重建 Host，未下载/安装，未启动/停止/重配模型服务，未提交/推送。
- Agent-Kernel / `runtime_host/` 未修改。

## 8. 实验结论

**本次 EXIT-AHEAD 两轮软件闭环完成**：

真实 EXIT-AHEAD 图像
→ 真实 ZDTaichu 第一轮推理
→ NAV-09（`Identified as: 出口`、`AHEAD/STRAIGHT`）
→ 真实 Host/Agent-Kernel `parking.move` Stub
→ 第一轮真实 Response
→ 既有 `ResponseFeedbackEncoder` 反馈
→ 第二轮真实 ZDTaichu 请求（反馈逐字匹配）
→ NAV-09（`Identified as: 出口`、`AHEAD/STRAIGHT`）
→ 第二轮真实 Host/Agent-Kernel `parking.move` Stub
→ 第二轮真实 Response。

该结果支持“在本次固定条件下，真实模型可以在第二轮保持目标身份并完成两轮软件执行链”，
但**不支持**一般化的视觉可靠性结论，也不能与 EXIT-LEFT 的失败做因果归因。
两轮均为 Stub 模拟执行，不代表真实车辆运动。

## 9. 建议的下一项最小任务

在获得新的明确授权后，建议用**同一 EXIT-AHEAD、同一提示词、同一 Host/契约**再重复一次
最多 2 次 POST 的两轮实验，以评估该结果的可重复性；不要修改提示词、NAV-09 或 Host。
如果重复实验稳定，再考虑扩大到已认证场景矩阵。不要将本次单样本结果升级为生产安全或
车辆运动认证。
