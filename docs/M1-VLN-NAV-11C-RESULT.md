# M1-VLN-NAV-11C-RESULT

Task: 经授权的真实 ZDTaichu5.0-9B 单轮探针与两轮导航闭环验证。

**Final status: `PARTIAL`**

## 1. 执行摘要

- 单轮探针：**成功**。1 次真实模型 POST，输出通过 NAV-09，经真实
  Agent-Kernel / `kernel_host` 执行，获得真实 `parking.move` Stub Response。
- 两轮闭环：**未完成**。共 2 次真实模型 POST；第一轮完整成功，第二轮真实请求
  确实包含第一轮真实 Response 的编码反馈，但第二轮模型输出
  `Identified as: EXIT`，而请求目标是 `出口`；NAV-09 既有身份校验拒绝
  （`TargetIdentityMismatchError`），第二轮未进入 Host。
- 真实模型 POST 总计：**3 次**（预算 4 次，剩余 1 次未使用；闭环失败后按授权
  规则不再追加请求）。
- 未修改提示词、NAV-09/NAV-10 契约、生产代码或 Host；没有重试、没有伪造输出。

## 2. 实际命令与结果

证据目录：

`/tmp/vln-m1-nav-11c-20261017T141428/`

| 命令 | 实际结果 |
|---|---|
| `python -m pytest tests/vln/test_visual_loop_inputs.py tests/vln/test_nav_execution.py -q` | **61 passed**，exit 0 |
| `python -m pytest tests/integration/test_vln_nav_11c.py -q`（门控关闭） | **1 skipped**，无真实 POST |
| 单轮 probe（`VLN_ZDTAICHU_NAV_11C=1`，phase=`probe`） | **1 passed**，真实 POST 1 次 |
| 两轮 closed_loop（同门控，phase=`closed_loop`） | **1 failed**（验收断言 `factory.calls == 2`）；真实 POST 2 次，仅有 1 次 Host 执行 |

两轮命令实际使用：

```bash
VLN_ZDTAICHU_NAV_11C=1 \
VLN_ZDTAICHU_NAV_11C_PHASE=probe \
VLN_ZDTAICHU_NAV_11C_SCENE=exit_left \
VLN_ZDTAICHU_NAV_11C_OUT=/tmp/vln-m1-nav-11c-20261017T141428/evidence.jsonl \
VLN_KERNEL_HOST_EXE=/home/gaosong/Agentic_Program/m1-04b-build/kernel_host \
python -m pytest tests/integration/test_vln_nav_11c.py -q -s
```

`closed_loop` 使用同一命令，仅将 phase 改为 `closed_loop`。

## 3. 全局 POST 账本

`/tmp/vln-m1-nav-11c-20261017T141428/post_ledger.jsonl`：

```json
{"attempt":1,"phase":"probe","call_index":0}
{"attempt":2,"phase":"closed_loop","call_index":0}
{"attempt":3,"phase":"closed_loop","call_index":1}
```

- 总计 **3/4**；没有超预算。
- 每次尝试在真正 `_OPENER.open` 之前写入账本，因此超时/错误也会计入。
- 闭环失败后没有追加第 4 次请求。

## 4. 单轮探针结果（成功）

- 图像：`images/17931c01d3fda4038c76944a334b3aef.png`
  - SHA-256 `da9f92932ae401ae16dda1e262379cf34bc324cf13da5e5d15aac5f123420eba`
- 指令：现有 `build_nav_prompt(Variant.TARGET_DIRECTION, target="出口",
  target_kind="目标标识", require_identity=True)`
  - 934 字符
  - SHA-256 `3f2746e607cd9595ed95fc77f2b30a45b5dea20a9c85bf5591c8709e503949cd`
- Host：
  `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host`
  - SHA-256 `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c`
- 真实模型 POST：1 次；图像 wire SHA 与文件一致；
  `authorization_header_present=false`。
- 原始模型输出：384 字符，SHA-256
  `c1c8b24f9fc6a2aec52148907345c5fd497cc14766d534e3d6995339302f140a`
  - `Identified as: 出口 EXIT`，`Visible: 是`，`Relative position: LEFT`，
    `Next direction: LEFT`
- NAV-09：解析/验证通过，intent
  `{"contract_version":"1","intent_id":"nav11c-probe-intent","action":"parking.move",
  "target":{"x":12.5,"y":-4.0,"heading":1.8207963267948966}}`
- Host：`request_id=nav11c-probe-req`，`host_kind=kernel`，
  `submission_status=completed`，`observation_status=success`，
  `execution_status=completed`，`ok=true`，Stub `status=stub_completed`。
- 关联：`request_id_matches=true`、`stub_intent_id_matches=true`、
  `stub_target_matches=true`。

## 5. 两轮闭环结果（未完成）

### 第一轮

- 真实模型 POST #2；第一轮请求文本等于原样 prompt，图像 wire 校验通过。
- 原始输出与探针一致（384 字符，SHA
  `c1c8b24f9fc6a2aec52148907345c5fd497cc14766d534e3d6995339302f140a`）。
- NAV-09 通过；intent_id `nav11c-intent-0`，request_id `nav11c-req-0`。
- 真实 Host Response：
  - `host_kind=kernel`
  - `submission_status=completed`
  - `observation_status=success`
  - `execution_status=completed`
  - `ok=true`
  - Stub `intent_id=nav11c-intent-0`，`status=stub_completed`

### 第二轮

- 真实模型 POST #3。
- 请求文本以原样 prompt 开头；包含
  `FEEDBACK_SECTION_HEADER`；包含第一轮真实 Response 经
  `ResponseFeedbackEncoder` 生成的完整反馈。
- 验证结果：`feedback_matches_round_2_request=true`（反馈文本与第一轮 Response
  的编码逐字一致）。
- 第二轮原始输出：131 字符，SHA-256
  `c3855b14fd521f799ad655940c23b5112acadc3af4fb1966ef4067df81784ffb`：

  ```text
  Target: 出口
  Identified as: EXIT
  Visible: 是
  Relative position: LEFT
  Next direction: LEFT
  Evidence: 画面左侧立柱上方可见蓝色“出口 EXIT”标识，指示出口在左侧方向。
  ```

- NAV-09 解析成功，但身份校验失败：
  - 请求目标：`出口`
  - 模型声明读取：`EXIT`
  - `identity_matches_requested=false`
  - `TargetIdentityMismatchError: the model reports reading 'EXIT', which is not
    the requested target '出口'`
- 因此循环停止原因：`invalid-output`；`host_builds=1`；
  `responses=1`；第二轮没有进入 Host，也没有伪造第二轮 Response。

**结论**：第二轮真实模型请求确实收到了第一轮真实 Response 的反馈，但第二轮
模型输出未通过既有 NAV-09 身份契约，所以没有形成两轮 Host 执行闭环。该失败符合
既有失败关闭语义。

> 证据记录中的 closed_loop `status` 字段是测试进程返回标记；本轮验收以
> `stop_reason=invalid-output`、`host_builds=1`、`responses=1` 和
> `06_failure_analysis.json` 为准，不能解读为两轮成功。

## 6. 证据文件

- 基线/健康/路径：
  `/tmp/vln-m1-nav-11c-20261017T141428/00_baseline.txt`
- 单轮测试日志：
  `/tmp/vln-m1-nav-11c-20261017T141428/01_probe.log`
- 两轮测试日志：
  `/tmp/vln-m1-nav-11c-20261017T141428/02_closed_loop.log`
- 完整证据 JSONL（含两轮请求文本、wire 图像哈希、模型原始输出、意图、
  request/response、反馈匹配）：
  `/tmp/vln-m1-nav-11c-20261017T141428/evidence.jsonl`
- POST 账本：
  `/tmp/vln-m1-nav-11c-20261017T141428/post_ledger.jsonl`
- NAV-09 失败分析：
  `/tmp/vln-m1-nav-11c-20261017T141428/06_failure_analysis.json`
- 耐久原始证据副本：
  `docs/M1-VLN-NAV-11C-RAW.jsonl`
- 耐久失败分析副本：
  `docs/M1-VLN-NAV-11C-FAILURE-ANALYSIS.json`

证据中只记录 `authorization_header_present` 布尔值，没有记录 Authorization 值、
API key 或完整 base64 图像；图像通过文件 SHA/wire SHA 关联。

## 7. 分层边界

| 层级 | 本次证据 |
|---|---|
| 真实 ZDTaichu 模型推理 | **是**，3 次真实 POST；不是 Mock/缓存 |
| 真实图像输入 | **是**，wire image SHA 与文件一致 |
| NAV-09 三层 | **是**，使用生产解析/验证/适配 |
| 真实 Host / Agent-Kernel | **第一轮是**；第二轮未执行 |
| `parking.move` Stub | **第一轮是**；Stub 回显不等于车辆运动 |
| 测试替身 | 无模型/图像替身用于真实 POST；测试只使用现有真实入口 |

## 8. 未完成事项与限制

1. 两轮闭环未完成：第二轮真实输出未通过 NAV-09 身份校验，因此没有第二次
   Host 执行。
2. 未修改提示词或 NAV-09 规则来“修复”模型输出；没有手写/修复第二轮 raw 文本。
3. 未执行替代闭环；按授权规则，闭环失败后不再追加真实请求。
4. 真实模型在带反馈的第二轮把 `Identified as` 写为 `EXIT` 而非请求的 `出口`；
   这是本轮观察到的模型行为，不是输入链路伪造。
5. 单轮、两轮都使用同一张 IMG-01 和同一原样提示词；没有验证 EXIT/AHEAD 的
   两轮行为（替代图像仅用于探针失败时的授权备选，本次探针成功故未使用）。
6. 仍使用显式 `SIMULATED_TEST_POSE`；Stub 回显不代表车辆运动或真实泊车。
7. 未重建 Host、未下载/安装、未启动/停止/重配模型服务、未提交/推送。

## 9. 下一步最小建议

- 若要继续 NAV-11C 两轮验证，需要新的、明确的真实推理授权；建议先针对
  “反馈导致模型把身份写成 `EXIT` 而非 `出口`”做一次**不修改契约**的诊断。
- 可考虑的授权方案（按优先级，不在本任务执行）：
  1. 用 EXIT/AHEAD 已认证图像做一次新的两轮闭环，观察该身份偏移是否为场景/反馈
     特定行为；仍需不超过授权预算，且失败后不追加。
  2. 评估反馈文本的位置/措辞是否影响模型对 `Identified as` 的读取；任何提示词
     变更必须先由负责人批准，不能在本任务中自行修改。
  3. 保持 NAV-09 严格身份校验；不要通过放宽校验或改写输出来制造闭环成功。
- 在任何进一步真实运行前，重新核对服务健康、Host 哈希、POST 账本和新的授权预算。

## 10. 最终裁决

**`PARTIAL`**

单轮真实模型 → NAV-09 → 真实 Host/Stub 链路成功；两轮真实模型请求也已实际发生，
且第一轮真实 Response 的反馈确实进入第二轮请求，但第二轮模型输出被既有 NAV-09
身份校验拒绝，未形成第二轮 Host 执行闭环。因此不满足 `ACCEPTED` 的两轮闭环条件。
