# M1-VLN-NAV-13A-1-RESULT

Task: 真实 ZDTaichu5.0-9B 单轮导航验证（NAV-13A-1-EXEC-R1）。

**Final status: `ACCEPTED_WITH_NOTES`**

## 1. 授权与范围

负责人明确授权：

- 停止并重启模型服务，使其仅监听 `127.0.0.1:8100`，允许中断 `10.64.29.182` 的访问；
- 隔离验证通过后，发送 **1 次**真实模型 POST；
- 保持现有六字段文本结论块，不改 JSON、prompt、解析器或验证契约。

本次未发送第二次 POST，未执行多轮闭环，未连接真实车辆或真实执行器。

## 2. 现场基线

| 项目 | 实测 |
|---|---|
| 仓库 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| 分支 / HEAD | `main` / `c25f28e077a4e7d522d64e9ca0fd6c44bda21063` |
| 工作区（实验前） | 6 个 tracked 修改；118 个未跟踪条目（实际 133 个文件） |
| 场景 | `exit_ahead` |
| 图像 | `images/9a6908511ef1211af2ae8483c103bb63.png` |
| 图像 SHA-256 | `07e1c631aa9a6a5f2c070b32fc096a2023b0b5034fd64dd167414b6ebed14505` |
| Host | `/home/gaosong/Agentic_Program/m1-04b-build/kernel_host` |
| Host SHA-256 | `c12362804087ce65c2c7e0b9d8b54981ed9b766427c33fc7cde0cfadef3a754c` |
| prompt | 1104 字符 |
| prompt SHA-256 | `a2803c598348bed21a57da0e7efca5362867274caaee957c1517ff855d28b6d4` |
| 模型目录 | `/home/gaosong/models/ZDTaichu5.0-9B`，21 个文件，约 19GB |
| 环境 | `vln-zdtaichu`，Python `3.13.16`，torch `2.10.0+cu129`，transformers `5.3.0` |
| GPU | 2× RTX 4090 24GB |

prompt 构造参数：

```text
build_nav_prompt(
  Variant.TARGET_DIRECTION,
  target="出口",
  target_kind="目标标识",
  require_identity=True,
  require_evidence=True,
)
```

完整 prompt 文本保存在 `evidence.jsonl` 的 `calls[0].text_part`；其 SHA-256 与上表一致。

## 3. 服务隔离

实验前：

- 旧进程 PID `3910404`，监听 `0.0.0.0:8100`；
- health `200`；
- 历史日志中存在来自非回环地址 `10.64.29.182` 的 23 次 POST。

停止与重启：

- `2026-10-17T18:14:14+08:00` 执行既有 `stop.sh`；
- 旧 PID `3910404` 已退出，8100 端口无监听；
- `2026-10-17T18:14:24+08:00` 使用 `HOST=127.0.0.1 start.sh` 启动；
- 新 PID `324275`，cwd `/home/gaosong/taichu_server`；
- `18:14:38` 日志出现 `Model ready. device=cuda:0`；
- health 在第 8 次轮询成功（约 16 秒）。

隔离验证：

| 检查 | 结果 |
|---|---|
| `ss -ltnp` | 仅 `127.0.0.1:8100` |
| `0.0.0.0:8100` / `[::]:8100` | 无 |
| 旧 PID `3910404` | 不存在 |
| `http://127.0.0.1:8100/health` | HTTP 200 |
| `http://10.95.177.93:8100/health` | curl exit 7，连接失败 |
| 运行后再次检查 | 仍仅 `127.0.0.1:8100` |

## 4. 单次请求与真实模型推理

Harness：

```text
tests/integration/test_vln_nav_11c.py::test_nav11c_authorized_run
phase=probe
```

请求计数机制：

- `_MAX_POSTS = 4` 是兜底上限；
- `_PostLedger` 在每次 POST 尝试前写 ledger；
- `probe` 断言 `len(calls) == 1` 且 `factory.calls == 1`；
- 本次实际 ledger 恰好 1 行。

真实请求：

| 项目 | 实测 |
|---|---|
| endpoint | `http://127.0.0.1:8100/v1/chat/completions` |
| temperature | `0.0` |
| max_new_tokens | `400` |
| enable_thinking | `false` |
| timeout | `180s` |
| Authorization header | 未出现（`authorization_header_present=false`） |
| request body SHA-256 | `04b4fd76430688e3d1b6266716141c7b79d3b35db63df41b5d5a258516caa9c1` |
| request body chars | `1,988,223` |
| image wire SHA-256 | `07e1c631aa9a6a5f2c070b32fc096a2023b0b5034fd64dd167414b6ebed14505` |
| wire image matches file | `true` |
| text equals prompt | `true` |
| feedback section present | `false` |
| response body SHA-256 | `b77f7be7fab55f6a789e354a13e8ac2007c2a1ee7d55d6da4eeaf384a4b815e2` |
| usage | prompt 2906 / completion 223 / total 3129 |
| POST count | **1** |
| pytest | **1 passed in 12.57s**，exit 0 |

服务日志在重启后新增的切片中恰好出现 1 条：

```text
INFO:     127.0.0.1:43304 - "POST /v1/chat/completions HTTP/1.1" 200 OK
```

## 5. 模型原始输出

```text
第一步 观察：画面中可见多根白色立柱，立柱上标有橙色“C”字样；地面有白色车位编号如“36”“37”“38”；地面有白色方向箭头（直行、左转、右转）；地面有黄黑相间的减速带；远处有蓝色圆形“出口”标识；通道结构清晰，中间为双向车道，两侧为停车区域；可见挡车器和护栏。

第二步 查找目标：画面中确实出现了“出口”标识，位于远处通道上方，蓝色圆形背景上有白色“出口”字样和箭头。

第三步 判断相对方位：以当前视角看，出口位于画面的前方。

第四步 给出下一步离散导航方向：从前方通道直行可接近出口，因此选择 STRAIGHT。

第五步 输出结论块：
Target: 出口
Identified as: 出口
Visible: 是
Relative position: AHEAD
Next direction: STRAIGHT
Evidence: 远处通道上方可见蓝色圆形“出口”标识，位于画面正前方。
```

原始输出 403 字符，完整副本：`/tmp/vln-nav-13a-1-r1-20261017T181400/12_model_output.txt`。

## 6. 六字段解析与验证

| 字段 | 解析结果 |
|---|---|
| Target | `出口` |
| Identified as | `出口` |
| Visible | `是` |
| Relative position | `AHEAD` |
| Next direction | `STRAIGHT` |
| Evidence | `远处通道上方可见蓝色圆形“出口”标识，位于画面正前方。` |

验证结果：

- `parse_visual_decision()` 解析成功；
- `verify_visual_decision(expected_identity="出口")` 通过；
- 身份整词匹配通过；
- Target 回显与请求目标一致；
- Evidence 非空且未被判定为“证据不足”；
- 位置/方向一致：`AHEAD → STRAIGHT`；
- `decision.refused == null`。

本次使用现有六字段文本契约，**不是** JSON 契约；未修改解析器、prompt、身份或 Evidence 验证。

## 7. Agent-Kernel Stub 执行

由现有 `run_visual_parking_intent` → `execute_visual_decision` 路径执行：

| 项目 | 实测 |
|---|---|
| capability | `parking.move` |
| intent_id | `nav11c-probe-intent` |
| request_id | `nav11c-probe-req` |
| target | `{"x":12.5,"y":-4.0,"heading":0.25}`（显式模拟 pose） |
| host_kind | `kernel` |
| accepted | `true` |
| submission_status | `completed` |
| observation_status | `success` |
| execution_status | `completed` |
| ok | `true` |
| Stub status | `stub_completed` |
| execution_mode | `simulation` |
| Host builds | **1** |
| Stub responses | **1**（单个 `stub_completed` 响应） |
| correlation | `request_id_matches=true`、`stub_intent_id_matches=true`、`stub_target_matches=true` |

`stub_completed` 只表示模拟执行路径报告完成，不代表真实车辆移动、到达或泊车。

## 8. 测试

纯本地、无模型请求的测试：

| 命令 | 结果 |
|---|---|
| `pytest tests/integration/test_vln_nav_11c.py --collect-only -q` | 1 test collected |
| `pytest tests/vln/test_visual_decision.py tests/vln/test_nav_prompt.py -q` | 201 passed |
| `pytest tests/vln/test_visual_decision.py tests/vln/test_nav_prompt.py tests/vln/test_nav_execution.py tests/vln/test_visual_loop_inputs.py tests/vln/test_observation.py -q` | 290 passed |

后两组使用 `_FakeHost` / `_UntouchedHost` 或 fake model，不访问真实模型服务，不启动真实 Host。未运行 `test_kernel_host.py` 或其他会启动 Host 的集成测试。

## 9. 证据

证据目录：

```text
/tmp/vln-nav-13a-1-r1-20261017T181400/
```

关键文件与 SHA-256：

| 文件 | SHA-256 |
|---|---|
| `00_baseline.txt` | `f940fe9653342f824ee8aff67461356e848e6cedfb4fd0c0fc996e723a987228` |
| `01_stop.txt` | `94384e497c629b6d957511b10ce0c5f3ffc76b8ecd94ec75e8997b46c2b01327` |
| `02_start.txt` | `fdfc5ecc65e00ae716504b8a79dd1005c0f890af48eba71bdd9885e2247f1776` |
| `03_isolation.txt` | `c9d5f235172b0ce7dc318a484af29a4625249208089b9b04e2337365bceae459` |
| `04_precheck.log` | `f8908299f2d2a5519164ac4053a57fde94f362114f8d9a1039207c09dee6d3a7` |
| `05_run_meta.txt` | `4c07a83c65dca850193ef426107fd4af83e449e67662281afcdf926082b6e6ab` |
| `06_run.log` | `6332927223dec28dc16ff2aae8ad3be7cc946ba4f88b8cea1fe1e6dfa457399f` |
| `07_exit_code.txt` | `a589fb135cc49e1dd1462a45e1394bfa71fa20ffca282d444ae7f7d857ad39a3` |
| `evidence.jsonl` | `f842e05b29675d9d21c4198da05b7ef18ff6f7f20f1aed008ede7edce62e51ff` |
| `post_ledger.jsonl` | `9b54e466e85a1946709702601081f72d2518d40af7a5fc581a58b7c01d532393` |
| `08_post_run.txt` | `b88855a374976f7c92db3b5f29e3f9ce1365e9677f911cce9e51baec440681f4` |
| `09_unit_tests.log` | `54248188747a154b1b0320a81023f68e71bcaaee252cb805d3acea0daf32942b` |
| `12_model_output.txt` | `339ac5e15bad94aa0965b29d4848f3448f8cda2fc92d389baed6e9f8758bbc09` |

`post_ledger.jsonl` 内容：

```json
{"attempt":1,"phase":"probe","call_index":0}
```

## 10. 限制与说明

1. 视觉输入是既有 CARLA 仿真停车库帧，不是真实世界照片。本实验证明真实模型对真实图像文件的推理与既有导航链，不证明真实世界视觉鲁棒性。
2. 这是单个 EXIT-AHEAD 样本，不支持一般化模型可靠性结论。
3. Host 是 Stub/Simulation，只回显 `parking.move` 目标，不代表车辆移动或泊车完成。
4. 当前导航链使用六字段文本结论块，不是 JSON；`parse_visual_decision()` 可能容忍部分 Markdown 装饰并忽略未知额外行。本任务未修改这些既有行为。
5. `_MAX_POSTS=4` 只是兜底上限；本次单次 POST 由 `probe` 断言和 ledger 实际约束，ledger 仅 1 行。
6. 服务当前保持仅监听 `127.0.0.1:8100`，PID `324275`。`10.64.29.182` 的访问已按授权中断；未尝试控制该地址上的机器。
7. 未验证多轮反馈闭环、新观测闭环、真实车辆或真实执行器。

## 11. 代码与仓库变更

- 未修改生产代码、测试、配置或既有文档。
- 未重建、替换或修改 Host。
- 未安装依赖、未下载模型、未访问模型仓库。
- 未提交、推送、重置或清理 Git 工作区。
- 本文件 `docs/M1-VLN-NAV-13A-1-RESULT.md` 是本次新增的结果报告；`/tmp/vln-nav-13a-1-r1-20261017T181400/` 是本次证据目录。
