# M1-VLN-NAV-13A-1-REVIEW — GLM-5.3 独立实施后评审

Task: NAV-13A-1-EXEC-R1（真实 ZDTaichu5.0-9B 单轮导航验证）独立评审。
评审对象：`docs/M1-VLN-NAV-13A-1-RESULT.md` + `/tmp/vln-nav-13a-1-r1-20261017T181400/`。

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

真实单次推理、六字段解析与验证、Agent-Kernel Stub 执行、服务隔离四大核心验收项均有直接且相互一致的证据。备注项为非阻断的证据完整性限制（见 §7/§10），不影响验收结论。DeepSeek 的 `ACCEPTED_WITH_NOTES` 裁决成立。

## 2. 评审范围与只读操作声明

- 只读读取结果报告、`/tmp/vln-nav-13a-1-r1-20261017T181400/` 全部 16 个文件、`taichu_server/server.log`、Git 状态、`ss`/`ps` 当前服务状态。
- 实际计算了全部 13 个证据文件的 SHA-256（非复制报告值）。
- 离线复跑了两项**纯本地**验证：六字段 `parse/verify`（对录制文本，不触服务）与 `test_visual_decision.py + test_nav_prompt.py` 单元集（无模型、无 Host）。
- 未发送任何 HTTP 请求（含 GET）；未执行/启动/停止 Host；未重启或访问模型服务；未修改任何既有文件；未提交/推送；未操作 sibling clone；未输出凭据。
- 本文件为本次新增评审报告（创建前已确认路径不存在）。

## 3. 逐项验收表

| 验收项 | 结果 | 关键证据 |
|---|---|---|
| A1 旧服务已停止 | 通过 | `01_stop.txt`：18:14:14 stop.sh，信号发给 3910404，随后 "no 8100 listener"，pidfile removed |
| A2 新服务仅监听 127.0.0.1:8100 | 通过 | `03_isolation.txt`：`ss` 仅 `127.0.0.1:8100`（PID 324275）、wildcard=none；uvicorn 自身日志 `running on http://127.0.0.1:8100` |
| A3 回环健康检查成功 | 通过 | loopback `/health` 200，Model ready 18:14:38 |
| A4 LAN 地址访问失败 | 通过 | `10.95.177.93:8100` → curl exit 7（连接拒绝） |
| A5/A6 实验后仍仅回环 | 通过 | `08_post_run.txt`（18:15:51）与 `10_final_state.txt`（18:16:17）均仅 `127.0.0.1:8100`；**本次评审实时 `ss` 复查仍仅回环，PID 324275** |
| B1 真实本机服务 | 通过 | endpoint `127.0.0.1:8100/v1/chat/completions`；重启后服务日志切片恰 1 条 POST |
| B2 使用指定图像内容 | 通过 | wire image SHA `07e1c631…` == 文件 SHA；request body 1,988,223 字符（含 base64 图像，非路径） |
| B3 使用指定 prompt | 通过 | `text_is_prompt=true`；我重算 `text_part` SHA == `a2803c59…`（1104 字符） |
| B4 响应来自本次真实请求 | 通过 | usage 2906/223/3129；响应 SHA 记录在案；服务日志同源端口 `43304` 与 evidence 一致 |
| B5 POST 恰 1 次 | 通过 | 三方独立一致：ledger 恰 1 行；evidence `calls=1`、`post_count_total=1`；服务日志重启后恰 1 条 POST |
| B6 证据相互对应 | 通过 | `05_run_meta` 记录运行前日志基线 590 行，运行后切片（591+）恰含 1 条 POST |
| B7 未混入历史请求 | 通过 | 重启后日志为全新切片；历史 POST 均在旧进程日志段 |
| C1-C5 六字段解析验证 | 通过 | 六字段齐全；**我离线复跑 `parse_visual_decision` + `verify_visual_decision(expected_identity="出口")` 成功**；`decision.refused=null`；AHEAD→STRAIGHT 一致 |
| C6 未误称 JSON | 通过 | 报告明确"六字段文本契约，不是 JSON" |
| D1-D3 验证后执行/既有链路 | 通过 | `run_visual_parking_intent`→`execute_visual_decision`（源码顺序既往已验证：verify 先于 Host） |
| D4/D5 Host=1、Stub=1 | 通过 | `host_builds=1`；harness 断言 `factory.calls==1`（`test_vln_nav_11c.py:483`）；单个 `stub_completed` 响应 |
| D6 关联一致 | 通过 | `request_id_matches/stub_intent_id_matches/stub_target_matches` 全 true；nav11c-probe-intent/req |
| D8 stub 语义限定 | 通过 | 报告明确 `stub_completed`=Simulation，非真实车辆运动 |
| E1 证据文件与哈希 | 通过 | 13 个文件 SHA-256 全部独立复算，逐一吻合 |
| E2 证据无矛盾 | 通过 | ledger/evidence/日志/exit code/输出副本交叉一致 |
| E3 次数有直接证据 | 通过 | 见 B5/D4 |
| E4-E6 未混淆/未变更 | 通过 | 单元测试明确标注 fake model/fake Host；00_baseline 与 10_final_state 及当前 `git diff --stat`（6 文件 +399/−12）一致 |

## 4. 关键结论的证据定位

1. **真实推理成立**（直接观察）：`server.log` 重启标记 `Started server process [324275]` 之后恰 1 条 `127.0.0.1:43304 - "POST /v1/chat/completions" 200 OK`；evidence `calls[0]` 记录同一尝试（attempt=1），usage token 数为真实服务返回。
2. **单次约束的运行时依据**：结构性（probe 走 `run_visual_parking_intent` 单发路径）+ 测试内断言（`:482-483` `len(calls)==1`、`factory.calls==1`，失败即 pytest 失败）+ ledger 在 POST 发出前追加且 `_MAX_POSTS=4` 兜底 + 事后三方计数核对。报告对"_MAX_POSTS≠单次限制"的区分准确。
3. **六字段验证成立**（直接观察 + 我方离线复跑）：`12_model_output.txt`（403 字符，SHA `339ac5e1…`）与 `evidence.jsonl.raw_model_output` 逐字一致；离线 parse/verify 通过，输出 出口/出口/是/AHEAD/STRAIGHT。
4. **Stub 执行成立**：response host_kind=kernel、accepted、completed/success/completed；stub_output `stub_completed/simulation`，intent/target 与请求一致。
5. **隔离成立**（直接观察）：stop→无监听→restart→仅回环（`ss` + uvicorn 日志双证）→LAN 拒绝→实验后与本次评审实时均仍仅回环。

## 5. 次数独立核验结果

| 计数 | ledger | evidence | 服务日志 | 结论 |
|---|---|---|---|---|
| POST | 1 行 | `calls=1`、`post_count_total=1` | 重启后恰 1 条 | **1** ✓ |
| Host 构建 | — | `host_builds=1` | —（Host 为子进程，不经 HTTP） | **1** ✓ |
| Stub 响应 | — | 1 个 stub_output，correlation 全真 | — | **1** ✓ |

## 6. 服务隔离核验结果

证据链完整：`00_baseline`（实验前 0.0.0.0:8100/PID 3910404）→ `01_stop`（停止、无监听、pidfile 移除）→ `02_start`（HOST=127.0.0.1 启动，新 PID 324275）→ `03_isolation`（仅回环 + LAN 拒绝 + uvicorn 日志确认）→ `08_post_run`/`10_final_state`（实验后仍隔离）→ 本次评审实时复查（仍仅 `127.0.0.1:8100`）。非回环验证为本机对 LAN 地址 `10.95.177.93:8100` 连接拒绝——对"绑定隔离"是有效验证；未从 `10.64.29.182` 一侧远端复测（不影响绑定结论，见 §10）。

## 7. 发现的问题与严重程度

无阻断问题。非阻断：

1. **[轻微]** 报告 §8 的 `201 passed`（两文件单元集）未记录在 `09_unit_tests.log`（日志仅含 290 一次运行）。本次评审已离线复跑该两文件集，实测 **201 passed**，与报告一致——缺口已由我方复跑补证。
2. **[轻微/固有]** 请求/响应 body SHA（`04b4fd76…`/`b77f7be7…`）为 harness 记录值；证据不存完整 body（既有安全设计），无法从证据独立重算。已由图像 wire SHA、prompt `text_part` SHA（我方重算吻合）与服务日志三方间接佐证。
3. **[表述精确化]** 报告 §5 将 `06_run.log` 描述为 pytest 输出——该文件仅含结果行 `1 passed in 12.57s`，与 `07_exit_code.txt`（exit=0）一致，无矛盾，仅信息量较小。

## 8. 报告声明与直接证据的不一致之处

未发现实质性不一致。全部 13 个文件哈希、图像/Host/prompt 哈希、PID、端口、时间戳、计数、六字段内容、Stub 字段与实测逐一吻合。`00_baseline.txt` 中 `?? 118` 与报告 §2 "118 个未跟踪条目"一致（当时 RESULT.md 尚未创建；当前 119 = 118 + RESULT.md，自洽）。

## 9. 最小整改建议

无需整改。两条可选改进（不阻断、不要求本次完成）：(a) 未来单元测试日志同时记录两组命令的完整输出；(b) 在证据中记录请求/响应 body 的长度+SHA 生成脚本的副本，便于第三方复算路径。

## 10. 未核实事项与适用限制

- 模型输出的场景描述是模型生成内容；本评审只确认格式与程序验证成立，不将单样本文本当作真实世界事实的证明。
- 未从 `10.64.29.182` 一侧远端复测隔离（授权范围未包含控制该机器）；绑定证据（`ss` + uvicorn 日志 + LAN 连接拒绝）已足以支持回环绑定结论。
- 请求/响应完整 body 未存储（既有设计），body SHA 为 harness 记录值。
- 单一 EXIT-AHEAD CARLA 仿真样本；不证明真实世界视觉鲁棒性、多轮反馈闭环或真实车辆行为（报告 §10 限定准确）。
- "实验期间无外部客户端访问"由"仅回环监听"间接保证（非回环连接在绑定层面不可达），非逐连接审计。

—— 评审至 NAV-13A-1 为止。
