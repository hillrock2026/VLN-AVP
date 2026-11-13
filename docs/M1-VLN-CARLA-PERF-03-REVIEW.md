# M1-VLN-CARLA-PERF-03-REVIEW — Thinking On/Off 真实闭环对照实验独立评审（GLM-5.3）

- 评审日期：2026-10-29
- 评审对象：`docs/M1-VLN-CARLA-PERF-03-RESULT.md`（含 R1 2026-10-28 与 R2 2026-10-29 两轮）、`docs/evidence/vln-carla-perf-03/`、`docs/evidence/vln-carla-perf-03-r2/`
- 评审方式：只读。未修改任何文件；未重启服务；未运行车辆。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

实验真实、配对可比、计时可复算、安全链两臂一致、结论边界克制；生产默认 `enable_thinking=True` 保持不变且有充分理由。备注项为 R1 输出路径事故造成的历史证据损失、个别 GPU 采样计数的口径模糊，以及 n=1 样本的固有限制（报告已自我声明）。

---

## 2. 已由原始证据独立确认的事实

**真实性与配置（R2 四次运行 + R1 四次运行）：**

- 8 个 `result.json` 的 `meta.model_request` 核实：on 臂 `enable_thinking=true, stop=null`；off 臂 `enable_thinking=false, stop=["</think>"]`（R1 的 B off 为 `stop=null`——`stop` 参数是 R1 之后 PERF-06 引入，R2 才生效，时间线自洽）。`max_new_tokens=4096`、`temperature=0.0`、`timeout=360`、`stream=false` 两臂一致。
- 代码接线：`scripts/carla_vln_navigate.py:2625/3151/3308` 三处 `stop=None if args.enable_thinking else ["</think>"]`；`--enable-thinking` 参数 `default=True`（生产默认未改，实测确认）。
- R2 `environment.json` 记录的 8 个源码 sha256 与本仓库当前文件逐一吻合，其中 `carla_vln_navigate.py=9d198258…`、`visual_decision.py=6d10c460…` 等与 CAP-02C `code_change.txt` 记录一致——R2 确实运行在 CAP-02C 代码状态上，跨任务哈希链闭合。
- 模板层生效证据：非运动探针 `thinking_raw.jsonl` 中 off 臂 `input_tokens=1502`（×2，解析成功），on 臂 `=1500`（×2，256 上限截断、`content` 空、解析失败）；`reasoning_chars` off=0，on=939/984。R2 闭环首轮 1613(off)/1611(on)、B 臂 1624/1622——同一 +2 模板差异，与 `meta` 记录互证。
- 服务真实性：`model_health` 为本地 `cuda:0` 的 `ZDTaichu5.0-9B`；每轮独立 `server_response_id`、真实推理时间窗；`sha256sums.txt` 清单 `sha256sum -c` 抽验通过。

**计时与统计（从原始 JSON 复算，与报告 R2.6 逐字一致）：**

- 总时间：A off 70.014 s / A on 270.636 s；B off 46.421 s / B on 221.611 s（`latency.totals` 直读）。
- 重决策时间由 `rounds[*].redecision.request.inference_*_utc` 独立复算：A off 3.455 s、A on 61.278 s、B off 3.673 s、B on 40.962+50.177=91.140 s；模型合计 35.168 / 236.221 / 36.989 / 212.289 s——与报告表逐项吻合（±0.001 s 舍入）。
- 配对差复算：A 端到端 −200.622 s（−74.1%，3.87×）、A 模型 −201.053 s（−85.1%，6.72×）；B 端到端 −175.190 s（−79.1%，4.77×）、B 模型 −175.299 s（−82.6%，5.74×）；执行耗时差 A +0.171 s / B −0.043 s。**端到端节省≈模型节省、执行不变**的归因成立。
- 节省来源证据：on 臂每轮 `reasoning_content` 1600–4408 字符、off 全部为 0；completion tokens on 3397/2340 vs off 569/609；吞吐两臂 17.9–19.4 tok/s 相近——节省来自 token 数而非服务端变快，报告归因正确。
- 报告未把模型加速说成整体导航加速：模型/端到端分列、执行单列、"不能外推"明示。R1 的 redecision 残差估计（约 41.0/3.5 s）被如实标注为"减法残差、非独立计时"，R2 已改为独立字段。

**导航与安全结论：**

- R2 A 臂：两臂 4 轮、同 3 段位移（2.858/5.029/10.561 m，总 18.447 m）、同一最终位姿 `(-9.383,-21.282)`、yaw 177.772°/177.770°；`parking_verdict` 两臂 9/9 全 true（bay 中心 0.184 m、航向 −2.228°/−2.230°、净空 0.071 m、漂移 0、Kernel completed）——真实泊车成功，由 `final_goal_evaluation=goal_reached` + 独立判定证实，非凭 Kernel 事务。
- R2 B 臂：两臂 3 轮、仅首段 4.795 m、同一最终位姿 `(-4.285,-11.064,-66.269°)`、距 bay11 中心 7.277 m；第 2 轮 `safety_precheck` 0 m、第 3 轮 `no_compatible_route`（blocked 边）+ 同帧重决策 `arbitration_refused`；Kernel 事务各仅 1 条（首段）。`parking_verdict.ok=false` 且失败项恰为拒绝场景预期项（位置/航向/车体/未解决安全停止/Kernel 完成）——**安全拒绝被正确解释为预期的正向安全行为，未被计为泊车成功**。B on 的重决策方向从 RIGHT 翻为 STRAIGHT 仍被拒，证明拒绝靠仲裁/预检而非模型碰巧。
- 方向差异（4/7 轮：A2、A4、B2、B3）均经同一仲裁/重决策机器解决：A 两臂殊途同归（off 直选 LEFT vs on STRAIGHT→重决策 LEFT），B on 因 STRAIGHT 多付 1 次重决策（40.962 s、请求 5 vs 4）——报告如实指出该倍数成分，未全记作"单次推理变慢"。
- R1 失败样本完整保留且解释正确：B off 原始输出含残留 `</think>` 与 2 份 `Target:` 块，被 `duplicate field 'Target'` 严格拒绝（0 位移、未放宽解析器）；B on 第 4 轮 LEFT→`bypass2_left`、1400 步 `timeout`、`segment_success=false`、verdict 6.002 m——未把 Kernel `completed` 当成功。C 臂两配置同位姿同拒绝。
- 未发现任何为提高成功率而放宽验证、绕过仲裁或跳过 Kernel 授权的迹象；两臂安全机制对称。

## 3. 结论边界与生产配置判断

- 报告明确限定：每场景每模式 **n=1**、单一障碍布局与单一拒绝布局、CAP-02C 新代码 + sync 模式（与历史绝对时间不可直接相减）、GPU 负载不匹配仅描述性、同场景同模式跨运行已观察到方向翻转（A-on 本轮 STRAIGHT vs 09A RIGHT）——**无任何普遍可靠性或统计显著性主张**。
- "thinking-off 在已测场景更快"（端到端 −74%～−79%）与"本轮未观察到安全/泊车结果差异"两个命题均有证据；"可靠性不变"被正确表述为未证实。
- **生产默认维持 `enable_thinking=True` 的判断有充分证据支持**：代码默认实测未改；收益虽明确，但可靠性证据仅 4 次运行且 R1 曾出现 off 契约违反（后由 `stop` 参数缓解，PERF-06 已记录"无 `</think>` 分隔的重复结论块仍会被严格解析器拒绝"的残余风险）。本评审同意不切换默认值。

## 4. 阻断项与非阻塞备注

**阻断项：无。**

非阻塞备注：

1. **R1 操作事故造成不可恢复的历史证据损失**（`INCIDENT_OUTPUT_PATH.md` 如实披露）：B on 首次命令 shell 变量错误，覆盖了未被 git 跟踪的 `docs/evidence/carla-01e/result.json` 与 `kernel_bridge_transactions.jsonl`，旧文件无法恢复。本次运行数据本身有效且已复制；事故披露完整、后续三次运行改用绝对路径。损失对象是 01E 历史证据而非 PERF-03 自身证据，不影响本实验结论，但属应记录的证据完整性事件。
2. **GPU 采样计数口径模糊**：R1 B on `gpu.csv` 900 行 vs 报告"648 采样"、B off 18 行 vs "18"——推断为窗口过滤/表头差异，但报告未说明过滤规则；R2 声明的 72/268/48/220 与 csv 行数吻合（A off 声明排除 36 个中止尝试样本）。GPU 数据本就仅作描述、不做因果归因，不影响结论。
3. **样本与环境的固有限制**（报告已自我声明）：n=1/格、sync 模式、代码比 PERF-06/09A 新、模型 run-to-run 非确定性——故所有倍数为单次描述性差异。
4. R1 阶段 C 的 redecision 耗时为减法残差估计而非独立计时（R2 已改进为独立字段）；R1 的 3.35× 端到端倍数基于该估计，精度低于 R2 数字。
5. 报告中 PERF-03 主结论（R1"BLOCKED"）与 R2"PASS"口径不同，文档已明确"按轮次区分"并原文保留 R1——处理得当，但读者需注意 R1 的 BLOCKED 针对当时的 off 契约失败，已被 PERF-06 `stop` 修复并在 R2 重新验证。

## 5. 未验证项

- 未逐帧目视核验 16 张轮次 PNG 的内容（图像分析服务在本环境不可用）；真实图像由每轮 `image_sha256_matches_frame`、帧 ID 序列与请求体大小间接证实。
- 服务端内部指标（TTFT、队列、GPU kernel 时间）未采集——报告已声明，且不影响端到端墙钟结论。
- PERF-06 历史配对（w4→bay03 参照）本轮复用未重跑，属报告声明范围，本评审未复核其原始证据（超出本任务证据目录）。

## 6. 最终结论

**PERF-03（含 R2 补充轮）验收通过（ACCEPTED_WITH_NOTES）。** 两轮共 8 次真实运行构成真实的 on/off 配对：R2 在双锥桶恢复泊车与 bay11 安全拒绝两个场景中，两臂物理过程与终态一致、安全链对称、0 碰撞，off 臂端到端快 3.87×/4.77× 且节省几乎全部来自生成 token 减少；R1 的失败样本（off 契约违反、on 决策翻转）被如实保留为证据。所有时间表可从原始 JSON 复算，关键结论无过度外推。生产默认 `enable_thinking=True` 维持不变是当前证据下的正确决定。
