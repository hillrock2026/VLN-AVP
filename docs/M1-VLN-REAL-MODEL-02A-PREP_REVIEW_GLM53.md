# M1-VLN-REAL-MODEL-02A — GLM-5.3 独立复审报告

- 被评审报告：`docs/M1-VLN-REAL-MODEL-02A-PREP_REPORT.md`（DeepSeek，状态 `READY_FOR_OWNER_DECISION`）
- 复审任务：`M1-VLN-REAL-MODEL-02A-REVIEW`
- 复审者：GLM-5.3（独立只读复审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-02A-PREP_REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁决

**`ACCEPTED_WITH_NOTES`**

- **BLOCKER：0　MAJOR：0　NOTE：1**（一处 ±1 行的引用偏移，不影响任何结论）
- 准备方案完整、具体、可逐项决策；证据分级（`DIRECTLY_VERIFIED`/`PRIOR_REPORT`/
  `HISTORICAL_REPORT`/`INFERRED`/`NOT_VERIFIED`）使用一致且诚实；G1–G7 授权矩阵准确自洽；
  `READY_FOR_OWNER_DECISION` **成立**；真实模型当前**仍不可执行**且**未获任何授权**——报告对此
  无含糊。上一轮复审（M1-01 REVIEW）的 5 项 NOTE 被逐条吸收修正（§4.3）。

---

## 2. 复审范围、实际访问材料与只读声明

**实际读取/检查：**

| 类别 | 材料 |
|---|---|
| 被评审报告 | `docs/M1-VLN-REAL-MODEL-02A-PREP_REPORT.md`（全文 595 行） |
| 源码（本会话及前两次复审会话已全文/关键段直读，本次引用其结论并抽查） | `zdtaichu_backend.py`、`zdtaichu_client.py`、`__main__.py`、`app.py`、`model_output.py`、`agent_intent.py`、`pipeline.py`、`request_builder.py`、`observation.py`、`vlm/__init__.py` |
| 历史材料 | `06A`（:38/:58 代码仓库与 `10dad434…`、:44 体积分片、:77/:123 硬约束、:81 8 文件、:101/:115 thinking、:128 vision_utils、:138 安装行）、`08B-PREP`（:29/:30/:160/:163/:218-219）、`M1-VLN-REAL-MODEL-01-READINESS_REPORT.md` 及其 GLM 复审 |
| 文件系统元数据（只读） | §3.3 全部 mtime（9 源码 + 2 报告）与字节数；`scripts/`、`experiments/`、`/home/gaosong/models` 不存在；`Agent-Kernel/.git` 不存在；base 环境四个包 dist-info 目录名；fastApi env `torch/version.py` 与 conda-meta；`~/.cache` 与模型资产（前次会话已核，本次窗口复查） |
| Git（只读） | `rev-parse`、`status --short`（61=8M+53??）、`stash list`（0）、`diff --cached --name-only`（0）；任务窗口（23:40–00:10）`find -newermt` |

**只读声明：** 本次复审未运行 Python/Conda/Pip/pytest（含 `--collect-only`）、未执行
`nvidia-smi`/`df`/`free`、未联网、未下载/安装、未加载模型或执行自定义代码、未启动 Host、
未执行任何 Git 写操作、未修改任何既有文件（唯一写入为本报告新建文件）。

**背景说明：** 本复审者在先前两个会话中已对本仓库同一批源码/测试/环境做过逐行直读与
文件元数据核验（L3 验收复审、M1-01 准入复审），本次直接复用其中与被评审报告引用直接相关的
已核事实，并对本报告**新增**的事实主张（mtime、目录不存在性、包版本、SHA 记载、状态链）
逐一复测。

---

## 3. R1–R10 逐项结论

### R1 任务符合性与范围控制 — **VERIFIED**

任务书要求的交付全部覆盖：资产方案（§5）、环境依赖方案（§6）、自定义代码审查与授权边界
（§7）、最小单轮调用设计（§8）、严格 JSON 与 `AgentIntent` 契约（§9）、G1–G7 矩阵（§10）、
阻断项/未验证证据/后续门槛/工作区保护（§3、§11–§14）。

- 「准备方案完成 ≠ 真实模型 READY」在 §1.1 显式声明；四项状态回答（完整=是、可执行=否、
  改生产代码=否、授权=否）与证据一致。
- 无越界：未执行真实推理（§2.2 + 本会话窗口 find 佐证无执行痕迹）；未默认批准任何 G 项
  （全部 `NOT_AUTHORIZED`，§10）；§12.1 对 G1/G2 仅为**建议负责人批准**的措辞，非默认批准；
  视觉/多轮/真实车辆明确排除在 02B 外（§12.2）；无架构治理内容混入。

### R2 M1-01 证据继承与来源分级 — **VERIFIED**

- A1 模型 ID/revision：`zdtaichu_backend.py:60,64` 直读吻合（本会话再确认）→ `DIRECTLY_VERIFIED` 恰当。
- A7/A8（18.24 GiB、5 分片、调用契约、thinking、`transformers>=5.3.0`）全部标
  `HISTORICAL_REPORT` 且注明「本会话未独立复核模型源码」；来源逐条在 `06A:44/:123/:138`、
  `08B-PREP:160/:163` 找到（本次 grep 定位）。
- §7.2 明确「本机不存在这些文件，因此**无法在本任务或本机完成模型侧源码审查**」——未声称
  已完成本机审计。
- 依赖「目录清单存在」与「已安装可导入」「运行时兼容」三层区分清楚（§6.1 现状 / §6.2 目标
  约束 / §6.4 未验证）。
- GPU/磁盘/内存与 `--collect-only` 计数保留 `PRIOR_REPORT`/`NOT_VERIFIED` 上界（§6.4、§11.3）
  ——吸收了 M1-01 复审 NOTE-4/5。
- 「未发现」限定了搜索范围（§5.3 范围限定：`/home/gaosong` maxdepth 6–7，不等于全机不存在）。

### R3 模型资产方案 — **VERIFIED**

- 标识 `TaichuAI/ZDTaichu5.0-9B`、revision `bc125a98…` 来自代码常量（直读吻合）；§5.1 明确
  「该 SHA 对应的**远端内容**属 HISTORICAL_REPORT，本会话未联网复核」——代码常量与远端事实
  的区分准确。
- 目标目录 `/home/gaosong/models/ZDTaichu5.0-9B` 表述为**建议**且声明「本任务未创建」——本会话
  `ls -d /home/gaosong/models` 确认不存在。✅
- 体积/分片/配置/8 文件清单全部 `HISTORICAL_REPORT` 标注，并显式「均未在本机核实」。✅
- 版本固定（禁用可变分支）、三层完整性校验（index total_size、逐文件哈希且注明「是否采信
  ModelScope 基准需负责人确认」、本地重算清单）、失败即停不自动重试（§5.4）。✅
- 获取需 G1 授权（未授权）。来源可达性标 `NOT_VERIFIED`。✅
- 补充核对：§5.1 官方代码仓库 `github.com/Taichu-AI/ZDTaichu5.0-9B` HEAD `10dad434…` 在
  `06A:58` 有逐字记载（含「仅 README/docs/媒体，不含权重」于 :38）。✅

### R4 推理环境与依赖准备方案 — **VERIFIED**

- §6.1 环境表与本复审独立目录清单**逐项吻合**：`vln-zdtaichu` 11 项（无任何推理依赖）；
  base `torch-2.8.0+cu129`/`torchvision-0.23.0+cu129`/`numpy-2.1.3`/`pillow-11.1.0`
  dist-info 目录名一致、缺 transformers/timm/accelerate/safetensors；llama-factory/LMdrive/
  open-webui/fastApi transformers 4.55.0/4.55.2/4.56.1/4.55.4（全部 <5.3.0）。
- **fastApi torch `1.12.1.post200`**：本会话经 `torch/version.py`（`__version__ = '1.12.1.post200'`）
  与 conda-meta（`pytorch-1.12.1-cuda102py310…json`，conda 安装故无 pip dist-info）确证。✅
- `transformers>=5.3.0` 归属 `HISTORICAL_REPORT`（`modeling.py:77,178-184`），并补充关键事实
  「适配器自身代码不含版本约束」（直读吻合：仅延迟 `import torch`/`from transformers import …`）。✅
- 依赖表无凭空版本：目标值全部来自历史安装行（`H`）或 base 目录名实测；每行均列「尚未确认
  事项 → G2/G5 实测」。✅
- Python/CUDA/dtype/device_map/sdpa 运行时可行性全部 `NOT_VERIFIED`（§6.3/§6.4）。✅
- 禁止跨 env 拼装、禁改 base、安装前快照可回退（§6.1 环境边界结论 + §6.5）。✅

### R5 自定义代码审查与 `trust_remote_code` 授权 — **VERIFIED**

- §7.1 界定准确：`trust_remote_code=True` 是**代码配置事实**（`:121` 默认、`:141-154` 透传，
  直读吻合），「不等于用户已授权执行」；本仓库无授权痕迹（`DIRECTLY_VERIFIED`——本会话
  未见任何与之矛盾的材料）。
- 阶段分离表（§7.3：安装/资产/审查/执行授权/推理五段独立授权）+ 顺序约束（③先于④，
  ①②③④先于⑤）。✅
- 审查关注点（网络 `requests.get` 触发条件、动态导入 `find_spec("decord")`、`Image.open`/
  `os.getenv`、`modeling.py`/`cradio_model.py` 逐行）全部标注 `HISTORICAL_REPORT` 来源。✅
- 明确「无法在本任务或本机完成模型侧源码审查」——未虚报审计完成。✅
- 适配器护栏（`_reject_untrusted_image`，`zdtaichu_backend.py:158-176`，直读吻合）被正确定性
  为「适配器侧护栏，不替代对模型代码本身的审查」。✅
- G3（审查）与 G4（执行授权）边界清晰不混淆（§10 行级对照：G4 前置=G3 结论）。✅

### R6 最小单轮调用设计与生产代码修改判断 — **VERIFIED**

- §8.1 调用链与签名逐行核对**全部准确**（`zdtaichu_client.py:154-181/:183-207/:187/:196`、
  `zdtaichu_backend.py:290-332/:298/:313-317/:221-250/:323/:326/:253-266`——均与本复审者
  此前全文直读一致）。
- 「已有适配器 API」与「可运行真实推理入口」明确区分（A4/B-4：仅 `vlm/__init__.py:29-31,58-59`
  导出、无生产装配点——本会话 grep 再确认）。✅
- 零生产代码修改结论有依据：全部公开 API 可组合；外置脚本（仓库外 + `PYTHONPATH=src`）；
  「组内无 `scripts/`/`experiments/` 目录」经 `ls` 确认不存在，不建议新建目录的理由成立。✅
- 格式指令经 `instruction` 参数注入无需改适配器：`_build_messages` 将 text 与 instruction 以
  `\n` 连接（`:204-207`，直读吻合）；§8.3 设计自洽。✅
- 文本输入与真实图像输入区分清楚（§8.3 vs §8.4）；**反例界定**显式禁止把
  `test_zdtaichu_client.py` 合成 2×2 PIL + fake backend 单元测试当作真实视觉证据（吸收 M1-01
  复审 NOTE-2）。✅
- 视觉验证排在文本路径就绪之后（§8.4 前置）。✅
- 条件性修改（可运行入口、输出桥接层）均留在独立决策/独立任务（§8.5），且桥接层明示
  「不得放宽 `parse_model_output`」。✅

### R7 严格 JSON 契约与执行隔离 — **VERIFIED**

- 原始输出逐字保留、禁止先剥离 think（§9.1.5）；不放宽 parser、不绕过 `AgentIntent`、
  解析成功≠执行授权（`model_output.py:30-31` docstring 直读吻合）；非法输出不进 Host
  （`pipeline.py:93-98/:217-220`、`request_builder.py:40-44` 直读吻合）。✅
- Host 零调用为**可验证设计**而非口头承诺：首选路径「只调 `generate`+`parse_model_output`，
  物理上不经 pipeline/`build_request`/`HostClient`」（`model_output.py` 无 host 依赖——直读
  吻合，纯 json+agent_intent 导入）；双保险 fail-if-called spy 使用既有注入缝
  （`pipeline.py:59-98`、`app.py:84-114`）。✅
- **验收判据无歧义**（任务书点名的四个陷阱逐一规避）：
  - 单例成功 ≠ 稳定能力（§9.3①「记录**单例成功**（仍不得推定可靠）」+ §12.3）；
  - 「安全拒绝通过」与「意图生成通过」分别定义（§9.3②「实验通过（真实模型实例**验证
    fail-closed**）」括注明确其通过对象是 fail-closed 性质本身）；
  - 网络副作用「若未能证明，写 `NOT_VERIFIED`」（§9.1.10）——未把「未发现」写成「不存在」；
  - Host 被调用 → 立即阻断（§9.3④ + G7 行）。✅

### R8 G1–G7 授权矩阵 — **VERIFIED**

- 七行均具备：当前状态（全部 `NOT_AUTHORIZED`）、授权主体（负责人）、前置条件、执行内容、
  禁止事项、验收证据、失败停止条件。✅
- **G7 定位正确**：`NOT_APPLICABLE（作为独立授权）`，正文注明「不是需要单独授权的操作，而是
  G5/G6 执行期间必须遵守的约束，随 G5/G6 绑定生效」——正确吸收 M1-01 复审 NOTE-3。✅
- 依赖关系自洽：G1∥G2（互相独立）→ G3（前置 G1，文件在机）→ G4（前置 G3）→ G5（前置
  G1+G2+G4 及 G7 约束）→ G6（前置 G5 通过或已裁定）。无环、无未授权项被标 `AUTHORIZED`。✅
- G2 禁止事项含「不改 base、不跨 env、不降级硬约束」；G1 含「不用可变分支、不跳过校验」。✅

### R9 后续建议范围 — **VERIFIED**

- 02B 限定为**文本单轮离线推理（G5）一件事**，以 Host 零调用为硬约束（§12.2）；前置为
  资产/环境/审查/授权（§12.2.1–3 + §12.4「G1–G6 全部需授权」）。✅
- 视觉推理（G6）、多轮闭环（L5）、参数寻优、真实车辆/Host 执行**显式排除**（§12.2 末行）。✅
- 验收标准可验证（快照可复现、SHA 一致、审计清单、原始输出逐字、Host 零调用直接证据）。✅
- 报告未越权规划 02C/L5/路线图。✅

### R10 工作区保护与只读执行声明 — **VERIFIED**

- 交付前冲突检查：§3.2 记录 `ls` 确认不存在；本会话开始时亦确认该路径不存在。✅
- 状态链核验（本会话独立复测）：任务开始 60（8M+52??）→ 结束 61（8M+53??）；当前实测
  **61 = 8 M + 53 ??**，与 §14 完全一致；HEAD `a9ef90a…`、分支 `main` 未变；stash 0 行、
  暂存区 0 行（实测吻合 §3.1）。✅
- §3.3 全部 mtime/字节数**逐项实测吻合**（9 个源码文件、2 份前序报告 38664 B/22339 B）。✅
- 任务窗口（23:40–00:10）`find`：仅 `M1-VLN-REAL-MODEL-02A-PREP_REPORT.md`（及前次任务
  23:43 收尾的 READINESS_REVIEW，非本任务产物且被 §3.3 如实记录）——**无其他新增/修改**。✅
- 未运行 Python/pytest 的旁证：最新 `.pyc` 仍为 10-15 20:10（两任务窗口均未写）。✅
- `Agent-Kernel/` 无 `.git`（实测吻合）。✅
- 措辞：§14 以 `DIRECTLY_VERIFIED` 限定于文件元数据/git 只读层面，未声称「绝对证明无变更」；
  无法由第三方复现的历史操作（如具体命令执行过程）在 §2.1 列明为自述清单。✅

---

## 4. BLOCKER / MAJOR / NOTE 清单

**BLOCKER：无。MAJOR：无。**

| # | 级别 | 内容 | 定位 |
|---|---|---|---|
| NOTE-1 | NOTE | 合成 PIL 测试引用为 `test_zdtaichu_client.py:238-248`；该测试函数定义实际起于 `:237`（`def test_image_observation_reaches_the_backend_as_an_image`），函数体至 `:248`。±1 行偏移，不影响结论。除此之外本报告全部行号引用经抽查与实际一致 | PREP §4.3/§8.4 |

正面记录（非缺陷）：M1-01 复审的 NOTE-1（vision_utils 证据标签）、NOTE-2（合成图像测试
界定）、NOTE-3（G7 定位）、NOTE-4/5（collect 计数与 GPU 数值上界）均已在 PREP §4.3/§7.2/
§8.4/§10/§6.4 中逐条吸收修正。

---

## 5. 对 `READY_FOR_OWNER_DECISION` 的独立判断

**成立。** 判据：① 七项必备交付（资产/环境/审查/调用设计/契约/授权矩阵/风险与门槛）齐备且
均达「可供逐项决策」的具体度（行号级方案、行级授权矩阵、明确失败停止条件）；② 报告未把
「方案完成」误标为模型就绪——§1.1 四项状态回答中「可执行=否」「授权=否」均有直接证据；
③ 所有 G 项 `NOT_AUTHORIZED`，决策权完整保留给负责人。该状态仅表示「可以开始决策」，
不构成任何执行授权——报告自身的界定（§1.1 注）与本复审理解一致。

## 6. 对 G1–G7 授权矩阵的独立判断

**准确且自洽**（详见 §3 R8）：七项要素齐全、依赖链无环（G1∥G2 → G3 → G4 → G5 → G6）、
无越权标记、G7 正确降格为绑定 G5/G6 的执行约束。矩阵中的技术参数（revision、安装集合、
审查文件数、护栏行号）经本会话直接核对无误。**负责人可据此矩阵逐项签发或拒绝。**

## 7. 未能直接验证的证据及原因

| 项 | 原因 | 报告标注 | 本复审处置 |
|---|---|---|---|
| 模型侧一切事实（体积/分片/模板/自定义代码/安装行） | 资产不在本机、禁止联网 | `HISTORICAL_REPORT` | 来源在 06A/08B-PREP 逐条定位核实，与标注一致 |
| revision 远端内容 | 禁止联网 | 未复核声明 | 认可 |
| 依赖可安装性与运行时兼容 | 禁止安装/导入 | `NOT_VERIFIED` → G2/G5 | 认可 |
| GPU/磁盘/内存/`--collect-only` 计数 | 本次未执行检测/pytest | `PRIOR_REPORT`/`NOT_VERIFIED` | 认可（非裁决承重） |
| 被评审任务执行过程本身（命令是否如实执行） | 无法时间回溯 | §2.1 自述清单 + 文件元数据佐证 | 以「报告自述 + 本会话窗口 find/stat/git 无矛盾」采信 |

## 8. 是否需要最小文档修订、是否影响裁决

仅建议（可选、需授权）：将 NOTE-1 的引用修正为 `:237-248`。**不影响裁决**；
`ACCEPTED_WITH_NOTES` 与 `READY_FOR_OWNER_DECISION` 均维持。

## 9. 复审结束时的工作区保护核验

- 本复审唯一写入：本报告（新建，写入前确认路径不存在）。
- 结束时 `git status --short` = 62 条（8 M + 54 ??，含本报告），HEAD `a9ef90ae…`、分支
  `main` 未变；stash/暂存区空；未触碰 `Agent-Kernel/`、既有源码、测试、配置与全部既有报告。
- 全程未运行 Python/Conda/Pip/pytest/GPU 检测/模型/Host，未联网、未下载、未安装、未执行
  模型自定义代码，未实施 `M1-VLN-REAL-MODEL-02B` 的任何步骤。

---

*复审结束。所有判断基于本会话及本复审者先前会话实际读取的材料与只读命令；未核验事项均按
上表注明来源与原因，未以推测填补。*
