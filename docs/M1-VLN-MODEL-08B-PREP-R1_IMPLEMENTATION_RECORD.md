# M1-VLN-MODEL-08B-PREP-R1 实施记录

**任务**：修订 `docs/M1-VLN-MODEL-08B-PREP_REPORT.md` 中 R-1 所指的记录项（生成 token 数不可由现有接口获得）。

**依据**：`docs/M1-VLN-MODEL-08B-PREP_REVIEW_GLM53.md` §4.1（R-1，必须修订项）。

**状态**：R-1 已修订完成。**不改变**任何主结论、授权状态或裁决文本。

---

## 1. 工作区基线

| 项 | 值 |
|---|---|
| 工作区 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| 分支 / HEAD | `main` / `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303`（未变） |
| `git status --short` 构成 | 8 已跟踪修改 / 0 删除 / 44 未跟踪；暂存区空、stash 空 |
| 修订前目标报告 | `docs/M1-VLN-MODEL-08B-PREP_REPORT.md`，27121 字节 |
| 实施记录目标文件 | `docs/M1-VLN-MODEL-08B-PREP-R1_IMPLEMENTATION_RECORD.md`（**写入前不存在**，已 `ls` 确认） |

---

## 2. 修订依据（R-1 的事实前提，本会话复核）

R-1 的前提是“生成 token 数不可经现有适配器接口获得”。本会话只读复核源码，确认成立：

- `src/vln/vlm/zdtaichu_client.py:183` `ZDTaichuModelClient.generate(...) -> str`；`:202` 强制 `type(raw_text) is not str` 即报错；`:207 return raw_text`。
- `src/vln/vlm/zdtaichu_backend.py:290` `ZDTaichuBackend.generate(...) -> str`；`:332 return _first_decoded_text(texts)`。

两处**均只返回 `str`**，不暴露 `output_ids` 或任何 token 计数。故在“不修改代码”约束下，原记录项⑥（“生成的 token 数”）无法按字面执行。

---

## 3. 修改内容（仅 §6.2、§6.3 的 3 处，均与 R-1 直接相关）

修改文件：`docs/M1-VLN-MODEL-08B-PREP_REPORT.md`（**唯一被修改的文件**）。

### 3.1 §6.2 记录项（原记录项⑥的改写）

**修改前**

> \| 记录项 \| ① 原始输出字符串（逐字，写入证据日志）；② `type(raw_text)`；③ `parse_model_output` 接受/拒绝；④ 若拒绝，**确切异常类型**（`ModelOutputParseError`/`ModelOutputShapeError`/`ModelOutputValidationError`）；⑤ 该输出是否含 `Thinking` 标签；⑥ 生成的 token 数（判断是否触及 1024 上限、有无截断） \|

**修改后**

> \| 记录项（按优先级排序） \| ① 原始输出字符串（逐字，写入证据日志）；② `type(raw_text)`；③ JSON 完整性特征（是否为完整闭合的单个 JSON 对象）；④ `parse_model_output` 接受/拒绝结果；⑤ 若拒绝，**确切异常类型**（…）；⑥ 停止原因（若经由循环路径，`MODEL_STOP`/`INVALID_OUTPUT` 等）与异常类型；⑦ 该输出是否含 `Thinking` 标签；⑧ **生成 token 数——当前接口不可直接获得**：…（`zdtaichu_client.py:183,202,207`；`zdtaichu_backend.py:290,332`），不暴露 `output_ids` 或任何 token 计数。替代做法仅可记录 **近似** token 数（用 Processor tokenizer 对原始输出**重编码**计数，受 `skip_special_tokens` 与模板重编码影响，**不等于**实际生成 token 数）与**输出字符长度**，用于推断截断；如需真值，须按 G6 另立批准的接口变更 \|

**要点**：① 删除“生成的 token 数”这一无法直接取得的指标，改标记为“当前接口不可直接获得”；② 依任务书要求，把**原始输出、输出类型、JSON 完整性特征、parser 接受/拒绝、停止原因与异常类型**排在优先位置；③ 若采用重编码计数，**显式标注为近似**并说明 `skip_special_tokens` 偏差与局限；④ 明确“如需真值，须按 G6 另立批准的接口变更”。

### 3.2 §6.2 禁止事项（新增一条禁止）

**修改前**

> \| 禁止事项 \| 不修改 parser、不放宽校验、不从 thinking/解释文本猜测动作、目标坐标或方向；输出不符合契约即**保留证据并失败关闭** \|

**修改后**

> \| 禁止事项 \| 不修改 parser、不放宽校验、不从 thinking/解释文本猜测动作、目标坐标或方向；**不为取得 token 数而修改现有后端接口或新增任何模型执行路径**；输出不符合契约即**保留证据并失败关闭** \|

**要点**：落实任务书“不得为取得 token 数而修改现有后端接口或增加新的模型执行路径”。

### 3.3 §6.3 判据（原“触及 1024”判据的改写，保持与 R-1 自洽）

**修改前**

> \| 出现截断（触及 1024） \| 记录；作为方案裁定输入，**不得**在 08B-1 顺手调参 \|

**修改后**

> \| 出现截断特征（输出 JSON 未完整闭合，或近似 token 数接近 `max_new_tokens=1024`） \| 记录；作为方案裁定输入，**不得**在 08B-1 顺手调参 \|

**要点**：原判据以 token 数（不可直接取得）为触发条件；改为以**可观察的截断特征**（JSON 是否完整闭合）为主、近似计数为辅。判定意图（记录、不顺手调参）不变。

**未修改**：§6.3 其余 4 行判据、§6.2 其余各行、以及全文其余章节（§1–§5、§7–§10）**一字未动**；未改动任何裁决/授权状态（G1–G7 仍为“未批准”；`ACCEPTED_WITH_NOTES` 未变）。

---

## 4. 验证方法与结果

| # | 验证 | 结果 |
|---|---|---|
| V1 | 修改仅限 3 处：`grep -n 'token 数' 目标报告` | 仅命中 192 / 194 / 202 三行，与 §3 一致，别处无残留 |
| V2 | 章节完整性：`grep -n '^#\{1,3\} ' 目标报告` | 18 个标题（## 1–10 与 ### 6.1–6.4、8.1–8.3）**全部在位且行号结构不变** |
| V3 | 体量变化 | 27121 B → 27975 B（+854 B）；311 行；与三处改写（新增说明文字、无删除章节）相符 |
| V4 | 接口前提复核 | `zdtaichu_client.py:183,202,207`、`zdtaichu_backend.py:290,332` 均为 `-> str` / `return raw_text`，与 R-1 前提一致 |
| V5 | 保护核验 | HEAD/分支未变；`git status --short` 仍为 8 已跟踪修改 / 0 删除；暂存区、stash 空；除本报告与实施记录外无文件变动 |
| V6 | 事后哈希 | `docs/M1-VLN-MODEL-08B-PREP_REPORT.md` SHA-256 = `b6310c90408bf022386655d3ed10c8a747c73afe008544c2499754c144033d68` |

**差异获取说明（如实披露）**：目标报告处于**未跟踪**状态（`?? docs/M1-VLN-MODEL-08B-PREP_REPORT.md`），`git diff` 不可用；因此“修改前后”以本记录 §3 的逐字引用为准（引文取自修订前文件的 Read 输出与修订工具的精确替换串），并以 V1–V3 的检索/结构/体量证据交叉佐证。

---

## 5. 验收对照

| 验收标准 | 结果 |
|---|---|
| R-1 明确解决 | 是（§3.1） |
| 不再将无法直接取得的 token 数列为现有接口可直接记录的指标 | 是（§3.1 改标“当前接口不可直接获得”） |
| 若采用 tokenizer 重编码计数，必须显式标记为近似并说明局限 | 是（§3.1 显式标注“近似”“不等于实际生成 token 数”） |
| 不改变 Host 零调用设计与严格 parser 失败关闭行为 | 是（§6.2 Host 零调用证明行、§6.3 失败关闭行未改） |
| 无依赖安装、模型下载、模型执行或 Git 写操作 | 是（§6） |
| 既有未提交修改与未跟踪文件保持原状 | 是（V5） |
| 提交实施报告，列明修改前后差异及验证证据 | 本记录 |

---

## 6. 未执行操作声明

本任务**未**修改 Python 源码/parser/`AgentIntent`/模型适配器/测试；**未**安装或升级依赖；**未**下载模型、Processor、Tokenizer 或其他资产；**未**加载模型、**未**运行真实推理；**未**执行 `trust_remote_code=True`；**未**调用 Agent-Kernel Host 或执行任何动作；**未**执行任何 Git 写操作（无 add/commit/push/reset/clean/checkout/stash）；**未**修改其他与 R-1 无关的文档内容。写入仅两个文件：修订后的 `docs/M1-VLN-MODEL-08B-PREP_REPORT.md` 与本实施记录。

---

## 7. 状态声明

本次完成**仅**代表 R-1 已修订，**不代表**：依赖安装已批准；模型资产获取已批准或完成；`trust_remote_code` 已获批准；真实推理已获批准或成功；VLN-AVP 完整功能链路已通过验收。

授权清单 G1–G7 状态**不变**（均为“未批准”，G7 为“方案已就绪”）；PREP 裁决仍为 `ACCEPTED_WITH_NOTES`。任务到此停止，等待负责人决定下一任务。
