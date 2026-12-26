# M1-03B0 — AgentIntent v1 实施决策冻结

**文档状态：`M1-03B0_READY_FOR_REVIEW`**（可独立审查；不代表已通过独立评审，也不代表 AgentIntent 已实现或泊车链路已可运行）

**任务编号：** M1-03B0
**任务名称：** AgentIntent v1 实施决策冻结
**声明：** 本任务仅进行调查、澄清与决策冻结，**不实现任何代码**。本文档是 M1-03B1 的唯一输入契约。

---

## 1. 任务目的与范围

### 1.1 目的

- 冻结 `AgentIntent v1` 的最小数据契约（字段、类型、约束、序列化规则）。
- 冻结 `AgentIntent` 在现有 IPC v1 协议中的传输边界（`payload` 字符串）。
- 给出 M1-03B1 可直接执行的文件清单与测试清单。
- 明确哪些决策基于现有证据（`CONFIRMED`）、哪些是本次建议（`PROPOSED`）、哪些尚不能冻结（`UNRESOLVED`）。

### 1.2 范围内

- 只读调查当前源码、协议、测试、配置与架构文档。
- 冻结字段定义、数值有效性规则、heading 规范化规则、JSON 解析/序列化规则、`action`↔`capability_id` 关系。
- 产出本文档。

### 1.3 范围外（明确排除）

- 不实现 `AgentIntent` Python 类或任何 M1-03B1 代码。
- 不创建 `src/vln/intent/agent_intent.py`、`src/vln/intent/__init__.py`、`tests/vln/test_intent.py`。
- 不修改 `src/vln/ipc/envelope.py`、`protocol/v1/messages.md`、`pyproject.toml`。
- 不修改 C++ Host、Agent-Kernel Runtime、Capability 或 `ExecutionResult`。
- 不注册 `parking.move`；不实现模拟器、路径规划、碰撞检查或真实车辆控制。
- 不接入 ZDTaichu5.0-9B，不调用模型推理。
- 不处理 Agent-Kernel 的 K0 并发/生命周期/取消/安全治理。
- 不修复 `docs/ARCHITECTURE.md` 的历史过时内容。
- 不将工作区改造成 Git submodule；不执行任何 Git 写操作。

---

## 2. 执行前 Git 状态与工作区保护声明

在开始调查前执行的只读检查结果（命令与结果一致，未做任何修改）：

| 项 | 值 |
|---|---|
| 工作目录 | `/home/gaosong/Agentic_Program/VLN-AVP` |
| 分支 / 上游 | `main`，跟踪 `origin/main` |
| HEAD | `a9ef90ae01c35a0f1e86e44983fc6c27a51c1303` |
| `git log --oneline -3` | `a9ef90a` / `7b062f6`（仅 2 个提交） |
| 已暂存改动 | 无 |
| 未暂存改动（M1-02B 成果） | `.gitignore`、`src/vln/client/host_client.py`、`src/vln/ipc/errors.py`、`tests/vln/test_ipc_client.py` |
| 未跟踪 | `Agent-Kernel/`、`docs/AGENT_KERNEL_SNAPSHOT.md`、两份 M1-03A 报告 `.txt` |

### 2.1 保护声明

- 未执行 `git reset` / `git clean` / 强制 checkout / rebase / merge / cherry-pick / apply。
- 未执行 `git add` / `commit` / `push` 或任何 Git 写操作。
- 未修改或删除任何现有文件；未改动 M1-02B 的未提交成果。
- 未修改独立 Agent-Kernel 克隆（`/home/gaosong/Agentic_Program/Agent-Kernel`）。
- 未重新应用 authority factory 补丁。
- 未「顺带」修复任何过时文档。
- **唯一写入：** 本次任务新建了本文档（其父目录 `docs/decisions/` 此前不存在，随本文档一并创建）。除此之外无任何文件被创建或修改。

### 2.2 与背景描述的差异（如实记录，未自行整理）

- 背景称「现有 IPC 传输不透明 `payload`，尚无 `AgentIntent`」——`CONFIRMED`，与当前源码一致。
- 背景未提及的实际情况：`docs/ARCHITECTURE.md` 引用的 Kernel 契约文件（`agent_intent.hpp`、`standards/schemas/agent_intent.schema.json` 等）在快照与独立克隆中**均不存在**（详见 §4.7）。这不影响本任务冻结，但意味着不能沿用该文档的契约假设。

---

## 3. 当前接口证据与引用

所有引用均为当前工作区实际内容。

### 3.1 IPC envelope（`src/vln/ipc/envelope.py`）

| 事实 | 证据位置 |
|---|---|
| `PROTOCOL_VERSION = "1"` | `envelope.py:33` |
| 请求行上限 `MAX_REQUEST_LINE_BYTES = 64 * 1024` | `envelope.py:37` |
| `request_id` 上限 `MAX_REQUEST_ID_CHARS = 128` | `envelope.py:40` |
| `payload` 上限 `MAX_PAYLOAD_BYTES = 1024 * 1024` | `envelope.py:43` |
| 唯一消息类型 `MESSAGE_SUBMIT = "submit"` | `envelope.py:46-47` |
| `payload` 必须是 `str` | `envelope.py:223-224` |
| `payload` UTF-8 字节数上限校验 → `payload-too-large` | `envelope.py:225-229` |
| `payload` 非空白校验 → `invalid-field` | `envelope.py:230-235` |
| 请求行整行大小先校验 → `oversize-line` | `envelope.py:254-258` |
| 校验顺序：行大小 → JSON → 字段值 | `envelope.py:246-265` |
| `is_non_blank`：至少一个非空白字符 | `envelope.py:120-123` |

### 3.2 协议契约（`protocol/v1/messages.md`）

- 请求字段表：`protocol/v1/messages.md:12-18`。
- **`payload` 为 opaque：** `protocol/v1/messages.md:18` —「Non-blank string; **opaque to the protocol**.」
- 字段映射到 Kernel 类型（未来 Host）：`protocol/v1/messages.md:28-34`。
- `payload` → `RuntimeInvocationRequest::payload` → `TaskExecutionDescriptor::payload`：`protocol/v1/messages.md:32`。

### 3.3 包发现配置（`pyproject.toml`）

```toml
[tool.setuptools]
package-dir = { "" = "src" }
packages = ["vln", "vln.ipc", "vln.client"]
```

- **`packages` 是显式白名单，非自动发现。** 新增子包 `vln.intent` **不会**自动纳入安装包。
- 证据：`pyproject.toml:16-18`。

### 3.4 测试约定（`pyproject.toml` + `tests/vln/`）

- `testpaths = ["tests"]`、`pythonpath = ["src"]`、自定义 marker `integration`：`pyproject.toml:21-25`。
- 纯 Python 单元测试位于 `tests/vln/`（`test_ipc_envelope.py`、`test_ipc_client.py`、`test_smoke.py`）。
- 现有单元测试不产生子进程，直接 `from vln.ipc import envelope`：`tests/vln/test_ipc_envelope.py:10`。

### 3.5 坐标系 / 单位 / 地图配置

经全仓检索（`src/ tests/ configs/ protocol/ docs/ runtime_host/`，关键词 `radian|meter|coordinate|heading|pose|odom|yaw|unit|drivable|parking|map frame`）：

- **未发现**任何坐标系、单位、角度方向、有效空间边界或停车场地图配置的定义或文件。
- 唯一相关命中为无关内容：`configs/README.md:18`（禁止在配置中编码物理执行参数）与 `docs/ARCHITECTURE.md:150`（"Unit tests" 措辞）。
- 结论：**尚未定义**（`UNRESOLVED`，见 §7）。

---

## 4. 证据核实（问题 1–7）

> 标记：`CONFIRMED` = 由当前源码/测试直接证实；`PROPOSED` = 本次建议；`UNRESOLVED` = 证据不足。

**Q1. `payload` 的长度、类型、编码限制？** `CONFIRMED`
- 类型必须为 `str`（`envelope.py:223-224`）。
- 非空白，至少一个非空白字符（`envelope.py:230-235`，`is_non_blank` 见 `:120-123`）。
- UTF-8 字节数 ≤ 1 MiB `MAX_PAYLOAD_BYTES`（`envelope.py:43`, `:225-229`）。
- 编码为 UTF-8（client 写入 `text.encode("utf-8")`；`payload.encode("utf-8")` 用于长度）。

**Q2. `capability_id` 与 `payload` 如何传递到 Host？** `CONFIRMED`
- `HostClient.request_line()` 将 `Request.to_line()` 的单行 JSON 写入 Host stdin（`src/vln/client/host_client.py:177-199`）。
- Host 侧解析后，`capability_id`/`payload` 原样进入执行路径；C++ Host 将 `capability_id` 作为能力标识、`payload` 作为不透明字符串传给能力边界（`runtime_host/kernel_host.cpp` 中 `ValidateRequestObject` → `ExecuteViaKernel`；`protocol/v1/messages.md:28-34`）。

**Q3. 协议是否把 `payload` 解释为 AgentIntent？** `CONFIRMED`（否）
- `protocol/v1/messages.md:18` 明确 `payload` 对协议不透明。
- `envelope.py` 只做长度/类型/空白校验，**不做任何结构或语义解析**（`envelope.py:222-235`）。
- 结论：当前协议**仅把 `payload` 当作不透明字符串传输**，未解释为 AgentIntent。

**Q4. 包结构是否适合增加 `src/vln/intent/agent_intent.py`？** `CONFIRMED`（可以）
- `src`-layout，`package-dir = {"" = "src"}`（`pyproject.toml:17`）。
- 现有兄弟子包 `vln.ipc`、`vln.client` 结构与建议一致。

**Q5. `pyproject.toml` 包发现方式？新增模块是否自动纳入？** `CONFIRMED`（**不自动纳入**）
- `packages = ["vln", "vln.ipc", "vln.client"]` 为显式白名单（`pyproject.toml:18`）。
- 因此新增 `vln.intent` **必须**手工加入该列表，否则不会被安装/打包。
- **⚠ 与任务默认假设不一致：** 任务 5.1 假设「若新增模块能自动纳入包，则不应修改配置」。此处**不能自动纳入**，故修改 `pyproject.toml` 是**必要**的（见 §5.1）。

**Q6. 测试约定？新增意图契约测试放在哪里？** `CONFIRMED`
- 纯逻辑单元测试放 `tests/vln/`；命名 `test_*.py`；`pytest` 的 `pythonpath=["src"]` 已使 `import vln.*` 可用（`pyproject.toml:22`）。
- 建议新增 `tests/vln/test_intent.py`（与 `test_ipc_envelope.py` 同级、同风格）。

**Q7. 是否已定义坐标系/单位/角度方向/空间边界/地图配置？** `CONFIRMED`（否）
- 全仓检索无任何定义或配置文件（§3.5）。→ 坐标语义为 `UNRESOLVED`（§7）。

---

## 5. 拟冻结决策（逐项状态）

> 状态取值：`ACCEPTED`（本次冻结）/ `NEEDS_ADJUSTMENT`（需按证据调整后冻结）/ `UNRESOLVED`（不能冻结）。

### 5.1 模块边界 — `ACCEPTED`（含一处 `NEEDS_ADJUSTMENT`）

冻结 M1-03B1 新建以下文件：

| 文件 | 职责 |
|---|---|
| `src/vln/intent/__init__.py` | 导出 `AgentIntent`、`AgentIntentError` 家族与常量 |
| `src/vln/intent/agent_intent.py` | `AgentIntent` 数据模型、校验、`from_payload()/to_payload()` |
| `tests/vln/test_intent.py` | §11.2 的最小测试集 |

**`NEEDS_ADJUSTMENT`：** 必须修改 `pyproject.toml`，将 `packages` 由
`["vln", "vln.ipc", "vln.client"]` 改为
`["vln", "vln.ipc", "vln.client", "vln.intent"]`。
**依据：** `pyproject.toml:18` 为显式白名单（Q5 `CONFIRMED`）。这不是「为了形式」，而是功能必需。本任务不执行该修改。

### 5.2 最小意图模型 — `ACCEPTED`

`AgentIntent v1` 字段（严格集合，不接受未定义字段）：

| 字段 | 类型 | 必需 | 约束 |
|---|---|---|---|
| `intent_id` | string | 是 | 非空且非空白（复用 `is_non_blank` 语义）；长度 ≤ **128** 字符 |
| `action` | string | 是 | v1 仅允许 `"parking.move"` |
| `target` | object | 是 | 见 §6.2，字段严格 |
| `contract_version` | string | 是 | **严格等于字符串 `"1"`**（数字 `1` 拒绝） |

- **字段集合严格：** 顶层与 `target` 内均拒绝未定义字段。
- **必需字段缺失即拒绝。**
- **未知 `action` 拒绝。**
- **`intent_id` 长度上限 = 128 的理由：**（a）与现有 `MAX_REQUEST_ID_CHARS = 128`（`envelope.py:40`）保持一致的约定；（b）为 `intent_id` 提供有界输入，避免无上限字符串。此为 `PROPOSED` 依据（一致性 + 有界性），非强证据；评审可调整该数值，但不得取消「必须有明确上限」这一要求。
- **不把任意模型文本直接视为可执行意图：** `AgentIntent` 只能由结构化字段构造，或由 `from_payload()` 解析得到，二者都经同一校验器。
- **三类失败必须可区分**（见 §8.3）：解析失败（`AgentIntentParseError`）、字段校验失败（`AgentIntentValidationError`）、序列化失败（`AgentIntentSerializationError`）。

### 5.3 坐标约定 — `ACCEPTED`（语法/数值部分）+ `UNRESOLVED`（地图语义部分）

**冻结（语法与数值契约，`ACCEPTED`）：**

| 项 | 约定 | 状态 |
|---|---|---|
| `target.x`、`target.y` | 有限数值（int/float，非 bool），单位 **米** | `PROPOSED`（单位无既有证据） |
| `target.heading` | 有限数值，单位 **弧度** | `PROPOSED` |
| heading 正方向 | 从 +X 轴朝 +Y 轴**逆时针**为正 | `PROPOSED` |
| 规范化范围 | `[-π, π)`（半开区间） | `PROPOSED` |
| 坐标系名 | 停车场模拟器 `map` 坐标系 | `PROPOSED`（模拟器尚不存在） |

**`UNRESOLVED`（不得虚构）：**

- **`x`/`y` 的有效空间边界：** 现无地图/边界文件（§3.5），**不得给出任何固定 x/y 数值范围**。地图边界属**后续场景配置**责任，本阶段不冻结具体数值。
- **坐标系 `map` 的实际定义**（原点、轴向）依赖尚不存在的模拟器，故坐标系名称虽被 `PROPOSED`，其精确数学定义 `UNRESOLVED`。

**必须区分的两类有效性（本阶段冻结其边界）：**

1. **语法与数值有效性**（本任务负责）：字段存在、类型正确、数值有限、heading 可规范化。
2. **目标是否位于实际地图可行驶区域**（本任务**不**负责）：属路径规划/场景校验。

**本阶段不实现**路径规划、碰撞检查或可达性检查。

**冲突说明：** 未发现与上述约定冲突的现有证据（因现无任何坐标约定），故无最小调整项。

### 5.4 数值验证与 JSON 序列化 — `ACCEPTED`

冻结规则（可执行、无歧义）：

1. `x`、`y`、`heading` 必须是**有限数值**。
2. **拒绝 bool 冒充数值：** 校验必须在数值范围检查**之前**用 `type(v) is int or type(v) is float`（或等价方式），因为 Python 中 `isinstance(True, int) is True`。`True`/`False` 一律拒绝。
3. **拒绝 `NaN` / `Infinity` / `-Infinity`：** 解析端与构造端都必须拒绝。
4. **解析端：** `json.loads` 默认接受 `NaN`/`Infinity`，故必须传入 `parse_constant=` 回调使其**抛错**；同时在数值校验层再做一次 `math.isfinite()` 检查（双保险）。
5. **序列化端：** 必须使用 `json.dumps(..., allow_nan=False, separators=(",", ":"), ensure_ascii=False)`；若存在非有限数值，`json.dumps` 抛 `ValueError`，包装为 `AgentIntentSerializationError`。
6. **解析端与序列化端都必须有非有限数值拒绝的测试**（§11.2 第 9、10 项）。

**heading 规范化（冻结，单一化点）：**

- **决策：规范化（normalize），不拒绝。** 任意**有限** heading 都被接受并规范化到 `[-π, π)`。
- **规范化发生点：构造对象时（对象构造器内）**，是唯一规范化点。`from_payload()` 解析路径最终也调用同一构造器，因此构造与解析得到同一结果；`to_payload()` 序列化时直接写出已规范化值，**不再二次变换**。
- **精确规则：** `h_norm = ((h + math.pi) % (2 * math.pi)) - math.pi`，结果落在 `[-π, π)`。
- **边界行为（明确）：**
  - `h = π` → `h_norm = -π`（`π` **映射到** `-π`）。
  - `h = -π` → `h_norm = -π`（`-π` **保留**）。
  - `h = 3π/2` → `h_norm = -π/2`。
  - `h = -3π/2` → `h_norm = π/2`。
  - 因采用规范化，**不存在**「有限但越界 heading 被拒绝」的情形；只有**非有限** heading 才被拒绝。
- **为何选规范化而非严格拒绝：** 角度具周期性，等价值不应因表示形式（如 `3π/2` 与 `-π/2`）而失败；规范化是纯数据契约归一化，无损。**替代方案（严格拒绝超范围 heading）本次不采用**，评审若改选此项，须同时改写 §11.2 第 11 项测试。

### 5.5 IPC 接口边界 — `ACCEPTED`

- **`AgentIntent` 自身负责校验与 JSON 序列化。** 序列化后的 JSON 字符串通过现有 IPC `payload` 字段传输。
- **不改变 IPC envelope 格式；不改变协议版本**（仍为 `"1"`）。
- **`intent_id` ≠ IPC `request_id`：** `intent_id` 标识一次语义意图（Intelligence 侧）；`request_id` 是发送时分配的 IPC 关联标识。二者不同概念（详见 §9、§10）。
- **不宣称**幂等、去重、恰好执行一次、失败后自动重试等保证（与 `protocol/v1/messages.md:96-97` 一致）。
- **`capability_id` 职责（冻结）：固定为 `"parking.move"`，且必须与 `action` 一致。** 不引入动态 action→capability 注册机制。
- **明确：本阶段只冻结契约。** 不代表 Host 已注册 `parking.move`，也不代表存在可执行的泊车能力。（现状：Host 仅注册 `test.echo`。）

### 5.6 测试设计 — `ACCEPTED`

见 §11.2，共 14 项，全部映射到明确契约要求。

---

## 6. 最终字段定义与类型约束

### 6.1 `AgentIntent v1`（顶层）

```
AgentIntent {
  contract_version: str  == "1"          # 严格字符串，数字 1 拒绝
  intent_id:        str  non-blank, len <= 128
  action:           str  == "parking.move"   # v1 唯一取值
  target:           Target
}
# 严格：拒绝任何未列出的顶层字段
```

### 6.2 `Target`

```
Target {
  x:        int|float   finite, 非 bool     # 单位: 米   (单位语义 PROPOSED)
  y:        int|float   finite, 非 bool     # 单位: 米   (单位语义 PROPOSED)
  heading:  int|float   finite, 非 bool     # 单位: 弧度 (单位语义 PROPOSED)
}
# 严格：拒绝任何未列出的 target 字段
# heading 构造时规范化为 [-π, π)
# x/y 的地图边界校验: UNRESOLVED, 本阶段不做
```

### 6.3 反序列化到 `payload` 的线上形态（示例，非最终字节）

```json
{"contract_version":"1","intent_id":"intent-0001","action":"parking.move","target":{"x":1.5,"y":-2.25,"heading":0.0}}
```

---

## 7. 坐标系、单位、heading 规范化规则

| 项 | 冻结内容 | 状态 |
|---|---|---|
| 坐标系 | 停车场模拟器 `map` 坐标系 | `PROPOSED`（精确数学定义 `UNRESOLVED`） |
| x/y 单位 | 米 | `PROPOSED`（无既有证据） |
| heading 单位 | 弧度 | `PROPOSED` |
| heading 正方向 | 由 +X 轴朝 +Y 轴逆时针为正 | `PROPOSED` |
| heading 规范化 | 构造时归一化至 `[-π, π)`，公式见 §5.4 | `ACCEPTED` |
| 角度边界 | `π`→`-π`；`-π`→`-π`；`3π/2`→`-π/2` | `ACCEPTED` |
| x/y 有效空间边界 | **尚未定义**，属后续场景配置 | `UNRESOLVED` |
| 地图/模拟器 | **尚不存在** | `UNRESOLVED` |

> 上述 `PROPOSED` 项**不是**项目既有约定，而是本任务建议冻结的 v1 契约；在 M1-03B1 落地前如有真实模拟器/地图证据，应以其为准并回改本文档。

---

## 8. JSON 解析与序列化规则

### 8.1 解析（`from_payload(text: str) -> AgentIntent`）

1. `json.loads(text, parse_constant=<raise>)` —— 使 `NaN`/`Infinity`/`-Infinity` 在解析阶段即失败 → `AgentIntentParseError`。
2. 顶层必须是 JSON object，否则 `AgentIntentParseError`。
3. 字段校验（必需字段、未知字段、类型、`action`、`contract_version`、`intent_id`、数值有限性/非 bool、`target` 未知字段）→ `AgentIntentValidationError`。
4. 通过后构造 `AgentIntent`（构造器内规范化 heading）。

### 8.2 序列化（`to_payload() -> str`）

- `json.dumps(obj, allow_nan=False, separators=(",", ":"), ensure_ascii=False)`。
- `allow_nan=False` 确保**不输出**非标准 JSON 数值；遇到非有限值抛 `ValueError` → 包装为 `AgentIntentSerializationError`。
- 因为构造器已保证数值有限，序列化端的非有限值分支理论上不可达，但仍保留为防御性边界。

### 8.3 三类失败的区分（冻结）

| 失败类别 | 异常 | 触发点 |
|---|---|---|
| 解析失败 | `AgentIntentParseError` | 非合法 JSON / 顶层非 object / 非标准数值常量 |
| 字段校验失败 | `AgentIntentValidationError` | 缺字段、未知字段、类型错误、未知 action、版本不符、空白 intent_id、非有限或 bool 数值 |
| 序列化失败 | `AgentIntentSerializationError` | 序列化时遇到不可表示为标准 JSON 的值（防御性） |

（三者建议共同继承一个 `AgentIntentError` 基类，符合现有 `vln.ipc.errors` 的层次风格。）

---

## 9. `action` 与 `capability_id` 的关系

- **`action`** 是意图语义，位于 `AgentIntent` 内，v1 唯一取值 `"parking.move"`。
- **`capability_id`** 是 IPC 请求字段（`envelope.py` / `protocol/v1/messages.md:17`），v1 **固定为 `"parking.move"`，且必须与 `action` 一致**。
- **不引入**动态 action→capability 映射或注册机制。
- **现状提示（`CONFIRMED`）：** C++ Host 当前仅注册 `test.echo`（`runtime_host/kernel_host.cpp`），**未注册** `parking.move`。因此当前若发送 `capability_id="parking.move"` 将得到 `capability-not-found`。本任务不注册该能力，也不声称其可执行。

---

## 10. IPC envelope 兼容性分析

- **格式兼容：** `AgentIntent.to_payload()` 返回 `str`，满足 `payload` 必须为 `str`（`envelope.py:223-224`）；序列化结果非空白（含 `{}` 结构），满足非空白校验（`:230-235`）。**无需修改 envelope。**
- **长度约束（`CONFIRMED`，关键）：**
  - `payload` 字节上限 = 1 MiB（`envelope.py:43`, `:225-229`）。
  - **但整行 JSON 上限 = 64 KiB**（`MAX_REQUEST_LINE_BYTES`，`envelope.py:37`, `:254-258`），且该校验在 payload 校验**之前**执行。
  - 因此**实际约束是 64 KiB 行上限**（扣除 envelope 其余字段与引号转义开销后更小），而非 1 MiB。序列化后的 `AgentIntent` 约数百字节，**远低于两者**；但这只是对当前量级的观察，**不等于**「任意大小的 payload 都与协议兼容」。
- **兼容性结论（有边界）：** 冻结后的 `AgentIntent` JSON 与现有 IPC 的 `payload` 字段**在协议结构上兼容**（可作为不透明字符串传输）；但**整个请求仍受现有请求行长度上限约束**。**超出该上限的请求会由现有 envelope 的长度检查确定性拒绝**（`oversize-line`，`envelope.py:254-258`；先于 payload 校验执行），**不会被静默截断或部分解析**。本次决策**不修改**该长度限制，也**不修改** envelope 格式、协议版本或错误语义。M1-03B1 应按现有 envelope 规则进行 payload 兼容性测试（见 §11.2 第 12 项）。
  - **建议（有证据、非强制改协议）：** M1-03B0/B1 不对 payload 增设新上限；如需上限，应复用现有 64 KiB 行约束作为唯一依据，**不得凭空新增或修改协议常量**。
- **版本兼容：** 不修改 `PROTOCOL_VERSION`（仍 `"1"`）。`contract_version` 是 **AgentIntent 自身**的契约版本，与 IPC 协议版本是**两个独立概念**（`AgentIntent` 内 `"1"` 不代表 IPC 版本）。

---

## 11. M1-03B1 文件清单与测试清单

### 11.1 文件清单（M1-03B1 直接执行）

| 动作 | 文件 | 说明 |
|---|---|---|
| 新建 | `src/vln/intent/__init__.py` | 导出公共符号 |
| 新建 | `src/vln/intent/agent_intent.py` | 模型 + 校验 + 序列化 + 异常族 |
| 新建 | `tests/vln/test_intent.py` | §11.2 测试集 |
| **修改** | `pyproject.toml` | `packages` 追加 `"vln.intent"`（§5.1 必需） |

**不改动：** `envelope.py`、`protocol/v1/messages.md`、任何 C++/Kernel 文件。

### 11.2 最小测试清单（14 项）

1. 合法 `AgentIntent` 的构造与序列化。
2. 合法 JSON 的解析与**往返一致性**（`from_payload(to_payload()) == original`）。
3. 必需字段缺失被拒绝（逐个字段参数化）。
4. 未知字段被拒绝（顶层与 `target` 内各一）。
5. 未知 `action` 被拒绝。
6. `contract_version` 类型错误（数字 `1`）或版本不符被拒绝。
7. 空白或无效 `intent_id` 被拒绝；超过 128 字符被拒绝。
8. `bool` 被用作数值（`x`/`y`/`heading`）被拒绝。
9. `NaN` / `Infinity` / `-Infinity` 在**解析**与**构造**环节被拒绝。
10. **序列化端**：`allow_nan=False` 生效，非有限数值导致 `AgentIntentSerializationError`。
11. heading 边界与规范化：`π→-π`、`-π→-π`、`3π/2→-π/2`、`-3π/2→π/2`，且结果 ∈ `[-π, π)`。
12. `to_payload()` 的结果能通过现有 `envelope.parse_request_line` 的请求校验（作为 `payload` 传入）。
13. `intent_id` 不被误当作 IPC `request_id`（构造合法 `Request`，断言两者独立、且 `intent_id` 不参与 `request_id`）。
14. 冻结的边界值均有对应边界测试（`intent_id` 长度 128/129，heading 边界；如后续新增范围常量，同步补测）。

---

## 12. 不属于当前任务的事项（再次声明）

不实现 `AgentIntent`、不写 M1-03B1 代码、不改 `envelope.py`/`messages.md`/`pyproject.toml`、不改 C++ Host/Kernel/Capability/`ExecutionResult`、不注册 `parking.move`、不实现模拟器/路径规划/车辆控制、不接入模型、不处理 K0 治理、不修复 `ARCHITECTURE.md`、不转 submodule、不做 Git 写操作。

---

## 13. 风险、待解决问题及是否阻碍 M1-03B1

| # | 问题 | 状态 | 是否阻碍 M1-03B1 | 最小解决办法 |
|---|---|---|---|---|
| R1 | `pyproject.toml` 为显式包白名单 | `CONFIRMED` | **否**（已知如何修） | M1-03B1 修改 `packages` 追加 `vln.intent` |
| R2 | 坐标单位/坐标系语义无既有证据 | `UNRESOLVED` | **否**（数据契约可先行冻结为 `PROPOSED`） | 采用 §5.3/§7 的 `PROPOSED` 约定；待模拟器出现后回改 |
| R3 | x/y 地图有效边界未定义 | `UNRESOLVED` | **否**（本阶段不做边界校验） | 交由后续场景配置，届时补边界测试（§11.2 第 14 项） |
| R4 | heading 规范化 vs 严格拒绝 | 已冻结（规范化） | **否** | 已冻结；如评审改选严格拒绝，需同步改测试第 11 项 |
| R5 | Host 未注册 `parking.move` | `CONFIRMED` | **否**（本阶段不要求执行） | 后续 Capability 任务处理；本阶段仅契约 |
| R6 | `docs/ARCHITECTURE.md` 契约引用过时 | `CONFIRMED` | **否** | 不在本任务修复；设计时以本文档与实际源码为准 |
| R7 | `intent_id` 128 上限的依据为约定而非强证据 | `PROPOSED` | **否** | 采用该值并记录依据；评审可调整数值 |

**无阻碍项。** 全部 `UNRESOLVED` 项均不影响「冻结数据契约并实现校验/序列化」。

---

## 14. 最终结论

**`M1-03B0_READY_FOR_REVIEW`**

- 已冻结：模块边界（§5.1）、最小意图模型（§5.2）、坐标语法与数值契约（§5.3 冻结部分）、数值验证与 heading 规范化（§5.4）、IPC 边界（§5.5）、测试集（§5.6/§11.2）、文件清单（§11.1）。
- 明确 `UNRESOLVED`：坐标系精确数学定义、x/y 单位语义的既有依据、地图有效边界、模拟器是否存在（§7、§13 R2/R3）。
- 唯一必需的非代码改动：`pyproject.toml` 追加 `vln.intent` 到 `packages`（§5.1、§13 R1）。
- 本状态仅表示**决策文档已形成、可独立审查**；不代表已通过独立评审，也不代表 `AgentIntent` 已实现或泊车链路可运行。
