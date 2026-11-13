# M1-VLN-REAL-MODEL-05B-R5-EXEC — 本地服务免 Key 配置纠正与真实推理验证（结果记录）

- 任务：`M1-VLN-REAL-MODEL-05B-R5-EXEC`
- 时间：2026-10-16（本会话；事件时刻 `17:13`–`17:14 CST`）
- 工作目录：`/home/gaosong/Agentic_Program/VLN-AVP`（分支 `main`，HEAD `a9ef90a`）
- 本文件为新建（写入前已确认不存在；未覆盖任何历史报告）

---

## 1. 最终状态

| 维度 | 状态 |
|---|---|
| **服务配置纠正** | **`SERVICE_CONFIG_CONFIRMED`** |
| **真实推理** | **`REAL_INFERENCE_ACCEPTED`** |
| 客户端代码 | 本任务**未修改**（沿用 R4 的 `CODE_FIX_ACCEPTED`，mtime 停留 `16:53`，早于本任务） |

- 401 原因：**已由证据确认**（不是推测）——见 §3。
- 真实请求次数：**1**（无重试、无备用 endpoint、无第二种认证方式、无 Mock）。
- 真实 assistant 输出：**已获得**（见 §7，逐字记录）。
- `parse_model_output()`：**已执行**；`AgentIntent.from_payload()`：**已执行并通过**。

**该状态仅表示：真实文本推理 + 既有解析与权威 `AgentIntent` 校验成功。** 不代表真实图像/视觉导航成功，也不代表 Agent-Kernel 执行闭环或车辆控制成功。

---

## 2. 服务端鉴权逻辑确认（`/home/gaosong/taichu_server/server.py`）

| 项 | 位置 | 逻辑 |
|---|---|---|
| `API_KEY` 初始化 | `server.py:53` | `API_KEY = os.getenv("API_KEY", "")` —— 服务从**自身进程环境**读取，缺省为空串 |
| `check_auth()` | `server.py:134-141` | `if not API_KEY: return`（**API_KEY 为空则完全不鉴权**）；否则取 `Authorization`、去掉 `Bearer ` 前缀后与 `API_KEY` 比较，不等则 `raise PermissionError("Invalid API key")` |
| 401 生成路径 | `server.py:409`、`:495` | 捕获该异常后返回 `{"error": {"message": str(e), "type": "auth_error"}}` + `status_code=401` |

与 R4 报告所述一致；本任务未修改服务端任何代码。

---

## 3. 当前服务的实际启动方式（非敏感信息）与 401 原因

| 项 | 观测 |
|---|---|
| 监听进程（重启前） | pid **3425359**，user `gaosong`，`PPID=1`，`cmd=/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python server.py`，`server.pid` 内容一致 |
| 启动来源 | 项目自带启动脚本 `/home/gaosong/taichu_server/start.sh`（mtime `13:55:25`，进程启动 `13:55:29`，吻合）；用 `nohup` 后台启动后被 init 收养 |
| 服务管理器 | **无** systemd/其他管理器单元（`/etc/systemd/system` 无相关单元）；crontab 仅有一条 `@reboot sleep 25 && bash .../start.sh`（仅开机触发，非周期性重启） |
| 启动脚本中的鉴权设置 | `start.sh` 有 **2 处** `API_KEY`：① 注释「如需临时关闭鉴权：…」；② 生效行 `export API_KEY=${...}`（**形式为 shell 展开**，即从**启动该脚本的 shell 环境**继承，可能带默认值） |

**结论（类别 A/B）：** 服务并非"不需要 Key"，而是 **`start.sh` 在启动时显式 `export` 了非空的 `API_KEY`**（值来自运行 `start.sh` 的那个 shell 环境或其展开默认值）。因此 `check_auth` 进入校验分支，R4 那次无 `Authorization` 头的请求被判 `Invalid API key` → HTTP 401。这与"预期本地免 Key"不一致的**根因就是该启动配置项**，无需归入类别 C/D。

**凭据保密**：全程**未**读取/输出任何 `API_KEY` 值；未访问 `/proc/<pid>/environ`；未搜索命令历史、日志或凭据文件；上表的 `API_KEY` 形式判定仅用**计数式**正则探测（如 `grep -cE`），不含任何值。

---

## 4. 修改了哪一个配置项，以及为什么

**唯一修改的文件**：`/home/gaosong/taichu_server/start.sh`（仓库外、本项目自带启动脚本）

- 改动：把生效行 `export API_KEY=${...}` 改为 **`export API_KEY=`（空）**，使服务启动时 `API_KEY` 为空、`check_auth` 直接放行——即脚本注释中自述的"临时关闭鉴权"形态。
- 原因：按任务要求让**预期的本地免 Key 服务**生效，而不是让客户端绕过 401（客户端本就不发送认证头）。
- **可恢复性（§4.2.3）**：原行**原样保留**为紧邻的注释行，并另存带时间戳备份 `start.sh.r5-backup-20261016-171330`；恢复带 Key 模式只需去掉注释行首的 `# `、注释空赋值行。文件权限 `755`、`bash -n` 语法检查通过。
- **保密性**：编辑以"值无关"方式完成（按行首模式整体替换并用 `&` 原样保留），全过程**未**将任何 `API_KEY` 值写入命令、输出、报告或日志。

修改前后校验（计数式）：

| 检查 | 修改前 | 修改后 |
|---|---|---|
| 生效的非空 API_KEY 赋值 | 1 | **0** |
| 生效的空 API_KEY 赋值 | 0 | **1**（`start.sh:17 export API_KEY=`） |
| 文件中 API_KEY 出现次数 | 2 | 3（新增被注释的原行） |
| `bash -n start.sh` | — | OK |

未修改：模型权重与模型目录、推理参数、监听端口/HOST、`server.py`、`server_client.py`、`parse_model_output`/`AgentIntent`、其他任何服务或应用、`Agent-Kernel`。未执行任何 Git 写操作。

---

## 5. 是否重启服务，重启前后进程状态

**是**，使用项目自带脚本 `stop.sh` → `start.sh`（未启动第二个并行实例；先卸载再加载）。

| 时刻 | PID | 监听 8100 | GPU 占用 | 说明 |
|---|---|---|---|---|
| 重启前 | 3425359 | 是（`0.0.0.0:8100`） | 15296 / 9189 MiB | R4 起的原实例；**0 个** 建立连接（无进行中推理），CPU 4.1% |
| 停止后 | — | **否** | 88 / 1123 MiB | `stop.sh` 发送 SIGTERM，pidfile 移除，模型显存释放 |
| 启动后 | **3910404** | 是（`0.0.0.0:8100`） | 12570 / 8145 MiB | 仅此一个 `server.py` 实例 |

进程身份：新 pid 3910404，`server.pid` 已更新，`pgrep -af server.py` 恰 1 条。旧 pid 3425359 已不存在。

## 6. 服务是否就绪

**是。** 用服务自带健康检查（`status.sh` 同款）：`curl -s -m 5 http://127.0.0.1:8100/health`

```
{"status":"ok","model":"ZDTaichu5.0-9B","model_path":"/home/gaosong/models/ZDTaichu5.0-9B","device":"cuda:0",
 "device_map":{... vision_model:0 ... layers.16-31:1 ...},"dtype":"torch.bfloat16"}
```

约 **20 秒**完成加载即就绪（`/health` 无鉴权）。未反复轮询调试；未出现 401 循环。

---

## 7. 真实推理：请求次数、原始输出与解析结果

### 7.1 请求

- 使用现有 `ZDTaichuServerBackend`，endpoint `http://127.0.0.1:8100/v1/chat/completions`；
- `VLN_ZDTAICHU_API_KEY` **未配置**，请求**不携带 `Authorization` 头**；
- 参数：`max_new_tokens=128`、`temperature=0.0`、`enable_thinking=False`、超时 `60s`；
- 输入：`PreparedObservation(text=...)` 文本停车场场景（车辆位于模拟停车场通道、P-07 车位在前方略左、**无相机图像**）+ 指令要求输出契约规定的紧凑 JSON；
- **请求次数：1**（无重试）。耗时 `4.35s`，无异常。

**恰好一次的外部佐证**：`server.log` 的 `chat/completions` 记录数 `29 → 30`；服务 pid 全程为 3910404，未再重启。

### 7.2 真实 assistant 原始输出（逐字，未做任何修补）

```
{
  "contract_version": "1",
  "intent_id": "parking.move_to_P07",
  "action": "parking.move",
  "target": {
    "x": -1,
    "y": 2,
    "heading": 15
  }
}
```

（输出为多行缩进 JSON；契约允许单一 JSON 对象周围的空白，故不影响解析。）

### 7.3 `parse_model_output()` 是否执行：**是**

该原始字符串**未经任何修改**直接传入 `vln.intent.model_output.parse_model_output`：

```
PARSE_OK: AgentIntent 1 parking.move_to_P07 parking.move -1 2 2.4336293856408275
```

- 解析层：通过（单一 JSON 对象，无重复键、无非标准常量）；
- 形状层：字段恰为 `contract_version`/`intent_id`/`action`/`target`；
- 校验层：委派 `AgentIntent.from_payload()` 通过。

### 7.4 `AgentIntent` 校验结果：**通过**

- `AgentIntent.from_payload(原始字符串)` 成功，且与 `parse_model_output` 的返回对象**相等**（`AUTHORITATIVE_OK: True`）；
- 字段：`contract_version="1"`、`intent_id="parking.move_to_P07"`、`action="parking.move"`、`target.x=-1`、`target.y=2`；
- `heading` 由**权威层**做角度归一化：模型输出 `15` → `2.4336293856408275`（即 `15 - 4π`，落在 `[-π, π)`）。这是既有契约规定的规范化行为，**不是**人工修补。

**未做**：手工修改模型输出、补猜 `target` 数值、删字段、放宽 schema、修改 `AgentIntent` 契约、解析失败后重新请求模型。

## 8. 各层级状态的明确区分

| 层级 | 本次状态 |
|---|---|
| 真实模型推理（文本） | **成功 1 次**，通过既有解析与权威校验 |
| Mock / Stub 测试 | R4 的 46 项客户端离线测试（**不代表**真实服务成功，仅作回归证据） |
| 文本输入验证 | **已完成**（本报告 §7） |
| 真实图像输入验证 | **未执行**（本次为纯文本观测） |
| Agent-Kernel 执行验证 | **未执行**，不在本任务范围 |

## 9. 测试

本任务**未修改客户端代码**（mtime 证据见 §1），故按 §8 未重复运行全套离线测试；离线结论沿用 R4 实测记录（客户端 46 passed、`tests/vln` 352 passed、全仓 375 passed / 40 skipped）。

针对服务配置变更，按 §8 逐项验证：服务启动行为符合预期（§6 就绪）；客户端在无 Key 下不发送 `Authorization`（`credential_configured: False` 且请求成功，R4 测试 46 项亦固化该行为）；服务不再因缺少客户端 Key 返回 401（本次请求成功）。

---

## 10. 仍然存在的阻塞项 / 遗留风险

1. **暴露面与免 Key 的组合（需负责人关注）**：重启用的是服务自身配置 `HOST=0.0.0.0`，即服务监听 `0.0.0.0:8100`；改为免 Key 后，**该推理端点在局域网内可被未认证调用**。任务明确要求不扩大修改范围、且已记录该暴露问题属另一事项，故本次**未**改动 HOST/PORT。建议后续择一：把监听改回 `127.0.0.1`，或恢复带 Key 模式（§4 的恢复步骤）。客户端侧仍只允许 `127.0.0.1`。
2. **R4 文档前提已纠正**：R4 任务书写"本地服务不需要 API Key"，实际是 `start.sh` 显式导出；现已与"免 Key"预期一致（`start.sh` 注释与备份保留了带 Key 模式的恢复方式）。
3. **`@reboot` cron**：开机仍会执行 `start.sh`；因该脚本现为空 `API_KEY` 启动，重启后仍是免 Key 模式（行为一致）。
4. 进程级代理变量经 `getproxies()` 引入 `ProxyHandler` 的潜在凭据外带路径（当前环境无代理变量）——沿用 R2/R4 记录，未修。

## 11. 是否可以进入真实图像输入阶段

**具备前置条件，但不应在本任务顺带开始。** 本次已打通"文本观测 → 真实模型 → 原始输出 → 既有解析 → 权威 `AgentIntent` 校验"的完整链路，说明模型能够按要求产出契约 JSON。但真实图像输入还需：图像输入路径（`ZDTaichuServerBackend` 当前显式拒绝内存图像，服务器需 URL/path/base64）、图像资产与用例、以及新的任务授权。建议作为独立任务启动。

---

## 12. 声明

本次**未**：读取、输出或写入任何凭据值（含认证头），未访问 `/proc/<pid>/environ`，未搜索密钥；发送超过 **1** 次真实推理请求（无重试/无备用 endpoint/无第二种认证）；重启第二个并行实例（先停后启，同一时刻仅 1 个 `server.py`）；修改模型权重或模型目录、推理参数、监听端口/HOST、`server.py`、客户端源码、解析器或 `AgentIntent` 契约；下载/复制模型；执行 Host/Runtime/Capability/真实车辆控制；执行任何 Git 写操作（含 add/commit/push/reset/clean）；修改或推送 `hillrock2026/Agent-Kernel`。

本次写入：`/home/gaosong/taichu_server/start.sh`（1 处赋值置空，原行保留为注释）及其备份 `start.sh.r5-backup-20261016-171330`、本报告、仓库外一次性脚本 `/tmp/vln-r4-check/one_real_inference.py`（复用）。`VLN-AVP` 工作区内既有未提交工作（已跟踪 8 文件 diff 763/13）与 `Agent-Kernel/` 未被触碰。
