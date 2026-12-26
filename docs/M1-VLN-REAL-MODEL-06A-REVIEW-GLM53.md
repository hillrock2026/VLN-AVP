# M1-VLN-REAL-MODEL-06A-REVIEW（GLM-5.3 独立评审）

评审对象：DeepSeek 执行报告 `docs/M1-VLN-REAL-MODEL-06A-RESULT.md` 及其对应改动
（`src/vln/vlm/image_input.py`、`src/vln/vlm/server_client.py`、`src/vln/vlm/__init__.py`、
`tests/vln/test_image_input.py`、`tests/vln/test_server_client.py`、
`tests/integration/test_taichu_image_smoke.py`）。

评审方式：只读源码与差异核查、独立执行测试、独立计算图片哈希、对照
`taichu_server/server.py` 核实协议。本次评审未向真实模型服务发送任何请求
（`VLN_ZDTAICHU_IMAGE_SMOKE` 未设置，已验证），未修改任何文件（本报告除外）。

---

## 1. 最终裁决：`ACCEPTED_WITH_NOTES`

**工程实现（A）通过；自动化测试（B）通过且数字与报告完全一致；真实多模态导航功能（C）未通过。**

理由：

- 代码实现正确、克制，完整复用文本路径的传输与安全约束，未绕过或放宽既有契约链路；
- 全部测试数字独立复现（99 / 297 / 428+45 / 5 skipped），关键断言确实把请求体中的
  Base64 解码回原始文件字节比对，而非仅检查字段存在；
- 图片送达证据的采集机制针对实际发送的请求（包装并调用真实 opener），磁盘文件
  SHA-256 与报告记载一致（独立计算核实）；
- 模型表现出基本的图像条件化感知（立柱字母 C / A 对照正确），但导航输出退化为
  模板回显加 `(0, 0, 0)`，两场景无差异，**真实图像导航输出不可用**。

本次交付目标界定为"多模态接入及验证链路"时验收成立；DeepSeek 将导航结果判为
失败是诚实且正确的，不得以整体 `ACCEPTED` 掩盖。真实导航功能**未通过**。

## 2. 工程实现检查结果（A：通过）

| 检查项 | 结论 | 依据 |
|---|---|---|
| 按内容判定 MIME | 通过 | `image_input.py:81-96` 魔数嗅探（PNG/JPEG/GIF/WEBP），扩展名从不参与；`test_image_input.py:70-78` 双向伪装用例 |
| 边界输入全部失败关闭 | 通过 | URL/目录/缺失/空文件/超大/不可读/非路径各有独立 `ImageInputError`（`image_input.py:131-196`）；`ImageInputError` 继承 `ModelCallError`，沿用既有失败处理 |
| 图片+指令同一请求、顺序正确 | 通过 | `build_image_messages()`（`server_client.py:181-205`）：单条 user 消息，`[image_url, text]`，指令原文逐字保留 |
| 消息格式与服务实现相符 | 通过 | 对照 `taichu_server/server.py:144-177`：`image_url` 部件被接受，`data:` URI 经 base64 解码进 Pillow；仅用 `data:` 形式，不让服务端发起网络抓取或读服务端文件系统 |
| 沿用既有安全约束 | 通过 | `generate_image()` 复用 `_checked_endpoint`/`_optional_api_key`/`_build_payload`/`_post_once`/`_assistant_content`；endpoint 白名单、拒重定向、单次请求、可选凭据全部与文本路径同源（`server_client.py:371-395`） |
| 文本路径无回归 | 通过 | diff 中 `generate()` 方法体未改动（仅模块 docstring 与新增函数）；全套既有测试通过；`test_the_text_path_still_refuses_in_memory_images` 显式确认未放宽 |
| 契约链路未绕过、未重复实现 | 通过 | `src/vln/intent/` 无任何 diff；`parse_model_output` 语义未变——`<think>` 前缀、纯文本、空文本在新增测试中均断言仍抛 `ModelOutputParseError` |
| 凭据不泄漏 | 通过 | 证据描述与 `repr` 不含 Base64（`data_uri` 字段 `repr=False`）；错误信息只含状态码与服务端 `error.message`；新增测试断言密钥标记不出现 |

## 3. 实际执行的测试命令与结果（B：通过）

解释器 `/home/gaosong/anaconda3/bin/python`（3.13.5，pytest 8.3.4），仓库根目录执行，
`pyproject.toml` 的 `pythonpath=["src"]` 生效，无需安装：

| 命令 | 我的独立结果 | 报告声称 |
|---|---|---|
| `python -m pytest tests/vln/test_image_input.py tests/vln/test_server_client.py -q` | **99 passed** | 99 passed ✓ |
| 同上 + `test_model_output/test_intent/test_vlm_model_client/test_zdtaichu_client/test_zdtaichu_backend -q` | **297 passed** | 297 passed ✓ |
| `python -m pytest -q` | **428 passed, 45 skipped** | 428 passed, 45 skipped ✓ |
| `python -m pytest tests/integration/test_taichu_image_smoke.py -q -rs` | **5 skipped**（门控未设为 1） | 5 skipped ✓ |

覆盖核查（对照任务要求的 8 项）：同请求、MIME+Base64、字节一致、路径与指令校验、
HTTP 错误/超时/畸形响应、无效模型输出及契约失败、文本回归、认证/endpoint/重定向
——均有对应断言，无重要缺失。单元测试以 `_OPENER.open` 替换为 Mock 属合理深度，
其盲点（无法证明服务端接受）由门控的真实集成测试补足。

## 4. 真实图像证据的可信程度

**可信，但属"机制已核实、运行记录按报告采信"级别：**

- 采集机制核实：集成测试的记录器包装 `server_client_module._OPENER.open` 并在包装
  内**调用原始 opener**（`test_taichu_image_smoke.py:165-184`），记录的 `request.data`
  即交由真实 opener 写上 socket 的字节；断言从该请求体解码 Base64 后的 SHA-256 与
  客户端从磁盘文件计算的 SHA-256 相等，并断言每轮恰好一次 POST。这是针对实际发送
  请求的线级证据，不是本地构造对象自检。
- 独立复核：`images/17931c01….png` 实测 1 501 020 字节、SHA-256 `da9f9293…420eba`；
  `images/7328a804….png` 实测 1 300 150 字节、SHA-256 `209fb20d…4dabd7`——与报告
  §6 记载逐字一致。4 张图均在 `images/` 下存在且可加载（测试覆盖）。
- 限制：评审纪律禁止重发真实请求，故两轮真实推理的原始响应文本（模板回显、
  `(0,0,0)`、grounding 答案 C/A）本身无法独立复跑，只能按报告采信；但该记录与
  测试文件中 `INSTRUCTION` 内嵌的 `<字符串>` 占位符吻合（回显来源可解释），且
  报告以负结果为主张，无粉饰动机。每提示单样本、贪心解码，行为稳定性未证。

## 5. 视觉感知与导航意图可用性的分别判断

**感知：初步成立，范围有限。** 两图 grounding 探针分别答 `C`、`A` 且与像素相符；
无图文本对照答 `A`，与 IMG-01 的正确答案 `C` 不同，说明答案由图像条件化产生。
仅此可证"模型看得见图"，不可外推为视觉导航能力。

**导航：不可用，判定为模型/提示词层面的失败，非集成缺陷。**

1. 输出不反映图像内容：两张视觉差异显著的图在相同指令下输出相同的 `(0,0,0)`，
   差异测试失败；
2. 不满足"真实图像导航推理"目标：坐标不对应图中任何位置，IMG-01 还原样回显了
   指令模板中的 `<字符串>` 占位符；
3. 契约校验本身无错：`AgentIntent.from_payload` 的职责是结构与有限数值校验
   （`agent_intent.py:123-131` 明示"是否位于可行驶区域不做检查"），`(0,0,0)` 与
   `<字符串>` 合法通过是契约语义的正确结果，不是校验缺陷；
4. DeepSeek 判失败合理，且正确指出了"合法 JSON ≠ 理解图像"；
5. 可归因项：`<字符串>` 回显可直接归因于提示词构造（`INSTRUCTION` 内嵌了含
   `<字符串>`/`<数值>` 占位符的 JSON 骨架，模型照抄）——属提示词设计问题，
   报告 §9.1 已列为后续提示词工作，不是客户端代码缺陷；`(0,0,0)` 坐标未发现可
   归因于客户端、消息格式或编码的代码缺陷（字节已证送达且答案受图像条件化影响）。

`enable_thinking=True` 得空文本为单次诊断样本，报告未将其夸大为解法，处理得当。

## 6. 发现的具体缺陷（均不阻断本次交付）

1. **文档不准确**（`server_client.py:379-382`）：`generate_image` docstring 称
   "Every failure is a `ServerClientError`"，但 `ImageInputError` 实际继承
   `ModelCallError`（`image_input.py:68`），是 `ServerClientError` 的兄弟类而非
   子类。行为仍是失败关闭的 `ModelCallError`，仅表述错误。
2. **大小检查的理论竞态**（`image_input.py:171-189`）：先 `stat().st_size` 判上限、
   后 `read_bytes()`；两步之间文件变大则编码负载可超 `MAX_IMAGE_BYTES`。本地可信
   文件场景下无实际影响，属可选加固（读后按 `len(data)` 复查即可）。

## 7. 必须修复的最小问题

**无工程阻断项。** 上述两条均为文档/加固级备注，可留待下次触碰该文件时顺带处理，
不构成本次验收条件。

## 8. 结论：任务可否结束、真实导航功能是否通过

- **M1-VLN-REAL-MODEL-06A 按其界定目标（多模态接入及验证链路）可以结束**：实现、
  测试、证据采集机制均独立复核通过。
- **真实图像导航功能未通过**：`(0,0,0)` 模板回显不可用，且在任何人将其接入
  `build_request`/执行链路之前必须先解决——此判断与 DeepSeek 报告一致。
- 提示词调优、不确定性契约、度量坐标系属下一阶段决策，本评审不展开。

## 9. 安全与范围遵守核实

- 新代码无 `vln.ipc`/`vln.client`/Kernel 导入（grep 核实），不可能触发 Kernel 能力
  或车辆动作；
- `taichu_server/start.sh` 的历史明文密钥为既有状态，本次未改动（已核实仍在原处，
  本报告不复述其值）；服务监听 `0.0.0.0:8100` 且免认证亦为既有部署风险，列为本
  任务范围外已知风险，本次实现未扩大它（客户端仍仅发 `127.0.0.1:8100`、无凭据时
  不带 `Authorization`）；
- `Agent-Kernel/` 在 git status 中无任何改动；
- `src/`、`tests/` 无凭据写入（grep 核实）；`src/vln/intent/` 无 diff，契约未被放宽；
- 本评审全程只读（除新建本报告），未重置、清理、提交或推送，未安装依赖，未发送
  真实模型请求。
