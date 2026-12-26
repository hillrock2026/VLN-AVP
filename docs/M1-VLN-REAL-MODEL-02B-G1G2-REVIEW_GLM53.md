# M1-VLN-REAL-MODEL-02B-G1G2 — GLM-5.3 独立执行后评审报告

- 被评审对象：`docs/M1-VLN-REAL-MODEL-02B-G1G2-EXEC_REPORT.md`（`M1-VLN-REAL-MODEL-02B-G1G2-EXEC`，DeepSeek）
- 评审任务：`M1-VLN-REAL-MODEL-02B-G1G2-REVIEW`
- 评审者：GLM-5.3（独立只读评审会话，2026-10-16）
- 本报告路径：`docs/M1-VLN-REAL-MODEL-02B-G1G2-REVIEW_GLM53.md`（写入前已确认不存在，新建）

---

## 1. 最终裁决

| 项 | 裁定 | 含义与依据类型 |
|---|---|---|
| **G1 裁定（`BLOCKED`）** | **`ACCEPTED`** | 「官方来源不可达 → 停止、不下载、不切换镜像」的决定**合规且其行为后果经本次评审直接核验**（无任何资产/缓存/下载痕迹）；连通性探测过程本身为报告自述（无落盘日志），但报告已将 DNS 根因正确标为 `INFERRED`，未过度断言 |
| **G2 裁定（`PASS`）** | **`ACCEPTED_WITH_NOTES`** | 核心验收（隔离环境内安装成功、版本相符、导入通过、无 base 污染、无越权操作）经**直接证据**成立（dist-info 逐一核对 + 安装日志 + 快照 + 导入检查文件）；存在两项非阻断 MINOR（安装前快照为重建件、G1 探测未落盘）与若干 NOTE |
| **本次执行整体** | **`ACCEPTED_WITH_NOTES`** | G1/G2 结论均可信、授权边界遵守；缺陷全部为证据持久化/表述层面，不影响裁定方向 |

**BLOCKER：0　MAJOR：0　MINOR：2　NOTE：4**（见 §6）

---

## 2. 评审方式、实际访问材料与只读声明

**实际读取/检查：**

| 类别 | 材料 |
|---|---|
| 被评审报告 | 全文 510 行 |
| 证据目录（7/7） | `/tmp/vln-02b-g1g2/` 下 `dryrun-torch.txt`、`install-torch.log`、`install-transformers.log`、`install-requests.log`、`import-check.txt`、`pip-freeze-after.txt`、`pip-freeze-before-RECONSTRUCTED.txt` 全文读取；mtime 序 09:17→09:28 与执行步骤时序吻合（重建快照 09:28:24 最后落盘，与其"事后重建"披露一致） |
| 目标环境（文件元数据） | `vln-zdtaichu` site-packages 全部 11 个关键包 dist-info 目录名；`bin/python → python3.13` 符号链接；conda-meta `python-3.13.16`；`pip-26.2.1.dist-info` |
| 其它环境（未污染核验） | base：`transformers` 仍不存在、`torch-2.8.0+cu129.dist-info` 仍在；llama-factory `4.55.0`、LMdrive `4.55.2`、open-webui `4.56.1` 均未变 |
| 下载痕迹（G1 后果核验） | `~/.cache/huggingface`、`~/.cache/modelscope`、`/home/gaosong/models` 均不存在；`find /home/gaosong -maxdepth 3 -iname '*ZDTaichu*' -newermt '2026-10-16 08:00'` 无命中 |
| Git/工作区 | `rev-parse`（HEAD 未变 `a9ef90a…`，`main`）、`status --short` 63 = 8 M + 55 ??（无暂存条目）、`stash list` 0；`find . -newermt '2026-10-16 08:00'` 仅命中执行报告本身；最新 `.pyc` 仍为 10-15 20:10；`Agent-Kernel/` 自 10-15 23:00 起零变更 |
| 历史来源 | `zdtaichu_backend.py:60/:64`（revision 常量，前次会话直读）；`08B-PREP:157`（安装前包清单旁证）；02A §6.1/§6.2 |

**只读声明：** 本次评审未修改/删除/覆盖任何既有文件、未安装/升级/卸载依赖、未下载或加载模型、
未执行模型自定义代码、未启用 `trust_remote_code`、未运行推理、未启动 Host、未调用
Runtime/Capability/`parking.move`、未执行 Git 写操作、未推送。**未执行任何网络请求**
（含 DNS/连通性复探——依任务书 §4.2"可能触发网络请求则不执行"的约束，G1 连通性结论因此
只能按报告自述评级）。唯一写入为本报告新建文件。

---

## 3. G1 专项评审（任务书 §5 八问）

1. **官方不可达是否有充分证据？** 就**本评审可复核范围**而言：探测过程（curl `000`、
   3/3 重试超时、`time_connect=0`、IPv4 强制仍失败、代理变量未设置、DNS A=`31.13.96.192`）
   **无落盘证据文件**，属 `EXECUTION_REPORT_ONLY`。其内部叙述自洽（TCP 从未建立与
   `time_connect=0.000000` 一致；IPv4/IPv6 双栈失败与 A/AAAA 记录并存一致）。**行为后果
   经直接核验**：全机无任何新增模型相关文件、无 HF/ModelScope 缓存、目标目录未创建
   （§2 表）——与"未下载"完全一致。
2. **DNS 根因标注是否恰当？** 恰当。报告将"DNS 污染/网络层阻断"明确标为 `INFERRED`
   （§3"DNS 异常判定"段），仅陈述 A 记录落在 Meta 网段这一观察，未断言为已查明的污染。
3. **根因证据是否充分、是否需限定？** 不充分且**已被正确限定**：仅有 DNS 结果 + 超时 +
   代理检查，不足以确定根因（如无法排除本地防火墙、路由策略等）。本评审只采信
   「官方通道在该时间窗口不可用」这一层，不采信任何根因结论——该处理与报告一致，
   无需因此否定阻断。
4. **revision 证据等级？** 正确：仅代码常量（`zdtaichu_backend.py:64`，直读吻合），
   远端内容 `NOT_VERIFIED`（报告 §12 G1 表 ⚠️ 行如实区分）。本评审不将常量视为远端证明。
5. **可信哈希基准？** 无（报告如实声明"未取得"）；未用本地自算哈希、文件大小、下载成功、
   可打开性或分片索引替代（§4 明确列表全部"不适用"）。
6. **`BLOCKED` 是否符合 `official_first`+`require_verified`？** 符合。无资产、无已批准替代
   来源、无可信预期哈希 → 不得 PASS/PARTIAL；报告选择停止并上报，与授权策略一致。
7. **镜像探测是否越界？** 未发现越界证据：`modelscope.cn`(`302`)/`hf-mirror.com`(`200`)
   探测为报告自述的连通性诊断（`EXECUTION_REPORT_ONLY`）；无任何内容查询或下载痕迹
   （直接核验：无缓存目录、无新增文件）。§5.3 将 ModelScope/HF 镜像/恢复官方通道列为
   **负责人决策选项**，未自行选择、未建立新信任根。
8. **是否以 wheel 哈希冒充模型资产哈希？** 否。§7 中 torch/torchvision 的 `#sha256=…` 仅
   作为** wheel 来源可追溯性**记载（且该二值未见于落盘日志，见 NOTE-1），报告从未将其
   用于模型资产信任主张。

**G1 裁定：`BLOCKED` 成立（`ACCEPTED`）。** 「停止而非变通」的方向本身是安全侧决定，
其可观察后果全部经直接核验。

---

## 4. G2 专项评审（任务书 §6 各问）

**环境身份（`DIRECTLY_VERIFIED`）：** 环境根/`bin/python → python3.13`/conda-meta
`python-3.13.16`/`pip-26.2.1.dist-info` 全部吻合；全部安装产物 dist-info 位于
`envs/vln-zdtaichu/lib/python3.13/site-packages`，与"仅装隔离环境"一致。

**安装记录与包版本（三重交叉验证一致）：**

- 日志为真实 pip 输出：`dryrun-torch.txt` 末行 `Would install … torch-2.10.0+cu129
  torchvision-0.25.0+cu129 …`；`install-torch.log` 末行 `Successfully installed …
  torch-2.10.0+cu129 torchvision-0.25.0+cu129 triton-3.6.0 …`；`install-transformers.log`
  末行 `Successfully installed accelerate-1.15.0 … timm-1.0.30 tokenizers-0.22.2 …
  transformers-5.3.0`（含 `huggingface-hub-1.33.0`）；`install-requests.log` 末行
  `Successfully installed charset_normalizer-3.5.2 requests-2.34.2 urllib3-2.8.0`。
- **11 个关键包版本与 `pip-freeze-after.txt`、目标 env dist-info 目录名三方逐项一致**
  （torch 2.10.0+cu129 / torchvision 0.25.0+cu129 / transformers 5.3.0 / timm 1.0.30 /
  accelerate 1.15.0 / numpy 2.5.2 / pillow 12.3.0 / safetensors 0.8.0 / tokenizers 0.22.2 /
  huggingface_hub 1.33.0 / requests 2.34.2），传递依赖（triton 3.6.0、cuda-bindings
  12.9.4、nvidia-*-cu12 系列）亦与日志/freeze 一致。
- 日志内证：`install-torch.log:10` "Requirement already satisfied: setuptools … (84.0.0)"、
  `install-transformers.log:9-10`（numpy 2.5.2 / packaging 26.3 already satisfied）——
  与安装前状态吻合，反证安装顺序真实。
- 细节主张"`transformers 5.3.0` 不再传递引入 requests"有日志支撑：transformers 安装树经
  `httpx/httpcore/h11`（新版 huggingface-hub 通道），requests 为独立步骤 3 安装。✓
- 退出码"0"：日志未含退出码行，为报告自述；但 `Successfully installed`/`Would install`
  是 pip 成功的充分内证（`INFERRED` 成立）。

**安装前快照（MINOR-1）：** `pip-freeze-before-RECONSTRUCTED.txt` 头部**明确披露**为事后
重建及原因（原始 `tee` 目标先于目录创建而失败），内容（packaging 26.3 / pygame 2.6.1 /
setuptools 84.0.0 / wheel 0.47.0）与三个独立旁证一致：`08B-PREP:157`、02A §6.1、本评审者
10-15 的直接目录清单。**裁定：已披露的证据局限，非验收失败**——安装前环境的*内容*得到
多重独立佐证，缺失的仅是*原始捕获件*。

**base/其它环境未修改（`DIRECTLY_VERIFIED`）：** base 无 transformers、torch 仍
2.8.0+cu129；llama-factory 4.55.0 / LMdrive 4.55.2 / open-webui 4.56.1 dist-info 未变。

**导入检查（`EXECUTION_REPORT_ONLY` + 文件在场核对）：** `import-check.txt` 存在且与报告
§8 **逐字一致**（12 项 OK；`cuda.is_available(): True`、`device_count: 2`、`device0:
NVIDIA GeForce RTX 4090`）。运行时数值本身本评审未复跑（只读约束），但与历史报告一贯
记载（2×RTX 4090）相容。报告**正确区分**四层：可导入 / CUDA 可见 / 权重可加载（❌ 未验证）/
9B 模型 bf16·device_map·sdpa 兼容（❌ 未验证），§8.1 明确"真实模型可运行：不验证不声称"。

**兼容性结论：** 依赖与模型仓库 `requirements`/`config.json` 一致性标 `NOT_VERIFIED`
（§7、§9.2），"已安装可导入"未被说成"模型可运行"。✓

**G2 裁定：`PASS` 成立（`ACCEPTED_WITH_NOTES`）。**

---

## 5. 授权边界与禁操检查（任务书 §7）

| 声明 | 评审结论 | 依据 |
|---|---|---|
| 未执行模型自定义代码 / 未启用 `trust_remote_code` | 无反证，**强旁证成立** | 全机无模型资产（无从执行）；无 HF 缓存/网络产物；`import-check.txt` 自带"NO model was loaded, no from_pretrained called"声明 |
| 未调用 `from_pretrained()` / 未加载权重 | 同上 | 同上 |
| 未运行真实推理（文本/视觉） | 同上 | 同上 |
| 未启动 Host / 未调用 Runtime/Capability/`parking.move` | 无反证 | 仓库零变更（08:00 后仅执行报告）；无进程/日志痕迹 |
| 未修改生产代码与测试 | **`DIRECTLY_VERIFIED`** | `find -newermt 08:00` 仅报告本身；最新 `.pyc` 仍 10-15 20:10 |
| 未执行 Git 写操作 / 未推送 | **`DIRECTLY_VERIFIED`** | HEAD/分支未变；63 条中新增仅执行报告（8 M + 55 ??，无暂存、stash 0） |
| 未触碰 `Agent-Kernel/` | **`DIRECTLY_VERIFIED`** | 10-15 23:00 后零文件变更 |
| 安装仅限 G2 批准范围 | **成立** | 依赖集合 = 历史官方安装行 + 传递依赖 + requests；写入位置仅 env 目录与 `~/.cache/pip`（仓库外）；base/其它 env 未变 |

---

## 6. 缺陷分级

**BLOCKER：无。MAJOR：无。**

| # | 级别 | 问题 | 可复核证据 | 违反的要求 | 对 G1/G2 裁定的影响 | 最小纠正措施 |
|---|---|---|---|---|---|---|
| MINOR-1 | MINOR | **G1 连通性/DNS/代理探测无落盘证据文件**：证据目录仅含安装类 7 文件，curl/dig/getent/proxy 检查与镜像探测（302/200）仅存在于报告文字 | `/tmp/vln-02b-g1g2/` 目录清单；报告 §3 表无对应日志 | 本任务书 §4.1"优先检查实际执行证据"的评审预期（非执行方明文义务，但削弱可审计性） | 不影响 G1=BLOCKED 方向（停止/不下载的行为后果已直接核验）；影响的是根因叙事的可复核性 | 后续同类探测一律 `tee` 至证据目录（如 `g1-connectivity.log`） |
| MINOR-2 | MINOR | **安装前快照为事后重建件**（非原始捕获） | `pip-freeze-before-RECONSTRUCTED.txt:1-6` 头部自述；报告 §6.2/§9.1 已披露 | 任务书对"安装前环境记录"的证据理想形态 | 不推翻 G2：内容经 `08B-PREP:157`、02A §6.1、本评审 10-15 目录清单、`install-torch.log:10` 四重旁证一致 | 已充分披露；后续先建目录再 `tee`（本次根因） |

| # | 级别 | 内容 |
|---|---|---|
| NOTE-1 | NOTE | §7 表引用的 torch/torchvision wheel `#sha256=e116126…/cfab8bae…` 未见于任何落盘日志，属报告自述；且其仅作 wheel 溯源、未冒充模型资产哈希（用途正确） |
| NOTE-2 | NOTE | `install-transformers.log`/`install-requests.log` 缺 `Looking in indexes:` 头行（`install-torch.log` 有）；PyPI 来源由默认索引与产物间接支撑，属日志裁剪差异 |
| NOTE-3 | NOTE | `import-check.txt` 中 PIL 版本显示 `?`，报告 §8 渲染为 `PIL ? (Pillow 12.3.0)`——括注来自 pip freeze（12.3.0 已由 freeze+dist-info 证实），属表述平滑而非虚增 |
| NOTE-4 | NOTE | 三次安装"退出码 0"为报告自述（日志以 `Successfully installed` 隐含成功）；环境占用 8.1 G、pip 缓存 28 G、磁盘数值未复测（`EXECUTION_REPORT_ONLY`） |

---

## 7. 证据矩阵（任务书 §9.2）

| 检查项 | 被评审报告声明 | 实际证据 | 证据等级 | 裁定 | 具体差异 |
|---|---|---|---|---|---|
| 官方来源连通性 | API/根/CDN 全超时，TCP 未建立 | 无落盘日志；叙述自洽；**无下载后果经直接核验** | 连通性=`EXECUTION_REPORT_ONLY`；后果=`DIRECTLY_VERIFIED` | 成立（受限） | MINOR-1 |
| DNS 根因 | A→31.13.96.192（Meta 段），"污染/阻断" | 报告自述，且已标 `INFERRED` | `EXECUTION_REPORT_ONLY` | 采信为推断，非事实 | 无（标注正确） |
| revision 依据 | 代码常量直核，远端 `NOT_VERIFIED` | `zdtaichu_backend.py:60,64` 直读吻合 | `DIRECTLY_VERIFIED`（常量） | 成立 | 无 |
| 可信哈希 | 未取得；未用替代物 | 无资产即无哈希行为；§4 表全"不适用" | `DIRECTLY_VERIFIED`（无资产） | 成立 | 无 |
| 是否下载资产 | 未下载 | 无 HF/MS 缓存、无 `~/models`、无新增 taichu 文件、无 `.part/.incomplete` | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 镜像使用 | 仅连通性探测（302/200），未采纳未下载 | 探测=报告自述；无内容/下载痕迹=直接核验 | 混合 | 成立（探测部分自述） | 并入 MINOR-1 |
| 隔离环境身份 | vln-zdtaichu / 3.13.16 / pip 26.2.1 | conda-meta、dist-info、符号链接逐一吻合 | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 安装日志与命令 | 4 步（dryrun+3 安装），索引 PyTorch/PyPI | 日志在场且为真实 pip 输出；命令行本身未落盘 | 日志内容=`DIRECTLY_VERIFIED`；命令/退出码=`EXECUTION_REPORT_ONLY` | 成立 | NOTE-2/NOTE-4 |
| 关键包版本 | 11 项（见 §1） | 日志 `Successfully installed` + freeze-after + dist-info **三方一致** | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 安装前快照 | 会话 stdout 4 行；文件为标注重建 | 重建文件头披露；4 项内容与三重独立旁证一致 | `EXECUTION_REPORT_ONLY`（文件）+ 旁证 | 成立（证据局限） | MINOR-2 |
| 安装后快照 | pip freeze 59 行 | 文件在场，与 dist-info 一致 | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 轻量导入检查 | 12/12 OK + 设备信息 | `import-check.txt` 与报告逐字一致 | 文件=`DIRECTLY_VERIFIED`；运行时数值=`EXECUTION_REPORT_ONLY` | 成立 | NOTE-3 |
| CUDA/GPU 探测 | available=True/2×4090 | 同上；与历史报告一贯记载相容 | `EXECUTION_REPORT_ONLY` | 成立（不外推） | 无 |
| base/其它 env 未修改 | 未修改 | base 无 transformers、torch 2.8.0；三 env dist-info 未变 | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 工作区与 Git | 62→63，仅新增报告，HEAD/分支不变，stash/暂存空 | 实测 63=8M+55??、无暂存、stash 0、HEAD/分支未变、08:00 后仅报告 | `DIRECTLY_VERIFIED` | 成立 | 无 |
| 禁止操作（模型/Host/Git 写/推送） | 全部"否" | 无任何反证；多项强旁证（见 §5） | 混合（无反证+旁证） | 成立 | 无 |
| 状态链自洽 | 60→61→62→63 | 与本评审者前三次会话实测链一致 | `DIRECTLY_VERIFIED` | 成立 | 无 |

---

## 8. 对负责人后续决策的边界提醒（不构成评审扩展）

G1 阻断对后续的直接影响：资产缺失 ⇒ G3 无审查对象、G4/G5/G6 无从执行，L4 仍不可达。
报告 §5.3 的 A/B/C/D 选项是否采纳（含是否认可 ModelScope/HF 镜像为可信来源及其哈希基准）
**完全保留给负责人**；本评审未做任何来源选择、信任判断或下载准备。

---

## 9. 范围与工作区声明

- 本报告仅评审 `M1-VLN-REAL-MODEL-02B-G1G2-EXEC`；未评审 VLN-AVP 整体方案、Agent-Kernel
  架构或治理、导航算法或后续任务设计。
- 未执行 G3/G4/G5/G6；未进行真实模型加载或推理；未启动 Host 或调用
  Runtime/Capability/`parking.move`。
- 未修改生产代码、测试或任何既有文件；本评审的唯一写入为本报告（新建，
  写入前已确认目标路径不存在）。
- 未执行 Git 写操作，未向上游推送；未触碰 `Agent-Kernel/`。
- 全程未发起网络请求；无法在不越界前提下验证的事项（G1 连通性过程、导入运行时数值、
  退出码、体积数值、执行过程历史）均按 `EXECUTION_REPORT_ONLY`/`NOT_VERIFIED` 如实标注，
  未以推测代替证据。

---

*评审结束。评审者到此停止，不自动启动任何后续任务。*
