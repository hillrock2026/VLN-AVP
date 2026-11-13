M1-VLN-MODEL-04A_READ_ONLY_PREP_REPORT.md

本报告正文直接输出于回复中；未创建该文件，未在仓库写入任何内容。
证据标签：SOURCE_VERIFIED（当前工作区源码/文件实测）｜DOC_VERIFIED（既有报告文本/既往抓取记录）｜ENV_VERIFIED（本轮只读环境实测）｜RUNTIME_VERIFIED（真实运行）｜UNKNOWN。
本轮未产生任何新的 RUNTIME_VERIFIED 结论。

---

任务状态与执行环境

项  值  证据

任务  M1-VLN-MODEL-04A — 真实模型验证环境只读核查与实施准备  —
最终状态  PREPARED_NOT_EXECUTED  本报告 §11
工作区  /home/gaosong/Agentic_Program/VLN-AVP  ENV_VERIFIED
主机名  gaosong-NULL  ENV_VERIFIED
目标解释器  /home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python → Python 3.13.16  ENV_VERIFIED
目标环境 pip  pip 26.2.1（来自该环境 site-packages）  ENV_VERIFIED
参考解释器  /home/gaosong/anaconda3/bin/python → Python 3.13.5  ENV_VERIFIED
glibc  2.35-0ubuntu3.10  ENV_VERIFIED
GPU/驱动  2× RTX 4090 24564 MiB；驱动 575.64.03；nvcc 12.9.41  ENV_VERIFIED
磁盘  /home=/dev/sda4 ext4 可用 1,245,992,448 KiB ≈ 1188 GiB（25% 占用）；/=/dev/sda3 ext4 可用 13,920,976 KiB ≈ 13.28 GiB（85% 占用）  ENV_VERIFIED

---

实际执行和未执行操作声明

本轮实际执行（均为只读）：hostname；git rev-parse/status --porcelain/diff --stat/remote；ls/stat/find/wc（限定路径）；目标与参考解释器的 -V、pip -V、pip list --format=freeze、sys.path/site.getusersitepackages() 探测（PYTHONDONTWRITEBYTECODE=1）；df -Pk、ldd --version、nvidia-smi --query-gpu、nvcc --version；env | grep（PIP_/TMPDIR 覆盖变量）；Read 既有 docs 与源码。

本轮未执行：
未创建/修改/删除任何项目文件；未修改依赖声明或锁文件；未执行任何 Git 写操作。
未联网、未下载、未安装/升级/卸载任何依赖；未执行 pip install / pip --dry-run / pip download / pip wheel。
未加载 Processor、未加载模型权重、未执行 trust_remote_code=True、未调用 generate()。
未启动 Host/Executor/Simulator/真实机器人；未触碰 Agent-Kernel/ 快照或上游仓库。
未清理或重置工作区。

未执行操作的事实旁证：/home/gaosong/models、~/.cache/huggingface、~/.cache/modelscope、/tmp/vln-zdtaichu-resolve-report.json、/home/gaosong/tmp 均不存在（ENV_VERIFIED）；env 中无 PIP_/TMPDIR/PIP_CONFIG_FILE 覆盖（ENV_VERIFIED）；目标环境 site-packages 仍仅 4 个基础包（ENV_VERIFIED，见 §3）。

---

工作区基线

项  值  证据

分支  main  ENV_VERIFIED
HEAD  a9ef90ae01c35a0f1e86e44983fc6c27a51c1303  ENV_VERIFIED
上游  origin = https://github.com/hillrock2026/VLN-AVP.git  ENV_VERIFIED
已跟踪修改（M）  8 项：.gitignore、pyproject.toml、runtime_host/kernel_host.cpp、src/vln/client/__init__.py、src/vln/client/host_client.py、src/vln/ipc/errors.py、tests/integration/test_kernel_host.py、tests/vln/test_ipc_client.py  ENV_VERIFIED
未跟踪（??）  27 项（含 Agent-Kernel/、docs/ 系列报告、docs/decisions/、src/vln/{vlm,intent,pipeline,request_builder}、tests/vln/test_.py）  ENV_VERIFIED
git status --porcelain 总条目  35（8 M + 27 ??）  ENV_VERIFIED
git diff --stat  8 files changed, 763 insertions(+), 13 deletions(-)  ENV_VERIFIED
暂存区  空  ENV_VERIFIED
Agent-Kernel/  纯源码快照（无 .git），基线 dcd1341d…，本地补丁至 a1ea295f…（未发布）  DOC_VERIFIED（docs/AGENT_KERNEL_SNAPSHOT.md）

口径差异记录：早期报告（M1-05C3A / 05C3B-02A）记为「8 M + 17 ??」；当前实测为 8 M + 27 ??（共 35）。差异来自其后新增的报告与源码/测试文件（docs/M1-VLN-MODEL-、docs/M1-05C3B-03-、src/vln/vlm/、src/vln/intent/、tests/vln/test_ 等）。本报告不作“字节级未变”断言；本轮仅记录当前快照。

本轮未修改工作区，且未通过清理/重置来简化任务。

---

依赖版本矩阵

4.1 候选依赖（11 项精确版本，来源=docs/M1-05C3B-03-EXEC-PREP.txt §1，逐字保留）

#  包名  既有精确版本  用途  版本来源/证据位置  目标环境现状  py3.13 兼容性  冲突  执行前需核实

1  transformers  5.3.0  Processor/模型入库、自定义代码硬约束  EXEC-PREP §1；02A V1/V2/V3/V5；03B E8  未安装（ENV_VERIFIED）  requires_python>=3.10.0（DOC_VERIFIED）→ 元数据满足；真实兼容 UNKNOWN  见 D1  与自定义代码 qwen3_5 一致性
2  torch  2.10.0+cu129  张量/CUDA 运行时  EXEC-PREP §1；02A V7/V8  未安装  wheel cp313-cp313-manylinux_2_28_x86_64 存在（DOC_VERIFIED）  见 D4  CUDA 初始化（第④级）未验证
3  torchvision  0.25.0+cu129  图像变换（自定义代码 import）  EXEC-PREP §1；02A V7/V9  未安装  wheel cp313-cp313-manylinux_2_28 存在（DOC_VERIFIED）  硬绑定 torch==2.10.0  与 torch 配对
4  tokenizers  0.22.2  transformers 传递依赖  EXEC-PREP §1；02A 候选表  未安装  abi3 cp39-abi3 wheel 存在（DOC_VERIFIED）  见 D2/D7  落在窗口 >=0.22.0,=1.3.0,=1.1.0）  —
8  timm  1.0.30  视觉编码器 cradio_model.py import  EXEC-PREP §1；02A V6/V10  未安装  py3-none-any（DOC_VERIFIED）  对 timm 敏感性未实测  C-RADIO 版本敏感性
9  numpy  2.5.4  数值；自定义代码 import  EXEC-PREP §1；02A 候选表  未安装（参考环境 2.1.3）  cp313 wheel 存在（DOC_VERIFIED）  见 D6  与 torch 2.10 ABI 兼容未验证
10  Pillow  12.3.0  图像读取  EXEC-PREP §1；02A 候选表  未安装（参考环境 11.1.0）  cp313 wheel 存在（DOC_VERIFIED）  见 D3  与 image_processing 兼容未实测
11  requests  2.34.2  vision_utils.py import  EXEC-PREP §1；02A V12  未安装（参考环境 2.32.3）  py3-none-any（DOC_VERIFIED）  无窗口约束  是否实际联网未实测

4.2 索引与执行参数（EXEC-PREP §1 逐字保留）

索引：--index-url https://pypi.org/simple；--extra-index-url https://download.pytorch.org/whl/cu129
必需选项：--dry-run --ignore-installed --no-cache-dir
环境控制：PYTHONNOUSERSITE=1；目标解释器绝对路径；仅 -s，不加 -E
文件下载主机白名单（事后审计）：files.pythonhosted.org、download.pytorch.org
停止阈值：/home 可用  1 GiB → 停

4.3 既有清单中的冲突/证据不足项（记录差异，不自行选择）

编号  差异  两侧证据  处置

D1  transformers 固定方式：==5.3.0 vs 源码运行时断言 >=5.3.0  README 安装行与 generation_config.json 写 ==5.3.0（DOC_VERIFIED 02A V3a/V3b/V4）；modeling.py 第178行运行时 assert >=5.3.0、configuration.py 注释（DOC_VERIFIED 02A V1/V2；GLM-5.3 逐行复核）  候选锁 ==5.3.0；属负责人决策项
D2  02A V5 行内 tokenizers=0.22.0；huggingface-hub=1.3.0 写法失真（读作精确钉版）  GLM-5.3 独立核验 transformers 5.3.0 实际 requires_dist 为 范围：huggingface-hub=1.3.0、tokenizers=0.22.0（DOC_VERIFIED）  候选 0.22.2 / 1.9.2 均落在窗口内，无实际冲突；仅记录原文失真
D3  02A 表格写 Pillow=10.0.1（丢失上限）  GLM-5.3 核验实际为 Pillow=10.0.1（DOC_VERIFIED）；候选 12.3.0 在窗口内  记录差异；候选不受影响
D4  torch 版本标签：README 写 torch==2.10.0（无本地标签）vs 候选 2.10.0+cu129  EXEC-PREP §1；GLM-5.3 核验 PyPI 默认 torch==2.10.0 会解析到 nvidia--cu12 混合栈（DOC_VERIFIED）  候选保留 +cu129（仅存在于 pytorch.org 索引）；属负责人决策项
D5  sentencepiece 是否纳入：待决  transformers 5.3.0 中仅为 extra；tokenizer_config.json tokenizer_class=TokenizersBackend（DOC_VERIFIED，GLM-5.3 倾向不纳入）  维持待决；不自行选择
D6  numpy==2.5.4 与 torch 2.10/torchvision 0.25 的 ABI 兼容未实测  02A 「未验证风险」列自述（DOC_VERIFIED）；参考环境为 numpy 2.1.3（ENV_VERIFIED）  标记 UNKNOWN，需安装后验证
D7  tokenizers 上界表述：02A 写「[0.22.0,0.23.0)」（不含 0.23.0）vs GLM 核验为 =3.10.0（PyPI 元数据，02A V5/B5；GLM-5.3 复核）  DOC_VERIFIED  目标 py3.13 满足元数据要求
torch/torchvision cp313 wheel 存在性  ...cu129/torch/、.../torchvision/ 存在 cp313-cp313-manylinux_2_28_x86_64（02A V8/V9，GLM 逐字核）  DOC_VERIFIED  py3.13 有对应 wheel
glibc 下限  wheel 需 manylinux_2_28；本机 glibc 2.35  ENV_VERIFIED  满足
free-threaded 规避  目标环境 Py_GIL_DISABLED=0（02A R1/GLM 复核）；索引含 cp313t 须排除  DOC_VERIFIED + ENV_VERIFIED  须解析到 cp313-cp313，禁 cp313t
numpy/tokenizers/safetensors/Pillow cp313 wheel  存在（02A 候选表；GLM 核）  DOC_VERIFIED  有对应 wheel
真实推理在 3.13 + transformers 5.3.0 的兼容性  官方未固定 Python；无实测  UNKNOWN  需第④/⑤级验证
torch 2.10 CUDA 运行时在驱动 575.64.03/CUDA12.9 的可行性  仅到「wheel 存在」第①级  UNKNOWN  需 CUDA 初始化验证
attn_implementation="sdpa" 在混合 linear_attention 骨干上的可行性  静态写法；未运行  UNKNOWN  需模型阶段验证
numpy 2.5.4 与 torch 2.10 ABI 兼容  无实测  UNKNOWN  安装后 pip check/import 验证

---

独立环境实施方案（全部为未执行方案）

6.1 方案定位

环境位置：复用既有独立 conda 环境 /home/gaosong/anaconda3/envs/vln-zdtaichu（不新建、不改 base）。理由：Python 3.13.16 已就位、site-packages 干净（仅 4 基础包），且与 base（torch 2.8.0 硬冲突）天然隔离。
解释器：/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python（绝对路径）。
依赖版本与来源：严格采用 §4.1 的 11 项精确版本与 §4.2 的两个索引 —— 不新增、不改动、不猜测。

6.2 依赖安装顺序

前置只读核验（主机名/解释器 3.13.16/pip 26.2.1/findmnt/df 基线/pip config 为空/site-packages 4 包/Git 基线/无 PIP_·TMPDIR 覆盖/无用户级污染）。
受控 --dry-run 解析（严格照 docs/M1-05C3B-03-EXEC-PREP.txt r6 §2–§8 文本；含 URL 白名单事后审计与磁盘监测）。注意：该手册的既有批准范围仅为 dry-run 解析，并非安装。
真实安装（无既有批准手册；需负责人就“移除 --dry-run 后的安装命令”另行批准，见 §10 A5）。
安装后验证（pip check、版本断言、import 冒烟、wheel 来源再审计）。

6.3 安装命令草案（未执行；第 2 步为既有手册原文，第 3 步为派生草案需另行批准）

(2) 受控 dry-run —— 逐字取自 docs/M1-05C3B-03-EXEC-PREP.txt r6 §4（已批准参数；未执行）
cd "$RUN_DIR"                                                       # RUN_DIR 由 mktemp -d 创建于 /home 下
PYTHONNOUSERSITE=1 TMPDIR="$TMPDIR_RUN" \
/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python -s -m pip install \
  --dry-run --ignore-installed --no-cache-dir \
  --index-url https://pypi.org/simple \
  --extra-index-url https://download.pytorch.org/whl/cu129 \
  --report "$REPORT" \
  "transformers==5.3.0" "torch==2.10.0+cu129" "torchvision==0.25.0+cu129" \
  "tokenizers==0.22.2" "huggingface_hub==1.9.2" "safetensors==0.8.0" \
  "accelerate==1.15.0" "timm==1.0.30" "numpy==2.5.4" "Pillow==12.3.0" "requests==2.34.2" \
  2>&1 | tee "$LOG"

(3) 真实安装草案 ——  【未获批准】由 (2) 去掉 --dry-run 派生，仅供负责人审阅
与 (2) 的差异：将真实写入 site-packages；不可自动重试；须由负责人单独授权
PYTHONNOUSERSITE=1 TMPDIR="$TMPDIR_RUN" \
/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python -s -m pip install \
  --ignore-installed --no-cache-dir \
  --index-url https://pypi.org/simple \
  --extra-index-url https://download.pytorch.org/whl/cu129 \
  "transformers==5.3.0" "torch==2.10.0+cu129" "torchvision==0.25.0+cu129" \
  "tokenizers==0.22.2" "huggingface_hub==1.9.2" "safetensors==0.8.0" \
  "accelerate==1.15.0" "timm==1.0.30" "numpy==2.5.4" "Pillow==12.3.0" "requests==2.34.2"

6.4 预期网络/文件系统/环境副作用

维度  预期  依据/限定

网络  访问 pypi.org/files.pythonhosted.org/download.pytorch.org；无下载前白名单，事后审计不可阻断访问  EXEC-PREP K-1/K-3
下载量  dry-run 阶段即完整下载 torch/torchvision wheel（download.pytorch.org 无 PEP 658）；torch ≈1.19 GiB + torchvision ≈8.7 MiB  EXEC-PREP §11 K-2；RISK-AUDIT
峰值磁盘  最坏约「torch 1.19 GiB + nvidia 族 2.5–3.5 GiB ≈ ~5 GiB」；仅执行时实测  EXEC-PREP K-2（DOC_VERIFIED 估算）
/ 分区压力  / 仅 13.28 GiB 可用；TMPDIR 必须指向 /home（/dev/sda4，1.19 TiB 可用）  ENV_VERIFIED + EXEC-PREP §3
写入位置  运行目录/报告/日志/TMPDIR 全部在 /home 下；不改 base/仓库；不污染 ~/.cache/pip（--no-cache-dir）  EXEC-PREP §3/§8
环境变更  dry-run 阶段不改变 site-packages/源码/Git 状态；真实安装阶段改变 site-packages  EXEC-PREP §8
前置父目录  RUNDIR_PARENT=/home/gaosong/tmp 当前不存在，需 mkdir -p（未执行，EXEC-PREP Q-10 待批）  ENV_VERIFIED

6.5 安装后验证命令（未执行）

TP=/home/gaosong/anaconda3/envs/vln-zdtaichu/bin/python
PYTHONDONTWRITEBYTECODE=1 "$TP" -s -m pip check
PYTHONDONTWRITEBYTECODE=1 "$TP" -s -m pip list --format=freeze     # 断言 11 项版本逐字一致
PYTHONDONTWRITEBYTECODE=1 "$TP" -s -c "import transformers, torch, torchvision, tokenizers, huggingface_hub, safetensors, accelerate, timm, numpy, PIL, requests; print(transformers.__version__, torch.__version__, torch.version.cuda)"
PYTHONDONTWRITEBYTECODE=1 "$TP" -s -c "import torch; print('cuda_available=', torch.cuda.is_available())"
PYTHONDONTWRITEBYTECODE=1 "$TP" -s -c "import sys; print([p for p in sys.path if '.local' in p])"   # 期望空

6.6 失败停止条件

前置任一项不符（解释器版本/pip 版本/hostname/findmnt/pip config 非空/基础包集合不符/存在 PIP_ 覆盖）→ 启动任何 pip 前停止。
/home 可用  1 GiB → 立即中止。
解析出现非白名单主机、torch/torchvision 无 +cu129 或含 cp313t、11 项版本漂移、依赖冲突、--report 缺失/JSON 无效 → 判失败，不重试、不进入安装。
真实安装阶段出现任何非预期写入（仓库/base 环境/Agent-Kernel/）→ 立即停止。
不得移除 --dry-run、改索引、加未验证参数以“制造成功”。

---

固定 revision 和资源获取方案（UNKNOWN；本轮未联网、未下载）

7.1 模型仓库 ID 与定位

资源  标识  证据

模型仓库（权重+配置+Processor）  TaichuAI/ZDTaichu5.0-9B（ModelScope）  DOC_VERIFIED（05C3A A10）
代码仓库（README/docs）  Taichu-AI/ZDTaichu5.0-9B（GitHub）  DOC_VERIFIED
HF 官方  huggingface.co/TaichuAI/ZDTaichu5.0-9B（本机直连不可达；镜像 hf-mirror.com 可达）  DOC_VERIFIED（05C3A A13/B2/B3）

7.2 不可变 revision 获取方案（当前 UNKNOWN）

现状：既有记录仅到可变分支 master/main，无 commit hash / tag / 文件 SHA-256。→ 标记 UNKNOWN，不得以 main/master 作为最终版本依据。
方案（未执行）：
用仓库 API（ModelScope revision API / GitHub repos/{owner}/{repo}/commits?sha=main）解析出 main 当前指向的 commit SHA，作为不可变 revision 记录。
记录该 SHA + 抓取时间（UTC） + 来源 URL。
资源一律以 id@（或下载后本地路径）引用，而非分支名。
落盘一份文件清单 + 逐文件 SHA-256（本地 sha256sum）。
SHA-256 基准：ModelScope 文件列表 API 的 Sha256 字段在既往观察中为空 → 无可信基准（UNKNOWN，05C3A V-05/O1）。方案：以“本地下载后自算 SHA-256 + 记录来源 revision”为可追溯基准；若需官方校验值须负责人另行授权。
明确不使用：任何随时间漂移的分支引用、未记录时间的临时抓取。

7.3 Processor-only 所需最小资源 vs 权重（严格区分）

类别  文件  Processor-only 是否需要

Processor 资源（需要）  config.json、generation_config.json、processor_config.json、preprocessor_config.json、chat_template.jinja、tokenizer.json、tokenizer_config.json、cradio_config.py  ✅ 是
可执行自定义代码（trust_remote_code=True 会运行）  configuration.py、processing.py、image_processing.py、modeling.py、cradio_model.py、vision_utils.py  ⚠️ 见 §8
模型权重（不需要）  model-1-of-5.safetensors … model-5-of-5.safetensors、model.safetensors.index.json（合计 ≈18.24 GiB）  ❌ 否（Processor-only 不加载权重）
许可证/合规  LICENSE、LICENSE_SCOPE.md、NOTICE、THIRD_PARTY_LICENSES.md、LICENSES/  记录用（06A 合规核对）

Processor-only 验证不得下载 5 个 safetensors 分片；如需完整环境隔离，可在独立目录仅放置 Processor 资源文件。

---

自定义代码审阅清单（基于既有 DOC_VERIFIED 证据；须在固定 revision 上重新核验）

trust_remote_code=True 将执行模型仓库自定义代码。以下均为既往抓取记录的静态证据（DOC_VERIFIED），非本轮运行证据；审阅必须在固定 revision（§7.2）的实际文件上进行。

审阅项  已知静态事实（历史抓取）  风险等级  需在固定 revision 上确认

导入链  modeling.py → torch, transformers, transformers.models.qwen3_5…Qwen3_5ForCausalLM, .configuration, .cradio_model；cradio_model.py → timm；image_processing.py → PIL, torchvision.transforms, BaseImageProcessorFast；vision_utils.py → numpy, requests, PIL, torch  中  逐文件 import 段
网络访问  vision_utils.py 顶层 import requests —— 静态导入不等于已发生网络请求；调用点未审  中（MINOR，05C3A R6）  requests. 实际调用点、URL 目标、是否在 Processor 路径触发
文件系统读写  图像按路径加载（{"type":"image","image":"floorplan.png"}）；chat template/tokenizer 读取  中  是否有路径穿越/写盘/缓存写入
子进程  静态 import 段未见 subprocess/os.system（未逐行审）  待确认  全仓 grep subprocess/os.system/os.popen
动态执行  trust_remote_code 本身即动态模块加载；未见 eval/exec（未逐行审）  待确认  grep eval(/exec(/__import__/importlib
资源下载与缓存  from_pretrained 可能触发 hub 下载与 ~/.cache/huggingface 写入  中  是否强制本地路径（local_files_only）、缓存落点
对依赖/资源的假设  硬断言 transformers>=5.3.0（modeling.py:178）；timm/torchvision/PIL 依赖；Qwen3_5 仅 5.3.0+ 提供  高（BLOCKER，05C3A R1）  断言与 §4 版本一致性
许可证  根 LICENSE=Apache-2.0（仅覆盖 Taichu 散文/元数据）；权重受 NVIDIA Open Model License；NOTICE 含第三方  合规  使用/再分发前核对

本轮不得执行任何模型仓库自定义代码；静态 import requests 不得表述为“已发生网络请求”。

---

停止条件（汇总）

前置核验任一不符 → 启动 pip 前停止（EXEC-PREP 退出码 88–99、101）。
/home  1 GiB → 中止（EXEC-PREP 101/112、监测 87）。
解析/审计出现白名单外主机、缺 +cu129、含 cp313t、版本漂移、依赖冲突、报告缺失/JSON 无效 → 判失败，不重试、不安装。
revision 未固定 → 不进入资源获取与 Processor 加载。
自定义代码审阅未通过或未获授权 → 不加载 Processor。
出现任何未批准主机访问、异常子进程/网络、非预期写入、显存/磁盘越线 → 立即中止。
不得为通过检查而安装缺失包、下载资源或修改环境；不得清理/重置工作区。

---

后续需负责人单独批准的操作（本轮均未授权）

#  操作  目的  前置条件  验收标准

A1  授权一次受控依赖解析 (--dry-run)，严格照 EXEC-PREP r6  取得解析产物与来源审计证据  本报告审核通过；前置现场复验  RESULT=dryrun-resolve-complete + audit-manifest PASS
A2  授权真实依赖安装（本报告 §6.3 第 (3) 步派生命令；无既有批准手册）  建立可运行环境  A1 通过；明确批准"去除 --dry-run"  pip check 通过；11 项版本逐字一致
A3  授权固定不可变 revision 并获取 Processor/配置资源（不含权重）  消除版本不确定性  本报告 §7.2 方案获准  commit SHA + 文件 SHA-256 可追溯
A4  授权在审阅固定 revision 代码后执行 Processor-only 加载（不加载权重、不 generate()）  取得 Processor 真实契约  A2+A3 完成、§8 审阅通过  记录真实 signature/返回键/形状
A5  决策 D1（==5.3.0 vs >=5.3.0）、D4（是否保留 +cu129）、D5（sentencepiece 是否纳入）  冻结依赖清单  本报告 §4.3  负责人书面决策记录
A6  决策 Response 反馈观测编码策略（注入专用 encoder vs. 暂不支持）  多轮闭环兼容  03B A4  不字符串化 Response、不放宽输入类型
A7  授权创建 RUNDIR_PARENT=/home/gaosong/tmp（mkdir -p，EXEC-PREP Q-10）  提供运行目录父容器  —  仅创建父目录，不触碰既有目录

本轮只完成实施准备，不构成依赖安装、资源获取、Processor 加载或真实模型验证的任何授权。

---

验收矩阵

#  验收条件  判定方式  现状

1  依赖清单精确版本与来源已记录  本报告 §4  ✅ 已记录（10 项 DOC_VERIFIED + 环境现状 ENV_VERIFIED）
2  冲突/证据不足项已列明（不自行选择）  §4.3 D1–D8  ✅ 已列明（D1/D4/D5 待负责人决策）
3  环境方案（位置/解释器/顺序/命令/副作用/验证/停止）  §6  ✅ 方案就绪，全部未执行
4  资源获取方案与 revision 方案  §7  ✅ 方案就绪；revision UNKNOWN（未固定，符合禁令）
5  自定义代码审阅清单  §8  ✅ 已列（基于 DOC_VERIFIED，须在固定 revision 重审）
6  停止条件  §9  ✅
7  后续批准操作清单  §10  ✅ A1–A7
8  本轮未产生新的 RUNTIME_VERIFIED  全文标签审计  ✅ 无 RUNTIME_VERIFIED
9  工作区未被修改  §3  ✅ 未修改/未清理
10  所有执行方案标记为未执行  §2/§6/§7  ✅ 全部未执行

遗留未决/未知（如实登记）：模型 revision 固定值（UNKNOWN）；Processor 返回对象真实键/形状（UNKNOWN）；图像消息在真实 Processor 下的字段与多图行为（UNKNOWN）；generate/batch_decode 真实返回（UNKNOWN）；trust_remote_code 代码运行时行为（含 vision_utils.py 是否发起网络）（UNKNOWN）；真实推理在 py3.13 的组合兼容性（UNKNOWN）；D1/D4/D5 决策（待负责人）。

---

结论

依赖、环境、资源、revision、自定义代码审阅四类前置事项均已明确记录，全部执行方案均已标记为未执行 → 最终状态 PREPARED_NOT_EXECUTED。
关键证据（revision 固定值 = UNKNOWN）依任务要求必须为 UNKNOWN（禁止联网），不构成 INCOMPLETE；§4.3 的差异项已全部定位并记录，无无法解决的冲突。
本报告只完成实施准备，不构成依赖安装、资源获取、Processor 加载或真实模型验证的授权。 任一下一步执行均需负责人单独授权（见 §10）。

任务到此停止，等待负责人审核与下一步明确授权。
