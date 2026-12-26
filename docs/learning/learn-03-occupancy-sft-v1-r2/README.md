# LEARN-03 Occupancy SFT Dataset v1

本目录由 `scripts/learn03_build_occupancy_sft.py` 从 LEARN-01 canonical
样本和 LEARN-02 R1 物理场景隔离 manifest 构建。源数据只读，未修改任何
Episode evidence。

## 文件

- `canonical_samples.jsonl`：全部 canonical 样本，保留 LEARN-01 原始结构，
  并增加 `learn03` 块（split、scene family、camera id、证据引用、排除原因）。
- `canonical/{train,validation,test}.jsonl`：正式 SFT 样本的 canonical 视图。
- `model_ready/{train,validation,test}.jsonl`：主训练格式，assistant 目标为
  `occupancy_json_v1` 严格 JSON；图片为真实路径 + SHA-256。
- `model_ready/production/`：兼容 LEARN-02 生产 prompt/line target 的导出。
- `model_ready/test_same_scene.jsonl`：同物理场景诊断测试子集。
- `model_ready/test_cross_scene.jsonl`：独立场景测试子集。
- `split_manifest.json`：sample → split/role、Episode/Scene-family 隔离检查。
- `exclusions.jsonl`：未进入 SFT 的样本及原因。
- `validation_report.json`：图片、帧、GT、泄漏和 JSONL 解析检查。
- `stats.json`、`dataset_identity.json`。

## Split

- `train` = LEARN-02 `train` (48)
- `validation` = LEARN-02 `validation` (9)
- `test` = LEARN-02 `same_scene_test` (10, diagnostic) +
  `cross_scene_test` (12, independent)
- `same_scene_test` 与 train/validation 共享物理场景组，不能当作独立泛化测试；
  独立测试只看 `test_cross_scene.jsonl`。

## Label boundary

监督标签只来自 CARLA actor footprint / bay polygon 证据。历史模型预测
只作为模型输入记录保留，不进入 `structured_target`。当前 LEARN-02 SFT
目标样本均为 VACANT；OCCUPIED 目标样本因目标区域被遮挡而不满足视觉监督
条件，保留在 canonical/exclusion 中，不伪造 OCCUPIED SFT。

## 使用

图片路径相对于仓库根目录解析；训练前必须校验 `image_sha256`。主训练目标
是 assistant 的 JSON 文本；`structured_target` 与其完全一致。

## 已知限制

- 11 条 SFT 模型输入是派生裁剪图（722x404、617x279、522x254）。CARLA
  全帧 target polygon 坐标不在裁剪坐标系；`learn03.image_space_alignment`
  标记为 `DERIVED_CROP_CENTERED_ON_VOLUME_BBOX`，validator 记为 WARNING。
- 目标级 OCCUPIED SFT 为 0：10 条 OCCUPIED 目标样本因目标区域 OCCLUDED
  被排除；SFT 样本的候选级标签中仍有 36 条 OCCUPIED，可用于候选占用监督。
- `same_scene_test` (10) 与 train/validation 共享 w7 物理场景组，只能作为
  同场景诊断；独立测试是 `test_cross_scene.jsonl` (12)，来自 w5/w6 场景组。
- 本版本沿用 LEARN-01 的 398 条 canonical 样本；REAL-01（2026-11-13
  16:20 UTC）晚于 LEARN-02 标注集，未纳入本版本。
