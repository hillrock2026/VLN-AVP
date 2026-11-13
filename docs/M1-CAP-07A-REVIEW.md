# M1-CAP-07A-REVIEW — 自然语言泊车目标理解与身份绑定独立评审（GLM-5.3）

- 评审日期：2026-10-30
- 评审对象：`docs/M1-CAP-07A-RESULT.md`（自报 **PARTIAL**：A/C 通过、B/D 因真实模型占用识别错误失败）与 `docs/evidence/cap07a/`
- 评审方式：只读 + 安全离线复跑（pytest、runner `--binding-dry-run`——该路径在 `run()` 之前返回，不 spawn、不接触 Host/服务）。未修改任何文件。

---

## 1. 最终裁决

**ACCEPTED_WITH_NOTES**

实现真实、证据诚实、能力边界如实声明：目标由自然语言约束与模型视觉观察共同决定（无真值注入、无目标硬编码），身份状态机（`bound/temporarily_not_visible/invalidated/…`）在真实运行中无漂移、不静默重绑，非 `bound` 制品在 Host 前被真实拒绝（本评审干跑复现）。B/D 的失败是**单帧占用识别**这一真实能力短板，报告未掩饰且明确"识别≠泊车成功"。备注项为证据归档缺口（模型 HTTP 元数据、干跑输出未存档）与单帧信任的结构性风险。

---

## 2. P0：目标由任务与视觉共同决定 — 成立

- **真实模型**：binder（`scripts/carla_vln_bind_target.py:591`）使用真实 `ZDTaichuServerBackend`；A-D 各轮 `model_text` 逐字保留且互不相同（A/B/C 同位姿同场景下 B 与 A 的答案不同——非缓存）；`SUMMARY.json` 记录 7 次正式调用 + 2 次中止尝试的 4 次（与报告 §1 一致）。
- **真实图像**：每轮有 `round_XX_raw_*.png` + 叠加图及其 sha256、相机 actor id（612）、帧号（如 10753148）、真实 ego 位姿。
- **无真值冒充**（关键反证）：B 中场景真值为两车位皆空闲，模型却把空位 bay03 报"占用"，系统据此绑定了 bay11——绑定只依赖模型答案，若真值被注入则 B 不会失败。prompt 文本（round JSON 内 `prompt` 字段）仅含字母候选与闭集占用词表，无 bay id、无坐标、无占用提示；`binding_prompt.py` 结构上禁止坐标/JSON/越词表回答。
- **无硬编码目标**：候选来自实测多边形投影（`projected` 字段含真实角点/可见性/距离，A=bay11 近 6.37 m、B=bay03 远 10.24 m，near-to-far 赋字母）；`parking_request.py` 解析出 side=LEFT + vacant + 未验证地标，且**拒绝任何点名车位号的指令**；bay03/bay11 注册表是地图先验而非逐场景特例。
- 标志性证据：D 第 1 轮换位并**反转字母序**（A=bay03/B=bay11），模型答案随之翻转——字母是逐帧临时令牌，不是持久真值。

## 3. P1：目标身份正确性 — 机制成立，观察正确性受模型限制

- 制品含稳定 `bay_id + slot_node_id`，与执行坐标分离（runner 由 slot 派生 `--goal-node`）；字母→bay→slot 映射来自 `parking_entities`。
- 每轮 `case.json`/`SUMMARY.json` 记录逐 bay 的 model-vs-truth 评分（独立真值比较）：A 2/2、C 4/4 正确并绑定正确；**B 1/2、D 3/6 错误**——4 个错误全部集中在远端 bay03（报告 §5 的 10/4/0/14 与本评审逐轮核对一致）。
- B 绑定了错误车位（bay11），成因是模型把空 bay03 误报"占用"后硬过滤只剩一个候选——**身份机制无误，观察错误**；报告如实把它列为 FAIL 而非找理由。

## 4. P2：跨轮身份保持 — 成立（真实运行证实）

- **C（PASS）**：R0 `bound bay03` → R1 移至 w4 背向（两 bay 0 可见角点）→ `temporarily_not_visible bay03` 且**不发模型请求**（`model_text=None`）→ R2 回到 w6 再观测 → `bound bay03`（同一身份）。不可见期间保持原身份、无证据不切换。
- **D**：三轮 `bay_id=bay03` 恒定；R1 模型在字母换序后选中了另一车位（B=bay11），系统进入 `invalidated` 且**不重绑**（`_continue_prior`：先验 bay 被观测为占用即失效，即使模型另选）；R2 真实车辆 spawn 进 bay03 后维持 `invalidated` 无复活。**无身份漂移**。
- 状态机源码（`target_binding.py:363-692`）：指令变更→拒绝复用；先验失效→永续失效；不可见→保持身份；未知占用→`unverified`（**绝不当作空闲**）；两个合法候选→`ambiguous`（即使模型已选其一）；模型所选与系统唯一候选不符→拒绝。均与运行证据吻合。
- STM：`case.json` 携带 `stm` 上下文，`record_target_binding` 扩展在既有 `NavigationTaskMemory` 上，无第二套记忆框架。

## 5. P3：安全执行边界 — 成立

- runner 门禁（`carla_vln_navigate.py:5520-5536` + `binding_runtime.py`）：`--target-binding-json` → 制品结构校验 → 非 `bound` 状态即 `BindingRuntimeError("refusing to execute: binding status …")` → 在 `run(args)` **之前**退出（不建意图、不 spawn、不接触 Kernel Host）；runner 指令必须与制品指令逐字一致；显式 `--goal-node` 冲突即拒。
- **本评审独立复现 §3 干跑表**（安全离线）：A→`goal_node=park_slot`、B→`bay11_slot`（报告披露的风险路径）、C→`park_slot`、D→`refusing to execute: binding status 'invalidated'`。
- 未知占用 ≠ 空闲（代码 + `test_target_binding.py` 35 项）；歧义在 Host 前拒绝；本任务未执行任何泊车运动（`parking_executed=false`），未触碰仲裁/预检/Kernel 执行链。

## 6. 测试核对

- 新增 5 个测试文件独立复跑：**82 passed**（`test_parking_request` 20 + `test_parking_entities` 9 + `test_image_annotate` 9 + `test_target_binding` 35 + `test_binding_runtime` 9）；`test_stm.py` **21 passed**（含新增绑定测试）。
- 全量 `tests/vln`：**2 failed, 1217 passed, 3 skipped**——与报告 §6 逐字一致；两个失败均为既有 `images/` 数量断言（12 vs 4），与本任务改动无代码/数据交集。
- 投影回归测试对照 CARLA 自身向量投影（报告 §1 声明，`test_parking_entities` 内含 fixture）。

## 7. 阻塞问题

**未发现。**

## 8. 非阻塞备注

1. **单帧占用信任是结构性短板**（报告 §7.1/7.3 已声明）：B 证明一个 `bound` 制品可以建立在错误的"占用"观察上——绑定门禁本身不能保证歧义空闲场景下的目标正确性。这不是实现缺陷而是已披露的能力边界，但进入执行类任务前必须作为已知风险携带。
2. **模型 HTTP 元数据未归档**：round JSON 无 usage/server_response_id/http_status（此前各任务的证据标准包含这些）；真实调用由真实 backend + 互异逐字输出 + 时延佐证，但请求级可追溯性低于项目既有标准。
3. **§3 干跑输出未存档**：本评审以相同制品复现成功（A/B/C 接受、D 拒绝），行为与代码一致，但原始干跑记录不在证据目录。
4. 歧义拒绝（双空闲+模型全对）与"未知→unverified"分支**未在真实运行中触发**（B 因模型错误反而绕过了歧义路径；14 次观察 0 个"无法确定"）——仅单元测试覆盖。
5. A 案例的逐 bay 字母为事后按记录的 label_order/距离重构（`SUMMARY.json` recognition note 已披露，round_00.json 的 projected 确实缺 label 字段——与其说明一致）。
6. 识别率 10/14（全部错误在远端 bay03），无 unknown 应答——模型倾向给出确定答案而非弃权，削弱了"unknown≠vacant"防线在真实场景中的作用。

## 9. 结论（按要求五点回答）

1. **真正成立的能力**：唯一目标场景的"指令+视觉"绑定（A）；跨轮身份保持与不可见轮保持（C）；失效不重绑、字母换序不漂移（D）；非 bound 在 Host 前拒绝（干跑复现）；闭集契约、无 bay id/坐标/真值泄漏的设计；地图先验与逐帧字母的正确使用。
2. **仅有离线测试支持的能力**：双空闲歧义拒绝、unknown→unverified、指令变更拒绝、模型伪造字母/越词表拒绝、runner 对歧义制品的拒绝（制品由单测构造，真实模型未产生过这些状态）。
3. **身份漂移**：未发现。A/C/D 全程 bay_id 稳定；D 在模型改选另一车位时仍保持先验身份并失效。
4. **硬编码/虚假自主性**：未发现。B 的错误绑定本身即是"系统未注入真值"的行为学证据；候选、字母、侧别全部来自真实投影与真实航向。
5. **是否可进入 CAP-07B**：可以——绑定门禁、制品契约与 runner 交接已被真实验证，且 A/C 证明在感知正确的场景能给出正确目标节点。前提是把单帧占用弱点（B/D 的根因）作为显式已知风险带入：CAP-07B 的执行类场景应优先使用感知可靠的布局，或在执行前增加占用复核。本评审不就具体复核方案展开（属后续任务范围）。

**裁决：ACCEPTED_WITH_NOTES。** 报告的 PARTIAL 口径准确：系统侧保证全部兑现，失败全部定位在真实模型占用识别，且未发生任何非 bound 制品进入执行、任何身份漂移或任何安全边界被绕过。
