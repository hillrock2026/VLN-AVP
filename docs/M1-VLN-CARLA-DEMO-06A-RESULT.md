# M1-VLN-CARLA-DEMO-06A-RESULT — 多起点、多目标真实模型闭环泛化

- 执行日期：2026-10-27（跨至 2026-10-28）
- 仓库 / HEAD：`/home/gaosong/workspace/Agentic_Program/VLN-AVP` / `2d88614bff8ccef2897b8178bf30a2835166c8b0`，分支 `main`
- **结论：4 个可行场景全部取得真实 `PARKING_SUCCESS`，覆盖 2 个目标车位、2 个起点、3 个初始航向；0 碰撞，独立泊车判定均通过。**
- 证据目录：`docs/evidence/carla-demo-06a/`
- 未 commit / push；未重启 CARLA/Taichu；未修改兄弟仓库 `/home/gaosong/Agentic_Program/Agent-Kernel`。

---

## 1. 场景矩阵

| ID | 起点 | 初始航向 | 目标 | run_id | 结果分类 | 关键终态 |
|---|---|---|---|---|---|---|
| A | w6 | -49.399°（w5→w6 派生） | bay03 / park_slot | `carla-demo06a-A-bay03-w6-…T154620Z` | **PARKING_SUCCESS** | 0.079 m / 3.542° / 0.079 m / 0 碰撞 |
| B | w4 | 30.0°（显式） | bay03 / park_slot | `carla-demo06a-B-bay03-w4-yaw30-…T154825Z` | **PARKING_SUCCESS** | 0.079 m / 3.540° / 0.078 m / 0 碰撞 |
| C | w4 | 30.0°（显式） | bay11 / bay11_slot | `carla-demo06a-C-bay11-w4-yaw30-…T155019Z` | **PARKING_SUCCESS** | 0.103 m / 3.598° / 0.053 m / 0 碰撞 |
| D | w4 | 0.0°（显式） | bay11 / bay11_slot | `carla-demo06a-D-bay11-w4-yaw0-…T155232Z` | `NAVIGATION_FAILURE`（保留） | 第 2 轮模型 4096 token 耗尽、正文为空；未执行、0 碰撞 |
| D2 | w4 | 0.0°（显式） | bay11 / bay11_slot | `carla-demo06a-D2-bay11-w4-yaw0-retry-…T155810Z` | **PARKING_SUCCESS** | 0.104 m / 3.584° / 0.052 m / 0 碰撞 |
| E | w6 | 0.0°（显式） | bay03 / park_slot | `carla-demo06a-E-bay03-w6-yaw0-…T155744Z` | `SCENE_INVALID`（保留） | 出生 `(-5.10,-9.90)` 与静态几何冲突，spawn 直接失败，无运动 |

- 可行场景 4 个（A/B/C/D），最终均 `PARKING_SUCCESS`；D 的首次失败为模型输出预算问题，按新 run ID 复测为 D2，未覆盖原失败。
- 有效可行场景的成功分母为 **4/4**；E 为无效出生位姿，不计入分母。
- 两个目标（bay03、bay11）均取得真实泊入；bay03 在 w6 与 w4/30° 两个不同起点/航向成功，bay11 在 30° 与 0° 两个不同航向成功（D2 首轮 LEFT→重决策 RIGHT）。
- 源码只声明 bay03、bay11 两个已标定停车目标；新增第三个车位需要新的实测多边形/中心与判定标定，本任务未凭空发明未标定目标。

---

## 2. 实际改动

**本轮未发现需要修改共享执行/规划/安全源码的泛化缺陷，因此未改源码、未改任何安全阈值。** DEMO-05B 的 bay11 切向入口、目标隔离 `excluded_nodes`、目标 spec/独立判定与同帧重决策已足以支持上述矩阵；D 的失败是模型输出预算问题，E 是场景出生位姿无效，均不是共享逻辑缺陷。

- 新增 `tests/vln/test_carla_demo06a_scenarios.py`（7 个测试）：
  - 固定 w4/w6 × bay03/bay11 四条 A* 路线；
  - w4/0° 下模型 LEFT 与可行 RIGHT 边冲突时返回 `no_compatible_route`，RIGHT 选择 `w4→w5`（对应 D/D2 首轮重决策触发条件）；
  - bay03/bay11 各自中心位姿的独立判定通过且 `target_identity` 正确。
- 运行配置：D2 在 D 的 4096-token 空输出后，使用 `--max-new-tokens 8192 --timeout 600 --max-total-wall-seconds 1200` 复测；未放宽任何安全检查。

---

## 3. 真实模型与执行证据

| ID | 轮次 / 模型 | 仲裁 / 重决策 | Kernel / 运动 | 证据 |
|---|---|---|---|---|
| A | 2 轮 RIGHT/RIGHT | 直接选中 w6→w7、w8→park_entry | 2 次；3.703 m + 9.450 m | `A_bay03_w6/result.json`、`round_01/02_frame_*.png`、`A_bay03_w6_final_photo/` |
| B | 2 轮 RIGHT/RIGHT | 直接选中 w4→w5、w7→w8 | 2 次；4.861 m + 11.418 m | `B_bay03_w4_yaw30/result.json`、`…_final_photo/` |
| C | 2 轮 RIGHT/RIGHT | 直接选中 w4→w5、w7→bay11_turn | 2 次；4.795 m + 7.195 m | `C_bay11_w4_yaw30/result.json`、`…_final_photo/` |
| D2 | 2 轮：LEFT → **一次重决策 RIGHT**；第 2 轮 RIGHT（450 completion tokens） | 首轮 LEFT 与 w4→w3 不可达/ w4→w5 RIGHT 冲突 → 重决策 RIGHT；第 2 轮选中 w7→bay11_turn | 2 次；4.817 m + 6.496 m | `D2_bay11_w4_yaw0_retry/result.json`、`round_01/02_frame_*.png`、`…_final_photo/` |

每次运行均使用真实 Taichu HTTP 视觉推理（真实 request/response ID、HTTP 200、图像 SHA 绑定）、现有路线仲裁、正式 Agent-Kernel 执行与独立 `parking_verdict`；`result.json` 保留每轮模型原始输出、仲裁候选、`execution_route`、Kernel 响应、轨迹、碰撞事件与最终位姿。所有成功终态均通过 `target_identity`、位置 0.25 m、航向 5°、车体多边形、稳定停止 0.02 m、速度 0.05 m/s、0 碰撞与 Kernel completed 的独立判定。

---

## 4. 失败诊断

### D（bay11 / w4 / 0°，4096 token）

- 第 1 轮真实模型 RIGHT，选中 w4→w5，正常到达 w7 区域 `(-4.809,-11.527)`，0 碰撞。
- 第 2 轮 `finish_reason=stop`、`completion_tokens=4096`、`assistant_content=""`，`reasoning_content` 在比较左右两个 B1 标识时反复展开，没有给出最终方向；`decision.status=model_output_invalid`，未执行、未运动，0 碰撞。属于模型输出/推理预算问题，不是路线、控制器或几何失败。
- 保留原 run；D2 使用 8192 token 复测，第 2 轮在 450 completion tokens 内给出 RIGHT 并完成泊入。模型输出存在随机性，8192 为该失败提供了足够空间，但本任务不把单次复测当作稳定性的证明。

### E（bay03 / w6 / 0°，出生失败）

- `spawn failed for vln_ego_01e at (-5.10, -9.90)`：显式 yaw 0 时车体与 w6 处静态几何冲突；未进入模型/仲裁/执行，无运动、无碰撞。属于 `SCENE_INVALID`，不计入可行场景，也未用更大的 off-route 阈值掩盖。
- w6 在派生航向 -49.399° 下是有效起点（A 已成功）；该失败只说明 w6 的 yaw 0 出生位姿不合理。

### 安全拒绝基线（复用既有真实证据）

- `docs/evidence/carla-demo-05a/A_start_w5`：真实 Taichu 在 w5 将 B1 判为左侧，唯一前向边 w5→w6 为 RIGHT → `no_compatible_route`，重决策未给出可行方向，车辆保持原位、0 碰撞。
- `docs/evidence/carla-demo-05a/C_start_w4_bay11_safe_reject`：w4 自然航向下同类冲突，安全拒绝、0 运动、0 碰撞。
- 上述运行发生在 05B 入口几何修改之前，但 w4/w5 仲裁与拒绝逻辑未改；06A 新增测试再次固定 LEFT 冲突 → `no_compatible_route`、RIGHT → `w4→w5`。D2 首轮 LEFT→重决策 RIGHT 也证明方向由真实模型/重决策产生，未硬编码 RIGHT。

---

## 5. 测试结果

- 全量：**1152 passed, 2 failed, 165 skipped**。
- 2 个失败为既有、与本任务无关的 `images/` 数量断言（实际 12 张、旧断言 4 张）：
  `test_image_input.py::test_existing_repository_image_summary`、`test_server_client.py::test_the_four_repository_images_are_all_loadable`。
- 新增 `tests/vln/test_carla_demo06a_scenarios.py`：7 passed。
- 相关既有测试（路线仲裁、bay11 入口、独立判定、恢复、Kernel、STM）全部通过。

---

## 6. 证据索引

```text
docs/evidence/carla-demo-06a/
├── A_bay03_w6/                  A_bay03_w6_console.log          A_bay03_w6_video/  A_bay03_w6_final_photo/
├── B_bay03_w4_yaw30/            B_bay03_w4_yaw30_console.log    …
├── C_bay11_w4_yaw30/            C_bay11_w4_yaw30_console.log    …
├── D_bay11_w4_yaw0/             D_bay11_w4_yaw0_console.log     （保留的模型输出失败）
├── D2_bay11_w4_yaw0_retry/      D2_bay11_w4_yaw0_retry_console.log  …
└── E_bay03_w6_yaw0/             E_bay03_w6_yaw0_console.log     （保留的 spawn 失败）
```

每个场景目录包含 `result.json`、Kernel bridge 事务、轮次观察帧；成功场景另含低分辨率 onboard 视频帧与静态最终照片。各场景使用独立目录和 run ID，未覆盖 05A/05B 证据。

---

## 7. 遗留问题（会影响下一步功能开发）

1. **模型输出稳定性**：bay11/w4/0° 的同一停车位姿在 4096 token 下可能陷入左右 B1 标识的重复推理；8192 token 复测成功，但这不是稳定性的充分证明。下一步值得做的是提示词/观测裁剪或模型侧重复推理抑制，而不是继续放宽 token 或安全阈值。
2. **出生位姿合法性**：runner 对显式 yaw 的 spawn 失败会安全报错，但不会自动选择替代出生位姿；w6/yaw0 已验证无效。若未来需要任意 yaw 泛化，应在场景层增加出生位姿预检/候选选择，而不是在失败后继续执行。
3. **bay11 几何余量**：成功终态的画线边界净空 0.052–0.053 m、静态净空仍接近固定阈值；bay11 多边形尚未像 bay03 一样独立标定。本次未放宽判定，但后续增加更多 bay11 起点时应先做几何标定。
4. **第三个目标车位**：源码仅声明 bay03/bay11 两个已标定目标；新增目标需要实测多边形/中心与独立判定标定，本次未凭空新增。
5. **bay11 障碍恢复**：本次只验证标称多起点/多目标泊入；bay11 的障碍绕行恢复仍未重新验证（05B 已记录）。
6. 既有 2 个图片数量测试失败保持不变。
