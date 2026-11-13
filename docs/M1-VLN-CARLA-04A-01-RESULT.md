# M1-VLN-CARLA-04A-01-RESULT — 现有分叉场景探测与最小地图路线判定

- 执行日期：2026-10-25
- 任务性质：只读环境/接口探测；未实施分叉地图，未运行分叉导航实验
- 报告状态：探测完成；运行时能力存在明确未确认项（见 §10）

> 证据标记：`[命令]` 本次实际执行的命令输出；`[源码]` 实际读取的源码行；
> `[文件]` 实际读取的资源/配置文件；`[报告]` 仓库内既有实验报告；
> `[未验证]` 本次没有运行条件、不能确认的项目。

---

## 1. 结论摘要

1. **当前 `UndergroundCarPark` 地图没有可复用的 CARLA waypoint 分叉。**
   其 staged OpenDRIVE 只有 **1 条 50 m 直路、0 个 junction、0 个 connection**。
   CARLA 的 waypoint 图由该 xodr 解析生成；既有 01A/01B 运行时也记录
   `get_topology()` 为 0 条边。当前 `vln.carla.waypoints` 图是显式单链
   `start→w1→…→w9→goal`，不是 CARLA waypoint 图。

2. **当前 CARLA 0.10.0 包内已经存在一张带真实拓扑的完整地图：
   `Town10HD_Opt`。** 其 xodr 有 **108 条 road、9 个 junction、85 个 connection**。
   按 CARLA 实际 successor 规则复算，存在 **13 个 lane-level 分叉点**。
   其中一个干净的最小 T 形分叉为：

   - 接近道路：`road 5`，`lane -1`，行驶到 `junction 719`；
   - 直行分支：`road 736`（长 46.15 m，直线），下游接 `road 6`；
   - 右弯分支：`road 795`（长 35.0 m，先直行再右弯），下游接 `road 18 → 19`；
   - 两分支均为 3.5 m 宽车道，均通过 lane `-1` 与 approach lane `-1` 相连。

   该地图的 `.umap/.uexp`、`Nav/Town10HD_Opt.bin`、`TM` 和 xodr 都在当前
   fork 包中，**不需要新建地图、不需要 recook、不需要 `generate_opendrive_world`**。

3. **OpenDRIVE standalone API 在当前客户端中真实存在**，函数签名、
   `OpendriveGenerationParameters` 字段和碰撞路面生成路径均已确认。
   但当前 fork 包缺少 `OpenDriveMap.umap`，因此在该包上直接调用
   `generate_opendrive_world()` 预计无法加载目标空白地图；需要 content-only
   recook 或改用 `/home/gaosong/workspace/CARLA_0.10.0`（该安装包含
   `OpenDriveMap.umap`）。本次未调用该 API，未生成/替换世界。

4. **VLN-AVP 的图、A*、仲裁、Pure Pursuit、目标判定、Kernel 执行链原则上可复用**，
   但有一个必须先修复的分支缺陷：脚本在驱动时使用
   `arbitration.route_points`（当前节点到目标的 A* 路径），而模型选择的是
   `selected_route_node_ids`（可能走向另一分支）。在分支图上二者可能不一致，
   导致“模型选了左支、控制器却沿 A* 的右支行驶”。见 §5.6。

5. **推荐方案：使用当前包内已有的 `Town10HD_Opt` + 手工两分支图（最小 6–10 节点），
   不采用 OpenDRIVE 生成，不采用 0.9.15/UE5 地图转换。**
   这是当前证据下最快、风险最低、能保留现有 CARLA/Kernel/控制器的路线。
   但 `Town10HD_Opt` 的运行时加载、分叉 waypoint 和车辆实际转弯本次均未验证。

6. 本次**没有启动或修改任何 CARLA 服务**，**没有修改地图、路网、配置或提示词**，
   没有重建 Kernel Host，没有执行 Git 提交/推送。唯一新增仓库文件是本报告。

---

## 2. 执行环境与仓库状态

### 2.1 仓库

```text
cwd:      /home/gaosong/workspace/Agentic_Program/VLN-AVP
branch:   main
HEAD:     2d88614bff8ccef2897b8178bf30a2835166c8b0
commit:   2026-10-18 16:04:39 +0800 feat: add visual navigation, planning/LTM and kernel execution chain
```

`[命令] git status --porcelain | wc -l` → `145`。

其中 **4 个已跟踪文件在本任务开始前就处于修改状态**：

```text
 M pyproject.toml
 M runtime_host/README.md
 M runtime_host/kernel_host.cpp
 M src/vln/vlm/nav_prompt.py
```

另有大量未跟踪的既有文档；`src/vln/carla/` 目录本身也是既有未跟踪状态
（`?? src/vln/carla/`）。本任务没有修改上述任何文件，也没有创建同名替代文件。

### 2.2 CARLA 安装与版本

| 项 | 值 | 证据 |
|---|---|---|
| 客户端安装 | `/home/gaosong/workspace/.venv-carla010` | `[命令] import carla; carla.__file__` |
| 客户端模块 | `carla.cpython-310-x86_64-linux-gnu.so` | `[命令]` |
| 客户端版本 | `0.10.0` | `[命令] carla.Client('127.0.0.1', 2000).get_client_version()` |
| 当前自定义包 | `/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/Carla-0.10.0-Linux-Shipping` | `[命令] ls` |
| 包 VERSION | Content hash `639d6eff…`；UE hash `2ac0528…`；Carla git hash 空（本地修改构建） | `[文件] Package/.../VERSION` |
| 启动器 | `.../Linux/CarlaUnreal.sh` | `[文件]` |
| 另一套 0.10.0 | `/home/gaosong/workspace/CARLA_0.10.0`（含 `OpenDriveMap.umap`、`Town10HD_Opt`、`Mine_01`） | `[命令] find` |

### 2.3 当前服务状态（关键限制）

- `[命令] (exec 3<>/dev/tcp/127.0.0.1/2000)` → `PORT2000_FREE`
- `[命令] pgrep -af CarlaUnreal` → 无 CARLA 进程
- `[命令] ss -ltnp | grep 20000` → 20000 端口在监听，但 CARLA 客户端连接该端口时
  `libc++abi: terminating due to uncaught exception ... msgpack ... std::bad_cast`；
  且没有可见的 `CarlaUnreal` 进程。**不能确认 20000 是 CARLA。**
- 因此：
  - **服务端版本、当前实际加载地图、运行时 waypoint 数、`get_topology()`：
    本次未验证。**
  - 最近报告记录的地图/服务为 `Carla/Maps/UndergroundCarPark`、CARLA 0.10.0
    （见 `docs/M1-VLN-CARLA-01E-RESULT.md:68`、`03B-RESULT.md:175`），但这不是
    本次现场快照。
- 本次尝试启动一个临时 headless CARLA 仅用于只读 waypoint 查询，启动命令被
  环境策略拦截（未执行）。按任务边界，不再尝试；相关运行时项全部列入
  “未确认事项”。

### 2.4 未改动声明

- 未启动/停止/重启 CARLA，未改变地图、车辆、天气、世界设置。
- 未调用 `load_world()`、`generate_opendrive_world()`、`reload_world()`。
- 未修改生产源码、测试、配置、地图、路网或提示词。
- 未重建/覆盖 Kernel Host；未修改 `/home/gaosong/Agentic_Program/Agent-Kernel`。
- 未执行 Git 提交、push、reset、clean、checkout。

---

## 3. 当前地图拓扑检查

### 3.1 当前地图的 OpenDRIVE 内容

当前包内实际 staged 文件：

```text
/home/gaosong/workspace/CARLA_0.10.0-src/BuildFork/Package/
  Carla-0.10.0-Linux-Shipping/Linux/CarlaUnreal/Content/Carla/Maps/OpenDrive/
  UndergroundCarPark.xodr
```

`[命令] wc -l` → `33`；`[命令] grep -c`：

```text
roads=1  junctions=0  connections=0  size=1189 bytes
```

xodr 只有一条 `GarageRoad`：

```xml
<road name="GarageRoad" length="50.0" id="1" junction="-1">
  ... 仅一个 laneSection；center lane 0；right lane -1，宽 3.5 ...
</road>
```

`[文件]` 同一文件的 md5 与
`/home/gaosong/workspace/prebuilt_carpark_assets/UndergroundCarPark.xodr`
一致（`d40853909e0bf6b2af0a614233f23345`），说明它是实际 staged 的 xodr，
不是旧副本。

### 3.2 why：CARLA waypoint 图来自 xodr

- `[源码]` `Unreal/CarlaUnreal/Plugins/Carla/Source/Carla/Game/CarlaGameModeBase.cpp:466`
  `ACarlaGameModeBase::ParseOpenDrive()`：
  `std::string opendrive_xml = ...UOpenDrive::GetXODR(GetWorld());`
  `Map = carla::opendrive::OpenDriveParser::Load(opendrive_xml);`
- `[源码]` `LibCarla/source/carla/opendrive/OpenDriveParser.cpp:27-53`：
  `Load()` 解析 Road / Junction / Geometry / Lane / Profiles / Signal 等，
  再 `map_builder.Build()`。
- `[源码]` `LibCarla/source/carla/road/Map.cpp:521-545`：
  `Map::GetSuccessors(waypoint)` 直接读取 `GetLane(waypoint).GetNextLanes()`。
- `[源码]` `LibCarla/source/carla/road/MapBuilder.cpp:642-707`：
  `GetLaneNext()` 在道路末端根据 road successor/predecessor 进入 junction，
  再调用 `GetJunctionLanes()`。
- `[源码]` `MapBuilder.cpp:709-746`：`GetJunctionLanes()` 遍历 junction connections，
  通过 connecting road 的 road predecessor/successor 与 lane
  predecessor/successor 生成后继；**它不读取 junction 的 `laneLink`**（见 §4.4）。

因此，当前 xodr 的 `1 road / 0 junction / 0 connection` 已经足以证明：
**CARLA 原生 waypoint 图不存在分叉。**

### 3.3 运行时既有证据

`[报告] docs/M1-VLN-CARLA-01A-RESULT.md:87-88,141`：
`get_topology()` 返回空；`meta.topology_edges = 0`。

`[报告] docs/M1-VLN-CARLA-01B-RESULT.md:48`：
由于 topology 为 0，路点图在脚本中显式定义。

### 3.4 四个层级必须区分

| 层级 | 当前 `UndergroundCarPark` | 证据 |
|---|---|---|
| 视觉上存在分叉 | 未从图像重新评估；停车场画面可有多条通道，但这不能证明拓扑 | `[未验证]` |
| CARLA waypoint 图存在多个后继 | **否**：xodr 单路 0 junction；既有运行时 topology=0 | `[文件]` `[报告]` |
| 现有 VLN-AVP 图可表达多个分支 | **否**：`UNDERGROUND_CARPARK_EDGES` 是单链 | `[源码] waypoints.py:194-225` |
| 两条分支可行驶并分别到达不同目标 | **否**：没有第二条拓扑分支 | 由前两项推出 |

现有图定义（`[源码] src/vln/carla/waypoints.py:194-225`）：

```text
start → w1 → w2 → w3 → w4 → w5 → w6 → w7 → w8 → w9 → goal
```

`route_selection.py:3-10,31-35` 也明确写明：
“The current CARLA map graph is a single corridor … no branches … not different
topologies”。

**结论：方案 A（直接复用 `UndergroundCarPark` 分叉）在当前环境中不成立。**

---

## 4. CARLA 0.10.0 OpenDRIVE 能力

### 4.1 客户端 API 真实存在

`[命令]` 在 CARLA venv 中离线导入并检查：

```text
has generate_opendrive_world: True
sig/doc:
  generate_opendrive_world(Client, (str)opendrive
      [, (OpendriveGenerationParameters)parameters=<...>
      [, (bool)reset_settings=True]]) -> World
```

对应绑定：

- `[源码] PythonAPI/carla/src/Client.cpp:225-227`：
  `.def("generate_opendrive_world", ... GenerateOpenDriveWorld, std::string,
   rpc::OpendriveGenerationParameters, bool), ...`
- `[源码] LibCarla/source/carla/client/Client.h:99-104`：
  `GenerateOpenDriveWorld(opendrive, params, reset_settings=true)` →
  `_simulator->LoadOpenDriveEpisode(...)`。

### 4.2 参数签名与默认值

`[源码] LibCarla/source/carla/rpc/OpendriveGenerationParameters.h:34-51`：

```cpp
double vertex_distance = 2.0;
double max_road_length = 50.0;
double wall_height = 1.0;
double additional_width = 0.6;
double vertex_width_resolution = 4.0f;      // 未序列化、未绑定到 Python
float simplification_percentage = 20.0f;    // 未序列化、未绑定到 Python
bool smooth_junctions = true;
bool enable_mesh_visibility = true;
bool enable_pedestrian_navigation = true;
```

`[命令]` 实际 Python 对象只有 7 个可读写属性：

```text
additional_width = 0.6
enable_mesh_visibility = True
enable_pedestrian_navigation = True
max_road_length = 50.0
smooth_junctions = True
vertex_distance = 2.0
wall_height = 1.0
```

`[源码] PythonAPI/carla/src/Client.cpp:178-188` 也只绑定这 7 个字段。

**`generate_traffic_lights` 不属于该参数类。**
`[源码] PythonAPI/carla/src/OSM2ODR.cpp:44` 表明它属于
`Osm2OdrSettings`，是 OSM→OpenDRIVE 转换的设置，不是
`generate_opendrive_world()` 的参数。`[命令] hasattr(carla,
'generate_traffic_lights')` → `False`。

参数实际语义（源码/文档）：

- `vertex_distance`：mesh 顶点间距，默认 2.0 m
  （`MeshFactory.cpp:22`）。
- `max_road_length`：单个 mesh 分块最大长度，默认 50.0 m
  （`MeshFactory.cpp:23`，`Map.cpp:1184-1194`）。
- `additional_width`：junction lane 额外宽度，默认 0.6 m
  （`MeshFactory.cpp:24`，`Map.cpp:1155`）。
- `wall_height`：道路边界墙高度，默认 1.0 m
  （`MeshFactory.cpp:25,392,443`）。
- `smooth_junctions`：junction mesh 平滑，默认 true
  （`Map.cpp:1102,1155`）。
- `enable_mesh_visibility`：是否显示 road mesh；碰撞仍由
  `AProceduralMeshActor` 生成（`OpenDriveGenerator.cpp:81-112`）。
- `enable_pedestrian_navigation`：调用 `Tools/RecastBuilder`
  生成 pedestrian nav（`CarlaEpisode.cpp:194-204`）；该二进制在当前包中
  **存在**（`Package/.../Tools/RecastBuilder`）。

### 4.3 世界替换与副作用的真实调用链

1. `[源码] Simulator.cpp:116-124`：
   `LoadOpenDriveEpisode()` → `_client.CopyOpenDriveToServer(...)` →
   `LoadEpisode("OpenDriveMap", reset_settings)`；其中
   `constexpr auto custom_opendrive_map = "OpenDriveMap";`。
2. `[源码] CarlaServer.cpp:387-395`：
   `BIND_SYNC(copy_opendrive_to_file)` → `Episode->LoadNewOpendriveEpisode(...)`。
3. `[源码] CarlaEpisode.cpp:132-205`：
   - 解析 xodr（`OpenDriveParser::Load`）；
   - `GenerateMesh` / `GetAllCrosswalkMesh` 生成 OBJ；
   - **写入服务器端文件**
     `Carla/Maps/Nav/OpenDriveMap.obj`
     和 `Carla/Maps/OpenDrive/OpenDriveMap.xodr`；
   - 保存 `OpendriveGenerationParameters`；
   - 可选运行 RecastBuilder。
4. `[源码] OpenDriveGenerator.cpp:61-112`：
   生成 chunked mesh，`bUseComplexAsSimpleCollision = true`、
   `SetCollisionEnabled(QueryAndPhysics)`，`CreateMeshSection_LinearColor(...,
   true)`；这是可碰撞路面，而不仅仅是可见 mesh。

**结论：`generate_opendrive_world()` 会替换当前世界，并写服务器端
`OpenDriveMap.xodr/.obj`。它不是“在当前世界叠加一条路”。**

**外部 `.xodr` 与服务器关系：**

- `[文件] PythonAPI/docs/client.yml:63-84`：`opendrive` 参数是
  “Content of an OpenDRIVE file as `string`, **not the path to the `.xodr`**”；
  `PythonAPI/util/config.py -x` 只是读取文件后把内容传给同一 API。
- 因此可以加载外部 `.xodr`，但必须先由客户端读成字符串；API 本身不接收路径。
- **不需要第二个服务器**：同一服务器把世界切换为 `OpenDriveMap` 即可；
  但当前世界/actors 会被替换，恢复停车场需要再次 `load_world`。
- `[源码] OpenDriveGenerator.cpp:142-166`：生成时还会
  `GenerateSpawnPoints()`（`GenerateWaypointsOnRoadEntries()` 生成入口 spawn）
  并执行 `GenerateAll()`；
  `OpenDriveGenerator.cpp:180-185` 会自动创建 `ATrafficLightManager`。
- `generate_traffic_lights` 不在参数中；交通灯来自 xodr signal/管理器的行为，
  不是该参数控制的。无 signal 的最小 xodr 不应期待有交通灯。

### 4.4 当前包的一个硬阻断：缺少 `OpenDriveMap.umap`

`[命令]`：

```text
find BuildFork/Package/... -iname 'OpenDriveMap*'   → 无结果
find .../Content/Carla/Maps -name '*.umap'
  → Town10HD_Opt.umap
  → UndergroundCarPark.umap
  （没有 OpenDriveMap.umap）
```

`[命令]` 对照安装：

```text
/home/gaosong/workspace/CARLA_0.10.0/CarlaUnreal/Content/Carla/Maps/
  OpenDriveMap.umap
  OpenDriveMap.uexp
  OpenDriveMap_BuiltData.uasset
  ...
```

`[源码] Simulator.cpp:116-124` 明确要求加载 `OpenDriveMap`。因此：
- 在当前 fork 包上直接调用 `generate_opendrive_world()`，**预计**会在
  `LoadEpisode("OpenDriveMap")` 处失败（地图资产找不到）；
- 可通过 content-only recook 把 `OpenDriveMap.umap` 加入该包，或使用
  `/home/gaosong/workspace/CARLA_0.10.0`（该安装已有该资产）；
- 本次没有执行 recook，也没有调用生成 API。**该阻断是文件级证据，不是运行结果。**

### 4.5 四个能力层级

| 层级 | 结论 | 证据 |
|---|---|---|
| OpenDRIVE 文件格式能表达 T/Y 分叉 | **能**：3 条 road + 1 个 junction + 2 个 connection，lane predecessor/successor 连接 | OpenDRIVE 1.4 结构；`[源码] JunctionParser.cpp`、`RoadParser.cpp`、`LaneParser.cpp` |
| 当前 CARLA 能解析 | **能（静态源码）**：`JunctionParser` 解析 `incomingRoad`/`connectingRoad`/`laneLink`；`RoadParser` 解析 road/lane link ID | `[源码] OpenDriveParser.cpp:27-53`，`JunctionParser.cpp`，`RoadParser.cpp:120-270` |
| 能生成可碰撞路面 | **能（静态源码）**：ProceduralMesh + complex-as-simple collision + QueryAndPhysics | `[源码] OpenDriveGenerator.cpp:81-112`，`MeshFactory.cpp:22-25` |
| 车辆能实际完成转向 | **未验证**：未启动服务、未生成世界、未驾驶 | `[未验证]` |

**版本特有/作者风险（重要）：**

- `[源码] MapBuilder.cpp:709-746` 的 `GetJunctionLanes()` **不使用 junction
  的 `laneLink` 的 `from/to`**；它要求 connecting road 的
  `<link><predecessor/successor elementType="road" elementId="..."/></link>`
  和 connecting road 车道边缘的 `<link><predecessor/successor id="..."/></link>`
  与 incoming road/lane 一致。只写 `laneLink` 而不写 road/lane link，
  xodr 可能被标准工具接受，但 CARLA 的 waypoint 图不会出现分叉。
- `[源码] RoadParser.cpp` 解析 road link 时只取 `elementId`，**不检查
  `contactPoint`**；`JunctionParser.cpp` 也不保存 `contactPoint`。
  因此 xodr 必须按 CARLA 的实际约定书写，不能只依赖标准 `contactPoint` 语义。
- `[源码] MapBuilder.cpp:749-830` 的 `CreatePointersBetweenRoadSegments()`
  用上述 `GetLaneNext` 结果建立 `_next_lanes`；`Map::GetSuccessors` 再读它。
- 当前包缺 `OpenDriveMap.umap`（§4.4）。
- `wall_height` 默认 1.0 m；官方教程明确建议 `wall_height=0.0`，否则
  对向道路的墙可能重叠并产生不必要碰撞（`[文件]
  Docs/tuto_G_openstreetmap.md:178-181`）。
- 生成的场景“只有道路和人行道的图形，没有其他图形”
  （`[文件] PythonAPI/docs/client.yml:79-84`），视觉真实度低。
- 交通灯不会由该 API 生成；`generate_traffic_lights` 只在 OSM 转换设置中
  （§4.2）。
- 调用会替换世界、清空当前 actors，并写服务器文件；需要重新加载原地图
  才能恢复停车场场景。

---

## 5. 现有 VLN-AVP 路网与控制器接口

### 5.1 当前路网类型

**项目自定义 waypoint graph，不是 CARLA waypoint 图。**
CARLA 只用于真实位姿、相机、射线/地面探测和车辆控制。

- `[源码] src/vln/carla/waypoints.py:1-13`：
  “The CARLA map exposes no OpenDrive topology … the route … is an explicit graph.”
- `[源码] waypoints.py:60-173`：`RouteGraph` 邻接表 + 确定性 A*。
- `[源码] waypoints.py:194-235`：硬编码节点/边/起点/终点。
- `[源码] scripts/carla_parking_nav.py:44-57`：`GRAPH`/`NODES` 来自上述常量；
  `validate_waypoints()` 用 CARLA 的 `floor_at` 检查真实地面。
- `[源码] scripts/carla_vln_navigate.py:91,115`：
  `MAP_NAME = "UndergroundCarPark"`，`GRAPH = underground_carpark_graph()`。

### 5.2 路线选择能否表示同一节点的两个后继？

**数据结构能，当前实例没有。**

- `[源码] waypoints.py:79-103`：邻接表是通用图；一个节点可有任意多个邻居。
- `[源码] waypoints.py:128-173`：A* 在通用邻接表上运行。
- `[源码] route_selection.py:87-189`：`resolve_route()` 使用 A*；
  :143-159 还专门处理“起点有多个可能前驱”的情况，说明接口层已考虑分支/多邻。
- `[源码] route_arbitration.py:411-448`：`arbitrate_route()` **遍历
  `graph.neighbours(node_id)` 的每一条出边**，对每条边计算 bearing、
  turn_class、目标可达性，因此天然支持两个后继。
- `[源码] route_selection.py:31-35`：当前目录明确声明只是单链子路线。

### 5.3 起点/目标如何指定

- `[源码] scripts/carla_vln_navigate.py:1916-1978`：
  CLI `--start-node`、`--start-previous-node`、`--start-yaw-deg`、
  `--goal-node`、`--spawn-x/--spawn-y/--spawn-z`。
- `[源码] route_selection.py:87-189`：`resolve_route(graph, start, goal, ...)`
  计算 A*、起点朝向、目标接近航向、长度、边键。
- `[源码] scripts/carla_vln_navigate.py:831-846`：运行前用
  `resolve_route(GRAPH, args.start_node, args.goal_node, ...)`；
  若未给 `--spawn-x`，spawn 在起点节点。
- `[源码] scripts/carla_vln_navigate.py:986-996`：`GoalSpec` 用
  `NODES[goal]` 的 x/y 和 `route.goal_heading_rad`。

### 5.4 A* 能否处理有分支的图

**能。** `RouteGraph.astar()`（`waypoints.py:128-173`）是标准 A*，没有
“单链”假设；`route_arbitration.py:395-424` 对当前节点到目标、以及每个后继
到目标分别调用 A*。当前限制只是 `UNDERGROUND_CARPARK_*` 常量本身是单链。

### 5.5 控制器是否依赖固定地图坐标/固定 waypoint 链？

**控制律本身不依赖；运行器和安全层依赖。**

- `[源码] route_control.py:301-378`：`pure_pursuit_command()` 只接收世界
  x/y/yaw、速度、路径点、累计长度、当前 s，输出 throttle/brake/steer。
  没有地图名、路点 ID、CARLA API 依赖。
- `[源码] route_control.py:381-500`：`SegmentMonitor` 只接收目标 x/y、
  进度、横向误差、blocked；与地图无关。
- 但：
  - `[源码] scripts/carla_vln_navigate.py:91` `MAP_NAME` 固定；
  - `:115` `GRAPH` 固定；
  - `:157-164` `CAM_OFFSET`、`CAM_PITCH`、`EGO_ROLE` 等固定；
  - `[源码] scripts/carla_parking_nav.py:314-323` `validate_waypoints()`
    **硬编码地面高度 `abs(floor - 5.80) < 0.10`**；
  - `[源码] route_control.py:59` `MAX_GROUND_Z = 5.95`；
  - `[源码] scripts/carla_parking_nav.py:269-271` `floor_at(..., z=7.0)`
    只向下探 2.2 m（7.0→4.8），对 z≈0 的室外地面探测不到；
  - `:326-369` `safety_check()` 用同样的 7.6 m 起始地面探测；
  - `:232-244` spawn z 默认 6.7 m。
- 因此：**Pure Pursuit/SegmentMonitor 不需改；map/floor/spawn/相机和
  waypoint 验证需要参数化或适配。**

### 5.6 从公共道路进入左右不同分支是否需要改控制器？

**控制律不需要；执行路径的取点必须改，图必须增加分支中间节点。**

已确认的具体缺陷：

- `[源码] scripts/carla_vln_navigate.py:276`
  `route_points = list(arbitration.route_points)`
- `[源码] scripts/carla_vln_navigate.py:278`
  `route_node_ids = list(arbitration.selected_route_node_ids)`
- `[源码] scripts/carla_vln_navigate.py:569-570` 的 Kernel 路径同样如此。
- `[源码] route_arbitration.py:408,520-521`：`route_points` 是
  `root_route = graph.astar(node_id, goal)` 的点，`route_node_ids` 也是
  `root_route`；而模型选中的边由 `compatible[0]` 决定，候选的
  `route_node_ids` 是“从该后继到目标”的路径（:423-446）。
  `selected_route_node_ids`（:149-152）才是
  `(matched_node,) + selected.route_node_ids`。

结果：在分支图上，如果 A* 最短路径走右支，而模型按视觉证据选择左支，
`arbitrate_route()` 仍可返回 `SELECTED`（只要左支可达目标），但
`_drive_segment()` 会用右支的 `route_points` 开车，`target_node_id` 却来自
左支。**这会直接破坏分叉实验的因果性，是实施前必须修复的 P0。**

修复方向（不在本任务实施）：
- `_drive_segment()` / `_execute_segment_via_kernel()` 使用
  `graph.points(arbitration.selected_route_node_ids)` 计算 controller 路径；
- 增加单测：合成分叉图，模型选较长分支时，执行的 route_points 必须来自
  所选分支。

另外，现有图边是直线段（`waypoints.py:8-11`“edges are straight”）。
Town10 的右弯分支 `road 795` 曲率约 13.7 m 半径；若只用“fork→分支末端”
一条直线 chord，会切弯。需要沿分支按 2–4 m 间隔增加中间节点，或从
CARLA waypoint 链生成节点。控制器本身能跟随这些点。

### 5.7 现有 `no_compatible_route`、重决策、安全检查、Kernel 链能否复用？

| 机制 | 结论 | 依据/限制 |
|---|---|---|
| `no_compatible_route` | 可复用 | `route_arbitration.py:470-484`：无可匹配方向时拒绝 |
| 受约束重决策 | 可复用，但实验设计要隔离 | `route_redecision.py:395-649`；它会把候选边和“是否可达目标”写进 prompt（:224-305），见 §6 风险 |
| 安全检查 | 逻辑可复用，阈值不可直接复用 | `route_control.py:232-261`；`carla_parking_nav.py:326-369`；停车场 z≈5.8 假设 |
| 目标判定 | 可复用 | `goal.py:140-183`：距离、航向、速度、stopped 四项 |
| Kernel 执行链 | 可复用 | `kernel_bridge.py` 的 permit 绑定 arbitration/route；`carla_vln_navigate.py:548-760` |
| 执行门 | 可复用 | `round_linkage.py:128-134`：只有 decision SUCCESS + arbitration SELECTED 才允许驾驶 |

### 5.8 新地图下哪些模块不变、哪些必须适配

**可原样复用：**

- `vln/carla/waypoints.py` 的 `RouteGraph`/A*（需新增图数据，不改算法）
- `vln/carla/route_arbitration.py`
- `vln/carla/route_control.py` 的 Pure Pursuit / SegmentMonitor
- `vln/carla/goal.py`
- `vln/carla/observation.py`（真实 RGB→模型→parse/verify/intent）
- `vln/carla/kernel_bridge.py`
- `vln/carla/round_linkage.py`
- `vln/nav/*` 的解析/验证
- Kernel Host 二进制与协议

**必须适配：**

1. `MAP_NAME` → `Town10HD_Opt`；
2. 新增 Town10 的分支图节点/边/路线目录（不要改停车场单链常量）；
3. `spawn_z`、`start_yaw`、`CAM_OFFSET`/`CAM_PITCH`（室外地面、车身高度）；
4. `validate_waypoints()` 的地面高度期望（不能固定 5.80）；
5. `safety_check()` 的 `floor_at` 起始探测高度与 `MAX_GROUND_Z`
   （否则室外 z≈0 会被判为 `ground_bad`）；
6. §5.6 的 `route_points` 取点修复；
7. 分叉图的曲线中间节点；
8. 目标标记/指令与两目标运行配置；
9. 主指标实验中关闭或隔离重决策（见 §6）。

---

## 6. 真实 Taichu 分叉决策的实验条件与捷径检查

### 6.1 现有闭环能提供什么

`[源码]`：

- 真实 CARLA RGB：`observation.py:149-217`（BGRA→RGB→PNG，帧号/时间戳/
  SHA256/`sim_frame`）。
- 自然语言目标指令：`scripts/carla_vln_navigate.py:235-257`，prompt 中包含
  `instruction`、真实 pose、目标名。
- 与当前帧关联的导航上下文：`CarlaVisualObservation`（`observation.py:221-273`）
  同时携带 frame、pose、instruction、prompt。
- 与视觉证据分离的路线事实：`route_redecision.py:224-305` 的
  `build_route_facts()`/`format_route_facts()`，带“不是视觉证据”标注。
- 模型结构化输出：`generate_and_decide()`（`observation.py:334-450`）→
  `parse_visual_decision` → `verify_visual_decision` → `to_agent_intent`。
- 原有解析/验证/仲裁：同一调用链；`arbitrate_route()`。
- Kernel 实际执行：`carla_vln_navigate.py:548-760`，真实 host request/permit。
- 新图像/下一轮：`_capture_round_observation()` + round loop。
- 目标到达/安全停止：`goal.py:140-183`、`route_control.py:381-500`、
  `round_linkage.py:31-78`。

### 6.2 已发现的捷径/偏差风险

1. **重决策泄露路线可达性。**
   `[源码] route_redecision.py:224-305` 将每条候选边的 `reachable`
   （“可到达目标/不可到达目标”）和参考节点路径写入 prompt。
   在“错误分支不可达当前目标”的设计里，模型即使没看清图像，也能从
   文本事实推出正确分支。当前脚本会在 `no_compatible_route` 后自动重决策
   （`carla_vln_navigate.py:1255-1323`），并允许执行（:1394-1411）。
   **建议：主实验使用 `--no-route-redecision`；带重决策的运行只作为
   补充证据，并单独报告。**
2. **单一目标 + 两分支都可达 = 无法判定选错。**
   如果两个分支物理上都能绕到同一个 goal，`arbitrate_route()` 会认为两条
   边都 `reachable`，模型选错也会最终到达 goal。必须使用两个不同目标，
   或在项目图中把每条分支截断到各自 goal（跨分支无图边）。
3. **A* 预计算路径替代模型选择。**
   §5.6 的 `route_points` 缺陷会让控制器沿 A* 最短分支行驶，而不是模型
   选择的边。必须先修，否则实验“看起来成功”但不证明模型选路。
4. **固定起点/固定转向/固定 route catalog。**
   当前 `ROUTE_CATALOG` 是固定停车场子路线（`route_selection.py:231-264`）；
   若新场景只提供一个固定转向或固定目标，模型决策可被旁路。
   新实验应至少运行两个目标（每个分支一个），并记录
   `selected_edge`、`route_node_ids`、实际 `route_points` 三者一致性。
5. **目标标记只在一条分支可见。**
   如果只在一个分支放置目标、且指令固定，模型可以靠“找唯一标记”而不必
   理解目标-分支关系。应放置两个视觉上可区分的标记，目标名与指令按 run
   切换，并检查从分叉接近点能否看到目标。
6. **起点已越过分叉。**
   若 spawn 位于分叉之后，第一轮不需要选择。起点必须明显在分叉之前，
   且第一轮图像应包含分叉区域。
7. **prompt 方向提示。**
   本次检查了 `nav_prompt.py` 的 `TARGET_DIRECTION` 生成路径；未发现
   硬编码“左/右/直行”答案。prompt 确实包含真实 pose x/y/yaw，但不包含
   目标方向。未修改该文件。
8. **重决策使用同一帧。**
   `route_redecision.py:458-480` 只在车辆停止且位姿未变时复用同帧；这本身
   是合理的，但不能把“重决策成功”当作“视觉分叉决策成功”，必须分开统计。

**结论：现有实现具备实验要素，但在分支图上直接运行会产生假阳性；
必须先完成 §5.6 修复、双目标图设计和重决策隔离。**

---

## 7. 方案比较

### 方案 A：直接利用 `UndergroundCarPark` 现有路网分叉

| 维度 | 评估 |
|---|---|
| 当前环境是否已具备 | **否**：xodr 1 road/0 junction；waypoint topology=0；VLN 图单链 |
| 工作量 | **高**：需要新 xodr/地图资产或 OpenDRIVE 生成；并重建地图 |
| 版本风险 | 中：需重新 cook 或替换世界 |
| 几何/碰撞风险 | 新路网，完全未验证 |
| waypoint/拓扑接入 | 需从零建立分支图 |
| 保留 CARLA 0.10.0 | 可 |
| 复用 Kernel/控制器 | 可（但需 §5.5/5.6 适配） |
| 对 Taichu 分叉验证适用性 | 只有在新增真实拓扑后才适用 |
| 仍需实验 | 新地图加载、waypoint 分叉、几何/碰撞、双目标驾驶 |

**结论：当前不可行，不作为推荐。**

### 方案 A′（本次新增候选，推荐）：使用包内已有 `Town10HD_Opt` 的真实分叉

| 维度 | 评估 |
|---|---|
| 当前环境是否已具备 | **静态证据强**：xodr 108 roads/9 junctions/85 connections；13 个 lane-level 分叉；`Town10HD_Opt.umap/uexp`、`Nav`、`TM`、xodr 都在包内 |
| 工作量 | **低–中**：新增 6–10 节点分支图、双目标标记、参数化 map/floor/spawn、修复 §5.6 取点 |
| 版本风险 | **低**：不新增地图、不 recook、不替换世界；只需 `load_world('Town10HD_Opt')` |
| 几何/碰撞风险 | 中低：标准 CARLA Town10 道路；但本自定义包的实际加载/碰撞未验证 |
| waypoint/拓扑接入 | 低–中：图节点可从真实 lane waypoint 生成；曲线分支需中间节点 |
| 保留 CARLA 0.10.0 | 是 |
| 复用 Kernel/控制器 | 是（控制律不改；map/floor/safety 需参数化） |
| 对 Taichu 分叉验证适用性 | **高**：真实道路、两个几何分支、两个不同目标可放在不同下游 |
| 仍需实验 | 加载 Town10、运行时 `get_topology()`/`waypoint.next()`、两分支直驱、双目标 Taichu 运行 |

具体分叉（静态复算）：

```text
approach: road 5, lane -1, 行驶方向 468→719；末端为约 31.9 m 直线，heading≈89.4°
junction: 719
  branch A: road 736 lane -1, length 46.15 m, 直线, successor road 6
  branch B: road 795 lane -1, length 35.0 m, 先直行后右弯, successor road 18→19
两者在 lane -1 上的连接均满足 CARLA GetJunctionLanes 的
road predecessor=5 + lane predecessor=-1 条件。
```

从 fork 点看，A 的末端方位约 89°，B 的末端方位约 46°；相对车头
（≈89.4°）分别约 0°（STRAIGHT）和 −43°（RIGHT），超过当前 10° 死区，
可区分。注意两分支在**起点处** heading 相同，因此 VLN 图的分支节点必须放在
连接路末端/下游，不能只放在分叉口起点，否则仲裁角度会相同。另注意
`road 18` 有 `laneOffset=-4.0`，节点/目标坐标必须取 CARLA lane waypoint
（包含 laneOffset），不能直接用 xodr road centerline。

**结论：在“不改地图、最快验证真实分叉”的目标下，这是最低成本路线。**

### 方案 B：OpenDRIVE standalone / `generate_opendrive_world()`

| 维度 | 评估 |
|---|---|
| 当前环境是否已具备 | API 有；xodr 可表达；但当前 fork 包 **缺 `OpenDriveMap.umap`** |
| 工作量 | **中**：content-only recook 或改用另一套 0.10.0；编写最小 xodr；参数/几何验证 |
| 版本风险 | 中：世界替换、服务器端文件写入；需要恢复原地图 |
| 几何/碰撞风险 | 中：可生成碰撞路面；但 laneLink/contactPoint 的 CARLA 实现差异易导致“文件合法但无分叉” |
| waypoint/拓扑接入 | 中：需验证 `waypoint.next()` 和拓扑；再接入 VLN 图 |
| 保留 CARLA 0.10.0 | 是（recook 或改用已有 0.10.0 安装） |
| 复用 Kernel/控制器 | 是（同样需 map/floor/route_points 适配） |
| 对 Taichu 分叉验证适用性 | 可用，但视觉最简（只有路/人行道）；适合作为受控最小实验 |
| 仍需实验 | recook/加载 OpenDriveMap、生成世界、碰撞/waypoint、双分支直驱 |

**结论：可行但比 A′ 多一个 content recook/世界替换步骤和一组 xodr 兼容性风险。
不是当前最低成本方案。**

### 方案 C：独立兼容地图制作/旧版导入/UE5 资产转换

| 维度 | 评估 |
|---|---|
| 当前环境是否已具备 | 不具备；需要 UE 编辑器/自定义 cook，或 0.9.15 资产转换 |
| 工作量 | **高** |
| 版本风险 | 高：0.9.15 与 0.10.0/UE5.5 资产格式、插件、材质、碰撞不一致 |
| 几何/碰撞风险 | 高：需重新制作/导入/验证 |
| waypoint/拓扑接入 | 高：需重新生成 xodr/路点 |
| 保留 CARLA 0.10.0 | 可能，但构建链复杂 |
| 复用 Kernel/控制器 | 是 |
| 对 Taichu 分叉验证适用性 | 视觉最好，但对当前目标不必要 |
| 仍需实验 | 资产导入、cook、加载、地图一致性、waypoint、驾驶 |

**结论：工作量/风险最高，且视觉真实度不是当前优先级；不推荐。**

---

## 8. 推荐方案与理由

**推荐：方案 A′ —— 在当前 CARLA 0.10.0 fork 包内加载 `Town10HD_Opt`，
使用其真实 junction 719 分叉，建立项目侧两分支图与两个终态目标。**

理由（按任务优先级）：

1. **真实可行驶**：使用官方 Town10 道路资产和 3.5 m 车道，不需要程序生成
   的“只有路面”的场景；运行时应由 `waypoint`/碰撞直接验证。
2. **路网确实有分叉**：xodr 静态证据明确（13 个 lane-level 分叉；
   J719 是干净的两分支）。
3. **两个目标对应不同路径**：可在 A/B 两条连接路下游各设一个目标，并把
   项目图截断为两个 terminal 分支，避免跨分支绕回造成假成功。
4. **可接入现有闭环**：RouteGraph/A*/仲裁/Pure Pursuit/Goal/Kernel 均
   可复用；只需新图数据、floor/spawn/camera 参数化和 §5.6 取点修复。
5. **可通过 Taichu 真实验证**：分叉前的接近道路足够长，两分支角度差
   ≈43°，可用 STRAIGHT/RIGHT 指令与不同视觉目标测试。
6. **最低成本**：不新建/不 recook 地图，不替换世界，不切换 CARLA 安装；
   不依赖缺 `OpenDriveMap.umap` 的生成路径。

**首选不是 UE5 资产或 OpenDRIVE 生成，原因是：** 当前已有真实拓扑地图，
任何新建/转换/生成都会增加与任务目标无关的资产风险。

---

## 9. 下一项最小实施任务

### 任务名

**M1-VLN-CARLA-04A-02-EXEC — `Town10HD_Opt` 最小 T 形分叉场景接入与双目标直驱验证**

### 范围（只做这一条路线）

1. **运行时确认地图与分叉（前置门）**
   - 经用户授权启动/使用一个 CARLA 0.10.0 服务，`load_world('Town10HD_Opt')`；
   - 读取 `world.get_map().name`、`get_topology()`、`get_spawn_points()`；
   - 在 `road 5` 末端取 lane -1 waypoint，确认
     `waypoint.next(...)` 同时返回 `road 736` 与 `road 795` 的后继；
   - 记录两分支 lane width、road elevation、实际 floor z。
2. **新增独立分支图（不改停车场单链图）**
   - 接近节点：road 5 lane -1 的 spawn 点；
   - fork 节点：road 5 末端/J719 入口；
   - 分支节点：沿 road 736、road 795 每 2–4 m 取点（曲线必须采样，
     不能只用一条 chord）；
   - 两个 terminal goal：分别位于 road 6 下游与 road 18/19 下游；
   - 图边只连接各自分支，不在两 goal 之间增加跨分支边。
3. **适配运行器（最小改动）**
   - 参数化 `MAP_NAME`、图、spawn z/yaw、相机；
   - `validate_waypoints()` 不再固定 5.80，改为从实际 spawn/目标路面读取
     或使用显式 floor profile；
   - `safety_check()` 的 `floor_at` 起始高度适配 Town10（z≈0）；
   - **修复 §5.6**：`_drive_segment()` 与
     `_execute_segment_via_kernel()` 的 `route_points` 必须来自
     `selected_route_node_ids`，并加合成分叉单测。
4. **放置两个可区分的真实目标标记**
   - 每个 goal 放一个不同颜色/形状的静态标记（或不同车辆），
     记录 actor id/transform/可见性；
   - 从 fork 接近点拍摄真实 RGB，确认两个目标各自可辨认。
5. **先做无模型直驱门（必须先通过）**
   - 不使用 Taichu；从接近点分别以 `route=左`、`route=右` 直驱到两个 goal；
   - 记录真实位移、碰撞、安全停止、目标判定；
   - 两分支都必须 `goal_reached`，且不出现 `off_route`/碰撞/非法切弯。
6. **再做最小 Taichu 分叉实验**
   - 每个 goal 至少一次真实模型运行；主指标使用
     `--no-route-redecision`；
   - 检查每轮 frame 新、pose 与图像关联、`selected_edge` 与
     `route_points` 一致、最终 `goal_reached`；
   - 带重决策的运行另列为补充，不计入主指标。

### 前置条件

- 用户明确授权启动/切换 CARLA 服务并加载 `Town10HD_Opt`；
- 允许修改运行器/新增图模块（不修改 Kernel Host、不修改停车场图数据）；
- 接受“两个 terminal goal + 图截断”作为最小实验拓扑；
- 不在本任务重建地图、不 recook、不调用 `generate_opendrive_world()`。

### 成功判据

- 运行时 `get_topology()` 在 J719 相关区域有边，`waypoint.next()` 出现 ≥2 个
  后继；
- 两个分支都能在真实车辆上完成，分别到达不同 goal，无碰撞、无越界；
- Taichu 运行中，模型方向与实际执行分支一致；反向指令被
  `no_compatible_route` 安全拒绝（或不产生运动）；
- 证据包含真实图像、frame id/SHA256、selected edge、executed route points、
  Kernel 事务、goal evaluation。

### 停止条件

- `Town10HD_Opt` 无法加载，或运行时没有分叉/车道不可行驶；
- 必须修改地图资产、recook 或重建 CARLA 才能继续；
- 目标无法从接近点可见，或需要把目标放在分叉口才能被看到；
- 需要绕过仲裁/安全检查/目标判定才能“成功”；
- 出现碰撞、越界、不可解释的模型/执行不一致。

---

## 10. 未确认事项

1. **当前 CARLA 服务端版本和加载地图**：本次没有运行服务；2000 端口空闲，
   20000 端口不是已确认的 CARLA。最近报告为 0.10.0 + `UndergroundCarPark`，
   但不是本次现场证据。
2. **当前地图的运行时 waypoint 数/拓扑**：xodr 文件证据已足够证明无分叉，
   但没有在本次运行中再次调用 `get_topology()`；运行时 `waypoint.next()` 未测。
3. **`Town10HD_Opt` 在当前自定义包中能否真实加载**：静态资产齐全，但未运行；
   未验证 cook 依赖是否完整、地图是否可加载、碰撞/导航是否正常。
4. **Town10 J719 的两分支实际可行驶性**：车道宽度/几何静态可算，但车辆转弯、
   安全射线、地面探测、碰撞均未运行验证。
5. **OpenDRIVE 生成**：未调用 `generate_opendrive_world()`；未生成最小 xodr；
   未验证当前 fork 包缺 `OpenDriveMap.umap` 时的实际错误表现；未验证
   `wall_height`、`smooth_junctions`、`additional_width` 的实际效果。
6. **Taichu 服务**：未调用、未修改；本次不涉及真实模型输出。
7. **视觉分叉**：未检查停车场/Town10 的相机图像，无法判断“模型能否在图像中
   看出分叉”；这是下一任务的现场工作。
8. **跨分支连通性**：Town10 是连通城市；两个 goal 的“互不可达”必须靠项目
   图截断实现，不能靠地图本身。该设计需在下一任务明确记录。

---

## 11. 明确声明

- 本任务**没有实施分叉地图**。
- 本任务**没有证明真实分叉导航已经成功**。
- 本任务**没有修改**生产代码、测试、配置、地图、路网或提示词。
- 本任务**没有重建、替换或提交** Kernel Host / Git 状态。
- 本任务**没有启动** CARLA 服务；因此报告中所有运行时能力均标为
  `[未验证]`，没有用静态源码/文档冒充现场运行结果。

---

## 12. 附：本次关键命令与输出（可追溯）

```text
[命令] git rev-parse HEAD
2d88614bff8ccef2897b8178bf30a2835166c8b0

[命令] git status --porcelain | wc -l
145

[命令] /home/gaosong/workspace/.venv-carla010/bin/python \
  -c "import carla; print(carla.Client('127.0.0.1',2000).get_client_version())"
0.10.0

[命令] python -c "print(carla.Client.generate_opendrive_world.__doc__)"
generate_opendrive_world(Client, (str)opendrive
  [, (OpendriveGenerationParameters)parameters=...
  [, (bool)reset_settings=True]]) -> World

[命令] python -c "p=carla.OpendriveGenerationParameters(); print(dir(p))"
additional_width, enable_mesh_visibility, enable_pedestrian_navigation,
max_road_length, smooth_junctions, vertex_distance, wall_height

[命令] grep -c '<road ' UndergroundCarPark.xodr; ...
UndergroundCarPark: roads=1 junctions=0 connections=0 size=1189
Town10HD_Opt:      roads=108 junctions=9 connections=85 size=1857682

[命令] 按 CARLA MapBuilder::GetLaneNext/GetJunctionLanes 规则复算 Town10HD_Opt.xodr
true junction-level fork cases: 13
J719: road 5 lane -1 -> ((736, -1), (795, -1))

[命令] find BuildFork/Package/... -iname 'OpenDriveMap*'
（无结果）

[命令] ls /home/gaosong/workspace/CARLA_0.10.0/CarlaUnreal/Content/Carla/Maps/
OpenDriveMap.umap  OpenDriveMap.uexp  OpenDriveMap_BuiltData.uasset
Town10HD_Opt.umap  Mine_01.umap       TestMaps/EmptyMap.umap ...

[命令] (exec 3<>/dev/tcp/127.0.0.1/2000)  → PORT2000_FREE
[命令] pgrep -af CarlaUnreal              → 无 CARLA 进程
[命令] CARLA client connect 127.0.0.1:20000
→ msgpack std::bad_cast（端口不是已确认的 CARLA）
```
