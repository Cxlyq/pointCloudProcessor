# pointCloudProcessor

`pointCloudProcessor` 是一套基于 **ROS 2 (C++17)** 与 **Open3D** 的机载雷达大尺度三维点云处理与白模重建系统。流水线覆盖从原始雷达点云与载机 GPS 位姿输入、地面分割、非地面障碍物聚类、三维白模表面重建（地形曲面 + 建筑物包围盒/轮廓白模 + 高压铁塔/输电线 CAD 融合）、流式帧间刚体配准，到末端三维累计渲染与 DIS 光流插帧展示的全链路处理，同时支持单机全量运行与双板（如 RK3588）分布式部署。

---

## 目录

- [1. 系统架构与运行环境](#1-系统架构与运行环境)
- [2. 项目代码结构](#2-项目代码结构)
- [3. 项目功能包说明](#3-项目功能包说明)
- [4. 编译方法](#4-编译方法)
- [5. 中间结果保存参数说明](#5-中间结果保存参数说明)
- [6. 系统运行命令](#6-系统运行命令)
- [7. 详细文档与辅助工具索引](#7-详细文档与辅助工具索引)

---

## 1. 系统架构与运行环境

### 1.1 系统数据流架构

```text
                       ┌────────────────────────────────────────────────────┐
                       │                 bringup (主控节点)                 │
                       │  按优先级拉起 / 优雅退出 / 日志过滤 / 瓶颈耗时监控  │
                       └────────────────────────────────────────────────────┘

[io_handlers] ──(/io/raw_pointcloud: O3DPointCloud)──► [ground_segmentation]
      │                                                   │            │
      │                                     (/gs/ground_pointcloud)    (/gs/non_ground_pointcloud)
      │                                                   │            │
      │                                                   │            ▼
      │                                                   │      [clustering] (常规 / PT 模式)
      │                                                   │            │
      │                                                   │   (/clustering/clustered_pointcloud)
      │                                                   ▼            ▼
      ├──(/io/plane/state: PlaneState)───────────► [reconstruction] ◄──┘ (geo_pt 模式直接订阅非地面点)
      │                                                   │
      └──(/io/query_nearby_towers: Service)◄──────────────┘
                                                          │
                                             (/reconstruction/white_mesh: O3DMesh)
                                                          │
                                                          ▼
[io_handlers (/io/plane/state)] ─────────────────► [flow_alignment]
                                                          │
                                             (/flow/aligned_mesh: O3DMesh)
                                                          │
                                                          ▼
[io_handlers (/io/plane/state)] ─────────────────► [visualization]

[connection_test]  mesh_publisher ──(/mesh_topic: O3DMesh)──► mesh_subscriber (独立双板带宽/延迟压测)
```

- **单机与分布式切分**：系统支持单机同时运行全部 6 个核心流水线节点，也可通过 `bringup` 将计算拆分为两块开发板：
  - **开发板 1（前序点云处理与白模重建）**：`io_handlers` $\to$ `ground_segmentation` $\to$ `clustering` $\to$ `reconstruction`
  - **开发板 2（流式配准与三维渲染）**：`flow_alignment` $\to$ `visualization`
- **推荐启动顺序**：由下游到上游（`visualization` $\to$ `flow_alignment` $\to$ `reconstruction` $\to$ `clustering` $\to$ `ground_segmentation` $\to$ `io_handlers`），确保消费者先就绪，避免启动初期丢失首帧数据。

### 1.2 环境与核心依赖

- **系统与框架**：Ubuntu 22.04 + ROS 2 Humble（支持 x86_64 与 ARM64 / RK3588），C++17，CMake $\ge 3.10$，`colcon`
- **核心 C++ 依赖库**：
  - `Open3D`（CMake 构建脚本在 `/usr/local` 下查找）
  - `Eigen3`
  - `OpenCV`（`core`、`highgui`、`imgproc`、`video`，用于光流插帧与显示）
  - `message_filters`（多路话题 `ApproximateTime` 同步）
  - `X11`（Linux `libx11-dev`，用于 `NativeFrameWindow` 原生窗口加速渲染）与 `Threads`
  - `nlohmann/json`（已内置单头文件 [`src/io_handlers/include/nlohmann/json.hpp`](src/io_handlers/include/nlohmann/json.hpp)）
- **离线脚本与容器环境**：
  - Python 工具脚本位于 `utils/`，依赖 `numpy`、`scipy`、`open3d` 等（见各工具 README）。
  - Docker 容器构建与运行脚本位于 [`cmd/Docker/Dockerfile`](cmd/Docker/Dockerfile) 与 [`cmd/Docker/run_docker.sh`](cmd/Docker/run_docker.sh)。

---

## 2. 项目代码结构

```text
pointCloudProcessor/
├── assets/                                   # 三维静态模型与样本资产
│   ├── power-transmission-tower/             # 高压输电铁塔模型 (.glb / .ply 及减面优化版本)
│   │   ├── powerTransmissionTower.ply
│   │   ├── powerTransmissionTower_optimized.ply
│   │   ├── powerTransmissionTower_optimized5.ply
│   │   └── powerTransmissionTower_optimized9.ply   # 当前默认使用的高压塔白模
│   └── sample/
│       └── terrain_sample.ply                # 地形网格样本
├── cmd/                                      # 编译、运行指令与 Docker 部署脚本
│   ├── build.sh                              # ROS 2 分包 Release 编译脚本
│   ├── inst.txt                              # 常用编译、单机/双板启动与分模块调试命令集
│   └── Docker/                               # ARM64 ROS 2 Humble 容器镜像配置与启动脚本
│       ├── Dockerfile
│       └── run_docker.sh
├── dataset/                                  # 实测/仿真数据集与运行中间结果输出目录
│   ├── City/                                 # 城区点云与 Overture GeoJSON / GPS 数据
│   ├── Wild/                                 # 野外点云、载机航迹与高压塔 GPS 数据
│   ├── GeoInfo/                              # 地理先验数据 (City / Wild)
│   ├── sim_radar_output/                     # 仿真地形雷达扫描点云序列
│   ├── Verify/                               # 算法校验测试数据
│   └── result/                               # 节点中间点云 / 白模保存输出目录
├── doc/                                      # 系统设计、各功能包详细文档与流程图
│   ├── pc_msgs.md                            # 自定义消息与服务接口文档
│   ├── io_handlers.md                        # 数据输入与仿真节点文档
│   ├── ground_segmentation.md                # 地面分割节点文档
│   ├── clustering.md                         # 障碍物聚类节点文档
│   ├── reconstruction.md                     # 三维白模重建节点文档
│   ├── flow_alignment.md                     # 流式配准节点文档
│   ├── visualization.md                      # 三维渲染与插帧节点文档
│   ├── bringup.md                            # 总起主控与性能监控文档
│   ├── connection_test.md                    # 跨机带宽与延迟压测文档
│   ├── RK3588_netconfig.md                   # 双板网桥、NAT 与 ROS 2 跨机通信部署手册
│   ├── frame_interpolation/                  # DIS 光流插帧技术文档与版本对照
│   └── diagrams/                             # 系统架构与优化流程图 (.drawio / .png)
├── src/                                      # ROS 2 C++ 功能包源码
│   ├── pc_msgs/                              # 自定义 ROS 2 消息与服务接口包
│   │   ├── msg/                              # O3DPointCloud, ClusteredPointCloud, O3DMesh, PlaneState, PowerTowerGPS
│   │   └── srv/                              # QueryNearbyTowers.srv
│   ├── io_handlers/                          # 数据源读取、内存预加载与高压塔查询服务包
│   │   ├── config/io_config.yaml
│   │   ├── include/nlohmann/json.hpp
│   │   ├── launch/                           # io_simLidarDataFlow.launch.py, io_simPlaneDataFlow.launch.py
│   │   └── src/                              # sim_lidar_data_flow_node.cpp, sim_plane_data_flow_node.cpp
│   ├── ground_segmentation/                  # 地面分割功能包 (GMZ / RANSAC)
│   │   ├── config/gs_config.yaml
│   │   ├── launch/                           # gs_gmz.launch.py, gs_ransac.launch.py
│   │   └── src/                              # gmz_node.cpp, ransac_node.cpp
│   ├── clustering/                           # 非地面障碍物并行聚类功能包
│   │   ├── config/c_config.yaml
│   │   ├── launch/c_pdbscan.launch.py
│   │   └── src/parallel_dbscan_node.cpp
│   ├── reconstruction/                       # 三维地形/建筑/电力设施白模重建功能包
│   │   ├── config/r_config.yaml
│   │   ├── include/reconstruction/           # terrain_height_grid.hpp, power_line_builder.hpp, delaunator.hpp
│   │   ├── launch/                           # r_g_poisson_ng_obb.launch.py, r_g_poisson_ng_obb_pt.launch.py,
│   │   │                                     # r_g_poisson_ng_geo_pt.launch.py, r_g_poisson_ng_qh.launch.py,
│   │   │                                     # r_g_dln_ng_qh.launch.py, r_reconstruction.launch.py
│   │   └── src/                              # 各重建模式节点源码
│   ├── flow_alignment/                       # 滑动窗口多尺度 Trimmed Point-to-Plane ICP 配准包
│   │   ├── config/flow_alignment_params.yaml
│   │   ├── launch/flow_alignment.launch.py
│   │   └── src/flow_alignment_node.cpp
│   ├── visualization/                        # 离线累计渲染、Open3D 动画与 DIS 光流插帧可视化包
│   │   ├── config/                           # v_config.yaml, v_dis_ultrafast_config.yaml,
│   │   │                                     # v_dis_bidirectional_config.yaml, v_dis_quality_x20_config.yaml
│   │   ├── include/visualization/            # dis_frame_interpolator.hpp, native_frame_window.hpp
│   │   ├── launch/                           # v_vis.launch.py, v_dis_*.launch.py
│   │   └── src/                              # visualization_node.cpp, offline_terrain_display.hpp, ...
│   ├── bringup/                              # 统一主控拉起、日志过滤与全局效率监控包
│   │   ├── config/                           # bring_up.yaml, bring_up_board1.yaml, bring_up_board2.yaml
│   │   ├── launch/bring_up.launch.py
│   │   └── src/bringup_node.cpp
│   └── connection_test/                      # 跨板以太网/DDS 大包吞吐与延迟压测包
│       └── src/                              # mesh_publisher.cpp, mesh_subscriber.cpp
├── utils/                                    # 离线 Python 数据处理、仿真与精度评估工具集
│   ├── buildingPrior/                        # Overture Maps 建筑轮廓与高度先验拉取脚本
│   ├── GPSMatch/                             # 点云地理配准、地面匹配与航迹可视化脚本
│   ├── plyModelTools/                        # 铁塔模型减面与面数统计工具
│   ├── pointCloudFilter/                     # 离线点云半径剪切与离群点滤波脚本
│   ├── registration/                         # 离线 4D 雷达点云配准实验 (Power ICP / NDT)
│   ├── simDataGenerate/                      # 仿真地形白模与无人机雷达扫描数据生成器
│   └── verify/                               # 地面校正与建筑重建定量评估套件
├── build/                                    # colcon 编译中间产物（编译后生成）
├── install/                                  # colcon 安装与环境 setup 脚本目录（编译后生成）
└── log/                                      # colcon 构建与运行日志目录
```

---

## 3. 项目功能包说明

`src/` 目录下共包含 **9 个 ROS 2 功能包**，总览如下：

| 功能包 | 核心职责 | 主要可执行文件 | 核心通信接口（默认） | 配置文件 | 详细文档 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `pc_msgs` | 自定义点云、网格、载机与铁塔消息/服务接口 | —（接口生成包） | 5 个 `.msg` + 1 个 `.srv` | — | [doc/pc_msgs.md](doc/pc_msgs.md) |
| `io_handlers` | 雷达点云预加载回放、载机位姿同步发布与高压塔空间查询服务 | `sim_lidar_data_flow_node`<br>`sim_plane_data_flow_node` | 发布 `/io/raw_pointcloud`、`/io/plane/state`<br>服务 `/io/query_nearby_towers` | [`io_config.yaml`](src/io_handlers/config/io_config.yaml) | [doc/io_handlers.md](doc/io_handlers.md) |
| `ground_segmentation` | $O(N)$ GMZ 地面滤波（异常点抑制/屋顶孤岛剔除/局部坡面拟合）与 RANSAC 基线 | `gmz_node`<br>`ransac_node` | 订阅 `/io/raw_pointcloud`<br>发布 `/gs/ground_pointcloud`、`/gs/non_ground_pointcloud` | [`gs_config.yaml`](src/ground_segmentation/config/gs_config.yaml) | [doc/ground_segmentation.md](doc/ground_segmentation.md) |
| `clustering` | 极坐标/局部欧氏特征工程、距离密度平衡、并行 DBSCAN 与四重异常簇过滤 | `parallel_dbscan_node` | 订阅 `/gs/non_ground_pointcloud`<br>发布 `/clustering/clustered_pointcloud` | [`c_config.yaml`](src/clustering/config/c_config.yaml) | [doc/clustering.md](doc/clustering.md) |
| `reconstruction` | 泊松/Delaunay 地面重建、2.5D 竖直 OBB/凸包/GeoJSON 建筑拉伸、高压塔与高压线白模融合 | `reconstruction_g_poisson_ng_obb_pt_node`<br>`reconstruction_g_poisson_ng_obb_node`<br>`reconstruction_g_poisson_ng_geo_pt_node` 等 | 订阅地面点、聚类点（或非地面点）、`/io/plane/state`<br>调用 `/io/query_nearby_towers`<br>发布 `/reconstruction/white_mesh` | [`r_config.yaml`](src/reconstruction/config/r_config.yaml) | [doc/reconstruction.md](doc/reconstruction.md) |
| `flow_alignment` | 滑动窗口局部子图 + 多尺度 Trimmed Point-to-Plane ICP + GPS 门控平滑对齐 | `flow_alignment_node` | 订阅 `/reconstruction/white_mesh`、`/io/plane/state`<br>发布 `/flow/aligned_mesh`、`/flow/registration_stats`、`/flow/aligned_pointcloud` | [`flow_alignment_params.yaml`](src/flow_alignment/config/flow_alignment_params.yaml) | [doc/flow_alignment.md](doc/flow_alignment.md) |
| `visualization` | 离线 GPS 跟随累计渐进渲染、Open3D 多机位流动动画与 DIS 稠密光流实时插帧 | `visualization_node` | 订阅 `/flow/aligned_mesh`（默认）或 `/reconstruction/white_mesh`、`/io/plane/state`、`/flow/registration_stats` | [`v_config.yaml`](src/visualization/config/v_config.yaml) 等 | [doc/visualization.md](doc/visualization.md) |
| `bringup` | 全流水线优先级拉起、优雅退出、终端日志按节点/等级过滤与全阶段耗时瓶颈分析 | `bringup_node` | 可选订阅效率监控话题；默认零 DDS 开销解析子节点 `[STAGE-DONE]` 日志 | [`bring_up.yaml`](src/bringup/config/bring_up.yaml) 等 | [doc/bringup.md](doc/bringup.md) |
| `connection_test` | 双板/本机以太网与 DDS 大包传输帧率、单向延迟及带宽基准压测 | `mesh_publisher`<br>`mesh_subscriber` | 发布/订阅 `/mesh_topic`（`O3DMesh`） | — | [doc/connection_test.md](doc/connection_test.md) |

### 各功能包核心功能详述

1. **`pc_msgs`**
   - 定义面向 Open3D 零拷贝友好的一维扁平数组消息：[`O3DPointCloud.msg`](src/pc_msgs/msg/O3DPointCloud.msg)、[`ClusteredPointCloud.msg`](src/pc_msgs/msg/ClusteredPointCloud.msg)、[`O3DMesh.msg`](src/pc_msgs/msg/O3DMesh.msg)，以及载机状态 [`PlaneState.msg`](src/pc_msgs/msg/PlaneState.msg) 和铁塔消息 [`PowerTowerGPS.msg`](src/pc_msgs/msg/PowerTowerGPS.msg)。
   - 定义服务 [`QueryNearbyTowers.srv`](src/pc_msgs/srv/QueryNearbyTowers.srv)，输入载机经纬度和查询半径，返回附近高压塔经纬高及 `line_ids`、`point_indices`（用于同线路相邻高压塔连线与偏航对齐）。

2. **`io_handlers`**
   - `sim_lidar_data_flow_node`：启动时将 `dataset_dir` 下所有 `.ply` 点云文件预加载至内存，按指定频率定时发布 `/io/raw_pointcloud`。
   - `sim_plane_data_flow_node`：除预加载 `.ply` 外，解析 `extend_data.json` 与 `powerLineGPS.json`，以相同纳秒时间戳同步发布 `/io/raw_pointcloud` 与 `/io/plane/state`，并提供基于 Haversine 大圆距离的 `/io/query_nearby_towers` 查询服务。

3. **`ground_segmentation`**
   - `gmz_node`（默认推荐）：基于 2D 联合哈希网格最低点（Grid Minimum Z）实现 $O(N)$ 地面分离，内置 $3\times 3$ 邻域极低异常点抑制、基于平滑边 BFS 的大型建筑屋顶孤岛抑制与反距离加权（IDW）地面回填、$3\times 3$ 局部连续坡面梯度拟合，输出稀疏地面代表点与剔除地下噪点后的非地面点。
   - `ransac_node`：基于 Open3D `SegmentPlane` 的随机抽样一致平面分割备用节点。

4. **`clustering`**
   - `parallel_dbscan_node`：将非地面点平移至可配置传感器原点，支持极坐标投影（`use_polar_features: true`）或局部欧氏缩放（`false`），配合距离密度平衡（`enable_range_balancing`）和径向/方位/俯仰各向异性权重执行并行 DBSCAN；随后基于点数上限、最大物理跨度、最小垂直高度与水平/高度扁平比四重阈值过滤超大森林连片与贴地扁平噪点。

5. **`reconstruction`**（包含 6 个可执行节点）
   - `reconstruction_g_poisson_ng_obb_node`：泊松八叉树地面曲面重建 + 分位数密度去泡泡裁剪 + `128×128` 2D 地形高程索引 [`TerrainHeightGrid`](src/reconstruction/include/reconstruction/terrain_height_grid.hpp)，完成地面以下点过滤、2.5D 竖直旋转外接长方体（`use_upright_obb`）构建与地形防穿模抬升。
   - `reconstruction_g_poisson_ng_obb_pt_node`（`bring_up.yaml` 默认）：在 OBB 节点基础上通过 `message_filters::ApproximateTime` 同步 `PlaneState`，调用 `/io/query_nearby_towers` 将附近高压塔转换至 ENU/局部雷达坐标并依附地形高程插入 CAD 白模；借助 [`power_line_builder.hpp`](src/reconstruction/include/reconstruction/power_line_builder.hpp) 自动对齐铁塔偏航并生成同线路抛物线弧垂高压线网格（支持 `single`/`multi` 模式），还可通过 `enable_architecture_mesh` 控制是否包含建筑物白模。
   - `reconstruction_g_poisson_ng_geo_pt_node`：面向城市场景的离线 GeoJSON 建筑先验版本，不再依赖 `clustering`，直接读取 `overture_buildings.geojson` 建筑轮廓（支持 `footprint` 精确轮廓拉伸或 `obb` 外接盒），可选利用 `/gs/non_ground_pointcloud` 为缺失高度的建筑估算楼高及过滤未命中点云的建筑，并保留高压塔注入。
   - `reconstruction_g_poisson_ng_qh_node`：泊松地面 + 非地面凸包（QuickHull）。
   - `reconstruction_g_dln_ng_qh_node`：2.5D Delaunay 三角剖分（[`delaunator.hpp`](src/reconstruction/include/reconstruction/delaunator.hpp)）地面 + 凸包。
   - `reconstruction_node`：基础通用白模重建节点。

6. **`flow_alignment`**
   - `flow_alignment_node`：维护滑动窗口局部子图（Sliding Window Map，默认 4 帧并体素下采样），执行多尺度金字塔（$8r \to 4r \to 2r$）Trimmed Point-to-Plane ICP（法向夹角过滤 + 保留前 $\alpha$ 最优残差对应对）。开启 `use_gps_init: true` 时，按纳秒时间戳精确匹配 `PlaneState` 提供高精度初值 `T0`，对 ICP 结果执行质量与偏离门控及 20% EMA/Slerp 平滑更新，消除长航程漂移与单帧跳变。

7. **`visualization`**
   - `visualization_node` 支持三种渲染工作模式：
     - **离线地形渐进展示模式**（`offline_terrain_display: true`，[`v_config.yaml`](src/visualization/config/v_config.yaml) 默认）：按时间戳配对世界系网格与 `PlaneState`，以 5m 2D 网格去重累计全局白模，在两帧导航位姿间以 60 步 / 30 FPS 并发软光栅渲染与远景 Smoothstep 渐变融合。
     - **Open3D 传送带流动动画模式**（`offline_terrain_display: false` 且 `animation_enabled: true`）：支持多视口（如 `cam_front`、`cam_top`）与滑动视锥动态装卸。
     - **DIS 稠密光流实时插帧模式**（`interpolation_enabled: true`，[`v_dis_*.yaml`](src/visualization/config/v_dis_bidirectional_config.yaml)）：Open3D 离屏渲染真值帧，由 `DisFrameInterpolator` 计算单向/双向 DIS 光流插入 4~19 帧过渡画面，并通过 `NativeFrameWindow`（Linux 原生 X11 / OpenCV HighGUI 双后端）低延迟显示。

8. **`bringup`**
   - `bringup_node`：根据 `bring_up.yaml`、`bring_up_board1.yaml` 或 `bring_up_board2.yaml` 按优先级逐个拉起使能节点（`fork` + 独立进程组），退出时支持逆序发送 `SIGINT`/`SIGKILL` 优雅回收；为每个子节点独立建管道并按 `INFO` / `WARN` / `ERROR` / `NONE` 与包前缀过滤日志；支持零 DDS 开销监听 `[STAGE-DONE]` 信号，定期汇总端到端吞吐 FPS 及各阶段耗时，自动标记 `<-- [BOTTLENECK]`。

9. **`connection_test`**
   - `mesh_publisher` 与 `mesh_subscriber`：构造包含 4000 个三角面的标准 `O3DMesh` 载荷，以 `KeepLast(5)` + `Reliable` QoS 高频收发，每秒输出实时 FPS、平均单向网络延迟（ms）及吞吐带宽（MB/s）。

---

## 4. 编译方法

项目采用 ROS 2 `colcon` 构建系统。所有构建脚本与常用命令参考 [`cmd/build.sh`](cmd/build.sh) 与 [`cmd/inst.txt`](cmd/inst.txt)。

### 4.1 推荐分包编译流程（参考 [`cmd/build.sh`](cmd/build.sh)）

[`cmd/build.sh`](cmd/build.sh) 采用**先接口包、后业务包**的顺序依次编译，关键参数含义如下：
- **先编 `pc_msgs` 并 `source install/setup.bash`**：生成自定义消息/服务的 C++ 头文件，确保所有下游功能包均可找到 `pc_msgs`。
- **`MAKEFLAGS="-j2"`**：限制并行编译任务数为 2，防止在 RK3588 等嵌入式 ARM 开发板上同时编译 Open3D / Eigen 模板代码导致内存溢出（OOM）。
- **`--symlink-install`**：为 Python Launch 脚本与 YAML 参数文件创建软链接，后续修改 `config/*.yaml` 或 `launch/*.py` 时无需重新编译即可生效。
- **`--cmake-args -DCMAKE_BUILD_TYPE=Release`**：启用 `-O3` 编译优化，保障点云滤波、聚类、泊松重建与 ICP 的实时性能。

> [!WARNING]
> [`cmd/build.sh`](cmd/build.sh) 第 1 行默认包含容器内路径 `cd /root/Projects/pointcloud_607_roscpp`。如果在宿主机或其他路径下直接执行，请先修改该路径，或在当前工作空间根目录（`pointCloudProcessor/`）直接运行下方命令：

```bash
# 1. 在项目根目录下先编译接口包 pc_msgs 并加载环境
MAKEFLAGS="-j2" colcon build --packages-select pc_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 2. 依次编译其余功能包（启用 symlink-install 与 Release 优化）
MAKEFLAGS="-j2" colcon build --packages-select bringup --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select io_handlers --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select ground_segmentation --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select clustering --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select reconstruction --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select flow_alignment --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select visualization --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
MAKEFLAGS="-j2" colcon build --packages-select connection_test --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 3. 刷新工作空间环境变量（Bash / Zsh 二选一）
source install/setup.bash
# source install/setup.zsh
```

### 4.2 全量一键编译与增量编译（参考 [`cmd/inst.txt`](cmd/inst.txt)）

```bash
# 全量 Release 编译（内存充裕的主机适用）
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# 全量 Release + symlink-install 编译（限 2 线程防 OOM）
MAKEFLAGS="-j2" colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 指定单包或多包增量编译（例如仅修改了 reconstruction 与 visualization）
MAKEFLAGS="-j2" colcon build --packages-select reconstruction visualization --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 编译完成后加载环境（Zsh 环境使用 setup.zsh）
source install/setup.bash
# source install/setup.zsh
```

### 4.3 Docker 容器环境编译与运行（可选）

对于 ARM64 开发板部署，仓库在 `cmd/Docker/` 下提供了 [`Dockerfile`](cmd/Docker/Dockerfile)（基于 `arm64v8/ros:humble-ros-core-jammy`）与启动脚本 [`run_docker.sh`](cmd/Docker/run_docker.sh)。使用前请根据本机实际路径修改 [`run_docker.sh`](cmd/Docker/run_docker.sh) 中的 `HOST_WORK_DIR` 和 `HOST_DATA_DIR`：

```bash
# 允许本地 root 访问 X Server（用于容器内 GUI 渲染）并启动容器
bash cmd/Docker/run_docker.sh
```

---

## 5. 中间结果保存参数说明

流水线中的 4 个核心算法包均支持按帧将中间点云或三角网格落盘保存为 `.ply` 文件，方便使用 **CloudCompare** 或 **Open3D** 进行离线精度检查与可视化对比。文件名中的 `<sec>_<nanosec>` 均直接取自上游 `io_handlers` 打上的 ROS 消息时间戳，确保各阶段输出按帧严格一一对应。

> [!TIP]
> 磁盘写入 `.ply` 文件会产生明显的 I/O 开销。正式性能压测或实时运行流水线时，建议保持所有保存开关为 `false`。

### 5.1 中间结果保存参数总览

| 功能包 | 支持保存的节点 | 配置文件 | 目录参数 | 保存开关参数 | 输出文件命名格式 | 目录与斜杠处理逻辑 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `ground_segmentation` | `gmz_node` | [`gs_config.yaml`](src/ground_segmentation/config/gs_config.yaml) | `data_saved_dir` | `enable_sparse_ground_points_saving`<br>`enable_ground_points_saving`<br>`enable_non_ground_points_saving` | `sparse_gpcd_<sec>_<nanosec>.ply`<br>`full_gpcd_<sec>_<nanosec>.ply`<br>`nongpcd_<sec>_<nanosec>.ply` | **不自动创建目录，也不自动补 `/`**：目录须提前存在且末尾**必须带 `/`** |
| `clustering` | `parallel_dbscan_node` | [`c_config.yaml`](src/clustering/config/c_config.yaml) | `data_saved_dir` | `enable_colored_pc_saving`<br>`save_noise_points` | `colored_clustered_pcd_<sec>_<nanosec>.ply` | 自动归一化路径并自动递归创建缺失目录 |
| `reconstruction` | `reconstruction_g_poisson_ng_obb_node`<br>`reconstruction_g_poisson_ng_obb_pt_node`<br>`reconstruction_g_poisson_ng_geo_pt_node` | [`r_config.yaml`](src/reconstruction/config/r_config.yaml) | `data_saved_dir` | `enable_terrain_mesh_saving`<br>`enable_architecture_mesh_saving`<br>`enable_combined_mesh_saving` | `terrain_<sec>_<nanosec>.ply`<br>`architecture_<sec>_<nanosec>.ply`<br>`combined_<sec>_<nanosec>.ply` | 任一开关开启且路径非空时，自动补 `/` 并自动递归创建缺失目录 |
| `flow_alignment` | `flow_alignment_node` | [`flow_alignment_params.yaml`](src/flow_alignment/config/flow_alignment_params.yaml) | `data_saved_dir` | `enable_aligned_saving`<br>`enable_map_saving` | `aligned_<sec>_<nanosec>.ply`<br>`map_<sec>_<nanosec>.ply` | 任一开关开启且路径非空时，自动补 `/` 并自动递归创建缺失目录 |

### 5.2 各包保存参数详解

#### 1) `ground_segmentation`（[`src/ground_segmentation/config/gs_config.yaml`](src/ground_segmentation/config/gs_config.yaml)）

仅 `gmz_node` 支持保存中间点云（`ransac_node` 不支持）：

```yaml
gmz_node:
  ros__parameters:
    data_saved_dir: "/path/to/output/pc/"    # 必须提前创建该目录，且末尾必须带 '/'
    enable_sparse_ground_points_saving: false # 保存稀疏地面代表点云 -> sparse_gpcd_<sec>_<nanosec>.ply
    enable_ground_points_saving: false        # 保存全量地面点云     -> full_gpcd_<sec>_<nanosec>.ply
    enable_non_ground_points_saving: false    # 保存非地面障碍物点云 -> nongpcd_<sec>_<nanosec>.ply
```

- `data_saved_dir`（`string`）：仅在非空时触发保存。由于源码直接执行字符串拼接 `data_saved_dir_ + "sparse_gpcd_" + ...`，**必须确保目录已手动创建且结尾包含 `/`**。

#### 2) `clustering`（[`src/clustering/config/c_config.yaml`](src/clustering/config/c_config.yaml)）

`parallel_dbscan_node` 支持按聚类标签赋予不同颜色并导出为 `.ply`：

```yaml
parallel_dbscan_node:
  ros__parameters:
    data_saved_dir: "/path/to/output/pc/"  # 启用保存时若目录不存在会自动递归创建
    enable_colored_pc_saving: false        # 保存着色聚类点云 -> colored_clustered_pcd_<sec>_<nanosec>.ply
    save_noise_points: false               # false: 仅保存有效簇；true: 噪声点 (label == -1) 涂灰一并保存
```

- `enable_colored_pc_saving`（`bool`，默认 `false`）：为每个有效聚类簇生成可区分的 HSV 颜色并保存点云。
- `save_noise_points`（`bool`，默认 `false`）：仅在 `enable_colored_pc_saving: true` 时生效，控制是否将未聚类及被四重过滤剔除的噪声点（`label == -1`）涂为灰色一并写入文件。

#### 3) `reconstruction`（[`src/reconstruction/config/r_config.yaml`](src/reconstruction/config/r_config.yaml)）

支持保存的节点包括 `reconstruction_g_poisson_ng_obb_node`、`reconstruction_g_poisson_ng_obb_pt_node` 与 `reconstruction_g_poisson_ng_geo_pt_node`（基础 `reconstruction_node`、`qh` 与 `dln` 节点不支持保存）：

```yaml
reconstruction_g_poisson_ng_obb_pt_node:
  ros__parameters:
    enable_architecture_mesh: true         # 仅 obb_pt 节点有此开关；为 false 时不生成也不保存建筑白模
    data_saved_dir: "/path/to/output/"     # 启用任一保存开关时自动补 '/' 并自动创建目录
    enable_terrain_mesh_saving: false      # 保存地面泊松网格 -> terrain_<sec>_<nanosec>.ply
    enable_architecture_mesh_saving: false # 保存建筑白模网格 -> architecture_<sec>_<nanosec>.ply
    enable_combined_mesh_saving: false     # 保存完整融合白模 -> combined_<sec>_<nanosec>.ply
```

- 注意：在 `reconstruction_g_poisson_ng_obb_pt_node` 中，保存建筑网格要求同时满足 `enable_architecture_mesh: true` 与 `enable_architecture_mesh_saving: true`；`combined_<sec>_<nanosec>.ply` 包含当前帧所有已启用的要素（地形 + 建筑 + 高压塔/高压线）。

#### 4) `flow_alignment`（[`src/flow_alignment/config/flow_alignment_params.yaml`](src/flow_alignment/config/flow_alignment_params.yaml)）

`flow_alignment_node` 支持保存对齐后白模网格与滑动窗口地图点云：

```yaml
flow_alignment_node:
  ros__parameters:
    data_saved_dir: ""            # 例如 "/path/to/flow_alignment_out/"，开启保存时自动补 '/' 并创建目录
    enable_aligned_saving: false  # 保存刚体对齐至世界系后的白模网格 -> aligned_<sec>_<nanosec>.ply
    enable_map_saving: false      # 保存滑动窗口合并下采样点云     -> map_<sec>_<nanosec>.ply
```

---

## 6. 系统运行命令

### 6.0 运行前路径与环境检查

1. 在终端加载工作空间环境变量：
   ```bash
   source install/setup.bash
   # 若使用 zsh：
   # source install/setup.zsh
   ```
2. 根据本机路径核对配置文件中的路径参数：
   - [`src/io_handlers/config/io_config.yaml`](src/io_handlers/config/io_config.yaml)：确认 `sim_plane_data_flow_node.dataset_dir`（或 `sim_lidar_data_flow_node.dataset_dir`）指向真实数据集目录（`sim_plane_data_flow_node` 需目录下存在 `.ply` 文件以及 `extend_data.json`、`powerLineGPS.json`）。
   - [`src/reconstruction/config/r_config.yaml`](src/reconstruction/config/r_config.yaml)：确认 `tower_model_path` 指向本机的高压塔模型路径（如 `assets/power-transmission-tower/powerTransmissionTower_optimized9.ply`）；若使用城区 `geo_pt` 节点，还需确认 `dataset_dir` 或 `buildings_geojson_path` 指向有效的 `overture_buildings.geojson`。

### 6.1 使用 `bringup` 一键拉起（推荐，参考 [`cmd/inst.txt`](cmd/inst.txt)）

```bash
# 1) 单机模式（按优先级同时拉起全部 6 个核心节点与效率监控）
ros2 launch bringup bring_up.launch.py

# 2) 过滤杂乱日志（过滤普通 INFO，仅显示 WARNING / ERROR 异常）
ros2 launch bringup bring_up.launch.py log_level:=WARN

# 3) 完全静音子节点终端输出（仅保留带瓶颈标注的系统效率汇总）
ros2 launch bringup bring_up.launch.py show_output:=false

# 4) 双板分布式部署模式：
#    开发板 1 (io_handlers -> ground_segmentation -> clustering -> reconstruction):
ros2 launch bringup bring_up.launch.py board:=board1
#    开发板 2 (flow_alignment -> visualization):
ros2 launch bringup bring_up.launch.py board:=board2

# 5) 指定自定义 YAML 参数配置文件
ros2 launch bringup bring_up.launch.py config_file:=/path/to/custom_config.yaml
```

> [!NOTE]
> 双板分布式运行前，请确保两台设备处于同一局域网并统一设置 `ROS_DOMAIN_ID`（如 `export ROS_DOMAIN_ID=42`）、`export ROS_LOCALHOST_ONLY=0` 及时间同步（`chrony`），详细网桥与防火墙配置见 [`doc/RK3588_netconfig.md`](doc/RK3588_netconfig.md)。

### 6.2 分节点独立启动命令（调试用）

需要分终端单步启动或切换不同算法节点时，建议按**从下游到上游**的顺序分别拉起：

```bash
# ── 1. 可视化模块 (visualization) ───────────────────────────────────────────
# 默认离线 GPS 跟随 / 累计覆盖 / 远景渐变渲染（默认订阅 /flow/aligned_mesh）
ros2 launch visualization v_vis.launch.py
# [可选] 双向 DIS 5 倍光流插帧（默认订阅 /reconstruction/white_mesh）
ros2 launch visualization v_dis_bidirectional.launch.py
# [可选] 单向极速 DIS 5 倍插帧（默认订阅 /reconstruction/white_mesh）
ros2 launch visualization v_dis_ultrafast.launch.py
# [可选] 单向高清 DIS 20 倍插帧（默认订阅 /reconstruction/white_mesh）
ros2 launch visualization v_dis_quality_x20.launch.py

# ── 2. 流式配准模块 (flow_alignment) ────────────────────────────────────────
ros2 launch flow_alignment flow_alignment.launch.py

# ── 3. 白模重建模块 (reconstruction) ────────────────────────────────────────
# 常规泊松地面 + 2.5D 竖直 OBB 白模
ros2 launch reconstruction r_g_poisson_ng_obb.launch.py
# [常用/带高压塔] 泊松地面 + OBB + 高压铁塔 CAD 模型与高压线连线
ros2 launch reconstruction r_g_poisson_ng_obb_pt.launch.py
# [城区 GeoJSON 先验] 泊松地面 + Overture 建筑先验 + 高压铁塔（无需 clustering）
ros2 launch reconstruction r_g_poisson_ng_geo_pt.launch.py
# [其他对比方案] 泊松+凸包 / Delaunay+凸包
ros2 launch reconstruction r_g_poisson_ng_qh.launch.py
ros2 launch reconstruction r_g_dln_ng_qh.launch.py

# ── 4. 障碍物聚类模块 (clustering) ──────────────────────────────────────────
ros2 launch clustering c_pdbscan.launch.py

# ── 5. 地面分割模块 (ground_segmentation) ───────────────────────────────────
# 默认 GMZ 极速地面分割
ros2 launch ground_segmentation gs_gmz.launch.py
# [可选] RANSAC 平面拟合地面分割
ros2 launch ground_segmentation gs_ransac.launch.py

# ── 6. 数据输入模块 (io_handlers) ───────────────────────────────────────────
# 仅发送模拟雷达点云
ros2 launch io_handlers io_simLidarDataFlow.launch.py
# [常用] 发送雷达点云 + 同步载机位置状态 (PlaneState) + 提供高压塔查询服务
ros2 launch io_handlers io_simPlaneDataFlow.launch.py
```

> [!IMPORTANT]
> **话题对齐提示**：`v_vis.launch.py`（[`v_config.yaml`](src/visualization/config/v_config.yaml)）默认订阅 `/flow/aligned_mesh`，需配合 `flow_alignment` 节点使用；而三个 `v_dis_*.launch.py` 插帧配置默认订阅 `/reconstruction/white_mesh`（直连 `reconstruction`）。由于上述可视化 launch 文件直接加载各自 YAML 配置，如需切换订阅话题，请直接编辑对应 `src/visualization/config/*.yaml` 中的 `subscribe_topic`。

### 6.3 跨机 / 本机网络带宽与延迟测试（`connection_test`）

```bash
# 接收端（先启动，位于开发板 2 或本机终端 1）
ros2 run connection_test mesh_subscriber

# 发送端（后启动，位于开发板 1 或本机终端 2）
ros2 run connection_test mesh_publisher
```

---

## 7. 详细文档与辅助工具索引

### 7.1 `doc/` 专题技术文档

- 接口规范：[pc_msgs 接口定义说明](doc/pc_msgs.md)
- 系统总控：[bringup 节点与瓶颈监控说明](doc/bringup.md)
- 数据输入：[io_handlers 节点说明](doc/io_handlers.md)
- 地面滤波：[ground_segmentation 节点说明](doc/ground_segmentation.md)
- 障碍聚类：[clustering 节点说明](doc/clustering.md)
- 白模重建：[reconstruction 节点说明](doc/reconstruction.md)
- 流式配准：[flow_alignment 节点说明](doc/flow_alignment.md)
- 三维渲染：[visualization 节点说明](doc/visualization.md)
- 光流插帧：[DIS 实时光流插帧方案索引](doc/frame_interpolation/README.md)
- 网络压测：[connection_test 跨机带宽压测说明](doc/connection_test.md)
- 硬件组网：[RK3588 双板网络、网桥与 ROS 2 通信部署手册](doc/RK3588_netconfig.md)

### 7.2 `utils/` 离线辅助工具集

- 仿真数据集生成：[utils/simDataGenerate/README.md](utils/simDataGenerate/README.md)（地形白模生成与无人机机载雷达扫描仿真）
- 地面滤波定量验证：[utils/verify/ground_correction_verify/README.md](utils/verify/ground_correction_verify/README.md)
- 建筑重建定量验证：[utils/verify/architecture_verify/README.md](utils/verify/architecture_verify/README.md)
- 铁塔模型减面优化：[utils/plyModelTools/guide.md](utils/plyModelTools/guide.md)
- 离线配准技术报告：[utils/registration/registration_report.md](utils/registration/registration_report.md)
- 建筑先验与地理配准脚本：[`utils/buildingPrior/fetch_overture_buildings_ply.py`](utils/buildingPrior/fetch_overture_buildings_ply.py)、`utils/GPSMatch/`、`utils/pointCloudFilter/`
