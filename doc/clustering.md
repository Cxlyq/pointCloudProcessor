# clustering 节点说明文档

`clustering` 是点云处理流水线中的非地面物体聚类与障碍物分割功能包。它接收来自上游地面滤波后的悬浮非地面点云，支持以可配置传感器原点为基准的极坐标（或局部欧氏坐标）特征工程、物理量纲对齐、距离密度自适应平衡以及并行 DBSCAN 算法，将离散的三维点汇聚成独立的语义物体簇（如单座高压铁塔、孤立树木、建筑物等），并通过多维几何尺寸与扁平度滤波剔除超大连通巨团及贴地低矮噪点带，输出附带聚类标签的点云数据供后续三维白模外包盒构建使用。

---

## 1. 节点概览与设计目标

| 属性 | 内容 |
| :--- | :--- |
| **功能包名称** | `clustering` |
| **可执行文件** | `parallel_dbscan_node` |
| **主 C++ 类** | `ParallelDbscanNode` ([parallel_dbscan_node.cpp](../src/clustering/src/parallel_dbscan_node.cpp)) |
| **核心依赖** | ROS 2 (`rclcpp`), `pc_msgs`, `Open3D`, `Eigen3` |

### 核心设计目标：
1. **可配置传感器原点与双模式物理特征空间**：支持指定雷达参考站位原点（`sensor_origin_x/y/z`）并切换极坐标/局部欧氏特征模式（`use_polar_features`）。在极坐标模式下，将径向（$r$）、水平方位角（$\theta$）与天顶俯仰角（$\phi$）转换为距离加权的物理米制空间，并赋予三个维度独立的调参权重（$r_{\text{weight}}, \theta_{\text{weight}}, \phi_{\text{weight}}$）。
2. **距离密度平衡策略 (Range Balancing)**：解决激光雷达“近密远疏”的固有物理特性——防止近处点云过于密集粘连成超级大长方体，同时防止远端稀疏物体因间距过大被 DBSCAN 当作离群噪声遗漏。
3. **异常巨团与贴地薄片噪点四重防御过滤**：针对大面积森林连片以及地面未完全剥离导致的低矮贴地碎点带，引入点数上限（`cluster_max_samples`）、最大物理跨度（`max_cluster_extent`）、最小垂直高度（`min_cluster_height`）与最大水平/高度扁平比（`max_horizontal_to_height_ratio`）四重防御过滤，异常簇点就地置为 `-1` 噪声，并按实际存活有效簇数统计输出日志。
4. **多核并行与标准化信号输出**：借助 Open3D 内部并行加速 DBSCAN，维持低延迟高性能处理，输出标准化 `[STAGE-DONE]` 阶段日志。

---

## 2. 核心机制与算法原理

### 2.1 整体架构图

```
                /gs/non_ground_pointcloud (O3DPointCloud)
                                │
                                ▼
                 ┌─────────────────────────────┐
                 │    parallel_dbscan_node     │
                 │                             │
                 │ 1. 相对传感器原点坐标平移   │
                 │ 2. 极坐标转换/局部欧氏特征  │
                 │ 3. 距离密度平衡与尺度加权   │
                 │ 4. Open3D 并行 DBSCAN 聚类  │
                 │ 5. 四重异常几何特征过滤     │
                 └──────────────┬──────────────┘
                                │
                                ▼
            /clustering/clustered_pointcloud (ClusteredPointCloud)
                                │
                                ▼
                        [reconstruction]
                     (OBB 外接包围盒白模生成)
```

### 2.2 特征工程：传感器原点对齐与双模式映射

对非地面点云中的任意笛卡尔坐标 $(x, y, z)$，首先相对传感器原点 `(sensor_origin_x, sensor_origin_y, sensor_origin_z)` 计算局部相对坐标：
$$r_x = x - x_{\text{origin}}, \quad r_y = y - y_{\text{origin}}, \quad r_z = z - z_{\text{origin}}$$

1. **极坐标物理量纲对齐模式 (`use_polar_features: true`)**：
   * **球坐标分解**：
     $$r = \sqrt{r_x^2 + r_y^2 + r_z^2}, \quad \theta = \operatorname{atan2}(r_y, r_x), \quad \phi = \arcsin\!\left(\operatorname{clamp}\!\left(\frac{r_z}{\max(r, 10^{-6})},\; -1.0,\; 1.0\right)\right)$$
   * **自适应距离密度平衡**：若开启 `enable_range_balancing: true`，为消除远近距离点间距的二次方发散效应，引入参考距离 $r_{\text{ref}}$（默认 `2000.0 m`），计算有效平衡距离：
     $$r_{\text{eff}} = \sqrt{\max(r, 10^{-6}) \cdot r_{\text{ref}}}$$
     若关闭则 $r_{\text{eff}} = \max(r, 10^{-6})$。
   * **米制投影与各向异性空间映射**：将弧度角转换为对应有效半径下的弧长米制量，并乘以各轴权重：
     $$\tilde{x} = r \cdot r_{\text{weight}}, \quad \tilde{y} = (r_{\text{eff}} \cdot \theta) \cdot \theta_{\text{weight}}, \quad \tilde{z} = (r_{\text{eff}} \cdot \phi) \cdot \phi_{\text{weight}}$$

2. **局部欧氏空间模式 (`use_polar_features: false`)**：
   当点云已处于均匀密度场景或无需极坐标转换时，直接对相对笛卡尔坐标按三轴权重进行线性缩放：
   $$\tilde{x} = r_x \cdot r_{\text{weight}}, \quad \tilde{y} = r_y \cdot \theta_{\text{weight}}, \quad \tilde{z} = r_z \cdot \phi_{\text{weight}}$$

将生成的虚拟点云 $(\tilde{x}, \tilde{y}, \tilde{z})$ 送入 Open3D `ClusterDBSCAN` 执行并行聚类。

### 2.3 异常簇四重过滤防御机制

DBSCAN 输出标签后，节点立即统计每个非噪声簇 $l$ 的点数 $N_l$ 及原始笛卡尔坐标三维极值包围盒尺寸：
$$\Delta x_l = x_{l,\max} - x_{l,\min},\quad \Delta y_l = y_{l,\max} - y_{l,\min},\quad \Delta z_l = z_{l,\max} - z_{l,\min}$$
$$\text{extent}_l = \max(\Delta x_l, \Delta y_l, \Delta z_l), \quad \text{aspect}_l = \frac{\max(\Delta x_l, \Delta y_l)}{\max(\Delta z_l, 0.1)}$$

依次执行四重异常过滤判定（对应参数 $> 0$ 时生效）：
1. **点数上限过滤**：$N_l > \text{cluster\_max\_samples}$（防止超大规模连片森林/地面巨团）；
2. **物理跨度上限过滤**：$\text{extent}_l > \text{max\_cluster\_extent}$（防止跨多栋建筑物粘连成超限大盒）；
3. **最小高度跨度过滤**：$\Delta z_l < \text{min\_cluster\_height}$（过滤贴地矮小杂点）；
4. **扁平度比值过滤**：$\text{aspect}_l > \text{max\_horizontal\_to\_height\_ratio}$（剔除水平延展极长但垂直高度很薄的漏检地面带）。

满足上述任一异常条件的簇，其内部所有点的输出标签将被重置为 `-1`（噪声）；节点同时统计最终存活有效簇数量 `valid_cluster_count` 并在日志中输出。

---

## 3. 性能优化与确认信号规范

### 3.1 阶段确认标准日志格式
节点在处理完成并发布消息后，输出标准化日志：

```text
[STAGE-DONE] clustering: Frame %zu processed | Input: %zu, Clusters: %d | Time: %.2f ms
```

* **示例输出**：
  ```text
  [parallel_dbscan_node-3] [STAGE-DONE] clustering: Frame 1 processed | Input: 101860, Clusters: 28 | Time: 65.12 ms
  ```

---

## 4. 通信接口

### 4.1 订阅话题 (Subscribed Topics)

| 话题名称 | 消息类型 | 说明 |
| :--- | :--- | :--- |
| `subscribe_topic` (默认 `/gs/non_ground_pointcloud`) | [pc_msgs/msg/O3DPointCloud](../src/pc_msgs/msg/O3DPointCloud.msg) | 上游地面分割模块输出的悬浮非地面障碍物点云 |

### 4.2 发布话题 (Published Topics)

| 话题名称 | 消息类型 | 说明 |
| :--- | :--- | :--- |
| `publish_topic` (默认 `/clustering/clustered_pointcloud`) | [pc_msgs/msg/ClusteredPointCloud](../src/pc_msgs/msg/ClusteredPointCloud.msg) | 携带聚类类别标签（`labels`）的点云数据包 |

---

## 5. 参数配置说明

配置文件位于 [`src/clustering/config/c_config.yaml`](../src/clustering/config/c_config.yaml)。

| 参数名称 | 类型 | 默认值 | 参数功能说明 |
| :--- | :--- | :--- | :--- |
| `subscribe_topic` | `string` | `"/gs/non_ground_pointcloud"` | 订阅非地面点云话题 |
| `publish_topic` | `string` | `"/clustering/clustered_pointcloud"` | 发布聚类后点云话题 |
| `use_polar_features` | `bool` | `true` | 是否启用极坐标特征投影（`false` 时直接对相对笛卡尔坐标加权聚类） |
| `sensor_origin_x` | `double` | `0.0` | 传感器坐标原点 X 偏移量（米） |
| `sensor_origin_y` | `double` | `0.0` | 传感器坐标原点 Y 偏移量（米） |
| `sensor_origin_z` | `double` | `0.0` | 传感器坐标原点 Z 偏移量（米） |
| `r_ref` | `double` | `2000.0` | 密度平衡参考基准距离（米） |
| `r_weight` | `double` | `1.0` | 径向距离（或局部 X）特征权重 |
| `theta_weight` | `double` | `0.8` | 水平方位角切向（或局部 Y）特征权重 |
| `phi_weight` | `double` | `0.8` | 俯仰角天顶向（或局部 Z）特征权重 |
| `enable_range_balancing` | `bool` | `true` | 是否启用非线性距离密度平衡缩放策略 |
| `cluster_eps` | `double` | `40.0` | 映射特征空间下的 DBSCAN 邻域搜索半径 $\epsilon$ |
| `cluster_min_samples` | `int` | `12` | DBSCAN 判定核心点的最小样本数邻域阈值 |
| `cluster_max_samples` | `int` | `3000` | 单个类别的最大点数上限；超出者判为噪声团（$\le 0$ 表示不限制） |
| `max_cluster_extent` | `double` | `220.0` | 单个类别的最大物理跨度上限（米）；超出者判为噪声（$\le 0$ 表示不限制） |
| `min_cluster_height` | `double` | `6.0` | 单个类别的最小垂直高度跨度（米）；低于此值判为贴地噪点（$\le 0$ 表示不限制） |
| `max_horizontal_to_height_ratio` | `double` | `10.0` | 水平最大跨度与垂直高度之比上限；超出者判为贴地薄片噪点（$\le 0$ 表示不限制） |
| `data_saved_dir` | `string` | `""` | 调试用着色聚类点云保存目录（启用保存时若不存在将自动创建） |
| `enable_colored_pc_saving` | `bool` | `false` | 是否为聚类后的点云簇赋不同颜色并落盘保存为 `.ply` 文件 |
| `save_noise_points` | `bool` | `false` | 保存着色点云时是否包含噪声点（`label == -1`，统一涂为灰色） |

---

## 6. 常用配置与启动脚本

### 6.1 启动脚本：[c_pdbscan.launch.py](../src/clustering/launch/c_pdbscan.launch.py)
用于拉起 `parallel_dbscan_node`，自动加载 `c_config.yaml`。

---

## 7. 启动与使用命令参考

```bash
# 1. 单独启动聚类节点
ros2 launch clustering c_pdbscan.launch.py

# 2. 检查聚类后话题消息频率
ros2 topic hz /clustering/clustered_pointcloud

# 3. 查看输出标签的最大类别数与消息结构
ros2 topic echo /clustering/clustered_pointcloud --field max_label
```

---

## 8. 文件结构与索引

```
src/clustering/
├── CMakeLists.txt                 # 构建工程配置 (链接 Open3D, Eigen3)
├── package.xml                    # 包元信息与依赖
├── config/
│   └── c_config.yaml              # 各向异性权重与聚类超参配置
├── launch/
│   └── c_pdbscan.launch.py        # 聚类节点启动 Launch 文件
└── src/
    └── parallel_dbscan_node.cpp   # 传感器原点对齐、极坐标/欧氏特征变换、并行聚类与四重异常过滤实现
```
