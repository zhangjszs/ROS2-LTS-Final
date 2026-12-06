# lidar_cluster 激光雷达点云聚类

ROS 2 (`ament_cmake` / C++20) 点云预处理与锥桶聚类包：接收原始 LiDAR 点云，完成直通滤波、地面分割、欧氏聚类与按尺寸分类，对外发布锥桶聚类结果及调试话题。

## 启动与配置

默认参数位于 `config/lidar_cluster.yaml`（参考模板 `config/lidar_cluster_example.yaml`）。

```bash
colcon build --packages-select lidar_cluster
source install/setup.bash
ros2 launch lidar_cluster lidar_cluster.launch.py
```

在完整系统中由 `huat_launch` 的 `sensor_stack.launch.py` / `fsac.launch.py` 编排启动。

## 话题接口

| 方向 | 默认话题 | 消息类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | 原始激光雷达点云（参数 `input_topic`） |
| 订阅 | `/localization/vehicle_state` | `common_msgs/msg/HuatCarstate` | 车辆状态（参数 `vehicle_state_topic`） |
| 订阅 | `/INS/ASENSING_INS` | `common_msgs/msg/HuatASENSING` | Asensing 惯导原始输入（参数 `ins_asensing_topic`） |
| 订阅 | `/sensors/ins_p2` | `common_msgs/msg/HuatInsP2` | INS P2 输入（参数 `ins_p2_topic`） |
| 发布 | `/sensors/cones/raw` | `common_msgs/msg/HuatConeCluster` | 锥桶聚类结果（`type` 仅表示尺寸，见 `common_msgs/cone_types.h`） |
| 发布 | `/debug/lidar_cluster/*` | `PointCloud2` / `MarkerArray` / `Float64MultiArray` | 滤波、地面分割、聚类与耗时剖析调试流 |

## 处理流程

1. 预处理与直通滤波（`PointCloudPreprocessor`）；
2. 地面分割（SVD / RANSAC）；
3. 欧氏聚类、边界框与尺寸分类；
4. 发布 `HuatConeCluster` 供 `cone_fusion` 与 `cone_tracker` 消费。
