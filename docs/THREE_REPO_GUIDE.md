# 三个仓库说明

本文说明个人 ROS2 仓库、车队 ROS1 仓库和个人 ROS1 仓库各自做什么、彼此是什么关系，以及怎样构建、转换和回放 bag。后续开发如果从车队 ROS1 转到本仓库，先按这里的对照关系确认行为基准。

## 本仓库用途

`zhangjszs/ROS2-LTS-Final` 是个人 ROS2 工作区。

- 系统：ROS 2。持续集成使用 Jazzy；本机也可以是其他已验证的 ROS 2 发行版
- 语言：C++20、Python
- 构建：colcon / ament
- 内容：感知、车辆状态、三赛项规划、纯追踪、安全监控，以及仿真和评测工具

当前与车队 ROS1 对齐的代码在分支 `cursor/ros2-skidpad-parity-0465`，提交 `7a3b9b69dea157aeb65a65f93d5f961bd84ddc17`。这个分支包含此前的 `18a04c8`、`82bf0da` 和 `6a5dcfe`。它还没有合入 `main`。

## 和另外两个仓库的关系

| 仓库 | 角色 |
|---|---|
| `HUAT-FSAC/ROS1_FIN_VERSION` | 车队 ROS1 基准。这次对齐以它的 `9d6917f` 为准 |
| `zhangjszs/ROS1-LTS-Final` | 个人 ROS1 工作区。2025 赛季结构，话题和启动入口与车队 ROS1 不同 |
| `zhangjszs/ROS2-LTS-Final` | 个人 ROS2 工作区。后续算法开发可以在这里继续，行为对照先看车队 ROS1 |

本仓库 README 写过承接个人 ROS1 仓库和车队 ROS1 仓库。三赛项回放对齐的行为基准是车队仓库，不是个人 ROS1 仓库。

## 环境

- ROS 2 与对应的 colcon、rosdep
- C++20 编译器、PCL、Eigen
- 转换 ROS1 bag 时需要 Python 包 `rosbags`，并且已经构建本工作区，以便写入 `common_msgs/msg/HuatASENSING`
- 回放需要 `ros2 bag` 和本仓库的回放 launch

不要在同一个终端里同时加载 ROS1 和 ROS2。

## 构建

在本仓库工作区根目录执行：

```bash
source /opt/ros/<distro>/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`<distro>` 换成当前机器的 ROS 2 发行版。默认构建读取 `colcon_defaults.yaml`。启用测试时，命令行 `--cmake-args` 会替换默认参数列表，需要把 mold、ccache 和 `BUILD_TESTING=ON` 一起写上。完整门禁见 `scripts/drive_gates.sh`。

对齐分支上的单元测试在此前验证中为 652 项通过。那次结果对应提交 `7a3b9b6`，不自动代表之后的改动。

## bag 转换与回放

ROS1 bag 不能直接交给 ROS2 回放入口。先在已加载本工作区的 ROS2 环境中转换：

```bash
source /opt/ros/<distro>/setup.bash
source install/setup.bash
python3 scripts/convert_ros1_bag_for_stack.py <ros1.bag> <ros2_bag_dir>
```

转换规则：

- 只保留 `/velodyne_points`
- 惯导写成 `/INS/ASENSING_INS`，类型 `common_msgs/msg/HuatASENSING`
- 直线原始包的 `/insMsg` 按已核对规则拷贝位置、速度和姿态字段，其余惯导字段保持 0
- 八字和高壁的惯导字段原样拷贝，只改类型名

转换后的目录用对应赛项入口回放：

```bash
ros2 launch huat_launch straight_line_replay.launch.py bag:=<ros2_bag_dir>
ros2 launch huat_launch skidpad_replay.launch.py bag:=<ros2_bag_dir>
ros2 launch huat_launch track_replay.launch.py bag:=<ros2_bag_dir>
```

回放入口默认使用仿真时间，控制输出改到 `/debug/replay/vehicle_command`。车队 ROS1 侧直接播放 ROS1 bag，入口见该仓库的 `docs/guides/bag_replay.md`。

## 当前对齐状态

对照基准：车队 ROS1 `9d6917f`。ROS2 对齐提交：`7a3b9b6`。

已经按 ROS1 改回的行为包括：

- 安全监控按来源时间戳和到达时间判断，收到第一帧车辆状态前不发停车
- 纯追踪按 ROS1 的新鲜度规则接受或拒绝状态和路径
- 八字规划在缺侧时失败，并按 0.5 s 复用上一有效路径
- 纯追踪和安全监控的周期跟随 ROS 时钟

制动字节保持 ROS1 原值：硬刹 80，软刹 40。

2026-12-30 的开环回放里，直线路径和空路径可以对齐。八字和高壁在启动跟上包头时，规划发布的路径条数可以与 ROS1 一致。时间线记录器可能少记几帧，路径条数应以规划发布计数为准。

## 已知限制

- 对齐代码还在功能分支上，没有合入 `main`。
- 回放是开环的。制动次数、空路径条数会随时序波动。
- 回放启动如果没跟上 bag 开头，可能少发几条路径，或在时钟一次前进后触发状态超时。同一提交在启动顺利时，高壁可以不再出现这次超时。
- 停车话题在 ROS2 里使用锁存 QoS，对应 ROS1 的 latched publisher。消息字段名按 ROS2 生成结果使用。
- 本仓库 `main` 上仍有接收租约一类的 ROS2 门禁。它们检查的不是这次对齐后的 ROS1 时间戳规则。
- 个人 ROS1 仓库不能直接使用这里的转换脚本和回放入口。它的消息、话题和任务 launch 是另一套。
- 仿真和开环回放不能代替实车验收。
