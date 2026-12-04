# ROS1(LTS) → ROS2 功能与接口迁移覆盖清单（源码对照基线）

## 〇、对照基线与结论边界

- **ROS 1 对照基线**：`1e7de39cef2675bedd61831e7bf17fc0d83322d5`
  - 本机仓库路径：`FSAC/2025/`（来源仓库：`zhangjszs/ROS1-LTS-Final`，完整历史非浅克隆，175 提交）
- **ROS 2 对照基线**：`c6d42ab1c335a4d32ffdd6b5db74c5abecd25060`
  - 本机仓库路径：`FSAC/2026/`（来源仓库：`zhangjszs/ROS2-LTS-Final`，main 分支对应提交）
- **结论边界声明**：
  - 本清单**仅比较固定提交**在源码树、接口定义与算法实现层面的事实对照。
  - **未证明全部历史迁移来源**：ROS 2 部分算法为重构或重新实现，非直接 git 迁移代码。
  - **未完成整栈/实车验收**：ROS 1 存在相关代码不代表已完成整车闭环验收；ROS 2 源码存在不代表已完成实车/硬件验收。
  - 本文档不包含产品决策（如端到端首选赛制）、不包含架构决策（如定位后端强迁与否）、不包含仓库外硬件驱动事实确认（如 VCU 外部驱动）。
  - **决策引用约定（#85，2026-10-21）**：受影响条目会引用决策台账 `.agent/DECISIONS.md` 中的决策编号（D-014 / D-015 / D-016）标注处置来源；决策内容以该台账为唯一权威，本文仅作指针，不复制、不改写其结论边界。状态枚举五值仍按§一执行，引用不改变状态值本身的判定事实。

---

## 一、状态定义说明

每条能力项的实施状态严格限定在以下五个值之一，禁止使用「待办」「TBD」「优化」等模糊表述：

| 状态值 | 判定标准 | 处置与闭环规则 |
|---|---|---|
| `保留` | ROS 1 既有能力在 ROS 2 中具有明确对应实现，核心功能与安全语义延续或强化 | 源码级可定位，纳入 CI/单测回归保护 |
| `替换` | ROS 2 采用了不同技术架构、数据结构或算法方案达成等效/改进功能 | 记录差异点与等效性，明确不退回旧实现 |
| `暂缓` | 经过评估无需直接对齐，或改造成本高、依赖重，暂不纳入当前主干迭代 | 记录暂缓理由与边界条件，不强迁复杂实现 |
| `未找到` | 在 ROS 2 对照基线源码树中未检索到对应模块或包的完整实现 | 记录缺口事实，拆分或关联跟踪 issue |
| `证据不足` | 缺少必要的外部输入（运行时/bag/实车标定/外部驱动仓库），当前无法断言其等效性 | 明确注明缺失输入类型，禁止提前标记为已完成 |

---

## 二、逐领域迁移对照矩阵

### 1. 轨迹消息（Trajectory Messages & Profiling）

| 能力项 | ROS 1 入口 (`路径:行`) | ROS 2 入口 (`路径:行`) | 消息与参数差异 | 坐标/时间语义 | 外部依赖 | 验证证据 | 状态 | 对应 Issue |
|---|---|---|---|---|---|---|---|---|
| 轨迹消息与动态字段 | `src/autodrive_msgs/msg/HUAT_PathLimits.msg:8` | `src/common/common_msgs/msg/HuatPathLimits.msg:3` | ROS 1 具备独立的 `target_speeds[]`、`curvatures[]` 动态数组与 `stamp` 墙钟时间戳；ROS 2 移除独立速度/曲率数组，速度通过 `Point.z` 编码，无独立曲率数组 | 坐标均为赛道参考系；ROS 1 含独立 `stamp` 与 `header.stamp`；ROS 2 仅保留 `header.stamp` | 无（ROS 基础消息） | 源码定义对照；ROS 2 `velocity_profiler_node.cpp:112` 编码验证 | `替换` | #14, #24 |
| 速度剖面与曲率规划 | `src/planning_core/include/planning_core/speed_profile.hpp:65` | `src/planning/velocity_profiler/src/velocity_profiler.cpp:30` | ROS 1 依赖 `planning_core::ComputeSpeedProfile` 计算并输出速度与曲率；ROS 2 由 `VelocityProfiler::ComputeProfile` 执行前向/后向加速度与向心力约束梯形规划 | 均为沿路径几何弧长的速度标量计算（单位：m/s） | C++ 标准库（纯数学/无外部第三方库） | 差分用例：`src/planning/velocity_profiler/test/test_velocity_profiler.cpp` | `保留` | #14, #24 |
| 路径维度与契约校验 | `src/planning_ros/include/planning_ros/contract_utils.hpp:1` | `src/planning/velocity_profiler/src/velocity_profiler_node.cpp:112` | ROS 1 强制校验 `path`、`target_speeds`、`curvatures` 三者长度严格 1:1 一致；ROS 2 采用单数组 `path[i].z`，消除多数组长度不匹配的越界隐患 | 保持一致 | 无 | `test_velocity_profiler.cpp` 单点/退化路径守卫断言 | `替换` | #14, #24 |

### 2. 定位与状态估计（Localization & State Estimation）

| 能力项 | ROS 1 入口 (`路径:行`) | ROS 2 入口 (`路径:行`) | 消息与参数差异 | 坐标/时间语义 | 外部依赖 | 验证证据 | 状态 | 对应 Issue |
|---|---|---|---|---|---|---|---|---|
| 惯导数据坐标转换 | `src/vehicle_interface_ros/scripts/ins_bridge.py:1` | `src/localization/vehicle_state/src/vehicle_state_estimator.cpp:51` | ROS 1 通过 Python 脚本桥接 INS；ROS 2 实现 C++20 `GeodeticToEnu` 高性能大地坐标向局部 ENU 坐标转换并发布 `HuatCarstate` | ROS 2 从 WGS84 经纬高换算到局部 ENU，再按初始航向旋转到 `map`；两侧所列入口的消息头取发布时刻 | 硬件惯导驱动/消息 | `src/localization/vehicle_state/test` 或节点离线转换测试 | `替换` | #23 |
| 锥桶地图构建与匹配 | `src/localization_core/src/location_mapper.cpp:42` | 未找到 | ROS 1 具备 `LocationMapper` 进行锥桶全局地图与局部感知的相关性匹配与回环；ROS 2 源码中无此实现 | 局部锥桶系到全局 map 系对齐 | 激光/视觉锥桶检测话题 | ROS 2 仓库代码检索（无对应文件） | `未找到`；**处置引用 D-015**（2026-10-20 用户亲选：暂缓全部复杂定位后端、纯 INS 基线——属“已决策不做”，非“实现缺失待补”） | #23 |
| ESKF 状态估计滤波 | `src/localization_core/src/imu_state_estimator.cpp:10` | 未找到 | ROS 1 包含基于误差状态卡尔曼滤波（ESKF）的 IMU 与里程计融合估计器；ROS 2 仅有原始 INS 坐标转换，未包含 ESKF 融合层 | 状态向量包含位置、速度、姿态、IMU 零偏 | IMU 原始高频数据与轮速反馈 | ROS 2 仓库代码检索（仅有简单 vehicle_state_estimator） | `证据不足`（缺真实 bag 与传感器数据输入）；**处置引用 D-015**（暂缓 ESKF，未来切换后端的前置输入是 #18 真实 bag） | #18, #23 |
| 因子图优化后端 | `src/localization_core/src/factor_graph_optimizer.cpp:48` | 未找到 | ROS 1 引入 GTSAM 因子图优化后端，综合位姿图、回环约束与圆约束；ROS 2 未引入 GTSAM 依赖与因子图代码 | 全局非线性最小二乘位姿优化 | GTSAM 库 | ROS 2 仓库代码检索；CMakeLists 无 GTSAM 依赖 | `暂缓`（依路线图不强迁高复杂度因子图）；**处置引用 D-015**（同上，用户亲选） | #23 |

### 3. 底盘与执行器接口（Chassis & Actuator Interface）

| 能力项 | ROS 1 入口 (`路径:行`) | ROS 2 入口 (`路径:行`) | 消息与参数差异 | 坐标/时间语义 | 外部依赖 | 验证证据 | 状态 | 对应 Issue |
|---|---|---|---|---|---|---|---|---|
| 底盘网络通信层 (UDP) | `src/vehicle_interface_core/src/udp_socket.cpp:1` | 未找到 | ROS 1 通过底层 POSIX UDP Socket 直接收发 VCU 二进制数据包；ROS 2 仓库内无网络通讯包，控制输出终止于 ROS 话题层 | 控制周期通常为 20ms~50ms，含时间戳与序列号 | 车载局域网 / VCU 控制器硬件 | ROS 2 仓库代码检索（无 `vehicle_interface_*` 包） | `证据不足`（缺外部驱动仓库事实与 VCU 协议资料）；**处置引用 D-016**（2026-10-20 用户亲选：外部驱动不存在、需自建；缺失输入 = VCU 协议文档 + 台架标定实值，见 #15） | #15, #23 |
| 底盘协议节点包装 | `src/vehicle_interface_ros/src/Node.cpp:1` | 未找到 | ROS 1 订阅 `HUAT_VehicleCmd` 并编码打包发送至 UDP，同时解析 UDP 状态包发布 `HUAT_VehicleStatus`；ROS 2 无此硬件桥接节点 | 硬件反馈与软件指令桥接 | VCU 协议规范与硬件连线 | ROS 2 检索确认无对应节点 | `证据不足`（缺 VCU 协议资料与实车台架）；**处置引用 D-016**（自建为交付归属，但不以“自建”绕过 D-004 实车证据要求） | #15, #23 |
| 控制指令帧编码与守卫 | `src/autodrive_msgs/msg/HUAT_VehicleCmd.msg:1` | `src/control/pure_pursuit/src/control/vehicle_command_encoder.cpp:1` | ROS 1 与 ROS 2 均维护包含 `head1`, `head2`, `speed`, `steering`, `brake`, `checksum` 的紧凑指令帧；ROS 2 剥离为独立的 `VehicleCommandEncoder` 纯函数并实现转向标定守卫 | 纯字节级二进制帧协议；转角弧度与原始量化值映射 | 无 | `src/control/pure_pursuit/test/test_pure_pursuit.cpp` 及指令编解码断言 | `保留` | #15, #24 |
### 4. 控制与安全保护（Control Protection & Safety Arbitration）

| 能力项 | ROS 1 入口 (`路径:行`) | ROS 2 入口 (`路径:行`) | 消息与参数差异 | 坐标/时间语义 | 外部依赖 | 验证证据 | 状态 | 对应 Issue |
|---|---|---|---|---|---|---|---|---|
| 输入超时与保鲜看门狗 | `src/control_ros/src/control_node.cpp:151` | `src/control/pure_pursuit/src/control/input_guard.cpp:6` | ROS 1 内嵌在 control_node 中，空路径仍刷新看门狗时间戳致缺陷；ROS 2 提取为纯函数 `InputGuard`，空路径与超时明确触发软制动，位姿超时触发硬制动 | 接收时间与消息时间戳双重校验 | rclcpp 始终或仿真时钟 | 差分回归测试：`EmptyAndDegeneratePath`、`ArrivalIsNotFreshnessAndFutureStampsAreRejected` | `保留` | #24 |
| 安全状态机与紧急停车 | `src/control_core/src/controller_base.cpp:121` | `src/safety/safety_monitor/src/state_machine/stop_state_machine.cpp:1` | ROS 1 由 controller_base 内部状态枚举驱动制动力；ROS 2 建立独立的 `SafetyMonitor` 节点与 `StopStateMachine` 状态机，区分 IDLE、RUNNING、FINISH、EMERGENCY_STOP | 状态迁移单向锁存机制（除显式 Reset） | `/stop` 与心跳话题 | `src/safety/safety_monitor/test/test_stop_state_machine.cpp` | `保留` | #16, #24 |
| 纵向制动约束与超速保护 | `src/control_core/src/controller_base.cpp:121` | `src/planning/velocity_profiler/src/velocity_profiler.cpp:30` | ROS 1 由控制节点直接计算比例制动力；ROS 2 采用规划层向心加速度/附着力圆限速与控制层油门/制动互斥双重保护 | 物理加速度与速度约束（m/s, m/s^2） | 车辆动力学与摩擦力参数 | `CornerLimitOverridesMinimumCruisingSpeed` 测试 | `保留` | #19, #24 |

### 5. 仿真与评测工具（Simulation & Benchmark Suite）

| 能力项 | ROS 1 入口 (`路径:行`) | ROS 2 入口 (`路径:行`) | 消息与参数差异 | 坐标/时间语义 | 外部依赖 | 验证证据 | 状态 | 对应 Issue |
|---|---|---|---|---|---|---|---|---|
| 车辆动力学仿真器 | `src/simulation_core/src/vehicle_dynamics.cpp:8` | `src/simulation/vehicle_simulator/src/bicycle_model.cpp:40` | ROS 1 采用较复杂的非线性魔术公式轮胎动力学模型；ROS 2 在基线阶段采用离散动力学/运动学双轨自行车模型，提高数值稳定度与仿真速度 | 车辆坐标系到全局坐标系的 RK4 / Euler 积分推进 | 无（纯标量 C++ 算法） | `src/simulation/vehicle_simulator/test/test_bicycle_model.cpp` | `替换` | #17 |
| 非线性魔术公式轮胎模型 | `src/simulation_core/src/tire_model.cpp:1` | 未找到 | ROS 1 实现了完整的 Pacejka 魔术公式（P96）；ROS 2 自行车模型当前采用线性化侧向力增益模型 | 侧偏角（slip angle）到侧向附着力 | 真实轮胎台架试验参数 | ROS 2 仓库代码检索确认无 Pacejka 独立模型 | `证据不足`（缺轮胎极限实车标定数据） | #17 |
| 赛道生成与基线 KPI 评估 | `src/simulation_core/src/track_loader.cpp:10` | `src/simulation/track_benchmark/src/kpi_evaluator.cpp:25` | ROS 1 仅通过 YAML 读取预制赛道并缺乏量化 KPI 闭环；ROS 2 建立完整的 `track_benchmark` 套件，包含 CSV/程序化赛道生成与循迹耗时/曲率/加速度离群 KPI 评测 | 赛道标准几何坐标 | 无 | `src/simulation/track_benchmark/test/test_kpi_evaluator.cpp` | `替换` | #17 |
| 仿真主节点与闭环冒烟 | `src/simulation_ros/src/simulation_node.cpp:32` | `src/simulation/vehicle_simulator/src/simulator_node.cpp:15` | ROS 1 仿真依赖 ROS 1 专用话题与服务；ROS 2 提供标准 ROS 2 节点包装，并原生适配全自动化 CI 门禁 | 支持 `/clock` 仿真时钟步进 | ROS 2 中间件 | `scripts/check_cpp20.sh` 与仿真回归测试用例 | `替换` | #17 |

---

## 三、缺口与未解决依赖分析（汇总）

根据上述对照，以下领域存在确定性缺口，按输入缺失类型与对应 Issue 分类汇总：

1. **底盘接入缺口（VCU 外部驱动与协议）**：
   - **缺失输入**：外部驱动仓库事实、VCU 通讯协议规范、实车台架标定数据。**事实澄清（D-016，2026-10-20 用户亲选）：外部驱动不存在，底盘接入属本项目自身交付物；缺失输入收敛为“VCU 协议文档 + 台架标定实值”两项。**
   - **影响**：ROS 2 无法在无物理驱动或实车适配层的情况下直接输出到线控底盘网络。
   - **归属跟踪**：关联父单 **#23**（已由 D-014/D-015/D-016 三项决策收口）与执行单 **#15**（共用执行器适配层与车辆标定配置，仍 `blocked` 于上述两项外部输入）。
2. **定位后端演进缺口（SLAM 建图与 ESKF 滤波）**：
   - **缺失输入**：端到端赛制决策（**已决：D-014，2026-10-20 用户亲选 = 直线加速**，纯 INS 即满足其判据）、真实车载传感器 bag 数据。
   - **处置决策（D-015，用户亲选）**：暂缓 LocationMapper / ESKF / GTSAM 全部复杂定位后端，维持纯 INS 站心（ENU）基线；切换后端的前置输入是 #18 真实 bag。
   - **影响**：当前 `vehicle_state_estimator` 仅能依赖高精度 INS 站心坐标转换，在 GPS/INS 信号丢失或无惯导工况下缺乏自主定位冗余。
   - **归属跟踪**：关联父单 **#23**（定位后端架构决策已由 D-015 收口）与 **#18**（rosbag 数据集与感知质量评估）。
3. **仿真轮胎动力学校准缺口**：
   - **缺失输入**：实车极限速度与轮胎侧偏刚度实测标定数据。
   - **影响**：高附着极限工况下的动力学仿真精度受限。
   - **归属跟踪**：关联 **#17**（可复现仿真场景、可信 KPI 与自动回归）。

---

## 四、建议后续子任务（不自行关闭父单）

为推进 ROS 2 体系逐步收敛，建议由 Planner 在合适时机拆分或推进以下行动项：

1. **子任务建议 A（底盘驱动对接）**：
   - 一旦获得 VCU 协议文档或确定外部驱动仓库，建立 `vehicle_interface_ros2` 适配包或轻量 CAN/UDP 驱动节点，承接 `common_msgs/msg/HuatVehicleCmd` 并实现心跳反馈。
2. **子任务建议 B（合成定位夹具先行）**：
   - 在缺乏 Noetic 运行时与真实 bag 的约束下，参照 #24 模式为 `vehicle_state` 编写基于已知轨迹和合成惯导信号的无 ROS 核心单元测试（纯 std 坐标转换断言与边界守卫）。
3. **子任务建议 C（赛制适配分层）**：
   - **（2026-10-21 更新）赛制决策已由 D-014 落定 = 直线加速**，且 S2a 直线加速事件闭环已达成（#81/#80/#82）；现行 `vehicle_state`（纯 INS）即该赛制的定位基线（D-015）。若未来扩展到八字绕环/高速循迹（S2b/S3），需先解 D-015 约束或经用户新事实重新定义范围。

## 五、离线定位回放对照（#24）

冻结一份场景文件，分别运行两侧的采集与归一化，再用同一个 Python 标准库 CLI 读回结果。
每个输入步有一条独立参考，工具分别判定 ROS 1 和 ROS 2 是否符合参考，并同时报告两侧的数值差。
因此两边同时把西向写成东向时仍会失败。当前实现验证比较器及合成夹具。适配器采集、真实 bag 回放和整栈验收
仍需各自的环境与数据，进度见 [#24](https://github.com/zhangjszs/ROS2-LTS-Final/issues/24)。

```bash
python3 -m unittest discover -s tests -p test_vehicle_state_replay_diff.py
python3 scripts/vehicle_state_replay_diff.py case.json \
  --ros1 ros1.json --ros2 ros2.json > replay-report.json
```

场景文件 `case.json` 的最小示例保留固定输入、参考来源、逐字段绝对容差及预期输出。`step` 是双方事先约定的重放输入序号。
`input` 用来冻结场景设定。使用外部输入文件时，在此记录文件 SHA-256、回放顺序、时钟来源、速率和参数。

```json
{
  "schema": "fsac.vehicle_state_replay_case/v1",
  "scenario": "stationary-at-origin",
  "frame": "enu",
  "reference_source": "At the ENU origin, stationary and facing east after warmup.",
  "input": {"origin_wgs84_deg_m": [30.0, 110.0, 0.0], "step_offsets_ns": [0, 100000000]},
  "abs_tolerances": {"east_m": 0.01, "north_m": 0.01, "heading_rad": 0.01, "speed_mps": 0.01},
  "expected": [
    {"step": 0, "state": null},
    {"step": 1, "state": {"east_m": 0, "north_m": 0, "heading_rad": 0, "speed_mps": 0}}
  ]
}
```

每侧记录的 `schema` 为 `fsac.vehicle_state_replay_trace/v1`，`ros_version` 填 `ros1` 或 `ros2`，
`frame` 填 `enu`，`case_sha256` 填 `sha256sum case.json` 输出的哈希。`samples` 使用与 `expected`
相同的行结构。采集到静默的输入步写 `state: null`，采集缺失的步省略整行。两种数组的 `step` 均为严格递增的非负整数。
实测适配器输出填 `kind: "adapter"`，同时填写完整 Git SHA `source_revision`、实际配置 `config_sha256`、
`command` 和 `environment`。手写夹具填 `kind: "synthetic"`，两种记录分别比较。文件哈希可用于复跑及比对，
其中的采集来源和命令由导出端记录。

坐标归一化使用同一个 WGS84 原点，位置以东、北分量的米计，航向以东为零、逆时针为正，弧度范围为 `[-π, π]`。
两侧的水平速度使用 `m/s`。ROS 2 当前的 `map` 位置经过初始方位角旋转，`car_state.theta` 也以初始航向为参考。
采集端需要恢复到约定的 ENU 口径。若拿不到旋转参数或不能可靠关联输入步，保留缺失记录。
ROS 2 消息头取节点发布时刻，ROS 1 INS 桥同样使用发布时刻。本工具按输入步比较，设备测量时间、ROS 发布时间和
传输延迟需分别取证。`ros2_minus_ros1` 用于定位差异，判定基于每侧到独立参考的差值，航向差取最短角差。

| 退出码 | 结果 |
| --- | --- |
| `0` | 两侧所有预期步都符合独立参考，且没有额外步 |
| `1` | 至少一侧有超差字段、提前发布或未按预期发布。逐步报告同时保留采集缺口 |
| `2` | 无法读入或校验格式、场景哈希、坐标系、采集来源等信息。错误写到 stderr |
| `3` | 缺失采集或有无法关联的额外步，当前没有已确认的参考值冲突 |


### 5.1 两侧原始 bag 导出候选（实际 ROS 运行仍待验）

2026-12-04 源码复核：ROS1 基线 `b67b3dfacdc65a539fe51f127c19d5e02b70beea` 的
[INS bridge](https://github.com/zhangjszs/ROS1-LTS-Final/blob/b67b3dfacdc65a539fe51f127c19d5e02b70beea/src/vehicle_interface_ros/scripts/ins_bridge.py)
仅发布 `sensors/ins` 的 `autodrive_msgs/HUAT_InsP2`；最终车辆状态由
[LocationNode](https://github.com/zhangjszs/ROS1-LTS-Final/blob/b67b3dfacdc65a539fe51f127c19d5e02b70beea/src/localization_ros/src/location.cpp)
或 [StateEstimatorNode](https://github.com/zhangjszs/ROS1-LTS-Final/blob/b67b3dfacdc65a539fe51f127c19d5e02b70beea/src/localization_ros/src/state_estimator_node.cpp)
发布。不能拿桥接输出冒充车辆状态，也不能把 ESKF 的输入 header 转发当作硬件测量戳。
[Mapper](https://github.com/zhangjszs/ROS1-LTS-Final/blob/b67b3dfacdc65a539fe51f127c19d5e02b70beea/src/localization_core/src/location_mapper.cpp)
的 V 实际为三维速度模，非零 Vd 时不能与 ROS2 水平速度直接比较；
[ESKF](https://github.com/zhangjszs/ROS1-LTS-Final/blob/b67b3dfacdc65a539fe51f127c19d5e02b70beea/src/localization_core/src/imu_state_estimator.cpp)
的 V 是平面速度模。两个 ROS1 后端和 ROS2 INS 均采用初始航向旋转；导出逆旋转实际输出，不从输入重算被测结果。

在**隔离软件环境**中选定一个后端、单一状态发布源，冻结同一场景/原点、有效参数、初始化方位角、输入顺序和步进协议。
以下是采集入口示例，必须在真实 Noetic/Jazzy 工作区运行并保存实际命令与日志，不是本轮运行记录：

```bash
# Noetic（实际 ROS1 消息类型已构建）
rosbag record -O ros1-capture.bag /sensors/ins /localization/car_state
# Jazzy（另一个环境）
ros2 bag record -o ros2-capture /INS/ASENSING_INS /localization/vehicle_state
```

采集端另行提供每步时间窗 JSON：时间窗是各自 bag **记录时钟**的半开区间
[start_ns, end_ns)，不得从设备或发布 header 时间强行推导。字段如下：

- `case_sha256`：实际冻结 case 文件哈希；`backend`：`ros1-mapper`、`ros1-eskf` 或 `ros2-ins`。
- `input_topic`、`state_topic`：实际记录的两个话题；`frame_id`：实际且已确认的状态坐标系。
- `standard_azimuth_deg`：来自实际初始化证据；ROS1 首帧、ROS2 锁定的 circular mean 不得混用。
- `source_revision`：实际被测源码完整 SHA；`command`、`environment`：实际采集命令与环境。
- `alignment_evidence`：输入步驱动日志/记录器就绪与覆盖证据的索引；`windows`：
  每个冻结 expected step 对应 `step`、`start_ns`、`end_ns`、`capture_complete`。
  只有已证明输入和输出记录器持续就绪才可以置 true；不能证明时置 false，禁止手填 true 冒充观察静默。

```bash
# 两条命令分别在各自 ROS 环境执行；有效配置快照与窗口证据不得共用假数据
python3 scripts/vehicle_state_replay_capture.py case.json ros1-capture.bag ros1-windows.json ros1-config.yaml > ros1.json
python3 scripts/vehicle_state_replay_capture.py case.json ros2-capture ros2-windows.json ros2-config.yaml > ros2.json
python3 scripts/vehicle_state_replay_diff.py case.json --ros1 ros1.json --ros2 ros2.json > replay-report.json
```

导出器在读取实际 bag 后记录所有 bag 文件、配置、窗口与 case 的哈希；不接受重叠窗口或窗外输入/输出。
每步要求一条已记录输入、最多一条状态；重复输出、缺记录、无法确认覆盖、坐标系错误及 mapper 非零 Vd
保留为证据缺口而非挑选看似正确的一条结果。只有经过外部采集覆盖确认的一条输入、零状态记录才表示观察静默。
导出 rc=0 表示窗口覆盖完整而非迁移正确；rc=2 为证据/格式/读取错误；rc=3 有缺口。
真正的比对验收仍取决于独立参考比较器。窗口生成与采集覆盖证明需实际 replay driver 和 Noetic/Jazzy 复验，
本候选不宣称实现了在线驱动或完整 #24 整栈矩阵。

隔离测试：`python3 -m unittest discover -s tests -p 'test_vehicle_state_replay_*.py' -v`。
