# ROS 2 测试编写规范（#75）

本规范用于新增和修改测试时的设计与 Review，不替代 [Core/ROS 边界 ADR](CORE_ROS_BOUNDARY_ADR.md)、[现有门禁](../CLAUDE.md#local-validation-loop-mirrors-ci) 或各 Issue 的验收标准。历史审计见 [TEST_PERF](TEST_PERF.md) §3.1、§3.2、F-4；不因写入规范就认定所有旧测试已经满足。

## 1. Core 优先，适配层单独证明

新算法优先采用 header-only C++20 标准库 Core；既有 ADR/CMake 明确支持的数学核 Eigen 依赖不在本次修改范围。ROS 消息、时钟和发布副作用留在适配层。能脱 ROS 编译的测试在 [独立 CMake 入口](../tests/core_standalone/CMakeLists.txt) 用 `add_core_test(...)` 登记；同一测试源仍由包的 colcon 轨注册。确实需要生成消息/PCL/rclcpp 的测试列入文件尾排除清单并写明原因，不得静默漏测。

正例：[test_sensor_model_core.cpp](../src/simulation/vehicle_simulator/test/test_sensor_model_core.cpp)（#54，纯核），与 [test_bicycle_model.cpp](../src/simulation/vehicle_simulator/test/test_bicycle_model.cpp)（仅消息适配层）各自证明独立边界；[core_standalone_check.sh](../scripts/core_standalone_check.sh) 检查登记完整性并运行 sanitizer。

## 2. 确定性：固定种子与显式时间

随机夹具必须显式固定 seed，失败报告保留输入与 seed。单元测试不以真实墙钟耗时、调度先后或线程恰好在某时刻执行为正确性依据；用注入时间、条件变量、latch 或明确事件握手替代。仅在并发取消语义确实需要时保留 sleep，等待余量至少为预期工作周期的四倍，且不能把 sleep 当作线程已运行的证明；超时仅用于防挂起。不能证明余量或事件前置条件时，改为事件同步。

正例：[test_sensor_model_core.cpp](../src/simulation/vehicle_simulator/test/test_sensor_model_core.cpp) 使用 `std::mt19937 rng{42}`；[test_input_freshness.cpp](../src/safety/safety_monitor/test/test_input_freshness.cpp) 将 now 作为输入推进 10Hz 路径，不等待真实时间。历史 [test_stop_state_machine.cpp](../src/safety/safety_monitor/test/test_stop_state_machine.cpp) 的 jthread 取消测试已有 5ms/20ms 等待，但调度不保证 worker 在 20ms 内运行；新测试不得照搬该前置假设，旧例待独立重构。

## 3. 行为而非实现

断言公开 API、输出、状态转换和外部合同；不依赖私有字段、内部调用次数或算法步骤的偶然实现。以真实 Core 类型与小型确定性夹具为主，替身只用于隔离外部依赖。每个风险边界优先补可失败的负例。

正例：[test_bicycle_model_core.cpp](../src/simulation/vehicle_simulator/test/test_bicycle_model_core.cpp) 的直线加速检查公开状态；[test_input_freshness.cpp](../src/safety/safety_monitor/test/test_input_freshness.cpp) 检查缺失来源和过期健康状态，不读取内部计时变量。

## 4. DDS/集成测试用容差判据

多节点调度天然存在抖动，使用预先确定的物理阈值、数值容差、终态和完整事件语义；不要求精确时刻、消息数量或位级相同的在线轨迹。安全阈值和必要事件不能因容差而放松。墙钟预算只作有限运行/看门狗护栏，环境发现失败与真实行为失败按现有门禁语义区分。记录每轮 JSON 证据和连续绿状态；不得在观察结果之后改变判据或自行转正硬门禁。

正例：[closed_loop_sim_smoke.sh](../scripts/closed_loop_sim_smoke.sh)（#17）以最低车速、节点/数据面及 KPI 报告等验收，记录到 [drive_gates.sh](../scripts/drive_gates.sh) 的 history.jsonl。离线确定性评测仍遵循原有更严格合同。

## 5. 测试命名与需求追踪

文件名使用 `test_<被测单元>.cpp`，文件头注释标出 Issue 号、行为合同和判据来源。测试名描述场景与预期，例如正常、拒绝、边界、恢复，而不是简单编号。既有无 Issue 注释的测试不冒称合规；下次触及其测试职责时补齐。

正例：[test_sensor_model_core.cpp](../src/simulation/vehicle_simulator/test/test_sensor_model_core.cpp) 文件头标注 #54 与来源，`FOVAndDistanceFilteringWithBaseLinkMapping` 明确几何行为；[test_bicycle_model_core.cpp](../src/simulation/vehicle_simulator/test/test_bicycle_model_core.cpp) 文件头说明 #53 和双轨登记。

## 6. 文件粒度和双轨去重

一个文件超过 30 个用例或混合多个被测单元时，按职责拆分；保留原断言与负例，更新对应包和独立 CMake 登记，不以删测试换取速度。核心行为只需一份源文件双轨复用，ROS 轨额外测试消息/QoS/适配等独立风险；不为同一行为重复编写两套断言。

正例：#53/#54 将 [运动学核](../src/simulation/vehicle_simulator/test/test_bicycle_model_core.cpp)、[感知核](../src/simulation/vehicle_simulator/test/test_sensor_model_core.cpp)、[消息适配](../src/simulation/vehicle_simulator/test/test_bicycle_model.cpp) 拆开。历史 test_pure_pursuit.cpp 49 例混合三个单元是 [TEST_PERF](TEST_PERF.md) R-2 的待改反例，不在本次文档 PR 拆分。

## 提交前检查

- [ ] Core/ROS 职责及双轨登记或排除理由明确。
- [ ] 固定种子、显式时间、事件同步；无脆弱调度假设。
- [ ] 公开行为与负例对应原 Issue，未降低判据。
- [ ] 在线容差、预算和证据口径未漂移。
- [ ] 测试文件头标注 Issue/判据来源，粒度适当。
- [ ] 按现有 Local Validation Loop 执行适用门禁，记录退出码；缺工具或 ROS 时明确 NOT RUN，不以文档审查代替执行结果。
