# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository. It holds architecture and domain context; the agent engineering contract (collaboration, integration, build, validation) is **[AGENTS.md](AGENTS.md)**.

## Project Overview

HUAT FSAC 2026 autonomous driving system — a ROS 2 + Modern C++20 codebase for Formula Student driverless competition. Migrated from ROS 1 (catkin) to ROS 2 (colcon/ament). Handles perception (LiDAR + camera fusion), multi-event planning, vehicle control, and safety monitoring.

## Build Commands

```bash
# Full workspace build (uses colcon_defaults.yaml: mold + ccache + parallel-workers:4)
colcon build --symlink-install

# Build a single package
colcon build --packages-select <package_name>

# Build with tests enabled (tests are OFF by default; CLI --cmake-args REPLACES the
# defaults list — repeat mold/ccache flags, see AGENTS.md Build)
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20 -DCMAKE_LINKER_TYPE=MOLD -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DBUILD_TESTING=ON
colcon test --packages-ignore hello_world huat_launch && colcon test-result --verbose

# Check ccache hit rate
ccache -s

# Source the workspace after building
source install/setup.bash
```

**Important**: `colcon_defaults.yaml` at the workspace root auto-applies mold linker, ccache, and limits parallel workers to 4. Do NOT override `parallel-workers` to a high value — the 24-thread machine has only 19GB RAM and excessive concurrency causes swap thrashing deadlock.

## Local Validation Loop (mirrors CI)

本地增量反馈（#67）：在已加载 ROS 环境、上游依赖已构建的工作区，可用 `bash scripts/affected_gates.sh [base-ref]`（默认 `origin/main`），按 Git 变更与 colcon 实际包路径选择受影响包及反向依赖，执行 build、test 和 test-result。源码无法归属时非零退出；无源码变更的空跑不代表全量通过。`bash scripts/affected_gates_selftest.sh` 仅验证选包和失败传播，无需 ROS。`QUICK=1 bash scripts/drive_gates.sh` 与此增量入口用途不同；合入前仍须运行仓库全量门禁，不将增量入口接入 CI。

`.github/workflows/ci.yml` gates every push with the scripts below. Run the same loop locally instead of waiting for CI:

```bash
bash scripts/lint_cpp.sh              # clang-format + cppcheck, no build — seconds; run after every edit batch
bash scripts/lint_shell.sh [--strict]  # #41: bash -n over scripts/*.sh + git hooks (shellcheck advisory)
bash scripts/check_cpp20.sh           # lint + full build with -DBUILD_TESTING=ON
colcon test --packages-ignore hello_world huat_launch && colcon test-result --verbose     # enforce gtest results after build
bash scripts/core_standalone_check.sh  # #22/#40: pure-std 单测脱 ROS 跑在 ASan+UBSan 下（含覆盖审计）

source /opt/ros/<distro>/setup.bash && source install/setup.bash   # runtime checks need both; local distro = lyrical, CI = Jazzy
bash scripts/headless_smoke.sh        # #13: nodes actually register on graph (no GUI/hardware)
bash scripts/qos_contract_check.sh    # #14: live pub/sub endpoints + QoS on stop/state topics
bash scripts/benchmark_regression.sh  # #17: offline deterministic core + injected fault negatives + track-source/baseline drift
bash scripts/tuning_precheck.py selftest   # #48: 预检单测（纯 stdlib，不跑 runner）；另有 check-doc / check / commands / evaluate
bash scripts/tuning_driver.sh [--precheck-only|--dry-run]  # #48: 调参网格唯一执行入口，读 config/mpc_tuning_declaration.json；开跑前强制准则可满足性预检（drive_gates 的 tuning-precheck 硬门同此）

# Tolerance-based integration gates (multi-node DDS/scheduling jitter → no bit-exact claims;
# promoted from observing to hard CI gates after accumulating consecutive greens, see #17).
# Both auto-exit within a wall-clock budget:
bash scripts/closed_loop_sim_smoke.sh   # #17: sim→profiler→PP→sim really moves the car, command frames valid, KPI report lands
bash scripts/closed_loop_fault_smoke.sh # #17: 闭环内注入 越界/持续碰撞/反向/未完赛/超时，断言 KpiEvaluator 报告命中失败判据
bash scripts/fault_injection_smoke.sh   # #16: 10 software fault cases judged from /system/state + /vehicle_command (no RViz/log eyeballing)
bash scripts/mpc_reject_smoke.sh <out> <reject|normal>  # #50: MPC 持续拒解出口两臂冒烟（注入→rejecting 锁存+安全侧保持；默认→永不点亮）
bash scripts/acceleration_finish_smoke.sh [<out>]        # #82: 直线加速 ROS 闭环完赛（仲裁器链）——finish 恰好一次→REQUEST 锁存停→停进 runout 缓冲区；
#                                                        ENABLE_FINISH_EVENT=0 是可证伪负样本臂（必须非 0 退出）；finish_x/runout_end_m 只从 tracks.json 取
bash scripts/demo.sh                    # #57: one-click normal-vs-fault demo (chains closed-loop + fault-injection arms; simulation evidence only)
```

工具缺失不得静默变绿（#41）：`lint_cpp.sh` 在 clang-format / cppcheck 缺失时**判失败**而不是
跳过（否则“本地没装工具”会伪装成“格式干净”）；确实无法安装时可用 `ALLOW_MISSING_TOOLS=1`
显式绕过，但需在评审说明。`lint_shell.sh` 里 `bash -n` 是必查项（包括“一个脚本都没找到”
也判红）；shellcheck 为建议性（`--strict` 才因告警判红）。两个 workflow 的 apt 步骤均已装
 clang-format / cppcheck / shellcheck。

断言型 ros2 查询不得用 `--no-daemon`（#49，`lint_shell.sh` 的第 2 段必查项）：`ros2 node list
--no-daemon` / `ros2 topic info --no-daemon` 在新进程里从零做 DDS 发现并立即查图，常在收到
周期性 SPDP 公告之前就返回空表 → 门禁假失败（已因此在 Jazzy 判红过主干）。运行时门禁的
节点/端点判据一律走 ros2cli daemon，脚本头部先 `timeout 20 ros2 daemon stop` 消掉残留
daemon、**显式 `ros2 daemon start` + `sleep 3`**（勿假设后续调用自动重建，#82；
`drive_gates.sh` 已内置），并把 `TMPDIR`/`ROS_HOME` 指到工作区（只读 /tmp 会让 daemon
起不来）。注释与 echo 里的 `--no-daemon` 字样不算违规。

新增共用层单测的约定（#40）：`src/**/test/test_*.cpp` 每一个都必须在
`tests/core_standalone/CMakeLists.txt` 里“交代”——能脱 ROS 编译就 `add_core_test(...)`，
不能（依赖生成消息头 / PCL）就在文件尾的排除清单里写明原因。两者都不做的
`core_standalone_check.sh` 直接判红。这样 #38 那类只在 sanitizer 下暴露的 UB
不会因“新测试默默不进本门”而溜掉。

Do NOT write ad-hoc verification when a script above already covers a gate — extend the script instead, so the fix lands in CI too.

**One entry point for everything above**: `bash scripts/drive_gates.sh` runs the whole list in order
(same script the Nightly workflow uses), printing per-gate PASS/FAIL and writing machine-readable
evidence to `build/drive_gates/{last.json,history.jsonl}`. `QUICK=1` = lint + no-ROS core only;
`SKIP_BUILD=1` = skip build/test. Exit code reflects **hard** gates only; the tolerance-based
integration gates (closed-loop / closed-loop-fault / fault-injection) are hard gates too
(their observing period ended via the evidence ledger in #17 — history.jsonl stays the source of truth).

A fast commit-time gate (clang-format on staged C++ files only) ships in `scripts/git-hooks/pre-commit`. Install per clone: `cp scripts/git-hooks/pre-commit .git/hooks/ && chmod +x .git/hooks/pre-commit`.

#126 第一阶段提供可安装的本地 pre-push：[安装、负例、回滚与 CI 覆盖边界](docs/LOCAL_PUSH_GATES.md)。全量本地门禁包含 #107 当前实现的 GREEN 运行时验证；历史 RED→GREEN 会临时替换源码，必须在隔离 Jazzy 工作区运行，不能直接挂入普通本机 hook。API/Bot/网页合并不执行本地 hook，现有云端硬门禁保持不变。

## Launch Commands

```bash
# Full system (sensors + all planners + control + safety + RViz)
ros2 launch huat_launch fsac.launch.py

# Select competition event via road_type (1=skidpad, 2=straight, 3=track)
ros2 launch huat_launch fsac.launch.py road_type:=1

# Switch planner at runtime
ros2 service call /planner_mux/select topic_tools/srv/MuxSelect "{topic: '/planning/track/pathlimits'}"
```

## Architecture

### Data Flow

```
/velodyne_points → lidar_cluster → /sensors/cones/raw
  → cone_fusion + vehicle_state → /sensors/cones/transformed
  → cone_tracker → /sensors/cones/fused
  → planners → /planning/<event>/pathlimits (geometry only; Point.z no longer carries speed)
  → velocity_profiler → target_speeds[] on pathlimits
  → pure_pursuit | mpc_controller → /control/vehicle_command
```

Safety path: `/planning/track/stop_request → safety_monitor → /system/stop → pure_pursuit`

### Package Roles

| Package | Role |
|---|---|
| `lidar_cluster` | PCL point cloud preprocessing, ground segmentation (SVD/RANSAC), Euclidean clustering, cone classification by size |
| `cone_fusion` | LiDAR + camera spatial fusion using TF, cone color classification |
| `cone_tracker` | KD-Tree nearest-neighbor + Kalman filtering + sliding-window dedup |
| `vision_ros` | ONNX (YOLOv8) inference with HSV fallback, temporal IoU tracker, image quality state machine |
| `urinay` | **Core track planner**: Delaunay triangulation (Bowyer-Watson) → midpoint filtering → heuristic tree search → midline + track limits. Color-blind algorithm. |
| `skidpad_planner` | Figure-8 event planner (ICP + APF) |
| `straight_line_planner` | Straight-line acceleration planner |
| `pure_pursuit` | Adaptive look-ahead lateral controller |
| `safety_monitor` | Planning heartbeat watchdog + dual-redundant emergency stop (AS/EBS) |
| `vehicle_state` | Ego state estimator: Asensing INS → ENU pose/heading/speed at 50 Hz, TF broadcast (`HuatCarstate`) |
| `ins` | Asensing INS raw message bridge (rosbag compatibility) |
| `velocity_profiler` | Speed authority: G-G diagram + forward/backward DP → `target_speeds[]` on `HuatPathLimits` (#14 contract) |
| `mpc_controller` | Model predictive controller — contract consumer of pathlimits/state/stop (alternative to pure_pursuit; not wired into `fsac.launch.py` by default) |
| `vehicle_simulator` | Closed-loop kinematic bicycle model (hardware-free; opt-in `/clock` + noise seeds for #17) |
| `track_benchmark` | Track generator + KPI evaluator; `benchmark_runner` JSON feeds the #17 CI regression gate |
| `fsac_viz` | RViz2 visualization (cones, trajectory, vehicle state) |
| `huat_launch` | Centralized launch management with topic remapping args |
| `common_msgs` | Shared message definitions (HuatCone, HuatConeCluster, HuatPathLimits, HuatControlCommand, etc.) |
| `autodrive_msgs` | Unified autodrive status/control protocol (HuatVisionDetections) |

### Key Design Details

**Urinay planner** (`planning/urinay/`): The primary path planner. Uses Delaunay triangulation over cone positions, filters triangles by edge length/angle, then runs a height-limited heuristic tree search to find the midline. Computes track limits from triangle edges adjacent to midline points. Implements fail-safe (widens search params when path ends too close) and loop closure detection. Self-contained C++ library with `structures/` (Point, Edge, Triangle, etc.), `modules/` (Delaunay, WayComputer), and `utils/` (KDTree, Failsafe, params).

**Cone color/size types**: Defined in `common_msgs/include/common_msgs/cone_types.h` as `huat_cone::Color` (BLUE=0, YELLOW=1, YELLOW_BIG=2, RED=3, NONE=4) and `huat_cone::Size` (UNKNOWN=0, LARGE=1, SMALL=2). Vision emits unified YELLOW; LiDAR size splits it via `MergeVisionColorWithLidarSize()`. `HuatConeCluster.type` is SIZE-only — never copy into `HuatCone.type`.

**vision_ros**: Python node with threaded inference pipeline. ONNX Runtime backend with CPU/CUDA providers, HSV color fallback when model unavailable. Image quality state machine (NORMAL→DEGRADED→FALLBACK→VISION_LOST) drives model vs fallback selection. Publishes `HuatVisionDetections` to `/perception/vision/detections`.

**Topic naming convention**: `/sensors/<source-or-object>/<stage>`, `/localization/<state>`, `/planning/<event>/<artifact>`, `/control/<command>`, `/system/stop`, `/debug/<node>/<artifact>`, `/fsd/viz/<object>`.

**Interface contract (#14)** (`docs/INTERFACE_CONTRACT.md`): single source of truth for the contract topics (vehicle_state / pathlimits / vehicle_command / stop, plus the #16 `/system/state` task×safety + arbitration telemetry) — QoS, frames, units, speed semantics, staleness rules. Machine-checkable primitives live in `common_msgs/include/common_msgs/interface_contract.h`; all pub/sub for contract topics MUST build QoS via `contract::makeQoS(kQos*)` (e.g. `kQosStop` is transient_local latched). When adding or rewiring any of these topics, update the spec + `scripts/qos_contract_check.sh` together. Note: publishing to a latched topic with default (volatile) QoS silently delivers **nothing** — the subscriber just logs `incompatible QoS ... DURABILITY`.

**Chassis semantics & regression evidence**: `docs/INTERFACE_CONTRACT.md` §4 (actuator codec, `#15`) is the wire-format authority, `docs/BENCH_CALIBRATION_TEMPLATE.md` lists every still-**un-calibrated** item, and `docs/DEFECT_DIFFERENTIAL.md` (`#24`) classifies each ROS1→ROS2 semantic difference with the fixture that pins it.

## CMake Conventions

All packages use **modern target-based CMake** (required — see `docs/BUILD_OPTIMIZATION.md` for why):

```cmake
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Correct: target namespaces (auto-deduplicates 8-12 ROS 2 micro-libraries)
target_link_libraries(my_node
  common_msgs::common_msgs
  rclcpp::rclcpp
  Eigen3::Eigen
)

# Tests: link existing library, do NOT recompile .cpp sources
ament_add_gtest(test_algo test/test.cpp)
target_link_libraries(test_algo my_package_lib)
```

**Forbidden** (causes 350KB link lines / 5900+ params / 9-min link times): `${rclcpp_LIBRARIES}`, `${pkg}_INCLUDE_DIRS`, or recompiling business sources in tests.

## C++20 Adoption

Ongoing incremental modernization (tracked in `docs/CPP20_REFACTORING_ROADMAP.md`). Completed: `<numbers>`, Designated Initializers, `std::format`. In progress: `std::span` (zero-copy), `std::ranges` (lazy pipelines), Concepts, `<=>`, `std::jthread`. When modifying code, prefer these modern constructs over legacy equivalents.

## Language & Documentation

Code comments and documentation are in **Chinese (Simplified)**. Message field comments are bilingual. Maintain this convention when adding comments.

## Agent skills

### Issue tracker

Issues 以 GitHub Issues 形式跟踪(`zhangjszs/ROS2-LTS-Final`,经 `gh` CLI)。见 `docs/agents/issue-tracker.md`.

### Triage labels

使用默认五角色标签词汇(`needs-triage` / `needs-info` / `ready-for-agent` / `ready-for-human` / `wontfix`)。见 `docs/agents/triage-labels.md`。

### Domain docs

单上下文，暂无根级 `CONTEXT.md` 与 `docs/adr/`（相关技能在缺失时静默跳过）。领域权威：`docs/README.md` 索引、`docs/INTERFACE_CONTRACT.md`、`docs/CORE_ROS_BOUNDARY_ADR.md`（已采纳 ADR 直接放 `docs/` 顶层）、`.agent/DECISIONS.md` 决策台账。见 `docs/agents/domain.md`。
