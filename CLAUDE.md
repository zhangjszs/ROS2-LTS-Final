# CLAUDE.md

Architecture and domain context for HUAT FSAC 2026 (ROS 2 + Modern C++20 Formula Student driverless system).
Engineering contract (collaboration, git workflow, build flags, validation gates, runtime env, CMake/C++20 rules): **[AGENTS.md](AGENTS.md)**.

## Quick Commands

```bash
colcon build --symlink-install                           # uses colcon_defaults.yaml (mold, ccache, parallel-workers:4)
bash scripts/lint_cpp.sh && bash scripts/lint_shell.sh   # fast static checks (C++, shell, docs, CMake)
bash scripts/core_standalone_check.sh                    # no-ROS pure-std core tests (ASan+UBSan)
bash scripts/drive_gates.sh                              # full CI-equivalent gate suite (evidence -> build/drive_gates/)
ros2 launch huat_launch fsac.launch.py road_type:=3      # 1=skidpad, 2=straight, 3=track
ros2 service call /planner_mux/select topic_tools/srv/MuxSelect "{topic: '/planning/track/pathlimits'}"
```

## Architecture

### Data Flow

```text
/velodyne_points → lidar_cluster → /sensors/cones/raw
  → cone_fusion + vehicle_state → /sensors/cones/transformed
  → cone_tracker → /sensors/cones/fused
  → planners → /planning/<event>/pathlimits (geometry only; Point.z never carries speed)
  → velocity_profiler → target_speeds[] on pathlimits
  → pure_pursuit | mpc_controller → /control/vehicle_command
```

Safety path: `/planning/track/stop_request → safety_monitor → /system/stop → pure_pursuit` (or via `command_arbiter_node` → `/vehicle_command` + `/system/state` when `use_arbiter:=true`).

### Package Roles

| Package | Role |
|---|---|
| `lidar_cluster` | PCL point cloud preprocessing, ground segmentation (SVD/RANSAC), Euclidean clustering, size-based cone classification |
| `cone_fusion` | LiDAR + camera spatial fusion via TF, cone color classification |
| `cone_tracker` | KD-Tree nearest-neighbor + Kalman filtering + sliding-window dedup |
| `vision_ros` | Python ONNX (YOLOv8) inference with HSV fallback, temporal IoU tracker, quality state machine (not launched by default) |
| `urinay` | **Core track planner**: Bowyer-Watson Delaunay → midpoint filtering → heuristic tree search → midline + track limits (color-blind) |
| `skidpad_planner` | Figure-8 event planner (ICP + APF) |
| `straight_line_planner` | Straight-line acceleration planner |
| `velocity_profiler` | Speed authority: G-G diagram + forward/backward DP → `target_speeds[]` on `HuatPathLimits` (#14) |
| `pure_pursuit` | Adaptive look-ahead lateral controller |
| `mpc_controller` | MPC contract consumer (alternative to `pure_pursuit`; not wired into `fsac.launch.py` by default) |
| `safety_monitor` | Dual-lease freshness watchdog + dual-redundant emergency stop (AS/EBS) + command arbitration |
| `vehicle_state` | Ego state estimator: Asensing INS → ENU pose/heading/speed at 50 Hz + TF (`HuatCarstate`) |
| `ins` | Asensing INS raw message bridge (rosbag compatibility) |
| `vehicle_simulator` | Hardware-free closed-loop kinematic bicycle model (opt-in `/clock` + noise seeds) |
| `track_benchmark` | Track generator + KPI evaluator; `benchmark_runner` JSON feeds CI regression gate |
| `fsac_viz` | RViz2 visualization (cones, trajectory, vehicle state) |
| `huat_launch` | Centralized launch orchestration with topic remapping args |
| `common_msgs` | Shared messages (`HuatCone`, `HuatConeCluster`, `HuatPathLimits`, `HuatVehicleCmd`, etc.) + `interface_contract*.h` |
| `autodrive_msgs` | Unified autodrive status/control protocol (`HuatVisionDetections`) |

### Key Domain Details

- **Urinay** (`src/planning/urinay/`): `structures/` (Point, Edge, Triangle), `modules/` (Delaunay, WayComputer), `utils/` (KDTree, Failsafe, params). Implements fail-safe horizon widening and loop closure.
- **Cone color vs size** (`common_msgs/include/common_msgs/cone_types.h`): `huat_cone::Color` (BLUE=0, YELLOW=1, YELLOW_BIG=2, RED=3, NONE=4) and `huat_cone::Size` (UNKNOWN=0, LARGE=1, SMALL=2). Vision emits unified YELLOW; LiDAR size splits it via `MergeVisionColorWithLidarSize()`. **`HuatConeCluster.type` is SIZE-only — never copy into `HuatCone.type`.**
- **vision_ros**: threaded inference (`NORMAL→DEGRADED→FALLBACK→VISION_LOST`) publishing `HuatVisionDetections` on `/perception/vision/detections`.
- **Topic naming**: `/sensors/<source-or-object>/<stage>`, `/localization/<state>`, `/planning/<event>/<artifact>`, `/control/<command>`, `/system/stop`, `/debug/<node>/<artifact>`, `/fsd/viz/<object>`.
- **Contracts & calibration**: `docs/INTERFACE_CONTRACT.md` (topics, QoS, frames, units, actuator codec §4), `docs/BENCH_CALIBRATION_TEMPLATE.md` (un-calibrated real-vehicle items), `docs/DEFECT_DIFFERENTIAL.md` (ROS1→ROS2 semantic fixtures).

## Language & Agent Pointers

- Code comments and docs: **Simplified Chinese**; `.msg` field comments: **bilingual**.
- Issue tracker & `gh` conventions: `docs/agents/issue-tracker.md`.
- Triage labels (`needs-triage` / `needs-info` / `ready-for-agent` / `ready-for-human` / `wontfix`): `docs/agents/triage-labels.md`.
- Domain doc consumption (single-context, no `CONTEXT.md`/`docs/adr/`; authorities in `docs/README.md` and `.agent/DECISIONS.md`): `docs/agents/domain.md`.
