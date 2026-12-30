import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    control = os.path.join(get_package_share_directory("huat_launch"), "launch", "main", "control_only.launch.py")
    nodes = [
        SetParameter(name="use_sim_time", value=True),
        Node(
            package="straight_line_planner",
            executable="straight_line_planner",
            name="straight_line_under_test",
            parameters=[{
                "use_sim_time": True,
                "road_type": 2,
                "input_cone_map_topic": "/test/planning/straight/cones",
                "vehicle_state_topic": "/test/planning/vehicle_state",
                "output_pathlimits_topic": "/test/planning/straight/pathlimits",
                "max_path_reuse_age_sec": 0.5,
                "max_future_skew": 0.1,
            }],
        ),
        Node(
            package="skidpad_planner",
            executable="skidpad_planner",
            name="skidpad_under_test",
            parameters=[{
                "use_sim_time": True,
                "road_type": 1,
                "input_cone_map_topic": "/test/planning/skidpad/cones",
                "vehicle_state_topic": "/test/planning/vehicle_state",
                "output_pathlimits_topic": "/test/planning/skidpad/pathlimits",
                "path_reuse_timeout": 0.5,
                "max_future_skew": 0.1,
            }],
        ),
    ]
    for mode in ("straight", "skidpad"):
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(control),
            launch_arguments={
                "path_topic": "/test/planning/{}/pathlimits".format(mode),
                "vehicle_state_topic": "/test/planning/vehicle_state",
                "stop_topic": "/test/planning/{}/stop".format(mode),
                "vehicle_command_topic": "/test/planning/{}/command".format(mode),
                "use_arbiter": "false",
            }.items(),
        ))
    return LaunchDescription(nodes)
