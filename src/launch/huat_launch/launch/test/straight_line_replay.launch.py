# /**
#  * \file straight_line_replay.launch.py
#  * \brief Straight line replay: straight_line_run.launch + rosbag playback
#  *
#  * Converts straight_line_replay.launch (ROS1) to ROS2 Python launch file.
#  *
#  * Vehicle commands are remapped to debug topic to prevent accidental vehicle movement.
#  *
#  * Usage:
#  *   ros2 launch huat_launch straight_line_replay.launch.py
#  */
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Declare launch arguments
    bag_arg = DeclareLaunchArgument(
        'bag',
        default_value=os.path.join(os.environ.get('HOME', ''), 'rosbag', 'accel.bag'),
        description='Path to rosbag for straight line replay',
    )
    vehicle_command_topic_arg = DeclareLaunchArgument(
        'vehicle_command_topic',
        default_value='/debug/replay/vehicle_command',
        description='Vehicle command topic (remapped to debug)',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Replay uses bag /clock, matching the ROS1 replay launch',
    )

    # Straight line run launch (with velodyne driver disabled)
    straight_line_run_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('huat_launch'),
                'launch',
                'main',
                'straight_line_run.launch.py',
            )
        ),
        launch_arguments={
            'enable_velodyne_driver': 'false',
            'vehicle_command_topic': LaunchConfiguration('vehicle_command_topic'),
        }.items(),
    )

    # Rosbag playback with clock
    rosbag_play_cmd = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play',
            LaunchConfiguration('bag'),
            '--clock',
        ],
        output='screen',
    )

    return LaunchDescription([
        bag_arg,
        vehicle_command_topic_arg,
        use_sim_time_arg,
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        straight_line_run_launch,
        rosbag_play_cmd,
    ])
