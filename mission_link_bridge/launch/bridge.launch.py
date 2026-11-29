# Copyright 2026 Danial Zaidi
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

"""Launch the Mission Link sensor bridge (robot side)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Bridge node with UrbanLoco defaults; endpoint overridable from the CLI."""
    default_config = PathJoinSubstitution(
        [FindPackageShare('mission_link_bridge'), 'config', 'urbanloco_hk.yaml'])

    arguments = [
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='Bridge parameter file (channels, QoS, link tuning)'),
        DeclareLaunchArgument(
            'server_host', default_value='127.0.0.1',
            description='Mission Planner server host'),
        DeclareLaunchArgument(
            'server_port', default_value='9750',
            description='Mission Planner server TCP port'),
        DeclareLaunchArgument(
            'robot_id', default_value='hk_vehicle_01',
            description='Robot identifier reported to the server'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (e.g. ros2 bag play --clock)'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='Logger level: debug, info, warn, error'),
    ]

    bridge = Node(
        package='mission_link_bridge',
        executable='sensor_bridge_node',
        name='mission_link_bridge',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('config'),
            {
                'server.host': LaunchConfiguration('server_host'),
                'server.port': ParameterValue(
                    LaunchConfiguration('server_port'), value_type=int),
                'robot_id': LaunchConfiguration('robot_id'),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            },
        ],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    return LaunchDescription(arguments + [bridge])
