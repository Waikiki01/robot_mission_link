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

"""
One-command demo: Mission Planner server + bridge + a data source.

Data source is either a rosbag (bag:=/path/to/bag) or the HK sensor
simulator (simulate:=true). With neither, play a bag in another terminal.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Compose server, bridge and optional bag playback / simulator."""
    bag = LaunchConfiguration('bag')
    port = LaunchConfiguration('server_port')

    arguments = [
        DeclareLaunchArgument('bag', default_value='',
                              description='rosbag2 directory to play (optional)'),
        DeclareLaunchArgument('rate', default_value='1.0',
                              description='Bag playback rate'),
        DeclareLaunchArgument('simulate', default_value='false',
                              description='Run the HK sensor simulator'),
        DeclareLaunchArgument('start_server', default_value='true',
                              description='Start the local Mission Planner server'),
        DeclareLaunchArgument('server_port', default_value='9750',
                              description='Server TCP port'),
        DeclareLaunchArgument('print_rate', default_value='2',
                              description='Server RX lines per channel per second'),
    ]

    server = Node(
        package='mission_link_server',
        executable='mission_planner_server',
        name='mission_planner_server',
        output='screen',
        emulate_tty=True,
        arguments=['--port', port, '--print-rate', LaunchConfiguration('print_rate')],
        condition=IfCondition(LaunchConfiguration('start_server')),
    )

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('mission_link_bridge'), 'launch', 'bridge.launch.py'])),
        launch_arguments={'server_port': port}.items(),
    )

    simulator = Node(
        package='mission_link_bridge',
        executable='hk_sensor_simulator',
        name='hk_sensor_simulator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('simulate')),
    )

    # Give the bridge a moment to connect before the first message is played.
    play_bag = TimerAction(
        period=2.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag, '--rate', LaunchConfiguration('rate')],
            output='screen',
            condition=IfCondition(PythonExpression(["'", bag, "' != ''"])),
        )],
    )

    return LaunchDescription(arguments + [server, bridge, simulator, play_bag])
