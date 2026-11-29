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
Full-system test: simulator -> bridge -> TCP -> Mission Planner server.

Verifies that every HK sensor stream, plus a channel of an arbitrary ROS
type (forwarded as raw CDR after graph-based type detection), is received
and printed by the server, and that all processes shut down cleanly.
"""

import os
import re
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from std_msgs.msg import String

PORT = 19750
ROBOT = 'ci_vehicle'


@pytest.mark.launch_test
def generate_test_description():
    """Start server, simulator and bridge on a private port."""
    config = os.path.join(
        get_package_share_directory('mission_link_bridge'), 'config', 'urbanloco_hk.yaml')

    server = launch_ros.actions.Node(
        package='mission_link_server',
        executable='mission_planner_server',
        arguments=['--port', str(PORT), '--print-rate', '20',
                   '--stats-interval', '2', '--no-color'],
        output='screen',
    )
    simulator = launch_ros.actions.Node(
        package='mission_link_bridge',
        executable='hk_sensor_simulator',
        parameters=[{'image_width': 640, 'image_height': 400}],
        output='screen',
    )
    bridge = launch_ros.actions.Node(
        package='mission_link_bridge',
        executable='sensor_bridge_node',
        name='mission_link_bridge',
        parameters=[config, {
            'robot_id': ROBOT,
            'server.port': PORT,
            'channels': ['gnss', 'span_fix', 'odom', 'imu', 'lidar', 'camera', 'status'],
            'status.topic': '/test/status',
            'status.type': 'auto',
            'status.reliability': 'reliable',
            'status.qos': 'reliable',
            'log.stats_period_s': 2.0,
        }],
        output='screen',
    )
    return launch.LaunchDescription([
        server, simulator, bridge, launch_testing.actions.ReadyToTest(),
    ]), {'server': server, 'bridge': bridge, 'simulator': simulator}


class TestMissionLink(unittest.TestCase):
    """Checks performed while the system is running."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('mission_link_test_publisher')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_server_receives_every_stream(self, proc_output, server, bridge):
        publisher = self.node.create_publisher(String, '/test/status', 10)
        stop = threading.Event()

        def publish_status():
            while not stop.is_set():
                publisher.publish(String(data='mission ok'))
                time.sleep(0.1)

        thread = threading.Thread(target=publish_status)
        thread.start()
        try:
            proc_output.assertWaitFor(
                re.compile(rf"robot '{ROBOT}' CONNECTED"), process=server, timeout=30,
                stream='stdout')
            expectations = [
                (r'/navsat/fix\s+GnssFix', 'reliable GNSS'),
                (r'/novatel/pvafix\s+GnssFix', 'reliable SPAN-CPT fix'),
                (r'/navsat/odom\s+Odometry', 'odometry'),
                (r'/imu/data\s+Imu', 'IMU'),
                (r'/velodyne_points\s+PointCloud', 'LiDAR'),
                (r'/camera/image_color\s+Image', 'camera'),
                (r'/test/status\s+RawRos', 'raw CDR fallback'),
            ]
            for pattern, what in expectations:
                with self.subTest(stream=what):
                    proc_output.assertWaitFor(
                        re.compile(rf'RX\s+{ROBOT}\s+#\d+\s+{pattern}'),
                        process=server, timeout=30, stream='stdout')
            # The robot side also prints what it sends (rclcpp logs to stderr).
            proc_output.assertWaitFor(re.compile(r'TX #\d+\s+/imu/data'),
                                      process=bridge, timeout=10, stream='stderr')
        finally:
            stop.set()
            thread.join()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Checks performed after all processes have exited."""

    def test_clean_exit(self, proc_info):
        # Exit code 0 only: every process must handle SIGINT gracefully
        # (flush + GOODBYE) rather than being escalated to SIGTERM/SIGKILL.
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_bridge_stopped_link_gracefully(self, proc_output, bridge):
        # (Which side says GOODBYE first is a race here: launch signals all
        # processes simultaneously. The robot side must always flush/stop.)
        bridge_text = ''.join(line.text.decode() for line in proc_output[bridge])
        self.assertIn('Mission link stopped', bridge_text)

    def test_no_framing_errors(self, proc_output, server):
        text = ''.join(line.text.decode() for line in proc_output[server])
        self.assertIn('framing-err 0', text)
        self.assertNotIn('Malformed', text)
