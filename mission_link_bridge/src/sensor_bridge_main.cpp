// Copyright 2026 Danial Zaidi
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cstdlib>
#include <exception>
#include <memory>
#include <thread>

#include "mission_link_bridge/sensor_bridge_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = EXIT_SUCCESS;
  try {
    auto node = std::make_shared<mission_link::bridge::SensorBridgeNode>();
    // One thread per channel is pointless beyond the core count; 4 threads
    // let image/LiDAR conversion run alongside the high-rate IMU callbacks.
    const std::size_t threads = std::clamp<std::size_t>(std::thread::hardware_concurrency(), 2, 4);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), threads);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();  // flushes the link and says GOODBYE to the server
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mission_link_bridge"), "Fatal: %s", e.what());
    exit_code = EXIT_FAILURE;
  }
  rclcpp::shutdown();
  return exit_code;
}
