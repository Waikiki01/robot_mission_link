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

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "mission_link_bridge/bridge_config.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mb = mission_link::bridge;

class BridgeConfigTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  static std::shared_ptr<rclcpp::Node> node_with(std::vector<rclcpp::Parameter> params)
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    return std::make_shared<rclcpp::Node>("config_test", opts);
  }

  static std::vector<rclcpp::Parameter> valid()
  {
    return {
      rclcpp::Parameter("robot_id", "hk_vehicle_01"),
      rclcpp::Parameter("channels", std::vector<std::string>{"imu", "gnss"}),
      rclcpp::Parameter("imu.topic", "/imu/data"),
      rclcpp::Parameter("imu.type", "sensor_msgs/msg/Imu"),
      rclcpp::Parameter("gnss.topic", "/navsat/fix"),
      rclcpp::Parameter("gnss.reliability", "reliable"),
      rclcpp::Parameter("gnss.priority", 100),
    };
  }

  static void expect_rejected(std::vector<rclcpp::Parameter> params, const std::string & needle)
  {
    auto node = node_with(std::move(params));
    try {
      mb::declare_and_load_config(*node);
      FAIL() << "expected std::invalid_argument mentioning '" << needle << "'";
    } catch (const std::invalid_argument & e) {
      EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
    }
  }
};

TEST_F(BridgeConfigTest, LoadsValidConfiguration)
{
  auto node = node_with(valid());
  const auto cfg = mb::declare_and_load_config(*node);
  EXPECT_EQ(cfg.link.robot_id, "hk_vehicle_01");
  EXPECT_EQ(cfg.port, 9750);
  ASSERT_EQ(cfg.channels.size(), 2u);
  EXPECT_EQ(cfg.channels[0].type, "sensor_msgs/msg/Imu");
  EXPECT_EQ(cfg.channels[1].type, mb::kAutoType);
  EXPECT_EQ(cfg.channels[1].reliability, mission_link::client::Reliability::kReliable);
  EXPECT_EQ(cfg.channels[1].priority, 100);
}

TEST_F(BridgeConfigTest, RejectsMissingTopic)
{
  auto p = valid();
  p.erase(p.begin() + 2);  // imu.topic
  expect_rejected(p, "imu.topic");
}

TEST_F(BridgeConfigTest, RejectsBadEnumsAndRanges)
{
  auto p = valid();
  p.push_back(rclcpp::Parameter("imu.reliability", "sometimes"));
  expect_rejected(p, "imu.reliability");

  p = valid();
  p.push_back(rclcpp::Parameter("server.port", 70000));
  expect_rejected(p, "server.port");

  p = valid();
  p.push_back(rclcpp::Parameter("imu.queue_depth", 0));
  expect_rejected(p, "imu.queue_depth");

  p = valid();
  p.push_back(rclcpp::Parameter("server.protocol", "carrier_pigeon"));
  expect_rejected(p, "server.protocol");

  p = valid();
  p.push_back(rclcpp::Parameter("imu.type", "Imu"));
  expect_rejected(p, "imu.type");
}

TEST_F(BridgeConfigTest, RejectsDuplicateTopicsAndEmptyChannelList)
{
  auto p = valid();
  p.push_back(rclcpp::Parameter("gnss.topic", "/imu/data"));
  p.erase(p.begin() + 4);  // original gnss.topic
  expect_rejected(p, "more than one channel");

  expect_rejected({rclcpp::Parameter("robot_id", "r")}, "channels");
}

TEST_F(BridgeConfigTest, RejectsInconsistentLinkTimers)
{
  auto p = valid();
  p.push_back(rclcpp::Parameter("link.heartbeat_interval_ms", 5000));
  p.push_back(rclcpp::Parameter("link.liveness_timeout_ms", 1000));
  expect_rejected(p, "liveness_timeout");
}

TEST_F(BridgeConfigTest, QosProfiles)
{
  mb::ChannelSpec s;
  // auto without publishers -> best-effort (compatible with anything)
  EXPECT_EQ(s.qos_profile, "auto");
  EXPECT_EQ(
    mb::make_subscription_qos(s).reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  s.qos_profile = "sensor_data";
  EXPECT_EQ(
    mb::make_subscription_qos(s).reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  s.qos_profile = "reliable";
  EXPECT_EQ(mb::make_subscription_qos(s).reliability(), rclcpp::ReliabilityPolicy::Reliable);
}
