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

// hk_sensor_simulator: publishes synthetic data on the same topics, types
// and rates as the UrbanLoco HK-Data20190426-2 rosbag, so the full pipeline
// can be developed and tested (and CI can run) without the 41.6 GB dataset.
//
//   /imu/data            sensor_msgs/Imu          100 Hz
//   /navsat/fix          sensor_msgs/NavSatFix      1 Hz  (GNSS receiver)
//   /novatel/pvafix      sensor_msgs/NavSatFix      1 Hz  (SPAN-CPT RTK/INS)
//   /navsat/odom         nav_msgs/Odometry          1 Hz
//   /velodyne_points     sensor_msgs/PointCloud2   10 Hz  (32 beams, HDL-32E-like)
//   /camera/image_color  sensor_msgs/Image         10 Hz  (2448x2048 bgr8)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgproc.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace mission_link::bridge
{

class HkSensorSimulator : public rclcpp::Node
{
public:
  explicit HkSensorSimulator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("hk_sensor_simulator", options), rng_(42)
  {
    const double imu_hz = declare_parameter<double>("imu_rate_hz", 100.0);
    const double gnss_hz = declare_parameter<double>("gnss_rate_hz", 1.0);
    const double lidar_hz = declare_parameter<double>("lidar_rate_hz", 10.0);
    const double camera_hz = declare_parameter<double>("camera_rate_hz", 10.0);
    image_width_ = static_cast<int>(declare_parameter<int64_t>("image_width", 2448));
    image_height_ = static_cast<int>(declare_parameter<int64_t>("image_height", 2048));
    lidar_beams_ = static_cast<int>(declare_parameter<int64_t>("lidar_beams", 32));
    lidar_columns_ = static_cast<int>(declare_parameter<int64_t>("lidar_columns", 1800));

    // Reliable by default, like `ros2 bag play` of a typical recording and
    // most drivers; set reliable_qos:=false to emulate best-effort drivers.
    const bool reliable = declare_parameter<bool>("reliable_qos", true);
    const auto qos = reliable ? rclcpp::QoS(rclcpp::KeepLast(5)).reliable() :
      rclcpp::SensorDataQoS();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", qos);
    gnss_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/navsat/fix", qos);
    span_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("/novatel/pvafix", qos);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/navsat/odom", qos);
    lidar_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/velodyne_points", qos);
    camera_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_color", qos);

    start_ = now();
    add_timer(imu_hz, [this] {publish_imu();});
    add_timer(gnss_hz, [this] {publish_gnss();});
    add_timer(lidar_hz, [this] {publish_lidar();});
    add_timer(camera_hz, [this] {publish_camera();});
    RCLCPP_INFO(
      get_logger(), "Simulating UrbanLoco HK sensors: IMU %.0f Hz, GNSS %.0f Hz, LiDAR %.0f Hz "
      "(%dx%d), camera %.0f Hz (%dx%d)", imu_hz, gnss_hz, lidar_hz, lidar_beams_,
      lidar_columns_, camera_hz, image_width_, image_height_);
  }

private:
  template<typename F>
  void add_timer(double hz, F && fn)
  {
    if (hz <= 0.0) {
      return;
    }
    timers_.push_back(
      create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 /
        hz)),
        std::forward<F>(fn)));
  }

  double elapsed() {return (now() - start_).seconds();}

  void publish_imu()
  {
    const double t = elapsed();
    const double yaw = 0.05 * t;
    std::normal_distribution<double> noise(0.0, 0.02);
    sensor_msgs::msg::Imu m;
    m.header.stamp = now();
    m.header.frame_id = "imu";
    m.orientation.z = std::sin(yaw / 2.0);
    m.orientation.w = std::cos(yaw / 2.0);
    m.angular_velocity.x = noise(rng_);
    m.angular_velocity.y = noise(rng_);
    m.angular_velocity.z = 0.05 + noise(rng_);
    m.linear_acceleration.x = 0.3 * std::sin(0.5 * t) + noise(rng_);
    m.linear_acceleration.y = noise(rng_);
    m.linear_acceleration.z = 9.81 + noise(rng_);
    m.orientation_covariance = {1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1e-3};
    m.angular_velocity_covariance = {4e-4, 0, 0, 0, 4e-4, 0, 0, 0, 4e-4};
    m.linear_acceleration_covariance = {4e-4, 0, 0, 0, 4e-4, 0, 0, 0, 4e-4};
    imu_pub_->publish(m);
  }

  void publish_gnss()
  {
    // Slow loop around Whampoa, Hong Kong (HK-Data20190426-2 area).
    const double t = elapsed();
    const double radius_deg = 0.001;
    sensor_msgs::msg::NavSatFix m;
    m.header.stamp = now();
    m.header.frame_id = "gps";
    m.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    m.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    m.latitude = 22.3045 + radius_deg * std::sin(0.02 * t);
    m.longitude = 114.1895 + radius_deg * std::cos(0.02 * t);
    m.altitude = 8.0 + 0.5 * std::sin(0.1 * t);
    m.position_covariance = {4.0, 0, 0, 0, 4.0, 0, 0, 0, 9.0};
    m.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    gnss_pub_->publish(m);

    // SPAN-CPT RTK/INS solution: same trajectory, centimetre-level covariance.
    m.header.frame_id = "novatel";
    m.status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
    m.position_covariance = {0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.01};
    span_pub_->publish(m);

    // Local ENU odometry of the same loop (radius ~111 m).
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = m.header.stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    const double r = 111.0;
    const double w = 0.02;
    odom.pose.pose.position.x = r * std::cos(w * t);
    odom.pose.pose.position.y = r * std::sin(w * t);
    const double yaw = w * t + M_PI / 2.0;
    odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
    odom.twist.twist.linear.x = r * w;
    odom.twist.twist.angular.z = w;
    odom_pub_->publish(odom);
  }

  void publish_lidar()
  {
    // Urban canyon: road surface + building walls on both sides, laid out
    // like a velodyne_pointcloud cloud (x, y, z, intensity, ring; 32-byte
    // padded points).
    sensor_msgs::msg::PointCloud2 m;
    m.header.stamp = now();
    m.header.frame_id = "velodyne";
    m.height = 1;
    m.is_bigendian = false;
    m.is_dense = false;
    m.point_step = 32;
    auto field = [](const std::string & name, uint32_t offset, uint8_t type) {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = type;
        f.count = 1;
        return f;
      };
    using sensor_msgs::msg::PointField;
    m.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
      field("z", 8, PointField::FLOAT32), field("intensity", 16, PointField::FLOAT32),
      field("ring", 20, PointField::UINT16)};

    const int n = lidar_beams_ * lidar_columns_;
    m.width = static_cast<uint32_t>(n);
    m.row_step = m.point_step * m.width;
    m.data.assign(m.row_step, 0);
    std::normal_distribution<float> noise(0.0f, 0.02f);
    const float offset = static_cast<float>(std::fmod(elapsed() * 8.0, 20.0));  // driving
    for (int b = 0; b < lidar_beams_; ++b) {
      // HDL-32E: +10 .. -30 degrees elevation.
      const float elev = (10.0f - 40.0f * static_cast<float>(b) /
        static_cast<float>(lidar_beams_ - 1)) *
        static_cast<float>(M_PI) / 180.0f;
      for (int c = 0; c < lidar_columns_; ++c) {
        const float az = 2.0f * static_cast<float>(M_PI) * static_cast<float>(c) /
          static_cast<float>(lidar_columns_);
        const float dx = std::cos(elev) * std::cos(az);
        const float dy = std::cos(elev) * std::sin(az);
        const float dz = std::sin(elev);
        float range = 80.0f;
        if (dz < 0.0f) {
          range = std::min(range, -1.8f / dz);  // road at z = -1.8 m
        }
        if (std::abs(dy) > 1e-3f) {
          range = std::min(range, 12.0f / std::abs(dy));  // walls at y = +/-12 m
        }
        // A parked vehicle that moves past as we drive.
        const float car_x = 10.0f - offset;
        const float hit = (car_x) / (std::abs(dx) > 1e-3f ? dx : 1e-3f);
        if (hit > 0.0f && hit < range && std::abs(dy * hit + 4.0f) < 1.0f && dz * hit > -1.8f &&
          dz * hit < 0.0f)
        {
          range = hit;
        }
        const bool beyond = range >= 80.0f;
        const float r = range + noise(rng_);
        const float pt[4] = {
          beyond ? NAN : r * dx, beyond ? NAN : r * dy, beyond ? NAN : r * dz,
          std::clamp(100.0f - r, 0.0f, 255.0f)};
        uint8_t * dst = m.data.data() + static_cast<std::size_t>(b * lidar_columns_ + c) * 32;
        std::memcpy(dst, pt, 12);
        std::memcpy(dst + 16, &pt[3], 4);
        const uint16_t ring = static_cast<uint16_t>(b);
        std::memcpy(dst + 20, &ring, 2);
      }
    }
    lidar_pub_->publish(m);
  }

  void publish_camera()
  {
    sensor_msgs::msg::Image m;
    m.header.stamp = now();
    m.header.frame_id = "camera";
    m.width = static_cast<uint32_t>(image_width_);
    m.height = static_cast<uint32_t>(image_height_);
    m.encoding = "bgr8";
    m.is_bigendian = false;
    m.step = m.width * 3;
    m.data.resize(static_cast<std::size_t>(m.step) * m.height);
    cv::Mat img(image_height_, image_width_, CV_8UC3, m.data.data(), m.step);
    // Sky gradient, road, and a moving box so compression has real content.
    for (int y = 0; y < image_height_; ++y) {
      const auto shade = static_cast<uint8_t>(255 * y / image_height_);
      img.row(y).setTo(
        y < image_height_ / 2 ? cv::Scalar(255 - shade / 2, 200 - shade / 3, 150) :
        cv::Scalar(80, 80, 80));
    }
    const int box_x = static_cast<int>(std::fmod(elapsed() * 200.0, image_width_ - 200));
    cv::rectangle(
      img, cv::Rect(box_x, image_height_ / 2 - 100, 200, 120), cv::Scalar(30, 30, 200), cv::FILLED);
    cv::putText(
      img, "UrbanLoco HK simulator  t=" + std::to_string(elapsed()).substr(0, 6),
      cv::Point(40, 80), cv::FONT_HERSHEY_SIMPLEX, 2.0, cv::Scalar(255, 255, 255), 3);
    camera_pub_->publish(m);
  }

  std::mt19937 rng_;
  rclcpp::Time start_;
  int image_width_{2448};
  int image_height_{2048};
  int lidar_beams_{32};
  int lidar_columns_{1800};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr span_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_pub_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

}  // namespace mission_link::bridge

RCLCPP_COMPONENTS_REGISTER_NODE(mission_link::bridge::HkSensorSimulator)
