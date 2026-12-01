// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// /scan 의 거리를 장애물 안쪽으로 bias 만큼 밀어 /scan_costmap 으로 낸다.
// 이유는 scan_range_bias.hpp 주석.
//
// 파라미터
//     bias       (m, 기본 0.01) — 0 이면 그대로 넘긴다
//     in_topic   (기본 /scan)
//     out_topic  (기본 /scan_costmap)

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "drobot_costmap_2_5d/scan_range_bias.hpp"

namespace
{
class ScanRangeBias : public rclcpp::Node
{
public:
  ScanRangeBias()
  : Node("scan_range_bias")
  {
    bias_ = declare_parameter("bias", 0.01);
    const auto in = declare_parameter("in_topic", std::string("/scan"));
    const auto out = declare_parameter("out_topic", std::string("/scan_costmap"));
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      in, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::UniquePtr msg) {
        drobot_costmap_2_5d::biasRanges(
          msg->ranges, static_cast<float>(bias_), msg->range_min, msg->range_max);
        pub_->publish(std::move(msg));
      });
    RCLCPP_INFO(
      get_logger(), "LiDAR 거리 +%.3f m: %s -> %s (costmap 용 — 칸 경계 면을 바닥 칸에 안 찍게)",
      bias_, in.c_str(), out.c_str());
  }

private:
  double bias_ = 0.01;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanRangeBias>());
  rclcpp::shutdown();
  return 0;
}
