// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef DROBOT_NAV2_PLUGINS__MODE_AWARE_PROGRESS_CHECKER_HPP_
#define DROBOT_NAV2_PLUGINS__MODE_AWARE_PROGRESS_CHECKER_HPP_

#include <memory>
#include <string>

#include <nav2_core/progress_checker.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include "drobot_nav2_plugins/flight_mode.hpp"

namespace drobot_nav2_plugins
{

/// 비행 구간에는 '진전 있음' 으로 보고 안쪽 검사의 기준을 계속 초기화한다.
/// 지상으로 돌아오면 그 자리부터 다시 잰다.
///
/// 파라미터 (<name> = progress checker 플러그인 이름)
///   <name>.plugin              "drobot_nav2_plugins::ModeAwareProgressChecker"
///   <name>.inner_plugin        기본 "nav2_controller::SimpleProgressChecker"
///   <name>.mode_topic          기본 "/mode_state"
///   <name>.mode_stale_timeout  기본 1.0 s
///
/// 비행 한 번이 변신 포함 약 30 s 라 movement_time_allowance(30 s)와 맞닿아 있었다.
/// 허용치를 더 늘리면 지상에서 진짜로 막혔을 때 알아채는 것도 그만큼 늦어진다.
class ModeAwareProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

private:
  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("ModeAwareProgressChecker")};
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::ProgressChecker>> loader_;
  nav2_core::ProgressChecker::Ptr inner_;
  std::unique_ptr<FlightModeWatcher> watcher_;
  bool was_holding_ = false;
};

}  // namespace drobot_nav2_plugins

#endif  // DROBOT_NAV2_PLUGINS__MODE_AWARE_PROGRESS_CHECKER_HPP_
