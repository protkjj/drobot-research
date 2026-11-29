// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef DROBOT_NAV2_PLUGINS__MODE_AWARE_CONTROLLER_HPP_
#define DROBOT_NAV2_PLUGINS__MODE_AWARE_CONTROLLER_HPP_

#include <memory>
#include <string>

#include <nav2_core/controller.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "drobot_nav2_plugins/flight_mode.hpp"

namespace drobot_nav2_plugins
{

/// 비행 구간에는 0 속도를 내고, 지상에서는 inner_plugin 컨트롤러에 그대로 맡긴다.
///
/// 파라미터 (<name> = controller_server 의 플러그인 이름, 예: FollowPath)
///   <name>.plugin              "drobot_nav2_plugins::ModeAwareController"
///   <name>.inner_plugin        실제 컨트롤러 (기본 RotationShimController)
///   <name>.mode_topic          기본 "/mode_state"
///   <name>.mode_stale_timeout  기본 1.0 s
/// 안쪽 컨트롤러는 같은 <name> 으로 configure 하므로 기존 <name>.* 파라미터를 그대로 읽는다.
///
/// 비행 중에 DWB 를 부르지 않는 이유: 상자 위(지역 지도 254)에 떠 있는 로봇에게 '갈 수 있는
/// 궤적이 없다' 를 내고, controller_server 가 그걸 실패로 BT 에 넘겨 복구가 돌았다.
class ModeAwareController : public nav2_core::Controller
{
public:
  ModeAwareController() = default;
  ~ModeAwareController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  bool cancel() override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("ModeAwareController")};
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  nav2_core::Controller::Ptr inner_;
  std::unique_ptr<FlightModeWatcher> watcher_;
  bool was_holding_ = false;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav_msgs::msg::Path last_plan_;   ///< 착륙 뒤 잘라서 다시 넘기려고 보관

  /// 지상 복귀 때 경로를 로봇 위치에서 잘라 안쪽 컨트롤러에 다시 넘긴다 (closestGroundIndex).
  void trimPlanToRobot(const geometry_msgs::msg::PoseStamped & pose);
};

}  // namespace drobot_nav2_plugins

#endif  // DROBOT_NAV2_PLUGINS__MODE_AWARE_CONTROLLER_HPP_
