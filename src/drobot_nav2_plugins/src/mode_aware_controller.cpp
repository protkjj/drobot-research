// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "drobot_nav2_plugins/mode_aware_controller.hpp"

#include <memory>
#include <string>

#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace drobot_nav2_plugins
{

void ModeAwareController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error{"ModeAwareController: 노드를 잠글 수 없다"};
  }
  name_ = name;
  logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".inner_plugin",
    rclcpp::ParameterValue(std::string("nav2_rotation_shim_controller::RotationShimController")));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".mode_topic", rclcpp::ParameterValue(std::string("/mode_state")));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".mode_stale_timeout", rclcpp::ParameterValue(1.0));
  const std::string inner_type = node->get_parameter(name + ".inner_plugin").as_string();
  const std::string topic = node->get_parameter(name + ".mode_topic").as_string();
  const double stale = node->get_parameter(name + ".mode_stale_timeout").as_double();

  loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
    "nav2_core", "nav2_core::Controller");
  inner_ = loader_->createSharedInstance(inner_type);
  // 같은 이름으로 configure — 기존 <name>.* 파라미터(primary_controller 등)를 그대로 쓴다
  inner_->configure(parent, name, tf, costmap_ros);
  watcher_ = std::make_unique<FlightModeWatcher>(node, topic, stale);

  RCLCPP_INFO(
    logger_, "ModeAwareController '%s': 안쪽 %s, 비행 중(%s 가 TAKING_OFF·FLYING·LANDING)엔 0 속도",
    name.c_str(), inner_type.c_str(), topic.c_str());
}

void ModeAwareController::cleanup() {inner_->cleanup();}
void ModeAwareController::activate() {inner_->activate();}
void ModeAwareController::deactivate() {inner_->deactivate();}
void ModeAwareController::setPlan(const nav_msgs::msg::Path & path) {inner_->setPlan(path);}
bool ModeAwareController::cancel() {return inner_->cancel();}
void ModeAwareController::reset() {inner_->reset();}

void ModeAwareController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  inner_->setSpeedLimit(speed_limit, percentage);
}

geometry_msgs::msg::TwistStamped ModeAwareController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  if (watcher_->holding()) {
    if (!was_holding_) {
      RCLCPP_INFO(
        logger_, "ModeAwareController '%s': 비행 구간 (%s) — 지상 컨트롤러를 멈춘다",
        name_.c_str(), watcher_->state().c_str());
      was_holding_ = true;
    }
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = pose.header;
    return cmd;
  }
  if (was_holding_) {
    const std::string st = watcher_->state();
    if (isHoldState(st)) {
      // 비행 상태인데 멈춤이 풀렸다 = 1 s 넘게 새 상태가 안 왔다
      RCLCPP_WARN(
        logger_, "ModeAwareController '%s': /mode_state 가 끊겼다 (마지막 %s) — 경로 추종 재개",
        name_.c_str(), st.c_str());
    } else {
      RCLCPP_INFO(
        logger_, "ModeAwareController '%s': 지상 복귀 (%s) — 경로 추종 재개",
        name_.c_str(), st.c_str());
    }
    was_holding_ = false;
    inner_->reset();   // 비행 전 상태(회전 중이던 것 등)를 들고 오지 않는다
  }
  return inner_->computeVelocityCommands(pose, velocity, goal_checker);
}

}  // namespace drobot_nav2_plugins

PLUGINLIB_EXPORT_CLASS(drobot_nav2_plugins::ModeAwareController, nav2_core::Controller)
