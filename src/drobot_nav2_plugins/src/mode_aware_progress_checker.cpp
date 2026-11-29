// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "drobot_nav2_plugins/mode_aware_progress_checker.hpp"

#include <memory>
#include <string>

#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace drobot_nav2_plugins
{

void ModeAwareProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error{"ModeAwareProgressChecker: 노드를 잠글 수 없다"};
  }
  name_ = plugin_name;
  logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".inner_plugin",
    rclcpp::ParameterValue(std::string("nav2_controller::SimpleProgressChecker")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".mode_topic", rclcpp::ParameterValue(std::string("/mode_state")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".mode_stale_timeout", rclcpp::ParameterValue(1.0));
  const std::string inner_type =
    node->get_parameter(plugin_name + ".inner_plugin").as_string();
  const std::string topic = node->get_parameter(plugin_name + ".mode_topic").as_string();
  const double stale = node->get_parameter(plugin_name + ".mode_stale_timeout").as_double();

  loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::ProgressChecker>>(
    "nav2_core", "nav2_core::ProgressChecker");
  inner_ = loader_->createSharedInstance(inner_type);
  inner_->initialize(parent, plugin_name);
  watcher_ = std::make_unique<FlightModeWatcher>(node, topic, stale);

  RCLCPP_INFO(
    logger_, "ModeAwareProgressChecker '%s': 안쪽 %s, 비행 중엔 진전 검사를 쉰다",
    plugin_name.c_str(), inner_type.c_str());
}

bool ModeAwareProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  if (watcher_->holding()) {
    was_holding_ = true;
    inner_->reset();
    return true;
  }
  if (was_holding_) {
    // 착륙한 자리부터 다시 잰다 — 비행 시간이 허용치에 섞이지 않게
    was_holding_ = false;
    inner_->reset();
  }
  return inner_->check(current_pose);
}

void ModeAwareProgressChecker::reset() {inner_->reset();}

}  // namespace drobot_nav2_plugins

PLUGINLIB_EXPORT_CLASS(drobot_nav2_plugins::ModeAwareProgressChecker, nav2_core::ProgressChecker)
