// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "drobot_nav2_plugins/flight_mode.hpp"

#include <cmath>
#include <limits>
#include <string>

namespace drobot_nav2_plugins
{

bool isHoldState(const std::string & state)
{
  // switch_tracker.py 의 상태 이름과 같다. STOPPING 은 이륙점에 닿아 서는 중 —
  // 여기서 0 속도를 내야 로봇이 선다 (예전에는 달리면서 변신을 시작했다).
  return state == "STOPPING" || state == "TAKING_OFF" || state == "FLYING" ||
         state == "LANDING";
}

size_t closestGroundIndex(const nav_msgs::msg::Path & path, double x, double y)
{
  size_t best = 0;
  double best_d = std::numeric_limits<double>::infinity();
  for (size_t k = 0; k < path.poses.size(); ++k) {
    const auto & p = path.poses[k].pose.position;
    if (p.z > 1e-6) {continue;}   // 공중 점은 건너뛴다
    const double d = std::hypot(p.x - x, p.y - y);
    if (d < best_d) {
      best_d = d;
      best = k;
    }
  }
  return best;
}

FlightModeWatcher::FlightModeWatcher(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & topic, double stale_s)
: stale_s_(stale_s)
{
  if (!node) {return;}
  sub_ = node->create_subscription<std_msgs::msg::String>(
    topic, rclcpp::QoS(10),
    [this](std_msgs::msg::String::ConstSharedPtr msg) {inject(msg->data, Clock::now());});
}

bool FlightModeWatcher::holdingAt(Clock::time_point now) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_ || !isHoldState(state_)) {return false;}
  const double age = std::chrono::duration<double>(now - stamp_).count();
  return age <= stale_s_;
}

std::string FlightModeWatcher::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void FlightModeWatcher::inject(const std::string & state, Clock::time_point stamp)
{
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = state;
  stamp_ = stamp;
  have_ = true;
}

}  // namespace drobot_nav2_plugins
