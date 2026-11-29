// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef DROBOT_NAV2_PLUGINS__FLIGHT_MODE_HPP_
#define DROBOT_NAV2_PLUGINS__FLIGHT_MODE_HPP_

#include <chrono>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>

namespace drobot_nav2_plugins
{

/// mode_manager 의 상태(/mode_state)가 '지상 컨트롤러를 멈춰 둘' 상태인가.
/// STOPPING·TAKING_OFF·FLYING·LANDING 이면 true. GROUND·빈 문자열·모르는 값은 false.
bool isHoldState(const std::string & state);

/// 경로에서 (x, y) 에 가장 가까운 지상 점(z == 0)의 인덱스. 지상 점이 없으면 0.
///
/// 착륙해 지상으로 돌아올 때 쓴다. 비행 중에는 플래너가 '비행 전 경로' 를 그대로 주므로,
/// 착륙 뒤 컨트롤러는 그 경로의 시작(벽 건너편 이륙 전 자리)을 보고 제자리에서 돌았다
/// (2026-11-29 hard_corridor, 반시계 약 305°). 착륙한 자리부터 따라가게 앞을 잘라낸다.
size_t closestGroundIndex(const nav_msgs::msg::Path & path, double x, double y);

/// /mode_state 를 구독해 지금 비행 구간인지 알려 준다.
///
/// 왜 필요한가 — 2026-11-29 시뮬
///   Nav2 컨트롤러·진전 검사·BT 는 로봇이 날고 있는 줄 모른다. 비행 한 번(변신 포함
///   약 30 s) 동안 DWB 는 'No valid trajectories' 로, 진전 검사는 '움직임 없음' 으로
///   실패를 내고 BT 가 후진·회전 복구를 돌렸다. 복구 횟수를 다 쓰면 목표를 포기한다.
///
/// mode_manager 는 /odom 을 받을 때마다(약 50 Hz) 상태를 낸다. stale_s 동안 새 상태가
/// 없으면 멈춰 두지 않는다 — mode_manager 가 죽었거나 안 떠 있으면 평소대로 달린다.
class FlightModeWatcher
{
public:
  using Clock = std::chrono::steady_clock;

  /// node 가 nullptr 이면 구독하지 않는다 (테스트에서 inject 로 상태를 넣는다).
  FlightModeWatcher(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & topic, double stale_s);

  /// 지금 멈춰 둘 상태인가.
  bool holding() const {return holdingAt(Clock::now());}
  bool holdingAt(Clock::time_point now) const;

  /// 마지막으로 받은 상태 (로그용).
  std::string state() const;

  /// 상태를 직접 넣는다 (구독 콜백과 테스트가 쓴다).
  void inject(const std::string & state, Clock::time_point stamp);

private:
  mutable std::mutex mutex_;
  std::string state_;
  Clock::time_point stamp_{};
  bool have_ = false;
  double stale_s_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

}  // namespace drobot_nav2_plugins

#endif  // DROBOT_NAV2_PLUGINS__FLIGHT_MODE_HPP_
