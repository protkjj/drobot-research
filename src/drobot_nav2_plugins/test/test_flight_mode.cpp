// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// 비행 구간 판정 — 지상 컨트롤러·진전 검사를 언제 멈춰 두나.

#include <gtest/gtest.h>

#include <chrono>

#include "drobot_nav2_plugins/flight_mode.hpp"

using drobot_nav2_plugins::closestGroundIndex;
using drobot_nav2_plugins::FlightModeWatcher;
using drobot_nav2_plugins::isHoldState;
using std::chrono::milliseconds;

TEST(FlightMode, HoldStates)
{
  EXPECT_TRUE(isHoldState("STOPPING"));
  EXPECT_TRUE(isHoldState("TAKING_OFF"));
  EXPECT_TRUE(isHoldState("FLYING"));
  EXPECT_TRUE(isHoldState("LANDING"));
  EXPECT_FALSE(isHoldState("GROUND"));
  EXPECT_FALSE(isHoldState(""));
  EXPECT_FALSE(isHoldState("flying")) << "대소문자까지 mode_manager 와 같아야 한다";
}

TEST(FlightMode, NoMessageMeansNoHold)
{
  // mode_manager 가 안 떠 있으면 평소대로 달린다
  FlightModeWatcher w(nullptr, "/mode_state", 1.0);
  EXPECT_FALSE(w.holding());
}

TEST(FlightMode, HoldWhileFreshFlightState)
{
  FlightModeWatcher w(nullptr, "/mode_state", 1.0);
  const auto t0 = FlightModeWatcher::Clock::now();
  w.inject("TAKING_OFF", t0);
  EXPECT_TRUE(w.holdingAt(t0 + milliseconds(500)));
  w.inject("GROUND", t0 + milliseconds(600));
  EXPECT_FALSE(w.holdingAt(t0 + milliseconds(700)));
}

TEST(FlightMode, StaleFlightStateIsIgnored)
{
  // mode_manager 가 비행 중에 죽으면 1 s 뒤부터는 멈춰 두지 않는다
  FlightModeWatcher w(nullptr, "/mode_state", 1.0);
  const auto t0 = FlightModeWatcher::Clock::now();
  w.inject("FLYING", t0);
  EXPECT_TRUE(w.holdingAt(t0 + milliseconds(900)));
  EXPECT_FALSE(w.holdingAt(t0 + milliseconds(1100)));
}


namespace
{
nav_msgs::msg::Path flightPath()
{
  // 지상 (1,8)->(4,8), 이륙, 공중 (4,8)->(6.5,9), 착륙, 지상 (6.5,9)->(9,9)
  nav_msgs::msg::Path p;
  auto add = [&p](double x, double y, double z) {
      geometry_msgs::msg::PoseStamped s;
      s.pose.position.x = x; s.pose.position.y = y; s.pose.position.z = z;
      p.poses.push_back(s);
    };
  for (int i = 0; i <= 30; ++i) {
    add(1.0 + 0.1 * i, 8.0, 0.0);
  }
  for (int i = 0; i <= 25; ++i) {
    add(4.0 + 0.1 * i, 8.0 + 0.04 * i, 1.5);
  }
  for (int i = 0; i <= 25; ++i) {
    add(6.5 + 0.1 * i, 9.0, 0.0);
  }
  return p;
}
}  // namespace

TEST(FlightMode, AfterLandingStartFromLandingSpot)
{
  // 착륙한 자리 (6.6, 9.0) — 가장 가까운 지상 점은 착륙 뒤 구간의 시작 부근
  const auto p = flightPath();
  const size_t k = closestGroundIndex(p, 6.6, 9.0);
  EXPECT_NEAR(p.poses[k].pose.position.x, 6.6, 1e-9);
  EXPECT_NEAR(p.poses[k].pose.position.z, 0.0, 1e-9);
}

TEST(FlightMode, AirPointsAreSkipped)
{
  // 공중 경로 바로 아래에 있어도 공중 점은 고르지 않는다
  const auto p = flightPath();
  const size_t k = closestGroundIndex(p, 5.0, 8.4);
  EXPECT_NEAR(p.poses[k].pose.position.z, 0.0, 1e-9);
}
