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
