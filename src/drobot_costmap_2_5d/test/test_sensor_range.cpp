// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// 카메라 점의 유효 거리 (withinSensorRange) — 먼 바닥의 높이 오차가 통로를 닫던 것 (2026-12-01).

#include <gtest/gtest.h>

#include "drobot_costmap_2_5d/elevation_layer.hpp"

using drobot_costmap_2_5d::withinSensorRange;

TEST(SensorRange, KeepsNearDropsFar)
{
  EXPECT_TRUE(withinSensorRange(3.0, 0.5, -0.4, 4.0)) << "3 m 앞 바닥";
  EXPECT_FALSE(withinSensorRange(7.0, 1.0, -0.4, 4.0)) << "7 m 앞 바닥 — 높이 오차 4~6 cm 구간";
  EXPECT_TRUE(withinSensorRange(4.0, 0.0, 0.0, 4.0)) << "경계는 넣는다";
}

TEST(SensorRange, ZeroMeansNoLimit)
{
  EXPECT_TRUE(withinSensorRange(50.0, 0.0, 0.0, 0.0));
}
