// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// 칸 경계에 놓인 면을 찍은 LiDAR 점이 바닥 쪽 칸에 떨어지지 않게 거리를 민다 (scan_range_bias.hpp).

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "drobot_costmap_2_5d/scan_range_bias.hpp"

using drobot_costmap_2_5d::biasRanges;

TEST(ScanRangeBias, BoundaryFaceLandsOnObstacleSide)
{
  // 면이 x = 13.00 (0.05 m 칸 경계), 센서가 x = 11.53 에서 정면으로 본다.
  // 시뮬 LiDAR 는 거리를 0.01 m 로 반올림 — 참 거리 1.47 m 근처에서 ±5 mm.
  const double sensor_x = 11.53, face = 13.00, res = 0.05;
  int floor_side_before = 0, floor_side_after = 0;
  for (int k = -5; k <= 5; ++k) {
    std::vector<float> r{static_cast<float>(face - sensor_x + k * 0.001)};
    r[0] = std::round(r[0] / 0.01f) * 0.01f;
    const auto cell = [&](float range) {return std::floor((sensor_x + range) / res);};
    if (cell(r[0]) < face / res) {++floor_side_before;}
    biasRanges(r, 0.01f, 0.5f, 20.0f);
    if (cell(r[0]) < face / res) {++floor_side_after;}
  }
  EXPECT_GT(floor_side_before, 0) << "고치기 전에는 바닥 쪽 칸에 떨어지는 점이 있다";
  EXPECT_EQ(floor_side_after, 0) << "민 뒤에는 모두 장애물 쪽 칸";
}

TEST(ScanRangeBias, KeepsNoHitAndOutOfRange)
{
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> r{inf, std::nanf(""), 0.3f, 25.0f, 19.995f, 2.0f};
  biasRanges(r, 0.01f, 0.5f, 20.0f);
  EXPECT_TRUE(std::isinf(r[0]));
  EXPECT_TRUE(std::isnan(r[1]));
  EXPECT_FLOAT_EQ(r[2], 0.3f) << "최소 거리 안은 그대로";
  EXPECT_FLOAT_EQ(r[3], 25.0f) << "최대 거리 밖은 그대로";
  EXPECT_FLOAT_EQ(r[4], 20.0f) << "최대 거리를 넘지 않는다";
  EXPECT_FLOAT_EQ(r[5], 2.01f);
}

TEST(ScanRangeBias, ZeroBiasIsIdentity)
{
  std::vector<float> r{1.0f, 2.5f};
  biasRanges(r, 0.0f, 0.5f, 20.0f);
  EXPECT_FLOAT_EQ(r[0], 1.0f);
  EXPECT_FLOAT_EQ(r[1], 2.5f);
}
