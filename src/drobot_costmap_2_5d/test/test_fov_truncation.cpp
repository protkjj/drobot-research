// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// '카메라가 잰 높이가 시야에서 잘렸나' 판정 — LiDAR 가 맞은 높은 칸을 벽(254)으로 둘지 정한다.
//
// 2026-11-29 hard_corridor: 0.75 m 상자의 앞면 칸이 문 폭 전체에 걸쳐 254 가 되어 비행으로도
// 못 넘는 벽 한 줄이 생겼다. 그 높이는 prior map 의 정답이었고, 카메라로도 윗면이 보였다.

#include <gtest/gtest.h>

#include <cmath>

#include "drobot_costmap_2_5d/elevation_layer.hpp"

using drobot_costmap_2_5d::fovTopZ;
using drobot_costmap_2_5d::heightMayBeTruncated;

namespace
{
constexpr double kConfident = 0.6;
constexpr double kMargin = 0.10;
const double kTanHalf = std::tan(46.8 * M_PI / 360.0);   // gz rgbd 640x480, hfov 1.047
constexpr double kCamZ = 0.46;                           // 카메라 전역 높이 (로버 자세)
}  // namespace

TEST(FovTopZ, LevelCameraSeesHigherFartherAway)
{
  // 수평 카메라 (회전 없음): 셋째 행 = (0, 0, 1)
  const double near = fovTopZ(0, 0, 1, kCamZ, 0.5, 0.0, kTanHalf);
  const double far = fovTopZ(0, 0, 1, kCamZ, 1.2, 0.0, kTanHalf);
  EXPECT_NEAR(near, kCamZ + 0.5 * kTanHalf, 1e-9);
  EXPECT_GT(far, 0.95) << "1.2 m 밖에서는 0.95 m 위까지 보인다";
  EXPECT_LT(near, 0.75) << "0.5 m 앞에서는 0.75 m 상자 윗면이 화면 밖이다";
}

TEST(FovTopZ, PitchedDownCameraSeesLower)
{
  // 10° 아래로 숙인 카메라: 전방축의 z = -sin, 위쪽축의 z = cos
  const double p = 10.0 * M_PI / 180.0;
  const double level = fovTopZ(0, 0, 1, kCamZ, 1.2, 0.0, kTanHalf);
  const double pitched = fovTopZ(-std::sin(p), 0, std::cos(p), kCamZ, 1.2, 0.0, kTanHalf);
  EXPECT_LT(pitched, level);
}

TEST(HeightMayBeTruncated, BoxFaceSeenWithTopInView)
{
  // 1.2 m 밖에서 본 0.75 m 상자 앞면 — 윗면이 화면 안이었으므로 잘리지 않았다
  const double top = fovTopZ(0, 0, 1, kCamZ, 1.2, 0.0, kTanHalf);
  EXPECT_FALSE(heightMayBeTruncated(0.75, true, false, top, kConfident, kMargin));
}

TEST(HeightMayBeTruncated, TallWallStaysBlocked)
{
  // 3 m 벽을 1.2 m 앞에서: 잰 높이는 시야 끝(~0.97 m)에 걸린다 → 잘렸다고 본다
  const double top = fovTopZ(0, 0, 1, kCamZ, 1.2, 0.0, kTanHalf);
  EXPECT_TRUE(heightMayBeTruncated(top - 0.02, true, false, top, kConfident, kMargin));
}

TEST(HeightMayBeTruncated, OnlySeenUpCloseStaysBlocked)
{
  // 0.5 m 앞에서만 봤고 그때 시야 끝이 ~0.68 m — 0.65 m 로 잰 것은 잘렸을 수 있다
  const double top = fovTopZ(0, 0, 1, kCamZ, 0.5, 0.0, kTanHalf);
  EXPECT_TRUE(heightMayBeTruncated(0.65, true, false, top, kConfident, kMargin));
}

TEST(HeightMayBeTruncated, PriorMapHeightIsTrusted)
{
  // prior map 의 정답 높이 — 카메라가 한 번도 안 봤어도(fov_top 없음) 믿는다
  EXPECT_FALSE(heightMayBeTruncated(0.75, true, true, -1.0e9, kConfident, kMargin));
}

TEST(HeightMayBeTruncated, OldRuleWhenFovUnknown)
{
  // fov 기록이 없으면(camera_vertical_fov 0) 예전 규칙 그대로
  EXPECT_TRUE(heightMayBeTruncated(0.75, true, false, -1.0e9, kConfident, kMargin));
  EXPECT_FALSE(heightMayBeTruncated(0.75, false, false, -1.0e9, kConfident, kMargin))
    << "LiDAR 가 안 맞았으면 상관없다";
  EXPECT_FALSE(heightMayBeTruncated(0.55, true, false, -1.0e9, kConfident, kMargin))
    << "확신 구간 아래는 상관없다";
}
