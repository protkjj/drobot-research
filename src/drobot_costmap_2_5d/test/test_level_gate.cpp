// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// 턱을 넘을 때의 두 규칙 — ElevationLayer 가 (1) 몸체가 기울어 있는 동안의 센서 점을 버리고
// (2) 짧은 턱을 경사로 읽지 않는다.
//
// 2026-11-30: 2 cm 문턱을 넘는 동안 몸체가 ±4.9° 기울었고, TF(EKF two_d_mode)에는 기울기가
// 없어 카메라 점이 앞쪽 바닥을 -0.19 ~ +0.17 m 로 옮겼다. 그 칸들이 지역 지도에서 막혀 로봇이
// 턱을 넘자마자 30 s 씩 섰다. 그리고 3x3 평면 경사가 수직 턱 h 를 atan(h / 0.1 m) 로 읽어,
// 한계가 5 cm 인 단차를 2.7 cm 부터 막고 있었다.

#include <gtest/gtest.h>

#include <cmath>

#include "drobot_costmap_2_5d/elevation_layer.hpp"

using drobot_costmap_2_5d::kStepEps;
using drobot_costmap_2_5d::slopeBlocks;
using drobot_costmap_2_5d::TiltHistory;
using drobot_costmap_2_5d::tiltFromQuaternion;

namespace
{
constexpr double kDeg = M_PI / 180.0;

struct Quat {double x, y, z, w;};

// 롤 · 피치 · 요 (rad, ZYX) -> 쿼터니언
Quat fromRpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  return {sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy};
}

double tiltOf(double roll, double pitch, double yaw)
{
  const Quat q = fromRpy(roll, pitch, yaw);
  return tiltFromQuaternion(q.x, q.y, q.z, q.w);
}
}  // namespace

// ---------------------------------------------------------------------------
// 기울기
// ---------------------------------------------------------------------------
TEST(Tilt, LevelIsZeroWhateverTheYaw)
{
  EXPECT_NEAR(tiltOf(0.0, 0.0, 0.0), 0.0, 1e-9);
  EXPECT_NEAR(tiltOf(0.0, 0.0, 2.1), 0.0, 1e-9);
  EXPECT_NEAR(tiltOf(0.0, 0.0, -3.0), 0.0, 1e-9);
}

TEST(Tilt, PitchAndRollBothCount)
{
  // 문턱 위의 몸체: 앞바퀴가 올라서면 -4.9°, 뒷바퀴가 올라서면 +4.9°
  EXPECT_NEAR(tiltOf(0.0, -4.9 * kDeg, 0.0), 4.9 * kDeg, 1e-9);
  EXPECT_NEAR(tiltOf(0.0, 4.9 * kDeg, 1.57), 4.9 * kDeg, 1e-9);
  // 비스듬히 넘으면 한쪽 바퀴만 올라선다 — 롤
  EXPECT_NEAR(tiltOf(3.0 * kDeg, 0.0, 0.7), 3.0 * kDeg, 1e-9);
  // 둘 다 있으면 어느 한쪽보다 크다
  EXPECT_GT(tiltOf(3.0 * kDeg, 4.0 * kDeg, 0.0), 4.0 * kDeg);
}

TEST(Tilt, UnnormalizedQuaternionIsAccepted)
{
  const Quat q = fromRpy(0.0, 5.0 * kDeg, 0.3);
  EXPECT_NEAR(tiltFromQuaternion(2 * q.x, 2 * q.y, 2 * q.z, 2 * q.w), 5.0 * kDeg, 1e-9);
  // 채워지지 않은 자세(0, 0, 0, 0)는 기울지 않은 것으로 본다 — 막지 않는다
  EXPECT_EQ(tiltFromQuaternion(0.0, 0.0, 0.0, 0.0), 0.0);
}

// ---------------------------------------------------------------------------
// 기울기 기록
// ---------------------------------------------------------------------------
TEST(TiltHistory, EmptyWindowIsNegative)
{
  TiltHistory h;
  EXPECT_LT(h.maxAround(10.0, 0.15), 0.0);
  h.add(10.0, 0.01);
  EXPECT_LT(h.maxAround(11.0, 0.15), 0.0);     // 그 시각 둘레에는 표본이 없다
  EXPECT_NEAR(h.maxAround(10.1, 0.15), 0.01, 1e-12);
}

TEST(TiltHistory, WorstInWindowOnly)
{
  TiltHistory h;
  for (int k = 0; k < 100; ++k) {
    const double t = 50.0 + 0.02 * k;                       // 50 Hz, 50.0 ~ 51.98
    h.add(t, (t >= 50.35 && t <= 50.80) ? 4.9 * kDeg : 0.1 * kDeg);
  }
  // 기울기 시작(50.35) 0.2 s 전에 찍은 장 — 수평
  EXPECT_NEAR(h.maxAround(50.15, 0.15), 0.1 * kDeg, 1e-9);
  // 0.1 s 전에 찍은 장 — 구간이 기운 표본에 닿는다
  EXPECT_NEAR(h.maxAround(50.25, 0.15), 4.9 * kDeg, 1e-9);
  // 기운 동안
  EXPECT_NEAR(h.maxAround(50.60, 0.15), 4.9 * kDeg, 1e-9);
  // 끝난 지 0.2 s 뒤
  EXPECT_NEAR(h.maxAround(51.00, 0.15), 0.1 * kDeg, 1e-9);
}

TEST(TiltHistory, OldSamplesAreDropped)
{
  TiltHistory h;
  h.add(1.0, 0.5);
  for (int k = 1; k <= 400; ++k) {
    h.add(1.0 + 0.02 * k, 0.0);                             // 9.0 s 까지
  }
  EXPECT_LE(h.size(), static_cast<size_t>(TiltHistory::kKeepSec / 0.02) + 2);
  EXPECT_LT(h.maxAround(1.0, 0.15), 0.0);                   // 버려졌다
  EXPECT_NEAR(h.maxAround(8.9, 0.15), 0.0, 1e-12);
}

TEST(TiltHistory, TimeJumpBackStartsOver)
{
  // 시뮬을 다시 띄우면 시각이 0 근처로 돌아간다 — 지난 실행의 표본이 섞이면 안 된다
  TiltHistory h;
  h.add(100.0, 0.3);
  h.add(100.02, 0.3);
  h.add(5.0, 0.0);
  EXPECT_EQ(h.size(), 1u);
  EXPECT_NEAR(h.maxAround(5.0, 0.15), 0.0, 1e-12);
  // 조금 뒤바뀐 표본은 버린다 (순서 유지)
  h.add(4.99, 0.9);
  EXPECT_EQ(h.size(), 1u);
}

// ---------------------------------------------------------------------------
// 경사 규칙 — 짧은 턱은 경사가 아니다
// ---------------------------------------------------------------------------
namespace
{
constexpr double kMaxSlope = 15.0;
constexpr double kMaxStep = 0.05;
// 수직 턱 h 옆 칸의 3x3 평면 경사 (5 cm 격자)
double stepSlopeDeg(double h) {return std::atan(h / (2 * 0.05)) / kDeg;}
}  // namespace

TEST(SlopeBlocks, GentleSlopeNeverBlocks)
{
  EXPECT_FALSE(slopeBlocks(10.0, 0.30, kMaxSlope, kMaxStep));
  EXPECT_FALSE(slopeBlocks(15.0, 0.30, kMaxSlope, kMaxStep));
}

TEST(SlopeBlocks, LowSillIsNotASlope)
{
  // 4 cm 턱: 3x3 경사 21.8° 지만 둘레의 오름은 4 cm 뿐이다
  EXPECT_GT(stepSlopeDeg(0.04), kMaxSlope);
  EXPECT_FALSE(slopeBlocks(stepSlopeDeg(0.04), 0.04, kMaxSlope, kMaxStep));
  // 한계와 같은 5 cm — 높이는 float 로 쌓여 0.05 보다 조금 크게 나온다
  const double rise = static_cast<double>(0.05f - 0.0f);
  EXPECT_GT(rise, 0.05);
  EXPECT_FALSE(slopeBlocks(stepSlopeDeg(0.05), rise, kMaxSlope, kMaxStep));
}

TEST(SlopeBlocks, HigherSillStillBlocks)
{
  EXPECT_TRUE(slopeBlocks(stepSlopeDeg(0.06), 0.06, kMaxSlope, kMaxStep));
  EXPECT_TRUE(slopeBlocks(stepSlopeDeg(0.10), 0.10, kMaxSlope, kMaxStep));
}

TEST(SlopeBlocks, SustainedSlopeStillBlocks)
{
  // 한계보다 가파른 경사가 이어지면 오름이 한계를 넘는다 — 0.2 m 만 이어져도 그렇다
  // (step_span 0.25 m 면 둘레 0.5 m 를 본다)
  for (double deg : {15.5, 20.0, 30.0}) {
    const double rise = 0.2 * std::tan(deg * kDeg);
    EXPECT_GT(rise, kMaxStep + kStepEps) << deg;
    EXPECT_TRUE(slopeBlocks(deg, rise, kMaxSlope, kMaxStep)) << deg;
  }
}

TEST(SlopeBlocks, OffKeepsTheOldRule)
{
  // step_span 을 끄면(오름을 재지 않으면) 경사만 본다 — 4 cm 턱도 막힌다
  EXPECT_TRUE(slopeBlocks(stepSlopeDeg(0.04), -1.0, kMaxSlope, kMaxStep));
  EXPECT_FALSE(slopeBlocks(stepSlopeDeg(0.02), -1.0, kMaxSlope, kMaxStep));
}

// 몸체 높이 기록 — 단 위에 선 몸체의 높이를 센서 점에 보탠다 (HeightHistory 주석, 2026-12-07)
TEST(HeightHistory, NearestWithinGap)
{
  drobot_costmap_2_5d::HeightHistory h;
  double z = -1.0;
  EXPECT_FALSE(h.nearest(1.0, 0.2, &z));                    // 기록 없음
  h.add(1.00, 0.000);
  h.add(1.02, 0.050);
  h.add(1.04, 0.101);
  EXPECT_TRUE(h.nearest(1.035, 0.2, &z));
  EXPECT_NEAR(z, 0.101, 1e-12);                             // 가장 가까운 표본
  EXPECT_TRUE(h.nearest(1.011, 0.2, &z));
  EXPECT_NEAR(z, 0.050, 1e-12);
  EXPECT_FALSE(h.nearest(1.50, 0.2, &z));                   // 0.46 s 떨어짐 — 쓰지 않는다
}

TEST(HeightHistory, TimeJumpBackStartsOver)
{
  drobot_costmap_2_5d::HeightHistory h;
  h.add(100.0, 0.10);
  h.add(5.0, 0.0);
  EXPECT_EQ(h.size(), 1u);
  double z = -1.0;
  EXPECT_TRUE(h.nearest(5.0, 0.2, &z));
  EXPECT_NEAR(z, 0.0, 1e-12);
}
