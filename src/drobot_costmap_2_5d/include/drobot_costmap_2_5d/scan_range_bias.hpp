// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// costmap 에 넣는 LiDAR 거리를 장애물 안쪽으로 조금 민다.
//
// 왜 필요한가 — 2026-11-30 본실험 (documents/reports/본실험 결과.md 9-2 · 10-2)
//     벤치마크 맵의 장애물 면은 0.05 m 격자의 칸 경계에 정확히 놓여 있다 (x = 13.00 등).
//     시뮬 LiDAR 는 거리를 0.01 m 단위로 반올림하므로 그 면을 찍은 점은 면 앞뒤 ±5 mm 에
//     흩어지고, 절반쯤이 바닥 쪽 칸에 떨어져 LETHAL 이 된다 (장벽 앞 58 줄 중 30 칸).
//       - 지역 지도에서는 벽이 바닥 쪽으로 한 칸 두꺼워진다. 전역 지도에 센서를 끈
//         본실험에서는 계획에만 그 두께가 없어 컨트롤러가 모서리를 못 돌았고,
//         계획 여유를 0.30 -> 0.40 m 로 올려 맞췄다.
//       - 전역 지도에 센서를 켜면 바닥 칸의 LETHAL 이 비행을 막았다
//         (scn_loop 첫 계획 20 회 중 19 회 우회).
//     거리를 반올림 폭만큼 늘리면 점이 늘 면 너머(장애물 쪽 칸)에 떨어진다.
//     장애물이 멀어 보이는 양은 최대 bias + 반올림 폭 / 2 (1.5 cm) —
//     지금 생기는 한 칸(5 cm) 두께보다 작다.
//
// 원본 /scan 은 SLAM 등이 그대로 쓰고, costmap 만 민 스캔을 읽는다 (scan_range_bias 노드).

#ifndef DROBOT_COSTMAP_2_5D__SCAN_RANGE_BIAS_HPP_
#define DROBOT_COSTMAP_2_5D__SCAN_RANGE_BIAS_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

namespace drobot_costmap_2_5d
{

/// [range_min, range_max] 안의 유한한 거리에 bias 를 더한다 (range_max 를 넘지 않게).
/// 범위 밖 · inf · NaN 은 그대로 둔다 — '아무것도 안 맞았다' 는 뜻을 바꾸지 않는다.
inline void biasRanges(std::vector<float> & ranges, float bias, float range_min, float range_max)
{
  for (auto & r : ranges) {
    if (!std::isfinite(r) || r < range_min || r > range_max) {continue;}
    r = std::min(r + bias, range_max);
  }
}

}  // namespace drobot_costmap_2_5d

#endif  // DROBOT_COSTMAP_2_5D__SCAN_RANGE_BIAS_HPP_
