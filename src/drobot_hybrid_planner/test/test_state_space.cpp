// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.
//
// 상태공간 전이 테스트 — 특히 '비행으로 장애물을 넘을 수 있는가'.
//
// 왜 이 파일이 생겼나
// -------------------
// Python 벤치마크에서는 3D 비행 고도를 '비행 구간 내내 고정'으로 다룬다.
// C++ 은 그 이전 방식인 '지형 추종'(airZ = 지형높이 + flight_clearance)을 쓴다.
// 지형 추종은 상승각 제약과 충돌한다:
//
//     격자 0.05m, 최대상승각 45도 -> 한 스텝 최대 고도변화 0.050 m
//     0.60m 장애물 경계에서 필요한 고도변화        0.600 m  -> 거부
//
// 즉 장애물 경계에서 모든 공중 전이가 거부되어, 하이브리드 플래너가
// 어떤 장애물도 날아서 넘지 못한다. 이륙은 되지만 갈 곳이 없다.
//
// 수정: '비행 구간 고도 고정' 방식으로 바꿨다. 이륙할 때 고도를 정하고
// 그 구간 내내 유지한다. 아래 두 테스트가 그 회귀를 막는다:
//   FlightStepCanEnterObstacleAirspace  장애물 상공으로 진입할 수 있는가
//   ReachesAcrossFlyOverObstacle        반대편에 도달하는가

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <queue>
#include <set>
#include <tuple>
#include <vector>

#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "drobot_hybrid_planner/state_space.hpp"

using drobot_hybrid_planner::AIR;
using drobot_hybrid_planner::CostmapTerrainSource;
using drobot_hybrid_planner::EnergyModel;
using drobot_hybrid_planner::GROUND;
using drobot_hybrid_planner::LayerTerrainSource;
using drobot_hybrid_planner::Modal;
using drobot_hybrid_planner::ProblemSpec;
using drobot_hybrid_planner::State;
using drobot_hybrid_planner::TerrainSource;

namespace
{
// 맵 크기 — 장애물 한 줄을 사이에 두고 좌우로 나뉜다.
constexpr unsigned int kNx = 40;
constexpr unsigned int kNy = 20;
constexpr double kRes = 0.05;          // nav2_params_hybrid.yaml 과 같은 값

constexpr unsigned int kWallX = 20;    // 장애물이 있는 열
constexpr unsigned int kMidY = 10;

// elevation_params.yaml 의 cost 매핑.
// fly_over 등급 -> CostmapTerrainSource 가 h_flyover(0.60m)로 읽는다.
constexpr unsigned char kCostFree = 0;
constexpr unsigned char kCostFlyOver = 200;

// fly_over 등급의 대표 높이.
//   기본 0.60m — flight_clearance(0.8) 만으로도 최소여유(0.2)를 겨우 만족한다.
//   0.90m 는 0.8 로는 부족해서 더 높은 고도를 골라야만 넘을 수 있다.
//   두 경우를 모두 시험해야 '고도 선택'이 실제로 동작하는지 알 수 있다.
constexpr double kHDefault = 0.60;
constexpr double kHTall = 0.90;
}  // namespace


class StateSpaceTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("state_space_test");

    // EnergyModel::configure 는 declare_parameter_if_not_declared 로
    // 없는 파라미터에 기본값을 채운다. 그 기본값이 energy_params.yaml 과
    // 같으므로 여기서 따로 선언하지 않는다.
    model_.configure(node_, "energy_model");

    // 빈 맵에 세로 장애물 한 줄. 좌우를 완전히 가른다.
    costmap_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
      kNx, kNy, kRes, 0.0, 0.0, kCostFree);
    for (unsigned int my = 0; my < kNy; ++my) {
      costmap_->setCost(kWallX, my, kCostFlyOver);
    }

    setObstacleHeight(kHDefault);
  }

  /// fly_over 등급의 대표 높이를 바꾼다
  /// (플래너의 flyover_representative_height 파라미터에 해당).
  void setObstacleHeight(double h_flyover)
  {
    CostmapTerrainSource::Config cfg;
    cfg.h_flyover = h_flyover;
    terrain_ = std::make_shared<CostmapTerrainSource>(costmap_.get(), cfg);
  }

  /// modal 을 지정해 ProblemSpec 을 만든다.
  ProblemSpec makeSpec(Modal modal) const
  {
    ProblemSpec::Params p;
    p.flight_clearance = 0.8;
    p.ceiling_height = 2.5;
    p.modal = modal;
    return ProblemSpec(costmap_.get(), terrain_, &model_, p);
  }

  /// 이 셀 위를 날 수 있는 가장 낮은 level. 없으면 -1.
  static int lowestUsableLevel(const ProblemSpec & spec, unsigned int mx, unsigned int my)
  {
    for (size_t lv = 0; lv < spec.airLevels().size(); ++lv) {
      if (spec.airOkAt(mx, my, static_cast<uint8_t>(lv))) {return static_cast<int>(lv);}
    }
    return -1;
  }

  /// s 에서 한 스텝에 갈 수 있는 상태 중 target 이 있는가.
  static bool hasTransition(const ProblemSpec & spec, const State & s, const State & target)
  {
    std::vector<ProblemSpec::Edge> out;
    spec.neighbors(s, out);
    return std::any_of(
      out.begin(), out.end(),
      [&target](const ProblemSpec::Edge & e) {return e.next == target;});
  }

  /// start 에서 전이를 따라 도달 가능한 상태 전체 (BFS).
  ///
  /// 키에 level 이 반드시 들어가야 한다. 빠뜨리면 같은 셀의 다른 고도가
  /// 이미 방문한 것으로 처리되어, 가장 먼저 큐에 들어간 고도만 탐색된다.
  /// 실제로 그 실수 때문에 '낮은 고도로는 못 넘는 장애물' 테스트가
  /// 코드는 멀쩡한데 실패했다.
  using Key = std::tuple<unsigned int, unsigned int, uint8_t, uint8_t>;

  static Key keyOf(const State & s)
  {
    return std::make_tuple(s.mx, s.my, s.mode, s.level);
  }

  static std::set<Key> reachable(const ProblemSpec & spec, const State & start)
  {
    std::set<Key> seen;
    std::queue<State> q;
    seen.insert(keyOf(start));
    q.push(start);

    std::vector<ProblemSpec::Edge> out;
    while (!q.empty()) {
      const State cur = q.front();
      q.pop();
      spec.neighbors(cur, out);
      for (const auto & e : out) {
        if (seen.insert(keyOf(e.next)).second) {
          q.push(e.next);
        }
      }
    }
    return seen;
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  EnergyModel model_;
  std::unique_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  std::shared_ptr<TerrainSource> terrain_;
};


// ---------------------------------------------------------------------------
// 설정이 의도대로 됐는지 먼저 확인 — 아래 결함 테스트의 전제다
// ---------------------------------------------------------------------------
TEST_F(StateSpaceTest, ObstacleIsFlyableButNotDrivable)
{
  const ProblemSpec spec = makeSpec(Modal::Hybrid);

  // 지형 높이가 fly_over 등급(0.60m)으로 읽혀야 한다
  EXPECT_NEAR(spec.terrain(kWallX, kMidY), 0.60, 1e-9);
  EXPECT_NEAR(spec.terrain(kWallX - 1, kMidY), 0.0, 1e-9);

  // 로버는 못 지나간다 (0.60 > rover_traversable_max 0.15)
  EXPECT_FALSE(spec.groundOk(kWallX, kMidY));

  // 그런데 '그 위를 나는 것' 자체는 허용된다.
  //   z_max = 2.5 - 0.25(로봇높이) - 0.5(천장여유) = 1.75 m
  EXPECT_NEAR(spec.zMax(), 1.75, 1e-9);
  EXPECT_GE(lowestUsableLevel(spec, kWallX, kMidY), 0);
}

TEST_F(StateSpaceTest, AirLevelsComeFromTerrainHeights)
{
  // 맵에 있는 지형 높이는 0.0(평지)과 0.60(장애물) 두 가지.
  // 후보 고도는 그 위 flight_clearance(0.8) 만큼이다.
  const ProblemSpec spec = makeSpec(Modal::Hybrid);
  ASSERT_EQ(spec.airLevels().size(), 2u);
  EXPECT_NEAR(spec.airLevels()[0], 0.80, 1e-9);   // 0.00 + 0.8
  EXPECT_NEAR(spec.airLevels()[1], 1.40, 1e-9);   // 0.60 + 0.8

  // 후보가 오름차순이어야 level 인덱스 비교가 의미를 갖는다
  EXPECT_LT(spec.airLevels()[0], spec.airLevels()[1]);
}

TEST_F(StateSpaceTest, ModalGatesTakeoffAndClimb)
{
  const State ground{1, kMidY, GROUND};

  // 우회 — 이륙 불가, 등반 불가
  {
    const ProblemSpec spec = makeSpec(Modal::RoverDetour);
    EXPECT_FALSE(spec.allowFly());
    EXPECT_FALSE(spec.allowClimb());
    EXPECT_FALSE(hasTransition(spec, ground, State{1, kMidY, AIR, 0}));
    EXPECT_FALSE(spec.groundOk(kWallX, kMidY));
  }
  // 밟고넘기 — 이륙 불가, 0.60m 장애물은 지상으로 통과 가능
  {
    const ProblemSpec spec = makeSpec(Modal::RoverClimb);
    EXPECT_FALSE(spec.allowFly());
    EXPECT_TRUE(spec.allowClimb());
    EXPECT_NEAR(spec.roverHLimit(), 0.70, 1e-9);
    EXPECT_FALSE(hasTransition(spec, ground, State{1, kMidY, AIR, 0}));
    EXPECT_TRUE(spec.groundOk(kWallX, kMidY)) << "0.60m <= 0.70m 이므로 밟고 넘을 수 있어야 한다";
  }
  // 하이브리드 — 이륙 가능, 등반 불가
  {
    const ProblemSpec spec = makeSpec(Modal::Hybrid);
    EXPECT_TRUE(spec.allowFly());
    EXPECT_FALSE(spec.allowClimb());
    EXPECT_TRUE(hasTransition(spec, ground, State{1, kMidY, AIR, 0}));
    EXPECT_FALSE(spec.groundOk(kWallX, kMidY));
  }
}


// ---------------------------------------------------------------------------
// 드론 only (비교 대상, 2026-11-29) — 바퀴로 움직이지 않는다
// ---------------------------------------------------------------------------
TEST_F(StateSpaceTest, DroneOnlyNeverDrives)
{
  const ProblemSpec spec = makeSpec(Modal::DroneOnly);
  EXPECT_TRUE(spec.allowFly());
  EXPECT_FALSE(spec.allowDrive());
  EXPECT_FALSE(spec.allowClimb());

  // 지상 상태에서 나오는 전이는 제자리 이륙뿐이다 — 옆 칸으로 굴러가지 않는다
  std::vector<ProblemSpec::Edge> out;
  spec.neighbors(State{1, kMidY, GROUND, 0}, out);
  ASSERT_FALSE(out.empty()) << "이륙 전이가 있어야 한다";
  for (const auto & e : out) {
    EXPECT_EQ(e.next.mode, AIR);
    EXPECT_EQ(e.next.mx, 1u);
    EXPECT_EQ(e.next.my, kMidY);
    EXPECT_EQ(e.acc.n_takeoff, 1);
    EXPECT_NEAR(e.acc.dist_ground, 0.0, 1e-12);
  }

  // 다른 modal 은 그대로 주행한다 (대조)
  for (const Modal m : {Modal::RoverDetour, Modal::RoverClimb, Modal::Hybrid}) {
    const ProblemSpec other = makeSpec(m);
    EXPECT_TRUE(other.allowDrive());
    EXPECT_TRUE(hasTransition(other, State{1, kMidY, GROUND, 0}, State{2, kMidY, GROUND, 0}));
  }
}

TEST_F(StateSpaceTest, DroneOnlyFliesAcrossAndLands)
{
  const ProblemSpec spec = makeSpec(Modal::DroneOnly);
  const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});

  // 장애물 건너편의 '지상' 상태에 닿는다 = 날아 넘어 내려앉을 수 있다
  const bool landed_across = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) > kWallX && std::get<2>(k) == GROUND;});
  EXPECT_TRUE(landed_across);

  // 장애물 칸에는 내려앉지 않는다 (로버가 설 수 없는 칸)
  const bool landed_on_obstacle = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) == kWallX && std::get<2>(k) == GROUND;});
  EXPECT_FALSE(landed_on_obstacle);
}

// ---------------------------------------------------------------------------
// 장애물을 아는 하한 지도 (buildHeuristicMap, P-B11) — 최적성의 조건과 속도 이득의 근거
// ---------------------------------------------------------------------------
TEST_F(StateSpaceTest, HeuristicMapIsConsistentOnEveryEdge)
{
  // 닿는 모든 상태 · 모든 간선에서 h(s) <= c(s, s') + h(s') — 이게 깨지면 A* 가 최적해를 놓친다.
  // 지상 · 비행이 섞이는 하이브리드와 비행만 하는 드론 only 둘 다 (단가가 다르다).
  for (const Modal modal : {Modal::Hybrid, Modal::DroneOnly}) {
    ProblemSpec spec = makeSpec(modal);
    const State goal{kNx - 3, kMidY, GROUND, 0};
    spec.buildHeuristicMap(goal);
    ASSERT_TRUE(spec.hasHeuristicMap());
    EXPECT_NEAR(spec.heuristic(goal, goal), 0.0, 1e-9);

    std::vector<ProblemSpec::Edge> out;
    size_t checked = 0;
    for (const auto & k : reachable(spec, State{1, kMidY, GROUND, 0})) {
      const State s{std::get<0>(k), std::get<1>(k), std::get<2>(k), std::get<3>(k)};
      const double hs = spec.heuristic(s, goal);
      if (!std::isfinite(hs)) {continue;}
      spec.neighbors(s, out);
      for (const auto & e : out) {
        const double hn = spec.heuristic(e.next, goal);
        EXPECT_LE(hs, model_.cost(e.acc) + hn + 1e-6)
          << "간선 (" << s.mx << "," << s.my << "," << int(s.mode) << ") -> (" << e.next.mx << ","
          << e.next.my << "," << int(e.next.mode) << ")";
        ++checked;
      }
    }
    EXPECT_GT(checked, 1000u) << "검사한 간선이 너무 적다";
  }
}

TEST_F(StateSpaceTest, HeuristicMapKnowsWalls)
{
  // 넘을 수 없는 벽(LETHAL, 위쪽 두 칸만 열림)을 사이에 두면 옥타일보다 훨씬 커야 한다 —
  // 이 차이만큼 탐색이 벽 앞을 덜 펼친다.
  for (unsigned int my = 0; my + 2 < kNy; ++my) {
    costmap_->setCost(kWallX, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  for (unsigned int my = kNy - 2; my < kNy; ++my) {
    costmap_->setCost(kWallX, my, kCostFree);
                                                                                            }
  ProblemSpec spec = makeSpec(Modal::Hybrid);
  const State goal{kWallX + 5, 2, GROUND, 0};
  const State start{kWallX - 5, 2, GROUND, 0};
  const double octile = spec.heuristic(start, goal);   // 지도 없이
  spec.buildHeuristicMap(goal);
  const double mapped = spec.heuristic(start, goal);
  EXPECT_GT(mapped, 2.0 * octile) << "벽을 돌아 위쪽 틈으로 가는 길이 직선의 두 배를 넘는다";
  EXPECT_TRUE(std::isfinite(mapped));
}

TEST_F(StateSpaceTest, HeuristicMapChargesTakeoffWhereFlightIsUnavoidable)
{
  // 하이브리드: fly_over 벽이 좌우를 완전히 가른다 → 왼쪽 지상에서 목표까지는 반드시 날아야 한다.
  // 두 층 지도는 그 하한에 가장 싼 이착륙 비용을 넣는다 (한 층 지도는 0 으로 봤다).
  // 벽 오른쪽은 넣지 않는다.
  ProblemSpec spec = makeSpec(Modal::Hybrid);
  const State goal{kNx - 3, kMidY, GROUND, 0};
  spec.buildHeuristicMap(goal);
  double hop = std::numeric_limits<double>::infinity();
  double to = hop, land = hop;
  for (double z : spec.airLevels()) {
    to = std::min(to, model_.cost(model_.takeoff(z)));
    land = std::min(land, model_.cost(model_.landing(z)));
  }
  hop = to + land;
  EXPECT_GE(spec.heuristic(State{1, kMidY, GROUND, 0}, goal), 0.99 * hop)
    << "왼쪽: 이착륙이 하한에 있어야 한다";
  EXPECT_LT(spec.heuristic(State{kWallX + 2, kMidY, GROUND, 0}, goal), hop)
    << "오른쪽: 날 필요가 없다";
  // 공중 상태는 목표 칸에 내려앉아야 하므로 착륙 비용만큼은 남는다
  const int lv = lowestUsableLevel(spec, kNx - 3, kMidY);
  ASSERT_GE(lv, 0);
  EXPECT_GE(spec.heuristic(State{kNx - 3, kMidY, AIR, static_cast<uint8_t>(lv)}, goal),
    0.99 * land);
}

TEST_F(StateSpaceTest, HeuristicMapIsReusedOnlyWhenInputsMatch)
{
  // 같은 목표 · 같은 지도면 Dijkstra 를 건너뛰고, 목표나 지도가 바뀌면 다시 만든다.
  ProblemSpec spec = makeSpec(Modal::Hybrid);
  const State goal{kNx - 3, kMidY, GROUND, 0};
  spec.buildHeuristicMap(goal);
  EXPECT_FALSE(spec.heuristicReused());
  const double h1 = spec.heuristic(State{1, kMidY, GROUND, 0}, goal);
  spec.buildHeuristicMap(goal);
  EXPECT_TRUE(spec.heuristicReused()) << "입력이 같으면 재사용";
  EXPECT_DOUBLE_EQ(spec.heuristic(State{1, kMidY, GROUND, 0}, goal), h1);
  const State goal2{kNx - 4, kMidY, GROUND, 0};
  spec.buildHeuristicMap(goal2);
  EXPECT_FALSE(spec.heuristicReused()) << "목표가 바뀌면 다시 만든다";
  // 지도가 바뀌면 (벽 한 칸을 넘을 수 없게) 다시 만든다
  costmap_->setCost(kWallX, kMidY, nav2_costmap_2d::LETHAL_OBSTACLE);
  spec.buildHeuristicMap(goal2);
  EXPECT_FALSE(spec.heuristicReused()) << "칸 성질이 바뀌면 다시 만든다";
}

TEST_F(StateSpaceTest, HeuristicMapMarksUnreachableCells)
{
  // 로버 우회 modal: fly_over 벽이 좌우를 완전히 가른다 → 왼쪽은 목표에 닿을 수 없다(무한대).
  ProblemSpec spec = makeSpec(Modal::RoverDetour);
  const State goal{kNx - 3, kMidY, GROUND, 0};
  spec.buildHeuristicMap(goal);
  EXPECT_FALSE(std::isfinite(spec.heuristic(State{1, kMidY, GROUND, 0}, goal)));
  EXPECT_TRUE(std::isfinite(spec.heuristic(State{kWallX + 2, kMidY, GROUND, 0}, goal)));
  // 하이브리드면 날아 넘을 수 있어 유한하다
  ProblemSpec hy = makeSpec(Modal::Hybrid);
  hy.buildHeuristicMap(goal);
  EXPECT_TRUE(std::isfinite(hy.heuristic(State{1, kMidY, GROUND, 0}, goal)));
}

TEST_F(StateSpaceTest, DroneOnlyHeuristicUsesAirUnitCost)
{
  // 주행이 없으므로 1 m 비용의 하한은 비행 단가다. 주행·비행을 다 하는 modal 은 둘 중 싼 쪽.
  const double ground = model_.cost(model_.groundMove(1.0));
  const double air = model_.cost(model_.airMoveHorizontal(1.0, 1e3));
  EXPECT_NEAR(makeSpec(Modal::DroneOnly).unitCostMin(), air, 1e-12);
  EXPECT_NEAR(makeSpec(Modal::Hybrid).unitCostMin(), std::min(ground, air), 1e-12);
  EXPECT_NEAR(makeSpec(Modal::RoverDetour).unitCostMin(), ground, 1e-12);
}


// ---------------------------------------------------------------------------
// 밟고넘기는 장애물을 지상으로 건넌다 (대조군)
// ---------------------------------------------------------------------------
TEST_F(StateSpaceTest, RoverClimbCrossesObstacleOnGround)
{
  const ProblemSpec spec = makeSpec(Modal::RoverClimb);
  const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});

  const bool crossed = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) > kWallX;});

  EXPECT_TRUE(crossed) << "밟고넘기는 장애물 오른쪽에 도달해야 한다";
}


// ---------------------------------------------------------------------------
// 회귀 방지 — 하이브리드가 비행으로 장애물을 넘을 수 있어야 한다
//
// 지형 추종 방식일 때는 이 두 테스트가 실패했다.
// 장애물 경계에서 고도가 한 셀 만에 0.60m 점프해 상승각 제약(격자 0.05m,
// 45도 -> 0.05m)에 걸렸기 때문이다.
// ---------------------------------------------------------------------------
TEST_F(StateSpaceTest, FlightStepCanEnterObstacleAirspace)
{
  const ProblemSpec spec = makeSpec(Modal::Hybrid);

  const int lv = lowestUsableLevel(spec, kWallX, kMidY);
  ASSERT_GE(lv, 0) << "장애물 상공을 날 수 있는 고도가 하나도 없다";
  const auto level = static_cast<uint8_t>(lv);

  // 장애물 바로 왼쪽 상공에서, 같은 고도로 장애물 상공까지 한 칸.
  const State from{kWallX - 1, kMidY, AIR, level};
  const State to{kWallX, kMidY, AIR, level};

  ASSERT_TRUE(spec.airOkAt(from.mx, from.my, level));
  ASSERT_TRUE(spec.airOkAt(to.mx, to.my, level));

  EXPECT_TRUE(hasTransition(spec, from, to))
    << "장애물 상공으로 진입하는 전이가 없다. 고도 " << spec.levelZ(level) << " m";
}

TEST_F(StateSpaceTest, FlightHasNoVerticalCostWithinSegment)
{
  // 비행 구간 고도가 고정이므로 수평 이동에 수직 에너지가 붙으면 안 된다.
  const ProblemSpec spec = makeSpec(Modal::Hybrid);
  const auto level = static_cast<uint8_t>(lowestUsableLevel(spec, kWallX, kMidY));

  std::vector<ProblemSpec::Edge> out;
  spec.neighbors(State{kWallX - 1, kMidY, AIR, level}, out);

  bool saw_air_move = false;
  for (const auto & e : out) {
    if (e.next.mode != AIR) {continue;}
    saw_air_move = true;
    EXPECT_EQ(e.next.level, level) << "비행 중 고도가 바뀌었다";
    EXPECT_NEAR(e.acc.e_air_vert, 0.0, 1e-12) << "고도 고정인데 수직 에너지가 붙었다";
  }
  EXPECT_TRUE(saw_air_move);
}

TEST_F(StateSpaceTest, ReachesAcrossFlyOverObstacle)
{
  const ProblemSpec spec = makeSpec(Modal::Hybrid);
  const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});

  const bool crossed = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) > kWallX;});

  EXPECT_TRUE(crossed)
    << "하이브리드가 장애물 오른쪽에 도달하지 못한다.\n"
    << "  이 맵에는 우회로가 없으므로 비행으로만 건널 수 있다.";
}

// 0.60m 장애물은 flight_clearance(0.8) 만으로도 최소여유(0.2)를 겨우 만족한다.
// 즉 가장 낮은 고도로도 넘어진다. 그것만 시험하면 '고도 선택'이 실제로
// 동작하는지 알 수 없으므로, 낮은 고도로는 못 넘는 장애물도 시험한다.
TEST_F(StateSpaceTest, ChoosesHigherAltitudeWhenLowestIsNotEnough)
{
  setObstacleHeight(kHTall);            // 0.90m
  const ProblemSpec spec = makeSpec(Modal::Hybrid);

  ASSERT_EQ(spec.airLevels().size(), 2u);
  EXPECT_NEAR(spec.airLevels()[0], 0.80, 1e-9);   // 0.00 + 0.8
  EXPECT_NEAR(spec.airLevels()[1], 1.70, 1e-9);   // 0.90 + 0.8

  // 가장 낮은 고도로는 못 넘는다 (0.80 < 0.90 + 0.2)
  EXPECT_FALSE(spec.airOkAt(kWallX, kMidY, 0));
  // 높은 고도로는 넘는다 (1.70 >= 1.10, 그리고 1.70 <= z_max 1.75)
  EXPECT_TRUE(spec.airOkAt(kWallX, kMidY, 1));

  // 이륙 시 두 고도가 모두 선택지로 제시되어야 한다 — 그래야 A* 가 고를 수 있다
  std::vector<ProblemSpec::Edge> out;
  spec.neighbors(State{1, kMidY, GROUND, 0}, out);
  int n_takeoff = 0;
  for (const auto & e : out) {
    if (e.next.mode == AIR) {++n_takeoff;}
  }
  EXPECT_EQ(n_takeoff, 2) << "이륙 고도 후보가 모두 제시되지 않았다";

  // 그리고 반대편에 실제로 도달해야 한다
  const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});
  const bool crossed = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) > kWallX;});
  EXPECT_TRUE(crossed) << "높은 고도를 골라서라도 넘어야 한다";
}


// ---------------------------------------------------------------------------
// LayerTerrainSource — 지형은 등급 격자, 충돌은 master (COST_HEIGHT_CONTRACT.md (b-0))
//
// master 에는 inflation 이 섞여 있다. CostmapTerrainSource 는 그 값을 지형으로
// 읽어 벽 옆 빈 바닥을 fly_over 로 봤다. LayerTerrainSource 는 지형을 등급
// 격자(ElevationLayer 자체 격자)에서 읽고, master 는 충돌(253·254)에만 쓴다.
//
// 맵: 등급 격자는 벽 왼쪽이 관측된 평지, 벽 열이 fly_over, 벽 오른쪽이 미관측.
//     카메라가 장애물 앞면만 보고 그 뒤(윗면)는 못 본 상황과 같다.
// ---------------------------------------------------------------------------
class LayerTerrainTest : public StateSpaceTest
{
protected:
  void SetUp() override
  {
    StateSpaceTest::SetUp();
    grade_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
      kNx, kNy, kRes, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
    master_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
      kNx, kNy, kRes, 0.0, 0.0, kCostFree);
    for (unsigned int my = 0; my < kNy; ++my) {
      for (unsigned int mx = 0; mx < kWallX; ++mx) {
        grade_->setCost(mx, my, kCostFree);
      }
      grade_->setCost(kWallX, my, kCostFlyOver);
      master_->setCost(kWallX, my, kCostFlyOver);
    }
    layer_terrain_ = std::make_shared<LayerTerrainSource>(
      grade_.get(), master_.get(), CostmapTerrainSource::Config{});
  }

  /// master 값을 바꾼 '뒤에' 불러야 한다 (비행 고도 후보를 생성 시점에 만든다).
  ProblemSpec makeLayerSpec(Modal modal, bool land_only_on_observed = true) const
  {
    ProblemSpec::Params p;
    p.flight_clearance = 0.8;
    p.ceiling_height = 2.5;
    p.modal = modal;
    p.land_only_on_observed = land_only_on_observed;
    return ProblemSpec(master_.get(), layer_terrain_, &model_, p);
  }

  std::unique_ptr<nav2_costmap_2d::Costmap2D> grade_;
  std::unique_ptr<nav2_costmap_2d::Costmap2D> master_;
  std::shared_ptr<TerrainSource> layer_terrain_;
};

TEST_F(LayerTerrainTest, InflationIsNotReadAsTerrain)
{
  // 벽 왼쪽 칸에 inflation 180 이 쌓였다. 등급 격자에서는 평지다.
  const unsigned int mx = kWallX - 3;
  master_->setCost(mx, kMidY, 180);

  const ProblemSpec spec = makeLayerSpec(Modal::Hybrid);
  EXPECT_NEAR(spec.terrain(mx, kMidY), 0.0, 1e-9);
  EXPECT_TRUE(spec.groundOk(mx, kMidY));

  // 대조군 — master 에서 등급을 읽는 예전 방식은 같은 칸을 0.60 m 장애물로 본다.
  // 이게 통과해야 위 단언이 '차이를 잡아내는' 테스트다.
  ProblemSpec::Params p;
  p.modal = Modal::Hybrid;
  const ProblemSpec old_spec(
    master_.get(),
    std::make_shared<CostmapTerrainSource>(master_.get(), CostmapTerrainSource::Config{}),
    &model_, p);
  EXPECT_NEAR(old_spec.terrain(mx, kMidY), 0.60, 1e-9);
  EXPECT_FALSE(old_spec.groundOk(mx, kMidY));
}

TEST_F(LayerTerrainTest, FootprintCollisionBlocksEveryModal)
{
  // 내접(253) — 로봇 중심이 여기 오면 footprint 가 장애물과 겹친다.
  // 밟고넘기도 막혀야 한다 (예전 방식은 0.60 m 로 읽어 '밟고 넘을 수 있다' 고 했다).
  const unsigned int mx = kWallX - 1;
  master_->setCost(mx, kMidY, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  for (const Modal m : {Modal::RoverDetour, Modal::RoverClimb, Modal::Hybrid}) {
    const ProblemSpec spec = makeLayerSpec(m);
    EXPECT_FALSE(spec.groundOk(mx, kMidY)) << "modal " << static_cast<int>(m);
  }
  EXPECT_TRUE(makeLayerSpec(Modal::Hybrid).groundOk(mx - 1, kMidY)) << "옆 칸은 영향 없다";
}

TEST_F(LayerTerrainTest, LethalInMasterBlocksFlightToo)
{
  // 등급 격자는 평지로 봤지만 다른 레이어(LiDAR)가 LETHAL 로 막았다.
  // 높이를 모르므로 지상도 비행도 안 된다.
  const unsigned int mx = kWallX - 2;
  master_->setCost(mx, kMidY, nav2_costmap_2d::LETHAL_OBSTACLE);

  const ProblemSpec spec = makeLayerSpec(Modal::Hybrid);
  EXPECT_FALSE(spec.groundOk(mx, kMidY));
  EXPECT_EQ(lowestUsableLevel(spec, mx, kMidY), -1) << "LETHAL 위로 비행 계획이 나오면 안 된다";
}

TEST_F(LayerTerrainTest, UnknownInMasterIsNotCollision)
{
  // 순정 플래너의 allow_unknown 과 같은 의미 — 미탐색은 충돌이 아니다.
  master_->setCost(1, kMidY, nav2_costmap_2d::NO_INFORMATION);
  const ProblemSpec spec = makeLayerSpec(Modal::Hybrid);
  EXPECT_TRUE(spec.groundOk(1, kMidY));
}

TEST_F(LayerTerrainTest, UnobservedIsDrivableButNotLandable)
{
  // 벽 오른쪽은 미관측 — 카메라가 못 본 장애물 윗면과 같은 상황.
  const unsigned int mx = kWallX + 3;
  const ProblemSpec spec = makeLayerSpec(Modal::Hybrid);

  ASSERT_FALSE(layer_terrain_->observed(mx, kMidY));
  EXPECT_TRUE(spec.groundOk(mx, kMidY)) << "주행은 낙관 — 가 보면 보인다";
  EXPECT_FALSE(spec.landingOk(mx, kMidY)) << "착륙은 보수 — 못 본 곳에 내려앉지 않는다";
  EXPECT_TRUE(spec.landingOk(1, kMidY)) << "본 평지에는 착륙한다";

  const State above{mx, kMidY, AIR, 0};
  const State below{mx, kMidY, GROUND, 0};
  EXPECT_FALSE(hasTransition(spec, above, below));

  // 끄면 예전처럼 어디든 착륙한다 (대조군)
  const ProblemSpec loose = makeLayerSpec(Modal::Hybrid, false);
  EXPECT_TRUE(loose.landingOk(mx, kMidY));
  EXPECT_TRUE(hasTransition(loose, above, below));
}


// ---------------------------------------------------------------------------
// 비행 한 구간 거리 제약 (max_flight_segment, 인터페이스 규약 SSOT 5.0 m)
// ---------------------------------------------------------------------------
// 제약이 없으면 derived 에너지 세트에서 출발점부터 목표까지 9 m 를 한 번에
// 날았다 (mode_manager 가 '1회 비행거리 초과' 경고). 아래가 그 회귀를 막는다.
TEST_F(StateSpaceTest, FlightSegmentLimitBlocksLongCrossing)
{
  // 폭 1.0 m (x 10~29) fly_over 띠. 건너려면 x=9 에서 떠 x=30 에 내려야 한다:
  // 21 칸 x 0.05 m = 1.05 m 비행.
  nav2_costmap_2d::Costmap2D band(kNx, kNy, kRes, 0.0, 0.0, kCostFree);
  for (unsigned int my = 0; my < kNy; ++my) {
    for (unsigned int mx = 10; mx < 30; ++mx) {
      band.setCost(mx, my, kCostFlyOver);
    }
  }
  auto terrain = std::make_shared<CostmapTerrainSource>(&band, CostmapTerrainSource::Config{});

  const auto crosses = [&](double max_flight) {
      ProblemSpec::Params p;
      p.modal = Modal::Hybrid;
      p.max_flight_distance = max_flight;
      const ProblemSpec spec(&band, terrain, &model_, p);
      const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});
      return std::any_of(
        seen.begin(), seen.end(), [](const auto & k) {
          return std::get<0>(k) >= 30 && std::get<2>(k) == GROUND;
        });
    };
  EXPECT_FALSE(crosses(0.5)) << "0.5 m 제한으로 1.05 m 띠를 건너면 안 된다";
  EXPECT_TRUE(crosses(1.2)) << "1.2 m 면 건널 수 있어야 한다";
  EXPECT_TRUE(crosses(0.0)) << "0 이하는 제한 없음";
}

TEST_F(StateSpaceTest, FlightLimitUsesExactDistanceNotBins)
{
  ProblemSpec::Params p;
  p.modal = Modal::Hybrid;
  p.max_flight_distance = 0.5;
  p.flight_distance_bin = 0.25;
  const ProblemSpec spec(costmap_.get(), terrain_, &model_, p);
  ASSERT_EQ(spec.numFlightBins(), 2u);

  // 0.44 m 날아온 상태 — 직선 한 칸(0.05)은 되고 대각선(0.0707)은 넘는다
  State s{2, kMidY, AIR, 0, 1, 0.44f};
  std::vector<ProblemSpec::Edge> out;
  spec.neighbors(s, out);
  bool straight = false, diagonal = false;
  for (const auto & e : out) {
    if (e.next.mode != AIR) {continue;}
    EXPECT_LE(e.next.flown, 0.5f + 1e-5f);
    const bool diag = e.next.mx != s.mx && e.next.my != s.my;
    (diag ? diagonal : straight) = true;
  }
  EXPECT_TRUE(straight);
  EXPECT_FALSE(diagonal);

  // 구간이 다르면 다른 상태다
  State a{2, kMidY, AIR, 0, 0, 0.1f};
  State b{2, kMidY, AIR, 0, 1, 0.3f};
  EXPECT_NE(spec.index(a), spec.index(b));
}

TEST(HeuristicTest, AdmissibleWhenFlightIsCheaperPerMeter)
{
  // derived 세트처럼 1m 비행이 1m 주행보다 싸면, 지상 단가만 쓰는 휴리스틱은
  // 실제 비용을 넘는다 (admissible 하지 않다).
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"energy_model.air_mode.energy_per_meter", 0.6}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("heuristic_test", "", opts);
  EnergyModel m;
  m.configure(node, "energy_model");

  nav2_costmap_2d::Costmap2D grid(kNx, kNy, kRes, 0.0, 0.0, kCostFree);
  auto terrain = std::make_shared<CostmapTerrainSource>(&grid, CostmapTerrainSource::Config{});
  ProblemSpec::Params p;
  p.modal = Modal::Hybrid;
  const ProblemSpec spec(&grid, terrain, &m, p);

  const double ground = m.cost(m.groundMove(1.0));
  const double air = m.cost(m.airMoveHorizontal(1.0, 1e3));
  ASSERT_LT(air, ground) << "전제: 1m 비행이 1m 주행보다 싸다";
  EXPECT_LE(spec.unitCostMin(), air + 1e-12);

  // 비행할 수 없는 modal 은 지상 단가 그대로 (더 타이트한 하한)
  p.modal = Modal::RoverDetour;
  const ProblemSpec rover(&grid, terrain, &m, p);
  EXPECT_DOUBLE_EQ(rover.unitCostMin(), ground);
}

// ---------------------------------------------------------------------------
// 출발점 INSCRIBED 완화 · 목표 허용 반경
// ---------------------------------------------------------------------------
TEST(StartGoalTest, RelaxOpensInscribedOnlyNearStart)
{
  // 로봇이 벽에 붙어 서 있는 상황: 출발 칸과 그 주변이 253
  nav2_costmap_2d::Costmap2D master(kNx, kNy, kRes, 0.0, 0.0, kCostFree);
  nav2_costmap_2d::Costmap2D grade(kNx, kNy, kRes, 0.0, 0.0, kCostFree);
  for (unsigned int mx = 4; mx <= 12; ++mx) {
    master.setCost(mx, 5, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  }
  master.setCost(8, 6, nav2_costmap_2d::LETHAL_OBSTACLE);   // 벽 자체

  LayerTerrainSource src(&grade, &master, LayerTerrainSource::Config{});
  EXPECT_TRUE(src.collides(8, 5)) << "완화 전에는 충돌";

  src.relaxInscribedAround(8, 5, 2);
  EXPECT_FALSE(src.collides(8, 5)) << "출발 칸";
  EXPECT_FALSE(src.collides(10, 5)) << "반경 2칸 안";
  EXPECT_TRUE(src.collides(11, 5)) << "반경 밖의 253 은 그대로 충돌";
  EXPECT_TRUE(src.collides(8, 6)) << "LETHAL 은 완화하지 않는다";

  src.relaxInscribedAround(0, 0, 0);
  EXPECT_TRUE(src.collides(8, 5)) << "반경 0 이면 해제";
}

TEST_F(StateSpaceTest, NearestGroundCellFindsClosestReachableCell)
{
  const ProblemSpec spec = makeSpec(Modal::Hybrid);
  unsigned int ox = 0, oy = 0;
  // 장애물 열(kWallX) 위의 목표 -> 바로 옆 칸
  ASSERT_TRUE(spec.nearestGroundCell(kWallX, kMidY, 3, ox, oy));
  EXPECT_EQ(oy, kMidY);
  EXPECT_TRUE(ox == kWallX - 1 || ox == kWallX + 1);
  // 이미 갈 수 있는 칸이면 그대로
  ASSERT_TRUE(spec.nearestGroundCell(2, 2, 3, ox, oy));
  EXPECT_EQ(ox, 2u);
  EXPECT_EQ(oy, 2u);
  // 반경 0 이면 대신 쓸 칸이 없다
  EXPECT_FALSE(spec.nearestGroundCell(kWallX, kMidY, 0, ox, oy));
}


// ---------------------------------------------------------------------------
// 경로 여유 (ProblemSpec::updateClearance 등)
//
// 2026-10-02 시뮬에서 경로가 상자 모서리를 바짝 돌아 로봇이 거기 박혔다.
// 같은 맵(0.60 m fly_over 벽 한 줄)으로 시험한다. 이 벽은
//   우회·하이브리드 (로버 0.15 m) -> 설 수 없는 장애물 -> 여유를 둔다
//   밟고넘기       (로버 0.70 m) -> 올라탈 곳        -> 여유를 두지 않는다
// 벽에서 k 칸 떨어진 칸의 거리는 k × 0.05 m 다.
// ---------------------------------------------------------------------------
class ClearanceTest : public StateSpaceTest
{
protected:
  ProblemSpec makeClearanceSpec(
    Modal modal, double min_clearance, double weight, double range = 1.0) const
  {
    ProblemSpec::Params p;
    p.flight_clearance = 0.8;
    p.ceiling_height = 2.5;
    p.modal = modal;
    p.min_ground_clearance = min_clearance;
    p.clearance_weight = weight;
    p.clearance_decay = 2.0;
    p.clearance_range = range;
    return ProblemSpec(costmap_.get(), terrain_, &model_, p);
  }
};

TEST_F(ClearanceTest, CellsTooCloseToObstacleAreNotDrivableOrLandable)
{
  const ProblemSpec spec = makeClearanceSpec(Modal::Hybrid, 0.30, 0.0);
  for (unsigned int k = 1; k <= 5; ++k) {   // 0.05 ~ 0.25 m
    EXPECT_FALSE(spec.groundOk(kWallX - k, kMidY)) << "k=" << k;
  }
  EXPECT_TRUE(spec.groundOk(kWallX - 6, kMidY)) << "0.30 m 는 허용";
  EXPECT_TRUE(spec.groundOk(kWallX - 7, kMidY));
  // 착륙도 같은 제약 — 장애물 바로 옆에 내려앉지 않는다
  EXPECT_FALSE(spec.landingOk(kWallX + 3, kMidY));
  EXPECT_TRUE(spec.landingOk(kWallX + 6, kMidY));
}

TEST_F(ClearanceTest, LandingNeedsMoreRoomThanDriving)
{
  // 2026-11-29 hard_corridor: 중심 0.30 m 만 떨어진 구석에 내려앉아 움직이지 못했다.
  // 착륙은 0.45 m — 주행은 그대로 0.30 m.
  ProblemSpec::Params p;
  p.flight_clearance = 0.8;
  p.ceiling_height = 2.5;
  p.modal = Modal::Hybrid;
  p.min_ground_clearance = 0.30;
  p.min_landing_clearance = 0.45;
  p.clearance_range = 1.0;
  const ProblemSpec spec(costmap_.get(), terrain_, &model_, p);
  EXPECT_TRUE(spec.groundOk(kWallX + 7, kMidY)) << "0.35 m 는 주행 가능";
  EXPECT_FALSE(spec.landingOk(kWallX + 7, kMidY)) << "0.35 m 에는 내려앉지 않는다";
  EXPECT_FALSE(spec.landingOk(kWallX + 8, kMidY)) << "0.40 m 도 아직";
  EXPECT_TRUE(spec.landingOk(kWallX + 10, kMidY)) << "0.50 m 는 착륙 가능";
}

TEST_F(ClearanceTest, TakeoffNeedsMoreRoomThanDriving)
{
  // 2026-11-29 hard_corridor: 상자에서 중심 0.38 m 인 자리에서 이륙해 변신 중 몸체 모서리가
  // 8.6 cm 까지 다가갔다. 이륙도 0.45 m — 그보다 가까운 칸에서는 공중 상태가 나오지 않는다.
  ProblemSpec::Params p;
  p.flight_clearance = 0.8;
  p.ceiling_height = 2.5;
  p.modal = Modal::Hybrid;
  p.min_ground_clearance = 0.30;
  p.min_takeoff_clearance = 0.45;
  p.clearance_range = 1.0;
  const ProblemSpec spec(costmap_.get(), terrain_, &model_, p);
  EXPECT_TRUE(spec.groundOk(kWallX + 7, kMidY)) << "0.35 m 는 주행 가능";
  EXPECT_FALSE(spec.takeoffOk(kWallX + 7, kMidY)) << "0.35 m 에서는 이륙하지 않는다";
  EXPECT_TRUE(spec.takeoffOk(kWallX + 10, kMidY)) << "0.50 m 는 이륙 가능";
  std::vector<ProblemSpec::Edge> edges;
  spec.neighbors(State{kWallX + 7, kMidY, GROUND, 0}, edges);
  for (const auto & e : edges) {
    EXPECT_NE(e.next.mode, AIR) << "0.35 m 칸에서 공중으로 가는 간선이 있다";
  }
}

TEST_F(ClearanceTest, ClimbModalKeepsNoClearanceFromClimbableObstacle)
{
  // 밟고넘기에서 0.60 m 벽은 올라탈 곳이다. 앞에서 막으면 밟고넘기가 성립하지 않는다.
  const ProblemSpec climb = makeClearanceSpec(Modal::RoverClimb, 0.30, 1.0);
  EXPECT_TRUE(climb.groundOk(kWallX - 1, kMidY));
  EXPECT_TRUE(climb.groundOk(kWallX, kMidY)) << "벽 위에 올라설 수 있어야 한다";
  EXPECT_NEAR(climb.clearancePenaltyPerMeter(kWallX - 1, kMidY), 0.0, 1e-12);

  // 대조군 — 같은 설정의 우회에서는 막힌다
  const ProblemSpec detour = makeClearanceSpec(Modal::RoverDetour, 0.30, 1.0);
  EXPECT_FALSE(detour.groundOk(kWallX - 1, kMidY));
}

TEST_F(ClearanceTest, PenaltyIsLargestAtMinimumAndZeroBeyondRange)
{
  const ProblemSpec spec = makeClearanceSpec(Modal::Hybrid, 0.30, 1.0);
  EXPECT_NEAR(spec.clearancePenaltyPerMeter(kWallX - 6, kMidY), 1.0, 1e-5);             // 0.30 m
  EXPECT_NEAR(spec.clearancePenaltyPerMeter(kWallX - 12, kMidY), std::exp(-0.6), 1e-5);  // 0.60 m

  // 범위 밖은 0. 경계(정확히 range)는 float 누적 오차로 어느 쪽이든 될 수 있어 피한다.
  const ProblemSpec short_range = makeClearanceSpec(Modal::Hybrid, 0.30, 1.0, 0.8);
  EXPECT_GT(short_range.clearancePenaltyPerMeter(kWallX - 15, kMidY), 0.0);         // 0.75 m
  EXPECT_NEAR(short_range.clearancePenaltyPerMeter(kWallX - 17, kMidY), 0.0, 1e-12);  // 0.85 m

  // 같은 길이의 이동이라도 장애물 옆이 더 비싸다 (벽과 나란히 한 칸)
  const auto near = spec.groundEdge(kWallX - 6, kMidY, kWallX - 6, kMidY + 1, kRes);
  const auto far = spec.groundEdge(1, kMidY, 1, kMidY + 1, kRes);
  EXPECT_NEAR(near.clearance_penalty, 1.0 * kRes, 1e-6);
  EXPECT_GT(model_.cost(near), model_.cost(far));
  // 에너지·시간은 그대로다 — 여유 비용은 별도 항
  EXPECT_NEAR(near.eTotal(), far.eTotal(), 1e-12);
  EXPECT_NEAR(near.time_s, far.time_s, 1e-12);
}

TEST_F(ClearanceTest, ZeroSettingsKeepPreviousBehaviour)
{
  // 기본(0) 이면 예전과 같아야 한다 — 벤치마크·다른 테스트가 이 경로를 탄다
  const ProblemSpec spec = makeSpec(Modal::Hybrid);
  EXPECT_TRUE(spec.groundOk(kWallX - 1, kMidY));
  const auto e = spec.groundEdge(kWallX - 1, kMidY, kWallX - 1, kMidY + 1, kRes);
  EXPECT_NEAR(e.clearance_penalty, 0.0, 1e-12);
  EXPECT_NEAR(model_.cost(e), model_.cost(model_.groundMove(kRes)), 1e-12);
}

TEST_F(ClearanceTest, StartRelaxLetsRobotLeaveObstacleSide)
{
  // 로봇이 이미 벽에서 0.10 m 에 서 있다 — 풀어 주지 않으면 출발 칸부터 막힌다
  ProblemSpec spec = makeClearanceSpec(Modal::Hybrid, 0.30, 1.0);
  ASSERT_FALSE(spec.groundOk(kWallX - 2, kMidY));

  spec.relaxClearanceAround(kWallX - 2, kMidY, 7);   // 0.35 m
  EXPECT_TRUE(spec.groundOk(kWallX - 2, kMidY));
  EXPECT_FALSE(spec.groundOk(kWallX - 2, kMidY + 8)) << "반경 밖은 그대로 막힌다";

  spec.relaxClearanceAround(kWallX - 2, kMidY, 0);   // 해제
  EXPECT_FALSE(spec.groundOk(kWallX - 2, kMidY));
}

TEST_F(ClearanceTest, SegmentPenaltyMatchesGridEdges)
{
  // 스무딩한 직선(segmentClearancePenalty)과 격자 경로(groundEdge)가 같은 값을 내야
  // 스무딩이 모서리를 다시 자르지 않는다. 벽 쪽으로 다가가는 가로 구간으로 잰다.
  const ProblemSpec spec = makeClearanceSpec(Modal::Hybrid, 0.30, 1.0);
  const unsigned int x0 = kWallX - 16, x1 = kWallX - 6;
  double grid = 0.0;
  for (unsigned int x = x0; x < x1; ++x) {
    grid += spec.groundEdge(x, kMidY, x + 1, kMidY, kRes).clearance_penalty;
  }
  double ax, ay, bx, by;
  costmap_->mapToWorld(x0, kMidY, ax, ay);
  costmap_->mapToWorld(x1, kMidY, bx, by);
  EXPECT_NEAR(spec.segmentClearancePenalty(ax, ay, bx, by), grid, 1e-9);
  EXPECT_GT(grid, 0.0);
}

TEST_F(ClearanceTest, HybridStillCrossesByFlightWithClearance)
{
  // 여유를 지켜도 이륙·착륙할 칸이 남아 비행으로 건너야 한다 (이 맵엔 우회로가 없다)
  const ProblemSpec spec = makeClearanceSpec(Modal::Hybrid, 0.30, 1.0);
  const auto seen = reachable(spec, State{1, kMidY, GROUND, 0});
  const bool landed_across = std::any_of(
    seen.begin(), seen.end(),
    [](const auto & k) {return std::get<0>(k) > kWallX && std::get<2>(k) == GROUND;});
  EXPECT_TRUE(landed_across);
}

TEST_F(ClearanceTest, AirEdgesCarryClearanceOnlyWhenAsked)
{
  // 거리 목적 + distance_clearance 일 때 플래너가 air_clearance 를 켠다 (2026-12-02). 그때는 비행
  // 한 스텝에도 지상 한 스텝과 같은 평면 여유 페널티가 붙는다 — 주행에만 붙이면 거리 목적이
  // 벽 옆을 달리느니 복도 위를 날았다. 끈 채(제안 방식)는 예전처럼 0 이다.
  ProblemSpec::Params p;
  p.flight_clearance = 0.8;
  p.ceiling_height = 2.5;
  p.modal = Modal::Hybrid;
  p.min_ground_clearance = 0.30;
  p.clearance_weight = 1.0;
  p.clearance_decay = 2.0;
  p.clearance_range = 1.0;
  const ProblemSpec off(costmap_.get(), terrain_, &model_, p);
  p.air_clearance = true;
  const ProblemSpec on(costmap_.get(), terrain_, &model_, p);

  const unsigned int x = kWallX - 6;       // 벽에서 0.30 m — 페널티 1.0 / m
  const int lv = lowestUsableLevel(on, x, kMidY);
  ASSERT_GE(lv, 0);
  const State air{x, kMidY, AIR, static_cast<uint8_t>(lv)};
  const auto along_wall = [&](const ProblemSpec & spec) {
      std::vector<ProblemSpec::Edge> out;
      spec.neighbors(air, out);
      for (const auto & e : out) {
        if (e.next.mode == AIR && e.next.mx == x && e.next.my == kMidY + 1) {return e.acc;}
      }
      ADD_FAILURE() << "벽과 나란한 공중 한 스텝이 없다";
      return drobot_hybrid_planner::CostAccumulator{};
    };
  EXPECT_NEAR(along_wall(off).clearance_penalty, 0.0, 1e-12);
  const auto ground = on.groundEdge(x, kMidY, x, kMidY + 1, kRes);
  EXPECT_NEAR(along_wall(on).clearance_penalty, ground.clearance_penalty, 1e-9);
  EXPECT_GT(along_wall(on).clearance_penalty, 0.0);
}

TEST_F(LayerTerrainTest, UnobservedIsNotFlownOver)
{
  // 벽 오른쪽은 미관측 — 높이 0(평지)으로 읽히지만 실제로는 못 본 장애물이 있을 수 있다.
  // 비행은 본 칸 위로만 한다 (fly_only_over_observed). 지상은 여전히 낙관이라 가 볼 수 있다.
  const unsigned int unseen = kWallX + 3;
  const ProblemSpec spec = makeLayerSpec(Modal::Hybrid);
  ASSERT_FALSE(layer_terrain_->observed(unseen, kMidY));
  EXPECT_EQ(lowestUsableLevel(spec, unseen, kMidY), -1) << "못 본 칸 위로는 날지 않는다";
  EXPECT_GE(lowestUsableLevel(spec, 1, kMidY), 0) << "본 평지 위로는 난다";
  EXPECT_GE(lowestUsableLevel(spec, kWallX, kMidY), 0) << "본 장애물(fly_over) 위로도 난다";
  EXPECT_TRUE(spec.groundOk(unseen, kMidY)) << "주행은 낙관 — 가 보면 보인다";

  // 대조군 — 끄면 예전처럼 미관측을 평지로 보고 난다
  ProblemSpec::Params p;
  p.flight_clearance = 0.8;
  p.ceiling_height = 2.5;
  p.modal = Modal::Hybrid;
  p.fly_only_over_observed = false;
  const ProblemSpec old_spec(master_.get(), layer_terrain_, &model_, p);
  EXPECT_GE(lowestUsableLevel(old_spec, unseen, kMidY), 0);
}

// ---------------------------------------------------------------------------
// 실제 높이 격자 (ElevationHeightLayer) — 2026-11-20
//
// 등급만 받으면 fly_over(200) 칸을 전부 대표 높이 0.60 m 로 읽어, 가장 낮은 비행
// 고도 0.8 m 로 '넘을 수 있다' 고 했다. 실제 1.0 m 장애물이면 윗면보다 낮게 난다
// (COST_HEIGHT_CONTRACT.md 4 절). 높이 격자를 붙이면 잰 높이로 고도를 정한다.
// 격자 값: 0~250 = 높이 / 0.01 m, 255 = 모름.
// ---------------------------------------------------------------------------
class LayerHeightTest : public LayerTerrainTest
{
protected:
  void SetUp() override
  {
    LayerTerrainTest::SetUp();
    height_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
      kNx, kNy, kRes, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
    for (unsigned int my = 0; my < kNy; ++my) {
      for (unsigned int mx = 0; mx < kWallX; ++mx) {
        height_->setCost(mx, my, 0);   // 벽 왼쪽 바닥 0 m
      }
    }
  }

  /// 벽 열 전체를 h_m 높이로 둔다 (등급은 그대로 fly_over).
  void setWallHeight(double h_m)
  {
    for (unsigned int my = 0; my < kNy; ++my) {
      height_->setCost(kWallX, my, static_cast<unsigned char>(std::lround(h_m / 0.01)));
    }
  }

  ProblemSpec makeHeightSpec(
    double air_level_step = 0.10, bool prune = false, double air_body_radius = 0.0)
  {
    std::static_pointer_cast<LayerTerrainSource>(layer_terrain_)->setHeightGrid(
      height_.get(), 0.01);
    ProblemSpec::Params p;
    p.flight_clearance = 0.8;
    p.ceiling_height = 2.5;
    p.modal = Modal::Hybrid;
    p.air_level_step = air_level_step;
    p.prune_air_levels = prune;
    p.air_body_radius = air_body_radius;
    return ProblemSpec(master_.get(), layer_terrain_, &model_, p);
  }

  std::unique_ptr<nav2_costmap_2d::Costmap2D> height_;
};

TEST_F(LayerHeightTest, RealHeightSetsFlightAltitude)
{
  setWallHeight(1.00);

  // 대조군 — 높이 격자 없이는 대표 0.60 m 로 읽어 0.8 m 로 넘는다 (실제 윗면보다 0.2 m 아래)
  const ProblemSpec rep = makeLayerSpec(Modal::Hybrid);
  const int lv_rep = lowestUsableLevel(rep, kWallX, kMidY);
  ASSERT_GE(lv_rep, 0);
  EXPECT_NEAR(rep.levelZ(static_cast<uint8_t>(lv_rep)), 0.80, 1e-9);

  const ProblemSpec spec = makeHeightSpec();
  EXPECT_NEAR(spec.terrain(kWallX, kMidY), 1.00, 1e-9);
  const int lv = lowestUsableLevel(spec, kWallX, kMidY);
  ASSERT_GE(lv, 0) << "1.0 m 는 천장 아래로 넘을 수 있는 높이다";
  EXPECT_GE(spec.levelZ(static_cast<uint8_t>(lv)), 1.00 + model_.minFlightClearance() - 1e-9);
}

TEST_F(LayerHeightTest, LowObstacleIsStillFlownLow)
{
  // 0.30 m 상자는 예전과 같이 가장 낮은 고도(0.8 m)로 넘는다 — 회귀 없음
  setWallHeight(0.30);
  const ProblemSpec spec = makeHeightSpec();
  const int lv = lowestUsableLevel(spec, kWallX, kMidY);
  ASSERT_GE(lv, 0);
  EXPECT_NEAR(spec.levelZ(static_cast<uint8_t>(lv)), 0.80, 1e-9);
}

TEST_F(LayerHeightTest, LowUndrivableObstacleKeepsClearance)
{
  // 10 cm 턱: 단차로 걸려 등급은 fly_over 인데 높이는 주행 가능 높이(0.15 m) 아래다.
  // 2026-11-30: 여유 지도가 높이만 봐서 이런 턱 옆으로 바짝 붙는 경로가 났고,
  // 로봇이 턱 끝에 끼었다.
  setWallHeight(0.10);
  std::static_pointer_cast<LayerTerrainSource>(layer_terrain_)->setHeightGrid(
    height_.get(), 0.01);
  ProblemSpec::Params p;
  p.flight_clearance = 0.8;
  p.ceiling_height = 2.5;
  p.modal = Modal::Hybrid;
  p.min_ground_clearance = 0.30;
  p.clearance_range = 1.0;
  const ProblemSpec spec(master_.get(), layer_terrain_, &model_, p);
  ASSERT_NEAR(spec.terrain(kWallX, kMidY), 0.10, 1e-9);
  EXPECT_FALSE(spec.groundOk(kWallX, kMidY)) << "턱 위에는 서지 못한다";
  for (unsigned int k = 1; k <= 5; ++k) {   // 0.05 ~ 0.25 m
    EXPECT_FALSE(spec.groundOk(kWallX - k, kMidY)) << "턱에서 " << k << " 칸";
  }
  EXPECT_TRUE(spec.groundOk(kWallX - 6, kMidY)) << "0.30 m 는 허용";

  // 밟고넘기는 그대로다 — 0.10 m 는 올라탈 곳이라 여유를 두지 않는다
  p.modal = Modal::RoverClimb;
  const ProblemSpec climb(master_.get(), layer_terrain_, &model_, p);
  EXPECT_TRUE(climb.groundOk(kWallX - 1, kMidY));
  EXPECT_TRUE(climb.groundOk(kWallX, kMidY));
}

TEST_F(LayerHeightTest, StepOverChargesTheRisingEdgeOnce)
{
  // 4 cm 문턱 한 줄 (등급은 주행 가능 그대로). 밟고 올라서는 걸음에만 턱 값이 붙는다.
  const unsigned int sill = kWallX - 4;
  for (unsigned int my = 0; my < kNy; ++my) {
    height_->setCost(sill, my, 4);   // 0.04 m
  }
  const auto edge = [](const ProblemSpec & spec, unsigned int from, unsigned int to) {
      std::vector<ProblemSpec::Edge> out;
      spec.neighbors(State{from, kMidY, GROUND, 0}, out);
      for (const auto & e : out) {
        if (e.next.mode == GROUND && e.next.mx == to && e.next.my == kMidY) {return e.acc;}
      }
      ADD_FAILURE() << from << " -> " << to << " 지상 전이가 없다";
      return drobot_hybrid_planner::CostAccumulator{};
    };
  const drobot_hybrid_planner::CostAccumulator flat = model_.groundMove(kRes);

  // 꺼져 있으면 (기본) 문턱은 평지와 같다 — 예전 동작
  {
    const ProblemSpec spec = makeHeightSpec();
    ASSERT_NEAR(spec.terrain(sill, kMidY), 0.04, 1e-9);
    ASSERT_TRUE(spec.groundOk(sill, kMidY));
    const auto up = edge(spec, sill - 1, sill);
    EXPECT_EQ(up.n_step, 0);
    EXPECT_NEAR(up.eTotal(), flat.eTotal(), 1e-12);
    EXPECT_NEAR(up.time_s, flat.time_s, 1e-12);
  }

  model_.setStepOver(true, 0.015, {0.02, 0.04, 0.05}, {0.0010, 0.0035, 0.0045}, {0.03, 0.23, 0.30});
  const ProblemSpec spec = makeHeightSpec();
  const auto up = edge(spec, sill - 1, sill);        // 올라선다
  const auto down = edge(spec, sill, sill + 1);      // 내려온다
  const auto far = edge(spec, sill - 3, sill - 2);   // 평지
  EXPECT_EQ(up.n_step, 1);
  EXPECT_NEAR(up.e_step, 0.0035, 1e-12);
  EXPECT_NEAR(up.e_ground, flat.e_ground, 1e-12) << "거리 에너지는 그대로다";
  EXPECT_NEAR(up.time_s, flat.time_s + 0.23, 1e-12);
  EXPECT_EQ(down.n_step, 0);
  EXPECT_NEAR(down.eTotal(), flat.eTotal(), 1e-12);
  EXPECT_NEAR(down.time_s, flat.time_s, 1e-12);
  EXPECT_EQ(far.n_step, 0);
  EXPECT_NEAR(far.eTotal(), flat.eTotal(), 1e-12);
}

TEST_F(LayerHeightTest, UnknownHeightFallsBackToGrade)
{
  // 높이 격자가 붙어 있어도 그 칸 높이를 모르면(255) 등급 대표값으로 읽는다
  const ProblemSpec spec = makeHeightSpec();
  EXPECT_NEAR(spec.terrain(kWallX, kMidY), 0.60, 1e-9);
}

TEST_F(LayerHeightTest, TooHighForCeilingIsNotFlown)
{
  // 1.6 m + 최소 여유 0.2 > 최고 고도(천장 2.5 - 로봇 0.25 - 여유 0.5 = 1.75)
  setWallHeight(1.60);
  const ProblemSpec spec = makeHeightSpec();
  ASSERT_GT(1.60 + model_.minFlightClearance(), spec.zMax());
  EXPECT_EQ(lowestUsableLevel(spec, kWallX, kMidY), -1);
}

TEST_F(LayerHeightTest, LethalStaysImpassableEvenWithHeight)
{
  // 높이를 알아도 다른 레이어(LiDAR)가 LETHAL 로 막은 칸은 넘지 않는다
  setWallHeight(0.30);
  master_->setCost(kWallX, kMidY, nav2_costmap_2d::LETHAL_OBSTACLE);
  const ProblemSpec spec = makeHeightSpec();
  EXPECT_EQ(lowestUsableLevel(spec, kWallX, kMidY), -1);
}

TEST_F(LayerHeightTest, LevelsAreBinnedUpward)
{
  // 1 cm 단위 높이가 많아도 후보는 0.1 m 간격으로 묶인다. 올림이라 어느 칸이든
  // 고른 고도가 실제 높이 + 최소 여유 이상이다.
  for (unsigned int my = 0; my < kNy; ++my) {
    height_->setCost(kWallX, my, static_cast<unsigned char>(31 + 3 * my));   // 0.31 ~ 0.88 m
  }
  const ProblemSpec spec = makeHeightSpec(0.10);
  EXPECT_LE(spec.airLevels().size(), 8u) << "높이 20 개가 후보 20 개가 되면 안 된다";
  for (unsigned int my = 0; my < kNy; ++my) {
    const int lv = lowestUsableLevel(spec, kWallX, my);
    ASSERT_GE(lv, 0);
    EXPECT_GE(
      spec.levelZ(static_cast<uint8_t>(lv)),
      spec.terrain(kWallX, my) + model_.minFlightClearance() - 1e-9);
  }
}

TEST_F(LayerHeightTest, LevelsFollowTheMapAfterUpdate)
{
  // 플래너는 지도가 빈 상태에서 만들어진다. 나중에 보인 장애물 높이에 맞춰
  // 후보를 다시 만들어야 그 위로 갈 고도가 생긴다 (createPlan 이 updateAirLevels 를 부른다).
  setWallHeight(0.00);                  // 만들 때는 벽 자리가 평평했다 (후보 0.8 m 하나)
  ProblemSpec spec = makeHeightSpec();
  ASSERT_EQ(spec.airLevels().size(), 1u);
  setWallHeight(1.00);
  EXPECT_EQ(lowestUsableLevel(spec, kWallX, kMidY), -1) << "갱신 전에는 맞는 고도가 없다";
  spec.updateAirLevels();
  EXPECT_GE(lowestUsableLevel(spec, kWallX, kMidY), 0);
}

TEST_F(LayerHeightTest, PruneDropsLevelsTheLowestAlreadyCovers)
{
  // 2026-11-20 시뮬 상황: 바닥이 기울기로 몇 cm 떠 보여(0.1 로 묶임) 0.9 m 후보가 생겼고,
  // 0.5 m 상자의 1.3 m 후보도 있었다. 실제로 고르는 고도는 늘 0.8 m 다.
  for (unsigned int my = 0; my < kNy; ++my) {
    for (unsigned int mx = 0; mx < kWallX; mx += 2) {
      height_->setCost(mx, my, 3);       // 0.03 m (바닥 오차)
    }
  }
  setWallHeight(0.50);
  const ProblemSpec full = makeHeightSpec(0.10, false);
  const ProblemSpec pruned = makeHeightSpec(0.10, true);
  ASSERT_EQ(full.airLevels().size(), 3u) << "0.80 0.90 1.30";
  ASSERT_EQ(pruned.airLevels().size(), 1u) << "0.80 하나면 바닥과 0.5 m 상자를 다 넘는다";
  EXPECT_NEAR(pruned.levelZ(0), 0.80, 1e-9);

  // 고르는 고도는 같다 — 0.5 m 상자 위 가장 낮은 고도는 둘 다 0.8 m
  const int lf = lowestUsableLevel(full, kWallX, kMidY);
  const int lp = lowestUsableLevel(pruned, kWallX, kMidY);
  ASSERT_GE(lf, 0);
  ASSERT_GE(lp, 0);
  EXPECT_NEAR(full.levelZ(static_cast<uint8_t>(lf)), pruned.levelZ(static_cast<uint8_t>(lp)), 1e-9);
  EXPECT_LT(pruned.numStates(), full.numStates()) << "상태공간이 줄어야 한다";
}

TEST_F(LayerHeightTest, PruneKeepsLevelsTallObstaclesNeed)
{
  // 0.8 m 로 못 넘는 장애물(1.0 m)에는 후보가 따로 있어야 한다
  setWallHeight(1.00);
  const ProblemSpec pruned = makeHeightSpec(0.10, true);
  ASSERT_EQ(pruned.airLevels().size(), 2u);
  const int lv = lowestUsableLevel(pruned, kWallX, kMidY);
  ASSERT_GE(lv, 0);
  EXPECT_GE(pruned.levelZ(static_cast<uint8_t>(lv)), 1.00 + model_.minFlightClearance() - 1e-9);
  EXPECT_NEAR(pruned.levelZ(0), 0.80, 1e-9) << "바닥 위 기본 고도는 남는다";
}

TEST_F(LayerHeightTest, WallAdjacentPhantomHeightMakesNoLevel)
{
  // 2026-11-26 narrow1: 벽 앞 바닥 칸(253)에 벽 점이 쌓여 0.90 m 로 기록됐다.
  // 그 높이로 1.70 m 후보가 생겨 계획이 시간 초과였다.
  setWallHeight(0.50);
  const unsigned int mx = kWallX - 2;
  for (unsigned int my = 0; my < kNy; ++my) {
    height_->setCost(mx, my, 90);
    master_->setCost(mx, my, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  }
  const ProblemSpec spec = makeHeightSpec(0.10, true);
  ASSERT_EQ(spec.airLevels().size(), 1u) << "0.8 m 하나 — 벽 옆 가짜 높이로 1.7 m 를 만들지 않는다";
  EXPECT_NEAR(spec.levelZ(0), 0.80, 1e-9);
  // 높이는 그대로라 그 칸 위를 0.8 m 로 날지는 않는다 (피해 간다)
  EXPECT_EQ(lowestUsableLevel(spec, mx, kMidY), -1);
}

TEST_F(LayerHeightTest, SameHeightInFreeCellStillMakesLevel)
{
  // 대조군 — 같은 0.90 m 라도 충돌 칸이 아니면(진짜 장애물) 후보를 만든다
  setWallHeight(0.50);
  const unsigned int mx = kWallX - 2;
  for (unsigned int my = 0; my < kNy; ++my) {
    height_->setCost(mx, my, 90);
  }
  const ProblemSpec spec = makeHeightSpec(0.10, true);
  ASSERT_EQ(spec.airLevels().size(), 2u);
  const int lv = lowestUsableLevel(spec, mx, kMidY);
  ASSERT_GE(lv, 0);
  EXPECT_NEAR(spec.levelZ(static_cast<uint8_t>(lv)), 1.70, 1e-9);
}

TEST_F(LayerHeightTest, AirBodyKeepsAwayFromTallObstacle)
{
  // 2026-11-29 hard_corridor: 중심 칸만 보니 비행이 벽 모서리를 5 cm 옆으로 스쳤다.
  // 1.0 m 장애물 옆 0.25 m 칸 — 중심만 보면 0.8 m 로 날 수 있지만, 몸체 반경 0.35 m 면
  // 장애물이 몸체 아래에 들어오므로 1.2 m 이상이어야 한다.
  setWallHeight(1.00);
  const unsigned int near = kWallX - 5;   // 0.25 m 옆
  const unsigned int far = kWallX - 8;    // 0.40 m 옆
  const ProblemSpec center = makeHeightSpec(0.10, false, 0.0);
  const ProblemSpec body = makeHeightSpec(0.10, false, 0.35);
  ASSERT_GE(lowestUsableLevel(center, near, kMidY), 0);
  const int lc = lowestUsableLevel(center, near, kMidY);
  EXPECT_NEAR(center.levelZ(static_cast<uint8_t>(lc)), 0.80, 1e-9);
  const int lv = lowestUsableLevel(body, near, kMidY);
  ASSERT_GE(lv, 0);
  EXPECT_GE(body.levelZ(static_cast<uint8_t>(lv)), 1.00 + model_.minFlightClearance() - 1e-9);
  // 반경 밖이면 예전처럼 낮게 난다
  const int lf = lowestUsableLevel(body, far, kMidY);
  ASSERT_GE(lf, 0);
  EXPECT_NEAR(body.levelZ(static_cast<uint8_t>(lf)), 0.80, 1e-9);
}

TEST_F(LayerHeightTest, AirCheckByAltitudeMatchesLevelsAndBodyRadius)
{
  // airOkAtZ 는 airOkAt 과 같은 판정을 고도 값으로 받는다 — 스무딩의 직선 지름길이 쓴다.
  // 2026-11-30 scn_tall · drone_only: 스무딩이 중심 칸의 높이만 봐서, 탐색이 몸체 반경만큼
  // 떨어뜨려 놓은 비행 경로를 넘을 수 없는 벽 한 칸 옆(0.09 m)으로 다시 당겼다.
  setWallHeight(1.00);
  const unsigned int near = kWallX - 5;   // 0.25 m 옆 — 몸체 반경 0.35 m 안
  const unsigned int far = kWallX - 8;    // 0.40 m 옆 — 밖
  const ProblemSpec center = makeHeightSpec(0.10, false, 0.0);
  const ProblemSpec body = makeHeightSpec(0.10, false, 0.35);
  const double need = 1.00 + model_.minFlightClearance();

  EXPECT_TRUE(center.airOkAtZ(near, kMidY, 0.80)) << "중심 칸만 보면 0.8 m 로 지난다";
  EXPECT_FALSE(body.airOkAtZ(near, kMidY, 0.80)) << "몸체 반경 안에 1.0 m 벽이 있다";
  EXPECT_FALSE(body.airOkAtZ(near, kMidY, need - 0.05));
  EXPECT_TRUE(body.airOkAtZ(near, kMidY, need));
  EXPECT_TRUE(body.airOkAtZ(far, kMidY, 0.80)) << "반경 밖이면 낮게 날아도 된다";
  EXPECT_FALSE(body.airOkAtZ(far, kMidY, body.zMax() + 0.05)) << "천장 여유를 넘는 고도";
  EXPECT_FALSE(body.airOkAtZ(kNx, kMidY, 0.80)) << "지도 밖";

  // 후보 고도마다 airOkAt 과 같은 답
  for (const unsigned int mx : {near, far, kWallX}) {
    for (size_t lv = 0; lv < body.airLevels().size(); ++lv) {
      EXPECT_EQ(
        body.airOkAt(mx, kMidY, static_cast<uint8_t>(lv)),
        body.airOkAtZ(mx, kMidY, body.levelZ(static_cast<uint8_t>(lv))))
        << "mx " << mx << " level " << lv;
    }
  }
}

TEST_F(LayerHeightTest, AirBodyCannotSkimLethalWall)
{
  // LETHAL(벽) 옆 반경 안 칸은 어떤 고도로도 날 수 없다
  for (unsigned int my = 0; my < kNy; ++my) {
    master_->setCost(kWallX, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const ProblemSpec body = makeHeightSpec(0.10, false, 0.35);
  EXPECT_EQ(lowestUsableLevel(body, kWallX - 5, kMidY), -1);
  EXPECT_GE(lowestUsableLevel(body, kWallX - 8, kMidY), 0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
