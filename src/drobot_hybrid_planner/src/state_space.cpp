// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "drobot_hybrid_planner/state_space.hpp"

#include <algorithm>
#include <set>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

// NO_INFORMATION 등 cost 상수는 별도 헤더에 있다.
// costmap_2d.hpp 만으로는 안 딸려온다.
#include <nav2_costmap_2d/cost_values.hpp>

namespace drobot_hybrid_planner
{

namespace
{
// 8방향 이웃: (dx, dy, 거리배수)
struct Neighbor { int dx; int dy; double k; };
constexpr double kSqrt2 = 1.41421356237309504880;

const Neighbor kNeighbors8[] = {
  {1, 0, 1.0}, {-1, 0, 1.0}, {0, 1, 1.0}, {0, -1, 1.0},
  {1, 1, kSqrt2}, {1, -1, kSqrt2}, {-1, 1, kSqrt2}, {-1, -1, kSqrt2},
};
const Neighbor kNeighbors4[] = {
  {1, 0, 1.0}, {-1, 0, 1.0}, {0, 1, 1.0}, {0, -1, 1.0},
};
}  // namespace


// ---------------------------------------------------------------------------
// CostmapTerrainSource
// ---------------------------------------------------------------------------
double CostmapTerrainSource::heightAt(unsigned int mx, unsigned int my) const
{
  const unsigned char c = costmap_->getCost(mx, my);
  if (c <= cfg_.free_max) {return cfg_.h_free;}
  if (c <= cfg_.rover_max) {return cfg_.h_rover;}
  if (c <= cfg_.flyover_max) {return cfg_.h_flyover;}
  return cfg_.h_impassable;
}

bool CostmapTerrainSource::roverTraversable(unsigned int mx, unsigned int my) const
{
  const unsigned char c = costmap_->getCost(mx, my);
  // NO_INFORMATION(255)은 보수적으로 통과 불가로 본다.
  if (c == nav2_costmap_2d::NO_INFORMATION) {return false;}
  return c <= cfg_.rover_max;
}


// ---------------------------------------------------------------------------
// LayerTerrainSource
// ---------------------------------------------------------------------------
double LayerTerrainSource::heightAt(unsigned int mx, unsigned int my) const
{
  // LiDAR 등 다른 레이어가 LETHAL 로 막은 곳은 높이를 모르므로 통과 불가.
  // 비행도 막아야 한다 — 안 그러면 등급 격자가 못 본 장애물 위로 충돌 고도
  // 계획이 나온다 (COST_HEIGHT_CONTRACT.md 4절).
  if (master_->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {
    return cfg_.h_impassable;
  }
  const unsigned char g = grade_->getCost(mx, my);
  if (g == nav2_costmap_2d::NO_INFORMATION) {return cfg_.h_free;}   // 미관측 — 낙관
  if (g > cfg_.flyover_max) {return cfg_.h_impassable;}
  // 실제 높이를 알면 그걸 쓴다. 등급은 '어떻게 지나가나', 높이는 '얼마나 높이 날아야 하나'.
  if (height_ != nullptr) {
    const unsigned char v = height_->getCost(mx, my);
    if (v != nav2_costmap_2d::NO_INFORMATION) {return v * height_unit_;}
  }
  if (g <= cfg_.free_max) {return cfg_.h_free;}
  if (g <= cfg_.rover_max) {return cfg_.h_rover;}
  if (g <= cfg_.flyover_max) {return cfg_.h_flyover;}
  return cfg_.h_impassable;
}

bool LayerTerrainSource::roverTraversable(unsigned int mx, unsigned int my) const
{
  // 지형만 본다. 충돌(footprint)은 collides() 가 따로 판정한다.
  const unsigned char g = grade_->getCost(mx, my);
  if (g == nav2_costmap_2d::NO_INFORMATION) {return true;}          // 미관측 — 낙관
  return g <= cfg_.rover_max;
}

bool LayerTerrainSource::collides(unsigned int mx, unsigned int my) const
{
  const unsigned char c = master_->getCost(mx, my);
  if (c == nav2_costmap_2d::LETHAL_OBSTACLE) {return true;}
  // 출발점 주변의 253 은 빠져나갈 수 있게 둔다 (relaxInscribedAround)
  return c == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE && !relaxed(mx, my);
}

bool LayerTerrainSource::relaxed(unsigned int mx, unsigned int my) const
{
  if (relax_r_ == 0) {return false;}
  const int64_t dx = static_cast<int64_t>(mx) - static_cast<int64_t>(relax_mx_);
  const int64_t dy = static_cast<int64_t>(my) - static_cast<int64_t>(relax_my_);
  const int64_t r = static_cast<int64_t>(relax_r_);
  return dx * dx + dy * dy <= r * r;
}

bool LayerTerrainSource::observed(unsigned int mx, unsigned int my) const
{
  return grade_->getCost(mx, my) != nav2_costmap_2d::NO_INFORMATION;
}


// ---------------------------------------------------------------------------
// ProblemSpec
// ---------------------------------------------------------------------------
ProblemSpec::ProblemSpec(
  nav2_costmap_2d::Costmap2D * costmap,
  std::shared_ptr<TerrainSource> terrain,
  const EnergyModel * model,
  const Params & params)
: costmap_(costmap), terrain_(std::move(terrain)), model_(model), params_(params)
{
  z_max_ = model_->maxFlightAltitude(params_.ceiling_height);

  // 3D: 고도가 h + flight_clearance 로 고정이므로 h + clearance <= z_max
  h_limit_ = z_max_ - params_.flight_clearance;

  buildAirBody();
  buildAirLevels();

  // 비행 거리 구간 수. fbin 이 uint8_t 라 255 를 넘지 않게 한다.
  // 구간 폭이 너무 작으면 폭을 넓혀서라도 상한을 지킨다 (제약은 flown 으로 정확히 건다).
  if (limitsFlight()) {
    const double bin = std::max(params_.flight_distance_bin, 1e-3);
    n_fbins_ = static_cast<unsigned int>(
      std::min(255.0, std::ceil(params_.max_flight_distance / bin)));
    n_fbins_ = std::max(n_fbins_, 1u);
    params_.flight_distance_bin = params_.max_flight_distance / n_fbins_;
  }

  // 1m 이동의 최소 비용 (휴리스틱 하한용).
  // 예전에는 '비행은 지상보다 비싸다' 고 보고 지상 단가만 썼다. 그런데
  // derived 세트는 비행 0.78 < 지상 0.80 (1m 당 비용)이라 휴리스틱이 실제
  // 비용을 넘어 admissible 하지 않았다 — A* 가 최적해를 보장하지 못한다.
  // 두 단가 중 작은 쪽을 쓴다. 비행 단가는 ground effect 없는 값(가장 싼 경우),
  // 이착륙 고정비는 0 으로 본다 (하한이므로).
  const double ground = model_->cost(model_->groundMove(1.0));
  const double air = model_->cost(model_->airMoveHorizontal(1.0, 1e3));
  // DroneOnly 는 주행이 없으므로 비행 단가만 본다 (하한이 더 타이트해진다).
  if (!allowFly()) {
    unit_cost_min_ = ground;
  } else if (!allowDrive()) {
    unit_cost_min_ = air;
  } else {
    unit_cost_min_ = std::min(ground, air);
  }

  // 경로 여유 지도. 플래너는 계획마다 다시 만든다 (createPlan).
  // 여유 비용은 0 이상이라 위 휴리스틱 하한은 그대로 admissible 하다.
  updateClearance();
}


bool ProblemSpec::inBounds(unsigned int mx, unsigned int my) const
{
  return mx < costmap_->getSizeInCellsX() && my < costmap_->getSizeInCellsY();
}

double ProblemSpec::terrain(unsigned int mx, unsigned int my) const
{
  return terrain_->heightAt(mx, my);
}

bool ProblemSpec::groundOk(unsigned int mx, unsigned int my) const
{
  if (!inBounds(mx, my)) {return false;}
  // footprint 가 장애물과 겹치면 어느 modal 이든 못 선다.
  // (밟고넘기도 — 장애물 '위'는 갈 수 있어도 벽에 몸이 끼는 자리는 안 된다)
  if (terrain_->collides(mx, my)) {return false;}
  // 이 modal 에서 '설 수 없는 지형' 에 너무 붙은 칸 (경로 여유, 꺼져 있으면 통과).
  // collides() 는 master 의 LETHAL·INSCRIBED 만 보므로, inflation 이 안 붙는
  // 1.2 m 이하 장애물(상자)에는 몸체 충돌 검사가 없었다 — 이게 그 구멍을 막는다.
  if (!clearanceOk(mx, my)) {return false;}
  if (!allowClimb()) {
    return terrain_->roverTraversable(mx, my);
  }
  // 밟고넘기 modal 에서는 장애물 위(<= roverHLimit)도 '있을 수 있는 곳'이다.
  // 1e-9 여유는 0.70m 장애물이 부동소수 오차로 걸러지는 걸 막기 위함.
  const double h = terrain_->heightAt(mx, my);
  return h <= roverHLimit() + 1e-9;
}

bool ProblemSpec::nearestGroundCell(
  unsigned int mx, unsigned int my, unsigned int radius_cells,
  unsigned int & ox, unsigned int & oy) const
{
  const int64_t r = static_cast<int64_t>(radius_cells);
  int64_t best = -1;
  for (int64_t dy = -r; dy <= r; ++dy) {
    for (int64_t dx = -r; dx <= r; ++dx) {
      const int64_t d2 = dx * dx + dy * dy;
      if (d2 > r * r || (best >= 0 && d2 >= best)) {continue;}
      const int64_t x = static_cast<int64_t>(mx) + dx;
      const int64_t y = static_cast<int64_t>(my) + dy;
      if (x < 0 || y < 0) {continue;}
      if (!groundOk(static_cast<unsigned int>(x), static_cast<unsigned int>(y))) {continue;}
      best = d2;
      ox = static_cast<unsigned int>(x);
      oy = static_cast<unsigned int>(y);
    }
  }
  return best >= 0;
}

bool ProblemSpec::takeoffOk(unsigned int mx, unsigned int my) const
{
  if (params_.min_takeoff_clearance <= 0.0 || clearance_.empty()) {return true;}
  return clearance(mx, my) >= params_.min_takeoff_clearance - 1e-6;
}

bool ProblemSpec::landingOk(unsigned int mx, unsigned int my) const
{
  if (!groundOk(mx, my)) {return false;}
  // 착륙점은 내려앉은 뒤 돌거나 움직일 수 있을 만큼 떨어져야 한다 (min_landing_clearance)
  if (params_.min_landing_clearance > 0.0 && !clearance_.empty() &&
    clearance(mx, my) < params_.min_landing_clearance - 1e-6)
  {
    return false;
  }
  // 주행은 미관측을 평지로 보고 들어가 본다 (가 보면 보인다).
  // 착륙은 다르다 — 카메라가 못 본 장애물 윗면도 '평지'로 보이므로
  // 거기 내려앉으면 장애물 속에 박힌다. 2026-10-02 시뮬에서 실제로 그랬다.
  return !params_.land_only_on_observed || terrain_->observed(mx, my);
}


// ---------------------------------------------------------------------------
// 경로 여유 — A* 가 로봇을 점으로 보고 장애물에 바짝 붙는 것을 막는다.
//
// 2026-10-02 시뮬: 경로가 상자 모서리를 바짝 돌아 로봇이 모서리에 박혔다
// (base_map_h0.5, 3회 중 2회 aborted, 1회는 뒤집힘). Nav2 순정 플래너는 inflation
// 비용을 이동 비용에 더해 가운데를 고르지만, 이 플래너는 inflation 을 충돌(253·254)
// 에만 쓰고, 상자처럼 1.2 m 이하 장애물에는 inflation 자체가 안 붙는다.
// 그래서 'modal 기준으로 설 수 없는 칸' 까지의 거리를 직접 재서
//   (1) min_ground_clearance 보다 가까우면 주행·착륙 불가
//   (2) 가까울수록 clearance_weight·exp(-decay·(d - min)) 만큼 1 m 당 비용 추가
// 를 건다. 비용은 E·T 와 별도 항(CostAccumulator::clearance_penalty)이다.
// ---------------------------------------------------------------------------
bool ProblemSpec::groundObstacle(unsigned int mx, unsigned int my) const
{
  // groundOk 의 지형 판정과 같은 기준이다 — roverHLimit 이 우회와 밟고넘기를 가른다.
  // 밟고넘기(0.7 m)에서는 0.5 m 상자가 장애물이 아니라 올라탈 곳이다.
  // LayerTerrainSource 는 master LETHAL 칸을 h_impassable 로 돌려주므로 벽도 걸린다.
  // 미관측 칸은 평지로 읽혀 장애물이 아니다 — '주행은 낙관' 과 같다.
  if (terrain_->heightAt(mx, my) > roverHLimit() + 1e-9) {return true;}
  // 높이는 낮아도 설 수 없는 지형 — 단차로 걸린 5~15 cm 턱 같은 것. 2026-11-30
  //   실제 높이(ElevationHeightLayer)를 읽게 된 뒤로 '등급은 fly_over, 높이는 0.15 m 이하' 인
  //   칸이 생겼다. groundOk 는 그 칸을 막는데(등급) 여기서는 높이만 봐서 여유를 두지 않았고,
  //   경로가 10 cm 턱의 끝을 스쳐 로봇이 거기 끼었다 (돌아가는 길에서 185 s 시간 초과).
  //   우회·하이브리드에서는 groundOk 와 같은 판정(등급)을 쓴다. 밟고넘기는 groundOk 가
  //   높이만 보므로 여기서도 높이만 본다.
  return !allowClimb() && !terrain_->roverTraversable(mx, my);
}

void ProblemSpec::updateClearance()
{
  if (!clearanceEnabled()) {
    clearance_.clear();
    return;
  }
  const unsigned int nx = costmap_->getSizeInCellsX();
  const unsigned int ny = costmap_->getSizeInCellsY();
  const double res = costmap_->getResolution();
  // 판정에 필요한 거리까지만 잰다. 그보다 먼 칸은 '충분히 멀다' 값으로 남는다.
  const float far = static_cast<float>(
    std::max(params_.clearance_range, params_.min_ground_clearance) + res);
  clearance_.assign(static_cast<size_t>(nx) * ny, far);

  // 장애물 칸 전부에서 동시에 퍼져 나가는 다익스트라 (8방향, 대각은 √2 칸).
  // 정확한 유클리드 거리보다 최대 8 % 쯤 길게 나오지만 (chamfer 근사) 여유 판정에는 충분하다.
  using Item = std::pair<float, size_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  for (unsigned int my = 0; my < ny; ++my) {
    for (unsigned int mx = 0; mx < nx; ++mx) {
      if (!groundObstacle(mx, my)) {continue;}
      const size_t i = static_cast<size_t>(my) * nx + mx;
      clearance_[i] = 0.0f;
      open.push({0.0f, i});
    }
  }
  while (!open.empty()) {
    const Item top = open.top();
    open.pop();
    const float d = top.first;
    const size_t i = top.second;
    if (d > clearance_[i]) {continue;}   // 더 짧은 거리로 이미 갱신된 칸
    const int mx = static_cast<int>(i % nx);
    const int my = static_cast<int>(i / nx);
    for (const auto & nb : kNeighbors8) {
      const int x = mx + nb.dx;
      const int y = my + nb.dy;
      const bool inside = x >= 0 && y >= 0 &&
        x < static_cast<int>(nx) && y < static_cast<int>(ny);
      if (!inside) {continue;}
      const float nd = d + static_cast<float>(nb.k * res);
      if (nd >= far) {continue;}
      const size_t j = static_cast<size_t>(y) * nx + static_cast<size_t>(x);
      if (nd < clearance_[j]) {
        clearance_[j] = nd;
        open.push({nd, j});
      }
    }
  }
}

double ProblemSpec::clearance(unsigned int mx, unsigned int my) const
{
  if (clearance_.empty() || !inBounds(mx, my)) {
    return std::numeric_limits<double>::infinity();
  }
  return clearance_[static_cast<size_t>(my) * costmap_->getSizeInCellsX() + mx];
}

bool ProblemSpec::clearanceOk(unsigned int mx, unsigned int my) const
{
  if (params_.min_ground_clearance <= 0.0 || clearance_.empty()) {return true;}
  // 출발점 주변은 풀어 준다 — 이미 장애물 옆에 서 있어도 빠져나갈 수 있게
  if (relax_r_ > 0) {
    const int64_t dx = static_cast<int64_t>(mx) - static_cast<int64_t>(relax_mx_);
    const int64_t dy = static_cast<int64_t>(my) - static_cast<int64_t>(relax_my_);
    const int64_t r = static_cast<int64_t>(relax_r_);
    if (dx * dx + dy * dy <= r * r) {return true;}
  }
  // float 로 저장한 거리라 아주 작은 여유를 둔다 (6 칸 × 0.05 m = 0.30 이 걸러지지 않게)
  return clearance(mx, my) >= params_.min_ground_clearance - 1e-6;
}

double ProblemSpec::clearancePenaltyPerMeter(unsigned int mx, unsigned int my) const
{
  if (params_.clearance_weight <= 0.0 || clearance_.empty()) {return 0.0;}
  const double d = clearance(mx, my);
  if (d >= params_.clearance_range) {return 0.0;}
  // Nav2 InflationLayer 와 같은 모양 — 최소 여유에서 최대, 멀어질수록 지수적으로 준다
  const double x = std::max(0.0, d - params_.min_ground_clearance);
  return params_.clearance_weight * std::exp(-params_.clearance_decay * x);
}

double ProblemSpec::segmentClearancePenalty(double ax, double ay, double bx, double by) const
{
  if (params_.clearance_weight <= 0.0 || clearance_.empty()) {return 0.0;}
  // 격자 간격으로 짚으며 groundEdge 와 같은 사다리꼴 규칙으로 더한다
  const double d = std::hypot(bx - ax, by - ay);
  const double res = costmap_->getResolution();
  const int n = std::max(1, static_cast<int>(std::lround(d / res)));
  const double step = d / n;
  unsigned int mx = 0, my = 0;
  const auto at = [&](double x, double y) {
      return costmap_->worldToMap(x, y, mx, my) ? clearancePenaltyPerMeter(mx, my) : 0.0;
    };
  double total = 0.0;
  double prev = at(ax, ay);
  for (int i = 1; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const double cur = at(ax + (bx - ax) * t, ay + (by - ay) * t);
    total += 0.5 * (prev + cur) * step;
    prev = cur;
  }
  return total;
}


CostAccumulator ProblemSpec::groundEdge(
  unsigned int mx, unsigned int my,
  unsigned int nx, unsigned int ny, double dist) const
{
  // 올라가는 스텝에만 등반 비용이 붙는다 (roverClimbMove 주석 참고).
  CostAccumulator acc = allowClimb() ?
    model_->roverClimbMove(dist, terrain(nx, ny) - terrain(mx, my)) :
    model_->groundMove(dist);
  // 낮은 턱(단차 한계 이하)을 밟고 올라서는 값 — 에너지 세트의 step_over 표. 꺼져 있으면 0 이라
  // 예전과 같다. 밟고넘기 modal 은 위의 등반 비용이 높이차를 이미 센다.
  if (!allowClimb() && model_->stepOverEnabled()) {
    acc += model_->stepOver(terrain(nx, ny) - terrain(mx, my));
  }
  // 경로 여유 — 두 칸 값의 평균 × 거리 (사다리꼴). 꺼져 있으면 0 이라 예전과 같다.
  acc.clearance_penalty =
    0.5 * (clearancePenaltyPerMeter(mx, my) + clearancePenaltyPerMeter(nx, ny)) * dist;
  return acc;
}

void ProblemSpec::buildAirLevels()
{
  // 맵에 실제로 존재하는 지형 높이만 후보로 삼는다.
  // 그 위 flight_clearance 만큼이 그 장애물을 넘기 위한 최소 고도다.
  // 그보다 높이 날 이유가 없고, 낮게 날면 걸린다.
  //
  // CostmapTerrainSource 는 cost 를 4등급으로 읽으므로 후보가 많아야 3~4개다.
  // 상태공간이 그만큼만 늘어난다.
  //
  // 실제 높이(ElevationHeightLayer)를 쓰면 높이가 1 cm 단위로 많아서 air_level_step
  // 간격으로 올림해 묶는다. 올림이라 묶인 후보로도 실제 높이 + 최소 여유를 지킨다.
  //
  // h + flight_clearance 가 천장 제약(z_max)을 넘어도 h + 최소 여유가 그 안이면
  // z_max 를 후보로 넣는다. 등급 높이(0.60 m 하나)를 쓸 때는 이런 칸이 없었지만,
  // 실제 높이에서는 0.95 ~ 1.2 m 장애물이 생기고 그 위로 갈 고도가 따로 있어야 한다.
  const double step = params_.air_level_step;
  const double min_clr = model_->minFlightClearance();
  std::set<double> heights;
  const unsigned int nx = costmap_->getSizeInCellsX();
  const unsigned int ny = costmap_->getSizeInCellsY();
  for (unsigned int my = 0; my < ny; ++my) {
    for (unsigned int mx = 0; mx < nx; ++mx) {
      // 충돌 칸(254·253)의 높이로는 후보를 만들지 않는다. 2026-11-26
      //   벽면이 칸 경계에 있으면 카메라가 본 벽 점이 벽 앞 바닥 칸에 쌓여, 그 칸(253)이
      //   0.84~0.95 m 로 기록됐다. 그 높이로 1.70 m 후보가 생겨 비행 상태가 두 배가 됐고
      //   narrow1 + derived 계획이 매번 시간 초과였다. 이 칸은 주행 금지이고 비행도
      //   airOkAt 이 높이 + 최소 여유를 그대로 요구하므로, 후보만 안 만들 뿐 피해 간다.
      //   진짜 장애물의 안쪽 칸(200)은 충돌 칸이 아니라 후보가 그대로 생긴다.
      if (terrain_->collides(mx, my)) {continue;}
      double h = terrain_->heightAt(mx, my);
      if (step > 0.0) {h = std::ceil(h / step - 1e-9) * step;}
      if (h + min_clr > z_max_ + 1e-9) {continue;}      // 어떤 고도로도 못 넘는 높이
      heights.insert(h);
    }
  }

  std::set<double> levels;
  for (const double h : heights) {           // std::set 이라 낮은 높이부터
    const double z = std::min(h + params_.flight_clearance, z_max_);
    // prune: 이미 있는 가장 높은 후보가 이 높이 + 최소 여유를 넘으면 그 후보로 넘는다.
    // 높이를 올림차순으로 보므로 가장 높은 후보 하나만 보면 된다.
    if (params_.prune_air_levels && !levels.empty() &&
      *levels.rbegin() >= h + min_clr - 1e-9)
    {
      continue;
    }
    levels.insert(z);
  }
  // 최소 하나는 있어야 이륙이 가능하다 (평지 위 비행)
  if (levels.empty()) {
    levels.insert(std::min(params_.flight_clearance, z_max_));
  }

  air_levels_.assign(levels.begin(), levels.end());

  // level 을 uint8_t 로 담으므로 상한을 넘지 않는지 확인한다.
  // 등급 기반 지형에서는 실제로 몇 개뿐이라 걸릴 일이 없다.
  if (air_levels_.size() > 255) {
    air_levels_.resize(255);
  }
}

bool ProblemSpec::airObservedOk(unsigned int mx, unsigned int my) const
{
  return !params_.fly_only_over_observed || terrain_->observed(mx, my);
}

bool ProblemSpec::airOkAt(unsigned int mx, unsigned int my, uint8_t level) const
{
  if (level >= air_levels_.size()) {return false;}
  return airOkAtZ(mx, my, air_levels_[level]);
}

bool ProblemSpec::airOkAtZ(unsigned int mx, unsigned int my, double z) const
{
  if (!inBounds(mx, my)) {return false;}
  // 미관측 칸은 높이 0(평지)으로 읽혀, 그 위로 가장 낮은 고도가 나왔다.
  // 실제로는 못 본 장애물이 있을 수 있다 — 높이를 모르면 날지 않는다.
  if (!airObservedOk(mx, my)) {return false;}
  // 높이는 몸체 반경 안의 최댓값이다 (airTerrain). 중심 칸만 보면 넘을 수 없는 벽 바로 옆을 지난다.
  const double h = airTerrain(mx, my);
  return z >= h + model_->minFlightClearance() - 1e-9 && z <= z_max_ + 1e-9;
}

double ProblemSpec::airTerrain(unsigned int mx, unsigned int my) const
{
  if (air_height_.empty()) {return terrain(mx, my);}
  return air_height_[static_cast<size_t>(my) * costmap_->getSizeInCellsX() + mx];
}

void ProblemSpec::buildAirBody()
{
  // 몸체 반경 안 최대 높이 지도 (air_body_radius 주석). 원판 최대 필터를 두 단계로 만든다:
  //   1) 행마다 반폭 w (0..r) 의 구간 최댓값
  //   2) 칸마다, 위아래 행 dy 에서 반폭 floor(sqrt(r^2 - dy^2)) 의 값 중 최댓값
  // r = 7 칸(0.35 m), 600x400 격자에서 약 2 천만 번 비교 — 계획마다 한 번이라 감당된다.
  air_height_.clear();
  if (params_.air_body_radius <= 0.0) {return;}
  const int nx = static_cast<int>(costmap_->getSizeInCellsX());
  const int ny = static_cast<int>(costmap_->getSizeInCellsY());
  const double res = costmap_->getResolution();
  const int r = static_cast<int>(std::ceil(params_.air_body_radius / res - 1e-9));
  const size_t n = static_cast<size_t>(nx) * static_cast<size_t>(ny);

  std::vector<float> base(n);
  for (int y = 0; y < ny; ++y) {
    for (int x = 0; x < nx; ++x) {
      base[static_cast<size_t>(y) * nx + x] = static_cast<float>(
        terrain(static_cast<unsigned int>(x), static_cast<unsigned int>(y)));
    }
  }
  std::vector<int> half(r + 1);
  for (int dy = 0; dy <= r; ++dy) {
    half[dy] = static_cast<int>(std::floor(std::sqrt(static_cast<double>(r * r - dy * dy)) + 1e-9));
  }
  std::vector<std::vector<float>> rowmax(r + 1, std::vector<float>(n));
  for (int w = 0; w <= r; ++w) {
    auto & out = rowmax[w];
    for (int y = 0; y < ny; ++y) {
      const size_t row = static_cast<size_t>(y) * nx;
      for (int x = 0; x < nx; ++x) {
        float m = base[row + x];
        const int x0 = std::max(0, x - w), x1 = std::min(nx - 1, x + w);
        for (int k = x0; k <= x1; ++k) {
          m = std::max(m, base[row + k]);
        }
        out[row + x] = m;
      }
    }
  }
  air_height_.assign(n, 0.0f);
  for (int y = 0; y < ny; ++y) {
    for (int x = 0; x < nx; ++x) {
      float m = base[static_cast<size_t>(y) * nx + x];
      for (int dy = -r; dy <= r; ++dy) {
        const int yy = y + dy;
        if (yy < 0 || yy >= ny) {continue;}
        m = std::max(m, rowmax[half[std::abs(dy)]][static_cast<size_t>(yy) * nx + x]);
      }
      air_height_[static_cast<size_t>(y) * nx + x] = m;
    }
  }
}

bool ProblemSpec::diagOkGround(unsigned int mx, unsigned int my, int dx, int dy) const
{
  if (dx == 0 || dy == 0) {return true;}
  return groundOk(mx + dx, my) && groundOk(mx, my + dy);
}

bool ProblemSpec::diagOkAir(
  unsigned int mx, unsigned int my, int dx, int dy, uint8_t level) const
{
  if (dx == 0 || dy == 0) {return true;}
  return airOkAt(mx + dx, my, level) && airOkAt(mx, my + dy, level);
}


void ProblemSpec::neighbors(const State & s, std::vector<Edge> & out) const
{
  out.clear();
  const double res = costmap_->getResolution();
  const Neighbor * nb = params_.allow_diagonal ? kNeighbors8 : kNeighbors4;
  const size_t n_nb = params_.allow_diagonal ? 8 : 4;

  if (s.mode == GROUND) {
    // 1) 지상 이동 (DroneOnly 는 건너뛴다 — 바퀴로 움직이지 않는다)
    for (size_t i = 0; allowDrive() && i < n_nb; ++i) {
      const int nx = static_cast<int>(s.mx) + nb[i].dx;
      const int ny = static_cast<int>(s.my) + nb[i].dy;
      if (nx < 0 || ny < 0) {continue;}
      const auto ux = static_cast<unsigned int>(nx);
      const auto uy = static_cast<unsigned int>(ny);
      if (!groundOk(ux, uy)) {continue;}
      if (params_.check_diagonal_corners &&
        !diagOkGround(s.mx, s.my, nb[i].dx, nb[i].dy))
      {
        continue;
      }
      out.push_back(
        {{ux, uy, GROUND, 0}, groundEdge(s.mx, s.my, ux, uy, nb[i].k * res)});
    }
    // 2) 이륙 — 어느 고도로 뜰지 여기서 정한다 (hybrid · drone_only modal 에서만).
    //    3D 에서 고도를 정하는 유일한 순간이다. 이후 비행 구간 내내 고정된다.
    if (allowFly() && takeoffOk(s.mx, s.my)) {
      for (size_t lv = 0; lv < air_levels_.size(); ++lv) {
        const auto level = static_cast<uint8_t>(lv);
        if (!airOkAt(s.mx, s.my, level)) {continue;}
        out.push_back({{s.mx, s.my, AIR, level, 0, 0.0f}, model_->takeoff(air_levels_[lv])});
      }
    }

  } else {
    // 3) 공중 이동 — 고도가 고정이므로 수직 비용도, 상승각 검사도 없다.
    //
    //    고도를 바꾸려면 착륙 후 다시 이륙해야 한다.
    //    그 비용은 takeoff/landing 으로 정상 계상되므로 공짜가 아니다.
    const double z = air_levels_[s.level];
    for (size_t i = 0; i < n_nb; ++i) {
      const int nx = static_cast<int>(s.mx) + nb[i].dx;
      const int ny = static_cast<int>(s.my) + nb[i].dy;
      if (nx < 0 || ny < 0) {continue;}
      const auto ux = static_cast<unsigned int>(nx);
      const auto uy = static_cast<unsigned int>(ny);
      if (!airOkAt(ux, uy, s.level)) {continue;}
      if (params_.check_diagonal_corners &&
        !diagOkAir(s.mx, s.my, nb[i].dx, nb[i].dy, s.level))
      {
        continue;
      }

      // 비행 한 구간 거리 제약 (max_flight_segment). 정확한 누적 거리로 건다.
      const double step = nb[i].k * res;
      const double flown = static_cast<double>(s.flown) + step;
      uint8_t fbin = 0;
      if (limitsFlight()) {
        // 1 mm 여유: mode_manager 는 착륙점까지의 거리를 좌표로 다시 재서
        // dist > 한계 로 검사한다. 칸 중심 좌표의 부동소수 오차로 정확히 5.00 m
        // 비행이 '초과' 로 찍힌 것을 확인했다.
        if (flown > params_.max_flight_distance - 1e-3) {continue;}
        fbin = static_cast<uint8_t>(std::min<double>(
            n_fbins_ - 1, std::floor(flown / params_.flight_distance_bin)));
      }

      // clearance 는 보수적으로 더 낮은 쪽을 쓴다
      const double clr = std::min(z - terrain(s.mx, s.my), z - terrain(ux, uy));

      CostAccumulator acc = model_->airMoveHorizontal(step, clr);
      // 평면 여유 — groundEdge 와 같은 사다리꼴 (ProblemParams::air_clearance)
      if (params_.air_clearance) {
        acc.clearance_penalty =
          0.5 * (clearancePenaltyPerMeter(s.mx, s.my) + clearancePenaltyPerMeter(ux, uy)) * step;
      }
      out.push_back({{ux, uy, AIR, s.level, fbin, static_cast<float>(flown)}, acc});
    }
    // 4) 착륙 — 로버가 설 수 있고, 센서가 본 셀에만 (landingOk 주석 참고)
    if (landingOk(s.mx, s.my)) {
      out.push_back({{s.mx, s.my, GROUND, 0}, model_->landing(z)});
    }
  }
}


double ProblemSpec::heuristic(const State & s, const State & goal) const
{
  // 8방향 이동이므로 옥타일 거리 (유클리드보다 타이트하면서 admissible)
  const double dx = std::fabs(static_cast<double>(s.mx) - static_cast<double>(goal.mx));
  const double dy = std::fabs(static_cast<double>(s.my) - static_cast<double>(goal.my));
  const double d_cells = params_.allow_diagonal ?
    (dx + dy) + (kSqrt2 - 2.0) * std::min(dx, dy) :
    (dx + dy);
  const double octile = unit_cost_min_ * d_cells * costmap_->getResolution();
  if (h_map_.empty()) {return octile;}
  const size_t idx = static_cast<size_t>(s.my) * costmap_->getSizeInCellsX() + s.mx;
  const float hm = (s.mode == AIR && !h_air_.empty()) ? h_air_[idx] : h_map_[idx];
  return std::max(octile, static_cast<double>(hm));   // 무한대면 그대로 — 닿을 수 없는 칸
}

void ProblemSpec::buildHeuristicMap(const State & goal)
{
  // 두 층 (지상 · 공중) 하한 지도 — 헤더 주석. 상태 (칸, 층) 에서 목표(목표 칸, 지상)까지의 하한을
  // 거꾸로 Dijkstra 로 구한다. 실제 간선과 같은 조건의 간선만 두고, 비용은 각 간선의 최소값:
  //   지상 이동 a -> b   groundOk(b)                         거리 x 지상 단가
  //   공중 이동 a -> b   b 위를 가장 높은 고도로 날 수 있음
  //                      거리 x 비행 단가 (ground effect 없음)
  //   이륙 (c, 지상) -> (c, 공중)  takeoffOk(c) · c 위를 날 수 있음
  //                      고도 후보 중 가장 싼 이륙 비용
  //   착륙 (c, 공중) -> (c, 지상)  landingOk(c) · 고도 후보 중 가장 싼 착륙 비용
  // 이착륙이 들어가므로, 지상으로 돌아갈 길이 없는 곳에서만 그 비용이 하한에 붙는다 (2026-12-02:
  // 한 층 지도는 이착륙을 0 으로 봐서, 이착륙이 비싼 세트에서 A* 가 날기 전에 지상을 다 펼쳤다).
  const unsigned int nx = costmap_->getSizeInCellsX(), ny = costmap_->getSizeInCellsY();
  const size_t n = static_cast<size_t>(nx) * ny;
  const double res = costmap_->getResolution();
  const double ground = model_->cost(model_->groundMove(1.0)) * res;
  const double air = model_->cost(model_->airMoveHorizontal(1.0, 1e3)) * res;
  const bool drive = allowDrive(), fly = allowFly() && !air_levels_.empty();
  const double z_top = fly ? air_levels_.back() : 0.0;
  double to_min = std::numeric_limits<double>::infinity(), land_min = to_min;
  for (double z : air_levels_) {
    to_min = std::min(to_min, model_->cost(model_->takeoff(z)));
    land_min = std::min(land_min, model_->cost(model_->landing(z)));
  }

  const auto t_start = std::chrono::steady_clock::now();
  // 칸 성질 (비트): 1 지상으로 들어갈 수 있음 · 2 날 수 있음 · 4 이륙 가능 · 8 착륙 가능
  std::vector<uint8_t> cell(n, 0);
  for (unsigned int y = 0; y < ny; ++y) {
    for (unsigned int x = 0; x < nx; ++x) {
      uint8_t b = 0;
      if (drive && groundOk(x, y)) {b |= 1;}
      if (fly && airOkAtZ(x, y, z_top)) {
        b |= 2;
        if (takeoffOk(x, y)) {b |= 4;}
        if (landingOk(x, y)) {b |= 8;}
      }
      cell[static_cast<size_t>(y) * nx + x] = b;
    }
  }

  const auto t_cells = std::chrono::steady_clock::now();

  // 입력이 지난번과 같으면 Dijkstra 를 건너뛴다. 하한 지도는 목표 칸 · 칸 성질 · 단가 ·
  // 이착륙 최소 비용에만 달려 있으므로 이 값들이 모두 같으면 결과도 같다. BT 는 같은 목표로
  // 약 1 초마다 다시 계획하고, 전역 지도가 사전 지도만이면(본실험) 첫 계획 뒤로는 늘 같다 —
  // 60 x 40 m 에서 매번 약 1 s 를 아낀다 (2026-12-02).
  uint64_t key = 1469598103934665603ull;   // FNV-1a
  const auto mix = [&key](const void * p, size_t len) {
      const auto * b = static_cast<const unsigned char *>(p);
      for (size_t k = 0; k < len; ++k) {
        key = (key ^ b[k]) * 1099511628211ull;
      }
    };
  mix(cell.data(), cell.size());
  const size_t goal_idx = static_cast<size_t>(goal.my) * nx + goal.mx;
  const double params[] = {ground, air, to_min, land_min,
    static_cast<double>(params_.allow_diagonal),
    static_cast<double>(goal_idx), static_cast<double>(nx), static_cast<double>(ny)};
  mix(params, sizeof(params));
  if (!h_map_.empty() && key == h_key_) {
    h_reused_ = true;
    h_cells_ms_ = std::chrono::duration<double, std::milli>(t_cells - t_start).count();
    h_search_ms_ = 0.0;
    return;
  }
  h_reused_ = false;
  h_key_ = key;
  constexpr float kInf = std::numeric_limits<float>::infinity();
  h_map_.assign(n, kInf);
  h_air_.assign(n, kInf);
  if (!inBounds(goal.mx, goal.my)) {return;}
  // 노드 번호: 지상 = i, 공중 = n + i. 큐 항목은 8 바이트 (float 거리 · 32 비트 번호) —
  // 60 x 40 m 지도에서 노드가 약 190 만 개라, 16 바이트 항목(double · size_t)일 때
  // Dijkstra 가 1.4 s 걸렸다 (2026-12-02).
  struct Item
  {
    float d;
    uint32_t node;
    bool operator>(const Item & o) const {return d > o.d;}
  };
  std::vector<Item> heap_store;
  heap_store.reserve(n / 2);
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open(
    std::greater<Item>(), std::move(heap_store));
  std::vector<float> dist(2 * n, kInf);
  const size_t g = static_cast<size_t>(goal.my) * nx + goal.mx;
  dist[g] = 0.0f;
  open.push({0.0f, static_cast<uint32_t>(g)});
  const int dirs = params_.allow_diagonal ? 8 : 4;
  const auto relax = [&](size_t node, float nd) {
      if (nd < dist[node]) {
        dist[node] = nd;
        open.push({nd, static_cast<uint32_t>(node)});
      }
    };
  const float u_ground = static_cast<float>(ground), u_air = static_cast<float>(air);
  const float f_to = static_cast<float>(to_min), f_land = static_cast<float>(land_min);
  while (!open.empty()) {
    const Item top = open.top();
    open.pop();
    const size_t node = top.node;
    const float d = top.d;
    if (d > dist[node]) {continue;}
    const bool in_air = node >= n;
    const size_t i = in_air ? node - n : node;
    const int x = static_cast<int>(i % nx), y = static_cast<int>(i / nx);
    // (i, 층) 으로 들어오는 실제 간선을 거꾸로 따라간다. 출발 상태 (a, 층) 가 실제로 있을 수 있는
    // 칸만 넣는다 — 지상은 groundOk, 공중은 날 수 있는 칸. 그 밖의 상태는 탐색에 나오지 않는다.
    const bool enter = in_air ? (cell[i] & 2) : ((cell[i] & 1) || i == g);
    if (enter) {
      const float u = in_air ? u_air : u_ground;
      const uint8_t need = in_air ? 2 : 1;
      for (int k = 0; k < dirs; ++k) {
        const int ax = x + kNeighbors8[k].dx, ay = y + kNeighbors8[k].dy;
        if (ax < 0 || ay < 0 || ax >= static_cast<int>(nx) || ay >= static_cast<int>(ny)) {
          continue;
        }
        const size_t a = static_cast<size_t>(ay) * nx + ax;
        if (!(cell[a] & need)) {continue;}
        relax(in_air ? n + a : a, d + static_cast<float>(kNeighbors8[k].k) * u);
      }
    }
    if (in_air && (cell[i] & 4)) {relax(i, d + f_to);}        // 이륙: (i, 지상) -> (i, 공중)
    if (!in_air && (cell[i] & 8)) {relax(n + i, d + f_land);}  // 착륙: (i, 공중) -> (i, 지상)
  }
  const auto t_end = std::chrono::steady_clock::now();
  h_cells_ms_ = std::chrono::duration<double, std::milli>(t_cells - t_start).count();
  h_search_ms_ = std::chrono::duration<double, std::milli>(t_end - t_cells).count();
  // float 로 담으며 반올림으로 하한을 넘지 않게 아주 조금 깎는다
  for (size_t i = 0; i < n; ++i) {
    if (std::isfinite(dist[i])) {h_map_[i] = dist[i] * 0.9999f;}
    if (std::isfinite(dist[n + i])) {h_air_[i] = dist[n + i] * 0.9999f;}
  }
}

}  // namespace drobot_hybrid_planner
