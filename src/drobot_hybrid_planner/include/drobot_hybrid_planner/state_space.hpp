// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 하이브리드 상태공간 — 지상/공중 모드를 함께 다루는 격자 탐색 공간
//
// benchmark/planners/state_space.py 를 C++로 이식한 것이다.
// Python 벤치마크와 '같은 문제'를 풀어야 결과를 그대로 인용할 수 있으므로,
// 상태 정의·전이 규칙·비용 계산을 그대로 옮겼다.
//
// 상태 표현 (3D)
//     (mx, my, mode)   mode: GROUND=0 / AIR=1
//     air 모드의 고도는 상태에 없다. 지형높이 + flight_clearance 로 자동 결정.
//
// 전이 (엣지)
//     1. 지상 이동   ground -> ground   (8방향 인접)
//     2. 공중 이동   air -> air         (8방향 인접)
//     3. 이륙        ground -> air      (같은 셀)
//     4. 착륙        air -> ground      (같은 셀)
//
// ---------------------------------------------------------------------------
// 지형 높이를 어디서 얻는가 — 설계상 중요한 선택
//
// Nav2 의 Costmap2D 는 셀당 0~255 의 cost 만 저장한다. 높이 정보가 없다.
// 그런데 이 플래너는 '지형 높이'가 있어야 한다:
//     - 비행 고도 = 지형 높이 + flight_clearance
//     - ground effect 판정에 clearance(= z - h) 가 필요
//
// 선택지는 셋이었다:
//   (a) cost 값에서 등급을 읽고 등급별 대표 높이를 쓴다
//   (b) ElevationLayer 가 높이맵을 별도 토픽으로 퍼블리시하고 구독한다
//   (c) grid_map 패키지를 도입한다
//
// Phase 1 에서는 (a)를 쓴다. elevation_params.yaml 이 이미
// free/rover_traversable/fly_over/impassable 4단계와 cost 값을 정의하고 있어
// 추가 의존성 없이 바로 동작하기 때문이다.
// 다만 등급 대표값이라 실제 높이와 오차가 있으므로, TerrainSource 를
// 인터페이스로 빼서 나중에 (b)나 (c)로 갈아끼울 수 있게 했다.
// ---------------------------------------------------------------------------

#ifndef DROBOT_HYBRID_PLANNER__STATE_SPACE_HPP_
#define DROBOT_HYBRID_PLANNER__STATE_SPACE_HPP_

#include <cstdint>
#include <memory>
#include <vector>

#include <nav2_costmap_2d/costmap_2d.hpp>

#include "drobot_hybrid_planner/energy_model.hpp"

namespace drobot_hybrid_planner
{

enum Mode : uint8_t { GROUND = 0, AIR = 1 };

/// 격자 상태. 해시 키로 쓰기 위해 정수 하나로 압축할 수 있게 했다.
///
/// level 은 비행 고도 인덱스다 (ProblemSpec::airLevels() 의 첨자).
/// GROUND 일 때는 항상 0.
///
/// 왜 고도가 상태에 들어가는가:
///     예전에는 비행 고도를 '지형높이 + flight_clearance' 로 매 셀 재계산했다
///     (지형 추종). 그러면 장애물 경계에서 한 셀 만에 고도가 장애물 높이만큼
///     점프한다. 격자 0.05m 에서 0.60m 장애물이면 상승각 85도가 되어
///     최대상승각(45도) 제약에 걸려 전이가 거부된다.
///     결과적으로 하이브리드 플래너가 어떤 장애물도 넘지 못했다
///     (test_state_space.cpp 참고).
///
///     그래서 '비행 구간 고도 고정' 방식을 쓴다:
///       - 이륙할 때 도달할 고도를 정하고
///       - 그 비행 구간 내내 같은 고도를 유지하며
///       - 착륙할 때 내려온다
///     실제 드론 운용(장애물 앞에서 미리 상승 후 수평 통과)과 일치한다.
///
/// fbin / flown — 비행 한 구간의 수평 거리 (max_flight_segment 제약).
///     flown 은 이륙 후 지금까지 난 정확한 거리(m)다. 제약 검사는 이걸로 한다.
///     fbin 은 flown 을 flight_distance_bin 단위로 자른 구간 번호이고
///     상태 구분(index, ==)에 들어간다. 정확한 거리를 상태로 쓰면 0.05 m 격자에서
///     5 m 가 수백 칸이라 상태공간이 그만큼 커진다. 구간으로 묶으면 같은 구간 안에서
///     g 가 큰 쪽이 버려질 때만 최적성이 조금 손해를 본다. 제약 자체는 항상 지킨다.
///     GROUND 일 때는 둘 다 0.
struct State
{
  unsigned int mx = 0;
  unsigned int my = 0;
  uint8_t mode = GROUND;
  uint8_t level = 0;
  uint8_t fbin = 0;
  float flown = 0.0f;   ///< index·== 에 안 들어간다

  bool operator==(const State & o) const
  {
    return mx == o.mx && my == o.my && mode == o.mode && level == o.level &&
           fbin == o.fbin;
  }
};

/// 지형 높이 조회 인터페이스.
/// 구현을 갈아끼울 수 있게 분리해 둔다 (위 주석 참고).
class TerrainSource
{
public:
  virtual ~TerrainSource() = default;
  /// 셀의 지형 높이 (m). 통과 불가면 매우 큰 값을 돌려준다.
  virtual double heightAt(unsigned int mx, unsigned int my) const = 0;
  /// 로버가 이 셀에 있을 수 있는가 (지형 기준)
  virtual bool roverTraversable(unsigned int mx, unsigned int my) const = 0;

  /// 로버 footprint 가 이 셀에서 장애물과 겹치는가 — 지형과 별개인 '충돌' 판정.
  /// 기본은 '안 겹친다'. 등급만 아는 구현은 지금처럼 동작한다.
  virtual bool collides(unsigned int /*mx*/, unsigned int /*my*/) const {return false;}

  /// 센서가 이 셀을 실제로 본 적이 있는가. 착륙 판정에 쓴다 (ProblemSpec::landingOk).
  /// 기본은 '봤다'. 관측 여부를 모르는 구현은 지금처럼 동작한다.
  virtual bool observed(unsigned int /*mx*/, unsigned int /*my*/) const {return true;}
};

/// Costmap2D 의 cost 값을 등급으로 읽어 대표 높이를 돌려주는 구현.
///
/// elevation_params.yaml 의 cost_values 매핑을 그대로 쓴다:
///     free(0) / rover_traversable(100) / fly_over(200) / impassable(254)
class CostmapTerrainSource : public TerrainSource
{
public:
  struct Config
  {
    // cost 임계값 (이 값 이하면 해당 등급)
    unsigned char free_max = 50;
    unsigned char rover_max = 150;
    unsigned char flyover_max = 253;
    // 등급별 대표 높이 (m)
    double h_free = 0.0;
    double h_rover = 0.15;      ///< rover_traversable_max
    double h_flyover = 0.60;    ///< fly-over 구간 대표값
    double h_impassable = 99.0;
  };

  CostmapTerrainSource(nav2_costmap_2d::Costmap2D * costmap, const Config & cfg)
  : costmap_(costmap), cfg_(cfg) {}

  double heightAt(unsigned int mx, unsigned int my) const override;
  bool roverTraversable(unsigned int mx, unsigned int my) const override;

private:
  nav2_costmap_2d::Costmap2D * costmap_;
  Config cfg_;
};


/// 지형 등급은 ElevationLayer 자체 격자에서, 충돌은 master costmap 에서 읽는 구현.
/// (COST_HEIGHT_CONTRACT.md 의 권고 (b-0))
///
/// 왜 CostmapTerrainSource 로는 안 되나
///     master costmap 은 레이어 결과를 합친 것이라 inflation 값이 섞여 있다.
///     cost 를 등급으로 읽으면 inflation 이 '지형'이 된다. 이 저장소 global
///     costmap 설정에서는 벽 옆 0.45 m 가 fly_over(날아야 하는 땅),
///     1.0 m 까지가 0.15 m 턱으로 읽혔다.
///     ElevationLayer 자체 격자에는 inflation 전 등급(0/100/200/254)만 있다.
///
/// 읽는 규칙
///     높이   등급 격자의 대표 높이. 미관측(255)은 평지로 본다 — 주행은 낙관
///            (track_unknown_space: false 일 때 master 가 주던 것과 같다).
///            단 master 가 LETHAL(254)이면 통과 불가 — 비행도 막는다.
///     충돌   master 가 INSCRIBED(253)·LETHAL(254) 면 footprint 가 장애물과 겹친다.
///            Nav2 순정 플래너와 같은 의미다. NO_INFORMATION(255)은 충돌로 치지 않는다.
///     관측   등급 격자가 255 가 아니면 본 셀이다. 착륙은 본 셀에만 한다 (보수).
class LayerTerrainSource : public TerrainSource
{
public:
  using Config = CostmapTerrainSource::Config;

  /// grade  : 등급 격자 (ElevationLayer — CostmapLayer 라 자기 Costmap2D 를 갖는다)
  /// master : 합쳐진 costmap (충돌 판정용). 둘은 같은 격자 크기여야 한다.
  LayerTerrainSource(
    nav2_costmap_2d::Costmap2D * grade, nav2_costmap_2d::Costmap2D * master,
    const Config & cfg)
  : grade_(grade), master_(master), cfg_(cfg) {}

  double heightAt(unsigned int mx, unsigned int my) const override;
  bool roverTraversable(unsigned int mx, unsigned int my) const override;
  bool collides(unsigned int mx, unsigned int my) const override;
  bool observed(unsigned int mx, unsigned int my) const override;

  /// 실제 높이 격자를 붙인다 (ElevationHeightLayer — drobot_costmap_2_5d).
  ///   값 0 ~ 250 = 높이 / unit_m,  255 = 모름.  등급·master 와 같은 격자 크기.
  /// 붙이면 heightAt 이 등급의 대표 높이(fly_over 0.60 m) 대신 잰 높이를 돌려준다.
  /// 등급이 254 이거나 master 가 LETHAL 이면 여전히 통과 불가, 높이를 모르면 등급으로 떨어진다.
  /// 대표값으로는 0.6 m 넘는 장애물 위로 충돌 고도가 나왔다 (COST_HEIGHT_CONTRACT.md 4 절).
  void setHeightGrid(nav2_costmap_2d::Costmap2D * height, double unit_m)
  {
    height_ = height;
    height_unit_ = unit_m;
  }
  bool hasHeightGrid() const {return height_ != nullptr;}

  /// (mx, my) 에서 radius_cells 안의 INSCRIBED(253) 는 충돌로 치지 않는다.
  ///
  /// 로봇이 이미 벽에 붙어 서 있으면(제어 오차·SLAM 보정) 출발 칸부터 253 이라
  /// '시작점이 로버가 설 수 없는 셀' 로 계획이 통째로 실패했다 (base_map_h0.5,
  /// 오른쪽 벽 옆에서 abort). Nav2 순정 플래너도 출발 칸은 따지지 않는다.
  /// 출발점 주변에서만 '빠져나갈 길' 을 열어 준다. LETHAL(254) 은 그대로 막는다.
  /// radius_cells 가 0 이면 해제.
  void relaxInscribedAround(unsigned int mx, unsigned int my, unsigned int radius_cells)
  {
    relax_mx_ = mx;
    relax_my_ = my;
    relax_r_ = radius_cells;
  }

private:
  bool relaxed(unsigned int mx, unsigned int my) const;

  nav2_costmap_2d::Costmap2D * grade_;
  nav2_costmap_2d::Costmap2D * master_;
  nav2_costmap_2d::Costmap2D * height_ = nullptr;
  double height_unit_ = 0.01;
  Config cfg_;
  unsigned int relax_mx_ = 0;
  unsigned int relax_my_ = 0;
  unsigned int relax_r_ = 0;
};


/// 이동 방식(modal) — 장애물을 만났을 때 '어떻게 넘어가느냐'로 나뉜다.
///
///   modal          주행   밟고넘기   비행
///   ------------------------------------
///   RoverDetour     O       X        X    장애물을 피해 돌아간다
///   RoverClimb      O       O        X    낮은 장애물은 타고 넘는다
///   Hybrid          O       X        O    드론으로 전환해 날아 넘는다
///   DroneOnly       X       X        O    바퀴로 움직이지 않는다 — 뜨고, 날고, 내릴 뿐이다
///
/// 넷이 같은 비용 함수를 쓰므로 결과를 직접 비교할 수 있다.
/// 밟고넘기는 climb_mode.max_height (기본 0.7m) 이하 장애물만 가능하다.
///
/// DroneOnly 는 비교 대상 '드론 only' 다 (2026-11-29). 지상 상태에서 갈 수 있는 곳이
/// 이륙뿐이라 출발 칸에서 뜨고 목표 칸에 내린다. 착륙은 어디서나 되지만 내려서 할 수 있는
/// 일이 다시 뜨는 것뿐이라, 비행 한 구간 거리 제약(max_flight_distance)이 걸려 있을 때만
/// 중간 착륙이 생긴다 — 제약을 풀면(0) 한 번에 난다.
enum class Modal : uint8_t
{
  RoverDetour = 0,
  RoverClimb = 1,
  Hybrid = 2,
  DroneOnly = 3,
};

/// 한 번의 경로계획 문제를 정의하는 모든 것.
class ProblemSpec
{
public:
  struct Params
  {
    double flight_clearance = 0.8;    ///< 비행 고도 = 지형높이 + 이 값
    /// 비행 고도 후보를 만들 때 지형 높이를 이 간격으로 올림해 묶는다 (m, 0 = 묶지 않음).
    /// 등급 높이(3~4 개)를 쓸 때는 필요 없지만, 실제 높이(1 cm 단위)를 쓰면 높이마다
    /// 후보가 생겨 상태공간이 커진다. 올림이라 묶여도 실제 높이보다 낮게 날지 않는다.
    double air_level_step = 0.0;
    /// 더 낮은 후보로 이미 넘을 수 있는 높이에는 새 비행 고도 후보를 만들지 않는다.
    /// 2026-11-20 시뮬에서 출발점→목표 계획이 6 s 안에 안 끝났다 (35 만 노드). 바닥이
    /// 몸체 기울기로 1~3.5 cm 떠 보여 0.9 m 후보가 생겼고, 실제로 고른 고도는 늘 0.8 m 라
    /// 0.9·1.3 m 후보는 탐색만 늘렸다. 대신 장애물 위를 낮게 날 때의 ground effect 비용이
    /// 커서 더 높이 나는 편이 싼 드문 경우는 놓친다. 기본 꺼짐 (예전 동작).
    bool prune_air_levels = false;
    double ceiling_height = 2.5;      ///< 천장 높이
    bool allow_diagonal = true;
    bool check_diagonal_corners = true;
    double rover_max_height = 0.15;   ///< 로버 통과 가능 높이 상한
    Modal modal = Modal::Hybrid;      ///< 이동 방식 제한
    /// 착륙은 센서가 본 셀에만 (TerrainSource::observed).
    /// 카메라가 못 본 장애물 윗면이 평지로 보여 그 위에 착륙하던 것을 막는다.
    bool land_only_on_observed = true;
    /// 카메라가 본 칸 위로만 난다 (2026-11-20). 미관측 칸은 높이를 모르므로 그 위를
    /// 날 고도를 정할 수 없다. 지상은 여전히 낙관이라 로봇은 가 보고, 센서가 보면
    /// 재계획에서 비행 구간이 생긴다.
    bool fly_only_over_observed = true;
    /// 비행 한 구간 최대 수평 거리 (m). 0 이하면 제한 없음. SSOT max_flight_distance.
    double max_flight_distance = 0.0;
    double flight_distance_bin = 0.25;   ///< State::fbin 의 구간 폭 (m)
    /// 비행 중 몸체 반경 (m). 날 때 중심 칸만이 아니라 이 반경 안 모든 칸이
    /// '고도 >= 높이 + 최소 여유' 를 만족해야 한다. 0 이면 중심 칸만 본다 (예전 동작).
    /// 2026-11-29 hard_corridor: 중심만 보니 비행이 3 m 벽 모서리를 5 cm 옆으로 스쳤고,
    /// 이착륙점도 문 옆 벽 모서리에 붙었다 (REQUIREMENTS_TRACE F-3).
    double air_body_radius = 0.0;

    /// 경로 여유 (2026-10-02). 기본 0 이면 꺼진다 — 벤치마크·테스트는 예전과 같다.
    ///
    /// '장애물' 은 이 modal 의 로버가 설 수 없는 칸이다 (지형 > roverHLimit, LETHAL 포함).
    /// 그래서 밟고넘기에서는 0.7 m 이하 장애물이 장애물이 아니다 — 다가가 올라탄다.
    /// 우회·하이브리드에서는 상자(fly_over)도 장애물이라 그 옆을 여유 있게 돈다.
    double min_ground_clearance = 0.0;   ///< m — 장애물까지 이보다 가까우면 주행·착륙 불가
    /// 착륙점만 더 넓게 (m). 0 이면 min_ground_clearance 와 같다. 2026-11-29 hard_corridor:
    /// 중심 0.30 m 만 떨어진 벽·상자 구석에 내려앉아 앞(상자)·뒤(벽)·제자리 회전이 모두
    /// 충돌로 거부되고 목표를 포기했다. 제자리 회전 반경(외접 0.30) + 여유로 잡는다.
    double min_landing_clearance = 0.0;
    /// 이륙점도 장애물에서 이만큼 (m). 0 이면 주행 기준과 같다. 2026-11-29 hard_corridor:
    /// 0.75 m 상자에서 중심 0.38 m 인 자리에서 비스듬히 서 이륙해, 변신하는 동안 몸체 모서리가
    /// 상자에 8.6 cm 까지 다가갔다. 팔이 펼쳐지는 변신을 생각해 착륙과 같은 여유를 둔다.
    double min_takeoff_clearance = 0.0;
    double clearance_weight = 0.0;       ///< 장애물 바로 옆(min 거리)에서 1 m 당 더하는 비용
    double clearance_decay = 2.0;        ///< 1/m — 비용 = weight·exp(-decay·(거리 - min))
    double clearance_range = 1.0;        ///< m — 이보다 멀면 비용 0
    /// 비행 구간에도 같은 여유 페널티를 붙인다 (평면에서 지상 장애물까지의 거리로). 거리 목적 +
    /// distance_clearance 일 때만 플래너가 켠다 — 주행에만 붙이면 거리 목적이 '벽 옆을 달리느니
    /// 복도 위를 난다' 가 된다 (2026-12-02: 미로에서 0 m -> 14.7 m 비행). energy 목적은 끈 채다.
    bool air_clearance = false;
  };

  ProblemSpec(
    nav2_costmap_2d::Costmap2D * costmap,
    std::shared_ptr<TerrainSource> terrain,
    const EnergyModel * model,
    const Params & params);

  // ---- 상태 유효성 ---------------------------------------------------
  bool inBounds(unsigned int mx, unsigned int my) const;
  double terrain(unsigned int mx, unsigned int my) const;
  /// 이 칸 위를 날아도 되나 — 관측 조건 (fly_only_over_observed). 고도 조건은 airOkAt.
  bool airObservedOk(unsigned int mx, unsigned int my) const;
  bool groundOk(unsigned int mx, unsigned int my) const;

  /// (mx, my) 에서 radius_cells 안의 가장 가까운 groundOk 셀을 (ox, oy) 에 담는다.
  /// (mx, my) 자체가 groundOk 면 그대로. 없으면 false.
  bool nearestGroundCell(
    unsigned int mx, unsigned int my, unsigned int radius_cells,
    unsigned int & ox, unsigned int & oy) const;
  /// 공중에서 이 셀로 내려앉을 수 있는가 — groundOk 에 관측 조건을 더한다
  bool landingOk(unsigned int mx, unsigned int my) const;
  /// 여기서 이륙해도 되나 — 장애물 거리 조건 (min_takeoff_clearance). 고도 조건은 airOkAt.
  bool takeoffOk(unsigned int mx, unsigned int my) const;

  // ---- 경로 여유 (Params 의 min_ground_clearance 이하 주석 참고) ------------
  /// 지금 지형으로 '가장 가까운 장애물까지 거리' 지도를 다시 만든다.
  /// 지형이 계속 바뀌므로 계획마다 한 번 부른다 (createPlan). 생성자도 한 번 부른다.
  void updateClearance();

  /// 비행 고도 후보를 지금 지형으로 다시 만든다. 플래너가 계획마다 부른다.
  /// 생성 시점(플래너 configure)에는 지도가 비어 있어 후보가 평지 위 하나(0.8 m)뿐이다.
  /// 등급 대표 높이만 쓸 때는 그것으로 충분했지만(fly_over 0.60 + 여유 0.2 = 0.8),
  /// 실제 높이를 쓰면 그 뒤에 보인 장애물 높이에 맞는 후보가 있어야 한다.
  void updateAirLevels()
  {
    buildAirBody();
    buildAirLevels();
  }
  /// 비행 판정에 쓰는 높이 — 몸체 반경 안의 최대 높이 (air_body_radius 가 0 이면 중심 칸).
  double airTerrain(unsigned int mx, unsigned int my) const;
  /// 가장 가까운 장애물까지 거리 (m). 꺼져 있거나 계산 범위 밖이면 매우 큰 값.
  double clearance(unsigned int mx, unsigned int my) const;
  /// 이 칸을 1 m 지날 때 더해지는 여유 비용 (꺼져 있으면 0).
  double clearancePenaltyPerMeter(unsigned int mx, unsigned int my) const;
  /// 월드 좌표 직선 구간의 여유 비용 — 스무딩한 직선에도 격자 경로와 같은 규칙을 쓰려고.
  double segmentClearancePenalty(double ax, double ay, double bx, double by) const;
  /// (mx, my) 에서 radius_cells 안에서는 최소 여유 제약을 풀어 준다 (0 이면 해제).
  /// 로봇이 이미 장애물 옆에 서 있어도 빠져나갈 길을 열어 주기 위함이다.
  void relaxClearanceAround(unsigned int mx, unsigned int my, unsigned int radius_cells)
  {
    relax_mx_ = mx;
    relax_my_ = my;
    relax_r_ = radius_cells;
  }

  // ---- modal 별 능력 --------------------------------------------------
  /// 드론으로 전환해 날 수 있는가
  bool allowFly() const
  {
    return params_.modal == Modal::Hybrid || params_.modal == Modal::DroneOnly;
  }
  /// 바퀴로 이동할 수 있는가 (DroneOnly 만 못 한다)
  bool allowDrive() const {return params_.modal != Modal::DroneOnly;}
  /// 장애물을 밟고 넘을 수 있는가
  bool allowClimb() const {return params_.modal == Modal::RoverClimb;}
  /// 로버가 올라설 수 있는 지형 높이의 상한 (m).
  /// 이 한 줄이 '우회'와 '밟고넘기'를 가르는 지점이다.
  double roverHLimit() const
  {
    return allowClimb() ? model_->roverClimbMaxH() : params_.rover_max_height;
  }

  /// 비행 고도 후보 목록 (오름차순).
  ///
  /// 맵에 실제로 존재하는 장애물 높이에서만 만든다 (h + flight_clearance).
  /// 그보다 높이 날 이유가 없고, 낮게 날면 장애물에 걸린다.
  /// CostmapTerrainSource 는 등급이 4개뿐이라 후보도 소수다.
  const std::vector<double> & airLevels() const {return air_levels_;}

  /// level 인덱스에 해당하는 실제 고도 (m)
  double levelZ(uint8_t level) const {return air_levels_[level];}

  /// 고정 고도 level 로 이 셀 위를 날 수 있는가.
  /// 지형 위 최소 여유를 지키고 천장 아래여야 한다.
  bool airOkAt(unsigned int mx, unsigned int my, uint8_t level) const;

  /// 고도 z (m) 로 이 셀 위를 날 수 있는가 — airOkAt 과 같은 판정을 고도 값으로 받는다.
  /// 탐색 밖에서 비행 구간을 검사하는 쪽(스무딩의 직선 지름길)이 쓴다. 판정이 한 곳에 있어야
  /// 탐색이 지킨 조건(몸체 반경 air_body_radius, 관측 여부)을 뒤 단계가 다시 깨지 않는다.
  bool airOkAtZ(unsigned int mx, unsigned int my, double z) const;

  /// 대각선 이동에서 모서리를 뚫고 지나가지 않는가.
  ///
  /// 8방향 격자의 고전적 함정(corner-cutting): (0,0)->(1,1) 대각 이동이
  /// (1,0)과 (0,1)이 벽이어도 허용되면 벽 모서리를 대각으로 통과하는
  /// 물리적으로 불가능한 경로가 나온다.
  /// Python 벤치마크에서 실제로 이 버그 때문에 높이 1.10m 벽을 관통하는
  /// 경로가 "최적해"로 나왔다.
  bool diagOkGround(unsigned int mx, unsigned int my, int dx, int dy) const;
  bool diagOkAir(unsigned int mx, unsigned int my, int dx, int dy, uint8_t level) const;

  // ---- 전이 ----------------------------------------------------------
  struct Edge
  {
    State next;
    CostAccumulator acc;
  };
  /// 상태 s 에서 갈 수 있는 (다음상태, 비용) 목록을 out 에 채운다.
  void neighbors(const State & s, std::vector<Edge> & out) const;

  /// 지상 이동 한 스텝의 비용. 밟고넘기 modal 이면 상승분에 등반 비용을 더한다.
  CostAccumulator groundEdge(
    unsigned int mx, unsigned int my,
    unsigned int nx, unsigned int ny, double dist) const;

  // ---- 휴리스틱 ------------------------------------------------------
  /// 목표까지의 비용 하한 추정 (admissible 이어야 최적성 보장).
  /// 가장 싼 이동 수단인 지상 주행 단가로 하한을 잡는다.
  double heuristic(const State & s, const State & goal) const;

  /// 장애물을 아는 하한 지도 — 목표 칸에서 거꾸로 8 방향 Dijkstra 로, 칸마다 '거기서 목표까지
  /// 가장 싼 단가로 간 비용' 을 만든다 (P-B11, 2026-12-02). heuristic() 이 옥타일 하한 대신 쓴다.
  ///
  /// 왜: 옥타일 × 최소 단가는 벽을 모른다. 복도를 한 바퀴 돌아야 하는 맵(scn_loop · hard_corridor ·
  /// 공개 맵)에서 탐색이 목표 쪽 막힌 벽 앞을 다 펼친 뒤에야 돌아 나갔다 — hard_corridor 한 번에
  /// 7~8 s · 41 만 노드, 큰 공개 맵은 30 s 시간 초과.
  ///
  /// 2026-12-02 두 층으로 바꿨다 (지상 · 공중, 층을 바꿀 때 가장 싼 이착륙 비용)
  /// — state_space.cpp 주석.
  /// 한 층일 때의 설명: 칸 b 로 들어가는 한 걸음의 값을
  ///   거리 × (b 에서 쓸 수 있는 수단 중 싼 단가) 로 둔다.
  ///   지상 = groundOk 일 때 groundMove 단가, 비행 = 가장 높은 고도 후보로 날 수 있을 때
  ///   ground effect 없는 airMoveHorizontal 단가. 둘 다 안 되면 막힌 칸.
  /// 실제 한 걸음은 같은 수단의 단가 × 거리에 경로 여유 · 단차 · ground effect 를 더하고, 전환 ·
  /// 이착륙 · 수직 이동 · 비행 5 m 제한이 더 붙으므로 이 값보다 작을 수 없다 → admissible.
  /// 같은 칸 안의 전환(비용 > 0, 하한 변화 0)을 포함해 모든 간선에서 consistent 라
  /// 최적성이 그대로다.
  /// 목표까지 닿을 수 없는 칸은 무한대 — 실제로도 닿을 수 없으므로 탐색에서 뺀다.
  void buildHeuristicMap(const State & goal);
  void clearHeuristicMap() {h_map_.clear(); h_air_.clear(); h_key_ = 0;}
  bool hasHeuristicMap() const {return !h_map_.empty();}
  /// 지난 buildHeuristicMap 의 시간 (ms): 칸 판정 · Dijkstra
  double heuristicCellsMs() const {return h_cells_ms_;}
  double heuristicSearchMs() const {return h_search_ms_;}
  /// 지난 buildHeuristicMap 이 입력이 같아 Dijkstra 를 건너뛰고 지난 지도를 썼나
  bool heuristicReused() const {return h_reused_;}

  // ---- 접근자 --------------------------------------------------------
  double zMax() const {return z_max_;}
  double hLimit() const {return h_limit_;}
  double resolution() const {return costmap_->getResolution();}
  nav2_costmap_2d::Costmap2D * costmap() const {return costmap_;}
  const EnergyModel * model() const {return model_;}
  const Params & params() const {return params_;}

  /// 상태를 정수 인덱스로 압축 (해시맵 키)
  /// 상태를 정수 하나로 압축한다 (closed 배열 첨자 / 해시 키).
  ///
  /// 배치: (셀 인덱스) x (1 + 고도 후보 수)
  ///   슬롯 0        = GROUND
  ///   슬롯 1..n     = AIR, level 0..n-1
  /// GROUND 는 level 을 쓰지 않으므로 슬롯 하나면 된다.
  size_t index(const State & s) const
  {
    const size_t cell =
      static_cast<size_t>(s.my) * costmap_->getSizeInCellsX() + s.mx;
    const size_t slot = (s.mode == GROUND) ? 0 :
      (1 + static_cast<size_t>(s.level) * n_fbins_ + s.fbin);
    return cell * slotsPerCell() + slot;
  }
  size_t numStates() const
  {
    return static_cast<size_t>(costmap_->getSizeInCellsX()) *
           costmap_->getSizeInCellsY() * slotsPerCell();
  }
  size_t slotsPerCell() const {return 1 + air_levels_.size() * n_fbins_;}
  /// 비행 거리 제약이 걸려 있는가
  bool limitsFlight() const {return params_.max_flight_distance > 0.0;}
  unsigned int numFlightBins() const {return n_fbins_;}
  /// 휴리스틱이 쓰는 1m 최소 비용 (테스트용)
  double unitCostMin() const {return unit_cost_min_;}
  /// (셀, 고도) 쌍의 번호 — 비행 거리 지배 판정용. 0 ~ numAirKeys()-1
  size_t airKey(const State & s) const
  {
    return (static_cast<size_t>(s.my) * costmap_->getSizeInCellsX() + s.mx) *
           air_levels_.size() + s.level;
  }
  size_t numAirKeys() const
  {
    return static_cast<size_t>(costmap_->getSizeInCellsX()) *
           costmap_->getSizeInCellsY() * air_levels_.size();
  }

private:
  /// 생성자에서 costmap 을 훑어 비행 고도 후보를 만든다.
  void buildAirBody();
  void buildAirLevels();

  /// 여유 지도에서 '장애물' 인 칸 — 이 modal 의 로버가 설 수 없는 지형.
  bool groundObstacle(unsigned int mx, unsigned int my) const;
  /// 최소 여유 제약을 만족하는가 (꺼져 있거나 출발점 완화 범위면 true)
  bool clearanceOk(unsigned int mx, unsigned int my) const;
  bool clearanceEnabled() const
  {
    return params_.min_ground_clearance > 0.0 || params_.clearance_weight > 0.0;
  }

  nav2_costmap_2d::Costmap2D * costmap_;
  std::shared_ptr<TerrainSource> terrain_;
  const EnergyModel * model_;
  Params params_;

  double z_max_ = 1.75;      ///< 천장 제약에서 나온 최대 비행 고도
  double h_limit_ = 0.95;    ///< 통과 가능한 장애물 높이 상한
  double unit_cost_min_;     ///< 1m 이동의 최소 비용 — 지상·비행 중 싼 쪽 (휴리스틱용)
  std::vector<float> h_map_;  ///< buildHeuristicMap — 지상 상태의 칸마다 목표까지 하한. 비면 옥타일
  std::vector<float> h_air_;  ///< 같은 것, 공중 상태 (두 층 지도)
  double h_cells_ms_ = 0.0;
  double h_search_ms_ = 0.0;
  uint64_t h_key_ = 0;        ///< 지난 하한 지도의 입력 지문 (재사용 판정)
  bool h_reused_ = false;
  unsigned int n_fbins_ = 1;  ///< 비행 거리 구간 수 (제한 없으면 1)

  /// 비행 고도 후보 (오름차순). 생성자에서 costmap 을 훑어 만든다.
  std::vector<double> air_levels_;

  /// 칸마다 가장 가까운 장애물까지 거리 (m). 비어 있으면 여유 기능이 꺼진 것.
  std::vector<float> clearance_;
  /// 칸마다 몸체 반경 안의 최대 높이 (m). 비어 있으면 몸체 검사가 꺼진 것.
  std::vector<float> air_height_;
  unsigned int relax_mx_ = 0;
  unsigned int relax_my_ = 0;
  unsigned int relax_r_ = 0;
};

}  // namespace drobot_hybrid_planner

#endif  // DROBOT_HYBRID_PLANNER__STATE_SPACE_HPP_
