// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 에너지 비용 모델
//
// benchmark/cost/energy.py 를 C++로 이식한 것이다.
// Python 벤치마크에서 검증된 것과 '같은' 비용 함수여야 하므로,
// 수식과 파라미터 이름을 그대로 유지했다.
//
// 비용 함수 (정규화 형태)
//     C = wE·E_motion/E_ref + wS·E_switch/E_switch_ref + wT·T/T_ref
//
// 세 항이 모두 무차원이다. 이전 형태(α·E + β·E_switch + γ·T)와 동등하며
//     α = wE/E_ref,  β = wS/E_switch_ref,  γ = wT/T_ref
// 로 변환된다.
//
// 단위
//     에너지: Wh,  시간: s,  거리: m
//     고도 z: m (지면 기준 절대 고도. 지형 높이가 h인 곳 위를 고도 z로 날면
//                여유(clearance)는 z - h)

#ifndef DROBOT_HYBRID_PLANNER__ENERGY_MODEL_HPP_
#define DROBOT_HYBRID_PLANNER__ENERGY_MODEL_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace drobot_hybrid_planner
{

/// 경로를 따라가며 비용을 항목별로 쌓아두는 그릇.
///
/// 스칼라 하나로 쌓지 않고 항목을 나눠 두는 이유:
///   1) 가중치가 항목마다 달라서, 나중에 가중치를 바꿔 재계산하려면
///      원자료가 남아 있어야 한다.
///   2) drobot_experiments 의 trial_summary.csv 가
///      flight_energy_wh / ground_energy_wh 를 따로 요구한다.
struct CostAccumulator
{
  double e_ground = 0.0;      ///< 지상 주행 에너지 (Wh)
  /// 낮은 턱을 밟고 올라서는 에너지 (Wh, EnergyModel::stepOver). 지상 주행의 일부지만 거리에
  /// 비례하지 않아 따로 둔다 — e_ground 는 '거리 x 계수' 그대로 남는다.
  double e_step = 0.0;
  double e_air_horiz = 0.0;   ///< 수평 비행 에너지 (Wh)
  double e_air_vert = 0.0;    ///< 수직 이동 에너지 (Wh)
  double e_switch = 0.0;      ///< 모드 전환 에너지 (Wh)
  double time_s = 0.0;        ///< 총 소요 시간 (s)

  double dist_ground = 0.0;   ///< 지상 주행 거리 (m)
  double dist_air = 0.0;      ///< 비행 거리 (m, 수평 성분)
  double dist_vert = 0.0;     ///< 이착륙·고도 변경으로 오르내린 거리 (m)
  int n_takeoff = 0;
  int n_landing = 0;
  int n_step = 0;             ///< 밟고 올라선 턱의 수

  /// 경로 여유 페널티 (무차원). 에너지·시간이 아니라 '장애물에 붙어 간 정도' 의 비용이다.
  /// EnergyModel::cost 에 그대로 더해지고, eTotal() 같은 에너지 집계에는 안 들어간다.
  /// ProblemSpec 의 clearance_weight 가 0 이면 항상 0 이다 (벤치마크·테스트 기본).
  double clearance_penalty = 0.0;

  /// 이동 에너지 = 지상(주행 + 턱) + 비행(수평+수직). 전환 에너지는 제외.
  double eMotion() const {return e_ground + e_step + e_air_horiz + e_air_vert;}
  double eAir() const {return e_air_horiz + e_air_vert;}
  /// 실제로 배터리에서 빠지는 총 에너지 (가중치 없음)
  double eTotal() const {return eMotion() + e_switch;}
  int nSwitches() const {return n_takeoff + n_landing;}

  CostAccumulator operator+(const CostAccumulator & o) const
  {
    CostAccumulator r;
    r.e_ground = e_ground + o.e_ground;
    r.e_step = e_step + o.e_step;
    r.e_air_horiz = e_air_horiz + o.e_air_horiz;
    r.e_air_vert = e_air_vert + o.e_air_vert;
    r.e_switch = e_switch + o.e_switch;
    r.time_s = time_s + o.time_s;
    r.dist_ground = dist_ground + o.dist_ground;
    r.dist_air = dist_air + o.dist_air;
    r.dist_vert = dist_vert + o.dist_vert;
    r.n_takeoff = n_takeoff + o.n_takeoff;
    r.n_landing = n_landing + o.n_landing;
    r.n_step = n_step + o.n_step;
    r.clearance_penalty = clearance_penalty + o.clearance_penalty;
    return r;
  }

  CostAccumulator & operator+=(const CostAccumulator & o)
  {
    *this = *this + o;
    return *this;
  }
};


/// 탐색이 줄이는 값 — EnergyModel::cost() 가 무엇을 돌려주는가.
///
///   Energy    C = wE·E/E_ref + wS·n_switch + wT·T/T_ref     제안 방식 (기본)
///   Distance  C = 이동 거리 (m): 지상 + 비행 수평 + 이착륙으로 오르내린 수직 거리
///
/// 거리 목적은 비교 대상 '최단거리 하이브리드' 다 — 같은 탐색·같은 지도에서 비용만 바꾼다.
/// 어느 목적이든 CostAccumulator 에는 에너지·시간이 그대로 쌓이므로, 고른 경로의 E·T 는
/// 같은 에너지 세트의 값으로 보고된다 (거리로 고르고 에너지로 잰다).
///
/// 거리 목적과 여유 페널티(clearance_penalty) — distance_clearance 로 고른다.
///   false (예전): 더하지 않는다. 최소 여유(주행·이착륙 금지 거리)만 제약으로 걸린다. 그러면 최단
///     경로가 모퉁이를 최소 여유로 스쳐, Gazebo 에서 SC8 · SC3 의 모퉁이마다 멈추고 7 회 실패했다
///     (public_20261202). 실제 내비게이션의 전역 플래너도 장애물 둘레 비용을 쓴다 (Nav2 inflation).
///   true: 제안 방식과 같은 값을 '평지 1 m 주행 비용'(wE + wT)으로 나눠 미터로 바꿔 더한다 — 벽에서
///     떨어지려고 더 도는 거리가 두 방식에 같다. 비행 구간에도 같은 평면 여유를 붙인다
///     (ProblemParams::air_clearance). 주행에만 붙이면 '벽 옆을 달리느니 복도 위를 난다' 가 된다 —
///     2026-11-29 상자 1.85 m 대신 4.85 m 비행, 2026-12-02 (비행 한 구간 15 m) 미로에서
///     0 -> 14.7 m.
/// 길이가 같으면 덜 나는 쪽, 전환이 적은 쪽을 고른다 (cost() 의 동률 깨기) — 가장 짧은 경로들
/// 가운데 에너지가 가장 적은 것을 비교 대상에 준다.
///
/// 수직 거리를 세는 이유: 빼면 이착륙이 공짜라 5 cm 만 짧아져도 난다. 같은 단독 실행에서
/// 그 정의는 장애물 없는 맵에서도 두 번 이착륙했다 — 비교 대상으로 세우기엔 약하다.
///
/// 주의 — 탐색은 8 방향 격자 위에서 최적이다. 비스듬한 우회는 격자에서 최대 8 % 길게
/// 재어지므로, 우회와 넘어가기의 길이 차이가 그 안쪽인 맵에서는 스무딩하면 더 짧았을
/// 우회 대신 넘어가기를 고를 수 있다 (tools/planner_methods.sh 가 그런 맵을 표시한다).
enum class Objective : uint8_t
{
  Energy = 0,
  Distance = 1,
};

/// energy_params.yaml 을 담고 비용을 계산한다.
class EnergyModel
{
public:
  EnergyModel() = default;

  /// ROS 파라미터에서 값을 읽어 초기화한다.
  /// prefix 아래에 energy_params.yaml 의 항목들이 선언되어 있어야 한다.
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & prefix);

  // ---- 정규화 참조값 -------------------------------------------------
  // 파라미터에서 유도한다. 실측으로 파라미터가 바뀌어도 가중치의 의미가
  // 유지된다 (w_energy=0.5는 늘 '평지 1m 주행 대비' 기준).
  double eRef() const {return ground_wh_per_m_;}
  double tRef() const {return 1.0 / ground_speed_;}

  /// 모드 전환 1회(이륙+착륙) 에너지. 비용 함수에는 쓰지 않고
  /// 분석·보고용으로만 남겨둔다 (cost() 주석 참고).
  double eSwitchRef() const {return takeoff_wh_ + landing_wh_;}

  // ---- 등가 α/β/γ (논문에서 두 형태를 연결할 때) ----------------------
  // C = α·(E_motion + E_switch) + β·n_switch + γ·T
  /// 에너지 1 Wh 당 비용 — 주행이든 전환이든 동일하게 적용된다.
  double alpha() const {return w_energy_ / eRef();}
  /// 모드 전환 1회당 페널티 (무차원). 에너지가 아니라 '횟수'에 붙는다.
  /// 이륙과 착륙을 각각 세므로 비행 한 구간이면 2·β 가 붙는다.
  double beta() const {return w_switch_;}
  double gamma() const {return w_time_ / tRef();}

  // ---- 원자 연산 -----------------------------------------------------
  // 아래 5개가 경로를 구성하는 최소 단위. 모든 경로 비용은 이들의 합이다.

  /// 지상 주행 dist 미터
  CostAccumulator groundMove(double dist) const;

  /// 장애물을 밟고 올라가며 dist 미터 이동. delta_h 는 고도 상승분 (m).
  ///
  /// 높이 '차이'에만 부과한다. 목적지 높이에 비례해 부과하면 장애물 위를
  /// 여러 셀 지나갈 때 같은 값이 중복 계상되기 때문이다. 상승분에만 붙이면
  /// 올라갈 때 한 번만 들고, 위를 지나는 동안은 평지와 같으며,
  /// 내려올 때는 공짜다 — 위치에너지와 같은 경로 무관 구조가 된다.
  ///
  /// 주의: 계수는 INA226 실측 전 추정값이다. 위치에너지 공식을 그대로 쓰면
  ///       (2.723kg, h=0.7m, 효율 0.4) 0.013 Wh 로 평지 2.6cm 에 불과해
  ///       사실상 공짜가 된다. 실제 등반은 모터 토크 급증·슬립·저속 때문에
  ///       훨씬 크다.
  CostAccumulator roverClimbMove(double dist, double delta_h) const;

  /// 낮은 턱(단차 한계 이하)을 밟고 올라설 때 한 번 더하는 비용. rise = 한 번에 올라간 높이 (m).
  ///
  /// 에너지 세트의 step_over 표(높이 → 에너지 · 추가 시간)에서 읽는다. 표의 높이 사이는 직선으로
  /// 잇고, 첫 높이 아래는 0 에서 첫 점까지 직선, 마지막 높이 위는 마지막 값이다. 꺼져 있거나
  /// rise 가 min_rise 보다 작으면 0 이다 (내려갈 때도 0 — rise 가 음수다).
  ///
  /// 주행 거리의 에너지 · 시간은 여기 없다 — groundMove 에 더해 쓴다. 밟고넘기 modal 의
  /// roverClimbMove 와는 별개다: 그쪽은 0.7 m 까지 타고 넘는 등반이고, 이것은 hybrid ·
  /// rover_detour modal 이 '바닥' 으로 보고 지나가는 몇 cm 턱의 값이다.
  CostAccumulator stepOver(double rise) const;
  bool stepOverEnabled() const {return step_enabled_;}
  /// step_over 표를 직접 넣는다 (configure 가 부른다, 테스트에서도 쓴다). 표가 잘못됐으면
  /// std::invalid_argument — 켰는데 비었거나, 길이가 다르거나, 높이가 커지는 순서가 아닐 때.
  void setStepOver(
    bool enabled, double min_rise, const std::vector<double> & heights,
    const std::vector<double> & energy_wh, const std::vector<double> & extra_time_s);

  /// 수평 비행 dist 미터.
  /// clearance: 바로 아래 지형 상단으로부터의 여유 높이 (= z - h).
  ///            activation_height 이하면 ground effect로 전력이 증가한다.
  CostAccumulator airMoveHorizontal(double dist, double clearance) const;

  /// 비행 중 고도 변경. dz > 0 상승, < 0 하강.
  CostAccumulator airMoveVertical(double dz) const;

  /// 이륙. altitude = 도달할 고도 (이륙 지점 지면 기준)
  CostAccumulator takeoff(double altitude) const;

  /// 착륙. altitude = 착륙 시작 고도
  CostAccumulator landing(double altitude) const;

  // ---- 최종 비용 -----------------------------------------------------
  double cost(const CostAccumulator & acc) const;

  /// cost() 가 돌려줄 값을 바꾼다 (Objective 주석). 기본은 Energy.
  /// 에너지 파라미터가 아니라 '방식' 선택이라 configure 가 아닌 플래너가 정한다.
  void setObjective(Objective objective) {objective_ = objective;}
  Objective objective() const {return objective_;}

  /// 거리 목적에도 여유 페널티를 더하는가 (Objective 주석의 '거리 목적과 여유'). 기본 false.
  void setDistanceClearance(bool on) {distance_clearance_ = on;}
  bool distanceClearance() const {return distance_clearance_;}

  // ---- 제약 ----------------------------------------------------------
  /// 천장 제약으로부터 허용되는 최대 비행 고도.
  ///   z + robot_height + ceiling_margin <= ceiling_height
  double maxFlightAltitude(double ceiling_height) const;

  /// 지형 높이 위를 날 때의 최소 허용 고도
  double minAltitudeOver(double terrain_height) const;

  /// 수평으로 horizontal_dist 이동하는 동안 바꿀 수 있는 최대 고도차.
  /// 최대 상승각에서 역산한다 — 격자 해상도에 의존하지 않는 게 핵심이다.
  /// (격자 칸수로 제한하면 해상도가 촘촘할수록 경사가 얕아지는 버그가 생긴다)
  double maxDzFor(double horizontal_dist) const;

  // ---- 접근자 --------------------------------------------------------
  double groundSpeed() const {return ground_speed_;}
  double airSpeed() const {return air_speed_;}
  double minFlightClearance() const {return min_flight_clearance_;}
  double robotHeight() const {return robot_height_;}
  /// 로버가 밟고 넘을 수 있는 최대 장애물 높이 (m)
  double roverClimbMaxH() const {return rover_climb_max_h_;}

private:
  Objective objective_ = Objective::Energy;
  bool distance_clearance_ = false;

  // 정규화 가중치
  double w_energy_ = 0.5;
  double w_switch_ = 0.2;
  double w_time_ = 0.3;

  // 지상
  double ground_wh_per_m_ = 0.5;
  double ground_speed_ = 0.3;

  // 공중
  double air_wh_per_m_ = 2.0;
  double hover_power_w_ = 50.0;
  double air_speed_ = 0.5;

  // 모드 전환
  double takeoff_wh_ = 5.0;
  double takeoff_s_ = 5.0;
  double landing_wh_ = 3.0;
  double landing_s_ = 4.0;
  /// 변신 한 번의 시간 (s) — 이륙 앞(로버 -> 드론)과 착륙 뒤(드론 -> 로버)에 하나씩.
  /// 시간만 더한다: 변신 중에는 로터가 돌지 않고, 실행 에너지(executed_energy.py)도 그 시간의
  /// 전력을 세지 않는다. 0 이면 예전과 같다. 2026-12-02: 비행 한 번이 계획 12.9 s · 실제 22.5 s
  /// (45 회 중앙값) — 변신이 3.26 s 씩 빠져 있었다.
  double transform_s_ = 0.0;
  double wh_per_altitude_m_ = 2.0;

  // ground effect
  bool ge_enabled_ = true;
  double ge_activation_height_ = 0.5;
  double ge_power_multiplier_ = 1.15;

  // 장애물 등반 (로버가 밟고 넘기) — 아래 climb_* 와 혼동 주의.
  // 이쪽은 '지상 로버가 장애물 위로 타고 넘는' 동작이고,
  // 아래 climb_* 는 '비행 중 수직 상승' 이다.
  double rover_climb_max_h_ = 0.7;
  double rover_climb_wh_per_m_ = 2.0;
  double rover_climb_speed_factor_ = 0.4;

  // 낮은 턱 밟고 지나가기 (step_over) — 기본은 꺼짐. 표는 높이가 커지는 순서다.
  bool step_enabled_ = false;
  double step_min_rise_ = 0.015;
  std::vector<double> step_heights_;
  std::vector<double> step_energy_wh_;
  std::vector<double> step_extra_time_s_;

  // 비행 중 수직 이동 (energy_params.yaml 에 없는 값 — 벤치마크 가정에서 가져옴)
  double climb_wh_per_m_ = 2.0;
  double descent_ratio_ = 0.3;
  double climb_speed_ = 0.5;
  double descent_speed_ = 0.5;

  // 형상 / 제약
  bool altitude_cost_on_landing_ = true;
  double robot_height_ = 0.25;
  double ceiling_margin_ = 0.5;
  double min_flight_clearance_ = 0.2;
  double max_climb_angle_deg_ = 45.0;

  // idle power 보정 (실측 후 사용)
  bool idle_enabled_ = false;
  double idle_ground_w_ = 0.0;
  double idle_air_w_ = 0.0;
};

}  // namespace drobot_hybrid_planner

#endif  // DROBOT_HYBRID_PLANNER__ENERGY_MODEL_HPP_
