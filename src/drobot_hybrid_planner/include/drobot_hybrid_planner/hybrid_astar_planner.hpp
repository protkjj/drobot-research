// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// Hybrid A* — 에너지 인식 2.5D 하이브리드 Nav2 글로벌 플래너
//
// 지상 주행과 비행을 함께 계획하고, 모드 전환 지점을 ModeSwitchPlan 으로
// 퍼블리시한다. drobot_mode_manager 가 그걸 받아 PX4 이착륙을 명령한다.
//
// 알고리즘 선택 근거: benchmark/RESEARCH_LOG.md
//   3D 상태공간에서 A*가 2초 제약 안에 최적해를 낸다 (0.12~1.00초).
//   RRT*는 같은 시간에 근사해이고 실행마다 결과가 다르다.
//   해 품질 차이는 1% 안팎으로 작지만, 최적성 보장 / 결정론적 재현성 /
//   튜닝 부담이 적다는 점에서 A*를 택했다.
//
// 구현은 benchmark/planners/grid_search.py + smoothing.py 를 옮긴 것이다.

#ifndef DROBOT_HYBRID_PLANNER__HYBRID_ASTAR_PLANNER_HPP_
#define DROBOT_HYBRID_PLANNER__HYBRID_ASTAR_PLANNER_HPP_

// cpplint 규칙상 C 헤더(.h)가 C++ 헤더(.hpp)보다 앞에 와야 한다.
#include <tf2_ros/buffer.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_msgs/msg/header.hpp>

#include <drobot_msgs/msg/mode_switch_plan.hpp>
#include <drobot_msgs/msg/mode_switch_point.hpp>

#include "drobot_hybrid_planner/energy_model.hpp"
#include "drobot_hybrid_planner/state_space.hpp"
#include "drobot_nav2_plugins/flight_mode.hpp"

namespace drobot_hybrid_planner
{

/// 실좌표 경로점. 스무딩과 ModeSwitchPlan 생성에 쓴다.
struct Waypoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;     ///< 지면 기준 절대 고도. GROUND면 0
  uint8_t mode = GROUND;
};

/// 꺾임점(waypoint) 경로를 컨트롤러가 쓰는 nav_msgs/Path 로 바꾼다.
///
/// 왜 촘촘하게 하나:
///     스무딩 결과는 꺾이는 점 몇 개(몇 m 간격)뿐이다. Nav2 컨트롤러(DWB 의
///     PathDist·PathAlign, RotationShim)는 경로가 격자 간격으로 이어져 있다고 보고
///     '경로까지의 거리' 와 '경로 방향' 을 잰다. 점이 듬성하면 점 사이 구간이
///     경로로 안 잡혀 로봇이 제자리에서 좌우로 흔들렸다 (205 s 동안 13 바퀴,
///     회전만 76 %, 전진 3 m). 그래서 step 간격으로 보간한다.
/// 왜 방향을 넣나:
///     예전에는 모든 점이 orientation.w = 1 (yaw 0, +x) 이었다. 진행 방향과
///     무관한 값이라 방향 정렬 critic 이 엉뚱한 쪽을 가리켰다.
///
/// 이착륙처럼 같은 (x, y) 에서 고도만 바뀌는 점은 보간하지 않고 그대로 둔다.
/// 그 점의 yaw 는 직전 진행 방향을 잇는다.
nav_msgs::msg::Path densifyPath(
  const std::vector<Waypoint> & wps, double step, const std_msgs::msg::Header & header);

/// path[i] 와 같은 모드가 끊기지 않고 이어지는 마지막 인덱스.
///
/// 스무딩의 shortcut 은 이 범위 안에서만 한다 — 모드 전환점을 건너뛰면 안 된다.
/// 비행 → 착륙 → (그 자리) 재이륙 → 비행 경로에서 두 공중 점을 직선으로 이으면
/// 착륙이 사라져 두 비행이 하나로 합쳐지고, 탐색이 지킨 비행 1 구간 한계
/// (max_flight_segment)를 넘는다. 2026-11-26 시뮬에서 5 m 한계에 7.29 m 비행이 나왔다.
/// benchmark/planners/smoothing.py 는 처음부터 모드별 구간으로 나눠 스무딩한다.
size_t sameModeRunEnd(const std::vector<Waypoint> & path, size_t i);

/// 경로에서 로봇의 지금 위치에 가장 가까운 점의 인덱스 — 그 앞은 잘라낸다.
///
/// 계획은 '계획을 시작한 때의 위치' 에서 출발하는데, 큰 맵에서는 계획에 3~5 s 가 걸려
/// 그동안 로봇이 1~1.5 m 를 더 간다. 컨트롤러(RotationShim)는 경로 앞에서부터 로봇과
/// 1 m 이상 떨어진 첫 점을 방향 기준으로 삼아, 그 점이 로봇 뒤에 잡히면 제자리에서
/// 180° 돌았다가 다음 경로에 다시 돌아왔다 (2026-11-29 medium_corridor, 8 쌍).
///
/// 지상 구간(z == 0)의 앞쪽 max_search_m 안에서만 찾는다. 가장 가까운 점이 max_offset_m
/// 보다 멀면(로봇이 경로에서 크게 벗어났으면) 0 을 돌려준다 — 자르지 않는다.
size_t robotStartIndex(
  const nav_msgs::msg::Path & path, double rx, double ry,
  double max_search_m = 4.0, double max_offset_m = 1.0);


class HybridAStarPlanner : public nav2_core::GlobalPlanner
{
public:
  HybridAStarPlanner() = default;
  ~HybridAStarPlanner() override = default;

  // ---- nav2_core::GlobalPlanner 인터페이스 ---------------------------
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // Nav2 Jazzy 부터 cancel_checker 인자가 추가됐다.
  // 장시간 탐색 중 취소 요청을 받을 수 있게 하기 위한 것으로,
  // 여기서도 주기적으로 확인해 조기 종료한다.
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  // ---- 탐색 ----------------------------------------------------------
  struct SearchResult
  {
    bool found = false;
    std::vector<State> path;
    double cost = 0.0;
    CostAccumulator acc;
    size_t n_expanded = 0;
    bool timed_out = false;
    bool canceled = false;   ///< BT 가 취소했다 — '해 없음' 이 아니다
    /// failure_dump_dir 이 있을 때만 채운다: 칸(my * w + mx)마다 펼친 모드 (1 지상, 2 공중)
    std::vector<uint8_t> reached;
  };

  /// 탐색이 받아들이는 경로의 종류.
  ///   Any            지상·비행 자유 (본 계획)
  ///   GroundOnly     비행 없이 (대안 비교용)
  ///   RequireFlight  바퀴로 못 가는 칸 위를 한 번 이상 난 경로만 목표로 인정 (대안 비교용)
  enum class SearchMode : uint8_t {Any, GroundOnly, RequireFlight};

  /// timeout_s 가 0 이하면 timeout_s_ 를 쓴다.
  SearchResult search(
    const State & start, const State & goal,
    const std::function<bool()> & cancel_checker,
    SearchMode mode = SearchMode::Any, double timeout_s = 0.0) const;

  /// 탐색 결과를 실제로 내보낼 경로로 다듬고 그 경로의 비용을 잰다 (스무딩 포함).
  /// 본 경로와 대안이 같은 방식으로 비교되게 한 곳에 둔다.
  void finalizePath(
    const SearchResult & r, std::vector<Waypoint> & wps,
    double & cost, CostAccumulator & acc) const;

  /// 고른 경로와 반대 종류(지상만 / 비행 포함)의 최선 경로를 찾아 비용을 로그로 남긴다.
  /// 취소되면 false — 다음 계획에서 다시 잰다.
  bool logAlternative(
    const State & start, const State & goal, bool chosen_flies,
    double chosen_cost, const CostAccumulator & chosen_acc,
    const std::function<bool()> & cancel_checker) const;

  /// '해 없음' 순간의 지도와 탐색이 닿은 칸을 failure_dump_dir 에 파일 하나로 남긴다.
  /// 읽는 쪽: tools/plan_failure_view.py (형식도 거기 적혀 있다).
  void dumpFailure(const State & start, const State & goal, const SearchResult & r);

  // ---- 후처리 --------------------------------------------------------
  /// 격자 경로를 실좌표 경로로 변환
  std::vector<Waypoint> toWaypoints(const std::vector<State> & path) const;

  /// shortcut smoothing.
  /// 격자 A*는 이동 각도가 45도 배수로 제한되므로 후처리가 필요하다.
  /// 스무딩 없이는 연속 공간 플래너 대비 약 5% 손해를 본다.
  /// 모드 전환 지점은 건너뛰지 않는다 — 이착륙은 '같은 위치에서만'
  /// 허용되는 전이라 잘라내면 물리적으로 불가능한 경로가 된다.
  std::vector<Waypoint> smooth(const std::vector<Waypoint> & path) const;

  /// 두 점 사이 직선 이동이 가능한가 (같은 모드 가정)
  bool segmentOk(const Waypoint & a, const Waypoint & b) const;
  /// 한 구간의 비용. 불가능하면 false
  bool segmentCost(const Waypoint & a, const Waypoint & b, CostAccumulator & out) const;

  /// 지상 구간의 비용. rover_climb 이면 지나가는 지형의 총 상승량을 반영한다.
  CostAccumulator groundSegmentCost(
    const Waypoint & a, const Waypoint & b, double d) const;

  // ---- 출력 ----------------------------------------------------------
  nav_msgs::msg::Path toPathMsg(
    const std::vector<Waypoint> & wps, const std_msgs::msg::Header & header) const;

  /// 모드 전환 지점을 뽑아 ModeSwitchPlan 으로 만든다.
  /// 이륙-착륙 쌍에 같은 pair_id 를 부여해 BT 에서 매칭할 수 있게 한다.
  drobot_msgs::msg::ModeSwitchPlan buildSwitchPlan(
    const std::vector<Waypoint> & wps, const std_msgs::msg::Header & header) const;

  // ---- 멤버 ----------------------------------------------------------
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_ = nullptr;
  std::string name_;
  std::string modal_name_ = "hybrid";   ///< 로그 표시용
  std::string objective_name_ = "energy";   ///< 탐색 목적 (energy_model.hpp 의 Objective)
  std::string global_frame_;
  rclcpp::Logger logger_{rclcpp::get_logger("HybridAStarPlanner")};

  EnergyModel energy_;
  std::shared_ptr<TerrainSource> terrain_;
  /// terrain_ 이 LayerTerrainSource 일 때 같은 객체 (출발점 완화용). 아니면 nullptr
  std::shared_ptr<LayerTerrainSource> layer_terrain_;
  std::string terrain_layer_ = "elevation_layer";   ///< 지형 등급을 읽을 costmap 레이어 이름
  /// 실제 높이를 읽을 costmap 레이어 이름 (drobot_costmap_2_5d::ElevationHeightLayer). 빈 값이면 끔
  std::string height_layer_ = "elevation_height";
  std::unique_ptr<ProblemSpec> spec_;
  ProblemSpec::Params spec_params_;

  // 파라미터
  double timeout_s_ = 2.0;
  int max_expansions_ = 2000000;
  bool smooth_path_ = true;
  int smoothing_max_passes_ = 30;
  bool publish_switch_plan_ = true;
  double start_relax_radius_ = 0.35;   ///< m — 출발점 주변 INSCRIBED 를 막지 않는 반경
  double goal_tolerance_ = 0.5;        ///< m — 목표 칸이 막혔을 때 대신 쓸 칸을 찾는 반경
  /// 목표가 바뀐 첫 계획에서 대안(지상만 / 비행 포함) 비용을 한 번 계산해 로그로 남긴다.
  /// 탐색을 한 번 더 하므로 그 계획만 늦어진다 (alternative_timeout 까지).
  bool log_alternative_ = true;
  /// 장애물을 아는 하한 지도를 어림값으로 쓴다 (ProblemSpec::buildHeuristicMap). 끄면 옥타일 하한.
  /// 기본은 끈다 (2026-12-02 비교): 벽을 돌아가는 맵에서 확장 노드 26~57 % 감소(scn_loop · 사다리 ·
  /// 미로), 격자 비용은 그대로(최적성 유지). 그러나 가장 느린 hard_corridor(3.3 s) ·
  /// wc_sc8_x15_low(8 s)는
  /// 그대로였고 — 날아 넘을 장애물이 많아 하한이 옥타일과 비슷, 시간은 공중 상태 펼치기에
  /// 든다 — 60 x 40 m 지도에서는 만드는 데 0.3 s 가 더 든다.
  /// 켜면 동점 경로가 바뀌어 스무딩 뒤 C 가 ±1 % 흔들린다.
  bool heuristic_map_ = false;
  double heuristic_map_ms_ = 0.0;   ///< 지난 계획에서 하한 지도를 만드는 데 걸린 시간 (로그용)
  double alternative_timeout_ = 2.0;
  bool have_alt_goal_ = false;
  /// '해 없음' 이면 그 순간의 지도·탐색 범위를 여기에 남긴다 (dumpFailure). 빈 값이면 끔.
  /// 2026-11-29 hard_corridor: 두 번째 문 앞에서 24 만 노드를 다 펼치고 '해 없음' 이 두 번
  /// 났는데, 다음 계획은 같은 자리에서 바로 나왔다. 무엇이 길을 막았는지 로그로는 알 수 없었다.
  std::string failure_dump_dir_;
  int failure_dump_max_ = 20;   ///< 한 번 띄울 때 최대 몇 개까지 남기나 (디스크 보호)
  int failure_dumps_ = 0;

  /// 비행 구간(/mode_state 가 TAKING_OFF·FLYING·LANDING)에는 새로 계획하지 않고 지난 경로를
  /// 그대로 돌려준다. 2026-11-29 시뮬: 비행 중에 계획이 22 s 동안 나오지 않다가 컨트롤러가
  /// 'Resulting plan has 0 poses' 로 실패해 BT 가 후진 복구를 돌렸다. 공중 위치를 출발점으로
  /// 잡는 계획은 의미도 없다 — mode_manager 는 비행 중에 온 새 계획을 버린다.
  bool hold_during_flight_ = true;
  std::unique_ptr<drobot_nav2_plugins::FlightModeWatcher> flight_watcher_;
  nav_msgs::msg::Path last_path_;
  bool holding_logged_ = false;
  double alt_goal_x_ = 0.0;
  double alt_goal_y_ = 0.0;

  rclcpp_lifecycle::LifecyclePublisher<drobot_msgs::msg::ModeSwitchPlan>::SharedPtr
    switch_plan_pub_;
};

}  // namespace drobot_hybrid_planner

#endif  // DROBOT_HYBRID_PLANNER__HYBRID_ASTAR_PLANNER_HPP_
