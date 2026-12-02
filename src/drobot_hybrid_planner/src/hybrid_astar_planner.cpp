// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "drobot_hybrid_planner/hybrid_astar_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace drobot_hybrid_planner
{

// using-directive 대신 using-declaration 을 쓴다 (cpplint build/namespaces).
using std::chrono::duration;
using std::chrono::duration_cast;
using std::chrono::steady_clock;

namespace
{
double getD(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & n, double v)
{
  nav2_util::declare_parameter_if_not_declared(node, n, rclcpp::ParameterValue(v));
  return node->get_parameter(n).as_double();
}
int getI(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & n, int v)
{
  nav2_util::declare_parameter_if_not_declared(node, n, rclcpp::ParameterValue(v));
  return node->get_parameter(n).as_int();
}
bool getB(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & n, bool v)
{
  nav2_util::declare_parameter_if_not_declared(node, n, rclcpp::ParameterValue(v));
  return node->get_parameter(n).as_bool();
}
std::string getS(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & n, const std::string & v)
{
  nav2_util::declare_parameter_if_not_declared(node, n, rclcpp::ParameterValue(v));
  return node->get_parameter(n).as_string();
}

/// costmap 플러그인 중 이름이 name 이고 자기 격자를 가진 레이어(CostmapLayer).
/// 없으면 nullptr.
///
/// ElevationLayer 는 planner_server 가 가진 global_costmap 의 플러그인이라
/// 같은 프로세스에서 바로 꺼낼 수 있다 (Nav2 InflationLayer::getInflationLayer 와
/// 같은 방식). 토픽이 아니므로 지연·동기화 문제가 없고, createPlan 이 잡는
/// master 잠금이 레이어 갱신(updateMap)도 막는다.
/// 비행 고도 후보를 로그용 문자열로: "3개 (0.80 0.90 1.30 m)"
std::string levelsText(const std::vector<double> & levels)
{
  std::string out = std::to_string(levels.size()) + "개 (";
  char buf[16];
  for (size_t i = 0; i < levels.size(); ++i) {
    std::snprintf(buf, sizeof(buf), "%s%.2f", i ? " " : "", levels[i]);
    out += buf;
  }
  return out + " m)";
}

nav2_costmap_2d::Costmap2D * findLayerGrid(
  nav2_costmap_2d::Costmap2DROS & costmap_ros, const std::string & name)
{
  for (const auto & layer : *costmap_ros.getLayeredCostmap()->getPlugins()) {
    if (layer->getName() != name) {continue;}
    // CostmapLayer 는 Costmap2D 를 상속한다 — 그 격자가 레이어 자신의 결과다
    auto grid = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
    return grid ? grid.get() : nullptr;
  }
  return nullptr;
}
}  // namespace


size_t robotStartIndex(
  const nav_msgs::msg::Path & path, double rx, double ry,
  double max_search_m, double max_offset_m)
{
  size_t best = 0;
  double best_d = std::numeric_limits<double>::infinity();
  double along = 0.0;
  for (size_t k = 0; k < path.poses.size(); ++k) {
    const auto & p = path.poses[k].pose.position;
    if (p.z > 1e-6) {break;}   // 비행 구간부터는 보지 않는다
    if (k > 0) {
      const auto & q = path.poses[k - 1].pose.position;
      along += std::hypot(p.x - q.x, p.y - q.y);
      if (along > max_search_m) {break;}
    }
    const double d = std::hypot(p.x - rx, p.y - ry);
    if (d < best_d) {
      best_d = d;
      best = k;
    }
  }
  return best_d <= max_offset_m ? best : 0;
}


size_t sameModeRunEnd(const std::vector<Waypoint> & path, size_t i)
{
  size_t j = i;
  while (j + 1 < path.size() && path[j + 1].mode == path[i].mode) {++j;}
  return j;
}


nav_msgs::msg::Path densifyPath(
  const std::vector<Waypoint> & wps, double step, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::Path msg;
  msg.header = header;
  if (wps.empty()) {return msg;}
  step = std::max(step, 1e-3);

  const auto push = [&](double x, double y, double z, double yaw) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = header;
      ps.pose.position.x = x;
      ps.pose.position.y = y;
      // 비행 구간의 고도를 z에 담는다. 지상 컨트롤러는 z를 무시하고,
      // mode_manager 는 ModeSwitchPlan 으로 이착륙을 판단한다.
      ps.pose.position.z = z;
      ps.pose.orientation.z = std::sin(yaw / 2.0);
      ps.pose.orientation.w = std::cos(yaw / 2.0);
      msg.poses.push_back(ps);
    };

  // 첫 점의 yaw 는 처음으로 수평 이동하는 구간의 방향
  double yaw = 0.0;
  for (size_t i = 0; i + 1 < wps.size(); ++i) {
    const double dx = wps[i + 1].x - wps[i].x;
    const double dy = wps[i + 1].y - wps[i].y;
    if (std::hypot(dx, dy) > 1e-9) {yaw = std::atan2(dy, dx); break;}
  }

  for (size_t i = 0; i + 1 < wps.size(); ++i) {
    const Waypoint & a = wps[i];
    const Waypoint & b = wps[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len = std::hypot(dx, dy);
    if (len > 1e-9) {yaw = std::atan2(dy, dx);}
    push(a.x, a.y, a.z, yaw);
    // a 와 b 사이를 step 간격으로 채운다 (b 는 다음 구간에서 넣는다)
    const int n = static_cast<int>(std::floor(len / step - 1e-9));
    for (int k = 1; k <= n; ++k) {
      const double t = k * step / len;
      push(a.x + t * dx, a.y + t * dy, a.z + t * (b.z - a.z), yaw);
    }
  }
  const Waypoint & last = wps.back();
  push(last.x, last.y, last.z, yaw);
  return msg;
}


// ---------------------------------------------------------------------------
// 생명주기
// ---------------------------------------------------------------------------
void HybridAStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();
  logger_ = node->get_logger();

  const std::string p = name_ + ".";

  timeout_s_ = getD(node, p + "timeout", timeout_s_);
  max_expansions_ = getI(node, p + "max_expansions", max_expansions_);
  smooth_path_ = getB(node, p + "smooth_path", smooth_path_);
  smoothing_max_passes_ = getI(node, p + "smoothing_max_passes", smoothing_max_passes_);
  publish_switch_plan_ = getB(node, p + "publish_mode_switch_plan", publish_switch_plan_);
  start_relax_radius_ = getD(node, p + "start_relax_radius", start_relax_radius_);
  goal_tolerance_ = getD(node, p + "goal_tolerance", goal_tolerance_);
  log_alternative_ = getB(node, p + "log_alternative", log_alternative_);
  heuristic_map_ = getB(node, p + "heuristic_map", heuristic_map_);
  alternative_timeout_ = getD(node, p + "alternative_timeout", alternative_timeout_);
  failure_dump_dir_ = getS(node, p + "failure_dump_dir", failure_dump_dir_);
  failure_dump_max_ = getI(node, p + "failure_dump_max", failure_dump_max_);
  hold_during_flight_ = getB(node, p + "hold_during_flight", hold_during_flight_);
  if (hold_during_flight_) {
    flight_watcher_ = std::make_unique<drobot_nav2_plugins::FlightModeWatcher>(
      node, getS(node, p + "mode_topic", std::string("/mode_state")),
      getD(node, p + "mode_stale_timeout", 1.0));
  }

  spec_params_.flight_clearance = getD(node, p + "flight_clearance", 0.8);
  // 비행 한 구간 최대 거리 — 인터페이스 규약 SSOT max_flight_distance.
  // mode_manager 도 같은 값으로 검사한다. 0 이하면 제한 없음.
  // 실행 오차 여유: 로봇은 이륙점에서 몇 cm 앞뒤에 서고 비행은 그 자리에서 시작한다
  // (mode_manager STOPPING). 계획을 한계에 딱 붙이면(4.95 m) 실제 비행이 한계를 넘는다 —
  // 11-29 시뮬에서 이륙점 0.31 m 앞에 서 5.26 m 가 됐다. SSOT 값(5.0)은 그대로 두고
  // 계획에서만 margin 을 뺀다.
  spec_params_.max_flight_distance = std::max(
    0.0, getD(node, p + "max_flight_segment", 15.0) -
    getD(node, p + "flight_segment_margin", 0.0));
  spec_params_.flight_distance_bin = getD(node, p + "flight_distance_bin", 0.25);
  // 비행 중 몸체 반경 — 0 이면 중심 칸만 본다 (ProblemSpec::Params 주석)
  spec_params_.air_body_radius = getD(node, p + "air_body_radius", 0.0);
  // 경로 여유 — 기본 0 이면 꺼진다 (ProblemSpec::Params 주석 참고). nav2 yaml 에서 켠다.
  spec_params_.min_ground_clearance = getD(node, p + "min_ground_clearance", 0.0);
  spec_params_.min_landing_clearance = getD(node, p + "min_landing_clearance", 0.0);
  spec_params_.min_takeoff_clearance = getD(node, p + "min_takeoff_clearance", 0.0);
  spec_params_.clearance_weight = getD(node, p + "clearance_weight", 0.0);
  spec_params_.clearance_decay = getD(node, p + "clearance_decay", 2.0);
  spec_params_.clearance_range = getD(node, p + "clearance_range", 1.0);
  spec_params_.allow_diagonal = getB(node, p + "allow_diagonal", true);
  spec_params_.check_diagonal_corners = getB(node, p + "check_diagonal_corners", true);

  // 천장 높이와 로버 통과 높이는 costmap 쪽 설정과 맞춰야 한다.
  // elevation_params.yaml 의 값과 동일하게 두는 것을 전제로 한다.
  spec_params_.ceiling_height = getD(node, p + "ceiling_height", 2.5);
  spec_params_.rover_max_height = getD(node, p + "rover_traversable_max", 0.15);

  // 이동 방식(modal). modal 들을 같은 비용 함수로 비교하기 위해
  // 파라미터 하나로 갈아끼울 수 있게 둔다.
  //   rover_detour  우회      장애물을 피해 돌아간다
  //   rover_climb   밟고넘기   climb_mode.max_height 이하 장애물은 타고 넘는다
  //   hybrid        하이브리드  드론으로 전환해 날아 넘는다
  //   drone_only    드론 only  바퀴로 움직이지 않는다 (출발에서 뜨고 목표에 내린다)
  modal_name_ = getS(node, p + "modal", modal_name_);
  if (modal_name_ == "rover_detour") {
    spec_params_.modal = Modal::RoverDetour;
  } else if (modal_name_ == "rover_climb") {
    spec_params_.modal = Modal::RoverClimb;
  } else if (modal_name_ == "hybrid") {
    spec_params_.modal = Modal::Hybrid;
  } else if (modal_name_ == "drone_only") {
    spec_params_.modal = Modal::DroneOnly;
  } else {
    RCLCPP_WARN(
      logger_,
      "알 수 없는 modal '%s' — hybrid 로 처리한다. "
      "가능한 값: rover_detour / rover_climb / hybrid / drone_only",
      modal_name_.c_str());
    spec_params_.modal = Modal::Hybrid;
    modal_name_ = "hybrid";
  }

  // 에너지 모델은 energy_model 네임스페이스 아래에서 읽는다
  energy_.configure(node, "energy_model");

  // 탐색 목적 (energy_model.hpp 의 Objective). 에너지 세트와 별개인 '방식' 선택이다.
  //   energy    제안 방식 — wE·E + wS·전환 + wT·T (기본)
  //   distance  최단거리 — 지상 + 비행 수평 + 이착륙 수직 거리
  // 모르는 값이면 멈춘다. 조용히 energy 로 돌면 비교 대상 실행이 제안 방식으로 기록된다.
  // 아래에서 ProblemSpec 을 만들기 전에 정해야 한다 — 휴리스틱의 1 m 단가가 그 생성자에서
  // cost() 로 계산된다.
  objective_name_ = getS(node, p + "objective", objective_name_);
  if (objective_name_ == "energy") {
    energy_.setObjective(Objective::Energy);
  } else if (objective_name_ == "distance") {
    energy_.setObjective(Objective::Distance);
  } else {
    throw std::runtime_error(
            "HybridAStarPlanner: 알 수 없는 objective '" + objective_name_ +
            "' — 가능한 값: energy / distance");
  }
  // 거리 목적에도 여유 페널티를 더하는가 (energy_model.hpp 의 Objective 주석).
  // energy 목적에는 상관없다.
  energy_.setDistanceClearance(getB(node, p + "distance_clearance", false));
  // 그때는 비행 구간에도 같은 여유를 붙인다 — 경로 전체에 (ProblemParams::air_clearance).
  spec_params_.air_clearance =
    energy_.objective() == Objective::Distance && energy_.distanceClearance();

  // 지형 소스 — 등급은 ElevationLayer 자체 격자에서, 충돌은 master 에서 읽는다
  // (LayerTerrainSource, COST_HEIGHT_CONTRACT.md 의 (b-0)).
  // master cost 에서 등급을 읽으면 inflation 이 지형으로 읽힌다.
  CostmapTerrainSource::Config tcfg;
  tcfg.h_rover = spec_params_.rover_max_height;
  tcfg.h_flyover = getD(node, p + "flyover_representative_height", 0.60);
  terrain_layer_ = getS(node, p + "terrain_layer", terrain_layer_);
  spec_params_.land_only_on_observed = getB(node, p + "land_only_on_observed", true);
  spec_params_.fly_only_over_observed = getB(node, p + "fly_only_over_observed", true);
  spec_params_.prune_air_levels = getB(node, p + "prune_air_levels", false);

  nav2_costmap_2d::Costmap2D * grade = findLayerGrid(*costmap_ros, terrain_layer_);
  const bool same_size = grade != nullptr &&
    grade->getSizeInCellsX() == costmap_->getSizeInCellsX() &&
    grade->getSizeInCellsY() == costmap_->getSizeInCellsY();
  if (grade != nullptr && !same_size) {
    RCLCPP_WARN(
      logger_, "'%s' 격자 크기가 master 와 다르다 (%ux%u vs %ux%u) — 쓰지 않는다",
      terrain_layer_.c_str(), grade->getSizeInCellsX(), grade->getSizeInCellsY(),
      costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY());
    grade = nullptr;
  }
  if (grade != nullptr) {
    layer_terrain_ = std::make_shared<LayerTerrainSource>(grade, costmap_, tcfg);
    terrain_ = layer_terrain_;

    // 실제 높이 — 비행 고도를 등급의 대표값(0.60 m) 대신 잰 높이로 정한다.
    // 없으면 예전처럼 대표값으로 정하고, 0.6 m 넘는 fly_over 장애물 위로는 충돌 고도가
    // 나올 수 있다 (COST_HEIGHT_CONTRACT.md 4 절).
    height_layer_ = getS(node, p + "height_layer", height_layer_);
    const double height_unit = getD(node, p + "height_unit", 0.01);
    nav2_costmap_2d::Costmap2D * height =
      height_layer_.empty() ? nullptr : findLayerGrid(*costmap_ros, height_layer_);
    if (height != nullptr &&
      (height->getSizeInCellsX() != grade->getSizeInCellsX() ||
      height->getSizeInCellsY() != grade->getSizeInCellsY()))
    {
      RCLCPP_WARN(
        logger_, "'%s' 격자 크기가 등급 격자와 다르다 — 쓰지 않는다", height_layer_.c_str());
      height = nullptr;
    }
    if (height != nullptr) {
      layer_terrain_->setHeightGrid(height, height_unit);
      spec_params_.air_level_step = getD(node, p + "air_level_step", 0.10);
      RCLCPP_INFO(
        logger_, "비행 고도: 레이어 '%s' 의 실제 높이 (%.3f m 단위, 후보 간격 %.2f m)",
        height_layer_.c_str(), height_unit, spec_params_.air_level_step);
    } else if (!height_layer_.empty()) {
      RCLCPP_WARN(
        logger_, "costmap 에 '%s' 레이어가 없다 — 비행 고도를 등급 대표 높이(fly_over %.2f m)로 "
        "정한다. 그보다 높은 장애물 위로 충돌 고도가 나올 수 있다.",
        height_layer_.c_str(), tcfg.h_flyover);
    }
  } else {
    // 대비책 — 예전 방식. 관측 여부를 모르므로 land_only_on_observed 도 효과가 없다.
    RCLCPP_WARN(
      logger_,
      "costmap 에 '%s' 레이어가 없다 — master cost 에서 지형 등급을 읽는다. "
      "inflation 이 지형으로 읽히고 착륙 관측 검사가 꺼진다 (COST_HEIGHT_CONTRACT.md).",
      terrain_layer_.c_str());
    terrain_ = std::make_shared<CostmapTerrainSource>(costmap_, tcfg);
  }

  spec_ = std::make_unique<ProblemSpec>(costmap_, terrain_, &energy_, spec_params_);
  const std::string terrain_desc =
    grade != nullptr ? "레이어 " + terrain_layer_ : "master cost (대비책)";

  if (publish_switch_plan_) {
    switch_plan_pub_ = node->create_publisher<drobot_msgs::msg::ModeSwitchPlan>(
      "mode_switch_points", rclcpp::QoS(1).transient_local());
  }

  RCLCPP_INFO(
    logger_,
    "HybridAStarPlanner '%s' 설정 완료: modal=%s, objective=%s, 거리목적_여유=%s, timeout=%.2fs, "
    "flight_clearance=%.2fm, z_max=%.2fm, 통과가능 h<=%.2fm, "
    "로버 통과높이<=%.2fm, 비행 1구간<=%.2fm(%u구간), corner_check=%s, 지형=%s, 착륙=%s, 비행=%s, "
    "여유>=%.2fm(이륙 %.2fm, 착륙 %.2fm, 비용 %.2f/m, %.1fm 까지), 비행 몸체 반경 %.2fm",
    name_.c_str(), modal_name_.c_str(), objective_name_.c_str(),
    energy_.distanceClearance() ? "on" : "off",
    timeout_s_,
    spec_params_.flight_clearance,
    spec_->zMax(), spec_->hLimit(), spec_->roverHLimit(),
    spec_params_.max_flight_distance, spec_->numFlightBins(),
    spec_params_.check_diagonal_corners ? "on" : "off",
    terrain_desc.c_str(), spec_params_.land_only_on_observed ? "관측 칸만" : "어디든",
    spec_params_.fly_only_over_observed ? "관측 칸 위만" : "어디든",
    spec_params_.min_ground_clearance, spec_params_.min_takeoff_clearance,
    spec_params_.min_landing_clearance,
    spec_params_.clearance_weight, spec_params_.clearance_range, spec_params_.air_body_radius);

  // 설정 충돌 경고 — 벤치마크에서 실제로 문제가 됐던 조합
  if (spec_->hLimit() <= spec_params_.rover_max_height) {
    RCLCPP_WARN(
      logger_,
      "천장(%.2fm) 대비 flight_clearance(%.2fm)가 커서 비행으로 넘을 수 있는 "
      "장애물이 없다. 사실상 지상 전용 플래너가 된다.",
      spec_params_.ceiling_height, spec_params_.flight_clearance);
  }
}

void HybridAStarPlanner::cleanup()
{
  RCLCPP_INFO(logger_, "HybridAStarPlanner '%s' 정리", name_.c_str());
  spec_.reset();
  terrain_.reset();
  layer_terrain_.reset();
  switch_plan_pub_.reset();
}

void HybridAStarPlanner::activate()
{
  RCLCPP_INFO(logger_, "HybridAStarPlanner '%s' 활성화", name_.c_str());
  if (switch_plan_pub_) {switch_plan_pub_->on_activate();}
}

void HybridAStarPlanner::deactivate()
{
  RCLCPP_INFO(logger_, "HybridAStarPlanner '%s' 비활성화", name_.c_str());
  if (switch_plan_pub_) {switch_plan_pub_->on_deactivate();}
}


// ---------------------------------------------------------------------------
// A* 탐색
// ---------------------------------------------------------------------------
HybridAStarPlanner::SearchResult HybridAStarPlanner::search(
  const State & start, const State & goal,
  const std::function<bool()> & cancel_checker,
  SearchMode mode, double timeout_s) const
{
  SearchResult result;
  const auto t0 = steady_clock::now();
  const double time_limit = timeout_s > 0.0 ? timeout_s : timeout_s_;

  // RequireFlight: '바퀴로 못 가는 칸 위를 날았나(flew)' 를 상태에 붙인다. 그런 경로만
  // 목표로 인정한다. 그냥 '한 번 이착륙' 이면 평지에서 제자리 이착륙을 끼운 지상 경로가
  // 답이 돼 비교가 무의미했다 (2026-11-29 확인: 여유비용이 지상 경로와 똑같고 9 s 만 길었다).
  const bool need_fly = (mode == SearchMode::RequireFlight);
  const auto key = [&](const State & s, bool flew) -> size_t {
      const size_t i = spec_->index(s);
      return need_fly ? i * 2 + (flew ? 1 : 0) : i;
    };

  // g[s] = 시작점에서 s까지의 최소 비용
  std::unordered_map<size_t, double> g;
  std::unordered_map<size_t, CostAccumulator> g_acc;
  std::unordered_map<size_t, std::pair<State, bool>> parent;
  std::vector<bool> closed(spec_->numStates() * (need_fly ? 2 : 1), false);

  // 비행 거리 지배 판정. 같은 (셀, 고도)에서 먼저 꺼낸 상태는 g 가 같거나 작다
  // (h 가 같으므로 f 순서 = g 순서). 그 상태가 비행 거리도 같거나 짧았다면
  // 지금 상태로 갈 수 있는 곳은 전부 그쪽에서도 같거나 싼 비용으로 갈 수 있다.
  // 그래서 (셀, 고도)마다 지금까지 꺼낸 최소 비행 거리만 기억하고, 그보다 길면
  // 펼치지 않는다. 최적성을 잃지 않고 fbin 으로 늘어난 상태를 대부분 쳐낸다.
  // RequireFlight 에서는 '장애물 위를 이미 난' 상태와 아닌 상태를 따로 센다 — 안 난 쪽이
  // 비행 거리가 짧다고 이미 난 쪽을 쳐내면, 목표로 인정되는 경로를 잃는다.
  std::vector<float> min_flown;
  const size_t fly_slots = need_fly ? 2 : 1;
  if (spec_->limitsFlight()) {
    min_flown.assign(
      spec_->numAirKeys() * fly_slots, std::numeric_limits<float>::infinity());
  }

  const size_t start_idx = key(start, false);
  g[start_idx] = 0.0;
  g_acc[start_idx] = CostAccumulator{};

  // (f, tie, state) — tie는 동률 시 결정론적 순서를 보장하기 위한 카운터.
  // 이게 없으면 같은 f를 가진 상태들의 처리 순서가 불안정해져
  // "결정론적 재현성"이라는 A*의 장점이 깨진다.
  struct Item
  {
    double f;
    uint64_t tie;
    State s;
    bool flew;
    bool operator>(const Item & o) const
    {
      return f > o.f || (f == o.f && tie > o.tie);
    }
  };
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  uint64_t counter = 0;
  open.push({spec_->heuristic(start, goal), counter++, start, false});

  std::vector<ProblemSpec::Edge> edges;
  edges.reserve(16);

  const unsigned int size_x = costmap_->getSizeInCellsX();
  if (!failure_dump_dir_.empty() && mode == SearchMode::Any) {
    result.reached.assign(static_cast<size_t>(size_x) * costmap_->getSizeInCellsY(), 0);
  }

  while (!open.empty()) {
    // 타임아웃/취소 확인은 매 반복이 아니라 주기적으로 (호출 자체도 비용)
    if ((result.n_expanded & 0x3FF) == 0) {
      const double elapsed =
        duration_cast<duration<double>>(steady_clock::now() - t0).count();
      if (elapsed > time_limit) {
        result.timed_out = true;
        break;
      }
      if (cancel_checker && cancel_checker()) {
        result.canceled = true;
        break;
      }
    }
    if (static_cast<int>(result.n_expanded) >= max_expansions_) {
      result.timed_out = true;
      break;
    }

    const Item top = open.top();
    open.pop();
    const size_t idx = key(top.s, top.flew);
    if (closed[idx]) {continue;}
    closed[idx] = true;
    if (top.s.mode == AIR && !min_flown.empty()) {
      float & best = min_flown[spec_->airKey(top.s) * fly_slots + (top.flew ? 1 : 0)];
      if (top.s.flown >= best) {continue;}   // 지배당함
      best = top.s.flown;
    }
    ++result.n_expanded;
    if (!result.reached.empty()) {
      result.reached[static_cast<size_t>(top.s.my) * size_x + top.s.mx] |=
        top.s.mode == AIR ? 2 : 1;
    }

    if (top.s == goal && (!need_fly || top.flew)) {
      // 경로 복원
      State cur = top.s;
      bool cur_flew = top.flew;
      result.path.push_back(cur);
      while (true) {
        auto it = parent.find(key(cur, cur_flew));
        if (it == parent.end()) {break;}
        cur = it->second.first;
        cur_flew = it->second.second;
        result.path.push_back(cur);
      }
      std::reverse(result.path.begin(), result.path.end());
      result.found = true;
      result.cost = g[idx];
      result.acc = g_acc[idx];
      return result;
    }

    spec_->neighbors(top.s, edges);
    for (const auto & e : edges) {
      if (mode == SearchMode::GroundOnly && e.next.mode == AIR) {continue;}
      const bool nflew = top.flew ||
        (need_fly && e.next.mode == AIR && !spec_->groundOk(e.next.mx, e.next.my));
      const size_t nidx = key(e.next, nflew);
      if (closed[nidx]) {continue;}

      const CostAccumulator new_acc = g_acc[idx] + e.acc;
      const double new_g = energy_.cost(new_acc);

      auto it = g.find(nidx);
      if (it == g.end() || new_g < it->second - 1e-12) {
        g[nidx] = new_g;
        g_acc[nidx] = new_acc;
        parent[nidx] = {top.s, top.flew};
        const double hn = spec_->heuristic(e.next, goal);
        if (!std::isfinite(hn)) {continue;}   // 목표에 닿을 수 없는 칸 (하한 지도)
        open.push({new_g + hn, counter++, e.next, nflew});
      }
    }
  }

  return result;
}


// ---------------------------------------------------------------------------
// 후처리
// ---------------------------------------------------------------------------
void HybridAStarPlanner::dumpFailure(
  const State & start, const State & goal, const SearchResult & r)
{
  if (failure_dump_dir_.empty() || r.reached.empty() || failure_dumps_ >= failure_dump_max_) {
    return;
  }
  ++failure_dumps_;
  std::error_code ec;
  std::filesystem::create_directories(failure_dump_dir_, ec);
  char stamp[32];
  const std::time_t now = std::time(nullptr);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
  const std::string path = failure_dump_dir_ + "/planfail_" + stamp + "_" +
    std::to_string(failure_dumps_) + ".bin";
  std::ofstream f(path, std::ios::binary);
  if (!f) {
    RCLCPP_WARN(logger_, "해 없음 덤프를 쓸 수 없다: %s", path.c_str());
    return;
  }

  const unsigned int w = costmap_->getSizeInCellsX(), h = costmap_->getSizeInCellsY();
  const size_t n = static_cast<size_t>(w) * h;
  std::vector<std::pair<std::string, nav2_costmap_2d::Costmap2D *>> layers;
  for (const auto & layer : *costmap_ros_->getLayeredCostmap()->getPlugins()) {
    auto grid = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(layer);
    if (grid && grid->getSizeInCellsX() == w && grid->getSizeInCellsY() == h) {
      layers.emplace_back(layer->getName(), grid.get());
    }
  }
  const auto & levels = spec_->airLevels();
  f << "DROBOT_PLANFAIL 1\n"
    << "size " << w << " " << h << " " << costmap_->getResolution() << " "
    << costmap_->getOriginX() << " " << costmap_->getOriginY() << "\n"
    << "start " << start.mx << " " << start.my << " goal " << goal.mx << " " << goal.my << "\n"
    << "expanded " << r.n_expanded << "\n"
    << "clearance " << spec_params_.min_ground_clearance << " "
    << spec_params_.min_takeoff_clearance << " " << spec_params_.min_landing_clearance << "\n"
    << "levels " << levels.size();
  for (double v : levels) {
    f << " " << v;
  }
  f << "\nlayers " << layers.size();
  for (const auto & l : layers) {
    f << " " << l.first;
  }
  f << "\nDATA\n";

  // 칸 순서는 costmap 과 같다 (my * w + mx)
  f.write(reinterpret_cast<const char *>(costmap_->getCharMap()), static_cast<std::streamsize>(n));
  for (const auto & l : layers) {
    f.write(reinterpret_cast<const char *>(l.second->getCharMap()),
        static_cast<std::streamsize>(n));
  }
  std::vector<float> fv(n);
  std::vector<uint8_t> bv(n);
  const auto put_f = [&](auto fn) {
      for (unsigned int my = 0; my < h; ++my) {
        for (unsigned int mx = 0; mx < w; ++mx) {
          fv[my * w + mx] = static_cast<float>(fn(mx, my));
        }
      }
      f.write(reinterpret_cast<const char *>(fv.data()), static_cast<std::streamsize>(n * 4));
    };
  const auto put_b = [&](auto fn) {
      for (unsigned int my = 0; my < h; ++my) {
        for (unsigned int mx = 0; mx < w; ++mx) {
          bv[my * w + mx] = fn(mx, my);
        }
      }
      f.write(reinterpret_cast<const char *>(bv.data()), static_cast<std::streamsize>(n));
    };
  put_f([&](unsigned int x, unsigned int y) {return spec_->terrain(x, y);});
  put_f([&](unsigned int x, unsigned int y) {return spec_->airTerrain(x, y);});
  put_f([&](unsigned int x, unsigned int y) {return std::min(spec_->clearance(x, y), 1e3);});
  put_b(
    [&](unsigned int x, unsigned int y) -> uint8_t {
      return (spec_->groundOk(x, y) ? 1 : 0) | (spec_->landingOk(x, y) ? 2 : 0) |
             (spec_->takeoffOk(x, y) ? 4 : 0);
    });
  put_b(
    [&](unsigned int x, unsigned int y) -> uint8_t {
      uint8_t bits = 0;
      for (size_t lv = 0; lv < levels.size() && lv < 8; ++lv) {
        if (spec_->airOkAt(x, y, static_cast<uint8_t>(lv))) {bits |= 1u << lv;}
      }
      return bits;
    });
  f.write(reinterpret_cast<const char *>(r.reached.data()), static_cast<std::streamsize>(n));
  RCLCPP_WARN(
    logger_, "해 없음 순간의 지도·탐색 범위를 남겼다: %s (tools/plan_failure_view.py 로 본다)",
    path.c_str());
}

std::vector<Waypoint> HybridAStarPlanner::toWaypoints(const std::vector<State> & path) const
{
  std::vector<Waypoint> out;
  out.reserve(path.size());
  for (const auto & s : path) {
    double wx, wy;
    costmap_->mapToWorld(s.mx, s.my, wx, wy);
    Waypoint w;
    w.x = wx;
    w.y = wy;
    w.mode = s.mode;
    // 고도가 지형을 따라가지 않고 비행 구간 내내 고정이므로
    // 셀이 아니라 level 로 조회한다.
    w.z = (s.mode == AIR) ? spec_->levelZ(s.level) : 0.0;
    out.push_back(w);
  }
  return out;
}


bool HybridAStarPlanner::segmentOk(const Waypoint & a, const Waypoint & b) const
{
  if (a.mode != b.mode) {return false;}

  const double res = costmap_->getResolution();
  const double dist = std::hypot(b.x - a.x, b.y - a.y);
  // 보간 간격을 셀 크기의 절반 이하로. 성기면 두 샘플 사이의 얇은 벽을
  // 그냥 지나쳐 버린다 (corner-cutting과 같은 종류의 함정).
  const int n = std::max(2, static_cast<int>(dist / (res * 0.4)) + 1);

  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const double x = a.x + (b.x - a.x) * t;
    const double y = a.y + (b.y - a.y) * t;
    unsigned int mx, my;
    if (!costmap_->worldToMap(x, y, mx, my)) {return false;}

    if (a.mode == GROUND) {
      if (!spec_->groundOk(mx, my)) {return false;}
    } else {
      const double z = a.z + (b.z - a.z) * t;
      // 탐색(airOkAt)과 같은 판정을 쓴다 — 관측 여부, 몸체 반경 안의 최대 높이, 천장.
      // 예전에는 여기서 중심 칸의 높이(terrain)만 봤다. 탐색은 몸체 반경(air_body_radius 0.35 m)을
      // 지켜 벽에서 떨어져 가는데, 스무딩의 직선 지름길이 그 모서리를 다시 잘라 넘을 수 없는 벽
      // 한 칸 옆으로 지났다 (2026-11-30 scn_tall · drone_only: 3 m 벽 모서리에서 0.09 m.
      // 물리 비행에서 몸체가 벽에 닿아 170° 돌았다. 운동학 재생에서는 드러나지 않았다).
      if (!spec_->airOkAtZ(mx, my, z)) {return false;}
    }
  }
  return true;
}


bool HybridAStarPlanner::segmentCost(
  const Waypoint & a, const Waypoint & b, CostAccumulator & out) const
{
  const double d = std::hypot(b.x - a.x, b.y - a.y);

  // 모드 전환 — 같은 위치에서만
  if (a.mode != b.mode) {
    if (d > 1e-6) {return false;}
    out = (b.mode == AIR) ? energy_.takeoff(b.z) : energy_.landing(a.z);
    return true;
  }

  if (!segmentOk(a, b)) {return false;}

  if (a.mode == GROUND) {
    out = groundSegmentCost(a, b, d);
    return true;
  }

  // 비행 구간은 고도가 고정이라 두 끝점의 z 가 같아야 한다.
  // 다르면 서로 다른 비행 구간의 점을 이으려는 것이므로 허용하지 않는다.
  // (고도를 바꾸려면 착륙 후 재이륙해야 하고, 그 지점은 모드 전환으로 보존된다)
  if (std::fabs(b.z - a.z) > 1e-9) {return false;}

  unsigned int amx, amy, bmx, bmy;
  if (!costmap_->worldToMap(a.x, a.y, amx, amy)) {return false;}
  if (!costmap_->worldToMap(b.x, b.y, bmx, bmy)) {return false;}
  const double clr = std::min(
    a.z - spec_->terrain(amx, amy), b.z - spec_->terrain(bmx, bmy));

  out = energy_.airMoveHorizontal(d, clr);
  if (spec_params_.air_clearance) {   // 탐색의 공중 간선과 같은 규칙 (ProblemParams::air_clearance)
    out.clearance_penalty = spec_->segmentClearancePenalty(a.x, a.y, b.x, b.y);
  }
  return true;
}


CostAccumulator HybridAStarPlanner::groundSegmentCost(
  const Waypoint & a, const Waypoint & b, double d) const
{
  // 경로 여유 비용 — 격자 경로(groundEdge)와 같은 규칙으로 직선을 따라 잰다.
  // 빠뜨리면 스무딩이 '여유 비용이 없는 직선' 을 더 싸다고 보고 모서리를 다시 자른다.
  const double clearance_cost = spec_->segmentClearancePenalty(a.x, a.y, b.x, b.y);

  if (!spec_->allowClimb()) {
    CostAccumulator acc = energy_.groundMove(d);
    if (energy_.stepOverEnabled()) {
      // 낮은 턱을 밟고 올라서는 값 — ProblemSpec::groundEdge 와 같은 규칙을 직선에도 적용한다.
      // 빠뜨리면 스무딩이 '턱 값이 없는 직선' 을 더 싸다고 본다.
      // 아래 등반 계산과 같은 간격으로 센다.
      const double res = costmap_->getResolution();
      const int n = std::max(1, static_cast<int>(std::lround(d / res)));
      unsigned int mx, my;
      double prev_h = 0.0;
      if (costmap_->worldToMap(a.x, a.y, mx, my)) {prev_h = spec_->terrain(mx, my);}
      for (int i = 1; i <= n; ++i) {
        const double t = static_cast<double>(i) / n;
        double h = prev_h;
        if (costmap_->worldToMap(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, mx, my)) {
          h = spec_->terrain(mx, my);
        }
        acc += energy_.stepOver(h - prev_h);
        prev_h = h;
      }
    }
    acc.clearance_penalty = clearance_cost;
    return acc;
  }

  // rover_climb 에서는 직선이 장애물 위를 지날 수 있다.
  // 평지 주행 비용만 매기면 '밟고 넘기'가 공짜가 되어 부당하게 싸진다.
  // ProblemSpec::groundEdge 와 같은 규칙(양의 높이차에만 부과)을
  // 직선 구간에도 적용해야 격자 경로와 스무딩 경로의 비용이 일관된다.
  //
  // 격자 해상도 간격으로 샘플링해 셀 단위 이동을 흉내낸다.
  // 지형이 셀 단위 계단 함수라 이 간격이면 상승 지점을 놓치지 않는다.
  const double res = costmap_->getResolution();
  const int n = std::max(1, static_cast<int>(std::lround(d / res)));
  const double step = d / n;

  CostAccumulator total;
  unsigned int mx, my;
  double prev_h = 0.0;
  if (costmap_->worldToMap(a.x, a.y, mx, my)) {prev_h = spec_->terrain(mx, my);}

  for (int i = 1; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    const double x = a.x + (b.x - a.x) * t;
    const double y = a.y + (b.y - a.y) * t;
    double h = prev_h;
    if (costmap_->worldToMap(x, y, mx, my)) {h = spec_->terrain(mx, my);}
    total += energy_.roverClimbMove(step, h - prev_h);
    prev_h = h;
  }
  total.clearance_penalty = clearance_cost;
  return total;
}


std::vector<Waypoint> HybridAStarPlanner::smooth(const std::vector<Waypoint> & path) const
{
  if (path.size() < 3) {return path;}

  // 성능 주의:
  //   예전 구현은 pass 마다 모든 (i, j) 쌍을 보고, 각 쌍마다 i..j 구간 비용을
  //   다시 합산했다. 즉 O(passes * n^3) 이고 segmentCost 안에는 충돌검사
  //   보간까지 들어 있다. 경로 381점에서 23.9초가 걸렸다
  //   (탐색은 381노드/0.1초인데 스무딩이 나머지를 다 썼다).
  //
  //   두 가지로 고쳤다:
  //     1) 구간 비용을 누적합(prefix sum)으로 O(1) 조회
  //     2) j 탐색 범위를 lookahead 로 제한 — 멀리 있는 두 점이 직선으로
  //        이어지는 경우는 드물고, 있어도 여러 pass 에 걸쳐 점진적으로 줄어든다
  //   결과적으로 O(passes * n * lookahead) 가 된다.
  constexpr size_t kLookahead = 40;

  std::vector<Waypoint> cur = path;

  for (int pass = 0; pass < smoothing_max_passes_; ++pass) {
    const size_t n = cur.size();
    if (n < 3) {break;}

    // prefix[k] = cur[0]..cur[k] 까지의 누적 비용.
    // 구간 i..j 비용 = prefix[j] - prefix[i] (스칼라이므로 차이로 구할 수 있다)
    std::vector<double> prefix(n, 0.0);
    bool prefix_ok = true;
    for (size_t k = 0; k + 1 < n; ++k) {
      CostAccumulator seg;
      if (!segmentCost(cur[k], cur[k + 1], seg)) {prefix_ok = false; break;}
      prefix[k + 1] = prefix[k] + energy_.cost(seg);
    }
    if (!prefix_ok) {break;}   // 경로가 이미 무효하면 더 손대지 않는다

    bool changed = false;
    std::vector<Waypoint> next;
    next.reserve(n);
    next.push_back(cur[0]);

    size_t i = 0;
    while (i + 1 < n) {
      // 모드 전환점은 건너뛰지 않는다 (sameModeRunEnd 주석)
      const size_t j_max = std::min(sameModeRunEnd(cur, i), i + kLookahead);
      size_t best_j = i + 1;
      // 가장 멀리 있는 j 부터 본다 — 많이 자를수록 이득이 크다
      for (size_t j = j_max; j > i + 1; --j) {
        CostAccumulator direct;
        if (!segmentCost(cur[i], cur[j], direct)) {continue;}
        if (prefix[j] - prefix[i] - energy_.cost(direct) > 1e-9) {
          best_j = j;
          changed = true;
          break;
        }
      }
      next.push_back(cur[best_j]);
      i = best_j;
    }

    cur = std::move(next);
    if (!changed) {break;}
  }
  return cur;
}


// ---------------------------------------------------------------------------
// 출력
// ---------------------------------------------------------------------------
nav_msgs::msg::Path HybridAStarPlanner::toPathMsg(
  const std::vector<Waypoint> & wps, const std_msgs::msg::Header & header) const
{
  return densifyPath(wps, costmap_->getResolution(), header);
}


drobot_msgs::msg::ModeSwitchPlan HybridAStarPlanner::buildSwitchPlan(
  const std::vector<Waypoint> & wps, const std_msgs::msg::Header & header) const
{
  drobot_msgs::msg::ModeSwitchPlan plan;
  plan.header = header;

  uint32_t pair_id = 0;
  double total_flight_energy = 0.0;
  double seg_flight_energy = 0.0;
  bool in_flight = false;

  for (size_t i = 0; i + 1 < wps.size(); ++i) {
    const auto & a = wps[i];
    const auto & b = wps[i + 1];

    if (a.mode == GROUND && b.mode == AIR) {
      // 이륙
      drobot_msgs::msg::ModeSwitchPoint pt;
      pt.header = header;
      pt.position.x = a.x;
      pt.position.y = a.y;
      pt.position.z = 0.0;
      pt.switch_type = drobot_msgs::msg::ModeSwitchPoint::GROUND_TO_AIR;
      pt.flight_altitude = b.z;
      pt.estimated_energy_cost = energy_.takeoff(b.z).e_switch;
      pt.pair_id = pair_id;
      plan.switch_points.push_back(pt);

      total_flight_energy += pt.estimated_energy_cost;
      seg_flight_energy = 0.0;
      in_flight = true;

    } else if (a.mode == AIR && b.mode == GROUND) {
      // 착륙
      drobot_msgs::msg::ModeSwitchPoint pt;
      pt.header = header;
      pt.position.x = a.x;
      pt.position.y = a.y;
      pt.position.z = 0.0;
      pt.switch_type = drobot_msgs::msg::ModeSwitchPoint::AIR_TO_GROUND;
      pt.flight_altitude = a.z;
      pt.estimated_energy_cost = energy_.landing(a.z).e_switch;
      pt.pair_id = pair_id;
      plan.switch_points.push_back(pt);

      // 이 비행 구간의 수평 이동 에너지도 합산.
      //
      // 구간을 통째로 airMoveHorizontal(dist, 고도) 로 다시 계산하지
      // 않는다. 두 번째 인자는 '고도'가 아니라 '지형 상단으로부터의 여유'라
      // 값의 의미가 다르고, 그러면 ground effect 보정이 엉뚱하게 적용된다.
      // 대신 아래 AIR->AIR 분기에서 실제 구간 비용을 누적해 둔 값을 쓴다.
      total_flight_energy += pt.estimated_energy_cost;
      total_flight_energy += seg_flight_energy;

      ++pair_id;
      in_flight = false;

    } else if (a.mode == AIR && b.mode == AIR) {
      CostAccumulator seg;
      if (segmentCost(a, b, seg)) {seg_flight_energy += seg.e_air_horiz;}
    }
  }

  if (in_flight) {
    RCLCPP_WARN(
      logger_, "경로가 비행 상태로 끝난다 — 착륙 지점이 없다. pair_id %u 미완결",
      pair_id);
  }

  plan.total_flight_energy = total_flight_energy;
  return plan;
}


// ---------------------------------------------------------------------------
// createPlan
// ---------------------------------------------------------------------------
nav_msgs::msg::Path HybridAStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  std_msgs::msg::Header header;
  if (auto node = node_.lock()) {
    header.stamp = node->now();
  }
  header.frame_id = global_frame_;

  nav_msgs::msg::Path empty;
  empty.header = header;

  // 비행 구간에는 지난 경로를 그대로 (hold_during_flight_ 주석)
  if (flight_watcher_ && flight_watcher_->holding() && !last_path_.poses.empty()) {
    if (!holding_logged_) {
      RCLCPP_INFO(
        logger_, "비행 구간 (%s) — 새로 계획하지 않고 지난 경로(%zu 점)를 돌려준다",
        flight_watcher_->state().c_str(), last_path_.poses.size());
      holding_logged_ = true;
    }
    nav_msgs::msg::Path held = last_path_;
    held.header.stamp = header.stamp;
    return held;
  }
  holding_logged_ = false;

  // costmap 은 다른 스레드가 갱신하므로 탐색 동안 잠근다
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

  State s_start, s_goal;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y,
    s_start.mx, s_start.my))
  {
    RCLCPP_WARN(logger_, "시작점이 costmap 밖이다");
    return empty;
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y,
    s_goal.mx, s_goal.my))
  {
    RCLCPP_WARN(logger_, "목표점이 costmap 밖이다");
    return empty;
  }
  s_start.mode = GROUND;
  s_goal.mode = GROUND;

  // 로봇이 벽에 붙어 있어도 빠져나갈 수 있게 출발점 주변의 INSCRIBED 를 연다
  // (LayerTerrainSource::relaxInscribedAround 주석 참고).
  const double res = costmap_->getResolution();
  const auto relax_cells = static_cast<unsigned int>(std::ceil(start_relax_radius_ / res));
  if (layer_terrain_) {
    layer_terrain_->relaxInscribedAround(s_start.mx, s_start.my, relax_cells);
  }
  // 경로 여유도 같은 반경에서 풀고, 지금 지형으로 거리 지도를 다시 만든다.
  // (master 잠금 안이라 계획 도중에 지형이 바뀌지 않는다)
  spec_->relaxClearanceAround(s_start.mx, s_start.my, relax_cells);
  spec_->updateClearance();
  // 비행 고도 후보도 지금 지형으로 (updateAirLevels 주석 참고)
  spec_->updateAirLevels();

  if (!spec_->groundOk(s_start.mx, s_start.my)) {
    RCLCPP_WARN(
      logger_, "시작점 (%.2f, %.2f) 이 로버가 설 수 없는 셀이다 (master cost %d, 높이 %.2f m)",
      start.pose.position.x, start.pose.position.y,
      static_cast<int>(costmap_->getCost(s_start.mx, s_start.my)),
      spec_->terrain(s_start.mx, s_start.my));
    return empty;
  }
  if (!spec_->groundOk(s_goal.mx, s_goal.my)) {
    // Nav2 순정 플래너의 tolerance 처럼, 가까운 갈 수 있는 칸을 대신 목표로 쓴다.
    // 목표 칸이 표시용 원판·센서 잡음으로 막혀도 계획이 통째로 실패하지 않게.
    const int goal_cost = costmap_->getCost(s_goal.mx, s_goal.my);
    const double goal_h = spec_->terrain(s_goal.mx, s_goal.my);
    unsigned int gx = 0, gy = 0;
    if (!spec_->nearestGroundCell(
        s_goal.mx, s_goal.my, static_cast<unsigned int>(goal_tolerance_ / res), gx, gy))
    {
      RCLCPP_WARN(
        logger_, "목표점 (%.2f, %.2f) 이 로버가 설 수 없는 셀이고 %.2f m 안에 대신 쓸 칸도 없다 "
        "(master cost %d, 높이 %.2f m)",
        goal.pose.position.x, goal.pose.position.y, goal_tolerance_, goal_cost, goal_h);
      return empty;
    }
    double wx = 0.0, wy = 0.0;
    costmap_->mapToWorld(gx, gy, wx, wy);
    RCLCPP_INFO(
      logger_, "목표 칸이 막혀 있어 (%.2f, %.2f) 로 옮긴다 (master cost %d, 높이 %.2f m)",
      wx, wy, goal_cost, goal_h);
    s_goal.mx = gx;
    s_goal.my = gy;
  }

  const auto t0 = steady_clock::now();
  // 장애물을 아는 하한 지도 (ProblemSpec::buildHeuristicMap 주석, P-B11).
  // 목표 칸이 정해진 뒤에 만든다.
  if (heuristic_map_) {
    const auto th = steady_clock::now();
    spec_->buildHeuristicMap(s_goal);
    heuristic_map_ms_ = duration_cast<duration<double>>(steady_clock::now() - th).count() * 1e3;
  } else {
    spec_->clearHeuristicMap();
    heuristic_map_ms_ = 0.0;
  }
  const SearchResult r = search(s_start, s_goal, cancel_checker);

  if (!r.found) {
    if (r.canceled) {
      // BT 가 새 계획을 위해 지금 것을 버린 것이다. '해 없음' 으로 찍으면 원인을 잘못 읽는다
      // (2026-11-26: 취소를 '해 없음' 으로 보고 '이륙 조건도 안 맞았다' 고 잘못 판단했다).
      RCLCPP_INFO(logger_, "경로계획 취소 (%zu 노드 확장 후)", r.n_expanded);
    } else {
      RCLCPP_WARN(
        logger_, "경로를 찾지 못했다 (%s, %zu 노드 확장, 고도 후보 %s)",
        r.timed_out ? "타임아웃" : "해 없음", r.n_expanded,
        levelsText(spec_->airLevels()).c_str());
      if (!r.timed_out) {dumpFailure(s_start, s_goal, r);}
    }
    return empty;
  }

  std::vector<Waypoint> wps;
  double final_cost = 0.0;
  CostAccumulator final_acc;
  finalizePath(r, wps, final_cost, final_acc);

  // 내보낼 경로 — 앞부분을 로봇의 지금 위치에서 자른다 (robotStartIndex 주석)
  nav_msgs::msg::Path out_path = toPathMsg(wps, header);
  size_t trimmed = 0;
  double lag_m = 0.0;
  geometry_msgs::msg::PoseStamped now_pose;
  if (costmap_ros_ && costmap_ros_->getRobotPose(now_pose) && !out_path.poses.empty()) {
    const double rx = now_pose.pose.position.x, ry = now_pose.pose.position.y;
    const auto & s0 = out_path.poses.front().pose.position;
    lag_m = std::hypot(s0.x - rx, s0.y - ry);
    trimmed = robotStartIndex(out_path, rx, ry);
    if (trimmed > 0 && trimmed + 1 < out_path.poses.size()) {
      out_path.poses.erase(
        out_path.poses.begin(), out_path.poses.begin() + static_cast<std::ptrdiff_t>(trimmed));
    } else {
      trimmed = 0;
    }
  }

  const double elapsed =
    duration_cast<duration<double>>(steady_clock::now() - t0).count();

  RCLCPP_INFO(
    logger_,
    "경로 생성: C=%.4f (E=%.3fWh T=%.1fs 전환=%d 여유비용=%.3f) | %zu 노드 확장, %zu 점, %.3fs | "
    "고도 후보 %s | 시작 뒤처짐 %.2f m, 앞 %zu 점 잘라냄 | "
    "지상 %.2f m (%.3fWh) 비행 %.2f m (%.3fWh) 수직 %.2f m 전환에너지 %.3fWh 턱 %d 회 (%.4fWh) | "
    "하한 지도 %s · 격자 C %.4f",
    final_cost, final_acc.eTotal(), final_acc.time_s, final_acc.nSwitches(),
    final_acc.clearance_penalty,
    r.n_expanded, wps.size(), elapsed, levelsText(spec_->airLevels()).c_str(), lag_m, trimmed,
    final_acc.dist_ground, final_acc.e_ground, final_acc.dist_air, final_acc.eAir(),
    final_acc.dist_vert, final_acc.e_switch, final_acc.n_step, final_acc.e_step,
    heuristic_map_ ? (std::to_string(static_cast<int>(heuristic_map_ms_ + 0.5)) + " ms (칸 판정 " +
    std::to_string(static_cast<int>(spec_->heuristicCellsMs() + 0.5)) + " ms" +
    (spec_->heuristicReused() ? ", 재사용)" : ")")).c_str() : "끔",
    r.cost);

  // 탐색은 timeout 안에 끝나도 후처리가 늦으면 전체가 제약을 넘는다.
  // 조용히 넘어가면 실시간성 위반을 놓치므로 경고를 남긴다.
  if (elapsed > timeout_s_) {
    RCLCPP_WARN(
      logger_,
      "전체 소요 %.2fs 가 timeout %.2fs 를 초과했다 "
      "(탐색 %zu 노드). 스무딩 비용을 확인할 것.",
      elapsed, timeout_s_, r.n_expanded);
  }

  if (publish_switch_plan_ && switch_plan_pub_ && switch_plan_pub_->is_activated()) {
    switch_plan_pub_->publish(buildSwitchPlan(wps, header));
  }

  // 목표가 바뀐 첫 계획에서만 대안을 잰다 (2 Hz 재계획마다 하면 계획 시간이 두 배다).
  const double gx = goal.pose.position.x, gy = goal.pose.position.y;
  // 주행·비행을 둘 다 할 수 있는 modal 에서만 — 한쪽뿐이면 '반대 종류' 가 없다.
  if (log_alternative_ && spec_->allowFly() && spec_->allowDrive() &&
    (!have_alt_goal_ || std::hypot(gx - alt_goal_x_, gy - alt_goal_y_) > 0.10))
  {
    const bool flies = std::any_of(
      wps.begin(), wps.end(), [](const Waypoint & w) {return w.mode == AIR;});
    if (logAlternative(s_start, s_goal, flies, final_cost, final_acc, cancel_checker)) {
      have_alt_goal_ = true;
      alt_goal_x_ = gx;
      alt_goal_y_ = gy;
    }
  }

  last_path_ = out_path;
  return last_path_;
}


void HybridAStarPlanner::finalizePath(
  const SearchResult & r, std::vector<Waypoint> & wps,
  double & cost, CostAccumulator & acc) const
{
  wps = toWaypoints(r.path);
  cost = r.cost;
  // 로그의 E·T 는 실제로 내보내는 경로의 값이어야 한다. 예전에는 C 만 스무딩 후
  // 값이고 E·T 는 스무딩 전 격자 경로 값이라 서로 맞지 않았다 (2026-11-20 확인:
  // C=5.4224 인데 같은 줄의 E·T 로 계산하면 5.852).
  acc = r.acc;
  if (!smooth_path_) {return;}

  const std::vector<Waypoint> sm = smooth(wps);
  // 스무딩 결과가 실제로 더 싼지 확인하고 채택 (최악의 경우 원본 유지)
  CostAccumulator seg;
  CostAccumulator total;
  for (size_t i = 0; i + 1 < sm.size(); ++i) {
    if (!segmentCost(sm[i], sm[i + 1], seg)) {return;}
    total += seg;
  }
  if (energy_.cost(total) <= r.cost) {
    wps = sm;
    cost = energy_.cost(total);
    acc = total;
  }
}


bool HybridAStarPlanner::logAlternative(
  const State & start, const State & goal, bool chosen_flies,
  double chosen_cost, const CostAccumulator & chosen_acc,
  const std::function<bool()> & cancel_checker) const
{
  // 고른 것과 반대 종류를 찾는다 — 비행을 골랐으면 지상만, 지상을 골랐으면 비행 포함.
  const SearchMode mode = chosen_flies ? SearchMode::GroundOnly : SearchMode::RequireFlight;
  const char * alt_name = chosen_flies ? "지상만" : "장애물 위 비행";
  const char * chosen_name = chosen_flies ? "비행 포함" : "지상만";

  const auto t0 = steady_clock::now();
  const SearchResult a = search(start, goal, cancel_checker, mode, alternative_timeout_);
  const double dt = duration_cast<duration<double>>(steady_clock::now() - t0).count();

  if (a.canceled) {return false;}
  if (!a.found) {
    RCLCPP_INFO(
      logger_, "대안 비교: 고른 것 = %s C=%.4f | 대안(%s) 없음 (%s, %zu 노드, %.2fs)",
      chosen_name, chosen_cost, alt_name,
      a.timed_out ? "타임아웃" : "해 없음", a.n_expanded, dt);
    return true;
  }
  std::vector<Waypoint> wps;
  double cost = 0.0;
  CostAccumulator acc;
  finalizePath(a, wps, cost, acc);
  RCLCPP_INFO(
    logger_,
    "대안 비교: 고른 것 = %s C=%.4f (E=%.3fWh T=%.1fs 전환=%d 여유비용=%.3f) | "
    "대안(%s) C=%.4f (E=%.3fWh T=%.1fs 전환=%d 여유비용=%.3f) | 대안이 C %+.4f (%+.1f%%) | %.2fs",
    chosen_name, chosen_cost, chosen_acc.eTotal(), chosen_acc.time_s, chosen_acc.nSwitches(),
    chosen_acc.clearance_penalty,
    alt_name, cost, acc.eTotal(), acc.time_s, acc.nSwitches(), acc.clearance_penalty,
    cost - chosen_cost, chosen_cost > 0.0 ? 100.0 * (cost - chosen_cost) / chosen_cost : 0.0, dt);
  return true;
}

}  // namespace drobot_hybrid_planner

PLUGINLIB_EXPORT_CLASS(
  drobot_hybrid_planner::HybridAStarPlanner, nav2_core::GlobalPlanner)
