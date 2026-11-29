// Copyright 2026 leo11dk
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

// 2.5D Elevation Costmap Layer
//
// RGB-D 포인트클라우드로 셀별 지형 높이를 누적하고, traversability를 판정해
// Nav2 costmap의 cost 값으로 변환한다.
//
// 4단계 분류 (elevation_params.yaml)
//     Free              h <= rover_traversable_max        cost 0
//     Rover-traversable 주행 가능하지만 비용 증가          cost 100
//     Fly-over          h <= fly_over_max, 비행 필요       cost 200
//     Impassable        천장까지 막힘 또는 판정 불가        cost 254 (LETHAL)
//
// traversability 판정 지표 3개
//     1. 경사도   — 국부 평면 피팅의 법선 각도
//     2. 거칠기   — 국부 영역 고도 표준편차
//     3. 단차     — 인접 셀 간 고도 차이
//
// ---------------------------------------------------------------------------
// 이 레이어와 플래너의 연결
//
// Nav2 Costmap2D 는 셀당 0~255 cost 만 저장하므로 '높이' 자체는 전달되지 않는다.
// HybridAStarPlanner 는 cost 값에서 등급을 역추론해 대표 높이를 쓴다
// (drobot_hybrid_planner/state_space.hpp 의 CostmapTerrainSource 참고).
//
// 정밀 높이가 필요해지면 이 레이어가 높이맵을 별도 토픽으로 퍼블리시하고
// 플래너가 구독하도록 바꾸면 된다. publish_elevation_grid 파라미터로
// 디버그용 퍼블리시를 켤 수 있게 해 두었다.
// ---------------------------------------------------------------------------

#ifndef DROBOT_COSTMAP_2_5D__ELEVATION_LAYER_HPP_
#define DROBOT_COSTMAP_2_5D__ELEVATION_LAYER_HPP_

#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace drobot_costmap_2_5d
{

/// 셀 하나의 높이 통계.
/// 개별 포인트를 다 들고 있으면 메모리가 폭증하므로,
/// 표준편차 계산에 필요한 최소 통계량만 온라인으로 누적한다.
struct ElevationCell
{
  float min_z = 0.0f;
  float max_z = 0.0f;
  float sum_z = 0.0f;
  float sum_z2 = 0.0f;   ///< 제곱합 — 분산을 한 번에 구하기 위함
  uint32_t count = 0;
  bool observed = false;

  /// 카메라(점군)가 이 칸의 높이를 실제로 '측정'했는가.
  /// 아래 통계(min_z/max_z/...)는 카메라 관측만으로 채워진다.
  bool has_cloud = false;

  /// 2D LiDAR 가 이 칸에서 반사를 받았는가 (높이는 모름).
  /// LiDAR 는 수평 평면 한 장만 훑으므로 "스캔 높이에 뭔가 있다"는 사실만 준다.
  /// 32cm 말뚝인지 3m 벽인지 구분할 수 없다 — 그래서 높이 통계에는 넣지 않고
  /// 이 플래그로만 남긴다.
  bool hit_by_scan = false;

  /// 높이가 prior map(정답 지도)에서 왔는가. 카메라 추정이 아니므로 '시야에서 잘려 낮게 쟀을'
  /// 걱정이 없다 (heightMayBeTruncated).
  bool from_prior = false;

  /// 카메라가 이 칸에서 볼 수 있었던 가장 높은 높이 (m, 전역 z) — 관측마다 최대값.
  /// 점마다 '같은 깊이 · 같은 이미지 열에서 화면 위쪽 끝' 의 높이를 잰다 (fovTopZ).
  /// 잰 높이가 이보다 충분히 낮으면 물체 윗면이 시야 안에 있었다는 뜻이다.
  float fov_top = -1.0e9f;

  void add(float z)
  {
    if (!observed) {
      min_z = max_z = z;
      observed = true;
    } else {
      if (z < min_z) {min_z = z;}
      if (z > max_z) {max_z = z;}
    }
    sum_z += z;
    sum_z2 += z * z;
    ++count;
  }

  float mean() const {return count ? sum_z / static_cast<float>(count) : 0.0f;}

  /// 표본 표준편차. 관측이 2개 미만이면 0.
  float stddev() const
  {
    if (count < 2) {return 0.0f;}
    const float n = static_cast<float>(count);
    const float var = (sum_z2 - sum_z * sum_z / n) / (n - 1.0f);
    return var > 0.0f ? std::sqrt(var) : 0.0f;
  }

  void clear() {*this = ElevationCell{};}
};


/// 관절들이 기준 자세에서 가장 많이 벗어난 정도 (rad). 하나라도 msg 에 없으면 음수.
///
/// ElevationLayer 가 '팔이 로버 자세인가' 를 판단하는 데 쓴다 (rover_pose.* 파라미터).
/// names/positions 는 sensor_msgs/JointState 그대로, want_* 는 기준 관절과 각도.
/// 카메라가 잰 높이 h 가 수직 시야 위쪽에서 잘린 과소추정일 수 있나 — 그렇다면 그 칸을
/// flyover 로 내리지 않고 LETHAL 로 둔다 (ElevationLayer::classify).
///
/// 가까운 큰 물체는 윗부분이 화면 밖으로 나가 실제보다 낮게 재진다. 그래서 LiDAR 가 단단한
/// 반사를 준 칸(hit_by_scan)에서 h 가 confident_max 를 넘으면 벽일 수 있다고 봤다.
/// 2026-11-29 hard_corridor: 이 규칙이 0.75 m 상자의 앞면 칸(LiDAR 는 늘 앞면만 맞는다)을
/// 문 폭 전체에 걸쳐 254 로 만들어, 비행으로도 못 넘는 벽 한 줄이 생겼다. 그 칸의 높이는
/// prior map 의 정답이었고, 카메라로도 1.2 m 밖에서 윗면이 화면 안(~0.95 m 까지)에 있었다.
/// 그래서 다음 경우에는 잘렸다고 보지 않는다:
///   - 높이가 prior map 에서 왔다 (from_prior)
///   - 잰 높이가 시야 위쪽 끝(fov_top)보다 margin 이상 낮다 — 윗면을 본 것이다
/// 3 m 벽은 늘 시야 끝에 닿으므로 지금처럼 LETHAL 로 남는다.
bool heightMayBeTruncated(
  double h, bool hit_by_scan, bool from_prior, double fov_top,
  double confident_max, double margin);

/// 카메라 점 (sx, sy, sz)(센서 프레임: x 전방 · y 왼쪽 · z 위, gz rgbd 점군)과 같은 깊이 ·
/// 같은 이미지 열에서 화면 위쪽 끝에 있는 점의 전역 z. r2* 는 센서→전역 회전행렬의 셋째 행,
/// tz 는 센서 원점의 전역 z, tan_half_vfov 는 수직 시야 반각의 tan.
double fovTopZ(
  double r20, double r21, double r22, double tz,
  double sx, double sy, double tan_half_vfov);

double maxJointDeviation(
  const std::vector<std::string> & names, const std::vector<double> & positions,
  const std::vector<std::string> & want_names, const std::vector<double> & want_positions);


class ElevationLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  ElevationLayer() = default;
  ~ElevationLayer() override = default;

  // ---- nav2_costmap_2d::Layer 인터페이스 -----------------------------
  void onInitialize() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override;
  void onFootprintChanged() override;
  bool isClearable() override {return true;}

  void matchSize() override;

  /// rolling window 지원: 창의 원점이 로봇을 따라 이동하면, 자체 높이 격자
  /// cells_ 를 베이스가 costmap_ 를 옮기는 것과 똑같은 규칙으로 재매핑한다.
  /// 이게 없으면 로컬(rolling) costmap 에서 로봇이 전진할 때 높이가 이전
  /// 좌표에 남아, 빈 바닥이 장애물(보라색 덩어리)로 번진다.
  void updateOrigin(double new_origin_x, double new_origin_y) override;

  /// 카메라가 잰 높이를 out 에 복사한다 — 1 값 = unit_m 미터 (0 ~ kHeightCodeMax).
  /// 높이를 모르는 칸(카메라가 재지 않은 칸, LiDAR 만 본 칸)은 NO_INFORMATION(255).
  /// 높이는 classify() 와 같은 값(칸의 최댓값)이다. 격자 크기가 다르면 false.
  ///
  /// ElevationHeightLayer 가 부른다. 플래너가 비행 고도를 등급의 대표값(0.60 m)이
  /// 아니라 실제 높이로 정하게 하려는 것이다 (COST_HEIGHT_CONTRACT.md 4 절).
  bool copyHeightsTo(nav2_costmap_2d::Costmap2D & out, double unit_m);

  /// copyHeightsTo 가 쓰는 최대 값. 1 cm 단위면 2.50 m — 천장보다 높은 것은 어차피 254 다.
  static constexpr unsigned char kHeightCodeMax = 250;

private:
  // ---- 콜백 ----------------------------------------------------------
  void pointCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void laserScanCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void jointStateCallback(sensor_msgs::msg::JointState::ConstSharedPtr msg);

  /// 센서 프레임의 점을 costmap 전역 프레임으로 옮기는 변환을 얻는다.
  /// Layer 기반 클래스가 tf_ 버퍼를 제공하므로 그걸 쓴다.
  /// 실패하면 false — 조용히 틀린 맵을 만드는 것보다 버리는 게 낫다.
  bool lookupToGlobal(
    const std::string & source_frame, const rclcpp::Time & stamp,
    geometry_msgs::msg::TransformStamped & out) const;

  // ---- 분류 ----------------------------------------------------------
  /// 셀의 높이와 국부 지형 특성으로 cost 를 정한다.
  unsigned char classify(unsigned int mx, unsigned int my) const;

  /// 국부 경사도 (도). 3x3 이웃에 최소자승 평면을 피팅해 법선 각도를 구한다.
  double localSlopeDeg(unsigned int mx, unsigned int my) const;

  /// 인접 셀과의 최대 고도차 (m)
  double maxStepHeight(unsigned int mx, unsigned int my) const;

  /// 디버그용 높이맵 퍼블리시
  void publishElevationGrid();

  /// 정답 높이맵을 파일에서 읽어 cells_ 에 미리 심는다 (prior_map 파라미터).
  ///
  /// 왜 필요한가: 센서는 표면만 본다. 2D LiDAR 는 장애물 앞면에 막혀 내부를
  /// 못 보고, 전방 카메라도 낮은 박스 윗면을 비스듬히 스쳐 거의 못 본다.
  /// 그런데 global_costmap 이 track_unknown_space: false 라 미관측이
  /// 자유공간이 되어, 플래너가 장애물 내부를 관통하는 경로를 냈다.
  ///   실측 (2026-10-05): 높이 관측률 4.8%, nogap 월드에서 박스 영역의
  ///   100% 가 미관측 -> 지상 경로가 늘 존재 -> 비행이 선택되지 않음.
  ///
  /// 높이를 심으면 classify() 가 평소대로 돌아 내부까지 등급이 매겨진다.
  /// 센서는 그 위에 덧씌우므로 동적 장애물 대응은 그대로다.
  /// 실패해도 경고만 남기고 계속한다 — 맵이 없는 월드가 정상이기 때문이다.
  void loadPriorMap(const std::string & path);

  size_t cellIndex(unsigned int mx, unsigned int my) const
  {
    return static_cast<size_t>(my) * size_x_ + mx;
  }

  // ---- 상태 ----------------------------------------------------------
  std::vector<ElevationCell> cells_;
  unsigned int size_x_ = 0;
  unsigned int size_y_ = 0;

  // 갱신 영역 추적 (updateBounds 에 넘길 범위)
  double dirty_min_x_ = 0.0;
  double dirty_min_y_ = 0.0;
  double dirty_max_x_ = 0.0;
  double dirty_max_y_ = 0.0;
  bool has_dirty_ = false;

  // ---- 파라미터 ------------------------------------------------------
  // 높이 임계값
  double rover_traversable_max_ = 0.15;
  double fly_over_max_ = 2.0;
  double ceiling_height_ = 2.5;

  /// LiDAR 도 함께 맞은 칸을 flyover(넘어갈 수 있음)로 내릴 때 요구하는 상한.
  /// 전방 카메라는 가까운 큰 물체의 윗부분이 수직 FOV 를 벗어나 실제보다 낮게
  /// 측정된다. LiDAR 가 "여기 단단한 게 있다"고 말하는데 카메라 측정치가
  /// 이 값보다 높으면 과소추정일 수 있으므로 flyover 로 내리지 않는다.
  /// (진짜 넘을 수 있는 낮은 장애물은 이 값 아래라 영향이 없다.)
  double confident_flyover_max_ = 0.6;
  /// 카메라 수직 시야 반각의 tan. 0 이면 fov_top 을 기록하지 않는다 (예전 규칙 그대로).
  double tan_half_vfov_ = 0.0;
  /// 잰 높이가 시야 위쪽 끝보다 이만큼은 낮아야 윗면을 봤다고 믿는다 (m).
  double fov_top_margin_ = 0.10;

  // traversability
  double max_slope_deg_ = 15.0;
  double max_roughness_ = 0.03;
  double max_step_height_ = 0.05;

  // cost 값
  unsigned char cost_free_ = 0;
  unsigned char cost_rover_ = 100;
  unsigned char cost_flyover_ = 200;
  unsigned char cost_impassable_ = 254;

  // 로봇 형상 (Impassable 판정용)
  /// 비행 중 로봇 몸체 높이 (플래너 energy_model.robot.height 와 같은 값)
  double robot_height_ = 0.25;
  /// 장애물 윗면과 로봇 바닥 사이 최소 여유 (플래너 energy_model.min_flight_clearance)
  double min_flight_clearance_ = 0.2;
  double ceiling_clearance_ = 0.5;

  // 센서
  std::string depth_topic_ = "/camera/depth/points";
  std::string scan_topic_ = "/scan";
  bool use_pointcloud_ = true;
  bool use_laserscan_ = true;
  double min_obstacle_height_ = -0.5;   ///< 이보다 낮은 점은 무시 (노이즈)
  double max_obstacle_height_ = 3.0;    ///< 이보다 높은 점은 무시 (천장)
  double max_sensor_range_ = 4.0;       ///< D435i depth 유효 범위

  // 로버 자세일 때만 카메라 높이를 넣는다 (rover_pose.*). 2026-11-26
  //   드론 자세에서는 바퀴가 25 cm 접혀 몸체가 바닥에 내려앉는다 (base_footprint
  //   −0.105 m). TF 는 몸체가 정상 높이라고 보므로 카메라가 바닥을 +10 cm 로 재고,
  //   예전에 0 으로 잰 칸과의 경계가 '10 cm 턱' — 가짜 장애물이 된다. 착륙 뒤 로버
  //   변신이 덜 끝나도 같다. 그래서 팔이 로버 자세(오차 <= tolerance)일 때만 넣는다.
  //   joints 가 비어 있으면 이 검사를 하지 않는다.
  std::vector<std::string> rover_joints_;
  std::vector<double> rover_positions_;
  double rover_tolerance_ = 0.1;
  std::string joint_states_topic_ = "/joint_states";
  /// 아직 JointState 를 못 받았으면 true (검사 대상 관절이 없다고 막지 않는다)
  std::atomic<bool> rover_pose_ok_{true};
  bool rover_pose_known_ = false;

  /// 정답 높이맵 파일 경로. 비어 있으면 쓰지 않는다 (센서만으로 동작).
  std::string prior_map_;

  // 동작
  bool enabled_param_ = true;
  bool publish_elevation_ = false;
  bool clear_on_reset_ = true;

  // ---- ROS ------------------------------------------------------------
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr elevation_pub_;

  std::string global_frame_;
  rclcpp::Logger logger_{rclcpp::get_logger("ElevationLayer")};
  rclcpp::Clock::SharedPtr clock_;
  std::mutex data_mutex_;
};

}  // namespace drobot_costmap_2_5d

#endif  // DROBOT_COSTMAP_2_5D__ELEVATION_LAYER_HPP_
