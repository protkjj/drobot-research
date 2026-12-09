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
//     1. 경사도   — 국부 평면 피팅의 법선 각도 (짧은 턱은 경사로 보지 않는다 — slopeBlocks)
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
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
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

/// 센서 원점에서 range 안의 점인가 (센서 프레임 좌표). range <= 0 이면 제한 없음.
///
/// max_sensor_range 는 'D435i depth 유효 범위' 로 적혀 있었는데 LiDAR 에만 걸리고 카메라 점에는
/// 걸리지 않았다. 2026-12-01 scn_tall · scn_detour (전역 센서 켬, 반복 20 회): 출발 자리에서 6~9 m
/// 떨어진 바닥이 등급 200 점으로 흩어져 찍히고, 그 둘레의 경로 여유 · inflation 이 1.2 m 통로를
/// 닫아 로버 only 가 10 회 중 2 회 '해 없음' 으로 중단됐다
/// (본실험 결과.md 9-3: 3 m 안은 바닥 오차 0,
/// 5~9 m 는 4~6 cm). 먼 바닥일수록 작은 몸체 흔들림이 크게 부풀어
/// 단차 한계(0.05 m)를 넘는다.
inline bool withinSensorRange(double sx, double sy, double sz, double range)
{
  return range <= 0.0 || sx * sx + sy * sy + sz * sz <= range * range;
}

/// 카메라 점 (sx, sy, sz)(센서 프레임: x 전방 · y 왼쪽 · z 위, gz rgbd 점군)과 같은 깊이 ·
/// 같은 이미지 열에서 화면 위쪽 끝에 있는 점의 전역 z. r2* 는 센서→전역 회전행렬의 셋째 행,
/// tz 는 센서 원점의 전역 z, tan_half_vfov 는 수직 시야 반각의 tan.
double fovTopZ(
  double r20, double r21, double r22, double tz,
  double sx, double sy, double tan_half_vfov);

double maxJointDeviation(
  const std::vector<std::string> & names, const std::vector<double> & positions,
  const std::vector<std::string> & want_names, const std::vector<double> & want_positions);

/// 몸체 자세(쿼터니언)가 수평에서 기울어진 각 (rad) — 몸체 z 축과 수직축 사이의 각. 요와 무관하다.
double tiltFromQuaternion(double x, double y, double z, double w);

/// 몸체 기울기 기록 — 센서 한 장을 찍은 시각 둘레에 몸체가 기울어 있었는지 본다 (level_gate.*).
///
/// 2026-11-30: 2 cm 문턱을 넘는 1.6 s 동안 몸체가 ±4.9° 기울었다 (앞바퀴가 올라설 때
/// 들리고, 뒷바퀴가 올라설 때 숙인다). TF 의 odom -> base_footprint 는 EKF two_d_mode 라
/// 기울기가 없어서, 그동안의 카메라 점은 앞쪽 바닥을 -0.19 ~ +0.17 m 로 옮겨 놓았다.
/// 높이 통계는 지우지 않고 쌓으므로 그 칸들이 '거칠다(표준편차 > 0.03 m)' 또는
/// '높다(최대 > 0.15 m)' 로 막혔고, 카메라가 다시 볼 수 없는 가까운 칸(0.83 m 안)은 막힌 채
/// 남았다 — 지역 지도에서 로봇이 턱을 넘자마자 30 s 씩 섰다.
/// 그래서 기울어 있는 동안의 센서 점은 넣지 않는다 (그동안 지도는 직전 그대로다).
class TiltHistory
{
public:
  /// 표본 하나 (t 는 측정 시각 s). 시각이 1 s 넘게 거꾸로 가면(시뮬 재시작) 지우고 새로 시작한다.
  void add(double t, double tilt_rad);
  /// [t - window, t + window] 안에서 가장 큰 기울기 (rad). 그 구간에 표본이 없으면 음수.
  double maxAround(double t, double window) const;
  size_t size() const {return samples_.size();}

  /// 이보다 오래된 표본은 버린다 (s). 센서 한 장이 늦게 와도 그 시각의 기울기가 남아 있을 만큼.
  static constexpr double kKeepSec = 5.0;

private:
  std::deque<std::pair<double, double>> samples_;   ///< (시각, 기울기) — 시각 오름차순
};

/// 몸체 높이 기록 — 센서 한 장을 찍은 시각에 몸체가 바닥(z = 0)보다
/// 얼마나 높이 있었는지 (level_gate.height_from_odom).
///
/// 2026-12-07: TF 의 odom -> base_footprint 는 EKF two_d_mode 라 높이도 늘 0 이다.
/// 10 cm 단 위에 선 로봇의 카메라 점은 모두 10 cm 낮게 옮겨졌고, 아래에서 0.10 m 로
/// 재 둔 단 윗면 칸에 0.00 m 가 섞여 거칠기 5 cm (> 3 cm) 로 막혔다 — 단 위에서 38 s
/// 섰다가 복구(지도 비움 · 후진)로 빠져나갔다. 거친 바닥(블록 위 1.6 cm)에서는 앞쪽
/// 바닥이 '평탄하지 않음' 으로 남아 끝내 못 빠져나갔다 (scn_ramp_cliff · scn_rough_mild).
/// 기울기는 TiltHistory 가 막으므로, 여기서는 수평인 몸체의 높이만 보탠다.
class HeightHistory
{
public:
  /// 표본 하나 (t 는 측정 시각 s). 시각이 1 s 넘게 거꾸로 가면(시뮬 재시작) 지우고 새로 시작한다.
  void add(double t, double z);
  /// t 에 가장 가까운 표본의 높이. 그 표본이 max_gap 보다 멀면(또는 기록이 없으면) false.
  bool nearest(double t, double max_gap, double * z) const;
  size_t size() const {return samples_.size();}

  static constexpr double kKeepSec = 5.0;

private:
  std::deque<std::pair<double, double>> samples_;   ///< (시각, 높이) — 시각 오름차순
};

/// 경사 규칙이 이 칸을 막는가 (ElevationLayer::classify).
///   slope_deg — 3x3 이웃에 맞춘 평면의 경사
///   rise      — step_span 반경 안(주행 가능 높이 칸끼리)의 높이 차. 음수면 재지 않았다 (예전 규칙)
///
/// 3x3 평면은 수직 턱도 경사로 읽는다 — 높이 h 인 턱 옆 칸의 경사는 atan(h / (2 * 해상도)) 이라
/// 5 cm 격자에서 2.7 cm 턱이 벌써 15° 다. 단차 한계(max_step_height 0.05 m)까지는 넘는다고 해 놓고
/// 실제로는 2.7 cm 부터 막고 있었다 (documents/REQUIREMENTS_TRACE.md F-1).
/// 그래서 둘레 step_span 안에서 max_step 이하만 오르는 곳은 '경사' 가 아니라 '턱' 으로 본다 —
/// 턱은 단차 규칙이 따로 막는다. 한계보다 가파른 경사가 step_span 넘게 이어지면
/// (2 * step_span * tan(max_slope) > max_step 일 때) 오름이 max_step 을 넘으므로 예전처럼 막힌다.
bool slopeBlocks(double slope_deg, double rise, double max_slope_deg, double max_step);

/// 높이 비교의 여유 (m). 높이는 float 로 쌓아서 0.05 m 턱의 높이 차가 0.05000000075 로 나온다 —
/// 이 여유가 없으면 '한계 이하' 인 턱이 한계와 같을 때만 막힌다.
constexpr double kStepEps = 1e-4;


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
  void imuCallback(sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void tiltOdomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg);

  /// 그 시각 둘레에 몸체가 기울어 있었나 (level_gate). 기록이 없으면 false — 막지 않는다.
  /// worst_deg 가 있으면 그 구간의 최대 기울기(도)를 넣는다.
  bool tiltedAt(const rclcpp::Time & stamp, double * worst_deg = nullptr) const;
  /// stamp 에 몸체가 TF 보다 얼마나 높이 있었는가 (m) — /odom 높이 - TF 높이.
  /// 모르면 0 (HeightHistory 주석)
  double baseHeightOffset(const rclcpp::Time & stamp) const;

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

  /// 둘레 step_span 칸 안의 높이 차 (m) — 주행 가능 높이(<= rover_traversable_max) 칸들의
  /// 평균 높이의 최대 - 최소
  double localRise(unsigned int mx, unsigned int my) const;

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
  /// 이 반경(m) 안에서 max_step_height 이하만 오르면 경사 규칙을 적용하지 않는다 (slopeBlocks).
  /// 바퀴 축간 거리쯤 — 그 안에 다른 단이 있으면 몸체가 턱 하나보다 더 기운다. 0 이면 끔.
  double step_span_ = 0.0;
  int step_span_cells_ = 0;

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

  // 몸체가 수평일 때만 센서 점을 넣는다 (level_gate.*, TiltHistory). 2026-11-30
  //   기울기는 자세가 실린 토픽에서 읽는다 — IMU(imu_topic) 나 오도메트리(odom_topic).
  //   시뮬의 /odom 은 Gazebo 가 낸 실제 자세라 기울기가 들어 있고 (OdometryPublisher dimensions 3),
  //   scn_* 월드에는 IMU 시스템이 없어 /imu 가 나오지 않는다. 실물에서는 IMU 자세를 넣는다.
  //   둘 다 비어 있으면 이 검사를 하지 않는다. 기록이 아직 없을 때도 막지 않는다.
  std::string imu_topic_;
  std::string tilt_odom_topic_;
  double max_tilt_rad_ = 0.0;
  double tilt_window_ = 0.15;
  TiltHistory tilt_;
  mutable std::mutex tilt_mutex_;
  std::atomic<bool> was_tilted_{false};
  double tilted_since_ = 0.0;                       ///< 기울기 시작 시각 (점군 콜백에서만 쓴다)
  static constexpr double kTiltWarnSec = 5.0;       ///< 이보다 오래 기울어 있으면 경고
  // 몸체 높이를 /odom 에서 읽어 센서 점에 보탠다
  // (level_gate.height_from_odom, HeightHistory). 2026-12-07
  //   odom_topic 이 있어야 쓴다. TF 가 이미 높이를 담고 있으면 차이가 0 이라 해가 없다.
  bool height_from_odom_ = false;
  HeightHistory base_z_;
  std::string base_z_frame_;                        ///< /odom 의 child_frame_id (TF 높이를 잴 곳)
  static constexpr double kHeightMaxGap = 0.2;      ///< 이보다 먼 표본은 쓰지 않는다 (s)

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
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr tilt_odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr elevation_pub_;

  std::string global_frame_;
  rclcpp::Logger logger_{rclcpp::get_logger("ElevationLayer")};
  rclcpp::Clock::SharedPtr clock_;
  std::mutex data_mutex_;
};

}  // namespace drobot_costmap_2_5d

#endif  // DROBOT_COSTMAP_2_5D__ELEVATION_LAYER_HPP_
