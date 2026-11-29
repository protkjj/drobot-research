#!/usr/bin/env bash
# 상황별 맵을 Gazebo 안의 내려다보는 카메라로 찍는다 (화면 없이).
#   benchmark/four_planner_lab/take_map_photos.sh [출력 폴더]          # scn_* 맵 모두, 기본 documents/reports/map_photos
#   benchmark/four_planner_lab/take_map_photos.sh <출력 폴더> <world:x:y:z:pitch:가로px:세로px> ...
# 월드 파일은 건드리지 않는다 — 떠 있는 시뮬에 카메라 모델을 하나 스폰해 한 장 받고 끈다.
# 카메라는 (x, y, z) 에서 +y 쪽을 pitch(rad) 만큼 내려다본다. 맵을 고치면 다시 찍을 것.
set -u
M="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${1:-$M/documents/reports/map_photos}"; [ $# -gt 0 ] && shift
[ $# -eq 0 ] && set -- scn_open:10:-1.5:18.5:1.332:1920:800 scn_short_detour:10:-1.5:18.5:1.332:1920:800 \
  scn_blocked:10:-1.5:18.5:1.332:1920:800 scn_mixed:10:-1.5:18.5:1.332:1920:800 \
  scn_tall:10:-1.5:18.5:1.332:1920:800 scn_loop:13.5:3.0:24:1.346:1920:1300 \
  scn_detour:10:0.5:18.5:1.332:1920:1200 scn_mixed_wide:10:0.5:18.5:1.332:1920:1200
mkdir -p "$OUT"

for spec in "$@"; do
  IFS=: read -r W CX CY CZ PITCH PW PH <<<"$spec"
  echo "=== $W ==="
  DROBOT_ENERGY=estimated_v1 "$M/sync.sh" sim "$W" proposed >/dev/null 2>&1

  # 카메라 모델 (정적, 센서 하나)
  docker exec -i drobot_ros2 bash -c "cat > /tmp/overview_cam.sdf" <<EOF
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="overview_cam">
    <static>true</static>
    <link name="link">
      <sensor name="overview" type="camera">
        <topic>overview/image</topic>
        <update_rate>2</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>1.2</horizontal_fov>
          <image><width>$PW</width><height>$PH</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>300</far></clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>
EOF
  docker exec -i drobot_ros2 bash -c "cat > /tmp/grab_frame.py" <<'EOF'
import sys
import cv2
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

out, skip = sys.argv[1], 4          # 처음 몇 장은 조명·그림자가 덜 잡혀 있어 버린다
rclpy.init()
node = rclpy.create_node('grab_frame')
state = {'n': 0, 'done': False}


def cb(msg):
    state['n'] += 1
    if state['n'] > skip and not state['done']:
        img = CvBridge().imgmsg_to_cv2(msg, desired_encoding='bgr8')
        cv2.imwrite(out, img)
        state['done'] = True


node.create_subscription(Image, '/overview/image', cb, 5)
import time
t0 = time.monotonic()
while not state['done'] and time.monotonic() - t0 < 40:
    rclpy.spin_once(node, timeout_sec=0.2)
print('saved' if state['done'] else f'no frame (got {state["n"]})', out)
node.destroy_node()
rclpy.shutdown()
EOF

  docker exec -e W="$W" -e CX="$CX" -e CY="$CY" -e CZ="$CZ" -e PITCH="$PITCH" drobot_ros2 bash -lc '
    source /opt/ros/jazzy/setup.bash && source /app/install/setup.bash
    # 로봇이 스폰될 때까지 (최대 60 s)
    t0=$(date +%s)
    until timeout 5 gz model --list 2>/dev/null | grep -q drobot || [ $(( $(date +%s) - t0 )) -ge 60 ]; do sleep 2; done
    sleep 3
    ros2 run ros_gz_sim create -world "$W" -file /tmp/overview_cam.sdf -name overview_cam \
      -x "$CX" -y "$CY" -z "$CZ" -P "$PITCH" -Y 1.5708 2>&1 | tail -1
    (ros2 run ros_gz_image image_bridge /overview/image >/tmp/image_bridge.log 2>&1 &)
    sleep 2
    python3 /tmp/grab_frame.py /tmp/shot_$W.png
  '
  docker exec drobot_ros2 cat "/tmp/shot_$W.png" > "$OUT/$W.png" 2>/dev/null
  "$M/sync.sh" stop >/dev/null 2>&1
  ls -la --time-style=long-iso "$OUT/$W.png" | awk '{print $5, $8}'
done
