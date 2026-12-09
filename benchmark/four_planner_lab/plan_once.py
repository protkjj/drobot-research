"""planner_server 를 configure · activate 하고 계획 한 번 — 경로 [[x, y, z], ...] 를 JSON 한 줄로 찍는다."""
import json
import sys
import time

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose
import rclpy
from rclpy.action import ActionClient


def call(node, cli, req, timeout=30):
    f = cli.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=timeout)
    return f.result()


def main():
    gx, gy = float(sys.argv[1]), float(sys.argv[2])
    rclpy.init()
    node = rclpy.create_node('plan_once')
    get = node.create_client(GetState, '/planner_server/get_state')
    chg = node.create_client(ChangeState, '/planner_server/change_state')
    assert get.wait_for_service(timeout_sec=30) and chg.wait_for_service(timeout_sec=30), '플래너가 안 떴다'
    for t in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        r = call(node, chg, ChangeState.Request(transition=Transition(id=t)), 60)
        assert r and r.success, f'전이 {t} 실패'
    time.sleep(3.0)
    ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    assert ac.wait_for_server(timeout_sec=30)
    g = ComputePathToPose.Goal()
    g.goal.header.frame_id = 'map'
    g.goal.pose.position.x, g.goal.pose.position.y = gx, gy
    g.goal.pose.orientation.w = 1.0
    g.planner_id = 'GridBased'
    f = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(node, f, timeout_sec=10)
    rf = f.result().get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=60)
    res = rf.result()
    assert res and res.status == 4, f'계획 실패 (status {getattr(res, "status", None)})'
    print(json.dumps([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in res.result.path.poses]))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
