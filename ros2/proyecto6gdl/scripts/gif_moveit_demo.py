#!/usr/bin/env python3
"""Planea y ejecuta varios movimientos con MoveIt 2 (accion /move_action) para grabar el GIF.

Cada meta es una configuracion articular dentro de los limites, asi que siempre es alcanzable.
Lanzar antes la demo:

  ros2 launch proyecto6gdl demo.launch.py
  python3 gif_moveit_demo.py
"""
import math
import sys
import time

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions
from rclpy.action import ActionClient
from rclpy.node import Node

NOMBRES = [f'joint_{i}' for i in range(1, 7)]
METAS_DEG = [          # j1, j2, j3, j4, j5, j6
    (60, 40, -50, 30, 50, 90),
    (-70, -30, 60, -40, -40, -90),
    (30, 55, 35, 60, 35, 45),
    (0, 0, 0, 0, 0, 0),    # vuelve a home
]


def meta(grados):
    c = Constraints()
    for n, g in zip(NOMBRES, grados):
        c.joint_constraints.append(JointConstraint(
            joint_name=n, position=math.radians(g), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    return c


def main():
    rclpy.init()
    node = Node('gif_moveit_demo')
    cli = ActionClient(node, MoveGroup, '/move_action')
    if not cli.wait_for_server(timeout_sec=30.0):
        node.get_logger().error('no hay servidor /move_action'); return 1
    time.sleep(2.0)
    for g in METAS_DEG:
        req = MotionPlanRequest()
        req.group_name = 'arm'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5
        req.goal_constraints = [meta(g)]
        goal = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=False))
        fut = cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut)
        res_fut = fut.result().get_result_async()
        rclpy.spin_until_future_complete(node, res_fut)
        code = res_fut.result().result.error_code.val
        node.get_logger().info(f'meta {g}: error_code={code} ({"OK" if code == 1 else "FALLO"})')
        if code != 1:
            return 1
        time.sleep(1.0)
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
