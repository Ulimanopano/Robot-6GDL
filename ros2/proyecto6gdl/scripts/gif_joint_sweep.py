#!/usr/bin/env python3
"""Mueve las 6 articulaciones una tras otra publicando /joint_states (para grabar el GIF de RViz).

Cada articulacion hace un ciclo suave (0 -> +A -> -A -> 0) con A = FRACCION de su limite, leido de
config/robot_limits.yaml. Lanzar antes el display SIN ningun joint_state_publisher:

  ros2 launch proyecto6gdl display.launch.py use_gui:=false use_jsp:=false
  python3 gif_joint_sweep.py [segundos_por_articulacion]
"""
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

FRACCION = 0.7   # amplitud respecto al limite de cada junta
RATE = 50.0      # Hz
PAUSA = 1.5      # s quieto antes y despues


def main():
    seg = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    share = get_package_share_directory('proyecto6gdl')
    lims = yaml.safe_load(open(os.path.join(share, 'config', 'robot_limits.yaml')))['joint_limits']
    names = [f'joint_{i}' for i in range(1, 7)]
    amp = [FRACCION * math.radians(min(-lims[n]['lower_deg'], lims[n]['upper_deg'])) for n in names]

    rclpy.init()
    node = Node('gif_joint_sweep')
    pub = node.create_publisher(JointState, '/joint_states', 10)

    def publica(q):
        m = JointState()
        m.header.stamp = node.get_clock().now().to_msg()
        m.name, m.position = names, list(q)
        pub.publish(m)

    q = [0.0] * 6
    t_end = time.time() + PAUSA
    while time.time() < t_end:
        publica(q); time.sleep(1 / RATE)
    for j in range(6):
        t0 = time.time()
        while (t := time.time() - t0) < seg:
            q = [0.0] * 6
            q[j] = amp[j] * math.sin(2 * math.pi * t / seg)   # un ciclo completo, suave en los extremos
            publica(q); time.sleep(1 / RATE)
    q = [0.0] * 6
    t_end = time.time() + PAUSA
    while time.time() < t_end:
        publica(q); time.sleep(1 / RATE)
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
