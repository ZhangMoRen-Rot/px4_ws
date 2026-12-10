#!/usr/bin/env python3
"""让 aruco_pad 沿圆周匀速运动,用于动态目标实验

默认圆心 (1.01, 2.60)、半径 0.25m。4.0m 高度下视场半宽 2.31m,
圆周最远点板外缘 2.12m,余量 0.19m。

用法:
    python3 ~/px4_ws/tools/move_pad.py
    python3 ~/px4_ws/tools/move_pad.py --ros-args -p speed:=0.2 -p radius:=0.2

注意: 退出时标记停在当前位置,不会回到起点。重启仿真恢复。
"""
import math

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
from geometry_msgs.msg import Pose


class MovePad(Node):
    def __init__(self):
        super().__init__('move_pad')

        self.declare_parameter('center_x', 1.01)
        self.declare_parameter('center_y', 2.60)
        self.declare_parameter('z', 0.06)
        self.declare_parameter('radius', 0.25)
        self.declare_parameter('speed', 0.15)    # m/s,线速度
        self.declare_parameter('rate', 20.0)    # 更新频率 Hz

        self.cx = self.get_parameter('center_x').value
        self.cy = self.get_parameter('center_y').value
        self.z = self.get_parameter('z').value
        self.r = self.get_parameter('radius').value
        self.speed = self.get_parameter('speed').value
        rate = self.get_parameter('rate').value

        self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待 /gazebo/set_entity_state ...')

        self.omega = self.speed / self.r
        self.period = 2.0 * math.pi / self.omega
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.timer = self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            f'圆心 ({self.cx:.2f}, {self.cy:.2f}) 半径 {self.r:.2f} m, '
            f'速度 {self.speed:.2f} m/s, 一圈 {self.period:.1f} s')

    def tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        th = self.omega * t

        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = 'aruco_pad'
        req.state.pose = Pose()
        req.state.pose.position.x = self.cx + self.r * math.cos(th)
        req.state.pose.position.y = self.cy + self.r * math.sin(th)
        req.state.pose.position.z = self.z
        req.state.pose.orientation.w = 1.0
        req.state.reference_frame = 'world'
        self.cli.call_async(req)


def main():
    rclpy.init()
    node = MovePad()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
