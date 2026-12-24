#!/usr/bin/env python3
"""动态目标启动脚本（默认驱动带固定 ArUco 板的官方 turtlebot3_waffle 差速小车）

默认行为：
  发布 /cmd_vel，让小车以 v=0.15 m/s、omega=0.30 rad/s 逆时针绕圈（半径 0.50 m）。
  ArUco 板已通过 SDF 刚接在 turtlebot3_waffle_aruco 的 base_link 上，本脚本不再移动它。
  世界需使用 car_circle.world（run_sim.sh --headless --car 或 run_sim.sh --car）。

旧静态板模式（保留兼容）：
  python3 ~/px4_ws/tools/move_pad.py --ros-args -p mode:=pad
  仍通过 /gazebo/set_entity_state 瞬移 aruco_pad。

用法：
    move_pad
    python3 ~/px4_ws/tools/move_pad.py --ros-args -p speed:=0.15 -p radius:=0.50
    python3 ~/px4_ws/tools/move_pad.py --ros-args -p mode:=pad

退出时：
  cart 模式会先发零速度让小车停下；
  pad 模式标记停在当前位置，不会回到起点。
"""
import math
import signal

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Twist
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from px4_msgs.msg import VehicleStatus
from rclpy.qos import qos_profile_sensor_data


class MovePad(Node):
    def __init__(self):
        super().__init__('move_pad')

        self.declare_parameter('mode', 'cart')      # cart | pad
        self.declare_parameter('center_x', 1.01)
        self.declare_parameter('center_y', 2.60)
        self.declare_parameter('z', 0.06)
        self.declare_parameter('radius', 0.50)
        self.declare_parameter('speed', 0.15)       # m/s, 线速度
        self.declare_parameter('rate', 20.0)        # 更新频率 Hz
        self.declare_parameter('cmd_topic', '/cmd_vel')
        # 默认关闭：PX4 LAND 时小车继续绕圈；需要时可 -p stop_on_land:=true 开启
        self.declare_parameter('stop_on_land', False)

        self.mode = str(self.get_parameter('mode').value).lower()
        self.cx = float(self.get_parameter('center_x').value)
        self.cy = float(self.get_parameter('center_y').value)
        self.z = float(self.get_parameter('z').value)
        self.r = float(self.get_parameter('radius').value)
        self.speed = float(self.get_parameter('speed').value)
        rate = float(self.get_parameter('rate').value)
        topic = self.get_parameter('cmd_topic').value

        self.omega = self.speed / self.r
        self.period = (
            2.0 * math.pi / self.omega if abs(self.omega) > 1e-9 else float('inf')
        )

        self.landed_stop = False
        if self.mode == 'cart':
            self.pub = self.create_publisher(Twist, topic, 10)
            self.timer = self.create_timer(1.0 / rate, self.tick_cart)
            if bool(self.get_parameter('stop_on_land').value):
                self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status',
                                         self.on_vehicle_status, qos_profile_sensor_data)
            self.get_logger().info(
                f'驱动 turtlebot3_waffle（带固定 ArUco 板）: 发布 {topic}, '
                f'v={self.speed:.3f} m/s, R={self.r:.3f} m, '
                f'omega={self.omega:.3f} rad/s, 一圈 {self.period:.2f} s')
        elif self.mode == 'pad':
            self.cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')
            while not self.cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info('等待 /gazebo/set_entity_state ...')
            self.t0 = self.get_clock().now().nanoseconds * 1e-9
            self.timer = self.create_timer(1.0 / rate, self.tick_pad)
            self.get_logger().info(
                f'瞬移 aruco_pad: 圆心 ({self.cx:.2f}, {self.cy:.2f}) '
                f'半径 {self.r:.2f} m, 速度 {self.speed:.2f} m/s, '
                f'一圈 {self.period:.1f} s')
        else:
            raise ValueError(f'未知 mode: {self.mode!r}，应为 cart 或 pad')

    def on_vehicle_status(self, msg):
        if msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND and not self.landed_stop:
            self.landed_stop = True
            self.get_logger().info('检测到 PX4 AUTO_LAND,停止小车,等待无人机触地/上锁')

    def tick_cart(self):
        msg = Twist()
        if not self.landed_stop:
            msg.linear.x = self.speed
            msg.angular.z = self.omega
        self.pub.publish(msg)

    def tick_pad(self):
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

    def stop_cart(self):
        if self.mode == 'cart':
            self.pub.publish(Twist())


def main():
    rclpy.init()
    node = MovePad()

    def _on_signal(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.stop_cart()
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.02)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
