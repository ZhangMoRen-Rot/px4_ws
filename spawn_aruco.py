#!/usr/bin/env python3
"""L21 脚手架：在仿真里放一块竖立的 ArUco 标记板

标记参数：
  字典   : DICT_4X4_50
  ID     : 0
  边长   : 0.50 m（黑框铺满整块板；贴图已重做为无白边标准 ArUco）

  注：0.40 m 是旧贴图的值 —— 那张 473x473 的图里黑框只占 378x378，
      四周留了 48px 白边（79.9%），所以黑框边长是 0.5*0.799≈0.40。
      白边会让远距离检测退化（2m 处正常模式检不出，只能靠反色模式
      去抓白边外沿，导致 PnP 距离误差 -26%），现已去掉白边。
      对应的 solvePnP 边长在 aruco_detector.cpp 里改成了 0.50。

用法：
  python3 spawn_aruco.py                  # 竖板，默认 (3.0, 0.98, 0.55)，给前视相机用
  python3 spawn_aruco.py 2.5 1.2          # 竖板，自定义 x y
  python3 spawn_aruco.py 1.01 0.98 flat   # 平放，贴地，给下视相机用
"""
import sys
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, DeleteEntity

NAME = "aruco_pad"

SDF_TPL = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="aruco_pad">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><box><size>{size}</size></box></geometry>
        <material>
          <script>
            <uri>model://aruco_bright/materials/scripts</uri>
            <uri>model://aruco_bright/materials/textures</uri>
            <name>ArucoBright/Marker</name>
          </script>
        </material>
      </visual>
    </link>
    <!-- 板子朝向无人机的是 -X 面，Gazebo 默认太阳从 +X 照来，这一面全靠环境光，
         渲染出来白格只有灰度 102，ArUco 检不到。加一盏点光源补光。 -->
    <light type="point" name="pad_light">
      <pose>-1.0 0 0.3 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse>
      <specular>0 0 0 1</specular>
      <attenuation>
        <range>5</range>
        <constant>1</constant>
        <linear>0</linear>
        <quadratic>0.5</quadratic>
      </attenuation>
      <cast_shadows>false</cast_shadows>
    </light>
  </model>
</sdf>"""


def main():
    x = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.98
    flat = len(sys.argv) > 3 and sys.argv[3] == "flat"

    if flat:
        # 平放在地上，给朝下的相机看。板子 0.5x0.5x0.02，中心离地 0.01
        size = "0.5 0.5 0.02"
        z = 0.01
    else:
        size = "0.02 0.5 0.5"
        z = 0.55
    sdf = SDF_TPL.format(size=size)

    rclpy.init()
    node = Node("spawn_aruco")

    dele = node.create_client(DeleteEntity, "/delete_entity")
    if dele.wait_for_service(timeout_sec=5.0):
        req = DeleteEntity.Request()
        req.name = NAME
        fut = dele.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
        print("清理旧标记 -> %s" % (fut.result().success if fut.result() else "timeout"))

    spawn = node.create_client(SpawnEntity, "/spawn_entity")
    if not spawn.wait_for_service(timeout_sec=5.0):
        print("spawn 服务不可用")
        return

    req = SpawnEntity.Request()
    req.name = NAME
    req.xml = sdf
    req.reference_frame = "world"
    req.initial_pose.position.x = x
    req.initial_pose.position.y = y
    req.initial_pose.position.z = z
    req.initial_pose.orientation.w = 1.0

    fut = spawn.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    res = fut.result()
    print("spawn (%.2f, %.2f, %.2f) -> %s" % (x, y, z, res.success if res else "timeout"))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
