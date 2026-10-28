#!/usr/bin/env python3
"""打印当前 TF 树 + 抽查几条变换。用法: python3 ~/px4_ws/tf_dump.py"""
import rclpy, time
from rclpy.node import Node
import tf2_ros

rclpy.init()
node = Node('tf_dump')
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, node)

t0 = time.time()
while time.time() - t0 < 4.0:
    rclpy.spin_once(node, timeout_sec=0.1)

y = buf.all_frames_as_yaml()
print('--- TF 树 ---')
print(y.strip() if y.strip() else '(空)')

print('\n--- 变换抽查 ---')
for target, source in [('world', 'base_link'), ('base_link', 'rplidar_link'), ('base_link', 'camera_link')]:
    try:
        t = buf.lookup_transform(target, source, rclpy.time.Time())
        p = t.transform.translation
        print('  OK   %-11s -> %-13s (%.2f, %.2f, %.2f)' % (target, source, p.x, p.y, p.z))
    except Exception as e:
        print('  FAIL %-11s -> %-13s %s' % (target, source, str(e)[:50]))

node.destroy_node(); rclpy.shutdown()
