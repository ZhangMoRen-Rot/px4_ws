#!/usr/bin/env python3
"""采集若干帧 /scan，统计固定角度上测距的抖动（标准差）。"""
import rclpy, math, time
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

N_FRAMES = 30
rclpy.init()
node = Node('scan_noise')
frames = []
def cb(m): frames.append(list(m.ranges))
node.create_subscription(LaserScan, '/scan', cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

t0 = time.time()
while len(frames) < N_FRAMES and time.time() - t0 < 15:
    rclpy.spin_once(node, timeout_sec=0.1)

a = np.array(frames, dtype=float)
print('采集 %d 帧' % len(a))

# 找持续有回波的射线（所有帧都有限值）
valid = np.all(np.isfinite(a), axis=0)
idx = np.where(valid)[0]
print('稳定有回波的射线: %d 条' % len(idx))
if len(idx) == 0:
    print('没有稳定回波'); raise SystemExit

ranges = a[:, idx]
std = ranges.std(axis=0)
mean = ranges.mean(axis=0)
print()
print('--- 抖动统计（单位 mm）---')
print('  平均标准差 : %.1f mm' % (std.mean()*1000))
print('  最大标准差 : %.1f mm' % (std.max()*1000))
print('  平均距离   : %.3f m' % mean.mean())

# 挑一条射线打印时序
k = np.argmin(np.abs(mean - np.median(mean)))
print()
print('--- 第 %d 号射线（约 %.0f 度）前 10 帧 ---' % (idx[k], math.degrees(-3.14 + idx[k]*0.017493)))
print('  ' + '  '.join('%.4f' % v for v in a[:10, idx[k]]))
node.destroy_node(); rclpy.shutdown()
