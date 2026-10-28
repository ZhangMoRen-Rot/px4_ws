#!/usr/bin/env python3
"""通用话题探针：统计 N 秒内收到多少条消息，并打印首条消息的 header.stamp。

用法:
    python3 topic_probe.py /clock
    python3 topic_probe.py /scan 5
    python3 topic_probe.py /fmu/out/vehicle_odometry 5
"""
import sys
import time
import importlib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

# 话题 -> (消息类型所在模块, 类名)
TOPIC_TYPES = {
    '/clock': ('rosgraph_msgs.msg', 'Clock'),
    '/scan': ('sensor_msgs.msg', 'LaserScan'),
    '/camera/image_raw': ('sensor_msgs.msg', 'Image'),
    '/camera/camera_info': ('sensor_msgs.msg', 'CameraInfo'),
    '/tf': ('tf2_msgs.msg', 'TFMessage'),
    '/tf_static': ('tf2_msgs.msg', 'TFMessage'),
    '/fmu/out/vehicle_odometry': ('px4_msgs.msg', 'VehicleOdometry'),
    '/fmu/out/vehicle_attitude': ('px4_msgs.msg', 'VehicleAttitude'),
    '/fmu/out/vehicle_status': ('px4_msgs.msg', 'VehicleStatus'),
}


class Probe(Node):
    def __init__(self, topic, msg_cls, qos):
        super().__init__('topic_probe')
        self.count = 0
        self.stamp = None
        self.frames = None
        self.create_subscription(msg_cls, topic, self.cb, qos)

    def cb(self, msg):
        self.count += 1
        h = getattr(msg, 'header', None)
        if h is not None and h.stamp.sec:
            self.stamp = f"{h.stamp.sec}.{h.stamp.nanosec:09d}"
        elif hasattr(msg, 'clock'):
            self.stamp = f"{msg.clock.sec}.{msg.clock.nanosec:09d}"
        # TF 额外打印 frame 对
        if hasattr(msg, 'transforms') and msg.transforms:
            self.frames = [f"{t.header.frame_id}->{t.child_frame_id}" for t in msg.transforms[:3]]


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    topic = sys.argv[1]
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0

    if topic not in TOPIC_TYPES:
        print(f"未知话题 {topic}，已登记: {list(TOPIC_TYPES)}")
        return 1
    mod, cls = TOPIC_TYPES[topic]
    msg_cls = getattr(importlib.import_module(mod), cls)

    # 用 best_effort + volatile，能兼容 reliable 发布端
    qos = QoSProfile(
        depth=10,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    rclpy.init()
    node = Probe(topic, msg_cls, qos)
    t0 = time.time()
    while time.time() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.1)

    hz = node.count / duration
    print(f"{topic}: msgs={node.count}  hz={hz:.1f}  stamp={node.stamp}"
          + (f"  frames={node.frames}" if node.frames else ""))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
