#!/usr/bin/env python3
"""TF 链查询：等待指定变换可用，然后打印平移/四元数/欧拉角。

用法:
    python3 tf_lookup.py world rplidar_link
    python3 tf_lookup.py world base_link 10
"""
import sys
import math
import time

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException


def quat_to_euler(x, y, z, w):
    """四元数 -> (roll, pitch, yaw)，单位度。ZYX 顺序。"""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    target, source = sys.argv[1], sys.argv[2]
    timeout = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0

    rclpy.init()
    node = Node('tf_lookup')
    buf = Buffer()
    TransformListener(buf, node, spin_thread=False)

    deadline = time.time() + timeout
    last_err = None
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform(target, source, rclpy.time.Time())
            break
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            last_err = e
    else:
        print(f"FAIL: {target} <- {source}  ({type(last_err).__name__}: {last_err})")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    tr = t.transform.translation
    q = t.transform.rotation
    r, p, y = quat_to_euler(q.x, q.y, q.z, q.w)
    print(f"{target} <- {source}")
    print(f"  Translation : x={tr.x:+.4f}  y={tr.y:+.4f}  z={tr.z:+.4f}   |t|={math.sqrt(tr.x**2+tr.y**2+tr.z**2):.4f}")
    print(f"  Quaternion  : x={q.x:+.4f}  y={q.y:+.4f}  z={q.z:+.4f}  w={q.w:+.4f}")
    print(f"  Euler(ZYX)  : roll={r:+.2f}  pitch={p:+.2f}  yaw={y:+.2f}  (deg)")
    print(f"  Stamp       : {t.header.stamp.sec}.{t.header.stamp.nanosec:09d}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
