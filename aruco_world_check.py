#!/usr/bin/env python3
"""L21 验收：把 /aruco/pose（camera_link 下）转到 world，和标记板真实位置比对

用法：
  python3 aruco_world_check.py                 # 真值默认 (3.0, 0.98, 0.55)
  python3 aruco_world_check.py 2.2 0.98 0.55   # 板子挪过位置就传进去

原理：
  /aruco/pose 给的是「标记中心在 camera_link 下的位置」，
  要得到世界坐标必须补上 camera_link 在世界里的位姿：
      p_world = R_wc @ p_link + t_wc
  R_wc / t_wc 从 TF 的 world <- camera_link 查出来。
"""
import sys
import time
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf2_geometry_msgs import do_transform_pose

TRUTH = [3.0, 0.98, 0.55]
if len(sys.argv) >= 4:
    TRUTH = [float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])]


def main():
    rclpy.init()
    # use_sim_time 在节点起来之后改，Foxy 里会出问题，直接用启动参数传
    node = Node("aruco_world_check")

    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    got = []
    node.create_subscription(PoseStamped, "/aruco/pose", lambda m: got.append(m), 10)

    # 后台线程持续 spin，把 TF 缓冲填满。
    # 注意不能用 spin_once 循环：每次只处理一个回调，几秒内攒不够 TF 树。
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    # 静态 TF 是 transient_local 发一次的，新节点要等 QoS 握手完成才拿得到，
    # 所以这里轮询 can_transform，而不是固定睡几秒
    deadline = time.time() + 15.0
    while time.time() < deadline:
        if buf.can_transform("world", "camera_link", rclpy.time.Time()):
            break
        time.sleep(0.2)
    else:
        print("等 15 秒还没拿到 world -> camera_link，TF 树断了吗？")
        rclpy.shutdown()
        return

    if not got:
        print("没收到 /aruco/pose，检测节点在跑吗？")
        rclpy.shutdown()
        return

    msg = got[-1]

    # TF 是 1Hz 发的、位姿是 30Hz，按图像时间戳直接查通常还没到，会 extrapolation。
    # 这里等 TF 追上这一帧的时间戳再查，保证两者是同一时刻的。
    deadline = time.time() + 3.0
    while time.time() < deadline:
        if buf.can_transform("world", "camera_link", msg.header.stamp):
            break
        time.sleep(0.02)
    try:
        tr = buf.lookup_transform("world", "camera_link", msg.header.stamp)
    except Exception as e:
        print("按时间戳查失败（%s），退回到最新时刻，误差会偏大" % type(e).__name__)
        tr = buf.lookup_transform("world", "camera_link", rclpy.time.Time())

    p_world = do_transform_pose(msg.pose, tr).position

    est = np.array([p_world.x, p_world.y, p_world.z])
    truth = np.array(TRUTH)
    err = est - truth

    print()
    print("camera_link 在 world 中 : (%.3f, %.3f, %.3f)" % (
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z))
    print("标记中心估计 (world)   : (%.3f, %.3f, %.3f)" % tuple(est))
    print("标记中心真值           : (%.3f, %.3f, %.3f)" % tuple(truth))
    print("误差 xyz               : (%+.3f, %+.3f, %+.3f)" % tuple(err))
    print("水平误差               : %.3f m" % np.linalg.norm(err[:2]))
    print("三维误差               : %.3f m" % np.linalg.norm(err))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
