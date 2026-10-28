import rclpy, time, math
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
rclpy.init(); n = Node("scanprobe")
got = {}
def cb(m):
    if "m" not in got:
        got["m"] = m
n.create_subscription(LaserScan, "/scan", cb, 10)
t0=time.time()
while time.time()-t0 < 5 and "m" not in got:
    rclpy.spin_once(n, timeout_sec=0.1)
if "m" in got:
    m = got["m"]
    r = list(m.ranges)
    valid = [(i,v) for i,v in enumerate(r) if not math.isinf(v) and not math.isnan(v)]
    print("frame=%s 点数=%d 有效=%d" % (m.header.frame_id, len(r), len(valid)))
    if valid:
        print("最近=%.2f 最远=%.2f" % (min(v for _,v in valid), max(v for _,v in valid)))
    else:
        print("全部 inf —— 世界里没有东西")
else:
    print("没收到 scan")
rclpy.shutdown()