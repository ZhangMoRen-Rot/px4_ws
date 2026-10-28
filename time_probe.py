import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
rclpy.init(); n = Node("tsprobe")
d={}
def cs(m):
    d.setdefault("scan", m.header.stamp)
def ct(m):
    if m.transforms: d.setdefault("tf", m.transforms[0].header.stamp)
n.create_subscription(LaserScan, "/scan", cs, 10)
n.create_subscription(TFMessage, "/tf", ct, 20)
t0=time.time()
while time.time()-t0<5 and len(d)<2: rclpy.spin_once(n, timeout_sec=0.1)
def s(x): return "%.3f" % (x.sec + x.nanosec*1e-9)
print("scan 时间戳 :", s(d["scan"]) if "scan" in d else "无")
print("tf   时间戳 :", s(d["tf"]) if "tf" in d else "无")
if "scan" in d and "tf" in d:
    a = d["scan"].sec + d["scan"].nanosec*1e-9
    b = d["tf"].sec + d["tf"].nanosec*1e-9
    print("差值        : %.3f 秒" % (b-a))
rclpy.shutdown()