import rclpy, time
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
rclpy.init(); n = Node("clk")
vals=[]
def cb(m): vals.append(m.clock.sec + m.clock.nanosec*1e-9)
n.create_subscription(Clock, "/clock", cb, 10)
t0=time.time()
while time.time()-t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
if len(vals)>1:
    print("clock 样本 %d, 首 %.1f 末 %.1f, 6 秒内前进 %.1f 秒" % (len(vals), vals[0], vals[-1], vals[-1]-vals[0]))
else:
    print("clock 样本数", len(vals))
rclpy.shutdown()