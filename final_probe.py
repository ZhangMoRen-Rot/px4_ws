import rclpy, time
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
rclpy.init(); n = Node("probe_final")
cnt = {"clock":0, "tf":0}
def inc(k):
    def f(m): cnt[k]+=1
    return f
n.create_subscription(Clock, "/clock", inc("clock"), 10)
n.create_subscription(TFMessage, "/tf", inc("tf"), 20)
t0=time.time()
while time.time()-t0 < 8:
    rclpy.spin_once(n, timeout_sec=0.1)
print(cnt)
print("节点数(本进程可见):", len(n.get_node_names()))
rclpy.shutdown()