import rclpy, sys
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = Node("probe")
buf = Buffer(); TransformListener(buf, n)
import time
t0=time.time()
while time.time()-t0 < 3.0:
    rclpy.spin_once(n, timeout_sec=0.1)
try:
    tr = buf.lookup_transform("world","base_link", rclpy.time.Time())
    t=tr.transform.translation; q=tr.transform.rotation
    print("RESULT trans=(%.3f, %.3f, %.3f) quat=(%.4f, %.4f, %.4f, %.4f)" % (t.x,t.y,t.z,q.x,q.y,q.z,q.w))
except Exception as e:
    print("FAIL", e)
rclpy.shutdown()