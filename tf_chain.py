import rclpy, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = Node("probe3")
seen = []
def cb(m):
    for tr in m.transforms:
        seen.append((tr.header.frame_id, tr.child_frame_id,
                     tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z))
n.create_subscription(TFMessage, "/tf_static", cb, QoSProfile(depth=20, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
buf = Buffer(); TransformListener(buf, n)
t0 = time.time()
while time.time()-t0 < 4:
    rclpy.spin_once(n, timeout_sec=0.1)
print("静态段:", seen)
for parent, child in [("world","local_origin"), ("local_origin","base_link"), ("world","base_link")]:
    try:
        tr = buf.lookup_transform(parent, child, rclpy.time.Time())
        t = tr.transform.translation
        print("%-14s -> %-12s (%.3f, %.3f, %.3f)" % (parent, child, t.x, t.y, t.z))
    except Exception as e:
        print("%-14s -> %-12s 失败: %s" % (parent, child, str(e)[:60]))
rclpy.shutdown()