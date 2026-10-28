import rclpy, time
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = Node("frames")
buf = Buffer(); TransformListener(buf, n)
t0=time.time()
while time.time()-t0 < 5: rclpy.spin_once(n, timeout_sec=0.1)
print("已记录帧:", sorted(buf.frame_ids) if hasattr(buf,'frame_ids') else "n/a")
for f in ["world", "local_origin", "base_link", "rplidar_link", "camera_link"]:
    try:
        tr = buf.lookup_transform("world", f, rclpy.time.Time())
        t = tr.transform.translation
        print("%-14s 可达 (%.2f, %.2f, %.2f)" % (f, t.x, t.y, t.z))
    except Exception as e:
        print("%-14s 不可达: %s" % (f, str(e)[:55]))
rclpy.shutdown()