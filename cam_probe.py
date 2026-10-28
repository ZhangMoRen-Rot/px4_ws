import rclpy, time
from rclpy.node import Node
from sensor_msgs.msg import Image
rclpy.init(); n = Node("camprobe")
got={}
def cb(m):
    if "m" not in got: got["m"]=m
n.create_subscription(Image, "/camera/image_raw", cb, 10)
t0=time.time()
while time.time()-t0<5 and "m" not in got: rclpy.spin_once(n, timeout_sec=0.1)
print("frame_id =", got["m"].header.frame_id if "m" in got else "没收到")
if "m" in got: print("尺寸 %dx%d" % (got["m"].width, got["m"].height))
rclpy.shutdown()