import rclpy, time, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from px4_msgs.msg import VehicleOdometry
rclpy.init(); n = Node("stat")
xs, ys, zs = [], [], []
def cb(m):
    p = m.position
    xs.append(float(p[1])); ys.append(float(p[0])); zs.append(float(-p[2]))
n.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", cb,
                      QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT))
t0 = time.time()
while time.time()-t0 < 6:
    rclpy.spin_once(n, timeout_sec=0.05)
def stat(v):
    mu = sum(v)/len(v)
    sd = math.sqrt(sum((a-mu)**2 for a in v)/len(v))
    return mu, sd, min(v), max(v)
print("样本数 %d" % len(xs))
for name, v in (("x", xs), ("y", ys), ("z", zs)):
    mu, sd, lo, hi = stat(v)
    print("%s  均值=%+.3f  标准差=%.3f  范围=[%+.3f, %+.3f]" % (name, mu, sd, lo, hi))
rclpy.shutdown()