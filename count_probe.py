import rclpy, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from px4_msgs.msg import VehicleOdometry, VehicleStatus
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
rclpy.init()
n = Node("counter2")
cnt = {"odom":0,"status":0,"tf":0,"tfs":0,"scan":0,"clock":0}
def inc(k):
    def f(m): cnt[k]+=1
    return f
n.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", inc("odom"), QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT))
n.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", inc("status"), QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT))
n.create_subscription(TFMessage, "/tf", inc("tf"), 20)
n.create_subscription(TFMessage, "/tf_static", inc("tfs"), QoSProfile(depth=20, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(LaserScan, "/scan", inc("scan"), 10)
n.create_subscription(Clock, "/clock", inc("clock"), 10)
t0=time.time()
while time.time()-t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.1)
print(cnt)
rclpy.shutdown()