#!/usr/bin/env python3
"""把保存好的栅格地图按 1 Hz 发到 /map。

为什么需要它：这台机器上 FastRTPS 的 "latched 补发" 不工作，
map_server 只在激活时发一次，晚连上来的 rviz / AMCL 永远收不到。
持续发就不依赖补发。

用法：python3 /tmp/map_pub.py [yaml路径]
"""

import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, Point, Quaternion

DEFAULT_YAML = '/home/zhang/px4_ws/maps/room1.yaml'


def read_yaml(path):
    d = {}
    for line in open(path, encoding='utf-8'):
        line = line.split('#')[0].strip()
        if not line or ':' not in line:
            continue
        k, _, v = line.partition(':')
        d[k.strip()] = v.strip()
    return d


def read_pgm(path):
    with open(path, 'rb') as f:
        raw = f.read()
    parts = raw.split(b'\n', 3)
    if parts[0].strip() != b'P5':
        raise RuntimeError('只支持 P5 格式的 pgm，实际是 %r' % parts[0])
    w, h = map(int, parts[1].split())
    maxval = int(parts[2])
    if maxval != 255:
        raise RuntimeError('只支持 8 位 pgm，maxval=%d' % maxval)
    px = parts[3][: w * h]
    if len(px) < w * h:
        raise RuntimeError('像素数据不足：%d < %d' % (len(px), w * h))
    return w, h, px


def to_grid(w, h, px, negate, occupied_thresh, free_thresh):
    """灰度 -> OccupancyGrid 的 int8 数组。

    与 map_server 的算法一致：occ = (255-v)/255，
    大于 occupied_thresh 记为占据(100)，小于 free_thresh 记为空闲(0)，其余未知(-1)。
    注意 pgm 的行是自上而下，OccupancyGrid 的行是自下而上，所以要翻转。
    """
    out = [-1] * (w * h)
    for j in range(h):
        src = (h - 1 - j) * w
        dst = j * w
        for i in range(w):
            v = px[src + i]
            if negate:
                v = 255 - v
            occ = (255.0 - v) / 255.0
            if occ > occupied_thresh:
                out[dst + i] = 100
            elif occ < free_thresh:
                out[dst + i] = 0
            else:
                out[dst + i] = -1
    return out


class MapPublisher(Node):
    def __init__(self, msg):
        # use_sim_time：时间戳必须取仿真时间，否则比仿真时间超前几十年，rviz 会当成未来数据丢掉
        super().__init__('map_pub',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.msg = msg
        self.n = 0
        self.create_timer(1.0, self.tick)

    def tick(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)
        self.n += 1
        if self.n == 1 or self.n % 10 == 0:
            print('已发布 %d 次（%d 个订阅者）'
                  % (self.n, self.count_subscribers('/map')), flush=True)


def main():
    yaml_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_YAML
    meta = read_yaml(yaml_path)
    img = meta['image']
    resolution = float(meta['resolution'])
    negate = int(meta.get('negate', 0))
    occ_th = float(meta.get('occupied_thresh', 0.65))
    free_th = float(meta.get('free_thresh', 0.25))
    origin = [float(x) for x in meta['origin'].strip('[]').split(',')]

    w, h, px = read_pgm(img)
    data = to_grid(w, h, px, negate, occ_th, free_th)

    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width = w
    msg.info.height = h
    msg.info.resolution = resolution
    msg.info.origin = Pose(
        position=Point(x=origin[0], y=origin[1], z=0.0),
        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    msg.data = data

    occ = sum(1 for v in data if v == 100)
    print('读入 %s：%dx%d，%.3f m/格，占据 %d 格，原点 (%.2f, %.2f)'
          % (img, w, h, resolution, occ, origin[0], origin[1]), flush=True)

    rclpy.init()
    node = MapPublisher(msg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
