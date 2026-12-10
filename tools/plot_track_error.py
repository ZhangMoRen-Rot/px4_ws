#!/usr/bin/env python3
"""从 rosbag2 的 db3 里重建跟踪误差曲线。

为什么不用 /rosout 里的"跟踪误差"日志:
  那条日志是 RCLCPP_INFO_THROTTLE(500ms) 打的,而且格式是 %.1f cm,
  分辨率 0.1cm 看着够,但节流会漏掉绝大多数帧,画不出真实波动。

这里直接从 /aruco/pose 重算:
  1. /aruco/pose 给的是标记中心在 camera_down_link 下的位姿;
  2. base_link <- camera_down_link 是静态外参,从 /tf_static 里取;
  3. 变换到 base_link 后取 (x, y),按节点的约定 y 取反(FLU -> FRD);
  4. 误差 = hypot(x, -y),和 mini_circle_node 里算的 dist 完全一致。

用法:
    python3 plot_track_error.py <bag目录> [--out out.png]
    python3 plot_track_error.py            # 默认取最新的 bag
"""
import argparse
import glob
import math
import os
import sqlite3
import struct
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


class CDR:
    """最小 CDR 读取器。对齐基准是"去掉 4 字节封装头之后"的位置。"""

    def __init__(self, data):
        self.d = data
        self.off = 4

    def _align(self, n):
        body = self.off - 4
        self.off += (n - body % n) % n

    def u32(self):
        self._align(4)
        v = struct.unpack_from('<I', self.d, self.off)[0]
        self.off += 4
        return v

    def i32(self):
        self._align(4)
        v = struct.unpack_from('<i', self.d, self.off)[0]
        self.off += 4
        return v

    def u64(self):
        self._align(8)
        v = struct.unpack_from('<Q', self.d, self.off)[0]
        self.off += 8
        return v

    def f32(self):
        self._align(4)
        v = struct.unpack_from('<f', self.d, self.off)[0]
        self.off += 4
        return v

    def f64(self):
        self._align(8)
        v = struct.unpack_from('<d', self.d, self.off)[0]
        self.off += 8
        return v

    def string(self):
        n = self.u32()
        s = self.d[self.off:self.off + max(n - 1, 0)].decode('utf-8', 'ignore')
        self.off += n
        return s


def parse_pose_stamped(b):
    """geometry_msgs/PoseStamped -> (frame_id, (x,y,z))"""
    c = CDR(b)
    c.i32()                    # stamp.sec
    c.u32()                    # stamp.nanosec
    frame = c.string()
    x, y, z = c.f64(), c.f64(), c.f64()
    return frame, (x, y, z)


def parse_tf_message(b):
    """tf2_msgs/TFMessage -> [(parent, child, (tx,ty,tz), (qx,qy,qz,qw))]"""
    c = CDR(b)
    n = c.u32()
    out = []
    for _ in range(n):
        c.i32()                # stamp.sec
        c.u32()                # stamp.nanosec
        parent = c.string()
        child = c.string()
        tx, ty, tz = c.f64(), c.f64(), c.f64()
        qx, qy, qz, qw = c.f64(), c.f64(), c.f64(), c.f64()
        out.append((parent, child, (tx, ty, tz), (qx, qy, qz, qw)))
    return out


def parse_setpoint(b):
    """px4_msgs/TrajectorySetpoint -> (x, y, z)"""
    c = CDR(b)
    c.u64()                    # timestamp
    x, y, z = c.f32(), c.f32(), c.f32()
    return (x, y, z)


def parse_odom(b):
    """px4_msgs/VehicleOdometry -> (x, y, z)

    字段布局(CDR,对齐基准是封装头之后的 body):
        +0   uint64 timestamp          -> body 0
        +8   uint64 timestamp_sample   -> body 8
        +16  uint8  pose_frame         -> body 16
        +17  padding[3]                -> body 17..19
        +20  float32[3] position       -> body 20, 4 字节对齐成立
    """
    c = CDR(b)
    c.off = 4 + 8 + 8 + 1 + 3          # = 24,正好是 position 起点
    x, y, z = c.f32(), c.f32(), c.f32()
    return (x, y, z)


def quat_to_matrix(q):
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def apply(t, p):
    R = quat_to_matrix(t[3])
    tr = t[2]
    return tuple(
        sum(R[i][j] * p[j] for j in range(3)) + tr[i] for i in range(3)
    )


def find_bag(arg):
    if arg:
        return arg
    cands = sorted(glob.glob(os.path.expanduser('~/px4_ws/bags/*/')))
    cands = [c for c in cands if glob.glob(os.path.join(c, '*.db3'))]
    if not cands:
        sys.exit('没找到任何 bag')
    return cands[-1]


def load(bag_dir):
    db = glob.glob(os.path.join(bag_dir, '*.db3'))[0]
    con = sqlite3.connect(db)
    cur = con.cursor()
    cur.execute('SELECT id, name FROM topics')
    tid = {name: i for i, name in cur.fetchall()}

    def rows(topic):
        if topic not in tid:
            return []
        cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (tid[topic],))
        return cur.fetchall()

    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--out', default='/tmp/track_error.png')
    args = ap.parse_args()

    bag = find_bag(args.bag)
    print('bag:', bag)
    rows = load(bag)

    # ---- 静态外参: base_link <- camera_down_link ----
    base_from_cam = None
    for _, data in rows('/tf_static'):
        for parent, child, tr, rot in parse_tf_message(data):
            if parent == 'base_link' and child == 'camera_down_link':
                base_from_cam = (parent, child, tr, rot)
                print('静态外参 base_link<-camera_down_link: '
                      't=(%.3f,%.3f,%.3f) q=(%.3f,%.3f,%.3f,%.3f)' % (tr + rot))
    if base_from_cam is None:
        print('警告: /tf_static 里没有 base_link<-camera_down_link,'
              '退化为直接取相机系偏移(会有外参误差)')

    # ---- 标记检测 ----
    det_t, det_d = [], []
    cam_frame = None
    for bt, data in rows('/aruco/pose'):
        frame, p = parse_pose_stamped(data)
        if cam_frame is None:
            cam_frame = frame
        if base_from_cam is not None:
            p = apply(base_from_cam, p)
        # 节点里的约定: base_link 是 FLU(y 朝左),伺服按 FRD(y 朝右)用,所以 y 取反
        det_t.append(bt)
        det_d.append(math.hypot(p[0], -p[1]))

    if not det_t:
        sys.exit('bag 里没有 /aruco/pose')

    t0 = det_t[0]
    det_t = [(t - t0) / 1e9 for t in det_t]

    print('检测帧数: %d,  覆盖 %.1f s' % (len(det_t), det_t[-1]))
    print('误差: 中位 %.3f m  均值 %.3f m  最大 %.3f m' % (
        sorted(det_d)[len(det_d) // 2],
        sum(det_d) / len(det_d),
        max(det_d)))

    # ---- 高度(用于标注阶段) ----
    od_t, od_z = [], []
    for bt, data in rows('/fmu/out/vehicle_odometry'):
        p = parse_odom(data)
        od_t.append((bt - t0) / 1e9)
        od_z.append(-p[2])
    # 只保留检测窗口附近,避免曲线被起飞前的地面段拉平
    keep = [(t, z) for t, z in zip(od_t, od_z) if -5 <= t <= det_t[-1] + 10]
    od_t = [k[0] for k in keep]
    od_z = [k[1] for k in keep]

    # ---- 伺服领跑量: 目标点与当前位姿的距离 ----
    lead_t, lead_v = [], []
    setpoints = rows('/fmu/in/trajectory_setpoint')
    odoms = rows('/fmu/out/vehicle_odometry')
    if setpoints and odoms:
        oi = 0
        for bt, data in setpoints:
            sp = parse_setpoint(data)
            while oi + 1 < len(odoms) and odoms[oi + 1][0] <= bt:
                oi += 1
            op = parse_odom(odoms[oi][1])
            t = (bt - t0) / 1e9
            if -5 <= t <= det_t[-1] + 10:
                lead_t.append(t)
                lead_v.append(math.hypot(sp[0] - op[0], sp[1] - op[1]))

    # ---- 画图 ----
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)

    ax = axes[0]
    ax.plot(det_t, [d * 100 for d in det_d], '.', ms=3, label='tracking error')
    ax.axhline(10, color='g', ls='--', lw=1, label='arrive_dist = 10 cm')
    ax.set_ylabel('error (cm)')
    ax.set_title('%s  -  tracking error (base_link horizontal offset)'
                 % os.path.basename(bag.rstrip('/')))
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best', fontsize=8)

    ax = axes[1]
    ax.plot(od_t, od_z, lw=1, label='altitude (m)')
    ax.set_ylabel('altitude (m)')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best', fontsize=8)

    ax = axes[2]
    if lead_t:
        ax.plot(lead_t, lead_v, lw=1, label='servo lead (setpoint - odom)')
        ax.axhline(0.35, color='r', ls='--', lw=1, label='kMaxStep = 0.35 m')
    ax.set_ylabel('lead (m)')
    ax.set_xlabel('time since first detection (s)')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='best', fontsize=8)

    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print('图已保存:', args.out)

    # ---- 阶段统计 ----
    if lead_v:
        sat = sum(1 for v in lead_v if v > 0.349)
        print('伺服领跑量: 中位 %.3f m,  顶到 kMaxStep 的占 %.0f%%'
              % (sorted(lead_v)[len(lead_v) // 2], 100.0 * sat / len(lead_v)))


if __name__ == '__main__':
    main()
