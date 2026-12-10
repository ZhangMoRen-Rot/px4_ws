#!/usr/bin/env python3
"""验证 VisionServo 里的速度估计 vx_f_/vy_f_ 是否可信。

做法:
  1. 从 bag 读出 /aruco/pose 和 /fmu/out/vehicle_odometry;
  2. 用 mini_circle_node / VisionServo 的原始公式复现 wx_/wy_ 和 vx_f_/vy_f_;
  3. 停机坪真值是确定性的圆周运动(move_pad.py),可以直接算出真实速度;
  4. 两者对比:看估计的幅值、方向、以及和真值的相关性。

注意坐标系:
  VisionServo 在 NED 下工作。
  停机坪真值在 Gazebo world(ENU)下给定:圆心 (cx,cy),半径 r。
  NED x = ENU y, NED y = ENU x,所以圆心和半径要按这个换算。
"""
import argparse
import glob
import math
import os
import sqlite3
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_track_error import load, parse_odom, parse_pose_stamped, parse_tf_message, apply

# move_pad.py 的默认参数(world/ENU 下的圆周)
PAD_CX, PAD_CY = 1.01, 2.60
PAD_R = 0.25
PAD_SPEED = 0.15


def yaw_from_quat(q_xyzw):
    x, y, z, w = q_xyzw
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--out', default='/tmp/vx_check.png')
    ap.add_argument('--k-alpha', type=float, default=0.4)
    args = ap.parse_args()

    bag = args.bag or sorted(
        b for b in glob.glob(os.path.expanduser('~/px4_ws/bags/*/'))
        if glob.glob(os.path.join(b, '*.db3')))[-1]
    print('bag:', bag)
    rows = load(bag)

    # ---------- odom:位置 + 偏航角 ----------
    od_t, od_x, od_y, od_yaw = [], [], [], []
    for bt, data in rows('/fmu/out/vehicle_odometry'):
        p = parse_odom(data)
        # q 在 position 之后:position(3*4) + q(4*4)=16,所以 q 从 body 偏移 20+12=32 开始
        import struct
        off = 4 + 8 + 8 + 1 + 3 + 12
        q = struct.unpack_from('<4f', data, off)   # [w,x,y,z]
        yaw = yaw_from_quat((q[1], q[2], q[3], q[0]))
        od_t.append(bt / 1e9)
        od_x.append(p[0]); od_y.append(p[1]); od_yaw.append(yaw)
    od_t = np.array(od_t); od_x = np.array(od_x)
    od_y = np.array(od_y); od_yaw = np.array(od_yaw)

    # ---------- 相机外参 ----------
    base_from_cam = None
    for _, data in rows('/tf_static'):
        for parent, child, tr, rot in parse_tf_message(data):
            if parent == 'base_link' and child == 'camera_down_link':
                base_from_cam = (parent, child, tr, rot)
    if base_from_cam is None:
        sys.exit('/tf_static 里没有 base_link<-camera_down_link')

    # ---------- 检测 ----------
    det_t, det_dx, det_dy = [], [], []
    for bt, data in rows('/aruco/pose'):
        _, p = parse_pose_stamped(data)
        p = apply(base_from_cam, p)
        det_t.append(bt / 1e9)
        det_dx.append(p[0])
        det_dy.append(-p[1])        # FLU -> FRD,和节点里的约定一致
    det_t = np.array(det_t)
    det_dx = np.array(det_dx)
    det_dy = np.array(det_dy)

    if len(det_t) < 10:
        sys.exit('检测帧太少')

    # ---------- 复现 VisionServo 的速度估计 ----------
    wx = np.zeros(len(det_t))
    wy = np.zeros(len(det_t))
    vx_f = np.zeros(len(det_t))
    vy_f = np.zeros(len(det_t))
    has_prev = False
    prev_wx = prev_wy = prev_t = 0.0
    kAlpha = args.k_alpha

    oi = 0
    for i in range(len(det_t)):
        t = det_t[i]
        # 取该检测时刻之前的最后一个 odom(节点里用的就是这个)
        while oi + 1 < len(od_t) and od_t[oi + 1] <= t:
            oi += 1
        x, y, yaw = od_x[oi], od_y[oi], od_yaw[oi]
        # 和 VisionServo 完全一致的公式
        wx[i] = x + math.cos(yaw) * det_dx[i] - math.sin(yaw) * det_dy[i]
        wy[i] = y + math.sin(yaw) * det_dx[i] + math.cos(yaw) * det_dy[i]

        if has_prev:
            dt = t - prev_t
            if 1e-3 < dt < 0.5:
                vx_f[i] = kAlpha * ((wx[i] - prev_wx) / dt) + (1 - kAlpha) * vx_f[i - 1]
                vy_f[i] = kAlpha * ((wy[i] - prev_wy) / dt) + (1 - kAlpha) * vy_f[i - 1]
            else:
                vx_f[i], vy_f[i] = vx_f[i - 1], vy_f[i - 1]
        prev_wx, prev_wy, prev_t = wx[i], wy[i], t
        has_prev = True

    est_speed = np.hypot(vx_f, vy_f)

    # ---------- 停机坪真值(NED) ----------
    # ENU 圆心 -> NED: ned_x = enu_y, ned_y = enu_x
    cx_ned, cy_ned = PAD_CY, PAD_CX
    omega = PAD_SPEED / PAD_R
    # 真值速度大小恒为 PAD_SPEED,方向随相位变化
    # 相位用 wx/wy 相对圆心的位置反推
    ang = np.arctan2(wy - cy_ned, wx - cx_ned)
    true_vx = -omega * PAD_R * np.sin(ang)
    true_vy = omega * PAD_R * np.cos(ang)

    # ---------- 统计 ----------
    t0 = det_t[0]
    tt = det_t - t0
    # 只看起飞稳定后的段
    keep = tt > 10
    print()
    print('=== 速度估计对比(起飞 10s 之后,共 %d 个样本) ===' % keep.sum())
    print('真实平台速度:  恒为 %.3f m/s' % PAD_SPEED)
    print('估计速度 中位: %.3f m/s' % np.median(est_speed[keep]))
    print('估计速度 均值: %.3f m/s' % np.mean(est_speed[keep]))
    print('估计速度 最小/最大: %.3f / %.3f m/s'
          % (est_speed[keep].min(), est_speed[keep].max()))
    print()
    ratio = np.median(est_speed[keep]) / PAD_SPEED
    print('估计/真实 幅值比(中位): %.2f x' % ratio)

    # 方向相关系数:估计速度方向 vs 真实速度方向
    dot = vx_f[keep] * true_vx[keep] + vy_f[keep] * true_vy[keep]
    denom = est_speed[keep] * PAD_SPEED
    cosang = np.where(denom > 1e-6, dot / denom, 0.0)
    print('估计速度与真值方向的 cos(夹角) 均值: %.2f  (1=同向, 0=垂直, -1=反向)'
          % np.mean(cosang))

    # ---------- 画图 ----------
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)

    axes[0].plot(tt, wx, '.', ms=2, label='wx_ (reconstructed, NED x)')
    axes[0].plot(tt, wy, '.', ms=2, label='wy_ (reconstructed, NED y)')
    axes[0].set_ylabel('world pos (m)')
    axes[0].set_title('%s  -  VisionServo 速度估计验证' % os.path.basename(bag.rstrip('/')))
    axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)

    axes[1].plot(tt, est_speed, lw=0.8, label='|v_f| estimated')
    axes[1].axhline(PAD_SPEED, color='r', ls='--', lw=1.2,
                    label='true pad speed = %.2f m/s' % PAD_SPEED)
    axes[1].set_ylabel('speed (m/s)')
    axes[1].legend(fontsize=8); axes[1].grid(alpha=0.3)

    axes[2].plot(tt[keep], cosang, lw=0.8, label='cos(angle to true velocity)')
    axes[2].axhline(1.0, color='r', ls='--', lw=1, label='perfect direction')
    axes[2].axhline(0.0, color='k', ls=':', lw=1)
    axes[2].set_ylabel('direction match')
    axes[2].set_xlabel('time since first detection (s)')
    axes[2].legend(fontsize=8); axes[2].grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print('图已保存:', args.out)


if __name__ == '__main__':
    main()
