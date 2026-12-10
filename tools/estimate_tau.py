#!/usr/bin/env python3
"""从 bag 里估计 PX4 的速度环时间常数 tau_h。

模型:  tau_h * d(v)/dt + v = v_cmd
       => d(v)/dt = (v_cmd - v) / tau_h

做法:
  对每一拍计算 a = d(v)/dt (实际速度的差分),
  和 (v_cmd - v) 做最小二乘拟合,过原点的斜率就是 1/tau_h。

  注意: 这里用 trajectory_setpoint 的 position 序列差分成 "速度指令"。
       因为节点发的是位置设定点,不是速度设定点。
"""
import glob
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_track_error import load, CDR, parse_odom


def parse_setpoint_full(b):
    """TrajectorySetpoint -> (pos3, vel3)"""
    c = CDR(b)
    c.u64()
    pos = (c.f32(), c.f32(), c.f32())
    vel = (c.f32(), c.f32(), c.f32())
    return pos, vel


def main():
    bag = sys.argv[1] if len(sys.argv) > 1 else sorted(
        b for b in glob.glob(os.path.expanduser('~/px4_ws/bags/*/'))
        if glob.glob(os.path.join(b, '*.db3')))[-1]
    print('bag:', bag)
    rows = load(bag)

    # ---- 实际状态: 位置 + 速度 ----
    # VehicleOdometry 的 CDR 布局(body 偏移,基准是封装头之后):
    #   0  timestamp        u64
    #   8  timestamp_sample u64
    #   16 pose_frame       u8
    #   17 padding          3
    #   20 position         f32[3]
    #   32 q                f32[4]
    #   48 velocity_frame   u8      <-- 这个字段容易漏
    #   49 padding          3
    #   52 velocity         f32[3]  <-- 所以速度在 52,不是 48
    import struct
    od_t, od_p, od_v = [], [], []
    for bt, data in rows('/fmu/out/vehicle_odometry'):
        base = 4                      # 跳过 4 字节 CDR 封装头
        p = struct.unpack_from('<3f', data, base + 20)
        v = struct.unpack_from('<3f', data, base + 52)
        od_t.append(bt / 1e9)
        od_p.append(p)
        od_v.append(v)
    od_t = np.array(od_t); od_p = np.array(od_p); od_v = np.array(od_v)

    # ---- 设定点 ----
    sp_t, sp_p = [], []
    for bt, data in rows('/fmu/in/trajectory_setpoint'):
        pos, _ = parse_setpoint_full(data)
        sp_t.append(bt / 1e9)
        sp_p.append(pos)
    sp_t = np.array(sp_t); sp_p = np.array(sp_p)

    print('odom %d 条, setpoint %d 条' % (len(od_t), len(sp_t)))
    if len(od_t) < 100 or len(sp_t) < 50:
        sys.exit('数据不足')

    # ---- 把 setpoint 对齐到 odom 时间轴 ----
    # 对每个 odom 时刻,找最近的 setpoint(前后各一个,线性插值)
    t0 = od_t[0]
    sp_cmd = np.zeros_like(od_p)
    for i, t in enumerate(od_t):
        j = np.searchsorted(sp_t, t)
        if j == 0:
            sp_cmd[i] = sp_p[0]
        elif j >= len(sp_t):
            sp_cmd[i] = sp_p[-1]
        else:
            t_lo, t_hi = sp_t[j - 1], sp_t[j]
            w = (t - t_lo) / (t_hi - t_lo) if t_hi > t_lo else 0.0
            sp_cmd[i] = (1 - w) * sp_p[j - 1] + w * sp_p[j]

    # ---- 设定点的位置差分 -> 速度指令 ----
    dt = np.diff(od_t)
    # 去掉异常间隔
    valid = (dt > 1e-3) & (dt < 0.2)
    v_cmd = np.zeros_like(od_p)
    for i in range(len(od_t) - 1):
        if valid[i]:
            v_cmd[i] = (sp_cmd[i + 1] - sp_cmd[i]) / dt[i]
    v_cmd[-1] = v_cmd[-2]

    # ---- 实际速度的差分 -> 加速度 ----
    a_act = np.zeros_like(od_v)
    for i in range(len(od_t) - 1):
        if valid[i]:
            a_act[i] = (od_v[i + 1] - od_v[i]) / dt[i]
    a_act[-1] = a_act[-2]

    # ---- 只看飞行中:高度 > 1m,且速度指令有变化 ----
    alt = -od_p[:, 2]
    moving = (alt > 1.0) & valid[:, None].squeeze().repeat(1) if False else (alt > 1.0)
    speed_cmd = np.linalg.norm(v_cmd[:, :2], axis=1)
    speed_act = np.linalg.norm(od_v[:, :2], axis=1)

    # 选段:指令速度 > 0.02 m/s(在主动机动)
    mask = moving & (speed_cmd > 0.02) & (speed_cmd < 3.0)

    print('有效样本(高度>1m 且指令速度>0.02): %d' % mask.sum())
    if mask.sum() < 50:
        sys.exit('有效样本不足')

    # ---- 最小二乘: a = (v_cmd - v) / tau  =>  slope = 1/tau ----
    # 用二维,合并 x/y
    err_v = (v_cmd[mask, :2] - od_v[mask, :2]).ravel()
    a = a_act[mask, :2].ravel()

    # 剔除离群点(3倍标准差)
    keep = np.abs(a) < 3 * np.std(a) + 1e-6
    err_v, a = err_v[keep], a[keep]

    # 过原点最小二乘
    slope = np.dot(err_v, a) / np.dot(err_v, err_v)
    tau_h = 1.0 / slope if slope > 1e-6 else float('nan')

    print()
    print('=== 结果 ===')
    print('拟合斜率 1/tau_h = %.3f   (R^2 = %.2f)'
          % (slope, 1 - np.sum((a - slope * err_v) ** 2) / np.sum(a ** 2)))
    print('=> tau_h = %.3f s' % tau_h)
    print()
    print('参考: OpenHUTB 文档用的假设值 0.35 s')
    print('      tau_h 越小,PX4 响应越快,残余误差越小')

    # ---- 画图 ----
    fig, axes = plt.subplots(2, 1, figsize=(11, 8))

    tt = od_t - t0
    axes[0].plot(tt[mask], speed_act[mask], lw=0.8, label='actual speed')
    axes[0].plot(tt[mask], speed_cmd[mask], lw=0.8, alpha=0.6, label='commanded speed')
    axes[0].set_ylabel('speed (m/s)'); axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
    axes[0].set_title('%s  -  tau_h estimation' % os.path.basename(bag.rstrip('/')))

    axes[1].scatter(err_v, a, s=6, alpha=0.4, label='samples')
    xs = np.array([err_v.min(), err_v.max()])
    axes[1].plot(xs, slope * xs, 'r-', lw=1.5,
                 label='fit: slope=1/tau_h=%.2f' % slope)
    axes[1].set_xlabel('v_cmd - v (m/s)')
    axes[1].set_ylabel('dv/dt (m/s^2)')
    axes[1].legend(fontsize=8); axes[1].grid(alpha=0.3)

    fig.tight_layout()
    out = sys.argv[2] if len(sys.argv) > 2 else '/tmp/tau_h.png'
    fig.savefig(out, dpi=110)
    print('图已保存:', out)


if __name__ == '__main__':
    main()
