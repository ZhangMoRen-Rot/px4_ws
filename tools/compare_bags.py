#!/usr/bin/env python3
"""把多份 bag 的跟踪误差画成对比图。

用法:
    python3 compare_bags.py                      # 自动取 bags/ 下所有
    python3 compare_bags.py bags/a bags/b --out x.png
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_track_error import (apply, parse_odom, parse_pose_stamped,
                              parse_setpoint, parse_tf_message, load)


def analyze(bag):
    rows = load(bag)
    base_from_cam = None
    for _, data in rows('/tf_static'):
        for parent, child, tr, rot in parse_tf_message(data):
            if parent == 'base_link' and child == 'camera_down_link':
                base_from_cam = (parent, child, tr, rot)

    det_t, det_d = [], []
    for bt, data in rows('/aruco/pose'):
        _, p = parse_pose_stamped(data)
        if base_from_cam is not None:
            p = apply(base_from_cam, p)
        det_t.append(bt)
        det_d.append(math.hypot(p[0], -p[1]))
    if not det_t:
        return None

    t0 = det_t[0]
    det_t = [(t - t0) / 1e9 for t in det_t]

    od_t, od_z = [], []
    for bt, data in rows('/fmu/out/vehicle_odometry'):
        od_t.append((bt - t0) / 1e9)
        od_z.append(-parse_odom(data)[2])

    lead_t, lead_v = [], []
    sp = rows('/fmu/in/trajectory_setpoint')
    od = rows('/fmu/out/vehicle_odometry')
    if sp and od:
        oi = 0
        for bt, data in sp:
            s = parse_setpoint(data)
            while oi + 1 < len(od) and od[oi + 1][0] <= bt:
                oi += 1
            o = parse_odom(od[oi][1])
            lead_t.append((bt - t0) / 1e9)
            lead_v.append(math.hypot(s[0] - o[0], s[1] - o[1]))

    return dict(name=os.path.basename(bag.rstrip('/')), det_t=det_t,
                det_d=det_d, od_t=od_t, od_z=od_z,
                lead_t=lead_t, lead_v=lead_v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='*')
    ap.add_argument('--out', default='/tmp/compare.png')
    args = ap.parse_args()

    bags = args.bags or sorted(
        b for b in glob.glob(os.path.expanduser('~/px4_ws/bags/*/'))
        if glob.glob(os.path.join(b, '*.db3')))

    results = [r for r in (analyze(b) for b in bags) if r]
    if not results:
        sys.exit('没有可用的 bag')

    n = len(results)
    fig, axes = plt.subplots(3, 1, figsize=(13, 10), sharex=True)
    colors = plt.cm.tab10.colors

    for i, r in enumerate(results):
        c = colors[i % len(colors)]
        axes[0].plot(r['det_t'], [d * 100 for d in r['det_d']], '.', ms=3,
                     color=c, label=r['name'])
        axes[1].plot(r['od_t'], r['od_z'], lw=1, color=c, label=r['name'])
        if r['lead_t']:
            axes[2].plot(r['lead_t'], r['lead_v'], lw=0.8, color=c, label=r['name'])

    axes[0].axhline(10, color='g', ls='--', lw=1.2, label='arrive_dist = 10 cm')
    axes[0].set_ylabel('tracking error (cm)')
    axes[0].set_title('tracking error comparison across %d bags' % n)
    axes[1].set_ylabel('altitude (m)')
    axes[2].axhline(0.35, color='r', ls='--', lw=1.2, label='kMaxStep = 0.35 m')
    axes[2].set_ylabel('servo lead (m)')
    axes[2].set_xlabel('time since first detection (s)')

    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc='best', fontsize=7, ncol=2)

    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print('图已保存:', args.out)

    print()
    print('%-14s %6s %8s %8s %8s %10s' % (
        'bag', '帧数', '中位cm', '均值cm', '最大cm', 'lead顶上限'))
    for r in results:
        d = sorted(r['det_d'])
        sat = (100.0 * sum(1 for v in r['lead_v'] if v > 0.349) / len(r['lead_v'])
               if r['lead_v'] else 0)
        print('%-14s %6d %8.1f %8.1f %8.1f %9.0f%%' % (
            r['name'], len(d), d[len(d) // 2] * 100,
            sum(d) / len(d) * 100, max(d) * 100, sat))


if __name__ == '__main__':
    main()
