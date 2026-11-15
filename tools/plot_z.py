"""把 ulog 里的高度曲线和水平轨迹画成图。

用法: python3 plot_z.py <xxx.ulg>
输出: /tmp/lastplot.png
"""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pyulog import ULog

# 世界坐标（Gazebo ENU：x=东, y=北）
MARKER_WORLD_ENU = (0.6, 0.4)     # landing.world:21 里 aruco_pad 的 pose
SPAWN_WORLD_ENU = (1.01, 0.98)    # sitl_run.sh 里 gz model 的 -x -y


def marker_in_local(px0, py0):
    """算出标记在 PX4 本地坐标系里的位置。

    PX4 本地坐标的原点既不是 world 原点、也不是出生点（有固定偏移），
    但起飞前飞机就停在出生点，所以日志第一个采样点 = 出生点的本地坐标。
    标记相对出生点的世界偏移已知，加上去就得到了本地坐标。
    """
    d_enu = (MARKER_WORLD_ENU[0] - SPAWN_WORLD_ENU[0],
             MARKER_WORLD_ENU[1] - SPAWN_WORLD_ENU[1])
    # ENU -> NED: x=北(=ENU 的 y), y=东(=ENU 的 x)
    return (px0 + d_enu[1], py0 + d_enu[0])


def main(path):
    ulog = ULog(path)
    d = ulog.get_dataset('vehicle_local_position')
    # timestamp 是 uint64，直接相减遇到"更早的样本"会回绕成天文数字，先转 int64
    ts = d.data['timestamp'].astype('int64')
    t0 = ts[0]
    t = (ts - t0) / 1e6
    z = d.data['z']
    keep = t >= 0
    t, z = t[keep], z[keep]

    # 仿真真值（不经过 EKF），用来区分"真的沉了"和"估计飘了"
    g = None
    gt_t = gt_z = None
    try:
        g = ulog.get_dataset('vehicle_local_position_groundtruth')
        gts = g.data['timestamp'].astype('int64')
        gt_t = (gts - t0) / 1e6
        gt_z = g.data['z']
        gkeep = gt_t >= 0
        gt_t, gt_z = gt_t[gkeep], gt_z[gkeep]
        if g is not None:
            g = {k: v[gkeep] for k, v in g.data.items()}
    except Exception:
        pass

    # 落地判定时刻（取最后一次 0 -> 1）
    land_t = None
    try:
        ld = ulog.get_dataset('vehicle_land_detected')
        lt = (ld.data['timestamp'].astype('int64') - t0) / 1e6
        lv = ld.data['landed']
        for i in range(1, len(lv)):
            if lv[i] == 1 and lv[i - 1] == 0:
                land_t = lt[i]
    except Exception:
        pass

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 10))

    ax1.plot(t, z, lw=0.8, label='EKF estimate')
    if gt_z is not None:
        ax1.plot(gt_t, gt_z, lw=0.8, ls='--', alpha=0.8, label='ground truth')
    ax1.set_ylabel('z (NED)')
    ax1.set_title(f'{path.split("/")[-1]}  -  vehicle_local_position.z')
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='best', fontsize=8)

    # 降落段：最后一次高度低于 -1m 的时刻往前 3 秒
    air = [i for i, v in enumerate(z) if v < -1.0]
    t_start = t[air[-1]] - 3.0 if air else max(0.0, t[-1] - 15.0)

    ax2.plot(t, z, lw=1.0, label='EKF estimate')
    if gt_z is not None:
        ax2.plot(gt_t, gt_z, lw=1.0, ls='--', alpha=0.8, label='ground truth')
    ax2.set_xlim(max(0.0, t_start), t[-1])
    ax2.set_xlabel('t (s)')
    ax2.set_ylabel('z (NED)')
    ax2.set_title('landing zoom  (positive z = below ground)')
    ax2.grid(True, alpha=0.3)
    ax2.axhline(0, color='k', lw=0.6, ls='--')
    ax2.legend(loc='best', fontsize=8)

    if land_t is not None and land_t > t_start:
        ax2.axvline(land_t, color='r', lw=0.8, ls=':')
        ax2.text(land_t, ax2.get_ylim()[0], ' landed', color='r', fontsize=8)

    # 第三栏：水平轨迹俯视图（北向上，东向右）
    if g is not None:
        px, py = g['x'], g['y']
        pt, plabel = gt_t, 'ground truth'
    else:
        px, py = d.data['x'], d.data['y']
        pt, plabel = t, 'EKF estimate'

    ax3.plot(py, px, lw=1.0, label=plabel)
    marker = marker_in_local(px[0], py[0])
    ax3.plot(marker[1], marker[0], 'r*', ms=15, label='marker')

    # 落点：优先用落地判定时刻，否则用轨迹末点
    if land_t is not None:
        li = min(range(len(pt)), key=lambda i: abs(pt[i] - land_t))
    else:
        li = len(px) - 1
    lx, ly = px[li], py[li]
    ax3.plot(ly, lx, 'ko', ms=6, label='touchdown')

    dx, dy = lx - marker[0], ly - marker[1]
    ax3.text(0.02, 0.98,
             f'offset: dx={dx:+.2f} dy={dy:+.2f}  |d|={(dx * dx + dy * dy) ** 0.5:.2f} m',
             transform=ax3.transAxes, va='top', fontsize=9,
             bbox=dict(fc='w', ec='0.7', alpha=0.85))

    ax3.set_aspect('equal')
    ax3.set_xlabel('y (East, m)')
    ax3.set_ylabel('x (North, m)')
    ax3.set_title('top-down trajectory')
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc='lower right', fontsize=8)

    plt.tight_layout()
    out = '/tmp/lastplot.png'
    plt.savefig(out, dpi=110)
    print(out)


if __name__ == '__main__':
    main(sys.argv[1])
