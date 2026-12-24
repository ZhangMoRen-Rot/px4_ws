#!/usr/bin/env python3
"""离线回放：固定 /aruco/pose 原始输入，只换 alpha-beta-gamma 参数。

用途：在不改 src/、不启动仿真、不播放 bag 的前提下，评估 gamma 对速度估计的影响。
约束：
  - 只读取 bag（sqlite3 immutable=1，兼容缺 metadata.yaml 的 1212_1156）；
  - 复刻 src/px4_try/src/vision_servo.cpp 的 α-β 逻辑（new_sample、dt 门、jump 门、
    kMaxVel 限幅），新增加速度状态 acc += gamma * r / dt^2；
  - 复刻 10 Hz tick 采样：每个 tick 只在有新的 /aruco/pose 时才喂给滤波器
    （节点就是这样做的：detection_seq_ 变了才 new_sample=True）；
  - 真值取 /gazebo/model_states 里 aruco_pad 的位置，在稳定段内拟合圆得到 ω、R，
    用解析速度 v_true = ω×R 做参照（独立于滤波器输出）；
  - 自检：gamma=0 时本脚本的速度输出应接近 bag 里录下的 setpoint 前馈速度
    （/fmu/in/trajectory_setpoint 的 velocity 字段），偏差大说明复刻有误。

用法：
    python3 -B tools/replay_abg.py --bag bags/1212_1156 \
        --gammas 0,0.002,0.005,0.008,0.01,0.015,0.02 --out analysis/abg_replay.json
"""
import argparse
import glob
import json
import math
import os
import sqlite3
import struct

import numpy as np

# 与 src/px4_try/include/px4_try/vision_servo.hpp 一致
K_MAX_VEL = 0.5
K_AB_ALPHA = 0.5
K_AB_BETA = 0.12

# 与 src/px4_try/src/vision_servo.cpp 一致
DT_MIN = 0.02
DT_MAX = 0.5
JUMP_K = 0.45
JUMP_B = 0.03


# ---------- CDR 读取（rosbag2 原始消息，与 plot_track_error.py 同风格） ----------

def _align(off, n):
    return off + ((n - ((off - 4) % n)) % n)


def read_str(b, off):
    off = _align(off, 4)
    ln = struct.unpack_from('<I', b, off)[0]
    off += 4
    s = b[off:off + max(ln - 1, 0)].decode('utf-8', 'ignore')
    off += ln
    return s, off


def parse_tf_message(b):
    off = _align(4, 4)
    n = struct.unpack_from('<I', b, off)[0]
    off += 4
    out = []
    for _ in range(n):
        off = _align(off, 4)
        sec = struct.unpack_from('<i', b, off)[0]
        off += 4
        nsec = struct.unpack_from('<I', b, off)[0]
        off += 4
        parent, off = read_str(b, off)
        child, off = read_str(b, off)
        off = _align(off, 8)
        tr = struct.unpack_from('<3d', b, off)
        off += 24
        off = _align(off, 8)
        q = struct.unpack_from('<4d', b, off)
        off += 32
        out.append((sec + nsec * 1e-9, parent, child, np.array(tr), np.array(q)))
    return out


def parse_pose(b):
    """geometry_msgs/PoseStamped -> (stamp_s, frame, (x,y,z))"""
    off = _align(4, 4)
    sec = struct.unpack_from('<i', b, off)[0]
    off += 4
    nsec = struct.unpack_from('<I', b, off)[0]
    off += 4
    frame, off = read_str(b, off)
    off = _align(off, 8)
    x, y, z = struct.unpack_from('<3d', b, off)
    return sec + nsec * 1e-9, frame, np.array([x, y, z])


def parse_odom(b):
    """px4_msgs/VehicleOdometry -> (x,y,z) NED"""
    off = _align(4 + 8 + 8 + 1 + 3, 4)
    x, y, z = struct.unpack_from('<3f', b, off)
    return np.array([x, y, z], dtype=float)


def parse_setpoint(b):
    """px4_msgs/TrajectorySetpoint -> (x,y,z, vx,vy,vz)"""
    off = 4
    off = _align(off, 8)  # uint64 timestamp
    off += 8
    p = struct.unpack_from('<3f', b, off)
    off += 12
    v = struct.unpack_from('<3f', b, off)
    return np.array(p), np.array(v)


def parse_model_states(b):
    off = _align(4, 4)
    n = struct.unpack_from('<I', b, off)[0]
    off += 4
    names = []
    for _ in range(n):
        name, off = read_str(b, off)
        names.append(name)
    off = _align(off, 4)
    m = struct.unpack_from('<I', b, off)[0]
    off += 4
    off = _align(off, 8)
    poses = []
    for _ in range(m):
        poses.append(struct.unpack_from('<7d', b, off))
        off += 56
    return names, poses


def parse_clock(b):
    sec = struct.unpack_from('<i', b, 4)[0]
    nsec = struct.unpack_from('<I', b, 8)[0]
    return sec + nsec * 1e-9


def quat_to_R(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_bag(bag):
    paths = sorted(glob.glob(os.path.join(bag, '*.db3')))
    if not paths:
        raise SystemExit('bag 目录里没有 .db3: %s' % bag)
    con = sqlite3.connect('file:%s?immutable=1' % paths[0], uri=True)
    cur = con.cursor()
    tid = dict((n, i) for i, n in cur.execute('SELECT id, name FROM topics'))

    def rows(topic):
        if topic not in tid:
            return []
        cur.execute('SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
                    (tid[topic],))
        return cur.fetchall()

    data = {
        'pose': [(t / 1e9, *parse_pose(b)) for t, b in rows('/aruco/pose')],
        'tf': [x for t, b in rows('/tf') for x in parse_tf_message(b)],
        'tf_static': [x for t, b in rows('/tf_static') for x in parse_tf_message(b)],
        'odom': [(t / 1e9, parse_odom(b)) for t, b in rows('/fmu/out/vehicle_odometry')],
        'setpoint': [(t / 1e9, *parse_setpoint(b)) for t, b in rows('/fmu/in/trajectory_setpoint')],
        'model_states': [(t / 1e9, *parse_model_states(b))
                         for t, b in rows('/gazebo/model_states')],
        'clock': [(t / 1e9, parse_clock(b)) for t, b in rows('/clock')],
    }
    con.close()
    return data


# ---------- 标记世界坐标重建（与 marker_get() 同构） ----------

def build_tf_interp(static_map, tf_list):
    """static_map: (parent,child) -> (t,q)。tf_list: local_origin<-base_link。

    返回函数 tf_at(stamp_s) -> (t, R) 或 None。
    """
    store = {}
    for stamp, parent, child, t, q in tf_list:
        if parent == 'local_origin' and child == 'base_link':
            store[stamp] = (t, q)
    stamps = np.array(sorted(store))
    if len(stamps) == 0:
        raise SystemExit('没有 local_origin<-base_link 动态 TF')

    def tf_at(s):
        k = np.searchsorted(stamps, s, side='right')
        if k <= 0:
            return None
        if k >= len(stamps):
            t, q = store[stamps[-1]]
            return t, quat_to_R(q)
        t0, q0 = store[stamps[k - 1]]
        t1, q1 = store[stamps[k]]
        if stamps[k] - stamps[k - 1] > 0.6:
            return None
        w = (s - stamps[k - 1]) / (stamps[k] - stamps[k - 1])
        # 线性插平移、归一化插四元数（相邻帧姿态变化很小）
        q = (1 - w) * q0 + w * q1
        q = q / np.linalg.norm(q)
        return (1 - w) * t0 + w * t1, quat_to_R(q)
    return tf_at


def marker_world(pose_list, base_from_cam, tf_at):
    tr, Rbc = base_from_cam
    out = []
    for bag_t, stamp, frame, p_cam in pose_list:
        got = tf_at(stamp)
        if got is None:
            continue
        t_tf, R_tf = got
        p_base = Rbc @ p_cam + tr
        p_local_enu = R_tf @ p_base + t_tf
        # local_origin(ENU) -> NED（与节点 marker_get 同：wx=ENU y, wy=ENU x）
        out.append((stamp, float(p_local_enu[1]), float(p_local_enu[0])))
    return out


# ---------- α-β(-γ) 复刻 ----------

def emu_filter(samples, ticks, gammas, alpha=K_AB_ALPHA, beta=K_AB_BETA):
    """samples: [(stamp, wx, wy)] 已按 stamp 升序；ticks: bag 时间(升序)。

    每个 tick 取 bag_t<=tick 的最新一帧，若比上次喂的新则喂入。
    返回 dict gamma -> (tick_t, stamp, wx, wy, fx, fy, vx, vy)。
    """
    st = np.array([s[0] for s in samples]) if samples else np.array([])

    def latest_index(t):
        k = np.searchsorted(st, t, side='right')
        return k - 1 if k > 0 else -1

    res = {}
    for g in gammas:
        fx = fy = vx = vy = ax = ay = 0.0
        fed = -1
        rows = []
        last_stamp = None
        prev_wx = prev_wy = 0.0
        for tick in ticks:
            idx = latest_index(tick)
            if idx < 0:
                continue
            stamp, wx, wy = samples[idx]
            if idx != fed:
                if last_stamp is None:
                    fx, fy = wx, wy
                    ax = ay = 0.0
                    last_stamp = stamp
                    prev_wx, prev_wy = wx, wy
                else:
                    dt = stamp - last_stamp
                    if DT_MIN < dt < DT_MAX:
                        jump = math.hypot(wx - prev_wx, wy - prev_wy)
                        jump_limit = JUMP_K * dt + JUMP_B
                        ppx = fx + vx * dt + 0.5 * ax * dt * dt
                        ppy = fy + vy * dt + 0.5 * ay * dt * dt
                        vpx = vx + ax * dt
                        vpy = vy + ay * dt
                        if jump < jump_limit:
                            rx = wx - ppx
                            ry = wy - ppy
                            fx = ppx + alpha * rx
                            fy = ppy + alpha * ry
                            vx = vpx + beta * rx / dt
                            vy = vpy + beta * ry / dt
                            ax += g * rx / (dt * dt)
                            ay += g * ry / (dt * dt)
                        else:
                            fx, fy = wx, wy
                            ax = ay = 0.0
                    prev_wx, prev_wy = wx, wy
                    last_stamp = stamp
                vx = min(max(vx, -K_MAX_VEL), K_MAX_VEL)
                vy = min(max(vy, -K_MAX_VEL), K_MAX_VEL)
                fed = idx
            rows.append((tick, stamp, wx, wy, fx, fy, vx, vy))
        res[g] = np.array(rows) if rows else np.zeros((0, 8))
    return res


def complex_amp1(t, y, w):
    """单轴信号 y(t) 在频率 w 处的复幅值 Z = a - j*b（y ≈ a cos(wt) + b sin(wt)）。"""
    M = np.c_[np.cos(w * t), np.sin(w * t), np.ones(len(t))]
    c, *_ = np.linalg.lstsq(M, y, rcond=None)
    return c[0] - 1j * c[1]


def circle_fit(x, y):
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]
    b = x ** 2 + y ** 2
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = sol[0], sol[1]
    R = math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0))
    return cx, cy, R


def complex_amp(t, vx, vy, w):
    """对复信号 v=vx+j*vy 拟合 v = C*e^{jwt}（含常数项），返回 C。

    C 的相位就是速度矢量的相位：圆运动下 v = R*w*e^{j(wt+90°)}。
    """
    M = np.c_[np.cos(w * t), np.sin(w * t), np.ones(len(t))]
    c_x, *_ = np.linalg.lstsq(M, vx, rcond=None)
    c_y, *_ = np.linalg.lstsq(M, vy, rcond=None)
    # vx = a cos + b sin -> phasor a - j b；vy 同理；合成 C = Zx + j*Zy
    Zx = c_x[0] - 1j * c_x[1]
    Zy = c_y[0] - 1j * c_y[1]
    return Zx + 1j * Zy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', default='bags/1212_1156')
    ap.add_argument('--gammas', default='0,0.002,0.005,0.008,0.01,0.015,0.02')
    ap.add_argument('--out', default='')
    ap.add_argument('--tstart', type=float, default=10.0,
                    help='稳定段起点：相对第一帧 /aruco/pose 的秒数')
    ap.add_argument('--tend', type=float, default=168.0,
                    help='稳定段终点：相对第一帧 /aruco/pose 的秒数')
    args = ap.parse_args()

    data = load_bag(args.bag)

    # 静态外参 base_link <- camera_down_link
    base_from_cam = None
    for stamp, parent, child, t, q in data['tf_static']:
        if parent == 'base_link' and child == 'camera_down_link':
            base_from_cam = (t, quat_to_R(q))
    if base_from_cam is None:
        raise SystemExit('缺 base_link<-camera_down_link 静态外参')

    tf_at = build_tf_interp(None, data['tf'])
    samples = marker_world(data['pose'], base_from_cam, tf_at)
    if not samples:
        raise SystemExit('pose 重建为空')
    print('bag: %s' % args.bag)
    print('pose 帧 %d -> 重建成功 %d' % (len(data['pose']), len(samples)))
    print('pose stamp range: %.3f .. %.3f s (sim)'
          % (samples[0][0], samples[-1][0]))

    # 真值：目标位置（world ENU）与时钟映射。
    # 旧实验是静态 aruco_pad 瞬移，新实验是 turtlebot3_waffle 小车（兼容旧 aruco_cart 名称）。
    pad_idx = None
    target_name = None
    drone_idx = None
    for t_wall, names, poses in data['model_states']:
        for candidate in ('turtlebot3_waffle', 'aruco_cart', 'aruco_pad'):
            if candidate in names:
                target_name = candidate
                pad_idx = names.index(candidate)
                break
        if 'iris_downcam' in names:
            drone_idx = names.index('iris_downcam')
        break
    if pad_idx is None:
        raise SystemExit('model_states 里没有 turtlebot3_waffle / aruco_cart / aruco_pad')
    print('真值模型: %s' % target_name)

    clt = np.array([c[0] for c in data['clock']])
    cls = np.array([c[1] for c in data['clock']])
    o = np.argsort(clt)
    clt, cls = clt[o], cls[o]

    ms_t_wall, ms_sim, pad_xy, drone_alt = [], [], [], []
    for t_wall, names, poses in data['model_states']:
        ms_t_wall.append(t_wall)
        ms_sim.append(np.interp(t_wall, clt, cls))
        pad_xy.append(poses[pad_idx][:2])
        if drone_idx is not None:
            drone_alt.append(poses[drone_idx][2])
    ms_sim = np.array(ms_sim)
    pad_xy = np.array(pad_xy)
    drone_alt = np.array(drone_alt) if drone_alt else None

    # 稳定段：以 pose 时间轴为基准
    t_pose0 = samples[0][0]
    w0 = t_pose0 + args.tstart
    w1 = t_pose0 + args.tend
    m_gt = (ms_sim >= w0) & (ms_sim <= w1)
    if m_gt.sum() < 50:
        raise SystemExit('稳定段真值样本太少')

    cx, cy, R = circle_fit(pad_xy[m_gt, 0], pad_xy[m_gt, 1])
    th = np.unwrap(np.arctan2(pad_xy[m_gt, 1] - cy, pad_xy[m_gt, 0] - cx))
    slope, th0 = np.polyfit(ms_sim[m_gt], th, 1)
    omega = abs(slope)
    rr = np.hypot(pad_xy[m_gt, 0] - cx, pad_xy[m_gt, 1] - cy)
    v_true = omega * R
    print('稳定段 %.1f..%.1f s (pose 相对 %.0f..%.0f s), %d 条真值' %
          (w0, w1, args.tstart, args.tend, m_gt.sum()))
    print('pad 真值: 圆心 (%.4f, %.4f) R %.4f m, omega %.4f rad/s, 径向残差 std %.3f mm, v=%.4f m/s'
          % (cx, cy, R, slope, (rr - R).std() * 1000, v_true))

    # ticks: 节点 tick 是 10 Hz wall timer，bag 里 /fmu/in/trajectory_setpoint 的
    # bag 时间戳正好是每个 tick；但 samples 用仿真时钟（图像 header stamp），
    # 必须先映射到同一时钟再喂给 emu_filter。
    sp_bag_t = np.array([t for t, p, v in data['setpoint']])
    if len(sp_bag_t) < 10:
        ticks_sim = np.sort(samples[0][0] +
                            np.arange(0, samples[-1][0] - samples[0][0], 0.1))
    else:
        ticks_sim = np.sort(np.interp(sp_bag_t, clt, cls))
    ticks = ticks_sim

    gammas = [float(x) for x in args.gammas.split(',')]
    res = emu_filter(samples, ticks, gammas)

    # 自检：gamma=0 的 v 输出 vs bag 里录下的 setpoint 前馈速度
    sp_t = sp_bag_t
    sp_vx = np.array([v[0] for t, p, v in data['setpoint']])
    sp_vy = np.array([v[1] for t, p, v in data['setpoint']])
    r0 = res[gammas[0]]
    sim_t_ticks = np.interp(sp_t, clt, cls)
    ok = ~np.isnan(sp_vx) & ~np.isnan(sp_vy)
    vt = r0[:, 0]                      # tick 时间（已是仿真时）
    vx_at_sp = np.interp(sim_t_ticks, vt, r0[:, 6])
    vy_at_sp = np.interp(sim_t_ticks, vt, r0[:, 7])
    mm = ok & (sim_t_ticks >= w0) & (sim_t_ticks <= w1)
    dx = vx_at_sp[mm] - sp_vx[mm]
    dy = vy_at_sp[mm] - sp_vy[mm]
    print('自检(gamma=0): 与 bag 录制前馈速度对比 n=%d, 中位 |dx| %.4f, |dy| %.4f m/s, p95 %.4f m/s'
          % (mm.sum(), np.median(np.abs(dx)), np.median(np.abs(dy)),
             np.percentile(np.hypot(dx, dy), 95)))
    print('  (残差应远小于 0.05 m/s；偏大说明新样本/tick/时间轴复刻有误)')

    # 每个 gamma 的速度估计 vs 真值
    # 真值速度（解析）：V_true(t) = d/dt (wx, wy)（NED：wx=ENU y, wy=ENU x）
    # theta(t) = th0 + slope*t，ENU: (cx+R cos, cy+R sin)
    print()
    print('%-6s %7s %9s %10s %10s %10s %10s' %
          ('gamma', 'n', 'phase_deg', '|G|', 'err_med', 'err_p95', 'v_est_med'))
    out = {}
    for g in gammas:
        r = res[g]
        if len(r) == 0:
            continue
        t_sim = r[:, 0]            # r 的 tick 已是仿真时间
        m = (t_sim >= w0) & (t_sim <= w1)
        vx = r[m, 6]
        vy = r[m, 7]
        # 真速度在 NED
        tht = th0 + slope * t_sim[m]
        # NED: wx = ENU y = cy + R sin(theta); wy = ENU x = cx + R cos(theta)
        vwx = slope * R * np.cos(tht)
        vwy = -slope * R * np.sin(tht)
        # 相位/幅值：NED 是 ENU 的镜像（wx=ENU_y, wy=ENU_x），圆周在 NED 里是顺时针，
        # 所以逐轴拟合（同一正频率），不要拼复数（拼复数会因 w 符号抵消）。
        Zx_est = complex_amp1(t_sim[m], vx, omega)
        Zy_est = complex_amp1(t_sim[m], vy, omega)
        Zx_true = complex_amp1(t_sim[m], vwx, omega)
        Zy_true = complex_amp1(t_sim[m], vwy, omega)
        ratio_x = Zx_est / Zx_true
        ratio_y = Zy_est / Zy_true
        phase = -0.5 * (np.degrees(np.angle(ratio_x)) + np.degrees(np.angle(ratio_y)))
        amp = 0.5 * (abs(ratio_x) + abs(ratio_y))
        err = np.hypot(vx - vwx, vy - vwy)
        # 切向/径向分解（以真值速度方向为切向）
        spd_true = np.hypot(vwx, vwy)
        tx = vwx / spd_true
        ty = vwy / spd_true
        err_t = (vx - vwx) * tx + (vy - vwy) * ty
        rxv = -ty  # radial = rotate tangent by +90
        ryv = tx
        err_r = (vx - vwx) * rxv + (vy - vwy) * ryv
        out[g] = {
            'n': int(m.sum()),
            'phase_deg': float(phase),
            'amp_ratio': float(amp),
            'speed_err_med': float(np.median(err)),
            'speed_err_p95': float(np.percentile(err, 95)),
            'v_est_med': float(np.median(np.hypot(vx, vy))),
            'tang_med': float(np.median(err_t)),
            'rad_med': float(np.median(err_r)),
        }
        print('%-6.3f %7d %9.2f %10.4f %10.4f %10.4f %10.4f'
              % (g, m.sum(), phase, amp, np.median(err), np.percentile(err, 95),
                 np.median(np.hypot(vx, vy))))
    print()
    print('（tang_med / rad_med 为切向/径向分量中位数，用于对照既有误差分解）')
    for g, v in out.items():
        print('gamma=%.3f  tang_med %+.4f  rad_med %+.4f m/s' % (g, v['tang_med'], v['rad_med']))

    if args.out:
        os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
        with open(args.out, 'w') as f:
            json.dump({'bag': args.bag, 'R': R, 'omega': omega, 'slope': slope,
                       'window': [w0, w1], 'gammas': out}, f, indent=2)
        print('已写 %s' % args.out)


if __name__ == '__main__':
    main()
