#!/usr/bin/env python3
"""固定口径的控制器回归度量脚本（Stage 0 基线 & 方案 2 验收共用）。

口径（固定，不再随分析脚本变化）：
  - 阶段切分全部来自 bag 的 /rosout 时间戳：
      DESC  : "跟踪稳定,开始下降" -> "到达可见高度"
      HOLD  : "到达可见高度"       -> "低空跟踪稳定"
      FINAL : "低空跟踪稳定"       -> "到达末段高度"
      LAND  : "到达末段高度" 起固定 3.5 s
  - 水平误差 = hypot(setpoint_x - odom_x, setpoint_y - odom_y) * 100 (cm)，
    其中 odom_x/odom_y 由 /fmu/out/vehicle_odometry 线性插值到
    /fmu/in/trajectory_setpoint 的 bag 时间戳（两者都在 PX4 NED 系）。
  - LAND 阶段节点已停发 setpoint，因此以交接前最后一帧有效 setpoint 作为
    “保持目标”，在 LAND 窗口内与 odom 采样比较（口径固定，脚本内唯一例外）。
  - 每个阶段输出 n / med / p95 / max；多个 bag 时额外输出“各 bag 中位数的均值”。

用法:
  source /opt/ros/foxy/setup.bash && source install/setup.bash
  python3 tools/analysis/compare_ctrl_baseline.py <bag_dir> [<bag_dir> ...]
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cdr import open_db  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rcl_interfaces.msg import Log  # noqa: E402
from px4_msgs.msg import VehicleOdometry, TrajectorySetpoint  # noqa: E402

PHASES = [
    ("DESC", "跟踪稳定,开始下降", "到达可见高度"),
    ("HOLD", "到达可见高度", "低空跟踪稳定"),
    ("FINAL", "低空跟踪稳定", "到达末段高度"),
]
LAND_WINDOW_SEC = 3.5
LAND_START_KEY = "到达末段高度"


def first_log_time(logs, key, after=None):
    for t, msg in logs:
        if key in msg and (after is None or t >= after):
            return t
    return None


def compute_stats(times, err):
    if len(err) == 0:
        return None
    return {
        "n": int(len(err)),
        "med": float(np.median(err)),
        "p95": float(np.percentile(err, 95)),
        "max": float(np.max(err)),
    }


def analyze_bag(bag_dir):
    con = open_db(bag_dir)
    topics = dict(con.execute("select id, name from topics"))
    rows = con.execute(
        "select topic_id, timestamp, data from messages order by timestamp"
    ).fetchall()

    logs = []
    odom_t, odom_xy = [], []
    sp_t, sp_xy = [], []
    for tid, t, data in rows:
        name = topics.get(tid, "")
        tt = t / 1e9
        if name == "/rosout":
            m = deserialize_message(data, Log)
            logs.append((tt, m.msg))
        elif name == "/fmu/out/vehicle_odometry":
            m = deserialize_message(data, VehicleOdometry)
            odom_t.append(tt)
            odom_xy.append((float(m.position[0]), float(m.position[1])))
        elif name == "/fmu/in/trajectory_setpoint":
            m = deserialize_message(data, TrajectorySetpoint)
            x, y = float(m.position[0]), float(m.position[1])
            if math.isfinite(x) and math.isfinite(y):
                sp_t.append(tt)
                sp_xy.append((x, y))

    result = {"bag": os.path.abspath(bag_dir), "phases": {}, "missing": []}
    if len(sp_t) == 0 or len(odom_t) == 0:
        result["missing"].append("no setpoint or odom messages")
        return result

    sp_t = np.asarray(sp_t, dtype=float)
    sp_x = np.asarray([p[0] for p in sp_xy], dtype=float)
    sp_y = np.asarray([p[1] for p in sp_xy], dtype=float)
    od_t = np.asarray(odom_t, dtype=float)
    od_x = np.asarray([p[0] for p in odom_xy], dtype=float)
    od_y = np.asarray([p[1] for p in odom_xy], dtype=float)

    # 同 bag 时间戳插值；bag 已按 timestamp 排序，保留排序以保证可复现。
    order_sp = np.argsort(sp_t, kind="mergesort")
    sp_t, sp_x, sp_y = sp_t[order_sp], sp_x[order_sp], sp_y[order_sp]
    order_od = np.argsort(od_t, kind="mergesort")
    od_t, od_x, od_y = od_t[order_od], od_x[order_od], od_y[order_od]

    # 按时间顺序配对，避免中途重捕产生第二次同名阶段日志时把起止配错。
    t_desc = first_log_time(logs, "跟踪稳定,开始下降")
    t_hold = first_log_time(logs, "到达可见高度", t_desc)
    t_final = first_log_time(logs, "低空跟踪稳定", t_hold)
    t_land = first_log_time(logs, LAND_START_KEY, t_final)
    phase_t = {
        "DESC": (t_desc, t_hold),
        "HOLD": (t_hold, t_final),
        "FINAL": (t_final, t_land),
    }
    for name, _, _ in PHASES:
        t0, t1 = phase_t[name]
        if t0 is None or t1 is None or t1 <= t0:
            result["missing"].append("%s timestamp missing" % name)
            result["phases"][name] = None
            continue
        sel = (sp_t >= t0) & (sp_t < t1)
        if not np.any(sel):
            result["missing"].append("%s no setpoint" % name)
            result["phases"][name] = None
            continue
        tsel = sp_t[sel]
        ox = np.interp(tsel, od_t, od_x)
        oy = np.interp(tsel, od_t, od_y)
        err = np.hypot(sp_x[sel] - ox, sp_y[sel] - oy) * 100.0
        result["phases"][name] = compute_stats(tsel, err)

    if t_land is None:
        result["missing"].append("LAND timestamp missing")
        result["phases"]["LAND"] = None
    else:
        # LAND 阶段不再发 setpoint：保持交接前最后一帧有效 setpoint 作为目标。
        before = sp_t <= t_land
        if not np.any(before):
            result["missing"].append("LAND no setpoint before handoff")
            result["phases"]["LAND"] = None
        else:
            last_idx = int(np.nonzero(before)[0][-1])
            tx, ty = sp_x[last_idx], sp_y[last_idx]
            sel = (od_t >= t_land) & (od_t <= t_land + LAND_WINDOW_SEC)
            if not np.any(sel):
                result["missing"].append("LAND no odom")
                result["phases"]["LAND"] = None
            else:
                tsel = od_t[sel]
                err = np.hypot(tx - od_x[sel], ty - od_y[sel]) * 100.0
                result["phases"]["LAND"] = compute_stats(tsel, err)
    return result


def fmt_stat(s):
    if s is None:
        return "n=0 med=n/a p95=n/a max=n/a"
    return "n=%d med=%.2f p95=%.2f max=%.2f" % (
        s["n"], s["med"], s["p95"], s["max"])


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    results = [analyze_bag(p) for p in argv[1:]]

    for r in results:
        print(r["bag"])
        for name in ["DESC", "HOLD", "FINAL", "LAND"]:
            print("  %-5s %s" % (name, fmt_stat(r["phases"].get(name))))
        if r["missing"]:
            print("  MISSING: " + "; ".join(r["missing"]))

    if len(results) > 1:
        print("\n各 bag 中位数均值 (cm):")
        for name in ["DESC", "HOLD", "FINAL", "LAND"]:
            vals = [r["phases"][name]["med"] for r in results
                    if r["phases"].get(name) is not None]
            if vals:
                print("  %-5s mean_med=%.2f (n_bags=%d)" % (
                    name, float(np.mean(vals)), len(vals)))
            else:
                print("  %-5s mean_med=n/a" % name)
    return 0 if all(not r["missing"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
