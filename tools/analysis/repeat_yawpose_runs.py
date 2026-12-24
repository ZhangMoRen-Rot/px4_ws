#!/usr/bin/env python3
"""自动化重复 headless 降落测试：不同初始相位/速度/半径。
用法: python3 repeat_yawpose_runs.py START END   # 运行 configs[START:END]
每个 run 约 80s，结束后恢复 world 文件。
输出目录: $REPEAT_OUT（默认 /tmp/opencode/repeat_yawpose）
"""
import math, json, os, re, shutil, signal, subprocess, sys, time, glob

WS = os.path.expanduser('~/px4_ws')
WORLD = os.path.join(WS, 'worlds/car_circle.world')
OUT = os.environ.get('REPEAT_OUT', '/tmp/opencode/repeat_yawpose')
os.makedirs(OUT, exist_ok=True)

# phase_deg, radius_m, speed_mps
CFGS = [
    (0,   0.50, 0.15),
    (90,  0.50, 0.15),
    (180, 0.50, 0.15),
    (270, 0.50, 0.15),
    (45,  0.50, 0.20),
    (225, 0.50, 0.20),
    (135, 0.50, 0.10),
    (315, 0.50, 0.10),
    (30,  0.40, 0.15),
    (210, 0.40, 0.15),
]
CX, CY = 1.01, 2.60

def sh(cmd, timeout=30):
    return subprocess.run(cmd, shell=True, text=True, capture_output=True, timeout=timeout)

def tmux_send(win, text):
    r = sh(f'tmux send-keys -t sim:{win} {json.dumps(text)} C-m')
    if r.returncode != 0:
        print('tmux send error', r.stderr, flush=True)

def run_one(idx, phase, R, speed):
    theta = math.radians(phase)
    x, y = CX + R * math.cos(theta), CY + R * math.sin(theta)
    yaw = theta + math.pi / 2.0
    world = open(WORLD).read()
    new = re.sub(r'<name>turtlebot3_waffle</name>\s*<pose>[^<]+</pose>',
                 f'<name>turtlebot3_waffle</name>\n      <pose>{x:.6f} {y:.6f} 0.05 0 0 {yaw:.6f}</pose>',
                 world)
    if new == world:
        raise RuntimeError('world pose substitution failed')
    open(WORLD, 'w').write(new)
    sh(f'cd {WS} && ./stop_sim.sh >/dev/null 2>&1 || true', 30)
    r = sh(f'cd {WS} && ./run_sim.sh --headless --car', 30)
    time.sleep(8)
    tmux_send('win1', f'python3 {WS}/tools/move_pad.py --ros-args -p speed:={speed:.3f} -p radius:={R:.3f}')
    time.sleep(1)
    tmux_send('win2', f'bash {WS}/tools/record.sh')
    time.sleep(1)
    tmux_send('win3', 'DISPLAY= ros2 launch px4_try mini_circle.launch.py takeoff_height:=4.0')
    t0 = time.time()
    time.sleep(70)
    tmux_send('win3', '\x03')
    time.sleep(1)
    tmux_send('win2', '\x03')
    time.sleep(1)
    tmux_send('win1', '\x03')
    time.sleep(1)
    sh(f'cd {WS} && ./stop_sim.sh >/dev/null 2>&1 || true', 30)
    bag = max(glob.glob(os.path.join(WS, 'bags', '*')), key=os.path.getmtime)
    rec = {'idx': idx, 'phase': phase, 'radius': R, 'speed': speed, 'bag': bag,
           'duration': time.time() - t0}
    with open(os.path.join(OUT, f'run_{idx:02d}.json'), 'w') as f:
        json.dump(rec, f, indent=2)
    print(json.dumps(rec), flush=True)
    return rec

def main():
    start = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    end = int(sys.argv[2]) if len(sys.argv) > 2 else len(CFGS)
    backup = open(WORLD).read()
    try:
        for idx in range(start, min(end, len(CFGS))):
            phase, R, speed = CFGS[idx]
            print(f'=== run {idx}: phase={phase} R={R} v={speed} ===', flush=True)
            run_one(idx, phase, R, speed)
    finally:
        open(WORLD, 'w').write(backup)
        sh(f'cd {WS} && ./stop_sim.sh >/dev/null 2>&1 || true', 30)
        print('world restored', flush=True)

if __name__ == '__main__':
    main()
