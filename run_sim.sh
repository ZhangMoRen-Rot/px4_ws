#!/usr/bin/env bash
# L19 · 一键启动仿真全套
#
# 一条命令起 4 个窗口：gazebo / agent / tf / shell
# TF 由 px4_practice 的 tf_bringup.launch.py 启动（4 个独立节点，故障隔离）
# 全部在 tmux 会话 sim 里，关掉终端也不影响运行。
#
# 用法：
#   ~/px4_ws/run_sim.sh          启动
#   tmux attach -t sim           接上去看
#   tmux kill-session -t sim     全部关掉

set -u

PX4_DIR="$HOME/PX4-Autopilot"
WS="$HOME/px4_ws"
SESSION="sim"

AGENT="/opt/px4-dds/bin/MicroXRCEAgent"
if [ ! -x "$AGENT" ]; then
    AGENT="$HOME/ros2-src/Micro-XRCE-DDS-Agent-2.4.2/build/MicroXRCEAgent"
fi

# ---- 1. 清理 3 天前的飞行日志（防 6.7 GB 那种事再发生）----
if [ -d "$PX4_DIR/build" ]; then
    n=$(find "$PX4_DIR/build" -name '*.ulg' -mtime +3 -print -delete 2>/dev/null | wc -l)
    [ "$n" -gt 0 ] && echo "已清理 $n 份 3 天前的飞行日志"
fi

# ---- 2. 已有同名会话就退出，不硬来 ----
if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "会话 $SESSION 已存在。先关掉再跑："
    echo "  tmux kill-session -t $SESSION"
    exit 1
fi

# ---- 3. 建会话（detached，不抢当前终端）----
# 自定义世界：地面上平放一块 ArUco 降落板（model://aruco_pad）
export PX4_SITL_WORLD="$WS/worlds/landing.world"

tmux new-session -d -s "$SESSION" -n gazebo \
    "cd $PX4_DIR && make px4_sitl gazebo-classic_iris_rplidar"

tmux new-window -t "$SESSION" -n agent \
    "$AGENT udp4 -p 8888"

# TF 窗口：4 个节点各自独立（3 静态 + 1 动态），tf_broadcaster 崩了自动重启
#tmux new-window -t "$SESSION" -n tf \
#    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; \
#     ros2 launch px4_practice tf_bringup.launch.py"
#
# 空闲窗口：source 好环境，直接能敲命令
tmux new-window -t "$SESSION" -n shell \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux select-window -t "$SESSION:gazebo"

echo "已启动 4 个窗口：gazebo / agent / tf / shell"
echo "接入： tmux attach -t $SESSION"
echo "关闭： tmux kill-session -t $SESSION"
