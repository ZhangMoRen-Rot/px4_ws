#!/usr/bin/env bash
# L19 · 一键启动仿真全套
#
# 一条命令起 4 个窗口：gazebo / agent / tf / shell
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
tmux new-session -d -s "$SESSION" -n gazebo \
    "cd $PX4_DIR && make px4_sitl gazebo-classic_iris_rplidar"

tmux new-window -t "$SESSION" -n agent \
    "$AGENT udp4 -p 8888"

# TF 窗口：三条静态 TF 后台跑，tf_broadcaster 前台跑
tmux new-window -t "$SESSION" -n tf \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; \
     ros2 run tf2_ros static_transform_publisher 0 0 0.1 0 0 0 base_link rplidar_link & \
     ros2 run tf2_ros static_transform_publisher -0.159 -0.044 0.045 0 0 0 base_link camera_link & \
     ros2 run tf2_ros static_transform_publisher 1.01 0.98 0.04 0 0 0 world local_origin & \
     ros2 run px4_practice tf_broadcaster --ros-args -p use_sim_time:=true"

# 空闲窗口：source 好环境，直接能敲命令
tmux new-window -t "$SESSION" -n shell \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux select-window -t "$SESSION:gazebo"

echo "已启动 4 个窗口：gazebo / agent / tf / shell"
echo "接入： tmux attach -t $SESSION"
echo "关闭： tmux kill-session -t $SESSION"
