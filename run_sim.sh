#!/usr/bin/env bash
# 一键启动 PX4 + Gazebo 仿真
#
# 窗口：gazebo(gzserver + gzclient + px4) / agent(uXRCE-DDS) / shell
# 全部在 tmux 会话 sim 里，关掉终端不影响运行。
#
# 用法：
#   ~/px4_ws/run_sim.sh              启动（带 GUI）
#   ~/px4_ws/run_sim.sh --headless   启动，不起 GUI（gzserver 照常跑）
#   ~/px4_ws/run_sim.sh --sw         GUI 用软件渲染（显卡问题时的备选）
#   ~/px4_ws/run_sim.sh --car        使用动态小车目标（worlds/car_circle.world）
#   ~/px4_ws/stop_sim.sh             全部关掉

set -u

PX4_DIR="$HOME/PX4-Autopilot"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$SCRIPT_DIR"
BUILD="$PX4_DIR/build/px4_sitl_default"
SESSION="sim"
MODEL="iris_downcam"

HEADLESS_ENV=""
SOFTWARE_GL=0
USE_CAR=0

for arg in "$@"; do
    case "$arg" in
        --headless) HEADLESS_ENV="HEADLESS=1" ;;
        --sw)       SOFTWARE_GL=1 ;;
        --car)      USE_CAR=1 ;;
        *)          echo "未知参数：$arg（可用：--headless / --sw / --car）"; exit 1 ;;
    esac
done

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
    echo "  ~/px4_ws/stop_sim.sh"
    exit 1
fi

# ---- 3. 清理上次没退干净的进程 ----
# tmux kill-session 只杀 shell，gzserver/px4 是后台子进程会活下来，
# 残留会占住 11345(gazebo master) 和 4560(px4 仿真)，新仿真连到旧 master 就冲突。
leftover=0
for p in gzserver gzclient MicroXRCEAgent; do
    if pgrep -x "$p" >/dev/null 2>&1; then
        pkill -x "$p"
        leftover=1
    fi
done
if pgrep -f 'px4_sitl_default/bin/px4' >/dev/null 2>&1; then
    pkill -f 'px4_sitl_default/bin/px4'
    leftover=1
fi
if [ "$leftover" = 1 ]; then
    echo "已清理残留仿真进程"
    sleep 1
fi

# ---- 4. 清理 OGRE 着色器缓存 ----
# Gazebo 崩溃过之后这个缓存可能写坏，下次起 gzclient 会卡在画面冻住。
if compgen -G "/tmp/gazebo-*-rtshaderlibcache" >/dev/null; then
    rm -rf /tmp/gazebo-*-rtshaderlibcache
    echo "已清理 OGRE 着色器缓存"
fi

# ---- 5. 建会话 ----
# 自定义世界：landing.world 静态板；--car 使用 car_circle.world（turtlebot3_waffle_aruco 车顶固定板）
# 注意：必须写在下面的 tmux 命令字符串里，不能用 export。
#       tmux 新会话继承的是 tmux server 的环境，不是当前 shell 的 export，
#       server 已存在时 export 的值会丢 → sitl_run.sh 判定为空 → 退回 empty.world。
if [ "$USE_CAR" = 1 ]; then
    WORLD_FILE="$WS/worlds/car_circle.world"
    echo "目标：官方 TurtleBot3 Waffle + 顶部固定 ArUco 板（car_circle.world）"
else
    WORLD_FILE="$WS/worlds/landing.world"
fi

# GUI 交给 sitl_run.sh 自己起（它会先 sleep 3 再用 nice -n 20 起 gzclient），
# 不要在外面另起一个，多个 gzclient 连同一个 master 会互相拖死。
GL_ENV=""
if [ "$SOFTWARE_GL" = 1 ]; then
    GL_ENV="LIBGL_ALWAYS_SOFTWARE=1"
    echo "GUI 使用软件渲染"
fi

# 机型：iris_downcam = iris + 下视相机（无雷达、无前视相机）
# 不用 make px4_sitl gazebo-classic_xxx：该 target 来自 PX4 里硬编码的机型清单，
# 自定义机型不在清单里。这里直接调 sitl_run.sh，效果相同且不需要重编译。
tmux new-session -d -s "$SESSION" -n gazebo -c "$BUILD" \
    "PX4_SITL_WORLD=$WORLD_FILE \
     $HEADLESS_ENV $GL_ENV GAZEBO_MODEL_PATH=$HOME/.gazebo/models:/opt/ros/foxy/share/turtlebot3_gazebo/models:\$GAZEBO_MODEL_PATH \
     $PX4_DIR/Tools/simulation/gazebo-classic/sitl_run.sh \
     $BUILD/bin/px4 none $MODEL none \
     $PX4_DIR $BUILD 2>&1 | tee /tmp/px4_sim.log"

tmux new-window -t "$SESSION" -n agent \
    "$AGENT udp4 -p 8888"

tmux new-window -t "$SESSION" -n win1 \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux new-window -t "$SESSION" -n win2 \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux new-window -t "$SESSION" -n win3 \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux new-window -t "$SESSION" -n win4 \
    "source /opt/ros/foxy/setup.bash; source $WS/install/setup.bash; bash"

tmux select-window -t "$SESSION:gazebo"

if [ -n "$HEADLESS_ENV" ]; then
    echo "已启动（无 GUI）：gazebo / agent / win1-4"
else
    echo "已启动：gazebo / agent / win1-4（GUI 在 gazebo 窗口里，就绪后约 3 秒出现）"
fi
echo "接入： tmux attach -t $SESSION"
echo "关闭： ~/px4_ws/stop_sim.sh"
echo "日志： /tmp/px4_sim.log"
