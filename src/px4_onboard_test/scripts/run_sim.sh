#!/usr/bin/env bash
# 启动 PX4 + Gazebo "只有四旋翼 + 光流/测距" 仿真 (无 GPS, 无相机, 无目标板)
# 机型: iris_optflow (iris + px4flow 下视光流 + lidar 下视测距), 世界: worlds/optflow.world
# PX4 参数: 走自定义机型文件 etc/init.d-posix/airframes/1075_offboard_test, 通过 PX4_SYS_AUTOSTART=1075 启用
#
# 用法:
#   ./run_sim.sh             启动 (带 GUI)
#   ./run_sim.sh --headless  启动 (不起 gzclient)
#   ./run_sim.sh --sw        GUI 软件渲染
#   ./stop_sim.sh            全部关掉
set -u

PX4_DIR="$HOME/PX4-Autopilot"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD="$PX4_DIR/build/px4_sitl_default"
SESSION="optflow_sim"
MODEL="iris_optflow"
SYS_AUTOSTART=1075

HEADLESS_ENV=""
SOFTWARE_GL=0

for arg in "$@"; do
    case "$arg" in
        --headless) HEADLESS_ENV="HEADLESS=1" ;;
        --sw)       SOFTWARE_GL=1 ;;
        *)          echo "未知参数：$arg（可用：--headless / --sw）"; exit 1 ;;
    esac
done

AGENT="/opt/px4-dds/bin/MicroXRCEAgent"
if [ ! -x "$AGENT" ]; then
    AGENT="$HOME/ros2-src/Micro-XRCE-DDS-Agent-2.4.2/build/MicroXRCEAgent"
fi

# ---- 1. 清理 3 天前的飞行日志 ----
if [ -d "$PX4_DIR/build" ]; then
    n=$(find "$PX4_DIR/build" -name '*.ulg' -mtime +3 -print -delete 2>/dev/null | wc -l)
    [ "$n" -gt 0 ] && echo "已清理 $n 份 3 天前的飞行日志"
fi

# ---- 2. 已有同名会话就退出 ----
if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "会话 $SESSION 已存在。先关掉再跑："
    echo "  $PKG_DIR/scripts/stop_sim.sh"
    exit 1
fi
# 与主仿真 ~/px4_ws_mc/run_sim.sh (会话 sim) 互斥: 两者抢 Gazebo/PX4/agent 端口和参数文件
if tmux has-session -t sim 2>/dev/null; then
    echo "会话 sim 正在运行 (~/px4_ws_mc/run_sim.sh)。两个仿真不能同时跑，先关掉 sim："
    echo "  ~/px4_ws_mc/stop_sim.sh"
    exit 1
fi

# ---- 3. 清理上次没退干净的进程 ----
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
if compgen -G "/tmp/gazebo-*-rtshaderlibcache" >/dev/null; then
    rm -rf /tmp/gazebo-*-rtshaderlibcache
    echo "已清理 OGRE 着色器缓存"
fi

# ---- 5. 安装自定义机型参数文件到 PX4 build 的 etc 目录 ----
# 使用独立编号 1075, 不与 PX4 原生 iris_opt_flow (1010) 冲突;
# 装成 ${SYS_AUTOSTART}_offboard_test, 启动时 PX4_SYS_AUTOSTART=1075 会匹配到该文件并读取其参数.
AIRFRAME_SRC="$PKG_DIR/config/airframe_${SYS_AUTOSTART}_offboard_test"
AIRFRAME_DST="$BUILD/etc/init.d-posix/airframes"
if [ ! -f "$AIRFRAME_SRC" ]; then
    echo "错误: 找不到机型参数文件 $AIRFRAME_SRC" >&2
    exit 1
fi
mkdir -p "$AIRFRAME_DST"
cp "$AIRFRAME_SRC" "$AIRFRAME_DST/${SYS_AUTOSTART}_offboard_test"
chmod +x "$AIRFRAME_DST/${SYS_AUTOSTART}_offboard_test"

# ---- 6. 世界与模型 ----
WORLD_FILE="$PKG_DIR/worlds/optflow.world"
GL_ENV=""
if [ "$SOFTWARE_GL" = 1 ]; then
    GL_ENV="LIBGL_ALWAYS_SOFTWARE=1"
    echo "GUI 使用软件渲染"
fi

# 模型搜索路径: 本包 models 放最前 (iris_optflow, px4flow 等), 再 PX4 自带 models
MODEL_PATH="$PKG_DIR/models:$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"

tmux new-session -d -s "$SESSION" -n gazebo -c "$BUILD" \
    "PX4_SYS_AUTOSTART=$SYS_AUTOSTART PX4_SITL_WORLD=$WORLD_FILE \
     $HEADLESS_ENV $GL_ENV GAZEBO_MODEL_PATH=$MODEL_PATH:\$GAZEBO_MODEL_PATH \
     $PX4_DIR/Tools/simulation/gazebo-classic/sitl_run.sh \
     $BUILD/bin/px4 none $MODEL none \
     $PX4_DIR $BUILD 2>&1 | tee /tmp/px4_optflow_sim.log"

tmux new-window -t "$SESSION" -n agent "$AGENT udp4 -p 8888"

tmux new-window -t "$SESSION" -n win1 \
    "source /opt/ros/foxy/setup.bash; source $PKG_DIR/../../install/setup.bash; bash"

tmux select-window -t "$SESSION:gazebo"

if [ -n "$HEADLESS_ENV" ]; then
    echo "已启动（无 GUI）：gazebo / agent / win1"
else
    echo "已启动：gazebo / agent / win1（GUI 在 gazebo 窗口里，就绪后约 3 秒出现）"
fi
echo "接入： tmux attach -t $SESSION"
echo "关闭： $PKG_DIR/scripts/stop_sim.sh"
echo "日志： /tmp/px4_optflow_sim.log"
