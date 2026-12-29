#!/usr/bin/env bash
# 关掉 optflow_sim 会话及所有仿真残留进程 (会全局清理 gzserver/gzclient/MicroXRCEAgent/px4, 也会影响会话 sim)
set -u
SESSION="optflow_sim"
tmux kill-session -t "$SESSION" 2>/dev/null || true
sleep 1
for p in gzserver gzclient MicroXRCEAgent; do
    pkill -x "$p" 2>/dev/null || true
done
pkill -f 'px4_sitl_default/bin/px4' 2>/dev/null || true
rm -rf /tmp/gazebo-*-rtshaderlibcache 2>/dev/null || true
sleep 1
echo "已关闭仿真。残留检查:"
for p in gzserver gzclient MicroXRCEAgent; do
    pgrep -x "$p" >/dev/null 2>&1 && echo "  WARN 残留 $p"
done
pgrep -f 'px4_sitl_default/bin/px4' >/dev/null 2>&1 && echo "  WARN 残留 px4"
tmux has-session -t "$SESSION" 2>/dev/null && echo "  WARN 残留 tmux 会话 $SESSION"
rm -f "$HOME/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/airframes/1075_offboard_test" 2>/dev/null || true
echo "检查完成"
