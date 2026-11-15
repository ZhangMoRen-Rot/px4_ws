#!/usr/bin/env bash
# L19 · 一键关闭仿真全套
#
# 为什么需要这个脚本：
#   tmux kill-session 只销毁会话，里面的进程可能被 systemd 收养后继续跑。
#   实测：tmux server 已经没了，make / gzserver / px4 全都还活着，
#         因为 pty 被销毁后没人能给它们发 SIGHUP。
#
# 所以必须显式按进程名杀，而且用 -x 不用 -f。

set -u

# ---- 1. 先关 tmux 会话（能正常退出的会自己退）----
if tmux has-session -t sim 2>/dev/null; then
    tmux kill-session -t sim
    echo "已销毁 tmux 会话 sim"
fi

# ---- 2. 显式杀残留进程（-x = 精确匹配进程名，不会误杀自己的 shell）----
for name in gzserver gzclient MicroXRCEAgent px4; do
    if pgrep -x "$name" >/dev/null 2>&1; then
        pkill -x "$name"
        echo "已发送 TERM -> $name"
    fi
done

# ---- 3. 等 3 秒，还活着就上 KILL ----
for _ in 1 2 3; do
    sleep 1
    alive=$(pgrep -x 'gzserver|gzclient|MicroXRCEAgent|px4' 2>/dev/null | wc -l)
    [ "$alive" -eq 0 ] && break
done

for name in gzserver gzclient MicroXRCEAgent px4; do
    if pgrep -x "$name" >/dev/null 2>&1; then
        pkill -9 -x "$name"
        echo "强制 KILL -> $name（它没响应 TERM）"
    fi
done

# ---- 4. 清理 OGRE 着色器缓存 ----
# Gazebo 崩溃或卡死过之后，这个缓存可能写坏，下次起 gzclient 会画面冻住。
# 删掉不丢任何配置，下次启动自动重建。
if compgen -G "/tmp/gazebo-*-rtshaderlibcache" >/dev/null; then
    rm -rf /tmp/gazebo-*-rtshaderlibcache
    echo "已清理 OGRE 着色器缓存"
fi

# ---- 5. 复核 ----
sleep 1
left=$(pgrep -x 'gzserver|gzclient|MicroXRCEAgent|px4' 2>/dev/null | wc -l)
if [ "$left" -eq 0 ]; then
    echo "全部已停止"
else
    echo "还有 $left 个进程没退出："
    pgrep -ax 'gzserver|gzclient|MicroXRCEAgent|px4'
fi
