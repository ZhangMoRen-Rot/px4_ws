#!/usr/bin/env bash
# 一条命令：取最新 ulog -> 画 z 曲线 -> 打开图
#
# 用法：
#   ~/px4_ws/tools/lastplot.sh              # 用最新的日志
#   ~/px4_ws/tools/lastplot.sh xxx.ulg      # 指定日志
#
# 输出：/tmp/lastplot.png（上：整趟；下：降落段放大）

set -u

if [ $# -ge 1 ]; then
    ULG="$1"
else
    ULG=$(ls -t "$HOME/PX4-Autopilot/build/px4_sitl_default/rootfs/log/"*/*.ulg 2>/dev/null | head -1)
fi

if [ -z "${ULG:-}" ] || [ ! -f "$ULG" ]; then
    echo "找不到 ulog 文件。今天飞过了吗？"
    exit 1
fi

echo "日志: $ULG"
python3 "$HOME/px4_ws/tools/plot_z.py" "$ULG" || exit 1

if command -v xdg-open >/dev/null 2>&1; then
    xdg-open /tmp/lastplot.png >/dev/null 2>&1 &
fi
