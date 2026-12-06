#!/usr/bin/env bash
# 把 assets/ 下的 Gazebo 模型同步到 ~/.gazebo/models。
#
# 为什么需要这个脚本:
#   aruco_detector.cpp 里 solvePnP 的标记边长假设(0.50m)和贴图是强耦合的 ——
#   贴图决定了黑框在板面上占多大比例,边长又必须等于黑框的真实物理尺寸。
#   贴图放在 ~/.gazebo 下,git 管不到,换机器/重装就丢,代码里的 0.50 就成了空话。
#   所以贴图纳入版本库,靠这个脚本装到 Gazebo 找得到的地方。
#
# 用法:
#   ./assets/install_models.sh          # 安装/覆盖
#   ./assets/install_models.sh --check  # 只比对,不写入(CI 或改动后自检用)

set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DST="${HOME}/.gazebo/models"
MODE="${1:-install}"

[ -d "$SRC" ] || { echo "找不到源目录 $SRC"; exit 1; }
mkdir -p "$DST"

status=0
for model in "$SRC"/*/; do
    name="$(basename "$model")"
    [ -f "$model/model.sdf" ] || continue

    if [ "$MODE" = "--check" ]; then
        # 只比对版本库里有的文件,忽略目标目录里的备份残留
        # (*.bak / *.bak-时间戳 是历史调试留下的,不属于模型内容)
        if diff -r -x '*.bak*' "$model" "$DST/$name" >/dev/null 2>&1; then
            echo "OK      $name"
        else
            echo "DIFFERS $name"
            diff -r -x '*.bak*' "$model" "$DST/$name" || true
            status=1
        fi
    else
        rm -rf "${DST:?}/$name"
        cp -r "$model" "$DST/$name"
        echo "installed $name -> $DST/$name"
    fi
done

if [ "$MODE" = "--check" ] && [ "$status" -ne 0 ]; then
    echo
    echo "有模型与版本库不一致。跑一次 ./assets/install_models.sh 同步。"
fi
exit "$status"
