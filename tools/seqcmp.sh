#!/usr/bin/env bash
# 对比两次运行的"状态序列",用来验证重构前后行为一致
#
# 原理:日志里每行都带纳秒时间戳,直接 diff 全是差异。这里只保留
#       "状态迁移"这类有语义的行,并剥掉时间戳,再做对比。
#
# 用法:
#   ~/px4_ws/tools/seqcmp.sh 改前.log 改后.log
#   ~/px4_ws/tools/seqcmp.sh 改前.log 改后.log '==>|\[MISSION\]'   # 自定义模式
#
# 判据:
#   输出"行为一致"  -> 状态迁移序列完全相同
#   输出差异        -> 上面 - 是改前,+ 是改后
#
# 注意:周期性输出(如"爬升中",每秒一行)默认被过滤掉,因为它的行数
#       取决于节点启动时刻与包的对齐,属于噪声不是行为。

set -u

if [ $# -lt 2 ]; then
    echo "用法: $0 <改前.log> <改后.log> [grep 模式]"
    exit 2
fi

A="$1"
B="$2"
PAT="${3:-==>|\[MISSION\]|发送降落}"

TMP_A=$(mktemp)
TMP_B=$(mktemp)
trap 'rm -f "$TMP_A" "$TMP_B"' EXIT

strip() {
    grep -E "$PAT" "$1" 2>/dev/null \
        | sed -E 's/^\[[A-Z]+\] \[[0-9.]+\] \[[a-z0-9_]+\]: //'
}

strip "$A" > "$TMP_A"
strip "$B" > "$TMP_B"

NA=$(wc -l < "$TMP_A")
NB=$(wc -l < "$TMP_B")

# 空序列必须报错,否则"两边都是 0 行"会被误判成一致
if [ "$NA" -eq 0 ] || [ "$NB" -eq 0 ]; then
    echo "错误:序列为空(改前 $NA 行 / 改后 $NB 行)"
    echo "  可能原因:日志路径不对,或模式 '$PAT' 一条都没匹配上"
    exit 2
fi

echo "改前 $NA 行 / 改后 $NB 行"
echo

if diff -u --label "改前" --label "改后" "$TMP_A" "$TMP_B"; then
    echo "行为一致"
else
    echo
    echo "有差异(上面 - 是改前,+ 是改后)"
    exit 1
fi
