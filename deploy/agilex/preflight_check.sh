#!/usr/bin/env bash
set -euo pipefail

if (( $# > 1 )) || [[ $# == 1 && $1 != --dry-run ]]; then
    echo '用法: preflight_check.sh [--dry-run]' >&2
    exit 2
fi

echo '人工确认：0x0004 已清除、机械臂收拢固定且未使能、场地净空、急停在手。'
echo '只读抓帧建议（手动执行，脚本不抓帧）：'
echo '  timeout 3s candump -n 12 can_scout,211:7FF,221:7FF'
echo '  timeout 3s candump -n 30 can_piper'
topic_query=(ros2 topic info /cmd_vel --no-daemon --spin-time 2)
if [[ ${1:-} == --dry-run ]]; then
    echo '仅预览，不检查车端：'
    echo 'ip -details link show dev can_scout  # UP, ERROR-ACTIVE, 500000 bit/s'
    echo 'ip -details link show dev can_piper  # UP, ERROR-ACTIVE, 1000000 bit/s'
    echo '检查独立 ROS_DOMAIN_ID 和 /cmd_vel 发布者数量（点动前应为 0）'
    echo "${topic_query[*]}"
    exit 0
fi
[[ $OSTYPE == linux* ]] || { echo '仅支持 Linux 预检，其他平台请用 --dry-run。' >&2; exit 1; }

result=0
fail() {
    echo "未通过：$*" >&2
    result=1
}

check_can() {
    local dev=$1 rate=$2 info
    if ! info=$(ip -details link show dev "$dev"); then
        fail "无法读取 $dev，请核对 udev 命名。"
        return
    fi
    printf '%s\n' "$info"
    # SocketCAN 的 operstate 可能为 UNKNOWN，分别检查管理标志和 CAN 控制器状态。
    if ! awk -v dev="$dev" -v rate="$rate" '
        NR == 1 { up = ($2 == dev ":" && $3 ~ /[<,]UP[,>]/) }
        $1 == "link/can" { can = 1 }
        $1 == "can" && / state ERROR-ACTIVE( |$)/ && !/LISTEN-ONLY|LOOPBACK/ { active = 1 }
        $1 == "bitrate" && $2 == rate { speed = 1 }
        END { exit !(up && can && active && speed) }
    ' <<< "$info"; then
        fail "$dev 应为 UP、正常收发、ERROR-ACTIVE、$rate bit/s。"
    fi
}

check_can can_scout 500000
check_can can_piper 1000000

domain=${ROS_DOMAIN_ID:-}
echo "ROS_DOMAIN_ID=${domain:-未设置}（各终端须一致，人工确认域独占）"
if [[ ! $domain =~ ^[1-9][0-9]{0,2}$ ]] || (( domain > 232 )); then
    fail '请显式分配非默认 ROS 域（1–232），未查询话题。'
elif info=$("${topic_query[@]}" 2>&1); then
    count=$(awk '/^Publisher count: [0-9]+$/ { print $3 }' <<< "$info")
    case $count in
        0) echo '/cmd_vel 发布者为 0。' ;;
        1) fail '/cmd_vel 已有 1 个发布者，点动前先停止该发布者。' ;;
        ''|*[!0-9]*) fail "无法解析 /cmd_vel 发布者数量：$info" ;;
        *) fail "/cmd_vel 有 $count 个重复发布者，禁止点动。" ;;
    esac
elif [[ $info == "Unknown topic '/cmd_vel'" ]]; then
    echo '当前未发现 /cmd_vel。若驱动已启动，请停止联调并检查 ROS 域和话题映射。'
else
    fail "无法查询 /cmd_vel：$info"
fi

echo '预检只反映当前快照。点动前须另查 /scout 唯一订阅、实时反馈和硬件停机保护。'
exit "$result"
