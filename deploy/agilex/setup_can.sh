#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo '用法: setup_can.sh [--dry-run | --apply] [--target scout|piper|both] [--down]'
    echo '默认仅预览双路配置。--down 仅关闭选中接口。配置会中断通信，先停机并退出驱动。'
}

mode=''
target=''
down=false
while (( $# )); do
    case $1 in
        --dry-run|--apply)
            [[ -z $mode ]] || { usage >&2; exit 2; }
            mode=$1 ;;
        --target)
            [[ -z $target && $# -ge 2 ]] || { usage >&2; exit 2; }
            shift
            target=$1
            case $target in scout|piper|both) ;; *) usage >&2; exit 2 ;; esac ;;
        --down) down=true ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

case ${target:-both} in
    both) devices=(can_scout can_piper) ;;
    *) devices=("can_$target") ;;
esac

if [[ $mode == --apply ]]; then
    [[ $OSTYPE == linux* ]] || { echo '仅支持在 Linux 车端配置。' >&2; exit 1; }
    # 在第一次中断通信前检查所有目标，避免第二路缺失时改动第一路。
    for dev in "${devices[@]}"; do
        if ! info=$(ip -details link show dev "$dev") || [[ $info != *link/can* ]]; then
            echo "$dev 不存在或不是 CAN 接口，未更改配置。" >&2
            exit 1
        fi
    done
fi

set_link() {
    if [[ $mode == --apply ]]; then
        ip link set dev "$@"
    else
        echo "ip link set dev $*"
    fi
}

for dev in "${devices[@]}"; do
    set_link "$dev" down
done
if [[ $down == true ]]; then exit 0; fi

for dev in "${devices[@]}"; do
    case $dev in
        can_scout) bitrate=500000 ;;
        can_piper) bitrate=1000000 ;;
    esac
    set_link "$dev" type can bitrate "$bitrate" restart-ms 100
    set_link "$dev" txqueuelen 1000
done
for dev in "${devices[@]}"; do
    set_link "$dev" up
done
