#!/usr/bin/env bash
# CAN 이름 붙이기: single_arm (Piper), single_uma (UMA 핸들), 1 Mbps.   ./can_setup.sh   (run_teleop.sh 가 부름)
# - run_teleop.local.sh 에 USB 포트(ARM_USB / UMA_USB)가 있으면 그대로 씀
# - 없으면 자동: 붙어 있는 CAN 마다 흐르는 데이터로 구분 (Piper 피드백 0x2A1~, UMA 0x201~/0x20A)
# sudo 비밀번호를 물어볼 수 있음 (ip link).
ROOT=$(cd "$(dirname "$0")" && pwd)
S=${CAN_SCRIPTS:-$ROOT/src/UMA_Control/uma_bringup/scripts}
ARM_USB= UMA_USB=
[ -f "$ROOT/run_teleop.local.sh" ] && source "$ROOT/run_teleop.local.sh"

up() { ip link show "$1" 2>/dev/null | grep -q "state UP"; }
kind() {   # 1초 동안 들어온 CAN ID 로 장치 판별
    local ids
    ids=$(timeout 1 candump -n 40 "$1" 2>/dev/null | awk '{print $2}' | sort -u | tr '\n' ' ')
    if [[ " $ids" == *" 2A1 "* ]]; then echo piper
    elif [[ " $ids" == *" 201 "* || " $ids" == *" 20A "* ]]; then echo uma
    else echo unknown; fi
}

[ -n "$ARM_USB" ] && { bash "$S/can_activate.sh" single_arm 1000000 "$ARM_USB" || exit 1; }
[ -n "$UMA_USB" ] && { bash "$S/can_activate.sh" single_uma 1000000 "$UMA_USB" || exit 1; }
need=()
for dev in single_arm single_uma; do up "$dev" || need+=("$dev"); done
[ ${#need[@]} -eq 0 ] && { echo "CAN 준비됨: single_arm single_uma"; exit 0; }

echo "CAN 자동 인식: 붙어 있는 CAN 을 데이터로 구분합니다"
for i in $(ip -br link show type can | awk '{print $1}'); do
    up "$i" || { sudo ip link set "$i" down 2>/dev/null; sudo ip link set "$i" type can bitrate 1000000 && sudo ip link set "$i" up; }
    k=$(kind "$i"); bus=$(ethtool -i "$i" 2>/dev/null | awk '/bus-info/{print $2}')
    echo "  $i (USB $bus): $k"
    case $k in
        piper) [[ " ${need[*]} " == *" single_arm "* ]] && bash "$S/can_activate.sh" single_arm 1000000 "$bus" ;;
        uma)   [[ " ${need[*]} " == *" single_uma "* ]] && bash "$S/can_activate.sh" single_uma 1000000 "$bus" ;;
    esac
done
for dev in "${need[@]}"; do
    if ! up "$dev"; then
        what=$([[ $dev == single_arm ]] && echo "Piper" || echo "UMA")
        echo "✗ $dev ($what) 를 못 찾음: $what 전원과 USB-CAN 연결을 확인하세요"
        exit 1
    fi
done
echo "CAN 준비됨: single_arm single_uma"
