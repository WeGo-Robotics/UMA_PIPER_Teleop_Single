#!/usr/bin/env bash
# 설치·연결 점검 (아무것도 바꾸지 않음).   ./check.sh [--no-can]
ROOT=$(cd "$(dirname "$0")" && pwd)
CONDA_ENV=${CONDA_ENV:-uma}
[ -f "$ROOT/run_teleop.local.sh" ] && source "$ROOT/run_teleop.local.sh"
G=$'\e[32m'; R=$'\e[31m'; N=$'\e[0m'; fail=0
pass() { echo "  ${G}✓${N} $1"; }
bad()  { echo "  ${R}✗${N} $1"; echo "      → $2"; fail=1; }
t() { if eval "$2" >/dev/null 2>&1; then pass "$1"; else bad "$1" "$3"; fi; }

echo "설치"
t "ROS 2 Humble" "[ -f /opt/ros/humble/setup.bash ]" "ROS 2 Humble 설치"
for r in third_party/pyAgxArm:1b83e72 src/UMA_Control:9d1cf62 src/UMA_SDK:c5125aa; do
    d=${r%%:*}; c=${r##*:}
    t "$d ($c)" "[ \"\$(git -C '$ROOT/$d' rev-parse --short=7 HEAD)\" = $c ]" "README '1. 받기' 의 git clone"
done
t "UMA_Control 패치" "git -C '$ROOT/src/UMA_Control' apply -R --check '$ROOT/patches/UMA_Control.patch'" "./install.sh"
t "빌드 (install/)" "[ -f '$ROOT/install/agx_arm_ctrl/lib/agx_arm_ctrl/vr_teleop' ]" "./install.sh"
CONDA_SH=$(ls ~/{miniconda3,miniforge3,anaconda3}/etc/profile.d/conda.sh 2>/dev/null | head -1)
t "conda 환경 '$CONDA_ENV': pinocchio 3 + numpy + ROS" \
  "bash -c 'source $CONDA_SH && conda activate $CONDA_ENV && source /opt/ros/humble/setup.bash && PYTHONNOUSERSITE=1 python -c \"import pinocchio, casadi, rclpy, numpy; assert pinocchio.__version__.startswith(\\\"3.\\\")\"'" \
  "./install.sh (pinocchio 가 /opt/ros 것이면 conda/sitecustomize.py 확인)"
t "시스템 python: python-can, numpy, pyAgxArm" \
  "PYTHONPATH='$ROOT/third_party/pyAgxArm' /usr/bin/python3 -c 'import can, numpy, scipy.spatial.transform, pyAgxArm'" "./install.sh"
t "candump (can-utils)" "command -v candump" "sudo apt install can-utils"

[ "$1" = "--no-can" ] && exit $fail
echo "연결"
cans=$(ip -br link show type can 2>/dev/null | awk '{print $1}')
if [ -z "$cans" ]; then
    bad "USB-CAN 어댑터" "어댑터를 꽂으세요 (lsusb 에 'CAN adapter' 가 보여야 함)"
else
    for i in $cans; do
        st=$(ip -br link show "$i" | awk '{print $2}')
        ids=$(timeout 1 candump -n 40 "$i" 2>/dev/null | awk '{print $2}' | sort -u | tr '\n' ' ')
        k=unknown; [[ " $ids" == *" 2A1 "* ]] && k="Piper"; [[ " $ids" == *" 201 "* || " $ids" == *" 20A "* ]] && k="UMA"
        bus=$(ethtool -i "$i" 2>/dev/null | awk '/bus-info/{print $2}')
        if [ "$k" = unknown ]; then
            bad "$i ($st, USB $bus): 데이터 없음" "전원과 CAN 케이블 확인 (DOWN 이면 ./can_setup.sh 가 1 Mbps 로 올림)"
        else
            pass "$i ($st, USB $bus): $k"
        fi
    done
fi
exit $fail
