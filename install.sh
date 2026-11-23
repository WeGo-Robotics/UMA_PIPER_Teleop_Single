#!/usr/bin/env bash
# piper_uma_teleop 설치 (한 번만, 다시 실행해도 안전: 된 단계는 건너뜀).
#   ./install.sh
# 먼저 README '1. 받기' 의 git clone 으로 src/UMA_Control, src/UMA_SDK, third_party/pyAgxArm 을 받아 두세요.
# 하는 일: apt 패키지, UMA_Control 패치, rosdep, conda 환경, 빌드(build/ install/ log/), 점검.
# 필요: Ubuntu 22.04 + ROS 2 Humble (/opt/ros/humble), 인터넷. sudo 비밀번호를 물어볼 수 있음 (apt, rosdep).
set -eo pipefail

ROOT=$(cd "$(dirname "$0")" && pwd)
CONDA_ENV=${CONDA_ENV:-uma}
# 검증한 커밋 (이 조합으로 Piper S-V1.9-1 + UMA 텔레옵 확인, 2026-11-23)
PYAGXARM_REV=1b83e72; UMA_CONTROL_REV=9d1cf62; UMA_SDK_REV=c5125aa   # README 의 git clone 과 같게
APT_PACKAGES=(git python3-pip python3-colcon-common-extensions python3-rosdep python3-catkin-pkg python3-tk
              can-utils ethtool iproute2 pulseaudio-utils
              libboost-all-dev libeigen3-dev liborocos-kdl-dev libnlopt-dev libnlopt-cxx-dev)

B=$'\e[1m'; G=$'\e[32m'; Y=$'\e[33m'; R=$'\e[31m'; N=$'\e[0m'
step() { echo; echo "${B}== $*${N}"; }
ok()   { echo "  ${G}✓${N} $*"; }
warn() { echo "  ${Y}!${N} $*"; }
die()  { echo "  ${R}✗ $*${N}"; exit 1; }

step "0. 사전 확인"
[ -f /opt/ros/humble/setup.bash ] || die "ROS 2 Humble 이 없습니다 (/opt/ros/humble). 먼저 설치하세요: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
grep -q 'VERSION_ID="22.04"' /etc/os-release || warn "Ubuntu 22.04 가 아닙니다. 22.04 에서만 확인했습니다."
ok "ROS 2 Humble"

step "1. 시스템 패키지 (apt)"
missing=()
for p in "${APT_PACKAGES[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p"); done
if [ ${#missing[@]} -gt 0 ]; then
    echo "  설치: ${missing[*]}"
    sudo apt-get update && sudo apt-get install -y "${missing[@]}"
fi
ok "apt 패키지 ${#APT_PACKAGES[@]}개"

step "2. 의존 저장소 확인 (README 의 git clone 으로 받은 것)"
need() {   # need <dir> <rev>: 받아져 있고 검증한 커밋인지
    local dir=$1 rev=$2
    [ -d "$dir/.git" ] || die "$dir 가 없습니다: README 의 '1. 받기' git clone 명령을 먼저 실행하세요"
    if [ "$(git -C "$dir" rev-parse --short=7 HEAD)" = "$rev" ]; then
        ok "$(basename "$dir") $rev"
    else
        warn "$(basename "$dir") 가 검증한 커밋 $rev 가 아님 ($(git -C "$dir" rev-parse --short=7 HEAD)): git -C $dir checkout $rev"
    fi
}
need "$ROOT/third_party/pyAgxArm" "$PYAGXARM_REV"
need "$ROOT/src/UMA_Control" "$UMA_CONTROL_REV"
need "$ROOT/src/UMA_SDK" "$UMA_SDK_REV"
PATCH="$ROOT/patches/UMA_Control.patch"
if git -C "$ROOT/src/UMA_Control" apply --check "$PATCH" 2>/dev/null; then
    git -C "$ROOT/src/UMA_Control" apply "$PATCH"
    ok "UMA_Control 패치 적용 (hybrid 텔레옵 vr_teleop)"
elif git -C "$ROOT/src/UMA_Control" apply -R --check "$PATCH" 2>/dev/null; then
    ok "UMA_Control 패치 (이미 적용됨)"
else
    die "UMA_Control 패치가 맞지 않습니다: src/UMA_Control 을 지우고 다시 실행하세요"
fi

step "3. ROS 의존성 (rosdep)"
source /opt/ros/humble/setup.bash
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
[ -f "$HOME/.ros/rosdep/sources.cache/index" ] || rosdep update
if ! rosdep check --from-paths "$ROOT/src" --ignore-src -r >/dev/null 2>&1; then
    rosdep install --from-paths "$ROOT/src" --ignore-src -r -y
fi
ok "rosdep"

step "4. conda 환경 '$CONDA_ENV' (텔레옵 IK: pinocchio, casadi)"
CONDA_SH=$(ls ~/{miniconda3,miniforge3,anaconda3}/etc/profile.d/conda.sh 2>/dev/null | head -1 || true)
if [ -z "$CONDA_SH" ]; then
    read -r -p "  conda 가 없습니다. Miniforge 를 ~/miniforge3 에 설치할까요? [y/N] " a
    [[ $a == [yY] ]] || die "conda (miniconda / miniforge) 를 설치한 뒤 다시 실행하세요"
    f=$(mktemp --suffix=.sh)
    curl -fsSL "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-$(uname -m).sh" -o "$f"
    bash "$f" -b -p ~/miniforge3 && rm -f "$f"
    CONDA_SH=~/miniforge3/etc/profile.d/conda.sh
fi
source "$CONDA_SH"
export PYTHONNOUSERSITE=1     # ~/.local 의 패키지가 conda 환경에 끼어들지 않게 (pip 가 ~/.local 을 '이미 있음' 으로 봄)
conda env list | awk '{print $1}' | grep -qx "$CONDA_ENV" || conda create -y -n "$CONDA_ENV" -c conda-forge python=3.10
conda activate "$CONDA_ENV"
unset PYTHONPATH              # /opt/ros 의 pinocchio 를 확인에 섞지 않음
python -c "import pinocchio, casadi; assert pinocchio.__version__.startswith('3.')" 2>/dev/null ||
    conda install -y -c conda-forge pinocchio=3.2.0 casadi=3.6.7 scipy typing_extensions exceptiongroup
python -m pip install -q lark numpy==2.0.2 empy==3.3.4 pyyaml opencv-python ur-rtde netifaces meshcat catkin_pkg python-can
python -m pip install -q "$ROOT/third_party/pyAgxArm"
# apt 의 ros-humble-pinocchio(numpy 1.x 빌드)가 PYTHONPATH 앞에 있으면 conda pinocchio 를 가려 numpy 2 와 충돌: conda 쪽을 앞으로
cp "$ROOT/conda/sitecustomize.py" "$(python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')/"
ok "conda 환경 '$CONDA_ENV' ($(python -c 'import pinocchio; print("pinocchio", pinocchio.__version__)'))"
CONDA_PY=$(which python)
conda deactivate
unset PYTHONNOUSERSITE        # 여기부터는 시스템 python: 드라이버·게이트는 ~/.local 을 씀 (python-can, scipy 등)

step "5. 시스템 python (드라이버, 게이트)"
if ! /usr/bin/python3 -c "import can" 2>/dev/null; then
    /usr/bin/python3 -m pip install --user python-can==4.6.1
fi
/usr/bin/python3 -c "import numpy, scipy.spatial.transform" 2>/dev/null ||
    die "시스템 python 의 numpy/scipy 가 깨져 있습니다 (apt scipy + numpy 2 이면: /usr/bin/python3 -m pip install --user 'numpy<2')"
PYTHONPATH="$ROOT/third_party/pyAgxArm" /usr/bin/python3 -c "import pyAgxArm, can" || die "시스템 python 에서 pyAgxArm 을 못 불러옵니다"
ok "python-can, numpy, pyAgxArm"

step "6. 빌드 (colcon)"
source /opt/ros/humble/setup.bash
cd "$ROOT"
# - PATH 에서 ~/.local/bin 제외: pip 로 깔린 cmake 래퍼가 PYTHONNOUSERSITE 아래에서 죽음
# - Python3_EXECUTABLE = conda python: 텔레옵 노드가 conda 의 pinocchio 로 돎 (rosidl 은 catkin_pkg 필요: 4단계에서 설치)
# - PYTHONPATH 에 conda 를 넣지 않음: colcon 이 conda setuptools 를 쓰면 --editable 에러
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "$HOME/.local/bin" | paste -sd:) PYTHONNOUSERSITE=1 \
    colcon build --base-paths src --symlink-install \
    --cmake-args -DPython3_EXECUTABLE="$CONDA_PY" -DBUILD_TESTING=OFF 2>&1 | grep -E "Finished|Failed|Summary|packages|rror" || true
[ -f "$ROOT/install/agx_arm_ctrl/lib/agx_arm_ctrl/vr_teleop" ] || die "빌드 실패: 위 출력과 log/latest_build 를 확인하세요"
ok "빌드"

step "7. 점검"
bash "$ROOT/check.sh" --no-can || true
echo
echo "${B}설치 끝.${N} 다음:"
echo "  1) Piper 와 UMA 를 USB-CAN 으로 연결하고 전원을 켭니다"
echo "  2) $ROOT/run_teleop.sh"
