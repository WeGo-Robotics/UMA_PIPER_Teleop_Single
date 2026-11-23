#!/usr/bin/env bash
# Piper UMA 텔레옵 실행 (한 팔): CAN 이름 붙이기 -> launch(드라이버 + UMA 브리지) -> vr_teleop -> 게이트(이 터미널, UI 창).
# 게이트를 끄면(Ctrl+C 또는 창 닫기) 전부 같이 끝남. 팔은 마지막 자세 유지(disable 안 함).
# WeGo-Robotics/UMA_PIPER_Teleop (d4d65bf) spot_teleop/run_spot.sh 에서 SPOT 전용(카메라, 관제, 시뮬, 두 팔)을 뺀 것.
#   ./run_teleop.sh
# 모든 이름은 single: CAN single_arm / single_uma, 토픽 /gate/move_js_single, /single_teleop_enable, /uma_single/... 등.
# 값을 바꿀 때는 run_teleop.local.sh 에 (git 에 안 올라감, 아래 값을 덮어씀; 예: run_teleop.local.sh.example)

HAND=left               # UMA 핸들이 왼손용이면 left, 오른손용이면 right (키 배치와 관절 방향이 다름)
UMA_SIGN=1,1,1          # UMA J1~J3 방향: 핸들과 반대로 움직이는 관절을 -1 로
WRIST=level             # 손목: level (J5 = 핸들 기울기, J4 = 좌우, J6 = 조이스틱) / joint / ik45 / hand
FIRMWARE=v188           # pyAgxArm 펌웨어 프로필 (default / v183 / v188)
GRIPPER_MAX=0.07        # 트리거를 놓았을 때 그리퍼 폭 (m): AgileX 기본 그리퍼 70 mm
CONDA_ENV=uma           # install.sh 가 만든 conda 환경 (pinocchio, casadi)
CONDA_SH=$(ls ~/{miniconda3,miniforge3,anaconda3}/etc/profile.d/conda.sh 2>/dev/null | head -1)

HERE=$(cd "$(dirname "$0")" && pwd)
UMA_WS=$HERE            # 이 폴더가 colcon 워크스페이스 (src/, install/)
PROFILE=$HERE/src/UMA_Control/uma_bringup/config/piper_profile.yaml   # 책상 위에 똑바로 선 Piper
export PYAGXARM_ROOT=$HERE/third_party/pyAgxArm   # 검증한 pyAgxArm (1b83e72)
[ -f "$HERE/run_teleop.local.sh" ] && source "$HERE/run_teleop.local.sh"
[ $# -eq 0 ] || { echo "인자 없이 실행하세요 (한 팔 전용). 설정은 run_teleop.local.sh 에"; exit 1; }
[[ $HAND == left || $HAND == right ]] || { echo "HAND 는 left 또는 right: $HAND"; exit 1; }
[ -f "$UMA_WS/install/setup.bash" ] || { echo "설치가 안 됐습니다: README 대로 받은 뒤 $HERE/install.sh 를 먼저 실행하세요"; exit 1; }

bash "$HERE/can_setup.sh" || exit 1
[ -n "$DRY_RUN" ] && { echo "CAN 확인 끝"; exit 0; }
mkdir -p "$HERE/logs"

# 이전 실행에서 남은 노드 정리 (드라이버가 안 꺼지고 쌓이거나, 남은 UMA 노드가 옛 버튼 상태를 같이 보내는 일을 막음)
NODES='(agx_arm_ctrl_single|agx_arm_ctrl/vr_teleop|uma_ros/uma_ros_node|teleop_gate\.py|spot_gate\.py|piper_precision_mode\.py) --ros-args'
if OLD=$(pgrep -f "$NODES"); then
    echo "이전 실행에서 남은 노드 $(echo $OLD | wc -w)개 정리"
    kill -TERM $OLD 2>/dev/null; sleep 3; kill -KILL $OLD 2>/dev/null   # 드라이버는 TERM 으로 안 꺼짐
fi

ros_env() { source "$CONDA_SH" && conda activate "$CONDA_ENV" && export PYTHONNOUSERSITE=1 &&
            source /opt/ros/humble/setup.bash && source "$UMA_WS/install/setup.bash"; }

# launch 와 vr_teleop 은 따로 프로세스 그룹(set -m): Ctrl+C 는 이 스크립트만 받고, stop() 이 한 번씩 SIGINT 를 보냄
set -m
(ros_env && exec ros2 launch --noninteractive "$HERE/teleop.launch.py" hand:=$HAND profile:="$PROFILE" \
    firmware_version:=$FIRMWARE gripper_width_max:=$GRIPPER_MAX </dev/null) &
LAUNCH=$!
# vr_teleop 은 launch 밖에서: launch 안에서는 입력을 ~1 s 늦게 처리해 "no fresh handle pose" 로 시작을 거부했음.
# side 는 핸들 손(키 배치, 프로필의 쪽)만 정하고, 토픽은 single 로 바꿔 연결
h=$HAND; u=/uma_${HAND:0:1}
sign=$(echo "$UMA_SIGN" | awk -F, '{printf "[%.1f,%.1f,%.1f]", $1, $2, $3}')
LOG=$HERE/logs/vr_teleop_$(date +%H%M).log
(ros_env && exec python3 "$UMA_WS/install/agx_arm_ctrl/lib/agx_arm_ctrl/vr_teleop" --ros-args -r __node:=vr_teleop \
    -r /control/joint_states_${h}_raw:=/control/joint_states_single_raw -r /feedback/joint_states_${h}:=/feedback/joint_states_single \
    -r /${h}_handle_pose:=/single_handle_pose -r /${h}_teleop_enable:=/single_teleop_enable -r /${h}_fine_mode:=/single_fine_mode \
    -r /${h}_teleop_trigger:=/single_teleop_trigger -r $u/handle_state:=/uma_single/handle_state \
    -r $u/mt_sensor_status:=/uma_single/mt_sensor_status -r $u/joint_piper:=/uma_single/joint_piper \
    -p side:=$HAND -p mode:=hybrid -p wrist:=$WRIST -p profile_path:="$PROFILE" -p uma_sign:="$sign" \
    -p rate:=50.0 -p euro_arm:=true -p j4_hold:=5.0 -p euro_min_cutoff:=2.0 -p euro_beta:=2.0 \
    -p wrist_limit_margin_deg:=0.5 </dev/null > "$LOG" 2>&1) &
TELEOP=$!
set +m
stop() {   # launch·vr_teleop 에 Ctrl+C, 5초 안에 안 꺼진 노드는 강제 종료
    trap - EXIT INT TERM HUP
    local kids="$KIDS $TELEOP $(pgrep -P $LAUNCH)"
    kill -INT $LAUNCH $TELEOP 2>/dev/null
    for _ in $(seq 10); do kill -0 $kids 2>/dev/null || break; sleep 0.5; done
    kill -KILL $kids 2>/dev/null; wait $LAUNCH 2>/dev/null
}
trap stop EXIT INT TERM HUP
sleep 3   # launch 먼저
KIDS=$(pgrep -P $LAUNCH)   # launch 가 먼저 죽어도 끌 노드를 알도록
echo "vr_teleop 로그: $LOG"

source /opt/ros/humble/setup.bash && source "$UMA_WS/install/setup.bash"
/usr/bin/python3 "$HERE/teleop_gate.py" --ros-args -p firmware_version:=$FIRMWARE -p gripper_max_m:=$GRIPPER_MAX \
    2>&1 | tee "$HERE/logs/gate_$(date +%H%M).log"
