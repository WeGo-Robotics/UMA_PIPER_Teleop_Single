# UMA_PIPER_Teleop_Single

AgileX **UMA**(Universal Master Arm) 핸들 하나로 책상 위에 세운 **Piper** 팔 하나를 텔레옵합니다.

- **J1~J3:** UMA 관절 각도를 그대로 따라감
- **J4~J6:** 핸들 방향과 조이스틱으로 조작
- **게이트:** 모든 팔 명령이 게이트(`teleop_gate.py`)를 거칩니다. 속도 제한(1 rad/s), 과부하 시 제자리 정지(HOLD), 상태 창을 담당해요.

> [WeGo-Robotics/UMA_PIPER_Teleop](https://github.com/WeGo-Robotics/UMA_PIPER_Teleop) (`d4d65bf`)의 SPOT용 스택에서 SPOT 전용 부분을 빼고 한 팔 전용으로 만든 버전입니다. 게이트 없이 텔레옵만 담은 버전은 [UMA_PIPER_Teleop_Basic](https://github.com/WeGo-Robotics/UMA_PIPER_Teleop_Basic)이에요.

## 준비물

- **PC:** Ubuntu 22.04 + [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- **conda:** miniconda 또는 miniforge. 없으면 `install.sh`가 설치할지 물어봅니다.
- **하드웨어:** Piper 1대, UMA 핸들 1개, USB-CAN 어댑터 2개 (Piper용, UMA용)

## 1. 받기

이 저장소와, 검증한 버전의 AgileX 저장소 3개를 받습니다. 경로와 커밋은 그대로 써 주세요.

```bash
git clone https://github.com/WeGo-Robotics/UMA_PIPER_Teleop_Single ~/UMA_PIPER_Teleop_Single
cd ~/UMA_PIPER_Teleop_Single

git clone https://github.com/agilexrobotics/UMA_Control src/UMA_Control
git -C src/UMA_Control checkout 9d1cf62

git clone https://github.com/agilexrobotics/UMA_SDK src/UMA_SDK
git -C src/UMA_SDK checkout c5125aa

git clone https://github.com/agilexrobotics/pyAgxArm third_party/pyAgxArm
git -C third_party/pyAgxArm checkout 1b83e72
```

| 저장소 | 역할 |
|---|---|
| UMA_Control | UMA 브리지, Piper 드라이버, 텔레옵 노드 (`patches/UMA_Control.patch`를 얹어 씀) |
| UMA_SDK | UMA 핸들 CAN 통신 |
| pyAgxArm | Piper CAN 통신 |

## 2. 설치 (한 번만)

```bash
./install.sh
```

`install.sh`가 하는 일은 아래와 같아요. 중간에 sudo 비밀번호를 물어볼 수 있습니다. 다시 실행해도 안전해서, 이미 된 단계는 건너뛰어요.
1. apt 패키지 설치
2. 1단계에서 받은 저장소의 커밋 확인
3. UMA_Control 패치 적용
4. rosdep
5. conda 환경 `uma` 생성 (pinocchio, casadi)
6. colcon 빌드
7. 점검

마지막에 `check.sh` 결과가 모두 ✓이면 설치 끝입니다.

## 3. 연결하고 실행

1. Piper와 UMA를 USB-CAN 어댑터로 PC에 연결하고 전원을 켭니다.
2. 실행합니다.
   ```bash
   ./run_teleop.sh
   ```
   - CAN 이름(`single_arm` = Piper, `single_uma` = UMA)은 자동으로 붙어요. 각 CAN에 흐르는 데이터로 Piper와 UMA를 구분합니다. 이때 sudo 비밀번호를 물어볼 수 있어요.
   - "**게이트 시작: 명령이 팔로 갑니다**"가 뜨고 상태 창이 열리면 준비 끝입니다.
3. UMA 안쪽 키를 **한 번** 눌러 텔레옵을 켭니다. 한 번 더 누르면 꺼져요.
4. 끝낼 때는 터미널에서 **Ctrl+C**를 누르거나 상태 창을 닫습니다. 팔은 마지막 자세 그대로 멈춰 있어요.

## 핸들 조작

| 조작 | 동작 |
|---|---|
| UMA 관절 (팔 부분) 움직이기 | Piper J1~J3가 같은 만큼 움직임 |
| 핸들 앞뒤 기울기 | J5 (그리퍼 앞을 올림/내림) |
| 핸들 좌우로 돌리기 | J4 (약하게 따라감) |
| 조이스틱 좌우 | J6 (그리퍼 자체 회전) |
| 조이스틱 상하 | J5 추가 조정 |
| 트리거 | 그리퍼 (쥐면 닫힘) |
| 안쪽 키 한 번 | 텔레옵 켬/끔 |
| 안쪽 키 길게 | 모든 관절 0° 홈 (접힌 자세, 텔레옵 꺼진 상태에서) |
| 바깥 키 | 기능 없음 |

- **키 위치:** 왼손 핸들은 안쪽 키 = K2, 바깥 키 = K1이에요. 오른손은 반대입니다.
- **켜질 때:** 팔이 튀지 않아요. 켜는 순간 팔과 UMA의 차이를 기준으로 삼아 그때부터의 움직임만 따라갑니다.
- **과부하로 멈추면:** 무언가에 부딪히거나 밀리면 창이 빨갛게 바뀌고 "과부하 HOLD"가 표시돼요. 팔은 제자리에 멈춥니다. **텔레옵을 껐다 켜면** 다시 따라가요.

## 문제 해결

```bash
./check.sh          # 설치와 CAN 연결 점검 (아무것도 바꾸지 않음)
```

| 증상 | 확인할 것 |
|---|---|
| `✗ single_arm (Piper) 를 못 찾음` | Piper 전원, USB-CAN 연결. `./check.sh`에 Piper가 보이는지 |
| 키를 눌러도 텔레옵이 안 켜짐 | `logs/vr_teleop_*.log`의 `start refused` 이유 |
| 키 배치가 다름 (안쪽/바깥 키가 반대) | 오른손용 UMA면 `run_teleop.local.sh`에 `HAND=right` |
| J1~J3 중 하나가 반대로 움직임 | `run_teleop.local.sh`에 `UMA_SIGN=1,-1,1`처럼 그 관절만 `-1` |
| 그리퍼가 끝까지 안 벌어지거나 안 닫힘 | 100 mm 그리퍼면 `run_teleop.local.sh`에 `GRIPPER_MAX=0.10` |
| 신호가 어디서 끊기는지 보고 싶음 | `source /opt/ros/humble/setup.bash && /usr/bin/python3 teleop_diag.py` (20초 동안 UMA → 텔레옵 → 게이트 → Piper 각도 기록, 읽기 전용) |

로그는 `logs/`에 남아요(`gate_HHMM.log`, `vr_teleop_HHMM.log`).

## 설정 바꾸기

`run_teleop.local.sh.example`을 `run_teleop.local.sh`로 복사해서 고치면 `run_teleop.sh`의 기본값을 덮어씁니다. 이 파일은 git에 안 올라가요. 보통은 필요 없습니다.

| 값 | 기본 | 내용 |
|---|---|---|
| `HAND` | `left` | UMA 핸들이 왼손용인지 오른손용인지 (키 배치와 관절 방향) |
| `UMA_SIGN` | `1,1,1` | 핸들과 반대로 움직이는 J1~J3는 `-1` |
| `GRIPPER_MAX` | `0.07` | 트리거를 놓았을 때 그리퍼 폭 (m). 100 mm 그리퍼는 `0.10` |
| `ARM_USB`, `UMA_USB` | 비어 있음 | CAN 자동 인식이 안 될 때만 USB 포트 |

## 구성

| 파일 | 내용 |
|---|---|
| `install.sh` | 설치 (2단계) |
| `run_teleop.sh` | 실행: CAN → launch(드라이버, 브리지) → `vr_teleop` → 게이트 |
| `can_setup.sh` | CAN 이름 자동 지정: `single_arm`, `single_uma` (`run_teleop.sh`가 부름) |
| `check.sh` | 점검 |
| `teleop.launch.py` | 팔마다 AgileX 드라이버 + UMA 브리지 |
| `teleop_gate.py`, `arm_safety.py` | 게이트와 상태 창, 팔 명령 안전 로직 |
| `teleop_diag.py` | 신호 추적 진단 |
| `patches/UMA_Control.patch` | UMA_Control에 얹는 hybrid 텔레옵 노드(`vr_teleop`). UMA_PIPER_Teleop `d4d65bf`의 패치에서 정밀 배율만 뺀 것 |
| `conda/sitecustomize.py` | apt의 `ros-humble-pinocchio`가 conda pinocchio를 가리는 문제 해결 (`install.sh`가 복사) |
| `tests/` | 오프라인 테스트: `python3 -m unittest discover -s tests` |

```
UMA ─CAN(single_uma)─▶ /uma_single ─▶ /vr_teleop ─▶ /uma_single ─▶ /teleop_gate ─▶ /agx_arm_ctrl_single ─CAN(single_arm)─▶ Piper
                       (브리지)        (텔레옵)      (브리지)       (게이트)        (드라이버)
```

| 토픽 / 서비스 | 보내는 쪽 → 받는 쪽 | 내용 |
|---|---|---|
| `/uma_single/joint_piper` | 브리지 → 텔레옵 | UMA J1~J3 (Piper 기준) |
| `/single_handle_pose` | 브리지 → 텔레옵 | 핸들 자세 |
| `/uma_single/handle_state` | 브리지 → 텔레옵 | 키, 조이스틱, 트리거 |
| `/control/joint_states_single_raw` | 텔레옵 → 브리지 | 팔 목표 |
| `/single_teleop_enable` | 텔레옵 → 브리지·게이트 | 텔레옵 켜짐 여부 |
| `/control/move_js_single` | 브리지 → 게이트 | 팔 목표 (텔레옵 중) / 홈 |
| `/control/joint_states_single` | 브리지 → 게이트 | 그리퍼 폭 (트리거) |
| `/gate/move_js_single`, `/gate/joint_states_single` | 게이트 → 드라이버 | 안전 검사를 거친 팔·그리퍼 명령 |
| `/feedback/joint_states_single` | 드라이버 → 모두 | Piper 실제 각도 |
| `/gate/status` | 게이트 | 상태 (JSON) |

## 알아 둘 것

- **정지 방식:** Piper는 e-stop이나 disable로 세우지 않습니다(팔이 떨어짐). 정지는 언제나 제자리 유지예요. 드라이버의 `/enable_agx_arm_*`, `/move_home_*`는 게이트를 거치지 않으니 직접 부르지 마세요.
- **`vr_teleop`은 launch 밖에서 띄웁니다.** `ros2 launch` 안에서 띄우면 입력을 약 1초 늦게 처리해서 시작을 거부하는 문제가 있었어요(원인 미확인).
- **펌웨어:** 시험한 Piper는 S-V1.9-1이고, 드라이버는 pyAgxArm `1b83e72`의 `v188` 프로필로 동작했어요. 상태 창에 펌웨어가 표시됩니다.
- **Ctrl+C 메시지:** 종료할 때 `escalating to 'SIGKILL'` 메시지가 나올 수 있어요. 드라이버가 SIGTERM으로 잘 안 꺼져서 생기는 것으로 정상입니다.
