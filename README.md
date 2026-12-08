# RB-Y1 SpaceMouse Teleop

두 대의 3Dconnexion SpaceMouse로 Rainbow Robotics RB-Y1의
양팔을 조작하기 위한 LeRobot teleoperator 플러그인입니다.

## 주요 기능

- 레디자세로 이동한 뒤 양팔을 마우스로 조작 (손 목표를 관절 각도로 풀어 관절 위치 / 관절 임피던스 명령)
- 관절 한도·특이점에 다가가면 서서히 느려져 멈추고, 반대쪽으로는 바로 빠져나옴
- 팔마다 락(포지션락/회전락), 기준 좌표계(베이스/그리퍼), 그리퍼 열기·닫기
- 트래킹·미러링 (메인 팔을 따르는 팔이 같이 움직임)
  - 그리퍼 좌표계, 트래킹, 미러링은 기본으로 꺼져 있습니다. 쓰려면 설정의 `tool_frame_enabled`, `tracking_enabled`, `mirroring_enabled`를 켭니다.
- 축 정렬 (따르는 팔의 앞뒤·좌우·높이를 메인 팔에 맞춤)
- 레디자세 복귀, 로봇이 멈춘 뒤 재초기화
- 모니터 창: 상태, 조작 버튼, 그리퍼 그림, 실행 로그, 팔별 관절 0~6 한도 표시등(관절마다 한도 30° 안으로 들어오면 초록 → 노랑 → 빨강, 마우스를 올리면 남은 각도)

## 사용한 3D 마우스

[3Dconnexion SpaceMouse Wireless (Bluetooth Edition)](https://3dconnexion.com/us/product/spacemouse-wireless/) 두 대를 사용했습니다.
USB 케이블, 블루투스, 3Dconnexion Universal Receiver(동글) 세 가지로 연결할 수 있습니다.
([사용 설명서](https://3dconnexion.com/manuals/spacemouse-wireless/en/Manual_3Dconnexion-SpaceMouse-Wireless_BT_EN.pdf))

> [!CAUTION]
> 동글(Universal Receiver)로 쓰려면 먼저 Windows나 macOS에서 [3DxWare 드라이버](https://3dconnexion.com/drivers/)를 설치하고,
> 마우스를 동글에 등록(페어링)해야 합니다. 리눅스에서는 등록할 수 없습니다.
> 등록하지 않은 동글은 인식은 되지만 마우스 입력이 들어오지 않습니다.

## 요구사항

- Linux (Ubuntu)
- Python 3.12
- LeRobot, RB-Y1 Python SDK (아래 `pip install`에서 함께 설치됩니다)
- SpaceMouse 두 대
- HIDAPI
- 그래픽 화면 (모니터 창을 쓸 때)

## 설치

HIDAPI를 설치합니다.

```bash
sudo apt update
sudo apt install libhidapi-dev
```

저장소를 받습니다.

```bash
git clone https://github.com/JeonSangMin-sw2/rby1_3d_mouse_teleop.git
cd rby1_3d_mouse_teleop
```

이미 쓰고 있는 Python 환경(예: LeRobot 콘다 환경)을 활성화한 상태에서 패키지를 설치합니다.

```bash
pip install -e ".[ui]"
```

- `[ui]`는 모니터 창에 쓰는 `PySide6`를 함께 설치합니다.
- 설치하면 `rby1-spacemouse-teleop` 명령이 생깁니다.

### Jetson 등 aarch64 PC에서 PySide6 설치

PyPI의 `PySide6`는 aarch64용으로 glibc 2.39 이상(Ubuntu 24.04 이상)만 있어서, Ubuntu 22.04 기반 Jetson에서는
`pip install`이 소스 빌드로 넘어가 실패합니다. 이때는 **콘다 환경을 활성화한 상태에서** conda-forge로 먼저 설치한 뒤
위 `pip install`을 실행합니다. `conda install`은 지금 활성화된 콘다 환경에 설치됩니다.

```bash
conda activate lerobot
```

```bash
conda install -c conda-forge pyside6
```

### (선택) 별도 가상환경 만들기

LeRobot 환경 없이 따로 쓰려면 Python 가상환경을 만들고 활성화한 뒤 위 `pip install`을 실행합니다.
LeRobot 환경에 넣어 쓸 때는 필요 없습니다.

```bash
sudo apt install python3.12-venv
python3.12 -m venv .venv
source .venv/bin/activate
```

## SpaceMouse 연결 설정

기본 설정에서는 `/dev/hidraw*` 장치를 root만 열 수 있어서, SpaceMouse가 감지되어도
`Failed to open device` 오류가 나고 입력을 읽을 수 없습니다.
3Dconnexion 장치(vendor ID `256f`)에 접근 권한을 주는 udev 규칙을 추가합니다.

```bash
echo 'KERNEL=="hidraw*", KERNELS=="*:256F:*", MODE="0660", GROUP="plugdev", TAG+="uaccess"' \
  | sudo tee /etc/udev/rules.d/99-spacemouse.rules
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

사용자가 `plugdev` 그룹에 있어야 합니다. `groups` 출력에 `plugdev`가 없으면 추가하고
**로그아웃 후 다시 로그인**(또는 재부팅)합니다.

```bash
sudo usermod -aG plugdev $USER
```

마우스를 다시 꽂은 뒤 SpaceMouse 경로가 `root plugdev`, `crw-rw----`로 보이면 적용된 것입니다.

```bash
ls -l /dev/hidraw*
```

> [!CAUTION]
> - `sudo chmod`로 직접 바꾼 권한은 마우스를 뺐다 꽂으면 사라집니다. 권한은 위 udev 규칙으로만 주세요.
> - SSH나 원격 접속으로 실행하면 `plugdev` 그룹이 꼭 필요합니다. 규칙의 `uaccess`는 화면에 직접 로그인한 사용자에게만 권한을 줍니다.
> - `/dev/hidraw*` 번호는 다시 꽂거나 재부팅하면 바뀔 수 있습니다. 마우스와 팔의 연결은 실행할 때마다 다시 정합니다.
> - 무선 마우스의 연결이 끊겨도 `/dev/hidraw*` 경로는 남아 있을 수 있습니다. 경로가 보인다고 연결된 것은 아닙니다.
> - 마우스가 다른 PC에 블루투스로 연결되어 있으면 그쪽으로만 입력이 갑니다. 다른 PC의 블루투스 연결을 끊고 쓰세요.

## SpaceMouse 인식 확인

두 SpaceMouse를 연결하고 실행합니다.

```bash
python check_mouse.py
```

감지된 마우스와 열기 결과를 보여 준 뒤, 6축 값과 버튼을 0.1초마다 출력합니다.
마우스를 움직였을 때 값이 바뀌면 됩니다. 값이 계속 0이면 전원과 연결 상태를 확인하세요. `Ctrl+C`로 끝냅니다.

## 마우스 초기화

텔레옵을 시작하면 먼저 터미널에서 마우스 초기화를 합니다.
마우스를 어느 방향으로 밀면 로봇 팔이 앞으로 가게 할지를 정하는 단계입니다.

1. `[오른팔]` 안내가 나오면, 오른팔에 쓸 마우스를 **로봇이 앞으로 가길 원하는 방향**으로 밀고 0.5초 유지합니다.
   움직인 마우스가 오른팔 마우스가 됩니다.
2. `마우스에서 손을 떼주세요`가 나오면 손을 뗍니다.
3. `[왼팔]`도 남은 마우스로 같은 방법으로 합니다.

- 위로 들어올리면 위, 누르면 아래입니다. 좌우는 앞 방향에 맞춰 자동으로 정해집니다.
- 대각선으로 밀면 다시 밀라고 안내합니다. 두 마우스를 동시에 움직이면 인식하지 않습니다.

## 텔레옵 실행

> [!WARNING]
> 로봇이 움직입니다. 주변을 비우고 비상정지 스위치 위치를 확인하세요.

### 설정

설정은 [`src/lerobot_teleoperator_spacemouse4rby1/settings.yaml`](src/lerobot_teleoperator_spacemouse4rby1/settings.yaml)에서
바꿉니다. 키마다 설명이 달려 있습니다. 키를 빠뜨리거나 모르는 키가 있으면 시작할 때 알려 주고 멈춥니다.

| 키 | 설명 |
|---|---|
| `robot_address` | 로봇 주소. `127.0.0.1:50051`은 시뮬레이터, `192.168.30.1:50051`은 실물 |
| `impedance_enabled` | `true`면 관절 임피던스 명령, `false`면 관절 위치 명령 |
| `unlimited_mode` | control manager를 unlimited mode로 켬 (켤 때 관절 범위를 검사하지 않음) |
| `log_enabled` | 실행 기록(CSV)을 프로젝트의 `logs/`에 남길지 |
| `ui_enabled` | 모니터 창을 띄울지. `false`면 창 없이 상태를 터미널에 출력 |
| `use_gripper` | 그리퍼를 쓸지. 로봇의 UPC에서 실행할 때만 `true`. 시작할 때 툴 플랜지를 12V로 맞추고 그리퍼 homing |
| `max_gripper_open` | 그리퍼를 열었을 때 벌어지는 정도 0~1000 (1000 = 끝까지) |
| `tcp_offset_m` | 마우스 이동·회전의 기준점. 그리퍼 몸통 좌표계 [m]. `[0, 0, -0.133]`이면 두 손가락 끝 사이 |
| `ready_pose_deg`, `ready_minimum_time_s` | 레디자세 [deg]와 레디자세로 가는 시간 [s]. 기본은 rby1-sdk 예제의 기본 레디자세. 시작할 때 검사해, 관절 한도 밖이거나 링크끼리 겹치면 움직이지 않고 멈추고, 한도 근처·특이점 근처·링크가 가까우면 경고함 |
| `linear_velocity`, `angular_velocity` | 마우스를 끝까지 밀었을 때 손의 속도 [m/s], [rad/s] |
| `acceleration_limit_scaling` | 관절 가속도 한도 = URDF 한도 × 이 값 (0~1). 관절 속도가 커지는 쪽만 제한 |
| `command_minimum_time_s` | 관절 명령 하나가 목표까지 가는 최소 시간 [s]. 움직임이 끊기면 늘리고, 반응이 늦으면 줄임 |
| `elbow_limit_rad` | 팔꿈치(arm_3) 범위 [rad]. 상한 -10°로 팔이 다 펴지지 않게 함 |
| `arm_2_inward_limit_rad` | 위팔 돌림(arm_2)이 몸 안쪽으로 갈 수 있는 각 [rad] (오른팔 상한, 왼팔 하한) |
| `align_velocity` | 축 정렬(`x`, `y`, `z` 키) 속도 [m/s] |
| `torso_enabled` | 몸통도 IK에 쓸지. 아직 구현하지 않아 `true`면 시작할 때 멈춤 |
| `ik_posture_weight` | 관절마다 덜 움직이려는 정도. 크면 그 관절이 덜 움직임 |
| `ik_limit_margin_rad`, `ik_singular_margin_rad` | 관절 한도·특이점 여유 [rad]. 이 안으로 들어오면 팔 모양을 여유에서 멀어지는 쪽으로 바꾸고, 레디자세 검사에서 특이점 근처로 경고 |
| `max_target_lead_m`, `max_target_lead_rad` | 목표가 실제 자세보다 앞설 수 있는 최대 거리·각도 |
| `arm_stiffness`, `arm_torque_limit`, `arm_damping_ratio` | 관절 임피던스 게인 |
| `impedance_max_target_lead_m`, `impedance_max_target_lead_rad` | 목표 선행 한도 (임피던스). 실물에서 덜 움직이면 늘림 |
| `ik_swivel_speed_rad_s` | 입력 중에 팔꿈치 돌림각(팔 모양)을 바꾸는 최대 속도. 0이면 끔 |
| `ik_margin_weight`, `ik_swivel_ready_weight` | 팔 모양 비용의 세기: 한도·특이점 여유 안으로 들어온 만큼, 레디자세 돌림각에서 벗어난 만큼 |
| `ik_comfort_enabled` | `true`면 사람 팔 경향 비용(편한 관절 범위, 팔꿈치 높이)도 팔 모양에 더함 |
| `ik_comfort_range_deg`, `ik_comfort_range_weight`, `ik_elbow_rise_weight` | 편한 관절 범위(오른팔 기준, 왼팔은 대칭)와 세기, 팔꿈치가 레디보다 올라간 만큼의 비용 세기 |
| `collision_check_enabled` | 팔끼리·몸통과 가까워지면 경고하고 막을지. **기본 `false`(꺼짐)** |
| `collision_distance_m`, `collision_release_margin_m` | 충돌 경고 거리와, 경고가 풀리는 데 필요한 추가 거리 [m] |
| `main_arm` | 메인 팔 (`right` / `left`). 트래킹·미러링과 축 정렬의 기준 |
| `deadzone` | 이보다 작은 마우스 입력은 무시 |
| `axis_filter_ratio` | 가장 크게 민 축의 이 비율 이하인 축은 무시 (0이면 끔) |
| `translation_curve_temperature`, `rotation_curve_temperature` | 감도 곡선 (이동 / 회전). 클수록 조금 밀었을 때 더 천천히 움직임. 0이면 민 만큼 비례 |
| `tool_frame_enabled` | 마우스 오른쪽 버튼으로 기준 좌표계를 그리퍼로 바꿀 수 있게 할지. **기본 `false`(꺼짐)**. 끄면 손목만 돌리기(그리퍼 좌표계 z축 회전 때 arm_6만 사용)도 쓰지 않음 |
| `mirroring_enabled`, `tracking_enabled` | 미러링(`m`), 트래킹(`t`)을 쓸지. **기본 `false`(꺼짐)**. 꺼져 있으면 키·창 버튼을 무시함 |

### 실행

```bash
rby1-spacemouse-teleop
```

1. 터미널 안내에 따라 [마우스 초기화](#마우스-초기화)를 합니다.
2. 로봇이 연결되고 레디자세로 이동합니다. (약 5초)
3. 마우스대로 각 팔이 움직입니다.
4. 창을 닫거나 터미널에서 `Ctrl+C`를 누르면 끝납니다. 로봇 전원과 서보는 끄지 않습니다.

관절 한도나 특이점에 다가가면 그 방향으로만 서서히 느려지며 멈추고, 어느 한도·특이점 때문인지 로그로 알려 줍니다.
반대쪽으로는 바로 움직입니다. 손을 떼면 남은 만큼 더 가고, 그 거리를 최대 속도로 가는 시간 + 0.5초 안에 닿지 못하면(팔꿈치가 거의 펴진 자세 등) 그 자리에 멈춥니다.
로봇이 스스로 제어를 멈추면(관절 상태 이상 등) 원인을 보여 주고 기다립니다.
이때 키보드 `i`를 누르면 다시 레디자세로 돌아가 이어서 조작할 수 있습니다.

> [!NOTE]
> 재초기화(`i`)한 뒤에는 프로그램을 끝낼 때까지 unlimited mode(관절 범위 검사 안 함)로 제어합니다.

### 버튼과 키보드

| 입력 | 동작 |
|---|---|
| 마우스 왼쪽 버튼 | 그 팔의 락 변경: 락 없음 → 포지션락 → 회전락 |
| 마우스 오른쪽 버튼 | 그 팔의 기준 좌표계 변경: 베이스 ↔ 그리퍼 (`tool_frame_enabled`일 때) |
| 마우스 두 버튼 동시에 | 그 팔 그리퍼 열기 / 닫기 |
| 키보드 `r` | 양팔 레디자세로 돌아가기 |
| 키보드 `i` | 재초기화 (로봇이 멈췄을 때만) |
| 키보드 `m` | 미러링 켜기 / 끄기 (`mirroring_enabled`일 때) |
| 키보드 `t` | 트래킹 켜기 / 끄기 (`tracking_enabled`일 때) |
| 키보드 `x`, `z` | 따르는 팔의 앞뒤(x) / 높이(z)를 메인 팔에 맞춤 |
| 키보드 `y` | 따르는 팔의 좌우(y)를 메인 팔과 대칭으로 맞춤 |

키보드는 모니터 창에서 바로 누르거나(창의 버튼을 눌러도 됨), 터미널에 입력하고 Enter를 누릅니다.

### 실행 기록과 반응성 측정

`log_enabled`면 `logs/teleop_<시각>.csv`에 제어 주기마다 입력·목표·명령·실제 TCP 자세와 관절 각도를 남기고,
그 실행에 적용된 설정 값을 `logs/teleop_<시각>_settings.yaml`로 함께 남깁니다.
명령(`command`) 열은 그 주기 IK를 풀기 시작할 때의 명령 TCP 자세(직전 주기에 보낸 명령)입니다.
뒤쪽의 IK 열은 원인 조사용입니다: 보낸 관절 명령(`cmd_q`), 속도·가속도 제한 전 IK 해(`ik_step`, deg/s), 최소 특이값과
특이점 감쇠, 팔꿈치 굽혀 빼기 여부, 팔 모양 항(0 안 씀·1 씀·2 버림), 관절 속도 상한 대비 비(1 넘으면 해 전체를 줄임),
가속도 제한이 깎은 양, IK 안 가속도 범위에 걸린·양보한 관절 수(`accel_active`, `accel_yield`), IK 풀이 시간(`solve_ms`),
다가가는 속도 상하한에 걸린 관절(`관절+/-원인`, 원인 0~6 관절 한도·7~9 회전축 쌍).

```bash
python scripts/lead_metrics.py logs/teleop_<시각>.csv
```

끝까지 밀었을 때의 평균 속도(설정 대비), 선행 한도에 걸린 비율, 명령→실제 지연, 목표가 명령보다 앞선 양,
손 뗀 뒤 더 간 거리, 반대로 민 뒤 반응 시간을 보여 줍니다. 명령 열이 없는 예전 기록은 지연·쌓임 지표만 빠집니다.

마우스 없이 같은 입력으로 반복 비교하려면 시뮬레이터를 띄우고 재생합니다.
`robot_address`가 `127.0.0.1:50051` / `localhost:50051`이 아니면 실행하지 않습니다.

```bash
python scripts/replay_input.py                                   # 모든 구간, 메인 팔
```
```bash
python scripts/replay_input.py --scenarios free_x limit_x --side left
```
```bash
python scripts/replay_input.py --set max_target_lead_m=0.03   # 이번 재생에만 설정 변경
```

| 구간 | 입력 |
|---|---|
| `free_x`, `free_z` | 레디 위치 기준 ±7 cm 앞뒤 / 위아래 왕복 (손 뗌 3번, 곧바로 반대로 밀기 1번) |
| `rotate_z` | z축 ±0.35 rad 왕복 |
| `limit_x` | 앞으로 4초 밀어 팔꿈치 한도·특이점까지 간 뒤 곧바로 되돌리기 |
| `limit_y`, `limit_z` | 옆(-y, 오른팔 바깥쪽) / 위(+z)로 같은 방식. 왼팔로 돌리면 `limit_y`는 몸 안쪽으로 민다 |

같은 설정으로 여러 번 돌려 설정끼리 평균 ± 표준오차로 비교하려면 `sweep.sh`로 기록 목록을 모으고 `reversal_metrics.py`로 봅니다.
되돌리기 구간의 반대쪽 튐·옆 흔들림·빠져나온 거리, 손 방향각, 후처리(속도 축소·가속도 제한) 걸림 비율, IK 풀이 시간도 보여 줍니다.

```bash
scripts/sweep.sh runs.txt 기준 5
```
```bash
scripts/sweep.sh runs.txt 선행3cm 5 --set max_target_lead_m=0.03
```
```bash
python scripts/reversal_metrics.py $(cat runs.txt)
```

## LeRobot에서 쓰기 (`rby1_3d_mouse`)

LeRobot 0.7과 공식 로봇 플러그인 [`lerobot_robot_rby1`](https://github.com/RainbowRobotics/rby1-lerobot) 0.3.1이 설치된 환경에
이 패키지를 설치하면 teleoperator `rby1_3d_mouse`가 등록됩니다. 로봇 명령은 공식 로봇 플러그인(`--robot.type=rby1`)이 보내고,
`rby1_3d_mouse`는 관절 목표(`right_arm_0..6.pos`, `left_arm_0..6.pos` [rad])와 그리퍼 목표(`*_gripper_0.pos`, 1 열림·0 닫힘)를 냅니다.

- 연결할 때 로봇을 `settings.yaml`의 레디자세로 옮깁니다. 공식 로봇이 자기 레디자세로 다시 옮기지 않게 `--robot.move_to_ready_on_connect=false`를 줍니다.
  첫 주기에 팔이 레디자세에서 2° 넘게 벗어나 있으면 멈춥니다.
- `--teleop.address`는 `--robot.address`와 같은 값을 줍니다. 텔레옵은 이 주소의 로봇 자세로 IK를 풉니다.
- IK는 기존 실행(`rby1-spacemouse-teleop`)과 같은 계산을 10 ms 단위로 지난 호출 뒤 흐른 시간만큼 풉니다. `settings.yaml` 값을 쓰고
  `robot_address`, `use_gripper`, `impedance_enabled`는 이 경로에서 쓰지 않습니다(그리퍼·임피던스는 `--robot.*`로 정함).
- 미러링·트래킹·정렬 키와 모니터 창은 이 경로에서 쓰지 않습니다. `log_enabled`면 실행 기록은 `logs/`에 같은 형식으로 남습니다.
- 공식 로봇은 연결할 때 관절 위치 명령 필터를 기본 5 Hz로 바꿉니다(그 세션에만, 끊으면 되돌림. 시뮬레이터 기본값은 15 Hz이고 기존 실행은 그 값을 그대로 씀).
  시뮬레이터에서 5 Hz는 손이 기존 실행보다 약 18% 느리게 따라오고(15 Hz는 약 6%) limit_x에서 팔꿈치를 덜 폈습니다.
  아래 명령은 `--robot.joint_position_cutoff_frequency=50`을 씁니다. 50 Hz에서의 추종성·떨림은 아직 재지 않았습니다.

```bash
lerobot-teleoperate --robot.type=rby1 --robot.address=127.0.0.1:50051 --robot.use_gripper=false --robot.move_to_ready_on_connect=false --robot.joint_min_time=0.1 --robot.joint_startup_ramp_duration=0 --robot.joint_position_cutoff_frequency=50 --teleop.type=rby1_3d_mouse --teleop.address=127.0.0.1:50051 --fps=30
```
```bash
lerobot-record --robot.type=rby1 --robot.address=127.0.0.1:50051 --robot.use_gripper=false --robot.move_to_ready_on_connect=false --robot.joint_min_time=0.1 --robot.joint_startup_ramp_duration=0 --robot.joint_position_cutoff_frequency=50 --teleop.type=rby1_3d_mouse --teleop.address=127.0.0.1:50051 --dataset.repo_id=local/rby1_3d_mouse --dataset.single_task="pick" --dataset.num_episodes=2 --dataset.episode_time_s=30 --dataset.reset_time_s=10 --dataset.fps=30 --dataset.push_to_hub=false
```
```bash
lerobot-replay --robot.type=rby1 --robot.address=127.0.0.1:50051 --robot.use_gripper=false --robot.move_to_ready_on_connect=false --robot.joint_min_time=0.1 --robot.joint_startup_ramp_duration=0 --robot.joint_position_cutoff_frequency=50 --dataset.repo_id=local/rby1_3d_mouse --dataset.episode=0
```

실물에서는 주소를 `192.168.30.1:50051`로, 그리퍼가 있으면 `--robot.use_gripper=true`로 바꿉니다.
`lerobot-replay`는 레디자세에서 시작해야 첫 프레임으로 튀지 않습니다(이 경로에는 레디자세로만 옮기는 명령이 아직 없음).

시뮬레이터 시험용으로 마우스 대신 재생 구간 하나를 넣는 `rby1_3d_mouse_replay`도 있습니다(시뮬레이터 주소에서만 만들어짐).

```bash
lerobot-teleoperate --robot.type=rby1 --robot.address=127.0.0.1:50051 --robot.use_gripper=false --robot.move_to_ready_on_connect=false --robot.joint_min_time=0.1 --robot.joint_startup_ramp_duration=0 --robot.joint_position_cutoff_frequency=50 --teleop.type=rby1_3d_mouse_replay --teleop.address=127.0.0.1:50051 --teleop.scenario=limit_x --fps=30 --teleop_time_s=7.5
```

## 구조

![RB-Y1 SpaceMouse 텔레옵 구조](architecture.png)

## 참고 프로젝트

- [LeRobot](https://github.com/huggingface/lerobot)
- [rby1-lerobot](https://github.com/RainbowRobotics/rby1-lerobot)
- [rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk)
- [PySpaceMouse](https://spacemouse.kubaandrysek.cz/)
