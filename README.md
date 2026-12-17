# RB-Y1 3D 마우스 텔레옵

3D 마우스(3Dconnexion SpaceMouse) 두 대로 Rainbow Robotics RB-Y1의 양팔을 조작합니다.
`rby1_3d_mouse_teleop.py` 파일 하나로 로봇 연결, 레디자세, 텔레옵, 터미널 모니터까지 실행됩니다.

| 파일 | 하는 일 |
|---|---|
| `rby1_3d_mouse_teleop.py` | 텔레옵 전체. 설정은 파일 맨 위에 있습니다 |
| `check_mouse.py` | 마우스가 인식되고 입력이 들어오는지 확인 (로봇은 쓰지 않음) |
| `requirements.txt` | 설치할 파이썬 패키지 |

## 순서

1. [설치](#1-설치)
2. [3D 마우스 준비](#2-3d-마우스-준비): 연결 → 접근 권한 → `check_mouse.py`로 확인
3. [실행](#3-실행)

## 1. 설치

Ubuntu, Python 3.12에서 씁니다.

```bash
sudo apt install libhidapi-dev python3.12-venv
```

```bash
git clone https://github.com/JeonSangMin-sw2/rby1_3d_mouse_teleop.git
```

```bash
cd rby1_3d_mouse_teleop
```

```bash
python3.12 -m venv .venv
```

```bash
source .venv/bin/activate
```

```bash
pip install -r requirements.txt
```

로봇 UPC처럼 이미 `rby1-sdk`가 설치된 환경이면 가상환경을 만들지 않고 그 환경에서 빠진 것만 설치해도 됩니다.

```bash
pip install pyspacemouse==2.1.0 scipy
```

## 2. 3D 마우스 준비

마우스를 처음 쓰는 PC에서 한 번만 하면 됩니다.

### 2-1. 연결

[SpaceMouse Wireless (Bluetooth Edition)](https://3dconnexion.com/us/product/spacemouse-wireless/) 두 대를 USB 케이블, 블루투스,
동글(3Dconnexion Universal Receiver) 중 하나로 연결합니다. ([사용 설명서](https://3dconnexion.com/manuals/spacemouse-wireless/en/Manual_3Dconnexion-SpaceMouse-Wireless_BT_EN.pdf))

> [!CAUTION]
> 동글로 쓰려면 먼저 Windows나 macOS에서 [3DxWare 드라이버](https://3dconnexion.com/drivers/)를 설치하고 마우스를 동글에
> 등록(페어링)해야 합니다. 리눅스에서는 등록할 수 없습니다. 등록하지 않은 동글은 인식은 되지만 입력이 들어오지 않습니다.

### 2-2. 접근 권한

기본 상태에서는 마우스 장치(`/dev/hidraw*`)를 root만 열 수 있어 `Failed to open device` 오류가 납니다.
3Dconnexion 장치에 접근 권한을 주는 규칙을 추가합니다.

```bash
echo 'KERNEL=="hidraw*", KERNELS=="*:256F:*", MODE="0660", GROUP="plugdev", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/99-spacemouse.rules
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

사용자가 `plugdev` 그룹에 있는지 봅니다. 출력에 `plugdev`가 없으면 아래 명령으로 추가하고 **로그아웃 후 다시 로그인**합니다.

```bash
groups
```

```bash
sudo usermod -aG plugdev $USER
```

마우스(또는 동글)를 다시 꽂은 뒤 `crw-rw----`, `root plugdev`로 보이는 줄이 있으면 적용된 것입니다.

```bash
ls -l /dev/hidraw*
```

### 2-3. 확인

```bash
python check_mouse.py
```

감지된 마우스를 보여 준 뒤 6축 값과 버튼을 0.1초마다 출력합니다. 마우스를 움직일 때 값이 바뀌고 `입력 중`이 나오면 됩니다.
두 대를 각각 움직여 보고 `Ctrl+C`로 끝냅니다. 동글 하나가 장치 여러 개로 보이는 것은 정상입니다.

### 2-4. 안 될 때

| 증상 | 확인할 것 |
|---|---|
| `연결된 SpaceMouse를 찾지 못했습니다` | 케이블·동글이 꽂혀 있는지, 마우스 전원이 켜져 있는지 |
| `열기 실패 … 권한이 없습니다` | [2-2](#2-2-접근-권한)의 규칙과 `plugdev` 그룹. SSH로 실행하면 `plugdev` 그룹이 꼭 필요합니다 |
| 인식은 되는데 값이 계속 0 | 마우스 전원, 동글 등록 여부, 다른 PC에 블루투스로 연결돼 있지 않은지 |
| 다시 꽂으니 권한이 사라짐 | `sudo chmod`로 바꾼 권한은 남지 않습니다. 2-2의 규칙을 쓰세요 |

## 3. 실행

> [!WARNING]
> 로봇이 움직입니다. 주변을 비우고 비상정지 스위치 위치를 확인하세요. 팔끼리 부딪히거나 몸통에 부딪혀도 막지 않습니다.

시뮬레이터 (같은 PC에서 실행 중일 때):

```bash
python rby1_3d_mouse_teleop.py --address 127.0.0.1:50051 --mode position --no_gripper
```

실물 (로봇 UPC에서):

```bash
python rby1_3d_mouse_teleop.py --address 192.168.30.1:50051 --mode impedance
```

| 옵션 | 뜻 |
|---|---|
| `--address` | 로봇 주소. 안 주면 시뮬레이터(`127.0.0.1:50051`) |
| `--mode` | `position` 관절 위치(기본), `impedance` 관절 임피던스 |
| `--no_gripper` | 그리퍼를 쓰지 않음. 시뮬레이터이거나 그리퍼가 없을 때 붙입니다. 안 붙이면 시작할 때 그리퍼가 양 끝까지 움직입니다(homing) |
| `--log` | [실행 기록](#실행-기록)을 `logs/`에 남김. 안 붙이면 남기지 않습니다 |

실행하면 이 순서로 진행됩니다.

1. **마우스 초기화:** 안내에 따라 오른팔에 쓸 마우스를 **로봇이 앞으로 가길 원하는 방향**으로 0.5초 밀고 뗍니다. 왼팔도 같은 방법으로 합니다.
   먼저 민 마우스가 오른팔 마우스가 됩니다. 대각선으로 밀면 다시 하라고 안내합니다.
2. **로봇 연결과 레디자세 이동:** 약 5초 걸립니다. 이동 중 `Ctrl+C`를 누르면 이동을 취소하고 끝냅니다.
3. **텔레옵:** 모니터 화면이 뜨고 마우스대로 팔이 움직입니다.

끝내면 명령을 멈추고 연결을 끊습니다. 로봇 전원과 서보는 끄지 않습니다.

### 조작

| 입력 | 동작 |
|---|---|
| 마우스 밀기 / 들기·누르기 | 손 이동 (앞뒤·좌우 / 위아래) |
| 마우스 비틀기·기울이기 | 손 회전 |
| 마우스 왼쪽 버튼 | 그 팔의 락 변경: 없음 → 포지션락(이동 막음) → 회전락(회전 막음) |
| 마우스 두 버튼 동시에 | 그 팔 그리퍼 열기 / 닫기 |
| 키보드 `r` | 양팔 레디자세로 돌아가기 |
| 키보드 `i` | 재초기화 (로봇이 스스로 제어를 멈췄을 때만). 이후 끝낼 때까지 unlimited 모드로 제어합니다 |
| 키보드 `Ctrl+C` | 종료 |

키보드는 Enter 없이 바로 누릅니다.

### 모니터 화면

| 줄 | 뜻 |
|---|---|
| 상태, 제어 주기 | `정상`이 아니면 빨강. 주기는 10 ms가 정상 |
| 속도 보상 | 임피던스 속도 보상으로 앞서 보낸 손 이동. 꺼져 있으면 0 |
| 걸린 필터 | 지금 그 팔의 움직임을 바꾸고 있는 필터 |
| 손 위치 | 명령-실제는 로봇이 명령보다 늦은 양, 목표-실제는 마우스 목표가 앞서 있는 양 |
| 명령 / 실제 / 명령-실제 | 관절별 각도 [deg] |
| 특이점까지 | 특이점에서 겹치는 두 회전축 사이 각. 0°에 가까울수록 특이점. 15° 안이면 노랑, 5° 안이면 빨강 |
| 팔꿈치 돌림각 | 어깨→손목 축 둘레에서 팔꿈치가 있는 각. 0° 위, ±180° 아래. `ELBOW_SIDE`로 붙잡는 중이면 노랑, 손 목표 때문에 못 붙잡으면 빨강 |

## 설정

`rby1_3d_mouse_teleop.py` 맨 위의 값을 바꿉니다. 값마다 설명이 있고, 잘못된 값이면 로봇을 움직이기 전에 멈춥니다.
자주 바꾸는 것은 `LINEAR_VELOCITY`·`ANGULAR_VELOCITY`(손 속도), `ARM_STIFFNESS`·`ARM_TORQUE_LIMIT`(임피던스 게인),
`READY_POSE_DEG`(레디자세), `COMMAND_MINIMUM_TIME_S`(명령 최소 시간)입니다.

`HOLD_ON_RELEASE`(기본 `True`)면 마우스를 떼는 순간 손이 그 자리에 멈춥니다. 대신 로봇이 늦어 있던 만큼 덜 갑니다.
`False`면 떼어도 마우스로 보낸 목표까지 마저 갑니다.

`ELBOW_SIDE`(기본 `"down"`)는 팔꿈치가 어깨→손목 축 둘레에서 아래쪽 반에만 머물게 합니다. 경계는 수평입니다.
`"up"`이면 위쪽 반, `None`이면 끕니다. 손 목표가 먼저라서, 손을 그 자리에 두려면 팔꿈치가 넘어가야 하는 자세에서는 넘어갑니다.

### 임피던스 속도 보상

임피던스는 명령과 실제 각도가 벌어져야 힘을 내서 위치 제어보다 늦게 따라옵니다. 늦은 만큼은 손을 뗄 때 덜 가는 양이 됩니다.
`IMPEDANCE_LINEAR_LEAD_S`·`IMPEDANCE_ANGULAR_LEAD_S`를 0보다 크게 하면, 명령 손 속도 × 그 시간만큼 앞선 자세(손 공간 직선 위)를 보내 지연을 줄입니다.
기본은 0.3초로, 시뮬레이터(강성 150)에 맞춘 값입니다. 이때 지연이 약 0.45초에서 0.11~0.19초로 줄었습니다.
시뮬레이터는 관절 관성·감쇠가 커서 실물과 다르므로, **실물이나 다른 로봇에서는 아래처럼 다시 맞춥니다.**

1. 두 값을 0으로 바꿔 실행해, 마우스를 끝까지 민 채 모니터의 `명령-실제` mm를 봅니다.
2. 지연 ≈ `명령-실제` ÷ `LINEAR_VELOCITY`입니다. 예: 45 mm ÷ 0.1 m/s = 0.45초.
3. 그 지연보다 작은 값부터 넣어 봅니다. 지연보다 크면 멈추거나 방향을 바꿀 때 목표를 넘어갑니다.

### 필터

`FILTERS`에서 하나씩 켜고 끕니다. **지금은 하나씩 확인하려고 모두 꺼 두었습니다.**

| 번호 | 이름 | 하는 일 |
|---|---|---|
| 1 | `joint_speed_cap` | 관절 속도가 URDF 한도의 30%를 넘으면 손 전체를 느리게 |
| 2 | `accel_limit` | 관절 속도가 급히 변하지 않게 |
| 3 | `joint_limit_slowdown` | 관절 한도에 다가갈수록 그 관절을 느리게 |
| 4 | `singular_damping` | 특이점 바로 앞에서 관절이 튀지 않게 |
| 5 | `singular_slowdown` | 특이점에 다가가는 관절을 느리게. 켜면 손목이 arm_5 = 0°를 넘지 못해 회전이 막힙니다 |
| 6 | `elbow_retract` | 팔이 거의 펴졌을 때 당기면 팔꿈치부터 굽힘 |
| 7 | `posture` | 남는 자유도로 팔꿈치를 돌려 한도·특이점을 피함 |
| 8 | `settle` | 손을 뗀 뒤 목표에 닿지 못하면 그 자리에서 멈춤 |
| 9 | `joint_lead` | 임피던스 전용. 관절 명령이 토크 한도로 낼 수 있는 것보다 앞서지 않게 |
| 10 | `axis_filter` | 마우스에서 작게 밀린 축 무시 |
| 11 | `curve` | 조금 밀면 더 천천히 (감도 곡선) |

모두 꺼도 관절 한도, URDF 최대 관절 속도, 목표 앞섬 한도(`MAX_TARGET_LEAD_*`), 마우스 데드존은 남습니다.

> [!CAUTION]
> 필터를 모두 끈 상태는 시뮬레이터에서만 쓰세요. 시뮬레이터가 아닌 주소로 실행하면 꺼진 필터를 보여 주고 `yes`를 입력받습니다.

## 실행 기록

`--log`를 붙여 실행하면 `logs/teleop_<시각>.csv`에 주기마다 입력, 목표·명령·실제 손 자세, 관절 각도, IK 상태를 남기고,
그때의 설정을 `logs/teleop_<시각>_settings.yaml`로 함께 남깁니다. `logs/`는 git에 올리지 않습니다.

## 참고 프로젝트

- [rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk) (`examples/python/35_leader_arm_teleop_with_monitor.py`의 실행 방식을 따름)
- [PySpaceMouse](https://spacemouse.kubaandrysek.cz/)
