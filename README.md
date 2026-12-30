# RB-Y1 3D Mouse Teleop

Control both arms of a Rainbow Robotics RB-Y1 with two 3D mice (3Dconnexion SpaceMouse), and record [LeRobot](#lerobot) datasets with the same teleop.

1. [Installation](#1-installation)
2. [3D mouse setup](#2-3d-mouse-setup)
3. [Running](#3-running) · [Controls](#controls) · [Settings](#settings)
4. [Force/torque sensor check](#forcetorque-sensor-check)
5. [LeRobot](#lerobot): teleoperate and record
6. [Troubleshooting](#troubleshooting)

| File | Purpose |
|---|---|
| `examples/rby1_3d_mouse_teleop.py` | Standalone teleop. Settings are at the top of the file |
| `check_mouse.py`, `check_ft.py` | Check the mice / the wrist force/torque sensors (the robot does not move) |
| `lerobot_teleoperator_spacemouse4rby1/` | LeRobot plugin: teleoperator `spacemouse4rby1` and robot `rby1_ft` |

## 1. Installation

Used on Ubuntu with Python 3.12.

```bash
sudo apt install libhidapi-dev
```

```bash
git clone https://github.com/JeonSangMin-sw2/rby1_3d_mouse_teleop.git
```

```bash
cd rby1_3d_mouse_teleop
```

**Optional: virtual environment.** Skip this if you use conda (activate your conda environment instead) or if `rby1-sdk` is already installed, e.g. on the robot UPC.

```bash
sudo apt install python3.12-venv
```

```bash
python3.12 -m venv .venv
```

```bash
source .venv/bin/activate
```

**Packages:**

```bash
pip install -r requirements.txt
```

If `rby1-sdk` is already installed, install only what is missing instead:

```bash
pip install pyspacemouse==2.1.0 scipy
```

## 2. 3D mouse setup

Needed only once per PC.

### 2-1. Connect

Connect two [SpaceMouse Wireless (Bluetooth Edition)](https://3dconnexion.com/us/product/spacemouse-wireless/) units by USB cable, Bluetooth,
or dongle (3Dconnexion Universal Receiver). ([User manual](https://3dconnexion.com/manuals/spacemouse-wireless/en/Manual_3Dconnexion-SpaceMouse-Wireless_BT_EN.pdf))

> [!CAUTION]
> To use the dongle, first install the [3DxWare driver](https://3dconnexion.com/drivers/) on Windows or macOS and pair the mice
> with the dongle. Pairing is not possible on Linux. An unpaired dongle is detected but sends no input.

### 2-2. Access permissions

By default only root can open the mouse device (`/dev/hidraw*`), which gives a `Failed to open device` error.
Add a rule that grants access to 3Dconnexion devices.

```bash
echo 'KERNEL=="hidraw*", KERNELS=="*:256F:*", MODE="0660", GROUP="plugdev", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/99-spacemouse.rules
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Check that your user is in the `plugdev` group. If `plugdev` is not in the output, add it with the command below and **log out and back in**.

```bash
groups
```

```bash
sudo usermod -aG plugdev $USER
```

Replug the mouse (or dongle). If a line shows `crw-rw----` and `root plugdev`, the rule is applied.

```bash
ls -l /dev/hidraw*
```

### 2-3. Check

```bash
python check_mouse.py
```

It lists the detected mice, then prints the 6 axis values and buttons every 0.1 s. Moving a mouse should change the values and show `active`.
Move each of the two mice, then quit with `Ctrl+C`. One dongle showing up as several devices is normal.
If a mouse is not found or its values stay 0, see [Troubleshooting](#troubleshooting).

## 3. Running

> [!WARNING]
> The robot will move. Clear the area and locate the emergency stop. Arm-to-arm and arm-to-body collisions are not prevented.

Simulator (running on the same PC):

```bash
python examples/rby1_3d_mouse_teleop.py --address 127.0.0.1:50051 --model m --mode position --no_gripper
```

Real robot (on the robot UPC):

```bash
python examples/rby1_3d_mouse_teleop.py --address 192.168.30.1:50051 --model a --mode impedance
```

| Option | Meaning |
|---|---|
| `--address` | Robot address. Required |
| `--model` | Robot model `a` or `m`. Required. The simulator is `m`. It is not read back from the robot, so give the right one |
| `--mode` | `position` joint position (default), `impedance` joint impedance |
| `--no_gripper` | Do not use the grippers. Add it for the simulator, when there are no grippers, or when not running on the robot UPC. Without it, the grippers move to both ends at startup (homing) |
| `--log` | Write a run log (CSV) and the settings used to `examples/logs/`. Nothing is written without it |

A run goes in this order.

1. **Mouse initialization:** As prompted, push the mouse for the right arm **in the direction you want the robot's forward to be** for 0.5 s, then release. Do the same for the left arm.
   The first mouse pushed becomes the right-arm mouse. A diagonal push asks you to try again.
2. **Robot connection and move to ready pose:** Takes about 5 s. Pressing `Ctrl+C` during the move cancels it and exits.
3. **Teleop:** The arms follow the mice.

On exit it stops commanding and disconnects. Robot power and servos are left on.

### Controls

![3D mouse controls: push, lift or press to move the hand; tilt or twist to rotate it; the buttons on the left and right sides](images/controls.jpg)

The picture shows a mouse with its logo facing you, initialized by pushing it away from you. Forward is always the direction you pushed in step 1.

| Input | Action |
|---|---|
| Push mouse / lift·press | Move hand (forward-back·left-right / up-down) |
| Twist·tilt mouse | Rotate hand |
| Mouse left button | Cycle that arm's lock: none → position lock (no translation) → rotation lock (no rotation) |
| Both mouse buttons together | Open / close that arm's gripper |
| Keyboard `r` | Return both arms to the ready pose |
| Keyboard `i` | Reinitialize (only when the robot has stopped control on its own). Control then runs in unlimited mode until exit |
| Keyboard `Ctrl+C` | Quit |

Keys act immediately, without Enter.

### Settings

Change the user settings at the top of `examples/rby1_3d_mouse_teleop.py`. Invalid values stop the program before the robot moves.

| Variable | Current value | Meaning |
|---|---|---|
| `READY_POSE_DEG` | `torso`: `[0, 45, -90, 45, 0, 0]`<br>`right_arm`: `[0, -5, 0, -120, 0, 70, 0]`<br>`left_arm`: `[0, 5, 0, -120, 0, 70, 0]` | Ready pose, joint angles [deg] |
| `TCP_OFFSET_M` | `[0.0, 0.0, -0.11]` | Point the hand moves and rotates about, in the gripper body frame [m] |
| `MAX_GRIPPER_OPEN` | `1000` | How far the gripper opens, 0-1000 |
| `LINEAR_VELOCITY` | `0.1` | Hand speed at full push [m/s] |
| `ANGULAR_VELOCITY` | `0.5` | Hand rotation speed at full twist [rad/s] |
| `MOUSE_FILTER_S` | `0.0` | Hand tremor filter on the mouse input [s]. 0 is off. Larger is smoother but responds later by about that time |
| `LEFT_ARM_STIFFNESS` | `[400, 400, 400, 200, 150, 150, 100]` | Left arm impedance stiffness per joint [Nm/rad]. Recording needs the same stiffness on both arms |
| `RIGHT_ARM_STIFFNESS` | `[400, 400, 400, 200, 150, 150, 100]` | Right arm impedance stiffness per joint [Nm/rad] |
| `ARM_TORQUE_LIMIT` | `[40, 40, 40, 30, 30, 30, 30]` | Impedance torque limit per joint [Nm] |
| `ARM_DAMPING_RATIO` | `1.0` | Impedance damping ratio, one value for all joints. 1.0 is critical damping |
| `LEFT_ARM_J6_ACCELERATION_LIMIT` | `10.0` | Left arm impedance acceleration limit of j6 [rad/s²]. `None` uses the robot's URDF limit |
| `RIGHT_ARM_J6_ACCELERATION_LIMIT` | `10.0` | Right arm impedance acceleration limit of j6 [rad/s²]. `None` uses the robot's URDF limit |
| `IMPEDANCE_LINEAR_LEAD_S` | `0.1` | Impedance velocity compensation for moving [s]: sends the hand pose ahead by hand speed × this time to reduce lag. 0 is off. Lower it if the hand overshoots when it stops |
| `IMPEDANCE_ANGULAR_LEAD_S` | `0.05` | The same compensation for rotating [s] |
| `ELBOW_SIDE` | `"down"` | Half the elbow stays in: `"down"`, `"up"`, or `None` for off |

After changing the file, copy the change to the LeRobot plugin, which records with the same settings:

```bash
python lerobot_teleoperator_spacemouse4rby1/check_sync.py --update
```

Without `--update` the command only checks that the two match.

## Force/torque sensor check

```bash
python check_ft.py --address 192.168.30.1:50051 --model a
```

Reads both wrist sensors for 10 s (`--seconds`) without powering or moving the robot. Push gently on each wrist to see the values react.
It prints `OK`, or `FAIL` with the reasons, per arm. The simulator has no FT sensor and fails.

## LeRobot

`lerobot_teleoperator_spacemouse4rby1/` is a LeRobot plugin. It needs Python 3.12, LeRobot 0.7 and `lerobot_robot_rby1` 0.3.1 or later
([rby1-lerobot](https://github.com/RainbowRobotics/rby1-lerobot)). Install it in that environment, from this folder:

```bash
pip install -e lerobot_teleoperator_spacemouse4rby1
```

| Name | What it is |
|---|---|
| `--teleop.type=spacemouse4rby1` | The 3D mice, with the same handling and settings as the standalone teleop |
| `--robot.type=rby1_ft` | RB-Y1 with force/torque recording. Joint impedance and force/torque are on by default |

Mouse initialization and the controls are the same as in [Running](#3-running), except the keyboard keys.

### Teleoperate

Simulator:

```bash
lerobot-teleoperate --robot.type=rby1_ft --robot.address=127.0.0.1:50051 --robot.model=m --robot.use_gripper=false --robot.use_ft_sensor=false \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=127.0.0.1:50051 --teleop.robot_model=m --teleop.use_gripper=false --fps=30
```

Real robot (on the robot UPC):

```bash
lerobot-teleoperate --robot.type=rby1_ft --robot.address=192.168.30.1:50051 --robot.model=a \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=192.168.30.1:50051 --teleop.robot_model=a --fps=30
```

The arms follow slowly for the first 5 s.

### Record

Log in to the Hugging Face Hub once, to upload datasets:

```bash
hf auth login
```

Set the cameras (here the head and left wrist RealSense), then record. Replace `<user>/<name>` and `<task>`:

```bash
CAMS='{head: {type: intelrealsense, serial_number_or_name: "244222071918", width: 640, height: 480, fps: 30}, left_wrist: {type: intelrealsense, serial_number_or_name: "260322277837", width: 480, height: 640, fps: 30, rotation: 90}}'
lerobot-record --robot.type=rby1_ft --robot.address=192.168.30.1:50051 --robot.model=a --robot.cameras="$CAMS" \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=192.168.30.1:50051 --teleop.robot_model=a \
  --dataset.repo_id=<user>/<name> --dataset.no_stamp=true --dataset.single_task="<task>" --dataset.fps=30 \
  --dataset.num_episodes=10 --dataset.episode_time_s=300 --dataset.reset_time_s=300 \
  --dataset.push_to_hub=true --dataset.private=false --play_sounds=false
```

Keys in the recording terminal: `n` next episode, `r` re-record, `q` stop. The dataset is uploaded when recording ends.
It holds the joint positions sent (action) and the measured joints, grippers, cameras and wrist force/torque (observation).

| Option | Meaning |
|---|---|
| `--dataset.fps` | Rate of everything recorded: joints, force/torque, cameras and commands. Set every camera's `fps` to at least this value, or the timestamps will be wrong |
| `--dataset.repo_id`, `--dataset.no_stamp=true` | Dataset name, kept as given. Without `no_stamp` a `_YYYYMMDD_HHMMSS` suffix is added. A local dataset of the same name must not exist yet |
| `--dataset.num_episodes`, `--dataset.episode_time_s`, `--dataset.reset_time_s` | Number of episodes, and the longest time for each episode and for the reset between them [s] |
| `--dataset.push_to_hub=false` | Keep the dataset only on this PC, in `~/.cache/huggingface/lerobot/<user>/<name>` |
| `--dataset.private` | `false` public, `true` private. Only applies when the Hub repo is first created |
| `--robot.use_ft_sensor=false` | Record without force/torque. Required in the simulator, which has no sensor |
| `--robot.use_joint_impedance=false --teleop.use_joint_impedance=false` | Position control instead of impedance |
| `--robot.use_gripper=false --teleop.use_gripper=false` | Without the grippers |
| `--robot.joint_min_time=<s>` | Fix the minimum time of each command. By default it follows the recording rate |

- `--teleop.robot_model` must match the robot; it is never detected.
- If you override `--robot.use_gripper`, `--robot.use_joint_impedance` or `--robot.joint_impedance_arm_*`, pass the same value to `--teleop.*`.
- With plain `--robot.type=rby1` (no force/torque), also pass that robot's own values to `--teleop.*`: impedance is off by default there, and its stiffness is different.
- Keep `--robot.use_torso=false` (the default). The teleoperator does not move the torso.

## Troubleshooting

| Symptom | What to check |
|---|---|
| `No SpaceMouse found` | Cable or dongle plugged in, mouse powered on |
| `Open failed … no read/write permission` | The rule in [2-2](#2-2-access-permissions) and the `plugdev` group. The `plugdev` group is required when running over SSH |
| Detected, but values stay 0 | Mouse power, whether the dongle is paired, whether the mouse is connected to another PC over Bluetooth |
| Permission lost after replugging | Permissions changed with `sudo chmod` do not persist. Use the rule in 2-2 |

## Reference projects

- [rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk) (follows how `examples/python/35_leader_arm_teleop_with_monitor.py` is run)
- [PySpaceMouse](https://spacemouse.kubaandrysek.cz/)
