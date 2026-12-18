# RB-Y1 3D Mouse Teleop

Control both arms of a Rainbow Robotics RB-Y1 with two 3D mice (3Dconnexion SpaceMouse).
The single file `examples/rby1_3d_mouse_teleop.py` handles the robot connection, ready pose, teleop, and terminal monitor.
The same teleop is also available as a [LeRobot](#lerobot) teleoperator for recording datasets.

| File | Purpose |
|---|---|
| `examples/rby1_3d_mouse_teleop.py` | The whole standalone teleop. Settings are at the top of the file |
| `check_mouse.py` | Checks that the mice are detected and send input (does not use the robot) |
| `requirements.txt` | Python packages to install for the standalone teleop |
| `lerobot_teleoperator_spacemouse4rby1/` | LeRobot plugin: teleoperator `spacemouse4rby1` and robot `rby1_ft`. It holds a copy of the standalone file |

## Steps

1. [Installation](#1-installation)
2. [3D mouse setup](#2-3d-mouse-setup): connect → access permissions → check with `check_mouse.py`
3. [Running](#3-running)

## 1. Installation

Used on Ubuntu with Python 3.12.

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

If `rby1-sdk` is already installed (e.g. on the robot UPC), you can skip the virtual environment and install only what is missing.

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

### 2-4. Troubleshooting

| Symptom | What to check |
|---|---|
| `No SpaceMouse found` | Cable or dongle plugged in, mouse powered on |
| `Open failed … no read/write permission` | The rule in [2-2](#2-2-access-permissions) and the `plugdev` group. The `plugdev` group is required when running over SSH |
| Detected, but values stay 0 | Mouse power, whether the dongle is paired, whether the mouse is connected to another PC over Bluetooth |
| Permission lost after replugging | Permissions changed with `sudo chmod` do not persist. Use the rule in 2-2 |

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
| `--address` | Robot address. Defaults to the simulator (`127.0.0.1:50051`) |
| `--model` | Robot model `a` or `m`. Required. The simulator is `m`. It is not read back from the robot, so give the right one |
| `--mode` | `position` joint position (default), `impedance` joint impedance |
| `--no_gripper` | Do not use the grippers. Add it for the simulator or when there are no grippers. Without it, the grippers move to both ends at startup (homing) |
| `--log` | Write a [run log](#run-log) to `examples/logs/`. Nothing is written without it |

A run goes in this order.

1. **Mouse initialization:** As prompted, push the mouse for the right arm **in the direction you want the robot's forward to be** for 0.5 s, then release. Do the same for the left arm.
   The first mouse pushed becomes the right-arm mouse. A diagonal push asks you to try again.
2. **Robot connection and move to ready pose:** Takes about 5 s. Pressing `Ctrl+C` during the move cancels it and exits.
3. **Teleop:** The monitor screen appears and the arms follow the mice.

On exit it stops commanding and disconnects. Robot power and servos are left on.

### Controls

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

### Monitor screen

| Line | Meaning |
|---|---|
| State, control period | Red unless `running`. A 10 ms period is normal |
| Velocity comp | Hand motion sent ahead by impedance velocity compensation. 0 when off |
| Engaged filters | Filters currently changing that arm's motion |
| Hand position | Command-actual is how far the robot lags the command; target-actual is how far the mouse target is ahead |
| Command / actual / command-actual | Per-joint angle [deg] |
| Singularity | Required joint speed: the joint speed needed in the worst direction at full mouse deflection ÷ URDF limit (about 0.26× at the simulator ready pose). Yellow above 80% of the stop boundary, red while stopping or reducing motion. Axis gap is the angle between the two rotation axes that align at the singularity (reference only) |
| Elbow swivel angle | Angle of the elbow around the shoulder→wrist axis. 0° up, ±180° down. Yellow while held by `ELBOW_SIDE`, red when the hand target prevents holding it |

## Settings

Change the values at the top of `examples/rby1_3d_mouse_teleop.py`. Each value is documented, and invalid values stop the program before the robot moves.
Commonly changed: `LINEAR_VELOCITY`·`ANGULAR_VELOCITY` (hand speed), `ARM_STIFFNESS`·`ARM_TORQUE_LIMIT` (impedance gains),
`READY_POSE_DEG` (ready pose), `COMMAND_MINIMUM_TIME_S` (command minimum time).

The hand target moves only with mouse input. If the robot lags and the actual hand drifts sideways, the target does not follow it.
`TARGET_STEP_LIMIT_M`·`TARGET_STEP_LIMIT_RAD` (default 3 cm, 0.35 rad, shared by position and impedance) is how far the target may lead the actual hand in the input direction.
At full deflection the needed lead is robot lag × max speed (in the simulator about 10 mm for position, about 20 mm for impedance), so raise it together with `LINEAR_VELOCITY`·`ANGULAR_VELOCITY`.
It is not a per-cycle change; past this limit, input in that direction stops accumulating. Pushing the other way discards what had accumulated in the old direction.
A reversed input smaller than `REVERSAL_MIN_INPUT` (default 0.15, after the curve) does not count as pushing the other way: the mouse cap springs back past center on release.

On mouse release, position mode discards what it has not yet travelled in the last input direction and stops where it is.
Impedance mode does not discard it and finishes moving to the target sent by the mouse (about 6–7 mm after release). Discarding it makes the arm coast further on inertia and get pulled back, causing a jerk.

`ELBOW_SIDE` (default `"down"`) keeps the elbow in the lower half around the shoulder→wrist axis. The boundary is horizontal.
`"up"` keeps it in the upper half, `None` turns it off. The hand target comes first, so the elbow crosses over when the hand can only stay in place that way.

### Impedance velocity compensation

Impedance only produces force once command and actual angles diverge, so it follows later than position control. The lag becomes a shortfall when you release the mouse.
Setting `IMPEDANCE_LINEAR_LEAD_S`·`IMPEDANCE_ANGULAR_LEAD_S` above 0 sends a pose ahead by commanded hand velocity × that time (on a straight line in hand space) to reduce the lag.
The defaults are 0.2 s (linear) and 0.1 s (angular), measured on the real robot at stiffness 150 (lag about 0.20 s).
0.3 s, tuned in the simulator, made the real hand run about 11 mm ahead and get pulled back on stop. During rotation it slid 16–23 mm, because joints follow a rotation lead unevenly.
The simulator has large joint inertia and damping and differs from the real robot, so **retune as below on the real robot or another robot.**

1. Run with both values set to 0, hold the mouse at full deflection, and read `command-actual` mm on the monitor.
2. Lag ≈ `command-actual` ÷ `LINEAR_VELOCITY`. Example: 45 mm ÷ 0.1 m/s = 0.45 s.
3. Start with a value smaller than that lag. A value larger than the lag overshoots the target when stopping or changing direction.

### Singularity stop

Not a filter; always on. Motion does not slow near a singularity; it stops only the motion toward it at the boundary. Input moving away responds immediately.
When stopping, it scales each mouse input axis (x, y, z, rx, ry, rz) down to meet the boundary, so it never moves in an uncommanded or opposite direction. Every cycle it recomputes the singular values of the solved pose and reduces that cycle's motion if the boundary is crossed.
The boundary is `SINGULAR_STOP_SPEED_RATIO` (default 1.0). The arm will not enter a pose where the joint speed needed in the worst direction at full mouse deflection
exceeds this multiple of the URDF limit. Lower stops earlier near a singularity; higher goes further in, but URDF speed clipping can bend the hand path.
Changing `LINEAR_VELOCITY`·`ANGULAR_VELOCITY` changes where the same boundary stops. The elbow (arm_3) is not narrowed separately and uses the URDF limit.

### Filters

Turn each on or off in `FILTERS`. **Both are currently on.**

| No. | Name | Purpose |
|---|---|---|
| 1 | `impedance_joint_speed_cap` | Impedance only. When a joint speed exceeds URDF limit × `IMPEDANCE_MAX_JOINT_SPEED_RATIO` (default 0.15), slows the whole hand by the same ratio. Prevents the command running ahead and the arm catching up in a burst. 0.15 is tuned for the simulator; retune from logs on the real robot |
| 2 | `joint_limit_slowdown` | Slows a joint as it approaches its limit. With it off, the wrist hit its limit at 22°/s in the simulator (2–5°/s with it on) |

The sensitivity curve is not a filter and always applies. Small pushes move more slowly; full deflection gives max speed unchanged.
The larger `TRANSLATION_CURVE_TEMPERATURE` (default 10, half push gives 23%) and `ROTATION_CURVE_TEMPERATURE` (default 6), the stronger the curve; 0 gives output proportional to the push.

Acceleration limiting, elbow-bend retreat, arm shape adjustment, stop cleanup, per-joint lead limit, and the mouse axis filter were removed. Singularity stop and the joint speed cap took over their roles,
they never triggered in the simulator, or they did not fit the current structure (acceleration limiting crossed the singularity boundary, and in impedance mode the joints drifted with zero input).

With everything off, joint limits, URDF max joint speed, singularity stop, the target lead limit (`TARGET_STEP_LIMIT_*`), mouse dead zone, and the sensitivity curve still apply.

> [!CAUTION]
> Use the all-filters-off state only in the simulator. Running against a non-simulator address shows the disabled filters and asks you to type `yes`.

## Run log

Running with `--log` writes per-cycle input, target·command·actual hand pose, joint angles, and IK state to `examples/logs/teleop_<time>.csv`,
together with the settings at that time in `examples/logs/teleop_<time>_settings.yaml`. `logs/` is not committed to git.

## LeRobot

`lerobot_teleoperator_spacemouse4rby1/` is a LeRobot plugin. It needs Python 3.12, LeRobot 0.7 and `lerobot_robot_rby1` 0.3.1 or later
([rby1-lerobot](https://github.com/RainbowRobotics/rby1-lerobot)). Install it in that environment:

```bash
pip install -e lerobot_teleoperator_spacemouse4rby1
```

| Name | What it is |
|---|---|
| Teleoperator `spacemouse4rby1` | Same mouse handling, IK and filters as the standalone teleop, run in a 100 Hz background thread. The action is the joint positions of both arms (`right_arm_0.pos` …) and, with `use_gripper`, the grippers (`right_gripper_0.pos`, 1 open / 0 closed). Pair it with `Rby1` in `action_mode="joint"` |
| Robot `rby1_ft` | `lerobot_robot_rby1.Rby1` plus `use_ft_sensor`, which adds `<side>_ft.force_x…torque_z` to the observation |

The dataset records what the follower robot reports: actual joint positions always, and grippers (`use_gripper`), cameras (`cameras`)
and force/torque (`use_ft_sensor`) when enabled. The action is the joint positions the teleoperator sent.

Simulator example (teleop only):

```bash
lerobot-teleoperate --robot.type=rby1_ft --robot.address=127.0.0.1:50051 --robot.model=m --robot.use_gripper=false \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=127.0.0.1:50051 --teleop.robot_model=m --teleop.use_gripper=false --fps=30
```

Recording on the real robot:

```bash
lerobot-record --robot.type=rby1_ft --robot.address=192.168.30.1:50051 --robot.model=a --robot.use_ft_sensor=true \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=192.168.30.1:50051 --teleop.robot_model=a \
  --dataset.repo_id=<user>/<name> --dataset.single_task="<task>" --dataset.fps=30
```

Things to know:

- The teleoperator only reads the robot state. Power, ready pose and commands belong to the follower robot, which sends the latest action at the dataset rate.
- `--teleop.robot_model` is required and never detected, like `--model`.
- Gripper, impedance on/off and impedance gains in the teleoperator default to the `Rby1Config` defaults, so they follow changes there.
  If you override `--robot.use_gripper`, `--robot.use_joint_impedance` or `--robot.joint_impedance_arm_*`, pass the same value to `--teleop.*`.
- Keep `--robot.use_torso=false` (the default); the teleoperator produces no torso action.
- LeRobot connects the teleoperator before the robot. The teleoperator therefore starts tracking on the first action, after the robot reached its ready pose.
- The follower ramps its command minimum time from 5 s down to 0.07 s over the first 5 s, so the arms follow slowly right after start.
- Values tuned on the standalone teleop at 100 Hz commands (velocity compensation, `IMPEDANCE_MAX_JOINT_SPEED_RATIO`) may need retuning, since the robot now receives commands at the dataset rate.
- `rby1_ft` with `use_ft_sensor=true` refuses to start if the sensor values do not fit a float32 dataset. The simulator has no FT sensor and fails this check.
- The plugin holds a copy of `examples/rby1_3d_mouse_teleop.py`. After changing the example, check and update the copy:

```bash
python lerobot_teleoperator_spacemouse4rby1/check_sync.py
```

```bash
python lerobot_teleoperator_spacemouse4rby1/check_sync.py --update
```

## Reference projects

- [rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk) (follows how `examples/python/35_leader_arm_teleop_with_monitor.py` is run)
- [PySpaceMouse](https://spacemouse.kubaandrysek.cz/)
