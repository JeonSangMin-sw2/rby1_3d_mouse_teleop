# RB-Y1 3D Mouse Teleop

Control both arms of a Rainbow Robotics RB-Y1 with two 3D mice (3Dconnexion SpaceMouse).
The single file `examples/rby1_3d_mouse_teleop.py` handles the robot connection, ready pose, teleop, and terminal monitor.
The same teleop is also available as a [LeRobot](#lerobot) teleoperator for recording datasets.

| File | Purpose |
|---|---|
| `examples/rby1_3d_mouse_teleop.py` | The whole standalone teleop. Settings are at the top of the file |
| `examples/rby1_3d_mouse_teleop_pc.py` | The same teleop run from a PC, with the gripper through the UPC ([PC teleop](#pc-teleop-and-remote-gripper)). Teleop changes go into both files |
| `examples/gripper_server.py` | Runs on the UPC and takes gripper commands over TCP |
| `examples/check_gripper.py` | Drives the gripper alone through `gripper_server.py` from another PC |
| `check_mouse.py` | Checks that the mice are detected and send input (does not use the robot) |
| `check_ft.py` | Checks that both wrist force/torque sensors report at the robot's 100 Hz rate (read-only, does not move the robot) |
| `analyze_log.py` | Summarizes run logs for tuning: lag, motion after release, torque headroom, slowdowns (read-only) |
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
| `--address` | Robot address. Required: simulator `127.0.0.1:50051`, real robot e.g. `192.168.30.1:50051` |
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
| Slowed by | Joint speed cap or joint limit slowdown, when one is slowing that arm |
| Hand position | Command-actual is how far the robot lags the command; target-actual is how far the mouse target is ahead |
| Command / actual / command-actual | Per-joint angle [deg] |
| Singularity | Required joint speed: the joint speed needed in the worst direction at full mouse deflection ÷ URDF limit (about 0.26× at the simulator ready pose). Yellow above 80% of the stop boundary, red while stopping or reducing motion. Axis gap is the angle between the two rotation axes that align at the singularity (reference only) |
| Elbow swivel angle | Angle of the elbow around the shoulder→wrist axis. 0° up, ±180° down. Yellow while held by `ELBOW_SIDE`, red when the hand target prevents holding it |

## Settings

Change the user settings at the top of `examples/rby1_3d_mouse_teleop.py`. Each value is documented, and invalid values stop the program before the robot moves.

| Setting | What it sets |
|---|---|
| `READY_POSE_DEG`, `TCP_OFFSET_M`, `MAX_GRIPPER_OPEN` | Ready pose, the point the hand moves about, how far the gripper opens |
| `LINEAR_VELOCITY`, `ANGULAR_VELOCITY` | Hand speed at full deflection |
| `MOUSE_FILTER_S` | Hand tremor filter on the mouse input [s], 0 (default) is off. Larger is smoother but lags by about that time: 0.03 cut tremor by 11–17%, 0.05 by 22–27%, 0.1 by 42–50% on logged input. Releasing the mouse still stops at once |
| `LEFT_ARM_STIFFNESS`, `RIGHT_ARM_STIFFNESS`, `ARM_TORQUE_LIMIT`, `ARM_DAMPING_RATIO` | Impedance gains (stiffness per arm; one damping ratio above 0 for all joints, 1.0 is critical damping) |
| `LEFT_ARM_J6_ACCELERATION_LIMIT`, `RIGHT_ARM_J6_ACCELERATION_LIMIT` | Impedance trajectory acceleration limit of j6 [rad/s²]; the other joints keep the robot's URDF limits. `None` uses URDF for j6 too; the values in use are printed at startup. Also used when recording with `rby1_ft` |
| `IMPEDANCE_LINEAR_LEAD_S`, `IMPEDANCE_ANGULAR_LEAD_S` | Impedance velocity compensation (below) |
| `ELBOW_SIDE` | Which half the elbow stays in |

Tuned values that should not change are constants in the class that uses them (`Robot`, `IkSolver`, `SpaceMouse`), such as the command minimum time
`Robot.COMMAND_MINIMUM_TIME_S` (0.01 s, one control period; 0.1 s reached only 71% of max speed, 0.05 s adds a little wobble after reversing). The run log's settings file records them too.

The hand target moves only with mouse input. If the robot lags and the actual hand drifts sideways, the target does not follow it.
`Robot.TARGET_STEP_LIMIT_M`·`TARGET_STEP_LIMIT_RAD` (3 cm, 0.35 rad, shared by position and impedance) is how far the target may lead the actual hand in the input direction.
At full deflection the needed lead is robot lag × max speed (in the simulator about 10 mm for position, about 20 mm for impedance), so raise it together with `LINEAR_VELOCITY`·`ANGULAR_VELOCITY`.
It is not a per-cycle change; past this limit, input in that direction stops accumulating. Pushing the other way discards what had accumulated in the old direction.
A reversed input smaller than `Robot.REVERSAL_MIN_INPUT` (0.15, after the curve) does not count as pushing the other way: the mouse cap springs back past center on release.

On mouse release, position mode discards what it has not yet travelled in the last input direction and stops where it is.
Impedance mode does not discard it and finishes moving to the target sent by the mouse (about 6–7 mm after release). Discarding it makes the arm coast further on inertia and get pulled back, causing a jerk.

`ELBOW_SIDE` (default `"down"`) keeps the elbow in the lower half around the shoulder→wrist axis. The boundary is horizontal.
`"up"` keeps it in the upper half, `None` turns it off. The hand target comes first, so the elbow crosses over when the hand can only stay in place that way.

### Impedance velocity compensation

Impedance only produces force once command and actual angles diverge, so it follows later than position control. The lag becomes a shortfall when you release the mouse.
Setting `IMPEDANCE_LINEAR_LEAD_S`·`IMPEDANCE_ANGULAR_LEAD_S` above 0 sends a pose ahead by commanded hand velocity × that time (on a straight line in hand space) to reduce the lag.
The defaults are 0.1 s (linear) and 0.05 s (angular), chosen on the real robot with the earlier arm stiffness (the rby1-lerobot default with arm_0 lowered to 900); not re-measured since the stiffness was lowered.
At stiffness 150 the lag was about 0.20 s and 0.2 / 0.1 s fit; at the 900 set 0.2 s ran the hand about 8 mm past the stop.
0.3 s, tuned in the simulator, made the real hand run about 11 mm ahead and get pulled back on stop. During rotation it slid 16–23 mm, because joints follow a rotation lead unevenly.
The simulator has large joint inertia and damping and differs from the real robot, so **retune as below on the real robot or another robot.**

1. Run with both values set to 0, hold the mouse at full deflection, and read `command-actual` mm on the monitor.
2. Lag ≈ `command-actual` ÷ `LINEAR_VELOCITY`. Example: 45 mm ÷ 0.1 m/s = 0.45 s.
3. Start with a value smaller than that lag. A value larger than the lag overshoots the target when stopping or changing direction.

### Singularity stop

Always on. Motion does not slow near a singularity; it stops only the motion toward it at the boundary. Input moving away responds immediately.
When stopping, it scales each mouse input axis (x, y, z, rx, ry, rz) down to meet the boundary, so it never moves in an uncommanded or opposite direction. Every cycle it recomputes the singular values of the solved pose and reduces that cycle's motion if the boundary is crossed.
The boundary is `IkSolver.SINGULAR_STOP_SPEED_RATIO` (1.0). The arm will not enter a pose where the joint speed needed in the worst direction at full mouse deflection
exceeds this multiple of the URDF limit. Lower stops earlier near a singularity; higher goes further in, but URDF speed clipping can bend the hand path.
Changing `LINEAR_VELOCITY`·`ANGULAR_VELOCITY` changes where the same boundary stops. The elbow (arm_3) is not narrowed separately and uses the URDF limit.

### Speed limits and sensitivity curve

These always apply; they used to be filter switches.

| Name | Purpose |
|---|---|
| Joint speed cap | Impedance only. When a joint speed exceeds URDF limit × `IkSolver.IMPEDANCE_MAX_JOINT_SPEED_RATIO` (0.15), slows the whole hand by the same ratio. Prevents the command running ahead and the arm catching up in a burst |
| Joint limit slowdown | Slows a joint as it approaches its limit. Without it, the wrist hit its limit at 22°/s in the simulator (2–5°/s with it) |

The sensitivity curve always applies. Small pushes move more slowly; full deflection gives max speed unchanged.
The larger `SpaceMouse.TRANSLATION_CURVE_TEMPERATURE` (10, half push gives 23%) and `SpaceMouse.ROTATION_CURVE_TEMPERATURE` (6), the stronger the curve; 0 gives output proportional to the push.

Acceleration limiting, elbow-bend retreat, arm shape adjustment, stop cleanup, per-joint lead limit, and the mouse axis filter were removed. Singularity stop and the joint speed cap took over their roles,
they never triggered in the simulator, or they did not fit the current structure (acceleration limiting crossed the singularity boundary, and in impedance mode the joints drifted with zero input).

## Run log

Running with `--log` writes per-cycle input, target·command·actual hand pose, joint angles, and IK state to `examples/logs/teleop_<time>.csv`,
together with the settings at that time in `examples/logs/teleop_<time>_settings.yaml`. `logs/` is not committed to git.
It also records what the robot itself reports: its joint reference (`ref_q`) and the measured, feedforward and gravity torques (`torque`, `ff_torque`, `gravity`).
In position mode `ref_q` is the robot's interpolated reference, so sent → `ref_q` → actual splits the lag. In impedance mode `ref_q` follows the
measured angle (simulator), so look at `ff_torque` against `ARM_TORQUE_LIMIT` instead. The simulator reports no usable `gravity`.

### Log analysis

```bash
python analyze_log.py                                   # newest examples/logs/teleop_*.csv
python analyze_log.py examples/logs/teleop_A.csv examples/logs/teleop_B.csv   # each, then a comparison table
```

No fixed test moves are needed: pushes and releases are found from the logged mouse input. Per arm it prints:

| Item | Meaning |
|---|---|
| Loop | Period p50/p90/p99/max and IK time of both arms |
| Mouse input dropped while held | % of cycles where the mouse was held (raw translation or rotation vector longer than 0.05) but no report came for over 0.1 s, so the input was zeroed and the arm stopped and restarted; number of gaps and the longest [ms]. A high value means the stutter comes from the mouse link (receiver range, battery, USB), not the control parameters |
| Steady move / rotate | While the input is held still: lag of the actual hand behind the sent pose [s], and the lead actually applied [s]. A lead well above the lag overshoots on stop |
| Release, hand translation | Per release (push ≥ 0.2 s): how far the hand was ahead of the target, and how far it went past where it finally rested [mm], mean ± SE, also split by the input just before release |
| Release, rotation | The same for rotation [deg] |
| Hand slide after rotation-only releases | Hand translation after releasing a pure rotation [mm] |
| Target jumps beyond input | Target steps larger than the input allows by over 2 mm (reversal cancel) |
| While pushing | % of cycles slowed by the speed cap or a joint bound, or stopped/shrunk at a singularity |
| Torque | Max feedforward and measured torque per joint, and % of cycles with feedforward above 90% of `ARM_TORQUE_LIMIT` |
| Position-mode delay | sent → `ref_q` and `ref_q` → actual per moving joint [ms] (position mode only) |

Mode, stiffness and lead times come from the `_settings.yaml` next to the log; without it the checks that need them are skipped.
Older logs without some columns skip those items.

## Force/torque sensor check

```bash
python check_ft.py --address 192.168.30.1:50051 --model a
```

Connects without powering or moving the robot, samples the robot state at 100 Hz for 10 s (`--seconds`), and prints both wrists' force and torque.
Push gently on a wrist to see it react. Each arm passes only if its values fit a float32 dataset, change during the run,
and every sample is no older than one control period (10 ms), so the FT maps 1:1 onto the joint angles of the same robot state.
It exits with code 1 and the reasons otherwise. The simulator has no FT sensor and fails.

## PC teleop and remote gripper

`examples/rby1_3d_mouse_teleop_pc.py` is the standalone teleop for a PC with the 3D mice, off the robot.
`/dev/rby1_gripper` is only on the UPC, so with `--gripper_user` the gripper goes through `examples/gripper_server.py` there,
over an SSH tunnel to the `--address` host (port 2222). `--gripper_user` alone means the user `nvidia`.

```bash
python examples/rby1_3d_mouse_teleop_pc.py --address 192.168.1.40:50051 --model a --mode impedance --gripper_user
```

Start `gripper_server.py` on the UPC first (below), and install an SSH key (below): a password prompt cannot be answered while the monitor runs.
The tool flange 12 V is switched on through the robot connection, as in the UPC teleop. Gripper commands are sent from their own thread,
so the 100 Hz control loop never waits on the network. A gripper failure (e.g. `gripper lost`) shows in the monitor log and the arms keep going;
restart the teleop to initialize the gripper again. On exit the gripper is released (torque off) and the tunnel closed.

The classes are in `rby1_3d_mouse_teleop_pc.py`; `gripper_server.py` and `check_gripper.py` import them from there.
`lerobot_teleoperator_spacemouse4rby1/check_sync.py` fails if this file differs from `rby1_3d_mouse_teleop.py` outside its remote gripper parts
(the gripper classes, `Robot.__init__` / `connect` / `_make_gripper`, `main`, imports); carry teleop changes over by hand.

`Gripper(rpc_ip="192.168.1.40")` sends the same calls (`connect`, `set_closed`, `status`, `disconnect`) to `examples/gripper_server.py` on the UPC.
It opens the SSH tunnel itself (`nvidia@<rpc_ip>`, port 2222; another user with `user=`) and closes it in `disconnect()`.
`Gripper(remote="host:port")` connects directly instead, without SSH. Without either it drives `/dev/rby1_gripper` directly, as the teleop does.
Gripper power (tool flange 12 V) is switched on by hand before `init`; the server does not touch it.

> [!WARNING]
> `init` moves the fingers end to end. Do not run the server together with the teleop on the gripper: both would drive `/dev/rby1_gripper`.

On the UPC:

```bash
python examples/gripper_server.py
```

It listens on `127.0.0.1:5555` only and does not connect to the robot. `Ctrl+C` stops it and turns gripper torque off.
`--host 0.0.0.0` accepts direct connections, but then anyone on the network can move the gripper.

On the other PC, give the RPC address:

```bash
python examples/check_gripper.py --rpc_ip 192.168.1.40
```

ssh asks for the password on that terminal, and again whenever the tunnel has to be reopened. An SSH key avoids it (once, by hand):

```bash
ssh-copy-id -p 2222 nvidia@192.168.1.40
```

`--user` sets another SSH user. `--remote 127.0.0.1:5555` connects without SSH, e.g. through `ssh -p 2222 -L 5555:127.0.0.1:5555 nvidia@192.168.1.40` opened by hand.

Type `init` → `close` / `open` (optionally `right` or `left`) → `status` → `quit` (releases the gripper: torque off).
`status` shows the encoders as read, so wait a moment after a command to see where the fingers ended up.

While the gripper is initialized the server reads its encoders every 0.2 s. With no reply for 1 s (e.g. 12 V switched off) it releases
the gripper, tells the client `gripper lost`, closes that connection and waits for the next one.
The next command from `check_gripper.py` connects again (through the same tunnel); run `init` once the power is back.
If the tunnel itself ends (network), the call fails with ssh's message and the next call opens a new tunnel.

The server answers one line per command, `ok [json]` or `error <message>`, and takes one client at a time.
A client arriving while the previous one is leaving waits up to 1 s for it; after that it is refused.
A client that drops without `release` (crash, network) leaves the gripper holding its last command until a release or a power loss.

| Command | Action |
|---|---|
| `init` | Homing, then both open |
| `closed <right> <left>` | `1` closed, `0` open |
| `status` | Initialized, last closed command, encoders, homed range |
| `release` | Torque off and release the port (`Gripper.disconnect()` sends it) |

## LeRobot

`lerobot_teleoperator_spacemouse4rby1/` is a LeRobot plugin. It needs Python 3.12, LeRobot 0.7 and `lerobot_robot_rby1` 0.3.1 or later
([rby1-lerobot](https://github.com/RainbowRobotics/rby1-lerobot)). Install it in that environment:

```bash
pip install -e lerobot_teleoperator_spacemouse4rby1
```

| Name | What it is |
|---|---|
| Teleoperator `spacemouse4rby1` | Same mouse handling, IK and speed limits as the standalone teleop, run in a 100 Hz background thread. The action is the joint positions of both arms (`right_arm_0.pos` …) and, with `use_gripper`, the grippers (`right_gripper_0.pos`, 1 open / 0 closed). Pair it with `Rby1` in `action_mode="joint"` |
| Robot `rby1_ft` | `lerobot_robot_rby1.Rby1` plus `use_ft_sensor` (on by default), which adds `<side>_ft.force_x…torque_z` to the observation. Joint impedance is on by default with the standalone gains (`LEFT_ARM_STIFFNESS`, `ARM_TORQUE_LIMIT`, `ARM_DAMPING_RATIO`). rby1-lerobot takes one stiffness for both arms, so `LEFT_ARM_STIFFNESS` and `RIGHT_ARM_STIFFNESS` must be equal. Acceleration limits match the standalone teleop: URDF limits (`joint_acceleration_limit_scale` 1; rby1-lerobot's default is 30) with j6 from `LEFT/RIGHT_ARM_J6_ACCELERATION_LIMIT`. Force/torque and joint positions come from the same robot state |

The dataset records what the follower robot reports: actual joint positions always, and grippers (`use_gripper`), cameras (`cameras`)
and force/torque (`use_ft_sensor`) when enabled. The action is the joint positions the teleoperator sent.

Simulator example (teleop only):

```bash
lerobot-teleoperate --robot.type=rby1_ft --robot.address=127.0.0.1:50051 --robot.model=m --robot.use_gripper=false --robot.use_ft_sensor=false \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=127.0.0.1:50051 --teleop.robot_model=m --teleop.use_gripper=false --fps=30
```

Recording on the real robot with the head and left wrist cameras, uploaded to the Hugging Face Hub when recording ends (`hf auth login` first):

```bash
CAMS='{head: {type: intelrealsense, serial_number_or_name: "244222071918", width: 640, height: 480, fps: 30}, left_wrist: {type: intelrealsense, serial_number_or_name: "260322277837", width: 480, height: 640, fps: 30, rotation: 90}}'
lerobot-record --robot.type=rby1_ft --robot.address=192.168.30.1:50051 --robot.model=a --robot.cameras="$CAMS" \
  --teleop.type=spacemouse4rby1 --teleop.robot_address=192.168.30.1:50051 --teleop.robot_model=a \
  --dataset.repo_id=<user>/<name> --dataset.no_stamp=true --dataset.single_task="<task>" --dataset.fps=30 \
  --dataset.num_episodes=10 --dataset.episode_time_s=300 --dataset.reset_time_s=300 \
  --dataset.push_to_hub=true --dataset.private=false --play_sounds=false
```

`--dataset.no_stamp=true` keeps `repo_id` as given (otherwise a `_YYYYMMDD_HHMMSS` suffix is added); a local dataset of that name must not exist yet.
The dataset is public (`--dataset.private=false`); `true` makes it private. This only applies when the Hub repo is created; an existing repo keeps its visibility. `--dataset.push_to_hub=false` keeps it local
(`~/.cache/huggingface/lerobot/<user>/<name>`). In the recording terminal: `n` next episode, `r` re-record, `q` stop.

Things to know:

- The teleoperator only reads the robot state. Power, ready pose and commands belong to the follower robot, which sends the latest action at the dataset rate.
- `--teleop.robot_model` is required and never detected, like `--model`.
- Gripper, impedance on/off and impedance gains in the teleoperator default to the `rby1_ft` defaults, so they follow changes there.
  If you override `--robot.use_gripper`, `--robot.use_joint_impedance` or `--robot.joint_impedance_arm_*`, pass the same value to `--teleop.*`.
  `rby1_ft` defaults to joint impedance with the standalone gains; plain `--robot.type=rby1` keeps the rby1-lerobot defaults
  (impedance off, stiffness `[1075, 990, 580, 265, 190, 205, 300]`), so pass those values to `--teleop.*` too. Position control: `--robot.use_joint_impedance=false --teleop.use_joint_impedance=false`.
- Keep `--robot.use_torso=false` (the default); the teleoperator produces no torso action.
- LeRobot connects the teleoperator before the robot. The teleoperator therefore starts tracking on the first action, after the robot reached its ready pose.
- The follower ramps its command minimum time from 5 s down to one command period over the first 5 s, so the arms follow slowly right after start.
  `rby1_ft` measures that period, so it follows `--dataset.fps` (or `--fps`) by itself; `--robot.joint_min_time=<s>` fixes it instead.
- `--dataset.fps` sets the rate of everything recorded: joints, force/torque, cameras and commands. Set each camera's `fps` to at least the same value:
  a slower camera holds the loop back while the dataset still timestamps frames at `--dataset.fps`.
- Values tuned on the standalone teleop at 100 Hz commands (velocity compensation, `IkSolver.IMPEDANCE_MAX_JOINT_SPEED_RATIO`) may need retuning, since the robot now receives commands at the dataset rate.
- `rby1_ft` records force/torque by default and refuses to start if the sensor values do not fit a float32 dataset.
  The simulator has no FT sensor and fails this check: pass `--robot.use_ft_sensor=false` there.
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
