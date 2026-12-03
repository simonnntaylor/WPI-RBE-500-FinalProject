# WPI-RBE-500-FinalProject
WPI RBE 500 Final Project

## Part 2.3 – Straight-Line Motion (+y)

Nodes used:
- `velocity_kinematics` – Jacobian services (`ee_to_joint_velocity`, `joint_to_ee_velocity`)
- `incremental_position` – integrates `q_ref = q_ref_old + delta_q * dt` and sends it as joint goals
- `straight_line` – asks for joint velocities for a constant +y velocity (20 mm/s for 15 s, y = -150 → +150 mm) and publishes them as `delta_q`
- `omx_kinematics forward_kinematics` – Part 1 FK node: reads `/joint_states` and publishes the end effector pose on `/end_effector_pose`

Run every terminal from the repo root after `source /opt/ros/jazzy/setup.bash`.

**Build (once)**
```bash
colcon build --packages-select rbe500_interfaces rbe500_example_py omx_kinematics
source install/setup.bash
```

**Terminal 1 – robot controller**
```bash
source install/setup.bash
ros2 launch open_manipulator_x_controller open_manipulator_x_controller.launch.py usb_port:=/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBEO749-if00-port0
```

**Terminal 2 – velocity kinematics services**
```bash
source install/setup.bash
ros2 run rbe500_example_py velocity_kinematics
```

**Terminal 3 – forward kinematics**
```bash
source install/setup.bash
ros2 run omx_kinematics forward_kinematics
```

**Terminal 4 – move the arm to the line's start pose** (100, -150, 224.3) mm, gripper pitched 0.5 rad down (takes 3 s), then start the incremental position node (it starts from wherever the arm currently is)
```bash
source install/setup.bash
ros2 service call /goal_joint_space_path open_manipulator_msgs/srv/SetJointPosition "{joint_position: {joint_name: [joint1, joint2, joint3, joint4], position: [-0.9828, -0.5007, -0.0812, 1.0819]}, path_time: 3.0}"
ros2 run rbe500_example_py incremental_position
```

**Terminal 5 – start recording** (wait for the arm to settle at the start pose first)
```bash
source install/setup.bash
ros2 topic echo /end_effector_pose --csv > straight_line.csv
```
CSV columns: `sec, nanosec, frame_id, x, y, z, qx, qy, qz, qw` (positions in mm). Time = `sec + nanosec/1e9`.

**Terminal 6 – run the straight line**
```bash
source install/setup.bash
ros2 run rbe500_example_py straight_line
```
Once it logs `Straight line finished`, press Ctrl+C in Terminal 5 and plot `x, y, z` against time from `straight_line.csv`. Expected result: y goes from about -150 to +150 mm while x (about 100 mm) and z (about 224 mm) stay roughly constant.

## Part 3 – PD Position Controller (joint 4)

Nodes used:
- `joint4_bridge` – talks to the motors directly. Joints 1-3 are held in position mode; joint 4 is switched to current mode. Publishes joint 4 position/velocity on `/joint4_state` and applies the current (mA) it receives on `/joint4_current` (limited to ±500 mA).
- `pd_controller` – every 10 ms computes `current = Kp * (q_desired - q) - Kd * q_dot` and publishes it. The desired position is set with the `/set_joint4_position` service. Logs `[time, reference, position, current]` on `/pd_log`.

⚠️ **Do not run `open_manipulator_x_controller`**: the bridge needs the USB port to itself. Keep a hand near the gripper the first time.

**Install the Dynamixel Python SDK (once per computer)**
```bash
python3 -m pip install dynamixel-sdk   # add --break-system-packages if Ubuntu 24.04 refuses
```

**Build**
```bash
colcon build --packages-select rbe500_interfaces rbe500_example_py
source install/setup.bash
```

**Terminal 1 – motor bridge**
```bash
colcon build --packages-select rbe500_interfaces rbe500_example_py
source install/setup.bash
ros2 run rbe500_example_py joint4_bridge --ros-args -p usb_port:=/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBEO749-if00-port0
```
The USB adapter shown on this computer is `FTAKRLV8`; device IDs can differ, so check `ls -l /dev/serial/by-id/` and use the exact FTDI path listed there. If setup prints warnings about missing `local_setup.bash` files but the bridge logs `Joints 1-3 holding, joint 4 in current mode`, it has started successfully.

**Terminal 2 – PD controller** (change `kp`/`kd` for each tuning run)
```bash
source install/setup.bash
ros2 run rbe500_example_py pd_controller --ros-args -p kp:=300.0 -p kd:=0.0
```
When it starts, joint 4 holds its current position.

**Terminal 3 – record**
```bash
source install/setup.bash
ros2 topic echo /pd_log --csv > pd_kp300_kd0.csv
```
CSV columns: `time (s), reference (rad), position (rad), current (mA)`. Plot position and reference against time.

**Terminal 4 – send a desired position (step)**
```bash
source install/setup.bash
ros2 service call /set_joint4_position rbe500_interfaces/srv/SetJoint4Position "{position: 0.5}"
```
Wait a few seconds, then stop the recording (Ctrl+C in Terminal 3).

**Tuning (do 3 runs for the report)** – restart only Terminals 2 and 3 with new gains and a new CSV name each time:
1. Small `kp`, `kd = 0` → slow, may not reach the target.
2. Increase `kp` until it overshoots.
3. Increase `kp` and `kd` together → fast with little overshoot.

**Stopping:** Ctrl+C the **bridge first** (it sets joint 4's current to 0; joints 1-3 keep holding), then the PD controller.
