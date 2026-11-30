# WPI-RBE-500-FinalProject
WPI RBE 500 Final Project


# This is John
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
