# Windows Unity / Meta Quest 3 Handoff

## Goal

Continue the DROK arm VR remote-control demo on a Windows development PC.
The Linux laptop remains the ROS 2 and simulation machine. The Windows PC is
the Unity, Quest Link, Android build, and APK deployment machine.

## Machine responsibilities

| Machine | Responsibility |
| --- | --- |
| Linux laptop | ROS 2 Humble, `drok_vr_teleop`, DROK kinematics, MuJoCo |
| Windows PC | Unity Editor, Meta Quest Link, controller tracking, APK build |
| Meta Quest 3 | Right-controller pose and grip input |

Recommended development path:

```text
Quest controller
  -> Quest Link over USB-C
  -> Unity Play Mode on Windows
  -> ROS transport over the local network
  -> ROS 2 on Linux
  -> drok_vr_teleop
  -> MuJoCo
```

After Play Mode is verified, build an Android APK on Windows and run the Unity
application standalone on Quest. For standalone operation, Quest and the Linux
laptop should normally be reachable over the same Wi-Fi/LAN.

## Implemented Linux-side package

The baseline ROS 2 package is located at:

```text
src/drok_vr_teleop/
```

It implements:

- C++17 `rclcpp` timer-based control at 50 Hz
- grip deadman using `Joy.axes[3] > 0.7`
- relative 6-DOF anchoring on the grip false-to-true edge
- configurable VR position and orientation coordinate mapping
- reuse of the existing `drok_arm_kinematics::InverseKinematics` library
- JOINT1-JOINT6 direct commands; JOINT7 is intentionally excluded
- input timeouts, finite checks, workspace limits, and command step limits
- debug pose, status, and IK error topics

No existing kinematics source, including `inverse_kinematics.cpp`, was modified.

## Unity-to-ROS interface contract

Unity must publish these topics continuously while the application is running:

| Topic | ROS 2 type | Required content |
| --- | --- | --- |
| `right_controller_pose` | `geometry_msgs/msg/PoseStamped` | Raw right-controller position and quaternion |
| `right_controller_input` | `sensor_msgs/msg/Joy` | Grip analog value in `axes[3]` |

Requirements:

- Publish both topics continuously, preferably near 50 Hz.
- Use a stable and consistent `PoseStamped.header.frame_id`, such as `vr_world`.
- Supply a finite, normalized or normalizable quaternion.
- Ensure `Joy.axes` contains at least four elements.
- Grip released should be at or below `0.7`; grip pressed should be above `0.7`.
- Configure the Unity-to-ROS transport so these become native ROS 2 topics on
  the Linux laptop. A Unity ROS TCP connector plus a ROS 2 TCP endpoint is a
  practical development architecture.

USB-C alone does not create ROS topics. During Quest Link development, the
Unity process runs on Windows and should connect to the Linux laptop over the
LAN. For a standalone APK, the Quest application itself connects over Wi-Fi or
another explicitly configured transport.

## Linux-side topics

Inputs:

```text
/right_controller_pose   geometry_msgs/msg/PoseStamped
/right_controller_input  sensor_msgs/msg/Joy
/joint_states             sensor_msgs/msg/JointState
```

Command:

```text
/drok_arm/joint_command   sensor_msgs/msg/JointState
```

Debug:

```text
/drok_vr/target_pose
/drok_vr/current_ee_pose
/drok_vr/ik_success
/drok_vr/active
/drok_vr/position_error
/drok_vr/orientation_error
```

`/drok_vr/active` means the deadman and anchor are active. Use
`/drok_vr/ik_success` to determine whether the current target produced a valid
IK solution.

## Coordinate mapping

Mapping is configured in:

```text
src/drok_vr_teleop/config/vr_teleop.yaml
```

Position mapping:

```text
mapped_position[i] =
  position_scale[i] * position_sign[i] * vr_delta[position_axis[i]]
```

Orientation mapping:

```text
R_mapped = M * R_vr_delta * transpose(M)
```

The initial configuration is identity. During the first real Quest test, move
one translation or rotation axis at a time and calibrate the axis order, signs,
scale, and orientation matrix. For conservative initial tests, consider:

```yaml
position_scale: [0.2, 0.2, 0.2]
max_joint_step_rad: 0.01
```

## Build and run on Linux

Build:

```bash
cd ~/DROK_ARM_VR_RC_demo
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

Run simulation:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
./tools/run_sim.sh
```

Run VR controller:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch drok_vr_teleop vr_teleop.launch.py
```

The MuJoCo viewer emitted a GLFW/Wayland window-position error in the previous
Linux session and exited after backend initialization. If that happens again,
use an Xorg desktop session or fix the local GLFW display backend before the
end-to-end simulation test.

## Diagnostics

Check that every required publisher exists:

```bash
ros2 topic info /right_controller_pose -v
ros2 topic info /right_controller_input -v
ros2 topic info /joint_states -v
```

Use bounded commands so an absent publisher does not leave the terminal blocked:

```bash
timeout 3 ros2 topic echo /right_controller_pose --once
timeout 3 ros2 topic echo /right_controller_input --once
timeout 3 ros2 topic echo /joint_states --once
```

The controller remains in `WAITING` until valid controller pose, controller
input, and joint-state messages are all available.

## Verified baseline behavior

- All four repository packages build under ROS 2 Humble.
- ROS graph exposes the required subscriptions and publishers.
- Synthetic pose/Joy/joint-state regression passed.
- No command is published before deadman activation or after release.
- Relative motion changes the IK command.
- Per-cycle command step is limited to 0.02 rad with the default config.
- Pose timeout disables control.
- Restoring pose while grip remains held does not reactivate control.
- Release and re-press creates a new anchor and resumes commands.

## Not implemented yet

- Unity project and Quest APK
- Unity/Quest ROS transport setup
- real-device coordinate calibration
- JOINT7 gripper teleoperation
- SVD singularity detection
- adaptive damping
- J-PARSE
- singular-direction attenuation

## Recommended first prompt in Windows Codex

```text
Read docs/WINDOWS_UNITY_HANDOFF.md completely. Create or update a Windows Unity
project for Meta Quest 3 that reads the right controller pose and grip, then
publishes right_controller_pose as geometry_msgs/msg/PoseStamped and
right_controller_input as sensor_msgs/msg/Joy according to the documented
contract. Start with Quest Link Play Mode, keep the ROS transport configurable,
and do not implement singularity handling in Unity.
```
