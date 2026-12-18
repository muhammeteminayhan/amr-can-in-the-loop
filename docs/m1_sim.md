# M1: robot and Gazebo mode

Captured from `make sim ARGS='headless:=true'` (Gazebo Fortress 6.18, headless
rendering) at commit `0a982ed9dcfe` on 2026-12-18. The automated version of these
checks is `amr_gazebo/test/test_sim_gz.py`.

## TF tree (`ros2 run tf2_tools view_frames`)

REP 105 / 120: `odom → base_footprint` from diff_drive_controller (50 Hz), the rest
from robot_state_publisher (wheels from /joint_states, the others static).

![TF tree](tf_tree.svg)

## `ros2 control list_hardware_components`

```
Hardware Component 1
	name: amr_drive
	type: 
	plugin name: 
	state: id=3 label=active
	command interfaces
		left_wheel_joint/velocity [available] [claimed]
		right_wheel_joint/velocity [available] [claimed]
```

## `ros2 control list_hardware_interfaces`

```
command interfaces
	left_wheel_joint/velocity [available] [claimed]
	right_wheel_joint/velocity [available] [claimed]
state interfaces
	left_wheel_joint/position
	left_wheel_joint/velocity
	right_wheel_joint/position
	right_wheel_joint/velocity
```

## `ros2 control list_controllers`

```
joint_state_broadcaster joint_state_broadcaster/JointStateBroadcaster  active
diff_drive_controller   diff_drive_controller/DiffDriveController      active
```

## Sensors

`ros2 topic hz /scan`: average rate: 10.000 Hz (720 samples, 360°,
0.12–12 m, σ = 1 cm). IMU on /imu at 100 Hz. Both bridged with ros_gz_bridge
(`amr_gazebo/config/gz_bridge.yaml`).

## Teleop

```bash
make sim
scripts/ws_exec.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
```

The world (`amr_gazebo/worlds/ward.sdf`) is an original layout: a 2.2 m corridor
with two rooms, a side corridor, a cart, a bed and a cabinet that narrows the
corridor.
