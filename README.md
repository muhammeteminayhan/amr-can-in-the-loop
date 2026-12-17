# amr-can-in-the-loop

Drive and safety layer for a small differential-drive indoor AMR (hospital delivery class),
built to be carried over to a real robot: a C++ `ros2_control` hardware interface talks to a
motor-driver ECU over SocketCAN, the ECU firmware core is hardware-independent C++, and the
safety layers are tested by fault injection.

> Status: work in progress. Everything runs in simulation and on virtual CAN (vcan); nothing
> here has been run on physical hardware. See docs/PROGRESS.md.

Stack: ROS 2 Humble, Gazebo Fortress, ros2_control, Nav2, SocketCAN, cantools, GitHub Actions.

## Build

```bash
scripts/setup_host.sh check        # what is missing
sudo bash scripts/setup_host_sudo.sh   # root steps (apt, vcan, rtprio), run by you
scripts/setup_host.sh user         # pip --user tools, rosdep update
make build test
```

The project uses `ROS_DOMAIN_ID=42` and runs every ROS command in a clean shell
(`scripts/ws_exec.sh`), so other workspaces sourced in `~/.bashrc` do not interfere.
