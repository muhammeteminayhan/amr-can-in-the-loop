# CLAUDE.md — amr-can-in-the-loop

ROS 2 Humble + Gazebo Fortress. Drive and safety layer for a small differential-drive
indoor AMR: ros2_control hardware interface <-> SocketCAN <-> simulated motor ECU.
Plan: docs/PLAN.md. Session-to-session state: docs/PROGRESS.md (read it first).

## Commands (always through make / scripts/ws_exec.sh, never a bare `colcon`)
- `make build` — colcon build in a clean env (only /opt/ros/humble sourced; ~/.bashrc overlays ignored)
- `make test` — all unit + integration tests; `make test PKGS=amr_ecu_core` for one package
- `make test-vcan` — same, but tests that need vcan0/vcan1 fail instead of skipping
- `make lint` (clang-format + ruff), `make tidy` (clang-tidy, needs a build), `make format`
- `make codegen` — regenerate C code from `amr_can_protocol/dbc/amr.dbc` (cantools pinned)
- `make sim` / `make sim-can` — launch gz / can mode; `ARGS='headless:=true'`
- `scripts/ws_exec.sh <cmd>` — run any ROS command in the project env (ROS_DOMAIN_ID=42)
- `make clean` — remove build/ install/ log/; `make du` — disk usage

## Rules
- Code, comments, docs in English. docs/interview-notes.md in Turkish.
- Warnings are errors (-Wall -Wextra -Wpedantic -Werror). clang-format, clang-tidy, ruff must pass.
- No allocation, no blocking calls in `read()` / `write()` of the hardware interface or the ECU loop.
- `amr_ecu_core` stays ROS- and OS-free (C++17, no heap in the loop); hardware behind its HAL.
- Humble uses plain `geometry_msgs/Twist` on the whole command chain (`use_stamped_vel: false`).
- Fortress-specific files only in `amr_gazebo`.
- Every published number comes from a real run with metadata (`amr_bench.metadata`): command,
  commit SHA, config hashes, seed. Report failed measurements too. No hardware claims.
- Gazebo headless for tests and measurements; GUI only on request.
- sudo: never run it; list the command for the user (scripts/setup_host_sudo.sh, scripts/vcan_up.sh).
- Conventional commits. Ask before creating repos or pushing (approved for the overnight run of 2026-12-18).
