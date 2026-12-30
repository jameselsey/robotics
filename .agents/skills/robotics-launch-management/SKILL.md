---
name: robotics-launch-management
description: Edit ROS launch and Compose startup orchestration while preserving operator control, readiness and deployment profiles.
---

# robotics-launch-management

Read [container operation](../../../docs/CONTAINERS.md), [package architecture](../../../src/README.md), [operating rules](../../../AGENTS.md), Makefile, docker-compose.yml and applicable Compose overlays.

- bringup/all.launch.py owns full orchestration; package launch files own their subsystem. Expose deployment choices as documented arguments, resolve installed resources through package share, and type substitutions explicitly where ROS requires a numeric or boolean parameter.
- Trace selection from .env/Compose through docker/ros/robot-start.py into included launch files. Preserve hardware, bench, mapping and localized/navigation modes. Keep motion disabled and the Router socket out of the bench ROS container.
- Bench disables motor IO, LiDAR, controller and navigation. Camera bench adds the capture device and a separate brightness-only relay. Only the relay may access Router for idle status and LED output. Audio-only bench excludes both camera and relay.
- Preserve robot-start.py's shared exclusive lock, MCU protocol/status gate and rejection of safety-selection overrides. Keep readiness distinct from API liveness: model warmup and retained ASR session handling matter.
- Startup/shutdown belongs to the operator's foreground terminal. Do not invoke make launch*, make inference, docker compose up/down/restart, or start/stop/relaunch robotics or inference services. Give the operator the exact command when needed; do not add detached or auto-restart behavior.
- Declare dependencies and meaningful readiness checks; avoid introducing arbitrary delays to hide missing readiness. Preserve existing ordering unless a supported change requires it.
- Configuration-only runtime mounts may avoid an image rebuild; code copied into the installed runtime overlay requires a rebuild. Explain which applies and whether an operator relaunch is needed.

Validate Compose with make config. Check changed launch behavior in existing hardware-independent tests; use --show-args only in a suitable already-running or isolated test context, never a new robot launch. Preserve the tests for profile/device/credential isolation and installed ROS argument parsing.
