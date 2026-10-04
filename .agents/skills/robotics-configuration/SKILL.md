---
name: robotics-configuration
description: Maintain documented ROS parameters, deployment settings and robot calibration with explicit precedence and package ownership.
---

# robotics-configuration

Read [package architecture and configuration](../../../src/README.md), [container operation](../../../docs/CONTAINERS.md), and [operating rules](../../../AGENTS.md).

- Put tunable behavior in package-owned YAML or another appropriate configuration file rather than buried Python/C++ literals. Keep credentials in credential providers, not YAML, launch defaults or .env examples. Fixed protocol/algorithm constants may remain in code.
- Above every new or edited configuration item, put a comment explaining purpose, units or accepted values, and relevant operational effects. A group heading or trailing comment is not a substitute for the item's own preceding comment. Apply this to YAML, .env.example, configurable launch declarations, Xacro properties and firmware settings as appropriate to their format.
- Keep ROS YAML node selectors and ros__parameters aligned with actual node names/namespaces. Declare parameters with matching types, validate ranges, and distinguish startup-only parameters from supported dynamic changes.
- Own Nav2 and SLAM settings in bringup/config; drive calibration in drive_controller/config; voice and rooms in senses/config; model dimensions in the canonical Xacro. Give new camera, LiDAR, localization, controller or perception settings a clear owner rather than a monolithic global file.
- Trace actual precedence: node defaults, loaded YAML, launch parameter overrides and Compose/environment inputs. Do not assume one universal order; inspect the parameters list and launcher for the affected setting. Explain the effective source and whether rebuild/relaunch is required.
- Preserve read-only /config mounts, runtime state/maps outside Git, existing calibration and measured room poses. Do not overwrite saved state or recalibrate without an assigned task.
- Externalize existing embedded settings only within the requested scope, preserving their values and behavior. Bring untouched legacy items into compliance in a separately scoped cleanup; do not claim the whole repository is already compliant.
- Firmware compile-time settings stay in an appropriate documented header/sketch when the toolchain requires them; distinguish recompilation/flashing from ROS parameter reloads.

Validate parsing, types, selectors, resource installation/mounts and meaningful override behavior. Use param get/dump only for read-only confirmation in an existing runtime; do not param set/load live nodes unless explicitly assigned. Report effective values without exposing secrets.
