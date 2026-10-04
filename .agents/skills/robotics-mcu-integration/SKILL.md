---
name: robotics-mcu-integration
description: Maintain VENTUNO firmware and the Linux Router adapter, including motor leases, encoder semantics and simulated IO.
---

# robotics-mcu-integration

Read [migration record](../../../docs/VENTUNO_MIGRATION.md), [wiring guide](../../../docs/VENTUNO_WIRING.md), src/drive_controller/drive_controller/mcu_backend.py, its tests and firmware/robot_io/sketch/sketch.ino.

- The Linux application talks through the Arduino Router adapter; STM32 firmware owns PWM, quadrature counting and LED output. Preserve drive_controller's ROS contracts and adapter separation from kinematics.
- Verify the actual board, installed CLI/core/library sources and electrical capabilities before board-dependent changes. Never copy Pi BCM numbering or use an UNO Q build target for VENTUNO.
- Preserve protocol version, boot/session identity, monotonic command sequence, MCU-clock expiry, bounded finite duty values and the independent motor command-expiry watchdog. Reject malformed/stale commands and fail closed after resets/disconnects.
- Preserve break-before-make motor updates and enable-line gating. A ROS-side timeout alone cannot replace the MCU watchdog.
- Encoder counts currently represent full quadrature cycles to preserve prior calibration semantics. Preserve units, inversion, rollover/discontinuity handling and measured odometry; do not fabricate ticks in simulation.
- LED leases and motor control have separate lifetimes. Confirm cancellation/shutdown behavior without assuming a Linux process can always send a final stop.
- Treat wiring/power/logic-level assignments as verified facts or explicitly pending. Document each configurable firmware item above its definition; compile-time hardware/protocol constants belong in the appropriate firmware source/header.
- Preserve src/drive_controller/drive_controller/router_bridge licensing and PROVENANCE.md. Prefer wrapper changes over casually editing vendored transport internals.
- Do not flash firmware, call motor/session-mutating Router methods or run calibration as passive diagnosis. Physical provisioning and staged wheels-raised/watchdog tests belong to the operator.

Run targeted mcu_backend and firmware tests, then applicable container integration/import checks. Compilation success is not electrical or physical acceptance. Deliver protocol/config changes, compatibility implications, verification and the operator's remaining steps.
