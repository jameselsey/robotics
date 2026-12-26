# R2 documentation

Start with [architecture](ARCHITECTURE.md), then follow installation, wiring and
operation. **Left drive has been bench tested. Full chassis wiring and physical
acceptance are pending.** The [acceptance checklist](ACCEPTANCE.md) separates the two.

## Build and use the robot

| Guide | What it covers |
| --- | --- |
| [Architecture](ARCHITECTURE.md) | Linux/MCU split, containers, ROS and AI data flow |
| [Installation](INSTALL.md) | Host prerequisites, models and first build |
| [VENTUNO wiring](VENTUNO_WIRING.md) | Header pins, electrical checks and firmware provisioning |
| [IMU preview](IMU.md) | Six-axis tabletop test and Foxglove model orientation |
| [Operation](OPERATION.md) | Foreground launch, Foxglove, logs and configuration |
| [Voice](VOICE.md) | Wake word, local Strands agent, warmup, audio and tools |
| [Acceptance](ACCEPTANCE.md) | Ordered checks before driving and navigation |
| [Camera](CAMERA.md) | Image topics and local/cloud still-frame questions |
| [Mapping](MAPPING.md) | Occupancy maps and named rooms |
| [Navigation](NAVIGATION.md) | SLAM/AMCL modes, reviewed goals and cancellation |
| [Encoder-to-SLAM guide](slam-mapping-guide.md) | Geometry, calibration and diagnostic walkthrough |

## Develop and maintain

- [Container details](CONTAINERS.md): isolation, dependency pins and persistent data.
- [ROS package ownership](../src/README.md): code boundaries and configuration precedence.
- [Migration checkpoint](VENTUNO_MIGRATION.md): evidence, pending work and review state.
- [Operating rules](../AGENTS.md): automation and operator control.

## Historical material

[Chassis photographs](HARDWARE.md) show the original Pi build. Its power and GPIO
layout are historical. The complete [Pi baseline](https://github.com/jameselsey/robotics/tree/8100627c087d5cc25e0c40bdf27b5d8a42e131bf)
contains native install instructions, vendor workspace setup and the old maintenance
audit. Current setup uses containers; no host ROS environment or Python venv is required.
