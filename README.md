# R2: a talking ROS 2 tank robot

R2 combines an Xbox-controlled tank chassis, camera, LiDAR, mapping, navigation
and a Strands voice agent. The current version runs on **Arduino VENTUNO Q**:
Linux runs ROS and local AI in containers; the STM32 handles motors, encoders and lights.

**Current status:** local conversation and D11 speech feedback work on the bench, MCU firmware is
provisioned, and isolated software checks pass. The left motor turned in both directions on the bench.
The encoder connection needs attention. See [acceptance](docs/ACCEPTANCE.md) for remaining checks.

![R2 on the original Raspberry Pi chassis](img/r2.jpg)

## Start here

| I want to… | Read |
| --- | --- |
| Understand how it works | [Architecture](docs/ARCHITECTURE.md) |
| Set up the board and containers | [Installation](docs/INSTALL.md) |
| Talk to it before wiring the chassis | [Bench voice guide](docs/VOICE.md#try-it-on-the-bench) |
| Connect motors, encoders and lights | [VENTUNO wiring](docs/VENTUNO_WIRING.md) |
| Launch it and use Foxglove | [Operation](docs/OPERATION.md) |
| Check the completed build safely | [Acceptance checklist](docs/ACCEPTANCE.md) |
| Find mapping, navigation or developer details | [Documentation index](docs/README.md) |

Run setup/check commands on the VENTUNO from this repository:

```bash
make config
make build
make test
```

Robot launches run in your SSH terminal so you retain Ctrl-C control. For voice
alone, use `make launch-bench-audio`. For camera and D11 feedback, use `make launch-bench` with the existing inference services running; see
the bench guide for endpoints and audio selection.

## Hardware and project history

The chassis uses two JGA25-371 encoder gear motors, BTS7960 drivers, a Logitech
Brio webcam/microphone, USB speaker, USB LiDAR and Xbox controller.
[Build photographs](docs/HARDWARE.md) describe the original Pi chassis and power layout.
### VENTUNO Q wiring at a glance

Use the STM32 shield sockets highlighted in teal for the robot jumpers.
Check the [wiring guide](docs/VENTUNO_WIRING.md) for driver logic levels,
enable pull-downs, encoder supply and bench acceptance before connecting power.

![Top-view locator for the STM32 shield sockets and Qualcomm 40-pin header](img/ventuno-q-headers.svg)

![Jumper connections for both BTS7960 drivers, both encoders and the voice LED](img/ventuno-q-jumpers.svg)

The complete Raspberry Pi 5 version is preserved at the immutable
[Pi baseline](https://github.com/jameselsey/robotics/tree/8100627c087d5cc25e0c40bdf27b5d8a42e131bf).
Use that revision's code and instructions together. Current migration status is
in [the checkpoint](docs/VENTUNO_MIGRATION.md).

This is a learning project: electronics, ROS, AI, perception and navigation, one
working feature at a time. The architecture and focused guides also serve as
notes for explaining the build on YouTube.
