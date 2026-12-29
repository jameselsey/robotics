# Launch, observe and maintain R2

Run from the repository root on the board, usually through SSH. **Launch in your
own foreground terminal** so Ctrl-C remains available. Full chassis integration remains pending.
For voice-only use, use bench voice until [acceptance](ACCEPTANCE.md) is complete.

## Choose a mode

| Command | Runs |
| --- | --- |
| `make launch-imu` | [Tabletop IMU and Foxglove](IMU.md) with idle MCU and motor power disconnected |
| `make launch-bench-audio` | Local voice, robot description and Foxglove without camera, Router or drive IO |
| `make launch-drive` | Real drive and encoders with joystick, camera, D11 and bench voice services. No LiDAR, SLAM or Nav2. |
| `make launch-bench` | Bench voice with camera, read-only visual questions and D11 feedback. Requires idle robot firmware |
| `make launch` | Local voice, MCU drive, [IMU data](IMU.md#full-robot), camera/LiDAR, controller and SLAM mapping |
| `make launch-navigation` | Mapping mode plus Nav2 |
| `make launch-localized MAP_NAME=house` | Saved map, AMCL and Nav2; no online SLAM |

Full robot launch, drive and bench reuse the board's existing Whisper and GenieX
services on ports 8085 and 18181. Set `BENCH_SPEECH_URL` and
`BENCH_GENIEX_BASE_URL` in `.env` to change those endpoints. Full robot preflight
checks that GenieX lists `GENIEX_MODEL` (Qwen3-VL-4B-Instruct by default).
The external overlay needs Docker Compose 2.24.4 or newer for `!override`.
The robot starts CPU Piper on port 18086 and wake detection. Ctrl-C leaves
the external services running.

For standalone operation, stop the other stack from its owning terminal first,
prepare the [local models](INSTALL.md#prepare-local-models), then use
`make launch ROBOT_INFERENCE=managed`. This starts project Whisper and GenieX
on 18085 and 28181 and checks for FastRPC conflicts. The same option works
with navigation and localized launches. `make inference` runs just the project
inference services in the foreground.

The shared lock rejects simultaneous
robot/bench launches; all services have `restart: no`. Avoid `--profile '*' up`,
which also selects setup and diagnostic services.

## Drive commissioning without LiDAR

Pair the controller before launch. Use the existing [bench voice endpoints](VOICE.md#try-it-on-the-bench) and robot
firmware. Complete the [electrical checks](ACCEPTANCE.md) first. Keep motor
power disconnected for voice, controller and hand-turned encoder checks.
A controller paired after startup may need an operator relaunch for detection.

```bash
make launch-drive
```

This foreground command enables **both** motor channels and the normal
`/cmd_vel` subscriber. Keep the unused driver disconnected for single-side tests.
Voice motion tools are forced off. Other ROS publishers can still command motion.
The voice node sends D11 feedback directly via Router while drive owns the MCU
session. The bench LED relay stays off. Launch arguments are fixed and the
exclusive lock is shared with the other modes. Use Ctrl-C in the launch terminal.

In Foxglove check `/wheel_diagnostics` while turning the wheel by hand. Only the
corresponding steps should change. Confirm `/joy` mapping and zero `/cmd_vel`
on release before powered tests. The configured normal enable is button index 6
and turbo is index 5. Verify both on this controller. No scan or map is expected.
Use `make launch-bench` for motor-free camera operation when the MCU session is idle.
The drive profile mounts the updated MCU adapter, launcher and senses launch file
read-only. Rebuild for full robot mode to pick up the adapter changes.

## Connect Foxglove

On a laptop on the same network, open a Foxglove connection to:

```text
ws://<VENTUNO-hostname-or-IP>:8765
```

Use a 3D panel with fixed frame `map` for mapping/navigation, or `base_link` for
bench robot description. Add panels as needed:

| View | Topics |
| --- | --- |
| Robot and transforms | `/robot_description`, `/tf`, `/tf_static`, `/joint_states` |
| Camera | `/image_viz/compressed`, `/camera_info` |
| Mapping | `/scan`, `/map`, `/odom` |
| Rooms and route | `/visualization_marker_array`, `/plan`, costmap topics |
| Voice | `/voice_state`, `/voice_transcript` |
| Health | `/foxglove_health`, `/wheel_diagnostics`, `/navigation_diagnostics` |

Bench intentionally has no scan, odometry, wheel health, rooms or navigation.
Missing those topics in bench is expected. Mac/Foxglove full-robot rendering is a
physical acceptance item, not established by the isolated test suite.

## Logs and diagnostics

```bash
make status
make logs
make health
make shell
```

`health` and `shell` reuse the running ROS container. Select
`ROS_SERVICE=ros-bench` for the bench mode. Inside the shell,
use read-only commands such as `ros2 topic list`, `ros2 node list` and
`ros2 topic echo /wheel_diagnostics --once`.

To follow bench logs from another terminal:

```bash
docker compose -f docker-compose.yml -f compose.bench.yaml --profile bench logs -f ros-bench
```

Voice logs show listening, transcription, generation, synthesis and playback.
`Local assistant reply:` records generated response text; it does not establish
that playback was audible. Process logs persist in `runtime/state/logs/`.
Navigation events are in `runtime/state/ros/robopi/navigation_events.jsonl`;
`make navigation-log` follows them.

## Changing settings

| Edit | Purpose | Apply |
| --- | --- | --- |
| `.env` | Device paths/names, group IDs, ports, model/runtime folders | Relaunch from your terminal |
| `src/drive_controller/config/drive_controller.yaml` | Geometry, encoder direction, calibration and speed limits | Relaunch; no image rebuild |
| `src/senses/config/voice_agent.yaml` | Voice behavior and local tool gate | Relaunch; no image rebuild |
| `src/senses/config/rooms.yaml` | Room polygons and reviewed navigation poses | Agent reload tool when enabled, or relaunch |
| Python/launch code or dependencies | Application behavior | `make build`, `make test`, then relaunch |
| Camera bench LED relay and audio_feedback.py | Read-only source mounts | Relaunch the bench after editing. Build and launch never flash the MCU. |
| MCU pin/protocol settings | Hardware firmware | Compile and explicitly provision while disconnected; see wiring |

Named launch arguments override their corresponding YAML fields. Other fields use
YAML over node defaults. Compose supplies backend and configuration-file selection;
these cannot be replaced through `ARGS`. For supported full-robot launch settings:

```bash
make launch ARGS='enable_mapping:=false enable_navigation:=false'
```

Bench rejects `ARGS` overrides to preserve its isolation. Use `.env` for bench audio.

## Maps, calibration and backups

`make save-map MAP_NAME=house` writes `runtime/maps/house.yaml` and `.pgm`.
[Mapping](MAPPING.md) and [navigation](NAVIGATION.md) explain frames and goals.
`make calibrate-angular` observes manually driven movement and prints results;
it does not drive or rewrite YAML. Recheck Pi calibration after rewiring.

Back up `runtime/maps/` and `runtime/state/`, plus your private `.env` separately.
Models are downloadable/cache data.
