# Launch, observe and maintain R2

Run from the repository root on the board, usually through SSH. **Launch in your
own foreground terminal** so Ctrl-C remains available. Chassis wiring and physical
acceptance are still pending; use bench voice until [acceptance](ACCEPTANCE.md) is complete.

## Choose a mode

| Command | Runs |
| --- | --- |
| `make launch-bench` | Voice, robot description and Foxglove; existing inference; no drive, Router or sensors |
| `make launch` | Local voice, MCU drive, camera/LiDAR, controller and SLAM mapping |
| `make launch-navigation` | Mapping mode plus Nav2 |
| `make launch-localized MAP_NAME=house` | Saved map, AMCL and Nav2; no online SLAM |
| `make launch-nova` | Full robot with cloud Nova voice instead of local voice |

Full local robot launch starts its inference dependencies. It uses ports
18085/18086/28181, whereas bench defaults to the existing prototype at
8085/8086/18181. Before switching, stop the prototype from its owning terminal.
Preflight rejects another stack using FastRPC. `make inference` is an optional
foreground inference-only workflow; it starts no ROS nodes.

Ctrl-C stops services belonging to the selected Compose invocation. Bench leaves
its external inference services running. The shared lock rejects simultaneous
robot/bench launches; all services have `restart: no`. Avoid `--profile '*' up`,
which selects multiple backends and setup/tool services.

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
`ROS_SERVICE=ros-bench` or `ROS_SERVICE=ros-nova` for those modes. Inside the shell,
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
| MCU pin/protocol settings | Hardware firmware | Compile and explicitly provision while disconnected; see wiring |

Named launch arguments override their corresponding YAML fields. Other fields use
YAML over node defaults. Compose supplies backend and configuration-file selection;
these cannot be replaced through `ARGS`. For supported full-robot launch settings:

```bash
make launch ARGS='enable_mapping:=false enable_navigation:=false'
```

Bench rejects `ARGS` overrides to preserve its isolation. Use `.env` for bench audio.
Keep credentials in AWS credential providers. Nova mounts `AWS_DIR` read-only;
refresh SSO outside the container first. SSO refresh within that mount is unverified.

## Maps, calibration and backups

`make save-map MAP_NAME=house` writes `runtime/maps/house.yaml` and `.pgm`.
[Mapping](MAPPING.md) and [navigation](NAVIGATION.md) explain frames and goals.
`make calibrate-angular` observes manually driven movement and prints results;
it does not drive or rewrite YAML. Recheck Pi calibration after rewiring.

Back up `runtime/maps/` and `runtime/state/`, plus your private `.env` separately.
Models are downloadable/cache data; credentials must remain outside repository backups.
