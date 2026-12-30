# Container implementation and maintenance

For first setup use [installation](INSTALL.md); for launch commands use
[operation](OPERATION.md); for audio use [voice](VOICE.md). This page covers the
execution boundary and reproducible build inputs.

## Isolation

ROS Jazzy, Python/Strands, PyAudio and the pinned LiDAR overlay live
inside ARM64 images. No host ROS, venv or `~/vendor_ws` is required. Runtime uses
installed overlays, a read-only root filesystem, dropped capabilities and scoped
device mounts. The hardware overlay provides full peripheral access. Camera bench isolates Router in the LED relay and mounts the voice feedback module read-only.

`make test` runs `checks` with no network, devices, credentials, mounts or Docker
socket. Production imports/resources run in a separate process from unit stubs,
followed by package tests, deployment/native-firmware checks and Ruff.

```bash
make config
make build
make test
make lint
```

BuildKit is the default. `make build` automatically selects the validated local
`robotics-dependencies:phase3` image when present. Use `ROS_BUILD_ARGS=` to request
a fresh dependency build, allowing at least 8 GiB free. Shared runtime layers still
contain some build tools; the runtime image is not a minimal production image.
No command automatically prunes Docker or host storage.

## Pinned inputs

| Input | Source of truth |
| --- | --- |
| ROS base and inference image digests | [Dockerfile](../docker/ros/Dockerfile), [Compose](../docker-compose.yml) |
| Python direct requirements | [requirements.txt](../requirements.txt) |
| ARM64/Python 3.12 dependency hashes | [requirements.lock](../docker/ros/requirements.lock) |
| Test dependencies | [test requirements](../docker/ros/test-requirements.lock) |
| LiDAR source revision | [vendor.repos](../vendor.repos) |
| Validated GenieX executable hash | [geniex.sha256](../docker/inference/geniex.sha256) |
| MCU core/libraries | [sketch profile](../firmware/robot_io/sketch/sketch.yaml) |

Ubuntu/ROS apt sources can receive distribution patches on future uncached builds;
this is not a bit-for-bit apt snapshot. GenieX reuses the board's validated host
runtime read-only with updates disabled. Accelerator libraries/firmware remain
host prerequisites; new-board provisioning is not automated here.

ASR setup downloads the pinned Whisper Small Quantized 0.57.0 bundle named
`qualcomm-qcs8275`. The board identifies as VENTUNO/QCS8300. Piper runs on the
CPU with the British English voice from the Pi baseline. Its small, read-only service
makes no accelerator or audio device mounts. Model files stay outside Git.

## Persistent data

| Host location | Container role |
| --- | --- |
| `runtime/maps/` | `/maps`: occupancy maps and optional alternate room files |
| `runtime/state/ros/` | ROS home, launch lock, pose state and navigation journal |
| `runtime/state/logs/` | ROS process logs |
| `runtime/state/home/` | Writable runtime home |
| `runtime/models/asr/`, `tts/`, `wakeword/` | Default model folders; paths overridable in `.env` |
| `GENIEX_CACHE_DIR` | Local model cache; default `$HOME/.cache/geniex` |
| Project ASR/TTS named volumes | Worker caches |
| `src/drive_controller/config`, `src/senses/config` | Read-only `/config` mounts |

`prepare` creates only project runtime folders and copies retained maps/wake assets
when missing. `.env` and `runtime/` are ignored/excluded from build context.
Keep separate backups of state and maps.

## Networking and readiness

ROS uses host networking for DDS and Foxglove. Inference ports are published only
on loopback: ASR 18085, TTS 18086, GenieX 28181 and wake word 10400 by default.
Full robot and bench default to existing ASR and GenieX endpoints (8085 and 18181); see [voice](VOICE.md).

API health means liveness. Bench performs real warmup before ROS; the full robot
currently does not perform that warmup. Local tools require a real structured-call
probe. No automatic restart policy is used, and the shared lock prevents competing
robot/bench launches. Managed inference preflight rejects another FastRPC inference stack.

## Updating dependencies

Resolve changed Python requirements in a disposable ARM64/Python 3.12 build
container using `pip install --dry-run --ignore-installed --report report.json -r
requirements.txt`. Generate the lock with `tools/lock-python.py`, review hashes,
then rebuild/test. Do not install application dependencies into host Python.
Review vendor SHAs, model/runtime changes and image digests explicitly.

Optional RViz uses `make build-rviz` and `make rviz` with an accessible Linux X
display. X authorization is operator-managed; Mac/XQuartz operation is unverified.
Use Foxglove for the laptop workflow.

## Continuous integration

[The CI workflow](../.github/workflows/checks.yml) validates documentation links,
Compose profiles, a build from the pinned base and `make test`. It uses the native
`ubuntu-24.04-arm` runner listed in [GitHub's runner reference](https://docs.github.com/en/actions/reference/runners/github-hosted-runners).
It has read-only repository permissions and no board connection or deployment step.
The first hosted run is pending the user's push; local equivalents pass on VENTUNO.

Run `python3 tools/check-docs.py` locally to check guide paths and heading anchors.
It does not check external website availability or render Mermaid diagrams.
