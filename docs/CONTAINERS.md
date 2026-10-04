# Container workflow on VENTUNO Q

The Linux stack and phase-4 adapters are implemented. **The robot is still not
physically ready to drive:** follow
[the wiring guide](VENTUNO_WIRING.md) first. The launcher holds an exclusive shared
runtime lock and checks protocol-1 MCU status before starting ROS. No robot launch
or inference stack restart was performed by the agent. The VENTUNO firmware was
provisioned and safe Router status verified after MCU reset in phase 4.

Local voice is half-duplex Whisper -> GenieX -> Piper. The pinned QAIRT runtime
omits tool schemas from its native prompt; the `qwen3` compatibility mode adds
Qwen's documented tool section to each Strands request. A real API tool-call probe
and streamed Strands tool/result round trip now pass. Responses still must contain
API `tool_calls`; this project never parses prose/XML/JSON output into commands.
`local_tools_enabled` remains false until wiring acceptance; enabling it requires
a fresh harmless runtime probe before robot tools attach. `local_tool_prompt_mode`
is startup-only: `qwen3` for the installed Qwen3-VL runtime, `native` for a server
that renders schemas itself. YAML overrides the node default; changes require
operator relaunch. Nova retains its existing tools and cloud vision.

`tools/check-local-tools.py --url http://127.0.0.1:18181/v1` performs the harmless
local API and Strands round-trip fixture in the checks image with host networking.
It opens no audio/Router devices and starts no services. Use port 28181 for this
repository's inference stack. New adapter code requires the rebuilt ROS image.

## Build and check without hardware

Run from the repository root on this ARM64 board:

```bash
make config
make build
make test
make lint
```

These commands build images and run isolated checks; they do not launch robot
nodes or inference services. `checks` has no network, device mounts, credentials,
or Docker socket. It runs production import/AEC/MP3/URDF checks in a fresh Python
process, all package tests, deployment-policy tests, and incremental Ruff checks.
ROS, PyAudio, AWS/Strands, WebRTC, colcon, and the source-built LiDAR driver stay
inside images. No host ROS, venv, `pip install`, or `~/vendor_ws` is needed.

The ROS base and inference images are digest-pinned; `vendor.repos` pins the LiDAR
source commit. Python direct requirements are in `requirements.txt`; the complete
ARM64/CPython 3.12 hash lock is `docker/ros/requirements.lock`. NumPy stays at 1.26.4
for the Jazzy distribution ABI. Test tooling has a separate hash lock. Native
packages come from the Ubuntu/ROS apt repositories, so an uncached future build
can receive newer distribution patches; this is not a bit-for-bit apt snapshot.

The Dockerfile has dependency, Python, build, test, runtime, and RViz stages.
Runtime copies installed overlays rather than source/build trees. System layers
are shared with the build/test image, including compiler/test tools, to reuse the
existing Jazzy cache on this nearly full board. Runtime is not yet a minimal
production image. Allow at least 8 GiB free for a build without that cache.
The Makefile defaults to `DOCKER_BUILDKIT=0` to reuse the board's existing legacy
cache. Compose otherwise selects a separate BuildKit cache and can duplicate
several GiB of layers. On a host with sufficient space, opt in with
`DOCKER_BUILDKIT=1 make build`; the legacy builder is deprecated upstream.
No command automatically prunes Docker images or host files.

## Prepare persistent data

```bash
cp .env.example .env
# Review/edit .env: host UID/GID, paths, devices, ports; no secrets.
make prepare
```

`prepare` only creates project-owned `runtime/` directories and copies retained
map/custom wake-word files if the destination does not already exist. It never overwrites saved
maps or changes host device permissions. `.env` and `runtime/` are ignored by Git
and excluded from image build context. Back up `runtime/` separately.

| Data | Location |
| --- | --- |
| Maps saved by SLAM | `runtime/maps/` -> `/maps` |
| ROS home / localization / navigation journal | `runtime/state/ros/` -> `/state/ros` |
| ROS process logs | `runtime/state/logs/` -> `/state/logs` |
| Runtime home | `runtime/state/home/` -> `/state/home` |
| ASR/TTS models | `runtime/models/asr/`, `runtime/models/tts/` |
| Custom wake-word models | `runtime/models/wakeword/`, mounted read-only |
| ASR/TTS caches | Project-scoped `asr-cache` / `tts-cache` named volumes |
| GenieX model cache | `GENIEX_CACHE_DIR`, default `$HOME/.cache/geniex` |
| Drive/voice/room settings | Source YAML under `src/`, mounted read-only as `/config` |

The retained custom computer wake-word assets remain in Git and are copied to
runtime by `prepare`; their model ID is `computer` (the server strips `_v2`).
Large downloaded ASR/TTS/GenieX models stay outside Git. Application-specific
models are not baked into the ROS image. Download ASR/TTS with:

```bash
make setup-models
```

This needs internet and additional disk space. The downloader uses pinned
Whisper Small Quantized 0.57.0 and Piper English 0.57.1 packages with the
`qualcomm-qcs8275` model bundle names used by the verified board prototype.
Those are model artifact identifiers, not a claim that VENTUNO's MPU is QCS8275.
The device tree identifies this board as `arduino,monza` / QCS8300.
Downloads are explicit setup tasks, never part of ordinary robot startup.

To reuse existing models without copying them, set `ASR_MODELS_DIR` and
`TTS_MODELS_DIR` to their actual directories in `.env`. Defaults do not depend on
the neighboring voice checkout. Verify they contain complete model binaries and
no `.download` marker. `make prepare` does not download or copy models.

GenieX uses the board's existing NPU runtime, mounted read-only from
`GENIEX_RUNTIME_DIR` (default `$HOME/.local/share/geniex`) with updates disabled.
Preflight checks its executable against `docker/inference/geniex.sha256`.
FastRPC libraries and Qualcomm firmware/configuration remain host interfaces.
This preserves the working prototype's ABI without installing new host packages;
provisioning that runtime on another board remains a prerequisite. The cache
should contain `qualcomm/Qwen3-VL-4B-Instruct` or the reviewed `GENIEX_MODEL`.
A successful `/v1/models` response does not prove model warmup or tool support.

## Local inference only

```bash
python3 tools/preflight.py --mode local
make inference
```

This starts openWakeWord, separate Whisper/Piper vendor workers, and GenieX in
foreground. Ctrl-C stops this Compose invocation. It does not start ROS. Preflight rejects another running container using FastRPC devices. Do not
run a second inference stack against the same NPU/cache while the standalone
prototype is active; stop that prototype from its own terminal when deliberately
switching stacks. The agent does not stop it during migration.

Service APIs are loopback-only. Defaults use ports 18085 (ASR), 18086 (TTS), 28181
(GenieX), and 10400 (wake word), so the HTTP ports differ from the prototype.
Containers use Compose networking; the host-network ROS container accesses those
loopback-published APIs. Health checks mean API/TCP liveness, not completed model
initialization. Phase 4 will validate request/tool handling and readiness.

All services use `restart: "no"`; robot startup is always operator-controlled.
All services have explicit profiles, so plain `docker compose up` does not silently
start inference or hardware. Specify a service/profile intentionally. Do not use
`--profile '*' up`: it includes download tasks, tooling, and both ROS backends.

## Foreground robot workflow (requires provisioned MCU)

After firmware and wiring acceptance, the user-operated commands are:

```bash
make launch
make launch-navigation
make launch-localized MAP_NAME=house
make launch-nova
```

They select one ROS backend with `--abort-on-container-exit` and preserve Ctrl-C
control. Robot containers use SIGINT with a 30-second cleanup grace period and no
restart policy. Local ROS waits for inference/wake-word API health; Nova needs only
wake-word service. `ARGS='name:=value ...'` forwards quoted launch assignments;
backend and config selection come from Compose and cannot be overridden there.
Missing/active/faulted MCU status rejects startup before ROS. Both variants share
the launch lock; launching a second stack cannot replace the first one.

Only `compose.hardware.yaml` gives ROS access to camera, LiDAR, sound, input, and
the Router socket. It maps camera/LiDAR to stable container paths `/dev/video0`
and `/dev/ttyUSB0`; set their actual host paths or `/dev/*/by-id` links in `.env`.
Audio/input directories expose their device nodes; reconnecting a newly enumerated
USB device may require operator-controlled container recreation. There is no
blanket privileged mode or Pi GPIO device mapping.

Use the board's actual numeric audio/video/input/dialout/socket group IDs. The
sample IDs reflect this board, not every Linux machine. ROS runs as the configured
host UID/GID with added device groups, a read-only root filesystem, dropped
capabilities, and writable runtime mounts. Vendor accelerator workers run as root
inside their containers with specific FastRPC/DMA device mappings, as in the
prototype, without changing device permissions on the host.

Nova credentials are mounted read-only **only** by `compose.nova.yaml` into
`ros-nova`. Set `AWS_DIR` to an existing shared-profile directory, with
`AWS_PROFILE` / `AWS_REGION` as non-secret configuration. Credentials never enter
images, YAML, or local ROS. Shared credential/config profiles are supported by
this mount; SSO token refresh/cache behavior remains a phase-5 acceptance gate.

## Diagnostics and calibration

```bash
make status
make logs
make health
make shell
make save-map MAP_NAME=house
make navigation-log
make calibrate-angular
```

ROS commands execute in the existing container after sourcing its overlays; they
never create another robot process. Use `ROS_SERVICE=ros-nova` for Nova diagnostics.
`save-map` writes persistent `/maps`; it does not change SLAM lifecycle state.
Angular calibration remains passive and does not rewrite drive YAML. Review its
printed result, update the source config yourself, and relaunch from your terminal.
No diagnostic command makes robot startup ready in phase 3.

When the full robot is running after later phases, Foxglove on the Mac connects to
`ws://<VENTUNO-hostname-or-IP>:8765` (or `FOXGLOVE_PORT`). Inference ports stay local.

## Optional RViz

```bash
make build-rviz
make rviz
```

RViz now uses the ARM64 Jazzy base and the same DDS implementation/domain as ROS.
The hardcoded `robopi` CycloneDDS peer and amd64-only desktop base were removed.
This GUI workflow is for a Linux host with an accessible X display; set `DISPLAY`
and arrange X authorization yourself. Docker Desktop/XQuartz networking on a Mac
is not verified. Use Foxglove from the Mac for the planned robot workflow.

## Updating dependencies

Review `requirements.txt`, resolve it in a disposable ARM64/Python 3.12 container
with `pip install --dry-run --ignore-installed --report report.json -r requirements.txt`,
then run `python3 tools/lock-python.py report.json docker/ros/requirements.lock`.
Review the changed versions/hashes, rebuild, and run `make test` before accepting.
Use the corresponding disposable build stage when regenerating the lock; do not
install application dependencies into host Python. Update vendor SHAs and image
digests explicitly and validate them; never replace immutable pins with `latest`.

## Reusing the retained phase-3 dependency layer on this board

`robotics-dependencies:phase3` retains the already-built apt/venv ancestor. To
reuse it without reinstalling several GB of ROS packages:

```bash
make build DOCKER_BUILDKIT=1 ROS_BUILD_ARGS='--build-arg ROS_DEPENDENCIES_IMAGE=robotics-dependencies:phase3'
```

Compose's installed BuildKit client supports this; standalone `docker build`
with BuildKit requires a buildx plugin which is not installed here. The default
Dockerfile still builds dependencies from the pinned official ROS base. The
optional override is local cache reuse, not a portable substitute for that recipe.
Retain this tag while iterating; deleting ancestor tags can invalidate legacy
builder cache even when shared image bytes remain on disk.

## Optional live voice fixture check

[check-local-voice.py](../tools/check-local-voice.py) sends an explicitly selected
WAV to ASR, a fixed arithmetic prompt to GenieX, and generated sentence text to
Piper. It opens no microphone/speaker, attaches no robot tools and starts no
services. The phase-4 attempt against the existing prototype ports 8085/8086/18181
was initially blocked by automatic approval review; after the user explicitly
approved the fixture/endpoints, it passed ASR, streamed LLM and sentence TTS checks.
Physical audio/wake detection and the new robot Compose ports remain unverified.
Use explicit URL arguments to choose existing services; never start a competing
FastRPC stack to run this test. Its `--help` and imports are safe offline checks.

## Conversational bench test

Run `make build`, then `make launch-bench` from your own terminal. Plain `make build`
automatically reuses `robotics-dependencies:phase3` when available;
on other machines it builds dependencies from the pinned base. `ROS_BUILD_ARGS=`
explicitly requests that fresh dependency build.

Bench starts ROS and openWakeWord, reusing the existing voice demo's ASR (8085),
Piper (8086), and GenieX (18181) containers. Leave those three containers running.
They are Docker services using the accelerator, rather than a stray process to kill.
Before starting ROS, bench loads a persistent ASR session, runs a short LLM request,
and synthesizes a short TTS response without playback. Startup stops if any check
fails. The first conversation reuses that ASR session so its model stays loaded.
For the full robot stack later, stop the demo from its own Compose terminal before
starting the project's inference services; preflight detects conflicting stacks.

Bench mounts only `/dev/snd`. It starts Foxglove, voice, and robot description.
Drive, joint states, laser transforms, robot health, room markers, camera, LiDAR,
joystick, mapping, navigation, and vision are disabled. No Router socket or MCU firmware is needed.
No odometry is published in this conversational mode.
The shared launch lock prevents a simultaneous robot launch. Bench rejects `ARGS`
overrides so simulation cannot accidentally be replaced with real drive IO.

Use `.env` with `AUDIO_INPUT_NAME` (default `Brio`) and `AUDIO_OUTPUT_NAME` (bench default
`UACDemoV1.0`) matching your attached microphone and USB speaker. Replies and sound
effects use the selected output's native sample rate (48 kHz on this USB speaker).
Adjust `AUDIO_GID`
if the sound-device group differs. If needed, `BENCH_SPEECH_URL`, `BENCH_TTS_URL`, and
`BENCH_GENIEX_BASE_URL` select other existing local inference endpoints. Preflight
checks sound devices, wake models, and endpoint liveness without sending audio.

Say **“computer”**, wait for the R2 acknowledgement, then ask a question. Local voice
is turn-taking: wait for the spoken answer before asking again. Say “go to sleep”
to finish. Connect Foxglove from your Mac to `ws://<board-IP>:8765`, and view
`/voice_state` and `/voice_transcript`. Ctrl-C stops the bench ROS/wake stack and
leaves the external demo inference containers running. Live audio and latency must
be verified by the user; the recorded fixture check does not establish those.
