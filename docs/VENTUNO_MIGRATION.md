# VENTUNO Q migration plan and progress

This is the durable handoff for the migration from Raspberry Pi 5 to Arduino
VENTUNO Q. Read it alongside `AGENTS.md`, the working tree, and Git history when
resuming in a new session. Update it at phase checkpoints and before pausing
unfinished work. The agreed plan originated on 2026-10-03.

## Current checkpoint

- **Active phase:** 4 complete, awaiting user review. Phase 5 has not begun.
- **Implementation:** earlier phase-4 voice work is committed at `c6e0e1a`; the firmware provisioning and local structured-tool compatibility follow-up below is complete and uncommitted.
- **User review / commit / push:** clean `main` at `564134a` before this follow-up, three commits beyond locally recorded `origin/main`. No remote fetch, commit, tag, branch or push was performed. The user owns review and publishing.
- **Next step:** review and commit this phase-4 follow-up, then request phase 5 for integration and handoff. Wiring, loaded motor/encoder/LED acceptance and full power-cycle acceptance remain pending.
- **Hardware:** the VENTUNO has not been installed on the chassis or wired to its
  motors, encoders, LED, LiDAR, controller, or robot audio devices. Physical
  acceptance remains pending even if individual peripherals appear on the board.

| Phase | Status | Checkpoint |
| --- | --- | --- |
| 1. Preserve and clean | Committed at `d4931db` | Reviewed/pushed by user; local baseline tag verified |
| 2. ROS packaging/build | Committed at `4952a49` | Five packages build; all 67 colcon results pass |
| 3. Compose infrastructure | Committed at `ef9580a` | Container builds, 69 individual tests, isolated production smoke pass |
| 4. Local voice and MCU | Complete; final follow-up uncommitted, awaiting review | Pinned firmware provisioned and safe after MCU reset; live Strands tool round trip passes; builds and isolated tests pass; physical acceptance belongs to phase 5 |
| 5. Integration and handoff | Not started | Software acceptance; physical checks performed by user |

## Working agreement

- Continue on `main`; no separate VENTUNO development branch or Pi maintenance branch.
- Work one numbered phase at a time. At each checkpoint, summarize changes,
  validation, pending work, and a suggested commit message, then stop for review.
- The user owns commits, tags, and pushes. Never infer that review or publishing
  happened; inspect Git and ask only if the next requested task needs clarification.
- Never start, stop, restart, or relaunch the robot's ROS/robotics processes.
  The user launches from their own terminal and retains Ctrl-C control.
- Use isolated tests and simulation while hardware is disconnected. Never label
  software checks as physical verification.
- No unrelated host cleanup, Docker pruning, permission changes, or board-service
  changes. Install new application dependencies in images or disposable environments.
- Preserve ROS topic/action/frame contracts, calibration tools, navigation
  safeguards, maps, and useful project assets.

## Preserve the Pi baseline

The agreed Pi baseline is **`8100627c087d5cc25e0c40bdf27b5d8a42e131bf`**
(`Add angular odometry calibration tool`). The local working tree was clean and
GitHub `main` matched this commit during the planning inventory.

The local `pi5-final` tag was verified in phase 2 to resolve to the agreed SHA.
GitHub `main` was reverified at `4952a49` in phase 3; the tag was not returned by the remote
query, so its publication remains unconfirmed. The agent creates no tags.
If needed, these user-operated commands preserve the original Pi revision even
after `main` moves:

```bash
git tag -a pi5-final 8100627c087d5cc25e0c40bdf27b5d8a42e131bf -m "Final Raspberry Pi 5 baseline before VENTUNO Q migration"
git show --no-patch pi5-final
git push origin pi5-final
```

If the tag already exists, inspect its target instead of overwriting it. Keep
the immutable [Pi baseline](https://github.com/jameselsey/robotics/tree/8100627c087d5cc25e0c40bdf27b5d8a42e131bf)
link usable regardless of tag publication. The original install instructions,
experiments, and models remain available at that revision; do not rewrite history.

## End-to-end acceptance target

After all phases and physical wiring, the user must be able to:

- Start the robot using the documented foreground Compose workflow.
- Connect Foxglove from a Mac on the same network to the robot's port 8765.
- See the previously available camera, LiDAR, map, robot description, odometry,
  transforms, room/route visualization, voice information, and diagnostics.
- Connect an Xbox controller, use deadman driving, and control voice sessions.
- Use measured encoder odometry, SLAM mapping, saved-map localization, semantic
  room annotations, route preview, and Nav2 navigation with existing safeguards.
- Talk to the local voice agent, hear responses, ask camera questions, and use
  validated robot tools. Select Nova Sonic explicitly when desired.
- Observe motors stopping on command expiry, communication loss, reset, and
  shutdown; reconnect must not replay a stale command.

## Agreed architecture and defaults

- **ROS:** keep all ROS nodes and launch orchestration in one ARM64 Jazzy/Noble
  container, including audio capture/playback, conversation control, and robot tools.
- **Services:** separate openWakeWord, GenieX, Whisper ASR, Piper TTS, and optional
  RViz containers. Models and runtime state live outside images and Git.
- **Voice:** local Whisper -> GenieX -> Piper by default; retain selectable Nova.
  Local conversation is turn-taking, with input paused during responses.
  Preserve joystick cancellation; defer acoustic echo cancellation/barge-in for
  local voice. Retain the existing optional Nova audio processor.
- **Reference:** `/home/arduino/dev/voice` contains an existing local inference
  prototype. Adapt its service definitions and API clients into this repository;
  do not require that neighboring checkout to operate the finished robot.
- **Hardware:** retain the existing motors/drivers, encoders, LED, USB LiDAR,
  camera/microphone, speakers, and Xbox controller. Put PWM, quadrature counting,
  and LED output on STM32; retain ROS command mixing and odometry on Linux.
- **Transport:** use Arduino Router Bridge and the host Router service/socket.
  Firmware provisioning is separate from normal Compose startup.
- **Host boundary:** kernel drivers, device permissions, Docker, Arduino Router,
  and board accelerator firmware/runtime interfaces remain host responsibilities.
  ROS, Python libraries, and source-built application dependencies belong in containers.
- **Networking:** ROS uses host networking for DDS and Foxglove. Inference uses
  Compose networking and loopback-published APIs reachable by the ROS container.
- **Startup:** manual foreground robot startup, no automatic robot restart policy.

## Phased implementation

### Phase 1 — Preserve and clean the repository

- Document the Pi baseline and tag handoff prominently in the root README.
- Remove unused old voice/display experiments, logging-only camera node,
  duplicated models/assets, Ollama, and commented Hailo configuration.
- Remove their entry points and direct dependencies together. Preserve both
  active voice sound effects, camera capture/throttle, and existing robot logic.
- Consolidate outdated install, environment, camera, and mapping documentation;
  mark historical Pi instructions and power notes clearly.
- Persist this plan and future-session operating instructions in `AGENTS.md`.

### Phase 2 — ROS packaging and build cleanup

- Retain valid `ament_python` executable packages and `ament_cmake` resource
  packages. Correct metadata, manifests, installation, and direct dependencies.
- Separate responsibilities inside `senses` without renaming packages or public
  ROS interfaces. Preserve calculations, calibration, and navigation safeguards.
- Generate the canonical Xacro's URDF in build/install output; update lookup and
  tests so builds no longer overwrite tracked source. Review unused description
  resources and the empty view launch file as part of this build cleanup.
- Parameterize deployment paths, hostnames, devices, and settings. Introduce
  focused behavior tests and incremental style checks.

### Phase 3 — Reproducible Compose infrastructure

- Build ARM64 Jazzy/Noble images with build/test and runtime stages. Pin tested
  images/digests and Python dependencies.
- Build LiDAR/vendor code from a checked-in manifest with immutable revisions;
  remove reliance on `~/vendor_ws`, host ROS installation, and host venvs.
- Integrate separate inference/wake-word services and optional RViz tooling.
  Configure device passthrough without blanket privileged access.
- Persist maps, localization state, logs, downloads, and caches. Mount cloud
  credentials read-only only for the Nova option, never in source or ROS parameters.
- Replace legacy Make targets with container build/test/diagnostic and foreground
  launch workflows, preserving mapping/localized modes and calibration operations.

### Phase 4 — Local voice and STM32 integration

- Reuse persistent ASR and streamed LLM/sentence playback from the prototype,
  with bounded queues, cancellation, timeouts, and failure diagnostics.
- Preserve wake words, joystick/session control, transcripts, voice state, vision,
  movement limits, and localization/navigation protections across backends.
- Abstract inference and LED/hardware access. Test structured GenieX tools with
  harmless mocks before enabling motion tools; unsupported tools fail closed.
- Implement simulated and real Bridge adapters; put PWM, quadrature counting,
  and LED output in firmware with an independent command-expiry watchdog.
- Handle disconnects, resets, malformed/stale commands, and encoder discontinuity.
- Verify the VENTUNO firmware target, pin capabilities, and electrical requirements
  before assigning wires or flashing. Never use an UNO Q target or Pi BCM numbers.
- Document connector orientation, physical pin numbers, PWM/interrupt capability,
  ground and power, logic levels, driver-enable wiring, firmware setup, and initial
  checks. Mark unresolved facts pending; physical deployment is user-operated.

### Phase 5 — Integration, CI, and deployment handoff

- Add clean build/config/package and hardware-independent CI tests.
- Validate simulated ROS modes, topic/TF contracts, persistence, shutdown,
  inference readiness, cancellation, and reconnection. Use recorded fixtures where available.
- Document Mac/Foxglove access and the foreground startup/diagnostic workflow.
- User performs staged acceptance: USB devices, LED, hand-turned encoders,
  wheels-raised motors/watchdogs, odometry recalibration, manual driving,
  mapping/localization/navigation, then voice tools.
- Track physical checks as pending until observed; fix hardware-specific findings
  without silently changing the agreed coordinate or ROS contracts.

## Evidence and known gates

The following were observed during planning and phase 1; query again before using
them for a board-dependent implementation choice:

- Device-tree `arduino,monza` identifies VENTUNO Q. OS: Ubuntu 24.04.4 ARM64.
- Docker Engine 29.1.3, Compose 2.24.6, Arduino App CLI/daemon 0.12.1.
- Router socket exists at `/var/run/arduino-router.sock`.
- Installed Arduino core 0.90.0 exposes only `arduino:zephyr:unoq` in the board
  catalog. A correct VENTUNO MCU toolchain/target must be verified before firmware work.
- Host ROS and pytest were absent. Do not install ROS on the host to bypass this.
- Existing motor code has no command-expiry watchdog; MCU migration must add one.
- The local inference prototype documents successful short tests, not production
  robot operation. API health does not prove model readiness or tool support.
- GenieX QAIRT tool calling needs explicit validation on this board/model; an
  [upstream report](https://github.com/qualcomm/GenieX/issues/1454) describes tools
  missing from rendered prompts on another deployment. Treat it as a validation
  gate, not proof that this installation fails.

## Phase 1 change and validation record

Implementation changes:

- Removed the standalone `whisper/` demo and old `ears`, `mouth`, `brain`,
  `screen`, and `led` modules. Removed `eyes`, which only logged startup.
- Removed legacy console entry points and node-local Whisper/Piper/Porcupine,
  unused audio/ML, display, and in-process wake-word dependencies.
- Removed duplicated asset copies and unused Piper/Porcupine models. Kept
  `r2-sound-acknowledged.mp3` and `stop-listening.mp3` in the installed resource directory.
- Removed Ollama/Hailo Compose references, the Hailo shell target, and unused
  in-process wake-word install target. Retained openWakeWord and RViz services.
- Updated documentation and removed misleading fake-odometry/package claims,
  centroid-navigation advice, and outdated static-transform ownership.

Validation before cleanup: **49 passed, 1 deselected**, covering kinematics,
movement/navigation protections, semantic rooms, voice activity, syntax, and
robot-description geometry. Tests used temporary pytest/PyYAML packages in
`/tmp/robotics-phase1-test-deps`; no application packages were installed into host Python.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/robotics-phase1-test-deps:src/drive_controller:src/senses \
  python3 -m pytest -p no:cacheprovider -q \
  src/drive_controller/test src/senses/test \
  src/tank_description/test/test_robot_description.py -k 'not generated_urdf'
```

The deselected test needs `xacro` and `check_urdf`, which are absent here. Full
colcon builds, launch tests, MCU compilation, voice inference, browser UI checks,
and all physical tests are pending later phases. No robot or existing inference
services were started, stopped, or restarted during phase 1.

Final verification on 2026-10-03:

- **49 passed, 1 deselected** after cleanup, matching the pre-cleanup baseline.
  The description-toolchain test remains pending for the ROS build image.
- All **34 retained Python files** parse; all **5 ROS package manifests** parse.
- Every retained console entry point resolves to an existing module/function;
  local launch executables resolve to retained entry points or installed scripts.
- No retained Python imports target removed modules.
- Both active sound effects match the baseline byte-for-byte. Core drive, Nova
  voice/LED, joystick launch, full bringup, and senses launch also match the baseline.
  Camera capture/throttling remains; only its logging-only custom node was removed.
- `docker compose config --quiet` passes; the tools profile lists only
  `openwakeword` and `rviz`. No service was launched.
- Make targets were inspected with dry runs; no build or launch recipes executed.
- `git diff --check` passes. Internal Markdown file/image links were checked.
- Approximately 120 MiB of unused model copies were removed from the checkout;
  those files remain available in Git history.

The isolated test runner was pytest 9.1.1 with PyYAML 6.0.3, installed only under
`/tmp/robotics-phase1-test-deps`. That temporary directory is not needed by the
application or committed to Git; recreate test tooling in a disposable environment
after reboot if necessary. Containerized test setup is part of phases 2/3.

No remaining application dependency removal or node restructuring is included
in phase 1. Manifest completion, reproducible builds, generated description
cleanup, MCU support, and local inference remain in their numbered phases.

Suggested phase 1 commit message: `Preserve Pi baseline and clean obsolete robotics experiments`.

## Phase 2 change and validation record

Completed on 2026-10-03; subsequently reviewed/committed/pushed by the user at `4952a49`.

- Corrected all five manifests: direct ROS/system dependencies, valid build types,
  consistent maintainer/license metadata, and focused test dependencies. Removed
  invented PyPI rosdep keys; application PyPI libraries remain in `requirements.txt`.
- Python packages use `setuptools` installation metadata and optional pytest extras.
  ROS resources are installed explicitly; sound effects are no longer inadvertently
  copied into the Python module as well as package share. CMake resource packages
  retain their valid build type and avoid redundant package-manifest installation.
- `tank_description` generates the canonical Xacro into the build tree and installs
  its URDF. Removed the tracked generated copy, unused older `tank.urdf.xacro`, and
  empty `view_robot.launch.py`. Canonical geometry is unchanged.
- Split voice settings, device selection, Nova construction/prompt, and asynchronous
  session supervision into internal modules. Preserved the ROS adapter, audio/AEC,
  movement/vision/navigation tools, transcripts, and wake/stop sounds. Cleanup now
  also joins delayed debug probes and restores sleeping state after setup failures.
- Added deployment arguments for camera/audio devices, wake-word endpoint, voice
  YAML, drive YAML, and Foxglove port. Typed ROS parameters avoid interpreting paths
  or device names as YAML values. Included arguments appear in full bringup.
- Runtime localization/navigation files respect `ROS_HOME`. Saved-map lookup accepts
  `ROBOT_MAP_FILE` or a path relative to the launch working directory. Native Make
  paths are overridable and no longer write generated URDF into tracked source.
- Added lifecycle/device/config and launch tests; registered launch/description
  pytest suites with CMake. Added incremental Ruff lint/format checks for 15 files.
  Updated [package/configuration documentation](../src/README.md) and description
  validation instructions in the mapping guide.

Validation:

- Built all **five packages** in an isolated ARM64 Ubuntu Noble/ROS Jazzy container,
  with the repository mounted **read-only**, no hardware mounts, and no network
  during build/tests. Both regular and `--symlink-install` builds passed.
- **65 individual pytest checks passed** (colcon reports **67 results** because it
  also counts the two CTest suite wrappers), with zero failures/errors/skips.
  This includes existing kinematics, motion/navigation safeguards, semantic rooms,
  voice/audio tests, new lifecycle/config/device/launch checks, and Xacro/URDFdom.
- Description tests compare the CMake output with fresh Xacro and parse it with
  `check_urdf`. Installed robot description, voice YAML, and both sound effects
  were verified; installed sounds are byte-for-byte identical to source/baseline.
- `ros2 launch bringup all.launch.py --show-args` passes and exposes nested deployment
  arguments. This inspects configuration only; no robot processes were launched.
- `make lint` passes using temporary Ruff **0.15.1**. All **40 Python files** and
  **five manifests** parse; `git diff --check` passes. Make build/test/state-path
  recipes were inspected with dry runs.
- Drive/calibration code and YAML, joystick/deadman configuration, canonical Xacro,
  rooms and Nav2/SLAM configuration, audio processing/LED, movement and vision tools,
  and the robot-agent prompt were compared against phase 1 and remain unchanged.
  Semantic navigation changes are confined to its configurable log path.

The disposable validation image is `robotics-phase2-check` (local image
`b46e1a6e8e52`), built from official `ros:jazzy-ros-base` at digest
`sha256:066420e07f60aa18262f2479981def87ebcfcec42eefb0c0c57c4a46098348ca`.
It contains ROS launch/description/navigation/camera/test tools, not a complete
production voice installation or vendor LiDAR overlay. Build recipe, output and
logs are under `/tmp/robotics-phase2`; temporary Ruff is under
`/tmp/robotics-phase2-tools`. These are local verification artifacts, not project
runtime requirements. The image remains available for review. Check disk space
before phase 3 (about 2.9 GiB free after validation); do not prune unrelated images.

To repeat checks while that local image and build output exist:

```bash
docker run --rm --network none \
  -v "$PWD:/source:ro" -v /tmp/robotics-phase2:/results \
  robotics-phase2-check bash /results/validate.sh
make lint RUFF=/tmp/robotics-phase2-tools/bin/ruff
```

After reboot, `/tmp` may be gone; phase 3 will add the checked-in reproducible
container build/test workflow rather than depend on this temporary image.
No host ROS/application dependencies were installed. No ROS/robotics or existing
inference services were started, stopped, or restarted; no firmware was flashed.

Remaining gates: phase 3 must install/pin the full voice dependencies and vendor
code in containers and replace the transitional native workflow. Phase 4 supplies
local inference and the verified MCU/pin layout. Runtime inference, ROS streaming,
Foxglove browser checks and physical operation remain unverified. Phase 2 software
checks do not establish robot readiness.

Suggested phase 2 commit message: `Clean ROS packaging, generated description, and voice configuration`.

## Phase 3 checkpoint — committed at `ef9580a`

Phase 2 is committed/pushed at `4952a49`; the tree was clean at phase 3 start.
The user subsequently committed phase 3 at `ef9580a`. See [container operations](CONTAINERS.md) for
build, test, model setup, device configuration, and eventual foreground startup.

Implemented:

- Digest-pinned ARM64 Jazzy build/test/runtime and optional RViz stages, a
  93-distribution Python 3.12 hash lock, and `sllidar_ros2` source pinned to
  `34300099fadfc772965962dec837bf436706188f`. Both vendor and five project
  packages compile; the vendor emits upstream zero-size-array pedantic warnings.
- Opt-in Compose profiles for local voice, Nova, checks, model downloads and RViz.
  Inference APIs bind to loopback; Foxglove retains port 8765. Hardware mounts and
  Nova credentials are separate overrides. ROS runs nonroot with a read-only
  root filesystem and persistent state/maps outside its image.
- Container Make workflows replace native application dependency installation.
  Preparation preserves existing runtime files. Preflight checks resolved Compose
  paths, model readiness and runtime checksum, and refuses a competing FastRPC
  stack. No privileged containers or Docker socket mounts are required.
- Runtime launcher and Make preflight deliberately block robot startup until
  phase 4 provides MCU/local-voice adapters and final launch/readiness logic.
  There is no bypass flag. Image builds do not establish robot readiness.
- Original senses packages, acknowledgement sounds, maps, calibration and ROS
  interfaces remain preserved. Optional RViz now uses the ARM64 Jazzy image rather
  than the obsolete separate image and hardcoded Pi DDS peer configuration.

Validation:

- `make build` builds the ROS runtime and checks images. `make test` passes:
  **65 individual ROS pytest checks** (67 colcon results including two CTest
  wrappers) plus **four deployment tests**, totaling **69 individual tests**.
  Zero errors, failures or skips were reported.
- Isolated checks run without network, hardware, credentials or host source
  mounts. Real production imports, WebRTC audio processing, both MP3 decodes to a
  null sink, URDF validation, vendor executable discovery, launch argument
  inspection and `pip check` pass. No ROS nodes or audio devices are started.
- The actual runtime image passes nonroot/read-only import checks and rejects
  startup at the phase-4 gate before hardware access. Ruff lint/format passes for
  23 files; all 48 Python files and five manifests parse. Compose base and
  hardware/Nova configurations, operator recipe dry runs, shell syntax, local
  documentation links and `git diff --check` pass.
- `make prepare` copied retained maps and custom wake models into ignored runtime
  directories, verified byte-for-byte. No inference models were downloaded.
  The pinned openWakeWord image's CLI and custom-model naming were inspected.
- `make build-rviz` passes; the resulting ARM64 image exposes the installed
  `rviz2` executable, checked without launching a GUI or ROS node. GUI rendering
  and access from the Mac are not verified.

Limits and next phase:

- Existing `local-voice-*` containers remained running and untouched. No robot or
  inference services were started, stopped or restarted; no firmware was flashed,
  host software installed, permissions changed or unrelated storage pruned.
- GenieX's existing board runtime is a checksum-pinned, read-only host prerequisite.
  Model downloads are explicit setup tasks. Accelerator firmware, kernel drivers,
  Router service and device permissions remain host responsibilities.
- ROS dependency layers retain compiler/test tools to share the existing cache;
  the runtime image is not yet minimal. Digest/source/Python pins do not make
  changing distribution apt repositories a historical snapshot.
- Make defaults to the legacy Docker builder to reuse the phase-2 apt cache on
  this storage-constrained board. An initial Compose BuildKit attempt was canceled
  before duplicating that large layer. Docker's legacy builder is deprecated;
  use `DOCKER_BUILDKIT=1` on a host with adequate space, as documented.
- Approximately **1.8 GiB free** remained on the board after builds. Additional
  models need more space or explicit reuse of existing model directories; do not
  automatically prune unrelated images. Validation logs under
  `/tmp/robotics-phase3` are disposable; checked-in build/test workflows persist.
- Phase 4 must implement and verify local voice, MCU transport, safe motor/encoder
  firmware, board-specific build target/pins and wiring documentation. Phase 5
  covers Foxglove/network and software acceptance. Physical robot operation remains
  pending the user's wiring and supervised checks.

Suggested phase 3 commit message:
`Containerize ROS builds and add the VENTUNO Compose infrastructure`.

## Storage cleanup after phase 3

At the user's request, removed the disposable `.venv`, `.demo-venv` and Python
bytecode from `/home/arduino/dev/models`, preserving all demo source, templates,
requirements and documentation. Also removed the user's pip download/build cache.
The demo's `make setup` recreates `.demo-venv` when needed.

Removed obsolete image references `robotics-phase2-check:latest`,
`robotics-phase3-deps:latest` and superseded runtime/test images `0f595e4be644`
and `686d98447e18`. Docker retains shared ancestor layers/build cache, so its
reported total image storage remained 13.58 GB; these removals did not reclaim
the images' nominal sizes. Current ROS/checks/RViz images, pinned wake image,
Arduino images, models, volumes and existing voice services were retained.
The historical phase-2 image instructions above no longer apply locally; use
the checked-in `make build` / `make test` workflow.

Free filesystem space increased from approximately 1.8 GiB to **11 GiB** (81%
used). The three existing local-voice services remained healthy. No service
was stopped or restarted, and no broad Docker prune was run.

## Phase 4 software checkpoint — reviewable, deployment gates remain

Started from clean `main` at `1df466d` after the user's explicit request. Phase 3
is committed at `ef9580a` and storage cleanup at `1df466d`; phase 4 remains
uncommitted. Do not begin phase 5 until requested. These software results do not
establish that the robot or complete local voice agent works on the chassis.

Implemented:

- Replaced Pi GPIO calls in the drive node with real Router and hardware-free
  simulator adapters. Preserved command mixing, frames, odometry equations,
  diagnostics fields, calibration parameters and passive calibration tools.
  Real odometry never falls back to commanded/inferred motion on missing encoders.
- Added strict protocol/status validation, signed modular counters, discontinuity
  limits, finite duty checks and fault latching. Router connection, sends and
  replies are bounded; the adapter disables automatic reconnection. Restoring
  communications cannot replay old motor commands.
- STM32 sketch owns four PWM signals, controlled driver enables, full-cycle
  quadrature counters and LED PWM. An independent priority-0 Zephyr watchdog
  checks 250 ms command deadlines every 5 ms. Boot/session/sequence/deadline
  checks reject stale commands; stop advances the sequence so queued old drive
  commands cannot undo it. LED output has a separate one-second expiry.
- Local voice uses persistent Whisper ASR, bounded callback audio, streamed
  GenieX text and sentence Piper playback. Microphone capture closes before
  generation/playback; transcripts and joystick session control are retained.
  Errors/timeouts/cancellation join tasks and close streams. Wake/stop sounds now
  finish on the selected output device before the next audio owner starts.
- LED feedback is coalesced in a separate worker; audio callbacks do not block on
  RPC. Local VLM camera client is implemented, and stale frames are rejected.
  Nova remains selectable with the existing cloud tools and audio processing.
- Voice motion refreshes the command lease during bounded moves. Session
  cancellation sends zero and invalidates old tool generations, preventing late
  worker calls from starting motion in a later session.
- Launcher forwards typed/configured backend and deployment arguments, holds a
  shared exclusive state-file lock through foreground ROS execution, and checks
  MCU status before starting ROS. Both Compose variants share that lock.
  Added voice state and wheel diagnostics to the Foxglove whitelist.
- [Wiring guide](VENTUNO_WIRING.md) documents exact MCU header/port assignments,
  orientation, enables, power/logic boundaries, firmware setup and staged checks.
  Pins are source-verified against the official PDF and core 1.0.0 PWM map;
  conflicting D10 and D20/D21 claims are avoided. Driver/encoder electrical specs
  remain pending: the user does not remember the exact modules.
- Vendored Arduino's actual Router client/logger from the digest-pinned Python
  image with unchanged SPDX headers, file hashes, MPL license and provenance.
  Robot-specific transport policy is in the adapter, not in those copies. Added
  hash-pinned ARM64 `msgpack==1.1.2`; existing Python pins are unchanged.

Validation:

- Official Arduino package index lists core **1.0.0** with VENTUNO Q. Installed it
  into `/tmp/robotics-phase4`, not the host toolchain. Correct target
  `arduino:zephyr:ventunoq` compiles with pinned Router/RPC dependencies:
  **107,012 bytes program storage; 45,516 bytes global data**. No upload occurred.
  The board's normal CLI still lists only UNO Q, confirming it was not upgraded.
- `make build DOCKER_BUILDKIT=1 ROS_BUILD_ARGS='--build-arg ROS_DEPENDENCIES_IMAGE=robotics-dependencies:phase3'`
  and `make test` pass. **89 individual ROS pytest checks** (91 colcon results
  including two CTest wrappers) plus **five deployment/native firmware checks**
  total **94 individual tests**, with zero errors, failures or skips.
- Native C++ tests compile the actual sketch with fake GPIO/time APIs and execute
  lease expiry, sequence/owner/reset rejection, stop ordering, zero/disable
  outputs, full-cycle quadrature, bounce, LED expiry and clock wraparound. This
  does not test Zephyr scheduling, interrupt throughput or electrical behavior.
- Real vendored Router client tested over a fake Unix socket with fragmented
  replies and bounded missing-socket failure. Local ASR handshake/protocol,
  stream backpressure, cancellation, playback failure, PCM validation, microphone
  overflow and motion lease/session cancellation pass with harmless mocks.
- Production imports, real local Strands agent construction and actual movement
  tool schemas, WebRTC construction, MP3 decode, URDF/vendor/launch inspection,
  and `pip check` pass. Checks image has no network, hardware or credentials.
- Actual runtime passes UID-1000/read-only checks, installed MPL license discovery
  and prompt failure on missing Router. Both Compose configurations validate.
  Ruff lint/format passes for **33 files**; **57 Python files** and five manifests
  parse; shell syntax and `git diff --check` pass.

Observed gates:

- A harmless structured-tool request to the **existing** GenieX service/model
  (`qualcomm/Qwen3-VL-4B-Instruct`, prototype port 18181) returned plain text `7`
  and **no API `tool_calls`**. Local robot tools default disabled. Enabling
  `local_tools_enabled` still requires a fresh harmless runtime API probe before
  attaching motion/map/vision tools. No prose/JSON text is executed as a tool call.
  Existing Nova tools remain available when that backend is selected.
- The additional live fixture attempt was initially rejected by automatic approval
  review for missing specific payload/destination authorization. The user then
  explicitly approved the recorded fixture and three existing loopback endpoints.
  [check-local-voice.py](../tools/check-local-voice.py) subsequently **passed**:
  `/home/arduino/dev/voice/results/question.wav` -> persistent ASR at 8085 returned
  a 17-character transcript; a fixed arithmetic prompt -> streamed GenieX at
  18181 returned 21 characters; one sentence -> Piper at 8086 returned **65,024
  valid PCM bytes**. ASR was closed once at test end. No microphone, speaker or
  robot tools were opened, and no service was restarted. This validates the
  existing prototype endpoints/model fixtures, not physical audio, wake detection,
  or the new Compose ports 18085/18086/28181 running together on the robot.
- Core 1.0.0 compilation does not establish compatibility with this board's
  installed MCU base firmware/Router or a supported upload procedure. Resolve
  firmware provisioning and reboot persistence before launch; no UNO image may
  be flashed. Pins, logic thresholds, power, watchdog stopping latency, encoder
  direction/resolution and calibration require user-operated physical checks.
- Mac/Foxglove rendering, Xbox control, actual audio devices, camera vision,
  navigation and full integration remain phase-5/physical acceptance work.
  SSO token refresh/read-only credential-cache behavior also remains unverified.

Operational record:

- Existing three `local-voice-*` services remain healthy and untouched. No robot
  launch, inference service start/stop/restart, MCU upload, host dependency install,
  permission change or board-service change was performed. The harmless GenieX
  tool probe and explicitly approved live fixture used existing inference services.
- Retained `robotics-dependencies:phase3` at image ancestor `84fd9f6c4e2b` for local
  cache reuse. Legacy builds whose ancestor references were removed tried to
  recreate the apt layer; those specific builds were canceled. Compose's BuildKit
  client reuses this layer. Standalone BuildKit needs a missing buildx plugin;
  no plugin was installed. The default Dockerfile remains a fresh build from the
  pinned official ROS base, with an optional explicit dependency-image override.
- About **7.3 GiB free** remained; the disposable isolated Arduino compile tools
  account for about **2.2 GiB** under `/tmp/robotics-phase4`. Logs and artifacts
  there are disposable; pinned source/build/test instructions are checked in.
  No unrelated images, models, services or storage were pruned during phase 4.

Suggested commit message:
`Add local voice and safe VENTUNO MCU integration with wiring guidance`.

### Phase 4 review follow-up: conversational bench

User requested a hardware-free conversational launch and single-word build targets.
`make build` now selects the existing pinned dependency cache automatically
when present. `make launch-bench` reuses the running voice demo endpoints, starts only
ROS/wake services, exposes audio but no Router socket, and forces simulated drive with
camera/LiDAR/joystick/mapping/navigation/vision disabled. Shared startup locking remains.
Bench configuration and inference liveness preflight passed. No robot processes or
external demo services were started/stopped by the agent. User live audio/Foxglove/latency
acceptance remains pending. Phase 4 remains uncommitted and phase 5 has not started.

Bench build follow-up: the first BuildKit repeat export encountered a missing parent
snapshot; the legacy builder also stalled preparing layers and was interrupted.
The Dockerfile now starts directly from the selected dependency image and skips apt/venv
setup when that validated cache exists, avoiding unused dependency-stage builds.
BuildKit remains the default. Targeted bench launcher tests (2) and changed-file Ruff
checks passed; final rebuilt-image/full-suite results are recorded below.

Final bench checkpoint: plain `make build` succeeded, including a repeat cached build
with the final runtime sources. `make test` passed all 91 colcon results and six
additional deployment/native-firmware checks; `make lint` passed all 33 files.
Base/hardware/Nova/bench Compose configuration, bench endpoint/device preflight, and
`git diff --check` passed. Logs: `/tmp/robotics-phase4/bench-build-checkpoint.log`,
`bench-test.log`, and `bench-lint.log`. No ROS/wake services were launched, no MCU was
flashed, and the existing ASR/TTS/GenieX demo containers remain running.

Bench startup correction: user launch revealed `no such service: openwakeword` because
wake-word was absent from the bench profile. Added bench to its profiles and changed
bench preflight to resolve the actual bench profile rather than all profiles. Verified
that the resolved service set is exactly `ros-bench` plus `openwakeword`, every dependency
exists, and bench preflight passes. No image rebuild is needed for this host Compose/
preflight correction. User must retry `make launch-bench`; agent launched nothing.

Bench tmpfs correction: unquoted comma-containing strings in YAML flow lists split
`size=256m` / `size=64m` into separate mount entries. Quoted both ROS and inference
tmpfs strings; verified every resolved tmpfs path is absolute, the options remain
in their mount strings, all Compose configurations pass, and bench preflight passes.
Preflight now detects this malformed-mount case. No images or robot processes changed;
user can retry `make launch-bench` without rebuilding.

Bench ROS argument correction: user launch failed on empty
`audio_output_device_name:=`. Launcher now omits empty optional environment-derived
arguments so launch-file defaults apply. Regression checks use the actual installed
ROS parser (including a named output containing spaces), not just string assertions.
All five targeted launch tests pass; the exact bench command loads using `--show-args`
without executing nodes. Plain `make build`, full `make test` (91 colcon results plus
seven deployment/native checks), and `make lint` pass. Bench preflight and sound-device
enumeration under the service's UID/device mounts pass: Brio 100 input and board output
are visible. Running services are the healthy external ASR/TTS/GenieX demo and healthy
project wake-word service; no Foxglove listener or competing running robot found.
Stopped historical Arduino containers and the created legacy-build container do not
occupy accelerator/ports. No services were stopped/restarted and no ROS nodes launched.
User must retry `make launch-bench`; actual node startup and live conversation remain
unverified under the repository's user-launch operating rule. Updated runtime image is
already built, so this retry requires no user build. Logs under `/tmp/robotics-phase4/`:
`bench-launch-introspection.log`, `bench-audio-devices.log`, `bench-empty-args-build.log`,
`bench-empty-args-test.log`, `bench-empty-args-lint.log`.

Live bench voice diagnosis: user verified wake detection but no reply. Logs show two
ASR sessions accepting audio/speech onset yet emitting no final transcript before client
shutdown. A close-request ReadTimeout masked the preceding ASR failure. The approved
question.wav fixture still passes ASR/GenieX/Piper, narrowing the issue to live capture/
endpointing, not a general inference outage. The RMS-based client cutoff could stop
capture after startup noise plus a 600ms quiet gap before the question. Replaced that
cutoff with continuous live frames until native ASR final transcript (bounded capture
and padding), preserve primary failures during close timeout, and added explicit
listening/transcription/generation/TTS stage logs. New fixture check with updated code
passes (17 transcript chars, 21 reply chars, 65024 PCM bytes). This does not prove the
user's live microphone problem resolved; a live retry remains required.

At user request bench now disables drive controller, joint state publisher, laser TF,
robot health monitor and room markers instead of running simulated IO. Full robot
launch retains these by default. Bench still publishes robot description and Foxglove/
voice topics. Voice Ctrl-C cleanup now uses try_shutdown to avoid double-shutdown spam.
Added regression cases for startup noise/quiet gap followed by actual speech and cleanup
failure preserving the original error. No robot services were launched or restarted.

Final voice/bench checkpoint: images rebuilt; 93 colcon results and seven deployment/
firmware checks pass; lint/format (33 files), bench preflight, and diff checks pass.
The updated image is ready for user `make launch-bench`; no user rebuild required.

Bench cold-start/USB audio follow-up (2026-10-04): the live Japan question was
transcribed at 01:48:04 UTC, with TTS beginning at 01:48:30 and playback ending
at 01:48:33. GenieX initialized its model during that request; warm retries
reached TTS in 0.44 seconds. Uptime indicated a reboot around 22:00 UTC on Oct 3;
boot journal calendar dates are inconsistent. A later turn had microphone overflow.

Bench now loads ASR, performs bounded LLM inference and TTS synthesis before ROS
starts, under the existing launch lock. The retained ASR session is handed to the
first conversation because explicit session close unloads the vendor ASR engine.
Unused warm sessions are closed on voice-node shutdown. Failures block ROS startup.
Bench selects the attached `UACDemoV1.0` USB speaker by default, with `.env` override.
Device capability checks showed it rejects 22.05 kHz but accepts 48 kHz mono;
reply PCM is resampled with streaming state and sound effects decode at its native
rate. This fixes both the board-default routing and the USB format mismatch.

Live readiness requests and retained-ASR WebSocket handshake passed against the
existing demo endpoints in 1.1 seconds when warm, without opening audio devices.
Regression tests cover retained sessions, warm-up failures and split-sample USB
resampling. Build and production imports pass; 95 colcon results and 11 additional
checks pass, with lint/format passing for 35 files. Final build/check logs are `/tmp/robotics-bench-warm-build.log` and
`/tmp/robotics-bench-warm-test.log`. Physical speaker output remains awaiting user
relaunch/listening verification; the agent has not launched, stopped or restarted
ROS or inference services. Phase 4 remains uncommitted, awaiting review; phase 5
has not begun.

Acknowledgement readiness follow-up (2026-10-04): user confirms replies are now
audible, but reports missing the beginning of a question after the wake sound.
Live logs showed wake detection at 02:34:49.67 and listening at 02:34:52.76 UTC.
Local acknowledgement now runs only after agent/ASR setup, WebSocket handshake
and microphone open. Microphone callbacks discard acknowledgement audio, then
accept question frames immediately when the sound finishes; the legacy post-ack
delay is bypassed for local voice. Playback is joined before cancellation returns
audio to wake detection. Nova activation ordering remains unchanged.
Regression coverage checks microphone-before-ack ordering, acknowledgement echo
discard, immediate question delivery and capture cleanup on cancellation.
Final images rebuilt; 97 colcon results and 11 additional checks pass, with
lint/format passing for all 35 files. User confirms USB speaker replies are audible.
Build/check logs: `/tmp/robotics-bench-ready-build.log` and
`/tmp/robotics-bench-ready-test.log`. User relaunch and live timing verification
remain pending; no robotics processes were started, stopped or restarted.
Phase 4 remains uncommitted and awaiting review.

Voice preference/reply logging follow-up (2026-10-04): user confirms the new
acknowledgement timing is better. Local assistant replies now log once in full
when generation finishes (`Local assistant reply:`), alongside existing ASR input
logs and streamed Foxglove transcripts. This indicates generated text, not proof
of completed audible playback.

The live TTS models catalog at demo port 8086 and installed accelerated Piper
`config.json` both expose only English voice `default` (neutral); there is no
British female option on this model. No voice name was invented or vendor model
metadata altered. The requested accent would require a different voice model/TTS
implementation and remains unimplemented. Strands still receives Whisper text
and uses its OpenAI-compatible adapter to the local GenieX Qwen3-VL-4B model;
sentence output goes to local accelerated Piper, then USB playback.
Build/check logs: `/tmp/robotics-bench-reply-build.log` and
`/tmp/robotics-bench-reply-test.log`. Final images rebuilt; 97 colcon results and
11 additional checks pass, with lint/format passing for 35 files. User relaunch
is needed to see the new reply logs. No runtime process was relaunched by the agent.

## Skills and agents reconciliation — 2026-10-04

At the user-requested pause, inspected the authoritative board checkout: clean
`main` at `c6e0e1a`, two commits beyond the local `origin/main`. Current checkpoint
wording now reflects that commit. Earlier entries saying phase 4 was uncommitted
are historical observations, superseded by this reconciliation; their recorded
test counts and evidence have not been rewritten as new verification.

Added nine project-scoped `robotics-*` skills under `.agents/skills/` and two
custom agents, `robotics-developer` and `robotics-debugger`, under `.codex/agents/`.
Root `AGENTS.md` retains operator launch/commit control and adds authoritative
SSH execution, package/configuration conventions, skill routing and delegation
boundaries. New/edited configuration items require an immediately preceding
comment; this instruction work does not retrofit existing application settings.

These are instruction-only changes. No application code, images, running services,
firmware, hardware state, commits, tags, branches or pushes were changed. Migration
phase 5 remains unstarted. Pending firmware/wiring/structured-tool/physical gates
remain pending. Validation results for these definitions are recorded below after
structural and discovery checks.

Validation: all nine skills passed the bundled skill-creator quick validator;
all relative Markdown links resolve. Both agent TOML files parse with matching
name/filename and required fields; neither pins a model or reasoning effort.
The debugger explicitly selects read-only mode. Codex CLI 0.160.0
`debug prompt-input` confirms all nine skills in the robot session catalog.
Agent definitions follow the documented project-scoped format; no agent session
was spawned or model task run during validation. `git diff --check` passes.
Application builds/tests were not rerun because no application behavior changed.
Instruction files are left uncommitted for the user.

## Phase 4 completion — 2026-10-04

The user authorized continuing through phase 4 with nothing connected to the MCU,
including selecting and documenting encoder/light pins. Work remained on `main`.
The instruction changes above were found committed at `564134a`; their earlier
uncommitted status is historical. This follow-up is implementation complete and
awaiting review, with no agent-created commit or push.

### MCU provisioning and assignments

Queried the board (`arduino,monza`), live CLI, Router, and downloaded pinned core.
Host App CLI/daemon remains 0.12.1 and the host default Zephyr core remains 0.90.0.
The isolated build uses Zephyr 1.0.0's VENTUNO STM32H5F5 variant and pinned libraries.
Firmware compiles to 107012 program bytes and 45516 global-data bytes. Immediate
startup (`wait_linux_boot=no`) initializes outputs LOW before waiting for Router.

Selected left encoder A/B D0/D1, right encoder A/B D2/D4, and common external LED
brightness D11. Encoder inputs have distinct EXTI lines; D11 is supported PWM in
the actual core. Motor PWM/enables and STM32/header mappings are documented in
[VENTUNO_WIRING.md](VENTUNO_WIRING.md). Electrical compatibility and physical
signal behavior remain pending; no wiring was connected or motor command sent.

`tools/build-firmware.sh` records resolved vendor properties and source/artifact
hashes. `tools/provision-firmware.py` defaults to dry-run, rejects stale artifacts,
wrong board/variant/boot mode, active ROS launch profiles or a default Arduino App,
and requires an explicit disconnected-hardware upload flag. It uses the vendor's
matching loader/sketch recipe and the launch lock. Its post-upload check only reads
`robot_state`; `tools/check-mcu.py` also supports bounded read-only status checks.
No host package, permission, Router service or inference service was changed.

Provisioning succeeded using the release's flash recipe (sketch address
0x08100000, derived from properties rather than a hand-written flash command).
OpenOCD emitted adapter/target-event warnings but exited successfully; actual
Router snapshots confirm the sketch runs. Initial boot ID was 35212196. An
independent MCU-only reset changed it to 1890610566; both snapshots reported
protocol 1, session 0, zero encoder counts, outputs disabled and no fault.
No App/Linux boot trigger was required. Full Linux reboot/power-cycle acceptance
is pending phase 5. No ROS launch or inference process was restarted.

Evidence: `/tmp/robotics-phase4-firmware-upload.log`,
`/tmp/robotics-phase4-mcu-reset.log`,
`/tmp/robotics-phase4-mcu-after-reset.log`, and
`/tmp/robotics-phase4-mcu-status.log`.

### Local structured-tool compatibility

The unchanged GenieX v0.7.0 / QAIRT 2.45 / Qwen3-VL-4B endpoint still answered the
native tool schema probe with prose. Rendering Qwen's published tool instructions
into the system prompt produced actual OpenAI API `tool_calls`. The new
`geniex_model.py` adapter applies those instructions consistently to the startup
capability probe and Strands model requests, preserving schemas and conversation
history. It does not treat prose/XML/JSON responses as executable tool calls.
`local_tool_prompt_mode` is startup-only, defaults to `qwen3`, and also supports
`native`; incompatible model/mode combinations fail explicitly.

`tools/check-local-tools.py` passed the real API capability gate and a streamed
Strands tool/result round trip with the harmless `migration_probe(7)` fixture.
The fixture executed exactly once and the final response included its result.
It imports no robot tools or Router and sends no hardware commands. Runtime
`local_tools_enabled` remains false until wiring acceptance; opting in still
requires a fresh capability probe. Evidence:
`/tmp/robotics-phase4-tool-probe.log` and
`/tmp/robotics-phase4-local-tools.log`.

### Validation and handoff

`make build` and `make test` passed: all five packages, 97 colcon test results,
17 additional deployment/firmware/formatting checks, production-import smoke,
and lint/format for 41 files. The final added native/Qwen prose-rejection
parameterization was separately tested against current source: all 15 local
backend tests pass. Test coverage includes immutable request rendering, preserved
tool-result history, stale/changed firmware rejection and board/boot-mode guards.
Firmware compilation, live safe MCU status and live harmless Strands execution
provide separate deployment evidence. Logs:
`/tmp/robotics-phase4-final-build.log` and
`/tmp/robotics-phase4-final-test.log`. `git diff --check` passes.

Phase 4 is complete at the software and unwired-MCU provisioning level. Phase 5
has not started. Physical encoder counts, motor direction/stop behavior under load,
LED output, electrical compatibility, full power-cycle startup, chassis integration
and navigation acceptance remain pending. Suggested user commit message:
`Complete VENTUNO firmware provisioning and local tool compatibility`.
