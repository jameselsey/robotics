# VENTUNO migration checkpoint

The Raspberry Pi application has been migrated to containerized ROS 2 and local
AI on Arduino VENTUNO Q, with hardware IO on STM32. **Phase 5 software/handoff is committed. Bench D11 feedback passed. Left drive and encoder bench observations are recorded below. Full acceptance remains pending.**
For everyday use, start at the [documentation index](README.md).

## Review and commit state

- Work is on `main`. Phase 4 is committed at `6fc55b9` (`phase 4 migration, firmware added`).
- The user authorized phase 5 on 2026-10-04. The tree was clean at its start.
- Phase-5 documentation, CI and integration checks are committed at `ab658c6`.
- The header/jumper diagrams and manual firmware Make targets were added in the manual workflow follow-up.
- The user owns commits, tags and pushes; no agent commit, branch, tag or push was made.
- Physical deployment remains incomplete until [acceptance](ACCEPTANCE.md) is observed.

| Phase | Implementation state | Evidence / commit |
| --- | --- | --- |
| 1. Preserve and clean | Committed | `d4931db`; immutable Pi baseline preserved |
| 2. ROS packaging | Committed | `4952a49`; five packages build |
| 3. Compose infrastructure | Committed | `ef9580a`; isolated runtime/build boundaries and pinned dependencies |
| 4. Local voice and MCU | Committed | `c6e0e1a`, `6fc55b9`; bench voice confirmed, firmware reset check and live Strands fixture pass |
| 5. Integration, CI and handoff | Software/handoff committed at `ab658c6` | 99 package results + 21 additional checks pass; physical stages and first hosted CI run pending |

## Agreed architecture and operating rules

- All robot ROS nodes run in one ARM64 Jazzy/Noble container. AI services run separately.
- Local Whisper → Strands/GenieX Qwen3-VL-4B → CPU Piper is the voice path.
  Local voice is half-duplex without barge-in.
- STM32 owns PWM, encoder counts and LED output through Arduino Router RPC.
  Linux retains command mixing, measured odometry and navigation.
- Host responsibilities are device/kernel access, Docker, Router and accelerator runtime interfaces.
  Application dependencies stay in containers or disposable builds.
- Preserve topics/actions, TF frames, calibration, maps, navigation safeguards and Foxglove.
- Robot/inference launch remains operator-controlled. Never start, stop or restart these
  processes as incidental agent testing. Firmware flashing and live motion/calibration need an assigned task.
- Keep the shared launch lock, command watchdogs, reset/reconnect no-replay behavior and
  fail-closed local tool gate. Do not fabricate encoder motion in simulation.
- Use `main`, one numbered phase at a time; stop for review at checkpoints. Update this
  record before pausing. Distinguish implementation, commit, fixture and physical evidence.
- The D11 LED circuit has been tested separately from the chassis. Do not reuse Pi BCM pins or UNO firmware targets.
  Do not change host services/permissions or prune unrelated packages/storage.

See [architecture](ARCHITECTURE.md), [package ownership](../src/README.md) and
[container details](CONTAINERS.md) for the current implementation.

## Board and phase-4 evidence

Queried device tree: `arduino,monza` / QCS8300. The board has App CLI/daemon 0.12.1;
its host default Zephyr core is still 0.90.0. Firmware uses isolated, pinned
Zephyr 1.0.0 with the actual VENTUNO STM32H5F5 variant; host tooling was not upgraded.

| Check | Result |
| --- | --- |
| Firmware compile | 107012 program bytes, 45516 global-data bytes |
| Provisioning | Vendor matching loader/sketch recipe; source/artifact hashes verified |
| MCU-only reset | Boot ID changed from 35212196 to 1890610566; outputs disabled, session/counts zero, no fault |
| Boot behavior | `wait_linux_boot=no`; outputs LOW before Router; no App boot trigger needed |
| Pin selection | [Canonical signal table](VENTUNO_WIRING.md#orientation-and-assignments) |
| Voice bench | User confirms audible USB replies and improved acknowledgement timing |
| Local structured tools | Native schemas failed; Qwen prompt adapter passed actual API `tool_calls` and streamed Strands tool/result fixture |

[Wiring](VENTUNO_WIRING.md) owns the full pin/electrical table. Provisioning guards
reject wrong/stale artifacts, active ROS profiles and a default Arduino App.
OpenOCD emitted warnings but exited successfully; read-only Router checks establish
that the sketch runs. Full Linux reboot/power cycle and loaded hardware remain pending.

Bench warms all three dependent models before ROS and retains ASR for the first
turn. Full robot currently waits for API health only; cold-start latency there
remains an acceptance item. `local_tools_enabled` stays false until physical
acceptance; every enabled local session also needs a real capability probe.
The British English Piper model from the Pi baseline runs on the CPU. The
operator confirmed that it pronounces contractions correctly in a bench trial.

Phase-4 logs under `/tmp/robotics-phase4-*` are disposable evidence, not prerequisites.
Historical fixture ASR/LLM/TTS and harmless tool probes used existing prototype
services; no competing inference stack was launched. No physical motor command
was sent during migration validation.

## Phase 5 scope and remaining acceptance

Software handoff includes clean Compose/build/package checks, native ARM64 CI,
launch readiness/selection, topic/TF contracts, persistence, cancellation,
watchdogs and no-replay fixtures. Hosted CI must not connect to or deploy the robot.
Current guides separate installation, architecture, voice, wiring, operation and
physical acceptance. Obsolete native-Pi setup redirects and maintenance audit
were removed from current docs; their originals remain at the baseline.

The user performs the ordered [physical checklist](ACCEPTANCE.md): USB/Foxglove,
electrical/LED/hand-turned encoders, wheels-raised motors/watchdogs, power cycle,
calibration/manual driving, mapping/localization/Nav2, then voice tools.
Record date, observer, measurements and failures there. Pending items also include
fresh-board accelerator provisioning and live camera Q&A.
Do not equate hosted/local tests with physical acceptance.

## Pi baseline and historical record

The original Pi revision is
[`8100627c087d5cc25e0c40bdf27b5d8a42e131bf`](https://github.com/jameselsey/robotics/tree/8100627c087d5cc25e0c40bdf27b5d8a42e131bf).
The local `pi5-final` tag was previously verified at that revision; remote publication
has not been confirmed. Tags/pushes belong to the user.

The detailed migration work log through phase 4 is preserved in
[the committed record](https://github.com/jameselsey/robotics/blob/6fc55b9/docs/VENTUNO_MIGRATION.md).
Its earlier pending/uncommitted statements are historical. This concise checkpoint
and the focused guides replace that running log as current operational guidance.

## Phase 5 validation — 2026-10-04

Final `make build` and `make test` passed on the ARM64 board: five packages,
99 colcon test results, 21 additional checks and lint/format for 43 files.
New integration checks exercise the real MCU protocol parser at the launch gate
(idle accepted; active/faulted/wrong-protocol rejected, with only `robot_state` read),
Foxglove public topic exposure and bench suppression of robot IO. Existing fixtures
cover cancellation, warmup failure/session retention, USB resampling, MCU command
expiry/reset/discontinuity/reconnect and native watchdog behavior. No ROS nodes
were launched as part of these checks.

`make config` and bench preflight passed. Documentation links/heading anchors and
CI YAML structure passed. The hosted workflow uses the pinned base without this
board's dependency-cache override; that first hosted/fresh build remains unrun.
Local builds reused the validated board dependency cache. Read-only MCU status
reported boot 1890610566, session 0, counts 0, outputs disabled and no fault.
No firmware flash, reset, host package/service/permission change or robot/inference
launch/stop/restart occurred in phase 5.

Logs: `/tmp/robotics-phase5-final-build.log`,
`/tmp/robotics-phase5-final-test.log`, `/tmp/robotics-phase5-config.log`,
`/tmp/robotics-phase5-bench-preflight.log`, `/tmp/robotics-phase5-mcu-status.log`.
These are disposable local logs; the committed checks and acceptance record are
the durable handoff. `git diff --check` passes.

The README now routes readers to focused guides, with Mermaid voice/motion/system
diagrams and tables for modes, settings and evidence. Stale builder defaults,
firmware/voice status, Pi hostname and map/container paths were corrected. The
long historical migration narrative was replaced by this checkpoint and a link
to its phase-4 revision; obsolete Pi environment/vendor/audit pages were removed
from current docs while their originals remain at the immutable baseline.

## Manual workflow and wiring follow-up — 2026-11-09

The authoritative VENTUNO checkout already contains the ROS adapter and STM32
sketch. The README now shows the shield/40-pin locator and jumper diagram
against the firmware pin assignments. The wiring guide records the future
JST shield scope and the electrical decisions that still depend on the modules.

- `make config` and `make test` passed on the board. The isolated checks reported
  99 package tests and 21 additional tests with no failures.
- `make firmware-build` compiled the committed sketch with pinned Zephyr 1.0.0.
  `make firmware-check` verified source/artifact hashes and resolved the vendor
  upload recipe. The upload target refused to proceed with the disconnect
  confirmation unset.
- After the operator powered the board on, the existing Router answered
  `robot_state` with protocol 1, boot ID 1147930396, session 0, zero counts,
  outputs disabled and no fault. This confirms the firmware was present and
  reachable in this boot. The staged electrical and chassis acceptance still
  needs the operator's measurements.
- Documentation links and SVG structure passed. Neither firmware flashing nor
  robot or inference service changes were needed for these checks.

**Next step:** user review/commit, then the staged physical acceptance checklist.
Do not mark full migration/deployment physically complete until its results are
observed and recorded. Suggested commit: `Add VENTUNO integration checks, CI and reader guides`.

## Local voice follow-up — 2026-11-15

The operator kept STM32 and chassis acceptance parked and reviewed the CPU Piper
preview on the USB speaker. The British English voice handled contractions
during the spoken trial. The local API fixture reproduced the previous short-word
pronunciation fault and verified the CPU voice with a transcript round trip.

The local-model update is on `main` awaiting review and commit. The camera fixture
sent one real Brio JPEG directly to the board's GenieX endpoint. A separate
streamed Strands request called a harmless fixture tool and returned its result.
The operator confirmed spoken camera questions work after making the Brio part
of `make launch-bench`. Robot-tool and physical chassis acceptance remain pending.

The integrated ARM64 ROS and CPU Piper images built. Compose modes, camera
preflight, 58 senses tests, 21 deployment/native firmware fixtures, and source
lint passed. The combined suite initially hit two test-stub import failures;
the corrected tests passed against the built image with the final tests mounted
read-only. The board ran out of space during the build, then recovered 1.9 GiB
of available storage after cleanup. A final combined build and test run is
still pending. The operator confirmed bench voice and camera responses.

## D11 bench feedback follow-up

The Mac checkout at afbec1b and board at 939ae34 diverged after 5ca38e3.
The standalone LED demo was pushed separately (2ea70f3). The original patch
was unavailable. The replacement bench implementation is committed on the
review branch and awaits review and merge.
With headers disconnected and motors unpowered the operator authorized replacing
the reported demo. Router initially lacked robot_state. After make firmware-check
and make firmware-upload DISCONNECTED_HARDWARE=1, OpenOCD reported an adapter
speed/reset warning but protocol 1 passed twice on the same boot with no session,
fault or enabled output. This supersedes the previous firmware status.
Camera bench uses an isolated brightness relay and read-only voice module mount.
make config, bench-camera preflight, incremental Ruff and 41 isolated container
tests passed. The operator ran make launch-bench and reported that D11 followed
voice playback successfully on the first physical test. Motor acceptance remains
pending. Normal build and bench launch leave STM32 firmware unchanged.

## Drive commissioning follow-up

Initial implementation on the board, based on the unmerged D11 branch
at 55a53e7. The operator reports the left driver and encoder attached, tracks
removed and LiDAR absent. No electrical acceptance inferred. The new
`make launch-drive` uses existing bench voice services and camera with MCU
wheels, joystick, odometry and direct LED feedback. Voice motion tools,
LiDAR, mapping and navigation are disabled. Both drive channels are live.
Drive mounts the launcher and senses launch file read-only for the existing
Jazzy image. No firmware change or rebuild required on this board.

Compose validation, drive preflight, installed ROS argument inspection, 44
isolated tests and incremental Ruff passed. Read-only protocol check showed
idle outputs, zero counts and no fault. No robot or inference launch, motor
command or firmware upload performed. Operator voice, encoder direction,
controller mapping and wheels-raised motor/watchdog checks remain pending.

### Drive RPC encoding correction

The operator launched drive and confirmed controller pairing. After relaunch,
ROS opened the controller and published joystick samples. The first drive
request latched a type fault on argument index 2 (sequence). The operator
stopped drive. An isolated copy of the installed Router with a pseudo-terminal
converted positive fixints 1 and 127 to signed int8. The firmware decoder
requires unsigned counters. The Linux adapter now sends explicit MessagePack
uint32 fields for begin, drive and stop. No firmware or watchdog changes.

A read-only drive overlay mount loads the adapter without a
rebuild. Other image-based launches require rebuilding to include the fix.
The isolated Router preserved uint32 for all seven fixture calls including
sequence 1 and a wrapped deadline. 53 isolated checks, Ruff, make config
and drive preflight passed. No live motion commands or relaunch by the agent.
Operator retest with motor power disconnected and physical acceptance pending.

### Idle drive session follow-up

After operator launch the controller published neutral input and MCU status
showed an active session. Later the unchanged boot ID, clear fault and zero
session were consistent with lease expiry. The exact live trigger is unknown.
Simulation reproduced session loss after a zero-duty drive. The
Linux backend now uses an acknowledged stop when both duties are zero.
Nonzero commands retain the 250 ms watchdog. Rejected stops latch a fault.
58 isolated tests, incremental Ruff, Compose config, drive preflight and an
isolated Router pseudo-terminal begin/one-wheel/stop sequence passed. No
firmware changes or live commands. Operator idle retest pending. Motor and
encoder supplies share a switch. Isolate motor power before encoder tests.

### Left-side bench checkpoint and review

Drive commissioning changes committed separately on the motor review branch
above the D11 review. Both await review and merge. After the idle-stop fix,
the operator observed forward and reverse left-wheel rotation with tracks off.
The same MCU session remained active and reported outputs disabled at rest.
Left encoder counts appeared after the harness moved. The connection is suspect.
See [physical results](ACCEPTANCE.md#record-physical-results) and the
[shield planning notes](VENTUNO_WIRING.md#future-jst-shield). Right drive,
motor electrical margins, watchdog timing and loaded operation are pending.
Next steps are secure harnesses and independent motor isolation for sensor tests.

### IMU tabletop preview follow-up

Implemented on `ventuno-imu-preview` above the drive review at `865eeaa`.
The operator authorized a separate commit, push and draft PR against
`ventuno-drive-commissioning`. Awaiting review and physical verification.

[Tabletop procedure and data contract](IMU.md) cover the opt-in STM32 Wire
reader, cached `robot_imu` Router call, ROS six-axis filter and exclusive
Foxglove model preview. The preview requires idle firmware and has no drive or
navigation process. Normal odometry, TF ownership and motor leases are unchanged.
No firmware upload, robot launch, inference startup or motion test performed.
Breakout identity, power, pull-ups, mounting, timing, drift and live Foxglove
behavior remain pending. Navigation fusion is deferred until those are measured.

Pinned VENTUNO compilation (114724 program bytes, 49880 global bytes) and
`make firmware-check` passed. Rebuilt the ARM64 ROS and checks images.
`make test` passed 117 package results, 31 deployment/native tests, production
imports, launch parsing and Ruff. Compose and documentation checks passed.

### IMU startup diagnosis — 2026-12-28

Operator launch at 08:31 UTC reached chip ID 0x70 (consistent with MPU-6500).
Foxglove accepted the LAN client. Separate localhost handshake failures were
logged while the LAN connection stayed established. The local process is unknown.
The preview never reported ready and no imu_world transform was observed.
In 145 live snapshots gyro magnitude was 7.80–8.45 °/s and Z acceleration
standard deviation was 0.29 m/s². Both exceeded the initial startup limits.

Preview branch follow-up. Rebuilt the ROS image
with configurable startup limits of 9.5 °/s and 0.4 m/s². Offline replay of
the same capture produced zero orientations with the old limits and 86 with
the new limits starting at sample 60. No live changes to launch, calibration
or firmware. Operator relaunch, visual motion and drift checks remain pending.

### Foxglove tabletop model follow-up — 2026-12-28

After operator relaunch the preview reported ready. A three-second live check
found all seven URDF links in TF and 120 matching IMU and imu_world → base_link
rotations. The stationarity fix is now verified through ROS publication.
The client showed frame axes. Added an [importable Foxglove layout](../src/bringup/config/imu-preview.json)
with a fixed camera, visible robot description and hidden transform arrows.
The running preview already serves the required topics. No relaunch required
to import the layout. No changes to navigation or normal TF ownership.

Isolated bringup installation, 14 launch and IMU tests, Ruff
and guide checks passed. Foxglove rendering, physical axis directions and
long-term drift still need operator confirmation.

### PR 4 review and PCB handoff — 2026-12-28

[PR #4](https://github.com/jameselsey/robotics/pull/4) includes the startup
limits, Foxglove layout and [ten-pin breakout wiring](IMU.md#pcb-wiring)
in the review follow-up commit. The proposed 3.3 V design straps NCS to
the VENTUNO 3V3 pin. Verify breakout VCC, VDDIO, pull-ups, straps and
footprint against the exact module before fabrication. Live data validates
the sensor path only. Navigation fusion and driving remain out of scope.

Final isolated ARM64 checks passed with 119 package results, 31 deployment
and native tests, production imports, launch parsing and Ruff. Awaiting review.

### Full robot IMU integration — 2026-12-29

Launch changes committed in `c3ea8ff` and IMU integration in `4a0c351` on
`ventuno-imu-preview`. Awaiting review. Full MCU launch now exposes `/imu/data` in
Foxglove alongside wheel odometry. Only the standalone preview broadcasts
`imu_world → base_link`. Mount measurement and navigation fusion remain pending.
Normal launch reuses the board Whisper and GenieX endpoints by default.
See [operation](OPERATION.md) for the managed inference option.

Board ARM64 build, Compose validation, robot preflight, documentation checks,
121 package results, 32 deployment/native tests and Ruff passed. The isolated
runtime image published 11 IMU messages from 70 simulated samples with no TF
broadcaster. No firmware change in this follow-up.

The operator launched the full stack. ROS reported chip ID 0x70 and
published at approximately 40 Hz after settling. Foxglove rendered the model
with live IMU data. The operator confirmed roll, pitch and relative heading.
The first continuous lift estimate jumped during use. The [lift layout](IMU.md#lift-and-lower-with-relative-heading)
instead shows two positions. Replay of 2,401 idle samples produced no false
lifts. Simulated pickup and lowering passed except for a slow 6 cm lift.
Physical acceptance of that gesture, driving under load and mounting alignment
remain pending. A SLAM lifecycle bond timeout occurred during startup even
though the node later reported active and a map was available.

The final isolated ARM64 run with the three layouts and their regression
test passed 122 package results, 32 deployment/native tests and Ruff.
