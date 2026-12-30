# VENTUNO migration checkpoint

The Raspberry Pi application has been migrated to containerized ROS 2 and local
AI on Arduino VENTUNO Q, with hardware IO on STM32. **Phase 5 software/handoff is committed. Bench D11 feedback passed. Motor and encoder integration remain pending.**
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
| Pin selection | Left encoder D0/D1, right D2/D4; distinct EXTI lines; LED PWM D11 |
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
