# RoboPi operating rule

- Never start, stop, restart, or relaunch the robot's ROS 2/robotics launch processes.
- Code changes, builds, tests, and read-only runtime diagnostics over SSH are allowed.
- When changes require a relaunch, tell the user and let them run it from their own SSH terminal so they retain Ctrl-C control.

# VENTUNO migration workflow

- Before migration work, read `docs/VENTUNO_MIGRATION.md` for the agreed plan, decisions, current phase, validation results, and next step. Check the working tree and Git history against that record before continuing.
- Work on `main`, one numbered phase at a time. Stop at each completed phase for user review; do not begin the next phase until requested.
- The user owns commits, tags, and pushes. Do not create commits, tags, or branches, or push changes unless explicitly instructed.
- Update the migration document at each checkpoint and before pausing unfinished work. Distinguish implementation complete, awaiting review, committed, and physically verified; do not infer user approval or a commit from elapsed time.
- The VENTUNO is not yet wired to the robot. Use hardware-independent tests, fixtures, and simulation; report physical acceptance as pending.
- Query the actual board and installed CLI/library sources before board-dependent choices. Never reuse Raspberry Pi BCM numbers or an UNO Q firmware target for VENTUNO.
- Verify pin capabilities and electrical requirements before documenting wiring assignments. Mark unresolved assignments as pending instead of inventing them.
- Keep new application dependencies in containers or disposable test environments. Do not remove unrelated host packages, prune Docker storage, alter device permissions, or change board services as part of repository cleanup.
- Preserve existing ROS topics, actions, TF frames, calibration, navigation safeguards, maps, and Foxglove functionality unless the user agrees to a change.

# Repository execution and conventions

- The authoritative checkout is `/home/arduino/dev/robotics` on `ventunoq.local`. When running from the Mac or another machine, use SSH for repository inspection, edits, builds and tests; do not substitute a local checkout. Do not store SSH passwords in repository files.
- From Codex on the Mac, use `ssh arduino@ventunoq.local` with escalated sandbox permissions (`require_escalated`). This exact command prefix has persistent approval on this Mac. macOS Keychain supplies the SSH key passphrase.
- Read `src/README.md` for package ownership and `docs/CONTAINERS.md` for execution boundaries. ROS Jazzy, vendor overlays and application dependencies live in containers; use the existing running service's `/opt/robot/bin/entrypoint.sh` for runtime diagnostics.
- Keep `bringup`, `drive_controller`, `joystick`, `senses` and `tank_description` responsibilities intact. Prefer Python application nodes where suitable; retain valid CMake resource packages and maintained external drivers.
- Put tunable behavior in package-owned configuration rather than embedded application literals. Immediately above every new or edited configuration item, comment its purpose, units/accepted values and relevant operational effects. Preserve values when externalizing existing settings. Fixed protocol/algorithm constants can remain in code; secrets stay in credential providers.
- Use `make config`, container builds/tests and incremental lint as appropriate to changed behavior. Keep hardware-independent checks isolated. For instruction-only changes, validate formats, links and discovery rather than rebuilding application images.
- Never start, stop or restart inference services as incidental diagnosis or validation. Firmware flashing, live parameter changes, motion commands and calibration require an explicitly assigned task and must respect the operator's runtime control.
- Preserve the exclusive launch lock, MCU command watchdogs and fail-closed local voice tool gate. Report implementation, committed state, simulated validation and physical acceptance separately.

# Robotics skills and delegation

Repository workflows live under `.agents/skills/robotics-*/SKILL.md`. Read only the skills relevant to the task:

- Packages/nodes: `robotics-ros-packages`.
- ROS graph/runtime diagnosis: `robotics-ros-debugging`.
- Compose/launch orchestration: `robotics-launch-management`.
- Parameters, YAML and deployment settings: `robotics-configuration`.
- Log correlation: `robotics-log-analysis`.
- Transform topology/timing: `robotics-tf-debugging`.
- Xacro/model resources: `robotics-robot-description`.
- Validation and test selection: `robotics-testing`.
- Firmware/Router/encoder integration: `robotics-mcu-integration`.

Custom agents are defined in `.codex/agents/robotics-developer.toml` and `.codex/agents/robotics-debugger.toml`. Use the developer for assigned implementation and the debugger for evidence-based diagnosis; the debugger defaults to read-only mode. Both inherit model settings.

Delegate when the user requests it; these definitions alone are not an instruction to spawn agents on every task. Give each delegated task its scope, evidence, permitted actions and expected result. Coordinate shared files and never run competing robot/inference instances.

Skills/agents in this checkout are automatically discoverable by a supported Codex session rooted here. A Mac session that only reaches this repository through SSH must explicitly read the remote instructions and relevant skill/agent files; remote files are not automatically added to that Mac session's skill catalog. Example prompts for a session on the robot:

- "Use $robotics-ros-packages to add a Python sensor adapter."
- "Delegate this diagnosis to robotics-debugger; gather evidence without changing runtime."
- "Delegate the agreed fix to robotics-developer and report validation."
