---
name: robotics-testing
description: Choose and run meaningful hardware-independent package, deployment and firmware checks in the repository's container workflow.
---

# robotics-testing

Read [container operation](../../../docs/CONTAINERS.md), Makefile, tools/check.sh and [operating rules](../../../AGENTS.md).

- Use make config for Compose changes, make build when image-installed code/dependencies need refreshing, make test for the existing isolated suite, and make lint for incremental Ruff coverage. Select targeted checks when sufficient, then run required broader checks for cross-package/runtime changes.
- checks runs without network, credentials, device mounts or Docker socket. Preserve that isolation; do not attach hardware to make tests pass.
- tools/smoke.py and production imports run separately from unit-test stubs. Keep this protection: mocked ROS/SDK imports can otherwise hide missing production dependencies and resources.
- Prefer observable behavior: config precedence/types, installed entry points/resources, actual ROS launch argument parsing, cancellation/cleanup, MCU disconnect/reset/expiry and topic/frame contracts. Avoid tests that simply mirror implementation text.
- Cover the relevant package test directory and test/ deployment/launcher/preflight checks; firmware/test supplies hardware-independent protocol checks. A simulated backend must never fabricate measured encoder motion.
- Build/test on the robot's ARM64 Jazzy/Noble environment. No Mac checkout results or host pip environment may substitute for board/container verification.
- Review disk/preflight and existing image cache before a large rebuild. Do not prune Docker, remove host packages or download large models as incidental testing.
- Never run make launch*, make inference, calibration, motor publications or firmware flashing as a test. Provide user-operated steps when physical acceptance is needed.

Report exact commands, outcomes and meaningful limitations. Compilation, mocks, liveness and user-reported physical behavior are different evidence levels. Documentation/skill-only changes need structural/link/config validation, not a ROS image rebuild or full application test run.
