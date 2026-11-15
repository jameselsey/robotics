---
name: robotics-ros-debugging
description: Diagnose ROS 2 graph, communication, lifecycle and parameter failures in the robot's existing container runtime.
---

# robotics-ros-debugging

Follow [operating rules](../../../AGENTS.md) and [container operation](../../../docs/CONTAINERS.md). Start with the reported symptom and time window.

1. Check git status/history, docker compose ps and the relevant launch profile. Identify the existing ROS service: ros or ros-bench. An intentionally disabled bench sensor is not a failed sensor.
2. Run ROS CLI commands through that service's /opt/robot/bin/entrypoint.sh so Jazzy, the venv and vendor/robot overlays are sourced. Example from the repo root:

```bash
docker compose exec -T ros /opt/robot/bin/entrypoint.sh timeout 10 ros2 node list
```

Replace ros with the observed running service. `/voice_transcript` is an observation topic; to reproduce model and TTS behavior, feed a fixture directly into the voice turn or call the existing inference APIs. If none is running, report that and use static inspection or isolated checks; do not start one.
3. Use node list/info, topic list -t/info -v, action list -t/info, service list -t, lifecycle get, and param list/get/describe as relevant. Bound echo/hz/bw captures with timeout; use echo --once for snapshots. Capture exact topic type, publisher/subscriber counts, QoS, frame_id and timestamps.
4. Check ROS_DOMAIN_ID, middleware, discovery/network context, simulated time and installed overlay/version before blaming application logic. CLI observers may create temporary diagnostic nodes; never use launch, action goals, service mutations or topic publications as passive diagnostics.
5. Compare expected contracts with launch/configuration and actual runtime values. Use robotics-log-analysis for correlated errors and robotics-tf-debugging for transform failures.
6. Test the smallest discriminating hypothesis with read-only observations or hardware-independent tests. A timeout alone does not prove a publisher failure; consider QoS, discovery and deliberate profile exclusions.

Return symptom, environment, evidence, hypotheses tested, supported cause, and proposed fix. Distinguish absent evidence from evidence of absence. Hand implementation to robotics-developer when appropriate.
