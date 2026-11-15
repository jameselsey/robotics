---
name: robotics-log-analysis
description: Correlate ROS, container, host and navigation logs to explain robot failures without changing runtime state.
---

# robotics-log-analysis

Follow [operating rules](../../../AGENTS.md). Establish the symptom, time window, running profile, service names and boot before gathering logs.

- Use bounded docker compose logs --tail/--since for the observed service. ROS process logs persist at runtime/state/logs; ROS_HOME is runtime/state/ros. Navigation events are runtime/state/ros/robopi/navigation_events.jsonl.
- Inspect journalctl with a specific boot, unit and time window; use dmesg for USB/audio/serial/kernel issues. Permission failures are missing evidence, not a reason to change host permissions.
- Record timezone/clock basis and boot identity. Prior bench investigations found inconsistent boot journal calendar dates: correlate monotonic/relative timing where necessary instead of inventing a precise cross-source sequence.
- Trace voice stages separately: wake detection, ASR/microphone readiness, acknowledgement, final transcript, LLM generation, TTS synthesis and playback completion. A generated reply or healthy endpoint does not prove audible playback. Cold model initialization and USB audio format/routing can explain latency or silence. Check the ALSA playback switch with `amixer` and use PortAudio's stream direction to distinguish microphone from speaker errors. Compare the logged TTS request with the model transcript. Compare raw synthesis PCM or round-trip a known phrase through existing ASR before attributing a pronunciation issue to ROS or USB playback. Repeated tool-only stop reasons leave no text for synthesis.
- Correlate ROS lifecycle/navigation/TF messages with configuration and launch mode. Preserve the original failure when cleanup errors follow it; distinguish a shutdown symptom from the initiating fault.
- Capture small relevant excerpts with timestamps and source paths. Redact credentials and unnecessary personal transcript content. Do not dump .env or credential files.
- Avoid unbounded log following, log deletion/rotation, service restarts, Docker pruning or clearing state. If reproducing requires runtime changes, give the operator a concrete capture/relaunch procedure.

Return a time-ordered evidence chain, the strongest supported explanation, contradictions/uncertainty, and the next useful check or fix. Link conclusions to actual excerpts; do not treat historical log claims as current verification.
