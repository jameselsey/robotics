# Talking to R2

Say **“computer”**, wait for the acknowledgement, then ask your question. The
acknowledgement plays after recognition is connected and the microphone is open,
so it means the question can begin. Local voice is turn-taking: wait for the answer
before speaking again. Say **“go to sleep”** to finish the conversation.

## Try it on the bench

The current bench uses a Brio microphone and generic USB speaker. Existing
Whisper, Piper and GenieX prototype containers must already be running.

```bash
make build
make launch-bench
```

Defaults are ASR `http://127.0.0.1:8085`, TTS `http://127.0.0.1:8086` and
GenieX `http://127.0.0.1:18181/v1`. Override the `BENCH_*` URLs in `.env` to reuse
different existing endpoints. Bench starts only ROS and openWakeWord; it mounts
sound devices but no MCU socket, camera, LiDAR or controller.

Set `AUDIO_INPUT_NAME` and `AUDIO_OUTPUT_NAME` to matching device-name substrings.
The bench output defaults to `UACDemoV1.0`. This USB speaker accepts 48 kHz;
playback resamples model PCM to the output's native rate. This was necessary to
make replies and sound effects audible on the attached speaker.

## Models and readiness

| Stage | Implementation | Runs |
| --- | --- | --- |
| Wake word | openWakeWord, custom `computer` model | Local service |
| Speech to text | Quantized Whisper Small | Local accelerator service |
| Conversation and tool selection | Strands with GenieX Qwen3-VL-4B | Agent in ROS; model local on NPU |
| Text to speech | Accelerated English Piper | Local accelerator service |
| Playback | Selected USB speaker | ROS audio client |

A healthy API can still have a cold model. **Bench warms ASR, LLM and TTS before
starting ROS**, and passes the retained ASR session to the first conversation.
This avoids unloading recognition between warmup and the first question. Failure
blocks startup. Full-robot local launch currently waits for API health; its first
conversation can still incur model loading. Do not assume health means warmup.

The installed accelerated Piper catalog only provides its neutral English
`default` voice. A British female voice requires a different supported voice
model or TTS implementation; that preference has not been implemented.

## Strands and robot tools

Transcribed text goes to Strands, which sends conversation history to GenieX.
The Qwen compatibility adapter inserts the model's tool instructions because the
pinned native runtime omits tool schemas. Execution still requires genuine API
`tool_calls`; prose is never interpreted as a command.

`local_tools_enabled: false` in [voice YAML](../src/senses/config/voice_agent.yaml)
keeps local robot tools disabled until hardware acceptance. After acceptance,
explicitly enabling it requires an additional harmless capability probe at every
session. `local_tool_prompt_mode: qwen3` matches this runtime; `native` is for a
server that formats tool schemas itself. Both are startup-only settings.

The harmless API/Strands round-trip fixture passes. This proves structured tool
transport, not the safety or reliability of real motor/navigation execution.
Local camera inspection also depends on the tool gate; see [camera](CAMERA.md).

## Debug a slow or silent turn

Follow logs using [operation](OPERATION.md#logs-and-diagnostics), and compare times:

| Last stage reached | Check |
| --- | --- |
| Wake detected, no acknowledgement | ASR setup, microphone selection or connection failure |
| Listening, no transcript | Input level/device, capture overflow or ASR endpointing |
| Transcript, long generation delay | Cold GenieX model or inference failure |
| Response logged, no audible answer | Selected speaker, native sample rate and playback errors |
| Tool gate fails | Actual API tool-call support and configured prompt mode |

User testing confirmed audible replies and improved acknowledgement timing.
Physical camera/navigation and cloud Nova acceptance are still pending.
For Nova use `make launch-nova` after full hardware acceptance; credentials are
mounted only into that backend. Nova's existing audio processing differs from the
half-duplex local path.
