# Talking to R2

Say **“computer”**, wait for the acknowledgement, then ask your question. The
acknowledgement plays after recognition is connected and the microphone is open,
so it means the question can begin. Local voice is turn-taking: wait for the answer
before speaking again. Say **“go to sleep”** to finish the conversation.

## Try it on the bench

The current bench uses a Brio microphone and generic USB speaker. The existing bench Whisper and GenieX endpoints must be running. Compose starts
the CPU Piper service for bench voice. Run `make setup-tts` once before the
first launch to install the voice and its configuration.

For camera and D11 feedback, install the [robot firmware](VENTUNO_WIRING.md#firmware-and-safety-contract)
first. Keep motor power disconnected. If the firmware is unavailable, substitute
`make launch-bench-audio` for the last command.

```bash
make setup-tts
make build
make launch-bench
```

The default endpoints are Whisper `http://127.0.0.1:8085`, CPU Piper
`http://127.0.0.1:18086`, and GenieX `http://127.0.0.1:18181/v1`. The
`BENCH_*` URLs in `.env` let you select existing endpoints. Remove an old `BENCH_TTS_URL` override to use the
managed CPU voice. Bench mounts sound
devices and leaves motor, LiDAR and controller IO disabled. The regular bench starts the camera for read-only [visual questions](CAMERA.md). Use
`make launch-bench-audio` for a bench without a camera or LED relay.

The camera bench uses the robot firmware for D11 voice brightness. Keep motor power disconnected. Only the isolated relay mounts Router. It checks for idle, fault-free firmware before forwarding each brightness byte. The firmware turns D11 off after one second without updates.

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
| Text to speech | Piper, British English female voice | Local CPU service |
| Playback | Selected USB speaker | ROS audio client |

A healthy API can still have a cold model. **Bench warms ASR, LLM and TTS before
starting ROS**, and passes the retained ASR session to the first conversation.
This avoids unloading recognition between warmup and the first question. Failure
blocks startup. Full-robot local launch currently waits for API health; its first
conversation can still incur model loading. Do not assume health means warmup.

Piper uses the British English voice from the Pi baseline. The voice agent
normalizes curly apostrophes for synthesis and preserves contractions.
`Local assistant reply:` shows the original text.
`Local voice: synthesizing and playing reply:` shows the exact Piper input.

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
Explicit questions about the camera can run through the separately enabled
read-only camera path. See [camera](CAMERA.md).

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
Physical camera and navigation acceptance is tracked in [acceptance](ACCEPTANCE.md).
