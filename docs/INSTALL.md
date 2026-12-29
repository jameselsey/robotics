# Set up R2 on VENTUNO Q

Run commands on the VENTUNO from the repository root. This board's software and
firmware are provisioned. Full chassis integration remains pending.
Use [acceptance](ACCEPTANCE.md) before enabling motion.

## Host prerequisites

| Required on the board | Why |
| --- | --- |
| ARM64 Linux, Docker and Docker Compose | Run the ROS Jazzy and inference images |
| Working camera/audio/input/serial device access | USB peripherals and controller |
| Arduino Router service and its Unix socket | Linux-to-STM32 RPC |
| Validated GenieX runtime, Qualcomm libraries and firmware | NPU model execution |
| Arduino CLI | Compile/provision MCU firmware when needed |

Do not install ROS or application Python packages on the host. They belong in
containers. Provisioning the board accelerator runtime on a fresh board is still
a prerequisite: this repository reuses the validated runtime, rather than
providing a clean-device OS/runtime installer.

## Configure and build

```bash
cp .env.example .env   # Only on first setup; preserve an existing .env.
# Edit .env for this board's UID/GID, device paths and audio names.
make prepare
make config
make build
make test
```

Use stable `/dev/serial/by-id/...` and camera device links when available. Group
IDs in the example are board-specific. Set `AUDIO_INPUT_NAME=Brio` and choose the
actual USB speaker name (`UACDemoV1.0` on this bench); blank output selects that speaker
with external inference and the system default with managed inference. No secrets belong in `.env` or source YAML.

`prepare` creates project runtime directories and copies retained maps/wake models
only when missing. It does not overwrite saved state or download large models.
BuildKit is the default; `make build` reuses `robotics-dependencies:phase3` if that
local image exists. An uncached build needs at least 8 GiB free. Nothing prunes
storage automatically.

## Prepare local models

For this repository's standalone inference stack:

```bash
make setup-models
```

This prepares the pinned Whisper and British English Piper voice artifacts.
Use `ASR_MODELS_DIR` and `TTS_MODELS_DIR` in `.env` to select complete model folders.
Run `make setup-tts` to install only the hash-verified Piper voice pair. The
[voice source and model card](https://huggingface.co/rhasspy/piper-voices/tree/v1.0.0/en/en_GB/southern_english_female/low)
come from Piper Voices v1.0.0.
GenieX uses `GENIEX_RUNTIME_DIR` and `GENIEX_CACHE_DIR`; its cache must contain the
configured Qwen3-VL-4B model. Runtime binary validation is recorded in
[docker/inference/geniex.sha256](../docker/inference/geniex.sha256).

Default full robot and bench modes reuse the currently running Whisper and GenieX prototype services
without switching accelerator stacks. Its Piper service uses the CPU. Follow [the voice guide](VOICE.md).
Do not run two FastRPC inference stacks against the same accelerator.

## Connect hardware and launch

1. Read [wiring](VENTUNO_WIRING.md), including voltage, enables and LED-driver requirements.
2. Follow the ordered [acceptance checklist](ACCEPTANCE.md).
3. Use [operation](OPERATION.md) for foreground launch and Foxglove.

There is no automatic robot startup service. Firmware is already flashed on this
board; full power-cycle acceptance and physical IO remain pending.

For the original Pi version, use the complete
[Pi installation guide at the baseline revision](https://github.com/jameselsey/robotics/blob/8100627c087d5cc25e0c40bdf27b5d8a42e131bf/docs/INSTALL.md).
