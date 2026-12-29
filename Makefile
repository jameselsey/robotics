.DEFAULT_GOAL := help
# Reuse the validated dependency image when present.
# Without that local image, build dependencies from the pinned ROS base.
export DOCKER_BUILDKIT ?= 1
COMPOSE ?= docker compose
BASE = -f docker-compose.yml
HARDWARE = $(BASE) -f compose.hardware.yaml
# external reuses board ASR and GenieX. managed starts the project accelerator services.
ROBOT_INFERENCE ?= external
# Apply the endpoint overlay only for external inference.
ROBOT_COMPOSE = $(HARDWARE) $(if $(filter external,$(ROBOT_INFERENCE)),-f compose.external-voice.yaml)
DRIVE = $(BASE) -f compose.drive.yaml
BENCH_CAMERA = $(BASE) -f compose.bench.yaml -f compose.bench-camera.yaml
ROS_SERVICE ?= ros
ROS_EXEC = $(COMPOSE) $(BASE) exec $(ROS_SERVICE) /opt/robot/bin/entrypoint.sh
ARGS ?=
ROS_BUILD_ARGS ?= $(shell docker image inspect robotics-dependencies:phase3 >/dev/null 2>&1 && echo --build-arg ROS_DEPENDENCIES_IMAGE=robotics-dependencies:phase3)
MAP_NAME ?= house
MAP_TOPIC ?= /map
MAP_SAVE_TIMEOUT ?= 10.0
ROOMS_CONFIG ?= /config/senses/rooms.yaml

.PHONY: help prepare preflight config build build-docker test lint lint-code \
	setup-models setup-tts inference launch launch-navigation launch-localized launch-drive launch-imu launch-bench launch-bench-camera launch-bench-audio \
	status logs health shell save-map publish-room-markers navigation-log calibrate-angular \
	build-rviz rviz firmware-build firmware-check firmware-upload

help:
	@echo "prepare/config/build/test: hardware-independent setup and checks"
	@echo "setup-models / setup-tts: download verified ASR and CPU Piper voice / only Piper"
	@echo "inference: local services in foreground; Ctrl-C stops this stack"
	@echo "firmware-build / firmware-check: compile STM32 firmware / verify the upload recipe"
	@echo "firmware-upload DISCONNECTED_HARDWARE=1: explicitly flash with headers and motor power disconnected"
	@echo "launch[-navigation|-localized]: foreground robot (requires provisioned MCU)"
	@echo "launch-imu: stationary IMU and Foxglove preview without drive or inference"
	@echo "launch-drive: bench voice and camera with real joystick, motors and encoders (no LiDAR)"
	@echo "launch-bench: voice, read-only camera Q&A and Foxglove with D11 LED feedback and motors disabled"
	@echo "launch-bench-audio: bench voice and Foxglove without a camera"
	@echo "status/logs/health/shell: diagnostics; rviz: optional Linux GUI tool"

prepare:
	python3 tools/prepare.py

preflight:
	python3 tools/preflight.py --mode build

config:
	$(COMPOSE) $(HARDWARE) -f compose.external-voice.yaml --profile robot config --quiet
	$(COMPOSE) $(BASE) --profile '*' config --quiet
	$(COMPOSE) $(BASE) -f compose.bench.yaml --profile bench config --quiet
	$(COMPOSE) $(DRIVE) --profile drive config --quiet
	$(COMPOSE) $(BENCH_CAMERA) --profile bench config --quiet
	$(COMPOSE) $(HARDWARE) --profile '*' config --quiet

build: preflight config
	$(COMPOSE) $(BASE) build $(ROS_BUILD_ARGS) ros
	$(COMPOSE) $(BASE) build $(ROS_BUILD_ARGS) checks
	$(COMPOSE) $(BASE) --profile local-voice build tts

build-docker: build

firmware-build:
	bash tools/build-firmware.sh

firmware-check:
	python3 tools/provision-firmware.py

firmware-upload:
	@test "$(DISCONNECTED_HARDWARE)" = 1 || { echo "Disconnect MCU headers and motor power, then rerun with DISCONNECTED_HARDWARE=1."; exit 2; }
	python3 tools/provision-firmware.py --upload --disconnected-hardware

test:
	$(COMPOSE) $(BASE) run --rm --no-deps checks

lint:
	$(COMPOSE) $(BASE) run --rm --no-deps checks make lint-code

# Internal test-image target; requires no host Python/ROS environment.
RUFF ?= ruff
LINT_FILES = src/drive_controller/drive_controller/imu*.py src/drive_controller/test/test_imu.py src/bringup/launch/imu.launch.py \
	src/senses/senses/voice_agent.py src/senses/senses/voice_config.py \
	src/senses/senses/voice_prompt.py src/senses/senses/activity_tracker.py src/senses/senses/conversation_session.py \
	src/senses/senses/audio_devices.py src/senses/test/test_voice_config.py \
	src/senses/test/test_conversation_session.py src/senses/launch \
	src/bringup/launch/all.launch.py src/bringup/launch/localization.launch.py \
	src/bringup/test src/tank_description/test src/senses/setup.py \
	src/drive_controller/setup.py src/drive_controller/drive_controller/mcu_backend.py \
	src/drive_controller/drive_controller/drive_controller_node.py src/drive_controller/test/test_mcu_backend.py \
	src/senses/senses/local_backend.py src/senses/senses/local_audio.py \
	src/senses/senses/geniex_model.py \
	src/senses/senses/audio_feedback.py src/senses/senses/vision_tools.py src/senses/test/test_local_backend.py firmware/test tools test docker/ros/robot-start.py docker/ros/warm-models.py docker/tts/server.py
lint-code:
	$(RUFF) check $(LINT_FILES)
	$(RUFF) format --check $(LINT_FILES)

setup-models: setup-tts
	$(COMPOSE) $(BASE) run --rm --no-deps download-asr

setup-tts: prepare
	python3 tools/setup-piper.py

inference:
	python3 tools/preflight.py --mode local
	$(COMPOSE) $(BASE) --profile local-voice up

launch-bench-audio: prepare
	python3 tools/preflight.py --mode bench
	ROS_LAUNCH_ARGS="$(ARGS)" $(COMPOSE) $(BASE) -f compose.bench.yaml --profile bench up --abort-on-container-exit --exit-code-from ros-bench ros-bench

launch-bench-camera: launch-bench

launch-bench: prepare
	python3 tools/preflight.py --mode bench-camera
	ROS_LAUNCH_ARGS="$(ARGS)" $(COMPOSE) $(BENCH_CAMERA) --profile bench up --abort-on-container-exit --exit-code-from ros-bench ros-bench

launch-imu: prepare
	@echo "Foxglove: import src/bringup/config/imu-preview.json once to see the tank turn in imu_world."
	$(COMPOSE) $(BASE) --profile imu up --abort-on-container-exit --exit-code-from ros-imu ros-imu

launch-drive: prepare
	python3 tools/preflight.py --mode drive
	ROS_LAUNCH_ARGS="$(ARGS)" $(COMPOSE) $(DRIVE) --profile drive up --abort-on-container-exit --exit-code-from ros-drive ros-drive

launch:
	python3 tools/preflight.py --mode robot --inference $(ROBOT_INFERENCE)
	ROS_LAUNCH_ARGS="$(ARGS)" $(COMPOSE) $(ROBOT_COMPOSE) --profile robot up --abort-on-container-exit --exit-code-from ros ros

launch-navigation:
	@$(MAKE) launch ARGS="enable_navigation:=true $(ARGS)"

launch-localized:
	@test -f "runtime/maps/$(MAP_NAME).yaml" || (echo "Missing runtime/maps/$(MAP_NAME).yaml" && exit 1)
	@$(MAKE) launch ARGS="use_saved_map:=true enable_navigation:=true saved_map_file:=/maps/$(MAP_NAME).yaml $(ARGS)"

status:
	$(COMPOSE) $(BASE) --profile '*' ps

logs:
	$(COMPOSE) $(BASE) --profile '*' logs --tail 100

health:
	$(ROS_EXEC) timeout 8 ros2 topic echo /foxglove_health --once --full-length

shell:
	$(ROS_EXEC) bash

# Diagnostics/calibration reuse the existing ROS container, never launch another robot.
save-map:
	$(ROS_EXEC) ros2 run nav2_map_server map_saver_cli -t $(MAP_TOPIC) -f /maps/$(MAP_NAME) --ros-args -p save_map_timeout:=$(MAP_SAVE_TIMEOUT)

publish-room-markers:
	$(ROS_EXEC) ros2 run senses room_markers --ros-args -p rooms_config_path:=$(ROOMS_CONFIG)

navigation-log:
	@tail -n 100 -f runtime/state/ros/robopi/navigation_events.jsonl

calibrate-angular:
	$(ROS_EXEC) ros2 run drive_controller calibrate_angular --config /config/drive/drive_controller.yaml

build-rviz:
	$(COMPOSE) $(BASE) build rviz

rviz:
	$(COMPOSE) $(BASE) run --rm --no-deps rviz
