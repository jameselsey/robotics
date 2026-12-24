.PHONY: build flash

runtime := $(abspath ../../runtime)
cache := $(runtime)/firmware-build
work := $(runtime)/stm32-leds

# Share the pinned tool cache with robot firmware and keep demo binaries separate.
export ARDUINO_DIRECTORIES_DATA := $(cache)/data
export ARDUINO_DIRECTORIES_DOWNLOADS := $(cache)/downloads
export ARDUINO_DIRECTORIES_USER := $(cache)/user
export ARDUINO_BOARD_MANAGER_ADDITIONAL_URLS := https://downloads.arduino.cc/packages/package_zephyr_index.json
sketch_args := --profile default --build-path "$(work)/output" sketch

# Download the board index on first use, then compile the current sketch.
build:
	@if [ ! -s "$(cache)/data/package_zephyr_index.json" ]; then arduino-cli core update-index; fi
	arduino-cli compile $(sketch_args)

# Upload the freshly built sketch using the board profile.
flash: build
	arduino-cli upload $(sketch_args)
