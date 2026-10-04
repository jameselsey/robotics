#!/usr/bin/env bash
# Compile only: downloads/build tools stay in a disposable or ignored directory.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
board=$(tr '\0' '\n' < /sys/firmware/devicetree/base/compatible | head -n 1)
[[ "$board" == arduino,monza ]] || { echo "Expected VENTUNO Q (arduino,monza), got $board" >&2; exit 1; }
work=${FIRMWARE_BUILD_DIR:-$root/runtime/firmware-build}
mkdir -p "$work"
work=$(cd "$work" && pwd)
cat > "$work/arduino-cli.yaml" <<EOF
directories:
  data: $work/data
  downloads: $work/downloads
  user: $work/user
board_manager:
  additional_urls:
    - https://downloads.arduino.cc/packages/package_zephyr_index.json
EOF
arduino-cli --config-file "$work/arduino-cli.yaml" core update-index
arduino-cli --config-file "$work/arduino-cli.yaml" core install arduino:zephyr@1.0.0 --skip-post-install
arduino-cli --config-file "$work/arduino-cli.yaml" compile \
  --fqbn arduino:zephyr:ventunoq --build-path "$work/output" "$root/firmware/robot_io/sketch"
echo "Compiled only. No upload, App start, board service change or robot launch was performed."
