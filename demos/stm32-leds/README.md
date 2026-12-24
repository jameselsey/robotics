# Flash two LEDs on VENTUNO Q over SSH

The Linux processor compiles the sketch and uses the board's local debugger to
program the STM32. After reset, the STM32 sets two GPIO outputs in `setup()`.
The sketch runs without an Arduino App, Bridge connection, Python process or
ROS node. The pinned core still needs the Router Bridge library at build time
for its Serial implementation.

Zephyr is the real-time operating system on the STM32. The Arduino Zephyr
core provides the Arduino API on top of it, so this sketch calls `pinMode()`
and `digitalWrite()` without writing Zephyr-specific code. Linux runs on the
board's separate application processor and hosts Arduino CLI.

## Wire the breadboard

Use two ordinary low-current indicator LEDs, preferably red and green for easy
identification, two **1 kΩ** resistors, and jumper wires. The board powers both
LED branches through its 3.3 V GPIO outputs. With a typical red LED dropping
about 2 V, the resistor sets the current to roughly 1.3 mA.

Power the board down before wiring. Disconnect any robot harness and motor
power. On the Arduino **MCU digital header**, find D4, D5 and GND by the
silkscreen. Page 3 of the [official VENTUNO Q pinout][pinout] shows the
component-side view and the GND contact above D13.

```text
D4 (PB6) ── 1 kΩ ── LED A anode → cathode ──┐
D5 (PB5) ── 1 kΩ ── LED B anode → cathode ──┴── MCU header GND
```

Put the two LED legs in separate breadboard rows. The long leg is usually the
anode, and the short leg on the flat side is usually the cathode. Each LED gets
its own resistor. Leave the 5 V, VIN and 40-pin headers out of this circuit.

## Compile, flash and change the sketch

1. Power the board on and SSH into its Linux shell. Work from the repository on
   the board. On this checkout:

   ```sh
   ssh arduino@ventunoq.local
   cd /home/arduino/dev/robotics/demos/stm32-leds
   make build
   ```

   `make build` compiles only.
   The first build on a fresh
   checkout may need internet access for the core and tools. Downloads share
   the robot firmware tool cache, and demo binaries go in `runtime/stm32-leds`
   at the repository root.

2. With only the LED circuit wired and the robot and Arduino Apps idle, flash:

   ```sh
   make flash
   ```

   The Makefile calls `arduino-cli compile` followed by `arduino-cli upload`
   with the pinned sketch profile. Arduino CLI selects the VENTUNO core's
   local `remoteocd` uploader, which programs the loader and sketch as needed
   and resets the MCU. No serial-port selection or graphical IDE is needed.
   LED A should light and LED B should stay dark.

3. In [sketch.ino](sketch/sketch.ino), change
   `LED_A_ON` to `false` and `LED_B_ON` to `true`.
   Save and run the same flash command. LED A should go dark and LED B should
   light with the wiring untouched. If an expected LED stays dark, check its
   polarity, its breadboard rows, and the shared GND.

4. Before returning to robot use, power down and remove the demo jumpers.
   With the MCU headers and motor power still disconnected, restore the robot
   sketch using the [robot firmware provisioning steps](../../docs/VENTUNO_WIRING.md#firmware-and-safety-contract).
   Flashing the LED demo replaces the robot's STM32 sketch.

## Reading the upload output

On the tested board, the bundled OpenOCD printed `examine-end` and `reset-start`
event errors and `mem2array` deprecation notices while the upload target
returned exit status 0. The `linuxgpiod` adapter has no configurable speed, so
the STM32 target script's `adapter speed` request also reports an error. These
messages come from the debugger scripts.

The vendor recipe checks the flash contents first and can skip writing an
image that already matches. After a zero exit status, verify the expected LED
is lit. If you are demonstrating a fresh write, swap the two LED settings, reflash, and
check that the lit LED changes. Investigate a nonzero exit status or a
mismatched LED state even if the log contains the familiar messages above.

## What to show on camera

Show the first flash next to the breadboard, then show the two boolean settings and
the second flash in one shot. Point out that the LEDs hold their state even
after the SSH session closes. The Linux shell built and uploaded the program.
The STM32 is driving the pins.

A motor makes a good follow-up. It needs a motor driver or H-bridge rated for
its current, a suitable motor supply, and a shared signal ground with the
driver. A GPIO can supply the small current for an indicator LED through a
resistor. It cannot drive a motor directly.

[pinout]: https://docs.arduino.cc/resources/pinouts/ABX00181-full-pinout.pdf#page=3
