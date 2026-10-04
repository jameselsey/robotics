# VENTUNO motor, encoder and LED wiring

This is a source-verified wiring proposal, **not physical verification**. Firmware
compiles for VENTUNO Q; nothing has been flashed or wired. Confirm driver logic,
encoder outputs, power design and board firmware compatibility before connecting.

## Which processor does what?

Linux runs ROS, command mixing, calibrated encoder odometry, navigation and voice
in containers. The STM32 sketch produces PWM, counts encoder transitions and drives
the external LED. Arduino Router Bridge carries named RPC calls through the host
`/var/run/arduino-router.sock`; Docker receives that socket, not the Pi GPIO device.
The host Router and MCU base firmware remain board prerequisites.

## Orientation and assignments

Use the **Arduino MCU digital headers**, not the 40-pin Raspberry Pi-style header.
In the [official full pinout, page 3](https://docs.arduino.cc/resources/pinouts/ABX00181-full-pinout.pdf),
look down on the component side with Ethernet/USB-A at the bottom. Digital headers
are on the right: D0 is the bottom contact, D7 is at the top of the lower eight-pin
section, D8 is at the bottom of the upper section. Read the silkscreen before
counting. The contact numbers below count **digital-header contacts from D0 up**;
they are not Raspberry Pi header numbers or BCM GPIO numbers.

| Robot connection | Arduino pin | Header contact | STM32 pin | Firmware function |
| --- | --- | ---: | --- | --- |
| Left BTS7960 RPWM | D3 | 4 | PB1 | Supported PWM |
| Left BTS7960 LPWM | D5 | 6 | PB5 | Supported PWM |
| Right BTS7960 RPWM | D6 | 7 | PB2 | Supported PWM |
| Right BTS7960 LPWM | D9 | 10 | PB7 | Supported PWM |
| Left driver R_EN + L_EN | D7 | 8 | PB3 | Both enables controlled together |
| Right driver R_EN + L_EN | D8 | 9 | PB4 | Both enables controlled together |
| Left encoder A | D0 | 1 | PB11 | Interrupt on CHANGE |
| Left encoder B | D1 | 2 | PB10 | Interrupt on CHANGE |
| Right encoder A | D2 | 3 | PB0 | Interrupt on CHANGE |
| Right encoder B | D4 | 5 | PB6 | Interrupt on CHANGE |
| External LED driver input | D11 | 12 | PB15 | Supported PWM |
| Signal ground | GND | 15 | Ground | Common logic ground |

These pin/port/PWM assignments agree with the installed-in-isolation Arduino
Zephyr **1.0.0** VENTUNO variant and its PWM GPIO list. D10 is deliberately unused:
the PDF labels it PWM but the core's PWM GPIO list omits PB12. D20/D21 are unused
because the core and PDF labels differ there. IRQ functionality compiles but the
actual encoder signal rate and interrupt behavior still need bench testing.
Do not attach SPI hardware while D11 is used for LED output, or serial hardware
while D0/D1 are used for encoders.

## Electrical prerequisites

- Treat all proposed signals as **3.3 V logic**. Keep motor voltage, 5 V signals
  and the battery away from MCU inputs. The PDF warns that A0/A1 are not 5 V
  tolerant; no analog pins are used here.
- Each BTS7960 module needs its proper logic supply and separate motor supply.
  Its actual input-buffer part and thresholds must be checked: a module labelled
  BTS7960 is not enough to establish that 3.3 V MCU outputs meet every threshold.
  If they do not, use suitable unidirectional level translation, including EN.
  This check is pending identification of the existing modules.
- Disconnect the old hardwired-high enable connections. Tie R_EN and L_EN together
  **on each module**, then connect them to that side's controlled enable. Add
  external pull-downs (for example 10 kΩ, subject to the actual module's circuitry)
  so both enables stay LOW while the MCU is unpowered, booting or resetting.
  Verify LOW really disables the driver. A physical motor-power disconnect remains
  necessary during assembly and initial tests.
- Keep the existing encoder 3.3 V supply only if the actual encoder supports it.
  Verify A/B output voltage with a meter/scope. For open-collector outputs, pull
  up to 3.3 V; for higher-voltage push-pull outputs, translate to 3.3 V. Firmware
  enables weak input pull-ups, which may be insufficient for noisy/long wiring.
  Encoder supply/current/output type and wire colours remain pending; do not guess
  from generic motor wire colours.
- D11 drives a suitable transistor/MOSFET LED circuit with a current-limiting
  resistor and its own appropriate supply. Do not power a strip or high-current
  LED directly from the pin. Existing LED load/driver needs inspection.
- Share signal grounds between the board, motor drivers, encoders and LED driver.
  Route high-current motor returns separately from sensor/logic returns and join
  them at the power distribution point; keep encoder wires away from PWM wiring.
- Use a VENTUNO-approved input supply. The official pinout lists 7–24 V input and
  recommends 12–24 V; choose input connector/current capacity for the full load.
  Do not reuse the Pi's 5 V power-header feed. The existing 12 V motor rail is a
  candidate board supply only after its converter capacity, noise and connector
  are checked. This project has not approved a final battery power design.

## Firmware and safety contract

Source: [sketch](../firmware/robot_io/sketch/sketch.ino) and
[pinned profile](../firmware/robot_io/sketch/sketch.yaml).

```bash
# Compile only; all downloaded tools go below ignored runtime/firmware-build.
# Requires the board's existing arduino-cli and internet on the first run.
bash tools/build-firmware.sh
```

Core 1.0.0 supports `arduino:zephyr:ventunoq`; the board's normal toolchain was
0.90.0 and only listed UNO Q. The isolated compile does **not** upgrade the board's
base MCU firmware, Router or App Lab. Verify the board vendor's supported update
and upload procedure/base-firmware compatibility before deployment. Do not upload
with an UNO target. No automated flash target is supplied, and no App is started.
Sketch-only flashing and boot persistence are deployment gates for phase 5.

RPC names match exactly: `robot_begin`, `robot_state`, `robot_drive`, `robot_stop`,
`robot_led`. Status has protocol version 1, random boot identity, session identity,
MCU clock, signed encoder counters and enable state. Begin always sets zero outputs.
Commands carry boot/session identity, increasing sequence and an MCU-clock expiry
no more than 250 ms ahead. Replayed, expired, wrong-owner and invalid duties are
rejected. A separate priority-0 Zephyr watchdog thread checks every 5 ms and
invalidates the owner when a lease expires. Linux also expires `/cmd_vel` after
250 ms; fresh ROS commands are required to renew motion. The thread architecture
is compiled, but watchdog latency and driver-disable behavior are not yet measured.

A communication/reset/counter fault latches in ROS, stops outputs if possible and
prevents integration of bad encoder data. Recovery requires inspection and a fresh
user-operated launch; queued PWM is never replayed after reconnect. Encoder steps
are full quadrature cycles (four edges), retaining the old `counts_per_rev: 230`
convention; actual direction/resolution/calibration must be measured again.
LED output expires independently after one second without refresh.

## User-operated acceptance sequence

1. Keep motor power disconnected. Verify supply rails, pin labels, pull-downs,
   level translation, shared ground and encoder/LED circuit specifications.
2. Resolve base firmware/Router compatibility and provision the VENTUNO sketch
   through the supported board procedure. Confirm it survives Linux reboot and
   exposes protocol-1 status before any robot launch.
3. Verify external LED operation with motors disabled. Hand-turn each track and
   inspect encoder counts/directions; stationary counts must stay stable.
4. Raise the tracks, attach motor power with a disconnect within reach, and use
   your foreground launch terminal. Check zero at startup, forward/reverse and
   disable on command expiry, Router loss, Linux process loss and MCU reset.
   Measure stopping latency; check that restoring communications does not move it.
5. Recheck counts per revolution, left/right inversion, distance scales and turn
   calibration before ground driving, mapping or navigation.

All five steps remain physically pending. The agent has performed build and
hardware-free tests only. Mac/Foxglove, controller and complete audio acceptance
are covered by the migration's final integration phase.
