# VENTUNO motor, encoder, LED and IMU wiring

Use the signal map below and the [ten-pin IMU wiring table](IMU.md#pcb-wiring)
for the robot firmware and shield.
The Arduino labels and STM32 ports were checked against the sketch, the pinned
Zephyr core and the official pinout. The operator observed D11 feedback, left
motor rotation in both directions and left encoder counts on the bench.
**Right-side operation, connector polarity and electrical margins remain unverified.**
See the [physical test record](ACCEPTANCE.md#record-physical-results).

## Which processor does what?

Linux runs ROS, command mixing, calibrated encoder odometry, navigation and voice
in containers. The STM32 sketch produces PWM, counts encoder transitions and drives
the external LED. Arduino Router Bridge carries named RPC calls through the host
`/var/run/arduino-router.sock`; Docker receives that socket, not the Pi GPIO device.
The host Router and MCU base firmware remain board prerequisites.

## Orientation and assignments

![Top-view locator and 40-pin HAT header pinout](../img/ventuno-q-headers.svg)

![Signal jumpers to the two drivers, the two encoders and the LED stage](../img/ventuno-q-jumpers.svg)

The diagrams show the selected signal routing. Driver logic VCC, encoder VCC
and LED power each depend on the actual module or circuit.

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
the PDF labels it PWM but the core's PWM GPIO list omits PB12. Reserve the
SDA/SCL pair for the IMU. See the [shield routing notes](#future-jst-shield)
for the D20/D21 numbering discrepancy. Left encoder interrupts produced counts. Maximum rate,
repeatability and right encoder operation still need testing.
The four encoder inputs use distinct STM32 EXTI lines (11, 10, 0 and 6), avoiding
same-line conflicts. D0/D1's UART roles are free because Router uses internal USB
CDC, not those header pins. D11 supplies one common brightness channel for the
external lights through their driver; separate light channels are not implemented.
Do not attach SPI hardware while D11 is used for LED output, or serial hardware
while D0/D1 are used for encoders.

## Harness and power boundaries

- On each eight-pin driver header, use the four control inputs in the table
  plus logic VCC and GND. Leave both current-sense outputs (`R_IS`, `L_IS`)
  unconnected. These are separate from the motor encoder. Match printed
  labels on each board before assigning any connector cavity numbers.
- The operator used 5 V for BTS7960 logic and reported 3.3 V for the left
  encoder. The encoder needs a steady rail independent of LED brightness.
  Treat those as bench observations until verified at the actual connectors.
- The bench supply switch also energizes the 12 V motor circuit. Provide an
  independent motor supply disconnect for encoder-only testing. With all
  power off, isolate both drivers' motor supply feeds before restoring sensor
  power. Confirm the motor feeds are dead before touching wheels. Keep the
  motor supply (B+/B−) and motor leads (M+/M−) off the shield.
- One nonzero drive command asserts **both** enable outputs in this sketch.
  Each side has a separate enable wire, but software does not isolate a side.
  Keep unused drivers physically disconnected during single-side work.
- Reseat and secure the intermittent left encoder connection with all power
  removed. Verify VCC, GND, A and B end to end, including mating orientation.
  Reversing A/B changes the count sign. Never swap supply polarity to diagnose
  missing counts.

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
make firmware-build
```

Core 1.0.0 supports `arduino:zephyr:ventunoq:wait_linux_boot=no`. Immediate startup
sets output enables/PWM LOW before waiting for Router, so no App/Linux boot signal
is needed to start the sketch. Builds use the pinned sketch profile in the ignored
build directory; the host App CLI/core is not upgraded. Build output includes an
artifact/source hash manifest and the resolved vendor properties.

```bash
# Verify hashes and show the upload recipe; performs no flash.
make firmware-check
# Explicit provisioning only while MCU headers and motor power are disconnected.
make firmware-upload DISCONNECTED_HARDWARE=1
```

The provisioner uses the pinned `remoteocd` local recipe, verifies/flashes the
matching VENTUNO base loader and sketch as needed, and resets the MCU. The release
recipe places the sketch at `0x08100000`; use the resolved recipe rather than
hand-entering addresses from another core revision. It rejects changed artifacts,
wrong-board builds, a running robotics launch/shared lock, or a default Arduino
App that could overwrite the sketch. It then checks protocol-1 idle status through
the existing Router. No ROS/App launch or service restart is part of provisioning.

On this board, upload and an independent MCU reset succeeded; boot identity changed
and status returned `session=0`, zero encoder counts, `enabled=false`, and no fault.
The installed OpenOCD emitted target-event/adapter-speed warnings while returning
success; actual Router status confirms the sketch runs. A full Linux reboot/power
cycle remains user-operated phase-5 acceptance. There is currently no default App.
Starting any other sketch/App can replace this firmware; re-provision before robot
use if protocol readiness fails.

RPC names match exactly: `robot_begin`, `robot_state`, `robot_drive`, `robot_stop`,
`robot_led` and the optional [`robot_imu` preview](IMU.md). Status has protocol version 1,
random boot identity, session identity,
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

## Future JST shield

Start from the signal table above. Use stackable UNO-footprint headers and
mark occupied nets. Pass-through sockets share the existing signals. Leave
D10, D12 and D13 available for experimentation. None is listed for hardware
PWM on this core. Two lights can share the D11 control signal through a
suitably rated driver if they always dim together. Independent brightness
requires a separate PWM solution.

Route the [IMU breakout](IMU.md#pcb-wiring) to the MCU digital header.
**NCS goes to the VENTUNO Q 3.3 V power pin** for the 3.3 V I²C design.
Verify the breakout supply and I/O voltage separately. Arduino's pinout shows SCL on PH11
(D21) and SDA on PH12 (D20), while the pinned core lists PH11 as D20 and
PH12 as D21. The pinned Wire bus uses I2C4. Verify the physical nets, pull-ups and
breakout supply before routing. Do not assume the classic UNO A4/A5 layout.
Keep Qwiic accessible. The bench module reported ID 0x70 and streamed data
on Wire. The custom PCB and electrical margins remain unverified.

Plan for separate keyed, silkscreened connectors for left and right driver
logic, left and right encoders, and the LED stage. Include ground at each
connector and label the verified supply voltage where a connector carries power.
Keep battery and motor current on the external BTS7960 wiring.

Before fixing connector pin order or routing the PCB, inspect the existing
harnesses, verify the BTS7960 input buffer and encoder supply, and scope the
PWM, enable and encoder signals. Add the required level translation and
default-low enable pull-downs to the shield, with test pads on both enable
lines and the four PWM nets. Use Arduino's
[mechanical CAD and STEP files](https://docs.arduino.cc/hardware/ventuno-q)
for the header footprint, heatsink and fan clearance, mounting holes and cable
exits. Check a 1:1 fit template before ordering a prototype.

## User-operated acceptance sequence

Follow the [acceptance checklist](ACCEPTANCE.md) for the test order, measured
results and outstanding checks. Complete electrical verification before
powered motor testing.
