# How R2 works

R2 has two processors with different jobs. **Linux runs the application; the STM32
runs the time-sensitive hardware interface.** Docker keeps ROS and AI dependencies
out of the board's host Python environment.

```mermaid
flowchart LR
    Xbox[Xbox controller] --> ROS[ROS 2 Jazzy container]
    Camera[USB camera] --> ROS
    Lidar[USB LiDAR] --> ROS
    Mic[Brio microphone] --> ROS
    ROS --> Speaker[USB speaker]
    ROS <--> AI["Local AI containers<br/>Whisper · GenieX · Piper"]
    ROS <--> Router[Host Arduino Router]
    Router <--> MCU[STM32 firmware]
    MCU --> Drivers[Motor and LED drivers]
    Encoders[Wheel encoders] --> MCU
    ROS <--> Foxglove[Foxglove on your laptop]
```

The diagram above shows full robot mode. In camera bench mode, the ROS
container has no Router socket. Only the LED relay can reach Router.

## Where each part runs

| Location | Responsibility |
| --- | --- |
| Linux host | Docker, kernel/device access, Arduino Router and accelerator runtime interfaces |
| ROS container | Drive/odometry, joystick, camera/LiDAR drivers, voice agent, SLAM, Nav2 and Foxglove bridge |
| AI containers | Wake-word detection, Whisper speech recognition, GenieX local model and Piper speech synthesis |
| STM32 | Motor PWM/enables, encoder counts, LED brightness and command watchdog |
| Laptop | Foxglove visualization through `ws://<board-IP>:8765` |

The MCU is a standalone sketch, not an App Lab app. It starts from flash, initializes
outputs LOW, then waits for Router. Starting another Arduino App can replace the
sketch; [firmware provisioning](VENTUNO_WIRING.md#firmware-and-safety-contract) is
separate from ordinary ROS startup.

## From a question to an answer

![Local voice and camera data flow](../img/local-voice-flow.svg)

The ROS `voice_agent` owns the audio session and runs Strands in-process.
openWakeWord reports detection over Wyoming. Whisper returns text over a WebSocket;
the voice agent publishes `/voice_transcript` for observers and calls Strands
directly. Reply sentences go to CPU Piper over HTTP, then PCM goes to the speaker.
Neither synthesis nor model generation consumes a transcript topic.

Strands can dispatch registered tools after the structured-call probe. A camera
question uses one fresh compressed ROS frame and the same local GenieX model for
the image request. See [voice](VOICE.md) and [camera](CAMERA.md) for the tool gates
and bench workflow.

## How speech controls the bench LED

The playback callback measures the RMS amplitude of each 20 ms audio chunk.
The voice agent applies gain and smoothing from `voice_agent.yaml`, then sends
one brightness byte every 50 ms over a local Unix datagram socket. The relay
checks `robot_state` before each update and refuses active sessions, enabled
motors, faults and incompatible firmware. It calls only `robot_state` and
`robot_led`. The STM32 turns brightness into D11 PWM and clears it within
about one second if updates stop. The audio-only bench skips this path.

## From a velocity command to a map

```mermaid
flowchart LR
    Command[Joystick / Nav2 / enabled agent tool] --> Cmd["/cmd_vel"]
    Cmd --> Drive[ROS drive controller]
    Drive --> Bridge[Router RPC]
    Bridge --> Motors[MCU PWM → drivers → tracks]
    Counts[MCU encoder counts] --> Drive
    Drive --> Odom["/odom and odom → base_link"]
    Scan[LiDAR /scan] --> Localization[SLAM Toolbox or AMCL]
    Odom --> Localization
    Localization --> Map[map → odom]
    Map --> Nav[Nav2]
    Nav --> Cmd
```

Encoder counts measure movement; commanded speed is not substituted for measured
motion. Simulated IO never invents encoder motion. SLAM Toolbox owns `map → odom`
while mapping; AMCL owns it with a saved map. They must not run together as owners
of that transform.

The shared launch lock prevents concurrent robot/bench launches. Startup checks
MCU status, and command leases/watchdogs stop output when fresh commands cease.
Reset or reconnect must not replay old commands. These contracts pass isolated
checks; stopping behavior with real motors still needs [physical acceptance](ACCEPTANCE.md).

## Configuration and saved data

`.env` selects host paths, devices, ports and audio names. Package YAML owns robot
behavior and calibration. Compose mounts drive/voice/room YAML read-only under
`/config`; maps and runtime state remain writable under `runtime/` outside Git.
Source-code changes require an image rebuild. Firmware pins require a compile and
flash. See [operation](OPERATION.md#changing-settings) for the edit/relaunch rules.
