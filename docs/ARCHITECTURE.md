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

```mermaid
sequenceDiagram
    participant U as You
    participant V as ROS voice node
    participant W as Whisper
    participant A as Strands agent
    participant G as GenieX / Qwen
    participant P as Piper
    U->>V: Say computer
    V->>W: Connect recognition and open microphone
    V-->>U: Play acknowledgement when ready
    U->>W: Ask a question through the microphone
    W->>A: Transcribed text
    A->>G: Conversation and optional tool schemas
    G->>A: Text or structured tool call
    A->>A: Execute an enabled tool and return its result
    A->>P: Answer sentences
    P->>V: PCM audio
    V-->>U: Play through USB speaker
```

Strands still orchestrates the conversation. Its default language model is now
locally hosted Qwen3-VL-4B through GenieX's OpenAI-compatible API. Whisper and Piper
also run locally. [Voice](VOICE.md) explains readiness, turn-taking and the tool gate.
Nova Sonic is an explicitly selected cloud alternative; it uses AWS credentials
and Nova Lite for camera questions.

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
