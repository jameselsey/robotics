# Camera and visual questions

The Brio webcam supplies video and the microphone. Full robot launch includes
camera capture. Normal bench mode enables the camera. Use `make launch-bench-audio` for voice without it.

With motor power disconnected and the [robot firmware](VENTUNO_WIRING.md#firmware-and-safety-contract) installed, run this from your VENTUNO SSH terminal:

```bash
CAMERA_DEVICE=/dev/video0 make launch-bench
```

This adds the selected camera to the bench. Only the LED relay has Router access. Drive, LiDAR, controller and
navigation remain disabled. Set `CAMERA_DEVICE` to the actual capture device
when it differs from `/dev/video0`.

```mermaid
flowchart LR
    USB[USB camera] --> V[v4l2_camera]
    V --> Raw["/image_raw/compressed"]
    Raw --> Throttle[topic_tools throttle: 3 Hz]
    Throttle --> Viz["/image_viz/compressed"]
    Viz --> Fox[Foxglove image panel]
    Viz --> Tool[Latest-frame vision tool]
    Tool --> Model[GenieX Qwen3-VL]
```

Set the host camera path with `CAMERA_DEVICE` in `.env`; the hardware overlay maps
it to `/dev/video0` in ROS. [eyes.launch.py](../src/senses/launch/eyes.launch.py)
owns capture/throttling; [bringup](../src/bringup/launch/all.launch.py) owns the
Foxglove whitelist. Compressed transport plugins are installed in the image.

An explicit visual question such as “What can you see?” sends one recent
compressed frame and the question to the local GenieX Qwen3-VL endpoint. If the
frame is missing or stale, the voice agent reports that it cannot see. A visual
question can use the read-only camera path independently of movement and
navigation tools. When structured Strands tools are enabled, the agent can also
call `inspect_camera_view`.

Check the image in Foxglove, ask “What can you see?”, then confirm that the
description matches the scene. Record the result in [acceptance](ACCEPTANCE.md).
