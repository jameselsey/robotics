# Camera and visual questions

The Brio webcam supplies video and the microphone. Full robot launch includes
camera capture; bench voice disables camera and vision.

```mermaid
flowchart LR
    USB[USB camera] --> V[v4l2_camera]
    V --> Raw["/image_raw/compressed"]
    Raw --> Throttle[topic_tools throttle: 3 Hz]
    Throttle --> Viz["/image_viz/compressed"]
    Viz --> Fox[Foxglove image panel]
    Viz --> Tool[Latest-frame vision tool]
    Tool --> Model[Local GenieX or cloud Nova Lite]
```

Set the host camera path with `CAMERA_DEVICE` in `.env`; the hardware overlay maps
it to `/dev/video0` in ROS. [eyes.launch.py](../src/senses/launch/eyes.launch.py)
owns capture/throttling; [bringup](../src/bringup/launch/all.launch.py) owns the
Foxglove whitelist. Compressed transport plugins are installed in the image.

`inspect_camera_view` answers a question using a recent compressed still frame.
Local mode sends the image to GenieX; Nova uses Bedrock Nova Lite. It reports an
error if no fresh frame is available. It is still-frame Q&A, not continuous video
analysis. Local inspection is available only after the local tool gate is enabled
and passes its runtime probe; see [voice](VOICE.md#strands-and-robot-tools).

Try “What can you see?” after checking the image in Foxglove. Actual VENTUNO
camera/vision and Mac rendering acceptance are pending [connected-hardware checks](ACCEPTANCE.md).
