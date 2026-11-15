"""Answer camera questions with the latest ROS frame and the local GenieX VLM."""

from __future__ import annotations

import asyncio
import base64
import re
import threading
import time

from openai import AsyncOpenAI
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from strands import tool

_CAMERA_QUESTION = re.compile(
    r"\b(?:what (?:can|do) you see|what(?: is|'s) in front of you|"
    r"look (?:around|at (?:this|that|the camera|the image|what is in front of you))|"
    r"what(?: is|'s) (?:in|on) (?:the|your) (?:camera|image|frame)|"
    r"(?:use|check|inspect|describe) (?:the|your) (?:camera|image|frame))\b",
    re.IGNORECASE,
)
_MAX_FRAME_BYTES = 4 * 1024 * 1024


def is_camera_question(text: str) -> bool:
    return bool(_CAMERA_QUESTION.search(text.replace("’", "'")))


def _image_format(data: bytes) -> str | None:
    if data.startswith(b"\xff\xd8\xff"):
        return "jpeg"
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "png"
    if data.startswith(b"RIFF") and data[8:12] == b"WEBP":
        return "webp"
    return None


class VisionController:
    """Keep a bounded, recent camera snapshot for read-only questions."""

    def __init__(
        self,
        ros_node,
        *,
        topic: str,
        local_base_url: str,
        local_model: str,
        enabled: bool = True,
        frame_timeout_seconds: float = 3.0,
    ):
        self._local_base_url = local_base_url
        self._local_model = local_model
        self._node = ros_node
        self._topic = topic
        self.enabled = enabled
        self._frame_timeout_seconds = frame_timeout_seconds
        self._condition = threading.Condition()
        self._latest_frame: CompressedImage | None = None
        self._latest_frame_time = 0.0

        self._subscription = None
        if self.enabled:
            self._subscription = ros_node.create_subscription(
                CompressedImage,
                topic,
                self._on_frame,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )

    def _on_frame(self, msg: CompressedImage) -> None:
        with self._condition:
            self._latest_frame = msg
            self._latest_frame_time = time.monotonic()
            self._condition.notify_all()

    def _wait_for_frame(self) -> CompressedImage | None:
        with self._condition:
            received = self._condition.wait_for(
                lambda: (
                    self._latest_frame is not None
                    and time.monotonic() - self._latest_frame_time <= self._frame_timeout_seconds
                ),
                timeout=self._frame_timeout_seconds,
            )
            return self._latest_frame if received else None

    async def inspect_camera_view(self, question: str = "What can you see?") -> str:
        if not self.enabled:
            return "I can't inspect the camera in this session."

        frame = await asyncio.to_thread(self._wait_for_frame)
        if frame is None:
            self._node.get_logger().warn(f"No recent camera frame on {self._topic}")
            return "I haven't received a recent camera frame."
        if not 0 < len(frame.data) <= _MAX_FRAME_BYTES:
            return "The latest camera frame is empty or too large to inspect."

        image_bytes = bytes(frame.data)
        image_format = _image_format(image_bytes)
        if image_format is None:
            return "I can't read the format of the latest camera frame."
        encoded = base64.b64encode(image_bytes).decode("ascii")
        prompt = (
            "You are looking through a robot camera. "
            "Answer the user's visual question briefly and concretely. "
            "Mention uncertainty when the image is unclear. "
            f"Question: {question}"
        )
        try:
            async with AsyncOpenAI(
                base_url=self._local_base_url,
                api_key="local-no-auth",
                timeout=30,
                max_retries=0,
            ) as client:
                result = await client.chat.completions.create(
                    model=self._local_model,
                    messages=[
                        {
                            "role": "user",
                            "content": [
                                {"type": "text", "text": prompt},
                                {
                                    "type": "image_url",
                                    "image_url": {
                                        "url": f"data:image/{image_format};base64,{encoded}"
                                    },
                                },
                            ],
                        }
                    ],
                    max_tokens=300,
                    temperature=0.2,
                )
        except Exception as exc:
            self._node.get_logger().warn(f"GenieX vision call failed: {type(exc).__name__}: {exc}")
            return "I couldn't analyse the latest camera frame."
        if result.choices and (text := result.choices[0].message.content):
            return text.strip() or "The local vision model returned no description."
        return "The local vision model returned no description."

    def make_tools(self) -> list:
        @tool
        async def inspect_camera_view(question: str = "What can you see?") -> str:
            """Answer a visual question using the latest camera frame from the robot."""
            return await self.inspect_camera_view(question)

        return [inspect_camera_view] if self.enabled else []
