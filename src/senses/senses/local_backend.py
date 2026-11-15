"""Local half-duplex voice: persistent Whisper, streamed GenieX and sentence Piper.

The microphone is closed before generation/playback. All network requests, queues,
utterances and replies are bounded. This module never opens devices on import.
"""

import asyncio
import base64
import json
import logging
import os
import re
import time

import httpx
import numpy as np
import websockets

from senses.voice_prompt import SYSTEM_PROMPT

API = "/audio-analytics/v1/api"


def close_unused_warm_session(url):
    session = os.environ.pop("LOCAL_ASR_SESSION_ID", None)
    if session:
        response = httpx.post(
            url.rstrip("/") + API + "/transcriptions/close",
            json={"session_id": session},
            timeout=10,
        )
        response.raise_for_status()


class LocalASR:
    def __init__(self, url, silence_ms=600, http=None, connect=websockets.connect, session=None):
        self.url = url.rstrip("/")
        self.silence_ms = silence_ms
        self.http = http or httpx.AsyncClient(timeout=httpx.Timeout(30, connect=5))
        self.own_http = http is None
        self.connect = connect
        self.session = session
        self.ws = None

    async def __aenter__(self):
        parameters = json.dumps(
            [
                {"key": k, "value": str(v)}
                for k, v in dict(
                    sampling_rate=16000, channels=1, format="pcm_s16le", vad=self.silence_ms
                ).items()
            ]
        )
        try:
            if self.session is None:
                response = await self.http.post(
                    self.url + API + "/transcriptions/create",
                    json=dict(
                        model="whisper-small-quantized",
                        stream=True,
                        language="en",
                        keep_alive=True,
                        parameters=parameters,
                    ),
                )
                response.raise_for_status()
                self.session = response.json()["session_id"]
            if not isinstance(self.session, str) or not self.session:
                raise ValueError("Malformed ASR session identity")
            self.ws = await self.connect(
                self.url.replace("http://", "ws://", 1).replace("https://", "wss://", 1)
                + "/stream",
                open_timeout=5,
                close_timeout=2,
                max_size=1024 * 1024,
                max_queue=8,
            )
            hello = json.loads(await asyncio.wait_for(self.ws.recv(), 5))
            if hello.get("state") != "connection_established":
                raise RuntimeError("Unexpected ASR handshake")
            return self
        except BaseException:
            await self.__aexit__(None, None, None)
            raise

    async def __aexit__(self, exc_type, exc, traceback):
        try:
            if self.ws is not None:
                await asyncio.wait_for(self.ws.close(), 3)
        finally:
            try:
                if self.session is not None:
                    response = await self.http.post(
                        self.url + API + "/transcriptions/close",
                        json={"session_id": self.session},
                        timeout=10,
                    )
                    response.raise_for_status()
            except Exception as cleanup_error:
                if exc_type is None:
                    raise
                logging.getLogger(__name__).warning("ASR cleanup also failed: %s", cleanup_error)
            finally:
                self.session = self.ws = None
                if self.own_http:
                    await self.http.aclose()

    async def listen(self, source, activity, threshold=350, max_seconds=30):
        active = False
        started = time.monotonic()

        async def send(chunk):
            await self.ws.send(
                json.dumps(
                    dict(
                        message_type="transcriptions_session_audio",
                        message_source="audio_analytics_api",
                        session_id=self.session,
                        type="input_audio",
                        data=base64.b64encode(chunk).decode(),
                    )
                )
            )

        async def capture():
            nonlocal active
            # Native ASR VAD decides the end of a turn. An RMS cutoff can mistake
            # microphone startup noise for speech and stop before the user speaks.
            async for chunk in source:
                if len(chunk) != 640:
                    raise ValueError("ASR requires 20 ms mono S16LE frames at 16 kHz")
                values = np.frombuffer(chunk, dtype="<i2").astype(np.float64)
                loud = float(np.sqrt(np.mean(values * values))) >= threshold
                if loud:
                    activity.mark()
                active = True
                await send(chunk)
                if time.monotonic() - started >= max_seconds:
                    break
            if not active:
                raise RuntimeError("Microphone ended before audio")
            for _ in range(750):
                await send(b"\0" * 640)
                await asyncio.sleep(0.02)
            raise TimeoutError(
                "ASR returned no final transcript after audio and 15 seconds of silence"
            )

        async def receive():
            while True:
                event = json.loads(await self.ws.recv())
                if event.get("session_id") not in {None, self.session}:
                    continue
                if event.get("type") == "error" or event.get("error"):
                    raise RuntimeError("ASR error: " + str(event)[:500])
                if active and event.get("type") == "transcript.text.done":
                    text = event.get("text", "").strip()
                    if len(text) > 8000:
                        raise ValueError("ASR transcript too large")
                    return text

        sender, receiver = asyncio.create_task(capture()), asyncio.create_task(receive())
        try:
            done, _ = await asyncio.wait({sender, receiver}, return_when=asyncio.FIRST_COMPLETED)
            if receiver in done:
                return receiver.result()
            await sender
            return await asyncio.wait_for(receiver, 5)
        finally:
            sender.cancel()
            receiver.cancel()
            await asyncio.gather(sender, receiver, return_exceptions=True)
            await source.aclose()


async def stream_sentences(events, speak, publish, max_chars=8000):
    """Bounded producer/consumer; cancellation or either failure joins both tasks."""
    phrases = asyncio.Queue(maxsize=4)
    full = ""

    async def generate():
        nonlocal full
        pending = ""
        async for event in events:
            text = event.get("data")
            if not isinstance(text, str) or not text:
                continue
            full += text
            if len(full) > max_chars:
                raise ValueError("Local reply exceeded character limit")
            publish({"role": "assistant", "text": full, "is_final": False})
            pending += text
            while match := re.search(r"[.!?][\"']?(?=\s)", pending):
                end = match.end()
                phrase, pending = pending[:end].strip(), pending[end:].lstrip()
                if phrase:
                    await phrases.put(phrase)
            # Keep a long punctuation-free reply from becoming one unbounded TTS request.
            if len(pending) > 300:
                end = pending.rfind(" ", 0, 300)
                end = end if end > 0 else 300
                await phrases.put(pending[:end].strip())
                pending = pending[end:].lstrip()
        if pending.strip():
            await phrases.put(pending.strip())
        await phrases.put(None)
        publish({"role": "assistant", "text": full, "is_final": True})

    async def playback():
        while (phrase := await phrases.get()) is not None:
            await speak(phrase)

    tasks = [asyncio.create_task(generate()), asyncio.create_task(playback())]
    try:
        await asyncio.gather(*tasks)
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await events.aclose()
    return full


async def verify_structured_tools(settings):
    """Only a real API tool_calls response can unlock robot tools; prose never can."""
    from openai import AsyncOpenAI

    from senses.geniex_model import render_tool_prompt

    schema = {
        "type": "function",
        "function": {
            "name": "migration_probe",
            "description": "Harmless test, returning value unchanged",
            "parameters": {
                "type": "object",
                "properties": {"value": {"type": "integer"}},
                "required": ["value"],
                "additionalProperties": False,
            },
        },
    }
    async with AsyncOpenAI(
        base_url=settings.geniex_base_url, api_key="local-no-auth", timeout=20, max_retries=0
    ) as client:
        request = dict(
            model=settings.geniex_model,
            messages=[
                {
                    "role": "user",
                    "content": "Call migration_probe with value 7. Do not answer in text.",
                }
            ],
            tools=[schema],
            max_tokens=128,
            temperature=0,
        )
        result = await client.chat.completions.create(
            **render_tool_prompt(request, settings.local_tool_prompt_mode)
        )
    calls = result.choices[0].message.tool_calls
    if (
        not calls
        or len(calls) != 1
        or calls[0].function.name != "migration_probe"
        or json.loads(calls[0].function.arguments) != {"value": 7}
    ):
        raise RuntimeError("GenieX structured-tool probe failed; robot tools remain unavailable")


def create_local_agent(settings, tools, logger=None):
    from strands import Agent

    from senses.geniex_model import create_model

    # Motion tools remain unavailable until a harmless structured-tool probe has
    # passed for this exact server/model. Text is never parsed as a tool call.
    return Agent(
        model=create_model(
            tool_prompt_mode=settings.local_tool_prompt_mode,
            logger=logger,
            client_args={
                "base_url": settings.geniex_base_url,
                "api_key": "local-no-auth",
                "timeout": 60,
                "max_retries": 0,
            },
            model_id=settings.geniex_model,
            params={"max_tokens": settings.max_tokens, "temperature": 0.3},
        ),
        tools=tools if settings.local_tools_enabled else [],
        system_prompt=(
            SYSTEM_PROMPT
            if settings.local_tools_enabled
            else "You are R2, a voice assistant. Answer directly in brief, spoken-friendly sentences. "
            "Robot tools are unavailable. For movement, camera, map or navigation requests, "
            "say you cannot do that in this session and never claim a physical action occurred."
        ),
        callback_handler=None,
    )


async def local_session(node, stop_event, tools):
    import pyaudio

    from senses.activity_tracker import ActivityTracker
    from senses.audio_feedback import play_sound_with_led
    from senses.conversation_session import run_session
    from senses.local_audio import LocalAudio
    from senses.vision_tools import is_camera_question

    settings = node.config
    activity = ActivityTracker()
    audio = LocalAudio(node.pa, node.input_device, node.output_device, node.led)

    def publish_reply(transcript):
        node._publish_transcript(transcript)
        if transcript.get("is_final"):
            node.get_logger().info(f"Local assistant reply: {transcript['text']}")

    async def acknowledge_ready():
        node.get_logger().info(
            "Local voice: ASR connected and microphone open; acknowledging readiness..."
        )
        playback = asyncio.create_task(
            asyncio.to_thread(
                play_sound_with_led,
                node,
                node.led,
                node.sound_path,
                "wake",
                node.pa,
                node.output_device,
            )
        )
        try:
            await asyncio.shield(playback)
        except asyncio.CancelledError:
            # Finish releasing the speaker before wake detection takes audio back.
            await playback
            raise
        activity.mark()
        node.get_logger().info("Local voice: listening for your question...")

    async def speak(text, http):
        spoken_text = text.replace("’", "'").replace("‘", "'")
        node.get_logger().info(f"Local voice: synthesizing and playing reply: {spoken_text!r}")
        async with http.stream(
            "POST",
            settings.tts_url.rstrip("/") + API + "/tts/synthesize",
            json=dict(
                text=spoken_text,
                model="piper-tts-en",
                voice="default",
                language="en",
                sample_rate=22050,
                keep_alive=True,
            ),
        ) as response:
            response.raise_for_status()

            async def pcm_source():
                async for chunk in response.aiter_bytes(chunk_size=4096):
                    activity.mark()
                    yield chunk

            await audio.play(pcm_source(), rate=22050, max_bytes=22050 * 2 * 30)
        activity.mark()

    spoken_stop = False

    async def camera_events(text):
        node.get_logger().info("Local voice: inspecting camera with GenieX...")
        yield {"data": await node._vision.inspect_camera_view(text)}

    async def run():
        nonlocal spoken_stop
        if settings.local_tools_enabled:
            await verify_structured_tools(settings)
        agent = create_local_agent(settings, tools, node.get_logger())
        node.get_logger().info("Local voice: opening ASR session...")
        async with (
            LocalASR(
                settings.speech_url, session=os.environ.pop("LOCAL_ASR_SESSION_ID", None)
            ) as asr,
            httpx.AsyncClient(timeout=httpx.Timeout(60, connect=5)) as http,
        ):
            first_turn = True
            while not stop_event.is_set():
                if not first_turn:
                    node.get_logger().info("Local voice: listening for your question...")
                try:
                    text = await asr.listen(
                        audio.capture(on_ready=acknowledge_ready if first_turn else None), activity
                    )
                    first_turn = False
                except Exception as error:
                    raise RuntimeError(
                        f"Local ASR capture/transcription failed: {type(error).__name__}: {error}"
                    ) from error
                if not text:
                    continue
                if text.strip().lower().rstrip(".!?") in {
                    "go to sleep",
                    "stop listening",
                    "that's all",
                }:
                    node._publish_transcript({"role": "user", "text": text, "is_final": True})
                    spoken_stop = True
                    stop_event.set()
                    return
                node._publish_transcript({"role": "user", "text": text, "is_final": True})
                node.get_logger().info(f"Local ASR transcript: {text}")
                node.get_logger().info("Local voice: generating reply...")
                events = (
                    camera_events(text)
                    if node._vision.enabled and is_camera_question(text)
                    else agent.stream_async(text)
                )
                # Microphone capture is closed by listen() before any playback.
                try:
                    reply = await asyncio.wait_for(
                        stream_sentences(
                            events,
                            lambda phrase: speak(phrase, http),
                            publish_reply,
                        ),
                        90,
                    )
                except OSError as exc:
                    if exc.errno != pyaudio.paDeviceUnavailable:
                        raise
                    node.get_logger().warn("Local voice: speaker unavailable; reply skipped")
                    activity.mark()
                    continue
                if not reply.strip():
                    node.get_logger().warn("Local voice: no reply text to send to Piper")
                # Bound history across lengthy conversations; tools remain attached.
                if len(agent.messages) > 24:
                    agent.messages.clear()

    async def heartbeat():
        while not stop_event.is_set():
            await asyncio.sleep(max(1, settings.session_heartbeat_seconds))
            node.get_logger().debug(f"Local voice idle={activity.idle_seconds():.1f}s")

    async def play_stop_cue(run_task):
        if not spoken_stop:
            # A controller stop can arrive with the microphone or speaker still open.
            await asyncio.gather(run_task, return_exceptions=True)
        await asyncio.to_thread(
            play_sound_with_led,
            node,
            node.led,
            node.stop_sound_path,
            "stop",
            node.pa,
            node.output_device,
        )

    return await run_session(
        run(),
        stop_event=stop_event,
        activity=activity,
        idle_timeout_seconds=settings.idle_timeout_seconds,
        max_session_seconds=settings.max_session_seconds,
        heartbeat=heartbeat(),
        logger=node.get_logger(),
        poll_interval=0.05,
        on_stop_requested=play_stop_cue,
    )
