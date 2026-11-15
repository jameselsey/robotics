#!/usr/bin/env python3
"""Opt-in live fixture check. Sends audio/text to the specified local services.

Does not start services, ROS, robot tools, microphone capture or speaker playback.
Run inside the ROS checks image, with an explicitly selected WAV mounted read-only.
"""

import argparse
import asyncio
import subprocess
from types import SimpleNamespace

import httpx
from senses.activity_tracker import ActivityTracker
from senses.local_backend import API, LocalASR, create_local_agent, stream_sentences


async def check(options):
    pcm = subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-i",
            options.audio,
            "-f",
            "s16le",
            "-ar",
            "16000",
            "-ac",
            "1",
            "pipe:1",
        ],
        check=True,
        capture_output=True,
        timeout=20,
    ).stdout
    if not pcm or len(pcm) > 16000 * 2 * 30:
        raise ValueError("Select a nonempty audio fixture no longer than 30 seconds")

    async def frames():
        for start in range(0, len(pcm), 640):
            yield pcm[start : start + 640].ljust(640, b"\0")
            await asyncio.sleep(0.02)
        for _ in range(40):
            yield b"\0" * 640
            await asyncio.sleep(0.02)

    async with LocalASR(options.speech_url) as asr:
        text = await asyncio.wait_for(asr.listen(frames(), ActivityTracker()), 45)
        if not text:
            raise RuntimeError("No fixture transcript returned")
        print(f"Persistent ASR passed: {len(text)} transcript characters", flush=True)
    settings = SimpleNamespace(
        geniex_base_url=options.geniex_url,
        geniex_model=options.model,
        max_tokens=64,
        local_tools_enabled=False,
        local_tool_prompt_mode="qwen3",
    )
    agent = create_local_agent(settings, [])  # No real or simulated robot tools attached.
    counts = []
    async with httpx.AsyncClient(timeout=60) as http:

        async def synthesize(phrase):
            async with http.stream(
                "POST",
                options.tts_url.rstrip("/") + API + "/tts/synthesize",
                json=dict(
                    text=phrase,
                    model="piper-tts-en",
                    voice="default",
                    language="en",
                    sample_rate=22050,
                    keep_alive=True,
                ),
            ) as response:
                response.raise_for_status()
                size = 0
                async for chunk in response.aiter_bytes(chunk_size=4096):
                    size += len(chunk)
                    if size > 22050 * 2 * 30:
                        raise ValueError("TTS reply too large")
                if not size or size % 2:
                    raise ValueError("Invalid TTS PCM")
                counts.append(size)

        reply = await asyncio.wait_for(
            stream_sentences(
                agent.stream_async("What is two plus two? Answer in one short sentence."),
                synthesize,
                lambda _: None,
            ),
            90,
        )
    print(
        f"Streamed LLM and sentence TTS passed: {len(reply)} characters, {len(counts)} phrases, {sum(counts)} PCM bytes. No audio device opened."
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audio", required=True)
    parser.add_argument("--speech-url", default="http://127.0.0.1:18085")
    parser.add_argument("--tts-url", default="http://127.0.0.1:18086")
    parser.add_argument("--geniex-url", default="http://127.0.0.1:28181/v1")
    parser.add_argument("--model", default="qualcomm/Qwen3-VL-4B-Instruct")
    options = parser.parse_args()
    print(
        f"Live fixture destinations: ASR={options.speech_url}, TTS={options.tts_url}, GenieX={options.geniex_url}",
        flush=True,
    )
    asyncio.run(check(options))
