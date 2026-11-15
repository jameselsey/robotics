"""Bounded callback audio with deterministic stream teardown on cancellation."""

import asyncio
import audioop
import threading
from collections import deque

import pyaudio


class LocalAudio:
    def __init__(self, pa, input_device, output_device, led):
        self.pa, self.input_device, self.output_device, self.led = (
            pa,
            input_device,
            output_device,
            led,
        )

    async def capture(self, on_ready=None):
        loop = asyncio.get_running_loop()
        chunks = asyncio.Queue(maxsize=8)
        overflow = False
        closing = False
        accepting = on_ready is None

        def enqueue(data):
            nonlocal overflow
            if closing or not accepting:
                return
            try:
                chunks.put_nowait(data)
            except asyncio.QueueFull:
                overflow = True

        def callback(data, count, timing, status):
            nonlocal overflow
            if not accepting:
                return (None, pyaudio.paContinue)
            if status:
                overflow = True
            loop.call_soon_threadsafe(enqueue, data)
            return (None, pyaudio.paContinue)

        stream = self.pa.open(
            format=pyaudio.paInt16,
            channels=1,
            rate=16000,
            input=True,
            input_device_index=self.input_device,
            frames_per_buffer=320,
            stream_callback=callback,
        )
        try:
            if on_ready is not None:
                await on_ready()
                accepting = True
            while True:
                chunk = await asyncio.wait_for(chunks.get(), 3)
                if overflow:
                    raise RuntimeError("Microphone overflow; utterance discarded")
                yield chunk
        finally:
            closing = True
            stream.stop_stream()
            stream.close()

    async def play(self, source, rate, max_bytes):
        source_rate = rate
        if self.output_device is not None:
            rate = int(self.pa.get_device_info_by_index(self.output_device)["defaultSampleRate"])
        resample_state = None
        input_pending = b""
        frames = deque()
        lock = threading.Lock()
        frame_bytes = int(rate * 0.02) * 2
        finishing = False
        remaining = b""
        total = 0

        def callback(data, count, timing, status):
            wanted = count * 2
            with lock:
                pcm = frames.popleft() if frames else b""
                done = finishing and not frames and not pcm
            self.led.audio_bytes(pcm)
            return (pcm.ljust(wanted, b"\0"), pyaudio.paComplete if done else pyaudio.paContinue)

        def open_output():
            return self.pa.open(
                format=pyaudio.paInt16,
                channels=1,
                rate=rate,
                output=True,
                output_device_index=self.output_device,
                frames_per_buffer=frame_bytes // 2,
                stream_callback=callback,
            )

        try:
            stream = open_output()
        except OSError as exc:
            if exc.errno != pyaudio.paDeviceUnavailable:
                raise
            # Retry once before consuming PCM, so audio cannot be replayed.
            await asyncio.sleep(0.1)
            stream = open_output()
        try:
            async for chunk in source:
                total += len(chunk)
                if total > max_bytes:
                    raise ValueError("TTS audio exceeds duration limit")
                input_pending += chunk
                aligned = len(input_pending) // 2 * 2
                chunk, input_pending = input_pending[:aligned], input_pending[aligned:]
                if rate != source_rate:
                    chunk, resample_state = audioop.ratecv(
                        chunk, 2, 1, source_rate, rate, resample_state
                    )
                remaining += chunk
                while len(remaining) >= frame_bytes:
                    while len(frames) >= 8:
                        await asyncio.sleep(0.01)
                    with lock:
                        frames.append(remaining[:frame_bytes])
                    remaining = remaining[frame_bytes:]
            if not total or input_pending:
                raise ValueError("Invalid TTS PCM response")
            if remaining:
                while len(frames) >= 8:
                    await asyncio.sleep(0.01)
                with lock:
                    frames.append(remaining)
            finishing = True
            while stream.is_active():
                await asyncio.sleep(0.01)
        finally:
            stream.stop_stream()
            stream.close()
            self.led.off()
