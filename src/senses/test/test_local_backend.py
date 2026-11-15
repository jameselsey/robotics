"""Local streaming/cancellation and ASR protocol using harmless fakes."""

import asyncio
import json
from types import SimpleNamespace

import pytest
from senses.local_backend import LocalASR, stream_sentences, verify_structured_tools


def test_preloaded_asr_session_connects_without_reinitialization():
    async def run():
        calls = []

        class HTTP:
            async def post(self, url, **kwargs):
                calls.append((url, kwargs["json"]))
                return SimpleNamespace(raise_for_status=lambda: None)

        class WS:
            async def recv(self):
                return json.dumps({"state": "connection_established"})

            async def close(self):
                pass

        async def connect(*args, **kwargs):
            return WS()

        async with LocalASR("http://fixture", http=HTTP(), connect=connect, session="warm"):
            assert not calls
        assert calls == [
            ("http://fixture/audio-analytics/v1/api/transcriptions/close", {"session_id": "warm"})
        ]

    asyncio.run(run())


def test_sentence_stream_preserves_decimals_and_publishes_final():
    async def run():
        async def events():
            yield {"data": "It is 3.14 metres. "}
            yield {"data": "Still stationary."}

        phrases, transcripts = [], []

        async def speak(text):
            phrases.append(text)

        result = await stream_sentences(events(), speak, transcripts.append)
        assert phrases == ["It is 3.14 metres.", "Still stationary."]
        assert transcripts[-1] == {"role": "assistant", "text": result, "is_final": True}

    asyncio.run(run())


def test_playback_failure_joins_blocked_generator_and_closes_events():
    async def run():
        closed = []

        async def events():
            try:
                for _ in range(100):
                    yield {"data": "Hello. "}
            finally:
                closed.append(True)

        async def speak(text):
            raise RuntimeError("speaker failed")

        with pytest.raises(RuntimeError, match="speaker failed"):
            await asyncio.wait_for(stream_sentences(events(), speak, lambda _: None), 1)
        assert closed == [True]

    asyncio.run(run())


def test_asr_session_teardown_on_bad_handshake():
    async def run():
        calls = []

        class HTTP:
            async def post(self, url, **kwargs):
                calls.append(url)
                return SimpleNamespace(
                    raise_for_status=lambda: None, json=lambda: {"session_id": "s1"}
                )

        class WS:
            async def recv(self):
                return json.dumps({"state": "wrong"})

            async def close(self):
                calls.append("ws.close")

        async def connect(*args, **kwargs):
            return WS()

        with pytest.raises(RuntimeError, match="handshake"):
            async with LocalASR("http://fixture", http=HTTP(), connect=connect):
                pass
        assert calls[-2:] == [
            "ws.close",
            "http://fixture/audio-analytics/v1/api/transcriptions/close",
        ]

    asyncio.run(run())


@pytest.mark.parametrize("prompt_mode", ["native", "qwen3"])
def test_structured_tool_gate_rejects_prose(monkeypatch, prompt_mode):
    class Client:
        def __init__(self, **kwargs):
            self.chat = SimpleNamespace(completions=self)

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def create(self, **kwargs):
            return SimpleNamespace(
                choices=[
                    SimpleNamespace(
                        message=SimpleNamespace(
                            tool_calls=None, content='{"name":"migration_probe","value":7}'
                        )
                    )
                ]
            )

    import openai

    monkeypatch.setattr(openai, "AsyncOpenAI", Client)
    with pytest.raises(RuntimeError, match="structured-tool probe failed"):
        asyncio.run(
            verify_structured_tools(
                SimpleNamespace(
                    geniex_base_url="http://fixture/v1",
                    geniex_model="qualcomm/Qwen3-VL-4B-Instruct",
                    local_tool_prompt_mode=prompt_mode,
                )
            )
        )


def test_cancellation_joins_playback_and_generation():
    async def run():
        closed, speaking = [], asyncio.Event()

        async def events():
            try:
                while True:
                    yield {"data": "Hello. "}
            finally:
                closed.append("generator")

        async def speak(text):
            try:
                speaking.set()
                await asyncio.Event().wait()
            finally:
                closed.append("playback")

        task = asyncio.create_task(stream_sentences(events(), speak, lambda _: None))
        await speaking.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert set(closed) == {"generator", "playback"}

    asyncio.run(run())


def test_persistent_asr_ignores_other_session_and_closes_microphone():
    async def run():
        messages, closed = [], []
        ready = asyncio.Event()

        class WS:
            async def send(self, payload):
                messages.append(json.loads(payload))
                ready.set()

            async def recv(self):
                await ready.wait()
                ready.clear()
                await asyncio.sleep(0)
                return json.dumps(
                    {"session_id": "own", "type": "transcript.text.done", "text": "hello"}
                )

        asr = LocalASR("http://fixture")
        asr.session, asr.ws = "own", WS()

        async def source():
            try:
                while True:
                    yield b"\xff\x7f" * 320
                    await asyncio.sleep(0)
            finally:
                closed.append(True)

        text = await asyncio.wait_for(asr.listen(source(), SimpleNamespace(mark=lambda: None)), 1)
        assert text == "hello" and closed == [True]
        assert all(m["session_id"] == "own" and m["type"] == "input_audio" for m in messages)
        await asr.http.aclose()

    asyncio.run(run())


def test_microphone_callback_overflow_fails_and_closes_device():
    import pyaudio
    from senses.local_audio import LocalAudio

    async def run():
        closed = []

        class Stream:
            def stop_stream(self):
                closed.append("stop")

            def close(self):
                closed.append("close")

        class PA:
            def open(self, **kwargs):
                callback = kwargs["stream_callback"]
                for _ in range(20):
                    assert callback(b"\0" * 640, 320, {}, 0)[1] == pyaudio.paContinue
                return Stream()

        audio = LocalAudio(PA(), None, None, None)
        source = audio.capture()
        with pytest.raises(RuntimeError, match="overflow"):
            await anext(source)
        assert closed == ["stop", "close"]

    asyncio.run(run())


@pytest.mark.parametrize("cancel_ack", [False, True])
def test_ready_ack_runs_after_mic_open_and_gates_ack_audio(cancel_ack):
    from senses.local_audio import LocalAudio

    async def run():
        events = []
        callback = None

        class Stream:
            def stop_stream(self):
                events.append("stop")

            def close(self):
                events.append("close")

        class PA:
            def open(self, **kwargs):
                nonlocal callback
                events.append("mic.open")
                callback = kwargs["stream_callback"]
                return Stream()

        async def ready():
            assert events == ["mic.open"]
            events.append("ack")
            for _ in range(20):
                callback(b"ack" * 200, 320, {}, 1)
            await asyncio.sleep(0)
            if cancel_ack:
                raise asyncio.CancelledError
            asyncio.get_running_loop().call_soon(callback, b"question", 320, {}, 0)

        source = LocalAudio(PA(), None, None, None).capture(on_ready=ready)
        if cancel_ack:
            with pytest.raises(asyncio.CancelledError):
                await anext(source)
        else:
            assert await anext(source) == b"question"
            await source.aclose()
        assert events == ["mic.open", "ack", "stop", "close"]

    asyncio.run(run())


def test_output_pcm_validation_closes_playback_device():
    from senses.local_audio import LocalAudio

    async def run():
        closed = []

        class Stream:
            def stop_stream(self):
                closed.append("stop")

            def close(self):
                closed.append("close")

        class PA:
            def open(self, **kwargs):
                return Stream()

        async def invalid():
            yield b"\0"  # Truncated 16-bit PCM sample.

        audio = LocalAudio(PA(), None, None, SimpleNamespace(off=lambda: closed.append("led.off")))
        with pytest.raises(ValueError, match="Invalid TTS PCM"):
            await audio.play(invalid(), 22050, 1000)
        assert closed == ["stop", "close", "led.off"]

    asyncio.run(run())


def test_usb_output_resamples_split_pcm_to_native_rate():
    import pyaudio
    from senses.local_audio import LocalAudio

    async def run():
        output = []
        opened = {}

        class Stream:
            def is_active(self):
                pcm, status = opened["stream_callback"](None, 960, {}, 0)
                output.append(pcm)
                return status == pyaudio.paContinue

            def stop_stream(self):
                pass

            def close(self):
                pass

        class PA:
            def get_device_info_by_index(self, index):
                assert index == 4
                return {"defaultSampleRate": 48000}

            def open(self, **kwargs):
                opened.update(kwargs)
                return Stream()

        async def source():
            pcm = b"\x00\x10" * 441  # 20ms at 22050Hz, split inside a sample.
            yield pcm[:101]
            yield pcm[101:]

        audio = LocalAudio(
            PA(), None, 4, SimpleNamespace(off=lambda: None, audio_bytes=lambda _: None)
        )
        await audio.play(source(), 22050, 1000)
        assert opened["rate"] == 48000
        assert opened["output_device_index"] == 4
        assert len(output[0]) == 1920
        assert output[0][:1900] == b"\x00\x10" * 950

    asyncio.run(run())


def test_asr_keeps_microphone_after_brief_startup_noise_and_quiet_gap():
    async def run():
        delivered = asyncio.Event()
        count = 0

        class WS:
            async def send(self, payload):
                nonlocal count
                count += 1
                if count == 55:
                    delivered.set()

            async def recv(self):
                await delivered.wait()
                return json.dumps({"type": "transcript.text.done", "text": "real question"})

        async def source():
            for index in range(100):
                yield (b"\xff\x7f" if index < 3 or index >= 50 else b"\0\0") * 320
                await asyncio.sleep(0)

        asr = LocalASR("http://fixture")
        asr.ws, asr.session = WS(), "own"
        try:
            assert (
                await asyncio.wait_for(asr.listen(source(), SimpleNamespace(mark=lambda: None)), 1)
                == "real question"
            )
        finally:
            await asr.http.aclose()

    asyncio.run(run())


def test_asr_cleanup_timeout_preserves_original_transcription_failure():
    async def run():
        class HTTP:
            async def post(self, *args, **kwargs):
                raise TimeoutError("cleanup timeout")

        class WS:
            async def close(self):
                pass

        asr = LocalASR("http://fixture", http=HTTP())
        asr.ws, asr.session = WS(), "own"
        await asr.__aexit__(RuntimeError, RuntimeError("original transcription failure"), None)
        assert asr.session is None and asr.ws is None

    asyncio.run(run())


def test_camera_question_routing_distinguishes_visual_and_navigation_requests():
    from senses.vision_tools import is_camera_question

    assert is_camera_question("R2, what can you see?")
    assert is_camera_question("What’s in front of you?")
    assert is_camera_question("Look at this and identify it.")
    assert not is_camera_question("Can you drive to the kitchen?")
    assert not is_camera_question("Look at the numbers and add them.")


def test_camera_uses_only_configured_geniex_and_handles_missing_frame(monkeypatch):
    from senses import vision_tools

    subscriptions, requests = [], []

    class Client:
        def __init__(self, **kwargs):
            assert kwargs["base_url"] == "http://127.0.0.1:18181/v1"
            self.chat = SimpleNamespace(completions=self)

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def create(self, **kwargs):
            requests.append(kwargs)
            return SimpleNamespace(
                choices=[SimpleNamespace(message=SimpleNamespace(content="A red box."))]
            )

    monkeypatch.setattr(vision_tools, "AsyncOpenAI", Client)
    node = SimpleNamespace(
        create_subscription=lambda *args: subscriptions.append(args),
        get_logger=lambda: SimpleNamespace(warn=lambda _: None),
    )
    options = dict(
        topic="/image_viz/compressed",
        local_base_url="http://127.0.0.1:18181/v1",
        local_model="fixture-model",
        frame_timeout_seconds=0.2,
    )
    disabled = vision_tools.VisionController(node, enabled=False, **options)
    assert (
        asyncio.run(disabled.inspect_camera_view()) == "I can't inspect the camera in this session."
    )
    assert not subscriptions and not requests and not disabled.make_tools()

    controller = vision_tools.VisionController(node, **options)
    assert subscriptions[0][1] == "/image_viz/compressed"
    assert (
        asyncio.run(controller.inspect_camera_view()) == "I haven't received a recent camera frame."
    )
    assert not requests

    async def inspect_frame():
        subscriptions[0][2](SimpleNamespace(data=b"\xff\xd8\xfffixture"))
        return await controller.inspect_camera_view("Is the box red?")

    assert asyncio.run(inspect_frame()) == "A red box."
    assert requests[0]["model"] == "fixture-model"
    content = requests[0]["messages"][0]["content"]
    assert "Is the box red?" in content[0]["text"]
    assert content[1]["image_url"]["url"] == "data:image/jpeg;base64,/9j/Zml4dHVyZQ=="
