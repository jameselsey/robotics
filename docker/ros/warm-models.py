"""Load bench inference models without opening audio devices or starting ROS."""

import json
import os
import time
import urllib.request

API = "/audio-analytics/v1/api"


def post(url, payload):
    request = urllib.request.Request(
        url,
        data=json.dumps(payload).encode(),
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(request, timeout=120) as response:
        return response.read(2 * 1024 * 1024)


def warm(environ, retain_asr=False):
    started = time.monotonic()
    print("Loading bench models before ROS (no microphone or speaker opened)...", flush=True)
    speech = environ["SPEECH_URL"].rstrip("/") + API
    session = json.loads(
        post(
            speech + "/transcriptions/create",
            dict(
                model="whisper-small-quantized",
                stream=True,
                language="en",
                keep_alive=True,
                parameters=json.dumps(
                    [
                        {"key": key, "value": str(value)}
                        for key, value in dict(
                            sampling_rate=16000, channels=1, format="pcm_s16le", vad=600
                        ).items()
                    ]
                ),
            ),
        )
    )["session_id"]
    print("ASR initialization passed.", flush=True)
    try:
        warm_generation(environ)
    except BaseException:
        post(speech + "/transcriptions/close", {"session_id": session})
        raise
    if not retain_asr:
        post(speech + "/transcriptions/close", {"session_id": session})
    print(f"Model warm-up passed in {time.monotonic() - started:.1f}s.", flush=True)
    return session


def warm_generation(environ):
    result = json.loads(
        post(
            environ["GENIEX_BASE_URL"].rstrip("/") + "/chat/completions",
            dict(
                model=environ["GENIEX_MODEL"],
                messages=[{"role": "user", "content": "Say ready."}],
                max_tokens=8,
                temperature=0,
                stream=False,
            ),
        )
    )
    if not result["choices"][0]["message"].get("content"):
        raise RuntimeError("LLM warm-up returned no text")
    print("LLM inference passed.", flush=True)
    pcm = post(
        environ["TTS_URL"].rstrip("/") + API + "/tts/synthesize",
        dict(
            text="Ready.",
            model="piper-tts-en",
            voice="default",
            language="en",
            sample_rate=22050,
            keep_alive=True,
        ),
    )
    if not pcm or len(pcm) % 2:
        raise RuntimeError("TTS warm-up returned invalid PCM")
    print("TTS inference passed.", flush=True)


if __name__ == "__main__":
    warm(os.environ)
