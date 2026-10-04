"""Bench readiness requires actual inference, and aborts on invalid responses."""

import importlib.util
import json
from pathlib import Path

import pytest


def module():
    spec = importlib.util.spec_from_file_location(
        "warm_models", Path(__file__).resolve().parents[1] / "docker/ros/warm-models.py"
    )
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


@pytest.mark.parametrize("bad_stage", [None, "llm", "tts"])
def test_warmup_runs_inference_and_rejects_invalid_results(monkeypatch, bad_stage):
    warmup = module()
    calls = []

    def post(url, payload):
        calls.append((url, payload))
        if url.endswith("/create"):
            return b'{"session_id":"warm-session"}'
        if url.endswith("/close"):
            return b"{}"
        if url.endswith("/completions"):
            return json.dumps(
                {"choices": [{"message": {"content": "" if bad_stage == "llm" else "Ready."}}]}
            ).encode()
        return b"" if bad_stage == "tts" else b"\x01\x00" * 100

    monkeypatch.setattr(warmup, "post", post)
    env = dict(
        SPEECH_URL="http://speech",
        TTS_URL="http://tts",
        GENIEX_BASE_URL="http://geniex/v1",
        GENIEX_MODEL="configured-model",
    )
    if bad_stage:
        with pytest.raises(RuntimeError):
            warmup.warm(env)
    else:
        warmup.warm(env)
        assert len(calls) == 4
        assert calls[0][1]["keep_alive"] is True
        assert calls[1][1]["model"] == "configured-model"
        assert calls[2][1]["keep_alive"] is True
        assert calls[3][1] == {"session_id": "warm-session"}


def test_bench_retains_asr_for_first_conversation(monkeypatch):
    warmup = module()
    calls = []

    def post(url, payload):
        calls.append(url)
        return b'{"session_id":"resident-session"}'

    monkeypatch.setattr(warmup, "post", post)
    monkeypatch.setattr(warmup, "warm_generation", lambda _: None)
    assert warmup.warm({"SPEECH_URL": "http://speech"}, retain_asr=True) == "resident-session"
    assert calls == ["http://speech/audio-analytics/v1/api/transcriptions/create"]
