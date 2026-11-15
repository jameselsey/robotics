"""Session shutdown joins local audio tasks."""

import asyncio
import threading
from types import SimpleNamespace

import pytest
from senses.conversation_session import run_session


class Logger:
    def __getattr__(self, _):
        return lambda *_: None


@pytest.mark.parametrize(
    "trigger,reason",
    [
        ("maximum", "max session duration"),
        ("idle", "idle timeout"),
        ("stop", "stop requested"),
        ("complete", "agent run completed"),
        ("cancel", None),
    ],
)
def test_session_cleanup(trigger, reason):
    async def scenario():
        stopped = threading.Event()
        finished = set()

        async def task(name):
            try:
                if name == "run" and trigger == "complete":
                    return
                await asyncio.sleep(10)
            finally:
                finished.add(name)

        session = asyncio.create_task(
            run_session(
                task("run"),
                stop_event=stopped,
                activity=SimpleNamespace(idle_seconds=lambda: 100 if trigger == "idle" else 0),
                idle_timeout_seconds=1,
                max_session_seconds=0.04 if trigger == "maximum" else 10,
                heartbeat=task("heartbeat"),
                logger=Logger(),
                poll_interval=0.01,
            )
        )
        await asyncio.sleep(0.02)
        if trigger == "stop":
            stopped.set()
        if trigger == "cancel":
            session.cancel()
            with pytest.raises(asyncio.CancelledError):
                await session
        else:
            assert await asyncio.wait_for(session, 0.5) == reason
        assert stopped.is_set()
        assert finished == {"run", "heartbeat"}

    asyncio.run(scenario())


def test_spoken_stop_plays_cue_when_conversation_finishes_first(monkeypatch):
    async def scenario():
        stopped = threading.Event()
        cues = []

        async def wait_late(*args):
            await asyncio.sleep(10)

        async def conversation():
            await asyncio.sleep(0)
            stopped.set()

        async def cue(run_task):
            assert run_task.done()
            cues.append(True)

        monkeypatch.setattr(asyncio, "to_thread", wait_late)
        reason = await run_session(
            conversation(),
            stop_event=stopped,
            activity=SimpleNamespace(idle_seconds=lambda: 0),
            idle_timeout_seconds=1,
            max_session_seconds=10,
            heartbeat=asyncio.sleep(10),
            logger=Logger(),
            on_stop_requested=cue,
        )
        assert reason == "stop requested"
        assert cues == [True]

    asyncio.run(scenario())
