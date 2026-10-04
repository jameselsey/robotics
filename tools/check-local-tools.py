#!/usr/bin/env python3
"""Opt-in local API + streamed Strands tool round trip using a harmless fixture.

No ROS, Router, devices, real robot tools or services are started.
"""

import argparse
import asyncio
from types import SimpleNamespace

from senses.geniex_model import create_model
from senses.local_backend import verify_structured_tools
from strands import Agent, tool


async def check(options):
    settings = SimpleNamespace(
        geniex_base_url=options.url,
        geniex_model=options.model,
        local_tool_prompt_mode=options.prompt_mode,
    )
    await verify_structured_tools(settings)
    print("API structured-tool gate passed.", flush=True)
    calls = []

    @tool
    def migration_probe(value: int) -> str:
        """Harmless fixture returning a marker for the supplied value."""
        if value != 7 or calls:
            raise ValueError("Unexpected fixture invocation")
        calls.append(value)
        return "fixture-result-7"

    model = create_model(
        tool_prompt_mode=options.prompt_mode,
        model_id=options.model,
        client_args={
            "base_url": options.url,
            "api_key": "local-no-auth",
            "timeout": 60,
            "max_retries": 0,
        },
        params={"max_tokens": 128, "temperature": 0},
    )
    agent = Agent(
        model=model,
        tools=[migration_probe],
        callback_handler=None,
        system_prompt="Use the requested tool. After the tool returns, quote its result verbatim and stop.",
    )

    async def run():
        reply = ""
        async for event in agent.stream_async(
            "Call migration_probe with value 7, then tell me the result."
        ):
            if isinstance(event.get("data"), str):
                reply += event["data"]
        if calls != [7] or "fixture-result-7" not in reply:
            raise RuntimeError(f"Streamed tool round trip failed: calls={calls}, reply={reply!r}")
        print(f"Streamed Strands tool/result round trip passed: {reply}", flush=True)

    await asyncio.wait_for(run(), 90)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:28181/v1")
    parser.add_argument("--model", default="qualcomm/Qwen3-VL-4B-Instruct")
    parser.add_argument("--prompt-mode", choices=("native", "qwen3"), default="qwen3")
    options = parser.parse_args()
    print(f"Harmless fixture destination: {options.url}, model: {options.model}", flush=True)
    asyncio.run(check(options))
