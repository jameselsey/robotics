"""Actual Strands formatting retains API tools, history and request isolation."""

import copy

import pytest
from senses.geniex_model import create_model, render_tool_prompt


def test_real_strands_request_supplies_qwen_schema_and_keeps_tool_result_history():
    model = create_model(
        model_id="qualcomm/Qwen3-VL-4B-Instruct",
        client_args={"api_key": "fixture", "base_url": "http://fixture/v1"},
    )
    messages = [
        {"role": "user", "content": [{"text": "Call the fixture"}]},
        {
            "role": "assistant",
            "content": [
                {"toolUse": {"toolUseId": "call_1", "name": "fixture", "input": {"value": 7}}}
            ],
        },
        {
            "role": "user",
            "content": [
                {
                    "toolResult": {
                        "toolUseId": "call_1",
                        "status": "success",
                        "content": [{"text": "seven"}],
                    }
                }
            ],
        },
    ]
    tools = [
        {
            "name": "fixture",
            "description": "Fixture only",
            "inputSchema": {
                "json": {"type": "object", "properties": {"value": {"type": "integer"}}}
            },
        }
    ]
    original = copy.deepcopy(messages)
    request = model.format_request(messages, tools, "Robot system prompt")
    assert request["messages"][0]["content"].startswith("Robot system prompt")
    assert '"name": "fixture"' in request["messages"][0]["content"]
    assert request["tools"][0]["function"]["name"] == "fixture"
    assert request["messages"][-1] == {"role": "tool", "tool_call_id": "call_1", "content": "seven"}
    assert messages == original
    plain = model.format_request(messages, [], "Robot system prompt")
    assert plain["messages"][0]["content"] == "Robot system prompt"


def test_native_mode_preserves_request_and_qwen_mode_rejects_other_models():
    request = {"model": "other", "tools": [{"type": "function"}], "messages": []}
    assert render_tool_prompt(request, "native") is request
    with pytest.raises(ValueError, match="Qwen3-VL"):
        render_tool_prompt(request, "qwen3")
    with pytest.raises(ValueError, match="native or qwen3"):
        render_tool_prompt(request, "unknown")
