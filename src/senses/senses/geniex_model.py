"""Qwen tool-schema compatibility for the pinned GenieX QAIRT runtime.

The runtime drops API tool schemas while rendering its static chat template.
Render the tool section in the system message, using Qwen's published format:
https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct/blob/main/chat_template.json
GenieX still parses model output into API tool_calls; this client never parses
or executes XML/JSON response text as a tool call.
"""

import copy
import json


def render_tool_prompt(request, mode):
    if mode == "native" or not request.get("tools"):
        return request
    if mode != "qwen3":
        raise ValueError("local_tool_prompt_mode must be native or qwen3")
    if "Qwen3-VL" not in request["model"]:
        raise ValueError("qwen3 tool prompt requires a Qwen3-VL model")
    request = copy.deepcopy(request)
    schemas = "\n".join(json.dumps(tool, ensure_ascii=False) for tool in request["tools"])
    instructions = (
        "# Tools\n\nYou may call one or more functions to assist with the user query.\n\n"
        "You are provided with function signatures within <tools></tools> XML tags:\n"
        f"<tools>\n{schemas}\n</tools>\n\n"
        "For each function call, return a json object with function name and arguments "
        "within <tool_call></tool_call> XML tags:\n"
        '<tool_call>\n{"name": <function-name>, "arguments": <args-json-object>}\n</tool_call>'
    )
    messages = request["messages"]
    if messages and messages[0]["role"] == "system":
        content = messages[0]["content"]
        if isinstance(content, str):
            messages[0]["content"] = content + "\n\n" + instructions
        else:
            messages[0]["content"].append({"type": "text", "text": instructions})
    else:
        messages.insert(0, {"role": "system", "content": instructions})
    return request


def create_model(*, tool_prompt_mode="qwen3", **model_args):
    from strands.models.openai import OpenAIModel

    class GenieXModel(OpenAIModel):
        def format_request(self, *args, **kwargs):
            return render_tool_prompt(super().format_request(*args, **kwargs), tool_prompt_mode)

    return GenieXModel(**model_args)
