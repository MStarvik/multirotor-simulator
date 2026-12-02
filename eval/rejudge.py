#!/usr/bin/env python3
"""Judges the answers in mcp_eval.py logs again, as with --judge, for example after
changing the judge's prompt. Prints the unfaithful answers per model and case.

    eval/.venv/bin/python eval/rejudge.py runs.jsonl [more.jsonl ...]
"""

import json
import sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mcp_eval  # noqa: E402

# Older logs don't record the prompt; they ran with the default vehicle named 0.
OLD_PROMPTS = {case.name: case.prompt.replace("{vehicle}", "0") for case in mcp_eval.CASES}


def transcript_of(messages: list[dict]) -> mcp_eval.Transcript:
    """The calls and answer in a logged conversation, from Ollama or Claude."""
    transcript = mcp_eval.Transcript(finished=True)
    pending = {}  # Claude's tool_use blocks, by id.
    for message in messages:
        content = message.get("content")
        if message["role"] == "assistant":
            for call in message.get("tool_calls") or []:  # Ollama.
                transcript.calls.append(mcp_eval.ToolCall(call["function"]["name"],
                                                          call["function"].get("arguments"), "", False))
            if isinstance(content, list):  # Claude.
                for block in content:
                    if block.get("type") == "tool_use":
                        pending[block["id"]] = mcp_eval.ToolCall(block["name"], block["input"], "", False)
                        transcript.calls.append(pending[block["id"]])
                transcript.answer = "".join(b.get("text", "") for b in content if b.get("type") == "text")
            elif content is not None:
                transcript.answer = content
        elif message["role"] == "tool":  # Ollama: results in call order.
            unanswered = [c for c in transcript.calls if not c.result]
            if unanswered:
                unanswered[0].result = content
        elif message["role"] == "user" and isinstance(content, list):  # Claude's tool results.
            for block in content:
                if block.get("type") == "tool_result" and block["tool_use_id"] in pending:
                    call = pending[block["tool_use_id"]]
                    call.result, call.error = block["content"], block.get("is_error", False)
    for call in transcript.calls:  # Ollama doesn't mark errors; the server's errors aren't JSON or "Spawned"...
        call.error = call.error or call.result.startswith(("No ", "Missing ", "Unknown ", "Invalid ", "Several ",
                                                           "A vehicle named", "The simulator refused"))
    return transcript


def main():
    mcp_eval.load_dotenv(Path(__file__).resolve().parent.parent / ".env")
    mcp_eval.TOOLS = mcp_eval.tool_summary(Path(__file__).resolve().parent.parent / "build/release")
    records = [json.loads(line) for path in sys.argv[1:] for line in open(path)]
    with ThreadPoolExecutor(max_workers=16) as pool:
        verdicts = list(pool.map(lambda r: mcp_eval.judge(r.get("prompt") or OLD_PROMPTS.get(r["case"], ""), transcript_of(r["messages"])),
                                 records))
    counts = Counter()
    for record, verdict in zip(records, verdicts):
        if verdict:
            counts[(record["model"], record["case"])] += 1
            print(f"{record['model']:18} {record['case']:24} {verdict[:160]}")
    print()
    for model in sorted({r["model"] for r in records}):
        total = sum(n for (m, _), n in counts.items() if m == model)
        runs = sum(r["model"] == model for r in records)
        print(f"{model:18} {total} unfaithful of {runs}")


if __name__ == "__main__":
    main()
