#!/usr/bin/env python3
"""Chat with a model served by Ollama that controls the running simulators.

The model is given multirotor-sim-mcp's tools and instructions as in mcp_eval.py,
and besides, as a chat host would, a system prompt about working with the user. It
works on the simulators already running on this machine, and the conversation goes
on until you end it. Tool calls are summed up, a line for each run of calls to the
same tool; -v shows each with its arguments and result, and --show-thinking what
the model thinks.

    eval/mcp_chat.py                       # with gemma4:e2b
    eval/mcp_chat.py --model gemma4:e4b --ollama https://ollama.internal.atlas.co

Type /reset to start the conversation over, and Ctrl-D or /quit to end it.
"""

import argparse
import json
import os
import re
import readline  # noqa: F401  Line editing and history for input().
import shutil
import sys
import urllib.error
import urllib.request
from pathlib import Path

from mcp_eval import McpServer, chat

# Styles, left out when the output isn't a terminal. Each is turned off by its own
# code rather than a reset, so that they nest: bold inside a heading, say.
STYLED = sys.stdout.isatty()


def ansi(code: str) -> str:
    return f"\033[{code}m" if STYLED else ""


DIM, RED, RESET = ansi("2"), ansi("31"), ansi("0")
BOLD, NOT_BOLD = ansi("1"), ansi("22")  # 22 also ends dim.
ITALIC, NOT_ITALIC = ansi("3"), ansi("23")
UNDERLINE, NOT_UNDERLINE = ansi("4"), ansi("24")
CODE, NOT_CODE = ansi("36"), ansi("39")  # Cyan.

# What a chat host says about working with the user, before the server's
# instructions, which are about the tools. Without it, small models ask the user
# for every value the tools take.
SYSTEM_PROMPT = """\
You help the user set up and run multirotor simulations, with the tools you are given.

When the user leaves a detail open, such as a size, position, color, name or count, \
choose a sensible value yourself rather than asking. Look up what you need to know \
with the tools instead of asking the user. Ask only when you can't tell what the user \
wants. In particular, never remove or change something the user didn't clearly point \
out: if they say "the tree" and there are several trees, ask which one they mean.

When you are done, reply in a sentence or two saying what you did, with the main \
values you chose, such as a size or position, but not every one. Don't end by \
offering more help or asking what to do next: the user will say. This is only about \
the end of a reply; still ask first when a request is unclear, as above."""

# -----------------------------------------------------------------------------
# Markdown, as the model's answers come: rendered whole for the terminal
# -----------------------------------------------------------------------------

CODE_SPAN = re.compile(r"(`+)(.+?)\1")
BOLD_SPAN = re.compile(r"\*\*(?=\S)(.+?)(?<=\S)\*\*|(?<!\w)__(?=\S)(.+?)(?<=\S)__(?!\w)")
# Not across words, as in gate1_left, nor around a lone * as in 2 * 3.
ITALIC_SPAN = re.compile(r"(?<![*\w])\*(?=[^\s*])(.+?)(?<=[^\s*])\*(?![*\w])|(?<!\w)_(?=\S)(.+?)(?<=\S)_(?!\w)")
LINK = re.compile(r"\[([^\]]+)\]\(([^)\s]+)\)")
ESCAPE_CODE = re.compile(r"\033\[[0-9;]*m")

HEADING = re.compile(r"(#{1,6})\s+(.*?)\s*#*\s*$")
RULE = re.compile(r"\s*([-*_])(\s*\1){2,}\s*$")
BULLET = re.compile(r"(\s*)[-*+]\s+(.*)")
NUMBERED = re.compile(r"(\s*)(\d+[.)])\s+(.*)")
QUOTE = re.compile(r"\s*>\s?(.*)")
FENCE = re.compile(r"\s*(```|~~~)")
TABLE_ROW = re.compile(r"\s*\|.*\|\s*$")
TABLE_SEPARATOR = re.compile(r"\s*\|?(\s*:?-+:?\s*\|)+\s*(:?-+:?\s*)?$")


def inline(text: str) -> str:
    """Bold, italic, code and links, leaving what is inside code spans as it is."""
    parts = []
    position = 0
    for span in CODE_SPAN.finditer(text):
        parts.append(inline_outside_code(text[position:span.start()]))
        parts.append(f"{CODE}{span.group(2).strip()}{NOT_CODE}")
        position = span.end()
    parts.append(inline_outside_code(text[position:]))
    return "".join(parts)


def inline_outside_code(text: str) -> str:
    text = LINK.sub(lambda m: f"{UNDERLINE}{m.group(1)}{NOT_UNDERLINE} {DIM}({m.group(2)}){NOT_BOLD}", text)
    text = BOLD_SPAN.sub(lambda m: f"{BOLD}{m.group(1) or m.group(2)}{NOT_BOLD}", text)
    return ITALIC_SPAN.sub(lambda m: f"{ITALIC}{m.group(1) or m.group(2)}{NOT_ITALIC}", text)


def visible_width(text: str) -> int:
    return len(ESCAPE_CODE.sub("", text))


def table(rows: list[str]) -> list[str]:
    """A pipe table with its columns lined up, or the rows as they are if it isn't one."""
    if len(rows) < 2 or not TABLE_SEPARATOR.match(rows[1]):
        return [inline(row) for row in rows]
    cells = [[inline(cell.strip()) for cell in row.strip().strip("|").split("|")] for row in rows[:1] + rows[2:]]
    columns = max(len(row) for row in cells)
    for row in cells:
        row.extend([""] * (columns - len(row)))
    widths = [max(visible_width(row[i]) for row in cells) for i in range(columns)]

    def line(row: list[str]) -> str:
        return "  ".join(cell + " " * (width - visible_width(cell)) for cell, width in zip(row, widths)).rstrip()

    header, *body = cells
    return ([f"{BOLD}{line(header)}{NOT_BOLD}", DIM + "  ".join("─" * w for w in widths) + NOT_BOLD]
            + [line(row) for row in body])


def render_markdown(text: str) -> str:
    if not STYLED:
        return text
    lines = text.split("\n")
    out = []
    fence = None  # The fence of the code block we are in.
    i = 0
    while i < len(lines):
        line = lines[i]
        if fence:
            if line.strip().startswith(fence):
                fence = None
            else:
                out.append(f"  {CODE}{line}{NOT_CODE}")
            i += 1
            continue
        if match := FENCE.match(line):
            fence = match.group(1)
        elif TABLE_ROW.match(line):
            rows = []
            while i < len(lines) and TABLE_ROW.match(lines[i]):
                rows.append(lines[i])
                i += 1
            out.extend(table(rows))
            continue
        elif match := HEADING.match(line):
            level, title = len(match.group(1)), inline(match.group(2))
            out.append(f"{BOLD}{UNDERLINE}{title}{NOT_UNDERLINE}{NOT_BOLD}" if level <= 2
                       else f"{BOLD}{title}{NOT_BOLD}")
        elif RULE.match(line):
            out.append(DIM + "─" * min(shutil.get_terminal_size().columns, 80) + NOT_BOLD)
        elif match := BULLET.match(line):
            out.append(f"{match.group(1)}• {inline(match.group(2))}")
        elif match := NUMBERED.match(line):
            out.append(f"{match.group(1)}{match.group(2)} {inline(match.group(3))}")
        elif match := QUOTE.match(line):
            out.append(f"{DIM}│{NOT_BOLD} {ITALIC}{inline(match.group(1))}{NOT_ITALIC}")
        else:
            out.append(inline(line))
        i += 1
    return "\n".join(out)


def main():
    repository = Path(__file__).resolve().parent.parent
    runtime = os.environ.get("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--model", default="gemma4:e2b", help="an Ollama model")
    parser.add_argument("--ollama", default=os.environ.get("OLLAMA_HOST", "http://localhost:11434"))
    parser.add_argument("--mcp", type=Path, default=repository / "build/release/multirotor-sim-mcp",
                        help="the MCP server to run")
    parser.add_argument("--socket-root", type=Path, default=Path(runtime) / "multirotor-sim",
                        help="where the simulators are, as for the MCP server")
    parser.add_argument("--temperature", type=float, help="default: the model's")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--think", type=lambda v: v.lower() in ("1", "true", "yes"),
                        help="true or false to turn the model's thinking on or off; default: the model's")
    parser.add_argument("--num-ctx", type=int, help="the model's context length; default: Ollama's")
    parser.add_argument("--instructions-in-prompt", action="store_true",
                        help="put the system prompt and server instructions before the first message rather "
                             "than in a system message, for models whose Ollama template drops tool calls after one")
    parser.add_argument("--show-thinking", action="store_true", help="show what the model thinks, dimmed")
    parser.add_argument("--no-system-prompt", action="store_true",
                        help="give the model only the server's instructions, as mcp_eval.py does")
    parser.add_argument("-v", "--verbose", action="store_true",
                        help="show each tool call's arguments and result, rather than a line for each run of calls")
    parser.add_argument("--max-turns", type=int, default=20, help="model turns for one message of yours")
    args = parser.parse_args()
    if not args.ollama.startswith("http"):
        args.ollama = "http://" + args.ollama
    if not args.mcp.exists():
        sys.exit(f"{args.mcp} is missing; build first, or pass --mcp")
    try:
        urllib.request.urlopen(f"{args.ollama}/api/version", timeout=5)
    except (urllib.error.URLError, OSError) as error:
        sys.exit(f"Ollama doesn't answer at {args.ollama}: {error}")

    server = McpServer(args.mcp, args.socket_root)
    tools = [{"type": "function",
              "function": {"name": t["name"], "description": t["description"], "parameters": t["inputSchema"]}}
             for t in server.tools]

    system = "\n\n".join(p for p in ("" if args.no_system_prompt else SYSTEM_PROMPT, server.instructions) if p)

    def fresh() -> list[dict]:
        if system and not args.instructions_in_prompt:
            return [{"role": "system", "content": system}]
        return []

    messages = fresh()
    print(f"{args.model} with {len(tools)} tools. /reset starts over, Ctrl-D ends.")
    try:
        while True:
            try:
                text = input("\n> ").strip()
            except EOFError:
                print()
                break
            if not text:
                continue
            if text in ("/quit", "/exit"):
                break
            if text == "/reset":
                messages = fresh()
                print(f"{DIM}Started over.{RESET}")
                continue
            if args.instructions_in_prompt and system and not messages:
                text = f"{system}\n\n{text}"
            messages.append({"role": "user", "content": text})
            respond(args, server, messages, tools)
    except KeyboardInterrupt:
        print()
    finally:
        server.close()


class ToolLog:
    """Shows the tool calls: each with its arguments and result when verbose, and
    otherwise one line for each run of calls to the same tool, with the names they
    were given and how many failed, as in "→ set_cylinder ×3: tree1, tree2, tree3".
    On a terminal the line is rewritten as calls come; elsewhere it is printed when
    the run ends."""

    def __init__(self, verbose: bool):
        self.verbose = verbose
        self.tool: str | None = None  # The tool of the run being shown.
        self.calls = 0
        self.failed = 0
        self.names: list[str] = []

    def add(self, tool: str, arguments, text: str, error: bool):
        if self.verbose:
            print(f"{DIM}→ {tool}({json.dumps(arguments)}){RESET}")
            print(f"{RED if error else DIM}  {text.replace(chr(10), chr(10) + '  ')}{RESET}")
            return
        if tool != self.tool:
            self.end()
            self.tool = tool
        self.calls += 1
        self.failed += error
        name = arguments.get("name") if isinstance(arguments, dict) else None
        if isinstance(name, str) and name not in self.names:
            self.names.append(name)
        if STYLED:
            print(f"\r\033[K{self.line()}", end="", flush=True)

    def end(self):
        """Ends the run being shown, before anything else is printed."""
        if self.tool is None:
            return
        print(f"\r\033[K{self.line()}" if STYLED else self.line())
        self.tool, self.calls, self.failed, self.names = None, 0, 0, []

    def line(self) -> str:
        failed = f" ({self.failed} failed)" if self.failed else ""
        text = f"→ {self.tool}" + (f" ×{self.calls}" if self.calls > 1 else "")
        if self.names:
            text += (": " if self.calls > 1 else " ") + ", ".join(self.names)
        room = shutil.get_terminal_size().columns - 1 - len(failed)  # Not wrapping, so \r can rewrite it.
        if len(text) > room:
            text = text[:max(room - 1, 0)] + "…"
        return f"{DIM}{text}{NOT_BOLD}{RED}{failed}{RESET}"


def respond(args, server: McpServer, messages: list[dict], tools: list[dict]):
    """Runs the model and its tool calls until it answers."""
    start = len(messages) - 1  # The user's message.
    log = ToolLog(args.verbose)
    for _ in range(args.max_turns):
        try:
            message, _ = chat(args, messages, tools)
        except (urllib.error.URLError, OSError) as error:
            log.end()
            print(f"{RED}Ollama failed: {error}{RESET}")
            del messages[start:]  # So that the message can be sent again.
            return
        messages.append(message)
        if args.show_thinking and message.get("thinking"):
            log.end()
            print(f"{DIM}{message['thinking'].strip()}{RESET}")
        tool_calls = message.get("tool_calls") or []
        if not tool_calls:
            log.end()
            print(render_markdown(message.get("content", "").strip()))
            return
        if message.get("content"):
            log.end()
            print(render_markdown(message["content"].strip()))
        for tool_call in tool_calls:
            function = tool_call["function"]
            arguments = function.get("arguments", {})
            text, error = server.call(function["name"], arguments)
            log.add(function["name"], arguments, text, error)
            messages.append({"role": "tool", "tool_name": function["name"], "content": text})
    log.end()
    print(f"{RED}Stopped after {args.max_turns} model turns without an answer.{RESET}")


if __name__ == "__main__":
    main()
