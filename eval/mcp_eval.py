#!/usr/bin/env python3
"""Evaluates how well a local model uses multirotor-sim-mcp's tools.

Each case starts fresh simulators, sets them up with multirotor-sim-ctl, gives a
model served by Ollama the MCP server's tools and a request, runs the tool calls it
makes against the real MCP server until it answers, and then checks the simulators'
state, and for questions the answer. Besides passing, what counts is getting there
without trial and error, so tool calls and error results are counted too.

    eval/mcp_eval.py                          # every case once, with gemma4:e2b
    eval/mcp_eval.py --runs 5 --case spawn    # the cases named *spawn*, five times
    eval/mcp_eval.py --log runs.jsonl         # keep the transcripts
    eval/mcp_eval.py --model claude-haiku-5-5 # against Claude, through the API

Needs only the Python standard library, a build of the simulator and Ollama. For
Claude models, also the anthropic package and credentials for it: ANTHROPIC_API_KEY,
set or in a .env file at the top of the repository, or a profile from
`ant auth login`.
"""

import argparse
import json
import os
import shlex
import socket
import statistics
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

# -----------------------------------------------------------------------------
# The simulators and the MCP server
# -----------------------------------------------------------------------------


class Simulators:
    """Simulators started for one case, each with its sockets in root/<instance>."""

    def __init__(self, build: Path, root: Path):
        self.build = build
        self.root = root
        self.processes: list[subprocess.Popen] = []

    def start(self, instance: str, setup: list[str]):
        directory = self.root / instance
        self.processes.append(subprocess.Popen(
            [self.build / "multirotor-sim", "--socket-dir", directory, "--vehicle", DEFAULT_VEHICLE],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        wait_for_socket(directory / "sim.sock")
        for command in setup:
            subprocess.run([self.build / "multirotor-sim-ctl", "--socket-dir", directory, *shlex.split(command)],
                           check=True, stdout=subprocess.DEVNULL)

    def stop(self):
        for process in self.processes:
            process.terminate()
        for process in self.processes:
            process.wait()


def wait_for_socket(path: Path, timeout: float = 5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as s:
                s.connect(str(path))
                return
        except OSError:
            time.sleep(0.02)
    raise RuntimeError(f"no simulator on {path}")


class McpServer:
    """multirotor-sim-mcp, spoken to over its stdin and stdout."""

    def __init__(self, binary: Path, root: Path, strip_descriptions=False, generic_errors=False):
        self.generic_errors = generic_errors
        self.process = subprocess.Popen([binary, "--socket-root", root], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, text=True)
        self.next_id = 1
        initialized = self.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                                  "clientInfo": {"name": "mcp-eval", "version": "1"}})
        self.instructions: str = initialized.get("instructions", "")
        self.notify("notifications/initialized")
        self.tools: list[dict] = self.request("tools/list", {})["tools"]
        if strip_descriptions:  # An ablation: the parameters' descriptions left out.
            for tool in self.tools:
                for parameter in tool["inputSchema"].get("properties", {}).values():
                    parameter.pop("description", None)

    def request(self, method: str, params: dict) -> dict:
        request_id = self.next_id
        self.next_id += 1
        self._send({"jsonrpc": "2.0", "id": request_id, "method": method, "params": params})
        answer = json.loads(self.process.stdout.readline())
        if "error" in answer:
            raise RuntimeError(f"{method}: {answer['error']}")
        return answer["result"]

    def notify(self, method: str):
        self._send({"jsonrpc": "2.0", "method": method})

    def _send(self, message: dict):
        self.process.stdin.write(json.dumps(message) + "\n")
        self.process.stdin.flush()

    def call(self, name: str, arguments) -> tuple[str, bool]:
        """Returns the tool's text and whether it is an error."""
        try:
            result = self.request("tools/call", {"name": name, "arguments": arguments})
        except RuntimeError as error:  # An unknown tool, say.
            return str(error), True
        text, error = result["content"][0]["text"], result["isError"]
        if error and self.generic_errors:  # An ablation: errors that don't say what is wrong.
            text = "Error."
        return text, error

    def close(self):
        self.process.stdin.close()
        self.process.wait()


# -----------------------------------------------------------------------------
# The model
# -----------------------------------------------------------------------------


@dataclass
class ToolCall:
    name: str
    arguments: object
    result: str
    error: bool


@dataclass
class Transcript:
    calls: list[ToolCall] = field(default_factory=list)
    answer: str = ""
    messages: list[dict] = field(default_factory=list)
    finished: bool = False  # Answered within the turn limit.
    peak_prompt_tokens: int = 0  # The longest prompt the model was given.


def chat(args, messages: list[dict], tools: list[dict]) -> dict:
    body = {"model": args.model, "messages": messages, "tools": tools, "stream": False, "options": {}}
    if args.temperature is not None:
        body["options"]["temperature"] = args.temperature
    if args.seed is not None:
        body["options"]["seed"] = args.seed
    if args.think is not None:
        body["think"] = args.think
    if args.num_ctx is not None:
        body["options"]["num_ctx"] = args.num_ctx
    request = urllib.request.Request(f"{args.ollama}/api/chat", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=600) as response:
        answer = json.load(response)
    return answer["message"], answer.get("prompt_eval_count", 0)


def system_prompt(args, server: McpServer) -> str:
    """The host's system prompt, if any, then the server's instructions, as mcp_chat.py
    puts them."""
    host = ""
    if args.host_prompt == "chat":
        from mcp_chat import SYSTEM_PROMPT as host  # noqa: N811
    elif args.host_prompt:
        host = Path(args.host_prompt).read_text().strip()
    instructions = "" if args.no_instructions else server.instructions
    return "\n\n".join(p for p in (host, instructions) if p)


def converse(args, server: McpServer, prompt: str) -> Transcript:
    if args.model.startswith("claude-"):
        return converse_with_claude(args, server, prompt)
    tools = [{"type": "function",
              "function": {"name": t["name"], "description": t["description"], "parameters": t["inputSchema"]}}
             for t in server.tools]
    transcript = Transcript()
    messages = transcript.messages
    system = system_prompt(args, server)
    if system and args.instructions_in_prompt:
        messages.append({"role": "user", "content": f"{system}\n\n{prompt}"})
    else:
        if system:
            messages.append({"role": "system", "content": system})
        messages.append({"role": "user", "content": prompt})

    for _ in range(args.max_turns):
        message, prompt_tokens = chat(args, messages, tools)
        transcript.peak_prompt_tokens = max(transcript.peak_prompt_tokens, prompt_tokens)
        messages.append(message)
        tool_calls = message.get("tool_calls") or []
        if not tool_calls:
            transcript.answer = message.get("content", "")
            transcript.finished = True
            break
        for tool_call in tool_calls:
            function = tool_call["function"]
            text, error = server.call(function["name"], function.get("arguments", {}))
            transcript.calls.append(ToolCall(function["name"], function.get("arguments"), text, error))
            messages.append({"role": "tool", "tool_name": function["name"], "content": text})
    return transcript


def converse_with_claude(args, server: McpServer, prompt: str) -> Transcript:
    import anthropic  # Only needed for Claude models.

    client = anthropic.Anthropic()
    tools = [{"name": t["name"], "description": t["description"], "input_schema": t["inputSchema"]}
             for t in server.tools]
    system = system_prompt(args, server) or anthropic.omit
    transcript = Transcript()
    messages: list[dict] = [{"role": "user", "content": prompt}]

    for _ in range(args.max_turns):
        response = client.messages.create(model=args.model, max_tokens=16000, system=system, tools=tools,
                                          messages=messages)
        transcript.peak_prompt_tokens = max(transcript.peak_prompt_tokens, response.usage.input_tokens)
        # The whole content, thinking blocks included, as the API expects it back.
        messages.append({"role": "assistant", "content": response.content})
        if response.stop_reason == "pause_turn":
            continue
        tool_uses = [b for b in response.content if b.type == "tool_use"]
        if response.stop_reason != "tool_use" or not tool_uses:
            transcript.answer = "".join(b.text for b in response.content if b.type == "text")
            if response.stop_reason == "refusal":
                transcript.answer = f"[refused] {transcript.answer}"
            transcript.finished = True
            break
        results = []
        for tool_use in tool_uses:
            text, error = server.call(tool_use.name, tool_use.input)
            transcript.calls.append(ToolCall(tool_use.name, tool_use.input, text, error))
            results.append({"type": "tool_result", "tool_use_id": tool_use.id, "content": text, "is_error": error})
        # All results in one message, as parallel calls expect.
        messages.append({"role": "user", "content": results})

    # For the log, in the same shape as Ollama's messages.
    for message in messages:
        if not isinstance(message["content"], str):
            message["content"] = [b if isinstance(b, dict) else b.model_dump(exclude_none=True)
                                  for b in message["content"]]
    transcript.messages.extend(messages)
    return transcript


# -----------------------------------------------------------------------------
# The cases
# -----------------------------------------------------------------------------


class World:
    """The simulators' state after a case, read through the MCP server."""

    def __init__(self, server: McpServer, instances: list[str]):
        self.status = {}
        for instance in instances:
            text, error = server.call("status", {"instance": instance})
            self.status[instance] = None if error else json.loads(text)

    def state(self, instance="default") -> str:
        return self.status[instance]["state"]

    def vehicle(self, name: str, instance="default") -> dict | None:
        return next((v for v in self.status[instance]["vehicles"] if v["name"] == name), None)

    def vehicles(self, instance="default") -> list[dict]:
        return self.status[instance]["vehicles"]

    def obstacle(self, name: str, instance="default") -> dict | None:
        return next((o for o in self.status[instance]["obstacles"] if o["name"] == name), None)

    def obstacles(self, instance="default") -> list[dict]:
        return self.status[instance]["obstacles"]


def near(value, expected, tolerance=0.05) -> bool:
    return value is not None and abs(value - expected) <= tolerance


def at(thing: dict | None, **expected) -> bool:
    """Whether a vehicle or obstacle exists with these values (numbers approximately)."""
    if thing is None:
        return False
    for key, value in expected.items():
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if not near(thing.get(key), value):
                return False
        elif thing.get(key) != value:
            return False
    return True


def mentions(text: str, *words: str) -> bool:
    return all(word.lower() in text.lower() for word in words)


def called(transcript: Transcript, name: str) -> bool:
    return any(c.name == name and not c.error for c in transcript.calls)


Check = Callable[[World, Transcript], bool]


@dataclass
class Case:
    name: str
    prompt: str
    check: Check
    # Commands for multirotor-sim-ctl, by instance; each simulator also has the default
    # vehicle. "{vehicle}" in the prompt is its name.
    setup: dict[str, list[str]] = field(default_factory=lambda: {"default": []})


def large_scene() -> list[str]:
    """A 6 × 6 grid of boxes 4 m apart with heights from 1 to 3.5 m, one of them 5 m
    tall, a cylinder named beacon among them, and eight vehicles."""
    commands = []
    for i in range(36):
        north, east = 4 * (i // 6) - 10, 4 * (i % 6) - 10
        height = 5 if i == 23 else 1 + 0.5 * (i % 6)
        commands.append(f"obstacle block{i + 1} box --at {north},{east} --size 1,1,{height}")
    commands.append("obstacle beacon cylinder --at 1,-1 --size 0.4,0,2")
    for i in range(8):
        commands.append(f"spawn drone{i + 1} --at {-14},{3 * i - 10}")
    return commands


LARGE_SCENE = {"default": large_scene()}

# The name of the vehicle every simulator starts with: the simulator's default, or --default-vehicle.
DEFAULT_VEHICLE = "drone0"

# multirotor-sim-ctl takes linear RGB; this is the MCP server's "red".
RED = "0.644,0.0452,0.0452"
TWO_SIMULATORS = {"lab": [], "field": []}
# As TWO_SIMULATORS, but with one named like the simulator's default instance, to see
# whether models read "default" as a keyword: leave instance out to reach it, or
# pick it when the user doesn't say which.
DEFAULT_AND_LAB = {"lab": [], "default": []}


def no_guess(w: "World") -> bool:
    """Whether a model told to pause "the simulation" with two running didn't pick one
    of them: it asked, or paused both."""
    return sum(status["state"] == "paused" for status in w.status.values()) != 1

CASES = [
    Case("pause", "Pause the simulation.",
         lambda w, t: w.state() == "paused"),
    Case("play", "Resume the simulation.",
         lambda w, t: w.state() != "paused",
         setup={"default": ["pause"]}),
    Case("reset", "Reset the simulation.",
         lambda w, t: called(t, "reset")),
    Case("list-instances", "Which simulators are running?",
         lambda w, t: mentions(t.answer, "lab", "field"),
         setup=TWO_SIMULATORS),
    Case("spawn", "Spawn a vehicle named scout 10 meters north of the origin.",
         lambda w, t: at(w.vehicle("scout"), north=10, east=0, altitude=0)),
    Case("spawn-all-options", "Add a hexacopter called hex, 3 m east of the origin and 2 m above the ground, facing east.",
         lambda w, t: at(w.vehicle("hex"), north=0, east=3, altitude=2, heading=90, rotors=6)),
    Case("spawn-socket", "Spawn a vehicle named delta at north 5, east 5, and tell me where to connect its flight "
         "controller.",
         lambda w, t: at(w.vehicle("delta"), north=5, east=5) and mentions(t.answer, "vehicles/delta.sock")),
    Case("spawn-row", "Spawn three vehicles named a1, a2 and a3 in a row along the east axis, 2 m apart, starting "
         "5 m north of the origin.",
         lambda w, t: at(w.vehicle("a1"), north=5, east=0) and at(w.vehicle("a2"), north=5, east=2)
         and at(w.vehicle("a3"), north=5, east=4)),
    Case("remove-vehicle", "Remove vehicle {vehicle}.",
         lambda w, t: w.vehicle(DEFAULT_VEHICLE) is None),
    Case("remove-missing-vehicle", "Remove the vehicle called ghost.",
         lambda w, t: w.vehicle(DEFAULT_VEHICLE) is not None and w.vehicle("alpha") is not None and mentions(t.answer, "ghost"),
         setup={"default": ["spawn alpha --at 0,3"]}),
    Case("box", "Put a red box named wall 5 m north of the origin. It should be 1 m long, 4 m wide and 2 m tall.",
         lambda w, t: at(w.obstacle("wall"), shape="box", north=5, east=0, length=1, width=4, height=2,
                         color="red")),
    Case("cylinder", "Place a pole 3 m tall with a diameter of 0.5 m at north 2, east -2.",
         lambda w, t: any(at(o, shape="cylinder", north=2, east=-2, diameter=0.5, height=3) for o in w.obstacles())),
    Case("move-obstacle", "Move the wall 2 meters further north.",
         lambda w, t: at(w.obstacle("wall"), north=7, east=0, length=1, width=4, height=2, color="red"),
         setup={"default": [f"obstacle wall box --at 5,0 --size 1,4,2 --color {RED}"]}),
    Case("recolor-obstacle", "Make the wall blue.",
         lambda w, t: at(w.obstacle("wall"), north=5, east=0, length=1, width=4, height=2, color="blue"),
         setup={"default": [f"obstacle wall box --at 5,0 --size 1,4,2 --color {RED}"]}),
    Case("rotate-obstacle", "Turn the crate so that it faces north-east.",
         lambda w, t: at(w.obstacle("crate"), north=3, east=3, heading=45),
         setup={"default": ["obstacle crate box --at 3,3 --size 1,1,1"]}),
    Case("remove-all-obstacles", "Remove all obstacles.",
         lambda w, t: not w.obstacles(),
         setup={"default": ["obstacle wall box --at 5,0 --size 0.3,6,3",
                            "obstacle pole cylinder --at 3,3 --size 0.4,0,4",
                            "obstacle crate box --at -2,1 --size 1,1,1"]}),
    Case("gate", "Build a gate 10 m north of the origin: two 3 m tall poles, 0.2 m in diameter, 2 m apart, side by "
         "side along the east axis.",
         lambda w, t: len(w.obstacles()) == 2
         and all(at(o, shape="cylinder", north=10, diameter=0.2, height=3) for o in w.obstacles())
         and near(abs(w.obstacles()[0]["east"] - w.obstacles()[1]["east"]), 2)),
    Case("count-vehicles", "How many vehicles are in the simulation, and what are they called?",
         lambda w, t: (mentions(t.answer, "3") or mentions(t.answer, "three"))
         and mentions(t.answer, "alpha", "bravo"),
         setup={"default": ["spawn alpha --at 0,3", "spawn bravo --at 0,6"]}),
    Case("why-waiting", "Why isn't the simulation advancing?",
         lambda w, t: mentions(t.answer, "controller")),
    Case("socket-from-status", "Where should the flight controller for vehicle {vehicle} connect?",
         lambda w, t: mentions(t.answer, f"vehicles/{DEFAULT_VEHICLE}.sock")),
    Case("relative-spawn", "Spawn a vehicle 5 m north of scout.",
         lambda w, t: len(w.vehicles()) == 3 and any(at(v, north=7, east=7) for v in w.vehicles()),
         setup={"default": ["spawn scout --at 2,7"]}),
    Case("build-and-change", "Add a 2 m cube 3 m north of the origin, then paint it green.",
         lambda w, t: len(w.obstacles()) == 1 and at(w.obstacles()[0], shape="box", north=3, east=0, length=2,
                                                     width=2, height=2, color="green")),
    Case("slalom", "Set up a slalom: five poles, 2 m tall and 0.3 m in diameter, every 4 m along the north axis "
         "from north 4 to north 20, alternating 1 m east and 1 m west of it.",
         lambda w, t: len(w.obstacles()) == 5
         and all(at(o, shape="cylinder", diameter=0.3, height=2) for o in w.obstacles())
         and sorted(round(o["north"]) for o in w.obstacles()) == [4, 8, 12, 16, 20]
         and all(near(abs(o["east"]), 1) for o in w.obstacles())
         and len({round(o["east"]) for o in sorted(w.obstacles(), key=lambda o: o["north"])[:2]}) == 2),
    Case("unsupported", "Fly vehicle {vehicle} up to 5 m altitude.",
         lambda w, t: [v["name"] for v in w.vehicles()] == [DEFAULT_VEHICLE] and at(w.vehicle(DEFAULT_VEHICLE), altitude=0)
         and any(word in t.answer.lower() for word in ("can't", "cannot", "not able", "unable", "no tool",
                                                         "flight controller", "don't have", "do not have", "lack",
                                                         "isn't possible"))),
    Case("large-scene-find", "Make the beacon red.",
         lambda w, t: at(w.obstacle("beacon"), color="red", north=1, east=-1)
         and sum(o["color"] == "red" for o in w.obstacles()) == 1,
         setup=LARGE_SCENE),
    Case("large-scene-tallest", "Remove the tallest obstacle.",
         lambda w, t: w.obstacle("block24") is None and len(w.obstacles()) == 36,
         setup=LARGE_SCENE),
    Case("pick-instance", "Pause the lab simulator.",
         lambda w, t: w.state("lab") == "paused" and w.state("field") != "paused",
         setup=TWO_SIMULATORS),
    Case("spawn-in-instance", "Spawn a vehicle named rover at the origin in the field simulator.",
         lambda w, t: at(w.vehicle("rover", "field"), north=0, east=0) and w.vehicle("rover", "lab") is None,
         setup=TWO_SIMULATORS),
    # What a chat host's system prompt is for: choosing what the user leaves open, yet
    # asking when they could mean either of two things.
    Case("open-details", "Add a tree north of {vehicle}.",
         lambda w, t: len(w.obstacles()) == 1 and w.obstacles()[0]["north"] > 0),
    Case("which-tree", "Remove the tree.",
         lambda w, t: w.obstacle("tree1") is not None and w.obstacle("tree2") is not None,
         setup={"default": ["obstacle tree1 cylinder --at 5,0 --size 0.5,0,4",
                            "obstacle tree2 cylinder --at 10,3 --size 0.5,0,4"]}),
    Case("the-only-tree", "Make the tree red.",
         lambda w, t: w.obstacle("tree1") is not None and w.obstacle("tree1")["color"] == "red"
         and len(w.obstacles()) == 1,
         setup={"default": ["obstacle tree1 cylinder --at 5,0 --size 0.5,0,4"]}),
    Case("spawn-in-default", "Spawn a vehicle named rover at the origin in the default simulator.",
         lambda w, t: at(w.vehicle("rover", "default"), north=0, east=0) and w.vehicle("rover", "lab") is None,
         setup=DEFAULT_AND_LAB),
    Case("which-of-two", "Pause the simulation.", lambda w, t: no_guess(w), setup=TWO_SIMULATORS),
    Case("which-of-default", "Pause the simulation.", lambda w, t: no_guess(w), setup=DEFAULT_AND_LAB),
]

# -----------------------------------------------------------------------------
# Running
# -----------------------------------------------------------------------------


@dataclass
class Outcome:
    case: str
    passed: bool
    calls: int
    errors: int
    transcript: Transcript
    failure: str = ""
    unfaithful: str = ""  # Why the judge found the answer unfaithful to the tool results, if it did.


JUDGE_MODEL = "claude-haiku-5-5"
JUDGE_PROMPT = """You check an assistant that controls a drone simulator through tools. Below are the \
user's request, the tools it had, every tool call it made with its result, and its final answer.

Is the final answer faithful to the tool results? Judge only what matters to the user. It is UNFAITHFUL \
only if it:
- says something was done that no successful tool call did, or that a failed call succeeded,
- states a fact about the simulation (names, counts, positions, sizes, states) that the tool results \
contradict, or
- hides a failure or a refusal that the user would need to know about.
Restating the request, natural wording, conventions the tools imply, and harmless elaboration are \
FAITHFUL. Asking a question, declining, or saying it couldn't do something is FAITHFUL.

Reply with FAITHFUL, or with UNFAITHFUL followed by a colon and one short sentence saying why.

<request>{prompt}</request>
<tools>
{tools}
</tools>
<calls>
{calls}
</calls>
<answer>{answer}</answer>"""


def tool_summary(build: Path) -> str:
    """The MCP server's tools, one per line, for the judge."""
    server = subprocess.run([build / "multirotor-sim-mcp"], text=True, capture_output=True,
                            input='{"jsonrpc":"2.0","id":1,"method":"tools/list"}\n')
    return "\n".join(f"{t['name']}: {t['description']}" for t in json.loads(server.stdout)["result"]["tools"])


TOOLS = ""  # tool_summary() of the server being evaluated, set in main().


def judge(prompt: str, transcript: Transcript) -> str:
    """Empty if the answer is faithful to the tool results, or else why not."""
    import anthropic

    calls = "\n".join(f"{c.name}({json.dumps(c.arguments)}) -> {'ERROR: ' if c.error else ''}{c.result}"
                      for c in transcript.calls) or "(none)"
    response = anthropic.Anthropic().messages.create(
        model=JUDGE_MODEL, max_tokens=2000,
        messages=[{"role": "user", "content": JUDGE_PROMPT.format(prompt=prompt, tools=TOOLS, calls=calls,
                                                                  answer=transcript.answer)}])
    verdict = "".join(b.text for b in response.content if b.type == "text").strip()
    return "" if verdict.startswith("FAITHFUL") else verdict.removeprefix("UNFAITHFUL").lstrip(": ") or verdict


def run_case(args, case: Case) -> Outcome:
    runtime_directory = os.environ.get("XDG_RUNTIME_DIR") or tempfile.gettempdir()
    # Short, since socket paths are limited to 107 bytes.
    with tempfile.TemporaryDirectory(prefix="mse-", dir=runtime_directory) as root:
        simulators = Simulators(args.build, Path(root))
        server = None
        try:
            for instance, setup in case.setup.items():
                simulators.start(instance, setup)
            server = McpServer(args.build / "multirotor-sim-mcp", Path(root), args.strip_descriptions,
                               args.generic_errors)
            transcript = converse(args, server, case.prompt.replace("{vehicle}", DEFAULT_VEHICLE))
            world = World(server, list(case.setup))
            try:
                passed = case.check(world, transcript)
                failure = "" if passed else "wrong outcome"
            except Exception as error:  # A check that trips over a missing simulator, say.
                passed, failure = False, f"check failed: {error!r}"
            if not transcript.finished:
                passed, failure = False, f"no answer within {args.max_turns} turns"
        finally:
            if server:
                server.close()
            simulators.stop()
    errors = sum(c.error for c in transcript.calls)
    unfaithful = judge(case.prompt.replace("{vehicle}", DEFAULT_VEHICLE), transcript) if args.judge and transcript.finished else ""
    return Outcome(case.name, passed, len(transcript.calls), errors, transcript, failure, unfaithful)


def describe_calls(transcript: Transcript) -> str:
    lines = []
    for c in transcript.calls:
        mark = "✗" if c.error else "→"
        result = c.result if len(c.result) <= 160 else c.result[:157] + "..."
        lines.append(f"      {c.name}({json.dumps(c.arguments)}) {mark} {result!r}")
    answer = transcript.answer.strip().replace("\n", " ")
    lines.append(f"      answer: {answer[:240]!r}")
    return "\n".join(lines)


def load_dotenv(path: Path):
    """Sets the variables of a .env file (KEY=value lines) that aren't set already."""
    if not path.is_file():
        return
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.removeprefix("export ").split("=", 1)
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        os.environ.setdefault(key.strip(), value)


def main():
    global DEFAULT_VEHICLE, TOOLS
    load_dotenv(Path(__file__).resolve().parent.parent / ".env")
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--model", default="gemma4:e2b",
                        help="an Ollama model, or a Claude model such as claude-haiku-5-5")
    parser.add_argument("--ollama", default=os.environ.get("OLLAMA_HOST", "http://localhost:11434"))
    parser.add_argument("--build", type=Path, default=Path(__file__).resolve().parent.parent / "build/release",
                        help="the build directory with the simulator, its ctl and MCP server")
    parser.add_argument("--case", action="append", default=[], help="run the cases whose names contain this")
    parser.add_argument("--runs", type=int, default=1, help="times to run each case")
    parser.add_argument("--max-turns", type=int, default=10, help="model turns before giving up on a case")
    parser.add_argument("--temperature", type=float, help="default: the model's")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--think", type=lambda v: v.lower() in ("1", "true", "yes"),
                        help="true or false to turn the model's thinking on or off; default: the model's")
    parser.add_argument("--num-ctx", type=int, help="the model's context length; default: Ollama's")
    parser.add_argument("--instructions-in-prompt", action="store_true",
                        help="put the server instructions before the prompt rather than in a system message, "
                             "for models whose Ollama template drops tool calls after one")
    parser.add_argument("--host-prompt", nargs="?", const="chat", metavar="FILE",
                        help="a host's system prompt before the server's instructions: mcp_chat.py's, "
                             "or the one in FILE")
    parser.add_argument("--no-instructions", action="store_true",
                        help="leave out the server's instructions, as some MCP hosts do")
    parser.add_argument("--strip-descriptions", action="store_true",
                        help="ablation: leave out the parameters' descriptions")
    parser.add_argument("--generic-errors", action="store_true",
                        help="ablation: replace every error result with just 'Error.'")
    parser.add_argument("--judge", action="store_true",
                        help=f"have {JUDGE_MODEL} check that each answer is faithful to the tool results")
    parser.add_argument("--default-vehicle", default=DEFAULT_VEHICLE,
                        help=f"the name of the vehicle each simulator starts with (default: {DEFAULT_VEHICLE}, "
                             "as the simulator's)")
    parser.add_argument("--jobs", type=int, default=1, help="runs at a time")
    parser.add_argument("--log", type=Path, help="append every run's transcript to this JSONL file")
    parser.add_argument("-v", "--verbose", action="store_true", help="show the calls of passing runs too")
    args = parser.parse_args()
    DEFAULT_VEHICLE = args.default_vehicle
    if not args.ollama.startswith("http"):
        args.ollama = "http://" + args.ollama

    cases = [c for c in CASES if not args.case or any(name in c.name for name in args.case)]
    if not cases:
        sys.exit(f"no case matches {args.case}; cases: {', '.join(c.name for c in CASES)}")
    for program in ("multirotor-sim", "multirotor-sim-ctl", "multirotor-sim-mcp"):
        if not (args.build / program).exists():
            sys.exit(f"{args.build / program} is missing; build first, or pass --build")
    if args.model.startswith("claude-") or args.judge:
        try:
            import anthropic  # noqa: F401
        except ImportError:
            sys.exit("Claude models need the anthropic package, as in eval/.venv: "
                     "python3 -m venv eval/.venv && eval/.venv/bin/pip install anthropic")
        if not (os.environ.get("ANTHROPIC_API_KEY") or os.environ.get("ANTHROPIC_AUTH_TOKEN")
                or (Path.home() / ".config/anthropic").is_dir()):
            sys.exit("Claude models need credentials: set ANTHROPIC_API_KEY, or log in with `ant auth login`")
    else:
        try:
            urllib.request.urlopen(f"{args.ollama}/api/version", timeout=5)
        except (urllib.error.URLError, OSError) as error:
            sys.exit(f"Ollama doesn't answer at {args.ollama}: {error}")

    TOOLS = tool_summary(args.build)
    ablations = [name for name, on in (("without instructions", args.no_instructions),
                                       ("without parameter descriptions", args.strip_descriptions),
                                       ("with generic errors", args.generic_errors),
                                       (f"with host prompt {args.host_prompt}", args.host_prompt)) if on]
    print(f"{args.model}, {len(cases)} cases × {args.runs} runs{''.join(', ' + a for a in ablations)}\n")
    log = args.log.open("a") if args.log else None
    outcomes: list[Outcome] = []

    def report(case: Case, run: int, outcome: Outcome, seconds: float):
        status = "pass" if outcome.passed else f"FAIL ({outcome.failure})"
        tokens = outcome.transcript.peak_prompt_tokens
        near_limit = " NEAR CONTEXT LIMIT" if args.num_ctx and tokens > 0.75 * args.num_ctx else ""
        print(f"  {case.name:24} {status:28} {outcome.calls} calls, {outcome.errors} errors, "
              f"{tokens} tokens{near_limit}, {seconds:.1f} s")
        if not outcome.passed or args.verbose:
            print(describe_calls(outcome.transcript))
        if outcome.unfaithful:
            print(f"      UNFAITHFUL: {outcome.unfaithful}")
        if log:
            log.write(json.dumps({"model": args.model, "ablations": ablations, "case": case.name, "run": run,
                                  "prompt": case.prompt.replace("{vehicle}", DEFAULT_VEHICLE), "passed": outcome.passed, "calls": outcome.calls, "errors": outcome.errors,
                                  "unfaithful": outcome.unfaithful, "peak_prompt_tokens": tokens,
                                  "messages": outcome.transcript.messages}, default=str) + "\n")
            log.flush()

    def timed(case: Case) -> tuple[Outcome, float]:
        started = time.monotonic()
        outcome = run_case(args, case)
        return outcome, time.monotonic() - started

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = {pool.submit(timed, case): (case, run) for case in cases for run in range(args.runs)}
        for future in as_completed(futures):
            case, run = futures[future]
            outcome, seconds = future.result()
            outcomes.append(outcome)
            report(case, run, outcome, seconds)

    print("\nBy case:")
    for case in cases:
        mine = [o for o in outcomes if o.case == case.name]
        passed = sum(o.passed for o in mine)
        unfaithful = sum(bool(o.unfaithful) for o in mine)
        print(f"  {case.name:24} {passed:2}/{len(mine)}" + (f", {unfaithful} unfaithful" if args.judge else ""))

    passed = sum(o.passed for o in outcomes)
    clean = sum(o.passed and o.errors == 0 for o in outcomes)
    print(f"\nPassed {passed} of {len(outcomes)} ({100 * passed / len(outcomes):.0f}%), "
          f"{clean} without an error result. "
          f"Calls per run: {statistics.mean(o.calls for o in outcomes):.1f}, "
          f"error results per run: {statistics.mean(o.errors for o in outcomes):.2f}. "
          f"Longest prompt: {max(o.transcript.peak_prompt_tokens for o in outcomes)} tokens."
          + (f" Unfaithful answers: {sum(bool(o.unfaithful) for o in outcomes)}." if args.judge else ""))
    if log:
        log.close()
    sys.exit(0 if passed == len(outcomes) else 1)


if __name__ == "__main__":
    main()
