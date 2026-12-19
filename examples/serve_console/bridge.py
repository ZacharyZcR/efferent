#!/usr/bin/env python3
"""One browser tab, one private efferent serve process. Simulation only."""

import argparse
import json
import queue
import re
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

LOOPBACK = "127.0.0.1"
LIMIT = 65536
MAX = (1 << 53) - 1
NONCE = re.compile("[0-9a-f]{32}")
PAGE = Path(__file__).with_name("index.html")
DEMO = {
    "sim": {
        "pick apple": ("pick", {"object": "apple"}),
        "pick tangerine": ("pick", {"object": "tangerine"}),
        "home left": ("home", {"arm": "left"}),
    },
    "ext": {
        "pick red": ("pick", {"object_id": "red", "via_z": 0.18}),
        "carry to A": ("carry", {"pos": [0.52, -0.16, 0.18], "via_z": 0.18}),
        "carry to B": ("carry", {"pos": [0.52, 0.16, 0.18], "via_z": 0.18}),
    },
}


def demo_reply(messages, commands):
    """A scripted loopback Chat endpoint. Never interpret runtime notes as commands."""
    last = messages[-1]
    text = last.get("content")
    words = ""
    if last["role"] == "user" and isinstance(text, str) and text.startswith("[person, "):
        words = text.partition("] ")[2].strip()
    message = {"role": "assistant", "content": "Demo commands: " + ", ".join(commands)}
    if words in commands:
        name, args = commands[words]
        message.update(content=None, tool_calls=[{
            "id": f"demo_{len(messages)}", "type": "function",
            "function": {"name": name, "arguments": json.dumps(args)},
        }])
    reason = "tool_calls" if "tool_calls" in message else "stop"
    return {"choices": [{"message": message, "finish_reason": reason}]}


def unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate key")
    return obj


def decode(data):
    obj = json.loads(data.decode("utf-8"), object_pairs_hook=unique)
    if not isinstance(obj, dict):
        raise ValueError("expected object")
    return obj


def counter(n):
    return type(n) is int and 0 <= n <= MAX


def valid_turn(frame):
    return counter(frame["epoch"]) and (frame["turn_id"] is None or counter(frame["turn_id"]))


def matches(frame, state):
    return (valid_turn(frame) and frame["epoch"] == state["epoch"]
            and frame["turn_id"] == state["turn_id"])


class Console(ThreadingHTTPServer):
    timeout = 0.1

    def __init__(self, address, robot, demo):
        if address[0] != LOOPBACK:
            raise ValueError("only 127.0.0.1 is allowed")
        super().__init__(address, Handler)
        self.host = LOOPBACK if self.server_port == 80 else f"{LOOPBACK}:{self.server_port}"
        self.origin = "http://" + self.host
        self.robot = robot
        self.demo = DEMO[robot] if demo else {}
        self.done = threading.Event()
        self.guard = threading.Lock()
        self.events = queue.Queue(maxsize=128)
        self.attached = False
        self.sid = self.state = self.pending = None
        self.tx = self.rx = 0
        self.failed = False

    def publish(self, direction, frame):
        if not self.attached and frame["type"] in ("ping", "pong"):
            return
        item = {"direction": direction, "frame": frame}
        if frame["type"] == "hello":
            item["demo"] = list(self.demo)
        if frame["type"] == "approval.request":
            item["expires"] = self.deadline
        try:
            self.events.put_nowait(item)
        except queue.Full:
            self.done.set()
            raise OSError("browser stalled")

    # Both the pipe reader and HTTP commands hold guard across sequence assignment,
    # write and publication. A slow SSE consumer never owns this lock.
    def send(self, **command):
        self.tx += 1
        frame = dict(command, sid=self.sid, seq=self.tx)
        line = json.dumps(frame, ensure_ascii=False, separators=(",", ":")).encode()
        if self.tx >= MAX or len(line) > LIMIT:
            self.done.set()
            raise OSError("wire limit")
        try:
            self.child.stdin.write(line + b"\n")
            self.child.stdin.flush()
        except OSError:
            self.done.set()
            raise
        self.publish("client", frame)

    def receive(self, frame):
        kind = frame["type"]
        self.rx += 1
        if not counter(frame["seq"]) or frame["seq"] != self.rx or self.rx >= MAX:
            raise ValueError("sequence")
        if self.rx == 1:
            if (kind != "hello" or not NONCE.fullmatch(frame["sid"])
                    or not counter(frame["version"]) or frame["version"] != 1
                    or frame["robot"] != self.robot or frame["hardware"] is not False
                    or frame["approval"] != "host"):
                raise ValueError("expected simulated host approval")
            self.sid = frame["sid"]
            self.publish("efferent", frame)
            return self.send(type="open", version=1)
        if kind == "hello" or frame["sid"] != self.sid:
            raise ValueError("session")
        if kind == "state":
            lock = frame["lock"]
            if (not valid_turn(frame) or not isinstance(frame["phase"], str)
                    or (frame["job"] is not None and not counter(frame["job"]))
                    or (lock is not None and not counter(lock["id"]))):
                raise ValueError("state")
            if self.pending and (frame["phase"] != "approval" or lock != self.state["lock"]
                                 or not matches(self.pending, frame)):
                self.pending = None
            self.state = frame
        elif kind == "approval.request":
            if (self.state["phase"] != "approval" or not matches(frame, self.state)
                    or not NONCE.fullmatch(frame["request_id"]) or not counter(frame["ttl_ms"])
                    or not isinstance(frame["what"], str) or frame["turn_id"] is None):
                raise ValueError("approval")
            self.pending = frame
            self.deadline = time.monotonic() + frame["ttl_ms"] / 1000
        elif kind == "event" and frame["record"]["kind"] == "approval_end":
            self.pending = None
        self.publish("efferent", frame)
        if kind == "ping":
            self.send(type="pong", reply_to=self.rx)

    def read_frames(self):
        try:
            while True:
                line = self.child.stdout.readline(LIMIT + 1)
                if not line:
                    break
                if not line.endswith(b"\n"):
                    raise ValueError("incomplete frame")
                with self.guard:
                    if not self.done.is_set():
                        self.receive(decode(line))
        except (ValueError, TypeError, KeyError, RecursionError, OSError):
            print("Lost or invalid serve stream. Closing control.", file=sys.stderr)
            self.failed = True
        finally:
            self.done.set()

    def accept(self, cmd):
        s = self.state
        if (self.done.is_set() or not self.attached or not s or cmd["sid"] != self.sid
                or s["phase"] == "closing"):
            return False
        kind = cmd["type"]
        turn = cmd["turn_id"]
        if kind == "interrupt":
            return set(cmd) == {"type", "sid", "turn_id"} and counter(turn) and turn == s["turn_id"]
        if not matches(cmd, s):
            return False
        extra = cmd.keys() - {"type", "sid", "epoch", "turn_id"}
        lock = s["lock"]
        if kind in ("input", "steer"):
            text = cmd["text"]
            if (extra != {"text"} or lock or not isinstance(text, str)
                    or not text.strip() or len(text.encode()) > 8192):
                return False
            if kind == "input" and (turn is not None or s["phase"] != "idle"):
                return False
            if kind == "steer" and (not turn or s["phase"] not in ("thinking", "running", "approval")):
                return False
        elif kind == "approve":
            if (extra != {"request_id", "allow"} or type(cmd["allow"]) is not bool
                    or not self.pending or time.monotonic() >= self.deadline
                    or cmd["request_id"] != self.pending["request_id"]):
                return False
            self.pending = None
        elif kind in ("confirm", "recover"):
            required = "unconfirmed" if kind == "confirm" else "recoverable"
            if (extra != {"lock_id"} or turn is not None or s["phase"] != "idle"
                    or not lock or lock["kind"] != required or not counter(cmd["lock_id"])
                    or cmd["lock_id"] != lock["id"]):
                return False
        else:
            return False
        return True


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def trusted(self):
        h = self.headers
        origins = h.get_all("Origin", [])
        if h.get_all("Host") != [self.server.host]:
            return False
        if self.path == "/v1/chat/completions":
            # Only the native Chat client uses this endpoint.
            return not origins and "Sec-Fetch-Site" not in h
        if h.get("Sec-Fetch-Site", "same-origin") not in ("same-origin", "none"):
            return False
        if origins:
            return origins == [self.server.origin]
        # Direct navigation and same-origin EventSource may omit Origin.
        return self.command == "GET" and (self.path == "/" or h.get_all("Sec-Fetch-Site") == ["same-origin"])

    def respond(self, code, mime="text/plain", body=b""):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'none'; connect-src 'self'; "
                         "script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                         "frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not self.trusted():
            return self.respond(403)
        if self.path == "/":
            return self.respond(200, "text/html; charset=utf-8", PAGE.read_bytes())
        if self.path != "/events" or self.headers.get("Accept") != "text/event-stream":
            return self.respond(404)
        server = self.server
        with server.guard:
            occupied = server.attached
            server.attached = True
        if occupied:
            return self.respond(409)
        try:
            self.respond(200, "text/event-stream")
            while not server.done.is_set():
                try:
                    item = server.events.get(timeout=0.5)
                except queue.Empty:
                    self.wfile.write(b": connected\n\n")
                    continue
                if "expires" in item:
                    item["remaining"] = max(0, (item.pop("expires") - time.monotonic()) * 1000)
                self.wfile.write(b"data: " + json.dumps(item).encode() + b"\n\n")
        except OSError:
            pass
        finally:
            server.done.set()

    def do_POST(self):
        if not self.trusted():
            return self.respond(403)
        demo = self.path == "/v1/chat/completions" and self.server.demo
        if self.path != "/cmd" and not demo:
            return self.respond(404)
        try:
            size, = self.headers.get_all("Content-Length", [])
            size = int(size)
            if ("Transfer-Encoding" in self.headers or not 0 < size <= (4194304 if demo else LIMIT)
                    or self.headers.get_content_type() != "application/json"):
                return self.respond(400)
            data = self.rfile.read(size)
            if len(data) != size:
                return self.respond(400)
            obj = decode(data)
            if demo:
                reply = demo_reply(obj["messages"], demo)
                return self.respond(200, "application/json", json.dumps(reply).encode())
            with self.server.guard:
                accepted = self.server.accept(obj)
                if accepted:
                    del obj["sid"]
                    self.server.send(**obj)
        except (KeyError, IndexError, ValueError, TypeError, RecursionError, AttributeError):
            return self.respond(400)
        except OSError:
            return self.respond(503)
        self.respond(202 if accepted else 409)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--efferent", default="target/debug/efferent")
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--robot", choices=["sim", "ext"], default="sim")
    parser.add_argument("--driver-cmd", help="trusted tabletop simulator command for --robot ext")
    parser.add_argument("--base-url", help="local OpenAI-compatible API instead of the scripted demo")
    parser.add_argument("--model", default="local")
    args = parser.parse_args()
    if (args.robot == "ext") != bool(args.driver_cmd):
        parser.error("--robot ext and --driver-cmd must be used together")
    if args.base_url and not re.fullmatch(r"http://127\.0\.0\.1:\d+(/[\w./-]*)?", args.base_url):
        parser.error("expected http://127.0.0.1:PORT[/v1]")
    with Console((LOOPBACK, args.port), args.robot, not args.base_url) as server:
        command = [args.efferent, "serve", "--robot", args.robot, "--approval", "host",
                   "--provider", "openai", "--key", "none", "--model", args.model,
                   "--base-url", args.base_url or server.origin + "/v1"]
        if args.driver_cmd:
            command.extend(["--pack", "tabletop", "--driver-cmd", args.driver_cmd])
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: server.done.set())
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              start_new_session=True) as server.child:
            reader = threading.Thread(target=server.read_frames)
            reader.start()
            try:
                print(server.origin + "/", flush=True)
                if not args.no_browser:
                    threading.Thread(target=webbrowser.open, args=(server.origin + "/",), daemon=True).start()
                while not server.done.is_set() and server.child.poll() is None:
                    server.handle_request()
            finally:
                server.done.set()
                with server.guard:
                    server.child.stdin.close()
                reader.join()
            return server.child.wait() or int(server.failed)


if __name__ == "__main__":
    sys.exit(main())
