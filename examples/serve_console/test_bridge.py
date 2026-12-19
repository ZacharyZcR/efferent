#!/usr/bin/env python3
"""Run the real HTTP bridge with this file standing in for the serve executable."""

import json
import os
import signal
import subprocess
import sys
import tempfile
import unittest
from http.client import HTTPConnection
from pathlib import Path

HERE = Path(__file__).resolve().parent
SID = "1a" * 16
REQUEST = "2b" * 16


def fake_serve():
    mode = os.environ["FAKE_SERVE"]
    seq = 0

    def emit(kind, **fields):
        nonlocal seq
        seq += 1
        print(json.dumps(dict(type=kind, seq=seq, sid=SID) | fields), flush=True)

    def state(epoch, turn, phase, lock=None):
        emit("state", epoch=epoch, turn_id=turn, phase=phase, job=None, lock=lock)

    assert sys.argv[2:6] == ["--robot", "sim", "--approval", "host"]
    emit("hello", version=1, robot="sim", pack="g1d", hardware=mode == "hardware",
         approval="tty" if mode == "tty" else "host", ping_ms=500, timeout_ms=1500)
    for index, line in enumerate(sys.stdin, 1):
        msg = json.loads(line)
        assert msg.pop("seq") == index and msg.pop("sid") == SID
        kind = msg["type"]
        if index == 1:
            assert mode not in ("hardware", "tty")
            assert msg == {"type": "open", "version": 1}
            if mode == "gap":
                seq += 1
            emit("ack", reply_to=1, sid="0" * 32 if mode == "sid" else SID)
            if mode == "exit":
                sys.exit(7)
            state(0, None, "idle")
        elif kind == "input":
            assert msg == dict(type="input", epoch=0, turn_id=None, text="pick 🍎")
            emit("ack", reply_to=index)
            state(3, 1, "thinking")
            emit("ping")
        elif kind == "pong":
            assert msg == {"type": "pong", "reply_to": seq}
            emit("event", epoch=0, turn_id=None, record={"kind": "hush", "t": 0})
        elif kind == "steer":
            assert msg == dict(type="steer", epoch=3, turn_id=1, text="change")
            emit("ack", reply_to=index)
            state(5, 2, "approval")
            emit("approval.request", epoch=5, turn_id=2, request_id=REQUEST, action="motion",
                 what="<test>\nplan", ttl_ms=0 if mode == "expired" else 15000)
        elif kind == "approve":
            assert msg == dict(type="approve", epoch=5, turn_id=2, request_id=REQUEST, allow=True)
            emit("ack", reply_to=index)
            emit("event", epoch=5, turn_id=2, record={"kind": "approval_end", "status": "allowed"})
            state(6, 2, "running")
        elif kind == "interrupt":
            assert msg == dict(type="interrupt", turn_id=2)
            emit("ack", reply_to=index)
            state(7, None, "idle", dict(kind="unconfirmed", id=4, why="hold"))
        elif kind == "confirm":
            assert msg == dict(type="confirm", epoch=7, turn_id=None, lock_id=4)
            emit("ack", reply_to=index)
            state(9, None, "idle", dict(kind="recoverable", id=5, why="fault"))
        elif kind == "recover":
            assert msg == dict(type="recover", epoch=9, turn_id=None, lock_id=5)
            emit("reject", reply_to=index, code="locked")
            state(9, None, "idle", dict(kind="fatal", id=6, why="fault"))
        else:
            raise AssertionError(kind)
    Path("eof").touch()


class TestBridge(unittest.TestCase):
    def start(self, mode="normal"):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.eof = Path(tmp.name, "eof")
        self.proc = subprocess.Popen(
            [sys.executable, HERE / "bridge.py", "--no-browser", "--efferent", Path(__file__).resolve()],
            cwd=tmp.name, env=dict(os.environ, FAKE_SERVE=mode), stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True)
        self.addCleanup(self.cleanup)
        self.origin = self.proc.stdout.readline().strip().rstrip("/")
        self.assertTrue(self.origin.startswith("http://127.0.0.1:"))
        self.host = self.origin.split("//")[1]

    def cleanup(self):
        if self.proc.poll() is None:
            self.proc.terminate()
        try:
            self.proc.communicate(timeout=4)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.communicate()
            raise

    def request(self, path, body=None, **headers):
        conn = HTTPConnection(self.host, timeout=4)
        self.addCleanup(conn.close)
        if path == "/events":
            headers["Accept"] = "text/event-stream"
        if body is not None:
            headers["Content-Type"] = "application/json"
        conn.request("GET" if body is None else "POST", path, body, headers)
        return conn.getresponse()

    def frame(self, kind, direction="efferent"):
        line = self.stream.readline()
        while line.startswith(b":"):
            self.stream.readline()
            line = self.stream.readline()
        self.assertTrue(line.startswith(b"data: "))
        self.assertEqual(self.stream.readline(), b"\n")
        item = json.loads(line[6:])
        self.assertEqual(item["direction"], direction)
        frame = item["frame"]
        self.assertEqual(frame["type"], kind)
        self.assertEqual(frame["sid"], SID)
        return frame

    def post(self, status=202, **cmd):
        data = json.dumps(dict(sid=SID) | cmd)
        response = self.request("/cmd", data, Origin=self.origin)
        self.assertEqual(response.status, status)
        if status == 202:
            self.frame(cmd["type"], "client")

    def connect(self, mode="normal"):
        self.start(mode)
        self.stream = self.request("/events", Origin=self.origin)
        self.addCleanup(self.stream.close)
        self.assertEqual(self.stream.status, 200)
        self.frame("hello")
        self.frame("open", "client")
        self.frame("ack")
        self.frame("state")

    def proposal(self):
        self.post(type="input", epoch=0, turn_id=None, text="pick 🍎")
        self.frame("ack")
        self.frame("state")
        ping = self.frame("ping")
        self.assertEqual(self.frame("pong", "client")["reply_to"], ping["seq"])
        self.frame("event")
        self.post(409, type="steer", epoch=0, turn_id=1, text="old")
        self.post(type="steer", epoch=3, turn_id=1, text="change")
        self.frame("ack")
        self.frame("state")
        return self.frame("approval.request")

    def test_full_session(self):
        self.connect()
        self.assertEqual(self.request("/events", Origin=self.origin).status, 409)
        self.assertEqual(self.proposal()["what"], "<test>\nplan")
        cmd = dict(type="approve", epoch=5, turn_id=2, request_id=REQUEST, allow=True)
        for invalid in ({"allow": 1}, {"request_id": "a" * 32}, {"turn_id": 1}, {"epoch": 6}):
            self.post(409, **(cmd | invalid))
        self.post(**cmd)
        self.frame("ack")
        self.frame("event")
        self.frame("state")
        self.post(409, **cmd)
        self.post(409, type="interrupt", turn_id=1)
        self.post(type="interrupt", turn_id=2)
        self.frame("ack")
        self.frame("state")
        self.post(409, type="confirm", epoch=7, turn_id=None, lock_id=3)
        self.post(type="confirm", epoch=7, turn_id=None, lock_id=4)
        self.frame("ack")
        self.frame("state")
        self.post(type="recover", epoch=9, turn_id=None, lock_id=5)
        self.assertEqual(self.frame("reject")["code"], "locked")
        self.frame("state")
        self.post(409, type="recover", epoch=9, turn_id=None, lock_id=6)
        self.proc.send_signal(signal.SIGINT)
        self.assertEqual(self.proc.wait(4), 0)
        self.assertTrue(self.eof.exists())

    def test_expired_no_default_allow(self):
        self.connect("expired")
        self.proposal()
        self.post(409, type="approve", epoch=5, turn_id=2, request_id=REQUEST, allow=True)
        self.proc.terminate()
        self.assertEqual(self.proc.wait(4), 0)
        self.assertTrue(self.eof.exists())

    def test_local_only(self):
        from examples.serve_console.bridge import Console
        with self.assertRaises(ValueError):
            Console(("0.0.0.0", 0), "sim", True)
        self.start()
        self.assertEqual(self.request("/").status, 200)
        for path, body in [("/", None), ("/events", None), ("/cmd", "{}")]:
            for headers in [dict(Host="example.org", Origin=self.origin), dict(Origin="null"),
                            dict(Origin="https://example.org"), {"Sec-Fetch-Site": "cross-site"}]:
                self.assertEqual(self.request(path, body, **headers).status, 403)
        self.assertEqual(self.request("/cmd", "{}").status, 403)

    def test_invalid_browser_commands_never_reach_serve(self):
        self.connect()
        valid = dict(type="input", epoch=0, turn_id=None, text="pick 🍎")
        for change in ({"seq": 2}, {"sid": "0" * 32}, {"text": " "}, {"text": "🍎" * 2049},
                       {"epoch": False}, {"type": "open"}, {"type": "pong"}):
            self.post(409, **(valid | change))
        self.assertEqual(self.request("/cmd", '{"type":"input","type":"steer"}',
                                      Origin=self.origin).status, 400)
        self.proposal()

    def test_bad_downlink_and_unsafe_hello_close_stdin(self):
        for mode in ("sid", "gap", "hardware", "tty"):
            with self.subTest(mode=mode):
                self.start(mode)
                self.assertEqual(self.proc.wait(4), 1)
                self.assertTrue(self.eof.exists())
                self.doCleanups()

    def test_browser_loss_closes_stdin(self):
        self.connect()
        self.stream.close()
        self.assertEqual(self.proc.wait(4), 0)
        self.assertTrue(self.eof.exists())

    def test_child_exit(self):
        self.start("exit")
        self.assertEqual(self.proc.wait(4), 7)


if __name__ == "__main__":
    if sys.argv[1:2] == ["serve"]:
        fake_serve()
    else:
        unittest.main()
