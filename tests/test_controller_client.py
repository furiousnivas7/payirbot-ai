"""
Tests for src/controller_client.py.

Unit tests run against a small fake controller (a thread serving a temporary
Unix socket). The integration test runs the real C++ controller
(pi_controller/build/payirbot_controller, mock backend) when it has been
built, and is skipped otherwise.

Run:
    python3 -m unittest discover -s tests -v
"""

import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

from controller_client import (  # noqa: E402
    ControllerClient,
    ControllerCommandError,
    ControllerProtocolError,
    ControllerUnavailable,
)

CONTROLLER_BINARY = os.path.join(ROOT, "pi_controller", "build", "payirbot_controller")


def short_tempdir():
    # Unix socket paths are limited to ~104 bytes; macOS TMPDIR can be long.
    return tempfile.mkdtemp(prefix="pbc", dir="/tmp" if os.path.isdir("/tmp") else None)


class FakeController:
    """Serves one connection; `reply(request_dict) -> str|None` builds each raw response line."""

    def __init__(self, path, reply):
        self.path = path
        self.reply = reply
        self.requests = []
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(path)
        self.server.listen(1)
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        try:
            conn, _ = self.server.accept()
        except OSError:
            return
        with conn:
            data = b""
            while True:
                try:
                    chunk = conn.recv(4096)
                except OSError:
                    return
                if not chunk:
                    return
                data += chunk
                while b"\n" in data:
                    line, _, data = data.partition(b"\n")
                    request = json.loads(line)
                    self.requests.append(request)
                    response = self.reply(request)
                    if response is None:
                        return  # simulate the controller dropping the connection
                    try:
                        conn.sendall(response.encode() + b"\n")
                    except OSError:
                        return  # the client hung up first (some tests do this on purpose)

    def close(self):
        self.server.close()
        self.thread.join(timeout=2)


def ok_reply(request):
    body = {"ok": True, "id": request["id"], "command": request["command"], "state": "IDLE", "message": "ok"}
    if request["command"] == "STATUS":
        body["status"] = {"state": "IDLE", "movementPermitted": False}
    if request["command"] == "DIAGNOSTICS":
        body["diagnostics"] = {"lastScan": None}
    return json.dumps(body)


class ControllerClientTest(unittest.TestCase):
    def setUp(self):
        self.dir = short_tempdir()
        self.path = os.path.join(self.dir, "c.sock")
        self.fake = None

    def tearDown(self):
        if self.fake:
            self.fake.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def serve(self, reply):
        self.fake = FakeController(self.path, reply)

    def test_unavailable_when_no_controller(self):
        with self.assertRaises(ControllerUnavailable):
            ControllerClient(self.path, timeout=0.5).connect()

    def test_status_and_request_format(self):
        self.serve(ok_reply)
        with ControllerClient(self.path) as client:
            self.assertEqual(client.status()["state"], "IDLE")
            client.start()
            client.emergency_stop()
            self.assertEqual(client.diagnostics(), {"lastScan": None})
        commands = [r["command"] for r in self.fake.requests]
        self.assertEqual(commands, ["STATUS", "START", "EMERGENCY_STOP", "DIAGNOSTICS"])
        self.assertEqual(self.fake.requests[1]["mode"], "LINE_FOLLOW")
        ids = [r["id"] for r in self.fake.requests]
        self.assertEqual(ids, sorted(set(ids)))  # unique and increasing

    def test_refusal_raises_command_error_with_code(self):
        def refuse(request):
            return json.dumps({"ok": False, "id": request["id"], "state": "IDLE",
                               "error": {"code": "NOT_PERMITTED", "message": "0/3 clear scans"}})
        self.serve(refuse)
        with ControllerClient(self.path) as client:
            with self.assertRaises(ControllerCommandError) as caught:
                client.start()
            self.assertEqual(caught.exception.code, "NOT_PERMITTED")
            self.assertIn("0/3", caught.exception.message)
            self.assertFalse(client.request("START")["ok"])  # request() does not raise

    def test_mismatched_id_is_a_protocol_error(self):
        self.serve(lambda r: json.dumps({"ok": True, "id": r["id"] + 100}))
        with ControllerClient(self.path) as client:
            with self.assertRaises(ControllerProtocolError):
                client.request("STATUS")
            self.assertFalse(client.connected)

    def test_invalid_json_response_is_a_protocol_error(self):
        self.serve(lambda r: "this is not json")
        with ControllerClient(self.path) as client:
            with self.assertRaises(ControllerProtocolError):
                client.request("STATUS")

    def test_response_without_ok_is_a_protocol_error(self):
        self.serve(lambda r: json.dumps({"id": r["id"]}))
        with ControllerClient(self.path) as client:
            with self.assertRaises(ControllerProtocolError):
                client.request("STATUS")

    def test_dropped_connection_is_unavailable(self):
        self.serve(lambda r: None)
        client = ControllerClient(self.path)
        with self.assertRaises(ControllerUnavailable):
            client.request("STATUS")
        self.assertFalse(client.connected)

    def test_timeout_is_unavailable(self):
        self.serve(lambda r: (time.sleep(1.0), ok_reply(r))[1])
        client = ControllerClient(self.path, timeout=0.2)
        with self.assertRaises(ControllerUnavailable):
            client.request("STATUS")
        client.close()


@unittest.skipUnless(os.path.exists(CONTROLLER_BINARY), "C++ controller not built (pi_controller/build)")
class RealControllerIntegrationTest(unittest.TestCase):
    """Runs the real C++ controller with the mock backend: no hardware is touched."""

    def setUp(self):
        self.dir = short_tempdir()
        self.path = os.path.join(self.dir, "controller.sock")
        self.process = subprocess.Popen(
            [CONTROLLER_BINARY, "--backend", "mock", "--socket", self.path, "--run-seconds", "20"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 5
        while not os.path.exists(self.path) and time.time() < deadline:
            time.sleep(0.05)
        self.assertTrue(os.path.exists(self.path), "controller socket did not appear")

    def tearDown(self):
        self.process.terminate()
        output, _ = self.process.communicate(timeout=10)
        self.output = output
        shutil.rmtree(self.dir, ignore_errors=True)
        self.assertEqual(self.process.returncode, 0, output)
        self.assertIn("Shutdown complete: all outputs LOW, STBY LOW", output)

    def test_fail_safe_protocol_round_trip(self):
        with ControllerClient(self.path) as client:
            status = client.status()
            self.assertEqual(status["state"], "IDLE")
            self.assertTrue(status["motors"]["powerLocked"])
            self.assertEqual(status["motors"]["leftSpeed"], 0)

            # Mock backend: nothing answers on ECHO, so the sensors fault and
            # the safety lock must refuse movement.
            time.sleep(0.5)
            with self.assertRaises(ControllerCommandError) as caught:
                client.start()
            self.assertEqual(caught.exception.code, "NOT_PERMITTED")
            diagnostics = client.diagnostics()
            self.assertEqual(diagnostics["status"]["safety"]["state"], "SENSOR_FAULT")
            self.assertEqual(diagnostics["lastScan"]["left"]["status"], "NoEcho")

            self.assertEqual(client.emergency_stop()["state"], "EMERGENCY_STOP")
            with self.assertRaises(ControllerCommandError) as caught:
                client.resume()
            self.assertEqual(caught.exception.code, "EMERGENCY_STOP_ACTIVE")
            self.assertEqual(client.reset()["state"], "IDLE")

            bad = client.request("FLY")
            self.assertFalse(bad["ok"])
            self.assertEqual(bad["error"]["code"], "UNKNOWN_COMMAND")
            self.assertEqual(client.status()["motors"]["rightSpeed"], 0)

    def test_raw_malformed_input_does_not_break_the_controller(self):
        raw = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        raw.settimeout(2)
        raw.connect(self.path)
        raw.sendall(b"{not json\n")
        reply = json.loads(raw.makefile().readline())
        self.assertEqual(reply["error"]["code"], "INVALID_JSON")
        raw.sendall(b"x" * 10000)  # no newline, over the 4096-byte limit
        reply = json.loads(raw.makefile().readline())
        self.assertEqual(reply["error"]["code"], "MESSAGE_TOO_LARGE")
        raw.close()
        with ControllerClient(self.path) as client:  # still serving
            self.assertEqual(client.status()["state"], "IDLE")


if __name__ == "__main__":
    unittest.main()
