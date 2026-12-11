"""
Tests for src/robot_link.py (Phase 8.2) and the one-shot emergency stop.

A fake multi-connection controller (threads on a temporary Unix socket)
checks the exact protocol behaviour; the real C++ controller
(pi_controller/build/payirbot_controller, mock backend: no GPIO) is used for
restart/reconnect and emergency-stop tests when it has been built.

Run:
    python3 -m unittest discover -s tests -v
"""

import importlib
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

import robot_link  # noqa: E402
from controller_client import (  # noqa: E402
    ControllerClient,
    ControllerCommandError,
    ControllerProtocolError,
    ControllerUnavailable,
    send_emergency_stop,
)
from robot_link import RobotLink, get_robot_link, find_robot_link, THREAD_NAME_PREFIX  # noqa: E402

CONTROLLER_BINARY = os.path.join(ROOT, "pi_controller", "build", "payirbot_controller")


def short_tempdir():
    return tempfile.mkdtemp(prefix="pbl", dir="/tmp" if os.path.isdir("/tmp") else None)


def wait_until(predicate, timeout=5.0, step=0.02):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(step)
    return predicate()


class FakeServer:
    """Multi-connection fake controller. Records (connection, command, time)."""

    def __init__(self, path, state="IDLE", permitted=True):
        self.path = path
        self.state = state
        self.permitted = permitted
        self.hang = False             # read requests but never answer
        self.estop_reply = None       # override the EMERGENCY_STOP response dict
        self.requests = []
        self.connections = 0
        self.lock = threading.Lock()
        self.conns = []
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(path)
        self.sock.listen(16)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, _ = self.sock.accept()
            except OSError:
                return
            with self.lock:
                self.connections += 1
                number = self.connections
                self.conns.append(conn)
            threading.Thread(target=self._serve, args=(conn, number), daemon=True).start()

    def _serve(self, conn, number):
        buffer = b""
        while True:
            try:
                data = conn.recv(65536)
            except OSError:
                return
            if not data:
                return
            buffer += data
            while b"\n" in buffer:
                line, _, buffer = buffer.partition(b"\n")
                reply = self._handle(number, json.loads(line))
                if reply is not None:
                    try:
                        conn.sendall((json.dumps(reply) + "\n").encode())
                    except OSError:
                        return

    def _handle(self, number, request):
        command = request.get("command")
        with self.lock:
            self.requests.append((number, command, time.monotonic()))
            if self.hang:
                return None
            ok, code = True, ""
            if command == "START":
                if self.state == "IDLE" and self.permitted:
                    self.state = "LINE_FOLLOWING"
                else:
                    ok, code = False, "NOT_PERMITTED"
            elif command == "RESUME":
                if self.state in ("SAFETY_STOP", "LINE_LOST") and self.permitted:
                    self.state = "LINE_FOLLOWING"
                else:
                    ok, code = False, "INVALID_STATE"
            elif command == "STOP":
                if self.state not in ("EMERGENCY_STOP", "ERROR"):
                    self.state = "IDLE"
            elif command == "EMERGENCY_STOP":
                if self.estop_reply is not None:
                    return dict(self.estop_reply, id=request.get("id"))
                self.state = "EMERGENCY_STOP"
            elif command == "RESET":
                self.state = "IDLE"
            reply = {"ok": ok, "id": request.get("id"), "command": command, "state": self.state}
            if ok:
                reply["message"] = "ok"
            else:
                reply["error"] = {"code": code, "message": "refused by fake"}
            if command == "STATUS":
                reply["status"] = {"state": self.state, "movementPermitted": self.permitted}
            return reply

    def commands(self, since=0.0):
        with self.lock:
            return [c for (_, c, t) in self.requests if t >= since]

    def drop_all(self):
        """Close every client connection (like a controller-side disconnect)."""
        with self.lock:
            conns, self.conns = self.conns, []
        for conn in conns:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()

    def close(self):
        self.drop_all()
        self.sock.close()
        try:
            os.unlink(self.path)
        except OSError:
            pass


class FakeServerTestCase(unittest.TestCase):
    def setUp(self):
        self.dir = short_tempdir()
        self.path = os.path.join(self.dir, "c.sock")
        self.server = FakeServer(self.path)
        self.links = []

    def tearDown(self):
        for link in self.links:
            link.close()
        self.server.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def link(self, **options):
        link = RobotLink(self.path, **options).start()
        self.links.append(link)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "connected"))
        return link


class HeartbeatTest(FakeServerTestCase):
    def test_status_every_half_second_on_one_connection(self):
        link = self.link()
        start = time.monotonic()
        time.sleep(2.3)
        status_times = [t for (_, c, t) in self.server.requests if c == "STATUS" and t >= start]
        self.assertGreaterEqual(len(status_times), 4)        # 0.5 s interval
        gaps = [b - a for a, b in zip(status_times, status_times[1:])]
        self.assertLess(max(gaps), 0.9)                       # well under the controller's 2 s
        self.assertEqual(self.server.connections, 1)
        self.assertEqual(set(self.server.commands()), {"STATUS"})  # nothing but heartbeats
        snap = link.snapshot()
        self.assertEqual(snap.state, "IDLE")
        self.assertLess(snap.status_age, 1.0)

    def test_snapshot_does_not_touch_the_socket(self):
        link = self.link()
        self.server.hang = True        # the controller stops answering
        t0 = time.monotonic()
        for _ in range(100):
            link.snapshot()
        self.assertLess(time.monotonic() - t0, 0.2)

    def test_heartbeat_interval_is_bounded_by_the_controller_timeout(self):
        with self.assertRaises(ValueError):
            RobotLink(self.path, heartbeat_interval=2.5)

    def test_close_stops_the_thread_and_closes_the_connection(self):
        link = self.link()
        link.close()
        self.assertFalse(link.alive)
        self.assertEqual(link.snapshot().connection, "closed")
        count = len(self.server.requests)
        time.sleep(0.8)
        self.assertEqual(len(self.server.requests), count)


class ConcurrencyTest(FakeServerTestCase):
    def test_many_sessions_share_one_connection_without_mixing_replies(self):
        link = self.link()
        errors = []

        def session():
            for _ in range(25):
                outcome = link.command("STATUS")
                if not outcome.ok or outcome.command != "STATUS":
                    errors.append(outcome)

        threads = [threading.Thread(target=session) for _ in range(8)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(errors, [])
        self.assertEqual(self.server.connections, 1)
        self.assertEqual(link.snapshot().connection, "connected")


class ContinueMovingTest(FakeServerTestCase):
    def check(self, state, expected_command, ok):
        self.server.state = state
        link = self.link()
        before = time.monotonic()
        outcome = link.continue_moving()
        sent = [c for c in self.server.commands(before) if c != "STATUS"]
        self.assertEqual(outcome.ok, ok, outcome)
        self.assertEqual(sent, [expected_command] if expected_command else [])
        return outcome

    def test_idle_sends_start(self):
        self.check("IDLE", "START", True)

    def test_safety_stop_sends_resume(self):
        self.check("SAFETY_STOP", "RESUME", True)

    def test_line_lost_sends_resume(self):
        self.check("LINE_LOST", "RESUME", True)

    def test_already_following_sends_nothing(self):
        self.check("LINE_FOLLOWING", None, True)

    def test_emergency_stop_is_never_continued(self):
        outcome = self.check("EMERGENCY_STOP", None, False)
        self.assertEqual(outcome.code, "INVALID_STATE")
        self.assertIn("RESET", outcome.message)

    def test_refusal_is_reported(self):
        self.server.permitted = False
        outcome = self.check("IDLE", "START", False)
        self.assertEqual(outcome.code, "NOT_PERMITTED")
        self.assertEqual(self.links[0].snapshot().last_command.code, "NOT_PERMITTED")


class ReconnectTest(FakeServerTestCase):
    def test_reconnect_is_explicit_and_never_restarts_movement(self):
        self.server.state = "LINE_FOLLOWING"
        link = self.link(backoff_initial=0.1, backoff_max=0.4)
        dropped_at = time.monotonic()
        self.server.state = "IDLE"     # a controller stops the robot when its client disconnects
        self.server.drop_all()
        self.assertTrue(wait_until(lambda: link.snapshot().reconnected, timeout=5))
        snap = link.snapshot()
        self.assertEqual(snap.connection, "connected")
        self.assertEqual(snap.reconnect_count, 1)
        self.assertEqual(self.server.connections, 2)
        time.sleep(0.6)
        self.assertEqual(set(self.server.commands(dropped_at)), {"STATUS"})  # no START / RESUME

        refused = link.continue_moving()
        self.assertFalse(refused.ok)
        self.assertEqual(refused.code, "RECONNECTED")
        self.assertNotIn("START", self.server.commands(dropped_at))
        self.assertTrue(link.command("STOP").ok)     # stopping is always allowed

        link.acknowledge_reconnect()
        self.assertTrue(link.continue_moving().ok)  # only after the operator acknowledged
        self.assertIn("START", self.server.commands(dropped_at))

    def test_no_movement_command_while_disconnected(self):
        link = self.link(backoff_initial=0.2, backoff_max=1.0)
        self.server.close()            # controller gone
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "disconnected"))
        outcome = link.continue_moving()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "UNAVAILABLE")
        stop = link.command("STOP")
        self.assertFalse(stop.ok)
        self.assertEqual(stop.code, "UNAVAILABLE")
        self.assertTrue(link.snapshot().last_error)


class FlakyClient:
    """client_factory stand-in that never connects; records attempt times."""
    attempts = []

    def __init__(self, path, timeout):
        self.connected = False
        self.lock = threading.RLock()

    def status(self):
        FlakyClient.attempts.append(time.monotonic())
        raise ControllerUnavailable("no controller")

    def close(self):
        pass


class BackoffTest(unittest.TestCase):
    def test_reconnect_backoff_grows_and_is_capped(self):
        FlakyClient.attempts = []
        link = RobotLink("/nonexistent", backoff_initial=0.05, backoff_max=0.2, client_factory=FlakyClient).start()
        try:
            time.sleep(1.3)
            snap = link.snapshot()
        finally:
            link.close()
        gaps = [b - a for a, b in zip(FlakyClient.attempts, FlakyClient.attempts[1:])]
        self.assertGreaterEqual(len(gaps), 4)
        self.assertLess(gaps[0], 0.15)                         # starts short
        self.assertGreater(gaps[3], 0.15)                      # grows
        self.assertLess(max(gaps), 0.2 + 0.15)                 # capped at backoff_max
        self.assertEqual(snap.connection, "disconnected")
        self.assertIn("no controller", snap.last_error)
        self.assertLessEqual(snap.retry_in, 0.2)


class SingletonTest(FakeServerTestCase):
    def link_threads(self):
        return [t for t in threading.enumerate() if t.name == THREAD_NAME_PREFIX + self.path and t.is_alive()]

    def test_one_link_and_one_thread_per_process_even_after_module_reload(self):
        first = get_robot_link(self.path)
        self.links.append(first)
        second = get_robot_link(self.path)
        self.assertIs(first, second)
        reloaded = importlib.reload(robot_link)           # what Streamlit does on a code change
        third = reloaded.get_robot_link(self.path)
        self.assertIs(first, third)
        self.assertEqual(len(self.link_threads()), 1)
        self.assertTrue(wait_until(lambda: first.snapshot().connection == "connected"))
        self.assertEqual(self.server.connections, 1)

    def test_a_closed_link_is_replaced(self):
        first = get_robot_link(self.path)
        first.close()
        self.assertIsNone(find_robot_link(self.path))
        second = get_robot_link(self.path)
        self.links.append(second)
        self.assertIsNot(first, second)
        self.assertEqual(len(self.link_threads()), 1)


class EmergencyStopFakeTest(FakeServerTestCase):
    def test_estop_does_not_wait_for_the_shared_lock(self):
        link = self.link()
        held = threading.Event()
        release = threading.Event()

        def hold():
            with link._client.lock:   # e.g. a slow request in another session
                held.set()
                release.wait(5)

        holder = threading.Thread(target=hold)
        holder.start()
        held.wait(2)
        t0 = time.monotonic()
        outcome = link.emergency_stop()
        elapsed = time.monotonic() - t0
        release.set()
        holder.join()
        self.assertTrue(outcome.ok, outcome)
        self.assertEqual(outcome.state, "EMERGENCY_STOP")
        self.assertLess(elapsed, 0.5)
        self.assertGreaterEqual(self.server.connections, 2)   # its own connection

    def test_unanswered_estop_is_reported_as_not_confirmed(self):
        link = self.link()
        self.server.hang = True
        outcome = link.emergency_stop()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "UNAVAILABLE")
        self.assertIn("not confirmed", outcome.message)

    def test_refused_estop_is_reported(self):
        link = self.link()
        self.server.estop_reply = {"ok": False, "command": "EMERGENCY_STOP", "state": "IDLE",
                                   "error": {"code": "SHUT_DOWN", "message": "controller is shut down"}}
        outcome = link.emergency_stop()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "SHUT_DOWN")

    def test_ok_without_a_stopped_state_is_not_success(self):
        link = self.link()
        self.server.estop_reply = {"ok": True, "command": "EMERGENCY_STOP", "state": "LINE_FOLLOWING"}
        outcome = link.emergency_stop()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "PROTOCOL_ERROR")

    def test_estop_with_no_controller_is_reported(self):
        outcome = RobotLink(os.path.join(self.dir, "missing.sock")).emergency_stop()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "UNAVAILABLE")


@unittest.skipUnless(os.path.exists(CONTROLLER_BINARY), "C++ controller not built (pi_controller/build)")
class RealControllerTest(unittest.TestCase):
    """The real C++ controller, mock backend (no GPIO, motor power locked)."""

    def setUp(self):
        self.dir = short_tempdir()
        self.path = os.path.join(self.dir, "c.sock")
        self.procs = []
        self.links = []
        self.clients = []

    def tearDown(self):
        for link in self.links:
            link.close()
        for client in self.clients:
            client.close()
        for proc in self.procs:
            if proc.poll() is None:
                proc.terminate()
                proc.wait(5)
            if proc.stdout is not None:
                proc.stdout.close()
        shutil.rmtree(self.dir, ignore_errors=True)

    def start_controller(self):
        proc = subprocess.Popen([CONTROLLER_BINARY, "--backend", "mock", "--socket", self.path, "--run-seconds", "60"],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.procs.append(proc)

        def up():
            try:
                with ControllerClient(self.path, timeout=0.5) as c:
                    return c.status() is not None
            except Exception:
                return False

        self.assertTrue(wait_until(up, timeout=10))
        return proc

    def stop_controller(self, proc):
        proc.terminate()
        output = proc.communicate(timeout=10)[0].decode()
        self.assertEqual(proc.returncode, 0, output)
        self.assertIn("Shutdown complete: all outputs LOW, STBY LOW", output)

    def test_controller_restart_reconnects_without_moving(self):
        proc = self.start_controller()
        link = RobotLink(self.path, backoff_initial=0.2, backoff_max=1.0).start()
        self.links.append(link)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "connected"))
        self.stop_controller(proc)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "disconnected", timeout=5))
        self.start_controller()
        self.assertTrue(wait_until(lambda: link.snapshot().reconnected, timeout=10))
        snap = link.snapshot()
        self.assertEqual(snap.state, "IDLE")                    # a restarted controller is IDLE
        self.assertEqual(snap.status["motors"]["leftSpeed"], 0.0)
        self.assertTrue(snap.status["motors"]["powerLocked"])
        self.assertEqual(link.continue_moving().code, "RECONNECTED")

    def test_estop_with_shared_lock_held_is_confirmed_by_the_controller(self):
        self.start_controller()
        link = RobotLink(self.path).start()
        self.links.append(link)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "connected"))
        with link._client.lock:                     # shared connection blocked
            t0 = time.monotonic()
            outcome = link.emergency_stop()
            elapsed = time.monotonic() - t0
        self.assertTrue(outcome.ok, outcome)
        self.assertEqual(outcome.state, "EMERGENCY_STOP")
        self.assertLess(elapsed, 0.5)
        self.assertTrue(wait_until(lambda: link.snapshot().state == "EMERGENCY_STOP"))
        self.assertEqual(link.continue_moving().code, "INVALID_STATE")   # latched
        self.assertTrue(link.command("RESET").ok)
        self.assertTrue(wait_until(lambda: link.snapshot().state == "IDLE"))

    def test_estop_is_confirmed_even_when_all_client_slots_are_taken(self):
        self.start_controller()
        for _ in range(4):                          # the controller's client limit
            client = ControllerClient(self.path).connect()
            client.status()
            self.clients.append(client)
        response = send_emergency_stop(self.path)
        self.assertTrue(response["ok"])
        self.assertEqual(response["state"], "EMERGENCY_STOP")
        self.assertIn("warning", response)          # told it was a restricted connection
        self.assertEqual(self.clients[0].status()["state"], "EMERGENCY_STOP")

    def test_start_is_refused_by_the_real_controller_and_reported(self):
        # Mock backend: no echo simulator, so the sensors fault and movement
        # is never permitted.
        self.start_controller()
        link = RobotLink(self.path).start()
        self.links.append(link)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "connected"))
        outcome = link.continue_moving()
        self.assertFalse(outcome.ok)
        self.assertEqual(outcome.code, "NOT_PERMITTED")
        self.assertEqual(link.snapshot().status["motors"]["leftSpeed"], 0.0)

    def test_link_keeps_one_connection_alive_past_the_client_timeout(self):
        self.start_controller()
        link = RobotLink(self.path).start()
        self.links.append(link)
        self.assertTrue(wait_until(lambda: link.snapshot().connection == "connected"))
        time.sleep(3.0)                             # > the controller's 2 s client timeout
        snap = link.snapshot()
        self.assertEqual(snap.connection, "connected")
        self.assertEqual(snap.reconnect_count, 0)
        self.assertLess(snap.status_age, 1.0)


if __name__ == "__main__":
    unittest.main()
