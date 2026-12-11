"""
Client for the PayirBot C++ hardware controller (pi_controller/).

Talks to the controller over its local Unix domain socket using one JSON
object per line. Standard library only, so it runs on the Pi without extra
packages. It does not touch GPIO: the C++ controller owns the hardware.

    from controller_client import ControllerClient

    with ControllerClient() as robot:          # default socket path below
        print(robot.status()["state"])         # "IDLE", "LINE_FOLLOWING", ...
        robot.start()                          # raises ControllerCommandError if refused
        robot.emergency_stop()

Safety rules enforced by the controller (not by this client):
  - START/RESUME are refused unless three consecutive clear obstacle scans
    have been seen and the last scan is fresh.
  - The client that starts the robot must keep sending requests (status() is
    enough) at least every 2 s, and closing its connection stops the robot.
    Keep one ControllerClient open for as long as the robot should move.
  - EMERGENCY_STOP latches until reset().

Thread safety (Phase 8.2): one ControllerClient may be shared by several
threads; each request/response pair runs under an internal lock, so replies
can never be mixed up. For an emergency stop that must not wait for that
lock (or for a busy/dead shared connection), use send_emergency_stop(),
which opens its own one-shot connection.
"""

import itertools
import json
import os
import socket
import threading

DEFAULT_SOCKET_PATH = os.environ.get("PAYIRBOT_CONTROLLER_SOCKET", "/run/payirbot/controller.sock")
MAX_RESPONSE_BYTES = 1 << 20


class ControllerUnavailable(Exception):
    """The controller socket could not be reached, or the connection broke."""


class ControllerProtocolError(Exception):
    """The controller sent something that is not a valid response."""


class ControllerCommandError(Exception):
    """The controller refused a command (e.g. NOT_PERMITTED, EMERGENCY_STOP_ACTIVE)."""

    def __init__(self, code, message, response):
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message
        self.response = response


class ControllerClient:
    def __init__(self, socket_path=DEFAULT_SOCKET_PATH, timeout=2.0):
        self.socket_path = socket_path
        self.timeout = timeout
        self._sock = None
        self._buffer = b""
        self._ids = itertools.count(1)
        self._lock = threading.RLock()  # one request/response pair at a time

    # ── connection ──────────────────────────────────────────────────────
    def connect(self):
        with self._lock:
            return self._connect_locked()

    def _connect_locked(self):
        if self._sock is not None:
            return self
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.timeout)
        try:
            sock.connect(self.socket_path)
        except OSError as error:
            sock.close()
            raise ControllerUnavailable(f"cannot connect to {self.socket_path}: {error}") from error
        self._sock = sock
        self._buffer = b""
        return self

    def close(self):
        with self._lock:
            self._close_locked()

    def _close_locked(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None
                self._buffer = b""

    @property
    def connected(self):
        return self._sock is not None

    @property
    def lock(self):
        """The request lock (re-entrant): hold it to run several requests as one step."""
        return self._lock

    def __enter__(self):
        return self.connect()

    def __exit__(self, *exc):
        self.close()

    # ── requests ────────────────────────────────────────────────────────
    def request(self, command, **fields):
        """Send one command and return the parsed response (ok or not)."""
        with self._lock:
            return self._request_locked(command, **fields)

    def _request_locked(self, command, **fields):
        if self._sock is None:
            self._connect_locked()
        request_id = next(self._ids)
        message = {"command": command, "id": request_id, **fields}
        line = json.dumps(message, separators=(",", ":")) + "\n"
        try:
            self._sock.sendall(line.encode("utf-8"))
            raw = self._read_line()
        except (ControllerUnavailable, ControllerProtocolError):
            self._close_locked()  # never keep a half-read or dead connection
            raise
        except (OSError, socket.timeout) as error:
            self._close_locked()
            raise ControllerUnavailable(f"{command}: connection failed: {error}") from error
        try:
            response = json.loads(raw)
        except ValueError as error:
            self._close_locked()
            raise ControllerProtocolError(f"{command}: invalid JSON response: {raw[:200]!r}") from error
        if not isinstance(response, dict) or not isinstance(response.get("ok"), bool):
            self._close_locked()
            raise ControllerProtocolError(f"{command}: malformed response: {response!r}")
        if "id" in response and response["id"] != request_id:
            self._close_locked()
            raise ControllerProtocolError(f"{command}: response id {response['id']!r} != request id {request_id}")
        return response

    def command(self, command, **fields):
        """Like request(), but raises ControllerCommandError when refused."""
        response = self.request(command, **fields)
        if not response["ok"]:
            error = response.get("error") or {}
            raise ControllerCommandError(error.get("code", "UNKNOWN"), error.get("message", ""), response)
        return response

    def _read_line(self):
        while b"\n" not in self._buffer:
            chunk = self._sock.recv(65536)
            if not chunk:
                raise ControllerUnavailable("controller closed the connection")
            self._buffer += chunk
            if len(self._buffer) > MAX_RESPONSE_BYTES:
                raise ControllerProtocolError("response too large")
        line, _, self._buffer = self._buffer.partition(b"\n")
        return line.decode("utf-8")

    # ── commands ────────────────────────────────────────────────────────
    def status(self):
        return self.command("STATUS")["status"]

    def diagnostics(self):
        return self.command("DIAGNOSTICS")["diagnostics"]

    def start(self, mode="LINE_FOLLOW"):
        return self.command("START", mode=mode)

    def stop(self):
        return self.command("STOP")

    def resume(self):
        return self.command("RESUME")

    def emergency_stop(self):
        return self.command("EMERGENCY_STOP")

    def reset(self):
        return self.command("RESET")


_ESTOP_IDS = itertools.count(1)


def send_emergency_stop(socket_path=DEFAULT_SOCKET_PATH, timeout=1.0):
    """
    EMERGENCY_STOP over a NEW one-shot connection (Phase 8.2).

    Independent of any shared ControllerClient and its lock, so a busy, slow
    or broken shared connection cannot delay it. The controller accepts it
    even when all regular client slots are taken.

    Returns the controller's response only if it confirmed the stop
    (ok == true). Otherwise raises ControllerUnavailable (no connection, no
    or partial answer), ControllerProtocolError (garbled answer) or
    ControllerCommandError (refused). Never reports success without a
    successful controller response.
    """
    request_id = f"estop-{os.getpid()}-{next(_ESTOP_IDS)}"
    line = json.dumps({"command": "EMERGENCY_STOP", "id": request_id}, separators=(",", ":")) + "\n"
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        try:
            sock.connect(socket_path)
            sock.sendall(line.encode("utf-8"))
            buffer = b""
            while b"\n" not in buffer:
                chunk = sock.recv(65536)
                if not chunk:
                    raise ControllerUnavailable("EMERGENCY_STOP: controller closed the connection without answering")
                buffer += chunk
                if len(buffer) > MAX_RESPONSE_BYTES:
                    raise ControllerProtocolError("EMERGENCY_STOP: response too large")
        except (OSError, socket.timeout) as error:
            raise ControllerUnavailable(f"EMERGENCY_STOP not confirmed: {error}") from error
    finally:
        sock.close()
    raw = buffer.partition(b"\n")[0].decode("utf-8", errors="replace")
    try:
        response = json.loads(raw)
    except ValueError as error:
        raise ControllerProtocolError(f"EMERGENCY_STOP: invalid JSON response: {raw[:200]!r}") from error
    if not isinstance(response, dict) or not isinstance(response.get("ok"), bool):
        raise ControllerProtocolError(f"EMERGENCY_STOP: malformed response: {response!r}")
    if "id" in response and response["id"] != request_id:
        raise ControllerProtocolError(f"EMERGENCY_STOP: response id {response['id']!r} != {request_id!r}")
    if not response["ok"]:
        error = response.get("error") or {}
        raise ControllerCommandError(error.get("code", "UNKNOWN"), error.get("message", ""), response)
    # ERROR also has the motors latched off (the controller keeps ERROR).
    if response.get("state") not in ("EMERGENCY_STOP", "ERROR"):
        raise ControllerProtocolError(f"EMERGENCY_STOP: controller answered ok but state is {response.get('state')!r}")
    return response
