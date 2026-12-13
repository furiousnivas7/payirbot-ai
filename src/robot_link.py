"""
PayirBot - persistent link from the Python app to the C++ controller (Phase 8.2)

One RobotLink per process (see get_robot_link):
  - ONE ControllerClient connection to the controller's Unix socket, shared
    by every Streamlit session and thread (requests are serialized by the
    client's lock, so replies never mix).
  - ONE daemon heartbeat thread: sends STATUS every 0.5 s. That keeps the
    connection alive for the controller's 2 s client timeout (the client that
    started the robot must send something at least every 2 s) and refreshes a
    cached status snapshot. The dashboard reads the snapshot; it never waits
    on the socket just to draw the page.
  - Reconnects with bounded exponential backoff (0.5 s .. 5 s).
  - After a lost connection the controller has already stopped the robot
    (disconnect = stop; a restarted controller starts IDLE). The link marks
    itself "reconnected" and REFUSES START/RESUME until the operator
    acknowledges it. It never sends START or RESUME on its own.
  - emergency_stop() does NOT use the shared connection or its lock: it uses
    controller_client.send_emergency_stop() (a fresh one-shot connection),
    and reports success only when the controller confirmed it.

No Streamlit, GPIO or hardware imports, so it can be unit-tested.

Timing is best effort (Python threads, GIL): the 0.5 s heartbeat leaves a
4x margin under the controller's 2 s limit. If the process stalls longer,
the controller stops the robot, which is the safe outcome.
"""

import sys
import threading
import time
from dataclasses import dataclass
from typing import Optional

from controller_client import (
    ControllerClient,
    ControllerCommandError,
    ControllerProtocolError,
    ControllerUnavailable,
    send_emergency_stop,
)

HEARTBEAT_INTERVAL = 0.5     # seconds between STATUS requests
REQUEST_TIMEOUT = 1.0        # per request on the shared connection
ESTOP_TIMEOUT = 1.0          # one-shot emergency-stop connection
BACKOFF_INITIAL = 0.5        # first reconnect delay
BACKOFF_MAX = 5.0            # reconnect delay cap
CONTROLLER_CLIENT_TIMEOUT = 2.0  # the controller's own limit (RobotControllerConfig::clientTimeout)

# Thread name prefix + socket path identifies a link process-wide, even when
# Streamlit re-imports this module after a code change (a module-level
# registry would be reset by that; the running thread is not).
THREAD_NAME_PREFIX = "payirbot-robot-link:"


@dataclass(frozen=True)
class CommandOutcome:
    ok: bool
    command: str
    code: str = ""             # controller error code, or UNAVAILABLE / PROTOCOL_ERROR / RECONNECTED / INVALID_STATE
    message: str = ""
    state: Optional[str] = None
    response: Optional[dict] = None
    at: float = 0.0            # time.time() when it finished


@dataclass(frozen=True)
class LinkSnapshot:
    connection: str                 # "connecting" | "connected" | "disconnected" | "closed"
    status: Optional[dict]          # last STATUS payload from the controller (None before the first)
    status_age: Optional[float]     # seconds since that payload was received
    last_error: str                 # why the connection is down (or "")
    reconnected: bool               # True after a lost connection came back: acknowledge before moving
    reconnect_count: int
    retry_in: Optional[float]       # seconds until the next reconnect attempt (while disconnected)
    last_command: Optional[CommandOutcome]

    @property
    def state(self):
        return self.status.get("state") if self.status else None


def _outcome_from_response(command, response):
    if response.get("ok"):
        return CommandOutcome(True, command, "", response.get("message", ""), response.get("state"), response,
                              time.time())
    error = response.get("error") or {}
    return CommandOutcome(False, command, error.get("code", "UNKNOWN"), error.get("message", ""),
                          response.get("state"), response, time.time())


class RobotLink:
    def __init__(
        self,
        socket_path,
        heartbeat_interval=HEARTBEAT_INTERVAL,
        request_timeout=REQUEST_TIMEOUT,
        backoff_initial=BACKOFF_INITIAL,
        backoff_max=BACKOFF_MAX,
        client_factory=ControllerClient,
        estop_fn=send_emergency_stop,
        estop_timeout=ESTOP_TIMEOUT,
    ):
        if not 0 < heartbeat_interval <= 1.0:
            raise ValueError("heartbeat_interval must be in (0, 1.0] s: the controller drops a client after 2 s")
        if not 0 < request_timeout <= 1.5:
            raise ValueError("request_timeout must be in (0, 1.5] s")
        if not 0 < backoff_initial <= backoff_max:
            raise ValueError("need 0 < backoff_initial <= backoff_max")
        self.socket_path = socket_path
        self.heartbeat_interval = heartbeat_interval
        self.backoff_initial = backoff_initial
        self.backoff_max = backoff_max
        self._client = client_factory(socket_path, timeout=request_timeout)
        self._estop_fn = estop_fn
        self._estop_timeout = estop_timeout

        self._state_lock = threading.Lock()   # guards the fields below; held only briefly
        self._connection = "connecting"
        self._status = None
        self._status_time = None
        self._last_error = ""
        self._ever_connected = False
        self._reconnected = False
        self._reconnect_count = 0
        self._retry_at = None
        self._last_command = None

        self._stop = threading.Event()
        self._wake = threading.Event()
        self._thread = None

    # ── lifecycle ────────────────────────────────────────────────────────
    def start(self):
        if self._thread is not None:
            return self
        self._thread = threading.Thread(target=self._run, name=THREAD_NAME_PREFIX + self.socket_path, daemon=True)
        self._thread.payirbot_link = self   # found again by get_robot_link after a module reload
        self._thread.start()
        return self

    def close(self, timeout=3.0):
        """Stop the heartbeat and close the connection (the controller then stops the robot)."""
        self._stop.set()
        self._wake.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout)
        self._client.close()
        with self._state_lock:
            self._connection = "closed"

    @property
    def alive(self):
        return self._thread is not None and self._thread.is_alive() and not self._stop.is_set()

    # ── heartbeat thread ─────────────────────────────────────────────────
    def _run(self):
        backoff = self.backoff_initial
        while not self._stop.is_set():
            try:
                status = self._client.status()   # (re)connects if needed; under the client lock
            except (ControllerUnavailable, ControllerProtocolError, ControllerCommandError, OSError) as error:
                self._client.close()
                with self._state_lock:
                    self._connection = "disconnected"
                    self._last_error = str(error) or type(error).__name__
                    self._retry_at = time.monotonic() + backoff
                self._stop.wait(backoff)
                backoff = min(backoff * 2, self.backoff_max)
                continue
            self._on_status(status)
            backoff = self.backoff_initial
            self._wake.wait(self.heartbeat_interval)
            self._wake.clear()

    def _on_status(self, status):
        with self._state_lock:
            if self._connection != "connected":
                if self._ever_connected:
                    # The connection was lost and is back. The controller
                    # stopped the robot when it went (or restarted IDLE).
                    self._reconnected = True
                    self._reconnect_count += 1
                self._connection = "connected"
                self._ever_connected = True
            self._status = status
            self._status_time = time.monotonic()
            self._last_error = ""
            self._retry_at = None

    # ── read side (never touches the socket) ─────────────────────────────
    def snapshot(self):
        with self._state_lock:
            now = time.monotonic()
            return LinkSnapshot(
                connection=self._connection,
                status=self._status,
                status_age=None if self._status_time is None else now - self._status_time,
                last_error=self._last_error,
                reconnected=self._reconnected,
                reconnect_count=self._reconnect_count,
                retry_in=None if self._retry_at is None else max(0.0, self._retry_at - now),
                last_command=self._last_command,
            )

    def acknowledge_reconnect(self):
        """The operator has seen that the link was lost and the robot stopped."""
        with self._state_lock:
            self._reconnected = False

    # ── commands (bounded by the request timeout) ───────────────────────
    def _record(self, outcome):
        with self._state_lock:
            self._last_command = outcome
        self._wake.set()   # refresh the snapshot soon
        return outcome

    def _move_refusal(self, command):
        """Why START/RESUME may not be sent now (or None). Client lock held."""
        with self._state_lock:
            reconnected = self._reconnected
            ever = self._ever_connected
        if reconnected:
            return CommandOutcome(False, command, "RECONNECTED",
                                  "the controller connection was lost and re-established (the robot was "
                                  "stopped); acknowledge it before moving", None, None, time.time())
        if ever and not self._client.connected:
            # Never let a movement command be the thing that silently opens
            # a NEW connection: wait for the heartbeat to reconnect.
            return CommandOutcome(False, command, "UNAVAILABLE",
                                  "not connected to the controller (reconnecting)", None, None, time.time())
        return None

    def command(self, command, **fields):
        """
        Send STATUS / START / STOP / RESUME / RESET (or robot.py's SCAN_PLANT,
        with side=...) on the shared connection.
        START and RESUME are refused while the link is down or not
        acknowledged after a reconnect. Use emergency_stop() for E-stops.
        """
        if command == "EMERGENCY_STOP":
            return self.emergency_stop()
        with self._client.lock:
            if command in ("START", "RESUME"):
                refusal = self._move_refusal(command)
                if refusal is not None:
                    return self._record(refusal)
            try:
                if command == "START":
                    fields = {"mode": "LINE_FOLLOW", **fields}
                response = self._client.request(command, **fields)
            except ControllerUnavailable as error:
                return self._record(CommandOutcome(False, command, "UNAVAILABLE", str(error), None, None, time.time()))
            except ControllerProtocolError as error:
                return self._record(CommandOutcome(False, command, "PROTOCOL_ERROR", str(error), None, None,
                                                   time.time()))
        return self._record(_outcome_from_response(command, response))

    def continue_moving(self):
        """
        "Carry on driving" (the dashboard's RESUME and the end of a scan):
        START from IDLE, RESUME from SAFETY_STOP / LINE_LOST, nothing if the
        robot is already line following. Refused in any other state.
        STATUS and the command run as one step under the client lock.
        """
        with self._client.lock:
            refusal = self._move_refusal("CONTINUE")
            if refusal is not None:
                return self._record(refusal)
            status = self.command("STATUS")
            if not status.ok:
                return status
            state = status.state
            if state == "LINE_FOLLOWING":
                return self._record(CommandOutcome(True, "CONTINUE", "", "already line following", state,
                                                   status.response, time.time()))
            if state == "IDLE":
                return self.command("START")
            if state in ("SAFETY_STOP", "LINE_LOST"):
                return self.command("RESUME")
            return self._record(CommandOutcome(False, "CONTINUE", "INVALID_STATE",
                                               f"cannot continue from {state}"
                                               + (" (RESET first)" if state in ("EMERGENCY_STOP", "ERROR") else ""),
                                               state, status.response, time.time()))

    def diagnostics(self):
        """(True, diagnostics dict) or (False, error message). Bounded by the request timeout."""
        with self._client.lock:
            try:
                response = self._client.request("DIAGNOSTICS")
            except (ControllerUnavailable, ControllerProtocolError) as error:
                return False, str(error)
        if not response.get("ok"):
            error = response.get("error") or {}
            return False, f"{error.get('code', 'UNKNOWN')}: {error.get('message', '')}"
        return True, response.get("diagnostics")

    def emergency_stop(self):
        """
        EMERGENCY_STOP over its own one-shot connection: never waits for the
        shared connection's lock. ok=True ONLY if the controller confirmed.
        """
        try:
            response = self._estop_fn(self.socket_path, timeout=self._estop_timeout)
        except ControllerCommandError as error:
            outcome = CommandOutcome(False, "EMERGENCY_STOP", error.code, error.message,
                                     (error.response or {}).get("state"), error.response, time.time())
        except ControllerProtocolError as error:
            outcome = CommandOutcome(False, "EMERGENCY_STOP", "PROTOCOL_ERROR", str(error), None, None, time.time())
        except (ControllerUnavailable, OSError) as error:
            outcome = CommandOutcome(False, "EMERGENCY_STOP", "UNAVAILABLE", str(error), None, None, time.time())
        else:
            outcome = CommandOutcome(True, "EMERGENCY_STOP", "", response.get("message", ""),
                                     response.get("state"), response, time.time())
        return self._record(outcome)


# ── process-wide singleton ────────────────────────────────────────────────

# Stored on the sys module so that a re-import of this module (Streamlit
# reloads changed modules) still finds the same lock.
_REGISTRY_LOCK = sys.__dict__.setdefault("_payirbot_robot_link_registry_lock", threading.Lock())


def find_robot_link(socket_path):
    """The running link for socket_path in this process, or None."""
    name = THREAD_NAME_PREFIX + socket_path
    for thread in threading.enumerate():
        link = getattr(thread, "payirbot_link", None)
        if thread.name == name and thread.is_alive() and link is not None and link.alive:
            return link
    return None


def get_robot_link(socket_path, **options):
    """
    The single RobotLink for socket_path in this process: created and started
    on first use, reused afterwards (also across Streamlit reruns, sessions
    and module reloads). Never creates a second heartbeat thread.
    """
    with _REGISTRY_LOCK:
        link = find_robot_link(socket_path)
        if link is None:
            link = RobotLink(socket_path, **options).start()
        return link
