"""
PayirBot 2.0 - Automatic scanning (no Streamlit, no hardware imports)

A background thread waits for the ESP32's "plant detected" signal, then runs
the normal scan (STOP -> capture -> inspect -> RESUME). If the result is not
confident enough it retakes the picture a few times before leaving the robot
stopped and asking the operator for help.
"""

import threading

from inspection import scan_plant

# Shared by the dashboard and the scanner so the camera and the TFLite
# interpreter are never used by two threads at once.
SCAN_LOCK = threading.Lock()
INFER_LOCK = threading.Lock()


class AutoScanner:
    def __init__(self, wait_for_plant, send_command, capture, inspect, max_attempts=3, latest=None):
        self.wait_for_plant = wait_for_plant
        self.send_command = send_command
        self.capture = capture
        self.inspect = inspect
        self.max_attempts = max_attempts
        # Filled by the capture/inspect callbacks: {"photo": ..., "result": ...}
        self.latest = latest if latest is not None else {}

        self.state = "stopped"      # stopped | waiting | scanning | needs_attention | error
        self.message = ""
        self.scans_done = 0

        self._stop_event = threading.Event()
        self._thread = None

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        if self.running:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="auto-scan")
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
        self.state = "stopped"
        self.message = "Auto-scan is off."

    def acknowledge(self, message="Robot resumed by the operator."):
        """Operator handled a 'needs attention' stop; go back to waiting."""
        if self.running:
            self._set("waiting", message)

    def _set(self, state, message):
        self.state = state
        self.message = message

    def _run(self):
        try:
            self._set("waiting", "Waiting for the ESP32 plant signal...")
            while not self._stop_event.is_set():
                if self.wait_for_plant(0.5):
                    self._scan_with_retries()
        except Exception as error:
            self._set("error", f"Auto-scan crashed: {error}")

    def _scan_with_retries(self):
        last_error = ""
        for attempt in range(1, self.max_attempts + 1):
            if self._stop_event.is_set():
                return
            self._set("scanning", f"Plant detected - scan attempt {attempt}/{self.max_attempts}")

            errors = []
            with SCAN_LOCK:
                resumed = scan_plant(
                    self.send_command, self.capture, self.inspect, on_error=errors.append
                )
            if resumed:
                self.scans_done += 1
                self._set("waiting", f"Last scan OK. {self.scans_done} plant(s) scanned.")
                return
            if errors:
                last_error = str(errors[-1])

        reason = last_error or "result below the confidence threshold"
        self._set(
            "needs_attention",
            f"No usable result after {self.max_attempts} attempts ({reason}). "
            "Robot is STOPPED - check the plant, then press RESUME ROBOT.",
        )
