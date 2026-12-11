"""
Phase 8.2: robot backend selection and GPIO ownership.

The C++ controller owns ALL robot GPIO in controller mode, so Python must
never import robot_gpio / gpiozero there, and the legacy GPIO tools must
refuse to run. These tests need no hardware.

Run:
    python3 -m unittest discover -s tests -v
"""

import ast
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "src")
sys.path.insert(0, SRC)

from auto_scan import AutoScanner  # noqa: E402
from inspection import make_controller_sender, scan_plant  # noqa: E402
from robot_link import CommandOutcome  # noqa: E402

GPIO_MODULES = ("robot_gpio", "gpiozero", "RPi", "lgpio", "evdev")


def run_python(code, env_extra=None):
    env = dict(os.environ)
    env.pop("PAYIRBOT_ROBOT_BACKEND", None)
    env.update(env_extra or {})
    return subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True,
                          timeout=60)


def imports_in(path):
    """[(module, function name or None)] for every import in a source file."""
    with open(path) as source:
        tree = ast.parse(source.read())
    found = []

    def visit(node, function):
        for child in ast.iter_child_nodes(node):
            fn = child.name if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)) else function
            if isinstance(child, ast.Import):
                found.extend((alias.name, function) for alias in child.names)
            elif isinstance(child, ast.ImportFrom) and child.module:
                found.append((child.module, function))
            visit(child, fn)

    visit(tree, None)
    return found


class ListeningSocket:
    """Something accepting connections on a Unix socket (a 'running controller')."""

    def __init__(self, path):
        self.path = path
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(path)
        self.sock.listen(8)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, _ = self.sock.accept()
                conn.close()
            except OSError:
                return

    def close(self):
        self.sock.close()


class ControllerModeNeverImportsGpioTest(unittest.TestCase):
    def test_controller_backend_imports_no_gpio_module(self):
        code = (
            "import sys; sys.path.insert(0, 'src')\n"
            "import robot_backend\n"
            "b = robot_backend.create_robot_backend()\n"
            "assert b.mode == 'controller', b.mode\n"
            "b.link.close()\n"
            f"bad = [m for m in {GPIO_MODULES!r} if m in sys.modules]\n"
            "print('GPIO modules imported:', bad)\n"
            "sys.exit(1 if bad else 0)\n"
        )
        result = run_python(code, {"PAYIRBOT_CONTROLLER_SOCKET": "/nonexistent/controller.sock"})
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_controller_is_the_default_backend(self):
        result = run_python("import sys; sys.path.insert(0, 'src'); import config; print(config.ROBOT_BACKEND)")
        self.assertEqual(result.stdout.strip(), "controller", result.stderr)

    def test_unknown_backend_is_rejected(self):
        result = run_python("import sys; sys.path.insert(0, 'src'); import config", {"PAYIRBOT_ROBOT_BACKEND": "esp"})
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("is not one of", result.stderr)

    def test_dashboard_never_imports_gpio_modules(self):
        bad = [m for (m, _) in imports_in(os.path.join(SRC, "dashboard.py")) if m.split(".")[0] in GPIO_MODULES]
        self.assertEqual(bad, [])

    def test_robot_gpio_is_imported_only_by_the_legacy_branch(self):
        imports = [(m, fn) for (m, fn) in imports_in(os.path.join(SRC, "robot_backend.py"))
                   if m.split(".")[0] in GPIO_MODULES]
        self.assertEqual(imports, [("robot_gpio", "_create_legacy")])
        for name in ("robot_link.py", "controller_client.py", "inspection.py", "auto_scan.py", "config.py"):
            bad = [m for (m, _) in imports_in(os.path.join(SRC, name)) if m.split(".")[0] in GPIO_MODULES]
            self.assertEqual(bad, [], name)


class LegacyBackendTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="pbb", dir="/tmp")
        self.path = os.path.join(self.dir, "c.sock")

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_legacy_is_refused_while_a_controller_is_running(self):
        live = ListeningSocket(self.path)
        try:
            code = (
                "import sys; sys.path.insert(0, 'src')\n"
                "import robot_backend\n"
                f"b = robot_backend.create_robot_backend('legacy_esp32', {self.path!r})\n"
                "print(b.available, b.description)\n"
                "sys.exit(0 if (not b.available and 'robot_gpio' not in sys.modules) else 1)\n"
            )
            result = run_python(code)
        finally:
            live.close()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("owns the GPIO", result.stdout)

    def test_none_backend_has_no_robot(self):
        import robot_backend
        b = robot_backend.create_robot_backend("none")
        self.assertFalse(b.available)
        self.assertFalse(b.supports_auto_scan)
        self.assertFalse(b.send_command("STOP"))

    def test_controller_backend_has_no_plant_detection(self):
        # Obstacle detection must not be used as plant detection: auto-scan
        # stays unavailable until a real plant-detection event exists.
        import robot_backend
        b = robot_backend.create_robot_backend("controller", self.path)
        try:
            self.assertFalse(b.supports_auto_scan)
            self.assertIsNone(b.wait_for_plant)
        finally:
            b.link.close()


class LegacyToolGuardTest(unittest.TestCase):
    def run_tool(self, tool, env_extra):
        env = dict(os.environ)
        env.update(env_extra)
        return subprocess.run([sys.executable, os.path.join(SRC, tool)], cwd=ROOT, env=env,
                              capture_output=True, text=True, timeout=60)

    def test_tools_refuse_in_controller_mode_before_importing_gpio(self):
        for tool in ("robot_keyboard.py", "test_plant_trigger.py"):
            result = self.run_tool(tool, {"PAYIRBOT_ROBOT_BACKEND": "controller"})
            self.assertEqual(result.returncode, 2, tool + result.stderr)
            self.assertIn("Refusing to run", result.stderr)
            self.assertNotIn("ModuleNotFoundError", result.stderr)   # refused before any GPIO import

    def test_tools_refuse_in_legacy_mode_while_a_controller_is_running(self):
        directory = tempfile.mkdtemp(prefix="pbt", dir="/tmp")
        path = os.path.join(directory, "c.sock")
        live = ListeningSocket(path)
        try:
            for tool in ("robot_keyboard.py", "test_plant_trigger.py"):
                result = self.run_tool(tool, {"PAYIRBOT_ROBOT_BACKEND": "legacy_esp32",
                                              "PAYIRBOT_CONTROLLER_SOCKET": path})
                self.assertEqual(result.returncode, 2, tool + result.stderr)
                self.assertIn("owns the", result.stderr)
        finally:
            live.close()
            shutil.rmtree(directory, ignore_errors=True)


class FakeLink:
    """Stands in for RobotLink in sender tests."""

    def __init__(self, continue_ok=True, stop_ok=True):
        self.continue_ok = continue_ok
        self.stop_ok = stop_ok
        self.calls = []

    def command(self, name):
        self.calls.append(name)
        return CommandOutcome(self.stop_ok, name, "" if self.stop_ok else "UNAVAILABLE")

    def continue_moving(self):
        self.calls.append("CONTINUE")
        return CommandOutcome(self.continue_ok, "CONTINUE", "" if self.continue_ok else "NOT_PERMITTED")


class ControllerSenderTest(unittest.TestCase):
    def test_stop_and_resume_map_to_the_controller(self):
        link = FakeLink()
        send = make_controller_sender(link)
        self.assertTrue(send("STOP"))
        self.assertTrue(send("RESUME"))
        self.assertFalse(send("FORWARD"))      # unknown: refused, nothing sent
        self.assertEqual(link.calls, ["STOP", "CONTINUE"])

    def test_refusals_return_false(self):
        send = make_controller_sender(FakeLink(continue_ok=False, stop_ok=False))
        self.assertFalse(send("STOP"))
        self.assertFalse(send("RESUME"))

    def test_scan_plant_continues_only_after_an_accepted_result(self):
        link = FakeLink()
        resumed = scan_plant(make_controller_sender(link), lambda: "photo", lambda image: True)
        self.assertTrue(resumed)
        self.assertEqual(link.calls, ["STOP", "CONTINUE"])

        link = FakeLink()
        resumed = scan_plant(make_controller_sender(link), lambda: "photo", lambda image: False)
        self.assertFalse(resumed)
        self.assertEqual(link.calls, ["STOP"])         # stays stopped

    def test_scan_is_cancelled_when_stop_fails(self):
        link = FakeLink(stop_ok=False)
        captured = []
        resumed = scan_plant(make_controller_sender(link), lambda: captured.append(1), lambda image: True)
        self.assertFalse(resumed)
        self.assertEqual(captured, [])                # never photographs a robot that did not stop

    def test_refused_continue_leaves_the_robot_stopped(self):
        link = FakeLink(continue_ok=False)
        errors = []
        resumed = scan_plant(make_controller_sender(link), lambda: "photo", lambda image: True,
                             on_error=errors.append)
        self.assertFalse(resumed)
        self.assertIn("RESUME could not be sent", str(errors[-1]))

    def test_auto_scanner_works_with_the_controller_sender(self):
        link = FakeLink()
        signals = iter([True])
        scanner = AutoScanner(lambda timeout: next(signals, False), make_controller_sender(link),
                              lambda: "photo", lambda image: True)
        scanner.start()
        try:
            for _ in range(100):
                if scanner.scans_done:
                    break
                threading.Event().wait(0.02)
        finally:
            scanner.stop()
        self.assertEqual(scanner.scans_done, 1)
        self.assertEqual(link.calls, ["STOP", "CONTINUE"])


if __name__ == "__main__":
    unittest.main()
