"""
Phase 9: deployment configuration and scripts (deploy/).

Runs the real scripts on this machine, but only with --dry-run or --root
<temp dir>, and with fake systemctl/useradd/groupadd/getent/systemd-analyze
first on PATH that only record their arguments. Nothing is installed on the
real system and no hardware is touched.

Run:
    python3 -m unittest tests.test_deployment -v
"""

import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEPLOY = os.path.join(ROOT, "deploy")
UNIT = os.path.join(DEPLOY, "systemd", "payirbot-controller.service")
DASH_UNIT = os.path.join(DEPLOY, "systemd", "payirbot-dashboard.service.in")
SCRIPTS = ["build_pi.sh", "install_pi.sh", "uninstall_pi.sh", "check_pi.sh"]
sys.path.insert(0, os.path.join(ROOT, "src"))

FAKE_TOOLS = ["systemctl", "useradd", "groupadd", "userdel", "groupdel", "getent", "systemd-analyze"]


def find_controller_binary():
    for build in ("build-pi", "build"):
        path = os.path.join(ROOT, "pi_controller", build, "payirbot_controller")
        if os.access(path, os.X_OK):
            return path
    return None


def parse_unit(path):
    """{section: {key: [values]}} for a systemd unit file."""
    sections, current = {}, None
    with open(path) as f:
        for raw in f:
            line = raw.strip()
            if not line or line.startswith(("#", ";")):
                continue
            if line.startswith("[") and line.endswith("]"):
                current = sections.setdefault(line[1:-1], {})
                continue
            key, _, value = line.partition("=")
            current.setdefault(key.strip(), []).append(value.strip())
    return sections


def seconds(value):
    value = value.strip()
    for suffix, factor in (("ms", 0.001), ("min", 60), ("s", 1)):
        if value.endswith(suffix):
            return float(value[: -len(suffix)]) * factor
    return float(value)


class Sandbox:
    """A temp dir with fake system tools that log every call."""

    def __init__(self):
        self.dir = tempfile.mkdtemp(prefix="pbdeploy")
        self.bin = os.path.join(self.dir, "bin")
        self.root = os.path.join(self.dir, "root")
        self.log = os.path.join(self.dir, "calls.log")
        os.makedirs(self.bin)
        os.makedirs(self.root)
        for tool in FAKE_TOOLS:
            path = os.path.join(self.bin, tool)
            with open(path, "w") as f:
                f.write('#!/bin/sh\necho "%s $*" >> "%s"\n' % (tool, self.log))
                if tool == "getent":
                    f.write("exit 2\n")  # nothing exists yet
            os.chmod(path, 0o755)

    def run(self, script, *args, env_extra=None):
        env = dict(os.environ)
        env["PATH"] = self.bin + os.pathsep + env["PATH"]
        env.update(env_extra or {})
        return subprocess.run(["bash", os.path.join(DEPLOY, script), *args], cwd=ROOT, env=env,
                              capture_output=True, text=True, timeout=120)

    def calls(self):
        if not os.path.exists(self.log):
            return []
        with open(self.log) as f:
            return [line.strip() for line in f]

    def files(self):
        found = []
        for base, _, names in os.walk(self.root):
            found.extend(os.path.relpath(os.path.join(base, n), self.root) for n in names)
        return sorted(found)

    def close(self):
        shutil.rmtree(self.dir, ignore_errors=True)


class ScriptSyntaxTest(unittest.TestCase):
    def test_scripts_parse_with_bash(self):
        for name in SCRIPTS:
            result = subprocess.run(["bash", "-n", os.path.join(DEPLOY, name)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, name + result.stderr)

    def test_scripts_are_executable_and_strict(self):
        for name in SCRIPTS:
            path = os.path.join(DEPLOY, name)
            self.assertTrue(os.stat(path).st_mode & stat.S_IXUSR, name)
            with open(path) as f:
                text = f.read()
            self.assertTrue(text.startswith("#!/usr/bin/env bash"), name)
            self.assertIn("set -u" if name == "check_pi.sh" else "set -euo pipefail", text, name)

    @unittest.skipUnless(shutil.which("shellcheck"), "shellcheck not installed")
    def test_shellcheck(self):
        result = subprocess.run(["shellcheck", *[os.path.join(DEPLOY, n) for n in SCRIPTS]],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout)


class ControllerUnitTest(unittest.TestCase):
    def setUp(self):
        self.unit = parse_unit(UNIT)
        self.service = self.unit["Service"]

    def one(self, key):
        values = self.service.get(key, [])
        self.assertEqual(len(values), 1, key)
        return values[0]

    def test_mock_backend_only_and_the_dashboard_socket_path(self):
        import config
        exec_start = self.one("ExecStart")
        self.assertTrue(exec_start.startswith("/usr/local/lib/payirbot/payirbot_controller "))
        self.assertIn("--backend mock", exec_start)
        self.assertIn("--socket " + config.CONTROLLER_SOCKET_PATH, exec_start)
        self.assertNotIn("--run-seconds", exec_start)
        self.assertNotIn("EnvironmentFile", self.service)   # nothing can swap the backend

    def test_notify_and_watchdog(self):
        self.assertEqual(self.one("Type"), "notify")
        self.assertEqual(self.one("NotifyAccess"), "main")
        watchdog = seconds(self.one("WatchdogSec"))
        # Pings every WatchdogSec/2; a thread silent for min(1 s, WatchdogSec/2) withholds them.
        # Scans block ~190 ms, so the period must leave room for a normal scan.
        self.assertGreaterEqual(watchdog, 1.0)
        self.assertLessEqual(watchdog, 5.0)

    def test_restart_policy(self):
        self.assertEqual(self.one("Restart"), "on-failure")
        self.assertGreaterEqual(seconds(self.one("RestartSec")), 1.0)
        self.assertEqual(set(self.one("RestartPreventExitStatus").split()), {"1", "2", "4"})
        self.assertIn("StartLimitBurst", self.unit["Unit"])
        self.assertEqual(self.one("KillSignal"), "SIGTERM")  # the controller's clean-shutdown signal

    def test_socket_directory_and_account(self):
        self.assertEqual(self.one("User"), "payirbot")
        self.assertEqual(self.one("Group"), "payirbot")
        self.assertEqual(self.one("RuntimeDirectory"), "payirbot")
        self.assertEqual(self.one("RuntimeDirectoryMode"), "0750")   # no access for others

    def test_hardening(self):
        expected = {"PrivateDevices": "yes", "PrivateNetwork": "yes", "RestrictAddressFamilies": "AF_UNIX",
                    "NoNewPrivileges": "yes", "ProtectSystem": "strict", "ProtectHome": "yes",
                    "CapabilityBoundingSet": "", "AmbientCapabilities": ""}
        for key, value in expected.items():
            self.assertEqual(self.one(key), value, key)

    def test_enabled_target_but_not_enabled_by_install(self):
        self.assertEqual(self.unit["Install"]["WantedBy"], ["multi-user.target"])


class DashboardUnitTest(unittest.TestCase):
    def test_template(self):
        with open(DASH_UNIT) as f:
            text = f.read()
        service = parse_unit(DASH_UNIT)["Service"]
        for placeholder in ("@DASHBOARD_USER@", "@REPO_DIR@", "@VENV_DIR@", "@DASHBOARD_ADDRESS@"):
            self.assertIn(placeholder, text)
        self.assertIn("PAYIRBOT_ROBOT_BACKEND=controller", service["Environment"])
        self.assertIn("PAYIRBOT_CONTROLLER_SOCKET=/run/payirbot/controller.sock", service["Environment"])
        self.assertIn("payirbot", service["SupplementaryGroups"][0].split())
        self.assertIn("--server.address @DASHBOARD_ADDRESS@", service["ExecStart"][0])


@unittest.skipUnless(find_controller_binary(), "build the controller first (deploy/build_pi.sh)")
class InstallScriptTest(unittest.TestCase):
    def setUp(self):
        self.box = Sandbox()
        self.binary = find_controller_binary()

    def tearDown(self):
        self.box.close()

    def test_root_install_places_files_and_touches_no_system_tool(self):
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", self.binary)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("smoke run ended with STBY LOW", result.stdout)
        self.assertEqual(self.box.files(), ["etc/systemd/system/payirbot-controller.service",
                                            "usr/local/lib/payirbot/payirbot_controller"])
        unit = os.path.join(self.box.root, "etc/systemd/system/payirbot-controller.service")
        with open(unit) as a, open(UNIT) as b:
            self.assertEqual(a.read(), b.read())
        self.assertEqual(stat.S_IMODE(os.stat(unit).st_mode), 0o644)
        binary = os.path.join(self.box.root, "usr/local/lib/payirbot/payirbot_controller")
        self.assertEqual(stat.S_IMODE(os.stat(binary).st_mode), 0o755)
        self.assertEqual(self.box.calls(), [])   # no accounts, no systemctl
        self.assertIn("Not enabled at boot", result.stdout)
        self.assertIn("Not started", result.stdout)

    def test_dry_run_changes_nothing(self):
        result = self.box.run("install_pi.sh", "--dry-run", "--root", self.box.root, "--binary", self.binary)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.box.files(), [])
        self.assertEqual(self.box.calls(), [])
        self.assertIn("DRY RUN", result.stdout)

    def test_system_plan_enables_and_starts_only_when_asked(self):
        plain = self.box.run("install_pi.sh", "--dry-run", "--binary", self.binary)
        self.assertEqual(plain.returncode, 0, plain.stderr)
        self.assertIn("+ systemctl daemon-reload", plain.stdout)
        self.assertNotIn("+ systemctl enable", plain.stdout)
        self.assertNotIn("+ systemctl restart", plain.stdout)
        self.assertIn("+ groupadd --system payirbot", plain.stdout)
        self.assertIn("--shell /usr/sbin/nologin payirbot", plain.stdout)
        # A dry run only looks things up (getent); it runs no system command.
        self.assertEqual([c for c in self.box.calls() if not c.startswith("getent ")], [])
        both = self.box.run("install_pi.sh", "--dry-run", "--binary", self.binary, "--enable", "--start")
        self.assertIn("+ systemctl enable payirbot-controller.service", both.stdout)
        self.assertIn("+ systemctl restart payirbot-controller.service", both.stdout)

    def test_existing_different_unit_is_backed_up(self):
        unit_dir = os.path.join(self.box.root, "etc/systemd/system")
        os.makedirs(unit_dir)
        with open(os.path.join(unit_dir, "payirbot-controller.service"), "w") as f:
            f.write("# hand-edited\n")
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", self.binary)
        self.assertEqual(result.returncode, 0, result.stderr)
        backups = [n for n in os.listdir(unit_dir) if ".bak-" in n]
        self.assertEqual(len(backups), 1)
        with open(os.path.join(unit_dir, backups[0])) as f:
            self.assertEqual(f.read(), "# hand-edited\n")

    def test_refuses_a_binary_that_is_not_the_controller(self):
        fake = os.path.join(self.box.dir, "fake_controller")
        with open(fake, "w") as f:
            f.write("#!/bin/sh\necho hello\n")
        os.chmod(fake, 0o755)
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", fake)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("not the mock-only PayirBot controller", result.stderr)
        self.assertEqual(self.box.files(), [])

    def test_refuses_a_binary_whose_smoke_run_is_not_safe(self):
        fake = os.path.join(self.box.dir, "unsafe_controller")
        with open(fake, "w") as f:
            f.write('#!/bin/sh\necho "  Only the mock backend is available"\necho "READY"\n')
        os.chmod(fake, 0o755)
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", fake)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("did not end safely", result.stderr)
        self.assertEqual(self.box.files(), [])

    def test_refuses_without_a_binary_or_root(self):
        missing = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", "/nonexistent/x")
        self.assertNotEqual(missing.returncode, 0)
        self.assertIn("build it first", missing.stderr)
        if os.geteuid() != 0:
            noroot = self.box.run("install_pi.sh", "--binary", self.binary)
            self.assertEqual(noroot.returncode, 2)
            self.assertIn("needs root", noroot.stderr)
        slash = self.box.run("install_pi.sh", "--root", "/", "--binary", self.binary)
        self.assertEqual(slash.returncode, 2)

    def test_dashboard_unit_is_rendered_for_localhost_by_default(self):
        venv = os.path.join(self.box.dir, "venv")
        os.makedirs(os.path.join(venv, "bin"))
        streamlit = os.path.join(venv, "bin", "streamlit")
        with open(streamlit, "w") as f:
            f.write("#!/bin/sh\n")
        os.chmod(streamlit, 0o755)
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", self.binary,
                              "--with-dashboard", "pi", "--venv", venv)
        self.assertEqual(result.returncode, 0, result.stderr)
        path = os.path.join(self.box.root, "etc/systemd/system/payirbot-dashboard.service")
        with open(path) as f:
            text = f.read()
        self.assertNotIn("@", text.split("[Unit]", 1)[1].replace("@CAMERA", ""))
        service = parse_unit(path)["Service"]
        self.assertEqual(service["User"], ["pi"])
        self.assertEqual(service["WorkingDirectory"], [ROOT])
        self.assertIn("--server.address 127.0.0.1", service["ExecStart"][0])
        self.assertTrue(service["ExecStart"][0].startswith(venv + "/bin/streamlit run src/dashboard.py"))
        exposed = self.box.run("install_pi.sh", "--dry-run", "--root", self.box.root, "--binary", self.binary,
                               "--with-dashboard", "pi", "--venv", venv, "--dashboard-address", "0.0.0.0")
        self.assertIn("WARNING", exposed.stdout)


@unittest.skipUnless(find_controller_binary(), "build the controller first (deploy/build_pi.sh)")
class UninstallScriptTest(unittest.TestCase):
    def setUp(self):
        self.box = Sandbox()
        result = self.box.run("install_pi.sh", "--root", self.box.root, "--binary", find_controller_binary())
        self.assertEqual(result.returncode, 0, result.stderr)
        self.keep = os.path.join(self.box.root, "etc/systemd/system/other.service")
        with open(self.keep, "w") as f:
            f.write("# not ours\n")

    def tearDown(self):
        self.box.close()

    def test_dry_run_changes_nothing(self):
        before = self.box.files()
        result = self.box.run("uninstall_pi.sh", "--dry-run", "--root", self.box.root)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.box.files(), before)

    def test_removes_only_what_install_added(self):
        result = self.box.run("uninstall_pi.sh", "--root", self.box.root)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.box.files(), ["etc/systemd/system/other.service"])
        self.assertEqual(self.box.calls(), [])
        self.assertIn("Kept the payirbot user and group", result.stdout)

    def test_system_plan_stops_before_removing(self):
        result = self.box.run("uninstall_pi.sh", "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        # Nothing installed on this machine: no stop/disable for missing units, but a reload.
        self.assertIn("+ systemctl daemon-reload", result.stdout)
        self.assertNotIn("userdel", result.stdout)


class CheckScriptTest(unittest.TestCase):
    def test_runs_read_only_on_any_machine(self):
        box = Sandbox()
        try:
            result = box.run("check_pi.sh", env_extra={"PAYIRBOT_CONTROLLER_SOCKET": "/nonexistent/c.sock"})
            self.assertEqual(result.returncode, 0, result.stderr)
            for section in ("BOARD", "OS", "GPIO CHIPS", "PWM", "SERVICES", "CONTROLLER SOCKET"):
                self.assertIn("===== %s =====" % section, result.stdout)
            self.assertIn("no controller socket", result.stdout)
            for call in box.calls():   # only read-only systemctl queries
                self.assertTrue(call.startswith(("systemctl is-", "systemctl show", "systemctl --version",
                                                 "systemd-analyze --version")), call)
        finally:
            box.close()

    def test_hardware_diagnostics_are_read_only(self):
        import re
        with open(os.path.join(DEPLOY, "check_pi.sh")) as f:
            code = [line for line in f.read().splitlines() if not line.lstrip().startswith("#")]
        text = "\n".join(code)
        # Commands that claim, drive or reconfigure GPIO / PWM / overlays:
        # gpioget would switch an output line to an input.
        for word in ("gpioset", "gpioget", "gpiomon", "pinctrl set", "raspi-gpio set", "/export", "unexport",
                     "tee ", "modprobe", "raspi-config"):
            self.assertNotIn(word, text)
        self.assertIsNone(re.search(r">\s*/sys/", text))                   # no sysfs writes
        self.assertIsNone(re.search(r">\s*/dev/(?!null\b)", text))        # only /dev/null redirects
        self.assertIsNone(re.search(r"\bdtoverlay\s+(?!-l\b)", text))     # only "dtoverlay -l" (list)
        for line in code:
            if "/dev/watchdog" in line:                                    # opening it can arm it
                self.assertTrue(line.strip().startswith("ls -l /dev/watchdog"), line)
        self.assertIn("pinctrl get", text)
        self.assertIn("raspi-gpio get", text)

    def test_diagnosed_pins_match_the_controller_pin_map(self):
        import re
        with open(os.path.join(ROOT, "pi_controller", "include", "payirbot", "PinMap.h")) as f:
            pin_map = re.findall(r"\{PinRole::\w+,\s*(\d+),", f.read())
        with open(os.path.join(DEPLOY, "check_pi.sh")) as f:
            pins = re.search(r'^PINS="([0-9 ]+)"', f.read(), re.M).group(1).split()
        self.assertEqual(len(pin_map), 17)
        self.assertEqual(sorted(pins, key=int), sorted(pin_map, key=int))

    def test_check_script_sends_only_status(self):
        with open(os.path.join(DEPLOY, "check_pi.sh")) as f:
            text = f.read()
        for word in ("START", "RESUME", "RESET", "EMERGENCY_STOP", "sudo", "rm ", "systemctl start",
                     "systemctl restart"):
            self.assertNotIn(word, text)


if __name__ == "__main__":
    unittest.main()
