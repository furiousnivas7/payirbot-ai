"""
PayirBot - choose who drives the robot (Phase 8.2). No Streamlit imports.

config.ROBOT_BACKEND (env PAYIRBOT_ROBOT_BACKEND):
  controller    the C++ controller owns ALL robot GPIO. Python talks to it
                through robot_link.RobotLink and never imports robot_gpio
                or gpiozero (tests/test_robot_backend.py enforces this).
  legacy_esp32  the old ESP32 wiring via robot_gpio.py (GPIO pulses). It is
                imported ONLY inside _create_legacy(), and refused while a
                C++ controller is listening on its socket: the legacy pins
                collide with the controller's (BCM 25 would be STBY).
  none          no robot control.

Plant detection: only the legacy ESP32 provides a "plant detected" signal.
The C++ controller has no plant-detection event yet, so auto-scan is
unavailable in controller mode (obstacle detection is NOT plant detection).
"""

import socket
from dataclasses import dataclass
from typing import Callable, Optional

import config
from inspection import make_command_sender, make_controller_sender


def _unavailable(command):
    return False


@dataclass
class RobotBackend:
    mode: str                                   # controller | legacy_esp32 | none
    available: bool                             # a robot connection exists (controller: link created)
    description: str
    send_command: Callable[[str], bool]         # "STOP" / "RESUME" -> bool
    link: Optional[object] = None               # RobotLink (controller mode)
    wait_for_plant: Optional[Callable] = None   # legacy only: ESP32 plant signal
    clear_plant_signal: Optional[Callable] = None

    @property
    def supports_auto_scan(self):
        return self.wait_for_plant is not None


def controller_socket_live(path, timeout=0.5):
    """True if something accepts connections on the controller socket."""
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        sock.connect(path)
        return True
    except OSError:
        return False
    finally:
        sock.close()


def _create_controller(socket_path):
    from robot_link import get_robot_link   # no GPIO anywhere on this path
    link = get_robot_link(socket_path)
    return RobotBackend("controller", True, f"C++ controller ({socket_path})",
                        make_controller_sender(link), link=link)


def _create_legacy(socket_path):
    # Never let Python and the C++ controller own GPIO at the same time.
    if controller_socket_live(socket_path):
        return RobotBackend("legacy_esp32", False,
                            f"refused: a C++ controller is running on {socket_path} and owns the GPIO",
                            _unavailable)
    try:
        from robot_gpio import RobotGPIO   # legacy ESP32 wiring only
        robot = RobotGPIO()
    except Exception as error:   # gpiozero missing (Mac), pins busy, ...
        return RobotBackend("legacy_esp32", False, f"legacy ESP32 GPIO unavailable: {error}", _unavailable)
    return RobotBackend("legacy_esp32", True, "legacy ESP32 (GPIO pulses)",
                        make_command_sender(lambda: robot),
                        wait_for_plant=robot.wait_for_plant, clear_plant_signal=robot.clear_plant_signal)


def create_robot_backend(mode=None, socket_path=None):
    mode = mode or config.ROBOT_BACKEND
    socket_path = socket_path or config.CONTROLLER_SOCKET_PATH
    if mode == "controller":
        return _create_controller(socket_path)
    if mode == "legacy_esp32":
        return _create_legacy(socket_path)
    if mode == "none":
        return RobotBackend("none", False, "robot control disabled (PAYIRBOT_ROBOT_BACKEND=none)", _unavailable)
    raise ValueError(f"unknown robot backend {mode!r}; expected one of {config.ROBOT_BACKENDS}")
