"""
PayirBot 2.0 - Bench test: pin goes HIGH -> camera takes a photo

No ESP32, model or dashboard needed. Touch a jumper from Pi pin 1 (3.3 V) to
pin 11 (BCM 17) for a moment: the pin goes HIGH and a photo is saved.
NEVER connect a 5 V pin (2 or 4) to a GPIO pin.

Each photo is saved to /tmp/trigger_<n>.jpg and its brightness is printed.
Stop with Ctrl+C.

Run (on the Pi, not while the dashboard is running):
    python src/test_plant_trigger.py
    python src/test_plant_trigger.py --pin 5 --camera 0
"""

import argparse
import threading
import time

# Phase 8.2: GPIO17 becomes the left ultrasonic TRIG (driven by the C++
# controller) after the migration. Refuse unless the legacy ESP32 wiring is
# explicitly selected, BEFORE importing gpiozero.
from config import require_legacy_esp32

require_legacy_esp32("test_plant_trigger.py")

import cv2
from gpiozero import DigitalInputDevice

from robot_gpio import PLANT_DETECTED_PIN


def capture(camera_index, warmup_frames=5):
    camera = cv2.VideoCapture(camera_index)
    if not camera.isOpened():
        raise RuntimeError("Could not open the camera")
    try:
        frame = None
        for _ in range(warmup_frames):
            ok, frame = camera.read()
            time.sleep(0.1)
    finally:
        camera.release()
    if frame is None:
        raise RuntimeError("Camera returned no frame")
    return frame


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pin", type=int, default=PLANT_DETECTED_PIN, help="BCM pin number")
    parser.add_argument("--camera", type=int, default=0)
    args = parser.parse_args()

    # pull_up=False: the pin reads LOW unless something drives it HIGH
    pin = DigitalInputDevice(args.pin, pull_up=False)

    # Two independent detectors, so a problem with one can be told apart:
    #   1. the edge callback gpiozero provides (what the dashboard uses)
    #   2. plain polling of the pin level every 10 ms
    edge_seen = threading.Event()
    pin.when_activated = edge_seen.set

    print(f"Watching BCM {args.pin} (physical pin 11 for BCM 17).")
    print(f"Pin is now: {'HIGH' if pin.value else 'LOW'}")
    print("Connect 3.3 V to the pin and keep it connected for ~2 seconds.")
    print("Every change is printed below. Ctrl+C to stop.\n")

    count = 0
    last_value = pin.value
    try:
        while True:
            value = pin.value
            fired_by = None
            if value != last_value:
                print(f"[{time.strftime('%H:%M:%S')}] pin is now {'HIGH' if value else 'LOW'}")
                if value:
                    fired_by = "polling"
                last_value = value
            if edge_seen.is_set():
                edge_seen.clear()
                print(f"[{time.strftime('%H:%M:%S')}] gpiozero edge event received")
                fired_by = fired_by or "edge event"

            if fired_by:
                count += 1
                print(f"    -> taking photo {count} (detected by {fired_by})...")
                try:
                    frame = capture(args.camera)
                    path = f"/tmp/trigger_{count}.jpg"
                    cv2.imwrite(path, frame)
                    print(f"    saved {path}  size={frame.shape}  brightness={frame.mean():.1f}")
                except Exception as error:
                    print(f"    FAILED: {error}")
                edge_seen.clear()          # ignore the edge from the same touch
                last_value = pin.value
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        pin.close()


if __name__ == "__main__":
    main()
