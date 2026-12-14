"""
PayirBot 2.0 - Inspection logic (no Streamlit, no hardware imports)

Decision rules used by dashboard.py, kept here so they can be tested
without a camera, a model or GPIO.
"""

import os
from dataclasses import dataclass
from typing import Optional

from PIL import ImageStat

# Image-quality gate, on 0-255 grayscale. The model always answers with one of
# its classes, even for a black frame (a covered lens, or a camera the OS has
# not given permission to), and its confidence there is meaningless. Field
# photos of real leaves sit far inside these limits (mean ~100-210, std 30+).
MIN_BRIGHTNESS = 30      # mean below this -> too dark
MAX_BRIGHTNESS = 235     # mean above this -> overexposed / washed out
MIN_CONTRAST = 10        # std below this -> blank frame, no leaf detail


def check_image_quality(image) -> Optional[str]:
    """Return why `image` cannot be inspected, or None if it is usable."""
    stat = ImageStat.Stat(image.convert("L"))
    mean, std = stat.mean[0], stat.stddev[0]
    if mean < MIN_BRIGHTNESS:
        return f"Image too dark (brightness {mean:.0f}/255) - check the light and that the lens is uncovered."
    if mean > MAX_BRIGHTNESS:
        return f"Image overexposed (brightness {mean:.0f}/255) - avoid direct glare."
    if std < MIN_CONTRAST:
        return "Image is blank (no detail) - check the camera is pointing at a leaf."
    return None


def format_disease_name(raw_label: str) -> str:
    """Tomato___Early_blight -> Tomato - Early blight"""
    parts = raw_label.split("___")
    if len(parts) == 2:
        crop, disease = parts
        return f"{crop} - {disease.replace('_', ' ')}"
    return raw_label.replace("_", " ")


@dataclass
class InspectionResult:
    label: str
    confidence: float
    accepted: bool
    disease_name: Optional[str] = None
    is_healthy: bool = False
    plant_number: Optional[int] = None
    # Set when the photo itself was unusable; the model was not run.
    rejected_reason: Optional[str] = None
    # Set when the photo matched an earlier inspection: its result was reused.
    repeat_of: Optional[int] = None


def record_inspection(
    image,
    predict_fn,
    min_confidence,
    images_dir,
    get_next_plant_number,
    save_inspection,
) -> InspectionResult:
    """
    Run the model on `image`. If confidence >= min_confidence, save the image
    and a database record and return an accepted result; otherwise save
    nothing and return accepted=False.

    An unusable photo (too dark, overexposed, blank) is rejected before the
    model runs: nothing is saved and `rejected_reason` says why.
    """
    problem = check_image_quality(image)
    if problem is not None:
        return InspectionResult("", 0.0, accepted=False, rejected_reason=problem)

    label, confidence = predict_fn(image)

    if confidence < min_confidence:
        return InspectionResult(label, confidence, accepted=False)

    disease_name = format_disease_name(label)
    plant_number = get_next_plant_number()

    image_path = os.path.join(images_dir, f"plant_{plant_number}.jpg")
    image.convert("RGB").save(image_path)
    save_inspection(plant_number, disease_name, confidence, image_path)

    return InspectionResult(
        label,
        confidence,
        accepted=True,
        disease_name=disease_name,
        is_healthy="healthy" in label.lower(),
        plant_number=plant_number,
    )


def scan_plant(send_command, capture, inspect, on_error=None, require_stop=True) -> bool:
    """
    STOP -> capture -> inspect. Sends RESUME only if the inspection was
    accepted. Any exception (camera, model, ...) leaves the robot stopped.

    If STOP could not be sent and require_stop is True, nothing is captured:
    a robot that did not stop must not be scanned. Returns True only if the
    robot was resumed.
    """

    def report(error):
        if on_error is not None:
            on_error(error)

    if not send_command("STOP") and require_stop:
        report(RuntimeError("Could not send STOP to the robot - scan cancelled."))
        return False

    accepted = False
    try:
        accepted = bool(inspect(capture()))
    except Exception as error:
        report(error)

    if not accepted:
        return False

    if not send_command("RESUME"):
        report(RuntimeError("Inspection saved, but RESUME could not be sent."))
        return False
    return True


def make_command_sender(get_robot):
    """
    Build send(command) for the dashboard buttons.
    STOP -> robot.stop() (GPIO22 pulse); RESUME -> robot.forward() (GPIO6 pulse).
    Returns False if the robot/GPIO is unavailable or the command fails.
    """

    def send(command: str) -> bool:
        robot = get_robot()
        if robot is None:
            return False
        try:
            if command == "STOP":
                robot.stop()
            elif command == "RESUME":
                robot.forward()
            else:
                return False
            return True
        except Exception:
            return False

    return send


def make_controller_sender(link):
    """
    Phase 8.2: send(command) -> bool for scan_plant / AutoScanner / the
    dashboard buttons, through the C++ controller (a robot_link.RobotLink).

      "STOP"   -> controller STOP (the robot goes IDLE)
      "RESUME" -> "carry on driving": START from IDLE, RESUME from
                  SAFETY_STOP / LINE_LOST, nothing if already line following.
                  Refused (False) after an unacknowledged reconnect, while
                  the link is down, after an emergency stop, or when the
                  controller does not permit movement (e.g. obstacle).

    Same contract as make_command_sender: True only if the controller
    accepted it. link.snapshot().last_command explains a False.
    """
    def send(command: str) -> bool:
        try:
            if command == "STOP":
                return link.command("STOP").ok
            if command == "RESUME":
                return link.continue_moving().ok
        except Exception:
            return False
        return False

    return send
