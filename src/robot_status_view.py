"""
PayirBot - turn robot.py's STATUS into text for the dashboard (no Streamlit,
so it can be tested). The C++ controller's status has no "robot" field;
robot.py's has "robot": "python".
"""

STATE_LABELS = {
    "IDLE": "⏸️ Idle - press START",
    "LINE_FOLLOWING": "🟢 Following the line",
    "SCANNING_PLANT": "📷 Scanning a plant",
    "LINE_LOST": "⏸ No line - stopped, waiting for the line",
    "EMERGENCY_STOP": "🛑 Emergency stop",
    "ERROR": "❌ Error - check and RESET",
}

SCAN_PHASES = {
    "turning": "turning the camera",
    "holding": "camera steady, photo next",
    "inspecting": "taking the photo and analysing",
    "showing": "showing the result",
    "returning": "turning the camera back",
    "centering": "turning the camera back",
}


def is_python_robot(status):
    return bool(status) and status.get("robot") == "python"


def state_label(state):
    return STATE_LABELS.get(state, state or "-")


def ir_pattern(sensors):
    """[False, True, True, False, False] -> '○ ● ● ○ ○' (S1 = left)."""
    if not sensors:
        return "-"
    return " ".join("●" if on else "○" for on in sensors)


def line_text(line):
    if not line:
        return "-"
    mode = {"follow": "following", "pivot": "pivot turn", "search": "searching", "lost": "lost"}.get(
        line.get("mode"), line.get("mode", "-"))
    position = line.get("position")
    if position is None:
        return mode
    side = "centre" if position == 0 else ("left" if position < 0 else "right")
    return f"{mode}, {side} ({position:+.1f})"


FAR_CM = 999.0   # robot_hw.FAR_CM: nothing within the sensor's range


def distance_text(cm, armed=True):
    if cm is None:
        value = "no reading"
    elif cm >= FAR_CM:
        value = "clear"
    else:
        value = f"{cm:.1f} cm"
    return value if armed else f"{value} (waiting for gap)"


def scan_text(scanning):
    if not scanning:
        return None
    phase = SCAN_PHASES.get(scanning.get("phase"), scanning.get("phase", ""))
    attempt = scanning.get("attempt") or 0
    extra = f", photo {attempt}" if scanning.get("phase") == "inspecting" and attempt > 1 else ""
    what = "Manual scan" if scanning.get("manual") else "Plant"
    return f"{what} on the {scanning.get('side', '?')} side: {phase}{extra}"


# Robot events that pop up on the dashboard: type -> (icon, title)
POP_UP_EVENTS = {
    "PLANT_INSPECTED": ("🌱", "Plant inspected"),
    "NOT_A_PLANT": ("🚫", "Not a plant"),
    "PLANT_NOT_INSPECTED": ("⚠️", "Plant not inspected"),
}


def result_summary(result):
    """(level, text) for the latest plant result; level is success | warning | error | None."""
    if not result:
        return None, "No plant scanned yet."
    where = f"{result.get('side', '?')} side" + (", manual scan" if result.get("manual") else "")
    if result.get("accepted"):
        disease = result.get("disease") or result.get("label") or "?"
        confidence = (result.get("confidence") or 0) * 100
        level = "success" if "healthy" in disease.lower() else "error"
        again = " (same photo as before - past result)" if result.get("repeat_of") else ""
        return level, (f"Plant {result.get('plant_number')} ({where}): {disease}, "
                       f"{confidence:.0f}% confidence{again}")
    reason = result.get("rejected_reason") or f"uncertain ({(result.get('confidence') or 0) * 100:.0f}%)"
    if reason.startswith("Camera problem"):
        return "warning", f"📷 Camera problem ({where}): {reason[len('Camera problem: '):]} - check the webcam"
    if reason.startswith("Not a plant"):
        return "warning", f"🚫 Not a plant ({where}): {reason[len('Not a plant: '):]}"
    return "warning", f"Plant ({where}) not inspected after {result.get('attempt')} photo(s): {reason}"
