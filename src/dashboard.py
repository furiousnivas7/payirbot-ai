"""
PayirBot 2.0 - Streamlit Dashboard (Raspberry Pi)

Pi:    USB webcam -> TFLite model -> SQLite -> this dashboard (phone/browser)
Robot: PAYIRBOT_ROBOT_BACKEND selects who drives it (see robot_backend.py):
       controller   (default) the C++ controller owns all robot GPIO; this
                    dashboard talks to it over its Unix socket (RobotLink).
       legacy_esp32 the old ESP32 wiring, pulsed from robot_gpio.py.
       none         no robot control.

Images can also be uploaded or fetched from a URL for testing without a camera.
Uses tflite-runtime when installed (Pi); falls back to TensorFlow (Mac).

Run:
    streamlit run src/dashboard.py --server.address 0.0.0.0
"""

import json
import os
import time
from io import BytesIO

import numpy as np
import requests
import streamlit as st
from PIL import Image

try:
    from tflite_runtime.interpreter import Interpreter
except ImportError:
    try:
        import tensorflow as tf
        Interpreter = tf.lite.Interpreter
    except ImportError:
        Interpreter = None

try:
    import cv2
except ImportError:
    cv2 = None

# NOTE: robot_gpio / gpiozero are never imported here. Only
# robot_backend.py imports them, and only in legacy_esp32 mode, so Python can
# never claim GPIO pins that the C++ controller owns.
from auto_scan import AutoScanner, INFER_LOCK, SCAN_LOCK
from inspection import record_inspection, scan_plant
import plant_model
import robot_status_view
from robot_backend import create_robot_backend
from config import (
    TFLITE_MODEL_PATH,
    CLASS_NAMES,
    IMG_SIZE,
    RESULTS_DIR,
)

from db import (
    init_db,
    get_next_plant_number,
    save_inspection,
    get_disease_inspections,
    get_summary_stats,
    IMAGES_DIR,
)


# ============================================================
# CONFIGURATION
# ============================================================

CLASS_METRICS_JSON_PATH = os.path.join(RESULTS_DIR, "class_metrics.json")

CAMERA_INDEX = 0
CAMERA_WARMUP_FRAMES = 5   # first webcam frames are often dark/blurry

# Below this softmax confidence the result is shown as "uncertain" and not saved.
# Note: this does not detect non-leaf images; a wrong image can still score high.
from config import MIN_CONFIDENCE  # 0.70, shared with robot.py


st.set_page_config(page_title="PayirBot 2.0 Dashboard", page_icon="🌱", layout="wide")

init_db()

if Interpreter is None:
    st.error(
        "No TFLite runtime found. On the Pi run: pip install tflite-runtime"
    )
    st.stop()


# ============================================================
# MODEL + METRICS
# ============================================================

@st.cache_resource
def _load_interpreter(path, modified_time):
    """
    Build the interpreter from the file's bytes, not from the path: TFLite
    memory-maps a model_path, so replacing the file (new training run) under a
    running dashboard corrupted the old interpreter. `modified_time` is part of
    the cache key, so a replaced model is reloaded automatically.
    """
    with open(path, "rb") as f:
        interpreter = Interpreter(model_content=f.read())
    interpreter.allocate_tensors()
    return interpreter


def load_interpreter():
    """The cached TensorFlow Lite model (reloaded if the file changes)."""
    return _load_interpreter(TFLITE_MODEL_PATH, os.path.getmtime(TFLITE_MODEL_PATH))


@st.cache_resource
def load_class_metrics():
    """Per-class precision/recall/F1 saved by evaluate.py."""
    if os.path.exists(CLASS_METRICS_JSON_PATH):
        with open(CLASS_METRICS_JSON_PATH, "r") as f:
            return json.load(f)
    return None


def get_trust_level(precision: float) -> tuple:
    """Trust label + Streamlit alert function from historical class precision."""
    if precision >= 0.95:
        return "High trust", st.success
    elif precision >= 0.85:
        return "Moderate trust", st.warning
    return "Low trust - verify manually", st.error


# ============================================================
# ROBOT BACKEND (C++ controller / legacy ESP32 / none)
# ============================================================

@st.cache_resource
def get_robot_backend():
    """
    Created once per process and shared by every browser session. In
    controller mode this starts the single RobotLink (one connection, one
    heartbeat thread); reruns and new sessions reuse it.
    """
    return create_robot_backend()


ROBOT = get_robot_backend()
send_robot_command = ROBOT.send_command
LINK = ROBOT.link   # RobotLink in controller mode, else None


def last_command_problem():
    """Why the last controller command failed (controller mode), or ""."""
    if LINK is None:
        return ""
    outcome = LINK.snapshot().last_command
    if outcome is None or outcome.ok:
        return ""
    return f"{outcome.code}: {outcome.message}" if outcome.code else outcome.message


def robot_unavailable_message():
    if ROBOT.mode == "controller":
        return f"Robot command refused - {last_command_problem() or 'controller unavailable'}"
    return f"Robot unavailable - {ROBOT.description}"


# ============================================================
# IMAGE SOURCES
# ============================================================

def capture_from_camera() -> Image.Image:
    """Grab one frame from the USB webcam as an RGB PIL image."""
    if cv2 is None:
        raise RuntimeError("opencv is not installed (pip install opencv-python).")

    camera = cv2.VideoCapture(CAMERA_INDEX)
    if not camera.isOpened():
        raise RuntimeError("Could not open USB webcam.")

    try:
        frame = None
        for _ in range(CAMERA_WARMUP_FRAMES):
            ok, frame = camera.read()
            if not ok:
                frame = None
            time.sleep(0.1)
    finally:
        camera.release()

    if frame is None:
        raise RuntimeError("Could not capture image from webcam.")

    return Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))


def load_image_from_url(url: str) -> Image.Image:
    """Download a direct image URL (JPG/PNG/WEBP) as a PIL image."""
    url = url.strip()
    if not url:
        raise ValueError("Please enter an image URL.")

    response = requests.get(url, timeout=15, headers={"User-Agent": "Mozilla/5.0"})
    response.raise_for_status()

    content_type = response.headers.get("Content-Type", "").lower()
    if not content_type.startswith("image/"):
        raise ValueError(
            "The URL did not return an image. "
            f"Server returned: {content_type or 'unknown content type'}. "
            "Please use a direct image URL."
        )

    try:
        image = Image.open(BytesIO(response.content))
        image.load()
        return image
    except Exception as e:
        raise ValueError(
            "The URL returned data, but it could not be read as a valid image."
        ) from e


# ============================================================
# PREDICTION
# ============================================================

def predict(interpreter, image: Image.Image):
    """
    Preprocess a PIL image the same way as training and run TFLite inference.
    Returns (label, confidence). Shared with robot.py via plant_model.py.
    """
    return plant_model.predict(interpreter, image, lock=INFER_LOCK)


# ============================================================
# INSPECTION
# ============================================================

def run_inspection(image: Image.Image):
    """
    Predict, save image + DB record, and render the result.
    Returns True if the result was accepted, False if it was uncertain.
    """
    with st.spinner("Analyzing..."):
        result = record_inspection(
            image,
            lambda img: predict(load_interpreter(), img),
            MIN_CONFIDENCE,
            IMAGES_DIR,
            get_next_plant_number,
            save_inspection,
        )

    label, confidence = result.label, result.confidence

    if result.rejected_reason:
        st.error("### 📷 Photo not usable")
        st.write(result.rejected_reason)
        st.caption("The model was not run and nothing was saved.")
        return False

    if not result.accepted:
        st.warning("### ⚠️ Uncertain result")
        st.metric("Model confidence", f"{confidence * 100:.1f}%")
        st.write(
            "Please reposition the camera and capture the leaf again. "
            f"(Results below {MIN_CONFIDENCE * 100:.0f}% are not saved.)"
        )
        return False

    disease_name = result.disease_name
    is_healthy = result.is_healthy
    plant_number = result.plant_number

    st.success("Inspection complete!")

    crop, _, disease = label.partition("___")
    crop = crop.replace("_", " ")

    if is_healthy:
        # Healthy plant: only counted. Nothing else is shown or listed.
        st.success(f"✅ Plant {plant_number}: {crop} is healthy (counted, not listed)")
        return True
    else:
        # Diseased plant: show the disease and the treatment status
        st.error(f"### ⚠️ Plant {plant_number}: Disease detected")
        d1, d2 = st.columns(2)
        d1.metric("Crop", crop)
        d2.metric("Disease", disease.replace("_", " "))
        st.warning("Status: Needs Treatment")

    st.metric("Confidence", f"{confidence * 100:.1f}%")

    class_metrics = load_class_metrics()
    if class_metrics and label in class_metrics:
        m = class_metrics[label]
        precision, recall, f1 = m["precision"], m["recall"], m["f1-score"]
        trust_label, alert_fn = get_trust_level(precision)

        st.divider()
        st.caption(
            "Prediction reliability (based on held-out test set for this exact class)"
        )
        alert_fn(
            f"**{trust_label}** — when the model predicts this class, it's correct "
            f"**{precision * 100:.1f}%** of the time (precision), and it catches "
            f"**{recall * 100:.1f}%** of real cases of this disease (recall)."
        )

        m1, m2, m3 = st.columns(3)
        m1.metric("Precision", f"{precision * 100:.1f}%")
        m2.metric("Recall", f"{recall * 100:.1f}%")
        m3.metric("F1-score", f"{f1 * 100:.1f}%")
    else:
        st.info(
            "No historical reliability data found for this class. "
            "Run `python src/evaluate.py` to generate it."
        )

    return True


# ============================================================
# C++ CONTROLLER PANEL (controller mode)
# ============================================================

def render_controller_panel(link):
    """
    Status from RobotLink's cached snapshot (no socket wait), plus the
    safety controls. Only button clicks talk to the controller, each bounded
    by a ~1 s timeout; EMERGENCY STOP uses its own one-shot connection.
    """
    snap = link.snapshot()
    status = snap.status or {}
    state = status.get("state")

    st.subheader("🤖 Robot controller")

    # Emergency stop: always shown, first. Success ONLY on controller confirmation.
    estop_col, info_col = st.columns([1, 2])
    if estop_col.button("🛑 EMERGENCY STOP", type="primary", key="estop", use_container_width=True):
        outcome = link.emergency_stop()
        st.session_state["estop_outcome"] = outcome
    info_col.caption(
        "Sent on its own connection (does not wait for other robot commands). "
        "It latches: RESET is required before the robot can move again."
    )
    outcome = st.session_state.get("estop_outcome")
    if outcome is not None:
        when = time.strftime("%H:%M:%S", time.localtime(outcome.at))
        if outcome.ok:
            st.success(f"Controller CONFIRMED the emergency stop at {when} (state {outcome.state}).")
        else:
            st.error(
                f"⚠️ EMERGENCY STOP NOT CONFIRMED at {when}: {outcome.code} {outcome.message}. "
                "The robot may still be moving - cut motor power with the physical switch."
            )

    # Connection
    if snap.connection == "connected":
        age = f"{snap.status_age:.1f} s ago" if snap.status_age is not None else "-"
        st.success(f"🟢 Connected to the controller (status {age})")
    elif snap.connection == "connecting":
        st.info("⏳ Connecting to the controller...")
    else:
        retry = f"; retrying in {snap.retry_in:.1f} s" if snap.retry_in is not None else ""
        st.error(f"🔴 Controller not connected: {snap.last_error or snap.connection}{retry}")
    if snap.connection == "connected" and snap.status_age is not None and snap.status_age > 2.0:
        st.warning(f"Status is stale ({snap.status_age:.1f} s old) - the shown state may be out of date.")

    if snap.reconnected:
        st.warning(
            f"The controller connection was lost and re-established ({snap.reconnect_count}x). "
            "The controller stopped the robot when the connection dropped; nothing was restarted. "
            "START/RESUME stay blocked until you acknowledge this."
        )
        if st.button("Acknowledge reconnection", key="ack_reconnect"):
            link.acknowledge_reconnect()
            st.experimental_rerun() if not hasattr(st, "rerun") else st.rerun()

    if not status:
        return

    if robot_status_view.is_python_robot(status):
        render_python_robot_status(status)
    else:
        render_cpp_controller_status(status)

    if state in ("EMERGENCY_STOP", "ERROR"):
        st.error(f"Robot is latched in {state}. It stays stopped until RESET, then needs START.")
        confirm = st.checkbox("I have checked the robot and its surroundings are safe", key="reset_confirm")
        if st.button("RESET controller", disabled=not confirm, key="reset"):
            result = link.command("RESET")
            if result.ok:
                st.success("Reset to IDLE. The robot stays stopped until START.")
            else:
                st.error(f"RESET refused: {result.code} {result.message}")

    problem = last_command_problem()
    if problem:
        st.caption(f"Last refused command: {problem}")

    with st.expander("Controller diagnostics"):
        if st.button("Load diagnostics", key="load_diag"):
            ok, data = link.diagnostics()
            if ok:
                st.json(data)
            else:
                st.error(f"Diagnostics unavailable: {data}")


def render_python_robot_status(status):
    """robot.py: line, ultrasonic distances, the scan in progress, latest plant."""
    view = robot_status_view
    line = status.get("line") or {}
    plant = status.get("plant") or {}
    motors = status.get("motors") or {}

    # Plain text, not st.metric: metric boxes cut long values off.
    cells = [
        ("State", view.state_label(status.get("state"))),
        ("Line", view.line_text(line)),
        ("Left ultrasonic", view.distance_text(plant.get("leftCm"), plant.get("leftArmed", True))),
        ("Right ultrasonic", view.distance_text(plant.get("rightCm"), plant.get("rightArmed", True))),
    ]
    for column, (label, value) in zip(st.columns(4), cells):
        column.caption(label)
        column.markdown(f"#### {value}")

    st.markdown(f"**IR sensors** (S1 left → S5 right): `{view.ir_pattern(line.get('sensors'))}`")

    scanning = view.scan_text(plant.get("scanning"))
    if scanning:
        st.info(f"📷 {scanning}")
    elif plant.get("pending"):
        st.info(f"📷 Plant detected on the {', '.join(plant['pending'])} side - scanning next")

    level, text = view.result_summary(plant.get("lastResult"))
    st.markdown(f"**Latest plant** · {plant.get('scansDone', 0)} inspected this run")
    {"success": st.success, "error": st.error, "warning": st.warning}.get(level, st.caption)(text)

    servo = status.get("servoAngle")
    st.caption(
        f"{status.get('stateReason', '')} · motors L {motors.get('leftSpeed', 0):+.2f} / "
        f"R {motors.get('rightSpeed', 0):+.2f} · STBY {'HIGH (driver on)' if motors.get('standby') else 'LOW (driver off)'}"
        f" · camera servo {'off' if servo is None else f'{servo:+.0f}°'} · plant trigger ≤ "
        f"{plant.get('triggerCm', '-')} cm · controlling client {status.get('controllingClient')}"
    )
    st.caption("⚠️ No front obstacle sensor: the robot does not stop for things in front of it.")


def render_cpp_controller_status(status):
    """The C++ controller's safety view (obstacle scans, movement permission)."""
    state = status.get("state")
    safety = status.get("safety", {})
    motors = status.get("motors", {})
    c1, c2, c3, c4 = st.columns(4)
    c1.metric("State", state or "-")
    c2.metric("Movement permitted", "yes" if status.get("movementPermitted") else "no")
    c3.metric("Clear scans", f"{safety.get('consecutiveClearScans', 0)}/{safety.get('requiredClearScans', 3)}")
    scan_age = safety.get("scanAgeMs")
    c4.metric("Obstacle scan age", "none yet" if scan_age is None else f"{scan_age} ms",
              help="Must be fresh (<= 500 ms) for the robot to move.")
    st.caption(
        f"Reason: {status.get('stateReason', '')} · safety {safety.get('state', '-')} "
        f"({'fresh' if safety.get('scanFresh') else 'STALE'} scans"
        f"{', obstacle latched' if safety.get('obstacleLatched') else ''}"
        f"{', sensor fault latched' if safety.get('faultLatched') else ''}; "
        f"threshold {safety.get('obstacleThresholdCm', '-')} cm) · motors L {motors.get('leftSpeed', 0):.2f} / "
        f"R {motors.get('rightSpeed', 0):.2f} · motor power "
        f"{'LOCKED (STBY LOW)' if motors.get('powerLocked') else 'enabled'} · controlling client "
        f"{status.get('controllingClient')}"
    )


# ============================================================
# HEADER + STATUS
# ============================================================

st.title("🌱 PayirBot 2.0 - Crop Inspection Dashboard")

status1, status2, status3 = st.columns(3)
if ROBOT.mode == "controller":
    _snap = LINK.snapshot()
    if _snap.connection == "connected":
        status1.success(f"🟢 Robot controller connected ({_snap.state})")
    else:
        status1.error(f"🔴 Robot controller {_snap.connection}")
elif ROBOT.available:
    status1.success(f"🟢 Robot: {ROBOT.description}")
else:
    status1.warning(f"🟡 Robot: {ROBOT.description}")
_model_outputs = int(load_interpreter().get_output_details()[0]["shape"][-1])
if _model_outputs == len(CLASS_NAMES):
    status2.success(f"🟢 TFLite model ready ({_model_outputs} classes)")
else:
    status2.error(f"🔴 Model has {_model_outputs} classes, config has {len(CLASS_NAMES)}")
if cv2 is not None:
    status3.success("🟢 Camera library ready")
else:
    status3.warning("🟡 opencv not installed")

st.divider()


if LINK is not None:
    render_controller_panel(LINK)
    live_status = st.checkbox("Live robot status (refresh every 2 s)", value=True, key="live_status")
    st.divider()
else:
    live_status = False


# ============================================================
# AUTO-SCAN (ESP32 plant signal -> scan)
# ============================================================

@st.cache_resource
def get_auto_scanner():
    """
    Background scanner; needs a "plant detected" signal. Only the legacy
    ESP32 provides one. The C++ controller has no plant-detection event yet,
    and obstacle detection must NOT be used as plant detection, so this is
    None in controller mode (and on a development machine).
    """
    if not ROBOT.supports_auto_scan:
        return None

    interpreter = load_interpreter()   # load in the main thread, not the scan thread

    latest = {}   # shared with the dashboard so it can show the last photo

    def capture():
        image = capture_from_camera()
        latest["result"] = None
        latest["photo"] = {"image": image, "time": time.strftime("%H:%M:%S")}
        return image

    def inspect(image):
        result = record_inspection(
            image,
            lambda img: predict(interpreter, img),
            MIN_CONFIDENCE,
            IMAGES_DIR,
            get_next_plant_number,
            save_inspection,
        )
        latest["result"] = {
            "accepted": result.accepted,
            "healthy": result.is_healthy,
            "label": result.label,
            "disease_name": result.disease_name,
            "confidence": result.confidence,
            "rejected_reason": result.rejected_reason,
        }
        if result.rejected_reason:
            # Reported by scan_plant/AutoScanner, so the operator sees the cause
            raise RuntimeError(result.rejected_reason)
        return result.accepted

    return AutoScanner(
        wait_for_plant=ROBOT.wait_for_plant,
        send_command=send_robot_command,
        capture=capture,
        inspect=inspect,
        latest=latest,
    )


st.subheader("🔄 Auto-scan")

scanner = get_auto_scanner()
auto_on = False

if scanner is None:
    if ROBOT.mode == "controller" and robot_status_view.is_python_robot(LINK.snapshot().status):
        st.info(
            "Auto-scan runs inside robot.py: when a side ultrasonic sees a plant, the robot stops, turns the "
            "camera, inspects the plant and drives on. Results appear in the robot panel above and below."
        )
    elif ROBOT.mode == "controller":
        st.info(
            "Auto-scan is unavailable: plant detection is not configured. The C++ controller has no "
            "plant-detection event yet (obstacle detection is not used for this). Use SCAN PLANT below."
        )
    else:
        st.info(f"Auto-scan needs the legacy ESP32 plant signal, which is not available here ({ROBOT.description}).")
else:
    auto_on = st.checkbox(
        "Enable auto-scan (scan every time the ESP32 signals a plant)", key="auto_scan"
    )
    if auto_on and not scanner.running:
        ROBOT.clear_plant_signal()
        scanner.start()
    elif not auto_on and scanner.running:
        scanner.stop()

    if auto_on:
        if scanner.state == "scanning":
            st.info(f"📷 {scanner.message}")
        elif scanner.state in ("needs_attention", "error"):
            st.error(f"⚠️ {scanner.message}")
            if st.button("▶️ RESUME ROBOT", key="resume_after_attention"):
                if send_robot_command("RESUME"):
                    scanner.acknowledge()
                    st.rerun() if hasattr(st, "rerun") else st.experimental_rerun()
                else:
                    st.error(robot_unavailable_message())
        else:
            st.success(f"🟢 {scanner.message}")
        st.caption("Healthy plants are only counted. Diseased plants appear below.")

        photo = scanner.latest.get("photo")
        if photo:
            result = scanner.latest.get("result")
            st.markdown("**📷 Last captured photo**")
            photo_col, text_col = st.columns(2)
            photo_col.image(photo["image"], caption=f"Captured at {photo['time']}")
            if result is None:
                text_col.info("Analyzing...")
            else:
                pct = f"{result['confidence'] * 100:.1f}%"
                if result.get("rejected_reason"):
                    text_col.error(f"📷 {result['rejected_reason']}")
                elif not result["accepted"]:
                    text_col.warning(f"Uncertain result ({pct}) - not saved")
                elif result["healthy"]:
                    crop = result["label"].split("___")[0].replace("_", " ")
                    text_col.success(f"✅ {crop} is healthy ({pct})")
                else:
                    text_col.error(f"⚠️ {result['disease_name']} ({pct})")

st.divider()


# ============================================================
# ROBOT CONTROL + SCAN
# ============================================================

with st.expander("🛠 Manual controls (testing / emergency)", expanded=not auto_on):
    c_resume, c_stop, c_scan = st.columns(3)

    resume_label = "▶️ START / RESUME ROBOT" if ROBOT.mode == "controller" else "▶️ RESUME ROBOT"
    if c_resume.button(resume_label):
        if send_robot_command("RESUME"):
            st.success("Robot moving")
        else:
            st.error(robot_unavailable_message())

    if c_stop.button("⛔ STOP ROBOT"):
        if send_robot_command("STOP"):
            st.warning("Robot stopped")
        else:
            st.error(robot_unavailable_message())

    python_robot = LINK is not None and robot_status_view.is_python_robot(LINK.snapshot().status)
    if python_robot:
        # robot.py owns the camera: ask it to scan. The dashboard never opens the camera.
        scan_side = c_scan.radio("Camera side", ["left", "centre", "right"], index=1, horizontal=True,
                                 key="scan_side")
        if c_scan.button("📷 SCAN PLANT", type="primary"):
            outcome = LINK.command("SCAN_PLANT", side=scan_side)
            if outcome.ok:
                st.info(f"📷 robot.py is scanning the {scan_side} side: it stops, turns the camera, takes the "
                        "photo, then carries on with what it was doing (an idle robot stays idle). The result "
                        "appears in the robot panel above.")
            else:
                st.error(f"Scan refused: {outcome.code} {outcome.message}")
    elif c_scan.button(
        "📷 SCAN PLANT", type="primary", disabled=auto_on
    ):
        def show_and_inspect(captured):
            st.image(captured, caption="Captured plant image")
            return run_inspection(captured)

        st.info("Stopping robot and capturing image...")

        # Only moves on after a good result; otherwise the robot stays stopped so
        # the operator can press SCAN PLANT again (or RESUME ROBOT to skip).
        with SCAN_LOCK:
            resumed = scan_plant(
                send_robot_command,
                capture_from_camera,
                show_and_inspect,
                on_error=lambda e: st.error(f"Inspection failed: {e}"),
                # With no robot backend (development machine) there is nothing to stop
                require_stop=ROBOT.available,
            )

        if resumed:
            st.info("Robot resumed.")
        else:
            problem = last_command_problem()
            st.warning("Robot stays STOPPED. Press SCAN PLANT to retake, or RESUME ROBOT to skip."
                       + (f" (Controller: {problem})" if problem else ""))

st.divider()


# ============================================================
# TEST INSPECTION (upload / URL, no camera needed)
# ============================================================

with st.expander("🧪 Test with an uploaded image or URL"):
    input_method = st.radio(
        "Choose image source", ["Upload Image", "Image URL"], horizontal=True
    )

    test_image = None

    if input_method == "Upload Image":
        uploaded_file = st.file_uploader("Upload a leaf image", type=["jpg", "jpeg", "png"])
        if uploaded_file is not None:
            try:
                test_image = Image.open(uploaded_file)
                test_image.load()
            except Exception as e:
                st.error(f"Could not open image: {e}")
    else:
        image_url = st.text_input("Enter image URL", placeholder="https://example.com/leaf.jpg")
        if image_url:
            try:
                test_image = load_image_from_url(image_url)
            except requests.exceptions.RequestException as e:
                st.error(f"Could not download image: {e}")
            except ValueError as e:
                st.error(str(e))

    if test_image is not None:
        st.image(test_image, caption="Image to analyze")
        if st.button("Run Inspection", type="primary"):
            run_inspection(test_image)

st.divider()


# ============================================================
# SUMMARY (after any inspection so counts are current)
# ============================================================

total, healthy, diseased = get_summary_stats()

col1, col2, col3 = st.columns(3)
col1.metric("Plants scanned", total)
col2.metric("Healthy (not listed)", healthy)
col3.metric("Diseased", diseased)

st.divider()


# ============================================================
# LATEST RESULT + HISTORY
# ============================================================

records = get_disease_inspections()

st.subheader("Latest Diseased Plant")

if records:
    plant_number, disease, confidence, image_path, timestamp = records[0]

    img_col, info_col = st.columns(2)
    with img_col:
        if os.path.exists(image_path):
            st.image(image_path)
    with info_col:
        st.write(f"**Plant {plant_number}**")
        st.write(f"⚠️ **Disease:** {disease}")
        st.write(f"**Confidence:** {confidence * 100:.1f}%")
        st.write(f"**Time:** {timestamp}")
else:
    st.info("No diseased plants found yet.")

st.divider()
st.subheader("Diseased Plant History")

if records:
    for plant_number, disease, confidence, image_path, timestamp in records:
        c1, c2 = st.columns([1, 4])
        with c1:
            if os.path.exists(image_path):
                st.image(image_path, width=100)
        with c2:
            st.write(f"⚠️ **Plant {plant_number}** - {disease}")
            st.write(f"Confidence: {confidence * 100:.1f}% | {timestamp}")
        st.divider()
else:
    st.info("No diseased plants in the history.")


# ============================================================
# AUTO-REFRESH while auto-scan is running
# ============================================================

def wait_then_rerun(seconds):
    """
    Sleep in small steps, touching a placeholder each step: Streamlit only
    notices a new click at a Streamlit call, so this lets a click (e.g.
    EMERGENCY STOP) interrupt the wait within ~0.1 s instead of `seconds`.
    """
    tick = st.empty()
    for _ in range(int(seconds / 0.1)):
        time.sleep(0.1)
        tick.empty()
    (getattr(st, "rerun", None) or st.experimental_rerun)()


if auto_on and scanner is not None and scanner.running:
    wait_then_rerun(3)
elif live_status:
    wait_then_rerun(2)
