"""
PayirBot 2.0 - Streamlit Dashboard (Raspberry Pi)

Pi:    USB webcam -> TFLite model -> SQLite -> this dashboard (phone/browser)
ESP32: receives STOP / FORWARD pulses from the Pi's GPIO pins (robot_gpio.py).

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

try:
    from robot_gpio import RobotGPIO
except Exception:   # gpiozero missing (e.g. on a Mac)
    RobotGPIO = None

from auto_scan import AutoScanner, INFER_LOCK, SCAN_LOCK
from inspection import make_command_sender, record_inspection, scan_plant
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
MIN_CONFIDENCE = 0.70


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
# ESP32 (GPIO)
# ============================================================

@st.cache_resource
def get_robot():
    """Create the GPIO controller once (it owns the pins); None if unavailable."""
    if RobotGPIO is None:
        return None
    try:
        return RobotGPIO()
    except Exception:
        return None


send_esp32_command = make_command_sender(get_robot)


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
    Preprocess a PIL image the same way as training (MobileNetV2: [-1, 1])
    and run TFLite inference. Returns (label, confidence).
    """
    input_details = interpreter.get_input_details()[0]
    output_details = interpreter.get_output_details()[0]

    model_classes = int(output_details["shape"][-1])
    if model_classes != len(CLASS_NAMES):
        raise RuntimeError(
            f"The model has {model_classes} outputs but config.py lists "
            f"{len(CLASS_NAMES)} classes. Retrain / convert the model, or use the "
            "matching config.py - otherwise the disease names would be wrong."
        )

    # Bilinear resize, like training (Keras); Pillow's default (bicubic) cost ~1 point
    img = np.array(image.convert("RGB").resize(IMG_SIZE, Image.BILINEAR), dtype=np.float32)
    img = img / 127.5 - 1.0

    # Quantized-input models expect integers
    if input_details["dtype"] != np.float32:
        scale, zero_point = input_details["quantization"]
        info = np.iinfo(input_details["dtype"])
        img = np.clip(np.round(img / scale + zero_point), info.min, info.max)
        img = img.astype(input_details["dtype"])

    with INFER_LOCK:   # the auto-scan thread may use the interpreter too
        interpreter.set_tensor(input_details["index"], np.expand_dims(img, axis=0))
        interpreter.invoke()
        output = interpreter.get_tensor(output_details["index"])[0]

    if output_details["dtype"] != np.float32:
        scale, zero_point = output_details["quantization"]
        output = (output.astype(np.float32) - zero_point) * scale

    index = int(np.argmax(output))
    return CLASS_NAMES[index], float(output[index])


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
# HEADER + STATUS
# ============================================================

st.title("🌱 PayirBot 2.0 - Crop Inspection Dashboard")

status1, status2, status3 = st.columns(3)
if get_robot() is not None:
    status1.success("🟢 Robot GPIO ready")
else:
    status1.warning("🟡 Robot GPIO unavailable")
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


# ============================================================
# AUTO-SCAN (ESP32 plant signal -> scan)
# ============================================================

@st.cache_resource
def get_auto_scanner():
    """Background scanner; needs the Pi GPIO. None on a development machine."""
    robot = get_robot()
    if robot is None:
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
        wait_for_plant=robot.wait_for_plant,
        send_command=send_esp32_command,
        capture=capture,
        inspect=inspect,
        latest=latest,
    )


st.subheader("🔄 Auto-scan")

scanner = get_auto_scanner()
auto_on = False

if scanner is None:
    st.info("Auto-scan needs the Raspberry Pi GPIO, which is not available here.")
else:
    auto_on = st.checkbox(
        "Enable auto-scan (scan every time the ESP32 signals a plant)", key="auto_scan"
    )
    if auto_on and not scanner.running:
        get_robot().clear_plant_signal()
        scanner.start()
    elif not auto_on and scanner.running:
        scanner.stop()

    if auto_on:
        if scanner.state == "scanning":
            st.info(f"📷 {scanner.message}")
        elif scanner.state in ("needs_attention", "error"):
            st.error(f"⚠️ {scanner.message}")
            if st.button("▶️ RESUME ROBOT", key="resume_after_attention"):
                if send_esp32_command("RESUME"):
                    scanner.acknowledge()
                    st.rerun() if hasattr(st, "rerun") else st.experimental_rerun()
                else:
                    st.error("Robot GPIO unavailable")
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

    if c_resume.button("▶️ RESUME ROBOT"):
        if send_esp32_command("RESUME"):
            st.success("Robot moving")
        else:
            st.error("Robot GPIO unavailable")

    if c_stop.button("⛔ STOP ROBOT"):
        if send_esp32_command("STOP"):
            st.warning("Robot stopped")
        else:
            st.error("Robot GPIO unavailable")

    if c_scan.button(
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
                send_esp32_command,
                capture_from_camera,
                show_and_inspect,
                on_error=lambda e: st.error(f"Inspection failed: {e}"),
                # On a development machine without GPIO there is nothing to stop
                require_stop=RobotGPIO is not None,
            )

        if resumed:
            st.info("Robot resumed.")
        else:
            st.warning("Robot stays STOPPED. Press SCAN PLANT to retake, or RESUME ROBOT to skip.")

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

if auto_on and scanner is not None and scanner.running:
    time.sleep(3)
    (getattr(st, "rerun", None) or st.experimental_rerun)()
