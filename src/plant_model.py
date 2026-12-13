"""
PayirBot - TFLite plant-disease model: load and predict (no Streamlit).

Shared by the dashboard and robot.py, so both preprocess images exactly the
same way as training.
"""

import threading

import numpy as np
from PIL import Image

from config import CLASS_NAMES, IMG_SIZE

# One interpreter must never run on two threads at once.
_DEFAULT_LOCK = threading.Lock()


def get_interpreter_class():
    try:
        from tflite_runtime.interpreter import Interpreter
        return Interpreter
    except ImportError:
        pass
    try:
        import tensorflow as tf
        return tf.lite.Interpreter
    except ImportError:
        return None


def load_interpreter(path):
    """
    Build the interpreter from the file's bytes, not from the path: TFLite
    memory-maps a model_path, so replacing the file (a new training run) under
    a running program would corrupt the loaded interpreter.
    """
    interpreter_class = get_interpreter_class()
    if interpreter_class is None:
        raise RuntimeError("Neither tflite_runtime nor tensorflow is installed.")
    with open(path, "rb") as f:
        interpreter = interpreter_class(model_content=f.read())
    interpreter.allocate_tensors()
    return interpreter


def predict(interpreter, image: Image.Image, lock=None):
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

    with (lock or _DEFAULT_LOCK):
        interpreter.set_tensor(input_details["index"], np.expand_dims(img, axis=0))
        interpreter.invoke()
        output = interpreter.get_tensor(output_details["index"])[0]

    if output_details["dtype"] != np.float32:
        scale, zero_point = output_details["quantization"]
        output = (output.astype(np.float32) - zero_point) * scale

    index = int(np.argmax(output))
    return CLASS_NAMES[index], float(output[index])
