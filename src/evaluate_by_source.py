"""
PayirBot 2.0 - Evaluate the deployed TFLite model, split by image source

Uses the same preprocessing as the dashboard (PIL resize, [-1, 1] scaling), so
the numbers describe what the robot actually runs. Reports accuracy separately
for the original PlantVillage images, PlantDoc real-world crops, rice and
sugarcane. File-name prefixes written by import_datasets.py identify the source.

Saves: results/metrics_by_source.txt

Run:
    python src/evaluate_by_source.py
"""

import argparse
import os
from collections import defaultdict

import numpy as np
from PIL import Image

try:
    from tflite_runtime.interpreter import Interpreter
except ImportError:
    import tensorflow as tf
    Interpreter = tf.lite.Interpreter

from config import CLASS_NAMES, IMG_SIZE, RESULTS_DIR, TEST_DIR, TFLITE_MODEL_PATH

SOURCE_PREFIXES = {
    "plantdoc_": "PlantDoc (real-world)",
    "rice_": "Rice",
    "sugarcane_": "Sugarcane",
}
PLANTVILLAGE = "PlantVillage (lab)"


def source_of(file_name):
    for prefix, source in SOURCE_PREFIXES.items():
        if file_name.startswith(prefix):
            return source
    return PLANTVILLAGE


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--resample", choices=["bicubic", "bilinear"], default="bicubic",
                        help="PIL resize filter (training used bilinear; dashboard default is bicubic)")
    args = parser.parse_args()
    resample = Image.BILINEAR if args.resample == "bilinear" else Image.BICUBIC

    interpreter = Interpreter(model_path=TFLITE_MODEL_PATH)
    interpreter.allocate_tensors()
    inp = interpreter.get_input_details()[0]
    out = interpreter.get_output_details()[0]
    if int(out["shape"][-1]) != len(CLASS_NAMES):
        raise SystemExit("Model output size does not match CLASS_NAMES in config.py")

    stats = defaultdict(lambda: [0, 0])                 # source -> [correct, total]
    per_class = defaultdict(lambda: defaultdict(lambda: [0, 0]))

    for index, class_name in enumerate(CLASS_NAMES):
        class_dir = os.path.join(TEST_DIR, class_name)
        for file_name in sorted(os.listdir(class_dir)):
            with Image.open(os.path.join(class_dir, file_name)) as image:
                img = np.array(image.convert("RGB").resize(IMG_SIZE, resample), dtype=np.float32)
            img = np.expand_dims(img / 127.5 - 1.0, axis=0)

            interpreter.set_tensor(inp["index"], img)
            interpreter.invoke()
            predicted = int(np.argmax(interpreter.get_tensor(out["index"])[0]))

            source = source_of(file_name)
            hit = int(predicted == index)
            stats[source][0] += hit
            stats[source][1] += 1
            per_class[source][class_name][0] += hit
            per_class[source][class_name][1] += 1

    lines = [f"Accuracy of payirbot_model.tflite by image source (test set, {args.resample} resize)", "=" * 64]
    correct = sum(c for c, _ in stats.values())
    total = sum(t for _, t in stats.values())
    for source, (c, t) in sorted(stats.items()):
        lines.append(f"{source:28s} {c:5d} / {t:5d}   {100 * c / t:6.2f} %")
    lines.append("-" * 64)
    lines.append(f"{'All':28s} {correct:5d} / {total:5d}   {100 * correct / total:6.2f} %")

    lines += ["", "PlantDoc (real-world) accuracy per class", "-" * 64]
    for class_name, (c, t) in sorted(per_class["PlantDoc (real-world)"].items()):
        lines.append(f"{class_name:52s} {c:3d}/{t:3d}  {100 * c / t:6.1f} %")

    text = "\n".join(lines)
    print(text)
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(os.path.join(RESULTS_DIR, f"metrics_by_source_{args.resample}.txt"), "w") as f:
        f.write(text + "\n")


if __name__ == "__main__":
    main()
