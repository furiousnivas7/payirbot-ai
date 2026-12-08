"""
PayirBot 2.0 - Import extra datasets

Converts downloaded datasets into data/extra/{train,val,test}/<Crop___Disease>/
so that prepare_data.py can merge them with the original dataset.

    Rice (folders, has train/validation)  -> 6 new Rice___* classes
    Sugarcane (folders, no split)         -> 5 new Sugarcane___* classes
    PlantDoc (YOLO boxes, Roboflow export)-> extra real-world images for
                                             EXISTING classes (leaf crops)

Run (paths default to ~/Documents/...):
    python src/import_datasets.py
    python src/import_datasets.py --rice PATH --sugarcane PATH --plantdoc PATH

Then:
    python src/prepare_data.py
"""

import argparse
import os
import random
import shutil

from PIL import Image

from config import PROJECT_ROOT, SEED

EXTRA_DIR = os.path.join(PROJECT_ROOT, "data", "extra")
DOCUMENTS = os.path.expanduser("~/Documents")
IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png")

# folder name in the downloaded dataset -> our class name
RICE_CLASSES = {
    "bacterial_leaf_blight": "Rice___Bacterial_leaf_blight",
    "brown_spot": "Rice___Brown_spot",
    "healthy": "Rice___healthy",
    "leaf_blast": "Rice___Leaf_blast",
    "leaf_scald": "Rice___Leaf_scald",
    "narrow_brown_spot": "Rice___Narrow_brown_spot",
}

SUGARCANE_CLASSES = {
    "Healthy": "Sugarcane___healthy",
    "Mosaic": "Sugarcane___Mosaic",
    "RedRot": "Sugarcane___Red_rot",
    "Rust": "Sugarcane___Rust",
    "Yellow": "Sugarcane___Yellow_leaf",
}

# PlantDoc label -> existing PlantVillage class name
PLANTDOC_CLASSES = {
    "Apple Scab Leaf": "Apple___Apple_scab",
    "Apple leaf": "Apple___healthy",
    "Apple rust leaf": "Apple___Cedar_apple_rust",
    "Bell_pepper leaf spot": "Pepper,_bell___Bacterial_spot",
    "Bell_pepper leaf": "Pepper,_bell___healthy",
    "Blueberry leaf": "Blueberry___healthy",
    "Cherry leaf": "Cherry_(including_sour)___healthy",
    "Corn Gray leaf spot": "Corn_(maize)___Cercospora_leaf_spot Gray_leaf_spot",
    "Corn leaf blight": "Corn_(maize)___Northern_Leaf_Blight",
    "Corn rust leaf": "Corn_(maize)___Common_rust_",
    "Peach leaf": "Peach___healthy",
    "Potato leaf early blight": "Potato___Early_blight",
    "Potato leaf late blight": "Potato___Late_blight",
    "Potato leaf": "Potato___healthy",
    "Raspberry leaf": "Raspberry___healthy",
    "Soyabean leaf": "Soybean___healthy",
    "Soybean leaf": "Soybean___healthy",
    "Squash Powdery mildew leaf": "Squash___Powdery_mildew",
    "Strawberry leaf": "Strawberry___healthy",
    "Tomato Early blight leaf": "Tomato___Early_blight",
    "Tomato Septoria leaf spot": "Tomato___Septoria_leaf_spot",
    "Tomato leaf bacterial spot": "Tomato___Bacterial_spot",
    "Tomato leaf late blight": "Tomato___Late_blight",
    "Tomato leaf mosaic virus": "Tomato___Tomato_mosaic_virus",
    "Tomato leaf yellow virus": "Tomato___Tomato_Yellow_Leaf_Curl_Virus",
    "Tomato leaf": "Tomato___healthy",
    "Tomato mold leaf": "Tomato___Leaf_Mold",
    "Tomato two spotted spider mites leaf": "Tomato___Spider_mites Two-spotted_spider_mite",
    "grape leaf black rot": "Grape___Black_rot",
    "grape leaf": "Grape___healthy",
}

MIN_CROP_SIDE = 48   # pixels; smaller PlantDoc boxes are too blurry to learn from


def list_images(folder):
    return sorted(f for f in os.listdir(folder) if f.lower().endswith(IMAGE_EXTENSIONS))


def put(src_path, split, class_name, new_name):
    dst_dir = os.path.join(EXTRA_DIR, split, class_name)
    os.makedirs(dst_dir, exist_ok=True)
    shutil.copy2(src_path, os.path.join(dst_dir, new_name))


def import_rice(root):
    """train/ -> train. validation/ is split 50/50 into val and test."""
    rng = random.Random(SEED)
    for folder, class_name in RICE_CLASSES.items():
        for split in ("train", "validation"):
            src_dir = os.path.join(root, split, folder)
            if not os.path.isdir(src_dir):
                print(f"  [WARNING] missing {src_dir}")
                continue
            images = list_images(src_dir)
            if split == "train":
                for name in images:
                    put(os.path.join(src_dir, name), "train", class_name, f"rice_{name}")
            else:
                rng.shuffle(images)
                half = len(images) // 2
                for name in images[:half]:
                    put(os.path.join(src_dir, name), "val", class_name, f"rice_{name}")
                for name in images[half:]:
                    put(os.path.join(src_dir, name), "test", class_name, f"rice_{name}")
        print(f"  {class_name}")


def import_sugarcane(root):
    """No split in the download: 80 % train, 10 % val, 10 % test."""
    rng = random.Random(SEED)
    for folder, class_name in SUGARCANE_CLASSES.items():
        src_dir = os.path.join(root, folder)
        if not os.path.isdir(src_dir):
            print(f"  [WARNING] missing {src_dir}")
            continue
        images = list_images(src_dir)
        rng.shuffle(images)
        n_train = int(len(images) * 0.8)
        n_val = int(len(images) * 0.1)
        parts = {
            "train": images[:n_train],
            "val": images[n_train:n_train + n_val],
            "test": images[n_train + n_val:],
        }
        for split, names in parts.items():
            for name in names:
                put(os.path.join(src_dir, name), split, class_name, f"sugarcane_{name}")
        print(f"  {class_name}")


def read_yaml_names(yaml_path):
    """Read the `names:` list from a Roboflow data.yaml (no YAML library needed)."""
    names, in_names = [], False
    with open(yaml_path) as f:
        for line in f:
            if line.startswith("names:"):
                in_names = True
            elif in_names and line.startswith("- "):
                names.append(line[2:].strip())
            elif in_names and line.strip() and not line.startswith("- "):
                break
    return names


def import_plantdoc(root):
    """Crop every labelled leaf box into its own classification image."""
    names = read_yaml_names(os.path.join(root, "data.yaml"))
    unmapped = sorted({n for n in names if n not in PLANTDOC_CLASSES})
    if unmapped:
        print(f"  [WARNING] no mapping for PlantDoc classes (skipped): {unmapped}")

    saved = 0
    for split_src, split in (("train", "train"), ("valid", "val"), ("test", "test")):
        images_dir = os.path.join(root, split_src, "images")
        labels_dir = os.path.join(root, split_src, "labels")
        if not os.path.isdir(images_dir):
            continue
        for image_name in list_images(images_dir):
            stem = os.path.splitext(image_name)[0]
            label_path = os.path.join(labels_dir, stem + ".txt")
            if not os.path.exists(label_path):
                continue
            with Image.open(os.path.join(images_dir, image_name)) as image:
                image = image.convert("RGB")
                width, height = image.size
                with open(label_path) as f:
                    boxes = [line.split() for line in f if line.strip()]
                for k, box in enumerate(boxes):
                    class_id, cx, cy, w, h = int(box[0]), *map(float, box[1:5])
                    label = names[class_id] if class_id < len(names) else None
                    if label not in PLANTDOC_CLASSES:
                        continue
                    left = max(0, int((cx - w / 2) * width))
                    top = max(0, int((cy - h / 2) * height))
                    right = min(width, int((cx + w / 2) * width))
                    bottom = min(height, int((cy + h / 2) * height))
                    if min(right - left, bottom - top) < MIN_CROP_SIDE:
                        continue
                    class_name = PLANTDOC_CLASSES[label]
                    dst_dir = os.path.join(EXTRA_DIR, split, class_name)
                    os.makedirs(dst_dir, exist_ok=True)
                    image.crop((left, top, right, bottom)).save(
                        os.path.join(dst_dir, f"plantdoc_{split}_{saved:05d}.jpg"), quality=92
                    )
                    saved += 1
    print(f"  {saved} leaf crops saved")


def print_summary():
    print("\nSummary of data/extra (images per class: train / val / test)")
    classes = set()
    for split in ("train", "val", "test"):
        split_dir = os.path.join(EXTRA_DIR, split)
        if os.path.isdir(split_dir):
            classes.update(os.listdir(split_dir))
    for class_name in sorted(classes):
        counts = []
        for split in ("train", "val", "test"):
            d = os.path.join(EXTRA_DIR, split, class_name)
            counts.append(len(os.listdir(d)) if os.path.isdir(d) else 0)
        print(f"  {class_name:60s} {counts[0]:5d} {counts[1]:5d} {counts[2]:5d}")


def main():
    parser = argparse.ArgumentParser(description="Import extra datasets into data/extra")
    parser.add_argument("--rice", default=os.path.join(DOCUMENTS, "RiceLeafsDisease"))
    parser.add_argument("--sugarcane", default=os.path.join(DOCUMENTS, "archive-3"))
    parser.add_argument("--plantdoc", default=os.path.join(DOCUMENTS, "archive-2"))
    args = parser.parse_args()

    if os.path.exists(EXTRA_DIR):
        shutil.rmtree(EXTRA_DIR)   # generated folder: rebuilt from the downloads
    os.makedirs(EXTRA_DIR)

    for title, importer, path in (
        ("Rice", import_rice, args.rice),
        ("Sugarcane", import_sugarcane, args.sugarcane),
        ("PlantDoc", import_plantdoc, args.plantdoc),
    ):
        print(f"\n{title}: {path}")
        if os.path.isdir(path):
            importer(path)
        else:
            print("  [WARNING] folder not found, skipped")

    print_summary()


if __name__ == "__main__":
    main()
