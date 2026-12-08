"""
PayirBot 2.0 - Image sources (no TensorFlow needed)

import_datasets.py prefixes PlantDoc crops with "plantdoc_". Those are the only
real-world (field) photos we have; everything else in a PlantDoc-mapped class
is a lab photo from PlantVillage. Training samples the two groups separately
so the small real-world group is not drowned out.
"""

import os

REALWORLD_PREFIX = "plantdoc_"

# Same extensions keras.utils.image_dataset_from_directory accepts
IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png", ".bmp", ".gif")


def is_realworld(file_name):
    return file_name.startswith(REALWORLD_PREFIX)


def list_labeled_files(directory, class_names):
    """
    Returns (lab, realworld): two lists of (path, class_index).
    `class_names` must be in model output order (sorted, see config.py).
    """
    lab, realworld = [], []
    for index, name in enumerate(class_names):
        class_dir = os.path.join(directory, name)
        if not os.path.isdir(class_dir):
            continue
        for file_name in sorted(os.listdir(class_dir)):
            if not file_name.lower().endswith(IMAGE_EXTENSIONS):
                continue
            target = realworld if is_realworld(file_name) else lab
            target.append((os.path.join(class_dir, file_name), index))
    return lab, realworld
