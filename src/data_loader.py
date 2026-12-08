"""
PayirBot 2.0 - Data Loading
Builds tf.data pipelines for train/val/test from data/processed/.

Used by train.py and evaluate.py - not meant to be run directly.
"""

import math

import tensorflow as tf

from config import (
    TRAIN_DIR,
    VAL_DIR,
    TEST_DIR,
    IMG_SIZE,
    BATCH_SIZE,
    SEED,
    CLASS_NAMES,
    NUM_CLASSES,
    REALWORLD_SAMPLE_FRACTION,
)
from sources import list_labeled_files

AUTOTUNE = tf.data.AUTOTUNE
NUM_PARALLEL_CALLS = 1
PREFETCH_SIZE = 1


# ─────────────────────────────────────────────
# AUGMENTATION (training set only)
# ─────────────────────────────────────────────

data_augmentation = tf.keras.Sequential(
    [
        tf.keras.layers.RandomFlip("horizontal"),
        tf.keras.layers.RandomRotation(0.15),
        tf.keras.layers.RandomZoom(0.15),
        tf.keras.layers.RandomContrast(0.1),
        tf.keras.layers.RandomBrightness(0.1),
    ],
    name="data_augmentation",
)


def _load_dataset_from_directory(directory, shuffle):
    """Load images from a class-labeled folder into a tf.data.Dataset."""
    return tf.keras.utils.image_dataset_from_directory(
        directory,
        labels="inferred",
        label_mode="categorical",     # one-hot labels, matches softmax + categorical_crossentropy
        image_size=IMG_SIZE,
        batch_size=BATCH_SIZE,
        shuffle=shuffle,
        seed=SEED,
    )


def _preprocess(image, label, augment):
    """Apply MobileNetV2 preprocessing (and augmentation if training)."""
    if augment:
        image = data_augmentation(image)
    # MobileNetV2 expects inputs scaled to [-1, 1]
    image = tf.keras.applications.mobilenet_v2.preprocess_input(image)
    return image, label


def get_datasets():
    """
    Returns (train_ds, val_ds, test_ds, class_names) ready for model.fit().
    - train_ds: shuffled + augmented
    - val_ds / test_ds: not shuffled, not augmented
    """
    train_ds = _load_dataset_from_directory(TRAIN_DIR, shuffle=True)
    val_ds = _load_dataset_from_directory(VAL_DIR, shuffle=False)
    test_ds = _load_dataset_from_directory(TEST_DIR, shuffle=False)

    class_names = train_ds.class_names  # alphabetical order, matches label indices

    train_ds = train_ds.map(
        lambda x, y: _preprocess(x, y, augment=True), num_parallel_calls=NUM_PARALLEL_CALLS
    )
    val_ds = val_ds.map(
        lambda x, y: _preprocess(x, y, augment=False), num_parallel_calls=NUM_PARALLEL_CALLS
    )
    test_ds = test_ds.map(
        lambda x, y: _preprocess(x, y, augment=False), num_parallel_calls=NUM_PARALLEL_CALLS
    )

    # Prefetch a small fixed buffer to reduce memory/thread issues on macOS
    train_ds = train_ds.prefetch(PREFETCH_SIZE)
    val_ds = val_ds.prefetch(PREFETCH_SIZE)
    test_ds = test_ds.prefetch(PREFETCH_SIZE)

    return train_ds, val_ds, test_ds, class_names


# ─────────────────────────────────────────────
# REAL-WORLD-AWARE TRAINING PIPELINE (used by train.py)
# ─────────────────────────────────────────────
# PlantVillage photos are single leaves on a plain lab background; the robot
# sees leaves in the field. PlantDoc crops are our only field photos and are
# ~7% of train/, so the training stream samples them at a fixed, higher rate
# and applies augmentation that mimics field capture (framing, light, blur).


def _load_image(path, label):
    """Read + resize like image_dataset_from_directory (bilinear, float 0-255)."""
    image = tf.io.decode_image(tf.io.read_file(path), channels=3, expand_animations=False)
    image = tf.image.resize(image, IMG_SIZE)
    image.set_shape((*IMG_SIZE, 3))
    return image, tf.one_hot(label, NUM_CLASSES)


def _field_augment(image, label):
    """Per-image augmentation on a float 0-255 image."""
    # Random framing: keep 60-100% of each side, then back to full size
    scale = tf.random.uniform([], 0.6, 1.0)
    crop_h = tf.cast(scale * IMG_SIZE[0], tf.int32)
    crop_w = tf.cast(tf.random.uniform([], 0.6, 1.0) * IMG_SIZE[1], tf.int32)
    image = tf.image.random_crop(image, tf.stack([crop_h, crop_w, 3]))
    image = tf.image.resize(image, IMG_SIZE)

    image = tf.image.random_flip_left_right(image)
    image = tf.image.random_flip_up_down(image)

    # Lighting / camera colour differences
    image = image / 255.0
    image = tf.image.random_brightness(image, 0.2)
    image = tf.image.random_contrast(image, 0.7, 1.3)
    # HSV-based ops wrap hue for out-of-range values (green leaves turn purple)
    image = tf.clip_by_value(image, 0.0, 1.0)
    image = tf.image.random_saturation(image, 0.7, 1.3)
    image = tf.image.random_hue(image, 0.04)
    image = tf.clip_by_value(image, 0.0, 1.0) * 255.0

    # Occasional slight blur (motion / focus on a moving robot)
    kernel = tf.ones([3, 3, 3, 1]) / 9.0
    blurred = tf.nn.depthwise_conv2d(image[None], kernel, [1, 1, 1, 1], "SAME")[0]
    image = tf.where(tf.random.uniform([]) < 0.2, blurred, image)

    image.set_shape((*IMG_SIZE, 3))
    return image, label


_batch_rotation = tf.keras.layers.RandomRotation(0.15)


def _finish_batch(images, labels, augment):
    if augment:
        images = _batch_rotation(images, training=True)
    return tf.keras.applications.mobilenet_v2.preprocess_input(images), labels


def _files_dataset(files, shuffle):
    paths = [p for p, _ in files]
    labels = [i for _, i in files]
    ds = tf.data.Dataset.from_tensor_slices((paths, labels))
    if shuffle:
        ds = ds.shuffle(len(files), seed=SEED, reshuffle_each_iteration=True).repeat()
    return ds


def _check_class_folders(directory):
    found = sorted(d for d in tf.io.gfile.listdir(directory) if tf.io.gfile.isdir(f"{directory}/{d}"))
    found = [d.rstrip("/") for d in found]
    if found != CLASS_NAMES:
        raise SystemExit(
            f"Class folders in {directory} do not match CLASS_NAMES in config.py. "
            "Re-run prepare_data.py."
        )


def get_training_datasets(realworld_fraction=REALWORLD_SAMPLE_FRACTION):
    """
    Returns (train_ds, steps_per_epoch, val_ds, val_realworld_ds, class_names).

    - train_ds repeats forever; one "epoch" = steps_per_epoch batches, the same
      number of images as one pass over train/.
    - realworld_fraction of training samples come from PlantDoc crops.
    - val_realworld_ds holds only the PlantDoc crops of val/ (used to pick the
      best checkpoint, since that is what the robot faces in the field).
    """
    _check_class_folders(TRAIN_DIR)
    lab, realworld = list_labeled_files(TRAIN_DIR, CLASS_NAMES)
    if not realworld or realworld_fraction <= 0:
        train_ds = _files_dataset(lab + realworld, shuffle=True)
    else:
        train_ds = tf.data.Dataset.sample_from_datasets(
            [_files_dataset(lab, shuffle=True), _files_dataset(realworld, shuffle=True)],
            weights=[1.0 - realworld_fraction, realworld_fraction],
            seed=SEED,
        )
    steps_per_epoch = math.ceil((len(lab) + len(realworld)) / BATCH_SIZE)
    print(
        f"Train: {len(lab)} lab + {len(realworld)} real-world images, "
        f"real-world sampled at {realworld_fraction:.0%} of each batch"
    )

    train_ds = (
        train_ds.map(_load_image, num_parallel_calls=NUM_PARALLEL_CALLS)
        .map(_field_augment, num_parallel_calls=NUM_PARALLEL_CALLS)
        .batch(BATCH_SIZE)
        .map(lambda x, y: _finish_batch(x, y, augment=True), num_parallel_calls=NUM_PARALLEL_CALLS)
        .prefetch(PREFETCH_SIZE)
    )

    val_ds = _load_dataset_from_directory(VAL_DIR, shuffle=False).map(
        lambda x, y: _preprocess(x, y, augment=False), num_parallel_calls=NUM_PARALLEL_CALLS
    ).prefetch(PREFETCH_SIZE)

    _, val_realworld = list_labeled_files(VAL_DIR, CLASS_NAMES)
    val_realworld_ds = None
    if val_realworld:
        val_realworld_ds = (
            _files_dataset(val_realworld, shuffle=False)
            .map(_load_image, num_parallel_calls=NUM_PARALLEL_CALLS)
            .batch(BATCH_SIZE)
            .map(lambda x, y: _finish_batch(x, y, augment=False), num_parallel_calls=NUM_PARALLEL_CALLS)
            .prefetch(PREFETCH_SIZE)
        )
        print(f"Val:   {len(val_realworld)} real-world images used for checkpoint selection")

    return train_ds, steps_per_epoch, val_ds, val_realworld_ds, list(CLASS_NAMES)


def get_realworld_test_dataset():
    """PlantDoc crops of test/ only, preprocessed, or None if there are none."""
    _, test_realworld = list_labeled_files(TEST_DIR, CLASS_NAMES)
    if not test_realworld:
        return None
    return (
        _files_dataset(test_realworld, shuffle=False)
        .map(_load_image, num_parallel_calls=NUM_PARALLEL_CALLS)
        .batch(BATCH_SIZE)
        .map(lambda x, y: _finish_batch(x, y, augment=False), num_parallel_calls=NUM_PARALLEL_CALLS)
    )


if __name__ == "__main__":
    # Quick sanity check when run directly: prints shapes and class count
    train_ds, val_ds, test_ds, class_names = get_datasets()
    print(f"Classes found: {len(class_names)}")
    for images, labels in train_ds.take(1):
        print(f"Batch image shape: {images.shape}")
        print(f"Batch label shape: {labels.shape}")