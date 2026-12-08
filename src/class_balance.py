"""
PayirBot 2.0 - Class balancing (no TensorFlow needed)

Extra datasets have far fewer images per class than the original (a few
hundred vs ~1,800). Class weights make the small classes count more during
training so the model does not ignore them.
"""

import os


def compute_class_weights(train_dir, class_names, power=0.5, max_weight=4.0):
    """
    {class_index: weight}, where weight = (largest_count / count) ** power,
    capped at max_weight. A class with no images gets weight 1.0.
    `class_names` must be in the same order as the model's output indices.
    """
    counts = []
    for name in class_names:
        folder = os.path.join(train_dir, name)
        counts.append(len(os.listdir(folder)) if os.path.isdir(folder) else 0)

    largest = max(counts) if counts else 0
    weights = {}
    for index, count in enumerate(counts):
        if count == 0 or largest == 0:
            weights[index] = 1.0
        else:
            weights[index] = min(max_weight, (largest / count) ** power)
    return weights
