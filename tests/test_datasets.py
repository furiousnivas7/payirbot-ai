"""
Tests for class lists, extra-dataset mappings and class balancing.

Run:
    python3 -m unittest discover -s tests -v
"""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

import config
from class_balance import compute_class_weights
from import_datasets import PLANTDOC_CLASSES, RICE_CLASSES, SUGARCANE_CLASSES


class ClassListTest(unittest.TestCase):
    def test_class_names_are_sorted_and_unique(self):
        # Keras orders classes by sorted folder name; the dashboard relies on it
        self.assertEqual(config.CLASS_NAMES, sorted(config.CLASS_NAMES))
        self.assertEqual(len(config.CLASS_NAMES), len(set(config.CLASS_NAMES)))

    def test_num_classes_matches(self):
        self.assertEqual(config.NUM_CLASSES, len(config.CLASS_NAMES))
        self.assertEqual(
            config.NUM_CLASSES,
            len(config.BASE_CLASS_NAMES) + len(config.EXTRA_CLASS_NAMES),
        )

    def test_extra_classes_do_not_overlap_base(self):
        self.assertFalse(set(config.BASE_CLASS_NAMES) & set(config.EXTRA_CLASS_NAMES))


class DatasetMappingTest(unittest.TestCase):
    def test_new_dataset_classes_are_in_config(self):
        for mapping in (RICE_CLASSES, SUGARCANE_CLASSES):
            for class_name in mapping.values():
                self.assertIn(class_name, config.EXTRA_CLASS_NAMES)
        for class_name in config.EXTRA_CLASS_NAMES:
            self.assertTrue(
                class_name in RICE_CLASSES.values() or class_name in SUGARCANE_CLASSES.values()
            )

    def test_plantdoc_maps_to_existing_classes(self):
        for class_name in PLANTDOC_CLASSES.values():
            self.assertIn(class_name, config.BASE_CLASS_NAMES)


class ClassWeightTest(unittest.TestCase):
    def make_dirs(self, counts):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        for name, n in counts.items():
            os.makedirs(os.path.join(tmp.name, name))
            for i in range(n):
                open(os.path.join(tmp.name, name, f"{i}.jpg"), "w").close()
        return tmp.name

    def test_small_classes_weigh_more(self):
        root = self.make_dirs({"big": 400, "small": 100})
        weights = compute_class_weights(root, ["big", "small"])
        self.assertEqual(weights[0], 1.0)
        self.assertAlmostEqual(weights[1], 2.0)   # sqrt(400/100)

    def test_weight_is_capped(self):
        root = self.make_dirs({"big": 1000, "tiny": 2})
        weights = compute_class_weights(root, ["big", "tiny"], max_weight=4.0)
        self.assertEqual(weights[1], 4.0)

    def test_missing_class_gets_neutral_weight(self):
        root = self.make_dirs({"big": 10})
        weights = compute_class_weights(root, ["big", "absent"])
        self.assertEqual(weights[1], 1.0)


if __name__ == "__main__":
    unittest.main()
