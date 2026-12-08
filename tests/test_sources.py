"""
Tests for splitting training images into lab vs real-world (PlantDoc) groups.

Run:
    python3 -m unittest discover -s tests -v
"""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from sources import list_labeled_files


class ListLabeledFilesTest(unittest.TestCase):
    def test_splits_by_prefix_and_keeps_class_index(self):
        with tempfile.TemporaryDirectory() as root:
            files = {
                "A___healthy": ["lab1.JPG", "plantdoc_train_00001.jpg", ".DS_Store"],
                "B___rust": ["lab2.png"],
            }
            for class_name, names in files.items():
                os.makedirs(os.path.join(root, class_name))
                for name in names:
                    open(os.path.join(root, class_name, name), "w").close()

            lab, real = list_labeled_files(root, ["A___healthy", "B___rust", "C___missing"])

        self.assertEqual([(os.path.basename(p), i) for p, i in lab], [("lab1.JPG", 0), ("lab2.png", 1)])
        self.assertEqual([(os.path.basename(p), i) for p, i in real], [("plantdoc_train_00001.jpg", 0)])


if __name__ == "__main__":
    unittest.main()
